// SPDX-License-Identifier: GPL-2.0-only
/*
 * Copyright (C) 2026 Blue Cave OpenWrt Bringup Contributors
 *
 * Intel / Lantiq WAV500 (WAV514/WAV524, gen5b) DMA data-path layer.
 * Hardware register, CHI, and UMI protocol details derived from
 * Intel/Lantiq/ASUS GPL-2.0 vendor sources.
 *
 * Implements SW internal rings (mode 0) for TX data, RX data, BSS/Mgmt TX,
 * and BSS/Mgmt RX, plus station SID lookup and NAPI completion/RX.
 */

#include <linux/bitops.h>
#include <linux/bitmap.h>
#include <linux/dma-mapping.h>
#include <linux/etherdevice.h>
#include <linux/ieee80211.h>
#include <linux/ip.h>
#include <linux/netdevice.h>
#include <linux/skbuff.h>
#include <linux/tcp.h>
#include <linux/unaligned.h>
#include <linux/xrx500_cbm_zc.h>
#include <asm/cacheflush.h>
#include <net/cfg80211.h>

#include "wav500.h"

#define WAV500_HD_OWN_BIT	BIT(31)
#define WAV500_HD_SINGLE_FRAG	0x30000000U
#define WAV500_BSS_RX_HDR_LEN	0x58

static inline bool wav500_is_bcast_unaligned(const u8 *a)
{
	return (a[0] & a[1] & a[2] & a[3] & a[4] & a[5]) == 0xff;
}

static __always_inline bool wav500_ether_addr_equal(const u8 *a, const u8 *b)
{
	if (likely((((unsigned long)a | (unsigned long)b) & 1UL) == 0))
		return ether_addr_equal(a, b);
	return ((a[0] ^ b[0]) | (a[1] ^ b[1]) | (a[2] ^ b[2]) |
		(a[3] ^ b[3]) | (a[4] ^ b[4]) | (a[5] ^ b[5])) == 0;
}

static void wav500_ring_parse_chi(struct wav500_priv *priv,
				  struct wav500_dp_ring *ring,
				  u32 chi_off)
{
	ring->doorbell_off  = wav500_r32(priv, chi_off + 0);
	ring->int_clear_off = wav500_r32(priv, chi_off + 8);
	ring->get_hds_off   = wav500_r32(priv, chi_off + 12);
}

static inline u32 wav500_ring_get_hds(struct wav500_priv *priv,
				      struct wav500_dp_ring *ring)
{
	if (!ring->get_hds_off)
		return 0;
	return wav500_r32(priv, ring->get_hds_off);
}

static inline void wav500_ring_clear_int(struct wav500_priv *priv,
					 struct wav500_dp_ring *ring,
					 u32 count)
{
	if (ring->int_clear_off && count)
		wav500_w32(priv, ring->int_clear_off, count);
}

static inline void wav500_ring_doorbell_n(struct wav500_priv *priv,
					  struct wav500_dp_ring *ring,
					  u32 count)
{
	if (!count || !ring->doorbell_off)
		return;
	wmb();
	wav500_w32(priv, ring->doorbell_off, count);
}

static inline void wav500_ring_doorbell(struct wav500_priv *priv,
					struct wav500_dp_ring *ring)
{
	wav500_ring_doorbell_n(priv, ring, 1);
}

static inline void wav500_ring_push_hd_nobell(struct wav500_dp_ring *ring,
					      const struct wav500_hd *hd)
{
	struct wav500_hd tmp = *hd;
	u32 w3 = le32_to_cpu(tmp.w[3]) & ~WAV500_HD_OWN_BIT;

	tmp.w[3] = cpu_to_le32(w3);
	memcpy(&ring->hds[ring->write_idx], &tmp, sizeof(tmp));
	ring->write_idx++;
	if (ring->write_idx >= ring->count)
		ring->write_idx = 0;
}

static void wav500_ring_push_hd(struct wav500_priv *priv,
				struct wav500_dp_ring *ring,
				const struct wav500_hd *hd)
{
	wav500_ring_push_hd_nobell(ring, hd);
	wav500_ring_doorbell(priv, ring);
}

static int wav500_ring_alloc_pool(struct wav500_priv *priv,
				  struct wav500_dp_ring *ring,
				  size_t stride, u32 buf_count)
{
	struct device *dev = &priv->pdev->dev;

	ring->buf_count = buf_count;
	ring->buf_stride = stride;
	ring->buf_pool_len = ALIGN(stride * buf_count, PAGE_SIZE);
	ring->buf_pool = dma_alloc_coherent(dev, ring->buf_pool_len,
					    &ring->buf_pool_dma, GFP_KERNEL);
	if (!ring->buf_pool)
		return -ENOMEM;
	memset(ring->buf_pool, 0, ring->buf_pool_len);
	return 0;
}

static int wav500_ring_alloc_rx_pages(struct wav500_priv *priv,
				      struct wav500_dp_ring *ring,
				      u32 buf_count)
{
	struct device *dev = &priv->pdev->dev;
	u32 i;

	BUILD_BUG_ON(WAV500_RX_BUF_SIZE > PAGE_SIZE);

	if (buf_count > WAV500_DP_RING_SIZE)
		buf_count = WAV500_DP_RING_SIZE;

	ring->buf_count = buf_count;
	ring->buf_stride = WAV500_RX_BUF_SIZE;
	ring->rx_def_cnt = 0;
	bitmap_zero(ring->rx_def_bm, WAV500_DP_RING_SIZE);

	for (i = 0; i < buf_count; i++) {
		struct page *page = alloc_page(GFP_KERNEL);
		dma_addr_t dma;

		if (!page)
			goto err;
		dma = dma_map_page(dev, page, 0, WAV500_RX_BUF_SIZE,
				   DMA_FROM_DEVICE);
		if (dma_mapping_error(dev, dma)) {
			__free_page(page);
			goto err;
		}
		ring->rx_pages[i] = page;
		ring->rx_dmas[i] = dma;
	}
	ring->rx_paged = true;
	return 0;

err:
	while (i--) {
		dma_unmap_page(dev, ring->rx_dmas[i], WAV500_RX_BUF_SIZE,
			       DMA_FROM_DEVICE);
		put_page(ring->rx_pages[i]);
		ring->rx_pages[i] = NULL;
		ring->rx_dmas[i] = 0;
	}
	ring->buf_count = 0;
	return -ENOMEM;
}

static bool rx_cbm_enable = true;
module_param(rx_cbm_enable, bool, 0644);
MODULE_PARM_DESC(rx_cbm_enable,
		 "Use 2048B CBM zero-copy segments for 5GHz RX at offset 160 (1888B remaining > stock 1728B RX buffer; build_skb capped at 1568B)");

static int wav500_ring_alloc_rx_cbm(struct wav500_priv *priv,
				    struct wav500_dp_ring *ring,
				    u32 buf_count)
{
	u32 i;

	if (buf_count > WAV500_DP_RING_SIZE)
		buf_count = WAV500_DP_RING_SIZE;

	ring->buf_count = buf_count;
	ring->buf_stride = XRX500_CBM_ZC_RX_MAX_LEN;

	for (i = 0; i < buf_count; i++) {
		u32 pa = 0;
		u16 gen = 0;
		void *va = xrx500_cbm_zc_seg_alloc(&pa, &gen);

		if (!va)
			goto err;
		dma_cache_inv((unsigned long)((u8 *)va + XRX500_CBM_ZC_RX_OFFSET),
			      XRX500_CBM_ZC_SEG_SIZE - XRX500_CBM_ZC_RX_OFFSET);
		ring->rx_cbm_va[i] = va;
		ring->rx_cbm_pa[i] = pa;
		ring->rx_cbm_gen[i] = gen;
		ring->rx_dmas[i] = (dma_addr_t)(pa + XRX500_CBM_ZC_RX_OFFSET);
	}
	ring->rx_cbm = true;
	dev_info(&priv->pdev->dev,
		 "RX ring using %u CBM zero-copy segments (off=%u max=%u)\n",
		 buf_count, XRX500_CBM_ZC_RX_OFFSET, XRX500_CBM_ZC_RX_MAX_LEN);
	return 0;

err:
	while (i--) {
		xrx500_cbm_zc_seg_free(ring->rx_cbm_pa[i], ring->rx_cbm_gen[i]);
		ring->rx_cbm_va[i] = NULL;
		ring->rx_cbm_pa[i] = 0;
		ring->rx_cbm_gen[i] = 0;
		ring->rx_dmas[i] = 0;
	}
	ring->buf_count = 0;
	return -ENOMEM;
}

static void wav500_ring_free_pool(struct wav500_priv *priv,
				  struct wav500_dp_ring *ring)
{
	if (ring->rx_cbm) {
		u32 i;

		for (i = 0; i < ring->buf_count; i++) {
			if (!ring->rx_cbm_va[i])
				continue;
			xrx500_cbm_zc_seg_free(ring->rx_cbm_pa[i],
					       ring->rx_cbm_gen[i]);
			ring->rx_cbm_va[i] = NULL;
			ring->rx_cbm_pa[i] = 0;
			ring->rx_cbm_gen[i] = 0;
			ring->rx_dmas[i] = 0;
		}
		ring->rx_cbm = false;
	}
	if (ring->rx_paged) {
		struct device *dev = &priv->pdev->dev;
		u32 i;

		for (i = 0; i < ring->buf_count; i++) {
			if (!ring->rx_pages[i])
				continue;
			dma_unmap_page(dev, ring->rx_dmas[i],
				       WAV500_RX_BUF_SIZE, DMA_FROM_DEVICE);
			put_page(ring->rx_pages[i]);
			ring->rx_pages[i] = NULL;
			ring->rx_dmas[i] = 0;
		}
		ring->rx_def_cnt = 0;
		bitmap_zero(ring->rx_def_bm, WAV500_DP_RING_SIZE);
		ring->rx_paged = false;
	}
	if (ring->buf_pool) {
		if (ring->buf_pool_streaming) {
			dma_unmap_single(&priv->pdev->dev, ring->buf_pool_dma,
					 ring->buf_pool_len, DMA_FROM_DEVICE);
			free_pages_exact(ring->buf_pool, ring->buf_pool_len);
			ring->buf_pool_streaming = false;
		} else {
			dma_free_coherent(&priv->pdev->dev, ring->buf_pool_len,
					  ring->buf_pool, ring->buf_pool_dma);
		}
		ring->buf_pool = NULL;
	}
}

static void wav500_populate_rd_pool(struct wav500_priv *priv,
				    u32 rd_base, u32 rd_esz,
				    u32 rd_dma_off, u32 rd_idx_off,
				    u32 start_idx,
				    struct wav500_dp_ring *ring)
{
	u32 i;

	for (i = 0; i < ring->buf_count; i++) {
		u32 entry = rd_base + (start_idx + i) * rd_esz;
		u32 dma = (ring->rx_paged || ring->rx_cbm) ?
			  (u32)ring->rx_dmas[i] :
			  (u32)(ring->buf_pool_dma + i * ring->buf_stride);
		u32 idx_word_off = entry + (rd_idx_off & ~3U);
		u32 val = wav500_r32(priv, idx_word_off);

		if (rd_idx_off & 2U)
			val = (val & 0x0000ffffU) | ((i & 0xffffU) << 16);
		else
			val = (val & 0xffff0000U) | (i & 0xffffU);

		wav500_w32(priv, entry + rd_dma_off, dma);
		wav500_w32(priv, idx_word_off, val);
	}
}

/*
 * Per-station link-death watchdog.
 *
 * The WAV500 firmware owns 802.11 retries/ACKs and never surfaces a per-frame
 * ACK failure to us, so we synthesise the hostapd "low ack" condition that
 * disassoc_low_ack reacts to: if we are actively sending unicast to a station
 * (recent TX within W) yet have heard nothing back from it for longer than T,
 * its link is dead and we ask hostapd to disassoc+let it reassociate. Gating on
 * recent TX to that specific station means idle / power-save clients (which we
 * are not serving) are never touched -- unlike a global inactivity timer.
 *
 * Enabled by default (validated on-device: no false-positive under sustained
 * 25 MB/s download or 45 s idle; recovers a real cutout in ~15 s). Tune the
 * thresholds at runtime via /sys/module/wav500/parameters/ without
 * recompiling; set sta_link_watchdog=0 to disable.
 */
static bool sta_link_watchdog_enable = true;
static uint sta_link_idle_secs = 10;	/* T: sustained unacked TX window before suspect */
static uint sta_link_active_secs = 10;	/* W: unicast TX within this window => served */
static uint sta_link_cooldown_secs = 10;	/* min gap between re-notifying a station */
static uint sta_link_min_tx_pkts = 10;	/* min unacked unicast TX packets since last RX */
static bool sta_link_poll_verify = true;	/* confirm dead via FW POLL_CLIENT(0x0451) */

module_param_named(sta_link_watchdog, sta_link_watchdog_enable, bool, 0644);
MODULE_PARM_DESC(sta_link_watchdog,
		 "Per-station link watchdog: send a low-ack (cfg80211_cqm_pktloss_notify) event when a station we are actively TX-ing to stops RX-ing and fails FW POLL_CLIENT. Default 1/on (set 0 to disable).");
module_param_named(sta_link_idle_secs, sta_link_idle_secs, uint, 0644);
MODULE_PARM_DESC(sta_link_idle_secs,
		 "T: seconds of sustained unacked unicast TX without RX before a station is suspected dead (default 10).");
module_param_named(sta_link_active_secs, sta_link_active_secs, uint, 0644);
MODULE_PARM_DESC(sta_link_active_secs,
		 "W: seconds window in which recent unicast TX marks a station as actively served (default 10).");
module_param_named(sta_link_cooldown_secs, sta_link_cooldown_secs, uint, 0644);
MODULE_PARM_DESC(sta_link_cooldown_secs,
		 "Minimum seconds between repeated low-ack notifications for the same station (default 10).");
module_param_named(sta_link_min_tx_pkts, sta_link_min_tx_pkts, uint, 0644);
MODULE_PARM_DESC(sta_link_min_tx_pkts,
		 "Minimum unicast TX packets sent without any RX before suspecting a dead link (default 10).");
module_param_named(sta_link_poll_verify, sta_link_poll_verify, bool, 0644);
MODULE_PARM_DESC(sta_link_poll_verify,
		 "Verify suspected dead stations via FW POLL_CLIENT(0x0451) before sending low-ack disassoc (default 1/on).");

/* Gated diagnostics (default off). When on, every low-ack notification is
 * preceded by a dump of the dying station's state, the TX-ring/netdev snapshot,
 * the last 10s of received management frames (frame-control word incl. the
 * PwrMgmt bit, plus ADDBA/DELBA), and a deferred firmware POLL_CLIENT (0x0451)
 * liveness reply. Off => zero cost on the datapath.
 */
static bool sta_link_debug;
module_param_named(sta_link_debug, sta_link_debug, bool, 0644);
MODULE_PARM_DESC(sta_link_debug,
		 "Dump per-station link state, TX-ring/netdev snapshot, last 10s of mgmt frames (incl. PwrMgmt bit) and a FW POLL_CLIENT(0x0451) liveness reply before each low-ack notify. Default 0/off.");

static void wav500_sta_link_debug_dump(struct wav500_priv *priv, const u8 *mac,
				       u16 sid, u8 vap_id, unsigned long last_tx,
				       unsigned long last_rx,
				       unsigned long last_notify,
				       struct net_device *ndev,
				       unsigned long now)
{
	unsigned long window = msecs_to_jiffies(10000);
	struct rtnl_link_stats64 st = { };
	u64 now64 = get_jiffies_64();
	unsigned long lf;
	int i;

	pr_info("wav500 DBG sta %pM sid=%u vap=%u ago_tx=%lu ago_rx=%lu ago_notify=%lu\n",
		mac, sid, vap_id,
		(unsigned long)(jiffies_to_msecs(time_after_eq(now, last_tx) ?
						 now - last_tx : 0) / 1000),
		(unsigned long)(jiffies_to_msecs(time_after_eq(now, last_rx) ?
						 now - last_rx : 0) / 1000),
		(unsigned long)(jiffies_to_msecs(last_notify &&
						 time_after_eq(now, last_notify) ?
						 now - last_notify : 0) / 1000));
	if (ndev)
		dev_get_stats(ndev, &st);
	pr_info("wav500 DBG netdev tx_pkts=%llu rx_pkts=%llu tx_drop=%llu rx_drop=%llu | ring tx_data=%u tx_done=%u in_use=%u rx_mgmt=%u rx_data=%u\n",
		st.tx_packets, st.rx_packets, st.tx_dropped, st.rx_dropped,
		priv->tx_data_count, priv->tx_done_count,
		bitmap_weight(priv->tx_ring.in_use, WAV500_DP_RING_SIZE),
		priv->rx_mgmt_count, priv->rx_data_count);

	spin_lock_irqsave(&priv->mgmt_log_lock, lf);
	for (i = 0; i < WAV500_MGMT_LOG_N; i++) {
		u32 slot = (priv->mgmt_log_head - 1 - i) & (WAV500_MGMT_LOG_N - 1);
		const struct wav500_mgmt_evt *e = &priv->mgmt_log[slot];
		unsigned long age_ms;

		if (!e->jiffies || now64 < e->jiffies ||
		    now64 - e->jiffies > window)
			continue;
		age_ms = jiffies_to_msecs((unsigned long)(now64 - e->jiffies));
		if (e->cat)
			pr_info("wav500 DBG mgmt -%lums fc=0x%04x%s ACTION cat=%u act=%u da=%pM sa=%pM\n",
				age_ms, e->fc, (e->fc & 0x1000) ? " PM" : "",
				e->cat, e->act, e->da, e->sa);
		else
			pr_info("wav500 DBG mgmt -%lums fc=0x%04x%s da=%pM sa=%pM\n",
				age_ms, e->fc, (e->fc & 0x1000) ? " PM" : "",
				e->da, e->sa);
	}
	spin_unlock_irqrestore(&priv->mgmt_log_lock, lf);
}

/* Called with priv->tx_lock held so tx_syncp and TX watchdog counters are
 * single-writer serialized across Multi-VAP TX queues.
 */
static void wav500_sta_touch_tx(struct wav500_priv *priv, u8 vap_id,
				u16 sid, u32 len)
{
	int idx = (sid < WAV500_MAX_SID) ?
		  READ_ONCE(priv->sta_by_sid[sid]) : -1;

	if (idx >= 0 && idx < WAV500_MAX_STAS) {
		struct wav500_sta_entry *s = &priv->stas[idx];

		if (smp_load_acquire(&s->used) &&
		    READ_ONCE(s->sid) == sid &&
		    READ_ONCE(s->vap_id) == vap_id) {
			unsigned long now = jiffies;
			unsigned long stamp = now ? now : 1UL;

			WRITE_ONCE(s->last_tx, now);
			if (!READ_ONCE(s->tx_no_rx_since))
				WRITE_ONCE(s->tx_no_rx_since, stamp);
			atomic_add_unless(&s->tx_pkts_since_rx, 1, INT_MAX);
			u64_stats_update_begin(&s->tx_syncp);
			s->tx_packets++;
			u64_stats_add(&s->tx_bytes, len);
			u64_stats_update_end(&s->tx_syncp);
		}
	}
}

static int wav500_sta_touch_rx(struct wav500_priv *priv,
			       u8 hw_vap_id, u8 hw_sid,
			       u32 len, __be16 proto, bool *auth_out)
{
	int idx = (hw_sid < WAV500_MAX_SID) ?
		  READ_ONCE(priv->sta_by_sid[hw_sid]) : -1;

	if (idx >= 0 && idx < WAV500_MAX_STAS) {
		struct wav500_sta_entry *s = &priv->stas[idx];

		if (smp_load_acquire(&s->used) &&
		    READ_ONCE(s->sid) == hw_sid &&
		    READ_ONCE(s->vap_id) == hw_vap_id) {
			bool auth = READ_ONCE(s->authorized);

			if (auth_out)
				*auth_out = auth;
			if (!auth && proto != htons(ETH_P_PAE))
				return hw_vap_id;
			WRITE_ONCE(s->last_rx, jiffies);
			WRITE_ONCE(s->tx_no_rx_since, 0);
			atomic_set(&s->tx_pkts_since_rx, 0);
			u64_stats_update_begin(&s->rx_syncp);
			s->rx_packets++;
			u64_stats_add(&s->rx_bytes, len);
			u64_stats_update_end(&s->rx_syncp);
			return hw_vap_id;
		}
	}
	if (auth_out)
		*auth_out = false;
	return -1;
}

static void wav500_sta_touch_rssi(struct wav500_priv *priv, const u8 *mac,
				  s8 rssi_dbm)
{
	int i;

	for (i = 0; i < WAV500_MAX_STAS; i++) {
		if (smp_load_acquire(&priv->stas[i].used) &&
		    wav500_ether_addr_equal(priv->stas[i].mac, mac)) {
			WRITE_ONCE(priv->stas[i].last_rssi, rssi_dbm);
			return;
		}
	}
}

static struct wav500_vif *wav500_vif_by_vap_strict(struct wav500_priv *priv,
						 u8 vap_id)
{
	struct wav500_vif *vif;

	if (vap_id < WAV500_MAX_VAPS) {
		vif = READ_ONCE(priv->vifs[vap_id]);
		if (vif && vif->ndev)
			return vif;
	}
	return NULL;
}

static void wav500_link_wd_work(struct work_struct *w)
{
	struct wav500_priv *priv = container_of(w, struct wav500_priv, link_wd_work);
	unsigned long flags;
	unsigned long now = jiffies;
	int n, i;

	spin_lock_irqsave(&priv->sta_lock, flags);
	n = min_t(int, priv->link_wd_cand_cnt, WAV500_MAX_STAS);
	spin_unlock_irqrestore(&priv->sta_lock, flags);

	if (!n)
		return;

	if (!READ_ONCE(priv->fw_ready) || !READ_ONCE(priv->radio_on))
		goto done;

	/*
	 * wav500_sta_link_timer() never mutates link_wd_cand[] while
	 * link_wd_cand_cnt > 0, and work_struct runs non-reentrantly, so we
	 * can inspect priv->link_wd_cand[0..n-1] in place without placing a
	 * >1 KiB array on the kernel stack.
	 */
	for (i = 0; i < n; i++) {
		const typeof(priv->link_wd_cand[0]) *c = &priv->link_wd_cand[i];
		struct net_device *ndev;
		u16 cur_sid = 0;
		bool still_stale = false;
		int j;

		/* Re-verify the station is still associated and has not RX'd since queued */
		spin_lock_irqsave(&priv->sta_lock, flags);
		for (j = 0; j < WAV500_MAX_STAS; j++) {
			struct wav500_sta_entry *s = &priv->stas[j];

			if (s->used && s->vap_id == c->vap_id &&
			    s->sid == c->sid &&
			    wav500_ether_addr_equal(s->mac, c->mac)) {
				cur_sid = s->sid;
				if (READ_ONCE(s->last_rx) == c->last_rx &&
				    READ_ONCE(s->tx_no_rx_since) != 0)
					still_stale = true;
				break;
			}
		}
		spin_unlock_irqrestore(&priv->sta_lock, flags);

		if (!still_stale)
			continue;

		if (sta_link_poll_verify) {
			u8 alive = 0;
			int ret;

			ret = wav500_umi_poll_client(priv, c->vap_id,
						     cur_sid, &alive);
			if (ret) {
				/* FW offline/busy: never false-kick a live client */
				continue;
			}
			if (alive) {
				/* Station is alive at L2 (e.g. sleeping phone in PS) */
				spin_lock_irqsave(&priv->sta_lock, flags);
				for (j = 0; j < WAV500_MAX_STAS; j++) {
					struct wav500_sta_entry *s = &priv->stas[j];

					if (s->used && s->vap_id == c->vap_id &&
					    s->sid == c->sid &&
					    wav500_ether_addr_equal(s->mac, c->mac)) {
						WRITE_ONCE(s->tx_no_rx_since, 0);
						atomic_set(&s->tx_pkts_since_rx, 0);
						break;
					}
				}
				spin_unlock_irqrestore(&priv->sta_lock, flags);
				dev_dbg(&priv->pdev->dev,
					"link watchdog: %pM sid=%u alive per FW POLL_CLIENT (skipping kick)\n",
					c->mac, cur_sid);
				continue;
			}
		}

		/* Hold wiphy_lock across VIF lookup, liveness check, debug stats,
		 * and cfg80211_cqm_pktloss_notify() so concurrent del_virtual_intf()
		 * cannot unregister wdev while we notify on it.
		 */
		wiphy_lock(priv->wiphy);
		ndev = NULL;
		if (c->vap_id < WAV500_MAX_VAPS) {
			struct wav500_vif *vif = READ_ONCE(priv->vifs[c->vap_id]);

			if (vif && READ_ONCE(vif->ap_started) &&
			    vif->ndev && netif_running(vif->ndev))
				ndev = vif->ndev;
		}
		if (!ndev) {
			wiphy_unlock(priv->wiphy);
			continue;
		}

		/* Re-verify the station is still associated and stale AFTER
		 * blocking wav500_umi_poll_client() so disconnect/reconnect or
		 * fresh RX during the poll cannot trigger a stale low-ack kick.
		 */
		still_stale = false;
		spin_lock_irqsave(&priv->sta_lock, flags);
		if (READ_ONCE(priv->fw_ready) && READ_ONCE(priv->radio_on)) {
			for (j = 0; j < WAV500_MAX_STAS; j++) {
				struct wav500_sta_entry *s = &priv->stas[j];

				if (s->used && s->vap_id == c->vap_id &&
				    s->sid == c->sid &&
				    wav500_ether_addr_equal(s->mac, c->mac)) {
					if (READ_ONCE(s->authorized) &&
					    READ_ONCE(s->last_rx) == c->last_rx &&
					    READ_ONCE(s->tx_no_rx_since) != 0) {
						unsigned long nstamp = jiffies;

						s->last_notify = nstamp ? nstamp : 1UL;
						still_stale = true;
					}
					break;
				}
			}
		}
		spin_unlock_irqrestore(&priv->sta_lock, flags);
		if (!still_stale) {
			wiphy_unlock(priv->wiphy);
			continue;
		}

		pr_info_ratelimited("wav500 link watchdog: %pM vap=%u sid=%u unacked-TX(%u pkts, >%us) -> low-ack notify\n",
				    c->mac, c->vap_id, cur_sid,
				    c->tx_pkts_since_rx, sta_link_idle_secs);
		if (sta_link_debug)
			wav500_sta_link_debug_dump(priv, c->mac, cur_sid,
						   c->vap_id, c->last_tx,
						   c->last_rx, c->last_notify,
						   ndev, now);
		cfg80211_cqm_pktloss_notify(ndev, c->mac, 0, GFP_KERNEL);
		wiphy_unlock(priv->wiphy);
	}

done:
	spin_lock_irqsave(&priv->sta_lock, flags);
	priv->link_wd_cand_cnt = 0;
	spin_unlock_irqrestore(&priv->sta_lock, flags);
}

static void wav500_sta_link_timer(struct timer_list *t)
{
	struct wav500_priv *priv = container_of(t, struct wav500_priv,
						sta_link_timer);
	unsigned long flags;
	unsigned long now = jiffies;
	unsigned long idle_t = msecs_to_jiffies((u64)sta_link_idle_secs * MSEC_PER_SEC);
	unsigned long active_w = msecs_to_jiffies((u64)sta_link_active_secs * MSEC_PER_SEC);
	unsigned long cooldown = msecs_to_jiffies((u64)sta_link_cooldown_secs * MSEC_PER_SEC);
	u32 min_tx = clamp_t(u32, READ_ONCE(sta_link_min_tx_pkts), 1U, (u32)INT_MAX);
	bool kick_work = false;
	int i;

	/* In DC_MODE_0, unicast RX/TX traffic bypasses the host data rings
	 * (handled directly by DMA1TX/GSWIP-R PAE/CBM DQM), so host-ring
	 * last_rx/tx_pkts_since_rx counters do not reflect real link activity.
	 */
	if (sta_link_watchdog_enable && !wav500_dc_active(priv) &&
	    READ_ONCE(priv->fw_ready) && READ_ONCE(priv->radio_on)) {
		spin_lock_irqsave(&priv->sta_lock, flags);
		if (priv->link_wd_cand_cnt == 0) {
			for (i = 0; i < WAV500_MAX_STAS; i++) {
				struct wav500_sta_entry *s = &priv->stas[i];
				unsigned long tx_start = READ_ONCE(s->tx_no_rx_since);
				u32 tx_pkts = (u32)atomic_read(&s->tx_pkts_since_rx);
				unsigned long last_tx = READ_ONCE(s->last_tx);
				unsigned long last_rx = READ_ONCE(s->last_rx);

				if (!s->used || !READ_ONCE(s->authorized))
					continue;
				/* Require sustained unacked TX burst: at least
				 * min_tx packets spanning >= T seconds AFTER TX
				 * started (so a single packet to a sleeping phone
				 * after idle never triggers an instant kick).
				 */
				if (!tx_start || tx_pkts < min_tx)
					continue;
				if (!time_after(now, tx_start + idle_t))
					continue;
				/* active: we sent unicast to it within the last W */
				if (!time_after(last_tx + active_w, now))
					continue;
				/* idle: we have heard nothing from it for more than T */
				if (!time_after(now, last_rx + idle_t))
					continue;
				/* cooldown: don't re-notify the same station too often */
				if (s->last_notify &&
				    !time_after(now, s->last_notify + cooldown))
					continue;
				if (priv->link_wd_cand_cnt < WAV500_MAX_STAS) {
					int n = priv->link_wd_cand_cnt++;

					memcpy(priv->link_wd_cand[n].mac, s->mac, ETH_ALEN);
					priv->link_wd_cand[n].vap_id = s->vap_id;
					priv->link_wd_cand[n].sid = s->sid;
					priv->link_wd_cand[n].last_tx = last_tx;
					priv->link_wd_cand[n].last_rx = last_rx;
					priv->link_wd_cand[n].last_notify = s->last_notify;
					priv->link_wd_cand[n].tx_no_rx_since = tx_start;
					priv->link_wd_cand[n].tx_pkts_since_rx = tx_pkts;
					kick_work = true;
				}
			}
		}
		spin_unlock_irqrestore(&priv->sta_lock, flags);
	}

	if (kick_work && READ_ONCE(priv->link_wd_work_on) &&
	    !READ_ONCE(priv->removing))
		schedule_work(&priv->link_wd_work);

	if (READ_ONCE(priv->sta_link_timer_on) && !READ_ONCE(priv->removing))
		mod_timer(&priv->sta_link_timer, jiffies + msecs_to_jiffies(1000));
}

static int wav500_dcdp_get_subif(struct net_device *ndev, const u8 *mac,
				 u16 *subif_id, bool is_rx)
{
	struct wav500_vif *vif;
	struct wav500_priv *priv;
	u16 sid = 0;
	bool authorized = false;

	if (!ndev || !mac || !subif_id)
		return -EINVAL;

	vif = netdev_priv(ndev);
	if (!vif || !vif->priv || !READ_ONCE(vif->ap_started))
		return -ENOENT;
	priv = vif->priv;

	if (wav500_sta_find_tx(priv, vif->vap_id, mac, &sid,
			       &authorized) != 0)
		return -ENOENT;
	if (!authorized)
		return -EACCES;

	if (is_rx && sid < WAV500_MAX_SID) {
		int idx = READ_ONCE(priv->sta_by_sid[sid]);

		if (idx >= 0 && idx < WAV500_MAX_STAS) {
			struct wav500_sta_entry *s = &priv->stas[idx];

			if (smp_load_acquire(&s->used) &&
			    READ_ONCE(s->sid) == sid &&
			    READ_ONCE(s->vap_id) == vif->vap_id)
				WRITE_ONCE(s->last_rx, jiffies);
		}
	}

	*subif_id = ((u16)(vif->vap_id & 0xf) << 8) | (sid & 0xffU);
	return 0;
}

static void wav500_dcdp_account_stats(struct net_device *ndev, u16 subif_id,
				      bool is_tx, bool update_netdev,
				      u64 pkts, u64 bytes)
{
	struct wav500_vif *vif;
	struct wav500_priv *priv;
	u8 vap_id = (subif_id >> 8) & 0xfU;
	u16 sid = subif_id & 0xffU;

	if (!ndev || (!pkts && !bytes))
		return;

	vif = netdev_priv(ndev);
	if (!vif || !vif->priv || vif->vap_id != vap_id)
		return;
	priv = vif->priv;

	if (update_netdev && ndev->tstats) {
		struct pcpu_sw_netstats *tstats;

		local_bh_disable();
		tstats = this_cpu_ptr(ndev->tstats);
		u64_stats_update_begin(&tstats->syncp);
		if (is_tx) {
			u64_stats_add(&tstats->tx_packets, pkts);
			u64_stats_add(&tstats->tx_bytes, bytes);
		} else {
			u64_stats_add(&tstats->rx_packets, pkts);
			u64_stats_add(&tstats->rx_bytes, bytes);
		}
		u64_stats_update_end(&tstats->syncp);
		local_bh_enable();
	}

	if (!is_tx && update_netdev)
		atomic64_add(pkts, &priv->dc_pae_rx_pkts);

	if (sid < WAV500_MAX_SID) {
		int idx = READ_ONCE(priv->sta_by_sid[sid]);

		if (idx >= 0 && idx < WAV500_MAX_STAS) {
			struct wav500_sta_entry *s = &priv->stas[idx];

			if (smp_load_acquire(&s->used) &&
			    READ_ONCE(s->sid) == sid &&
			    READ_ONCE(s->vap_id) == vap_id) {
				if (is_tx) {
					atomic64_add(bytes, &s->pae_tx_bytes);
					atomic64_add(pkts, &s->pae_tx_pkts);
				} else {
					atomic64_add(bytes, &s->pae_rx_bytes);
					atomic64_add(pkts, &s->pae_rx_pkts);
					WRITE_ONCE(s->last_rx, jiffies);
				}
			}
		}
	}
}

void wav500_dcdp_bind_vif(struct wav500_vif *vif)
{
	struct wav500_priv *priv;
	struct xrx500_dcdp_port *dcdp;

	if (!vif || !vif->ndev || !vif->priv)
		return;
	priv = vif->priv;
	dcdp = wav500_dc_port(priv);
	if (dcdp)
		xrx500_dcdp_bind_netdev(dcdp, vif->ndev,
					wav500_dcdp_get_subif,
					wav500_dcdp_account_stats);
}

void wav500_dcdp_unbind_vif(struct wav500_vif *vif)
{
	if (!vif || !vif->ndev)
		return;
	xrx500_dcdp_unbind_netdev(vif->ndev);
}

void wav500_dcdp_teardown(struct wav500_priv *priv)
{
	struct xrx500_dcdp_port *port;
	int v;

	port = xchg(&priv->dcdp_port, NULL);
	if (!port)
		return;

	for (v = 0; v < WAV500_MAX_VAPS; v++) {
		struct wav500_vif *vif = READ_ONCE(priv->vifs[v]);

		if (vif)
			wav500_dcdp_unbind_vif(vif);
	}
	xrx500_dcdp_unregister_radio(port);
}

int wav500_dma_init_rings(struct wav500_priv *priv)
{
	struct device *dev = &priv->pdev->dev;
	const u32 data_bytes = WAV500_DP_RING_SIZE * WAV500_DP_HD_SIZE;
	const u32 bss_bytes = WAV500_BSS_RING_SIZE * WAV500_DP_HD_SIZE;
	u32 rd_base, rd_esz, rd_dma_off, rd_idx_off;
	u32 data_rd_cnt, mgmt_rd_cnt;
	int ret;

	if (priv->dp_inited)
		return 0;

	if (!priv->dp_rings_buf) {
		priv->dp_rings_len = ALIGN(data_bytes * 2 + bss_bytes * 2, PAGE_SIZE);
		priv->dp_rings_buf = dma_alloc_coherent(dev, priv->dp_rings_len,
							&priv->dp_rings_dma,
							GFP_KERNEL);
		if (!priv->dp_rings_buf)
			return -ENOMEM;
	}
	memset(priv->dp_rings_buf, 0, priv->dp_rings_len);

	memset(&priv->tx_ring, 0, sizeof(priv->tx_ring));
	memset(&priv->rx_ring, 0, sizeof(priv->rx_ring));
	memset(&priv->bss_tx_ring, 0, sizeof(priv->bss_tx_ring));
	memset(&priv->bss_rx_ring, 0, sizeof(priv->bss_rx_ring));

	priv->tx_ring.count = WAV500_DP_RING_SIZE;
	priv->tx_ring.hds = priv->dp_rings_buf;
	priv->tx_ring.hds_dma = priv->dp_rings_dma;

	priv->rx_ring.count = WAV500_DP_RING_SIZE;
	priv->rx_ring.hds = (void *)((u8 *)priv->dp_rings_buf + data_bytes);
	priv->rx_ring.hds_dma = priv->dp_rings_dma + data_bytes;

	priv->bss_tx_ring.count = WAV500_BSS_RING_SIZE;
	priv->bss_tx_ring.hds = (void *)((u8 *)priv->dp_rings_buf + data_bytes * 2);
	priv->bss_tx_ring.hds_dma = priv->dp_rings_dma + data_bytes * 2;

	priv->bss_rx_ring.count = WAV500_BSS_RING_SIZE;
	priv->bss_rx_ring.hds = (void *)((u8 *)priv->dp_rings_buf + data_bytes * 2 + bss_bytes);
	priv->bss_rx_ring.hds_dma = priv->dp_rings_dma + data_bytes * 2 + bss_bytes;

	wav500_ring_parse_chi(priv, &priv->tx_ring, WAV500_CHI_RING_TX_OFF);
	wav500_ring_parse_chi(priv, &priv->rx_ring, WAV500_CHI_RING_RX_OFF);
	wav500_ring_parse_chi(priv, &priv->bss_tx_ring, WAV500_CHI_RING_BSS_TX_OFF);
	wav500_ring_parse_chi(priv, &priv->bss_rx_ring, WAV500_CHI_RING_BSS_RX_OFF);

	/* Read SHRAM RX RD pool descriptors (CHI + 0xb0..0xc4) */
	rd_base     = wav500_r32(priv, 0xb0);
	rd_esz      = wav500_r32(priv, 0xb4);
	rd_dma_off  = wav500_r32(priv, 0xb8);
	rd_idx_off  = wav500_r32(priv, 0xbc);
	data_rd_cnt = wav500_r32(priv, 0xc0);
	mgmt_rd_cnt = wav500_r32(priv, 0xc4);

	dev_info(dev,
		 "RD pool: base=0x%x esz=%u dma_off=%u idx_off=%u data_cnt=%u mgmt_cnt=%u\n",
		 rd_base, rd_esz, rd_dma_off, rd_idx_off, data_rd_cnt, mgmt_rd_cnt);

	if (!data_rd_cnt || data_rd_cnt > WAV500_DP_RING_SIZE)
		data_rd_cnt = WAV500_DP_RING_SIZE;
	if (!mgmt_rd_cnt || mgmt_rd_cnt > WAV500_BSS_RING_SIZE)
		mgmt_rd_cnt = WAV500_BSS_RING_SIZE;

	if (rd_esz < 8 || (rd_base & 3) || (rd_esz & 3) || (rd_dma_off & 3) ||
	    rd_dma_off > rd_esz - 4 || (rd_idx_off & ~3U) > rd_esz - 4 ||
	    (u64)rd_base + (u64)(data_rd_cnt + mgmt_rd_cnt) * rd_esz >
	    priv->bar0_len) {
		dev_err(dev,
			"RD pool SHRAM bounds/alignment invalid (base=0x%x esz=%u dma_off=%u idx_off=%u cnt=%u+%u bar0=0x%zx)\n",
			rd_base, rd_esz, rd_dma_off, rd_idx_off,
			data_rd_cnt, mgmt_rd_cnt, priv->bar0_len);
		return -EIO;
	}

	/* Data TX uses zero-copy streaming DMA (dma_map_single per skb), so
	 * no 2 MiB coherent buf_pool is needed for tx_ring.
	 * Data RX uses one fixed streaming page per slot so DMA addresses in
	 * SHRAM RD stay constant for FW mode 0 while large payloads (>256 B)
	 * are attached zero-copy via skb_add_rx_frag() and returned to FW once
	 * page_ref_count() drops back to 1.
	 */
	priv->tx_ring.buf_stride = WAV500_RX_BUF_SIZE;
	if (priv->dc_enabled) {
		/* DC_MODE_0: fixed streaming RX pages owned by WAV500 + DMA1TX */
		ret = wav500_ring_alloc_rx_pages(priv, &priv->rx_ring, data_rd_cnt);
	} else if (rx_cbm_enable && priv->is_5ghz && xrx500_cbm_zc_available()) {
		ret = wav500_ring_alloc_rx_cbm(priv, &priv->rx_ring, data_rd_cnt);
		if (ret)
			ret = wav500_ring_alloc_rx_pages(priv, &priv->rx_ring, data_rd_cnt);
	} else {
		ret = wav500_ring_alloc_rx_pages(priv, &priv->rx_ring, data_rd_cnt);
	}
	if (ret)
		goto err_free;
	ret = wav500_ring_alloc_pool(priv, &priv->bss_tx_ring, WAV500_BSS_BUF_SIZE, WAV500_BSS_RING_SIZE);
	if (ret)
		goto err_free;
	ret = wav500_ring_alloc_pool(priv, &priv->bss_rx_ring, WAV500_BSS_BUF_SIZE, mgmt_rd_cnt);
	if (ret)
		goto err_free;

	if (priv->dc_enabled) {
		struct xrx500_dcdp_port *dcdp = NULL;
		u32 ep = priv->is_5ghz ? XRX500_DCDP_EP_WLAN0 :
					 XRX500_DCDP_EP_WLAN1;
		u32 umt_dst;

		if (!priv->bar0_phys || !priv->rx_ring.doorbell_off ||
		    priv->tx_ring.doorbell_off != priv->rx_ring.doorbell_off + 4U) {
			dev_err(dev,
				"DC_MODE_0 counter layout mismatch: bar0=%pa rx_db=0x%x tx_db=0x%x\n",
				&priv->bar0_phys, priv->rx_ring.doorbell_off,
				priv->tx_ring.doorbell_off);
			ret = -EINVAL;
			goto err_free;
		}
		umt_dst = (u32)(priv->bar0_phys + priv->rx_ring.doorbell_off);
		ret = xrx500_dcdp_register_radio(ep,
						 priv->primary_vif ?
						 priv->primary_vif->ndev : NULL,
						 umt_dst, data_rd_cnt,
						 &dcdp);
		if (ret) {
			dev_err(dev,
				"DC_MODE_0 register_radio(ep=%u, umt_dst=0x%08x) failed: %d\n",
				ep, umt_dst, ret);
			goto err_free;
		}
		WRITE_ONCE(priv->dcdp_port, dcdp);
	}

	/* Populate SHRAM RD pool with coherent RX data & BSS/mgmt buffers */
	if (rd_base && rd_esz) {
		wav500_populate_rd_pool(priv, rd_base, rd_esz, rd_dma_off,
					rd_idx_off, 0, &priv->rx_ring);
		wav500_populate_rd_pool(priv, rd_base, rd_esz, rd_dma_off,
					rd_idx_off, data_rd_cnt, &priv->bss_rx_ring);
	}

	wmb();
	ret = wav500_umi_data_path_init(priv);
	if (ret)
		goto err_free;

	if (wav500_dc_active(priv)) {
		int v;

		for (v = 0; v < WAV500_MAX_VAPS; v++) {
			struct wav500_vif *vif = READ_ONCE(priv->vifs[v]);

			if (vif)
				wav500_dcdp_bind_vif(vif);
		}
	}

	dev_info(dev,
		 "DP rings ready: tx_db=0x%x rx_db=0x%x bss_tx_db=0x%x bss_rx_db=0x%x\n",
		 priv->tx_ring.doorbell_off, priv->rx_ring.doorbell_off,
		 priv->bss_tx_ring.doorbell_off, priv->bss_rx_ring.doorbell_off);
	return 0;

err_free:
	wav500_dma_cleanup_rings(priv);
	return ret;
}

void wav500_dma_start_watchdog(struct wav500_priv *priv)
{
	if (READ_ONCE(priv->link_wd_work_on))
		return;
	INIT_WORK(&priv->link_wd_work, wav500_link_wd_work);
	priv->link_wd_cand_cnt = 0;
	WRITE_ONCE(priv->link_wd_work_on, true);
	WRITE_ONCE(priv->sta_link_timer_on, true);
	timer_setup(&priv->sta_link_timer, wav500_sta_link_timer, 0);
	mod_timer(&priv->sta_link_timer, jiffies + msecs_to_jiffies(1000));
}

void wav500_dma_stop_watchdog(struct wav500_priv *priv)
{
	if (READ_ONCE(priv->sta_link_timer_on)) {
		WRITE_ONCE(priv->sta_link_timer_on, false);
		timer_shutdown_sync(&priv->sta_link_timer);
	}
	if (READ_ONCE(priv->link_wd_work_on)) {
		WRITE_ONCE(priv->link_wd_work_on, false);
		cancel_work_sync(&priv->link_wd_work);
	}
}

void wav500_dma_quiesce(struct wav500_priv *priv)
{
	unsigned long flags;

	/* Serialize dp_irq_enabled=false & IRQ_MASK update against hardirq and
	 * NAPI poll completion, then serialize dp_inited=false against TX/BSS-TX.
	 */
	spin_lock_irqsave(&priv->irq_mask_lock, flags);
	priv->dp_irq_enabled = false;
	wav500_w32(priv, WAV500_IRQ_MASK, READ_ONCE(priv->fw_ready) ? 0x20 : 0);
	(void)wav500_r32(priv, WAV500_IRQ_MASK);
	spin_unlock_irqrestore(&priv->irq_mask_lock, flags);

	spin_lock_irqsave(&priv->tx_lock, flags);
	WRITE_ONCE(priv->dp_inited, false);
	priv->tx_ring.tx_pending_db = 0;
	spin_unlock_irqrestore(&priv->tx_lock, flags);

	spin_lock_bh(&priv->dp_lock);
	spin_unlock_bh(&priv->dp_lock);

	/* napi_synchronize() loops forever while NAPI_STATE_SCHED is held by
	 * a disabled NAPI (after netif_napi_add() or napi_disable()); only
	 * synchronize while open_vifs > 0 (NAPI enabled) under napi_lock.
	 */
	mutex_lock(&priv->napi_lock);
	if (priv->napi_dev && priv->open_vifs > 0)
		napi_synchronize(&priv->napi);
	mutex_unlock(&priv->napi_lock);
}

void wav500_dma_cleanup_rings(struct wav500_priv *priv)
{
	wav500_dma_stop_watchdog(priv);
	wav500_dma_quiesce(priv);
	wav500_dcdp_teardown(priv);

	{
		u32 i;

		for (i = 0; i < WAV500_DP_RING_SIZE; i++) {
			struct sk_buff *skb = priv->tx_ring.tx_skbs[i];

			if (skb) {
				dma_unmap_single(&priv->pdev->dev,
						 priv->tx_ring.tx_dmas[i],
						 priv->tx_ring.tx_lens[i],
						 DMA_TO_DEVICE);
				dev_kfree_skb_any(skb);
				priv->tx_ring.tx_skbs[i] = NULL;
				priv->tx_ring.tx_dmas[i] = 0;
				priv->tx_ring.tx_lens[i] = 0;
			}
		}
		priv->tx_ring.in_use_cnt = 0;
		priv->tx_ring.alloc_hint = 0;
		priv->bss_tx_ring.in_use_cnt = 0;
		bitmap_zero(priv->tx_ring.in_use, WAV500_DP_RING_SIZE);
		bitmap_zero(priv->bss_tx_ring.in_use, WAV500_BSS_RING_SIZE);
	}
	wav500_ring_free_pool(priv, &priv->tx_ring);
	wav500_ring_free_pool(priv, &priv->rx_ring);
	wav500_ring_free_pool(priv, &priv->bss_tx_ring);
	wav500_ring_free_pool(priv, &priv->bss_rx_ring);
}

void wav500_dma_enable_irqs(struct wav500_priv *priv)
{
	unsigned long flags;

	if (!READ_ONCE(priv->dp_inited))
		return;
	spin_lock_irqsave(&priv->irq_mask_lock, flags);
	if (READ_ONCE(priv->dp_inited) && READ_ONCE(priv->fw_ready) &&
	    READ_ONCE(priv->irq_requested)) {
		priv->dp_irq_enabled = true;
		wav500_w32(priv, WAV500_IRQ_MASK,
			   0x20U | wav500_dp_irq_bits(priv));
	}
	spin_unlock_irqrestore(&priv->irq_mask_lock, flags);
}

int wav500_sta_find_sid(struct wav500_priv *priv, u8 vap_id, const u8 *mac,
			u16 *sid_out)
{
	unsigned long flags;
	int i;

	spin_lock_irqsave(&priv->sta_lock, flags);
	for (i = 0; i < WAV500_MAX_STAS; i++) {
		if (priv->stas[i].used && priv->stas[i].vap_id == vap_id &&
		    wav500_ether_addr_equal(priv->stas[i].mac, mac)) {
			*sid_out = priv->stas[i].sid;
			spin_unlock_irqrestore(&priv->sta_lock, flags);
			return 0;
		}
	}
	spin_unlock_irqrestore(&priv->sta_lock, flags);
	return -ENOENT;
}

int wav500_sta_find_tx(struct wav500_priv *priv, u8 vap_id, const u8 *mac,
		       u16 *sid_out, bool *auth_out)
{
	int i;

	/* Lockless hot-path scan paired with smp_store_release() in
	 * wav500_sta_register() and synchronize_net() in wav500_sta_unregister().
	 */
	for (i = 0; i < WAV500_MAX_STAS; i++) {
		if (!smp_load_acquire(&priv->stas[i].used))
			continue;
		if (READ_ONCE(priv->stas[i].vap_id) == vap_id &&
		    wav500_ether_addr_equal(priv->stas[i].mac, mac)) {
			*sid_out = READ_ONCE(priv->stas[i].sid);
			if (auth_out)
				*auth_out = READ_ONCE(priv->stas[i].authorized);
			return 0;
		}
	}
	return -ENOENT;
}

int wav500_sta_register(struct wav500_priv *priv, const u8 *mac, u16 sid,
			u8 vap_id, bool authorized)
{
	unsigned long flags;
	int i, free_idx = -1;

	if (sid >= WAV500_MAX_SID || sid == 0x80)
		return -EINVAL;

	spin_lock_irqsave(&priv->sta_lock, flags);
	if (priv->sta_by_sid[sid] >= 0) {
		int cur = priv->sta_by_sid[sid];

		if (cur < WAV500_MAX_STAS && priv->stas[cur].used &&
		    !(priv->stas[cur].vap_id == vap_id &&
		      wav500_ether_addr_equal(priv->stas[cur].mac, mac))) {
			spin_unlock_irqrestore(&priv->sta_lock, flags);
			return -EEXIST;
		}
	}
	for (i = 0; i < WAV500_MAX_STAS; i++) {
		if (priv->stas[i].used && priv->stas[i].vap_id == vap_id &&
		    wav500_ether_addr_equal(priv->stas[i].mac, mac)) {
			u16 old_sid = priv->stas[i].sid;
			bool was_authorized = priv->stas[i].authorized;

			if (old_sid < WAV500_MAX_SID &&
			    priv->sta_by_sid[old_sid] == i)
				WRITE_ONCE(priv->sta_by_sid[old_sid], -1);
			WRITE_ONCE(priv->stas[i].sid, sid);
			WRITE_ONCE(priv->stas[i].authorized, authorized);
			priv->stas[i].connected_jiffies = jiffies;
			WRITE_ONCE(priv->stas[i].last_rx, jiffies);
			WRITE_ONCE(priv->stas[i].last_tx, jiffies);
			WRITE_ONCE(priv->stas[i].tx_no_rx_since, 0);
			atomic_set(&priv->stas[i].tx_pkts_since_rx, 0);
			priv->stas[i].last_notify = 0;
			priv->stas[i].last_poll_jiffies = 0;
			/* Do not race u64_stats_update_begin() against active
			 * TX/NAPI writers on an already-live entry (32-bit
			 * seqcount requires single writer); leave byte/packet
			 * counters monotonic on in-place SID refresh.
			 */
			WRITE_ONCE(priv->stas[i].last_rssi, 0);
			priv->stas[i].signal_avg = 0;
			priv->stas[i].tx_rate_valid = false;
			priv->stas[i].rx_rate_valid = false;
			memset(priv->stas[i].fw_cntrs, 0,
			       sizeof(priv->stas[i].fw_cntrs));
			smp_wmb();
			WRITE_ONCE(priv->sta_by_sid[sid], i);
			spin_unlock_irqrestore(&priv->sta_lock, flags);
			{
				struct xrx500_dcdp_port *dcdp = wav500_dc_port(priv);
				struct net_device *ndev =
					(vap_id < WAV500_MAX_VAPS &&
					 priv->vifs[vap_id]) ?
					priv->vifs[vap_id]->ndev : NULL;

				if (dcdp && (old_sid != sid ||
					     (was_authorized && !authorized))) {
					synchronize_net();
					xrx500_dcdp_flush_subif(dcdp,
								((u16)(vap_id & 0xf) << 8) |
								(old_sid & 0xffU));
				}
				if (dcdp && ndev && authorized)
					xrx500_dcdp_sta_authorized(dcdp, ndev,
								   mac,
								   ((u16)(vap_id & 0xf) << 8) |
								   (sid & 0xffU));
			}
			return 0;
		}
		if (!priv->stas[i].used && free_idx < 0)
			free_idx = i;
	}
	if (free_idx < 0) {
		spin_unlock_irqrestore(&priv->sta_lock, flags);
		return -ENOSPC;
	}
	memcpy(priv->stas[free_idx].mac, mac, ETH_ALEN);
	priv->stas[free_idx].sid = sid;
	priv->stas[free_idx].vap_id = vap_id;
	WRITE_ONCE(priv->stas[free_idx].authorized, authorized);
	priv->stas[free_idx].connected_jiffies = jiffies;
	WRITE_ONCE(priv->stas[free_idx].last_rx, jiffies);
	WRITE_ONCE(priv->stas[free_idx].last_tx, jiffies);
	WRITE_ONCE(priv->stas[free_idx].tx_no_rx_since, 0);
	atomic_set(&priv->stas[free_idx].tx_pkts_since_rx, 0);
	priv->stas[free_idx].last_notify = 0;
	priv->stas[free_idx].last_poll_jiffies = 0;
	u64_stats_update_begin(&priv->stas[free_idx].rx_syncp);
	u64_stats_set(&priv->stas[free_idx].rx_bytes, 0);
	WRITE_ONCE(priv->stas[free_idx].rx_packets, 0);
	u64_stats_update_end(&priv->stas[free_idx].rx_syncp);
	u64_stats_update_begin(&priv->stas[free_idx].tx_syncp);
	u64_stats_set(&priv->stas[free_idx].tx_bytes, 0);
	WRITE_ONCE(priv->stas[free_idx].tx_packets, 0);
	u64_stats_update_end(&priv->stas[free_idx].tx_syncp);
	atomic64_set(&priv->stas[free_idx].pae_rx_bytes, 0);
	atomic64_set(&priv->stas[free_idx].pae_rx_pkts, 0);
	atomic64_set(&priv->stas[free_idx].pae_tx_bytes, 0);
	atomic64_set(&priv->stas[free_idx].pae_tx_pkts, 0);
	WRITE_ONCE(priv->stas[free_idx].last_rssi, 0);
	priv->stas[free_idx].signal_avg = 0;
	priv->stas[free_idx].tx_rate_valid = false;
	priv->stas[free_idx].rx_rate_valid = false;
	memset(priv->stas[free_idx].fw_cntrs, 0,
	       sizeof(priv->stas[free_idx].fw_cntrs));
	smp_store_release(&priv->stas[free_idx].used, true);
	if (sid < WAV500_MAX_SID)
		WRITE_ONCE(priv->sta_by_sid[sid], free_idx);
	spin_unlock_irqrestore(&priv->sta_lock, flags);
	if (authorized) {
		struct xrx500_dcdp_port *dcdp = wav500_dc_port(priv);
		struct net_device *ndev =
			(vap_id < WAV500_MAX_VAPS && priv->vifs[vap_id]) ?
			priv->vifs[vap_id]->ndev : NULL;

		if (dcdp && ndev)
			xrx500_dcdp_sta_authorized(dcdp, ndev, mac,
						   ((u16)(vap_id & 0xf) << 8) |
						   (sid & 0xffU));
	}
	return 0;
}

int wav500_sta_set_authorized(struct wav500_priv *priv, u8 vap_id,
			      const u8 *mac, bool authorized)
{
	struct xrx500_dcdp_port *dcdp;
	unsigned long flags;
	bool was_authorized = false;
	u16 sid = 0;
	int i;

	spin_lock_irqsave(&priv->sta_lock, flags);
	for (i = 0; i < WAV500_MAX_STAS; i++) {
		if (priv->stas[i].used && priv->stas[i].vap_id == vap_id &&
		    wav500_ether_addr_equal(priv->stas[i].mac, mac)) {
			was_authorized = priv->stas[i].authorized;
			sid = priv->stas[i].sid;
			WRITE_ONCE(priv->stas[i].authorized, authorized);
			spin_unlock_irqrestore(&priv->sta_lock, flags);
			if (was_authorized && !authorized) {
				/* Drain lockless TX/subif lookups and evict
				 * hardware PAE flows so a deauthorized STA
				 * cannot continue passing offloaded traffic.
				 */
				synchronize_net();
				dcdp = wav500_dc_port(priv);
				if (dcdp)
					xrx500_dcdp_flush_subif(dcdp,
								((u16)(vap_id & 0xf) << 8) |
								(sid & 0xffU));
			} else if (!was_authorized && authorized) {
				struct net_device *ndev =
					(vap_id < WAV500_MAX_VAPS &&
					 priv->vifs[vap_id]) ?
					priv->vifs[vap_id]->ndev : NULL;

				dcdp = wav500_dc_port(priv);
				if (dcdp && ndev)
					xrx500_dcdp_sta_authorized(dcdp, ndev,
								   mac,
								   ((u16)(vap_id & 0xf) << 8) |
								   (sid & 0xffU));
			}
			return 0;
		}
	}
	spin_unlock_irqrestore(&priv->sta_lock, flags);
	return -ENOENT;
}

void wav500_sta_unregister(struct wav500_priv *priv, u8 vap_id, const u8 *mac)
{
	unsigned long flags;
	bool removed = false;
	int i;

	spin_lock_irqsave(&priv->sta_lock, flags);
	for (i = 0; i < WAV500_MAX_STAS; i++) {
		if (priv->stas[i].used && priv->stas[i].vap_id == vap_id &&
		    wav500_ether_addr_equal(priv->stas[i].mac, mac)) {
			u16 old_sid = priv->stas[i].sid;

			if (old_sid < WAV500_MAX_SID &&
			    priv->sta_by_sid[old_sid] == i)
				WRITE_ONCE(priv->sta_by_sid[old_sid], -1);
			WRITE_ONCE(priv->stas[i].authorized, false);
			WRITE_ONCE(priv->stas[i].used, false);
			removed = true;
			break;
		}
	}
	spin_unlock_irqrestore(&priv->sta_lock, flags);

	/* Wait for in-flight lockless BH/RCU readers/writers before slot reuse */
	if (removed)
		synchronize_net();
}

/* Mark all STAs unauthorized in hardirq on MAC_FATAL while preserving used/MAC
 * entries so wav500_fatal_work() can snapshot them and notify hostapd via
 * synthetic RX Deauth before clearing the table.
 */
void wav500_sta_deauth_all_atomic(struct wav500_priv *priv)
{
	unsigned long flags;
	int i;

	spin_lock_irqsave(&priv->sta_lock, flags);
	for (i = 0; i < WAV500_MAX_STAS; i++)
		WRITE_ONCE(priv->stas[i].authorized, false);
	spin_unlock_irqrestore(&priv->sta_lock, flags);
}

void wav500_sta_clear_all_atomic(struct wav500_priv *priv)
{
	unsigned long flags;
	int i;

	spin_lock_irqsave(&priv->sta_lock, flags);
	for (i = 0; i < WAV500_MAX_STAS; i++) {
		WRITE_ONCE(priv->stas[i].authorized, false);
		WRITE_ONCE(priv->stas[i].used, false);
	}
	for (i = 0; i < WAV500_MAX_SID; i++)
		WRITE_ONCE(priv->sta_by_sid[i], -1);
	spin_unlock_irqrestore(&priv->sta_lock, flags);
}

int wav500_sta_snapshot_vap(struct wav500_priv *priv, u8 vap_id,
			    u8 (*macs)[ETH_ALEN], u16 *sids, int max_count)
{
	unsigned long flags;
	int i, n = 0;

	spin_lock_irqsave(&priv->sta_lock, flags);
	for (i = 0; i < WAV500_MAX_STAS && n < max_count; i++) {
		if (priv->stas[i].used && priv->stas[i].vap_id == vap_id) {
			memcpy(macs[n], priv->stas[i].mac, ETH_ALEN);
			sids[n] = priv->stas[i].sid;
			n++;
		}
	}
	spin_unlock_irqrestore(&priv->sta_lock, flags);
	return n;
}

static void wav500_fill_rate_info(struct rate_info *ri, u8 mode, u8 cbw,
				  u8 scp, u8 mcs, u8 nss)
{
	static const u16 rates_ag[8] = { 60, 90, 120, 180, 240, 360, 480, 540 };
	static const u16 rates_b[8]  = { 10, 20, 55, 110, 10, 20, 55, 110 };

	memset(ri, 0, sizeof(*ri));
	ri->bw = (cbw == 2) ? RATE_INFO_BW_80 :
		 (cbw == 1) ? RATE_INFO_BW_40 : RATE_INFO_BW_20;

	if (mode == 3) {
		ri->flags = RATE_INFO_FLAGS_VHT_MCS |
			    (scp ? RATE_INFO_FLAGS_SHORT_GI : 0);
		ri->mcs = min_t(u8, mcs, 9);
		ri->nss = clamp_t(u8, nss, 1, 4);
	} else if (mode == 2) {
		ri->flags = RATE_INFO_FLAGS_MCS |
			    (scp ? RATE_INFO_FLAGS_SHORT_GI : 0);
		ri->mcs = min_t(u8, mcs, 31);
		if (ri->bw == RATE_INFO_BW_80)
			ri->bw = RATE_INFO_BW_40;
	} else if (mode == 1) {
		ri->legacy = rates_b[mcs & 7];
	} else {
		ri->legacy = rates_ag[mcs & 7];
	}
}

static void wav500_sta_populate_sinfo(const struct wav500_sta_entry *s,
				      struct station_info *sinfo)
{
	unsigned long now = jiffies;
	unsigned long last_rx = READ_ONCE(s->last_rx);
	s8 rssi = READ_ONCE(s->last_rssi);
	unsigned int start;

	sinfo->filled = BIT_ULL(NL80211_STA_INFO_INACTIVE_TIME) |
			BIT_ULL(NL80211_STA_INFO_CONNECTED_TIME) |
			BIT_ULL(NL80211_STA_INFO_RX_PACKETS) |
			BIT_ULL(NL80211_STA_INFO_TX_PACKETS) |
			BIT_ULL(NL80211_STA_INFO_RX_BYTES64) |
			BIT_ULL(NL80211_STA_INFO_TX_BYTES64);
	sinfo->inactive_time = jiffies_to_msecs(time_after_eq(now, last_rx) ?
						now - last_rx : 0);
	sinfo->connected_time = (u32)((time_after_eq(now, s->connected_jiffies) ?
				       now - s->connected_jiffies : 0) / HZ);
	do {
		start = u64_stats_fetch_begin(&s->rx_syncp);
		sinfo->rx_packets = READ_ONCE(s->rx_packets);
		sinfo->rx_bytes = u64_stats_read(&s->rx_bytes);
	} while (u64_stats_fetch_retry(&s->rx_syncp, start));
	sinfo->rx_packets += (u32)atomic64_read(&s->pae_rx_pkts);
	sinfo->rx_bytes += (u64)atomic64_read(&s->pae_rx_bytes);
	do {
		start = u64_stats_fetch_begin(&s->tx_syncp);
		sinfo->tx_packets = READ_ONCE(s->tx_packets);
		sinfo->tx_bytes = u64_stats_read(&s->tx_bytes);
	} while (u64_stats_fetch_retry(&s->tx_syncp, start));
	sinfo->tx_packets += (u32)atomic64_read(&s->pae_tx_pkts);
	sinfo->tx_bytes += (u64)atomic64_read(&s->pae_tx_bytes);
	if (rssi) {
		sinfo->filled |= BIT_ULL(NL80211_STA_INFO_SIGNAL);
		sinfo->signal = rssi;
	}
	if (s->signal_avg) {
		sinfo->filled |= BIT_ULL(NL80211_STA_INFO_SIGNAL_AVG);
		sinfo->signal_avg = s->signal_avg;
	}
	if (s->tx_rate_valid) {
		wav500_fill_rate_info(&sinfo->txrate, s->tx_mode, s->tx_cbw,
				      s->tx_scp, s->tx_mcs, s->tx_nss);
		sinfo->filled |= BIT_ULL(NL80211_STA_INFO_TX_BITRATE);
	}
	if (s->rx_rate_valid) {
		if (s->rx_rate_type == 0) {
			memset(&sinfo->rxrate, 0, sizeof(sinfo->rxrate));
			sinfo->rxrate.legacy = s->rx_rate_raw;
		} else {
			u16 r = s->rx_rate_raw;
			u8 mode = r & 3;
			u8 mcs = (r >> 2) & 0x3f;
			u8 cbw = (r >> 8) & 3;
			u8 scp = (r >> 10) & 1;
			u8 nss = (r >> 12) & 0xf;

			wav500_fill_rate_info(&sinfo->rxrate, mode, cbw, scp,
					      mcs, nss ? nss : 1);
		}
		sinfo->filled |= BIT_ULL(NL80211_STA_INFO_RX_BITRATE);
	}
}

/*
 * In DC_MODE_0, unicast RX traffic bypasses the host RX ring so s->last_rx
 * does not advance during purely hardware-offloaded flows. Both get_station()
 * and dump_station() (OpenWrt hostapd queries inactivity via NLM_F_DUMP on
 * NL80211_CMD_GET_STATION!) must probe the STA at L2 via POLL_CLIENT when
 * inactive_time >= 60s and refresh last_rx if the STA ACKs.
 */
static bool wav500_sta_should_dc_poll_locked(struct wav500_priv *priv,
					     struct wav500_sta_entry *s,
					     const struct station_info *sinfo,
					     u16 *poll_sid_out)
{
	unsigned long now = jiffies;

	if (!wav500_dc_active(priv) || !READ_ONCE(s->authorized) ||
	    sinfo->inactive_time < 60000U)
		return false;

	if (s->last_poll_jiffies &&
	    time_before(now, s->last_poll_jiffies + msecs_to_jiffies(5000U)))
		return false;

	s->last_poll_jiffies = now ? now : 1UL;
	*poll_sid_out = s->sid;
	return true;
}

static void wav500_sta_dc_poll_refresh(struct wav500_priv *priv, u8 vap_id,
				       const u8 *mac, u16 poll_sid,
				       struct station_info *sinfo)
{
	unsigned long flags;
	u8 alive = 0;
	int i;

	if (!READ_ONCE(priv->fw_ready) || !READ_ONCE(priv->radio_on))
		return;

	if (wav500_umi_poll_client(priv, vap_id, poll_sid, &alive) == 0 &&
	    alive) {
		unsigned long now = jiffies;

		spin_lock_irqsave(&priv->sta_lock, flags);
		for (i = 0; i < WAV500_MAX_STAS; i++) {
			if (priv->stas[i].used &&
			    priv->stas[i].vap_id == vap_id &&
			    priv->stas[i].sid == poll_sid &&
			    wav500_ether_addr_equal(priv->stas[i].mac, mac)) {
				WRITE_ONCE(priv->stas[i].last_rx, now);
				/* Back off 30s after a successful probe */
				priv->stas[i].last_poll_jiffies =
					(now + msecs_to_jiffies(25000U)) ?: 1UL;
				wav500_sta_populate_sinfo(&priv->stas[i], sinfo);
				break;
			}
		}
		spin_unlock_irqrestore(&priv->sta_lock, flags);
	}
}

int wav500_sta_fill_sinfo(struct wav500_priv *priv, u8 vap_id, const u8 *mac,
			  struct station_info *sinfo)
{
	unsigned long flags;
	bool need_poll = false;
	u16 poll_sid = 0;
	int i;

	wav500_stats_poll(priv);

	spin_lock_irqsave(&priv->sta_lock, flags);
	for (i = 0; i < WAV500_MAX_STAS; i++) {
		if (priv->stas[i].used && priv->stas[i].vap_id == vap_id &&
		    wav500_ether_addr_equal(priv->stas[i].mac, mac)) {
			wav500_sta_populate_sinfo(&priv->stas[i], sinfo);
			need_poll = wav500_sta_should_dc_poll_locked(
				priv, &priv->stas[i], sinfo, &poll_sid);
			spin_unlock_irqrestore(&priv->sta_lock, flags);
			if (need_poll)
				wav500_sta_dc_poll_refresh(priv, vap_id, mac,
							   poll_sid, sinfo);
			return 0;
		}
	}
	spin_unlock_irqrestore(&priv->sta_lock, flags);
	return -ENOENT;
}

int wav500_sta_dump_idx(struct wav500_priv *priv, u8 vap_id, int idx,
			u8 *mac_out, struct station_info *sinfo)
{
	unsigned long flags;
	bool need_poll = false;
	u16 poll_sid = 0;
	int i, seen = 0;

	if (idx == 0)
		wav500_stats_poll(priv);

	spin_lock_irqsave(&priv->sta_lock, flags);
	for (i = 0; i < WAV500_MAX_STAS; i++) {
		if (!priv->stas[i].used || priv->stas[i].vap_id != vap_id)
			continue;
		if (seen == idx) {
			memcpy(mac_out, priv->stas[i].mac, ETH_ALEN);
			wav500_sta_populate_sinfo(&priv->stas[i], sinfo);
			need_poll = wav500_sta_should_dc_poll_locked(
				priv, &priv->stas[i], sinfo, &poll_sid);
			spin_unlock_irqrestore(&priv->sta_lock, flags);
			if (need_poll)
				wav500_sta_dc_poll_refresh(priv, vap_id,
							   mac_out, poll_sid,
							   sinfo);
			return 0;
		}
		seen++;
	}
	spin_unlock_irqrestore(&priv->sta_lock, flags);
	return -ENOENT;
}

/* Return 1 if delivered via CBM zero-copy, 0 to fall back to copy path,
 * or negative errno if the frame was already accounted/dropped.
 */
static inline __be16 wav500_eth_inner_proto(const u8 *data, size_t len)
{
	__be16 proto = get_unaligned((const __be16 *)(data + 2 * ETH_ALEN));
	size_t off = 2 * ETH_ALEN;

	while (eth_type_vlan(proto) && len >= off + 6) {
		off += 4;
		proto = get_unaligned((const __be16 *)(data + off));
	}
	return proto;
}

static int wav500_deliver_eth_cbm_zc(struct wav500_priv *priv,
				     u8 hw_vap_id, u8 hw_sid,
				     void *seg_va, u32 off, size_t len)
{
	const u8 *data = (const u8 *)seg_va + XRX500_CBM_ZC_RX_OFFSET + off;
	struct wav500_vif *vif;
	struct net_device *ndev;
	struct sk_buff *skb;
	__be16 proto;
	bool authorized = false;
	int vap_id;

	if (len < ETH_HLEN || len > XRX500_CBM_ZC_RX_MAX_LEN ||
	    XRX500_CBM_ZC_RX_OFFSET + off + len >
	    SKB_WITH_OVERHEAD(XRX500_CBM_ZC_SEG_SIZE))
		return 0;

	proto = wav500_eth_inner_proto(data, len);
	vap_id = wav500_sta_touch_rx(priv, hw_vap_id, hw_sid, (u32)len, proto,
				     &authorized);
	vif = wav500_vif_by_vap_strict(priv, hw_vap_id);
	if (!vif && READ_ONCE(priv->test_ap_active))
		vif = READ_ONCE(priv->primary_vif);
	if (!vif || !vif->ndev)
		return -ENOENT;
	ndev = vif->ndev;

	if ((vap_id < 0 && !READ_ONCE(priv->test_ap_active)) ||
	    (vap_id >= 0 && !authorized && proto != htons(ETH_P_PAE))) {
		dev_core_stats_rx_dropped_inc(ndev);
		return -EACCES;
	}

	skb = build_skb(seg_va, XRX500_CBM_ZC_SEG_SIZE);
	if (unlikely(!skb)) {
		dev_core_stats_rx_dropped_inc(ndev);
		return -ENOMEM;
	}
	/* Prevent GRO / TCP coalescing from stealing this CBM segment into
	 * shinfo->frags[] (which would bypass skb_free_head() and underflow
	 * the reserved CBM page refcount).
	 */
	skb->head_frag = 0;
	skb_reserve(skb, XRX500_CBM_ZC_RX_OFFSET + off);
	skb_put(skb, len);
	skb->protocol = eth_type_trans(skb, ndev);
	dev_sw_netstats_rx_add(ndev, len);
	priv->rx_data_count++;
	napi_gro_receive(&priv->napi, skb);
	return 1;
}

static int wav500_deliver_eth_zc(struct wav500_priv *priv,
				 u8 hw_vap_id, u8 hw_sid,
				 struct page *page, u32 off, size_t len)
{
	const u8 *data = (const u8 *)page_address(page) + off;
	struct wav500_vif *vif;
	struct net_device *ndev;
	struct sk_buff *skb;
	__be16 proto;
	bool authorized = false;
	int vap_id;

	if (len <= WAV500_RX_HDR_COPY || len > WAV500_RX_BUF_SIZE)
		return 0;

	proto = wav500_eth_inner_proto(data, len);
	vap_id = wav500_sta_touch_rx(priv, hw_vap_id, hw_sid, (u32)len, proto,
				     &authorized);
	vif = wav500_vif_by_vap_strict(priv, hw_vap_id);
	if (!vif && READ_ONCE(priv->test_ap_active))
		vif = READ_ONCE(priv->primary_vif);
	if (!vif || !vif->ndev)
		return -ENOENT;
	ndev = vif->ndev;

	if ((vap_id < 0 && !READ_ONCE(priv->test_ap_active)) ||
	    (vap_id >= 0 && !authorized && proto != htons(ETH_P_PAE))) {
		dev_core_stats_rx_dropped_inc(ndev);
		return -EACCES;
	}

	skb = napi_alloc_skb(&priv->napi, WAV500_RX_HDR_COPY);
	if (unlikely(!skb)) {
		dev_core_stats_rx_dropped_inc(ndev);
		return -ENOMEM;
	}
	skb_put_data(skb, data, WAV500_RX_HDR_COPY);
	get_page(page);
	skb_add_rx_frag(skb, 0, page, off + WAV500_RX_HDR_COPY,
			len - WAV500_RX_HDR_COPY, len - WAV500_RX_HDR_COPY);
	skb->protocol = eth_type_trans(skb, ndev);
	dev_sw_netstats_rx_add(ndev, len);
	priv->rx_data_count++;
	napi_gro_receive(&priv->napi, skb);
	return 1;
}

static u32 wav500_reclaim_deferred_rx(struct wav500_priv *priv)
{
	struct wav500_dp_ring *ring = &priv->rx_ring;
	struct device *dev = &priv->pdev->dev;
	u32 reclaimed = 0;
	u16 i = 0;

	while (i < ring->rx_def_cnt) {
		u16 idx = ring->rx_def_list[i];

		if (page_ref_count(ring->rx_pages[idx]) == 1) {
			dma_sync_single_for_device(dev,
						   ring->rx_dmas[idx],
						   ring->buf_stride,
						   DMA_FROM_DEVICE);
			wav500_ring_push_hd_nobell(ring, &ring->rx_def_hd[idx]);
			__clear_bit(idx, ring->rx_def_bm);
			ring->rx_def_list[i] =
				ring->rx_def_list[--ring->rx_def_cnt];
			reclaimed++;
		} else {
			i++;
		}
	}
	return reclaimed;
}

static void wav500_deliver_eth_frame(struct wav500_priv *priv,
				     u8 hw_vap_id, u8 hw_sid,
				     const u8 *data, size_t len,
				     bool use_gro)
{
	struct wav500_vif *vif;
	struct net_device *ndev;
	struct sk_buff *skb;
	__be16 proto;
	bool authorized = false;
	int vap_id;

	if (len < ETH_HLEN || len > WAV500_RX_BUF_SIZE)
		return;

	proto = wav500_eth_inner_proto(data, len);
	vap_id = wav500_sta_touch_rx(priv, hw_vap_id, hw_sid, (u32)len, proto,
				     &authorized);
	vif = wav500_vif_by_vap_strict(priv, hw_vap_id);
	if (!vif && READ_ONCE(priv->test_ap_active))
		vif = READ_ONCE(priv->primary_vif);
	if (!vif || !vif->ndev)
		return;
	if ((vap_id < 0 && !READ_ONCE(priv->test_ap_active)) ||
	    (vap_id >= 0 && !authorized && proto != htons(ETH_P_PAE))) {
		dev_core_stats_rx_dropped_inc(vif->ndev);
		return;
	}
	ndev = vif->ndev;

	skb = use_gro ? napi_alloc_skb(&priv->napi, len) :
			netdev_alloc_skb_ip_align(ndev, len);
	if (!skb) {
		dev_core_stats_rx_dropped_inc(ndev);
		return;
	}
	skb_put_data(skb, data, len);
	skb->protocol = eth_type_trans(skb, ndev);
	dev_sw_netstats_rx_add(ndev, len);
	priv->rx_data_count++;
	if (use_gro)
		napi_gro_receive(&priv->napi, skb);
	else
		netif_rx(skb);
}

static u32 wav500_drain_bss_rx(struct wav500_priv *priv)
{
	struct wav500_dp_ring *ring = &priv->bss_rx_ring;
	u32 pending = wav500_ring_get_hds(priv, ring);
	u32 consumed = 0;
	u32 budget = min_t(u32, pending, ring->count);

	while (consumed < budget) {
		struct wav500_hd *hd = &ring->hds[ring->read_idx];
		u32 w0, w2, w3, idx, off, len;
		dma_addr_t buf_dma;
		size_t pool_off;
		u8 *buf;

		w3 = le32_to_cpu(READ_ONCE(hd->w[3]));
		if (!(w3 & WAV500_HD_OWN_BIT))
			break;
		dma_rmb();

		w0  = le32_to_cpu(hd->w[0]);
		w2  = le32_to_cpu(hd->w[2]);
		idx = le32_to_cpu(hd->w[4]);
		off = (w3 >> 23) & 0x7;
		len = w3 & 0xffff;

		buf_dma = (dma_addr_t)w2 + off;
		if (buf_dma >= ring->buf_pool_dma && len > 0 &&
		    (size_t)(buf_dma - ring->buf_pool_dma) <= ring->buf_pool_len &&
		    len <= ring->buf_pool_len - (size_t)(buf_dma - ring->buf_pool_dma)) {
			pool_off = (size_t)(buf_dma - ring->buf_pool_dma);
			buf = (u8 *)ring->buf_pool + pool_off;

			if (priv->rx_mgmt_count < 3 &&
			    len >= WAV500_BSS_RX_HDR_LEN + 16) {
				const u8 *f = buf + WAV500_BSS_RX_HDR_LEN;

				dev_dbg(&priv->pdev->dev,
					"BSS_RX[%u]: w0=0x%08x w2=0x%08x w3=0x%08x w4=0x%08x len=%u fc=%02x%02x da=%pM sa=%pM\n",
					priv->rx_mgmt_count, w0, w2, w3, idx, len,
					f[0], f[1], f + 4, f + 10);
			}

			if (((w0 >> 15) & 3) == 3 && ((w0 >> 24) & 3) == 2) {
				/* EAPOL 802.3 frame on BSS_RX: vendor mtlk_handle_eapol
				 * (0x012b10) looks up the STA by source MAC (buf+6)
				 * rather than trusting w0[7:0].
				 */
				u8 bss_vap = (u8)((w0 >> 8) & 0xf);
				u16 eapol_sid = 0xff;

				if (len >= ETH_HLEN) {
					if (wav500_sta_find_sid(priv, bss_vap,
								buf + ETH_ALEN,
								&eapol_sid))
						eapol_sid = 0xff;
				}
				wav500_deliver_eth_frame(priv, bss_vap,
							 (u8)eapol_sid,
							 buf, len, false);
			} else if (len > WAV500_BSS_RX_HDR_LEN) {
				size_t flen = len - WAV500_BSS_RX_HDR_LEN;
				s8 rssi = (s8)buf[0x50];
				int a, rssi_dbm;

				for (a = 1; a < 4; a++)
					if ((s8)buf[0x50 + a] > rssi)
						rssi = (s8)buf[0x50 + a];
				rssi_dbm = clamp_t(int, (int)rssi - 65, -128, 0);
				if (flen >= 16)
					wav500_sta_touch_rssi(priv,
							      buf + WAV500_BSS_RX_HDR_LEN + 10,
							      (s8)rssi_dbm);
				priv->rx_mgmt_count++;
				if (sta_link_debug && flen >= 16) {
					const u8 *f = buf + WAV500_BSS_RX_HDR_LEN;
					struct wav500_mgmt_evt *e;
					unsigned long lf;

					spin_lock_irqsave(&priv->mgmt_log_lock, lf);
					e = &priv->mgmt_log[priv->mgmt_log_head &
							    (WAV500_MGMT_LOG_N - 1)];
					e->jiffies = get_jiffies_64();
					e->fc = f[0] | ((u16)f[1] << 8);
					e->vap = (u8)((w0 >> 8) & 0xf);
					e->cat = 0;
					e->act = 0;
					if (((f[0] >> 4) & 0xf) == 13 &&
					    flen >= 26) {
						e->cat = f[24];
						e->act = f[25];
					}
					memcpy(e->da, f + 4, ETH_ALEN);
					memcpy(e->sa, f + 10, ETH_ALEN);
					priv->mgmt_log_head++;
					spin_unlock_irqrestore(&priv->mgmt_log_lock, lf);
				}
				if (priv->scanning && priv->scan_req &&
				    priv->scan_chan_idx < priv->scan_req->n_channels) {
					const u8 *f = buf + WAV500_BSS_RX_HDR_LEN;
					struct cfg80211_bss *bss = NULL;

					if (flen >= offsetof(struct ieee80211_mgmt, u.beacon.variable)) {
						__le16 fc = cpu_to_le16(get_unaligned_le16(f));

						if (ieee80211_is_beacon(fc) ||
						    ieee80211_is_probe_resp(fc)) {
							struct ieee80211_channel *ch =
								priv->scan_req->channels[priv->scan_chan_idx];
							u8 *aligned_f = NULL;
							const struct ieee80211_mgmt *mgmt;

							if ((unsigned long)f & 1) {
								aligned_f = kmalloc(flen, GFP_ATOMIC);
								if (aligned_f)
									memcpy(aligned_f, f, flen);
								mgmt = (const struct ieee80211_mgmt *)aligned_f;
							} else {
								mgmt = (const struct ieee80211_mgmt *)f;
							}
							if (mgmt)
								bss = cfg80211_inform_bss_frame(
									priv->wiphy, ch,
									(struct ieee80211_mgmt *)mgmt,
									flen, rssi_dbm * 100,
									GFP_ATOMIC);
							kfree(aligned_f);
						}
					}
					if (bss) {
						struct ieee80211_channel *sch =
							priv->scan_req->channels[priv->scan_chan_idx];

						priv->scan_inform_count++;
						wav500_survey_record_rx(priv, sch->center_freq,
									rssi_dbm);
						cfg80211_put_bss(priv->wiphy, bss);
					}
				} else if (flen >= 24) {
					const u8 *f = buf + WAV500_BSS_RX_HDR_LEN;
					u32 freq = priv->cur_freq ? priv->cur_freq :
						   (priv->is_5ghz ? 5180 : 2437);
					int sig_mbm = rssi_dbm * 100;

					if (wav500_is_bcast_unaligned(f + 4)) {
						int v;

						for (v = 0; v < WAV500_MAX_VAPS; v++) {
							struct wav500_vif *tv =
								READ_ONCE(priv->vifs[v]);

							if (tv && tv->ap_started)
								cfg80211_rx_mgmt(&tv->wdev, freq,
										 sig_mbm, f, flen, 0);
						}
					} else {
						struct wav500_vif *target = NULL;
						int v;

						for (v = 0; v < WAV500_MAX_VAPS; v++) {
							struct wav500_vif *tv =
								READ_ONCE(priv->vifs[v]);

							if (!tv || !tv->ndev)
								continue;
							if (wav500_ether_addr_equal(tv->ndev->dev_addr, f + 4) ||
							    wav500_ether_addr_equal(tv->ndev->dev_addr, f + 16)) {
								target = tv;
								break;
							}
						}
						if (!target && wav500_is_bcast_unaligned(f + 16))
							target = READ_ONCE(priv->primary_vif);
						if (target)
							cfg80211_rx_mgmt(&target->wdev, freq,
									 sig_mbm, f, flen, 0);
					}
				}
			}
		}

		/* Return the exact same HD to FW with OWN_BIT cleared */
		{
			struct wav500_hd rhd = *hd;

			ring->read_idx++;
			if (ring->read_idx >= ring->count)
				ring->read_idx = 0;
			wav500_ring_push_hd_nobell(ring, &rhd);
		}
		consumed++;
	}

	if (consumed) {
		wav500_ring_doorbell_n(priv, ring, consumed);
		wav500_ring_clear_int(priv, ring, consumed);
	}
	return consumed;
}

static u32 wav500_drain_bss_tx(struct wav500_priv *priv)
{
	struct wav500_dp_ring *ring = &priv->bss_tx_ring;
	u32 pending = wav500_ring_get_hds(priv, ring);
	u32 in_flight = bitmap_weight(ring->in_use, ring->count);
	u32 consumed = 0;
	u32 budget = min_t(u32, min_t(u32, pending, in_flight), ring->count);

	while (consumed < budget) {
		struct wav500_hd *hd = &ring->hds[ring->read_idx];
		u32 idx;

		rmb();
		/* The FW signals BSS/mgmt TX completion only through the
		 * ring's get_hds counter (bounded by in_flight above to defend
		 * against hardware get_hds drift).
		 */
		idx = le32_to_cpu(hd->w[4]);
		hd->w[3] = cpu_to_le32(le32_to_cpu(hd->w[3]) &
				      ~WAV500_HD_OWN_BIT);
		ring->read_idx++;
		if (ring->read_idx >= ring->count)
			ring->read_idx = 0;

		if (idx < ring->count && test_and_clear_bit(idx, ring->in_use)) {
			u64 cookie = ring->cookies[idx];
			u16 flen = ring->tx_lens[idx];
			u8 vap_id = ring->tx_vaps[idx];
			struct wav500_vif *vif = wav500_vif_by_vap_strict(priv, vap_id);
			const u8 *fbuf = (const u8 *)ring->buf_pool +
					 idx * ring->buf_stride;

			if (ring->in_use_cnt)
				WRITE_ONCE(ring->in_use_cnt, ring->in_use_cnt - 1);
			ring->cookies[idx] = 0;
			ring->tx_lens[idx] = 0;
			if (cookie && vif && flen)
				cfg80211_mgmt_tx_status(&vif->wdev, cookie,
							fbuf, flen, true,
							GFP_ATOMIC);
		}
		consumed++;
	}

	if (pending > in_flight) {
		/* Acknowledge excess drifted get_hds without advancing read_idx */
		wav500_ring_clear_int(priv, ring, pending - in_flight + consumed);
	} else if (consumed) {
		wav500_ring_clear_int(priv, ring, consumed);
	}
	return consumed;
}

static int wav500_drain_data_rx(struct wav500_priv *priv, int budget)
{
	struct wav500_dp_ring *ring = &priv->rx_ring;
	struct device *dev = &priv->pdev->dev;
	u32 consumed = 0, returned = 0;
	/* Read hardware get_hds before touching ring->hds: the BAR0 MMIO read
	 * acts as a PCIe posted-write flush and bounds consumption to HDs
	 * whose full 20 bytes (5 words, w[0..4], including w[4]=idx at bytes
	 * 16..19) have landed in DRAM, preventing a partial-DMA tear when
	 * polling w[3].OWN_BIT directly.
	 */
	u32 pending = ring->get_hds_off ? wav500_ring_get_hds(priv, ring) :
		      (budget > 0 ? (u32)budget : 0);
	u32 limit = budget > 0 ? min3(pending, (u32)budget, ring->count) : 0;

	if (!ring->rx_cbm)
		returned += wav500_reclaim_deferred_rx(priv);

	/* NAPI poll is strictly serialized and only this path touches rx_ring,
	 * so no dp_lock is needed here. That lets napi_gro_receive() run
	 * synchronously into the bridge/flowtable without risking self-deadlock
	 * if forwarding re-enters ndo_start_xmit().
	 */
	while (consumed < limit) {
		struct wav500_hd *hd = &ring->hds[ring->read_idx];
		struct wav500_hd rhd;
		u32 w0, w3, idx, off, len;
		u8 hw_sid, hw_vap_id;
		bool deferred = false;

		w3 = le32_to_cpu(READ_ONCE(hd->w[3]));
		if (!(w3 & WAV500_HD_OWN_BIT))
			break;
		dma_rmb();

		rhd = *hd;
		hd->w[3] = cpu_to_le32(w3 & ~WAV500_HD_OWN_BIT);
		ring->read_idx++;
		if (ring->read_idx >= ring->count)
			ring->read_idx = 0;
		consumed++;

		w0 = le32_to_cpu(rhd.w[0]);
		idx = le32_to_cpu(rhd.w[4]);
		off = (w3 >> 23) & 0x7;
		len = w3 & 0xffff;
		hw_sid = w0 & 0xff;
		hw_vap_id = (w0 >> 8) & 0xf;

		if (unlikely(!ring->rx_cbm && idx < ring->buf_count &&
			     test_bit(idx, ring->rx_def_bm))) {
			dev_warn_ratelimited(dev,
					     "RX duplicate HD for deferred idx=%u; dropping\n",
					     idx);
			continue;
		}

		if (ring->rx_cbm && idx < ring->buf_count && hw_sid != 0x80 &&
		    len >= ETH_HLEN && off + len <= ring->buf_stride &&
		    ring->rx_cbm_va[idx]) {
			void *old_va = ring->rx_cbm_va[idx];
			u8 *buf_base = (u8 *)old_va + XRX500_CBM_ZC_RX_OFFSET;
			u8 *frame = buf_base + off;
			u32 hw_dma = le32_to_cpu(rhd.w[2]);
			u32 exp_dma = (u32)ring->rx_dmas[idx];

			if (unlikely((hw_dma & ~7U) != (exp_dma & ~7U))) {
				dev_warn_ratelimited(dev,
						     "RX CBM DMA mismatch idx=%u hw_dma=0x%08x expect=0x%08x len=%u sid=0x%x; dropping\n",
						     idx, hw_dma, exp_dma,
						     len, hw_sid);
				dma_cache_inv((unsigned long)buf_base,
					      XRX500_CBM_ZC_SEG_SIZE -
					      XRX500_CBM_ZC_RX_OFFSET);
				rhd.w[2] = cpu_to_le32(exp_dma & ~7U);
				rhd.w[3] = cpu_to_le32(
					le32_to_cpu(rhd.w[3]) & ~(7U << 23));
			} else {
				/* CBM ZC segments come from raw reserved-memory pool
				 * (not dma_map_single); invalidate via MIPS cache op
				 * matching alloc/re-arm/free lifecycle.
				 */
				dma_cache_inv((unsigned long)frame, len);

				if (len > WAV500_RX_COPYBREAK) {
					u32 new_pa = 0;
					u16 new_gen = 0;
					void *new_va = xrx500_cbm_zc_seg_alloc(&new_pa, &new_gen);

					if (new_va) {
						dma_cache_inv((unsigned long)((u8 *)new_va +
							      XRX500_CBM_ZC_RX_OFFSET),
							      XRX500_CBM_ZC_SEG_SIZE -
							      XRX500_CBM_ZC_RX_OFFSET);
						int zc_ret = wav500_deliver_eth_cbm_zc(
							priv, hw_vap_id, hw_sid,
							old_va, off, len);

						if (zc_ret > 0) {
							u32 new_dma = (new_pa +
								XRX500_CBM_ZC_RX_OFFSET) & ~7U;

							ring->rx_cbm_va[idx] = new_va;
							ring->rx_cbm_pa[idx] = new_pa;
							ring->rx_cbm_gen[idx] = new_gen;
							ring->rx_dmas[idx] = (dma_addr_t)new_dma;
							rhd.w[2] = cpu_to_le32(new_dma);
							rhd.w[3] = cpu_to_le32(
								le32_to_cpu(rhd.w[3]) & ~(7U << 23));
						} else {
							xrx500_cbm_zc_seg_free(new_pa, new_gen);
							if (zc_ret == 0)
								wav500_deliver_eth_frame(priv, hw_vap_id, hw_sid,
											 frame, len, true);
							dma_cache_inv((unsigned long)buf_base,
								      XRX500_CBM_ZC_SEG_SIZE -
								      XRX500_CBM_ZC_RX_OFFSET);
							rhd.w[2] = cpu_to_le32(exp_dma & ~7U);
							rhd.w[3] = cpu_to_le32(
								le32_to_cpu(rhd.w[3]) & ~(7U << 23));
						}
					} else {
						wav500_deliver_eth_frame(priv, hw_vap_id, hw_sid,
									 frame, len, true);
						dma_cache_inv((unsigned long)buf_base,
							      XRX500_CBM_ZC_SEG_SIZE -
							      XRX500_CBM_ZC_RX_OFFSET);
						rhd.w[2] = cpu_to_le32(exp_dma & ~7U);
						rhd.w[3] = cpu_to_le32(
							le32_to_cpu(rhd.w[3]) & ~(7U << 23));
					}
				} else {
					wav500_deliver_eth_frame(priv, hw_vap_id, hw_sid,
								 frame, len, true);
					dma_cache_inv((unsigned long)buf_base,
						      XRX500_CBM_ZC_SEG_SIZE -
						      XRX500_CBM_ZC_RX_OFFSET);
					rhd.w[2] = cpu_to_le32(exp_dma & ~7U);
					rhd.w[3] = cpu_to_le32(
						le32_to_cpu(rhd.w[3]) & ~(7U << 23));
				}
			}
		} else if (!ring->rx_cbm && idx < ring->buf_count && hw_sid != 0x80 &&
		    len >= ETH_HLEN && off + len <= ring->buf_stride &&
		    ring->rx_pages[idx]) {
			struct page *page = ring->rx_pages[idx];
			u32 def_cap = min_t(u32, WAV500_RX_DEF_MAX,
					    max_t(u32, ring->buf_count / 2, 1));

			dma_sync_single_range_for_cpu(dev, ring->rx_dmas[idx],
						      off, len, DMA_FROM_DEVICE);
			if (len > WAV500_RX_COPYBREAK &&
			    ring->rx_def_cnt < def_cap &&
			    !test_bit(idx, ring->rx_def_bm) &&
			    page_ref_count(page) == 1) {
				int zc_ret = wav500_deliver_eth_zc(priv, hw_vap_id, hw_sid,
								   page, off, len);

				if (zc_ret > 0) {
					__set_bit(idx, ring->rx_def_bm);
					ring->rx_def_hd[idx] = rhd;
					ring->rx_def_off[idx] = (u8)off;
					ring->rx_def_len[idx] = (u16)len;
					ring->rx_def_list[ring->rx_def_cnt++] = (u16)idx;
					deferred = true;
				} else {
					if (zc_ret == 0)
						wav500_deliver_eth_frame(priv, hw_vap_id, hw_sid,
									 (const u8 *)page_address(page) + off,
									 len, true);
					dma_sync_single_for_device(dev,
						ring->rx_dmas[idx], ring->buf_stride,
						DMA_FROM_DEVICE);
				}
			} else {
				const u8 *buf = (const u8 *)page_address(page) + off;

				wav500_deliver_eth_frame(priv, hw_vap_id, hw_sid,
							 buf, len, true);
				dma_sync_single_for_device(dev,
					ring->rx_dmas[idx], ring->buf_stride,
					DMA_FROM_DEVICE);
			}
		} else if (ring->rx_cbm && idx < ring->buf_count &&
			   ring->rx_cbm_va[idx]) {
			u8 *buf_base = (u8 *)ring->rx_cbm_va[idx] +
				       XRX500_CBM_ZC_RX_OFFSET;

			dma_cache_inv((unsigned long)buf_base,
				      XRX500_CBM_ZC_SEG_SIZE -
				      XRX500_CBM_ZC_RX_OFFSET);
			rhd.w[2] = cpu_to_le32((u32)ring->rx_dmas[idx] & ~7U);
			rhd.w[3] = cpu_to_le32(
				le32_to_cpu(rhd.w[3]) & ~(7U << 23));
		} else if (!ring->rx_cbm && idx < ring->buf_count &&
			   ring->rx_pages[idx]) {
			dma_sync_single_for_device(dev, ring->rx_dmas[idx],
						   ring->buf_stride,
						   DMA_FROM_DEVICE);
		}

		if (!deferred) {
			wav500_ring_push_hd_nobell(ring, &rhd);
			returned++;
		}
	}

	if (!ring->rx_cbm)
		returned += wav500_reclaim_deferred_rx(priv);

	if (returned)
		wav500_ring_doorbell_n(priv, ring, returned);
	if (consumed)
		wav500_ring_clear_int(priv, ring, consumed);
	return (int)consumed;
}

static u32 wav500_drain_data_tx(struct wav500_priv *priv, int napi_budget)
{
	struct wav500_dp_ring *ring = &priv->tx_ring;
	struct device *dev = &priv->pdev->dev;
	struct sk_buff *done_skbs[64];
	dma_addr_t done_dmas[64];
	u16 done_lens[64];
	u32 total_consumed = 0;
	u32 pending = ring->get_hds_off ? wav500_ring_get_hds(priv, ring) :
		      ring->count;
	u32 limit = min_t(u32, pending, ring->count);
	unsigned long flags;
	bool done = false;

	if (!limit)
		return 0;

	/* Reclaim completed HDs in batches of up to 64 under tx_lock, then
	 * unmap and napi_consume_skb() outside the lock so TX submitters on
	 * other CPUs are never blocked behind DMA unmap / skb free.
	 */
	while (!done && total_consumed < limit) {
		u32 batch = 0, i;

		spin_lock_irqsave(&priv->tx_lock, flags);
		while (batch < ARRAY_SIZE(done_skbs) &&
		       total_consumed + batch < limit) {
			struct wav500_hd *hd = &ring->hds[ring->read_idx];
			u32 w3, idx;

			w3 = le32_to_cpu(READ_ONCE(hd->w[3]));
			if (!(w3 & WAV500_HD_OWN_BIT)) {
				done = true;
				break;
			}
			dma_rmb();
			idx = le32_to_cpu(hd->w[4]);
			hd->w[3] = cpu_to_le32(w3 & ~WAV500_HD_OWN_BIT);
			ring->read_idx++;
			if (ring->read_idx >= ring->count)
				ring->read_idx = 0;

			if (idx < ring->count) {
				done_skbs[batch] = ring->tx_skbs[idx];
				done_dmas[batch] = ring->tx_dmas[idx];
				done_lens[batch] = ring->tx_lens[idx];
				ring->tx_skbs[idx] = NULL;
				ring->tx_dmas[idx] = 0;
				ring->tx_lens[idx] = 0;
				if (test_and_clear_bit(idx, ring->in_use) &&
				    ring->in_use_cnt)
					ring->in_use_cnt--;
			} else {
				done_skbs[batch] = NULL;
			}
			priv->tx_done_count++;
			batch++;
		}
		total_consumed += batch;
		if (batch)
			wav500_ring_clear_int(priv, ring, batch);
		spin_unlock_irqrestore(&priv->tx_lock, flags);

		for (i = 0; i < batch; i++) {
			if (done_skbs[i]) {
				dma_unmap_single(dev, done_dmas[i],
						 done_lens[i], DMA_TO_DEVICE);
				napi_consume_skb(done_skbs[i], napi_budget);
			}
		}
		if (!batch)
			break;
	}

	return total_consumed;
}

static void wav500_maybe_wake_queues(struct wav500_priv *priv)
{
	struct wav500_dp_ring *ring = &priv->tx_ring;
	u32 wake_thresh;

	/* Break both data-TX and BSS-TX (EAPOL) flow-control lost-wakeup
	 * (O(1) via in_use_cnt) with wake hysteresis so we do not thrash
	 * stop/wake on single slots.
	 */
	wake_thresh = ring->count > WAV500_TX_WAKE_HEADROOM ?
		      ring->count - WAV500_TX_WAKE_HEADROOM :
		      ring->count - 1;
	smp_mb();
	if (READ_ONCE(ring->in_use_cnt) <= wake_thresh &&
	    READ_ONCE(priv->bss_tx_ring.in_use_cnt) < priv->bss_tx_ring.count) {
		int v;

		for (v = 0; v < WAV500_MAX_VAPS; v++) {
			struct wav500_vif *vif = READ_ONCE(priv->vifs[v]);

			if (vif && vif->ndev && netif_running(vif->ndev) &&
			    READ_ONCE(vif->ap_started) &&
			    netif_queue_stopped(vif->ndev))
				netif_wake_queue(vif->ndev);
		}
	}
}

static bool wav500_dp_rings_have_work(struct wav500_priv *priv)
{
	struct wav500_dp_ring *rings[4] = {
		&priv->tx_ring,
		&priv->rx_ring,
		&priv->bss_tx_ring,
		&priv->bss_rx_ring,
	};
	int i = priv->dc_enabled ? 2 : 0;

	for (; i < 4; i++) {
		struct wav500_dp_ring *r = rings[i];
		u32 idx = READ_ONCE(r->read_idx);

		if (r->hds && idx < r->count &&
		    (le32_to_cpu(READ_ONCE(r->hds[idx].w[3])) & WAV500_HD_OWN_BIT))
			return true;
	}
	return false;
}

static void wav500_clear_stuck_dp_irqs(struct wav500_priv *priv,
				       u32 *out_tx_gh, u32 *out_rx_gh,
				       u32 *out_btx_gh, u32 *out_brx_gh)
{
	struct wav500_dp_ring *tx = &priv->tx_ring;
	struct wav500_dp_ring *rx = &priv->rx_ring;
	struct wav500_dp_ring *btx = &priv->bss_tx_ring;
	struct wav500_dp_ring *brx = &priv->bss_rx_ring;
	u32 tx_gh = 0, rx_gh = 0, btx_gh = 0, brx_gh = 0;
	unsigned long flags;

	if (!priv->dc_enabled) {
		spin_lock_irqsave(&priv->tx_lock, flags);
		tx_gh = wav500_ring_get_hds(priv, tx);
		if (tx_gh && tx->hds &&
		    !(le32_to_cpu(READ_ONCE(tx->hds[tx->read_idx].w[3])) & WAV500_HD_OWN_BIT))
			wav500_ring_clear_int(priv, tx, tx_gh);
		spin_unlock_irqrestore(&priv->tx_lock, flags);

		rx_gh = wav500_ring_get_hds(priv, rx);
		if (rx_gh && rx->hds &&
		    !(le32_to_cpu(READ_ONCE(rx->hds[rx->read_idx].w[3])) & WAV500_HD_OWN_BIT))
			wav500_ring_clear_int(priv, rx, rx_gh);
	}

	spin_lock_bh(&priv->dp_lock);
	/* BSS TX completions are signaled via get_hds only (OWN_BIT stays 0),
	 * so always drain valid in-flight completions before clearing drifted
	 * excess get_hds counters.
	 */
	btx_gh = wav500_ring_get_hds(priv, btx);
	if (btx_gh)
		wav500_drain_bss_tx(priv);

	brx_gh = wav500_ring_get_hds(priv, brx);
	if (brx_gh && brx->hds &&
	    !(le32_to_cpu(READ_ONCE(brx->hds[brx->read_idx].w[3])) & WAV500_HD_OWN_BIT))
		wav500_ring_clear_int(priv, brx, brx_gh);
	spin_unlock_bh(&priv->dp_lock);
	if (btx_gh)
		wav500_maybe_wake_queues(priv);

	*out_tx_gh = tx_gh;
	*out_rx_gh = rx_gh;
	*out_btx_gh = btx_gh;
	*out_brx_gh = brx_gh;
}

int wav500_napi_poll(struct napi_struct *napi, int budget)
{
	struct wav500_priv *priv = container_of(napi, struct wav500_priv, napi);
	u32 bss_rx_work, bss_tx_work, tx_work;
	int rx_work = 0;
	u32 total_work;
	bool cleared_stuck = false;
	u32 stuck_stat = 0, still_stuck = 0;
	u32 tx_gh = 0, rx_gh = 0, btx_gh = 0, brx_gh = 0;

	if (!READ_ONCE(priv->dp_inited)) {
		napi_complete_done(napi, 0);
		return 0;
	}

	spin_lock_bh(&priv->dp_lock);
	bss_rx_work = wav500_drain_bss_rx(priv);
	bss_tx_work = wav500_drain_bss_tx(priv);
	spin_unlock_bh(&priv->dp_lock);

	if (priv->dc_enabled) {
		tx_work = 0;
		rx_work = 0;
		if (bss_tx_work)
			wav500_maybe_wake_queues(priv);
	} else {
		tx_work = wav500_drain_data_tx(priv, budget);
		wav500_maybe_wake_queues(priv);
		rx_work = wav500_drain_data_rx(priv, budget);
	}
	total_work = bss_rx_work + bss_tx_work + tx_work + (u32)rx_work;

	if (total_work) {
		priv->napi_empty_polls = 0;
	} else if (++priv->napi_empty_polls >= 3) {
		u32 dp_bits = wav500_dp_irq_bits(priv);

		stuck_stat = wav500_r32(priv, WAV500_IRQ_STATUS) & dp_bits;

		priv->napi_empty_polls = 0;
		if (stuck_stat) {
			/* Clear stuck hardware get_hds counters BEFORE
			 * napi_complete_done() so NAPI exclusivity prevents
			 * racing with concurrent wav500_drain_data_rx() or
			 * napi_disable()/wav500_pci_remove(). Record any bits
			 * that remain asserted right after clear so real
			 * packets arriving before unmask still rearm NAPI.
			 */
			wav500_clear_stuck_dp_irqs(priv, &tx_gh, &rx_gh,
						   &btx_gh, &brx_gh);
			still_stuck = wav500_r32(priv, WAV500_IRQ_STATUS) & dp_bits;
			cleared_stuck = true;
		}
	}

	if (rx_work < budget && napi_complete_done(napi, rx_work)) {
		unsigned long flags;
		bool rearm_napi = false;

		spin_lock_irqsave(&priv->irq_mask_lock, flags);
		if (priv->dp_irq_enabled) {
			u32 dp_bits = wav500_dp_irq_bits(priv);
			u32 stat;

			wav500_w32(priv, WAV500_IRQ_MASK, 0x20U | dp_bits);
			/*
			 * Re-check status after unmasking: under edge-triggered
			 * MSI, packets arriving before unmask will not trigger
			 * a new MSI TLP if the status bit was already high.
			 * Holding irq_mask_lock prevents wav500_irq_handler()
			 * from preempting between unmask and recheck, and
			 * prevents re-enabling DP IRQs after MAC_FATAL/teardown.
			 */
			stat = wav500_r32(priv, WAV500_IRQ_STATUS) & dp_bits;
			if (stat && (!cleared_stuck || (stat & ~still_stuck) ||
				     wav500_dp_rings_have_work(priv))) {
				if (napi_schedule_prep(napi)) {
					wav500_w32(priv, WAV500_IRQ_MASK, 0x20);
					rearm_napi = true;
				}
			} else if (!stat) {
				priv->napi_empty_polls = 0;
			}
		}
		spin_unlock_irqrestore(&priv->irq_mask_lock, flags);

		if (rearm_napi)
			__napi_schedule(napi);
	}
	if (cleared_stuck)
		dev_warn_ratelimited(&priv->pdev->dev,
				     "cleared stuck DP IRQ stat=0x%x (still=0x%x get_hds: tx=%u rx=%u bss_tx=%u bss_rx=%u)\n",
				     stuck_stat, still_stuck,
				     tx_gh, rx_gh, btx_gh, brx_gh);
	return rx_work;
}

static int wav500_bss_tx_submit(struct wav500_priv *priv, u8 vap_id,
				const u8 *buf, size_t len,
				bool is_eapol, u64 cookie)
{
	struct wav500_dp_ring *ring = &priv->bss_tx_ring;
	struct wav500_hd hd = { };
	dma_addr_t dma;
	u32 w0, slot;
	u16 sid = 0xfb; /* broadcast/unassociated default */
	bool is_mcast;

	if (!priv->dp_inited || !buf || len == 0 || len > ring->buf_stride)
		return -EINVAL;

	if (is_eapol) {
		if (len < ETH_HLEN || is_multicast_ether_addr(buf))
			return -EINVAL;
		if (wav500_sta_find_sid(priv, vap_id, buf, &sid))
			return -ENOENT;
		is_mcast = false;
	} else {
		if (len < 16)
			return -EINVAL;
		is_mcast = is_multicast_ether_addr(buf + 4);
		if (!is_mcast)
			wav500_sta_find_sid(priv, vap_id, buf + 4, &sid);
	}

	spin_lock_bh(&priv->dp_lock);
	if (!READ_ONCE(priv->dp_inited) || !ring->buf_pool) {
		spin_unlock_bh(&priv->dp_lock);
		return -ENODEV;
	}
	slot = find_first_zero_bit(ring->in_use, ring->count);
	if (slot >= ring->count) {
		spin_unlock_bh(&priv->dp_lock);
		return -EBUSY;
	}
	set_bit(slot, ring->in_use);
	WRITE_ONCE(ring->in_use_cnt, ring->in_use_cnt + 1);
	ring->cookies[slot] = cookie;
	ring->tx_lens[slot] = (u16)len;
	ring->tx_vaps[slot] = vap_id;

	memcpy((u8 *)ring->buf_pool + slot * ring->buf_stride, buf, len);
	dma = ring->buf_pool_dma + slot * ring->buf_stride;

	if (is_eapol) {
		w0 = 0x22018000U | ((u32)(vap_id & 0xf) << 8) | (sid & 0xff);
	} else {
		u32 subtype = (buf[0] >> 4) & 0xf;
		u32 dst_bits = is_mcast ? 0x4000U : (sid & 0xff);

		w0 = (subtype << 26) | ((u32)(vap_id & 0xf) << 8) | dst_bits;
	}

	hd.w[0] = cpu_to_le32(w0);
	hd.w[1] = cpu_to_le32(7);
	hd.w[2] = cpu_to_le32((u32)(dma & ~7ULL));
	hd.w[3] = cpu_to_le32((((u32)dma & 7U) << 23) |
			      WAV500_HD_SINGLE_FRAG | (u32)len);
	hd.w[4] = cpu_to_le32(slot);

	priv->tx_mgmt_count++;
	wav500_ring_push_hd(priv, ring, &hd);
	spin_unlock_bh(&priv->dp_lock);
	return 0;
}

int wav500_dma_tx_mgmt(struct wav500_priv *priv, u8 vap_id,
		       const u8 *buf, size_t len, u64 cookie)
{
	return wav500_bss_tx_submit(priv, vap_id, buf, len, false, cookie);
}

int wav500_dma_tx_eapol(struct wav500_priv *priv, u8 vap_id,
			const u8 *buf, size_t len)
{
	return wav500_bss_tx_submit(priv, vap_id, buf, len, true, 0);
}

void wav500_dma_tx_flush_db(struct wav500_priv *priv)
{
	struct wav500_dp_ring *ring = &priv->tx_ring;
	unsigned long flags;

	if (!READ_ONCE(ring->tx_pending_db))
		return;
	spin_lock_irqsave(&priv->tx_lock, flags);
	if (!READ_ONCE(priv->dp_inited)) {
		ring->tx_pending_db = 0;
	} else if (ring->tx_pending_db) {
		wav500_ring_doorbell_n(priv, ring, ring->tx_pending_db);
		ring->tx_pending_db = 0;
	}
	spin_unlock_irqrestore(&priv->tx_lock, flags);
}

int wav500_dma_tx_data(struct wav500_priv *priv, u8 vap_id,
		       struct sk_buff *skb, bool xmit_more)
{
	struct wav500_dp_ring *ring = &priv->tx_ring;
	unsigned long flags;
	struct wav500_hd hd = { };
	dma_addr_t dma;
	u32 w0, slot, skb_len;
	u16 sid = 0;
	u8 tid, ac;
	bool is_mcast, authorized = false;
	static const u8 tid_to_ac[8] = { 0, 1, 1, 0, 2, 2, 3, 3 };

	if (!priv->dp_inited || skb->len < ETH_HLEN || skb->len > ring->buf_stride)
		return -EINVAL;

	if (skb_is_nonlinear(skb) && skb_linearize(skb))
		return -ENOMEM;

	/* Route 802.1X EAPOL frames (including VLAN-tagged) over BSS_TX for
	 * reliable control delivery.
	 */
	if (wav500_skb_is_eapol(skb)) {
		int eret = wav500_dma_tx_eapol(priv, vap_id, skb->data, skb->len);

		if (!xmit_more)
			wav500_dma_tx_flush_db(priv);
		if (!eret)
			dev_consume_skb_any(skb);
		return eret;
	}

	is_mcast = is_multicast_ether_addr(skb->data);
	if (!is_mcast) {
		if (wav500_sta_find_tx(priv, vap_id, skb->data, &sid,
				       &authorized)) {
			pr_debug_ratelimited("wav500 tx: no sid for %pM vap=%u, sent=%u\n",
					     skb->data, vap_id, priv->tx_data_count);
			return -ENOENT;
		}
		if (!authorized)
			return -EACCES;
	}

	tid = cfg80211_classify8021d(skb, NULL) & 0x7;
	ac = tid_to_ac[tid];

	if (priv->dc_enabled) {
		struct xrx500_dcdp_port *dcdp = wav500_dc_port(priv);
		u32 dc_len = skb->len;
		u16 subif_id;
		int dc_ret;

		/* Never fall through to legacy host tx_ring on a DC_MODE_0
		 * radio after wav500_dcdp_teardown() (MAC_FATAL / pci_remove).
		 */
		if (!dcdp)
			return -ENODEV;

		if (is_mcast)
			subif_id = ((u16)(vap_id & 0xf) << 8) | 0x4000U |
				   (u16)(ac & 0x7fU);
		else
			subif_id = ((u16)(vap_id & 0xf) << 8) |
				   (u16)(sid & 0xffU);
		dc_ret = xrx500_dcdp_xmit(dcdp, subif_id, skb);
		if (dc_ret == 0 && !is_mcast && sid < WAV500_MAX_SID) {
			int idx = READ_ONCE(priv->sta_by_sid[sid]);

			if (idx >= 0 && idx < WAV500_MAX_STAS) {
				struct wav500_sta_entry *s = &priv->stas[idx];

				if (smp_load_acquire(&s->used) &&
				    READ_ONCE(s->sid) == sid &&
				    READ_ONCE(s->vap_id) == vap_id) {
					atomic64_add(dc_len, &s->pae_tx_bytes);
					atomic64_inc(&s->pae_tx_pkts);
				}
			}
		}
		return dc_ret;
	}

	skb_len = skb->len;
	dma = dma_map_single(&priv->pdev->dev, skb->data, skb_len,
			     DMA_TO_DEVICE);
	if (dma_mapping_error(&priv->pdev->dev, dma))
		return -ENOMEM;

	spin_lock_irqsave(&priv->tx_lock, flags);
	if (!READ_ONCE(priv->dp_inited)) {
		spin_unlock_irqrestore(&priv->tx_lock, flags);
		dma_unmap_single(&priv->pdev->dev, dma, skb_len, DMA_TO_DEVICE);
		return -ENODEV;
	}
	if (ring->in_use_cnt >= ring->count) {
		slot = ring->count;
	} else {
		slot = find_next_zero_bit(ring->in_use, ring->count,
					  ring->alloc_hint);
		if (slot >= ring->count) {
			slot = find_first_zero_bit(ring->in_use,
						   ring->alloc_hint);
			if (slot >= ring->alloc_hint)
				slot = ring->count;
		}
	}
	if (slot >= ring->count) {
		u32 hds = wav500_ring_get_hds(priv, ring);
		const struct wav500_hd *rh = &ring->hds[ring->read_idx];
		u32 rh_own = (le32_to_cpu(rh->w[3]) & WAV500_HD_OWN_BIT) ? 1u : 0u;
		u32 rh_sid = le32_to_cpu(rh->w[0]) & 0xffu;
		u64 own_bm = 0;
		u32 k;

		for (k = 0; k < 64 && k < ring->count; k++) {
			u32 j = ring->read_idx + k;

			if (j >= ring->count)
				j -= ring->count;
			if (le32_to_cpu(ring->hds[j].w[3]) & WAV500_HD_OWN_BIT)
				own_bm |= BIT_ULL(k);
		}

		if (ring->tx_pending_db) {
			wav500_ring_doorbell_n(priv, ring, ring->tx_pending_db);
			ring->tx_pending_db = 0;
		}
		spin_unlock_irqrestore(&priv->tx_lock, flags);
		dma_unmap_single(&priv->pdev->dev, dma, skb->len, DMA_TO_DEVICE);
		pr_debug_ratelimited("wav500 tx ring full: %u/%u w=%u r=%u hds=%u sent=%u head_own=%u head_sid=0x%x own_bm=%#llx\n",
				    ring->in_use_cnt, ring->count,
				    ring->write_idx, ring->read_idx,
				    hds, priv->tx_data_count, rh_own, rh_sid,
				    own_bm);
		return -EBUSY;
	}
	set_bit(slot, ring->in_use);
	ring->in_use_cnt++;
	ring->alloc_hint = (slot + 1) < ring->count ? (slot + 1) : 0;
	ring->tx_skbs[slot] = skb;
	ring->tx_dmas[slot] = dma;
	ring->tx_lens[slot] = (u16)skb->len;

	/* Vendor data-TX HD layout (the HD builder feeding
	 * _mtlk_mmb_put_hd_to_ring): w[0] carries the vap id in bits 8-11 and
	 * the station id (sid) in bits 0-7 for unicast; for multicast the AC
	 * index sits in bits 0-6 with bit 14 (0x4000) selecting the group.
	 * The 802.1p priority/packet-type byte is carried in w[1] bits 0-7.
	 * The host is big-endian, so cpu_to_le32() stores the FW-visible value
	 * verbatim (the FW reads the ring little-endian).
	 */
	if (is_mcast)
		w0 = ((u32)(vap_id & 0xf) << 8) | 0x4000U | (u32)ac;
	else
		w0 = ((u32)(vap_id & 0xf) << 8) | (u32)(sid & 0xff);
	hd.w[0] = cpu_to_le32(w0);
	hd.w[1] = cpu_to_le32(tid);
	hd.w[2] = cpu_to_le32((u32)(dma & ~7ULL));
	hd.w[3] = cpu_to_le32((((u32)dma & 7U) << 23) |
			      WAV500_HD_SINGLE_FRAG | (u32)skb->len);
	hd.w[4] = cpu_to_le32(slot);

	priv->tx_data_count++;
	wav500_ring_push_hd_nobell(ring, &hd);
	ring->tx_pending_db++;
	if (!xmit_more || ring->tx_pending_db >= WAV500_TX_DB_BATCH ||
	    ring->in_use_cnt + WAV500_TX_STOP_HEADROOM >= ring->count) {
		wav500_ring_doorbell_n(priv, ring, ring->tx_pending_db);
		ring->tx_pending_db = 0;
	}
	if (!is_mcast)
		wav500_sta_touch_tx(priv, vap_id, sid, skb_len);
	spin_unlock_irqrestore(&priv->tx_lock, flags);
	return 0;
}
