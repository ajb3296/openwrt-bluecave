// SPDX-License-Identifier: GPL-2.0-only
/*
 * Copyright (C) 2026 Blue Cave OpenWrt Bringup Contributors
 *
 * Intel / Lantiq WAV500 (WAV514/WAV524, gen5b) cfg80211 layer.
 * Hardware register, CHI, and UMI protocol details derived from
 * Intel/Lantiq/ASUS GPL-2.0 vendor sources.
 *
 * Registers 2.4 GHz (phy0 / wlan0) and 5 GHz (phy1 / wlan1) FullMAC wiphys
 * and wires cfg80211_ops to the WAV500 UMI management IPC.
 */

#include <crypto/aes.h>
#include <linux/etherdevice.h>
#include <linux/ieee80211.h>
#include <linux/netdevice.h>
#include <linux/rtnetlink.h>
#include <linux/string.h>
#include <linux/unaligned.h>
#include <net/cfg80211.h>
#include <net/flow_offload.h>

#include "wav500.h"

/* Per-channel dwell for the FW SET_CHAN scan sweep.  Covers the active
 * probe-response wait; 5 GHz (25 chans) finishes in ~3 s.
 */
#define WAV500_SCAN_DWELL_MS	120

static void wav500_scan_finish(struct wav500_priv *priv, bool aborted);
static void wav500_cac_abort_ndev(struct wav500_priv *priv,
				  const struct net_device *match_ndev,
				  int match_link_id,
				  bool notify);
static void wav500_cac_abort(struct wav500_priv *priv, bool notify);
static void wav500_csa_cancel(struct wav500_priv *priv);
static void wav500_csa_cancel_vif(struct wav500_vif *vif);

#define CHAN2G(_ch, _freq) { \
	.band = NL80211_BAND_2GHZ, \
	.center_freq = (_freq), \
	.hw_value = (_ch), \
	.max_power = 23, \
}

#define CHAN5G(_ch, _freq) { \
	.band = NL80211_BAND_5GHZ, \
	.center_freq = (_freq), \
	.hw_value = (_ch), \
	.max_power = 23, \
}

/* DFS/NO_IR flags and per-channel regulatory limits come from cfg80211 /
 * wireless-regdb (/lib/firmware/regulatory.db).
 */
static struct ieee80211_channel wav500_2ghz_channels[] = {
	CHAN2G(1, 2412),  CHAN2G(2, 2417),  CHAN2G(3, 2422),  CHAN2G(4, 2427),
	CHAN2G(5, 2432),  CHAN2G(6, 2437),  CHAN2G(7, 2442),  CHAN2G(8, 2447),
	CHAN2G(9, 2452),  CHAN2G(10, 2457), CHAN2G(11, 2462), CHAN2G(12, 2467),
	CHAN2G(13, 2472),
};

static struct ieee80211_channel wav500_5ghz_channels[] = {
	CHAN5G(36, 5180),  CHAN5G(40, 5200),  CHAN5G(44, 5220),  CHAN5G(48, 5240),
	CHAN5G(52, 5260),  CHAN5G(56, 5280),  CHAN5G(60, 5300),  CHAN5G(64, 5320),
	CHAN5G(100, 5500), CHAN5G(104, 5520), CHAN5G(108, 5540), CHAN5G(112, 5560),
	CHAN5G(116, 5580), CHAN5G(120, 5600), CHAN5G(124, 5620), CHAN5G(128, 5640),
	CHAN5G(132, 5660), CHAN5G(136, 5680), CHAN5G(140, 5700), CHAN5G(144, 5720),
	CHAN5G(149, 5745), CHAN5G(153, 5765), CHAN5G(157, 5785), CHAN5G(161, 5805),
	CHAN5G(165, 5825),
};

static struct ieee80211_rate wav500_2ghz_rates[] = {
	{ .bitrate = 10,  .hw_value = 0 },
	{ .bitrate = 20,  .hw_value = 1, .flags = IEEE80211_RATE_SHORT_PREAMBLE },
	{ .bitrate = 55,  .hw_value = 2, .flags = IEEE80211_RATE_SHORT_PREAMBLE },
	{ .bitrate = 110, .hw_value = 3, .flags = IEEE80211_RATE_SHORT_PREAMBLE },
	{ .bitrate = 60,  .hw_value = 4 },
	{ .bitrate = 90,  .hw_value = 5 },
	{ .bitrate = 120, .hw_value = 6 },
	{ .bitrate = 180, .hw_value = 7 },
	{ .bitrate = 240, .hw_value = 8 },
	{ .bitrate = 360, .hw_value = 9 },
	{ .bitrate = 480, .hw_value = 10 },
	{ .bitrate = 540, .hw_value = 11 },
};

static struct ieee80211_rate wav500_5ghz_rates[] = {
	{ .bitrate = 60,  .hw_value = 4 },
	{ .bitrate = 90,  .hw_value = 5 },
	{ .bitrate = 120, .hw_value = 6 },
	{ .bitrate = 180, .hw_value = 7 },
	{ .bitrate = 240, .hw_value = 8 },
	{ .bitrate = 360, .hw_value = 9 },
	{ .bitrate = 480, .hw_value = 10 },
	{ .bitrate = 540, .hw_value = 11 },
};

static struct ieee80211_supported_band wav500_band_2ghz = {
	.band = NL80211_BAND_2GHZ,
	.channels = wav500_2ghz_channels,
	.n_channels = ARRAY_SIZE(wav500_2ghz_channels),
	.bitrates = wav500_2ghz_rates,
	.n_bitrates = ARRAY_SIZE(wav500_2ghz_rates),
	.ht_cap = {
		.ht_supported = true,
		.cap = IEEE80211_HT_CAP_LDPC_CODING |
		       IEEE80211_HT_CAP_SUP_WIDTH_20_40 |
		       IEEE80211_HT_CAP_SM_PS |
		       IEEE80211_HT_CAP_SGI_20 |
		       IEEE80211_HT_CAP_SGI_40 |
		       IEEE80211_HT_CAP_TX_STBC |
		       (1 << IEEE80211_HT_CAP_RX_STBC_SHIFT) |
		       IEEE80211_HT_CAP_MAX_AMSDU,
		.ampdu_factor = IEEE80211_HT_MAX_AMPDU_64K,
		.ampdu_density = IEEE80211_HT_MPDU_DENSITY_2,
		.mcs = {
			.rx_mask = { 0xff, 0xff, 0xff, 0xff, 0, 0, 0, 0, 0, 0 },
			.tx_params = IEEE80211_HT_MCS_TX_DEFINED,
		},
	},
};

static struct ieee80211_supported_band wav500_band_5ghz = {
	.band = NL80211_BAND_5GHZ,
	.channels = wav500_5ghz_channels,
	.n_channels = ARRAY_SIZE(wav500_5ghz_channels),
	.bitrates = wav500_5ghz_rates,
	.n_bitrates = ARRAY_SIZE(wav500_5ghz_rates),
	.ht_cap = {
		.ht_supported = true,
		.cap = IEEE80211_HT_CAP_LDPC_CODING |
		       IEEE80211_HT_CAP_SUP_WIDTH_20_40 |
		       IEEE80211_HT_CAP_SM_PS |
		       IEEE80211_HT_CAP_SGI_20 |
		       IEEE80211_HT_CAP_SGI_40 |
		       IEEE80211_HT_CAP_TX_STBC |
		       (1 << IEEE80211_HT_CAP_RX_STBC_SHIFT) |
		       IEEE80211_HT_CAP_MAX_AMSDU,
		.ampdu_factor = IEEE80211_HT_MAX_AMPDU_64K,
		.ampdu_density = IEEE80211_HT_MPDU_DENSITY_2,
		.mcs = {
			.rx_mask = { 0xff, 0xff, 0xff, 0xff, 0, 0, 0, 0, 0, 0 },
			.tx_params = IEEE80211_HT_MCS_TX_DEFINED,
		},
	},
	.vht_cap = {
		.vht_supported = true,
		.cap = IEEE80211_VHT_CAP_MAX_MPDU_LENGTH_11454 |
		       IEEE80211_VHT_CAP_RXLDPC |
		       IEEE80211_VHT_CAP_SHORT_GI_80 |
		       IEEE80211_VHT_CAP_TXSTBC |
		       IEEE80211_VHT_CAP_RXSTBC_1 |
		       IEEE80211_VHT_CAP_SU_BEAMFORMER_CAPABLE |
		       IEEE80211_VHT_CAP_SU_BEAMFORMEE_CAPABLE |
		       (3 << IEEE80211_VHT_CAP_BEAMFORMEE_STS_SHIFT) |
		       (3 << IEEE80211_VHT_CAP_SOUNDING_DIMENSIONS_SHIFT) |
		       IEEE80211_VHT_CAP_MAX_A_MPDU_LENGTH_EXPONENT_MASK,
		.vht_mcs = {
			.rx_mcs_map = cpu_to_le16(0xffaa),
			.tx_mcs_map = cpu_to_le16(0xffaa),
		},
	},
};

static const u32 wav500_cipher_suites[] = {
	WLAN_CIPHER_SUITE_TKIP,
	WLAN_CIPHER_SUITE_CCMP,
	WLAN_CIPHER_SUITE_AES_CMAC,
};

static int wav500_ndo_open(struct net_device *ndev)
{
	struct wav500_vif *vif = netdev_priv(ndev);
	struct wav500_priv *priv = vif->priv;

	mutex_lock(&priv->napi_lock);
	if (priv->open_vifs == 0) {
		napi_enable(&priv->napi);
		if (READ_ONCE(priv->dp_irq_enabled))
			napi_schedule(&priv->napi);
	}
	priv->open_vifs++;
	mutex_unlock(&priv->napi_lock);
	netif_start_queue(ndev);
	return 0;
}

static int wav500_ndo_stop(struct net_device *ndev)
{
	struct wav500_vif *vif = netdev_priv(ndev);
	struct wav500_priv *priv = vif->priv;

	netif_stop_queue(ndev);
	/* With ndev->lltx = true, wait for any in-flight wav500_ndo_start_xmit()
	 * on other CPUs to finish and flush any batched TX doorbell before
	 * disabling NAPI on the last closing VIF.
	 */
	synchronize_net();
	wav500_dma_tx_flush_db(priv);
	mutex_lock(&priv->napi_lock);
	if (priv->open_vifs > 0 && --priv->open_vifs == 0)
		napi_disable(&priv->napi);
	mutex_unlock(&priv->napi_lock);
	return 0;
}

static netdev_tx_t wav500_ndo_start_xmit(struct sk_buff *skb,
					 struct net_device *ndev)
{
	struct wav500_vif *vif = netdev_priv(ndev);
	struct wav500_priv *priv = vif->priv;
	bool xmit_more = netdev_xmit_more();
	u32 len = skb->len;
	int ret;

	if (!priv->dp_inited || !vif->ap_started) {
		wav500_dma_tx_flush_db(priv);
		dev_core_stats_tx_dropped_inc(ndev);
		dev_kfree_skb_any(skb);
		return NETDEV_TX_OK;
	}

	ret = wav500_dma_tx_data(priv, vif->vap_id, skb, xmit_more);
	if (ret == -EBUSY) {
		bool is_dc = priv->dc_enabled;
		bool is_eapol = wav500_skb_is_eapol(skb);
		u32 wake_thresh;

		/* In DC_MODE_0, normal data TX goes through CBM EQM (not the
		 * host tx_ring); CBM pool exhaustion has no host TX-completion
		 * IRQ to wake a stopped queue, so drop cleanly like
		 * xrx500_cbm_xmit() instead of spinning on NETDEV_TX_BUSY.
		 */
		if (is_dc && !is_eapol) {
			dev_core_stats_tx_dropped_inc(ndev);
			dev_kfree_skb_any(skb);
			return NETDEV_TX_OK;
		}

		wav500_dma_tx_flush_db(priv);
		wake_thresh = priv->tx_ring.count > WAV500_TX_WAKE_HEADROOM ?
			      priv->tx_ring.count - WAV500_TX_WAKE_HEADROOM :
			      priv->tx_ring.count - 1;

		/* Ring full (data tx_ring or EAPOL bss_tx_ring): pause queue
		 * and return NETDEV_TX_BUSY so the qdisc requeues the skb
		 * instead of dropping TCP/EAPOL frames.  Barrier + recheck
		 * prevents a lost wakeup with concurrent NAPI drain.
		 * Do NOT call napi_schedule() here: TX completion MSI on the
		 * radio's pinned IRQ CPU owns IRQ_MASK=0x20 + napi_schedule(),
		 * and scheduling NAPI from an RPS TX CPU hijacks NAPI off the
		 * radio's dedicated VPE and saturates the RPS VPE during UL.
		 */
		netif_stop_queue(ndev);
		smp_mb();
		if ((!is_dc &&
		     READ_ONCE(priv->tx_ring.in_use_cnt) <= wake_thresh &&
		     READ_ONCE(priv->bss_tx_ring.in_use_cnt) < priv->bss_tx_ring.count) ||
		    (is_dc &&
		     READ_ONCE(priv->bss_tx_ring.in_use_cnt) < priv->bss_tx_ring.count))
			netif_wake_queue(ndev);
		return NETDEV_TX_BUSY;
	}
	if (ret) {
		wav500_dma_tx_flush_db(priv);
		dev_core_stats_tx_dropped_inc(ndev);
		dev_kfree_skb_any(skb);
		return NETDEV_TX_OK;
	}

	dev_sw_netstats_tx_add(ndev, 1, len);

	/* Proactively pause before the ring completely fills so backpressure
	 * engages smoothly without hitting the -EBUSY slow path.
	 */
	if (!priv->dc_enabled &&
	    READ_ONCE(priv->tx_ring.in_use_cnt) + WAV500_TX_STOP_HEADROOM >=
	    priv->tx_ring.count) {
		u32 wake_thresh = priv->tx_ring.count > WAV500_TX_WAKE_HEADROOM ?
				  priv->tx_ring.count - WAV500_TX_WAKE_HEADROOM :
				  priv->tx_ring.count - 1;

		netif_stop_queue(ndev);
		smp_mb();
		if (READ_ONCE(priv->tx_ring.in_use_cnt) <= wake_thresh &&
		    READ_ONCE(priv->bss_tx_ring.in_use_cnt) < priv->bss_tx_ring.count)
			netif_wake_queue(ndev);
	}
	return NETDEV_TX_OK;
}

/* Software flow-table (nft_flow_offload) forward path for the AP netdev.
 *
 * phy1-ap0 is a br-lan bridge port, so when the kernel flow table builds the
 * egress path for a LAN->Wi-Fi flow, br_fill_forward_path() records the bridge
 * hop, drops ctx->dev to this netdev and calls us with ctx->daddr set to the
 * client MAC. We confirm the destination is an associated station; if it is,
 * the Wi-Fi leg is this netdev itself, so we emit a DEV_PATH_IEEE80211 hop for
 * it and set ctx->dev to NULL to end the walk (dev_fill_forward_path() loops
 * while ctx->dev advances, and WARNs if a handler leaves it unchanged). The
 * flow table then caches the bridge hop and forwards straight to our TX queue
 * (ndo_start_xmit / PCI rings). An unassociated or unknown destination returns
 * -ENOENT so the flow is left to the normal path rather than being forwarded to
 * a station that is not present.
 *
 * We deliberately do NOT implement ndo_setup_tc(TC_SETUP_FT): a Wi-Fi flow
 * cannot be injected into the PCI radio by the PAE fabric without DCDP, and a
 * stub block callback returning success would make the flow table mark the flow
 * as hardware-offloaded and poll stats for a session that never runs. Software
 * flow offload works with only this ndo in place.
 */
static int wav500_ndo_fill_forward_path(struct net_device_path_ctx *ctx,
					struct net_device_path *path)
{
	struct wav500_vif *vif = netdev_priv(ctx->dev);
	u16 sid;
	bool auth = false;

	if (!vif->ap_started)
		return -ENOENT;

	if (wav500_sta_find_tx(vif->priv, vif->vap_id, ctx->daddr,
			       &sid, &auth) != 0 || !auth)
		return -ENOENT;

	path->type = DEV_PATH_IEEE80211;
	path->dev = ctx->dev;
	ctx->dev = NULL;
	return 0;
}

static int wav500_ndo_setup_tc(struct net_device *ndev,
			       enum tc_setup_type type, void *type_data)
{
	struct wav500_vif *vif = netdev_priv(ndev);

	if (!vif || !vif->priv || !vif->priv->dc_enabled)
		return -EOPNOTSUPP;

	if (type == TC_SETUP_FT && type_data) {
		struct flow_block_offload *bo = type_data;

		/*
		 * Reject new flowtable binds when DCDP is not active (before
		 * firmware boot, after MAC_FATAL, or on DCDP init failure),
		 * while always allowing FLOW_BLOCK_UNBIND so previously bound
		 * blocks can tear down cleanly even after MAC_FATAL.
		 */
		if (bo->command == FLOW_BLOCK_BIND &&
		    !wav500_dc_active(vif->priv))
			return -EOPNOTSUPP;
	}

	return xrx500_dcdp_setup_tc(type, type_data);
}

static const struct net_device_ops wav500_netdev_ops = {
	.ndo_open = wav500_ndo_open,
	.ndo_stop = wav500_ndo_stop,
	.ndo_start_xmit = wav500_ndo_start_xmit,
	.ndo_get_stats64 = dev_get_tstats64,
	.ndo_set_mac_address = eth_mac_addr,
	.ndo_validate_addr = eth_validate_addr,
	.ndo_fill_forward_path = wav500_ndo_fill_forward_path,
	.ndo_setup_tc = wav500_ndo_setup_tc,
};

static u8 wav500_nl_width_to_umi(enum nl80211_chan_width w)
{
	switch (w) {
	case NL80211_CHAN_WIDTH_20_NOHT:
	case NL80211_CHAN_WIDTH_20:
		return 0;
	case NL80211_CHAN_WIDTH_40:
		return 1;
	case NL80211_CHAN_WIDTH_80:
		return 2;
	default:
		return 0;
	}
}

static int wav500_cfg_change_virtual_intf(struct wiphy *wiphy,
					  struct net_device *dev,
					  enum nl80211_iftype type,
					  struct vif_params *params)
{
	struct wav500_vif *vif = netdev_priv(dev);

	if (type != NL80211_IFTYPE_AP)
		return -EOPNOTSUPP;
	if (vif->wdev.iftype != type &&
	    (netif_running(dev) || vif->ap_started))
		return -EBUSY;

	vif->wdev.iftype = type;
	return 0;
}

static void wav500_vif_free_beacon(struct wav500_vif *vif)
{
	kfree(vif->beacon_backup);
	vif->beacon_backup = NULL;
	if (vif->beacon_buf) {
		dma_free_coherent(&vif->priv->pdev->dev, vif->beacon_alloc_len,
				  vif->beacon_buf, vif->beacon_dma);
		vif->beacon_buf = NULL;
		vif->beacon_dma = 0;
		vif->beacon_alloc_len = 0;
	}
}

bool wav500_any_ap_started(struct wav500_priv *priv)
{
	int i;

	for (i = 0; i < WAV500_MAX_VAPS; i++) {
		if (priv->vifs[i] && priv->vifs[i]->ap_started)
			return true;
	}
	return false;
}

static int wav500_apply_chan_tpc(struct wav500_priv *priv, u32 freq,
				 int max_pwr_dbm)
{
	u8 ch = (u8)ieee80211_frequency_to_channel(freq);
	int pwr_dbm = max_pwr_dbm > 0 ? max_pwr_dbm : 20;
	int ret;

	ret = wav500_umi_set_tpc_config(priv, pwr_dbm);
	if (ret)
		return ret;
	ret = wav500_umi_set_tpc_gen5(priv, ch);
	if (ret) {
		WRITE_ONCE(priv->cur_txpower_dbm, 0);
		priv->tpc_dirty = true;
		return ret;
	}
	priv->tpc_dirty = false;
	return 0;
}

static int wav500_restore_chan_tpc(struct wav500_priv *priv, u32 prev_freq)
{
	struct ieee80211_channel *ch_obj;
	int pwr_dbm, ret;

	if (!prev_freq || !priv->fw_ready || !READ_ONCE(priv->radio_on))
		return 0;
	ch_obj = ieee80211_get_channel(priv->wiphy, prev_freq);
	pwr_dbm = (ch_obj && ch_obj->max_power > 0) ? ch_obj->max_power : 20;
	ret = wav500_apply_chan_tpc(priv, prev_freq, pwr_dbm);
	if (ret) {
		dev_err(&priv->pdev->dev,
			"failed to restore TPC for %uMHz (%ddBm): %d; invalidating cur_txpower_dbm\n",
			prev_freq, pwr_dbm, ret);
		WRITE_ONCE(priv->cur_txpower_dbm, 0);
		priv->tpc_dirty = true;
	}
	return ret;
}

static void wav500_del_one_sta(struct wav500_priv *priv, u8 vap_id,
			       const u8 *mac, u16 sid);

static int wav500_cfg_start_ap(struct wiphy *wiphy, struct net_device *dev,
			       struct cfg80211_ap_settings *settings)
{
	struct wav500_vif *vif = netdev_priv(dev);
	struct wav500_priv *priv = vif->priv;
	u32 freq = priv->is_5ghz ? 5180 : 2437;
	u32 center_freq = freq;
	u8 width = 0;
	bool need_chan_set;
	int ret;

	/* Serialize against an in-flight scan or CSA before touching SET_CHAN /
	 * activate, so they never race on the man-req ring or orphan CSA beacons.
	 */
	if (priv->scanning || priv->csa_active)
		return -EBUSY;

	if (!priv->fw_ready) {
		ret = wav500_boot_fw(priv);
		if (ret)
			return ret;
	}
	wav500_cac_abort(priv, true);
	if (READ_ONCE(priv->test_ap_active)) {
		WRITE_ONCE(priv->test_ap_active, false);
		wav500_umi_teardown_vap(priv, 0);
	}

	if (settings->chandef.chan) {
		freq = settings->chandef.chan->center_freq;
		center_freq = settings->chandef.center_freq1 ?: freq;
		width = wav500_nl_width_to_umi(settings->chandef.width);
	}

	if (!priv->pre_activated) {
		ret = wav500_umi_pre_activate(priv);
		if (ret)
			return ret;
	}
	if (!priv->hdk_configured) {
		ret = wav500_umi_hdk_config(priv, 0, WAV500_OFFLINE_CAL_MASK,
					    WAV500_ONLINE_CAL_MASK);
		if (ret)
			return ret;
	}

	bool added_vap = false;
	bool activated_vap = false;
	bool installed_beacon = false;
	bool installed_wmm = false;
	bool turned_radio_on = false;
	u32 prev_op_freq = priv->op_freq;
	u8 prev_op_width = priv->op_width;
	u32 prev_op_cf1 = priv->op_cf1;
	bool prev_radar_enabled = priv->radar_enabled;
	bool changed_tpc = false;
	bool changed_chan = false;
	bool radar_detected = false;

	u16 req_bcn = settings->beacon_interval ?: 100;
	u16 req_dtim = settings->dtim_period ?: 2;

	if (vif->vap_activated && !vif->ap_started &&
	    (vif->activated_bcn_int != req_bcn ||
	     vif->activated_dtim != req_dtim)) {
		ret = wav500_umi_teardown_vap(priv, vif->vap_id);
		if (ret)
			return ret;
	}
	if (!vif->vap_added) {
		ret = wav500_umi_vap_db_op(priv, vif->vap_id, true);
		if (ret)
			return ret;
		added_vap = true;
	}
	if (!vif->vap_activated) {
		ret = wav500_umi_activate_ap(priv, vif->vap_id, dev->dev_addr,
					     settings->ssid, settings->ssid_len,
					     req_bcn, req_dtim);
		if (ret)
			goto err_rollback;
		activated_vap = true;
	}
	if (settings->ssid && settings->ssid_len <= IEEE80211_MAX_SSID_LEN) {
		memcpy(vif->saved_ssid, settings->ssid, settings->ssid_len);
		vif->saved_ssid_len = (u8)settings->ssid_len;
	}

	need_chan_set = !priv->radio_on ||
			priv->tpc_dirty ||
			priv->op_freq != freq ||
			priv->op_width != width ||
			priv->op_cf1 != center_freq;

	if (!priv->radio_on) {
		ret = wav500_umi_set_radio_mode(priv, true);
		if (ret)
			goto err_rollback;
		turned_radio_on = true;
		msleep(200);

		if (!priv->calibrated) {
			ret = wav500_umi_calibrate_all(priv);
			if (ret)
				goto err_rollback;
		}

		WRITE_ONCE(priv->radio_on, true);
		wav500_umi_set_antennas(priv, priv->cur_tx_ant ?: 0x0f,
					priv->cur_rx_ant ?: 0x0f);
		if (READ_ONCE(priv->tx_power_offset))
			wav500_umi_set_tx_power_offset(priv,
				READ_ONCE(priv->tx_power_offset));
	}
	if (!priv->bf_configured) {
		ret = wav500_umi_set_bf_mode(priv, WAV500_BF_MODE_AUTO);
		if (ret)
			goto err_rollback;
	}
	if (!priv->radio_tuned) {
		ret = wav500_umi_apply_radio_tuning(priv);
		if (ret)
			goto err_rollback;
	}

	if (need_chan_set) {
		struct ieee80211_channel *ch_obj =
			ieee80211_get_channel(priv->wiphy, freq);
		int pwr_dbm = (ch_obj && ch_obj->max_power > 0) ?
			      ch_obj->max_power : 20;

		changed_tpc = true;
		ret = wav500_apply_chan_tpc(priv, freq, pwr_dbm);
		if (ret)
			goto err_rollback;

		ret = wav500_umi_set_chan(priv, freq, width, center_freq);
		if (ret)
			goto err_rollback;

		changed_chan = true;
		priv->op_freq = freq;
		priv->op_width = width;
		priv->op_cf1 = center_freq;
	}

	{
		struct ieee80211_channel *ch_obj =
			ieee80211_get_channel(priv->wiphy, freq);

		if (ch_obj && (ch_obj->flags & IEEE80211_CHAN_RADAR)) {
			if (!priv->radar_enabled) {
				ret = wav500_umi_enable_radar(priv, true);
				if (ret)
					goto err_rollback;
			}
		} else if (priv->radar_enabled) {
			wav500_umi_enable_radar(priv, false);
		}
	}

	priv->beacon_interval = settings->beacon_interval ?: 100;

	if (settings->beacon.head && settings->beacon.head_len) {
		ret = wav500_umi_set_beacon(priv, vif->vap_id,
					    settings->beacon.head,
					    settings->beacon.head_len,
					    settings->beacon.tail,
					    settings->beacon.tail_len);
		if (ret)
			goto err_rollback;
		installed_beacon = true;
	}

	ret = wav500_umi_set_wmm_default(priv, vif->vap_id);
	if (ret)
		goto err_rollback;
	installed_wmm = true;
	ret = wav500_umi_set_bss(priv, vif->vap_id);
	if (ret)
		goto err_rollback;

	if (!priv->txop_configured) {
		u32 txop_mode = priv->is_5ghz ? WAV500_TXOP_MODE_FORCED :
						WAV500_TXOP_MODE_DYNAMIC;

		ret = wav500_umi_set_txop_config(priv, WAV500_TXOP_STA_ALL,
						 txop_mode);
		if (ret)
			goto err_rollback;
	}

	{
		unsigned long iflags;

		spin_lock_irqsave(&priv->ind_lock, iflags);
		if (!priv->fw_ready || priv->removing) {
			spin_unlock_irqrestore(&priv->ind_lock, iflags);
			ret = -EIO;
			goto err_rollback;
		}
		if (priv->radar_enabled && priv->radar_pending &&
		    priv->radar_is_radar &&
		    priv->radar_chan_gen == priv->chan_gen) {
			priv->radar_pending = false;
			priv->radar_is_radar = false;
			radar_detected = true;
			spin_unlock_irqrestore(&priv->ind_lock, iflags);
			ret = -EBUSY;
			goto err_rollback;
		}
		WRITE_ONCE(priv->test_ap_active, false);
		vif->ap_started = true;
		netif_carrier_on(dev);
		netif_wake_queue(dev);
		spin_unlock_irqrestore(&priv->ind_lock, iflags);
	}
	wav500_dma_enable_irqs(priv);
	wav500_coc_start(priv);
	mutex_lock(&priv->fw_boot_lock);
	wav500_recovery_snap_free(priv);
	mutex_unlock(&priv->fw_boot_lock);
	return 0;

err_rollback:
	{
		bool teardown_vap = activated_vap || installed_beacon || installed_wmm;
		int rm_ret = 0, db_ret = 0;

		if (teardown_vap && vif->vap_activated) {
			if (priv->fw_ready) {
				if (vif->beacon_set && vif->wmm_set)
					wav500_umi_stop_vap_traffic(priv, vif->vap_id);
				if (priv->fw_ready)
					rm_ret = wav500_umi_remove_vap(priv, vif->vap_id);
			}
			if (!priv->fw_ready || rm_ret == 0) {
				vif->vap_activated = false;
				vif->beacon_set = false;
				vif->wmm_set = false;
			}
		}
		if ((added_vap || teardown_vap) && vif->vap_added &&
		    (!teardown_vap || !priv->fw_ready || rm_ret == 0)) {
			if (priv->fw_ready)
				db_ret = wav500_umi_vap_db_op(priv, vif->vap_id, false);
			if (!priv->fw_ready || db_ret == 0)
				vif->vap_added = false;
		}
	}
	if (turned_radio_on ||
	    (!wav500_any_ap_started(priv) && !priv->scanning &&
	     !priv->cac_active && !READ_ONCE(priv->test_ap_active) &&
	     READ_ONCE(priv->radio_on))) {
		WRITE_ONCE(priv->radio_on, false);
		priv->op_freq = 0;
		priv->op_width = 0;
		priv->op_cf1 = 0;
		WRITE_ONCE(priv->cur_txpower_dbm, 0);
		if (priv->fw_ready) {
			if (priv->radar_enabled)
				wav500_umi_enable_radar(priv, false);
			wav500_umi_set_radio_mode(priv, false);
		}
	} else if ((changed_chan || changed_tpc) && prev_op_freq &&
		   priv->fw_ready && READ_ONCE(priv->radio_on)) {
		if (changed_tpc && wav500_restore_chan_tpc(priv, prev_op_freq))
			dev_warn(&priv->pdev->dev,
				 "rollback: TPC restore for %uMHz failed\n",
				 prev_op_freq);
		if (changed_chan) {
			if (wav500_umi_set_chan(priv, prev_op_freq,
						prev_op_width,
						prev_op_cf1) == 0) {
				priv->op_freq = prev_op_freq;
				priv->op_width = prev_op_width;
				priv->op_cf1 = prev_op_cf1;
			} else {
				priv->op_freq = 0;
				priv->op_width = 0;
				priv->op_cf1 = 0;
			}
		}
		if (priv->radar_enabled != prev_radar_enabled && priv->fw_ready)
			wav500_umi_enable_radar(priv, prev_radar_enabled);
	}
	if (radar_detected && settings->chandef.chan &&
	    READ_ONCE(priv->fw_ready) && !READ_ONCE(priv->removing))
		cfg80211_radar_event(priv->wiphy, &settings->chandef, GFP_KERNEL);
	return ret;
}

static void wav500_invalidate_recovery_snap(struct wav500_priv *priv)
{
	mutex_lock(&priv->fw_boot_lock);
	wav500_recovery_snap_free(priv);
	mutex_unlock(&priv->fw_boot_lock);
}

static int wav500_cfg_change_beacon(struct wiphy *wiphy, struct net_device *dev,
				    struct cfg80211_ap_update *info)
{
	struct wav500_vif *vif = netdev_priv(dev);
	const u8 *head = info->beacon.head;
	size_t head_len = info->beacon.head_len;
	const u8 *tail = info->beacon.tail;
	size_t tail_len = info->beacon.tail_len;
	u8 *saved_head = NULL, *saved_tail = NULL;
	int ret;

	if (!vif->ap_started || !vif->vap_activated)
		return -ENETDOWN;

	if (!head && !tail)
		return 0;

	if (!head) {
		if (!vif->beacon_buf || !vif->beacon_head_len ||
		    vif->beacon_head_len > vif->beacon_alloc_len)
			return -EINVAL;
		saved_head = kmemdup(vif->beacon_buf, vif->beacon_head_len,
				     GFP_KERNEL);
		if (!saved_head)
			return -ENOMEM;
		head = saved_head;
		head_len = vif->beacon_head_len;
	} else if (!head_len) {
		return -EINVAL;
	}

	if (!tail) {
		if (vif->beacon_buf && vif->beacon_tail_len &&
		    vif->beacon_head_len + vif->beacon_tail_len <=
		    vif->beacon_alloc_len) {
			saved_tail = kmemdup((u8 *)vif->beacon_buf +
					     vif->beacon_head_len,
					     vif->beacon_tail_len, GFP_KERNEL);
			if (!saved_tail) {
				kfree(saved_head);
				return -ENOMEM;
			}
			tail = saved_tail;
			tail_len = vif->beacon_tail_len;
		} else {
			tail = NULL;
			tail_len = 0;
		}
	}

	ret = wav500_umi_set_beacon(vif->priv, vif->vap_id,
				    head, head_len, tail, tail_len);
	if (!ret)
		wav500_invalidate_recovery_snap(vif->priv);
	kfree(saved_head);
	kfree(saved_tail);
	return ret;
}

static void wav500_vif_clear_igtk(struct wav500_vif *vif)
{
	unsigned long flags;

	spin_lock_irqsave(&vif->igtk_lock, flags);
	memzero_explicit(vif->igtk, sizeof(vif->igtk));
	memset(vif->igtk_ipn, 0, sizeof(vif->igtk_ipn));
	memset(vif->igtk_valid, 0, sizeof(vif->igtk_valid));
	vif->igtk_active = 0;
	spin_unlock_irqrestore(&vif->igtk_lock, flags);
}

static void wav500_vif_clear_keys(struct wav500_vif *vif)
{
	memzero_explicit(vif->key_data, sizeof(vif->key_data));
	memset(vif->key_len, 0, sizeof(vif->key_len));
	memset(vif->key_cipher, 0, sizeof(vif->key_cipher));
	memset(vif->key_valid, 0, sizeof(vif->key_valid));
	vif->def_key_valid = false;
	vif->def_key_idx = 0;
	vif->def_key_mcast = false;
}

static int wav500_cfg_stop_ap(struct wiphy *wiphy, struct net_device *dev,
			      unsigned int link_id)
{
	struct wav500_vif *vif = netdev_priv(dev);
	struct wav500_priv *priv = vif->priv;
	u8 macs[WAV500_MAX_STAS][ETH_ALEN];
	u16 sids[WAV500_MAX_STAS];
	int i, n;

	wav500_invalidate_recovery_snap(priv);
	vif->ap_started = false;
	WRITE_ONCE(priv->test_ap_active, false);
	wav500_vif_clear_igtk(vif);
	wav500_vif_clear_keys(vif);
	netif_carrier_off(dev);

	wav500_cac_abort_ndev(priv, dev, -1, true);
	wav500_csa_cancel_vif(vif);

	if (!wav500_any_ap_started(priv)) {
		wav500_coc_stop(priv);
		wiphy_delayed_work_cancel(priv->wiphy, &priv->scan_work);
		wav500_cac_abort(priv, true);
		wav500_csa_cancel(priv);
	}

	n = wav500_sta_snapshot_vap(priv, vif->vap_id, macs, sids,
				    WAV500_MAX_STAS);
	for (i = 0; i < n; i++)
		wav500_del_one_sta(priv, vif->vap_id, macs[i], sids[i]);

	/* Tear down the VAP while the radio is still ON (before scan_finish or
	 * RADIO_MODE(false) powers the radio down).
	 */
	int td_ret = wav500_umi_teardown_vap(priv, vif->vap_id);

	if (td_ret)
		dev_warn(&priv->pdev->dev,
			 "stop_ap: VAP %u firmware teardown incomplete: %d\n",
			 vif->vap_id, td_ret);

	if (!wav500_any_ap_started(priv)) {
		priv->op_freq = 0;
		priv->op_width = 0;
		priv->op_cf1 = 0;
		wav500_scan_finish(priv, true);
		if (READ_ONCE(priv->radio_on)) {
			WRITE_ONCE(priv->radio_on, false);
			if (priv->fw_ready) {
				if (priv->radar_enabled)
					wav500_umi_enable_radar(priv, false);
				wav500_umi_set_radio_mode(priv, false);
			}
		}
	}
	return td_ret;
}

static struct wireless_dev *
wav500_cfg_add_virtual_intf(struct wiphy *wiphy, const char *name,
			    unsigned char name_assign_type,
			    enum nl80211_iftype type,
			    struct vif_params *params)
{
	struct wav500_priv *priv = wiphy_priv(wiphy);
	struct net_device *ndev;
	struct wav500_vif *vif;
	u8 mac[ETH_ALEN];
	int vap_id, ret;

	if (READ_ONCE(priv->removing))
		return ERR_PTR(-ENODEV);
	if (type != NL80211_IFTYPE_AP)
		return ERR_PTR(-EOPNOTSUPP);

	for (vap_id = 0; vap_id < WAV500_MAX_VAPS; vap_id++) {
		if (!priv->vifs[vap_id])
			break;
	}
	if (vap_id >= WAV500_MAX_VAPS)
		return ERR_PTR(-ENOSPC);

	ndev = alloc_netdev(sizeof(*vif), name, name_assign_type, ether_setup);
	if (!ndev)
		return ERR_PTR(-ENOMEM);

	dev_net_set(ndev, wiphy_net(wiphy));

	vif = netdev_priv(ndev);
	vif->ndev = ndev;
	vif->priv = priv;
	vif->vap_id = (u8)vap_id;
	spin_lock_init(&vif->igtk_lock);
	vif->wdev.wiphy = wiphy;
	vif->wdev.netdev = ndev;
	vif->wdev.iftype = type;

	ndev->netdev_ops = &wav500_netdev_ops;
	ndev->lltx = true;
	ndev->pcpu_stat_type = NETDEV_PCPU_STAT_TSTATS;
	ndev->ieee80211_ptr = &vif->wdev;
	ndev->needs_free_netdev = true;
	SET_NETDEV_DEV(ndev, &priv->pdev->dev);

	if (params && is_valid_ether_addr(params->macaddr)) {
		memcpy(mac, params->macaddr, ETH_ALEN);
	} else {
		memcpy(mac, priv->mac_addr, ETH_ALEN);
		if (vap_id > 0) {
			mac[0] = (mac[0] & 0xfc) | 0x02;
			mac[5] = (mac[5] + vap_id) & 0xff;
		}
	}
	eth_hw_addr_set(ndev, mac);
	netif_carrier_off(ndev);

	ret = cfg80211_register_netdevice(ndev);
	if (ret) {
		free_netdev(ndev);
		return ERR_PTR(ret);
	}

	WRITE_ONCE(priv->vifs[vap_id], vif);
	if (!READ_ONCE(priv->primary_vif))
		WRITE_ONCE(priv->primary_vif, vif);
	wav500_dcdp_bind_vif(vif);

	dev_info(&priv->pdev->dev, "added vif %s (vap=%u MAC=%pM)\n",
		 ndev->name, vap_id, mac);
	return &vif->wdev;
}

static int wav500_cfg_del_virtual_intf(struct wiphy *wiphy,
				       struct wireless_dev *wdev)
{
	struct wav500_vif *vif = container_of(wdev, struct wav500_vif, wdev);
	struct wav500_priv *priv = vif->priv;
	struct net_device *ndev = vif->ndev;
	u8 vap_id = vif->vap_id;
	int i;

	bool cancel_scan = false;

	wav500_invalidate_recovery_snap(priv);

	spin_lock_bh(&priv->dp_lock);
	if (priv->scanning && priv->scan_req && priv->scan_req->wdev == wdev) {
		priv->scan_aborted = true;
		cancel_scan = true;
	}
	spin_unlock_bh(&priv->dp_lock);
	wav500_cac_abort_ndev(priv, ndev, -1, true);
	if (priv->csa_ndev == ndev)
		priv->csa_ndev = NULL;
	wav500_csa_cancel_vif(vif);

	if (vif->ap_started) {
		wav500_cfg_stop_ap(wiphy, ndev, 0);
	} else if (vif->vap_activated || vif->vap_added) {
		if (vap_id == 0)
			WRITE_ONCE(priv->test_ap_active, false);
		if (wav500_umi_teardown_vap(priv, vap_id))
			dev_warn(&priv->pdev->dev,
				 "del_vif: VAP %u firmware teardown incomplete\n",
				 vap_id);
	}

	if (cancel_scan) {
		wiphy_delayed_work_cancel(priv->wiphy, &priv->scan_work);
		wav500_scan_finish(priv, true);
	}

	if (!wav500_any_ap_started(priv) && !priv->scanning &&
	    !priv->cac_active && !READ_ONCE(priv->test_ap_active) &&
	    READ_ONCE(priv->radio_on)) {
		WRITE_ONCE(priv->radio_on, false);
		priv->op_freq = 0;
		priv->op_width = 0;
		priv->op_cf1 = 0;
		wav500_coc_stop(priv);
		if (priv->fw_ready) {
			if (priv->radar_enabled)
				wav500_umi_enable_radar(priv, false);
			wav500_umi_set_radio_mode(priv, false);
		}
	}

	{
		unsigned long iflags;

		spin_lock_irqsave(&priv->ind_lock, iflags);
		if (vap_id < WAV500_MAX_VAPS && priv->vifs[vap_id] == vif)
			WRITE_ONCE(priv->vifs[vap_id], NULL);

		if (priv->primary_vif == vif) {
			struct wav500_vif *next = NULL;

			for (i = 0; i < WAV500_MAX_VAPS; i++) {
				if (priv->vifs[i]) {
					next = priv->vifs[i];
					break;
				}
			}
			WRITE_ONCE(priv->primary_vif, next);
		}
		spin_unlock_irqrestore(&priv->ind_lock, iflags);
	}

	/* NAPI runs on a shared dummy napi_dev. napi_synchronize() loops
	 * forever while NAPI_STATE_SCHED is held by a disabled NAPI (after
	 * netif_napi_add() or napi_disable()), so only synchronize while
	 * open_vifs > 0 (NAPI enabled) under napi_lock.
	 */
	mutex_lock(&priv->napi_lock);
	if (priv->napi_dev && priv->open_vifs > 0)
		napi_synchronize(&priv->napi);
	mutex_unlock(&priv->napi_lock);

	wav500_dcdp_unbind_vif(vif);
	wav500_vif_clear_igtk(vif);
	wav500_vif_clear_keys(vif);
	wav500_vif_free_beacon(vif);
	dev_info(&priv->pdev->dev, "removed vif %s (vap=%u)\n",
		 ndev->name, vap_id);
	cfg80211_unregister_netdevice(ndev);
	return 0;
}

static int wav500_cfg_add_key(struct wiphy *wiphy, struct net_device *netdev,
			      int link_id, u8 key_index, bool pairwise,
			      const u8 *mac_addr, struct key_params *params)
{
	struct wav500_vif *vif = netdev_priv(netdev);
	struct wav500_priv *priv = vif->priv;
	u16 sid = 0x3ffa;

	if (!priv->fw_ready || !vif->vap_added)
		return -ENODEV;

	/* IEEE 802.11w broadcast management key (IGTK, key_idx 4..5) is handled
	 * in software via BIP-CMAC-128; FW UMI_SET_KEY crashes on idx > 3.
	 */
	if (params && params->cipher == WLAN_CIPHER_SUITE_AES_CMAC) {
		unsigned long flags;
		u64 ipn = 0;
		u8 slot;

		if (pairwise || (key_index != 4 && key_index != 5) ||
		    !params->key || params->key_len != 16)
			return -EINVAL;
		slot = key_index - 4;
		if (params->seq_len) {
			int i;

			if (!params->seq || params->seq_len < 6)
				return -EINVAL;
			for (i = 0; i < 6; i++)
				ipn |= (u64)params->seq[i] << (8 * i);
		}
		spin_lock_irqsave(&vif->igtk_lock, flags);
		memcpy(vif->igtk[slot], params->key, 16);
		vif->igtk_ipn[slot] = ipn;
		vif->igtk_valid[slot] = true;
		spin_unlock_irqrestore(&vif->igtk_lock, flags);
		wav500_invalidate_recovery_snap(priv);
		return 0;
	}
	if (key_index > 3)
		return -EINVAL;

	if (pairwise) {
		if (!mac_addr || wav500_sta_find_sid(priv, vif->vap_id, mac_addr, &sid))
			return -ENOENT;
	}
	{
		int ret = wav500_umi_set_key(priv, vif->vap_id, sid, key_index,
					     pairwise, params);
		if (!ret && !pairwise && key_index <= 3) {
			vif->key_valid[key_index] = true;
			if (params && params->key && params->key_len <= 32) {
				memcpy(vif->key_data[key_index], params->key,
				       params->key_len);
				vif->key_len[key_index] = (u8)params->key_len;
				vif->key_cipher[key_index] = params->cipher;
			}
			wav500_invalidate_recovery_snap(priv);
		}
		return ret;
	}
}

static int wav500_cfg_del_key(struct wiphy *wiphy, struct net_device *netdev,
			      int link_id, u8 key_index, bool pairwise,
			      const u8 *mac_addr)
{
	struct wav500_vif *vif = netdev_priv(netdev);

	if (!pairwise && (key_index == 4 || key_index == 5)) {
		unsigned long flags;
		u8 slot = key_index - 4;

		spin_lock_irqsave(&vif->igtk_lock, flags);
		memzero_explicit(vif->igtk[slot], sizeof(vif->igtk[slot]));
		vif->igtk_ipn[slot] = 0;
		vif->igtk_valid[slot] = false;
		if (vif->igtk_active == key_index)
			vif->igtk_active = 0;
		spin_unlock_irqrestore(&vif->igtk_lock, flags);
		wav500_invalidate_recovery_snap(vif->priv);
		return 0;
	}
	if (!pairwise && key_index <= 3) {
		vif->key_valid[key_index] = false;
		memzero_explicit(vif->key_data[key_index],
				 sizeof(vif->key_data[key_index]));
		vif->key_len[key_index] = 0;
		vif->key_cipher[key_index] = 0;
		if (vif->def_key_valid && vif->def_key_idx == key_index)
			vif->def_key_valid = false;
		wav500_invalidate_recovery_snap(vif->priv);
	}

	/* Confirmed against vendor mtlk.ko (_del_key): WAV500 FW has no
	 * UMI_CLEAR_KEY command (cipher=0 in UMI_SET_KEY is TKIP, not NONE).
	 * FW clears pairwise keys on STA_REMOVE and overwrites on SET_KEY.
	 */
	return 0;
}

static int wav500_cfg_set_default_key(struct wiphy *wiphy,
				      struct net_device *netdev, int link_id,
				      u8 key_index, bool unicast,
				      bool multicast)
{
	struct wav500_vif *vif = netdev_priv(netdev);
	struct wav500_priv *priv = vif->priv;

	if (!priv->fw_ready || !vif->vap_added)
		return -ENODEV;
	if (key_index > 3)
		return -EINVAL;
	if (!vif->key_valid[key_index])
		return -ENOENT;
	{
		bool is_group = multicast || !unicast;
		int ret = wav500_umi_set_default_key(priv, vif->vap_id, 0x3ffa,
						     is_group, key_index);
		if (!ret) {
			vif->def_key_idx = key_index;
			vif->def_key_mcast = is_group;
			vif->def_key_valid = true;
			wav500_invalidate_recovery_snap(priv);
		}
		return ret;
	}
}

static int wav500_cfg_set_default_mgmt_key(struct wiphy *wiphy,
					   struct net_device *netdev,
					   int link_id, u8 key_index)
{
	struct wav500_vif *vif = netdev_priv(netdev);
	unsigned long flags;
	u8 slot;

	if (key_index != 4 && key_index != 5)
		return -EINVAL;
	slot = key_index - 4;

	spin_lock_irqsave(&vif->igtk_lock, flags);
	if (!vif->igtk_valid[slot]) {
		spin_unlock_irqrestore(&vif->igtk_lock, flags);
		return -ENOENT;
	}
	vif->igtk_active = key_index;
	spin_unlock_irqrestore(&vif->igtk_lock, flags);
	wav500_invalidate_recovery_snap(vif->priv);
	return 0;
}

static int wav500_cfg_add_station(struct wiphy *wiphy, struct net_device *dev,
				  const u8 *mac,
				  struct station_parameters *params)
{
	struct wav500_vif *vif = netdev_priv(dev);
	struct wav500_priv *priv = vif->priv;
	u16 sid = 0;
	int ret;

	bool authorized;

	if (!priv->fw_ready || !vif->vap_added || !vif->ap_started)
		return -ENODEV;

	authorized = params &&
		     (params->sta_flags_mask & BIT(NL80211_STA_FLAG_AUTHORIZED)) &&
		     (params->sta_flags_set & BIT(NL80211_STA_FLAG_AUTHORIZED));

	/* Re-adding an already-registered station (same or other VAP on this
	 * radio) replaces its FW entry so the radio-wide SID table never collides.
	 */
	{
		int v;

		for (v = 0; v < WAV500_MAX_VAPS; v++) {
			if (!wav500_sta_find_sid(priv, (u8)v, mac, &sid))
				wav500_del_one_sta(priv, (u8)v, mac, sid);
		}
	}

	ret = wav500_umi_request_sid(priv, mac, &sid);
	if (ret)
		return ret;
	if (sid >= WAV500_MAX_SID || sid == 0x80) {
		dev_err(&priv->pdev->dev,
			"UMI REQUEST_SID(%pM) returned out-of-range sid=%u\n",
			mac, sid);
		wav500_umi_remove_sid(priv, sid);
		return -EIO;
	}

	ret = wav500_umi_add_sta(priv, vif->vap_id, sid, mac, params);
	if (ret) {
		wav500_umi_remove_sid(priv, sid);
		return ret;
	}

	ret = wav500_sta_register(priv, mac, sid, vif->vap_id, authorized);
	if (ret) {
		wav500_umi_stop_sid(priv, sid);
		wav500_umi_remove_sta(priv, sid);
		wav500_umi_remove_sid(priv, sid);
		return ret;
	}
	return 0;
}

static int wav500_cfg_change_station(struct wiphy *wiphy, struct net_device *dev,
				     const u8 *mac,
				     struct station_parameters *params)
{
	struct wav500_vif *vif = netdev_priv(dev);

	if (params &&
	    (params->sta_flags_mask & BIT(NL80211_STA_FLAG_AUTHORIZED))) {
		bool auth = !!(params->sta_flags_set &
			       BIT(NL80211_STA_FLAG_AUTHORIZED));

		return wav500_sta_set_authorized(vif->priv, vif->vap_id, mac, auth);
	}
	return 0;
}

static void wav500_del_one_sta(struct wav500_priv *priv, u8 vap_id,
			       const u8 *mac, u16 sid)
{
	/* Unregister from host datapath (including synchronize_net()) BEFORE
	 * stopping/removing the SID in FW so no concurrent TX can enqueue new
	 * HDs after UMI_STOP_TRAFFIC.
	 */
	wav500_sta_unregister(priv, vap_id, mac);
	{
		struct xrx500_dcdp_port *dcdp = wav500_dc_port(priv);

		if (dcdp)
			xrx500_dcdp_flush_subif(dcdp,
						((u16)(vap_id & 0xf) << 8) |
						(sid & 0xffU));
	}
	if (priv->fw_ready) {
		wav500_umi_stop_sid(priv, sid);
		wav500_umi_remove_sta(priv, sid);
		wav500_umi_remove_sid(priv, sid);
	}
	pr_info("wav500 del_station %pM vap=%u sid=%u: sent=%u done=%u in_use=%d\n",
		mac, vap_id, sid, priv->tx_data_count, priv->tx_done_count,
		bitmap_weight(priv->tx_ring.in_use, priv->tx_ring.count));
}

static int wav500_cfg_del_station(struct wiphy *wiphy, struct net_device *dev,
				  struct station_del_parameters *params)
{
	struct wav500_vif *vif = netdev_priv(dev);
	struct wav500_priv *priv = vif->priv;
	u16 sid = 0;

	if (!params->mac) {
		u8 macs[WAV500_MAX_STAS][ETH_ALEN];
		u16 sids[WAV500_MAX_STAS];
		int i, n;

		n = wav500_sta_snapshot_vap(priv, vif->vap_id, macs, sids,
					    WAV500_MAX_STAS);
		for (i = 0; i < n; i++)
			wav500_del_one_sta(priv, vif->vap_id, macs[i], sids[i]);
		return 0;
	}
	if (!wav500_sta_find_sid(priv, vif->vap_id, params->mac, &sid))
		wav500_del_one_sta(priv, vif->vap_id, params->mac, sid);
	return 0;
}

static void wav500_cmac_gf_mul_x(u8 *out, const u8 *in)
{
	u8 carry = 0;
	int i;

	for (i = 15; i >= 0; i--) {
		out[i] = (in[i] << 1) | carry;
		carry = (in[i] >> 7) & 1;
	}
	if (in[0] & 0x80)
		out[15] ^= 0x87;
}

struct wav500_cmac_stream {
	struct crypto_aes_ctx ctx;
	u8 x[AES_BLOCK_SIZE];
	u8 buf[AES_BLOCK_SIZE];
	size_t buf_len;
};

static void wav500_cmac_xor_block(u8 *dst, const u8 *src)
{
	int i;

	for (i = 0; i < AES_BLOCK_SIZE; i++)
		dst[i] ^= src[i];
}

static void wav500_cmac_update(struct wav500_cmac_stream *s,
			       const u8 *data, size_t len)
{
	while (len > 0) {
		size_t take;

		if (s->buf_len == AES_BLOCK_SIZE) {
			wav500_cmac_xor_block(s->x, s->buf);
			aes_encrypt(&s->ctx, s->x, s->x);
			s->buf_len = 0;
		}
		take = min_t(size_t, len, AES_BLOCK_SIZE - s->buf_len);
		memcpy(s->buf + s->buf_len, data, take);
		s->buf_len += take;
		data += take;
		len -= take;
	}
}

static int wav500_aes128_cmac_bip(const u8 key[16],
				  const u8 aad[20],
				  const u8 *body, size_t body_len,
				  const u8 mmie[18], u8 mic_out[8])
{
	struct wav500_cmac_stream s;
	u8 k1[AES_BLOCK_SIZE], k2[AES_BLOCK_SIZE], l[AES_BLOCK_SIZE] = { };
	int ret;

	memset(&s, 0, sizeof(s));
	ret = aes_expandkey(&s.ctx, key, AES_KEYSIZE_128);
	if (ret)
		return ret;

	aes_encrypt(&s.ctx, l, l);
	wav500_cmac_gf_mul_x(k1, l);
	wav500_cmac_gf_mul_x(k2, k1);

	wav500_cmac_update(&s, aad, 20);
	if (body && body_len)
		wav500_cmac_update(&s, body, body_len);
	wav500_cmac_update(&s, mmie, 18);

	if (s.buf_len == AES_BLOCK_SIZE) {
		wav500_cmac_xor_block(s.buf, k1);
	} else {
		s.buf[s.buf_len++] = 0x80;
		while (s.buf_len < AES_BLOCK_SIZE)
			s.buf[s.buf_len++] = 0x00;
		wav500_cmac_xor_block(s.buf, k2);
	}
	wav500_cmac_xor_block(s.x, s.buf);
	aes_encrypt(&s.ctx, s.x, s.x);
	memcpy(mic_out, s.x, 8);

	memzero_explicit(&s, sizeof(s));
	memzero_explicit(k1, sizeof(k1));
	memzero_explicit(k2, sizeof(k2));
	memzero_explicit(l, sizeof(l));
	return 0;
}

static bool wav500_is_robust_mgmt_bcast(const u8 *buf, size_t len)
{
	__le16 fc;

	if (len < 24)
		return false;
	/* addr1 sits at byte offset 4 */
	if (!(buf[4] & 0x01))
		return false;
	fc = get_unaligned((const __le16 *)buf);
	/* IEEE 802.11-2020 12.5.4.3.2: BIP applies only to Protected=0 frames
	 * that do not already carry a trailing MMIE IE.
	 */
	if (ieee80211_has_protected(fc))
		return false;
	if (len >= 24 + 18 && buf[len - 18] == WLAN_EID_MMIE &&
	    buf[len - 17] == 16)
		return false;
	if (ieee80211_is_deauth(fc) || ieee80211_is_disassoc(fc))
		return true;
	if (ieee80211_is_action(fc) && len >= IEEE80211_MIN_ACTION_SIZE) {
		u8 cat = buf[24];

		return cat != WLAN_CATEGORY_PUBLIC &&
		       cat != WLAN_CATEGORY_HT &&
		       cat != WLAN_CATEGORY_WNM_UNPROTECTED &&
		       cat != WLAN_CATEGORY_SELF_PROTECTED &&
		       cat != WLAN_CATEGORY_UNPROT_DMG &&
		       cat != WLAN_CATEGORY_VHT &&
		       cat != WLAN_CATEGORY_S1G &&
		       cat != WLAN_CATEGORY_VENDOR_SPECIFIC;
	}
	return false;
}

/* Transmit a management frame, appending an 18-byte software BIP-CMAC-128
 * MMIE when the frame is a group-addressed robust management frame and the
 * VIF has an active IGTK (802.11w / WPA3-SAE PMF).
 */
static int wav500_tx_mgmt_maybe_bip(struct wav500_vif *vif, const u8 *buf,
				    size_t len, u64 *cookie_out)
{
	struct wav500_priv *priv = vif->priv;
	u64 c = 0;

	if (wav500_is_robust_mgmt_bcast(buf, len)) {
		unsigned long flags;
		u8 key[16];
		u64 ipn = 0;
		u8 key_idx = 0;
		u8 *signed_buf = NULL;
		bool have_igtk = false;

		if (len <= WAV500_BSS_BUF_SIZE - 18)
			signed_buf = kmalloc(len + 18, GFP_KERNEL);

		spin_lock_irqsave(&vif->igtk_lock, flags);
		if (vif->igtk_active == 4 || vif->igtk_active == 5) {
			u8 slot = vif->igtk_active - 4;

			if (vif->igtk_valid[slot]) {
				if (len > WAV500_BSS_BUF_SIZE - 18) {
					spin_unlock_irqrestore(&vif->igtk_lock, flags);
					kfree(signed_buf);
					return -EMSGSIZE;
				}
				if (!signed_buf) {
					spin_unlock_irqrestore(&vif->igtk_lock, flags);
					return -ENOMEM;
				}
				if (vif->igtk_ipn[slot] >= 0xffffffffffffULL) {
					spin_unlock_irqrestore(&vif->igtk_lock, flags);
					kfree(signed_buf);
					return -EOVERFLOW;
				}
				memcpy(key, vif->igtk[slot], sizeof(key));
				ipn = ++vif->igtk_ipn[slot];
				key_idx = vif->igtk_active;
				have_igtk = true;
			}
		}
		spin_unlock_irqrestore(&vif->igtk_lock, flags);

		if (have_igtk) {
			__le16 aad_fc = get_unaligned((const __le16 *)buf) &
				~cpu_to_le16(IEEE80211_FCTL_RETRY |
					     IEEE80211_FCTL_PM |
					     IEEE80211_FCTL_MOREDATA);
			u8 aad[20];
			u8 mmie[18] = { };
			int i, ret;

			memcpy(aad, &aad_fc, 2);
			memcpy(aad + 2, buf + 4, 3 * ETH_ALEN);

			mmie[0] = WLAN_EID_MMIE;
			mmie[1] = 16;
			put_unaligned_le16(key_idx, &mmie[2]);
			for (i = 0; i < 6; i++)
				mmie[4 + i] = (u8)((ipn >> (8 * i)) & 0xff);

			ret = wav500_aes128_cmac_bip(key, aad,
						     buf + 24,
						     len - 24,
						     mmie, &mmie[10]);
			memzero_explicit(key, sizeof(key));
			if (ret) {
				kfree(signed_buf);
				return ret;
			}

			memcpy(signed_buf, buf, len);
			memcpy(signed_buf + len, mmie, sizeof(mmie));

			if (cookie_out) {
				c = ++priv->mgmt_cookie;
				if (!c)
					c = ++priv->mgmt_cookie;
				*cookie_out = c;
			}

			ret = wav500_dma_tx_mgmt(priv, vif->vap_id, signed_buf,
						 len + sizeof(mmie), c);
			kfree(signed_buf);
			return ret;
		}
		kfree(signed_buf);
	}

	if (cookie_out) {
		c = ++priv->mgmt_cookie;
		if (!c)
			c = ++priv->mgmt_cookie;
		*cookie_out = c;
	}

	return wav500_dma_tx_mgmt(priv, vif->vap_id, buf, len, c);
}

static int wav500_cfg_mgmt_tx(struct wiphy *wiphy, struct wireless_dev *wdev,
			      struct cfg80211_mgmt_tx_params *params,
			      u64 *cookie)
{
	struct wav500_vif *vif = container_of(wdev, struct wav500_vif, wdev);
	struct wav500_priv *priv = vif->priv;

	if (!READ_ONCE(priv->dp_inited) || !READ_ONCE(priv->fw_ready) ||
	    !params->buf || !params->len)
		return -ENODEV;

	return wav500_tx_mgmt_maybe_bip(vif, params->buf, params->len, cookie);
}

static int wav500_cfg_connect(struct wiphy *wiphy, struct net_device *dev,
			      struct cfg80211_connect_params *sme)
{
	return -EOPNOTSUPP;
}

static int wav500_cfg_disconnect(struct wiphy *wiphy, struct net_device *dev,
				 u16 reason_code)
{
	return -EOPNOTSUPP;
}

static int wav500_cfg_get_station(struct wiphy *wiphy, struct net_device *dev,
				  const u8 *mac, struct station_info *sinfo)
{
	struct wav500_vif *vif = netdev_priv(dev);

	return wav500_sta_fill_sinfo(vif->priv, vif->vap_id, mac, sinfo);
}

static int wav500_cfg_dump_station(struct wiphy *wiphy, struct net_device *dev,
				   int idx, u8 *mac,
				   struct station_info *sinfo)
{
	struct wav500_vif *vif = netdev_priv(dev);

	return wav500_sta_dump_idx(vif->priv, vif->vap_id, idx, mac, sinfo);
}

static int wav500_cfg_set_wiphy_params(struct wiphy *wiphy, int radio_idx,
				       u32 changed)
{
	return -EOPNOTSUPP;
}

static void wav500_cfg_update_mgmt_frame_reg(struct wiphy *wiphy,
					     struct wireless_dev *wdev,
					     struct mgmt_frame_regs *upd)
{
}

/* FullMAC scan: there is no mac80211 software scan for this driver.  We
 * sweep the requested channels with UMI SET_CHAN and let the firmware
 * deliver Beacon/Probe-Response frames on the BSS-RX ring; wav500_dma.c
 * routes those to cfg80211_inform_bss_frame() while priv->scanning is set,
 * then we restore the operating channel and report cfg80211_scan_done().
 */
static int wav500_survey_slot(struct wav500_priv *priv, u32 freq)
{
	enum nl80211_band band_id = priv->is_5ghz ? NL80211_BAND_5GHZ :
						    NL80211_BAND_2GHZ;
	struct ieee80211_supported_band *sband = priv->wiphy->bands[band_id];
	int i;

	if (!sband)
		return -1;
	for (i = 0; i < sband->n_channels && i < WAV500_MAX_SURVEY_CHANS; i++) {
		if (sband->channels[i].center_freq == freq)
			return i;
	}
	return -1;
}

static void wav500_survey_visit_chan(struct wav500_priv *priv, u32 freq)
{
	int slot = wav500_survey_slot(priv, freq);

	if (slot < 0)
		return;
	spin_lock_bh(&priv->dp_lock);
	priv->survey[slot].freq = freq;
	priv->survey[slot].time_ms = WAV500_SCAN_DWELL_MS;
	priv->survey[slot].busy_ms = 1;
	priv->survey[slot].noise_dbm = -95;
	priv->survey[slot].valid = true;
	spin_unlock_bh(&priv->dp_lock);
}

/* Called from wav500_drain_bss_rx() with priv->dp_lock already held. */
void wav500_survey_record_rx(struct wav500_priv *priv, u32 freq, int rssi_dbm)
{
	int slot = wav500_survey_slot(priv, freq);
	struct wav500_chan_survey *s;
	u64 add_busy, max_busy;

	if (slot < 0)
		return;

	s = &priv->survey[slot];
	if (!s->valid) {
		s->freq = freq;
		s->time_ms = WAV500_SCAN_DWELL_MS;
		s->busy_ms = 1;
		s->noise_dbm = -95;
		s->valid = true;
	}

	if (rssi_dbm >= -55)
		add_busy = 15;
	else if (rssi_dbm >= -65)
		add_busy = 9;
	else if (rssi_dbm >= -75)
		add_busy = 5;
	else if (rssi_dbm >= -85)
		add_busy = 2;
	else
		add_busy = 1;

	max_busy = (s->time_ms * 95) / 100;
	if (s->busy_ms + add_busy > max_busy)
		s->busy_ms = max_busy;
	else
		s->busy_ms += add_busy;

	if (rssi_dbm >= -65 && s->noise_dbm < -82)
		s->noise_dbm += 2;
	else if (s->noise_dbm < -88)
		s->noise_dbm += 1;
}

static int wav500_cfg_dump_survey(struct wiphy *wiphy, struct net_device *dev,
				  int idx, struct survey_info *info)
{
	struct wav500_priv *priv = wiphy_priv(wiphy);
	enum nl80211_band band_id = priv->is_5ghz ? NL80211_BAND_5GHZ :
						    NL80211_BAND_2GHZ;
	struct ieee80211_supported_band *sband = wiphy->bands[band_id];

	if (!sband || idx < 0 || idx >= sband->n_channels ||
	    idx >= WAV500_MAX_SURVEY_CHANS)
		return -ENOENT;

	memset(info, 0, sizeof(*info));
	info->channel = &sband->channels[idx];

	spin_lock_bh(&priv->dp_lock);
	if (priv->survey[idx].valid) {
		info->filled = SURVEY_INFO_NOISE_DBM | SURVEY_INFO_TIME |
			       SURVEY_INFO_TIME_BUSY;
		info->noise = priv->survey[idx].noise_dbm;
		info->time = priv->survey[idx].time_ms;
		info->time_busy = priv->survey[idx].busy_ms;
	}
	spin_unlock_bh(&priv->dp_lock);

	if (priv->op_freq && priv->op_freq == info->channel->center_freq)
		info->filled |= SURVEY_INFO_IN_USE;

	return 0;
}

static void wav500_halt_ap_vif(struct wav500_priv *priv, struct wav500_vif *vif);

static void wav500_scan_finish(struct wav500_priv *priv, bool aborted)
{
	struct cfg80211_scan_request *req;
	struct cfg80211_scan_info info = { .aborted = aborted };
	u32 informs;

	/* Synchronize with wav500_drain_bss_rx() under dp_lock so no softirq
	 * can dereference scan_req after we hand it back to cfg80211_scan_done.
	 */
	spin_lock_bh(&priv->dp_lock);
	if (!priv->scanning) {
		spin_unlock_bh(&priv->dp_lock);
		return;
	}
	req = priv->scan_req;
	informs = priv->scan_inform_count;
	WRITE_ONCE(priv->scanning, false);
	priv->scan_aborted = false;
	priv->scan_req = NULL;
	spin_unlock_bh(&priv->dp_lock);

	dev_info(&priv->pdev->dev,
		 "scan: done aborted=%d informs=%u last=%uMHz op_freq=%u\n",
		 info.aborted, informs, priv->cur_freq, priv->op_freq);

	if ((wav500_any_ap_started(priv) || READ_ONCE(priv->test_ap_active)) &&
	    priv->op_freq && READ_ONCE(priv->radio_on) && priv->fw_ready) {
		int ret = wav500_umi_set_chan(priv, priv->op_freq,
					      priv->op_width, priv->op_cf1);

		if (ret) {
			msleep(20);
			ret = wav500_umi_set_chan(priv, priv->op_freq,
						  priv->op_width,
						  priv->op_cf1);
		}
		if (ret) {
			int v;

			dev_err(&priv->pdev->dev,
				"scan: failed to return to op_freq=%uMHz (%d); aborting scan and halting active APs\n",
				priv->op_freq, ret);
			info.aborted = true;
			WRITE_ONCE(priv->scan_offchan, false);
			atomic_set(&priv->reg_tpc_pending, 0);
			for (v = 0; v < WAV500_MAX_VAPS; v++) {
				struct wav500_vif *vif = priv->vifs[v];

				if (vif && vif->ap_started)
					wav500_halt_ap_vif(priv, vif);
			}
		} else if (atomic_xchg(&priv->reg_tpc_pending, 0)) {
			struct ieee80211_channel *ch =
				ieee80211_get_channel(priv->wiphy,
						      priv->op_freq);

			if (ch && ch->max_power > 0)
				wav500_umi_set_tpc_config(priv, ch->max_power);
		}
	} else {
		atomic_set(&priv->reg_tpc_pending, 0);
		if (!wav500_any_ap_started(priv) && !priv->cac_active &&
		    !READ_ONCE(priv->test_ap_active) &&
		    READ_ONCE(priv->radio_on)) {
			wav500_coc_stop(priv);
			WRITE_ONCE(priv->radio_on, false);
			if (priv->fw_ready)
				wav500_umi_set_radio_mode(priv, false);
		}
		WRITE_ONCE(priv->scan_offchan, false);
	}

	if (req)
		cfg80211_scan_done(req, &info);
}

static void wav500_scan_work(struct wiphy *wiphy, struct wiphy_work *work)
{
	struct wiphy_delayed_work *dwork =
		container_of(work, struct wiphy_delayed_work, work);
	struct wav500_priv *priv = container_of(dwork, struct wav500_priv,
						scan_work);
	struct cfg80211_scan_request *req;
	const struct ieee80211_channel *ch;
	u32 next_idx;
	bool aborted;
	int ret;

	spin_lock_bh(&priv->dp_lock);
	if (!priv->scanning || !priv->scan_req) {
		spin_unlock_bh(&priv->dp_lock);
		return;
	}
	aborted = priv->scan_aborted;
	req = priv->scan_req;
	next_idx = priv->scan_chan_idx + 1;
	ch = (!aborted && next_idx < req->n_channels) ?
	     req->channels[next_idx] : NULL;
	spin_unlock_bh(&priv->dp_lock);

	if (aborted) {
		wav500_scan_finish(priv, true);
		return;
	}
	if (!ch) {
		wav500_scan_finish(priv, false);
		return;
	}

	dev_info(&priv->pdev->dev,
		 "scan: adv idx=%u freq=%uMHz flags=0x%x\n",
		 next_idx, ch->center_freq, ch->flags);
	ret = wav500_umi_set_chan(priv, ch->center_freq, 0, ch->center_freq);
	if (ret) {
		wav500_scan_finish(priv, true);
		return;
	}
	spin_lock_bh(&priv->dp_lock);
	priv->scan_chan_idx = next_idx;
	spin_unlock_bh(&priv->dp_lock);
	wav500_survey_visit_chan(priv, ch->center_freq);
	wiphy_delayed_work_queue(priv->wiphy, &priv->scan_work,
				 msecs_to_jiffies(WAV500_SCAN_DWELL_MS));
}

static int wav500_cfg_scan(struct wiphy *wiphy,
			   struct cfg80211_scan_request *request)
{
	struct wav500_priv *priv = wiphy_priv(wiphy);
	struct wav500_vif *svif = NULL;
	u8 svap = 0;
	bool added_vap = false;
	bool activated_vap = false;
	bool turned_radio_on = false;
	const struct ieee80211_channel *ch;
	int ret;

	dev_info(&priv->pdev->dev,
		 "scan op: enter fw_ready=%d scanning=%d cac=%d n_ch=%u\n",
		 priv->fw_ready, priv->scanning, priv->cac_active,
		 request ? request->n_channels : 0);
	if (priv->scanning || priv->csa_active)
		return -EBUSY;
	{
		unsigned long iflags;
		bool busy;

		spin_lock_irqsave(&priv->ind_lock, iflags);
		busy = !priv->fw_ready || priv->removing ||
		       priv->cac_active || priv->radar_pending;
		spin_unlock_irqrestore(&priv->ind_lock, iflags);
		if (busy)
			return -EBUSY;
	}
	if (!request || !request->n_channels)
		return -EINVAL;

	/* Pre-AP scan (e.g. hostapd ACS with channel='auto' or OBSS scan
	 * before start_ap): bring up the radio/VAP once so the firmware can
	 * service UMI SET_CHAN and deliver neighbor beacons on BSS_RX.
	 */
	if (!priv->radio_on) {
		const u8 *mac;

		svif = (request->wdev && request->wdev->netdev) ?
		       netdev_priv(request->wdev->netdev) :
		       priv->primary_vif;
		if (!svif)
			return -ENODEV;
		svap = svif->vap_id;
		mac = svif->ndev ? svif->ndev->dev_addr : priv->mac_addr;

		if (!priv->pre_activated) {
			ret = wav500_umi_pre_activate(priv);
			if (ret)
				return ret;
		}
		if (!priv->hdk_configured) {
			ret = wav500_umi_hdk_config(priv, 0,
						    WAV500_OFFLINE_CAL_MASK,
						    WAV500_ONLINE_CAL_MASK);
			if (ret)
				return ret;
		}

		if (!svif->vap_added) {
			ret = wav500_umi_vap_db_op(priv, svap, true);
			if (ret)
				return ret;
			added_vap = true;
		}
		if (!svif->vap_activated) {
			ret = wav500_umi_activate_ap(priv, svap, mac, "", 0, 100, 2);
			if (ret)
				goto err_scan_rollback;
			activated_vap = true;
		}
		ret = wav500_umi_set_radio_mode(priv, true);
		if (ret)
			goto err_scan_rollback;
		turned_radio_on = true;
		msleep(200);
		if (!priv->calibrated) {
			ret = wav500_umi_calibrate_all(priv);
			if (ret)
				goto err_scan_rollback;
		}
		WRITE_ONCE(priv->radio_on, true);
		wav500_umi_set_antennas(priv, priv->cur_tx_ant ?: 0x0f,
					priv->cur_rx_ant ?: 0x0f);
		if (READ_ONCE(priv->tx_power_offset))
			wav500_umi_set_tx_power_offset(priv,
				READ_ONCE(priv->tx_power_offset));
		wav500_dma_enable_irqs(priv);
	}

	spin_lock_bh(&priv->dp_lock);
	priv->scan_req = request;
	priv->scan_chan_idx = 0;
	priv->scan_aborted = false;
	priv->scan_inform_count = 0;
	WRITE_ONCE(priv->scan_offchan, true);
	priv->scanning = true;
	spin_unlock_bh(&priv->dp_lock);

	ch = request->channels[0];
	dev_info(&priv->pdev->dev,
		 "scan: start n_ch=%u ch0=%uMHz\n",
		 request->n_channels, ch->center_freq);
	ret = wav500_umi_set_chan(priv, ch->center_freq, 0, ch->center_freq);
	if (ret) {
		spin_lock_bh(&priv->dp_lock);
		priv->scanning = false;
		WRITE_ONCE(priv->scan_offchan, false);
		priv->scan_req = NULL;
		spin_unlock_bh(&priv->dp_lock);
		goto err_scan_rollback;
	}
	wav500_survey_visit_chan(priv, ch->center_freq);
	wiphy_delayed_work_queue(priv->wiphy, &priv->scan_work,
				 msecs_to_jiffies(WAV500_SCAN_DWELL_MS));
	return 0;

err_scan_rollback:
	{
		int rm_ret = 0, db_ret = 0;

		if (activated_vap) {
			if (priv->fw_ready)
				rm_ret = wav500_umi_remove_vap(priv, svap);
			if (svif && (!priv->fw_ready || rm_ret == 0))
				svif->vap_activated = false;
		}
		if (added_vap && (!activated_vap || !priv->fw_ready || rm_ret == 0)) {
			if (priv->fw_ready)
				db_ret = wav500_umi_vap_db_op(priv, svap, false);
			if (svif && (!priv->fw_ready || db_ret == 0))
				svif->vap_added = false;
		}
	}
	if (turned_radio_on ||
	    (!wav500_any_ap_started(priv) && !priv->scanning &&
	     !priv->cac_active && !READ_ONCE(priv->test_ap_active) &&
	     READ_ONCE(priv->radio_on))) {
		WRITE_ONCE(priv->radio_on, false);
		priv->op_freq = 0;
		priv->op_width = 0;
		priv->op_cf1 = 0;
		if (priv->fw_ready)
			wav500_umi_set_radio_mode(priv, false);
	}
	return ret;
}

static void wav500_cfg_abort_scan(struct wiphy *wiphy, struct wireless_dev *wdev)
{
	struct wav500_priv *priv = wiphy_priv(wiphy);

	spin_lock_bh(&priv->dp_lock);
	if (!priv->scanning) {
		spin_unlock_bh(&priv->dp_lock);
		return;
	}
	priv->scan_aborted = true;
	spin_unlock_bh(&priv->dp_lock);

	wiphy_delayed_work_cancel(priv->wiphy, &priv->scan_work);
	wav500_scan_finish(priv, true);
}

static void wav500_csa_free_vif_beacon(struct wav500_vif *vif)
{
	kfree(vif->csa_prev_head);
	vif->csa_prev_head = NULL;
	vif->csa_prev_head_len = 0;
	kfree(vif->csa_prev_tail);
	vif->csa_prev_tail = NULL;
	vif->csa_prev_tail_len = 0;
	kfree(vif->csa_after_head);
	vif->csa_after_head = NULL;
	vif->csa_after_head_len = 0;
	kfree(vif->csa_after_tail);
	vif->csa_after_tail = NULL;
	vif->csa_after_tail_len = 0;
	vif->csa_pending = false;
}

static void wav500_csa_free_beacon(struct wav500_priv *priv)
{
	int v;

	for (v = 0; v < WAV500_MAX_VAPS; v++) {
		if (priv->vifs[v])
			wav500_csa_free_vif_beacon(priv->vifs[v]);
	}
	kfree(priv->csa_after_head);
	priv->csa_after_head = NULL;
	priv->csa_after_head_len = 0;
	kfree(priv->csa_after_tail);
	priv->csa_after_tail = NULL;
	priv->csa_after_tail_len = 0;
}

static void wav500_csa_cancel(struct wav500_priv *priv)
{
	wiphy_delayed_work_cancel(priv->wiphy, &priv->csa_work);
	priv->csa_active = false;
	priv->csa_ndev = NULL;
	wav500_csa_free_beacon(priv);
}

static void wav500_csa_cancel_vif(struct wav500_vif *vif)
{
	struct wav500_priv *priv = vif->priv;
	bool any_left = false;
	int v;

	wav500_csa_free_vif_beacon(vif);
	if (!priv->csa_active)
		return;
	for (v = 0; v < WAV500_MAX_VAPS; v++) {
		if (priv->vifs[v] && priv->vifs[v]->csa_pending) {
			any_left = true;
			break;
		}
	}
	if (!any_left)
		wav500_csa_cancel(priv);
}

static void wav500_halt_ap_vif(struct wav500_priv *priv, struct wav500_vif *vif)
{
	u8 macs[WAV500_MAX_STAS][ETH_ALEN];
	u16 sids[WAV500_MAX_STAS];
	int i, n, td_ret;

	vif->ap_started = false;
	wav500_vif_clear_igtk(vif);
	if (vif->ndev)
		netif_carrier_off(vif->ndev);

	n = wav500_sta_snapshot_vap(priv, vif->vap_id, macs, sids,
				    WAV500_MAX_STAS);
	for (i = 0; i < n; i++)
		wav500_del_one_sta(priv, vif->vap_id, macs[i], sids[i]);

	/* Tear down the VAP while the radio is still ON so later stop_ap() or
	 * del_virtual_intf() never sends a duplicate STOP_VAP_TRAFFIC or tears
	 * down a VAP with live STAs.
	 */
	td_ret = wav500_umi_teardown_vap(priv, vif->vap_id);
	if (td_ret)
		dev_warn(&priv->pdev->dev,
			 "csa halt: VAP %u firmware teardown incomplete: %d\n",
			 vif->vap_id, td_ret);

	/* Notify cfg80211 asynchronously so kernel AP state matches firmware
	 * and subsequent start_ap() does not fail with -EALREADY.
	 */
	cfg80211_stop_iface(priv->wiphy, &vif->wdev, GFP_KERNEL);
}

static void wav500_csa_rollback_armed_vifs(struct wav500_priv *priv)
{
	int v;

	if (priv->fw_ready && READ_ONCE(priv->radio_on)) {
		for (v = 0; v < WAV500_MAX_VAPS; v++) {
			struct wav500_vif *ovif = priv->vifs[v];
			int r;

			if (!ovif || !ovif->csa_pending || !ovif->ap_started ||
			    !ovif->csa_prev_head || !ovif->csa_prev_head_len)
				continue;
			r = wav500_umi_set_beacon(priv, ovif->vap_id,
						  ovif->csa_prev_head,
						  ovif->csa_prev_head_len,
						  ovif->csa_prev_tail,
						  ovif->csa_prev_tail_len);
			if (r) {
				msleep(20);
				r = wav500_umi_set_beacon(priv, ovif->vap_id,
							  ovif->csa_prev_head,
							  ovif->csa_prev_head_len,
							  ovif->csa_prev_tail,
							  ovif->csa_prev_tail_len);
			}
			if (r) {
				dev_err(&priv->pdev->dev,
					"csa abort: vap=%u restore pre-CSA beacon failed (%d); halting VAP\n",
					ovif->vap_id, r);
				wav500_halt_ap_vif(priv, ovif);
			}
		}
	}
	wav500_csa_cancel(priv);
}

static void wav500_csa_work(struct wiphy *wiphy, struct wiphy_work *work)
{
	struct wiphy_delayed_work *dwork =
		container_of(work, struct wiphy_delayed_work, work);
	struct wav500_priv *priv =
		container_of(dwork, struct wav500_priv, csa_work);
	struct cfg80211_chan_def chandef = priv->csa_chandef;
	u32 prev_op_freq = priv->op_freq;
	u8 prev_op_width = priv->op_width;
	u32 prev_op_cf1 = priv->op_cf1;
	bool prev_radar_enabled = priv->radar_enabled;
	bool changed_tpc = false;
	bool changed_chan = false;
	bool radar_detected = false;
	u32 freq, cf1;
	u8 width;
	int pwr_dbm, ret, v;

	if (!priv->csa_active || !priv->fw_ready || !priv->radio_on ||
	    !chandef.chan) {
		priv->csa_active = false;
		priv->csa_ndev = NULL;
		wav500_csa_free_beacon(priv);
		return;
	}

	/* Ensure every active AP VAP on this radio armed CSA before switching
	 * the shared radio channel; otherwise abort and restore all beacons.
	 */
	for (v = 0; v < WAV500_MAX_VAPS; v++) {
		struct wav500_vif *vif = priv->vifs[v];

		if (vif && vif->ap_started && !vif->csa_pending) {
			dev_err(&priv->pdev->dev,
				"csa: active vap=%u did not arm CSA; rolling back\n",
				vif->vap_id);
			goto err_csa_rollback;
		}
	}

	freq = chandef.chan->center_freq;
	cf1 = chandef.center_freq1 ?: freq;
	width = wav500_nl_width_to_umi(chandef.width);

	pwr_dbm = (chandef.chan->max_power > 0) ? chandef.chan->max_power : 20;
	changed_tpc = true;
	ret = wav500_apply_chan_tpc(priv, freq, pwr_dbm);
	if (ret) {
		dev_err(&priv->pdev->dev,
			"csa: TPC setup(%uMHz pwr=%ddBm) failed: %d\n",
			freq, pwr_dbm, ret);
		goto err_csa_rollback;
	}

	ret = wav500_umi_set_chan(priv, freq, width, cf1);
	if (ret) {
		dev_err(&priv->pdev->dev,
			"csa: SET_CHAN(%uMHz w=%u cf1=%uMHz) failed: %d\n",
			freq, width, cf1, ret);
		goto err_csa_rollback;
	}

	changed_chan = true;
	priv->op_freq = freq;
	priv->op_width = width;
	priv->op_cf1 = cf1;

	if (chandef.chan->flags & IEEE80211_CHAN_RADAR) {
		if (!priv->radar_enabled) {
			ret = wav500_umi_enable_radar(priv, true);
			if (ret) {
				dev_err(&priv->pdev->dev,
					"csa: ENABLE_RADAR(true) failed on DFS %uMHz: %d\n",
					freq, ret);
				goto err_csa_rollback;
			}
		}
	} else if (priv->radar_enabled) {
		wav500_umi_enable_radar(priv, false);
	}

	{
		unsigned long iflags;

		spin_lock_irqsave(&priv->ind_lock, iflags);
		if (!priv->fw_ready || priv->removing) {
			spin_unlock_irqrestore(&priv->ind_lock, iflags);
			goto err_csa_rollback;
		}
		if (priv->radar_enabled && priv->radar_pending &&
		    priv->radar_is_radar &&
		    priv->radar_chan_gen == priv->chan_gen) {
			priv->radar_pending = false;
			priv->radar_is_radar = false;
			radar_detected = true;
			spin_unlock_irqrestore(&priv->ind_lock, iflags);
			goto err_csa_rollback;
		}
		spin_unlock_irqrestore(&priv->ind_lock, iflags);
	}

	priv->csa_active = false;
	priv->csa_ndev = NULL;

	dev_info(&priv->pdev->dev,
		 "csa: switched to %uMHz (w=%u cf1=%uMHz pwr=%ddBm)\n",
		 freq, width, cf1, pwr_dbm);

	for (v = 0; v < WAV500_MAX_VAPS; v++) {
		struct wav500_vif *vif = priv->vifs[v];

		if (!vif || !vif->csa_pending || !vif->ap_started || !vif->ndev) {
			if (vif)
				wav500_csa_free_vif_beacon(vif);
			continue;
		}
		if (vif->csa_after_head && vif->csa_after_head_len) {
			ret = wav500_umi_set_beacon(priv, vif->vap_id,
						    vif->csa_after_head,
						    vif->csa_after_head_len,
						    vif->csa_after_tail,
						    vif->csa_after_tail_len);
			if (ret) {
				msleep(20);
				ret = wav500_umi_set_beacon(priv, vif->vap_id,
							    vif->csa_after_head,
							    vif->csa_after_head_len,
							    vif->csa_after_tail,
							    vif->csa_after_tail_len);
			}
			if (ret) {
				dev_err(&priv->pdev->dev,
					"csa: vap=%u post-switch SET_BEACON failed (%d); tearing down VAP to avoid stale CSA beacon\n",
					vif->vap_id, ret);
				wav500_halt_ap_vif(priv, vif);
				wav500_csa_free_vif_beacon(vif);
				continue;
			}
		}
		{
			struct net_device *ndev = vif->ndev;
			unsigned int link_id = vif->csa_link_id;

			wav500_csa_free_vif_beacon(vif);
			cfg80211_ch_switch_notify(ndev, &chandef, link_id);
		}
	}
	if (!wav500_any_ap_started(priv) && !priv->scanning &&
	    !priv->cac_active && !READ_ONCE(priv->test_ap_active) &&
	    READ_ONCE(priv->radio_on)) {
		wav500_coc_stop(priv);
		WRITE_ONCE(priv->radio_on, false);
		priv->op_freq = 0;
		priv->op_width = 0;
		priv->op_cf1 = 0;
		WRITE_ONCE(priv->cur_txpower_dbm, 0);
		if (priv->fw_ready) {
			if (priv->radar_enabled)
				wav500_umi_enable_radar(priv, false);
			wav500_umi_set_radio_mode(priv, false);
		}
	}
	return;

err_csa_rollback:
	{
		bool chan_ok = !changed_chan;
		bool tpc_ok = true;

		if (changed_tpc && prev_op_freq && priv->fw_ready &&
		    READ_ONCE(priv->radio_on) &&
		    wav500_restore_chan_tpc(priv, prev_op_freq)) {
			tpc_ok = false;
			dev_err(&priv->pdev->dev,
				"csa rollback: TPC restore for %uMHz failed; halting active AP traffic\n",
				prev_op_freq);
		}
		if (changed_chan && prev_op_freq && priv->fw_ready &&
		    READ_ONCE(priv->radio_on)) {
			if (wav500_umi_set_chan(priv, prev_op_freq,
						prev_op_width,
						prev_op_cf1) == 0) {
				priv->op_freq = prev_op_freq;
				priv->op_width = prev_op_width;
				priv->op_cf1 = prev_op_cf1;
				chan_ok = true;
			} else {
				priv->op_freq = 0;
				priv->op_width = 0;
				priv->op_cf1 = 0;
			}
			if (chan_ok && priv->radar_enabled != prev_radar_enabled &&
			    priv->fw_ready) {
				if (wav500_umi_enable_radar(priv, prev_radar_enabled) &&
				    prev_radar_enabled) {
					dev_err(&priv->pdev->dev,
						"csa rollback: ENABLE_RADAR(true) failed; halting active AP traffic\n");
					chan_ok = false;
				}
			}
		}
		if (!tpc_ok || !chan_ok) {
			/*
			 * Do not leave APs transmitting with unverified TX
			 * power or on an unknown channel after failed rollback.
			 * Stop CoC and cleanly tear down STAs + VAPs while the
			 * radio is still ON before powering the radio down.
			 */
			wav500_coc_stop(priv);
			for (v = 0; v < WAV500_MAX_VAPS; v++) {
				struct wav500_vif *vif = priv->vifs[v];

				if (!vif || !vif->ap_started)
					continue;
				wav500_halt_ap_vif(priv, vif);
			}
			WRITE_ONCE(priv->radio_on, false);
			priv->op_freq = 0;
			priv->op_width = 0;
			priv->op_cf1 = 0;
			WRITE_ONCE(priv->cur_txpower_dbm, 0);
			if (priv->fw_ready) {
				if (priv->radar_enabled)
					wav500_umi_enable_radar(priv, false);
				wav500_umi_set_radio_mode(priv, false);
			}
		} else if (priv->fw_ready && READ_ONCE(priv->radio_on)) {
			for (v = 0; v < WAV500_MAX_VAPS; v++) {
				struct wav500_vif *vif = priv->vifs[v];

				if (!vif || !vif->csa_pending ||
				    !vif->ap_started || !vif->csa_prev_head ||
				    !vif->csa_prev_head_len)
					continue;
				ret = wav500_umi_set_beacon(priv, vif->vap_id,
							    vif->csa_prev_head,
							    vif->csa_prev_head_len,
							    vif->csa_prev_tail,
							    vif->csa_prev_tail_len);
				if (ret) {
					msleep(20);
					ret = wav500_umi_set_beacon(priv, vif->vap_id,
								    vif->csa_prev_head,
								    vif->csa_prev_head_len,
								    vif->csa_prev_tail,
								    vif->csa_prev_tail_len);
				}
				if (ret) {
					dev_err(&priv->pdev->dev,
						"csa rollback: vap=%u SET_BEACON restore failed (%d); tearing down VAP\n",
						vif->vap_id, ret);
					wav500_halt_ap_vif(priv, vif);
				}
			}
			if (!wav500_any_ap_started(priv) && !priv->scanning &&
			    !priv->cac_active && !READ_ONCE(priv->test_ap_active) &&
			    READ_ONCE(priv->radio_on)) {
				wav500_coc_stop(priv);
				WRITE_ONCE(priv->radio_on, false);
				priv->op_freq = 0;
				priv->op_width = 0;
				priv->op_cf1 = 0;
				WRITE_ONCE(priv->cur_txpower_dbm, 0);
				if (priv->fw_ready) {
					if (priv->radar_enabled)
						wav500_umi_enable_radar(priv, false);
					wav500_umi_set_radio_mode(priv, false);
				}
			}
		}
	}
	priv->csa_active = false;
	priv->csa_ndev = NULL;
	wav500_csa_free_beacon(priv);
	if (radar_detected &&
	    READ_ONCE(priv->fw_ready) && !READ_ONCE(priv->removing))
		cfg80211_radar_event(priv->wiphy, &chandef, GFP_KERNEL);
}

static int wav500_cfg_channel_switch(struct wiphy *wiphy,
				     struct net_device *dev,
				     struct cfg80211_csa_settings *params)
{
	struct wav500_vif *vif = netdev_priv(dev);
	struct wav500_priv *priv = vif->priv;
	u8 *prev_head = NULL, *prev_tail = NULL;
	u8 *after_head = NULL, *after_tail = NULL;
	size_t prev_head_len = 0, prev_tail_len = 0;
	size_t after_head_len = 0, after_tail_len = 0;
	unsigned int delay_ms;
	bool join_existing = false;
	int ret;

	if (!priv->fw_ready || !priv->radio_on || !vif->ap_started)
		return -ENODEV;
	if (!params || !params->chandef.chan)
		return -EINVAL;
	if (params->beacon_after.head_len > 1024 ||
	    params->beacon_after.tail_len > 1024 - params->beacon_after.head_len)
		return -EINVAL;
	if (params->beacon_csa.head_len > 1024 ||
	    params->beacon_csa.tail_len > 1024 - params->beacon_csa.head_len)
		return -EINVAL;
	if (vif->csa_pending)
		return -EBUSY;
	if (priv->csa_active) {
		if (!cfg80211_chandef_identical(&priv->csa_chandef,
						&params->chandef))
			return -EBUSY;
		join_existing = true;
	}

	/* Allocate beacon backups BEFORE aborting any active scan/CAC so
	 * -ENOMEM cannot needlessly disrupt ongoing scan/CAC.
	 */
	if (vif->beacon_buf && vif->beacon_head_len &&
	    vif->beacon_head_len <= vif->beacon_alloc_len &&
	    vif->beacon_tail_len <= vif->beacon_alloc_len - vif->beacon_head_len) {
		prev_head = kmemdup(vif->beacon_buf, vif->beacon_head_len,
				    GFP_KERNEL);
		if (!prev_head) {
			if (join_existing)
				wav500_csa_rollback_armed_vifs(priv);
			return -ENOMEM;
		}
		prev_head_len = vif->beacon_head_len;
		if (vif->beacon_tail_len) {
			prev_tail = kmemdup((u8 *)vif->beacon_buf +
					    vif->beacon_head_len,
					    vif->beacon_tail_len, GFP_KERNEL);
			if (!prev_tail) {
				kfree(prev_head);
				if (join_existing)
					wav500_csa_rollback_armed_vifs(priv);
				return -ENOMEM;
			}
			prev_tail_len = vif->beacon_tail_len;
		}
	}
	if (params->beacon_after.head && params->beacon_after.head_len) {
		after_head = kmemdup(params->beacon_after.head,
				     params->beacon_after.head_len,
				     GFP_KERNEL);
		if (!after_head) {
			kfree(prev_head);
			kfree(prev_tail);
			if (join_existing)
				wav500_csa_rollback_armed_vifs(priv);
			return -ENOMEM;
		}
		after_head_len = params->beacon_after.head_len;
	}
	if (params->beacon_after.tail && params->beacon_after.tail_len) {
		after_tail = kmemdup(params->beacon_after.tail,
				     params->beacon_after.tail_len,
				     GFP_KERNEL);
		if (!after_tail) {
			kfree(prev_head);
			kfree(prev_tail);
			kfree(after_head);
			if (join_existing)
				wav500_csa_rollback_armed_vifs(priv);
			return -ENOMEM;
		}
		after_tail_len = params->beacon_after.tail_len;
	}

	if (!join_existing) {
		if (priv->scanning) {
			wiphy_delayed_work_cancel(priv->wiphy, &priv->scan_work);
			wav500_scan_finish(priv, true);
		}
		wav500_cac_abort(priv, true);
	}

	wav500_csa_free_vif_beacon(vif);
	vif->csa_prev_head = prev_head;
	vif->csa_prev_head_len = prev_head_len;
	vif->csa_prev_tail = prev_tail;
	vif->csa_prev_tail_len = prev_tail_len;
	vif->csa_after_head = after_head;
	vif->csa_after_head_len = after_head_len;
	vif->csa_after_tail = after_tail;
	vif->csa_after_tail_len = after_tail_len;

	if (params->beacon_csa.head && params->beacon_csa.head_len) {
		ret = wav500_umi_set_beacon(priv, vif->vap_id,
					    params->beacon_csa.head,
					    params->beacon_csa.head_len,
					    params->beacon_csa.tail,
					    params->beacon_csa.tail_len);
		if (ret) {
			wav500_csa_free_vif_beacon(vif);
			if (join_existing)
				wav500_csa_rollback_armed_vifs(priv);
			return ret;
		}
	}

	vif->csa_link_id = params->link_id;
	vif->csa_pending = true;

	cfg80211_ch_switch_started_notify(dev, &params->chandef,
					  params->link_id, params->count,
					  params->block_tx);

	if (!join_existing) {
		priv->csa_chandef = params->chandef;
		priv->csa_ndev = dev;
		priv->csa_link_id = params->link_id;
		priv->csa_vap_id = vif->vap_id;
		priv->csa_active = true;

		delay_ms = max_t(unsigned int, params->count, 1) *
			   (vif->activated_bcn_int ?: (priv->beacon_interval ?: 100));
		dev_info(&priv->pdev->dev,
			 "csa: start target=%uMHz cf1=%uMHz count=%u delay=%ums\n",
			 params->chandef.chan->center_freq,
			 params->chandef.center_freq1 ?: params->chandef.chan->center_freq,
			 params->count, delay_ms);
		wiphy_delayed_work_queue(wiphy, &priv->csa_work,
					 msecs_to_jiffies(delay_ms));
	}
	return 0;
}

static bool wav500_ndev_is_live(struct wav500_priv *priv,
				const struct net_device *ndev)
{
	int i;

	if (!ndev)
		return false;
	for (i = 0; i < WAV500_MAX_VAPS; i++) {
		struct wav500_vif *vif = priv->vifs[i];

		if (vif && vif->ndev == ndev)
			return true;
	}
	return false;
}

static void wav500_cac_work(struct wiphy *wiphy, struct wiphy_work *work)
{
	struct wiphy_delayed_work *dwork =
		container_of(work, struct wiphy_delayed_work, work);
	struct wav500_priv *priv = container_of(dwork, struct wav500_priv,
						cac_work);
	struct net_device *ndev;
	struct cfg80211_chan_def chandef;
	unsigned long flags;
	unsigned int link_id;

	lockdep_assert_wiphy(wiphy);

	spin_lock_irqsave(&priv->ind_lock, flags);
	if (!priv->cac_active) {
		spin_unlock_irqrestore(&priv->ind_lock, flags);
		return;
	}
	priv->cac_active = false;
	ndev = priv->cac_ndev;
	chandef = priv->cac_chandef;
	link_id = priv->cac_link_id;
	priv->cac_ndev = NULL;
	spin_unlock_irqrestore(&priv->ind_lock, flags);

	if (!wav500_ndev_is_live(priv, ndev) || !chandef.chan)
		return;

	dev_info(&priv->pdev->dev,
		 "DFS CAC finished: freq=%uMHz width=%d cf1=%uMHz\n",
		 chandef.chan->center_freq, chandef.width,
		 chandef.center_freq1);
	cfg80211_cac_event(ndev, &chandef, NL80211_RADAR_CAC_FINISHED,
			   GFP_KERNEL, link_id);
}

static void wav500_cac_abort_ndev(struct wav500_priv *priv,
				  const struct net_device *match_ndev,
				  int match_link_id,
				  bool notify)
{
	struct net_device *ndev = NULL;
	struct cfg80211_chan_def chandef = { };
	unsigned long flags;
	unsigned int link_id = 0;
	bool was_active = false;
	bool was_radar = false;

	lockdep_assert_wiphy(priv->wiphy);

	/* Atomically clear both active CAC and any pending radar_cac_ndev
	 * under a single ind_lock critical section so hardirq poll_rx cannot
	 * move match_ndev into radar_cac_ndev before we unregister it.
	 */
	spin_lock_irqsave(&priv->ind_lock, flags);
	if (priv->radar_was_cac &&
	    (!match_ndev || priv->radar_cac_ndev == match_ndev) &&
	    (match_link_id < 0 ||
	     priv->radar_cac_link_id == (unsigned int)match_link_id)) {
		if (priv->radar_chandef.chan) {
			if (priv->radar_cac_ndev) {
				was_active = true;
				ndev = priv->radar_cac_ndev;
				chandef = priv->radar_chandef;
				link_id = priv->radar_cac_link_id;
			}
			if (priv->radar_is_radar && priv->fw_ready &&
			    !priv->removing &&
			    priv->radar_chan_gen == priv->chan_gen) {
				was_radar = true;
				chandef = priv->radar_chandef;
			}
		}
		priv->radar_cac_ndev = NULL;
		priv->radar_was_cac = false;
		priv->radar_cac_gen = 0;
		priv->radar_is_radar = false;
		priv->radar_pending = false;
	} else if (match_ndev) {
		if (priv->radar_cac_ndev == match_ndev &&
		    (match_link_id < 0 ||
		     priv->radar_cac_link_id == (unsigned int)match_link_id))
			priv->radar_cac_ndev = NULL;
	} else {
		priv->radar_cac_ndev = NULL;
	}
	if (priv->cac_active &&
	    (!match_ndev || priv->cac_ndev == match_ndev) &&
	    (match_link_id < 0 ||
	     priv->cac_link_id == (unsigned int)match_link_id)) {
		was_active = true;
		priv->cac_active = false;
		ndev = priv->cac_ndev;
		chandef = priv->cac_chandef;
		link_id = priv->cac_link_id;
		priv->cac_ndev = NULL;
	}
	spin_unlock_irqrestore(&priv->ind_lock, flags);

	if (was_active || !match_ndev)
		wiphy_delayed_work_cancel(priv->wiphy, &priv->cac_work);

	if (was_active && notify && wav500_ndev_is_live(priv, ndev) &&
	    chandef.chan) {
		dev_info(&priv->pdev->dev,
			 "DFS CAC aborted: freq=%uMHz\n",
			 chandef.chan->center_freq);
		cfg80211_cac_event(ndev, &chandef, NL80211_RADAR_CAC_ABORTED,
				   GFP_KERNEL, link_id);
	}
	if (was_radar && chandef.chan &&
	    READ_ONCE(priv->fw_ready) && !READ_ONCE(priv->removing))
		cfg80211_radar_event(priv->wiphy, &chandef, GFP_KERNEL);
}

static void wav500_cac_abort(struct wav500_priv *priv, bool notify)
{
	wav500_cac_abort_ndev(priv, NULL, -1, notify);
}

void wav500_radar_work(struct work_struct *w)
{
	struct wav500_priv *priv = container_of(w, struct wav500_priv, radar_work);
	struct cfg80211_chan_def chandef = { };
	struct net_device *cac_ndev = NULL;
	unsigned int cac_link_id = 0;
	unsigned long flags;
	bool pending, was_cac, cancel_cac, is_radar, chan_valid, have_chandef = false;

	wiphy_lock(priv->wiphy);
	spin_lock_irqsave(&priv->ind_lock, flags);
	pending = priv->radar_pending;
	priv->radar_pending = false;
	was_cac = priv->radar_was_cac;
	priv->radar_was_cac = false;
	cancel_cac = was_cac && !priv->cac_active &&
		     priv->radar_cac_gen == priv->cac_gen;
	priv->radar_cac_gen = 0;
	is_radar = priv->radar_is_radar;
	priv->radar_is_radar = false;
	chan_valid = (priv->radar_chan_gen == priv->chan_gen);
	cac_ndev = priv->radar_cac_ndev;
	priv->radar_cac_ndev = NULL;
	cac_link_id = priv->radar_cac_link_id;
	if (was_cac) {
		chandef = priv->radar_chandef;
		have_chandef = !!chandef.chan;
	}
	spin_unlock_irqrestore(&priv->ind_lock, flags);

	if (!pending) {
		wiphy_unlock(priv->wiphy);
		return;
	}

	if (cancel_cac)
		wiphy_delayed_work_cancel(priv->wiphy, &priv->cac_work);

	if (is_radar && chan_valid && READ_ONCE(priv->fw_ready) &&
	    !have_chandef && priv->op_freq) {
		struct ieee80211_channel *ch =
			ieee80211_get_channel(priv->wiphy, priv->op_freq);

		if (ch && (ch->flags & IEEE80211_CHAN_RADAR)) {
			chandef.chan = ch;
			chandef.width =
				priv->op_width == 2 ? NL80211_CHAN_WIDTH_80 :
				priv->op_width == 1 ? NL80211_CHAN_WIDTH_40 :
						      NL80211_CHAN_WIDTH_20;
			chandef.center_freq1 = priv->op_cf1 ?: priv->op_freq;
			have_chandef = true;
		}
	}

	if (wav500_ndev_is_live(priv, cac_ndev) && have_chandef)
		cfg80211_cac_event(cac_ndev, &chandef,
				   NL80211_RADAR_CAC_ABORTED,
				   GFP_KERNEL, cac_link_id);
	if (is_radar && chan_valid && READ_ONCE(priv->fw_ready) &&
	    have_chandef && (chandef.chan->flags & IEEE80211_CHAN_RADAR))
		cfg80211_radar_event(priv->wiphy, &chandef, GFP_KERNEL);
	wiphy_unlock(priv->wiphy);
}

struct wav500_recovery_snap {
	bool had_ap;
	u32 op_freq;
	u8 op_width;
	u32 op_cf1;
	u16 beacon_interval;
	struct {
		bool started;
		u16 bcn_int;
		u16 dtim;
		u8 ssid[IEEE80211_MAX_SSID_LEN];
		u8 ssid_len;
		bool key_valid[4];
		u8 key_data[4][32];
		u8 key_len[4];
		u32 key_cipher[4];
		bool def_key_valid;
		u8 def_key_idx;
		bool def_key_mcast;
		u8 igtk[2][16];
		u64 igtk_ipn[2];
		bool igtk_valid[2];
		u8 igtk_active;
		u8 sta_macs[WAV500_MAX_STAS][ETH_ALEN];
		u16 sta_sids[WAV500_MAX_STAS];
		int sta_cnt;
	} vap[WAV500_MAX_VAPS];
};

static int wav500_recover_restore_aps(struct wav500_priv *priv,
				      const struct wav500_recovery_snap *snap)
{
	struct device *dev = &priv->pdev->dev;
	struct ieee80211_channel *ch_obj;
	int first_vap = -1, pwr_dbm, ret, v, k;

	for (v = 0; v < WAV500_MAX_VAPS; v++) {
		if (snap->vap[v].started && priv->vifs[v]) {
			first_vap = v;
			break;
		}
	}
	if (first_vap < 0 || !snap->op_freq)
		return -EINVAL;

	ret = wav500_umi_pre_activate(priv);
	if (ret)
		return ret;
	ret = wav500_umi_hdk_config(priv, 0, WAV500_OFFLINE_CAL_MASK,
				    WAV500_ONLINE_CAL_MASK);
	if (ret)
		return ret;

	/* Add & activate first VAP before RADIO_MODE(1), matching start_ap */
	{
		struct wav500_vif *fvif = priv->vifs[first_vap];

		ret = wav500_umi_vap_db_op(priv, fvif->vap_id, true);
		if (ret)
			return ret;
		ret = wav500_umi_activate_ap(priv, fvif->vap_id,
					     fvif->ndev->dev_addr,
					     snap->vap[first_vap].ssid,
					     snap->vap[first_vap].ssid_len,
					     snap->vap[first_vap].bcn_int ?: 100,
					     snap->vap[first_vap].dtim ?: 2);
		if (ret)
			return ret;
	}

	ret = wav500_umi_set_radio_mode(priv, true);
	if (ret)
		return ret;
	msleep(200);

	ret = wav500_umi_calibrate_all(priv);
	if (ret)
		return ret;

	WRITE_ONCE(priv->radio_on, true);
	wav500_umi_set_antennas(priv, priv->cur_tx_ant ?: 0x0f,
				priv->cur_rx_ant ?: 0x0f);
	if (READ_ONCE(priv->tx_power_offset))
		wav500_umi_set_tx_power_offset(priv,
					       READ_ONCE(priv->tx_power_offset));

	ret = wav500_umi_set_bf_mode(priv, WAV500_BF_MODE_AUTO);
	if (ret)
		return ret;
	ret = wav500_umi_apply_radio_tuning(priv);
	if (ret)
		return ret;

	ch_obj = ieee80211_get_channel(priv->wiphy, snap->op_freq);
	pwr_dbm = (ch_obj && ch_obj->max_power > 0) ? ch_obj->max_power : 20;
	ret = wav500_apply_chan_tpc(priv, snap->op_freq, pwr_dbm);
	if (ret)
		return ret;

	ret = wav500_umi_set_chan(priv, snap->op_freq, snap->op_width,
				  snap->op_cf1 ?: snap->op_freq);
	if (ret)
		return ret;
	priv->op_freq = snap->op_freq;
	priv->op_width = snap->op_width;
	priv->op_cf1 = snap->op_cf1 ?: snap->op_freq;
	priv->beacon_interval = snap->beacon_interval ?: 100;

	if (ch_obj && (ch_obj->flags & IEEE80211_CHAN_RADAR)) {
		ret = wav500_umi_enable_radar(priv, true);
		if (ret)
			dev_warn(dev, "recovery: enable_radar failed: %d\n", ret);
	}

	for (v = 0; v < WAV500_MAX_VAPS; v++) {
		struct wav500_vif *vif = priv->vifs[v];

		if (!snap->vap[v].started || !vif || !vif->ndev)
			continue;

		if (!vif->vap_added) {
			ret = wav500_umi_vap_db_op(priv, vif->vap_id, true);
			if (ret)
				return ret;
		}
		if (!vif->vap_activated) {
			ret = wav500_umi_activate_ap(priv, vif->vap_id,
						     vif->ndev->dev_addr,
						     snap->vap[v].ssid,
						     snap->vap[v].ssid_len,
						     snap->vap[v].bcn_int ?: 100,
						     snap->vap[v].dtim ?: 2);
			if (ret)
				return ret;
		}

		if (vif->beacon_buf && vif->beacon_head_len &&
		    vif->beacon_head_len + vif->beacon_tail_len <=
		    vif->beacon_alloc_len) {
			u8 *hcopy = kmemdup(vif->beacon_buf,
					    vif->beacon_head_len, GFP_KERNEL);
			u8 *tcopy = vif->beacon_tail_len ?
				    kmemdup((u8 *)vif->beacon_buf +
					    vif->beacon_head_len,
					    vif->beacon_tail_len, GFP_KERNEL) :
				    NULL;

			if (!hcopy || (vif->beacon_tail_len && !tcopy)) {
				kfree(hcopy);
				kfree(tcopy);
				return -ENOMEM;
			}
			ret = wav500_umi_set_beacon(priv, vif->vap_id,
						    hcopy, vif->beacon_head_len,
						    tcopy, vif->beacon_tail_len);
			kfree(hcopy);
			kfree(tcopy);
			if (ret)
				return ret;
		}

		ret = wav500_umi_set_wmm_default(priv, vif->vap_id);
		if (ret)
			return ret;
		ret = wav500_umi_set_bss(priv, vif->vap_id);
		if (ret)
			return ret;

		if (!priv->txop_configured) {
			ret = wav500_umi_set_txop_config(priv, WAV500_TXOP_STA_ALL,
							 priv->is_5ghz ?
							 WAV500_TXOP_MODE_FORCED :
							 WAV500_TXOP_MODE_DYNAMIC);
			if (ret)
				dev_warn(dev, "recovery: SET_TXOP_CONFIG failed: %d\n", ret);
		}

		/* Restore only the active group/WEP key (hostapd rotates GTK
		 * idx 1 <-> 2 without calling del_key on the previous slot)
		 * and re-select the default TX key index.
		 */
		if (snap->vap[v].def_key_valid &&
		    snap->vap[v].def_key_idx < 4 &&
		    snap->vap[v].key_valid[snap->vap[v].def_key_idx] &&
		    snap->vap[v].key_len[snap->vap[v].def_key_idx]) {
			u8 dki = snap->vap[v].def_key_idx;
			struct key_params kp = {
				.key = snap->vap[v].key_data[dki],
				.key_len = snap->vap[v].key_len[dki],
				.cipher = snap->vap[v].key_cipher[dki],
			};

			ret = wav500_umi_set_key(priv, vif->vap_id,
						 0x3ffa, dki, false, &kp);
			if (ret) {
				dev_warn(dev,
					 "recovery: restore group key vap=%u idx=%u failed: %d\n",
					 vif->vap_id, dki, ret);
			} else {
				vif->key_valid[dki] = true;
				ret = wav500_umi_set_default_key(priv, vif->vap_id,
								 0x3ffa,
								 snap->vap[v].def_key_mcast,
								 dki);
				if (ret)
					dev_warn(dev,
						 "recovery: restore def_key vap=%u idx=%u failed: %d\n",
						 vif->vap_id, dki, ret);
			}
		} else {
			for (k = 0; k < 4; k++) {
				struct key_params kp;

				if (!snap->vap[v].key_valid[k] ||
				    !snap->vap[v].key_len[k])
					continue;
				memset(&kp, 0, sizeof(kp));
				kp.key = snap->vap[v].key_data[k];
				kp.key_len = snap->vap[v].key_len[k];
				kp.cipher = snap->vap[v].key_cipher[k];
				ret = wav500_umi_set_key(priv, vif->vap_id,
							 0x3ffa, k, false, &kp);
				if (ret)
					dev_warn(dev,
						 "recovery: restore group key vap=%u idx=%d failed: %d\n",
						 vif->vap_id, k, ret);
				else
					vif->key_valid[k] = true;
			}
		}

		vif->ap_started = true;
		netif_carrier_on(vif->ndev);
		netif_tx_wake_all_queues(vif->ndev);
	}

	wav500_dma_enable_irqs(priv);
	wav500_coc_start(priv);
	return 0;
}

void wav500_recovery_snap_free(struct wav500_priv *priv)
{
	if (!priv || !priv->recovery_snap)
		return;
	memzero_explicit(priv->recovery_snap, sizeof(*priv->recovery_snap));
	kfree(priv->recovery_snap);
	priv->recovery_snap = NULL;
}

void wav500_fatal_work(struct work_struct *w)
{
	struct wav500_priv *priv = container_of(w, struct wav500_priv, fatal_work);
	struct device *dev = &priv->pdev->dev;
	struct wav500_recovery_snap *snap = NULL;
	bool recovered = false;
	bool exhausted = false;
	int v, ret;

	/* Stop watchdog BEFORE taking wiphy_lock so cancel_work_sync on
	 * link_wd_work (which takes wiphy_lock) can never AB-BA deadlock.
	 */
	wav500_dma_stop_watchdog(priv);

	wiphy_lock(priv->wiphy);
	mutex_lock(&priv->fw_boot_lock);
	if (READ_ONCE(priv->fw_ready) || READ_ONCE(priv->removing)) {
		mutex_unlock(&priv->fw_boot_lock);
		wiphy_unlock(priv->wiphy);
		return;
	}
	WRITE_ONCE(priv->recovering, true);

	/* Abort any in-flight scan/CAC/CSA/CoC before tearing down the radio */
	if (priv->scanning)
		wav500_cfg_abort_scan(priv->wiphy, NULL);
	wav500_cac_abort(priv, true);
	wav500_csa_cancel(priv);
	wav500_coc_stop(priv);

	/* Reuse a preserved snapshot if a prior recovery attempt faulted
	 * before APs were brought back up (avoids snapshotting cleared state).
	 */
	snap = priv->recovery_snap;
	if (!snap) {
		snap = kzalloc(sizeof(*snap), GFP_KERNEL);
		if (snap) {
			snap->op_freq = priv->op_freq;
			snap->op_width = priv->op_width;
			snap->op_cf1 = priv->op_cf1;
			snap->beacon_interval = priv->beacon_interval;

			for (v = 0; v < WAV500_MAX_VAPS; v++) {
				struct wav500_vif *vif = priv->vifs[v];
				unsigned long kflags;

				if (!vif)
					continue;
				if (vif->ap_started) {
					snap->vap[v].started = true;
					snap->had_ap = true;
				}
				snap->vap[v].bcn_int = vif->activated_bcn_int;
				snap->vap[v].dtim = vif->activated_dtim;
				snap->vap[v].ssid_len = vif->saved_ssid_len;
				memcpy(snap->vap[v].ssid, vif->saved_ssid,
				       sizeof(snap->vap[v].ssid));
				memcpy(snap->vap[v].key_valid, vif->key_valid,
				       sizeof(snap->vap[v].key_valid));
				memcpy(snap->vap[v].key_data, vif->key_data,
				       sizeof(snap->vap[v].key_data));
				memcpy(snap->vap[v].key_len, vif->key_len,
				       sizeof(snap->vap[v].key_len));
				memcpy(snap->vap[v].key_cipher, vif->key_cipher,
				       sizeof(snap->vap[v].key_cipher));
				snap->vap[v].def_key_valid = vif->def_key_valid;
				snap->vap[v].def_key_idx = vif->def_key_idx;
				snap->vap[v].def_key_mcast = vif->def_key_mcast;

				spin_lock_irqsave(&vif->igtk_lock, kflags);
				memcpy(snap->vap[v].igtk, vif->igtk,
				       sizeof(snap->vap[v].igtk));
				memcpy(snap->vap[v].igtk_ipn, vif->igtk_ipn,
				       sizeof(snap->vap[v].igtk_ipn));
				memcpy(snap->vap[v].igtk_valid, vif->igtk_valid,
				       sizeof(snap->vap[v].igtk_valid));
				snap->vap[v].igtk_active = vif->igtk_active;
				spin_unlock_irqrestore(&vif->igtk_lock, kflags);

				snap->vap[v].sta_cnt = wav500_sta_snapshot_vap(
					priv, vif->vap_id, snap->vap[v].sta_macs,
					snap->vap[v].sta_sids, WAV500_MAX_STAS);
			}
			priv->recovery_snap = snap;
		}
	}

	/* Stop DCDP/UMT/DMA1TX, flush PAE, quiesce rings, and reset CPUs */
	wav500_dcdp_teardown(priv);
	wav500_stats_cleanup(priv);
	wav500_dma_quiesce(priv);
	wav500_put_cpus_to_reset(priv);
	if (priv->irq_requested)
		synchronize_irq(priv->irq);
	wav500_dma_cleanup_rings(priv);
	wav500_sta_clear_all_atomic(priv);

	WRITE_ONCE(priv->radio_on, false);
	priv->pre_activated = false;
	priv->op_freq = 0;
	priv->op_width = 0;
	priv->op_cf1 = 0;
	priv->hdk_configured = false;
	priv->bf_configured = false;
	priv->radio_tuned = false;
	priv->txop_configured = false;
	priv->calibrated = false;
	priv->cal_done_mask = 0;
	WRITE_ONCE(priv->cur_txpower_dbm, 0);

	for (v = 0; v < WAV500_MAX_VAPS; v++) {
		struct wav500_vif *vif = priv->vifs[v];

		if (vif) {
			vif->vap_added = false;
			vif->vap_activated = false;
			vif->beacon_set = false;
			vif->wmm_set = false;
			vif->ap_started = false;
			memset(vif->key_valid, 0, sizeof(vif->key_valid));
			wav500_vif_clear_igtk(vif);
			if (vif->ndev) {
				netif_carrier_off(vif->ndev);
				netif_tx_stop_all_queues(vif->ndev);
			}
		}
	}

	/* Attempt automatic firmware reload & AP restoration (rate-limited).
	 * Firmware reboot runs even if snapshot allocation failed so the radio
	 * does not stay permanently offline on transient OOM.
	 */
	if (!READ_ONCE(priv->removing)) {
		if (priv->last_recovery_jiffies &&
		    time_after(jiffies,
			       priv->last_recovery_jiffies + msecs_to_jiffies(300000U)))
			priv->recovery_attempts = 0;

		if (priv->recovery_attempts >= WAV500_MAX_RECOVERIES) {
			exhausted = true;
			dev_err(dev,
				"MAC_FATAL: max automatic recoveries (%u) reached; leaving radio offline\n",
				WAV500_MAX_RECOVERIES);
		} else {
			priv->recovery_attempts++;
			priv->last_recovery_jiffies = jiffies ?: 1UL;
			dev_warn(dev,
				 "=== WAV500 AUTOMATIC RECOVERY STARTING (attempt %u/%u) ===\n",
				 priv->recovery_attempts, WAV500_MAX_RECOVERIES);

			ret = wav500_reboot_firmware_locked(priv);
			if (ret) {
				dev_err(dev, "recovery: firmware reboot failed: %d\n", ret);
			} else if (!snap) {
				dev_warn(dev,
					 "recovery: firmware rebooted without snapshot (OOM); APs left offline\n");
			} else {
				/* Restore software BIP-CMAC-128 IGTK state */
				for (v = 0; v < WAV500_MAX_VAPS; v++) {
					struct wav500_vif *vif = priv->vifs[v];
					unsigned long kflags;

					if (!vif)
						continue;
					spin_lock_irqsave(&vif->igtk_lock, kflags);
					memcpy(vif->igtk, snap->vap[v].igtk,
					       sizeof(vif->igtk));
					memcpy(vif->igtk_ipn, snap->vap[v].igtk_ipn,
					       sizeof(vif->igtk_ipn));
					memcpy(vif->igtk_valid, snap->vap[v].igtk_valid,
					       sizeof(vif->igtk_valid));
					vif->igtk_active = snap->vap[v].igtk_active;
					spin_unlock_irqrestore(&vif->igtk_lock, kflags);
				}

				if (snap->had_ap)
					ret = wav500_recover_restore_aps(priv, snap);
				if (ret) {
					dev_err(dev,
						"recovery: AP restoration failed: %d\n",
						ret);
					/* Roll back partially restored VAPs and radio */
					for (v = 0; v < WAV500_MAX_VAPS; v++) {
						struct wav500_vif *vif = priv->vifs[v];

						if (!vif)
							continue;
						if (READ_ONCE(priv->fw_ready) &&
						    (vif->vap_added || vif->vap_activated))
							wav500_umi_teardown_vap(priv,
										vif->vap_id);
						vif->vap_added = false;
						vif->vap_activated = false;
						vif->beacon_set = false;
						vif->wmm_set = false;
						vif->ap_started = false;
						if (vif->ndev) {
							netif_carrier_off(vif->ndev);
							netif_tx_stop_all_queues(vif->ndev);
						}
					}
					if (READ_ONCE(priv->fw_ready) &&
					    READ_ONCE(priv->radio_on))
						wav500_umi_set_radio_mode(priv, false);
					WRITE_ONCE(priv->radio_on, false);
				} else {
					atomic_inc(&priv->recovery_count);
					recovered = true;
					dev_info(dev,
						 "=== WAV500 AUTOMATIC RECOVERY SUCCEEDED (total=%d) ===\n",
						 atomic_read(&priv->recovery_count));
				}
			}
		}
	}

	WRITE_ONCE(priv->recovering, false);
	mutex_unlock(&priv->fw_boot_lock);

	/* Notify hostapd (synthetic RX Deauth, even if recovery failed so
	 * hostapd clears stale STA sessions) and OTA clients (BIP-CMAC-128
	 * signed broadcast Deauth when PMF/IGTK is active) under wiphy_lock.
	 */
	if (snap && snap->had_ap && !READ_ONCE(priv->removing)) {
		u32 freq = snap->op_freq ? snap->op_freq :
			   (priv->is_5ghz ? 5180 : 2437);

		for (v = 0; v < WAV500_MAX_VAPS; v++) {
			struct wav500_vif *vif = priv->vifs[v];
			u8 deauth[26];
			int s;

			if (!snap->vap[v].started || !vif || !vif->ndev)
				continue;

			for (s = 0; s < snap->vap[v].sta_cnt; s++) {
				memset(deauth, 0, sizeof(deauth));
				deauth[0] = 0xc0; /* Deauth */
				memcpy(deauth + 4, vif->ndev->dev_addr, ETH_ALEN);
				memcpy(deauth + 10, snap->vap[v].sta_macs[s], ETH_ALEN);
				memcpy(deauth + 16, vif->ndev->dev_addr, ETH_ALEN);
				deauth[24] = 2; /* PREV_AUTH_NOT_VALID */
				cfg80211_rx_mgmt(&vif->wdev, freq, -50,
						 deauth, sizeof(deauth), 0);
			}
			snap->vap[v].sta_cnt = 0;

			if (!recovered || !vif->ap_started)
				continue;

			memset(deauth, 0, sizeof(deauth));
			deauth[0] = 0xc0;
			eth_broadcast_addr(deauth + 4);
			memcpy(deauth + 10, vif->ndev->dev_addr, ETH_ALEN);
			memcpy(deauth + 16, vif->ndev->dev_addr, ETH_ALEN);
			deauth[24] = 2;
			wav500_tx_mgmt_maybe_bip(vif, deauth, sizeof(deauth), NULL);
		}
	}

	if (recovered || exhausted || READ_ONCE(priv->removing)) {
		mutex_lock(&priv->fw_boot_lock);
		wav500_recovery_snap_free(priv);
		mutex_unlock(&priv->fw_boot_lock);
	}

	wiphy_unlock(priv->wiphy);
}

static int wav500_cfg_start_radar_detection(struct wiphy *wiphy,
					    struct net_device *dev,
					    struct cfg80211_chan_def *chandef,
					    u32 cac_time_ms, int link_id)
{
	struct wav500_vif *vif = netdev_priv(dev);
	struct wav500_priv *priv = vif->priv;
	u32 freq, center_freq;
	u8 width;
	int ret;

	if (!chandef || !chandef->chan)
		return -EINVAL;

	if (priv->scanning || priv->csa_active || wav500_any_ap_started(priv))
		return -EBUSY;

	if (!priv->fw_ready) {
		ret = wav500_boot_fw(priv);
		if (ret)
			return ret;
	}
	wav500_cac_abort(priv, true);
	if (READ_ONCE(priv->test_ap_active)) {
		WRITE_ONCE(priv->test_ap_active, false);
		wav500_umi_teardown_vap(priv, 0);
	}

	freq = chandef->chan->center_freq;
	center_freq = chandef->center_freq1 ?: freq;
	width = wav500_nl_width_to_umi(chandef->width);

	/* Bring the radio up in listen-only mode (no beacon template set) so
	 * the firmware can tune the DFS channel and emit radar indications
	 * without transmitting during CAC.
	 */
	bool added_vap = false;
	bool activated_vap = false;
	bool turned_radio_on = false;
	u32 prev_op_freq = priv->op_freq;
	u8 prev_op_width = priv->op_width;
	u32 prev_op_cf1 = priv->op_cf1;
	bool prev_radar_enabled = priv->radar_enabled;
	bool changed_tpc = false;
	bool changed_chan = false;
	bool radar_detected = false;

	if (!priv->radio_on) {
		if (!priv->pre_activated) {
			ret = wav500_umi_pre_activate(priv);
			if (ret)
				return ret;
		}
		if (!priv->hdk_configured) {
			ret = wav500_umi_hdk_config(priv, 0,
						    WAV500_OFFLINE_CAL_MASK,
						    WAV500_ONLINE_CAL_MASK);
			if (ret)
				return ret;
		}

		if (!vif->vap_added) {
			ret = wav500_umi_vap_db_op(priv, vif->vap_id, true);
			if (ret)
				return ret;
			added_vap = true;
		}
		if (!vif->vap_activated) {
			ret = wav500_umi_activate_ap(priv, vif->vap_id,
						     dev->dev_addr, "", 0, 100, 2);
			if (ret)
				goto err_cac_rollback;
			activated_vap = true;
		}
		ret = wav500_umi_set_radio_mode(priv, true);
		if (ret)
			goto err_cac_rollback;
		turned_radio_on = true;
		msleep(200);
		if (!priv->calibrated) {
			ret = wav500_umi_calibrate_all(priv);
			if (ret)
				goto err_cac_rollback;
		}
		WRITE_ONCE(priv->radio_on, true);
		wav500_umi_set_antennas(priv, priv->cur_tx_ant ?: 0x0f,
					priv->cur_rx_ant ?: 0x0f);
		if (READ_ONCE(priv->tx_power_offset))
			wav500_umi_set_tx_power_offset(priv,
				READ_ONCE(priv->tx_power_offset));
	}
	if (!priv->bf_configured) {
		ret = wav500_umi_set_bf_mode(priv, WAV500_BF_MODE_AUTO);
		if (ret)
			goto err_cac_rollback;
	}
	if (!priv->radio_tuned) {
		ret = wav500_umi_apply_radio_tuning(priv);
		if (ret)
			goto err_cac_rollback;
	}

	changed_tpc = true;
	ret = wav500_apply_chan_tpc(priv, freq, chandef->chan->max_power);
	if (ret)
		goto err_cac_rollback;

	ret = wav500_umi_set_chan(priv, freq, width, center_freq);
	if (ret)
		goto err_cac_rollback;

	changed_chan = true;
	priv->op_freq = freq;
	priv->op_width = width;
	priv->op_cf1 = center_freq;

	ret = wav500_umi_enable_radar(priv, true);
	if (ret)
		goto err_cac_rollback;

	{
		unsigned long flags;

		spin_lock_irqsave(&priv->ind_lock, flags);
		if (!priv->fw_ready || priv->removing) {
			spin_unlock_irqrestore(&priv->ind_lock, flags);
			ret = -EIO;
			goto err_cac_rollback;
		}
		if (priv->radar_pending && priv->radar_is_radar &&
		    priv->radar_chan_gen == priv->chan_gen) {
			priv->radar_pending = false;
			priv->radar_is_radar = false;
			radar_detected = true;
			spin_unlock_irqrestore(&priv->ind_lock, flags);
			ret = -EBUSY;
			goto err_cac_rollback;
		}
		priv->cac_gen++;
		priv->cac_chandef = *chandef;
		priv->cac_ndev = dev;
		priv->cac_link_id = link_id;
		priv->cac_active = true;
		spin_unlock_irqrestore(&priv->ind_lock, flags);
	}

	dev_info(&priv->pdev->dev,
		 "DFS CAC started: freq=%uMHz width=%d cf1=%uMHz time=%ums\n",
		 freq, chandef->width, center_freq, cac_time_ms);

	/* Add a small margin so cfg80211_cac_event()'s jiffies >= timeout
	 * check is guaranteed to pass when the work runs.
	 */
	wiphy_delayed_work_queue(wiphy, &priv->cac_work,
				 msecs_to_jiffies(cac_time_ms + 100));
	return 0;

err_cac_rollback:
	{
		int rm_ret = 0, db_ret = 0;

		if (activated_vap) {
			if (priv->fw_ready)
				rm_ret = wav500_umi_remove_vap(priv, vif->vap_id);
			if (!priv->fw_ready || rm_ret == 0)
				vif->vap_activated = false;
		}
		if (added_vap && (!activated_vap || !priv->fw_ready || rm_ret == 0)) {
			if (priv->fw_ready)
				db_ret = wav500_umi_vap_db_op(priv, vif->vap_id, false);
			if (!priv->fw_ready || db_ret == 0)
				vif->vap_added = false;
		}
	}
	if (turned_radio_on ||
	    (!wav500_any_ap_started(priv) && !priv->scanning &&
	     !priv->cac_active && !READ_ONCE(priv->test_ap_active) &&
	     READ_ONCE(priv->radio_on))) {
		WRITE_ONCE(priv->radio_on, false);
		priv->op_freq = 0;
		priv->op_width = 0;
		priv->op_cf1 = 0;
		WRITE_ONCE(priv->cur_txpower_dbm, 0);
		if (priv->fw_ready) {
			if (priv->radar_enabled)
				wav500_umi_enable_radar(priv, false);
			wav500_umi_set_radio_mode(priv, false);
		}
	} else if ((changed_chan || changed_tpc) && prev_op_freq &&
		   priv->fw_ready && READ_ONCE(priv->radio_on)) {
		if (changed_tpc && wav500_restore_chan_tpc(priv, prev_op_freq))
			dev_warn(&priv->pdev->dev,
				 "rollback: TPC restore for %uMHz failed\n",
				 prev_op_freq);
		if (changed_chan) {
			if (wav500_umi_set_chan(priv, prev_op_freq,
						prev_op_width,
						prev_op_cf1) == 0) {
				priv->op_freq = prev_op_freq;
				priv->op_width = prev_op_width;
				priv->op_cf1 = prev_op_cf1;
			} else {
				priv->op_freq = 0;
				priv->op_width = 0;
				priv->op_cf1 = 0;
			}
		}
		if (priv->radar_enabled != prev_radar_enabled && priv->fw_ready)
			wav500_umi_enable_radar(priv, prev_radar_enabled);
	}
	if (radar_detected &&
	    READ_ONCE(priv->fw_ready) && !READ_ONCE(priv->removing))
		cfg80211_radar_event(priv->wiphy, chandef, GFP_KERNEL);
	return ret;
}

static void wav500_cfg_end_cac(struct wiphy *wiphy, struct net_device *dev,
			       unsigned int link_id)
{
	struct wav500_vif *vif = netdev_priv(dev);
	struct wav500_priv *priv = vif->priv;
	unsigned long flags;
	bool cac_still_active;

	/* cfg80211_stop_radar_detection() already notifies NL80211_RADAR_CAC_ABORTED */
	wav500_cac_abort_ndev(priv, dev, (int)link_id, false);
	if (dev->ieee80211_ptr &&
	    link_id < ARRAY_SIZE(dev->ieee80211_ptr->links))
		dev->ieee80211_ptr->links[link_id].cac_started = false;

	spin_lock_irqsave(&priv->ind_lock, flags);
	cac_still_active = priv->cac_active;
	spin_unlock_irqrestore(&priv->ind_lock, flags);

	if (!cac_still_active && !wav500_any_ap_started(priv) &&
	    !priv->scanning && !READ_ONCE(priv->test_ap_active) &&
	    READ_ONCE(priv->radio_on)) {
		wav500_coc_stop(priv);
		WRITE_ONCE(priv->radio_on, false);
		priv->op_freq = 0;
		priv->op_width = 0;
		priv->op_cf1 = 0;
		if (priv->fw_ready) {
			if (priv->radar_enabled)
				wav500_umi_enable_radar(priv, false);
			wav500_umi_set_radio_mode(priv, false);
		}
	}
}

static int wav500_cfg_get_tx_power(struct wiphy *wiphy,
				   struct wireless_dev *wdev,
				   int radio_idx, unsigned int link_id,
				   int *dbm)
{
	struct wav500_priv *priv = wiphy_priv(wiphy);
	int pwr = READ_ONCE(priv->cur_txpower_dbm);

	if (!pwr)
		return -ENODATA;
	*dbm = pwr;
	return 0;
}

static int wav500_cfg_get_channel(struct wiphy *wiphy,
				  struct wireless_dev *wdev,
				  unsigned int link_id,
				  struct cfg80211_chan_def *chandef)
{
	struct wav500_priv *priv = wiphy_priv(wiphy);
	struct ieee80211_channel *ch;

	if (!priv->radio_on || !priv->op_freq)
		return -ENODATA;

	ch = ieee80211_get_channel(wiphy, priv->op_freq);
	if (!ch)
		return -ENODATA;

	chandef->chan = ch;
	chandef->width = priv->op_width == 2 ? NL80211_CHAN_WIDTH_80 :
			 priv->op_width == 1 ? NL80211_CHAN_WIDTH_40 :
					       NL80211_CHAN_WIDTH_20;
	chandef->center_freq1 = priv->op_cf1 ?: priv->op_freq;
	chandef->center_freq2 = 0;
	return 0;
}

static const struct ieee80211_txrx_stypes
wav500_mgmt_stypes[NUM_NL80211_IFTYPES] = {
	[NL80211_IFTYPE_AP] = {
		.tx = 0xffff,
		.rx = 0xffff,
	},
};

#define WAV500_COC_POLL_INTERVAL	HZ
#define WAV500_COC_IDLE_PPS_THRESH	20
#define WAV500_COC_MID_WAKE_PPS		50
#define WAV500_COC_HIGH_DROP_PPS	400
#define WAV500_COC_HIGH_WAKE_PPS	800
#define WAV500_COC_IDLE_TICKS		30

static u32 wav500_coc_read_pkts(struct wav500_priv *priv, bool *is_dc)
{
	struct xrx500_dcdp_port *dcdp = wav500_dc_port(priv);

	if (dcdp) {
		*is_dc = true;
		return xrx500_dcdp_get_hw_tx_pkts(dcdp) +
		       (u32)atomic64_read(&priv->dc_pae_rx_pkts) +
		       (u32)atomic64_read(&dcdp->rx_slow_pkts);
	}
	*is_dc = false;
	return priv->tx_data_count + priv->rx_data_count;
}

static void wav500_coc_work(struct wiphy *wiphy, struct wiphy_work *work)
{
	struct wiphy_delayed_work *dwork =
		container_of(work, struct wiphy_delayed_work, work);
	struct wav500_priv *priv =
		container_of(dwork, struct wav500_priv, coc_work);
	struct device *dev = &priv->pdev->dev;
	bool is_dc;
	u32 pkts, pps;

	if (!READ_ONCE(priv->fw_ready) || !READ_ONCE(priv->radio_on) ||
	    !READ_ONCE(priv->coc_enabled))
		return;

	pkts = wav500_coc_read_pkts(priv, &is_dc);
	if (is_dc != priv->coc_last_dc) {
		priv->coc_last_dc = is_dc;
		pps = 0;
	} else {
		pps = pkts - priv->coc_last_pkts;
	}
	priv->coc_last_pkts = pkts;
	priv->coc_last_pps = pps;

	/* Hold full 4x4 during scan, CSA, or DFS CAC. */
	if (priv->scanning || priv->csa_active || priv->cac_active) {
		priv->coc_idle_ticks = 0;
		if (priv->cur_tx_ant != 0x0f || priv->cur_rx_ant != 0x0f)
			wav500_umi_set_antennas(priv, 0x0f, 0x0f);
		wiphy_delayed_work_queue(priv->wiphy, &priv->coc_work,
					 WAV500_COC_POLL_INTERVAL);
		return;
	}

	/*
	 * 5 GHz uses 2-tier CoC (2x2 0x03 <-> 4x4 0x0f, never 1x1) because
	 * dropping 5 GHz to 1x1 breaks MIMO RX recovery on subsequent 4x4
	 * wakeups. In 2x2 mode, 2x2 clients still maintain full 2-stream PHY
	 * while saving 2 RF chains (~5-8 C) when idle, waking immediately to
	 * 4x4 once traffic exceeds WAV500_COC_HIGH_WAKE_PPS.
	 */
	if (priv->is_5ghz) {
		if (priv->cur_tx_ant == 0x0f && priv->cur_rx_ant == 0x0f) {
			if (pps < WAV500_COC_HIGH_DROP_PPS) {
				if (++priv->coc_idle_ticks >= WAV500_COC_IDLE_TICKS) {
					if (wav500_umi_set_antennas(priv, 0x03, 0x03) == 0) {
						priv->coc_idle_ticks = 0;
						dev_dbg(dev, "CoC: 5GHz light (%u pps) -> 2x2 mid-power (0x03/0x03)\n",
							pps);
					}
				}
			} else {
				priv->coc_idle_ticks = 0;
			}
		} else if (priv->cur_tx_ant == 0x03 && priv->cur_rx_ant == 0x03) {
			if (pps >= WAV500_COC_HIGH_WAKE_PPS) {
				if (wav500_umi_set_antennas(priv, 0x0f, 0x0f) == 0) {
					priv->coc_idle_ticks = 0;
					dev_dbg(dev, "CoC: 5GHz heavy (%u pps) -> 4x4 full-power (0x0f/0x0f)\n",
						pps);
				}
			}
		} else {
			priv->coc_idle_ticks = 0;
			wav500_umi_set_antennas(priv, 0x0f, 0x0f);
		}
		if (READ_ONCE(priv->fw_ready) && READ_ONCE(priv->radio_on) &&
		    READ_ONCE(priv->coc_enabled))
			wiphy_delayed_work_queue(priv->wiphy, &priv->coc_work,
						 WAV500_COC_POLL_INTERVAL);
		return;
	}

	/* 2.4 GHz: 3-tier CoC: 1x1 (0x01) <-> 2x2 (0x03) <-> 4x4 (0x0f), single-step down */
	if (priv->cur_tx_ant == 0x0f && priv->cur_rx_ant == 0x0f) {
		if (pps < WAV500_COC_HIGH_DROP_PPS) {
			if (++priv->coc_idle_ticks >= WAV500_COC_IDLE_TICKS) {
				if (wav500_umi_set_antennas(priv, 0x03, 0x03) == 0) {
					priv->coc_idle_ticks = 0;
					dev_dbg(dev, "CoC: light (%u pps) -> 2x2 mid-power (0x03/0x03)\n",
						pps);
				}
			}
		} else {
			priv->coc_idle_ticks = 0;
		}
	} else if (priv->cur_tx_ant == 0x03 && priv->cur_rx_ant == 0x03) {
		if (pps >= WAV500_COC_HIGH_WAKE_PPS) {
			if (wav500_umi_set_antennas(priv, 0x0f, 0x0f) == 0) {
				priv->coc_idle_ticks = 0;
				dev_dbg(dev, "CoC: heavy (%u pps) -> 4x4 full-power (0x0f/0x0f)\n",
					pps);
			}
		} else if (pps < WAV500_COC_IDLE_PPS_THRESH) {
			if (++priv->coc_idle_ticks >= WAV500_COC_IDLE_TICKS) {
				if (wav500_umi_set_antennas(priv, 0x01, 0x01) == 0) {
					priv->coc_idle_ticks = 0;
					dev_dbg(dev, "CoC: idle (%u pps) -> 1x1 power-save (0x01/0x01)\n",
						pps);
				}
			}
		} else {
			priv->coc_idle_ticks = 0;
		}
	} else if (priv->cur_tx_ant == 0x01 && priv->cur_rx_ant == 0x01) {
		if (pps >= WAV500_COC_HIGH_WAKE_PPS) {
			if (wav500_umi_set_antennas(priv, 0x0f, 0x0f) == 0) {
				priv->coc_idle_ticks = 0;
				dev_dbg(dev, "CoC: heavy (%u pps) -> 4x4 full-power (0x0f/0x0f)\n",
					pps);
			}
		} else if (pps >= WAV500_COC_MID_WAKE_PPS) {
			if (wav500_umi_set_antennas(priv, 0x03, 0x03) == 0) {
				priv->coc_idle_ticks = 0;
				dev_dbg(dev, "CoC: active (%u pps) -> 2x2 mid-power (0x03/0x03)\n",
					pps);
			}
		}
	} else {
		/* Recover from any non-canonical manual antenna mask */
		priv->coc_idle_ticks = 0;
		wav500_umi_set_antennas(priv, 0x0f, 0x0f);
	}

	if (READ_ONCE(priv->fw_ready) && READ_ONCE(priv->radio_on) &&
	    READ_ONCE(priv->coc_enabled))
		wiphy_delayed_work_queue(priv->wiphy, &priv->coc_work,
					 WAV500_COC_POLL_INTERVAL);
}

void wav500_coc_start(struct wav500_priv *priv)
{
	bool is_dc;

	priv->coc_last_pkts = wav500_coc_read_pkts(priv, &is_dc);
	priv->coc_last_dc = is_dc;
	priv->coc_last_pps = 0;
	priv->coc_idle_ticks = 0;
	if (READ_ONCE(priv->coc_enabled) && READ_ONCE(priv->fw_ready) &&
	    READ_ONCE(priv->radio_on))
		wiphy_delayed_work_queue(priv->wiphy, &priv->coc_work,
					 WAV500_COC_POLL_INTERVAL);
}

void wav500_coc_stop(struct wav500_priv *priv)
{
	wiphy_delayed_work_cancel(priv->wiphy, &priv->coc_work);
	priv->coc_idle_ticks = 0;
	priv->coc_last_pps = 0;
	priv->cur_tx_ant = 0x0f;
	priv->cur_rx_ant = 0x0f;
}

int wav500_coc_set_enabled(struct wav500_priv *priv, bool enable)
{
	int ret = 0;

	wiphy_lock(priv->wiphy);
	WRITE_ONCE(priv->coc_enabled, enable);
	if (!enable) {
		u8 prev_tx = priv->cur_tx_ant;
		u8 prev_rx = priv->cur_rx_ant;
		bool need_restore = (prev_tx != 0x0f || prev_rx != 0x0f);

		wav500_coc_stop(priv);
		if (READ_ONCE(priv->fw_ready) && READ_ONCE(priv->radio_on) &&
		    need_restore) {
			ret = wav500_umi_set_antennas(priv, 0x0f, 0x0f);
			if (ret) {
				priv->cur_tx_ant = prev_tx;
				priv->cur_rx_ant = prev_rx;
			} else {
				dev_info(&priv->pdev->dev,
					 "CoC: disabled -> 4x4 full-power (0x0f/0x0f)\n");
			}
		}
	} else if (wav500_any_ap_started(priv)) {
		wav500_coc_start(priv);
	}
	wiphy_unlock(priv->wiphy);
	return ret;
}

static int wav500_cfg_set_antenna(struct wiphy *wiphy, int radio_idx,
				  u32 tx_ant, u32 rx_ant)
{
	struct wav500_priv *priv = wiphy_priv(wiphy);

	if (!tx_ant || !rx_ant || (tx_ant & ~0x0f) || (rx_ant & ~0x0f))
		return -EINVAL;
	if (priv->is_5ghz && (tx_ant == 0x01 || rx_ant == 0x01))
		return -EINVAL;
	if (!priv->fw_ready || !priv->radio_on)
		return -ENETDOWN;
	return wav500_umi_set_antennas(priv, (u8)tx_ant, (u8)rx_ant);
}

static int wav500_cfg_get_antenna(struct wiphy *wiphy, int radio_idx,
				  u32 *tx_ant, u32 *rx_ant)
{
	struct wav500_priv *priv = wiphy_priv(wiphy);

	*tx_ant = priv->cur_tx_ant ?: 0x0f;
	*rx_ant = priv->cur_rx_ant ?: 0x0f;
	return 0;
}

const struct cfg80211_ops wav500_cfg80211_ops = {
	.add_virtual_intf = wav500_cfg_add_virtual_intf,
	.del_virtual_intf = wav500_cfg_del_virtual_intf,
	.change_virtual_intf = wav500_cfg_change_virtual_intf,
	.scan = wav500_cfg_scan,
	.abort_scan = wav500_cfg_abort_scan,
	.start_radar_detection = wav500_cfg_start_radar_detection,
	.end_cac = wav500_cfg_end_cac,
	.start_ap = wav500_cfg_start_ap,
	.change_beacon = wav500_cfg_change_beacon,
	.stop_ap = wav500_cfg_stop_ap,
	.add_station = wav500_cfg_add_station,
	.change_station = wav500_cfg_change_station,
	.del_station = wav500_cfg_del_station,
	.get_station = wav500_cfg_get_station,
	.dump_station = wav500_cfg_dump_station,
	.add_key = wav500_cfg_add_key,
	.del_key = wav500_cfg_del_key,
	.set_default_key = wav500_cfg_set_default_key,
	.set_default_mgmt_key = wav500_cfg_set_default_mgmt_key,
	.set_wiphy_params = wav500_cfg_set_wiphy_params,
	.connect = wav500_cfg_connect,
	.disconnect = wav500_cfg_disconnect,
	.get_tx_power = wav500_cfg_get_tx_power,
	.get_channel = wav500_cfg_get_channel,
	.dump_survey = wav500_cfg_dump_survey,
	.channel_switch = wav500_cfg_channel_switch,
	.set_antenna = wav500_cfg_set_antenna,
	.get_antenna = wav500_cfg_get_antenna,
	.mgmt_tx = wav500_cfg_mgmt_tx,
	.update_mgmt_frame_registrations = wav500_cfg_update_mgmt_frame_reg,
};

static void wav500_reg_notifier(struct wiphy *wiphy,
				struct regulatory_request *request)
{
	struct wav500_priv *priv = wiphy_priv(wiphy);

	priv->reg_alpha2[0] = request->alpha2[0];
	priv->reg_alpha2[1] = request->alpha2[1];
	priv->dfs_region = request->dfs_region;

	dev_info(&priv->pdev->dev, "regdom updated: %.2s dfs_region=%u\n",
		 request->alpha2, request->dfs_region);

	if (READ_ONCE(priv->fw_ready) && READ_ONCE(priv->radio_on) &&
	    READ_ONCE(priv->op_freq)) {
		if (READ_ONCE(priv->scanning)) {
			atomic_set(&priv->reg_tpc_pending, 1);
			smp_mb();
			if (READ_ONCE(priv->scanning))
				return;
			if (!atomic_xchg(&priv->reg_tpc_pending, 0))
				return;
		}
		{
			u32 freq = READ_ONCE(priv->op_freq);
			struct ieee80211_channel *ch =
				freq ? ieee80211_get_channel(wiphy, freq) : NULL;

			if (ch && ch->max_power > 0)
				wav500_umi_set_tpc_config(priv, ch->max_power);
		}
	}
}

/* AP-only interface combination. radar_detect_widths tells cfg80211 that
 * this wiphy can run CAC on DFS channels; without it hostapd refuses to
 * bring up an AP on a channel carrying IEEE80211_CHAN_RADAR.
 */
static const struct ieee80211_iface_limit wav500_if_limits[] = {
	{ .max = WAV500_MAX_VAPS, .types = BIT(NL80211_IFTYPE_AP) },
};

static const struct ieee80211_iface_combination wav500_if_comb[] = {
	{
		.limits = wav500_if_limits,
		.n_limits = ARRAY_SIZE(wav500_if_limits),
		.max_interfaces = WAV500_MAX_VAPS,
		.num_different_channels = 1,
		.radar_detect_widths = BIT(NL80211_CHAN_WIDTH_20_NOHT) |
				       BIT(NL80211_CHAN_WIDTH_20) |
				       BIT(NL80211_CHAN_WIDTH_40) |
				       BIT(NL80211_CHAN_WIDTH_80),
	},
};

int wav500_cfg_init_wiphy(struct wav500_priv *priv)
{
	struct wiphy *wiphy = priv->wiphy;

	wiphy->interface_modes = BIT(NL80211_IFTYPE_AP);
	wiphy->iface_combinations = wav500_if_comb;
	wiphy->n_iface_combinations = ARRAY_SIZE(wav500_if_comb);
	wiphy->flags |= WIPHY_FLAG_REPORTS_OBSS | WIPHY_FLAG_HAS_CHANNEL_SWITCH;
	wiphy->max_num_csa_counters = 2;
	wiphy->reg_notifier = wav500_reg_notifier;
	wiphy->available_antennas_tx = 0x0f;
	wiphy->available_antennas_rx = 0x0f;
	wiphy->mgmt_stypes = wav500_mgmt_stypes;
	wiphy->cipher_suites = wav500_cipher_suites;
	wiphy->n_cipher_suites = ARRAY_SIZE(wav500_cipher_suites);
	wiphy->max_scan_ssids = 4;
	wiphy->signal_type = CFG80211_SIGNAL_TYPE_MBM;
	wiphy_delayed_work_init(&priv->scan_work, wav500_scan_work);
	wiphy_delayed_work_init(&priv->cac_work, wav500_cac_work);
	wiphy_delayed_work_init(&priv->coc_work, wav500_coc_work);
	priv->coc_enabled = true;
	priv->cur_tx_ant = 0x0f;
	priv->cur_rx_ant = 0x0f;
	wiphy_delayed_work_init(&priv->csa_work, wav500_csa_work);

	if (priv->is_5ghz) {
		struct ieee80211_supported_band *sband;

		sband = devm_kmemdup(&priv->pdev->dev, &wav500_band_5ghz,
				     sizeof(wav500_band_5ghz), GFP_KERNEL);
		if (!sband)
			return -ENOMEM;
		sband->channels = devm_kmemdup(&priv->pdev->dev,
					       wav500_5ghz_channels,
					       sizeof(wav500_5ghz_channels),
					       GFP_KERNEL);
		if (!sband->channels)
			return -ENOMEM;
		wiphy->bands[NL80211_BAND_5GHZ] = sband;
	} else {
		struct ieee80211_supported_band *sband;

		sband = devm_kmemdup(&priv->pdev->dev, &wav500_band_2ghz,
				     sizeof(wav500_band_2ghz), GFP_KERNEL);
		if (!sband)
			return -ENOMEM;
		sband->channels = devm_kmemdup(&priv->pdev->dev,
					       wav500_2ghz_channels,
					       sizeof(wav500_2ghz_channels),
					       GFP_KERNEL);
		if (!sband->channels)
			return -ENOMEM;
		wiphy->bands[NL80211_BAND_2GHZ] = sband;
	}

	eth_random_addr(priv->mac_addr);
	memcpy(wiphy->perm_addr, priv->mac_addr, ETH_ALEN);
	return 0;
}

int wav500_cfg_register_primary_vif(struct wav500_priv *priv)
{
	struct net_device *ndev;
	struct wav500_vif *vif;
	char name[IFNAMSIZ];
	int ret;

	priv->napi_dev = alloc_netdev_dummy(0);
	if (!priv->napi_dev)
		return -ENOMEM;
	netif_napi_add(priv->napi_dev, &priv->napi, wav500_napi_poll);

	snprintf(name, sizeof(name), "wlan%u", priv->radio_idx);
	ndev = alloc_netdev(sizeof(*vif), name, NET_NAME_ENUM, ether_setup);
	if (!ndev) {
		netif_napi_del(&priv->napi);
		free_netdev(priv->napi_dev);
		priv->napi_dev = NULL;
		return -ENOMEM;
	}

	vif = netdev_priv(ndev);
	vif->ndev = ndev;
	vif->priv = priv;
	vif->vap_id = 0;
	spin_lock_init(&vif->igtk_lock);
	vif->wdev.wiphy = priv->wiphy;
	vif->wdev.netdev = ndev;
	vif->wdev.iftype = NL80211_IFTYPE_AP;

	ndev->netdev_ops = &wav500_netdev_ops;
	ndev->lltx = true;
	ndev->pcpu_stat_type = NETDEV_PCPU_STAT_TSTATS;
	ndev->ieee80211_ptr = &vif->wdev;
	ndev->needs_free_netdev = true;
	SET_NETDEV_DEV(ndev, &priv->pdev->dev);
	eth_hw_addr_set(ndev, priv->mac_addr);
	netif_carrier_off(ndev);

	WRITE_ONCE(priv->vifs[0], vif);
	WRITE_ONCE(priv->primary_vif, vif);

	ret = register_netdev(ndev);
	if (ret) {
		WRITE_ONCE(priv->primary_vif, NULL);
		WRITE_ONCE(priv->vifs[0], NULL);
		free_netdev(ndev);
		netif_napi_del(&priv->napi);
		free_netdev(priv->napi_dev);
		priv->napi_dev = NULL;
		return ret;
	}

	dev_info(&priv->pdev->dev, "registered %s (%s, MAC=%pM, max_vaps=%u)\n",
		 ndev->name, priv->is_5ghz ? "5GHz" : "2.4GHz",
		 priv->mac_addr, WAV500_MAX_VAPS);
	return 0;
}

void wav500_cfg_unregister_primary_vif(struct wav500_priv *priv)
{
	int i;

	/* Shut down all UP interfaces under rtnl_lock() BEFORE taking
	 * wiphy_lock() so cfg80211's NETDEV_GOING_DOWN / NETDEV_DOWN
	 * notifiers can acquire wiphy_lock() without self-deadlock (same
	 * pattern as mac80211 ieee80211_remove_interfaces()). Then hold
	 * rtnl_lock -> wiphy_lock across the entire VIF teardown so
	 * concurrent nl80211 ops (del_virtual_intf, change_beacon, stop_ap)
	 * cannot double-free beacon_buf or double-unregister ndev. Under
	 * rtnl_lock(), cfg80211_unregister_netdevice() defers free_netdev()
	 * until rtnl_unlock(), so freeing vif-owned buffers immediately after
	 * unregistration is both race-free and UAF-free.
	 */
	rtnl_lock();
	cfg80211_shutdown_all_interfaces(priv->wiphy);
	wiphy_lock(priv->wiphy);
	wiphy_delayed_work_cancel(priv->wiphy, &priv->scan_work);
	wav500_scan_finish(priv, true);
	wav500_csa_cancel(priv);
	wav500_cac_abort(priv, false);

	WRITE_ONCE(priv->primary_vif, NULL);
	for (i = 0; i < WAV500_MAX_VAPS; i++) {
		struct wav500_vif *vif = priv->vifs[i];

		if (vif && vif->ndev) {
			struct net_device *ndev = vif->ndev;

			wav500_dcdp_unbind_vif(vif);
			WRITE_ONCE(priv->vifs[i], NULL);
			cfg80211_unregister_netdevice(ndev);
			wav500_vif_clear_igtk(vif);
			wav500_vif_free_beacon(vif);
		}
	}
	wiphy_unlock(priv->wiphy);
	rtnl_unlock();
}
