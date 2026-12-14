// SPDX-License-Identifier: GPL-2.0-only
/*
 * Intel / Lantiq WAV500 (WAV514/WAV524, gen5b) clean-room cfg80211 layer.
 *
 * Registers 2.4 GHz (phy0 / wlan0) and 5 GHz (phy1 / wlan1) FullMAC wiphys
 * and wires cfg80211_ops to the WAV500 UMI management IPC.
 */

#include <linux/etherdevice.h>
#include <linux/ieee80211.h>
#include <linux/netdevice.h>
#include <net/cfg80211.h>

#include "wav500.h"

/* Per-channel dwell for the FW SET_CHAN scan sweep.  Covers the active
 * probe-response wait; 5 GHz (25 chans) finishes in ~3 s.
 */
#define WAV500_SCAN_DWELL_MS	120

static void wav500_scan_finish(struct wav500_priv *priv, bool aborted);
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

/* DFS (radar) channels require CAC before use; hostapd/cfg80211 enforce
 * this once the channel carries IEEE80211_CHAN_RADAR and the wiphy declares
 * radar_detect_widths in its interface combinations.
 */
#define CHAN5G_DFS(_ch, _freq) { \
	.band = NL80211_BAND_5GHZ, \
	.center_freq = (_freq), \
	.hw_value = (_ch), \
	.max_power = 23, \
	.flags = IEEE80211_CHAN_RADAR, \
}

static struct ieee80211_channel wav500_2ghz_channels[] = {
	CHAN2G(1, 2412),  CHAN2G(2, 2417),  CHAN2G(3, 2422),  CHAN2G(4, 2427),
	CHAN2G(5, 2432),  CHAN2G(6, 2437),  CHAN2G(7, 2442),  CHAN2G(8, 2447),
	CHAN2G(9, 2452),  CHAN2G(10, 2457), CHAN2G(11, 2462), CHAN2G(12, 2467),
	CHAN2G(13, 2472),
};

static struct ieee80211_channel wav500_5ghz_channels[] = {
	CHAN5G(36, 5180),  CHAN5G(40, 5200),  CHAN5G(44, 5220), CHAN5G(48, 5240),
	CHAN5G_DFS(52, 5260),  CHAN5G_DFS(56, 5280),  CHAN5G_DFS(60, 5300),  CHAN5G_DFS(64, 5320),
	CHAN5G_DFS(100, 5500), CHAN5G_DFS(104, 5520), CHAN5G_DFS(108, 5540), CHAN5G_DFS(112, 5560),
	CHAN5G_DFS(116, 5580), CHAN5G_DFS(120, 5600), CHAN5G_DFS(124, 5620), CHAN5G_DFS(128, 5640),
	CHAN5G_DFS(132, 5660), CHAN5G_DFS(136, 5680), CHAN5G_DFS(140, 5700), CHAN5G_DFS(144, 5720),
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
		       (1 << IEEE80211_HT_CAP_RX_STBC_SHIFT),
		.ampdu_factor = IEEE80211_HT_MAX_AMPDU_64K,
		.ampdu_density = IEEE80211_HT_MPDU_DENSITY_4,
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
		       (1 << IEEE80211_HT_CAP_RX_STBC_SHIFT),
		.ampdu_factor = IEEE80211_HT_MAX_AMPDU_64K,
		.ampdu_density = IEEE80211_HT_MPDU_DENSITY_4,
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

	if (priv->open_vifs == 0) {
		napi_enable(&priv->napi);
		if (priv->dp_irq_enabled)
			napi_schedule(&priv->napi);
	}
	priv->open_vifs++;
	netif_start_queue(ndev);
	return 0;
}

static int wav500_ndo_stop(struct net_device *ndev)
{
	struct wav500_vif *vif = netdev_priv(ndev);
	struct wav500_priv *priv = vif->priv;

	netif_stop_queue(ndev);
	if (priv->open_vifs > 0 && --priv->open_vifs == 0)
		napi_disable(&priv->napi);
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
		ndev->stats.tx_dropped++;
		dev_kfree_skb_any(skb);
		return NETDEV_TX_OK;
	}

	ret = wav500_dma_tx_data(priv, vif->vap_id, skb, xmit_more);
	if (ret == -EBUSY) {
		u32 wake_thresh;

		wav500_dma_tx_flush_db(priv);
		if (skb->protocol == htons(ETH_P_PAE)) {
			ndev->stats.tx_dropped++;
			dev_kfree_skb_any(skb);
			return NETDEV_TX_OK;
		}
		wake_thresh = priv->tx_ring.count > WAV500_TX_WAKE_HEADROOM ?
			      priv->tx_ring.count - WAV500_TX_WAKE_HEADROOM :
			      priv->tx_ring.count - 1;

		/* Ring full: pause queue and return NETDEV_TX_BUSY so the qdisc
		 * requeues the skb instead of dropping TCP packets.  Barrier +
		 * recheck prevents a lost wakeup with concurrent NAPI drain.
		 */
		netif_stop_queue(ndev);
		smp_mb();
		if (READ_ONCE(priv->tx_ring.in_use_cnt) <= wake_thresh)
			netif_wake_queue(ndev);
		napi_schedule(&priv->napi);
		return NETDEV_TX_BUSY;
	}
	if (ret) {
		wav500_dma_tx_flush_db(priv);
		ndev->stats.tx_dropped++;
		dev_kfree_skb_any(skb);
		return NETDEV_TX_OK;
	}

	ndev->stats.tx_packets++;
	ndev->stats.tx_bytes += len;

	/* Proactively pause before the ring completely fills so backpressure
	 * engages smoothly without hitting the -EBUSY slow path.
	 */
	if (READ_ONCE(priv->tx_ring.in_use_cnt) + WAV500_TX_STOP_HEADROOM >=
	    priv->tx_ring.count) {
		u32 wake_thresh = priv->tx_ring.count > WAV500_TX_WAKE_HEADROOM ?
				  priv->tx_ring.count - WAV500_TX_WAKE_HEADROOM :
				  priv->tx_ring.count - 1;

		netif_stop_queue(ndev);
		smp_mb();
		if (READ_ONCE(priv->tx_ring.in_use_cnt) <= wake_thresh)
			netif_wake_queue(ndev);
		napi_schedule(&priv->napi);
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

	if (!vif->ap_started)
		return -ENOENT;

	if (wav500_sta_find_sid(vif->priv, vif->vap_id, ctx->daddr, &sid) != 0)
		return -ENOENT;

	path->type = DEV_PATH_IEEE80211;
	path->dev = ctx->dev;
	ctx->dev = NULL;
	return 0;
}

static const struct net_device_ops wav500_netdev_ops = {
	.ndo_open = wav500_ndo_open,
	.ndo_stop = wav500_ndo_stop,
	.ndo_start_xmit = wav500_ndo_start_xmit,
	.ndo_set_mac_address = eth_mac_addr,
	.ndo_validate_addr = eth_validate_addr,
	.ndo_fill_forward_path = wav500_ndo_fill_forward_path,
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

	if (type != NL80211_IFTYPE_AP && type != NL80211_IFTYPE_STATION)
		return -EOPNOTSUPP;

	vif->wdev.iftype = type;
	return 0;
}

static void wav500_vif_free_beacon(struct wav500_vif *vif)
{
	if (vif->beacon_buf) {
		dma_free_coherent(&vif->priv->pdev->dev, vif->beacon_alloc_len,
				  vif->beacon_buf, vif->beacon_dma);
		vif->beacon_buf = NULL;
		vif->beacon_dma = 0;
		vif->beacon_alloc_len = 0;
	}
}

static bool wav500_any_ap_started(struct wav500_priv *priv)
{
	int i;

	for (i = 0; i < WAV500_MAX_VAPS; i++) {
		if (priv->vifs[i] && priv->vifs[i]->ap_started)
			return true;
	}
	return false;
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
	u8 ch;
	bool need_chan_set;
	int ret;

	/* Serialize against an in-flight scan or CAC before touching SET_CHAN /
	 * activate, so they never race on the man-req ring.
	 */
	if (priv->scanning) {
		cancel_delayed_work_sync(&priv->scan_work);
		wav500_scan_finish(priv, true);
	}
	wav500_cac_abort(priv, true);
	wav500_csa_cancel(priv);

	if (!priv->fw_ready) {
		ret = wav500_boot_fw(priv);
		if (ret)
			return ret;
	}

	if (settings->chandef.chan) {
		freq = settings->chandef.chan->center_freq;
		center_freq = settings->chandef.center_freq1 ?: freq;
		width = wav500_nl_width_to_umi(settings->chandef.width);
	}
	ch = (u8)ieee80211_frequency_to_channel(freq);

	if (!priv->pre_activated) {
		ret = wav500_umi_pre_activate(priv);
		if (ret)
			return ret;
		ret = wav500_umi_hdk_config(priv, 0, 0x000003ff, 0x000000ff);
		if (ret)
			return ret;
	}

	bool added_vap = false;
	bool turned_radio_on = false;

	if (!vif->vap_added) {
		ret = wav500_umi_vap_db_op(priv, vif->vap_id, true);
		if (ret)
			return ret;
		added_vap = true;

		ret = wav500_umi_activate_ap(priv, vif->vap_id, dev->dev_addr,
					     settings->ssid, settings->ssid_len,
					     settings->beacon_interval ?: 100);
		if (ret)
			goto err_rollback;
	}

	need_chan_set = !priv->radio_on ||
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
			ret = wav500_umi_calibrate(priv, ch, width);
			if (ret)
				goto err_rollback;

			WRITE_ONCE(priv->radio_on, true);
			priv->calibrated = true;
		} else {
			WRITE_ONCE(priv->radio_on, true);
		}
		wav500_umi_set_antennas(priv, priv->cur_tx_ant ?: 0x0f,
					priv->cur_rx_ant ?: 0x0f);
		if (READ_ONCE(priv->tx_power_offset))
			wav500_umi_set_tx_power_offset(priv,
				READ_ONCE(priv->tx_power_offset));
	}

	if (need_chan_set) {
		struct ieee80211_channel *ch_obj =
			ieee80211_get_channel(priv->wiphy, freq);
		int pwr_dbm = (ch_obj && ch_obj->max_power > 0) ?
			      ch_obj->max_power : 20;

		wav500_umi_set_tpc_config(priv, pwr_dbm);
		wav500_umi_set_tpc_gen5(priv, ch);

		ret = wav500_umi_set_chan(priv, freq, width, center_freq);
		if (ret)
			goto err_rollback;

		priv->op_freq = freq;
		priv->op_width = width;
		priv->op_cf1 = center_freq;

		if (ch_obj && (ch_obj->flags & IEEE80211_CHAN_RADAR)) {
			if (!priv->radar_enabled)
				wav500_umi_enable_radar(priv, true);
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
	}

	wav500_umi_set_wmm_default(priv, vif->vap_id);
	ret = wav500_umi_set_bss(priv, vif->vap_id);
	if (ret)
		goto err_rollback;

	wav500_dma_enable_irqs(priv);
	WRITE_ONCE(priv->test_ap_active, false);
	vif->ap_started = true;
	netif_carrier_on(dev);
	wav500_coc_start(priv);
	return 0;

err_rollback:
	if (turned_radio_on) {
		WRITE_ONCE(priv->radio_on, false);
		if (priv->fw_ready)
			wav500_umi_set_radio_mode(priv, false);
	}
	if (added_vap) {
		if (priv->fw_ready)
			wav500_umi_vap_db_op(priv, vif->vap_id, false);
		vif->vap_added = false;
	}
	return ret;
}

static int wav500_cfg_change_beacon(struct wiphy *wiphy, struct net_device *dev,
				    struct cfg80211_ap_update *info)
{
	struct wav500_vif *vif = netdev_priv(dev);

	if (info->beacon.head && info->beacon.head_len)
		return wav500_umi_set_beacon(vif->priv, vif->vap_id,
					     info->beacon.head,
					     info->beacon.head_len,
					     info->beacon.tail,
					     info->beacon.tail_len);
	return 0;
}

static int wav500_cfg_stop_ap(struct wiphy *wiphy, struct net_device *dev,
			      unsigned int link_id)
{
	struct wav500_vif *vif = netdev_priv(dev);
	struct wav500_priv *priv = vif->priv;
	u8 macs[WAV500_MAX_STAS][ETH_ALEN];
	u16 sids[WAV500_MAX_STAS];
	int i, n;

	vif->ap_started = false;
	WRITE_ONCE(priv->test_ap_active, false);
	netif_carrier_off(dev);

	if (priv->cac_active && priv->cac_ndev == dev)
		wav500_cac_abort(priv, true);
	else
		cancel_delayed_work_sync(&priv->cac_work);
	wav500_csa_cancel_vif(vif);

	n = wav500_sta_snapshot_vap(priv, vif->vap_id, macs, sids,
				    WAV500_MAX_STAS);
	for (i = 0; i < n; i++)
		wav500_del_one_sta(priv, vif->vap_id, macs[i], sids[i]);

	if (vif->vap_added && priv->fw_ready)
		wav500_umi_vap_db_op(priv, vif->vap_id, false);
	vif->vap_added = false;

	if (!wav500_any_ap_started(priv)) {
		WRITE_ONCE(priv->radio_on, false);
		wav500_coc_stop(priv);
		cancel_delayed_work_sync(&priv->scan_work);
		wav500_scan_finish(priv, true);
		wav500_cac_abort(priv, true);
		wav500_csa_cancel(priv);

		if (priv->fw_ready) {
			if (priv->radar_enabled)
				wav500_umi_enable_radar(priv, false);
			wav500_umi_set_radio_mode(priv, false);
		}
	}
	return 0;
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

	if (type != NL80211_IFTYPE_AP && type != NL80211_IFTYPE_STATION)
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
	vif->wdev.wiphy = wiphy;
	vif->wdev.netdev = ndev;
	vif->wdev.iftype = type;

	ndev->netdev_ops = &wav500_netdev_ops;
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

	spin_lock_bh(&priv->dp_lock);
	if (priv->scanning && priv->scan_req && priv->scan_req->wdev == wdev) {
		priv->scan_aborted = true;
		cancel_scan = true;
	}
	spin_unlock_bh(&priv->dp_lock);
	if (cancel_scan) {
		cancel_delayed_work_sync(&priv->scan_work);
		wav500_scan_finish(priv, true);
	}
	if (priv->cac_active && priv->cac_ndev == ndev)
		wav500_cac_abort(priv, true);
	else
		cancel_delayed_work_sync(&priv->cac_work);
	wav500_csa_cancel_vif(vif);

	if (vif->ap_started)
		wav500_cfg_stop_ap(wiphy, ndev, 0);
	else if (vif->vap_added && priv->fw_ready) {
		wav500_umi_vap_db_op(priv, vap_id, false);
		vif->vap_added = false;
	}

	if (!wav500_any_ap_started(priv) && priv->radio_on) {
		WRITE_ONCE(priv->radio_on, false);
		wav500_coc_stop(priv);
		if (priv->fw_ready) {
			if (priv->radar_enabled)
				wav500_umi_enable_radar(priv, false);
			wav500_umi_set_radio_mode(priv, false);
		}
	}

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
	if (pairwise) {
		if (!mac_addr || wav500_sta_find_sid(priv, vif->vap_id, mac_addr, &sid))
			return -ENOENT;
	}
	return wav500_umi_set_key(priv, vif->vap_id, sid, key_index,
				  pairwise, params);
}

static int wav500_cfg_del_key(struct wiphy *wiphy, struct net_device *netdev,
			      int link_id, u8 key_index, bool pairwise,
			      const u8 *mac_addr)
{
	/* WAV500 UMI_SET_KEY (0x0405) has no CIPHER_NONE value: cipher=0 is
	 * TKIP, not NONE. Sending cipher=0 installs an all-zero TKIP key on
	 * the STA right before the 4-way handshake (hostapd clears stale keys
	 * after add_station), breaking WPA2-PSK. FW clears pairwise keys on
	 * STA_REMOVE and overwrites them on SET_KEY.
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
	return wav500_umi_set_default_key(priv, vif->vap_id, 0x3ffa,
					  multicast || !unicast, key_index);
}

static int wav500_cfg_set_default_mgmt_key(struct wiphy *wiphy,
					   struct net_device *netdev,
					   int link_id, u8 key_index)
{
	/* Broadcast management frame protection (IGTK, key_idx 4..5) is
	 * handled in software by hostapd; WAV500 FW only accepts key_idx 0..3.
	 */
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

	if (!priv->fw_ready)
		return -ENODEV;

	authorized = params &&
		     (params->sta_flags_set & BIT(NL80211_STA_FLAG_AUTHORIZED));

	/* Re-adding an already-registered station replaces its FW entry */
	if (!wav500_sta_find_sid(priv, vif->vap_id, mac, &sid))
		wav500_del_one_sta(priv, vif->vap_id, mac, sid);

	ret = wav500_umi_request_sid(priv, mac, &sid);
	if (ret)
		return ret;
	ret = wav500_sta_register(priv, mac, sid, vif->vap_id, authorized);
	if (ret) {
		wav500_umi_remove_sid(priv, sid);
		return ret;
	}

	ret = wav500_umi_add_sta(priv, vif->vap_id, sid, mac, params);
	if (ret) {
		wav500_sta_unregister(priv, vif->vap_id, mac);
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

		wav500_sta_set_authorized(vif->priv, vif->vap_id, mac, auth);
	}
	return 0;
}

static void wav500_del_one_sta(struct wav500_priv *priv, u8 vap_id,
			       const u8 *mac, u16 sid)
{
	if (priv->fw_ready) {
		wav500_umi_stop_sid(priv, sid);
		wav500_umi_remove_sta(priv, sid);
		wav500_umi_remove_sid(priv, sid);
	}
	wav500_sta_unregister(priv, vap_id, mac);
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

static int wav500_cfg_mgmt_tx(struct wiphy *wiphy, struct wireless_dev *wdev,
			      struct cfg80211_mgmt_tx_params *params,
			      u64 *cookie)
{
	struct wav500_vif *vif = container_of(wdev, struct wav500_vif, wdev);
	struct wav500_priv *priv = vif->priv;
	u64 c;

	if (!priv->dp_inited || !params->buf || !params->len)
		return -ENODEV;

	c = ++priv->mgmt_cookie;
	if (!c)
		c = ++priv->mgmt_cookie;
	*cookie = c;

	return wav500_dma_tx_mgmt(priv, vif->vap_id, params->buf, params->len, c);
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
	return 0;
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
	priv->scanning = false;
	priv->scan_aborted = false;
	priv->scan_req = NULL;
	spin_unlock_bh(&priv->dp_lock);

	dev_info(&priv->pdev->dev,
		 "scan: done aborted=%d informs=%u last=%uMHz op_freq=%u\n",
		 info.aborted, informs, priv->cur_freq, priv->op_freq);

	if (priv->op_freq && priv->radio_on && priv->fw_ready)
		wav500_umi_set_chan(priv, priv->op_freq, priv->op_width,
				    priv->op_cf1);
	else if (!wav500_any_ap_started(priv) && !priv->cac_active &&
		 READ_ONCE(priv->radio_on)) {
		WRITE_ONCE(priv->radio_on, false);
		if (priv->fw_ready)
			wav500_umi_set_radio_mode(priv, false);
	}

	if (req)
		cfg80211_scan_done(req, &info);
}

static void wav500_scan_work(struct work_struct *work)
{
	struct delayed_work *dwork = to_delayed_work(work);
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
	priv->cur_freq = ch->center_freq;
	wav500_survey_visit_chan(priv, ch->center_freq);
	schedule_delayed_work(&priv->scan_work,
			      msecs_to_jiffies(WAV500_SCAN_DWELL_MS));
}

static int wav500_cfg_scan(struct wiphy *wiphy,
			   struct cfg80211_scan_request *request)
{
	struct wav500_priv *priv = wiphy_priv(wiphy);
	struct wav500_vif *svif = NULL;
	u8 svap = 0;
	bool added_vap = false;
	bool turned_radio_on = false;
	const struct ieee80211_channel *ch;
	int ret;

	dev_info(&priv->pdev->dev,
		 "scan op: enter fw_ready=%d scanning=%d n_ch=%u\n",
		 priv->fw_ready, priv->scanning,
		 request ? request->n_channels : 0);
	if (!priv->fw_ready)
		return -EBUSY;
	if (priv->scanning)
		return -EBUSY;
	if (!request || !request->n_channels)
		return -EINVAL;

	/* Pre-AP scan (e.g. hostapd ACS with channel='auto' or OBSS scan
	 * before start_ap): bring up the radio/VAP once so the firmware can
	 * service UMI SET_CHAN and deliver neighbor beacons on BSS_RX.
	 */
	if (!priv->radio_on) {
		const u8 *mac;
		u8 ch0 = (u8)ieee80211_frequency_to_channel(
					request->channels[0]->center_freq);

		svif = (request->wdev && request->wdev->netdev) ?
		       netdev_priv(request->wdev->netdev) :
		       priv->primary_vif;
		svap = svif ? svif->vap_id : 0;
		mac = (svif && svif->ndev) ? svif->ndev->dev_addr : priv->mac_addr;

		if (!priv->pre_activated) {
			ret = wav500_umi_pre_activate(priv);
			if (ret)
				return ret;
			ret = wav500_umi_hdk_config(priv, 0, 0x000003ff, 0x000000ff);
			if (ret)
				return ret;
		}

		if (!svif || !svif->vap_added) {
			ret = wav500_umi_vap_db_op(priv, svap, true);
			if (ret)
				return ret;
			added_vap = true;
			ret = wav500_umi_activate_ap(priv, svap, mac, "", 0, 100);
			if (ret)
				goto err_scan_rollback;
		}
		ret = wav500_umi_set_radio_mode(priv, true);
		if (ret)
			goto err_scan_rollback;
		turned_radio_on = true;
		msleep(200);
		if (!priv->calibrated) {
			ret = wav500_umi_calibrate(priv, ch0, 0);
			if (ret)
				goto err_scan_rollback;
			WRITE_ONCE(priv->radio_on, true);
			priv->calibrated = true;
		} else {
			WRITE_ONCE(priv->radio_on, true);
		}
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
		priv->scan_req = NULL;
		spin_unlock_bh(&priv->dp_lock);
		goto err_scan_rollback;
	}
	priv->cur_freq = ch->center_freq;
	wav500_survey_visit_chan(priv, ch->center_freq);
	schedule_delayed_work(&priv->scan_work,
			      msecs_to_jiffies(WAV500_SCAN_DWELL_MS));
	return 0;

err_scan_rollback:
	if (turned_radio_on) {
		WRITE_ONCE(priv->radio_on, false);
		if (priv->fw_ready)
			wav500_umi_set_radio_mode(priv, false);
	}
	if (added_vap) {
		if (priv->fw_ready)
			wav500_umi_vap_db_op(priv, svap, false);
		if (svif)
			svif->vap_added = false;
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

	cancel_delayed_work_sync(&priv->scan_work);
	wav500_scan_finish(priv, true);
}

static void wav500_csa_free_vif_beacon(struct wav500_vif *vif)
{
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

static void wav500_csa_work(struct wiphy *wiphy, struct wiphy_work *work)
{
	struct wiphy_delayed_work *dwork =
		container_of(work, struct wiphy_delayed_work, work);
	struct wav500_priv *priv =
		container_of(dwork, struct wav500_priv, csa_work);
	struct cfg80211_chan_def chandef = priv->csa_chandef;
	u32 freq, cf1;
	u8 width, ch;
	int pwr_dbm, ret, v;

	if (!priv->csa_active || !priv->fw_ready || !priv->radio_on ||
	    !chandef.chan) {
		priv->csa_active = false;
		priv->csa_ndev = NULL;
		wav500_csa_free_beacon(priv);
		return;
	}

	freq = chandef.chan->center_freq;
	cf1 = chandef.center_freq1 ?: freq;
	width = wav500_nl_width_to_umi(chandef.width);
	ch = (u8)ieee80211_frequency_to_channel(freq);

	pwr_dbm = (chandef.chan->max_power > 0) ? chandef.chan->max_power : 20;
	wav500_umi_set_tpc_config(priv, pwr_dbm);
	wav500_umi_set_tpc_gen5(priv, ch);

	ret = wav500_umi_set_chan(priv, freq, width, cf1);
	if (ret) {
		dev_err(&priv->pdev->dev,
			"csa: SET_CHAN(%uMHz w=%u cf1=%uMHz) failed: %d\n",
			freq, width, cf1, ret);
		priv->csa_active = false;
		priv->csa_ndev = NULL;
		wav500_csa_free_beacon(priv);
		return;
	}

	priv->op_freq = freq;
	priv->op_width = width;
	priv->op_cf1 = cf1;

	if (chandef.chan->flags & IEEE80211_CHAN_RADAR) {
		if (!priv->radar_enabled)
			wav500_umi_enable_radar(priv, true);
	} else if (priv->radar_enabled) {
		wav500_umi_enable_radar(priv, false);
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
			if (ret)
				dev_err(&priv->pdev->dev,
					"csa: vap=%u post-switch SET_BEACON failed: %d\n",
					vif->vap_id, ret);
		}
		{
			struct net_device *ndev = vif->ndev;
			unsigned int link_id = vif->csa_link_id;

			wav500_csa_free_vif_beacon(vif);
			cfg80211_ch_switch_notify(ndev, &chandef, link_id);
		}
	}
}

static int wav500_cfg_channel_switch(struct wiphy *wiphy,
				     struct net_device *dev,
				     struct cfg80211_csa_settings *params)
{
	struct wav500_vif *vif = netdev_priv(dev);
	struct wav500_priv *priv = vif->priv;
	unsigned int delay_ms;
	bool join_existing = false;
	int ret;

	if (!priv->fw_ready || !priv->radio_on || !vif->ap_started)
		return -ENODEV;
	if (!params || !params->chandef.chan)
		return -EINVAL;
	if (vif->csa_pending)
		return -EBUSY;
	if (priv->csa_active) {
		if (!cfg80211_chandef_identical(&priv->csa_chandef,
						&params->chandef))
			return -EBUSY;
		join_existing = true;
	}

	if (!join_existing) {
		if (priv->scanning) {
			cancel_delayed_work_sync(&priv->scan_work);
			wav500_scan_finish(priv, true);
		}
		wav500_cac_abort(priv, true);
	}

	wav500_csa_free_vif_beacon(vif);
	if (params->beacon_after.head && params->beacon_after.head_len) {
		vif->csa_after_head = kmemdup(params->beacon_after.head,
					      params->beacon_after.head_len,
					      GFP_KERNEL);
		if (!vif->csa_after_head)
			return -ENOMEM;
		vif->csa_after_head_len = params->beacon_after.head_len;
	}
	if (params->beacon_after.tail && params->beacon_after.tail_len) {
		vif->csa_after_tail = kmemdup(params->beacon_after.tail,
					      params->beacon_after.tail_len,
					      GFP_KERNEL);
		if (!vif->csa_after_tail) {
			wav500_csa_free_vif_beacon(vif);
			return -ENOMEM;
		}
		vif->csa_after_tail_len = params->beacon_after.tail_len;
	}

	if (params->beacon_csa.head && params->beacon_csa.head_len) {
		ret = wav500_umi_set_beacon(priv, vif->vap_id,
					    params->beacon_csa.head,
					    params->beacon_csa.head_len,
					    params->beacon_csa.tail,
					    params->beacon_csa.tail_len);
		if (ret) {
			wav500_csa_free_vif_beacon(vif);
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
			   (priv->beacon_interval ?: 100);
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

static void wav500_cac_work(struct work_struct *work)
{
	struct delayed_work *dwork = to_delayed_work(work);
	struct wav500_priv *priv = container_of(dwork, struct wav500_priv,
						cac_work);
	struct net_device *ndev;
	struct cfg80211_chan_def chandef;
	unsigned long flags;
	unsigned int link_id;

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

	if (!ndev || !chandef.chan)
		return;

	dev_info(&priv->pdev->dev,
		 "DFS CAC finished: freq=%uMHz width=%d cf1=%uMHz\n",
		 chandef.chan->center_freq, chandef.width,
		 chandef.center_freq1);
	cfg80211_cac_event(ndev, &chandef, NL80211_RADAR_CAC_FINISHED,
			   GFP_KERNEL, link_id);
}

static void wav500_cac_abort(struct wav500_priv *priv, bool notify)
{
	struct net_device *ndev;
	struct cfg80211_chan_def chandef;
	unsigned long flags;
	unsigned int link_id;
	bool was_active;

	cancel_delayed_work_sync(&priv->cac_work);
	spin_lock_irqsave(&priv->ind_lock, flags);
	was_active = priv->cac_active;
	priv->cac_active = false;
	ndev = priv->cac_ndev;
	chandef = priv->cac_chandef;
	link_id = priv->cac_link_id;
	priv->cac_ndev = NULL;
	spin_unlock_irqrestore(&priv->ind_lock, flags);

	if (was_active && notify && ndev && chandef.chan) {
		dev_info(&priv->pdev->dev,
			 "DFS CAC aborted: freq=%uMHz\n",
			 chandef.chan->center_freq);
		cfg80211_cac_event(ndev, &chandef, NL80211_RADAR_CAC_ABORTED,
				   GFP_KERNEL, link_id);
	}
}

static int wav500_cfg_start_radar_detection(struct wiphy *wiphy,
					    struct net_device *dev,
					    struct cfg80211_chan_def *chandef,
					    u32 cac_time_ms, int link_id)
{
	struct wav500_vif *vif = netdev_priv(dev);
	struct wav500_priv *priv = vif->priv;
	u32 freq, center_freq;
	u8 width, ch;
	int ret;

	if (!chandef || !chandef->chan)
		return -EINVAL;

	if (priv->scanning) {
		cancel_delayed_work_sync(&priv->scan_work);
		wav500_scan_finish(priv, true);
	}
	wav500_cac_abort(priv, true);
	wav500_csa_cancel(priv);

	if (!priv->fw_ready) {
		ret = wav500_boot_fw(priv);
		if (ret)
			return ret;
	}

	freq = chandef->chan->center_freq;
	center_freq = chandef->center_freq1 ?: freq;
	width = wav500_nl_width_to_umi(chandef->width);
	ch = (u8)ieee80211_frequency_to_channel(freq);

	/* Bring the radio up in listen-only mode (no beacon template set) so
	 * the firmware can tune the DFS channel and emit radar indications
	 * without transmitting during CAC.
	 */
	bool added_vap = false;
	bool turned_radio_on = false;

	if (!priv->radio_on) {
		if (!priv->pre_activated) {
			ret = wav500_umi_pre_activate(priv);
			if (ret)
				return ret;
			ret = wav500_umi_hdk_config(priv, 0,
						    0x000003ff, 0x000000ff);
			if (ret)
				return ret;
		}

		if (!vif->vap_added) {
			ret = wav500_umi_vap_db_op(priv, vif->vap_id, true);
			if (ret)
				return ret;
			added_vap = true;
			ret = wav500_umi_activate_ap(priv, vif->vap_id,
						     dev->dev_addr, "", 0, 100);
			if (ret)
				goto err_cac_rollback;
		}
		ret = wav500_umi_set_radio_mode(priv, true);
		if (ret)
			goto err_cac_rollback;
		turned_radio_on = true;
		msleep(200);
		if (!priv->calibrated) {
			ret = wav500_umi_calibrate(priv, ch, width);
			if (ret)
				goto err_cac_rollback;
			WRITE_ONCE(priv->radio_on, true);
			priv->calibrated = true;
		} else {
			WRITE_ONCE(priv->radio_on, true);
		}
		wav500_umi_set_antennas(priv, priv->cur_tx_ant ?: 0x0f,
					priv->cur_rx_ant ?: 0x0f);
		if (READ_ONCE(priv->tx_power_offset))
			wav500_umi_set_tx_power_offset(priv,
				READ_ONCE(priv->tx_power_offset));
		wav500_umi_set_tpc_config(priv, chandef->chan->max_power ?: 20);
		wav500_umi_set_tpc_gen5(priv, ch);
	}

	ret = wav500_umi_set_chan(priv, freq, width, center_freq);
	if (ret)
		goto err_cac_rollback;

	priv->op_freq = freq;
	priv->op_width = width;
	priv->op_cf1 = center_freq;

	ret = wav500_umi_enable_radar(priv, true);
	if (ret)
		goto err_cac_rollback;

	{
		unsigned long flags;

		spin_lock_irqsave(&priv->ind_lock, flags);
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
	schedule_delayed_work(&priv->cac_work,
			      msecs_to_jiffies(cac_time_ms + 100));
	return 0;

err_cac_rollback:
	if (turned_radio_on) {
		WRITE_ONCE(priv->radio_on, false);
		if (priv->fw_ready)
			wav500_umi_set_radio_mode(priv, false);
	}
	if (added_vap) {
		if (priv->fw_ready)
			wav500_umi_vap_db_op(priv, vif->vap_id, false);
		vif->vap_added = false;
	}
	return ret;
}

static void wav500_cfg_end_cac(struct wiphy *wiphy, struct net_device *dev,
			       unsigned int link_id)
{
	struct wav500_vif *vif = netdev_priv(dev);
	struct wav500_priv *priv = vif->priv;

	/* cfg80211_stop_radar_detection() already notifies NL80211_RADAR_CAC_ABORTED */
	wav500_cac_abort(priv, false);
	if (dev->ieee80211_ptr &&
	    link_id < ARRAY_SIZE(dev->ieee80211_ptr->links))
		dev->ieee80211_ptr->links[link_id].cac_started = false;
	if (!wav500_any_ap_started(priv) && READ_ONCE(priv->radio_on)) {
		WRITE_ONCE(priv->radio_on, false);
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

	if (!priv->cur_txpower_dbm)
		return -ENODATA;
	*dbm = priv->cur_txpower_dbm;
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
#define WAV500_COC_IDLE_TICKS		10

static void wav500_coc_work(struct work_struct *work)
{
	struct wav500_priv *priv =
		container_of(work, struct wav500_priv, coc_work.work);
	struct device *dev = &priv->pdev->dev;
	u32 pkts, pps;

	if (!READ_ONCE(priv->fw_ready) || !READ_ONCE(priv->radio_on) ||
	    !READ_ONCE(priv->coc_enabled))
		return;

	pkts = priv->tx_data_count + priv->rx_data_count;
	pps = pkts - priv->coc_last_pkts;
	priv->coc_last_pkts = pkts;
	priv->coc_last_pps = pps;

	/* Hold full 4x4 during scan, CSA, DFS CAC, or when 5GHz has active STAs.
	 * Dropping 5GHz to 1x1 (0x01/0x01) while clients are associated breaks
	 * MIMO RX recovery on subsequent 4x4 wakeups (~630 -> 113 Mbps).
	 */
	if (priv->scanning || priv->csa_active || priv->cac_active) {
		priv->coc_idle_ticks = 0;
		if (priv->cur_tx_ant != 0x0f || priv->cur_rx_ant != 0x0f)
			wav500_umi_set_antennas(priv, 0x0f, 0x0f);
		schedule_delayed_work(&priv->coc_work, WAV500_COC_POLL_INTERVAL);
		return;
	}

	if (priv->is_5ghz) {
		bool has_sta = false;
		int i;

		for (i = 0; i < WAV500_MAX_STAS; i++) {
			if (READ_ONCE(priv->stas[i].used)) {
				has_sta = true;
				break;
			}
		}
		if (has_sta) {
			priv->coc_idle_ticks = 0;
			if (priv->cur_tx_ant != 0x0f || priv->cur_rx_ant != 0x0f) {
				if (wav500_umi_set_antennas(priv, 0x0f, 0x0f) == 0)
					dev_info(dev, "CoC: 5GHz STA active -> 4x4 full-power (0x0f/0x0f)\n");
			}
			schedule_delayed_work(&priv->coc_work, WAV500_COC_POLL_INTERVAL);
			return;
		}
		/* No 5GHz STAs: step down to 2x2 only (never 1x1 on 5GHz). */
		if (priv->cur_tx_ant == 0x0f && priv->cur_rx_ant == 0x0f) {
			if (++priv->coc_idle_ticks >= WAV500_COC_IDLE_TICKS) {
				priv->coc_idle_ticks = 0;
				if (wav500_umi_set_antennas(priv, 0x03, 0x03) == 0)
					dev_info(dev, "CoC: 5GHz idle (0 STA) -> 2x2 mid-power (0x03/0x03)\n");
			}
		}
		schedule_delayed_work(&priv->coc_work, WAV500_COC_POLL_INTERVAL);
		return;
	}

	/* 3-tier CoC: 1x1 (0x01) <-> 2x2 (0x03) <-> 4x4 (0x0f) */
	if (priv->cur_tx_ant == 0x0f && priv->cur_rx_ant == 0x0f) {
		if (pps < WAV500_COC_HIGH_DROP_PPS) {
			if (++priv->coc_idle_ticks >= WAV500_COC_IDLE_TICKS) {
				u8 target = (pps < WAV500_COC_IDLE_PPS_THRESH) ?
					    0x01 : 0x03;

				priv->coc_idle_ticks = 0;
				if (wav500_umi_set_antennas(priv, target, target) == 0)
					dev_info(dev, "CoC: %s (%u pps) -> %s (0x%02x/0x%02x)\n",
						 target == 0x01 ? "idle" : "light",
						 pps,
						 target == 0x01 ? "1x1 power-save" : "2x2 mid-power",
						 target, target);
			}
		} else {
			priv->coc_idle_ticks = 0;
		}
	} else if (priv->cur_tx_ant == 0x03 && priv->cur_rx_ant == 0x03) {
		if (pps >= WAV500_COC_HIGH_WAKE_PPS) {
			priv->coc_idle_ticks = 0;
			if (wav500_umi_set_antennas(priv, 0x0f, 0x0f) == 0)
				dev_info(dev, "CoC: heavy (%u pps) -> 4x4 full-power (0x0f/0x0f)\n",
					 pps);
		} else if (pps < WAV500_COC_IDLE_PPS_THRESH) {
			if (++priv->coc_idle_ticks >= WAV500_COC_IDLE_TICKS) {
				priv->coc_idle_ticks = 0;
				if (wav500_umi_set_antennas(priv, 0x01, 0x01) == 0)
					dev_info(dev, "CoC: idle (%u pps) -> 1x1 power-save (0x01/0x01)\n",
						 pps);
			}
		} else {
			priv->coc_idle_ticks = 0;
		}
	} else if (priv->cur_tx_ant == 0x01 && priv->cur_rx_ant == 0x01) {
		if (pps >= WAV500_COC_HIGH_WAKE_PPS) {
			priv->coc_idle_ticks = 0;
			if (wav500_umi_set_antennas(priv, 0x0f, 0x0f) == 0)
				dev_info(dev, "CoC: heavy (%u pps) -> 4x4 full-power (0x0f/0x0f)\n",
					 pps);
		} else if (pps >= WAV500_COC_MID_WAKE_PPS) {
			priv->coc_idle_ticks = 0;
			if (wav500_umi_set_antennas(priv, 0x03, 0x03) == 0)
				dev_info(dev, "CoC: active (%u pps) -> 2x2 mid-power (0x03/0x03)\n",
					 pps);
		}
	}

	if (READ_ONCE(priv->fw_ready) && READ_ONCE(priv->radio_on) &&
	    READ_ONCE(priv->coc_enabled))
		schedule_delayed_work(&priv->coc_work, WAV500_COC_POLL_INTERVAL);
}

void wav500_coc_start(struct wav500_priv *priv)
{
	priv->coc_last_pkts = priv->tx_data_count + priv->rx_data_count;
	priv->coc_last_pps = 0;
	priv->coc_idle_ticks = 0;
	if (READ_ONCE(priv->coc_enabled) && READ_ONCE(priv->fw_ready) &&
	    READ_ONCE(priv->radio_on))
		schedule_delayed_work(&priv->coc_work, WAV500_COC_POLL_INTERVAL);
}

void wav500_coc_stop(struct wav500_priv *priv)
{
	cancel_delayed_work_sync(&priv->coc_work);
	priv->coc_idle_ticks = 0;
	priv->coc_last_pps = 0;
}

int wav500_coc_set_enabled(struct wav500_priv *priv, bool enable)
{
	int ret = 0;

	wiphy_lock(priv->wiphy);
	WRITE_ONCE(priv->coc_enabled, enable);
	if (!enable) {
		wav500_coc_stop(priv);
		if (READ_ONCE(priv->fw_ready) && READ_ONCE(priv->radio_on) &&
		    (priv->cur_tx_ant != 0x0f || priv->cur_rx_ant != 0x0f)) {
			ret = wav500_umi_set_antennas(priv, 0x0f, 0x0f);
			if (!ret)
				dev_info(&priv->pdev->dev,
					 "CoC: disabled -> 4x4 full-power (0x0f/0x0f)\n");
		}
	} else {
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

static const struct ieee80211_regdomain wav500_regdom = {
	.n_reg_rules = 5,
	.alpha2 = "99",
	.dfs_region = NL80211_DFS_FCC,
	.reg_rules = {
		REG_RULE(2402 - 10, 2472 + 10, 40, 0, 23, 0),
		REG_RULE(5170, 5250, 80, 0, 23, 0),
		REG_RULE(5250, 5330, 80, 0, 23, NL80211_RRF_DFS),
		REG_RULE(5490, 5730, 80, 0, 23, NL80211_RRF_DFS),
		REG_RULE(5735, 5835, 80, 0, 23, 0),
	},
};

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
	wiphy->regulatory_flags = REGULATORY_CUSTOM_REG;
	wiphy->available_antennas_tx = 0x0f;
	wiphy->available_antennas_rx = 0x0f;
	wiphy->mgmt_stypes = wav500_mgmt_stypes;
	wiphy->cipher_suites = wav500_cipher_suites;
	wiphy->n_cipher_suites = ARRAY_SIZE(wav500_cipher_suites);
	wiphy->max_scan_ssids = 4;
	wiphy->signal_type = CFG80211_SIGNAL_TYPE_MBM;
	INIT_DELAYED_WORK(&priv->scan_work, wav500_scan_work);
	INIT_DELAYED_WORK(&priv->cac_work, wav500_cac_work);
	INIT_DELAYED_WORK(&priv->coc_work, wav500_coc_work);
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
	ether_addr_copy(wiphy->perm_addr, priv->mac_addr);
	wiphy_apply_custom_regulatory(wiphy, &wav500_regdom);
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
	vif->wdev.wiphy = priv->wiphy;
	vif->wdev.netdev = ndev;
	vif->wdev.iftype = NL80211_IFTYPE_AP;

	ndev->netdev_ops = &wav500_netdev_ops;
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

	cancel_delayed_work_sync(&priv->scan_work);
	wav500_scan_finish(priv, true);
	wav500_cac_abort(priv, false);
	wiphy_lock(priv->wiphy);
	wav500_csa_cancel(priv);
	wiphy_unlock(priv->wiphy);

	WRITE_ONCE(priv->primary_vif, NULL);
	for (i = 0; i < WAV500_MAX_VAPS; i++) {
		struct wav500_vif *vif = priv->vifs[i];

		if (vif && vif->ndev) {
			struct net_device *ndev = vif->ndev;

			WRITE_ONCE(priv->vifs[i], NULL);
			wav500_vif_free_beacon(vif);
			unregister_netdev(ndev);
		}
	}

	if (priv->napi_dev) {
		netif_napi_del(&priv->napi);
		free_netdev(priv->napi_dev);
		priv->napi_dev = NULL;
	}
}
