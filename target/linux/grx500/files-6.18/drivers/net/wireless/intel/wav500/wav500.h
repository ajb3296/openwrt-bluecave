/* SPDX-License-Identifier: GPL-2.0-only */
/*
 * Copyright (C) 2026 Blue Cave OpenWrt Bringup Contributors
 *
 * Intel / Lantiq WAV500 (WAV514/WAV524, gen5b) cfg80211 driver.
 * Hardware register, CHI, and UMI protocol details derived from
 * Intel/Lantiq/ASUS GPL-2.0 vendor sources.
 */
#ifndef _WAV500_H_
#define _WAV500_H_

#include <linux/completion.h>
#include <linux/etherdevice.h>
#include <linux/if_vlan.h>
#include <linux/io.h>
#include <linux/jiffies.h>
#include <linux/u64_stats_sync.h>
#include <linux/mutex.h>
#include <linux/netdevice.h>
#include <linux/pci.h>
#include <linux/spinlock.h>
#include <linux/interrupt.h>
#include <linux/timer.h>
#include <linux/workqueue.h>
#include <linux/xrx500_dcdp.h>
#include <net/cfg80211.h>

#include "wav500_regs.h"

static inline bool wav500_skb_is_eapol(struct sk_buff *skb)
{
	return vlan_get_protocol(skb) == htons(ETH_P_PAE);
}

/* Data-path CHI ring depth.  The vendor host-ring driver runs its data
 * rings at 4096 entries; ours at 64 wraps thousands of times during a
 * sustained bulk transfer and the firmware TX scheduler eventually stalls
 * (own_bm=0, get_hds=0, done frozen).  Deepening the data rings cuts the
 * wrap-boundary events 16x.  BSS (mgmt) rings stay shallow.
 */
#define WAV500_DP_RING_SIZE	1024
#define WAV500_TX_STOP_HEADROOM	16
#define WAV500_TX_WAKE_HEADROOM	64
#define WAV500_TX_DB_BATCH	32
#define WAV500_BSS_RING_SIZE	64
#define WAV500_DP_HD_SIZE	20
/* Covers IEEE 802.11 max 2304B MSDU + DMA offset/headers inside one 4KiB page */
#define WAV500_RX_BUF_SIZE	2560
#define WAV500_RX_HDR_COPY	128
#define WAV500_RX_COPYBREAK	256
#define WAV500_RX_DEF_MAX	512
#define WAV500_BSS_BUF_SIZE	2448
#define WAV500_MAX_STAS		32
#define WAV500_MAX_SID		128
#define WAV500_MAX_VAPS		4
#define WAV500_CAL_BUF_MAX	(1U << 20)

struct wav500_hd {
	__le32 w[5];
};

struct wav500_dp_ring {
	struct wav500_hd *hds;
	dma_addr_t hds_dma;
	u32 count;
	u32 read_idx;
	u32 write_idx;
	u32 doorbell_off;
	u32 int_clear_off;
	u32 get_hds_off;
	void *buf_pool;
	dma_addr_t buf_pool_dma;
	u32 buf_count;
	size_t buf_stride;
	size_t buf_pool_len;
	bool buf_pool_streaming;
	bool rx_paged;
	bool rx_cbm;
	struct page *rx_pages[WAV500_DP_RING_SIZE];
	dma_addr_t rx_dmas[WAV500_DP_RING_SIZE];
	void *rx_cbm_va[WAV500_DP_RING_SIZE];
	u32 rx_cbm_pa[WAV500_DP_RING_SIZE];
	u16 rx_cbm_gen[WAV500_DP_RING_SIZE];
	struct wav500_hd rx_def_hd[WAV500_DP_RING_SIZE];
	u16 rx_def_list[WAV500_DP_RING_SIZE];
	u16 rx_def_len[WAV500_DP_RING_SIZE];
	u8 rx_def_off[WAV500_DP_RING_SIZE];
	u16 rx_def_cnt;
	DECLARE_BITMAP(rx_def_bm, WAV500_DP_RING_SIZE);
	unsigned long in_use[BITS_TO_LONGS(WAV500_DP_RING_SIZE)];
	u32 alloc_hint;
	u32 in_use_cnt;
	u32 tx_pending_db;
	struct sk_buff *tx_skbs[WAV500_DP_RING_SIZE];
	dma_addr_t tx_dmas[WAV500_DP_RING_SIZE];
	u64 cookies[WAV500_DP_RING_SIZE];
	u16 tx_lens[WAV500_DP_RING_SIZE];
	u8 tx_vaps[WAV500_BSS_RING_SIZE];	/* indexed only on bss_tx_ring */
};

#define WAV500_MAX_SURVEY_CHANS	32

struct wav500_chan_survey {
	u32 freq;
	u64 time_ms;
	u64 busy_ms;
	s8 noise_dbm;
	bool valid;
};

struct wav500_sta_entry {
	bool used;
	bool authorized;
	u8 mac[ETH_ALEN] __aligned(2);
	u16 sid;
	u8 vap_id;
	s8 last_rssi;
	/* Per-station link liveness & traffic counters (maintained locklessly
	 * on the datapath; last_notify gates the low-ack notification cooldown).
	 */
	unsigned long connected_jiffies;
	unsigned long last_rx;
	unsigned long last_tx;
	unsigned long tx_no_rx_since;
	unsigned long last_notify;
	unsigned long last_poll_jiffies;
	atomic_t tx_pkts_since_rx;
	struct u64_stats_sync rx_syncp;
	struct u64_stats_sync tx_syncp;
	u64_stats_t rx_bytes;
	u64_stats_t tx_bytes;
	u32 rx_packets;
	u32 tx_packets;
	/* Hardware-offloaded (DC_MODE_0 + PAE) per-STA counters */
	atomic64_t pae_rx_bytes;
	atomic64_t pae_rx_pkts;
	atomic64_t pae_tx_bytes;
	atomic64_t pae_tx_pkts;
	/* Live firmware PHY & Link Adaptation telemetry (under sta_lock) */
	bool tx_rate_valid;
	u8 tx_mode;		/* 0=11a/g, 1=11b, 2=HT, 3=VHT */
	u8 tx_cbw;		/* 0=20, 1=40, 2=80 MHz */
	u8 tx_scp;		/* 0=LGI, 1=SGI */
	u8 tx_mcs;
	u8 tx_nss;
	bool rx_rate_valid;
	u8 rx_rate_type;	/* 0=100kbps legacy, 1=packed u16 rate_info */
	u16 rx_rate_raw;
	s8 signal_avg;
	u32 fw_cntrs[6];
};

/* Gated per-station link diagnostics (sta_link_debug=1): a small circular log
 * of recently received management frames, so the watchdog can dump what was on
 * the air around a station's death (ADDBA/DELBA churn, deauth, PS-Poll, etc.).
 * fc carries the full 802.11 frame-control word, including the PwrMgmt bit
 * (0x1000), so a station flipping power-save is visible.
 */
#define WAV500_MGMT_LOG_N	64
struct wav500_mgmt_evt {
	u64 jiffies;
	u16 fc;
	u8 cat;		/* action category (0 when not an action frame) */
	u8 act;		/* action code (ADDBA=0, DELBA=6) */
	u8 da[ETH_ALEN] __aligned(2);
	u8 sa[ETH_ALEN] __aligned(2);
	u8 vap;
};

struct thermal_zone_device;
struct thermal_cooling_device;
struct wav500_priv;

struct wav500_vif {
	struct wireless_dev wdev;
	struct net_device *ndev;
	struct wav500_priv *priv;
	u8 vap_id;
	bool vap_added;
	bool vap_activated;
	u16 activated_bcn_int;
	u16 activated_dtim;
	bool beacon_set;
	bool wmm_set;
	bool ap_started;
	void *beacon_buf;
	u8 *beacon_backup;
	dma_addr_t beacon_dma;
	size_t beacon_alloc_len;
	size_t beacon_head_len;
	size_t beacon_tail_len;
	/* Per-VAP pre/post-CSA beacon state */
	u8 *csa_prev_head;
	size_t csa_prev_head_len;
	u8 *csa_prev_tail;
	size_t csa_prev_tail_len;
	u8 *csa_after_head;
	size_t csa_after_head_len;
	u8 *csa_after_tail;
	size_t csa_after_tail_len;
	unsigned int csa_link_id;
	bool csa_pending;
	/* IEEE 802.11w BIP-CMAC-128 (IGTK key_idx 4..5) software signing */
	spinlock_t igtk_lock;
	u8 igtk[2][16];
	u64 igtk_ipn[2];
	bool igtk_valid[2];
	u8 igtk_active; /* 4 or 5, 0 if unset */
	bool key_valid[4]; /* installed group/WEP key slots 0..3 */
	/* Cached AP & group-key state for MAC_FATAL automatic recovery */
	u8 saved_ssid[IEEE80211_MAX_SSID_LEN];
	u8 saved_ssid_len;
	u8 key_data[4][32];
	u8 key_len[4];
	u32 key_cipher[4];
	u8 def_key_idx;
	bool def_key_valid;
	bool def_key_mcast;
};

struct wav500_chi {
	u32 ind_ring_off;
	u16 ind_ring_cnt;
	u16 ind_ring_idx;

	u32 req_ring_off;
	u16 req_ring_cnt;
	u16 req_ring_idx;

	u32 man_ind_bdr_off;
	u16 man_ind_bdr_cnt;

	u32 man_req_bdr_off;
	u16 man_req_bdr_cnt;

	/* Parsed CHI TLV extensions */
	u32 cal_off;
	u32 cal_size;
	u32 mips_ctrl_off;
	u32 nof_sta;
	u32 nof_vap;
	u16 stats_data_size;
	u16 stats_table_size;
	u16 stats_type_off[16];
	u8 stats_type_cnt;
};

#define WAV500_FW_STATS_CNTRS		6
#define WAV500_PHY_STATUS_BUF_SIZE	(128 * 8 + 12)
#define WAV500_MAX_RECOVERIES		5

struct wav500_fw_stats {
	struct mutex lock;
	void *db;
	dma_addr_t db_dma;
	size_t db_alloc_len;
	u16 db_size;
	void *phy_db;
	dma_addr_t phy_db_dma;
	size_t phy_db_alloc_len;
	bool ready;
	u8 rate_field_type;
	int la_cbw_off;
	int la_mode_off;
	int la_scp_off;
	int la_mcs_off;
	int la_nss_off;
	struct {
		bool valid;
		u16 off;
		u16 stride;
	} sta_cntrs[WAV500_FW_STATS_CNTRS];
	unsigned long last_poll_jiffies;
};

struct wav500_recovery_snap;

struct wav500_priv {
	struct pci_dev *pdev;
	struct wiphy *wiphy;
	struct net_device *napi_dev;
	struct wav500_vif *primary_vif;
	struct wav500_vif *vifs[WAV500_MAX_VAPS];
	struct mutex napi_lock;
	u8 open_vifs;
	void __iomem *bar0;
	phys_addr_t bar0_phys;
	resource_size_t bar0_len;
	u8 radio_idx;		/* 0 = 2.4GHz (domain 0), 1 = 5GHz (domain 1) */
	bool is_5ghz;
	bool dc_enabled;
	struct xrx500_dcdp_port *dcdp_port;
	u16 chip_id;
	u8 hw_type;
	u8 hw_rev;
	u16 xtal_val;
	u8 rssi_cal[128];
	u8 rssi_cal_len;
	u8 tpc_struct_size;
	u8 tpc_count;
	struct {
		u8 chan;
		u8 ant;
		u8 bw;
		u8 raw[20];
	} tpc_entries[48];
	u8 mac_addr[ETH_ALEN] __aligned(2);
	struct mutex fw_boot_lock;
	struct mutex cdev_lock;
	bool ipc_ready;
	bool fw_ready;
	bool fw_booted_once;
	bool sysfs_created;
	bool test_ap_active;
	int irq;
	bool irq_requested;
	bool pre_activated;
	bool hdk_configured;
	bool bf_configured;
	bool radio_tuned;
	bool txop_configured;
	bool calibrated;
	bool tpc_dirty;
	u8 cal_done_mask;
	void *cal_buf;
	dma_addr_t cal_dma;
	size_t cal_alloc_len;
	void *dp_rings_buf;
	dma_addr_t dp_rings_dma;
	size_t dp_rings_len;
	bool dp_inited;
	bool dp_irq_enabled;
	u32 cur_freq;
	u8 cur_width;
	u32 cur_cf1;
	/* Operating channel kept so a scan sweep can restore the AP width. */
	u32 op_freq;
	u8 op_width;
	u32 op_cf1;
	u16 beacon_interval;
	int cur_txpower_dbm;
	/* Channel Switch Announcement (CSA) state (ops->channel_switch). */
	struct wiphy_delayed_work csa_work;
	struct cfg80211_chan_def csa_chandef;
	struct net_device *csa_ndev;
	unsigned int csa_link_id;
	u8 csa_vap_id;
	u8 *csa_after_head;
	size_t csa_after_head_len;
	u8 *csa_after_tail;
	size_t csa_after_tail_len;
	bool csa_active;
	/* Radio is powered/activated by start_ap and cleared by stop_ap.
	 * A scan sweep only makes sense while the radio is on: the firmware
	 * does not complete UMI SET_CHAN when the radio is off, so scanning
	 * before bring-up or after stop_ap must not sweep.
	 */
	bool radio_on;
	bool radar_enabled;
	char reg_alpha2[2];
	enum nl80211_dfs_regions dfs_region;
	/* DFS CAC & radar event offload (processed outside ind_lock, under wiphy_lock) */
	struct wiphy_delayed_work cac_work;
	struct cfg80211_chan_def cac_chandef;
	struct net_device *cac_ndev;
	unsigned int cac_link_id;
	bool cac_active;
	u32 cac_gen;
	u32 chan_gen;
	struct work_struct radar_work;
	struct work_struct fatal_work;
	atomic_t recovery_count;
	u32 recovery_attempts;
	unsigned long last_recovery_jiffies;
	struct wav500_recovery_snap *recovery_snap;
	bool recovering;
	struct wav500_fw_stats fw_stats;
	bool radar_pending;
	bool radar_was_cac;
	bool radar_is_radar;
	u32 radar_cac_gen;
	u32 radar_chan_gen;
	struct net_device *radar_cac_ndev;
	unsigned int radar_cac_link_id;
	struct cfg80211_chan_def radar_chandef;
	/* cfg80211 scan: FW SET_CHAN sweep, results routed via inform_bss. */
	struct cfg80211_scan_request *scan_req;
	struct wiphy_delayed_work scan_work;
	bool scanning;
	bool scan_offchan;
	bool scan_aborted;
	atomic_t reg_tpc_pending;
	u32 scan_chan_idx;
	u32 scan_inform_count;
	struct wav500_chan_survey survey[WAV500_MAX_SURVEY_CHANS];
	/* CoC (Code of Conduct) dynamic antenna power-save (4x4 <-> 1x1) */
	struct wiphy_delayed_work coc_work;
	bool coc_enabled;
	u8 cur_tx_ant;
	u8 cur_rx_ant;
	u32 coc_last_pkts;
	u32 coc_last_pps;
	bool coc_last_dc;
	u8 coc_idle_ticks;
	/* On-chip thermal zone + TX power backoff cooling device + hwmon */
	struct device *hwmon_dev;
	struct thermal_zone_device *tzd;
	struct thermal_cooling_device *cdev;
	u8 tx_power_offset;

	struct wav500_dp_ring tx_ring;
	struct wav500_dp_ring rx_ring;
	struct wav500_dp_ring bss_tx_ring;
	struct wav500_dp_ring bss_rx_ring;
	spinlock_t dp_lock;
	spinlock_t tx_lock;
	struct napi_struct napi;
	u32 rx_mgmt_count;
	u32 tx_mgmt_count;
	u32 rx_data_count;
	u32 tx_data_count;
	u32 tx_done_count;
	atomic64_t dc_pae_rx_pkts;
	spinlock_t sta_lock;
	struct wav500_sta_entry stas[WAV500_MAX_STAS];
	s8 sta_by_sid[WAV500_MAX_SID];
	struct timer_list sta_link_timer;
	bool sta_link_timer_on;
	struct work_struct link_wd_work;
	bool link_wd_work_on;
	struct {
		u8 mac[ETH_ALEN] __aligned(2);
		u8 vap_id;
		u16 sid;
		unsigned long last_tx;
		unsigned long last_rx;
		unsigned long last_notify;
		unsigned long tx_no_rx_since;
		u32 tx_pkts_since_rx;
	} link_wd_cand[WAV500_MAX_STAS];
	int link_wd_cand_cnt;
	u8 napi_empty_polls;
	/* Gated diagnostics state (only touched when sta_link_debug=1). */
	struct wav500_mgmt_evt mgmt_log[WAV500_MGMT_LOG_N];
	u32 mgmt_log_head;
	spinlock_t mgmt_log_lock;
	u64 mgmt_cookie;
	u32 irq_count;
	u32 chi_magic_seen;
	u32 chi_base[WAV500_CHI_BASE_SIZE / 4];

	struct wav500_chi chi;
	spinlock_t ring_lock;
	spinlock_t ind_lock;
	spinlock_t irq_mask_lock; /* leaf lock serializing dp_irq_enabled & WAV500_IRQ_MASK */
	struct mutex man_lock;
	struct completion man_cfm;
	bool man_pending;
	bool removing;
	u16 man_pending_idx;
	u16 man_pending_msg_id;
	u16 man_next_slot;
#define WAV500_MAN_REQ_MAX_SLOTS 1024
#define WAV500_MAN_SLOT_MAX_INFLIGHT 4
#define WAV500_MAN_SLOT_QUARANTINE_MS 30000U
	DECLARE_BITMAP(man_slot_busy, WAV500_MAN_REQ_MAX_SLOTS);
	u16 man_slot_inflight[WAV500_MAN_REQ_MAX_SLOTS];
	u16 man_slot_msg_ids[WAV500_MAN_REQ_MAX_SLOTS][WAV500_MAN_SLOT_MAX_INFLIGHT];
	unsigned long man_slot_quarantine_until[WAV500_MAN_REQ_MAX_SLOTS];
	int man_err;
	u8 man_req_aligned_buf[WAV500_MAN_REQ_PAYLOAD_MAX];
	u8 man_cfm_buf[WAV500_MAN_REQ_PAYLOAD_MAX];
	u32 man_cfm_count;
	u32 man_ind_count;
};

static inline u32 wav500_r32(struct wav500_priv *priv, u32 reg)
{
	return readl(priv->bar0 + reg);
}

static inline void wav500_w32(struct wav500_priv *priv, u32 reg, u32 val)
{
	writel(val, priv->bar0 + reg);
}

static inline struct xrx500_dcdp_port *
wav500_dc_port(const struct wav500_priv *priv)
{
	struct xrx500_dcdp_port *port = READ_ONCE(priv->dcdp_port);

	if (port && READ_ONCE(port->active))
		return port;
	return NULL;
}

static inline bool wav500_dc_active(const struct wav500_priv *priv)
{
	return wav500_dc_port(priv) != NULL;
}

static inline u32 wav500_dp_irq_bits(const struct wav500_priv *priv)
{
	return priv->dc_enabled ? 0x0cU : 0x0fU;
}

/* wav500_ipc.c */
int wav500_chi_parse(struct wav500_priv *priv);
void wav500_ipc_poll_rx(struct wav500_priv *priv);
int wav500_ipc_send_man_req(struct wav500_priv *priv, u16 msg_id, u8 vap_idx,
			    const void *req, size_t req_len,
			    void *rsp, size_t rsp_len, unsigned int timeout_ms);
int wav500_umi_get_mib(struct wav500_priv *priv, u16 mib_id,
		       u16 *status_out, u8 *val_out, size_t val_len);
int wav500_load_progmodel(struct wav500_priv *priv, const char *filename);
int wav500_load_cal(struct wav500_priv *priv);
int wav500_umi_send_rssi_cal(struct wav500_priv *priv);
int wav500_load_psdb(struct wav500_priv *priv);
int wav500_umi_data_path_init(struct wav500_priv *priv);
int wav500_umi_hw_dep_cfg(struct wav500_priv *priv, u32 xtal_val);
int wav500_umi_pre_activate(struct wav500_priv *priv);
int wav500_umi_hdk_config(struct wav500_priv *priv, u8 ch_mode,
			  u32 offline_mask, u32 online_mask);
int wav500_umi_set_radio_mode(struct wav500_priv *priv, bool enable);
int wav500_umi_vap_db_op(struct wav500_priv *priv, u8 vap_id, bool add);
int wav500_umi_stop_vap_traffic(struct wav500_priv *priv, u8 vap_id);
int wav500_umi_remove_vap(struct wav500_priv *priv, u8 vap_id);
int wav500_umi_teardown_vap(struct wav500_priv *priv, u8 vap_id);
int wav500_umi_enable_radar(struct wav500_priv *priv, bool enable);
int wav500_umi_set_chan(struct wav500_priv *priv, u32 freq, u8 width,
			u32 center_freq);
int wav500_umi_activate_ap(struct wav500_priv *priv, u8 vap_id,
			   const u8 *bssid, const u8 *ssid, size_t ssid_len,
			   u16 beacon_int, u16 dtim_period);
int wav500_umi_set_bss(struct wav500_priv *priv, u8 vap_id);
int wav500_umi_set_tpc_default(struct wav500_priv *priv);
int wav500_umi_set_beacon(struct wav500_priv *priv, u8 vap_id,
			  const u8 *head, size_t head_len,
			  const u8 *tail, size_t tail_len);
int wav500_umi_calibrate(struct wav500_priv *priv, u8 ch, u8 width);
int wav500_umi_calibrate_all(struct wav500_priv *priv);
int wav500_umi_set_bf_mode(struct wav500_priv *priv, u8 bf_mode);
int wav500_umi_set_max_mpdu_len(struct wav500_priv *priv, u32 max_len);
int wav500_umi_set_slow_probing_mask(struct wav500_priv *priv, u8 mask);
int wav500_umi_set_radar_rssi_th(struct wav500_priv *priv, s32 rssi_dbm);
int wav500_umi_set_txop_config(struct wav500_priv *priv, u32 sta_id, u32 mode);
int wav500_umi_apply_radio_tuning(struct wav500_priv *priv);
int wav500_umi_set_antennas(struct wav500_priv *priv, u8 tx_mask, u8 rx_mask);
int wav500_umi_get_temperature(struct wav500_priv *priv, s32 temps[3]);
void wav500_coc_start(struct wav500_priv *priv);
void wav500_coc_stop(struct wav500_priv *priv);
int wav500_coc_set_enabled(struct wav500_priv *priv, bool enable);
int wav500_umi_set_tx_power_offset(struct wav500_priv *priv, u8 offset);
int wav500_umi_set_tpc_config(struct wav500_priv *priv, int max_pwr_dbm);
int wav500_umi_set_tpc_gen5(struct wav500_priv *priv, u8 target_ch);
int wav500_umi_set_wmm_default(struct wav500_priv *priv, u8 vap_id);
int wav500_umi_request_sid(struct wav500_priv *priv, const u8 *mac, u16 *sid_out);
int wav500_umi_remove_sid(struct wav500_priv *priv, u16 sid);
int wav500_umi_stop_sid(struct wav500_priv *priv, u16 sid);
int wav500_umi_add_sta(struct wav500_priv *priv, u8 vap_id, u16 sid,
		       const u8 *mac, struct station_parameters *params);
int wav500_umi_poll_client(struct wav500_priv *priv, u8 vap_id, u16 sid,
			   u8 *alive_out);
int wav500_umi_remove_sta(struct wav500_priv *priv, u16 sid);
int wav500_umi_set_key(struct wav500_priv *priv, u8 vap_id, u16 sid,
		       u8 key_idx, bool pairwise, struct key_params *params);
int wav500_umi_set_default_key(struct wav500_priv *priv, u8 vap_id, u16 sid,
			       bool is_group, u8 key_idx);
int wav500_start_test_ap(struct wav500_priv *priv, int mode);
int wav500_stats_init(struct wav500_priv *priv);
void wav500_stats_cleanup(struct wav500_priv *priv);
void wav500_stats_poll(struct wav500_priv *priv);
ssize_t wav500_stats_dump(struct wav500_priv *priv, char *buf, size_t len);

/* wav500_pci.c */
int wav500_boot_fw(struct wav500_priv *priv);
int wav500_reboot_firmware_locked(struct wav500_priv *priv);
void wav500_put_cpus_to_reset(struct wav500_priv *priv);
void wav500_trigger_recovery(struct wav500_priv *priv, const char *reason);

/* wav500_dma.c */
int wav500_dma_init_rings(struct wav500_priv *priv);
void wav500_dcdp_bind_vif(struct wav500_vif *vif);
void wav500_dcdp_unbind_vif(struct wav500_vif *vif);
void wav500_dcdp_teardown(struct wav500_priv *priv);
void wav500_dma_start_watchdog(struct wav500_priv *priv);
void wav500_dma_stop_watchdog(struct wav500_priv *priv);
void wav500_dma_quiesce(struct wav500_priv *priv);
void wav500_dma_cleanup_rings(struct wav500_priv *priv);
void wav500_dma_enable_irqs(struct wav500_priv *priv);
int wav500_napi_poll(struct napi_struct *napi, int budget);
int wav500_dma_tx_mgmt(struct wav500_priv *priv, u8 vap_id,
		       const u8 *buf, size_t len, u64 cookie);
int wav500_dma_tx_eapol(struct wav500_priv *priv, u8 vap_id,
			const u8 *buf, size_t len);
int wav500_dma_tx_data(struct wav500_priv *priv, u8 vap_id,
		       struct sk_buff *skb, bool xmit_more);
void wav500_dma_tx_flush_db(struct wav500_priv *priv);
int wav500_sta_find_sid(struct wav500_priv *priv, u8 vap_id, const u8 *mac, u16 *sid_out);
int wav500_sta_find_tx(struct wav500_priv *priv, u8 vap_id, const u8 *mac,
		       u16 *sid_out, bool *auth_out);
int wav500_sta_register(struct wav500_priv *priv, const u8 *mac, u16 sid,
			u8 vap_id, bool authorized);
int wav500_sta_set_authorized(struct wav500_priv *priv, u8 vap_id,
			      const u8 *mac, bool authorized);
void wav500_sta_unregister(struct wav500_priv *priv, u8 vap_id, const u8 *mac);
void wav500_sta_deauth_all_atomic(struct wav500_priv *priv);
void wav500_sta_clear_all_atomic(struct wav500_priv *priv);
int wav500_sta_snapshot_vap(struct wav500_priv *priv, u8 vap_id,
			    u8 (*macs)[ETH_ALEN], u16 *sids, int max_count);
int wav500_sta_fill_sinfo(struct wav500_priv *priv, u8 vap_id, const u8 *mac,
			  struct station_info *sinfo);
int wav500_sta_dump_idx(struct wav500_priv *priv, u8 vap_id, int idx,
			u8 *mac_out, struct station_info *sinfo);

/* wav500_cfg.c */
extern const struct cfg80211_ops wav500_cfg80211_ops;
int wav500_cfg_init_wiphy(struct wav500_priv *priv);
int wav500_cfg_register_primary_vif(struct wav500_priv *priv);
void wav500_cfg_unregister_primary_vif(struct wav500_priv *priv);
void wav500_radar_work(struct work_struct *w);
void wav500_fatal_work(struct work_struct *w);
void wav500_recovery_snap_free(struct wav500_priv *priv);
void wav500_survey_record_rx(struct wav500_priv *priv, u32 freq, int rssi_dbm);
bool wav500_any_ap_started(struct wav500_priv *priv);

#endif /* _WAV500_H_ */
