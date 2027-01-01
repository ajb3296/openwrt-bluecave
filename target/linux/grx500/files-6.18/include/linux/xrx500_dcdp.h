/* SPDX-License-Identifier: GPL-2.0-only */
/*
 * GRX500 DirectConnect (DC_MODE_0) 3-ring bridge API for WAV500 (Gen5b).
 *
 * Radio 0 (5 GHz, EP 8): CBM DQM port 4,  TMU q32, DMA1TX ch 7, UMT0
 * Radio 1 (2.4 GHz, EP 9): CBM DQM port 24, TMU q38, DMA1TX ch 8, UMT1
 */
#ifndef _LINUX_XRX500_DCDP_H
#define _LINUX_XRX500_DCDP_H

#include <linux/atomic.h>
#include <linux/netdevice.h>
#include <linux/types.h>

struct sk_buff;

#define XRX500_DCDP_EP_WLAN0		8
#define XRX500_DCDP_EP_WLAN1		9
#define XRX500_DCDP_MAX_RADIOS		2
#define XRX500_DCDP_MAX_NETDEVS		4

#define XRX500_DCDP_RING_DESC_SIZE	16U
#define XRX500_DCDP_TXOUT_DESC_SIZE	4U
#define XRX500_DCDP_DEFAULT_UMT_US	200U

typedef int (*xrx500_dcdp_get_subif_fn)(struct net_device *dev, const u8 *mac,
					u16 *subif_id, bool is_rx);
typedef void (*xrx500_dcdp_stats_fn)(struct net_device *dev, u16 subif_id,
				     bool is_tx, bool update_netdev,
				     u64 pkts, u64 bytes);

struct xrx500_dcdp_ring {
	void __iomem *virt;
	dma_addr_t dma;
	phys_addr_t phys;
	u32 entries;
	u32 entry_size;
};

struct xrx500_dcdp_netdev {
	struct net_device *ndev;
	xrx500_dcdp_get_subif_fn get_subif;
	xrx500_dcdp_stats_fn account_stats;
};

struct xrx500_dcdp_port {
	u32 ep_id;
	u32 cbm_pid;
	u32 tmu_port;
	u32 tmu_queue;
	u32 umt_id;
	u32 dma_ctrl_id;
	u32 dma_cid;
	u32 dma_ch;
	bool dma_ch_open;
	struct xrx500_dcdp_ring tx_in;	/* soc2dev: CBM DQM desc0 (32 x 16B) */
	struct xrx500_dcdp_ring tx_out;	/* soc2dev_ret: CBM DQM ptr_rtn (32 x 4B) */
	struct xrx500_dcdp_ring rx_out;	/* dev2soc: DMA1TX ring (N x 16B) */
	struct net_device *dev;
	struct xrx500_dcdp_netdev netdevs[XRX500_DCDP_MAX_NETDEVS];
	atomic64_t tx_pkts;
	atomic64_t tx_drops;
	atomic64_t rx_slow_pkts;
	bool active;
	bool unregistering;
	bool dma_stuck;
};

int xrx500_dcdp_register_radio(u32 ep_id, struct net_device *dev,
			       u32 umt_dst_phys, u32 rx_ring_entries,
			       struct xrx500_dcdp_port **out_port);
void xrx500_dcdp_unregister_radio(struct xrx500_dcdp_port *port);
int xrx500_dcdp_reset_port(struct xrx500_dcdp_port *port);
int xrx500_dcdp_bind_netdev(struct xrx500_dcdp_port *port,
			    struct net_device *ndev,
			    xrx500_dcdp_get_subif_fn get_subif,
			    xrx500_dcdp_stats_fn account_stats);
void xrx500_dcdp_unbind_netdev(struct net_device *ndev);
int xrx500_dcdp_setup_tc(enum tc_setup_type type, void *type_data);
int xrx500_dcdp_xmit(struct xrx500_dcdp_port *port, u16 subif_id,
		     struct sk_buff *skb);
void xrx500_dcdp_sta_authorized(struct xrx500_dcdp_port *port,
				struct net_device *ndev, const u8 *mac,
				u16 subif_id);
void xrx500_dcdp_flush_subif(struct xrx500_dcdp_port *port, u16 subif_id);
u32 xrx500_dcdp_get_hw_tx_pkts(struct xrx500_dcdp_port *port);
void xrx500_dcdp_debug_info(struct xrx500_dcdp_port *port, u64 out[16]);

#endif /* _LINUX_XRX500_DCDP_H */
