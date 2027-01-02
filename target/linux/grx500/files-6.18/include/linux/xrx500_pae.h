/* SPDX-License-Identifier: GPL-2.0-only */
/*
 * Shared wired hardware flow offload interface between the xRX500 CBM conduit
 * driver (built-in) and the GSWIP-R PAE engine (in lantiq_gswip_xrx500).
 */
#ifndef _LINUX_XRX500_PAE_H
#define _LINUX_XRX500_PAE_H

#include <linux/if_ether.h>
#include <linux/types.h>

struct module;

enum xrx500_pae_nat_mode {
	XRX500_PAE_MODE_ROUTING = 1,
	XRX500_PAE_MODE_NAT     = 2,
	XRX500_PAE_MODE_NAPT    = 3,
};

struct xrx500_pae_flow {
	/* Match 5-tuple (host byte order for ports, IPv4, and IPv6 u16[8]) */
	bool is_ipv6;
	u8 l4proto; /* IPPROTO_TCP or IPPROTO_UDP */
	union {
		u32 ip4;
		u16 ip6[8];
	} src_ip, dst_ip;
	u16 src_port;
	u16 dst_port;

	/* Forwarding & rewrite action */
	u16 dst_port_map; /* GSWIP-R port bitmask: BIT(15)=WAN, BIT(2..5)=LAN, BIT(8..9)=WLAN */
	u16 dst_subif_id; /* 13-bit DstSubIfId for WLAN DCDP ((vap_id << 8) | sid); 0 for wired */
	u8 nat_mode;      /* enum xrx500_pae_nat_mode */
	bool upstream;    /* true: SNAT/LAN->WAN; false: DNAT/WAN->LAN */
	u32 nat_ip4;      /* host byte order (valid when !is_ipv6 && nat_mode >= NAT) */
	u16 nat_port;     /* host byte order (valid when nat_mode == NAPT) */
	u8 src_mac[ETH_ALEN];
	u8 dst_mac[ETH_ALEN];
	u16 mtu;
	bool pppoe_en;    /* true: push PPPoE on upstream, strip PPPoE on downstream */
	u16 pppoe_sid;    /* host byte order PPPoE session ID */
	bool vlan_pop;    /* true: strip ingress 802.1Q VLAN tag on egress */
	bool vlan_push;   /* true: insert/replace 802.1Q CTAG with out_vlan_id */
	u16 out_vlan_id;  /* 12-bit egress 802.1Q VID (1..4094) when vlan_push */
};

struct xrx500_pae_stats {
	u64 bytes;
	bool hit;
};

struct xrx500_pae_ops {
	struct module *owner;
	int (*flow_add)(void *ctx, const struct xrx500_pae_flow *flow,
			u16 *out_idx);
	int (*flow_del)(void *ctx, u16 idx);
	int (*flow_stats)(void *ctx, u16 idx, struct xrx500_pae_stats *stats);
	int (*mac_add)(void *ctx, const u8 *mac, u8 ep_id, u16 subif_id);
	int (*mac_del)(void *ctx, const u8 *mac);
};

int xrx500_cbm_register_pae_ops(const struct xrx500_pae_ops *ops, void *ctx);
void xrx500_cbm_unregister_pae_ops(void *ctx);

#endif /* _LINUX_XRX500_PAE_H */
