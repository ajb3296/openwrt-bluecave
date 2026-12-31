/* SPDX-License-Identifier: GPL-2.0-only */
/*
 * Hardware flow offload (TC_SETUP_FT) glue for xrx500-cbm.
 *
 * Bridges Linux nf_flow_table hardware offload callbacks (forwarded from
 * GSWIP DSA user ports lan1..4/wan and DirectConnect DC_MODE_0 WLAN VAPs
 * via TC_SETUP_FT) into the GSWIP-R PAE engine registered by
 * lantiq_gswip_xrx500.
 *
 * Interfaces that are neither wired DSA user ports nor active DCDP WLAN
 * VAPs are rejected silently with -EOPNOTSUPP so they remain cleanly on
 * software flow offload.
 */
#ifndef __XRX500_CBM_PAE_H
#define __XRX500_CBM_PAE_H

#include <linux/if_arp.h>
#include <linux/inetdevice.h>
#include <linux/ip.h>
#include <linux/ipv6.h>
#include <linux/math64.h>
#include <linux/module.h>
#include <linux/rhashtable.h>
#include <linux/tc_act/tc_csum.h>
#include <linux/xrx500_dcdp.h>
#include <linux/xrx500_pae.h>
#include <net/arp.h>
#include <net/dsa.h>
#include <net/flow_offload.h>
#if IS_ENABLED(CONFIG_IPV6)
#include <net/ndisc.h>
#endif
#include <net/pkt_cls.h>

/* Implemented in xrx500_cbm_dcdp.h (included later in xrx500-cbm.c) */
static int xrx500_dcdp_resolve_subif(struct net_device *ndev, const u8 *mac,
				     u8 *out_ep, u16 *out_subif);
static void xrx500_dcdp_account_stats(u8 ep_id, u16 subif_id, bool is_tx,
				      bool update_netdev, u64 pkts, u64 bytes);

struct xrx500_pae_ip_key {
	u32 addr[4];
	u8 is_ipv6;
};

struct xrx500_pae_ft_entry {
	unsigned long cookie;
	struct flow_block *block;
	struct rhash_head node;
	struct list_head flush_list;
	struct rcu_head rcu;
	struct xrx500_pae_ip_key in_ip;
	struct xrx500_pae_ip_key out_ip;
	u16 hw_idx;
	u16 in_subif;
	u16 out_subif;
	u16 pppoe_sid;
	u8 in_ep;
	u8 out_ep;
	bool in_is_wlan;
	bool out_is_wlan;
	bool in_subif_valid;
	bool pppoe_en;
	struct xrx500_pae_ip_key wan_ip;
};

static const struct rhashtable_params xrx500_pae_ht_params = {
	.head_offset = offsetof(struct xrx500_pae_ft_entry, node),
	.key_offset  = offsetof(struct xrx500_pae_ft_entry, cookie),
	.key_len     = sizeof(unsigned long),
	.automatic_shrinking = true,
};

static DEFINE_MUTEX(xrx500_pae_lock);
static const struct xrx500_pae_ops *xrx500_pae_ops;
static void *xrx500_pae_ctx;
static struct rhashtable xrx500_pae_ft;
static bool xrx500_pae_ft_ready;

static LIST_HEAD(xrx500_cbm_ft_block_list);
static int xrx500_cbm_ft_cb_ident;

/* Bound conduits populated by xrx500_cbm_probe */
static struct xrx500_cbm *xrx500_cbm_lan_priv;
static struct xrx500_cbm *xrx500_cbm_wan_priv;

static void xrx500_pae_ft_flush_block_locked(struct flow_block *block,
					     bool call_hw)
{
	struct xrx500_pae_ft_entry *entry, *tmp;
	struct rhashtable_iter iter;
	LIST_HEAD(doomed);

	if (!xrx500_pae_ft_ready)
		return;

	/*
	 * rhashtable_walk_start() holds rcu_read_lock(), so collect matching
	 * entries onto a local list first and invoke sleepable flow_del()
	 * only after leaving the RCU read-side critical section.
	 */
	rhashtable_walk_enter(&xrx500_pae_ft, &iter);
	rhashtable_walk_start(&iter);
	while ((entry = rhashtable_walk_next(&iter)) != NULL) {
		if (IS_ERR(entry)) {
			if (PTR_ERR(entry) != -EAGAIN)
				break;
			continue;
		}
		if (block && entry->block != block)
			continue;
		if (rhashtable_remove_fast(&xrx500_pae_ft, &entry->node,
					   xrx500_pae_ht_params) == 0)
			list_add_tail(&entry->flush_list, &doomed);
	}
	rhashtable_walk_stop(&iter);
	rhashtable_walk_exit(&iter);

	list_for_each_entry_safe(entry, tmp, &doomed, flush_list) {
		list_del(&entry->flush_list);
		if (call_hw && xrx500_pae_ops && xrx500_pae_ops->flow_del)
			xrx500_pae_ops->flow_del(xrx500_pae_ctx, entry->hw_idx);
		kfree_rcu(entry, rcu);
	}
}

static void xrx500_pae_ft_flush_locked(void)
{
	xrx500_pae_ft_flush_block_locked(NULL, true);
}

static bool xrx500_pae_ip_key_equal(const struct xrx500_pae_ip_key *a,
				    const struct xrx500_pae_ip_key *b)
{
	if (a->is_ipv6 != b->is_ipv6)
		return false;
	if (!a->is_ipv6)
		return a->addr[0] == b->addr[0];
	return memcmp(a->addr, b->addr, sizeof(a->addr)) == 0;
}

static bool xrx500_pae_ip_set_contains(const struct xrx500_pae_ip_key *set,
				       unsigned int cnt,
				       const struct xrx500_pae_ip_key *key)
{
	unsigned int i;

	for (i = 0; i < cnt; i++) {
		if (xrx500_pae_ip_key_equal(&set[i], key))
			return true;
	}
	return false;
}

static void xrx500_pae_ip_set_add(struct xrx500_pae_ip_key *set,
				  unsigned int *cnt, unsigned int cap,
				  bool *overflow,
				  const struct xrx500_pae_ip_key *key)
{
	if (xrx500_pae_ip_set_contains(set, *cnt, key))
		return;
	if (*cnt >= cap) {
		if (overflow)
			*overflow = true;
		return;
	}
	set[(*cnt)++] = *key;
}

static void xrx500_pae_ft_flush_ep_subif(u8 ep_id, u16 subif_id, bool all_ep)
{
	struct xrx500_pae_ft_entry *entry, *tmp;
	struct rhashtable_iter iter;
	struct xrx500_pae_ip_key victim_ips[8];
	struct xrx500_pae_ip_key survivor_ips[24];
	unsigned int victim_cnt = 0, survivor_cnt = 0;
	bool victim_overflow = false;
	LIST_HEAD(doomed);
	bool call_hw;

	mutex_lock(&xrx500_pae_lock);
	if (!xrx500_pae_ft_ready) {
		mutex_unlock(&xrx500_pae_lock);
		return;
	}

	if (all_ep) {
		rhashtable_walk_enter(&xrx500_pae_ft, &iter);
		rhashtable_walk_start(&iter);
		while ((entry = rhashtable_walk_next(&iter)) != NULL) {
			if (IS_ERR(entry)) {
				if (PTR_ERR(entry) != -EAGAIN)
					break;
				continue;
			}
			if (entry->out_ep != ep_id && entry->in_ep != ep_id)
				continue;
			if (rhashtable_remove_fast(&xrx500_pae_ft, &entry->node,
						   xrx500_pae_ht_params) == 0)
				list_add_tail(&entry->flush_list, &doomed);
		}
		rhashtable_walk_stop(&iter);
		rhashtable_walk_exit(&iter);
	} else {
		/*
		 * Pass 1: remove downstream entries (out_ep == ep_id &&
		 * out_subif == subif_id) and record victim vs surviving STA
		 * IP addresses on this radio so Pass 2 only flushes upstream
		 * flows belonging to the disconnected STA (preserving other
		 * active STAs on the same radio).
		 */
		rhashtable_walk_enter(&xrx500_pae_ft, &iter);
		rhashtable_walk_start(&iter);
		while ((entry = rhashtable_walk_next(&iter)) != NULL) {
			if (IS_ERR(entry)) {
				if (PTR_ERR(entry) != -EAGAIN)
					break;
				continue;
			}
			if (entry->out_ep != ep_id || !entry->out_is_wlan)
				continue;
			if (entry->out_subif == subif_id) {
				xrx500_pae_ip_set_add(victim_ips, &victim_cnt,
						      ARRAY_SIZE(victim_ips),
						      &victim_overflow,
						      &entry->out_ip);
				if (rhashtable_remove_fast(&xrx500_pae_ft,
							   &entry->node,
							   xrx500_pae_ht_params) == 0)
					list_add_tail(&entry->flush_list,
						      &doomed);
			} else {
				xrx500_pae_ip_set_add(survivor_ips,
						      &survivor_cnt,
						      ARRAY_SIZE(survivor_ips),
						      NULL,
						      &entry->out_ip);
			}
		}
		rhashtable_walk_stop(&iter);
		rhashtable_walk_exit(&iter);

		/*
		 * Pass 2: remove upstream entries (in_ep == ep_id) that belong
		 * to the disconnected STA. Any entry whose STA IP matches a
		 * victim IP, or is not provably owned by a surviving STA, is
		 * removed so unidirectional/overflow cases never leak a stale
		 * flow, while active other STAs keep their offloaded flows.
		 */
		rhashtable_walk_enter(&xrx500_pae_ft, &iter);
		rhashtable_walk_start(&iter);
		while ((entry = rhashtable_walk_next(&iter)) != NULL) {
			bool in_victim, in_survivor;

			if (IS_ERR(entry)) {
				if (PTR_ERR(entry) != -EAGAIN)
					break;
				continue;
			}
			if (entry->in_ep != ep_id || !entry->in_is_wlan)
				continue;
			if (entry->in_subif_valid) {
				if (entry->in_subif != subif_id)
					continue;
			} else {
				in_victim = xrx500_pae_ip_set_contains(victim_ips,
								       victim_cnt,
								       &entry->in_ip);
				in_survivor = xrx500_pae_ip_set_contains(survivor_ips,
									 survivor_cnt,
									 &entry->in_ip);
				if (!victim_overflow && !in_victim && in_survivor)
					continue;
			}
			if (rhashtable_remove_fast(&xrx500_pae_ft, &entry->node,
						   xrx500_pae_ht_params) == 0)
				list_add_tail(&entry->flush_list, &doomed);
		}
		rhashtable_walk_stop(&iter);
		rhashtable_walk_exit(&iter);
	}

	call_hw = xrx500_pae_ops && xrx500_pae_ops->flow_del &&
		  try_module_get(xrx500_pae_ops->owner);
	list_for_each_entry_safe(entry, tmp, &doomed, flush_list) {
		list_del(&entry->flush_list);
		if (call_hw)
			xrx500_pae_ops->flow_del(xrx500_pae_ctx, entry->hw_idx);
		kfree_rcu(entry, rcu);
	}
	if (call_hw)
		module_put(xrx500_pae_ops->owner);
	mutex_unlock(&xrx500_pae_lock);
}

int xrx500_cbm_register_pae_ops(const struct xrx500_pae_ops *ops, void *ctx)
{
	int err = 0;

	if (!ops || !ops->flow_add || !ops->flow_del || !ops->flow_stats)
		return -EINVAL;

	mutex_lock(&xrx500_pae_lock);
	if (xrx500_pae_ops) {
		mutex_unlock(&xrx500_pae_lock);
		return -EBUSY;
	}
	if (!xrx500_pae_ft_ready) {
		err = rhashtable_init(&xrx500_pae_ft, &xrx500_pae_ht_params);
		if (err) {
			mutex_unlock(&xrx500_pae_lock);
			return err;
		}
		xrx500_pae_ft_ready = true;
	}
	xrx500_pae_ops = ops;
	xrx500_pae_ctx = ctx;
	mutex_unlock(&xrx500_pae_lock);
	return 0;
}
EXPORT_SYMBOL_GPL(xrx500_cbm_register_pae_ops);

void xrx500_cbm_unregister_pae_ops(void *ctx)
{
	mutex_lock(&xrx500_pae_lock);
	if (xrx500_pae_ctx == ctx) {
		xrx500_pae_ft_flush_locked();
		if (xrx500_pae_ft_ready) {
			rhashtable_destroy(&xrx500_pae_ft);
			xrx500_pae_ft_ready = false;
		}
		xrx500_pae_ops = NULL;
		xrx500_pae_ctx = NULL;
	}
	mutex_unlock(&xrx500_pae_lock);
}
EXPORT_SYMBOL_GPL(xrx500_cbm_unregister_pae_ops);

static int xrx500_pae_resolve_port(struct net_device *dev, const u8 *dst_mac,
				   bool *is_wan, bool *is_wlan, u8 *port,
				   u16 *out_subif)
{
	int dret;

	if (is_wlan)
		*is_wlan = false;
	if (out_subif)
		*out_subif = 0;

	if (!dev)
		return -EOPNOTSUPP;

	dret = xrx500_dcdp_resolve_subif(dev, dst_mac, port, out_subif);
	if (dret != -ENOENT) {
		if (dret)
			return dret;
		*is_wan = false;
		if (is_wlan)
			*is_wlan = true;
		return 0;
	}

#if IS_ENABLED(CONFIG_NET_DSA)
	{
		struct xrx500_cbm *lan = READ_ONCE(xrx500_cbm_lan_priv);
		struct xrx500_cbm *wan = READ_ONCE(xrx500_cbm_wan_priv);
		struct net_device *conduit;
		struct dsa_port *dp;

		dp = dsa_port_from_netdev(dev);
		if (IS_ERR(dp))
			return -EOPNOTSUPP;

		conduit = dsa_port_to_conduit(dp);
		if (lan && conduit == lan->ndev && dp->index >= 2 && dp->index <= 5) {
			*is_wan = false;
			*port = dp->index;
			return 0;
		}
		if (wan && conduit == wan->ndev && dp->index == 15) {
			*is_wan = true;
			*port = 15;
			return 0;
		}
	}
#endif
	return -EOPNOTSUPP;
}

/*
 * Endian-safe decode of Ethernet MAC mangles produced by
 * net/netfilter/nf_flow_table_offload.c (flow_offload_eth_src / eth_dst):
 *   offset 0, mask 0:          h_dest[0..3] in raw bytes of &val
 *   offset 4, mask ~0x0000ffff: h_dest[4..5] via u16 val16 = (u16)val
 *   offset 4, mask ~0xffff0000: h_source[0..1] via u16 val16 = (u16)(val >> 16)
 *   offset 8, mask 0:          h_source[2..5] in raw bytes of &val
 */
static int xrx500_pae_mangle_eth(const struct flow_action_entry *act,
				 u8 src_mac[ETH_ALEN], u8 dst_mac[ETH_ALEN])
{
	u32 off = act->mangle.offset;
	u32 mask = act->mangle.mask;
	u32 val = act->mangle.val;

	if (off == 0 && mask == 0) {
		memcpy(dst_mac, &val, 4);
		return 0;
	}
	if (off == 4 && mask == ~0x0000ffffU) {
		u16 v16 = (u16)val;

		memcpy(dst_mac + 4, &v16, 2);
		return 0;
	}
	if (off == 4 && mask == ~0xffff0000U) {
		u16 v16 = (u16)(val >> 16);

		memcpy(src_mac, &v16, 2);
		return 0;
	}
	if (off == 8 && mask == 0) {
		memcpy(src_mac + 2, &val, 4);
		return 0;
	}
	return -EOPNOTSUPP;
}

struct xrx500_pae_block_ctx {
	struct flow_block *block;
	struct net *net;
};

static bool xrx500_pae_resolve_in_wlan_subif(struct net_device *idev,
					     const struct xrx500_pae_flow *pf,
					     u8 in_port,
					     const struct xrx500_pae_ip_key *in_ip,
					     u16 *out_subif)
{
	struct net_device *lookup_dev;
	struct neighbour *n = NULL;
	u8 ha[ETH_ALEN];
	bool have_ha = false;

	rcu_read_lock();
	lookup_dev = netdev_master_upper_dev_get_rcu(idev);
	if (!lookup_dev)
		lookup_dev = idev;
	if (!pf->is_ipv6) {
		__be32 ip4 = htonl(pf->src_ip.ip4);

		n = neigh_lookup(&arp_tbl, &ip4, lookup_dev);
#if IS_ENABLED(CONFIG_IPV6)
	} else {
		struct in6_addr ip6;
		int k;

		for (k = 0; k < 8; k++)
			ip6.s6_addr16[k] = htons(pf->src_ip.ip6[k]);
		n = neigh_lookup(&nd_tbl, &ip6, lookup_dev);
#endif
	}
	if (n) {
		read_lock_bh(&n->lock);
		if (n->nud_state & NUD_VALID) {
			memcpy(ha, n->ha, ETH_ALEN);
			have_ha = true;
		}
		read_unlock_bh(&n->lock);
		neigh_release(n);
	}
	rcu_read_unlock();

	if (have_ha) {
		u8 ep = 0;

		if (xrx500_dcdp_resolve_subif(idev, ha, &ep, out_subif) == 0 &&
		    ep == in_port)
			return true;
	}

	/* Fallback: borrow out_subif from an existing reverse flow for this STA IP */
	{
		struct xrx500_pae_ft_entry *e;
		struct rhashtable_iter iter;
		bool found = false;

		rhashtable_walk_enter(&xrx500_pae_ft, &iter);
		rhashtable_walk_start(&iter);
		while ((e = rhashtable_walk_next(&iter)) != NULL) {
			if (IS_ERR(e)) {
				if (PTR_ERR(e) != -EAGAIN)
					break;
				continue;
			}
			if (e->out_is_wlan && e->out_ep == in_port &&
			    xrx500_pae_ip_key_equal(&e->out_ip, in_ip)) {
				*out_subif = e->out_subif;
				found = true;
				break;
			}
		}
		rhashtable_walk_stop(&iter);
		rhashtable_walk_exit(&iter);
		return found;
	}
}

static bool xrx500_pae_detect_wan_pppoe_ds(struct net *net,
					   const struct xrx500_pae_flow *pf,
					   u16 *sid_out)
{
	struct xrx500_pae_ip_key dst_key = {};
	struct xrx500_pae_ft_entry *e;
	struct rhashtable_iter iter;
	bool found = false;

	dst_key.is_ipv6 = pf->is_ipv6 ? 1 : 0;
	if (!pf->is_ipv6) {
		dst_key.addr[0] = pf->dst_ip.ip4;
	} else {
		int k;

		for (k = 0; k < 4; k++)
			dst_key.addr[k] = ((u32)pf->dst_ip.ip6[2 * k] << 16) |
					  pf->dst_ip.ip6[2 * k + 1];
	}

	/* 1. Match an active upstream PPPoE flow with the same WAN IP */
	rhashtable_walk_enter(&xrx500_pae_ft, &iter);
	rhashtable_walk_start(&iter);
	while ((e = rhashtable_walk_next(&iter)) != NULL) {
		if (IS_ERR(e)) {
			if (PTR_ERR(e) != -EAGAIN)
				break;
			continue;
		}
		if (e->pppoe_en && e->out_ep == 15 &&
		    xrx500_pae_ip_key_equal(&e->wan_ip, &dst_key)) {
			*sid_out = e->pppoe_sid;
			found = true;
			break;
		}
	}
	rhashtable_walk_stop(&iter);
	rhashtable_walk_exit(&iter);
	if (found)
		return true;

	/* 2. For DNAT-first flows, check if pf->dst_ip belongs to a running PPPoE dev */
	if (!pf->is_ipv6 && net) {
		struct net_device *d;
		__be32 dst4 = htonl(pf->dst_ip.ip4);

		rcu_read_lock();
		for_each_netdev_rcu(net, d) {
			struct in_device *in_dev;
			const struct in_ifaddr *ifa;

			if (d->type != ARPHRD_PPP || !netif_running(d))
				continue;
			in_dev = __in_dev_get_rcu(d);
			if (!in_dev)
				continue;
			in_dev_for_each_ifa_rcu(ifa, in_dev) {
				if (ifa->ifa_local == dst4) {
					*sid_out = 0;
					found = true;
					break;
				}
			}
			if (found)
				break;
		}
		rcu_read_unlock();
	}
	return found;
}

static int xrx500_pae_ft_replace_locked(struct flow_cls_offload *f,
					struct xrx500_pae_block_ctx *bctx)
{
	struct flow_rule *rule = flow_cls_offload_flow_rule(f);
	struct flow_dissector *dissector = rule->match.dissector;
	struct xrx500_pae_flow pf = {};
	struct xrx500_pae_ft_entry *entry;
	const struct flow_action_entry *act;
	struct net_device *idev = NULL, *odev = NULL;
	struct net *net = (bctx && bctx->net) ? bctx->net : &init_net;
	bool in_is_wan = false, out_is_wan = false;
	bool in_is_wlan = false, out_is_wlan = false;
	u8 in_port = 0, out_port = 0;
	bool has_snat = false, has_dnat = false;
	bool has_snat_ip = false, has_dnat_ip = false;
	bool has_snat_port = false, has_dnat_port = false;
	bool has_pppoe_push = false;
	u32 snat_ip = 0, dnat_ip = 0, in_ifindex = 0;
	u16 snat_port = 0, dnat_port = 0, pppoe_sid = 0;
	u16 in_subif = 0;
	bool in_subif_valid = false;
	struct xrx500_pae_ip_key in_ip_key = {};
	u16 addr_type, hw_idx = 0;
	unsigned long long allowed_keys;
	int i, err;

	if (!pae_offload || !xrx500_pae_ops || !xrx500_pae_ft_ready)
		return -EOPNOTSUPP;

	if (rhashtable_lookup_fast(&xrx500_pae_ft, &f->cookie,
				   xrx500_pae_ht_params))
		return -EEXIST;

	allowed_keys = BIT_ULL(FLOW_DISSECTOR_KEY_META) |
		       BIT_ULL(FLOW_DISSECTOR_KEY_CONTROL) |
		       BIT_ULL(FLOW_DISSECTOR_KEY_BASIC) |
		       BIT_ULL(FLOW_DISSECTOR_KEY_PORTS) |
		       BIT_ULL(FLOW_DISSECTOR_KEY_IPV4_ADDRS) |
		       BIT_ULL(FLOW_DISSECTOR_KEY_IPV6_ADDRS) |
		       BIT_ULL(FLOW_DISSECTOR_KEY_TCP);
	if (dissector->used_keys & ~allowed_keys)
		return -EOPNOTSUPP;

	/* Ingress interface must be a wired GSWIP DSA user port or DCDP WLAN VAP */
	if (!flow_rule_match_key(rule, FLOW_DISSECTOR_KEY_META))
		return -EOPNOTSUPP;
	{
		struct flow_match_meta match;

		flow_rule_match_meta(rule, &match);
		if (match.mask->ingress_ifindex != 0xFFFFFFFFU)
			return -EOPNOTSUPP;
		in_ifindex = match.key->ingress_ifindex;
		idev = dev_get_by_index(net, in_ifindex);
		if (!idev)
			return -EOPNOTSUPP;
		err = xrx500_pae_resolve_port(idev, NULL, &in_is_wan, &in_is_wlan,
					      &in_port, NULL);
		dev_put(idev);
		idev = NULL;
		if (err)
			return err;
	}

	if (!flow_rule_match_key(rule, FLOW_DISSECTOR_KEY_CONTROL) ||
	    !flow_rule_match_key(rule, FLOW_DISSECTOR_KEY_BASIC) ||
	    !flow_rule_match_key(rule, FLOW_DISSECTOR_KEY_PORTS))
		return -EOPNOTSUPP;

	{
		struct flow_match_control match;

		flow_rule_match_control(rule, &match);
		if (match.mask->addr_type != 0xFFFF)
			return -EOPNOTSUPP;
		addr_type = match.key->addr_type;
		if (flow_rule_has_control_flags(match.mask->flags,
						f->common.extack))
			return -EOPNOTSUPP;
	}

	if (flow_rule_match_key(rule, FLOW_DISSECTOR_KEY_TCP)) {
		struct flow_match_tcp match;
		__be16 allowed_flags =
			cpu_to_be16(be32_to_cpu(TCP_FLAG_RST | TCP_FLAG_FIN) >> 16);

		flow_rule_match_tcp(rule, &match);
		/*
		 * PAE TFLOW rules exclude TCP FIN/RST packets via RT_EXCEP and
		 * cannot match arbitrary TCP flag combinations.
		 */
		if (match.key->flags != 0 || (match.mask->flags & ~allowed_flags))
			return -EOPNOTSUPP;
	}

	{
		struct flow_match_basic match;

		flow_rule_match_basic(rule, &match);
		if (match.mask->n_proto != htons(0xFFFF) ||
		    match.mask->ip_proto != 0xFF)
			return -EOPNOTSUPP;
		if (addr_type == FLOW_DISSECTOR_KEY_IPV4_ADDRS) {
			if (match.key->n_proto != htons(ETH_P_IP))
				return -EOPNOTSUPP;
		} else if (addr_type == FLOW_DISSECTOR_KEY_IPV6_ADDRS) {
			if (match.key->n_proto != htons(ETH_P_IPV6))
				return -EOPNOTSUPP;
		} else {
			return -EOPNOTSUPP;
		}
		if (match.key->ip_proto != IPPROTO_TCP &&
		    match.key->ip_proto != IPPROTO_UDP)
			return -EOPNOTSUPP;
		pf.l4proto = match.key->ip_proto;
	}

	{
		struct flow_match_ports match;

		flow_rule_match_ports(rule, &match);
		if (match.mask->src != htons(0xFFFF) ||
		    match.mask->dst != htons(0xFFFF))
			return -EOPNOTSUPP;
		pf.src_port = ntohs(match.key->src);
		pf.dst_port = ntohs(match.key->dst);
	}

	if (addr_type == FLOW_DISSECTOR_KEY_IPV4_ADDRS) {
		struct flow_match_ipv4_addrs match;

		if (!flow_rule_match_key(rule, FLOW_DISSECTOR_KEY_IPV4_ADDRS))
			return -EOPNOTSUPP;
		flow_rule_match_ipv4_addrs(rule, &match);
		if (match.mask->src != htonl(0xFFFFFFFFU) ||
		    match.mask->dst != htonl(0xFFFFFFFFU))
			return -EOPNOTSUPP;
		pf.is_ipv6 = false;
		pf.src_ip.ip4 = ntohl(match.key->src);
		pf.dst_ip.ip4 = ntohl(match.key->dst);
	} else if (addr_type == FLOW_DISSECTOR_KEY_IPV6_ADDRS) {
		struct flow_match_ipv6_addrs match;
		int k;

		if (!flow_rule_match_key(rule, FLOW_DISSECTOR_KEY_IPV6_ADDRS))
			return -EOPNOTSUPP;
		flow_rule_match_ipv6_addrs(rule, &match);
		for (k = 0; k < 4; k++) {
			if (match.mask->src.s6_addr32[k] != htonl(0xFFFFFFFFU) ||
			    match.mask->dst.s6_addr32[k] != htonl(0xFFFFFFFFU))
				return -EOPNOTSUPP;
		}
		pf.is_ipv6 = true;
		for (k = 0; k < 8; k++) {
			pf.src_ip.ip6[k] = ntohs(match.key->src.s6_addr16[k]);
			pf.dst_ip.ip6[k] = ntohs(match.key->dst.s6_addr16[k]);
		}
	} else {
		return -EOPNOTSUPP;
	}

	flow_action_for_each(i, act, &rule->action) {
		switch (act->id) {
		case FLOW_ACTION_MANGLE:
			switch (act->mangle.htype) {
			case FLOW_ACT_MANGLE_HDR_TYPE_ETH:
				err = xrx500_pae_mangle_eth(act, pf.src_mac,
							    pf.dst_mac);
				if (err)
					return err;
				break;
			case FLOW_ACT_MANGLE_HDR_TYPE_IP4:
				if (pf.is_ipv6 || act->mangle.mask != 0)
					return -EOPNOTSUPP;
				if (act->mangle.offset == offsetof(struct iphdr, saddr)) {
					__be32 v;

					memcpy(&v, &act->mangle.val, 4);
					snat_ip = ntohl(v);
					has_snat = true;
					has_snat_ip = true;
				} else if (act->mangle.offset == offsetof(struct iphdr, daddr)) {
					__be32 v;

					memcpy(&v, &act->mangle.val, 4);
					dnat_ip = ntohl(v);
					has_dnat = true;
					has_dnat_ip = true;
				} else {
					return -EOPNOTSUPP;
				}
				break;
			case FLOW_ACT_MANGLE_HDR_TYPE_TCP:
			case FLOW_ACT_MANGLE_HDR_TYPE_UDP:
				if (pf.is_ipv6 ||
				    (act->mangle.htype == FLOW_ACT_MANGLE_HDR_TYPE_TCP &&
				     pf.l4proto != IPPROTO_TCP) ||
				    (act->mangle.htype == FLOW_ACT_MANGLE_HDR_TYPE_UDP &&
				     pf.l4proto != IPPROTO_UDP))
					return -EOPNOTSUPP;
				if (act->mangle.offset == 0 &&
				    act->mangle.mask == ~htonl(0xffff0000U)) {
					snat_port = (u16)(ntohl(act->mangle.val) >> 16);
					has_snat = true;
					has_snat_port = true;
				} else if (act->mangle.offset == 0 &&
					   act->mangle.mask == ~htonl(0x0000ffffU)) {
					dnat_port = (u16)(ntohl(act->mangle.val) & 0xffff);
					has_dnat = true;
					has_dnat_port = true;
				} else {
					return -EOPNOTSUPP;
				}
				break;
			default:
				return -EOPNOTSUPP;
			}
			break;
		case FLOW_ACTION_REDIRECT:
			if (odev)
				return -EOPNOTSUPP;
			odev = act->dev;
			break;
		case FLOW_ACTION_CSUM: {
			u32 allowed_csum = TCA_CSUM_UPDATE_FLAG_IPV4HDR |
				(pf.l4proto == IPPROTO_TCP ?
				 TCA_CSUM_UPDATE_FLAG_TCP :
				 TCA_CSUM_UPDATE_FLAG_UDP);

			if (pf.is_ipv6 || (act->csum_flags & ~allowed_csum))
				return -EOPNOTSUPP;
			break;
		}
		case FLOW_ACTION_PPPOE_PUSH:
			if (has_pppoe_push)
				return -EOPNOTSUPP;
			has_pppoe_push = true;
			pppoe_sid = act->pppoe.sid;
			break;
		default:
			return -EOPNOTSUPP;
		}
	}

	if (in_is_wlan) {
		in_ip_key.is_ipv6 = pf.is_ipv6 ? 1 : 0;
		if (!pf.is_ipv6) {
			in_ip_key.addr[0] = pf.src_ip.ip4;
		} else {
			int k;

			for (k = 0; k < 4; k++)
				in_ip_key.addr[k] =
					((u32)pf.src_ip.ip6[2 * k] << 16) |
					pf.src_ip.ip6[2 * k + 1];
		}
		idev = dev_get_by_index(net, in_ifindex);
		if (idev) {
			in_subif_valid = xrx500_pae_resolve_in_wlan_subif(
				idev, &pf, in_port, &in_ip_key, &in_subif);
			dev_put(idev);
			idev = NULL;
		}
	}

	if (!is_valid_ether_addr(pf.src_mac) || !is_valid_ether_addr(pf.dst_mac))
		return -EINVAL;

	/* Egress interface must be a wired GSWIP DSA user port or DCDP WLAN VAP */
	if (!odev)
		return -EOPNOTSUPP;
	err = xrx500_pae_resolve_port(odev, pf.dst_mac, &out_is_wan, &out_is_wlan,
				      &out_port, &pf.dst_subif_id);
	if (err)
		return err;

	/* Reject hairpin out the same port or simultaneous SNAT+DNAT */
	if ((in_is_wan == out_is_wan && in_is_wlan == out_is_wlan &&
	     in_port == out_port) ||
	    (has_snat && has_dnat))
		return -EOPNOTSUPP;

	if (has_pppoe_push) {
		if (!out_is_wan)
			return -EOPNOTSUPP;
		pf.pppoe_en = true;
		pf.pppoe_sid = pppoe_sid;
	} else if (in_is_wan) {
		u16 ds_sid = 0;

		if (xrx500_pae_detect_wan_pppoe_ds(net, &pf, &ds_sid)) {
			pf.pppoe_en = true;
			pf.pppoe_sid = ds_sid;
		}
	}

	pf.dst_port_map = BIT(out_port);
	{
		unsigned int odev_mtu = READ_ONCE(odev->mtu);

		if (!odev_mtu || odev_mtu > ETH_DATA_LEN)
			return -EOPNOTSUPP;
		pf.mtu = (u16)odev_mtu;
	}

	if (has_snat) {
		pf.upstream = true;
		pf.nat_mode = XRX500_PAE_MODE_NAPT;
		pf.nat_ip4 = has_snat_ip ? snat_ip : pf.src_ip.ip4;
		pf.nat_port = has_snat_port ? snat_port : pf.src_port;
	} else if (has_dnat) {
		pf.upstream = false;
		pf.nat_mode = XRX500_PAE_MODE_NAPT;
		pf.nat_ip4 = has_dnat_ip ? dnat_ip : pf.dst_ip.ip4;
		pf.nat_port = has_dnat_port ? dnat_port : pf.dst_port;
	} else {
		pf.upstream = out_is_wan;
		pf.nat_mode = XRX500_PAE_MODE_ROUTING;
	}

	entry = kzalloc(sizeof(*entry), GFP_KERNEL);
	if (!entry)
		return -ENOMEM;

	if (!try_module_get(xrx500_pae_ops->owner)) {
		kfree(entry);
		return -EOPNOTSUPP;
	}

	err = xrx500_pae_ops->flow_add(xrx500_pae_ctx, &pf, &hw_idx);
	if (err) {
		module_put(xrx500_pae_ops->owner);
		kfree(entry);
		return err;
	}

	entry->cookie = f->cookie;
	entry->block = bctx ? bctx->block : NULL;
	entry->hw_idx = hw_idx;
	entry->in_ep = in_port;
	entry->out_ep = out_port;
	entry->in_subif = in_subif;
	entry->in_subif_valid = in_subif_valid;
	entry->out_subif = pf.dst_subif_id;
	entry->in_is_wlan = in_is_wlan;
	entry->out_is_wlan = out_is_wlan;
	entry->pppoe_en = pf.pppoe_en;
	entry->pppoe_sid = pf.pppoe_sid;
	if (out_is_wan) {
		entry->wan_ip.is_ipv6 = pf.is_ipv6 ? 1 : 0;
		if (!pf.is_ipv6) {
			entry->wan_ip.addr[0] =
				has_snat_ip ? snat_ip : pf.src_ip.ip4;
		} else {
			int k;

			for (k = 0; k < 4; k++)
				entry->wan_ip.addr[k] =
					((u32)pf.src_ip.ip6[2 * k] << 16) |
					pf.src_ip.ip6[2 * k + 1];
		}
	}
	if (in_is_wlan)
		entry->in_ip = in_ip_key;
	if (out_is_wlan) {
		entry->out_ip.is_ipv6 = pf.is_ipv6 ? 1 : 0;
		if (!pf.is_ipv6) {
			entry->out_ip.addr[0] =
				has_dnat_ip ? dnat_ip : pf.dst_ip.ip4;
		} else {
			int k;

			for (k = 0; k < 4; k++)
				entry->out_ip.addr[k] =
					((u32)pf.dst_ip.ip6[2 * k] << 16) |
					pf.dst_ip.ip6[2 * k + 1];
		}
		/* Backfill in_subif on any reverse WLAN ingress flow that
		 * missed neighbor resolution when added first.
		 */
		{
			struct xrx500_pae_ft_entry *rev;
			struct rhashtable_iter iter;

			rhashtable_walk_enter(&xrx500_pae_ft, &iter);
			rhashtable_walk_start(&iter);
			while ((rev = rhashtable_walk_next(&iter)) != NULL) {
				if (IS_ERR(rev)) {
					if (PTR_ERR(rev) != -EAGAIN)
						break;
					continue;
				}
				if (rev->in_is_wlan && !rev->in_subif_valid &&
				    rev->in_ep == out_port &&
				    xrx500_pae_ip_key_equal(&rev->in_ip,
							    &entry->out_ip)) {
					rev->in_subif = entry->out_subif;
					rev->in_subif_valid = true;
				}
			}
			rhashtable_walk_stop(&iter);
			rhashtable_walk_exit(&iter);
		}
	}

	err = rhashtable_insert_fast(&xrx500_pae_ft, &entry->node,
				     xrx500_pae_ht_params);
	if (err) {
		xrx500_pae_ops->flow_del(xrx500_pae_ctx, hw_idx);
		module_put(xrx500_pae_ops->owner);
		kfree(entry);
		return err;
	}

	module_put(xrx500_pae_ops->owner);
	return 0;
}

static int xrx500_pae_ft_destroy_locked(struct flow_cls_offload *f)
{
	struct xrx500_pae_ft_entry *entry;
	int err = 0;

	if (!xrx500_pae_ft_ready)
		return -ENOENT;

	entry = rhashtable_lookup_fast(&xrx500_pae_ft, &f->cookie,
				       xrx500_pae_ht_params);
	if (!entry)
		return -ENOENT;

	if (xrx500_pae_ops && try_module_get(xrx500_pae_ops->owner)) {
		err = xrx500_pae_ops->flow_del(xrx500_pae_ctx, entry->hw_idx);
		module_put(xrx500_pae_ops->owner);
		if (err && err != -ENOENT)
			pr_warn_ratelimited("xrx500-cbm: PAE flow_del(handle=%u) failed: %d\n",
					    entry->hw_idx, err);
	}

	rhashtable_remove_fast(&xrx500_pae_ft, &entry->node,
			       xrx500_pae_ht_params);
	kfree_rcu(entry, rcu);
	return (err == -ENOENT) ? 0 : err;
}

static int xrx500_pae_ft_stats_locked(struct flow_cls_offload *f)
{
	struct xrx500_pae_ft_entry *entry;
	struct xrx500_pae_stats st = {};
	int err;

	if (!xrx500_pae_ops || !xrx500_pae_ft_ready)
		return -ENOENT;

	entry = rhashtable_lookup_fast(&xrx500_pae_ft, &f->cookie,
				       xrx500_pae_ht_params);
	if (!entry)
		return -ENOENT;

	if (!try_module_get(xrx500_pae_ops->owner))
		return -ENOENT;

	err = xrx500_pae_ops->flow_stats(xrx500_pae_ctx, entry->hw_idx, &st);
	module_put(xrx500_pae_ops->owner);
	if (err)
		return err;

	if (st.hit || st.bytes) {
		u64 est_pkts = st.bytes ? max_t(u64, 1, div_u64(st.bytes + 1399, 1400)) : 1;

		f->stats.bytes += st.bytes;
		/*
		 * Silicon constraint (GSWIP-R PAE): each routing session has a
		 * single 32-bit hardware counter selected by PCE_GCTRL_1.RSCNTMD
		 * (1 = byte mode, 0 = packet mode); the silicon cannot count
		 * bytes and packets simultaneously. With byte mode active,
		 * estimate packets from exact hardware byte delta so flowtable
		 * aging and accounting see non-zero packet activity.
		 */
		f->stats.pkts += est_pkts;
		f->stats.lastused = jiffies;

		if (st.bytes) {
			if (entry->out_is_wlan)
				xrx500_dcdp_account_stats(entry->out_ep,
							  entry->out_subif,
							  true, true,
							  est_pkts, st.bytes);
			if (entry->in_is_wlan && entry->in_subif_valid)
				xrx500_dcdp_account_stats(entry->in_ep,
							  entry->in_subif,
							  false, true,
							  est_pkts, st.bytes);
		}
	}
	return 0;
}

static void xrx500_cbm_ft_block_release(void *cb_priv)
{
	kfree(cb_priv);
}

static int xrx500_cbm_ft_block_cb(enum tc_setup_type type, void *type_data,
				  void *cb_priv)
{
	struct flow_cls_offload *cls = type_data;
	struct xrx500_pae_block_ctx *bctx = cb_priv;
	int err;

	if (type != TC_SETUP_CLSFLOWER)
		return -EOPNOTSUPP;

	mutex_lock(&xrx500_pae_lock);
	switch (cls->command) {
	case FLOW_CLS_REPLACE:
		err = xrx500_pae_ft_replace_locked(cls, bctx);
		break;
	case FLOW_CLS_DESTROY:
		err = xrx500_pae_ft_destroy_locked(cls);
		break;
	case FLOW_CLS_STATS:
		err = xrx500_pae_ft_stats_locked(cls);
		break;
	default:
		err = -EOPNOTSUPP;
		break;
	}
	mutex_unlock(&xrx500_pae_lock);
	return err;
}

static int xrx500_cbm_setup_tc(struct net_device *dev, enum tc_setup_type type,
			       void *type_data)
{
	struct flow_block_offload *f = type_data;
	struct flow_block_cb *block_cb;
	struct xrx500_pae_block_ctx *bctx;

	if (type != TC_SETUP_FT)
		return -EOPNOTSUPP;
	if (f->binder_type != FLOW_BLOCK_BINDER_TYPE_CLSACT_INGRESS)
		return -EOPNOTSUPP;

	f->driver_block_list = &xrx500_cbm_ft_block_list;

	switch (f->command) {
	case FLOW_BLOCK_BIND:
		if (!pae_offload)
			return -EOPNOTSUPP;
		block_cb = flow_block_cb_lookup(f->block, xrx500_cbm_ft_block_cb,
						&xrx500_cbm_ft_cb_ident);
		if (block_cb) {
			flow_block_cb_incref(block_cb);
			return 0;
		}
		bctx = kzalloc(sizeof(*bctx), GFP_KERNEL);
		if (!bctx)
			return -ENOMEM;
		bctx->block = f->block;
		bctx->net = f->net;

		block_cb = flow_block_cb_alloc(xrx500_cbm_ft_block_cb,
					       &xrx500_cbm_ft_cb_ident,
					       bctx,
					       xrx500_cbm_ft_block_release);
		if (IS_ERR(block_cb)) {
			kfree(bctx);
			return PTR_ERR(block_cb);
		}

		flow_block_cb_incref(block_cb);
		flow_block_cb_add(block_cb, f);
		mutex_lock(&xrx500_pae_lock);
		list_add_tail(&block_cb->driver_list, &xrx500_cbm_ft_block_list);
		mutex_unlock(&xrx500_pae_lock);
		return 0;
	case FLOW_BLOCK_UNBIND:
		block_cb = flow_block_cb_lookup(f->block, xrx500_cbm_ft_block_cb,
						&xrx500_cbm_ft_cb_ident);
		if (!block_cb)
			return -ENOENT;

		if (!flow_block_cb_decref(block_cb)) {
			bool call_hw;

			flow_block_cb_remove(block_cb, f);
			mutex_lock(&xrx500_pae_lock);
			list_del(&block_cb->driver_list);
			call_hw = xrx500_pae_ops &&
				  try_module_get(xrx500_pae_ops->owner);
			xrx500_pae_ft_flush_block_locked(f->block, call_hw);
			if (call_hw)
				module_put(xrx500_pae_ops->owner);
			mutex_unlock(&xrx500_pae_lock);
		}
		return 0;
	default:
		return -EOPNOTSUPP;
	}
}

#endif /* __XRX500_CBM_PAE_H */
