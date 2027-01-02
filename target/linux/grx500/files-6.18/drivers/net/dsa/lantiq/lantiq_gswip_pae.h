/* SPDX-License-Identifier: GPL-2.0 */
/*
 * GSWIP-R Packet Acceleration Engine (PAE) hardware flow offload engine
 * for the Intel/Lantiq xRX500 (GRX350/GRX500) SoC family.
 *
 * Included by lantiq_gswip_xrx500.c so the PAE engine stays in the same
 * lantiq_gswip_xrx500.ko module without changing kernel module layout.
 */
#ifndef __LANTIQ_GSWIP_PAE_H
#define __LANTIQ_GSWIP_PAE_H

#include <linux/debugfs.h>
#include <linux/etherdevice.h>
#include <linux/in.h>
#include <linux/mutex.h>
#include <linux/seq_file.h>
#include <linux/workqueue.h>
#include <linux/xrx500_pae.h>

/* PAE routing table control register (PCE_RTBL_CTRL) */
#define GSWIP_PAE_RTBL_CTRL			0x46D
#define  GSWIP_PAE_RTBL_CTRL_BAS		BIT(15)
#define  GSWIP_PAE_RTBL_CTRL_VLD		BIT(12)
#define  GSWIP_PAE_RTBL_CTRL_OPMOD_MASK		GENMASK(6, 5)
#define  GSWIP_PAE_RTBL_CTRL_OPMOD_ADRD		(0U << 5)
#define  GSWIP_PAE_RTBL_CTRL_OPMOD_ADWR		(1U << 5)
#define  GSWIP_PAE_RTBL_CTRL_OPMOD_NEXT		(2U << 5)
#define  GSWIP_PAE_RTBL_CTRL_OPMOD_HIT		(3U << 5)
#define  GSWIP_PAE_RTBL_CTRL_ADDR_MASK		GENMASK(4, 0)

/* Routing table addresses */
#define GSWIP_PAE_TBL_SESSION			0x00
#define GSWIP_PAE_TBL_IP			0x01
#define GSWIP_PAE_TBL_MAC			0x02
#define GSWIP_PAE_TBL_PPPOE			0x03
#define GSWIP_PAE_TBL_MTU			0x06

/* PCE parser flags sub-table address */
#define GSWIP_PAE_PCE_TBL_PARSER_FLAGS		0x18

/* GSWIP-3.0 Egress VLAN Treatment table (PCE_EG_VLAN) & per-port config */
#define GSWIP_PAE_PCE_TBL_EG_VLAN		0x1E
#define GSWIP_PAE_PCE_EVLANCFG(p)		(0x541 + 0x10 * (p))
#define  GSWIP_PAE_PCE_EVLANCFG_SUBIF_MODE	BIT(15)
#define GSWIP_PAE_EG_VLAN_NOOP_IDX		0
#define GSWIP_PAE_EG_VLAN_POP_IDX		1
#define GSWIP_PAE_EG_VLAN_DYN_START		2
#define GSWIP_PAE_EG_VLAN_DYN_SIZE		63
#define GSWIP_PAE_WAN_FID			63
#define GSWIP_PAE_EG_VLAN_CPU_BASE		224
#define GSWIP_PAE_EG_VLAN_CPU_SLOTS		32
#define GSWIP_PAE_EG_VLAN_ACT_EN		BIT(0)
#define GSWIP_PAE_EG_VLAN_SVID_REM		BIT(2)
#define GSWIP_PAE_EG_VLAN_SVID_INS		BIT(3)
#define GSWIP_PAE_EG_VLAN_CVID_REM		BIT(2)
#define GSWIP_PAE_EG_VLAN_CVID_INS		BIT(3)

/* Global counter mode bit in PCE_GCTRL_1 (1 = byte counter, 0 = pkt counter) */
#define GSWIP_PAE_PCE_GCTRL_1_RSCNTMD		BIT(11)

/* Table sizes */
#define GSWIP_PAE_SESS_SIZE			4096
#define GSWIP_PAE_IP_SIZE			2048
#define GSWIP_PAE_MAC_SIZE			512
#define GSWIP_PAE_SRC_MAC_MAX			256 /* val[4][15:8] is 8-bit */
#define GSWIP_PAE_PPPOE_SIZE			16
#define GSWIP_PAE_PPPOE_NONE			0xFF
#define GSWIP_PAE_MTU_SIZE			8
#define GSWIP_PAE_MAX_CHAIN			16

/* Routing extension IDs & PCE TFLOW layout */
#define GSWIP_PAE_EXTID_TCP			0
#define GSWIP_PAE_EXTID_UDP			100
#define GSWIP_PAE_PCE_RULE_COUNT		9
#define GSWIP_PAE_PCE_VAL0_VLAN_ALT		(BIT(13) | BIT(1))
#define GSWIP_PAE_PCE_VAL5_VLAN_ALT		(BIT(3) | BIT(2))

/* GSWIP-3.0 PCE Parser Flag MSB / LSB bit definitions */
#define GSWIP_PFLAG_MSB_IP_FRAG			BIT(10)
#define GSWIP_PFLAG_MSB_OUTR_IPV6_EXT		BIT(8)
#define GSWIP_PFLAG_MSB_IPV4_OPT		BIT(7)
#define GSWIP_PFLAG_MSB_UDP_1ST			BIT(5)
#define GSWIP_PFLAG_MSB_TCP			BIT(4)
#define GSWIP_PFLAG_MSB_RT_EXCEP		BIT(3)
#define GSWIP_PFLAG_MSB_INNR_IPV6		BIT(2)
#define GSWIP_PFLAG_MSB_INNR_IPV4		BIT(1)
#define GSWIP_PFLAG_MSB_OUTR_IPV6		BIT(0)

#define GSWIP_PFLAG_LSB_OUTR_IPV4		BIT(15)
#define GSWIP_PFLAG_LSB_GRE			BIT(3)
#define GSWIP_PFLAG_LSB_CAPWAP			BIT(2)
#define GSWIP_PFLAG_LSB_END			BIT(1)
#define GSWIP_PFLAG_LSB_WOL			BIT(0)

#define GSWIP_PAE_IP_NONE			0x7FF
/* Index 0x7FF (2047) is reserved as GSWIP_PAE_IP_NONE sentinel */
#define GSWIP_PAE_IP_USABLE			(GSWIP_PAE_IP_SIZE - 1)

struct gswip_pae_ip_entry {
	bool is_ipv6;
	u16 refcnt;
	union {
		u32 ip4;
		u16 ip6[8];
	};
};

struct gswip_pae_mac_entry {
	u16 refcnt;
	u8 mac[ETH_ALEN];
};

struct gswip_pae_mtu_entry {
	u16 refcnt;
	u16 mtu; /* raw MTU value; HW programmed with mtu + 1 */
};

struct gswip_pae_pppoe_entry {
	u16 refcnt;
	u16 sid;
};

struct gswip_pae_eg_vlan_entry {
	u16 refcnt;
	u16 vid;
};

struct gswip_pae_node {
	bool valid;
	bool in_free;
	bool quarantined;
	bool hw_stale_live;
	bool sub_pinned;
	s16 handle;
	u16 hval;
	u16 hw_next;
	s16 chain_prev;
	s16 chain_next;
	s16 free_prev;
	s16 free_next;

	/* Sub-table references for clean release on delete */
	u16 dst_ip_idx;
	u16 src_ip_idx;
	u16 nat_ip_idx;
	u16 src_mac_idx;
	u16 dst_mac_idx;
	u8 mtu_idx;
	u8 pppoe_idx;
	u8 eg_vlan_idx;
	u8 ext_id;

	/* Cached tuple & counter state */
	bool is_ipv6;
	u8 l4proto;
	union {
		u32 ip4;
		u16 ip6[8];
	} src_ip, dst_ip;
	u16 src_port;
	u16 dst_port;
	u16 dst_port_map;
	u16 dst_subif_id;
	u32 last_bytes;
	u64 pending_bytes;
	u64 total_bytes;
};

struct gswip_pae {
	struct gswip_priv *priv;
	struct mutex lock;
	bool ready;

	struct gswip_pae_node *nodes;
	u16 *bucket_valid_cnt;
	s16 *handle_to_slot;
	s16 *handle_free_next;
	s16 handle_free_head;
	struct gswip_pae_ip_entry *ip_tbl;
	struct gswip_pae_mac_entry *mac_tbl;
	struct gswip_pae_mtu_entry mtu_tbl[GSWIP_PAE_MTU_SIZE];
	struct gswip_pae_pppoe_entry pppoe_tbl[GSWIP_PAE_PPPOE_SIZE];
	struct gswip_pae_eg_vlan_entry eg_vlan_tbl[GSWIP_PAE_EG_VLAN_DYN_SIZE];

	s16 free_head;
	s16 free_tail;
	u32 free_cnt;
	u32 active_cnt;
	u32 quarantined_cnt;
	u32 reclaim_failures;
	struct delayed_work reclaim_work;

	/* Lifetime diagnostics */
	u64 stat_adds;
	u64 stat_dels;
	u64 stat_add_errs;
	u64 stat_relocs;
	u64 stat_quarantined;
	u64 stat_reclaimed;
	u64 stat_hits;
	u64 stat_bytes;
	u64 stat_l2_adds;
	u64 stat_l2_dels;

	struct dentry *dbg_dir;
};

struct gswip_pae_rtbl_op {
	u8 table;
	u8 opmod;
	u16 index;
	bool valid;
	u16 key[16];
	u16 val[16];
};

static inline unsigned int gswip_pae_val_reg(unsigned int idx)
{
	return idx < 5 ? GSWIP_PCE_TBL_VAL(idx) : (0x43c - idx);
}

static int gswip_pae_rtbl_wait(struct gswip_priv *priv)
{
	u32 ctrl;

	return regmap_read_poll_timeout(priv->gswip, GSWIP_PAE_RTBL_CTRL, ctrl,
					!(ctrl & GSWIP_PAE_RTBL_CTRL_BAS),
					10, 50000);
}

static int gswip_pae_rtbl_read(struct gswip_priv *priv,
			       struct gswip_pae_rtbl_op *op)
{
	unsigned int i;
	u32 ctrl = 0, v = 0;
	int err;

	mutex_lock(&priv->pce_table_lock);

	err = gswip_pae_rtbl_wait(priv);
	if (err) {
		dev_err_ratelimited(priv->dev,
				    "PAE rtbl read pre-wait timeout (tbl=%u idx=%u)\n",
				    op->table, op->index);
		regmap_write(priv->gswip, GSWIP_PAE_RTBL_CTRL, 0);
		goto out;
	}

	err = regmap_write(priv->gswip, GSWIP_PCE_TBL_ADDR, op->index);
	if (err)
		goto out_clr;
	err = regmap_write(priv->gswip, GSWIP_PAE_RTBL_CTRL,
			   GSWIP_PAE_RTBL_CTRL_BAS |
			   (op->opmod & GSWIP_PAE_RTBL_CTRL_OPMOD_MASK) |
			   (op->table & GSWIP_PAE_RTBL_CTRL_ADDR_MASK));
	if (err)
		goto out_clr;

	err = gswip_pae_rtbl_wait(priv);
	if (err) {
		dev_err_ratelimited(priv->dev,
				    "PAE rtbl read timeout (tbl=%u idx=%u)\n",
				    op->table, op->index);
		regmap_write(priv->gswip, GSWIP_PAE_RTBL_CTRL, 0);
		goto out_clr;
	}

	for (i = 0; i < 6; i++) {
		err = regmap_read(priv->gswip, GSWIP_PCE_TBL_KEY(i), &v);
		if (err)
			goto out_clr;
		op->key[i] = v & 0xFFFF;
	}
	for (i = 0; i < 13; i++) {
		err = regmap_read(priv->gswip, gswip_pae_val_reg(i), &v);
		if (err)
			goto out_clr;
		op->val[i] = v & 0xFFFF;
	}
	err = regmap_read(priv->gswip, GSWIP_PAE_RTBL_CTRL, &ctrl);
	if (err)
		goto out_clr;
	op->valid = !!(ctrl & GSWIP_PAE_RTBL_CTRL_VLD);

out_clr:
	regmap_write(priv->gswip, GSWIP_PCE_TBL_CTRL, 0);
out:
	mutex_unlock(&priv->pce_table_lock);
	return err;
}

static int gswip_pae_rtbl_write(struct gswip_priv *priv,
				const struct gswip_pae_rtbl_op *op,
				unsigned int nkeys, unsigned int nvals)
{
	unsigned int i;
	u32 ctrl;
	int err;

	mutex_lock(&priv->pce_table_lock);

	err = gswip_pae_rtbl_wait(priv);
	if (err) {
		dev_err_ratelimited(priv->dev,
				    "PAE rtbl write pre-wait timeout (tbl=%u idx=%u)\n",
				    op->table, op->index);
		regmap_write(priv->gswip, GSWIP_PAE_RTBL_CTRL, 0);
		goto out;
	}

	err = regmap_write(priv->gswip, GSWIP_PCE_TBL_ADDR, op->index);
	if (err)
		goto out_clr;
	for (i = 0; i < nkeys; i++) {
		err = regmap_write(priv->gswip, GSWIP_PCE_TBL_KEY(i),
				   op->key[i]);
		if (err)
			goto out_clr;
	}
	err = regmap_write(priv->gswip, GSWIP_PCE_TBL_MASK, 0);
	if (err)
		goto out_clr;
	for (i = 0; i < nvals; i++) {
		err = regmap_write(priv->gswip, gswip_pae_val_reg(i),
				   op->val[i]);
		if (err)
			goto out_clr;
	}

	ctrl = GSWIP_PAE_RTBL_CTRL_BAS |
	       (op->valid ? GSWIP_PAE_RTBL_CTRL_VLD : 0) |
	       (op->opmod & GSWIP_PAE_RTBL_CTRL_OPMOD_MASK) |
	       (op->table & GSWIP_PAE_RTBL_CTRL_ADDR_MASK);
	err = regmap_write(priv->gswip, GSWIP_PAE_RTBL_CTRL, ctrl);
	if (err)
		goto out_clr;

	err = gswip_pae_rtbl_wait(priv);
	if (err) {
		dev_err_ratelimited(priv->dev,
				    "PAE rtbl write timeout (tbl=%u idx=%u)\n",
				    op->table, op->index);
		regmap_write(priv->gswip, GSWIP_PAE_RTBL_CTRL, 0);
	}
out_clr:
	regmap_write(priv->gswip, GSWIP_PCE_TBL_CTRL, 0);

out:
	mutex_unlock(&priv->pce_table_lock);
	return err;
}

/* CRC-16/CCITT (poly 0x1021, init 0x0000, MSB-first) matching PAE silicon */
static u16 gswip_pae_crc16(const u8 *data, size_t len)
{
	u16 crc = 0;
	size_t i;
	int b;

	for (i = 0; i < len; i++) {
		crc ^= (u16)data[i] << 8;
		for (b = 0; b < 8; b++) {
			if (crc & 0x8000)
				crc = (crc << 1) ^ 0x1021;
			else
				crc <<= 1;
		}
	}
	return crc;
}

static u16 gswip_pae_hash(const struct xrx500_pae_flow *flow, u8 ext_id)
{
	u8 hdata[13];
	u32 sip, dip;

	if (!flow->is_ipv6) {
		sip = flow->src_ip.ip4;
		dip = flow->dst_ip.ip4;
	} else {
		u32 w0, w1, w2, w3;

		w0 = ((u32)flow->src_ip.ip6[0] << 16) | flow->src_ip.ip6[1];
		w1 = ((u32)flow->src_ip.ip6[2] << 16) | flow->src_ip.ip6[3];
		w2 = ((u32)flow->src_ip.ip6[4] << 16) | flow->src_ip.ip6[5];
		w3 = ((u32)flow->src_ip.ip6[6] << 16) | flow->src_ip.ip6[7];
		sip = w0 ^ w1 ^ w2 ^ w3;

		w0 = ((u32)flow->dst_ip.ip6[0] << 16) | flow->dst_ip.ip6[1];
		w1 = ((u32)flow->dst_ip.ip6[2] << 16) | flow->dst_ip.ip6[3];
		w2 = ((u32)flow->dst_ip.ip6[4] << 16) | flow->dst_ip.ip6[5];
		w3 = ((u32)flow->dst_ip.ip6[6] << 16) | flow->dst_ip.ip6[7];
		dip = w0 ^ w1 ^ w2 ^ w3;
	}

	hdata[0] = (sip >> 24) & 0xFF;
	hdata[1] = (sip >> 16) & 0xFF;
	hdata[2] = (sip >> 8) & 0xFF;
	hdata[3] = sip & 0xFF;
	hdata[4] = (dip >> 24) & 0xFF;
	hdata[5] = (dip >> 16) & 0xFF;
	hdata[6] = (dip >> 8) & 0xFF;
	hdata[7] = dip & 0xFF;
	hdata[8] = (flow->src_port >> 8) & 0xFF;
	hdata[9] = flow->src_port & 0xFF;
	hdata[10] = (flow->dst_port >> 8) & 0xFF;
	hdata[11] = flow->dst_port & 0xFF;
	hdata[12] = ext_id;

	return gswip_pae_crc16(hdata, sizeof(hdata)) & (GSWIP_PAE_SESS_SIZE - 1);
}

/* Sub-table helpers (caller holds pae->lock) */

static int gswip_pae_ip_hw_write(struct gswip_pae *pae, u16 idx,
				 const struct gswip_pae_ip_entry *e, bool clear)
{
	struct gswip_pae_rtbl_op op = {
		.table = GSWIP_PAE_TBL_IP,
		.opmod = GSWIP_PAE_RTBL_CTRL_OPMOD_ADWR,
		.index = idx,
		.valid = !clear,
	};

	if (!clear) {
		if (!e->is_ipv6) {
			op.val[0] = e->ip4 & 0xFFFF;
			op.val[1] = (e->ip4 >> 16) & 0xFFFF;
			op.val[8] = 0;
		} else {
			int i;

			op.index = idx & ~3U;
			for (i = 0; i < 8; i++)
				op.val[i] = e->ip6[7 - i];
			op.val[8] = BIT(15);
		}
	}

	return gswip_pae_rtbl_write(pae->priv, &op, 0, 9);
}

static int gswip_pae_ip_get_v4(struct gswip_pae *pae, u32 ip4)
{
	int i, free_idx = -1, err;

	for (i = 0; i < GSWIP_PAE_IP_USABLE; ) {
		struct gswip_pae_ip_entry *e = &pae->ip_tbl[i];

		if ((i & 3) == 0 && e->refcnt > 0 && e->is_ipv6) {
			i += 4;
			continue;
		}
		if (e->refcnt > 0 && !e->is_ipv6 && e->ip4 == ip4) {
			if (e->refcnt == U16_MAX)
				return -ENOSPC;
			e->refcnt++;
			return i;
		}
		/* Allocate IPv4 from the top down while IPv6 allocates 4-slot
		 * aligned blocks from the bottom up to prevent fragmentation.
		 */
		if (e->refcnt == 0)
			free_idx = i;
		i++;
	}

	if (free_idx < 0)
		return -ENOSPC;

	pae->ip_tbl[free_idx].is_ipv6 = false;
	pae->ip_tbl[free_idx].ip4 = ip4;
	err = gswip_pae_ip_hw_write(pae, free_idx, &pae->ip_tbl[free_idx], false);
	if (err)
		return err;
	pae->ip_tbl[free_idx].refcnt = 1;
	return free_idx;
}

static int gswip_pae_ip_get_v6(struct gswip_pae *pae, const u16 ip6[8])
{
	int i, free_idx = -1, err;

	for (i = 0; i + 3 < GSWIP_PAE_IP_USABLE; i += 4) {
		struct gswip_pae_ip_entry *e = &pae->ip_tbl[i];

		if (e->refcnt > 0 && e->is_ipv6 &&
		    memcmp(e->ip6, ip6, sizeof(e->ip6)) == 0) {
			if (e->refcnt == U16_MAX)
				return -ENOSPC;
			e->refcnt++;
			return i;
		}
		if (free_idx < 0 &&
		    pae->ip_tbl[i].refcnt == 0 &&
		    pae->ip_tbl[i + 1].refcnt == 0 &&
		    pae->ip_tbl[i + 2].refcnt == 0 &&
		    pae->ip_tbl[i + 3].refcnt == 0)
			free_idx = i;
	}

	if (free_idx < 0)
		return -ENOSPC;

	pae->ip_tbl[free_idx].is_ipv6 = true;
	memcpy(pae->ip_tbl[free_idx].ip6, ip6, sizeof(pae->ip_tbl[free_idx].ip6));
	err = gswip_pae_ip_hw_write(pae, free_idx, &pae->ip_tbl[free_idx], false);
	if (err)
		return err;
	pae->ip_tbl[free_idx].refcnt = 1;
	return free_idx;
}

static void gswip_pae_ip_put(struct gswip_pae *pae, u16 idx)
{
	int err;

	if (idx >= GSWIP_PAE_IP_USABLE || !pae->ip_tbl[idx].refcnt)
		return;
	if (--pae->ip_tbl[idx].refcnt == 0) {
		memset(&pae->ip_tbl[idx], 0, sizeof(pae->ip_tbl[idx]));
		err = gswip_pae_ip_hw_write(pae, idx, NULL, true);
		if (err)
			dev_warn_ratelimited(pae->priv->dev,
					     "PAE clear IP slot %u failed: %d\n",
					     idx, err);
	}
}

static int gswip_pae_mac_hw_write(struct gswip_pae *pae, u16 idx,
				  const u8 *mac, bool clear)
{
	struct gswip_pae_rtbl_op op = {
		.table = GSWIP_PAE_TBL_MAC,
		.opmod = GSWIP_PAE_RTBL_CTRL_OPMOD_ADWR,
		.index = idx,
		.valid = !clear,
	};

	if (!clear) {
		op.val[0] = ((u16)mac[4] << 8) | mac[5];
		op.val[1] = ((u16)mac[2] << 8) | mac[3];
		op.val[2] = ((u16)mac[0] << 8) | mac[1];
	}

	return gswip_pae_rtbl_write(pae->priv, &op, 0, 3);
}

/* Index 0 is reserved; src MACs must live in 1..255 (8-bit field in val[4]) */
static int gswip_pae_mac_get(struct gswip_pae *pae, const u8 mac[ETH_ALEN],
			     bool is_src)
{
	int limit = is_src ? GSWIP_PAE_SRC_MAC_MAX : GSWIP_PAE_MAC_SIZE;
	int i, free_idx = -1, err;

	for (i = 1; i < limit; i++) {
		struct gswip_pae_mac_entry *e = &pae->mac_tbl[i];

		if (e->refcnt > 0 && ether_addr_equal(e->mac, mac)) {
			if (e->refcnt == U16_MAX)
				return -ENOSPC;
			e->refcnt++;
			return i;
		}
		if (free_idx < 0 && e->refcnt == 0)
			free_idx = i;
	}

	if (free_idx < 0)
		return -ENOSPC;

	ether_addr_copy(pae->mac_tbl[free_idx].mac, mac);
	err = gswip_pae_mac_hw_write(pae, free_idx, mac, false);
	if (err)
		return err;
	pae->mac_tbl[free_idx].refcnt = 1;
	return free_idx;
}

static void gswip_pae_mac_put(struct gswip_pae *pae, u16 idx)
{
	int err;

	if (idx == 0 || idx >= GSWIP_PAE_MAC_SIZE || !pae->mac_tbl[idx].refcnt)
		return;
	if (--pae->mac_tbl[idx].refcnt == 0) {
		memset(&pae->mac_tbl[idx], 0, sizeof(pae->mac_tbl[idx]));
		err = gswip_pae_mac_hw_write(pae, idx, NULL, true);
		if (err)
			dev_warn_ratelimited(pae->priv->dev,
					     "PAE clear MAC slot %u failed: %d\n",
					     idx, err);
	}
}

static int gswip_pae_mtu_hw_write(struct gswip_pae *pae, u8 idx, u16 mtu,
				  bool clear)
{
	struct gswip_pae_rtbl_op op = {
		.table = GSWIP_PAE_TBL_MTU,
		.opmod = GSWIP_PAE_RTBL_CTRL_OPMOD_ADWR,
		.index = idx,
		.valid = !clear,
	};

	/* Hardware compares frame_len < MTU entry, so program mtu + 1 */
	if (!clear)
		op.val[0] = min_t(u16, mtu, 0x3FFE) + 1;

	return gswip_pae_rtbl_write(pae->priv, &op, 0, 1);
}

static int gswip_pae_mtu_get(struct gswip_pae *pae, u16 mtu)
{
	int i, free_idx = -1, err;

	for (i = 0; i < GSWIP_PAE_MTU_SIZE; i++) {
		if (pae->mtu_tbl[i].refcnt > 0 && pae->mtu_tbl[i].mtu == mtu) {
			if (pae->mtu_tbl[i].refcnt == U16_MAX)
				return -ENOSPC;
			pae->mtu_tbl[i].refcnt++;
			return i;
		}
		if (free_idx < 0 && pae->mtu_tbl[i].refcnt == 0)
			free_idx = i;
	}

	if (free_idx < 0)
		return -ENOSPC;

	pae->mtu_tbl[free_idx].mtu = mtu;
	err = gswip_pae_mtu_hw_write(pae, free_idx, mtu, false);
	if (err)
		return err;
	pae->mtu_tbl[free_idx].refcnt = 1;
	return free_idx;
}

static void gswip_pae_mtu_put(struct gswip_pae *pae, u8 idx)
{
	int err;

	if (idx >= GSWIP_PAE_MTU_SIZE || !pae->mtu_tbl[idx].refcnt)
		return;
	if (--pae->mtu_tbl[idx].refcnt == 0) {
		pae->mtu_tbl[idx].mtu = 0;
		err = gswip_pae_mtu_hw_write(pae, idx, 0, true);
		if (err)
			dev_warn_ratelimited(pae->priv->dev,
					     "PAE clear MTU slot %u failed: %d\n",
					     idx, err);
	}
}

static int gswip_pae_pppoe_hw_write(struct gswip_pae *pae, u8 idx, u16 sid,
				    bool clear)
{
	struct gswip_pae_rtbl_op op = {
		.table = GSWIP_PAE_TBL_PPPOE,
		.opmod = GSWIP_PAE_RTBL_CTRL_OPMOD_ADWR,
		.index = idx,
		.valid = !clear,
	};

	if (!clear)
		op.val[0] = sid;

	return gswip_pae_rtbl_write(pae->priv, &op, 0, 1);
}

static int gswip_pae_pppoe_get(struct gswip_pae *pae, u16 sid)
{
	int i, free_idx = -1, err;

	for (i = 0; i < GSWIP_PAE_PPPOE_SIZE; i++) {
		if (pae->pppoe_tbl[i].refcnt > 0 &&
		    pae->pppoe_tbl[i].sid == sid) {
			if (pae->pppoe_tbl[i].refcnt == U16_MAX)
				return -ENOSPC;
			pae->pppoe_tbl[i].refcnt++;
			return i;
		}
		if (free_idx < 0 && pae->pppoe_tbl[i].refcnt == 0)
			free_idx = i;
	}

	if (free_idx < 0)
		return -ENOSPC;

	pae->pppoe_tbl[free_idx].sid = sid;
	err = gswip_pae_pppoe_hw_write(pae, free_idx, sid, false);
	if (err)
		return err;
	pae->pppoe_tbl[free_idx].refcnt = 1;
	return free_idx;
}

static void gswip_pae_pppoe_put(struct gswip_pae *pae, u8 idx)
{
	int err;

	if (idx >= GSWIP_PAE_PPPOE_SIZE || !pae->pppoe_tbl[idx].refcnt)
		return;
	if (--pae->pppoe_tbl[idx].refcnt == 0) {
		pae->pppoe_tbl[idx].sid = 0;
		err = gswip_pae_pppoe_hw_write(pae, idx, 0, true);
		if (err)
			dev_warn_ratelimited(pae->priv->dev,
					     "PAE clear PPPoE slot %u failed: %d\n",
					     idx, err);
	}
}

/* Free-list helpers (caller holds pae->lock) */

static void gswip_pae_free_remove(struct gswip_pae *pae, u16 idx)
{
	struct gswip_pae_node *n = &pae->nodes[idx];

	if (!n->in_free)
		return;
	if (n->free_prev >= 0)
		pae->nodes[n->free_prev].free_next = n->free_next;
	else
		pae->free_head = n->free_next;
	if (n->free_next >= 0)
		pae->nodes[n->free_next].free_prev = n->free_prev;
	else
		pae->free_tail = n->free_prev;

	n->free_prev = -1;
	n->free_next = -1;
	n->in_free = false;
	pae->free_cnt--;
}

static void gswip_pae_free_push_tail(struct gswip_pae *pae, u16 idx)
{
	struct gswip_pae_node *n = &pae->nodes[idx];

	if (n->in_free)
		return;
	n->in_free = true;
	n->free_next = -1;
	n->free_prev = pae->free_tail;
	if (pae->free_tail >= 0)
		pae->nodes[pae->free_tail].free_next = idx;
	else
		pae->free_head = idx;
	pae->free_tail = idx;
	pae->free_cnt++;
}

static int gswip_pae_hw_update_next(struct gswip_pae *pae, u16 idx)
{
	struct gswip_pae_node *n = &pae->nodes[idx];
	struct gswip_pae_rtbl_op op = {
		.table = GSWIP_PAE_TBL_SESSION,
		.opmod = GSWIP_PAE_RTBL_CTRL_OPMOD_ADRD,
		.index = idx,
	};
	int err;

	err = gswip_pae_rtbl_read(pae->priv, &op);
	if (err)
		return err;

	op.opmod = GSWIP_PAE_RTBL_CTRL_OPMOD_NEXT;
	op.valid = n->valid;
	op.key[4] = (op.key[4] & ~BIT(15)) | (n->valid ? BIT(15) : 0);
	op.key[5] = n->hw_next;
	return gswip_pae_rtbl_write(pae->priv, &op, 6, 13);
}

static bool gswip_pae_node_matches_key(const struct gswip_pae_node *n,
				       const struct xrx500_pae_flow *flow,
				       u8 ext_id)
{
	if (n->is_ipv6 != flow->is_ipv6 || n->ext_id != ext_id ||
	    n->src_port != flow->src_port || n->dst_port != flow->dst_port)
		return false;

	if (!flow->is_ipv6)
		return n->src_ip.ip4 == flow->src_ip.ip4 &&
		       n->dst_ip.ip4 == flow->dst_ip.ip4;

	return memcmp(n->src_ip.ip6, flow->src_ip.ip6, sizeof(n->src_ip.ip6)) == 0 &&
	       memcmp(n->dst_ip.ip6, flow->dst_ip.ip6, sizeof(n->dst_ip.ip6)) == 0;
}

static s16 gswip_pae_handle_alloc(struct gswip_pae *pae)
{
	s16 h = pae->handle_free_head;

	if (h < 0)
		return -1;
	pae->handle_free_head = pae->handle_free_next[h];
	pae->handle_free_next[h] = -1;
	return h;
}

static void gswip_pae_handle_free(struct gswip_pae *pae, s16 h)
{
	if (h < 0 || h >= GSWIP_PAE_SESS_SIZE)
		return;
	pae->handle_to_slot[h] = -1;
	pae->handle_free_next[h] = pae->handle_free_head;
	pae->handle_free_head = h;
}

/*
 * Relocate a foreign non-head overflow node currently occupying slot @old_slot
 * to a free slot so @old_slot becomes free to serve as its own bucket head.
 * Caller holds pae->lock. On success, @old_slot is back on the free list and
 * the foreign bucket's HW/SW chain transparently traverses the new slot.
 */
/*
 * Pin an extra reference on every sub-table entry referenced by @n so a
 * quarantined HW session copy cannot have its IP/MAC/MTU indices reallocated
 * if the live flow is later deleted. Caller holds pae->lock.
 */
static void gswip_pae_pin_subtables(struct gswip_pae *pae,
				    const struct gswip_pae_node *n)
{
	/* Each session references at most 3 IP / 2 MAC / 1 MTU entries */
	static_assert(GSWIP_PAE_SESS_SIZE * 3 < U16_MAX);

	if (n->dst_ip_idx < GSWIP_PAE_IP_USABLE &&
	    pae->ip_tbl[n->dst_ip_idx].refcnt > 0 &&
	    pae->ip_tbl[n->dst_ip_idx].refcnt < U16_MAX)
		pae->ip_tbl[n->dst_ip_idx].refcnt++;
	if (n->src_ip_idx < GSWIP_PAE_IP_USABLE &&
	    pae->ip_tbl[n->src_ip_idx].refcnt > 0 &&
	    pae->ip_tbl[n->src_ip_idx].refcnt < U16_MAX)
		pae->ip_tbl[n->src_ip_idx].refcnt++;
	if (n->nat_ip_idx < GSWIP_PAE_IP_USABLE &&
	    pae->ip_tbl[n->nat_ip_idx].refcnt > 0 &&
	    pae->ip_tbl[n->nat_ip_idx].refcnt < U16_MAX)
		pae->ip_tbl[n->nat_ip_idx].refcnt++;
	if (n->src_mac_idx > 0 && n->src_mac_idx < GSWIP_PAE_MAC_SIZE &&
	    pae->mac_tbl[n->src_mac_idx].refcnt > 0 &&
	    pae->mac_tbl[n->src_mac_idx].refcnt < U16_MAX)
		pae->mac_tbl[n->src_mac_idx].refcnt++;
	if (n->dst_mac_idx > 0 && n->dst_mac_idx < GSWIP_PAE_MAC_SIZE &&
	    pae->mac_tbl[n->dst_mac_idx].refcnt > 0 &&
	    pae->mac_tbl[n->dst_mac_idx].refcnt < U16_MAX)
		pae->mac_tbl[n->dst_mac_idx].refcnt++;
	if (n->mtu_idx < GSWIP_PAE_MTU_SIZE &&
	    pae->mtu_tbl[n->mtu_idx].refcnt > 0 &&
	    pae->mtu_tbl[n->mtu_idx].refcnt < U16_MAX)
		pae->mtu_tbl[n->mtu_idx].refcnt++;
	if (n->pppoe_idx < GSWIP_PAE_PPPOE_SIZE &&
	    pae->pppoe_tbl[n->pppoe_idx].refcnt > 0 &&
	    pae->pppoe_tbl[n->pppoe_idx].refcnt < U16_MAX)
		pae->pppoe_tbl[n->pppoe_idx].refcnt++;
	if (n->eg_vlan_idx >= GSWIP_PAE_EG_VLAN_DYN_START &&
	    n->eg_vlan_idx < GSWIP_PAE_EG_VLAN_DYN_SIZE &&
	    pae->eg_vlan_tbl[n->eg_vlan_idx].refcnt > 0 &&
	    pae->eg_vlan_tbl[n->eg_vlan_idx].refcnt < U16_MAX)
		pae->eg_vlan_tbl[n->eg_vlan_idx].refcnt++;
}

static int gswip_pae_eg_vlan_hw_write(struct gswip_priv *priv, u8 idx,
				      u16 val0, u16 val1);
static int gswip_pae_eg_vlan_get(struct gswip_pae *pae, bool vlan_pop,
				 bool vlan_push, u16 vid);
static void gswip_pae_eg_vlan_put(struct gswip_pae *pae, u8 idx);

static void gswip_pae_release_subtables(struct gswip_pae *pae,
					struct gswip_pae_node *n)
{
	if (n->dst_ip_idx < GSWIP_PAE_IP_USABLE)
		gswip_pae_ip_put(pae, n->dst_ip_idx);
	if (n->src_ip_idx < GSWIP_PAE_IP_USABLE)
		gswip_pae_ip_put(pae, n->src_ip_idx);
	if (n->nat_ip_idx != GSWIP_PAE_IP_NONE &&
	    n->nat_ip_idx < GSWIP_PAE_IP_USABLE)
		gswip_pae_ip_put(pae, n->nat_ip_idx);
	if (n->src_mac_idx > 0 && n->src_mac_idx < GSWIP_PAE_MAC_SIZE)
		gswip_pae_mac_put(pae, n->src_mac_idx);
	if (n->dst_mac_idx > 0 && n->dst_mac_idx < GSWIP_PAE_MAC_SIZE)
		gswip_pae_mac_put(pae, n->dst_mac_idx);
	if (n->mtu_idx < GSWIP_PAE_MTU_SIZE)
		gswip_pae_mtu_put(pae, n->mtu_idx);
	if (n->pppoe_idx < GSWIP_PAE_PPPOE_SIZE)
		gswip_pae_pppoe_put(pae, n->pppoe_idx);
	n->pppoe_idx = GSWIP_PAE_PPPOE_NONE;
	if (n->eg_vlan_idx >= GSWIP_PAE_EG_VLAN_DYN_START &&
	    n->eg_vlan_idx < GSWIP_PAE_EG_VLAN_DYN_SIZE)
		gswip_pae_eg_vlan_put(pae, n->eg_vlan_idx);
	n->eg_vlan_idx = GSWIP_PAE_EG_VLAN_NOOP_IDX;
}

#define GSWIP_PAE_RECLAIM_MAX_FAILS		5

static void gswip_pae_disable_pce_rules(struct gswip_priv *priv);

static void gswip_pae_schedule_reclaim(struct gswip_pae *pae)
{
	if (pae->ready && pae->quarantined_cnt > 0)
		schedule_delayed_work(&pae->reclaim_work, HZ);
}

/*
 * Attempt to reclaim quarantined session slots once the PAE routing table
 * hardware recovers from a transient timeout. Caller holds pae->lock.
 */
static void gswip_pae_reclaim_quarantined_locked(struct gswip_pae *pae)
{
	unsigned int idx;
	bool had_error = false;

	if (!pae->ready || pae->quarantined_cnt == 0)
		return;

	for (idx = 0; idx < GSWIP_PAE_SESS_SIZE && pae->quarantined_cnt > 0; idx++) {
		struct gswip_pae_node *n = &pae->nodes[idx];
		struct gswip_pae_rtbl_op op = {};
		int err;

		if (!n->quarantined)
			continue;

		if (n->hw_stale_live) {
			op.table = GSWIP_PAE_TBL_SESSION;
			op.opmod = GSWIP_PAE_RTBL_CTRL_OPMOD_ADWR;
			op.index = idx;
			op.valid = false;
			op.key[5] = n->hw_next;
			err = gswip_pae_rtbl_write(pae->priv, &op, 6, 13);
			if (err) {
				had_error = true;
				break;
			}
			n->hw_stale_live = false;
			if (n->handle >= 0) {
				s16 h = n->handle;

				n->handle = -1;
				gswip_pae_handle_free(pae, h);
			}
			if (n->sub_pinned) {
				gswip_pae_release_subtables(pae, n);
				n->sub_pinned = false;
			}
		}

		if (idx != n->hval) {
			s16 prev = n->chain_prev;
			s16 next = n->chain_next;
			u16 hval = n->hval;

			if (prev >= 0) {
				pae->nodes[prev].chain_next = next;
				pae->nodes[prev].hw_next =
					(next >= 0) ? (u16)next : (u16)prev;
				err = gswip_pae_hw_update_next(pae, prev);
				if (err) {
					pae->nodes[prev].chain_next = idx;
					pae->nodes[prev].hw_next = idx;
					had_error = true;
					break;
				}
				if (next >= 0)
					pae->nodes[next].chain_prev = prev;
				n->chain_prev = -1;
				n->chain_next = -1;
			}

			n->hw_next = idx;
			err = gswip_pae_hw_update_next(pae, idx);
			if (err) {
				had_error = true;
				break;
			}
			n->quarantined = false;
			pae->quarantined_cnt--;
			pae->stat_reclaimed++;
			gswip_pae_free_push_tail(pae, idx);

			if (pae->bucket_valid_cnt[hval] == 0 &&
			    !pae->nodes[hval].in_free &&
			    !pae->nodes[hval].quarantined &&
			    pae->nodes[hval].hval == hval &&
			    pae->nodes[hval].chain_next < 0) {
				struct gswip_pae_node *hn = &pae->nodes[hval];

				hn->chain_prev = -1;
				hn->chain_next = -1;
				hn->hw_next = hval;
				if (gswip_pae_hw_update_next(pae, hval) == 0) {
					gswip_pae_free_push_tail(pae, hval);
				} else {
					hn->quarantined = true;
					pae->quarantined_cnt++;
					pae->stat_quarantined++;
					had_error = true;
					break;
				}
			}
		} else if (n->chain_next < 0 &&
			   pae->bucket_valid_cnt[idx] == 0) {
			n->chain_prev = -1;
			n->chain_next = -1;
			n->hw_next = idx;
			err = gswip_pae_hw_update_next(pae, idx);
			if (err) {
				had_error = true;
				break;
			}
			n->quarantined = false;
			pae->quarantined_cnt--;
			pae->stat_reclaimed++;
			gswip_pae_free_push_tail(pae, idx);
		} else {
			/* Head slot still anchors valid children: now a clean stub */
			n->quarantined = false;
			pae->quarantined_cnt--;
			pae->stat_reclaimed++;
		}
	}

	if (!had_error) {
		pae->reclaim_failures = 0;
	} else {
		pae->reclaim_failures++;
		if (pae->reclaim_failures >= GSWIP_PAE_RECLAIM_MAX_FAILS) {
			dev_err(pae->priv->dev,
				"PAE quarantine reclaim failed %u times (%u slots stuck); disabling HW offload\n",
				pae->reclaim_failures, pae->quarantined_cnt);
			pae->ready = false;
			gswip_pae_disable_pce_rules(pae->priv);
		} else {
			gswip_pae_schedule_reclaim(pae);
		}
	}
}

static void gswip_pae_reclaim_work_fn(struct work_struct *work)
{
	struct gswip_pae *pae =
		container_of(to_delayed_work(work), struct gswip_pae, reclaim_work);

	mutex_lock(&pae->lock);
	gswip_pae_reclaim_quarantined_locked(pae);
	mutex_unlock(&pae->lock);
}

static u32 gswip_pae_byte_delta(u32 cur, u32 prev)
{
	/*
	 * A genuine 32-bit byte-counter wraparound between stats polls only
	 * occurs when prev is near U32_MAX and cur has wrapped near 0 (at
	 * 1 Gbps a flow advances at most ~250 MiB per ~2 s poll, so a
	 * 512 MiB wrap window covers 2x wire rate with margin). If cur < prev
	 * outside that window, the HW counter was reset or glitched; report
	 * cur rather than inflating stats by ~2-4 GiB.
	 */
	if (cur >= prev)
		return cur - prev;
	if (prev >= 0xE0000000U && cur < 0x20000000U)
		return (u32)(cur - prev);
	return cur;
}

static int gswip_pae_relocate_slot(struct gswip_pae *pae, u16 old_slot)
{
	struct gswip_pae_node *old_n = &pae->nodes[old_slot];
	struct gswip_pae_node *new_n;
	struct gswip_pae_rtbl_op op = {
		.table = GSWIP_PAE_TBL_SESSION,
		.opmod = GSWIP_PAE_RTBL_CTRL_OPMOD_ADRD,
		.index = old_slot,
	};
	struct gswip_pae_rtbl_op rop = {
		.table = GSWIP_PAE_TBL_SESSION,
		.opmod = GSWIP_PAE_RTBL_CTRL_OPMOD_ADRD,
		.index = old_slot,
	};
	struct gswip_pae_rtbl_op inv = {};
	s16 prev = old_n->chain_prev;
	s16 next = old_n->chain_next;
	u16 new_slot, new_hw_next;
	u32 pre_bytes;
	int err;

	if (WARN_ON_ONCE(!old_n->valid || old_n->in_free ||
			 old_n->hval == old_slot || prev < 0 ||
			 old_n->handle < 0))
		return -EINVAL;

	if (pae->free_head < 0)
		return -ENOSPC;

	new_slot = pae->free_head;
	gswip_pae_free_remove(pae, new_slot);
	new_n = &pae->nodes[new_slot];

	/* 1. Snapshot the live HW session entry at old_slot */
	err = gswip_pae_rtbl_read(pae->priv, &op);
	if (err) {
		gswip_pae_free_push_tail(pae, new_slot);
		return err;
	}
	pre_bytes = (u32)op.val[10] | ((u32)op.val[11] << 16);

	/* 2. Install identical entry at new_slot pointing to next (or self) */
	new_hw_next = (next >= 0) ? (u16)next : new_slot;
	op.opmod = GSWIP_PAE_RTBL_CTRL_OPMOD_ADWR;
	op.index = new_slot;
	op.valid = true;
	op.key[4] |= BIT(15);
	op.key[5] = new_hw_next;

	err = gswip_pae_rtbl_write(pae->priv, &op, 6, 13);
	if (err) {
		gswip_pae_free_push_tail(pae, new_slot);
		return err;
	}

	/* 3. Repoint predecessor in HW from old_slot -> new_slot */
	pae->nodes[prev].hw_next = new_slot;
	err = gswip_pae_hw_update_next(pae, prev);
	if (err) {
		pae->nodes[prev].hw_next = old_slot;
		inv.table = GSWIP_PAE_TBL_SESSION;
		inv.opmod = GSWIP_PAE_RTBL_CTRL_OPMOD_ADWR;
		inv.index = new_slot;
		inv.valid = false;
		inv.key[5] = new_slot;
		if (gswip_pae_rtbl_write(pae->priv, &inv, 6, 13)) {
			new_n->valid = false;
			new_n->handle = -1;
			new_n->hval = new_slot;
			new_n->hw_next = new_slot;
			new_n->chain_prev = -1;
			new_n->chain_next = -1;
			new_n->dst_ip_idx = old_n->dst_ip_idx;
			new_n->src_ip_idx = old_n->src_ip_idx;
			new_n->nat_ip_idx = old_n->nat_ip_idx;
			new_n->src_mac_idx = old_n->src_mac_idx;
			new_n->dst_mac_idx = old_n->dst_mac_idx;
			new_n->mtu_idx = old_n->mtu_idx;
			new_n->pppoe_idx = old_n->pppoe_idx;
			new_n->eg_vlan_idx = old_n->eg_vlan_idx;
			gswip_pae_pin_subtables(pae, new_n);
			new_n->sub_pinned = true;
			new_n->quarantined = true;
			new_n->hw_stale_live = true;
			pae->quarantined_cnt++;
			pae->stat_quarantined++;
			gswip_pae_schedule_reclaim(pae);
			dev_warn_ratelimited(pae->priv->dev,
					     "PAE relocate unwind clear slot %u failed (quarantining slot)\n",
					     new_slot);
		} else {
			gswip_pae_free_push_tail(pae, new_slot);
		}
		return err;
	}

	/* 4. Copy SW metadata to new_slot and update chain + handle mapping */
	new_n->valid = true;
	new_n->sub_pinned = false;
	new_n->handle = old_n->handle;
	new_n->hval = old_n->hval;
	new_n->hw_next = new_hw_next;
	new_n->chain_prev = prev;
	new_n->chain_next = next;
	new_n->dst_ip_idx = old_n->dst_ip_idx;
	new_n->src_ip_idx = old_n->src_ip_idx;
	new_n->nat_ip_idx = old_n->nat_ip_idx;
	new_n->src_mac_idx = old_n->src_mac_idx;
	new_n->dst_mac_idx = old_n->dst_mac_idx;
	new_n->mtu_idx = old_n->mtu_idx;
	new_n->pppoe_idx = old_n->pppoe_idx;
	new_n->eg_vlan_idx = old_n->eg_vlan_idx;
	new_n->ext_id = old_n->ext_id;
	new_n->is_ipv6 = old_n->is_ipv6;
	new_n->l4proto = old_n->l4proto;
	new_n->src_ip = old_n->src_ip;
	new_n->dst_ip = old_n->dst_ip;
	new_n->src_port = old_n->src_port;
	new_n->dst_port = old_n->dst_port;
	new_n->dst_port_map = old_n->dst_port_map;
	new_n->dst_subif_id = old_n->dst_subif_id;
	new_n->last_bytes = old_n->last_bytes;
	new_n->pending_bytes = old_n->pending_bytes;
	new_n->total_bytes = old_n->total_bytes;

	pae->nodes[prev].chain_next = new_slot;
	if (next >= 0)
		pae->nodes[next].chain_prev = new_slot;
	pae->handle_to_slot[new_n->handle] = new_slot;

	/*
	 * 5. Carry any bytes counted at old_slot during step 1..3 in
	 * pending_bytes so the next flow_stats() (or flow_del()) reports them
	 * accurately to both nf_flow_table and debugfs stats.
	 */
	if (gswip_pae_rtbl_read(pae->priv, &rop) == 0) {
		u32 post_bytes = (u32)rop.val[10] | ((u32)rop.val[11] << 16);
		u32 extra = gswip_pae_byte_delta(post_bytes, pre_bytes);

		new_n->pending_bytes += extra;
	}

	inv.table = GSWIP_PAE_TBL_SESSION;
	inv.opmod = GSWIP_PAE_RTBL_CTRL_OPMOD_ADWR;
	inv.index = old_slot;
	inv.valid = false;
	inv.key[5] = old_slot;
	err = gswip_pae_rtbl_write(pae->priv, &inv, 6, 13);

	old_n->valid = false;
	old_n->handle = -1;
	old_n->pending_bytes = 0;
	old_n->hval = old_slot;
	old_n->hw_next = old_slot;
	old_n->chain_prev = -1;
	old_n->chain_next = -1;
	pae->stat_relocs++;
	if (err) {
		gswip_pae_pin_subtables(pae, old_n);
		old_n->sub_pinned = true;
		old_n->quarantined = true;
		old_n->hw_stale_live = true;
		pae->quarantined_cnt++;
		pae->stat_quarantined++;
		gswip_pae_schedule_reclaim(pae);
		dev_warn_ratelimited(pae->priv->dev,
				     "PAE relocate clear slot %u failed: %d (quarantining slot)\n",
				     old_slot, err);
		return err;
	}

	gswip_pae_free_push_tail(pae, old_slot);
	return 0;
}

static int gswip_pae_flow_add(void *ctx, const struct xrx500_pae_flow *flow,
			      u16 *out_idx)
{
	struct gswip_pae *pae = ctx;
	struct gswip_pae_rtbl_op op = {};
	int dst_ip_idx = -1, src_ip_idx = -1, nat_ip_idx = GSWIP_PAE_IP_NONE;
	int src_mac_idx = -1, dst_mac_idx = -1, mtu_idx = -1;
	int pppoe_idx = GSWIP_PAE_PPPOE_NONE;
	int eg_vlan_idx = GSWIP_PAE_EG_VLAN_NOOP_IDX;
	int slot = -1, stub = -1, tail = -1;
	s16 handle = -1;
	bool appended = false, took_free = false, keep_sub = false;
	u16 hval, cur;
	u8 ext_id;
	int steps = 0, err;

	if (!pae || !pae->ready)
		return -ENODEV;
	if (flow->l4proto == IPPROTO_TCP)
		ext_id = GSWIP_PAE_EXTID_TCP;
	else if (flow->l4proto == IPPROTO_UDP)
		ext_id = GSWIP_PAE_EXTID_UDP;
	else
		return -EOPNOTSUPP;

	hval = gswip_pae_hash(flow, ext_id);

	mutex_lock(&pae->lock);

	if (!pae->ready) {
		err = -ENODEV;
		goto err_unlock;
	}

	gswip_pae_reclaim_quarantined_locked(pae);
	if (!pae->ready) {
		err = -ENODEV;
		goto err_unlock;
	}

	/*
	 * If slot @hval is currently occupied by an overflow node belonging to
	 * another bucket, relocate that foreign node first so bucket @hval
	 * owns its true head slot and never grafts onto another bucket's chain.
	 */
	if (!pae->nodes[hval].in_free && pae->nodes[hval].quarantined) {
		err = -EIO;
		pae->stat_add_errs++;
		goto err_unlock;
	}

	if (!pae->nodes[hval].in_free && pae->nodes[hval].hval != hval) {
		err = gswip_pae_relocate_slot(pae, hval);
		if (err) {
			pae->stat_add_errs++;
			goto err_unlock;
		}
	}

	/* Walk existing collision chain for duplicates, reusable stub, and tail */
	if (!pae->nodes[hval].in_free) {
		bool chain_truncated = false;

		cur = hval;
		for (;;) {
			struct gswip_pae_node *n = &pae->nodes[cur];

			if (n->valid && gswip_pae_node_matches_key(n, flow, ext_id)) {
				err = -EEXIST;
				goto err_unlock;
			}
			/*
			 * Reject adding a duplicate 5-tuple behind an on-chain
			 * slot whose HW entry failed invalidation and may still
			 * be live (which would shadow the new flow with stale
			 * NAT/MAC). Slots quarantined only for unlink failure
			 * were already invalidated in HW and do not shadow.
			 */
			if (n->hw_stale_live && gswip_pae_node_matches_key(n, flow, ext_id)) {
				err = -EBUSY;
				goto err_unlock;
			}
			if (!n->valid && !n->quarantined && stub < 0)
				stub = cur;
			tail = cur;
			steps++;
			if (n->chain_next < 0)
				break;
			if (steps >= GSWIP_PAE_MAX_CHAIN) {
				chain_truncated = true;
				break;
			}
			cur = n->chain_next;
		}
		if (chain_truncated || (stub < 0 && steps >= GSWIP_PAE_MAX_CHAIN)) {
			err = -ENOSPC;
			goto err_unlock;
		}
		if (stub < 0 && pae->free_head < 0) {
			err = -ENOSPC;
			goto err_unlock;
		}
	}

	handle = gswip_pae_handle_alloc(pae);
	if (handle < 0) {
		err = -ENOSPC;
		goto err_unlock;
	}

	/* Allocate refcounted sub-table entries */
	if (!flow->is_ipv6) {
		dst_ip_idx = gswip_pae_ip_get_v4(pae, flow->dst_ip.ip4);
		if (dst_ip_idx < 0) {
			err = dst_ip_idx;
			goto err_sub;
		}
		src_ip_idx = gswip_pae_ip_get_v4(pae, flow->src_ip.ip4);
		if (src_ip_idx < 0) {
			err = src_ip_idx;
			goto err_sub;
		}
		if (flow->nat_mode >= XRX500_PAE_MODE_NAT) {
			nat_ip_idx = gswip_pae_ip_get_v4(pae, flow->nat_ip4);
			if (nat_ip_idx < 0) {
				err = nat_ip_idx;
				goto err_sub;
			}
		}
	} else {
		if (flow->nat_mode >= XRX500_PAE_MODE_NAT) {
			err = -EOPNOTSUPP;
			goto err_sub;
		}
		dst_ip_idx = gswip_pae_ip_get_v6(pae, flow->dst_ip.ip6);
		if (dst_ip_idx < 0) {
			err = dst_ip_idx;
			goto err_sub;
		}
		src_ip_idx = gswip_pae_ip_get_v6(pae, flow->src_ip.ip6);
		if (src_ip_idx < 0) {
			err = src_ip_idx;
			goto err_sub;
		}
	}

	mtu_idx = gswip_pae_mtu_get(pae, flow->mtu ? flow->mtu : ETH_DATA_LEN);
	if (mtu_idx < 0) {
		err = mtu_idx;
		goto err_sub;
	}
	src_mac_idx = gswip_pae_mac_get(pae, flow->src_mac, true);
	if (src_mac_idx < 0) {
		err = src_mac_idx;
		goto err_sub;
	}
	dst_mac_idx = gswip_pae_mac_get(pae, flow->dst_mac, false);
	if (dst_mac_idx < 0) {
		err = dst_mac_idx;
		goto err_sub;
	}
	if (flow->pppoe_en) {
		pppoe_idx = gswip_pae_pppoe_get(pae, flow->pppoe_sid);
		if (pppoe_idx < 0) {
			err = pppoe_idx;
			pppoe_idx = GSWIP_PAE_PPPOE_NONE;
			goto err_sub;
		}
	}
	eg_vlan_idx = gswip_pae_eg_vlan_get(pae, flow->vlan_pop,
					    flow->vlan_push,
					    flow->out_vlan_id);
	if (eg_vlan_idx < 0) {
		err = eg_vlan_idx;
		eg_vlan_idx = GSWIP_PAE_EG_VLAN_NOOP_IDX;
		goto err_sub;
	}

	/* Select session table slot */
	if (pae->nodes[hval].in_free) {
		gswip_pae_free_remove(pae, hval);
		slot = hval;
		pae->nodes[slot].hval = hval;
		pae->nodes[slot].hw_next = slot;
		pae->nodes[slot].chain_prev = -1;
		pae->nodes[slot].chain_next = -1;
		took_free = true;
	} else if (stub >= 0) {
		slot = stub;
		/* Keep existing chain_prev/chain_next/hw_next intact */
	} else {
		slot = pae->free_head;
		gswip_pae_free_remove(pae, slot);
		pae->nodes[slot].hval = hval;
		pae->nodes[slot].hw_next = slot;
		pae->nodes[slot].chain_prev = tail;
		pae->nodes[slot].chain_next = -1;
		appended = true;
		took_free = true;
	}

	/* Build HW session table entry */
	op.table = GSWIP_PAE_TBL_SESSION;
	op.opmod = GSWIP_PAE_RTBL_CTRL_OPMOD_ADWR;
	op.index = slot;
	op.valid = true;

	op.key[0] = dst_ip_idx & 0x7FF;
	op.key[1] = src_ip_idx & 0x7FF;
	op.key[2] = flow->dst_port;
	op.key[3] = flow->src_port;
	op.key[4] = BIT(15) | (ext_id & 0xFF);
	op.key[5] = pae->nodes[slot].hw_next;

	op.val[0] = flow->dst_port_map;
	op.val[1] = (flow->dst_subif_id & 0x1FFFU) << 3; /* DstSubIfId (0 for wired) */
	op.val[2] = nat_ip_idx & 0x7FF;
	op.val[3] = (flow->nat_mode == XRX500_PAE_MODE_NAPT) ? flow->nat_port : 0;
	op.val[4] = (mtu_idx & 0x7) | ((src_mac_idx & 0xFF) << 8);
	op.val[5] = dst_mac_idx & 0x1FF;
	op.val[6] = flow->pppoe_en ? (pppoe_idx & 0xF) : 0; /* PPPoE idx / no tunnel */
	op.val[7] = 0x3F << 8; /* RTP measurement disabled */
	op.val[8] = eg_vlan_idx & 0x3F; /* Session FID -> PCE_EG_VLAN index, FlowId=0 */
	op.val[9] = 0; /* DSCP/TC remarking disabled */
	op.val[10] = 0; /* session byte counter low */
	op.val[11] = 0; /* session byte counter high */
	op.val[12] = (flow->upstream ? BIT(0) : 0) |
		     (flow->pppoe_en ? BIT(1) : 0) |
		     (((u16)(flow->nat_mode & 0x3)) << 2) |
		     BIT(12); /* bTTLDecrement = 1 */

	err = gswip_pae_rtbl_write(pae->priv, &op, 6, 13);
	if (err) {
		if (err == -ETIMEDOUT) {
			struct gswip_pae_node *qn = &pae->nodes[slot];

			qn->valid = false;
			qn->handle = -1;
			qn->dst_ip_idx = dst_ip_idx;
			qn->src_ip_idx = src_ip_idx;
			qn->nat_ip_idx = nat_ip_idx;
			qn->src_mac_idx = src_mac_idx;
			qn->dst_mac_idx = dst_mac_idx;
			qn->mtu_idx = mtu_idx;
			qn->pppoe_idx = pppoe_idx;
			qn->eg_vlan_idx = (u8)eg_vlan_idx;
			qn->ext_id = ext_id;
			qn->is_ipv6 = flow->is_ipv6;
			qn->l4proto = flow->l4proto;
			if (!flow->is_ipv6) {
				qn->src_ip.ip4 = flow->src_ip.ip4;
				qn->dst_ip.ip4 = flow->dst_ip.ip4;
			} else {
				memcpy(qn->src_ip.ip6, flow->src_ip.ip6,
				       sizeof(qn->src_ip.ip6));
				memcpy(qn->dst_ip.ip6, flow->dst_ip.ip6,
				       sizeof(qn->dst_ip.ip6));
			}
			qn->src_port = flow->src_port;
			qn->dst_port = flow->dst_port;
			if (appended) {
				qn->hval = slot;
				qn->hw_next = slot;
				qn->chain_prev = -1;
				qn->chain_next = -1;
			}
			qn->sub_pinned = true;
			qn->quarantined = true;
			qn->hw_stale_live = true;
			pae->quarantined_cnt++;
			pae->stat_quarantined++;
			gswip_pae_schedule_reclaim(pae);
			took_free = false;
			keep_sub = true;
		}
		goto err_slot;
	}

	if (appended) {
		pae->nodes[tail].chain_next = slot;
		pae->nodes[tail].hw_next = slot;
		err = gswip_pae_hw_update_next(pae, tail);
		if (err) {
			bool tail_may_link_slot = (err == -ETIMEDOUT);
			bool hw_clear_failed;

			if (tail_may_link_slot) {
				struct gswip_pae_rtbl_op chk = {
					.table = GSWIP_PAE_TBL_SESSION,
					.opmod = GSWIP_PAE_RTBL_CTRL_OPMOD_ADRD,
					.index = tail,
				};

				if (!gswip_pae_rtbl_read(pae->priv, &chk) &&
				    chk.key[5] != slot)
					tail_may_link_slot = false;
			}

			if (!tail_may_link_slot) {
				pae->nodes[tail].chain_next = -1;
				pae->nodes[tail].hw_next = tail;
			}

			/* Invalidate newly written slot; quarantine if HW clear
			 * fails or if tail->hw_next may have latched to slot on
			 * an RTBL timeout (keeping chain_prev = tail so reclaim
			 * cleanly unlinks tail in HW before reusing slot).
			 */
			op.valid = false;
			op.key[4] = 0;
			hw_clear_failed = !!gswip_pae_rtbl_write(pae->priv, &op, 6, 13);
			if (hw_clear_failed || tail_may_link_slot) {
				struct gswip_pae_node *qn = &pae->nodes[slot];

				qn->valid = false;
				qn->handle = -1;
				qn->hval = tail_may_link_slot ? hval : slot;
				qn->hw_next = slot;
				qn->chain_prev = tail_may_link_slot ? tail : -1;
				qn->chain_next = -1;
				qn->dst_ip_idx = dst_ip_idx;
				qn->src_ip_idx = src_ip_idx;
				qn->nat_ip_idx = nat_ip_idx;
				qn->src_mac_idx = src_mac_idx;
				qn->dst_mac_idx = dst_mac_idx;
				qn->mtu_idx = mtu_idx;
				qn->pppoe_idx = pppoe_idx;
				qn->eg_vlan_idx = (u8)eg_vlan_idx;
				qn->ext_id = ext_id;
				qn->is_ipv6 = flow->is_ipv6;
				qn->l4proto = flow->l4proto;
				if (!flow->is_ipv6) {
					qn->src_ip.ip4 = flow->src_ip.ip4;
					qn->dst_ip.ip4 = flow->dst_ip.ip4;
				} else {
					memcpy(qn->src_ip.ip6, flow->src_ip.ip6,
					       sizeof(qn->src_ip.ip6));
					memcpy(qn->dst_ip.ip6, flow->dst_ip.ip6,
					       sizeof(qn->dst_ip.ip6));
				}
				qn->src_port = flow->src_port;
				qn->dst_port = flow->dst_port;
				qn->sub_pinned = hw_clear_failed;
				qn->quarantined = true;
				qn->hw_stale_live = hw_clear_failed;
				pae->quarantined_cnt++;
				pae->stat_quarantined++;
				gswip_pae_schedule_reclaim(pae);
				took_free = false;
				keep_sub = hw_clear_failed;
			}
			goto err_slot;
		}
	}

	/* Commit SW bookkeeping */
	{
		struct gswip_pae_node *n = &pae->nodes[slot];

		n->valid = true;
		n->hw_stale_live = false;
		n->sub_pinned = false;
		n->handle = handle;
		n->dst_ip_idx = dst_ip_idx;
		n->src_ip_idx = src_ip_idx;
		n->nat_ip_idx = nat_ip_idx;
		n->src_mac_idx = src_mac_idx;
		n->dst_mac_idx = dst_mac_idx;
		n->mtu_idx = mtu_idx;
		n->pppoe_idx = pppoe_idx;
		n->eg_vlan_idx = (u8)eg_vlan_idx;
		n->ext_id = ext_id;
		n->is_ipv6 = flow->is_ipv6;
		n->l4proto = flow->l4proto;
		if (!flow->is_ipv6) {
			n->src_ip.ip4 = flow->src_ip.ip4;
			n->dst_ip.ip4 = flow->dst_ip.ip4;
		} else {
			memcpy(n->src_ip.ip6, flow->src_ip.ip6, sizeof(n->src_ip.ip6));
			memcpy(n->dst_ip.ip6, flow->dst_ip.ip6, sizeof(n->dst_ip.ip6));
		}
		n->src_port = flow->src_port;
		n->dst_port = flow->dst_port;
		n->dst_port_map = flow->dst_port_map;
		n->dst_subif_id = flow->dst_subif_id;
		n->last_bytes = 0;
		n->pending_bytes = 0;
		n->total_bytes = 0;
	}

	pae->handle_to_slot[handle] = slot;
	pae->bucket_valid_cnt[hval]++;
	pae->active_cnt++;
	pae->stat_adds++;
	*out_idx = (u16)handle;

	mutex_unlock(&pae->lock);
	return 0;

err_slot:
	if (took_free) {
		pae->nodes[slot].hw_next = slot;
		pae->nodes[slot].chain_prev = -1;
		pae->nodes[slot].chain_next = -1;
		gswip_pae_free_push_tail(pae, slot);
	}
err_sub:
	if (!keep_sub) {
		if (eg_vlan_idx >= GSWIP_PAE_EG_VLAN_DYN_START &&
		    eg_vlan_idx < GSWIP_PAE_EG_VLAN_DYN_SIZE)
			gswip_pae_eg_vlan_put(pae, eg_vlan_idx);
		if (pppoe_idx != GSWIP_PAE_PPPOE_NONE && pppoe_idx >= 0)
			gswip_pae_pppoe_put(pae, pppoe_idx);
		if (dst_mac_idx > 0)
			gswip_pae_mac_put(pae, dst_mac_idx);
		if (src_mac_idx > 0)
			gswip_pae_mac_put(pae, src_mac_idx);
		if (mtu_idx >= 0)
			gswip_pae_mtu_put(pae, mtu_idx);
		if (nat_ip_idx != GSWIP_PAE_IP_NONE && nat_ip_idx >= 0)
			gswip_pae_ip_put(pae, nat_ip_idx);
		if (src_ip_idx >= 0)
			gswip_pae_ip_put(pae, src_ip_idx);
		if (dst_ip_idx >= 0)
			gswip_pae_ip_put(pae, dst_ip_idx);
	}
	if (handle >= 0)
		gswip_pae_handle_free(pae, handle);
	pae->stat_add_errs++;
err_unlock:
	mutex_unlock(&pae->lock);
	return err;
}

static int gswip_pae_flow_del(void *ctx, u16 handle)
{
	struct gswip_pae *pae = ctx;
	struct gswip_pae_rtbl_op op = {};
	struct gswip_pae_node *n;
	s16 idx_s;
	u16 idx, hval;
	int err;

	if (!pae || handle >= GSWIP_PAE_SESS_SIZE)
		return -EINVAL;

	mutex_lock(&pae->lock);

	gswip_pae_reclaim_quarantined_locked(pae);

	idx_s = pae->handle_to_slot[handle];
	if (idx_s < 0 || idx_s >= GSWIP_PAE_SESS_SIZE) {
		mutex_unlock(&pae->lock);
		return -ENOENT;
	}
	idx = (u16)idx_s;

	n = &pae->nodes[idx];
	if (!n->valid) {
		mutex_unlock(&pae->lock);
		return -ENOENT;
	}

	hval = n->hval;

	/* Fold final hardware byte counter before invalidating the slot */
	if (pae->ready) {
		struct gswip_pae_rtbl_op rop = {
			.table = GSWIP_PAE_TBL_SESSION,
			.opmod = GSWIP_PAE_RTBL_CTRL_OPMOD_ADRD,
			.index = idx,
		};

		if (gswip_pae_rtbl_read(pae->priv, &rop) == 0) {
			u32 cur_bytes = (u32)rop.val[10] |
					((u32)rop.val[11] << 16);

			pae->stat_bytes += (u64)gswip_pae_byte_delta(cur_bytes,
								     n->last_bytes) +
					   n->pending_bytes;
			n->pending_bytes = 0;
			if (rop.val[12] & BIT(15))
				pae->stat_hits++;
		}
	}
	if (n->pending_bytes) {
		pae->stat_bytes += n->pending_bytes;
		n->pending_bytes = 0;
	}

	n->valid = false;
	pae->handle_to_slot[handle] = -1;
	if (pae->bucket_valid_cnt[hval] > 0)
		pae->bucket_valid_cnt[hval]--;
	if (pae->active_cnt > 0)
		pae->active_cnt--;
	pae->stat_dels++;

	/* Step 1: Invalidate entry in HW first while preserving hw_next link */
	if (!pae->ready) {
		err = -EIO;
	} else {
		op.table = GSWIP_PAE_TBL_SESSION;
		op.opmod = GSWIP_PAE_RTBL_CTRL_OPMOD_ADWR;
		op.index = idx;
		op.valid = false;
		op.key[5] = n->hw_next;
		err = gswip_pae_rtbl_write(pae->priv, &op, 6, 13);
	}
	if (err) {
		/*
		 * HW may still hold a live session in this slot referencing its
		 * IP/MAC/MTU sub-table entries and next pointer. Quarantine BOTH
		 * the slot and its handle ID (leaving sub-table refs pinned and
		 * handle out of the free pool until PAE reset/fini) so neither
		 * HW nor subsequent allocations corrupt or alias each other.
		 */
		dev_warn_ratelimited(pae->priv->dev,
				     "PAE invalidate slot %u (handle %u) failed: %d (quarantining)\n",
				     idx, handle, err);
		n->sub_pinned = true;
		n->quarantined = true;
		n->hw_stale_live = true;
		pae->quarantined_cnt++;
		pae->stat_quarantined++;
		gswip_pae_schedule_reclaim(pae);
		mutex_unlock(&pae->lock);
		return err;
	}

	n->hw_stale_live = false;
	n->handle = -1;
	gswip_pae_handle_free(pae, handle);

	/* Step 2: Release sub-table references (safe now that HW slot is invalid) */
	gswip_pae_ip_put(pae, n->dst_ip_idx);
	gswip_pae_ip_put(pae, n->src_ip_idx);
	if (n->nat_ip_idx != GSWIP_PAE_IP_NONE)
		gswip_pae_ip_put(pae, n->nat_ip_idx);
	gswip_pae_mac_put(pae, n->src_mac_idx);
	gswip_pae_mac_put(pae, n->dst_mac_idx);
	gswip_pae_mtu_put(pae, n->mtu_idx);
	if (n->pppoe_idx < GSWIP_PAE_PPPOE_SIZE)
		gswip_pae_pppoe_put(pae, n->pppoe_idx);
	n->pppoe_idx = GSWIP_PAE_PPPOE_NONE;
	if (n->eg_vlan_idx >= GSWIP_PAE_EG_VLAN_DYN_START &&
	    n->eg_vlan_idx < GSWIP_PAE_EG_VLAN_DYN_SIZE)
		gswip_pae_eg_vlan_put(pae, n->eg_vlan_idx);
	n->eg_vlan_idx = GSWIP_PAE_EG_VLAN_NOOP_IDX;

	/* Step 3: Unlink non-head node immediately from chain & reclaim it */
	if (idx != hval) {
		s16 prev = n->chain_prev;
		s16 next = n->chain_next;
		bool unlink_ok = true;

		if (prev >= 0) {
			pae->nodes[prev].chain_next = next;
			pae->nodes[prev].hw_next = (next >= 0) ? (u16)next : (u16)prev;
			err = gswip_pae_hw_update_next(pae, prev);
			if (err) {
				/*
				 * HW prev still points to @idx; revert SW link
				 * and quarantine @idx so HW chain A->idx->next
				 * is never overwritten by a new flow.
				 */
				pae->nodes[prev].chain_next = idx;
				pae->nodes[prev].hw_next = idx;
				n->quarantined = true;
				pae->quarantined_cnt++;
				pae->stat_quarantined++;
				gswip_pae_schedule_reclaim(pae);
				unlink_ok = false;
				dev_warn_ratelimited(pae->priv->dev,
						     "PAE unlink prev %d failed: %d (quarantining slot %u)\n",
						     prev, err, idx);
			}
		}

		if (unlink_ok) {
			if (next >= 0)
				pae->nodes[next].chain_prev = prev;

			n->chain_prev = -1;
			n->chain_next = -1;
			n->hw_next = idx;
			err = gswip_pae_hw_update_next(pae, idx);
			if (err) {
				n->quarantined = true;
				pae->quarantined_cnt++;
				pae->stat_quarantined++;
				gswip_pae_schedule_reclaim(pae);
				dev_warn_ratelimited(pae->priv->dev,
						     "PAE reset next slot %u failed: %d (quarantining slot)\n",
						     idx, err);
			} else {
				gswip_pae_free_push_tail(pae, idx);
			}
		}
	}

	/*
	 * Step 4: If entire bucket is now empty and no quarantined children
	 * remain chained behind head @hval, reclaim the head stub as well.
	 */
	if (pae->bucket_valid_cnt[hval] == 0 && !pae->nodes[hval].in_free &&
	    !pae->nodes[hval].quarantined && pae->nodes[hval].hval == hval &&
	    pae->nodes[hval].chain_next < 0) {
		struct gswip_pae_node *hn = &pae->nodes[hval];

		hn->chain_prev = -1;
		hn->chain_next = -1;
		hn->hw_next = hval;
		err = gswip_pae_hw_update_next(pae, hval);
		if (err) {
			hn->quarantined = true;
			pae->quarantined_cnt++;
			pae->stat_quarantined++;
			gswip_pae_schedule_reclaim(pae);
			dev_warn_ratelimited(pae->priv->dev,
					     "PAE reset head %u failed: %d (quarantining slot)\n",
					     hval, err);
		} else {
			gswip_pae_free_push_tail(pae, hval);
		}
	}

	mutex_unlock(&pae->lock);
	return 0;
}

static int gswip_pae_flow_stats(void *ctx, u16 handle,
				struct xrx500_pae_stats *stats)
{
	struct gswip_pae *pae = ctx;
	struct gswip_pae_rtbl_op op = {
		.table = GSWIP_PAE_TBL_SESSION,
		.opmod = GSWIP_PAE_RTBL_CTRL_OPMOD_ADRD,
	};
	struct gswip_pae_node *n;
	s16 idx_s;
	u16 idx;
	u32 cur_bytes;
	u64 delta;
	bool hit;
	int err;

	if (!pae || handle >= GSWIP_PAE_SESS_SIZE)
		return -EINVAL;

	mutex_lock(&pae->lock);

	gswip_pae_reclaim_quarantined_locked(pae);

	idx_s = pae->handle_to_slot[handle];
	if (idx_s < 0 || idx_s >= GSWIP_PAE_SESS_SIZE) {
		mutex_unlock(&pae->lock);
		return -ENOENT;
	}
	idx = (u16)idx_s;
	op.index = idx;

	n = &pae->nodes[idx];
	if (!pae->ready || !n->valid) {
		mutex_unlock(&pae->lock);
		return -ENOENT;
	}

	err = gswip_pae_rtbl_read(pae->priv, &op);
	if (err) {
		mutex_unlock(&pae->lock);
		return err;
	}

	hit = !!(op.val[12] & BIT(15));
	cur_bytes = (u32)op.val[10] | ((u32)op.val[11] << 16);
	delta = (u64)gswip_pae_byte_delta(cur_bytes, n->last_bytes) +
		n->pending_bytes;
	n->last_bytes = cur_bytes;
	n->pending_bytes = 0;
	n->total_bytes += delta;

	if (hit) {
		pae->stat_hits++;
		op.val[12] &= ~BIT(15);
		op.opmod = GSWIP_PAE_RTBL_CTRL_OPMOD_HIT;
		err = gswip_pae_rtbl_write(pae->priv, &op, 6, 13);
		if (err)
			dev_warn_ratelimited(pae->priv->dev,
					     "PAE clear hit slot %u failed: %d\n",
					     idx, err);
	}
	pae->stat_bytes += delta;

	stats->bytes = delta;
	stats->hit = hit || delta > 0;

	mutex_unlock(&pae->lock);
	return 0;
}

/* PCE parser-flag nibble LUT & TFLOW rule programming */

static int gswip_pae_pce_flag_write(struct gswip_priv *priv, u16 idx,
				    u16 key_val, u16 bit_mask)
{
	u16 col[4] = {};
	int i, v, err;
	u32 ctrl;

	for (i = 0; i < 4; i++) {
		u8 m = (bit_mask >> (i * 4)) & 0xF;
		u8 k = (key_val >> (i * 4)) & 0xF;

		for (v = 0; v < 16; v++) {
			if (((v ^ k) & ~m & 0xF) == 0)
				col[i] |= BIT(v);
		}
	}

	mutex_lock(&priv->pce_table_lock);

	err = regmap_read_poll_timeout(priv->gswip, GSWIP_PCE_TBL_CTRL, ctrl,
				       !(ctrl & GSWIP_PCE_TBL_CTRL_BAS),
				       20, 50000);
	if (err)
		goto out;

	regmap_write(priv->gswip, GSWIP_PCE_TBL_ADDR, idx);
	for (i = 0; i < 4; i++)
		regmap_write(priv->gswip, GSWIP_PCE_TBL_KEY(i), col[i]);
	regmap_write(priv->gswip, GSWIP_PCE_TBL_MASK, 0);

	regmap_write(priv->gswip, GSWIP_PCE_TBL_CTRL,
		     GSWIP_PCE_TBL_CTRL_BAS | GSWIP_PCE_TBL_CTRL_VLD |
		     GSWIP_PCE_TBL_CTRL_KEYFORM |
		     GSWIP_PCE_TBL_CTRL_OPMOD_ADWR |
		     GSWIP_PAE_PCE_TBL_PARSER_FLAGS);

	err = regmap_read_poll_timeout(priv->gswip, GSWIP_PCE_TBL_CTRL, ctrl,
				       !(ctrl & GSWIP_PCE_TBL_CTRL_BAS),
				       20, 50000);
	/* Always clear KEYFORM after parser-flags write */
	regmap_write(priv->gswip, GSWIP_PCE_TBL_CTRL, 0);

out:
	mutex_unlock(&priv->pce_table_lock);
	return err;
}

static int gswip_pae_pce_tflow_write(struct gswip_priv *priv, u16 slot,
				     u16 key0, u16 key12, u16 val9,
				     bool set_fid, u8 fid)
{
	u16 key[GSWIP_XRX500_PCE_FLOW_KEYS] = { key0 };
	u16 val[GSWIP_XRX500_PCE_FLOW_VALS] = {
		[0] = set_fid ? GSWIP_PAE_PCE_VAL0_VLAN_ALT : 0x0000,
		[1] = 0xFFFF,
		[2] = set_fid ? FIELD_PREP(GSWIP_XRX500_PCE_FLOW_VAL2_FID, fid) : 0x0000,
		[3] = 0x7F1F,
		[4] = 0x0000,
		[5] = set_fid ? GSWIP_PAE_PCE_VAL5_VLAN_ALT : 0x0000,
		[6] = 0x0006,
		[7] = 0x0000,
		[8] = 0x0000,
		[9] = val9,
	};
	unsigned int i;
	u32 ctrl;
	int err;

	memcpy(&key[1], gswip_xrx500_pce_flow_key,
	       sizeof(gswip_xrx500_pce_flow_key));
	key[12] = key12;

	mutex_lock(&priv->pce_table_lock);

	err = regmap_read_poll_timeout(priv->gswip, GSWIP_PCE_TBL_CTRL, ctrl,
				       !(ctrl & GSWIP_PCE_TBL_CTRL_BAS),
				       20, 50000);
	if (err)
		goto out;

	regmap_write(priv->gswip, GSWIP_PCE_TBL_ADDR, slot);
	for (i = 0; i < ARRAY_SIZE(key); i++)
		regmap_write(priv->gswip, GSWIP_PCE_TBL_KEY(i), key[i]);
	regmap_write(priv->gswip, GSWIP_PCE_TBL_MASK, 0);
	for (i = 0; i < ARRAY_SIZE(val); i++)
		regmap_write(priv->gswip, gswip_pae_val_reg(i), val[i]);

	regmap_write(priv->gswip, GSWIP_PCE_TBL_CTRL,
		     GSWIP_PCE_TBL_CTRL_BAS | GSWIP_PCE_TBL_CTRL_VLD |
		     GSWIP_PCE_TBL_CTRL_OPMOD_ADWR |
		     GSWIP_XRX500_PCE_TBL_FLOW);

	err = regmap_read_poll_timeout(priv->gswip, GSWIP_PCE_TBL_CTRL, ctrl,
				       !(ctrl & GSWIP_PCE_TBL_CTRL_BAS),
				       20, 50000);
	if (err)
		regmap_write(priv->gswip, GSWIP_PCE_TBL_CTRL, 0);

out:
	mutex_unlock(&priv->pce_table_lock);
	return err;
}

static int gswip_pae_program_pce_rules(struct gswip_priv *priv)
{
	u16 tcp_msb_mask = (u16)~(GSWIP_PFLAG_MSB_IP_FRAG |
				  GSWIP_PFLAG_MSB_OUTR_IPV6_EXT |
				  GSWIP_PFLAG_MSB_IPV4_OPT |
				  GSWIP_PFLAG_MSB_TCP |
				  GSWIP_PFLAG_MSB_RT_EXCEP |
				  GSWIP_PFLAG_MSB_INNR_IPV6 |
				  GSWIP_PFLAG_MSB_INNR_IPV4);
	u16 tcp_lsb_mask = (u16)~(GSWIP_PFLAG_LSB_GRE |
				  GSWIP_PFLAG_LSB_CAPWAP);
	u16 udp4_msb_mask = (u16)~(GSWIP_PFLAG_MSB_IP_FRAG |
				   GSWIP_PFLAG_MSB_OUTR_IPV6_EXT |
				   GSWIP_PFLAG_MSB_IPV4_OPT |
				   GSWIP_PFLAG_MSB_UDP_1ST |
				   GSWIP_PFLAG_MSB_RT_EXCEP |
				   GSWIP_PFLAG_MSB_INNR_IPV6 |
				   GSWIP_PFLAG_MSB_INNR_IPV4);
	u16 udp4_lsb_mask = (u16)~(GSWIP_PFLAG_LSB_OUTR_IPV4 |
				   GSWIP_PFLAG_LSB_GRE |
				   GSWIP_PFLAG_LSB_CAPWAP |
				   GSWIP_PFLAG_LSB_WOL);
	u16 udp6_msb_mask = (u16)~(GSWIP_PFLAG_MSB_IP_FRAG |
				   GSWIP_PFLAG_MSB_OUTR_IPV6_EXT |
				   GSWIP_PFLAG_MSB_IPV4_OPT |
				   GSWIP_PFLAG_MSB_UDP_1ST |
				   GSWIP_PFLAG_MSB_RT_EXCEP |
				   GSWIP_PFLAG_MSB_INNR_IPV6 |
				   GSWIP_PFLAG_MSB_INNR_IPV4 |
				   GSWIP_PFLAG_MSB_OUTR_IPV6);
	u16 udp6_lsb_mask = (u16)~(GSWIP_PFLAG_LSB_GRE |
				   GSWIP_PFLAG_LSB_CAPWAP |
				   GSWIP_PFLAG_LSB_WOL);
	int err;

	/* Parser flags sub-table indices 0..5 */
	err = gswip_pae_pce_flag_write(priv, 0, GSWIP_PFLAG_MSB_TCP, tcp_msb_mask);
	if (err)
		return err;
	err = gswip_pae_pce_flag_write(priv, 1, 0x0000, tcp_lsb_mask);
	if (err)
		return err;
	err = gswip_pae_pce_flag_write(priv, 2, GSWIP_PFLAG_MSB_UDP_1ST, udp4_msb_mask);
	if (err)
		return err;
	err = gswip_pae_pce_flag_write(priv, 3, GSWIP_PFLAG_LSB_OUTR_IPV4, udp4_lsb_mask);
	if (err)
		return err;
	err = gswip_pae_pce_flag_write(priv, 4,
				       GSWIP_PFLAG_MSB_UDP_1ST | GSWIP_PFLAG_MSB_OUTR_IPV6,
				       udp6_msb_mask);
	if (err)
		return err;
	err = gswip_pae_pce_flag_write(priv, 5, 0x0000, udp6_lsb_mask);
	if (err)
		return err;

	/*
	 * GSWIP-R PCE TFLOW rules (slots 0..8, inside the 16-slot PAE prefix
	 * reserved ahead of DSA's per-port rules at 16..):
	 *
	 * Because PCE_GCTRL_0_VLAN is enabled for PCE_EG_VLAN (802.1Q PAE),
	 * GSWIP-3.0 L2 MAC_BRIDGE lookup requires an explicit alternative FID
	 * action (val[0]=0x2002, val[5]=0x000c, val[2]=fid<<8) on every data
	 * ingress rule. WAN (port 15) is placed in isolated FID 63 ahead of
	 * the wildcard LAN/WLAN rules (FID 0) so PAE-miss WAN frames can never
	 * match LAN/WLAN MAC_BRIDGE entries; PAE-hit flows override nFID via
	 * session val[8][5:0]. Catchall rules (slots 4 and 8) supply the FID
	 * for non-TCP/UDP and RT_EXCEP frames (ARP, ICMP, TCP SYN/FIN/ACK).
	 */

	/* Slot 0: CPU port 0 exclude (RtCtrlEna=1, RtAccelEna=0) */
	err = gswip_pae_pce_tflow_write(priv, 0,
					GSWIP_XRX500_PCE_FLOW_KEY0_VLAN_ANY | 0,
					0x3f3f, 0xFF79, false, 0);
	if (err)
		return err;

	/* Slots 1..4: WAN external port (port 15) -> PAE + isolated FID 63 */
	err = gswip_pae_pce_tflow_write(priv, 1,
					GSWIP_XRX500_PCE_FLOW_KEY0_VLAN_ANY |
					GSWIP_XRX500_R_EXT_PORT,
					(0U << 8) | 1U,
					((u16)GSWIP_PAE_EXTID_TCP << 8) | 0x03,
					true, GSWIP_PAE_WAN_FID);
	if (err)
		return err;

	err = gswip_pae_pce_tflow_write(priv, 2,
					GSWIP_XRX500_PCE_FLOW_KEY0_VLAN_ANY |
					GSWIP_XRX500_R_EXT_PORT,
					(2U << 8) | 3U,
					((u16)GSWIP_PAE_EXTID_UDP << 8) | 0x03,
					true, GSWIP_PAE_WAN_FID);
	if (err)
		return err;

	err = gswip_pae_pce_tflow_write(priv, 3,
					GSWIP_XRX500_PCE_FLOW_KEY0_VLAN_ANY |
					GSWIP_XRX500_R_EXT_PORT,
					(4U << 8) | 5U,
					((u16)GSWIP_PAE_EXTID_UDP << 8) | 0x03,
					true, GSWIP_PAE_WAN_FID);
	if (err)
		return err;

	err = gswip_pae_pce_tflow_write(priv, 4,
					GSWIP_XRX500_PCE_FLOW_KEY0_VLAN_ANY |
					GSWIP_XRX500_R_EXT_PORT,
					0x3f3f, 0x0000,
					true, GSWIP_PAE_WAN_FID);
	if (err)
		return err;

	/* Slots 5..8: LAN/WLAN ports -> PAE + L2 MAC_BRIDGE FID 0 */
	err = gswip_pae_pce_tflow_write(priv, 5,
					GSWIP_XRX500_PCE_FLOW_KEY0_VLAN_ANY |
					GSWIP_XRX500_PCE_FLOW_KEY0_PORT,
					(0U << 8) | 1U,
					((u16)GSWIP_PAE_EXTID_TCP << 8) | 0x03,
					true, 0);
	if (err)
		return err;

	err = gswip_pae_pce_tflow_write(priv, 6,
					GSWIP_XRX500_PCE_FLOW_KEY0_VLAN_ANY |
					GSWIP_XRX500_PCE_FLOW_KEY0_PORT,
					(2U << 8) | 3U,
					((u16)GSWIP_PAE_EXTID_UDP << 8) | 0x03,
					true, 0);
	if (err)
		return err;

	err = gswip_pae_pce_tflow_write(priv, 7,
					GSWIP_XRX500_PCE_FLOW_KEY0_VLAN_ANY |
					GSWIP_XRX500_PCE_FLOW_KEY0_PORT,
					(4U << 8) | 5U,
					((u16)GSWIP_PAE_EXTID_UDP << 8) | 0x03,
					true, 0);
	if (err)
		return err;

	return gswip_pae_pce_tflow_write(priv, 8,
					 GSWIP_XRX500_PCE_FLOW_KEY0_VLAN_ANY |
					 GSWIP_XRX500_PCE_FLOW_KEY0_PORT,
					 0x3f3f, 0x0000,
					 true, 0);
}

/*
 * GSWIP-3.0 Egress VLAN Treatment Table (PCE_EG_VLAN, table 0x1E) management.
 *
 * All data egress ports (1..15) use FID_BASED mode (EGVMD=0, EGVFST=0) so PAE
 * session val[8][5:0] (nFID) selects the egress VLAN treatment without
 * conflicting with WLAN DCDP DstSubIfId:
 *   FID 0      : explicit NO-OP (preserves CPU slow-path TX & L2 MAC_BRIDGE)
 *   FID 1      : POP ALL (strip any STAG/CTAG on egress)
 *   FID 2..62  : refcounted PUSH/REPLACE 802.1Q CTAG(vid)
 *   FID 63     : explicit NO-OP (reserved WAN isolated FID)
 * CPU port 0 uses SUBIFID_BASED (EGVMD=1, EGVFST=224, slots 224..255 = NO-OP)
 * so punted frames always retain their ingress VLAN tags.
 */
static int gswip_pae_eg_vlan_hw_write(struct gswip_priv *priv, u8 idx,
				      u16 val0, u16 val1)
{
	u32 ctrl;
	int err;

	mutex_lock(&priv->pce_table_lock);
	err = regmap_read_poll_timeout(priv->gswip, GSWIP_PCE_TBL_CTRL, ctrl,
				       !(ctrl & GSWIP_PCE_TBL_CTRL_BAS),
				       20, 50000);
	if (err)
		goto out_unlock;

	err = regmap_write(priv->gswip, GSWIP_PCE_TBL_ADDR, idx);
	if (!err)
		err = regmap_write(priv->gswip, GSWIP_PCE_TBL_VAL(0), val0);
	if (!err)
		err = regmap_write(priv->gswip, GSWIP_PCE_TBL_VAL(1), val1);
	if (!err)
		err = regmap_write(priv->gswip, GSWIP_PCE_TBL_CTRL,
				   GSWIP_PCE_TBL_CTRL_BAS |
				   GSWIP_PCE_TBL_CTRL_OPMOD_ADWR |
				   GSWIP_PAE_PCE_TBL_EG_VLAN);
	if (!err) {
		err = regmap_read_poll_timeout(priv->gswip, GSWIP_PCE_TBL_CTRL,
					       ctrl,
					       !(ctrl & GSWIP_PCE_TBL_CTRL_BAS),
					       20, 50000);
		if (err)
			regmap_write(priv->gswip, GSWIP_PCE_TBL_CTRL, 0);
	}
out_unlock:
	mutex_unlock(&priv->pce_table_lock);
	return err;
}

static int gswip_pae_eg_vlan_init(struct gswip_pae *pae)
{
	struct gswip_priv *priv = pae->priv;
	unsigned int i, port;
	int err;

	/* Slot 0: explicit NO-OP (preserves CPU slow-path TX & L2 offload) */
	err = gswip_pae_eg_vlan_hw_write(priv, GSWIP_PAE_EG_VLAN_NOOP_IDX,
					 GSWIP_PAE_EG_VLAN_ACT_EN, 0);
	if (err)
		return err;

	/* Slot 1: POP ALL (strip any STAG/CTAG) */
	err = gswip_pae_eg_vlan_hw_write(priv, GSWIP_PAE_EG_VLAN_POP_IDX,
					 GSWIP_PAE_EG_VLAN_ACT_EN |
					 GSWIP_PAE_EG_VLAN_SVID_REM,
					 GSWIP_PAE_EG_VLAN_CVID_REM);
	if (err)
		return err;

	/* Slots 2..62: default NO-OP until dynamically allocated */
	for (i = GSWIP_PAE_EG_VLAN_DYN_START; i < GSWIP_PAE_EG_VLAN_DYN_SIZE; i++) {
		err = gswip_pae_eg_vlan_hw_write(priv, (u8)i,
						 GSWIP_PAE_EG_VLAN_ACT_EN, 0);
		if (err)
			return err;
	}

	/* Slot 63: reserved WAN isolated FID — always explicit NO-OP */
	err = gswip_pae_eg_vlan_hw_write(priv, GSWIP_PAE_WAN_FID,
					 GSWIP_PAE_EG_VLAN_ACT_EN, 0);
	if (err)
		return err;

	/* CPU port 0 slice (224..255): explicit NO-OP */
	for (i = 0; i < GSWIP_PAE_EG_VLAN_CPU_SLOTS; i++) {
		err = gswip_pae_eg_vlan_hw_write(priv,
						 (u8)(GSWIP_PAE_EG_VLAN_CPU_BASE + i),
						 GSWIP_PAE_EG_VLAN_ACT_EN, 0);
		if (err)
			return err;
	}

	/* CPU port 0: SUBIFID_BASED at 224; ports 1..15: FID_BASED at 0 */
	err = regmap_write(priv->gswip, GSWIP_PAE_PCE_EVLANCFG(0),
			   GSWIP_PAE_PCE_EVLANCFG_SUBIF_MODE |
			   GSWIP_PAE_EG_VLAN_CPU_BASE);
	if (err)
		return err;

	for (port = 1; port < priv->hw_info->max_ports; port++) {
		err = regmap_write(priv->gswip, GSWIP_PAE_PCE_EVLANCFG(port), 0);
		if (err)
			return err;
	}

	/*
	 * GSWIP-3.0 PCE_EG_VLAN requires CTAG parsing (TVM=0) and unmodified
	 * ingress VID (VSR=0) on every port — gswip_setup()'s port-based VLAN
	 * default sets TVM=1 and VSR=1, which causes hardware to treat CTAGs
	 * as opaque payload and bypass PCE_EG_VLAN strip/insert.
	 */
	for (port = 0; port < priv->hw_info->max_ports; port++) {
		err = regmap_clear_bits(priv->gswip, GSWIP_PCE_PCTRL_0p(port),
					GSWIP_PCE_PCTRL_0_TVM);
		if (err)
			return err;
		err = regmap_clear_bits(priv->gswip, GSWIP_PCE_VCTRL(port),
					GSWIP_PCE_VCTRL_VSR);
		if (err)
			return err;
	}

	return regmap_set_bits(priv->gswip, GSWIP_PCE_GCTRL_0,
			       GSWIP_PCE_GCTRL_0_VLAN);
}

/* Caller holds pae->lock */
static int gswip_pae_eg_vlan_get(struct gswip_pae *pae, bool vlan_pop,
				 bool vlan_push, u16 vid)
{
	int i, free_idx = -1, err;

	if (!vlan_push)
		return vlan_pop ? GSWIP_PAE_EG_VLAN_POP_IDX :
				  GSWIP_PAE_EG_VLAN_NOOP_IDX;

	if (!vid || vid > 4094)
		return -EINVAL;

	for (i = GSWIP_PAE_EG_VLAN_DYN_START; i < GSWIP_PAE_EG_VLAN_DYN_SIZE; i++) {
		if (pae->eg_vlan_tbl[i].refcnt > 0) {
			if (pae->eg_vlan_tbl[i].vid == vid) {
				if (pae->eg_vlan_tbl[i].refcnt == U16_MAX)
					return -ENOSPC;
				pae->eg_vlan_tbl[i].refcnt++;
				return i;
			}
		} else if (free_idx < 0) {
			free_idx = i;
		}
	}

	if (free_idx < 0)
		return -ENOSPC;

	/* Strip any existing STAG/CTAG and insert 802.1Q CTAG with @vid */
	err = gswip_pae_eg_vlan_hw_write(pae->priv, (u8)free_idx,
					 GSWIP_PAE_EG_VLAN_ACT_EN |
					 GSWIP_PAE_EG_VLAN_SVID_REM,
					 GSWIP_PAE_EG_VLAN_CVID_REM |
					 GSWIP_PAE_EG_VLAN_CVID_INS |
					 ((vid & 0xFFFU) << 4));
	if (err)
		return err;

	pae->eg_vlan_tbl[free_idx].vid = vid;
	pae->eg_vlan_tbl[free_idx].refcnt = 1;
	return free_idx;
}

/* Caller holds pae->lock */
static void gswip_pae_eg_vlan_put(struct gswip_pae *pae, u8 idx)
{
	if (idx < GSWIP_PAE_EG_VLAN_DYN_START ||
	    idx >= GSWIP_PAE_EG_VLAN_DYN_SIZE)
		return;
	if (!pae->eg_vlan_tbl[idx].refcnt)
		return;
	if (--pae->eg_vlan_tbl[idx].refcnt == 0) {
		pae->eg_vlan_tbl[idx].vid = 0;
		gswip_pae_eg_vlan_hw_write(pae->priv, idx,
					   GSWIP_PAE_EG_VLAN_ACT_EN, 0);
	}
}

/* Debugfs inspection */

static int gswip_pae_dbg_stats_show(struct seq_file *s, void *unused)
{
	struct gswip_pae *pae = s->private;

	mutex_lock(&pae->lock);
	seq_printf(s, "ready:       %u\n", pae->ready);
	seq_printf(s, "active:      %u\n", pae->active_cnt);
	seq_printf(s, "free:        %u\n", pae->free_cnt);
	seq_printf(s, "adds:        %llu\n", pae->stat_adds);
	seq_printf(s, "dels:        %llu\n", pae->stat_dels);
	seq_printf(s, "add_errs:    %llu\n", pae->stat_add_errs);
	seq_printf(s, "relocs:      %llu\n", pae->stat_relocs);
	seq_printf(s, "quarantined: %llu\n", pae->stat_quarantined);
	seq_printf(s, "quar_live:   %u\n", pae->quarantined_cnt);
	seq_printf(s, "reclaimed:   %llu\n", pae->stat_reclaimed);
	seq_printf(s, "hw_hits:     %llu\n", pae->stat_hits);
	seq_printf(s, "hw_bytes:    %llu\n", pae->stat_bytes);
	seq_printf(s, "l2_adds:     %llu\n", pae->stat_l2_adds);
	seq_printf(s, "l2_dels:     %llu\n", pae->stat_l2_dels);
	{
		unsigned int i, eg_active = 0;

		for (i = GSWIP_PAE_EG_VLAN_DYN_START;
		     i < GSWIP_PAE_EG_VLAN_DYN_SIZE; i++) {
			if (pae->eg_vlan_tbl[i].refcnt > 0)
				eg_active++;
		}
		seq_printf(s, "eg_vlans:    %u\n", eg_active);
	}
	mutex_unlock(&pae->lock);
	return 0;
}
DEFINE_SHOW_ATTRIBUTE(gswip_pae_dbg_stats);

/*
 * GSWIP-R L2 MAC Bridge Table (table 0x0b, 2048 entries) hardware offload
 * for Wi-Fi <-> LAN (EP 8/9 <-> EP 2..5) bridging with 13-bit DstSubIfId.
 */
#define GSWIP_PAE_MAC_BRIDGE_SIZE		2048

static int gswip_pae_mac_add(void *ctx, const u8 *mac, u8 ep_id, u16 subif_id)
{
	struct gswip_pae *pae = ctx;
	struct gswip_priv *priv;
	u32 ctrl;
	u16 key[4], val[2];
	int i, err;

	if (!pae || !pae->ready || !mac || !is_valid_ether_addr(mac) ||
	    ep_id >= 16)
		return -EINVAL;

	priv = pae->priv;
	key[0] = mac[5] | ((u16)mac[4] << 8);
	key[1] = mac[3] | ((u16)mac[2] << 8);
	key[2] = mac[1] | ((u16)mac[0] << 8);
	key[3] = 0; /* FID = 0 (untagged primary bridge) */

	val[0] = BIT(ep_id);
	val[1] = ((subif_id & 0x1FFFU) << 3) |
		 GSWIP_TABLE_MAC_BRIDGE_VAL1_STATIC |
		 GSWIP_TABLE_MAC_BRIDGE_VAL1_VALID;

	mutex_lock(&priv->pce_table_lock);
	err = regmap_read_poll_timeout(priv->gswip, GSWIP_PCE_TBL_CTRL, ctrl,
				       !(ctrl & GSWIP_PCE_TBL_CTRL_BAS),
				       20, 50000);
	if (err)
		goto out_unlock;

	err = regmap_write(priv->gswip, GSWIP_PCE_TBL_ADDR, 0);
	for (i = 0; !err && i < 4; i++)
		err = regmap_write(priv->gswip, GSWIP_PCE_TBL_KEY(i), key[i]);
	if (!err)
		err = regmap_write(priv->gswip, GSWIP_PCE_TBL_MASK, 0);
	for (i = 0; !err && i < 2; i++)
		err = regmap_write(priv->gswip, GSWIP_PCE_TBL_VAL(i), val[i]);
	if (!err)
		err = regmap_write(priv->gswip, GSWIP_PCE_TBL_CTRL,
				   GSWIP_PCE_TBL_CTRL_BAS |
				   GSWIP_PCE_TBL_CTRL_VLD |
				   GSWIP_PCE_TBL_CTRL_OPMOD_KSWR |
				   GSWIP_TABLE_MAC_BRIDGE);
	if (!err) {
		err = regmap_read_poll_timeout(priv->gswip, GSWIP_PCE_TBL_CTRL,
					       ctrl,
					       !(ctrl & GSWIP_PCE_TBL_CTRL_BAS),
					       20, 50000);
		if (err)
			regmap_write(priv->gswip, GSWIP_PCE_TBL_CTRL, 0);
	}
out_unlock:
	mutex_unlock(&priv->pce_table_lock);

	if (!err) {
		mutex_lock(&pae->lock);
		pae->stat_l2_adds++;
		mutex_unlock(&pae->lock);
	}
	return err;
}

static int gswip_pae_mac_del(void *ctx, const u8 *mac)
{
	struct gswip_pae *pae = ctx;
	struct gswip_priv *priv;
	u32 ctrl = 0, addr = 0;
	u16 key[4];
	int i, err;
	bool found = false;

	if (!pae || !pae->priv || !mac || !is_valid_ether_addr(mac))
		return -EINVAL;

	priv = pae->priv;
	key[0] = mac[5] | ((u16)mac[4] << 8);
	key[1] = mac[3] | ((u16)mac[2] << 8);
	key[2] = mac[1] | ((u16)mac[0] << 8);
	key[3] = 0; /* FID = 0 */

	mutex_lock(&priv->pce_table_lock);
	err = regmap_read_poll_timeout(priv->gswip, GSWIP_PCE_TBL_CTRL, ctrl,
				       !(ctrl & GSWIP_PCE_TBL_CTRL_BAS),
				       20, 50000);
	if (err)
		goto out_unlock;

	/* Step 1: KSRD lookup by (MAC, FID=0) to obtain exact table index */
	for (i = 0; !err && i < 4; i++)
		err = regmap_write(priv->gswip, GSWIP_PCE_TBL_KEY(i), key[i]);
	if (!err)
		err = regmap_write(priv->gswip, GSWIP_PCE_TBL_CTRL,
				   GSWIP_PCE_TBL_CTRL_BAS |
				   GSWIP_PCE_TBL_CTRL_OPMOD_KSRD |
				   GSWIP_TABLE_MAC_BRIDGE);
	if (!err)
		err = regmap_read_poll_timeout(priv->gswip, GSWIP_PCE_TBL_CTRL,
					       ctrl,
					       !(ctrl & GSWIP_PCE_TBL_CTRL_BAS),
					       20, 50000);
	if (err) {
		regmap_write(priv->gswip, GSWIP_PCE_TBL_CTRL, 0);
		goto out_unlock;
	}

	if (!(ctrl & GSWIP_PCE_TBL_CTRL_VLD))
		goto out_unlock;

	err = regmap_read(priv->gswip, GSWIP_PCE_TBL_ADDR, &addr);
	if (err)
		goto out_unlock;

	/* Step 2: ADWR invalidation at matched index (matches vendor GSW_MAC_TableEntryRemove) */
	err = regmap_write(priv->gswip, GSWIP_PCE_TBL_ADDR, addr & 0x7FF);
	for (i = 0; !err && i < 4; i++)
		err = regmap_write(priv->gswip, GSWIP_PCE_TBL_KEY(i), 0);
	for (i = 0; !err && i < 2; i++)
		err = regmap_write(priv->gswip, GSWIP_PCE_TBL_VAL(i), 0);
	if (!err)
		err = regmap_write(priv->gswip, GSWIP_PCE_TBL_MASK, 0);
	if (!err)
		err = regmap_write(priv->gswip, GSWIP_PCE_TBL_CTRL,
				   GSWIP_PCE_TBL_CTRL_BAS |
				   GSWIP_PCE_TBL_CTRL_OPMOD_ADWR |
				   GSWIP_TABLE_MAC_BRIDGE);
	if (!err) {
		err = regmap_read_poll_timeout(priv->gswip, GSWIP_PCE_TBL_CTRL,
					       ctrl,
					       !(ctrl & GSWIP_PCE_TBL_CTRL_BAS),
					       20, 50000);
		if (err)
			regmap_write(priv->gswip, GSWIP_PCE_TBL_CTRL, 0);
		else
			found = true;
	}
out_unlock:
	mutex_unlock(&priv->pce_table_lock);

	if (found) {
		mutex_lock(&pae->lock);
		pae->stat_l2_dels++;
		mutex_unlock(&pae->lock);
	}
	return err;
}

static int gswip_pae_mac_bridge_clear_all(struct gswip_pae *pae)
{
	struct gswip_priv *priv = pae->priv;
	u32 ctrl;
	unsigned int idx, i;
	int err = 0;

	mutex_lock(&priv->pce_table_lock);
	for (idx = 0; idx < GSWIP_PAE_MAC_BRIDGE_SIZE; idx++) {
		err = regmap_read_poll_timeout(priv->gswip, GSWIP_PCE_TBL_CTRL,
					       ctrl,
					       !(ctrl & GSWIP_PCE_TBL_CTRL_BAS),
					       20, 50000);
		if (err)
			break;
		err = regmap_write(priv->gswip, GSWIP_PCE_TBL_ADDR, idx);
		for (i = 0; !err && i < 4; i++)
			err = regmap_write(priv->gswip, GSWIP_PCE_TBL_KEY(i), 0);
		for (i = 0; !err && i < 2; i++)
			err = regmap_write(priv->gswip, GSWIP_PCE_TBL_VAL(i), 0);
		if (!err)
			err = regmap_write(priv->gswip, GSWIP_PCE_TBL_MASK, 0);
		if (!err)
			err = regmap_write(priv->gswip, GSWIP_PCE_TBL_CTRL,
					   GSWIP_PCE_TBL_CTRL_BAS |
					   GSWIP_PCE_TBL_CTRL_OPMOD_ADWR |
					   GSWIP_TABLE_MAC_BRIDGE);
		if (err)
			break;
		err = regmap_read_poll_timeout(priv->gswip, GSWIP_PCE_TBL_CTRL,
					       ctrl,
					       !(ctrl & GSWIP_PCE_TBL_CTRL_BAS),
					       20, 50000);
		if (err) {
			regmap_write(priv->gswip, GSWIP_PCE_TBL_CTRL, 0);
			break;
		}
	}
	mutex_unlock(&priv->pce_table_lock);
	return err;
}

static int gswip_pae_dbg_l2_macs_show(struct seq_file *s, void *unused)
{
	struct gswip_pae *pae = s->private;
	struct gswip_priv *priv = pae->priv;
	unsigned int idx;

	mutex_lock(&priv->pce_table_lock);
	for (idx = 0; idx < GSWIP_PAE_MAC_BRIDGE_SIZE; idx++) {
		u32 ctrl = 0, k0 = 0, k1 = 0, k2 = 0, k3 = 0, v0 = 0, v1 = 0;
		u8 mac[ETH_ALEN];

		if (regmap_read_poll_timeout(priv->gswip, GSWIP_PCE_TBL_CTRL,
					     ctrl,
					     !(ctrl & GSWIP_PCE_TBL_CTRL_BAS),
					     20, 50000))
			break;
		if (regmap_write(priv->gswip, GSWIP_PCE_TBL_ADDR, idx) ||
		    regmap_write(priv->gswip, GSWIP_PCE_TBL_CTRL,
				 GSWIP_PCE_TBL_CTRL_BAS |
				 GSWIP_PCE_TBL_CTRL_OPMOD_ADRD |
				 GSWIP_TABLE_MAC_BRIDGE))
			break;
		if (regmap_read_poll_timeout(priv->gswip, GSWIP_PCE_TBL_CTRL,
					     ctrl,
					     !(ctrl & GSWIP_PCE_TBL_CTRL_BAS),
					     20, 50000))
			break;
		if (!(ctrl & GSWIP_PCE_TBL_CTRL_VLD))
			continue;

		if (regmap_read(priv->gswip, GSWIP_PCE_TBL_KEY(0), &k0) ||
		    regmap_read(priv->gswip, GSWIP_PCE_TBL_KEY(1), &k1) ||
		    regmap_read(priv->gswip, GSWIP_PCE_TBL_KEY(2), &k2) ||
		    regmap_read(priv->gswip, GSWIP_PCE_TBL_KEY(3), &k3) ||
		    regmap_read(priv->gswip, GSWIP_PCE_TBL_VAL(0), &v0) ||
		    regmap_read(priv->gswip, GSWIP_PCE_TBL_VAL(1), &v1))
			break;

		mac[0] = (k2 >> 8) & 0xFF;
		mac[1] = k2 & 0xFF;
		mac[2] = (k1 >> 8) & 0xFF;
		mac[3] = k1 & 0xFF;
		mac[4] = (k0 >> 8) & 0xFF;
		mac[5] = k0 & 0xFF;

		seq_printf(s, "[%4u] %pM fid=%u pmap=0x%04x subif=0x%04x %s\n",
			   idx, mac, k3 & 0x3F, v0 & 0xFFFF,
			   (v1 >> 3) & 0x1FFF,
			   (v1 & GSWIP_TABLE_MAC_BRIDGE_VAL1_STATIC) ? "static" : "dyn");
	}
	mutex_unlock(&priv->pce_table_lock);
	return 0;
}
DEFINE_SHOW_ATTRIBUTE(gswip_pae_dbg_l2_macs);

static int gswip_pae_dbg_sessions_show(struct seq_file *s, void *unused)
{
	struct gswip_pae *pae = s->private;
	unsigned int i;

	mutex_lock(&pae->lock);
	for (i = 0; i < GSWIP_PAE_SESS_SIZE; i++) {
		const struct gswip_pae_node *n = &pae->nodes[i];

		if (!n->valid)
			continue;
		if (!n->is_ipv6) {
			__be32 sip = htonl(n->src_ip.ip4);
			__be32 dip = htonl(n->dst_ip.ip4);

			seq_printf(s, "[%4u] h=%4u %s %pI4:%u -> %pI4:%u pmap=0x%04x egv=%u bytes=%llu\n",
				   i, n->hval,
				   n->l4proto == IPPROTO_TCP ? "TCP" : "UDP",
				   &sip, n->src_port, &dip, n->dst_port,
				   n->dst_port_map, n->eg_vlan_idx,
				   n->total_bytes);
		} else {
			struct in6_addr sip6, dip6;
			int k;

			for (k = 0; k < 8; k++) {
				sip6.s6_addr16[k] = htons(n->src_ip.ip6[k]);
				dip6.s6_addr16[k] = htons(n->dst_ip.ip6[k]);
			}
			seq_printf(s, "[%4u] h=%4u %s6 [%pI6c]:%u -> [%pI6c]:%u pmap=0x%04x egv=%u bytes=%llu\n",
				   i, n->hval,
				   n->l4proto == IPPROTO_TCP ? "TCP" : "UDP",
				   &sip6, n->src_port, &dip6, n->dst_port,
				   n->dst_port_map, n->eg_vlan_idx,
				   n->total_bytes);
		}
	}
	mutex_unlock(&pae->lock);
	return 0;
}
DEFINE_SHOW_ATTRIBUTE(gswip_pae_dbg_sessions);

static const struct xrx500_pae_ops gswip_xrx500_pae_ops = {
	.owner      = THIS_MODULE,
	.flow_add   = gswip_pae_flow_add,
	.flow_del   = gswip_pae_flow_del,
	.flow_stats = gswip_pae_flow_stats,
	.mac_add    = gswip_pae_mac_add,
	.mac_del    = gswip_pae_mac_del,
};

static int gswip_pae_hw_clear_all(struct gswip_pae *pae)
{
	struct gswip_pae_rtbl_op op = {};
	unsigned int i;
	int err;

	op.table = GSWIP_PAE_TBL_SESSION;
	op.opmod = GSWIP_PAE_RTBL_CTRL_OPMOD_ADWR;
	op.valid = false;
	for (i = 0; i < GSWIP_PAE_SESS_SIZE; i++) {
		op.index = i;
		op.key[5] = i;
		err = gswip_pae_rtbl_write(pae->priv, &op, 6, 13);
		if (err)
			return err;
	}

	memset(&op, 0, sizeof(op));
	op.table = GSWIP_PAE_TBL_IP;
	op.opmod = GSWIP_PAE_RTBL_CTRL_OPMOD_ADWR;
	for (i = 0; i < GSWIP_PAE_IP_SIZE; i++) {
		op.index = i;
		err = gswip_pae_rtbl_write(pae->priv, &op, 0, 9);
		if (err)
			return err;
	}

	memset(&op, 0, sizeof(op));
	op.table = GSWIP_PAE_TBL_MAC;
	op.opmod = GSWIP_PAE_RTBL_CTRL_OPMOD_ADWR;
	for (i = 0; i < GSWIP_PAE_MAC_SIZE; i++) {
		op.index = i;
		err = gswip_pae_rtbl_write(pae->priv, &op, 0, 3);
		if (err)
			return err;
	}

	memset(&op, 0, sizeof(op));
	op.table = GSWIP_PAE_TBL_PPPOE;
	op.opmod = GSWIP_PAE_RTBL_CTRL_OPMOD_ADWR;
	for (i = 0; i < GSWIP_PAE_PPPOE_SIZE; i++) {
		op.index = i;
		err = gswip_pae_rtbl_write(pae->priv, &op, 0, 1);
		if (err)
			return err;
	}

	memset(&op, 0, sizeof(op));
	op.table = GSWIP_PAE_TBL_MTU;
	op.opmod = GSWIP_PAE_RTBL_CTRL_OPMOD_ADWR;
	for (i = 0; i < GSWIP_PAE_MTU_SIZE; i++) {
		op.index = i;
		err = gswip_pae_rtbl_write(pae->priv, &op, 0, 1);
		if (err)
			return err;
	}

	return gswip_pae_mac_bridge_clear_all(pae);
}

static void gswip_pae_pce_flag_clear(struct gswip_priv *priv, u16 idx)
{
	int i;
	u32 ctrl;

	mutex_lock(&priv->pce_table_lock);
	if (regmap_read_poll_timeout(priv->gswip, GSWIP_PCE_TBL_CTRL, ctrl,
				     !(ctrl & GSWIP_PCE_TBL_CTRL_BAS),
				     20, 50000) == 0) {
		regmap_write(priv->gswip, GSWIP_PCE_TBL_ADDR, idx);
		for (i = 0; i < 4; i++)
			regmap_write(priv->gswip, GSWIP_PCE_TBL_KEY(i), 0);
		regmap_write(priv->gswip, GSWIP_PCE_TBL_MASK, 0);
		regmap_write(priv->gswip, GSWIP_PCE_TBL_CTRL,
			     GSWIP_PCE_TBL_CTRL_BAS |
			     GSWIP_PCE_TBL_CTRL_KEYFORM |
			     GSWIP_PCE_TBL_CTRL_OPMOD_ADWR |
			     GSWIP_PAE_PCE_TBL_PARSER_FLAGS);
		regmap_read_poll_timeout(priv->gswip, GSWIP_PCE_TBL_CTRL, ctrl,
					 !(ctrl & GSWIP_PCE_TBL_CTRL_BAS),
					 20, 50000);
		regmap_write(priv->gswip, GSWIP_PCE_TBL_CTRL, 0);
	}
	mutex_unlock(&priv->pce_table_lock);
}

static void gswip_pae_pce_tflow_clear(struct gswip_priv *priv, u16 slot)
{
	unsigned int i;
	u32 ctrl;

	mutex_lock(&priv->pce_table_lock);
	if (regmap_read_poll_timeout(priv->gswip, GSWIP_PCE_TBL_CTRL, ctrl,
				     !(ctrl & GSWIP_PCE_TBL_CTRL_BAS),
				     20, 50000) == 0) {
		regmap_write(priv->gswip, GSWIP_PCE_TBL_ADDR, slot);
		for (i = 0; i < GSWIP_XRX500_PCE_FLOW_KEYS; i++)
			regmap_write(priv->gswip, GSWIP_PCE_TBL_KEY(i), 0);
		regmap_write(priv->gswip, GSWIP_PCE_TBL_MASK, 0);
		for (i = 0; i < GSWIP_XRX500_PCE_FLOW_VALS; i++)
			regmap_write(priv->gswip, gswip_pae_val_reg(i), 0);
		regmap_write(priv->gswip, GSWIP_PCE_TBL_CTRL,
			     GSWIP_PCE_TBL_CTRL_BAS |
			     GSWIP_PCE_TBL_CTRL_OPMOD_ADWR |
			     GSWIP_XRX500_PCE_TBL_FLOW);
		regmap_read_poll_timeout(priv->gswip, GSWIP_PCE_TBL_CTRL, ctrl,
					 !(ctrl & GSWIP_PCE_TBL_CTRL_BAS),
					 20, 50000);
		regmap_write(priv->gswip, GSWIP_PCE_TBL_CTRL, 0);
	}
	mutex_unlock(&priv->pce_table_lock);
}

static void gswip_pae_disable_pce_rules(struct gswip_priv *priv)
{
	unsigned int i;

	/* Invalidate PAE TFLOW rules 0..(GSWIP_PAE_PCE_RULE_COUNT - 1) */
	for (i = 0; i < GSWIP_PAE_PCE_RULE_COUNT; i++)
		gswip_pae_pce_tflow_clear(priv, i);

	/* Clear PAE parser-flag nibble LUT slots 0..5 */
	for (i = 0; i < 6; i++)
		gswip_pae_pce_flag_clear(priv, i);

	/* Disable 32-bit PAE routing session byte counter mode */
	regmap_clear_bits(priv->gswip, GSWIP_PCE_GCTRL_1,
			  GSWIP_PAE_PCE_GCTRL_1_RSCNTMD);
}

static int gswip_xrx500_pae_init(struct gswip_priv *priv,
				 struct gswip_pae **pae_out)
{
	struct gswip_pae *pae;
	unsigned int i;
	int err;

	pae = devm_kzalloc(priv->dev, sizeof(*pae), GFP_KERNEL);
	if (!pae)
		return -ENOMEM;

	pae->nodes = devm_kcalloc(priv->dev, GSWIP_PAE_SESS_SIZE,
				  sizeof(*pae->nodes), GFP_KERNEL);
	pae->bucket_valid_cnt = devm_kcalloc(priv->dev, GSWIP_PAE_SESS_SIZE,
					     sizeof(*pae->bucket_valid_cnt),
					     GFP_KERNEL);
	pae->handle_to_slot = devm_kcalloc(priv->dev, GSWIP_PAE_SESS_SIZE,
					   sizeof(*pae->handle_to_slot),
					   GFP_KERNEL);
	pae->handle_free_next = devm_kcalloc(priv->dev, GSWIP_PAE_SESS_SIZE,
					     sizeof(*pae->handle_free_next),
					     GFP_KERNEL);
	pae->ip_tbl = devm_kcalloc(priv->dev, GSWIP_PAE_IP_SIZE,
				   sizeof(*pae->ip_tbl), GFP_KERNEL);
	pae->mac_tbl = devm_kcalloc(priv->dev, GSWIP_PAE_MAC_SIZE,
				    sizeof(*pae->mac_tbl), GFP_KERNEL);
	if (!pae->nodes || !pae->bucket_valid_cnt || !pae->handle_to_slot ||
	    !pae->handle_free_next || !pae->ip_tbl || !pae->mac_tbl)
		return -ENOMEM;

	pae->priv = priv;
	mutex_init(&pae->lock);
	INIT_DELAYED_WORK(&pae->reclaim_work, gswip_pae_reclaim_work_fn);

	pae->free_head = 0;
	pae->free_tail = GSWIP_PAE_SESS_SIZE - 1;
	pae->free_cnt = GSWIP_PAE_SESS_SIZE;
	pae->handle_free_head = 0;
	for (i = 0; i < GSWIP_PAE_SESS_SIZE; i++) {
		struct gswip_pae_node *n = &pae->nodes[i];

		n->in_free = true;
		n->handle = -1;
		n->hval = i;
		n->hw_next = i;
		n->chain_prev = -1;
		n->chain_next = -1;
		n->pppoe_idx = GSWIP_PAE_PPPOE_NONE;
		n->eg_vlan_idx = GSWIP_PAE_EG_VLAN_NOOP_IDX;
		n->free_prev = (i == 0) ? -1 : (s16)(i - 1);
		n->free_next = (i == GSWIP_PAE_SESS_SIZE - 1) ? -1 : (s16)(i + 1);
		pae->handle_to_slot[i] = -1;
		pae->handle_free_next[i] =
			(i == GSWIP_PAE_SESS_SIZE - 1) ? -1 : (s16)(i + 1);
	}

	/* Enable 32-bit byte counter mode for PAE routing sessions */
	regmap_set_bits(priv->gswip, GSWIP_PCE_GCTRL_1,
			GSWIP_PAE_PCE_GCTRL_1_RSCNTMD);

	err = gswip_pae_hw_clear_all(pae);
	if (err) {
		dev_err(priv->dev, "PAE table clear failed: %d\n", err);
		regmap_clear_bits(priv->gswip, GSWIP_PCE_GCTRL_1,
				  GSWIP_PAE_PCE_GCTRL_1_RSCNTMD);
		return err;
	}

	err = gswip_pae_eg_vlan_init(pae);
	if (err) {
		dev_err(priv->dev, "PAE egress VLAN table init failed: %d\n", err);
		regmap_clear_bits(priv->gswip, GSWIP_PCE_GCTRL_0,
				  GSWIP_PCE_GCTRL_0_VLAN);
		regmap_clear_bits(priv->gswip, GSWIP_PCE_GCTRL_1,
				  GSWIP_PAE_PCE_GCTRL_1_RSCNTMD);
		return err;
	}

	err = gswip_pae_program_pce_rules(priv);
	if (err) {
		dev_err(priv->dev, "PAE PCE rules init failed: %d\n", err);
		gswip_pae_disable_pce_rules(priv);
		regmap_clear_bits(priv->gswip, GSWIP_PCE_GCTRL_0,
				  GSWIP_PCE_GCTRL_0_VLAN);
		regmap_clear_bits(priv->gswip, GSWIP_PCE_GCTRL_1,
				  GSWIP_PAE_PCE_GCTRL_1_RSCNTMD);
		return err;
	}

	pae->ready = true;
	*pae_out = pae;

	pae->dbg_dir = debugfs_create_dir("gswip_pae", NULL);
	if (!IS_ERR_OR_NULL(pae->dbg_dir)) {
		debugfs_create_file("stats", 0444, pae->dbg_dir, pae,
				    &gswip_pae_dbg_stats_fops);
		debugfs_create_file("sessions", 0444, pae->dbg_dir, pae,
				    &gswip_pae_dbg_sessions_fops);
		debugfs_create_file("l2_macs", 0444, pae->dbg_dir, pae,
				    &gswip_pae_dbg_l2_macs_fops);
	}

	err = xrx500_cbm_register_pae_ops(&gswip_xrx500_pae_ops, pae);
	if (err) {
		dev_warn(priv->dev, "PAE ops registration failed: %d\n", err);
		debugfs_remove_recursive(pae->dbg_dir);
		pae->dbg_dir = NULL;
		pae->ready = false;
		*pae_out = NULL;
		gswip_pae_disable_pce_rules(priv);
		regmap_clear_bits(priv->gswip, GSWIP_PCE_GCTRL_0,
				  GSWIP_PCE_GCTRL_0_VLAN);
		return err;
	}

	dev_info(priv->dev, "GSWIP-R PAE wired HW flow offload ready (4096 sessions)\n");
	return 0;
}

static void gswip_xrx500_pae_fini(struct gswip_pae **pae_ptr)
{
	struct gswip_pae *pae = *pae_ptr;

	if (!pae)
		return;

	xrx500_cbm_unregister_pae_ops(pae);

	mutex_lock(&pae->lock);
	pae->ready = false;
	gswip_pae_disable_pce_rules(pae->priv);
	regmap_clear_bits(pae->priv->gswip, GSWIP_PCE_GCTRL_0,
			  GSWIP_PCE_GCTRL_0_VLAN);
	mutex_unlock(&pae->lock);
	gswip_pae_mac_bridge_clear_all(pae);

	cancel_delayed_work_sync(&pae->reclaim_work);

	debugfs_remove_recursive(pae->dbg_dir);
	pae->dbg_dir = NULL;
	*pae_ptr = NULL;
}

#endif /* __LANTIQ_GSWIP_PAE_H */
