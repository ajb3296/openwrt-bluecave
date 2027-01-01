// SPDX-License-Identifier: GPL-2.0-only
/*
 * Copyright (C) 2026 Blue Cave OpenWrt Bringup Contributors
 *
 * Intel / Lantiq WAV500 (WAV514/WAV524, gen5b) IPC & CHI layer.
 * Hardware register, CHI, and UMI protocol details derived from
 * Intel/Lantiq/ASUS GPL-2.0 vendor sources.
 *
 * Implements CHI base + TLV extension parsing, Host<->FW management rings,
 * and synchronous UMI management request/confirm transactions.
 */

#include <linux/delay.h>
#include <linux/moduleparam.h>
#include <linux/dma-mapping.h>
#include <linux/errno.h>
#include <linux/firmware.h>
#include <linux/rtnetlink.h>
#include <linux/string.h>
#include <linux/unaligned.h>
#include <linux/printk.h>

#include "wav500.h"

/* Gated on-wire UMI byte capture (umi_hexdump_debug=1): dumps the exact
 * STA_ADD / SET_BSS request bytes handed to the firmware, for byte-order and
 * MCS-map verification. Default off; read-only diagnostic, no data-path effect.
 */
static bool umi_hexdump_debug;
module_param_named(umi_hexdump_debug, umi_hexdump_debug, bool, 0644);
MODULE_PARM_DESC(umi_hexdump_debug,
		 "Dump raw STA_ADD/SET_BSS request bytes to the kernel log");

/* Emit the exact on-wire request bytes via dev_info (16 bytes/line). Uses the
 * same logging path as the UMI confirm lines, which reliably reaches dmesg
 * (print_hex_dump_bytes was observed not to emit on this build).
 */
static void wav500_umi_hexdump(struct wav500_priv *priv, const char *tag,
			       const u8 *req, size_t len)
{
	struct device *dev = &priv->pdev->dev;
	size_t i;

	if (!umi_hexdump_debug)
		return;

	for (i = 0; i < len; i += 16) {
		u8 line[16 * 3 + 1] = { };
		size_t j, n = min_t(size_t, 16, len - i);
		int off = 0;

		for (j = 0; j < n; j++)
			off += scnprintf((char *)line + off, sizeof(line) - off,
					 "%02x ", req[i + j]);
		dev_info(dev, "%s[%02zx]: %s\n", tag, i, line);
	}
}

static void wav500_shram_read_bytes(struct wav500_priv *priv, u32 off,
				    void *dst, size_t len)
{
	u8 *out = dst;
	size_t words = len / 4;
	size_t i;

	for (i = 0; i < words; i++)
		put_unaligned_le32(wav500_r32(priv, off + i * 4), out + i * 4);
}

static void wav500_shram_write_bytes(struct wav500_priv *priv, u32 off,
				     const void *src, size_t len)
{
	const u8 *in = src;
	size_t words = len / 4;
	size_t i;

	for (i = 0; i < words; i++)
		wav500_w32(priv, off + i * 4, get_unaligned_le32(in + i * 4));
	wmb();
}

int wav500_chi_parse(struct wav500_priv *priv)
{
	struct device *dev = &priv->pdev->dev;
	struct wav500_chi *chi = &priv->chi;
	u32 off;
	int ext_count = 0;

	memset(chi, 0, sizeof(*chi));

	chi->ind_ring_off = priv->chi_base[WAV500_CHI_IND_RING_OFF_IDX];
	chi->ind_ring_cnt = priv->chi_base[WAV500_CHI_IND_RING_CNT_IDX] & 0xffff;
	chi->req_ring_off = priv->chi_base[WAV500_CHI_REQ_RING_OFF_IDX];
	chi->req_ring_cnt = priv->chi_base[WAV500_CHI_REQ_RING_CNT_IDX] & 0xffff;

	chi->man_ind_bdr_off = priv->chi_base[WAV500_CHI_MAN_IND_OFF_IDX];
	chi->man_ind_bdr_cnt = priv->chi_base[WAV500_CHI_MAN_IND_CNT_IDX] & 0xff;
	chi->man_req_bdr_off = priv->chi_base[WAV500_CHI_MAN_REQ_OFF_IDX];
	chi->man_req_bdr_cnt = priv->chi_base[WAV500_CHI_MAN_REQ_CNT_IDX] & 0xffff;

	dev_info(dev,
		 "CHI rings: ind=0x%06x/%u req=0x%06x/%u man_ind=0x%06x/%u man_req=0x%06x/%u\n",
		 chi->ind_ring_off, chi->ind_ring_cnt,
		 chi->req_ring_off, chi->req_ring_cnt,
		 chi->man_ind_bdr_off, chi->man_ind_bdr_cnt,
		 chi->man_req_bdr_off, chi->man_req_bdr_cnt);

	if (!chi->ind_ring_cnt || !chi->req_ring_cnt ||
	    !chi->man_req_bdr_cnt || !chi->man_ind_bdr_cnt ||
	    chi->man_req_bdr_cnt > 1024 || chi->man_ind_bdr_cnt > 1024 ||
	    (chi->ind_ring_off & 3) || (chi->req_ring_off & 3) ||
	    (chi->man_ind_bdr_off & 3) || (chi->man_req_bdr_off & 3) ||
	    (u64)chi->ind_ring_off + (u64)chi->ind_ring_cnt * 4 > priv->bar0_len ||
	    (u64)chi->req_ring_off + (u64)chi->req_ring_cnt * 4 > priv->bar0_len ||
	    (u64)chi->man_ind_bdr_off + (u64)chi->man_ind_bdr_cnt * WAV500_MAN_IND_SLOT_SIZE > priv->bar0_len ||
	    (u64)chi->man_req_bdr_off + (u64)chi->man_req_bdr_cnt * WAV500_MAN_REQ_SLOT_SIZE > priv->bar0_len) {
		dev_err(dev, "CHI ring parameters invalid or out of BAR0 bounds\n");
		return -EIO;
	}

	/* Walk TLV extensions immediately following CHI_MAGIC at SHRAM+0xcc */
	off = WAV500_CHI_EXT_OFF;
	while (off + 12 <= 0x1000 && ext_count < 16) {
		u32 magic = wav500_r32(priv, off);
		u32 ext_id, ext_len;

		if (magic != WAV500_CHI_MAGIC)
			break;

		ext_id = wav500_r32(priv, off + 4);
		ext_len = wav500_r32(priv, off + 8);
		off += 12;

		if (ext_len > 0x200 || (ext_len & 3) || ext_len > 0x1000 - off) {
			dev_warn(dev, "CHI ext %u invalid len %u\n", ext_id, ext_len);
			break;
		}

		switch (ext_id) {
		case WAV500_CHI_EXT_CAL:
			if (ext_len == 8) {
				u32 cal_off = wav500_r32(priv, off);
				u32 cal_size = wav500_r32(priv, off + 4);

				if (cal_size > WAV500_CAL_BUF_MAX) {
					dev_err(dev,
						"CHI ext CAL size 0x%x exceeds max 0x%x\n",
						cal_size, WAV500_CAL_BUF_MAX);
					return -EIO;
				}
				chi->cal_off = cal_off;
				chi->cal_size = cal_size;
			}
			break;
		case WAV500_CHI_EXT_MIPS_CTRL:
			if (ext_len == 4)
				chi->mips_ctrl_off = wav500_r32(priv, off);
			break;
		case WAV500_CHI_EXT_NOF_STA:
			if (ext_len == 4)
				chi->nof_sta = wav500_r32(priv, off);
			break;
		case WAV500_CHI_EXT_NOF_VAP:
			if (ext_len == 4)
				chi->nof_vap = wav500_r32(priv, off);
			break;
		case WAV500_CHI_EXT_STATS_MGR:
			if (ext_len >= 4) {
				u32 w0 = wav500_r32(priv, off);
				u32 ntypes = min_t(u32, (ext_len - 4) / 2,
						   ARRAY_SIZE(chi->stats_type_off));
				u32 t;

				chi->stats_data_size = w0 & 0xffff;
				chi->stats_table_size = (w0 >> 16) & 0xffff;
				chi->stats_type_cnt = ntypes;
				for (t = 0; t < ntypes; t += 2) {
					u32 tw = wav500_r32(priv, off + 4 + t * 2);

					chi->stats_type_off[t] = tw & 0xffff;
					if (t + 1 < ntypes)
						chi->stats_type_off[t + 1] =
							(tw >> 16) & 0xffff;
				}
			}
			break;
		default:
			break;
		}

		off += ext_len;
		ext_count++;
	}

	dev_info(dev,
		 "CHI extensions (%d): cal=0x%06x/%u mips_ctrl=0x%06x max_sta=%u max_vap=%u stats=%u/%u\n",
		 ext_count, chi->cal_off, chi->cal_size,
		 chi->mips_ctrl_off, chi->nof_sta, chi->nof_vap,
		 chi->stats_data_size, chi->stats_table_size);
	return 0;
}

static void wav500_ipc_ring_push(struct wav500_priv *priv, u32 entry)
{
	struct wav500_chi *chi = &priv->chi;
	unsigned long flags;

	spin_lock_irqsave(&priv->ring_lock, flags);
	wav500_w32(priv, chi->req_ring_off + chi->req_ring_idx * 4, entry);
	chi->req_ring_idx++;
	if (chi->req_ring_idx >= chi->req_ring_cnt)
		chi->req_ring_idx = 0;
	wmb();
	wav500_w32(priv, WAV500_HOST_DOORBELL, 1);
	wmb();
	spin_unlock_irqrestore(&priv->ring_lock, flags);
}

/* Caller holds priv->ind_lock. */
static bool wav500_man_slot_has_msg_id(const struct wav500_priv *priv,
				       u16 slot, u16 id12)
{
	u16 i, cnt = min_t(u16, priv->man_slot_inflight[slot],
			   WAV500_MAN_SLOT_MAX_INFLIGHT);

	for (i = 0; i < cnt; i++) {
		if (priv->man_slot_msg_ids[slot][i] == id12)
			return true;
	}
	return false;
}

/* Caller holds priv->ind_lock. */
static bool wav500_man_slot_remove_msg_id(struct wav500_priv *priv,
					  u16 slot, u16 id12)
{
	u16 i, cnt = min_t(u16, priv->man_slot_inflight[slot],
			   WAV500_MAN_SLOT_MAX_INFLIGHT);

	for (i = 0; i < cnt; i++) {
		if (priv->man_slot_msg_ids[slot][i] == id12) {
			for (; i + 1 < cnt; i++)
				priv->man_slot_msg_ids[slot][i] =
					priv->man_slot_msg_ids[slot][i + 1];
			priv->man_slot_msg_ids[slot][cnt - 1] = 0;
			priv->man_slot_inflight[slot]--;
			return true;
		}
	}
	return false;
}

void wav500_ipc_poll_rx(struct wav500_priv *priv)
{
	struct wav500_chi *chi = &priv->chi;
	struct device *dev = &priv->pdev->dev;
	unsigned long flags;
	unsigned int budget;

	spin_lock_irqsave(&priv->ind_lock, flags);
	if (!priv->ipc_ready || priv->removing || !chi->ind_ring_cnt) {
		spin_unlock_irqrestore(&priv->ind_lock, flags);
		return;
	}

	for (budget = 0; budget < chi->ind_ring_cnt; budget++) {
		u32 slot_off = chi->ind_ring_off + chi->ind_ring_idx * 4;
		u32 entry = wav500_r32(priv, slot_off);
		u32 type = entry & WAV500_RING_TYPE_MASK;
		u16 idx = (entry & 0x7fff) >> 5;

		if (unlikely(entry == U32_MAX) || !type)
			break;

		/* Consume ring slot and acknowledge host interrupt */
		wav500_w32(priv, slot_off, 0);
		wmb();
		wav500_w32(priv, WAV500_IRQ_CLEAR, 1);

		chi->ind_ring_idx++;
		if (chi->ind_ring_idx >= chi->ind_ring_cnt)
			chi->ind_ring_idx = 0;

		if (type == WAV500_RING_TYPE_MAN_REQ) {
			if (idx >= chi->man_req_bdr_cnt) {
				dev_warn_ratelimited(dev, "MAN_REQ idx %u >= %u\n",
						     idx, chi->man_req_bdr_cnt);
				continue;
			}
			u32 bdr_off = chi->man_req_bdr_off +
				      idx * WAV500_MAN_REQ_SLOT_SIZE;
			u32 hdr1 = wav500_r32(priv, bdr_off + 4);
			u16 msg_id = (hdr1 >> 16) & 0xffff;

			priv->man_cfm_count++;
			if (idx < WAV500_MAN_REQ_MAX_SLOTS) {
				if (wav500_man_slot_remove_msg_id(priv, idx,
								  msg_id & 0x0fff)) {
					if (priv->man_slot_inflight[idx] == 0) {
						__clear_bit(idx, priv->man_slot_busy);
						priv->man_slot_quarantine_until[idx] = 0;
					} else if (!priv->man_slot_quarantine_until[idx]) {
						unsigned long q = jiffies +
							msecs_to_jiffies(WAV500_MAN_SLOT_QUARANTINE_MS);

						priv->man_slot_quarantine_until[idx] = q ? q : 1UL;
					}
				} else {
					dev_warn_ratelimited(dev,
							     "unexpected MAN_CFM idx=%u id=0x%04x (inflight=%u)\n",
							     idx, msg_id,
							     priv->man_slot_inflight[idx]);
				}
			}
			if (priv->man_pending && idx == priv->man_pending_idx &&
			    (msg_id & 0x0fff) == (priv->man_pending_msg_id & 0x0fff)) {
				wav500_shram_read_bytes(priv,
							bdr_off + WAV500_MAN_REQ_HDR_SIZE,
							priv->man_cfm_buf,
							WAV500_MAN_REQ_PAYLOAD_MAX);
				priv->man_err = 0;
				priv->man_pending = false;
				complete(&priv->man_cfm);
			}
		} else if (type == WAV500_RING_TYPE_MAN_IND) {
			if (idx >= chi->man_ind_bdr_cnt) {
				dev_warn_ratelimited(dev, "MAN_IND idx %u >= %u\n",
						     idx, chi->man_ind_bdr_cnt);
				continue;
			}
			u32 bdr_off = chi->man_ind_bdr_off +
				      idx * WAV500_MAN_IND_SLOT_SIZE;
			u32 hdr1 = wav500_r32(priv, bdr_off + 4);
			u32 p0 = wav500_r32(priv, bdr_off + 0x10);
			u32 p1 = wav500_r32(priv, bdr_off + 0x14);
			u16 ind_id = (hdr1 >> 16) & 0xffff;

			priv->man_ind_count++;
			if (ind_id == 0x3338 && (p0 & 0xff) == 4) {
				u32 origin = wav500_r32(priv, bdr_off + 0x18);
				u32 ts     = wav500_r32(priv, bdr_off + 0x1c);
				u32 line   = wav500_r32(priv, bdr_off + 0x20);
				u32 fid    = wav500_r32(priv, bdr_off + 0x2c);
				u32 gid    = wav500_r32(priv, bdr_off + 0x30);

				dev_err(dev,
					"MAC_FATAL (%s): GroupID=%u FileID=%u Line=%u TS=0x%08x (p0=0x%08x p1=0x%08x) - marking radio offline\n",
					origin ? "upper" : "lower",
					gid, fid, line, ts, p0, p1);
				WRITE_ONCE(priv->ipc_ready, false);
				WRITE_ONCE(priv->fw_ready, false);
				WRITE_ONCE(priv->cur_freq, 0);
				WRITE_ONCE(priv->cur_width, 0);
				WRITE_ONCE(priv->cur_cf1, 0);
				WRITE_ONCE(priv->scan_offchan, false);
				WRITE_ONCE(priv->test_ap_active, false);
				WRITE_ONCE(priv->radar_enabled, false);
				if (priv->cac_active && priv->cac_chandef.chan) {
					priv->cac_active = false;
					priv->radar_was_cac = true;
					priv->radar_is_radar = false;
					priv->radar_cac_gen = priv->cac_gen;
					priv->radar_cac_ndev = priv->cac_ndev;
					priv->radar_cac_link_id = priv->cac_link_id;
					priv->cac_ndev = NULL;
					priv->radar_chandef = priv->cac_chandef;
					priv->radar_pending = true;
					if (!priv->removing)
						schedule_work(&priv->radar_work);
				} else {
					priv->cac_active = false;
					priv->cac_ndev = NULL;
					priv->radar_is_radar = false;
					if (!priv->radar_was_cac) {
						priv->radar_pending = false;
						priv->radar_cac_ndev = NULL;
					}
				}
				{
					unsigned long iflags;

					spin_lock_irqsave(&priv->irq_mask_lock, iflags);
					priv->dp_irq_enabled = false;
					wav500_w32(priv, WAV500_IRQ_MASK, 0);
					(void)wav500_r32(priv, WAV500_IRQ_MASK);
					spin_unlock_irqrestore(&priv->irq_mask_lock, iflags);
				}
				bitmap_zero(priv->man_slot_busy,
					    WAV500_MAN_REQ_MAX_SLOTS);
				memset(priv->man_slot_inflight, 0,
				       sizeof(priv->man_slot_inflight));
				memset(priv->man_slot_msg_ids, 0,
				       sizeof(priv->man_slot_msg_ids));
				memset(priv->man_slot_quarantine_until, 0,
				       sizeof(priv->man_slot_quarantine_until));
				/* Only drop authorized flags in hardirq so
				 * fatal_work() can snapshot connected STAs for
				 * hostapd Deauth before clearing the table.
				 */
				wav500_sta_deauth_all_atomic(priv);
				if (priv->man_pending) {
					priv->man_err = -EIO;
					priv->man_pending = false;
					complete(&priv->man_cfm);
				}
				/* Defer wiphy_lock-protected control/VIF state
				 * teardown and netif_carrier_off() out of hardirq.
				 */
				if (!priv->removing)
					schedule_work(&priv->fatal_work);
				break;
			} else if (ind_id == WAV500_UMI_IND_RADAR_DETECTED) {
				u8 chan = p0 & 0xff;
				u8 rtype = (p0 >> 8) & 0xff;
				u32 pri_f = 0, cf1 = 0;
				u8 w = 0;
				bool dfs_ok = false, chan_ok = false;

				if (priv->cac_active && priv->cac_chandef.chan) {
					pri_f = priv->cac_chandef.chan->center_freq;
					cf1 = priv->cac_chandef.center_freq1 ?: pri_f;
					w = priv->cac_chandef.width == NL80211_CHAN_WIDTH_80 ? 2 :
					    priv->cac_chandef.width == NL80211_CHAN_WIDTH_40 ? 1 : 0;
					dfs_ok = !!(priv->cac_chandef.chan->flags &
						    IEEE80211_CHAN_RADAR);
				} else if (READ_ONCE(priv->radar_enabled) &&
					   !READ_ONCE(priv->scanning) &&
					   !READ_ONCE(priv->scan_offchan)) {
					pri_f = READ_ONCE(priv->cur_freq);
					cf1 = READ_ONCE(priv->cur_cf1) ?: pri_f;
					w = READ_ONCE(priv->cur_width);
					dfs_ok = priv->is_5ghz && pri_f != 0;
				}

				if (dfs_ok && chan >= 36 && chan <= 177) {
					u32 ind_f = 5000U + (u32)chan * 5U;
					u32 bw_half = (w == 2) ? 40U :
						      (w == 1) ? 20U : 10U;

					chan_ok = (ind_f == pri_f) ||
						  (cf1 >= bw_half &&
						   ind_f >= cf1 - bw_half + 10U &&
						   ind_f <= cf1 + bw_half - 10U);
				}

				if (!dfs_ok || !chan_ok) {
					dev_dbg(dev, "RADAR ignored ch=%u type=%u (dfs=%d cur=%u cf1=%u w=%u)\n",
						chan, rtype, dfs_ok, pri_f, cf1, w);
				} else {
					dev_info(dev, "RADAR detected ch=%u type=%u\n",
						 chan, rtype);
					/* Defer cancel_delayed_work() and cfg80211 radar/CAC
					 * notifications to radar_work so we never call external
					 * cfg80211 APIs while holding hardirq ind_lock/man_lock.
					 */
					if (priv->cac_active && priv->cac_chandef.chan) {
						priv->cac_active = false;
						priv->radar_was_cac = true;
						priv->radar_cac_gen = priv->cac_gen;
						priv->radar_cac_ndev = priv->cac_ndev;
						priv->radar_cac_link_id = priv->cac_link_id;
						priv->cac_ndev = NULL;
						priv->radar_chandef = priv->cac_chandef;
					} else if (!priv->radar_pending) {
						priv->radar_was_cac = false;
						priv->radar_cac_gen = 0;
						priv->radar_cac_ndev = NULL;
					}
					priv->radar_is_radar = true;
					priv->radar_chan_gen = priv->chan_gen;
					priv->radar_pending = true;
					if (!priv->removing)
						schedule_work(&priv->radar_work);
				}
			} else if (ind_id != 0x332a) {
				dev_dbg(dev, "MAN_IND rx: idx=%u msg_id=0x%04x p0=0x%08x p1=0x%08x\n",
					idx, ind_id, p0, p1);
			}
			/* Return indication descriptor to firmware */
			wav500_ipc_ring_push(priv,
					     WAV500_RING_TYPE_MAN_IND |
					     ((u32)(idx & 0x3ff) << 5));
		} else {
			dev_dbg(dev, "FW ring msg: type=%u idx=%u raw=0x%08x\n",
				type, idx, entry);
		}
	}
	spin_unlock_irqrestore(&priv->ind_lock, flags);
}

int wav500_ipc_send_man_req(struct wav500_priv *priv, u16 msg_id, u8 vap_idx,
			    const void *req, size_t req_len,
			    void *rsp, size_t rsp_len, unsigned int timeout_ms)
{
	struct wav500_chi *chi = &priv->chi;
	u8 *aligned_buf = priv->man_req_aligned_buf;
	u32 slot_off, ring_word;
	u16 slot_idx;
	unsigned long deadline, flags;
	int ret = 0;

	if (!READ_ONCE(priv->ipc_ready) || !chi->man_req_bdr_cnt)
		return -ENODEV;
	if (req_len > WAV500_MAN_REQ_PAYLOAD_MAX ||
	    rsp_len > WAV500_MAN_REQ_PAYLOAD_MAX)
		return -EINVAL;

	mutex_lock(&priv->man_lock);
	if (!READ_ONCE(priv->ipc_ready)) {
		mutex_unlock(&priv->man_lock);
		return -ENODEV;
	}
	if ((msg_id == WAV500_UMI_MAN_GET_TEMPERATURE_REQ &&
	     (!READ_ONCE(priv->radio_on) || !READ_ONCE(priv->calibrated) ||
	      !READ_ONCE(priv->cur_freq) || READ_ONCE(priv->scanning))) ||
	    ((msg_id == WAV500_UMI_MAN_SET_ANTENNAS_REQ ||
	      msg_id == WAV500_UMI_MAN_SET_TX_PWR_LIM ||
	      msg_id == WAV500_UMI_MAN_POLL_CLIENT_REQ) &&
	     !READ_ONCE(priv->radio_on)) ||
	    (msg_id == WAV500_UMI_MAN_SET_TPC_CFG_REQ &&
	     !READ_ONCE(priv->radio_on) && READ_ONCE(priv->calibrated))) {
		mutex_unlock(&priv->man_lock);
		return -ENODATA;
	}

	/* Pick a free man_req BDR slot not still owned by FW after a prior
	 * timeout (prevents 2-slot SHRAM clobber and stale-CFM ABA mismatch).
	 */
	{
		u16 nslots = min_t(u16, chi->man_req_bdr_cnt,
				   WAV500_MAN_REQ_MAX_SLOTS);
		u16 k;
		bool found = false, reclaimed = false;

		spin_lock_irqsave(&priv->ind_lock, flags);
		for (k = 0; k < nslots; k++) {
			u16 cand = (priv->man_next_slot + k) % chi->man_req_bdr_cnt;

			if (cand < WAV500_MAN_REQ_MAX_SLOTS &&
			    !test_bit(cand, priv->man_slot_busy) &&
			    priv->man_slot_inflight[cand] < WAV500_MAN_SLOT_MAX_INFLIGHT) {
				u16 pos = priv->man_slot_inflight[cand]++;

				slot_idx = cand;
				priv->man_next_slot = (cand + 1) % chi->man_req_bdr_cnt;
				__set_bit(cand, priv->man_slot_busy);
				priv->man_slot_msg_ids[cand][pos] = msg_id & 0x0fff;
				priv->man_slot_quarantine_until[cand] = 0;
				found = true;
				break;
			}
		}
		if (!found) {
			unsigned long now = jiffies;

			for (k = 0; k < nslots; k++) {
				u16 cand = (priv->man_next_slot + k) % chi->man_req_bdr_cnt;

				/* Never reclaim an inflight quarantined slot if
				 * any active inflight entry on that slot shares
				 * msg_id (prevents delayed-CFM ABA mis-matching
				 * since FW echoes no sequence token).
				 */
				if (cand < WAV500_MAN_REQ_MAX_SLOTS &&
				    priv->man_slot_inflight[cand] < WAV500_MAN_SLOT_MAX_INFLIGHT &&
				    priv->man_slot_quarantine_until[cand] &&
				    !wav500_man_slot_has_msg_id(priv, cand,
								msg_id & 0x0fff) &&
				    time_after_eq(now, priv->man_slot_quarantine_until[cand])) {
					u16 pos = priv->man_slot_inflight[cand]++;

					slot_idx = cand;
					priv->man_next_slot = (cand + 1) % chi->man_req_bdr_cnt;
					__set_bit(cand, priv->man_slot_busy);
					priv->man_slot_msg_ids[cand][pos] = msg_id & 0x0fff;
					priv->man_slot_quarantine_until[cand] = 0;
					found = true;
					reclaimed = true;
					break;
				}
			}
		}
		spin_unlock_irqrestore(&priv->ind_lock, flags);
		if (reclaimed)
			dev_warn_ratelimited(&priv->pdev->dev,
					     "UMI MAN_REQ reclaimed quarantined slot %u for id=0x%04x\n",
					     slot_idx, msg_id);
		if (!found) {
			dev_warn_ratelimited(&priv->pdev->dev,
					     "UMI MAN_REQ ring busy (cnt=%u) for id=0x%04x\n",
					     chi->man_req_bdr_cnt, msg_id);
			mutex_unlock(&priv->man_lock);
			return -EBUSY;
		}
	}
	slot_off = chi->man_req_bdr_off + slot_idx * WAV500_MAN_REQ_SLOT_SIZE;

	/* Write 16-byte BDR header (msg_id in word 1 bits [31:16]) */
	wav500_w32(priv, slot_off + 0x00, 0);
	wav500_w32(priv, slot_off + 0x04, ((u32)msg_id) << 16);
	wav500_w32(priv, slot_off + 0x08, 0);
	wav500_w32(priv, slot_off + 0x0c, 0);

	/* Write 32-bit aligned LE payload and scrub buffer immediately
	 * (serialized exclusively by priv->man_lock).
	 */
	memset(aligned_buf, 0, WAV500_MAN_REQ_PAYLOAD_MAX);
	if (req && req_len)
		memcpy(aligned_buf, req, req_len);
	wav500_shram_write_bytes(priv, slot_off + WAV500_MAN_REQ_HDR_SIZE,
				 aligned_buf, ALIGN(max_t(size_t, req_len, 4), 4));
	memzero_explicit(aligned_buf, WAV500_MAN_REQ_PAYLOAD_MAX);

	spin_lock_irqsave(&priv->ind_lock, flags);
	if (!priv->ipc_ready || priv->removing) {
		if (slot_idx < WAV500_MAN_REQ_MAX_SLOTS) {
			wav500_man_slot_remove_msg_id(priv, slot_idx,
						      msg_id & 0x0fff);
			if (priv->man_slot_inflight[slot_idx] == 0) {
				__clear_bit(slot_idx, priv->man_slot_busy);
				priv->man_slot_quarantine_until[slot_idx] = 0;
			} else if (!priv->man_slot_quarantine_until[slot_idx]) {
				unsigned long q = jiffies +
					msecs_to_jiffies(WAV500_MAN_SLOT_QUARANTINE_MS);

				priv->man_slot_quarantine_until[slot_idx] = q ? q : 1UL;
			}
		}
		spin_unlock_irqrestore(&priv->ind_lock, flags);
		mutex_unlock(&priv->man_lock);
		return -ENODEV;
	}
	reinit_completion(&priv->man_cfm);
	priv->man_pending_idx = slot_idx;
	priv->man_pending_msg_id = msg_id;
	priv->man_err = 0;
	priv->man_pending = true;
	spin_unlock_irqrestore(&priv->ind_lock, flags);

	ring_word = WAV500_RING_TYPE_MAN_REQ |
		    ((u32)(slot_idx & 0x3ff) << 5) |
		    ((u32)(vap_idx & 0xf) << 15);
	wav500_ipc_ring_push(priv, ring_word);

	/* Wait for IRQ completion, with short polling fallback for bring-up */
	deadline = jiffies + msecs_to_jiffies(timeout_ms);
	while (READ_ONCE(priv->man_pending) && time_before(jiffies, deadline)) {
		if (wait_for_completion_timeout(&priv->man_cfm,
						msecs_to_jiffies(20)))
			break;
		wav500_ipc_poll_rx(priv);
	}

	spin_lock_irqsave(&priv->ind_lock, flags);
	if (priv->man_pending) {
		unsigned long q = jiffies + msecs_to_jiffies(WAV500_MAN_SLOT_QUARANTINE_MS);

		priv->man_pending = false;
		if (slot_idx < WAV500_MAN_REQ_MAX_SLOTS) {
			__set_bit(slot_idx, priv->man_slot_busy);
			if (priv->man_slot_inflight[slot_idx] == 0) {
				priv->man_slot_msg_ids[slot_idx][0] = msg_id & 0x0fff;
				priv->man_slot_inflight[slot_idx] = 1;
			}
			priv->man_slot_quarantine_until[slot_idx] = q ? q : 1UL;
		}
		ret = -ETIMEDOUT;
	} else if (priv->man_err) {
		ret = priv->man_err;
	} else if (rsp && rsp_len) {
		memcpy(rsp, priv->man_cfm_buf, rsp_len);
	}
	spin_unlock_irqrestore(&priv->ind_lock, flags);

	if (ret == -ETIMEDOUT)
		dev_info(&priv->pdev->dev,
			 "UMI TIMEOUT id=0x%04x vap=%u after %ums\n",
			 msg_id, vap_idx, timeout_ms);

	mutex_unlock(&priv->man_lock);
	return ret;
}

int wav500_umi_get_mib(struct wav500_priv *priv, u16 mib_id,
		       u16 *status_out, u8 *val_out, size_t val_len)
{
	u8 req[0x54] = { };
	u8 rsp[0x54] = { };
	u16 st;
	int ret;

	req[0] = mib_id & 0xff;
	req[1] = (mib_id >> 8) & 0xff;

	ret = wav500_ipc_send_man_req(priv, WAV500_UMI_MAN_GET_MIB_REQ, 0,
				      req, sizeof(req), rsp, sizeof(rsp), 2000);
	if (ret)
		return ret;

	st = rsp[2] | ((u16)rsp[3] << 8);
	if (status_out)
		*status_out = st;
	if (val_out && val_len)
		memcpy(val_out, rsp + 4, min_t(size_t, val_len, 0x50));
	return 0;
}

int wav500_load_progmodel(struct wav500_priv *priv, const char *filename)
{
	struct device *dev = &priv->pdev->dev;
	const struct firmware *fw;
	size_t pos = 0;
	u32 pm_ver;
	int ret;

	ret = request_firmware(&fw, filename, dev);
	if (ret) {
		dev_err(dev, "missing ProgModel '%s' (%d)\n", filename, ret);
		return ret;
	}
	if (!fw->size || (fw->size & 3)) {
		dev_err(dev, "invalid ProgModel size %zu for '%s'\n",
			fw->size, filename);
		release_firmware(fw);
		return -EINVAL;
	}

	/* Step 1: Prepare firmware for ProgModel download (UMI 0x041b) */
	ret = wav500_ipc_send_man_req(priv, WAV500_UMI_MAN_PREPARE_PM_REQ, 0,
				      NULL, 0, NULL, 0, 5000);
	if (ret) {
		dev_err(dev, "UMI PREPARE_PM (0x041b) failed: %d\n", ret);
		release_firmware(fw);
		return ret;
	}

	/* Step 2: Stream ProgModel in <=8000-byte chunks to SHRAM+0x14 */
	while (pos < fw->size) {
		size_t chunk = min_t(size_t, fw->size - pos, WAV500_PM_CHUNK_MAX);

		wav500_shram_write_bytes(priv, WAV500_PM_SHRAM_OFF,
					 fw->data + pos, chunk);
		/* Trailing 12-byte zero terminator expected by FW */
		wav500_w32(priv, WAV500_PM_SHRAM_OFF + chunk + 0, 0);
		wav500_w32(priv, WAV500_PM_SHRAM_OFF + chunk + 4, 0);
		wav500_w32(priv, WAV500_PM_SHRAM_OFF + chunk + 8, 0);
		wmb();

		ret = wav500_ipc_send_man_req(priv, WAV500_UMI_MAN_DOWNLOAD_PM_REQ, 0,
					      NULL, 0, NULL, 0, 5000);
		if (ret) {
			dev_err(dev, "UMI DOWNLOAD_PM (0x0402) failed at %zu/%zu: %d\n",
				pos, fw->size, ret);
			release_firmware(fw);
			return ret;
		}
		pos += chunk;
	}

	release_firmware(fw);

	pm_ver = wav500_r32(priv, WAV500_PROGMODEL_VER);
	dev_info(dev, "ProgModel '%s' (%zu B) LOADED! hw_ver=%u (raw=0x%08x)\n",
		 filename, pos, pm_ver & 0xffff, pm_ver);
	return 0;
}

int wav500_load_cal(struct wav500_priv *priv)
{
	struct device *dev = &priv->pdev->dev;
	const char *cal_name = priv->radio_idx == 0 ?
		"wav500/cal_wlan0.bin" : "wav500/cal_wlan1.bin";
	const struct firmware *fw;
	size_t off;
	int ret;

	priv->xtal_val = 0x8c;
	priv->rssi_cal_len = 0;
	priv->tpc_struct_size = 0;
	priv->tpc_count = 0;

	ret = request_firmware(&fw, cal_name, dev);
	if (ret) {
		dev_err(dev, "calibration '%s' not found (%d); refusing uncalibrated radio bringup\n",
			cal_name, ret);
		return ret;
	}

	/* Walk v5 CIS TLV list starting at offset 0x29 */
	{
		u8 cal_mac[ETH_ALEN] = {};
		bool have_cal_mac = false;

		for (off = 0x29; off + 2 <= fw->size; ) {
			u8 tag = fw->data[off];
			u8 len = fw->data[off + 1];
			const u8 *val = &fw->data[off + 2];

			if (tag == 0xff || tag == 0x00 || off + 2 + len > fw->size)
				break;

			if (tag == 0x80 && len >= 13) {
				priv->hw_type = val[0];
				priv->hw_rev = val[1];
				memcpy(cal_mac, &val[5], ETH_ALEN);
				have_cal_mac = is_valid_ether_addr(cal_mac);
			} else if (tag == 0x84 && len >= 2) {
				priv->xtal_val = get_unaligned_le16(val);
			} else if (tag == 0x8b && len <= sizeof(priv->rssi_cal)) {
				memcpy(priv->rssi_cal, val, len);
				priv->rssi_cal_len = len;
			} else if ((tag == 0x8a || tag == 0x87) && len > 1) {
				u8 ss = val[0];
				size_t p = 1;

				if (ss >= 7 && ss <= 20 &&
				    (!priv->tpc_struct_size || priv->tpc_struct_size == ss)) {
					priv->tpc_struct_size = ss;
					while (p + 1 + 4 * ss <= len) {
						u8 ch = val[p++];
						int a;

						for (a = 0; a < 4; a++) {
							if (priv->tpc_count < ARRAY_SIZE(priv->tpc_entries)) {
								int idx = priv->tpc_count++;

								memset(&priv->tpc_entries[idx], 0,
								       sizeof(priv->tpc_entries[idx]));
								priv->tpc_entries[idx].chan = ch;
								priv->tpc_entries[idx].ant = val[p] >> 6;
								priv->tpc_entries[idx].bw = val[p + 1] >> 6;
								memcpy(priv->tpc_entries[idx].raw, &val[p], ss);
							}
							p += ss;
						}
					}
				}
			}
			off += 2 + len;
		}

		if (!priv->tpc_count || !priv->tpc_struct_size) {
			dev_err(dev, "calibration '%s' (%zu B) has no valid Gen5 TPC table\n",
				cal_name, fw->size);
			release_firmware(fw);
			return -EINVAL;
		}

		/*
		 * Commit calibration MAC only after TPC table validation
		 * succeeds, and only when the interface is not yet UP;
		 * changing dev_addr mid-start_ap breaks hostapd's SA check in
		 * cfg80211_mlme_mgmt_tx(). Use rtnl_trylock() so we never
		 * invert fw_boot_lock/wiphy_lock against rtnl_lock.
		 */
		if (have_cal_mac) {
			struct wav500_vif *pvif = READ_ONCE(priv->primary_vif);
			struct net_device *ndev = pvif ? pvif->ndev : NULL;

			if (ndev) {
				if (rtnl_trylock()) {
					if (!netif_running(ndev)) {
						memcpy(priv->mac_addr, cal_mac, ETH_ALEN);
						memcpy(priv->wiphy->perm_addr,
						       priv->mac_addr, ETH_ALEN);
						eth_hw_addr_set(ndev, priv->mac_addr);
					} else {
						memcpy(priv->mac_addr, ndev->dev_addr,
						       ETH_ALEN);
						memcpy(priv->wiphy->perm_addr,
						       ndev->dev_addr, ETH_ALEN);
					}
					rtnl_unlock();
				} else {
					dev_warn(&priv->pdev->dev,
						 "caldata MAC %pM skipped (rtnl busy); keeping %pM\n",
						 cal_mac, priv->mac_addr);
				}
			} else {
				memcpy(priv->mac_addr, cal_mac, ETH_ALEN);
				memcpy(priv->wiphy->perm_addr,
				       priv->mac_addr, ETH_ALEN);
			}
		}
	}

	dev_info(dev, "loaded '%s' (%zu B): hw_type=0x%02x('%c') hw_rev=0x%02x('%c') xtal=0x%04x rssi=%uB tpc=%u(ss=%u) MAC=%pM\n",
		 cal_name, fw->size, priv->hw_type, priv->hw_type,
		 priv->hw_rev, priv->hw_rev, priv->xtal_val,
		 priv->rssi_cal_len, priv->tpc_count, priv->tpc_struct_size,
		 priv->mac_addr);

	release_firmware(fw);
	return 0;
}

int wav500_umi_send_rssi_cal(struct wav500_priv *priv)
{
	struct device *dev = &priv->pdev->dev;
	u8 req[132] = { };
	int ret;

	if (!priv->rssi_cal_len)
		return 0;

	req[0] = priv->rssi_cal_len;
	memcpy(&req[1], priv->rssi_cal, priv->rssi_cal_len);
	ret = wav500_ipc_send_man_req(priv, WAV500_UMI_MAN_SET_RSSI_CAL_REQ, 0,
				      req, 1 + priv->rssi_cal_len,
				      NULL, 0, 5000);
	if (ret) {
		dev_err(dev, "UMI SET_RSSI_CAL (0x045b) failed: %d\n", ret);
		return ret;
	}
	dev_info(dev, "UMI SET_RSSI_CAL (0x045b, %u B) cfm: ok\n",
		 priv->rssi_cal_len);
	return 0;
}

int wav500_load_psdb(struct wav500_priv *priv)
{
	struct device *dev = &priv->pdev->dev;
	const struct firmware *fw;
	const u8 *d;
	size_t off, blk_off = 0;
	bool found = false;
	u32 nrows = 0, ncols = 0, r;
	u8 target_type = priv->hw_type ? priv->hw_type : (priv->is_5ghz ? 'P' : 'V');
	u8 target_rev = priv->hw_rev ? priv->hw_rev : (priv->is_5ghz ? 'S' : 'C');
	int tables_loaded = 0, ret;

	ret = request_firmware(&fw, "wav500/PSD.bin", dev);
	if (ret) {
		dev_warn(dev, "PSD.bin not found (%d)\n", ret);
		return ret;
	}
	d = fw->data;

	/* Scan 0xaaaa5555 platform blocks to find our (chip_id, hw_type, hw_rev) */
	for (off = 0; off + 20 < fw->size; off += 4) {
		u32 marker = get_unaligned_le32(d + off);
		u32 cid = 0, ht = 0, hr = 0;

		if (marker == 0x66669999)
			break;
		if (marker != 0xaaaa5555)
			continue;

		nrows = get_unaligned_le32(d + off + 4);
		ncols = get_unaligned_le32(d + off + 8);
		if (ncols != 2 || nrows == 0 ||
		    nrows > (WAV500_MAN_REQ_PAYLOAD_MAX - 8) / 8 ||
		    off + 12 + (size_t)nrows * 8 > fw->size)
			continue;

		for (r = 0; r < nrows; r++) {
			u32 k = get_unaligned_le32(d + off + 12 + r * 8);
			u32 v = get_unaligned_le32(d + off + 16 + r * 8);

			if (k == 1)
				cid = v;
			else if (k == 0x0b)
				ht = v;
			else if (k == 0x0c)
				hr = v;
		}
		if (cid == priv->chip_id && ht == target_type && hr == target_rev) {
			blk_off = off;
			found = true;
			break;
		}
	}

	if (!found) {
		dev_err(dev, "PSD.bin: no block for chip=0x%04x type=0x%02x rev=0x%02x\n",
			priv->chip_id, target_type, target_rev);
		release_firmware(fw);
		return -ENOENT;
	}

	/* 1) Send PSDB fields array via UMI 0x0457 ([nrows, ncols, k0, v0, ...]) */
	if (8 + nrows * 8 <= WAV500_MAN_REQ_PAYLOAD_MAX) {
		ret = wav500_ipc_send_man_req(priv, WAV500_UMI_MAN_PSDB_FIELDS_REQ, 0,
					      d + blk_off + 4, 8 + nrows * 8,
					      NULL, 0, 5000);
		if (ret) {
			dev_err(dev, "UMI PSDB_FIELDS (0x0457) failed: %d\n", ret);
			release_firmware(fw);
			return ret;
		}
	}

	/* 2) Send every FW table referenced in the platform block via UMI 0x0458 */
	for (r = 0; r < nrows; r++) {
		u32 key = get_unaligned_le32(d + blk_off + 12 + r * 8);
		u32 toff = get_unaligned_le32(d + blk_off + 16 + r * 8);
		u32 tr, tc, twords;
		u8 req[4];

		if (key < 0x10000 || !toff)
			continue;
		if (toff > fw->size || fw->size - toff < 12)
			continue;
		if (get_unaligned_le32(d + toff) != 0x66669999)
			continue;

		tr = get_unaligned_le32(d + toff + 4);
		tc = get_unaligned_le32(d + toff + 8);
		if (!tr || !tc || tr > 2000 || tc > 2000)
			continue;
		twords = 2 + tr * tc;
		if (twords > 2000 || (size_t)twords * 4 > fw->size - (size_t)toff - 4)
			continue;

		wav500_shram_write_bytes(priv, WAV500_PM_SHRAM_OFF,
					 d + toff + 4, twords * 4);
		put_unaligned_le32(key, req);
		ret = wav500_ipc_send_man_req(priv, WAV500_UMI_MAN_PSDB_TABLE_REQ, 0,
					      req, sizeof(req), NULL, 0, 5000);
		if (ret) {
			dev_warn(dev, "UMI PSDB_TABLE(0x%08x) failed: %d\n", key, ret);
			continue;
		}
		tables_loaded++;
	}

	release_firmware(fw);
	dev_info(dev, "PSD.bin loaded (blk@0x%zx type='%c' rev='%c'): fields=%u tables=%d\n",
		 blk_off, target_type, target_rev, nrows, tables_loaded);
	if (!tables_loaded) {
		dev_err(dev, "PSD.bin loaded 0 tables for type='%c' rev='%c'\n",
			target_type, target_rev);
		return -EIO;
	}
	return 0;
}

int wav500_umi_data_path_init(struct wav500_priv *priv)
{
	struct device *dev = &priv->pdev->dev;
	const u32 ring_bytes = WAV500_DP_RING_SIZE * WAV500_DP_HD_SIZE;
	const u32 bss_ring_bytes = WAV500_BSS_RING_SIZE * WAV500_DP_HD_SIZE;
	phys_addr_t dc_tx_in_pa = 0, dc_rx_out_pa = 0;
	u8 req[0x48] = { };
	u8 rsp[0x48] = { };
	int ret;

	if (priv->dp_inited)
		return 0;

	if (priv->dc_enabled) {
		struct xrx500_dcdp_port *port = wav500_dc_port(priv);

		if (!port)
			return -ENODEV;

		/* DirectConnect HW_MODE0 (DC_MODE_0):
		 *   tx_in  = CBM DQM4/24 desc0 (32 x 16B)
		 *   tx_out = CBM DQM4/24 ptr_rtn (32 x 4B)
		 *   rx_in  = 0 (RD buffers seeded directly in SHRAM RD pool)
		 *   rx_out = DMA1TX ch 7/8 ring (N x 16B)
		 */
		dc_tx_in_pa = port->tx_in.phys;
		dc_rx_out_pa = port->rx_out.phys;
		put_unaligned_le32((u32)port->tx_in.phys, &req[0x00]);
		put_unaligned_le32(port->tx_in.entries * port->tx_in.entry_size,
				   &req[0x04]);
		put_unaligned_le32((u32)port->tx_out.phys, &req[0x08]);
		put_unaligned_le32(port->tx_out.entries * port->tx_out.entry_size,
				   &req[0x0c]);
		put_unaligned_le32(0, &req[0x10]);
		put_unaligned_le32(0, &req[0x14]);
		put_unaligned_le32((u32)port->rx_out.phys, &req[0x18]);
		put_unaligned_le32(port->rx_out.entries * port->rx_out.entry_size,
				   &req[0x1c]);
		req[0x40] = 1; /* HW_MODE0 */
	} else {
		/* SW internal rings mode (mode 0): TX in/out, RX in/out */
		put_unaligned_le32((u32)priv->tx_ring.hds_dma, &req[0x00]);
		put_unaligned_le32(ring_bytes,                 &req[0x04]);
		put_unaligned_le32((u32)priv->tx_ring.hds_dma, &req[0x08]);
		put_unaligned_le32(ring_bytes,                 &req[0x0c]);
		put_unaligned_le32((u32)priv->rx_ring.hds_dma, &req[0x10]);
		put_unaligned_le32(ring_bytes,                 &req[0x14]);
		put_unaligned_le32((u32)priv->rx_ring.hds_dma, &req[0x18]);
		put_unaligned_le32(ring_bytes,                 &req[0x1c]);
		req[0x40] = 0; /* PCI SW internal rings mode */
	}
	put_unaligned_le32((u32)priv->bss_tx_ring.hds_dma, &req[0x20]);
	put_unaligned_le32(bss_ring_bytes,                 &req[0x24]);
	put_unaligned_le32((u32)priv->bss_rx_ring.hds_dma, &req[0x28]);
	put_unaligned_le32(bss_ring_bytes,                 &req[0x2c]);
	req[0x41] = 1;
	req[0x42] = 1;
	req[0x43] = priv->radio_idx;
	req[0x44] = 1; /* rtlog max_nof_streams >= 1 */

	ret = wav500_ipc_send_man_req(priv, WAV500_UMI_MAN_DATA_PATH_INIT, 0,
				      req, sizeof(req), rsp, sizeof(rsp), 5000);
	if (ret) {
		dev_err(dev, "UMI DATA_PATH_INIT (0x040e, mode=%u) failed: %d\n",
			req[0x40], ret);
		return ret;
	}
	priv->dp_inited = true;
	if (req[0x40] == 1)
		dev_info(dev,
			 "UMI DATA_PATH_INIT (0x040e, mode=1 DC_MODE_0, tx_in=%pa rx_out=%pa) cfm: ok\n",
			 &dc_tx_in_pa, &dc_rx_out_pa);
	else
		dev_info(dev,
			 "UMI DATA_PATH_INIT (0x040e, mode=%u, dma=%pad) cfm: ok\n",
			 req[0x40], &priv->dp_rings_dma);
	return 0;
}

int wav500_umi_hw_dep_cfg(struct wav500_priv *priv, u32 xtal_val)
{
	struct device *dev = &priv->pdev->dev;
	u8 req[12] = { };
	u8 rsp[12] = { };
	int ret;

	put_unaligned_le32(xtal_val, &req[0]);
	ret = wav500_ipc_send_man_req(priv, WAV500_UMI_MAN_HW_DEP_CFG_REQ, 0,
				      req, sizeof(req), rsp, sizeof(rsp), 5000);
	if (ret) {
		dev_err(dev, "UMI HW_DEP_CFG (0x041c) failed: %d\n", ret);
		return ret;
	}
	dev_info(dev, "UMI HW_DEP_CFG (0x041c, xtal=0x%02x) cfm: ok\n", xtal_val);
	return 0;
}

static int wav500_umi_set_mib_raw(struct wav500_priv *priv, u16 mib_id,
				  const u8 *val, size_t len)
{
	struct device *dev = &priv->pdev->dev;
	u8 req[0x54] = { };
	u8 rsp[0x54] = { };
	u16 st;
	int ret;

	put_unaligned_le16(mib_id, &req[0]);
	if (val && len)
		memcpy(&req[4], val, min_t(size_t, len, 0x50));
	ret = wav500_ipc_send_man_req(priv, WAV500_UMI_MAN_SET_MIB_REQ, 0,
				      req, sizeof(req), rsp, sizeof(rsp), 5000);
	if (ret) {
		dev_err(dev, "UMI SET_MIB(0x%04x) failed: %d\n", mib_id, ret);
		return ret;
	}
	st = get_unaligned_le16(&rsp[2]);
	dev_info(dev, "UMI SET_MIB(0x%04x) cfm: status=0x%04x\n", mib_id, st);
	return st ? -EIO : 0;
}

int wav500_umi_pre_activate(struct wav500_priv *priv)
{
	struct device *dev = &priv->pdev->dev;
	u8 mib_pre[0x50] = { };
	u8 mib_spec[4] = { 0, 0, 0, 0 };
	u8 req[16] = { };
	u8 rsp[16] = { };
	u16 st;
	int ret;

	if (priv->pre_activated)
		return 0;

	/* Set MIB_PRE_ACTIVATE (0x0109), spectrum mode (0x1202), and IEEE MAC (0x0040) */
	mib_pre[3] = priv->is_5ghz ? 8 : 5; /* 11anac / 11bgn */
	put_unaligned_le32(priv->is_5ghz ? 0x00000ff0 : 0x00000fff, &mib_pre[8]);
	put_unaligned_le32(priv->is_5ghz ? 0x00000150 : 0x0000000f, &mib_pre[12]);
	ret = wav500_umi_set_mib_raw(priv, 0x0109, mib_pre, sizeof(mib_pre));
	if (ret)
		return ret;
	ret = wav500_umi_set_mib_raw(priv, 0x1202, mib_spec, 1);
	if (ret)
		return ret;
	ret = wav500_umi_set_mib_raw(priv, 0x0040, priv->mac_addr, ETH_ALEN);
	if (ret)
		return ret;

	ret = wav500_ipc_send_man_req(priv, WAV500_UMI_MAN_PRE_ACTIVATE_REQ, 0,
				      req, sizeof(req), rsp, sizeof(rsp), 5000);
	if (ret) {
		dev_err(dev, "UMI PRE_ACTIVATE (0x0452) failed: %d\n", ret);
		return ret;
	}

	st = rsp[0] | ((u16)rsp[1] << 8);
	dev_info(dev, "UMI PRE_ACTIVATE (0x0452) cfm: status=0x%04x\n", st);
	if (st == 0)
		priv->pre_activated = true;
	return st ? -EIO : 0;
}

int wav500_umi_hdk_config(struct wav500_priv *priv, u8 ch_mode,
			  u32 offline_mask, u32 online_mask)
{
	struct device *dev = &priv->pdev->dev;
	u8 req[24] = { };
	u8 rsp[24] = { };
	size_t cal_sz = priv->chi.cal_size ? priv->chi.cal_size : 131072;
	int ret;

	if (!priv->cal_buf) {
		if (cal_sz > WAV500_CAL_BUF_MAX) {
			dev_err(dev, "CHI cal_size %zu exceeds max %u\n",
				cal_sz, WAV500_CAL_BUF_MAX);
			return -EINVAL;
		}
		priv->cal_alloc_len = ALIGN(cal_sz, PAGE_SIZE);
		priv->cal_buf = dma_alloc_coherent(dev, priv->cal_alloc_len,
						   &priv->cal_dma, GFP_KERNEL);
		if (!priv->cal_buf)
			return -ENOMEM;
		memset(priv->cal_buf, 0, priv->cal_alloc_len);
	}

	/* 0x00..0x03: host calibration DMA buffer physical address (LE) */
	put_unaligned_le32((u32)priv->cal_dma, &req[0]);
	/* 0x04: setChannelMode (0=FULL, 1=SKIP_AND_SET) */
	req[4] = ch_mode;
	/* 0x08: max TX antennas (4), 0x09: max RX antennas (4) */
	req[8] = 4;
	req[9] = 4;
	/* 0x0a..0x0b: EEPROM version (5), 0x0c..0x0d: TPCv4 points (0 on Gen5) */
	req[10] = 5;
	req[11] = 0;
	req[12] = 0;
	req[13] = 0;
	/* 0x0e: band (0 = 5GHz, 1 = 2.4GHz) */
	req[14] = priv->is_5ghz ? 0 : 1;
	put_unaligned_le32(offline_mask, &req[16]);
	put_unaligned_le32(online_mask, &req[20]);

	ret = wav500_ipc_send_man_req(priv, WAV500_UMI_MAN_HDK_CONFIG_REQ, 0,
				      req, sizeof(req), rsp, sizeof(rsp), 5000);
	if (ret) {
		dev_err(dev, "UMI HDK_CONFIG (0x0450) failed: %d\n", ret);
		return ret;
	}

	{
		u16 st = rsp[0] | ((u16)rsp[1] << 8);

		dev_info(dev, "UMI HDK_CONFIG (0x0450, mode=%u band=%u off=0x%x on=0x%x cal_dma=%pad) cfm: status=%02x %02x\n",
			 ch_mode, req[14], offline_mask, online_mask,
			 &priv->cal_dma, rsp[0], rsp[1]);
		if (st) {
			dev_err(dev, "UMI HDK_CONFIG (0x0450) rejected by FW: status=0x%04x\n",
				st);
			return -EIO;
		}
	}
	priv->hdk_configured = true;
	return 0;
}

int wav500_umi_set_radio_mode(struct wav500_priv *priv, bool enable)
{
	struct device *dev = &priv->pdev->dev;
	u8 req[4] = { enable ? 1 : 0, 0, 0, 0 };
	u8 rsp[4] = { };
	int ret;

	if (!enable) {
		unsigned long iflags;

		spin_lock_irqsave(&priv->ind_lock, iflags);
		WRITE_ONCE(priv->cur_freq, 0);
		WRITE_ONCE(priv->cur_width, 0);
		WRITE_ONCE(priv->cur_cf1, 0);
		spin_unlock_irqrestore(&priv->ind_lock, iflags);
	}

	ret = wav500_ipc_send_man_req(priv, WAV500_UMI_MAN_RADIO_MODE_REQ, 0,
				      req, sizeof(req), rsp, sizeof(rsp), 5000);
	if (ret) {
		dev_err(dev, "UMI RADIO_MODE (0x045c, en=%d) failed: %d\n",
			enable, ret);
		return ret;
	}

	dev_info(dev, "UMI RADIO_MODE (0x045c, en=%d) cfm: val=%02x %02x\n",
		 enable, rsp[0], rsp[1]);
	return 0;
}

int wav500_umi_vap_db_op(struct wav500_priv *priv, u8 vap_id, bool add)
{
	struct device *dev = &priv->pdev->dev;
	u8 req[4] = { add ? 1 : 0, vap_id, 0, 0 };
	u8 rsp[4] = { };
	u16 st;
	int ret;

	ret = wav500_ipc_send_man_req(priv, WAV500_UMI_MAN_VAP_DB_REQ, vap_id,
				      req, sizeof(req), rsp, sizeof(rsp), 5000);
	if (ret) {
		dev_err(dev, "UMI VAP_DB_%s(vap=%u) failed: %d\n",
			add ? "ADD" : "DEL", vap_id, ret);
		return ret;
	}

	st = rsp[2] | ((u16)rsp[3] << 8);
	dev_info(dev, "UMI VAP_DB_%s(vap=%u) cfm: status=0x%04x\n",
		 add ? "ADD" : "DEL", vap_id, st);
	if (st == 0 && vap_id < WAV500_MAX_VAPS && priv->vifs[vap_id])
		priv->vifs[vap_id]->vap_added = add;
	return st ? -EIO : 0;
}

int wav500_umi_stop_vap_traffic(struct wav500_priv *priv, u8 vap_id)
{
	struct device *dev = &priv->pdev->dev;
	u8 req[4] = { 0, 0, vap_id, 0 };
	u8 rsp[4] = { };
	u16 st;
	int ret;

	ret = wav500_ipc_send_man_req(priv, WAV500_UMI_MAN_STOP_VAP_TRAFFIC_REQ,
				      vap_id, req, sizeof(req), rsp,
				      sizeof(rsp), 5000);
	if (ret) {
		dev_err(dev, "UMI STOP_VAP_TRAFFIC(vap=%u) failed: %d\n",
			vap_id, ret);
		return ret;
	}

	st = rsp[0] | ((u16)rsp[1] << 8);
	dev_info(dev, "UMI STOP_VAP_TRAFFIC(vap=%u) cfm: status=0x%04x\n",
		 vap_id, st);
	return st ? -EIO : 0;
}

int wav500_umi_remove_vap(struct wav500_priv *priv, u8 vap_id)
{
	struct device *dev = &priv->pdev->dev;
	u8 req[4] = { 0, 0, vap_id, 0 };
	u8 rsp[4] = { };
	u16 st;
	int ret;

	ret = wav500_ipc_send_man_req(priv, WAV500_UMI_MAN_REMOVE_VAP_REQ,
				      vap_id, req, sizeof(req), rsp,
				      sizeof(rsp), 5000);
	if (ret) {
		dev_err(dev, "UMI REMOVE_VAP(vap=%u) failed: %d\n",
			vap_id, ret);
		return ret;
	}

	st = rsp[0] | ((u16)rsp[1] << 8);
	dev_info(dev, "UMI REMOVE_VAP(vap=%u) cfm: status=0x%04x\n",
		 vap_id, st);
	if (st == 0 && vap_id < WAV500_MAX_VAPS && priv->vifs[vap_id])
		priv->vifs[vap_id]->vap_activated = false;
	return st ? -EIO : 0;
}

int wav500_umi_teardown_vap(struct wav500_priv *priv, u8 vap_id)
{
	struct wav500_vif *vif =
		(vap_id < WAV500_MAX_VAPS) ? priv->vifs[vap_id] : NULL;
	bool was_activated = vif ? vif->vap_activated : false;
	bool was_traffic_active = vif ? (vif->beacon_set && vif->wmm_set) : false;
	bool was_added = vif ? vif->vap_added : false;
	int rm_ret = 0, db_ret = 0;

	if (was_activated && priv->fw_ready) {
		/* WAV500 UMAC stalls on STOP_VAP_TRAFFIC for a VAP whose traffic
		 * was never activated in FW (vendor flag 0x584 set by SET_WMM +
		 * beacon template); skip STOP_VAP_TRAFFIC on scan/CAC pre-activated
		 * VAPs.
		 */
		if (was_traffic_active)
			wav500_umi_stop_vap_traffic(priv, vap_id);
		if (priv->fw_ready)
			rm_ret = wav500_umi_remove_vap(priv, vap_id);
	}
	if (vif && (!priv->fw_ready || !was_activated || rm_ret == 0)) {
		vif->vap_activated = false;
		vif->beacon_set = false;
		vif->wmm_set = false;
	}

	if (was_added && priv->fw_ready && (!was_activated || rm_ret == 0))
		db_ret = wav500_umi_vap_db_op(priv, vap_id, false);
	if (vif && (!priv->fw_ready ||
		    (!was_added) ||
		    ((!was_activated || rm_ret == 0) && db_ret == 0))) {
		vif->vap_added = false;
		memset(vif->key_valid, 0, sizeof(vif->key_valid));
	}

	if (!priv->fw_ready)
		return 0;
	return rm_ret ? rm_ret : db_ret;
}

static int wav500_umi_calibrate_batch(struct wav500_priv *priv,
				      const u8 *chans, u8 num_chans, u8 width)
{
	struct device *dev = &priv->pdev->dev;
	u8 req[0x2c] = { };
	u8 rsp[0x2c] = { };
	u32 status;
	int ret;

	if (!chans || !num_chans || num_chans > 32)
		return -EINVAL;

	memcpy(&req[8], chans, num_chans);
	req[0x28] = num_chans;
	req[0x29] = width;

	ret = wav500_ipc_send_man_req(priv, WAV500_UMI_MAN_CALIBRATE_REQ, 0,
				      req, sizeof(req), rsp, sizeof(rsp), 20000);
	if (ret) {
		dev_err(dev, "UMI CALIBRATE(n=%u ch0=%u w=%u) failed: %d\n",
			num_chans, chans[0], width, ret);
		return ret;
	}
	status = get_unaligned_le32(&rsp[4]);
	dev_info(dev, "UMI CALIBRATE(n=%u ch0=%u w=%u) cfm: status=0x%08x\n",
		 num_chans, chans[0], width, status);
	return status ? -EIO : 0;
}

int wav500_umi_calibrate(struct wav500_priv *priv, u8 ch, u8 width)
{
	return wav500_umi_calibrate_batch(priv, &ch, 1, width);
}

static bool wav500_chan_enabled(struct wiphy *wiphy, enum nl80211_band band,
				u8 ch_num)
{
	int freq = ieee80211_channel_to_frequency(ch_num, band);
	struct ieee80211_channel *c;

	if (!wiphy || !freq)
		return false;
	c = ieee80211_get_channel(wiphy, freq);
	return c && !(c->flags & IEEE80211_CHAN_DISABLED);
}

/*
 * Run cold offline calibration across all enabled channels and channel
 * widths (20/40/80 MHz on 5GHz, 20/40 MHz on 2.4GHz) in one pass BEFORE the
 * first SET_CHAN, matching vendor mtlk.ko do_calibrations(). Channels are
 * dynamically filtered against wiphy regulatory flags, and completed widths
 * are tracked in priv->cal_done_mask so partial-failure retries do not resend
 * already-completed batches. The firmware caches all per-(channel, width)
 * calibration records in priv->cal_buf and loads them on each SET_CHAN;
 * calling CALIBRATE again after SET_CHAN trips MAC_FATAL (GroupID=29
 * FileID=23 Line=1435, p0=4).
 */
int wav500_umi_calibrate_all(struct wav500_priv *priv)
{
	static const u8 ch5_40[] = {
		36, 44, 52, 60, 100, 108, 116, 124, 132, 140, 149, 157,
	};
	static const u8 ch5_80[] = {
		36, 52, 100, 116, 132, 149,
	};
	static const u8 ch2_40[] = {
		1, 2, 3, 4, 5, 6, 7, 8, 9,
	};
	enum nl80211_band band = priv->is_5ghz ? NL80211_BAND_5GHZ :
						 NL80211_BAND_2GHZ;
	struct ieee80211_supported_band *sband = priv->wiphy ?
						 priv->wiphy->bands[band] : NULL;
	u8 list[32];
	u8 n;
	int i, ret;

	if (priv->calibrated)
		return 0;
	if (!sband)
		return -ENODEV;

	/* Width 0 (20 MHz): all non-disabled channels in wiphy band */
	if (!(priv->cal_done_mask & BIT(0))) {
		n = 0;
		if (sband) {
			for (i = 0; i < sband->n_channels && n < sizeof(list); i++) {
				struct ieee80211_channel *c = &sband->channels[i];
				int ch_num;

				if (c->flags & IEEE80211_CHAN_DISABLED)
					continue;
				ch_num = ieee80211_frequency_to_channel(c->center_freq);
				if (ch_num > 0 && ch_num <= 255)
					list[n++] = (u8)ch_num;
			}
		}
		if (n) {
			ret = wav500_umi_calibrate_batch(priv, list, n, 0);
			if (ret)
				return ret;
		}
		priv->cal_done_mask |= BIT(0);
	}

	/* Width 1 (40 MHz): vendor low_chan_40 filtered by both 20 MHz sub-channels */
	if (!(priv->cal_done_mask & BIT(1))) {
		const u8 *tbl = priv->is_5ghz ? ch5_40 : ch2_40;
		size_t tbl_len = priv->is_5ghz ? sizeof(ch5_40) : sizeof(ch2_40);

		n = 0;
		for (i = 0; i < tbl_len && n < sizeof(list); i++) {
			u8 lo = tbl[i];

			if (wav500_chan_enabled(priv->wiphy, band, lo) &&
			    wav500_chan_enabled(priv->wiphy, band, lo + 4))
				list[n++] = lo;
		}
		if (n) {
			ret = wav500_umi_calibrate_batch(priv, list, n, 1);
			if (ret)
				return ret;
		}
		priv->cal_done_mask |= BIT(1);
	}

	/* Width 2 (80 MHz, 5GHz only): vendor low_chan_80 filtered by all 4 sub-channels */
	if (priv->is_5ghz && !(priv->cal_done_mask & BIT(2))) {
		n = 0;
		for (i = 0; i < sizeof(ch5_80) && n < sizeof(list); i++) {
			u8 lo = ch5_80[i];

			if (wav500_chan_enabled(priv->wiphy, band, lo) &&
			    wav500_chan_enabled(priv->wiphy, band, lo + 4) &&
			    wav500_chan_enabled(priv->wiphy, band, lo + 8) &&
			    wav500_chan_enabled(priv->wiphy, band, lo + 12))
				list[n++] = lo;
		}
		if (n) {
			ret = wav500_umi_calibrate_batch(priv, list, n, 2);
			if (ret)
				return ret;
		}
		priv->cal_done_mask |= BIT(2);
	}

	WRITE_ONCE(priv->calibrated, true);
	return 0;
}

int wav500_umi_set_bf_mode(struct wav500_priv *priv, u8 bf_mode)
{
	struct device *dev = &priv->pdev->dev;
	u8 req[4] = { bf_mode, 0, 0, 0 };
	u8 rsp[4] = { };
	int ret;

	ret = wav500_ipc_send_man_req(priv, WAV500_UMI_MAN_BF_MODE_CFG_REQ, 0,
				      req, sizeof(req), rsp, sizeof(rsp), 5000);
	if (ret) {
		dev_warn(dev, "UMI BF_MODE_CFG(0x%02x) failed: %d\n",
			 bf_mode, ret);
		return ret;
	}
	dev_info(dev, "UMI BF_MODE_CFG(0x%02x) cfm: ok\n", bf_mode);
	priv->bf_configured = true;
	return 0;
}

int wav500_umi_set_max_mpdu_len(struct wav500_priv *priv, u32 max_len)
{
	struct device *dev = &priv->pdev->dev;
	u8 req[4] = { };
	u8 rsp[4] = { };
	int ret;

	put_unaligned_le32(max_len, req);
	ret = wav500_ipc_send_man_req(priv, WAV500_UMI_MAN_SET_MAX_MPDU_LEN_REQ,
				      0, req, sizeof(req), rsp, sizeof(rsp),
				      5000);
	if (ret) {
		dev_warn(dev, "UMI SET_MAX_MPDU_LEN(%u) failed: %d\n",
			 max_len, ret);
		return ret;
	}
	dev_info(dev, "UMI SET_MAX_MPDU_LEN(%u) cfm: ok\n", max_len);
	return 0;
}

int wav500_umi_set_slow_probing_mask(struct wav500_priv *priv, u8 mask)
{
	struct device *dev = &priv->pdev->dev;
	u8 req[4] = { mask, 0, 0, 0 };
	u8 rsp[4] = { };
	int ret;

	ret = wav500_ipc_send_man_req(priv, WAV500_UMI_MAN_SLOW_PROBING_MASK_REQ,
				      0, req, 1, rsp, sizeof(rsp), 5000);
	if (ret) {
		dev_warn(dev, "UMI SLOW_PROBING_MASK(0x%02x) failed: %d\n",
			 mask, ret);
		return ret;
	}
	dev_info(dev, "UMI SLOW_PROBING_MASK(0x%02x) cfm: ok\n", mask);
	return 0;
}

int wav500_umi_set_radar_rssi_th(struct wav500_priv *priv, s32 rssi_dbm)
{
	struct device *dev = &priv->pdev->dev;
	u8 req[4] = { };
	u8 rsp[4] = { };
	int ret;

	if (!priv->is_5ghz)
		return 0;
	rssi_dbm = clamp(rssi_dbm, -128, 0);
	put_unaligned_le32((u32)rssi_dbm, req);
	ret = wav500_ipc_send_man_req(priv, WAV500_UMI_MAN_SET_RADAR_RSSI_TH_REQ,
				      0, req, sizeof(req), rsp, sizeof(rsp),
				      5000);
	if (ret) {
		dev_warn(dev, "UMI SET_RADAR_RSSI_TH(%d) failed: %d\n",
			 rssi_dbm, ret);
		return ret;
	}
	dev_info(dev, "UMI SET_RADAR_RSSI_TH(%d dBm) cfm: ok\n", rssi_dbm);
	return 0;
}

int wav500_umi_set_txop_config(struct wav500_priv *priv, u32 sta_id, u32 mode)
{
	struct device *dev = &priv->pdev->dev;
	u8 req[8] = { };
	u8 rsp[8] = { };
	int ret;

	if (sta_id > 255 || mode > WAV500_TXOP_MODE_DYNAMIC)
		return -EINVAL;
	put_unaligned_le32(sta_id, &req[0]);
	put_unaligned_le32(mode, &req[4]);
	ret = wav500_ipc_send_man_req(priv, WAV500_UMI_MAN_SET_TXOP_CONFIG_REQ,
				      0, req, sizeof(req), rsp, sizeof(rsp),
				      5000);
	if (ret) {
		dev_warn(dev, "UMI SET_TXOP_CONFIG(sta=%u mode=%u) failed: %d\n",
			 sta_id, mode, ret);
		return ret;
	}
	dev_info(dev, "UMI SET_TXOP_CONFIG(sta=%u mode=%u) cfm: ok\n",
		 sta_id, mode);
	priv->txop_configured = true;
	return 0;
}

int wav500_umi_apply_radio_tuning(struct wav500_priv *priv)
{
	int ret;

	if (priv->radio_tuned)
		return 0;

	ret = wav500_umi_set_max_mpdu_len(priv, WAV500_MAX_MPDU_LEN_DEFAULT);
	if (ret)
		return ret;
	ret = wav500_umi_set_slow_probing_mask(priv,
					       WAV500_SLOW_PROBING_MASK_DEFAULT);
	if (ret)
		return ret;
	if (priv->is_5ghz) {
		ret = wav500_umi_set_radar_rssi_th(priv,
						   WAV500_RADAR_RSSI_TH_DEFAULT);
		if (ret)
			return ret;
	}
	priv->radio_tuned = true;
	return 0;
}

int wav500_umi_set_chan(struct wav500_priv *priv, u32 freq, u8 width,
			u32 center_freq)
{
	struct device *dev = &priv->pdev->dev;
	struct ieee80211_channel *ch;
	/* Vendor UM_SET_CHAN_PARAMS (core_cfg_send_set_chan @ 0x060bb8): 32 bytes */
	u8 req[32] = { };
	u8 rsp[32] = { };
	int low_ch, pri_ch;
	u32 bw_half;
	int ret;

	if (!center_freq)
		center_freq = freq;

	bw_half = (width == 4) ? 40 : ((20U << (width & 0x1f)) >> 1);
	low_ch = ieee80211_frequency_to_channel((center_freq + 10) - bw_half);
	pri_ch = ieee80211_frequency_to_channel(freq);
	if (low_ch <= 0 || pri_ch < low_ch || ((pri_ch - low_ch) & 3)) {
		dev_err(dev, "UMI SET_CHAN invalid freq=%u cf1=%u w=%u (pri=%d low=%d)\n",
			freq, center_freq, width, pri_ch, low_ch);
		return -EINVAL;
	}

	req[0] = (u8)low_ch;
	req[2] = width;
	req[3] = (u8)((pri_ch - low_ch) >> 2);
	/* Vendor core_cfg_send_set_chan (0x060c4c): req[11] = u8RadarDetection */
	ch = priv->wiphy ? ieee80211_get_channel(priv->wiphy, freq) : NULL;
	if (!READ_ONCE(priv->scanning) && ch && (ch->flags & IEEE80211_CHAN_RADAR))
		req[11] = 1;
	req[14] = 1; /* chan switch type: normal */

	/* Bump chan_gen before sending SET_CHAN so any prior-channel radar
	 * indication is invalidated immediately and any new-channel radar
	 * arriving before the SET_CHAN CFM carries the new generation.
	 * If SET_CHAN is never sent (-EBUSY/-ENODEV/-EINVAL) or rejected by
	 * FW (rsp[10] != 0), restore prev_gen so a valid pending radar on the
	 * unchanged channel is not suppressed.
	 */
	{
		unsigned long iflags;
		u32 prev_gen, new_gen;

		spin_lock_irqsave(&priv->ind_lock, iflags);
		prev_gen = priv->chan_gen;
		new_gen = ++priv->chan_gen;
		spin_unlock_irqrestore(&priv->ind_lock, iflags);

		ret = wav500_ipc_send_man_req(priv, WAV500_UMI_MAN_SET_CHAN_REQ, 0,
					      req, sizeof(req), rsp, sizeof(rsp), 5000);
		if (ret) {
			if (ret == -EBUSY || ret == -ENODEV || ret == -EINVAL) {
				spin_lock_irqsave(&priv->ind_lock, iflags);
				if (priv->chan_gen == new_gen &&
				    !(priv->radar_pending &&
				      priv->radar_chan_gen == new_gen))
					priv->chan_gen = prev_gen;
				spin_unlock_irqrestore(&priv->ind_lock, iflags);
			}
			dev_err(dev, "UMI SET_CHAN(freq=%u ch=%d w=%u) failed: %d\n",
				freq, pri_ch, width, ret);
			return ret;
		}
		/* Vendor core_cfg_send_set_chan_by_msg (0x060a88): rsp[10] == u8Status */
		if (rsp[10]) {
			spin_lock_irqsave(&priv->ind_lock, iflags);
			if (priv->chan_gen == new_gen &&
			    !(priv->radar_pending &&
			      priv->radar_chan_gen == new_gen))
				priv->chan_gen = prev_gen;
			spin_unlock_irqrestore(&priv->ind_lock, iflags);
			dev_err(dev, "UMI SET_CHAN(freq=%u ch=%d low=%d w=%u) FW rejected: status=0x%02x (b1=%02x)\n",
				freq, pri_ch, low_ch, width, rsp[10], rsp[1]);
			return -EIO;
		}
	}

	{
		unsigned long iflags;

		spin_lock_irqsave(&priv->ind_lock, iflags);
		WRITE_ONCE(priv->cur_freq, freq);
		WRITE_ONCE(priv->cur_width, width);
		WRITE_ONCE(priv->cur_cf1, center_freq ?: freq);
		if (!READ_ONCE(priv->scanning))
			WRITE_ONCE(priv->scan_offchan, false);
		spin_unlock_irqrestore(&priv->ind_lock, iflags);
	}
	dev_info(dev, "UMI SET_CHAN(freq=%u ch=%d low=%d w=%u radar=%u) cfm: status=%02x %02x\n",
		 freq, pri_ch, low_ch, width, req[11], rsp[1], rsp[10]);
	return 0;
}

int wav500_umi_enable_radar(struct wav500_priv *priv, bool enable)
{
	struct device *dev = &priv->pdev->dev;
	u8 req[4] = { };
	u8 rsp[8] = { };
	int ret;

	req[0] = enable ? 1 : 0;
	ret = wav500_ipc_send_man_req(priv, WAV500_UMI_ENABLE_RADAR_IND_REQ, 0,
				      req, sizeof(req), rsp, sizeof(rsp), 5000);
	if (ret) {
		dev_err(dev, "UMI ENABLE_RADAR(%d) failed: %d\n", enable, ret);
		return ret;
	}
	WRITE_ONCE(priv->radar_enabled, enable);
	dev_info(dev, "UMI ENABLE_RADAR(%d) cfm: status=%02x %02x\n",
		 enable, rsp[0], rsp[1]);
	return 0;
}

int wav500_umi_activate_ap(struct wav500_priv *priv, u8 vap_id,
			   const u8 *bssid, const u8 *ssid, size_t ssid_len,
			   u16 beacon_int, u16 dtim_period)
{
	struct device *dev = &priv->pdev->dev;
	static const u8 basic_5g[] = { 0x0c, 0x18, 0x30 };       /* 6, 12, 24 Mbps */
	static const u8 basic_2g[] = { 0x02, 0x04, 0x0b, 0x16 }; /* 1, 2, 5.5, 11 Mbps */
	const u8 *rates = priv->is_5ghz ? basic_5g : basic_2g;
	size_t rlen = priv->is_5ghz ? sizeof(basic_5g) : sizeof(basic_2g);
	u16 bcn = beacon_int ? beacon_int : 100;
	u16 dtim = dtim_period ? dtim_period : 2;
	u8 req[64] = { };
	u8 rsp[64] = { };
	u16 st;
	int ret;

	memcpy(&req[0], bssid, ETH_ALEN);
	put_unaligned_le16(bcn, &req[6]);                           /* beacon_period */
	put_unaligned_le16(dtim, &req[8]);                          /* dtim_period */
	req[10] = vap_id;
	req[11] = 0; /* AP mode */
	/* 0x0c..0x2b: basic rates in 500kbps units (no 0x80 bit), 0x2c: count */
	memcpy(&req[12], rates, rlen);
	req[44] = (u8)rlen;

	ret = wav500_ipc_send_man_req(priv, WAV500_UMI_MAN_ACTIVATE_REQ, vap_id,
				      req, 63, rsp, 63, 5000);
	if (ret) {
		dev_err(dev, "UMI ACTIVATE_AP(vap=%u) failed: %d\n", vap_id, ret);
		return ret;
	}

	st = rsp[6] | ((u16)rsp[7] << 8);
	dev_info(dev, "UMI ACTIVATE_AP(vap=%u bssid=%pM rates=%zu dtim=%u) cfm: bcn_int=%u\n",
		 vap_id, bssid, rlen, dtim, st);
	if (vap_id < WAV500_MAX_VAPS && priv->vifs[vap_id]) {
		priv->vifs[vap_id]->vap_activated = true;
		priv->vifs[vap_id]->activated_bcn_int = bcn;
		priv->vifs[vap_id]->activated_dtim = dtim;
	}
	return 0;
}

int wav500_umi_set_bss(struct wav500_priv *priv, u8 vap_id)
{
	struct device *dev = &priv->pdev->dev;
	u8 req[0x38] = { };
	u8 rsp[0x38] = { };
	static const u8 basic_5g[] = { 0x0c, 0x18, 0x30 };
	static const u8 basic_2g[] = { 0x02, 0x04, 0x0b, 0x16 };
	int ret;

	req[0] = vap_id;
	req[1] = 0; /* protection_mode = none */
	req[2] = 1; /* short_slot = 1 */
	/* 0x03..0x22: basic rates in 500kbps units (no 0x80 bit), 0x23: count */
	if (priv->is_5ghz) {
		memcpy(&req[3], basic_5g, sizeof(basic_5g));
		req[0x23] = sizeof(basic_5g);
	} else {
		memcpy(&req[3], basic_2g, sizeof(basic_2g));
		req[0x23] = sizeof(basic_2g);
	}
	/* HT MCS 0..31 (4x4) */
	req[0x24] = 0xff;
	req[0x25] = 0xff;
	req[0x26] = 0xff;
	req[0x27] = 0xff;
	/* VHT MCS 0..9 on 4 streams */
	if (priv->is_5ghz) {
		req[0x2e] = 0xaa;
		req[0x2f] = 0xff;
	}
	req[0x37] = 1; /* short_preamble */

	wav500_umi_hexdump(priv, "SET_BSS", req, sizeof(req));

	ret = wav500_ipc_send_man_req(priv, WAV500_UMI_BSS_SET_BSS_REQ, vap_id,
				      req, sizeof(req), rsp, sizeof(rsp), 5000);
	if (ret) {
		dev_err(dev, "UMI SET_BSS(vap=%u) failed: %d\n", vap_id, ret);
		return ret;
	}
	dev_info(dev, "UMI SET_BSS(vap=%u) cfm: ok\n", vap_id);
	return 0;
}

int wav500_umi_set_tpc_config(struct wav500_priv *priv, int max_pwr_dbm)
{
	struct device *dev = &priv->pdev->dev;
	u8 req[0x18] = { };
	u8 rsp[0x18] = { };
	u16 lim;
	int i, ret;

	max_pwr_dbm = clamp(max_pwr_dbm, 1, 23);
	lim = (u16)(max_pwr_dbm * 8);

	/* 10 power limit entries in 1/8 dBm (e.g. 160 = 20 dBm, 184 = 23 dBm) */
	for (i = 0; i < 10; i++)
		put_unaligned_le16(lim, &req[i * 2]);
	req[20] = 0;    /* gen5b (0x0810) */
	req[21] = 0;    /* closed-loop TPC ON (vendor PDB 0x0e = 0: Open loop Off) */
	req[22] = 0xff;

	ret = wav500_ipc_send_man_req(priv, WAV500_UMI_MAN_SET_TPC_CFG_REQ, 0,
				      req, sizeof(req), rsp, sizeof(rsp), 5000);
	if (ret) {
		if (ret != -ENODATA)
			dev_err(dev, "UMI SET_TPC_CFG (0x044f) failed: %d\n", ret);
		return ret;
	}
	WRITE_ONCE(priv->cur_txpower_dbm, max_pwr_dbm);
	dev_info(dev, "UMI SET_TPC_CFG (0x044f, %ddBm) cfm: ok\n", max_pwr_dbm);
	return 0;
}

int wav500_umi_set_antennas(struct wav500_priv *priv, u8 tx_mask, u8 rx_mask)
{
	struct device *dev = &priv->pdev->dev;
	u8 req[4] = { tx_mask, rx_mask, 0, 0 };
	u8 rsp[4] = { };
	int ret;

	ret = wav500_ipc_send_man_req(priv, WAV500_UMI_MAN_SET_ANTENNAS_REQ, 0,
				      req, sizeof(req), rsp, sizeof(rsp), 5000);
	if (ret) {
		dev_warn(dev, "UMI SET_ANTENNAS(0x%02x/0x%02x) failed: %d\n",
			 tx_mask, rx_mask, ret);
		return ret;
	}
	priv->cur_tx_ant = tx_mask;
	priv->cur_rx_ant = rx_mask;
	dev_dbg(dev, "UMI SET_ANTENNAS(tx=0x%02x rx=0x%02x) cfm: st=%u\n",
		tx_mask, rx_mask, rsp[2]);
	return 0;
}

int wav500_umi_get_temperature(struct wav500_priv *priv, s32 temps[3])
{
	__le32 req[4] = { 0, 0, 0, 0 };
	__le32 rsp[4] = { 0, 0, 0, 0 };
	int ret;

	/* WAV500 FW requires radio_on (SET_RADIO_MODE=1 + CALIBRATE) AND an
	 * active tuned channel (cur_freq != 0, vendor PARAM_DB_CORE_CHANNEL != 0)
	 * before UMI 0x042c; querying between CALIBRATE and first SET_CHAN
	 * triggers MAC_FATAL (GroupID=29 FileID=23 Line=1435).
	 */
	if (!READ_ONCE(priv->fw_ready) || !READ_ONCE(priv->radio_on) ||
	    !READ_ONCE(priv->calibrated) || !READ_ONCE(priv->cur_freq) ||
	    READ_ONCE(priv->scanning))
		return -ENODATA;

	ret = wav500_ipc_send_man_req(priv, WAV500_UMI_MAN_GET_TEMPERATURE_REQ,
				      0, req, sizeof(req), rsp, sizeof(rsp),
				      5000);
	if (ret || !priv->fw_ready)
		return ret ? ret : -ENODATA;

	temps[0] = (s32)le32_to_cpu(rsp[0]);
	temps[1] = (s32)le32_to_cpu(rsp[1]);
	temps[2] = (s32)le32_to_cpu(rsp[2]);
	return 0;
}

int wav500_umi_set_tx_power_offset(struct wav500_priv *priv, u8 offset)
{
	struct device *dev = &priv->pdev->dev;
	u8 req[4] = { offset, 0, 0, 0 };
	u8 rsp[4] = { };
	int ret;

	ret = wav500_ipc_send_man_req(priv, WAV500_UMI_MAN_SET_TX_PWR_LIM, 0,
				      req, sizeof(req), rsp, sizeof(rsp), 5000);
	if (ret) {
		dev_warn(dev, "UMI SET_TX_PWR_LIM(%u) failed: %d\n", offset, ret);
		return ret;
	}
	dev_info(dev, "UMI SET_TX_PWR_LIM(offset=%u) cfm: ok\n", offset);
	return 0;
}

int wav500_umi_set_tpc_gen5(struct wav500_priv *priv, u8 target_ch)
{
	struct device *dev = &priv->pdev->dev;
	u8 req[0x94];
	u8 rsp[0x94];
	int ant, bw, i, ret, last_slots = 0;

	if (!priv->tpc_count || !priv->tpc_struct_size) {
		dev_err(dev, "UMI SET_TPC(ch=%u) refused: Gen5 TPC calibration unavailable\n",
			target_ch);
		return -EINVAL;
	}

	for (ant = 0; ant < 4; ant++) {
		int slot = 0;

		memset(req, 0, sizeof(req));
		memset(rsp, 0, sizeof(rsp));
		req[0] = (u8)ant;
		req[1] = priv->tpc_struct_size;

		for (bw = 0; bw < 3; bw++) {
			int lo = -1, hi = -1;

			for (i = 0; i < priv->tpc_count; i++) {
				u8 c;

				if (priv->tpc_entries[i].ant != ant ||
				    priv->tpc_entries[i].bw != bw)
					continue;
				c = priv->tpc_entries[i].chan;
				if (c <= target_ch) {
					if (lo < 0 || c > priv->tpc_entries[lo].chan)
						lo = i;
				}
				if (c >= target_ch) {
					if (hi < 0 || c < priv->tpc_entries[hi].chan)
						hi = i;
				}
			}
			if (lo >= 0 && slot < 6) {
				u8 *dst = &req[4 + slot * 24];

				dst[0] = priv->tpc_entries[lo].chan;
				memcpy(&dst[1], priv->tpc_entries[lo].raw,
				       priv->tpc_struct_size);
				slot++;
			}
			if (hi >= 0 && hi != lo && slot < 6) {
				u8 *dst = &req[4 + slot * 24];

				dst[0] = priv->tpc_entries[hi].chan;
				memcpy(&dst[1], priv->tpc_entries[hi].raw,
				       priv->tpc_struct_size);
				slot++;
			}
		}
		last_slots = slot;

		ret = wav500_ipc_send_man_req(priv, WAV500_UMI_MAN_SET_TPC_REQ, 0,
					      req, sizeof(req), rsp, sizeof(rsp), 5000);
		if (ret) {
			dev_err(dev, "UMI SET_TPC_GEN5(ant=%d) failed: %d\n", ant, ret);
			return ret;
		}
	}
	dev_info(dev, "UMI SET_TPC_GEN5(ch=%u ss=%u slots=%d ant=0..3) cfm: ok\n",
		 target_ch, priv->tpc_struct_size, last_slots);
	return 0;
}

int wav500_umi_set_tpc_default(struct wav500_priv *priv)
{
	struct device *dev = &priv->pdev->dev;
	u8 req[0x94];
	u8 rsp[0x94];
	int ant, ret;

	for (ant = 0; ant < 4; ant++) {
		memset(req, 0, sizeof(req));
		memset(rsp, 0, sizeof(rsp));
		req[0] = (u8)ant;
		req[1] = 0x18; /* TPC frequency / valid flag */
		/* Moderate safe bring-up max power (120 = 15.0 dBm in 1/8 dBm units) */
		req[4] = 120;
		req[5] = 120;
		req[6] = 120;
		req[7] = 120;
		ret = wav500_ipc_send_man_req(priv, WAV500_UMI_MAN_SET_TPC_REQ, 0,
					      req, sizeof(req), rsp, sizeof(rsp), 5000);
		if (ret) {
			dev_warn(dev, "UMI SET_TPC(ant=%d) failed: %d\n", ant, ret);
			return ret;
		}
	}
	dev_info(dev, "UMI SET_TPC(ant=0..3) cfm: ok\n");
	return 0;
}

int wav500_umi_set_beacon(struct wav500_priv *priv, u8 vap_id,
			  const u8 *head, size_t head_len,
			  const u8 *tail, size_t tail_len)
{
	struct device *dev = &priv->pdev->dev;
	struct wav500_vif *vif;
	size_t prev_total = 0;
	u8 req[16] = { };
	u8 rsp[16] = { };
	int ret;

	if (!head || !head_len || head_len > 1024 || tail_len > 1024 - head_len ||
	    vap_id >= WAV500_MAX_VAPS)
		return -EINVAL;

	vif = priv->vifs[vap_id];
	if (!vif)
		return -ENODEV;

	if (!vif->beacon_buf) {
		vif->beacon_alloc_len = 1024;
		vif->beacon_buf = dma_alloc_coherent(dev, vif->beacon_alloc_len,
						     &vif->beacon_dma, GFP_KERNEL);
		if (!vif->beacon_buf)
			return -ENOMEM;
	}
	if (!vif->beacon_backup) {
		vif->beacon_backup = kzalloc(vif->beacon_alloc_len, GFP_KERNEL);
		if (!vif->beacon_backup)
			return -ENOMEM;
	}

	if (vif->beacon_set) {
		/*
		 * Snapshot the last FW-accepted beacon into the pre-allocated
		 * backup buffer before staging new bytes in DMA memory so
		 * post-CSA/change_beacon calls cannot fail with -ENOMEM and
		 * rejected updates never corrupt partial change_beacon reads.
		 */
		prev_total = vif->beacon_head_len + vif->beacon_tail_len;
		if (prev_total && prev_total <= vif->beacon_alloc_len)
			memcpy(vif->beacon_backup, vif->beacon_buf, prev_total);
		else
			prev_total = 0;
	}

	memcpy(vif->beacon_buf, head, head_len);
	if (tail && tail_len)
		memcpy((u8 *)vif->beacon_buf + head_len, tail, tail_len);
	wmb();

	{
		size_t after_tim1 = 0, after_tim2 = 0, after_tim3 = 0;
		const u8 *p = tail;
		const u8 *end = tail ? tail + tail_len : NULL;

		while (p && p + 2 <= end) {
			u8 eid = p[0];
			size_t elen = (size_t)p[1] + 2;

			if (p + elen > end)
				break;
			switch (eid) {
			case 7: case 8: case 9: case 32:
				after_tim1 += elen;
				break;
			case 35: case 40: case 41: case 42: case 48: case 50:
				after_tim2 += elen;
				break;
			default:
				after_tim3 += elen;
				break;
			}
			p += elen;
		}
		put_unaligned_le32((u32)vif->beacon_dma, &req[0]);
		put_unaligned_le16((u16)head_len, &req[4]);
		put_unaligned_le16((u16)after_tim1, &req[6]);
		put_unaligned_le16((u16)after_tim2, &req[8]);
		put_unaligned_le16((u16)after_tim3, &req[10]);
	}
	req[12] = vap_id;
	req[13] = 0;
	req[14] = 0;

	ret = wav500_ipc_send_man_req(priv, WAV500_UMI_MAN_SET_BEACON_REQ, vap_id,
				      req, sizeof(req), rsp, sizeof(rsp), 5000);
	if (ret || rsp[13]) {
		if (ret)
			dev_err(dev, "UMI SET_BEACON(vap=%u) failed: %d\n", vap_id, ret);
		else
			dev_err(dev, "UMI SET_BEACON(vap=%u) rejected by FW: status=%u\n",
				vap_id, rsp[13]);
		if (prev_total) {
			memcpy(vif->beacon_buf, vif->beacon_backup, prev_total);
			wmb();
		}
		return ret ? ret : -EIO;
	}

	dev_dbg(dev, "UMI SET_BEACON(vap=%u dma=%pad len=%zu+%zu) cfm: status=%u\n",
		vap_id, &vif->beacon_dma, head_len, tail_len, rsp[13]);
	vif->beacon_head_len = head_len;
	vif->beacon_tail_len = tail_len;
	vif->beacon_set = true;
	return 0;
}

static void wav500_check_inbound_dma(struct wav500_priv *priv)
{
	struct device *dev = &priv->pdev->dev;
	dma_addr_t dma;
	u32 *buf;
	u8 req[8] = { };
	u8 rsp[8] = { };
	int ret;

	buf = dma_alloc_coherent(dev, 4096, &dma, GFP_KERNEL);
	if (!buf)
		return;
	buf[0] = 0xdeadbeef;
	buf[1] = 0xcafebabe;
	buf[2] = 0x12345678;
	buf[3] = 0x87654321;
	wmb();

	put_unaligned_le32((u32)dma, &req[0]);
	put_unaligned_le16(256, &req[4]);
	req[6] = 0;

	ret = wav500_ipc_send_man_req(priv, WAV500_UMI_MAN_GET_STATS_TBL, 0,
				      req, 7, rsp, 7, 5000);
	rmb();
	dev_info(dev,
		 "INBOUND DMA TEST (0x042e dma=%pad ret=%d st=%u): buf[0..3]=%08x %08x %08x %08x\n",
		 &dma, ret, rsp[6], buf[0], buf[1], buf[2], buf[3]);
	dma_free_coherent(dev, 4096, buf, dma);
}

int wav500_umi_set_wmm_default(struct wav500_priv *priv, u8 vap_id)
{
	struct device *dev = &priv->pdev->dev;
	/* 0x22 bytes: [0..1] reserved/vap, then 4 x 8B AC records (BE, BK, VI, VO) */
	static const u8 ac_cwmin[4] = { 4, 4, 3, 2 };
	static const u8 ac_cwmax[4] = { 6, 10, 4, 3 };
	static const u8 ac_aifs[4]  = { 3, 7, 1, 1 };
	static const u16 ac_txop[4] = { 0, 0, 94, 47 };
	u8 req[0x22] = { };
	u8 rsp[0x22] = { };
	int i, ret;

	/* Vendor UMI_SET_WMM_PARAMETERS_REQ (0x040a):
	 * Verified end-to-end against Blue Cave hostapd-2.6 (ap_config.c /
	 * driver_nl80211.c) -> Linux 3.10 nl80211.c:parse_txq_params() ->
	 * mtlk.ko (05.04.00.131) _set_txq_params (0x052398..0x0523f8) ->
	 * core_cfg_wmm_param_set_by_params (0x0603d0..0x060438):
	 * byte 0 = vapId, byte 1 = reserved, followed by 4 x 8-byte AC records
	 * (AC 0=BE, 1=BK, 2=VI, 3=VO):
	 *   [0..1] le16 u16CWmin     (2^ecwmin - 1: 15,   15,  7,  3)
	 *   [2..3] le16 u16CWmax     (2^ecwmax - 1: 63, 1023, 15,  7)
	 *   [4..5] le16 u16TXOPLimit (32us units:    0,    0, 94, 47)
	 *   [6]    u8   u8AIFSN      (               3,    7,  1,  1)
	 *   [7]    u8   u8ACM        (               0,    0,  0,  0)
	 * Programming WMM on a VAP also activates its traffic path in FW, which
	 * is required for STOP_VAP_TRAFFIC(vap_id) on secondary VAPs (vap >= 1).
	 */
	req[0] = vap_id;
	for (i = 0; i < 4; i++) {
		u8 *p = &req[2 + i * 8];

		put_unaligned_le16((1U << ac_cwmin[i]) - 1, &p[0]);
		put_unaligned_le16((1U << ac_cwmax[i]) - 1, &p[2]);
		put_unaligned_le16(ac_txop[i], &p[4]);
		p[6] = ac_aifs[i];
		p[7] = 0;
	}
	ret = wav500_ipc_send_man_req(priv, WAV500_UMI_MAN_SET_WMM_REQ, vap_id,
				      req, sizeof(req), rsp, sizeof(rsp), 5000);
	if (ret) {
		dev_warn(dev, "UMI SET_WMM (0x040a, vap=%u) failed: %d\n",
			 vap_id, ret);
	} else {
		if (vap_id < WAV500_MAX_VAPS && priv->vifs[vap_id])
			priv->vifs[vap_id]->wmm_set = true;
		dev_info(dev, "UMI SET_WMM (0x040a, vap=%u) cfm: ok\n", vap_id);
	}
	return ret;
}

static void wav500_check_beacon_stats(struct wav500_priv *priv)
{
	struct device *dev = &priv->pdev->dev;
	u16 sz = priv->chi.stats_data_size;
	size_t alloc_sz;
	dma_addr_t dma;
	u32 *buf, *snap;
	u8 req[8] = { };
	u8 rsp[8] = { };
	int i, diffs = 0, ret;

	if (sz < 4 || sz > 32768 || (sz & 3)) {
		if (sz)
			dev_warn(dev, "ignoring unexpected stats_data_size=%u\n", sz);
		return;
	}
	alloc_sz = ALIGN(sz, PAGE_SIZE);
	buf = dma_alloc_coherent(dev, alloc_sz, &dma, GFP_KERNEL);
	snap = kmalloc(sz, GFP_KERNEL);
	if (!buf || !snap) {
		kfree(snap);
		if (buf)
			dma_free_coherent(dev, alloc_sz, buf, dma);
		return;
	}
	memset(buf, 0, sz);
	wmb();

	put_unaligned_le32((u32)dma, &req[0]);
	put_unaligned_le16(sz, &req[4]);
	req[6] = 0;
	ret = wav500_ipc_send_man_req(priv, WAV500_UMI_MAN_GET_STATS_DATA, 0,
				      req, 7, rsp, 7, 5000);
	rmb();
	memcpy(snap, buf, sz);

	msleep(600);

	req[6] = 0;
	ret = wav500_ipc_send_man_req(priv, WAV500_UMI_MAN_GET_STATS_DATA, 0,
				      req, 7, rsp, 7, 5000);
	rmb();
	for (i = 0; i < sz / 4 && diffs < 16; i++) {
		u32 v0 = le32_to_cpu((__le32)snap[i]);
		u32 v1 = le32_to_cpu((__le32)buf[i]);

		if (v0 != v1) {
			dev_info(dev, "STATS_DELTA off=0x%04x: %u -> %u (+%u)\n",
				 i * 4, v0, v1, v1 - v0);
			diffs++;
		}
	}
	if (!diffs)
		dev_info(dev, "STATS_DELTA: no counters changed in 600ms (sz=%u ret=%d st=%u)\n",
			 sz, ret, rsp[6]);

	/* Also fetch 0x042e stats schema table to dump live 1-byte RF/TX-power fields */
	if (priv->chi.stats_table_size && priv->chi.stats_table_size <= 4096) {
		dma_addr_t tdma;
		u8 *tbuf = dma_alloc_coherent(dev, 4096, &tdma, GFP_KERNEL);

		if (tbuf) {
			u8 treq[8] = { }, trsp[8] = { };
			u8 *db = (u8 *)buf;
			int nent = priv->chi.stats_table_size / 8;
			int printed = 0;

			memset(tbuf, 0, priv->chi.stats_table_size);
			wmb();
			put_unaligned_le32((u32)tdma, &treq[0]);
			put_unaligned_le16(priv->chi.stats_table_size, &treq[4]);
			if (!wav500_ipc_send_man_req(priv, WAV500_UMI_MAN_GET_STATS_TBL, 0,
						     treq, 7, trsp, 7, 5000)) {
				rmb();
				for (i = 0; i < nent && printed < 20; i++) {
					u16 w0 = get_unaligned_le16(&tbuf[i * 8]);
					u16 off = get_unaligned_le16(&tbuf[i * 8 + 4]);
					u8 cnt = tbuf[i * 8 + 6];
					u8 usz = (w0 & 0x7fff) >> 12;
					u8 typ = (w0 & 0x0fff) >> 8;

					if (usz == 1 && off + 4 <= sz &&
					    (cnt == 4 || cnt == 1 || cnt == 0)) {
						dev_info(dev,
							 "RF_STAT[%d] typ=%u cnt=%u off=0x%04x: %02x %02x %02x %02x\n",
							 i, typ, cnt, off,
							 db[off], db[off + 1],
							 db[off + 2], db[off + 3]);
						printed++;
					}
				}
			}
			dma_free_coherent(dev, 4096, tbuf, tdma);
		}
	}

	kfree(snap);
	dma_free_coherent(dev, alloc_sz, buf, dma);
}

int wav500_start_test_ap(struct wav500_priv *priv, int mode)
{
	struct device *dev = &priv->pdev->dev;
	const char *ssid = priv->is_5ghz ? "OpenWrt-BlueCave-5G" : "OpenWrt-BlueCave-2G";
	size_t slen = strlen(ssid);
	u32 freq = priv->is_5ghz ? 5180 : 2437;
	u8 ch = priv->is_5ghz ? 36 : 6;
	u8 bcn[128] = { };
	size_t pos = 0;
	bool added_vap = false;
	bool activated_vap = false;
	bool turned_radio_on = false;
	int v, ret;

	if (!priv->fw_ready)
		return -ENODEV;

	/*
	 * test_ap is a cold bring-up helper that runs HDK_CONFIG + RADIO_MODE +
	 * CALIBRATE. Re-entering it once the firmware has already been
	 * pre-activated/calibrated or while any AP/scan/CAC/CSA is active
	 * trips MAC_FATAL (CALIBRATE failed: -5) and permanently wedges the
	 * radio until reboot.
	 */
	if (priv->pre_activated || priv->hdk_configured || priv->calibrated ||
	    priv->radio_on || priv->scanning || priv->cac_active ||
	    priv->csa_active || wav500_any_ap_started(priv)) {
		dev_warn(dev,
			 "test_ap: refusing re-entry (pre=%d hdk=%d cal=%d radio=%d scan=%d cac=%d csa=%d)\n",
			 priv->pre_activated, priv->hdk_configured,
			 priv->calibrated, priv->radio_on, priv->scanning,
			 priv->cac_active, priv->csa_active);
		return -EBUSY;
	}
	for (v = 0; v < WAV500_MAX_VAPS; v++) {
		if (priv->vifs[v] &&
		    (priv->vifs[v]->vap_added || priv->vifs[v]->vap_activated)) {
			dev_warn(dev, "test_ap: refusing while vap%d is already active\n", v);
			return -EBUSY;
		}
	}
	if (!priv->vifs[0])
		return -ENODEV;

	wav500_coc_stop(priv);
	wav500_check_inbound_dma(priv);

	ret = wav500_umi_pre_activate(priv);
	if (ret)
		return ret;

	if (mode == 0)
		ret = wav500_umi_hdk_config(priv, 1, 0, 0);
	else if (mode == 1)
		ret = wav500_umi_hdk_config(priv, 0, WAV500_OFFLINE_CAL_MASK,
					    WAV500_ONLINE_CAL_MASK);
	else
		ret = wav500_umi_hdk_config(priv, 0, 0, 0);
	if (ret)
		return ret;

	ret = wav500_umi_vap_db_op(priv, 0, true);
	if (ret)
		return ret;
	added_vap = true;
	ret = wav500_umi_activate_ap(priv, 0, priv->mac_addr, ssid, slen, 100, 2);
	if (ret)
		goto err_rollback;
	activated_vap = true;

	ret = wav500_umi_set_radio_mode(priv, true);
	if (ret)
		goto err_rollback;
	turned_radio_on = true;
	msleep(200);

	if (mode == 1) {
		u32 *cb;
		size_t nz = 0, j;

		ret = wav500_umi_calibrate_all(priv);
		if (ret)
			goto err_rollback;
		rmb();
		cb = priv->cal_buf;
		if (cb) {
			for (j = 0; j < priv->cal_alloc_len / 4; j++)
				if (cb[j])
					nz++;
			dev_info(dev, "cal_buf: nonzero_words=%zu/%zu\n",
				 nz, priv->cal_alloc_len / 4);
		}
	} else {
		ret = wav500_umi_calibrate(priv, ch, 0);
		if (ret)
			goto err_rollback;
		WRITE_ONCE(priv->calibrated, true);
	}

	WRITE_ONCE(priv->radio_on, true);
	wav500_umi_set_antennas(priv, 0x0f, 0x0f);
	ret = wav500_umi_set_bf_mode(priv, WAV500_BF_MODE_AUTO);
	if (ret)
		goto err_rollback;
	ret = wav500_umi_apply_radio_tuning(priv);
	if (ret)
		goto err_rollback;
	if (priv->tx_power_offset)
		wav500_umi_set_tx_power_offset(priv, priv->tx_power_offset);
	wav500_umi_set_tpc_config(priv, 20);
	wav500_umi_set_tpc_gen5(priv, ch);

	ret = wav500_umi_set_chan(priv, freq, 0, freq);
	if (ret)
		goto err_rollback;

	priv->op_freq = freq;
	priv->op_width = 0;
	priv->op_cf1 = freq;

	/* Minimal 802.11 Beacon frame header (24B MAC + 12B fixed) */
	bcn[0] = 0x80; bcn[1] = 0x00;			/* Frame Control: Beacon */
	memset(&bcn[4], 0xff, 6);			/* DA: Broadcast */
	memcpy(&bcn[10], priv->mac_addr, ETH_ALEN);	/* SA */
	memcpy(&bcn[16], priv->mac_addr, ETH_ALEN);	/* BSSID */
	/* Fixed fields: timestamp(8B=0), beacon_int(100 TU), cap(ESS) */
	bcn[32] = 100; bcn[33] = 0;
	bcn[34] = 0x01; bcn[35] = 0x04;			/* ESS | Short Slot */
	pos = 36;

	/* SSID IE */
	bcn[pos++] = 0;
	bcn[pos++] = slen;
	memcpy(&bcn[pos], ssid, slen);
	pos += slen;

	/* Supported Rates IE */
	bcn[pos++] = 1;
	if (priv->is_5ghz) {
		static const u8 rates_5g[] = { 0x8c, 0x12, 0x98, 0x24, 0xb0, 0x48, 0x60, 0x6c };

		bcn[pos++] = sizeof(rates_5g);
		memcpy(&bcn[pos], rates_5g, sizeof(rates_5g));
		pos += sizeof(rates_5g);
	} else {
		static const u8 rates_2g[] = { 0x82, 0x84, 0x8b, 0x96, 0x0c, 0x12, 0x18, 0x24 };

		bcn[pos++] = sizeof(rates_2g);
		memcpy(&bcn[pos], rates_2g, sizeof(rates_2g));
		pos += sizeof(rates_2g);
	}

	/* DS Parameter Set IE (Channel) */
	bcn[pos++] = 3;
	bcn[pos++] = 1;
	bcn[pos++] = ch;

	{
		/* Tail IEs after TIM: ERP (2.4G) + WMM Parameter Element */
		static const u8 wmm_ie[] = {
			0xdd, 0x18, 0x00, 0x50, 0xf2, 0x02, 0x01, 0x01,
			0x80, 0x00,
			0x03, 0xa4, 0x00, 0x00,
			0x27, 0xa4, 0x00, 0x00,
			0x42, 0x43, 0x5e, 0x00,
			0x62, 0x32, 0x2f, 0x00,
		};
		u8 tail[40] = { };
		size_t tpos = 0;

		if (!priv->is_5ghz) {
			/* ERP Information IE (id=42, len=1, val=0) */
			tail[tpos++] = 42;
			tail[tpos++] = 1;
			tail[tpos++] = 0x00;
		}
		memcpy(&tail[tpos], wmm_ie, sizeof(wmm_ie));
		tpos += sizeof(wmm_ie);

		ret = wav500_umi_set_beacon(priv, 0, bcn, pos, tail, tpos);
	}
	if (ret)
		goto err_rollback;

	ret = wav500_umi_set_wmm_default(priv, 0);
	if (ret)
		goto err_rollback;

	ret = wav500_umi_set_bss(priv, 0);
	if (ret)
		goto err_rollback;

	{
		unsigned long iflags;

		spin_lock_irqsave(&priv->ind_lock, iflags);
		if (!priv->fw_ready || priv->removing) {
			spin_unlock_irqrestore(&priv->ind_lock, iflags);
			ret = -EIO;
			goto err_rollback;
		}
		WRITE_ONCE(priv->test_ap_active, true);
		spin_unlock_irqrestore(&priv->ind_lock, iflags);
	}
	wav500_dma_enable_irqs(priv);
	wav500_check_beacon_stats(priv);
	return 0;

err_rollback:
	{
		int rm_ret = 0, db_ret = 0;

		if (activated_vap) {
			if (priv->fw_ready) {
				if (priv->vifs[0] && priv->vifs[0]->beacon_set &&
				    priv->vifs[0]->wmm_set)
					wav500_umi_stop_vap_traffic(priv, 0);
				if (priv->fw_ready)
					rm_ret = wav500_umi_remove_vap(priv, 0);
			}
			if (priv->vifs[0] && (!priv->fw_ready || rm_ret == 0)) {
				priv->vifs[0]->vap_activated = false;
				priv->vifs[0]->beacon_set = false;
				priv->vifs[0]->wmm_set = false;
			}
		}
		if (added_vap && (!activated_vap || !priv->fw_ready || rm_ret == 0)) {
			if (priv->fw_ready)
				db_ret = wav500_umi_vap_db_op(priv, 0, false);
			if (priv->vifs[0] && (!priv->fw_ready || db_ret == 0))
				priv->vifs[0]->vap_added = false;
		}
	}
	if (turned_radio_on) {
		WRITE_ONCE(priv->radio_on, false);
		if (priv->fw_ready)
			wav500_umi_set_radio_mode(priv, false);
	}
	return ret;
}

int wav500_umi_request_sid(struct wav500_priv *priv, const u8 *mac, u16 *sid_out)
{
	struct device *dev = &priv->pdev->dev;
	u8 req[12] = { };
	u8 rsp[12] = { };
	int ret;

	memcpy(&req[0], mac, ETH_ALEN);
	ret = wav500_ipc_send_man_req(priv, WAV500_UMI_MAN_REQUEST_SID_REQ, 0,
				      req, sizeof(req), rsp, sizeof(rsp), 5000);
	if (ret)
		return ret;
	if (rsp[8]) {
		dev_err(dev, "UMI REQUEST_SID(%pM) status=%u\n", mac, rsp[8]);
		return -EIO;
	}
	*sid_out = get_unaligned_le16(&rsp[6]);
	dev_info(dev, "UMI REQUEST_SID(%pM) -> sid=%u\n", mac, *sid_out);
	return 0;
}

int wav500_umi_remove_sid(struct wav500_priv *priv, u16 sid)
{
	u8 req[4] = { };
	u8 rsp[4] = { };
	int ret;

	put_unaligned_le16(sid, &req[0]);
	ret = wav500_ipc_send_man_req(priv, WAV500_UMI_MAN_REMOVE_SID_REQ, 0,
				      req, sizeof(req), rsp, sizeof(rsp), 5000);
	if (ret)
		return ret;
	return rsp[2] ? -EIO : 0;
}

/* The upper-FW requires per-SID traffic to be quiesced (CSM state machine)
 * before the station can be removed; removing without it trips a
 * MAC_FATAL (GroupID=10 ChannelSwitchManager, "illegal event").
 */
int wav500_umi_stop_sid(struct wav500_priv *priv, u16 sid)
{
	u8 req[4] = { };
	u8 rsp[4] = { };
	int ret;

	put_unaligned_le16(sid, &req[0]);
	ret = wav500_ipc_send_man_req(priv, WAV500_UMI_MAN_STOP_TRAFFIC_REQ, 0,
				      req, sizeof(req), rsp, sizeof(rsp), 5000);
	if (ret)
		return ret;
	return rsp[2] ? -EIO : 0;
}

int wav500_umi_add_sta(struct wav500_priv *priv, u8 vap_id, u16 sid,
		       const u8 *mac, struct station_parameters *params)
{
	struct device *dev = &priv->pdev->dev;
	u8 req[0x54] = { };
	u8 rsp[0x54] = { };
	/* bit 1 = WME, bit 2 = Authorized (bit 0 is WDS, must be 0!).
	 * Live testing on Blue Cave FW_5.4.0_r18291 proved that clearing bit 2
	 * or sending UM_MAN_SET_802_1X_FILTER_REQ (0x0446, open=0) causes the
	 * FW to drop incoming 4-way handshake EAPOL M2 frames (RX=0) without
	 * vendor mtlk.ko's full 802.1X MIB/BSS_RX pipeline. Keep FW bit 2 set
	 * and strictly enforce pre-auth fail-closed TX/RX port control in host
	 * wav500_dma.c via hardware (hw_vap_id, hw_sid) lookup + sta->authorized.
	 */
	u8 flags = 0x06;
	int ret;

	if (params && (params->sta_flags_set & BIT(NL80211_STA_FLAG_MFP)))
		flags |= 0x08; /* bit 3 = MFP */

	put_unaligned_le16(sid, &req[0]);
	req[2] = vap_id;
	/* Vendor UMI_STA_ADD byte layout (from _mtlk_core_ap_add_sta_req):
	 *   byte4 = u8ListenInterval, byte5 = u8BSS_Coex_20/40,
	 *   byte6 = u8UAPSD_Queues,   byte7 = u8Max_SP.
	 * These drive the firmware's power-save buffering/TIM for this STA.
	 * Leaving ListenInterval at 0 (we previously mislabelled byte4 as
	 * "band") starves a power-save client's downlink unicast: the FW
	 * never delivers the buffered DHCP ACK/OFFER to the sleeping phone,
	 * so it retransmits and is aged out ~18s later. Populate the listen
	 * interval from the association request (hostapd fills
	 * params->listen_interval); keep U-APSD off (UAPSD_Queues=Max_SP=0).
	 */
	if (params && params->listen_interval > 0)
		req[4] = (u8)min_t(int, params->listen_interval, 0xff);
	req[5] = 0; /* BSS_Coex_20/40 */
	req[6] = 0; /* UAPSD_Queues (U-APSD disabled) */
	req[7] = 0; /* Max_SP */
	if (params && params->aid)
		put_unaligned_le16(params->aid, &req[8]);
	else
		put_unaligned_le16(sid + 1, &req[8]);

	memcpy(&req[10], mac, ETH_ALEN);

	/* Supported rates (strip 0x80 basic bit) */
	if (params && params->link_sta_params.supported_rates &&
	    params->link_sta_params.supported_rates_len) {
		size_t n = min_t(size_t, params->link_sta_params.supported_rates_len, 32);
		size_t i;

		for (i = 0; i < n; i++)
			req[16 + i] = params->link_sta_params.supported_rates[i] & 0x7f;
		req[0x3d] = (u8)n;
	} else if (priv->is_5ghz) {
		static const u8 r5[] = { 12, 18, 24, 36, 48, 72, 96, 108 };

		memcpy(&req[16], r5, sizeof(r5));
		req[0x3d] = sizeof(r5);
	} else {
		static const u8 r2[] = { 2, 4, 11, 22, 12, 18, 24, 36, 48, 72, 96, 108 };

		memcpy(&req[16], r2, sizeof(r2));
		req[0x3d] = sizeof(r2);
	}

	if (params && params->link_sta_params.ht_capa) {
		const struct ieee80211_ht_cap *ht = params->link_sta_params.ht_capa;

		flags |= 0x10; /* bit 4 = HT */
		/* HT_Cap_Info u16 at byte48. The FW reads this message
		 * little-endian, and the vendor builder stores the value
		 * LSB-first (byte48 = cap & 0xff, byte49 = cap >> 8). ht->cap_info
		 * is __le16 on the wire, so reproducing the wire bytes with
		 * put_unaligned_le16 matches the vendor byte order.
		 *
		 * A/B NOTE: a prior commit switched these cap_info fields to
		 * put_unaligned_be16/be32, which byte-swaps them against the
		 * little-endian FW. VHT80 unicast regressed from ~26 MB/s to ~0
		 * right after that commit, so this revert restores the working
		 * little-endian layout. (On-wire bytes are now confirmed via the
		 * gated umi_hexdump_debug dump below.)
		 */
		put_unaligned_le16(le16_to_cpu(ht->cap_info), &req[0x30]);
		req[0x32] = ht->ampdu_params_info;
		memcpy(&req[0x33], ht->mcs.rx_mask, 10);
		/* Vendor _add_station (0x0548a8) -> _mtlk_core_ap_add_sta_req (0x005ae0):
		 * transmitBfCapabilities at byte 76..79 (0x4c..0x4f), raw LE wire bytes.
		 */
		put_unaligned_le32(le32_to_cpu(ht->tx_BF_cap_info), &req[0x4c]);
	}
	if (params && params->link_sta_params.vht_capa) {
		const struct ieee80211_vht_cap *vht = params->link_sta_params.vht_capa;

		flags |= 0x20; /* bit 5 = VHT */
		/* VHT_Cap_Info u32 at byte64, little-endian (matches the
		 * little-endian FW and the wire IE bytes). See the HT note above
		 * for the A/B revert rationale.
		 */
		put_unaligned_le32(le32_to_cpu(vht->vht_cap_info), &req[0x40]);
		memcpy(&req[0x44], &vht->supp_mcs, 8);
	}
	req[0x3e] = flags;
	req[0x3f] = 0;

	wav500_umi_hexdump(priv, "STA_ADD", req, sizeof(req));

	ret = wav500_ipc_send_man_req(priv, WAV500_UMI_MAN_STA_ADD_REQ, vap_id,
				      req, sizeof(req), rsp, sizeof(rsp), 5000);
	if (ret) {
		dev_err(dev, "UMI STA_ADD(sid=%u %pM) failed: %d\n", sid, mac, ret);
		return ret;
	}
	dev_info(dev, "UMI STA_ADD(vap=%u sid=%u %pM flags=0x%02x aid=%u li=%d) cfm: st=%u\n",
		 vap_id, sid, mac, flags,
		 (params && params->aid) ? params->aid : (unsigned)(sid + 1),
		 params ? params->listen_interval : -1000, rsp[3]);
	return rsp[3] ? -EIO : 0;
}

/* POLL_CLIENT (0x0451): ask the firmware whether a station is still alive.
 * Vendor poll_client_req sends the SID (u16) and reads the liveness byte back
 * at response-payload offset 1 (nonzero => FW refreshed the keepalive stamp).
 * This is a blocking IPC call: only call it from process context (a work item),
 * never from the softirq link-watchdog timer.
 */
int wav500_umi_poll_client(struct wav500_priv *priv, u8 vap_id, u16 sid,
			   u8 *alive_out)
{
	u8 req[4] = { };
	u8 rsp[4] = { };
	int ret;

	put_unaligned_le16(sid, &req[0]);
	ret = wav500_ipc_send_man_req(priv, WAV500_UMI_MAN_POLL_CLIENT_REQ,
				      vap_id, req, sizeof(req), rsp, sizeof(rsp),
				      1500);
	if (!ret && alive_out)
		*alive_out = rsp[1];
	return ret;
}

int wav500_umi_remove_sta(struct wav500_priv *priv, u16 sid)
{
	u8 req[4] = { };
	u8 rsp[4] = { };
	int ret;

	put_unaligned_le16(sid, &req[0]);
	ret = wav500_ipc_send_man_req(priv, WAV500_UMI_MAN_STA_REMOVE_REQ, 0,
				      req, sizeof(req), rsp, sizeof(rsp), 5000);
	if (ret)
		return ret;
	return rsp[2] ? -EIO : 0;
}

int wav500_umi_set_key(struct wav500_priv *priv, u8 vap_id, u16 sid,
		       u8 key_idx, bool pairwise, struct key_params *params)
{
	struct device *dev = &priv->pdev->dev;
	u8 req[0x3a] = { };
	u8 rsp[0x3a] = { };
	u16 cipher_id;
	u16 use_sid;
	int ret;

	if (!params || !params->key || !params->key_len)
		return -EINVAL;

	/* WAV500 FW UMI_SET_KEY (0x0405) only accepts key_idx 0..3; passing
	 * IGTK indices 4..5 trips MAC_FATAL (GroupID=87). IGTK (BIP-CMAC-128)
	 * is handled in software in wav500_cfg.c before calling here.
	 */
	if (key_idx > 3)
		return -EINVAL;

	/* WAV500 UMI cipher IDs: 0=TKIP, 1=WEP40, 2=CCMP, 5=WEP104 */
	switch (params->cipher) {
	case WLAN_CIPHER_SUITE_TKIP:
		if (params->key_len != 32)
			return -EINVAL;
		cipher_id = 0;
		break;
	case WLAN_CIPHER_SUITE_WEP40:
		if (params->key_len != 5)
			return -EINVAL;
		cipher_id = 1;
		break;
	case WLAN_CIPHER_SUITE_CCMP:
		if (params->key_len != 16)
			return -EINVAL;
		cipher_id = 2;
		break;
	case WLAN_CIPHER_SUITE_WEP104:
		if (params->key_len != 13)
			return -EINVAL;
		cipher_id = 5;
		break;
	default:
		return -EOPNOTSUPP;
	}

	/* [0..1] status, [2..3] sid, [4..5] key_type, [6..7] cipher,
	 * [8..9] key_idx, [10..17] rx_seq, [18..25] tx_seq, [26..57] key (32B)
	 */
	use_sid = pairwise ? sid : 0x3ffa;
	put_unaligned_le16(use_sid, &req[2]);
	put_unaligned_le16(pairwise ? 0 : 1, &req[4]);
	put_unaligned_le16(cipher_id, &req[6]);
	put_unaligned_le16(key_idx, &req[8]);
	if (params->seq && params->seq_len)
		memcpy(&req[10], params->seq, min_t(size_t, params->seq_len, 8));
	req[18] = 1; /* initial TxSeqNum */
	memcpy(&req[26], params->key, min_t(size_t, params->key_len, 32));

	ret = wav500_ipc_send_man_req(priv, WAV500_UMI_MAN_SET_KEY_REQ, vap_id,
				      req, sizeof(req), rsp, sizeof(rsp), 5000);
	memzero_explicit(req, sizeof(req));
	if (ret) {
		memzero_explicit(rsp, sizeof(rsp));
		dev_err(dev, "UMI SET_KEY(sid=0x%x idx=%u) failed: %d\n", use_sid, key_idx, ret);
		return ret;
	}
	{
		u16 st = get_unaligned_le16(&rsp[0]);

		memzero_explicit(rsp, sizeof(rsp));
		dev_info(dev, "UMI SET_KEY(vap=%u sid=0x%x idx=%u cipher=%u pw=%d) cfm: st=%u\n",
			 vap_id, use_sid, key_idx, cipher_id, pairwise, st);
		return st ? -EIO : 0;
	}
}

int wav500_umi_set_default_key(struct wav500_priv *priv, u8 vap_id, u16 sid,
			       bool is_group, u8 key_idx)
{
	u8 req[8] = { };
	u8 rsp[8] = { };
	int ret;

	if (key_idx > 3)
		return -EINVAL;

	put_unaligned_le16(is_group ? 0x3ffa : sid, &req[2]);
	req[4] = is_group ? 1 : 0;
	put_unaligned_le16(key_idx, &req[6]);

	ret = wav500_ipc_send_man_req(priv, WAV500_UMI_MAN_SET_DEF_KEY_REQ, vap_id,
				      req, sizeof(req), rsp, sizeof(rsp), 5000);
	if (ret)
		return ret;
	return get_unaligned_le16(&rsp[0]) ? -EIO : 0;
}

/*
 * WAV500 Gen5b MHI Statistics Manager & PHY RX Status telemetry.
 *
 * Gen5b 8-byte descriptor entry layout (returned by GET_STATS_TBL 0x042e):
 *   byte[0]: [7] reserved, [6:4] unit_size (1/2/4), [3:0] stat_type (0..15)
 *   byte[1]: flags/subtype
 *   byte[2]: dim1
 *   byte[3]: dim2
 *   byte[4..5]: le16 byte offset inside stats_data (0x0460)
 *   byte[6]: next_idx_offset (stride; defaults to unit_size if 0)
 *   byte[7]: reserved
 *
 * Gen5b Link Adaptation (type=7, unit_size=1, 2D stride=3 for 20/40/80 MHz):
 *   subtypes: cbw=13 (1D), mode=4, scp=11, mcs=20, nss=18 (2D: sid*3 + cbw).
 * Gen5b per-SID u32 counters (unit_size=4):
 *   (2,19), (2,20), (2,21), (1,1), (0,14), (1,3).
 * Gen5b PHY RX Status (UMI 0x040f, 12 + 128*8 = 1036 bytes):
 *   header[10] = rate_field_type (0=direct 100kbps, 1=packed u16 rate_info)
 *   per-SID[12 + sid*8]: rssi[0..3] (raw s8, offset -65 dBm), le16 rx_rate[4..5].
 */
static int wav500_stats_find_type(const u8 *tab, u32 nent,
				  const struct wav500_chi *chi, u8 type)
{
	u32 i;

	if (type < chi->stats_type_cnt) {
		u32 byte_off = chi->stats_type_off[type];

		if (byte_off % 8 == 0 && byte_off / 8 < nent) {
			u32 idx = byte_off / 8;

			if ((tab[idx * 8] & 0x0f) == type)
				return (int)idx;
		}
	}
	for (i = 0; i < nent; i++) {
		if ((tab[i * 8] & 0x0f) == type)
			return (int)i;
	}
	return -1;
}

static int wav500_stats_resolve(const u8 *tab, u32 nent,
				const struct wav500_chi *chi, u16 db_size,
				u8 type, u8 subtype, u8 expect_unit,
				u32 min_bytes, u16 *off_out, u16 *stride_out)
{
	int base = wav500_stats_find_type(tab, nent, chi, type);
	const u8 *e;
	u8 unit;
	u16 off, stride;

	if (base < 0 || (u32)(base + subtype) >= nent)
		return -ENOENT;

	e = tab + (u32)(base + subtype) * 8;
	if ((e[0] & 0x0f) != type)
		return -EINVAL;
	unit = (e[0] >> 4) & 0x07;
	if (unit != expect_unit)
		return -EINVAL;

	off = get_unaligned_le16(&e[4]);
	stride = e[6] ? e[6] : unit;
	if ((u32)off + min_bytes > db_size)
		return -ERANGE;

	*off_out = off;
	if (stride_out)
		*stride_out = stride;
	return 0;
}

int wav500_stats_init(struct wav500_priv *priv)
{
	struct device *dev = &priv->pdev->dev;
	struct wav500_fw_stats *st = &priv->fw_stats;
	u16 db_size = priv->chi.stats_data_size;
	u16 tab_size = priv->chi.stats_table_size;
	size_t alloc_len;
	u8 req[8] = { };
	u8 rsp[8] = { };
	u32 nent;
	int ret, i;
	static const struct {
		u8 type;
		u8 subtype;
	} cntr_spec[WAV500_FW_STATS_CNTRS] = {
		{ 2, 19 }, { 2, 20 }, { 2, 21 },
		{ 1,  1 }, { 0, 14 }, { 1,  3 },
	};

	wav500_stats_cleanup(priv);

	if (db_size < 16 || db_size > 32768 || (db_size & 3) ||
	    tab_size < 8 || tab_size > 4096 || (tab_size & 7)) {
		dev_warn(dev, "fw_stats: skipping unexpected geometry db=%u tab=%u\n",
			 db_size, tab_size);
		return -EINVAL;
	}

	mutex_lock(&st->lock);
	st->la_cbw_off = -1;
	st->la_mode_off = -1;
	st->la_scp_off = -1;
	st->la_mcs_off = -1;
	st->la_nss_off = -1;
	memset(st->sta_cntrs, 0, sizeof(st->sta_cntrs));
	st->last_poll_jiffies = 0;

	alloc_len = ALIGN(max_t(size_t, db_size, tab_size), PAGE_SIZE);
	st->db = dma_alloc_coherent(dev, alloc_len, &st->db_dma, GFP_KERNEL);
	if (!st->db) {
		mutex_unlock(&st->lock);
		return -ENOMEM;
	}
	st->db_alloc_len = alloc_len;
	st->db_size = db_size;

	st->phy_db_alloc_len = ALIGN(WAV500_PHY_STATUS_BUF_SIZE, PAGE_SIZE);
	st->phy_db = dma_alloc_coherent(dev, st->phy_db_alloc_len,
					&st->phy_db_dma, GFP_KERNEL);
	if (!st->phy_db) {
		dma_free_coherent(dev, st->db_alloc_len, st->db, st->db_dma);
		st->db = NULL;
		st->db_alloc_len = 0;
		mutex_unlock(&st->lock);
		return -ENOMEM;
	}

	memset(st->db, 0, tab_size);
	memset(st->phy_db, 0, WAV500_PHY_STATUS_BUF_SIZE);
	wmb();

	put_unaligned_le32((u32)st->db_dma, &req[0]);
	put_unaligned_le16(tab_size, &req[4]);
	req[6] = 0;

	ret = wav500_ipc_send_man_req(priv, WAV500_UMI_MAN_GET_STATS_TBL, 0,
				      req, 7, rsp, 7, 5000);
	if (ret || rsp[6]) {
		dev_warn(dev, "fw_stats: GET_STATS_TBL failed (ret=%d st=%u)\n",
			 ret, rsp[6]);
		mutex_unlock(&st->lock);
		wav500_stats_cleanup(priv);
		return ret ? ret : -EIO;
	}

	msleep(20);
	rmb();

	nent = tab_size / 8;
	{
		const u8 *tab = st->db;
		u16 off;

		if (!wav500_stats_resolve(tab, nent, &priv->chi, db_size,
					  7, 13, 1, 128, &off, NULL))
			st->la_cbw_off = off;
		if (!wav500_stats_resolve(tab, nent, &priv->chi, db_size,
					  7, 4, 1, 128 * 3, &off, NULL))
			st->la_mode_off = off;
		if (!wav500_stats_resolve(tab, nent, &priv->chi, db_size,
					  7, 11, 1, 128 * 3, &off, NULL))
			st->la_scp_off = off;
		if (!wav500_stats_resolve(tab, nent, &priv->chi, db_size,
					  7, 20, 1, 128 * 3, &off, NULL))
			st->la_mcs_off = off;
		if (!wav500_stats_resolve(tab, nent, &priv->chi, db_size,
					  7, 18, 1, 128 * 3, &off, NULL))
			st->la_nss_off = off;

		for (i = 0; i < WAV500_FW_STATS_CNTRS; i++) {
			u16 stride = 4;

			if (!wav500_stats_resolve(tab, nent, &priv->chi, db_size,
						  cntr_spec[i].type,
						  cntr_spec[i].subtype,
						  4, 4, &off, &stride) &&
			    (u32)off + 127U * stride + 4 <= db_size) {
				st->sta_cntrs[i].valid = true;
				st->sta_cntrs[i].off = off;
				st->sta_cntrs[i].stride = stride;
			}
		}
	}

	memset(st->db, 0, db_size);
	wmb();
	WRITE_ONCE(st->ready, true);
	mutex_unlock(&st->lock);

	dev_info(dev,
		 "fw_stats ready: db=%u tab=%u (%u entries) LA=[cbw=%d mode=%d scp=%d mcs=%d nss=%d]\n",
		 db_size, tab_size, nent,
		 st->la_cbw_off, st->la_mode_off, st->la_scp_off,
		 st->la_mcs_off, st->la_nss_off);
	return 0;
}

void wav500_stats_cleanup(struct wav500_priv *priv)
{
	struct device *dev = &priv->pdev->dev;
	struct wav500_fw_stats *st = &priv->fw_stats;

	mutex_lock(&st->lock);
	WRITE_ONCE(st->ready, false);
	if (st->db) {
		dma_free_coherent(dev, st->db_alloc_len, st->db, st->db_dma);
		st->db = NULL;
		st->db_dma = 0;
		st->db_alloc_len = 0;
		st->db_size = 0;
	}
	if (st->phy_db) {
		dma_free_coherent(dev, st->phy_db_alloc_len, st->phy_db,
				  st->phy_db_dma);
		st->phy_db = NULL;
		st->phy_db_dma = 0;
		st->phy_db_alloc_len = 0;
	}
	st->la_cbw_off = -1;
	st->la_mode_off = -1;
	st->la_scp_off = -1;
	st->la_mcs_off = -1;
	st->la_nss_off = -1;
	memset(st->sta_cntrs, 0, sizeof(st->sta_cntrs));
	st->last_poll_jiffies = 0;
	mutex_unlock(&st->lock);
}

void wav500_stats_poll(struct wav500_priv *priv)
{
	struct wav500_fw_stats *st = &priv->fw_stats;
	unsigned long now = jiffies;
	unsigned long flags;
	bool phy_ok = false, db_ok = false;
	u8 req[8] = { };
	u8 rsp[8] = { };
	int i, c;

	if (!READ_ONCE(st->ready) || !READ_ONCE(priv->fw_ready) ||
	    !READ_ONCE(priv->radio_on) || READ_ONCE(priv->scanning))
		return;

	if (!mutex_trylock(&st->lock))
		return;

	if (!READ_ONCE(st->ready) || !READ_ONCE(priv->fw_ready) ||
	    !READ_ONCE(priv->radio_on) || READ_ONCE(priv->scanning) ||
	    !st->db || !st->phy_db)
		goto out;

	if (st->last_poll_jiffies &&
	    time_before(now, st->last_poll_jiffies + msecs_to_jiffies(500)))
		goto out;

	st->last_poll_jiffies = now ? now : 1UL;

	/* 1. Fetch Gen5b per-SID RX PHY status (RSSI + RX rate) via 0x040f */
	put_unaligned_le32((u32)st->phy_db_dma, &req[0]);
	put_unaligned_le16(WAV500_PHY_STATUS_BUF_SIZE, &req[4]);
	put_unaligned_le16(0, &req[6]);
	if (wav500_ipc_send_man_req(priv, WAV500_UMI_MAN_PHY_STATUS_REQ, 0,
				    req, 8, rsp, 8, 400) == 0) {
		rmb();
		phy_ok = true;
	}

	/* 2. Fetch Gen5b MHI statistics database (TX Link Adaptation + cntrs) */
	memset(req, 0, sizeof(req));
	memset(rsp, 0, sizeof(rsp));
	put_unaligned_le32((u32)st->db_dma, &req[0]);
	put_unaligned_le16(st->db_size, &req[4]);
	req[6] = 0;
	if (wav500_ipc_send_man_req(priv, WAV500_UMI_MAN_GET_STATS_DATA, 0,
				    req, 7, rsp, 7, 400) == 0 && rsp[6] == 0) {
		rmb();
		db_ok = true;
	}

	if (!phy_ok && !db_ok)
		goto out;

	spin_lock_irqsave(&priv->sta_lock, flags);
	for (i = 0; i < WAV500_MAX_STAS; i++) {
		struct wav500_sta_entry *s = &priv->stas[i];
		u32 sid;

		if (!s->used || s->sid >= 128)
			continue;
		sid = s->sid;

		if (phy_ok) {
			const u8 *phy = st->phy_db;
			const u8 *pe = phy + 12 + sid * 8;
			u8 rate_type = phy[10];
			u16 rx_raw = get_unaligned_le16(&pe[4]);

			if (rate_type < 2)
				st->rate_field_type = rate_type;

			if ((pe[0] | pe[1] | pe[2] | pe[3]) != 0) {
				s8 best_raw = (s8)pe[0];
				int a;

				for (a = 1; a < 4; a++)
					if ((s8)pe[a] > best_raw)
						best_raw = (s8)pe[a];
				if (best_raw > -128) {
					s8 rssi_dbm = (s8)clamp_t(int,
								  (int)best_raw - 65,
								  -128, -1);
					WRITE_ONCE(s->last_rssi, rssi_dbm);
					if (s->signal_avg == 0) {
						s->signal_avg = rssi_dbm;
					} else {
						int sum = (int)s->signal_avg * 7 +
							  (int)rssi_dbm;

						s->signal_avg = (s8)((sum >= 0 ?
								      sum + 4 :
								      sum - 4) / 8);
					}
				}
			}

			if (rx_raw != 0 && rate_type < 2) {
				s->rx_rate_type = rate_type;
				s->rx_rate_raw = rx_raw;
				s->rx_rate_valid = true;
			}
		}

		if (db_ok) {
			const u8 *db = st->db;

			if (st->la_cbw_off >= 0 && st->la_mode_off >= 0 &&
			    st->la_scp_off >= 0 && st->la_mcs_off >= 0 &&
			    st->la_nss_off >= 0) {
				u8 cbw = db[st->la_cbw_off + sid];

				if (cbw < 3) {
					u32 idx2d = sid * 3 + cbw;
					u8 mode = db[st->la_mode_off + idx2d];
					u8 scp = db[st->la_scp_off + idx2d];
					u8 mcs = db[st->la_mcs_off + idx2d];
					u8 nss = db[st->la_nss_off + idx2d];

					if (mode <= 3 && nss <= 4) {
						s->tx_mode = mode;
						s->tx_cbw = cbw;
						s->tx_scp = scp ? 1 : 0;
						s->tx_mcs = mcs;
						s->tx_nss = nss ? nss : 1;
						s->tx_rate_valid = true;
					}
				}
			}

			for (c = 0; c < WAV500_FW_STATS_CNTRS; c++) {
				if (!st->sta_cntrs[c].valid)
					continue;
				s->fw_cntrs[c] = get_unaligned_le32(
					db + st->sta_cntrs[c].off +
					sid * st->sta_cntrs[c].stride);
			}
		}
	}
	spin_unlock_irqrestore(&priv->sta_lock, flags);

out:
	mutex_unlock(&st->lock);
}

ssize_t wav500_stats_dump(struct wav500_priv *priv, char *buf, size_t len)
{
	struct wav500_fw_stats *st = &priv->fw_stats;
	u16 db_size;
	int cbw_off, mode_off, scp_off, mcs_off, nss_off;
	u8 rate_type;
	bool ready;
	unsigned long flags;
	ssize_t n = 0;
	int i;

	wav500_stats_poll(priv);

	mutex_lock(&st->lock);
	ready = st->ready;
	db_size = st->db_size;
	cbw_off = st->la_cbw_off;
	mode_off = st->la_mode_off;
	scp_off = st->la_scp_off;
	mcs_off = st->la_mcs_off;
	nss_off = st->la_nss_off;
	rate_type = st->rate_field_type;
	mutex_unlock(&st->lock);

	n += scnprintf(buf + n, len - n,
		       "ready=%u db=%u la=[cbw=%d mode=%d scp=%d mcs=%d nss=%d] rate_type=%u\n",
		       ready ? 1 : 0, db_size,
		       cbw_off, mode_off, scp_off, mcs_off, nss_off, rate_type);

	spin_lock_irqsave(&priv->sta_lock, flags);
	for (i = 0; i < WAV500_MAX_STAS && n < (ssize_t)len - 160; i++) {
		const struct wav500_sta_entry *s = &priv->stas[i];

		if (!s->used)
			continue;
		n += scnprintf(buf + n, len - n,
			       "sta %pM vap=%u sid=%u rssi=%d avg=%d tx(v=%u m=%u bw=%u sgi=%u mcs=%u nss=%u) rx(v=%u t=%u raw=0x%04x) c=[%u %u %u %u %u %u]\n",
			       s->mac, s->vap_id, s->sid,
			       READ_ONCE(s->last_rssi), s->signal_avg,
			       s->tx_rate_valid, s->tx_mode, s->tx_cbw,
			       s->tx_scp, s->tx_mcs, s->tx_nss,
			       s->rx_rate_valid, s->rx_rate_type, s->rx_rate_raw,
			       s->fw_cntrs[0], s->fw_cntrs[1], s->fw_cntrs[2],
			       s->fw_cntrs[3], s->fw_cntrs[4], s->fw_cntrs[5]);
	}
	spin_unlock_irqrestore(&priv->sta_lock, flags);
	return n;
}
