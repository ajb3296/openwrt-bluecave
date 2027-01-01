/* SPDX-License-Identifier: GPL-2.0-only */
/*
 * GRX500 DirectConnect (DC_MODE_0) 3-ring bridge inside xrx500-cbm.
 * Included exclusively by drivers/net/ethernet/lantiq/xrx500-cbm.c.
 *
 * Manages up to 2 independent WAV500 radios:
 *   EP 8 (WLAN0 / 5 GHz): CBM DQM port 4,  TMU q32, DMA1TX ch 7, UMT0
 *   EP 9 (WLAN1 / 2.4GHz): CBM DQM port 24, TMU q38, DMA1TX ch 8, UMT1
 *
 * Provides:
 *   - Hardware ring allocation & CBM DQM/TMU/QIDT/UMT/DMA1TX bring-up
 *   - Slow-path CPU->Wi-Fi TX via per-CPU CBM EQM CPU port (xrx500_dcdp_xmit)
 *   - Slow-path Wi-Fi->CPU RX demux from GSWIP-R shared CPU RX (sppid 8/9)
 *   - VAP netdev binding & TC_SETUP_FT sharing with GSWIP-R PAE
 */
#ifndef __XRX500_CBM_DCDP_H
#define __XRX500_CBM_DCDP_H

#include <linux/etherdevice.h>
#include <linux/xrx500_dcdp.h>
#include <linux/xrx500_umt.h>

#define XRX500_CBM_DQM_PHYS_BASE	0x1e7c0000U
#define XRX500_CBM_CTRL_OFF		0x0210U
#define XRX500_DQM_CPU_CFG_OFF		0x10000U
#define XRX500_DQM_CPU_DQPC_OFF		0x10004U
#define XRX500_DQM_CPU_DPTR_OFF		0x10030U
#define XRX500_DQM_CPU_BPRC_OFF		0x10034U
#define XRX500_DQM_CPU_BRPTR_OFF	0x10038U
#define XRX500_DQM_CPU_PTR_RTN_OFF	0x10080U
#define XRX500_DQM_CPU_DESC_OFF		0x10100U
#define XRX500_DQM_CPU_STRIDE		0x1000U

static DEFINE_MUTEX(xrx500_dcdp_lock);
static struct xrx500_dcdp_port xrx500_dcdp_ports[XRX500_DCDP_MAX_RADIOS];

/* Forward declarations for xrx500_cbm_pae.h helpers */
static int xrx500_cbm_setup_tc(struct net_device *dev, enum tc_setup_type type,
			       void *type_data);
static void xrx500_pae_ft_flush_ep_subif(u8 ep_id, u16 subif_id, bool all_ep,
					 bool flush_l2);
static void xrx500_pae_l2_flush_dev(struct net_device *ndev);

static struct xrx500_cbm *xrx500_dcdp_get_cbm(void)
{
	struct xrx500_cbm *priv = READ_ONCE(xrx500_cbm_wan_priv);

	if (!priv)
		priv = READ_ONCE(xrx500_cbm_lan_priv);
	return priv;
}

static void xrx500_dcdp_clear_cbm_umt_ctrl(struct xrx500_cbm *priv,
					   u32 tmu_port)
{
	u32 mask, val;

	switch (tmu_port) {
	case 4:
		mask = 0x00f00000U;
		break;
	case 24:
		mask = 0x0000f000U;
		break;
	case 25:
		mask = 0x00000f00U;
		break;
	case 26:
		mask = 0x000000f0U;
		break;
	default:
		return;
	}

	/*
	 * Keep CBM_CTRL[23:4] cleared for this DQM port so HW CBM does not
	 * generate UMT MSG1 triggers while SW UMT owns MSG1 (DQM DQPC -> +4)
	 * and HW UMT owns MSG0 (DMA1TX ch 7/8 -> +0).
	 */
	val = cbm_r32(priv->cbm, XRX500_CBM_CTRL_OFF);
	val &= ~mask;
	cbm_w32(priv->cbm, XRX500_CBM_CTRL_OFF, val);
	wmb();
}

static void xrx500_dcdp_init_dqm_port(struct xrx500_cbm *priv, u32 tmu_port)
{
	u32 off = tmu_port * XRX500_DQM_CPU_STRIDE;
	u32 i;

	cbm_w32(priv->dqm, XRX500_DQM_CPU_CFG_OFF + off, 0);
	wmb();
	cbm_w32(priv->dqm, XRX500_DQM_CPU_DPTR_OFF + off, 0x1fU);
	cbm_w32(priv->dqm, XRX500_DQM_CPU_BRPTR_OFF + off, 0);
	cbm_w32(priv->dqm, XRX500_DQM_CPU_DQPC_OFF + off, 0);
	cbm_w32(priv->dqm, XRX500_DQM_CPU_BPRC_OFF + off, 0);
	wmb();
	for (i = 0; i < 32U; i++) {
		u32 d = XRX500_DQM_CPU_DESC_OFF + off + i * 16U;

		cbm_w32(priv->dqm, d + 0x0, 0);
		cbm_w32(priv->dqm, d + 0x4, 0);
		cbm_w32(priv->dqm, d + 0x8, 0);
		cbm_w32(priv->dqm, d + 0xc, 0);
	}
	wmb();
	/* 0x107 = DQREQ | BUFRTN | BFBPEN | DQPCEN (vendor init_cbm_dqm_wlan_cpu_port) */
	cbm_w32(priv->dqm, XRX500_DQM_CPU_CFG_OFF + off,
		0x107U | ((tmu_port & 0x7fU) << 16));
	wmb();
}

/*
 * Resolve a DCDP-bound WLAN netdev and (when mac && out_subif are provided)
 * invoke its get_subif callback entirely inside rcu_read_lock().
 * Paired with synchronize_net() in xrx500_dcdp_unbind_netdev() and
 * xrx500_dcdp_unregister_radio(), so neither ndev nor the callback code can
 * be torn down while executing.
 *
 * Returns:
 *   0 on match (and valid authorized subif when mac != NULL)
 *   -ENOENT if ndev is not a bound DCDP WLAN netdev
 *   -EOPNOTSUPP / negative errno if bound but STA is missing/unauthorized
 */
static int xrx500_dcdp_resolve_subif(struct net_device *ndev, const u8 *mac,
				     u8 *out_ep, u16 *out_subif)
{
	int i, j, ret = -ENOENT;

	if (!ndev)
		return -ENOENT;

	rcu_read_lock();
	for (i = 0; i < XRX500_DCDP_MAX_RADIOS; i++) {
		struct xrx500_dcdp_port *p = &xrx500_dcdp_ports[i];

		if (!READ_ONCE(p->active))
			continue;
		for (j = 0; j < XRX500_DCDP_MAX_NETDEVS; j++) {
			if (smp_load_acquire(&p->netdevs[j].ndev) == ndev) {
				xrx500_dcdp_get_subif_fn get_subif;

				if (out_ep)
					*out_ep = (u8)p->ep_id;
				if (!mac || !out_subif) {
					ret = 0;
					goto out;
				}
				get_subif = READ_ONCE(p->netdevs[j].get_subif);
				if (!get_subif) {
					ret = -EOPNOTSUPP;
					goto out;
				}
				ret = get_subif(ndev, mac, out_subif, false);
				if (ret)
					ret = -EOPNOTSUPP;
				goto out;
			}
		}
	}
out:
	rcu_read_unlock();
	return ret;
}

int xrx500_dcdp_register_radio(u32 ep_id, struct net_device *dev,
			       u32 umt_dst_phys, u32 rx_ring_entries,
			       struct xrx500_dcdp_port **out_port)
{
	struct xrx500_cbm *priv = xrx500_dcdp_get_cbm();
	struct xrx500_cbm_egress eg = {};
	struct xrx500_dcdp_port *port;
	dma_addr_t rx_phys = 0;
	void *rx_va = NULL;
	u32 slot, cbm_pid, tmu_port, tmu_queue;
	int ret;

	if (!priv || !umt_dst_phys || !rx_ring_entries || !out_port)
		return -EINVAL;

	if (ep_id == XRX500_DCDP_EP_WLAN0) {
		slot = 0;
		cbm_pid = 0;
		tmu_port = 4;
		tmu_queue = 32;
	} else if (ep_id == XRX500_DCDP_EP_WLAN1) {
		slot = 1;
		cbm_pid = 1;
		tmu_port = 24;
		tmu_queue = 38;
	} else {
		return -EINVAL;
	}

	mutex_lock(&xrx500_dcdp_lock);
	port = &xrx500_dcdp_ports[slot];
	if (port->active || port->unregistering || port->dma_stuck) {
		mutex_unlock(&xrx500_dcdp_lock);
		return -EBUSY;
	}
	memset(port, 0, sizeof(*port));
	atomic64_set(&port->tx_pkts, 0);
	atomic64_set(&port->tx_drops, 0);
	atomic64_set(&port->rx_slow_pkts, 0);
	port->ep_id = ep_id;
	port->cbm_pid = cbm_pid;
	port->tmu_port = tmu_port;
	port->tmu_queue = tmu_queue;
	port->dev = dev;

	ret = xrx500_umt_request(ep_id, cbm_pid, &port->dma_ctrl_id,
				 &port->dma_cid, &port->umt_id);
	if (ret) {
		pr_err("xrx500-dcdp: xrx500_umt_request(ep=%u) failed: %d\n",
		       ep_id, ret);
		goto err_unlock;
	}

	rx_ring_entries = min_t(u32, rx_ring_entries, 1024U);
	port->dma_ch = _DMA_C(DMA1TX, DMA1TX_PORT, port->dma_cid);
	ret = ltq_request_dma(port->dma_ch,
			      ep_id == XRX500_DCDP_EP_WLAN0 ?
			      "dcdp-wlan0" : "dcdp-wlan1");
	if (ret) {
		pr_err("xrx500-dcdp: ltq_request_dma(DMA1TX ch%u) failed: %d\n",
		       port->dma_cid, ret);
		goto err_umt_release;
	}

	/* Always pulse DMA_CCTRL_RST before allocating/configuring the ring so
	 * DMA1TX starts at descriptor slot 0 after a prior radio teardown.
	 * If reset fails, quarantine the channel instead of releasing it back
	 * to the DMA pool.
	 */
	ret = ltq_dma_chan_reset(port->dma_ch);
	if (ret) {
		pr_err("xrx500-dcdp: chan_reset(ch%u) failed: %d (quarantining)\n",
		       port->dma_cid, ret);
		xrx500_umt_release(port->umt_id, ep_id);
		port->dma_stuck = true;
		mutex_unlock(&xrx500_dcdp_lock);
		return ret;
	}

	ret = ltq_dma_chan_desc_alloc(port->dma_ch, rx_ring_entries);
	if (ret) {
		pr_err("xrx500-dcdp: desc_alloc(ch%u, %u) failed: %d\n",
		       port->dma_cid, rx_ring_entries, ret);
		goto err_dma_free;
	}
	ret = ltq_dma_chan_get_desc_info(port->dma_ch, &rx_phys, &rx_va);
	if (ret || !rx_phys || !rx_va) {
		ret = ret ? ret : -EIO;
		goto err_desc_free;
	}
	memset(rx_va, 0, rx_ring_entries * XRX500_DCDP_RING_DESC_SIZE);
	wmb();

	ret = ltq_dma_chan_desc_cfg(port->dma_ch, rx_phys, rx_ring_entries);
	if (ret) {
		pr_err("xrx500-dcdp: desc_cfg(ch%u) failed: %d\n",
		       port->dma_cid, ret);
		goto err_desc_free;
	}
	ltq_dma_chan_irq_disable(port->dma_ch);

	xrx500_dcdp_clear_cbm_umt_ctrl(priv, tmu_port);
	xrx500_dcdp_init_dqm_port(priv, tmu_port);

	eg.dp_port = ep_id;
	eg.deq_port = tmu_port;
	eg.tmu_qid = tmu_queue;
	eg.dma_chan = port->dma_cid;
	ret = xrx500_cbm_tmu_egress_path(priv, &eg);
	if (ret) {
		pr_err("xrx500-dcdp: TMU egress path(port=%u q=%u) failed: %d\n",
		       tmu_port, tmu_queue, ret);
		goto err_desc_clear;
	}
	xrx500_cbm_qidt_set(priv, ep_id, (u8)tmu_queue);

	port->rx_out.phys = (phys_addr_t)rx_phys;
	port->rx_out.dma = rx_phys;
	port->rx_out.virt = (void __iomem *)rx_va;
	port->rx_out.entries = rx_ring_entries;
	port->rx_out.entry_size = XRX500_DCDP_RING_DESC_SIZE;

	port->tx_in.phys = (phys_addr_t)XRX500_CBM_DQM_PHYS_BASE +
			   XRX500_DQM_CPU_DESC_OFF +
			   tmu_port * XRX500_DQM_CPU_STRIDE;
	port->tx_in.virt = priv->dqm + XRX500_DQM_CPU_DESC_OFF +
			   tmu_port * XRX500_DQM_CPU_STRIDE;
	port->tx_in.entries = 32U;
	port->tx_in.entry_size = XRX500_DCDP_RING_DESC_SIZE;

	port->tx_out.phys = (phys_addr_t)XRX500_CBM_DQM_PHYS_BASE +
			    XRX500_DQM_CPU_PTR_RTN_OFF +
			    tmu_port * XRX500_DQM_CPU_STRIDE;
	port->tx_out.virt = priv->dqm + XRX500_DQM_CPU_PTR_RTN_OFF +
			    tmu_port * XRX500_DQM_CPU_STRIDE;
	port->tx_out.entries = 32U;
	port->tx_out.entry_size = XRX500_DCDP_TXOUT_DESC_SIZE;

	xrx500_umt_sw_set_dqpc(port->umt_id,
			       priv->dqm + XRX500_DQM_CPU_DQPC_OFF +
			       tmu_port * XRX500_DQM_CPU_STRIDE);

	ret = xrx500_umt_set_mode(port->umt_id, ep_id,
				  XRX500_UMT_SELFCNT_MODE,
				  XRX500_UMT_MSG0_ONLY,
				  umt_dst_phys,
				  XRX500_DCDP_DEFAULT_UMT_US, false);
	if (ret)
		goto err_qidt_clear;

	ret = xrx500_umt_enable(port->umt_id, ep_id, true);
	if (ret)
		goto err_umt_disable;

	ret = ltq_dma_chan_on(port->dma_ch);
	if (ret) {
		pr_err("xrx500-dcdp: ltq_dma_chan_on(ch%u) failed: %d\n",
		       port->dma_cid, ret);
		goto err_umt_disable;
	}
	port->dma_ch_open = true;

	smp_store_release(&port->active, true);
	*out_port = port;
	mutex_unlock(&xrx500_dcdp_lock);

	pr_info("xrx500-dcdp: registered ep=%u cbm_pid=%u tmu_port=%u q=%u umt=%u dma1tx_ch=%u tx_in=%pa tx_out=%pa rx_out=%pa(%u)\n",
		port->ep_id, port->cbm_pid, port->tmu_port, port->tmu_queue,
		port->umt_id, port->dma_cid, &port->tx_in.phys,
		&port->tx_out.phys, &port->rx_out.phys, port->rx_out.entries);
	return 0;

err_umt_disable:
	xrx500_umt_enable(port->umt_id, ep_id, false);
err_qidt_clear:
	xrx500_cbm_qidt_set(priv, ep_id, 255);
err_desc_clear:
	cbm_w32(priv->dqm,
		XRX500_DQM_CPU_CFG_OFF + tmu_port * XRX500_DQM_CPU_STRIDE, 0);
	wmb();
	ltq_dma_chan_desc_clear(port->dma_ch);
err_desc_free:
	ltq_dma_chan_desc_free(port->dma_ch);
err_dma_free:
	ltq_free_dma(port->dma_ch);
err_umt_release:
	xrx500_umt_release(port->umt_id, ep_id);
err_unlock:
	memset(port, 0, sizeof(*port));
	mutex_unlock(&xrx500_dcdp_lock);
	return ret;
}
EXPORT_SYMBOL_GPL(xrx500_dcdp_register_radio);

/* Caller must hold xrx500_dcdp_lock after synchronize_net() + PAE flush. */
static void xrx500_dcdp_release_hw_locked(struct xrx500_cbm *priv,
					  struct xrx500_dcdp_port *port,
					  u32 ep_id)
{
	bool stuck = port->dma_stuck;

	if (priv)
		xrx500_cbm_qidt_set(priv, ep_id, 255);

	xrx500_umt_enable(port->umt_id, ep_id, false);
	if (port->dma_ch_open && !stuck) {
		/* ltq_dma_chan_reset() turns the channel off first and then
		 * pulses DMA_CCTRL_RST so the hardware descriptor pointer
		 * resets back to slot 0 for the next radio registration.
		 */
		if (ltq_dma_chan_reset(port->dma_ch)) {
			pr_err("xrx500-dcdp: ep=%u DMA1TX ch%u failed to stop/reset; quarantining ring\n",
			       ep_id, port->dma_cid);
			stuck = true;
		} else {
			port->dma_ch_open = false;
		}
	}
	if (priv) {
		u32 off = port->tmu_port * XRX500_DQM_CPU_STRIDE;

		cbm_w32(priv->dqm, XRX500_DQM_CPU_CFG_OFF + off, 0);
		wmb();
	}
	xrx500_umt_release(port->umt_id, ep_id);
	if (stuck) {
		/* Preserve coherent DMA ring & channel reservation to prevent
		 * DMA-after-free while the stuck channel may still access RAM.
		 */
		memset(port->netdevs, 0, sizeof(port->netdevs));
		port->dev = NULL;
		WRITE_ONCE(port->active, false);
		port->unregistering = false;
		port->dma_stuck = true;
		return;
	}
	ltq_dma_chan_desc_clear(port->dma_ch);
	ltq_dma_chan_desc_free(port->dma_ch);
	ltq_free_dma(port->dma_ch);
	memset(port, 0, sizeof(*port));
}

void xrx500_dcdp_unregister_radio(struct xrx500_dcdp_port *port)
{
	struct xrx500_cbm *priv = xrx500_dcdp_get_cbm();
	u32 ep_id;

	if (!port)
		return;

	mutex_lock(&xrx500_dcdp_lock);
	if (!port->active || port->unregistering) {
		mutex_unlock(&xrx500_dcdp_lock);
		return;
	}
	ep_id = port->ep_id;
	WRITE_ONCE(port->active, false);
	port->unregistering = true;
	mutex_unlock(&xrx500_dcdp_lock);

	/* Drain any in-flight xrx500_dcdp_xmit() / NAPI xrx500_dcdp_rx_demux() /
	 * RCU xrx500_dcdp_resolve_subif() callers that observed port->active
	 * before clearing QIDT, stopping DMA/UMT, and zeroing *port.
	 */
	synchronize_net();

	/* Flush any PAE sessions targeting or sourced from this WLAN EP */
	xrx500_pae_ft_flush_ep_subif((u8)ep_id, 0, true, true);

	mutex_lock(&xrx500_dcdp_lock);
	xrx500_dcdp_release_hw_locked(priv, port, ep_id);
	mutex_unlock(&xrx500_dcdp_lock);

	pr_info("xrx500-dcdp: unregistered ep=%u\n", ep_id);
}
EXPORT_SYMBOL_GPL(xrx500_dcdp_unregister_radio);

int xrx500_dcdp_reset_port(struct xrx500_dcdp_port *port)
{
	struct xrx500_cbm *priv = xrx500_dcdp_get_cbm();
	u32 ep_id;
	int ret;

	if (!priv || !port)
		return -EINVAL;

	mutex_lock(&xrx500_dcdp_lock);
	if (!port->active || port->unregistering) {
		mutex_unlock(&xrx500_dcdp_lock);
		return -ENODEV;
	}
	ep_id = port->ep_id;
	WRITE_ONCE(port->active, false);
	port->unregistering = true;
	mutex_unlock(&xrx500_dcdp_lock);

	/* Quiesce live datapath and flush PAE before touching UMT/DMA/DQM HW */
	synchronize_net();
	xrx500_pae_ft_flush_ep_subif((u8)ep_id, 0, true, true);

	mutex_lock(&xrx500_dcdp_lock);
	xrx500_umt_enable(port->umt_id, ep_id, false);
	if (port->dma_ch_open) {
		if (ltq_dma_chan_reset(port->dma_ch)) {
			pr_err("xrx500-dcdp: reset ep=%u DMA1TX ch%u stuck; quarantining ring\n",
			       ep_id, port->dma_cid);
			port->dma_stuck = true;
			ret = -ETIMEDOUT;
			goto err_release;
		}
		port->dma_ch_open = false;
	}
	xrx500_dcdp_init_dqm_port(priv, port->tmu_port);

	if (port->rx_out.virt) {
		memset((void __force *)port->rx_out.virt, 0,
		       port->rx_out.entries * port->rx_out.entry_size);
		wmb();
	}
	ret = ltq_dma_chan_desc_cfg(port->dma_ch, port->rx_out.dma,
				    port->rx_out.entries);
	if (ret)
		goto err_release;
	ltq_dma_chan_irq_disable(port->dma_ch);

	xrx500_umt_sw_set_dqpc(port->umt_id,
			       priv->dqm + XRX500_DQM_CPU_DQPC_OFF +
			       port->tmu_port * XRX500_DQM_CPU_STRIDE);
	ret = xrx500_umt_enable(port->umt_id, ep_id, true);
	if (ret)
		goto err_release;
	ret = ltq_dma_chan_on(port->dma_ch);
	if (ret)
		goto err_release;
	port->dma_ch_open = true;
	WRITE_ONCE(port->active, true);
	port->unregistering = false;
	mutex_unlock(&xrx500_dcdp_lock);
	return 0;

err_release:
	/* Release all DMA/UMT/QIDT/DQM resources on partial reset failure so
	 * nothing leaks and a subsequent register_radio() starts cleanly.
	 */
	xrx500_dcdp_release_hw_locked(priv, port, ep_id);
	mutex_unlock(&xrx500_dcdp_lock);
	return ret;
}
EXPORT_SYMBOL_GPL(xrx500_dcdp_reset_port);

int xrx500_dcdp_bind_netdev(struct xrx500_dcdp_port *port,
			    struct net_device *ndev,
			    xrx500_dcdp_get_subif_fn get_subif,
			    xrx500_dcdp_stats_fn account_stats)
{
	int i, free_slot = -1;

	if (!port || !ndev)
		return -EINVAL;

	mutex_lock(&xrx500_dcdp_lock);
	if (!port->active) {
		mutex_unlock(&xrx500_dcdp_lock);
		return -ENODEV;
	}
	for (i = 0; i < XRX500_DCDP_MAX_NETDEVS; i++) {
		if (port->netdevs[i].ndev == ndev) {
			WRITE_ONCE(port->netdevs[i].get_subif, get_subif);
			WRITE_ONCE(port->netdevs[i].account_stats, account_stats);
			mutex_unlock(&xrx500_dcdp_lock);
			return 0;
		}
		if (free_slot < 0 && !port->netdevs[i].ndev)
			free_slot = i;
	}
	if (free_slot < 0) {
		mutex_unlock(&xrx500_dcdp_lock);
		return -ENOSPC;
	}
	WRITE_ONCE(port->netdevs[free_slot].get_subif, get_subif);
	WRITE_ONCE(port->netdevs[free_slot].account_stats, account_stats);
	smp_store_release(&port->netdevs[free_slot].ndev, ndev);
	if (!port->dev)
		smp_store_release(&port->dev, ndev);
	mutex_unlock(&xrx500_dcdp_lock);
	return 0;
}
EXPORT_SYMBOL_GPL(xrx500_dcdp_bind_netdev);

void xrx500_dcdp_unbind_netdev(struct net_device *ndev)
{
	u32 cleared[XRX500_DCDP_MAX_RADIOS] = { };
	u32 flush_ep[XRX500_DCDP_MAX_RADIOS] = { };
	bool any = false;
	int i, j;

	if (!ndev)
		return;

	/*
	 * Hold xrx500_dcdp_lock across synchronize_net() so no concurrent
	 * bind_netdev() can reuse a cleared slot and overwrite get_subif
	 * before all RCU/BH readers (rx_demux, resolve_subif) finish.
	 * No softirq/RCU path ever takes xrx500_dcdp_lock.
	 */
	mutex_lock(&xrx500_dcdp_lock);
	for (i = 0; i < XRX500_DCDP_MAX_RADIOS; i++) {
		struct xrx500_dcdp_port *p = &xrx500_dcdp_ports[i];

		for (j = 0; j < XRX500_DCDP_MAX_NETDEVS; j++) {
			if (p->netdevs[j].ndev == ndev) {
				WRITE_ONCE(p->netdevs[j].ndev, NULL);
				cleared[i] |= BIT(j);
				flush_ep[i] = p->ep_id;
				any = true;
			}
		}
		if (p->dev == ndev) {
			struct net_device *fallback = NULL;

			for (j = 0; j < XRX500_DCDP_MAX_NETDEVS; j++) {
				if (p->netdevs[j].ndev) {
					fallback = p->netdevs[j].ndev;
					break;
				}
			}
			smp_store_release(&p->dev, fallback);
			if (!flush_ep[i] && p->ep_id)
				flush_ep[i] = p->ep_id;
			any = true;
		}
	}
	if (any) {
		synchronize_net();
		for (i = 0; i < XRX500_DCDP_MAX_RADIOS; i++) {
			struct xrx500_dcdp_port *p = &xrx500_dcdp_ports[i];

			for (j = 0; j < XRX500_DCDP_MAX_NETDEVS; j++) {
				if (cleared[i] & BIT(j)) {
					WRITE_ONCE(p->netdevs[j].get_subif, NULL);
					WRITE_ONCE(p->netdevs[j].account_stats, NULL);
				}
			}
		}
	}
	mutex_unlock(&xrx500_dcdp_lock);

	/* Flush L2 MAC_BRIDGE entries only for the unbound VAP (preserving
	 * sibling VAPs on the same DCDP endpoint), while flushing endpoint L3
	 * flowtable entries safely.
	 */
	xrx500_pae_l2_flush_dev(ndev);
	for (i = 0; i < XRX500_DCDP_MAX_RADIOS; i++) {
		if (flush_ep[i])
			xrx500_pae_ft_flush_ep_subif((u8)flush_ep[i], 0,
						     true, false);
	}
}
EXPORT_SYMBOL_GPL(xrx500_dcdp_unbind_netdev);

int xrx500_dcdp_setup_tc(enum tc_setup_type type, void *type_data)
{
	struct xrx500_cbm *priv = xrx500_dcdp_get_cbm();

	if (!priv || !priv->ndev || type != TC_SETUP_FT || !type_data)
		return -EOPNOTSUPP;

	return xrx500_cbm_setup_tc(priv->ndev, type, type_data);
}
EXPORT_SYMBOL_GPL(xrx500_dcdp_setup_tc);

static void xrx500_dcdp_account_stats(u8 ep_id, u16 subif_id, bool is_tx,
				      bool update_netdev, u64 pkts, u64 bytes)
{
	struct xrx500_dcdp_port *p;
	int j;

	if (ep_id < XRX500_DCDP_EP_WLAN0 || ep_id > XRX500_DCDP_EP_WLAN1 ||
	    (!pkts && !bytes))
		return;

	p = &xrx500_dcdp_ports[ep_id - XRX500_DCDP_EP_WLAN0];
	rcu_read_lock();
	if (!smp_load_acquire(&p->active)) {
		rcu_read_unlock();
		return;
	}
	for (j = 0; j < XRX500_DCDP_MAX_NETDEVS; j++) {
		struct net_device *cand = smp_load_acquire(&p->netdevs[j].ndev);
		xrx500_dcdp_stats_fn stats_fn = READ_ONCE(p->netdevs[j].account_stats);

		if (cand && stats_fn)
			stats_fn(cand, subif_id, is_tx, update_netdev, pkts, bytes);
	}
	rcu_read_unlock();
}

u32 xrx500_dcdp_get_hw_tx_pkts(struct xrx500_dcdp_port *port)
{
	struct xrx500_cbm *priv;
	u32 dqpc = 0;

	if (!port)
		return 0;

	rcu_read_lock();
	priv = xrx500_dcdp_get_cbm();
	if (priv && smp_load_acquire(&port->active))
		dqpc = cbm_r32(priv->dqm, XRX500_DQM_CPU_DQPC_OFF +
			       port->tmu_port * XRX500_DQM_CPU_STRIDE);
	rcu_read_unlock();
	return dqpc;
}
EXPORT_SYMBOL_GPL(xrx500_dcdp_get_hw_tx_pkts);

void xrx500_dcdp_sta_authorized(struct xrx500_dcdp_port *port,
				struct net_device *ndev, const u8 *mac,
				u16 subif_id)
{
	if (!port || !ndev || !mac || !READ_ONCE(port->active) ||
	    !is_valid_ether_addr(mac))
		return;
	xrx500_pae_l2_queue(XRX500_L2_EVT_ADD, ndev, mac);
}
EXPORT_SYMBOL_GPL(xrx500_dcdp_sta_authorized);

void xrx500_dcdp_flush_subif(struct xrx500_dcdp_port *port, u16 subif_id)
{
	if (!port || !READ_ONCE(port->active))
		return;
	xrx500_pae_ft_flush_ep_subif((u8)port->ep_id, subif_id, false, true);
}
EXPORT_SYMBOL_GPL(xrx500_dcdp_flush_subif);

/*
 * Slow-path CPU -> Wi-Fi TX through CBM EQM CPU port -> QIDT(ep_id) ->
 * TMU q32/q38 -> DQM4/DQM24 -> WAV500 tx_in ring.
 */
int xrx500_dcdp_xmit(struct xrx500_dcdp_port *port, u16 subif_id,
		     struct sk_buff *skb)
{
	struct xrx500_cbm *priv;
	unsigned long flags;
	u32 seg_pa = 0;
	u32 data_pa, total, dw1, dw3, desc, pid;
	u8 *buf;
	int ret;

	if (!port || !skb)
		return -EINVAL;

	/* Hold an explicit RCU read-side critical section so any caller
	 * (even outside BH/ndo_start_xmit) is ordered with synchronize_net()
	 * in xrx500_cbm_remove() / xrx500_dcdp_unregister_radio() /
	 * xrx500_dcdp_reset_port().
	 */
	rcu_read_lock();
	priv = xrx500_dcdp_get_cbm();
	if (!priv || !smp_load_acquire(&port->active)) {
		rcu_read_unlock();
		return -EINVAL;
	}

	total = max_t(u32, skb->len, ETH_ZLEN);
	if (XRX500_CBM_TX_OFFSET + total > XRX500_CBM_STD_SEG_SIZE) {
		atomic64_inc(&port->tx_drops);
		ret = -EMSGSIZE;
		goto out_unlock;
	}

	local_irq_save(flags);
	pid = raw_smp_processor_id();
	if (pid >= CBM_CPU_PORT_NUM)
		pid = 0;
	buf = xrx500_cbm_seg_get(priv, pid, &seg_pa);
	local_irq_restore(flags);

	if (!buf) {
		atomic64_inc(&port->tx_drops);
		ret = seg_pa ? -EIO : -EBUSY;
		goto out_unlock;
	}

	if (skb_is_nonlinear(skb)) {
		if (unlikely(skb_copy_bits(skb, 0, buf + XRX500_CBM_TX_OFFSET,
					   skb->len))) {
			local_irq_save(flags);
			pid = raw_smp_processor_id();
			if (pid >= CBM_CPU_PORT_NUM)
				pid = 0;
			xrx500_cbm_seg_put(priv, pid, seg_pa);
			local_irq_restore(flags);
			atomic64_inc(&port->tx_drops);
			ret = -EFAULT;
			goto out_unlock;
		}
	} else {
		memcpy(buf + XRX500_CBM_TX_OFFSET, skb->data, skb->len);
	}
	if (skb->len < ETH_ZLEN)
		memset(buf + XRX500_CBM_TX_OFFSET + skb->len, 0,
		       ETH_ZLEN - skb->len);

	dma_cache_wback((unsigned long)(buf + XRX500_CBM_TX_OFFSET), total);
	data_pa = seg_pa + XRX500_CBM_TX_OFFSET;

	dw1 = ((port->ep_id << CBM_TXD_DW1_EP_SHIFT) & CBM_TXD_DW1_EP_MASK) |
	      (CBM_TXD_DW1_COLOR_GREEN << CBM_TXD_DW1_COLOR_SHIFT);
	dw3 = CBM_TXD_DW3_SOP | CBM_TXD_DW3_EOP |
	      ((data_pa & 0x7U) << CBM_TXD_DW3_BYTE_OFF_SHIFT) |
	      (total & CBM_TXD_DW3_LEN_MASK);

	local_irq_save(flags);
	pid = raw_smp_processor_id();
	if (pid >= CBM_CPU_PORT_NUM)
		pid = 0;
	desc = eqm_cpu_off(pid, CBM_EQM_IGP_DESC0);
	cbm_w32(priv->eqm, desc + 0x0, (u32)subif_id);
	cbm_w32(priv->eqm, desc + 0x4, dw1);
	cbm_w32(priv->eqm, desc + 0x8, data_pa & ~0x7U);
	wmb();
	cbm_w32(priv->eqm, desc + 0xc, dw3);
	wmb();
	local_irq_restore(flags);

	atomic64_inc(&port->tx_pkts);
	rcu_read_unlock();
	dev_consume_skb_any(skb);
	return 0;

out_unlock:
	rcu_read_unlock();
	return ret;
}
EXPORT_SYMBOL_GPL(xrx500_dcdp_xmit);

static bool xrx500_dcdp_eth_is_eapol(const u8 *eth_data, unsigned int eth_len)
{
	__be16 proto;
	unsigned int off = 2 * ETH_ALEN;

	if (eth_len < ETH_HLEN)
		return false;
	memcpy(&proto, eth_data + off, sizeof(proto));
	while ((proto == htons(ETH_P_8021Q) || proto == htons(ETH_P_8021AD)) &&
	       off + 4 + sizeof(proto) <= eth_len) {
		off += 4;
		memcpy(&proto, eth_data + off, sizeof(proto));
	}
	return proto == htons(ETH_P_PAE);
}

/*
 * Slow-path Wi-Fi -> CPU RX demux for PAE-miss frames arriving on GSWIP-R
 * shared CPU RX with sppid == 8 (WLAN0) or sppid == 9 (WLAN1).
 *
 * Returns the target VAP net_device (caller strips PMAC_RX_HDR_LEN before
 * eth_type_trans), or NULL if no DCDP netdev is active for this sppid.
 */
static struct net_device *xrx500_dcdp_rx_demux(u8 sppid, const u8 *eth_data,
					       unsigned int eth_len)
{
	struct xrx500_dcdp_port *p;
	const struct ethhdr *eh;
	struct net_device *cand;
	int j;

	if (sppid < XRX500_DCDP_EP_WLAN0 ||
	    sppid > XRX500_DCDP_EP_WLAN1 ||
	    eth_len < ETH_HLEN)
		return NULL;

	p = &xrx500_dcdp_ports[sppid - XRX500_DCDP_EP_WLAN0];
	if (!READ_ONCE(p->active))
		return NULL;

	eh = (const struct ethhdr *)eth_data;

	/*
	 * Pass 1: match source STA MAC against VAP station tables first so a
	 * guest-VAP STA targeting another VAP's MAC cannot bypass bridge/VAP
	 * isolation. For registered but unauthorized STAs (-EACCES), allow
	 * 802.1X EAPOL (for 4-way handshake M2/M4 on DC_MODE_0 rx_out) to
	 * reach the STA's own VAP and drop all other data frames immediately.
	 */
	for (j = 0; j < XRX500_DCDP_MAX_NETDEVS; j++) {
		xrx500_dcdp_get_subif_fn get_subif;
		u16 sid = 0;
		int ret;

		cand = smp_load_acquire(&p->netdevs[j].ndev);
		get_subif = READ_ONCE(p->netdevs[j].get_subif);
		if (!cand || !get_subif)
			continue;
		ret = get_subif(cand, eh->h_source, &sid, true);
		if (ret == 0) {
			xrx500_dcdp_stats_fn stats_fn = READ_ONCE(p->netdevs[j].account_stats);

			atomic64_inc(&p->rx_slow_pkts);
			if (stats_fn)
				stats_fn(cand, sid, false, false, 1, eth_len);
			return cand;
		}
		if (ret == -EACCES) {
			if (xrx500_dcdp_eth_is_eapol(eth_data, eth_len)) {
				atomic64_inc(&p->rx_slow_pkts);
				return cand;
			}
			return NULL;
		}
	}

	/* Pass 2: exact destination MAC match (e.g. 4-addr / bridge-behind-STA) */
	for (j = 0; j < XRX500_DCDP_MAX_NETDEVS; j++) {
		cand = smp_load_acquire(&p->netdevs[j].ndev);
		if (cand && ether_addr_equal(eh->h_dest, cand->dev_addr)) {
			atomic64_inc(&p->rx_slow_pkts);
			return cand;
		}
	}

	/* Fallback: primary VAP bound to this radio */
	cand = smp_load_acquire(&p->dev);
	if (cand)
		atomic64_inc(&p->rx_slow_pkts);
	return cand;
}

void xrx500_dcdp_debug_info(struct xrx500_dcdp_port *port, u64 out[16])
{
	struct xrx500_cbm *priv = xrx500_dcdp_get_cbm();
	u32 umt_hw[8], umt_sw[8];
	u32 off;

	if (!out)
		return;
	memset(out, 0, sizeof(u64) * 16);
	if (!priv || !port || !READ_ONCE(port->active))
		return;

	off = port->tmu_port * XRX500_DQM_CPU_STRIDE;
	out[0] = cbm_r32(priv->dqm, XRX500_DQM_CPU_CFG_OFF + off);
	out[1] = cbm_r32(priv->dqm, XRX500_DQM_CPU_DQPC_OFF + off);
	out[2] = cbm_r32(priv->dqm, XRX500_DQM_CPU_DPTR_OFF + off);
	out[3] = cbm_r32(priv->dqm, XRX500_DQM_CPU_BPRC_OFF + off);
	out[4] = (u64)ltq_dma_chan_get_curr_desc_addr(port->dma_ch);
	out[5] = (u64)atomic64_read(&port->tx_pkts);
	out[6] = (u64)atomic64_read(&port->tx_drops);
	out[7] = (u64)atomic64_read(&port->rx_slow_pkts);

	xrx500_umt_debug_info(port->umt_id, umt_hw);
	xrx500_umt_sw_debug(port->umt_id, umt_sw);
	out[8]  = umt_hw[0]; /* MCPY_GCTRL */
	out[9]  = umt_hw[1]; /* UMT_TRG_MUX */
	out[10] = umt_hw[2]; /* UMT_DEST */
	out[11] = umt_hw[6]; /* UMT_MSG0 */
	out[12] = umt_sw[1]; /* sw dq_idx */
	out[13] = umt_sw[3]; /* sw_writes */
	out[14] = umt_sw[6]; /* sw_total_pkts */
	out[15] = umt_sw[5]; /* sw_last_dqpc */
}
EXPORT_SYMBOL_GPL(xrx500_dcdp_debug_info);

#endif /* __XRX500_CBM_DCDP_H */
