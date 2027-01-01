// SPDX-License-Identifier: GPL-2.0-only
/*
 * GRX500 User Message Timer (UMT / mcpy@a2800000) hardware+software sync helper.
 *
 * Implements vendor hybrid UMT (CONFIG_LTQ_UMT_EXPAND_MODE + SW MSG1):
 *  - HW UMT MSG0: DMA1TX channel completions -> PCIe BAR0 rx_ring.in_counter_addr
 *  - SW UMT MSG1: 200 us hrtimer reading CBM DQM DQPC -> PCIe BAR0 tx_ring.in_counter_addr
 *
 * Programs the CM GCR_REG0 IOCU1 window (0xa0000000 / 128 MiB) on demand and
 * validates SSX7 accessibility with get_dbe() before touching MCPY registers.
 */

#include <linux/bitops.h>
#include <linux/clk.h>
#include <linux/errno.h>
#include <linux/hrtimer.h>
#include <linux/interrupt.h>
#include <linux/io.h>
#include <linux/ktime.h>
#include <linux/limits.h>
#include <linux/module.h>
#include <linux/moduleparam.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/rcupdate.h>
#include <linux/spinlock.h>
#include <linux/xrx500_umt.h>
#include <asm/mipsregs.h>
#include <asm/paccess.h>

#include "dma/lantiq_dmax.h"

#define GRX500_CM_GCR_PHYS		0x12300000U
#define GRX500_CM_GCR_SIZE		0x1000U
#define GRX500_CM_GCR_CONFIG		0x000U
#define GRX500_CM_GCR_REG0_BASE		0x090U
#define GRX500_CM_GCR_REG0_MASK		0x098U
#define GRX500_CM_GCR_CMTGT_IOCU1	0x3U

#define GRX500_MCPY_INT_MASK		0x080U
#define GRX500_MCPY_INTERNAL_INT_MASK	0x084U
#define GRX500_MCPY_INT_EN		0x088U
#define GRX500_MCPY_INTERNAL_INT_EN	0x08cU
#define GRX500_MCPY_UMT_SW_MODE		0x094U
#define GRX500_MCPY_UMT_PERD		0x0dcU
#define GRX500_MCPY_UMT_TRG_MUX		0x0e0U
#define GRX500_MCPY_UMT_CNT_CTRL	0x0e4U
#define GRX500_MCPY_GCTRL		0x200U
#define GRX500_MCPY_UMT_MSG(x)		(0x220U + (x) * 4U)
#define GRX500_MCPY_UMT_DEST		0x230U
#define GRX500_MCPY_MIPS_CFG(x)		(0x240U + (x) * 0x10U)
#define GRX500_MCPY_UMT_XBASE		0x400U
#define GRX500_MCPY_UMT_XOFFSET		0x100U
#define GRX500_MCPY_UMT_XMSG(x)		((x) * 4U)
#define GRX500_MCPY_UMT_XPERIOD		0x020U
#define GRX500_MCPY_UMT_XDEST		0x030U
#define GRX500_MCPY_UMT_XSW_MODE	0x034U

#define GRX500_MCPY_X_ADDR(id, off) \
	(GRX500_MCPY_UMT_XBASE + ((id) - 1U) * GRX500_MCPY_UMT_XOFFSET + (off))

/* Vendor GRX500 NGI/XBAR clock default (200 MHz) if clk_get_rate returns 0 */
#define GRX500_UMT_DEFAULT_CLK_HZ	200000000U

/* Vendor MCPY DMA3 port definitions (DMA3 ch 12..27) */
#define GRX500_MCPY_PORTS_NUM		8U
#define GRX500_MCPY_DMA_RX_CID		12U
#define GRX500_MCPY_DMA_TX_CID		13U
#define GRX500_MCPY_DBASE		0x10600U
#define GRX500_MCPY_DBASE_OFFSET	0x100U
#define GRX500_MCPY_DMA_DESC_SIZE	8U

static bool umt_byte_swap;
module_param(umt_byte_swap, bool, 0444);
MODULE_PARM_DESC(umt_byte_swap,
		 "Enable HW UMT byte swap (MCPY_GCTRL bit 28) on BE MIPS (default 0)");

static unsigned int umt_sw_idle_us = 2000;
module_param(umt_sw_idle_us, uint, 0644);
MODULE_PARM_DESC(umt_sw_idle_us,
		 "Idle SW UMT MSG1 polling period in us (0=fixed period_us, max 10000, default 2000)");

#define GRX500_UMT_SW_IDLE_STAGE1_TICKS	250U	/* ~50 ms at 200 us before 1 ms backoff */
#define GRX500_UMT_SW_IDLE_STAGE2_TICKS	450U	/* +~200 ms at 1 ms before idle_us backoff */
#define GRX500_UMT_SW_IDLE_MAX_US	10000U

struct xrx500_umt_port {
	spinlock_t lock;
	u32 umt_pid;
	u32 ep_id;
	u32 cbm_pid;
	u32 dma_cid;
	u32 dst_phys;
	u32 period_us;
	enum xrx500_umt_mode umt_mode;
	bool enabled;
	void __iomem *dqpc_reg;
	void __iomem *dst_iomem;
	u32 dst_mapped_phys;
	u32 dq_idx;
	u32 sw_ticks;
	u32 sw_writes;
	u32 sw_last_cnt;
	u32 sw_last_dqpc;
	u32 sw_total_pkts;
	u32 sw_idle_ticks;
	struct hrtimer sw_timer;
	bool sw_timer_init;
};

struct xrx500_umt_ctx {
	struct device *dev;
	void __iomem *base;
	struct clk *toe_clk;
	struct clk *mpe_clk;
	u32 clk_mhz;
	spinlock_t lock;
	phys_addr_t phybase;
	u32 mcpy_port_map;
	u32 mcpy_rx_ch[GRX500_MCPY_PORTS_NUM];
	u32 mcpy_tx_ch[GRX500_MCPY_PORTS_NUM];
	struct xrx500_umt_port ports[XRX500_UMT_PORTS_NUM];
};

static struct xrx500_umt_ctx *g_umt_ctx;

static inline u32 xrx500_umt_read(struct xrx500_umt_ctx *ctx, u32 reg)
{
	return __raw_readl(ctx->base + reg);
}

static inline void xrx500_umt_write(struct xrx500_umt_ctx *ctx, u32 reg, u32 val)
{
	wmb();
	__raw_writel(val, ctx->base + reg);
}

static void xrx500_umt_hw_set_mode(struct xrx500_umt_ctx *ctx, u32 id,
				   enum xrx500_umt_mode mode)
{
	unsigned long flags;
	u32 val, off;

	spin_lock_irqsave(&ctx->lock, flags);
	if (!id) {
		val = xrx500_umt_read(ctx, GRX500_MCPY_GCTRL) & ~BIT(1);
		val |= ((u32)mode & 1U) << 1;
	} else {
		off = 16U + (id - 1U) * 3U;
		val = xrx500_umt_read(ctx, GRX500_MCPY_GCTRL) & ~BIT(off);
		val |= ((u32)mode & 1U) << off;
	}
	xrx500_umt_write(ctx, GRX500_MCPY_GCTRL, val);
	spin_unlock_irqrestore(&ctx->lock, flags);
}

static void xrx500_umt_hw_set_msgmode(struct xrx500_umt_ctx *ctx, u32 id,
				      enum xrx500_umt_msg_mode msg_mode)
{
	u32 reg = id ? GRX500_MCPY_X_ADDR(id, GRX500_MCPY_UMT_XSW_MODE) :
		       GRX500_MCPY_UMT_SW_MODE;

	xrx500_umt_write(ctx, reg, (u32)msg_mode);
}

static void xrx500_umt_hw_set_period(struct xrx500_umt_ctx *ctx, u32 id,
				     u32 period_us)
{
	u32 reg = id ? GRX500_MCPY_X_ADDR(id, GRX500_MCPY_UMT_XPERIOD) :
		       GRX500_MCPY_UMT_PERD;

	xrx500_umt_write(ctx, reg, period_us * ctx->clk_mhz);
}

static void xrx500_umt_hw_set_dst(struct xrx500_umt_ctx *ctx, u32 id,
				  u32 dst_phys)
{
	u32 reg = id ? GRX500_MCPY_X_ADDR(id, GRX500_MCPY_UMT_XDEST) :
		       GRX500_MCPY_UMT_DEST;

	xrx500_umt_write(ctx, reg, dst_phys);
}

static void xrx500_umt_hw_set_mux(struct xrx500_umt_ctx *ctx, u32 id,
				  u32 cbm_pid, u32 dma_cid)
{
	u32 val = xrx500_umt_read(ctx, GRX500_MCPY_UMT_TRG_MUX);

	val &= ~(0x000f000fU << (id * 4U));
	val |= ((dma_cid & 0xfU) << (id * 4U)) |
	       ((cbm_pid & 0xfU) << (16U + id * 4U));
	xrx500_umt_write(ctx, GRX500_MCPY_UMT_TRG_MUX, val);
}

static void xrx500_umt_hw_enable(struct xrx500_umt_ctx *ctx, u32 id,
				 bool enable)
{
	unsigned long flags;
	u32 val, off;

	spin_lock_irqsave(&ctx->lock, flags);
	if (!id) {
		val = xrx500_umt_read(ctx, GRX500_MCPY_GCTRL) & ~BIT(2);
		if (enable)
			val |= BIT(2);
	} else {
		off = 17U + (id - 1U) * 3U;
		val = xrx500_umt_read(ctx, GRX500_MCPY_GCTRL) & ~BIT(off);
		if (enable)
			val |= BIT(off);
	}
	xrx500_umt_write(ctx, GRX500_MCPY_GCTRL, val);
	spin_unlock_irqrestore(&ctx->lock, flags);
}

static void xrx500_umt_hw_reset_cnt(struct xrx500_umt_ctx *ctx, u32 id,
				    enum xrx500_umt_mode mode)
{
	/* Toggle mode while disabled to reset internal UMT counter */
	xrx500_umt_hw_enable(ctx, id, false);
	xrx500_umt_hw_set_mode(ctx, id,
			       mode == XRX500_UMT_SELFCNT_MODE ?
			       XRX500_UMT_USER_MODE : XRX500_UMT_SELFCNT_MODE);
	xrx500_umt_hw_set_mode(ctx, id, mode);
}

static enum hrtimer_restart xrx500_umt_sw_timer_cb(struct hrtimer *t)
{
	struct xrx500_umt_port *port = container_of(t, struct xrx500_umt_port,
						    sw_timer);
	void __iomem *dqpc_reg = READ_ONCE(port->dqpc_reg);
	void __iomem *dst_iomem = READ_ONCE(port->dst_iomem);
	u32 base_us = READ_ONCE(port->period_us);
	u32 idle_max_us = READ_ONCE(umt_sw_idle_us);
	u32 dq_ptr, dq_cnt, next_us;

	if (!READ_ONCE(port->enabled) || !dqpc_reg || !dst_iomem)
		return HRTIMER_NORESTART;

	if (!base_us)
		base_us = 200U;
	if (idle_max_us > GRX500_UMT_SW_IDLE_MAX_US)
		idle_max_us = GRX500_UMT_SW_IDLE_MAX_US;

	dq_ptr = __raw_readl(dqpc_reg);
	dq_cnt = dq_ptr - port->dq_idx;
	if (dq_cnt > 32U)
		dq_cnt = 32U;
	if (dq_cnt) {
		/*
		 * Blue Cave PCIe outbound swap is 0, so CPU BAR0 writes must
		 * be little-endian (matching wav500_w32() = writel()).
		 */
		writel(dq_cnt, dst_iomem);
		port->dq_idx += dq_cnt;
		port->sw_writes++;
		port->sw_last_cnt = dq_cnt;
		port->sw_total_pkts += dq_cnt;
		port->sw_idle_ticks = 0;
		next_us = base_us;
	} else if (idle_max_us <= base_us) {
		port->sw_idle_ticks = 0;
		next_us = base_us;
	} else {
		if (port->sw_idle_ticks < GRX500_UMT_SW_IDLE_STAGE2_TICKS)
			port->sw_idle_ticks++;
		if (port->sw_idle_ticks < GRX500_UMT_SW_IDLE_STAGE1_TICKS) {
			next_us = base_us;
		} else if (port->sw_idle_ticks < GRX500_UMT_SW_IDLE_STAGE2_TICKS) {
			if (base_us > U32_MAX / 5U)
				next_us = idle_max_us;
			else
				next_us = min(idle_max_us,
					      max(base_us * 5U, 1000U));
		} else {
			next_us = idle_max_us;
		}
	}
	port->sw_last_dqpc = dq_ptr;
	port->sw_ticks++;

	hrtimer_forward_now(t, ns_to_ktime((u64)next_us * 1000ULL));
	return HRTIMER_RESTART;
}

int xrx500_umt_request(u32 ep_id, u32 cbm_pid, u32 *dma_ctrlid,
		       u32 *dma_cid, u32 *umt_id)
{
	struct xrx500_umt_ctx *ctx = READ_ONCE(g_umt_ctx);
	struct xrx500_umt_port *port;
	unsigned long flags;
	int pid;

	if (!ctx)
		return -ENODEV;
	if (!ep_id || cbm_pid >= XRX500_UMT_PORTS_NUM ||
	    !dma_ctrlid || !dma_cid || !umt_id)
		return -EINVAL;

	/*
	 * Pin UMT port index to cbm_pid (0 -> UMT0/DMA1TX ch 7 for EP 8,
	 * 1 -> UMT1/DMA1TX ch 8 for EP 9) so parallel radio bring-up never
	 * swaps DMA1TX channels against GSWIP-R's static chan->EP ingress map.
	 * Lock hierarchy across all UMT ops is strictly port->lock -> ctx->lock.
	 */
	pid = (int)cbm_pid;
	port = &ctx->ports[pid];
	spin_lock_irqsave(&port->lock, flags);
	if (port->ep_id && port->ep_id != ep_id) {
		spin_unlock_irqrestore(&port->lock, flags);
		return -EBUSY;
	}

	port->ep_id = ep_id;
	port->cbm_pid = cbm_pid;
	spin_lock(&ctx->lock);
	xrx500_umt_hw_set_mux(ctx, port->umt_pid, port->cbm_pid, port->dma_cid);
	spin_unlock(&ctx->lock);
	*dma_ctrlid = DMA1TX;
	*dma_cid = port->dma_cid;
	*umt_id = port->umt_pid;
	spin_unlock_irqrestore(&port->lock, flags);

	return 0;
}
EXPORT_SYMBOL_GPL(xrx500_umt_request);

void xrx500_umt_sw_set_dqpc(u32 umt_id, void __iomem *dqpc_reg)
{
	struct xrx500_umt_ctx *ctx = READ_ONCE(g_umt_ctx);
	struct xrx500_umt_port *port;
	unsigned long flags;

	if (!ctx || umt_id >= XRX500_UMT_PORTS_NUM)
		return;
	port = &ctx->ports[umt_id];
	if (READ_ONCE(port->sw_timer_init))
		hrtimer_cancel(&port->sw_timer);
	spin_lock_irqsave(&port->lock, flags);
	WRITE_ONCE(port->dqpc_reg, dqpc_reg);
	port->dq_idx = dqpc_reg ? __raw_readl(dqpc_reg) : 0;
	port->sw_ticks = 0;
	port->sw_writes = 0;
	port->sw_last_cnt = 0;
	port->sw_last_dqpc = port->dq_idx;
	port->sw_total_pkts = 0;
	port->sw_idle_ticks = 0;
	if (!port->sw_timer_init) {
		hrtimer_setup(&port->sw_timer, xrx500_umt_sw_timer_cb,
			      CLOCK_MONOTONIC, HRTIMER_MODE_REL);
		WRITE_ONCE(port->sw_timer_init, true);
	}
	spin_unlock_irqrestore(&port->lock, flags);
}
EXPORT_SYMBOL_GPL(xrx500_umt_sw_set_dqpc);

int xrx500_umt_set_mode(u32 umt_id, u32 ep_id, enum xrx500_umt_mode umt_mode,
			enum xrx500_umt_msg_mode msg_mode, u32 phy_dst,
			u32 period_us, bool enable)
{
	struct xrx500_umt_ctx *ctx = READ_ONCE(g_umt_ctx);
	struct xrx500_umt_port *port;
	void __iomem *old_iomem = NULL;
	void __iomem *new_iomem = NULL;
	/*
	 * Hybrid UMT layout:
	 *  - phy_dst + 0: HW UMT MSG0 (DMA1TX ch 7/8 -> rx_ring.doorbell_off)
	 *  - phy_dst + 4: SW UMT MSG1 (CBM DQM4/24 DQPC -> tx_ring.doorbell_off)
	 */
	u32 sw_pa;
	unsigned long flags;
	bool need_map, cancel_timer;

	if (!ctx)
		return -ENODEV;
	if (umt_id >= XRX500_UMT_PORTS_NUM || !phy_dst || !period_us ||
	    phy_dst > U32_MAX - 4U || period_us > U32_MAX / ctx->clk_mhz)
		return -EINVAL;
	sw_pa = phy_dst + 4U;

	port = &ctx->ports[umt_id];
	if (!ep_id || READ_ONCE(port->ep_id) != ep_id)
		return -EINVAL;

	/* Map new SW doorbell target BEFORE stopping any running SW timer so
	 * an -ENOMEM failure never leaves an enabled port without its timer.
	 */
	spin_lock_irqsave(&port->lock, flags);
	need_map = port->dqpc_reg && port->dst_mapped_phys != sw_pa;
	spin_unlock_irqrestore(&port->lock, flags);

	if (need_map) {
		new_iomem = ioremap(sw_pa, 4);
		if (!new_iomem)
			return -ENOMEM;
	}

	/* Detach old_iomem and pause SW timer under port->lock, then cancel
	 * any in-flight hrtimer callback BEFORE unmapping old_iomem.
	 */
	spin_lock_irqsave(&port->lock, flags);
	if (port->ep_id != ep_id) {
		spin_unlock_irqrestore(&port->lock, flags);
		if (new_iomem)
			iounmap(new_iomem);
		return -EINVAL;
	}
	WRITE_ONCE(port->enabled, false);
	if (new_iomem) {
		old_iomem = port->dst_iomem;
		WRITE_ONCE(port->dst_iomem, new_iomem);
		port->dst_mapped_phys = sw_pa;
	}
	cancel_timer = port->sw_timer_init;
	spin_unlock_irqrestore(&port->lock, flags);

	if (cancel_timer)
		hrtimer_cancel(&port->sw_timer);
	if (old_iomem)
		iounmap(old_iomem);

	spin_lock_irqsave(&port->lock, flags);
	if (port->ep_id != ep_id) {
		spin_unlock_irqrestore(&port->lock, flags);
		return -EINVAL;
	}

	xrx500_umt_hw_reset_cnt(ctx, umt_id, umt_mode);
	port->umt_mode = umt_mode;
	port->dst_phys = phy_dst;
	WRITE_ONCE(port->period_us, period_us);
	port->sw_idle_ticks = 0;
	WRITE_ONCE(port->enabled, enable);

	xrx500_umt_hw_set_msgmode(ctx, umt_id, msg_mode);
	xrx500_umt_hw_set_dst(ctx, umt_id, phy_dst);
	xrx500_umt_hw_set_period(ctx, umt_id, period_us);
	xrx500_umt_hw_enable(ctx, umt_id, enable);
	if (port->dqpc_reg && enable && port->sw_timer_init)
		hrtimer_start(&port->sw_timer,
			      ns_to_ktime((u64)period_us * 1000ULL),
			      HRTIMER_MODE_REL);
	dev_info(ctx->dev,
		 "UMT%u configured (%s): ep=%u cbm_pid=%u dma_cid=%u dst=0x%08x sw_dst=0x%08x period=%uus en=%u gctrl=0x%08x mux=0x%08x\n",
		 umt_id, port->dqpc_reg ? "HW+SW" : "HW",
		 ep_id, port->cbm_pid, port->dma_cid, phy_dst,
		 port->dqpc_reg ? sw_pa : 0, period_us, enable,
		 xrx500_umt_read(ctx, GRX500_MCPY_GCTRL),
		 xrx500_umt_read(ctx, GRX500_MCPY_UMT_TRG_MUX));
	spin_unlock_irqrestore(&port->lock, flags);

	return 0;
}
EXPORT_SYMBOL_GPL(xrx500_umt_set_mode);

int xrx500_umt_enable(u32 umt_id, u32 ep_id, bool enable)
{
	struct xrx500_umt_ctx *ctx = READ_ONCE(g_umt_ctx);
	struct xrx500_umt_port *port;
	unsigned long flags;

	if (!ctx)
		return -ENODEV;
	if (umt_id >= XRX500_UMT_PORTS_NUM)
		return -EINVAL;

	port = &ctx->ports[umt_id];
	if (!ep_id || READ_ONCE(port->ep_id) != ep_id)
		return -EINVAL;
	if (READ_ONCE(port->sw_timer_init))
		hrtimer_cancel(&port->sw_timer);

	spin_lock_irqsave(&port->lock, flags);
	if (port->ep_id != ep_id || !port->ep_id || !port->dst_phys) {
		spin_unlock_irqrestore(&port->lock, flags);
		return -EINVAL;
	}

	WRITE_ONCE(port->enabled, enable);
	port->sw_idle_ticks = 0;
	if (enable && port->dqpc_reg) {
		port->dq_idx = __raw_readl(port->dqpc_reg);
		port->sw_last_dqpc = port->dq_idx;
	}
	if (!enable)
		xrx500_umt_hw_reset_cnt(ctx, umt_id, port->umt_mode);
	else
		xrx500_umt_hw_enable(ctx, umt_id, true);
	if (port->dqpc_reg && enable && port->sw_timer_init)
		hrtimer_start(&port->sw_timer,
			      ns_to_ktime((u64)port->period_us * 1000ULL),
			      HRTIMER_MODE_REL);
	spin_unlock_irqrestore(&port->lock, flags);

	return 0;
}
EXPORT_SYMBOL_GPL(xrx500_umt_enable);

int xrx500_umt_release(u32 umt_id, u32 ep_id)
{
	struct xrx500_umt_ctx *ctx = READ_ONCE(g_umt_ctx);
	struct xrx500_umt_port *port;
	void __iomem *old_iomem = NULL;
	unsigned long flags;
	bool cancel_timer;

	if (!ctx)
		return -ENODEV;
	if (umt_id >= XRX500_UMT_PORTS_NUM)
		return -EINVAL;

	port = &ctx->ports[umt_id];
	if (!ep_id || READ_ONCE(port->ep_id) != ep_id)
		return -EINVAL;

	/* Disable port & detach dst_iomem under port->lock first so no
	 * concurrent xrx500_umt_enable() can re-arm the timer against
	 * old_iomem before hrtimer_cancel() + iounmap() complete.
	 */
	spin_lock_irqsave(&port->lock, flags);
	if (port->ep_id != ep_id) {
		spin_unlock_irqrestore(&port->lock, flags);
		return -EINVAL;
	}
	xrx500_umt_hw_enable(ctx, umt_id, false);
	old_iomem = port->dst_iomem;
	WRITE_ONCE(port->dst_iomem, NULL);
	port->dst_mapped_phys = 0;
	WRITE_ONCE(port->dqpc_reg, NULL);
	port->ep_id = 0;
	port->cbm_pid = 0;
	port->dst_phys = 0;
	WRITE_ONCE(port->period_us, 0);
	port->sw_idle_ticks = 0;
	WRITE_ONCE(port->enabled, false);
	cancel_timer = port->sw_timer_init;
	spin_unlock_irqrestore(&port->lock, flags);

	if (cancel_timer)
		hrtimer_cancel(&port->sw_timer);
	if (old_iomem)
		iounmap(old_iomem);
	return 0;
}
EXPORT_SYMBOL_GPL(xrx500_umt_release);

void xrx500_umt_debug_info(u32 umt_id, u32 out[8])
{
	struct xrx500_umt_ctx *ctx = READ_ONCE(g_umt_ctx);

	if (!out)
		return;
	if (!ctx || umt_id >= XRX500_UMT_PORTS_NUM) {
		memset(out, 0, sizeof(u32) * 8);
		return;
	}
	out[0] = xrx500_umt_read(ctx, GRX500_MCPY_GCTRL);
	out[1] = xrx500_umt_read(ctx, GRX500_MCPY_UMT_TRG_MUX);
	out[2] = xrx500_umt_read(ctx, umt_id ?
				 GRX500_MCPY_X_ADDR(umt_id, GRX500_MCPY_UMT_XDEST) :
				 GRX500_MCPY_UMT_DEST);
	out[3] = xrx500_umt_read(ctx, umt_id ?
				 GRX500_MCPY_X_ADDR(umt_id, GRX500_MCPY_UMT_XPERIOD) :
				 GRX500_MCPY_UMT_PERD);
	out[4] = xrx500_umt_read(ctx, umt_id ?
				 GRX500_MCPY_X_ADDR(umt_id, GRX500_MCPY_UMT_XSW_MODE) :
				 GRX500_MCPY_UMT_SW_MODE);
	out[5] = xrx500_umt_read(ctx, GRX500_MCPY_UMT_CNT_CTRL);
	out[6] = xrx500_umt_read(ctx, umt_id ?
				 GRX500_MCPY_X_ADDR(umt_id, GRX500_MCPY_UMT_XMSG(0)) :
				 GRX500_MCPY_UMT_MSG(0));
	out[7] = xrx500_umt_read(ctx, umt_id ?
				 GRX500_MCPY_X_ADDR(umt_id, GRX500_MCPY_UMT_XMSG(1)) :
				 GRX500_MCPY_UMT_MSG(1));
}
EXPORT_SYMBOL_GPL(xrx500_umt_debug_info);

void xrx500_umt_sw_debug(u32 umt_id, u32 out[8])
{
	struct xrx500_umt_ctx *ctx = READ_ONCE(g_umt_ctx);
	struct xrx500_umt_port *port;

	if (!out)
		return;
	if (!ctx || umt_id >= XRX500_UMT_PORTS_NUM) {
		memset(out, 0, sizeof(u32) * 8);
		return;
	}
	port = &ctx->ports[umt_id];
	out[0] = READ_ONCE(port->enabled);
	out[1] = READ_ONCE(port->dq_idx);
	out[2] = READ_ONCE(port->sw_ticks);
	out[3] = READ_ONCE(port->sw_writes);
	out[4] = READ_ONCE(port->sw_last_cnt);
	out[5] = READ_ONCE(port->sw_last_dqpc);
	out[6] = READ_ONCE(port->sw_total_pkts);
	out[7] = READ_ONCE(port->dst_mapped_phys);
}
EXPORT_SYMBOL_GPL(xrx500_umt_sw_debug);

static int xrx500_umt_enable_iocu1_window(struct device *dev)
{
	void __iomem *gcr;
	u32 cfg, base, mask;

	gcr = ioremap(GRX500_CM_GCR_PHYS, GRX500_CM_GCR_SIZE);
	if (!gcr)
		return -ENOMEM;

	if (get_dbe(cfg, (u32 __iomem *)(gcr + GRX500_CM_GCR_CONFIG)) ||
	    cfg == 0 || cfg == 0xffffffffU) {
		dev_err(dev, "CM GCR @ 0x%08x unreadable (cfg=0x%08x)\n",
			GRX500_CM_GCR_PHYS, cfg);
		iounmap(gcr);
		return -ENODEV;
	}

	base = __raw_readl(gcr + GRX500_CM_GCR_REG0_BASE);
	mask = __raw_readl(gcr + GRX500_CM_GCR_REG0_MASK);
	if (base != 0xa0000000U ||
	    mask != (0xf8000000U | GRX500_CM_GCR_CMTGT_IOCU1)) {
		__raw_writel(0xa0000000U, gcr + GRX500_CM_GCR_REG0_BASE);
		wmb();
		__raw_writel(0xf8000000U | GRX500_CM_GCR_CMTGT_IOCU1,
			     gcr + GRX500_CM_GCR_REG0_MASK);
		wmb();
		base = __raw_readl(gcr + GRX500_CM_GCR_REG0_BASE);
		mask = __raw_readl(gcr + GRX500_CM_GCR_REG0_MASK);
		dev_info(dev,
			 "CM GCR_REG0 programmed for SSX7 IOCU1 (cfg=0x%08x base=0x%08x mask=0x%08x)\n",
			 cfg, base, mask);
	}
	iounmap(gcr);
	return 0;
}

static void xrx500_umt_cleanup_mcpy_dma(struct xrx500_umt_ctx *ctx)
{
	u32 pid;

	for (pid = 0; pid < GRX500_MCPY_PORTS_NUM; pid++) {
		if (!(ctx->mcpy_port_map & BIT(pid)))
			continue;
		if (ltq_dma_chan_off(ctx->mcpy_rx_ch[pid]) &&
		    ltq_dma_chan_reset(ctx->mcpy_rx_ch[pid])) {
			dev_err(ctx->dev,
				"mcpy pid=%u rx ch failed to stop/reset; skipping free\n",
				pid);
		} else {
			ltq_dma_chan_desc_clear(ctx->mcpy_rx_ch[pid]);
			ltq_free_dma(ctx->mcpy_rx_ch[pid]);
		}
		if (ltq_dma_chan_off(ctx->mcpy_tx_ch[pid]) &&
		    ltq_dma_chan_reset(ctx->mcpy_tx_ch[pid])) {
			dev_err(ctx->dev,
				"mcpy pid=%u tx ch failed to stop/reset; skipping free\n",
				pid);
		} else {
			ltq_dma_chan_desc_clear(ctx->mcpy_tx_ch[pid]);
			ltq_free_dma(ctx->mcpy_tx_ch[pid]);
		}
	}
	ctx->mcpy_port_map = 0;
}

static int xrx500_umt_init_mcpy_dma(struct xrx500_umt_ctx *ctx)
{
	u32 pid;
	int ret;

	/* Ensure TOE/DMA3 controller is initialized before requesting channels */
	ret = hdma_ig192_toe_dma3_reset();
	if (ret)
		return ret;

	for (pid = 0; pid < GRX500_MCPY_PORTS_NUM; pid++) {
		phys_addr_t rch_dbase = ctx->phybase + GRX500_MCPY_DBASE +
					pid * GRX500_MCPY_DBASE_OFFSET;
		phys_addr_t tch_dbase = rch_dbase +
					2U * GRX500_MCPY_DMA_DESC_SIZE;
		u32 rx_ch = _DMA_C(DMA3, 0, GRX500_MCPY_DMA_RX_CID + pid * 2U);
		u32 tx_ch = _DMA_C(DMA3, 0, GRX500_MCPY_DMA_TX_CID + pid * 2U);

		ret = ltq_request_dma(rx_ch, "mcpy-rx");
		if (ret)
			goto err_cleanup;
		ret = ltq_dma_chan_desc_cfg(rx_ch, (dma_addr_t)rch_dbase, 2);
		if (ret) {
			ltq_free_dma(rx_ch);
			goto err_cleanup;
		}

		ret = ltq_request_dma(tx_ch, "mcpy-tx");
		if (ret) {
			ltq_dma_chan_desc_clear(rx_ch);
			ltq_free_dma(rx_ch);
			goto err_cleanup;
		}
		ret = ltq_dma_chan_desc_cfg(tx_ch, (dma_addr_t)tch_dbase, 2);
		if (ret) {
			ltq_free_dma(tx_ch);
			ltq_dma_chan_desc_clear(rx_ch);
			ltq_free_dma(rx_ch);
			goto err_cleanup;
		}

		ret = ltq_dma_chan_on(rx_ch);
		if (ret) {
			ltq_dma_chan_desc_clear(tx_ch);
			ltq_free_dma(tx_ch);
			ltq_dma_chan_desc_clear(rx_ch);
			ltq_free_dma(rx_ch);
			goto err_cleanup;
		}
		ret = ltq_dma_chan_on(tx_ch);
		if (ret) {
			ltq_dma_chan_desc_clear(tx_ch);
			ltq_free_dma(tx_ch);
			if (ltq_dma_chan_off(rx_ch) &&
			    ltq_dma_chan_reset(rx_ch)) {
				dev_err(ctx->dev,
					"mcpy pid=%u rx ch failed to stop/reset on unwind; skipping free\n",
					pid);
			} else {
				ltq_dma_chan_desc_clear(rx_ch);
				ltq_free_dma(rx_ch);
			}
			goto err_cleanup;
		}
		ctx->mcpy_rx_ch[pid] = rx_ch;
		ctx->mcpy_tx_ch[pid] = tx_ch;
		ctx->mcpy_port_map |= BIT(pid);
	}

	return 0;

err_cleanup:
	xrx500_umt_cleanup_mcpy_dma(ctx);
	return ret == -ENODEV ? -EPROBE_DEFER : ret;
}

static int xrx500_umt_probe(struct platform_device *pdev)
{
	struct xrx500_umt_ctx *ctx;
	struct resource *res;
	unsigned long rate = 0;
	u32 val, i;
	int ret;

	ctx = devm_kzalloc(&pdev->dev, sizeof(*ctx), GFP_KERNEL);
	if (!ctx)
		return -ENOMEM;

	ctx->dev = &pdev->dev;
	res = platform_get_resource(pdev, IORESOURCE_MEM, 0);
	if (!res)
		return -ENODEV;
	ctx->phybase = res->start;
	ctx->base = devm_ioremap_resource(&pdev->dev, res);
	if (IS_ERR(ctx->base))
		return PTR_ERR(ctx->base);

	ctx->toe_clk = devm_clk_get_optional_enabled(&pdev->dev, "toe");
	if (IS_ERR(ctx->toe_clk))
		return PTR_ERR(ctx->toe_clk);
	ctx->mpe_clk = devm_clk_get_optional_enabled(&pdev->dev, "mpe");
	if (IS_ERR(ctx->mpe_clk))
		return PTR_ERR(ctx->mpe_clk);

	if (ctx->toe_clk)
		rate = clk_get_rate(ctx->toe_clk);
	ctx->clk_mhz = rate ? max_t(u32, rate / 1000000U, 1U) :
			      (GRX500_UMT_DEFAULT_CLK_HZ / 1000000U);

	ret = xrx500_umt_enable_iocu1_window(&pdev->dev);
	if (ret)
		return ret;

	/* Verify SSX7/MCPY window responds without bus error */
	if (get_dbe(val, (u32 __iomem *)(ctx->base + GRX500_MCPY_GCTRL))) {
		dev_err(&pdev->dev,
			"MCPY @ %pa bus error on GCTRL read; disabling UMT\n",
			&ctx->phybase);
		return -ENODEV;
	}

	spin_lock_init(&ctx->lock);
	for (i = 0; i < XRX500_UMT_PORTS_NUM; i++) {
		char prop[32];
		u32 dmacid = 7U + i;

		snprintf(prop, sizeof(prop), "lantiq,umt%u-dmacid", i);
		of_property_read_u32(pdev->dev.of_node, prop, &dmacid);
		if (dmacid >= 16U) {
			dev_warn(&pdev->dev,
				 "invalid %s=%u (>=16), using default %u\n",
				 prop, dmacid, 7U + i);
			dmacid = 7U + i;
		}
		spin_lock_init(&ctx->ports[i].lock);
		ctx->ports[i].umt_pid = i;
		ctx->ports[i].dma_cid = dmacid;
	}

	/* Soft-reset MCPY/UMT engine before programming EVA SegCtl and UMT regs */
	val = xrx500_umt_read(ctx, GRX500_MCPY_GCTRL) | BIT(4);
	xrx500_umt_write(ctx, GRX500_MCPY_GCTRL, val);
	for (i = 0; i < 10000; i++) {
		if (!(xrx500_umt_read(ctx, GRX500_MCPY_GCTRL) & BIT(4)))
			break;
		cpu_relax();
	}
	if (xrx500_umt_read(ctx, GRX500_MCPY_GCTRL) & BIT(4))
		dev_warn(&pdev->dev, "MCPY soft reset timeout\n");

	/* Copy EVA SegCtl0..2 into MCPY_MIPS_CFG(0..5) */
	if (IS_ENABLED(CONFIG_EVA)) {
		u32 seg0 = read_c0_segctl0();
		u32 seg1 = read_c0_segctl1();
		u32 seg2 = read_c0_segctl2();

		xrx500_umt_write(ctx, GRX500_MCPY_MIPS_CFG(0), seg0 & 0xffffU);
		xrx500_umt_write(ctx, GRX500_MCPY_MIPS_CFG(1), (seg0 >> 16) & 0xffffU);
		xrx500_umt_write(ctx, GRX500_MCPY_MIPS_CFG(2), seg1 & 0xffffU);
		xrx500_umt_write(ctx, GRX500_MCPY_MIPS_CFG(3), (seg1 >> 16) & 0xffffU);
		xrx500_umt_write(ctx, GRX500_MCPY_MIPS_CFG(4), seg2 & 0xffffU);
		xrx500_umt_write(ctx, GRX500_MCPY_MIPS_CFG(5), (seg2 >> 16) & 0xffffU);
	}

	ret = xrx500_umt_init_mcpy_dma(ctx);
	if (ret)
		return ret;

	/* Keep MCPY/DMA3 interrupts masked; UMT runs in self-counting mode */
	xrx500_umt_write(ctx, GRX500_MCPY_INTERNAL_INT_EN, 0);
	xrx500_umt_write(ctx, GRX500_MCPY_INTERNAL_INT_MASK, 0);
	xrx500_umt_write(ctx, GRX500_MCPY_INT_EN, 0);
	xrx500_umt_write(ctx, GRX500_MCPY_INT_MASK, 0);

	/*
	 * Enable MCPY/UMT engine (BIT(0)), MCPY ports (bits 15:8), UMT expand
	 * mode (BIT(31)), and BE DW swap (BIT(29)). Byte swap (BIT(28)) matches
	 * vendor ltq_umt_expand.c (0 on BE MIPS, overridable via umt_byte_swap).
	 */
	val = xrx500_umt_read(ctx, GRX500_MCPY_GCTRL);
	val &= ~(0xffU << 8);
	val |= (ctx->mcpy_port_map << 8) | BIT(31) | BIT(29) | BIT(0);
	if (!IS_ENABLED(CONFIG_CPU_BIG_ENDIAN) || umt_byte_swap)
		val |= BIT(28);
	else
		val &= ~BIT(28);
	xrx500_umt_write(ctx, GRX500_MCPY_GCTRL, val);

	platform_set_drvdata(pdev, ctx);
	WRITE_ONCE(g_umt_ctx, ctx);

	dev_info(&pdev->dev,
		 "GRX500 UMT expand mode active (clk=%u MHz, mcpy_ports=0x%02x, gctrl=0x%08x)\n",
		 ctx->clk_mhz, ctx->mcpy_port_map,
		 xrx500_umt_read(ctx, GRX500_MCPY_GCTRL));
	return 0;
}

static void xrx500_umt_remove(struct platform_device *pdev)
{
	struct xrx500_umt_ctx *ctx = platform_get_drvdata(pdev);
	unsigned long flags;
	u32 i;

	WRITE_ONCE(g_umt_ctx, NULL);
	synchronize_rcu();
	for (i = 0; i < XRX500_UMT_PORTS_NUM; i++) {
		if (READ_ONCE(ctx->ports[i].sw_timer_init))
			hrtimer_cancel(&ctx->ports[i].sw_timer);
		if (ctx->ports[i].dst_iomem) {
			iounmap(ctx->ports[i].dst_iomem);
			ctx->ports[i].dst_iomem = NULL;
		}
		if (ctx->ports[i].enabled)
			xrx500_umt_hw_enable(ctx, i, false);
	}
	spin_lock_irqsave(&ctx->lock, flags);
	xrx500_umt_write(ctx, GRX500_MCPY_GCTRL, 0);
	spin_unlock_irqrestore(&ctx->lock, flags);
	xrx500_umt_cleanup_mcpy_dma(ctx);
}

static const struct of_device_id xrx500_umt_of_match[] = {
	{ .compatible = "lantiq,grx500-umt" },
	{ }
};
MODULE_DEVICE_TABLE(of, xrx500_umt_of_match);

static struct platform_driver xrx500_umt_driver = {
	.probe = xrx500_umt_probe,
	.remove = xrx500_umt_remove,
	.driver = {
		.name = "grx500-umt",
		.of_match_table = xrx500_umt_of_match,
		.suppress_bind_attrs = true,
	},
};
builtin_platform_driver(xrx500_umt_driver);
