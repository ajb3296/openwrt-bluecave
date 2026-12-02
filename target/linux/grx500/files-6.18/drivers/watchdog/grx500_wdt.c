// SPDX-License-Identifier: GPL-2.0-only
/*
 * Intel/Lantiq GRX350/GRX500 (xRX500) MIPS GIC Hardware Watchdog Driver.
 *
 * Drives VP0's local watchdog timer inside the MIPS Global Interrupt
 * Controller (GIC) via the redirected (Other) register block so start/ping/stop
 * work deterministically from any CPU in the 2C/4T interAptiv cluster.
 *
 * Uses second-countdown mode (TYPE=1) with WAITMODE_CNTRSTOP=0 so the counter
 * continues running during CPU idle and triggers a hardware reset on expiry.
 * Because the 32-bit GIC counter is clocked at the CPU/GIC rate (~600-667 MHz),
 * the maximum single hardware countdown is ~6.4-7.1 s; max_hw_heartbeat_ms lets
 * the Linux watchdog core transparently bridge longer userspace timeouts
 * (e.g. OpenWrt procd's default 30 s).
 */

#include <linux/bitops.h>
#include <linux/clk.h>
#include <linux/io.h>
#include <linux/math64.h>
#include <linux/mfd/syscon.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/regmap.h>
#include <linux/spinlock.h>
#include <linux/watchdog.h>
#include <asm/mips-cps.h>

#define GIC_VO_WD_CONFIG0_OFS		(MIPS_GIC_REDIR_OFS + 0x090)
#define GIC_VO_WD_COUNT0_OFS		(MIPS_GIC_REDIR_OFS + 0x094)
#define GIC_VO_WD_INITIAL0_OFS		(MIPS_GIC_REDIR_OFS + 0x098)

#define GIC_WD_START			BIT(0)
#define GIC_WD_TYPE_SECOND_COUNTDOWN	BIT(1)
#define GIC_WD_WDRESET			BIT(4)
#define GIC_WD_WDINTR			BIT(5)

#define GRX500_WDT_DEFAULT_TIMEOUT	30

struct grx500_wdt {
	struct watchdog_device wdd;
	struct device *dev;
	struct regmap *rcu;
	unsigned long clk_rate;
	raw_spinlock_t lock;
};

static inline u32 grx500_gic_r32(u32 ofs)
{
	return __raw_readl(mips_gic_base + ofs);
}

static inline void grx500_gic_w32(u32 ofs, u32 val)
{
	__raw_writel(val, mips_gic_base + ofs);
}

static u32 grx500_wdt_calc_initial(struct grx500_wdt *priv, unsigned int timeout_s)
{
	u64 ticks;

	/* In TYPE=1 (second-countdown), two countdown periods elapse before
	 * SI_Reset; clamp each period to the 32-bit hardware maximum.
	 */
	ticks = (u64)timeout_s * priv->clk_rate;
	if (ticks > 0xffffffffULL)
		return 0xffffffffU;
	return max_t(u32, (u32)ticks, 1U);
}

static void grx500_wdt_arm_locked(struct grx500_wdt *priv, u32 initial)
{
	u32 saved_other = read_gic_vl_other();
	u32 cfg;

	write_gic_vl_other(0);

	/* Stop counter, keep TYPE=1 (second-countdown), clear any stale flags */
	cfg = GIC_WD_TYPE_SECOND_COUNTDOWN | GIC_WD_WDINTR | GIC_WD_WDRESET;
	grx500_gic_w32(GIC_VO_WD_CONFIG0_OFS, cfg);

	/* Program reload value and start */
	grx500_gic_w32(GIC_VO_WD_INITIAL0_OFS, initial);
	grx500_gic_w32(GIC_VO_WD_CONFIG0_OFS,
		       GIC_WD_TYPE_SECOND_COUNTDOWN | GIC_WD_START);

	write_gic_vl_other(saved_other);
}

static int grx500_wdt_start(struct watchdog_device *wdd)
{
	struct grx500_wdt *priv = watchdog_get_drvdata(wdd);
	unsigned long flags;
	u32 initial = grx500_wdt_calc_initial(priv, wdd->timeout);

	raw_spin_lock_irqsave(&priv->lock, flags);
	grx500_wdt_arm_locked(priv, initial);
	raw_spin_unlock_irqrestore(&priv->lock, flags);
	return 0;
}

static int grx500_wdt_stop(struct watchdog_device *wdd)
{
	struct grx500_wdt *priv = watchdog_get_drvdata(wdd);
	unsigned long flags;
	u32 saved_other;

	raw_spin_lock_irqsave(&priv->lock, flags);
	saved_other = read_gic_vl_other();
	write_gic_vl_other(0);
	grx500_gic_w32(GIC_VO_WD_CONFIG0_OFS,
		       GIC_WD_TYPE_SECOND_COUNTDOWN | GIC_WD_WDINTR);
	write_gic_vl_other(saved_other);
	raw_spin_unlock_irqrestore(&priv->lock, flags);
	return 0;
}

static int grx500_wdt_ping(struct watchdog_device *wdd)
{
	return grx500_wdt_start(wdd);
}

static int grx500_wdt_set_timeout(struct watchdog_device *wdd,
				  unsigned int timeout)
{
	wdd->timeout = timeout;
	if (watchdog_active(wdd))
		return grx500_wdt_start(wdd);
	return 0;
}

static unsigned int grx500_wdt_get_timeleft(struct watchdog_device *wdd)
{
	struct grx500_wdt *priv = watchdog_get_drvdata(wdd);
	unsigned long flags;
	u32 saved_other, count;

	raw_spin_lock_irqsave(&priv->lock, flags);
	saved_other = read_gic_vl_other();
	write_gic_vl_other(0);
	count = grx500_gic_r32(GIC_VO_WD_COUNT0_OFS);
	write_gic_vl_other(saved_other);
	raw_spin_unlock_irqrestore(&priv->lock, flags);

	return (unsigned int)div_u64(count, priv->clk_rate);
}

static const struct watchdog_info grx500_wdt_info = {
	.identity = "GRX500 MIPS GIC Watchdog",
	.options = WDIOF_SETTIMEOUT | WDIOF_KEEPALIVEPING | WDIOF_MAGICCLOSE,
};

static const struct watchdog_ops grx500_wdt_ops = {
	.owner = THIS_MODULE,
	.start = grx500_wdt_start,
	.stop = grx500_wdt_stop,
	.ping = grx500_wdt_ping,
	.set_timeout = grx500_wdt_set_timeout,
	.get_timeleft = grx500_wdt_get_timeleft,
};

static int grx500_wdt_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct grx500_wdt *priv;
	struct clk *clk;
	unsigned long flags;
	u32 saved_other, cfg0, init0, cnt0;
	u64 max_hw_ms;
	int ret;

	if (!mips_gic_present())
		return -ENODEV;

	priv = devm_kzalloc(dev, sizeof(*priv), GFP_KERNEL);
	if (!priv)
		return -ENOMEM;

	priv->dev = dev;
	raw_spin_lock_init(&priv->lock);

	clk = devm_clk_get_enabled(dev, NULL);
	if (IS_ERR(clk))
		return dev_err_probe(dev, PTR_ERR(clk), "failed to get clock\n");

	priv->clk_rate = clk_get_rate(clk);
	if (!priv->clk_rate)
		return -EINVAL;

	priv->rcu = syscon_regmap_lookup_by_phandle(dev->of_node, "intel,rcu");
	if (IS_ERR(priv->rcu))
		priv->rcu = NULL;

	/* Inspect initial VP0 watchdog state and ensure it is stopped */
	raw_spin_lock_irqsave(&priv->lock, flags);
	saved_other = read_gic_vl_other();
	write_gic_vl_other(0);
	cfg0 = grx500_gic_r32(GIC_VO_WD_CONFIG0_OFS);
	cnt0 = grx500_gic_r32(GIC_VO_WD_COUNT0_OFS);
	init0 = grx500_gic_r32(GIC_VO_WD_INITIAL0_OFS);
	grx500_gic_w32(GIC_VO_WD_CONFIG0_OFS,
		       GIC_WD_TYPE_SECOND_COUNTDOWN | GIC_WD_WDINTR |
		       GIC_WD_WDRESET);
	write_gic_vl_other(saved_other);
	raw_spin_unlock_irqrestore(&priv->lock, flags);

	max_hw_ms = div64_ul(0xffffffffULL * 1000ULL, priv->clk_rate);

	priv->wdd.info = &grx500_wdt_info;
	priv->wdd.ops = &grx500_wdt_ops;
	priv->wdd.parent = dev;
	priv->wdd.min_timeout = 1;
	priv->wdd.max_hw_heartbeat_ms = (unsigned int)max_hw_ms;
	priv->wdd.timeout = GRX500_WDT_DEFAULT_TIMEOUT;
	if (cfg0 & GIC_WD_WDRESET)
		priv->wdd.bootstatus = WDIOF_CARDRESET;

	watchdog_set_drvdata(&priv->wdd, priv);
	watchdog_init_timeout(&priv->wdd, 0, dev);
	watchdog_stop_on_reboot(&priv->wdd);
	watchdog_stop_on_unregister(&priv->wdd);

	ret = devm_watchdog_register_device(dev, &priv->wdd);
	if (ret)
		return dev_err_probe(dev, ret, "failed to register watchdog\n");

	dev_info(dev,
		 "GRX500 GIC watchdog ready (clk=%luMHz max_hw_heartbeat=%llums timeout=%us cfg0=0x%08x cnt0=0x%08x init0=0x%08x)\n",
		 priv->clk_rate / 1000000UL, max_hw_ms, priv->wdd.timeout,
		 cfg0, cnt0, init0);
	return 0;
}

static const struct of_device_id grx500_wdt_of_match[] = {
	{ .compatible = "lantiq,grx500-wdt" },
	{ }
};
MODULE_DEVICE_TABLE(of, grx500_wdt_of_match);

static struct platform_driver grx500_wdt_driver = {
	.probe = grx500_wdt_probe,
	.driver = {
		.name = "grx500-wdt",
		.of_match_table = grx500_wdt_of_match,
	},
};
module_platform_driver(grx500_wdt_driver);

MODULE_LICENSE("GPL");
MODULE_DESCRIPTION("Intel/Lantiq GRX350/GRX500 MIPS GIC Hardware Watchdog Driver");
