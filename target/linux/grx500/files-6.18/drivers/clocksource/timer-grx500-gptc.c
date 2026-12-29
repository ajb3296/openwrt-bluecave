// SPDX-License-Identifier: GPL-2.0-only
/*
 * Intel/Lantiq GRX350/GRX500 (xRX500) GPTC fixed-frequency clocksource
 *
 * The MIPS GIC counter and CP0 Count both run off the CPU clock (PLL0A CPU0),
 * which scales 150..800 MHz under cpufreq ondemand. Use GPTC0 Timer 3A/3B in
 * 32-bit extended free-running mode on the fixed 200 MHz SSX4 peripheral clock
 * so ktime, uptime, sched_clock, and ntpd remain accurate across cpufreq steps.
 */

#include <linux/bitops.h>
#include <linux/clk.h>
#include <linux/clocksource.h>
#include <linux/io.h>
#include <linux/iopoll.h>
#include <linux/mod_devicetable.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/sched_clock.h>
#include <linux/types.h>

#define GPTC_CLC		0x00
#define GPTC_CLC_DISS		BIT(1)
#define GPTC_CLC_RMC		BIT(8)
#define GPTC_CLC_SMC		BIT(16)
#define GPTC_ID			0x08
#define GPTC_ID_MAGIC		0x59
#define GPTC_IRNEN		0xf4
#define GPTC_IRNCR		0xfc

#define GPTC_BASE(x)		((((x) >> 1) * 0x20) + 0x10 + (((x) & 1) ? 4 : 0))
#define GPTC_CON(x)		(GPTC_BASE(x) + 0x00)
#define GPTC_RUN(x)		(GPTC_BASE(x) + 0x08)
#define GPTC_RLD(x)		(GPTC_BASE(x) + 0x10)
#define GPTC_CNT(x)		(GPTC_BASE(x) + 0x18)

#define GPTC_CON_STAT		BIT(0)
#define GPTC_CON_DIR		BIT(1)
#define GPTC_CON_EXT		BIT(4)

#define GPTC_RUN_SEN		BIT(0)
#define GPTC_RUN_STOP		BIT(1)
#define GPTC_RUN_RL		BIT(2)

#define GPTC_TIMER3_A		4
#define GPTC_TIMER3_B		5
#define GPTC_DEFAULT_FREQ	200000000U

static void __iomem *grx500_gptc_cnt_reg;

static u64 notrace grx500_gptc_sched_read(void)
{
	return (u64)readl_relaxed(grx500_gptc_cnt_reg);
}

static u64 grx500_gptc_cs_read(struct clocksource *cs)
{
	return (u64)readl_relaxed(grx500_gptc_cnt_reg);
}

static struct clocksource grx500_gptc_cs = {
	.name	= "grx500-gptc",
	.rating	= 350,
	.read	= grx500_gptc_cs_read,
	.mask	= CLOCKSOURCE_MASK(32),
	.flags	= CLOCK_SOURCE_IS_CONTINUOUS,
};

static int grx500_gptc_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct clk *gate_clk, *freq_clk;
	void __iomem *base;
	u32 freq = 0, id, val;
	int ret;

	if (grx500_gptc_cnt_reg)
		return -EBUSY;

	base = devm_platform_ioremap_resource(pdev, 0);
	if (IS_ERR(base))
		return PTR_ERR(base);

	gate_clk = devm_clk_get_optional_enabled(dev, "gate");
	if (IS_ERR(gate_clk))
		return dev_err_probe(dev, PTR_ERR(gate_clk),
				     "failed to enable GPTC gate clock\n");

	freq_clk = devm_clk_get_optional_enabled(dev, "freq");
	if (IS_ERR(freq_clk))
		return dev_err_probe(dev, PTR_ERR(freq_clk),
				     "failed to get GPTC frequency clock\n");

	if (freq_clk)
		freq = clk_get_rate(freq_clk);
	if (!freq)
		of_property_read_u32(dev->of_node, "clock-frequency", &freq);
	if (!freq)
		freq = GPTC_DEFAULT_FREQ;

	writel(GPTC_CLC_SMC | GPTC_CLC_RMC, base + GPTC_CLC);
	ret = readl_poll_timeout_atomic(base + GPTC_CLC, val,
					!(val & GPTC_CLC_DISS), 1, 10000);
	if (ret) {
		dev_err(dev, "timed out enabling GPTC CLC (0x%08x)\n", val);
		return ret;
	}

	writel(0, base + GPTC_IRNEN);
	writel(0xff, base + GPTC_IRNCR);

	id = readl(base + GPTC_ID);
	if (((id >> 8) & 0xff) != GPTC_ID_MAGIC) {
		dev_err(dev, "unexpected GPTC ID 0x%08x\n", id);
		return -ENODEV;
	}

	writel(GPTC_RUN_STOP, base + GPTC_RUN(GPTC_TIMER3_B));
	ret = readl_poll_timeout_atomic(base + GPTC_CON(GPTC_TIMER3_B), val,
					!(val & GPTC_CON_STAT), 1, 1000);
	if (ret) {
		dev_err(dev, "timed out stopping GPTC timer 3B (0x%08x)\n", val);
		return ret;
	}
	writel(0, base + GPTC_CON(GPTC_TIMER3_B));
	writel(0, base + GPTC_RLD(GPTC_TIMER3_B));

	writel(GPTC_RUN_STOP, base + GPTC_RUN(GPTC_TIMER3_A));
	ret = readl_poll_timeout_atomic(base + GPTC_CON(GPTC_TIMER3_A), val,
					!(val & GPTC_CON_STAT), 1, 1000);
	if (ret) {
		dev_err(dev, "timed out stopping GPTC timer 3A (0x%08x)\n", val);
		return ret;
	}
	writel(GPTC_CON_DIR | GPTC_CON_EXT, base + GPTC_CON(GPTC_TIMER3_A));
	writel(0, base + GPTC_RLD(GPTC_TIMER3_A));
	writel(GPTC_RUN_SEN | GPTC_RUN_RL, base + GPTC_RUN(GPTC_TIMER3_A));

	ret = readl_poll_timeout_atomic(base + GPTC_CON(GPTC_TIMER3_A), val,
					val & GPTC_CON_STAT, 1, 10000);
	if (ret) {
		writel(GPTC_RUN_STOP, base + GPTC_RUN(GPTC_TIMER3_A));
		dev_err(dev, "timed out waiting for GPTC timer 3A to start\n");
		return ret;
	}

	grx500_gptc_cnt_reg = base + GPTC_CNT(GPTC_TIMER3_A);

	ret = clocksource_register_hz(&grx500_gptc_cs, freq);
	if (ret) {
		writel(GPTC_RUN_STOP, base + GPTC_RUN(GPTC_TIMER3_A));
		grx500_gptc_cnt_reg = NULL;
		return ret;
	}

	sched_clock_register(grx500_gptc_sched_read, 32, freq);
	dev_info(dev, "32-bit fixed clocksource at %u Hz (id=0x%08x)\n",
		 freq, id);

	return 0;
}

static const struct of_device_id grx500_gptc_of_match[] = {
	{ .compatible = "intel,grx500-gptc" },
	{ }
};

static struct platform_driver grx500_gptc_driver = {
	.probe = grx500_gptc_probe,
	.driver = {
		.name = "grx500-gptc",
		.of_match_table = grx500_gptc_of_match,
		.suppress_bind_attrs = true,
	},
};
builtin_platform_driver(grx500_gptc_driver);
