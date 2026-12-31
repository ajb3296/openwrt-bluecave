// SPDX-License-Identifier: GPL-2.0-only
/*
 * Intel/Lantiq GRX350/GRX500 (xRX500) CGU CPU Clock & cpufreq-dt glue
 *
 * Controls the PLL0A CPU0 divider field (bits [15:12]) in CGU_PLL0A_CFG1
 * (0x16200008) via the Common Clock Framework so both mips-gic-timer (via
 * clk_notifier_register) and cpufreq-dt / cpu-thermal work seamlessly.
 */

#include <linux/bitfield.h>
#include <linux/clk-provider.h>
#include <linux/io.h>
#include <linux/mfd/syscon.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/of_address.h>
#include <linux/regmap.h>
#include <linux/slab.h>
#include <linux/spinlock.h>

#define GRX500_PLL0A_CFG1		0x0008
#define GRX500_CPU_MUX_BIT		BIT(29)
#define GRX500_CPU0_DIV_MASK		GENMASK(15, 12)

struct grx500_cpu_rate {
	unsigned long rate;
	u8 div;
};

/*
 * Blue Cave vendor clk.c (ltq_setclk_hz) intentionally leaves PLL_CLK1
 * (CBM divider, bits [3:0]) untouched during CPU frequency scaling so active
 * CBM / Ethernet / Wi-Fi DMA is never disturbed. Only update CPU0_DIV [15:12].
 */
static const struct grx500_cpu_rate grx500_cpu_rates[] = {
	{ 150000000UL, 9 },
	{ 300000000UL, 6 },
	{ 600000000UL, 3 },
	{ 800000000UL, 2 },
};

struct grx500_cpu_clk {
	struct clk_hw hw;
	struct regmap *cgu_map;
	void __iomem *reg;
	struct mutex set_lock;
	spinlock_t lock;
};

static int grx500_pll0a_read(struct grx500_cpu_clk *c, u32 *val)
{
	if (c->cgu_map)
		return regmap_read(c->cgu_map, GRX500_PLL0A_CFG1, val);
	*val = readl(c->reg);
	return 0;
}

static inline struct grx500_cpu_clk *to_grx500_cpu_clk(struct clk_hw *hw)
{
	return container_of(hw, struct grx500_cpu_clk, hw);
}

static unsigned long grx500_cpu_clk_recalc_rate(struct clk_hw *hw,
						unsigned long parent_rate)
{
	struct grx500_cpu_clk *c = to_grx500_cpu_clk(hw);
	u32 val = 0;
	u8 div;
	int i, ret;

	ret = grx500_pll0a_read(c, &val);
	if (ret) {
		pr_warn_once("grx500-cpu-clk: failed to read PLL0A_CFG1 (%d); reporting 800 MHz fallback\n",
			     ret);
		return 800000000UL;
	}

	div = FIELD_GET(GRX500_CPU0_DIV_MASK, val);

	if (val & GRX500_CPU_MUX_BIT) {
		pr_warn_once("grx500-cpu-clk: CPU mux is on PLL0B; reporting 800 MHz fallback\n");
		return 800000000UL;
	}

	for (i = 0; i < ARRAY_SIZE(grx500_cpu_rates); i++) {
		if (grx500_cpu_rates[i].div == div)
			return grx500_cpu_rates[i].rate;
	}

	pr_warn_once("grx500-cpu-clk: unrecognized CPU0 divider %u; reporting 800 MHz fallback\n",
		     div);
	return 800000000UL;
}

static int grx500_cpu_clk_determine_rate(struct clk_hw *hw,
					 struct clk_rate_request *req)
{
	unsigned long best_rate = 0;
	unsigned long best_diff = ULONG_MAX;
	int i;

	for (i = 0; i < ARRAY_SIZE(grx500_cpu_rates); i++) {
		unsigned long r = grx500_cpu_rates[i].rate;
		unsigned long diff = (r >= req->rate) ? (r - req->rate) :
							(req->rate - r);

		if (r < req->min_rate || r > req->max_rate)
			continue;
		if (diff < best_diff) {
			best_diff = diff;
			best_rate = r;
		}
	}

	if (best_diff == ULONG_MAX)
		return -EINVAL;

	req->rate = best_rate;
	return 0;
}

static int grx500_cpu_clk_set_rate(struct clk_hw *hw, unsigned long rate,
				   unsigned long parent_rate)
{
	struct grx500_cpu_clk *c = to_grx500_cpu_clk(hw);
	unsigned long flags;
	u32 val, mask, bits;
	u8 div = 0;
	int i;

	for (i = 0; i < ARRAY_SIZE(grx500_cpu_rates); i++) {
		if (grx500_cpu_rates[i].rate == rate) {
			div = grx500_cpu_rates[i].div;
			break;
		}
	}
	if (!div)
		return -EINVAL;

	mask = GRX500_CPU0_DIV_MASK;
	bits = FIELD_PREP(GRX500_CPU0_DIV_MASK, div);

	if (c->cgu_map) {
		int ret;

		mutex_lock(&c->set_lock);
		ret = regmap_read(c->cgu_map, GRX500_PLL0A_CFG1, &val);
		if (ret) {
			mutex_unlock(&c->set_lock);
			return ret;
		}
		if (val & GRX500_CPU_MUX_BIT) {
			mutex_unlock(&c->set_lock);
			return -EOPNOTSUPP;
		}
		ret = regmap_update_bits(c->cgu_map, GRX500_PLL0A_CFG1, mask, bits);
		if (ret) {
			mutex_unlock(&c->set_lock);
			return ret;
		}
		(void)grx500_pll0a_read(c, &val);
		mutex_unlock(&c->set_lock);
		return 0;
	}

	spin_lock_irqsave(&c->lock, flags);
	val = readl(c->reg);
	if (val & GRX500_CPU_MUX_BIT) {
		spin_unlock_irqrestore(&c->lock, flags);
		return -EOPNOTSUPP;
	}
	val = (val & ~mask) | bits;
	writel(val, c->reg);
	/* Flush posted write so CPU clock divider takes effect before return */
	(void)readl(c->reg);
	spin_unlock_irqrestore(&c->lock, flags);

	return 0;
}

static const struct clk_ops grx500_cpu_clk_ops = {
	.recalc_rate = grx500_cpu_clk_recalc_rate,
	.determine_rate = grx500_cpu_clk_determine_rate,
	.set_rate = grx500_cpu_clk_set_rate,
};

static void __init grx500_cpu_clk_init(struct device_node *np)
{
	struct clk_init_data init = { };
	struct grx500_cpu_clk *c;
	u32 val;
	int ret;

	c = kzalloc(sizeof(*c), GFP_KERNEL);
	if (!c)
		return;

	c->cgu_map = syscon_regmap_lookup_by_compatible("intel,grx500-cgu");
	if (IS_ERR(c->cgu_map)) {
		/* Legacy fallback for DTBs lacking an intel,grx500-cgu syscon */
		c->cgu_map = NULL;
		c->reg = of_iomap(np, 0);
		if (!c->reg) {
			kfree(c);
			return;
		}
	}

	mutex_init(&c->set_lock);
	spin_lock_init(&c->lock);
	init.name = np->name;
	init.ops = &grx500_cpu_clk_ops;
	init.flags = CLK_IS_CRITICAL;
	c->hw.init = &init;

	ret = clk_hw_register(NULL, &c->hw);
	if (ret) {
		pr_err("grx500-cpu-clk: failed to register clock: %d\n", ret);
		if (c->reg)
			iounmap(c->reg);
		kfree(c);
		return;
	}

	ret = of_clk_add_hw_provider(np, of_clk_hw_simple_get, &c->hw);
	if (ret) {
		pr_err("grx500-cpu-clk: failed to add OF provider: %d\n", ret);
		clk_hw_unregister(&c->hw);
		if (c->reg)
			iounmap(c->reg);
		kfree(c);
		return;
	}

	ret = grx500_pll0a_read(c, &val);
	if (ret)
		pr_warn("grx500-cpu-clk: ready (initial PLL0A_CFG1 read failed: %d)\n",
			ret);
	else
		pr_info("grx500-cpu-clk: ready (PLL0A_CFG1=0x%08x mux=%lu div=%lu rate=%lu MHz)\n",
			val, (unsigned long)FIELD_GET(GRX500_CPU_MUX_BIT, val),
			(unsigned long)FIELD_GET(GRX500_CPU0_DIV_MASK, val),
			grx500_cpu_clk_recalc_rate(&c->hw, 0) / 1000000UL);
}
CLK_OF_DECLARE(grx500_cpu_clk, "lantiq,grx500-cpu-clk", grx500_cpu_clk_init);
