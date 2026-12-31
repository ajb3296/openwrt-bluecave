// SPDX-License-Identifier: GPL-2.0-only
/*
 * Intel/Lantiq GRX350/GRX500 (xRX500) SoC Thermal Sensor Driver
 *
 * Uses the CHIPTOP on-die thermal ADC (offsets 0x100/0x104 inside the
 * CHIPTOP syscon at 0x16080000, or legacy 0x80100/0x80104 inside a combined
 * RCU/CHIPTOP syscon at 0x16000000) and registers a standard Linux thermal
 * zone (plus hwmon exposure when CONFIG_THERMAL_HWMON=y).
 */

#include <linux/bitops.h>
#include <linux/delay.h>
#include <linux/math64.h>
#include <linux/mfd/syscon.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/regmap.h>
#include <linux/thermal.h>

#include "thermal_hwmon.h"

#define GRX500_TS_CHIPTOP_CTRL_REG	0x100
#define GRX500_TS_CHIPTOP_DATA_REG	0x104
#define GRX500_TS_RCU_CTRL_REG		0x80100
#define GRX500_TS_RCU_DATA_REG		0x80104

#define GRX500_TS_SOC_START		BIT(0)
#define GRX500_TS_AVG_SEL		BIT(1)
#define GRX500_TS_OVH_INT_EN		BIT(3)
#define GRX500_TS_CH_SEL_MASK		GENMASK(10, 8)
#define GRX500_TS_CH_SEL_1		BIT(8)
#define GRX500_TS_EN_SHUNT		BIT(11)

#define GRX500_TS_DATA_VALID		BIT(31)
#define GRX500_TS_CODE_MASK		GENMASK(11, 0)
/* Valid ADC codes (~ -134 C to +184 C); rejects 0/4095 and glitch spikes */
#define GRX500_TS_CODE_MIN		3100
#define GRX500_TS_CODE_MAX		3950

struct grx500_thermal {
	struct device *dev;
	struct regmap *regmap;
	u32 ctrl_reg;
	u32 data_reg;
	struct mutex lock;
};

/*
 * One-time GRX500 thermal ADC initialization matching vendor ltq_grx500_init():
 *   1. Clear SOC_START, AVG_SEL & TSOVH_INT_EN, put sensor in shunt (EN_SHUNT=1) -> 20 us
 *   2. Power up sensor (EN_SHUNT=0) -> 160 us settling (TS spec)
 *   3. Trigger initial dummy conversion (SOC_START=1) -> 100 us (5 TS_clk cycles)
 *   4. Return to idle shunt state (SOC_START=0, EN_SHUNT=1)
 */
static int grx500_thermal_hw_init(struct grx500_thermal *priv)
{
	int ret;

	ret = regmap_update_bits(priv->regmap, priv->ctrl_reg,
				 GRX500_TS_SOC_START | GRX500_TS_AVG_SEL |
				 GRX500_TS_OVH_INT_EN | GRX500_TS_EN_SHUNT,
				 GRX500_TS_EN_SHUNT);
	if (ret)
		return ret;
	usleep_range(20, 50);

	ret = regmap_update_bits(priv->regmap, priv->ctrl_reg,
				 GRX500_TS_EN_SHUNT, 0);
	if (ret)
		return ret;
	usleep_range(160, 300);

	ret = regmap_update_bits(priv->regmap, priv->ctrl_reg,
				 GRX500_TS_SOC_START, GRX500_TS_SOC_START);
	if (ret)
		return ret;
	usleep_range(100, 200);

	return regmap_update_bits(priv->regmap, priv->ctrl_reg,
				  GRX500_TS_EN_SHUNT | GRX500_TS_SOC_START,
				  GRX500_TS_EN_SHUNT);
}

static int grx500_thermal_sample_once(struct grx500_thermal *priv, u32 *code_out)
{
	u32 val = 0;
	int ret;

	mutex_lock(&priv->lock);

	/* Power up sensor (EN_SHUNT=0), observe 160 us settling spec, then
	 * start conversion (SOC_START=1) and wait 100 us before polling DATA_VALID
	 * so we never sample a stale DATA_VALID=1 from a prior read.
	 */
	ret = regmap_update_bits(priv->regmap, priv->ctrl_reg,
				 GRX500_TS_CH_SEL_MASK, GRX500_TS_CH_SEL_1);
	if (!ret)
		ret = regmap_update_bits(priv->regmap, priv->ctrl_reg,
					 GRX500_TS_EN_SHUNT | GRX500_TS_SOC_START,
					 0);
	if (!ret) {
		usleep_range(160, 250);
		ret = regmap_update_bits(priv->regmap, priv->ctrl_reg,
					 GRX500_TS_SOC_START,
					 GRX500_TS_SOC_START);
	}
	if (!ret) {
		usleep_range(100, 150);
		ret = regmap_read_poll_timeout(priv->regmap, priv->data_reg,
					       val,
					       (val & GRX500_TS_DATA_VALID) != 0,
					       50, 50000);
	}

	/* Power down sensor between reads to minimize self-heating */
	regmap_update_bits(priv->regmap, priv->ctrl_reg,
			   GRX500_TS_EN_SHUNT | GRX500_TS_SOC_START,
			   GRX500_TS_EN_SHUNT);

	mutex_unlock(&priv->lock);

	if (ret)
		return ret;

	*code_out = val & GRX500_TS_CODE_MASK;
	return 0;
}

static int grx500_thermal_read_mc(struct grx500_thermal *priv, int *temp_mc)
{
	u32 code = 0;
	int attempt, ret;
	s64 v, dv1, dv2, micro_c;

	for (attempt = 0; attempt < 2; attempt++) {
		ret = grx500_thermal_sample_once(priv, &code);
		if (ret)
			return ret;
		if (code >= GRX500_TS_CODE_MIN && code <= GRX500_TS_CODE_MAX)
			break;
	}

	if (code < GRX500_TS_CODE_MIN || code > GRX500_TS_CODE_MAX) {
		dev_warn_ratelimited(priv->dev,
				     "ignoring out-of-range thermal ADC code %u\n",
				     code);
		return -EIO;
	}

	v = (s64)code;
	dv1 = v - 3800;
	dv2 = v - 3421;
	micro_c = (-40LL * 1000000LL) - (435356LL * dv1) - (360LL * dv1 * dv2) + 1LL;
	*temp_mc = (int)div_s64(micro_c, 1000);

	return 0;
}

static int grx500_thermal_get_temp(struct thermal_zone_device *tz, int *temp)
{
	struct grx500_thermal *priv = thermal_zone_device_priv(tz);

	return grx500_thermal_read_mc(priv, temp);
}

static const struct thermal_zone_device_ops grx500_thermal_ops = {
	.get_temp = grx500_thermal_get_temp,
};

static int grx500_thermal_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct grx500_thermal *priv;
	struct thermal_zone_device *tz;
	int temp_mc = 0, ret;

	priv = devm_kzalloc(dev, sizeof(*priv), GFP_KERNEL);
	if (!priv)
		return -ENOMEM;

	priv->dev = dev;
	mutex_init(&priv->lock);

	priv->regmap = syscon_regmap_lookup_by_phandle(dev->of_node,
						       "intel,chiptop");
	if (!IS_ERR(priv->regmap)) {
		priv->ctrl_reg = GRX500_TS_CHIPTOP_CTRL_REG;
		priv->data_reg = GRX500_TS_CHIPTOP_DATA_REG;
	} else if (PTR_ERR(priv->regmap) == -EPROBE_DEFER) {
		return -EPROBE_DEFER;
	} else {
		priv->regmap = syscon_regmap_lookup_by_phandle(dev->of_node,
							       "intel,rcu");
		if (IS_ERR(priv->regmap))
			return dev_err_probe(dev, PTR_ERR(priv->regmap),
					     "failed to get intel,chiptop/intel,rcu syscon\n");
		priv->ctrl_reg = GRX500_TS_RCU_CTRL_REG;
		priv->data_reg = GRX500_TS_RCU_DATA_REG;
	}

	ret = grx500_thermal_hw_init(priv);
	if (ret)
		return dev_err_probe(dev, ret,
				     "failed to initialize thermal sensor\n");

	ret = grx500_thermal_read_mc(priv, &temp_mc);
	if (!ret) {
		unsigned int abs_mc = (unsigned int)abs(temp_mc);

		dev_info(dev, "GRX500 SoC thermal sensor ready (%s%u.%u C)\n",
			 temp_mc < 0 ? "-" : "",
			 abs_mc / 1000, (abs_mc % 1000) / 100);
	} else {
		dev_warn(dev, "GRX500 SoC thermal sensor initial read failed: %d\n",
			 ret);
	}

	tz = devm_thermal_of_zone_register(dev, 0, priv, &grx500_thermal_ops);
	if (IS_ERR(tz))
		return dev_err_probe(dev, PTR_ERR(tz),
				     "failed to register thermal zone\n");

	ret = devm_thermal_add_hwmon_sysfs(dev, tz);
	if (ret)
		dev_warn(dev, "failed to add hwmon sysfs: %d\n", ret);

	return 0;
}

static const struct of_device_id grx500_thermal_of_match[] = {
	{ .compatible = "lantiq,ts-xrx500" },
	{ }
};
MODULE_DEVICE_TABLE(of, grx500_thermal_of_match);

static struct platform_driver grx500_thermal_driver = {
	.probe = grx500_thermal_probe,
	.driver = {
		.name = "grx500-thermal",
		.of_match_table = grx500_thermal_of_match,
	},
};
module_platform_driver(grx500_thermal_driver);

MODULE_LICENSE("GPL");
MODULE_DESCRIPTION("Intel/Lantiq GRX350/GRX500 SoC Thermal Sensor Driver");
