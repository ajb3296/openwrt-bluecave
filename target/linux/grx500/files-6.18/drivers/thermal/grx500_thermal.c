// SPDX-License-Identifier: GPL-2.0-only
/*
 * Intel/Lantiq GRX350/GRX500 (xRX500) SoC Thermal Sensor Driver
 *
 * Uses the CHIPTOP on-die thermal ADC (offsets 0x80100/0x80104 inside the
 * RCU/CHIPTOP syscon at 0x16000000) and registers a standard Linux thermal
 * zone (plus hwmon exposure when CONFIG_THERMAL_HWMON=y).
 */

#include <linux/bitops.h>
#include <linux/math64.h>
#include <linux/mfd/syscon.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/regmap.h>
#include <linux/thermal.h>

#define GRX500_TS_CTRL_REG		0x80100
#define GRX500_TS_DATA_REG		0x80104

#define GRX500_TS_SOC_START		BIT(0)
#define GRX500_TS_CH_SEL_MASK		GENMASK(10, 8)
#define GRX500_TS_CH_SEL_1		BIT(8)
#define GRX500_TS_EN_SHUNT		BIT(11)

#define GRX500_TS_DATA_VALID		BIT(31)
#define GRX500_TS_CODE_MASK		GENMASK(11, 0)

struct grx500_thermal {
	struct device *dev;
	struct regmap *rcu;
	struct mutex lock;
};

static int grx500_thermal_read_mc(struct grx500_thermal *priv, int *temp_mc)
{
	u32 val = 0;
	int ret;
	s64 v, dv1, dv2, micro_c;

	mutex_lock(&priv->lock);

	/* Select channel 1, power up sensor (clear SHUNT), and start ADC */
	regmap_update_bits(priv->rcu, GRX500_TS_CTRL_REG,
			   GRX500_TS_CH_SEL_MASK | GRX500_TS_EN_SHUNT |
			   GRX500_TS_SOC_START,
			   GRX500_TS_CH_SEL_1 | GRX500_TS_SOC_START);

	ret = regmap_read_poll_timeout(priv->rcu, GRX500_TS_DATA_REG, val,
				       (val & GRX500_TS_DATA_VALID) != 0,
				       50, 20000);

	/* Power down sensor between reads to minimize self-heating */
	regmap_update_bits(priv->rcu, GRX500_TS_CTRL_REG,
			   GRX500_TS_EN_SHUNT | GRX500_TS_SOC_START,
			   GRX500_TS_EN_SHUNT);

	mutex_unlock(&priv->lock);

	if (ret)
		return ret;

	v = (s64)(val & GRX500_TS_CODE_MASK);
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

	priv->rcu = syscon_regmap_lookup_by_phandle(dev->of_node, "intel,rcu");
	if (IS_ERR(priv->rcu))
		return dev_err_probe(dev, PTR_ERR(priv->rcu),
				     "failed to get intel,rcu syscon\n");

	tz = devm_thermal_of_zone_register(dev, 0, priv, &grx500_thermal_ops);
	if (IS_ERR(tz))
		return dev_err_probe(dev, PTR_ERR(tz),
				     "failed to register thermal zone\n");

	ret = grx500_thermal_read_mc(priv, &temp_mc);
	if (!ret)
		dev_info(dev, "GRX500 SoC thermal sensor ready (%d.%d C)\n",
			 temp_mc / 1000, abs(temp_mc % 1000) / 100);
	else
		dev_info(dev, "GRX500 SoC thermal sensor ready\n");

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
