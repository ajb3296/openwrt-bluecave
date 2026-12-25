// SPDX-License-Identifier: GPL-2.0-only
/*
 * ASUS Blue Cave 3-level GPIO central ambient LED driver
 *
 * The Blue Cave central hole LED is driven by three discrete SoC GPIOs
 * corresponding to low, mid, and high brightness steps. Expose them as a
 * single LED class device (brightness 0..3) together with LED-private
 * triggers (central-low, central-mid, central-high) so standard OpenWrt
 * UCI and LuCI LED configuration can select brightness levels directly.
 */

#include <linux/gpio/consumer.h>
#include <linux/leds.h>
#include <linux/minmax.h>
#include <linux/mod_devicetable.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/platform_device.h>
#include <linux/property.h>

#define BLUECAVE_CENTRAL_LEVELS	3

struct bluecave_central_led {
	struct led_classdev cdev;
	struct gpio_descs *gpios;
	struct mutex lock;
};

static struct led_hw_trigger_type bluecave_central_trig_type;

static int bluecave_central_set(struct led_classdev *cdev,
				enum led_brightness brightness)
{
	struct bluecave_central_led *led =
		container_of(cdev, struct bluecave_central_led, cdev);
	unsigned int level = (int)brightness <= 0 ? 0 :
			     min_t(unsigned int, (unsigned int)brightness,
				   led->gpios->ndescs);
	unsigned int i;

	mutex_lock(&led->lock);

	/* Break-before-make: turn off inactive rails before enabling target */
	for (i = 0; i < led->gpios->ndescs; i++) {
		if (level != i + 1)
			gpiod_set_value_cansleep(led->gpios->desc[i], 0);
	}
	if (level > 0)
		gpiod_set_value_cansleep(led->gpios->desc[level - 1], 1);

	mutex_unlock(&led->lock);

	return 0;
}

static int bluecave_trig_low_activate(struct led_classdev *cdev)
{
	led_set_brightness(cdev, 1);
	return 0;
}

static int bluecave_trig_mid_activate(struct led_classdev *cdev)
{
	led_set_brightness(cdev, 2);
	return 0;
}

static int bluecave_trig_high_activate(struct led_classdev *cdev)
{
	led_set_brightness(cdev, 3);
	return 0;
}

static struct led_trigger bluecave_central_triggers[BLUECAVE_CENTRAL_LEVELS] = {
	{
		.name = "central-low",
		.activate = bluecave_trig_low_activate,
		.trigger_type = &bluecave_central_trig_type,
	},
	{
		.name = "central-mid",
		.activate = bluecave_trig_mid_activate,
		.trigger_type = &bluecave_central_trig_type,
	},
	{
		.name = "central-high",
		.activate = bluecave_trig_high_activate,
		.trigger_type = &bluecave_central_trig_type,
	},
};

static int bluecave_central_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct bluecave_central_led *led;
	struct led_init_data init_data = {};
	int ret;

	led = devm_kzalloc(dev, sizeof(*led), GFP_KERNEL);
	if (!led)
		return -ENOMEM;

	led->gpios = devm_gpiod_get_array(dev, NULL, GPIOD_OUT_LOW);
	if (IS_ERR(led->gpios))
		return dev_err_probe(dev, PTR_ERR(led->gpios),
				     "failed to get central LED GPIOs\n");

	if (led->gpios->ndescs != BLUECAVE_CENTRAL_LEVELS) {
		dev_err(dev, "expected %u GPIOs, got %u\n",
			BLUECAVE_CENTRAL_LEVELS, led->gpios->ndescs);
		return -EINVAL;
	}

	mutex_init(&led->lock);

	led->cdev.max_brightness = BLUECAVE_CENTRAL_LEVELS;
	led->cdev.brightness_set_blocking = bluecave_central_set;
	led->cdev.trigger_type = &bluecave_central_trig_type;

	init_data.fwnode = dev_fwnode(dev);

	ret = devm_led_classdev_register_ext(dev, &led->cdev, &init_data);
	if (ret)
		return dev_err_probe(dev, ret,
				     "failed to register central LED\n");

	return 0;
}

static const struct of_device_id bluecave_central_of_match[] = {
	{ .compatible = "asus,bluecave-central-led" },
	{ /* sentinel */ }
};
MODULE_DEVICE_TABLE(of, bluecave_central_of_match);

static struct platform_driver bluecave_central_driver = {
	.probe = bluecave_central_probe,
	.driver = {
		.name = "leds-bluecave-central",
		.of_match_table = bluecave_central_of_match,
	},
};
static int __init bluecave_central_init(void)
{
	int i, ret;

	/* Register the global private triggers once per module lifetime rather
	 * than inside probe(), preventing list_head corruption if multiple
	 * instances probe or rebind.
	 */
	for (i = 0; i < ARRAY_SIZE(bluecave_central_triggers); i++) {
		ret = led_trigger_register(&bluecave_central_triggers[i]);
		if (ret) {
			while (--i >= 0)
				led_trigger_unregister(&bluecave_central_triggers[i]);
			return ret;
		}
	}

	ret = platform_driver_register(&bluecave_central_driver);
	if (ret) {
		for (i = ARRAY_SIZE(bluecave_central_triggers) - 1; i >= 0; i--)
			led_trigger_unregister(&bluecave_central_triggers[i]);
		return ret;
	}

	return 0;
}

static void __exit bluecave_central_exit(void)
{
	int i;

	platform_driver_unregister(&bluecave_central_driver);
	for (i = ARRAY_SIZE(bluecave_central_triggers) - 1; i >= 0; i--)
		led_trigger_unregister(&bluecave_central_triggers[i]);
}

module_init(bluecave_central_init);
module_exit(bluecave_central_exit);

MODULE_DESCRIPTION("ASUS Blue Cave 3-level GPIO central LED driver");
MODULE_LICENSE("GPL");
