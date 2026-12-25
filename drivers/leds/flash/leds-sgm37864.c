// SPDX-License-Identifier: GPL-2.0
/*
 * SG Micro SGM37864 and Orient Chip OCP81375 dual flash LED drivers
 *
 * Both chips share one register map and differ in the chip ID and in the
 * current per brightness step.
 *
 * Register use and current scales are taken from the sgm37864 and ocp81375
 * drivers in the Nothing kernel sources, Copyright (c) 2019 MediaTek Inc.
 */

#include <linux/bitfield.h>
#include <linux/cleanup.h>
#include <linux/delay.h>
#include <linux/gpio/consumer.h>
#include <linux/i2c.h>
#include <linux/led-class-flash.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/property.h>
#include <linux/regmap.h>
#include <media/v4l2-flash-led-class.h>

#define SGM37864_REG_ENABLE		0x01
#define   SGM37864_LEDS			GENMASK(1, 0)
#define   SGM37864_MODE			GENMASK(3, 2)
#define     SGM37864_MODE_TORCH		2
#define     SGM37864_MODE_FLASH		3
#define SGM37864_REG_FLASH(_id)		(0x03 + (_id))
#define SGM37864_REG_TORCH(_id)		(0x05 + (_id))
#define SGM37864_REG_TIMING		0x08
#define   SGM37864_FLASH_TIMEOUT	GENMASK(3, 0)
#define SGM37864_REG_FLAGS1		0x0a
#define   SGM37864_VOUT_SHORT		BIT(6)
#define   SGM37864_LED_SHORT		GENMASK(5, 4)
#define   SGM37864_CURRENT_LIMIT	BIT(3)
#define   SGM37864_THERMAL_SHUTDOWN	BIT(2)
#define   SGM37864_UVLO			BIT(1)
#define   SGM37864_TIMEOUT		BIT(0)
#define SGM37864_REG_FLAGS2		0x0b
#define   SGM37864_IVFM_TRIP		BIT(2)
#define   SGM37864_OVP			BIT(1)
#define SGM37864_REG_ID			0x0c

#define SGM37864_NUM_LEDS		2

struct sgm37864_info {
	u8 id;
	struct led_flash_setting flash;		/* uA */
	struct led_flash_setting torch;		/* uA */
};

struct sgm37864_led {
	struct led_classdev_flash flash;
	struct sgm37864 *chip;
	u32 id;
};

struct sgm37864 {
	struct device *dev;
	struct regmap *regmap;
	const struct sgm37864_info *info;
	struct mutex lock;	/* protects the mode shared by both LEDs */
	struct sgm37864_led leds[SGM37864_NUM_LEDS];
};

static const struct sgm37864_info sgm37864_infos[] = {
	{	/* SGM37864 */
		.id = 0x11,
		.flash = { .min = 3910, .max = 2000000, .step = 7830 },
		.torch = { .min = 980, .max = 500000, .step = 1960 },
	}, {	/* OCP81375 */
		.id = 0x3a,
		.flash = { .min = 15630, .max = 2000000, .step = 15630 },
		.torch = { .min = 3900, .max = 499200, .step = 3900 },
	},
};

/* 40 ms steps up to 400 ms, then 200 ms steps */
static const struct led_flash_setting sgm37864_timeout = {
	.min = 40000, .max = 1600000, .step = 40000,
};

static struct sgm37864_led *to_sgm37864_led(struct led_classdev_flash *flash)
{
	return container_of(flash, struct sgm37864_led, flash);
}

/* Reading the flags clears them */
static int sgm37864_fault_get(struct led_classdev_flash *flash, u32 *fault)
{
	struct regmap *regmap = to_sgm37864_led(flash)->chip->regmap;
	unsigned int flags1, flags2;
	int ret;

	ret = regmap_read(regmap, SGM37864_REG_FLAGS1, &flags1);
	if (ret)
		return ret;

	ret = regmap_read(regmap, SGM37864_REG_FLAGS2, &flags2);
	if (ret)
		return ret;

	*fault = 0;
	if (flags1 & (SGM37864_VOUT_SHORT | SGM37864_LED_SHORT))
		*fault |= LED_FAULT_SHORT_CIRCUIT;
	if (flags1 & SGM37864_CURRENT_LIMIT)
		*fault |= LED_FAULT_OVER_CURRENT;
	if (flags1 & SGM37864_THERMAL_SHUTDOWN)
		*fault |= LED_FAULT_OVER_TEMPERATURE;
	if (flags1 & SGM37864_UVLO || flags2 & SGM37864_IVFM_TRIP)
		*fault |= LED_FAULT_INPUT_VOLTAGE;
	if (flags1 & SGM37864_TIMEOUT)
		*fault |= LED_FAULT_TIMEOUT;
	/* Also raised by an open LED */
	if (flags2 & SGM37864_OVP)
		*fault |= LED_FAULT_OVER_VOLTAGE;

	return 0;
}

/* Switch one LED on or off in torch or flash mode, called with the lock held */
static int sgm37864_switch(struct sgm37864_led *led, unsigned int mode, bool on)
{
	struct regmap *regmap = led->chip->regmap;
	unsigned int val, active, leds;
	u32 fault;
	int ret;

	ret = regmap_read(regmap, SGM37864_REG_ENABLE, &val);
	if (ret)
		return ret;

	active = FIELD_GET(SGM37864_MODE, val);
	if (active && active != mode)
		return on ? -EBUSY : 0;

	/* A fault or the flash timeout clears the mode but not the LED bits */
	leds = active ? FIELD_GET(SGM37864_LEDS, val) : 0;

	if (on) {
		/* The chip stays in standby until old faults have been read */
		if (!active) {
			ret = sgm37864_fault_get(&led->flash, &fault);
			if (ret)
				return ret;
		}
		leds |= BIT(led->id);
	} else {
		leds &= ~BIT(led->id);
	}

	val = FIELD_PREP(SGM37864_LEDS, leds);
	if (leds)
		val |= FIELD_PREP(SGM37864_MODE, mode);

	return regmap_update_bits(regmap, SGM37864_REG_ENABLE,
				  SGM37864_MODE | SGM37864_LEDS, val);
}

static int sgm37864_torch_set(struct led_classdev *lcdev,
			      enum led_brightness level)
{
	struct sgm37864_led *led = to_sgm37864_led(lcdev_to_flcdev(lcdev));
	struct sgm37864 *chip = led->chip;
	int ret;

	guard(mutex)(&chip->lock);

	if (level) {
		ret = regmap_write(chip->regmap, SGM37864_REG_TORCH(led->id),
				   level - 1);
		if (ret)
			return ret;
	}

	return sgm37864_switch(led, SGM37864_MODE_TORCH, level);
}

static int sgm37864_flash_brightness_set(struct led_classdev_flash *flash,
					 u32 brightness)
{
	struct sgm37864_led *led = to_sgm37864_led(flash);
	struct led_flash_setting *s = &flash->brightness;

	return regmap_write(led->chip->regmap, SGM37864_REG_FLASH(led->id),
			    (brightness - s->min) / s->step);
}

/* The LEDs share the timeout register, so it is written with each strobe */
static int sgm37864_timeout_set(struct led_classdev_flash *flash, u32 timeout)
{
	return 0;
}

static int sgm37864_strobe_set(struct led_classdev_flash *flash, bool state)
{
	struct sgm37864_led *led = to_sgm37864_led(flash);
	struct sgm37864 *chip = led->chip;
	u32 timeout = flash->timeout.val;
	int ret;

	guard(mutex)(&chip->lock);

	if (state) {
		ret = regmap_update_bits(chip->regmap, SGM37864_REG_TIMING,
					 SGM37864_FLASH_TIMEOUT,
					 timeout > 400000 ?
					 timeout / 200000 + 7 :
					 timeout / 40000 - 1);
		if (ret)
			return ret;
	}

	return sgm37864_switch(led, SGM37864_MODE_FLASH, state);
}

static int sgm37864_strobe_get(struct led_classdev_flash *flash, bool *state)
{
	struct sgm37864_led *led = to_sgm37864_led(flash);
	unsigned int val;
	int ret;

	ret = regmap_read(led->chip->regmap, SGM37864_REG_ENABLE, &val);
	if (ret)
		return ret;

	*state = FIELD_GET(SGM37864_MODE, val) == SGM37864_MODE_FLASH &&
		 val & BIT(led->id);

	return 0;
}

static const struct led_flash_ops sgm37864_flash_ops = {
	.flash_brightness_set = sgm37864_flash_brightness_set,
	.strobe_set = sgm37864_strobe_set,
	.strobe_get = sgm37864_strobe_get,
	.timeout_set = sgm37864_timeout_set,
	.fault_get = sgm37864_fault_get,
};

/* Fill a setting with the range of the chip, limited by a property */
static int sgm37864_read_limit(struct sgm37864 *chip,
			       struct fwnode_handle *child, const char *prop,
			       const struct led_flash_setting *range,
			       struct led_flash_setting *s)
{
	u32 max;
	int ret;

	ret = fwnode_property_read_u32(child, prop, &max);
	if (!ret && max < range->min)
		ret = -EINVAL;
	if (ret)
		return dev_err_probe(chip->dev, ret, "bad %s\n", prop);

	*s = *range;
	s->max = min(max, range->max);
	s->max -= (s->max - s->min) % s->step;
	s->val = s->max;

	return 0;
}

static void sgm37864_v4l2_release(void *v4l2_flash)
{
	v4l2_flash_release(v4l2_flash);
}

static int sgm37864_led_register(struct sgm37864 *chip,
				 struct fwnode_handle *child)
{
	struct led_init_data init_data = { .fwnode = child };
	struct v4l2_flash_config config = {
		.flash_faults = LED_FAULT_OVER_VOLTAGE | LED_FAULT_TIMEOUT |
				LED_FAULT_OVER_TEMPERATURE |
				LED_FAULT_SHORT_CIRCUIT |
				LED_FAULT_OVER_CURRENT |
				LED_FAULT_INPUT_VOLTAGE,
	};
	struct led_flash_setting *torch = &config.intensity;
	struct device *dev = chip->dev;
	struct v4l2_flash *v4l2_flash;
	struct sgm37864_led *led;
	struct led_classdev *lcdev;
	u32 id;
	int ret;

	ret = fwnode_property_read_u32(child, "reg", &id);
	if (ret || id >= SGM37864_NUM_LEDS || chip->leds[id].chip)
		return dev_err_probe(dev, -EINVAL, "bad LED output\n");

	led = &chip->leds[id];
	led->chip = chip;
	led->id = id;

	ret = sgm37864_read_limit(chip, child, "led-max-microamp",
				  &chip->info->torch, torch);
	if (ret)
		return ret;

	ret = sgm37864_read_limit(chip, child, "flash-max-microamp",
				  &chip->info->flash, &led->flash.brightness);
	if (ret)
		return ret;

	ret = sgm37864_read_limit(chip, child, "flash-max-timeout-us",
				  &sgm37864_timeout, &led->flash.timeout);
	if (ret)
		return ret;

	lcdev = &led->flash.led_cdev;
	lcdev->max_brightness = (torch->max - torch->min) / torch->step + 1;
	lcdev->brightness_set_blocking = sgm37864_torch_set;
	lcdev->flags |= LED_DEV_CAP_FLASH;
	led->flash.ops = &sgm37864_flash_ops;

	ret = sgm37864_flash_brightness_set(&led->flash,
					    led->flash.brightness.val);
	if (ret)
		return ret;

	ret = devm_led_classdev_flash_register_ext(dev, &led->flash,
						   &init_data);
	if (ret)
		return dev_err_probe(dev, ret, "failed to register LED\n");

	strscpy(config.dev_name, lcdev->dev->kobj.name);
	v4l2_flash = v4l2_flash_init(dev, child, &led->flash, NULL, &config);
	if (IS_ERR(v4l2_flash))
		return dev_err_probe(dev, PTR_ERR(v4l2_flash),
				     "failed to register V4L2 flash\n");

	return devm_add_action_or_reset(dev, sgm37864_v4l2_release, v4l2_flash);
}

static void sgm37864_disable(void *enable)
{
	gpiod_set_value_cansleep(enable, 0);
}

static const struct regmap_config sgm37864_regmap_config = {
	.reg_bits = 8,
	.val_bits = 8,
	.max_register = 0x0d,
};

static int sgm37864_probe(struct i2c_client *client)
{
	struct device *dev = &client->dev;
	struct gpio_desc *enable;
	struct sgm37864 *chip;
	unsigned int id, i;
	int ret;

	chip = devm_kzalloc(dev, sizeof(*chip), GFP_KERNEL);
	if (!chip)
		return -ENOMEM;

	chip->dev = dev;

	ret = devm_mutex_init(dev, &chip->lock);
	if (ret)
		return ret;

	chip->regmap = devm_regmap_init_i2c(client, &sgm37864_regmap_config);
	if (IS_ERR(chip->regmap))
		return PTR_ERR(chip->regmap);

	/* Low turns the chip off and resets all registers */
	enable = devm_gpiod_get(dev, "enable", GPIOD_OUT_LOW);
	if (IS_ERR(enable))
		return dev_err_probe(dev, PTR_ERR(enable),
				     "failed to get enable GPIO\n");

	ret = devm_add_action_or_reset(dev, sgm37864_disable, enable);
	if (ret)
		return ret;

	gpiod_set_value_cansleep(enable, 1);
	fsleep(5000);

	ret = regmap_read(chip->regmap, SGM37864_REG_ID, &id);
	if (ret)
		return dev_err_probe(dev, ret, "failed to read chip ID\n");

	for (i = 0; i < ARRAY_SIZE(sgm37864_infos); i++)
		if (sgm37864_infos[i].id == id)
			chip->info = &sgm37864_infos[i];
	if (!chip->info)
		return dev_err_probe(dev, -ENODEV, "unknown chip ID %#x\n", id);

	/*
	 * Replace the high reset values. On the OCP81375 this also clears the
	 * bits in the LED1 registers that make LED2 follow LED1.
	 */
	for (i = SGM37864_REG_FLASH(0); i <= SGM37864_REG_TORCH(1); i++) {
		ret = regmap_write(chip->regmap, i, 0);
		if (ret)
			return ret;
	}

	device_for_each_child_node_scoped(dev, child) {
		ret = sgm37864_led_register(chip, child);
		if (ret)
			return ret;
	}

	return 0;
}

static const struct of_device_id sgm37864_of_match[] = {
	{ .compatible = "ocs,ocp81375" },
	{ .compatible = "sgmicro,sgm37864" },
	{ }
};
MODULE_DEVICE_TABLE(of, sgm37864_of_match);

static struct i2c_driver sgm37864_driver = {
	.driver = {
		.name = "sgm37864",
		.of_match_table = sgm37864_of_match,
	},
	.probe = sgm37864_probe,
};
module_i2c_driver(sgm37864_driver);

MODULE_DESCRIPTION("SG Micro SGM37864 and Orient Chip OCP81375 flash LED driver");
MODULE_LICENSE("GPL");
