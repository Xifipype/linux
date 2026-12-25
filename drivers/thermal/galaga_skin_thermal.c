// SPDX-License-Identifier: GPL-2.0-only
/*
 * Skin temperature of the Nothing CMF Phone 2 Pro
 *
 * The outside of the phone has no sensor. Its temperature follows the
 * thermistors on the board in a linear way. The coefficients are those that the
 * vendor found for this phone.
 */

#include <linux/iio/consumer.h>
#include <linux/minmax.h>
#include <linux/module.h>
#include <linux/platform_device.h>
#include <linux/thermal.h>

enum { BOARD, WIFI, CAMERA, CHARGER, AP, NRPA, NUM_INPUTS };

static const char * const skin_inputs[] = {
	[BOARD] = "board",
	[WIFI] = "wifi",
	[CAMERA] = "camera",
	[CHARGER] = "charger",
	[AP] = "ap",
	[NRPA] = "nrpa",
};

/* What the thermistors can measure, in m°C */
#define SKIN_INPUT_MIN		(-39999)
#define SKIN_INPUT_MAX		100000

/* A surface this much hotter than the SoC is an error of the model */
#define SKIN_ABOVE_AP_MAX	20000

/* weight: 1/1000, offset: m°C */
static const struct {
	int weight[NUM_INPUTS];
	int offset;
} skin_surfaces[] = {
	{ { 1000, 274, 293, 28, -127, -533 }, 2761 },	/* front */
	{ { 1000, 754, 19, -612, -434, 145 }, 3571 },	/* frame */
	{ { 272, 445, 119, 1, -409, 488 }, 3053 },	/* back */
};

struct skin_thermal {
	struct iio_channel *input[NUM_INPUTS];
};

static int skin_get_temp(struct thermal_zone_device *tz, int *temp)
{
	struct skin_thermal *skin = thermal_zone_device_priv(tz);
	int input[NUM_INPUTS], max = 0, sum, ret, i, j;

	for (i = 0; i < NUM_INPUTS; i++) {
		ret = iio_read_channel_processed(skin->input[i], &input[i]);
		if (ret < 0)
			return ret;
		if (input[i] < SKIN_INPUT_MIN || input[i] > SKIN_INPUT_MAX)
			return -ERANGE;
	}

	for (i = 0; i < ARRAY_SIZE(skin_surfaces); i++) {
		sum = 0;
		for (j = 0; j < NUM_INPUTS; j++)
			sum += skin_surfaces[i].weight[j] * input[j];
		sum = sum / 1000 + skin_surfaces[i].offset;

		if (sum > input[AP] + SKIN_ABOVE_AP_MAX)
			sum = input[AP];
		max = max(max, sum);
	}

	*temp = max;
	return 0;
}

static const struct thermal_zone_device_ops skin_ops = {
	.get_temp = skin_get_temp,
};

static int skin_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct thermal_zone_device *tz;
	struct skin_thermal *skin;
	int i;

	skin = devm_kzalloc(dev, sizeof(*skin), GFP_KERNEL);
	if (!skin)
		return -ENOMEM;

	for (i = 0; i < NUM_INPUTS; i++) {
		skin->input[i] = devm_iio_channel_get(dev, skin_inputs[i]);
		if (IS_ERR(skin->input[i]))
			return dev_err_probe(dev, PTR_ERR(skin->input[i]),
					     "no %s temperature\n", skin_inputs[i]);
	}

	tz = devm_thermal_of_zone_register(dev, 0, skin, &skin_ops);
	if (IS_ERR(tz))
		return dev_err_probe(dev, PTR_ERR(tz), "no thermal zone\n");

	return 0;
}

static const struct of_device_id skin_of_match[] = {
	{ .compatible = "nothing,galaga-skin-thermal" },
	{ }
};
MODULE_DEVICE_TABLE(of, skin_of_match);

static struct platform_driver skin_driver = {
	.driver = {
		.name = "galaga-skin-thermal",
		.of_match_table = skin_of_match,
	},
	.probe = skin_probe,
};
module_platform_driver(skin_driver);

MODULE_DESCRIPTION("Skin temperature of the Nothing CMF Phone 2 Pro");
MODULE_LICENSE("GPL");
