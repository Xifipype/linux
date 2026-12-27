// SPDX-License-Identifier: GPL-2.0-only
/*
 * Thermistor readings of the MT6685 PMIC on MediaTek MT6878
 *
 * The PMIC measures the thermistors on its own and the SPMI controller of the
 * SoC keeps the latest result of each input in a register. The conversion
 * follows board_temp.c in the kernel that MediaTek ships.
 */

#include <linux/bitfield.h>
#include <linux/iio/iio.h>
#include <linux/iopoll.h>
#include <linux/math64.h>
#include <linux/module.h>
#include <linux/platform_device.h>

#define TIA_PULLUP		GENMASK(17, 16)
#define TIA_VALID		BIT(15)
#define TIA_DATA		GENMASK(14, 0)

/* The full scale is the voltage that feeds the pull-ups */
#define TIA_FULL_SCALE		BIT(15)
#define TIA_VREF_10UV		184000

/* The PMIC picks the pull-up that fits the resistance */
static const u32 tia_pullup_ohm[] = { 100000, 30000, 400000 };

static int tia_read_raw(struct iio_dev *indio_dev, const struct iio_chan_spec *chan,
			int *val, int *val2, long mask)
{
	void __iomem *base = *(void __iomem **)iio_priv(indio_dev);
	u32 data, pullup, volt;
	int ret;

	if (mask != IIO_CHAN_INFO_PROCESSED)
		return -EINVAL;

	/* The result is invalid for a moment when the PMIC changes the pull-up */
	ret = readl_poll_timeout(base + chan->address, data, data & TIA_VALID,
				 1000, 3000);
	if (ret)
		return ret;

	pullup = FIELD_GET(TIA_PULLUP, data);
	if (pullup >= ARRAY_SIZE(tia_pullup_ohm))
		return -EIO;

	volt = FIELD_GET(TIA_DATA, data) * (u64)TIA_VREF_10UV / TIA_FULL_SCALE;
	*val = div_u64((u64)volt * tia_pullup_ohm[pullup], TIA_VREF_10UV - volt);

	/* A shorted or missing sensor is not a temperature */
	return *val ? IIO_VAL_INT : -EIO;
}

static const struct iio_info tia_iio_info = {
	.read_raw = tia_read_raw,
};

#define TIA_CHAN(n) {						\
	.type = IIO_RESISTANCE,					\
	.indexed = 1,						\
	.channel = (n),						\
	.address = (n) * 4,					\
	.info_mask_separate = BIT(IIO_CHAN_INFO_PROCESSED),	\
}

static const struct iio_chan_spec tia_channels[] = {
	TIA_CHAN(0),
	TIA_CHAN(1),
	TIA_CHAN(2),
	TIA_CHAN(3),
	TIA_CHAN(4),
};

static int tia_probe(struct platform_device *pdev)
{
	struct iio_dev *indio_dev;
	void __iomem *base;

	base = devm_platform_ioremap_resource(pdev, 0);
	if (IS_ERR(base))
		return PTR_ERR(base);

	indio_dev = devm_iio_device_alloc(&pdev->dev, sizeof(base));
	if (!indio_dev)
		return -ENOMEM;

	*(void __iomem **)iio_priv(indio_dev) = base;
	indio_dev->name = "mt6878-tia";
	indio_dev->info = &tia_iio_info;
	indio_dev->modes = INDIO_DIRECT_MODE;
	indio_dev->channels = tia_channels;
	indio_dev->num_channels = ARRAY_SIZE(tia_channels);

	return devm_iio_device_register(&pdev->dev, indio_dev);
}

static const struct of_device_id tia_of_match[] = {
	{ .compatible = "mediatek,mt6878-tia" },
	{ }
};
MODULE_DEVICE_TABLE(of, tia_of_match);

static struct platform_driver tia_driver = {
	.driver = {
		.name = "mt6878-tia",
		.of_match_table = tia_of_match,
	},
	.probe = tia_probe,
};
module_platform_driver(tia_driver);

MODULE_DESCRIPTION("MediaTek MT6878 thermistor readings of the MT6685 PMIC");
MODULE_LICENSE("GPL");
