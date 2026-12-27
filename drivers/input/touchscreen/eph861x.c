// SPDX-License-Identifier: GPL-2.0-only
/*
 * ESWIN EPH861x SPI touchscreen driver
 *
 * Every message is a type byte, a little endian length and the payload. The
 * host reads the three header bytes first and then the whole message. The
 * controller runs from its own flash, the driver loads no firmware.
 *
 * Based on the vendor driver in the kernel sources of Nothing.
 */

#include <linux/completion.h>
#include <linux/crc8.h>
#include <linux/delay.h>
#include <linux/gpio/consumer.h>
#include <linux/input.h>
#include <linux/input/mt.h>
#include <linux/input/touchscreen.h>
#include <linux/interrupt.h>
#include <linux/module.h>
#include <linux/regulator/consumer.h>
#include <linux/spi/spi.h>
#include <linux/unaligned.h>

#include <drm/drm_panel.h>

#define EPH861X_HEADER_LEN		3
#define EPH861X_MAX_LEN			3072
#define EPH861X_MAX_TOUCHES		10

#define EPH861X_MSG_DEVICE_INFO		0x01
#define EPH861X_MSG_REPORT		0x23

/* Payload of the device information, the last byte is a CRC8 of the others */
#define EPH861X_INFO_LEN		9

/* A report holds events: type in the upper nibble, length in the lower one */
#define EPH861X_EVENT_CONTACT		1
#define EPH861X_EVENT_RELEASE		2
#define EPH861X_EVENT_HOVER		3
#define EPH861X_EVENT_TOUCH_LEN		7

DECLARE_CRC8_TABLE(eph861x_crc);

struct eph861x {
	struct spi_device *spi;
	struct input_dev *input;
	struct touchscreen_properties prop;
	struct regulator *vdd;
	struct gpio_desc *dvdd_gpio;
	struct gpio_desc *reset_gpio;
	struct completion irq_done;
	struct drm_panel_follower follower;
	bool asleep;
	u8 *tx;
	u8 *rx;
};

static int eph861x_read(struct eph861x *ts, size_t len)
{
	struct spi_transfer xfer = {
		.tx_buf = ts->tx,
		.rx_buf = ts->rx,
		.len = len,
	};
	int i, ret;

	for (i = 0; i < 2; i++) {
		ret = spi_sync_transfer(ts->spi, &xfer, 1);
		if (ret)
			return ret;
		if (ts->rx[0] != 0xff && (ts->rx[0] || ts->rx[1] || ts->rx[2]))
			return 0;
		/* The controller was not ready */
		fsleep(200);
	}

	return -EIO;
}

/* Returns the length of the message in ts->rx */
static int eph861x_read_msg(struct eph861x *ts)
{
	size_t len;
	int ret;

	ret = eph861x_read(ts, EPH861X_HEADER_LEN);
	if (ret)
		return ret;

	len = EPH861X_HEADER_LEN + get_unaligned_le16(&ts->rx[1]);
	if (len > EPH861X_MAX_LEN)
		return -EMSGSIZE;

	fsleep(50);
	return eph861x_read(ts, len) ?: len;
}

static void eph861x_report(struct eph861x *ts, const u8 *p, const u8 *end)
{
	for (; p < end; p += 1 + (p[0] & 0x0f)) {
		u8 type = p[0] >> 4;

		if (type < EPH861X_EVENT_CONTACT || type > EPH861X_EVENT_HOVER)
			continue;
		if ((p[0] & 0x0f) < EPH861X_EVENT_TOUCH_LEN ||
		    end - p <= EPH861X_EVENT_TOUCH_LEN ||
		    p[1] >= EPH861X_MAX_TOUCHES)
			break;

		input_mt_slot(ts->input, p[1]);
		if (!input_mt_report_slot_state(ts->input, MT_TOOL_FINGER,
						type == EPH861X_EVENT_CONTACT))
			continue;

		touchscreen_report_pos(ts->input, &ts->prop,
				       get_unaligned_le16(&p[2]),
				       get_unaligned_le16(&p[4]), true);
		input_report_abs(ts->input, ABS_MT_TOUCH_MINOR, p[6]);
		input_report_abs(ts->input, ABS_MT_TOUCH_MAJOR, p[7]);
	}

	input_mt_sync_frame(ts->input);
	input_sync(ts->input);
}

static irqreturn_t eph861x_irq(int irq, void *data)
{
	struct eph861x *ts = data;
	int len;

	len = eph861x_read_msg(ts);
	if (len > 0 && ts->rx[0] == EPH861X_MSG_REPORT)
		eph861x_report(ts, ts->rx + EPH861X_HEADER_LEN, ts->rx + len);

	complete(&ts->irq_done);
	return IRQ_HANDLED;
}

static int eph861x_read_info(struct eph861x *ts)
{
	static const u8 request[] = { EPH861X_MSG_DEVICE_INFO, 0, 0 };
	const u8 *info = ts->rx + EPH861X_HEADER_LEN;
	int i, len, ret;

	memcpy(ts->tx, request, sizeof(request));
	ret = spi_write(ts->spi, ts->tx, sizeof(request));
	memset(ts->tx, 0xff, sizeof(request));
	if (ret)
		return ret;
	fsleep(100);

	/* Other messages can be waiting before the answer */
	for (i = 0; i < 5; i++) {
		len = eph861x_read_msg(ts);
		if (len < 0)
			return len;
		if (ts->rx[0] == EPH861X_MSG_DEVICE_INFO &&
		    len >= EPH861X_HEADER_LEN + EPH861X_INFO_LEN &&
		    crc8(eph861x_crc, info, EPH861X_INFO_LEN - 1, 0) ==
		    info[EPH861X_INFO_LEN - 1])
			break;
	}
	if (i == 5)
		return -EIO;

	/* Without a version the boot loader is running */
	if (!info[2] && !get_unaligned_le16(&info[3]))
		return -ENODEV;

	dev_info(&ts->spi->dev, "product %u.%u, firmware %u.%u, protocol %u\n",
		 info[0], info[1], info[2], get_unaligned_le16(&info[3]),
		 info[7]);
	return 0;
}

static void eph861x_power_off(void *data)
{
	struct eph861x *ts = data;

	gpiod_set_value_cansleep(ts->reset_gpio, 1);
	regulator_disable(ts->vdd);
	gpiod_set_value_cansleep(ts->dvdd_gpio, 0);
}

static int eph861x_power_on(struct eph861x *ts)
{
	int ret;

	ret = regulator_enable(ts->vdd);
	if (ret)
		return ret;

	gpiod_set_value_cansleep(ts->dvdd_gpio, 1);
	msleep(150);
	gpiod_set_value_cansleep(ts->reset_gpio, 0);
	msleep(100);

	return devm_add_action_or_reset(&ts->spi->dev, eph861x_power_off, ts);
}

static void eph861x_sleep(struct eph861x *ts)
{
	if (ts->asleep)
		return;

	ts->asleep = true;
	disable_irq(ts->spi->irq);
	input_mt_drop_unused(ts->input);
	input_mt_sync_frame(ts->input);
	input_sync(ts->input);
}

static void eph861x_wake(struct eph861x *ts)
{
	if (!ts->asleep)
		return;

	ts->asleep = false;
	enable_irq(ts->spi->irq);
}

static int eph861x_panel_prepared(struct drm_panel_follower *follower)
{
	eph861x_wake(container_of(follower, struct eph861x, follower));
	return 0;
}

static int eph861x_panel_unpreparing(struct drm_panel_follower *follower)
{
	eph861x_sleep(container_of(follower, struct eph861x, follower));
	return 0;
}

static const struct drm_panel_follower_funcs eph861x_follower_funcs = {
	.panel_prepared = eph861x_panel_prepared,
	.panel_unpreparing = eph861x_panel_unpreparing,
};

static int eph861x_probe(struct spi_device *spi)
{
	struct device *dev = &spi->dev;
	struct input_dev *input;
	struct eph861x *ts;
	int i, ret;

	spi->mode = SPI_MODE_3;
	spi->cs_setup.value = 100;
	spi->cs_setup.unit = SPI_DELAY_UNIT_USECS;
	ret = spi_setup(spi);
	if (ret)
		return ret;

	ts = devm_kzalloc(dev, sizeof(*ts), GFP_KERNEL);
	if (!ts)
		return -ENOMEM;

	ts->spi = spi;
	ts->tx = devm_kmalloc(dev, EPH861X_MAX_LEN, GFP_KERNEL);
	ts->rx = devm_kmalloc(dev, EPH861X_MAX_LEN, GFP_KERNEL);
	input = devm_input_allocate_device(dev);
	if (!ts->tx || !ts->rx || !input)
		return -ENOMEM;
	ts->input = input;
	memset(ts->tx, 0xff, EPH861X_MAX_LEN);
	init_completion(&ts->irq_done);
	crc8_populate_lsb(eph861x_crc, 0x8c);
	spi_set_drvdata(spi, ts);

	ts->vdd = devm_regulator_get(dev, "vdd");
	if (IS_ERR(ts->vdd))
		return dev_err_probe(dev, PTR_ERR(ts->vdd), "no vdd\n");
	ts->dvdd_gpio = devm_gpiod_get(dev, "dvdd", GPIOD_OUT_LOW);
	if (IS_ERR(ts->dvdd_gpio))
		return dev_err_probe(dev, PTR_ERR(ts->dvdd_gpio), "no dvdd\n");
	ts->reset_gpio = devm_gpiod_get(dev, "reset", GPIOD_OUT_HIGH);
	if (IS_ERR(ts->reset_gpio))
		return dev_err_probe(dev, PTR_ERR(ts->reset_gpio), "no reset\n");

	input->name = "ESWIN EPH861x Touchscreen";
	input->id.bustype = BUS_SPI;
	input_set_abs_params(input, ABS_MT_POSITION_X, 0, 1079, 0, 0);
	input_set_abs_params(input, ABS_MT_POSITION_Y, 0, 2391, 0, 0);
	input_set_abs_params(input, ABS_MT_TOUCH_MAJOR, 0, 255, 0, 0);
	input_set_abs_params(input, ABS_MT_TOUCH_MINOR, 0, 255, 0, 0);
	touchscreen_parse_properties(input, true, &ts->prop);
	ret = input_mt_init_slots(input, EPH861X_MAX_TOUCHES, INPUT_MT_DIRECT);
	if (ret)
		return ret;

	/* The controller raises its first interrupt when it has booted */
	ret = devm_request_threaded_irq(dev, spi->irq, NULL, eph861x_irq,
					IRQF_TRIGGER_FALLING | IRQF_ONESHOT,
					dev_name(dev), ts);
	if (ret)
		return ret;

	ret = eph861x_power_on(ts);
	if (ret)
		return dev_err_probe(dev, ret, "failed to power on\n");
	wait_for_completion_timeout(&ts->irq_done, msecs_to_jiffies(100));

	disable_irq(spi->irq);
	for (i = 0; i < 5; i++) {
		ret = eph861x_read_info(ts);
		if (!ret)
			break;
	}
	enable_irq(spi->irq);
	if (ret)
		return dev_err_probe(dev, ret, "no answer from the controller\n");

	if (drm_is_panel_follower(dev)) {
		ts->follower.funcs = &eph861x_follower_funcs;
		ret = devm_drm_panel_add_follower(dev, &ts->follower);
		if (ret)
			return dev_err_probe(dev, ret, "failed to follow the panel\n");
	}

	return input_register_device(input);
}

static int eph861x_suspend(struct device *dev)
{
	eph861x_sleep(dev_get_drvdata(dev));
	return 0;
}

static int eph861x_resume(struct device *dev)
{
	struct eph861x *ts = dev_get_drvdata(dev);

	/* Otherwise the panel wakes it */
	if (!ts->follower.funcs)
		eph861x_wake(ts);
	return 0;
}

static DEFINE_SIMPLE_DEV_PM_OPS(eph861x_pm_ops, eph861x_suspend, eph861x_resume);

static const struct of_device_id eph861x_of_match[] = {
	{ .compatible = "eswin,eph861x" },
	{ }
};
MODULE_DEVICE_TABLE(of, eph861x_of_match);

static const struct spi_device_id eph861x_id[] = {
	{ "eph861x" },
	{ }
};
MODULE_DEVICE_TABLE(spi, eph861x_id);

static struct spi_driver eph861x_driver = {
	.driver = {
		.name = "eph861x",
		.of_match_table = eph861x_of_match,
		.pm = pm_sleep_ptr(&eph861x_pm_ops),
	},
	.id_table = eph861x_id,
	.probe = eph861x_probe,
};
module_spi_driver(eph861x_driver);

MODULE_DESCRIPTION("ESWIN EPH861x SPI touchscreen driver");
MODULE_LICENSE("GPL");
