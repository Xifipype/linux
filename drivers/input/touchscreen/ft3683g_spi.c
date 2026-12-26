// SPDX-License-Identifier: GPL-2.0-only
/*
 * FocalTech FT3683G SPI touchscreen driver for Nothing Phone (3a) Lite.
 * Uses the FocalTech SPI v2 framed protocol with Kermit CRC-16 verification.
 *
 * The controller runs from its own flash, the driver loads no firmware.
 */

#include <linux/cleanup.h>
#include <linux/delay.h>
#include <linux/gpio/consumer.h>
#include <linux/input.h>
#include <linux/input/mt.h>
#include <linux/input/touchscreen.h>
#include <linux/interrupt.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/pm.h>
#include <linux/power_supply.h>
#include <linux/regulator/consumer.h>
#include <linux/slab.h>
#include <linux/workqueue.h>
#include <linux/platform_data/spi-mt65xx.h>
#include <linux/spi/spi.h>
#include <drm/drm_panel.h>

#define FTS_SPI_RETRY_COUNT		3
#define FTS_CS_HIGH_DELAY_US		150
#define FTS_SPI_DUMMY_BYTES		3
#define FTS_SPI_HEADER_LEN		7
#define FTS_MAX_BUS_BUF			256

#define FTS_CMD_WRITE			0x00
#define FTS_CMD_READ_CRC		(0x80 | 0x20)

#define FTS_REG_TOUCH_DATA		0x01
#define FTS_REG_CHARGER_MODE		0x8B
#define FTS_REG_CHIP_ID_H		0xA3
#define FTS_REG_CHIP_ID_L		0x9F
#define FTS_REG_POWER_MODE		0xA5
#define FTS_POWER_MODE_SLEEP		0x03
#define FTS_REG_FW_VER			0xA6
#define FTS_REG_VENDOR_ID		0xA8
#define FTS_REG_PRE_RESET		0xB6
#define FTS_REG_FINGER_EN		0xCF
#define FTS_FINGER_EN			0x02
#define FTS_REG_GESTURE_EN		0xD0
#define FTS_REG_GESTURE_ID		0xD3
#define FTS_GESTURE_DOUBLE_TAP		0x24
#define FTS_REG_FINGER_DATA		0xE1
#define FTS_FINGER_DATA_LEN		9
#define FTS_FINGER_EVENT		0x26

#define FT3683G_CHIP_ID_H		0x56
#define FT3683G_CHIP_ID_L		0x72

#define FTS_MAX_TOUCH_POINTS		10
#define FTS_ONE_TCH_LEN_V1		6
#define FTS_ONE_TCH_LEN_V2		8
#define FTS_TOUCH_DATA_LEN_V2		(FTS_MAX_TOUCH_POINTS * FTS_ONE_TCH_LEN_V2 + 4)

#define FTS_TOUCH_ETYPE_DEFAULT		0x00
#define FTS_TOUCH_ETYPE_V2		0x02

/* 0: down, 1: up, 2: contact, 3: none */
#define FTS_FLAG_UP			BIT(6)

struct ft3683g_ts {
	struct spi_device *spi;
	struct mtk_chip_config mtk_cfg;
	struct input_dev *input;
	struct input_dev *finger_input;
	struct touchscreen_properties prop;
	struct regulator *vdd;
	struct gpio_desc *dvdd_gpio;
	struct gpio_desc *reset_gpio;
	struct mutex bus_lock;	/* protects tx_buf and rx_buf */
	u8 *tx_buf;
	u8 *rx_buf;
	u8 *touch_buf;
	u32 max_touches;
	struct drm_panel_follower follower;
	struct work_struct wake_work;
	struct notifier_block psy_nb;
	struct work_struct charger_work;
	struct mutex state_lock;	/* protects the states below */
	bool charger;
	bool asleep;
	bool gesture;		/* asleep, but still looks for gestures */
	bool finger;		/* looks for a finger on the fingerprint sensor */
	bool finger_down;
};

static u16 ft3683g_crc_kermit(const u8 *data, size_t len)
{
	u16 crc = 0xffff;
	size_t i;
	int j;

	for (i = 0; i < len; i++) {
		crc ^= data[i];
		for (j = 0; j < 8; j++) {
			if (crc & 0x01)
				crc = (crc >> 1) ^ 0x8408;
			else
				crc >>= 1;
		}
	}

	return crc;
}

static int ft3683g_spi_xfer(struct ft3683g_ts *ts, size_t len)
{
	struct spi_transfer xfer = {
		.tx_buf = ts->tx_buf,
		.rx_buf = ts->rx_buf,
		.len = len,
	};
	struct spi_message msg;

	spi_message_init(&msg);
	spi_message_add_tail(&xfer, &msg);
	return spi_sync(ts->spi, &msg);
}

static int ft3683g_write(struct ft3683g_ts *ts, const u8 *buf, size_t len)
{
	size_t datalen, txlen;
	int i, ret = -EIO;

	if (!len || len - 1 + FTS_SPI_HEADER_LEN > FTS_MAX_BUS_BUF)
		return -EINVAL;

	datalen = len - 1;

	mutex_lock(&ts->bus_lock);
	memset(ts->tx_buf, 0, FTS_MAX_BUS_BUF);
	memset(ts->rx_buf, 0, FTS_MAX_BUS_BUF);

	ts->tx_buf[0] = buf[0];
	ts->tx_buf[1] = FTS_CMD_WRITE;
	ts->tx_buf[2] = (datalen >> 8) & 0xff;
	ts->tx_buf[3] = datalen & 0xff;
	txlen = 4;
	if (datalen > 0) {
		txlen += FTS_SPI_DUMMY_BYTES;
		memcpy(&ts->tx_buf[txlen], &buf[1], datalen);
		txlen += datalen;
	}

	for (i = 0; i < FTS_SPI_RETRY_COUNT; i++) {
		ret = ft3683g_spi_xfer(ts, txlen);
		if (!ret && (ts->rx_buf[3] & 0xa0) == 0)
			break;
		ret = -EIO;
		udelay(FTS_CS_HIGH_DELAY_US);
	}

	udelay(FTS_CS_HIGH_DELAY_US);
	mutex_unlock(&ts->bus_lock);
	return ret;
}

static int ft3683g_read(struct ft3683g_ts *ts, u8 reg, u8 *data, size_t datalen)
{
	size_t dp = 4 + FTS_SPI_DUMMY_BYTES;
	size_t txlen = dp + datalen + 2;
	u16 crc_calc, crc_read;
	int i, ret = -EIO;

	if (!datalen || txlen > FTS_MAX_BUS_BUF)
		return -EINVAL;

	mutex_lock(&ts->bus_lock);
	memset(ts->tx_buf, 0, txlen);
	memset(ts->rx_buf, 0, txlen);

	ts->tx_buf[0] = reg;
	ts->tx_buf[1] = FTS_CMD_READ_CRC;
	ts->tx_buf[2] = (datalen >> 8) & 0xff;
	ts->tx_buf[3] = datalen & 0xff;

	for (i = 0; i < FTS_SPI_RETRY_COUNT; i++) {
		ret = ft3683g_spi_xfer(ts, txlen);
		if (ret || (ts->rx_buf[3] & 0xa0) != 0) {
			if (i == FTS_SPI_RETRY_COUNT - 1)
				dev_dbg(&ts->spi->dev,
					"read reg %#x fail ret=%d rx=%*ph\n",
					reg, ret, (int)min_t(size_t, txlen, 12),
					ts->rx_buf);
			ret = -EIO;
			udelay(FTS_CS_HIGH_DELAY_US);
			continue;
		}

		crc_calc = ft3683g_crc_kermit(&ts->rx_buf[dp], datalen);
		crc_read = (u16)ts->rx_buf[dp + datalen] |
			   ((u16)ts->rx_buf[dp + datalen + 1] << 8);
		if (crc_calc != crc_read) {
			ret = -EIO;
			udelay(FTS_CS_HIGH_DELAY_US);
			continue;
		}

		memcpy(data, &ts->rx_buf[dp], datalen);
		ret = 0;
		break;
	}

	udelay(FTS_CS_HIGH_DELAY_US);
	mutex_unlock(&ts->bus_lock);
	return ret;
}

static int ft3683g_read_reg(struct ft3683g_ts *ts, u8 reg, u8 *val)
{
	return ft3683g_read(ts, reg, val, 1);
}

static int ft3683g_write_reg(struct ft3683g_ts *ts, u8 reg, u8 val)
{
	u8 buf[2] = { reg, val };

	return ft3683g_write(ts, buf, sizeof(buf));
}

/* The firmware has to know before its reset line is asserted */
static void ft3683g_assert_reset(struct ft3683g_ts *ts)
{
	ft3683g_write_reg(ts, FTS_REG_PRE_RESET, 1);
	msleep(20);
	gpiod_set_value_cansleep(ts->reset_gpio, 1);
	usleep_range(2000, 3000);
}

static int ft3683g_power_on(struct ft3683g_ts *ts, unsigned int boot_ms)
{
	int ret;

	gpiod_set_value_cansleep(ts->reset_gpio, 1);
	usleep_range(2000, 3000);

	ret = regulator_enable(ts->vdd);
	if (ret)
		return ret;

	gpiod_set_value_cansleep(ts->dvdd_gpio, 1);
	usleep_range(2000, 3000);
	gpiod_set_value_cansleep(ts->reset_gpio, 0);
	msleep(boot_ms);
	return 0;
}

static void ft3683g_power_off(struct ft3683g_ts *ts)
{
	ft3683g_write_reg(ts, FTS_REG_POWER_MODE, FTS_POWER_MODE_SLEEP);
	ft3683g_assert_reset(ts);
	regulator_disable(ts->vdd);
	gpiod_set_value_cansleep(ts->dvdd_gpio, 0);
}

static void ft3683g_stop(void *data)
{
	struct ft3683g_ts *ts = data;

	if (ts->gesture)
		disable_irq_wake(ts->spi->irq);
	if (!ts->asleep || ts->gesture)
		ft3683g_power_off(ts);
}

static int ft3683g_set_mode(struct ft3683g_ts *ts, u8 reg, u8 mode)
{
	u8 val;
	int i;

	for (i = 0; i < 5; i++) {
		ft3683g_write_reg(ts, reg, mode);
		usleep_range(1000, 2000);
		if (!ft3683g_read_reg(ts, reg, &val) && val == mode)
			return 0;
	}

	return -EIO;
}

/* Only the double tap and a finger on the fingerprint sensor may wake */
static int ft3683g_gesture_mode(struct ft3683g_ts *ts)
{
	bool tap = device_may_wakeup(&ts->spi->dev);
	const u8 mask[][2] = {
		{ 0xD1, tap ? BIT(FTS_GESTURE_DOUBLE_TAP - 0x20) : 0 },
		{ 0xD2, 0 }, { 0xD5, 0 }, { 0xD6, 0 }, { 0xD7, 0 }, { 0xD8, 0 },
	};
	int i;

	ts->finger = device_may_wakeup(&ts->finger_input->dev) &&
		     !ft3683g_set_mode(ts, FTS_REG_FINGER_EN, FTS_FINGER_EN);
	if (!tap && !ts->finger)
		return -ENODEV;

	for (i = 0; i < ARRAY_SIZE(mask); i++)
		ft3683g_write(ts, mask[i], sizeof(mask[i]));

	return ft3683g_set_mode(ts, FTS_REG_GESTURE_EN, 1);
}

/* Slots which were not reported since the last sync are released */
static void ft3683g_sync(struct ft3683g_ts *ts)
{
	input_mt_sync_frame(ts->input);
	input_sync(ts->input);
}

static void ft3683g_report(struct ft3683g_ts *ts, const u8 *buf)
{
	bool v2 = buf[1] >> 4 == FTS_TOUCH_ETYPE_V2;
	size_t len = v2 ? FTS_ONE_TCH_LEN_V2 : FTS_ONE_TCH_LEN_V1;
	unsigned int num = buf[1] & 0x0f;
	unsigned int points = v2 ? num : ts->max_touches;
	const u8 *p = buf + (v2 ? 4 : 2);
	unsigned int i;

	if (num > ts->max_touches)
		return;

	/* Look at the whole frame first, a broken one is dropped */
	for (i = 0; i < points; i++) {
		if (p[i * len + 2] >> 4 >= ts->max_touches) {
			if (v2)
				return;
			break;
		}
		if (!num && !(p[i * len] & FTS_FLAG_UP))
			return;
	}
	points = i;
	if (!points)
		return;

	for (i = 0; i < points; i++, p += len) {
		bool down = !(p[0] & FTS_FLAG_UP);

		input_mt_slot(ts->input, p[2] >> 4);
		input_mt_report_slot_state(ts->input, MT_TOOL_FINGER, down);
		if (!down)
			continue;

		touchscreen_report_pos(ts->input, &ts->prop,
				       (p[0] & 0x0f) << 8 | p[1],
				       (p[2] & 0x0f) << 8 | p[3], true);
		input_report_abs(ts->input, ABS_MT_TOUCH_MAJOR, p[5] ?: 9);
		input_report_abs(ts->input, ABS_MT_TOUCH_MINOR,
				 p[v2 ? 6 : 5] ?: 9);
	}

	ft3683g_sync(ts);
}

static void ft3683g_report_gesture(struct ft3683g_ts *ts)
{
	u8 gesture;

	if (!device_may_wakeup(&ts->spi->dev) ||
	    ft3683g_read_reg(ts, FTS_REG_GESTURE_ID, &gesture) ||
	    gesture != FTS_GESTURE_DOUBLE_TAP)
		return;

	input_report_key(ts->input, KEY_WAKEUP, 1);
	input_sync(ts->input);
	input_report_key(ts->input, KEY_WAKEUP, 0);
	input_sync(ts->input);
}

static void ft3683g_set_finger(struct ft3683g_ts *ts, bool down)
{
	ts->finger_down = down;
	input_report_key(ts->finger_input, KEY_WAKEUP, down);
	input_sync(ts->finger_input);
}

/* Returns true if the interrupt came from the fingerprint sensor */
static bool ft3683g_report_finger(struct ft3683g_ts *ts)
{
	u8 buf[FTS_FINGER_DATA_LEN];
	bool event;

	if (ft3683g_read(ts, FTS_REG_FINGER_DATA, buf, sizeof(buf)))
		return false;

	event = buf[1] == FTS_FINGER_EVENT;
	if (event)
		ft3683g_set_finger(ts, !buf[8]);

	/* A finger that woke the display is followed until it is lifted */
	if (!ts->gesture && (!event || buf[8])) {
		ft3683g_set_finger(ts, false);
		ts->finger = false;
		ft3683g_write_reg(ts, FTS_REG_FINGER_EN, 0);
	}

	return event;
}

static void ft3683g_handle_event(struct ft3683g_ts *ts)
{
	u8 etype;

	if (ft3683g_read(ts, FTS_REG_TOUCH_DATA, ts->touch_buf,
			 FTS_TOUCH_DATA_LEN_V2))
		return;

	/* The firmware has restarted */
	if (ts->touch_buf[1] == 0xff && ts->touch_buf[2] == 0xff &&
	    ts->touch_buf[3] == 0xff && ts->touch_buf[4] == 0xff) {
		if (ts->gesture)
			ft3683g_gesture_mode(ts);
		ft3683g_sync(ts);
		return;
	}

	if (ts->finger && ft3683g_report_finger(ts) && ts->gesture)
		return;

	if (ts->gesture) {
		ft3683g_report_gesture(ts);
		return;
	}

	etype = (ts->touch_buf[1] >> 4) & 0x0f;
	if (etype == FTS_TOUCH_ETYPE_DEFAULT || etype == FTS_TOUCH_ETYPE_V2)
		ft3683g_report(ts, ts->touch_buf);
}

static irqreturn_t ft3683g_irq_thread(int irq, void *data)
{
	ft3683g_handle_event(data);
	return IRQ_HANDLED;
}

static void ft3683g_sleep(struct ft3683g_ts *ts)
{
	guard(mutex)(&ts->state_lock);

	if (ts->asleep)
		return;

	ts->asleep = true;
	disable_irq(ts->spi->irq);
	ts->gesture = !ft3683g_gesture_mode(ts);
	if (ts->gesture) {
		enable_irq_wake(ts->spi->irq);
		enable_irq(ts->spi->irq);
	} else {
		ts->finger = false;
		ft3683g_power_off(ts);
	}
	if (!ts->finger)
		ft3683g_set_finger(ts, false);
	ft3683g_sync(ts);
}

static int ft3683g_wake(struct ft3683g_ts *ts)
{
	int ret;

	guard(mutex)(&ts->state_lock);

	if (!ts->asleep)
		return 0;

	if (ts->gesture) {
		disable_irq(ts->spi->irq);
		disable_irq_wake(ts->spi->irq);
		ts->gesture = false;
		/* A reset would lose a finger that is still on the sensor */
		if (!ts->finger_down) {
			ts->finger = false;
			ft3683g_assert_reset(ts);
			gpiod_set_value_cansleep(ts->reset_gpio, 0);
			msleep(50);
		}
		ft3683g_set_mode(ts, FTS_REG_GESTURE_EN, 0);
	} else {
		ret = ft3683g_power_on(ts, 50);
		if (ret)
			return ret;
	}

	if (ts->charger)
		ft3683g_write_reg(ts, FTS_REG_CHARGER_MODE, 1);

	ts->asleep = false;
	enable_irq(ts->spi->irq);
	return 0;
}

/* The firmware filters the noise of a charger when it knows of it */
static void ft3683g_charger_work(struct work_struct *work)
{
	struct ft3683g_ts *ts = container_of(work, struct ft3683g_ts,
					     charger_work);
	bool charger = power_supply_is_system_supplied() > 0;

	guard(mutex)(&ts->state_lock);

	if (ts->charger == charger)
		return;

	ts->charger = charger;
	if (!ts->asleep)
		ft3683g_write_reg(ts, FTS_REG_CHARGER_MODE, charger);
}

static int ft3683g_psy_changed(struct notifier_block *nb, unsigned long event,
			       void *data)
{
	struct ft3683g_ts *ts = container_of(nb, struct ft3683g_ts, psy_nb);

	if (event == PSY_EVENT_PROP_CHANGED)
		queue_work(system_freezable_wq, &ts->charger_work);

	return NOTIFY_OK;
}

static void ft3683g_unreg_psy(void *data)
{
	struct ft3683g_ts *ts = data;

	power_supply_unreg_notifier(&ts->psy_nb);
	cancel_work_sync(&ts->charger_work);
}

static void ft3683g_wake_work(struct work_struct *work)
{
	struct ft3683g_ts *ts = container_of(work, struct ft3683g_ts, wake_work);

	if (ft3683g_wake(ts))
		dev_err(&ts->spi->dev, "failed to wake up\n");
}

/*
 * Done in a work: The picture does not have to wait for the controller, and
 * after a system suspend the SPI host has to resume first.
 */
static int ft3683g_panel_prepared(struct drm_panel_follower *follower)
{
	struct ft3683g_ts *ts = container_of(follower, struct ft3683g_ts, follower);

	queue_work(system_freezable_wq, &ts->wake_work);
	return 0;
}

static int ft3683g_panel_unpreparing(struct drm_panel_follower *follower)
{
	struct ft3683g_ts *ts = container_of(follower, struct ft3683g_ts, follower);

	cancel_work_sync(&ts->wake_work);
	ft3683g_sleep(ts);
	return 0;
}

static const struct drm_panel_follower_funcs ft3683g_follower_funcs = {
	.panel_prepared = ft3683g_panel_prepared,
	.panel_unpreparing = ft3683g_panel_unpreparing,
};

static int ft3683g_probe(struct spi_device *spi)
{
	struct device *dev = &spi->dev;
	struct ft3683g_ts *ts;
	u8 idh = 0, idl = 0, fw_ver = 0, vendor = 0;
	int i, ret;

	ts = devm_kzalloc(dev, sizeof(*ts), GFP_KERNEL);
	if (!ts)
		return -ENOMEM;
	ts->mtk_cfg.sample_sel = 0;
	ts->mtk_cfg.tick_delay = 2;
	spi->mode = SPI_MODE_0;
	spi->bits_per_word = 8;
	spi->max_speed_hz = min_t(u32, spi->max_speed_hz ?: 4000000, 4000000);
	spi->controller_data = &ts->mtk_cfg;
	ret = spi_setup(spi);
	if (ret)
		return dev_err_probe(dev, ret, "spi_setup failed\n");

	ts->spi = spi;
	ts->max_touches = FTS_MAX_TOUCH_POINTS;
	device_property_read_u32(dev, "focaltech,max-touch-number", &ts->max_touches);
	if (!ts->max_touches || ts->max_touches > FTS_MAX_TOUCH_POINTS)
		ts->max_touches = FTS_MAX_TOUCH_POINTS;

	mutex_init(&ts->bus_lock);
	mutex_init(&ts->state_lock);
	spi_set_drvdata(spi, ts);

	ts->tx_buf = devm_kzalloc(dev, FTS_MAX_BUS_BUF, GFP_KERNEL);
	ts->rx_buf = devm_kzalloc(dev, FTS_MAX_BUS_BUF, GFP_KERNEL);
	ts->touch_buf = devm_kzalloc(dev, FTS_TOUCH_DATA_LEN_V2, GFP_KERNEL);
	if (!ts->tx_buf || !ts->rx_buf || !ts->touch_buf)
		return -ENOMEM;

	ts->vdd = devm_regulator_get(dev, "vdd");
	if (IS_ERR(ts->vdd))
		return dev_err_probe(dev, PTR_ERR(ts->vdd), "failed to get vdd\n");

	ts->dvdd_gpio = devm_gpiod_get_optional(dev, "dvdd", GPIOD_OUT_LOW);
	if (IS_ERR(ts->dvdd_gpio))
		return dev_err_probe(dev, PTR_ERR(ts->dvdd_gpio), "failed to get dvdd GPIO\n");

	ts->reset_gpio = devm_gpiod_get_optional(dev, "reset", GPIOD_OUT_HIGH);
	if (IS_ERR(ts->reset_gpio))
		return dev_err_probe(dev, PTR_ERR(ts->reset_gpio), "failed to get reset GPIO\n");

	if (regulator_count_voltages(ts->vdd) > 0)
		regulator_set_voltage(ts->vdd, 3300000, 3300000);

	ret = ft3683g_power_on(ts, 200);
	if (ret)
		return dev_err_probe(dev, ret, "failed to enable vdd\n");
	ret = devm_add_action_or_reset(dev, ft3683g_stop, ts);
	if (ret)
		return ret;

	for (i = 0; i < 10; i++) {
		ret = ft3683g_read_reg(ts, FTS_REG_CHIP_ID_H, &idh);
		if (!ret)
			ret = ft3683g_read_reg(ts, FTS_REG_CHIP_ID_L, &idl);
		if (!ret && idh == FT3683G_CHIP_ID_H && idl == FT3683G_CHIP_ID_L)
			break;
		msleep(20);
	}

	if (ret || idh != FT3683G_CHIP_ID_H || idl != FT3683G_CHIP_ID_L)
		return dev_err_probe(dev, -ENODEV,
				     "chip ID probe failed (ret=%d id=%02x:%02x)\n",
				     ret, idh, idl);

	ft3683g_read_reg(ts, FTS_REG_FW_VER, &fw_ver);
	ft3683g_read_reg(ts, FTS_REG_VENDOR_ID, &vendor);

	ts->input = devm_input_allocate_device(dev);
	if (!ts->input)
		return -ENOMEM;

	ts->input->name = "FocalTech FT3683G Touchscreen";
	ts->input->id.bustype = BUS_SPI;

	input_set_capability(ts->input, EV_KEY, KEY_WAKEUP);
	input_set_abs_params(ts->input, ABS_MT_POSITION_X, 0, 1079, 0, 0);
	input_set_abs_params(ts->input, ABS_MT_POSITION_Y, 0, 2391, 0, 0);
	input_set_abs_params(ts->input, ABS_MT_TOUCH_MAJOR, 0, 255, 0, 0);
	input_set_abs_params(ts->input, ABS_MT_TOUCH_MINOR, 0, 255, 0, 0);
	touchscreen_parse_properties(ts->input, true, &ts->prop);

	ret = input_mt_init_slots(ts->input, ts->max_touches,
				  INPUT_MT_DIRECT | INPUT_MT_DROP_UNUSED);
	if (ret)
		return dev_err_probe(dev, ret, "input_mt_init_slots failed\n");

	ts->finger_input = devm_input_allocate_device(dev);
	if (!ts->finger_input)
		return -ENOMEM;

	ts->finger_input->name = "FocalTech FT3683G Fingerprint Area";
	ts->finger_input->id.bustype = BUS_SPI;
	input_set_capability(ts->finger_input, EV_KEY, KEY_WAKEUP);

	ret = devm_request_threaded_irq(dev, spi->irq, NULL, ft3683g_irq_thread,
					IRQF_TRIGGER_FALLING | IRQF_ONESHOT,
					dev_name(dev), ts);
	if (ret)
		return dev_err_probe(dev, ret, "failed to request IRQ\n");

	INIT_WORK(&ts->wake_work, ft3683g_wake_work);
	if (drm_is_panel_follower(dev)) {
		ts->follower.funcs = &ft3683g_follower_funcs;
		ret = devm_drm_panel_add_follower(dev, &ts->follower);
		if (ret)
			return dev_err_probe(dev, ret, "failed to follow the panel\n");
	}

	ret = input_register_device(ts->input);
	if (ret)
		return dev_err_probe(dev, ret, "failed to register input device\n");

	ret = input_register_device(ts->finger_input);
	if (ret)
		return dev_err_probe(dev, ret, "failed to register input device\n");

	if (IS_ENABLED(CONFIG_POWER_SUPPLY)) {
		INIT_WORK(&ts->charger_work, ft3683g_charger_work);
		ts->psy_nb.notifier_call = ft3683g_psy_changed;
		ret = power_supply_reg_notifier(&ts->psy_nb);
		if (ret)
			return ret;
		ret = devm_add_action_or_reset(dev, ft3683g_unreg_psy, ts);
		if (ret)
			return ret;
		queue_work(system_freezable_wq, &ts->charger_work);
	}

	/* Double tap and finger to wake are off until user space asks for them */
	device_set_wakeup_capable(dev, true);
	device_set_wakeup_capable(&ts->finger_input->dev, true);

	dev_info(dev, "FT3683G ready (id=%02x:%02x fw=%#02x vendor=%#02x)\n",
		 idh, idl, fw_ver, vendor);
	return 0;
}

static int ft3683g_suspend(struct device *dev)
{
	struct ft3683g_ts *ts = dev_get_drvdata(dev);

	ft3683g_sleep(ts);
	/* The SPI host is not back yet when the interrupt wakes the system */
	if (ts->gesture)
		disable_irq(ts->spi->irq);
	return 0;
}

static int ft3683g_resume(struct device *dev)
{
	struct ft3683g_ts *ts = dev_get_drvdata(dev);

	if (ts->gesture) {
		ft3683g_handle_event(ts);
		enable_irq(ts->spi->irq);
	}

	/* Otherwise the panel wakes it */
	return ts->follower.funcs ? 0 : ft3683g_wake(ts);
}

static DEFINE_SIMPLE_DEV_PM_OPS(ft3683g_pm_ops, ft3683g_suspend, ft3683g_resume);

static const struct of_device_id ft3683g_of_match[] = {
	{ .compatible = "focaltech,ft3683g" },
	{ }
};
MODULE_DEVICE_TABLE(of, ft3683g_of_match);

static const struct spi_device_id ft3683g_id[] = {
	{ "ft3683g", 0 },
	{ }
};
MODULE_DEVICE_TABLE(spi, ft3683g_id);

static struct spi_driver ft3683g_driver = {
	.driver = {
		.name = "ft3683g-spi",
		.of_match_table = ft3683g_of_match,
		.pm = pm_sleep_ptr(&ft3683g_pm_ops),
	},
	.id_table = ft3683g_id,
	.probe = ft3683g_probe,
};
module_spi_driver(ft3683g_driver);

MODULE_DESCRIPTION("FocalTech FT3683G SPI Touchscreen Driver");
MODULE_LICENSE("GPL");
