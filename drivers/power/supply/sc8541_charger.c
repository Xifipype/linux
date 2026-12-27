// SPDX-License-Identifier: GPL-2.0-only
/*
 * Southchip SC8541, Nuvolta NU2115 and SG Micro SGM41606S 2:1 charge pumps
 *
 * The chips halve the input voltage and double the input current. They do not
 * regulate anything: the source has to be a programmable one, and whoever turns
 * the pump on (see pps_charger.c) sets the charge current through the voltage
 * of that source. What the chips do have are protections that turn them off.
 *
 * Registers and protection levels follow the vendor drivers for the CMF Phone 2
 * Pro released by Nothing Technology.
 */

#include <linux/cleanup.h>
#include <linux/delay.h>
#include <linux/i2c.h>
#include <linux/interrupt.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/power_supply.h>
#include <linux/regmap.h>

/* Channels of the ADC, as offset to its first register; all are big endian */
#define SC8541_ADC_IBUS		0x00
#define SC8541_ADC_VBUS		0x02
#define SC8541_ADC_TDIE		0x12

enum sc8541_field {
	F_CHG_EN,
	F_SWITCHING,	/* the converter is running */
	F_VBUS_LOW,	/* VBUS is too low for the battery voltage */
	F_WDT_DIS,
	F_ADC_EN,
	F_MAX
};

struct sc8541_reg {
	u8 reg;
	u8 mask;
	u8 val;
};

/* Latched events, cleared by reading; entries of one register stay together */
struct sc8541_event {
	u8 reg;
	u8 mask;
	int health;
};

struct sc8541_chip {
	const char *manufacturer;
	const char *model;
	const struct reg_field *fields;
	const struct sc8541_reg *init;
	const struct sc8541_event *events;
	unsigned int num_init;
	unsigned int num_events;
	u8 id_reg;
	u8 id_mask;
	u8 id;
	u8 reset_reg;	/* BIT(7) resets the registers; 0 if not used */
	u8 adc_reg;
	int ibus_ua;	/* ADC steps */
	int vbus_uv;
};

struct sc8541 {
	struct device *dev;
	const struct sc8541_chip *chip;
	struct regmap *regmap;
	struct regmap_field *fields[F_MAX];
	struct power_supply *psy;
	struct power_supply_desc desc;
	struct mutex lock;	/* start, stop and the events */
	bool on;
	int health;
};

static const struct reg_field sc8541_fields[F_MAX] = {
	[F_CHG_EN]	= REG_FIELD(0x0f, 4, 4),
	[F_SWITCHING]	= REG_FIELD(0x17, 6, 6),
	[F_VBUS_LOW]	= REG_FIELD(0x17, 3, 3),
	[F_WDT_DIS]	= REG_FIELD(0x10, 2, 2),
	[F_ADC_EN]	= REG_FIELD(0x23, 7, 7),
};

static const struct reg_field sgm41606s_fields[F_MAX] = {
	[F_CHG_EN]	= REG_FIELD(0x0f, 4, 4),
	[F_SWITCHING]	= REG_FIELD(0x17, 6, 6),
	[F_VBUS_LOW]	= REG_FIELD(0x17, 5, 5),
	[F_WDT_DIS]	= REG_FIELD(0x10, 2, 2),
	[F_ADC_EN]	= REG_FIELD(0x23, 7, 7),
};

static const struct reg_field nu2115_fields[F_MAX] = {
	[F_CHG_EN]	= REG_FIELD(0x0e, 7, 7),
	[F_SWITCHING]	= REG_FIELD(0x0c, 2, 2),
	[F_VBUS_LOW]	= REG_FIELD(0x35, 2, 2),
	[F_WDT_DIS]	= REG_FIELD(0x0d, 2, 2),
	[F_ADC_EN]	= REG_FIELD(0x15, 7, 7),
};

static const struct sc8541_reg sc8541_init[] = {
	{ 0x00, 0xff, 0x5a },	/* battery overvoltage 4.74 V */
	{ 0x01, 0xff, 0xc6 },	/* no battery overvoltage alarm */
	{ 0x02, 0xff, 0x51 },	/* battery overcurrent 8.1 A */
	{ 0x03, 0xff, 0xd0 },	/* no battery overcurrent alarm */
	{ 0x05, 0x84, 0x00 },	/* VBUS undercurrent and VBUS range checks */
	{ 0x06, 0xff, 0x50 },	/* VBUS overvoltage 11 V */
	{ 0x07, 0xff, 0xa2 },	/* no VBUS overvoltage alarm */
	{ 0x08, 0x9f, 0x0d },	/* VBUS overcurrent 4.25 A */
	{ 0x0a, 0x8c, 0x0c },	/* thermal shutdown; TSBUS, TSBAT not wired */
	{ 0x0b, 0xff, 0xc8 },	/* die temperature alarm 100 degrees C */
	{ 0x0c, 0xff, 0x15 },
	{ 0x0d, 0xff, 0x15 },
	{ 0x0e, 0xff, 0x48 },	/* VAC1 and VAC2 overvoltage */
	{ 0x0f, 0x18, 0x00 },	/* off, 2:1 */
	{ 0x10, 0xfc, 0x94 },	/* switching frequency; watchdog 5 s, off */
	{ 0x11, 0xfc, 0x74 },	/* soft start timeout, undercurrent deglitch */
	{ 0x12, 0xe0, 0x60 },	/* VOUT overvoltage */
	{ 0x42, 0xfc, 0xfc },	/* PMID to VOUT ratio window */
};

static const struct sc8541_reg sgm41606s_init[] = {
	{ 0x00, 0xff, 0x78 },	/* battery overvoltage 4.7 V */
	{ 0x01, 0xff, 0x6e },	/* battery overvoltage alarm 4.6 V */
	{ 0x02, 0xff, 0x50 },	/* battery overcurrent 10 A */
	{ 0x03, 0xff, 0x4f },	/* battery overcurrent alarm */
	{ 0x04, 0xff, 0x05 },	/* battery undercurrent alarm */
	{ 0x05, 0xcc, 0x40 },	/* VBUS undercurrent, VBUS low and high */
	{ 0x06, 0x7f, 0x50 },	/* VBUS overvoltage 11 V */
	{ 0x07, 0xff, 0x4c },	/* VBUS overvoltage alarm 10.8 V */
	{ 0x08, 0x1f, 0x0c },	/* VBUS overcurrent 4 A */
	{ 0x09, 0x9f, 0x0b },	/* VBUS overcurrent alarm */
	{ 0x0a, 0xec, 0x4c },	/* die fault 120 degrees C; no TSBUS, TSBAT */
	{ 0x0e, 0xfc, 0x48 },	/* VAC1 and VAC2 overvoltage */
	{ 0x0f, 0x18, 0x00 },	/* off, 2:1 */
	{ 0x10, 0xfc, 0x94 },	/* switching frequency; watchdog 5 s, off */
};

static const struct sc8541_reg nu2115_init[] = {
	{ 0x0e, 0xa7, 0x06 },	/* off, 2:1; die fault; no TSBUS, TSBAT */
	{ 0x36, 0x07, 0x04 },	/* die fault 120 degrees C */
	{ 0x2e, 0xe2, 0xc0 },	/* soft start timeout 1.5 s, 2 mOhm shunt */
	{ 0x00, 0x7f, 0x4c },	/* battery overvoltage 4.7 V */
	{ 0x01, 0x7f, 0x49 },	/* battery overvoltage alarm 4.6 V */
	{ 0x02, 0x7f, 0x3c },	/* battery overcurrent 8 A */
	{ 0x03, 0x7f, 0x4e },	/* battery overcurrent alarm */
	{ 0x04, 0x3f, 0x01 },	/* battery undercurrent alarm 50 mA */
	{ 0x05, 0x07, 0x04 },	/* VAC1 overvoltage 12 V */
	{ 0x06, 0x07, 0x04 },	/* VAC2 overvoltage 12 V */
	{ 0x07, 0x3f, 0x32 },	/* VBUS overvoltage 11 V */
	{ 0x08, 0x3f, 0x30 },	/* VBUS overvoltage alarm 10.8 V */
	{ 0x09, 0x0f, 0x06 },	/* VBUS overcurrent 4 A */
	{ 0x0a, 0x1f, 0x0a },	/* VBUS overcurrent alarm */
	{ 0x0d, 0x07, 0x06 },	/* watchdog 5 s, off */
	{ 0x14, 0x07, 0x07 },	/* no interrupts for the alarms */
	{ 0x15, 0xff, 0x00 },	/* ADC off, continuous mode */
	{ 0x16, 0xff, 0x06 },	/* no TSBUS and TSBAT conversions */
	{ 0x32, 0xf0, 0xf0 },	/* PMID to VOUT ratio window */
};

static const struct sc8541_event sc8541_events[] = {
	{ 0x18, BIT(7), POWER_SUPPLY_HEALTH_OVERVOLTAGE },	/* battery */
	{ 0x18, BIT(5), POWER_SUPPLY_HEALTH_OVERVOLTAGE },	/* VOUT */
	{ 0x18, BIT(1), POWER_SUPPLY_HEALTH_OVERVOLTAGE },	/* VBUS */
	{ 0x18, BIT(4), POWER_SUPPLY_HEALTH_OVERCURRENT },	/* battery */
	{ 0x19, BIT(7), POWER_SUPPLY_HEALTH_OVERCURRENT },	/* VBUS */
	{ 0x19, BIT(5), POWER_SUPPLY_HEALTH_UNSPEC_FAILURE },	/* undercurrent */
	{ 0x19, BIT(2), POWER_SUPPLY_HEALTH_UNSPEC_FAILURE },	/* pin check */
	{ 0x1b, BIT(2) | BIT(1), POWER_SUPPLY_HEALTH_OVERHEAT },
	{ 0x1b, BIT(0), POWER_SUPPLY_HEALTH_WATCHDOG_TIMER_EXPIRE },
	{ 0x1b, BIT(6), POWER_SUPPLY_HEALTH_UNSPEC_FAILURE },	/* soft start */
};

static const struct sc8541_event sgm41606s_events[] = {
	{ 0x18, BIT(7), POWER_SUPPLY_HEALTH_OVERVOLTAGE },	/* battery */
	{ 0x18, BIT(5), POWER_SUPPLY_HEALTH_OVERVOLTAGE },	/* VOUT */
	{ 0x18, BIT(1), POWER_SUPPLY_HEALTH_OVERVOLTAGE },	/* VBUS */
	{ 0x18, BIT(4), POWER_SUPPLY_HEALTH_OVERCURRENT },	/* battery */
	{ 0x19, BIT(7), POWER_SUPPLY_HEALTH_OVERCURRENT },	/* VBUS */
	/* undercurrent, reverse current, short circuit, flying capacitor */
	{ 0x19, GENMASK(5, 2), POWER_SUPPLY_HEALTH_UNSPEC_FAILURE },
	{ 0x1b, BIT(2), POWER_SUPPLY_HEALTH_OVERHEAT },
	{ 0x1b, BIT(0), POWER_SUPPLY_HEALTH_WATCHDOG_TIMER_EXPIRE },
	{ 0x1b, BIT(6), POWER_SUPPLY_HEALTH_UNSPEC_FAILURE },	/* soft start */
	{ 0x1c, BIT(1) | BIT(0), POWER_SUPPLY_HEALTH_OVERCURRENT }, /* converter */
	{ 0x1c, BIT(3) | BIT(2), POWER_SUPPLY_HEALTH_UNSPEC_FAILURE }, /* ratio */
};

static const struct sc8541_event nu2115_events[] = {
	{ 0x13, BIT(7) | BIT(5), POWER_SUPPLY_HEALTH_OVERVOLTAGE }, /* bat, VBUS */
	{ 0x13, BIT(6) | BIT(4), POWER_SUPPLY_HEALTH_OVERCURRENT }, /* bat, VBUS */
	{ 0x13, BIT(3), POWER_SUPPLY_HEALTH_UNSPEC_FAILURE },	/* reverse current */
	{ 0x0b, BIT(1), POWER_SUPPLY_HEALTH_OVERVOLTAGE },	/* VOUT */
	{ 0x0c, BIT(7), POWER_SUPPLY_HEALTH_OVERHEAT },
	{ 0x0c, BIT(3) | BIT(0), POWER_SUPPLY_HEALTH_UNSPEC_FAILURE }, /* start */
	{ 0x0d, BIT(3), POWER_SUPPLY_HEALTH_WATCHDOG_TIMER_EXPIRE },
	{ 0x0a, BIT(6), POWER_SUPPLY_HEALTH_UNSPEC_FAILURE },	/* undercurrent */
	{ 0x32, BIT(3) | BIT(2), POWER_SUPPLY_HEALTH_UNSPEC_FAILURE }, /* ratio */
};

/* Read, and by that clear, the events; keep the first one since the start */
static int sc8541_read_events(struct sc8541 *cp)
{
	const struct sc8541_event *ev = cp->chip->events;
	unsigned int i, val = 0;
	int ret;

	for (i = 0; i < cp->chip->num_events; i++) {
		if (!i || ev[i].reg != ev[i - 1].reg) {
			ret = regmap_read(cp->regmap, ev[i].reg, &val);
			if (ret)
				return ret;
		}
		if ((val & ev[i].mask) && cp->health == POWER_SUPPLY_HEALTH_GOOD) {
			cp->health = ev[i].health;
			dev_dbg(cp->dev, "event %#04x: %#04x\n", ev[i].reg, val);
		}
	}

	return 0;
}

static int sc8541_stop(struct sc8541 *cp)
{
	int ret;

	ret = regmap_field_write(cp->fields[F_CHG_EN], 0);
	if (ret)
		return ret;

	/* Before the write below, which can clear the event of the watchdog */
	ret = sc8541_read_events(cp);
	ret = regmap_field_write(cp->fields[F_WDT_DIS], 1) ?: ret;
	ret = regmap_field_write(cp->fields[F_ADC_EN], 0) ?: ret;
	cp->on = false;

	return ret;
}

/* Turn the pump off and program the protections */
static int sc8541_init_regs(struct sc8541 *cp)
{
	const struct sc8541_chip *chip = cp->chip;
	unsigned int i;
	int ret;

	for (i = 0; i < chip->num_init; i++) {
		ret = regmap_update_bits(cp->regmap, chip->init[i].reg,
					 chip->init[i].mask, chip->init[i].val);
		if (ret)
			return ret;
	}

	return 0;
}

static int sc8541_start(struct sc8541 *cp)
{
	int ret;

	/*
	 * The chip can have lost its registers since the last time. No reset
	 * here: it can also control the overvoltage switch of the input.
	 */
	ret = sc8541_init_regs(cp);
	if (ret)
		return ret;

	ret = sc8541_read_events(cp);
	if (ret)
		return ret;
	cp->health = POWER_SUPPLY_HEALTH_GOOD;

	ret = regmap_field_write(cp->fields[F_ADC_EN], 1);
	if (ret)
		return ret;

	/*
	 * From here on the pump turns itself off when it is not talked to for
	 * the time of its watchdog.
	 */
	cp->on = true;
	ret = regmap_field_write(cp->fields[F_WDT_DIS], 0) ?:
	      regmap_field_write(cp->fields[F_CHG_EN], 1);
	if (ret)
		sc8541_stop(cp);

	return ret;
}

static int sc8541_get_adc(struct sc8541 *cp, unsigned int channel, int step,
			  int *val)
{
	__be16 raw;
	int ret;

	if (!cp->on)
		return -ENODATA;

	ret = regmap_bulk_read(cp->regmap, cp->chip->adc_reg + channel, &raw,
			       sizeof(raw));
	if (ret)
		return ret;

	*val = (s16)be16_to_cpu(raw) * step;
	return 0;
}

static int sc8541_get_health(struct sc8541 *cp, int *health)
{
	unsigned int low;
	int ret;

	ret = sc8541_read_events(cp);
	if (ret)
		return ret;

	*health = cp->health;
	if (cp->health != POWER_SUPPLY_HEALTH_GOOD)
		return 0;

	ret = regmap_field_read(cp->fields[F_VBUS_LOW], &low);
	if (!ret && low)
		*health = POWER_SUPPLY_HEALTH_UNDERVOLTAGE;

	return ret;
}

static int sc8541_get_property(struct power_supply *psy,
			       enum power_supply_property psp,
			       union power_supply_propval *val)
{
	struct sc8541 *cp = power_supply_get_drvdata(psy);
	unsigned int reg;
	int ret;

	guard(mutex)(&cp->lock);

	switch (psp) {
	case POWER_SUPPLY_PROP_ONLINE:
	case POWER_SUPPLY_PROP_STATUS:
		ret = regmap_field_read(cp->fields[F_SWITCHING], &reg);
		if (ret)
			return ret;
		if (psp == POWER_SUPPLY_PROP_ONLINE)
			val->intval = reg;
		else
			val->intval = reg ? POWER_SUPPLY_STATUS_CHARGING :
					    POWER_SUPPLY_STATUS_NOT_CHARGING;
		return 0;
	case POWER_SUPPLY_PROP_HEALTH:
		return sc8541_get_health(cp, &val->intval);
	case POWER_SUPPLY_PROP_VOLTAGE_NOW:
		return sc8541_get_adc(cp, SC8541_ADC_VBUS, cp->chip->vbus_uv,
				      &val->intval);
	case POWER_SUPPLY_PROP_CURRENT_NOW:
		return sc8541_get_adc(cp, SC8541_ADC_IBUS, cp->chip->ibus_ua,
				      &val->intval);
	case POWER_SUPPLY_PROP_TEMP:
		return sc8541_get_adc(cp, SC8541_ADC_TDIE, 5, &val->intval);
	case POWER_SUPPLY_PROP_MODEL_NAME:
		val->strval = cp->chip->model;
		return 0;
	case POWER_SUPPLY_PROP_MANUFACTURER:
		val->strval = cp->chip->manufacturer;
		return 0;
	default:
		return -EINVAL;
	}
}

/*
 * There is no property_is_writeable(): the pump has to be started by a driver
 * that also controls the source, not through sysfs.
 */
static int sc8541_set_property(struct power_supply *psy,
			       enum power_supply_property psp,
			       const union power_supply_propval *val)
{
	struct sc8541 *cp = power_supply_get_drvdata(psy);
	int ret;

	if (psp != POWER_SUPPLY_PROP_STATUS)
		return -EINVAL;

	scoped_guard(mutex, &cp->lock) {
		if (val->intval == POWER_SUPPLY_STATUS_CHARGING)
			ret = sc8541_start(cp);
		else
			ret = sc8541_stop(cp);
	}
	power_supply_changed(psy);

	return ret;
}

static const enum power_supply_property sc8541_properties[] = {
	POWER_SUPPLY_PROP_ONLINE,
	POWER_SUPPLY_PROP_STATUS,
	POWER_SUPPLY_PROP_HEALTH,
	POWER_SUPPLY_PROP_VOLTAGE_NOW,
	POWER_SUPPLY_PROP_CURRENT_NOW,
	POWER_SUPPLY_PROP_TEMP,
	POWER_SUPPLY_PROP_MODEL_NAME,
	POWER_SUPPLY_PROP_MANUFACTURER,
};

static irqreturn_t sc8541_irq(int irq, void *data)
{
	struct sc8541 *cp = data;

	scoped_guard(mutex, &cp->lock)
		sc8541_read_events(cp);
	power_supply_changed(cp->psy);

	return IRQ_HANDLED;
}

static const struct regmap_config sc8541_regmap_config = {
	.reg_bits = 8,
	.val_bits = 8,
	.max_register = 0x42,
};

static int sc8541_probe(struct i2c_client *client)
{
	struct power_supply_config cfg = {};
	struct device *dev = &client->dev;
	const struct sc8541_chip *chip;
	struct sc8541 *cp;
	unsigned int id;
	int ret;

	cp = devm_kzalloc(dev, sizeof(*cp), GFP_KERNEL);
	if (!cp)
		return -ENOMEM;

	chip = i2c_get_match_data(client);
	cp->dev = dev;
	cp->chip = chip;
	cp->health = POWER_SUPPLY_HEALTH_GOOD;
	i2c_set_clientdata(client, cp);

	ret = devm_mutex_init(dev, &cp->lock);
	if (ret)
		return ret;

	cp->regmap = devm_regmap_init_i2c(client, &sc8541_regmap_config);
	if (IS_ERR(cp->regmap))
		return dev_err_probe(dev, PTR_ERR(cp->regmap), "no regmap\n");

	/* Boards list all the pumps they can have: this one may not be fitted */
	ret = regmap_read(cp->regmap, chip->id_reg, &id);
	if (ret || (id & chip->id_mask) != chip->id)
		return -ENODEV;

	ret = devm_regmap_field_bulk_alloc(dev, cp->regmap, cp->fields,
					   chip->fields, F_MAX);
	if (ret)
		return ret;

	if (chip->reset_reg) {
		ret = regmap_write_bits(cp->regmap, chip->reset_reg, BIT(7), BIT(7));
		if (ret)
			return dev_err_probe(dev, ret, "cannot reset the chip\n");
		fsleep(10000);
	}

	ret = sc8541_init_regs(cp);
	if (ret)
		return dev_err_probe(dev, ret, "cannot program the chip\n");

	cp->desc.name = chip->model;
	cp->desc.type = POWER_SUPPLY_TYPE_MAINS;
	cp->desc.properties = sc8541_properties;
	cp->desc.num_properties = ARRAY_SIZE(sc8541_properties);
	cp->desc.get_property = sc8541_get_property;
	cp->desc.set_property = sc8541_set_property;
	cp->desc.no_thermal = true;	/* the ADC is off most of the time */
	cfg.drv_data = cp;
	cfg.fwnode = dev_fwnode(dev);

	cp->psy = devm_power_supply_register(dev, &cp->desc, &cfg);
	if (IS_ERR(cp->psy))
		return dev_err_probe(dev, PTR_ERR(cp->psy),
				     "cannot register the power supply\n");

	return devm_request_threaded_irq(dev, client->irq, NULL, sc8541_irq,
					 IRQF_ONESHOT, chip->model, cp);
}

static void sc8541_off(struct i2c_client *client)
{
	struct sc8541 *cp = i2c_get_clientdata(client);

	guard(mutex)(&cp->lock);
	sc8541_stop(cp);
}

static int sc8541_suspend(struct device *dev)
{
	struct sc8541 *cp = dev_get_drvdata(dev);

	guard(mutex)(&cp->lock);
	return cp->on ? sc8541_stop(cp) : 0;
}

static DEFINE_SIMPLE_DEV_PM_OPS(sc8541_pm_ops, sc8541_suspend, NULL);

static const struct sc8541_chip sc8541_chip = {
	.manufacturer	= "Southchip",
	.model		= "sc8541",
	.fields		= sc8541_fields,
	.init		= sc8541_init,
	.num_init	= ARRAY_SIZE(sc8541_init),
	.events		= sc8541_events,
	.num_events	= ARRAY_SIZE(sc8541_events),
	.id_reg		= 0x22,
	.id_mask	= 0xff,
	.id		= 0x41,
	.reset_reg	= 0x0f,
	.adc_reg	= 0x25,
	.ibus_ua	= 2500,
	.vbus_uv	= 3750,
};

static const struct sc8541_chip nu2115_chip = {
	.manufacturer	= "Nuvolta",
	.model		= "nu2115",
	.fields		= nu2115_fields,
	.init		= nu2115_init,
	.num_init	= ARRAY_SIZE(nu2115_init),
	.events		= nu2115_events,
	.num_events	= ARRAY_SIZE(nu2115_events),
	.id_reg		= 0x31,
	.id_mask	= 0xff,
	.id		= 0x90,
	.adc_reg	= 0x17,
	.ibus_ua	= 1000,
	.vbus_uv	= 1000,
};

static const struct sc8541_chip sgm41606s_chip = {
	.manufacturer	= "SG Micro",
	.model		= "sgm41606s",
	.fields		= sgm41606s_fields,
	.init		= sgm41606s_init,
	.num_init	= ARRAY_SIZE(sgm41606s_init),
	.events		= sgm41606s_events,
	.num_events	= ARRAY_SIZE(sgm41606s_events),
	.id_reg		= 0x22,
	.id_mask	= 0x0f,
	.id		= 0x01,
	.reset_reg	= 0x0f,
	.adc_reg	= 0x25,
	.ibus_ua	= 1000,
	.vbus_uv	= 1000,
};

static const struct of_device_id sc8541_of_match[] = {
	{ .compatible = "nuvolta,nu2115", .data = &nu2115_chip },
	{ .compatible = "sgmicro,sgm41606s", .data = &sgm41606s_chip },
	{ .compatible = "southchip,sc8541", .data = &sc8541_chip },
	{ }
};
MODULE_DEVICE_TABLE(of, sc8541_of_match);

static const struct i2c_device_id sc8541_i2c_ids[] = {
	{ "nu2115", (kernel_ulong_t)&nu2115_chip },
	{ "sc8541", (kernel_ulong_t)&sc8541_chip },
	{ "sgm41606s", (kernel_ulong_t)&sgm41606s_chip },
	{ }
};
MODULE_DEVICE_TABLE(i2c, sc8541_i2c_ids);

static struct i2c_driver sc8541_driver = {
	.driver = {
		.name = "sc8541-charger",
		.of_match_table = sc8541_of_match,
		.pm = pm_sleep_ptr(&sc8541_pm_ops),
	},
	.probe = sc8541_probe,
	.remove = sc8541_off,
	.shutdown = sc8541_off,
	.id_table = sc8541_i2c_ids,
};
module_i2c_driver(sc8541_driver);

MODULE_DESCRIPTION("Southchip SC8541 and compatible charge pump driver");
MODULE_LICENSE("GPL");
