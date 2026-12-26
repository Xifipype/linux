// SPDX-License-Identifier: GPL-2.0-only
/*
 * MediaTek MT6375 fuel gauge driver
 *
 * Copyright (c) 2021 MediaTek Inc.
 *
 * A fuel gauge for the MT6375 SubPMIC. It derives the state of charge from a
 * mix of two sources: the open-circuit voltage (OCV) table supplied by the
 * monitored-battery node, and the on-chip hardware coulomb counter (FG_CAR in
 * the BM bank). The OCV estimate is accurate only while the cell rests, so it
 * is used to anchor the gauge whenever the current is small; between anchors
 * the accumulated charge from the coulomb counter tracks the state of charge
 * under load. The battery voltage comes from the auxiliary ADC, the signed
 * battery current from the gauge's own current sense. This
 * avoids the vendor's out-of-tree coulomb-counter daemon while still following
 * the charge accurately through a charge/discharge cycle.
 */

#include <linux/delay.h>
#include <linux/iio/consumer.h>
#include <linux/interrupt.h>
#include <linux/jiffies.h>
#include <linux/kernel.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/platform_device.h>
#include <linux/power_supply.h>
#include <linux/property.h>
#include <linux/regmap.h>
#include <linux/thermal.h>
#include <linux/unaligned.h>
#include <linux/workqueue.h>

#define MT6375_GAUGE_DEFAULT_RINT_UOHM	120000

/*
 * BM-bank coulomb counter. FG_CAR is a free-running 32-bit charge accumulator:
 * bit 31 is the sign (set while discharging) and bits 30:0 are the magnitude in
 * units of CHARGE_LSB. One LSB is 0.085 uAh (85 nAh).
 */
#define MT6375_REG_FGADC_CAR		0x278
#define MT6375_FGADC_CAR_SIZE		4
#define MT6375_FGADC_CHARGE_LSB_NAH	85

#define MT6375_GAUGE_DEFAULT_SHUNT_UOHM	1000

/*
 * The bootloader loads the gain error for the sense resistor that it expects.
 * The charge and current LSBs hold for that one; scale them for the one
 * mounted.
 */
#define MT6375_REG_FGADC_ANA_ELR4	0x263
#define MT6375_FG_GAINERR_SEL_MASK	GENMASK(1, 0)

/*
 * The accumulator is latched for a consistent read: set SW_READ_PRE, wait for
 * LATCHDATA_ST, read FG_CAR, then release with SW_CLEAR.
 */
#define MT6375_REG_FGADC_CON2		0x26F
#define MT6375_FG_LATCHDATA_ST		BIT(7)
#define MT6375_REG_FGADC_CON3		0x270
#define MT6375_FG_SW_CLEAR		BIT(3)
#define MT6375_FG_SW_READ_PRE		BIT(0)

/*
 * Instant battery current from the gauge's own sense resistor (CIC1), latched
 * like FG_CAR. Same sign convention as FG_CAR; one LSB is 610.352 uA.
 */
#define MT6375_REG_FGADC_CUR		0x2E7
#define MT6375_FGADC_CUR_LSB_NA		610352

/*
 * Hardware power-on Zero-Current Voltage (ZCV) latched by the PMIC AUXADC
 * before the AP/modem boot load starts. Bit 15 is RDY, bits 14:0 are the
 * 15-bit ADC value scaled as (raw * 1840 * 40 * 100) / 32768 uV.
 */
#define MT6375_REG_AUXADC_PWRON_PCHR	0x40C
#define MT6375_PWRON_PCHR_RDY		BIT(15)
#define MT6375_PWRON_PCHR_MASK		GENMASK(14, 0)

/*
 * Below this current magnitude the cell is treated as resting, so the OCV
 * estimate is trustworthy and the coulomb tracker is re-anchored to it.
 */
#define MT6375_GAUGE_REST_UA		60000
/* How long the cell has to rest before its voltage has relaxed to the OCV */
#define MT6375_GAUGE_RELAX_MS		60000

/*
 * The real capacity of the battery follows from the charge between two rests
 * that are this many percent apart. Ignore results below half of the design
 * capacity or this many percent above it.
 */
#define MT6375_GAUGE_LEARN_SPAN		50
#define MT6375_GAUGE_LEARN_MAX		110

/*
 * Interrupts of the gauge and of the battery voltage comparator. They share
 * one interrupt of the MT6375.
 */
#define MT6375_REG_BM_INT_CON_CLR(n)	(0x226 + (n) * 3)
#define MT6375_REG_BM_INT_CON0_SET	0x225
#define MT6375_REG_BM_INT_MASK0_CLR	0x22F
#define MT6375_REG_BM_INT_STATUS0	0x236
#define MT6375_BM_INT_CUR_H		BIT(2)	/* discharge current dropped */
#define MT6375_BM_INT_CUR_L		BIT(3)	/* discharge current rose */
#define MT6375_BM_INT_REGS		3
#define MT6375_REG_HK_INT_CON_CLR(n)	(0x312 + (n) * 3)
#define MT6375_REG_HK_INT_CON0_SET	0x311
#define MT6375_REG_HK_INT_MASK0_CLR	0x318
#define MT6375_REG_HK_INT_STATUS0	0x31C
#define MT6375_HK_INT_BAT_H		BIT(0)
#define MT6375_HK_INT_BAT_L		BIT(1)
#define MT6375_HK_INT_REGS		2

/* Thresholds for the instant battery current, coded like it */
#define MT6375_REG_FGADC_CUR_LTH	0x2E9
#define MT6375_REG_FGADC_CUR_HTH	0x2EB
/* Compare a bit earlier, for the tolerance of the measurement */
#define MT6375_GAUGE_OC_PERCENT		95

/* Battery voltage comparator */
#define MT6375_REG_LBAT0		0x4AD
#define MT6375_LBAT_EN			BIT(0)
#define MT6375_REG_LBAT1		0x4AE
#define MT6375_LBAT_DEBT_MIN		GENMASK(5, 4)
#define MT6375_LBAT_DEBT_MAX		GENMASK(3, 2)
#define MT6375_LBAT_DET_PRD		GENMASK(1, 0)
#define MT6375_REG_LBAT_MAX_EN		0x4AF
#define MT6375_REG_LBAT_VOLT_MAX	0x4B0
#define MT6375_REG_LBAT_MIN_EN		0x4B2
#define MT6375_REG_LBAT_VOLT_MIN	0x4B3
#define MT6375_LBAT_MINMAX_EN		GENMASK(1, 0)
#define MT6375_LBAT_FULL_MV		7360

/* How often to look for thresholds that fit the battery temperature better */
#define MT6375_GAUGE_VLOW_POLL_MS	30000

/* Thermal zone of the battery NTC thermistor */
#define MT6375_GAUGE_TZ_NAME		"battery-thermal"

/* Battery voltages in mV for a battery temperature from min_temp (degC) up */
struct mt6375_gauge_vlow {
	s32 min_temp;
	u32 low;
	u32 low_release;
	u32 crit;
	u32 crit_release;
};

#define MT6375_GAUGE_VLOW_MAX		4
#define MT6375_GAUGE_VLOW_CELLS		(sizeof(struct mt6375_gauge_vlow) / sizeof(u32))

/*
 * What the battery can still deliver, reported as a temperature in degrees so
 * that the cooling devices of the thermal framework can save power
 */
enum mt6375_gauge_load {
	MT6375_LOAD_OK,
	MT6375_LOAD_LOW_VOLTAGE,
	MT6375_LOAD_OVERCURRENT,
	MT6375_LOAD_CRITICAL_VOLTAGE,
};

/* State of charge and coulomb counter of a battery at rest */
struct mt6375_gauge_rest {
	int soc;
	s64 charge_uah;
};

struct mt6375_gauge_data {
	struct device *dev;
	struct regmap *regmap;
	struct iio_channel *vbat_chan;
	struct power_supply *psy;
	struct power_supply_battery_info *info;
	struct power_supply *chg_psy;
	struct thermal_zone_device *tz;
	u32 shunt_uohm;
	u32 gain_uohm;	/* sense resistor for which the LSBs hold */

	/* Serialises the coulomb-counter latch-read-release sequence. */
	struct mutex car_lock;

	/* Accumulated charge when user space was last told after a sleep */
	s64 notified_uah;

	/* Coulomb tracker anchor, captured at rest from the OCV estimate. */
	bool cc_anchored;
	bool zcv_used;		/* it only tells the charge at power-on */
	int anchor_soc;
	s64 anchor_charge_uah;
	/* When the current last dropped below MT6375_GAUGE_REST_UA, or 0 */
	unsigned long rest_since;
	/* Emptiest and fullest rest since the capacity was last learned */
	struct mt6375_gauge_rest lo, hi;
	bool rested;
	int full_uah;		/* learned, or 0 */
	/* Protects the tracker, which every reader of the capacity moves on */
	struct mutex soc_lock;

	/* The charger stops at the end and starts again below the start */
	int charge_start;
	int charge_end;

	/* Protection of the battery against overload */
	struct mutex load_lock;
	struct thermal_zone_device *load_tz;
	struct delayed_work vlow_work;
	struct mt6375_gauge_vlow vlow[MT6375_GAUGE_VLOW_MAX];
	const struct mt6375_gauge_vlow *vlow_cur;
	int num_vlow;
	u32 oc_ua[2];		/* limit, release */
	int vlow_level;		/* 0 good, 1 low, 2 critical */
	bool overcurrent;
	bool load_dropping;
};

/* Returns battery terminal voltage in microvolts */
static int mt6375_gauge_get_voltage(struct mt6375_gauge_data *ddata, int *uV)
{
	int ret, val;

	ret = iio_read_channel_processed(ddata->vbat_chan, &val);
	if (ret < 0)
		return ret;
	*uV = val;
	return 0;
}

/* True when the charger reports an input supply is present */
static bool mt6375_gauge_is_charging(struct mt6375_gauge_data *ddata)
{
	union power_supply_propval val;
	int ret;

	if (!ddata->chg_psy)
		ddata->chg_psy = power_supply_get_by_name("mt6375-charger");
	if (!ddata->chg_psy)
		return false;

	ret = power_supply_get_property(ddata->chg_psy,
					POWER_SUPPLY_PROP_ONLINE, &val);
	if (ret)
		return false;
	return val.intval != 0;
}

/* Battery temperature in tenths of a degree Celsius, from the NTC thermal zone */
static int mt6375_gauge_get_temp(struct mt6375_gauge_data *ddata, int *temp)
{
	int mdeg, ret;

	if (IS_ERR_OR_NULL(ddata->tz)) {
		ddata->tz = thermal_zone_get_zone_by_name(MT6375_GAUGE_TZ_NAME);
		if (IS_ERR(ddata->tz))
			return -ENODATA;
	}

	ret = thermal_zone_get_temp(ddata->tz, &mdeg);
	if (ret)
		return ret;

	*temp = mdeg / 100;
	return 0;
}

/* Overheat or cold once the battery leaves its alert temperature range */
static int mt6375_gauge_get_health(struct mt6375_gauge_data *ddata, int *health)
{
	struct power_supply_battery_info *info = ddata->info;
	int temp, ret;

	*health = POWER_SUPPLY_HEALTH_GOOD;

	ret = mt6375_gauge_get_temp(ddata, &temp);
	if (ret == -ENODATA)
		return 0;
	if (ret)
		return ret;

	/* Outside the operating range: overheat/cold; outside alert: warm/cool */
	if (info->temp_max < INT_MAX && temp > info->temp_max * 10)
		*health = POWER_SUPPLY_HEALTH_OVERHEAT;
	else if (info->temp_min > INT_MIN && temp < info->temp_min * 10)
		*health = POWER_SUPPLY_HEALTH_COLD;
	else if (info->temp_alert_max < INT_MAX &&
		 temp > info->temp_alert_max * 10)
		*health = POWER_SUPPLY_HEALTH_WARM;
	else if (info->temp_alert_min > INT_MIN &&
		 temp < info->temp_alert_min * 10)
		*health = POWER_SUPPLY_HEALTH_COOL;

	return 0;
}

/* Latch the fuel-gauge accumulator so FG_CAR can be read coherently. */
static int mt6375_gauge_latch(struct mt6375_gauge_data *ddata)
{
	u32 val;
	int i, ret;

	ret = regmap_read(ddata->regmap, MT6375_REG_FGADC_CON3, &val);
	if (ret)
		return ret;
	if (val & (MT6375_FG_SW_READ_PRE | MT6375_FG_SW_CLEAR))
		return -EBUSY;		/* a previous latch was left pending */

	ret = regmap_update_bits(ddata->regmap, MT6375_REG_FGADC_CON3,
				 MT6375_FG_SW_READ_PRE | MT6375_FG_SW_CLEAR,
				 MT6375_FG_SW_READ_PRE);
	if (ret)
		return ret;
	usleep_range(100, 200);

	for (i = 0; i < 3; i++) {
		ret = regmap_read(ddata->regmap, MT6375_REG_FGADC_CON2, &val);
		if (ret)
			return ret;
		if (val & MT6375_FG_LATCHDATA_ST)
			return 0;
		usleep_range(50, 100);
	}
	return -ETIMEDOUT;
}

/* Release the accumulator latch taken by mt6375_gauge_latch(). */
static void mt6375_gauge_unlatch(struct mt6375_gauge_data *ddata)
{
	u32 val;
	int i;

	if (regmap_update_bits(ddata->regmap, MT6375_REG_FGADC_CON3,
			       MT6375_FG_SW_READ_PRE | MT6375_FG_SW_CLEAR,
			       MT6375_FG_SW_CLEAR))
		return;
	usleep_range(100, 200);

	for (i = 0; i < 3; i++) {
		if (regmap_read(ddata->regmap, MT6375_REG_FGADC_CON2, &val))
			break;
		if (!(val & MT6375_FG_LATCHDATA_ST))
			break;
		usleep_range(50, 100);
	}

	regmap_update_bits(ddata->regmap, MT6375_REG_FGADC_CON3,
			   MT6375_FG_SW_CLEAR, 0);
}

/*
 * Read the hardware coulomb counter and return the accumulated charge in
 * microamp-hours. The value is signed relative to the counter's own power-on
 * reset: it rises while charging and falls while discharging, so only the
 * difference between two reads is meaningful.
 */
static int mt6375_gauge_read_charge(struct mt6375_gauge_data *ddata, s64 *uah)
{
	u8 buf[MT6375_FGADC_CAR_SIZE];
	u32 raw, mag;
	s64 lsb;
	int ret;

	mutex_lock(&ddata->car_lock);
	ret = mt6375_gauge_latch(ddata);
	if (!ret) {
		ret = regmap_bulk_read(ddata->regmap, MT6375_REG_FGADC_CAR, buf,
				       sizeof(buf));
		mt6375_gauge_unlatch(ddata);
	}
	mutex_unlock(&ddata->car_lock);
	if (ret)
		return ret;

	raw = buf[0] | buf[1] << 8 | buf[2] << 16 | (u32)buf[3] << 24;
	mag = raw & GENMASK(30, 0);

	if (mag == 0)
		lsb = 0;
	else if (raw & BIT(31))
		lsb = -(s64)(GENMASK(30, 0) - mag);	/* discharging */
	else
		lsb = mag;				/* charging */

	*uah = div_s64(lsb * MT6375_FGADC_CHARGE_LSB_NAH *
		       ddata->gain_uohm, 1000 * ddata->shunt_uohm);
	return 0;
}

/*
 * Returns the battery current in microamperes, positive while charging and
 * negative while discharging.
 */
static int mt6375_gauge_get_current(struct mt6375_gauge_data *ddata, int *uA)
{
	u8 buf[2];
	int raw, ret;

	mutex_lock(&ddata->car_lock);
	ret = mt6375_gauge_latch(ddata);
	if (!ret) {
		ret = regmap_bulk_read(ddata->regmap, MT6375_REG_FGADC_CUR, buf,
				       sizeof(buf));
		mt6375_gauge_unlatch(ddata);
	}
	mutex_unlock(&ddata->car_lock);
	if (ret)
		return ret;

	/* Values above 0x7fff count down from 0xffff while discharging */
	raw = buf[0] | buf[1] << 8;
	if (raw > S16_MAX)
		raw -= U16_MAX;

	*uA = div_s64((s64)raw * MT6375_FGADC_CUR_LSB_NA *
		      ddata->gain_uohm, 1000 * ddata->shunt_uohm);
	return 0;
}

/* Open-circuit state of charge from the ADC voltage, IR-compensated. */
static int mt6375_gauge_ocv_soc(struct mt6375_gauge_data *ddata)
{
	int ret, vbat, ibat, ocv, rint;

	ret = mt6375_gauge_get_voltage(ddata, &vbat);
	if (ret)
		return ret;
	ret = mt6375_gauge_get_current(ddata, &ibat);
	if (ret)
		ibat = 0;

	rint = ddata->info->factory_internal_resistance_uohm;
	if (rint <= 0)
		rint = MT6375_GAUGE_DEFAULT_RINT_UOHM;

	/*
	 * Compensate the measured terminal voltage back to the open-circuit
	 * voltage: a charging current raises the terminal voltage, a
	 * discharging one makes it sag.
	 */
	ocv = vbat - div_s64((s64)ibat * rint, 1000000);

	ret = power_supply_batinfo_ocv2cap(ddata->info, ocv, 25);
	if (ret < 0)
		return ret;

	return clamp(ret, 0, 100);
}

/* Read hardware power-on Zero-Current Voltage (ZCV) in microvolts. */
static int mt6375_gauge_get_pwron_zcv(struct mt6375_gauge_data *ddata, int *uV)
{
	u8 buf[2];
	u16 raw;
	int ret, val;

	ret = regmap_bulk_read(ddata->regmap, MT6375_REG_AUXADC_PWRON_PCHR,
			       buf, sizeof(buf));
	if (ret)
		return ret;

	raw = buf[0] | (buf[1] << 8);
	if (!(raw & MT6375_PWRON_PCHR_RDY))
		return -ENODATA;

	val = div_s64((s64)(raw & MT6375_PWRON_PCHR_MASK) * 1840 * 40 * 100,
		      32768);
	if (val < 3200000 || val > 4600000)
		return -ERANGE;

	*uV = val;
	return 0;
}

/* The battery has rested: find out how much charge it still takes */
static void mt6375_gauge_learn_full(struct mt6375_gauge_data *ddata, int soc,
				    s64 charge_uah)
{
	int design_uah = ddata->info->charge_full_design_uah;
	struct mt6375_gauge_rest now = { .soc = soc, .charge_uah = charge_uah };
	s64 full_uah;

	if (!ddata->rested || soc <= ddata->lo.soc)
		ddata->lo = now;
	if (!ddata->rested || soc >= ddata->hi.soc)
		ddata->hi = now;
	ddata->rested = true;

	if (ddata->hi.soc - ddata->lo.soc < MT6375_GAUGE_LEARN_SPAN)
		return;

	full_uah = div_s64((ddata->hi.charge_uah - ddata->lo.charge_uah) * 100,
			   ddata->hi.soc - ddata->lo.soc);
	ddata->lo = now;
	ddata->hi = now;

	if (full_uah * 2 < design_uah ||
	    full_uah * 100 > (s64)design_uah * MT6375_GAUGE_LEARN_MAX) {
		dev_dbg(ddata->dev, "Unlikely capacity of %lld uAh\n", full_uah);
		return;
	}
	ddata->full_uah = min_t(s64, full_uah, design_uah);
}

static int mt6375_gauge_get_capacity(struct mt6375_gauge_data *ddata, int *cap)
{
	int ocv_soc, ibat, full_uah, soc;
	s64 charge_uah;
	bool relaxed;
	int ret;

	guard(mutex)(&ddata->soc_lock);

	ocv_soc = mt6375_gauge_ocv_soc(ddata);
	if (ocv_soc < 0)
		return ocv_soc;

	/* Without a coulomb counter or a battery capacity, fall back to OCV. */
	full_uah = ddata->full_uah ?: ddata->info->charge_full_design_uah;
	if (mt6375_gauge_read_charge(ddata, &charge_uah) || full_uah <= 0) {
		ddata->cc_anchored = false;
		*cap = ocv_soc;
		return 0;
	}

	ret = mt6375_gauge_get_current(ddata, &ibat);

	/*
	 * Re-anchor to the OCV estimate on the first read and whenever the cell
	 * has rested long enough for its voltage to relax: OCV is trustworthy
	 * there. On the very first read after boot, prefer the hardware PWRON
	 * ZCV (latched before CPU/modem boot load sags VBAT) if valid.
	 */
	if (ret || abs(ibat) >= MT6375_GAUGE_REST_UA)
		ddata->rest_since = 0;
	else if (!ddata->rest_since)
		ddata->rest_since = jiffies ?: 1;

	relaxed = ddata->rest_since &&
		  time_after(jiffies, ddata->rest_since +
			     msecs_to_jiffies(MT6375_GAUGE_RELAX_MS));
	if (relaxed)
		mt6375_gauge_learn_full(ddata, ocv_soc, charge_uah);

	if (!ddata->cc_anchored) {
		int zcv_uv, zcv_soc = ocv_soc;

		if (!ddata->zcv_used && !mt6375_gauge_get_pwron_zcv(ddata, &zcv_uv)) {
			int s = power_supply_batinfo_ocv2cap(ddata->info,
							     zcv_uv, 25);
			if (s >= 0)
				zcv_soc = clamp(s, 0, 100);
		}
		ddata->zcv_used = true;
		ddata->anchor_soc = zcv_soc;
		ddata->anchor_charge_uah = charge_uah;
		ddata->cc_anchored = true;
		soc = zcv_soc;
	} else if (relaxed) {
		ddata->anchor_soc = ocv_soc;
		ddata->anchor_charge_uah = charge_uah;
		soc = ocv_soc;
	} else {
		soc = ddata->anchor_soc +
		      div_s64((charge_uah - ddata->anchor_charge_uah) * 100,
			      full_uah);
	}

	*cap = clamp(soc, 0, 100);
	return 0;
}

/*
 * The battery is charging, full or idle as the charger feeding it says. That
 * charger is offline while a charge pump does its work, the current shows it.
 */
static int mt6375_gauge_get_status(struct mt6375_gauge_data *ddata, int *status)
{
	union power_supply_propval val;
	int ua;

	if (!mt6375_gauge_is_charging(ddata)) {
		*status = POWER_SUPPLY_STATUS_DISCHARGING;
		if (!mt6375_gauge_get_current(ddata, &ua) &&
		    ua > MT6375_GAUGE_REST_UA)
			*status = POWER_SUPPLY_STATUS_CHARGING;
		return 0;
	}

	if (power_supply_get_property(ddata->chg_psy, POWER_SUPPLY_PROP_STATUS,
				      &val))
		*status = POWER_SUPPLY_STATUS_UNKNOWN;
	else
		*status = val.intval;
	return 0;
}

static int mt6375_gauge_get_property(struct power_supply *psy,
				     enum power_supply_property psp,
				     union power_supply_propval *val)
{
	struct mt6375_gauge_data *ddata = power_supply_get_drvdata(psy);
	struct power_supply_battery_info *info = ddata->info;
	s64 charge_uah;
	int ret;

	/* The charger can ask as soon as this is registered */
	if (!info)
		return -EAGAIN;

	switch (psp) {
	case POWER_SUPPLY_PROP_STATUS:
		ret = mt6375_gauge_get_status(ddata, &val->intval);
		if (ret)
			return ret;
		break;
	case POWER_SUPPLY_PROP_HEALTH:
		ret = mt6375_gauge_get_health(ddata, &val->intval);
		if (ret)
			return ret;
		break;
	case POWER_SUPPLY_PROP_PRESENT:
		val->intval = 1;
		break;
	case POWER_SUPPLY_PROP_TECHNOLOGY:
		val->intval = info->technology;
		break;
	case POWER_SUPPLY_PROP_VOLTAGE_NOW:
		ret = mt6375_gauge_get_voltage(ddata, &val->intval);
		if (ret)
			return ret;
		break;
	case POWER_SUPPLY_PROP_CURRENT_NOW:
		ret = mt6375_gauge_get_current(ddata, &val->intval);
		if (ret)
			return ret;
		break;
	case POWER_SUPPLY_PROP_CAPACITY:
		ret = mt6375_gauge_get_capacity(ddata, &val->intval);
		if (ret)
			return ret;
		break;
	case POWER_SUPPLY_PROP_TEMP:
		ret = mt6375_gauge_get_temp(ddata, &val->intval);
		if (ret)
			return ret;
		break;
	case POWER_SUPPLY_PROP_CHARGE_COUNTER:
		ret = mt6375_gauge_read_charge(ddata, &charge_uah);
		if (ret)
			return ret;
		val->intval = charge_uah;
		break;
	case POWER_SUPPLY_PROP_CHARGE_FULL:
		if (!ddata->full_uah)
			return -ENODATA;
		val->intval = ddata->full_uah;
		break;
	case POWER_SUPPLY_PROP_CHARGE_FULL_DESIGN:
		val->intval = info->charge_full_design_uah;
		break;
	case POWER_SUPPLY_PROP_VOLTAGE_MAX_DESIGN:
		val->intval = info->voltage_max_design_uv;
		break;
	case POWER_SUPPLY_PROP_VOLTAGE_MIN_DESIGN:
		val->intval = info->voltage_min_design_uv;
		break;
	case POWER_SUPPLY_PROP_CHARGE_CONTROL_START_THRESHOLD:
		val->intval = ddata->charge_start;
		break;
	case POWER_SUPPLY_PROP_CHARGE_CONTROL_END_THRESHOLD:
		val->intval = ddata->charge_end;
		break;
	default:
		return -EINVAL;
	}
	return 0;
}

static int mt6375_gauge_set_property(struct power_supply *psy,
				     enum power_supply_property psp,
				     const union power_supply_propval *val)
{
	struct mt6375_gauge_data *ddata = power_supply_get_drvdata(psy);

	if (val->intval < 0 || val->intval > 100)
		return -EINVAL;

	switch (psp) {
	case POWER_SUPPLY_PROP_CHARGE_CONTROL_START_THRESHOLD:
		ddata->charge_start = val->intval;
		return 0;
	case POWER_SUPPLY_PROP_CHARGE_CONTROL_END_THRESHOLD:
		if (!val->intval)
			return -EINVAL;
		ddata->charge_end = val->intval;
		return 0;
	default:
		return -EINVAL;
	}
}

static int mt6375_gauge_property_is_writeable(struct power_supply *psy,
					      enum power_supply_property psp)
{
	return psp == POWER_SUPPLY_PROP_CHARGE_CONTROL_START_THRESHOLD ||
	       psp == POWER_SUPPLY_PROP_CHARGE_CONTROL_END_THRESHOLD;
}

static enum power_supply_property mt6375_gauge_properties[] = {
	POWER_SUPPLY_PROP_STATUS,
	POWER_SUPPLY_PROP_HEALTH,
	POWER_SUPPLY_PROP_PRESENT,
	POWER_SUPPLY_PROP_TECHNOLOGY,
	POWER_SUPPLY_PROP_VOLTAGE_NOW,
	POWER_SUPPLY_PROP_CURRENT_NOW,
	POWER_SUPPLY_PROP_CAPACITY,
	POWER_SUPPLY_PROP_TEMP,
	POWER_SUPPLY_PROP_CHARGE_COUNTER,
	POWER_SUPPLY_PROP_CHARGE_FULL,
	POWER_SUPPLY_PROP_CHARGE_FULL_DESIGN,
	POWER_SUPPLY_PROP_VOLTAGE_MAX_DESIGN,
	POWER_SUPPLY_PROP_VOLTAGE_MIN_DESIGN,
	POWER_SUPPLY_PROP_CHARGE_CONTROL_START_THRESHOLD,
	POWER_SUPPLY_PROP_CHARGE_CONTROL_END_THRESHOLD,
};

static const struct power_supply_desc mt6375_gauge_psy_desc = {
	.name		= "mt6375-gauge",
	.type		= POWER_SUPPLY_TYPE_BATTERY,
	.properties	= mt6375_gauge_properties,
	.num_properties	= ARRAY_SIZE(mt6375_gauge_properties),
	.get_property	= mt6375_gauge_get_property,
	.set_property	= mt6375_gauge_set_property,
	.property_is_writeable = mt6375_gauge_property_is_writeable,
	.external_power_changed = power_supply_changed,
	/* "battery-thermal" exists already, and the temperature comes from it */
	.no_thermal	= true,
};

/* Threshold register value for a discharge current */
static u16 mt6375_gauge_oc_code(struct mt6375_gauge_data *ddata, u32 ua)
{
	u64 lsb = div_u64((u64)ua * ddata->shunt_uohm, ddata->gain_uohm);

	lsb = div_u64(lsb * 1000, MT6375_FGADC_CUR_LSB_NA);
	lsb = div_u64(lsb * MT6375_GAUGE_OC_PERCENT, 100);
	return U16_MAX - min_t(u64, lsb, S16_MAX);
}

static int mt6375_gauge_write16(struct mt6375_gauge_data *ddata,
				unsigned int reg, u16 val)
{
	u8 buf[2];

	put_unaligned_le16(val, buf);
	return regmap_bulk_write(ddata->regmap, reg, buf, sizeof(buf));
}

/* Wait for the next higher and lower level. Call with load_lock held. */
static int mt6375_gauge_arm(struct mt6375_gauge_data *ddata)
{
	const struct mt6375_gauge_vlow *v = ddata->vlow_cur;
	struct regmap *map = ddata->regmap;
	u32 low = ddata->vlow_level ? v->crit : v->low;
	u32 high = ddata->vlow_level == 2 ? v->crit_release : v->low_release;
	int ret;

	ret = regmap_write(map, MT6375_REG_BM_INT_CON_CLR(0),
			   MT6375_BM_INT_CUR_H | MT6375_BM_INT_CUR_L);
	/* Turn the comparator off for a moment, so that it starts anew */
	ret = ret ?: regmap_write(map, MT6375_REG_LBAT0, 0);
	ret = ret ?: regmap_write(map, MT6375_REG_LBAT_MIN_EN, 0);
	ret = ret ?: regmap_write(map, MT6375_REG_LBAT_MAX_EN, 0);
	ret = ret ?: mt6375_gauge_write16(ddata, MT6375_REG_LBAT_VOLT_MIN,
					  (low << 12) / MT6375_LBAT_FULL_MV);
	ret = ret ?: mt6375_gauge_write16(ddata, MT6375_REG_LBAT_VOLT_MAX,
					  (high << 12) / MT6375_LBAT_FULL_MV);
	ret = ret ?: mt6375_gauge_write16(ddata, MT6375_REG_FGADC_CUR_LTH,
					  mt6375_gauge_oc_code(ddata, ddata->oc_ua[0]));
	ret = ret ?: mt6375_gauge_write16(ddata, MT6375_REG_FGADC_CUR_HTH,
					  mt6375_gauge_oc_code(ddata, ddata->oc_ua[1]));
	if (ret)
		return ret;
	usleep_range(200, 300);

	/* What is still pending belongs to the old thresholds */
	ret = regmap_write(map, MT6375_REG_HK_INT_STATUS0,
			   MT6375_HK_INT_BAT_H | MT6375_HK_INT_BAT_L);
	ret = ret ?: regmap_write(map, MT6375_REG_BM_INT_STATUS0,
				  MT6375_BM_INT_CUR_H | MT6375_BM_INT_CUR_L);
	ret = ret ?: regmap_write(map, MT6375_REG_BM_INT_CON0_SET,
				  ddata->overcurrent ? MT6375_BM_INT_CUR_H :
						       MT6375_BM_INT_CUR_L);
	if (!ret && ddata->vlow_level < 2)
		ret = regmap_write(map, MT6375_REG_LBAT_MIN_EN, MT6375_LBAT_MINMAX_EN);
	if (!ret && ddata->vlow_level > 0)
		ret = regmap_write(map, MT6375_REG_LBAT_MAX_EN, MT6375_LBAT_MINMAX_EN);
	return ret ?: regmap_write(map, MT6375_REG_LBAT0, MT6375_LBAT_EN);
}

static enum mt6375_gauge_load mt6375_gauge_get_load(struct mt6375_gauge_data *ddata)
{
	if (ddata->vlow_level == 2)
		return MT6375_LOAD_CRITICAL_VOLTAGE;
	if (ddata->overcurrent)
		return MT6375_LOAD_OVERCURRENT;
	return ddata->vlow_level ? MT6375_LOAD_LOW_VOLTAGE : MT6375_LOAD_OK;
}

static irqreturn_t mt6375_gauge_irq(int irq, void *data)
{
	struct mt6375_gauge_data *ddata = data;
	enum mt6375_gauge_load old, load;
	unsigned int hk, bm;
	int ret;

	mutex_lock(&ddata->load_lock);
	if (regmap_read(ddata->regmap, MT6375_REG_HK_INT_STATUS0, &hk) ||
	    regmap_read(ddata->regmap, MT6375_REG_BM_INT_STATUS0, &bm)) {
		mutex_unlock(&ddata->load_lock);
		return IRQ_HANDLED;
	}

	old = mt6375_gauge_get_load(ddata);
	if ((hk & MT6375_HK_INT_BAT_L) && ddata->vlow_level < 2)
		ddata->vlow_level++;
	else if ((hk & MT6375_HK_INT_BAT_H) && ddata->vlow_level > 0)
		ddata->vlow_level--;
	if ((bm & MT6375_BM_INT_CUR_L) && !ddata->overcurrent)
		ddata->overcurrent = true;
	else if ((bm & MT6375_BM_INT_CUR_H) && ddata->overcurrent)
		ddata->overcurrent = false;
	load = mt6375_gauge_get_load(ddata);
	if (load != old)
		ddata->load_dropping = load < old;

	ret = mt6375_gauge_arm(ddata);
	mutex_unlock(&ddata->load_lock);
	if (ret)
		dev_err_ratelimited(ddata->dev, "Failed to set thresholds: %d\n", ret);

	if (load == old)
		return IRQ_HANDLED;

	thermal_zone_device_update(ddata->load_tz, THERMAL_EVENT_UNSPECIFIED);
	/* The governor lowers the cooling states one trip at a time */
	if (load < old)
		thermal_zone_device_update(ddata->load_tz, THERMAL_EVENT_UNSPECIFIED);

	return IRQ_HANDLED;
}

/* A cold battery needs higher thresholds */
static void mt6375_gauge_vlow_work(struct work_struct *work)
{
	struct mt6375_gauge_data *ddata =
		container_of(work, struct mt6375_gauge_data, vlow_work.work);
	const struct mt6375_gauge_vlow *v = ddata->vlow, *old;
	int temp, ret = 0;

	if (!mt6375_gauge_get_temp(ddata, &temp)) {
		while (v < &ddata->vlow[ddata->num_vlow - 1] && temp < v->min_temp * 10)
			v++;

		mutex_lock(&ddata->load_lock);
		old = ddata->vlow_cur;
		if (v != old) {
			ddata->vlow_cur = v;
			ret = mt6375_gauge_arm(ddata);
			if (ret)	/* try again the next time */
				ddata->vlow_cur = old;
		}
		mutex_unlock(&ddata->load_lock);
	}
	if (ret)
		dev_err(ddata->dev, "Failed to set thresholds: %d\n", ret);

	schedule_delayed_work(&ddata->vlow_work,
			      msecs_to_jiffies(MT6375_GAUGE_VLOW_POLL_MS));
}

static int mt6375_gauge_load_get_temp(struct thermal_zone_device *tz, int *temp)
{
	struct mt6375_gauge_data *ddata = thermal_zone_device_priv(tz);

	guard(mutex)(&ddata->load_lock);
	*temp = mt6375_gauge_get_load(ddata) * 1000;
	return 0;
}

static int mt6375_gauge_load_get_trend(struct thermal_zone_device *tz,
				       const struct thermal_trip *trip,
				       enum thermal_trend *trend)
{
	struct mt6375_gauge_data *ddata = thermal_zone_device_priv(tz);

	guard(mutex)(&ddata->load_lock);
	*trend = ddata->load_dropping ? THERMAL_TREND_DROPPING :
					THERMAL_TREND_RAISING;
	return 0;
}

static const struct thermal_zone_device_ops mt6375_gauge_load_ops = {
	.get_temp = mt6375_gauge_load_get_temp,
	.get_trend = mt6375_gauge_load_get_trend,
};

static void mt6375_gauge_stop_load(void *data)
{
	struct mt6375_gauge_data *ddata = data;

	cancel_delayed_work_sync(&ddata->vlow_work);
	regmap_write(ddata->regmap, MT6375_REG_LBAT0, 0);
	regmap_write(ddata->regmap, MT6375_REG_BM_INT_CON_CLR(0), 0xff);
}

/*
 * Tell the thermal framework when the battery voltage drops too low or the
 * battery current gets too high, before the phone turns off.
 */
static int mt6375_gauge_init_load(struct mt6375_gauge_data *ddata)
{
	struct device *dev = ddata->dev;
	struct regmap *map = ddata->regmap;
	int i, irq, num, ret;

	irq = platform_get_irq_optional(to_platform_device(dev), 0);
	if (irq == -ENXIO)
		return 0;
	if (irq < 0)
		return irq;

	num = device_property_count_u32(dev, "mediatek,low-voltage-limits");
	if (num <= 0 || num % MT6375_GAUGE_VLOW_CELLS ||
	    num > MT6375_GAUGE_VLOW_MAX * MT6375_GAUGE_VLOW_CELLS)
		return dev_err_probe(dev, -EINVAL, "Invalid low voltage limits\n");
	ddata->num_vlow = num / MT6375_GAUGE_VLOW_CELLS;
	ret = device_property_read_u32_array(dev, "mediatek,low-voltage-limits",
					     (u32 *)ddata->vlow, num);
	if (ret)
		return ret;
	ret = device_property_read_u32_array(dev, "mediatek,overcurrent-microamp",
					     ddata->oc_ua, ARRAY_SIZE(ddata->oc_ua));
	if (ret)
		return dev_err_probe(dev, ret, "Invalid overcurrent limits\n");

	mutex_init(&ddata->load_lock);
	INIT_DELAYED_WORK(&ddata->vlow_work, mt6375_gauge_vlow_work);
	ddata->vlow_cur = ddata->vlow;

	/* The bootloader can have left some interrupts on */
	for (i = 0; i < MT6375_BM_INT_REGS && !ret; i++)
		ret = regmap_write(map, MT6375_REG_BM_INT_CON_CLR(i), 0xff);
	for (i = 0; i < MT6375_HK_INT_REGS && !ret; i++)
		ret = regmap_write(map, MT6375_REG_HK_INT_CON_CLR(i), 0xff);
	ret = ret ?: regmap_write(map, MT6375_REG_BM_INT_MASK0_CLR,
				  MT6375_BM_INT_CUR_H | MT6375_BM_INT_CUR_L);
	ret = ret ?: regmap_write(map, MT6375_REG_HK_INT_MASK0_CLR,
				  MT6375_HK_INT_BAT_H | MT6375_HK_INT_BAT_L);
	/* Look every 15 ms, react to one low or eight high voltages */
	ret = ret ?: regmap_write(map, MT6375_REG_LBAT1, MT6375_LBAT_DEBT_MAX);
	if (ret)
		return ret;

	ddata->load_tz = devm_thermal_of_zone_register(dev, 0, ddata,
						       &mt6375_gauge_load_ops);
	if (IS_ERR(ddata->load_tz))
		return dev_err_probe(dev, PTR_ERR(ddata->load_tz),
				     "No thermal zone for the battery load\n");

	ret = devm_add_action_or_reset(dev, mt6375_gauge_stop_load, ddata);
	if (ret)
		return ret;
	ret = devm_request_threaded_irq(dev, irq, NULL, mt6375_gauge_irq,
					IRQF_ONESHOT, "mt6375-gauge", ddata);
	if (ret)
		return ret;

	scoped_guard(mutex, &ddata->load_lock)
		ret = mt6375_gauge_arm(ddata);
	ret = ret ?: regmap_write(map, MT6375_REG_HK_INT_CON0_SET,
				  MT6375_HK_INT_BAT_H | MT6375_HK_INT_BAT_L);
	if (!ret)
		schedule_delayed_work(&ddata->vlow_work, 0);
	return ret;
}

static int mt6375_gauge_init_gain(struct mt6375_gauge_data *ddata)
{
	static const u32 gain_uohm[] = { 5000, 2000, 1000, 500 };
	u32 sel;
	int ret;

	ret = regmap_read(ddata->regmap, MT6375_REG_FGADC_ANA_ELR4, &sel);
	if (ret)
		return ret;

	sel &= MT6375_FG_GAINERR_SEL_MASK;
	ddata->gain_uohm = gain_uohm[sel];
	/* With the gain error for 2 mOhm, the bootloader leaves this at 0 */
	if (!sel && ddata->shunt_uohm == 2000)
		ddata->gain_uohm = 2000;

	return 0;
}

static int mt6375_gauge_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct mt6375_gauge_data *ddata;
	struct power_supply_config cfg = {};
	int ret;

	ddata = devm_kzalloc(dev, sizeof(*ddata), GFP_KERNEL);
	if (!ddata)
		return -ENOMEM;

	ddata->dev = dev;
	mutex_init(&ddata->car_lock);
	mutex_init(&ddata->soc_lock);
	ddata->charge_start = 95;
	ddata->charge_end = 100;

	ddata->regmap = dev_get_regmap(dev->parent, NULL);
	if (!ddata->regmap)
		return dev_err_probe(dev, -ENODEV, "Failed to get regmap\n");

	ddata->shunt_uohm = MT6375_GAUGE_DEFAULT_SHUNT_UOHM;
	device_property_read_u32(dev, "shunt-resistor-micro-ohms",
				 &ddata->shunt_uohm);
	if (!ddata->shunt_uohm)
		return dev_err_probe(dev, -EINVAL, "Invalid sense resistor\n");
	ret = mt6375_gauge_init_gain(ddata);
	if (ret)
		return dev_err_probe(dev, ret, "Failed to read the gain\n");

	ddata->vbat_chan = devm_iio_channel_get(dev, "vbat");
	if (IS_ERR(ddata->vbat_chan))
		return dev_err_probe(dev, PTR_ERR(ddata->vbat_chan),
				     "Failed to get vbat ADC channel\n");

	cfg.drv_data = ddata;
	cfg.fwnode = dev_fwnode(dev);

	ddata->psy = devm_power_supply_register(dev, &mt6375_gauge_psy_desc,
						&cfg);
	if (IS_ERR(ddata->psy))
		return dev_err_probe(dev, PTR_ERR(ddata->psy),
				     "Failed to register power supply\n");

	ret = power_supply_get_battery_info(ddata->psy, &ddata->info);
	if (ret)
		return dev_err_probe(dev, ret,
				     "Failed to get battery info\n");

	if (!ddata->info->ocv_table[0])
		return dev_err_probe(dev, -EINVAL,
				     "monitored-battery has no ocv-capacity-table\n");

	platform_set_drvdata(pdev, ddata);

	/* The gauge is useful without it */
	ret = mt6375_gauge_init_load(ddata);
	if (ret)
		dev_err(dev, "No protection against overload: %d\n", ret);
	return 0;
}

static void mt6375_gauge_remove(struct platform_device *pdev)
{
	struct mt6375_gauge_data *ddata = platform_get_drvdata(pdev);

	if (ddata->chg_psy)
		power_supply_put(ddata->chg_psy);
	power_supply_put_battery_info(ddata->psy, ddata->info);
}

/*
 * User space polls the battery, but its timers stand still while the system
 * sleeps. Tell it when the charge moved by a percent meanwhile.
 */
static int mt6375_gauge_resume(struct device *dev)
{
	struct mt6375_gauge_data *ddata = dev_get_drvdata(dev);
	s64 uah;

	if (mt6375_gauge_read_charge(ddata, &uah))
		return 0;

	if (abs(uah - ddata->notified_uah) >= ddata->info->charge_full_design_uah / 100) {
		ddata->notified_uah = uah;
		power_supply_changed(ddata->psy);
	}

	return 0;
}

static DEFINE_SIMPLE_DEV_PM_OPS(mt6375_gauge_pm_ops, NULL, mt6375_gauge_resume);

static const struct of_device_id mt6375_gauge_of_match[] = {
	{ .compatible = "mediatek,mt6375-gauge" },
	{}
};
MODULE_DEVICE_TABLE(of, mt6375_gauge_of_match);

static struct platform_driver mt6375_gauge_driver = {
	.driver = {
		.name = "mt6375-gauge",
		.of_match_table = mt6375_gauge_of_match,
		.pm = pm_sleep_ptr(&mt6375_gauge_pm_ops),
	},
	.probe = mt6375_gauge_probe,
	.remove = mt6375_gauge_remove,
};
module_platform_driver(mt6375_gauge_driver);

MODULE_DESCRIPTION("MediaTek MT6375 Fuel Gauge Driver");
MODULE_LICENSE("GPL");
