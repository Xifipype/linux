// SPDX-License-Identifier: GPL-2.0-only
/*
 * USB PD PPS fast charging through a charge pump
 *
 * A 2:1 charge pump connects the battery to VBUS almost directly, so the charge
 * current is set by the voltage of the source, in steps of 20 mV. This driver
 * takes a programmable (PPS) source from the TCPM, puts the main charger into
 * high impedance, turns the pump on and then keeps the source voltage where the
 * battery voltage, the currents and the temperatures stay inside their limits.
 * Below and above the range of the pump, on every error and once the current
 * has tapered off, the source goes back to 5 V and the main charger takes over.
 *
 * The method and all limits come from the PE5.0 algorithm of MediaTek and from
 * the settings Nothing ships for the CMF Phone 2 Pro. A limit here can be
 * stricter than there, but not looser.
 */

#include <drm/drm_panel.h>
#include <linux/delay.h>
#include <linux/gpio/consumer.h>
#include <linux/iio/consumer.h>
#include <linux/jiffies.h>
#include <linux/module.h>
#include <linux/platform_device.h>
#include <linux/power_supply.h>
#include <linux/property.h>
#include <linux/suspend.h>
#include <linux/thermal.h>
#include <linux/workqueue.h>

/* Values of "online" of the TCPM source */
#define PPS_SOURCE_FIXED	1
#define PPS_SOURCE_PPS		2

/* The programmable source: usable range, steps, first current */
#define PPS_VBUS_MIN_UV		6800000
#define PPS_VBUS_MAX_UV		11000000
#define PPS_VBUS_STEP_UV	20000
#define PPS_IBUS_START_UA	1000000
#define PPS_IBUS_STEP_UA	250000

/*
 * The most that is taken from the source, and what is taken at most as long as
 * the skin temperature or the resistance of the cable is not known, or when
 * VBUS cannot be connected to ground.
 */
#define PPS_IBUS_MAX_UA		2500000
#define PPS_IBUS_SAFE_UA	2500000
#define PPS_IBUS_TOLERANCE_UA	300000

/* Measure the cable from this current on, unless the source limits it */
#define PPS_CABLE_IBUS_MIN_UA	1000000
#define PPS_CABLE_IBUS_GAP_UA	200000
#define PPS_CABLE_SAMPLES	5
/* Less than this is no cable but a wrong measurement */
#define PPS_CABLE_MIN_MOHM	20

/* Give up when VBUS is that much above twice the battery voltage */
#define PPS_VBUS_DROP_MAX_UV	1000000

/* Leave the voltage alone when a limit is that close */
#define PPS_IBUS_GAP_UA		200000
#define PPS_VBAT_GAP_UV		50000
#define PPS_VSYS_GAP_UV		40000

#define PPS_VBAT_START_MIN_UV	3500000
#define PPS_VBAT_START_MAX_UV	4450000
#define PPS_VBAT_CV_UV		4490000
#define PPS_VBAT_CV_COOL_UV	4480000
#define PPS_VBAT_FAULT_UV	4550000
#define PPS_VSYS_MAX_UV		4700000
#define PPS_SOC_MAX		99
/* Start only this many percent below the limit that the user has set */
#define PPS_SOC_HYST		5

/* The battery is as good as full: the main charger does the rest */
#define PPS_IBAT_END_UA		900000
#define PPS_VBAT_END_GAP_UV	30000

/* Temperatures in tenths of a degree Celsius */
#define PPS_TBAT_MIN		100
#define PPS_TBAT_COOL		200
#define PPS_TBAT_MAX		450
#define PPS_TBAT_HYST		30
#define PPS_TPUMP_MIN		0
#define PPS_TPUMP_MAX		750
#define PPS_TPORT_MIN		0
#define PPS_TPORT_COOL		450
#define PPS_TPORT_MAX		500
/*
 * No charging at all through a connector this hot until it is cool again. The
 * same holds for one that is warmer than the battery and gets hot quickly, like
 * from dirt between its contacts.
 */
#define PPS_TPORT_HOT		530
#define PPS_TPORT_FAST_MIN	300
#define PPS_TPORT_FAST_OVER	120	/* above the battery */
#define PPS_TPORT_FAST_RISE	30	/* in PPS_TPORT_SAMPLES loops */
#define PPS_TPORT_FAST_COOL	60	/* above the battery */
#define PPS_TPORT_SAMPLES	3
/* Two readings that differ by more than this, or any above that: no short */
#define PPS_TPORT_NOISE		20
#define PPS_TPORT_VALID_MAX	1000

/* What the source has to be at before the main charger may use it again */
#define PPS_VBUS_FIXED_MAX_UV	5500000

/* Starts per plug-in, and the pause before the next one */
#define PPS_TRIES		3
#define PPS_PAUSE_MS		30000

#define PPS_LOOP_MS		500
#define PPS_IDLE_MS		10000
#define PPS_RELEASE_MS		1000
#define PPS_SKIN_MS		5000
/* A PPS source falls back to 5 V when it gets no request for 10 s */
#define PPS_KEEPALIVE_MS	4000
/* Shorter than this without a source is a PD hard reset, not an unplug */
#define PPS_UNPLUG_MS		3000
#define PPS_TIME_MAX_MS		(3 * 3600 * MSEC_PER_SEC)

/* Highest input current while the battery is below a voltage */
struct pps_step {
	int vbat_uv;
	int ibus_ua;
};

static const struct pps_step pps_steps_cool[] = {
	{ 4250000, 3000000 },
	{ 4300000, 2460000 },
	{ 4480000, 1968000 },
	{ INT_MAX, 1722000 },
};

static const struct pps_step pps_steps[] = {
	{ 4450000, 3000000 },
	{ 4480000, 2460000 },
	{ INT_MAX, 1722000 },
};

/* Highest input current up to a pump temperature */
static const struct {
	int temp;
	int ibus_ua;
} pps_pump_steps[] = {
	{ 59, 2700000 },
	{ 599, 3000000 },
	{ 649, 2900000 },
	{ 699, 2800000 },
	{ INT_MAX, 2100000 },
};

/* Highest input current up to a cable resistance, contacts included */
static const struct {
	int mohm;
	int ibus_ua;
} pps_cable_steps[] = {
	{ 250, 3000000 },
	{ 300, 2500000 },
	{ 375, 2000000 },
	{ 500, 1500000 },
	{ INT_MAX, 0 },
};

/*
 * Highest battery current from a skin temperature on, and how much cooler it
 * has to get to leave that step. The phone may get warmer with the screen off.
 */
struct pps_skin_step {
	int temp;
	int hyst;
	int ibat_ua;
};

static const struct pps_skin_step pps_skin_steps_on[] = {
	{ INT_MIN, 0, 6000000 },
	{ 100, 20, 6000000 },
	{ 150, 20, 6000000 },
	{ 350, 20, 5000000 },
	{ 370, 20, 3000000 },
	{ 390, 20, 2000000 },
	{ 410, 20, 1600000 },
	{ 500, 50, 0 },
};

static const struct pps_skin_step pps_skin_steps_off[] = {
	{ INT_MIN, 0, 6000000 },
	{ 100, 20, 6000000 },
	{ 340, 20, 5900000 },
	{ 360, 20, 4700000 },
	{ 390, 20, 3500000 },
	{ 420, 30, 2200000 },
	{ 435, 25, 1300000 },
	{ 500, 50, 0 },
};

struct pps_charger {
	struct device *dev;
	struct power_supply *source;
	struct power_supply *charger;
	struct power_supply *battery;
	struct power_supply *pump;
	struct iio_channel *vsys;
	struct iio_channel *vbus;
	struct thermal_zone_device *port;
	struct thermal_zone_device *skin;
	struct gpio_desc *vbus_short;
	struct drm_panel_follower panel_follower;
	struct notifier_block psy_nb;
	struct notifier_block pm_nb;
	struct delayed_work work;

	bool running;
	bool hiz;		/* the main charger is off */
	bool port_hot;
	bool port_fast;		/* it got hot quickly */
	bool shorted;		/* VBUS is connected to ground */
	int tport_old[PPS_TPORT_SAMPLES];
	unsigned int port_samples;
	bool blocked;		/* no fast charging until the next plug-in */
	int tries;
	unsigned long online;	/* when there was a source */
	unsigned long earliest;	/* next start */
	unsigned long started;
	unsigned long requested;
	int vbus_uv;		/* requested from the source */
	int ibus_ua;
	int ibus_max_ua;	/* what the source has, within our maximum */
	int limit_ua;		/* only goes down while charging */

	bool screen_on;
	bool skin_valid;
	int skin_step;
	unsigned long skin_next;	/* when to read the temperature again */

	int cable_noload_uv;	/* request minus VBUS without a load */
	int cable_samples;
	int cable_sum_mohm;
	int cable_mohm;		/* or 0 */
};

static int pps_get(struct power_supply *psy, enum power_supply_property psp,
		   int *val)
{
	union power_supply_propval prop = {};
	int ret;

	ret = power_supply_get_property(psy, psp, &prop);
	*val = prop.intval;

	return ret;
}

static int pps_set(struct power_supply *psy, enum power_supply_property psp,
		   int val)
{
	union power_supply_propval prop = { .intval = val };

	return power_supply_set_property(psy, psp, &prop);
}

/* The TCPM refuses requests while another message sequence is going on */
static int pps_request(struct pps_charger *pc, enum power_supply_property psp,
		       int val)
{
	int i, ret;

	for (i = 0; i < 10; i++) {
		ret = pps_set(pc->source, psp, val);
		if (ret != -EAGAIN)
			break;
		msleep(50);
	}
	if (!ret)
		pc->requested = jiffies;

	return ret;
}

/* The charge at which the user wants the charging to end, 100 for no limit */
static int pps_get_soc_limit(struct pps_charger *pc)
{
	int soc;

	if (pps_get(pc->battery, POWER_SUPPLY_PROP_CHARGE_CONTROL_END_THRESHOLD, &soc))
		return 100;

	return soc;
}

static int pps_get_zone_temp(struct thermal_zone_device **tz, const char *name,
			     int *temp)
{
	int ret, mdeg;

	if (IS_ERR_OR_NULL(*tz))
		*tz = thermal_zone_get_zone_by_name(name);
	if (IS_ERR(*tz))
		return PTR_ERR(*tz);

	ret = thermal_zone_get_temp(*tz, &mdeg);
	if (ret)
		return ret;
	*temp = mdeg / 100;

	return 0;
}

static int pps_get_port_temp(struct pps_charger *pc, int *temp)
{
	return pps_get_zone_temp(&pc->port, "usb-port-thermal", temp);
}

/* Highest input current for the skin temperature */
static int pps_charger_skin_limit(struct pps_charger *pc)
{
	const struct pps_skin_step *steps;
	int temp;

	steps = READ_ONCE(pc->screen_on) ? pps_skin_steps_on : pps_skin_steps_off;

	if (time_after_eq(jiffies, pc->skin_next)) {
		pc->skin_next = jiffies + msecs_to_jiffies(PPS_SKIN_MS);
		pc->skin_valid = !pps_get_zone_temp(&pc->skin, "skin-thermal", &temp);
		if (!pc->skin_valid)
			return PPS_IBUS_SAFE_UA;

		while (pc->skin_step < ARRAY_SIZE(pps_skin_steps_on) - 1 &&
		       temp >= steps[pc->skin_step + 1].temp)
			pc->skin_step++;
		while (pc->skin_step > 0 &&
		       temp < steps[pc->skin_step].temp - steps[pc->skin_step].hyst)
			pc->skin_step--;
	}
	if (!pc->skin_valid)
		return PPS_IBUS_SAFE_UA;

	/* The pump doubles the current */
	return steps[pc->skin_step].ibat_ua / 2;
}

/*
 * Look for a connector that is hot or gets hot quickly. It has to cool down
 * then, and there is no fast charging until the next plug-in.
 */
static void pps_charger_check_port(struct pps_charger *pc, int tport, bool online)
{
	int i, tbat, again, over = 0, rise;
	bool valid = tport >= PPS_TPORT_MIN;

	if (valid && !pps_get(pc->battery, POWER_SUPPLY_PROP_TEMP, &tbat))
		over = tport - tbat;

	if (pc->port_hot) {
		if ((!online && !pc->shorted) ||
		    (valid && tport < PPS_TPORT_MAX &&
		     (!pc->port_fast || over <= PPS_TPORT_FAST_COOL))) {
			dev_info(pc->dev, "USB connector is good again\n");
			pc->port_hot = false;
			pc->port_fast = false;
			pc->port_samples = 0;
		}
		return;
	}
	if (!online) {
		pc->port_samples = 0;
		return;
	}
	if (!valid)
		return;

	/* The oldest sample is at the index of the next one */
	i = pc->port_samples++ % PPS_TPORT_SAMPLES;
	rise = pc->port_samples > PPS_TPORT_SAMPLES ? tport - pc->tport_old[i] : 0;
	pc->tport_old[i] = tport;

	if (tport > PPS_TPORT_FAST_MIN && over > PPS_TPORT_FAST_OVER &&
	    rise > PPS_TPORT_FAST_RISE)
		pc->port_fast = true;
	else if (tport < PPS_TPORT_HOT)
		return;

	/* A single wrong reading is no reason */
	if (pps_get_port_temp(pc, &again) || abs(again - tport) > PPS_TPORT_NOISE) {
		pc->port_fast = false;
		return;
	}
	dev_warn(pc->dev, "USB connector %s (%d.%d degC), charging stopped\n",
		 pc->port_fast ? "gets hot" : "is hot", tport / 10, tport % 10);
	pc->port_hot = true;
	pc->blocked = true;
}

/*
 * Turning off the charger does not help against a current between the contacts
 * of the connector. Connect VBUS to ground, so that the source turns off.
 */
static void pps_charger_short_vbus(struct pps_charger *pc, bool on)
{
	if (!pc->vbus_short || pc->shorted == on)
		return;

	gpiod_set_value_cansleep(pc->vbus_short, on);
	pc->shorted = on;
}

static int pps_charger_isolate(struct pps_charger *pc)
{
	/* Set even if this fails: it has to be undone in any case */
	pc->hiz = true;

	return pps_set(pc->charger, POWER_SUPPLY_PROP_ONLINE, 0);
}

/*
 * Give the source back to the main charger, but not while VBUS is still above
 * 5 V or the connector is hot.
 */
static int pps_charger_release(struct pps_charger *pc)
{
	int ret, val;

	ret = pps_get(pc->source, POWER_SUPPLY_PROP_ONLINE, &val);
	if (ret)
		return ret;
	if (val > PPS_SOURCE_FIXED) {
		ret = pps_request(pc, POWER_SUPPLY_PROP_ONLINE, PPS_SOURCE_FIXED);
		if (ret)
			return ret;
	}

	if (!pc->hiz || pc->port_hot)
		return 0;

	ret = iio_read_channel_processed(pc->vbus, &val);
	if (ret < 0)
		return ret;
	if (val > PPS_VBUS_FIXED_MAX_UV)
		return -EBUSY;

	ret = pps_set(pc->charger, POWER_SUPPLY_PROP_ONLINE, 1);
	if (!ret)
		pc->hiz = false;

	return ret;
}

static void pps_charger_stop(struct pps_charger *pc)
{
	int i, ret;

	for (i = 0; i < 3; i++) {
		ret = pps_set(pc->pump, POWER_SUPPLY_PROP_STATUS,
			      POWER_SUPPLY_STATUS_NOT_CHARGING);
		if (!ret)
			break;
	}
	pc->running = false;

	/*
	 * A pump that does not answer stops once VBUS is below twice the
	 * battery voltage, or by its watchdog.
	 */
	if (ret) {
		dev_err(pc->dev, "cannot stop the pump: %d\n", ret);
		pc->blocked = true;
	}

	/* The work goes on with this if it takes longer */
	for (i = 0; i < 10; i++) {
		if (!pps_charger_release(pc))
			break;
		msleep(50);
	}
}

static int pps_charger_find_pump(struct power_supply *psy, void *data)
{
	struct pps_charger *pc = data;
	struct fwnode_handle *fwnode;
	bool found = false;
	int i;

	for (i = 0; psy->dev.parent && !found; i++) {
		fwnode = fwnode_find_reference(dev_fwnode(pc->dev),
					       "charge-pumps", i);
		if (IS_ERR(fwnode))
			break;
		found = fwnode == dev_fwnode(psy->dev.parent);
		fwnode_handle_put(fwnode);
	}
	if (!found)
		return false;

	/* This driver has to let go of the pump before that one is removed */
	if (device_link_add(pc->dev, psy->dev.parent, DL_FLAG_AUTOREMOVE_CONSUMER))
		pc->pump = power_supply_get_by_name(psy->desc->name);

	return true;
}

static bool pps_charger_can_start(struct pps_charger *pc, int tport, int *vbat)
{
	int type, soc, tbat, health;

	if (pc->blocked ||
	    pps_get(pc->source, POWER_SUPPLY_PROP_USB_TYPE, &type) ||
	    (type != POWER_SUPPLY_USB_TYPE_PD_PPS &&
	     type != POWER_SUPPLY_USB_TYPE_PD_PPS_SPR_AVS))
		return false;

	if (!pc->pump)
		power_supply_for_each_psy(pc, pps_charger_find_pump);
	if (!pc->pump)
		return false;

	if (pps_get(pc->battery, POWER_SUPPLY_PROP_CAPACITY, &soc) ||
	    pps_get(pc->battery, POWER_SUPPLY_PROP_TEMP, &tbat) ||
	    pps_get(pc->battery, POWER_SUPPLY_PROP_VOLTAGE_NOW, vbat) ||
	    pps_get(pc->source, POWER_SUPPLY_PROP_HEALTH, &health))
		return false;

	return pps_charger_skin_limit(pc) >= PPS_IBUS_START_UA &&
	       soc < min(PPS_SOC_MAX, pps_get_soc_limit(pc) - PPS_SOC_HYST) &&
	       health == POWER_SUPPLY_HEALTH_GOOD &&
	       *vbat >= PPS_VBAT_START_MIN_UV && *vbat <= PPS_VBAT_START_MAX_UV &&
	       tbat >= PPS_TBAT_MIN + PPS_TBAT_HYST &&
	       tbat <= PPS_TBAT_MAX - PPS_TBAT_HYST &&
	       tport >= PPS_TPORT_MIN && tport <= PPS_TPORT_COOL;
}

static int pps_charger_start(struct pps_charger *pc, int vbat)
{
	int ret, val, max_ua, vbus_max;

	/* The main charger never sees more than the 5 V it is set up for */
	ret = pps_charger_isolate(pc);
	if (ret)
		return ret;

	ret = pps_request(pc, POWER_SUPPLY_PROP_ONLINE, PPS_SOURCE_PPS);
	if (ret)
		return ret;

	/* 5 % more than twice the battery voltage to get the pump going */
	pc->vbus_uv = clamp(vbat / 100 * 210, PPS_VBUS_MIN_UV, PPS_VBUS_MAX_UV);
	pc->vbus_uv = rounddown(pc->vbus_uv, PPS_VBUS_STEP_UV);
	ret = pps_request(pc, POWER_SUPPLY_PROP_VOLTAGE_NOW, pc->vbus_uv);
	if (ret)
		return ret;

	ret = pps_get(pc->source, POWER_SUPPLY_PROP_VOLTAGE_MAX, &val) ?:
	      pps_get(pc->source, POWER_SUPPLY_PROP_CURRENT_MAX, &max_ua);
	if (ret)
		return ret;
	if (val < PPS_VBUS_MAX_UV || max_ua < PPS_IBUS_START_UA) {
		pc->blocked = true;
		return -ERANGE;
	}
	pc->ibus_max_ua = min(max_ua, PPS_IBUS_MAX_UA);
	pc->ibus_ua = PPS_IBUS_START_UA;
	ret = pps_request(pc, POWER_SUPPLY_PROP_CURRENT_NOW, pc->ibus_ua);
	if (ret)
		return ret;

	/* A long cable or a weak source can need a little more */
	vbus_max = min(2 * vbat + PPS_VBUS_DROP_MAX_UV, PPS_VBUS_MAX_UV);
	for (;;) {
		ret = pps_get(pc->pump, POWER_SUPPLY_PROP_HEALTH, &val);
		if (ret)
			return ret;
		if (val != POWER_SUPPLY_HEALTH_UNDERVOLTAGE)
			break;
		pc->vbus_uv += PPS_VBUS_STEP_UV;
		if (pc->vbus_uv > vbus_max)
			return -ERANGE;
		ret = pps_request(pc, POWER_SUPPLY_PROP_VOLTAGE_NOW, pc->vbus_uv);
		if (ret)
			return ret;
	}

	/* Both the source and this measurement can be some 100 mV off */
	ret = iio_read_channel_processed(pc->vbus, &val);
	if (ret < 0)
		return ret;
	pc->cable_noload_uv = pc->vbus_uv - val;
	pc->cable_samples = 0;
	pc->cable_sum_mohm = 0;
	pc->cable_mohm = 0;

	pc->limit_ua = pc->ibus_max_ua;
	pc->started = jiffies;
	pc->running = true;

	return pps_set(pc->pump, POWER_SUPPLY_PROP_STATUS,
		       POWER_SUPPLY_STATUS_CHARGING);
}

/* The limits of the original for this battery voltage and these temperatures */
static int pps_charger_limit(int vbat, int tbat, int tpump)
{
	const struct pps_step *step = tbat <= PPS_TBAT_COOL ? pps_steps_cool :
							     pps_steps;
	int i = 0;

	while (vbat >= step->vbat_uv)
		step++;
	while (tpump > pps_pump_steps[i].temp)
		i++;

	return min(step->ibus_ua, pps_pump_steps[i].ibus_ua);
}

/*
 * How much more VBUS drops below the requested voltage than without a load
 * shows the resistance of the cable, as long as the source does not limit the
 * current. Returns the highest input current for this cable.
 */
static int pps_charger_cable_limit(struct pps_charger *pc, int ibus)
{
	int i = 0, ret, vbus, drop;

	if (!pc->cable_mohm && ibus >= PPS_CABLE_IBUS_MIN_UA &&
	    ibus <= pc->ibus_ua - PPS_CABLE_IBUS_GAP_UA) {
		ret = iio_read_channel_processed(pc->vbus, &vbus);
		if (ret < 0)
			return PPS_IBUS_SAFE_UA;
		drop = pc->vbus_uv - vbus - pc->cable_noload_uv;
		pc->cable_sum_mohm += drop / (ibus / 1000);
		if (++pc->cable_samples == PPS_CABLE_SAMPLES) {
			pc->cable_mohm = pc->cable_sum_mohm / PPS_CABLE_SAMPLES;
			dev_info(pc->dev, "cable resistance %d mOhm\n", pc->cable_mohm);
			if (pc->cable_mohm < PPS_CABLE_MIN_MOHM) {
				/* Not known, and do not try again */
				pc->cable_mohm = -1;
			}
		}
	}
	if (pc->cable_mohm <= 0)
		return PPS_IBUS_SAFE_UA;

	while (pc->cable_mohm > pps_cable_steps[i].mohm)
		i++;

	return pps_cable_steps[i].ibus_ua;
}

/*
 * One round of the control loop. Returns why the fast charging has to end, or
 * NULL. pc->blocked is set for what does not get better with another start.
 */
static const char *pps_charger_regulate(struct pps_charger *pc, int tport)
{
	int online, status, health, vbat, ibat, tbat, vbus, ibus, tpump, vsys;
	enum power_supply_property psp = POWER_SUPPLY_PROP_VOLTAGE_NOW;
	int cv, vbus_max, ibus_max, source_health, soc, soc_limit, limit;

	if (pps_get(pc->source, POWER_SUPPLY_PROP_ONLINE, &online) ||
	    online != PPS_SOURCE_PPS)
		return "source gone";

	if (pps_get(pc->pump, POWER_SUPPLY_PROP_HEALTH, &health) ||
	    pps_get(pc->pump, POWER_SUPPLY_PROP_STATUS, &status) ||
	    pps_get(pc->pump, POWER_SUPPLY_PROP_VOLTAGE_NOW, &vbus) ||
	    pps_get(pc->pump, POWER_SUPPLY_PROP_CURRENT_NOW, &ibus) ||
	    pps_get(pc->pump, POWER_SUPPLY_PROP_TEMP, &tpump) ||
	    pps_get(pc->battery, POWER_SUPPLY_PROP_VOLTAGE_NOW, &vbat) ||
	    pps_get(pc->battery, POWER_SUPPLY_PROP_CURRENT_NOW, &ibat) ||
	    pps_get(pc->battery, POWER_SUPPLY_PROP_TEMP, &tbat) ||
	    pps_get(pc->battery, POWER_SUPPLY_PROP_CAPACITY, &soc) ||
	    pps_get(pc->source, POWER_SUPPLY_PROP_HEALTH, &source_health) ||
	    iio_read_channel_processed(pc->vsys, &vsys) < 0) {
		pc->blocked = true;
		return "measurement failed";
	}

	if (source_health != POWER_SUPPLY_HEALTH_GOOD) {
		pc->blocked = true;
		dev_warn(pc->dev, "source health %d\n", source_health);
		return "source fault";
	}

	/* A low VBUS turns the pump off, the status shows if it did */
	if (health != POWER_SUPPLY_HEALTH_GOOD &&
	    health != POWER_SUPPLY_HEALTH_UNDERVOLTAGE) {
		pc->blocked = true;
		dev_warn(pc->dev, "pump health %d\n", health);
		return "pump protection";
	}
	if (status != POWER_SUPPLY_STATUS_CHARGING)
		return "pump off";

	if (vbat > PPS_VBAT_FAULT_UV ||
	    vbus > PPS_VBUS_MAX_UV + 5 * PPS_VBUS_STEP_UV ||
	    vbus > 2 * vbat + PPS_VBUS_DROP_MAX_UV) {
		pc->blocked = true;
		return "voltage too high";
	}
	limit = max(pc->ibus_ua, PPS_IBUS_SAFE_UA) + PPS_IBUS_TOLERANCE_UA;
	if (ibus > limit || ibat > 2 * limit) {
		pc->blocked = true;
		return "current too high";
	}
	if (tbat <= PPS_TBAT_MIN || tbat >= PPS_TBAT_MAX)
		return "battery temperature";
	if (tport < PPS_TPORT_MIN || tport >= PPS_TPORT_MAX)
		return "connector temperature";
	if (tpump <= PPS_TPUMP_MIN || tpump >= PPS_TPUMP_MAX)
		return "pump temperature";
	if (time_after(jiffies, pc->started + msecs_to_jiffies(PPS_TIME_MAX_MS))) {
		pc->blocked = true;
		return "time is up";
	}

	soc_limit = pps_get_soc_limit(pc);
	if (soc_limit < 100 && soc >= soc_limit)
		return "charge limit reached";

	cv = tbat <= PPS_TBAT_COOL ? PPS_VBAT_CV_COOL_UV : PPS_VBAT_CV_UV;
	if (vbat > cv - PPS_VBAT_END_GAP_UV && ibat < PPS_IBAT_END_UA) {
		pc->blocked = true;
		return "done";
	}

	/*
	 * A lower current lets the battery voltage drop below its step again,
	 * so do not follow it back up.
	 */
	pc->limit_ua = min(pc->limit_ua, pps_charger_limit(vbat, tbat, tpump));
	limit = pps_charger_cable_limit(pc, ibus);
	if (!limit) {
		pc->blocked = true;
		return "cable is bad";
	}
	limit = min3(limit, pc->limit_ua, pps_charger_skin_limit(pc));
	if (!limit)
		return "phone is hot";
	/* Everything that allows more than this has to work */
	if (!pc->skin_valid || !pc->vbus_short)
		limit = min(limit, PPS_IBUS_SAFE_UA);
	/* No source has to be able to limit its current to less than 1 A */
	ibus_max = max(limit, PPS_IBUS_START_UA);

	vbus_max = min(2 * vbat + PPS_VBUS_DROP_MAX_UV - 5 * PPS_VBUS_STEP_UV,
		       PPS_VBUS_MAX_UV);

	if (pc->ibus_ua > ibus_max) {
		/* The source reacts to this faster than the steps below */
		pc->ibus_ua = ibus_max;
		psp = POWER_SUPPLY_PROP_CURRENT_NOW;
	} else if (vbat >= cv || ibus > limit || vsys >= PPS_VSYS_MAX_UV) {
		/*
		 * Below the lowest current limit only the voltage helps. A
		 * source that limits the current is far below what was asked
		 * for, so continue from the real voltage.
		 */
		if (ibus > limit && limit < ibus_max)
			pc->vbus_uv = min(pc->vbus_uv, rounddown(vbus, PPS_VBUS_STEP_UV));
		pc->vbus_uv = max(pc->vbus_uv - PPS_VBUS_STEP_UV, PPS_VBUS_MIN_UV);
	} else if (pc->ibus_ua < ibus_max) {
		pc->ibus_ua = min(pc->ibus_ua + PPS_IBUS_STEP_UA, ibus_max);
		psp = POWER_SUPPLY_PROP_CURRENT_NOW;
	} else if (vbat <= cv - PPS_VBAT_GAP_UV &&
		   ibus <= limit - PPS_IBUS_GAP_UA &&
		   vsys < PPS_VSYS_MAX_UV - PPS_VSYS_GAP_UV &&
		   pc->vbus_uv + PPS_VBUS_STEP_UV <= vbus_max) {
		pc->vbus_uv += PPS_VBUS_STEP_UV;
	} else if (time_before(jiffies, pc->requested +
					msecs_to_jiffies(PPS_KEEPALIVE_MS))) {
		return NULL;
	}

	if (pps_request(pc, psp, psp == POWER_SUPPLY_PROP_CURRENT_NOW ?
				 pc->ibus_ua : pc->vbus_uv))
		return "source does not answer";

	return NULL;
}

static void pps_charger_work(struct work_struct *work)
{
	struct pps_charger *pc = container_of(work, struct pps_charger, work.work);
	int ret, online, vbat, tport, delay = PPS_LOOP_MS;
	const char *reason;

	if (pps_get(pc->source, POWER_SUPPLY_PROP_ONLINE, &online))
		online = 0;

	/* A sensor that does not work counts as a temperature out of range */
	if (pps_get_port_temp(pc, &tport))
		tport = PPS_TPORT_MIN - 1;
	pps_charger_check_port(pc, tport, online);

	if (pc->running) {
		reason = pc->port_hot ? "connector is hot" :
					pps_charger_regulate(pc, tport);
		if (!reason) {
			pc->online = jiffies;
			goto out;
		}
		dev_info(pc->dev, "fast charging stopped: %s\n", reason);
		pps_charger_stop(pc);
		pc->earliest = jiffies + msecs_to_jiffies(PPS_PAUSE_MS);
		if (pps_get(pc->source, POWER_SUPPLY_PROP_ONLINE, &online))
			online = 0;
	}

	if (online || pc->shorted) {
		pc->online = jiffies;
	} else if (time_after(jiffies, pc->online +
				       msecs_to_jiffies(PPS_UNPLUG_MS))) {
		pc->blocked = false;
		pc->tries = 0;
		pc->earliest = jiffies;
	}

	if (pc->port_hot && !pc->hiz)
		pps_charger_isolate(pc);
	pps_charger_short_vbus(pc, pc->port_hot && (pc->shorted ||
						    tport < PPS_TPORT_VALID_MAX));

	if (pps_charger_release(pc)) {
		delay = PPS_RELEASE_MS;
		goto out;
	}
	if (pc->port_hot)
		goto out;
	if (!online) {
		if (!pc->blocked && !pc->tries)
			return;
		delay = PPS_UNPLUG_MS;
		goto out;
	}

	if (time_before(jiffies, pc->earliest))
		goto out;
	if (!pps_charger_can_start(pc, tport, &vbat)) {
		pc->earliest = jiffies + msecs_to_jiffies(PPS_IDLE_MS);
		goto out;
	}

	if (pc->tries >= PPS_TRIES) {
		pc->blocked = true;
		goto out;
	}
	pc->tries++;
	ret = pps_charger_start(pc, vbat);
	if (ret) {
		dev_info(pc->dev, "fast charging not started: %d\n", ret);
		pps_charger_stop(pc);
		pc->earliest = jiffies + msecs_to_jiffies(PPS_PAUSE_MS);
	} else {
		dev_info(pc->dev, "fast charging started\n");
	}

out:
	/* The requests above cause notifications: do not run early for them */
	mod_delayed_work(system_long_wq, &pc->work, msecs_to_jiffies(delay));
}

static int pps_charger_psy_notify(struct notifier_block *nb, unsigned long event,
				  void *data)
{
	struct pps_charger *pc = container_of(nb, struct pps_charger, psy_nb);

	/*
	 * With a source, a look every 500 ms is enough: against what is faster
	 * the pump protects itself. Without a pump this can be the one.
	 */
	if (event == PSY_EVENT_PROP_CHANGED && (data == pc->source || !pc->pump))
		queue_delayed_work(system_long_wq, &pc->work,
				   msecs_to_jiffies(PPS_LOOP_MS));

	return NOTIFY_OK;
}

static void pps_charger_quiesce(struct pps_charger *pc)
{
	disable_delayed_work_sync(&pc->work);
	if (pc->running)
		pps_charger_stop(pc);
}

/*
 * These are not the usual suspend callbacks because ending the PPS contract
 * needs the TCPM with its interrupts and threads.
 */
static int pps_charger_pm_notify(struct notifier_block *nb, unsigned long event,
				 void *data)
{
	struct pps_charger *pc = container_of(nb, struct pps_charger, pm_nb);

	switch (event) {
	case PM_HIBERNATION_PREPARE:
	case PM_SUSPEND_PREPARE:
		pps_charger_quiesce(pc);
		break;
	case PM_POST_HIBERNATION:
	case PM_POST_SUSPEND:
		pc->tries = 0;
		pc->earliest = jiffies;
		enable_delayed_work(&pc->work);
		mod_delayed_work(system_long_wq, &pc->work, 0);
		break;
	}

	return NOTIFY_OK;
}

static int pps_charger_panel_on(struct drm_panel_follower *follower)
{
	struct pps_charger *pc = container_of(follower, struct pps_charger,
					      panel_follower);

	WRITE_ONCE(pc->screen_on, true);
	return 0;
}

static int pps_charger_panel_off(struct drm_panel_follower *follower)
{
	struct pps_charger *pc = container_of(follower, struct pps_charger,
					      panel_follower);

	WRITE_ONCE(pc->screen_on, false);
	return 0;
}

static const struct drm_panel_follower_funcs pps_charger_panel_funcs = {
	.panel_prepared = pps_charger_panel_on,
	.panel_unpreparing = pps_charger_panel_off,
};

static struct power_supply *pps_charger_get_psy(struct device *dev,
						const char *property)
{
	struct power_supply *psy;

	psy = devm_power_supply_get_by_reference(dev, property);
	if (!psy)
		psy = ERR_PTR(-EPROBE_DEFER);
	if (IS_ERR(psy))
		dev_err_probe(dev, PTR_ERR(psy), "no %s\n", property);

	return psy;
}

static int pps_charger_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct pps_charger *pc;
	int ret;

	pc = devm_kzalloc(dev, sizeof(*pc), GFP_KERNEL);
	if (!pc)
		return -ENOMEM;

	pc->dev = dev;
	platform_set_drvdata(pdev, pc);
	INIT_DELAYED_WORK(&pc->work, pps_charger_work);

	pc->source = pps_charger_get_psy(dev, "usb-source");
	if (IS_ERR(pc->source))
		return PTR_ERR(pc->source);
	pc->charger = pps_charger_get_psy(dev, "main-charger");
	if (IS_ERR(pc->charger))
		return PTR_ERR(pc->charger);
	pc->battery = pps_charger_get_psy(dev, "fuel-gauge");
	if (IS_ERR(pc->battery))
		return PTR_ERR(pc->battery);

	pc->vsys = devm_iio_channel_get(dev, "vsys");
	if (IS_ERR(pc->vsys))
		return dev_err_probe(dev, PTR_ERR(pc->vsys), "no vsys\n");
	pc->vbus = devm_iio_channel_get(dev, "vbus");
	if (IS_ERR(pc->vbus))
		return dev_err_probe(dev, PTR_ERR(pc->vbus), "no vbus\n");

	pc->vbus_short = devm_gpiod_get_optional(dev, "vbus-short", GPIOD_OUT_LOW);
	if (IS_ERR(pc->vbus_short))
		return dev_err_probe(dev, PTR_ERR(pc->vbus_short), "no vbus-short\n");

	/* Without a panel, the stricter temperatures hold all the time */
	pc->screen_on = true;
	pc->skin_next = jiffies;
	if (drm_is_panel_follower(dev)) {
		pc->panel_follower.funcs = &pps_charger_panel_funcs;
		ret = devm_drm_panel_add_follower(dev, &pc->panel_follower);
		if (ret)
			return dev_err_probe(dev, ret, "no panel\n");
	}

	/* The main charger may have been left off */
	pc->hiz = true;
	pc->earliest = jiffies;

	pc->psy_nb.notifier_call = pps_charger_psy_notify;
	ret = power_supply_reg_notifier(&pc->psy_nb);
	if (ret)
		return ret;

	pc->pm_nb.notifier_call = pps_charger_pm_notify;
	ret = register_pm_notifier(&pc->pm_nb);
	if (ret) {
		power_supply_unreg_notifier(&pc->psy_nb);
		disable_delayed_work_sync(&pc->work);
		return ret;
	}

	mod_delayed_work(system_long_wq, &pc->work, 0);

	return 0;
}

static void pps_charger_remove(struct platform_device *pdev)
{
	struct pps_charger *pc = platform_get_drvdata(pdev);

	unregister_pm_notifier(&pc->pm_nb);
	power_supply_unreg_notifier(&pc->psy_nb);
	pps_charger_quiesce(pc);
	pps_charger_short_vbus(pc, false);
	pc->port_hot = false;
	pps_charger_release(pc);
	if (pc->pump)
		power_supply_put(pc->pump);
}

static void pps_charger_shutdown(struct platform_device *pdev)
{
	pps_charger_quiesce(platform_get_drvdata(pdev));
}

static const struct of_device_id pps_charger_of_match[] = {
	{ .compatible = "nothing,galaga-pps-charger" },
	{ }
};
MODULE_DEVICE_TABLE(of, pps_charger_of_match);

static struct platform_driver pps_charger_driver = {
	.driver = {
		.name = "pps-charger",
		.of_match_table = pps_charger_of_match,
	},
	.probe = pps_charger_probe,
	.remove = pps_charger_remove,
	.shutdown = pps_charger_shutdown,
};
module_platform_driver(pps_charger_driver);

MODULE_DESCRIPTION("USB PD PPS fast charging through a charge pump");
MODULE_LICENSE("GPL");
