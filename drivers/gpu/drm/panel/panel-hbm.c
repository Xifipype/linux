// SPDX-License-Identifier: GPL-2.0-only
/*
 * High brightness mode for the OLED panels of the Nothing CMF Phone 2 Pro
 *
 * Above their normal maximum the panels are readable in sunlight, but they
 * age and heat up quickly. User space asks for such a level with the
 * high_brightness attribute of the backlight. It is only used while the
 * backlight is at its maximum, for five minutes in half an hour at most, and
 * while the phone is cool. Without a thermal zone that watches the panel
 * there is no high brightness mode.
 *
 * All limits are the ones that Android uses on this phone.
 */

#include <linux/backlight.h>
#include <linux/cleanup.h>
#include <linux/device.h>
#include <linux/devm-helpers.h>
#include <linux/export.h>
#include <linux/kstrtox.h>
#include <linux/list.h>
#include <linux/minmax.h>
#include <linux/module.h>
#include <linux/sysfs.h>
#include <linux/thermal.h>

#include "panel-hbm.h"

#define PANEL_HBM_MAX_LEVEL	4094
#define PANEL_HBM_TIME_MS	(300 * MSEC_PER_SEC)
/* No window of 1800 s has more than the time above in it */
#define PANEL_HBM_REST_MS	(1500 * MSEC_PER_SEC)

/* Highest level for each state of the cooling device */
static const u16 panel_hbm_limits[] = {
	PANEL_HBM_MAX_LEVEL, 3797, 3545, 3350, 2881, 2745, 2603, 2453, 2299,
	2125, 1931
};

/* Returns the level for the panel, called for each update of the backlight */
unsigned int panel_hbm_brightness(struct panel_hbm *hbm)
{
	unsigned int level = backlight_get_brightness(hbm->bl);
	ktime_t now = ktime_get_boottime();
	s64 elapsed;
	bool active;

	guard(mutex)(&hbm->lock);

	elapsed = ktime_ms_delta(now, hbm->since);
	if (hbm->active)
		hbm->left_ms -= elapsed;
	else if (elapsed >= PANEL_HBM_REST_MS)
		hbm->left_ms = PANEL_HBM_TIME_MS;

	active = level == hbm->bl->props.max_brightness && hbm->level > level &&
		 hbm->left_ms > 0;
	if (active || hbm->active)
		hbm->since = now;
	hbm->active = active;

	if (active) {
		level = hbm->level;
		mod_delayed_work(system_percpu_wq, &hbm->expire_work,
				 msecs_to_jiffies(hbm->left_ms));
	}

	return min(level, panel_hbm_limits[hbm->cooling_state]);
}
EXPORT_SYMBOL_GPL(panel_hbm_brightness);

static void panel_hbm_expire(struct work_struct *work)
{
	struct panel_hbm *hbm = container_of(work, struct panel_hbm,
					     expire_work.work);

	backlight_update_status(hbm->bl);
}

static ssize_t high_brightness_show(struct device *dev,
				    struct device_attribute *attr, char *buf)
{
	struct panel_hbm *hbm = container_of(attr, struct panel_hbm, attr);

	return sysfs_emit(buf, "%u\n", hbm->level);
}

static bool panel_hbm_is_watched(struct panel_hbm *hbm)
{
	if (IS_ERR(hbm->cdev))
		return false;

	guard(mutex)(&hbm->cdev->lock);
	return !list_empty(&hbm->cdev->thermal_instances);
}

static ssize_t high_brightness_store(struct device *dev,
				     struct device_attribute *attr,
				     const char *buf, size_t count)
{
	struct panel_hbm *hbm = container_of(attr, struct panel_hbm, attr);
	unsigned int level;
	int ret;

	ret = kstrtouint(buf, 0, &level);
	if (ret)
		return ret;
	if (level > PANEL_HBM_MAX_LEVEL)
		return -EINVAL;
	if (level && !panel_hbm_is_watched(hbm))
		return -ENODEV;

	scoped_guard(mutex, &hbm->lock)
		hbm->level = level;

	ret = backlight_update_status(hbm->bl);

	return ret ?: count;
}

static int panel_hbm_get_max_state(struct thermal_cooling_device *cdev,
				   unsigned long *state)
{
	*state = ARRAY_SIZE(panel_hbm_limits) - 1;

	return 0;
}

static int panel_hbm_get_cur_state(struct thermal_cooling_device *cdev,
				   unsigned long *state)
{
	struct panel_hbm *hbm = cdev->devdata;

	*state = hbm->cooling_state;

	return 0;
}

static int panel_hbm_set_cur_state(struct thermal_cooling_device *cdev,
				   unsigned long state)
{
	struct panel_hbm *hbm = cdev->devdata;

	if (state >= ARRAY_SIZE(panel_hbm_limits))
		return -EINVAL;

	scoped_guard(mutex, &hbm->lock)
		hbm->cooling_state = state;

	return backlight_update_status(hbm->bl);
}

static const struct thermal_cooling_device_ops panel_hbm_cooling_ops = {
	.get_max_state = panel_hbm_get_max_state,
	.get_cur_state = panel_hbm_get_cur_state,
	.set_cur_state = panel_hbm_set_cur_state,
};

int devm_panel_hbm_init(struct device *dev, struct panel_hbm *hbm,
			struct backlight_device *bl)
{
	int ret;

	hbm->bl = bl;
	hbm->since = ktime_get_boottime();
	hbm->left_ms = PANEL_HBM_TIME_MS;
	ret = devm_mutex_init(dev, &hbm->lock);
	if (ret)
		return ret;

	ret = devm_delayed_work_autocancel(dev, &hbm->expire_work,
					   panel_hbm_expire);
	if (ret)
		return ret;

	/* Without it only the high brightness mode is missing */
	hbm->cdev = devm_thermal_of_cooling_device_register(dev, 0, "panel", hbm,
							    &panel_hbm_cooling_ops);
	if (IS_ERR(hbm->cdev) && PTR_ERR(hbm->cdev) != -ENODEV)
		return PTR_ERR(hbm->cdev);

	/* Goes away together with the backlight */
	sysfs_attr_init(&hbm->attr.attr);
	hbm->attr.attr.name = "high_brightness";
	hbm->attr.attr.mode = 0644;
	hbm->attr.show = high_brightness_show;
	hbm->attr.store = high_brightness_store;

	return device_create_file(&bl->dev, &hbm->attr);
}
EXPORT_SYMBOL_GPL(devm_panel_hbm_init);

MODULE_DESCRIPTION("High brightness mode for OLED panels");
MODULE_LICENSE("GPL");
