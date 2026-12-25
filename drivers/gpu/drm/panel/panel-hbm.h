/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef PANEL_HBM_H
#define PANEL_HBM_H

#include <linux/device.h>
#include <linux/ktime.h>
#include <linux/mutex.h>
#include <linux/types.h>
#include <linux/workqueue.h>

struct backlight_device;
struct thermal_cooling_device;

struct panel_hbm {
	struct backlight_device *bl;
	struct thermal_cooling_device *cdev;
	struct delayed_work expire_work;
	struct device_attribute attr;
	struct mutex lock;	/* protects what follows */
	unsigned long cooling_state;
	unsigned int level;
	bool active;
	ktime_t since;		/* start or end of the last use */
	s64 left_ms;
};

int devm_panel_hbm_init(struct device *dev, struct panel_hbm *hbm,
			struct backlight_device *bl);
unsigned int panel_hbm_brightness(struct panel_hbm *hbm);

#endif
