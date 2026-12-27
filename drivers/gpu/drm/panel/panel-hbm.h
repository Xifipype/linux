/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef PANEL_HBM_H
#define PANEL_HBM_H

#include <linux/device.h>
#include <linux/ktime.h>
#include <linux/leds.h>
#include <linux/mutex.h>
#include <linux/types.h>
#include <linux/workqueue.h>

struct backlight_device;
struct drm_connector;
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

/**
 * struct panel_spot - light for an optical fingerprint sensor below the panel
 * @led: switches the spot
 * @off_work: turns the spot off if nobody else does
 * @connector: connector of the panel, set by the driver
 * @on: true from before the panel is told to turn the spot on until it has
 *	been told to turn it off or has no power any more
 * @set: turns the spot on or off, returns -EAGAIN if the panel does not run at
 *	the refresh rate that the spot needs
 */
struct panel_spot {
	struct led_classdev led;
	struct delayed_work off_work;
	struct drm_connector *connector;
	bool on;
	int (*set)(struct panel_spot *spot, bool on);
};

int devm_panel_spot_init(struct device *dev, struct panel_spot *spot);
int devm_panel_hbm_init(struct device *dev, struct panel_hbm *hbm,
			struct backlight_device *bl);
unsigned int panel_hbm_brightness(struct panel_hbm *hbm);

#endif
