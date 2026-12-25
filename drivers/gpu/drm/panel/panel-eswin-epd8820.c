// SPDX-License-Identifier: GPL-2.0-only
/*
 * EPD8820 AMOLED panel with BOE glass, one of the panels of the Nothing CMF
 * Phone 2 Pro, 1080x2392 with DSC in video mode
 *
 * Command sequences and timings from Nothing's panel-epd8820-boe driver.
 */

#include <linux/backlight.h>
#include <linux/cleanup.h>
#include <linux/delay.h>
#include <linux/gpio/consumer.h>
#include <linux/mod_devicetable.h>
#include <linux/module.h>
#include <linux/mutex.h>

#include <drm/display/drm_dsc.h>
#include <drm/display/drm_dsc_helper.h>
#include <drm/drm_connector.h>
#include <drm/drm_crtc.h>
#include <drm/drm_mipi_dsi.h>
#include <drm/drm_modes.h>
#include <drm/drm_panel.h>

#include <video/mipi_display.h>

#include "panel-hbm.h"

/*
 * 750 nits. The panel takes levels up to 4095, but the ones above this are
 * meant for a short time in sunlight, and the last one for small highlights.
 */
#define EPD8820_MAX_BRIGHTNESS	3442
#define EPD8820_MIN_IDLE_BRIGHTNESS 1397

#define EPD8820_RATE		0x86
#define EPD8820_POWER_MODE	0x90
#define EPD8820_PPS		0xa3
#define EPD8820_SPOT		0xae	/* light for the fingerprint sensor */

struct epd8820 {
	struct drm_panel panel;
	struct mipi_dsi_device *dsi;
	struct drm_dsc_config dsc;
	struct panel_hbm hbm;
	struct panel_spot spot;
	struct drm_connector *connector;
	struct gpio_desc *reset_gpio;
	struct gpio_desc *vddi_gpio;
	struct gpio_desc *dvdd_gpio;
	struct gpio_desc *vci_gpio;
	const struct epd8820_mode *mode;	/* the one that is running */
	struct mutex lock;	/* protects the state against updates while it runs */
	bool enabled;
	bool powered;
	bool low_power;
};

struct epd8820_mode {
	struct drm_display_mode mode;
	u8 rate;
	bool low_power;
};

#define EPD8820_MODE(clk, hss, hse, ht, vss, vse, vt, rate_code, lp) {	\
	.mode = {							\
		.clock = (clk),						\
		.hdisplay = 1080,					\
		.hsync_start = (hss),					\
		.hsync_end = (hse),					\
		.htotal = (ht),						\
		.vdisplay = 2392,					\
		.vsync_start = (vss),					\
		.vsync_end = (vse),					\
		.vtotal = (vt),						\
		.width_mm = 70,						\
		.height_mm = 157,					\
		.type = DRM_MODE_TYPE_DRIVER,				\
	},								\
	.rate = (rate_code),						\
	.low_power = (lp),						\
}

/*
 * 120, 90 and 60 Hz, the first mode is the preferred one. The 30 Hz mode is
 * the one for an always-on display: 60 nits at most.
 */
#define EPD8820_120HZ		0
#define EPD8820_60HZ		2

static const struct epd8820_mode epd8820_modes[] = {
	EPD8820_MODE(367718, 1188, 1192, 1216, 2464, 2465, 2520, 0x10, false),
	EPD8820_MODE(367718, 1188, 1192, 1216, 3304, 3305, 3360, 0x11, false),
	EPD8820_MODE(367718, 1188, 1192, 1216, 4984, 4985, 5040, 0x12, false),
	EPD8820_MODE(221054, 2700, 2704, 2924, 2464, 2465, 2520, 0x10, true),
};

static inline struct epd8820 *to_epd8820(struct drm_panel *panel)
{
	return container_of(panel, struct epd8820, panel);
}

static const struct epd8820_mode *
epd8820_find_mode(const struct drm_display_mode *mode)
{
	unsigned int i;

	for (i = 0; i < ARRAY_SIZE(epd8820_modes); i++)
		if (drm_mode_match(mode, &epd8820_modes[i].mode,
				   DRM_MODE_MATCH_TIMINGS))
			return &epd8820_modes[i];

	return &epd8820_modes[0];
}

static const struct epd8820_mode *epd8820_current_mode(struct epd8820 *ctx)
{
	struct drm_connector_state *state;

	state = ctx->connector ? ctx->connector->state : NULL;
	if (state && state->crtc)
		return epd8820_find_mode(&state->crtc->state->mode);

	return &epd8820_modes[0];
}

static void epd8820_power_off(struct epd8820 *ctx)
{
	gpiod_set_value_cansleep(ctx->reset_gpio, 1);
	usleep_range(1000, 2000);
	gpiod_set_value_cansleep(ctx->dvdd_gpio, 0);
	usleep_range(1000, 2000);
	gpiod_set_value_cansleep(ctx->vci_gpio, 0);
	usleep_range(1000, 2000);
	gpiod_set_value_cansleep(ctx->vddi_gpio, 0);
	ctx->powered = false;
	ctx->low_power = false;
	ctx->spot.on = false;
}

static void epd8820_power_on(struct epd8820 *ctx,
			     struct mipi_dsi_multi_context *dsi_ctx)
{
	gpiod_set_value_cansleep(ctx->vddi_gpio, 1);
	usleep_range(1000, 2000);
	gpiod_set_value_cansleep(ctx->vci_gpio, 1);
	usleep_range(1000, 2000);
	gpiod_set_value_cansleep(ctx->dvdd_gpio, 1);
	usleep_range(1000, 2000);

	/* Bring the lanes to LP-11 before the panel leaves reset */
	mipi_dsi_dcs_nop_multi(dsi_ctx);

	gpiod_set_value_cansleep(ctx->reset_gpio, 0);
	usleep_range(5000, 6000);
	gpiod_set_value_cansleep(ctx->reset_gpio, 1);
	usleep_range(50, 100);
	gpiod_set_value_cansleep(ctx->reset_gpio, 0);
	usleep_range(6000, 7000);
	ctx->powered = true;
}

/* The low power mode has a brightness of its own: 5, 30 and 60 nits */
static void epd8820_write_brightness(struct epd8820 *ctx,
				     struct mipi_dsi_multi_context *dsi_ctx)
{
	static const u16 low_power_brightness[] = { 0x003, 0xb2e, 0xfff };
	u16 level = panel_hbm_brightness(&ctx->hbm);

	if (ctx->low_power) {
		if (level)
			level = low_power_brightness[(level >= 280) + (level >= 780)];
		mipi_dsi_dcs_write_var_seq_multi(dsi_ctx,
						 MIPI_DCS_SET_DISPLAY_BRIGHTNESS,
						 0x00, 0x00, level >> 8, level & 0xff);
	} else {
		mipi_dsi_dcs_write_var_seq_multi(dsi_ctx,
						 MIPI_DCS_SET_DISPLAY_BRIGHTNESS,
						 level >> 8, level & 0xff);
	}
}

static void epd8820_set_low_power(struct epd8820 *ctx,
				  struct mipi_dsi_multi_context *dsi_ctx, bool on)
{
	if (on == ctx->low_power)
		return;

	mipi_dsi_dcs_write_var_seq_multi(dsi_ctx, EPD8820_POWER_MODE,
					 on ? 0x41 : 0x40);
	if (!dsi_ctx->accum_err)
		ctx->low_power = on;
}

/* The panel draws the spot at 120 Hz only, the first parameter turns it on */
static int epd8820_set_spot(struct epd8820 *ctx, bool on)
{
	const struct epd8820_mode *mode = &epd8820_modes[EPD8820_120HZ];
	struct mipi_dsi_multi_context dsi_ctx = { .dsi = ctx->dsi };

	/* It goes off together with the panel */
	if (!ctx->enabled)
		return on ? -ENODEV : 0;
	if (on == ctx->spot.on)
		return 0;
	if (on && ctx->mode != mode)
		return -EAGAIN;

	if (on)
		ctx->spot.on = true;
	mipi_dsi_dcs_write_var_seq_multi(&dsi_ctx, EPD8820_RATE, mode->rate);
	mipi_dsi_dcs_write_var_seq_multi(&dsi_ctx, EPD8820_SPOT, on ? 0x82 : 0x02,
					 0x1c, 0xa0, 0x08, 0x00, 0x80, 0x08, 0x00);
	if (!on && !dsi_ctx.accum_err)
		ctx->spot.on = false;

	return dsi_ctx.accum_err;
}

static int epd8820_spot_set(struct panel_spot *spot, bool on)
{
	struct epd8820 *ctx = container_of(spot, struct epd8820, spot);

	guard(mutex)(&ctx->lock);
	return epd8820_set_spot(ctx, on);
}

static void epd8820_write_pps(struct epd8820 *ctx,
			      struct mipi_dsi_multi_context *dsi_ctx)
{
	struct {
		u8 cmd;
		struct drm_dsc_picture_parameter_set pps;
	} __packed buf = { .cmd = EPD8820_PPS };

	drm_dsc_pps_payload_pack(&buf.pps, &ctx->dsc);
	/* The last four bytes are reserved, the panel does not take them */
	mipi_dsi_dcs_write_buffer_multi(dsi_ctx, &buf, sizeof(buf) - 4);
}

/* Register 0xb0 selects the offset of the first parameter that follows */
static void epd8820_write_analog(struct mipi_dsi_multi_context *dsi_ctx)
{
	mipi_dsi_generic_write_seq_multi(dsi_ctx, 0xf0, 0x5a, 0x5a);
	mipi_dsi_generic_write_seq_multi(dsi_ctx, 0xc9, 0x1f);
	mipi_dsi_generic_write_seq_multi(dsi_ctx, 0xb3, 0x12, 0x00, 0x00, 0x11,
					 0x00, 0x9f, 0x00, 0x31, 0x08, 0xc6,
					 0x03, 0x1a, 0x00, 0x5a, 0x00, 0x9f,
					 0x00, 0x04, 0x02, 0x00, 0x7d, 0x0f,
					 0x12, 0x14, 0x00, 0x00, 0x02, 0xac);
	mipi_dsi_generic_write_seq_multi(dsi_ctx, 0xbf, 0x21, 0x00, 0xfb, 0x5a,
					 0xa0, 0x06, 0x17);
	mipi_dsi_generic_write_seq_multi(dsi_ctx, 0xe2, 0xea);
	mipi_dsi_generic_write_seq_multi(dsi_ctx, 0xb0, 0xc4);
	mipi_dsi_generic_write_seq_multi(dsi_ctx, 0xcd, 0x04);
	mipi_dsi_generic_write_seq_multi(dsi_ctx, 0xb0, 0x05);
	mipi_dsi_generic_write_seq_multi(dsi_ctx, 0xb2, 0x98);
	mipi_dsi_generic_write_seq_multi(dsi_ctx, 0xb0, 0x21);
	mipi_dsi_generic_write_seq_multi(dsi_ctx, 0xdd, 0x39);
	mipi_dsi_generic_write_seq_multi(dsi_ctx, 0xb0, 0xcb);
	mipi_dsi_generic_write_seq_multi(dsi_ctx, 0xb8, 0x03);
	mipi_dsi_generic_write_seq_multi(dsi_ctx, 0xb0, 0x00);
	mipi_dsi_generic_write_seq_multi(dsi_ctx, 0xca, 0x0d);
	mipi_dsi_generic_write_seq_multi(dsi_ctx, 0xb0, 0x01);
	mipi_dsi_generic_write_seq_multi(dsi_ctx, 0xca, 0x00, 0xff, 0x00, 0xff);
	mipi_dsi_generic_write_seq_multi(dsi_ctx, 0xb0, 0xfb);
	mipi_dsi_generic_write_seq_multi(dsi_ctx, 0xca, 0x1f, 0xfa, 0x81, 0x00,
					 0x01);
	mipi_dsi_generic_write_seq_multi(dsi_ctx, 0xb0, 0xa9);
	mipi_dsi_generic_write_seq_multi(dsi_ctx, 0xca, 0x0c, 0x82, 0x8a, 0x32,
					 0x05, 0x10, 0x57, 0x85, 0xdc, 0x69,
					 0x37, 0x4e);
	mipi_dsi_generic_write_seq_multi(dsi_ctx, 0xb0, 0xb5);
	mipi_dsi_generic_write_seq_multi(dsi_ctx, 0xca, 0x00, 0x10, 0x01, 0xc0,
					 0x0e, 0x00, 0xc0, 0x07, 0x00, 0x3c,
					 0x02, 0x00, 0x14);
	mipi_dsi_generic_write_seq_multi(dsi_ctx, 0xb0, 0xc2);
	mipi_dsi_generic_write_seq_multi(dsi_ctx, 0xca, 0xff, 0xf7, 0xfe, 0x3f,
					 0xf1, 0xff, 0x4f, 0xf9, 0xff, 0xcb,
					 0xfe, 0x1f, 0xec);
	mipi_dsi_generic_write_seq_multi(dsi_ctx, 0xb0, 0xcf);
	mipi_dsi_generic_write_seq_multi(dsi_ctx, 0xca, 0x00, 0x03, 0x1d, 0x4b,
					 0x06, 0x40, 0x70, 0x87, 0xd0, 0x96,
					 0x0a, 0x8c);
	mipi_dsi_generic_write_seq_multi(dsi_ctx, 0xb0, 0xdb);
	mipi_dsi_generic_write_seq_multi(dsi_ctx, 0xca, 0x20, 0x20, 0x20, 0x20,
					 0x20, 0x20, 0x20, 0x20);
	mipi_dsi_generic_write_seq_multi(dsi_ctx, 0xb0, 0xe3);
	mipi_dsi_generic_write_seq_multi(dsi_ctx, 0xca, 0x20, 0x20, 0x20, 0x20,
					 0x20, 0x20, 0x20, 0x20);
	mipi_dsi_generic_write_seq_multi(dsi_ctx, 0xb0, 0xeb);
	mipi_dsi_generic_write_seq_multi(dsi_ctx, 0xca, 0x00, 0x20, 0x20, 0x00,
					 0x06, 0x10, 0x02, 0x14);
	mipi_dsi_generic_write_seq_multi(dsi_ctx, 0xb0, 0xf3);
	mipi_dsi_generic_write_seq_multi(dsi_ctx, 0xca, 0x0a, 0x20, 0x1c, 0xfa,
					 0x06, 0x00, 0x00, 0x00);
}

static int epd8820_prepare(struct drm_panel *panel)
{
	struct epd8820 *ctx = to_epd8820(panel);
	struct mipi_dsi_multi_context dsi_ctx = { .dsi = ctx->dsi };
	const struct epd8820_mode *mode = epd8820_current_mode(ctx);
	u8 rate = mode->rate;
	bool lit = ctx->powered;

	if (lit) {
		/* Still set up by the bootloader */
		mipi_dsi_dcs_write_var_seq_multi(&dsi_ctx, EPD8820_RATE, rate);
	} else {
		epd8820_power_on(ctx, &dsi_ctx);
		mipi_dsi_dcs_write_seq_multi(&dsi_ctx, EPD8820_POWER_MODE, 0x40);
		mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x03, 0x11);
		epd8820_write_pps(ctx, &dsi_ctx);
		mipi_dsi_dcs_set_column_address_multi(&dsi_ctx, 0, 1080 - 1);
		mipi_dsi_dcs_set_page_address_multi(&dsi_ctx, 0, 2392 - 1);
		mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x43, 0x02, 0x01);
		mipi_dsi_dcs_set_tear_scanline_multi(&dsi_ctx, 2392);
		mipi_dsi_dcs_write_var_seq_multi(&dsi_ctx, EPD8820_RATE, rate);
		mipi_dsi_dcs_set_tear_on_multi(&dsi_ctx,
					       MIPI_DSI_DCS_TEAR_MODE_VBLANK);
		mipi_dsi_dcs_write_seq_multi(&dsi_ctx,
					     MIPI_DCS_WRITE_CONTROL_DISPLAY, 0x20);
	}

	mipi_dsi_dcs_exit_sleep_mode_multi(&dsi_ctx);
	mipi_dsi_msleep(&dsi_ctx, 120);

	if (!lit)
		epd8820_write_analog(&dsi_ctx);

	mipi_dsi_dcs_set_display_on_multi(&dsi_ctx);
	mipi_dsi_usleep_range(&dsi_ctx, 10000, 11000);
	epd8820_set_low_power(ctx, &dsi_ctx, mode->low_power);
	ctx->mode = mode;

	/* Rather keep the bootloader's setup than have no picture at all */
	if (dsi_ctx.accum_err && !lit)
		epd8820_power_off(ctx);

	return dsi_ctx.accum_err;
}

static int epd8820_enable(struct drm_panel *panel)
{
	struct epd8820 *ctx = to_epd8820(panel);

	guard(mutex)(&ctx->lock);
	ctx->enabled = true;

	return 0;
}

static int epd8820_disable(struct drm_panel *panel)
{
	struct epd8820 *ctx = to_epd8820(panel);

	guard(mutex)(&ctx->lock);
	ctx->enabled = false;

	return 0;
}

static int epd8820_unprepare(struct drm_panel *panel)
{
	struct epd8820 *ctx = to_epd8820(panel);
	struct mipi_dsi_multi_context dsi_ctx = { .dsi = ctx->dsi };

	mipi_dsi_dcs_set_display_off_multi(&dsi_ctx);
	mipi_dsi_msleep(&dsi_ctx, 20);
	mipi_dsi_dcs_enter_sleep_mode_multi(&dsi_ctx);
	mipi_dsi_msleep(&dsi_ctx, 80);

	epd8820_power_off(ctx);

	return 0;
}

static int epd8820_get_modes(struct drm_panel *panel,
			     struct drm_connector *connector)
{
	struct epd8820 *ctx = to_epd8820(panel);
	unsigned int i;

	for (i = 0; i < ARRAY_SIZE(epd8820_modes); i++) {
		struct drm_display_mode *mode;

		mode = drm_mode_duplicate(connector->dev, &epd8820_modes[i].mode);
		if (!mode)
			return -ENOMEM;

		if (!i)
			mode->type |= DRM_MODE_TYPE_PREFERRED;
		drm_mode_set_name(mode);
		drm_mode_probed_add(connector, mode);
	}

	connector->display_info.bpc = 10;
	connector->display_info.width_mm = epd8820_modes[0].mode.width_mm;
	connector->display_info.height_mm = epd8820_modes[0].mode.height_mm;
	ctx->connector = connector;
	ctx->spot.connector = connector;

	return ARRAY_SIZE(epd8820_modes);
}

static int epd8820_set_mode(struct drm_panel *panel,
			    const struct drm_display_mode *mode)
{
	struct epd8820 *ctx = to_epd8820(panel);
	struct mipi_dsi_multi_context dsi_ctx = { .dsi = ctx->dsi };
	const struct epd8820_mode *new = epd8820_find_mode(mode);
	bool low_power;

	guard(mutex)(&ctx->lock);
	if (!ctx->enabled)
		return -EINVAL;

	/* It is only lit at 120 Hz */
	dsi_ctx.accum_err = epd8820_set_spot(ctx, false);

	low_power = ctx->low_power;
	epd8820_set_low_power(ctx, &dsi_ctx, new->low_power);
	if (low_power != new->low_power)
		epd8820_write_brightness(ctx, &dsi_ctx);
	if (!new->low_power)
		mipi_dsi_dcs_write_var_seq_multi(&dsi_ctx, EPD8820_RATE,
						 new->rate);
	if (!dsi_ctx.accum_err)
		ctx->mode = new;

	return dsi_ctx.accum_err;
}

static const struct drm_display_mode *
epd8820_get_idle_mode(struct drm_panel *panel)
{
	/* A dark picture changes visibly with the refresh rate */
	if (to_epd8820(panel)->spot.on ||
	    backlight_get_brightness(panel->backlight) < EPD8820_MIN_IDLE_BRIGHTNESS)
		return NULL;

	return &epd8820_modes[EPD8820_60HZ].mode;
}

static int epd8820_check(struct drm_panel *panel)
{
	struct epd8820 *ctx = to_epd8820(panel);
	u8 val;
	int ret;

	guard(mutex)(&ctx->lock);
	if (!ctx->enabled)
		return 1;

	ret = mipi_dsi_dcs_get_power_mode(ctx->dsi, &val);
	if (ret)
		return ret;

	/* Booster and display on, out of sleep, normal mode */
	return val == 0x9c ? 0 : -EIO;
}

static const struct drm_panel_funcs epd8820_panel_funcs = {
	.prepare = epd8820_prepare,
	.enable = epd8820_enable,
	.disable = epd8820_disable,
	.unprepare = epd8820_unprepare,
	.get_modes = epd8820_get_modes,
	.set_mode = epd8820_set_mode,
	.get_idle_mode = epd8820_get_idle_mode,
	.check = epd8820_check,
};

static int epd8820_bl_update_status(struct backlight_device *bl)
{
	struct epd8820 *ctx = bl_get_data(bl);
	struct mipi_dsi_multi_context dsi_ctx = { .dsi = ctx->dsi };

	guard(mutex)(&ctx->lock);
	if (ctx->enabled)
		epd8820_write_brightness(ctx, &dsi_ctx);

	return dsi_ctx.accum_err;
}

static const struct backlight_ops epd8820_bl_ops = {
	.update_status = epd8820_bl_update_status,
};

static int epd8820_init_dsc(struct drm_dsc_config *dsc)
{
	int ret;

	dsc->dsc_version_major = 1;
	dsc->dsc_version_minor = 2;
	dsc->line_buf_depth = 11;
	dsc->bits_per_component = 10;
	dsc->convert_rgb = true;
	dsc->slice_count = 2;
	dsc->slice_width = 540;
	dsc->slice_height = 13;
	dsc->pic_width = 1080;
	dsc->pic_height = 2392;
	dsc->bits_per_pixel = 8 << 4;
	dsc->block_pred_enable = true;

	drm_dsc_set_const_params(dsc);
	drm_dsc_set_rc_buf_thresh(dsc);
	ret = drm_dsc_setup_rc_params(dsc, DRM_DSC_1_2_444);
	if (ret)
		return ret;

	dsc->initial_scale_value = drm_dsc_initial_scale_value(dsc);

	return drm_dsc_compute_rc_parameters(dsc);
}

static int epd8820_probe(struct mipi_dsi_device *dsi)
{
	static const struct backlight_properties props = {
		.type = BACKLIGHT_RAW,
		.max_brightness = EPD8820_MAX_BRIGHTNESS,
		.brightness = 1023,
		/* Close to a gamma of 2.2: 1471 is 111 nits */
		.scale = BACKLIGHT_SCALE_NON_LINEAR,
	};
	struct device *dev = &dsi->dev;
	struct epd8820 *ctx;
	int ret;

	ctx = devm_drm_panel_alloc(dev, struct epd8820, panel,
				   &epd8820_panel_funcs,
				   DRM_MODE_CONNECTOR_DSI);
	if (IS_ERR(ctx))
		return PTR_ERR(ctx);

	ctx->dsi = dsi;
	mutex_init(&ctx->lock);

	/* The bootloader shows its logo, so the panel is already running */
	ctx->powered = true;

	ctx->reset_gpio = devm_gpiod_get(dev, "reset", GPIOD_OUT_LOW);
	if (IS_ERR(ctx->reset_gpio))
		return dev_err_probe(dev, PTR_ERR(ctx->reset_gpio),
				     "Failed to get reset GPIO\n");

	ctx->vddi_gpio = devm_gpiod_get(dev, "vddi-en", GPIOD_OUT_HIGH);
	if (IS_ERR(ctx->vddi_gpio))
		return dev_err_probe(dev, PTR_ERR(ctx->vddi_gpio),
				     "Failed to get vddi-en GPIO\n");

	ctx->dvdd_gpio = devm_gpiod_get(dev, "dvdd-en", GPIOD_OUT_HIGH);
	if (IS_ERR(ctx->dvdd_gpio))
		return dev_err_probe(dev, PTR_ERR(ctx->dvdd_gpio),
				     "Failed to get dvdd-en GPIO\n");

	ctx->vci_gpio = devm_gpiod_get(dev, "vci-en", GPIOD_OUT_HIGH);
	if (IS_ERR(ctx->vci_gpio))
		return dev_err_probe(dev, PTR_ERR(ctx->vci_gpio),
				     "Failed to get vci-en GPIO\n");

	ret = epd8820_init_dsc(&ctx->dsc);
	if (ret)
		return dev_err_probe(dev, ret, "Failed to set up DSC\n");

	ctx->panel.backlight = devm_backlight_device_register(dev, dev_name(dev),
							      dev, ctx,
							      &epd8820_bl_ops,
							      &props);
	if (IS_ERR(ctx->panel.backlight))
		return dev_err_probe(dev, PTR_ERR(ctx->panel.backlight),
				     "Failed to register backlight\n");

	ret = devm_panel_hbm_init(dev, &ctx->hbm, ctx->panel.backlight);
	if (ret)
		return dev_err_probe(dev, ret,
				     "Failed to set up the high brightness mode\n");

	ctx->spot.set = epd8820_spot_set;
	ret = devm_panel_spot_init(dev, &ctx->spot);
	if (ret)
		return dev_err_probe(dev, ret,
				     "Failed to register the fingerprint light\n");

	dsi->lanes = 4;
	dsi->format = MIPI_DSI_FMT_RGB888;
	dsi->mode_flags = MIPI_DSI_MODE_VIDEO | MIPI_DSI_MODE_VIDEO_BURST |
			  MIPI_DSI_MODE_LPM | MIPI_DSI_MODE_NO_EOT_PACKET;
	dsi->hs_rate = 1038000000;
	dsi->dsc = &ctx->dsc;

	mipi_dsi_set_drvdata(dsi, ctx);
	drm_panel_add(&ctx->panel);

	ret = mipi_dsi_attach(dsi);
	if (ret) {
		drm_panel_remove(&ctx->panel);
		return dev_err_probe(dev, ret, "Failed to attach to DSI host\n");
	}

	return 0;
}

static void epd8820_remove(struct mipi_dsi_device *dsi)
{
	struct epd8820 *ctx = mipi_dsi_get_drvdata(dsi);

	mipi_dsi_detach(dsi);
	drm_panel_remove(&ctx->panel);
}

static const struct of_device_id epd8820_of_match[] = {
	{ .compatible = "eswin,epd8820-boe" },
	{ /* sentinel */ }
};
MODULE_DEVICE_TABLE(of, epd8820_of_match);

static struct mipi_dsi_driver epd8820_driver = {
	.probe = epd8820_probe,
	.remove = epd8820_remove,
	.driver = {
		.name = "panel-eswin-epd8820",
		.of_match_table = epd8820_of_match,
	},
};
module_mipi_dsi_driver(epd8820_driver);

MODULE_DESCRIPTION("EPD8820 AMOLED DSI panel driver");
MODULE_LICENSE("GPL");
