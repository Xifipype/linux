// SPDX-License-Identifier: GPL-2.0-only
/*
 * Raydium RM69220 AMOLED panels of the Nothing CMF Phone 2 Pro and
 * Phone (3a) Lite, 1080x2392 with DSC in video mode
 *
 * Command sequences and timings from Nothing's panel-rm69220-boe and
 * panel-rm69220-vxn drivers.
 */

#include <linux/backlight.h>
#include <linux/cleanup.h>
#include <linux/delay.h>
#include <linux/gpio/consumer.h>
#include <linux/mod_devicetable.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/property.h>

#include <drm/display/drm_dsc.h>
#include <drm/display/drm_dsc_helper.h>
#include <drm/drm_connector.h>
#include <drm/drm_crtc.h>
#include <drm/drm_mipi_dsi.h>
#include <drm/drm_modes.h>
#include <drm/drm_panel.h>

#include <video/mipi_display.h>

#include "panel-hbm.h"

/* Cap at 2200/4095 (normal SDR max) to prevent AMOLED HBM/HDR overdrive */
#define RM69220_MAX_BRIGHTNESS	2200
#define RM69220_MIN_IDLE_BRIGHTNESS 1397

/* Booster and display on, out of sleep, normal mode */
#define RM69220_POWER_MODE	0x9c

/* Refresh rate register on page 0, the value depends on the panel vendor */
#define RM69220_RATE		0x2f

/* Light for the fingerprint sensor, on page 0 */
#define RM69220_SPOT		0x83

/* Index of the 120 Hz and 60 Hz modes of all variants */
#define RM69220_120HZ		0
#define RM69220_60HZ		2

struct rm69220_mode {
	struct drm_display_mode mode;
	u8 rate;
	bool low_power;
};

struct rm69220_variant {
	const struct rm69220_mode *modes;
	unsigned int num_modes;
	const u8 (*init)[2];
	unsigned int num_init;
	const u8 (*init_late)[2];
	unsigned int num_init_late;
	unsigned long hs_rate;
	unsigned int display_off_ms;
	unsigned int sleep_in_ms;
	unsigned int standby_ms;
	u16 low_power_brightness[3];
	u8 spot_rate;
	bool check;
};

struct rm69220 {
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
	const struct rm69220_variant *variant;
	const struct rm69220_mode *mode;	/* the one that is running */
	struct mutex lock;	/* protects the state against updates while it runs */
	bool enabled;
	bool powered;
	bool low_power;
};

static inline struct rm69220 *to_rm69220(struct drm_panel *panel)
{
	return container_of(panel, struct rm69220, panel);
}

/*
 * Registers from 0xb0 on are written with generic packets, the others with DCS
 * packets. Register 0xfe selects the page. The refresh rate register gets the
 * value of the active mode instead of the one in the table.
 */
static const u8 rm69220_boe_init[][2] = {
	{ 0xfe, 0x76 }, { 0x9a, 0x10 }, { 0x9b, 0x00 },
	{ 0xfe, 0x77 }, { 0x9a, 0x10 }, { 0x9b, 0x00 },
	{ 0xfe, 0x78 }, { 0x9a, 0x10 }, { 0x9b, 0x00 },
	{ 0xfe, 0x79 }, { 0x9a, 0xf0 }, { 0x9b, 0x00 },
	{ 0xfe, 0x74 }, { 0x1a, 0xe0 }, { 0x1b, 0x00 },
	{ 0xfe, 0xd0 }, { 0x9b, 0x9b },
	{ 0xfe, 0xa0 }, { 0x66, 0x06 },
	{ 0xfe, 0x49 }, { 0x87, 0x00 }, { 0x3f, 0x00 },
	{ 0xfe, 0xa0 }, { 0x04, 0x07 }, { 0x4b, 0x40 }, { 0x4d, 0x40 },
	{ 0xfe, 0x40 }, { 0xc0, 0x36 }, { 0xbf, 0x87 },
	{ 0xfe, 0xa1 }, { 0x58, 0x67 }, { 0x75, 0xa7 },
	{ 0xfe, 0xd0 }, { 0xad, 0x58 }, { 0xae, 0x09 },
	{ 0xfe, 0x00 }, { 0x2f, 0x00 },
	{ 0xfe, 0xd4 }, { 0x61, 0x08 }, { 0xa2, 0x04 },
	{ 0xfe, 0x00 }, { 0xfa, 0x01 },
};

static const u8 rm69220_boe_init_late[][2] = {
	{ 0xfe, 0xa0 }, { 0x06, 0x76 }, { 0x7c, 0x15 },
	{ 0xfe, 0xd0 }, { 0x11, 0x75 }, { 0x92, 0x03 },
	{ 0xfe, 0x42 }, { 0x17, 0x00 },
	{ 0xfe, 0xd4 }, { 0x40, 0x03 },
	{ 0xfe, 0xfd }, { 0x80, 0x04 }, { 0x83, 0x00 },
	{ 0xfe, 0xa1 }, { 0x74, 0x70 }, { 0xc3, 0x83 }, { 0xc4, 0xff },
	{ 0xc5, 0x7f },
	{ 0xfe, 0x00 }, { 0xfa, 0x01 }, { 0xc1, 0x03 }, { 0xc2, 0x03 },
	{ 0x35, 0x00 },
};

static const u8 rm69220_vxn_init[][2] = {
	{ 0xfe, 0xd0 }, { 0x9b, 0x9b },
	{ 0xfe, 0x00 }, { 0x2f, 0x05 },
};

static const u8 rm69220_vxn_init_late[][2] = {
	{ 0xfa, 0x01 },
	{ 0xfe, 0x00 }, { 0xc1, 0x03 }, { 0xc2, 0x03 }, { 0x35, 0x00 },
};

/* DSC picture parameters, the same on both panels */
static const u8 rm69220_pps[][2] = {
	{ 0xfe, 0xd2 }, { 0x97, 0x08 }, { 0x36, 0x11 }, { 0x39, 0x89 },
	{ 0x3a, 0x30 }, { 0x3b, 0x80 }, { 0x3d, 0x09 }, { 0x3f, 0x58 },
	{ 0x40, 0x04 }, { 0x41, 0x38 }, { 0x42, 0x00 }, { 0x43, 0x0d },
	{ 0x44, 0x02 }, { 0x45, 0x1c }, { 0x46, 0x02 }, { 0x47, 0x1c },
	{ 0x48, 0x02 }, { 0x49, 0x00 }, { 0x4a, 0x02 }, { 0x4b, 0x0e },
	{ 0x4d, 0x20 }, { 0x4e, 0x01 }, { 0x4f, 0x39 }, { 0x50, 0x00 },
	{ 0x51, 0x07 }, { 0x53, 0x0c }, { 0x54, 0x08 }, { 0x55, 0x00 },
	{ 0x56, 0x07 }, { 0x58, 0xd3 }, { 0x59, 0x18 }, { 0x5a, 0x00 },
	{ 0x5b, 0x10 }, { 0x5c, 0xf0 }, { 0x5d, 0x03 }, { 0x5e, 0x0c },
	{ 0x5f, 0x20 }, { 0x60, 0x00 }, { 0x61, 0x06 }, { 0x62, 0x0b },
	{ 0x63, 0x0b }, { 0x64, 0x33 }, { 0x65, 0x0e }, { 0x66, 0x1c },
	{ 0x67, 0x2a }, { 0x68, 0x38 }, { 0x69, 0x46 }, { 0x6a, 0x54 },
	{ 0x6b, 0x62 }, { 0x6c, 0x69 }, { 0x6d, 0x70 }, { 0x6e, 0x77 },
	{ 0x6f, 0x79 }, { 0x70, 0x7b }, { 0x71, 0x7d }, { 0x72, 0x7e },
	{ 0x73, 0x01 }, { 0x74, 0x02 }, { 0x75, 0x01 }, { 0x76, 0x00 },
	{ 0x77, 0x09 }, { 0x78, 0x40 }, { 0x79, 0x09 }, { 0x7a, 0xbe },
	{ 0x7b, 0x19 }, { 0x7c, 0xfc }, { 0x7d, 0x19 }, { 0x7e, 0xfa },
	{ 0x7f, 0x19 }, { 0x80, 0xf8 }, { 0x81, 0x1a }, { 0x82, 0x38 },
	{ 0x83, 0x1a }, { 0x84, 0x78 }, { 0x85, 0x1a }, { 0x86, 0xb6 },
	{ 0x87, 0x2a }, { 0x88, 0xf6 }, { 0x89, 0x2b }, { 0x8a, 0x34 },
	{ 0x8b, 0x2b }, { 0x8c, 0x74 }, { 0x8d, 0x3b }, { 0x8e, 0x74 },
	{ 0x8f, 0x6b }, { 0x90, 0xf4 }, { 0x91, 0x00 }, { 0x92, 0x00 },
	{ 0x93, 0x00 }, { 0x94, 0x00 }, { 0x95, 0x00 }, { 0x96, 0x00 },
};

#define RM69220_MODE(clk, hss, hse, ht, vss, vse, vt, rate_code, lp) {	\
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
 * the one for an always-on display: few colours, 60 nits at most.
 */
static const struct rm69220_mode rm69220_boe_modes[] = {
	RM69220_MODE(345340, 1102, 1106, 1142, 2464, 2468, 2520, 0x00, false),
	RM69220_MODE(342874, 1102, 1106, 1142, 3280, 3284, 3336, 0x05, false),
	RM69220_MODE(342874, 1102, 1106, 1142, 4948, 4952, 5004, 0x06, false),
	RM69220_MODE(197467, 2572, 2576, 2612, 2464, 2468, 2520, 0x00, true),
};

static const struct rm69220_mode rm69220_vxn_modes[] = {
	RM69220_MODE(367718, 1188, 1192, 1216, 2500, 2504, 2520, 0x05, false),
	RM69220_MODE(367718, 1188, 1192, 1216, 3340, 3344, 3360, 0x06, false),
	RM69220_MODE(367718, 1188, 1192, 1216, 5020, 5024, 5040, 0x07, false),
	RM69220_MODE(221356, 2900, 2904, 2928, 2500, 2504, 2520, 0x05, true),
};

static const struct rm69220_variant rm69220_boe_variant = {
	.modes = rm69220_boe_modes,
	.num_modes = ARRAY_SIZE(rm69220_boe_modes),
	.init = rm69220_boe_init,
	.num_init = ARRAY_SIZE(rm69220_boe_init),
	.init_late = rm69220_boe_init_late,
	.num_init_late = ARRAY_SIZE(rm69220_boe_init_late),
	.hs_rate = 885000000,
	.display_off_ms = 16,
	.standby_ms = 100,
	.low_power_brightness = { 0x003, 0xb2e, 0xfff },
	.spot_rate = 0x07,
	.check = true,
};

static const struct rm69220_variant rm69220_vxn_variant = {
	.modes = rm69220_vxn_modes,
	.num_modes = ARRAY_SIZE(rm69220_vxn_modes),
	.init = rm69220_vxn_init,
	.num_init = ARRAY_SIZE(rm69220_vxn_init),
	.init_late = rm69220_vxn_init_late,
	.num_init_late = ARRAY_SIZE(rm69220_vxn_init_late),
	.hs_rate = 1038000000,
	.display_off_ms = 120,
	.sleep_in_ms = 16,
	.low_power_brightness = { 0x155, 0x7ff, 0xffe },
	.spot_rate = 0x00,
};

static void rm69220_write_table(struct mipi_dsi_multi_context *dsi_ctx,
				const u8 (*cmds)[2], unsigned int num, u8 rate)
{
	unsigned int i;

	for (i = 0; i < num; i++) {
		u8 cmd[2] = { cmds[i][0], cmds[i][1] };

		if (cmd[0] == RM69220_RATE)
			cmd[1] = rate;

		if (cmd[0] < 0xb0)
			mipi_dsi_dcs_write_buffer_multi(dsi_ctx, cmd, sizeof(cmd));
		else
			mipi_dsi_generic_write_multi(dsi_ctx, cmd, sizeof(cmd));
	}
}

static const struct rm69220_mode *
rm69220_find_mode(struct rm69220 *ctx, const struct drm_display_mode *mode)
{
	const struct rm69220_variant *variant = ctx->variant;
	unsigned int i;

	for (i = 0; i < variant->num_modes; i++)
		if (drm_mode_match(mode, &variant->modes[i].mode,
				   DRM_MODE_MATCH_TIMINGS))
			return &variant->modes[i];

	return &variant->modes[0];
}

static const struct rm69220_mode *rm69220_current_mode(struct rm69220 *ctx)
{
	struct drm_connector_state *state;

	state = ctx->connector ? ctx->connector->state : NULL;
	if (state && state->crtc)
		return rm69220_find_mode(ctx, &state->crtc->state->mode);

	return &ctx->variant->modes[0];
}

static void rm69220_power_off(struct rm69220 *ctx)
{
	gpiod_set_value_cansleep(ctx->reset_gpio, 1);
	usleep_range(2000, 3000);
	gpiod_set_value_cansleep(ctx->vci_gpio, 0);
	usleep_range(2000, 3000);
	gpiod_set_value_cansleep(ctx->dvdd_gpio, 0);
	usleep_range(1000, 2000);
	gpiod_set_value_cansleep(ctx->vddi_gpio, 0);
	ctx->powered = false;
	ctx->low_power = false;
	ctx->spot.on = false;
}

static void rm69220_power_on(struct rm69220 *ctx,
			     struct mipi_dsi_multi_context *dsi_ctx)
{
	gpiod_set_value_cansleep(ctx->vddi_gpio, 1);
	usleep_range(2000, 3000);
	gpiod_set_value_cansleep(ctx->dvdd_gpio, 1);
	usleep_range(2000, 3000);
	gpiod_set_value_cansleep(ctx->vci_gpio, 1);
	usleep_range(2000, 3000);

	/* Bring the lanes to LP-11 before the panel leaves reset */
	mipi_dsi_dcs_nop_multi(dsi_ctx);

	gpiod_set_value_cansleep(ctx->reset_gpio, 0);
	usleep_range(5000, 6000);
	gpiod_set_value_cansleep(ctx->reset_gpio, 1);
	usleep_range(1000, 2000);
	gpiod_set_value_cansleep(ctx->reset_gpio, 0);
	msleep(32);
	ctx->powered = true;
}

/* The low power mode has a scale of its own: 5, 30 and 60 nits */
static u16 rm69220_brightness(struct rm69220 *ctx)
{
	u16 level = panel_hbm_brightness(&ctx->hbm);

	if (!ctx->low_power || !level)
		return level;

	return ctx->variant->low_power_brightness[(level >= 280) + (level >= 780)];
}

static void rm69220_write_brightness(struct mipi_dsi_multi_context *dsi_ctx,
				     u16 level)
{
	mipi_dsi_dcs_write_var_seq_multi(dsi_ctx, MIPI_DCS_SET_DISPLAY_BRIGHTNESS,
					 level >> 8, level & 0xff);
}

/*
 * The brightest level of the low power mode is far too bright for the normal
 * mode: only set it once the panel is in the low power mode, and turn the
 * panel dark before it leaves it.
 */
static void rm69220_set_low_power(struct rm69220 *ctx,
				  struct mipi_dsi_multi_context *dsi_ctx, bool on)
{
	if (on == ctx->low_power)
		return;

	if (on) {
		mipi_dsi_dcs_write_seq_multi(dsi_ctx, MIPI_DCS_ENTER_IDLE_MODE);
	} else {
		rm69220_write_brightness(dsi_ctx, 0);
		mipi_dsi_dcs_write_seq_multi(dsi_ctx, MIPI_DCS_EXIT_IDLE_MODE);
	}
	if (!dsi_ctx->accum_err)
		ctx->low_power = on;
}

/* The panel has a setting of its own for 120 Hz with the spot */
static int rm69220_set_spot(struct rm69220 *ctx, bool on)
{
	const struct rm69220_mode *mode = &ctx->variant->modes[RM69220_120HZ];
	struct mipi_dsi_multi_context dsi_ctx = { .dsi = ctx->dsi };

	/* It goes off together with the panel */
	if (!ctx->enabled)
		return on ? -ENODEV : 0;
	if (on == ctx->spot.on)
		return 0;
	if (on && ctx->mode != mode)
		return -EAGAIN;

	mipi_dsi_generic_write_seq_multi(&dsi_ctx, 0xfe, 0x00);
	if (on) {
		ctx->spot.on = true;
		mipi_dsi_dcs_write_var_seq_multi(&dsi_ctx, RM69220_RATE,
						 ctx->variant->spot_rate);
		mipi_dsi_dcs_write_seq_multi(&dsi_ctx, RM69220_SPOT, 0x01);
	} else {
		mipi_dsi_dcs_write_seq_multi(&dsi_ctx, RM69220_SPOT, 0x00);
		mipi_dsi_dcs_write_var_seq_multi(&dsi_ctx, RM69220_RATE, mode->rate);
		if (!dsi_ctx.accum_err)
			ctx->spot.on = false;
	}

	return dsi_ctx.accum_err;
}

static int rm69220_spot_set(struct panel_spot *spot, bool on)
{
	struct rm69220 *ctx = container_of(spot, struct rm69220, spot);

	guard(mutex)(&ctx->lock);
	return rm69220_set_spot(ctx, on);
}

static int rm69220_prepare(struct drm_panel *panel)
{
	struct rm69220 *ctx = to_rm69220(panel);
	const struct rm69220_variant *variant = ctx->variant;
	struct mipi_dsi_multi_context dsi_ctx = { .dsi = ctx->dsi };
	const struct rm69220_mode *mode = rm69220_current_mode(ctx);
	u8 rate = mode->rate;
	bool lit = ctx->powered;

	if (lit) {
		/* Still set up by the bootloader */
		mipi_dsi_generic_write_seq_multi(&dsi_ctx, 0xfe, 0x00);
		mipi_dsi_dcs_write_var_seq_multi(&dsi_ctx, RM69220_RATE, rate);
	} else {
		rm69220_power_on(ctx, &dsi_ctx);
		rm69220_write_table(&dsi_ctx, variant->init, variant->num_init, rate);
		rm69220_write_table(&dsi_ctx, rm69220_pps, ARRAY_SIZE(rm69220_pps), rate);
		rm69220_write_table(&dsi_ctx, variant->init_late,
				    variant->num_init_late, rate);
	}

	mipi_dsi_dcs_exit_sleep_mode_multi(&dsi_ctx);
	mipi_dsi_msleep(&dsi_ctx, 80);
	mipi_dsi_dcs_set_display_on_multi(&dsi_ctx);
	/* BCTRL + Display Dimming */
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, MIPI_DCS_WRITE_CONTROL_DISPLAY, 0x28);
	mipi_dsi_usleep_range(&dsi_ctx, 10000, 11000);
	rm69220_set_low_power(ctx, &dsi_ctx, mode->low_power);
	ctx->mode = mode;

	/* Rather keep the bootloader's setup than have no picture at all */
	if (dsi_ctx.accum_err && !lit)
		rm69220_power_off(ctx);

	return dsi_ctx.accum_err;
}

static int rm69220_enable(struct drm_panel *panel)
{
	struct rm69220 *ctx = to_rm69220(panel);

	guard(mutex)(&ctx->lock);
	ctx->enabled = true;

	return 0;
}

static int rm69220_disable(struct drm_panel *panel)
{
	struct rm69220 *ctx = to_rm69220(panel);

	guard(mutex)(&ctx->lock);
	ctx->enabled = false;

	return 0;
}

static int rm69220_unprepare(struct drm_panel *panel)
{
	struct rm69220 *ctx = to_rm69220(panel);
	struct mipi_dsi_multi_context dsi_ctx = { .dsi = ctx->dsi };

	mipi_dsi_generic_write_seq_multi(&dsi_ctx, 0xfe, 0x00);
	mipi_dsi_dcs_set_display_off_multi(&dsi_ctx);
	mipi_dsi_msleep(&dsi_ctx, ctx->variant->display_off_ms);
	mipi_dsi_dcs_enter_sleep_mode_multi(&dsi_ctx);
	mipi_dsi_msleep(&dsi_ctx, ctx->variant->sleep_in_ms);

	/* Deep standby */
	mipi_dsi_generic_write_seq_multi(&dsi_ctx, 0xfe, 0xfd);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x84, 0xa5);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x85, 0x5a);
	mipi_dsi_msleep(&dsi_ctx, ctx->variant->standby_ms);
	mipi_dsi_generic_write_seq_multi(&dsi_ctx, 0xfe, 0x00);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x4f, 0x01);

	rm69220_power_off(ctx);

	return 0;
}

static int rm69220_get_modes(struct drm_panel *panel,
			     struct drm_connector *connector)
{
	struct rm69220 *ctx = to_rm69220(panel);
	const struct rm69220_variant *variant = ctx->variant;
	unsigned int i;

	for (i = 0; i < variant->num_modes; i++) {
		struct drm_display_mode *mode;

		mode = drm_mode_duplicate(connector->dev, &variant->modes[i].mode);
		if (!mode)
			return -ENOMEM;

		if (!i)
			mode->type |= DRM_MODE_TYPE_PREFERRED;
		drm_mode_set_name(mode);
		drm_mode_probed_add(connector, mode);
	}

	connector->display_info.bpc = 8;
	connector->display_info.width_mm = variant->modes[0].mode.width_mm;
	connector->display_info.height_mm = variant->modes[0].mode.height_mm;
	ctx->connector = connector;
	ctx->spot.connector = connector;

	return variant->num_modes;
}

static int rm69220_set_mode(struct drm_panel *panel,
			    const struct drm_display_mode *mode)
{
	struct rm69220 *ctx = to_rm69220(panel);
	struct mipi_dsi_multi_context dsi_ctx = { .dsi = ctx->dsi };
	const struct rm69220_mode *new = rm69220_find_mode(ctx, mode);
	bool low_power;

	guard(mutex)(&ctx->lock);
	if (!ctx->enabled)
		return -EINVAL;

	/* It is only lit at 120 Hz */
	dsi_ctx.accum_err = rm69220_set_spot(ctx, false);

	low_power = ctx->low_power;
	mipi_dsi_generic_write_seq_multi(&dsi_ctx, 0xfe, 0x00);
	rm69220_set_low_power(ctx, &dsi_ctx, new->low_power);
	if (low_power != new->low_power)
		rm69220_write_brightness(&dsi_ctx, rm69220_brightness(ctx));
	if (!new->low_power)
		mipi_dsi_dcs_write_var_seq_multi(&dsi_ctx, RM69220_RATE,
						 new->rate);
	if (!dsi_ctx.accum_err)
		ctx->mode = new;

	return dsi_ctx.accum_err;
}

static const struct drm_display_mode *
rm69220_get_idle_mode(struct drm_panel *panel)
{
	struct rm69220 *ctx = to_rm69220(panel);

	/* A dark picture changes visibly with the refresh rate */
	if (ctx->spot.on ||
	    backlight_get_brightness(panel->backlight) < RM69220_MIN_IDLE_BRIGHTNESS)
		return NULL;

	return &ctx->variant->modes[RM69220_60HZ].mode;
}

static int rm69220_check(struct drm_panel *panel)
{
	struct rm69220 *ctx = to_rm69220(panel);
	u8 val;
	int ret;

	guard(mutex)(&ctx->lock);
	if (!ctx->enabled || ctx->low_power || !ctx->variant->check)
		return 1;

	ret = mipi_dsi_dcs_get_power_mode(ctx->dsi, &val);
	if (ret)
		return ret;
	if (val != RM69220_POWER_MODE)
		return -EIO;

	/* Set to 1 by the init sequence, back to its default after a reset */
	ret = mipi_dsi_dcs_read(ctx->dsi, 0xfa, &val, sizeof(val));
	if (ret < 0)
		return ret;

	return ret && val == 0x01 ? 0 : -EIO;
}

static const struct drm_panel_funcs rm69220_panel_funcs = {
	.prepare = rm69220_prepare,
	.enable = rm69220_enable,
	.disable = rm69220_disable,
	.unprepare = rm69220_unprepare,
	.get_modes = rm69220_get_modes,
	.set_mode = rm69220_set_mode,
	.get_idle_mode = rm69220_get_idle_mode,
	.check = rm69220_check,
};

static int rm69220_bl_update_status(struct backlight_device *bl)
{
	struct rm69220 *ctx = bl_get_data(bl);

	guard(mutex)(&ctx->lock);
	if (!ctx->enabled)
		return 0;

	return mipi_dsi_dcs_set_display_brightness_large(ctx->dsi,
							 rm69220_brightness(ctx));
}

static const struct backlight_ops rm69220_bl_ops = {
	.update_status = rm69220_bl_update_status,
};

static int rm69220_init_dsc(struct drm_dsc_config *dsc)
{
	int ret;

	dsc->dsc_version_major = 1;
	dsc->dsc_version_minor = 1;
	dsc->line_buf_depth = 9;
	dsc->bits_per_component = 8;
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
	ret = drm_dsc_setup_rc_params(dsc, DRM_DSC_1_1_PRE_SCR);
	if (ret)
		return ret;

	dsc->initial_scale_value = drm_dsc_initial_scale_value(dsc);

	return drm_dsc_compute_rc_parameters(dsc);
}

static int rm69220_probe(struct mipi_dsi_device *dsi)
{
	static const struct backlight_properties props = {
		.type = BACKLIGHT_RAW,
		.max_brightness = RM69220_MAX_BRIGHTNESS,
		.brightness = 1023,
		/* Close to a gamma of 2.2: 1471 is 111 nits */
		.scale = BACKLIGHT_SCALE_NON_LINEAR,
	};
	struct device *dev = &dsi->dev;
	struct rm69220 *ctx;
	int ret;

	ctx = devm_drm_panel_alloc(dev, struct rm69220, panel,
				   &rm69220_panel_funcs,
				   DRM_MODE_CONNECTOR_DSI);
	if (IS_ERR(ctx))
		return PTR_ERR(ctx);

	ctx->variant = device_get_match_data(dev);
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

	ret = rm69220_init_dsc(&ctx->dsc);
	if (ret)
		return dev_err_probe(dev, ret, "Failed to set up DSC\n");

	ctx->panel.backlight = devm_backlight_device_register(dev, dev_name(dev),
							      dev, ctx,
							      &rm69220_bl_ops,
							      &props);
	if (IS_ERR(ctx->panel.backlight))
		return dev_err_probe(dev, PTR_ERR(ctx->panel.backlight),
				     "Failed to register backlight\n");

	ret = devm_panel_hbm_init(dev, &ctx->hbm, ctx->panel.backlight);
	if (ret)
		return dev_err_probe(dev, ret,
				     "Failed to set up the high brightness mode\n");

	ctx->spot.set = rm69220_spot_set;
	ret = devm_panel_spot_init(dev, &ctx->spot);
	if (ret)
		return dev_err_probe(dev, ret,
				     "Failed to register the fingerprint light\n");

	dsi->lanes = 4;
	dsi->format = MIPI_DSI_FMT_RGB888;
	dsi->mode_flags = MIPI_DSI_MODE_VIDEO | MIPI_DSI_MODE_VIDEO_BURST |
			  MIPI_DSI_MODE_LPM | MIPI_DSI_MODE_NO_EOT_PACKET;
	dsi->hs_rate = ctx->variant->hs_rate;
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

static void rm69220_remove(struct mipi_dsi_device *dsi)
{
	struct rm69220 *ctx = mipi_dsi_get_drvdata(dsi);

	mipi_dsi_detach(dsi);
	drm_panel_remove(&ctx->panel);
}

static const struct of_device_id rm69220_of_match[] = {
	{ .compatible = "raydium,rm69220-boe", .data = &rm69220_boe_variant },
	{ .compatible = "raydium,rm69220-vxn", .data = &rm69220_vxn_variant },
	{ /* sentinel */ }
};
MODULE_DEVICE_TABLE(of, rm69220_of_match);

static struct mipi_dsi_driver rm69220_driver = {
	.probe = rm69220_probe,
	.remove = rm69220_remove,
	.driver = {
		.name = "panel-raydium-rm69220",
		.of_match_table = rm69220_of_match,
	},
};
module_mipi_dsi_driver(rm69220_driver);

MODULE_DESCRIPTION("Raydium RM69220 AMOLED DSI panel driver");
MODULE_LICENSE("GPL");
