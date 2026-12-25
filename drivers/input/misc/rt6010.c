// SPDX-License-Identifier: GPL-2.0-only
/*
 * Richtek RT6010 haptic driver for linear resonant actuators (LRA)
 *
 * Register sequences from the vendor driver,
 * Copyright (c) 2022 ICSense Semiconductor CO., LTD
 */

#include <linux/bitfield.h>
#include <linux/delay.h>
#include <linux/fixp-arith.h>
#include <linux/gpio/consumer.h>
#include <linux/i2c.h>
#include <linux/input.h>
#include <linux/interrupt.h>
#include <linux/jiffies.h>
#include <linux/module.h>
#include <linux/pm.h>
#include <linux/property.h>
#include <linux/regmap.h>
#include <linux/workqueue.h>

#define RT6010_DEV_ID			0x00
#define   RT6010_DEV_ID_VAL			0x6b
#define RT6010_SOFT_RESET		0x02
#define RT6010_INT_STATUS		0x05
#define   RT6010_INT_PROTECTION			BIT(0)
#define RT6010_RAM_CFG			0x07
#define RT6010_RAM_ADDR_L		0x08
#define RT6010_RAM_ADDR_H		0x09
#define RT6010_RAM_DATA			0x0a
#define RT6010_FIFO_AE_L		0x0c
#define RT6010_FIFO_AE_H		0x0d
#define RT6010_FIFO_AF_L		0x0e
#define RT6010_FIFO_AF_H		0x0f
#define RT6010_PLAY_MODE		0x11
#define   RT6010_PLAY_MODE_RAM			1
#define RT6010_PLAY_CTRL		0x12
#define   RT6010_PLAY_GO			BIT(0)
#define RT6010_WAVE_BASE_L		0x1c
#define RT6010_WAVE_BASE_H		0x1d
#define RT6010_LIST_BASE_L		0x1e
#define RT6010_LIST_BASE_H		0x1f
#define RT6010_GAIN			0x20
#define   RT6010_GAIN_MAX			0x80
#define RT6010_PROTECTION1		0x26
#define RT6010_PROTECTION2		0x27
#define RT6010_LRA_F0_L			0x2d
#define RT6010_LRA_F0_H			0x2e
#define RT6010_BRAKE_CFG1		0x3a
#define RT6010_BEMF_CFG1		0x50
#define RT6010_BEMF_CFG2		0x51
#define   RT6010_PROTECTION_CLEAR		BIT(1)
#define RT6010_BOOST_CFG1		0x55
#define RT6010_BOOST_CFG2		0x56
#define RT6010_BOOST_CFG3		0x57
#define RT6010_BOOST_CFG4		0x58
#define RT6010_BOOST_CFG5		0x59
#define RT6010_PA_CFG1			0x5a
#define RT6010_PA_CFG2			0x5b
#define RT6010_PMU_CFG2			0x5d
#define RT6010_PMU_CFG3			0x5e
#define   RT6010_OSC_LDO_TRIM			BIT(7)
#define   RT6010_PMU_LDO_TRIM			GENMASK(5, 4)
#define RT6010_PMU_CFG4			0x5f
#define   RT6010_BIAS_1P2V_TRIM			GENMASK(7, 4)
#define   RT6010_BIAS_I_TRIM			GENMASK(3, 0)
#define RT6010_OSC_CFG1			0x60
#define RT6010_EFUSE_DATA		0x67
#define RT6010_EFUSE_ADDR		0x68
#define RT6010_EFUSE_CTRL		0x69
#define   RT6010_EFUSE_READ			BIT(1)

#define RT6010_EFUSE_BIAS_1P2V		GENMASK(3, 0)
#define RT6010_EFUSE_BIAS_I		GENMASK(7, 4)
#define RT6010_EFUSE_PMU_LDO		BIT(8)
#define RT6010_EFUSE_OSC_LDO		BIT(9)
#define RT6010_EFUSE_OSC		GENMASK(17, 10)
#define RT6010_EFUSE_VERSION		GENMASK(31, 30)

/* The RAM holds the stream FIFO (unused here), the playlist and the waves */
#define RT6010_LIST_BASE		0x400
#define RT6010_WAVE_BASE		0x420
#define RT6010_RAM_END			0x600

#define RT6010_SAMPLE_RATE		6000
#define RT6010_F0_CLOCK			192000

/*
 * Peak of the waves in 1/127 of the boost voltage. An actuator can be driven
 * with a multiple of its rated voltage only for a few periods.
 */
#define RT6010_LEVEL_RATED		22
#define RT6010_LEVEL_OVERDRIVE		120
#define RT6010_LEVEL_BRAKE		87

#define RT6010_LOOP_SAMPLES		200
#define RT6010_REPEAT_FOREVER		0x7f

/* Shorter effects would end before the actuator is up to speed: play a click */
#define RT6010_CLICK_MAX_MS		50
#define RT6010_ENVELOPE_STEP_MS		20

enum rt6010_wave {
	RT6010_WAVE_LOOP,
	RT6010_WAVE_CLICK,
	RT6010_NUM_WAVES
};

struct rt6010 {
	struct regmap *regmap;
	struct input_dev *input;
	struct delayed_work work;
	bool looping;

	/* The effect being played, protected by input->event_lock */
	unsigned long start;	/* of the current repetition, in jiffies */
	int effect_id;
	int count;
	bool started;
	u16 gain;
};

static const struct reg_sequence rt6010_boost_regs[] = {
	{ RT6010_BOOST_CFG1, 0x01 },
	{ RT6010_BOOST_CFG2, 0x05 },
	{ RT6010_BOOST_CFG3, 0x0a },
};

static const struct reg_sequence rt6010_v1_regs[] = {
	{ 0x2a, 0x0f },
	{ RT6010_BEMF_CFG1, 0x00 },
	{ RT6010_BOOST_CFG4, 0x50 },
};

static const struct reg_sequence rt6010_v2_regs[] = {
	{ 0x2a, 0x0b },
	{ RT6010_BEMF_CFG1, 0x06 },
	{ RT6010_BOOST_CFG4, 0x58 },
};

static const struct reg_sequence rt6010_init_regs[] = {
	{ RT6010_BOOST_CFG5, 0x1c },
	{ RT6010_PA_CFG1, 0x2c },
	{ RT6010_PA_CFG2, 0x03 },
	{ RT6010_PMU_CFG2, 0x1c },
	{ RT6010_BEMF_CFG2, 0x03 },
	{ RT6010_BEMF_CFG2, 0x01 },
	{ RT6010_RAM_CFG, 0x08 },
	{ RT6010_LIST_BASE_H, RT6010_LIST_BASE >> 8 },
	{ RT6010_LIST_BASE_L, RT6010_LIST_BASE & 0xff },
	{ RT6010_WAVE_BASE_H, RT6010_WAVE_BASE >> 8 },
	{ RT6010_WAVE_BASE_L, RT6010_WAVE_BASE & 0xff },
	{ RT6010_FIFO_AE_H, 0x02 },
	{ RT6010_FIFO_AE_L, 0x00 },
	{ RT6010_FIFO_AF_H, 0x03 },
	{ RT6010_FIFO_AF_L, 0x00 },
};

static int rt6010_read_efuse(struct rt6010 *rt, u32 *efuse)
{
	unsigned int i, val;
	int error;

	*efuse = 0;
	for (i = 0; i < sizeof(*efuse); i++) {
		error = regmap_write(rt->regmap, RT6010_EFUSE_ADDR, i);
		if (error)
			return error;

		error = regmap_write(rt->regmap, RT6010_EFUSE_CTRL,
				     RT6010_EFUSE_READ);
		if (error)
			return error;

		error = regmap_read_poll_timeout(rt->regmap, RT6010_EFUSE_CTRL,
						 val, !(val & RT6010_EFUSE_READ),
						 10, 10000);
		if (error)
			return error;

		error = regmap_read(rt->regmap, RT6010_EFUSE_DATA, &val);
		if (error)
			return error;

		*efuse |= val << (i * 8);
	}

	return 0;
}

static int rt6010_write_ram(struct rt6010 *rt, u16 addr, const void *data,
			    size_t len)
{
	int error;

	error = regmap_write(rt->regmap, RT6010_RAM_ADDR_H, addr >> 8);
	if (error)
		return error;

	error = regmap_write(rt->regmap, RT6010_RAM_ADDR_L, addr & 0xff);
	if (error)
		return error;

	return regmap_noinc_write(rt->regmap, RT6010_RAM_DATA, data, len);
}

/*
 * Two waves of 8 bit samples: some periods at the rated voltage to loop over,
 * and a click made of one period of overdrive and one in antiphase that stops
 * the actuator again.
 */
static int rt6010_write_waves(struct rt6010 *rt, u32 f0)
{
	unsigned int periods = RT6010_LOOP_SAMPLES * f0 / RT6010_SAMPLE_RATE;
	unsigned int loop = DIV_ROUND_CLOSEST(periods * RT6010_SAMPLE_RATE, f0);
	unsigned int click = DIV_ROUND_CLOSEST(2 * RT6010_SAMPLE_RATE, f0);
	struct {
		struct {
			__be16 addr;
			__be16 len;
		} head[RT6010_NUM_WAVES];
		s8 data[RT6010_RAM_END - RT6010_WAVE_BASE - 4 * RT6010_NUM_WAVES];
	} ram;
	unsigned int i, addr = RT6010_WAVE_BASE + sizeof(ram.head);
	int level;

	ram.head[RT6010_WAVE_LOOP].addr = cpu_to_be16(addr);
	ram.head[RT6010_WAVE_LOOP].len = cpu_to_be16(loop);
	for (i = 0; i < loop; i++)
		ram.data[i] = fixp_sin16(360 * periods * i / loop) *
			      RT6010_LEVEL_RATED / S16_MAX;

	ram.head[RT6010_WAVE_CLICK].addr = cpu_to_be16(addr + loop);
	ram.head[RT6010_WAVE_CLICK].len = cpu_to_be16(click);
	for (i = 0; i < click; i++) {
		level = i < click / 2 ? RT6010_LEVEL_OVERDRIVE :
					-RT6010_LEVEL_BRAKE;
		ram.data[loop + i] = fixp_sin16(720 * i / click) *
				     level / S16_MAX;
	}

	return rt6010_write_ram(rt, RT6010_WAVE_BASE, &ram,
				sizeof(ram.head) + loop + click);
}

static int rt6010_clear_protection(struct rt6010 *rt)
{
	int error;

	error = regmap_set_bits(rt->regmap, RT6010_BEMF_CFG2,
				RT6010_PROTECTION_CLEAR);
	if (error)
		return error;

	return regmap_clear_bits(rt->regmap, RT6010_BEMF_CFG2,
				 RT6010_PROTECTION_CLEAR);
}

static int rt6010_init_chip(struct rt6010 *rt, u32 f0)
{
	unsigned int val;
	u32 efuse;
	int error;

	error = regmap_read(rt->regmap, RT6010_DEV_ID, &val);
	if (error)
		return error;
	if (val != RT6010_DEV_ID_VAL)
		return -ENODEV;

	error = regmap_write(rt->regmap, RT6010_SOFT_RESET, 1);
	if (error)
		return error;

	error = rt6010_read_efuse(rt, &efuse);
	if (error)
		return error;

	val = FIELD_PREP(RT6010_OSC_LDO_TRIM,
			 FIELD_GET(RT6010_EFUSE_OSC_LDO, efuse)) |
	      FIELD_PREP(RT6010_PMU_LDO_TRIM,
			 FIELD_GET(RT6010_EFUSE_PMU_LDO, efuse));
	error = regmap_update_bits(rt->regmap, RT6010_PMU_CFG3,
				   RT6010_OSC_LDO_TRIM | RT6010_PMU_LDO_TRIM,
				   val);
	if (error)
		return error;

	val = FIELD_PREP(RT6010_BIAS_1P2V_TRIM,
			 FIELD_GET(RT6010_EFUSE_BIAS_1P2V, efuse)) |
	      FIELD_PREP(RT6010_BIAS_I_TRIM,
			 FIELD_GET(RT6010_EFUSE_BIAS_I, efuse));
	error = regmap_write(rt->regmap, RT6010_PMU_CFG4, val);
	if (error)
		return error;

	error = regmap_write(rt->regmap, RT6010_OSC_CFG1,
			     FIELD_GET(RT6010_EFUSE_OSC, efuse) ^ 0x80);
	if (error)
		return error;

	error = regmap_multi_reg_write(rt->regmap, rt6010_boost_regs,
				       ARRAY_SIZE(rt6010_boost_regs));
	if (error)
		return error;

	if (FIELD_GET(RT6010_EFUSE_VERSION, efuse) == 1)
		error = regmap_multi_reg_write(rt->regmap, rt6010_v1_regs,
					       ARRAY_SIZE(rt6010_v1_regs));
	else
		error = regmap_multi_reg_write(rt->regmap, rt6010_v2_regs,
					       ARRAY_SIZE(rt6010_v2_regs));
	if (error)
		return error;

	error = regmap_multi_reg_write(rt->regmap, rt6010_init_regs,
				       ARRAY_SIZE(rt6010_init_regs));
	if (error)
		return error;

	/* Resonance period in units of 1 / 192 kHz */
	val = RT6010_F0_CLOCK / f0;
	error = regmap_write(rt->regmap, RT6010_LRA_F0_H, val >> 8);
	if (error)
		return error;

	error = regmap_write(rt->regmap, RT6010_LRA_F0_L, val & 0xff);
	if (error)
		return error;

	error = rt6010_write_waves(rt, f0);
	if (error)
		return error;

	return rt6010_clear_protection(rt);
}

static int rt6010_stop(struct rt6010 *rt)
{
	return regmap_write(rt->regmap, RT6010_PLAY_CTRL, 0);
}

static int rt6010_play(struct rt6010 *rt, enum rt6010_wave wave, u8 repeat)
{
	const u8 playlist[] = { 1, 0, repeat, wave, 0, 0 };
	int error;

	error = rt6010_write_ram(rt, RT6010_LIST_BASE, playlist,
				 sizeof(playlist));
	if (error)
		return error;

	error = regmap_write(rt->regmap, RT6010_PLAY_MODE,
			     RT6010_PLAY_MODE_RAM);
	if (error)
		return error;

	error = regmap_write(rt->regmap, RT6010_BRAKE_CFG1, 0);
	if (error)
		return error;

	return regmap_write(rt->regmap, RT6010_PLAY_CTRL, RT6010_PLAY_GO);
}

static bool rt6010_is_click(const struct ff_effect *effect)
{
	return effect->replay.length &&
	       effect->replay.length <= RT6010_CLICK_MAX_MS;
}

static bool rt6010_has_envelope(const struct ff_effect *effect)
{
	return effect->type == FF_PERIODIC && !rt6010_is_click(effect) &&
	       (effect->u.periodic.envelope.attack_length ||
		effect->u.periodic.envelope.fade_length);
}

/* Magnitude (0..0xffff) of an effect @t ms after its start */
static u32 rt6010_magnitude(const struct ff_effect *effect, u32 t)
{
	const struct ff_envelope *env = &effect->u.periodic.envelope;
	u32 length = effect->replay.length;
	int magnitude, level;

	if (effect->type == FF_RUMBLE)
		return max(effect->u.rumble.strong_magnitude,
			   effect->u.rumble.weak_magnitude);

	magnitude = min(abs(effect->u.periodic.magnitude), S16_MAX);

	if (rt6010_has_envelope(effect)) {
		if (t < env->attack_length) {
			level = min(env->attack_level, S16_MAX);
			magnitude = fixp_linear_interpolate(0, level,
							    env->attack_length,
							    magnitude, t);
		} else if (length && length - t < env->fade_length) {
			level = min(env->fade_level, S16_MAX);
			magnitude = fixp_linear_interpolate(0, level,
							    env->fade_length,
							    magnitude,
							    length - t);
		}
	}

	return magnitude * U16_MAX / S16_MAX;
}

static void rt6010_work(struct work_struct *work)
{
	struct rt6010 *rt = container_of(to_delayed_work(work), struct rt6010,
					 work);
	bool click = false, play = false, start = false;
	u32 t, delay, length, next = 0;
	const struct ff_effect *effect;
	unsigned int gain = 0;
	int error = 0;

	scoped_guard(spinlock_irq, &rt->input->event_lock) {
		effect = &rt->input->ff->effects[rt->effect_id];
		delay = effect->replay.delay;
		length = effect->replay.length;
		t = jiffies_to_msecs(jiffies - rt->start);

		if (rt->count && length && t >= delay + length) {
			rt->count--;
			rt->start = jiffies;
			rt->started = false;
			t = 0;
		}

		if (rt->count && t < delay) {
			next = delay - t;
		} else if (rt->count) {
			play = true;
			start = !rt->started;
			rt->started = true;

			t -= delay;
			click = rt6010_is_click(effect);
			gain = rt6010_magnitude(effect, t) * rt->gain / U16_MAX *
			       RT6010_GAIN_MAX / U16_MAX;

			if (length)
				next = length - t;
			if (rt6010_has_envelope(effect))
				next = min_not_zero(next, RT6010_ENVELOPE_STEP_MS);
		}
	}

	/* A click ends by itself, do not cut off its braking part */
	if (start || (!play && rt->looping)) {
		error = rt6010_stop(rt);
		rt->looping = false;
	}
	if (!error && play)
		error = regmap_write(rt->regmap, RT6010_GAIN, gain);
	if (!error && start) {
		error = rt6010_play(rt, click ? RT6010_WAVE_CLICK : RT6010_WAVE_LOOP,
				    click ? 1 : RT6010_REPEAT_FOREVER);
		rt->looping = !click;
	}
	if (error)
		dev_err_ratelimited(rt->input->dev.parent,
				    "failed to play an effect: %d\n", error);

	if (next)
		queue_delayed_work(system_highpri_wq, &rt->work,
				   msecs_to_jiffies(next));
}

static int rt6010_upload(struct input_dev *input, struct ff_effect *effect,
			 struct ff_effect *old)
{
	return 0;	/* the input core keeps the effects */
}

/* Called with input->event_lock held, like rt6010_set_gain() */
static int rt6010_playback(struct input_dev *input, int effect_id, int value)
{
	struct rt6010 *rt = input_get_drvdata(input);

	if (value > 0) {
		rt->effect_id = effect_id;
		rt->count = value;
		rt->start = jiffies;
		rt->started = false;
	} else if (rt->effect_id == effect_id) {
		rt->count = 0;
	} else {
		return 0;
	}

	mod_delayed_work(system_highpri_wq, &rt->work, 0);

	return 0;
}

static void rt6010_set_gain(struct input_dev *input, u16 gain)
{
	struct rt6010 *rt = input_get_drvdata(input);

	rt->gain = gain;
	mod_delayed_work(system_highpri_wq, &rt->work, 0);
}

static irqreturn_t rt6010_irq(int irq, void *data)
{
	struct rt6010 *rt = data;
	unsigned int status, protection[2];

	if (regmap_read(rt->regmap, RT6010_INT_STATUS, &status) || !status)
		return IRQ_NONE;

	if (status & RT6010_INT_PROTECTION) {
		if (!regmap_read(rt->regmap, RT6010_PROTECTION1, &protection[0]) &&
		    !regmap_read(rt->regmap, RT6010_PROTECTION2, &protection[1]))
			dev_warn_ratelimited(rt->input->dev.parent,
					     "protection triggered: %#x %#x\n",
					     protection[0], protection[1]);
		rt6010_clear_protection(rt);
	}

	return IRQ_HANDLED;
}

static void rt6010_quiesce(void *data)
{
	struct rt6010 *rt = data;

	scoped_guard(spinlock_irq, &rt->input->event_lock)
		rt->count = 0;
	cancel_delayed_work_sync(&rt->work);
	rt6010_stop(rt);
	rt->looping = false;
}

static const struct regmap_config rt6010_regmap_config = {
	.reg_bits = 8,
	.val_bits = 8,
	.max_register = 0xff,
};

static int rt6010_probe(struct i2c_client *client)
{
	struct device *dev = &client->dev;
	struct gpio_desc *enable;
	struct input_dev *input;
	struct rt6010 *rt;
	u32 f0;
	int error;

	error = device_property_read_u32(dev, "richtek,resonant-freq-hz", &f0);
	if (error || f0 < 100 || f0 > 400)
		return dev_err_probe(dev, error ?: -EINVAL,
				     "invalid resonant frequency\n");

	rt = devm_kzalloc(dev, sizeof(*rt), GFP_KERNEL);
	if (!rt)
		return -ENOMEM;

	i2c_set_clientdata(client, rt);
	INIT_DELAYED_WORK(&rt->work, rt6010_work);
	rt->gain = U16_MAX;

	rt->regmap = devm_regmap_init_i2c(client, &rt6010_regmap_config);
	if (IS_ERR(rt->regmap))
		return PTR_ERR(rt->regmap);

	enable = devm_gpiod_get(dev, "enable", GPIOD_OUT_LOW);
	if (IS_ERR(enable))
		return dev_err_probe(dev, PTR_ERR(enable),
				     "failed to get the enable GPIO\n");

	usleep_range(1000, 2000);
	gpiod_set_value_cansleep(enable, 1);
	usleep_range(500, 600);

	error = rt6010_init_chip(rt, f0);
	if (error)
		return dev_err_probe(dev, error, "failed to initialize\n");

	input = devm_input_allocate_device(dev);
	if (!input)
		return -ENOMEM;

	rt->input = input;
	input->name = "RT6010 haptics";
	input->id.bustype = BUS_I2C;
	input_set_drvdata(input, rt);
	input_set_capability(input, EV_FF, FF_RUMBLE);
	input_set_capability(input, EV_FF, FF_PERIODIC);
	input_set_capability(input, EV_FF, FF_SINE);
	input_set_capability(input, EV_FF, FF_GAIN);

	error = input_ff_create(input, 16);
	if (error)
		return error;

	input->ff->upload = rt6010_upload;
	input->ff->playback = rt6010_playback;
	input->ff->set_gain = rt6010_set_gain;

	error = devm_add_action(dev, rt6010_quiesce, rt);
	if (error)
		return error;

	error = devm_request_threaded_irq(dev, client->irq, NULL, rt6010_irq,
					  IRQF_ONESHOT, dev_name(dev), rt);
	if (error)
		return error;

	return input_register_device(input);
}

static int rt6010_suspend(struct device *dev)
{
	rt6010_quiesce(dev_get_drvdata(dev));

	return 0;
}

static DEFINE_SIMPLE_DEV_PM_OPS(rt6010_pm_ops, rt6010_suspend, NULL);

static const struct of_device_id rt6010_of_match[] = {
	{ .compatible = "richtek,rt6010" },
	{ }
};
MODULE_DEVICE_TABLE(of, rt6010_of_match);

static struct i2c_driver rt6010_driver = {
	.driver = {
		.name = "rt6010-haptics",
		.of_match_table = rt6010_of_match,
		.pm = pm_sleep_ptr(&rt6010_pm_ops),
	},
	.probe = rt6010_probe,
};
module_i2c_driver(rt6010_driver);

MODULE_DESCRIPTION("Richtek RT6010 haptic driver");
MODULE_AUTHOR("xxxvik-xakerxxx <xxxviktor.lyskoxxx@gmail.com>");
MODULE_LICENSE("GPL");
