// SPDX-License-Identifier: GPL-2.0-only
/*
 * NXP/Goodix TFA9873 boosted class-D speaker amplifier
 *
 * The chip has no DSP. The vendor runs its speaker protection in the DSP of the
 * SoC, fed by the current sense stream of the amplifier. Without it nothing
 * limits the temperature and the excursion of the speaker, so this driver starts
 * at the lowest gain and leaves the boost converter off: the output never
 * exceeds the battery voltage.
 *
 * A speaker protection in user space gets more with "Speaker Protected Playback
 * Volume". It has to write that control again and again; when it stops, the
 * watchdog here goes back to the unprotected gain. The module parameter
 * protected_gain sets how far this may go, 0 turns it off.
 *
 * Optimal settings and sequences are from the vendor driver:
 * Copyright (C) 2014-2020 NXP Semiconductors, All Rights Reserved.
 * Copyright 2020 GOODIX
 */

#include <linux/bitfield.h>
#include <linux/delay.h>
#include <linux/devm-helpers.h>
#include <linux/gpio/consumer.h>
#include <linux/i2c.h>
#include <linux/interrupt.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/regmap.h>
#include <linux/workqueue.h>
#include <sound/pcm_params.h>
#include <sound/soc.h>
#include <sound/tlv.h>

#define TFA9873_SYS_CTRL0		0x00
#define TFA9873_PWDN			BIT(0)
#define TFA9873_I2CR			BIT(1)
#define TFA9873_AMPE			BIT(3)
#define TFA9873_DCA			BIT(4)	/* boost converter */
#define TFA9873_SYS_CTRL1		0x01
#define TFA9873_MANSCONF		BIT(2)
#define TFA9873_AUD_CTRL		0x02
#define TFA9873_AUDFS			GENMASK(3, 0)
#define TFA9873_REV			0x03
#define TFA9873_KEY1			0x0f
#define TFA9873_STATUS0			0x10	/* sticky, cleared by reading */
#define TFA9873_CLKS			BIT(6)
#define TFA9873_IRQ_STATUS		0x40
#define TFA9873_IRQ_CLEAR		0x44
#define TFA9873_IRQ_ENABLE		0x48
#define TFA9873_IRQ_VDDS		BIT(0)
#define TFA9873_IRQ_OTDS		BIT(2)
#define TFA9873_IRQ_OCPR		BIT(3)
#define TFA9873_IRQ_UVDS		BIT(4)
#define TFA9873_IRQ_ALL			(TFA9873_IRQ_VDDS | TFA9873_IRQ_OTDS | \
					 TFA9873_IRQ_OCPR | TFA9873_IRQ_UVDS)
#define TFA9873_GAIN			0x5f
#define TFA9873_TDMSPKG_SHIFT		6	/* attenuation from 21 dB, 1 dB steps */
#define TFA9873_TDMSPKG_MASK		GENMASK(9, 6)
#define TFA9873_TDMSPKG_MAX		15
#define TFA9873_KEY2			0xa0
#define TFA9873_MTP_STATUS		0xf0
#define TFA9873_MTPEX			BIT(1)	/* speaker calibrated in the factory */
#define TFA9873_MTP_R25C		0xf5	/* resistance at 25 degrees in mOhm */
#define TFA9873_KEY2_SEED		0xfb

#define TFA9873_PROTECTED_MAX		9	/* 15 dB, the gain of the vendor */
#define TFA9873_WATCHDOG_MS		50

static unsigned int protected_gain;
module_param(protected_gain, uint, 0644);
MODULE_PARM_DESC(protected_gain, "dB above 6 dB that a running speaker protection may use, up to 9 (default 0, off)");

struct tfa9873 {
	struct device *dev;
	struct regmap *regmap;
	unsigned int rev;
	unsigned int audfs;	/* code of the sample rate */
	unsigned int resistance;	/* of the speaker, in mOhm */

	struct mutex lock;		/* protects the fields below */
	struct delayed_work watchdog;
	unsigned int gain;		/* dB above 6 dB, without protection */
	unsigned int protected;		/* the same while protected, 0 = not */
	bool running;
	bool fault;			/* no protected gain until restarted */
};

struct tfa9873_field {
	u8 reg;
	u16 mask;
	u16 val;
};

static const struct regmap_config tfa9873_regmap_config = {
	.reg_bits = 8,
	.val_bits = 16,
	.max_register = 0xff,
};

/* Undocumented settings for the best performance of each silicon revision */
static const struct reg_sequence tfa9873_rev_0a73[] = {
	{ 0x02, 0x0628 }, { 0x4c, 0x00e9 }, { 0x52, 0x17d0 }, { 0x56, 0x0011 },
	{ 0x58, 0x0200 }, { 0x59, 0x0001 }, { 0x5f, 0x0180 }, { 0x61, 0x0183 },
	{ 0x63, 0x055a }, { 0x65, 0x0542 }, { 0x6f, 0x00a3 }, { 0x70, 0xa3fb },
	{ 0x71, 0x007e }, { 0x83, 0x009a }, { 0x84, 0x0211 }, { 0x85, 0x0382 },
	{ 0x8c, 0x0210 }, { 0xd5, 0x0000 },
};

static const struct reg_sequence tfa9873_rev_0b73[] = {
	{ 0x02, 0x0628 }, { 0x61, 0x0183 }, { 0x63, 0x005a }, { 0x6f, 0x0082 },
	{ 0x70, 0xa3eb }, { 0x71, 0x107e }, { 0x73, 0x0187 }, { 0x83, 0x071c },
	{ 0x85, 0x0380 }, { 0xd5, 0x004d },
};

/* Standard I2S with 2 x 32 bits, and the limits of the output stage */
static const struct tfa9873_field tfa9873_fields[] = {
	{ 0x02, GENMASK(10, 5), 0x31 << 5 },	/* delay of the current sense */
	{ 0x04, BIT(8), BIT(8) },		/* synchronize the PLL with FS */
	{ 0x20, GENMASK(4, 1), 1 << 1 },	/* two slots */
	{ 0x20, BIT(6), 0 },			/* sample on the rising edge */
	{ 0x20, BIT(11), BIT(11) },		/* frame starts with FS low */
	{ 0x20, GENMASK(15, 12), 2 << 12 },	/* 64 bit clocks per frame */
	{ 0x21, GENMASK(8, 4), 31 << 4 },	/* slot width */
	{ 0x21, BIT(14), BIT(14) },		/* data one clock after FS */
	{ 0x22, GENMASK(6, 2), 31 << 2 },	/* sample width */
	{ 0x22, GENMASK(10, 9), 0 },		/* drive unused output slots low */
	{ 0x23, BIT(0), BIT(0) },		/* audio input */
	{ 0x23, BIT(3), BIT(3) },		/* current sense output */
	{ 0x23, BIT(4), 0 },			/* no voltage sense output */
	{ 0x26, GENMASK(3, 0), 0 },		/* audio from slot 0 */
	{ 0x26, GENMASK(7, 4), 1 << 4 },	/* boost control from slot 1 */
	{ 0x26, GENMASK(15, 12), 0 },		/* current sense in slot 0 */
	{ 0x27, GENMASK(3, 0), 1 },		/* voltage sense in slot 1 */
	{ 0x54, GENMASK(11, 10), 3 << 10 },	/* output overcurrent reference */
	{ 0x62, GENMASK(15, 14), 1 << 14 },	/* noise mode for all battery levels */
	{ 0x65, GENMASK(5, 0), 1 },		/* threshold of the low power mode */
	{ 0x68, GENMASK(6, 0), 0x4b },		/* sources of the sense output */
	{ 0x6f, BIT(5), 0 },			/* no current sense compensation */
	{ 0x70, GENMASK(3, 0), 9 },		/* boost: coil current limit */
	{ 0x73, GENMASK(8, 7), 3 << 7 },	/* boost: overcurrent reference */
	{ 0x74, GENMASK(8, 4), 0xa << 4 },	/* boost: trip levels */
	{ 0x75, GENMASK(12, 8), 0x10 << 8 },
	{ 0x76, GENMASK(14, 9), 0x2f << 9 },	/* boost: output voltage */
	{ 0x85, BIT(1), 0 },
	{ 0x87, BIT(9), 0 },			/* no DC filter */
	{ TFA9873_GAIN, TFA9873_TDMSPKG_MASK, 15 << TFA9873_TDMSPKG_SHIFT },
	{ TFA9873_SYS_CTRL1, TFA9873_MANSCONF, TFA9873_MANSCONF },
};

static int tfa9873_init(struct tfa9873 *tfa)
{
	unsigned int seed;
	int i, ret;

	ret = regmap_write(tfa->regmap, TFA9873_SYS_CTRL0,
			   TFA9873_I2CR | TFA9873_PWDN);
	if (ret)
		return ret;

	/* Unlock the undocumented registers */
	ret = regmap_write(tfa->regmap, TFA9873_KEY1, 0x5a6b);
	if (ret)
		return ret;
	ret = regmap_read(tfa->regmap, TFA9873_KEY2_SEED, &seed);
	if (ret)
		return ret;
	ret = regmap_write(tfa->regmap, TFA9873_KEY2, seed ^ 0x5a);
	if (ret)
		return ret;

	if (tfa->rev == 0x0a73)
		ret = regmap_multi_reg_write(tfa->regmap, tfa9873_rev_0a73,
					     ARRAY_SIZE(tfa9873_rev_0a73));
	else if (tfa->rev == 0x0b73)
		ret = regmap_multi_reg_write(tfa->regmap, tfa9873_rev_0b73,
					     ARRAY_SIZE(tfa9873_rev_0b73));
	if (ret)
		return ret;

	for (i = 0; i < ARRAY_SIZE(tfa9873_fields); i++) {
		ret = regmap_update_bits(tfa->regmap, tfa9873_fields[i].reg,
					 tfa9873_fields[i].mask,
					 tfa9873_fields[i].val);
		if (ret)
			return ret;
	}

	return regmap_update_bits(tfa->regmap, TFA9873_AUD_CTRL, TFA9873_AUDFS,
				  tfa->audfs);
}

static int tfa9873_write_gain(struct tfa9873 *tfa, unsigned int gain)
{
	return regmap_update_bits(tfa->regmap, TFA9873_GAIN, TFA9873_TDMSPKG_MASK,
				  (TFA9873_TDMSPKG_MAX - gain) << TFA9873_TDMSPKG_SHIFT);
}

/* The boost converter only runs while the gain is protected */
static int tfa9873_protect(struct tfa9873 *tfa, unsigned int gain)
{
	int ret;

	lockdep_assert_held(&tfa->lock);

	if (gain == tfa->protected)
		return 0;

	if (gain && !tfa->protected) {
		ret = regmap_set_bits(tfa->regmap, TFA9873_SYS_CTRL0, TFA9873_DCA);
		if (ret)
			return ret;
	}
	/* let the watchdog clean up if the next write fails */
	tfa->protected = max(tfa->protected, gain);
	ret = tfa9873_write_gain(tfa, gain ?: tfa->gain);
	if (ret)
		return ret;
	if (!gain) {
		ret = regmap_clear_bits(tfa->regmap, TFA9873_SYS_CTRL0, TFA9873_DCA);
		if (ret)
			return ret;
	}
	tfa->protected = gain;

	return 1;
}

static void tfa9873_watchdog(struct work_struct *work)
{
	struct tfa9873 *tfa = container_of(to_delayed_work(work), struct tfa9873,
					   watchdog);

	guard(mutex)(&tfa->lock);
	if (!tfa->protected)
		return;

	dev_warn_ratelimited(tfa->dev, "speaker protection stopped, reducing the gain\n");
	if (tfa9873_protect(tfa, 0) < 0)
		mod_delayed_work(system_highpri_wq, &tfa->watchdog,
				 msecs_to_jiffies(TFA9873_WATCHDOG_MS / 5));
}

static int tfa9873_stop(struct tfa9873 *tfa)
{
	int ret;

	tfa->running = false;
	/* The next stream starts unprotected. If this fails, the watchdog tries again */
	tfa9873_protect(tfa, 0);

	ret = regmap_set_bits(tfa->regmap, TFA9873_SYS_CTRL0, TFA9873_PWDN);
	if (ret)
		return ret;

	return regmap_clear_bits(tfa->regmap, TFA9873_SYS_CTRL0, TFA9873_AMPE);
}

static int tfa9873_start(struct tfa9873 *tfa)
{
	unsigned int val;
	int ret;

	/* The configuration is gone if the supply has dropped */
	ret = regmap_read(tfa->regmap, TFA9873_SYS_CTRL1, &val);
	if (ret)
		return ret;
	if (!(val & TFA9873_MANSCONF)) {
		dev_warn(tfa->dev, "chip was reset, configuring it again\n");
		ret = tfa9873_init(tfa);
		if (ret)
			return ret;
		tfa->protected = 0;
		ret = tfa9873_write_gain(tfa, tfa->gain);
		if (ret)
			return ret;
	}

	ret = regmap_clear_bits(tfa->regmap, TFA9873_SYS_CTRL0, TFA9873_PWDN);
	if (ret)
		return ret;

	/* The PLL locks on the bit clock, which already runs here */
	ret = regmap_read_poll_timeout(tfa->regmap, TFA9873_STATUS0, val,
				       val & TFA9873_CLKS, 500, 50000);
	if (ret) {
		dev_err(tfa->dev, "no stable clock, status 0x%04x\n", val);
		tfa9873_stop(tfa);
		return ret;
	}

	ret = regmap_set_bits(tfa->regmap, TFA9873_IRQ_ENABLE, TFA9873_IRQ_ALL);
	if (ret)
		return ret;

	ret = regmap_set_bits(tfa->regmap, TFA9873_SYS_CTRL0, TFA9873_AMPE);
	if (ret)
		return ret;

	tfa->fault = false;
	tfa->running = true;

	return 0;
}

static int tfa9873_hw_params(struct snd_pcm_substream *substream,
			     struct snd_pcm_hw_params *params,
			     struct snd_soc_dai *dai)
{
	struct tfa9873 *tfa = snd_soc_component_get_drvdata(dai->component);
	unsigned int audfs;

	switch (params_rate(params)) {
	case 8000:
		audfs = 0;
		break;
	case 16000:
		audfs = 3;
		break;
	case 32000:
		audfs = 6;
		break;
	case 48000:
		audfs = 8;
		break;
	default:
		return -EINVAL;
	}
	tfa->audfs = audfs;

	return regmap_update_bits(tfa->regmap, TFA9873_AUD_CTRL, TFA9873_AUDFS,
				  audfs);
}

static int tfa9873_mute_stream(struct snd_soc_dai *dai, int mute, int direction)
{
	struct tfa9873 *tfa = snd_soc_component_get_drvdata(dai->component);

	guard(mutex)(&tfa->lock);

	return mute ? tfa9873_stop(tfa) : tfa9873_start(tfa);
}

static const struct snd_soc_dai_ops tfa9873_dai_ops = {
	.hw_params = tfa9873_hw_params,
	.mute_stream = tfa9873_mute_stream,
	.no_capture_mute = 1,
};

static struct snd_soc_dai_driver tfa9873_dai = {
	.name = "tfa9873-hifi",
	.playback = {
		.stream_name = "Playback",
		.channels_min = 2,
		.channels_max = 2,
		.rates = SNDRV_PCM_RATE_8000 | SNDRV_PCM_RATE_16000 |
			 SNDRV_PCM_RATE_32000 | SNDRV_PCM_RATE_48000,
		.formats = SNDRV_PCM_FMTBIT_S32_LE,
	},
	.ops = &tfa9873_dai_ops,
};

static int tfa9873_gain_get(struct snd_kcontrol *kcontrol,
			    struct snd_ctl_elem_value *ucontrol)
{
	struct tfa9873 *tfa = snd_soc_component_get_drvdata(snd_kcontrol_chip(kcontrol));

	guard(mutex)(&tfa->lock);
	ucontrol->value.integer.value[0] = tfa->gain;

	return 0;
}

static int tfa9873_gain_put(struct snd_kcontrol *kcontrol,
			    struct snd_ctl_elem_value *ucontrol)
{
	struct tfa9873 *tfa = snd_soc_component_get_drvdata(snd_kcontrol_chip(kcontrol));
	struct soc_mixer_control *mc = (struct soc_mixer_control *)kcontrol->private_value;
	long gain = ucontrol->value.integer.value[0];
	int ret;

	if (gain < 0 || gain > mc->max || (mc->platform_max && gain > mc->platform_max))
		return -EINVAL;

	guard(mutex)(&tfa->lock);
	if (gain == tfa->gain)
		return 0;
	if (!tfa->protected) {
		ret = tfa9873_write_gain(tfa, gain);
		if (ret)
			return ret;
	}
	tfa->gain = gain;

	return 1;
}

static int tfa9873_protected_info(struct snd_kcontrol *kcontrol,
				  struct snd_ctl_elem_info *uinfo)
{
	uinfo->type = SNDRV_CTL_ELEM_TYPE_INTEGER;
	uinfo->count = 1;
	uinfo->value.integer.max = min(READ_ONCE(protected_gain), TFA9873_PROTECTED_MAX);

	return 0;
}

static int tfa9873_protected_get(struct snd_kcontrol *kcontrol,
				 struct snd_ctl_elem_value *ucontrol)
{
	struct tfa9873 *tfa = snd_soc_component_get_drvdata(snd_kcontrol_chip(kcontrol));

	guard(mutex)(&tfa->lock);
	ucontrol->value.integer.value[0] = tfa->protected;

	return 0;
}

static int tfa9873_protected_put(struct snd_kcontrol *kcontrol,
				 struct snd_ctl_elem_value *ucontrol)
{
	struct tfa9873 *tfa = snd_soc_component_get_drvdata(snd_kcontrol_chip(kcontrol));
	long gain = ucontrol->value.integer.value[0];

	if (gain < 0 || gain > TFA9873_PROTECTED_MAX)
		return -EINVAL;

	guard(mutex)(&tfa->lock);
	if (gain) {
		if (gain > READ_ONCE(protected_gain))
			return -EPERM;
		if (!tfa->running || tfa->fault)
			return -EAGAIN;
		mod_delayed_work(system_highpri_wq, &tfa->watchdog,
				 msecs_to_jiffies(TFA9873_WATCHDOG_MS));
	}

	return tfa9873_protect(tfa, gain);
}

static int tfa9873_resistance_get(struct snd_kcontrol *kcontrol,
				  struct snd_ctl_elem_value *ucontrol)
{
	struct tfa9873 *tfa = snd_soc_component_get_drvdata(snd_kcontrol_chip(kcontrol));

	ucontrol->value.integer.value[0] = tfa->resistance;

	return 0;
}

static const DECLARE_TLV_DB_SCALE(tfa9873_gain_tlv, 600, 100, 0);

static const struct snd_kcontrol_new tfa9873_controls[] = {
	SOC_SINGLE_EXT_TLV("Speaker Playback Volume", TFA9873_GAIN,
			   TFA9873_TDMSPKG_SHIFT, TFA9873_TDMSPKG_MAX, 1,
			   tfa9873_gain_get, tfa9873_gain_put, tfa9873_gain_tlv),
	{
		.iface = SNDRV_CTL_ELEM_IFACE_MIXER,
		.name = "Speaker Protected Playback Volume",
		.access = SNDRV_CTL_ELEM_ACCESS_READWRITE |
			  SNDRV_CTL_ELEM_ACCESS_VOLATILE |
			  SNDRV_CTL_ELEM_ACCESS_TLV_READ,
		.tlv.p = tfa9873_gain_tlv,
		.info = tfa9873_protected_info,
		.get = tfa9873_protected_get,
		.put = tfa9873_protected_put,
	},
	/* mOhm at 25 degrees */
	SOC_SINGLE_EXT("Speaker Resistance", SND_SOC_NOPM, 0, 9216, 0,
		       tfa9873_resistance_get, NULL),
};

static const struct snd_soc_dapm_widget tfa9873_dapm_widgets[] = {
	SND_SOC_DAPM_OUTPUT("OUT"),
};

static const struct snd_soc_dapm_route tfa9873_dapm_routes[] = {
	{ "OUT", NULL, "Playback" },
};

static const struct snd_soc_component_driver tfa9873_component_driver = {
	.controls = tfa9873_controls,
	.num_controls = ARRAY_SIZE(tfa9873_controls),
	.dapm_widgets = tfa9873_dapm_widgets,
	.num_dapm_widgets = ARRAY_SIZE(tfa9873_dapm_widgets),
	.dapm_routes = tfa9873_dapm_routes,
	.num_dapm_routes = ARRAY_SIZE(tfa9873_dapm_routes),
	.endianness = 1,
};

/* The chip protects itself and recovers alone, all that is left is to tell */
static irqreturn_t tfa9873_irq(int irq, void *data)
{
	struct tfa9873 *tfa = data;
	unsigned int val, status;

	/* The line has to go up in between for the next falling edge */
	regmap_write(tfa->regmap, TFA9873_IRQ_ENABLE, 0);

	if (regmap_read(tfa->regmap, TFA9873_STATUS0, &status) ||
	    regmap_read(tfa->regmap, TFA9873_IRQ_STATUS, &val))
		val = 0;
	val &= TFA9873_IRQ_ALL;
	if (val) {
		regmap_write(tfa->regmap, TFA9873_IRQ_CLEAR, val);
		dev_warn_ratelimited(tfa->dev, "fault:%s%s%s%s, status 0x%04x\n",
				     val & TFA9873_IRQ_VDDS ? " supply" : "",
				     val & TFA9873_IRQ_OTDS ? " temperature" : "",
				     val & TFA9873_IRQ_OCPR ? " overcurrent" : "",
				     val & TFA9873_IRQ_UVDS ? " undervoltage" : "",
				     status);

		guard(mutex)(&tfa->lock);
		tfa->fault = true;
		tfa9873_protect(tfa, 0);
	}

	regmap_write(tfa->regmap, TFA9873_IRQ_ENABLE, TFA9873_IRQ_ALL);

	return val ? IRQ_HANDLED : IRQ_NONE;
}

/* Only read, the driver never writes the MTP */
static int tfa9873_read_calibration(struct tfa9873 *tfa)
{
	unsigned int val;
	int ret;

	tfa->resistance = 7399;	/* what the vendor takes without a calibration */

	ret = regmap_read(tfa->regmap, TFA9873_MTP_STATUS, &val);
	if (ret || !(val & TFA9873_MTPEX))
		return ret;
	ret = regmap_read(tfa->regmap, TFA9873_MTP_R25C, &val);
	if (ret)
		return ret;
	if (val >= 4096 && val <= 9216)
		tfa->resistance = val;

	return 0;
}

static int tfa9873_i2c_probe(struct i2c_client *i2c)
{
	struct device *dev = &i2c->dev;
	struct gpio_desc *reset;
	struct tfa9873 *tfa;
	int ret;

	tfa = devm_kzalloc(dev, sizeof(*tfa), GFP_KERNEL);
	if (!tfa)
		return -ENOMEM;

	tfa->dev = dev;
	tfa->audfs = 8;		/* 48 kHz */
	i2c_set_clientdata(i2c, tfa);

	ret = devm_mutex_init(dev, &tfa->lock);
	if (ret)
		return ret;
	ret = devm_delayed_work_autocancel(dev, &tfa->watchdog, tfa9873_watchdog);
	if (ret)
		return ret;

	tfa->regmap = devm_regmap_init_i2c(i2c, &tfa9873_regmap_config);
	if (IS_ERR(tfa->regmap))
		return dev_err_probe(dev, PTR_ERR(tfa->regmap),
				     "failed to allocate regmap\n");

	reset = devm_gpiod_get_optional(dev, "reset", GPIOD_OUT_HIGH);
	if (IS_ERR(reset))
		return dev_err_probe(dev, PTR_ERR(reset), "no reset GPIO\n");
	if (reset) {
		fsleep(1000);
		gpiod_set_value_cansleep(reset, 0);
		fsleep(1000);
	}

	ret = regmap_read(tfa->regmap, TFA9873_REV, &tfa->rev);
	if (ret)
		return dev_err_probe(dev, ret, "failed to read the revision\n");
	if ((tfa->rev & 0xff) != 0x73)
		return dev_err_probe(dev, -ENODEV, "unknown chip 0x%04x\n",
				     tfa->rev);

	ret = tfa9873_init(tfa);
	if (ret)
		return dev_err_probe(dev, ret, "failed to configure the chip\n");

	ret = tfa9873_read_calibration(tfa);
	if (ret)
		return dev_err_probe(dev, ret, "failed to read the calibration\n");

	if (i2c->irq) {
		ret = devm_request_threaded_irq(dev, i2c->irq, NULL, tfa9873_irq,
						IRQF_ONESHOT, dev_name(dev), tfa);
		if (ret)
			return dev_err_probe(dev, ret, "failed to request IRQ\n");
	}

	return devm_snd_soc_register_component(dev, &tfa9873_component_driver,
					       &tfa9873_dai, 1);
}

static const struct of_device_id tfa9873_of_match[] = {
	{ .compatible = "nxp,tfa9873" },
	{ }
};
MODULE_DEVICE_TABLE(of, tfa9873_of_match);

static const struct i2c_device_id tfa9873_i2c_id[] = {
	{ "tfa9873" },
	{ }
};
MODULE_DEVICE_TABLE(i2c, tfa9873_i2c_id);

static struct i2c_driver tfa9873_i2c_driver = {
	.driver = {
		.name = "tfa9873",
		.of_match_table = tfa9873_of_match,
	},
	.probe = tfa9873_i2c_probe,
	.id_table = tfa9873_i2c_id,
};
module_i2c_driver(tfa9873_i2c_driver);

MODULE_DESCRIPTION("NXP/Goodix TFA9873 amplifier driver");
MODULE_LICENSE("GPL");
