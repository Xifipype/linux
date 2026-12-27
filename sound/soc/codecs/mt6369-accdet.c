// SPDX-License-Identifier: GPL-2.0
/*
 * MediaTek MT6369 accessory detection
 *
 * The ACCDET block of the audio codec biases the microphone line of a headset
 * and compares its voltage with two thresholds. The result tells headphones
 * from headsets, and reports the buttons of the latter.
 *
 * It cannot see the plug itself: on boards with a USB-C audio switch that
 * comes from the port manager, which selects the audio accessory mode.
 *
 * The register values are those of the vendor driver, sound/soc/codecs/
 * mt6369-accdet.c, Copyright (c) 2022 MediaTek Inc.
 */

#include <linux/bitfield.h>
#include <linux/cleanup.h>
#include <linux/delay.h>
#include <linux/iio/consumer.h>
#include <linux/interrupt.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/pm_wakeirq.h>
#include <linux/pm_wakeup.h>
#include <linux/regmap.h>
#include <linux/usb/typec_altmode.h>
#include <linux/usb/typec_mux.h>

#include <sound/jack.h>
#include <sound/soc.h>

#include "mt6369.h"

#define MT6369_AUD_TOP_RST_CON0		0x2319
#define   MT6369_ACCDET_RST		BIT(1)
#define MT6369_AUD_TOP_INT_STATUS0	0x2323
#define   MT6369_INT_ACCDET		BIT(1)

#define MT6369_ACCDET_SW_EN		0x268a
#define   MT6369_ACCDET_EN		BIT(0)
#define   MT6369_ACCDET_SEQ_INIT	BIT(1)
#define   MT6369_ACCDET_INVERTER_EN	BIT(6)
#define MT6369_ACCDET_EINT_CMPMEN	0x268b
#define MT6369_ACCDET_PWM_EN		0x268c
#define MT6369_ACCDET_PWM_WIDTH_L	0x268e
#define MT6369_ACCDET_DEBOUNCE0_L	0x2697
#define MT6369_ACCDET_DEBOUNCE1_L	0x2699
#define MT6369_ACCDET_DEBOUNCE3_L	0x269d
#define MT6369_ACCDET_DEBOUNCE_ADC_L	0x269f
#define MT6369_ACCDET_EINT_DEBOUNCE01	0x26a3
#define MT6369_ACCDET_EINT_DEBOUNCE23	0x26a4
#define MT6369_ACCDET_INVERTER_DEBOUNCE	0x26a5
#define MT6369_ACCDET_CON12		0x2694
#define MT6369_ACCDET_IRQ_STA		0x26a9
#define   MT6369_ACCDET_IRQ		BIT(0)
#define MT6369_ACCDET_IRQ_CLR		0x26aa
#define MT6369_ACCDET_CON35		0x26ab
#define MT6369_ACCDET_CON38		0x26ae
#define MT6369_ACCDET_MEM_IN		0x26b6
#define   MT6369_ACCDET_AB		GENMASK(7, 6)

/* What the two comparators say about the microphone line */
#define MT6369_ACCDET_SHORT		0	/* no microphone or a button */
#define MT6369_ACCDET_MIC		1
#define MT6369_ACCDET_OPEN		3

/* Reference voltage of the AUXADC, which delivers 12 bits */
#define MT6369_AUXADC_VREF_MV		1840
#define MT6369_AUXADC_BITS		12

#define MT6369_JACK_MASK		(SND_JACK_HEADSET | SND_JACK_BTN_0 | \
					 SND_JACK_BTN_1 | SND_JACK_BTN_2)

struct mt6369_accdet {
	struct device *dev;
	struct regmap *regmap;
	struct iio_channel *adc;
	struct mutex lock;		/* the hardware and what follows */
	struct snd_soc_jack *jack;
	unsigned int state;		/* last MT6369_ACCDET_{SHORT,MIC,OPEN} */
	int report;
	bool plugged;
};

static const struct reg_sequence mt6369_accdet_init_seq[] = {
	{ MT6369_AUD_TOP_RST_CON0, MT6369_ACCDET_RST },
	{ MT6369_AUD_TOP_RST_CON0, 0x00 },
	{ MT6369_AUDENC_ANA_CON19, 0x00 },
	/* pulses of the microphone bias: width, threshold, rise, fall */
	{ MT6369_ACCDET_PWM_WIDTH_L, 0xff },
	{ MT6369_ACCDET_PWM_WIDTH_L + 1, 0x04 },
	{ MT6369_ACCDET_PWM_WIDTH_L + 2, 0xff },
	{ MT6369_ACCDET_PWM_WIDTH_L + 3, 0x04 },
	{ MT6369_ACCDET_PWM_WIDTH_L + 4, 0xf0 },
	{ MT6369_ACCDET_PWM_WIDTH_L + 5, 0x81 },
	/* MICBIAS1 at 2.7 V in low power mode, capacitorless microphone */
	{ MT6369_AUDENC_ANA_CON19, 0x74 },
	{ MT6369_AUDENC_ANA_CON21, 0x07 },
	{ MT6369_AUDENC_ANA_CON(24), 0x10 },
	{ MT6369_AUDENC_ANA_CON(32), 0x18 },
	{ MT6369_AUDENC_ANA_CON(25), 0x04 },
	{ MT6369_AUDENC_ANA_CON(31), 0x03 },
	{ MT6369_AUDENC_ANA_CON23, 0x20 },
	{ MT6369_ACCDET_CON12, 0x41 },
	{ MT6369_ACCDET_CON35, 0x27 },
	{ MT6369_ACCDET_EINT_CMPMEN, 0x10 },
	{ MT6369_ACCDET_CON35, 0x2f },
	{ MT6369_ACCDET_CON38, 0x01 },
	{ MT6369_ACCDET_EINT_CMPMEN, 0x00 },
	{ MT6369_ACCDET_PWM_EN, 0x67 },
	{ MT6369_ACCDET_SW_EN, MT6369_ACCDET_INVERTER_EN },
};

/* The time that a state has to last, in periods of 32 kHz */
static void mt6369_accdet_set_debounce(struct mt6369_accdet *accdet,
				       unsigned int reg, u16 val)
{
	regmap_write(accdet->regmap, reg, val & 0xff);
	regmap_write(accdet->regmap, reg + 1, val >> 8);
}

/* After a plug the contacts bounce, buttons are to be reported faster */
static void mt6369_accdet_debounce_plug(struct mt6369_accdet *accdet)
{
	mt6369_accdet_set_debounce(accdet, MT6369_ACCDET_DEBOUNCE0_L, 0x800);
	mt6369_accdet_set_debounce(accdet, MT6369_ACCDET_DEBOUNCE1_L, 0x800);
	mt6369_accdet_set_debounce(accdet, MT6369_ACCDET_DEBOUNCE3_L, 0x20);
}

static void mt6369_accdet_debounce_button(struct mt6369_accdet *accdet)
{
	mt6369_accdet_set_debounce(accdet, MT6369_ACCDET_DEBOUNCE0_L, 0x400);
	mt6369_accdet_set_debounce(accdet, MT6369_ACCDET_DEBOUNCE1_L, 0x800);
	regmap_write(accdet->regmap, MT6369_ACCDET_EINT_DEBOUNCE23, 0x10);
}

/* Reset the detection logic, @enable is what else stays on */
static void mt6369_accdet_start(struct mt6369_accdet *accdet, unsigned int enable)
{
	regmap_write(accdet->regmap, MT6369_ACCDET_SW_EN,
		     enable | MT6369_ACCDET_SEQ_INIT);
	usleep_range(2000, 3000);
	regmap_write(accdet->regmap, MT6369_ACCDET_SW_EN, enable);
	usleep_range(1000, 1500);

	mt6369_accdet_debounce_plug(accdet);
	mt6369_accdet_set_debounce(accdet, MT6369_ACCDET_DEBOUNCE_ADC_L, 0x44);
	regmap_write(accdet->regmap, MT6369_ACCDET_EINT_DEBOUNCE01, 0x35);
	regmap_write(accdet->regmap, MT6369_ACCDET_INVERTER_DEBOUNCE, 0x0e);
}

static void mt6369_accdet_ack(struct mt6369_accdet *accdet)
{
	unsigned int val;

	regmap_read_poll_timeout(accdet->regmap, MT6369_ACCDET_IRQ_STA, val,
				 !(val & MT6369_ACCDET_IRQ), 10, 400);
	regmap_write(accdet->regmap, MT6369_ACCDET_IRQ_CLR, 0);
	regmap_write(accdet->regmap, MT6369_AUD_TOP_INT_STATUS0,
		     MT6369_INT_ACCDET);
}

static void mt6369_accdet_report(struct mt6369_accdet *accdet, int report)
{
	accdet->report = report;
	if (accdet->jack)
		snd_soc_jack_report(accdet->jack, report, MT6369_JACK_MASK);
}

/* A button puts its resistor across the microphone */
static int mt6369_accdet_read_button(struct mt6369_accdet *accdet)
{
	int val;

	if (!accdet->adc || iio_read_channel_raw(accdet->adc, &val) < 0)
		return 0;

	val = (val * MT6369_AUXADC_VREF_MV) >> MT6369_AUXADC_BITS;
	if (val < 80)
		return SND_JACK_BTN_0;
	if (val < 220)
		return SND_JACK_BTN_2;
	if (val < 400)
		return SND_JACK_BTN_1;

	return 0;
}

static irqreturn_t mt6369_accdet_irq(int irq, void *data)
{
	struct mt6369_accdet *accdet = data;
	unsigned int val, state;
	int button = 0;

	guard(mutex)(&accdet->lock);

	if (regmap_read(accdet->regmap, MT6369_ACCDET_IRQ_STA, &val) ||
	    !(val & MT6369_ACCDET_IRQ))
		return IRQ_NONE;

	regmap_write(accdet->regmap, MT6369_ACCDET_IRQ_CLR, MT6369_ACCDET_IRQ);
	/* the button may be released any time */
	if (accdet->state == MT6369_ACCDET_MIC)
		button = mt6369_accdet_read_button(accdet);
	mt6369_accdet_ack(accdet);

	if (!READ_ONCE(accdet->plugged) ||
	    regmap_read(accdet->regmap, MT6369_ACCDET_MEM_IN, &val))
		return IRQ_HANDLED;

	state = FIELD_GET(MT6369_ACCDET_AB, val);

	if (state == MT6369_ACCDET_SHORT && accdet->state == MT6369_ACCDET_MIC) {
		/* a plug that is pulled out looks like a button for a moment */
		usleep_range(10000, 12000);
		if (READ_ONCE(accdet->plugged))
			mt6369_accdet_report(accdet, SND_JACK_HEADSET | button);
	} else if (state == MT6369_ACCDET_SHORT &&
		   accdet->state == MT6369_ACCDET_OPEN) {
		regmap_write(accdet->regmap, MT6369_ACCDET_EINT_DEBOUNCE23, 0x50);
		mt6369_accdet_report(accdet, SND_JACK_HEADPHONE);
	} else if (state == MT6369_ACCDET_MIC) {
		if (accdet->report & ~SND_JACK_HEADSET)
			usleep_range(10000, 12000);
		mt6369_accdet_debounce_button(accdet);
		if (READ_ONCE(accdet->plugged))
			mt6369_accdet_report(accdet, SND_JACK_HEADSET);
	}
	/*
	 * An open line does not mean that the plug is gone, the headset may
	 * also have a switch that disconnects the microphone.
	 */

	accdet->state = state;

	return IRQ_HANDLED;
}

static int mt6369_accdet_mux_set(struct typec_mux_dev *mux,
				 struct typec_mux_state *state)
{
	struct mt6369_accdet *accdet = typec_mux_get_drvdata(mux);
	bool plugged = state->mode == TYPEC_MODE_AUDIO;

	if (plugged == accdet->plugged)
		return 0;

	/* Read without the lock, to stop a report that is on its way */
	WRITE_ONCE(accdet->plugged, plugged);

	guard(mutex)(&accdet->lock);

	accdet->state = MT6369_ACCDET_OPEN;
	if (plugged) {
		mt6369_accdet_start(accdet, MT6369_ACCDET_INVERTER_EN);
		regmap_write(accdet->regmap, MT6369_ACCDET_SW_EN,
			     MT6369_ACCDET_INVERTER_EN | MT6369_ACCDET_EN);
	} else {
		regmap_write(accdet->regmap, MT6369_ACCDET_SW_EN,
			     MT6369_ACCDET_INVERTER_EN);
		regmap_write(accdet->regmap, MT6369_ACCDET_IRQ_CLR,
			     MT6369_ACCDET_IRQ);
		usleep_range(200, 250);
		mt6369_accdet_ack(accdet);
		mt6369_accdet_debounce_plug(accdet);
		mt6369_accdet_report(accdet, 0);
	}

	return 0;
}

int mt6369_accdet_set_jack(struct mt6369_accdet *accdet,
			   struct snd_soc_jack *jack)
{
	struct iio_channel *adc;

	/*
	 * Not in mt6369_accdet_init(), because the USB port waits for the mux
	 * and should not have to wait for the ADC as well.
	 */
	if (jack && !accdet->adc) {
		adc = devm_iio_channel_get(accdet->dev, "accdet");
		if (IS_ERR(adc))
			return PTR_ERR(adc);
		accdet->adc = adc;
	}

	guard(mutex)(&accdet->lock);

	accdet->jack = jack;
	mt6369_accdet_report(accdet, accdet->report);

	return 0;
}

static void mt6369_accdet_unregister_mux(void *mux)
{
	typec_mux_unregister(mux);
}

/* Returns NULL if the board has no headset connector */
struct mt6369_accdet *mt6369_accdet_init(struct platform_device *pdev,
					 struct regmap *regmap)
{
	struct typec_mux_desc desc = {
		.fwnode = dev_fwnode(&pdev->dev),
		.set = mt6369_accdet_mux_set,
	};
	struct device *dev = &pdev->dev;
	struct mt6369_accdet *accdet;
	struct typec_mux_dev *mux;
	int irq, ret;

	if (!of_property_present(dev->of_node, "mode-switch"))
		return NULL;

	accdet = devm_kzalloc(dev, sizeof(*accdet), GFP_KERNEL);
	if (!accdet)
		return ERR_PTR(-ENOMEM);

	accdet->dev = dev;
	accdet->regmap = regmap;
	accdet->state = MT6369_ACCDET_OPEN;
	ret = devm_mutex_init(dev, &accdet->lock);
	if (ret)
		return ERR_PTR(ret);

	irq = platform_get_irq(pdev, 0);
	if (irq < 0)
		return ERR_PTR(irq);

	mt6369_accdet_start(accdet, 0);
	regmap_write(regmap, MT6369_ACCDET_EINT_DEBOUNCE23, 0x50);
	ret = regmap_multi_reg_write(regmap, mt6369_accdet_init_seq,
				     ARRAY_SIZE(mt6369_accdet_init_seq));
	if (ret)
		return ERR_PTR(ret);

	ret = devm_request_threaded_irq(dev, irq, NULL, mt6369_accdet_irq,
					IRQF_ONESHOT, "mt6369-accdet", accdet);
	if (ret)
		return ERR_PTR(ret);

	/* The buttons work while the system sleeps */
	device_init_wakeup(dev, true);
	ret = devm_pm_set_wake_irq(dev, irq);
	if (ret)
		return ERR_PTR(ret);

	desc.drvdata = accdet;
	mux = typec_mux_register(dev, &desc);
	if (IS_ERR(mux))
		return ERR_CAST(mux);

	ret = devm_add_action_or_reset(dev, mt6369_accdet_unregister_mux, mux);
	if (ret)
		return ERR_PTR(ret);

	return accdet;
}
