// SPDX-License-Identifier: GPL-2.0
/*
 * MediaTek MT6369 ALSA SoC audio codec driver
 *
 * Copyright (c) 2026 Jan Benedikt <karagos01@gmail.com>
 *
 * The MT6369 is the audio codec inside the MT6369 SPMI sub-PMIC. It is a close
 * relative of the MT6359 codec (same downlink/output topology) but is reached
 * over SPMI with single-byte registers, so it has its own register map.
 *
 * The supplies and their order are those of the vendor driver.
 */

#include <linux/mfd/mt6685.h>
#include <linux/mod_devicetable.h>
#include <linux/module.h>
#include <linux/platform_device.h>
#include <linux/regmap.h>

#include <sound/soc.h>
#include <sound/soc-dapm.h>
#include <sound/tlv.h>

#include "mt6369.h"

struct mt6369_priv {
	struct device *dev;
	struct regmap *regmap;
	struct mt6369_accdet *accdet;	/* NULL without a headset connector */
	bool ul_active;		/* capture (uplink) stream powered */
	bool spk_on;		/* lineout analog output stage powered */
	bool rcv_on;		/* receiver analog output stage powered */
	bool hp_on;		/* headphone analog output stage powered */
	bool mic_muted;		/* "Mic Capture Switch" off */
	bool mic_headset;	/* "Mic Source" is the headset */
	unsigned int lineout_gain;	/* LOL analog gain (ANA_CON129), 0..0x12 */
	unsigned int rcv_gain;	/* receiver analog gain (ANA_CON133), 0..0x12 */
	unsigned int hp_gain;	/* headphone analog gain (ANA_CON131/132), 0..0x12 */
	unsigned int pga_gain;	/* mic preamp gain (ANA_CON1, CON3), 0..5 */
};

/*
 * Zero-crossing detector. device: 2 = receiver, 1 = line-out, else headphone.
 * Recovered from the stock driver's zcd_enable().
 */
static void mt6369_zcd_enable(struct mt6369_priv *priv, bool enable, int device)
{
	if (!enable) {
		regmap_update_bits(priv->regmap, MT6369_AUDDEC_ANA_CON20, 0x7, 0x4);
		regmap_write(priv->regmap, MT6369_AUDDEC_ANA_CON128, 0x0);
		return;
	}

	if (device != 2)
		device = (device != 1);

	regmap_update_bits(priv->regmap, MT6369_AUDDEC_ANA_CON20, 0x7, device);
	regmap_update_bits(priv->regmap, MT6369_AUDDEC_ANA_CON128, 0x40, 0x0);
	regmap_update_bits(priv->regmap, MT6369_AUDDEC_ANA_CON128, 0x30, 0x0);
	regmap_update_bits(priv->regmap, MT6369_AUDDEC_ANA_CON128, 0xe, 0xa);
	regmap_update_bits(priv->regmap, MT6369_AUDDEC_ANA_CON128, 0x1, 0x1);
}

/* Negative charge pump of the outputs. From mt_ncp_event(). */
static int mt_ncp_event(struct snd_soc_dapm_widget *w,
			struct snd_kcontrol *kcontrol, int event)
{
	struct snd_soc_component *cmpnt = snd_soc_dapm_to_component(w->dapm);
	struct mt6369_priv *priv = snd_soc_component_get_drvdata(cmpnt);
	struct regmap *regmap = priv->regmap;

	switch (event) {
	case SND_SOC_DAPM_PRE_PMU:
		/* 26 MHz / 43 = 604 kHz, 100 us soft start */
		regmap_update_bits(regmap, MT6369_AUDNCP_CLKDIV_CON1, 0x1, 0x1);
		regmap_write(regmap, MT6369_AUDNCP_CLKDIV_CON2, 0x2c);
		regmap_update_bits(regmap, MT6369_AUDNCP_CLKDIV_CON0, 0x1, 0x1);
		regmap_update_bits(regmap, MT6369_AUDNCP_CLKDIV_CON4, 0x3, 0x3);
		regmap_update_bits(regmap, MT6369_AUDNCP_CLKDIV_CON3, 0x1, 0x0);
		usleep_range(250, 270);
		break;
	case SND_SOC_DAPM_POST_PMD:
		regmap_update_bits(regmap, MT6369_AUDNCP_CLKDIV_CON3, 0x1, 0x1);
		regmap_update_bits(regmap, MT6369_AUDNCP_CLKDIV_CON1, 0x1, 0x0);
		break;
	}

	return 0;
}

/* Reference, LDOs and bias current of the outputs. */
static int mt_dl_power_event(struct snd_soc_dapm_widget *w,
			     struct snd_kcontrol *kcontrol, int event)
{
	struct snd_soc_component *cmpnt = snd_soc_dapm_to_component(w->dapm);
	struct mt6369_priv *priv = snd_soc_component_get_drvdata(cmpnt);
	struct regmap *regmap = priv->regmap;

	switch (event) {
	case SND_SOC_DAPM_PRE_PMU:
		/* Reduce the ESD resistance of AU_REFN. */
		regmap_update_bits(regmap, MT6369_AUDDEC_ANA_CON5, 0x1, 0x1);
		usleep_range(250, 270);

		/* Cap-less LDOs (1.5 V), the remote sense first. */
		regmap_update_bits(regmap, MT6369_AUDDEC_ANA_CON26, 0x10, 0x10);
		regmap_update_bits(regmap, MT6369_AUDDEC_ANA_CON25, 0x40, 0x40);
		regmap_update_bits(regmap, MT6369_AUDDEC_ANA_CON25, 0x04, 0x04);
		regmap_update_bits(regmap, MT6369_AUDDEC_ANA_CON25, 0x10, 0x10);
		regmap_update_bits(regmap, MT6369_AUDDEC_ANA_CON25, 0x01, 0x01);

		/* NV regulator (-1.2 V). */
		regmap_update_bits(regmap, MT6369_AUDDEC_ANA_CON27, 0x1, 0x1);
		usleep_range(100, 120);

		regmap_update_bits(regmap, MT6369_AUDDEC_ANA_CON22, 0x10, 0x0);
		break;
	case SND_SOC_DAPM_POST_PMD:
		regmap_update_bits(regmap, MT6369_AUDDEC_ANA_CON22, 0x10, 0x10);
		regmap_update_bits(regmap, MT6369_AUDDEC_ANA_CON27, 0x1, 0x0);
		regmap_update_bits(regmap, MT6369_AUDDEC_ANA_CON25, 0x01, 0x0);
		regmap_update_bits(regmap, MT6369_AUDDEC_ANA_CON25, 0x10, 0x0);
		regmap_update_bits(regmap, MT6369_AUDDEC_ANA_CON25, 0x04, 0x0);
		regmap_update_bits(regmap, MT6369_AUDDEC_ANA_CON25, 0x40, 0x0);
		regmap_update_bits(regmap, MT6369_AUDDEC_ANA_CON26, 0x10, 0x0);
		regmap_update_bits(regmap, MT6369_AUDDEC_ANA_CON5, 0x1, 0x0);
		break;
	}

	return 0;
}

/* Bias currents: ZCD 4 uA, receiver, headphone and lineout 5 uA. */
static void mt6369_output_bias(struct regmap *regmap)
{
	regmap_update_bits(regmap, MT6369_AUDDEC_ANA_CON23, 0xc0, 0x40);
	regmap_update_bits(regmap, MT6369_AUDDEC_ANA_CON23, 0xc, 0x4);
	regmap_update_bits(regmap, MT6369_AUDDEC_ANA_CON23, 0x3, 0x1);
	regmap_update_bits(regmap, MT6369_AUDDEC_ANA_CON23, 0x30, 0x10);
}

/* Downlink earpiece (receiver) analog output. Recovered from mt_rcv_event(). */
static int mt_rcv_event(struct snd_soc_dapm_widget *w,
			struct snd_kcontrol *kcontrol, int event)
{
	struct snd_soc_component *cmpnt = snd_soc_dapm_to_component(w->dapm);
	struct mt6369_priv *priv = snd_soc_component_get_drvdata(cmpnt);
	struct regmap *regmap = priv->regmap;

	switch (event) {
	case SND_SOC_DAPM_PRE_PMU:
		/* The headphone output restores it when it goes off. */
		regmap_update_bits(regmap, MT6369_AUDDEC_ANA_CON5, 0x1, 0x1);
		/* Receiver bias. */
		regmap_update_bits(regmap, MT6369_AUDDEC_ANA_CON10, 0x10, 0x10);
		regmap_update_bits(regmap, MT6369_AUDDEC_ANA_CON21, 0x70, 0x20);
		mt6369_output_bias(regmap);

		/* Enable the receiver amplifier. */
		regmap_write(regmap, MT6369_AUDDEC_ANA_CON10, 0x90);
		regmap_write(regmap, MT6369_AUDDEC_ANA_CON17, 0x0);
		regmap_write(regmap, MT6369_AUDDEC_ANA_CON18, 0x0);
		regmap_write(regmap, MT6369_AUDDEC_ANA_CON19, 0x0);
		regmap_write(regmap, MT6369_AUDDEC_ANA_CON10, 0x92);
		regmap_write(regmap, MT6369_AUDDEC_ANA_CON10, 0x93);

		/* Receiver playback gain and output switch. The idle value only
		 * applies on power-down; using it here would keep the output
		 * muted while playing.
		 */
		regmap_write(regmap, MT6369_AUDDEC_ANA_CON133, priv->rcv_gain);
		regmap_update_bits(regmap, MT6369_AUDDEC_ANA_CON24, 0x1, 0x1);
		regmap_update_bits(regmap, MT6369_AUDDEC_ANA_CON0, 0x9, 0x9);
		regmap_write(regmap, MT6369_AUDDEC_ANA_CON16, 0x1);
		regmap_update_bits(regmap, MT6369_AUDDEC_ANA_CON10, 0xc, 0x8);

		mt6369_zcd_enable(priv, true, 2);
		priv->rcv_on = true;
		break;

	case SND_SOC_DAPM_PRE_PMD:
		priv->rcv_on = false;
		regmap_update_bits(regmap, MT6369_AUDDEC_ANA_CON10, 0xc, 0x0);
		regmap_update_bits(regmap, MT6369_AUDDEC_ANA_CON0, 0x9, 0x0);
		regmap_update_bits(regmap, MT6369_AUDDEC_ANA_CON24, 0x1, 0x0);
		regmap_write(regmap, MT6369_AUDDEC_ANA_CON133, MT6369_HPGAIN_IDLE);
		regmap_update_bits(regmap, MT6369_AUDDEC_ANA_CON10, 0x1, 0x0);
		regmap_update_bits(regmap, MT6369_AUDDEC_ANA_CON10, 0x2, 0x0);
		mt6369_zcd_enable(priv, false, 2);
		break;
	}

	return 0;
}

#define MT6369_DL_GAIN_N_10DB	0x12
#define MT6369_DL_GAIN_MUTE	0x1f

/* Pull HPL/HPR down to AVSS28_AUD, stepped, to avoid a turn-on pop. */
static void mt6369_hp_pull_down(struct regmap *regmap, bool enable)
{
	int i;

	if (enable)
		for (i = 0x0; i <= 0x7; i++) {
			regmap_update_bits(regmap, MT6369_AUDDEC_ANA_CON8, 0x7, i);
			usleep_range(100, 150);
		}
	else
		for (i = 0x7; i >= 0x0; i--) {
			regmap_update_bits(regmap, MT6369_AUDDEC_ANA_CON8, 0x7, i);
			usleep_range(100, 150);
		}
}

/* Ramp the HPL/HPR main output stage drive strength (CON3). */
static void mt6369_hp_main_output_ramp(struct regmap *regmap, bool up)
{
	int i, stage;

	for (i = 0; i <= 7; i++) {
		stage = up ? i : 7 - i;
		regmap_update_bits(regmap, MT6369_AUDDEC_ANA_CON3, 0x7, stage);
		regmap_update_bits(regmap, MT6369_AUDDEC_ANA_CON3, 0x70,
				   stage << 4);
		usleep_range(100, 120);
	}
}

/* Ramp the HP aux feedback-loop gain (CON17 bits 4-7). */
static void mt6369_hp_aux_fbloop_ramp(struct regmap *regmap, bool up)
{
	int i, stage;

	for (i = 0; i <= 0xf; i++) {
		stage = up ? i : 0xf - i;
		regmap_update_bits(regmap, MT6369_AUDDEC_ANA_CON17, 0xf0,
				   stage << 4);
		usleep_range(100, 120);
	}
}

/* Change the gain of both headphone channels in steps of 1 dB. */
static void mt6369_hp_gain_ramp(struct regmap *regmap, unsigned int from,
				unsigned int to)
{
	while (from != to) {
		from += from < to ? 1 : -1;
		regmap_write(regmap, MT6369_AUDDEC_ANA_CON131, from);
		regmap_write(regmap, MT6369_AUDDEC_ANA_CON132, from);
		usleep_range(100, 120);
	}
}

/*
 * Headphone analog output. The auxiliary output stage takes the output over
 * while the main one is switched, and both are pulled to ground meanwhile, so
 * that there is no pop. From mtk_hp_enable() and mtk_hp_disable().
 */
static int mt_hp_event(struct snd_soc_dapm_widget *w,
		       struct snd_kcontrol *kcontrol, int event)
{
	struct snd_soc_component *cmpnt = snd_soc_dapm_to_component(w->dapm);
	struct mt6369_priv *priv = snd_soc_component_get_drvdata(cmpnt);
	struct regmap *regmap = priv->regmap;

	switch (event) {
	case SND_SOC_DAPM_PRE_PMU:
		regmap_update_bits(regmap, MT6369_AUDDEC_ANA_CON5, 0x1, 0x1);
		regmap_write(regmap, MT6369_AUDDEC_ANA_CON131, MT6369_DL_GAIN_N_10DB);
		regmap_write(regmap, MT6369_AUDDEC_ANA_CON132, MT6369_DL_GAIN_N_10DB);
		/* DC offset trim, not calibrated */
		regmap_write(regmap, MT6369_AUDDEC_ANA_CON7, 0x10);
		regmap_write(regmap, MT6369_AUDDEC_ANA_CON6, 0x00);

		mt6369_hp_pull_down(regmap, true);
		/* Release the reset of the main CMFB. */
		regmap_update_bits(regmap, MT6369_AUDDEC_ANA_CON8, 0x40, 0x40);
		mt6369_zcd_enable(priv, true, 5);
		/* Muxes open, short-circuit protection off. */
		regmap_write(regmap, MT6369_AUDDEC_ANA_CON1, 0x30);
		regmap_update_bits(regmap, MT6369_AUDDEC_ANA_CON21, 0x7, 0x2);
		mt6369_output_bias(regmap);
		/* HPP/N stability enhancement. */
		regmap_write(regmap, MT6369_AUDDEC_ANA_CON4, 0x33);

		/* Aux output stage, its feedback loop and its CMFB. */
		regmap_write(regmap, MT6369_AUDDEC_ANA_CON2, 0x0c);
		regmap_write(regmap, MT6369_AUDDEC_ANA_CON2, 0x3c);
		regmap_write(regmap, MT6369_AUDDEC_ANA_CON17, 0x0c);
		/* Driver bias and core. */
		regmap_update_bits(regmap, MT6369_AUDDEC_ANA_CON0, 0xc0, 0xc0);
		regmap_update_bits(regmap, MT6369_AUDDEC_ANA_CON0, 0x30, 0x30);
		/* Short the main to the aux output, change over the CMFB. */
		regmap_write(regmap, MT6369_AUDDEC_ANA_CON2, 0xfc);
		regmap_write(regmap, MT6369_AUDDEC_ANA_CON17, 0x0e);
		regmap_write(regmap, MT6369_AUDDEC_ANA_CON17, 0x02);
		regmap_write(regmap, MT6369_AUDDEC_ANA_CON18, 0x00);
		regmap_write(regmap, MT6369_AUDDEC_ANA_CON19, 0x00);
		/* Main output stage. */
		regmap_write(regmap, MT6369_AUDDEC_ANA_CON2, 0xff);
		mt6369_hp_main_output_ramp(regmap, true);
		mt6369_hp_aux_fbloop_ramp(regmap, true);
		regmap_write(regmap, MT6369_AUDDEC_ANA_CON2, 0xcf);
		mt6369_hp_gain_ramp(regmap, MT6369_DL_GAIN_N_10DB, priv->hp_gain);
		/* Aux output stage off, separate the two. */
		regmap_write(regmap, MT6369_AUDDEC_ANA_CON2, 0xc3);
		regmap_write(regmap, MT6369_AUDDEC_ANA_CON2, 0x03);
		usleep_range(100, 120);

		/* Decoder clock, both DACs, low-noise mode. */
		regmap_update_bits(regmap, MT6369_AUDDEC_ANA_CON24, 0x1, 0x1);
		regmap_update_bits(regmap, MT6369_AUDDEC_ANA_CON0, 0xf, 0xf);
		regmap_update_bits(regmap, MT6369_AUDDEC_ANA_CON16, 0x1, 0x1);
		usleep_range(100, 120);
		/* Connect HPL to DACL and HPR to DACR. */
		regmap_update_bits(regmap, MT6369_AUDDEC_ANA_CON1, 0x3, 0x2);
		regmap_update_bits(regmap, MT6369_AUDDEC_ANA_CON1, 0xc, 0x8);
		mt6369_hp_pull_down(regmap, false);
		priv->hp_on = true;
		break;

	case SND_SOC_DAPM_PRE_PMD:
		priv->hp_on = false;
		mt6369_hp_pull_down(regmap, true);
		regmap_update_bits(regmap, MT6369_AUDDEC_ANA_CON1, 0xf, 0x0);
		regmap_update_bits(regmap, MT6369_AUDDEC_ANA_CON16, 0x1, 0x0);
		regmap_update_bits(regmap, MT6369_AUDDEC_ANA_CON0, 0xf, 0x0);
		regmap_update_bits(regmap, MT6369_AUDDEC_ANA_CON24, 0x1, 0x0);

		regmap_write(regmap, MT6369_AUDDEC_ANA_CON2, 0xc3);
		regmap_write(regmap, MT6369_AUDDEC_ANA_CON2, 0xcf);
		mt6369_hp_gain_ramp(regmap, priv->hp_gain, MT6369_DL_GAIN_N_10DB);
		regmap_write(regmap, MT6369_AUDDEC_ANA_CON17, 0xf2);
		regmap_write(regmap, MT6369_AUDDEC_ANA_CON2, 0xff);
		mt6369_hp_aux_fbloop_ramp(regmap, false);
		mt6369_hp_main_output_ramp(regmap, false);
		regmap_update_bits(regmap, MT6369_AUDDEC_ANA_CON2, 0x3, 0x0);
		regmap_write(regmap, MT6369_AUDDEC_ANA_CON17, 0x0e);
		regmap_write(regmap, MT6369_AUDDEC_ANA_CON17, 0x0c);
		regmap_update_bits(regmap, MT6369_AUDDEC_ANA_CON2, 0xc0, 0x0);
		regmap_update_bits(regmap, MT6369_AUDDEC_ANA_CON0, 0x30, 0x0);
		regmap_update_bits(regmap, MT6369_AUDDEC_ANA_CON0, 0xc0, 0x0);
		regmap_write(regmap, MT6369_AUDDEC_ANA_CON17, 0x00);
		regmap_update_bits(regmap, MT6369_AUDDEC_ANA_CON2, 0x30, 0x0);
		regmap_update_bits(regmap, MT6369_AUDDEC_ANA_CON2, 0x0c, 0x0);
		mt6369_zcd_enable(priv, false, 5);
		regmap_write(regmap, MT6369_AUDDEC_ANA_CON131, MT6369_DL_GAIN_MUTE);
		regmap_write(regmap, MT6369_AUDDEC_ANA_CON132, MT6369_DL_GAIN_MUTE);
		/* Back to the normal ESD resistance of AU_REFN. */
		regmap_update_bits(regmap, MT6369_AUDDEC_ANA_CON5, 0x1, 0x0);
		regmap_update_bits(regmap, MT6369_AUDDEC_ANA_CON8, 0x40, 0x0);
		mt6369_hp_pull_down(regmap, false);
		regmap_write(regmap, MT6369_AUDDEC_ANA_CON6, 0x00);
		regmap_write(regmap, MT6369_AUDDEC_ANA_CON7, 0x00);
		break;
	}

	return 0;
}

/*
 * Loudspeaker analog output: DACL/DACR -> headphone (HP) output stage in
 * "LoudSPK" mode (HP main path routed through the lineout driver), which on
 * this board feeds the external aw87xxx boost amplifiers. Ported from the
 * stock mt6369 HP/HPSPK enable sequence (charge-pump NCP, cap-less LDOs, HP
 * aux/main output ramps, then the LO sub-stage) with a fixed conservative
 * -10 dB analog gain; the full headphone volume/impedance/trim machinery is
 * omitted since the output only drives an external amplifier.
 */
static void mt6369_spk_enable(struct mt6369_priv *priv)
{
	struct regmap *regmap = priv->regmap;

	/* Disable ZCD (ZCD_CON0 == ANA_CON128). */
	regmap_write(regmap, MT6369_AUDDEC_ANA_CON128, 0x0);

	/*
	 * Lineout (LO) output path, driving the LINEOUT pins directly (this is
	 * the alternative to the HP/LoudSPK route; the external amp may tap the
	 * lineout rather than the headphone output). CON12 bit4 disables LO
	 * short-circuit protection, DR bias 6uA (CON22), LO/ZCD IBIAS (CON23).
	 */
	regmap_update_bits(regmap, MT6369_AUDDEC_ANA_CON12, 0x10, 0x10);
	regmap_update_bits(regmap, MT6369_AUDDEC_ANA_CON22, 0x7, 0x2);
	regmap_update_bits(regmap, MT6369_AUDDEC_ANA_CON23, 0xc0, 0x40);
	regmap_update_bits(regmap, MT6369_AUDDEC_ANA_CON23, 0x30, 0x10);

	/* LO STB enhance + CMFB/cap-size defaults. */
	regmap_write(regmap, MT6369_AUDDEC_ANA_CON13, 0x1);
	regmap_write(regmap, MT6369_AUDDEC_ANA_CON17, 0x0);
	regmap_write(regmap, MT6369_AUDDEC_ANA_CON18, 0x0);
	regmap_write(regmap, MT6369_AUDDEC_ANA_CON19, 0x0);

	/* Enable LO driver bias then core circuits. */
	regmap_write(regmap, MT6369_AUDDEC_ANA_CON12, 0x12);
	regmap_write(regmap, MT6369_AUDDEC_ANA_CON12, 0x13);

	/*
	 * Lineout gain (ZCD_CON1/2 == ANA_CON129/130). LOL (CON129) feeds the
	 * loudspeaker aw87565 and is the "Lineout Playback Volume" control;
	 * apply the user-selected value (default 0x09 == -1 dB, matching the
	 * stock speaker playback state). LOR (CON130) is unused on this board.
	 */
	regmap_write(regmap, MT6369_AUDDEC_ANA_CON129, priv->lineout_gain);
	regmap_write(regmap, MT6369_AUDDEC_ANA_CON130, 0x00);

	/* Decoder clock, audio DAC R, low-noise mode. */
	regmap_update_bits(regmap, MT6369_AUDDEC_ANA_CON24, 0x1, 0x1);
	regmap_update_bits(regmap, MT6369_AUDDEC_ANA_CON0, 0x6, 0x6);
	regmap_write(regmap, MT6369_AUDDEC_ANA_CON16, 0x1);
	usleep_range(100, 120);

	/* Switch the LOL mux to DAC R (CON12 bits[3:2] = 1). */
	regmap_update_bits(regmap, MT6369_AUDDEC_ANA_CON12, 0xc, 0x4);
}

static void mt6369_spk_disable(struct regmap *regmap)
{
	/* LOL mux open, DAC R off, decoder clock off. */
	regmap_update_bits(regmap, MT6369_AUDDEC_ANA_CON12, 0xc, 0x0);
	regmap_update_bits(regmap, MT6369_AUDDEC_ANA_CON0, 0x6, 0x0);
	regmap_update_bits(regmap, MT6369_AUDDEC_ANA_CON24, 0x1, 0x0);

	/* Mute LO gain, then power down the LO driver core and bias. */
	regmap_write(regmap, MT6369_AUDDEC_ANA_CON129, MT6369_DL_GAIN_MUTE);
	regmap_write(regmap, MT6369_AUDDEC_ANA_CON130, MT6369_DL_GAIN_MUTE);
	regmap_update_bits(regmap, MT6369_AUDDEC_ANA_CON12, 0x1, 0x0);
	regmap_update_bits(regmap, MT6369_AUDDEC_ANA_CON12, 0x2, 0x0);

	/* Disable ZCD. */
	regmap_write(regmap, MT6369_AUDDEC_ANA_CON128, 0x0);
}

/* Loudspeaker (HP/LO) analog output driver. */
static int mt_spk_event(struct snd_soc_dapm_widget *w,
			struct snd_kcontrol *kcontrol, int event)
{
	struct snd_soc_component *cmpnt = snd_soc_dapm_to_component(w->dapm);
	struct mt6369_priv *priv = snd_soc_component_get_drvdata(cmpnt);

	switch (event) {
	case SND_SOC_DAPM_PRE_PMU:
		mt6369_spk_enable(priv);
		priv->spk_on = true;
		break;
	case SND_SOC_DAPM_POST_PMD:
		priv->spk_on = false;
		mt6369_spk_disable(priv->regmap);
		break;
	}

	return 0;
}

/* Configure the MTKAIF downlink GPIO pins. From mt6369_set_playback_gpio(). */
static void mt6369_set_playback_gpio(struct mt6369_priv *priv)
{
	struct regmap *regmap = priv->regmap;
	unsigned int val = 0;

	regmap_read(regmap, MT6369_GPIO_MODE4, &val);
	if ((val & 0x38) != 0x8) {
		regmap_write(regmap, MT6369_GPIO_MODE0_CLR, 0x38);
		regmap_write(regmap, MT6369_GPIO_MODE0_SET, 0x8);
	}
	regmap_write(regmap, MT6369_GPIO_MODE1_CLR, 0x3f);
	regmap_write(regmap, MT6369_GPIO_MODE1_SET, 0x9);
	regmap_write(regmap, MT6369_GPIO_MODE2_CLR, 0x7);
	regmap_write(regmap, MT6369_GPIO_MODE2_SET, 0x1);
}

/* Downlink MTKAIF GPIO supply. From mt_dl_gpio_event(). */
static int mt_dl_gpio_event(struct snd_soc_dapm_widget *w,
			    struct snd_kcontrol *kcontrol, int event)
{
	struct snd_soc_component *cmpnt = snd_soc_dapm_to_component(w->dapm);
	struct mt6369_priv *priv = snd_soc_component_get_drvdata(cmpnt);

	switch (event) {
	case SND_SOC_DAPM_PRE_PMU:
		mt6369_set_playback_gpio(priv);
		break;
	case SND_SOC_DAPM_POST_PMD:
		regmap_write(priv->regmap, MT6369_GPIO_MODE1_CLR, 0x3f);
		regmap_update_bits(priv->regmap, MT6369_GPIO_DIR1, 0xc, 0x0);
		break;
	}

	return 0;
}

/* Downlink sigma-delta modulator (DAC digital). From mt_sdm_event(). */
static int mt_sdm_event(struct snd_soc_dapm_widget *w,
			struct snd_kcontrol *kcontrol, int event)
{
	struct snd_soc_component *cmpnt = snd_soc_dapm_to_component(w->dapm);
	struct mt6369_priv *priv = snd_soc_component_get_drvdata(cmpnt);
	struct regmap *regmap = priv->regmap;

	switch (event) {
	case SND_SOC_DAPM_PRE_PMU:
		regmap_update_bits(regmap, MT6369_AFUNC_AUD_CON4, 0xfd, 0x6);
		regmap_write(regmap, MT6369_AFUNC_AUD_CON1, 0xcb);
		regmap_write(regmap, MT6369_AFUNC_AUD_CON0, 0xa1);
		regmap_update_bits(regmap, MT6369_AFUNC_AUD_CON4, 0xfd, 0x3);
		regmap_update_bits(regmap, MT6369_AFUNC_AUD_CON4, 0xff, 0xb);
		break;
	case SND_SOC_DAPM_POST_PMD:
		regmap_update_bits(regmap, MT6369_AFUNC_AUD_CON4, 0xfd, 0x0);
		regmap_write(regmap, MT6369_AFUNC_AUD_CON1, 0xcb);
		regmap_write(regmap, MT6369_AFUNC_AUD_CON0, 0xa0);
		break;
	}

	return 0;
}

/* 26 MHz audio DCXO buffer on the companion MT6685, from mt_dcxo_event(). */
static int mt_dcxo_event(struct snd_soc_dapm_widget *w,
			 struct snd_kcontrol *kcontrol, int event)
{
	struct snd_soc_component *cmpnt = snd_soc_dapm_to_component(w->dapm);
	struct mt6369_priv *priv = snd_soc_component_get_drvdata(cmpnt);
	struct regmap *regmap = priv->regmap;

	switch (event) {
	case SND_SOC_DAPM_PRE_PMU:
		mt6685_set_dcxo_mode(0);
		mt6685_set_dcxo(true);
		usleep_range(100, 120);
		/*
		 * PMIC-side AFE/MTKAIF downlink sub-block that is only writable
		 * while the 26 MHz audio DCXO is running, so it is configured
		 * here (not at init, where the DCXO is turned back off and these
		 * registers would reset). Values match the running stock earpiece
		 * state (full regmap dump during playback); 0x23a9/0x23aa are
		 * read-only datapath monitors and are not written.
		 */
		regmap_write(regmap, 0x23b1, 0x5c);
		regmap_write(regmap, 0x23b2, 0x03);
		regmap_write(regmap, 0x23b4, 0x00);
		regmap_write(regmap, 0x23b9, 0x14);
		regmap_write(regmap, 0x23ba, 0x14);
		regmap_write(regmap, 0x260f, 0x32);
		break;
	case SND_SOC_DAPM_POST_PMD:
		mt6685_set_dcxo(false);
		break;
	}

	return 0;
}

/* Enable the codec side of the MTKAIF serial link (protocol 2, as the stock
 * machine driver selects for MT6878+MT6369). From mt6369_mtkaif_tx_enable().
 */
static void mt6369_mtkaif_tx_enable(struct regmap *regmap)
{
	regmap_update_bits(regmap, MT6369_AFE_ADDA_MTKAIF_CFG0, 0xff, 0x10);
	regmap_update_bits(regmap, MT6369_AFE_ADDA_MTKAIF_CFG1, 0xff, 0x02);
	regmap_update_bits(regmap, MT6369_AFE_AUD_PAD_TOP, 0xff, 0x12);
	regmap_update_bits(regmap, MT6369_AFE_AUD_PAD_TOP, 0xff, 0x13);
}

/* Uplink MTKAIF GPIO supply. From mt_ul_gpio_event(). */
static int mt_ul_gpio_event(struct snd_soc_dapm_widget *w,
			    struct snd_kcontrol *kcontrol, int event)
{
	struct snd_soc_component *cmpnt = snd_soc_dapm_to_component(w->dapm);
	struct mt6369_priv *priv = snd_soc_component_get_drvdata(cmpnt);

	regmap_write(priv->regmap, MT6369_GPIO_MODE3_CLR, 0x3f);
	if (event == SND_SOC_DAPM_PRE_PMU)
		regmap_write(priv->regmap, MT6369_GPIO_MODE3_SET, 0x09);
	else
		regmap_update_bits(priv->regmap, MT6369_GPIO_DIR1, 0xc0, 0x0);

	return 0;
}

/* 13 MHz clock and LDO of the ADCs. From mt_adc_clk_gen_event(). */
static int mt_adc_clk_gen_event(struct snd_soc_dapm_widget *w,
				struct snd_kcontrol *kcontrol, int event)
{
	struct snd_soc_component *cmpnt = snd_soc_dapm_to_component(w->dapm);
	struct mt6369_priv *priv = snd_soc_component_get_drvdata(cmpnt);
	struct regmap *regmap = priv->regmap;

	switch (event) {
	case SND_SOC_DAPM_PRE_PMU:
		regmap_update_bits(regmap, MT6369_AUDDEC_ANA_CON24, 0x20, 0x20);
		regmap_update_bits(regmap, MT6369_AUDDEC_ANA_CON26, 0x01, 0x01);
		regmap_update_bits(regmap, MT6369_AUDDEC_ANA_CON26, 0x04, 0x04);
		regmap_update_bits(regmap, MT6369_AUDDEC_ANA_CON26, 0x20, 0x20);
		break;
	case SND_SOC_DAPM_POST_PMD:
		regmap_update_bits(regmap, MT6369_AUDDEC_ANA_CON26, 0x04, 0x0);
		regmap_update_bits(regmap, MT6369_AUDDEC_ANA_CON26, 0x20, 0x0);
		regmap_update_bits(regmap, MT6369_AUDDEC_ANA_CON26, 0x01, 0x0);
		regmap_update_bits(regmap, MT6369_AUDDEC_ANA_CON24, 0x20, 0x0);
		break;
	}

	return 0;
}

/* The clocks need a moment before what depends on them is powered. */
static int mt_clk_delay_event(struct snd_soc_dapm_widget *w,
			      struct snd_kcontrol *kcontrol, int event)
{
	usleep_range(250, 270);

	return 0;
}

/* Bias of the headset microphone, which idles in low power mode. */
static int mt_mic_bias_1_event(struct snd_soc_dapm_widget *w,
			       struct snd_kcontrol *kcontrol, int event)
{
	struct snd_soc_component *cmpnt = snd_soc_dapm_to_component(w->dapm);
	struct mt6369_priv *priv = snd_soc_component_get_drvdata(cmpnt);

	regmap_write(priv->regmap, MT6369_AUDENC_ANA_CON20, 0x00);
	regmap_update_bits(priv->regmap, MT6369_AUDENC_ANA_CON19, 0x4, 0x0);

	return 0;
}

#define MT6369_PGA_ON			0x01
#define MT6369_PGA_INPUT_AIN0		0x40
#define MT6369_PGA_INPUT_AIN1		0x80
#define MT6369_PGA_INPUT_AIN2		0xc0

/*
 * Select the inputs of the preamps, or none while "Mic Capture Switch" is off,
 * and what the two channels of the MTKAIF get: the two microphones of the
 * phone, or that of the headset on both.
 */
static void mt6369_mic_select(struct mt6369_priv *priv)
{
	unsigned int left = MT6369_PGA_ON, right = MT6369_PGA_ON;

	if (priv->mic_headset)
		right = 0;

	if (priv->mic_muted) {
		/* no input */
	} else if (priv->mic_headset) {
		left |= MT6369_PGA_INPUT_AIN1;
	} else {
		left |= MT6369_PGA_INPUT_AIN0;
		right |= MT6369_PGA_INPUT_AIN2;
	}

	regmap_write(priv->regmap, MT6369_AUDENC_ANA_CON0, left);
	regmap_write(priv->regmap, MT6369_AUDENC_ANA_CON2, right);
	regmap_update_bits(priv->regmap, MT6369_AUDENC_ANA_CON3, 0x60,
			   priv->mic_headset ? 0x0 : 0x40);
	regmap_update_bits(priv->regmap, MT6369_AFE_MTKAIF_MUX_CFG0, 0xf,
			   priv->mic_headset ? 0x0 : 0x4);
}

/*
 * Power an ADC up. It tunes itself then, and has to be started again if that
 * ended at one of the limits.
 */
static void mt6369_adc_enable(struct regmap *regmap, unsigned int adc,
			      unsigned int rc_tune)
{
	unsigned int val = 0;

	regmap_update_bits(regmap, adc, 0x10, 0x10);
	usleep_range(500, 520);

	regmap_read(regmap, rc_tune, &val);
	val &= 0x1f;
	if (val == 0x0 || val == 0x1f) {
		regmap_update_bits(regmap, adc, 0x10, 0x0);
		regmap_update_bits(regmap, adc, 0x10, 0x10);
	}
	usleep_range(500, 520);
}

/* Both channels have the same gain, in bits 0 to 2 of the ADC registers. */
static void mt6369_pga_set_gain(struct mt6369_priv *priv)
{
	regmap_update_bits(priv->regmap, MT6369_AUDENC_ANA_CON1, 0x7,
			   priv->pga_gain);
	regmap_update_bits(priv->regmap, MT6369_AUDENC_ANA_CON3, 0x7,
			   priv->pga_gain);
}

/* Uplink (microphone) capture path: preamps, ADCs, MTKAIF TX and the UL SRC. */
static int mt_mic_event(struct snd_soc_dapm_widget *w,
			struct snd_kcontrol *kcontrol, int event)
{
	struct snd_soc_component *cmpnt = snd_soc_dapm_to_component(w->dapm);
	struct mt6369_priv *priv = snd_soc_component_get_drvdata(cmpnt);
	struct regmap *regmap = priv->regmap;

	switch (event) {
	case SND_SOC_DAPM_PRE_PMU:
		priv->ul_active = true;
		/* mic preamp (PGA) and ADC, both channels */
		mt6369_mic_select(priv);
		regmap_write(regmap, MT6369_AUDENC_ANA_CON1, 0x40);
		mt6369_pga_set_gain(priv);
		usleep_range(1000, 1050);
		mt6369_adc_enable(regmap, MT6369_AUDENC_ANA_CON1,
				  MT6369_AUDENC_ANA_CON10);
		mt6369_adc_enable(regmap, MT6369_AUDENC_ANA_CON3,
				  MT6369_AUDENC_ANA_CON11);
		/* MTKAIF TX link (protocol 2) */
		mt6369_mtkaif_tx_enable(regmap);
		/*
		 * Latch the UL SRC and leave it asserted. Despite the "pulse"
		 * naming this is a level enable: the stock codec writes CON3=1
		 * once and holds it for the whole capture (verified by a live
		 * register dump during a working stock recording, where 0x238b
		 * reads 0x01). Clearing it back to 0 unlatches the SRC and the
		 * uplink delivers only zero samples.
		 */
		regmap_write(regmap, MT6369_AFE_UL_SRC_CON1, 0x01);
		break;
	case SND_SOC_DAPM_POST_PMD:
		priv->ul_active = false;
		regmap_write(regmap, MT6369_AFE_UL_SRC_CON1, 0x00);
		/* MTKAIF TX off */
		regmap_write(regmap, MT6369_AFE_AUD_PAD_TOP, 0x10);
		/* ADC + PGA off */
		regmap_update_bits(regmap, MT6369_AUDENC_ANA_CON1, 0x10, 0x0);
		regmap_update_bits(regmap, MT6369_AUDENC_ANA_CON3, 0x10, 0x0);
		regmap_update_bits(regmap, MT6369_AUDENC_ANA_CON0, 0x1, 0x0);
		regmap_update_bits(regmap, MT6369_AUDENC_ANA_CON2, 0x1, 0x0);
		break;
	}

	return 0;
}

/*
 * MTKAIF RX phase calibration, driven once from the machine driver.
 * enable/disable set up and tear down the calibration mode; set_phase pokes
 * the per-channel RX delay. Recovered from the stock mt6369_mtkaif_*() helpers.
 */
void mt6369_mtkaif_calibration_enable(struct snd_soc_component *cmpnt)
{
	struct mt6369_priv *priv = snd_soc_component_get_drvdata(cmpnt);
	struct regmap *regmap = priv->regmap;

	mt6369_set_playback_gpio(priv);
	regmap_write(regmap, MT6369_GPIO_MODE3_CLR, 0x3f);
	regmap_write(regmap, MT6369_GPIO_MODE3_SET, 0x09);
	mt6369_mtkaif_tx_enable(regmap);
	mt6685_set_dcxo(true);
	regmap_update_bits(regmap, MT6369_AUDDEC_ANA_CON24, 0x10, 0x0);
	regmap_update_bits(regmap, MT6369_AUDENC_ANA_CON12, 0x1, 0x1);
	regmap_update_bits(regmap, MT6369_AUD_TOP_CKPDN_CON0, 0x66, 0x0);
	regmap_update_bits(regmap, MT6369_AUDIO_DIG_CFG1, 0x80, 0x80);
	regmap_update_bits(regmap, MT6369_AUDIO_DIG_CFG0, 0x80, 0x80);
	regmap_update_bits(regmap, MT6369_AUDIO_DIG_CFG1, 0x80, 0x80);
}
EXPORT_SYMBOL_GPL(mt6369_mtkaif_calibration_enable);

void mt6369_set_mtkaif_calibration_phase(struct snd_soc_component *cmpnt,
					 int phase_1, int phase_2, int phase_3)
{
	struct mt6369_priv *priv = snd_soc_component_get_drvdata(cmpnt);
	struct regmap *regmap = priv->regmap;

	regmap_update_bits(regmap, MT6369_AUDIO_DIG_CFG0, 0x7f, phase_1);
	regmap_update_bits(regmap, MT6369_AUDIO_DIG_CFG1, 0x7f, phase_2);
	regmap_update_bits(regmap, MT6369_AUDIO_DIG_CFG2, 0x7f, phase_3);
}
EXPORT_SYMBOL_GPL(mt6369_set_mtkaif_calibration_phase);

void mt6369_mtkaif_calibration_disable(struct snd_soc_component *cmpnt)
{
	struct mt6369_priv *priv = snd_soc_component_get_drvdata(cmpnt);
	struct regmap *regmap = priv->regmap;

	regmap_update_bits(regmap, MT6369_AUDIO_DIG_CFG1, 0x80, 0x0);
	regmap_update_bits(regmap, MT6369_AUDIO_DIG_CFG0, 0x80, 0x0);
	regmap_update_bits(regmap, MT6369_AUDIO_DIG_CFG2, 0x80, 0x0);
	regmap_update_bits(regmap, MT6369_AUD_TOP_CKPDN_CON0, 0x66, 0x66);
	regmap_update_bits(regmap, MT6369_AUDENC_ANA_CON12, 0x1, 0x0);
	regmap_update_bits(regmap, MT6369_AUDDEC_ANA_CON24, 0x10, 0x10);
	mt6685_set_dcxo(false);
	regmap_update_bits(regmap, MT6369_AFE_AUD_PAD_TOP, 0xff, 0x10);
	regmap_write(regmap, MT6369_GPIO_MODE1_CLR, 0x3f);
	regmap_update_bits(regmap, MT6369_GPIO_DIR1, 0xc, 0x0);
	regmap_write(regmap, MT6369_GPIO_MODE3_CLR, 0x3f);
	regmap_update_bits(regmap, MT6369_GPIO_DIR1, 0xc0, 0x0);
}
EXPORT_SYMBOL_GPL(mt6369_mtkaif_calibration_disable);

/* One-time analog configuration. Recovered from mt6369_codec_init_reg(). */
static void mt6369_codec_init_reg(struct mt6369_priv *priv)
{
	struct regmap *regmap = priv->regmap;

	/*
	 * The analog registers below are clocked by the 26 MHz audio DCXO
	 * buffer on the companion MT6685, so enable it for the duration of
	 * the one-time init (the downlink path re-enables it at stream time).
	 */
	mt6685_set_dcxo_mode(0);
	mt6685_set_dcxo(true);

	/*
	 * Enable the VAUD28 analog audio supply. TODO: this LDO belongs in the
	 * mt6369 regulator driver and should be requested through the regulator
	 * framework; poke it directly for now so the output stage has power.
	 */
	regmap_update_bits(regmap, MT6369_LDO_VAUD28_CON0, 0x1, 0x1);

	regmap_update_bits(regmap, MT6369_AUDENC_ANA_CON12, 0x2, 0x0);
	regmap_update_bits(regmap, MT6369_AUDDEC_ANA_CON1, 0x10, 0x10);
	regmap_update_bits(regmap, MT6369_AUDDEC_ANA_CON1, 0x20, 0x20);
	regmap_update_bits(regmap, MT6369_AUDDEC_ANA_CON10, 0x10, 0x10);
	regmap_update_bits(regmap, MT6369_AUDDEC_ANA_CON12, 0x10, 0x10);
	regmap_update_bits(regmap, MT6369_AUDENC_ANA_CON23, 0xf0, 0x20);

	/* Analog pad drive strength. */
	regmap_update_bits(regmap, MT6369_SMT_CON2, 0xff, 0xfc);
	regmap_update_bits(regmap, MT6369_SMT_CON3, 0xf, 0xf);
	regmap_update_bits(regmap, MT6369_DRV_CON3, 0xff, 0x88);
	regmap_update_bits(regmap, MT6369_DRV_CON4, 0xff, 0x88);
	regmap_update_bits(regmap, MT6369_DRV_CON5, 0xff, 0x88);
	regmap_update_bits(regmap, MT6369_DRV_CON6, 0xff, 0x88);

	/* Audio GPIO defaults. */
	regmap_write(regmap, MT6369_GPIO_MODE1_CLR, 0x3f);
	regmap_update_bits(regmap, MT6369_GPIO_DIR1, 0xc, 0x0);
	regmap_write(regmap, MT6369_GPIO_MODE3_CLR, 0x3f);
	regmap_update_bits(regmap, MT6369_GPIO_DIR1, 0xc0, 0x0);

	regmap_update_bits(regmap, MT6369_AFE_DL_NLE_CFG, 0x4, 0x0);
	regmap_update_bits(regmap, MT6369_AFE_DL_NLE_CFG, 0x20, 0x0);

	mt6369_zcd_enable(priv, false, 5);

	/*
	 * PMIC-side AFE / MTKAIF downlink interface block. The stock codec
	 * configures this run of registers; without it the MTKAIF downlink
	 * samples never reach the sigma-delta DAC and the output is silent.
	 * Values captured verbatim from a working stock earpiece playback.
	 */
	regmap_write(regmap, 0x230f, 0x20);
	regmap_write(regmap, 0x23c8, 0x40);
	regmap_write(regmap, MT6369_AUDIO_DIG_CFG0, 0x03);
	regmap_write(regmap, MT6369_AUDIO_DIG_CFG1, 0x03);
	regmap_write(regmap, 0x23da, 0x2c);
	regmap_write(regmap, 0x2595, 0x01);

	/* MICBIAS0 at 1.9 V */
	regmap_write(regmap, MT6369_AUDENC_ANA_CON17, 0x20);
	regmap_write(regmap, MT6369_AUDENC_ANA_CON18, 0x00);

	/*
	 * MICBIAS1 in low power mode and the mode of the accessory detection.
	 * The stock codec keeps these two registers resident. Without them the
	 * ADC sampled a disconnected node and the uplink delivered only zero
	 * samples. Recovered from a stock-vs-mainline register diff of a live
	 * recording.
	 */
	regmap_write(regmap, MT6369_AUDENC_ANA_CON19, 0x74);
	regmap_write(regmap, MT6369_AUDENC_ANA_CON21, 0x07);

	mt6685_set_dcxo(false);
}

static int mt6369_codec_probe(struct snd_soc_component *cmpnt)
{
	struct mt6369_priv *priv = snd_soc_component_get_drvdata(cmpnt);

	snd_soc_component_init_regmap(cmpnt, priv->regmap);
	mt6369_codec_init_reg(priv);

	return 0;
}

/*
 * Virtual switch to select the loudspeaker output. Off by default so ordinary
 * downlink playback still drives only the receiver; userspace enables it to
 * route the downlink to the HP/LO speaker stage and the external amplifier.
 */
static const struct snd_kcontrol_new mt6369_spk_switch =
	SOC_DAPM_SINGLE_VIRT("Switch", 1);

static const struct snd_kcontrol_new mt6369_rcv_switch =
	SOC_DAPM_SINGLE_VIRT("Switch", 1);

/* The receiver and the headphone outputs exclude each other */
static const char *const mt6369_output_texts[] = { "Receiver", "Headphone" };
static SOC_ENUM_SINGLE_VIRT_DECL(mt6369_output_enum, mt6369_output_texts);
static const struct snd_kcontrol_new mt6369_output_mux =
	SOC_DAPM_ENUM("Output Mux", mt6369_output_enum);

static const char *const mt6369_mic_texts[] = { "Internal", "Headset" };
static SOC_ENUM_SINGLE_VIRT_DECL(mt6369_mic_enum, mt6369_mic_texts);

static int mt6369_put_mic_source(struct snd_kcontrol *kcontrol,
				 struct snd_ctl_elem_value *ucontrol)
{
	struct snd_soc_component *cmpnt = snd_soc_dapm_kcontrol_to_component(kcontrol);
	struct mt6369_priv *priv = snd_soc_component_get_drvdata(cmpnt);
	int ret;

	priv->mic_headset = ucontrol->value.enumerated.item[0] == 1;
	/* DAPM switches the bias */
	ret = snd_soc_dapm_put_enum_double(kcontrol, ucontrol);
	if (ret > 0 && priv->ul_active)
		mt6369_mic_select(priv);

	return ret;
}

static const struct snd_kcontrol_new mt6369_mic_mux =
	SOC_DAPM_ENUM_EXT("Mic Source", mt6369_mic_enum,
			  snd_soc_dapm_get_enum_double, mt6369_put_mic_source);

/* The order in which the vendor driver powers the supplies */
enum {
	MT6369_SEQ_DCXO,
	MT6369_SEQ_AUDGLB,
	MT6369_SEQ_GPIO,
	MT6369_SEQ_CLKSQ,
	MT6369_SEQ_ADC_CLKGEN,
	MT6369_SEQ_TOP_CK,
	MT6369_SEQ_TOP_CK_LAST,
	MT6369_SEQ_MIC_BIAS,
	MT6369_SEQ_AUD_TOP,
	MT6369_SEQ_AUD_TOP_LAST,
	MT6369_SEQ_SDM_FIFO_CLK,
	MT6369_SEQ_DL_SDM,
	MT6369_SEQ_NCP,
	MT6369_SEQ_AFE,
	MT6369_SEQ_DL_SRC,
	MT6369_SEQ_DL_POWER,
	MT6369_SEQ_LINEOUT,
};

static const struct snd_soc_dapm_widget mt6369_dapm_widgets[] = {
	/* Digital downlink from the AFE over the MTKAIF serial link. */
	SND_SOC_DAPM_AIF_IN("AIF_RX", "mt6369-snd-codec-aif1 Playback", 0,
			    SND_SOC_NOPM, 0, 0),

	/* Supplies of both directions */
	SND_SOC_DAPM_SUPPLY_S("DCXO", MT6369_SEQ_DCXO, SND_SOC_NOPM, 0, 0,
			      mt_dcxo_event,
			      SND_SOC_DAPM_PRE_PMU | SND_SOC_DAPM_POST_PMD),
	SND_SOC_DAPM_SUPPLY_S("AUDGLB", MT6369_SEQ_AUDGLB,
			      MT6369_AUDDEC_ANA_CON24, 4, 1, NULL, 0),
	SND_SOC_DAPM_SUPPLY_S("CLKSQ", MT6369_SEQ_CLKSQ,
			      MT6369_AUDENC_ANA_CON12, 0, 0, NULL, 0),
	SND_SOC_DAPM_SUPPLY_S("AUDIF_CK", MT6369_SEQ_TOP_CK,
			      MT6369_AUD_TOP_CKPDN_CON0, 2, 1, NULL, 0),
	SND_SOC_DAPM_SUPPLY_S("AUD_CK", MT6369_SEQ_TOP_CK_LAST,
			      MT6369_AUD_TOP_CKPDN_CON0, 1, 1,
			      mt_clk_delay_event,
			      SND_SOC_DAPM_POST_PMU | SND_SOC_DAPM_PRE_PMD),
	SND_SOC_DAPM_SUPPLY_S("AUDIO_TOP_AFE", MT6369_SEQ_AUD_TOP,
			      MT6369_AUDIO_TOP_CON0, 0, 1, NULL, 0),
	SND_SOC_DAPM_SUPPLY_S("AUDIO_TOP_PWR", MT6369_SEQ_AUD_TOP,
			      MT6369_AUDIO_TOP_CON0, 2, 1, NULL, 0),
	SND_SOC_DAPM_SUPPLY_S("AUDIO_TOP_RST", MT6369_SEQ_AUD_TOP_LAST,
			      MT6369_AUDIO_TOP_CON0, 7, 1,
			      mt_clk_delay_event,
			      SND_SOC_DAPM_POST_PMU | SND_SOC_DAPM_PRE_PMD),
	SND_SOC_DAPM_SUPPLY_S("AFE_ON", MT6369_SEQ_AFE,
			      MT6369_AFE_UL_DL_CON0, 0, 0, NULL, 0),

	/* Downlink supplies */
	SND_SOC_DAPM_SUPPLY_S("DL GPIO", MT6369_SEQ_GPIO, SND_SOC_NOPM, 0, 0,
			      mt_dl_gpio_event,
			      SND_SOC_DAPM_PRE_PMU | SND_SOC_DAPM_POST_PMD),
	SND_SOC_DAPM_SUPPLY_S("AUDNCP_CK", MT6369_SEQ_TOP_CK,
			      MT6369_AUD_TOP_CKPDN_CON0, 6, 1, NULL, 0),
	SND_SOC_DAPM_SUPPLY_S("ZCD13M_CK", MT6369_SEQ_TOP_CK,
			      MT6369_AUD_TOP_CKPDN_CON0, 5, 1, NULL, 0),
	SND_SOC_DAPM_SUPPLY_S("AUDIO_TOP_DAC", MT6369_SEQ_AUD_TOP,
			      MT6369_AUDIO_TOP_CON0, 6, 1, NULL, 0),
	SND_SOC_DAPM_SUPPLY_S("SDM_FIFO_CLK", MT6369_SEQ_SDM_FIFO_CLK,
			      MT6369_AFUNC_AUD_CON4, 1, 0, NULL, 0),
	SND_SOC_DAPM_SUPPLY_S("DL SDM", MT6369_SEQ_DL_SDM, SND_SOC_NOPM, 0, 0,
			      mt_sdm_event,
			      SND_SOC_DAPM_PRE_PMU | SND_SOC_DAPM_POST_PMD),
	SND_SOC_DAPM_SUPPLY_S("NCP", MT6369_SEQ_NCP, SND_SOC_NOPM, 0, 0,
			      mt_ncp_event,
			      SND_SOC_DAPM_PRE_PMU | SND_SOC_DAPM_POST_PMD),
	SND_SOC_DAPM_SUPPLY_S("DL SRC", MT6369_SEQ_DL_SRC,
			      MT6369_AFE_DL_SRC2_CON0, 0, 0, NULL, 0),
	SND_SOC_DAPM_SUPPLY_S("DL Power", MT6369_SEQ_DL_POWER,
			      SND_SOC_NOPM, 0, 0, mt_dl_power_event,
			      SND_SOC_DAPM_PRE_PMU | SND_SOC_DAPM_POST_PMD),

	SND_SOC_DAPM_DAC("DACL", NULL, SND_SOC_NOPM, 0, 0),

	SND_SOC_DAPM_DEMUX("Output Mux", SND_SOC_NOPM, 0, 0,
			   &mt6369_output_mux),

	/*
	 * Analog earpiece (receiver) output. Powered whenever the downlink DAC
	 * runs, unless the headphones are selected: it brings up the shared
	 * output-stage bias/input the loudspeaker LO path also depends on, so
	 * stock keeps the receiver active during loudspeaker playback too (do
	 * NOT gate it off against the speaker).
	 */
	SND_SOC_DAPM_OUT_DRV_E("RCV", SND_SOC_NOPM, 0, 0, NULL, 0, mt_rcv_event,
			       SND_SOC_DAPM_PRE_PMU | SND_SOC_DAPM_PRE_PMD),

	SND_SOC_DAPM_OUTPUT("Receiver"),

	/* Analog headphone output, both channels */
	SND_SOC_DAPM_OUT_DRV_E("HP", SND_SOC_NOPM, 0, 0, NULL, 0, mt_hp_event,
			       SND_SOC_DAPM_PRE_PMU | SND_SOC_DAPM_PRE_PMD),

	SND_SOC_DAPM_OUTPUT("HPL"),
	SND_SOC_DAPM_OUTPUT("HPR"),

	/*
	 * Analog LINEOUT (LOL) output stage feeding the external aw87565 amps.
	 * On this board BOTH the loudspeaker and the earpiece are aw87565 amps
	 * fed from LINEOUT (the codec's own RCV pins are not wired to the
	 * earpiece transducer); the only difference is which amp is powered.
	 * The LINEOUT analog driver is therefore a shared supply that powers
	 * whenever either the "Speaker" or the "Receiver" output is active, and
	 * two switches select the loudspeaker amp, the earpiece amp, or both.
	 */
	SND_SOC_DAPM_SWITCH("Speaker Switch", SND_SOC_NOPM, 0, 0,
			    &mt6369_spk_switch),
	SND_SOC_DAPM_SWITCH("Receiver Switch", SND_SOC_NOPM, 0, 0,
			    &mt6369_rcv_switch),

	SND_SOC_DAPM_SUPPLY_S("Lineout Driver", MT6369_SEQ_LINEOUT,
			      SND_SOC_NOPM, 0, 0, mt_spk_event,
			      SND_SOC_DAPM_PRE_PMU | SND_SOC_DAPM_POST_PMD),

	SND_SOC_DAPM_OUTPUT("Speaker"),
	SND_SOC_DAPM_OUTPUT("Receiver Amp"),

	/* Digital uplink (microphone) to the AFE over the MTKAIF serial link. */
	SND_SOC_DAPM_AIF_OUT("AIF_TX", "mt6369-snd-codec-aif1 Capture", 0,
			     SND_SOC_NOPM, 0, 0),

	/* Uplink supplies */
	SND_SOC_DAPM_SUPPLY_S("UL GPIO", MT6369_SEQ_GPIO, SND_SOC_NOPM, 0, 0,
			      mt_ul_gpio_event,
			      SND_SOC_DAPM_PRE_PMU | SND_SOC_DAPM_POST_PMD),
	SND_SOC_DAPM_SUPPLY_S("ADC_CLKGEN", MT6369_SEQ_ADC_CLKGEN,
			      SND_SOC_NOPM, 0, 0, mt_adc_clk_gen_event,
			      SND_SOC_DAPM_PRE_PMU | SND_SOC_DAPM_POST_PMD),
	SND_SOC_DAPM_SUPPLY_S("MIC BIAS 0", MT6369_SEQ_MIC_BIAS,
			      MT6369_AUDENC_ANA_CON17, 0, 0, NULL, 0),
	SND_SOC_DAPM_SUPPLY_S("MIC BIAS 1", MT6369_SEQ_MIC_BIAS,
			      MT6369_AUDENC_ANA_CON19, 0, 0,
			      mt_mic_bias_1_event, SND_SOC_DAPM_PRE_PMU),
	SND_SOC_DAPM_SUPPLY_S("AUDIO_TOP_ADC", MT6369_SEQ_AUD_TOP,
			      MT6369_AUDIO_TOP_CON0, 5, 1, NULL, 0),
	SND_SOC_DAPM_SUPPLY_S("AUDIO_TOP_ADDA6_ADC", MT6369_SEQ_AUD_TOP,
			      MT6369_AUDIO_TOP_CON0, 4, 1, NULL, 0),

	/* Analog mic -> ADC bring-up (full sequence) */
	SND_SOC_DAPM_ADC_E("Mic ADC", NULL, SND_SOC_NOPM, 0, 0, mt_mic_event,
			   SND_SOC_DAPM_PRE_PMU | SND_SOC_DAPM_POST_PMD),

	SND_SOC_DAPM_MUX("Mic Source", SND_SOC_NOPM, 0, 0, &mt6369_mic_mux),

	SND_SOC_DAPM_INPUT("AIN0"),
	SND_SOC_DAPM_INPUT("AIN1"),
	SND_SOC_DAPM_INPUT("AIN2"),
};

static const struct snd_soc_dapm_route mt6369_dapm_routes[] = {
	{"DACL", NULL, "AIF_RX"},
	{"DACL", NULL, "DCXO"},
	{"DACL", NULL, "AUDGLB"},
	{"DACL", NULL, "DL GPIO"},
	{"DACL", NULL, "CLKSQ"},
	{"DACL", NULL, "AUDNCP_CK"},
	{"DACL", NULL, "ZCD13M_CK"},
	{"DACL", NULL, "AUDIF_CK"},
	{"DACL", NULL, "AUD_CK"},
	{"DACL", NULL, "AUDIO_TOP_AFE"},
	{"DACL", NULL, "AUDIO_TOP_PWR"},
	{"DACL", NULL, "AUDIO_TOP_DAC"},
	{"DACL", NULL, "AUDIO_TOP_RST"},
	{"DACL", NULL, "SDM_FIFO_CLK"},
	{"DACL", NULL, "DL SDM"},
	{"DACL", NULL, "NCP"},
	{"DACL", NULL, "AFE_ON"},
	{"DACL", NULL, "DL SRC"},
	{"DACL", NULL, "DL Power"},
	{"Output Mux", NULL, "DACL"},
	{"RCV", "Receiver", "Output Mux"},
	{"Receiver", NULL, "RCV"},
	{"HP", "Headphone", "Output Mux"},
	{"HPL", NULL, "HP"},
	{"HPR", NULL, "HP"},

	{"Speaker Switch", "Switch", "DACL"},
	{"Speaker", NULL, "Speaker Switch"},
	{"Speaker", NULL, "Lineout Driver"},

	{"Receiver Switch", "Switch", "DACL"},
	{"Receiver Amp", NULL, "Receiver Switch"},
	{"Receiver Amp", NULL, "Lineout Driver"},

	/* capture: mic -> ADC -> MTKAIF TX -> AFE */
	{"Mic ADC", NULL, "Mic Source"},
	{"Mic Source", "Internal", "AIN0"},
	{"Mic Source", "Internal", "AIN2"},
	{"Mic Source", "Headset", "AIN1"},
	{"Mic ADC", NULL, "DCXO"},
	{"Mic ADC", NULL, "AUDGLB"},
	{"Mic ADC", NULL, "UL GPIO"},
	{"Mic ADC", NULL, "CLKSQ"},
	{"Mic ADC", NULL, "ADC_CLKGEN"},
	{"Mic ADC", NULL, "AUDIF_CK"},
	{"Mic ADC", NULL, "AUD_CK"},
	{"Mic ADC", NULL, "AUDIO_TOP_AFE"},
	{"Mic ADC", NULL, "AUDIO_TOP_PWR"},
	{"Mic ADC", NULL, "AUDIO_TOP_ADC"},
	{"Mic ADC", NULL, "AUDIO_TOP_ADDA6_ADC"},
	{"Mic ADC", NULL, "AUDIO_TOP_RST"},
	{"Mic ADC", NULL, "AFE_ON"},
	{"AIN0", NULL, "MIC BIAS 0"},
	{"AIN1", NULL, "MIC BIAS 1"},
	{"AIN2", NULL, "MIC BIAS 0"},
	{"AIF_TX", NULL, "Mic ADC"},
};

/*
 * Analog output gains:
 *  - "Lineout Playback Volume": the LOL gain (ANA_CON129, ZCD_CON1), which
 *    feeds the loudspeaker aw87565.
 *  - "Receiver Playback Volume": the receiver gain (ANA_CON133), which feeds
 *    the earpiece aw87565. The LOL gain has no effect on the earpiece.
 *  - "Headphone Playback Volume": the gain of both headphone channels
 *    (ANA_CON131/132).
 * The 5-bit fields encode ATTENUATION: the register value increases as the
 * output gets quieter (0x00 = +8 dB, 0x09 = -1 dB, 0x12 = -10 dB, 0x1f = mute
 * on power-down). This polarity is the opposite of mt6359's lineout control;
 * the first two were confirmed on this device by an acoustic loopback. Values between
 * 0x13 and 0x1e attenuate no further than 0x12, so the controls stop at
 * -10 dB; quieter levels come from the AFE downlink digital gain.
 *
 * The controls are exposed loudness-ascending (0 = quietest, 0x12 = loudest)
 * so "turn it up" means a higher number; the register written is the inverse.
 * They are cached in priv because the power sequences (re)write the registers
 * on every enable and mute them on disable, so a control cannot read the live
 * register.
 */
#define MT6369_OUT_GAIN_MAX		0x12	/* register 0..0x12 (-10..+8 dB) */
static const DECLARE_TLV_DB_SCALE(out_gain_tlv, -1000, 100, 0);

static unsigned int *mt6369_out_gain(struct mt6369_priv *priv,
				     struct snd_kcontrol *kcontrol, bool *on)
{
	struct soc_mixer_control *mc =
		(struct soc_mixer_control *)kcontrol->private_value;

	if (mc->reg == MT6369_AUDDEC_ANA_CON133) {
		*on = priv->rcv_on;
		return &priv->rcv_gain;
	}

	if (mc->reg == MT6369_AUDDEC_ANA_CON131) {
		*on = priv->hp_on;
		return &priv->hp_gain;
	}

	*on = priv->spk_on;
	return &priv->lineout_gain;
}

static int mt6369_get_out_gain(struct snd_kcontrol *kcontrol,
			       struct snd_ctl_elem_value *ucontrol)
{
	struct snd_soc_component *cmpnt = snd_kcontrol_chip(kcontrol);
	struct mt6369_priv *priv = snd_soc_component_get_drvdata(cmpnt);
	struct soc_mixer_control *mc =
		(struct soc_mixer_control *)kcontrol->private_value;
	bool on;

	ucontrol->value.integer.value[0] =
		mc->max - *mt6369_out_gain(priv, kcontrol, &on);

	return 0;
}

static int mt6369_put_out_gain(struct snd_kcontrol *kcontrol,
			       struct snd_ctl_elem_value *ucontrol)
{
	struct snd_soc_component *cmpnt = snd_kcontrol_chip(kcontrol);
	struct mt6369_priv *priv = snd_soc_component_get_drvdata(cmpnt);
	struct soc_mixer_control *mc =
		(struct soc_mixer_control *)kcontrol->private_value;
	unsigned int val = ucontrol->value.integer.value[0];
	unsigned int *gain, reg;
	bool on;

	if (val > mc->max)
		return -EINVAL;

	gain = mt6369_out_gain(priv, kcontrol, &on);
	reg = mc->max - val;	/* control is loudness, reg is attenuation */
	if (reg == *gain)
		return 0;

	*gain = reg;
	/*
	 * Apply immediately only while the output stage is powered; otherwise
	 * its power-up sequence picks the value up.
	 */
	if (on) {
		regmap_write(priv->regmap, mc->reg, reg);
		/* One value for both headphone channels */
		if (mc->reg == MT6369_AUDDEC_ANA_CON131)
			regmap_write(priv->regmap, MT6369_AUDDEC_ANA_CON132, reg);
	}

	return 1;
}

/*
 * Mute the microphone in the codec, so that it also silences the paths that
 * bypass the sound server, such as the modem's call uplink.
 */
static int mt6369_get_mic_switch(struct snd_kcontrol *kcontrol,
				 struct snd_ctl_elem_value *ucontrol)
{
	struct snd_soc_component *cmpnt = snd_kcontrol_chip(kcontrol);
	struct mt6369_priv *priv = snd_soc_component_get_drvdata(cmpnt);

	ucontrol->value.integer.value[0] = !priv->mic_muted;
	return 0;
}

static int mt6369_put_mic_switch(struct snd_kcontrol *kcontrol,
				 struct snd_ctl_elem_value *ucontrol)
{
	struct snd_soc_component *cmpnt = snd_kcontrol_chip(kcontrol);
	struct mt6369_priv *priv = snd_soc_component_get_drvdata(cmpnt);
	bool muted = !ucontrol->value.integer.value[0];

	if (muted == priv->mic_muted)
		return 0;

	priv->mic_muted = muted;
	if (priv->ul_active)
		mt6369_mic_select(priv);

	return 1;
}

/* 0 to 30 dB, also cached for the power sequence */
#define MT6369_PGA_GAIN_MAX		5
static const DECLARE_TLV_DB_SCALE(pga_gain_tlv, 0, 600, 0);

static int mt6369_get_pga_gain(struct snd_kcontrol *kcontrol,
			       struct snd_ctl_elem_value *ucontrol)
{
	struct snd_soc_component *cmpnt = snd_kcontrol_chip(kcontrol);
	struct mt6369_priv *priv = snd_soc_component_get_drvdata(cmpnt);

	ucontrol->value.integer.value[0] = priv->pga_gain;
	return 0;
}

static int mt6369_put_pga_gain(struct snd_kcontrol *kcontrol,
			       struct snd_ctl_elem_value *ucontrol)
{
	struct snd_soc_component *cmpnt = snd_kcontrol_chip(kcontrol);
	struct mt6369_priv *priv = snd_soc_component_get_drvdata(cmpnt);
	unsigned int gain = ucontrol->value.integer.value[0];

	if (gain > MT6369_PGA_GAIN_MAX)
		return -EINVAL;
	if (gain == priv->pga_gain)
		return 0;

	priv->pga_gain = gain;
	if (priv->ul_active)
		mt6369_pga_set_gain(priv);

	return 1;
}

static const struct snd_kcontrol_new mt6369_snd_controls[] = {
	SOC_SINGLE_BOOL_EXT("Mic Capture Switch", 0, mt6369_get_mic_switch,
			    mt6369_put_mic_switch),
	SOC_SINGLE_EXT_TLV("PGA Capture Volume", MT6369_AUDENC_ANA_CON1, 0,
			   MT6369_PGA_GAIN_MAX, 0, mt6369_get_pga_gain,
			   mt6369_put_pga_gain, pga_gain_tlv),
	SOC_SINGLE_EXT_TLV("Lineout Playback Volume", MT6369_AUDDEC_ANA_CON129, 0,
			   MT6369_OUT_GAIN_MAX, 0, mt6369_get_out_gain,
			   mt6369_put_out_gain, out_gain_tlv),
	SOC_SINGLE_EXT_TLV("Headphone Playback Volume",
			   MT6369_AUDDEC_ANA_CON131, 0, MT6369_OUT_GAIN_MAX, 0,
			   mt6369_get_out_gain, mt6369_put_out_gain,
			   out_gain_tlv),
	SOC_SINGLE_EXT_TLV("Receiver Playback Volume", MT6369_AUDDEC_ANA_CON133, 0,
			   MT6369_OUT_GAIN_MAX, 0, mt6369_get_out_gain,
			   mt6369_put_out_gain, out_gain_tlv),
};

static int mt6369_set_jack(struct snd_soc_component *cmpnt,
			   struct snd_soc_jack *jack, void *data)
{
	struct mt6369_priv *priv = snd_soc_component_get_drvdata(cmpnt);

	if (!priv->accdet)
		return -ENODEV;

	return mt6369_accdet_set_jack(priv->accdet, jack);
}

static const struct snd_soc_component_driver mt6369_soc_component_driver = {
	.probe			= mt6369_codec_probe,
	.set_jack		= mt6369_set_jack,
	.controls		= mt6369_snd_controls,
	.num_controls		= ARRAY_SIZE(mt6369_snd_controls),
	.dapm_widgets		= mt6369_dapm_widgets,
	.num_dapm_widgets	= ARRAY_SIZE(mt6369_dapm_widgets),
	.dapm_routes		= mt6369_dapm_routes,
	.num_dapm_routes	= ARRAY_SIZE(mt6369_dapm_routes),
	.endianness		= 1,
};

/*
 * Restart the downlink datapath. DAPM has powered it before, but the reset only
 * latches correctly against a live MTKAIF link, so this must run at stream
 * START, after the AFE back end is up. This is atomic context, so it only does
 * quick register writes.
 */
static void mt6369_dl_enable(struct mt6369_priv *priv)
{
	struct regmap *r = priv->regmap;

	regmap_update_bits(r, MT6369_AUD_TOP_CKPDN_CON0, 0x2, 0x2);
	regmap_update_bits(r, MT6369_AUD_TOP_CKPDN_CON0, 0x2, 0x0);
	regmap_update_bits(r, MT6369_AUDIO_TOP_CON0, 0x80, 0x80);
	regmap_update_bits(r, MT6369_AUDIO_TOP_CON0, 0x80, 0x0);
	regmap_write(r, MT6369_AFE_UL_DL_CON0, 0x1);
	regmap_write(r, MT6369_AFE_DL_SRC2_CON0, 0x1);
	/* The reset tears the SRC of a running capture down */
	if (priv->ul_active)
		regmap_write(r, MT6369_AFE_UL_SRC_CON1, 0x1);
}

static int mt6369_codec_dai_trigger(struct snd_pcm_substream *substream,
				    int cmd, struct snd_soc_dai *dai)
{
	struct mt6369_priv *priv = snd_soc_component_get_drvdata(dai->component);

	if (substream->stream != SNDRV_PCM_STREAM_PLAYBACK)
		return 0;

	switch (cmd) {
	case SNDRV_PCM_TRIGGER_START:
	case SNDRV_PCM_TRIGGER_RESUME:
	case SNDRV_PCM_TRIGGER_PAUSE_RELEASE:
		mt6369_dl_enable(priv);
		break;
	default:
		break;
	}

	return 0;
}

static const struct snd_soc_dai_ops mt6369_codec_dai_ops = {
	.trigger = mt6369_codec_dai_trigger,
};

static struct snd_soc_dai_driver mt6369_dai_driver[] = {
	{
		.name = "mt6369-snd-codec-aif1",
		.ops = &mt6369_codec_dai_ops,
		.playback = {
			.stream_name	= "mt6369-snd-codec-aif1 Playback",
			.channels_min	= 1,
			.channels_max	= 2,
			.rates		= SNDRV_PCM_RATE_8000_192000,
			.formats	= SNDRV_PCM_FMTBIT_S16_LE |
					  SNDRV_PCM_FMTBIT_S24_LE |
					  SNDRV_PCM_FMTBIT_S32_LE,
		},
		.capture = {
			.stream_name	= "mt6369-snd-codec-aif1 Capture",
			.channels_min	= 1,
			.channels_max	= 2,
			.rates		= SNDRV_PCM_RATE_8000_192000,
			.formats	= SNDRV_PCM_FMTBIT_S16_LE |
					  SNDRV_PCM_FMTBIT_S24_LE |
					  SNDRV_PCM_FMTBIT_S32_LE,
		},
	},
};

static int mt6369_platform_driver_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct mt6369_priv *priv;

	priv = devm_kzalloc(dev, sizeof(*priv), GFP_KERNEL);
	if (!priv)
		return -ENOMEM;

	priv->dev = dev;
	priv->lineout_gain = 0x09;	/* -1 dB, stock speaker default */
	priv->rcv_gain = MT6369_RCV_GAIN;	/* -10 dB, stock receiver default */
	priv->hp_gain = MT6369_DL_GAIN_N_10DB;
	priv->pga_gain = 4;		/* 24 dB */
	priv->regmap = dev_get_regmap(dev->parent, NULL);
	if (!priv->regmap)
		return dev_err_probe(dev, -ENODEV, "failed to get parent regmap\n");

	priv->accdet = mt6369_accdet_init(pdev, priv->regmap);
	if (IS_ERR(priv->accdet))
		return dev_err_probe(dev, PTR_ERR(priv->accdet),
				     "failed to set up the accessory detection\n");

	platform_set_drvdata(pdev, priv);

	return devm_snd_soc_register_component(dev, &mt6369_soc_component_driver,
					       mt6369_dai_driver,
					       ARRAY_SIZE(mt6369_dai_driver));
}

static const struct of_device_id mt6369_of_match[] = {
	{ .compatible = "mediatek,mt6369-sound" },
	{ /* sentinel */ }
};
MODULE_DEVICE_TABLE(of, mt6369_of_match);

static struct platform_driver mt6369_platform_driver = {
	.driver = {
		.name = "mt6369-sound",
		.of_match_table = mt6369_of_match,
	},
	.probe = mt6369_platform_driver_probe,
};
module_platform_driver(mt6369_platform_driver);

MODULE_DESCRIPTION("MediaTek MT6369 ALSA SoC codec driver");
MODULE_AUTHOR("Jan Benedikt <karagos01@gmail.com>");
MODULE_LICENSE("GPL");
