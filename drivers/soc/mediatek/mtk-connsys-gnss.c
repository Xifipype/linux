// SPDX-License-Identifier: GPL-2.0
/*
 * GNSS receiver of the MediaTek connectivity subsystem (connsys)
 *
 * The receiver is a DSP next to the WiFi and Bluetooth cores. The secure
 * firmware (TF-A) owns its power control, its data link registers and its
 * program: everything goes through one SMC service, only the ring buffers of
 * the data link are ordinary memory. Opening the GNSS device powers the DSP
 * up and has the secure firmware feed it its program, from then on reads and
 * writes carry the frames of the DSP: satellite measurements and navigation
 * data in one direction, commands in the other one. The position is computed
 * by userspace.
 *
 * Only the first of the two data links (L1 band) is used.
 *
 * Based on the gps_drv_dl driver of MediaTek
 * Copyright (c) 2019 - 2021 MediaTek Inc.
 * and on the bring-up driver for the Volla Phone Plinius by Jan Benedikt.
 */

#include <linux/arm-smccc.h>
#include <linux/bitfield.h>
#include <linux/completion.h>
#include <linux/delay.h>
#include <linux/gnss.h>
#include <linux/interrupt.h>
#include <linux/io.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/pm.h>
#include <linux/soc/mediatek/mtk-connsys.h>
#include <linux/soc/mediatek/mtk_sip_svc.h>
#include <linux/unaligned.h>

/* Functions of the MTK_SIP_KERNEL_GPS_CONTROL service */
#define GPS_SMC_SET_FLAG		0x00
#define GPS_SMC_WAKEUP_CONNINFRA	0x01	/* returns 1 when awake */
#define GPS_SMC_COMMON_ON_PART1		0x02
#define GPS_SMC_COMMON_ON_PART2		0x03	/* data link memory >> 16 */
#define GPS_SMC_COMMON_ON_PART3		0x04
#define GPS_SMC_COMMON_ON_PART4		0x05
#define GPS_SMC_COMMON_ON_FAIL		0x08
#define GPS_SMC_COMMON_ON_INNER_FAIL	0x09
#define GPS_SMC_COMMON_ON_PART5		0x0a
#define GPS_SMC_PWR_STAT		0x0b
#define GPS_SMC_DSP_ON			0x0c	/* returns 0 without an ack */
#define GPS_SMC_USRT_CTRL		0x0d	/* link, on, dma, byte mode */
#define GPS_SMC_DSP_OFF			0x0e
#define GPS_SMC_COMMON_OFF_PART1	0x0f
#define GPS_SMC_COMMON_OFF_PART2	0x10
#define GPS_SMC_EMI_REQUEST		0x11
#define GPS_SMC_COMMON_OFF_PART3	0x12
#define GPS_SMC_MCUB_INFO		0x13	/* 0, flags, data0, data1 */
#define GPS_SMC_MCUB_CLEAR		0x14
#define GPS_SMC_POLL_RX_EMPTY		0x15
#define GPS_SMC_DMA_START		0x16
#define GPS_SMC_HAS_NODATA		0x19
#define GPS_SMC_CLEAR_NODATA		0x1a
#define GPS_SMC_DMA_LEFT		0x1b	/* returns 32-bit words */
#define GPS_SMC_DMA_STOP		0x1c
#define GPS_SMC_DMA_STATUS		0x1e	/* returns 1 when done */
#define GPS_SMC_BOOT_INFO		0x1f
#define GPS_SMC_SEND_FRAGMENT		0x20
#define GPS_SMC_SET_ADIE_ID		0x4a

#define GPS_FLAG_MAGIC			0xdb9db9
#define GPS_LINK_L1			0
#define GPS_DSP_L1			0

/* GPS_SMC_PWR_STAT, GPS_SMC_DSP_OFF */
#define GPS_L1_DSP_ON			0x0
#define GPS_L1_DSP_OFF			0x1
#define GPS_L1_DSP_CLEAR_PWR_STAT	0xc

/* GPS_SMC_BOOT_INFO */
#define GPS_BOOT_FRAGMENTS		GENMASK_ULL(15, 0)
#define GPS_BOOT_CODE_SIZE		GENMASK_ULL(31, 16)
#define GPS_BOOT_START_ADDR		GENMASK_ULL(47, 32)
#define GPS_BOOT_EXEC_ADDR		GENMASK_ULL(63, 48)
#define GPS_BOOT_CIPHER_KEY		GENMASK(15, 0)

/* Mailbox flags of the DSP */
#define GPS_MCUB_RAM_CODE_READY		BIT(0)
#define GPS_MCUB_RESET_DONE		BIT(3)
#define GPS_MCUB_DEAD_MASK		GENMASK(31, 16)
#define GPS_MCUB_DEAD			0xdead0000

/* DMA channels, they have the same number as their data link endpoint */
#define GPS_DMA_TX			0
#define GPS_DMA_RX			1

/* The data link memory is part of the connsys memory */
#define GPS_EMI_OFFSET			0xc00000
#define GPS_EMI_TX_RING			0x51000
#define GPS_EMI_RX_RING			0x57000
#define GPS_RING_SIZE			0x2000
#define GPS_RX_MAX			512

#define GPS_TIA2_RC_SEL_GPS		0x33333

/* Frames of the data link */
#define GPS_FRAME_START			0xf0aa
#define GPS_FRAME_END			0x0faa
#define GPS_FRAME_MAX			256
#define GPS_CMD_BOOT_INFO		0x08
#define GPS_CMD				0x05

struct mtk_gnss {
	struct device *dev;
	struct gnss_device *gdev;
	struct mtk_connsys *cs;
	void __iomem *tx_ring;
	void __iomem *rx_ring;
	void __iomem *md_status;	/* tells the modem to blank its bursts */
	void __iomem *rc_sel;
	u32 emi_page;
	int irqs[4];

	bool on;			/* the DSP runs its program */
	bool resume;
	struct completion reset_done;
	struct completion ram_code_ready;
	struct completion tx_done;
	struct completion rx_done;
	struct completion rx_burst;

	struct mutex lock;		/* DMA channels and memory request */
	unsigned int emi_users;
	bool rx_active;
	size_t rx_len;
	u8 rx_buf[GPS_RX_MAX];
};

static unsigned long mtk_gnss_smc(u32 op, unsigned long arg1, unsigned long arg2)
{
	struct arm_smccc_res res;

	arm_smccc_smc(MTK_SIP_KERNEL_GPS_CONTROL, op, arg1, arg2, 0, 0, 0, 0, &res);

	return res.a0;
}

static void mtk_gnss_usrt_ctrl(bool on)
{
	struct arm_smccc_res res;

	arm_smccc_smc(MTK_SIP_KERNEL_GPS_CONTROL, GPS_SMC_USRT_CTRL, GPS_LINK_L1,
		      on, 1, 0, 0, 0, &res);
}

/* Have the memory awake while a DMA channel runs */
static void mtk_gnss_emi_get(struct mtk_gnss *gnss)
{
	if (!gnss->emi_users++)
		mtk_gnss_smc(GPS_SMC_EMI_REQUEST, 1, 0);
}

static void mtk_gnss_emi_put(struct mtk_gnss *gnss)
{
	if (!--gnss->emi_users)
		mtk_gnss_smc(GPS_SMC_EMI_REQUEST, 0, 0);
}

/* Each transfer is over before the next one, so all start at offset 0 */
static void mtk_gnss_dma_start(unsigned int channel, size_t len)
{
	struct arm_smccc_res res;

	arm_smccc_smc(MTK_SIP_KERNEL_GPS_CONTROL, GPS_SMC_DMA_START, channel, 0,
		      channel, GPS_RING_SIZE / 4, len / 4, 0, &res);
}

static void mtk_gnss_rx_end(struct mtk_gnss *gnss, size_t left)
{
	gnss->rx_len = GPS_RX_MAX - min_t(size_t, left, GPS_RX_MAX);
	gnss->rx_active = false;
	mtk_gnss_emi_put(gnss);
	complete(&gnss->rx_done);
}

static void mtk_gnss_rx_stop(struct mtk_gnss *gnss)
{
	size_t left = mtk_gnss_smc(GPS_SMC_DMA_LEFT, GPS_DMA_RX, 0) * 4;

	mtk_gnss_smc(GPS_SMC_DMA_STOP, GPS_DMA_RX, 0);
	mtk_gnss_rx_end(gnss, left);
}

/* The DSP has data: fetch one burst, the interrupt stays masked meanwhile */
static irqreturn_t mtk_gnss_data_irq(int irq, void *data)
{
	struct mtk_gnss *gnss = data;

	mutex_lock(&gnss->lock);
	reinit_completion(&gnss->rx_done);
	gnss->rx_active = true;
	mtk_gnss_emi_get(gnss);
	mtk_gnss_dma_start(GPS_DMA_RX, GPS_RX_MAX);
	mutex_unlock(&gnss->lock);

	if (!wait_for_completion_timeout(&gnss->rx_done, msecs_to_jiffies(100))) {
		mutex_lock(&gnss->lock);
		if (gnss->rx_active)
			mtk_gnss_rx_stop(gnss);
		mutex_unlock(&gnss->lock);
	}

	memcpy_fromio(gnss->rx_buf, gnss->rx_ring, gnss->rx_len);
	if (READ_ONCE(gnss->on))
		gnss_insert_raw(gnss->gdev, gnss->rx_buf, gnss->rx_len);
	else
		complete(&gnss->rx_burst);

	return IRQ_HANDLED;
}

/* The DSP has nothing more to send */
static irqreturn_t mtk_gnss_nodata_irq(int irq, void *data)
{
	struct mtk_gnss *gnss = data;

	mutex_lock(&gnss->lock);
	if (gnss->rx_active)
		mtk_gnss_rx_stop(gnss);
	mtk_gnss_smc(GPS_SMC_CLEAR_NODATA, GPS_LINK_L1, 0);
	mutex_unlock(&gnss->lock);

	return IRQ_HANDLED;
}

static irqreturn_t mtk_gnss_dma_irq(int irq, void *data)
{
	struct mtk_gnss *gnss = data;

	mutex_lock(&gnss->lock);

	if (mtk_gnss_smc(GPS_SMC_DMA_STATUS, GPS_DMA_TX, 0)) {
		mtk_gnss_smc(GPS_SMC_DMA_STOP, GPS_DMA_TX, 0);
		complete(&gnss->tx_done);
	}

	if (mtk_gnss_smc(GPS_SMC_DMA_STATUS, GPS_DMA_RX, 0)) {
		mtk_gnss_smc(GPS_SMC_DMA_STOP, GPS_DMA_RX, 0);
		if (mtk_gnss_smc(GPS_SMC_HAS_NODATA, GPS_LINK_L1, 0))
			mtk_gnss_smc(GPS_SMC_CLEAR_NODATA, GPS_LINK_L1, 0);
		if (gnss->rx_active)
			mtk_gnss_rx_end(gnss, 0);
	}

	mutex_unlock(&gnss->lock);

	return IRQ_HANDLED;
}

static irqreturn_t mtk_gnss_mcub_irq(int irq, void *data)
{
	struct mtk_gnss *gnss = data;
	struct arm_smccc_res res;
	u32 flags;

	for (;;) {
		arm_smccc_smc(MTK_SIP_KERNEL_GPS_CONTROL, GPS_SMC_MCUB_INFO,
			      GPS_LINK_L1, 0, 0, 0, 0, 0, &res);
		flags = res.a1;
		if (res.a0 || !flags)
			return IRQ_HANDLED;

		if ((flags & GPS_MCUB_DEAD_MASK) == GPS_MCUB_DEAD) {
			dev_err(gnss->dev, "the connsys does not respond\n");
			disable_irq_nosync(irq);
			return IRQ_HANDLED;
		}

		mtk_gnss_smc(GPS_SMC_MCUB_CLEAR, GPS_LINK_L1, flags);

		if (flags & GPS_MCUB_RESET_DONE)
			complete(&gnss->reset_done);
		if (flags & GPS_MCUB_RAM_CODE_READY) {
			mtk_gnss_smc(GPS_SMC_PWR_STAT, GPS_L1_DSP_CLEAR_PWR_STAT, 0);
			complete(&gnss->ram_code_ready);
		}
	}
}

static int mtk_gnss_tx(struct mtk_gnss *gnss, const u8 *buf, size_t len)
{
	size_t padded = round_up(len, 4);
	int ret = 0;

	memcpy_toio(gnss->tx_ring, buf, len);
	memset_io(gnss->tx_ring + len, 0, padded - len);
	wmb();	/* the DMA reads the ring */

	mtk_gnss_smc(GPS_SMC_POLL_RX_EMPTY, GPS_LINK_L1, 0);
	reinit_completion(&gnss->tx_done);

	mutex_lock(&gnss->lock);
	mtk_gnss_emi_get(gnss);
	mtk_gnss_dma_start(GPS_DMA_TX, padded);
	mutex_unlock(&gnss->lock);

	if (!wait_for_completion_timeout(&gnss->tx_done, msecs_to_jiffies(100))) {
		dev_err(gnss->dev, "the DSP takes no data\n");
		mtk_gnss_smc(GPS_SMC_DMA_STOP, GPS_DMA_TX, 0);
		ret = -ETIMEDOUT;
	}

	mutex_lock(&gnss->lock);
	mtk_gnss_emi_put(gnss);
	mutex_unlock(&gnss->lock);

	return ret;
}

/* 0xaa only appears in the start and end marks of a frame */
static u8 *mtk_gnss_put(u8 *p, u8 val)
{
	if (val == 0xaa || val == 0xde) {
		*p++ = 0xde;
		*p++ = val == 0xaa ? 0xdf : 0xe0;
	} else {
		*p++ = val;
	}

	return p;
}

static int mtk_gnss_send(struct mtk_gnss *gnss, u8 id, const u8 *data, size_t len)
{
	const u8 head[] = { len + 4, 0, id, 0xfe };
	u8 frame[GPS_FRAME_MAX], *p = frame;
	u16 sum = 0;
	size_t i;

	put_unaligned_le16(GPS_FRAME_START, p);
	p += 2;
	for (i = 0; i < sizeof(head); i++) {
		p = mtk_gnss_put(p, head[i]);
		sum += head[i];
	}
	for (i = 0; i < len; i++) {
		p = mtk_gnss_put(p, data[i]);
		sum += data[i];
	}
	p = mtk_gnss_put(p, sum & 0xff);
	p = mtk_gnss_put(p, sum >> 8);
	put_unaligned_le16(GPS_FRAME_END, p);
	p += 2;

	return mtk_gnss_tx(gnss, frame, p - frame);
}

/*
 * Tell the boot code of the DSP about its program, then have the secure
 * firmware send it in encrypted fragments. The DSP answers each step.
 */
static int mtk_gnss_boot(struct mtk_gnss *gnss)
{
	/* The receiver settings behind the program geometry are the stock ones */
	u8 info[] = {
		0x1a, 0x00, 0x00, 0x00, 0x00, 0x00, 0xc3, 0x01, 0xa5, 0x02,
		0x00, 0x00, 0x00, 0x00,
		0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
		0x00, 0x00, 0x00, 0x00, 0x05, 0x00, 0x9d, 0x00, 0x6f, 0x3c,
		0x88, 0x89, 0x00, 0x00, 0x02, 0x00, 0xdc, 0x00, 0xc1, 0x00,
		0x28, 0x00, 0x5c, 0x4a, 0x1e, 0x00, 0xc5, 0x37, 0x28, 0x00,
		0x5c, 0x4a, 0x8f, 0x65, 0x07, 0x00, 0x01, 0x00, 0x28, 0x00,
		0xff, 0x00, 0x80, 0x00, 0x47, 0x00, 0x64, 0x00, 0x50, 0x00,
		0xd8, 0x00, 0x50, 0x00, 0xbb, 0x00, 0x03, 0x00, 0x3c, 0x00,
		0x6f, 0x00, 0x89, 0x00, 0x88, 0x00, 0x02, 0x00, 0xfb, 0x00,
		0x00, 0x00, 0x78, 0x68, 0x00, 0x0a, 0x00, 0x00, 0x01, 0x00,
		0x4e, 0x4f,
	};
	static const u8 start[] = { 0x32, 0x00, 0x00, 0x01, 0x00 };
	struct arm_smccc_res res;
	unsigned int i, fragments;
	int ret;

	arm_smccc_smc(MTK_SIP_KERNEL_GPS_CONTROL, GPS_SMC_BOOT_INFO, GPS_DSP_L1,
		      0, 0, 0, 0, 0, &res);
	if (!res.a1) {
		dev_err(gnss->dev, "the bootloader did not load the DSP program\n");
		return -ENOENT;
	}

	fragments = FIELD_GET(GPS_BOOT_FRAGMENTS, res.a1);
	put_unaligned_le16(FIELD_GET(GPS_BOOT_CODE_SIZE, res.a1), &info[14]);
	put_unaligned_le16(FIELD_GET(GPS_BOOT_START_ADDR, res.a1), &info[16]);
	put_unaligned_le16(FIELD_GET(GPS_BOOT_EXEC_ADDR, res.a1), &info[18]);
	put_unaligned_le16(FIELD_GET(GPS_BOOT_CIPHER_KEY, res.a2), &info[20]);
	put_unaligned_le16(fragments, &info[22]);

	reinit_completion(&gnss->rx_burst);
	ret = mtk_gnss_send(gnss, GPS_CMD_BOOT_INFO, info, sizeof(info));
	if (ret)
		return ret;
	wait_for_completion_timeout(&gnss->rx_burst, msecs_to_jiffies(10));

	for (i = 0; i < fragments; i++) {
		reinit_completion(&gnss->rx_burst);
		arm_smccc_smc(MTK_SIP_KERNEL_GPS_CONTROL, GPS_SMC_SEND_FRAGMENT,
			      GPS_DSP_L1, i, 0, 0, 0, 0, &res);
		if (res.a1 == 1) {
			dev_err(gnss->dev, "failed to send fragment %u\n", i);
			return -EIO;
		}
		/* A lost answer shows up as a missing start below */
		wait_for_completion_timeout(&gnss->rx_burst, msecs_to_jiffies(10));
	}

	WRITE_ONCE(gnss->on, true);
	ret = mtk_gnss_send(gnss, GPS_CMD, start, sizeof(start));
	if (ret)
		return ret;

	if (!wait_for_completion_timeout(&gnss->ram_code_ready, 5 * HZ)) {
		dev_err(gnss->dev, "the DSP does not start its program\n");
		return -ETIMEDOUT;
	}

	return 0;
}

static int mtk_gnss_common_on(struct mtk_gnss *gnss)
{
	/* returns 1 when awake; the others return -1 as an int on failure */
	if (mtk_gnss_smc(GPS_SMC_WAKEUP_CONNINFRA, 1, 0) != 1)
		return -ETIMEDOUT;

	/* The 32 kHz clock has to settle */
	usleep_range(200, 400);

	if ((int)mtk_gnss_smc(GPS_SMC_COMMON_ON_PART1, 0, 0) == -1)
		return -EIO;

	mtk_gnss_smc(GPS_SMC_COMMON_ON_PART2, gnss->emi_page, 0);
	mtk_gnss_smc(GPS_SMC_COMMON_ON_PART3, 1, 0);
	mtk_gnss_smc(GPS_SMC_SET_ADIE_ID, mtk_connsys_adie_id(gnss->cs), 0);

	if ((int)mtk_gnss_smc(GPS_SMC_COMMON_ON_PART4, 0, 0) == -1) {
		mtk_gnss_smc(GPS_SMC_COMMON_ON_INNER_FAIL, 0, 0);
		return -EIO;
	}

	if ((int)mtk_gnss_smc(GPS_SMC_COMMON_ON_PART5, 0, 0) == -1) {
		mtk_gnss_smc(GPS_SMC_COMMON_ON_FAIL, 0, 0);
		return -EIO;
	}

	writel(1, gnss->md_status);

	return 0;
}

static void mtk_gnss_common_off(struct mtk_gnss *gnss)
{
	writel(0, gnss->md_status);

	mtk_gnss_smc(GPS_SMC_COMMON_OFF_PART1, 0, 0);
	if (mtk_gnss_smc(GPS_SMC_COMMON_OFF_PART2, 0, 0))
		dev_warn(gnss->dev, "sleep protection does not engage\n");
	mtk_gnss_smc(GPS_SMC_EMI_REQUEST, 0, 0);
	mtk_gnss_smc(GPS_SMC_COMMON_OFF_PART3, 0, 0);
}

static void mtk_gnss_connsys_off(struct mtk_gnss *gnss)
{
	mtk_connsys_power_off(gnss->cs, MTK_CONNSYS_GPS);
	mtk_gnss_smc(GPS_SMC_SET_FLAG, GPS_FLAG_MAGIC, 0);
}

static int mtk_gnss_power_on(struct mtk_gnss *gnss)
{
	int ret;

	mtk_gnss_smc(GPS_SMC_SET_FLAG, GPS_FLAG_MAGIC, 1);

	ret = mtk_connsys_power_on(gnss->cs, MTK_CONNSYS_GPS);
	if (ret) {
		mtk_gnss_smc(GPS_SMC_SET_FLAG, GPS_FLAG_MAGIC, 0);
		return ret;
	}

	writel(readl(gnss->rc_sel) & ~GPS_TIA2_RC_SEL_GPS, gnss->rc_sel);

	ret = mtk_gnss_common_on(gnss);
	if (ret) {
		dev_err(gnss->dev, "failed to power on: %d\n", ret);
		goto err_connsys;
	}

	mtk_gnss_smc(GPS_SMC_PWR_STAT, GPS_L1_DSP_ON, 0);
	if (!mtk_gnss_smc(GPS_SMC_DSP_ON, GPS_LINK_L1, 0)) {
		dev_err(gnss->dev, "the DSP does not power on\n");
		ret = -ETIMEDOUT;
		goto err_common;
	}

	/* Three cycles of the 32 kHz clock */
	usleep_range(100, 200);
	mtk_gnss_usrt_ctrl(true);
	mtk_gnss_smc(GPS_SMC_WAKEUP_CONNINFRA, 0, 0);

	return 0;

err_common:
	mtk_gnss_smc(GPS_SMC_PWR_STAT, GPS_L1_DSP_OFF, 0);
	mtk_gnss_smc(GPS_SMC_DSP_OFF, GPS_L1_DSP_OFF, GPS_LINK_L1);
	mtk_gnss_common_off(gnss);
err_connsys:
	mtk_gnss_smc(GPS_SMC_WAKEUP_CONNINFRA, 0, 0);
	mtk_gnss_connsys_off(gnss);
	return ret;
}

static void mtk_gnss_power_off(struct mtk_gnss *gnss)
{
	mtk_gnss_smc(GPS_SMC_WAKEUP_CONNINFRA, 1, 0);
	mtk_gnss_usrt_ctrl(false);
	mtk_gnss_smc(GPS_SMC_PWR_STAT, GPS_L1_DSP_OFF, 0);
	mtk_gnss_smc(GPS_SMC_DSP_OFF, GPS_L1_DSP_OFF, GPS_LINK_L1);
	mtk_gnss_common_off(gnss);
	mtk_gnss_smc(GPS_SMC_WAKEUP_CONNINFRA, 0, 0);
	mtk_gnss_connsys_off(gnss);
}

static const struct {
	unsigned int index;
	const char *name;
	irq_handler_t handler;
} mtk_gnss_irqs[] = {
	{ 0, "gnss-data", mtk_gnss_data_irq },
	{ 1, "gnss-nodata", mtk_gnss_nodata_irq },
	{ 2, "gnss-mcub", mtk_gnss_mcub_irq },
	{ 6, "gnss-dma", mtk_gnss_dma_irq },
};

/* The data interrupt goes first, its handler waits for two of the others */
static void mtk_gnss_free_irqs(struct mtk_gnss *gnss, int num)
{
	int i;

	for (i = 0; i < num; i++)
		free_irq(gnss->irqs[i], gnss);
}

static void mtk_gnss_stop(struct mtk_gnss *gnss)
{
	static const u8 power_off[] = { 0x04, 0x00 };
	int i;

	if (!gnss->on)
		return;

	/* The DSP turns the radio off and resets itself */
	reinit_completion(&gnss->reset_done);
	for (i = 0; i < 3; i++)
		if (mtk_gnss_send(gnss, GPS_CMD, power_off, sizeof(power_off)))
			break;
	if (!wait_for_completion_timeout(&gnss->reset_done, msecs_to_jiffies(200)))
		dev_warn(gnss->dev, "the DSP does not turn itself off\n");

	WRITE_ONCE(gnss->on, false);
	mtk_gnss_free_irqs(gnss, ARRAY_SIZE(mtk_gnss_irqs));
	mtk_gnss_power_off(gnss);
}

static int mtk_gnss_start(struct mtk_gnss *gnss)
{
	int i, ret;

	reinit_completion(&gnss->reset_done);
	reinit_completion(&gnss->ram_code_ready);

	/* WiFi and Bluetooth must not start at the same time */
	mtk_connsys_bringup_begin(gnss->cs);
	ret = mtk_gnss_power_on(gnss);
	mtk_connsys_bringup_end(gnss->cs);
	if (ret)
		return ret;

	for (i = 0; i < ARRAY_SIZE(mtk_gnss_irqs); i++) {
		ret = request_threaded_irq(gnss->irqs[i], NULL, mtk_gnss_irqs[i].handler,
					   IRQF_ONESHOT, mtk_gnss_irqs[i].name, gnss);
		if (ret)
			goto err_irqs;
	}

	if (!wait_for_completion_timeout(&gnss->reset_done, msecs_to_jiffies(150))) {
		dev_err(gnss->dev, "the DSP does not come out of reset\n");
		ret = -ETIMEDOUT;
		goto err_irqs;
	}

	ret = mtk_gnss_boot(gnss);
	if (ret)
		goto err_irqs;

	return 0;

err_irqs:
	WRITE_ONCE(gnss->on, false);
	mtk_gnss_free_irqs(gnss, i);
	mtk_gnss_power_off(gnss);
	return ret;
}

static int mtk_gnss_open(struct gnss_device *gdev)
{
	return mtk_gnss_start(gnss_get_drvdata(gdev));
}

static void mtk_gnss_close(struct gnss_device *gdev)
{
	mtk_gnss_stop(gnss_get_drvdata(gdev));
}

static int mtk_gnss_write_raw(struct gnss_device *gdev, const unsigned char *buf,
			      size_t count)
{
	struct mtk_gnss *gnss = gnss_get_drvdata(gdev);
	int ret;

	/* Off after a failed resume */
	if (!gnss->on)
		return -EIO;

	ret = mtk_gnss_tx(gnss, buf, count);

	return ret ?: count;
}

static const struct gnss_operations mtk_gnss_ops = {
	.open		= mtk_gnss_open,
	.close		= mtk_gnss_close,
	.write_raw	= mtk_gnss_write_raw,
};

/* Userspace notices the restart from the tick count of the DSP */
static int mtk_gnss_suspend(struct device *dev)
{
	struct mtk_gnss *gnss = dev_get_drvdata(dev);

	gnss->resume = gnss->on;
	mtk_gnss_stop(gnss);

	return 0;
}

static int mtk_gnss_resume(struct device *dev)
{
	struct mtk_gnss *gnss = dev_get_drvdata(dev);

	return gnss->resume ? mtk_gnss_start(gnss) : 0;
}

static DEFINE_SIMPLE_DEV_PM_OPS(mtk_gnss_pm_ops, mtk_gnss_suspend, mtk_gnss_resume);

static int mtk_gnss_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct mtk_gnss *gnss;
	phys_addr_t emi;
	int i, ret;

	gnss = devm_kzalloc(dev, sizeof(*gnss), GFP_KERNEL);
	if (!gnss)
		return -ENOMEM;

	gnss->dev = dev;
	mutex_init(&gnss->lock);
	init_completion(&gnss->reset_done);
	init_completion(&gnss->ram_code_ready);
	init_completion(&gnss->tx_done);
	init_completion(&gnss->rx_done);
	init_completion(&gnss->rx_burst);
	platform_set_drvdata(pdev, gnss);

	gnss->cs = devm_mtk_connsys_get(dev);
	if (IS_ERR(gnss->cs))
		return dev_err_probe(dev, PTR_ERR(gnss->cs), "failed to get connsys\n");

	gnss->md_status = devm_platform_ioremap_resource_byname(pdev, "md_status");
	if (IS_ERR(gnss->md_status))
		return PTR_ERR(gnss->md_status);

	gnss->rc_sel = devm_platform_ioremap_resource_byname(pdev, "tia2_rc_sel");
	if (IS_ERR(gnss->rc_sel))
		return PTR_ERR(gnss->rc_sel);

	emi = mtk_connsys_emi_base(gnss->cs) + GPS_EMI_OFFSET;
	gnss->emi_page = emi >> 16;
	gnss->tx_ring = devm_ioremap(dev, emi + GPS_EMI_TX_RING, GPS_RING_SIZE);
	gnss->rx_ring = devm_ioremap(dev, emi + GPS_EMI_RX_RING, GPS_RING_SIZE);
	if (!gnss->tx_ring || !gnss->rx_ring)
		return -ENOMEM;

	for (i = 0; i < ARRAY_SIZE(mtk_gnss_irqs); i++) {
		gnss->irqs[i] = platform_get_irq(pdev, mtk_gnss_irqs[i].index);
		if (gnss->irqs[i] < 0)
			return gnss->irqs[i];
	}

	writel(0, gnss->md_status);

	gnss->gdev = gnss_allocate_device(dev);
	if (!gnss->gdev)
		return -ENOMEM;

	gnss->gdev->ops = &mtk_gnss_ops;
	gnss->gdev->type = GNSS_TYPE_MTK;
	gnss_set_drvdata(gnss->gdev, gnss);

	ret = gnss_register_device(gnss->gdev);
	if (ret)
		gnss_put_device(gnss->gdev);

	return ret;
}

static void mtk_gnss_remove(struct platform_device *pdev)
{
	struct mtk_gnss *gnss = platform_get_drvdata(pdev);

	gnss_deregister_device(gnss->gdev);
	gnss_put_device(gnss->gdev);
}

static const struct of_device_id mtk_gnss_of_match[] = {
	{ .compatible = "mediatek,mt6878-gps" },
	{ }
};
MODULE_DEVICE_TABLE(of, mtk_gnss_of_match);

static struct platform_driver mtk_gnss_driver = {
	.probe = mtk_gnss_probe,
	.remove = mtk_gnss_remove,
	.driver = {
		.name = "mtk-connsys-gnss",
		.of_match_table = mtk_gnss_of_match,
		.pm = pm_sleep_ptr(&mtk_gnss_pm_ops),
	},
};
module_platform_driver(mtk_gnss_driver);

MODULE_DESCRIPTION("MediaTek connsys GNSS receiver driver");
MODULE_LICENSE("GPL");
