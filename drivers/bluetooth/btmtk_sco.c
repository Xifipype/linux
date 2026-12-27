// SPDX-License-Identifier: GPL-2.0-only
/*
 * SCO audio of the MediaTek connsys Bluetooth
 *
 * The firmware of the BGF subsystem discards SCO packets on the HCI. It keeps
 * the audio of a (e)SCO link in its own memory instead, which the CPU and the
 * modem can both reach, and interrupts one of them whenever it has filled the
 * receive buffer and emptied the transmit buffer. A bit in infracfg selects who
 * that is. sound/soc/mediatek/common/mtk-btcvsd.c is the driver for the same
 * interface that offers the raw air data as a sound card.
 *
 * Here the buffers become ordinary HCI SCO packets, so that the Bluetooth stack
 * needs to know nothing about them. Transparent data (mSBC) passes unchanged.
 * CVSD is on the air format in the buffers, while the stack expects a controller
 * to convert it to linear samples: that happens here, as described in the
 * Bluetooth Core Specification, Vol 2, Part B, 9.2.
 */

#include <linux/bitfield.h>
#include <linux/bits.h>
#include <linux/interrupt.h>
#include <linux/io.h>
#include <linux/kfifo.h>
#include <linux/mfd/syscon.h>
#include <linux/minmax.h>
#include <linux/module.h>
#include <linux/platform_device.h>
#include <linux/regmap.h>
#include <linux/unaligned.h>

#include <net/bluetooth/bluetooth.h>
#include <net/bluetooth/hci_core.h>

#include "btmtk_sco.h"

/* registers: where the buffers are in the memory, and their state */
#define SCO_RX_ADDR		0x140
#define SCO_TX_ADDR		0x144
#define SCO_ADDR_MASK		GENMASK(15, 0)
#define SCO_CTL			0x148
#define SCO_CTL_VALID(n)	BIT(n)		/* packet n was received */
#define SCO_CTL_TYPE		GENMASK(20, 18)
#define SCO_CTL_TX_NREADY	BIT(21)
#define SCO_CTL_RX_READY	BIT(22)
#define SCO_CTL_TX_UNDERFLOW	BIT(23)		/* the firmware sends silence */
#define SCO_CTL_RX_OVERFLOW	BIT(24)
#define SCO_CTL_CODEC		GENMASK(26, 25)	/* 0: not told */
#define SCO_CTL_CODEC_CVSD	1
#define SCO_CTL_CODEC_MSBC	2
#define SCO_CTL_INTERRUPT	BIT(31)
#define SCO_CTL_ACK		(SCO_CTL_TX_NREADY | SCO_CTL_RX_READY | \
				 SCO_CTL_RX_OVERFLOW | SCO_CTL_INTERRUPT)
/* what a register reads while the chip sleeps */
#define SCO_ASLEEP		0xdeadfeed

/* infracfg: the interrupt goes to the modem instead of the CPU */
#define INFRA_MISC		0xf00
#define INFRA_MISC_SCO_TO_MD	BIT(11)

/* 64 kbit/s on the air: a buffer of 180 bytes lasts 22.5 ms, one of 120 15 ms */
#define SCO_BUF_SIZE		180
/* the size of the HCI packets, one mSBC frame */
#define SCO_PKT_SIZE		60
#define SCO_TX_MAX		(3 * SCO_BUF_SIZE)

#define CVSD_IDLE		0x55
#define CVSD_TAPS		64

struct btmtk_cvsd {
	int acc;		/* accumulator and step size, Q10 */
	int step;
	u8 bits;		/* the last four */
	u8 pos;
	s16 line[CVSD_TAPS];	/* delay line of the low-pass filter */
};

struct btmtk_sco {
	struct device *dev;
	void __iomem *reg;
	void __iomem *sram;
	struct regmap *infracfg;
	int irq;

	struct hci_dev *hdev;	/* set while a link is up */
	u16 handle;
	bool transparent;
	bool first;		/* the receive buffer is older than the link */

	/* air data; written by the TX work of the stack, read by the interrupt */
	DECLARE_KFIFO(tx, u8, 1024);
	struct btmtk_cvsd enc;
	struct btmtk_cvsd dec;
};

static const struct {
	u8 len;
	u8 num;
} btmtk_sco_types[] = {
	{ 30, 6 }, { 60, 3 }, { 90, 2 }, { 120, 1 }, { 10, 18 }, { 20, 9 },
};

/* Low-pass filter at 3.65 kHz for 64 kHz, Q15, the first half of 64 taps */
static const s16 btmtk_cvsd_fir[CVSD_TAPS / 2] = {
	-28, -38, -44, -43, -31, -6, 30, 75, 123, 166, 194, 197, 168, 100, -4,
	-138, -288, -433, -550, -612, -593, -474, -242, 103, 552, 1080, 1654,
	2232, 2767, 3217, 3540, 3710,
};

static int btmtk_cvsd_tap(unsigned int n)
{
	return btmtk_cvsd_fir[n < CVSD_TAPS / 2 ? n : CVSD_TAPS - 1 - n];
}

static void btmtk_cvsd_reset(struct btmtk_cvsd *c)
{
	memset(c, 0, sizeof(*c));
	c->step = 10 << 10;
	c->bits = 0x5;
}

/* One bit on the air, a set one is a step down. Returns the new sample. */
static int btmtk_cvsd_step(struct btmtk_cvsd *c, bool bit)
{
	int y;

	c->bits = (c->bits << 1 | bit) & 0xf;
	if (c->bits == 0 || c->bits == 0xf)
		c->step = min(c->step + (10 << 10), 1280 << 10);
	else
		c->step = max(c->step - (c->step >> 10), 10 << 10);

	y = clamp(c->acc + (bit ? -c->step : c->step),
		  S16_MIN * 1024, S16_MAX * 1024);
	c->acc = y - (y >> 5);
	return y >> 10;
}

/* 8 bits, the first on the air is the lowest, become one sample at 8 kHz */
static s16 btmtk_cvsd_decode(struct btmtk_cvsd *c, u8 air)
{
	int i, sum = 1 << 14;

	for (i = 0; i < 8; i++) {
		c->line[c->pos] = btmtk_cvsd_step(c, air >> i & 1);
		c->pos = (c->pos + 1) % CVSD_TAPS;
	}
	for (i = 0; i < CVSD_TAPS; i++)
		sum += btmtk_cvsd_tap(i) * c->line[(c->pos + i) % CVSD_TAPS];

	return clamp(sum >> 15, S16_MIN, S16_MAX);
}

static u8 btmtk_cvsd_encode(struct btmtk_cvsd *c, s16 sample)
{
	int i, n, sum;
	u8 air = 0;
	bool bit;

	c->pos = (c->pos + 1) % 8;
	c->line[c->pos] = sample;

	for (i = 0; i < 8; i++) {
		/* seven zeros between two samples cost a gain of 8 */
		sum = 1 << 11;
		for (n = 0; n < CVSD_TAPS / 8; n++)
			sum += btmtk_cvsd_tap(i + 8 * n) *
			       c->line[(c->pos - n) & 7];
		bit = clamp(sum >> 12, S16_MIN, S16_MAX) < c->acc >> 10;
		btmtk_cvsd_step(c, bit);
		air |= bit << i;
	}
	return air;
}

/*
 * Packets start at a multiple of four bytes. The memory takes no single bytes.
 */
static void btmtk_sco_copy_from(u8 *dst, const void __iomem *src,
				unsigned int len)
{
	unsigned int i;

	for (i = 0; i < len / 4 && !(len % 4); i++)
		put_unaligned(readl_relaxed(src + 4 * i), (u32 *)dst + i);
	for (i = 0; i < len / 2 && len % 4; i++)
		put_unaligned(readw_relaxed(src + 2 * i), (u16 *)dst + i);
}

static void btmtk_sco_copy_to(void __iomem *dst, const u8 *src,
			      unsigned int len)
{
	unsigned int i;

	for (i = 0; i < len / 4 && !(len % 4); i++)
		writel_relaxed(get_unaligned((u32 *)src + i), dst + 4 * i);
	for (i = 0; i < len / 2 && len % 4; i++)
		writew_relaxed(get_unaligned((u16 *)src + i), dst + 2 * i);
}

static void btmtk_sco_rx(struct btmtk_sco *sco, u32 ctl, unsigned int len,
			 unsigned int num)
{
	unsigned int size = sco->transparent ? SCO_PKT_SIZE : 2 * SCO_PKT_SIZE;
	u8 buf[SCO_BUF_SIZE];
	struct hci_sco_hdr *hdr;
	struct sk_buff *skb;
	unsigned int i, j;
	u32 addr;

	addr = readl_relaxed(sco->reg + SCO_RX_ADDR);
	if (addr == SCO_ASLEEP)
		return;
	addr &= SCO_ADDR_MASK;

	for (i = 0; i < num; i++) {
		btmtk_sco_copy_from(buf + i * len,
				    sco->sram + addr + i * ALIGN(len, 4), len);
		/* leave the gap to whoever decodes mSBC, and mute CVSD */
		if (!(ctl & SCO_CTL_VALID(i)))
			memset(buf + i * len, sco->transparent ? 0 : CVSD_IDLE,
			       len);
	}

	for (i = 0; i < len * num; i += SCO_PKT_SIZE) {
		skb = bt_skb_alloc(HCI_SCO_HDR_SIZE + size, GFP_KERNEL);
		if (!skb) {
			sco->hdev->stat.err_rx++;
			return;
		}
		hci_skb_pkt_type(skb) = HCI_SCODATA_PKT;
		hdr = skb_put(skb, HCI_SCO_HDR_SIZE);
		hdr->handle = cpu_to_le16(hci_handle_pack(sco->handle, 0));
		hdr->dlen = size;

		if (sco->transparent)
			skb_put_data(skb, buf + i, size);
		else
			for (j = 0; j < SCO_PKT_SIZE; j++)
				put_unaligned_le16(btmtk_cvsd_decode(&sco->dec, buf[i + j]),
						   skb_put(skb, 2));
		hci_recv_frame(sco->hdev, skb);
	}
}

static bool btmtk_sco_tx(struct btmtk_sco *sco, unsigned int len,
			 unsigned int num)
{
	u8 buf[SCO_BUF_SIZE];
	unsigned int i, codec;
	u32 addr;

	if (kfifo_len(&sco->tx) < len * num)
		return false;

	addr = readl_relaxed(sco->reg + SCO_TX_ADDR);
	if (addr == SCO_ASLEEP)
		return false;
	addr &= SCO_ADDR_MASK;

	if (!kfifo_out(&sco->tx, buf, len * num))
		return false;

	/* The link may have changed to the other codec */
	codec = FIELD_GET(SCO_CTL_CODEC, readl_relaxed(sco->reg + SCO_CTL));
	if (codec && codec != (sco->transparent ? SCO_CTL_CODEC_MSBC :
						  SCO_CTL_CODEC_CVSD))
		return false;

	for (i = 0; i < num; i++)
		btmtk_sco_copy_to(sco->sram + addr + i * ALIGN(len, 4),
				  buf + i * len, len);
	return true;
}

static irqreturn_t btmtk_sco_irq(int irq, void *data)
{
	struct btmtk_sco *sco = data;
	bool sent = false;
	unsigned int type;
	u32 ctl;

	ctl = readl_relaxed(sco->reg + SCO_CTL);
	if (ctl == SCO_ASLEEP)
		return IRQ_NONE;

	type = FIELD_GET(SCO_CTL_TYPE, ctl);
	if (ctl & SCO_CTL_INTERRUPT && type < ARRAY_SIZE(btmtk_sco_types)) {
		if (!sco->first)
			btmtk_sco_rx(sco, ctl, btmtk_sco_types[type].len,
				     btmtk_sco_types[type].num);
		sco->first = false;

		sent = btmtk_sco_tx(sco, btmtk_sco_types[type].len,
				    btmtk_sco_types[type].num);
	}

	/* order the buffer before its hand-over */
	writel(readl(sco->reg + SCO_CTL) & ~SCO_CTL_ACK, sco->reg + SCO_CTL);
	if (!sent)
		writel(readl(sco->reg + SCO_CTL) | SCO_CTL_TX_UNDERFLOW,
		       sco->reg + SCO_CTL);

	return IRQ_HANDLED;
}

/**
 * btmtk_sco_send() - Queue the audio of an HCI SCO packet
 * @sco: SCO audio, may be NULL
 * @skb: packet with its header, stays with the caller
 */
int btmtk_sco_send(struct btmtk_sco *sco, struct sk_buff *skb)
{
	const struct hci_sco_hdr *hdr = (void *)skb->data;
	const u8 *data = skb->data + HCI_SCO_HDR_SIZE;
	unsigned int i, len;

	if (!sco || !READ_ONCE(sco->hdev))
		return -ENODEV;
	if (skb->len < HCI_SCO_HDR_SIZE)
		return -EINVAL;
	if (hci_handle(__le16_to_cpu(hdr->handle)) != sco->handle)
		return -ENOTCONN;
	len = skb->len - HCI_SCO_HDR_SIZE;

	/* Drop what would only add to the delay */
	if (kfifo_len(&sco->tx) + (sco->transparent ? len : len / 2) > SCO_TX_MAX)
		return 0;

	if (sco->transparent) {
		kfifo_in(&sco->tx, data, len);
		return 0;
	}
	for (i = 0; i + 1 < len; i += 2)
		kfifo_put(&sco->tx,
			  btmtk_cvsd_encode(&sco->enc, get_unaligned_le16(data + i)));
	return 0;
}
EXPORT_SYMBOL_GPL(btmtk_sco_send);

static struct hci_conn *btmtk_sco_conn(struct hci_dev *hdev)
{
	struct hci_conn *conn;

	list_for_each_entry(conn, &hdev->conn_hash.list, list)
		if ((conn->type == SCO_LINK || conn->type == ESCO_LINK) &&
		    conn->state == BT_CONNECTED)
			return conn;
	return NULL;
}

/**
 * btmtk_sco_start() - Take over the audio of a new synchronous connection
 * @sco: SCO audio, may be NULL
 * @hdev: HCI device with the connection, locked
 * @transparent: true for mSBC, false for CVSD
 *
 * The chip has to stay awake from before this call until btmtk_sco_stop()
 * returned true. The firmware has buffers for one connection only.
 */
int btmtk_sco_start(struct btmtk_sco *sco, struct hci_dev *hdev,
		    bool transparent)
{
	struct hci_conn *conn;
	int ret;

	if (!sco)
		return -ENODEV;
	if (sco->hdev)
		return -EBUSY;
	conn = btmtk_sco_conn(hdev);
	if (!conn)
		return -ENOTCONN;

	kfifo_reset(&sco->tx);
	btmtk_cvsd_reset(&sco->enc);
	btmtk_cvsd_reset(&sco->dec);
	sco->handle = conn->handle;
	sco->transparent = transparent;
	sco->first = true;

	ret = regmap_clear_bits(sco->infracfg, INFRA_MISC, INFRA_MISC_SCO_TO_MD);
	if (ret)
		return ret;

	/* pairs with the check in btmtk_sco_send() */
	smp_store_release(&sco->hdev, hdev);
	enable_irq(sco->irq);
	return 0;
}
EXPORT_SYMBOL_GPL(btmtk_sco_start);

/**
 * btmtk_sco_stop() - Stop the audio unless its connection is still up
 * @sco: SCO audio, may be NULL
 * @hdev: HCI device, locked
 *
 * Return: true if the audio ran and is off now
 */
bool btmtk_sco_stop(struct btmtk_sco *sco, struct hci_dev *hdev)
{
	if (!sco || !sco->hdev || btmtk_sco_conn(hdev))
		return false;

	disable_irq(sco->irq);
	regmap_set_bits(sco->infracfg, INFRA_MISC, INFRA_MISC_SCO_TO_MD);
	WRITE_ONCE(sco->hdev, NULL);
	return true;
}
EXPORT_SYMBOL_GPL(btmtk_sco_stop);

/**
 * btmtk_sco_init() - Get the resources of the SCO audio
 * @pdev: device with the register regions "sco" and "sco-sram"
 *
 * Return: NULL if the device does not have them, an ERR_PTR() on failure
 */
struct btmtk_sco *btmtk_sco_init(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct btmtk_sco *sco;
	int ret;

	if (!platform_get_resource_byname(pdev, IORESOURCE_MEM, "sco"))
		return NULL;

	sco = devm_kzalloc(dev, sizeof(*sco), GFP_KERNEL);
	if (!sco)
		return ERR_PTR(-ENOMEM);
	sco->dev = dev;
	INIT_KFIFO(sco->tx);

	sco->reg = devm_platform_ioremap_resource_byname(pdev, "sco");
	if (IS_ERR(sco->reg))
		return ERR_CAST(sco->reg);
	sco->sram = devm_platform_ioremap_resource_byname(pdev, "sco-sram");
	if (IS_ERR(sco->sram))
		return ERR_CAST(sco->sram);

	sco->infracfg = syscon_regmap_lookup_by_phandle(dev->of_node,
							"mediatek,infracfg");
	if (IS_ERR(sco->infracfg))
		return dev_err_cast_probe(dev, sco->infracfg, "no infracfg\n");
	ret = regmap_set_bits(sco->infracfg, INFRA_MISC, INFRA_MISC_SCO_TO_MD);
	if (ret)
		return ERR_PTR(ret);

	sco->irq = platform_get_irq(pdev, 1);
	if (sco->irq < 0)
		return ERR_PTR(sco->irq);
	ret = devm_request_threaded_irq(dev, sco->irq, NULL, btmtk_sco_irq,
					IRQF_ONESHOT | IRQF_NO_AUTOEN,
					"btmtk_sco", sco);
	if (ret)
		return ERR_PTR(ret);

	return sco;
}
EXPORT_SYMBOL_GPL(btmtk_sco_init);

MODULE_DESCRIPTION("SCO audio of the MediaTek connsys Bluetooth");
MODULE_LICENSE("GPL");
