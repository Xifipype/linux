// SPDX-License-Identifier: GPL-2.0-only
/*
 * MediaTek video companion processor (VCP)
 *
 * A RISC-V core whose firmware runs the video codecs and scales the clocks of
 * the multimedia blocks. The boot loader decrypts the firmware into reserved
 * memory and the secure monitor starts it from there, so there is nothing to
 * load here. The driver switches the core on while it has users, passes
 * messages through the hardware mailboxes and owns the memory both sides share.
 *
 * The protocol follows drivers/misc/mediatek/vcp/rv in the kernel sources that
 * Nothing published for the CMF Phone 2 Pro,
 * Copyright (c) 2020-2021 MediaTek Inc.
 */

#include <linux/arm-smccc.h>
#include <linux/bitfield.h>
#include <linux/clk.h>
#include <linux/cleanup.h>
#include <linux/completion.h>
#include <linux/delay.h>
#include <linux/dma-mapping.h>
#include <linux/interrupt.h>
#include <linux/io.h>
#include <linux/iopoll.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/of_platform.h>
#include <linux/platform_device.h>
#include <linux/pm_runtime.h>
#include <linux/soc/mediatek/mtk-vcp.h>

#define MTK_SIP_VCP_CONTROL		0xc200052c
#define  VCP_OP_RESET_SET		2
#define  VCP_OP_RESET_RELEASE		3
#define MTK_SIP_DAPC_MMUP_CONTROL	0xc200052e

/* "cfg" registers */
#define VCP_TO_SPM_CLR			0x94
#define VCP_GIPC_IN_SET			0x98
#define  VCP_GIPC_HALT			BIT(13)

/* "core" registers */
#define VCP_WDT_IRQ			0x30
#define VCP_DRAM_ADDR			0x44
#define VCP_DRAM_SIZE			0x48
#define VCP_REBOOT(hart)		(0x54 + 4 * (hart))
#define  VCP_READY_TO_REBOOT		0x34
#define VCP_STATUS			0x70
#define  VCP_STATUS_HALTED		GENMASK(2, 0)

#define VCP_MBOX(n)			((n) * 0x1000)
#define VCP_MBOX_SET			0x100
#define VCP_MBOX_CLR			0x10c

#define VCP_NR_MBOX			5
#define VCP_IRQ_WDT			VCP_NR_MBOX
#define VCP_NR_IRQ			(VCP_NR_MBOX + 1)

#define VCP_READY_TIMEOUT_MS		800
#define VCP_SEND_TIMEOUT_US		(1000 * USEC_PER_MSEC)

/* All of the shared memory, the firmware gets its address when it starts */
#define VCP_MEM_SIZE			SZ_1M

/* Requests to the clock scaling service of the firmware */
#define MMDVFS_INIT			0
#define MMDVFSRC_INIT			8
#define MMDVFS_NO_OPP			8

/* Memory shared with it */
#define MMDVFS_FREERUN			0x004
#define MMDVFS_SYNC_FUNC		0x00c
#define MMDVFS_SYNC_DATA		0x010

/* Each message has a bit and, at eight times its number, a slot in a mailbox */
struct vcp_pin {
	u8 mbox;
	u8 tx;
	u8 rx;
	u8 words;
};

#define VCP_PIN_NONE			0xff

static const struct vcp_pin vcp_pins[MTK_VCP_IPI_NUM] = {
	[MTK_VCP_IPI_VDEC]	= { 0, 0, 9, MTK_VCP_MSG_WORDS },
	[MTK_VCP_IPI_VENC]	= { 2, 0, 11, MTK_VCP_MSG_WORDS },
	[MTK_VCP_IPI_READY]	= { 1, VCP_PIN_NONE, 13, 1 },
	[MTK_VCP_IPI_MMDVFS]	= { 1, 2, VCP_PIN_NONE, 2 },
};

static const struct {
	u32 offset;
	u32 size;
} vcp_mems[MTK_VCP_MEM_NUM] = {
	[MTK_VCP_MEM_VDEC]	= { 0x000000, 0x78000 },
	[MTK_VCP_MEM_VENC]	= { 0x078000, 0x12000 },
	[MTK_VCP_MEM_VDEC_PROP]	= { 0x08a000, 0x400 },
	[MTK_VCP_MEM_VENC_PROP]	= { 0x08b000, 0x400 },
	[MTK_VCP_MEM_VDEC_LOG]	= { 0x08c000, 0x400 },
	[MTK_VCP_MEM_VENC_LOG]	= { 0x08d000, 0x400 },
	[MTK_VCP_MEM_MMDVFS]	= { 0x08e000, 0x1000 },
};

static const char * const vcp_irq_names[VCP_NR_IRQ] = {
	"mbox0", "mbox1", "mbox2", "mbox3", "mbox4", "wdt",
};

struct vcp_irq {
	struct mtk_vcp *vcp;
	unsigned int mbox;
	int irq;
};

struct mtk_vcp {
	struct device *dev;
	void __iomem *cfg;
	void __iomem *core;
	void __iomem *mbox;
	struct clk *clk_26m;
	struct clk *clk_main;
	struct clk *clk_sel;
	struct vcp_irq irq[VCP_NR_IRQ];
	struct completion ready;
	void *mem;
	dma_addr_t mem_dma;
	bool warm;		/* the firmware kept its state in memory */
	bool in_reset;

	struct mutex tx_lock[MTK_VCP_IPI_NUM];	/* one message at a time */
	bool alive;

	struct mutex client_lock;	/* protects the clients */
	struct mtk_vcp_client client[MTK_VCP_IPI_CLIENTS];
};

static unsigned long vcp_smc(u32 fn, unsigned long arg0, unsigned long arg1)
{
	struct arm_smccc_res res;

	arm_smccc_smc(fn, arg0, arg1, 0, 0, 0, 0, 0, &res);
	return res.a0;
}

void *mtk_vcp_mem(struct mtk_vcp *vcp, enum mtk_vcp_mem id, dma_addr_t *dma,
		  size_t *size)
{
	if (dma)
		*dma = vcp->mem_dma + vcp_mems[id].offset;
	if (size)
		*size = vcp_mems[id].size;
	return vcp->mem + vcp_mems[id].offset;
}
EXPORT_SYMBOL_GPL(mtk_vcp_mem);

/* The device for memory that the firmware itself works on */
struct device *mtk_vcp_dma_dev(struct mtk_vcp *vcp)
{
	return vcp->dev;
}
EXPORT_SYMBOL_GPL(mtk_vcp_dma_dev);

/**
 * mtk_vcp_send() - send a message to the firmware
 * @vcp: the VCP
 * @id: which service gets it
 * @msg: the message, a multiple of 32 bits
 * @len: its length in bytes
 *
 * Waits until the firmware has taken the previous message of the same service.
 */
int mtk_vcp_send(struct mtk_vcp *vcp, enum mtk_vcp_ipi id, const void *msg,
		 size_t len)
{
	const struct vcp_pin *pin = &vcp_pins[id];
	void __iomem *mbox = vcp->mbox + VCP_MBOX(pin->mbox);
	u32 val;
	int ret;

	if (!IS_ALIGNED(len, 4) || len > pin->words * 4)
		return -EINVAL;

	guard(mutex)(&vcp->tx_lock[id]);

	if (!READ_ONCE(vcp->alive))
		return -EIO;

	ret = readl_poll_timeout(mbox + VCP_MBOX_SET, val, !(val & BIT(pin->tx)),
				 10, VCP_SEND_TIMEOUT_US);
	if (ret)
		return ret;

	__iowrite32_copy(mbox + pin->tx * 8, msg, len / 4);
	writel(BIT(pin->tx), mbox + VCP_MBOX_SET);

	return 0;
}
EXPORT_SYMBOL_GPL(mtk_vcp_send);

static void vcp_reset(struct mtk_vcp *vcp)
{
	u32 val;
	int i;

	if (vcp->in_reset)
		return;

	writel(VCP_GIPC_HALT, vcp->cfg + VCP_GIPC_IN_SET);
	for (i = 0; i < 2; i++)
		if (readl_poll_timeout(vcp->core + VCP_REBOOT(i), val,
				       val == VCP_READY_TO_REBOOT, 10, 200000))
			dev_warn(vcp->dev, "hart %d does not stop\n", i);
	fsleep(10);
	if (readl_poll_timeout(vcp->core + VCP_STATUS, val,
			       val == VCP_STATUS_HALTED, 100, 500000))
		dev_warn(vcp->dev, "core still busy, status %#x\n", val);

	vcp_smc(MTK_SIP_VCP_CONTROL, VCP_OP_RESET_SET, 1);
	vcp->in_reset = true;
}

/**
 * mtk_vcp_crash() - give up on the firmware
 * @vcp: the VCP
 *
 * To be called when the firmware does not answer. Stops it and tells all users.
 * It is started again once they have all let go of it.
 */
void mtk_vcp_crash(struct mtk_vcp *vcp)
{
	int i;

	if (!xchg(&vcp->alive, false))
		return;

	dev_err(vcp->dev, "firmware crashed\n");
	vcp_reset(vcp);

	guard(mutex)(&vcp->client_lock);
	for (i = 0; i < MTK_VCP_IPI_CLIENTS; i++)
		if (vcp->client[i].crash)
			vcp->client[i].crash(vcp->client[i].priv);
}
EXPORT_SYMBOL_GPL(mtk_vcp_crash);

static irqreturn_t vcp_wdt_thread(int irq, void *data)
{
	struct vcp_irq *virq = data;
	struct mtk_vcp *vcp = virq->vcp;

	writel(1, vcp->core + VCP_WDT_IRQ);
	mtk_vcp_crash(vcp);

	return IRQ_HANDLED;
}

static irqreturn_t vcp_mbox_thread(int irq, void *data)
{
	struct vcp_irq *virq = data;
	struct mtk_vcp *vcp = virq->vcp;
	void __iomem *mbox = vcp->mbox + VCP_MBOX(virq->mbox);
	u32 msg[MTK_VCP_IPI_CLIENTS][MTK_VCP_MSG_WORDS];
	u32 pending;
	int i;

	pending = readl(mbox + VCP_MBOX_CLR);
	if (!pending)
		return IRQ_NONE;

	for (i = 0; i < MTK_VCP_IPI_CLIENTS; i++)
		if (vcp_pins[i].mbox == virq->mbox &&
		    pending & BIT(vcp_pins[i].rx))
			__ioread32_copy(msg[i], mbox + vcp_pins[i].rx * 8,
					vcp_pins[i].words);

	/* The firmware may send the next message from here on */
	writel(1, vcp->cfg + VCP_TO_SPM_CLR);
	writel(pending, mbox + VCP_MBOX_CLR);

	if (vcp_pins[MTK_VCP_IPI_READY].mbox == virq->mbox &&
	    pending & BIT(vcp_pins[MTK_VCP_IPI_READY].rx))
		complete(&vcp->ready);

	for (i = 0; i < MTK_VCP_IPI_CLIENTS; i++) {
		if (vcp_pins[i].mbox != virq->mbox ||
		    !(pending & BIT(vcp_pins[i].rx)))
			continue;
		if (vcp->client[i].rx)
			vcp->client[i].rx(vcp->client[i].priv, msg[i]);
	}

	return IRQ_HANDLED;
}

static int vcp_mmdvfs_call(struct mtk_vcp *vcp, u8 func)
{
	dma_addr_t dma;
	u32 *mem = mtk_vcp_mem(vcp, MTK_VCP_MEM_MMDVFS, &dma, NULL);
	u32 msg[2], val;
	int ret;

	msg[0] = func | MMDVFS_NO_OPP << 8 | MMDVFS_NO_OPP << 16 |
		 upper_32_bits(dma) << 24;
	msg[1] = lower_32_bits(dma);

	WRITE_ONCE(mem[MMDVFS_SYNC_DATA / 4], 0);
	WRITE_ONCE(mem[MMDVFS_SYNC_FUNC / 4], BIT(func));

	ret = mtk_vcp_send(vcp, MTK_VCP_IPI_MMDVFS, msg, sizeof(msg));
	if (ret)
		return ret;

	ret = read_poll_timeout(READ_ONCE, val, val & BIT(func), 10,
				USEC_PER_SEC, false, mem[MMDVFS_SYNC_DATA / 4]);
	if (ret)
		return ret;

	WRITE_ONCE(mem[MMDVFS_SYNC_FUNC / 4], 0);
	return 0;
}

/* The firmware picks the clock rates of the codecs, nobody asks for a floor */
static int vcp_mmdvfs_init(struct mtk_vcp *vcp)
{
	static const struct {
		u16 offset;
		u16 num;
	} opps[] = {
		{ 0x030, 3 },	/* forced, per supply */
		{ 0x040, 3 },	/* voted, per supply */
		{ 0x050, 14 },	/* voted, per user */
		{ 0x1f0, 23 },	/* current, per user */
		{ 0x370, 14 },	/* current, per clock */
		{ 0x3b0, 14 },	/* minimum, per clock */
		{ 0x3f0, 14 },	/* forced, per clock */
		{ 0x450, 3 },	/* current, per supply */
		{ 0x460, 3 },	/* gear, per supply */
		{ 0x470, 3 },	/* forced voltage, per supply */
	};
	u32 *mem = mtk_vcp_mem(vcp, MTK_VCP_MEM_MMDVFS, NULL, NULL);
	int i, ret;

	if (!vcp->warm) {
		memset(mem, 0, vcp_mems[MTK_VCP_MEM_MMDVFS].size);
		mem[MMDVFS_FREERUN / 4] = 1;
		for (i = 0; i < ARRAY_SIZE(opps); i++)
			memset32(&mem[opps[i].offset / 4], MMDVFS_NO_OPP,
				 opps[i].num);
	}

	ret = vcp_mmdvfs_call(vcp, MMDVFS_INIT);
	if (ret)
		return ret;

	return vcp_mmdvfs_call(vcp, MMDVFSRC_INIT);
}

static void vcp_halt(struct mtk_vcp *vcp)
{
	int i;

	WRITE_ONCE(vcp->alive, false);
	for (i = 0; i < VCP_NR_IRQ; i++)
		disable_irq(vcp->irq[i].irq);

	vcp_reset(vcp);
	vcp_smc(MTK_SIP_DAPC_MMUP_CONTROL, 0, 0);

	clk_disable_unprepare(vcp->clk_sel);
	clk_disable_unprepare(vcp->clk_main);
	clk_disable_unprepare(vcp->clk_26m);
}

static int mtk_vcp_runtime_suspend(struct device *dev)
{
	vcp_halt(dev_get_drvdata(dev));
	return 0;
}

static int mtk_vcp_runtime_resume(struct device *dev)
{
	struct mtk_vcp *vcp = dev_get_drvdata(dev);
	int i, ret;

	ret = clk_prepare_enable(vcp->clk_26m);
	if (ret)
		return ret;
	ret = clk_prepare_enable(vcp->clk_main);
	if (ret)
		goto err_26m;
	ret = clk_prepare_enable(vcp->clk_sel);
	if (ret)
		goto err_main;

	vcp_smc(MTK_SIP_DAPC_MMUP_CONTROL, 1, 0);

	reinit_completion(&vcp->ready);
	for (i = 0; i < VCP_NR_IRQ; i++)
		enable_irq(vcp->irq[i].irq);

	/* The secure monitor passes these on, bits 32 to 35 come lowest */
	writel(lower_32_bits(vcp->mem_dma) | upper_32_bits(vcp->mem_dma),
	       vcp->core + VCP_DRAM_ADDR);
	writel(VCP_MEM_SIZE, vcp->core + VCP_DRAM_SIZE);

	/* Go through 26 MHz to write the mux even if it seems to be right */
	ret = clk_set_parent(vcp->clk_sel, vcp->clk_26m);
	if (!ret)
		ret = clk_set_parent(vcp->clk_sel, vcp->clk_main);
	if (ret)
		goto err_halt;

	vcp->in_reset = false;
	if (vcp_smc(MTK_SIP_VCP_CONTROL, VCP_OP_RESET_RELEASE, !vcp->warm)) {
		dev_err(dev, "secure monitor refused to start the firmware\n");
		ret = -EIO;
		goto err_halt;
	}

	if (!wait_for_completion_timeout(&vcp->ready,
					 msecs_to_jiffies(VCP_READY_TIMEOUT_MS))) {
		dev_err(dev, "firmware did not start\n");
		ret = -ETIMEDOUT;
		goto err_halt;
	}
	writel(0xff, vcp->cfg + VCP_TO_SPM_CLR);
	WRITE_ONCE(vcp->alive, true);

	ret = vcp_mmdvfs_init(vcp);
	if (ret) {
		dev_err(dev, "clock scaling did not start: %d\n", ret);
		goto err_halt;
	}
	vcp->warm = false;

	return 0;

err_halt:
	vcp->warm = false;
	vcp_halt(vcp);
	return ret;
err_main:
	clk_disable_unprepare(vcp->clk_main);
err_26m:
	clk_disable_unprepare(vcp->clk_26m);
	return ret;
}

/* The users have told their services to save their state by now */
static int mtk_vcp_suspend(struct device *dev)
{
	struct mtk_vcp *vcp = dev_get_drvdata(dev);

	vcp->warm = READ_ONCE(vcp->alive);
	return pm_runtime_force_suspend(dev);
}

static int mtk_vcp_resume(struct device *dev)
{
	return pm_runtime_force_resume(dev);
}

/**
 * mtk_vcp_start() - make sure that the firmware runs
 * @vcp: the VCP
 *
 * Every successful call needs one of mtk_vcp_stop(). Fails after a crash until
 * the last user has stopped using the VCP.
 */
int mtk_vcp_start(struct mtk_vcp *vcp)
{
	int i, ret;

	/* It may still be on from before a crash, turn it off then */
	for (i = 0; i < 2; i++) {
		ret = pm_runtime_resume_and_get(vcp->dev);
		if (ret) {
			/* Try again with the next user */
			pm_runtime_set_suspended(vcp->dev);
			return ret;
		}

		if (READ_ONCE(vcp->alive))
			return 0;

		pm_runtime_put_sync(vcp->dev);
	}

	return -EIO;
}
EXPORT_SYMBOL_GPL(mtk_vcp_start);

/* Turns the VCP off some time later, if that was the last user */
void mtk_vcp_stop(struct mtk_vcp *vcp)
{
	pm_runtime_put(vcp->dev);
}
EXPORT_SYMBOL_GPL(mtk_vcp_stop);

/**
 * mtk_vcp_set_client() - set who gets the messages of a service
 * @vcp: the VCP
 * @id: the service
 * @client: the receiver or NULL. The firmware must not run on behalf of it.
 */
void mtk_vcp_set_client(struct mtk_vcp *vcp, enum mtk_vcp_ipi id,
			const struct mtk_vcp_client *client)
{
	guard(mutex)(&vcp->client_lock);
	vcp->client[id] = client ? *client : (struct mtk_vcp_client){ };
}
EXPORT_SYMBOL_GPL(mtk_vcp_set_client);

/**
 * mtk_vcp_get() - get the VCP that a device refers to
 * @dev: device with a "mediatek,vcp" property, will be unbound before the VCP
 */
struct mtk_vcp *mtk_vcp_get(struct device *dev)
{
	struct device_node *np __free(device_node) =
		of_parse_phandle(dev->of_node, "mediatek,vcp", 0);
	struct platform_device *pdev;
	struct mtk_vcp *vcp;

	if (!np || !of_device_is_available(np))
		return ERR_PTR(-ENODEV);

	pdev = of_find_device_by_node(np);
	if (!pdev)
		return ERR_PTR(-EPROBE_DEFER);

	vcp = platform_get_drvdata(pdev);
	if (!vcp)
		vcp = ERR_PTR(-EPROBE_DEFER);
	else if (!device_link_add(dev, &pdev->dev, DL_FLAG_AUTOREMOVE_CONSUMER))
		vcp = ERR_PTR(-EINVAL);
	put_device(&pdev->dev);

	return vcp;
}
EXPORT_SYMBOL_GPL(mtk_vcp_get);

static int mtk_vcp_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct mtk_vcp *vcp;
	int i, ret;

	vcp = devm_kzalloc(dev, sizeof(*vcp), GFP_KERNEL);
	if (!vcp)
		return -ENOMEM;
	vcp->dev = dev;
	init_completion(&vcp->ready);

	ret = devm_mutex_init(dev, &vcp->client_lock);
	if (ret)
		return ret;
	for (i = 0; i < MTK_VCP_IPI_NUM; i++) {
		ret = devm_mutex_init(dev, &vcp->tx_lock[i]);
		if (ret)
			return ret;
	}

	vcp->cfg = devm_platform_ioremap_resource_byname(pdev, "cfg");
	if (IS_ERR(vcp->cfg))
		return PTR_ERR(vcp->cfg);
	vcp->core = devm_platform_ioremap_resource_byname(pdev, "core");
	if (IS_ERR(vcp->core))
		return PTR_ERR(vcp->core);
	vcp->mbox = devm_platform_ioremap_resource_byname(pdev, "mbox");
	if (IS_ERR(vcp->mbox))
		return PTR_ERR(vcp->mbox);

	vcp->clk_sel = devm_clk_get(dev, "sel");
	if (IS_ERR(vcp->clk_sel))
		return dev_err_probe(dev, PTR_ERR(vcp->clk_sel), "no sel clock\n");
	vcp->clk_main = devm_clk_get(dev, "main");
	if (IS_ERR(vcp->clk_main))
		return dev_err_probe(dev, PTR_ERR(vcp->clk_main), "no main clock\n");
	vcp->clk_26m = devm_clk_get(dev, "26m");
	if (IS_ERR(vcp->clk_26m))
		return dev_err_probe(dev, PTR_ERR(vcp->clk_26m), "no 26m clock\n");

	ret = dma_set_mask_and_coherent(dev, DMA_BIT_MASK(34));
	if (ret)
		return ret;
	vcp->mem = dmam_alloc_coherent(dev, VCP_MEM_SIZE, &vcp->mem_dma,
				       GFP_KERNEL);
	if (!vcp->mem)
		return -ENOMEM;

	for (i = 0; i < VCP_NR_IRQ; i++) {
		struct vcp_irq *virq = &vcp->irq[i];

		virq->vcp = vcp;
		virq->mbox = i;
		virq->irq = platform_get_irq_byname(pdev, vcp_irq_names[i]);
		if (virq->irq < 0)
			return virq->irq;
		ret = devm_request_threaded_irq(dev, virq->irq, NULL,
						i == VCP_IRQ_WDT ? vcp_wdt_thread :
								   vcp_mbox_thread,
						IRQF_ONESHOT | IRQF_NO_AUTOEN,
						NULL, virq);
		if (ret)
			return ret;
	}

	platform_set_drvdata(pdev, vcp);

	return devm_pm_runtime_enable(dev);
}

static const struct dev_pm_ops mtk_vcp_pm_ops = {
	RUNTIME_PM_OPS(mtk_vcp_runtime_suspend, mtk_vcp_runtime_resume, NULL)
	SYSTEM_SLEEP_PM_OPS(mtk_vcp_suspend, mtk_vcp_resume)
};

static const struct of_device_id mtk_vcp_of_match[] = {
	{ .compatible = "mediatek,mt6878-vcp" },
	{ }
};
MODULE_DEVICE_TABLE(of, mtk_vcp_of_match);

static struct platform_driver mtk_vcp_driver = {
	.probe = mtk_vcp_probe,
	.driver = {
		.name = "mtk-vcp",
		.of_match_table = mtk_vcp_of_match,
		.pm = pm_ptr(&mtk_vcp_pm_ops),
		/* The users have memory of this device */
		.suppress_bind_attrs = true,
	},
};
module_platform_driver(mtk_vcp_driver);

MODULE_DESCRIPTION("MediaTek video companion processor driver");
MODULE_LICENSE("GPL");
