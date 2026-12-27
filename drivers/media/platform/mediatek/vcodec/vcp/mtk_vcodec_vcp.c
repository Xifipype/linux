// SPDX-License-Identifier: GPL-2.0-only
/*
 * MediaTek video codecs that are run by firmware on the VCP
 *
 * The firmware does all of the work, from parsing the stream to programming
 * the codec hardware. It gets commands with buffer addresses and shares a
 * structure per instance with the driver, in which it lists the buffers it is
 * done with. In turn it asks the driver for memory and for power.
 *
 * This file has what the decoder and the encoder have in common.
 *
 * The use of the firmware follows drivers/media/platform/mtk-vcodec in the
 * kernel sources that Nothing published for the CMF Phone 2 Pro,
 * Copyright (c) 2016 MediaTek Inc.
 */

#include <linux/clk.h>
#include <linux/cleanup.h>
#include <linux/dma-mapping.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/of_platform.h>
#include <linux/platform_device.h>
#include <linux/pm_opp.h>
#include <linux/pm_runtime.h>
#include <linux/sizes.h>
#include <linux/slab.h>
#include <media/v4l2-ioctl.h>
#include <media/videobuf2-dma-contig.h>

#include "mtk_vcodec_vcp.h"

/* A cache line of the VCP */
#define VCP_CACHE_LINE			128
#define VCODEC_MEM_MAX			SZ_512M

struct vcodec_buf {
	struct list_head list;
	struct device *dev;
	void *cpu;
	dma_addr_t dma;
	size_t size;
};

static bool vcodec_is_enc(struct vcodec_dev *vdev)
{
	return vdev->info->ipi == MTK_VCP_IPI_VENC;
}

static int vcodec_send(struct vcodec_dev *vdev, u32 service, const void *data,
		       size_t len)
{
	struct vcodec_ipi ipi = { .id = service, .len = len };

	memcpy(ipi.data, data, len);
	return mtk_vcp_send(vdev->vcp, vdev->info->ipi, &ipi,
			    ALIGN(offsetof(struct vcodec_ipi, data) + len, 4));
}

/**
 * vcodec_cmd() - let the firmware do something and wait for the end of it
 * @inst: the instance it is about
 * @cmd: the command, all but the head filled in
 * @len: size of the command
 * @msg_id: what to do
 * @timeout_ms: how long that may take
 *
 * Returns -EIO if the firmware is dead or died of this command, -EINVAL if it
 * refused.
 */
int vcodec_cmd(struct vcodec_inst *inst, struct vcodec_cmd *cmd, size_t len,
	       u32 msg_id, unsigned int timeout_ms)
{
	struct vcodec_dev *vdev = inst->vdev;
	bool frame = msg_id == VDEC_MSG_FRAME_BUFFER;
	typeof(vdev->chan[0]) *chan;
	int ret;

	chan = &vdev->chan[frame ? VCODEC_CHAN_FRAME : VCODEC_CHAN_MAIN];
	guard(mutex)(&chan->lock);

	if (READ_ONCE(inst->dead))
		return -EIO;

	cmd->msg_id = msg_id;
	cmd->inst_id = inst->id;
	/* Before that there is only the cookie to tell which instance it is */
	if (msg_id != vdev->info->msg_base)
		cmd->fw_inst = inst->fw_inst;

	reinit_completion(&chan->done);
	chan->status = 0;
	WRITE_ONCE(chan->ack, msg_id == VENC_MSG_BACKUP ? VENC_MSG_BACKUP_ACK :
							  msg_id + VCODEC_MSG_ACK);

	ret = vcodec_send(vdev, frame ? VCODEC_IPI_VDEC_RESOURCE :
					vdev->info->service, cmd, len);
	if (!ret && !wait_for_completion_timeout(&chan->done,
						 msecs_to_jiffies(timeout_ms)))
		ret = -ETIMEDOUT;
	WRITE_ONCE(chan->ack, 0);

	if (ret && !READ_ONCE(inst->dead)) {
		dev_err(vdev->dev, "no answer to command %#x: %d\n", msg_id, ret);
		mtk_vcp_crash(vdev->vcp);
	}
	if (ret || READ_ONCE(inst->dead))
		return -EIO;

	return chan->status ? -EINVAL : 0;
}

static struct device *vcodec_mem_dev(struct vcodec_dev *vdev, u32 type)
{
	switch (type) {
	case VCODEC_MEM_SW:
		return mtk_vcp_dma_dev(vdev->vcp);
	case VCODEC_MEM_HW:
	case VCODEC_MEM_HW_UBE:
		return vdev->dev;
	default:
		return NULL;
	}
}

static int vcodec_mem_alloc(struct vcodec_inst *inst, struct vcodec_mem *mem)
{
	struct vcodec_buf *buf;

	buf = kzalloc_obj(*buf);
	if (!buf)
		return -ENOMEM;

	buf->dev = vcodec_mem_dev(inst->vdev, mem->type);
	if (!buf->dev || !mem->len || mem->len > VCODEC_MEM_MAX)
		goto err;

	/* The firmware may fetch a bit more than it asked for */
	buf->size = ALIGN(mem->len, VCP_CACHE_LINE) + VCP_CACHE_LINE;
	buf->cpu = dma_alloc_attrs(buf->dev, buf->size, &buf->dma, GFP_KERNEL,
				   DMA_ATTR_NO_KERNEL_MAPPING);
	if (!buf->cpu)
		goto err;
	list_add_tail(&buf->list, &inst->mems);

	mem->iova = buf->dma;
	mem->pa = buf->dma;
	mem->cookie = buf->dma;
	return 0;

err:
	dev_err(inst->vdev->dev, "no memory of type %u, size %u for the firmware\n",
		mem->type, mem->len);
	kfree(buf);
	return -ENOMEM;
}

static void vcodec_buf_free(struct vcodec_buf *buf)
{
	list_del(&buf->list);
	dma_free_attrs(buf->dev, buf->size, buf->cpu, buf->dma,
		       DMA_ATTR_NO_KERNEL_MAPPING);
	kfree(buf);
}

static int vcodec_mem_free(struct vcodec_inst *inst, struct vcodec_mem *mem)
{
	struct vcodec_buf *buf;

	list_for_each_entry(buf, &inst->mems, list) {
		if (buf->dma == mem->iova) {
			vcodec_buf_free(buf);
			return 0;
		}
	}

	return -ENOENT;
}

/* The shared area may be asked for before there is any instance */
static void vcodec_mem_shared(struct vcodec_dev *vdev, struct vcodec_mem_msg *msg)
{
	const struct vcodec_info *info = vdev->info;
	dma_addr_t dma;
	size_t size;

	mtk_vcp_mem(vdev->vcp, info->mem, &dma, &size);
	msg->mem.iova = dma;
	msg->mem.pa = dma;
	msg->mem.cookie = dma;
	msg->mem.len = size;

	/* The VCP takes bits 32 to 35 of an address in the lowest ones */
	mtk_vcp_mem(vdev->vcp, info->prop, &dma, NULL);
	msg->aux[0] = lower_32_bits(dma) | upper_32_bits(dma);
	mtk_vcp_mem(vdev->vcp, info->log, &dma, NULL);
	msg->aux[1] = lower_32_bits(dma) | upper_32_bits(dma);
}

static int vcodec_init_done(struct vcodec_inst *inst, struct vcodec_init_ack *ack)
{
	const struct vcodec_info *info = inst->vdev->info;
	dma_addr_t dma;
	size_t size;
	void *mem;
	u32 offset;

	/* The firmware sees the memory elsewhere, but only the top differs */
	mem = mtk_vcp_mem(inst->vdev->vcp, info->mem, &dma, &size);
	offset = (ack->fw_inst & GENMASK(27, 0)) - (dma & GENMASK(27, 0));
	if (offset > size - info->vsi_size || !IS_ALIGNED(offset, 8)) {
		dev_err(inst->vdev->dev, "bad instance address %#llx\n",
			ack->fw_inst);
		return -EINVAL;
	}

	inst->fw_inst = ack->fw_inst;
	inst->vsi = mem + offset;
	return 0;
}

static void vcodec_done(struct vcodec_dev *vdev, u32 msg_id, s32 status)
{
	int i;

	for (i = 0; i < VCODEC_CHAN_NUM; i++) {
		if (READ_ONCE(vdev->chan[i].ack) != msg_id)
			continue;
		vdev->chan[i].status = status;
		complete(&vdev->chan[i].done);
	}
}

static int vcodec_power(struct vcodec_dev *vdev, bool on)
{
	int ret;

	if (on) {
		ret = pm_runtime_resume_and_get(vdev->dev);
		if (ret)
			return ret;
		vdev->num_powered++;
	} else if (vdev->num_powered) {
		vdev->num_powered--;
		pm_runtime_put(vdev->dev);
	}

	return 0;
}

/* Runs in a thread of the VCP driver, one message after the other */
static void vcodec_rx(void *priv, const void *data)
{
	struct vcodec_dev *vdev = priv;
	struct vcodec_ipi ipi;
	bool enc = vcodec_is_enc(vdev);
	u32 reply, len = enc ? sizeof(struct venc_msg) + 8 :
			       sizeof(struct vdec_msg) + 16;
	struct vcodec_inst *inst;
	s32 status = 0;
	u64 cookie;
	s32 *st;
	int ret = 0;

	memcpy(&ipi, data, sizeof(ipi));
	cookie = enc ? ipi.enc.cookie : ipi.dec.cookie;
	st = enc ? &ipi.enc.status : &ipi.dec.status;
	reply = ipi.msg_id + VCODEC_MSG_ACK;

	if ((ipi.msg_id == VDEC_MSG_MEM_ALLOC || ipi.msg_id == VENC_MSG_MEM_ALLOC) &&
	    ipi.mem.mem.type == VCODEC_MEM_SHARED) {
		vcodec_mem_shared(vdev, &ipi.mem);
		*st = 0;
		len = sizeof(ipi.mem);
		goto reply;
	}

	mutex_lock(&vdev->insts_lock);
	inst = cookie <= U32_MAX ? xa_load(&vdev->insts, cookie) : NULL;
	if (!inst || inst->dead) {
		mutex_unlock(&vdev->insts_lock);
		dev_warn(vdev->dev, "message %#x for nobody\n", ipi.msg_id);
		return;
	}

	switch (ipi.msg_id) {
	case VDEC_MSG_LOCK_CORE:
	case VDEC_MSG_LOCK_LAT:
	case VENC_MSG_POWER_ON:
		ret = vcodec_power(vdev, true);
		status = *st;
		break;
	case VDEC_MSG_UNLOCK_CORE:
	case VDEC_MSG_UNLOCK_LAT:
	case VENC_MSG_POWER_OFF:
		ret = vcodec_power(vdev, false);
		status = *st;
		break;
	case VDEC_MSG_MEM_ALLOC:
	case VENC_MSG_MEM_ALLOC:
		status = vcodec_mem_alloc(inst, &ipi.mem.mem);
		if (status) {
			ipi.mem.mem.iova = 0;
			ipi.mem.mem.pa = 0;
		}
		len = sizeof(ipi.mem);
		break;
	case VDEC_MSG_MEM_FREE:
	case VENC_MSG_MEM_FREE:
		status = vcodec_mem_free(inst, &ipi.mem.mem);
		len = sizeof(ipi.mem);
		break;
	case VDEC_MSG_PUT_FRAMES:
	case VENC_MSG_PUT_BUFFER:
		if (enc || !ipi.check.no_frames)
			vdev->info->frames(inst);
		v4l2_m2m_try_schedule(inst->fh.m2m_ctx);
		status = *st;
		break;
	case VDEC_MSG_CHECK_CODEC:
		reply = VDEC_MSG_CHECK_CODEC_ACK;
		fallthrough;
	case VENC_MSG_CHECK_CODEC:
		if (ipi.check.codec != vdev->info->codec(inst))
			status = -1;
		break;
	case VDEC_MSG_WAIT_IRQ:
	case VENC_MSG_WAIT_IRQ:
		/* The interrupts go to the VCP */
		status = -1;
		break;
	case VENC_MSG_GET_BS_BUFFER:
		/* Only for the low latency mode */
		status = -1;
		len = sizeof(struct venc_get_bs_msg);
		break;
	default:
		if (ipi.msg_id == vdev->info->msg_base + VCODEC_MSG_ACK && !*st)
			*st = vcodec_init_done(inst, &ipi.init);
		if ((ipi.msg_id & 0xf000) == vdev->info->msg_base + VCODEC_MSG_ACK)
			vcodec_done(vdev, ipi.msg_id, *st);
		else
			dev_warn(vdev->dev, "unknown message %#x\n", ipi.msg_id);
		mutex_unlock(&vdev->insts_lock);
		return;
	}
	ipi.dec.inst_id = inst->id;
	*st = status;
	mutex_unlock(&vdev->insts_lock);

	if (ret) {
		dev_err(vdev->dev, "no power for the codec: %d\n", ret);
		mtk_vcp_crash(vdev->vcp);
		return;
	}

reply:
	ipi.msg_id = reply;
	ret = vcodec_send(vdev, vdev->info->service, ipi.data, len);
	if (ret)
		dev_err(vdev->dev, "answer %#x got lost: %d\n", reply, ret);
}

static void vcodec_crash(void *priv)
{
	struct vcodec_dev *vdev = priv;
	struct vcodec_inst *inst;
	unsigned long id;
	int i;

	guard(mutex)(&vdev->insts_lock);

	xa_for_each(&vdev->insts, id, inst) {
		if (inst->dead)
			continue;
		WRITE_ONCE(inst->dead, true);
		vdev->info->crash(inst);
		/* Others can start it again, even if this one is never closed */
		mtk_vcp_stop(vdev->vcp);
	}
	for (i = 0; i < VCODEC_CHAN_NUM; i++)
		complete(&vdev->chan[i].done);
	while (vdev->num_powered)
		vcodec_power(vdev, false);
}

static void vcodec_inst_forget(struct vcodec_inst *inst)
{
	struct vcodec_dev *vdev = inst->vdev;

	guard(mutex)(&vdev->insts_lock);

	xa_erase(&vdev->insts, inst->id);
	inst->id = 0;
	if (!inst->dead)
		mtk_vcp_stop(vdev->vcp);
}

/* The clock that the instance needs. The voltage goes with it. */
void vcodec_inst_set_load(struct vcodec_inst *inst, unsigned long hz)
{
	struct vcodec_dev *vdev = inst->vdev;
	struct dev_pm_opp *opp;
	unsigned long freq;
	int ret;

	if (!vdev->scale)
		return;

	guard(mutex)(&vdev->insts_lock);

	vdev->load += hz - inst->load;
	inst->load = hz;
	freq = vdev->load;
	opp = dev_pm_opp_find_freq_ceil(vdev->dev, &freq);
	if (IS_ERR(opp)) {
		freq = ULONG_MAX;
		opp = dev_pm_opp_find_freq_floor(vdev->dev, &freq);
	}
	if (IS_ERR(opp))
		return;

	ret = dev_pm_opp_set_opp(vdev->dev, opp);
	dev_pm_opp_put(opp);
	if (ret)
		dev_warn(vdev->dev, "no %lu Hz: %d\n", freq, ret);
}

/* Create an instance in the firmware, start that if necessary */
int vcodec_inst_start(struct vcodec_inst *inst)
{
	struct vcodec_dev *vdev = inst->vdev;
	union {
		struct vcodec_cmd cmd;
		struct vdec_msg dec;
		struct venc_msg enc;
	} init = { };
	int ret;

	ret = mtk_vcp_start(vdev->vcp);
	if (ret)
		return ret;

	inst->dead = false;
	mutex_lock(&vdev->insts_lock);
	ret = xa_alloc(&vdev->insts, &inst->id, inst, xa_limit_31b, GFP_KERNEL);
	mutex_unlock(&vdev->insts_lock);
	if (ret) {
		mtk_vcp_stop(vdev->vcp);
		return ret;
	}

	if (vcodec_is_enc(vdev))
		init.enc.cookie = inst->id;
	else
		init.dec.cookie = inst->id;
	ret = vcodec_cmd(inst, &init.cmd, sizeof(init), vdev->info->msg_base,
			 VCODEC_TIMEOUT_MS);
	if (ret)
		vcodec_inst_forget(inst);

	return ret;
}

void vcodec_inst_stop(struct vcodec_inst *inst)
{
	struct vcodec_dev *vdev = inst->vdev;
	struct vcodec_buf *buf, *tmp;
	struct vdec_reset_cmd deinit = { };

	if (!inst->id)
		return;

	/* It must not use the memory any more, one way or the other */
	if (vcodec_cmd(inst, &deinit.cmd, sizeof(deinit),
		       vcodec_is_enc(vdev) ? VENC_MSG_DEINIT : VDEC_MSG_DEINIT,
		       VCODEC_TIMEOUT_MS) == -EINVAL)
		mtk_vcp_crash(vdev->vcp);

	vcodec_inst_set_load(inst, 0);
	vcodec_inst_forget(inst);
	list_for_each_entry_safe(buf, tmp, &inst->mems, list)
		vcodec_buf_free(buf);
}

int vcodec_inst_open(struct vcodec_inst *inst, struct file *file,
		     int (*queue_init)(void *priv, struct vb2_queue *src_vq,
				       struct vb2_queue *dst_vq))
{
	struct vcodec_dev *vdev = video_drvdata(file);
	int ret;

	inst->vdev = vdev;
	INIT_LIST_HEAD(&inst->mems);
	mutex_init(&inst->queue_lock);
	v4l2_fh_init(&inst->fh, vdev->vdev);
	inst->fh.ctrl_handler = &inst->ctrls;

	inst->fh.m2m_ctx = v4l2_m2m_ctx_init(vdev->m2m_dev, inst, queue_init);
	if (IS_ERR(inst->fh.m2m_ctx)) {
		ret = PTR_ERR(inst->fh.m2m_ctx);
		v4l2_fh_exit(&inst->fh);
		return ret;
	}
	inst->fh.m2m_ctx->q_lock = &inst->queue_lock;
	v4l2_fh_add(&inst->fh, file);

	return 0;
}

void vcodec_inst_close(struct vcodec_inst *inst, struct file *file)
{
	struct v4l2_m2m_ctx *m2m = inst->fh.m2m_ctx;

	mutex_lock(&inst->queue_lock);
	/*
	 * Take the buffers away from the firmware first. Its messages and a
	 * crash need the queues until the instance is gone.
	 */
	v4l2_m2m_streamoff(file, m2m, V4L2_BUF_TYPE_VIDEO_OUTPUT_MPLANE);
	v4l2_m2m_streamoff(file, m2m, V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE);
	vcodec_inst_stop(inst);
	v4l2_m2m_ctx_release(m2m);
	mutex_unlock(&inst->queue_lock);
	v4l2_ctrl_handler_free(&inst->ctrls);
	v4l2_fh_del(&inst->fh, file);
	v4l2_fh_exit(&inst->fh);
}

/* Take the next entry of a list of the firmware, returns its position or -1 */
int vcodec_list_pop(u32 *read, u32 *count)
{
	u32 pos = READ_ONCE(*read), num = READ_ONCE(*count);

	if (!num || num > VCODEC_LIST_LEN || pos >= VCODEC_LIST_LEN)
		return -1;

	WRITE_ONCE(*read, (pos + 1) % VCODEC_LIST_LEN);
	WRITE_ONCE(*count, num - 1);
	return pos;
}

/* The cookie of a buffer is its index plus one */
struct vb2_v4l2_buffer *vcodec_find_buf(struct vb2_queue *q, u64 cookie)
{
	struct vb2_buffer *vb = NULL;

	if (cookie && cookie <= q->max_num_buffers)
		vb = vb2_get_buffer(q, cookie - 1);

	return vb ? to_vb2_v4l2_buffer(vb) : NULL;
}

void vcodec_buf_done(struct vcodec_inst *inst, struct vb2_v4l2_buffer *vbuf,
		     enum vb2_buffer_state state)
{
	vbuf->sequence = inst->sequence[V4L2_TYPE_IS_OUTPUT(vbuf->vb2_buf.type)]++;
	v4l2_m2m_buf_done(vbuf, state);
}

int vcodec_querycap(struct file *file, void *priv, struct v4l2_capability *cap)
{
	struct vcodec_dev *vdev = video_drvdata(file);

	strscpy(cap->driver, "mtk-vcodec-vcp", sizeof(cap->driver));
	strscpy(cap->card, vdev->info->name, sizeof(cap->card));
	return 0;
}

static int vcodec_link_larb(struct device *dev)
{
	struct device_node *np __free(device_node) =
		of_parse_phandle(dev->of_node, "mediatek,larb", 0);
	struct platform_device *larb;
	int ret = 0;

	if (!np)
		return dev_err_probe(dev, -EINVAL, "no mediatek,larb\n");

	larb = of_find_device_by_node(np);
	if (!larb)
		return -EPROBE_DEFER;

	if (!platform_get_drvdata(larb))
		ret = -EPROBE_DEFER;
	else if (!device_link_add(dev, &larb->dev, DL_FLAG_PM_RUNTIME |
						   DL_FLAG_AUTOREMOVE_CONSUMER))
		ret = -EINVAL;
	put_device(&larb->dev);

	return ret;
}

static int vcodec_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct mtk_vcp_client client = {
		.rx = vcodec_rx,
		.crash = vcodec_crash,
	};
	struct dev_pm_opp_config opp_config = {
		.clk_names = (const char * const []){ "sel", NULL },
		.regulator_names = (const char * const []){ "dvfsrc-vcore", NULL },
	};
	struct vcodec_dev *vdev;
	struct video_device *vfd;
	int i, ret;

	vdev = devm_kzalloc(dev, sizeof(*vdev), GFP_KERNEL);
	if (!vdev)
		return -ENOMEM;
	vdev->dev = dev;
	vdev->info = of_device_get_match_data(dev);
	xa_init_flags(&vdev->insts, XA_FLAGS_ALLOC1);
	mutex_init(&vdev->lock);
	mutex_init(&vdev->insts_lock);
	for (i = 0; i < VCODEC_CHAN_NUM; i++) {
		mutex_init(&vdev->chan[i].lock);
		init_completion(&vdev->chan[i].done);
	}

	vdev->vcp = mtk_vcp_get(dev);
	if (IS_ERR(vdev->vcp))
		return dev_err_probe(dev, PTR_ERR(vdev->vcp), "no VCP\n");
	ret = vcodec_link_larb(dev);
	if (ret)
		return ret;
	vdev->clk = devm_clk_get(dev, NULL);
	if (IS_ERR(vdev->clk))
		return dev_err_probe(dev, PTR_ERR(vdev->clk), "no clock\n");

	/* Without a vote for the voltage the clock has to stay where it is */
	if (device_property_present(dev, "dvfsrc-vcore-supply")) {
		ret = devm_pm_opp_set_config(dev, &opp_config);
		if (ret < 0)
			return dev_err_probe(dev, ret, "no voltage\n");
		ret = devm_pm_opp_of_add_table(dev);
		if (ret)
			return dev_err_probe(dev, ret, "no operating points\n");
		vdev->scale = true;
	}

	ret = dma_set_mask_and_coherent(dev, DMA_BIT_MASK(34));
	if (ret)
		return ret;
	vb2_dma_contig_set_max_seg_size(dev, UINT_MAX);
	vb2_dma_contig_set_max_seg_size(mtk_vcp_dma_dev(vdev->vcp), UINT_MAX);

	platform_set_drvdata(pdev, vdev);
	ret = devm_pm_runtime_enable(dev);
	if (ret)
		return ret;

	/* No command to the firmware while the system goes to sleep */
	vdev->wq = devm_alloc_workqueue(dev, "%s", WQ_FREEZABLE | WQ_UNBOUND, 0,
					dev_name(dev));
	if (!vdev->wq)
		return -ENOMEM;

	ret = v4l2_device_register(dev, &vdev->v4l2_dev);
	if (ret)
		return ret;
	vdev->m2m_dev = v4l2_m2m_init(vdev->info->m2m_ops);
	if (IS_ERR(vdev->m2m_dev)) {
		ret = PTR_ERR(vdev->m2m_dev);
		goto err_v4l2;
	}

	vfd = video_device_alloc();
	if (!vfd) {
		ret = -ENOMEM;
		goto err_m2m;
	}
	strscpy(vfd->name, vdev->info->name, sizeof(vfd->name));
	vfd->fops = vdev->info->fops;
	vfd->ioctl_ops = vdev->info->ioctl_ops;
	vfd->release = video_device_release;
	vfd->lock = &vdev->lock;
	vfd->v4l2_dev = &vdev->v4l2_dev;
	vfd->vfl_dir = VFL_DIR_M2M;
	vfd->device_caps = V4L2_CAP_VIDEO_M2M_MPLANE | V4L2_CAP_STREAMING;
	video_set_drvdata(vfd, vdev);
	vdev->vdev = vfd;

	client.priv = vdev;
	mtk_vcp_set_client(vdev->vcp, vdev->info->ipi, &client);

	ret = video_register_device(vfd, VFL_TYPE_VIDEO, -1);
	if (ret) {
		video_device_release(vfd);
		goto err_client;
	}

	return 0;

err_client:
	mtk_vcp_set_client(vdev->vcp, vdev->info->ipi, NULL);
err_m2m:
	v4l2_m2m_release(vdev->m2m_dev);
err_v4l2:
	v4l2_device_unregister(&vdev->v4l2_dev);
	return ret;
}

static void vcodec_remove(struct platform_device *pdev)
{
	struct vcodec_dev *vdev = platform_get_drvdata(pdev);

	video_unregister_device(vdev->vdev);
	mtk_vcp_set_client(vdev->vcp, vdev->info->ipi, NULL);
	v4l2_m2m_release(vdev->m2m_dev);
	v4l2_device_unregister(&vdev->v4l2_dev);
}

static int vcodec_runtime_suspend(struct device *dev)
{
	struct vcodec_dev *vdev = dev_get_drvdata(dev);

	clk_disable_unprepare(vdev->clk);
	return 0;
}

static int vcodec_runtime_resume(struct device *dev)
{
	struct vcodec_dev *vdev = dev_get_drvdata(dev);

	return clk_prepare_enable(vdev->clk);
}

/* One instance does it for all of them */
static int vcodec_backup(struct vcodec_dev *vdev, u32 msg_id)
{
	struct vdec_reset_cmd cmd = { };
	struct vcodec_inst *inst;
	unsigned long id = 0;

	/* Files cannot be closed now, the processes are frozen */
	inst = xa_find(&vdev->insts, &id, ULONG_MAX, XA_PRESENT);
	if (!inst || inst->dead)
		return 0;

	return vcodec_cmd(inst, &cmd.cmd, vcodec_is_enc(vdev) ?
			  sizeof(cmd.cmd) : sizeof(cmd), msg_id,
			  VCODEC_TIMEOUT_MS);
}

/* If the firmware dies here, the instances do, but the system can sleep */
static int vcodec_suspend(struct device *dev)
{
	struct vcodec_dev *vdev = dev_get_drvdata(dev);

	vcodec_backup(vdev, vcodec_is_enc(vdev) ? VENC_MSG_BACKUP :
						  VDEC_MSG_BACKUP);
	return pm_runtime_force_suspend(dev);
}

static int vcodec_resume(struct device *dev)
{
	struct vcodec_dev *vdev = dev_get_drvdata(dev);
	int ret;

	ret = pm_runtime_force_resume(dev);
	if (ret)
		return ret;
	if (vdev->info->resume)
		vcodec_backup(vdev, VDEC_MSG_RESUME);
	return 0;
}

static const struct dev_pm_ops vcodec_pm_ops = {
	RUNTIME_PM_OPS(vcodec_runtime_suspend, vcodec_runtime_resume, NULL)
	SYSTEM_SLEEP_PM_OPS(vcodec_suspend, vcodec_resume)
};

static const struct of_device_id vcodec_of_match[] = {
	{ .compatible = "mediatek,mt6878-vcodec-dec", .data = &vcodec_dec_info },
	{ .compatible = "mediatek,mt6878-vcodec-enc", .data = &vcodec_enc_info },
	{ }
};
MODULE_DEVICE_TABLE(of, vcodec_of_match);

static struct platform_driver vcodec_driver = {
	.probe = vcodec_probe,
	.remove = vcodec_remove,
	.driver = {
		.name = "mtk-vcodec-vcp",
		.of_match_table = vcodec_of_match,
		.pm = pm_ptr(&vcodec_pm_ops),
		/* Open files have pointers to the device */
		.suppress_bind_attrs = true,
	},
};
module_platform_driver(vcodec_driver);

MODULE_DESCRIPTION("MediaTek video codecs on the VCP");
MODULE_LICENSE("GPL");
