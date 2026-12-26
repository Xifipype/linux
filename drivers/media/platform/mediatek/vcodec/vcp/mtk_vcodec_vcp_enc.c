// SPDX-License-Identifier: GPL-2.0-only
/*
 * Stateful video encoder that is run by firmware on the MediaTek VCP
 *
 * Every ENCODE command has a frame and a buffer for the stream made from it.
 * The firmware lists the buffers that are done, either when the command
 * returns or later, depending on the firmware.
 *
 * The use of the firmware follows drivers/media/platform/mtk-vcodec in the
 * kernel sources that Nothing published for the CMF Phone 2 Pro,
 * Copyright (c) 2016 MediaTek Inc.
 */

#include <linux/align.h>
#include <linux/cleanup.h>
#include <linux/minmax.h>
#include <linux/module.h>
#include <linux/slab.h>
#include <linux/workqueue.h>
#include <media/v4l2-common.h>
#include <media/v4l2-event.h>
#include <media/v4l2-ioctl.h>
#include <media/videobuf2-dma-contig.h>

#include "mtk_vcodec_vcp.h"

/* Also with width and height swapped */
#define VENC_MIN_WIDTH			160
#define VENC_MIN_HEIGHT			128
#define VENC_MAX_WIDTH			3840
#define VENC_MAX_HEIGHT			2176
#define VENC_ALIGN			16
#define VENC_MIN_STREAM_SIZE		SZ_256K
#define VENC_MAX_STREAM_SIZE		SZ_16M
#define VENC_MAX_RATE			240

enum {
	VENC_NEW_BITRATE,
	VENC_NEW_FRAMERATE,
	VENC_NEW_KEY_FRAME,
};

struct venc_buf {
	struct v4l2_m2m_buffer m2m;
	bool in_fw;
};

struct venc_inst {
	struct vcodec_inst base;
	struct work_struct work;

	struct v4l2_pix_format_mplane src;
	struct v4l2_pix_format_mplane dst;
	struct v4l2_rect crop;
	struct v4l2_fract interval;

	struct v4l2_ctrl *bitrate;
	struct v4l2_ctrl *bitrate_mode;
	struct v4l2_ctrl *gop_size;
	struct v4l2_ctrl *repeat_header;
	struct v4l2_ctrl *h264_profile;
	struct v4l2_ctrl *h264_level;
	struct v4l2_ctrl *hevc_level;
	unsigned long changed;		/* VENC_NEW_* */

	struct mutex lock;		/* protects the following and venc_buf */
	bool src_on;
	bool dst_on;
	bool stop;			/* encode up to last_src, then finish */
	bool stopped;
	bool send_last;			/* the next buffer is the empty last one */
	bool failed;
	struct vb2_v4l2_buffer *last_src;
};

static const struct {
	u32 fourcc;
	u32 fw;
} venc_formats[] = {
	{ V4L2_PIX_FMT_NV12, VENC_INPUT_NV12 },
	{ V4L2_PIX_FMT_NV12M, VENC_INPUT_NV12 },
	{ V4L2_PIX_FMT_NV21, VENC_INPUT_NV21 },
	{ V4L2_PIX_FMT_NV21M, VENC_INPUT_NV21 },
	{ V4L2_PIX_FMT_YUV420, VENC_INPUT_I420 },
	{ V4L2_PIX_FMT_YUV420M, VENC_INPUT_I420 },
};

static const u32 venc_codecs[] = { V4L2_PIX_FMT_H264, V4L2_PIX_FMT_HEVC };

/* The numbers that the firmware has for them, main tier */
static const u8 venc_hevc_levels[] = {
	[V4L2_MPEG_VIDEO_HEVC_LEVEL_1] = 2,
	[V4L2_MPEG_VIDEO_HEVC_LEVEL_2] = 8,
	[V4L2_MPEG_VIDEO_HEVC_LEVEL_2_1] = 10,
	[V4L2_MPEG_VIDEO_HEVC_LEVEL_3] = 13,
	[V4L2_MPEG_VIDEO_HEVC_LEVEL_3_1] = 15,
	[V4L2_MPEG_VIDEO_HEVC_LEVEL_4] = 18,
	[V4L2_MPEG_VIDEO_HEVC_LEVEL_4_1] = 20,
	[V4L2_MPEG_VIDEO_HEVC_LEVEL_5] = 23,
	[V4L2_MPEG_VIDEO_HEVC_LEVEL_5_1] = 25,
};

static struct venc_inst *to_venc(struct vcodec_inst *base)
{
	return container_of(base, struct venc_inst, base);
}

static struct venc_buf *to_venc_buf(struct vb2_v4l2_buffer *vbuf)
{
	return container_of(vbuf, struct venc_buf, m2m.vb);
}

static struct v4l2_m2m_ctx *venc_m2m(struct venc_inst *inst)
{
	return inst->base.fh.m2m_ctx;
}

static int venc_codec_id(struct vcodec_inst *base)
{
	return to_venc(base)->dst.pixelformat == V4L2_PIX_FMT_HEVC ?
	       VENC_CODEC_HEVC : VENC_CODEC_H264;
}

static u32 venc_rate(struct venc_inst *inst)
{
	return clamp(DIV_ROUND_CLOSEST(inst->interval.denominator,
				       inst->interval.numerator), 1, VENC_MAX_RATE);
}

/*
 * The clock that the encoder needs for the frames. The firmware takes faster
 * modes when there are more macroblocks per second.
 */
static unsigned long venc_load(struct venc_inst *inst)
{
	unsigned long mbs = inst->crop.width * inst->crop.height / 256 *
			    venc_rate(inst);
	unsigned int cycles;

	if (mbs <= 108000)
		cycles = 1148;
	else if (mbs <= 261120)
		cycles = 860;
	else if (mbs <= 522240)
		cycles = 780;
	else
		cycles = 430;

	return mbs * cycles;
}

static void venc_done(struct venc_inst *inst, struct vb2_v4l2_buffer *vbuf,
		      enum vb2_buffer_state state)
{
	lockdep_assert_held(&inst->lock);

	to_venc_buf(vbuf)->in_fw = false;
	vcodec_buf_done(&inst->base, vbuf, state);
}

static void venc_take_stream(struct venc_inst *inst)
{
	struct venc_done_list *list = &((struct venc_vsi *)inst->base.vsi)->done;
	struct vb2_v4l2_buffer *src, *dst;
	int pos;

	lockdep_assert_held(&inst->lock);

	while ((pos = vcodec_list_pop(&list->read, &list->count)) >= 0) {
		if (!inst->src_on || !inst->dst_on)
			continue;
		src = vcodec_find_buf(v4l2_m2m_get_src_vq(venc_m2m(inst)),
				      READ_ONCE(list->fb_cookie[pos]));
		dst = vcodec_find_buf(v4l2_m2m_get_dst_vq(venc_m2m(inst)),
				      READ_ONCE(list->bs_cookie[pos]));

		if (dst && to_venc_buf(dst)->in_fw) {
			struct vb2_buffer *vb = &dst->vb2_buf;

			if (src)
				v4l2_m2m_buf_copy_metadata(src, dst);
			dst->flags &= ~(V4L2_BUF_FLAG_KEYFRAME |
					V4L2_BUF_FLAG_PFRAME |
					V4L2_BUF_FLAG_BFRAME |
					V4L2_BUF_FLAG_LAST);
			dst->flags |= list->is_key[pos] ? V4L2_BUF_FLAG_KEYFRAME :
							  V4L2_BUF_FLAG_PFRAME;
			vb2_set_plane_payload(vb, 0, min(READ_ONCE(list->bs_size[pos]),
							 vb2_plane_size(vb, 0)));
			venc_done(inst, dst, VB2_BUF_STATE_DONE);
		}
		if (src && to_venc_buf(src)->in_fw && list->is_last_slice[pos])
			venc_done(inst, src, VB2_BUF_STATE_DONE);
	}
}

/* The firmware has something in its list, maybe while a command is running */
static void venc_frames(struct vcodec_inst *base)
{
	struct venc_inst *inst = to_venc(base);

	guard(mutex)(&inst->lock);
	venc_take_stream(inst);
}

/* Commands. None of these with inst->lock held, venc_frames() needs it. */

static int venc_set_param(struct venc_inst *inst, u32 id, u32 num, u32 data)
{
	struct venc_param_cmd cmd = { .id = id, .num = num, .data[0] = data };

	return vcodec_cmd(&inst->base, &cmd.cmd, sizeof(cmd), VENC_MSG_SET_PARAM,
			  id == VENC_PARAM_ALL ? VCODEC_FIRST_TIMEOUT_MS :
						 VCODEC_TIMEOUT_MS);
}

static int venc_encode(struct venc_inst *inst, struct venc_encode_cmd *cmd)
{
	struct venc_vsi *vsi = inst->base.vsi;
	int ret;

	ret = vcodec_cmd(&inst->base, &cmd->cmd, sizeof(*cmd), VENC_MSG_ENCODE,
			 VCODEC_TIMEOUT_MS);

	guard(mutex)(&inst->lock);
	if (ret != -EIO && vsi->sync_mode)
		venc_take_stream(inst);
	return ret;
}

/* The level that is set, or what the frames need at least */
static u32 venc_h264_level(struct venc_inst *inst)
{
	u32 mbs = DIV_ROUND_UP(inst->crop.width, 16) *
		  DIV_ROUND_UP(inst->crop.height, 16);
	u32 level = 0;

	if (mbs > 8704 || mbs * venc_rate(inst) > 522240)
		level = V4L2_MPEG_VIDEO_H264_LEVEL_5_1;
	else if (mbs > 8192 || mbs * venc_rate(inst) > 245760)
		level = V4L2_MPEG_VIDEO_H264_LEVEL_4_2;

	return umax(level, v4l2_ctrl_g_ctrl(inst->h264_level));
}

static u32 venc_hevc_level(struct venc_inst *inst)
{
	u64 pixels = inst->crop.width * inst->crop.height;
	u32 level = V4L2_MPEG_VIDEO_HEVC_LEVEL_1;

	if (pixels > 2228224 || pixels * venc_rate(inst) > 133693440)
		level = V4L2_MPEG_VIDEO_HEVC_LEVEL_5_1;

	return venc_hevc_levels[umax(level, v4l2_ctrl_g_ctrl(inst->hevc_level))];
}

static void venc_fill_config(struct venc_inst *inst)
{
	struct venc_vsi *vsi = inst->base.vsi;
	struct venc_config *cfg = &vsi->config;
	int i;

	memset(cfg, 0, sizeof(*cfg));
	for (i = 0; i < ARRAY_SIZE(venc_formats); i++)
		if (venc_formats[i].fourcc == inst->src.pixelformat)
			cfg->input_format = venc_formats[i].fw;
	cfg->bitrate = v4l2_ctrl_g_ctrl(inst->bitrate);
	cfg->bitrate_mode = v4l2_ctrl_g_ctrl(inst->bitrate_mode);
	cfg->width = inst->crop.width;
	cfg->height = inst->crop.height;
	cfg->buf_width = inst->src.width;
	cfg->buf_height = inst->src.height;
	cfg->gop_size = v4l2_ctrl_g_ctrl(inst->gop_size);
	cfg->intra_period = cfg->gop_size;
	cfg->framerate = venc_rate(inst);
	cfg->prepend_header = v4l2_ctrl_g_ctrl(inst->repeat_header);
	if (inst->dst.pixelformat == V4L2_PIX_FMT_HEVC) {
		cfg->profile = 1;	/* Main */
		cfg->level = venc_hevc_level(inst);
	} else {
		cfg->profile = v4l2_ctrl_g_ctrl(inst->h264_profile);
		cfg->level = venc_h264_level(inst);
	}
	cfg->inst_id = inst->base.id;
	cfg->codec = inst->dst.pixelformat;
	cfg->slice_count = 1;

	/* Everything else as the firmware likes */
	cfg->i_qp = 51;
	cfg->p_qp = 51;
	cfg->b_qp = 51;
	cfg->max_qp = -1;
	cfg->min_qp = -1;
	cfg->i_p_qp_delta = -1;
	cfg->frame_level_qp = -1;
	memset(cfg->qpvbr, 0xff, sizeof(cfg->qpvbr));
	cfg->cb_qp_offset = 99;
	cfg->cr_qp_offset = 99;
	cfg->mbrc_speed = -1;
	memset(cfg->ltr_q, 0xff, sizeof(cfg->ltr_q));
	memset(cfg->visual_quality, 0xff, sizeof(cfg->visual_quality));
	memset(cfg->init_qp, 0xff, sizeof(cfg->init_qp));
	memset(cfg->frame_qp_range, 0xff, sizeof(cfg->frame_qp_range));
}

static int venc_open_stream(struct venc_inst *inst)
{
	int ret;

	ret = vcodec_inst_start(&inst->base);
	if (ret)
		return ret;

	inst->changed = 0;
	vcodec_inst_set_load(&inst->base, venc_load(inst));
	venc_fill_config(inst);
	ret = venc_set_param(inst, VENC_PARAM_ALL, 0, 0);
	if (ret)
		return ret;
	return venc_set_param(inst, VENC_PARAM_PREPEND_HEADER, 0, 0);
}

/* The next frame starts a new stream, that is easier than to go on */
static int venc_close_stream(struct venc_inst *inst)
{
	struct venc_encode_cmd cmd = { .mode = VENC_MODE_FINAL };
	struct v4l2_m2m_ctx *m2m = venc_m2m(inst);
	struct vb2_v4l2_buffer *vbuf;
	struct venc_vsi *vsi = inst->base.vsi;
	int ret, i;

	if (!inst->base.id)
		return 0;

	vsi->enc.bs_cookie = 0;
	vsi->enc.fb_cookie = 0;
	ret = venc_encode(inst, &cmd);
	vcodec_inst_stop(&inst->base);

	/* There should be none left */
	guard(mutex)(&inst->lock);
	for (i = 1; i <= VB2_MAX_FRAME; i++) {
		vbuf = vcodec_find_buf(v4l2_m2m_get_src_vq(m2m), i);
		if (vbuf && to_venc_buf(vbuf)->in_fw)
			venc_done(inst, vbuf, VB2_BUF_STATE_ERROR);
		vbuf = vcodec_find_buf(v4l2_m2m_get_dst_vq(m2m), i);
		if (vbuf && to_venc_buf(vbuf)->in_fw)
			venc_done(inst, vbuf, VB2_BUF_STATE_ERROR);
	}
	return ret;
}

static void venc_send_last(struct venc_inst *inst)
{
	struct vb2_v4l2_buffer *vbuf;

	lockdep_assert_held(&inst->lock);

	vbuf = inst->dst_on ? v4l2_m2m_dst_buf_remove(venc_m2m(inst)) : NULL;
	inst->send_last = !vbuf;
	if (!vbuf)
		return;

	vb2_set_plane_payload(&vbuf->vb2_buf, 0, 0);
	vbuf->flags |= V4L2_BUF_FLAG_LAST;
	vbuf->field = V4L2_FIELD_NONE;
	vcodec_buf_done(&inst->base, vbuf, VB2_BUF_STATE_DONE);
}

static int venc_finish(struct venc_inst *inst)
{
	static const struct v4l2_event eos = { .type = V4L2_EVENT_EOS };
	int ret;

	ret = venc_close_stream(inst);

	guard(mutex)(&inst->lock);
	inst->stop = false;
	inst->stopped = true;
	/* Has to be there when user space gets the last buffer */
	v4l2_event_queue_fh(&inst->base.fh, &eos);
	venc_send_last(inst);
	return ret;
}

/* These are not worth to stop for */
static int venc_update(struct venc_inst *inst)
{
	int ret = 0;

	if (test_and_clear_bit(VENC_NEW_BITRATE, &inst->changed))
		ret = venc_set_param(inst, VENC_PARAM_BITRATE, 1,
				     v4l2_ctrl_g_ctrl(inst->bitrate));
	if (ret != -EIO && test_and_clear_bit(VENC_NEW_FRAMERATE, &inst->changed)) {
		vcodec_inst_set_load(&inst->base, venc_load(inst));
		ret = venc_set_param(inst, VENC_PARAM_FRAMERATE, 1, venc_rate(inst));
	}
	if (ret != -EIO && test_and_clear_bit(VENC_NEW_KEY_FRAME, &inst->changed))
		ret = venc_set_param(inst, VENC_PARAM_FORCE_INTRA, 0, 0);
	return ret == -EIO ? ret : 0;
}

static int venc_run(struct venc_inst *inst)
{
	struct venc_encode_cmd cmd = { .mode = VENC_MODE_FRAME };
	struct vb2_v4l2_buffer *src, *dst;
	struct venc_vsi *vsi;
	int ret, i;

	if (inst->stop && !inst->last_src)
		return venc_finish(inst);

	ret = inst->base.id ? 0 : venc_open_stream(inst);
	if (ret)
		return ret;
	ret = venc_update(inst);
	if (ret)
		return ret;
	vsi = inst->base.vsi;

	scoped_guard(mutex, &inst->lock) {
		src = v4l2_m2m_src_buf_remove(venc_m2m(inst));
		dst = v4l2_m2m_dst_buf_remove(venc_m2m(inst));
		if (src == inst->last_src)
			inst->last_src = NULL;
		to_venc_buf(src)->in_fw = true;
		to_venc_buf(dst)->in_fw = true;
	}

	cmd.num_planes = src->vb2_buf.num_planes;
	for (i = 0; i < cmd.num_planes; i++) {
		struct vb2_buffer *vb = &src->vb2_buf;
		dma_addr_t dma = vb2_dma_contig_plane_dma_addr(vb, i) +
				 vb->planes[i].data_offset;

		vsi->enc.input_dma[i] = dma;
		vsi->enc.fb_dma[i] = dma;
		cmd.input_size[i] = vb2_get_plane_payload(vb, i) -
				    vb->planes[i].data_offset;
		cmd.data_offset[i] = vb->planes[i].data_offset;
	}
	vsi->enc.fb_cookie = src->vb2_buf.index + 1;
	vsi->enc.timestamp = src->vb2_buf.timestamp;
	vsi->meta_size = 0;
	vsi->meta_addr = 0;
	vsi->qp_map_size = 0;
	vsi->qp_map_addr = 0;
	vsi->dyn_params_size = 0;
	vsi->dyn_params_addr = 0;

	cmd.bs_size = vb2_plane_size(&dst->vb2_buf, 0);
	vsi->enc.bs_cookie = dst->vb2_buf.index + 1;
	vsi->enc.bs_dma = vb2_dma_contig_plane_dma_addr(&dst->vb2_buf, 0);
	vsi->enc.bs_addr = vsi->enc.bs_dma;
	vsi->general_fd = -1;
	vsi->general_size = 0;

	ret = venc_encode(inst, &cmd);
	if (ret != -EINVAL)
		return ret;

	/* The next one may be better */
	guard(mutex)(&inst->lock);
	if (to_venc_buf(src)->in_fw)
		venc_done(inst, src, VB2_BUF_STATE_ERROR);
	if (to_venc_buf(dst)->in_fw)
		venc_done(inst, dst, VB2_BUF_STATE_ERROR);
	return 0;
}

/* Nothing but stopping both queues helps, user space gets errors until then */
static void venc_crash(struct vcodec_inst *base)
{
	struct v4l2_m2m_ctx *m2m = base->fh.m2m_ctx;

	WRITE_ONCE(to_venc(base)->failed, true);
	vb2_queue_error(v4l2_m2m_get_src_vq(m2m));
	vb2_queue_error(v4l2_m2m_get_dst_vq(m2m));
}

static void venc_work(struct work_struct *work)
{
	struct venc_inst *inst = container_of(work, struct venc_inst, work);

	if (venc_run(inst))
		venc_crash(&inst->base);
	v4l2_m2m_job_finish(inst->base.vdev->m2m_dev, venc_m2m(inst));
}

static void venc_device_run(void *priv)
{
	struct venc_inst *inst = priv;

	queue_work(inst->base.vdev->wq, &inst->work);
}

static int venc_job_ready(void *priv)
{
	struct venc_inst *inst = priv;
	struct v4l2_m2m_ctx *m2m = venc_m2m(inst);

	if (READ_ONCE(inst->failed) || inst->stopped)
		return 0;

	return (inst->stop && !inst->last_src) ||
	       (v4l2_m2m_num_src_bufs_ready(m2m) && v4l2_m2m_num_dst_bufs_ready(m2m));
}

static const struct v4l2_m2m_ops venc_m2m_ops = {
	.device_run = venc_device_run,
	.job_ready = venc_job_ready,
};

/* Buffers */

static int venc_queue_setup(struct vb2_queue *q, unsigned int *num_buffers,
			    unsigned int *num_planes, unsigned int sizes[],
			    struct device *alloc_devs[])
{
	struct venc_inst *inst = vb2_get_drv_priv(q);
	struct v4l2_pix_format_mplane *pix = V4L2_TYPE_IS_OUTPUT(q->type) ?
					     &inst->src : &inst->dst;
	int i;

	if (*num_planes) {
		if (*num_planes != pix->num_planes)
			return -EINVAL;
		for (i = 0; i < pix->num_planes; i++)
			if (sizes[i] < pix->plane_fmt[i].sizeimage)
				return -EINVAL;
		return 0;
	}

	*num_planes = pix->num_planes;
	for (i = 0; i < pix->num_planes; i++)
		sizes[i] = pix->plane_fmt[i].sizeimage;
	return 0;
}

static int venc_buf_out_validate(struct vb2_buffer *vb)
{
	to_vb2_v4l2_buffer(vb)->field = V4L2_FIELD_NONE;
	return 0;
}

static int venc_buf_prepare(struct vb2_buffer *vb)
{
	struct venc_inst *inst = vb2_get_drv_priv(vb->vb2_queue);
	struct v4l2_pix_format_mplane *pix = V4L2_TYPE_IS_OUTPUT(vb->type) ?
					     &inst->src : &inst->dst;
	int i;

	for (i = 0; i < pix->num_planes; i++) {
		if (vb2_plane_size(vb, i) < vb->planes[i].data_offset +
					    pix->plane_fmt[i].sizeimage)
			return -EINVAL;
		if (V4L2_TYPE_IS_OUTPUT(vb->type))
			vb2_set_plane_payload(vb, i, vb->planes[i].data_offset +
						     pix->plane_fmt[i].sizeimage);
	}
	return 0;
}

static void venc_buf_queue(struct vb2_buffer *vb)
{
	struct venc_inst *inst = vb2_get_drv_priv(vb->vb2_queue);

	guard(mutex)(&inst->lock);

	v4l2_m2m_buf_queue(venc_m2m(inst), to_vb2_v4l2_buffer(vb));
	if (!V4L2_TYPE_IS_OUTPUT(vb->type) && inst->send_last)
		venc_send_last(inst);
}

static void venc_return_bufs(struct venc_inst *inst, struct vb2_queue *q,
			     enum vb2_buffer_state state)
{
	struct v4l2_m2m_ctx *m2m = venc_m2m(inst);
	struct vb2_v4l2_buffer *vbuf;

	while ((vbuf = V4L2_TYPE_IS_OUTPUT(q->type) ?
		       v4l2_m2m_src_buf_remove(m2m) : v4l2_m2m_dst_buf_remove(m2m)))
		v4l2_m2m_buf_done(vbuf, state);
}

static int venc_start_streaming(struct vb2_queue *q, unsigned int count)
{
	struct venc_inst *inst = vb2_get_drv_priv(q);

	guard(mutex)(&inst->lock);

	/* Only possible again after both queues have been stopped */
	if (!inst->src_on && !inst->dst_on)
		inst->failed = false;
	if (inst->failed) {
		venc_return_bufs(inst, q, VB2_BUF_STATE_QUEUED);
		return -EIO;
	}

	inst->base.sequence[V4L2_TYPE_IS_OUTPUT(q->type)] = 0;
	if (V4L2_TYPE_IS_OUTPUT(q->type))
		inst->src_on = true;
	else
		inst->dst_on = true;
	if (inst->send_last)
		venc_send_last(inst);
	else
		inst->stopped = false;
	return 0;
}

static void venc_stop_streaming(struct vb2_queue *q)
{
	struct venc_inst *inst = vb2_get_drv_priv(q);

	/* No job is running now */
	venc_close_stream(inst);

	guard(mutex)(&inst->lock);
	venc_return_bufs(inst, q, VB2_BUF_STATE_ERROR);
	inst->stop = false;
	inst->last_src = NULL;
	inst->send_last = false;
	if (V4L2_TYPE_IS_OUTPUT(q->type))
		inst->src_on = false;
	else
		inst->dst_on = false;
}

static const struct vb2_ops venc_qops = {
	.queue_setup = venc_queue_setup,
	.buf_out_validate = venc_buf_out_validate,
	.buf_prepare = venc_buf_prepare,
	.buf_queue = venc_buf_queue,
	.start_streaming = venc_start_streaming,
	.stop_streaming = venc_stop_streaming,
};

static int venc_queue_init(void *priv, struct vb2_queue *src_vq,
			   struct vb2_queue *dst_vq)
{
	struct venc_inst *inst = priv;
	struct vcodec_dev *vdev = inst->base.vdev;
	int ret;

	src_vq->type = V4L2_BUF_TYPE_VIDEO_OUTPUT_MPLANE;
	src_vq->io_modes = VB2_MMAP | VB2_DMABUF;
	src_vq->drv_priv = inst;
	src_vq->ops = &venc_qops;
	src_vq->mem_ops = &vb2_dma_contig_memops;
	src_vq->buf_struct_size = sizeof(struct venc_buf);
	src_vq->timestamp_flags = V4L2_BUF_FLAG_TIMESTAMP_COPY;
	src_vq->lock = &inst->base.queue_lock;
	src_vq->dev = vdev->dev;
	ret = vb2_queue_init(src_vq);
	if (ret)
		return ret;

	*dst_vq = (struct vb2_queue){
		.type = V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE,
		.io_modes = VB2_MMAP | VB2_DMABUF,
		.drv_priv = inst,
		.ops = &venc_qops,
		.mem_ops = &vb2_dma_contig_memops,
		.buf_struct_size = sizeof(struct venc_buf),
		.timestamp_flags = V4L2_BUF_FLAG_TIMESTAMP_COPY,
		.lock = &inst->base.queue_lock,
		/* The firmware puts headers into the stream */
		.dev = mtk_vcp_dma_dev(vdev->vcp),
	};
	return vb2_queue_init(dst_vq);
}

/* ioctls */

static struct venc_inst *venc_file_inst(struct file *file)
{
	return to_venc(vcodec_file_inst(file));
}

static void venc_adjust_src(struct v4l2_pix_format_mplane *pix)
{
	bool tall = pix->height > pix->width;
	u32 width, height;
	int i;

	for (i = ARRAY_SIZE(venc_formats) - 1; i > 0; i--)
		if (venc_formats[i].fourcc == pix->pixelformat)
			break;

	/* The width is also the distance of the lines */
	width = max(pix->width, pix->num_planes ? pix->plane_fmt[0].bytesperline : 0);
	width = clamp(width, tall ? VENC_MIN_HEIGHT : VENC_MIN_WIDTH,
		      tall ? VENC_MAX_HEIGHT : VENC_MAX_WIDTH);
	height = clamp(pix->height, tall ? VENC_MIN_WIDTH : VENC_MIN_HEIGHT,
		       tall ? VENC_MAX_WIDTH : VENC_MAX_HEIGHT);

	pix->field = V4L2_FIELD_NONE;
	pix->flags = 0;
	pix->num_planes = 0;
	memset(pix->plane_fmt, 0, sizeof(pix->plane_fmt));
	v4l2_fill_pixfmt_mp(pix, venc_formats[i].fourcc, ALIGN(width, VENC_ALIGN),
			    ALIGN(height, VENC_ALIGN));
}

static void venc_adjust_dst(struct venc_inst *inst,
			    struct v4l2_pix_format_mplane *pix)
{
	u32 size = pix->num_planes ? pix->plane_fmt[0].sizeimage : 0;
	u32 fourcc = pix->pixelformat == V4L2_PIX_FMT_HEVC ? V4L2_PIX_FMT_HEVC :
							     V4L2_PIX_FMT_H264;

	*pix = inst->src;
	pix->pixelformat = fourcc;
	pix->num_planes = 1;
	memset(pix->plane_fmt, 0, sizeof(pix->plane_fmt));
	size = max(size, inst->src.width * inst->src.height * 3 / 4);
	pix->plane_fmt[0].sizeimage = ALIGN(clamp(size, VENC_MIN_STREAM_SIZE,
						  VENC_MAX_STREAM_SIZE), SZ_4K);
}

static int venc_enum_fmt_out(struct file *file, void *priv,
			     struct v4l2_fmtdesc *f)
{
	if (f->index >= ARRAY_SIZE(venc_formats))
		return -EINVAL;

	f->pixelformat = venc_formats[f->index].fourcc;
	return 0;
}

static int venc_enum_fmt_cap(struct file *file, void *priv,
			     struct v4l2_fmtdesc *f)
{
	if (f->index >= ARRAY_SIZE(venc_codecs))
		return -EINVAL;

	f->pixelformat = venc_codecs[f->index];
	return 0;
}

static int venc_enum_framesizes(struct file *file, void *priv,
				struct v4l2_frmsizeenum *fsize)
{
	int i;

	for (i = 0; i < ARRAY_SIZE(venc_formats); i++)
		if (venc_formats[i].fourcc == fsize->pixel_format)
			break;
	if (fsize->index || (i == ARRAY_SIZE(venc_formats) &&
			     fsize->pixel_format != V4L2_PIX_FMT_H264 &&
			     fsize->pixel_format != V4L2_PIX_FMT_HEVC))
		return -EINVAL;

	/* The visible size, setting the format aligns that of the buffers */
	fsize->type = V4L2_FRMSIZE_TYPE_STEPWISE;
	fsize->stepwise = (struct v4l2_frmsize_stepwise){
		.min_width = VENC_MIN_HEIGHT,
		.max_width = VENC_MAX_WIDTH,
		.step_width = 2,
		.min_height = VENC_MIN_HEIGHT,
		.max_height = VENC_MAX_WIDTH,
		.step_height = 2,
	};
	return 0;
}

static int venc_g_fmt_out(struct file *file, void *priv, struct v4l2_format *f)
{
	f->fmt.pix_mp = venc_file_inst(file)->src;
	return 0;
}

static int venc_g_fmt_cap(struct file *file, void *priv, struct v4l2_format *f)
{
	f->fmt.pix_mp = venc_file_inst(file)->dst;
	return 0;
}

static int venc_try_fmt_out(struct file *file, void *priv, struct v4l2_format *f)
{
	venc_adjust_src(&f->fmt.pix_mp);
	return 0;
}

static int venc_try_fmt_cap(struct file *file, void *priv, struct v4l2_format *f)
{
	venc_adjust_dst(venc_file_inst(file), &f->fmt.pix_mp);
	return 0;
}

static int venc_s_fmt_out(struct file *file, void *priv, struct v4l2_format *f)
{
	struct venc_inst *inst = venc_file_inst(file);
	u32 width = f->fmt.pix_mp.width, height = f->fmt.pix_mp.height;

	guard(mutex)(&inst->base.queue_lock);

	/* The size of the stream buffers depends on it */
	if (vb2_is_busy(v4l2_m2m_get_src_vq(venc_m2m(inst))) ||
	    vb2_is_busy(v4l2_m2m_get_dst_vq(venc_m2m(inst))))
		return -EBUSY;

	venc_adjust_src(&f->fmt.pix_mp);
	inst->src = f->fmt.pix_mp;
	/* Most programs do not set it, but expect it to be so */
	inst->crop.width = clamp(round_down(width, 2), VENC_MIN_HEIGHT,
				 inst->src.width);
	inst->crop.height = clamp(round_down(height, 2), VENC_MIN_HEIGHT,
				  inst->src.height);
	venc_adjust_dst(inst, &inst->dst);
	return 0;
}

static int venc_s_fmt_cap(struct file *file, void *priv, struct v4l2_format *f)
{
	struct venc_inst *inst = venc_file_inst(file);

	guard(mutex)(&inst->base.queue_lock);

	if (vb2_is_busy(v4l2_m2m_get_dst_vq(venc_m2m(inst))))
		return -EBUSY;

	venc_adjust_dst(inst, &f->fmt.pix_mp);
	inst->dst = f->fmt.pix_mp;
	return 0;
}

static int venc_g_selection(struct file *file, void *priv,
			    struct v4l2_selection *s)
{
	struct venc_inst *inst = venc_file_inst(file);

	if (s->type != V4L2_BUF_TYPE_VIDEO_OUTPUT)
		return -EINVAL;

	switch (s->target) {
	case V4L2_SEL_TGT_CROP:
		s->r = inst->crop;
		return 0;
	case V4L2_SEL_TGT_CROP_DEFAULT:
	case V4L2_SEL_TGT_CROP_BOUNDS:
		s->r = (struct v4l2_rect){ .width = inst->src.width,
					   .height = inst->src.height };
		return 0;
	default:
		return -EINVAL;
	}
}

static int venc_s_selection(struct file *file, void *priv,
			    struct v4l2_selection *s)
{
	struct venc_inst *inst = venc_file_inst(file);

	if (s->type != V4L2_BUF_TYPE_VIDEO_OUTPUT || s->target != V4L2_SEL_TGT_CROP)
		return -EINVAL;

	guard(mutex)(&inst->base.queue_lock);

	if (vb2_is_busy(v4l2_m2m_get_dst_vq(venc_m2m(inst))))
		return -EBUSY;

	s->r = (struct v4l2_rect){
		.width = clamp(round_down(s->r.width, 2), VENC_MIN_HEIGHT,
			       inst->src.width),
		.height = clamp(round_down(s->r.height, 2), VENC_MIN_HEIGHT,
				inst->src.height),
	};
	inst->crop = s->r;
	return 0;
}

static int venc_g_parm(struct file *file, void *priv, struct v4l2_streamparm *a)
{
	struct venc_inst *inst = venc_file_inst(file);

	if (!V4L2_TYPE_IS_OUTPUT(a->type))
		return -EINVAL;

	a->parm.output.capability = V4L2_CAP_TIMEPERFRAME;
	a->parm.output.timeperframe = inst->interval;
	return 0;
}

static int venc_s_parm(struct file *file, void *priv, struct v4l2_streamparm *a)
{
	struct venc_inst *inst = venc_file_inst(file);
	struct v4l2_fract t = a->parm.output.timeperframe;

	if (!V4L2_TYPE_IS_OUTPUT(a->type))
		return -EINVAL;

	if (!t.numerator || !t.denominator)
		t = (struct v4l2_fract){ 1, 30 };
	else if (t.denominator / t.numerator >= VENC_MAX_RATE)
		t = (struct v4l2_fract){ 1, VENC_MAX_RATE };
	else if (t.numerator > t.denominator)
		t = (struct v4l2_fract){ 1, 1 };
	inst->interval = t;
	set_bit(VENC_NEW_FRAMERATE, &inst->changed);
	return venc_g_parm(file, priv, a);
}

static int venc_encoder_cmd(struct file *file, void *priv,
			    struct v4l2_encoder_cmd *ec)
{
	struct venc_inst *inst = venc_file_inst(file);
	struct v4l2_m2m_ctx *m2m = venc_m2m(inst);
	int ret;

	ret = v4l2_m2m_ioctl_try_encoder_cmd(file, priv, ec);
	if (ret)
		return ret;

	scoped_guard(mutex, &inst->lock) {
		if (inst->stop)
			return -EBUSY;
		if (ec->cmd == V4L2_ENC_CMD_STOP) {
			if (!inst->src_on || !inst->dst_on || inst->stopped)
				return 0;
			inst->last_src = v4l2_m2m_last_src_buf(m2m);
			inst->stop = true;
		} else {
			inst->stopped = false;
			vb2_clear_last_buffer_dequeued(v4l2_m2m_get_dst_vq(m2m));
		}
	}
	v4l2_m2m_try_schedule(m2m);
	return 0;
}

static int venc_subscribe_event(struct v4l2_fh *fh,
				const struct v4l2_event_subscription *sub)
{
	if (sub->type == V4L2_EVENT_EOS)
		return v4l2_event_subscribe(fh, sub, 0, NULL);

	return v4l2_ctrl_subscribe_event(fh, sub);
}

static const struct v4l2_ioctl_ops venc_ioctl_ops = {
	.vidioc_querycap = vcodec_querycap,

	.vidioc_enum_fmt_vid_out = venc_enum_fmt_out,
	.vidioc_g_fmt_vid_out_mplane = venc_g_fmt_out,
	.vidioc_try_fmt_vid_out_mplane = venc_try_fmt_out,
	.vidioc_s_fmt_vid_out_mplane = venc_s_fmt_out,

	.vidioc_enum_fmt_vid_cap = venc_enum_fmt_cap,
	.vidioc_g_fmt_vid_cap_mplane = venc_g_fmt_cap,
	.vidioc_try_fmt_vid_cap_mplane = venc_try_fmt_cap,
	.vidioc_s_fmt_vid_cap_mplane = venc_s_fmt_cap,

	.vidioc_enum_framesizes = venc_enum_framesizes,
	.vidioc_g_selection = venc_g_selection,
	.vidioc_s_selection = venc_s_selection,
	.vidioc_g_parm = venc_g_parm,
	.vidioc_s_parm = venc_s_parm,

	.vidioc_reqbufs = v4l2_m2m_ioctl_reqbufs,
	.vidioc_create_bufs = v4l2_m2m_ioctl_create_bufs,
	.vidioc_querybuf = v4l2_m2m_ioctl_querybuf,
	.vidioc_prepare_buf = v4l2_m2m_ioctl_prepare_buf,
	.vidioc_qbuf = v4l2_m2m_ioctl_qbuf,
	.vidioc_dqbuf = v4l2_m2m_ioctl_dqbuf,
	.vidioc_expbuf = v4l2_m2m_ioctl_expbuf,
	.vidioc_streamon = v4l2_m2m_ioctl_streamon,
	.vidioc_streamoff = v4l2_m2m_ioctl_streamoff,

	.vidioc_try_encoder_cmd = v4l2_m2m_ioctl_try_encoder_cmd,
	.vidioc_encoder_cmd = venc_encoder_cmd,

	.vidioc_subscribe_event = venc_subscribe_event,
	.vidioc_unsubscribe_event = v4l2_event_unsubscribe,
};

static int venc_s_ctrl(struct v4l2_ctrl *ctrl)
{
	struct venc_inst *inst = container_of(ctrl->handler, struct venc_inst,
					      base.ctrls);

	if (ctrl->id == V4L2_CID_MPEG_VIDEO_BITRATE)
		set_bit(VENC_NEW_BITRATE, &inst->changed);
	else if (ctrl->id == V4L2_CID_MPEG_VIDEO_FORCE_KEY_FRAME)
		set_bit(VENC_NEW_KEY_FRAME, &inst->changed);
	return 0;
}

static const struct v4l2_ctrl_ops venc_ctrl_ops = {
	.s_ctrl = venc_s_ctrl,
};

static int venc_init_ctrls(struct venc_inst *inst)
{
	struct v4l2_ctrl_handler *hdl = &inst->base.ctrls;
	const struct v4l2_ctrl_ops *ops = &venc_ctrl_ops;

	v4l2_ctrl_handler_init(hdl, 11);
	v4l2_ctrl_new_std(hdl, NULL, V4L2_CID_MIN_BUFFERS_FOR_OUTPUT, 1, 1, 1, 1);
	inst->bitrate = v4l2_ctrl_new_std(hdl, ops, V4L2_CID_MPEG_VIDEO_BITRATE,
					  1, 100000000, 1, 4000000);
	inst->bitrate_mode =
		v4l2_ctrl_new_std_menu(hdl, NULL, V4L2_CID_MPEG_VIDEO_BITRATE_MODE,
				       V4L2_MPEG_VIDEO_BITRATE_MODE_CBR, 0,
				       V4L2_MPEG_VIDEO_BITRATE_MODE_VBR);
	inst->gop_size = v4l2_ctrl_new_std(hdl, NULL, V4L2_CID_MPEG_VIDEO_GOP_SIZE,
					   1, 65535, 1, 30);
	v4l2_ctrl_new_std(hdl, ops, V4L2_CID_MPEG_VIDEO_FORCE_KEY_FRAME, 0, 0, 0, 0);
	inst->repeat_header =
		v4l2_ctrl_new_std(hdl, NULL,
				  V4L2_CID_MPEG_VIDEO_PREPEND_SPSPPS_TO_IDR,
				  0, 1, 1, 0);
	v4l2_ctrl_new_std_menu(hdl, NULL, V4L2_CID_MPEG_VIDEO_HEADER_MODE,
			       V4L2_MPEG_VIDEO_HEADER_MODE_JOINED_WITH_1ST_FRAME,
			       BIT(V4L2_MPEG_VIDEO_HEADER_MODE_SEPARATE),
			       V4L2_MPEG_VIDEO_HEADER_MODE_JOINED_WITH_1ST_FRAME);
	inst->h264_profile =
		v4l2_ctrl_new_std_menu(hdl, NULL, V4L2_CID_MPEG_VIDEO_H264_PROFILE,
				       V4L2_MPEG_VIDEO_H264_PROFILE_HIGH,
				       ~(BIT(V4L2_MPEG_VIDEO_H264_PROFILE_BASELINE) |
					 BIT(V4L2_MPEG_VIDEO_H264_PROFILE_CONSTRAINED_BASELINE) |
					 BIT(V4L2_MPEG_VIDEO_H264_PROFILE_MAIN) |
					 BIT(V4L2_MPEG_VIDEO_H264_PROFILE_HIGH)),
				       V4L2_MPEG_VIDEO_H264_PROFILE_HIGH);
	inst->h264_level =
		v4l2_ctrl_new_std_menu(hdl, NULL, V4L2_CID_MPEG_VIDEO_H264_LEVEL,
				       V4L2_MPEG_VIDEO_H264_LEVEL_5_1, 0,
				       V4L2_MPEG_VIDEO_H264_LEVEL_4_1);
	v4l2_ctrl_new_std_menu(hdl, NULL, V4L2_CID_MPEG_VIDEO_HEVC_PROFILE,
			       V4L2_MPEG_VIDEO_HEVC_PROFILE_MAIN, 0,
			       V4L2_MPEG_VIDEO_HEVC_PROFILE_MAIN);
	inst->hevc_level =
		v4l2_ctrl_new_std_menu(hdl, NULL, V4L2_CID_MPEG_VIDEO_HEVC_LEVEL,
				       V4L2_MPEG_VIDEO_HEVC_LEVEL_5_1, 0,
				       V4L2_MPEG_VIDEO_HEVC_LEVEL_4_1);
	return hdl->error;
}

static int venc_open(struct file *file)
{
	struct venc_inst *inst;
	int ret;

	inst = kzalloc_obj(*inst);
	if (!inst)
		return -ENOMEM;

	mutex_init(&inst->lock);
	INIT_WORK(&inst->work, venc_work);

	inst->interval = (struct v4l2_fract){ 1, 30 };
	inst->src.width = 1920;
	inst->src.height = 1080;
	inst->src.colorspace = V4L2_COLORSPACE_REC709;
	venc_adjust_src(&inst->src);
	inst->crop = (struct v4l2_rect){ .width = 1920, .height = 1080 };
	venc_adjust_dst(inst, &inst->dst);

	ret = venc_init_ctrls(inst);
	if (ret)
		goto err;
	ret = vcodec_inst_open(&inst->base, file, venc_queue_init);
	if (ret)
		goto err;

	/* venc_job_ready() decides instead */
	v4l2_m2m_set_src_buffered(venc_m2m(inst), true);
	v4l2_m2m_set_dst_buffered(venc_m2m(inst), true);
	return 0;

err:
	v4l2_ctrl_handler_free(&inst->base.ctrls);
	kfree(inst);
	return ret;
}

static int venc_release(struct file *file)
{
	struct venc_inst *inst = venc_file_inst(file);

	vcodec_inst_close(&inst->base, file);
	kfree(inst);
	return 0;
}

static const struct v4l2_file_operations venc_fops = {
	.owner = THIS_MODULE,
	.open = venc_open,
	.release = venc_release,
	.poll = v4l2_m2m_fop_poll,
	.unlocked_ioctl = video_ioctl2,
	.mmap = v4l2_m2m_fop_mmap,
};

const struct vcodec_info vcodec_enc_info = {
	.name = "MediaTek VCP video encoder",
	.ipi = MTK_VCP_IPI_VENC,
	.mem = MTK_VCP_MEM_VENC,
	.prop = MTK_VCP_MEM_VENC_PROP,
	.log = MTK_VCP_MEM_VENC_LOG,
	.service = VCODEC_IPI_VENC,
	.msg_base = VENC_MSG_INIT,
	.vsi_size = sizeof(struct venc_vsi),
	.fops = &venc_fops,
	.ioctl_ops = &venc_ioctl_ops,
	.m2m_ops = &venc_m2m_ops,
	.codec = venc_codec_id,
	.frames = venc_frames,
	.crash = venc_crash,
};
