// SPDX-License-Identifier: GPL-2.0-only
/*
 * Stateful video decoder that is run by firmware on the MediaTek VCP
 *
 * Every buffer with a piece of the stream goes to the firmware with a START
 * command, which returns when it is parsed or decoded. The firmware picks the
 * format of the frames. It keeps the frames as long as it refers to them and
 * tells in one list which ones to show, in another one which ones it does not
 * need any more. So a frame can belong to user space and to the firmware at
 * the same time, then it must not be decoded to.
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

#define VDEC_MAX_WIDTH			4096
#define VDEC_MAX_HEIGHT			2176
#define VDEC_MIN_STREAM_SIZE		SZ_1M
#define VDEC_MAX_STREAM_SIZE		SZ_16M
#define VDEC_MAX_FRAME_BUFS		32

/* To find out the frame rate, and how many times without a frame is a pause */
#define VDEC_RATE_MS			500
#define VDEC_RATE_PAUSE			4

static bool ten_bit;
module_param(ten_bit, bool, 0444);
MODULE_PARM_DESC(ten_bit, "Announce the 10 bit profiles, for user space that knows MT2110T/R");

struct vdec_buf {
	struct v4l2_m2m_buffer m2m;
	bool queued;	/* stream: not decoded yet, frame: not shown yet */
	bool in_fw;	/* the firmware may access it */
	bool shown;	/* since the firmware got it */
};

struct vdec_inst {
	struct vcodec_inst base;
	struct work_struct work;	/* job of the m2m device */
	struct work_struct frame_work;	/* gives frames to the firmware */
	struct delayed_work rate_work;	/* tells it how fast to be */

	struct v4l2_pix_format_mplane src;
	struct v4l2_pix_format_mplane dst;
	struct v4l2_rect crop;
	struct v4l2_ctrl *min_bufs;

	struct mutex lock;		/* protects the following and vdec_buf */
	bool src_on;
	bool dst_on;
	bool clock_on;
	unsigned long rate_since;
	unsigned int rate_bufs;		/* that came since then */
	unsigned int rate_pause;
	u32 rate;
	bool header;			/* the format of the frames is known */
	bool wait_dst;			/* until frames of that are streaming */
	bool wait_frame;		/* the firmware needs another one */
	unsigned int num_given;		/* frames that it got ahead */
	bool flushing;			/* no more frames to the firmware */
	bool stop;			/* decode up to last_src, then drain */
	bool stopped;
	bool send_last;			/* the next frame is the empty last one */
	bool failed;
	struct vb2_v4l2_buffer *last_src;
};

static const struct vdec_codec {
	u32 fourcc;
	int id;
	struct v4l2_frmsize_stepwise size;
} vdec_codecs[] = {
	{ V4L2_PIX_FMT_H264, VDEC_CODEC_H264, { 64, VDEC_MAX_WIDTH, 1, 64, VDEC_MAX_HEIGHT, 1 } },
	{ V4L2_PIX_FMT_HEVC, VDEC_CODEC_HEVC, { 16, VDEC_MAX_WIDTH, 1, 16, VDEC_MAX_HEIGHT, 1 } },
	{ V4L2_PIX_FMT_VP9, VDEC_CODEC_VP9, { 16, VDEC_MAX_WIDTH, 1, 16, VDEC_MAX_HEIGHT, 1 } },
};

static const u32 vdec_frame_formats[] = {
	V4L2_PIX_FMT_MM21, V4L2_PIX_FMT_MT2110T, V4L2_PIX_FMT_MT2110R, V4L2_PIX_FMT_NV12,
};

/*
 * The names with an S are for both planes in one buffer. There is no such
 * format in V4L2, so the firmware gets two addresses instead.
 */
static const struct {
	u32 fw;
	u32 fourcc;
} vdec_fw_formats[] = {
	{ v4l2_fourcc('M', 'M', '2', '1'), V4L2_PIX_FMT_MM21 },
	{ v4l2_fourcc('M', '2', '1', 'S'), V4L2_PIX_FMT_MM21 },
	{ v4l2_fourcc('M', 'T', '2', 'T'), V4L2_PIX_FMT_MT2110T },
	{ v4l2_fourcc('M', 'T', 'S', 'T'), V4L2_PIX_FMT_MT2110T },
	{ v4l2_fourcc('M', 'T', '2', 'R'), V4L2_PIX_FMT_MT2110R },
	{ v4l2_fourcc('M', 'T', 'S', 'R'), V4L2_PIX_FMT_MT2110R },
	{ v4l2_fourcc('N', 'V', '1', '2'), V4L2_PIX_FMT_NV12 },
};

static struct vdec_inst *to_vdec(struct vcodec_inst *base)
{
	return container_of(base, struct vdec_inst, base);
}

static struct vdec_buf *to_vdec_buf(struct vb2_v4l2_buffer *vbuf)
{
	return container_of(vbuf, struct vdec_buf, m2m.vb);
}

static struct v4l2_m2m_ctx *vdec_m2m(struct vdec_inst *inst)
{
	return inst->base.fh.m2m_ctx;
}

static const struct vdec_codec *vdec_codec(u32 fourcc)
{
	int i;

	for (i = 0; i < ARRAY_SIZE(vdec_codecs); i++)
		if (vdec_codecs[i].fourcc == fourcc)
			return &vdec_codecs[i];

	return NULL;
}

static int vdec_codec_id(struct vcodec_inst *base)
{
	return vdec_codec(to_vdec(base)->src.pixelformat)->id;
}

static struct vdec_buf *vdec_find_buf(struct vb2_queue *q, u64 cookie)
{
	struct vb2_v4l2_buffer *vbuf = vcodec_find_buf(q, cookie);

	return vbuf ? to_vdec_buf(vbuf) : NULL;
}

static void vdec_src_done(struct vdec_inst *inst, struct vdec_buf *buf,
			  enum vb2_buffer_state state)
{
	lockdep_assert_held(&inst->lock);

	if (buf->queued) {
		v4l2_m2m_src_buf_remove_by_buf(vdec_m2m(inst), &buf->m2m.vb);
		if (inst->last_src == &buf->m2m.vb)
			inst->last_src = NULL;
		buf->queued = false;
	}
	if (!buf->in_fw)
		vcodec_buf_done(&inst->base, &buf->m2m.vb, state);
}

static void vdec_take_stream_bufs(struct vdec_inst *inst)
{
	struct vdec_bs_list *list = &((struct vdec_vsi *)inst->base.vsi)->bs_free;
	struct vdec_buf *buf;
	int pos;

	lockdep_assert_held(&inst->lock);

	while ((pos = vcodec_list_pop(&list->read, &list->count)) >= 0) {
		buf = vdec_find_buf(v4l2_m2m_get_src_vq(vdec_m2m(inst)),
				    READ_ONCE(list->cookie[pos]));
		if (!buf || !inst->src_on || !buf->in_fw)
			continue;
		buf->in_fw = false;
		/* Else it is still up to the START command */
		if (!buf->queued)
			vdec_src_done(inst, buf, VB2_BUF_STATE_DONE);
	}
}

static void vdec_send_last(struct vdec_inst *inst)
{
	struct vb2_v4l2_buffer *vbuf;
	int i;

	lockdep_assert_held(&inst->lock);

	vbuf = inst->dst_on ? v4l2_m2m_dst_buf_remove(vdec_m2m(inst)) : NULL;
	inst->send_last = !vbuf;
	if (!vbuf)
		return;

	to_vdec_buf(vbuf)->queued = false;
	for (i = 0; i < vbuf->vb2_buf.num_planes; i++)
		vb2_set_plane_payload(&vbuf->vb2_buf, i, 0);
	vbuf->flags |= V4L2_BUF_FLAG_LAST;
	vbuf->field = V4L2_FIELD_NONE;
	vcodec_buf_done(&inst->base, vbuf, VB2_BUF_STATE_DONE);
}

static void vdec_show(struct vdec_inst *inst, struct vdec_buf *buf,
		      const struct vdec_fb_entry *entry)
{
	struct vb2_v4l2_buffer *vbuf = &buf->m2m.vb;
	int i;

	vbuf->flags &= ~(V4L2_BUF_FLAG_KEYFRAME | V4L2_BUF_FLAG_PFRAME |
			 V4L2_BUF_FLAG_BFRAME | V4L2_BUF_FLAG_LAST);
	if (entry->type == VDEC_FRAME_I)
		vbuf->flags |= V4L2_BUF_FLAG_KEYFRAME;
	else if (entry->type == VDEC_FRAME_P)
		vbuf->flags |= V4L2_BUF_FLAG_PFRAME;
	else if (entry->type == VDEC_FRAME_B)
		vbuf->flags |= V4L2_BUF_FLAG_BFRAME;
	vbuf->field = V4L2_FIELD_NONE;
	vbuf->vb2_buf.timestamp = entry->timestamp;
	for (i = 0; i < inst->dst.num_planes; i++)
		vb2_set_plane_payload(&vbuf->vb2_buf, i,
				      inst->dst.plane_fmt[i].sizeimage);

	buf->queued = false;
	buf->shown = true;
	vcodec_buf_done(&inst->base, vbuf, VB2_BUF_STATE_DONE);
}

static void vdec_take_frames(struct vdec_inst *inst)
{
	struct vb2_queue *q = v4l2_m2m_get_dst_vq(vdec_m2m(inst));
	struct vdec_vsi *vsi = inst->base.vsi;
	struct vdec_fb_entry entry;
	struct vdec_buf *buf;
	int pos;

	lockdep_assert_held(&inst->lock);

	/* A frame may be in both lists */
	while ((pos = vcodec_list_pop(&vsi->fb_show.read, &vsi->fb_show.count)) >= 0) {
		entry = vsi->fb_show.entry[pos];
		buf = vdec_find_buf(q, entry.cookie);
		if (buf && inst->dst_on && buf->in_fw && buf->queued &&
		    !entry.special)
			vdec_show(inst, buf, &entry);
	}

	while ((pos = vcodec_list_pop(&vsi->fb_free.read, &vsi->fb_free.count)) >= 0) {
		entry = vsi->fb_free.entry[pos];
		buf = vdec_find_buf(q, entry.cookie);
		if (!buf || !inst->dst_on || !buf->in_fw)
			continue;
		/* These are used again, unless they shall go */
		if (vsi->input_driven == VDEC_INPUT_PUT_FRAME &&
		    !inst->flushing && !buf->shown && !entry.special)
			continue;
		buf->in_fw = false;
		if (buf->queued)
			v4l2_m2m_buf_queue(vdec_m2m(inst), &buf->m2m.vb);
	}

	if (inst->send_last)
		vdec_send_last(inst);
}

static bool vdec_wants_frames(struct vdec_inst *inst)
{
	return inst->header && inst->dst_on && !inst->wait_dst &&
	       !inst->flushing && !inst->stopped && !inst->failed &&
	       ((struct vdec_vsi *)inst->base.vsi)->input_driven == VDEC_INPUT_PUT_FRAME;
}

static void vdec_kick_frames(struct vdec_inst *inst)
{
	if (vdec_wants_frames(inst))
		queue_work(inst->base.vdev->wq, &inst->frame_work);
}

/* The firmware has something in its lists, while a command is running */
static void vdec_frames(struct vcodec_inst *base)
{
	struct vdec_inst *inst = to_vdec(base);

	guard(mutex)(&inst->lock);

	vdec_take_frames(inst);
	vdec_kick_frames(inst);
}

/* Commands. None of these with inst->lock held, vdec_frames() needs it. */

static int vdec_set_param(struct vdec_inst *inst, u32 id, u32 data)
{
	struct vdec_param_cmd cmd = { .id = id, .data[0] = data };

	return vcodec_cmd(&inst->base, &cmd.cmd, sizeof(cmd), VDEC_MSG_SET_PARAM,
			  VCODEC_TIMEOUT_MS);
}

static int vdec_reset(struct vdec_inst *inst, enum vdec_reset_type type)
{
	struct vdec_reset_cmd cmd = { .type = type };
	int ret;

	ret = vcodec_cmd(&inst->base, &cmd.cmd, sizeof(cmd), VDEC_MSG_RESET,
			 VCODEC_TIMEOUT_MS);

	guard(mutex)(&inst->lock);
	vdec_take_stream_bufs(inst);
	vdec_take_frames(inst);
	return ret;
}

/* The firmware should have given back all buffers, but do not rely on that */
static void vdec_reclaim(struct vdec_inst *inst, enum vb2_buffer_state state)
{
	struct v4l2_m2m_ctx *m2m = vdec_m2m(inst);
	struct vdec_buf *buf;
	int i;

	lockdep_assert_held(&inst->lock);

	for (i = 1; inst->src_on && i <= VB2_MAX_FRAME; i++) {
		buf = vdec_find_buf(v4l2_m2m_get_src_vq(m2m), i);
		if (!buf || !buf->in_fw)
			continue;
		buf->in_fw = false;
		if (!buf->queued)
			vdec_src_done(inst, buf, state);
	}
	for (i = 1; inst->dst_on && i <= VB2_MAX_FRAME; i++) {
		buf = vdec_find_buf(v4l2_m2m_get_dst_vq(m2m), i);
		if (!buf || !buf->in_fw)
			continue;
		buf->in_fw = false;
		if (buf->queued)
			v4l2_m2m_buf_queue(m2m, &buf->m2m.vb);
	}
}

/* Make the firmware forget all buffers */
static int vdec_flush(struct vdec_inst *inst, enum vb2_buffer_state state)
{
	struct vdec_vsi *vsi = inst->base.vsi;
	struct vdec_frame_cmd none = { };
	int ret = 0;

	scoped_guard(mutex, &inst->lock)
		inst->flushing = true;
	cancel_work_sync(&inst->frame_work);

	if (vsi->input_driven == VDEC_INPUT_PUT_FRAME)
		ret = vcodec_cmd(&inst->base, &none.cmd, sizeof(none),
				 VDEC_MSG_FRAME_BUFFER, VCODEC_TIMEOUT_MS);
	if (ret != -EIO)
		ret = vdec_reset(inst, VDEC_FLUSH);

	guard(mutex)(&inst->lock);
	vdec_reclaim(inst, state);
	inst->wait_frame = false;
	inst->flushing = false;
	vdec_kick_frames(inst);
	return ret;
}

/* Decode a buffer to the end, or just look for a header if there is no frame */
static int vdec_start(struct vdec_inst *inst, struct vb2_v4l2_buffer *src,
		      struct vb2_v4l2_buffer *dst, u32 *result)
{
	struct vdec_vsi *vsi = inst->base.vsi;
	struct vb2_buffer *vb = &src->vb2_buf;
	struct vdec_start_cmd cmd = {
		.size = vb2_get_plane_payload(vb, 0),
		.length = vb2_plane_size(vb, 0),
		.flags = src->flags,
	};
	int ret, i;

	vsi->dec.bs_cookie = vb->index + 1;
	vsi->dec.bs_dma = vb2_dma_contig_plane_dma_addr(vb, 0);
	vsi->dec.timestamp = vb->timestamp;
	if (dst) {
		vsi->dec.fb_cookie = dst->vb2_buf.index + 1;
		vsi->dec.fb_index = dst->vb2_buf.index;
		for (i = 0; i < dst->vb2_buf.num_planes; i++)
			vsi->dec.fb_dma[i] =
				vb2_dma_contig_plane_dma_addr(&dst->vb2_buf, i);
		vsi->general_fd = -1;
		vsi->general_size = 0;
	} else if (vsi->input_driven == VDEC_INPUT_PAIR) {
		vsi->dec.fb_cookie = 0;
		vsi->dec.fb_index = 0xff;
	}

	ret = vcodec_cmd(&inst->base, &cmd.cmd, sizeof(cmd), VDEC_MSG_START,
			 inst->header ? VCODEC_TIMEOUT_MS : VCODEC_FIRST_TIMEOUT_MS);
	*result = vsi->dec.result;
	return ret;
}

/* Show what is left, all buffers are free after that */
static int vdec_drain(struct vdec_inst *inst)
{
	int ret;

	ret = vdec_reset(inst, VDEC_DRAIN);
	if (ret == -EIO)
		return ret;

	return vdec_flush(inst, VB2_BUF_STATE_DONE);
}

static int vdec_finish(struct vdec_inst *inst)
{
	static const struct v4l2_event eos = { .type = V4L2_EVENT_EOS };
	int ret = 0;

	scoped_guard(mutex, &inst->lock)
		inst->stopped = true;
	if (inst->header)
		ret = vdec_drain(inst);

	guard(mutex)(&inst->lock);
	inst->stop = false;
	/* Has to be there when user space gets the last frame */
	v4l2_event_queue_fh(&inst->base.fh, &eos);
	vdec_send_last(inst);
	return ret;
}

static int vdec_new_format(struct vdec_inst *inst)
{
	static const struct v4l2_event change = {
		.type = V4L2_EVENT_SOURCE_CHANGE,
		.u.src_change.changes = V4L2_EVENT_SRC_CH_RESOLUTION,
	};
	struct vdec_vsi *vsi = inst->base.vsi;
	struct v4l2_pix_format_mplane pix = inst->dst;
	struct v4l2_rect crop = vsi->crop;
	struct vdec_pic pic = vsi->pic;
	u32 dpb_size = vsi->dec.dpb_size;
	int ret, i;

	for (i = 0; i < ARRAY_SIZE(vdec_fw_formats); i++)
		if (vdec_fw_formats[i].fw == pic.fourcc)
			break;
	if (i == ARRAY_SIZE(vdec_fw_formats) || !pic.buf_width || !pic.buf_height ||
	    pic.buf_width > ALIGN(VDEC_MAX_WIDTH, 128) ||
	    pic.buf_height > ALIGN(VDEC_MAX_HEIGHT, 128) ||
	    max(pic.plane_size[0], pic.plane_size[1]) > SZ_128M ||
	    !pic.width || pic.width > pic.buf_width ||
	    !pic.height || pic.height > pic.buf_height) {
		dev_err(inst->base.vdev->dev, "unknown frames, %p4cc %ux%u\n",
			&pic.fourcc, pic.buf_width, pic.buf_height);
		return -EINVAL;
	}

	v4l2_fill_pixfmt_mp(&pix, vdec_fw_formats[i].fourcc, pic.buf_width,
			    pic.buf_height);
	for (i = 0; i < pix.num_planes; i++)
		pix.plane_fmt[i].sizeimage = max(pix.plane_fmt[i].sizeimage,
						 pic.plane_size[i]);
	if (crop.left < 0 || crop.top < 0 || !crop.width || !crop.height ||
	    crop.width > pic.buf_width || crop.left > pic.buf_width - crop.width ||
	    crop.height > pic.buf_height || crop.top > pic.buf_height - crop.height)
		crop = (struct v4l2_rect){ .width = pic.width, .height = pic.height };

	/* The frames in the old format first */
	scoped_guard(mutex, &inst->lock)
		inst->wait_dst = true;
	if (inst->header) {
		ret = vdec_drain(inst);
		if (ret)
			return ret;
	}
	if (vsi->input_driven != VDEC_INPUT_PAIR)
		vsi->blocked = 1;

	v4l2_ctrl_s_ctrl(inst->min_bufs, clamp(dpb_size, 1, VDEC_MAX_FRAME_BUFS));

	guard(mutex)(&inst->lock);
	inst->dst = pix;
	inst->crop = crop;
	inst->header = true;
	v4l2_event_queue_fh(&inst->base.fh, &change);
	if (inst->dst_on)
		vdec_send_last(inst);
	return 0;
}

static int vdec_open_stream(struct vdec_inst *inst)
{
	struct vdec_vsi *vsi;
	int ret;

	ret = vcodec_inst_start(&inst->base);
	if (ret)
		return ret;

	vsi = inst->base.vsi;
	vsi->blocked = 0;
	if (vsi->input_driven != VDEC_INPUT_PAIR &&
	    vsi->input_driven != VDEC_INPUT_PUT_FRAME) {
		dev_err(inst->base.vdev->dev, "unknown way to feed frames %u\n",
			vsi->input_driven);
		return -EINVAL;
	}
	vsi->params.width = 0;
	vsi->params.height = 0;
	vsi->params.changed |= VDEC_CHANGED_FRAME_SIZE;
	ret = vdec_set_param(inst, VDEC_PARAM_DEC_PARAMS, 0);
	return ret == -EIO ? ret : 0;
}

static int vdec_run(struct vdec_inst *inst)
{
	struct vb2_v4l2_buffer *src, *dst = NULL;
	struct vdec_vsi *vsi;
	unsigned int given;
	u32 result = 0;
	int ret;

	if (inst->stop && !inst->last_src)
		return vdec_finish(inst);

	if (!inst->base.id) {
		ret = vdec_open_stream(inst);
		if (ret)
			return ret;
	}
	vsi = inst->base.vsi;

	scoped_guard(mutex, &inst->lock) {
		src = v4l2_m2m_next_src_buf(vdec_m2m(inst));
		if (!src)
			return 0;
		if (inst->header && vsi->input_driven == VDEC_INPUT_PAIR) {
			dst = v4l2_m2m_dst_buf_remove(vdec_m2m(inst));
			if (!dst)
				return 0;
			to_vdec_buf(dst)->in_fw = true;
			to_vdec_buf(dst)->shown = false;
		}
		to_vdec_buf(src)->in_fw = true;
		given = inst->num_given;
	}

	ret = vdec_start(inst, src, dst, &result);
	if (ret == -EIO)
		return ret;

	scoped_guard(mutex, &inst->lock) {
		vdec_take_stream_bufs(inst);
		if (!vsi->output_async)
			vdec_take_frames(inst);

		if (ret || result & (VDEC_NOT_SUPPORTED | VDEC_NEED_HEADER)) {
			/* The firmware did not do anything with the buffers */
			to_vdec_buf(src)->in_fw = false;
			vdec_src_done(inst, to_vdec_buf(src),
				      result & VDEC_NEED_HEADER ? VB2_BUF_STATE_DONE :
								  VB2_BUF_STATE_ERROR);
			if (dst && to_vdec_buf(dst)->in_fw) {
				to_vdec_buf(dst)->in_fw = false;
				if (to_vdec_buf(dst)->queued)
					v4l2_m2m_buf_queue(vdec_m2m(inst), dst);
			}
		} else if (result & (VDEC_NEW_FORMAT | VDEC_NEED_FRAME)) {
			/* Has to be decoded once more */
			to_vdec_buf(src)->in_fw = false;
			inst->wait_frame = !(result & VDEC_NEW_FORMAT) &&
					   given == inst->num_given;
		} else {
			vdec_src_done(inst, to_vdec_buf(src), VB2_BUF_STATE_DONE);
		}
	}

	if (result & VDEC_NOT_SUPPORTED) {
		dev_err(inst->base.vdev->dev, "stream not supported\n");
		return -EINVAL;
	}
	if (ret)
		return 0;

	return result & VDEC_NEW_FORMAT ? vdec_new_format(inst) : 0;
}

/* Nothing but stopping both queues helps, user space gets errors until then */
static void vdec_crash(struct vcodec_inst *base)
{
	struct v4l2_m2m_ctx *m2m = base->fh.m2m_ctx;

	WRITE_ONCE(to_vdec(base)->failed, true);
	vb2_queue_error(v4l2_m2m_get_src_vq(m2m));
	vb2_queue_error(v4l2_m2m_get_dst_vq(m2m));
}

static void vdec_work(struct work_struct *work)
{
	struct vdec_inst *inst = container_of(work, struct vdec_inst, work);

	if (vdec_run(inst))
		vdec_crash(&inst->base);
	v4l2_m2m_job_finish(inst->base.vdev->m2m_dev, vdec_m2m(inst));
}

static struct vb2_v4l2_buffer *vdec_next_frame(struct vdec_inst *inst)
{
	struct vb2_v4l2_buffer *vbuf;

	guard(mutex)(&inst->lock);

	if (!vdec_wants_frames(inst))
		return NULL;
	vbuf = v4l2_m2m_dst_buf_remove(vdec_m2m(inst));
	if (vbuf) {
		to_vdec_buf(vbuf)->in_fw = true;
		to_vdec_buf(vbuf)->shown = false;
	}
	return vbuf;
}

static void vdec_frame_work(struct work_struct *work)
{
	struct vdec_inst *inst = container_of(work, struct vdec_inst, frame_work);
	struct vb2_v4l2_buffer *vbuf;

	while ((vbuf = vdec_next_frame(inst))) {
		struct vb2_buffer *vb = &vbuf->vb2_buf;
		struct vdec_frame_cmd cmd = {
			.cookie = vb->index + 1,
			.luma = vb2_dma_contig_plane_dma_addr(vb, 0),
			.chroma = vb2_dma_contig_plane_dma_addr(vb, 1),
			.general = U64_MAX,
			.index = vb->index,
		};

		if (vcodec_cmd(&inst->base, &cmd.cmd, sizeof(cmd),
			       VDEC_MSG_FRAME_BUFFER, VCODEC_TIMEOUT_MS))
			break;

		guard(mutex)(&inst->lock);
		inst->num_given++;
		inst->wait_frame = false;
	}
	v4l2_m2m_try_schedule(vdec_m2m(inst));
}

static bool vdec_rate_near(u32 rate, u32 other)
{
	return abs_diff(rate, other) * 5 < rate;
}

/*
 * The firmware sets the clock for the rate that the instances need. Nobody
 * knows it, so measure it. It counts if it stays the same for a while.
 */
static void vdec_rate_work(struct work_struct *work)
{
	struct vdec_inst *inst = container_of(to_delayed_work(work),
					      struct vdec_inst, rate_work);
	struct vdec_vsi *vsi = inst->base.vsi;
	u32 last = inst->rate, ms, rate;
	bool active, update;

	scoped_guard(mutex, &inst->lock) {
		ms = jiffies_to_msecs(jiffies - inst->rate_since);
		rate = ms ? inst->rate_bufs * MSEC_PER_SEC / ms : 0;
		inst->rate_pause = inst->rate_bufs ? 0 : inst->rate_pause + 1;
		active = inst->rate_pause < VDEC_RATE_PAUSE;
		inst->rate_bufs = 0;
		inst->rate_since = jiffies;
		inst->rate = rate;
	}

	update = active != vsi->is_active;
	vsi->is_active = active;
	if (last && rate && vdec_rate_near(last, rate)) {
		rate = max(rate, last);
		if (!vsi->op_rate_adaptive ||
		    !vdec_rate_near(vsi->op_rate_adaptive, rate)) {
			vsi->op_rate_adaptive = rate;
			update = true;
		}
	}
	if (update && vdec_set_param(inst, VDEC_PARAM_MMDVFS,
				     VDEC_MMDVFS_UPDATE) != -EIO)
		vdec_set_param(inst, VDEC_PARAM_MMDVFS, VDEC_MMDVFS_SET);

	if (active)
		queue_delayed_work(inst->base.vdev->wq, &inst->rate_work,
				   msecs_to_jiffies(VDEC_RATE_MS));
}

static void vdec_device_run(void *priv)
{
	struct vdec_inst *inst = priv;

	queue_work(inst->base.vdev->wq, &inst->work);
}

static int vdec_job_ready(void *priv)
{
	struct vdec_inst *inst = priv;
	struct v4l2_m2m_ctx *m2m = vdec_m2m(inst);
	struct vdec_vsi *vsi = inst->base.vsi;
	bool ahead = inst->header && vsi->input_driven != VDEC_INPUT_PAIR;

	if (READ_ONCE(inst->failed) || inst->stopped || inst->wait_dst)
		return 0;
	/* The firmware sends a message after it has cleared that */
	if (ahead && READ_ONCE(vsi->blocked))
		return 0;
	if (inst->stop && !inst->last_src)
		return 1;
	if (!v4l2_m2m_num_src_bufs_ready(m2m) || inst->wait_frame)
		return 0;

	return !inst->header || ahead || v4l2_m2m_num_dst_bufs_ready(m2m);
}

/* START may wait for a frame, which it will not get any more */
static void vdec_job_abort(void *priv)
{
	struct vdec_inst *inst = priv;
	struct vdec_frame_cmd none = { };

	if (inst->header &&
	    ((struct vdec_vsi *)inst->base.vsi)->input_driven == VDEC_INPUT_PUT_FRAME)
		vcodec_cmd(&inst->base, &none.cmd, sizeof(none),
			   VDEC_MSG_FRAME_BUFFER, VCODEC_TIMEOUT_MS);
}

static const struct v4l2_m2m_ops vdec_m2m_ops = {
	.device_run = vdec_device_run,
	.job_ready = vdec_job_ready,
	.job_abort = vdec_job_abort,
};

/* Buffers */

static int vdec_queue_setup(struct vb2_queue *q, unsigned int *num_buffers,
			    unsigned int *num_planes, unsigned int sizes[],
			    struct device *alloc_devs[])
{
	struct vdec_inst *inst = vb2_get_drv_priv(q);
	bool out = V4L2_TYPE_IS_OUTPUT(q->type);
	struct v4l2_pix_format_mplane *pix = out ? &inst->src : &inst->dst;
	int i;

	*num_planes = pix->num_planes;
	for (i = 0; i < pix->num_planes; i++)
		sizes[i] = pix->plane_fmt[i].sizeimage;
	if (!out)
		*num_buffers = umax(*num_buffers, inst->min_bufs->cur.val);

	return 0;
}

static int vdec_buf_out_validate(struct vb2_buffer *vb)
{
	to_vb2_v4l2_buffer(vb)->field = V4L2_FIELD_NONE;
	return 0;
}

static int vdec_buf_prepare(struct vb2_buffer *vb)
{
	struct vdec_inst *inst = vb2_get_drv_priv(vb->vb2_queue);
	int i;

	if (V4L2_TYPE_IS_OUTPUT(vb->type))
		return 0;

	guard(mutex)(&inst->lock);

	/* Will not be used, user space just did not notice the new format yet */
	if (inst->wait_dst && inst->dst_on)
		return 0;

	for (i = 0; i < inst->dst.num_planes; i++)
		if (vb2_plane_size(vb, i) < inst->dst.plane_fmt[i].sizeimage)
			return -EINVAL;

	return 0;
}

static void vdec_buf_queue(struct vb2_buffer *vb)
{
	struct vdec_inst *inst = vb2_get_drv_priv(vb->vb2_queue);
	struct vb2_v4l2_buffer *vbuf = to_vb2_v4l2_buffer(vb);
	struct vdec_buf *buf = to_vdec_buf(vbuf);

	guard(mutex)(&inst->lock);

	buf->queued = true;
	if (V4L2_TYPE_IS_OUTPUT(vb->type)) {
		v4l2_m2m_buf_queue(vdec_m2m(inst), vbuf);
		inst->rate_bufs++;
		if (inst->clock_on)
			queue_delayed_work(inst->base.vdev->wq, &inst->rate_work,
					   inst->rate_pause < VDEC_RATE_PAUSE ?
					   msecs_to_jiffies(VDEC_RATE_MS) : 0);
		return;
	}

	/* Else when the firmware is done with it */
	if (!buf->in_fw)
		v4l2_m2m_buf_queue(vdec_m2m(inst), vbuf);
	if (!inst->dst_on)
		return;
	inst->wait_frame = false;
	if (inst->send_last)
		vdec_send_last(inst);
	vdec_kick_frames(inst);
}

static void vdec_return_bufs(struct vdec_inst *inst, struct vb2_queue *q,
			     enum vb2_buffer_state state)
{
	struct v4l2_m2m_ctx *m2m = vdec_m2m(inst);
	bool out = V4L2_TYPE_IS_OUTPUT(q->type);
	struct vb2_v4l2_buffer *vbuf;

	while ((vbuf = out ? v4l2_m2m_src_buf_remove(m2m) :
			     v4l2_m2m_dst_buf_remove(m2m))) {
		to_vdec_buf(vbuf)->queued = false;
		v4l2_m2m_buf_done(vbuf, state);
	}
}

static int vdec_start_frames(struct vdec_inst *inst, struct vb2_queue *q)
{
	struct vdec_vsi *vsi = inst->base.vsi;
	int ret;

	vsi->dec.num_planes = inst->dst.num_planes;
	vsi->blocked = 0;
	ret = vdec_set_param(inst, VDEC_PARAM_NUM_FRAMES, vb2_get_num_buffers(q));
	if (ret == -EIO)
		return ret;

	/* The firmware sets the clock */
	vsi->inst_id = inst->base.id;
	vsi->op_rate = 0;
	vsi->op_rate_adaptive = 0;
	vsi->priority = -1;
	vsi->codec = inst->src.pixelformat;
	vsi->is_active = 1;
	ret = vdec_set_param(inst, VDEC_PARAM_MMDVFS, VDEC_MMDVFS_START);
	if (ret == -EIO)
		return ret;

	inst->clock_on = true;
	inst->rate = 0;
	inst->rate_bufs = 0;
	inst->rate_pause = 0;
	inst->rate_since = jiffies;
	queue_delayed_work(inst->base.vdev->wq, &inst->rate_work,
			   msecs_to_jiffies(VDEC_RATE_MS));
	return 0;
}

static int vdec_start_streaming(struct vb2_queue *q, unsigned int count)
{
	struct vdec_inst *inst = vb2_get_drv_priv(q);
	int ret = 0;

	if (inst->failed && !inst->src_on && !inst->dst_on) {
		vcodec_inst_stop(&inst->base);
		inst->header = false;
		inst->wait_dst = false;
		inst->failed = false;
	}

	/* Only possible again after both queues have been stopped */
	if (inst->failed)
		ret = -EIO;
	else if (!V4L2_TYPE_IS_OUTPUT(q->type) && inst->header)
		ret = vdec_start_frames(inst, q);
	if (ret) {
		vdec_return_bufs(inst, q, VB2_BUF_STATE_QUEUED);
		return ret;
	}

	guard(mutex)(&inst->lock);
	inst->base.sequence[V4L2_TYPE_IS_OUTPUT(q->type)] = 0;
	if (V4L2_TYPE_IS_OUTPUT(q->type)) {
		inst->src_on = true;
		inst->stopped = false;
	} else {
		inst->dst_on = true;
		inst->wait_dst = false;
		if (inst->send_last)
			vdec_send_last(inst);
		else
			inst->stopped = false;
	}
	vdec_kick_frames(inst);
	return 0;
}

static void vdec_stop_streaming(struct vb2_queue *q)
{
	struct vdec_inst *inst = vb2_get_drv_priv(q);
	bool out = V4L2_TYPE_IS_OUTPUT(q->type);

	/* No job is running now */
	scoped_guard(mutex, &inst->lock) {
		/* A new format does not end what was to be decoded */
		if (out || !inst->wait_dst) {
			inst->stop = false;
			inst->last_src = NULL;
		}
		if (!out)
			inst->wait_dst = inst->header;
	}

	if (inst->header)
		vdec_flush(inst, VB2_BUF_STATE_ERROR);
	if (!out && inst->clock_on) {
		inst->clock_on = false;
		cancel_delayed_work_sync(&inst->rate_work);
		((struct vdec_vsi *)inst->base.vsi)->is_active = 0;
		vdec_set_param(inst, VDEC_PARAM_MMDVFS, VDEC_MMDVFS_END);
	}

	guard(mutex)(&inst->lock);
	vdec_reclaim(inst, VB2_BUF_STATE_ERROR);
	vdec_return_bufs(inst, q, VB2_BUF_STATE_ERROR);
	if (out) {
		inst->src_on = false;
	} else {
		inst->dst_on = false;
		inst->send_last = false;
	}
}

static const struct vb2_ops vdec_qops = {
	.queue_setup = vdec_queue_setup,
	.buf_out_validate = vdec_buf_out_validate,
	.buf_prepare = vdec_buf_prepare,
	.buf_queue = vdec_buf_queue,
	.start_streaming = vdec_start_streaming,
	.stop_streaming = vdec_stop_streaming,
};

static int vdec_queue_init(void *priv, struct vb2_queue *src_vq,
			   struct vb2_queue *dst_vq)
{
	struct vdec_inst *inst = priv;
	struct vcodec_dev *vdev = inst->base.vdev;
	int ret;

	src_vq->type = V4L2_BUF_TYPE_VIDEO_OUTPUT_MPLANE;
	src_vq->io_modes = VB2_MMAP | VB2_DMABUF;
	src_vq->drv_priv = inst;
	src_vq->ops = &vdec_qops;
	src_vq->mem_ops = &vb2_dma_contig_memops;
	src_vq->buf_struct_size = sizeof(struct vdec_buf);
	src_vq->timestamp_flags = V4L2_BUF_FLAG_TIMESTAMP_COPY;
	src_vq->lock = &inst->base.queue_lock;
	/* The firmware reads the stream itself */
	src_vq->dev = mtk_vcp_dma_dev(vdev->vcp);
	ret = vb2_queue_init(src_vq);
	if (ret)
		return ret;

	*dst_vq = (struct vb2_queue){
		.type = V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE,
		.io_modes = VB2_MMAP | VB2_DMABUF,
		.drv_priv = inst,
		.ops = &vdec_qops,
		.mem_ops = &vb2_dma_contig_memops,
		.buf_struct_size = sizeof(struct vdec_buf),
		.timestamp_flags = V4L2_BUF_FLAG_TIMESTAMP_COPY,
		.lock = &inst->base.queue_lock,
		.dev = vdev->dev,
	};
	return vb2_queue_init(dst_vq);
}

/* ioctls */

static struct vdec_inst *vdec_file_inst(struct file *file)
{
	return to_vdec(vcodec_file_inst(file));
}

static void vdec_adjust_src(struct v4l2_pix_format_mplane *pix)
{
	const struct vdec_codec *codec = vdec_codec(pix->pixelformat);
	u32 size;

	if (!codec) {
		codec = &vdec_codecs[0];
		pix->pixelformat = codec->fourcc;
	}

	v4l2_apply_frmsize_constraints(&pix->width, &pix->height, &codec->size);
	size = pix->num_planes ? pix->plane_fmt[0].sizeimage : 0;
	size = max(size, pix->width * pix->height * 3 / 4);
	pix->field = V4L2_FIELD_NONE;
	pix->flags = 0;
	pix->num_planes = 1;
	memset(pix->plane_fmt, 0, sizeof(pix->plane_fmt));
	pix->plane_fmt[0].sizeimage = ALIGN(clamp(size, VDEC_MIN_STREAM_SIZE,
						  VDEC_MAX_STREAM_SIZE), SZ_4K);
}

/* As long as the stream has not told its format */
static void vdec_guess_dst(struct v4l2_pix_format_mplane *pix,
			   const struct v4l2_pix_format_mplane *src)
{
	int i;

	for (i = ARRAY_SIZE(vdec_frame_formats) - 1; i > 0; i--)
		if (vdec_frame_formats[i] == pix->pixelformat)
			break;

	*pix = *src;
	pix->num_planes = 0;
	memset(pix->plane_fmt, 0, sizeof(pix->plane_fmt));
	v4l2_fill_pixfmt_mp(pix, vdec_frame_formats[i], ALIGN(src->width, 64),
			    ALIGN(src->height, 64));
}

static int vdec_enum_fmt_out(struct file *file, void *priv,
			     struct v4l2_fmtdesc *f)
{
	if (f->index >= ARRAY_SIZE(vdec_codecs))
		return -EINVAL;

	f->pixelformat = vdec_codecs[f->index].fourcc;
	f->flags = V4L2_FMT_FLAG_COMPRESSED | V4L2_FMT_FLAG_DYN_RESOLUTION;
	return 0;
}

static int vdec_enum_fmt_cap(struct file *file, void *priv,
			     struct v4l2_fmtdesc *f)
{
	struct vdec_inst *inst = vdec_file_inst(file);

	if (inst->header) {
		if (f->index)
			return -EINVAL;
		f->pixelformat = inst->dst.pixelformat;
		return 0;
	}

	if (f->index >= ARRAY_SIZE(vdec_frame_formats))
		return -EINVAL;
	f->pixelformat = vdec_frame_formats[f->index];
	return 0;
}

static int vdec_enum_framesizes(struct file *file, void *priv,
				struct v4l2_frmsizeenum *fsize)
{
	const struct vdec_codec *codec = vdec_codec(fsize->pixel_format);

	if (fsize->index || !codec)
		return -EINVAL;

	fsize->type = V4L2_FRMSIZE_TYPE_CONTINUOUS;
	fsize->stepwise = codec->size;
	return 0;
}

static int vdec_g_fmt_out(struct file *file, void *priv, struct v4l2_format *f)
{
	f->fmt.pix_mp = vdec_file_inst(file)->src;
	return 0;
}

static int vdec_g_fmt_cap(struct file *file, void *priv, struct v4l2_format *f)
{
	struct vdec_inst *inst = vdec_file_inst(file);

	guard(mutex)(&inst->lock);
	f->fmt.pix_mp = inst->dst;
	return 0;
}

static int vdec_try_fmt_out(struct file *file, void *priv, struct v4l2_format *f)
{
	vdec_adjust_src(&f->fmt.pix_mp);
	return 0;
}

static int vdec_try_fmt_cap(struct file *file, void *priv, struct v4l2_format *f)
{
	struct vdec_inst *inst = vdec_file_inst(file);

	guard(mutex)(&inst->lock);
	if (inst->header)
		f->fmt.pix_mp = inst->dst;
	else
		vdec_guess_dst(&f->fmt.pix_mp, &inst->src);
	return 0;
}

static int vdec_s_fmt_out(struct file *file, void *priv, struct v4l2_format *f)
{
	struct vdec_inst *inst = vdec_file_inst(file);
	struct v4l2_m2m_ctx *m2m = vdec_m2m(inst);

	guard(mutex)(&inst->base.queue_lock);

	if (vb2_is_busy(v4l2_m2m_get_src_vq(m2m)))
		return -EBUSY;

	vdec_adjust_src(&f->fmt.pix_mp);
	if (f->fmt.pix_mp.pixelformat != inst->src.pixelformat) {
		if (vb2_is_busy(v4l2_m2m_get_dst_vq(m2m)))
			return -EBUSY;
		/* The firmware has a different instance for each codec */
		vcodec_inst_stop(&inst->base);
		inst->header = false;
		inst->wait_dst = false;
	}

	guard(mutex)(&inst->lock);
	inst->src = f->fmt.pix_mp;
	if (!inst->header) {
		vdec_guess_dst(&inst->dst, &inst->src);
		inst->crop = (struct v4l2_rect){ .width = inst->src.width,
						 .height = inst->src.height };
	} else {
		inst->dst.colorspace = inst->src.colorspace;
		inst->dst.ycbcr_enc = inst->src.ycbcr_enc;
		inst->dst.quantization = inst->src.quantization;
		inst->dst.xfer_func = inst->src.xfer_func;
	}
	return 0;
}

static int vdec_s_fmt_cap(struct file *file, void *priv, struct v4l2_format *f)
{
	struct vdec_inst *inst = vdec_file_inst(file);

	guard(mutex)(&inst->base.queue_lock);

	if (vb2_is_busy(v4l2_m2m_get_dst_vq(vdec_m2m(inst))))
		return -EBUSY;

	vdec_try_fmt_cap(file, priv, f);
	guard(mutex)(&inst->lock);
	inst->dst = f->fmt.pix_mp;
	return 0;
}

static int vdec_g_selection(struct file *file, void *priv,
			    struct v4l2_selection *s)
{
	struct vdec_inst *inst = vdec_file_inst(file);

	if (s->type != V4L2_BUF_TYPE_VIDEO_CAPTURE)
		return -EINVAL;

	guard(mutex)(&inst->lock);
	switch (s->target) {
	case V4L2_SEL_TGT_COMPOSE:
	case V4L2_SEL_TGT_COMPOSE_DEFAULT:
	case V4L2_SEL_TGT_CROP:
	case V4L2_SEL_TGT_CROP_DEFAULT:
		s->r = inst->crop;
		return 0;
	case V4L2_SEL_TGT_CROP_BOUNDS:
	case V4L2_SEL_TGT_COMPOSE_BOUNDS:
	case V4L2_SEL_TGT_COMPOSE_PADDED:
		s->r = (struct v4l2_rect){ .width = inst->dst.width,
					   .height = inst->dst.height };
		return 0;
	default:
		return -EINVAL;
	}
}

static int vdec_decoder_cmd(struct file *file, void *priv,
			    struct v4l2_decoder_cmd *dc)
{
	struct vdec_inst *inst = vdec_file_inst(file);
	struct v4l2_m2m_ctx *m2m = vdec_m2m(inst);
	int ret;

	ret = v4l2_m2m_ioctl_try_decoder_cmd(file, priv, dc);
	if (ret)
		return ret;

	scoped_guard(mutex, &inst->lock) {
		if (inst->stop)
			return -EBUSY;
		if (dc->cmd == V4L2_DEC_CMD_STOP) {
			if (!inst->src_on || inst->stopped)
				return 0;
			inst->last_src = v4l2_m2m_last_src_buf(m2m);
			inst->stop = true;
		} else {
			inst->stopped = false;
			vb2_clear_last_buffer_dequeued(v4l2_m2m_get_dst_vq(m2m));
			vdec_kick_frames(inst);
		}
	}
	v4l2_m2m_try_schedule(m2m);
	return 0;
}

static int vdec_subscribe_event(struct v4l2_fh *fh,
				const struct v4l2_event_subscription *sub)
{
	switch (sub->type) {
	case V4L2_EVENT_EOS:
		return v4l2_event_subscribe(fh, sub, 0, NULL);
	case V4L2_EVENT_SOURCE_CHANGE:
		return v4l2_src_change_event_subscribe(fh, sub);
	default:
		return v4l2_ctrl_subscribe_event(fh, sub);
	}
}

static const struct v4l2_ioctl_ops vdec_ioctl_ops = {
	.vidioc_querycap = vcodec_querycap,

	.vidioc_enum_fmt_vid_out = vdec_enum_fmt_out,
	.vidioc_g_fmt_vid_out_mplane = vdec_g_fmt_out,
	.vidioc_try_fmt_vid_out_mplane = vdec_try_fmt_out,
	.vidioc_s_fmt_vid_out_mplane = vdec_s_fmt_out,

	.vidioc_enum_fmt_vid_cap = vdec_enum_fmt_cap,
	.vidioc_g_fmt_vid_cap_mplane = vdec_g_fmt_cap,
	.vidioc_try_fmt_vid_cap_mplane = vdec_try_fmt_cap,
	.vidioc_s_fmt_vid_cap_mplane = vdec_s_fmt_cap,

	.vidioc_enum_framesizes = vdec_enum_framesizes,
	.vidioc_g_selection = vdec_g_selection,

	/* No CREATE_BUFS, the firmware wants to know how many there are */
	.vidioc_reqbufs = v4l2_m2m_ioctl_reqbufs,
	.vidioc_querybuf = v4l2_m2m_ioctl_querybuf,
	.vidioc_prepare_buf = v4l2_m2m_ioctl_prepare_buf,
	.vidioc_qbuf = v4l2_m2m_ioctl_qbuf,
	.vidioc_dqbuf = v4l2_m2m_ioctl_dqbuf,
	.vidioc_expbuf = v4l2_m2m_ioctl_expbuf,
	.vidioc_streamon = v4l2_m2m_ioctl_streamon,
	.vidioc_streamoff = v4l2_m2m_ioctl_streamoff,

	.vidioc_try_decoder_cmd = v4l2_m2m_ioctl_try_decoder_cmd,
	.vidioc_decoder_cmd = vdec_decoder_cmd,

	.vidioc_subscribe_event = vdec_subscribe_event,
	.vidioc_unsubscribe_event = v4l2_event_unsubscribe,
};

static int vdec_init_ctrls(struct vdec_inst *inst)
{
	struct v4l2_ctrl_handler *hdl = &inst->base.ctrls;

	v4l2_ctrl_handler_init(hdl, 7);
	inst->min_bufs = v4l2_ctrl_new_std(hdl, NULL, V4L2_CID_MIN_BUFFERS_FOR_CAPTURE,
					   1, VDEC_MAX_FRAME_BUFS, 1, 1);
	/*
	 * For user space to know what works. GStreamer takes a decoder for
	 * every profile it lists and then fails if its V4L2 plugin does not
	 * know the MT2110 formats, as in 1.28. Without the profiles it decodes
	 * these streams in software.
	 */
	v4l2_ctrl_new_std_menu(hdl, NULL, V4L2_CID_MPEG_VIDEO_H264_PROFILE,
			       V4L2_MPEG_VIDEO_H264_PROFILE_HIGH,
			       ~(BIT(V4L2_MPEG_VIDEO_H264_PROFILE_BASELINE) |
				 BIT(V4L2_MPEG_VIDEO_H264_PROFILE_CONSTRAINED_BASELINE) |
				 BIT(V4L2_MPEG_VIDEO_H264_PROFILE_MAIN) |
				 BIT(V4L2_MPEG_VIDEO_H264_PROFILE_HIGH)),
			       V4L2_MPEG_VIDEO_H264_PROFILE_MAIN);
	v4l2_ctrl_new_std_menu(hdl, NULL, V4L2_CID_MPEG_VIDEO_H264_LEVEL,
			       V4L2_MPEG_VIDEO_H264_LEVEL_5_1, 0,
			       V4L2_MPEG_VIDEO_H264_LEVEL_4_1);
	v4l2_ctrl_new_std_menu(hdl, NULL, V4L2_CID_MPEG_VIDEO_HEVC_PROFILE,
			       ten_bit ? V4L2_MPEG_VIDEO_HEVC_PROFILE_MAIN_10 :
					 V4L2_MPEG_VIDEO_HEVC_PROFILE_MAIN_STILL_PICTURE, 0,
			       V4L2_MPEG_VIDEO_HEVC_PROFILE_MAIN);
	v4l2_ctrl_new_std_menu(hdl, NULL, V4L2_CID_MPEG_VIDEO_HEVC_LEVEL,
			       V4L2_MPEG_VIDEO_HEVC_LEVEL_5_1, 0,
			       V4L2_MPEG_VIDEO_HEVC_LEVEL_4_1);
	v4l2_ctrl_new_std_menu(hdl, NULL, V4L2_CID_MPEG_VIDEO_VP9_PROFILE,
			       ten_bit ? V4L2_MPEG_VIDEO_VP9_PROFILE_2 :
					 V4L2_MPEG_VIDEO_VP9_PROFILE_0,
			       BIT(V4L2_MPEG_VIDEO_VP9_PROFILE_1),
			       V4L2_MPEG_VIDEO_VP9_PROFILE_0);
	if (hdl->error)
		return hdl->error;

	inst->min_bufs->flags |= V4L2_CTRL_FLAG_READ_ONLY;
	return 0;
}

static int vdec_open(struct file *file)
{
	struct vdec_inst *inst;
	int ret;

	inst = kzalloc_obj(*inst);
	if (!inst)
		return -ENOMEM;

	mutex_init(&inst->lock);
	INIT_WORK(&inst->work, vdec_work);
	INIT_WORK(&inst->frame_work, vdec_frame_work);
	INIT_DELAYED_WORK(&inst->rate_work, vdec_rate_work);

	inst->src.pixelformat = V4L2_PIX_FMT_H264;
	inst->src.width = 1920;
	inst->src.height = 1080;
	inst->src.colorspace = V4L2_COLORSPACE_REC709;
	vdec_adjust_src(&inst->src);
	vdec_guess_dst(&inst->dst, &inst->src);
	inst->crop.width = inst->src.width;
	inst->crop.height = inst->src.height;

	ret = vdec_init_ctrls(inst);
	if (ret)
		goto err;
	ret = vcodec_inst_open(&inst->base, file, vdec_queue_init);
	if (ret)
		goto err;

	/* vdec_job_ready() decides instead */
	v4l2_m2m_set_src_buffered(vdec_m2m(inst), true);
	v4l2_m2m_set_dst_buffered(vdec_m2m(inst), true);
	vdec_m2m(inst)->ignore_cap_streaming = true;
	return 0;

err:
	v4l2_ctrl_handler_free(&inst->base.ctrls);
	kfree(inst);
	return ret;
}

static int vdec_release(struct file *file)
{
	struct vdec_inst *inst = vdec_file_inst(file);

	vcodec_inst_close(&inst->base, file);
	kfree(inst);
	return 0;
}

static const struct v4l2_file_operations vdec_fops = {
	.owner = THIS_MODULE,
	.open = vdec_open,
	.release = vdec_release,
	.poll = v4l2_m2m_fop_poll,
	.unlocked_ioctl = video_ioctl2,
	.mmap = v4l2_m2m_fop_mmap,
};

const struct vcodec_info vcodec_dec_info = {
	.name = "MediaTek VCP video decoder",
	.ipi = MTK_VCP_IPI_VDEC,
	.mem = MTK_VCP_MEM_VDEC,
	.prop = MTK_VCP_MEM_VDEC_PROP,
	.log = MTK_VCP_MEM_VDEC_LOG,
	.service = VCODEC_IPI_VDEC,
	.msg_base = VDEC_MSG_INIT,
	.vsi_size = sizeof(struct vdec_vsi),
	.resume = true,
	.fops = &vdec_fops,
	.ioctl_ops = &vdec_ioctl_ops,
	.m2m_ops = &vdec_m2m_ops,
	.codec = vdec_codec_id,
	.frames = vdec_frames,
	.crash = vdec_crash,
};
