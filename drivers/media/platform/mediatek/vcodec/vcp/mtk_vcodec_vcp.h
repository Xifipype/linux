/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef _MTK_VCODEC_VCP_H_
#define _MTK_VCODEC_VCP_H_

#include <linux/completion.h>
#include <linux/list.h>
#include <linux/mutex.h>
#include <linux/soc/mediatek/mtk-vcp.h>
#include <linux/xarray.h>
#include <media/v4l2-ctrls.h>
#include <media/v4l2-device.h>
#include <media/v4l2-fh.h>
#include <media/v4l2-mem2mem.h>

#include "mtk_vcodec_vcp_msg.h"

/* The firmware needs so long for the first frame, else for everything */
#define VCODEC_FIRST_TIMEOUT_MS		60000
#define VCODEC_TIMEOUT_MS		5000

struct clk;
struct vcodec_inst;

/* Commands for frames may overtake the others, which are done one by one */
enum vcodec_channel {
	VCODEC_CHAN_MAIN,
	VCODEC_CHAN_FRAME,
	VCODEC_CHAN_NUM
};

struct vcodec_info {
	const char *name;
	enum mtk_vcp_ipi ipi;
	enum mtk_vcp_mem mem;
	enum mtk_vcp_mem prop;
	enum mtk_vcp_mem log;
	u32 service;
	u32 msg_base;
	size_t vsi_size;
	bool resume;		/* RESUME undoes BACKUP */

	const struct v4l2_file_operations *fops;
	const struct v4l2_ioctl_ops *ioctl_ops;
	const struct v4l2_m2m_ops *m2m_ops;

	/* The firmware wants to know or to do something */
	int (*codec)(struct vcodec_inst *inst);
	void (*frames)(struct vcodec_inst *inst);
	void (*crash)(struct vcodec_inst *inst);
};

struct vcodec_dev {
	struct device *dev;
	const struct vcodec_info *info;
	struct mtk_vcp *vcp;
	struct clk *clk;
	struct v4l2_device v4l2_dev;
	struct video_device *vdev;
	struct v4l2_m2m_dev *m2m_dev;
	struct workqueue_struct *wq;
	struct mutex lock;		/* ioctls that do not touch the queues */

	struct xarray insts;		/* that the firmware knows */
	struct mutex insts_lock;	/* against messages about them */
	unsigned int num_powered;	/* requests of the firmware */
	unsigned long load;		/* of all instances, in Hz */
	bool scale;			/* the clock follows the load */

	struct {
		struct mutex lock;	/* one command at a time */
		struct completion done;
		u32 ack;
		s32 status;
	} chan[VCODEC_CHAN_NUM];
};

/* An open file */
struct vcodec_inst {
	struct v4l2_fh fh;
	struct vcodec_dev *vdev;
	struct v4l2_ctrl_handler ctrls;
	/*
	 * For the buffer queues. Not shared, because the firmware may wait for
	 * a buffer of one instance while another one is stopped.
	 */
	struct mutex queue_lock;
	u32 sequence[2];		/* of the next capture, output buffer */

	u32 id;				/* also its cookie, 0: no firmware */
	u64 fw_inst;
	void *vsi;
	struct list_head mems;
	unsigned long load;
	bool dead;			/* the firmware forgot about it */
};

static inline struct vcodec_inst *vcodec_file_inst(struct file *file)
{
	return container_of(file_to_v4l2_fh(file), struct vcodec_inst, fh);
}

int vcodec_inst_open(struct vcodec_inst *inst, struct file *file,
		     int (*queue_init)(void *priv, struct vb2_queue *src_vq,
				       struct vb2_queue *dst_vq));
void vcodec_inst_close(struct vcodec_inst *inst, struct file *file);
int vcodec_inst_start(struct vcodec_inst *inst);
void vcodec_inst_stop(struct vcodec_inst *inst);
void vcodec_inst_set_load(struct vcodec_inst *inst, unsigned long hz);
int vcodec_cmd(struct vcodec_inst *inst, struct vcodec_cmd *cmd, size_t len,
	       u32 msg_id, unsigned int timeout_ms);

int vcodec_list_pop(u32 *read, u32 *count);
struct vb2_v4l2_buffer *vcodec_find_buf(struct vb2_queue *q, u64 cookie);
void vcodec_buf_done(struct vcodec_inst *inst, struct vb2_v4l2_buffer *vbuf,
		     enum vb2_buffer_state state);

int vcodec_querycap(struct file *file, void *priv, struct v4l2_capability *cap);

extern const struct vcodec_info vcodec_dec_info;
extern const struct vcodec_info vcodec_enc_info;

#endif
