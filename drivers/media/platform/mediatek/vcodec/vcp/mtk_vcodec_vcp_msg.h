/* SPDX-License-Identifier: GPL-2.0-only */
/*
 * Interface of the video codec firmware on the MediaTek VCP
 *
 * The messages are those of drivers/media/platform/mtk-vcodec/v*_ipi_msg.h in
 * the kernel sources that Nothing published for the CMF Phone 2 Pro,
 * Copyright (c) 2016 MediaTek Inc.
 */
#ifndef _MTK_VCODEC_VCP_MSG_H_
#define _MTK_VCODEC_VCP_MSG_H_

#include <linux/types.h>
#include <linux/videodev2.h>

/*
 * The firmware identifies buffers and instances of the driver by 64 bit
 * numbers ("cookies") that only have to be unique and not zero. It hands them
 * back unchanged.
 */

/* Services within one mailbox */
#define VCODEC_IPI_VDEC			1
#define VCODEC_IPI_VDEC_RESOURCE	2
#define VCODEC_IPI_VENC			3

/*
 * Message numbers: commands of the driver, and their acknowledgment by the
 * firmware 0x1000 further on. Then requests by the firmware, and again their
 * acknowledgment 0x1000 further on.
 */
#define VCODEC_MSG_ACK			0x1000

#define VDEC_MSG_INIT			0xa000
#define VDEC_MSG_START			0xa001
#define VDEC_MSG_DEINIT			0xa002
#define VDEC_MSG_RESET			0xa003
#define VDEC_MSG_SET_PARAM		0xa004
#define VDEC_MSG_FRAME_BUFFER		0xa006
#define VDEC_MSG_BACKUP			0xa007
#define VDEC_MSG_RESUME			0xa008

#define VDEC_MSG_PUT_FRAMES		0xc000
#define VDEC_MSG_LOCK_CORE		0xc001
#define VDEC_MSG_UNLOCK_CORE		0xc002
#define VDEC_MSG_LOCK_LAT		0xc003
#define VDEC_MSG_UNLOCK_LAT		0xc004
#define VDEC_MSG_MEM_ALLOC		0xc005
#define VDEC_MSG_MEM_FREE		0xc006
#define VDEC_MSG_WAIT_IRQ		0xc007
#define VDEC_MSG_CHECK_CODEC		0xc009
#define VDEC_MSG_CHECK_CODEC_ACK	0xd008	/* the exception */

#define VENC_MSG_INIT			0x1000
#define VENC_MSG_SET_PARAM		0x1001
#define VENC_MSG_ENCODE			0x1002
#define VENC_MSG_DEINIT			0x1003
#define VENC_MSG_BACKUP			0x1005
#define VENC_MSG_TRACE			0x2005
#define VENC_MSG_BACKUP_ACK		0x2006	/* the exception */

#define VENC_MSG_POWER_ON		0x3000
#define VENC_MSG_POWER_OFF		0x3001
#define VENC_MSG_PUT_BUFFER		0x3002
#define VENC_MSG_MEM_ALLOC		0x3003
#define VENC_MSG_MEM_FREE		0x3004
#define VENC_MSG_WAIT_IRQ		0x3005
#define VENC_MSG_CHECK_CODEC		0x3006
#define VENC_MSG_GET_BS_BUFFER		0x3007

/* Start of a command to an instance of the firmware */
struct vcodec_cmd {
	u32 msg_id;
	u32 inst_id;
	u64 fw_inst;
};

/* Start of all other messages, the codecs disagree about the order */
struct vdec_msg {
	u32 msg_id;
	u32 inst_id;
	s32 status;
	u32 reserved;
	u64 cookie;
};

struct venc_msg {
	u32 msg_id;
	u32 inst_id;
	u64 cookie;
	s32 status;
	u32 reserved;
};

enum vcodec_mem_type {
	VCODEC_MEM_SW		= 0,	/* the firmware works on it */
	VCODEC_MEM_HW		= 1,	/* the codec hardware works on it */
	VCODEC_MEM_HW_UBE	= 2,
	VCODEC_MEM_SHARED	= 6,	/* the shared area of the service */
};

struct vcodec_mem {
	u32 type;
	u32 len;
	u64 iova;
	u64 pa;
	u64 cookie;
};

struct vcodec_mem_msg {
	u8 head[24];
	struct vcodec_mem mem;
	u32 aux[2];
};

struct vcodec_init_ack {
	u8 head[24];
	u64 fw_inst;
};

struct vcodec_check_msg {
	u8 head[24];
	s32 codec;
	u32 no_frames;		/* PUT_FRAMES only as a wakeup */
};

#define VDEC_CODEC_H264			1
#define VDEC_CODEC_HEVC			2
#define VDEC_CODEC_VP9			5
#define VENC_CODEC_H264			13
#define VENC_CODEC_HEVC			14

/* What goes through the mailbox */
struct vcodec_ipi {
	u32 id;
	u32 len;
	union {
		u32 msg_id;
		struct vdec_msg dec;
		struct venc_msg enc;
		struct vcodec_mem_msg mem;
		struct vcodec_init_ack init;
		struct vcodec_check_msg check;
		u8 data[64];
	};
};

/* Length of the lists in shared memory */
#define VCODEC_LIST_LEN			64

/* Decoder commands */

struct vdec_start_cmd {
	struct vcodec_cmd cmd;
	u32 size;
	u32 length;
	u32 flags;
	u32 reserved[3];
};

enum vdec_reset_type {
	VDEC_FLUSH		= 0,
	VDEC_DRAIN		= 1,
};

/* also VDEC_MSG_DEINIT, VDEC_MSG_BACKUP and VDEC_MSG_RESUME */
struct vdec_reset_cmd {
	struct vcodec_cmd cmd;
	u32 type;
	u32 reserved;
};

#define VDEC_PARAM_NUM_FRAMES		10
#define VDEC_PARAM_DEC_PARAMS		22
#define VDEC_PARAM_MMDVFS		23
#define  VDEC_MMDVFS_START		0
#define  VDEC_MMDVFS_UPDATE		1
#define  VDEC_MMDVFS_SET		3
#define  VDEC_MMDVFS_END		4

struct vdec_param_cmd {
	struct vcodec_cmd cmd;
	u32 id;
	u32 reserved;
	u32 data[10];
};

struct vdec_frame_cmd {
	struct vcodec_cmd cmd;
	u32 id;
	u32 reserved;
	u64 cookie;
	u64 luma;
	u64 chroma;
	u64 general;
	s32 general_size;
	u32 index;
};

/* Decoder instance in shared memory */

struct vdec_bs_list {
	u64 cookie[VCODEC_LIST_LEN];
	u32 read;
	u32 write;
	u32 count;
	u32 reserved;
};

struct vdec_fb_entry {
	u64 cookie;
	u64 timestamp;
	u16 field;
	u16 type;
#define VDEC_FRAME_I			1
#define VDEC_FRAME_P			2
#define VDEC_FRAME_B			3
	u32 special;		/* shown: skip, unused: end of the stream */
};

struct vdec_fb_list {
	struct vdec_fb_entry entry[VCODEC_LIST_LEN];
	u32 read;
	u32 write;
	u32 count;
	u32 reserved;
};

struct vdec_params {
	u32 changed;
#define VDEC_CHANGED_FRAME_SIZE		BIT(1)
	u32 decode_mode;
	u32 width;
	u32 height;
	u32 max_width;
	u32 max_height;
	u32 max_mode;
	u64 crc_path;
	u64 golden_path;
	u32 wait_key_frame;
	u32 nal_size_length;
	u32 secure;
	u32 operating_rate;
	u32 error_mode;
	u32 num_queued_frames;
	s32 priority;
	s32 slice_count;
	u32 vpeek;
};

struct vdec_dec {
	u32 dpb_size;
	u32 result;
#define VDEC_NEW_FORMAT			BIT(0)
#define VDEC_NOT_SUPPORTED		BIT(2)
#define VDEC_NEED_HEADER		BIT(3)
#define VDEC_NEED_FRAME			BIT(4)
#define VDEC_NEW_CROP			BIT(5)
#define VDEC_NEW_COLOR			BIT(7)
	u64 bs_dma;
	u64 bs_fd;
	u64 fb_dma[8];
	u64 fb_fd[8];
	u64 bs_cookie;
	u64 fb_cookie;
	u32 num_planes;
	u32 fb_index;
	u32 error_map;
	u64 timestamp;
	u32 num_queued_frames;
};

struct vdec_pic {
	u32 width;
	u32 height;
	u32 buf_width;
	u32 buf_height;
	u32 plane_size[8];
	u32 bit_depth;
	u32 layout;
	u32 fourcc;
	u32 field;
};

struct vcodec_color {
	u32 primaries;
	u32 transfer;
	u32 matrix;
	u32 display_primaries_x[3];
	u32 display_primaries_y[3];
	u32 white_point_x;
	u32 white_point_y;
	u32 max_luminance;
	u32 min_luminance;
	u32 max_content_light;
	u32 max_pic_light;
	u32 is_hdr;
	u32 full_range;
	u32 reserved;
};

struct vcodec_format {
	u32 fourcc;
	u32 type;
	u32 num_planes;
	u32 reserved;
};

struct vcodec_frame_size {
	u32 fourcc;
	u32 profile;
	u32 level;
	u32 reserved;
	struct v4l2_frmsize_stepwise size;
};

struct vdec_vsi {
	struct vdec_bs_list bs_free;
	struct vdec_fb_list fb_free;
	struct vdec_fb_list fb_show;
	struct vdec_params params;
	struct vdec_dec dec;
	struct vdec_pic pic;
	struct vcodec_color color;
	struct v4l2_rect crop;
	struct v4l2_fract time_per_frame;
	struct vcodec_format formats[128];
	struct vcodec_frame_size sizes[128];
	u32 aspect_ratio;
	u32 fix_buffers;
	u32 fix_buffers_secure;
	u32 interlacing;
	u32 codec_type;
	u8 input_driven;
#define VDEC_INPUT_PAIR			0	/* START comes with a frame */
#define VDEC_INPUT_PUT_FRAME		2	/* frames go ahead */
	u8 output_async;	/* PUT_FRAMES announces frames, not START */
	u8 low_power;
	u8 in_group;
	u8 cpu_hint;
	s8 crc_path[256];
	s8 golden_path[256];
	u64 general_dma;
	s32 general_fd;
	u32 general_size;
	u64 meta_dma;
	s32 meta_fd;
	u32 meta_size;
	u32 blocked;		/* no frames, please */
	u32 field_seq;
	u8 hdr10plus[128];
	u32 hdr10plus_size;
	u32 hdr10[10];
	u8 hdr10_valid;
	u8 trick_mode;
	u8 flush_type;
	u32 inst_id;
	s32 op_rate;
	s32 op_rate_adaptive;
	s32 priority;
	u32 codec;
	s32 target_freq;
	u32 is_active;
	u64 vp_mode_buf[2];
};

/* Encoder commands */

#define VENC_PARAM_ALL			0
#define VENC_PARAM_FORCE_INTRA		1
#define VENC_PARAM_BITRATE		2
#define VENC_PARAM_FRAMERATE		3
#define VENC_PARAM_PREPEND_HEADER	7

struct venc_param_cmd {
	struct vcodec_cmd cmd;
	u32 id;
	u32 num;
	u32 data[8];
	u32 reserved;
};

struct venc_encode_cmd {
	struct vcodec_cmd cmd;
	u32 input_size[3];
	u32 bs_size;
	u32 data_offset[3];
	u8 num_planes;
	u8 mode;
#define VENC_MODE_HEADER		2
#define VENC_MODE_FRAME			3
#define VENC_MODE_FINAL			4
	u16 reserved1;
	u32 reserved2;
};

struct venc_encode_ack {
	struct venc_msg head;
	u32 state;
	u32 is_key;
	u32 bs_size;
};

struct venc_get_bs_msg {
	struct venc_msg head;
	u64 dma;
	u32 size;
	s16 fd;
};

/* Encoder instance in shared memory */

struct venc_config {
	u32 input_format;
#define VENC_INPUT_I420			3
#define VENC_INPUT_NV12			6
#define VENC_INPUT_NV21			7
	u32 bitrate;
	u32 width;
	u32 height;
	u32 buf_width;
	u32 buf_height;
	u32 gop_size;
	u32 intra_period;
	u32 framerate;
	u32 profile;
	u32 level;
	u32 wfd;
	u32 low_latency_wfd;
	u32 operating_rate;
	u32 scenario;
	u32 prepend_header;
	u32 bitrate_mode;
	u32 roi_rc_qp;
	u32 roi_on;
	u32 heif_grid_size;
	u32 resolution_change;
	u32 max_width;
	u32 max_height;
	u32 num_b_frames;
	u32 slb_ready;
	u32 slb_cpu_performance;
	u32 i_qp;
	u32 p_qp;
	u32 b_qp;
	u32 secure;
	u32 tsvc;
	u32 max_qp;
	u32 min_qp;
	u32 i_p_qp_delta;
	u32 qp_control_mode;
	u32 frame_level_qp;
	u32 high_quality;
	u32 dummy_nal;
	u32 slb_addr;
	u32 wpp_mode;
	u32 low_latency;
	u32 slice_count;
	u32 hier_ref_layer;
	u32 hier_ref_type;
	u32 temporal_p_layers;
	u32 temporal_b_layers;
	u32 max_ltr_frames;
	u32 slice_header_spacing;
	u32 sysram_enable;
	u32 inst_id;
	s32 priority;
	u32 codec;
	s32 target_freq;
	u32 target_bw_factor;
	u8 cpu_hint;
	u32 reserved;
	struct vcodec_color color;
	u32 multi_ref[8];
	u32 vui[4];
	s32 qpvbr[3];
	s32 cb_qp_offset;
	s32 cr_qp_offset;
	s32 mbrc_speed;
	s32 ltr_q[3];
	s32 visual_quality[2];
	s32 init_qp[4];
	s32 frame_qp_range[3];
};

struct venc_done_list {
	u64 bs_cookie[VCODEC_LIST_LEN];
	u64 fb_cookie[VCODEC_LIST_LEN];
	u32 bs_size[VCODEC_LIST_LEN];
	u32 is_key[VCODEC_LIST_LEN];
	u32 read;
	u32 write;
	u32 count;
	u32 reserved;
	u32 is_last_slice[VCODEC_LIST_LEN];
	u32 flags[VCODEC_LIST_LEN];
};

struct venc_enc {
	u64 bs_dma;
	u64 bs_fd;
	u64 fb_dma[8];
	u64 fb_fd[8];
	u64 bs_cookie;
	u64 fb_cookie;
	u32 num_planes;
	u32 index;
	u64 timestamp;
	u64 input_dma[3];
	u64 bs_addr;
	u32 qp_map;
	u32 reserved;
};

struct venc_vsi {
	struct venc_config config;
	u32 plane_size[8];
	struct venc_done_list done;
	struct venc_enc enc;
	u32 sync_mode;		/* ENCODE announces frames, not PUT_BUFFER */
	u32 meta_size;
	u64 meta_addr;
	u32 meta_offset;
	u32 qp_map_size;
	u64 qp_map_addr;
	u64 dyn_params_addr;
	u32 dyn_params_size;
	u64 general_dma;
	s32 general_fd;
	u32 general_size;
	u64 frame_addr;
	u32 reserved;
};

#endif
