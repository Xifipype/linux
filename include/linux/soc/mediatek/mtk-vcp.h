/* SPDX-License-Identifier: GPL-2.0-only */
/*
 * MediaTek video companion processor (VCP)
 *
 * The protocol follows drivers/misc/mediatek/vcp/rv in the kernel sources that
 * Nothing published for the CMF Phone 2 Pro,
 * Copyright (c) 2020-2021 MediaTek Inc.
 */
#ifndef __SOC_MEDIATEK_MTK_VCP_H
#define __SOC_MEDIATEK_MTK_VCP_H

#include <linux/types.h>

struct device;
struct mtk_vcp;

/* Size of the largest message of the codecs in 32 bit words */
#define MTK_VCP_MSG_WORDS	18

enum mtk_vcp_ipi {
	MTK_VCP_IPI_VDEC,
	MTK_VCP_IPI_VENC,
	MTK_VCP_IPI_CLIENTS,
	/* handled by the VCP driver itself */
	MTK_VCP_IPI_READY = MTK_VCP_IPI_CLIENTS,
	MTK_VCP_IPI_MMDVFS,
	MTK_VCP_IPI_NUM
};

/* Memory that the application processor and the VCP share */
enum mtk_vcp_mem {
	MTK_VCP_MEM_VDEC,
	MTK_VCP_MEM_VENC,
	MTK_VCP_MEM_VDEC_PROP,
	MTK_VCP_MEM_VENC_PROP,
	MTK_VCP_MEM_VDEC_LOG,
	MTK_VCP_MEM_VENC_LOG,
	MTK_VCP_MEM_MMDVFS,
	MTK_VCP_MEM_NUM
};

/**
 * struct mtk_vcp_client - one user of the VCP
 * @rx: a message of MTK_VCP_MSG_WORDS words arrived. Called from a thread, may
 *	sleep and answer the message, but not wait for another one.
 * @crash: the firmware died. Everything it knew is gone, no more messages will
 *	arrive until all users have called mtk_vcp_stop().
 * @priv: passed to both
 */
struct mtk_vcp_client {
	void (*rx)(void *priv, const void *msg);
	void (*crash)(void *priv);
	void *priv;
};

struct mtk_vcp *mtk_vcp_get(struct device *dev);
void mtk_vcp_set_client(struct mtk_vcp *vcp, enum mtk_vcp_ipi id,
			const struct mtk_vcp_client *client);
int mtk_vcp_start(struct mtk_vcp *vcp);
void mtk_vcp_stop(struct mtk_vcp *vcp);
void mtk_vcp_crash(struct mtk_vcp *vcp);
int mtk_vcp_send(struct mtk_vcp *vcp, enum mtk_vcp_ipi id, const void *msg,
		 size_t len);
struct device *mtk_vcp_dma_dev(struct mtk_vcp *vcp);
void *mtk_vcp_mem(struct mtk_vcp *vcp, enum mtk_vcp_mem id, dma_addr_t *dma,
		  size_t *size);

#endif
