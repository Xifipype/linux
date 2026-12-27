/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef __SOC_MEDIATEK_MTK_MDDP_H
#define __SOC_MEDIATEK_MTK_MDDP_H

#include <linux/if.h>
#include <linux/if_ether.h>
#include <linux/skbuff.h>
#include <linux/types.h>

/* CCCI channels between the application processor and the modem's packet manager */
#define MTK_MDDP_CCCI_RX		200
#define MTK_MDDP_CCCI_TX		201

#define MTK_MDDP_TXD_WORDS		8

/* The modem side, provided by the CCCI driver */
struct mtk_mddp_modem {
	int (*send)(void *priv, const void *data, u32 len);
	void __iomem *smem;
	u32 smem_size;
	void *priv;
};

/* Called from a work, they must not wait for the WiFi driver to stop */
struct mtk_mddp_wifi_ops {
	/* The modem is gone without giving the WiFi hardware back */
	void (*modem_gone)(void *priv);
	/* Restart the WiFi hardware, on an error or for a changed setting */
	void (*restart)(void *priv);
};

/* An access point the station is connected to */
struct mtk_mddp_sta {
	u8 wlan_idx;
	u8 bss_idx;
	u8 wmm_set;
	u8 addr[ETH_ALEN];
	u8 local_addr[ETH_ALEN];
	char ifname[IFNAMSIZ];
	/* TX descriptor the modem puts in front of its frames */
	__le32 txd[MTK_MDDP_TXD_WORDS];
};

#if IS_REACHABLE(CONFIG_MTK_MDDP)
int mtk_mddp_modem_register(const struct mtk_mddp_modem *modem);
void mtk_mddp_modem_unregister(void);
void mtk_mddp_modem_ready(bool ready);
void mtk_mddp_modem_rx(struct sk_buff *skb);

int mtk_mddp_wifi_register(const struct mtk_mddp_wifi_ops *ops, void *priv);
void mtk_mddp_wifi_unregister(void);
bool mtk_mddp_wifi_starting(void);
void mtk_mddp_wifi_started(void);
void mtk_mddp_wifi_stopping(void);
void mtk_mddp_wifi_stopped(void);
void mtk_mddp_wifi_sta_add(const struct mtk_mddp_sta *sta);
void mtk_mddp_wifi_sta_remove(u8 wlan_idx);
#else
static inline int mtk_mddp_modem_register(const struct mtk_mddp_modem *modem)
{
	return 0;
}

static inline void mtk_mddp_modem_unregister(void) { }
static inline void mtk_mddp_modem_ready(bool ready) { }

static inline void mtk_mddp_modem_rx(struct sk_buff *skb)
{
	kfree_skb(skb);
}

static inline int mtk_mddp_wifi_register(const struct mtk_mddp_wifi_ops *ops, void *priv)
{
	return 0;
}

static inline void mtk_mddp_wifi_unregister(void) { }

static inline bool mtk_mddp_wifi_starting(void)
{
	return false;
}

static inline void mtk_mddp_wifi_started(void) { }
static inline void mtk_mddp_wifi_stopping(void) { }
static inline void mtk_mddp_wifi_stopped(void) { }
static inline void mtk_mddp_wifi_sta_add(const struct mtk_mddp_sta *sta) { }
static inline void mtk_mddp_wifi_sta_remove(u8 wlan_idx) { }
#endif

#endif /* __SOC_MEDIATEK_MTK_MDDP_H */
