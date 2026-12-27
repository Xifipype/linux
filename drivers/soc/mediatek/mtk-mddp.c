// SPDX-License-Identifier: GPL-2.0-only
/*
 * MediaTek modem access to the WiFi hardware (MDDP)
 *
 * For WiFi calling the modem of SoCs like the MT6878 keeps the tunnel to the
 * operator itself and exchanges its packets directly with the WiFi hardware,
 * through DMA rings of its own. It only has to know when the WiFi firmware
 * runs, and which TX descriptor its frames need. This driver passes that on
 * from the WiFi driver to the modem's packet manager (WFPM), as messages on a
 * CCCI channel, and with status words in a memory area both sides share.
 *
 * The protocol follows the MediaTek downstream mddp and gen4m drivers.
 *
 * The modem gets nothing to do with the WiFi hardware unless the module
 * parameter "enable" is set.
 */

#include <linux/bits.h>
#include <linux/cleanup.h>
#include <linux/delay.h>
#include <linux/etherdevice.h>
#include <linux/io.h>
#include <linux/iopoll.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/skbuff.h>
#include <linux/soc/mediatek/mtk-mddp.h>
#include <linux/spinlock.h>
#include <linux/unaligned.h>
#include <linux/workqueue.h>

/* Destinations in the modem */
#define MDDP_USER_WFPM			1
#define MDDP_USER_MDFPM			3

#define MDDP_MSG_DRV_NOTIFY		15
#define MDDP_MSG_MD_NOTIFY		16
#define MDDP_MSG_RESET_IND		17
#define MDDP_MSG_SMEM_LAYOUT		38
#define MDDP_MSG_CHECK_FEATURE_REQ	41
#define MDDP_MSG_CHECK_FEATURE_RSP	42

struct mddp_msg {
	__le32 user;
	__le32 id;
	__le32 len;
	u8 data[];
} __packed;

/* The modem's packet manager is not ready right after it says so */
#define MDDP_RESET_READY_MS		100
#define MDDP_WIFI_TIMEOUT_US		1000000

/* Areas in the shared memory */
#define MDDP_SMEM_RO			1	/* as seen from this side */
#define MDDP_SMEM_WO			2
#define MDDP_SMEM_RW			4
#define MDDP_SMEM_SYS_STAT		4

static const struct {
	u16 attr;
	u32 size;
} mddp_smem[] = {
	{ MDDP_SMEM_WO, 0 },		/* RX reorder state, unused */
	{ MDDP_SMEM_RO, 0 },
	{ MDDP_SMEM_RO, 48 },		/* traffic counters */
	{ MDDP_SMEM_RO, 720 },
	{ MDDP_SMEM_RW, 48 },		/* status words */
	{ MDDP_SMEM_RO, 0 },
	{ MDDP_SMEM_RO, 0 },
	{ MDDP_SMEM_RO, 39176 },	/* link layer statistics */
};

struct mddp_smem_layout {
	u8 mode;
	u8 version;
	__le16 num;
	struct {
		u8 id;
		u8 pad;
		__le16 attr;
		__le32 offset;
		__le32 size;
	} __packed area[ARRAY_SIZE(mddp_smem)];
} __packed;

#define MDDP_VERSION			2

/* Status words */
#define MDDP_STAT_MD			0x08
#define MDDP_STAT_MD_OFF		BIT(9)
#define MDDP_STAT_MD_ON			BIT(10)
#define MDDP_STAT_AP			0x18
#define MDDP_STAT_AP_WIFI_ON		BIT(11)

struct mddp_feature_req {
	__le16 major;
	__le16 minor;
	__le32 wifi_feature;
} __packed;

/* Either the old bit mask, or the features of each type it knows */
#define MDDP_FEATURE_WIFI		BIT(1)

struct mddp_feature_rsp {
	__le16 major;
	__le16 minor;
	__le32 num;
	struct {
		__le32 type;
#define MDDP_FEATURE_TYPE_WFC		1
		__le32 mask;
	} __packed feature[];
} __packed;

#define MDDP_INFO_WIFI_ONOFF		2
#define MDDP_INFO_TXD			3

enum mddp_wifi_status {
	MDDP_WIFI_ON_START = 0,
	MDDP_WIFI_OFF_START = 2,
	MDDP_WIFI_OFF_END = 3,
	MDDP_WIFI_ON_END = 4,		/* knows the QoS queues */
};

struct mddp_drv_info {
	u8 version;
	u8 len;
	u8 num;
	u8 id;
	u8 info_len;
	u8 info[];
} __packed;

#define MDDP_TXD_VERSION		1
#define MDDP_STA_MODE_AP		0x41

struct mddp_txd_info {
	u8 version;
	u8 wlan_idx;
	u8 sta_idx;
	char ifname[8];
	u8 sta_mode;
	u8 bss_idx;
	u8 wmm_set;
	u8 addr[ETH_ALEN];
	u8 local_addr[ETH_ALEN];
	u8 txd_len;			/* 0: the station is gone */
	__le32 txd[MTK_MDDP_TXD_WORDS];
} __packed;

/* What the modem says about the WiFi hardware */
struct mddp_md_info {
	u8 version;
	u8 type;
#define MDDP_MD_INFO_EXCEPTION		2
#define MDDP_MD_INFO_EVENT		4
	u8 len;
	u8 pad;
	__le32 reason;
#define MDDP_MD_EVENT_LAST_ERROR	6	/* the others are about PCIe */
} __packed;

/* Give up on the modem after this many WiFi restarts it asked for */
#define MDDP_MAX_ERRORS			3

#define MDDP_MAX_STA			33

enum mddp_wifi {
	MDDP_WIFI_OFF,
	MDDP_WIFI_STARTING,
	MDDP_WIFI_ON,
	MDDP_WIFI_STOPPING,
};

struct mddp_sta_entry {
	struct mtk_mddp_sta sta;
	bool valid;
	bool dirty;
	bool told;
};

struct mddp {
	/* registrations, and the exchange with the modem */
	struct mutex lock;
	const struct mtk_mddp_modem *modem;
	const struct mtk_mddp_wifi_ops *ops;
	void *ops_priv;
	bool running;			/* the modem knows the memory layout */
	bool feature;			/* it can use the WiFi hardware */
	enum mddp_wifi told;		/* the WiFi state it knows */
	u32 sys_stat;
	int errors;

	/* the state to tell the modem */
	spinlock_t state_lock;
	bool modem_ready;
	bool modem_reset;
	bool active;
	enum mddp_wifi wifi;
	struct mddp_sta_entry sta[MDDP_MAX_STA];

	struct sk_buff_head rx;
	struct workqueue_struct *wq;
	struct work_struct work;
};

static void mddp_work(struct work_struct *work);

static struct mddp mddp = {
	.lock = __MUTEX_INITIALIZER(mddp.lock),
	.state_lock = __SPIN_LOCK_UNLOCKED(mddp.state_lock),
	.work = __WORK_INITIALIZER(mddp.work, mddp_work),
};

static bool enable;

static int mddp_enable_set(const char *val, const struct kernel_param *kp)
{
	bool old = enable;
	int ret = param_set_bool(val, kp);

	if (ret || !mddp.wq)
		return ret;

	guard(mutex)(&mddp.lock);
	mddp.errors = 0;
	if (enable != old && mddp.ops)
		mddp.ops->restart(mddp.ops_priv);

	return 0;
}

static const struct kernel_param_ops mddp_enable_ops = {
	.flags = KERNEL_PARAM_OPS_FL_NOARG,
	.set = mddp_enable_set,
	.get = param_get_bool,
};
module_param_cb(enable, &mddp_enable_ops, &enable, 0644);
MODULE_PARM_DESC(enable, "Let the modem use the WiFi hardware for WiFi calling (default: N)");

static int mddp_send(u32 user, u32 id, const void *data, u32 len)
{
	struct mddp_msg *msg __free(kfree) = kzalloc(struct_size(msg, data, len), GFP_KERNEL);
	int ret;

	if (!msg)
		return -ENOMEM;

	msg->user = cpu_to_le32(user);
	msg->id = cpu_to_le32(id);
	msg->len = cpu_to_le32(len);
	memcpy(msg->data, data, len);
	ret = mddp.modem->send(mddp.modem->priv, msg, struct_size(msg, data, len));
	if (ret)
		pr_warn("mtk-mddp: message %u not sent: %d\n", id, ret);

	return ret;
}

static int mddp_send_info(u8 id, const void *info, u8 len)
{
	struct mddp_drv_info *msg __free(kfree) = kzalloc(struct_size(msg, info, len), GFP_KERNEL);

	if (!msg)
		return -ENOMEM;

	msg->len = 2 + len;
	msg->num = 1;
	msg->id = id;
	msg->info_len = len;
	memcpy(msg->info, info, len);

	return mddp_send(MDDP_USER_WFPM, MDDP_MSG_DRV_NOTIFY, msg, struct_size(msg, info, len));
}

static int mddp_send_status(enum mddp_wifi_status status)
{
	u8 val = status;

	return mddp_send_info(MDDP_INFO_WIFI_ONOFF, &val, sizeof(val));
}

static void mddp_send_sta(const struct mtk_mddp_sta *sta, bool add)
{
	struct mddp_txd_info info = {
		.version = MDDP_TXD_VERSION,
		.wlan_idx = sta->wlan_idx,
		.sta_idx = sta->wlan_idx,
		.sta_mode = MDDP_STA_MODE_AP,
		.bss_idx = sta->bss_idx,
		.wmm_set = sta->wmm_set % 2,
	};

	memcpy(info.ifname, sta->ifname, sizeof(info.ifname));
	ether_addr_copy(info.addr, sta->addr);
	ether_addr_copy(info.local_addr, sta->local_addr);
	if (add) {
		info.txd_len = sizeof(info.txd);
		memcpy(info.txd, sta->txd, sizeof(info.txd));
	}
	mddp_send_info(MDDP_INFO_TXD, &info, sizeof(info));
}

static void __iomem *mddp_stat(u32 ofs)
{
	return mddp.modem->smem + mddp.sys_stat + ofs;
}

static void mddp_send_layout(void)
{
	struct mddp_smem_layout msg = {
		.version = MDDP_VERSION,
		.num = cpu_to_le16(ARRAY_SIZE(mddp_smem)),
	};
	u32 offset = 0;
	int i;

	for (i = 0; i < ARRAY_SIZE(mddp_smem); i++) {
		msg.area[i].id = i;
		msg.area[i].attr = cpu_to_le16(mddp_smem[i].attr);
		msg.area[i].offset = cpu_to_le32(offset);
		msg.area[i].size = cpu_to_le32(mddp_smem[i].size);
		if (i == MDDP_SMEM_SYS_STAT)
			mddp.sys_stat = offset;
		offset += mddp_smem[i].size;
	}
	mddp_send(MDDP_USER_WFPM, MDDP_MSG_SMEM_LAYOUT, &msg, sizeof(msg));
}

static void mddp_handle_feature(const u8 *data, u32 len)
{
	const struct mddp_feature_rsp *rsp = (const void *)data;
	u32 i, num, mask = 0;

	if (len == sizeof(__le32)) {
		mask = get_unaligned_le32(data);
	} else if (len >= sizeof(*rsp)) {
		num = le32_to_cpu(rsp->num);
		if (num > (len - sizeof(*rsp)) / sizeof(rsp->feature[0]))
			return;
		for (i = 0; i < num; i++)
			if (le32_to_cpu(rsp->feature[i].type) <= MDDP_FEATURE_TYPE_WFC)
				mask = MDDP_FEATURE_WIFI;
	}
	mddp.feature = mask & MDDP_FEATURE_WIFI;
	pr_info("mtk-mddp: the modem %s use the WiFi hardware\n",
		mddp.feature ? "can" : "cannot");
}

static void mddp_handle_md_info(const u8 *data, u32 len)
{
	const struct mddp_md_info *info = (const void *)data;
	u32 reason = 0;

	if (len < offsetof(struct mddp_md_info, pad))
		return;
	if (info->type != MDDP_MD_INFO_EXCEPTION && info->type != MDDP_MD_INFO_EVENT)
		return;
	if (len >= sizeof(*info))
		reason = le32_to_cpu(info->reason);
	if (info->type == MDDP_MD_INFO_EVENT && (!reason || reason > MDDP_MD_EVENT_LAST_ERROR))
		return;

	pr_err("mtk-mddp: the modem has a problem with the WiFi hardware: %u/%u\n",
	       info->type, reason);
	if (!mddp.ops || mddp.told == MDDP_WIFI_OFF)
		return;
	if (++mddp.errors == MDDP_MAX_ERRORS)
		pr_err("mtk-mddp: giving up, WiFi calling is off\n");
	if (mddp.errors <= MDDP_MAX_ERRORS)
		mddp.ops->restart(mddp.ops_priv);
}

static void mddp_handle_msg(const struct sk_buff *skb)
{
	const struct mddp_msg *msg = (const void *)skb->data;
	u32 len;

	if (skb->len < sizeof(*msg))
		return;
	len = le32_to_cpu(msg->len);
	if (len > skb->len - sizeof(*msg))
		return;

	switch (le32_to_cpu(msg->id)) {
	case MDDP_MSG_RESET_IND:
		scoped_guard(spinlock_irqsave, &mddp.state_lock)
			mddp.modem_reset = true;
		mddp.running = false;
		mddp.told = MDDP_WIFI_OFF;
		break;
	case MDDP_MSG_CHECK_FEATURE_RSP:
		mddp_handle_feature(msg->data, len);
		break;
	case MDDP_MSG_MD_NOTIFY:
		mddp_handle_md_info(msg->data, len);
		break;
	}
}

/* Bring the modem's knowledge about one station up to date */
static void mddp_update_sta(struct mddp_sta_entry *entry, bool renew)
{
	struct mtk_mddp_sta sta;
	bool add, remove;

	scoped_guard(spinlock_irqsave, &mddp.state_lock) {
		if (renew) {
			entry->told = false;
			entry->dirty = true;
		}
		add = entry->dirty && entry->valid;
		remove = entry->dirty && !entry->valid && entry->told;
		entry->dirty = false;
		entry->told = entry->valid;
		sta = entry->sta;
	}
	if (add || remove)
		mddp_send_sta(&sta, add);
}

static void mddp_update(void)
{
	bool ready, reset, active, renew = false;
	enum mddp_wifi wifi;
	u32 val;
	int i;

	scoped_guard(spinlock_irqsave, &mddp.state_lock) {
		ready = mddp.modem_ready && mddp.modem;
		active = mddp.active;
		wifi = mddp.wifi;
		reset = mddp.modem_reset;
		if (ready && active)
			mddp.modem_reset = false;
	}

	if (!ready) {
		mddp.running = false;
		mddp.feature = false;
		if (mddp.told != MDDP_WIFI_OFF && mddp.ops)
			mddp.ops->modem_gone(mddp.ops_priv);
		mddp.told = MDDP_WIFI_OFF;
		return;
	}

	if (active && reset) {
		struct mddp_feature_req req = { .major = cpu_to_le16(13) };

		msleep(MDDP_RESET_READY_MS);
		mddp_send_layout();
		mddp.running = true;
		mddp_send(MDDP_USER_MDFPM, MDDP_MSG_CHECK_FEATURE_REQ, &req, sizeof(req));
	}
	if (!mddp.running || !mddp.feature)
		return;

	if (mddp.told == MDDP_WIFI_OFF &&
	    (wifi == MDDP_WIFI_STARTING || wifi == MDDP_WIFI_ON)) {
		mddp_send_status(MDDP_WIFI_ON_START);
		mddp.told = MDDP_WIFI_STARTING;
	}
	if (mddp.told == MDDP_WIFI_STARTING && wifi == MDDP_WIFI_ON) {
		writel(readl(mddp_stat(MDDP_STAT_AP)) | MDDP_STAT_AP_WIFI_ON,
		       mddp_stat(MDDP_STAT_AP));
		mddp_send_status(MDDP_WIFI_ON_END);
		mddp.told = MDDP_WIFI_ON;
		if (readl_poll_timeout(mddp_stat(MDDP_STAT_MD), val, val & MDDP_STAT_MD_ON,
				       1000, MDDP_WIFI_TIMEOUT_US))
			pr_warn("mtk-mddp: the modem did not start its WiFi part\n");
		else
			pr_info("mtk-mddp: the modem uses the WiFi hardware\n");
		renew = true;
	}
	if (mddp.told == MDDP_WIFI_ON)
		for (i = 0; i < ARRAY_SIZE(mddp.sta); i++)
			mddp_update_sta(&mddp.sta[i], renew);

	if ((mddp.told == MDDP_WIFI_STARTING || mddp.told == MDDP_WIFI_ON) &&
	    (wifi == MDDP_WIFI_STOPPING || wifi == MDDP_WIFI_OFF)) {
		mddp_send_status(MDDP_WIFI_OFF_START);
		mddp.told = MDDP_WIFI_STOPPING;
		/*
		 * The modem must have left the WiFi hardware before it loses
		 * its power, or the bus hangs.
		 */
		if (readl_poll_timeout(mddp_stat(MDDP_STAT_MD), val,
				       !(val & (MDDP_STAT_MD_OFF | MDDP_STAT_MD_ON)),
				       1000, MDDP_WIFI_TIMEOUT_US))
			pr_err("mtk-mddp: the modem did not stop its WiFi part\n");
	}
	if (mddp.told == MDDP_WIFI_STOPPING && wifi == MDDP_WIFI_OFF) {
		writel(readl(mddp_stat(MDDP_STAT_AP)) & ~MDDP_STAT_AP_WIFI_ON,
		       mddp_stat(MDDP_STAT_AP));
		mddp_send_status(MDDP_WIFI_OFF_END);
		mddp.told = MDDP_WIFI_OFF;
	}
}

static void mddp_work(struct work_struct *work)
{
	struct sk_buff *skb;

	guard(mutex)(&mddp.lock);
	while ((skb = skb_dequeue(&mddp.rx))) {
		if (mddp.modem)
			mddp_handle_msg(skb);
		kfree_skb(skb);
	}
	mddp_update();
}

/* Modem side */

int mtk_mddp_modem_register(const struct mtk_mddp_modem *modem)
{
	u32 size = 0;
	int i;

	for (i = 0; i < ARRAY_SIZE(mddp_smem); i++)
		size += mddp_smem[i].size;
	if (!modem->smem || modem->smem_size < size)
		return -EINVAL;

	guard(mutex)(&mddp.lock);
	if (mddp.modem)
		return -EBUSY;
	mddp.modem = modem;

	return 0;
}
EXPORT_SYMBOL_GPL(mtk_mddp_modem_register);

void mtk_mddp_modem_unregister(void)
{
	mtk_mddp_modem_ready(false);
	flush_work(&mddp.work);
	guard(mutex)(&mddp.lock);
	mddp.modem = NULL;
}
EXPORT_SYMBOL_GPL(mtk_mddp_modem_unregister);

void mtk_mddp_modem_ready(bool ready)
{
	if (!ready)
		skb_queue_purge(&mddp.rx);
	scoped_guard(spinlock_irqsave, &mddp.state_lock) {
		mddp.modem_ready = ready;
		if (!ready)
			mddp.modem_reset = false;
	}
	queue_work(mddp.wq, &mddp.work);
}
EXPORT_SYMBOL_GPL(mtk_mddp_modem_ready);

/* A message without the CCCI header, this takes the skb */
void mtk_mddp_modem_rx(struct sk_buff *skb)
{
	skb_queue_tail(&mddp.rx, skb);
	queue_work(mddp.wq, &mddp.work);
}
EXPORT_SYMBOL_GPL(mtk_mddp_modem_rx);

/* WiFi side */

int mtk_mddp_wifi_register(const struct mtk_mddp_wifi_ops *ops, void *priv)
{
	guard(mutex)(&mddp.lock);
	if (mddp.ops)
		return -EBUSY;
	mddp.ops_priv = priv;
	mddp.ops = ops;

	return 0;
}
EXPORT_SYMBOL_GPL(mtk_mddp_wifi_register);

void mtk_mddp_wifi_unregister(void)
{
	guard(mutex)(&mddp.lock);
	mddp.ops = NULL;
}
EXPORT_SYMBOL_GPL(mtk_mddp_wifi_unregister);

static void mddp_wifi_set(enum mddp_wifi wifi)
{
	scoped_guard(spinlock_irqsave, &mddp.state_lock)
		mddp.wifi = wifi;
	queue_work(mddp.wq, &mddp.work);
}

/**
 * mtk_mddp_wifi_starting() - the WiFi firmware is going to be started
 *
 * Return: true if the modem may use the WiFi hardware until
 * mtk_mddp_wifi_stopped() is called.
 */
bool mtk_mddp_wifi_starting(void)
{
	bool active;

	scoped_guard(mutex, &mddp.lock)
		active = READ_ONCE(enable) && mddp.ops && mddp.errors < MDDP_MAX_ERRORS;
	scoped_guard(spinlock_irqsave, &mddp.state_lock)
		mddp.active = active;
	if (active)
		mddp_wifi_set(MDDP_WIFI_STARTING);

	return active;
}
EXPORT_SYMBOL_GPL(mtk_mddp_wifi_starting);

/* The WiFi hardware can be used */
void mtk_mddp_wifi_started(void)
{
	mddp_wifi_set(MDDP_WIFI_ON);
}
EXPORT_SYMBOL_GPL(mtk_mddp_wifi_started);

/* The WiFi hardware will lose its power: returns once the modem left it */
void mtk_mddp_wifi_stopping(void)
{
	mddp_wifi_set(MDDP_WIFI_STOPPING);
	flush_work(&mddp.work);
}
EXPORT_SYMBOL_GPL(mtk_mddp_wifi_stopping);

void mtk_mddp_wifi_stopped(void)
{
	scoped_guard(spinlock_irqsave, &mddp.state_lock)
		memset(mddp.sta, 0, sizeof(mddp.sta));
	mddp_wifi_set(MDDP_WIFI_OFF);
	flush_work(&mddp.work);
	scoped_guard(spinlock_irqsave, &mddp.state_lock)
		mddp.active = false;
}
EXPORT_SYMBOL_GPL(mtk_mddp_wifi_stopped);

/* The station can send data, does not sleep */
void mtk_mddp_wifi_sta_add(const struct mtk_mddp_sta *sta)
{
	if (sta->wlan_idx >= MDDP_MAX_STA)
		return;

	scoped_guard(spinlock_irqsave, &mddp.state_lock) {
		struct mddp_sta_entry *entry = &mddp.sta[sta->wlan_idx];

		entry->sta = *sta;
		entry->valid = true;
		entry->dirty = true;
	}
	queue_work(mddp.wq, &mddp.work);
}
EXPORT_SYMBOL_GPL(mtk_mddp_wifi_sta_add);

void mtk_mddp_wifi_sta_remove(u8 wlan_idx)
{
	if (wlan_idx >= MDDP_MAX_STA)
		return;

	scoped_guard(spinlock_irqsave, &mddp.state_lock) {
		mddp.sta[wlan_idx].valid = false;
		mddp.sta[wlan_idx].dirty = true;
	}
	queue_work(mddp.wq, &mddp.work);
}
EXPORT_SYMBOL_GPL(mtk_mddp_wifi_sta_remove);

static int __init mddp_init(void)
{
	skb_queue_head_init(&mddp.rx);
	mddp.wq = alloc_ordered_workqueue("mtk-mddp", 0);

	return mddp.wq ? 0 : -ENOMEM;
}
subsys_initcall(mddp_init);

static void __exit mddp_exit(void)
{
	destroy_workqueue(mddp.wq);
	skb_queue_purge(&mddp.rx);
}
module_exit(mddp_exit);

MODULE_DESCRIPTION("MediaTek modem access to the WiFi hardware (MDDP)");
MODULE_LICENSE("GPL");
