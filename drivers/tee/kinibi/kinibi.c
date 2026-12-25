// SPDX-License-Identifier: GPL-2.0-only
/*
 * Trustonic Kinibi (MobiCore), a TEE that runs as an FF-A secure partition
 *
 * Kinibi has no scheduler of its own: threads of this driver lend it CPU time.
 * Both worlds exchange notifications through a pair of queues in shared
 * memory. Session 0 is the monitor (MCP), which opens and closes sessions with
 * trusted applications and maps memory for them. An application of the MobiCore
 * API shares a buffer (TCI) with its client and both sides notify each other;
 * one of the GlobalPlatform API is called through a slot (IWP).
 *
 * Kinibi has no storage either. A daemon in user space reads the applications
 * from the file system on request and keeps their encrypted data.
 *
 * Copyright (c) 2013-2023 TRUSTONIC LIMITED
 *
 * Based on the downstream driver of Trustonic, version 600.
 */

#include <linux/arm_ffa.h>
#include <linux/bitmap.h>
#include <linux/cleanup.h>
#include <linux/completion.h>
#include <linux/cpumask.h>
#include <linux/interrupt.h>
#include <linux/iopoll.h>
#include <linux/irq.h>
#include <linux/kref.h>
#include <linux/kthread.h>
#include <linux/list.h>
#include <linux/miscdevice.h>
#include <linux/mm.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/of_irq.h>
#include <linux/percpu.h>
#include <linux/preempt.h>
#include <linux/scatterlist.h>
#include <linux/slab.h>
#include <linux/timekeeping.h>
#include <linux/uaccess.h>
#include <linux/unaligned.h>
#include <linux/vmalloc.h>
#include <linux/wait.h>
#include <linux/workqueue.h>

#include <uapi/linux/kinibi.h>

/* Messages to the partition, in the first word of a direct request */
#define KINIBI_MCI_INIT		0xbf000001
#define KINIBI_INFO		0xbf000002
#define KINIBI_SCHED_INIT	0xbf000003
#define KINIBI_N_YIELD		3
#define KINIBI_N_SIQ		4
/* ... and its answers to KINIBI_N_YIELD */
#define KINIBI_S_YIELD		1
#define KINIBI_S_BUSY		2
#define KINIBI_S_RESUME		5

/* State in the answer to KINIBI_INFO */
#define KINIBI_STATE_NOT_READY	0
#define KINIBI_STATE_READY	2

#define KINIBI_WORKERS		4
#define KINIBI_QUEUE_LEN	64
#define KINIBI_SLOTS		256
#define KINIBI_MAX_LEN		SZ_128M
#define KINIBI_MAX_TCI		SZ_1M

/* Page of the scheduler */
struct kinibi_sched {
	u32 flags;
#define KINIBI_SCHED_IRQ	BIT(0)
	u32 irq;
	s32 timeout_ms;
	u16 required_workers;
	u8 tee_flags;
#define KINIBI_TEE_HALTED	BIT(0)
	u8 reserved;
};

struct kinibi_queue {
	u32 write_cnt;
	u32 read_cnt;
	u32 size;
	struct {
		u32 id;
		u32 payload;
	} elem[KINIBI_QUEUE_LEN];
};

/* Notification ids above the sessions: commands for a slot */
#define KINIBI_IWP_INVOKE	0x20000
#define KINIBI_IWP_CLOSE	0x30000
#define KINIBI_IWP_CANCEL	0x40000
#define KINIBI_IWP_MEMORY	0x50000
#define KINIBI_IWP_OPEN_TA	0x60000
#define KINIBI_IWP_MASK		0x70000

/* Memory is named by its FF-A handle */
#define KINIBI_WSM_FFA		4

#define MCP_OPEN_SESSION	0x01
#define MCP_CLOSE_SESSION	0x03
#define MCP_MAP			0x04
#define MCP_UNMAP		0x05
#define MCP_GET_VERSION		0x09
#define MCP_LOAD_TOKEN		0x0b
#define MCP_RESPONSE		BIT(31)

/* Head of a trusted application or driver */
struct kinibi_ta_header {
	u8 reserved0[24];
	struct mc_uuid_t uuid;
	u8 reserved1[88];
};

union kinibi_mcp {
	u32 id;
	struct {
		u32 id;
		struct mc_uuid_t uuid;
		u32 reserved0;
		u64 tci_handle;
		u64 ta_handle;
		u32 tci_offset;
		u32 tci_len;
		u32 tci_type;
		u32 ta_type;
		u32 ta_offset;
		u32 ta_len;
		u32 magic;
#define KINIBI_CLIENT_AUTH	0x47504131
		u32 login_type;
		u8 login_data[16];
		u8 reserved1[sizeof(struct kinibi_ta_header) - 24];
		u32 reserved2;
	} open;
	struct {
		u32 id;
		u32 sid;
	} close;
	struct {
		u32 id;
		u32 sid;
		u32 type;
		u32 offset;
		u64 handle;
		u32 len;
		u32 flags;
	} map;
	struct {
		u32 id;
		u32 sid;
		u32 type;
		u32 sva;
		u32 len;
	} unmap;
	struct {
		u32 id;
		u32 type;
		u64 handle;
		u64 offset;
		u64 len;
	} token;
	struct {
		u32 id;
		u32 result;
		union {
			u32 sid;
			u32 sva;
			struct mc_version_info version;
		};
	} rsp;
};

/* Order and names of the fields of a TEEC_UUID */
struct kinibi_gp_uuid {
	__le32 time_low;
	__le16 time_mid;
	__le16 time_hi;
	u8 node[8];
};

struct kinibi_slot {
	u32 status;
	u32 origin;
	u16 sid;
	u16 param_types;
	u32 command;			/* or login type */
	union {
		struct {
			u32 a;
			u32 b;
		} value;
		struct {
			u32 offset;
			u32 size;
			u32 sva;
		} memref;
		struct {
			u16 type;
			u16 offset;
			u32 size;
			u64 handle;
		} tmpref;
	} params[4];
	struct kinibi_gp_uuid target;
	struct kinibi_gp_uuid client;
	char vm_id[16];
};

struct kinibi_time {
	struct {
		u64 real_sec;
		u64 real_nsec;
		u64 raw_sec;
		u64 raw_nsec;
	} t[2];
	u32 count;			/* the lowest bit selects t[] */
};

struct kinibi_mci {
	u32 version;
#define KINIBI_MCI_VERSION	(2 << 16)
	u32 size;
	u32 queue_offset;
	u32 queue_size;
	u32 mcp_offset;
	u32 mcp_size;
	u32 slot_offset;
	u32 slot_size;
	u32 time_offset;
	u32 time_size;
	struct kinibi_queue tx;
	struct kinibi_queue rx;
	union kinibi_mcp mcp __aligned(8);
	struct kinibi_slot slot[KINIBI_SLOTS] __aligned(8);
	struct kinibi_time time __aligned(8);
};

static_assert(sizeof(struct kinibi_sched) == 16);
static_assert(sizeof(struct kinibi_ta_header) == 128);
static_assert(sizeof(union kinibi_mcp) == 200);
static_assert(sizeof(struct kinibi_slot) == 128);

/* Types of a GlobalPlatform parameter, 4 bits each */
#define GP_NONE			0x0
#define GP_VALUE_INPUT		0x1
#define GP_VALUE_OUTPUT		0x2
#define GP_VALUE_INOUT		0x3
#define GP_MEMREF_TEMP_INPUT	0x5
#define GP_MEMREF_WHOLE		0xc
#define GP_MEMREF_INPUT		0xd
#define GP_MEMREF_OUTPUT	0xe
#define GP_MEMREF_INOUT		0xf

#define GP_ORIGIN_COMMS		2
#define GP_ORIGIN_TRUSTED_APP	4

/* Memory shared with the secure world */
struct kinibi_buf {
	struct page **pages;
	unsigned int num;
	bool pinned;
	u32 offset;
	u32 len;
	u32 flags;
	u64 handle;
};

struct kinibi_shm {
	struct kref ref;
	struct list_head node;
	struct gp_shared_memory mem;
	struct kinibi_buf *buf;
	u32 sva;
};

struct kinibi_session {
	struct kref ref;
	struct list_head node;		/* of the client */
	struct list_head all;		/* of the driver, MobiCore API only */
	bool gp;
	u32 sid;
	struct mutex lock;		/* maps, slot */
	struct {
		struct kinibi_buf *buf;
		u64 va;
		u32 sva;
	} map[MC_MAP_MAX];
	struct kinibi_buf *tci;
	struct completion notified;
	bool closed;
	s32 exit_code;
	u32 count;
	unsigned int slot;
};

struct kinibi_client {
	struct mutex lock;		/* the lists */
	struct list_head sessions;
	struct list_head shms;
};

enum kinibi_request_state {
	REQUEST_IDLE,
	REQUEST_POSTED,
	REQUEST_TAKEN,
	REQUEST_DATA,
	REQUEST_DONE,
};

struct kinibi {
	struct ffa_device *ffa;
	int irq;
	struct mutex start_lock;	/* started, start_ret */
	bool started;
	int start_ret;
	bool dead;
	cpumask_t cpus;

	struct kinibi_sched *sched;
	struct kinibi_mci *mci;
	spinlock_t time_lock;		/* mci->time */
	struct mutex tx_lock;		/* mci->tx */

	wait_queue_head_t wq;
	atomic_t running;
	atomic_t doorbell;

	struct mutex mcp_lock;		/* mci->mcp, one command at a time */
	struct completion mcp_done;
	struct mc_version_info version;

	struct mutex sessions_lock;	/* sessions, their exit_code, early */
	struct list_head sessions;
	u32 early_sid;
	s32 early_payload;

	DECLARE_BITMAP(slots, KINIBI_SLOTS);
	struct completion slot_done[KINIBI_SLOTS];

	/* requests to the daemon */
	struct mutex request_lock;	/* one at a time */
	struct mutex state_lock;	/* everything below */
	wait_queue_head_t request_wq;
	bool connected;
	enum kinibi_request_state state;
	struct mc_admin_request request;
	struct mc_admin_response response;
	void *data;
	struct kinibi_client *admin;	/* sessions of the drivers */
};

/* There is one secure world */
static struct kinibi kinibi;

/*
 * Kinibi has one context for each CPU. When an interrupt ends a call early, the
 * FF-A core resumes it. That works only on the same CPU, and until then nobody
 * else can call from there.
 */
static DEFINE_PER_CPU(struct mutex, kinibi_call_lock);

static int kinibi_call(struct kinibi *k, u32 cmd, u32 a, u32 b, u32 c,
		       struct ffa_send_direct_data *out)
{
	struct ffa_send_direct_data data = {
		.data0 = cmd, .data1 = a, .data2 = b, .data3 = c,
	};
	int ret;

	migrate_disable();
	mutex_lock(this_cpu_ptr(&kinibi_call_lock));
	ret = k->ffa->ops->msg_ops->sync_send_receive(k->ffa, &data);
	mutex_unlock(this_cpu_ptr(&kinibi_call_lock));
	migrate_enable();
	if (ret)
		return ret;
	if (data.data1)
		return data.data1 == 5 ? -EBUSY : -EIO;
	if (out)
		*out = data;
	return 0;
}

/* ---- memory ---- */

static void kinibi_buf_free(struct kinibi *k, struct kinibi_buf *buf)
{
	if (IS_ERR_OR_NULL(buf))
		return;

	if (k->ffa->ops->mem_ops->memory_reclaim(buf->handle, 0)) {
		/* Still in use by the secure world, so it must never be reused */
		dev_err(&k->ffa->dev, "lost %u pages\n", buf->num);
		return;
	}
	if (buf->pinned)
		unpin_user_pages_dirty_lock(buf->pages, buf->num,
					    buf->flags & MC_IO_MAP_OUTPUT);
	else
		release_pages(buf->pages, buf->num);
	kvfree(buf->pages);
	kfree(buf);
}

static int kinibi_buf_share(struct kinibi *k, struct kinibi_buf *buf)
{
	struct ffa_mem_region_attributes attr = {
		.receiver = k->ffa->vm_id,
		.attrs = FFA_MEM_RW,
	};
	struct ffa_mem_ops_args args = {
		.use_txbuf = true,
		.attrs = &attr,
		.nattrs = 1,
	};
	struct sg_table sgt;
	int ret;

	ret = sg_alloc_table_from_pages(&sgt, buf->pages, buf->num, 0,
					(size_t)buf->num << PAGE_SHIFT,
					GFP_KERNEL);
	if (ret)
		return ret;
	args.sg = sgt.sgl;
	ret = k->ffa->ops->mem_ops->memory_share(&args);
	sg_free_table(&sgt);
	buf->handle = args.g_handle;
	return ret;
}

/* Share memory of the calling process, or of the kernel if @va is no __user */
static struct kinibi_buf *kinibi_buf_create(struct kinibi *k, u64 va, u64 len,
					    u32 flags, bool user)
{
	struct kinibi_buf *buf;
	int ret, i, got = 0;

	if (!len || len > KINIBI_MAX_LEN || va + len < va ||
	    flags & ~(MC_IO_MAP_INPUT | MC_IO_MAP_OUTPUT))
		return ERR_PTR(-EINVAL);

	buf = kzalloc_obj(*buf);
	if (!buf)
		return ERR_PTR(-ENOMEM);
	buf->offset = offset_in_page(va);
	buf->len = len;
	buf->flags = flags;
	buf->pinned = user;
	buf->num = PAGE_ALIGN(buf->offset + len) >> PAGE_SHIFT;
	buf->pages = kvmalloc_objs(*buf->pages, buf->num);
	if (!buf->pages) {
		ret = -ENOMEM;
		goto free;
	}

	va &= PAGE_MASK;
	if (user) {
		while (got < buf->num) {
			ret = pin_user_pages_fast(va + got * PAGE_SIZE,
						  buf->num - got,
						  FOLL_LONGTERM |
						  (flags & MC_IO_MAP_OUTPUT ?
						   FOLL_WRITE : 0),
						  buf->pages + got);
			if (ret <= 0) {
				ret = ret ?: -EFAULT;
				goto unpin;
			}
			got += ret;
		}
	} else {
		for (i = 0; i < buf->num; i++) {
			void *p = (void *)(uintptr_t)va + i * PAGE_SIZE;

			buf->pages[i] = is_vmalloc_addr(p) ?
					vmalloc_to_page(p) : virt_to_page(p);
			get_page(buf->pages[i]);
		}
	}

	ret = kinibi_buf_share(k, buf);
	if (!ret)
		return buf;

	if (!user)
		release_pages(buf->pages, buf->num);
unpin:
	if (user)
		unpin_user_pages(buf->pages, got);
	kvfree(buf->pages);
free:
	kfree(buf);
	return ERR_PTR(ret);
}

/* ---- notifications and CPU time ---- */

static void kinibi_die(struct kinibi *k)
{
	struct kinibi_session *s;
	int i;

	if (xchg(&k->dead, true))
		return;

	dev_err(&k->ffa->dev, "Kinibi halted\n");
	wake_up_all(&k->wq);
	complete_all(&k->mcp_done);
	for (i = 0; i < KINIBI_SLOTS; i++)
		complete_all(&k->slot_done[i]);
	scoped_guard(mutex, &k->sessions_lock)
		list_for_each_entry(s, &k->sessions, all)
			complete_all(&s->notified);
}

static void kinibi_update_time(struct kinibi *k)
{
	struct kinibi_time *time = &k->mci->time;
	struct timespec64 real, raw;
	u32 count;

	guard(spinlock)(&k->time_lock);
	ktime_get_real_ts64(&real);
	ktime_get_raw_ts64(&raw);
	count = time->count + 1;
	time->t[count & 1].real_sec = real.tv_sec;
	time->t[count & 1].real_nsec = real.tv_nsec;
	time->t[count & 1].raw_sec = raw.tv_sec;
	time->t[count & 1].raw_nsec = raw.tv_nsec;
	/* Kinibi reads the half that the counter selects */
	smp_store_release(&time->count, count);
}

static int kinibi_notify(struct kinibi *k, u32 id, u32 payload)
{
	struct kinibi_queue *tx = &k->mci->tx;
	u32 cnt, read;

	if (k->dead)
		return -EHOSTUNREACH;

	guard(mutex)(&k->tx_lock);
	cnt = tx->write_cnt;
	if (read_poll_timeout(READ_ONCE, read, cnt - read < KINIBI_QUEUE_LEN,
			      1000, USEC_PER_SEC, false, tx->read_cnt))
		return -EBUSY;
	tx->elem[cnt % KINIBI_QUEUE_LEN].id = id;
	tx->elem[cnt % KINIBI_QUEUE_LEN].payload = payload;
	/* The element before its counter */
	smp_store_release(&tx->write_cnt, cnt + 1);

	atomic_set(&k->doorbell, 1);
	wake_up(&k->wq);
	return 0;
}

static bool kinibi_wants_worker(struct kinibi *k)
{
	return atomic_read(&k->doorbell) || k->dead ||
	       atomic_read(&k->running) < READ_ONCE(k->sched->required_workers);
}

/*
 * Lend this thread to Kinibi for as long as it wants that many of them.
 * Returns after how many milliseconds it wants to run again, or 0.
 */
static unsigned int kinibi_run(struct kinibi *k)
{
	struct ffa_send_direct_data out;
	unsigned int timeout = 0;

	atomic_inc(&k->running);
	while (!k->dead) {
		if (READ_ONCE(k->sched->tee_flags) & KINIBI_TEE_HALTED)
			goto dead;
		kinibi_update_time(k);
		if (atomic_xchg(&k->doorbell, 0) &&
		    kinibi_call(k, KINIBI_N_SIQ, 0, 0, 0, NULL))
			goto dead;
		if (kinibi_call(k, KINIBI_N_YIELD, 0, 0, 0, &out))
			goto dead;

		switch (out.data0) {
		case KINIBI_S_YIELD:
			if (!out.data2)
				continue;
			if ((s32)out.data2 > 0)
				timeout = out.data2;
			break;
		case KINIBI_S_BUSY:
		case KINIBI_S_RESUME:
			break;
		default:
			goto dead;
		}

		if (atomic_read(&k->running) >
		    READ_ONCE(k->sched->required_workers))
			break;
		if (kinibi_wants_worker(k))
			wake_up(&k->wq);
	}
	atomic_dec(&k->running);
	return timeout;

dead:
	atomic_dec(&k->running);
	kinibi_die(k);
	return 0;
}

static int kinibi_worker(void *data)
{
	struct kinibi *k = data;
	unsigned int timeout = 0;

	while (!k->dead) {
		if (timeout)
			wait_event_idle_exclusive_timeout(k->wq,
							  kinibi_wants_worker(k),
							  msecs_to_jiffies(timeout));
		else
			wait_event_idle_exclusive(k->wq, kinibi_wants_worker(k));
		timeout = k->dead ? 0 : kinibi_run(k);
	}
	return 0;
}

static void kinibi_received(struct kinibi *k, u32 id, u32 payload)
{
	struct kinibi_session *s;

	if (id & KINIBI_IWP_MASK) {
		payload /= sizeof(struct kinibi_slot);
		/* Nobody waits for the end of a cancellation */
		if (id != KINIBI_IWP_CANCEL && payload < KINIBI_SLOTS)
			complete(&k->slot_done[payload]);
		return;
	}
	if (!id) {
		complete(&k->mcp_done);
		return;
	}

	guard(mutex)(&k->sessions_lock);
	list_for_each_entry(s, &k->sessions, all) {
		if (s->sid != id)
			continue;
		if (payload)
			s->exit_code = payload;
		complete(&s->notified);
		return;
	}
	k->early_sid = id;
	k->early_payload = payload;
}

static irqreturn_t kinibi_irq(int irq, void *data)
{
	struct kinibi *k = data;
	struct kinibi_queue *rx = &k->mci->rx;
	u32 cnt = rx->read_cnt, id, payload;

	/* Pairs with Kinibi, which writes the element before the counter */
	while (cnt != smp_load_acquire(&rx->write_cnt)) {
		id = READ_ONCE(rx->elem[cnt % KINIBI_QUEUE_LEN].id);
		payload = READ_ONCE(rx->elem[cnt % KINIBI_QUEUE_LEN].payload);
		/* Kinibi may use the element again from here on */
		smp_store_release(&rx->read_cnt, ++cnt);
		kinibi_received(k, id, payload);
	}
	wake_up(&k->wq);
	return IRQ_HANDLED;
}

/* ---- the monitor ---- */

static int kinibi_mcp_errno(u32 result)
{
	switch (result) {
	case 0:
		return 0;
	case 2:				/* unknown UUID */
		return -ENOENT;
	case 4:				/* no more sessions */
		return -EBUSY;
	case 9:				/* out of resources */
		return -ENOSPC;
	case 16:			/* wrong public key */
		return -EKEYREJECTED;
	case 28:			/* the application did not close yet */
	case 33:			/* system not ready */
		return -EAGAIN;
	case 29:			/* blocked */
		return -ECONNREFUSED;
	case 30:			/* locked */
		return -ECONNABORTED;
	case 52:			/* security */
		return -EACCES;
	default:
		return -EPERM;
	}
}

static int kinibi_mcp(struct kinibi *k, union kinibi_mcp *cmd)
{
	u32 id = cmd->id;
	int ret;

	lockdep_assert_held(&k->mcp_lock);
	if (k->dead)
		return -EHOSTUNREACH;

	k->mci->mcp = *cmd;
	ret = kinibi_notify(k, 0, id);
	if (ret)
		return ret;
	if (!wait_for_completion_timeout(&k->mcp_done, 50 * HZ)) {
		dev_err(&k->ffa->dev, "no answer to command %u\n", id);
		kinibi_die(k);
	}
	if (k->dead)
		return -EHOSTUNREACH;
	*cmd = k->mci->mcp;
	if (cmd->id != (id | MCP_RESPONSE))
		return -EBADE;

	if (cmd->rsp.result)
		dev_dbg(&k->ffa->dev, "command %u: error %u\n", id,
			cmd->rsp.result);
	return kinibi_mcp_errno(cmd->rsp.result);
}

static int kinibi_mcp_map(struct kinibi *k, u32 sid, struct kinibi_buf *buf,
			  u32 *sva)
{
	union kinibi_mcp cmd = { .map = {
		.id = MCP_MAP,
		.sid = sid,
		.type = KINIBI_WSM_FFA,
		.offset = buf->offset,
		.handle = buf->handle,
		.len = buf->len,
		.flags = buf->flags,
	} };
	int ret;

	guard(mutex)(&k->mcp_lock);
	ret = kinibi_mcp(k, &cmd);
	if (!ret)
		*sva = cmd.rsp.sva;
	return ret;
}

static int kinibi_mcp_unmap(struct kinibi *k, u32 sid, struct kinibi_buf *buf,
			    u32 sva)
{
	union kinibi_mcp cmd = { .unmap = {
		.id = MCP_UNMAP,
		.sid = sid,
		.type = KINIBI_WSM_FFA,
		.sva = sva,
		.len = buf->len,
	} };

	guard(mutex)(&k->mcp_lock);
	return kinibi_mcp(k, &cmd);
}

/* ---- trusted applications, from the daemon ---- */

struct kinibi_object {
	void *data;
	struct kinibi_buf *buf;
};

static int kinibi_request(struct kinibi *k, const struct mc_uuid_t *uuid,
			  bool gp, struct kinibi_object *obj, u32 *len)
{
	int ret;

	guard(mutex)(&k->request_lock);
	ret = wait_event_killable(k->request_wq, READ_ONCE(k->connected));
	if (ret)
		return ret;

	scoped_guard(mutex, &k->state_lock) {
		k->request.command = MC_DRV_GET_TRUSTLET;
		k->request.uuid = *uuid;
		k->request.is_gp = gp;
		k->state = REQUEST_POSTED;
	}
	wake_up_all(&k->request_wq);
	ret = wait_event_killable(k->request_wq,
				  READ_ONCE(k->state) == REQUEST_DONE ||
				  !READ_ONCE(k->connected));

	guard(mutex)(&k->state_lock);
	if (!ret && k->state != REQUEST_DONE)
		ret = -EPIPE;
	if (!ret)
		ret = -(int)min(k->response.error_no, (u32)MAX_ERRNO);
	if (!ret && !k->data)
		ret = -ENOENT;
	if (!ret) {
		obj->data = no_free_ptr(k->data);
		*len = k->response.length;
	}
	vfree(k->data);
	k->data = NULL;
	k->state = REQUEST_IDLE;
	return ret;
}

static void kinibi_object_put(struct kinibi *k, struct kinibi_object *obj)
{
	kinibi_buf_free(k, obj->buf);
	vfree(obj->data);
}

static int kinibi_object_share(struct kinibi *k, struct kinibi_object *obj,
			       u32 len)
{
	int ret;

	if (len >= sizeof(struct kinibi_ta_header)) {
		obj->buf = kinibi_buf_create(k, (uintptr_t)obj->data, len,
					     MC_IO_MAP_INPUT, false);
		if (!IS_ERR(obj->buf))
			return 0;
		ret = PTR_ERR(obj->buf);
	} else {
		ret = -ENOEXEC;
	}
	vfree(obj->data);
	return ret;
}

/* Only a header selects what is built into Kinibi or already loaded */
static int kinibi_object_builtin(struct kinibi *k, const struct mc_uuid_t *uuid,
				 struct kinibi_object *obj)
{
	struct kinibi_ta_header *header = vzalloc(sizeof(*header));

	if (!header)
		return -ENOMEM;
	header->uuid = *uuid;
	obj->data = header;
	return kinibi_object_share(k, obj, sizeof(*header));
}

static int kinibi_object_get(struct kinibi *k, const struct mc_uuid_t *uuid,
			     bool gp, struct kinibi_object *obj)
{
	u32 len;
	int ret;

	/* The daemon first loads the drivers */
	while ((ret = kinibi_request(k, uuid, gp, obj, &len)) == -EAGAIN)
		if (msleep_interruptible(500))
			return -EINTR;
	if (ret == -ENOENT)
		return kinibi_object_builtin(k, uuid, obj);
	if (ret)
		return ret;
	return kinibi_object_share(k, obj, len);
}

static int kinibi_object_read(struct kinibi *k, u64 address, u32 len,
			      struct kinibi_object *obj)
{
	if (len > KINIBI_MAX_LEN)
		return -EINVAL;
	obj->data = vmalloc(len);
	if (!obj->data)
		return -ENOMEM;
	if (copy_from_user(obj->data, u64_to_user_ptr(address), len)) {
		vfree(obj->data);
		return -EFAULT;
	}
	return kinibi_object_share(k, obj, len);
}

/* ---- sessions ---- */

static struct kinibi_session *kinibi_session_alloc(bool gp)
{
	struct kinibi_session *s = kzalloc_obj(*s);

	if (s) {
		kref_init(&s->ref);
		INIT_LIST_HEAD(&s->node);
		INIT_LIST_HEAD(&s->all);
		mutex_init(&s->lock);
		init_completion(&s->notified);
		s->gp = gp;
	}
	return s;
}

static void kinibi_session_free(struct kref *ref)
{
	struct kinibi_session *s = container_of(ref, struct kinibi_session, ref);
	int i;

	for (i = 0; i < MC_MAP_MAX; i++)
		kinibi_buf_free(&kinibi, s->map[i].buf);
	kinibi_buf_free(&kinibi, s->tci);
	kfree(s);
}

static void kinibi_session_put(struct kinibi_session *s)
{
	kref_put(&s->ref, kinibi_session_free);
}

DEFINE_FREE(session, struct kinibi_session *, if (_T) kinibi_session_put(_T))

static struct kinibi_session *kinibi_session_find(struct kinibi_client *c,
						  bool gp, u32 sid, bool take)
{
	struct kinibi_session *s;

	guard(mutex)(&c->lock);
	list_for_each_entry(s, &c->sessions, node) {
		if (s->gp != gp || s->sid != sid)
			continue;
		if (take)
			list_del_init(&s->node);
		else
			kref_get(&s->ref);
		return s;
	}
	return NULL;
}

static void kinibi_session_add(struct kinibi_client *c, struct kinibi_session *s)
{
	guard(mutex)(&c->lock);
	list_add_tail(&s->node, &c->sessions);
}

/* Takes over @obj, and @s if it fails */
static int kinibi_open(struct kinibi *k, struct kinibi_client *c,
		       struct kinibi_session *s, struct kinibi_object *obj)
{
	struct kinibi_ta_header *header = obj->data;
	union kinibi_mcp cmd = { .open = {
		.id = MCP_OPEN_SESSION,
		.uuid = header->uuid,
		.ta_type = KINIBI_WSM_FFA,
		.ta_handle = obj->buf->handle,
		.ta_offset = obj->buf->offset,
		.ta_len = obj->buf->len,
		.magic = KINIBI_CLIENT_AUTH,
	} };
	int ret;

	if (s->tci) {
		cmd.open.tci_type = KINIBI_WSM_FFA;
		cmd.open.tci_handle = s->tci->handle;
		cmd.open.tci_offset = s->tci->offset;
		cmd.open.tci_len = s->tci->len;
	}

	scoped_guard(mutex, &k->mcp_lock) {
		k->early_sid = 0;
		ret = kinibi_mcp(k, &cmd);
		if (!ret && !cmd.rsp.sid)
			ret = -EBADE;
		if (ret)
			break;

		guard(mutex)(&k->sessions_lock);
		s->sid = cmd.rsp.sid;
		list_add_tail(&s->all, &k->sessions);
		/* The application may have been faster than this thread */
		if (k->early_sid == s->sid) {
			s->exit_code = k->early_payload;
			complete(&s->notified);
		}
	}
	kinibi_object_put(k, obj);
	if (ret)
		kinibi_session_put(s);
	else
		kinibi_session_add(c, s);
	return ret;
}

static int kinibi_close(struct kinibi *k, struct kinibi_session *s)
{
	union kinibi_mcp cmd = { .close = {
		.id = MCP_CLOSE_SESSION,
		.sid = s->sid,
	} };
	int ret;

	scoped_guard(mutex, &k->sessions_lock)
		s->closed = true;
	complete_all(&s->notified);

	scoped_guard(mutex, &k->mcp_lock)
		ret = kinibi_mcp(k, &cmd);
	if (ret) {
		/* It may still use its memory, so keep all of it */
		dev_warn(&k->ffa->dev, "session %#x did not close: %d\n",
			 s->sid, ret);
		return ret;
	}
	scoped_guard(mutex, &k->sessions_lock)
		list_del_init(&s->all);
	kinibi_session_put(s);
	return 0;
}

static int kinibi_wait(struct kinibi *k, struct kinibi_session *s, s32 timeout)
{
	long ret;

	if (timeout < 0) {
		ret = wait_for_completion_interruptible(&s->notified);
	} else {
		ret = wait_for_completion_interruptible_timeout(&s->notified,
								msecs_to_jiffies(timeout));
		if (!ret)
			return -ETIME;
	}
	if (ret < 0)
		return ret;
	if (k->dead)
		return -EHOSTUNREACH;

	guard(mutex)(&k->sessions_lock);
	if (s->closed)
		return -ENXIO;
	return s->exit_code ? -ECOMM : 0;
}

static int kinibi_map(struct kinibi *k, struct kinibi_session *s,
		      struct mc_ioctl_buffer *b)
{
	struct kinibi_buf *buf;
	u32 sva;
	int i, ret;

	guard(mutex)(&s->lock);
	for (i = 0; i < MC_MAP_MAX && s->map[i].buf; i++)
		;
	if (i == MC_MAP_MAX)
		return -EPERM;

	buf = kinibi_buf_create(k, b->va, b->len, b->flags, true);
	if (IS_ERR(buf))
		return PTR_ERR(buf);
	ret = kinibi_mcp_map(k, s->sid, buf, &sva);
	if (ret) {
		kinibi_buf_free(k, buf);
		return ret;
	}
	s->map[i].buf = buf;
	s->map[i].va = b->va;
	s->map[i].sva = sva;
	b->sva = sva;
	return 0;
}

static int kinibi_unmap(struct kinibi *k, struct kinibi_session *s,
			const struct mc_ioctl_buffer *b)
{
	int i, ret;

	guard(mutex)(&s->lock);
	for (i = 0; i < MC_MAP_MAX; i++) {
		if (!s->map[i].buf || s->map[i].va != b->va ||
		    s->map[i].buf->len != b->len || s->map[i].sva != b->sva)
			continue;
		ret = kinibi_mcp_unmap(k, s->sid, s->map[i].buf, s->map[i].sva);
		if (!ret) {
			kinibi_buf_free(k, s->map[i].buf);
			s->map[i].buf = NULL;
		}
		return ret;
	}
	return -EINVAL;
}

/* ---- GlobalPlatform API ---- */

/* The client library takes the error from @ret if the errno is ECHILD */
static int kinibi_gp_ret(int err, struct gp_return *ret)
{
	if (!err || err == -ECHILD)
		return err;

	ret->origin = GP_ORIGIN_COMMS;
	switch (err) {
	case -EACCES:
		ret->value = 0xffff0001;	/* access denied */
		break;
	case -EINVAL:
	case -EFAULT:
		ret->value = 0xffff0006;	/* bad parameters */
		break;
	case -ENXIO:
		ret->value = 0xffff0007;	/* bad state */
		break;
	case -ENOENT:
		ret->value = 0xffff0008;	/* item not found */
		break;
	case -EOPNOTSUPP:
		ret->value = 0xffff000a;	/* not supported */
		break;
	case -ENOMEM:
		ret->value = 0xffff000c;	/* out of memory */
		break;
	case -EBUSY:
		ret->value = 0xffff000d;	/* busy */
		break;
	case -EKEYREJECTED:
		ret->value = 0xffff000f;	/* security */
		break;
	case -EHOSTUNREACH:
		ret->value = 0xffff3024;	/* target dead */
		break;
	default:
		ret->value = 0xffff0000;	/* generic */
	}
	return -ECHILD;
}

static int kinibi_slot_get(struct kinibi *k)
{
	int slot;

	do {
		slot = find_first_zero_bit(k->slots, KINIBI_SLOTS);
		if (slot == KINIBI_SLOTS)
			return -ENOMEM;
	} while (test_and_set_bit(slot, k->slots));
	memset(&k->mci->slot[slot], 0, sizeof(k->mci->slot[slot]));
	return slot;
}

static int kinibi_slot_call(struct kinibi *k, unsigned int slot, u32 id)
{
	u32 payload = slot * sizeof(struct kinibi_slot);
	int ret;

	reinit_completion(&k->slot_done[slot]);
	ret = kinibi_notify(k, id, payload);
	if (ret)
		return ret;
	/* A killed client has to wait as well: the application has its memory */
	if (wait_for_completion_killable(&k->slot_done[slot])) {
		kinibi_notify(k, KINIBI_IWP_CANCEL, payload);
		wait_for_completion(&k->slot_done[slot]);
	}
	return k->dead ? -EHOSTUNREACH : 0;
}

static int kinibi_gp_open(struct kinibi *k, struct kinibi_client *c,
			  struct mc_ioctl_gp_open_session *arg)
{
	struct kinibi_slot *slot, *target;
	struct kinibi_object obj;
	struct kinibi_session *s;
	const u8 *uuid;
	int ret, op;

	/* No client needs more than that */
	if (arg->identity.login_type || arg->operation.param_types)
		return -EOPNOTSUPP;

	if (arg->ta_len)
		ret = kinibi_object_read(k, arg->ta, arg->ta_len, &obj);
	else
		ret = kinibi_object_get(k, &arg->uuid, true, &obj);
	if (ret)
		return ret;

	s = kinibi_session_alloc(true);
	if (!s) {
		ret = -ENOMEM;
		goto put_object;
	}
	ret = kinibi_slot_get(k);
	if (ret < 0)
		goto put_session;
	s->slot = ret;
	op = kinibi_slot_get(k);
	if (op < 0) {
		ret = op;
		goto put_slot;
	}

	target = &k->mci->slot[op];
	uuid = ((struct kinibi_ta_header *)obj.data)->uuid.value;
	target->target.time_low = cpu_to_le32(get_unaligned_be32(uuid));
	target->target.time_mid = cpu_to_le16(get_unaligned_be16(uuid + 4));
	target->target.time_hi = cpu_to_le16(get_unaligned_be16(uuid + 6));
	memcpy(target->target.node, uuid + 8, 8);

	slot = &k->mci->slot[s->slot];
	slot->command = op * sizeof(*slot);
	slot->param_types = GP_MEMREF_TEMP_INPUT;
	slot->params[0].tmpref.type = KINIBI_WSM_FFA;
	slot->params[0].tmpref.offset = obj.buf->offset;
	slot->params[0].tmpref.size = obj.buf->len;
	slot->params[0].tmpref.handle = obj.buf->handle;

	ret = kinibi_slot_call(k, s->slot, KINIBI_IWP_OPEN_TA);
	clear_bit(op, k->slots);
	if (!ret && slot->status) {
		arg->ret.origin = slot->origin;
		arg->ret.value = slot->status;
		ret = -ECHILD;
	}
	if (ret)
		goto put_slot;

	s->sid = slot->sid;
	arg->session_id = s->sid;
	arg->ret.origin = GP_ORIGIN_TRUSTED_APP;
	arg->ret.value = 0;
	kinibi_session_add(c, s);
	kinibi_object_put(k, &obj);
	return 0;

put_slot:
	if (!k->dead)
		clear_bit(s->slot, k->slots);
put_session:
	kinibi_session_put(s);
put_object:
	kinibi_object_put(k, &obj);
	return ret;
}

static int kinibi_gp_close(struct kinibi *k, struct kinibi_session *s)
{
	struct kinibi_slot *slot = &k->mci->slot[s->slot];
	int ret;

	scoped_guard(mutex, &s->lock) {
		s->closed = true;
		memset(slot, 0, sizeof(*slot));
		slot->sid = s->sid;
		ret = kinibi_slot_call(k, s->slot, KINIBI_IWP_CLOSE);
		if (!ret)
			clear_bit(s->slot, k->slots);
	}
	kinibi_session_put(s);
	return ret;
}

static void kinibi_shm_free(struct kref *ref)
{
	struct kinibi_shm *shm = container_of(ref, struct kinibi_shm, ref);

	list_del(&shm->node);
	if (kinibi_mcp_unmap(&kinibi, KINIBI_IWP_MEMORY, shm->buf, shm->sva))
		dev_err(&kinibi.ffa->dev, "lost %u pages\n", shm->buf->num);
	else
		kinibi_buf_free(&kinibi, shm->buf);
	kfree(shm);
}

static struct kinibi_shm *kinibi_shm_find(struct kinibi_client *c,
					  const struct gp_shared_memory *mem)
{
	struct kinibi_shm *shm;

	lockdep_assert_held(&c->lock);
	list_for_each_entry(shm, &c->shms, node)
		if (shm->mem.buffer == mem->buffer &&
		    shm->mem.size == mem->size && shm->mem.flags == mem->flags)
			return shm;
	return NULL;
}

static int kinibi_shm_register(struct kinibi *k, struct kinibi_client *c,
			       const struct gp_shared_memory *mem)
{
	struct kinibi_shm *shm;
	int ret;

	guard(mutex)(&c->lock);
	shm = kinibi_shm_find(c, mem);
	if (shm) {
		kref_get(&shm->ref);
		return 0;
	}

	shm = kzalloc_obj(*shm);
	if (!shm)
		return -ENOMEM;
	kref_init(&shm->ref);
	shm->mem = *mem;
	shm->buf = kinibi_buf_create(k, mem->buffer, mem->size, mem->flags,
				     true);
	if (IS_ERR(shm->buf)) {
		ret = PTR_ERR(shm->buf);
		goto free;
	}
	ret = kinibi_mcp_map(k, KINIBI_IWP_MEMORY, shm->buf, &shm->sva);
	if (ret)
		goto free_buf;
	list_add_tail(&shm->node, &c->shms);
	return 0;

free_buf:
	kinibi_buf_free(k, shm->buf);
free:
	kfree(shm);
	return ret;
}

static int kinibi_shm_release(struct kinibi_client *c,
			      const struct gp_shared_memory *mem)
{
	struct kinibi_shm *shm;

	guard(mutex)(&c->lock);
	shm = kinibi_shm_find(c, mem);
	if (!shm)
		return -ENOENT;
	kref_put(&shm->ref, kinibi_shm_free);
	return 0;
}

static int kinibi_gp_invoke(struct kinibi *k, struct kinibi_client *c,
			    struct kinibi_session *s,
			    struct mc_ioctl_gp_invoke_command *arg)
{
	struct kinibi_shm *shm[ARRAY_SIZE(arg->operation.params)] = {};
	struct kinibi_slot *slot = &k->mci->slot[s->slot];
	union gp_param *p = arg->operation.params;
	int ret, i, type;

	guard(mutex)(&s->lock);
	if (s->closed)
		return -ENXIO;

	memset(slot, 0, sizeof(*slot));
	slot->sid = s->sid;
	slot->command = arg->command_id;
	slot->param_types = arg->operation.param_types;
	for (i = 0; i < ARRAY_SIZE(shm); i++) {
		type = (arg->operation.param_types >> 4 * i) & 0xf;
		switch (type) {
		case GP_NONE:
		case GP_VALUE_OUTPUT:
			continue;
		case GP_VALUE_INPUT:
		case GP_VALUE_INOUT:
			slot->params[i].value.a = p[i].value.a;
			slot->params[i].value.b = p[i].value.b;
			continue;
		case GP_MEMREF_WHOLE:
			slot->params[i].memref.size = p[i].memref.parent.size;
			break;
		case GP_MEMREF_INPUT:
		case GP_MEMREF_OUTPUT:
		case GP_MEMREF_INOUT:
			slot->params[i].memref.offset = p[i].memref.offset;
			slot->params[i].memref.size = p[i].memref.size;
			break;
		default:
			/* No client passes memory without registering it */
			ret = -EOPNOTSUPP;
			goto put;
		}

		guard(mutex)(&c->lock);
		shm[i] = kinibi_shm_find(c, &p[i].memref.parent);
		if (!shm[i]) {
			ret = -EINVAL;
			goto put;
		}
		kref_get(&shm[i]->ref);
		slot->params[i].memref.sva = shm[i]->sva;
	}

	ret = kinibi_slot_call(k, s->slot, KINIBI_IWP_INVOKE);
	if (ret)
		goto put;

	for (i = 0; i < ARRAY_SIZE(shm); i++) {
		type = (arg->operation.param_types >> 4 * i) & 0xf;
		if (type == GP_VALUE_OUTPUT || type == GP_VALUE_INOUT) {
			p[i].value.a = slot->params[i].value.a;
			p[i].value.b = slot->params[i].value.b;
		} else if (type == GP_MEMREF_OUTPUT ||
			   type == GP_MEMREF_INOUT ||
			   (type == GP_MEMREF_WHOLE &&
			    p[i].memref.parent.flags != MC_IO_MAP_INPUT)) {
			p[i].memref.size = slot->params[i].memref.size;
		}
	}
	arg->ret.origin = slot->origin;
	arg->ret.value = slot->status;
	if (slot->status)
		ret = -ECHILD;
put:
	mutex_lock(&c->lock);
	for (i = 0; i < ARRAY_SIZE(shm); i++)
		if (shm[i])
			kref_put(&shm[i]->ref, kinibi_shm_free);
	mutex_unlock(&c->lock);
	return ret;
}

/* ---- start ---- */

static long kinibi_boot(void *data)
{
	struct kinibi *k = data;
	struct ffa_send_direct_data out;
	unsigned long timeout;
	int ret, i;

	/* These two stay shared until the end of the system */
	struct kinibi_buf *sched = kinibi_buf_create(k, (uintptr_t)k->sched,
						     PAGE_SIZE, 0, false);
	struct kinibi_buf *mci = kinibi_buf_create(k, (uintptr_t)k->mci,
						   PAGE_ALIGN(sizeof(*k->mci)),
						   0, false);

	if (IS_ERR(sched))
		return PTR_ERR(sched);
	if (IS_ERR(mci))
		return PTR_ERR(mci);

	kinibi_update_time(k);
	ret = kinibi_call(k, KINIBI_SCHED_INIT, lower_32_bits(sched->handle),
			  upper_32_bits(sched->handle), sched->num, NULL);
	if (ret)
		return ret;
	ret = kinibi_call(k, KINIBI_MCI_INIT, lower_32_bits(mci->handle),
			  upper_32_bits(mci->handle), mci->num, NULL);
	if (ret)
		return ret;
	ret = kinibi_call(k, KINIBI_N_SIQ, 0, 0, 0, NULL);
	if (ret)
		return ret;

	timeout = jiffies + 30 * HZ;
	while (1) {
		ret = kinibi_call(k, KINIBI_INFO, 0, 0, 0, &out);
		if (ret)
			return ret;
		if (out.data2 == KINIBI_STATE_READY)
			return 0;
		if (out.data2 != KINIBI_STATE_NOT_READY)
			return -EIO;
		if (time_after(jiffies, timeout))
			return -ETIME;
		for (i = 0; i < 10; i++) {
			ret = kinibi_call(k, KINIBI_N_YIELD, 0, 0, 0, NULL);
			if (ret)
				return ret;
		}
		usleep_range(100, 500);
	}
}

static int __kinibi_start(struct kinibi *k)
{
	struct device *dev = &k->ffa->dev;
	struct kinibi_mci *mci;
	struct task_struct *task;
	unsigned int cpu;
	int ret, i;

	k->sched = (void *)get_zeroed_page(GFP_KERNEL);
	mci = alloc_pages_exact(sizeof(*mci), GFP_KERNEL | __GFP_ZERO);
	if (!k->sched || !mci)
		return -ENOMEM;
	k->mci = mci;

	k->sched->flags = KINIBI_SCHED_IRQ;
	k->sched->irq = irqd_to_hwirq(irq_get_irq_data(k->irq));

	mci->version = KINIBI_MCI_VERSION;
	mci->size = PAGE_ALIGN(sizeof(*mci));
	mci->queue_offset = offsetof(struct kinibi_mci, tx);
	mci->queue_size = 2 * sizeof(struct kinibi_queue);
	mci->mcp_offset = offsetof(struct kinibi_mci, mcp);
	mci->mcp_size = sizeof(mci->mcp);
	mci->slot_offset = offsetof(struct kinibi_mci, slot);
	mci->slot_size = sizeof(mci->slot);
	mci->time_offset = offsetof(struct kinibi_mci, time);
	mci->time_size = sizeof(mci->time);
	mci->tx.size = KINIBI_QUEUE_LEN;
	mci->rx.size = KINIBI_QUEUE_LEN;

	ret = request_threaded_irq(k->irq, NULL, kinibi_irq,
				   IRQF_ONESHOT | IRQF_NO_SUSPEND, "kinibi", k);
	if (ret)
		return ret;

	/* The original driver runs Kinibi on three of the large cores */
	cpumask_bits(&k->cpus)[0] = 0x70;
	cpu = cpumask_any_and(cpu_online_mask, &k->cpus);
	if (cpu >= nr_cpu_ids)
		cpu = raw_smp_processor_id();
	ret = work_on_cpu(cpu, kinibi_boot, k);
	if (ret)
		return dev_err_probe(dev, ret, "Kinibi does not start\n");

	for (i = 0; i < KINIBI_WORKERS; i++) {
		task = kthread_create(kinibi_worker, k, "kinibi/%d", i);
		if (IS_ERR(task))
			return PTR_ERR(task);
		set_user_nice(task, MIN_NICE);
		/* Not all of these CPUs need to exist */
		kthread_affine_preferred(task, &k->cpus);
		wake_up_process(task);
	}

	scoped_guard(mutex, &k->mcp_lock) {
		union kinibi_mcp cmd = { .id = MCP_GET_VERSION };

		ret = kinibi_mcp(k, &cmd);
		k->version = cmd.rsp.version;
	}
	if (ret)
		return ret;
	k->version.version_nwd = MC_API_VERSION;
	dev_info(dev, "%.*s\n", (int)sizeof(k->version.product_id),
		 k->version.product_id);
	return k->version.version_mci == KINIBI_MCI_VERSION ? 0 : -EPROTO;
}

/* Kinibi can only be started once, so there is no way back from an error */
static int kinibi_start(struct kinibi *k)
{
	guard(mutex)(&k->start_lock);
	if (!k->started) {
		k->started = true;
		k->start_ret = __kinibi_start(k);
	}
	return k->start_ret;
}

/* ---- device files ---- */

static struct kinibi_client *kinibi_client_alloc(void)
{
	struct kinibi_client *c = kzalloc_obj(*c);

	if (c) {
		mutex_init(&c->lock);
		INIT_LIST_HEAD(&c->sessions);
		INIT_LIST_HEAD(&c->shms);
	}
	return c;
}

static void kinibi_client_free(struct kinibi *k, struct kinibi_client *c)
{
	struct kinibi_session *s, *sn;
	struct kinibi_shm *shm, *shn;

	list_for_each_entry_safe(s, sn, &c->sessions, node) {
		list_del_init(&s->node);
		if (s->gp)
			kinibi_gp_close(k, s);
		else
			kinibi_close(k, s);
	}
	list_for_each_entry_safe(shm, shn, &c->shms, node)
		kinibi_shm_free(&shm->ref);
	kfree(c);
}

static int kinibi_user_open(struct inode *inode, struct file *file)
{
	struct kinibi_client *c;
	int ret;

	ret = kinibi_start(&kinibi);
	if (ret)
		return ret;
	c = kinibi_client_alloc();
	if (!c)
		return -ENOMEM;
	file->private_data = c;
	return 0;
}

static int kinibi_user_release(struct inode *inode, struct file *file)
{
	kinibi_client_free(&kinibi, file->private_data);
	return 0;
}

static int kinibi_ioctl_open(struct kinibi *k, struct kinibi_client *c,
			     struct mc_ioctl_open_session *arg)
{
	struct kinibi_session *s;
	struct kinibi_object obj;
	int ret;

	if (arg->tci_len > KINIBI_MAX_TCI || !arg->tci != !arg->tci_len)
		return -EINVAL;

	s = kinibi_session_alloc(false);
	if (!s)
		return -ENOMEM;
	if (arg->tci) {
		s->tci = kinibi_buf_create(k, arg->tci, arg->tci_len,
					   MC_IO_MAP_INPUT | MC_IO_MAP_OUTPUT,
					   true);
		if (IS_ERR(s->tci)) {
			ret = PTR_ERR(s->tci);
			goto put;
		}
	}
	ret = kinibi_object_get(k, &arg->uuid, false, &obj);
	if (ret)
		goto put;
	ret = kinibi_open(k, c, s, &obj);
	if (!ret)
		arg->sid = s->sid;
	return ret;

put:
	kinibi_session_put(s);
	return ret;
}

static long kinibi_user_ioctl(struct file *file, unsigned int cmd,
			      unsigned long arg)
{
	struct kinibi_session *s __free(session) = NULL;
	struct kinibi_client *c = file->private_data;
	void __user *uarg = (void __user *)arg;
	struct kinibi *k = &kinibi;
	union {
		struct mc_ioctl_open_session open;
		struct mc_ioctl_wait wait;
		struct mc_ioctl_map map;
		struct mc_ioctl_geterr err;
		struct gp_return gp_ret;
		struct mc_ioctl_gp_register_shared_mem gp_mem;
		struct gp_shared_memory gp_release;
		struct mc_ioctl_gp_open_session gp_open;
		struct mc_ioctl_gp_invoke_command gp_invoke;
		u32 gp_sid;
	} *a __free(kfree) = NULL;
	int ret;

	/* The commands without a structure */
	switch (cmd) {
	case MC_IO_HAS_SESSIONS:
		return list_empty_careful(&c->sessions) ? 0 : -ENOTEMPTY;
	case MC_IO_CLOSE_SESSION:
		s = kinibi_session_find(c, false, arg, true);
		return s ? kinibi_close(k, no_free_ptr(s)) : -ENXIO;
	case MC_IO_NOTIFY:
		s = kinibi_session_find(c, false, arg, false);
		return s ? kinibi_notify(k, s->sid, ++s->count) : -ENXIO;
	case MC_IO_VERSION:
		return copy_to_user(uarg, &k->version, sizeof(k->version)) ?
		       -EFAULT : 0;
	}

	a = kzalloc_obj(*a);
	if (!a)
		return -ENOMEM;
	if (_IOC_SIZE(cmd) > sizeof(*a))
		return -ENOTTY;
	if (copy_from_user(a, uarg, _IOC_SIZE(cmd)))
		return -EFAULT;

	switch (cmd) {
	case MC_IO_OPEN_SESSION:
		ret = kinibi_ioctl_open(k, c, &a->open);
		break;
	case MC_IO_WAIT:
		s = kinibi_session_find(c, false, a->wait.sid, false);
		return s ? kinibi_wait(k, s, a->wait.timeout) : -ENXIO;
	case MC_IO_MAP:
		s = kinibi_session_find(c, false, a->map.sid, false);
		ret = s ? kinibi_map(k, s, &a->map.buf) : -ENXIO;
		break;
	case MC_IO_UNMAP:
		s = kinibi_session_find(c, false, a->map.sid, false);
		return s ? kinibi_unmap(k, s, &a->map.buf) : -ENXIO;
	case MC_IO_ERR:
		s = kinibi_session_find(c, false, a->err.sid, false);
		if (!s)
			return -ENXIO;
		scoped_guard(mutex, &k->sessions_lock)
			a->err.value = s->exit_code;
		ret = 0;
		break;
	case MC_IO_GP_INITIALIZE_CONTEXT:
		a->gp_ret.origin = GP_ORIGIN_TRUSTED_APP;
		a->gp_ret.value = 0;
		ret = 0;
		break;
	case MC_IO_GP_REGISTER_SHARED_MEM:
		ret = kinibi_shm_register(k, c, &a->gp_mem.memref);
		ret = kinibi_gp_ret(ret, &a->gp_mem.ret);
		break;
	case MC_IO_GP_RELEASE_SHARED_MEM:
		return kinibi_shm_release(c, &a->gp_release);
	case MC_IO_GP_OPEN_SESSION:
		ret = kinibi_gp_open(k, c, &a->gp_open);
		ret = kinibi_gp_ret(ret, &a->gp_open.ret);
		break;
	case MC_IO_GP_CLOSE_SESSION:
		s = kinibi_session_find(c, true, a->gp_sid, true);
		return s ? kinibi_gp_close(k, no_free_ptr(s)) : -ENXIO;
	case MC_IO_GP_INVOKE_COMMAND:
		s = kinibi_session_find(c, true, a->gp_invoke.session_id, false);
		ret = s ? kinibi_gp_invoke(k, c, s, &a->gp_invoke) : -ENXIO;
		ret = kinibi_gp_ret(ret, &a->gp_invoke.ret);
		break;
	default:
		return -ENOTTY;
	}

	/* The structures of the GlobalPlatform API also return errors */
	if ((!ret || ret == -ECHILD) && copy_to_user(uarg, a, _IOC_SIZE(cmd)))
		return -EFAULT;
	return ret;
}

static const struct file_operations kinibi_user_fops = {
	.owner = THIS_MODULE,
	.open = kinibi_user_open,
	.release = kinibi_user_release,
	.unlocked_ioctl = kinibi_user_ioctl,
};

static struct miscdevice kinibi_user = {
	.minor = MISC_DYNAMIC_MINOR,
	.name = "mobicore-user",
	.fops = &kinibi_user_fops,
};

static int kinibi_admin_open(struct inode *inode, struct file *file)
{
	struct kinibi *k = &kinibi;
	int ret;

	ret = kinibi_start(k);
	if (ret)
		return ret;

	guard(mutex)(&k->state_lock);
	if (k->admin)
		return -EBUSY;
	k->admin = kinibi_client_alloc();
	return k->admin ? 0 : -ENOMEM;
}

static int kinibi_admin_release(struct inode *inode, struct file *file)
{
	struct kinibi *k = &kinibi;
	struct kinibi_client *c;

	scoped_guard(mutex, &k->state_lock) {
		k->connected = false;
		c = k->admin;
	}
	wake_up_all(&k->request_wq);
	kinibi_client_free(k, c);
	scoped_guard(mutex, &k->state_lock)
		k->admin = NULL;
	return 0;
}

static int kinibi_get_request(struct kinibi *k, struct mc_admin_request __user *arg)
{
	int ret;

	WRITE_ONCE(k->connected, true);
	wake_up_all(&k->request_wq);
	do {
		ret = wait_event_interruptible(k->request_wq,
					       READ_ONCE(k->state) ==
					       REQUEST_POSTED);
		if (ret)
			return ret;
		guard(mutex)(&k->state_lock);
		if (k->state != REQUEST_POSTED)
			continue;
		if (copy_to_user(arg, &k->request, sizeof(k->request)))
			return -EFAULT;
		k->response.request_id = k->request.request_id++;
		k->state = REQUEST_TAKEN;
		return 0;
	} while (1);
}

static ssize_t kinibi_admin_write(struct file *file, const char __user *data,
				  size_t len, loff_t *off)
{
	struct mc_admin_response rsp;
	struct kinibi *k = &kinibi;

	guard(mutex)(&k->state_lock);
	switch (k->state) {
	case REQUEST_TAKEN:
		if (len < sizeof(rsp))
			return -EINVAL;
		if (copy_from_user(&rsp, data, sizeof(rsp)))
			return -EFAULT;
		if (rsp.request_id != k->response.request_id)
			return -EBADE;
		if (rsp.length > KINIBI_MAX_LEN)
			return -EINVAL;
		if (rsp.length) {
			k->data = vmalloc(rsp.length);
			if (!k->data)
				return -ENOMEM;
		}
		k->response = rsp;
		k->state = rsp.length ? REQUEST_DATA : REQUEST_DONE;
		len = sizeof(rsp);
		break;
	case REQUEST_DATA:
		if (len < k->response.length)
			return -EINVAL;
		len = k->response.length;
		if (copy_from_user(k->data, data, len))
			return -EFAULT;
		k->state = REQUEST_DONE;
		break;
	default:
		/* The client was killed */
		return -EPIPE;
	}
	wake_up_all(&k->request_wq);
	return len;
}

static long kinibi_admin_ioctl(struct file *file, unsigned int cmd,
			       unsigned long arg)
{
	void __user *uarg = (void __user *)arg;
	struct mc_admin_driver_info info;
	struct mc_admin_load_info load;
	struct kinibi *k = &kinibi;
	struct kinibi_session *s;
	struct kinibi_object obj;
	int ret;

	switch (cmd) {
	case MC_ADMIN_IO_GET_DRIVER_REQUEST:
		return kinibi_get_request(k, uarg);
	case MC_ADMIN_IO_GET_INFO:
		info.drv_version = MC_API_VERSION;
		info.initial_cmd_id = k->request.request_id;
		return copy_to_user(uarg, &info, sizeof(info)) ? -EFAULT : 0;
	case MC_ADMIN_IO_LOAD_DRIVER:
		if (copy_from_user(&load, uarg, sizeof(load)))
			return -EFAULT;
		s = kinibi_session_alloc(false);
		if (!s)
			return -ENOMEM;
		if (load.address)
			ret = kinibi_object_read(k, load.address, load.length,
						 &obj);
		else
			ret = kinibi_object_builtin(k, &load.uuid, &obj);
		if (ret) {
			kinibi_session_put(s);
			return ret;
		}
		return kinibi_open(k, k->admin, s, &obj);
	case MC_ADMIN_IO_LOAD_TOKEN: {
		union kinibi_mcp token = {};
		struct kinibi_buf *buf;

		if (copy_from_user(&load, uarg, sizeof(load)))
			return -EFAULT;
		buf = kinibi_buf_create(k, load.address, load.length,
					MC_IO_MAP_INPUT, true);
		if (IS_ERR(buf))
			return PTR_ERR(buf);
		token.token.id = MCP_LOAD_TOKEN;
		token.token.type = KINIBI_WSM_FFA;
		token.token.handle = buf->handle;
		token.token.offset = buf->offset;
		token.token.len = buf->len;
		scoped_guard(mutex, &k->mcp_lock)
			ret = kinibi_mcp(k, &token);
		kinibi_buf_free(k, buf);
		return ret;
	}
	default:
		return -ENOTTY;
	}
}

static const struct file_operations kinibi_admin_fops = {
	.owner = THIS_MODULE,
	.open = kinibi_admin_open,
	.release = kinibi_admin_release,
	.write = kinibi_admin_write,
	.unlocked_ioctl = kinibi_admin_ioctl,
};

static struct miscdevice kinibi_admin = {
	.minor = MISC_DYNAMIC_MINOR,
	.name = "mobicore",
	.fops = &kinibi_admin_fops,
};

static int kinibi_probe(struct ffa_device *ffa)
{
	struct kinibi *k = &kinibi;
	struct device_node *np __free(device_node) =
		of_find_compatible_node(NULL, NULL, "trustonic,mobicore");
	int ret, i;

	if (!np)
		return -ENODEV;
	k->irq = of_irq_get(np, 0);
	if (k->irq <= 0)
		return dev_err_probe(&ffa->dev, k->irq ?: -EINVAL,
				     "no interrupt\n");
	k->ffa = ffa;
	ffa->ops->msg_ops->mode_32bit_set(ffa);

	for_each_possible_cpu(i)
		mutex_init(&per_cpu(kinibi_call_lock, i));
	mutex_init(&k->start_lock);
	spin_lock_init(&k->time_lock);
	mutex_init(&k->tx_lock);
	init_waitqueue_head(&k->wq);
	mutex_init(&k->mcp_lock);
	init_completion(&k->mcp_done);
	mutex_init(&k->sessions_lock);
	INIT_LIST_HEAD(&k->sessions);
	for (i = 0; i < KINIBI_SLOTS; i++)
		init_completion(&k->slot_done[i]);
	mutex_init(&k->request_lock);
	mutex_init(&k->state_lock);
	init_waitqueue_head(&k->request_wq);
	k->request.request_id = 1;

	/* Nothing talks to Kinibi before somebody opens one of these */
	ret = misc_register(&kinibi_admin);
	if (ret)
		return ret;
	ret = misc_register(&kinibi_user);
	if (ret)
		misc_deregister(&kinibi_admin);
	return ret;
}

static const struct ffa_device_id kinibi_ids[] = {
	{ UUID_INIT(0x8bf0ccc3, 0x42a3, 0x5271,
		    0x86, 0x0d, 0x66, 0x58, 0x04, 0x69, 0x47, 0x9f) },
	{}
};
MODULE_DEVICE_TABLE(arm_ffa, kinibi_ids);

static struct ffa_driver kinibi_driver = {
	.name = "kinibi",
	.probe = kinibi_probe,
	.id_table = kinibi_ids,
	.driver.suppress_bind_attrs = true,
};

/* No exit: Kinibi keeps the shared memory until the system goes down */
static int __init kinibi_init(void)
{
	return ffa_register(&kinibi_driver);
}
module_init(kinibi_init);

MODULE_DESCRIPTION("Trustonic Kinibi TEE driver");
MODULE_LICENSE("GPL");
