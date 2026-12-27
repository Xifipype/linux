/* SPDX-License-Identifier: GPL-2.0-only WITH Linux-syscall-note */
/*
 * Interface of the Trustonic Kinibi (MobiCore) driver
 *
 * This is version 10.0 of the interface of the Trustonic downstream driver, as
 * the mcDriverDaemon and the client library in the vendor partition of a phone
 * use it. Not implemented are MC_IO_OPEN_TRUSTLET (1) and the cancellation of
 * a GlobalPlatform operation (27).
 *
 * Copyright (c) 2013-2023 TRUSTONIC LIMITED
 */
#ifndef _UAPI_LINUX_KINIBI_H
#define _UAPI_LINUX_KINIBI_H

#include <linux/ioctl.h>
#include <linux/types.h>

#define MC_API_VERSION		(10 << 16)
#define MC_MAP_MAX		4

/* mc_ioctl_buffer.flags, gp_shared_memory.flags */
#define MC_IO_MAP_INPUT		(1 << 0)
#define MC_IO_MAP_OUTPUT	(1 << 1)

/* The UUID in the byte order of its string */
struct mc_uuid_t {
	__u8 value[16];
};

struct mc_identity {
	__u32 login_type;		/* only 0, public */
	__u8 login_data[16];
};

struct mc_ioctl_open_session {
	struct mc_uuid_t uuid;
	__u32 is_gp_uuid;
	__u32 sid;			/* out */
	__u64 tci;			/* buffer shared with the application */
	__u32 tci_len;
	struct mc_identity identity;
};

struct mc_ioctl_wait {
	__u32 sid;
	__s32 timeout;			/* ms, negative: forever */
};

struct mc_ioctl_buffer {
	__u64 va;
	__u32 len;
	__u64 sva;			/* out: address in the application */
	__u32 flags;
	__u64 tag;
	__u64 handle;
};

struct mc_ioctl_map {
	__u32 sid;
	struct mc_ioctl_buffer buf;
};

struct mc_ioctl_geterr {
	__u32 sid;
	__s32 value;
};

struct mc_version_info {
	char product_id[64];
	__u32 version_mci;
	__u32 version_so;
	__u32 version_mclf;
	__u32 version_container;
	__u32 version_mc_config;
	__u32 version_tl_api;
	__u32 version_dr_api;
	__u32 version_nwd;
};

/* GlobalPlatform TEE client API */
struct gp_shared_memory {
	__u64 buffer;
	__u64 size;
	__u32 flags;
	__u64 tag;
	__u64 handle;
};

union gp_param {
	struct {
		struct gp_shared_memory parent;
		__u64 size;
		__u64 offset;
	} memref;
	struct {
		__u32 a;
		__u32 b;
	} value;
};

struct gp_operation {
	__u32 started;
	__u32 param_types;
	union gp_param params[4];
};

struct gp_return {
	__u32 origin;
	__u32 value;
};

struct mc_ioctl_gp_register_shared_mem {
	struct gp_shared_memory memref;
	struct gp_return ret;
};

struct mc_ioctl_gp_open_session {
	struct mc_uuid_t uuid;
	__u64 ta;			/* 0: ask the daemon */
	__u32 ta_len;
	struct mc_identity identity;
	struct gp_operation operation;
	struct gp_return ret;
	__u32 session_id;
};

struct mc_ioctl_gp_invoke_command {
	struct gp_operation operation;
	__u32 session_id;
	__u32 command_id;
	struct gp_return ret;
};

/* /dev/mobicore-user */
#define MC_IO_OPEN_SESSION	_IOWR('M', 0, struct mc_ioctl_open_session)
#define MC_IO_CLOSE_SESSION	_IO('M', 2)
#define MC_IO_NOTIFY		_IO('M', 3)
#define MC_IO_WAIT		_IOW('M', 4, struct mc_ioctl_wait)
#define MC_IO_MAP		_IOWR('M', 5, struct mc_ioctl_map)
#define MC_IO_UNMAP		_IOW('M', 6, struct mc_ioctl_map)
#define MC_IO_ERR		_IOWR('M', 7, struct mc_ioctl_geterr)
#define MC_IO_HAS_SESSIONS	_IO('M', 8)
#define MC_IO_VERSION		_IOR('M', 9, struct mc_version_info)
#define MC_IO_GP_INITIALIZE_CONTEXT	_IOWR('M', 20, struct gp_return)
#define MC_IO_GP_REGISTER_SHARED_MEM	\
	_IOWR('M', 21, struct mc_ioctl_gp_register_shared_mem)
#define MC_IO_GP_RELEASE_SHARED_MEM	_IOW('M', 23, struct gp_shared_memory)
#define MC_IO_GP_OPEN_SESSION	_IOWR('M', 24, struct mc_ioctl_gp_open_session)
#define MC_IO_GP_CLOSE_SESSION	_IOW('M', 25, __u32)
#define MC_IO_GP_INVOKE_COMMAND	\
	_IOWR('M', 26, struct mc_ioctl_gp_invoke_command)

/*
 * /dev/mobicore: the daemon waits here for requests of the driver and answers
 * with a write() of a struct mc_admin_response, followed by a write() of
 * response.length bytes of data.
 */
#define MC_DRV_GET_TRUSTLET	4

struct mc_admin_request {
	__u32 request_id;
	__u32 command;
	struct mc_uuid_t uuid;
	__u32 is_gp;
};

struct mc_admin_response {
	__u32 request_id;
	__u32 error_no;
	__u32 service_type;
	__u32 length;
};

struct mc_admin_driver_info {
	__u32 drv_version;
	__u32 initial_cmd_id;
};

struct mc_admin_load_info {
	__u64 address;
	__u32 length;
	struct mc_uuid_t uuid;
};

#define MC_ADMIN_IO_GET_DRIVER_REQUEST	_IOR('M', 0, struct mc_admin_request)
#define MC_ADMIN_IO_GET_INFO	_IOR('M', 1, struct mc_admin_driver_info)
#define MC_ADMIN_IO_LOAD_DRIVER	_IOW('M', 2, struct mc_admin_load_info)
#define MC_ADMIN_IO_LOAD_TOKEN	_IOW('M', 3, struct mc_admin_load_info)

#endif
