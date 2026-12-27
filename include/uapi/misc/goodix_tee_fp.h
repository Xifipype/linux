/* SPDX-License-Identifier: GPL-2.0-only WITH Linux-syscall-note */
/*
 * Goodix fingerprint sensors behind a trusted application
 *
 * The numbers are the ones of the driver the vendor library was built for.
 * read() returns one byte per interrupt of the sensor, poll() waits for it.
 */
#ifndef _UAPI_MISC_GOODIX_TEE_FP_H
#define _UAPI_MISC_GOODIX_TEE_FP_H

#include <linux/ioctl.h>
#include <linux/types.h>

#define GF_IOC_RESET		_IO('g', 2)
#define GF_IOC_ENABLE_IRQ	_IO('g', 3)
#define GF_IOC_DISABLE_IRQ	_IO('g', 4)
#define GF_IOC_ENABLE_SPI_CLK	_IOW('g', 5, __u32)
#define GF_IOC_DISABLE_SPI_CLK	_IO('g', 6)
#define GF_IOC_ENABLE_POWER	_IO('g', 7)
#define GF_IOC_DISABLE_POWER	_IO('g', 8)

#endif
