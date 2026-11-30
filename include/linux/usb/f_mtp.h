/* SPDX-License-Identifier: GPL-2.0 */
/*
 * Gadget Function Driver for MTP
 *
 * Copyright (C) 2010 Google, Inc.
 * Author: Mike Lockwood <lockwood@android.com>
 *
 * This software is licensed under the terms of the GNU General Public
 * License version 2, as published by the Free Software Foundation, and
 * may be copied, distributed, and modified under those terms.
 *
 * This program is distributed in the hope that it will be useful,
 * but WITHOUT ANY WARRANTY; without even the implied warranty of
 * MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
 * GNU General Public License for more details.
 *
 */

#ifndef __LINUX_USB_F_MTP_H
#define __LINUX_USB_F_MTP_H

#include <uapi/linux/usb/f_mtp.h>

#ifdef CONFIG_COMPAT
#include <linux/compat.h>

/*
 * From the 4.4 include/uapi/linux/usb/f_mtp.h (see the uapi header): the stock
 * mtp_ioctl takes 0x40084d03, _IOW('M', 3, struct mtp_event_32).
 */
struct mtp_event_32 {
	/* size of the event */
	compat_size_t	length;
	/* event data to send */
	compat_uptr_t	data;
};

#define MTP_SEND_EVENT_32          _IOW('M', 3, struct mtp_event_32)
#endif

#endif /* __LINUX_USB_F_MTP_H */
