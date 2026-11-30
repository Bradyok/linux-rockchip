/* SPDX-License-Identifier: GPL-2.0 WITH Linux-syscall-note */
/*
 * Copyright (C) 2026 Olympian LED, Inc.
 *
 * /dev/clt_led: the frame source of the Colorlight C3 Pro LED mode (CONFIG_STMMAC_CLT_LED).
 *
 * The GMAC sends the LED wall straight out of two frame buffers, alternately, one per frame;
 * the TX interrupt at the end of each frame is the frame clock. A player:
 *
 *   1. CLT_LED_IOC_INFO for the layout;
 *   2. mmap()s both buffers: offset 0 is buffer 0, offset info.fb_size is buffer 1;
 *   3. read()s (or poll()s) one struct clt_led_vsync per frame; `sending` is the buffer the DMA
 *      is sending now, so the picture for the next frame goes into the other one.
 *
 * Buffer layout: info.height_segmented slots, slot k at byte k * info.stride * 3. Slot k is
 * line k / info.segments, piece k % info.segments when info.width_segmented < info.width
 * (a line wider than 672 pixels is sent in `segments` pieces), else line k. The first
 * info.header_bytes (21) bytes of a slot are the row packet's header, written by the kernel at
 * ifup: never write them. The piece's pixels follow, 3 bytes each, sent verbatim (the byte
 * order the receiver cards expect is whatever the stock compositor wrote).
 * The last piece of a line carries real_width - width +
 * width_segmented pixels (clt_led module parameters width and realdim).
 */
#ifndef _UAPI_LINUX_CLT_LED_H
#define _UAPI_LINUX_CLT_LED_H

#include <linux/ioctl.h>
#include <linux/types.h>

struct clt_led_info {
	__u32 fb_size;		/* bytes per frame buffer (buffer 1 is at this mmap offset) */
	__u32 width;		/* the geometry clt_led handed over at load */
	__u32 height;
	__u32 segments;
	__u32 fps;
	__u32 width_segmented;	/* pixels in one slot */
	__u32 height_segmented;	/* slots per buffer */
	__u32 stride;		/* slot pitch in pixels: stride * 3 bytes */
	__u32 header_bytes;	/* 21 */
	__u32 ring_size;	/* descriptors per TX ring, 0 when no LED ring set is allocated */
	__u32 active;		/* 1 while the LED mode owns the TX DMA */
	__u32 reserved[5];
};

struct clt_led_vsync {
	__u64 timestamp_ns;	/* CLOCK_MONOTONIC of the end-of-frame TX interrupt */
	__u32 sequence;		/* frames finished since boot */
	__u32 sending;		/* the buffer the DMA is sending now: 0 or 1 */
};

#define CLT_LED_IOC_MAGIC	'L'
#define CLT_LED_IOC_INFO	_IOR(CLT_LED_IOC_MAGIC, 0, struct clt_led_info)

#endif /* _UAPI_LINUX_CLT_LED_H */
