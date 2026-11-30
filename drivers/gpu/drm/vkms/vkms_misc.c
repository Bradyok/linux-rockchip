// SPDX-License-Identifier: GPL-2.0+
/*
 * Copyright (C) 2026 Olympian LED, Inc.
 *
 * /dev/vkms_misc -- the frame hand-off NovaStar added to vkms in the V-series stock kernel.
 *
 * Transcribed from the stock V12 V1.4.1 kernel Image (Linux 4.19.193, vkms built in),
 * symbolised with vmlinux-to-elf (base 0xffffff8008080000). Every function below names the
 * vendor function and address it reproduces; the <%s><%d> log lines print the vendor's own
 * function names and source line numbers, so a NovaOS dmesg reads like the stock one
 * (stock: "DEBUG:<vkms_misc_open><154>:[zmh]vkms misc[vkms_misc] open",
 * in a VX1000 Pro's boot log).
 *
 * The flow: every legacy page flip on the vkms CRTC copies the flipped framebuffer into one
 * of two 8 MiB buffers (vkms_write_buf, called from drm_atomic_helper_page_flip_zmh in
 * vkms_crtc.c); a reader select()s on /dev/vkms_misc and read()s the newest complete frame.
 * The reader is libhal_bsp hal_vkms_read_frame @ 0x14a9fc (select() with a 50 ms timeout,
 * then read() of the caller's width*height*bytes; "read prime_fd failed" hal_vkms.c:0xc5),
 * after hal_vkms_init @ 0x14a64c opened /dev/dri/card2 and /dev/vkms_misc O_RDWR
 * (hal_vkms.c:0x5f / 0x66). The frame comes from the stock OSD (kvosd, eglfs on card2).
 */

#include <linux/fs.h>
#include <linux/miscdevice.h>
#include <linux/module.h>
#include <linux/poll.h>
#include <linux/scatterlist.h>
#include <linux/uaccess.h>
#include <linux/vmalloc.h>

#include "vkms_drv.h"

/*
 * The vendor's log lines: printk() with no level, "<TAG>:<function><line>:" in front
 * (e.g. "ERROR:<%s><%d>:[zmh]: no read buffer\n" @ 0xffffff80091354d9). The line is the
 * vendor's __LINE__, passed as the literal each call site uses in the Image.
 */
#define VKMS_MISC_LOG(tag, line, fmt, ...) \
	printk(tag ":<%s><%d>:" fmt, __func__, line, ##__VA_ARGS__)

/*
 * vkms_get_wr_buf -- inlined into vkms_write_buf @ 0xffffff800862bf1c +0x2c..+0xc8 (its name is
 * the __func__ of the log at +0x88, @ 0xffffff8008e8e5e9). Takes the write buffer; when the
 * reader holds it, switches to the other one.
 */
static struct vkms_frame_buf *vkms_get_wr_buf(struct vkms_misc *vkms_misc)
{
	struct vkms_frame_buf *wr_buf;
	unsigned long flags;
	u8 index;

	spin_lock_irqsave(&vkms_misc->frame_lock, flags);
	index = vkms_misc->wr_index;
	if (vkms_misc->frame_buf[index].busy) {			/* +0x44 */
		index = 1 - index;
		vkms_misc->wr_index = index;			/* +0x58 */
		if (vkms_misc->frame_buf[index].busy) {		/* +0x6c */
			spin_unlock_irqrestore(&vkms_misc->frame_lock, flags);
			VKMS_MISC_LOG("ERROR", 48, "[zmh]: no write buffer, error\n");
			return NULL;
		}
	}
	wr_buf = &vkms_misc->frame_buf[index];
	wr_buf->busy = true;					/* +0xc0 */
	spin_unlock_irqrestore(&vkms_misc->frame_lock, flags);

	return wr_buf;
}

/*
 * vkms_complete_wr_buf -- inlined into vkms_write_buf +0xe8..+0x174 (__func__
 * @ 0xffffff8008e8e5f9). Publishes the written buffer and moves the writer to the other one;
 * when the other one still holds an unread frame, the newer frame replaces it as the read
 * buffer and the old one is dropped.
 */
static void vkms_complete_wr_buf(struct vkms_misc *vkms_misc)
{
	unsigned long flags;
	u8 index, other;

	spin_lock_irqsave(&vkms_misc->frame_lock, flags);
	index = vkms_misc->wr_index;
	vkms_misc->frame_buf[index].valid = true;		/* +0x110: strh 0x0001 */
	vkms_misc->frame_buf[index].busy = false;
	other = 1 - index;
	vkms_misc->wr_index = other;				/* +0x11c */
	if (!vkms_misc->frame_buf[other].busy && vkms_misc->frame_buf[other].valid) {
		vkms_misc->rd_index = index;			/* +0x130 */
		vkms_misc->frame_buf[other].valid = false;	/* +0x138 */
		VKMS_MISC_LOG("RUN", 72, "[zmh]: no read operate, set buf invalid(index=%d)\n",
			      other);
	}
	wake_up(&vkms_misc->frame_wq);				/* +0x164: __wake_up(wq, 3, 1, NULL) */
	spin_unlock_irqrestore(&vkms_misc->frame_lock, flags);
}

/*
 * vkms_get_rd_buf -- inlined into vkms_misc_read_dmabuf @ 0xffffff800862bd1c +0x80..+0x10c
 * (__func__ @ 0xffffff8008e8e5d9). Takes the read buffer if it holds a complete frame.
 */
static struct vkms_frame_buf *vkms_get_rd_buf(struct vkms_misc *vkms_misc)
{
	struct vkms_frame_buf *rd_buf;
	unsigned long flags;

	spin_lock_irqsave(&vkms_misc->frame_lock, flags);
	rd_buf = &vkms_misc->frame_buf[vkms_misc->rd_index];
	if (rd_buf->busy) {					/* +0xa4 */
		spin_unlock_irqrestore(&vkms_misc->frame_lock, flags);
		VKMS_MISC_LOG("ERROR", 86, "[zmh]: no read buffer\n");
		return NULL;
	}
	if (!rd_buf->valid) {					/* +0xd4 */
		spin_unlock_irqrestore(&vkms_misc->frame_lock, flags);
		VKMS_MISC_LOG("ERROR", 91, "[zmh]: no read valid buffer\n");
		return NULL;
	}
	rd_buf->busy = true;					/* +0x104 */
	spin_unlock_irqrestore(&vkms_misc->frame_lock, flags);

	return rd_buf;
}

/*
 * vkms_get_rd_buf_state @ 0xffffff800862bc00: 0 when the read buffer holds a complete frame
 * nobody is using, -1 otherwise.
 */
static int vkms_get_rd_buf_state(struct vkms_misc *vkms_misc)
{
	struct vkms_frame_buf *rd_buf;
	unsigned long flags;
	int ret = -1;

	spin_lock_irqsave(&vkms_misc->frame_lock, flags);
	rd_buf = &vkms_misc->frame_buf[vkms_misc->rd_index];
	if (!rd_buf->busy && rd_buf->valid)
		ret = 0;
	spin_unlock_irqrestore(&vkms_misc->frame_lock, flags);

	return ret;
}

/*
 * vkms_misc_poll @ 0xffffff800862bc68. Readable (0x41 = EPOLLIN | EPOLLRDNORM) when a frame
 * is waiting; otherwise queue on frame_wq and test once more. A NULL argument returns
 * -EINVAL as the poll mask, as the vendor does (+0x5c).
 */
static __poll_t vkms_misc_poll(struct file *file, poll_table *wait)
{
	struct vkms_misc *vkms_misc = file ? file->private_data : NULL;

	if (!vkms_misc || !file || !wait) {
		VKMS_MISC_LOG("ERROR", 180,
			      "para is NULL, vkms_misc=%lu, file=%lu, wait=%lu.\n",
			      (unsigned long)vkms_misc, (unsigned long)file,
			      (unsigned long)wait);
		return (__force __poll_t)-EINVAL;
	}

	if (vkms_get_rd_buf_state(vkms_misc) == 0)		/* +0x74 */
		return EPOLLIN | EPOLLRDNORM;

	poll_wait(file, &vkms_misc->frame_wq, wait);		/* +0x7c..+0x94 */

	if (vkms_get_rd_buf_state(vkms_misc) == 0)		/* +0x9c */
		return EPOLLIN | EPOLLRDNORM;

	return 0;
}

/*
 * vkms_misc_read_dmabuf @ 0xffffff800862bd1c. Copies the newest complete frame (at most
 * VKMS_MISC_FRAME_BUF_SIZE bytes, +0x114) and hands the buffer back. Returns the byte
 * count, or 0 on every failure. *pos is only checked for NULL, never advanced (+0x3c).
 */
static ssize_t vkms_misc_read_dmabuf(struct file *file, char __user *buf, size_t len,
				     loff_t *pos)
{
	struct vkms_misc *vkms_misc = file ? file->private_data : NULL;
	struct vkms_frame_buf *rd_buf;
	unsigned long flags;

	if (!vkms_misc || !file || !pos || !len) {
		VKMS_MISC_LOG("ERROR", 204,
			      "%s: para is NULL, vkms_misc=%lu, file=%lu, pos=%lu, len=%lu\n",
			      __func__, (unsigned long)vkms_misc, (unsigned long)file,
			      (unsigned long)pos, (unsigned long)len);
		return 0;
	}

	rd_buf = vkms_get_rd_buf(vkms_misc);
	if (!rd_buf)
		return 0;

	if (len > VKMS_MISC_FRAME_BUF_SIZE)			/* +0x114..+0x11c */
		len = VKMS_MISC_FRAME_BUF_SIZE;

	/*
	 * +0x160..+0x184: on a failed copy the vendor returns with the buffer still marked
	 * busy, exactly as here.
	 */
	if (copy_to_user(buf, rd_buf->data, len)) {
		VKMS_MISC_LOG("ERROR", 215,
			      "vkms_misc %s: frame buffer copy_to_user len(%lu) fail!\n",
			      vkms_misc->misc.name, (unsigned long)len);
		return 0;
	}

	/* +0x1b8..+0x1e4: release the read buffer and move to the other one. */
	spin_lock_irqsave(&vkms_misc->frame_lock, flags);
	vkms_misc->frame_buf[vkms_misc->rd_index].valid = false;
	vkms_misc->frame_buf[vkms_misc->rd_index].busy = false;
	vkms_misc->rd_index = 1 - vkms_misc->rd_index;
	spin_unlock_irqrestore(&vkms_misc->frame_lock, flags);

	return len;
}

/*
 * vkms_misc_open @ 0xffffff8008d8dee0: one opener at a time. A second open returns -1,
 * which userspace sees as EPERM -- the errno hal_vkms_init names in its failure log
 * ("failed to open /dev/vkms_misc, ret=%d(EPERM == 1)", hal_vkms.c:0x66).
 */
static int vkms_misc_open(struct inode *inode, struct file *file)
{
	struct vkms_misc *vkms_misc = file->private_data;	/* set by misc_open() */

	if (vkms_misc->opened) {
		VKMS_MISC_LOG("ERROR", 150,
			      "[zmh]vkms misc[%s] has been openned, open failed.\n",
			      vkms_misc->misc.name);
		return -EPERM;
	}
	vkms_misc->opened = true;
	VKMS_MISC_LOG("DEBUG", 154, "[zmh]vkms misc[%s] open\n", vkms_misc->misc.name);

	return 0;
}

/* vkms_misc_release @ 0xffffff8008d8de94 */
static int vkms_misc_release(struct inode *inode, struct file *file)
{
	struct vkms_misc *vkms_misc = file->private_data;

	VKMS_MISC_LOG("DEBUG", 162, "[zmh]vkms misc[%s] release\n", vkms_misc->misc.name);
	vkms_misc->opened = false;

	return 0;
}

/*
 * The vendor's file_operations @ 0xffffff80094c33e0: read, poll, open and release only
 * (+0x10, +0x40, +0x68, +0x78). .owner is NULL in the built-in stock driver; THIS_MODULE
 * is the same NULL when built in and pins the module when built as one.
 */
static const struct file_operations vkms_misc_fops = {
	.owner		= THIS_MODULE,
	.read		= vkms_misc_read_dmabuf,
	.poll		= vkms_misc_poll,
	.open		= vkms_misc_open,
	.release	= vkms_misc_release,
};

/*
 * vkms_write_buf @ 0xffffff800862bf1c: copy one flipped framebuffer (its scatter list,
 * @size bytes) into the write buffer and publish it. Always returns 0.
 */
int vkms_write_buf(struct vkms_misc *vkms_misc, struct sg_table *sgt, size_t size)
{
	struct vkms_frame_buf *wr_buf;

	wr_buf = vkms_get_wr_buf(vkms_misc);
	if (!wr_buf || !wr_buf->data)				/* +0xcc, +0xd4 */
		return 0;

	/*
	 * +0xd8..+0xe4: sg_copy_to_buffer(sgt->sgl, sgt->nents, buf, size). The vendor copies
	 * a table it has just built from the object's pages, where nents == orig_nents; the
	 * CPU walk is over orig_nents, which is also right for an imported (DMA-mapped)
	 * table. The vendor passes the whole GEM object size, which overruns its 8 MiB buffer
	 * for any framebuffer object larger than 8 MiB; the copy stops at the buffer's end.
	 */
	sg_copy_to_buffer(sgt->sgl, sgt->orig_nents, wr_buf->data,
			  min_t(size_t, size, VKMS_MISC_FRAME_BUF_SIZE));

	vkms_complete_wr_buf(vkms_misc);

	return 0;
}

/*
 * vkms_misc_init @ 0xffffff800862c094, called at the end of vkms_output_init. Returns 0 or
 * -1; the caller only logs a failure.
 *
 * The vendor clears the buffer states and vmallocs both buffers while holding frame_lock
 * with interrupts off (+0x88..+0x10c) -- vmalloc sleeps, and its first failure path returns
 * with the lock still held. Nothing can reach the buffers before misc_register() publishes
 * the device, so the port does the same steps in the same order without holding the lock.
 */
int vkms_misc_init(struct vkms_misc *vkms_misc)
{
	if (!vkms_misc) {
		VKMS_MISC_LOG("ERROR", 235, "para vkms_misc is NULL.\n");
		return 0;
	}

	init_waitqueue_head(&vkms_misc->frame_wq);		/* +0x68 */
	spin_lock_init(&vkms_misc->frame_lock);			/* +0x80 */

	vkms_misc->frame_buf[0].valid = false;			/* +0x8c */
	vkms_misc->frame_buf[0].busy = false;
	vkms_misc->frame_buf[0].data = vmalloc(VKMS_MISC_FRAME_BUF_SIZE);
	if (!vkms_misc->frame_buf[0].data) {
		VKMS_MISC_LOG("ERROR", 246, "frame_buffer1 malloc failed.\n");
		return -1;
	}

	vkms_misc->frame_buf[1].valid = false;			/* +0xc8 */
	vkms_misc->frame_buf[1].busy = false;
	vkms_misc->frame_buf[1].data = vmalloc(VKMS_MISC_FRAME_BUF_SIZE);
	if (!vkms_misc->frame_buf[1].data) {
		/* the vendor logs the same "frame_buffer1" text here (+0xf0..+0xf4) */
		VKMS_MISC_LOG("ERROR", 254, "frame_buffer1 malloc failed.\n");
		goto err_buf0;
	}

	vkms_misc->opened = false;				/* +0x114 */
	vkms_misc->misc.name = "vkms_misc";			/* +0x118..+0x120 */
	vkms_misc->misc.minor = MISC_DYNAMIC_MINOR;		/* +0x124..+0x128: 255 */
	vkms_misc->misc.fops = &vkms_misc_fops;			/* +0x12c..+0x134 */
	if (misc_register(&vkms_misc->misc)) {			/* +0x13c */
		VKMS_MISC_LOG("ERROR", 267, "Can't register misc device %s.\n",
			      vkms_misc->misc.name);
		vfree(vkms_misc->frame_buf[1].data);
		vkms_misc->frame_buf[1].data = NULL;
		goto err_buf0;
	}

	return 0;

err_buf0:
	vfree(vkms_misc->frame_buf[0].data);
	vkms_misc->frame_buf[0].data = NULL;
	return -1;
}

/*
 * Not in the stock Image: the vendor's vkms is built in and never torn down, so its
 * vkms_release @ 0xffffff800862af70 has no misc teardown. This port can be a module, and a
 * misc device left registered after the module is gone points at freed code, so the
 * device is removed (and its buffers freed) before the DRM device goes away. A device whose
 * vkms_misc_init failed has no buffers and was never registered.
 */
void vkms_misc_deinit(struct vkms_misc *vkms_misc)
{
	if (!vkms_misc->frame_buf[0].data)
		return;

	misc_deregister(&vkms_misc->misc);
	vfree(vkms_misc->frame_buf[1].data);
	vkms_misc->frame_buf[1].data = NULL;
	vfree(vkms_misc->frame_buf[0].data);
	vkms_misc->frame_buf[0].data = NULL;
}
