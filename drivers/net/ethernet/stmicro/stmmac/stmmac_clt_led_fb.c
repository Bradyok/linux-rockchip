// SPDX-License-Identifier: GPL-2.0-only
/*
 * Copyright (C) 2026 Olympian LED, Inc.
 *
 * /dev/clt_led: the NovaOS frame source for the Colorlight C3 Pro LED mode (stmmac_clt_led.c).
 *
 * On the stock C3 Pro the two frame buffers were GEM objects of the Rockchip DRM driver
 * (clt_rk_obj0/1, allocated by rockchip_gem_create_object while rockchip_drm_fbdev_create set
 * up the fbdev), Android's compositor rendered into them, and the frame clock reached it as a
 * DRM vblank (clt_send_vsync -> drm_crtc_handle_vblank, on a VOP CRTC clt_enable_crtc forced on
 * without a display). NovaOS has no compositor and its player does not render through that
 * VOP, so the buffers are plain coherent DMA memory of the GMAC, and this character device gives
 * the player the same three things: the buffers (mmap), the frame clock with the buffer being
 * sent (read/poll), and the layout (ioctl). include/uapi/linux/clt_led.h documents the ABI.
 */

#include <linux/fs.h>
#include <linux/miscdevice.h>
#include <linux/mm.h>
#include <linux/module.h>
#include <linux/poll.h>
#include <linux/slab.h>
#include <linux/uaccess.h>
#include <uapi/linux/clt_led.h>
#include "stmmac.h"
#include "stmmac_clt_led.h"

struct clt_led_file {
	struct stmmac_clt_led *led;
	u32 seen;		/* the last sequence this reader was given */
};

static int clt_led_fb_open(struct inode *inode, struct file *file)
{
	struct miscdevice *misc = file->private_data;
	struct stmmac_clt_led *led = container_of(misc, struct stmmac_clt_led, misc);
	struct clt_led_file *cf;

	cf = kzalloc(sizeof(*cf), GFP_KERNEL);
	if (!cf)
		return -ENOMEM;
	cf->led = led;
	cf->seen = READ_ONCE(led->vsync_seq);
	file->private_data = cf;
	return stream_open(inode, file);
}

static int clt_led_fb_release(struct inode *inode, struct file *file)
{
	kfree(file->private_data);
	return 0;
}

/* one struct clt_led_vsync per finished frame; blocks until the next one */
static ssize_t clt_led_fb_read(struct file *file, char __user *buf, size_t count, loff_t *ppos)
{
	struct clt_led_file *cf = file->private_data;
	struct stmmac_clt_led *led = cf->led;
	struct clt_led_vsync ev = {};
	u32 seq;
	int ret;

	if (count < sizeof(ev))
		return -EINVAL;
	if (READ_ONCE(led->vsync_seq) == cf->seen) {
		if (file->f_flags & O_NONBLOCK)
			return -EAGAIN;
		ret = wait_event_interruptible(led->vsync_wait,
					       READ_ONCE(led->vsync_seq) != cf->seen);
		if (ret)
			return ret;
	}
	seq = READ_ONCE(led->vsync_seq);
	smp_rmb();	/* pairs with clt_send_vsync()'s smp_wmb() */
	ev.timestamp_ns = READ_ONCE(led->vsync_ts);
	ev.sending = READ_ONCE(led->vsync_sending);
	ev.sequence = seq;
	cf->seen = seq;
	if (copy_to_user(buf, &ev, sizeof(ev)))
		return -EFAULT;
	return sizeof(ev);
}

static __poll_t clt_led_fb_poll(struct file *file, poll_table *wait)
{
	struct clt_led_file *cf = file->private_data;

	poll_wait(file, &cf->led->vsync_wait, wait);
	return READ_ONCE(cf->led->vsync_seq) != cf->seen ? EPOLLIN | EPOLLRDNORM : 0;
}

/* offset 0: buffer 0 (ring B, stock clt_rk_obj0); offset fb_size: buffer 1 (ring A, clt_rk_obj1) */
static int clt_led_fb_mmap(struct file *file, struct vm_area_struct *vma)
{
	struct clt_led_file *cf = file->private_data;
	struct stmmac_clt_led *led = cf->led;
	unsigned long off = vma->vm_pgoff << PAGE_SHIFT;
	int idx;

	if (off == 0)
		idx = 0;
	else if (off == led->fb_size)
		idx = 1;
	else
		return -EINVAL;
	if (vma->vm_end - vma->vm_start > led->fb_size)
		return -EINVAL;
	vma->vm_pgoff = 0;
	return dma_mmap_coherent(led->priv->device, vma, led->fb[idx].virt, led->fb[idx].dma,
				 led->fb_size);
}

static long clt_led_fb_ioctl(struct file *file, unsigned int cmd, unsigned long arg)
{
	struct clt_led_file *cf = file->private_data;
	struct stmmac_clt_led *led = cf->led;
	struct clt_led_info info = {};

	if (cmd != CLT_LED_IOC_INFO)
		return -ENOTTY;
	info.fb_size = led->fb_size;
	info.width = led->width;
	info.height = led->height;
	info.segments = led->segments;
	info.fps = led->fps;
	info.width_segmented = led->width_segmented;
	info.height_segmented = led->height_segmented;
	info.stride = led->stride;
	info.header_bytes = 21;
	info.ring_size = READ_ONCE(led->active) ? led->ring_size : 0;
	info.active = READ_ONCE(led->active);
	if (copy_to_user((void __user *)arg, &info, sizeof(info)))
		return -EFAULT;
	return 0;
}

static const struct file_operations clt_led_fb_fops = {
	.owner = THIS_MODULE,
	.open = clt_led_fb_open,
	.release = clt_led_fb_release,
	.read = clt_led_fb_read,
	.poll = clt_led_fb_poll,
	.mmap = clt_led_fb_mmap,
	.unlocked_ioctl = clt_led_fb_ioctl,
	.compat_ioctl = compat_ptr_ioctl,
};

static void clt_led_fb_unregister(void *data)
{
	misc_deregister(data);
}

/* From stmmac_clt_led_probe(): the device lives as long as the MAC is bound. An mmap() still
 * open when the MAC is unbound is not supported (the buffers are devres memory of the MAC). */
int stmmac_clt_led_fb_register(struct stmmac_clt_led *led)
{
	int ret;

	led->misc.minor = MISC_DYNAMIC_MINOR;
	led->misc.name = "clt_led";
	led->misc.fops = &clt_led_fb_fops;
	led->misc.mode = 0660;
	ret = misc_register(&led->misc);
	if (ret)
		return ret;
	return devm_add_action_or_reset(led->priv->device, clt_led_fb_unregister, &led->misc);
}
