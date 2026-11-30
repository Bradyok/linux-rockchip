// SPDX-License-Identifier: GPL-2.0
/*
 * Copyright (C) 2026 Olympian LED, Inc.
 *
 * clt_led: the Colorlight C3 Pro receiver-card packet engine (NovaOS, Rockchip 6.12 BSP).
 *
 * This is the stock /vendor/lib/modules/lp855x_bl.ko of the C3 Pro (firmware 1.71.2; the
 * backlight-driver name is a leftover, the module is the LED sender), ported function by
 * function. It builds the receiver-card packets into the two TX descriptor rings of the GMAC's
 * LED mode (stmmac_clt_led.c, CONFIG_STMMAC_CLT_LED) and flips between them from the TX DMA
 * interrupt. Read from the stock module's code, disassembly with relocations and DWARF,
 * with the data read out of the
 * .ko itself (.data initial values, .rodata+0x40 detect body, .modinfo, __param).
 *
 *   change_own_p                          @ .text 0x0000  (a no-op)
 *   sysfs_demo_store_detect_fb            @ .text 0x0004
 *   sysfs_demo_store_node_detect_receiver @ .text 0x0060
 *   sysfs_demo_store_node_two             @ .text 0x00b8
 *   sysfs_demo_store_node_one             @ .text 0x0198
 *   change_own_a                          @ .text 0x0278
 *   sysfs_demo_store_node_three           @ .text 0x05a8
 *   create_skb_arry                       @ .text 0x08c8
 *   init_skb_array                        @ .text 0x0d78
 *   sysfs_demo_show_*                     @ .text 0x1060..0x11a0
 *   sysfs_demo_init / sysfs_demo_exit     @ .init.text / .exit.text
 *
 * Packets (all: dst 11:22:33:44:55:66, src 22:22:33:44:55:66):
 *   frame/brightness, 112 bytes, ring A entry 0: [12]=01 [13]=04, brightness at [0x23], gains
 *     at [0x26..0x28] = channel * brightness / 255
 *   row segment, 21 + 3 * count bytes: [12]=0x55, row, pixel offset, pixel count, 08 88, then
 *     the pixels -- the header is written INTO the frame buffer slot and the descriptor points
 *     at the slot, so the picture is sent in place
 *   receiver detect, 97 bytes, ring A after the last row: [12]=07 + the fixed 85-byte body
 *
 * Deviations from stock, each marked "NovaOS:" below
 * and listed here: the module talks to struct clt_led_priv instead of Colorlight's 4.4 stmmac_priv;
 * init_skb_array frees what the previous one allocated and a release hook frees it at close
 * (stock leaked 0x70 + 0x61 coherent bytes per ifup); module exit clears the hooks (stock left
 * them pointing into the unloaded module); NULL guards where stock would have faulted; the
 * off-by-default tx_poll_demand parameter.
 */

#define pr_fmt(fmt) "clt_led: " fmt

#include <linux/clt_led.h>
#include <linux/delay.h>
#include <linux/device.h>
#include <linux/dma-mapping.h>
#include <linux/io.h>
#include <linux/kobject.h>
#include <linux/module.h>
#include <linux/moduleparam.h>
#include <linux/sysfs.h>
#include "descs.h"

/* the GMAC DMA registers the stock module used by offset */
#define CLT_DMA_XMT_POLL_DEMAND	0x1004	/* resume_send */
#define CLT_DMA_CUR_TX_DESC	0x1048	/* Current Host Transmit Descriptor */

/* 4.4 union dma_desc { des01 (the two status/control words), des2, des3 }: the stock module
 * changes single bytes and half-words of des01; these keep those exact accesses. */
#define DESC_B(d, n)	(((volatile u8 *)(d))[n])
#define DESC_H4(d)	(*(volatile u16 *)((volatile u8 *)(d) + 4))
#define DESC_01(d)	(*(volatile u64 *)(d))

/* ---- module parameters (.modinfo "parm=" strings, __param perm 0x1a4) ---- */
static int width = 992;
module_param(width, int, 0644);
MODULE_PARM_DESC(width, "width default 992");
static int height = 352;
module_param(height, int, 0644);
MODULE_PARM_DESC(height, "height default 352");
static int segments = 2;
module_param(segments, int, 0644);
MODULE_PARM_DESC(segments, "segments default 2");
static char *realdim = "992x352@60";
module_param(realdim, charp, 0644);
MODULE_PARM_DESC(realdim, "realdim default 992x352@60");

/* NovaOS: not in the stock module. The stock kernel and module write the GMAC's Transmit Poll
 * Demand only while switching between LAN and LED, never per frame and never after building the
 * rings; the TX DMA picks the re-owned descriptors up without it on the stock box. Set this if a
 * wall shows one frame and then freezes. */
static bool tx_poll_demand;
module_param(tx_poll_demand, bool, 0644);
MODULE_PARM_DESC(tx_poll_demand,
		 "also write Transmit Poll Demand after each frame flip and after the rings are built (stock does not)");

/* ---- module globals, stock names and .data initial values ---- */
static u32 real_width = 992;		/* .data 0x0c: 0x3e0 */
static u32 real_height = 352;		/* .data 0x1c: 0x160 */
static int dma_txsize;
static struct clt_led_priv *led_dev_priv;
/* declared in the stock module (DWARF), never referenced by its code */
static volatile int clt_changing_all __maybe_unused;
static volatile int clt_which_fb = 1;			/* .data 0x00: 1 */
static unsigned char *clt_buffer;
static volatile int brightness = 0xff;			/* .data 0x08: 0xff */
static volatile int brightness_changed;
static volatile int color_temperature = 0xffffff;	/* .data 0x04: 0x00ffffff */
static volatile int color_temperature_changed;
static void __iomem *resume_send;
static volatile int height_segmented;
static volatile long clt_vsync_count __maybe_unused;	/* likewise */
static int clt_detected_timeline;
static int clt_detect_request_timeline;
static struct dma_desc *s_detect_packet_desc;
static struct dma_desc *temp_dma_tx2;
static struct dma_desc *beyond_last_dma_tx2;
static struct kobject *k_obj;

/* .rodata+0x40, CLT_DETECT_PACKAGE_SIZE 0x55: the receiver-detect body after the MACs */
static const unsigned char s_detect_packet[0x55] = {
	0x07, 0x00, 0x00, 0xff, 0xff, 0x00, 0x01, 0x24, 0x00, 0x00, 0x01, 0x00, 0x02, 0x00, 0x03, 0x00,
	0x04, 0x00, 0x05, 0x00, 0x06, 0x00, 0x07, 0x00, 0x11, 0x00, 0x12, 0x00, 0x13, 0x00, 0x14, 0x00,
	0x15, 0x00, 0x16, 0x00, 0x17, 0x00, 0x18, 0x00, 0x26, 0x00, 0x27, 0x00, 0x28, 0x00, 0x29, 0x00,
	0x2a, 0x00, 0x2b, 0x00, 0x2c, 0x00, 0x2d, 0x00, 0x2e, 0x00, 0x2f, 0x00, 0x30, 0x00, 0x31, 0x00,
	0x54, 0x00, 0x55, 0x00, 0x56, 0x00, 0x5d, 0x00, 0x62, 0x00, 0x63, 0x00, 0x64, 0x00, 0x65, 0x00,
	0x00, 0x00, 0x00, 0x00, 0x00,
};

/* NovaOS: what init_skb_array allocated, so it can be freed */
static struct device *clt_dma_dev;
static dma_addr_t clt_buffer_dma;
static unsigned char *s_detect_packet_buf;
static dma_addr_t s_detect_packet_dma;

static void clt_led_kick(void)
{
	if (resume_send) {
		wmb();		/* dsb st */
		writel_relaxed(1, resume_send);
	}
}

/* change_own_p @ 0x0000 (rk3328_dops+0x18): empty in stock */
static void change_own_p(void)
{
}

/* ---- sysfs: /sys/sysfs_colorlight_led/ ---- */

/* sysfs_demo_store_detect_fb @ 0x0004: writes the flip state itself */
static ssize_t sysfs_demo_store_detect_fb(struct kobject *kobj, struct kobj_attribute *attr,
					  const char *buf, size_t n)
{
	if (sscanf(buf, "%d", (int *)&clt_which_fb) != 1)
		pr_info("Bad detect fb clt_demo_fb, must be int of current system time in seconds.\n");
	return n;
}

/* sysfs_demo_store_node_detect_receiver @ 0x0060: a new value sends one detect packet */
static ssize_t sysfs_demo_store_node_detect_receiver(struct kobject *kobj,
						     struct kobj_attribute *attr,
						     const char *buf, size_t n)
{
	if (sscanf(buf, "%d", &clt_detect_request_timeline) != 1)
		pr_info("Bad detect receiver timeline, must be int of current system time in seconds.\n");
	return n;
}

/* sysfs_demo_store_node_two @ 0x00b8: colour temperature 0xRRGGBB, as a decimal int */
static ssize_t sysfs_demo_store_node_two(struct kobject *kobj, struct kobj_attribute *attr,
					 const char *buf, size_t n)
{
	int temp_color_temprature;

	if (sscanf(buf, "%d", &temp_color_temprature) == 1) {
		pr_info("%s: color_temprature recieved:0X%0X\n", __func__, temp_color_temprature);
		if (temp_color_temprature != color_temperature) {
			color_temperature = temp_color_temprature;
			color_temperature_changed = 1;
		}
	} else {
		pr_info("Bad color_temprature, must be int.\n");
	}
	return n;
}

/* sysfs_demo_store_node_one @ 0x0198: brightness 0..255 */
static ssize_t sysfs_demo_store_node_one(struct kobject *kobj, struct kobj_attribute *attr,
					 const char *buf, size_t n)
{
	int temp_brightness;

	if (sscanf(buf, "%d", &temp_brightness) == 1) {
		pr_info("%s: brightness recieved: 0X%0X\n", __func__, temp_brightness);
		if (temp_brightness != brightness) {
			brightness = temp_brightness;
			brightness_changed = 1;
		}
	} else {
		pr_info("Bad brightness, must be int.\n");
	}
	return n;
}

/*
 * change_own_a @ 0x0278 (rk3328_dops+0x20), from the GMAC's TX DMA interrupt: the frame the
 * DMA just finished is over.
 *
 * LED mode: point the frame packet (ring A entry 0) at the ring that was re-owned last time,
 * wait for the DMA to come round to entry 0, own entry 0, re-own the ring that was just sent,
 * refresh brightness and gains when they changed, and arm or disarm the detect packet (it lives
 * in ring A, which the frame starting now sends when clt_which_fb has just become 1).
 *
 * lan_or_led != 0 (LAN requested) with clt_which_fb 0: tear the LED ring down into the LAN ring
 * (the last 64 descriptors of ring A), let the last LED frame run out, and hand the TX DMA to
 * the ordinary stmmac path.
 */
static int change_own_a(struct clt_led_priv *priv)
{
	struct dma_desc *pdesc = priv->dma_tx;
	struct dma_desc *ring, *p;
	bool owned = false;
	unsigned int cur_desc, u;
	int i;

	if (priv->lan_or_led == 0 || clt_which_fb != 0) {
		pdesc->des3 = cpu_to_le32((u32)(clt_which_fb == 0 ? priv->dma_tx_phy
								  : priv->dma_tx_phy0) + 0x10);
		cur_desc = readl(priv->ioaddr + CLT_DMA_CUR_TX_DESC);
		for (i = 0x3e9; priv->dma_tx_phy != (dma_addr_t)cur_desc && --i; )
			cur_desc = readl(priv->ioaddr + CLT_DMA_CUR_TX_DESC);
		DESC_B(priv->dma_tx, 3) |= 0x80;		/* OWN */

		ring = clt_which_fb == 0 ? priv->dma_tx0 : priv->dma_tx;
		clt_which_fb = clt_which_fb == 0;
		temp_dma_tx2 = ring + 1;
		beyond_last_dma_tx2 = ring + dma_txsize;
		for (p = ring + 1; p < ring + dma_txsize; p++) {
			DESC_01(p) |= 0x80000000;		/* OWN */
			owned = true;
		}
		if (owned)
			temp_dma_tx2 = p;

		if ((color_temperature_changed || brightness_changed) && clt_buffer) {
			clt_buffer[0x23] = (unsigned char)brightness;
			clt_buffer[0x26] = (unsigned char)((((unsigned int)color_temperature >> 16 & 0xff) *
							    (brightness & 0xff)) / 0xff);
			clt_buffer[0x27] = (unsigned char)((((unsigned int)color_temperature >> 8 & 0xff) *
							    (brightness & 0xff)) / 0xff);
			clt_buffer[0x28] = (unsigned char)(((color_temperature & 0xff) *
							    (brightness & 0xff)) / 0xff);
		}
		if (color_temperature_changed)
			color_temperature_changed = 0;
		if (brightness_changed)
			brightness_changed = 0;

		p = s_detect_packet_desc;
		if (clt_which_fb != 0 && p) {
			if (clt_detect_request_timeline == clt_detected_timeline) {
				u16 len = DESC_H4(p);

				if (len & 0x7ff) {
					DESC_H4(p) = len & 0xf800;	/* buffer1_size 0 */
					DESC_B(p, 7) &= 0x9f;		/* no FS, no LS */
				}
			} else {
				clt_detected_timeline = clt_detect_request_timeline;
				DESC_H4(p) = (DESC_H4(p) & 0xf800) | 0x61;
				DESC_B(p, 7) |= 0x60;			/* FS | LS */
			}
		}
		if (tx_poll_demand)
			clt_led_kick();
	} else {
		unsigned int size;

		pdesc->des3 = cpu_to_le32((u32)priv->dma_tx_phy + 0x10);
		size = priv->dma_tx_size;
		ring = priv->dma_tx;
		ring[size - 1].des3 = ring[size - 0x41].des3;	/* the LAN ring closes on itself */
		i = size - 0x40;
		ring[i].des2 = 0;
		DESC_B(&ring[i], 3) &= 0x7f;			/* LAN entry 0 not owned: stop there */
		priv->clear_tx_ic(ring + height_segmented);	/* the last LED frame: no interrupt */
		wmb();
		DESC_B(ring, 3) |= 0x80;
		wmb();
		if (resume_send)
			writel_relaxed(1, resume_send);
		for (u = size - 0x3f; u < size; u++) {
			if (DESC_B(&ring[u], 3) & 0x80)
				DESC_B(&ring[u], 3) &= 0x7f;
			ring[u].des2 = 0;
		}
		i = 1000;
		do {
			udelay(1000);
			if (readl(priv->ioaddr + CLT_DMA_CUR_TX_DESC) ==
			    le32_to_cpu(ring[size - 1].des3))
				break;
		} while (--i);
		priv->lan_tx_reset(priv);			/* cur_tx = dirty_tx = 0 */
		clt_led_get_dops()->request_switch_to_lan(priv->lan_or_led);
		clt_which_fb = 1;
	}
	return 1;
}

/*
 * sysfs_demo_store_node_three @ 0x05a8, the lan_or_led node: 0 = LED, 1 = LAN. LED -> LAN only
 * records the request (change_own_a does the switch at a frame boundary). LAN -> LED waits for
 * the LAN ring to drain, relinks ring A's end to its frame packet, lets the DMA run up to it,
 * gives the TX DMA back to the LED path and owns both rings.
 */
static ssize_t sysfs_demo_store_node_three(struct kobject *kobj, struct kobj_attribute *attr,
					   const char *buf, size_t n)
{
	struct clt_led_priv *p = led_dev_priv;
	unsigned int lan_or_led, old, cur_tx = 0, dirty_tx = 0;

	if (sscanf(buf, "%d", (int *)&lan_or_led) != 1) {
		pr_info("Bad lan_or_led, must be int.\n");
		return n;
	}
	if (!p || p->lan_or_led == lan_or_led)
		return n;

	old = p->lan_or_led;
	if (old == 0) {
		pr_info("request_switch_to_lan\n");
		p->lan_or_led = lan_or_led;
	} else if (old == 1) {
		struct dma_desc *ring = p->dma_tx;
		unsigned int size = p->dma_tx_size, u;
		int i;

		pr_info("request_switch_to_led\n");
		p->lan_or_led = lan_or_led;
		DESC_B(ring, 3) &= 0x7f;
		i = 1000;
		do {
			if (p->lan_tx_idle(p, NULL, NULL)) {
				udelay(2000);
				break;
			}
			udelay(2000);
			clt_led_kick();
		} while (--i);

		p->tx_lock(p);
		if (led_dev_priv->lan_or_led == 0 && p->lan_tx_idle(p, &cur_tx, &dirty_tx)) {
			ring[size - 1].des3 = cpu_to_le32((u32)p->dma_tx_phy);
			for (u = size - 0x40; u < size; u++) {
				ring[u].des2 = 0;
				DESC_B(&ring[u], 7) &= 0x7f;		/* no interrupt */
				DESC_B(&ring[u], 3) |= 0x80;		/* OWN: run through to entry 0 */
			}
			wmb();
			clt_led_kick();
			wmb();
			i = 1000;
			do {
				udelay(1000);
				if (readl(p->ioaddr + CLT_DMA_CUR_TX_DESC) ==
				    le32_to_cpu(ring[size - 1].des3))
					break;
			} while (--i);
			clt_led_get_dops()->request_switch_to_led(led_dev_priv->lan_or_led);
			for (u = 1; u < size; u++)
				DESC_B(&ring[u], 3) |= 0x80;
			DESC_B(&ring[height_segmented], 7) |= 0x80;	/* IC on the last row */
			DESC_B(&ring[height_segmented + 1], 7) &= 0x7f;	/* none on the detect */
			for (u = 1; u < size; u++)
				DESC_B(&p->dma_tx0[u], 3) |= 0x80;
			DESC_B(ring, 3) |= 0x80;
			clt_led_kick();
		} else {
			pr_info("error cur_tx = %x , dirty_tx = %x\n", cur_tx, dirty_tx);
		}
		p->tx_unlock(p);
	}
	return n;
}

/*
 * create_skb_arry @ 0x08c8: fill entries 1 .. buff_size - 1 of one ring. Entries 1..H are the
 * row segments (header written into the frame-buffer slot, descriptor on the slot); H + 1 is
 * the detect packet in the first ring (built disarmed: length 0, no FS/LS); every entry after
 * the last row is left with length 0 and no LS. Everything is owned; only the last row carries
 * an interrupt.
 */
static void create_skb_arry(struct device *dev, int buff_size, struct clt_led_priv *priv,
			    int clt_width_segmented, int clt_height_segmented,
			    void *clt_rk_obj_virt, int clt_width_segmented_stride,
			    unsigned int clt_segments, dma_addr_t the_dma_addr,
			    struct dma_desc *desc_dma_tx, int is_first_skb_arry)
{
	int line_last_desc_data_size = (int)(real_width - width) + clt_width_segmented;
	unsigned int line;

	for (line = 1; (int)line < buff_size; line++) {
		struct dma_desc *desc = desc_dma_tx + (int)line;
		u8 b7;

		if ((int)line < (int)(clt_height_segmented + 1U)) {
			unsigned char *sub = (unsigned char *)clt_rk_obj_virt +
				(long)(int)((line - 1) * clt_width_segmented_stride * 3);
			unsigned int q = clt_segments ? line / clt_segments : 0;
			int is_line_last_desc = line == q * clt_segments;

			if (!sub) {
				pr_info("No MEM.\n");
				return;
			}
			sub[0x0] = 0x11; sub[0x8] = 0x33; sub[0x2] = 0x33; sub[0x9] = 0x44;
			sub[0x3] = 0x44; sub[0xa] = 0x55; sub[0x4] = 0x55; sub[0xc] = 0x55;
			sub[0x7] = 0x22; sub[0x1] = 0x22; sub[0xb] = 0x66; sub[0x5] = 0x66;
			sub[0x6] = 0x22;
			sub[0xd] = 0; sub[0xe] = 0; sub[0xf] = 0; sub[0x10] = 0;
			if (clt_segments < 2) {
				sub[0xd] = (unsigned char)((line - 1) >> 8);	/* row */
				sub[0xe] = (unsigned char)(line - 1);
			} else {
				unsigned int row = clt_segments ? (line - 1) / clt_segments : 0;
				unsigned int off = ((line - 1) - row * clt_segments) *
						   clt_width_segmented;

				sub[0xd] = (unsigned char)(row >> 8);		/* row */
				sub[0xe] = (unsigned char)row;
				sub[0xf] = (unsigned char)(off >> 8);		/* pixel offset */
				sub[0x10] = (unsigned char)off;
			}
			if (is_line_last_desc) {				/* pixel count */
				sub[0x11] = (unsigned char)((unsigned int)line_last_desc_data_size >> 8);
				sub[0x12] = (unsigned char)line_last_desc_data_size;
			} else {
				sub[0x11] = (unsigned char)((unsigned int)clt_width_segmented >> 8);
				sub[0x12] = (unsigned char)clt_width_segmented;
			}
			sub[0x13] = 0x08;
			sub[0x14] = 0x88;
			desc->des2 = cpu_to_le32((line - 1) * clt_width_segmented_stride * 3 +
						 (u32)the_dma_addr);
			priv->prepare_tx_desc(desc, 1,
					      (is_line_last_desc ? line_last_desc_data_size
								 : clt_width_segmented) * 3 + 0x15,
					      0, priv->mode);
			priv->close_tx_desc(desc);
			priv->clear_tx_ic(desc);
			if (clt_height_segmented == (int)line) {
				pr_info("last line (%d)\n", line);
				b7 = DESC_B(desc, 7) | 0x80;			/* IC */
			} else {
				b7 = DESC_B(desc, 7) & 0x7f;
			}
		} else {
			if (clt_height_segmented + 1U == line && is_first_skb_arry) {
				dma_addr_t dma = 0;
				unsigned char *pkt = dma_alloc_coherent(dev, 0x61, &dma, GFP_KERNEL);

				desc->des2 = cpu_to_le32((u32)dma);
				s_detect_packet_desc = desc;
				s_detect_packet_buf = pkt;
				s_detect_packet_dma = dma;
				if (pkt) {
					pkt[0x0] = 0x11; pkt[0x8] = 0x33; pkt[0x7] = 0x22;
					pkt[0x1] = 0x22; pkt[0x2] = 0x33; pkt[0x6] = 0x22;
					pkt[0x9] = 0x44; pkt[0x3] = 0x44; pkt[0xa] = 0x55;
					pkt[0x4] = 0x55; pkt[0xb] = 0x66; pkt[0x5] = 0x66;
					pr_info("detect packet init\n");
					memcpy(pkt + 0xc, s_detect_packet, 0x55);
				}
				priv->prepare_tx_desc(desc, 1, 0x61, 0, priv->mode);
				priv->close_tx_desc(desc);
				priv->clear_tx_ic(desc);
				DESC_B(desc, 3) |= 0x80;
				DESC_B(desc, 7) &= 0xdf;			/* no FS */
			}
			DESC_H4(desc) &= 0xf800;				/* length 0 */
			b7 = DESC_B(desc, 7) & 0xbf;				/* no LS */
		}
		DESC_B(desc, 7) = b7;
		wmb();
		DESC_B(desc, 3) |= 0x80;					/* OWN */
		wmb();
	}
}

/* NovaOS: the coherent buffers init_skb_array allocated (stock never freed them) */
static void clt_led_free_buffers(void)
{
	if (clt_dma_dev && clt_buffer)
		dma_free_coherent(clt_dma_dev, 0x70, clt_buffer, clt_buffer_dma);
	if (clt_dma_dev && s_detect_packet_buf)
		dma_free_coherent(clt_dma_dev, 0x61, s_detect_packet_buf, s_detect_packet_dma);
	clt_buffer = NULL;
	s_detect_packet_buf = NULL;
	s_detect_packet_desc = NULL;
	clt_dma_dev = NULL;
}

/* rk3328_dops release (NovaOS): the GMAC's TX DMA has stopped and the rings are going */
static void clt_led_release(struct clt_led_priv *priv)
{
	if (led_dev_priv == priv) {
		clt_led_free_buffers();
		led_dev_priv = NULL;
		resume_send = NULL;
	}
}

/*
 * init_skb_array @ 0x0d78 (rk3328_dops+0x10), from the GMAC's open: the 112-byte frame packet
 * as ring A entry 0 (first and last segment, no interrupt), ring A filled from the frame buffer
 * at the_dma_addr (with the detect packet), ring B from priv->fb_virt0, and ring B's last entry
 * chained back to ring A entry 0 -- every frame starts with the frame packet.
 */
static void init_skb_array(void *clt_rk_obj_virt, struct device *dev, struct clt_led_priv *priv,
			   dma_addr_t the_dma_addr, int the_dma_txsize, int clt_width_segmented,
			   int clt_height_segmented, int clt_width_segmented_stride,
			   unsigned char *buffer, unsigned int clt_segments)
{
	struct dma_desc *desc = priv->dma_tx;
	dma_addr_t vsync_packet = 0;
	unsigned char *cpu_addr;

	clt_led_free_buffers();		/* NovaOS: a resume rebuilds the rings */
	dma_txsize = the_dma_txsize;
	height_segmented = clt_height_segmented;
	led_dev_priv = priv;
	clt_dma_dev = dev;

	cpu_addr = dma_alloc_coherent(dev, 0x70, &vsync_packet, GFP_KERNEL);
	desc->des2 = cpu_to_le32((u32)vsync_packet);
	clt_buffer = cpu_addr;
	clt_buffer_dma = vsync_packet;
	if (cpu_addr) {
		memcpy(cpu_addr, "\x11\x22\x33\x44\x55\x66\x22\x22\x33\x44\x55\x66", 0xc);
		pr_info("liuanyuan01 init\n");
		cpu_addr[0x0c] = 0x01;
		cpu_addr[0x0d] = 0x04;
		cpu_addr[0x1f] = 0x01;
		cpu_addr[0x0f] = 0x00;
		cpu_addr[0x10] = 0xff;
		cpu_addr[0x11] = 0xff;
		cpu_addr[0x12] = 0xff;
		cpu_addr[0x23] = 0xff;
		cpu_addr[0x24] = 0x05;
		cpu_addr[0x25] = 0x00;
		cpu_addr[0x26] = 0xff;
		cpu_addr[0x27] = 0xff;
		cpu_addr[0x28] = 0xff;
	}
	priv->prepare_tx_desc(desc, 1, 0x70, 0, priv->mode);
	priv->close_tx_desc(desc);
	DESC_B(desc, 3) |= 0x80;
	priv->clear_tx_ic(desc);

	create_skb_arry(dev, the_dma_txsize, priv, clt_width_segmented, clt_height_segmented,
			clt_rk_obj_virt, clt_width_segmented_stride, clt_segments, the_dma_addr,
			priv->dma_tx, 1);
	create_skb_arry(dev, the_dma_txsize, priv, clt_width_segmented, clt_height_segmented,
			priv->fb_virt0, clt_width_segmented_stride, clt_segments,
			priv->fb_dma_addr0, priv->dma_tx0, 0);
	priv->dma_tx0[priv->dma_tx_size - 1].des3 = cpu_to_le32((u32)priv->dma_tx_phy);

	if (priv->phy_id == 0x1cc916 || priv->phy_id == 0x1cc858)
		resume_send = priv->ioaddr + CLT_DMA_XMT_POLL_DEMAND;
	if (tx_poll_demand)
		clt_led_kick();
}

static ssize_t sysfs_demo_show_detect_fb(struct kobject *kobj, struct kobj_attribute *attr,
					 char *buf)
{
	return sysfs_emit(buf, "%d", clt_which_fb);
}

static ssize_t sysfs_demo_show_node_detect_receiver(struct kobject *kobj,
						    struct kobj_attribute *attr, char *buf)
{
	pr_info("%s: enter, node: %s\n", __func__, attr->attr.name);
	return sysfs_emit(buf, "%d\n", clt_detected_timeline);
}

static ssize_t sysfs_demo_show_node_two(struct kobject *kobj, struct kobj_attribute *attr,
					char *buf)
{
	return sysfs_emit(buf, "%d\n", color_temperature);
}

static ssize_t sysfs_demo_show_node_one(struct kobject *kobj, struct kobj_attribute *attr,
					char *buf)
{
	return sysfs_emit(buf, "%d", brightness);
}

static ssize_t sysfs_demo_show_node_three(struct kobject *kobj, struct kobj_attribute *attr,
					  char *buf)
{
	pr_info("%s: enter, node: %s\n", __func__, attr->attr.name);
	return sysfs_emit(buf, "%s: %d\n", attr->attr.name,
			  led_dev_priv ? led_dev_priv->lan_or_led : 0);
}

/* .data: the five attributes, mode 0x1a4, in the group's order */
static struct kobj_attribute node_one_attribute =
	__ATTR(brightness_level, 0644, sysfs_demo_show_node_one, sysfs_demo_store_node_one);
static struct kobj_attribute node_two_attribute =
	__ATTR(color_temperature, 0644, sysfs_demo_show_node_two, sysfs_demo_store_node_two);
static struct kobj_attribute node_three_attribute =
	__ATTR(lan_or_led, 0644, sysfs_demo_show_node_three, sysfs_demo_store_node_three);
static struct kobj_attribute node_detect_receiver_attribute =
	__ATTR(detect_receiver_timeline, 0644, sysfs_demo_show_node_detect_receiver,
	       sysfs_demo_store_node_detect_receiver);
static struct kobj_attribute node_detect_fb_attribute =
	__ATTR(detect_fb, 0644, sysfs_demo_show_detect_fb, sysfs_demo_store_detect_fb);

static struct attribute *sysfs_demo_attributes[] = {
	&node_one_attribute.attr,
	&node_two_attribute.attr,
	&node_three_attribute.attr,
	&node_detect_receiver_attribute.attr,
	&node_detect_fb_attribute.attr,
	NULL,
};

static const struct attribute_group sysfs_demo_attr_group = {
	.attrs = sysfs_demo_attributes,
};

/* sysfs_demo_init: hand the geometry to the kernel, make the sysfs node, fill the hooks */
static int __init sysfs_demo_init(void)
{
	struct clt_led_dops *dops = clt_led_get_dops();
	int freq = 0x3c;
	int ret;

	msleep(1000);
	pr_info("msleep:clt_led sysfs_demo_init. width x Height (%d x %d) segments (%d)\n",
		width, height, segments);
	ret = sscanf(realdim, "%ux%u@%d", &real_width, &real_height, &freq);
	dops->set_brightness(width);
	dops->set_brightness(height);
	dops->set_brightness(segments);
	dops->set_brightness(freq);

	k_obj = kobject_create_and_add("sysfs_colorlight_led", NULL);
	if (!k_obj) {
		pr_err("%s: sysfs_demo sys node create error \n", __func__);
		return -ENOMEM;
	}
	ret = sysfs_create_group(k_obj, &sysfs_demo_attr_group);
	if (ret) {
		pr_err("%s: sysfs_create_group failed\n", __func__);
		kobject_put(k_obj);
		return ret;
	}

	dops->owner = THIS_MODULE;
	dops->release = clt_led_release;
	dops->change_own_p = change_own_p;
	dops->change_own_a = change_own_a;
	/* NovaOS: init_skb_array last -- the GMAC takes its presence as "the module is ready" */
	smp_wmb();
	WRITE_ONCE(dops->init_skb_array, init_skb_array);
	pr_info("%s: enter.\n", __func__);
	return 0;
}

/* sysfs_demo_exit. The GMAC pins this module while it has LED rings, so nothing calls the hooks
 * by the time they are cleared. */
static void __exit sysfs_demo_exit(void)
{
	struct clt_led_dops *dops = clt_led_get_dops();

	pr_info("%s: enter.\n", __func__);
	WRITE_ONCE(dops->init_skb_array, NULL);
	smp_wmb();
	dops->change_own_a = NULL;
	dops->change_own_p = NULL;
	dops->release = NULL;
	dops->owner = NULL;
	clt_led_free_buffers();
	if (k_obj) {
		sysfs_remove_group(k_obj, &sysfs_demo_attr_group);
		kobject_put(k_obj);
	}
}

module_init(sysfs_demo_init);
module_exit(sysfs_demo_exit);

MODULE_DESCRIPTION("Colorlight C3 Pro receiver-card packet engine (the stock lp855x_bl.ko)");
MODULE_LICENSE("GPL");
