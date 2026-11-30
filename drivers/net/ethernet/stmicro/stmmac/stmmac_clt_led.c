// SPDX-License-Identifier: GPL-2.0-only
/*
 * Copyright (C) 2026 Olympian LED, Inc.
 *
 * Colorlight C3 Pro LED output mode for the stmmac GMAC (NovaOS, Rockchip 6.12 BSP).
 *
 * The C3 Pro has no sender FPGA. Its stock kernel (4.4.179 #792, firmware 1.71.2) turns the
 * gigabit GMAC (ethernet@ff540000, eth1) into the LED sender: two complete chained TX
 * descriptor rings, each pointing its row descriptors straight into one of two frame buffers
 * (zero copy), with the TX DMA's own "last row sent" interrupt as the frame clock. This file is
 * that kernel half, ported onto the 6.12 stmmac; the packet builder is the separate module
 * clt_led.ko (the stock lp855x_bl.ko), which fills the hook table below.
 *
 * Stock functions ported here (Image kallsyms recovered, Colorlight repo
 * c3pro/re/kernel/kernel_clt.decomp.c):
 *   get_rk3328_dops        @ ffffff800857b358  -> clt_led_get_dops()
 *   rk3328_dops            @ ffffff80091e24c8  -> clt_dops
 *   set_brightness         @ ffffff800857b520  -> clt_set_brightness()
 *   request_switch_to_lan  @ ffffff800857b334  -> request_switch_to_lan()
 *   request_switch_to_led  @ ffffff800857b344  -> request_switch_to_led()
 *   stmmac_open            @ ffffff800857e1a8  -> the LED parts: geometry, ring sizing, the
 *                                                 second ring, the 64-descriptor LAN view,
 *                                                 init_skb_array (stmmac_clt_led_alloc_tx(),
 *                                                 stmmac_clt_led_start())
 *   stmmac_dma_interrupt   @ ffffff800857bc9c  -> stmmac_clt_led_dma_interrupt()
 *   stmmac_tx_clean        @ ffffff800857f748  -> stmmac_clt_led_owns_tx()
 *   stmmac_xmit            @ ffffff800857ff34  -> stmmac_clt_led_xmit_drop()
 *   stmmac_adjust_link     @ ffffff800858012c  -> stmmac_clt_led_link_change()
 *   my_work_function       @ ffffff800857f1e4  -> clt_led_link_work()
 *   clt_send_vsync         @ ffffff80084e5964  -> clt_send_vsync()
 *   4.4 norm_desc.c ndesc_{prepare,close,clear_ic}_tx_desc -> clt_*_tx_desc()
 *
 * Deliberately NOT ported, each for the reason given: clt_enable_crtc
 * (forces the VOP CRTC on so Android's compositor has a vblank source), the drm_crtc_handle_vblank
 * inside clt_send_vsync (Android only), clt_rk_timer_set_periodic (reprograms the rk_timer
 * clockevent; its IRQ has no consumer and never fired on the bench unit), the __dev_queue_xmit
 * 30 ms busy-wait, the adjust_link forced PHY speed, and the PHY-UID test that made any
 * RTL8211 port an LED sender (replaced by the devicetree property).
 */

#include <linux/clt_led.h>
#include <linux/delay.h>
#include <linux/dma-mapping.h>
#include <linux/interrupt.h>
#include <linux/ktime.h>
#include <linux/module.h>
#include <linux/netdevice.h>
#include <linux/of.h>
#include <linux/phy.h>
#include <linux/rtnetlink.h>
#include <linux/skbuff.h>
#include <linux/slab.h>
#include "stmmac.h"
#include "descs.h"
#include "dwmac_dma.h"
#include "stmmac_clt_led.h"

/* The LAN view: stock stmmac_open, after stmmac_hw_setup, sets priv->dma_tx_size = 0x40 and moves
 * priv->dma_tx / dma_tx_phy / tx_skbuff / tx_skbuff_dma to entry size - 0x40 of the full ring, so
 * the ordinary stmmac TX path runs on the last 64 descriptors of ring A. */
#define CLT_LED_LAN_DESCS	0x40
/* stock clt_rk_obj0/1 are the first two rockchip_gem objects of the DRM fbdev, 1024x768x4
 * (dmesg: "rockchip_drm_fbdev_create111  3145728"). */
#define CLT_LED_FB_SIZE		0x300000
/* stock: `if (clt_width_from_hwc < 0x2a1)` -- up to 672 pixels a line is one segment */
#define CLT_LED_ONE_SEGMENT_MAX	0x2a0
/* the 21-byte row-segment header the module writes in front of each slot's pixels */
#define CLT_LED_ROW_HEADER	0x15

/* ---- the kernel globals of the stock LED path, one LED GMAC per system as in stock ---- */

/* set_brightness() writes these, in call order (stock .bss / .data initial values) */
static int clt_width_from_hwc;
static int clt_height_from_hwc;
static int segment_count = 2;
static int freq = 60;
static int clt_settings_from_lpko;

/* stock clt_switch_led_display_now_led_display (.data, 1): the LED path owns the TX DMA */
static int clt_switch_led_display_now_led_display = 1;
/* stock link_state / dma_times: the link watchdog of stmmac_adjust_link + my_work_function */
static int link_state;
static int dma_times;

/* stock led_dev_priv / led_dev: the one GMAC in LED mode (here: the one with the DT property) */
static struct stmmac_priv *led_dev_priv;

static void clt_set_brightness(int value);
static int request_switch_to_lan(unsigned int lan_or_led);
static int request_switch_to_led(unsigned int lan_or_led);

static struct clt_led_dops clt_dops = {
	.set_brightness = clt_set_brightness,
	.request_switch_to_lan = request_switch_to_lan,
	.request_switch_to_led = request_switch_to_led,
};

struct clt_led_dops *clt_led_get_dops(void)
{
	return &clt_dops;
}
EXPORT_SYMBOL_GPL(clt_led_get_dops);

/*
 * set_brightness @ ffffff800857b520. Despite the name, the module's init hands the geometry
 * over through it, one value per call: width, height, segments, then the frame rate, which is
 * taken only when 1..60 (`param_1 - 1U < 0x3c`). Later calls change nothing; the counter is
 * never reset, so as in stock only the first load of the module sets the geometry.
 */
static void clt_set_brightness(int value)
{
	switch (clt_settings_from_lpko) {
	case 0:
		clt_width_from_hwc = value;
		break;
	case 1:
		clt_height_from_hwc = value;
		break;
	case 2:
		segment_count = value;
		break;
	case 3:
		if ((unsigned int)(value - 1) < 0x3c)
			freq = value;
		break;
	default:
		break;
	}
	pr_info("stmmac: clt_width_from_hwc = %d, clt_height_from_hwc = %d, segment_count = %d, freq = %d \n",
		clt_width_from_hwc, clt_height_from_hwc, segment_count, freq);
	clt_settings_from_lpko++;
}

/* request_switch_to_lan @ ffffff800857b334 / request_switch_to_led @ ffffff800857b344: the flag
 * the DMA interrupt, tx_clean and xmit test. rk3328_dops +0x28 / +0x30; the module calls them
 * with priv2.lan_or_led. */
static int request_switch_to_lan(unsigned int lan_or_led)
{
	WRITE_ONCE(clt_switch_led_display_now_led_display, 0);
	return 0;
}

static int request_switch_to_led(unsigned int lan_or_led)
{
	WRITE_ONCE(clt_switch_led_display_now_led_display, 1);
	return 0;
}

static bool clt_led_running(struct stmmac_priv *priv)
{
	struct stmmac_clt_led *led = priv->clt_led;

	return led && READ_ONCE(led->active) &&
	       READ_ONCE(clt_switch_led_display_now_led_display);
}

/* ---- the descriptor operations the stock module called, with 4.4 norm_desc.c semantics ---- */

/* 4.4 ndesc_prepare_tx_desc(): first_segment = is_fs; buffer1_size = len (chain) or the ring
 * split; checksum insertion only set, never cleared. Bitfield ASSIGNMENTS, where 6.12's version
 * ORs the length in. */
static void clt_prepare_tx_desc(struct dma_desc *p, int is_fs, int len, bool csum_flag, int mode)
{
	u32 tdes1 = le32_to_cpu(p->des1);

	if (is_fs)
		tdes1 |= TDES1_FIRST_SEGMENT;
	else
		tdes1 &= ~TDES1_FIRST_SEGMENT;
	if (mode == STMMAC_CHAIN_MODE) {
		tdes1 &= ~TDES1_BUFFER1_SIZE_MASK;
		tdes1 |= len & TDES1_BUFFER1_SIZE_MASK;
	} else {
		/* 4.4 norm_set_tx_desc_len_on_ring(): a buffer1 of up to BUF_SIZE_2KiB - 1 */
		tdes1 &= ~(TDES1_BUFFER1_SIZE_MASK | TDES1_BUFFER2_SIZE_MASK);
		if (unlikely(len > BUF_SIZE_2KiB)) {
			tdes1 |= (BUF_SIZE_2KiB - 1) & TDES1_BUFFER1_SIZE_MASK;
			tdes1 |= ((len - (BUF_SIZE_2KiB - 1)) << TDES1_BUFFER2_SIZE_SHIFT) &
				 TDES1_BUFFER2_SIZE_MASK;
		} else {
			tdes1 |= len & TDES1_BUFFER1_SIZE_MASK;
		}
	}
	if (csum_flag)
		tdes1 |= TX_CIC_FULL << TDES1_CHECKSUM_INSERTION_SHIFT;
	p->des1 = cpu_to_le32(tdes1);
}

/* 4.4 ndesc_close_tx_desc(): last_segment = 1; interrupt = 1 */
static void clt_close_tx_desc(struct dma_desc *p)
{
	p->des1 |= cpu_to_le32(TDES1_LAST_SEGMENT | TDES1_INTERRUPT);
}

/* 4.4 ndesc_clear_tx_ic(): interrupt = 0 */
static void clt_clear_tx_ic(struct dma_desc *p)
{
	p->des1 &= ~cpu_to_le32(TDES1_INTERRUPT);
}

static struct stmmac_tx_queue *clt_led_lan_queue(struct clt_led_priv *clt)
{
	struct stmmac_clt_led *led = container_of(clt, struct stmmac_clt_led, clt);

	return &led->priv->dma_conf.tx_queue[0];
}

static bool clt_lan_tx_idle(struct clt_led_priv *clt, unsigned int *cur_tx,
			    unsigned int *dirty_tx)
{
	struct stmmac_tx_queue *tx_q = clt_led_lan_queue(clt);
	unsigned int cur = READ_ONCE(tx_q->cur_tx), dirty = READ_ONCE(tx_q->dirty_tx);

	if (cur_tx)
		*cur_tx = cur;
	if (dirty_tx)
		*dirty_tx = dirty;
	return cur == dirty;
}

static void clt_lan_tx_reset(struct clt_led_priv *clt)
{
	struct stmmac_tx_queue *tx_q = clt_led_lan_queue(clt);

	tx_q->cur_tx = 0;
	tx_q->dirty_tx = 0;
	tx_q->mss = 0;
}

/* 4.4 stmmac serialised xmit and tx_clean on priv->tx_lock; 6.12 does it on the TX queue lock */
static void clt_tx_lock(struct clt_led_priv *clt)
{
	struct stmmac_clt_led *led = container_of(clt, struct stmmac_clt_led, clt);

	__netif_tx_lock_bh(netdev_get_tx_queue(led->priv->dev, 0));
}

static void clt_tx_unlock(struct clt_led_priv *clt)
{
	struct stmmac_clt_led *led = container_of(clt, struct stmmac_clt_led, clt);

	__netif_tx_unlock_bh(netdev_get_tx_queue(led->priv->dev, 0));
}

/* ---- probe / remove ---- */

static void clt_led_forget(void *data)
{
	if (led_dev_priv == data)
		led_dev_priv = NULL;
}

static void clt_led_link_work(struct work_struct *work);

/*
 * Called from stmmac_hw_init() before the HW interface is chosen. Only a MAC whose DT node
 * carries `colorlight,led-output` becomes an LED sender; its descriptor rings are forced to
 * chain mode, because the frame engine links the rings through des3 (stock ran every stmmac in
 * chain mode: "Chain mode enabled" for both GMACs in the stock dmesg).
 */
bool stmmac_clt_led_probe(struct stmmac_priv *priv)
{
	struct device_node *np = priv->device->of_node;
	struct stmmac_clt_led *led;
	u32 fb_size = CLT_LED_FB_SIZE;
	int i;

	if (!np || !of_property_read_bool(np, "colorlight,led-output"))
		return false;
	if (led_dev_priv) {
		dev_err(priv->device, "LED output: already provided by %s, not by this MAC\n",
			dev_name(led_dev_priv->device));
		return false;
	}

	led = devm_kzalloc(priv->device, sizeof(*led), GFP_KERNEL);
	if (!led)
		return false;
	of_property_read_u32(np, "colorlight,led-fb-size", &fb_size);
	led->fb_size = PAGE_ALIGN(fb_size);
	/* stock: rockchip_gem_create_object, dmesg
	 * "clt_rk_obj cookie vir(ffffff80097e1000), dma_handle(000000003be00000), cookie[0] (0)" */
	for (i = 0; i < 2; i++) {
		led->fb[i].virt = dmam_alloc_coherent(priv->device, led->fb_size, &led->fb[i].dma,
						      GFP_KERNEL);
		if (!led->fb[i].virt) {
			dev_err(priv->device, "LED output: no memory for frame buffer %d (%zu bytes)\n",
				i, led->fb_size);
			return false;
		}
		if (upper_32_bits(led->fb[i].dma + led->fb_size - 1)) {
			dev_err(priv->device, "LED output: frame buffer %d above 4 GiB\n", i);
			return false;
		}
		dev_info(priv->device, "clt_rk_obj%d vir(%p), dma_handle(%pad), size %zu\n", i,
			 led->fb[i].virt, &led->fb[i].dma, led->fb_size);
	}
	if (devm_add_action_or_reset(priv->device, clt_led_forget, priv))
		return false;

	led->priv = priv;
	init_waitqueue_head(&led->vsync_wait);
	INIT_WORK(&led->link_work, clt_led_link_work);
	priv->clt_led = led;
	led_dev_priv = priv;
	if (stmmac_clt_led_fb_register(led))
		dev_err(priv->device, "LED output: /dev/clt_led not registered, no frame source\n");
	dev_info(priv->device, "Colorlight LED output: chain mode, rings built when clt_led is loaded\n");
	return true;
}

void stmmac_clt_led_remove(struct stmmac_priv *priv)
{
	if (priv->clt_led)
		cancel_work_sync(&priv->clt_led->link_work);
}

/* ---- ring sets: stock stmmac_open's allocations ---- */

/*
 * stock stmmac_open +0x150..+0x2a0, for the LED PHY:
 *   clt_width_segmented   = w <= 0x2a0 ? w : w / segment_count  (and h *= segment_count)
 *   clt_width_segmented_stride = ((clt_width_segmented + 7) / 0x20 + 1) * 0x20
 *   dma_tx_size = (clt_height_segmented / 0x40 + 1) * 0x40 + 0x40
 * The stride is in pixels: each row slot of a frame buffer is stride * 3 bytes, 21 of them the
 * header, so 7 "pixels" of room ahead of the picture.
 */
static unsigned int clt_led_geometry(struct stmmac_clt_led *led)
{
	int w = clt_width_from_hwc, h = clt_height_from_hwc, wseg;

	pr_info("dim_width is %d, dim_height is %d\n", w, h);
	if (w <= CLT_LED_ONE_SEGMENT_MAX) {
		wseg = w;
	} else {
		wseg = segment_count ? w / segment_count : 0;
		h = h * segment_count;
	}
	led->width = clt_width_from_hwc;
	led->height = clt_height_from_hwc;
	led->segments = segment_count;
	led->fps = freq;
	led->width_segmented = wseg;
	led->stride = ((wseg + 7) / 0x20 + 1) * 0x20;
	led->height_segmented = h;
	pr_info("segment_count (%d), clt_height_segmented (%d).s=\n", segment_count, h);
	if (h <= 0)
		return 0;
	return (h / 0x40 + 1) * 0x40 + 0x40;
}

/*
 * From __alloc_dma_tx_desc_resources(). Returns 1 when this is not an LED ring set (the caller
 * allocates the ordinary ring), 0 when it allocated one, or -errno.
 *
 * An LED set is allocated when the MAC is the LED MAC and the clt_led module has filled the
 * hook table (stock: the PHY UID test, and "HMH Not inited." when the module was missing). The
 * module is pinned for as long as the set exists.
 */
int stmmac_clt_led_alloc_tx(struct stmmac_priv *priv, struct stmmac_dma_conf *dma_conf, u32 queue)
{
	struct stmmac_tx_queue *tx_q = &dma_conf->tx_queue[queue];
	struct stmmac_clt_led_rings *r = &dma_conf->clt_led;
	struct stmmac_clt_led *led = priv->clt_led;
	struct module *owner;
	unsigned int n;
	size_t bytes;

	if (!led || queue != 0)
		return 1;
	if (!READ_ONCE(clt_dops.init_skb_array)) {
		netdev_info(priv->dev, "LED output: clt_led not loaded, %s is an ordinary port\n",
			    netdev_name(priv->dev));
		return 1;
	}
	if (priv->plat->tx_queues_to_use != 1 || priv->mode != STMMAC_CHAIN_MODE ||
	    priv->extend_desc || priv->hw->desc != &ndesc_ops ||
	    (tx_q->tbs & STMMAC_TBS_AVAIL)) {
		netdev_err(priv->dev, "LED output needs one TX queue, chain mode and normal descriptors\n");
		return 1;
	}
	smp_rmb();	/* the module publishes init_skb_array last */
	owner = READ_ONCE(clt_dops.owner);
	if (!try_module_get(owner))
		return 1;

	n = clt_led_geometry(led);
	if (!n || led->width_segmented <= 0 ||
	    (size_t)led->height_segmented * led->stride * 3 > led->fb_size) {
		netdev_err(priv->dev, "LED output: %dx%d in %d segments does not fit a %zu-byte frame buffer\n",
			   led->width, led->height, led->segments, led->fb_size);
		module_put(owner);
		return 1;
	}
	pr_info("HMH 2 dma_txsize (%u), dma_tx_size (%u), priv->priv2.dma_tx_size(%u)\n", n, n, n);
	pr_info("HMH clt_width_from_hwc (%d), clt_height_from_hwc (%d), segment_count (%d), dma_txsize (%u), clt_width_segmented (%d),  clt_width_segmented_stride (%d), clt_height_segmented (%d)\n",
		led->width, led->height, led->segments, n, led->width_segmented, led->stride,
		led->height_segmented);

	/* the LAN view is 64 descriptors; 6.12 indexes it with STMMAC_NEXT_ENTRY (power of 2) */
	dma_conf->dma_tx_size = CLT_LED_LAN_DESCS;
	tx_q->tx_skbuff_dma = kcalloc(CLT_LED_LAN_DESCS, sizeof(*tx_q->tx_skbuff_dma), GFP_KERNEL);
	tx_q->tx_skbuff = kcalloc(CLT_LED_LAN_DESCS, sizeof(struct sk_buff *), GFP_KERNEL);
	bytes = (size_t)n * sizeof(struct dma_desc);
	r->ring_a = dma_alloc_coherent(priv->device, bytes, &r->ring_a_phy, GFP_KERNEL);
	r->ring_b = dma_alloc_coherent(priv->device, bytes, &r->ring_b_phy, GFP_KERNEL);
	r->size = n;
	r->owner = owner;
	r->started = false;
	if (!tx_q->tx_skbuff_dma || !tx_q->tx_skbuff || !r->ring_a || !r->ring_b)
		return -ENOMEM;	/* the caller's error path frees through stmmac_clt_led_free_tx() */

	/* stock "LED Display eth: clt_dma_tx_0(%p),  dma_tx_phy_0(%pad)." */
	pr_info("LED Display eth: clt_dma_tx_0(%p),  dma_tx_phy_0(%pad).\n", r->ring_b,
		&r->ring_b_phy);
	tx_q->dma_tx = r->ring_a + (n - CLT_LED_LAN_DESCS);
	tx_q->dma_tx_phy = r->ring_a_phy + (n - CLT_LED_LAN_DESCS) * sizeof(struct dma_desc);
	pr_info("priv->priv2.dma_tx_phy = 0x%llx, priv->dma_tx_phy = 0x%llx\n",
		(u64)r->ring_a_phy, (u64)tx_q->dma_tx_phy);
	return 0;
}

/* From __free_dma_tx_desc_resources(), after the LAN view's skbs are unmapped. Returns true when
 * the descriptor memory was an LED ring set (and is now freed); the caller still kfree()s the
 * two tx_skbuff arrays. */
bool stmmac_clt_led_free_tx(struct stmmac_priv *priv, struct stmmac_dma_conf *dma_conf, u32 queue)
{
	struct stmmac_clt_led_rings *r = &dma_conf->clt_led;
	size_t bytes = (size_t)r->size * sizeof(struct dma_desc);
	void (*release)(struct clt_led_priv *priv);

	if (queue != 0 || !r->size)
		return false;

	/* the module's frame/detect packets: the TX DMA of this set has stopped by now */
	release = READ_ONCE(clt_dops.release);
	if (r->started && release && priv->clt_led)
		release(&priv->clt_led->clt);
	if (r->ring_a)
		dma_free_coherent(priv->device, bytes, r->ring_a, r->ring_a_phy);
	if (r->ring_b)
		dma_free_coherent(priv->device, bytes, r->ring_b, r->ring_b_phy);
	module_put(r->owner);
	memset(r, 0, sizeof(*r));
	dma_conf->tx_queue[queue].dma_tx = NULL;
	return true;
}

/* stmmac_init_dma_engine(): stock stmmac_hw_setup programs the TX list base with the FULL ring
 * (priv->dma_tx_phy before the LAN view shift), i.e. ring A entry 0 -- the frame packet. */
dma_addr_t stmmac_clt_led_tx_base(struct stmmac_priv *priv, u32 chan, dma_addr_t base)
{
	if (chan == 0 && priv->dma_conf.clt_led.size)
		return priv->dma_conf.clt_led.ring_a_phy;
	return base;
}

/* stock stmmac_init_dma_chain @ ffffff8008581dd4 over the whole ring, then init_tx_desc
 * (own = 0, second_address_chained = 1) and des2 = 0 on every entry, as stock stmmac_open
 * does for priv->dma_tx (stmmac_clear_descriptors) and for clt_dma_tx_0 ("init second desc"). */
static void clt_led_init_ring(struct stmmac_priv *priv, struct dma_desc *ring, dma_addr_t phy,
			      unsigned int n)
{
	unsigned int i;

	for (i = 0; i < n; i++) {
		stmmac_init_tx_desc(priv, &ring[i], STMMAC_CHAIN_MODE, i == n - 1);
		ring[i].des2 = 0;
		ring[i].des3 = cpu_to_le32((u32)(i == n - 1 ? phy :
						  phy + (i + 1) * sizeof(struct dma_desc)));
	}
}

/*
 * The end of stock stmmac_open for the LED PHY, after the IRQ is requested: the rings are
 * built and owned by the module's init_skb_array (rk3328_dops+0x10), frame buffer 1 into ring A,
 * frame buffer 0 into ring B. Called at the end of __stmmac_open() and of stmmac_resume().
 *
 * The TX DMA was started by stmmac_hw_setup() on ring A entry 0 while it was not owned, so it
 * is suspended there; the stock kernel then writes no Transmit Poll Demand (the module's
 * init_skb_array only records the register's address), and neither does this port unless the
 * module's tx_poll_demand parameter asks for it.
 */
void stmmac_clt_led_start(struct stmmac_priv *priv)
{
	struct stmmac_clt_led *led = priv->clt_led;
	struct stmmac_clt_led_rings *r = &priv->dma_conf.clt_led;
	struct clt_led_priv *clt;
	unsigned int frame_len;

	if (!led || !r->size || !r->ring_a || !r->ring_b)
		return;
	clt = &led->clt;

	clt_led_init_ring(priv, r->ring_a, r->ring_a_phy, r->size);
	clt_led_init_ring(priv, r->ring_b, r->ring_b_phy, r->size);

	/* priv2, stock stmmac_open +0x1080..: dma_tx_size, cur_eth_mode = 0, dma_tx0/phy0, fb 0 */
	memset(clt, 0, sizeof(*clt));
	clt->dma_tx = r->ring_a;
	clt->dma_tx_size = r->size;
	clt->dma_tx_phy = r->ring_a_phy;
	clt->lan_or_led = 0;
	clt->cur_eth_mode = 0;
	clt->dma_tx0 = r->ring_b;
	clt->dma_tx_phy0 = r->ring_b_phy;
	clt->fb_virt0 = led->fb[0].virt;
	clt->fb_dma_addr0 = led->fb[0].dma;
	clt->ioaddr = priv->ioaddr;
	clt->device = priv->device;
	clt->mode = STMMAC_CHAIN_MODE;
	clt->phy_id = priv->dev->phydev ? priv->dev->phydev->phy_id : 0;
	clt->prepare_tx_desc = clt_prepare_tx_desc;
	clt->close_tx_desc = clt_close_tx_desc;
	clt->clear_tx_ic = clt_clear_tx_ic;
	clt->lan_tx_idle = clt_lan_tx_idle;
	clt->lan_tx_reset = clt_lan_tx_reset;
	clt->tx_lock = clt_tx_lock;
	clt->tx_unlock = clt_tx_unlock;
	led->ring_size = r->size;

	/* A row packet longer than 1518 bytes needs the MAC's 2K bit (MTU > 1500), longer than
	 * 2000 its JE bit (MTU > 2000): dwmac1000_core_init() sets them from the MTU at ifup, which
	 * is why stock init.rc sets eth1's MTU to 2020 before `ifup eth1`. */
	frame_len = CLT_LED_ROW_HEADER + 3 * led->width_segmented + ETH_FCS_LEN;
	if ((frame_len > 1518 && priv->dev->mtu <= 1500) ||
	    (frame_len > 2000 && priv->dev->mtu <= 2000))
		netdev_warn(priv->dev, "LED row packets are %u bytes but the MTU is %u: set it to 2020 before ifup, as stock init.rc does\n",
			    frame_len, priv->dev->mtu);

	/* each open starts in LED mode */
	WRITE_ONCE(clt_switch_led_display_now_led_display, 1);
	WRITE_ONCE(led->active, true);
	pr_info(" HMH giga priv->ioaddr (%p), (%p)\n", priv->ioaddr, priv->ioaddr + DMA_XMT_POLL_DEMAND);
	pr_info("HMH stmmac_init_phy:  %s: attached to PHY (UID 0x%x) Link = %d\n",
		netdev_name(priv->dev), clt->phy_id,
		priv->dev->phydev ? priv->dev->phydev->link : 0);

	clt_dops.init_skb_array(led->fb[1].virt, priv->device, clt, led->fb[1].dma, r->size,
				led->width_segmented, led->height_segmented, led->stride, NULL,
				led->segments);
	r->started = true;
}

/* Top of stmmac_release(): from here on the IRQ, xmit and tx_clean take the ordinary paths. The
 * rings stay allocated until free_dma_desc_resources(), after the TX DMA is stopped. */
void stmmac_clt_led_stop(struct stmmac_priv *priv)
{
	struct stmmac_clt_led *led = priv->clt_led;

	if (!led || !READ_ONCE(led->active))
		return;
	WRITE_ONCE(led->active, false);
	WRITE_ONCE(clt_switch_led_display_now_led_display, 0);
	synchronize_irq(priv->dev->irq);
	wake_up_interruptible_all(&led->vsync_wait);
}

/* stmmac_suspend(), after the DMA is stopped: as stop, and nothing left owned, so the TX DMA
 * started by stmmac_resume()'s stmmac_hw_setup() suspends at ring A entry 0 until
 * stmmac_clt_led_start() rebuilds the rings. */
void stmmac_clt_led_suspend(struct stmmac_priv *priv)
{
	struct stmmac_clt_led_rings *r = &priv->dma_conf.clt_led;
	unsigned int i;

	stmmac_clt_led_stop(priv);
	if (!r->size || !r->ring_a || !r->ring_b)
		return;
	for (i = 0; i < r->size; i++) {
		r->ring_a[i].des0 &= ~cpu_to_le32(TDES0_OWN);
		r->ring_b[i].des0 &= ~cpu_to_le32(TDES0_OWN);
	}
}

/*
 * clt_send_vsync @ ffffff80084e5964 was `if (global_vop && clt_vblank_enabled)
 * drm_crtc_handle_vblank()`: Android's compositor rendered the next picture on that vblank. The
 * NovaOS consumer is the player, through /dev/clt_led: one event per frame the TX DMA finished,
 * saying which frame buffer the DMA is sending now (ring A entry 0's chain pointer is the
 * routing change_own_a just set: ring B's entry 1 -> buffer 0, ring A's entry 1 -> buffer 1).
 */
static void clt_send_vsync(struct stmmac_clt_led *led)
{
	struct clt_led_priv *clt = &led->clt;

	led->vsync_ts = ktime_get_ns();
	led->vsync_sending = le32_to_cpu(clt->dma_tx->des3) ==
			     (u32)(clt->dma_tx_phy0 + sizeof(struct dma_desc)) ? 0 : 1;
	smp_wmb();
	WRITE_ONCE(led->vsync_seq, led->vsync_seq + 1);
	wake_up_interruptible_all(&led->vsync_wait);
}

/*
 * stmmac_dma_interrupt @ ffffff800857bc9c, the LED branch: with the display flag set, a TX
 * interrupt (handle_tx: the IC bit on the last row descriptor) is the end of a frame. Returns
 * false when the ordinary 6.12 handler should run instead.
 */
bool stmmac_clt_led_dma_interrupt(struct stmmac_priv *priv)
{
	struct stmmac_clt_led *led = priv->clt_led;
	struct stmmac_channel *ch;
	struct napi_struct *rx_napi;
	unsigned long flags;
	int status;

	if (!clt_led_running(priv))
		return false;

	status = stmmac_dma_interrupt_status(priv, priv->ioaddr, &priv->xstats, 0, DMA_DIR_RXTX);
	if (status & handle_tx) {
		int (*change_own_a)(struct clt_led_priv *priv) = READ_ONCE(clt_dops.change_own_a);

		if (change_own_a && change_own_a(&led->clt) && READ_ONCE(link_state) == 2)
			WRITE_ONCE(dma_times, READ_ONCE(dma_times) + 1);
		clt_send_vsync(led);
	} else if (status == tx_hard_error) {
		pr_info("tx_hard_error int status %x.\n", status);
	}

	/* stock scheduled NAPI for RX only when the same interrupt carried no TX event; 6.12's RX
	 * NAPI keeps the RX interrupt masked until it has run, so it is scheduled whenever RX is due */
	if ((status & handle_rx) && priv->plat->rx_queues_to_use) {
		ch = &priv->channel[0];
		rx_napi = priv->dma_conf.rx_queue[0].xsk_pool ? &ch->rxtx_napi : &ch->rx_napi;
		if (napi_schedule_prep(rx_napi)) {
			spin_lock_irqsave(&ch->lock, flags);
			stmmac_disable_dma_irq(priv, priv->ioaddr, 0, 1, 0);
			spin_unlock_irqrestore(&ch->lock, flags);
			__napi_schedule(rx_napi);
		}
	}
	return true;
}

/* stmmac_tx_clean @ ffffff800857f748: `if (priv == led_dev_priv && led_display) return;` */
bool stmmac_clt_led_owns_tx(struct stmmac_priv *priv, u32 queue)
{
	return queue == 0 && clt_led_running(priv);
}

/*
 * stmmac_xmit @ ffffff800857ff34 and __dev_queue_xmit: while the LED path owns the TX DMA, the
 * stack's packets for this port are dropped ("HMH Must free skb"). Stock busy-waited up to 30 ms
 * in __dev_queue_xmit first, then consumed the skb there; the drop here is immediate and counted.
 */
bool stmmac_clt_led_xmit_drop(struct stmmac_priv *priv, struct sk_buff *skb)
{
	if (!clt_led_running(priv))
		return false;
	net_dbg_ratelimited("%s: LED mode, dropping a packet\n", netdev_name(priv->dev));
	dev_core_stats_tx_dropped_inc(priv->dev);
	dev_kfree_skb_any(skb);
	return true;
}

/*
 * my_work_function @ ffffff800857f1e4: after the LED link comes up, up to five times: count the
 * frames for a second and, below five, restart the interface (stmmac_release, 1 s, stmmac_open).
 * link_state 2 while it runs keeps the restarts' own link events from re-arming it.
 */
static void clt_led_link_work(struct work_struct *work)
{
	struct stmmac_clt_led *led = container_of(work, struct stmmac_clt_led, link_work);
	struct net_device *ndev = led->priv->dev;
	int times = 5;

	WRITE_ONCE(link_state, 2);
	while (--times != -1) {
		WRITE_ONCE(dma_times, 0);
		msleep(1000);
		if (READ_ONCE(dma_times) > 4)
			break;
		rtnl_lock();
		if (netif_running(ndev)) {
			ndev->netdev_ops->ndo_stop(ndev);
			msleep(1000);
			if (ndev->netdev_ops->ndo_open(ndev))
				netdev_err(ndev, "LED link watchdog: reopen failed\n");
		}
		rtnl_unlock();
	}
	WRITE_ONCE(link_state, 3);
	WRITE_ONCE(dma_times, 0);
	pr_info("LWH-%s-%s-%d-dma_times(%d)-times(%d)\n", __FILE__, __func__, __LINE__,
		READ_ONCE(dma_times), times);
}

/* stmmac_adjust_link @ ffffff800858012c, its tail for eth1: arm the watchdog on link up. Only
 * while an LED ring set is up in LED mode: on NovaOS the port can also run as an ordinary port
 * (clt_led not loaded), where there are no frames to count. */
void stmmac_clt_led_link_change(struct stmmac_priv *priv, bool up)
{
	struct stmmac_clt_led *led = priv->clt_led;

	if (!led || priv != led_dev_priv || READ_ONCE(link_state) == 2)
		return;
	if (up && clt_led_running(priv)) {
		WRITE_ONCE(link_state, 1);
		queue_work(system_wq, &led->link_work);
	} else if (!up) {
		WRITE_ONCE(link_state, 0);
	}
}
