/* SPDX-License-Identifier: GPL-2.0-only */
/*
 * Copyright (C) 2026 Olympian LED, Inc.
 *
 * Colorlight C3 Pro LED mode for the stmmac GMAC: the hooks stmmac_main.c calls.
 * With CONFIG_STMMAC_CLT_LED unset every hook is an inline no-op and stmmac_main.c compiles to
 * the stock 6.12 driver. With it set, nothing changes either unless the MAC's device-tree node
 * carries `colorlight,led-output` (stmmac_clt_led_probe()).
 */
#ifndef __STMMAC_CLT_LED_H__
#define __STMMAC_CLT_LED_H__

#include <linux/clt_led.h>
#include <linux/miscdevice.h>
#include <linux/types.h>
#include <linux/wait.h>
#include <linux/workqueue.h>

struct sk_buff;
struct stmmac_priv;
struct stmmac_dma_conf;

/* The two frame buffers, stock clt_rk_obj0 / clt_rk_obj1. Ring B (dma_tx0) sends fb[0], ring A
 * (dma_tx) sends fb[1] -- the stock pairing (stmmac_open passes clt_rk_obj_virt1/clt_dma_addr1
 * to init_skb_array for dma_tx, and priv2.fb_virt0/fb_dma_addr0 = clt_rk_obj_virt0/clt_dma_addr0
 * for dma_tx0). */
struct stmmac_clt_led_fb {
	void *virt;
	dma_addr_t dma;
};

struct stmmac_clt_led {
	struct stmmac_priv *priv;
	struct clt_led_priv clt;		/* the "priv2" handed to the module */
	struct stmmac_clt_led_fb fb[2];
	size_t fb_size;

	/* the geometry of the ring set currently allocated (stmmac_open's computation) */
	int width, height, segments, fps;
	int width_segmented, stride, height_segmented;
	unsigned int ring_size;

	bool active;				/* LED mode running on this GMAC */

	/* clt_send_vsync(): one event per frame the TX DMA finished */
	wait_queue_head_t vsync_wait;
	u32 vsync_seq;
	u64 vsync_ts;				/* ktime_get_ns() of the TX interrupt */
	u32 vsync_sending;			/* frame buffer the DMA is sending now: 0 or 1 */

	struct work_struct link_work;		/* stock my_work_function */

	struct miscdevice misc;			/* /dev/clt_led (CONFIG_STMMAC_CLT_LED_DEV) */
};

/* Per ring set, inside struct stmmac_dma_conf so it follows the conf through memcpy()s. */
struct stmmac_clt_led_rings {
	struct dma_desc *ring_a;		/* priv2.dma_tx: tx_queue[0].dma_tx is its last 64 */
	dma_addr_t ring_a_phy;
	struct dma_desc *ring_b;		/* priv2.dma_tx0 */
	dma_addr_t ring_b_phy;
	unsigned int size;			/* descriptors per ring; 0 = not an LED ring set */
	struct module *owner;			/* the clt_led module, pinned */
	bool started;				/* init_skb_array ran on this set */
};

#if IS_ENABLED(CONFIG_STMMAC_CLT_LED)
bool stmmac_clt_led_probe(struct stmmac_priv *priv);
void stmmac_clt_led_remove(struct stmmac_priv *priv);
int stmmac_clt_led_alloc_tx(struct stmmac_priv *priv, struct stmmac_dma_conf *dma_conf,
			    u32 queue);
bool stmmac_clt_led_free_tx(struct stmmac_priv *priv, struct stmmac_dma_conf *dma_conf,
			    u32 queue);
dma_addr_t stmmac_clt_led_tx_base(struct stmmac_priv *priv, u32 chan, dma_addr_t base);
void stmmac_clt_led_start(struct stmmac_priv *priv);
void stmmac_clt_led_stop(struct stmmac_priv *priv);
void stmmac_clt_led_suspend(struct stmmac_priv *priv);
bool stmmac_clt_led_dma_interrupt(struct stmmac_priv *priv);
bool stmmac_clt_led_owns_tx(struct stmmac_priv *priv, u32 queue);
bool stmmac_clt_led_xmit_drop(struct stmmac_priv *priv, struct sk_buff *skb);
void stmmac_clt_led_link_change(struct stmmac_priv *priv, bool up);
#if IS_ENABLED(CONFIG_STMMAC_CLT_LED_DEV)
int stmmac_clt_led_fb_register(struct stmmac_clt_led *led);
#else
/* the frame source, stmmac_clt_led_fb.c, is kernel/patches/0031 */
static inline int stmmac_clt_led_fb_register(struct stmmac_clt_led *led) { return 0; }
#endif
#else
static inline bool stmmac_clt_led_probe(struct stmmac_priv *priv) { return false; }
static inline void stmmac_clt_led_remove(struct stmmac_priv *priv) { }
static inline int stmmac_clt_led_alloc_tx(struct stmmac_priv *priv,
					  struct stmmac_dma_conf *dma_conf, u32 queue)
{
	return 1;
}
static inline bool stmmac_clt_led_free_tx(struct stmmac_priv *priv,
					  struct stmmac_dma_conf *dma_conf, u32 queue)
{
	return false;
}
static inline dma_addr_t stmmac_clt_led_tx_base(struct stmmac_priv *priv, u32 chan,
						dma_addr_t base)
{
	return base;
}
static inline void stmmac_clt_led_start(struct stmmac_priv *priv) { }
static inline void stmmac_clt_led_stop(struct stmmac_priv *priv) { }
static inline void stmmac_clt_led_suspend(struct stmmac_priv *priv) { }
static inline bool stmmac_clt_led_dma_interrupt(struct stmmac_priv *priv) { return false; }
static inline bool stmmac_clt_led_owns_tx(struct stmmac_priv *priv, u32 queue) { return false; }
static inline bool stmmac_clt_led_xmit_drop(struct stmmac_priv *priv, struct sk_buff *skb)
{
	return false;
}
static inline void stmmac_clt_led_link_change(struct stmmac_priv *priv, bool up) { }
#endif

#endif /* __STMMAC_CLT_LED_H__ */
