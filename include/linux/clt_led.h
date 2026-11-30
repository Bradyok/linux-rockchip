/* SPDX-License-Identifier: GPL-2.0 */
/*
 * Copyright (C) 2026 Olympian LED, Inc.
 *
 * The Colorlight C3 Pro LED mode: the contract between the stmmac GMAC side
 * (drivers/net/ethernet/stmicro/stmmac/stmmac_clt_led.c, CONFIG_STMMAC_CLT_LED) and the
 * receiver-card packet engine module clt_led.ko (CONFIG_CLT_LED).
 *
 * This is the NovaOS 6.12 form of what the stock C3 Pro kernel (4.4.179 #792, firmware 1.71.2)
 * and its lp855x_bl.ko shared:
 *
 *   - struct clt_led_dops  = rk3328_dops (@ ffffff80091e24c8), the hook table the kernel exports
 *     through get_rk3328_dops() (@ ffffff800857b358, EXPORT_SYMBOL) and the module fills. The
 *     byte offsets of the stock table are kept in the member comments.
 *   - struct clt_led_priv  = struct stmmac_priv_2 ("priv2", lp855x_bl.ko DWARF: dma_tx 0x00,
 *     dma_tx_size 0x08, dma_tx_phy 0x10, lan_or_led 0x18, cur_eth_mode 0x1c, dma_tx0 0x20,
 *     dma_tx_phy0 0x28, fb_virt0 0x30, fb_dma_addr0 0x38), followed by the handful of 4.4
 *     stmmac_priv members the stock module read directly (ioaddr, device, mode, phydev->phy_id,
 *     hw->desc->{prepare,close,clear_ic}_tx_desc, cur_tx/dirty_tx, tx_lock). 6.12's stmmac_priv
 *     is private to the driver and multi-queue, so those are handed over explicitly here instead.
 *
 * Evidence: the stock lp855x_bl.ko (its code, disassembly and DWARF) and the stock C3 Pro
 * kernel (its code and its kallsyms on the LED path). The deviations from stock are named
 * where they are made (stmmac_clt_led.c, and "NovaOS:" in clt_led.c).
 */
#ifndef _LINUX_CLT_LED_H
#define _LINUX_CLT_LED_H

#include <linux/types.h>

struct device;
struct dma_desc;	/* stmmac's 16-byte normal descriptor: des0 des1 des2 des3 */
struct module;

struct clt_led_priv {
	/* ---- struct stmmac_priv_2, stock member order ---- */
	struct dma_desc *dma_tx;	/* ring A: [frame pkt][rows...][detect][empty...][LAN 64] */
	unsigned int dma_tx_size;	/* descriptors in each ring: (H/64 + 1) * 64 + 64 */
	dma_addr_t dma_tx_phy;
	unsigned int lan_or_led;	/* 0 = LED, 1 = LAN (the sysfs lan_or_led node) */
	unsigned int cur_eth_mode;
	struct dma_desc *dma_tx0;	/* ring B: [unused][rows...][empty...] */
	dma_addr_t dma_tx_phy0;
	void *fb_virt0;			/* clt_rk_obj_virt0: the frame buffer ring B sends */
	dma_addr_t fb_dma_addr0;	/* clt_dma_addr0 */

	/* ---- what the stock module read from 4.4's stmmac_priv itself ---- */
	void __iomem *ioaddr;		/* priv->ioaddr: DMA regs at +0x1000 */
	struct device *device;		/* priv->device */
	int mode;			/* priv->mode: STMMAC_CHAIN_MODE (1) */
	u32 phy_id;			/* priv->phydev->phy_id */
	/* priv->hw->desc->..., with the 4.4 norm_desc.c semantics */
	void (*prepare_tx_desc)(struct dma_desc *p, int is_fs, int len, bool csum_flag, int mode);
	void (*close_tx_desc)(struct dma_desc *p);
	void (*clear_tx_ic)(struct dma_desc *p);
	/* priv->dirty_tx == priv->cur_tx on the LAN ring (the last 64 of ring A); both are
	 * reported through the pointers when they are non-NULL */
	bool (*lan_tx_idle)(struct clt_led_priv *priv, unsigned int *cur_tx,
			    unsigned int *dirty_tx);
	/* priv->cur_tx = priv->dirty_tx = 0 */
	void (*lan_tx_reset)(struct clt_led_priv *priv);
	/* spin_lock(&priv->tx_lock) / spin_unlock() */
	void (*tx_lock)(struct clt_led_priv *priv);
	void (*tx_unlock)(struct clt_led_priv *priv);
};

struct clt_led_dops {
	/* +0x00 set_brightness @ ffffff800857b520: called four times by the module's init, in
	 * this order: width, height, segments, frames per second (1..60) */
	void (*set_brightness)(int value);
	void *reserved_08;		/* +0x08: NULL in the stock image, nothing reads it */
	/* +0x10 filled by the module: build both rings (stmmac_open calls it) */
	void (*init_skb_array)(void *clt_rk_obj_virt, struct device *dev,
			       struct clt_led_priv *priv, dma_addr_t the_dma_addr,
			       int the_dma_txsize, int clt_width_segmented,
			       int clt_height_segmented, int clt_width_segmented_stride,
			       unsigned char *buffer, unsigned int clt_segments);
	void (*change_own_p)(void);	/* +0x18 filled by the module: a no-op in stock */
	/* +0x20 filled by the module: the frame flip, called from the TX DMA interrupt */
	int (*change_own_a)(struct clt_led_priv *priv);
	int (*request_switch_to_lan)(unsigned int lan_or_led);	/* +0x28 @ ffffff800857b334 */
	int (*request_switch_to_led)(unsigned int lan_or_led);	/* +0x30 @ ffffff800857b344 */

	/* NovaOS additions (no stock counterpart) */
	struct module *owner;		/* the filling module; pinned while a ring set exists */
	/* free what init_skb_array allocated; called after the TX DMA has stopped */
	void (*release)(struct clt_led_priv *priv);
};

/* get_rk3328_dops() */
struct clt_led_dops *clt_led_get_dops(void);

#endif /* _LINUX_CLT_LED_H */
