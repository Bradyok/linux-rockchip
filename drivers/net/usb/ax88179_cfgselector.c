// SPDX-License-Identifier: GPL-2.0-or-later
/*
 * ASIX AX88179A/B: the vendor configuration at enumeration
 *
 * Copyright (C) 2026 Olympian LED, Inc.
 *
 * The AX88179A/B (0b95:1790, bcdDevice 2.00) offers three configurations: 1 vendor-specific (ax88179_178a),
 * 2 CDC NCM (cdc_ncm), 3 CDC ECM. usb_choose_configuration() takes the first whose first interface is not
 * vendor-specific, so without this the adapter runs as CDC NCM, which reports no link from power-up until a USB
 * suspend/resume (cdc_ncm's ASIX kick) and carries no offloads. This usb_device_driver, built in so that it is there
 * before the bus is enumerated (like r8152's cfgselector), picks the vendor configuration instead, so the device is
 * configured once, in the mode ax88179_178a drives (its AX88179A support), and nothing switches it afterwards.
 *
 * ax88179_cfgselector.enable=0 (kernel command line, or /sys/module/ax88179_cfgselector/parameters/enable before
 * the adapter is plugged) leaves the choice to the core again: CDC NCM.
 */
#include <linux/module.h>
#include <linux/usb.h>

static bool enable = true;
module_param(enable, bool, 0644);
MODULE_PARM_DESC(enable, "configure an ASIX AX88179A/B in its vendor configuration (default: yes)");

static const struct usb_device_id ax88179a_cfgselector_table[] = {
	{ USB_DEVICE_VER(0x0b95, 0x1790, 0x0200, 0x0200) },
	{ }
};

static int ax88179a_cfgselector_choose_configuration(struct usb_device *udev)
{
	struct usb_host_config *c = udev->config;
	int i;

	if (!READ_ONCE(enable))
		return -ENODEV;

	for (i = 0; i < udev->descriptor.bNumConfigurations; i++, c++) {
		if (c->desc.bNumInterfaces &&
		    c->intf_cache[0]->altsetting->desc.bInterfaceClass == USB_CLASS_VENDOR_SPEC)
			return c->desc.bConfigurationValue;
	}
	return -ENODEV;
}

static struct usb_device_driver ax88179a_cfgselector_driver = {
	.name = "ax88179a-cfgselector",
	.choose_configuration = ax88179a_cfgselector_choose_configuration,
	.id_table = ax88179a_cfgselector_table,
	.generic_subclass = 1,
	.supports_autosuspend = 1,
};

static int __init ax88179a_cfgselector_init(void)
{
	return usb_register_device_driver(&ax88179a_cfgselector_driver, THIS_MODULE);
}
module_init(ax88179a_cfgselector_init);

MODULE_DESCRIPTION("ASIX AX88179A/B: the vendor configuration at enumeration");
MODULE_LICENSE("GPL");
