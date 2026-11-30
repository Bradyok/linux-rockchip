// SPDX-License-Identifier: GPL-2.0
/*
 * Copyright (C) 2026 Olympian LED, Inc.
 *
 * NovaStar COEX "MIPI_CAM": the sender FPGA's MIPI CSI-2 video outputs as V4L2 sensor subdevs.
 *
 * The CX40 Pro and the MX6000/2000 Pro feed the RK3566 from the FPGA over MIPI CSI-2 as well as
 * over the DVP port every COEX board has (nova-fpga-dvp.c). Their DTs describe each output as a
 * camera: CX40 Pro /i2c-gpio5/mipi_cam0@3c ("fpga,mipi camera0", 2 lanes -> csi2-dphy1 ->
 * rkisp-vir0) and /i2c-gpio4/mipi_cam1@3c ("fpga,mipi camera1", 2 lanes -> csi2-dphy2 ->
 * mipi-csi2 -> rkcif_mipi_lvds); MX6000 /i2c@fe5c0000/mipi_cam0@3c (4 lanes -> csi2-dphy0 ->
 * mipi-csi2 -> rkcif_mipi_lvds). Unlike the DVP source this one is a real I2C slave: the FPGA
 * answers at 0x3c with 16-bit register addresses and 8-bit data, reports an id and a revision,
 * and starts, stops and test-patterns its CSI-2 transmitter on command.
 *
 * Reproduced from the driver built into the stock COEX kernel: CX40 Pro V1.5.1 boot/kernel
 * (pg fw 1722, md5 e3513f8f870ca565742c7e9b5b3867d7, 4.19.193-rockchip-standard), symbolised with
 * vmlinux-to-elf (base 0xffffff8008080000). The MX6000/2000 Pro V1.5.1 kernel (fw 1727, b04c64f1)
 * carries the same code instruction for instruction (only the string addresses move) and the same
 * tables:
 *   mipi_cam_probe            @ 0xffffff8008dc92fc   mipi_cam_s_stream          @ 0xffffff8008dc9188
 *   mipi_cam_read_reg         @ 0xffffff8008dc9040   mipi_cam_write_array       @ 0xffffff8008dc9120
 *   mipi_cam_write_reg        @ 0xffffff8008961f38   mipi_cam_set_ctrl          @ 0xffffff8008961fc8
 *   mipi_cam_get_fmt          @ 0xffffff8008961e0c   mipi_cam_set_fmt           @ 0xffffff8008962088
 *   mipi_cam_enum_mbus_code   @ 0xffffff8008961bbc   mipi_cam_enum_frame_sizes  @ 0xffffff8008961ed8
 *   mipi_cam_enum_frame_interval @ 0xffffff8008961c0c mipi_cam_g_mbus_config    @ 0xffffff8008961c6c
 *   mipi_cam_ioctl            @ 0xffffff8008961cf4   mipi_cam_open              @ 0xffffff8008961d84
 *   mipi_cam_remove           @ 0xffffff8008961d48   i2c_driver "MIPI_CAM"      @ 0xffffff8009523820
 *   supported_modes           @ 0xffffff8008f47e58   link_freq_menu_items       @ 0xffffff8008f47f28
 *   test-pattern menu         @ 0xffffff8008f47f48   global register list       @ 0xffffff8008f47f8a
 *   the mode's register list  @ 0xffffff8008f484d0   of_match                   @ 0xffffff8008f48048
 *
 * The register protocol (every byte the vendor driver puts on the bus):
 *   write  [reg >> 8, reg & 0xff, val]                        (i2c_master_send, 3 bytes)
 *   read   [reg >> 8, reg & 0xff] then N bytes, big-endian     (one i2c_transfer, two messages)
 *   probe      0x0050 <- 0x00; id = read16(0x0004), expected 0x1234 (a mismatch is only logged);
 *              revision = read8(0x0006)
 *   stream on  0x0050 <- 0x00, 0x0050 <- 0x01, 0x0040 <- 0x5a (the global list),
 *              0x0040 <- 0xa5 (the 1080p60 mode's list), the controls (test pattern: 0x0041),
 *              0x0011 <- 0x01
 *   stream off 0x0050 <- 0x00, 0x0011 <- 0x00
 *   set_fmt    0x0011 <- 0x00
 *   test pattern (V4L2_CID_TEST_PATTERN) 0x0041 <- 0 (off) or (index - 1) | 0x80
 * No register selects the pixel format: the vendor's set_fmt only logs "RGB888 24-bit" /
 * "YUV422 16-bit" (its mipi_cam_set_csi_color_space) and records the code.
 *
 * What the stream is: one mode, 1920x1080 at 60 fps (max_fps 10000/600000, hts 2200, vts 1125:
 * CEA 1080p60 timing), MEDIA_BUS_FMT_UYVY8_2X8 by default; a 600 MHz link (1200 Mbit/s per lane:
 * 2376 Mbit/s of 16-bit 148.5 MHz pixels over the CX40 Pro's two lanes); CSI-2 D-PHY, virtual
 * channel 0, continuous clock, the lane count from the DT endpoint.
 *
 * What differs from the vendor object, on purpose:
 *   - a TRY set_fmt changes nothing but the file handle's state (the vendor's also rewrote the
 *     active code and stopped the transmitter), and an ACTIVE set_fmt while streaming is refused
 *     with -EBUSY (the vendor's wrote 0x0011 <- 0 under a running stream and left its state
 *     "streaming", so the next STREAMON was a no-op and the capture stayed dark);
 *   - enum_frame_interval answers for every code set_fmt accepts, not UYVY8_2X8 alone;
 *   - get_frame_interval (6.12 rkcif_update_sensor_info fails VIDIOC_STREAMON without it,
 *     cif/capture.c:8328-8335) and init_state (the vendor's internal open) are the 6.12 forms;
 *   - V4L2_CID_VBLANK is accepted silently: nothing is programmed for it (the vendor's s_ctrl
 *     logged "Unhandled id" for it on every stream start);
 *   - RKMODULE_GET_MODULE_INFO returns the sensor name "MIPI_CAM" (the vendor's returned 0 and
 *     filled nothing);
 *   - a failed register write is logged; the stream still starts, as on stock;
 *   - dropped: the runtime-PM callbacks (the vendor never enables runtime PM, so they never run),
 *     the "debug" module parameter and its progress printks, the compat32 ioctl.
 *
 * The probe is SYNCHRONOUS and must stay so: both graphs this subdev completes belong to drivers
 * that give up on unbound connections at boot -- the 6.12 rkcif at late_initcall
 * rkcif_clr_unready_dev (cif/dev.c:3494-3531) and rkisp at late_initcall_sync
 * rkisp_clr_unready_dev (isp/dev.c:1120-1126), after which v4l2_async no longer matches the
 * subdev to them (the N-series FPGA_CSI port lost exactly this race, kernel/patches/0055). For
 * the same reason the CX40 Pro's buses must exist by then: /i2c-gpio4 and /i2c-gpio5 are served
 * by the built-in i2c-gpio with the vendor compatibles (kernel/patches/0061), not by a module.
 */

#include <linux/i2c.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/of_graph.h>
#include <linux/rk-camera-module.h>
#include <linux/slab.h>
#include <linux/unaligned.h>
#include <media/v4l2-ctrls.h>
#include <media/v4l2-device.h>
#include <media/v4l2-event.h>
#include <media/v4l2-fwnode.h>
#include <media/v4l2-subdev.h>

#define MIPI_CAM_NAME		"MIPI_CAM"	/* i2c_driver name (@ 0xffffff80091dafc3) */

#define MIPI_CAM_REG_STREAM	0x0011	/* 1 = transmit, 0 = stop */
#define MIPI_CAM_REG_UNLOCK	0x0040	/* 0x5a (global list), then 0xa5 (the mode's list) */
#define MIPI_CAM_REG_TEST	0x0041	/* 0 = off, 0x80 | (pattern - 1) */
#define MIPI_CAM_REG_ENABLE	0x0050	/* 0 at probe and stop; 0 then 1 at start */
#define MIPI_CAM_REG_ID		0x0004	/* 16 bits, 0x1234 */
#define MIPI_CAM_REG_REVISION	0x0006	/* 8 bits */
#define MIPI_CAM_ID		0x1234
#define MIPI_CAM_REG_END	0xffff	/* register list terminator */

#define MIPI_CAM_LINK_FREQ	600000000	/* @ 0xffffff8008f47f28 (0x23c34600) */
#define MIPI_CAM_PIXEL_RATE	300000000	/* probe: v4l2_ctrl_new_std max/def 0x11e1a300 */
#define MIPI_CAM_VBLANK_MAX	0x7fff		/* probe: VBLANK max = 0x7fff - height */

struct mipi_cam_reg {
	u16 addr;
	u8 val;
};

struct mipi_cam_mode {
	u32 width;
	u32 height;
	struct v4l2_fract max_fps;
	u32 hts_def;
	u32 vts_def;
	const struct mipi_cam_reg *reg_list;
};

/* The list every stream start writes first (@ 0xffffff8008f47f8a). */
static const struct mipi_cam_reg mipi_cam_global_regs[] = {
	{ MIPI_CAM_REG_UNLOCK, 0x5a },
	{ MIPI_CAM_REG_END, 0 },
};

/* The 1080p60 mode's list (@ 0xffffff8008f484d0). */
static const struct mipi_cam_reg mipi_cam_1080p60_regs[] = {
	{ MIPI_CAM_REG_UNLOCK, 0xa5 },
	{ MIPI_CAM_REG_END, 0 },
};

/* supported_modes @ 0xffffff8008f47e58: the one entry. */
static const struct mipi_cam_mode mipi_cam_mode = {
	.width = 1920,
	.height = 1080,
	.max_fps = { .numerator = 10000, .denominator = 600000 },
	.hts_def = 2200,
	.vts_def = 1125,
	.reg_list = mipi_cam_1080p60_regs,
};

static const s64 link_freq_menu_items[] = {
	MIPI_CAM_LINK_FREQ,
};

/* @ 0xffffff8008f47f48: index 0 writes 0, index N writes 0x80 | (N - 1). */
static const char * const mipi_cam_test_pattern_menu[] = {
	"Disabled",
	"Vertical Color Bar Type 1",
	"Vertical Color Bar Type 2",
	"Vertical Color Bar Type 3",
	"Vertical Color Bar Type 4",
};

/* enum_mbus_code order (@ 0xffffff8008961bbc); set_fmt also takes UYVY8_1X16. */
static const u32 mipi_cam_enum_codes[] = {
	MEDIA_BUS_FMT_RGB888_1X24,	/* 0x100a */
	MEDIA_BUS_FMT_UYVY8_2X8,	/* 0x2006, the probe's default */
};

struct mipi_cam {
	struct i2c_client *client;
	struct v4l2_subdev sd;
	struct media_pad pad;
	struct v4l2_ctrl_handler hdl;
	struct mutex lock;		/* the vendor's "&mipi->mutex" */
	struct v4l2_mbus_config_mipi_csi2 bus;
	u32 code;			/* the ACTIVE media bus code */
	bool streaming;
};

static inline struct mipi_cam *to_mipi_cam(struct v4l2_subdev *sd)
{
	return container_of(sd, struct mipi_cam, sd);
}

static bool mipi_cam_code_supported(u32 code)
{
	return code == MEDIA_BUS_FMT_UYVY8_2X8 || code == MEDIA_BUS_FMT_UYVY8_1X16 ||
	       code == MEDIA_BUS_FMT_RGB888_1X24;
}

/* mipi_cam_write_reg: [reg_hi, reg_lo, val] in one write. */
static int mipi_cam_write_reg(struct i2c_client *client, u16 reg, u8 val)
{
	u8 buf[3];
	int ret;

	put_unaligned_be16(reg, buf);
	buf[2] = val;
	ret = i2c_master_send(client, buf, sizeof(buf));
	if (ret != sizeof(buf)) {
		dev_warn(&client->dev, "write 0x%04x <- 0x%02x failed: %d\n", reg, val, ret);
		return ret < 0 ? ret : -EIO;
	}

	return 0;
}

/* mipi_cam_read_reg: [reg_hi, reg_lo], then len (1..4) bytes, big-endian. */
static int mipi_cam_read_reg(struct i2c_client *client, u16 reg, unsigned int len, u32 *val)
{
	struct i2c_msg msgs[2];
	u8 addr_be[2];
	u8 data_be[4] = { 0 };
	int ret;

	if (len < 1 || len > 4)
		return -EINVAL;

	put_unaligned_be16(reg, addr_be);
	msgs[0].addr = client->addr;
	msgs[0].flags = 0;
	msgs[0].len = sizeof(addr_be);
	msgs[0].buf = addr_be;
	msgs[1].addr = client->addr;
	msgs[1].flags = I2C_M_RD;
	msgs[1].len = len;
	msgs[1].buf = &data_be[4 - len];

	ret = i2c_transfer(client->adapter, msgs, ARRAY_SIZE(msgs));
	if (ret != ARRAY_SIZE(msgs))
		return ret < 0 ? ret : -EIO;

	*val = get_unaligned_be32(data_be);

	return 0;
}

/* mipi_cam_write_array: up to the 0xffff terminator, stopping at the first failure. */
static int mipi_cam_write_array(struct i2c_client *client, const struct mipi_cam_reg *regs)
{
	int ret = 0;

	for (; regs->addr != MIPI_CAM_REG_END; regs++) {
		ret = mipi_cam_write_reg(client, regs->addr, regs->val);
		if (ret)
			break;
	}

	return ret;
}

static void mipi_cam_default_fmt(struct v4l2_mbus_framefmt *fmt, u32 code)
{
	memset(fmt, 0, sizeof(*fmt));
	fmt->width = mipi_cam_mode.width;
	fmt->height = mipi_cam_mode.height;
	fmt->code = code;
	fmt->field = V4L2_FIELD_NONE;
	fmt->colorspace = V4L2_COLORSPACE_SMPTE170M;	/* get_fmt stores 1 */
}

/*
 * __mipi_cam_start_stream + mipi_cam_s_stream. Start: enable pulse, the two register lists, the
 * controls (the test pattern), then the transmitter. Stop: disable and stop.
 */
static int mipi_cam_s_stream(struct v4l2_subdev *sd, int on)
{
	struct mipi_cam *cam = to_mipi_cam(sd);
	struct i2c_client *client = cam->client;
	int ret;

	mutex_lock(&cam->lock);
	if (cam->streaming == !!on)
		goto unlock;

	if (on) {
		mipi_cam_write_reg(client, MIPI_CAM_REG_ENABLE, 0);
		mipi_cam_write_reg(client, MIPI_CAM_REG_ENABLE, 1);
		mipi_cam_write_array(client, mipi_cam_global_regs);
		mipi_cam_write_array(client, mipi_cam_mode.reg_list);
		mutex_unlock(&cam->lock);
		ret = v4l2_ctrl_handler_setup(&cam->hdl);
		mutex_lock(&cam->lock);
		if (ret)
			dev_err(&client->dev, "%s: control setup failed: %d\n", __func__, ret);
		mipi_cam_write_reg(client, MIPI_CAM_REG_STREAM, 1);
	} else {
		mipi_cam_write_reg(client, MIPI_CAM_REG_ENABLE, 0);
		mipi_cam_write_reg(client, MIPI_CAM_REG_STREAM, 0);
	}
	cam->streaming = !!on;

unlock:
	mutex_unlock(&cam->lock);

	return 0;
}

/* g_mbus_config: CSI-2 D-PHY, the endpoint's lanes, channel 0, continuous clock. */
static int mipi_cam_get_mbus_config(struct v4l2_subdev *sd, unsigned int pad,
				    struct v4l2_mbus_config *cfg)
{
	struct mipi_cam *cam = to_mipi_cam(sd);

	cfg->type = V4L2_MBUS_CSI2_DPHY;
	cfg->bus.mipi_csi2 = cam->bus;

	return 0;
}

static int mipi_cam_enum_mbus_code(struct v4l2_subdev *sd,
				   struct v4l2_subdev_state *sd_state,
				   struct v4l2_subdev_mbus_code_enum *code)
{
	if (code->index >= ARRAY_SIZE(mipi_cam_enum_codes))
		return -EINVAL;

	code->code = mipi_cam_enum_codes[code->index];

	return 0;
}

/* One size for every code, as the vendor's. */
static int mipi_cam_enum_frame_sizes(struct v4l2_subdev *sd,
				     struct v4l2_subdev_state *sd_state,
				     struct v4l2_subdev_frame_size_enum *fse)
{
	if (fse->index != 0)
		return -EINVAL;

	fse->min_width = mipi_cam_mode.width;
	fse->max_width = mipi_cam_mode.width;
	fse->min_height = mipi_cam_mode.height;
	fse->max_height = mipi_cam_mode.height;

	return 0;
}

static int mipi_cam_enum_frame_interval(struct v4l2_subdev *sd,
					struct v4l2_subdev_state *sd_state,
					struct v4l2_subdev_frame_interval_enum *fie)
{
	if (fie->index != 0)
		return -EINVAL;
	if (fie->code && !mipi_cam_code_supported(fie->code))
		return -EINVAL;
	if ((fie->width && fie->width != mipi_cam_mode.width) ||
	    (fie->height && fie->height != mipi_cam_mode.height))
		return -EINVAL;

	if (!fie->code)
		fie->code = MEDIA_BUS_FMT_UYVY8_2X8;
	fie->width = mipi_cam_mode.width;
	fie->height = mipi_cam_mode.height;
	fie->interval = mipi_cam_mode.max_fps;

	return 0;
}

static int mipi_cam_get_frame_interval(struct v4l2_subdev *sd,
				       struct v4l2_subdev_state *sd_state,
				       struct v4l2_subdev_frame_interval *fi)
{
	if (fi->pad != 0)
		return -EINVAL;

	fi->interval = mipi_cam_mode.max_fps;

	return 0;
}

/* sd_state may be NULL for ACTIVE (csi2-dphy and rkcif ask with none). */
static int mipi_cam_get_fmt(struct v4l2_subdev *sd,
			    struct v4l2_subdev_state *sd_state,
			    struct v4l2_subdev_format *format)
{
	struct mipi_cam *cam = to_mipi_cam(sd);

	if (format->which == V4L2_SUBDEV_FORMAT_TRY) {
		if (!sd_state)
			return -EINVAL;
		format->format = *v4l2_subdev_state_get_format(sd_state, 0);
		return 0;
	}

	mutex_lock(&cam->lock);
	mipi_cam_default_fmt(&format->format, cam->code);
	mutex_unlock(&cam->lock);

	return 0;
}

/*
 * The size is always the mode's; the code one of UYVY8_2X8, UYVY8_1X16, RGB888_1X24 (-EINVAL
 * else). ACTIVE records the code and stops the transmitter (0x0011 <- 0), as the vendor's.
 */
static int mipi_cam_set_fmt(struct v4l2_subdev *sd,
			    struct v4l2_subdev_state *sd_state,
			    struct v4l2_subdev_format *format)
{
	struct mipi_cam *cam = to_mipi_cam(sd);
	u32 code = format->format.code;

	if (!mipi_cam_code_supported(code))
		return -EINVAL;

	mipi_cam_default_fmt(&format->format, code);

	if (format->which == V4L2_SUBDEV_FORMAT_TRY) {
		if (!sd_state)
			return -EINVAL;
		*v4l2_subdev_state_get_format(sd_state, 0) = format->format;
		return 0;
	}

	mutex_lock(&cam->lock);
	if (cam->streaming) {
		mutex_unlock(&cam->lock);
		return -EBUSY;
	}
	cam->code = code;
	mipi_cam_write_reg(cam->client, MIPI_CAM_REG_STREAM, 0);
	mutex_unlock(&cam->lock);

	dev_dbg(&cam->client->dev, "%s: %s\n", __func__,
		code == MEDIA_BUS_FMT_RGB888_1X24 ? "RGB888 24-bit" : "YUV422 16-bit");

	return 0;
}

static long mipi_cam_ioctl(struct v4l2_subdev *sd, unsigned int cmd, void *arg)
{
	struct rkmodule_inf *inf = arg;

	switch (cmd) {
	case RKMODULE_GET_MODULE_INFO:
		memset(inf, 0, sizeof(*inf));
		strscpy(inf->base.sensor, MIPI_CAM_NAME, sizeof(inf->base.sensor));
		return 0;
	default:
		return -ENOIOCTLCMD;
	}
}

/* The try format of a new file handle (the vendor's internal open, mipi_cam_open). */
static int mipi_cam_init_state(struct v4l2_subdev *sd, struct v4l2_subdev_state *sd_state)
{
	mipi_cam_default_fmt(v4l2_subdev_state_get_format(sd_state, 0), MEDIA_BUS_FMT_UYVY8_2X8);

	return 0;
}

static int mipi_cam_s_ctrl(struct v4l2_ctrl *ctrl)
{
	struct mipi_cam *cam = container_of(ctrl->handler, struct mipi_cam, hdl);

	switch (ctrl->id) {
	case V4L2_CID_TEST_PATTERN:
		return mipi_cam_write_reg(cam->client, MIPI_CAM_REG_TEST,
					  ctrl->val ? (ctrl->val - 1) | 0x80 : 0);
	case V4L2_CID_VBLANK:
		return 0;	/* the FPGA's timing is fixed; nothing to program */
	default:
		dev_warn(&cam->client->dev, "%s: unhandled id 0x%x, val 0x%x\n", __func__,
			 ctrl->id, ctrl->val);
		return 0;
	}
}

static const struct v4l2_ctrl_ops mipi_cam_ctrl_ops = {
	.s_ctrl = mipi_cam_s_ctrl,
};

static const struct v4l2_subdev_core_ops mipi_cam_core_ops = {
	.log_status = v4l2_ctrl_subdev_log_status,
	.subscribe_event = v4l2_ctrl_subdev_subscribe_event,
	.unsubscribe_event = v4l2_event_subdev_unsubscribe,
	.ioctl = mipi_cam_ioctl,
};

static const struct v4l2_subdev_video_ops mipi_cam_video_ops = {
	.s_stream = mipi_cam_s_stream,
};

static const struct v4l2_subdev_pad_ops mipi_cam_pad_ops = {
	.enum_mbus_code = mipi_cam_enum_mbus_code,
	.enum_frame_size = mipi_cam_enum_frame_sizes,
	.enum_frame_interval = mipi_cam_enum_frame_interval,
	.get_fmt = mipi_cam_get_fmt,
	.set_fmt = mipi_cam_set_fmt,
	.get_frame_interval = mipi_cam_get_frame_interval,
	.get_mbus_config = mipi_cam_get_mbus_config,
};

static const struct v4l2_subdev_ops mipi_cam_ops = {
	.core = &mipi_cam_core_ops,
	.video = &mipi_cam_video_ops,
	.pad = &mipi_cam_pad_ops,
};

static const struct v4l2_subdev_internal_ops mipi_cam_internal_ops = {
	.init_state = mipi_cam_init_state,
};

static int mipi_cam_parse_of(struct mipi_cam *cam)
{
	struct device *dev = &cam->client->dev;
	struct v4l2_fwnode_endpoint endpoint = { .bus_type = V4L2_MBUS_CSI2_DPHY };
	struct device_node *ep;
	int ret;

	ep = of_graph_get_next_endpoint(dev->of_node, NULL);
	if (!ep) {
		dev_err(dev, "missing endpoint node\n");
		return -EINVAL;
	}

	ret = v4l2_fwnode_endpoint_alloc_parse(of_fwnode_handle(ep), &endpoint);
	of_node_put(ep);
	if (ret) {
		dev_err(dev, "failed to parse endpoint\n");
		return ret;
	}

	/* the vendor's g_mbus_config refuses any lane count but 1-4 */
	if (endpoint.bus.mipi_csi2.num_data_lanes < 1 || endpoint.bus.mipi_csi2.num_data_lanes > 4) {
		dev_err(dev, "endpoint has %u data lanes, not 1-4\n",
			endpoint.bus.mipi_csi2.num_data_lanes);
		ret = -EINVAL;
	} else {
		cam->bus = endpoint.bus.mipi_csi2;
		dev_info(dev, "%u-lane MIPI is used.\n", cam->bus.num_data_lanes);
	}

	v4l2_fwnode_endpoint_free(&endpoint);
	return ret;
}

static int mipi_cam_init_ctrls(struct mipi_cam *cam)
{
	const struct mipi_cam_mode *mode = &mipi_cam_mode;
	struct v4l2_ctrl_handler *hdl = &cam->hdl;
	struct v4l2_ctrl *ctrl;
	u32 hblank = mode->hts_def - mode->width;
	u32 vblank = mode->vts_def - mode->height;
	int ret;

	ret = v4l2_ctrl_handler_init(hdl, 5);
	if (ret)
		return ret;
	hdl->lock = &cam->lock;

	ctrl = v4l2_ctrl_new_int_menu(hdl, NULL, V4L2_CID_LINK_FREQ,
				      ARRAY_SIZE(link_freq_menu_items) - 1, 0, link_freq_menu_items);
	if (ctrl)
		ctrl->flags |= V4L2_CTRL_FLAG_READ_ONLY;
	v4l2_ctrl_new_std(hdl, NULL, V4L2_CID_PIXEL_RATE,
			  0, MIPI_CAM_PIXEL_RATE, 1, MIPI_CAM_PIXEL_RATE);
	ctrl = v4l2_ctrl_new_std(hdl, NULL, V4L2_CID_HBLANK, hblank, hblank, 1, hblank);
	if (ctrl)
		ctrl->flags |= V4L2_CTRL_FLAG_READ_ONLY;
	v4l2_ctrl_new_std(hdl, &mipi_cam_ctrl_ops, V4L2_CID_VBLANK,
			  vblank, MIPI_CAM_VBLANK_MAX - mode->height, 1, vblank);
	v4l2_ctrl_new_std_menu_items(hdl, &mipi_cam_ctrl_ops, V4L2_CID_TEST_PATTERN,
				     ARRAY_SIZE(mipi_cam_test_pattern_menu) - 1, 0, 0,
				     mipi_cam_test_pattern_menu);
	if (hdl->error) {
		ret = hdl->error;
		dev_err(&cam->client->dev, "Failed to init controls(%d)\n", ret);
		v4l2_ctrl_handler_free(hdl);
		return ret;
	}

	return 0;
}

/*
 * mipi_cam_check_sensor_id: the FPGA's id and revision. Neither result stops the probe (the
 * vendor's registers the subdev whatever it reads): the FPGA may not be configured yet at boot,
 * and the graph must still complete before rkcif/rkisp give up on it.
 */
static void mipi_cam_check_sensor_id(struct mipi_cam *cam)
{
	struct device *dev = &cam->client->dev;
	u32 id = 0, rev = 0;
	int ret;

	ret = mipi_cam_read_reg(cam->client, MIPI_CAM_REG_ID, 2, &id);
	if (ret || id != MIPI_CAM_ID)
		dev_err(dev, "Unexpected sensor id(%04x), ret(%d)\n", id, ret);
	ret = mipi_cam_read_reg(cam->client, MIPI_CAM_REG_REVISION, 1, &rev);
	if (ret)
		dev_err(dev, "Read chip revision register error\n");
	dev_info(dev, "Detected FPGA MIPI CAM sensor(0x%04x), REVISION 0x%x\n", id, rev);
}

static int mipi_cam_probe(struct i2c_client *client)
{
	struct device *dev = &client->dev;
	struct v4l2_subdev *sd;
	struct mipi_cam *cam;
	int ret;

	cam = devm_kzalloc(dev, sizeof(*cam), GFP_KERNEL);
	if (!cam)
		return -ENOMEM;

	cam->client = client;
	cam->code = MEDIA_BUS_FMT_UYVY8_2X8;
	mutex_init(&cam->lock);
	sd = &cam->sd;

	ret = mipi_cam_parse_of(cam);
	if (ret)
		goto err_mutex;

	v4l2_i2c_subdev_init(sd, client, &mipi_cam_ops);
	sd->internal_ops = &mipi_cam_internal_ops;
	sd->flags |= V4L2_SUBDEV_FL_HAS_DEVNODE | V4L2_SUBDEV_FL_HAS_EVENTS;

	ret = mipi_cam_init_ctrls(cam);
	if (ret)
		goto err_mutex;
	sd->ctrl_handler = &cam->hdl;

	mipi_cam_write_reg(client, MIPI_CAM_REG_ENABLE, 0);
	mipi_cam_check_sensor_id(cam);

	cam->pad.flags = MEDIA_PAD_FL_SOURCE;
	sd->entity.function = MEDIA_ENT_F_CAM_SENSOR;
	ret = media_entity_pads_init(&sd->entity, 1, &cam->pad);
	if (ret < 0) {
		dev_err(dev, "media entity init failed.\n");
		goto err_free_hdl;
	}

	/* "mmipi_cam_MIPI_CAM <bus>-003c": the vendor's own format (@ 0xffffff80091dafcc) */
	snprintf(sd->name, sizeof(sd->name), "mmipi_cam_%s %s", MIPI_CAM_NAME, dev_name(sd->dev));

	ret = v4l2_async_register_subdev_sensor(sd);
	if (ret < 0) {
		dev_err(dev, "v4l2 register failed.\n");
		goto err_clean_entity;
	}

	dev_info(dev, "%s registered\n", sd->name);

	return 0;

err_clean_entity:
	media_entity_cleanup(&sd->entity);
err_free_hdl:
	v4l2_ctrl_handler_free(&cam->hdl);
err_mutex:
	mutex_destroy(&cam->lock);
	return ret;
}

static void mipi_cam_remove(struct i2c_client *client)
{
	struct v4l2_subdev *sd = i2c_get_clientdata(client);
	struct mipi_cam *cam = to_mipi_cam(sd);

	v4l2_async_unregister_subdev(sd);
	media_entity_cleanup(&sd->entity);
	v4l2_ctrl_handler_free(&cam->hdl);
	mutex_destroy(&cam->lock);
}

/* The vendor DT's compatibles, the space included (of_match @ 0xffffff8008f48048). */
static const struct of_device_id mipi_cam_of_match[] = {
	{ .compatible = "fpga,mipi camera0" },
	{ .compatible = "fpga,mipi camera1" },
	{},
};
MODULE_DEVICE_TABLE(of, mipi_cam_of_match);

static const struct i2c_device_id mipi_cam_id[] = {
	{ "fpga,mipi camera0", 0 },	/* @ 0xffffff8008f47fe8 */
	{ "fpga,mipi camera1", 0 },
	{},
};
MODULE_DEVICE_TABLE(i2c, mipi_cam_id);

static struct i2c_driver mipi_cam_driver = {
	.driver = {
		.name = MIPI_CAM_NAME,
		.of_match_table = mipi_cam_of_match,
		/* synchronous: registered before rkcif/rkisp clear unready subdevs (file header) */
		.probe_type = PROBE_FORCE_SYNCHRONOUS,
	},
	.probe = mipi_cam_probe,
	.remove = mipi_cam_remove,
	.id_table = mipi_cam_id,
};

module_i2c_driver(mipi_cam_driver);

MODULE_DESCRIPTION("NovaStar COEX FPGA MIPI CSI-2 video source (MIPI_CAM)");
MODULE_LICENSE("GPL");
