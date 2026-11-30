// SPDX-License-Identifier: GPL-2.0
/*
 * Copyright (C) 2026 Olympian LED, Inc.
 *
 * NovaStar COEX "dvp_camera": the FPGA's parallel (DVP) multiviewer output as a V4L2 sensor subdev.
 *
 * The COEX controllers (KU20/MX20/MX30/MX40 Pro/CX40 Pro/MX6000 Pro, RK3566) capture the sender
 * FPGA's composited multiviewer frame through the RK3566 CIF's DVP port: the board DT's i2c0
 * "fpga, camera"@3c node -> rkcif_dvp -> /dev/video0 (stream_cif_dvp_id0), which the stock
 * mvr_mjpeg and our coex-mvr encode to MJPEG on :8082. Nothing sits at I2C address 0x3c: the stock
 * driver never touches the bus. Its whole job is to describe the stream (8-bit BT.601 parallel,
 * YUYV8_2X8, 1920x1080, HSYNC/VSYNC active high, sampled on the rising PCLK edge) so rkcif_dvp can
 * complete its async graph and register the capture node.
 *
 * Reproduced from the stock KU20 V1.5.1.B2 kernel Image (boot_a of 26720A000007844, Android boot
 * image kernel md5 f075b87a9817c1c971bc4665d63cea7a, 4.19.193-rockchip-standard, built in, link-ordered
 * after gc8034), symbolised with vmlinux-to-elf (base 0xffffff8008080000):
 *   dvp_cam_probe            @ 0xffffff8008961274   dvp_cam_get_fmt          @ 0xffffff8008960d34
 *   dvp_cam_set_fmt          @ 0xffffff8008960af0   dvp_cam_enum_mbus_code   @ 0xffffff8008960a64
 *   dvp_cam_enum_frame_sizes @ 0xffffff8008960988   dvp_cam_g_mbus_config    @ 0xffffff800896093c
 *   dvp_cam_s_stream         @ 0xffffff80089610d4   dvp_cam_ioctl            @ 0xffffff8008960ed8
 *   dvp_cam_get_module_inf   @ 0xffffff8008960e6c   dvp_cam_open             @ 0xffffff8008961704
 *   dvp_cam_power            @ 0xffffff80089611b4   dvp_cam_s_ctrl           @ 0xffffff800896096c
 *   dvp_cam_remove           @ 0xffffff80089616a4   i2c_driver "dvp_camera"  @ 0xffffff8009523680
 *   format table (4 x 16 B) @ 0xffffff8008f47730, the one mode @ 0xffffff8008f47808 (1920x1080, 20),
 *   link_freq_menu_items @ 0xffffff8008f47848 (90 MHz), of_match "fpga, camera" @ 0xffffff8008f478f8,
 *   i2c_device_id "dvp_cam" @ 0xffffff8008f47a88.
 * The live stock unit agrees (a KU20 on V1.5.1.B2, its V4L2 media graph and /proc/rkcif_dvp):
 * entity "m00_b_dvp_camera 0-003c",
 * pad 0 [fmt:YUYV8_2X8/1920x1080 field:none colorspace:srgb] -> stream_cif_dvp_id0 [ENABLED];
 * /proc/rkcif_dvp "interface:BT601 href_pol:high active vsync_pol:high active", NV12 1920x1080 out,
 * ~19-20 fps (rate 51 ms), zero bus/pix/line/overflow errors.
 *
 * What differs from the vendor object, on purpose:
 *  - no avdd/dovdd/dvdd regulators: the vendor gets them (devm_regulator_bulk_get, 3) and never
 *    enables them; on 6.12 they would only log three "using dummy regulator" lines;
 *  - no s_power: the vendor's toggles a GPIO pointer the probe never sets (NULL, a no-op) and
 *    sleeps 2-5 ms + 10-20 ms around two progress printks; the probe's 7-10 ms sleep goes with it;
 *  - no V4L2_CID_TEST_PATTERN: the vendor's menu ("Disabled", "Vertical Color Bars") has a no-op
 *    s_ctrl, so it advertised a pattern it never produced;
 *  - no I2C_CLIENT_SCCB flag (the probe ORs 0x9000 into client->flags; nothing transfers);
 *  - TRY get_fmt returns the stored try format; the vendor's reports code 0x2009 (YVYU8_2X8), a
 *    code its own set_fmt refuses;
 *  - 6.12 additions the 6.12 rkcif needs: get_frame_interval (rkcif_update_sensor_info fails
 *    VIDIOC_STREAMON without it, capture.c:8328-8335; 4.19's rkcif had no such call) reporting the
 *    mode's 20 fps, and a one-entry enum_frame_interval (rkcif sizes its dummy buffer with it,
 *    capture.c:7178-7213); the try state is set up in init_state (the vendor's internal open).
 *
 * The probe is SYNCHRONOUS, as the vendor's (built in, default strategy), and must stay so: the
 * subdev has to be registered before the 6.12 rkcif's late_initcall rkcif_clr_unready_dev
 * (cif/dev.c:3494-3531), which completes the notifier without every connection still unbound.
 * The N-series FPGA_CSI port lost exactly that race with rkisp when it probed asynchronously
 * (kernel/patches/0055). Nothing here can defer: no clock, GPIO or regulator is taken.
 */

#include <linux/i2c.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/of_graph.h>
#include <linux/rk-camera-module.h>
#include <linux/slab.h>
#include <linux/version.h>
#include <media/v4l2-ctrls.h>
#include <media/v4l2-device.h>
#include <media/v4l2-event.h>
#include <media/v4l2-mediabus.h>
#include <media/v4l2-subdev.h>

#define DRIVER_VERSION		KERNEL_VERSION(0, 0x01, 0x00)	/* "driver version: 00.01.00" */

#define DVP_CAM_NAME		"dvp_camera"	/* i2c_driver name and rkmodule sensor name */
#define DVP_CAM_LINK_FREQ	90000000	/* @ 0xffffff8008f47848 (0x55d4a80) */
#define DVP_CAM_PIXEL_RATE	90000000	/* probe: v4l2_ctrl_new_std max/def 0x55d4a80 */
#define DVP_CAM_BUS_WIDTH	8		/* the stock rkcif_dvp endpoint's bus-width (KU20 V1.5.1) */

/*
 * g_mbus_config: type 0 (4.19 V4L2_MBUS_PARALLEL, "interface:BT601" in /proc/rkcif_dvp), flags
 * 0x54 = HSYNC_ACTIVE_HIGH | VSYNC_ACTIVE_HIGH | PCLK_SAMPLE_RISING (the same bit values on 6.12).
 */
#define DVP_CAM_MBUS_FLAGS	(V4L2_MBUS_HSYNC_ACTIVE_HIGH | V4L2_MBUS_VSYNC_ACTIVE_HIGH | \
				 V4L2_MBUS_PCLK_SAMPLE_RISING)

/* The format table @ 0xffffff8008f47730 in enum_mbus_code order; entry 0 is the default. */
static const u32 dvp_cam_codes[] = {
	MEDIA_BUS_FMT_YUYV8_2X8,	/* 0x2008: what the FPGA sends (live: YUYV8_2X8) */
	MEDIA_BUS_FMT_UYVY8_2X8,	/* 0x2006 */
	MEDIA_BUS_FMT_UYVY8_1X16,	/* 0x200f */
	MEDIA_BUS_FMT_YUYV8_1X16,	/* 0x2011 */
};

struct dvp_cam_mode {
	u32 width;
	u32 height;
	u32 fps;
};

/* The one mode @ 0xffffff8008f47808: u16 1920, u16 1080, u16 20 (the s_stream "@%d"). */
static const struct dvp_cam_mode dvp_cam_mode = {
	.width = 1920,
	.height = 1080,
	.fps = 20,
};

static const s64 link_freq_menu_items[] = {
	DVP_CAM_LINK_FREQ,
};

struct dvp_cam {
	struct i2c_client *client;
	struct v4l2_subdev sd;
	struct media_pad pad;
	struct v4l2_ctrl_handler hdl;
	struct mutex lock;		/* the vendor's "&dvp_cam->lock" */
	struct v4l2_mbus_framefmt fmt;	/* the ACTIVE format */
	bool streaming;
	u32 module_index;
	const char *module_facing;
	const char *module_name;
	const char *len_name;
};

static inline struct dvp_cam *to_dvp_cam(struct v4l2_subdev *sd)
{
	return container_of(sd, struct dvp_cam, sd);
}

static bool dvp_cam_code_supported(u32 code)
{
	unsigned int i;

	for (i = 0; i < ARRAY_SIZE(dvp_cam_codes); i++)
		if (dvp_cam_codes[i] == code)
			return true;
	return false;
}

/* The format dvp_cam_open and the probe initialise: the mode's size, YUYV8_2X8, progressive, sRGB. */
static void dvp_cam_default_fmt(struct v4l2_mbus_framefmt *fmt)
{
	memset(fmt, 0, sizeof(*fmt));
	fmt->width = dvp_cam_mode.width;
	fmt->height = dvp_cam_mode.height;
	fmt->code = dvp_cam_codes[0];
	fmt->field = V4L2_FIELD_NONE;
	fmt->colorspace = V4L2_COLORSPACE_SRGB;
}

/* The FPGA streams whenever it is configured: only the state is recorded (set_fmt refuses
 * ACTIVE changes while streaming, -EBUSY, as the vendor's does). */
static int dvp_cam_s_stream(struct v4l2_subdev *sd, int on)
{
	struct dvp_cam *cam = to_dvp_cam(sd);

	dev_info(&cam->client->dev, "%s: on: %d, %ux%u@%u\n", __func__, on,
		 dvp_cam_mode.width, dvp_cam_mode.height, dvp_cam_mode.fps);

	mutex_lock(&cam->lock);
	cam->streaming = !!on;
	mutex_unlock(&cam->lock);

	return 0;
}

static int dvp_cam_get_mbus_config(struct v4l2_subdev *sd, unsigned int pad,
				   struct v4l2_mbus_config *cfg)
{
	cfg->type = V4L2_MBUS_PARALLEL;
	cfg->bus.parallel.flags = DVP_CAM_MBUS_FLAGS;
	cfg->bus.parallel.bus_width = DVP_CAM_BUS_WIDTH;
	cfg->bus.parallel.data_shift = 0;

	return 0;
}

static int dvp_cam_enum_mbus_code(struct v4l2_subdev *sd,
				  struct v4l2_subdev_state *sd_state,
				  struct v4l2_subdev_mbus_code_enum *code)
{
	if (code->index >= ARRAY_SIZE(dvp_cam_codes))
		return -EINVAL;

	code->code = dvp_cam_codes[code->index];

	return 0;
}

static int dvp_cam_enum_frame_sizes(struct v4l2_subdev *sd,
				    struct v4l2_subdev_state *sd_state,
				    struct v4l2_subdev_frame_size_enum *fse)
{
	if (fse->index != 0)
		return -EINVAL;

	/* the vendor maps an unknown code to YUYV8_2X8 rather than failing */
	if (!dvp_cam_code_supported(fse->code))
		fse->code = dvp_cam_codes[0];

	fse->min_width = dvp_cam_mode.width;
	fse->max_width = dvp_cam_mode.width;
	fse->min_height = dvp_cam_mode.height;
	fse->max_height = dvp_cam_mode.height;

	return 0;
}

static int dvp_cam_enum_frame_interval(struct v4l2_subdev *sd,
				       struct v4l2_subdev_state *sd_state,
				       struct v4l2_subdev_frame_interval_enum *fie)
{
	struct dvp_cam *cam = to_dvp_cam(sd);

	if (fie->index != 0)
		return -EINVAL;
	if (fie->code && !dvp_cam_code_supported(fie->code))
		return -EINVAL;
	if ((fie->width && fie->width != dvp_cam_mode.width) ||
	    (fie->height && fie->height != dvp_cam_mode.height))
		return -EINVAL;

	if (!fie->code) {
		mutex_lock(&cam->lock);
		fie->code = cam->fmt.code;
		mutex_unlock(&cam->lock);
	}
	fie->width = dvp_cam_mode.width;
	fie->height = dvp_cam_mode.height;
	fie->interval.numerator = 1;
	fie->interval.denominator = dvp_cam_mode.fps;

	return 0;
}

static int dvp_cam_get_frame_interval(struct v4l2_subdev *sd,
				      struct v4l2_subdev_state *sd_state,
				      struct v4l2_subdev_frame_interval *fi)
{
	if (fi->pad != 0)
		return -EINVAL;

	fi->interval.numerator = 1;
	fi->interval.denominator = dvp_cam_mode.fps;

	return 0;
}

/* sd_state may be NULL for ACTIVE (rkcif asks with none). */
static int dvp_cam_get_fmt(struct v4l2_subdev *sd,
			   struct v4l2_subdev_state *sd_state,
			   struct v4l2_subdev_format *format)
{
	struct dvp_cam *cam = to_dvp_cam(sd);

	if (format->which == V4L2_SUBDEV_FORMAT_TRY) {
		if (!sd_state)
			return -EINVAL;
		format->format = *v4l2_subdev_state_get_format(sd_state, 0);
		return 0;
	}

	mutex_lock(&cam->lock);
	format->format = cam->fmt;
	mutex_unlock(&cam->lock);

	return 0;
}

/*
 * The size is always the one mode's; the code must be one of the four (-EINVAL else); field and
 * colorspace are progressive/sRGB. ACTIVE is refused while streaming.
 */
static int dvp_cam_set_fmt(struct v4l2_subdev *sd,
			   struct v4l2_subdev_state *sd_state,
			   struct v4l2_subdev_format *format)
{
	struct dvp_cam *cam = to_dvp_cam(sd);
	u32 code = format->format.code;

	if (!dvp_cam_code_supported(code))
		return -EINVAL;

	dvp_cam_default_fmt(&format->format);
	format->format.code = code;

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
	cam->fmt = format->format;
	mutex_unlock(&cam->lock);

	return 0;
}

static void dvp_cam_get_module_inf(struct dvp_cam *cam, struct rkmodule_inf *inf)
{
	memset(inf, 0, sizeof(*inf));
	strscpy(inf->base.sensor, DVP_CAM_NAME, sizeof(inf->base.sensor));
	strscpy(inf->base.module, cam->module_name, sizeof(inf->base.module));
	strscpy(inf->base.lens, cam->len_name, sizeof(inf->base.lens));
}

/* The vendor answers RKMODULE_GET_MODULE_INFO only (cmp against 0x8eb656c0), -ENOIOCTLCMD else. */
static long dvp_cam_ioctl(struct v4l2_subdev *sd, unsigned int cmd, void *arg)
{
	switch (cmd) {
	case RKMODULE_GET_MODULE_INFO:
		dvp_cam_get_module_inf(to_dvp_cam(sd), (struct rkmodule_inf *)arg);
		return 0;
	default:
		return -ENOIOCTLCMD;
	}
}

/* The try format of a new file handle (the vendor's internal open, dvp_cam_open). */
static int dvp_cam_init_state(struct v4l2_subdev *sd, struct v4l2_subdev_state *sd_state)
{
	dvp_cam_default_fmt(v4l2_subdev_state_get_format(sd_state, 0));

	return 0;
}

static const struct v4l2_subdev_core_ops dvp_cam_core_ops = {
	.log_status = v4l2_ctrl_subdev_log_status,
	.subscribe_event = v4l2_ctrl_subdev_subscribe_event,
	.unsubscribe_event = v4l2_event_subdev_unsubscribe,
	.ioctl = dvp_cam_ioctl,
};

static const struct v4l2_subdev_video_ops dvp_cam_video_ops = {
	.s_stream = dvp_cam_s_stream,
};

static const struct v4l2_subdev_pad_ops dvp_cam_pad_ops = {
	.enum_mbus_code = dvp_cam_enum_mbus_code,
	.enum_frame_size = dvp_cam_enum_frame_sizes,
	.enum_frame_interval = dvp_cam_enum_frame_interval,
	.get_fmt = dvp_cam_get_fmt,
	.set_fmt = dvp_cam_set_fmt,
	.get_frame_interval = dvp_cam_get_frame_interval,
	.get_mbus_config = dvp_cam_get_mbus_config,
};

static const struct v4l2_subdev_ops dvp_cam_ops = {
	.core = &dvp_cam_core_ops,
	.video = &dvp_cam_video_ops,
	.pad = &dvp_cam_pad_ops,
};

static const struct v4l2_subdev_internal_ops dvp_cam_internal_ops = {
	.init_state = dvp_cam_init_state,
};

static int dvp_cam_parse_of(struct dvp_cam *cam)
{
	struct device *dev = &cam->client->dev;
	struct device_node *node = dev->of_node;
	struct device_node *ep;
	int ret;

	ret = of_property_read_u32(node, RKMODULE_CAMERA_MODULE_INDEX, &cam->module_index);
	ret |= of_property_read_string(node, RKMODULE_CAMERA_MODULE_FACING, &cam->module_facing);
	ret |= of_property_read_string(node, RKMODULE_CAMERA_MODULE_NAME, &cam->module_name);
	ret |= of_property_read_string(node, RKMODULE_CAMERA_LENS_NAME, &cam->len_name);
	if (ret) {
		dev_err(dev, "could not get module information!\n");
		return -EINVAL;
	}

	/*
	 * The vendor requires an endpoint ("Failed to get endpoint") and parses it, but uses nothing
	 * from it: the stock sensor endpoint carries only remote-endpoint, and g_mbus_config is
	 * constant. Only its presence is checked here.
	 */
	ep = of_graph_get_next_endpoint(node, NULL);
	if (!ep) {
		dev_err(dev, "Failed to get endpoint\n");
		return -EINVAL;
	}
	of_node_put(ep);

	return 0;
}

static int dvp_cam_init_ctrls(struct dvp_cam *cam)
{
	struct v4l2_ctrl_handler *hdl = &cam->hdl;
	int ret;

	ret = v4l2_ctrl_handler_init(hdl, 2);
	if (ret)
		return ret;

	v4l2_ctrl_new_std(hdl, NULL, V4L2_CID_PIXEL_RATE,
			  0, DVP_CAM_PIXEL_RATE, 1, DVP_CAM_PIXEL_RATE);
	v4l2_ctrl_new_int_menu(hdl, NULL, V4L2_CID_LINK_FREQ,
			       ARRAY_SIZE(link_freq_menu_items) - 1, 0, link_freq_menu_items);
	if (hdl->error) {
		ret = hdl->error;
		dev_err(&cam->client->dev, "%s: control initialization error %d\n", __func__, ret);
		v4l2_ctrl_handler_free(hdl);
		return ret;
	}

	return 0;
}

static int dvp_cam_probe(struct i2c_client *client)
{
	struct device *dev = &client->dev;
	struct v4l2_subdev *sd;
	struct dvp_cam *cam;
	int ret;

	dev_info(dev, "driver version: %02x.%02x.%02x",
		 DRIVER_VERSION >> 16,
		 (DRIVER_VERSION & 0xff00) >> 8,
		 DRIVER_VERSION & 0x00ff);

	cam = devm_kzalloc(dev, sizeof(*cam), GFP_KERNEL);
	if (!cam)
		return -ENOMEM;

	cam->client = client;
	dvp_cam_default_fmt(&cam->fmt);
	mutex_init(&cam->lock);
	sd = &cam->sd;

	ret = dvp_cam_parse_of(cam);
	if (ret)
		goto err_mutex;

	ret = dvp_cam_init_ctrls(cam);
	if (ret)
		goto err_mutex;

	v4l2_i2c_subdev_init(sd, client, &dvp_cam_ops);
	sd->internal_ops = &dvp_cam_internal_ops;
	sd->ctrl_handler = &cam->hdl;
	sd->flags |= V4L2_SUBDEV_FL_HAS_DEVNODE | V4L2_SUBDEV_FL_HAS_EVENTS;

	cam->pad.flags = MEDIA_PAD_FL_SOURCE;
	sd->entity.function = MEDIA_ENT_F_CAM_SENSOR;
	ret = media_entity_pads_init(&sd->entity, 1, &cam->pad);
	if (ret < 0)
		goto err_free_hdl;

	/* "m00_b_dvp_camera 0-003c" on every COEX unit */
	snprintf(sd->name, sizeof(sd->name), "m%02d_%s_%s %s", cam->module_index,
		 strcmp(cam->module_facing, "back") == 0 ? "b" : "f",
		 DVP_CAM_NAME, dev_name(sd->dev));

	ret = v4l2_async_register_subdev_sensor(sd);
	if (ret < 0) {
		dev_err(dev, "v4l2 register subdev failed! err:%d\n", ret);
		goto err_clean_entity;
	}

	dev_info(dev, "%s sensor driver registered\n", sd->name);

	return 0;

err_clean_entity:
	media_entity_cleanup(&sd->entity);
err_free_hdl:
	v4l2_ctrl_handler_free(&cam->hdl);
err_mutex:
	mutex_destroy(&cam->lock);
	return ret;
}

static void dvp_cam_remove(struct i2c_client *client)
{
	struct v4l2_subdev *sd = i2c_get_clientdata(client);
	struct dvp_cam *cam = to_dvp_cam(sd);

	v4l2_async_unregister_subdev(sd);
	media_entity_cleanup(&sd->entity);
	v4l2_ctrl_handler_free(&cam->hdl);
	mutex_destroy(&cam->lock);
}

/* The vendor DT's compatible, space included (of_match @ 0xffffff8008f478f8). */
static const struct of_device_id dvp_cam_of_match[] = {
	{ .compatible = "fpga, camera" },
	{},
};
MODULE_DEVICE_TABLE(of, dvp_cam_of_match);

static const struct i2c_device_id dvp_cam_id[] = {
	{ "dvp_cam", 0 },	/* @ 0xffffff8008f47a88 */
	{},
};
MODULE_DEVICE_TABLE(i2c, dvp_cam_id);

static struct i2c_driver dvp_cam_driver = {
	.driver = {
		.name = DVP_CAM_NAME,
		.of_match_table = dvp_cam_of_match,
		/* synchronous: registered before rkcif_clr_unready_dev (file header) */
		.probe_type = PROBE_FORCE_SYNCHRONOUS,
	},
	.probe = dvp_cam_probe,
	.remove = dvp_cam_remove,
	.id_table = dvp_cam_id,
};

module_i2c_driver(dvp_cam_driver);

MODULE_DESCRIPTION("NovaStar COEX FPGA DVP multiviewer source (dvp_camera)");
MODULE_LICENSE("GPL");
