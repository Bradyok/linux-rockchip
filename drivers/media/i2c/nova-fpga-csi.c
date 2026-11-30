// SPDX-License-Identifier: GPL-2.0
/*
 * Copyright (C) 2026 Olympian LED, Inc.
 *
 * NovaStar N-series "FPGA_CSI": the FPGA's MIPI CSI-2 preview output as a V4L2 sensor subdev.
 *
 * The PixelHue N10/N20/P10/P20 main board feeds the RK3566 ISP from an FPGA, not from an HDMI
 * bridge chip. The vendor DT names the source after the Rockchip LT6911C template it was built
 * from (i2c4 lontium,lt6911c@3b -> csi2-dphy0 -> rkisp-vir0), but the stock 4.19 kernel binds that
 * compatible to a driver of its own, "FPGA_CSI", and has no LT6911C driver at all. Nothing sits
 * at I2C address 0x3b: the driver never touches the bus. Its whole job is to describe the stream
 * (2-lane CSI-2, UYVY8_2X8, 1920x1080, 400 MHz link) so csi2-dphy0 and rkisp-vir0 can complete
 * their async graph and register the capture nodes the vendor venc (liveMedia_test_ctm, Rockit VI
 * on /dev/video0) and our pixelhue-venc capture from, and to pulse the FPGA's reset line once.
 *
 * Reproduced from the stock N20 V2.0.0 kernel Image (boot_b, md5 0b13713d83fffaaeecdbd126a677231d,
 * 4.19.193), symbolised with vmlinux-to-elf (base 0xffffff8008080000):
 *   fpga_csi_probe            @ 0xffffff8008dc20b8   fpga_csi_get_fmt          @ 0xffffff8008984178
 *   fpga_csi_set_fmt          @ 0xffffff800898429c   fpga_csi_enum_mbus_code   @ 0xffffff8008984080
 *   fpga_csi_enum_frame_sizes @ 0xffffff80089840c0   fpga_csi_g_mbus_config    @ 0xffffff8008983fdc
 *   fpga_csi_s_stream         @ 0xffffff8008984064   fpga_csi_ioctl            @ 0xffffff8008984208
 *   fpga_csi_remove           @ 0xffffff8008984134   i2c_driver "FPGA_CSI"     @ 0xffffff800951fd78
 *   supported modes (7 x u32 each) @ 0xffffff8008f4e380, link_freq_menu_items @ 0xffffff8008f4e3c8,
 *   of_match "lontium,lt6911c" @ 0xffffff8008f4e418.
 * Stock boot log (an N20 on stock firmware):
 * "FPGA_CSI 4-003b: driver version: 00.01.00", "dphy0 matches m00_b_FPGA_CSI 4-003b",
 * "rkisp-vir0: Async subdev notifier completed", "m00_b_FPGA_CSI 4-003b: lt6911c found @ 0x76
 * (rk3x-i2c)"; at stream-on "rockchip-csi2-dphy0: dphy0, data_rate_mbps 800".
 *
 * What differs from the vendor object, on purpose: the "fpga csi probe N!" progress printks are
 * gone; the reset GPIO is released with devm_gpiod_put() (the vendor gpiod_put()s a devm
 * descriptor, which devres frees a second time on unbind); the unused debug module parameter and
 * the set_fmt write of a link-frequency menu index that does not exist (the vendor asks for index 1
 * of a one-entry menu for 720x576/720x480, which no mode here has) are dropped.
 *
 * The probe is SYNCHRONOUS, as the vendor's, and must stay so: the subdev has to be registered
 * before the 6.12 rkisp's late_initcall_sync rkisp_clr_unready_dev (isp/dev.c:1120-1126), which
 * drops every connection its graph's notifiers have not bound yet and completes them without it.
 * An asynchronous probe (its 422 ms reset first) registered after that on the N20
 * (24B25A000002123, 2026-09-27: "rkisp rkisp-vir0: clear unready subdev num: 1" at 6.53 s, the
 * subdev at 6.73 s): csi2-dphy0 never logged "dphy0 matches m00_b_FPGA_CSI 4-003b", the sensor was
 * not in the media graph, and every VIDIOC_STREAMON failed -ENODEV.
 */

#include <linux/delay.h>
#include <linux/gpio/consumer.h>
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
#include <media/v4l2-fwnode.h>
#include <media/v4l2-subdev.h>

#define DRIVER_VERSION		KERNEL_VERSION(0, 0x01, 0x00)	/* "driver version: 00.01.00" */

#define FPGA_CSI_NAME		"FPGA_CSI"	/* i2c_driver name and rkmodule sensor name */
#define FPGA_CSI_LINK_FREQ	400000000	/* @ 0xffffff8008f4e3c8 */
#define FPGA_CSI_PIXEL_RATE	400000000	/* probe: v4l2_ctrl_new_std max/def 0x17d78400 */
#define FPGA_CSI_MBUS_CODE	MEDIA_BUS_FMT_UYVY8_2X8	/* 0x2006, enum_mbus_code / set_fmt */
#define FPGA_CSI_WIDTH		1920	/* get_fmt stores 0x780 x 0x438, progressive */
#define FPGA_CSI_HEIGHT		1080

struct fpga_csi_mode {
	u32 width;
	u32 height;
	struct v4l2_fract max_fps;
	u32 hts_def;
	u32 vts_def;
	u32 exp_def;
};

/* The two entries at 0xffffff8008f4e380; the probe selects entry 1 (1080p) as the current mode. */
static const struct fpga_csi_mode supported_modes[] = {
	{
		.width = 3840,
		.height = 2160,
		.max_fps = { .numerator = 10000, .denominator = 150000 },
		.hts_def = 4400,
		.vts_def = 2250,
	}, {
		.width = 1920,
		.height = 1080,
		.max_fps = { .numerator = 10000, .denominator = 600000 },
		.hts_def = 2200,
		.vts_def = 1125,
	},
};

static const s64 link_freq_menu_items[] = {
	FPGA_CSI_LINK_FREQ,
};

struct fpga_csi {
	struct i2c_client *client;
	struct v4l2_subdev sd;
	struct media_pad pad;
	struct v4l2_ctrl_handler hdl;
	struct v4l2_ctrl *link_freq;
	struct v4l2_ctrl *pixel_rate;
	struct mutex confctl_mutex;
	struct v4l2_mbus_config_mipi_csi2 bus;
	const struct fpga_csi_mode *cur_mode;
	u32 mbus_fmt_code;
	u32 module_index;
	const char *module_facing;
	const char *module_name;
	const char *len_name;
};

static inline struct fpga_csi *to_fpga_csi(struct v4l2_subdev *sd)
{
	return container_of(sd, struct fpga_csi, sd);
}

/*
 * The FPGA streams whenever it is configured; there is nothing to start or stop
 * (fpga_csi_s_stream returns 0 without a side effect).
 */
static int fpga_csi_s_stream(struct v4l2_subdev *sd, int enable)
{
	return 0;
}

static int fpga_csi_get_mbus_config(struct v4l2_subdev *sd, unsigned int pad,
				    struct v4l2_mbus_config *cfg)
{
	struct fpga_csi *csi = to_fpga_csi(sd);

	/* 4.19: type CSI2, flags = lanes | CHANNEL_0 | CONTINUOUS_CLOCK from the endpoint */
	cfg->type = V4L2_MBUS_CSI2_DPHY;
	cfg->bus.mipi_csi2 = csi->bus;

	return 0;
}

static int fpga_csi_enum_mbus_code(struct v4l2_subdev *sd,
				   struct v4l2_subdev_state *sd_state,
				   struct v4l2_subdev_mbus_code_enum *code)
{
	if (code->index != 0)
		return -EINVAL;

	code->code = FPGA_CSI_MBUS_CODE;

	return 0;
}

static int fpga_csi_enum_frame_sizes(struct v4l2_subdev *sd,
				     struct v4l2_subdev_state *sd_state,
				     struct v4l2_subdev_frame_size_enum *fse)
{
	if (fse->index >= ARRAY_SIZE(supported_modes))
		return -EINVAL;

	if (fse->code != FPGA_CSI_MBUS_CODE)
		return -EINVAL;

	fse->min_width = supported_modes[fse->index].width;
	fse->max_width = supported_modes[fse->index].width;
	fse->min_height = supported_modes[fse->index].height;
	fse->max_height = supported_modes[fse->index].height;

	return 0;
}

/*
 * The FPGA's output is always 1920x1080 progressive: the vendor get_fmt stores 1920/1080/
 * non-interlaced into its timings before reporting them, whatever mode set_fmt picked. sd_state
 * may be NULL (csi2-dphy asks with none).
 */
static int fpga_csi_get_fmt(struct v4l2_subdev *sd,
			    struct v4l2_subdev_state *sd_state,
			    struct v4l2_subdev_format *format)
{
	struct fpga_csi *csi = to_fpga_csi(sd);

	mutex_lock(&csi->confctl_mutex);
	format->format.code = csi->mbus_fmt_code;
	format->format.width = FPGA_CSI_WIDTH;
	format->format.height = FPGA_CSI_HEIGHT;
	format->format.field = V4L2_FIELD_NONE;
	format->format.colorspace = V4L2_COLORSPACE_SRGB;
	mutex_unlock(&csi->confctl_mutex);

	return 0;
}

static const struct fpga_csi_mode *
fpga_csi_find_best_fit(const struct v4l2_mbus_framefmt *framefmt)
{
	unsigned int i, best = 0;
	int dist, best_dist = -1;

	for (i = 0; i < ARRAY_SIZE(supported_modes); i++) {
		dist = abs((int)supported_modes[i].width - (int)framefmt->width) +
		       abs((int)supported_modes[i].height - (int)framefmt->height);
		if (best_dist == -1 || dist < best_dist) {
			best_dist = dist;
			best = i;
		}
	}

	return &supported_modes[best];
}

static int fpga_csi_set_fmt(struct v4l2_subdev *sd,
			    struct v4l2_subdev_state *sd_state,
			    struct v4l2_subdev_format *format)
{
	struct fpga_csi *csi = to_fpga_csi(sd);
	u32 code = format->format.code;	/* get_fmt overwrites it */
	const struct fpga_csi_mode *mode;
	int ret;

	ret = fpga_csi_get_fmt(sd, sd_state, format);
	format->format.code = code;
	if (ret)
		return ret;

	if (code != FPGA_CSI_MBUS_CODE)
		return -EINVAL;

	if (format->which == V4L2_SUBDEV_FORMAT_TRY)
		return 0;

	mode = fpga_csi_find_best_fit(&format->format);
	mutex_lock(&csi->confctl_mutex);
	csi->mbus_fmt_code = code;
	csi->cur_mode = mode;
	mutex_unlock(&csi->confctl_mutex);

	return 0;
}

static void fpga_csi_get_module_inf(struct fpga_csi *csi, struct rkmodule_inf *inf)
{
	memset(inf, 0, sizeof(*inf));
	strscpy(inf->base.sensor, FPGA_CSI_NAME, sizeof(inf->base.sensor));
	strscpy(inf->base.module, csi->module_name, sizeof(inf->base.module));
	strscpy(inf->base.lens, csi->len_name, sizeof(inf->base.lens));
}

/* The vendor answers RKMODULE_GET_MODULE_INFO only (cmp against 0x8eb656c0), -ENOIOCTLCMD else. */
static long fpga_csi_ioctl(struct v4l2_subdev *sd, unsigned int cmd, void *arg)
{
	struct fpga_csi *csi = to_fpga_csi(sd);

	switch (cmd) {
	case RKMODULE_GET_MODULE_INFO:
		fpga_csi_get_module_inf(csi, (struct rkmodule_inf *)arg);
		return 0;
	default:
		return -ENOIOCTLCMD;
	}
}

static const struct v4l2_subdev_core_ops fpga_csi_core_ops = {
	.ioctl = fpga_csi_ioctl,
};

static const struct v4l2_subdev_video_ops fpga_csi_video_ops = {
	.s_stream = fpga_csi_s_stream,
};

static const struct v4l2_subdev_pad_ops fpga_csi_pad_ops = {
	.enum_mbus_code = fpga_csi_enum_mbus_code,
	.enum_frame_size = fpga_csi_enum_frame_sizes,
	.get_fmt = fpga_csi_get_fmt,
	.set_fmt = fpga_csi_set_fmt,
	.get_mbus_config = fpga_csi_get_mbus_config,
};

static const struct v4l2_subdev_ops fpga_csi_ops = {
	.core = &fpga_csi_core_ops,
	.video = &fpga_csi_video_ops,
	.pad = &fpga_csi_pad_ops,
};

/*
 * The one hardware action of the vendor probe: the reset line (DT reset-gpios, GPIO4_A3,
 * GPIO_ACTIVE_LOW, requested GPIOD_OUT_LOW) is driven inactive 2 ms, active 120 ms, then inactive
 * with a 300 ms settle, and released, so the stock init_task.sh can pulse the same line later
 * through sysfs (export 131, :162-167). Same sequence and timing as the vendor's.
 */
static void fpga_csi_reset(struct device *dev, struct gpio_desc *reset)
{
	gpiod_set_value(reset, 0);
	usleep_range(2000, 2100);
	gpiod_set_value(reset, 1);
	usleep_range(120 * 1000, 121 * 1000);
	gpiod_set_value(reset, 0);
	usleep_range(300 * 1000, 310 * 1000);
	devm_gpiod_put(dev, reset);
}

static int fpga_csi_parse_of(struct fpga_csi *csi, struct gpio_desc **reset)
{
	struct device *dev = &csi->client->dev;
	struct device_node *node = dev->of_node;
	struct v4l2_fwnode_endpoint endpoint = { .bus_type = 0 };
	struct device_node *ep;
	int ret;

	ret = of_property_read_u32(node, RKMODULE_CAMERA_MODULE_INDEX, &csi->module_index);
	ret |= of_property_read_string(node, RKMODULE_CAMERA_MODULE_FACING, &csi->module_facing);
	ret |= of_property_read_string(node, RKMODULE_CAMERA_MODULE_NAME, &csi->module_name);
	ret |= of_property_read_string(node, RKMODULE_CAMERA_LENS_NAME, &csi->len_name);
	if (ret) {
		dev_err(dev, "could not get module information!\n");
		return -EINVAL;
	}

	ep = of_graph_get_next_endpoint(node, NULL);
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

	if (endpoint.bus_type != V4L2_MBUS_CSI2_DPHY ||
	    endpoint.bus.mipi_csi2.num_data_lanes == 0) {
		dev_err(dev, "missing CSI-2 properties in endpoint\n");
		ret = -EINVAL;
		goto free_endpoint;
	}

	*reset = devm_gpiod_get_optional(dev, "reset", GPIOD_OUT_LOW);
	if (IS_ERR(*reset)) {
		dev_err(dev, "failed to get reset gpio\n");
		ret = PTR_ERR(*reset);
		goto free_endpoint;
	}

	csi->bus = endpoint.bus.mipi_csi2;
	ret = 0;

free_endpoint:
	v4l2_fwnode_endpoint_free(&endpoint);
	return ret;
}

static int fpga_csi_init_ctrls(struct fpga_csi *csi)
{
	struct v4l2_ctrl_handler *hdl = &csi->hdl;
	int ret;

	ret = v4l2_ctrl_handler_init(hdl, 2);
	if (ret)
		return ret;

	csi->link_freq = v4l2_ctrl_new_int_menu(hdl, NULL, V4L2_CID_LINK_FREQ,
						ARRAY_SIZE(link_freq_menu_items) - 1, 0,
						link_freq_menu_items);
	csi->pixel_rate = v4l2_ctrl_new_std(hdl, NULL, V4L2_CID_PIXEL_RATE,
					    0, FPGA_CSI_PIXEL_RATE, 1, FPGA_CSI_PIXEL_RATE);
	if (hdl->error) {
		ret = hdl->error;
		dev_err(&csi->client->dev, "cfg v4l2 ctrls failed! ret:%d\n", ret);
		v4l2_ctrl_handler_free(hdl);
		return ret;
	}

	return 0;
}

static int fpga_csi_probe(struct i2c_client *client)
{
	struct device *dev = &client->dev;
	struct gpio_desc *reset = NULL;
	struct v4l2_subdev *sd;
	struct fpga_csi *csi;
	char facing[2];
	int ret;

	dev_info(dev, "driver version: %02x.%02x.%02x",
		 DRIVER_VERSION >> 16,
		 (DRIVER_VERSION & 0xff00) >> 8,
		 DRIVER_VERSION & 0x00ff);

	csi = devm_kzalloc(dev, sizeof(*csi), GFP_KERNEL);
	if (!csi)
		return -ENOMEM;

	csi->client = client;
	csi->cur_mode = &supported_modes[1];
	csi->mbus_fmt_code = FPGA_CSI_MBUS_CODE;
	sd = &csi->sd;

	ret = fpga_csi_parse_of(csi, &reset);
	if (ret) {
		dev_err(dev, "fpga_csi_parse_of failed! err:%d\n", ret);
		return ret;
	}

	mutex_init(&csi->confctl_mutex);
	if (reset)
		fpga_csi_reset(dev, reset);

	ret = fpga_csi_init_ctrls(csi);
	if (ret)
		goto err_mutex;

	v4l2_i2c_subdev_init(sd, client, &fpga_csi_ops);
	sd->ctrl_handler = &csi->hdl;
	sd->flags |= V4L2_SUBDEV_FL_HAS_DEVNODE | V4L2_SUBDEV_FL_HAS_EVENTS;

	csi->pad.flags = MEDIA_PAD_FL_SOURCE;
	sd->entity.function = MEDIA_ENT_F_CAM_SENSOR;
	ret = media_entity_pads_init(&sd->entity, 1, &csi->pad);
	if (ret < 0) {
		v4l2_err(sd, "media entity init failed! err: %d\n", ret);
		goto err_free_hdl;
	}

	memset(facing, 0, sizeof(facing));
	facing[0] = strcmp(csi->module_facing, "back") == 0 ? 'b' : 'f';
	/* "m00_b_FPGA_CSI 4-003b" on every N-series unit */
	snprintf(sd->name, sizeof(sd->name), "m%02d_%s_%s %s",
		 csi->module_index, facing, FPGA_CSI_NAME, dev_name(sd->dev));

	ret = v4l2_async_register_subdev_sensor(sd);
	if (ret < 0) {
		v4l2_err(sd, "v4l2 register subdev failed! err:%d\n", ret);
		goto err_clean_entity;
	}

	ret = v4l2_ctrl_handler_setup(sd->ctrl_handler);
	if (ret) {
		v4l2_err(sd, "v4l2 ctrl handler setup failed! err:%d\n", ret);
		goto err_unregister;
	}

	v4l2_info(sd, "%s found @ 0x%x (%s)\n", client->name,
		  client->addr << 1, client->adapter->name);

	return 0;

err_unregister:
	v4l2_async_unregister_subdev(sd);
err_clean_entity:
	media_entity_cleanup(&sd->entity);
err_free_hdl:
	v4l2_ctrl_handler_free(&csi->hdl);
err_mutex:
	mutex_destroy(&csi->confctl_mutex);
	return ret;
}

static void fpga_csi_remove(struct i2c_client *client)
{
	struct v4l2_subdev *sd = i2c_get_clientdata(client);
	struct fpga_csi *csi = to_fpga_csi(sd);

	v4l2_async_unregister_subdev(sd);
	media_entity_cleanup(&sd->entity);
	v4l2_ctrl_handler_free(&csi->hdl);
	mutex_destroy(&csi->confctl_mutex);
}

/* The vendor DT's node keeps the template's compatible (stock of_match @ 0xffffff8008f4e418). */
static const struct of_device_id fpga_csi_of_match[] = {
	{ .compatible = "lontium,lt6911c" },
	{},
};
MODULE_DEVICE_TABLE(of, fpga_csi_of_match);

static struct i2c_driver fpga_csi_driver = {
	.driver = {
		.name = FPGA_CSI_NAME,
		.of_match_table = fpga_csi_of_match,
		/* synchronous: registered before rkisp_clr_unready_dev (file header) */
		.probe_type = PROBE_FORCE_SYNCHRONOUS,
	},
	.probe = fpga_csi_probe,
	.remove = fpga_csi_remove,
};

module_i2c_driver(fpga_csi_driver);

MODULE_DESCRIPTION("NovaStar N-series FPGA CSI-2 preview source (FPGA_CSI)");
MODULE_LICENSE("GPL");
