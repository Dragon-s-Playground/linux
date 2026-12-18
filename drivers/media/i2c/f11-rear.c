// SPDX-License-Identifier: GPL-2.0-only
/* Raw camera modes for the two rear camera modules on OPPO project 18561. */
#include <linux/clk.h>
#include <linux/delay.h>
#include <linux/gpio/consumer.h>
#include <linux/i2c.h>
#include <linux/module.h>
#include <linux/regulator/consumer.h>
#include <media/v4l2-cci.h>
#include <media/v4l2-ctrls.h>
#include <media/v4l2-device.h>
#include <media/v4l2-fwnode.h>

#include <linux/firmware.h>
#include <linux/unaligned.h>

struct rear_mode {
	u16 id;
	u16 width;
	u16 height;
	u8 lanes;
	s64 link_freq[2];
	u32 code;
	const char *firmware;
	u32 stream_reg;
	u8 stream_on;
	u8 stream_off;
};

static const struct rear_mode s5kgm1sp = {
	.id = 0x08d1, .width = 2000, .height = 1500,
	.lanes = 4, .link_freq = { 600000000, 576000000 },
	.code = MEDIA_BUS_FMT_SGBRG10_1X10,
	.firmware = "samsung/s5kgm1sp.bin",
	.stream_reg = CCI_REG8(0x0100), .stream_on = 1,
};

static const struct rear_mode gc5035 = {
	.id = 0x5035, .width = 1296, .height = 972,
	.lanes = 2, .link_freq = { 219000000 },
	.code = MEDIA_BUS_FMT_SBGGR10_1X10,
	.firmware = "galaxycore/gc5035.bin",
	.stream_reg = CCI_REG8(0x3e), .stream_on = 0x91, .stream_off = 1,
};

struct rear_sensor {
	struct v4l2_subdev sd;
	struct media_pad pad;
	struct v4l2_ctrl_handler ctrls;
	struct v4l2_ctrl *frequency;
	struct v4l2_ctrl *pixel_rate;
	const struct rear_mode *mode;
	struct clk *clk;
	struct gpio_desc *reset;
	struct regulator *avdd;
	struct regulator *dvdd;
	struct regulator *iovdd;
	struct regmap *map;
	bool powered;
};

static struct rear_sensor *to_rear(struct v4l2_subdev *sd)
{
	return container_of(sd, struct rear_sensor, sd);
}

static int rear_power_on(struct rear_sensor *s)
{
	bool main = s->mode == &s5kgm1sp;
	int ret;

	gpiod_set_value_cansleep(s->reset, 1);
	ret = clk_prepare_enable(s->clk);
	if (ret)
		return ret;
	usleep_range(2000, 3000);
	ret = regulator_enable(main ? s->avdd : s->iovdd);
	if (ret)
		goto disable_clk;
	usleep_range(1000, 1500);
	ret = regulator_enable(s->dvdd);
	if (ret)
		goto disable_first;
	usleep_range(1000, 1500);
	ret = regulator_enable(main ? s->iovdd : s->avdd);
	if (ret)
		goto disable_digital;
	usleep_range(5000, 6000);
	gpiod_set_value_cansleep(s->reset, 0);
	msleep(20);
	s->powered = true;
	return 0;

disable_digital:
	regulator_disable(s->dvdd);
disable_first:
	regulator_disable(main ? s->avdd : s->iovdd);
disable_clk:
	clk_disable_unprepare(s->clk);
	return ret;
}

static void rear_power_off(struct rear_sensor *s)
{
	bool main = s->mode == &s5kgm1sp;

	if (!s->powered)
		return;
	gpiod_set_value_cansleep(s->reset, 1);
	usleep_range(2000, 3000);
	regulator_disable(main ? s->iovdd : s->avdd);
	regulator_disable(s->dvdd);
	regulator_disable(main ? s->avdd : s->iovdd);
	clk_disable_unprepare(s->clk);
	s->powered = false;
}

static int rear_identify(struct rear_sensor *s, u16 *id)
{
	u16 base = s->mode == &s5kgm1sp ? 0 : 0xf0;
	u64 hi = 0, lo = 0;
	int ret = 0;

	cci_read(s->map, CCI_REG8(base), &hi, &ret);
	cci_read(s->map, CCI_REG8(base + 1), &lo, &ret);
	*id = (hi << 8) | lo;
	return ret;
}

static int rear_ctrl(struct v4l2_ctrl *ctrl)
{
	struct rear_sensor *s = container_of(ctrl->handler, struct rear_sensor, ctrls);

	if (!s->powered)
		return 0;
	switch (ctrl->id) {
	case V4L2_CID_EXPOSURE:
		return cci_write(s->map, CCI_REG16(0x0202), ctrl->val, NULL);
	case V4L2_CID_ANALOGUE_GAIN:
		return cci_write(s->map, CCI_REG16(0x0204), ctrl->val, NULL);
	default:
		return -EINVAL;
	}
}

static const struct v4l2_ctrl_ops rear_ctrl_ops = {
	.s_ctrl = rear_ctrl,
};

static int rear_start(struct v4l2_subdev *sd, struct v4l2_subdev_state *state,
		      u32 pad, u64 mask)
{
	struct rear_sensor *s = to_rear(sd);
	bool main = s->mode == &s5kgm1sp;
	struct i2c_client *client = v4l2_get_subdevdata(sd);
	const struct firmware *fw;
	unsigned int i;
	const char *firmware = s->mode->firmware;
	int ret;

	if (main && v4l2_subdev_state_get_format(state, 0)->width == 4000)
		firmware = "samsung/s5kgm1sp-12mp.bin";
	ret = request_firmware(&fw, firmware, &client->dev);
	if (ret)
		return ret;
	if (fw->size != (main ? 3784 : 490)) {
		ret = -EINVAL;
		goto release;
	}
	ret = rear_power_on(s);
	if (ret)
		goto release;

	if (main) {
		cci_write(s->map, CCI_REG16(0x6028), 0x4000, &ret);
		cci_write(s->map, CCI_REG16(0), 0x0006, &ret);
		cci_write(s->map, CCI_REG16(0), 0x08d1, &ret);
		cci_write(s->map, CCI_REG16(0x6010), 1, &ret);
		usleep_range(3000, 4000);
		for (i = 0; i < fw->size && !ret; i += 4)
			cci_write(s->map, CCI_REG16(get_unaligned_be16(fw->data + i)),
				  get_unaligned_be16(fw->data + i + 2), &ret);
		cci_write(s->map, CCI_REG16(0x6028), 0x4000, &ret);
		cci_write(s->map, CCI_REG8(0x0101), 3, &ret);
		if (!ret)
			ret = __v4l2_ctrl_handler_setup(&s->ctrls);
	} else {
		for (i = 0; i < fw->size && !ret; i += 2)
			cci_write(s->map, CCI_REG8(fw->data[i]), fw->data[i + 1], &ret);
		cci_write(s->map, CCI_REG8(0xfe), 0, &ret);
	}
	cci_write(s->map, s->mode->stream_reg, s->mode->stream_on, &ret);
	if (ret)
		rear_power_off(s);
	else
		usleep_range(10000, 11000);
release:
	release_firmware(fw);
	return ret;
}

static int rear_stop(struct v4l2_subdev *sd, struct v4l2_subdev_state *state,
		     u32 pad, u64 mask)
{
	struct rear_sensor *s = to_rear(sd);
	int ret = cci_write(s->map, s->mode->stream_reg, s->mode->stream_off, NULL);

	msleep(35);
	rear_power_off(s);
	return ret;
}

static int rear_init_state(struct v4l2_subdev *sd, struct v4l2_subdev_state *state)
{
	const struct rear_mode *mode = to_rear(sd)->mode;

	*v4l2_subdev_state_get_format(state, 0) = (struct v4l2_mbus_framefmt) {
		.width = mode->width,
		.height = mode->height,
		.code = mode->code,
		.field = V4L2_FIELD_NONE,
		.colorspace = V4L2_COLORSPACE_RAW,
	};
	return 0;
}

static int rear_enum_code(struct v4l2_subdev *sd,
			      struct v4l2_subdev_state *state,
			      struct v4l2_subdev_mbus_code_enum *code)
{
	if (code->index)
		return -EINVAL;
	code->code = to_rear(sd)->mode->code;
	return 0;
}

static int rear_enum_size(struct v4l2_subdev *sd,
			      struct v4l2_subdev_state *state,
			      struct v4l2_subdev_frame_size_enum *size)
{
	const struct rear_mode *mode = to_rear(sd)->mode;

	if (size->index > (mode == &s5kgm1sp ? 1 : 0) || size->code != mode->code)
		return -EINVAL;

	size->min_width = size->max_width = size->index ? 4000 : mode->width;
	size->min_height = size->max_height = size->index ? 3000 : mode->height;
	return 0;
}

static int rear_set_fmt(struct v4l2_subdev *sd,
			    const struct v4l2_subdev_client_info *ci,
			    struct v4l2_subdev_state *state,
			    struct v4l2_subdev_format *fmt)
{
	struct rear_sensor *s = to_rear(sd);
	struct v4l2_mbus_framefmt *format = v4l2_subdev_state_get_format(state, 0);
	bool full = s->mode == &s5kgm1sp &&
		    fmt->format.width >= 3000 && fmt->format.height >= 2250;

	if (fmt->which == V4L2_SUBDEV_FORMAT_ACTIVE) {
		s64 rate = s->mode->link_freq[full] * 2 * s->mode->lanes / 10;

		if (s->powered)
			return -EBUSY;
		__v4l2_ctrl_s_ctrl(s->frequency, full);
		__v4l2_ctrl_s_ctrl_int64(s->pixel_rate, rate);
	}
	format->width = full ? 4000 : s->mode->width;
	format->height = full ? 3000 : s->mode->height;
	fmt->format = *format;
	return 0;
}

static const struct v4l2_subdev_pad_ops rear_pad_ops = {
	.enum_mbus_code = rear_enum_code,
	.enum_frame_size = rear_enum_size,
	.get_fmt = v4l2_subdev_get_fmt,
	.set_fmt = rear_set_fmt,
	.enable_streams = rear_start,
	.disable_streams = rear_stop,
};

static const struct v4l2_subdev_ops rear_ops = {
	.pad = &rear_pad_ops,
};

static const struct v4l2_subdev_internal_ops rear_internal_ops = {
	.init_state = rear_init_state,
};

static int rear_probe(struct i2c_client *client)
{
	struct device *dev = &client->dev;
	const struct rear_mode *mode = i2c_get_match_data(client);
	struct rear_sensor *s;
	s64 rate;
	u16 id;
	int ret;

	if (!mode)
		return -EINVAL;
	s = devm_kzalloc(dev, sizeof(*s), GFP_KERNEL);
	if (!s)
		return -ENOMEM;
	s->mode = mode;
	v4l2_i2c_subdev_init(&s->sd, client, &rear_ops);
	s->map = devm_cci_regmap_init_i2c(client, mode == &s5kgm1sp ? 16 : 8);
	if (IS_ERR(s->map))
		return PTR_ERR(s->map);
	s->clk = devm_v4l2_sensor_clk_get(dev, NULL);
	if (IS_ERR(s->clk))
		return dev_err_probe(dev, PTR_ERR(s->clk), "missing clock\n");
	if (clk_get_rate(s->clk) != 24000000)
		return dev_err_probe(dev, -EINVAL, "expected 24 MHz clock\n");
	s->reset = devm_gpiod_get(dev, "reset", GPIOD_OUT_HIGH);
	if (IS_ERR(s->reset))
		return dev_err_probe(dev, PTR_ERR(s->reset), "missing reset or PWDN\n");
	s->avdd = devm_regulator_get(dev, "avdd");
	if (IS_ERR(s->avdd))
		return dev_err_probe(dev, PTR_ERR(s->avdd), "missing AVDD\n");
	s->dvdd = devm_regulator_get(dev, "dvdd");
	if (IS_ERR(s->dvdd))
		return dev_err_probe(dev, PTR_ERR(s->dvdd), "missing DVDD\n");
	s->iovdd = devm_regulator_get(dev, "iovdd");
	if (IS_ERR(s->iovdd))
		return dev_err_probe(dev, PTR_ERR(s->iovdd), "missing IOVDD\n");

	ret = rear_power_on(s);
	if (ret)
		return dev_err_probe(dev, ret, "power on failed\n");
	ret = rear_identify(s, &id);
	rear_power_off(s);
	if (ret)
		return dev_err_probe(dev, ret, "cannot read sensor ID\n");
	if (id != mode->id &&
	    !(mode == &gc5035 && id >= 0x5035 && id <= 0x50a5 && (id & 0xf) == 5))
		return dev_err_probe(dev, -ENODEV, "unexpected ID %#06x\n", id);
	dev_info(dev, "detected %s (ID %#06x)\n", client->name, id);

	v4l2_ctrl_handler_init(&s->ctrls, 4);
	if (mode == &s5kgm1sp) {
		v4l2_ctrl_new_std(&s->ctrls, &rear_ctrl_ops, V4L2_CID_EXPOSURE,
				  8, 3180, 1, 1800);
		v4l2_ctrl_new_std(&s->ctrls, &rear_ctrl_ops, V4L2_CID_ANALOGUE_GAIN,
				  32, 512, 1, 128);
	}
	s->frequency = v4l2_ctrl_new_int_menu(&s->ctrls, NULL, V4L2_CID_LINK_FREQ,
					     mode == &s5kgm1sp, 0, mode->link_freq);
	if (s->frequency)
		s->frequency->flags |= V4L2_CTRL_FLAG_READ_ONLY;
	rate = mode->link_freq[0] * 2 * mode->lanes / 10;
	s->pixel_rate = v4l2_ctrl_new_std(&s->ctrls, NULL, V4L2_CID_PIXEL_RATE,
					  mode == &s5kgm1sp ? 460800000 : rate,
					  rate, 1, rate);
	ret = s->ctrls.error;
	if (ret)
		goto free_ctrls;

	s->sd.state_lock = s->ctrls.lock;
	s->sd.ctrl_handler = &s->ctrls;
	s->sd.internal_ops = &rear_internal_ops;
	s->sd.flags |= V4L2_SUBDEV_FL_HAS_DEVNODE;
	s->sd.entity.function = MEDIA_ENT_F_CAM_SENSOR;
	s->pad.flags = MEDIA_PAD_FL_SOURCE;
	ret = media_entity_pads_init(&s->sd.entity, 1, &s->pad);
	if (ret)
		goto free_ctrls;
	ret = v4l2_subdev_init_finalize(&s->sd);
	if (ret)
		goto cleanup_entity;
	ret = v4l2_async_register_subdev_sensor(&s->sd);
	if (ret)
		goto cleanup_sd;
	return 0;

cleanup_sd:
	v4l2_subdev_cleanup(&s->sd);
cleanup_entity:
	media_entity_cleanup(&s->sd.entity);
free_ctrls:
	v4l2_ctrl_handler_free(&s->ctrls);
	return ret;
}

static void rear_remove(struct i2c_client *client)
{
	struct v4l2_subdev *sd = i2c_get_clientdata(client);

	v4l2_async_unregister_subdev(sd);
	v4l2_subdev_cleanup(sd);
	media_entity_cleanup(&sd->entity);
	v4l2_ctrl_handler_free(sd->ctrl_handler);
	rear_power_off(to_rear(sd));
}

static const struct of_device_id rear_match[] = {
	{ .compatible = "samsung,s5kgm1sp", .data = &s5kgm1sp },
	{ .compatible = "galaxycore,gc5035", .data = &gc5035 },
	{ }
};
MODULE_DEVICE_TABLE(of, rear_match);

static struct i2c_driver rear_driver = {
	.driver = {
		.name = "f11-rear",
		.of_match_table = rear_match,
	},
	.probe = rear_probe,
	.remove = rear_remove,
};
module_i2c_driver(rear_driver);

MODULE_DESCRIPTION("S5KGM1SP and GC5035 camera sensors");
MODULE_FIRMWARE("samsung/s5kgm1sp.bin");
MODULE_FIRMWARE("samsung/s5kgm1sp-12mp.bin");
MODULE_FIRMWARE("galaxycore/gc5035.bin");
MODULE_LICENSE("GPL");
