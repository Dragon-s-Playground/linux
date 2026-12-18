// SPDX-License-Identifier: GPL-2.0-only
/* Fixed preview modes for the two rear camera modules on OPPO project 18561. */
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

#include "gc2375h-regs.h"
#include "imx398-regs.h"

struct rear_mode {
	u16 id;
	u16 width;
	u16 height;
	u8 lanes;
	s64 link_freq;
	u32 stream_reg;
	u8 stream_on;
};

static const struct rear_mode imx398 = {
	.id = 0x0398, .width = 2328, .height = 1748,
	.lanes = 4, .link_freq = 399000000,
	.stream_reg = CCI_REG8(0x0100), .stream_on = 1,
};

static const struct rear_mode gc2375h = {
	.id = 0x2375, .width = 1600, .height = 1200,
	.lanes = 1, .link_freq = 312000000,
	.stream_reg = CCI_REG8(0xef), .stream_on = 0x90,
};

struct rear_sensor {
	struct v4l2_subdev sd;
	struct media_pad pad;
	struct v4l2_ctrl_handler ctrls;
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
	int ret;

	gpiod_set_value_cansleep(s->reset, 1);
	if (s->mode == &gc2375h) {
		/* This module wires the active-high power-down pin to RST. */
		msleep(20);
		ret = regulator_enable(s->iovdd);
		if (ret)
			return ret;
		usleep_range(5000, 6000);
		ret = regulator_enable(s->avdd);
		if (ret)
			goto disable_io;
		usleep_range(1000, 1500);
		ret = clk_prepare_enable(s->clk);
		if (ret) {
			regulator_disable(s->avdd);
			goto disable_io;
		}
		usleep_range(2000, 3000);
	} else {
		usleep_range(1000, 1500);
		ret = regulator_enable(s->avdd);
		if (ret)
			return ret;
		ret = regulator_enable(s->dvdd);
		if (ret)
			goto disable_analog;
		usleep_range(1000, 1500);
		ret = clk_prepare_enable(s->clk);
		if (ret)
			goto disable_digital;
		usleep_range(1000, 1500);
		ret = regulator_enable(s->iovdd);
		if (ret) {
			clk_disable_unprepare(s->clk);
			goto disable_digital;
		}
		usleep_range(5000, 6000);
	}
	gpiod_set_value_cansleep(s->reset, 0);
	usleep_range(2000, 3000);
	s->powered = true;
	return 0;

disable_digital:
	regulator_disable(s->dvdd);
disable_analog:
	regulator_disable(s->avdd);
	return ret;

disable_io:
	regulator_disable(s->iovdd);
	return ret;
}

static void rear_power_off(struct rear_sensor *s)
{
	if (!s->powered)
		return;

	gpiod_set_value_cansleep(s->reset, 1);
	usleep_range(2000, 3000);
	if (s->mode == &imx398) {
		regulator_disable(s->iovdd);
		clk_disable_unprepare(s->clk);
		regulator_disable(s->dvdd);
		regulator_disable(s->avdd);
	} else {
		clk_disable_unprepare(s->clk);
		regulator_disable(s->avdd);
		regulator_disable(s->iovdd);
	}
	s->powered = false;
}

static int rear_identify(struct rear_sensor *s, u16 *id)
{
	u64 hi = 0, lo = 0;
	int ret = 0;

	if (s->mode == &imx398) {
		/* The 12-bit module ID spans two bytes on OTP page 31. */
		cci_write(s->map, CCI_REG8(0x0a02), 0x1f, &ret);
		cci_write(s->map, CCI_REG8(0x0a00), 1, &ret);
		if (ret)
			return ret;
		usleep_range(10000, 12000);
		cci_read(s->map, CCI_REG8(0x0a29), &hi, &ret);
		cci_read(s->map, CCI_REG8(0x0a2a), &lo, &ret);
		*id = (hi << 4) | (lo >> 4);
	} else {
		cci_read(s->map, CCI_REG8(0xf0), &hi, &ret);
		cci_read(s->map, CCI_REG8(0xf1), &lo, &ret);
		*id = (hi << 8) | lo;
	}
	return ret;
}

static int rear_start(struct v4l2_subdev *sd, struct v4l2_subdev_state *state,
		      u32 pad, u64 mask)
{
	struct rear_sensor *s = to_rear(sd);
	int ret = rear_power_on(s);

	if (ret)
		return ret;

	if (s->mode == &imx398) {
		cci_multi_reg_write(s->map, imx398_init, ARRAY_SIZE(imx398_init), &ret);
		cci_multi_reg_write(s->map, imx398_preview, ARRAY_SIZE(imx398_preview), &ret);
	} else {
		cci_multi_reg_write(s->map, gc2375h_init, ARRAY_SIZE(gc2375h_init), &ret);
	}
	cci_write(s->map, s->mode->stream_reg, s->mode->stream_on, &ret);
	if (ret)
		rear_power_off(s);
	return ret;
}

static int rear_stop(struct v4l2_subdev *sd, struct v4l2_subdev_state *state,
		     u32 pad, u64 mask)
{
	struct rear_sensor *s = to_rear(sd);
	int ret = cci_write(s->map, s->mode->stream_reg, 0, NULL);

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
		.code = MEDIA_BUS_FMT_SRGGB10_1X10,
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
	code->code = MEDIA_BUS_FMT_SRGGB10_1X10;
	return 0;
}

static int rear_enum_size(struct v4l2_subdev *sd,
			      struct v4l2_subdev_state *state,
			      struct v4l2_subdev_frame_size_enum *size)
{
	if (size->index || size->code != MEDIA_BUS_FMT_SRGGB10_1X10)
		return -EINVAL;

	size->min_width = size->max_width = to_rear(sd)->mode->width;
	size->min_height = size->max_height = to_rear(sd)->mode->height;
	return 0;
}

static int rear_set_fmt(struct v4l2_subdev *sd,
			    const struct v4l2_subdev_client_info *ci,
			    struct v4l2_subdev_state *state,
			    struct v4l2_subdev_format *fmt)
{
	return v4l2_subdev_get_fmt(sd, state, fmt);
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
	struct v4l2_ctrl *freq;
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
	s->map = devm_cci_regmap_init_i2c(client, mode == &imx398 ? 16 : 8);
	if (IS_ERR(s->map))
		return PTR_ERR(s->map);
	s->clk = devm_v4l2_sensor_clk_get(dev, NULL);
	if (IS_ERR(s->clk))
		return dev_err_probe(dev, PTR_ERR(s->clk), "missing clock\n");
	if (clk_get_rate(s->clk) != 24000000)
		return dev_err_probe(dev, -EINVAL, "expected 24 MHz clock\n");
	s->reset = devm_gpiod_get(dev, mode == &imx398 ? "reset" : "powerdown",
				  GPIOD_OUT_HIGH);
	if (IS_ERR(s->reset))
		return dev_err_probe(dev, PTR_ERR(s->reset), "missing reset or PWDN\n");
	s->avdd = devm_regulator_get(dev, "avdd");
	if (IS_ERR(s->avdd))
		return dev_err_probe(dev, PTR_ERR(s->avdd), "missing AVDD\n");
	if (mode == &imx398) {
		s->dvdd = devm_regulator_get(dev, "dvdd");
		if (IS_ERR(s->dvdd))
			return dev_err_probe(dev, PTR_ERR(s->dvdd), "missing DVDD\n");
	}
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
	if (id != mode->id)
		return dev_err_probe(dev, -ENODEV, "unexpected ID %#06x\n", id);
	dev_info(dev, "detected %s (ID %#06x)\n", client->name, id);

	v4l2_ctrl_handler_init(&s->ctrls, 2);
	freq = v4l2_ctrl_new_int_menu(&s->ctrls, NULL, V4L2_CID_LINK_FREQ,
				      0, 0, &mode->link_freq);
	if (freq)
		freq->flags |= V4L2_CTRL_FLAG_READ_ONLY;
	rate = mode->link_freq * 2 * mode->lanes / 10;
	v4l2_ctrl_new_std(&s->ctrls, NULL, V4L2_CID_PIXEL_RATE, rate, rate, 1, rate);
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
	{ .compatible = "sony,imx398", .data = &imx398 },
	{ .compatible = "galaxycore,gc2375h", .data = &gc2375h },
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

MODULE_DESCRIPTION("IMX398 and GC2375H fixed preview sensors");
MODULE_LICENSE("GPL");
