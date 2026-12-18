// SPDX-License-Identifier: GPL-2.0-only
/* Samsung S5K3P9SP, four-lane CSI-2 binned preview. */
#include <linux/clk.h>
#include <linux/delay.h>
#include <linux/firmware.h>
#include <linux/gpio/consumer.h>
#include <linux/i2c.h>
#include <linux/module.h>
#include <linux/regulator/consumer.h>
#include <media/v4l2-cci.h>
#include <media/v4l2-ctrls.h>
#include <media/v4l2-device.h>
#include <media/v4l2-fwnode.h>

#include "s5k3p9sp-regs.h"

#define S5K3P9SP_PATCH "samsung/s5k3p9sp.bin"
#define S5K3P9SP_ID 0x3109
#define S5K3P9SP_MODE CCI_REG8(0x0100)

struct s5k3p9sp {
	struct v4l2_subdev sd;
	struct media_pad pad;
	struct v4l2_ctrl_handler ctrls;
	struct regmap *map;
	struct clk *xclk;
	struct gpio_desc *reset;
	struct regulator *avdd;
	struct regulator *dvdd;
	struct regulator *iovdd;
	bool powered;
};

static struct s5k3p9sp *to_sensor(struct v4l2_subdev *sd)
{
	return container_of(sd, struct s5k3p9sp, sd);
}

static int s5k3p9sp_power_on(struct s5k3p9sp *s)
{
	int ret;

	ret = clk_prepare_enable(s->xclk);
	if (ret)
		return ret;

	usleep_range(1000, 1500);
	ret = regulator_enable(s->avdd);
	if (ret)
		goto disable_clk;
	ret = regulator_enable(s->dvdd);
	if (ret)
		goto disable_avdd;
	ret = regulator_enable(s->iovdd);
	if (ret)
		goto disable_dvdd;

	usleep_range(5000, 6000);
	gpiod_set_value_cansleep(s->reset, 0);
	usleep_range(2000, 3000);
	s->powered = true;
	return 0;

disable_dvdd:
	regulator_disable(s->dvdd);
disable_avdd:
	regulator_disable(s->avdd);
disable_clk:
	clk_disable_unprepare(s->xclk);
	return ret;
}

static void s5k3p9sp_power_off(struct s5k3p9sp *s)
{
	if (!s->powered)
		return;

	gpiod_set_value_cansleep(s->reset, 1);
	regulator_disable(s->iovdd);
	regulator_disable(s->dvdd);
	regulator_disable(s->avdd);
	clk_disable_unprepare(s->xclk);
	s->powered = false;
}

static int s5k3p9sp_set_ctrl(struct v4l2_ctrl *ctrl)
{
	struct s5k3p9sp *s = container_of(ctrl->handler, struct s5k3p9sp, ctrls);

	/* Apply cached controls after programming the mode on stream start. */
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

static const struct v4l2_ctrl_ops s5k3p9sp_ctrl_ops = {
	.s_ctrl = s5k3p9sp_set_ctrl,
};

static int s5k3p9sp_start(struct v4l2_subdev *sd,
			 struct v4l2_subdev_state *state, u32 pad, u64 mask)
{
	struct i2c_client *client = v4l2_get_subdevdata(sd);
	struct s5k3p9sp *s = to_sensor(sd);
	const struct firmware *fw;
	int ret;

	ret = request_firmware(&fw, S5K3P9SP_PATCH, &client->dev);
	if (ret)
		return ret;

	/* The vendor burst includes the two-byte SRAM data port address. */
	if (fw->size != 2798 || fw->data[0] != 0x6f || fw->data[1] != 0x12) {
		ret = -EINVAL;
		goto release;
	}

	ret = s5k3p9sp_power_on(s);
	if (ret)
		goto release;

	cci_write(s->map, CCI_REG16(0x6028), 0x4000, &ret);
	cci_write(s->map, CCI_REG16(0x6010), 1, &ret);
	usleep_range(3000, 4000);
	cci_multi_reg_write(s->map, s5k3p9sp_bootstrap,
			    ARRAY_SIZE(s5k3p9sp_bootstrap), &ret);
	if (ret)
		goto off;

	ret = i2c_master_send(client, fw->data, fw->size);
	if (ret != fw->size) {
		if (ret >= 0)
			ret = -EIO;
		goto off;
	}

	ret = 0;
	cci_multi_reg_write(s->map, s5k3p9sp_global,
			    ARRAY_SIZE(s5k3p9sp_global), &ret);
	cci_multi_reg_write(s->map, s5k3p9sp_preview,
			    ARRAY_SIZE(s5k3p9sp_preview), &ret);
	if (!ret)
		ret = __v4l2_ctrl_handler_setup(&s->ctrls);
	cci_write(s->map, S5K3P9SP_MODE, 1, &ret);
	if (!ret) {
		usleep_range(10000, 11000);
		goto release;
	}
off:
	s5k3p9sp_power_off(s);
release:
	release_firmware(fw);
	return ret;
}

static int s5k3p9sp_stop(struct v4l2_subdev *sd,
			struct v4l2_subdev_state *state, u32 pad, u64 mask)
{
	struct s5k3p9sp *s = to_sensor(sd);
	int ret;

	ret = cci_write(s->map, S5K3P9SP_MODE, 0, NULL);
	msleep(35);
	s5k3p9sp_power_off(s);
	return ret;
}

static const struct v4l2_mbus_framefmt preview_fmt = {
	.width = 2320,
	.height = 1744,
	.code = MEDIA_BUS_FMT_SGRBG10_1X10,
	.field = V4L2_FIELD_NONE,
	.colorspace = V4L2_COLORSPACE_RAW,
};

static int s5k3p9sp_init_state(struct v4l2_subdev *sd,
			       struct v4l2_subdev_state *state)
{
	*v4l2_subdev_state_get_format(state, 0) = preview_fmt;
	return 0;
}

static int s5k3p9sp_enum_code(struct v4l2_subdev *sd,
			      struct v4l2_subdev_state *state,
			      struct v4l2_subdev_mbus_code_enum *code)
{
	if (code->index)
		return -EINVAL;
	code->code = preview_fmt.code;
	return 0;
}

static int s5k3p9sp_enum_size(struct v4l2_subdev *sd,
			      struct v4l2_subdev_state *state,
			      struct v4l2_subdev_frame_size_enum *size)
{
	if (size->index || size->code != preview_fmt.code)
		return -EINVAL;

	size->min_width = size->max_width = preview_fmt.width;
	size->min_height = size->max_height = preview_fmt.height;
	return 0;
}

static int s5k3p9sp_set_fmt(struct v4l2_subdev *sd,
			    const struct v4l2_subdev_client_info *ci,
			    struct v4l2_subdev_state *state,
			    struct v4l2_subdev_format *fmt)
{
	return v4l2_subdev_get_fmt(sd, state, fmt);
}

static const struct v4l2_subdev_pad_ops s5k3p9sp_pad_ops = {
	.enum_mbus_code = s5k3p9sp_enum_code,
	.enum_frame_size = s5k3p9sp_enum_size,
	.get_fmt = v4l2_subdev_get_fmt,
	.set_fmt = s5k3p9sp_set_fmt,
	.enable_streams = s5k3p9sp_start,
	.disable_streams = s5k3p9sp_stop,
};

static const struct v4l2_subdev_ops s5k3p9sp_ops = {
	.pad = &s5k3p9sp_pad_ops,
};

static const struct v4l2_subdev_internal_ops s5k3p9sp_internal_ops = {
	.init_state = s5k3p9sp_init_state,
};

static int s5k3p9sp_probe(struct i2c_client *client)
{
	static const s64 link_freq[] = { 336000000 };
	struct device *dev = &client->dev;
	struct v4l2_ctrl *freq;
	struct s5k3p9sp *s;
	u64 id;
	int ret;

	s = devm_kzalloc(dev, sizeof(*s), GFP_KERNEL);
	if (!s)
		return -ENOMEM;
	v4l2_i2c_subdev_init(&s->sd, client, &s5k3p9sp_ops);
	s->map = devm_cci_regmap_init_i2c(client, 16);
	if (IS_ERR(s->map))
		return PTR_ERR(s->map);
	s->xclk = devm_v4l2_sensor_clk_get(dev, NULL);
	if (IS_ERR(s->xclk))
		return dev_err_probe(dev, PTR_ERR(s->xclk), "missing clock\n");
	if (clk_get_rate(s->xclk) != 24000000)
		return dev_err_probe(dev, -EINVAL, "expected 24 MHz clock\n");

	s->reset = devm_gpiod_get(dev, "reset", GPIOD_OUT_HIGH);
	if (IS_ERR(s->reset))
		return dev_err_probe(dev, PTR_ERR(s->reset), "missing reset\n");
	s->avdd = devm_regulator_get(dev, "avdd");
	if (IS_ERR(s->avdd))
		return dev_err_probe(dev, PTR_ERR(s->avdd), "missing AVDD\n");
	s->dvdd = devm_regulator_get(dev, "dvdd");
	if (IS_ERR(s->dvdd))
		return dev_err_probe(dev, PTR_ERR(s->dvdd), "missing DVDD\n");
	s->iovdd = devm_regulator_get(dev, "iovdd");
	if (IS_ERR(s->iovdd))
		return dev_err_probe(dev, PTR_ERR(s->iovdd), "missing IOVDD\n");

	ret = s5k3p9sp_power_on(s);
	if (ret)
		return dev_err_probe(dev, ret, "power on failed\n");
	ret = cci_read(s->map, CCI_REG16(0), &id, NULL);
	s5k3p9sp_power_off(s);
	if (ret)
		return dev_err_probe(dev, ret, "cannot read sensor ID\n");
	if (id != S5K3P9SP_ID)
		return dev_err_probe(dev, -ENODEV, "unexpected ID %#llx\n", id);

	v4l2_ctrl_handler_init(&s->ctrls, 4);
	/* Preview has 2608 lines, with a three-line exposure margin. */
	v4l2_ctrl_new_std(&s->ctrls, &s5k3p9sp_ctrl_ops, V4L2_CID_EXPOSURE,
			  3, 2608 - 3, 1, 256);
	/* Gain register units are 1/32 of unity. */
	v4l2_ctrl_new_std(&s->ctrls, &s5k3p9sp_ctrl_ops, V4L2_CID_ANALOGUE_GAIN,
			  32, 1024, 1, 32);
	freq = v4l2_ctrl_new_int_menu(&s->ctrls, NULL, V4L2_CID_LINK_FREQ,
				      0, 0, link_freq);
	if (freq)
		freq->flags |= V4L2_CTRL_FLAG_READ_ONLY;
	v4l2_ctrl_new_std(&s->ctrls, NULL, V4L2_CID_PIXEL_RATE,
			  268800000, 268800000, 1, 268800000);
	ret = s->ctrls.error;
	if (ret)
		goto free_ctrls;

	s->sd.state_lock = s->ctrls.lock;
	s->sd.ctrl_handler = &s->ctrls;
	s->sd.internal_ops = &s5k3p9sp_internal_ops;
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
	dev_info(dev, "S5K3P9SP detected (ID %#llx)\n", id);
	return 0;

cleanup_sd:
	v4l2_subdev_cleanup(&s->sd);
cleanup_entity:
	media_entity_cleanup(&s->sd.entity);
free_ctrls:
	v4l2_ctrl_handler_free(&s->ctrls);
	return ret;
}

static void s5k3p9sp_remove(struct i2c_client *client)
{
	struct v4l2_subdev *sd = i2c_get_clientdata(client);

	v4l2_async_unregister_subdev(sd);
	v4l2_subdev_cleanup(sd);
	media_entity_cleanup(&sd->entity);
	v4l2_ctrl_handler_free(sd->ctrl_handler);
	s5k3p9sp_power_off(to_sensor(sd));
}

static const struct of_device_id s5k3p9sp_match[] = {
	{ .compatible = "samsung,s5k3p9sp" },
	{ }
};
MODULE_DEVICE_TABLE(of, s5k3p9sp_match);

static struct i2c_driver s5k3p9sp_driver = {
	.driver = {
		.name = "s5k3p9sp",
		.of_match_table = s5k3p9sp_match,
	},
	.probe = s5k3p9sp_probe,
	.remove = s5k3p9sp_remove,
};
module_i2c_driver(s5k3p9sp_driver);

MODULE_FIRMWARE(S5K3P9SP_PATCH);
MODULE_DESCRIPTION("Samsung S5K3P9SP CSI-2 camera sensor");
MODULE_LICENSE("GPL");
