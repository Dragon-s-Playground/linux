// SPDX-License-Identifier: GPL-2.0-only
/*
 * IIO ambient light sensor driver for ams TSL2540
 *
 * Copyright (c) 2026 Altaf
 */

#include <linux/bits.h>
#include <linux/i2c.h>
#include <linux/mod_devicetable.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/pm.h>
#include <linux/regmap.h>
#include <linux/regulator/consumer.h>

#include <linux/iio/iio.h>
#include <linux/iio/sysfs.h>

#define TSL2540_REG_ENABLE		0x80
#define TSL2540_ENABLE_PON		BIT(0)
#define TSL2540_ENABLE_AEN		BIT(1)

#define TSL2540_REG_ATIME		0x81
#define TSL2540_REG_CFG1		0x90
#define TSL2540_CFG1_AGAIN_MASK		GENMASK(1, 0)

#define TSL2540_REG_ID			0x92
#define TSL2540_ID_MASK			GENMASK(7, 2)
#define TSL2540_CHIP_ID			0xe4

#define TSL2540_REG_VISDATAL		0x94

#define TSL2540_ATIME_STEP_US		2810
#define TSL2540_DEFAULT_ATIME		0x47	/* 72 * 2.81 ms ~= 202.3 ms */
#define TSL2540_DEFAULT_AGAIN		3	/* 64x analog gain */

/*
 * Open-air TSL2540 device factor is ~53; with smartphone cover glass
 * attenuation we use DGF=530 and standard IR compensation ratio so
 * in_illuminance_input tracks ambient indoor/outdoor light sensibly.
 */
#define TSL2540_DGF			530ULL
#define TSL2540_IR_COEFF_B_X1000	1860ULL

struct tsl2540_data {
	struct i2c_client *client;
	struct regmap *regmap;
	struct mutex lock;
	u8 atime;
	u8 again_idx;
};

static const int tsl2540_gain_table[] = { 1, 4, 16, 64 };

static const struct regmap_config tsl2540_regmap_config = {
	.reg_bits = 8,
	.val_bits = 8,
	.max_register = 0xff,
};

static int tsl2540_read_channels(struct tsl2540_data *data, u16 *vis, u16 *ir)
{
	__le16 buf[2];
	int ret;

	ret = regmap_bulk_read(data->regmap, TSL2540_REG_VISDATAL, buf, sizeof(buf));
	if (ret)
		return ret;

	*vis = le16_to_cpu(buf[0]);
	*ir = le16_to_cpu(buf[1]);
	return 0;
}

static int tsl2540_calc_lux(struct tsl2540_data *data, u16 vis, u16 ir)
{
	u64 atime_us = (u64)(data->atime + 1) * TSL2540_ATIME_STEP_US;
	u64 gain = tsl2540_gain_table[data->again_idx];
	u64 cpl_num = atime_us * gain;
	s64 net_vis = (s64)vis * 1000LL - (s64)ir * (s64)TSL2540_IR_COEFF_B_X1000;

	if (net_vis <= 0 || cpl_num == 0)
		return 0;

	return div64_u64((u64)net_vis * TSL2540_DGF, cpl_num);
}

static int tsl2540_read_raw(struct iio_dev *indio_dev,
			    struct iio_chan_spec const *chan,
			    int *val, int *val2, long mask)
{
	struct tsl2540_data *data = iio_priv(indio_dev);
	u16 vis, ir;
	int ret;

	guard(mutex)(&data->lock);

	switch (mask) {
	case IIO_CHAN_INFO_PROCESSED:
		ret = tsl2540_read_channels(data, &vis, &ir);
		if (ret)
			return ret;
		*val = tsl2540_calc_lux(data, vis, ir);
		return IIO_VAL_INT;
	case IIO_CHAN_INFO_RAW:
		ret = tsl2540_read_channels(data, &vis, &ir);
		if (ret)
			return ret;
		*val = (chan->channel2 == IIO_MOD_LIGHT_IR) ? ir : vis;
		return IIO_VAL_INT;
	case IIO_CHAN_INFO_INT_TIME:
		*val = 0;
		*val2 = (data->atime + 1) * TSL2540_ATIME_STEP_US;
		return IIO_VAL_INT_PLUS_MICRO;
	case IIO_CHAN_INFO_HARDWAREGAIN:
		*val = tsl2540_gain_table[data->again_idx];
		return IIO_VAL_INT;
	default:
		return -EINVAL;
	}
}

static int tsl2540_write_raw(struct iio_dev *indio_dev,
			     struct iio_chan_spec const *chan,
			     int val, int val2, long mask)
{
	struct tsl2540_data *data = iio_priv(indio_dev);
	int i, ret;

	guard(mutex)(&data->lock);

	switch (mask) {
	case IIO_CHAN_INFO_INT_TIME: {
		u32 steps;

		if (val != 0 || val2 < TSL2540_ATIME_STEP_US ||
		    val2 > 256 * TSL2540_ATIME_STEP_US)
			return -EINVAL;
		steps = val2 / TSL2540_ATIME_STEP_US;
		ret = regmap_write(data->regmap, TSL2540_REG_ATIME, steps - 1);
		if (!ret)
			data->atime = steps - 1;
		return ret;
	}
	case IIO_CHAN_INFO_HARDWAREGAIN:
		if (val2)
			return -EINVAL;
		for (i = 0; i < ARRAY_SIZE(tsl2540_gain_table); i++) {
			if (tsl2540_gain_table[i] == val) {
				ret = regmap_update_bits(data->regmap,
							 TSL2540_REG_CFG1,
							 TSL2540_CFG1_AGAIN_MASK,
							 i);
				if (!ret)
					data->again_idx = i;
				return ret;
			}
		}
		return -EINVAL;
	default:
		return -EINVAL;
	}
}

static IIO_CONST_ATTR(in_illuminance_hardwaregain_available, "1 4 16 64");

static struct attribute *tsl2540_attributes[] = {
	&iio_const_attr_in_illuminance_hardwaregain_available.dev_attr.attr,
	NULL
};

static const struct attribute_group tsl2540_attribute_group = {
	.attrs = tsl2540_attributes,
};

static const struct iio_chan_spec tsl2540_channels[] = {
	{
		.type = IIO_LIGHT,
		.info_mask_separate = BIT(IIO_CHAN_INFO_PROCESSED) |
				      BIT(IIO_CHAN_INFO_INT_TIME) |
				      BIT(IIO_CHAN_INFO_HARDWAREGAIN),
	},
	{
		.type = IIO_INTENSITY,
		.modified = 1,
		.channel2 = IIO_MOD_LIGHT_BOTH,
		.info_mask_separate = BIT(IIO_CHAN_INFO_RAW),
	},
	{
		.type = IIO_INTENSITY,
		.modified = 1,
		.channel2 = IIO_MOD_LIGHT_IR,
		.info_mask_separate = BIT(IIO_CHAN_INFO_RAW),
	},
};

static const struct iio_info tsl2540_info = {
	.read_raw = tsl2540_read_raw,
	.write_raw = tsl2540_write_raw,
	.attrs = &tsl2540_attribute_group,
};

static void tsl2540_power_off(void *arg)
{
	struct tsl2540_data *data = arg;

	regmap_write(data->regmap, TSL2540_REG_ENABLE, 0);
}

static int tsl2540_init_chip(struct tsl2540_data *data)
{
	unsigned int id;
	int ret;

	ret = regmap_read(data->regmap, TSL2540_REG_ID, &id);
	if (ret)
		return ret;

	if ((id & TSL2540_ID_MASK) != TSL2540_CHIP_ID)
		return dev_err_probe(&data->client->dev, -ENODEV,
				     "Unexpected TSL2540 ID: 0x%02x\n", id);

	ret = regmap_write(data->regmap, TSL2540_REG_ATIME, data->atime);
	if (ret)
		return ret;

	ret = regmap_update_bits(data->regmap, TSL2540_REG_CFG1,
				 TSL2540_CFG1_AGAIN_MASK, data->again_idx);
	if (ret)
		return ret;

	return regmap_write(data->regmap, TSL2540_REG_ENABLE,
			    TSL2540_ENABLE_PON | TSL2540_ENABLE_AEN);
}

static int tsl2540_probe(struct i2c_client *client)
{
	static const char * const regulators[] = { "vdd", "vddio" };
	struct device *dev = &client->dev;
	struct iio_dev *indio_dev;
	struct tsl2540_data *data;
	int ret;

	ret = devm_regulator_bulk_get_enable(dev, ARRAY_SIZE(regulators),
					     regulators);
	if (ret)
		return dev_err_probe(dev, ret, "Failed to enable regulators\n");

	indio_dev = devm_iio_device_alloc(dev, sizeof(*data));
	if (!indio_dev)
		return -ENOMEM;

	data = iio_priv(indio_dev);
	data->client = client;
	data->atime = TSL2540_DEFAULT_ATIME;
	data->again_idx = TSL2540_DEFAULT_AGAIN;
	mutex_init(&data->lock);
	i2c_set_clientdata(client, indio_dev);

	data->regmap = devm_regmap_init_i2c(client, &tsl2540_regmap_config);
	if (IS_ERR(data->regmap))
		return PTR_ERR(data->regmap);

	ret = tsl2540_init_chip(data);
	if (ret)
		return ret;

	ret = devm_add_action_or_reset(dev, tsl2540_power_off, data);
	if (ret)
		return ret;

	indio_dev->info = &tsl2540_info;
	indio_dev->name = "tsl2540";
	indio_dev->modes = INDIO_DIRECT_MODE;
	indio_dev->channels = tsl2540_channels;
	indio_dev->num_channels = ARRAY_SIZE(tsl2540_channels);

	return devm_iio_device_register(dev, indio_dev);
}

static int tsl2540_suspend(struct device *dev)
{
	struct tsl2540_data *data = iio_priv(dev_get_drvdata(dev));

	return regmap_write(data->regmap, TSL2540_REG_ENABLE, 0);
}

static int tsl2540_resume(struct device *dev)
{
	struct tsl2540_data *data = iio_priv(dev_get_drvdata(dev));

	return tsl2540_init_chip(data);
}

static DEFINE_SIMPLE_DEV_PM_OPS(tsl2540_pm_ops, tsl2540_suspend, tsl2540_resume);

static const struct i2c_device_id tsl2540_id[] = {
	{ .name = "tsl2540" },
	{ }
};
MODULE_DEVICE_TABLE(i2c, tsl2540_id);

static const struct of_device_id tsl2540_of_match[] = {
	{ .compatible = "ams,tsl2540" },
	{ }
};
MODULE_DEVICE_TABLE(of, tsl2540_of_match);

static struct i2c_driver tsl2540_driver = {
	.driver = {
		.name = "tsl2540",
		.pm = pm_sleep_ptr(&tsl2540_pm_ops),
		.of_match_table = tsl2540_of_match,
	},
	.probe = tsl2540_probe,
	.id_table = tsl2540_id,
};
module_i2c_driver(tsl2540_driver);

MODULE_AUTHOR("Altaf <altaf@postmarketos.org>");
MODULE_DESCRIPTION("ams TSL2540 ambient light sensor driver");
MODULE_LICENSE("GPL");
