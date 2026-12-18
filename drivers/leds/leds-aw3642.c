// SPDX-License-Identifier: GPL-2.0-only
/* Awinic AW3642 continuous torch mode */

#include <linux/i2c.h>
#include <linux/leds.h>
#include <linux/module.h>
#include <linux/regulator/consumer.h>

#define AW3642_REG_ID		0x00
#define AW3642_REG_ENABLE	0x01
#define AW3642_REG_TORCH	0x05
#define AW3642_REG_TIMING	0x08
#define AW3642_ID		0x36
#define AW3642_STANDBY		0x03
#define AW3642_TORCH		0x0b

static int aw3642_set(struct led_classdev *led, enum led_brightness brightness)
{
	struct i2c_client *client = to_i2c_client(led->dev->parent);
	int ret;

	if (brightness) {
		ret = i2c_smbus_write_byte_data(client, AW3642_REG_TORCH,
						brightness - 1);
		if (ret < 0)
			return ret;
	}

	return i2c_smbus_write_byte_data(client, AW3642_REG_ENABLE,
					 brightness ? AW3642_TORCH : AW3642_STANDBY);
}

static int aw3642_probe(struct i2c_client *client)
{
	struct device *dev = &client->dev;
	struct led_classdev *led;
	int ret;

	ret = devm_regulator_get_enable(dev, "vio");
	if (ret)
		return dev_err_probe(dev, ret, "cannot power I2C interface\n");

	ret = i2c_smbus_read_byte_data(client, AW3642_REG_ID);
	if (ret < 0)
		return ret;
	if (ret != AW3642_ID)
		return -ENODEV;

	ret = i2c_smbus_write_byte_data(client, AW3642_REG_ENABLE, AW3642_STANDBY);
	if (ret < 0)
		return ret;

	ret = i2c_smbus_write_byte_data(client, AW3642_REG_TIMING, 0x19);
	if (ret < 0)
		return ret;

	led = devm_kzalloc(dev, sizeof(*led), GFP_KERNEL);
	if (!led)
		return -ENOMEM;

	led->name = "aw3642:white:torch";
	/* Limit continuous operation to the F11's stock torch code 17. */
	led->max_brightness = 18;
	led->brightness_set_blocking = aw3642_set;
	led->flags = LED_CORE_SUSPENDRESUME;

	return devm_led_classdev_register(dev, led);
}

static void aw3642_shutdown(struct i2c_client *client)
{
	i2c_smbus_write_byte_data(client, AW3642_REG_ENABLE, AW3642_STANDBY);
}

static const struct of_device_id aw3642_of_match[] = {
	{ .compatible = "awinic,aw3642" },
	{ }
};
MODULE_DEVICE_TABLE(of, aw3642_of_match);

static struct i2c_driver aw3642_driver = {
	.driver = {
		.name = "aw3642",
		.of_match_table = aw3642_of_match,
	},
	.probe = aw3642_probe,
	.shutdown = aw3642_shutdown,
};
module_i2c_driver(aw3642_driver);

MODULE_DESCRIPTION("Awinic AW3642 torch LED driver");
MODULE_LICENSE("GPL");
