// SPDX-License-Identifier: GPL-2.0-only
/*
 * Minimal ASoC codec driver for NXP/Goodix TFA9894 (TFA2 family) in
 * CoolFlux DSP-bypass mode.
 */

#include <linux/delay.h>
#include <linux/gpio/consumer.h>
#include <linux/i2c.h>
#include <linux/module.h>
#include <linux/regmap.h>
#include <linux/regulator/consumer.h>
#include <sound/pcm_params.h>
#include <sound/soc.h>

#define TFA9894_SYS_CTRL		0x00
#define TFA9894_SYS_CTRL_PWDN		BIT(0)
#define TFA9894_SYS_CTRL_I2CR		BIT(1)
#define TFA9894_SYS_CTRL_CFE		BIT(2)
#define TFA9894_SYS_CTRL_AMPE		BIT(3)
#define TFA9894_SYS_CTRL_DCA		BIT(4)
#define TFA9894_SYS_CTRL_SBSL		BIT(5)
#define TFA9894_SYS_CTRL_AMPC		BIT(6)

#define TFA9894_SYS_CTRL1		0x01
#define TFA9894_SYS_CTRL1_AMPINSEL_SFT	0
#define TFA9894_SYS_CTRL1_AMPINSEL_MSK	GENMASK(1, 0)
#define TFA9894_SYS_CTRL1_MANSCONF	BIT(2)

#define TFA9894_AUD_CTRL		0x02
#define TFA9894_AUD_CTRL_AUDFS_MSK	GENMASK(3, 0)

#define TFA9894_REVISION		0x03
#define TFA9894_REVISION_DEV_MSK	GENMASK(7, 0)
#define TFA9894_DEV_ID			0x94
#define TFA9894_REV_V36			0x0a94
#define TFA9894_REV_V14			0x1a94
#define TFA9894_REV_N2_A		0x2a94
#define TFA9894_REV_N2_B		0x3a94

#define TFA9894_KEY1			0x0f
#define TFA9894_TDM_CFG0		0x20
#define TFA9894_TDM_CFG0_TDME		BIT(0)
#define TFA9894_TDM_CFG0_TDMSPKE	BIT(1)
#define TFA9894_TDM_CFG0_TDMCLINV	BIT(7)
#define TFA9894_TDM_CFG0_TDMFSPOL	BIT(8)
#define TFA9894_TDM_CFG0_TDMDEL		BIT(9)

#define TFA9894_KEY2			0xa0
#define TFA9894_KEY_SEED		0xfb

struct tfa9894 {
	struct regulator *vddd_supply;
	struct gpio_desc *reset_gpiod;
};

static bool tfa9894_writeable_reg(struct device *dev, unsigned int reg)
{
	return reg != TFA9894_REVISION;
}

static bool tfa9894_volatile_reg(struct device *dev, unsigned int reg)
{
	return reg < TFA9894_REVISION || (reg >= 0x10 && reg <= 0x1f) ||
	       reg == TFA9894_KEY1 || reg == TFA9894_KEY2 ||
	       reg == TFA9894_KEY_SEED;
}

static const struct regmap_config tfa9894_regmap = {
	.reg_bits	= 8,
	.val_bits	= 16,
	.writeable_reg	= tfa9894_writeable_reg,
	.volatile_reg	= tfa9894_volatile_reg,
	.cache_type	= REGCACHE_RBTREE,
};

static const char * const ampinsel_text[] = { "Left", "Right" };
static SOC_ENUM_SINGLE_DECL(ampinsel_enum, TFA9894_SYS_CTRL1,
			    TFA9894_SYS_CTRL1_AMPINSEL_SFT, ampinsel_text);
static const struct snd_kcontrol_new ampinsel_mux =
	SOC_DAPM_ENUM("Amp Input", ampinsel_enum);

static const struct snd_soc_dapm_widget tfa9894_dapm_widgets[] = {
	SND_SOC_DAPM_OUTPUT("OUT"),
	SND_SOC_DAPM_SUPPLY("POWER", TFA9894_SYS_CTRL, 0, 1, NULL, 0),
	SND_SOC_DAPM_OUT_DRV("AMPE", TFA9894_SYS_CTRL, 3, 0, NULL, 0),

	SND_SOC_DAPM_MUX("Amp Input", SND_SOC_NOPM, 0, 0, &ampinsel_mux),
	SND_SOC_DAPM_AIF_IN("AIFINL", "HiFi Playback", 0, SND_SOC_NOPM, 0, 0),
	SND_SOC_DAPM_AIF_IN("AIFINR", "HiFi Playback", 1, SND_SOC_NOPM, 0, 0),
};

static const struct snd_soc_dapm_route tfa9894_dapm_routes[] = {
	{ "OUT", NULL, "AMPE" },
	{ "AMPE", NULL, "POWER" },
	{ "AMPE", NULL, "Amp Input" },
	{ "Amp Input", "Left", "AIFINL" },
	{ "Amp Input", "Right", "AIFINR" },
};

static const struct snd_soc_component_driver tfa9894_component = {
	.dapm_widgets		= tfa9894_dapm_widgets,
	.num_dapm_widgets	= ARRAY_SIZE(tfa9894_dapm_widgets),
	.dapm_routes		= tfa9894_dapm_routes,
	.num_dapm_routes	= ARRAY_SIZE(tfa9894_dapm_routes),
	.use_pmdown_time	= 1,
	.endianness		= 1,
};

static const unsigned int tfa9894_rates[] = {
	8000, 11025, 12000, 16000, 22050, 24000, 32000, 44100, 48000
};

static int tfa9894_hw_params(struct snd_pcm_substream *substream,
			     struct snd_pcm_hw_params *params,
			     struct snd_soc_dai *dai)
{
	unsigned int rate = params_rate(params);
	int i;

	for (i = 0; i < ARRAY_SIZE(tfa9894_rates); i++) {
		if (tfa9894_rates[i] == rate)
			return snd_soc_component_update_bits(dai->component,
							     TFA9894_AUD_CTRL,
							     TFA9894_AUD_CTRL_AUDFS_MSK,
							     i);
	}

	return -EINVAL;
}

static const struct snd_soc_dai_ops tfa9894_dai_ops = {
	.hw_params = tfa9894_hw_params,
};

static struct snd_soc_dai_driver tfa9894_dai = {
	.name = "tfa9894-hifi",
	.playback = {
		.stream_name	= "HiFi Playback",
		.formats	= SNDRV_PCM_FMTBIT_S16_LE,
		.rates		= SNDRV_PCM_RATE_8000_48000,
		.rate_min	= 8000,
		.rate_max	= 48000,
		.channels_min	= 1,
		.channels_max	= 2,
	},
	.ops = &tfa9894_dai_ops,
};

static const struct reg_sequence tfa9894_v36_init[] = {
	{ 0x00, 0xa245 },
	{ 0x02, 0x51e8 },
	{ 0x52, 0xbe17 },
	{ 0x57, 0x0344 },
	{ 0x61, 0x0033 },
	{ 0x71, 0x00cf },
	{ 0x72, 0x34a9 },
	{ 0x73, 0x3808 },
	{ 0x76, 0x0067 },
	{ 0x80, 0x0000 },
	{ 0x81, 0x5715 },
	{ 0x82, 0x0104 },
};

static const struct reg_sequence tfa9894_v14_init[] = {
	{ 0x00, 0xa245 },
	{ 0x01, 0x15da },
	{ 0x02, 0x5288 },
	{ 0x52, 0xbe17 },
	{ 0x53, 0x0dbe },
	{ 0x56, 0x05c3 },
	{ 0x57, 0x0344 },
	{ 0x61, 0x0032 },
	{ 0x71, 0x00cf },
	{ 0x72, 0x34a9 },
	{ 0x73, 0x38c8 },
	{ 0x76, 0x0067 },
	{ 0x80, 0x0000 },
	{ 0x81, 0x5799 },
	{ 0x82, 0x0104 },
};

static const struct reg_sequence tfa9894_n2_init[] = {
	{ 0x00, 0xa245 },
	{ 0x01, 0x15da },
	{ 0x02, 0x51e8 },
	{ 0x52, 0xbe17 },
	{ 0x53, 0x0dbe },
	{ 0x57, 0x0344 },
	{ 0x61, 0x0033 },
	{ 0x71, 0x6ecf },
	{ 0x72, 0x34a9 },
	{ 0x73, 0x38c8 },
	{ 0x76, 0x0067 },
	{ 0x80, 0x0000 },
	{ 0x81, 0x5799 },
	{ 0x82, 0x0104 },
};

static int tfa9894_hw_init(struct device *dev, struct regmap *regmap, unsigned int rev)
{
	const struct reg_sequence *seq;
	size_t seq_len;
	unsigned int key;
	int ret;

	/* Unlock access to factory/analog tuning registers */
	ret = regmap_write(regmap, TFA9894_KEY1, 0x5a6b);
	if (ret)
		return ret;

	ret = regmap_read(regmap, TFA9894_KEY_SEED, &key);
	if (ret)
		return ret;

	ret = regmap_write(regmap, TFA9894_KEY2, key ^ 0x005a);
	if (ret)
		return ret;

	switch (rev) {
	case TFA9894_REV_V36:
		seq = tfa9894_v36_init;
		seq_len = ARRAY_SIZE(tfa9894_v36_init);
		break;
	case TFA9894_REV_V14:
		seq = tfa9894_v14_init;
		seq_len = ARRAY_SIZE(tfa9894_v14_init);
		break;
	case TFA9894_REV_N2_A:
	case TFA9894_REV_N2_B:
		seq = tfa9894_n2_init;
		seq_len = ARRAY_SIZE(tfa9894_n2_init);
		break;
	default:
		dev_warn(dev, "Unknown TFA9894 silicon rev %#06x, skipping tuning\n", rev);
		seq = NULL;
		seq_len = 0;
		break;
	}

	if (seq) {
		ret = regmap_multi_reg_write(regmap, seq, seq_len);
		if (ret)
			return ret;
	}

	/* Bypass CoolFlux DSP, set DCDC follower mode, take I2S Left channel */
	ret = regmap_clear_bits(regmap, TFA9894_SYS_CTRL,
				TFA9894_SYS_CTRL_CFE |
				TFA9894_SYS_CTRL_DCA |
				TFA9894_SYS_CTRL_SBSL |
				TFA9894_SYS_CTRL_AMPC);
	if (ret)
		return ret;

	ret = regmap_update_bits(regmap, TFA9894_SYS_CTRL1,
				 TFA9894_SYS_CTRL1_AMPINSEL_MSK |
				 TFA9894_SYS_CTRL1_MANSCONF,
				 TFA9894_SYS_CTRL1_MANSCONF);
	if (ret)
		return ret;

	/* Standard 2-slot I2S input on speaker sink */
	return regmap_update_bits(regmap, TFA9894_TDM_CFG0,
				  TFA9894_TDM_CFG0_TDME |
				  TFA9894_TDM_CFG0_TDMSPKE |
				  TFA9894_TDM_CFG0_TDMCLINV |
				  TFA9894_TDM_CFG0_TDMFSPOL |
				  TFA9894_TDM_CFG0_TDMDEL,
				  TFA9894_TDM_CFG0_TDME |
				  TFA9894_TDM_CFG0_TDMSPKE |
				  TFA9894_TDM_CFG0_TDMDEL);
}

static void tfa9894_regulator_disable(void *data)
{
	struct tfa9894 *tfa9894 = data;

	regulator_disable(tfa9894->vddd_supply);
}

static int tfa9894_i2c_probe(struct i2c_client *i2c)
{
	struct device *dev = &i2c->dev;
	struct tfa9894 *tfa9894;
	struct regmap *regmap;
	unsigned int val;
	int ret;

	tfa9894 = devm_kzalloc_obj(dev, *tfa9894);
	if (!tfa9894)
		return -ENOMEM;

	i2c_set_clientdata(i2c, tfa9894);

	tfa9894->vddd_supply = devm_regulator_get(dev, "vddd");
	if (IS_ERR(tfa9894->vddd_supply))
		return dev_err_probe(dev, PTR_ERR(tfa9894->vddd_supply),
				     "Failed to get vddd regulator\n");

	tfa9894->reset_gpiod = devm_gpiod_get_optional(dev, "reset", GPIOD_OUT_LOW);
	if (IS_ERR(tfa9894->reset_gpiod))
		return dev_err_probe(dev, PTR_ERR(tfa9894->reset_gpiod),
				     "Failed to get reset GPIO\n");

	regmap = devm_regmap_init_i2c(i2c, &tfa9894_regmap);
	if (IS_ERR(regmap))
		return PTR_ERR(regmap);

	ret = regulator_enable(tfa9894->vddd_supply);
	if (ret)
		return dev_err_probe(dev, ret, "Failed to enable vddd regulator\n");

	ret = devm_add_action_or_reset(dev, tfa9894_regulator_disable, tfa9894);
	if (ret)
		return ret;

	if (tfa9894->reset_gpiod) {
		gpiod_set_value_cansleep(tfa9894->reset_gpiod, 1);
		usleep_range(1000, 2000);
		gpiod_set_value_cansleep(tfa9894->reset_gpiod, 0);
		usleep_range(1000, 2000);
	}

	regcache_cache_bypass(regmap, true);

	/* Dummy read to wake the I2C bus if needed */
	regmap_read(regmap, TFA9894_REVISION, &val);

	ret = regmap_read(regmap, TFA9894_REVISION, &val);
	if (ret)
		return dev_err_probe(dev, ret, "Failed to read revision register\n");

	if ((val & TFA9894_REVISION_DEV_MSK) != TFA9894_DEV_ID) {
		dev_err(dev, "Invalid TFA9894 revision %#06x\n", val);
		return -ENODEV;
	}

	ret = regmap_write(regmap, TFA9894_SYS_CTRL, TFA9894_SYS_CTRL_I2CR);
	if (ret)
		return dev_err_probe(dev, ret, "Failed to reset I2C registers\n");

	usleep_range(1000, 2000);

	ret = tfa9894_hw_init(dev, regmap, val);
	if (ret)
		return dev_err_probe(dev, ret, "Failed to initialize TFA9894\n");

	regcache_cache_bypass(regmap, false);

	return devm_snd_soc_register_component(dev, &tfa9894_component,
					       &tfa9894_dai, 1);
}

static const struct of_device_id tfa9894_of_match[] = {
	{ .compatible = "nxp,tfa9894" },
	{ }
};
MODULE_DEVICE_TABLE(of, tfa9894_of_match);

static struct i2c_driver tfa9894_i2c_driver = {
	.driver = {
		.name = "tfa9894",
		.of_match_table = tfa9894_of_match,
	},
	.probe = tfa9894_i2c_probe,
};
module_i2c_driver(tfa9894_i2c_driver);

MODULE_DESCRIPTION("ASoC NXP/Goodix TFA9894 (TFA2) DSP-bypass driver");
MODULE_LICENSE("GPL");
