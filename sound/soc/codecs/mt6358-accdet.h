/* SPDX-License-Identifier: GPL-2.0 */
/*
 * Copyright (C) 2026 PostmarketOS
 * MT6358 ALSA SoC ACCDET jack detection interface
 */

#ifndef __MT6358_ACCDET_H__
#define __MT6358_ACCDET_H__

#include <linux/errno.h>

struct snd_soc_component;
struct snd_soc_jack;

#if IS_ENABLED(CONFIG_SND_SOC_MT6358_ACCDET)
int mt6358_accdet_enable_jack_detect(struct snd_soc_component *component,
				     struct snd_soc_jack *jack);
#else
static inline int
mt6358_accdet_enable_jack_detect(struct snd_soc_component *component,
				 struct snd_soc_jack *jack)
{
	return -ENODEV;
}
#endif

#endif
