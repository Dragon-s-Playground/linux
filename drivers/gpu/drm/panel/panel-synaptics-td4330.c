// SPDX-License-Identifier: GPL-2.0-only
/*
 * Synaptics TD4330 based 1080x2340 DSI panels, as on the OPPO F11
 * (JDI glass, DSJM module).
 *
 * The vendor kernel drives this panel in command mode. The TD4330's
 * interface register (B7h) also selects video mode (51h instead of 40h,
 * as in MediaTek's reference TD4330 drivers), which is what the MediaTek
 * DSI host handles, so the panel is switched to video mode here.
 *
 * The TD4330 is a touch and display driver: its reset line resets the
 * touch side too, which then needs its firmware again. The bootloader
 * powers the panel up and resets it, so for now this driver neither
 * resets nor powers it down, and only sends commands.
 */

#include <linux/delay.h>
#include <linux/gpio/consumer.h>
#include <linux/module.h>
#include <linux/of.h>

#include <video/mipi_display.h>

#include <drm/drm_mipi_dsi.h>
#include <drm/drm_modes.h>
#include <drm/drm_panel.h>
#include <drm/drm_probe_helper.h>

struct td4330 {
	struct drm_panel panel;
	struct mipi_dsi_device *dsi;
};

static inline struct td4330 *to_td4330(struct drm_panel *panel)
{
	return container_of(panel, struct td4330, panel);
}

static int td4330_on(struct td4330 *ctx)
{
	struct mipi_dsi_multi_context dsi_ctx = { .dsi = ctx->dsi };

	ctx->dsi->mode_flags |= MIPI_DSI_MODE_LPM;

	/* the bootloader left the panel on, in command mode */
	mipi_dsi_dcs_set_display_off_multi(&dsi_ctx);
	mipi_dsi_msleep(&dsi_ctx, 20);
	mipi_dsi_dcs_enter_sleep_mode_multi(&dsi_ctx);
	mipi_dsi_msleep(&dsi_ctx, 80);

	/* manufacturer command access: all */
	mipi_dsi_generic_write_seq_multi(&dsi_ctx, 0xb0, 0x00);
	/* interface setting: video mode */
	mipi_dsi_generic_write_seq_multi(&dsi_ctx, 0xb7, 0x51, 0x00, 0x00, 0x00);
	/* the vendor init sequence (CABC, brightness control) */
	mipi_dsi_generic_write_seq_multi(&dsi_ctx, 0xb8,
					 0x27, 0x3d, 0x10, 0xbe, 0x1e, 0x04, 0x0a);
	mipi_dsi_generic_write_seq_multi(&dsi_ctx, 0xce,
					 0x2c, 0x40, 0x49, 0x53, 0x59, 0x5e, 0x63,
					 0x68, 0x6e, 0x74, 0x7e, 0x8a, 0x98, 0xa8,
					 0xbb, 0xd0, 0xe7, 0xff, 0x05, 0x86, 0x04,
					 0x04, 0x42, 0x00, 0x69, 0x5a, 0x40, 0x11,
					 0xf4, 0x00, 0x00, 0x04, 0xfa, 0x00, 0x00);
	mipi_dsi_generic_write_seq_multi(&dsi_ctx, 0xd6, 0x01);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, MIPI_DCS_SET_DISPLAY_BRIGHTNESS,
				     0xff, 0xf0);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, MIPI_DCS_WRITE_CONTROL_DISPLAY, 0x24);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, MIPI_DCS_WRITE_POWER_SAVE, 0x81);
	mipi_dsi_dcs_set_tear_on_multi(&dsi_ctx, MIPI_DSI_DCS_TEAR_MODE_VBLANK);

	mipi_dsi_dcs_exit_sleep_mode_multi(&dsi_ctx);
	mipi_dsi_msleep(&dsi_ctx, 120);
	mipi_dsi_dcs_set_display_on_multi(&dsi_ctx);
	mipi_dsi_msleep(&dsi_ctx, 20);

	return dsi_ctx.accum_err;
}

static int td4330_off(struct td4330 *ctx)
{
	struct mipi_dsi_multi_context dsi_ctx = { .dsi = ctx->dsi };

	ctx->dsi->mode_flags &= ~MIPI_DSI_MODE_LPM;

	mipi_dsi_dcs_set_display_off_multi(&dsi_ctx);
	mipi_dsi_msleep(&dsi_ctx, 20);
	mipi_dsi_dcs_enter_sleep_mode_multi(&dsi_ctx);
	mipi_dsi_msleep(&dsi_ctx, 80);

	return dsi_ctx.accum_err;
}

static int td4330_prepare(struct drm_panel *panel)
{
	struct td4330 *ctx = to_td4330(panel);
	int ret;

	ret = td4330_on(ctx);
	if (ret < 0)
		dev_err(&ctx->dsi->dev, "Failed to initialize panel: %d\n", ret);
	return ret;
}

static int td4330_unprepare(struct drm_panel *panel)
{
	struct td4330 *ctx = to_td4330(panel);
	int ret;

	ret = td4330_off(ctx);
	if (ret < 0)
		dev_err(&ctx->dsi->dev, "Failed to un-initialize panel: %d\n", ret);
	return 0;
}

/* porches from MediaTek's video mode TD4330 reference */
static const struct drm_display_mode td4330_mode = {
	.clock = (1080 + 40 + 20 + 40) * (2340 + 10 + 2 + 16) * 60 / 1000,
	.hdisplay = 1080,
	.hsync_start = 1080 + 40,
	.hsync_end = 1080 + 40 + 20,
	.htotal = 1080 + 40 + 20 + 40,
	.vdisplay = 2340,
	.vsync_start = 2340 + 10,
	.vsync_end = 2340 + 10 + 2,
	.vtotal = 2340 + 10 + 2 + 16,
	.width_mm = 69,
	.height_mm = 151,
	.type = DRM_MODE_TYPE_DRIVER,
};

static int td4330_get_modes(struct drm_panel *panel,
			    struct drm_connector *connector)
{
	return drm_connector_helper_get_modes_fixed(connector, &td4330_mode);
}

static const struct drm_panel_funcs td4330_panel_funcs = {
	.prepare = td4330_prepare,
	.unprepare = td4330_unprepare,
	.get_modes = td4330_get_modes,
};

static int td4330_probe(struct mipi_dsi_device *dsi)
{
	struct device *dev = &dsi->dev;
	struct td4330 *ctx;
	int ret;

	ctx = devm_drm_panel_alloc(dev, struct td4330, panel,
				   &td4330_panel_funcs, DRM_MODE_CONNECTOR_DSI);
	if (IS_ERR(ctx))
		return PTR_ERR(ctx);

	ctx->dsi = dsi;
	mipi_dsi_set_drvdata(dsi, ctx);

	dsi->lanes = 4;
	dsi->format = MIPI_DSI_FMT_RGB888;
	dsi->mode_flags = MIPI_DSI_MODE_VIDEO | MIPI_DSI_MODE_VIDEO_BURST |
			  MIPI_DSI_CLOCK_NON_CONTINUOUS;

	ctx->panel.prepare_prev_first = true;

	ret = drm_panel_of_backlight(&ctx->panel);
	if (ret)
		return dev_err_probe(dev, ret, "Failed to get backlight\n");

	drm_panel_add(&ctx->panel);

	ret = mipi_dsi_attach(dsi);
	if (ret < 0) {
		drm_panel_remove(&ctx->panel);
		return dev_err_probe(dev, ret, "Failed to attach to DSI host\n");
	}

	return 0;
}

static void td4330_remove(struct mipi_dsi_device *dsi)
{
	struct td4330 *ctx = mipi_dsi_get_drvdata(dsi);
	int ret;

	ret = mipi_dsi_detach(dsi);
	if (ret < 0)
		dev_err(&dsi->dev, "Failed to detach from DSI host: %d\n", ret);

	drm_panel_remove(&ctx->panel);
}

static const struct of_device_id td4330_of_match[] = {
	{ .compatible = "oppo,cph1911-td4330-dsjm" },
	{ /* sentinel */ }
};
MODULE_DEVICE_TABLE(of, td4330_of_match);

static struct mipi_dsi_driver td4330_driver = {
	.probe = td4330_probe,
	.remove = td4330_remove,
	.driver = {
		.name = "panel-synaptics-td4330",
		.of_match_table = td4330_of_match,
	},
};
module_mipi_dsi_driver(td4330_driver);

MODULE_DESCRIPTION("DRM driver for Synaptics TD4330 based DSI panels");
MODULE_LICENSE("GPL");
