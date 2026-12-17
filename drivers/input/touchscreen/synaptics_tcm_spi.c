// SPDX-License-Identifier: GPL-2.0-only
/*
 * Synaptics TouchComm touchscreen over SPI, for "zeroflash" TDDI parts
 * (touch and display driver in one chip, no flash: the host loads the
 * firmware and its configs after every reset). Written for the TD4330
 * in the OPPO F11.
 *
 * After reset the chip runs a micro-bootloader that speaks RMI (function
 * F$35) instead of TouchComm. The host writes the application firmware
 * through F$35; the firmware then reports, in TouchComm, which configs it
 * still needs (touch and display) and the host sends them with
 * CMD_DOWNLOAD_CONFIG. Only then does the chip report touches.
 *
 * TouchComm over SPI: a read clocks out 0xff and returns
 *   0xa5 <code> <length LE16> [0xa5 0x03 <payload> 0x5a]
 * (the payload comes in a second, "continued" read); a write is
 *   <command> <length LE16> <payload>
 * split into max_write_size chunks, later chunks prefixed with
 * CMD_CONTINUE_WRITE. Status codes (< 0x10) answer commands; other codes
 * are reports.
 */

#include <linux/crc32.h>
#include <linux/delay.h>
#include <linux/firmware.h>
#include <linux/gpio/consumer.h>
#include <linux/input.h>
#include <linux/input/mt.h>
#include <linux/input/touchscreen.h>
#include <linux/interrupt.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/slab.h>
#include <linux/spi/spi.h>
#include <linux/unaligned.h>

#define TCM_MARKER		0xa5
#define TCM_PADDING		0x5a

#define TCM_CMD_CONTINUE_WRITE	0x01
#define TCM_CMD_IDENTIFY	0x02
#define TCM_CMD_GET_APP_INFO	0x20
#define TCM_CMD_GET_REPORT_CFG	0x25
#define TCM_CMD_DOWNLOAD_CONFIG	0x30

#define TCM_STATUS_OK		0x01
#define TCM_STATUS_CONT_READ	0x03

#define TCM_REPORT_IDENTIFY	0x10
#define TCM_REPORT_TOUCH	0x11
#define TCM_REPORT_HDL_STATUS	0x1b

#define TCM_MODE_APPLICATION	0x01
#define TCM_MODE_HOST_DOWNLOAD	0x02

/* firmware_status bits of the HDL status report */
#define TCM_HDL_NEED_DISP	BIT(1)
#define TCM_HDL_NEED_APP	BIT(2)
#define TCM_HDL_TOUCH_CONFIG	1
#define TCM_HDL_DISP_CONFIG	2

/* touch report config codes (CMD_GET_TOUCH_REPORT_CONFIG) */
#define TCM_TOUCH_END		0x00
#define TCM_TOUCH_FOREACH_ACTIVE 0x01
#define TCM_TOUCH_FOREACH_OBJ	0x02
#define TCM_TOUCH_FOREACH_END	0x03
#define TCM_TOUCH_PAD_TO_BYTE	0x04
#define TCM_TOUCH_OBJ_INDEX	0x06
#define TCM_TOUCH_OBJ_CLASS	0x07
#define TCM_TOUCH_OBJ_X		0x08
#define TCM_TOUCH_OBJ_Y		0x09

/* micro-bootloader (RMI) */
#define RMI_PDT_ENTRY		0x00e9
#define RMI_F35			0x35
#define F35_CTRL3_OFFSET	18
#define F35_CTRL7_OFFSET	22
#define F35_WRITE_FW_TO_PMEM	4
#define UBL_SPEED_HZ		1000000
#define UBL_BYTE_DELAY_US	20

/* firmware image file */
#define IMAGE_MAGIC		0x4818472b
#define AREA_MAGIC		0x7c05e516

#define TCM_MAX_OBJECTS		10
#define TCM_BUF_SIZE		4096
#define TCM_DEFAULT_MAX_WRITE	1024

struct tcm_area {
	const u8 *data;
	u32 size;
};

struct tcm {
	struct spi_device *spi;
	struct input_dev *input;
	struct gpio_desc *reset_gpio;
	struct touchscreen_properties prop;
	const char *fw_name;

	u8 *rx;			/* TCM_BUF_SIZE, DMA safe */
	u8 *tx;			/* TCM_BUF_SIZE, DMA safe */
	u16 max_write;

	u8 report_cfg[256];
	unsigned int report_cfg_len;
	u16 max_x, max_y;
	unsigned int max_objects;
};

/* ------------------------------------------------------------ SPI I/O */

static int tcm_spi_read(struct tcm *tcm, u8 *buf, unsigned int len)
{
	struct spi_transfer xfer = {
		.tx_buf = tcm->tx,
		.rx_buf = buf,
		.len = len,
	};

	if (len > TCM_BUF_SIZE)
		return -EINVAL;
	memset(tcm->tx, 0xff, len);
	return spi_sync_transfer(tcm->spi, &xfer, 1);
}

static int tcm_spi_write(struct tcm *tcm, const u8 *buf, unsigned int len)
{
	struct spi_transfer xfer = {
		.tx_buf = buf,
		.len = len,
	};

	return spi_sync_transfer(tcm->spi, &xfer, 1);
}

/*
 * RMI register read for the micro-bootloader: two address bytes (bit 15
 * set for reads), then data, one byte per transfer at 1 MHz with a
 * 20 us gap after each byte.
 */
static int tcm_rmi_read(struct tcm *tcm, u16 addr, u8 *data, unsigned int len)
{
	unsigned int n = len + 2, i;
	struct spi_transfer *xfers;
	int ret;

	if (n > TCM_BUF_SIZE)
		return -EINVAL;
	xfers = kcalloc(n, sizeof(*xfers), GFP_KERNEL);
	if (!xfers)
		return -ENOMEM;

	tcm->tx[0] = (addr >> 8) | 0x80;
	tcm->tx[1] = addr & 0xff;
	memset(&tcm->tx[2], 0xff, len);
	for (i = 0; i < n; i++) {
		xfers[i].tx_buf = &tcm->tx[i];
		xfers[i].rx_buf = &tcm->rx[i];
		xfers[i].len = 1;
		xfers[i].speed_hz = UBL_SPEED_HZ;
		xfers[i].delay.value = UBL_BYTE_DELAY_US;
		xfers[i].delay.unit = SPI_DELAY_UNIT_USECS;
	}
	ret = spi_sync_transfer(tcm->spi, xfers, n);
	if (!ret)
		memcpy(data, &tcm->rx[2], len);
	kfree(xfers);
	return ret;
}

static int tcm_rmi_write(struct tcm *tcm, u16 addr, const u8 *data,
			 unsigned int len)
{
	struct spi_transfer xfer = {
		.len = len + 2,
		.speed_hz = UBL_SPEED_HZ,
	};
	u8 *buf;
	int ret;

	buf = kmalloc(len + 2, GFP_KERNEL);
	if (!buf)
		return -ENOMEM;
	buf[0] = (addr >> 8) & 0x7f;
	buf[1] = addr & 0xff;
	memcpy(&buf[2], data, len);
	xfer.tx_buf = buf;
	ret = spi_sync_transfer(tcm->spi, &xfer, 1);
	kfree(buf);
	return ret;
}

/*
 * Read one message. Returns its code (0 when the chip has nothing to
 * send) and the payload in tcm->rx + 2, length in *len.
 */
static int tcm_read_message(struct tcm *tcm, unsigned int *len)
{
	unsigned int length;
	int ret;

	ret = tcm_spi_read(tcm, tcm->rx, 4);
	if (ret)
		return ret;
	*len = 0;
	/* no marker: the firmware is not up (yet), nothing to read */
	if (tcm->rx[0] != TCM_MARKER || tcm->rx[1] == 0)
		return 0;

	length = get_unaligned_le16(&tcm->rx[2]);
	if (length) {
		u8 code = tcm->rx[1];

		if (length + 3 > TCM_BUF_SIZE)
			return -EOVERFLOW;
		ret = tcm_spi_read(tcm, tcm->rx, length + 3);
		if (ret)
			return ret;
		if (tcm->rx[0] != TCM_MARKER ||
		    tcm->rx[1] != TCM_STATUS_CONT_READ)
			return -EIO;
		tcm->rx[1] = code;
	}
	*len = length;
	return tcm->rx[1];
}

/* Wait (polling) for a message with the given code, or any status code */
static int tcm_wait_message(struct tcm *tcm, int code, unsigned int *len,
			    unsigned int timeout_ms)
{
	unsigned long end = jiffies + msecs_to_jiffies(timeout_ms);
	int ret;

	do {
		ret = tcm_read_message(tcm, len);
		if (ret < 0)
			return ret;
		if (ret && (ret == code || (code < 0 && ret < 0x10)))
			return ret;
		if (ret)
			dev_dbg(&tcm->spi->dev, "skipping message %#x\n", ret);
		else
			usleep_range(2000, 3000);
	} while (time_before(jiffies, end));

	return -ETIMEDOUT;
}

/* Send a command and wait for its status. Response payload in rx + 2. */
static int tcm_command(struct tcm *tcm, u8 cmd, const u8 *payload,
		       unsigned int len, unsigned int *resp_len,
		       unsigned int timeout_ms)
{
	unsigned int space = tcm->max_write - 1, done = 0, total = len + 2;
	unsigned int dummy;
	int ret;

	while (done < total) {
		unsigned int n = min(space, total - done), i;

		tcm->tx[0] = done ? TCM_CMD_CONTINUE_WRITE : cmd;
		for (i = 0; i < n; i++) {
			unsigned int pos = done + i;

			if (pos == 0)
				tcm->tx[1 + i] = len & 0xff;
			else if (pos == 1)
				tcm->tx[1 + i] = len >> 8;
			else
				tcm->tx[1 + i] = payload[pos - 2];
		}
		ret = tcm_spi_write(tcm, tcm->tx, n + 1);
		if (ret)
			return ret;
		done += n;
		/* the firmware needs time to take each chunk in */
		if (total > space)
			usleep_range(1000, 1500);
	}

	ret = tcm_wait_message(tcm, -1, resp_len ?: &dummy, timeout_ms);
	if (ret < 0)
		return ret;
	if (ret != TCM_STATUS_OK) {
		dev_err(&tcm->spi->dev, "command %#x failed: status %#x\n",
			cmd, ret);
		return -EIO;
	}
	return 0;
}

/* ------------------------------------------------- zeroflash download */

static int tcm_parse_image(struct tcm *tcm, const struct firmware *fw,
			   struct tcm_area *app, struct tcm_area *app_cfg,
			   struct tcm_area *disp_cfg)
{
	const u8 *img = fw->data;
	size_t size = fw->size;
	u32 n, i;

	if (size < 8 || get_unaligned_le32(img) != IMAGE_MAGIC)
		return -EINVAL;
	n = get_unaligned_le32(img + 4);
	if (8 + 4 * (size_t)n > size)
		return -EINVAL;

	for (i = 0; i < n; i++) {
		u32 off = get_unaligned_le32(img + 8 + 4 * i);
		const u8 *d = img + off;
		struct tcm_area *a = NULL;
		u32 len, csum;

		if (off + 36 > size || get_unaligned_le32(d) != AREA_MAGIC)
			continue;
		len = get_unaligned_le32(d + 28);
		csum = get_unaligned_le32(d + 32);
		if (off + 36 + (size_t)len > size)
			return -EINVAL;

		if (!strncmp(d + 4, "F35_APP_CODE", 12))
			a = app;
		else if (!strncmp(d + 4, "APP_CONFIG", 10))
			a = app_cfg;
		else if (!strncmp(d + 4, "DISPLAY", 7))
			a = disp_cfg;
		if (!a)
			continue;
		if ((crc32_le(~0, d + 36, len) ^ ~0) != csum) {
			dev_err(&tcm->spi->dev, "image area %.16s: bad checksum\n",
				d + 4);
			return -EINVAL;
		}
		a->data = d + 36;
		a->size = len;
	}

	if (!app->size || !app_cfg->size || !disp_cfg->size)
		return -EINVAL;
	return 0;
}

static void tcm_reset(struct tcm *tcm)
{
	gpiod_set_value_cansleep(tcm->reset_gpio, 1);
	msleep(20);
	gpiod_set_value_cansleep(tcm->reset_gpio, 0);
	msleep(12);
}

static int tcm_download_app(struct tcm *tcm, const struct tcm_area *app)
{
	struct device *dev = &tcm->spi->dev;
	u8 pdt[6], cmd = F35_WRITE_FW_TO_PMEM;
	int ret, try;

	for (try = 0; try < 3; try++) {
		tcm_reset(tcm);
		ret = tcm_rmi_read(tcm, RMI_PDT_ENTRY, pdt, sizeof(pdt));
		if (!ret && pdt[5] == RMI_F35)
			break;
		ret = -ENODEV;
	}
	if (ret) {
		dev_err(dev, "micro-bootloader (RMI F$35) not found\n");
		return ret;
	}

	/* pdt[2]: F$35 control register base */
	ret = tcm_rmi_write(tcm, pdt[2] + F35_CTRL3_OFFSET, &cmd, 1);
	if (!ret)
		ret = tcm_rmi_write(tcm, pdt[2] + F35_CTRL7_OFFSET,
				    app->data, app->size);
	if (ret)
		dev_err(dev, "application firmware download failed: %d\n", ret);
	msleep(20);
	return ret;
}

static int tcm_download_configs(struct tcm *tcm, u16 status,
				const struct tcm_area *app_cfg,
				const struct tcm_area *disp_cfg)
{
	unsigned int len, size, i;
	u8 *buf;
	int ret = 0;

	size = max(ALIGN(app_cfg->size, 8), disp_cfg->size) + 2;
	buf = kzalloc(size, GFP_KERNEL);
	if (!buf)
		return -ENOMEM;

	for (i = 0; i < 4 && (status & (TCM_HDL_NEED_APP | TCM_HDL_NEED_DISP)); i++) {
		const struct tcm_area *cfg;

		buf[0] = 1;
		if (status & TCM_HDL_NEED_APP) {
			cfg = app_cfg;
			buf[1] = TCM_HDL_TOUCH_CONFIG;
			len = ALIGN(cfg->size, 8);
		} else {
			cfg = disp_cfg;
			buf[1] = TCM_HDL_DISP_CONFIG;
			len = cfg->size;
		}
		memset(&buf[2], 0, len);
		memcpy(&buf[2], cfg->data, cfg->size);

		ret = tcm_command(tcm, TCM_CMD_DOWNLOAD_CONFIG, buf, len + 2,
				  &len, 3000);
		if (ret)
			break;
		status = len >= 2 ? get_unaligned_le16(&tcm->rx[2]) : 0;
	}
	if (!ret && (status & (TCM_HDL_NEED_APP | TCM_HDL_NEED_DISP)))
		ret = -EIO;

	kfree(buf);
	return ret;
}

static int tcm_start_firmware(struct tcm *tcm)
{
	struct device *dev = &tcm->spi->dev;
	struct tcm_area app = {}, app_cfg = {}, disp_cfg = {};
	const struct firmware *fw;
	unsigned int len;
	int ret;

	ret = request_firmware(&fw, tcm->fw_name, dev);
	if (ret)
		return dev_err_probe(dev, ret, "cannot load %s\n", tcm->fw_name);

	ret = tcm_parse_image(tcm, fw, &app, &app_cfg, &disp_cfg);
	if (ret) {
		dev_err(dev, "%s: not a valid zeroflash image\n", tcm->fw_name);
		goto out;
	}

	ret = tcm_download_app(tcm, &app);
	if (ret)
		goto out;

	/* The firmware announces itself in host download mode... */
	ret = tcm_wait_message(tcm, TCM_REPORT_IDENTIFY, &len, 1000);
	if (ret < 0) {
		dev_err(dev, "no identify report after firmware download\n");
		goto out;
	}
	if (len >= 24) {
		tcm->max_write = get_unaligned_le16(&tcm->rx[2 + 22]);
		if (tcm->max_write < 16 || tcm->max_write > TCM_BUF_SIZE)
			tcm->max_write = TCM_DEFAULT_MAX_WRITE;
		dev_info(dev, "firmware %.16s, mode %#x, max write %u\n",
			 &tcm->rx[2 + 2], tcm->rx[2 + 1], tcm->max_write);
	}

	/* ...and asks for its configs */
	ret = tcm_wait_message(tcm, TCM_REPORT_HDL_STATUS, &len, 1000);
	if (ret < 0 || len < 2) {
		dev_err(dev, "no host download status report\n");
		ret = ret < 0 ? ret : -EIO;
		goto out;
	}
	ret = tcm_download_configs(tcm, get_unaligned_le16(&tcm->rx[2]),
				   &app_cfg, &disp_cfg);
	if (ret)
		dev_err(dev, "config download failed: %d\n", ret);
out:
	release_firmware(fw);
	return ret;
}

static int tcm_read_app_info(struct tcm *tcm)
{
	struct device *dev = &tcm->spi->dev;
	unsigned int len;
	int ret;

	ret = tcm_command(tcm, TCM_CMD_IDENTIFY, NULL, 0, &len, 1000);
	if (ret)
		return ret;
	if (len < 2 || tcm->rx[2 + 1] != TCM_MODE_APPLICATION) {
		dev_err(dev, "firmware not in application mode\n");
		return -EIO;
	}

	ret = tcm_command(tcm, TCM_CMD_GET_APP_INFO, NULL, 0, &len, 1000);
	if (ret)
		return ret;
	if (len < 40)
		return -EIO;
	tcm->max_x = get_unaligned_le16(&tcm->rx[2 + 32]);
	tcm->max_y = get_unaligned_le16(&tcm->rx[2 + 34]);
	tcm->max_objects = min_t(unsigned int,
				 get_unaligned_le16(&tcm->rx[2 + 36]),
				 TCM_MAX_OBJECTS);

	ret = tcm_command(tcm, TCM_CMD_GET_REPORT_CFG, NULL, 0, &len, 1000);
	if (ret)
		return ret;
	tcm->report_cfg_len = min_t(unsigned int, len, sizeof(tcm->report_cfg));
	memcpy(tcm->report_cfg, &tcm->rx[2], tcm->report_cfg_len);

	dev_info(dev, "%ux%u, %u objects\n", tcm->max_x + 1, tcm->max_y + 1,
		 tcm->max_objects);
	return 0;
}

/* -------------------------------------------------------- touch reports */

static u32 tcm_bits(const u8 *data, unsigned int len, unsigned int offset,
		    unsigned int bits)
{
	u32 v = 0;
	unsigned int i;

	for (i = 0; i < bits && i < 32; i++) {
		unsigned int b = offset + i;

		if (b / 8 >= len)
			break;
		if (data[b / 8] & BIT(b % 8))
			v |= BIT(i);
	}
	return v;
}

/*
 * Walk the report with the firmware's report config: a list of
 * <code> [<bits>] entries, where the FOREACH codes bracket the per-object
 * fields.
 */
static void tcm_report_touch(struct tcm *tcm, const u8 *data, unsigned int len)
{
	const u8 *cfg = tcm->report_cfg;
	unsigned int clen = tcm->report_cfg_len, bits = len * 8;
	unsigned int c = 0, off = 0, obj_start = 0;
	u32 index = 0, class = 0, x = 0, y = 0;
	bool in_obj = false;

	while (c < clen && off <= bits) {
		u8 code = cfg[c++];
		unsigned int size;

		switch (code) {
		case TCM_TOUCH_END:
			c = clen;
			continue;
		case TCM_TOUCH_FOREACH_ACTIVE:
		case TCM_TOUCH_FOREACH_OBJ:
			obj_start = c;
			in_obj = true;
			index = class = x = y = 0;
			continue;
		case TCM_TOUCH_FOREACH_END:
			if (class && index < tcm->max_objects) {
				input_mt_slot(tcm->input, index);
				input_mt_report_slot_state(tcm->input,
							   MT_TOOL_FINGER, true);
				touchscreen_report_pos(tcm->input, &tcm->prop,
						       x, y, true);
			}
			/* next object, while the report has room for one */
			if (in_obj && off < bits) {
				c = obj_start;
				index = class = x = y = 0;
			}
			continue;
		case TCM_TOUCH_PAD_TO_BYTE:
			off = ALIGN(off, 8);
			continue;
		}

		if (c >= clen)
			break;
		size = cfg[c++];
		if (off + size > bits)
			break;
		switch (code) {
		case TCM_TOUCH_OBJ_INDEX:
			index = tcm_bits(data, len, off, size);
			break;
		case TCM_TOUCH_OBJ_CLASS:
			class = tcm_bits(data, len, off, size);
			break;
		case TCM_TOUCH_OBJ_X:
			x = tcm_bits(data, len, off, size);
			break;
		case TCM_TOUCH_OBJ_Y:
			y = tcm_bits(data, len, off, size);
			break;
		}
		off += size;
	}

	input_mt_sync_frame(tcm->input);
	input_sync(tcm->input);
}

static irqreturn_t tcm_irq(int irq, void *dev_id)
{
	struct tcm *tcm = dev_id;
	unsigned int len;
	int ret;

	ret = tcm_read_message(tcm, &len);
	if (ret == TCM_REPORT_TOUCH)
		tcm_report_touch(tcm, &tcm->rx[2], len);
	else if (ret == TCM_REPORT_IDENTIFY)
		dev_warn(&tcm->spi->dev, "unexpected reset of the touch firmware\n");
	return IRQ_HANDLED;
}

/* ---------------------------------------------------------------- probe */

static int tcm_probe(struct spi_device *spi)
{
	struct device *dev = &spi->dev;
	struct tcm *tcm;
	int ret;

	tcm = devm_kzalloc(dev, sizeof(*tcm), GFP_KERNEL);
	if (!tcm)
		return -ENOMEM;
	tcm->spi = spi;
	tcm->max_write = TCM_DEFAULT_MAX_WRITE;
	spi_set_drvdata(spi, tcm);

	tcm->rx = devm_kmalloc(dev, TCM_BUF_SIZE, GFP_KERNEL);
	tcm->tx = devm_kmalloc(dev, TCM_BUF_SIZE, GFP_KERNEL);
	if (!tcm->rx || !tcm->tx)
		return -ENOMEM;

	if (!spi->max_speed_hz)
		spi->max_speed_hz = 9600000;
	ret = spi_setup(spi);
	if (ret)
		return ret;

	tcm->reset_gpio = devm_gpiod_get(dev, "reset", GPIOD_OUT_LOW);
	if (IS_ERR(tcm->reset_gpio))
		return dev_err_probe(dev, PTR_ERR(tcm->reset_gpio),
				     "cannot get reset gpio\n");

	tcm->fw_name = "synaptics/tcm-zeroflash.img";
	device_property_read_string(dev, "firmware-name", &tcm->fw_name);

	ret = tcm_start_firmware(tcm);
	if (ret)
		return ret;
	ret = tcm_read_app_info(tcm);
	if (ret)
		return dev_err_probe(dev, ret, "cannot read application info\n");

	tcm->input = devm_input_allocate_device(dev);
	if (!tcm->input)
		return -ENOMEM;
	tcm->input->name = "Synaptics TouchComm touchscreen";
	tcm->input->id.bustype = BUS_SPI;
	input_set_abs_params(tcm->input, ABS_MT_POSITION_X, 0, tcm->max_x, 0, 0);
	input_set_abs_params(tcm->input, ABS_MT_POSITION_Y, 0, tcm->max_y, 0, 0);
	touchscreen_parse_properties(tcm->input, true, &tcm->prop);
	ret = input_mt_init_slots(tcm->input, tcm->max_objects,
				  INPUT_MT_DIRECT | INPUT_MT_DROP_UNUSED);
	if (ret)
		return ret;
	ret = input_register_device(tcm->input);
	if (ret)
		return ret;

	return devm_request_threaded_irq(dev, spi->irq, NULL, tcm_irq,
					 IRQF_ONESHOT, dev_name(dev), tcm);
}

static const struct of_device_id tcm_of_match[] = {
	{ .compatible = "syna,td4330" },
	{ }
};
MODULE_DEVICE_TABLE(of, tcm_of_match);

/*
 * On the OPPO F11 the bootloader merges a vendor overlay into the touch
 * node that replaces its compatible with "oppo,tp_noflash" (and keeps
 * our properties), so the SPI device id is "tp_noflash".
 */
static const struct spi_device_id tcm_spi_ids[] = {
	{ "td4330" },
	{ "tp_noflash" },
	{ }
};
MODULE_DEVICE_TABLE(spi, tcm_spi_ids);

static struct spi_driver tcm_driver = {
	.driver = {
		.name = "synaptics-tcm-spi",
		.of_match_table = tcm_of_match,
	},
	.probe = tcm_probe,
	.id_table = tcm_spi_ids,
};
module_spi_driver(tcm_driver);

MODULE_DESCRIPTION("Synaptics TouchComm zeroflash touchscreen (SPI)");
MODULE_LICENSE("GPL");
