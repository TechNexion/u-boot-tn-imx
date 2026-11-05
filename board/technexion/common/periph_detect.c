 // SPDX-License-Identifier: GPL-2.0+
 /*
  * Copyright 2021 TechNexion Ltd.
  *
  * Author: Richard Hu <richard.hu@technexion.com>
  *
  */

#include <i2c.h>
#include <env.h>
#include <dm/uclass.h>
#include <usb.h>
#include <linux/compat.h>
#include "periph_detect.h"
#include <linux/delay.h>
#include <dm/device.h>
#include <dm/uclass-internal.h>
#include <miiphy.h>
#include <phy.h>

#define ENV_DTOVERLAY		"dtoverlay"
#define SIZE_DTOVERLAY		(256)

int tn_debug(const char *fmt, ...)
{
#ifdef TN_DEBUG
	va_list args;
	uint i;

	va_start(args, fmt);
	i = vprintf(fmt, args);
	va_end(args);

	return i;
#endif
	return 0;
}

static int _add_dtoverlay(const char *ov_name)
{
	char *dtoverlay = NULL;
	char arr_dtov[SIZE_DTOVERLAY] = { '\0' };

	if (ov_name == NULL) {
		return(-1);
	}

	dtoverlay = env_get(ENV_DTOVERLAY);
	if (dtoverlay == NULL) {
		printf("%s: adding overlay for %s\n", __FILE__, ov_name);
		snprintf(arr_dtov, SIZE_DTOVERLAY, "%s", ov_name);
	} else if(strstr(dtoverlay, ov_name)) {
		printf("%s: existed overlay name: %s\n", __FILE__, ov_name);
		snprintf(arr_dtov, SIZE_DTOVERLAY, "%s", dtoverlay);
	} else {
		printf("%s: adding overlay for %s\n", __FILE__, ov_name);
		snprintf(arr_dtov, SIZE_DTOVERLAY, "%s %s", dtoverlay, ov_name);
	}

	return(env_set(ENV_DTOVERLAY, arr_dtov));
}

static int _remove_dtoverlay(const char *ov_name)
{
	char *dtoverlay = NULL;
	char arr_dtov[SIZE_DTOVERLAY] = { '\0' };
	char *token;
	char temp_dtov[SIZE_DTOVERLAY];
	int first = 1;

	if (ov_name == NULL) {
		return(-1);
	}

	dtoverlay = env_get(ENV_DTOVERLAY);
	if (dtoverlay == NULL) {
		return(0); /* Nothing to remove */
	}

	/* Copy to temp buffer for tokenization */
	snprintf(temp_dtov, SIZE_DTOVERLAY, "%s", dtoverlay);

	/* Parse space-separated overlays and rebuild without the target */
	token = strtok(temp_dtov, " ");
	while (token != NULL) {
		if (strcmp(token, ov_name) != 0) {
			if (first) {
				snprintf(arr_dtov, SIZE_DTOVERLAY, "%s", token);
				first = 0;
			} else {
				int len = strlen(arr_dtov);
				snprintf(arr_dtov + len, SIZE_DTOVERLAY - len, " %s", token);
			}
		} else {
			printf("%s: removing overlay for %s\n", __FILE__, ov_name);
		}
		token = strtok(NULL, " ");
	}

	return(env_set(ENV_DTOVERLAY, arr_dtov));
}

/*
 * Keep one camera overlay per CSI port. A saved overlay on the same port is
 * replaced by the detected one, unless it is the tunnel variant of a GMSL
 * camera overlay.
 */
static int _add_camera_dtoverlay(const char *ov_name)
{
	const char *port = strrchr(ov_name, '-');
	char *dtoverlay = env_get(ENV_DTOVERLAY);
	char tunnel[64];
	char temp_dtov[SIZE_DTOVERLAY];
	char arr_dtov[SIZE_DTOVERLAY] = { '\0' };
	char *token, *next;
	size_t len, port_len;
	int keep_tunnel = 0;

	if ((port == NULL) || strncmp(port, "-csi", 4) || (dtoverlay == NULL))
		return(_add_dtoverlay(ov_name));

	/* Only GMSL camera overlays have a tunnel variant. */
	if (strstr(ov_name, "-gm2-"))
		snprintf(tunnel, sizeof(tunnel), "%.*s-tunnel%s",
			 (int)(port - ov_name), ov_name, port);
	else
		tunnel[0] = '\0';
	snprintf(temp_dtov, SIZE_DTOVERLAY, "%s", dtoverlay);
	port_len = strlen(port);

	for (token = temp_dtov; token != NULL; token = next) {
		next = strchr(token, ' ');
		if (next != NULL)
			*next++ = '\0';
		if (*token == '\0')
			continue;

		len = strlen(token);
		if (strcmp(token, tunnel) == 0) {
			printf("%s: keeping tunnel overlay %s\n", __FILE__, token);
			keep_tunnel = 1;
		} else if ((len >= port_len) &&
			   (strcmp(token + len - port_len, port) == 0) &&
			   (strcmp(token, ov_name) != 0)) {
			printf("%s: replacing overlay %s with %s\n",
			       __FILE__, token, ov_name);
			continue;
		}

		len = strlen(arr_dtov);
		snprintf(arr_dtov + len, SIZE_DTOVERLAY - len, "%s%s",
			 len ? " " : "", token);
	}

	env_set(ENV_DTOVERLAY, arr_dtov[0] ? arr_dtov : NULL);
	if (keep_tunnel)
		return(0);

	return(_add_dtoverlay(ov_name));
}

static struct udevice * _check_i2c_dev(int bus_idx, uint addr) {
	struct udevice *bus = NULL;
	struct udevice *i2c_dev = NULL;

	if (uclass_get_device_by_seq(UCLASS_I2C, bus_idx, &bus)) {
		tn_debug("%s: Can't find bus\n", __func__);
		return(NULL);
	}

	mdelay(100);
	dm_i2c_probe(bus, addr, 0, &i2c_dev);

	return(i2c_dev);
}

/* { bus, addr, id_reg, id, ov_name, detect_i2c } */
__weak int detect_i2c(struct tn_display const *dev)
{
#if CONFIG_IS_ENABLED(DM_I2C)
	struct udevice *udev = NULL;
	int read_id = -1;

	tn_debug("Detect func: %s, for overlay: %s\n", __func__, dev->ov_name);
	udev = _check_i2c_dev(dev->bus, dev->addr);
	if (udev != NULL) {
		read_id = dm_i2c_reg_read(udev, dev->id_reg);
		if (read_id == dev->id) {
			return(1);
		}
	}
#endif
	return 0;
}

#define EXC3000_RETRY_TIMES 1
/* { bus, addr, UNUSED, resolution, ov_name, detect_exc3000_i2c } */
__weak int detect_exc3000_i2c(struct tn_display const *dev)
{
#if CONFIG_IS_ENABLED(DM_I2C)
	struct udevice *udev = NULL;
	struct i2c_msg msg_read_frame, msg_vendor_req;
	int vendor_resolution = 0;
	u8 read_vendor_buf[20];
	int retry = 0;

	u8 i2c_buf_read_frame[2] = { 0x27, 0x00 };
	msg_read_frame.addr = 0x2a;
	msg_read_frame.flags = 0;
	msg_read_frame.len = 2;
	msg_read_frame.buf = i2c_buf_read_frame;

	u8 i2c_buf_vendor_req[68] = { 0x67, 0x00, 0x42, 0x00, 0x03, 0x01, 0x45, 0x00,
	0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
	0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
	0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
	0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
	0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
	0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00 };
	msg_vendor_req.addr = 0x2a;
	msg_vendor_req.flags = 0;
	msg_vendor_req.len = 68;
	msg_vendor_req.buf = i2c_buf_vendor_req;

	tn_debug("Detect func: %s, for overlay: %s\n", __func__, dev->ov_name);
	udev = _check_i2c_dev(dev->bus, dev->addr);
	if (udev == NULL)
		goto skip_detect_exc3000_i2c;
RETRY_EXC3000:
	// clear read_frame
	mdelay(20);
	dm_i2c_xfer(udev, &msg_read_frame, 1);
	mdelay(50);
	dm_i2c_read(udev, 0, read_vendor_buf, 20);
	mdelay(50);

	// send vendor request
	dm_i2c_xfer(udev, &msg_vendor_req, 1);
	mdelay(50);
	dm_i2c_xfer(udev, &msg_read_frame, 1);
	mdelay(50);
	dm_i2c_read(udev, 0, read_vendor_buf, 20);

	// change ascii char to int
	for (int i=16; i< 19; i++) {
		// if not ASCII number, retry or exit.
		if ((read_vendor_buf[i] < 0x30) || (read_vendor_buf[i] > 0x39)){
			if (retry < EXC3000_RETRY_TIMES){
				retry ++;
				tn_debug("%s: i2c transfer error. retry=%d\n",__func__, retry);
				goto RETRY_EXC3000;
			} else {
				tn_debug("%s: i2c transfer error. retry=%d, exit.\n",__func__, retry);
				goto skip_detect_exc3000_i2c;
			}
		}
		tn_debug("detect_exc3000_i2c: read_buf[%d] = %c\n",i , read_vendor_buf[i]);
		vendor_resolution += (read_vendor_buf[i] - 0x30);
		if (i!=18)
			vendor_resolution *= 10;
		tn_debug("detect_exc3000_i2c: vendor_resolution=%u\n", vendor_resolution);
	}
	if (vendor_resolution == dev->id)
		return(1);

skip_detect_exc3000_i2c:
#endif
	return 0;
}

#define VIZIONPANEL_SER_ADDR 0x0C
#define VIZIONPANEL_DES_ADDR 0x2C
#define VIZIONPANEL_SER_INIT_SIZE 14
#define VIZIONPANEL_DES_INIT_SIZE 11
int vizionpanel_init(int vizionpanel_i2c_bus)
{
	struct udevice *udev = NULL;
	int i;

	uint ser_init_offset[VIZIONPANEL_SER_INIT_SIZE] = {
			0x01, 0x03, 0x5B, 0x1E, 0x0F, 0x1E, 0x5B, 0x07, 0x08, 0x70, 0x77, 0x71, 0x78};
	const u8 ser_init_buffer[VIZIONPANEL_SER_INIT_SIZE] = {
			0x0F, 0x9A, 0x20, 0x02, 0x09, 0x01, 0x21, 0x54, 0x54, 0x40, 0x40, 0x70, 0x70};

	uint des_init_offset[VIZIONPANEL_DES_INIT_SIZE] = {
			0x01, 0x34, 0x08, 0x10, 0x1F, 0x09, 0x11, 0x0A, 0x12, 0x26, 0x27};
	const u8 des_init_buffer[VIZIONPANEL_DES_INIT_SIZE] = {
			0x0f, 0x01, 0x54, 0x54, 0x09, 0x40, 0x40, 0x70, 0x70, 0x19, 0x19};

	udev = _check_i2c_dev(vizionpanel_i2c_bus, VIZIONPANEL_SER_ADDR);
	if (udev) {
		// continue write for ser
		for (i = 0 ; i < VIZIONPANEL_SER_INIT_SIZE ; i++) {
			dm_i2c_write(udev, ser_init_offset[i], &ser_init_buffer[i], 1);
			mdelay(50);
		}
	} else {
		tn_debug("%s: Can't find vizionpanel ser device\n", __func__);
		return -1;
	}

	udev = _check_i2c_dev(vizionpanel_i2c_bus, VIZIONPANEL_DES_ADDR);
	if (udev) {
		// continue write for des
		for (i = 0 ; i < VIZIONPANEL_DES_INIT_SIZE ; i++) {
			dm_i2c_write(udev, des_init_offset[i], &des_init_buffer[i], 1);
			mdelay(50);
		}
	} else {
		tn_debug("%s: Can't find vizionpanel des device\n", __func__);
		return -1;
	}

	tn_debug("%s: vizionpanel init success\n", __func__);
	mdelay(100);
	return 0;
}

#ifdef CONFIG_DM_I2C
/**
 * state list of 'vizionpanel_inited_dm':
 * -1 -> not init
 *  0 -> init failed
 *  1 -> init success
 */
int vizionpanel_inited_dm = -1;
#endif

#define VIZIONPANEL_INIT_RETRY 3
/**
 * { bus, addr, UNUSED, resolution, ov_name, detect_vizionpanel_i2c }
 * Please put this detection after all of the 'detect_exc3000_i2c',
 * prevent from the both touches are on the same bus.
 * And reset DSI before all detecion.
 * Do vizionpanel init and retry, and use 'detect_exc3000_i2c' to detect after that.
 */
#define EXC3000_addr 0x2a
#define EDT_FT5X06_addr 0x38
int detect_vizionpanel_i2c(struct tn_display const *dev)
{
#if CONFIG_IS_ENABLED(DM_I2C)
	int i;
	if (vizionpanel_inited_dm == -1) {
		vizionpanel_inited_dm = 0;
		for (i = 0 ; i < VIZIONPANEL_INIT_RETRY ; i++) {
			if (!vizionpanel_init(dev->bus)) {
				vizionpanel_inited_dm = 1;
				break;
			}
			tn_debug("%s: init failed retry %d times\n", __func__, i + 1);
		}
	}

	if (vizionpanel_inited_dm == 0) {
		tn_debug("%s: vizionpanel is not up\n", __func__);
		return 0;
	}

	if ( dev->addr == EXC3000_addr )
		return detect_exc3000_i2c(dev);
	else if ( dev->addr == EDT_FT5X06_addr )
		return detect_i2c(dev);
#endif
	_add_dtoverlay("usxgmii-net10g");
	return 0;
}

#ifdef CONFIG_DM_USB
int usb_inited_dm = -1;
#endif

/* { UNUSED, UNUSED, idVendor, resolution, ov_name, detect_usb } */
__weak int detect_exc3000_usb(struct tn_display const *dev)
{
#ifdef CONFIG_DM_USB
	struct udevice *hub, *child;
	struct uclass *uc_hub;
	struct usb_device *udev;
	int ret, id_num;
	char resolution[4]= "000";

	tn_debug("Detect func: %s, for overlay: %s\n", __func__, dev->ov_name);
	if (usb_inited_dm != 1) {
		usb_init();
		usb_inited_dm = 1;
	}

	id_num = dev->id;
	for (int i = 2 ; i >= 0 ; i-- ) {
		resolution[i] = 0x30 + (id_num % 10);
		id_num /= 10;
	}
	tn_debug("resolution=%s\n", resolution);

	ret = uclass_get(UCLASS_USB_HUB, &uc_hub);
	if (ret) {
		tn_debug("%s: no available hub !!\n", __func__);
		return 0;
	}

	uclass_foreach_dev(hub, uc_hub) {
		if (!device_active(hub))
			continue;
		udev = dev_get_parent_priv(hub);

		for (device_find_first_child(hub, &child);
				child;
				device_find_next_child(&child))
		{
			if (!device_active(hub))
				continue;

			udev = dev_get_parent_priv(child);
			tn_debug("udev->prod=%s\n", udev->prod);
			if (strstr(udev->prod, resolution) != NULL)
				return 1;
		}
	}
#endif /* !define(CONFIG_DM_USB) */
	return 0;
}

__weak int detect_display_panel(void)
{
	int i=0;

	tn_debug("%s: Running %s\n", __FILE__, __func__);
	for (i = 0; i < tn_display_count; i++) {
		struct tn_display const *dev = &displays[i];
		if (dev->detect && dev->detect(dev)) {
			_add_dtoverlay(dev->ov_name);
			tn_debug("Detect panel - %s !!!\r\n", dev->ov_name);
			break;
		}
	}

	return 0;
}

#define PCA9554_OUTPUT_REG		0x01
#define PCA9554_CONFIG_REG		0x03
#define VLS_STANDBY_GPIO		BIT(2)
#define VLS_RESET_GPIO			BIT(4)

static int _prepare_camera_io_expander(u8 bus_index, u8 i2c_addr)
{
	struct udevice *udev;
	int output;
	int config;
	int ret;

	tn_debug("Prepare camera IO expander: i2c#%d 0x%02x\n",
		 bus_index, i2c_addr);

	udev = _check_i2c_dev(bus_index, i2c_addr);
	if (udev == NULL) {
		tn_debug("Camera IO expander 0x%02x not found on i2c#%d\n",
			 i2c_addr, bus_index);
		return -1;
	}

	i2c_set_chip_offset_len(udev, 1);

	output = dm_i2c_reg_read(udev, PCA9554_OUTPUT_REG);
	if (output < 0) {
		printf("%s: read PCA9554 output failed: %d\n",
		       __func__, output);
		return output;
	}

	output &= ~(VLS_STANDBY_GPIO | VLS_RESET_GPIO);
	ret = dm_i2c_reg_write(udev, PCA9554_OUTPUT_REG, output);
	if (ret) {
		printf("%s: write PCA9554 output failed: %d\n",
		       __func__, ret);
		return ret;
	}

	config = dm_i2c_reg_read(udev, PCA9554_CONFIG_REG);
	if (config < 0) {
		printf("%s: read PCA9554 config failed: %d\n",
		       __func__, config);
		return config;
	}

	config &= ~(VLS_STANDBY_GPIO | VLS_RESET_GPIO);
	ret = dm_i2c_reg_write(udev, PCA9554_CONFIG_REG, config);
	if (ret) {
		printf("%s: write PCA9554 config failed: %d\n",
		       __func__, ret);
		return ret;
	}

	/* Hold reset low briefly, then release reset and leave standby low. */
	mdelay(50);

	output |= VLS_RESET_GPIO;
	output &= ~VLS_STANDBY_GPIO;
	ret = dm_i2c_reg_write(udev, PCA9554_OUTPUT_REG, output);
	if (ret) {
		printf("%s: release camera reset failed: %d\n",
		       __func__, ret);
		return ret;
	}

	mdelay(100);

	return 0;
}

#define MAX96724_I2C_ADDR		0x2e
#define MAX96717_I2C_ADDR		0x40
#define MAX96717_GPIO_A(x)		(0x2be + (x) * 0x3)
#define MAX96717_GPIO_A_OUT_DIS		BIT(0)
#define MAX96717_GPIO_A_TX_EN		BIT(1)
#define MAX96717_GPIO_A_RX_EN		BIT(2)
#define MAX96717_GPIO_A_OUT		BIT(4)
#define VLM_STANDBY_MFP			3
#define VLM_RESET_MFP			4
#define TEVS_BOOT_TIME_MS		250

static int _max96717_gpio_set(struct udevice *udev, int mfp, int value)
{
	int reg;

	reg = dm_i2c_reg_read(udev, MAX96717_GPIO_A(mfp));
	if (reg < 0) {
		printf("%s: read MAX96717 MFP%d failed: %d\n",
		       __func__, mfp, reg);
		return reg;
	}

	reg &= ~(MAX96717_GPIO_A_OUT_DIS | MAX96717_GPIO_A_TX_EN |
		 MAX96717_GPIO_A_RX_EN | MAX96717_GPIO_A_OUT);
	if (value)
		reg |= MAX96717_GPIO_A_OUT;

	return dm_i2c_reg_write(udev, MAX96717_GPIO_A(mfp), reg);
}

#define MAX96717_DEV_ID			0x0d
#define MAX96717_DEV_ID_VAL		0xbf
#define MAX96717_CTRL0			0x10
#define MAX96717_CTRL0_RESET_ALL	BIT(7)
#define MAX96717_ALIAS_ADDR_FIRST	0x41
#define MAX96717_ALIAS_ADDR_LAST	0x44
#define MAX96717_RESET_RETRY		10

/*
 * Linux moves the serializer to an address from the deserializer's alias
 * pool and it keeps that address across a warm reboot. Find it there and
 * reset it back to its power-up address.
 */
static struct udevice *_reset_moved_serializer(u8 bus_index, u8 i2c_addr)
{
	struct udevice *udev;
	int addr, reg, i;

	for (addr = MAX96717_ALIAS_ADDR_FIRST;
	     addr <= MAX96717_ALIAS_ADDR_LAST; addr++) {
		udev = _check_i2c_dev(bus_index, addr);
		if (udev == NULL)
			continue;

		i2c_set_chip_offset_len(udev, 2);
		if (dm_i2c_reg_read(udev, MAX96717_DEV_ID) != MAX96717_DEV_ID_VAL)
			continue;

		reg = dm_i2c_reg_read(udev, MAX96717_CTRL0);
		if (reg < 0)
			continue;

		printf("%s: reset camera serializer at 0x%02x on i2c#%d\n",
		       __FILE__, addr, bus_index);
		/* The chip resets during this write, so a NAK is expected. */
		dm_i2c_reg_write(udev, MAX96717_CTRL0,
				 reg | MAX96717_CTRL0_RESET_ALL);

		for (i = 0; i < MAX96717_RESET_RETRY; i++) {
			udev = _check_i2c_dev(bus_index, i2c_addr);
			if (udev != NULL)
				return udev;
		}

		return NULL;
	}

	return NULL;
}

static int _prepare_camera_serializer(u8 bus_index, u8 i2c_addr)
{
	struct udevice *udev;
	int ret;

	tn_debug("Prepare camera serializer: i2c#%d 0x%02x\n",
		 bus_index, i2c_addr);

	udev = _check_i2c_dev(bus_index, i2c_addr);
	if (udev == NULL)
		udev = _reset_moved_serializer(bus_index, i2c_addr);
	if (udev == NULL) {
		tn_debug("Camera serializer 0x%02x not found on i2c#%d\n",
			 i2c_addr, bus_index);
		return -ENODEV;
	}

	i2c_set_chip_offset_len(udev, 2);

	ret = _max96717_gpio_set(udev, VLM_STANDBY_MFP, 0);
	if (!ret)
		ret = _max96717_gpio_set(udev, VLM_RESET_MFP, 0);
	if (ret)
		return ret;

	/* Hold reset low briefly, then release reset and wait for boot. */
	mdelay(50);

	ret = _max96717_gpio_set(udev, VLM_RESET_MFP, 1);
	if (ret) {
		printf("%s: release camera reset failed: %d\n",
		       __func__, ret);
		return ret;
	}

	mdelay(TEVS_BOOT_TIME_MS);

	return 0;
}

#define MAX96717_I2C_SRC_A		0x42
#define MAX96717_I2C_DST_A		0x43
#define VLS_EXPANDER_ALIAS_ADDR		0x5f

/*
 * There is an expander at 0x25 on the baseboard which would conflict with the one on FAKRA.
 * Configure the serializer to listen to alias address 0x5f and route it to the expander at 0x25.
 */
static struct udevice* _map_cam_expander(int bus_idx, uint *addr)
{
	struct udevice* ser;

	if (!IS_ENABLED(CONFIG_TARGET_EDM_IMX95) || *addr != 0x25)
		return NULL;

	ser = _check_i2c_dev(bus_idx, MAX96717_I2C_ADDR);
	if (ser == NULL)
		ser = _reset_moved_serializer(bus_idx, MAX96717_I2C_ADDR);
	if (ser == NULL)
		return NULL;

	i2c_set_chip_offset_len(ser, 2);
	dm_i2c_reg_write(ser, MAX96717_I2C_SRC_A, VLS_EXPANDER_ALIAS_ADDR << 1);
	dm_i2c_reg_write(ser, MAX96717_I2C_DST_A, *addr << 1);
	*addr = VLS_EXPANDER_ALIAS_ADDR;

	return ser;
}

static void _unmap_cam_expander(struct udevice *ser)
{
	if (ser == NULL)
		return;

	dm_i2c_reg_write(ser, MAX96717_I2C_SRC_A, 0);
	dm_i2c_reg_write(ser, MAX96717_I2C_DST_A, 0);
}

static struct udevice* _check_cam_dev(int bus_idx, uint addr)
{
	struct udevice* ser, *udev;

	ser = _map_cam_expander(bus_idx, &addr);
	if (IS_ENABLED(CONFIG_TARGET_EDM_IMX95) && addr == 0x25)
		return NULL;
	udev = _check_i2c_dev(bus_idx, addr);
	_unmap_cam_expander(ser);

	return udev;
}

static int _detect_camera(const tn_camera_chk_t *list, size_t count) {
	int i = 0, ret = -1;
	char *cam_autodetect = env_get("cameraautodetect");

	tn_debug("%s: Running %s\n", __FILE__, __func__);
	// Default: Do not auto detection
	if ((cam_autodetect == NULL) || (strcmp(cam_autodetect, "yes") != 0)) {
		tn_debug("Camera auto detection is disabled\n");
		return(0);
	}

	if ((list == NULL) || (count <= 0)) {
		tn_debug("%s - Invalid camera list\n", __func__);
		return(-1);
	}

	for (i = 0; i < count; ++i) {
		int j = 0, mode_id = -1;
		int excluded = 0;
		struct udevice *udev = NULL;

		tn_debug("Check %s - i2c#%d 0x%02x\n", list[i].ov_name, list[i].i2c_bus_index, list[i].i2c_addr);

		/*
		 * GMSL camera overlays need the deserializer. Other devices
		 * can answer at the camera's expander or serializer address
		 * without it: the EDM-i.MX95 baseboard has an expander at
		 * 0x25, and AXON-WIZARD has a power monitor at 0x40 on CSI1.
		 */
		if (strstr(list[i].ov_name, "-gm2-") &&
		    !_check_i2c_dev(list[i].i2c_bus_index,
				    MAX96724_I2C_ADDR)) {
			_remove_dtoverlay(list[i].ov_name);
			continue;
		}

		if (list[i].io_expander_addr == MAX96717_I2C_ADDR) {
			/*
			 * Don't touch the serializer GPIOs on boards whose
			 * camera is controlled through an IO expander.
			 */
			if ((list[i].exclude_i2c_addr > 0) &&
			    (_check_cam_dev(list[i].i2c_bus_index,
					    list[i].exclude_i2c_addr) != NULL)) {
				tn_debug("Exclusive address 0x%02x detected, skip %s\n",
					 list[i].exclude_i2c_addr,
					 list[i].ov_name);
				_remove_dtoverlay(list[i].ov_name);
				continue;
			}

			if (_prepare_camera_serializer(list[i].i2c_bus_index,
						       list[i].io_expander_addr)) {
				_remove_dtoverlay(list[i].ov_name);
				continue;
			}
		}
		else if ((list[i].io_expander_addr > 0) &&
		    (_check_cam_dev(list[i].i2c_bus_index,
				    list[i].io_expander_addr) == NULL)) {
			tn_debug("Required IO expander 0x%02x not found, skip %s\n",
				 list[i].io_expander_addr,
				 list[i].ov_name);
			_remove_dtoverlay(list[i].ov_name);
			continue;
		}
		else if ((list[i].io_expander_addr > 0) &&
		    (_check_cam_dev(list[i].i2c_bus_index,
				    list[i].io_expander_addr) != NULL)) {
			uint addr = list[i].io_expander_addr;
			struct udevice *ser;

			ser = _map_cam_expander(list[i].i2c_bus_index, &addr);
			ret = _prepare_camera_io_expander(
				list[i].i2c_bus_index, addr);
			_unmap_cam_expander(ser);
			if (ret)
				tn_debug("Skip IO expander 0x%02x on i2c#%d: %d\n",
					list[i].io_expander_addr,
					list[i].i2c_bus_index, ret);
		}

		udev = _check_i2c_dev(list[i].i2c_bus_index, list[i].i2c_addr);
		if (udev == NULL) {
			_remove_dtoverlay(list[i].ov_name);
			continue;
		}

		if (list[i].camera_mode_reg != 0) {
			i2c_set_chip_offset_len(udev, 2);
			mode_id = dm_i2c_reg_read(udev, list[i].camera_mode_reg);
			tn_debug("Read camera mode id: 0x%02x\n", mode_id);
			if (mode_id != list[i].mode_id) {
				_remove_dtoverlay(list[i].ov_name);
				tn_debug("Camera mode id mismatch, skip %s\n", list[i].ov_name);
				continue;
			}
		}

		/* Check the exclusive address belonging to this camera rule. */
		if ((list[i].exclude_i2c_addr > 0) &&
			(list[i].exclude_i2c_addr != list[i].i2c_addr) &&
			(_check_cam_dev(list[i].i2c_bus_index,
				list[i].exclude_i2c_addr) != NULL)) {
			tn_debug("Exclusive address 0x%02x detected, skip %s\n",
				list[i].exclude_i2c_addr, list[i].ov_name);
			_remove_dtoverlay(list[i].ov_name);
			continue;
		}

		/* Check global bus-wide exclusive addresses. */
		for (j = 0; j < tn_cam_exclusive_i2c_addr_cnt; ++j) {
			if ((tn_cam_exclusive_i2c_addr[j] > 0) &&
				(tn_cam_exclusive_i2c_addr[j] != list[i].i2c_addr) &&
				(_check_i2c_dev(list[i].i2c_bus_index, tn_cam_exclusive_i2c_addr[j])) != NULL) {
				tn_debug("Exclusive address 0x%02x detected, skip %s\n",
					tn_cam_exclusive_i2c_addr[j],
					list[i].ov_name);
				excluded = 1;
				break;
			}
		}

		if (excluded) {
			_remove_dtoverlay(list[i].ov_name);
			continue;
		}

		_add_camera_dtoverlay(list[i].ov_name);

		ret = 0;
	}

	return(ret);
}

__weak size_t tn_camera_chk_cnt = 0;

// Camera sensor exclusive I2C address
// Since some media devices will be recognized as other media devices,
// adding the i2c address of these special devices to tn_cam_exclusive_i2c_addr
// can avoid this.
//   0x30: VizionLink
//   0x3f: ADV7533/ADV7535
__weak uint8_t tn_cam_exclusive_i2c_addr[] = { 0x30, 0x3f };
__weak size_t tn_cam_exclusive_i2c_addr_cnt = ARRAY_SIZE(tn_cam_exclusive_i2c_addr);

__weak int detect_camera(void) {
	return(_detect_camera(tn_camera_chk, tn_camera_chk_cnt));
}


// FIXME: Obsolete
//   For compatible old codes, I convert tevi_camera to tn_camera_chk
//   Please remove this after update all old codes
__weak const struct camera_cfg tevi_camera[] = {};
__weak size_t tevi_camera_cnt = 0;

__weak int detect_tevi_camera(void) {
	int i = 0, ret = -1;
	tn_camera_chk_t *tevi_cam = NULL;

	if (tevi_camera_cnt <= 0) {
		return(-1);
	}

	tevi_cam = kzalloc(sizeof(tn_camera_chk_t) * tevi_camera_cnt, GFP_KERNEL);
	if (tevi_cam == NULL) {
		goto _exit;
	}

	for (i = 0; i < tevi_camera_cnt; i++) {
		tevi_cam[i].i2c_bus_index = tevi_camera[i].i2c_bus_index;
		tevi_cam[i].i2c_addr = tevi_camera[i].eeprom_i2c_addr;
		tevi_cam[i].ov_name = "tevi-ov5640";
	}

	ret = _detect_camera((const tn_camera_chk_t *)tevi_cam, tevi_camera_cnt);

	free(tevi_cam);

_exit:
	return(ret);
}

__weak const tn_m2_mdio_device_check_t tn_m2_mdio_device_chk[] = {};
__weak size_t tn_m2_mdio_device_cnt = 0;

static int detect_device_mdio_bus(const tn_m2_mdio_device_check_t* dev) {
	struct mii_dev *bus;

	dm_mdio_probe_devices();
    bus = miiphy_get_dev_by_name(dev->bus_name);
    if (!bus) {
        printf("mdio bus not found: %s\n", dev->bus_name);
        return -1;
    }

    printf("%s %s...\n",  __func__, dev->bus_name);
	int ret = bus->read(bus, dev->addr, MDIO_DEVAD_NONE, MII_PHYSID1);
	if(ret == 0xffff || ret < 0) {
		return -1;
	}

	u16 phy_id_high = (u16)ret;
	u16 phy_id_low = (u16)bus->read(bus, dev->addr, MDIO_DEVAD_NONE, MII_PHYSID2);
	if ((phy_id_high == dev->phy_id_high) && (phy_id_low == dev->phy_id_low)) {
		printf("Match PHY at addr 0x%02X, ID: 0x%04X%04X\n",
                    dev->addr, phy_id_high, phy_id_low);
		return 1;
	}
	return -1;
}

int detect_m2_mdio_device(void) {
	printf("detect_m2_mdio_device, count:%ld\n", tn_m2_mdio_device_cnt);
	for (int i = 0; i < tn_m2_mdio_device_cnt; i++) {
		const tn_m2_mdio_device_check_t* dev = &tn_m2_mdio_device_chk[i];

		int ret = detect_device_mdio_bus(dev);
		if (ret == 1) {
			_add_dtoverlay(dev->ov_name);
		}

	}
	return 0;
};
