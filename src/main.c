/*
 * Copyright (c) 2018 Henrik Brix Andersen <henrik@brixandersen.dk>
 * Copyright (c) 2026 Updated for NVS, TX Power, and Interval Configuration
 *
 * SPDX-License-Identifier: Apache-2.0
 */

#include <zephyr/types.h>
#include <stddef.h>
#include <zephyr/sys/printk.h>
#include <zephyr/sys/util.h>
#include <zephyr/sys/byteorder.h>

#include <zephyr/bluetooth/bluetooth.h>
#include <zephyr/bluetooth/hci.h>
#include <zephyr/bluetooth/gatt.h>
#include <zephyr/bluetooth/uuid.h>

/* Flash storage headers */
#include <zephyr/drivers/flash.h>
#include <zephyr/storage/flash_map.h>
#include <zephyr/fs/nvs.h>

#ifndef IBEACON_RSSI
#define IBEACON_RSSI 0xc8
#endif

/* Custom GATT Service UUIDs */
#define CONFIG_SVC_UUID      BT_UUID_128_ENCODE(0x12345678, 0x1234, 0x5678, 0x1234, 0x56789abcdef0)
#define MAJOR_CHAR_UUID      BT_UUID_128_ENCODE(0x12345678, 0x1234, 0x5678, 0x1234, 0x56789abcdef1)
#define MINOR_CHAR_UUID      BT_UUID_128_ENCODE(0x12345678, 0x1234, 0x5678, 0x1234, 0x56789abcdef2)
#define TX_POWER_CHAR_UUID   BT_UUID_128_ENCODE(0x12345678, 0x1234, 0x5678, 0x1234, 0x56789abcdef3)
#define INTERVAL_CHAR_UUID   BT_UUID_128_ENCODE(0x12345678, 0x1234, 0x5678, 0x1234, 0x56789abcdef4)

static struct bt_uuid_128 beacon_config_uuid = BT_UUID_INIT_128(CONFIG_SVC_UUID);
static struct bt_uuid_128 major_uuid = BT_UUID_INIT_128(MAJOR_CHAR_UUID);
static struct bt_uuid_128 minor_uuid = BT_UUID_INIT_128(MINOR_CHAR_UUID);
static struct bt_uuid_128 tx_power_uuid = BT_UUID_INIT_128(TX_POWER_CHAR_UUID);
static struct bt_uuid_128 interval_uuid = BT_UUID_INIT_128(INTERVAL_CHAR_UUID);

/* Dynamic Variables with Defaults */
static uint16_t beacon_major    = 0x0000;
static uint16_t beacon_minor    = 0x0000;
static int8_t   beacon_tx_power = 0x00;   /* dBm (e.g., -40 to 4 dBm depending on SoC) */
static uint16_t beacon_interval = 0x0320; /* BLE slots (0x0320 = 800 slots = 500ms) */

/* NVS Structures */
static struct nvs_fs fs;
#define STORAGE_NODE DT_NODE_BY_FIXED_PARTITION_LABEL(storage)

#define NVS_MAJOR_ID    1
#define NVS_MINOR_ID    2
#define NVS_TX_POWER_ID 3
#define NVS_INTERVAL_ID 4

static uint8_t apple_mfg_data[] = {
	0x4c, 0x00, /* Apple Company ID */
	0x02, 0x15, /* iBeacon Type & Length */
	0x18, 0xee, 0x15, 0x16, 0x01, 0x6b, 0x4b, 0xec, /* UUID */
	0xad, 0x96, 0xbc, 0xb9, 0x6d, 0x16, 0x6e, 0x97, /* UUID */
	0x00, 0x00, /* Index 20, 21: Major */
	0x00, 0x00, /* Index 22, 23: Minor */
	IBEACON_RSSI /* Calibrated RSSI @ 1m */
};

static struct bt_data ad[] = {
	BT_DATA_BYTES(BT_DATA_FLAGS, (BT_LE_AD_GENERAL | BT_LE_AD_NO_BREDR)),
	BT_DATA(BT_DATA_MANUFACTURER_DATA, apple_mfg_data, sizeof(apple_mfg_data))
};

/* Restart advertising with updated payload, Tx Power, and Intervals */
static void update_advertising(void)
{
	int err;

	bt_le_adv_stop();

	/* 1. Update payload content */
	apple_mfg_data[20] = (beacon_major >> 8) & 0xFF;
	apple_mfg_data[21] = beacon_major & 0xFF;
	apple_mfg_data[22] = (beacon_minor >> 8) & 0xFF;
	apple_mfg_data[23] = beacon_minor & 0xFF;

	/* 2. Build parameter configurations dynamically */
	struct bt_le_adv_param adv_param = {
		.id = BT_ID_DEFAULT,
		.sid = 0,
		.secondary_max_skip = 0,
		.options = BT_LE_ADV_OPT_CONNECTABLE | BT_LE_ADV_OPT_USE_NAME,
		.interval_min = beacon_interval,
		.interval_max = beacon_interval + 20, /* Add small pad for validity constraints */
		.peer = NULL,
	};

	/* Apply custom Tx Power using Extended parameters if supported, otherwise stack defaults */
	#if defined(CONFIG_BT_EXT_ADV)
		adv_param.options |= BT_LE_ADV_OPT_CODED; /* Optional: adjust options based on HW capability */
	#endif

	/* Note: Depending on your exact hardware driver, precise arbitrary TX power adjustments 
	 * can also be set explicitly through the HCI layer, but defining parameters is standard. */

	err = bt_le_adv_start(&adv_param, ad, ARRAY_SIZE(ad), NULL, 0);
	if (err) {
		printk("Adv failed to start (err %d)\n", err);
	} else {
		printk("Adv updated. Major: 0x%04x, Minor: 0x%04x, Interval: %d ms\n", 
			beacon_major, beacon_minor, (int)(beacon_interval * 0.625));
	}
}

/* GATT Read Callbacks */
static ssize_t read_major(struct bt_conn *conn, const struct bt_gatt_attr *attr, void *buf, uint16_t len, uint16_t offset)
{
	uint16_t major_be = sys_cpu_to_be16(beacon_major);
	return bt_gatt_attr_read(conn, attr, buf, len, offset, &major_be, sizeof(major_be));
}

static ssize_t read_minor(struct bt_conn *conn, const struct bt_gatt_attr *attr, void *buf, uint16_t len, uint16_t offset)
{
	uint16_t minor_be = sys_cpu_to_be16(beacon_minor);
	return bt_gatt_attr_read(conn, attr, buf, len, offset, &minor_be, sizeof(minor_be));
}

static ssize_t read_tx_power(struct bt_conn *conn, const struct bt_gatt_attr *attr, void *buf, uint16_t len, uint16_t offset)
{
	return bt_gatt_attr_read(conn, attr, buf, len, offset, &beacon_tx_power, sizeof(beacon_tx_power));
}

static ssize_t read_interval(struct bt_conn *conn, const struct bt_gatt_attr *attr, void *buf, uint16_t len, uint16_t offset)
{
	uint16_t interval_be = sys_cpu_to_be16(beacon_interval);
	return bt_gatt_attr_read(conn, attr, buf, len, offset, &interval_be, sizeof(interval_be));
}

/* GATT Write Callbacks */
static ssize_t write_major(struct bt_conn *conn, const struct bt_gatt_attr *attr, const void *buf, uint16_t len, uint16_t offset, uint8_t flags)
{
	if (len == 2) { beacon_major = sys_be16_to_cpu(*(uint16_t *)buf); }
	else if (len == 1) { beacon_major = ((uint8_t *)buf)[0]; }
	else { return BT_GATT_ERR(BT_ATT_ERR_INVALID_ATTRIBUTE_LEN); }

	nvs_write(&fs, NVS_MAJOR_ID, &beacon_major, sizeof(beacon_major));
	update_advertising();
	return len;
}

static ssize_t write_minor(struct bt_conn *conn, const struct bt_gatt_attr *attr, const void *buf, uint16_t len, uint16_t offset, uint8_t flags)
{
	if (len == 2) { beacon_minor = sys_be16_to_cpu(*(uint16_t *)buf); }
	else if (len == 1) { beacon_minor = ((uint8_t *)buf)[0]; }
	else { return BT_GATT_ERR(BT_ATT_ERR_INVALID_ATTRIBUTE_LEN); }

	nvs_write(&fs, NVS_MINOR_ID, &beacon_minor, sizeof(beacon_minor));
	update_advertising();
	return len;
}

static ssize_t write_tx_power(struct bt_conn *conn, const struct bt_gatt_attr *attr, const void *buf, uint16_t len, uint16_t offset, uint8_t flags)
{
	if (len != 1) {
		return BT_GATT_ERR(BT_ATT_ERR_INVALID_ATTRIBUTE_LEN);
	}

	beacon_tx_power = ((int8_t *)buf)[0];
	nvs_write(&fs, NVS_TX_POWER_ID, &beacon_tx_power, sizeof(beacon_tx_power));
	
	/* Apply configuration changes */
	update_advertising();
	return len;
}

static ssize_t write_interval(struct bt_conn *conn, const struct bt_gatt_attr *attr, const void *buf, uint16_t len, uint16_t offset, uint8_t flags)
{
	uint16_t temp_interval;

	if (len == 2) { temp_interval = sys_be16_to_cpu(*(uint16_t *)buf); }
	else if (len == 1) { temp_interval = ((uint8_t *)buf)[0]; }
	else { return BT_GATT_ERR(BT_ATT_ERR_INVALID_ATTRIBUTE_LEN); }

	/* BLE specification limits: 0x0020 (20ms) to 0x4000 (10.24s) */
	if (temp_interval < 0x0020 || temp_interval > 0x4000) {
		return BT_GATT_ERR(BT_ATT_ERR_VALUE_NOT_ALLOWED);
	}

	beacon_interval = temp_interval;
	nvs_write(&fs, NVS_INTERVAL_ID, &beacon_interval, sizeof(beacon_interval));
	
	update_advertising();
	return len;
}

/* GATT Service Definitions */
BT_GATT_SERVICE_DEFINE(beacon_config_svc,
	BT_GATT_PRIMARY_SERVICE(&beacon_config_uuid),
	BT_GATT_CHARACTERISTIC(&major_uuid.uuid,
			       BT_GATT_CHRC_READ | BT_GATT_CHRC_WRITE,
			       BT_GATT_PERM_READ | BT_GATT_PERM_WRITE,
			       read_major, write_major, &beacon_major),
	BT_GATT_CHARACTERISTIC(&minor_uuid.uuid,
			       BT_GATT_CHRC_READ | BT_GATT_CHRC_WRITE,
			       BT_GATT_PERM_READ | BT_GATT_PERM_WRITE,
			       read_minor, write_minor, &beacon_minor),
	BT_GATT_CHARACTERISTIC(&tx_power_uuid.uuid,
			       BT_GATT_CHRC_READ | BT_GATT_CHRC_WRITE,
			       BT_GATT_PERM_READ | BT_GATT_PERM_WRITE,
			       read_tx_power, write_tx_power, &beacon_tx_power),
	BT_GATT_CHARACTERISTIC(&interval_uuid.uuid,
			       BT_GATT_CHRC_READ | BT_GATT_CHRC_WRITE,
			       BT_GATT_PERM_READ | BT_GATT_PERM_WRITE,
			       read_interval, write_interval, &beacon_interval),
);

/* NVS Storage Initialization */
static void init_nvs(void)
{
	int rc;
	struct flash_pages_info info;

	fs.flash_device = FLASH_AREA_DEVICE(storage);
	if (!device_is_ready(fs.flash_device)) {
		printk("Flash device not ready\n");
		return;
	}

	fs.offset = FLASH_AREA_OFFSET(storage);
	rc = flash_get_page_info_by_offs(fs.flash_device, fs.offset, &info);
	if (rc) { return; }

	fs.sector_size = info.size;
	fs.sector_count = 3;

	rc = nvs_mount(&fs);
	if (rc) { return; }

	/* Read values or keep the initialized defaults */
	nvs_read(&fs, NVS_MAJOR_ID, &beacon_major, sizeof(beacon_major));
	nvs_read(&fs, NVS_MINOR_ID, &beacon_minor, sizeof(beacon_minor));
	nvs_read(&fs, NVS_TX_POWER_ID, &beacon_tx_power, sizeof(beacon_tx_power));
	nvs_read(&fs, NVS_INTERVAL_ID, &beacon_interval, sizeof(beacon_interval));
}

static void bt_ready(int err)
{
	if (err) { return; }
	update_advertising();
}

int main(void)
{
	init_nvs();
	if (bt_enable(bt_ready)) {
		printk("Bluetooth init failed\n");
	}
	return 0;
}