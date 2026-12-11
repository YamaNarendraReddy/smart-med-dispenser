/*
 * SPDX-License-Identifier: Apache-2.0
 * MFRC522 SPI RFID Reader Driver + Authorized UID Allowlist
 */

#include <string.h>
#include <zephyr/kernel.h>
#include <zephyr/drivers/gpio.h>
#include <zephyr/drivers/spi.h>
#include <zephyr/logging/log.h>

#include "med_auth.h"

LOG_MODULE_REGISTER(auth_rfid, LOG_LEVEL_INF);

/* MFRC522 Registers & Commands */
#define MFRC522_REG_COMMAND     0x01
#define MFRC522_REG_COM_IRQ     0x04
#define MFRC522_REG_FIFO_DATA   0x09
#define MFRC522_REG_FIFO_LEVEL  0x0A
#define MFRC522_REG_BIT_FRAMING 0x0D
#define MFRC522_REG_MODE        0x11
#define MFRC522_REG_TX_CONTROL  0x14
#define MFRC522_REG_TX_ASK      0x15
#define MFRC522_REG_T_MODE      0x2A
#define MFRC522_REG_T_PRESCALER 0x2B
#define MFRC522_REG_T_RELOAD_H  0x2C
#define MFRC522_REG_T_RELOAD_L  0x2D
#define MFRC522_REG_VERSION     0x37

#define PCD_IDLE       0x00
#define PCD_TRANSCEIVE 0x0C
#define PCD_SOFT_RESET 0x0F
#define PICC_REQA      0x26
#define PICC_ANTICOLL  0x93

/* Default authorized caregiver/elder RFID UIDs (4-byte MIFARE Classic) */
static const uint8_t authorized_uids[][4] = {
	{ 0xDE, 0xAD, 0xBE, 0xEF },
	{ 0xA1, 0xB2, 0xC3, 0xD4 },
};

static bool is_uid_authorized(const uint8_t *uid, uint8_t len)
{
	if (len != 4) {
		return false;
	}
	for (size_t i = 0; i < ARRAY_SIZE(authorized_uids); i++) {
		if (memcmp(uid, authorized_uids[i], 4) == 0) {
			return true;
		}
	}
	return false;
}

#if !IS_ENABLED(CONFIG_MED_SIM_MOCK_PERIPHERALS) && DT_NODE_EXISTS(DT_NODELABEL(mfrc522))
static const struct spi_dt_spec rfid_spi = SPI_DT_SPEC_GET(
	DT_NODELABEL(mfrc522), SPI_WORD_SET(8) | SPI_TRANSFER_MSB);
static const struct gpio_dt_spec rfid_rst_gpio =
	GPIO_DT_SPEC_GET(DT_PATH(zephyr_user), rfid_rst_gpios);

static int mfrc522_write_reg(uint8_t reg, uint8_t val)
{
	uint8_t tx[2] = { (uint8_t)((reg << 1) & 0x7E), val };
	const struct spi_buf buf = { .buf = tx, .len = sizeof(tx) };
	const struct spi_buf_set set = { .buffers = &buf, .count = 1 };

	return spi_write_dt(&rfid_spi, &set);
}

static int mfrc522_read_reg(uint8_t reg, uint8_t *val)
{
	uint8_t tx[2] = { (uint8_t)(((reg << 1) & 0x7E) | 0x80), 0x00 };
	uint8_t rx[2] = { 0 };
	const struct spi_buf tx_buf = { .buf = tx, .len = sizeof(tx) };
	const struct spi_buf rx_buf = { .buf = rx, .len = sizeof(rx) };
	const struct spi_buf_set tx_set = { .buffers = &tx_buf, .count = 1 };
	const struct spi_buf_set rx_set = { .buffers = &rx_buf, .count = 1 };
	int rc = spi_transceive_dt(&rfid_spi, &tx_set, &rx_set);

	if (rc == 0) {
		*val = rx[1];
	}
	return rc;
}

static void mfrc522_hw_init(void)
{
	uint8_t ver = 0;

	gpio_pin_set_dt(&rfid_rst_gpio, 0);
	k_msleep(10);
	gpio_pin_set_dt(&rfid_rst_gpio, 1);
	k_msleep(50);

	mfrc522_write_reg(MFRC522_REG_COMMAND, PCD_SOFT_RESET);
	k_msleep(50);
	mfrc522_write_reg(MFRC522_REG_T_MODE, 0x8D);
	mfrc522_write_reg(MFRC522_REG_T_PRESCALER, 0x3E);
	mfrc522_write_reg(MFRC522_REG_T_RELOAD_L, 30);
	mfrc522_write_reg(MFRC522_REG_T_RELOAD_H, 0);
	mfrc522_write_reg(MFRC522_REG_TX_ASK, 0x40);
	mfrc522_write_reg(MFRC522_REG_MODE, 0x3D);
	mfrc522_write_reg(MFRC522_REG_TX_CONTROL, 0x83);

	if (mfrc522_read_reg(MFRC522_REG_VERSION, &ver) == 0) {
		LOG_INF("MFRC522 version: 0x%02X", ver);
	}
}

static bool mfrc522_poll_uid(uint8_t *uid_out, uint8_t *len_out)
{
	uint8_t irq = 0, fifo_lvl = 0;

	/* Send REQA */
	mfrc522_write_reg(MFRC522_REG_COMMAND, PCD_IDLE);
	mfrc522_write_reg(MFRC522_REG_COM_IRQ, 0x7F);
	mfrc522_write_reg(MFRC522_REG_FIFO_LEVEL, 0x80);
	mfrc522_write_reg(MFRC522_REG_FIFO_DATA, PICC_REQA);
	mfrc522_write_reg(MFRC522_REG_BIT_FRAMING, 0x07);
	mfrc522_write_reg(MFRC522_REG_COMMAND, PCD_TRANSCEIVE);
	mfrc522_write_reg(MFRC522_REG_BIT_FRAMING, 0x87);
	k_msleep(15);

	if (mfrc522_read_reg(MFRC522_REG_COM_IRQ, &irq) < 0 || !(irq & 0x30)) {
		return false;
	}

	/* Anticollision CL1 */
	mfrc522_write_reg(MFRC522_REG_COMMAND, PCD_IDLE);
	mfrc522_write_reg(MFRC522_REG_COM_IRQ, 0x7F);
	mfrc522_write_reg(MFRC522_REG_FIFO_LEVEL, 0x80);
	mfrc522_write_reg(MFRC522_REG_FIFO_DATA, PICC_ANTICOLL);
	mfrc522_write_reg(MFRC522_REG_FIFO_DATA, 0x20);
	mfrc522_write_reg(MFRC522_REG_BIT_FRAMING, 0x00);
	mfrc522_write_reg(MFRC522_REG_COMMAND, PCD_TRANSCEIVE);
	mfrc522_write_reg(MFRC522_REG_BIT_FRAMING, 0x80);
	k_msleep(15);

	if (mfrc522_read_reg(MFRC522_REG_FIFO_LEVEL, &fifo_lvl) < 0 || fifo_lvl < 5) {
		return false;
	}

	for (uint8_t i = 0; i < 4; i++) {
		mfrc522_read_reg(MFRC522_REG_FIFO_DATA, &uid_out[i]);
	}
	*len_out = 4;
	return true;
}

static void rfid_thread_fn(void *p1, void *p2, void *p3)
{
	ARG_UNUSED(p1);
	ARG_UNUSED(p2);
	ARG_UNUSED(p3);
	uint8_t uid[10];
	uint8_t len = 0;

	while (1) {
		if (mfrc522_poll_uid(uid, &len)) {
			auth_sim_trigger_rfid(uid, len);
			k_msleep(1500);
		}
		k_msleep(200);
	}
}

K_THREAD_DEFINE(rfid_tid, 1536, rfid_thread_fn, NULL, NULL, NULL, 7, 0, K_TICKS_FOREVER);
#endif

void auth_sim_trigger_rfid(const uint8_t *uid, uint8_t len)
{
	struct auth_evt evt = {
		.method = AUTH_METHOD_RFID,
		.uid_len = (len > sizeof(evt.uid)) ? sizeof(evt.uid) : len,
		.finger_id = 0,
		.granted = is_uid_authorized(uid, len),
	};

	if (uid && evt.uid_len > 0) {
		memcpy(evt.uid, uid, evt.uid_len);
	}

	LOG_INF("RFID scan: len=%u granted=%d", evt.uid_len, evt.granted);
	zbus_chan_pub(&auth_evt_chan, &evt, K_MSEC(50));
}

int auth_rfid_init(void)
{
#if !IS_ENABLED(CONFIG_MED_SIM_MOCK_PERIPHERALS) && DT_NODE_EXISTS(DT_NODELABEL(mfrc522))
	if (!spi_is_ready_dt(&rfid_spi) || !gpio_is_ready_dt(&rfid_rst_gpio)) {
		LOG_ERR("MFRC522 SPI or RST GPIO not ready");
		return -ENODEV;
	}
	gpio_pin_configure_dt(&rfid_rst_gpio, GPIO_OUTPUT_ACTIVE);
	mfrc522_hw_init();
	k_thread_start(rfid_tid);
#endif
	LOG_INF("RFID auth initialized");
	return 0;
}
