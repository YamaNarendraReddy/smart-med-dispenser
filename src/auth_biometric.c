/*
 * SPDX-License-Identifier: Apache-2.0
 * AS608 / R307 UART Biometric Fingerprint Authentication
 */

#include <zephyr/kernel.h>
#include <zephyr/drivers/uart.h>
#include <zephyr/sys/ring_buffer.h>
#include <zephyr/logging/log.h>

#include "med_auth.h"

LOG_MODULE_REGISTER(auth_bio, LOG_LEVEL_INF);

#define AS608_HEADER_H 0xEF
#define AS608_HEADER_L 0x01
#define AS608_CMD_GEN_IMG 0x01
#define AS608_CMD_IMG2TZ  0x02
#define AS608_CMD_SEARCH  0x04

static const uint16_t authorized_finger_ids[] = { 0, 1, 2 };

static bool is_finger_authorized(uint16_t finger_id)
{
	for (size_t i = 0; i < ARRAY_SIZE(authorized_finger_ids); i++) {
		if (authorized_finger_ids[i] == finger_id) {
			return true;
		}
	}
	return false;
}

#if !IS_ENABLED(CONFIG_MED_SIM_MOCK_PERIPHERALS) && DT_NODE_HAS_STATUS(DT_NODELABEL(uart2), okay)
static const struct device *const bio_uart = DEVICE_DT_GET(DT_NODELABEL(uart2));
RING_BUF_DECLARE(bio_rx_rb, 128);

static void bio_uart_isr(const struct device *dev, void *user_data)
{
	ARG_UNUSED(user_data);
	uint8_t buf[32];

	uart_irq_update(dev);
	while (uart_irq_rx_ready(dev)) {
		int len = uart_fifo_read(dev, buf, sizeof(buf));
		if (len > 0) {
			ring_buf_put(&bio_rx_rb, buf, (uint32_t)len);
		}
	}
}

static void as608_send_pkt(const uint8_t *payload, uint16_t len)
{
	uint8_t hdr[9] = {
		AS608_HEADER_H, AS608_HEADER_L,
		0xFF, 0xFF, 0xFF, 0xFF, /* Default address */
		0x01,                   /* Command packet */
		(uint8_t)((len + 2) >> 8),
		(uint8_t)((len + 2) & 0xFF),
	};
	uint16_t sum = 0x01 + hdr[7] + hdr[8];

	for (uint16_t i = 0; i < len; i++) {
		sum += payload[i];
	}

	for (size_t i = 0; i < sizeof(hdr); i++) {
		uart_poll_out(bio_uart, hdr[i]);
	}
	for (uint16_t i = 0; i < len; i++) {
		uart_poll_out(bio_uart, payload[i]);
	}
	uart_poll_out(bio_uart, (uint8_t)(sum >> 8));
	uart_poll_out(bio_uart, (uint8_t)(sum & 0xFF));
}

static bool as608_read_ack(uint8_t *ack_code, uint8_t *extra, uint32_t extra_len)
{
	uint8_t rx[24];
	uint32_t got = 0;

	k_msleep(120);
	got = ring_buf_get(&bio_rx_rb, rx, sizeof(rx));
	if (got < 12 || rx[0] != AS608_HEADER_H || rx[1] != AS608_HEADER_L) {
		return false;
	}

	*ack_code = rx[9];
	for (uint32_t i = 0; i < extra_len && (10 + i) < got; i++) {
		extra[i] = rx[10 + i];
	}
	return true;
}

static void bio_thread_fn(void *p1, void *p2, void *p3)
{
	ARG_UNUSED(p1);
	ARG_UNUSED(p2);
	ARG_UNUSED(p3);

	const uint8_t cmd_gen = AS608_CMD_GEN_IMG;
	const uint8_t cmd_tz[2] = { AS608_CMD_IMG2TZ, 0x01 };
	const uint8_t cmd_search[6] = { AS608_CMD_SEARCH, 0x01, 0x00, 0x00, 0x00, 0x10 };
	uint8_t ack = 0xFF;
	uint8_t extra[4] = { 0 };

	while (1) {
		ring_buf_reset(&bio_rx_rb);
		as608_send_pkt(&cmd_gen, 1);
		if (as608_read_ack(&ack, NULL, 0) && ack == 0x00) {
			as608_send_pkt(cmd_tz, sizeof(cmd_tz));
			if (as608_read_ack(&ack, NULL, 0) && ack == 0x00) {
				as608_send_pkt(cmd_search, sizeof(cmd_search));
				if (as608_read_ack(&ack, extra, 2) && ack == 0x00) {
					uint16_t fid = ((uint16_t)extra[0] << 8) | extra[1];
					auth_sim_trigger_biometric(fid);
					k_msleep(2000);
				}
			}
		}
		k_msleep(350);
	}
}

K_THREAD_DEFINE(bio_tid, 1536, bio_thread_fn, NULL, NULL, NULL, 7, 0, K_TICKS_FOREVER);
#endif

void auth_sim_trigger_biometric(uint16_t finger_id)
{
	struct auth_evt evt = {
		.method = AUTH_METHOD_BIOMETRIC,
		.uid_len = 0,
		.finger_id = finger_id,
		.granted = is_finger_authorized(finger_id),
	};

	LOG_INF("Biometric scan: finger_id=%u granted=%d", finger_id, evt.granted);
	zbus_chan_pub(&auth_evt_chan, &evt, K_MSEC(50));
}

int auth_biometric_init(void)
{
#if !IS_ENABLED(CONFIG_MED_SIM_MOCK_PERIPHERALS) && DT_NODE_HAS_STATUS(DT_NODELABEL(uart2), okay)
	if (!device_is_ready(bio_uart)) {
		LOG_ERR("AS608 UART2 device not ready");
		return -ENODEV;
	}
	uart_irq_callback_user_data_set(bio_uart, bio_uart_isr, NULL);
	uart_irq_rx_enable(bio_uart);
	k_thread_start(bio_tid);
#endif
	LOG_INF("Biometric auth initialized");
	return 0;
}
