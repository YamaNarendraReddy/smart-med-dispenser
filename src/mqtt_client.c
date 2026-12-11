/*
 * SPDX-License-Identifier: Apache-2.0
 * Wi-Fi + MQTT Client with Tasmota Smart-Plug Automation
 */

#include <stdio.h>
#include <string.h>
#include <zephyr/kernel.h>
#include <zephyr/logging/log.h>

#include "med_mqtt.h"
#include "dispenser_fsm.h"

LOG_MODULE_REGISTER(med_mqtt, LOG_LEVEL_INF);

int med_mqtt_format_telemetry_json(const struct telemetry_evt *tel, char *buf, size_t buf_len)
{
	if (!tel || !buf || buf_len == 0) {
		return -EINVAL;
	}

	int n = snprintf(buf, buf_len,
			 "{\"state\":\"%s\",\"slot\":%u,\"locked\":%s,"
			 "\"door_open\":%s,\"smartplug\":\"%s\","
			 "\"bus_mv\":%d,\"current_ma\":%d}",
			 med_fsm_state_str(tel->fsm_state),
			 tel->current_slot,
			 tel->locked ? "true" : "false",
			 tel->door_open ? "true" : "false",
			 tel->smartplug_on ? "ON" : "OFF",
			 tel->bus_mv,
			 tel->current_ma);

	return (n < 0 || (size_t)n >= buf_len) ? -ENOMEM : n;
}

int med_mqtt_format_alert_json(const struct power_evt *pwr, char *buf, size_t buf_len)
{
	if (!pwr || !buf || buf_len == 0) {
		return -EINVAL;
	}

	int n = snprintf(buf, buf_len,
			 "{\"alert\":\"%s\",\"bus_mv\":%d,\"current_ma\":%d,\"power_mw\":%d}",
			 med_power_state_str(pwr->state),
			 pwr->bus_mv,
			 pwr->current_ma,
			 pwr->power_mw);

	return (n < 0 || (size_t)n >= buf_len) ? -ENOMEM : n;
}

#if IS_ENABLED(CONFIG_MED_ENABLE_NETWORKING)
#include <zephyr/net/net_if.h>
#include <zephyr/net/net_mgmt.h>
#include <zephyr/net/wifi_mgmt.h>
#include <zephyr/net/mqtt.h>
#include <zephyr/net/socket.h>

#define MQTT_BUF_SIZE 256

static uint8_t rx_buffer[MQTT_BUF_SIZE];
static uint8_t tx_buffer[MQTT_BUF_SIZE];
static struct mqtt_client client_ctx;
static struct sockaddr_storage broker_addr;
static bool wifi_connected;
static bool mqtt_connected;
static K_SEM_DEFINE(net_ready_sem, 0, 1);

static struct net_mgmt_event_callback wifi_cb;
static struct net_mgmt_event_callback ipv4_cb;

static void net_event_handler(struct net_mgmt_event_callback *cb, uint64_t mgmt_event,
			      struct net_if *iface)
{
	ARG_UNUSED(cb);
	ARG_UNUSED(iface);

	if (mgmt_event == NET_EVENT_WIFI_CONNECT_RESULT) {
		wifi_connected = true;
		LOG_INF("Wi-Fi connected");
	} else if (mgmt_event == NET_EVENT_WIFI_DISCONNECT_RESULT) {
		wifi_connected = false;
		mqtt_connected = false;
		LOG_WRN("Wi-Fi disconnected");
	} else if (mgmt_event == NET_EVENT_IPV4_ADDR_ADD) {
		LOG_INF("IPv4 address acquired");
		k_sem_give(&net_ready_sem);
	}
}

static void mqtt_evt_handler(struct mqtt_client *const client, const struct mqtt_evt *evt)
{
	switch (evt->type) {
	case MQTT_EVT_CONNACK:
		if (evt->result == 0) {
			mqtt_connected = true;
			LOG_INF("MQTT connected to broker");
			struct mqtt_topic sub_topic = {
				.topic = {
					.utf8 = (uint8_t *)"med/dispenser/cmnd",
					.size = strlen("med/dispenser/cmnd"),
				},
				.qos = MQTT_QOS_1_AT_LEAST_ONCE,
			};
			struct mqtt_subscription_list sub_list = {
				.list = &sub_topic,
				.list_count = 1,
				.message_id = 1,
			};
			mqtt_subscribe(client, &sub_list);
		}
		break;

	case MQTT_EVT_DISCONNECT:
		mqtt_connected = false;
		LOG_WRN("MQTT disconnected (%d)", evt->result);
		break;

	case MQTT_EVT_PUBLISH: {
		uint8_t payload[128] = { 0 };
		uint32_t len = evt->param.publish.message.payload.len;

		if (len >= sizeof(payload)) {
			len = sizeof(payload) - 1;
		}
		if (mqtt_readall_publish_payload(client, payload, len) == 0) {
			struct med_cmd_evt cmd = { .cmd = MED_CMD_REQUEST_DOSE, .target_slot = 0 };
			if (strstr((char *)payload, "home")) {
				cmd.cmd = MED_CMD_HOME;
			} else if (strstr((char *)payload, "unlock")) {
				cmd.cmd = MED_CMD_EMERGENCY_UNLOCK;
			} else if (strstr((char *)payload, "relock")) {
				cmd.cmd = MED_CMD_RELOCK;
			}
			zbus_chan_pub(&cmd_chan, &cmd, K_MSEC(50));
		}
		break;
	}

	default:
		break;
	}
}

static int mqtt_publish_str(const char *topic, const char *payload, bool retain)
{
	if (!mqtt_connected) {
		return -ENOTCONN;
	}

	struct mqtt_publish_param param = {
		.message.topic.topic.utf8 = (uint8_t *)topic,
		.message.topic.topic.size = strlen(topic),
		.message.topic.qos = MQTT_QOS_0_AT_MOST_ONCE,
		.message.payload.data = (uint8_t *)payload,
		.message.payload.len = strlen(payload),
		.message_id = sys_rand16_get(),
		.retain_flag = retain ? 1 : 0,
	};

	return mqtt_publish(&client_ctx, &param);
}

static int connect_wifi_and_broker(void)
{
	struct net_if *iface = net_if_get_default();
	struct wifi_connect_req_params wifi_params = {
		.ssid = CONFIG_MED_WIFI_SSID,
		.ssid_length = strlen(CONFIG_MED_WIFI_SSID),
		.psk = CONFIG_MED_WIFI_PSK,
		.psk_length = strlen(CONFIG_MED_WIFI_PSK),
		.channel = WIFI_CHANNEL_ANY,
		.security = WIFI_SECURITY_TYPE_PSK,
	};

	if (!iface) {
		return -ENODEV;
	}

	net_mgmt(NET_REQUEST_WIFI_CONNECT, iface, &wifi_params, sizeof(wifi_params));
	if (k_sem_take(&net_ready_sem, K_SECONDS(20)) < 0) {
		return -ETIMEDOUT;
	}

	struct sockaddr_in *broker4 = (struct sockaddr_in *)&broker_addr;
	broker4->sin_family = AF_INET;
	broker4->sin_port = htons(CONFIG_MED_MQTT_BROKER_PORT);
	zsock_inet_pton(AF_INET, CONFIG_MED_MQTT_BROKER_ADDR, &broker4->sin_addr);

	mqtt_client_init(&client_ctx);
	client_ctx.broker = &broker_addr;
	client_ctx.evt_cb = mqtt_evt_handler;
	client_ctx.client_id.utf8 = (uint8_t *)"smart-med-esp32";
	client_ctx.client_id.size = strlen("smart-med-esp32");
	client_ctx.protocol_version = MQTT_VERSION_3_1_1;
	client_ctx.rx_buf = rx_buffer;
	client_ctx.rx_buf_size = sizeof(rx_buffer);
	client_ctx.tx_buf = tx_buffer;
	client_ctx.tx_buf_size = sizeof(tx_buffer);
	client_ctx.transport.type = MQTT_TRANSPORT_NON_SECURE;

	return mqtt_connect(&client_ctx);
}

static void mqtt_thread_fn(void *p1, void *p2, void *p3)
{
	ARG_UNUSED(p1);
	ARG_UNUSED(p2);
	ARG_UNUSED(p3);
	char json_buf[224];
	bool last_smartplug = false;

	net_mgmt_init_event_callback(&wifi_cb, net_event_handler,
				     NET_EVENT_WIFI_CONNECT_RESULT |
					     NET_EVENT_WIFI_DISCONNECT_RESULT);
	net_mgmt_add_event_callback(&wifi_cb);

	net_mgmt_init_event_callback(&ipv4_cb, net_event_handler, NET_EVENT_IPV4_ADDR_ADD);
	net_mgmt_add_event_callback(&ipv4_cb);

	while (1) {
		if (!mqtt_connected) {
			if (connect_wifi_and_broker() < 0) {
				k_sleep(K_SECONDS(10));
				continue;
			}
		}

		mqtt_input(&client_ctx);
		mqtt_live(&client_ctx);

		struct telemetry_evt tel = dispenser_fsm_get_telemetry();
		if (med_mqtt_format_telemetry_json(&tel, json_buf, sizeof(json_buf)) > 0) {
			mqtt_publish_str("med/dispenser/telemetry", json_buf, false);
		}

		if (tel.smartplug_on != last_smartplug) {
			mqtt_publish_str("med/smartplug/cmnd/POWER",
					 tel.smartplug_on ? "ON" : "OFF", true);
			last_smartplug = tel.smartplug_on;
		}

		k_sleep(K_SECONDS(5));
	}
}

K_THREAD_DEFINE(mqtt_tid, 3072, mqtt_thread_fn, NULL, NULL, NULL, 8, 0, K_TICKS_FOREVER);

int med_mqtt_init(void)
{
	k_thread_start(mqtt_tid);
	LOG_INF("MQTT smart-plug automation thread started");
	return 0;
}
#else
int med_mqtt_init(void)
{
	LOG_INF("Networking disabled; MQTT running in offline/test mode");
	return 0;
}
#endif
