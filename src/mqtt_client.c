/*
 * SPDX-License-Identifier: Apache-2.0
 * Wi-Fi + MQTT Client with Tasmota Smart-Plug Automation
 */

#include <ctype.h>
#include <errno.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <zephyr/kernel.h>
#include <zephyr/logging/log.h>

#include "med_mqtt.h"
#include "dispenser_fsm.h"
#include "power_guard.h"

LOG_MODULE_REGISTER(med_mqtt, LOG_LEVEL_INF);

#define MED_MQTT_CMD_MAX 128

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

static char *trim_ws(char *s)
{
	while (*s == ' ' || *s == '\t' || *s == '\r' || *s == '\n') {
		s++;
	}

	char *end = s + strlen(s);

	while (end > s && (end[-1] == ' ' || end[-1] == '\t' ||
			   end[-1] == '\r' || end[-1] == '\n')) {
		*--end = '\0';
	}
	return s;
}

/* Return a pointer to the value following "key": in a flat JSON object. */
static const char *json_find(char *obj, const char *key)
{
	char *p = strstr(obj, key);

	if (!p) {
		return NULL;
	}

	p += strlen(key);
	while (*p == ' ' || *p == '\t') {
		p++;
	}
	if (*p != ':') {
		return NULL;
	}
	p++;
	while (*p == ' ' || *p == '\t') {
		p++;
	}
	return p;
}

static int json_get_str(char *obj, const char *key, char *out, size_t out_len)
{
	const char *p = json_find(obj, key);
	size_t n = 0;

	if (!p) {
		return -ENOENT;
	}

	if (*p == '"') {
		p++;
		const char *end = strchr(p, '"');

		if (!end || (size_t)(end - p) >= out_len) {
			return -EINVAL;
		}
		memcpy(out, p, (size_t)(end - p));
		out[end - p] = '\0';
		return 0;
	}

	while (p[n] != '\0' && p[n] != ',' && p[n] != '}' && n + 1 < out_len) {
		out[n] = p[n];
		n++;
	}
	if (n == 0) {
		return -EINVAL;
	}
	out[n] = '\0';
	return 0;
}

int med_mqtt_parse_cmd(const char *payload, size_t len, struct med_cmd_evt *out)
{
	char buf[MED_MQTT_CMD_MAX];
	char cmd[16];
	char slot_buf[8];
	char *s;

	if (!payload || !out || len == 0) {
		return -EINVAL;
	}
	if (len >= sizeof(buf)) {
		return -E2BIG;
	}

	memcpy(buf, payload, len);
	buf[len] = '\0';
	s = trim_ws(buf);
	out->target_slot = 0;

	if (s[0] == '{') {
		if (json_get_str(s, "\"cmd\"", cmd, sizeof(cmd)) < 0) {
			return -EINVAL;
		}
	} else {
		strncpy(cmd, s, sizeof(cmd) - 1);
		cmd[sizeof(cmd) - 1] = '\0';
	}

	if (!strcmp(cmd, "home")) {
		out->cmd = MED_CMD_HOME;
	} else if (!strcmp(cmd, "relock")) {
		out->cmd = MED_CMD_RELOCK;
	} else if (!strcmp(cmd, "dose")) {
		out->cmd = MED_CMD_REQUEST_DOSE;
		if (json_get_str(s, "\"slot\"", slot_buf, sizeof(slot_buf)) == 0) {
			char *slot_str = trim_ws(slot_buf);
			char *end;
			long slot = strtol(slot_str, &end, 10);

			if (end == slot_str || *end != '\0' || slot < 0 ||
			    slot >= CONFIG_MED_NUM_SLOTS) {
				return -EINVAL;
			}
			out->target_slot = (uint8_t)slot;
		}
	} else if (!strcmp(cmd, "unlock")) {
		if (!IS_ENABLED(CONFIG_MED_ALLOW_REMOTE_UNLOCK)) {
			return -EPERM;
		}
		out->cmd = MED_CMD_EMERGENCY_UNLOCK;
	} else {
		return -EINVAL;
	}

	return 0;
}

#if IS_ENABLED(CONFIG_MED_ENABLE_NETWORKING)
#include <zephyr/net/net_if.h>
#include <zephyr/net/net_linkaddr.h>
#include <zephyr/net/net_mgmt.h>
#include <zephyr/net/wifi_mgmt.h>
#include <zephyr/net/mqtt.h>
#include <zephyr/net/socket.h>
#include <zephyr/sys/atomic.h>

#define MQTT_BUF_SIZE 256
#define MQTT_CMD_BUF_SIZE 256

static uint8_t rx_buffer[MQTT_BUF_SIZE];
static uint8_t tx_buffer[MQTT_BUF_SIZE];
static struct mqtt_client client_ctx;
static struct sockaddr_storage broker_addr;
static struct mqtt_utf8 mqtt_username;
static struct mqtt_utf8 mqtt_password;
static atomic_t wifi_connected = ATOMIC_INIT(0);
static bool mqtt_connected;
static K_SEM_DEFINE(net_ready_sem, 0, 1);

static struct net_mgmt_event_callback wifi_cb;
static struct net_mgmt_event_callback ipv4_cb;

static void net_event_handler(struct net_mgmt_event_callback *cb, uint64_t mgmt_event,
			      struct net_if *iface)
{
	ARG_UNUSED(iface);

	if (mgmt_event == NET_EVENT_WIFI_CONNECT_RESULT) {
		const struct wifi_status *status = (const struct wifi_status *)cb->info;

		if (status != NULL && status->status != 0) {
			LOG_WRN("Wi-Fi connect failed (%d)", status->status);
			atomic_set(&wifi_connected, 0);
		} else {
			LOG_INF("Wi-Fi connected");
			atomic_set(&wifi_connected, 1);
		}
	} else if (mgmt_event == NET_EVENT_WIFI_DISCONNECT_RESULT) {
		LOG_WRN("Wi-Fi disconnected");
		atomic_set(&wifi_connected, 0);
		mqtt_connected = false;
	} else if (mgmt_event == NET_EVENT_IPV4_ADDR_ADD) {
		LOG_INF("IPv4 address acquired");
		k_sem_give(&net_ready_sem);
	}
}

static void drain_publish_payload(struct mqtt_client *client, uint32_t len)
{
	uint8_t scratch[64];

	while (len > 0) {
		size_t chunk = MIN((size_t)len, sizeof(scratch));
		int rc = mqtt_read_publish_payload(client, scratch, chunk);

		if (rc <= 0) {
			break;
		}
		len -= (uint32_t)rc;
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
			int rc = mqtt_subscribe(client, &sub_list);

			if (rc < 0) {
				LOG_ERR("MQTT subscribe failed (%d)", rc);
			}
		} else {
			LOG_ERR("MQTT CONNACK error %d", evt->result);
		}
		break;

	case MQTT_EVT_DISCONNECT:
		mqtt_connected = false;
		LOG_WRN("MQTT disconnected (%d)", evt->result);
		break;

	case MQTT_EVT_PUBLISH: {
		uint32_t len = evt->param.publish.message.payload.len;
		uint8_t payload[MQTT_CMD_BUF_SIZE];
		bool ack = evt->param.publish.message.topic.qos == MQTT_QOS_1_AT_LEAST_ONCE;

		if (len >= sizeof(payload)) {
			LOG_WRN("MQTT payload too large (%u bytes); dropped", len);
			drain_publish_payload(client, len);
		} else if (mqtt_readall_publish_payload(client, payload, len) == 0) {
			struct med_cmd_evt cmd;
			int rc = med_mqtt_parse_cmd((const char *)payload, len, &cmd);

			if (rc == 0) {
				zbus_chan_pub(&cmd_chan, &cmd, K_MSEC(50));
			} else {
				LOG_WRN("Rejected MQTT command (err %d)", rc);
			}
		}

		/* QoS 1 must be acknowledged or the broker re-delivers it. */
		if (ack) {
			struct mqtt_puback_param param = {
				.message_id = evt->param.publish.message_id,
			};

			mqtt_publish_qos1_ack(client, &param);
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

static int ensure_wifi(void)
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
	int rc;

	if (!iface) {
		return -ENODEV;
	}

	/* Reset before requesting so a stale IP notification cannot satisfy us. */
	k_sem_reset(&net_ready_sem);
	rc = net_mgmt(NET_REQUEST_WIFI_CONNECT, iface, &wifi_params, sizeof(wifi_params));
	if (rc == -EALREADY) {
		/* Already associated: no new IP event is coming. */
		atomic_set(&wifi_connected, 1);
		return 0;
	}
	if (rc) {
		return rc;
	}

	if (k_sem_take(&net_ready_sem, K_SECONDS(20)) < 0) {
		/* Associated but no IP: force a fresh connect next iteration. */
		atomic_set(&wifi_connected, 0);
		return -ETIMEDOUT;
	}
	return 0;
}

static void build_client_id(char *buf, size_t buf_len)
{
	struct net_if *iface = net_if_get_default();
	struct net_linkaddr *addr = iface ? net_if_get_link_addr(iface) : NULL;

	if (addr != NULL && addr->len >= 6) {
		snprintf(buf, buf_len, "smart-med-%02x%02x%02x",
			 addr->addr[3], addr->addr[4], addr->addr[5]);
	} else {
		snprintf(buf, buf_len, "smart-med-esp32");
	}
}

static bool mqtt_client_initialized;

static int connect_broker(void)
{
	struct sockaddr_in *broker4 = (struct sockaddr_in *)&broker_addr;
	char client_id[32];

	broker4->sin_family = AF_INET;
	broker4->sin_port = htons(CONFIG_MED_MQTT_BROKER_PORT);
	if (zsock_inet_pton(AF_INET, CONFIG_MED_MQTT_BROKER_ADDR,
			    &broker4->sin_addr) != 1) {
		LOG_ERR("Invalid MQTT broker address");
		return -EINVAL;
	}

	if (!mqtt_client_initialized) {
		mqtt_client_init(&client_ctx);
		mqtt_client_initialized = true;
	} else {
		/* Close any half-open attempt before retrying. */
		mqtt_abort(&client_ctx);
	}
	client_ctx.broker = &broker_addr;
	client_ctx.evt_cb = mqtt_evt_handler;

	build_client_id(client_id, sizeof(client_id));
	client_ctx.client_id.utf8 = (uint8_t *)client_id;
	client_ctx.client_id.size = strlen(client_id);

	client_ctx.protocol_version = MQTT_VERSION_3_1_1;
	client_ctx.rx_buf = rx_buffer;
	client_ctx.rx_buf_size = sizeof(rx_buffer);
	client_ctx.tx_buf = tx_buffer;
	client_ctx.tx_buf_size = sizeof(tx_buffer);
	client_ctx.transport.type = MQTT_TRANSPORT_NON_SECURE;

	if (strlen(CONFIG_MED_MQTT_USERNAME) > 0) {
		mqtt_username.utf8 = (uint8_t *)CONFIG_MED_MQTT_USERNAME;
		mqtt_username.size = strlen(CONFIG_MED_MQTT_USERNAME);
		client_ctx.user_name = &mqtt_username;
	}
	if (strlen(CONFIG_MED_MQTT_PASSWORD) > 0) {
		mqtt_password.utf8 = (uint8_t *)CONFIG_MED_MQTT_PASSWORD;
		mqtt_password.size = strlen(CONFIG_MED_MQTT_PASSWORD);
		client_ctx.password = &mqtt_password;
	}

	return mqtt_connect(&client_ctx);
}

static void mqtt_thread_fn(void *p1, void *p2, void *p3)
{
	ARG_UNUSED(p1);
	ARG_UNUSED(p2);
	ARG_UNUSED(p3);
	char json_buf[224];
	bool last_smartplug = false;
	enum power_state last_power = POWER_OK;

	net_mgmt_init_event_callback(&wifi_cb, net_event_handler,
				     NET_EVENT_WIFI_CONNECT_RESULT |
					     NET_EVENT_WIFI_DISCONNECT_RESULT);
	net_mgmt_add_event_callback(&wifi_cb);

	net_mgmt_init_event_callback(&ipv4_cb, net_event_handler, NET_EVENT_IPV4_ADDR_ADD);
	net_mgmt_add_event_callback(&ipv4_cb);

	while (1) {
		if (!atomic_get(&wifi_connected)) {
			if (ensure_wifi() < 0) {
				k_sleep(K_SECONDS(10));
				continue;
			}
		}

		if (!mqtt_connected) {
			if (connect_broker() < 0) {
				k_sleep(K_SECONDS(10));
				continue;
			}
		}

		if (mqtt_input(&client_ctx) < 0) {
			/* Broker went away without a clean DISCONNECT event. */
			mqtt_connected = false;
			k_sleep(K_SECONDS(1));
			continue;
		}

		int live_rc = mqtt_live(&client_ctx);

		/* -EAGAIN simply means no keep-alive ping was due. */
		if (live_rc < 0 && live_rc != -EAGAIN) {
			mqtt_connected = false;
			k_sleep(K_SECONDS(1));
			continue;
		}

		struct telemetry_evt tel = dispenser_fsm_get_telemetry();

		if (med_mqtt_format_telemetry_json(&tel, json_buf, sizeof(json_buf)) > 0) {
			mqtt_publish_str("med/dispenser/telemetry", json_buf, false);
		}

		if (tel.smartplug_on != last_smartplug) {
			mqtt_publish_str(CONFIG_MED_SMART_PLUG_TOPIC,
					 tel.smartplug_on ? "ON" : "OFF", true);
			last_smartplug = tel.smartplug_on;
		}

		struct power_evt pwr = power_guard_get_latest();

		if (pwr.state != last_power) {
			char alert_buf[160];

			if (med_mqtt_format_alert_json(&pwr, alert_buf,
						       sizeof(alert_buf)) > 0) {
				mqtt_publish_str("med/dispenser/alert", alert_buf, true);
			}
			last_power = pwr.state;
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
