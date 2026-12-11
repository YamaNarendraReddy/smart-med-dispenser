/*
 * SPDX-License-Identifier: Apache-2.0
 * Wi-Fi + MQTT Smart-Plug Automation & Telemetry Client
 */

#ifndef MED_MQTT_H_
#define MED_MQTT_H_

#include <stddef.h>
#include "med_events.h"

#ifdef __cplusplus
extern "C" {
#endif

int med_mqtt_init(void);
int med_mqtt_format_telemetry_json(const struct telemetry_evt *tel, char *buf, size_t buf_len);
int med_mqtt_format_alert_json(const struct power_evt *pwr, char *buf, size_t buf_len);

#ifdef __cplusplus
}
#endif

#endif /* MED_MQTT_H_ */
