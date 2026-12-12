/*
 * SPDX-License-Identifier: Apache-2.0
 * Smart Med Dispenser — Shared zbus Events and Types
 */

#ifndef MED_EVENTS_H_
#define MED_EVENTS_H_

#include <stdbool.h>
#include <stdint.h>
#include <zephyr/zbus/zbus.h>

#ifdef __cplusplus
extern "C" {
#endif

enum power_state {
	POWER_OK = 0,
	POWER_BROWNOUT,
	POWER_OVERCURRENT,
	POWER_UNKNOWN,
};

struct power_evt {
	int32_t bus_mv;
	int32_t current_ma;
	int32_t power_mw;
	enum power_state state;
};

enum auth_method {
	AUTH_METHOD_NONE = 0,
	AUTH_METHOD_RFID,
	AUTH_METHOD_BIOMETRIC,
	AUTH_METHOD_REMOTE,
};

struct auth_evt {
	enum auth_method method;
	uint8_t uid[10];
	uint8_t uid_len;
	uint16_t finger_id;
	bool granted;
};

enum med_cmd {
	MED_CMD_HOME = 0,
	MED_CMD_REQUEST_DOSE,
	MED_CMD_EMERGENCY_UNLOCK,
	MED_CMD_RELOCK,
};

struct med_cmd_evt {
	enum med_cmd cmd;
	uint8_t target_slot;
};

enum med_fsm_state {
	FSM_HOMING = 0,
	FSM_IDLE_LOCKED,
	FSM_AUTH_WAIT,
	FSM_DISPENSING,
	FSM_UNLOCKED_READY,
	FSM_POWER_SAFE_UNLOCK,
	FSM_FAULT,
};

struct telemetry_evt {
	enum med_fsm_state fsm_state;
	uint8_t current_slot;
	bool locked;
	bool door_open;
	bool smartplug_on;
	int32_t bus_mv;
	int32_t current_ma;
};

ZBUS_CHAN_DECLARE(power_evt_chan, auth_evt_chan, cmd_chan, telemetry_chan);

const char *med_fsm_state_str(enum med_fsm_state state);
const char *med_power_state_str(enum power_state state);

#ifdef __cplusplus
}
#endif

#endif /* MED_EVENTS_H_ */
