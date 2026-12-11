/*
 * SPDX-License-Identifier: Apache-2.0
 * Dispenser Finite State Machine & zbus Channel Definitions
 */

#include <zephyr/kernel.h>
#include <zephyr/logging/log.h>

#include "dispenser_fsm.h"
#include "power_guard.h"
#include "stepper_glide.h"
#include "solenoid_lock.h"

LOG_MODULE_REGISTER(dispenser_fsm, LOG_LEVEL_INF);

ZBUS_CHAN_DEFINE(power_evt_chan, struct power_evt, NULL, NULL, ZBUS_OBSERVERS(fsm_sub),
		 ZBUS_MSG_INIT(.bus_mv = 12000, .current_ma = 120, .power_mw = 1440,
			       .state = POWER_OK));

ZBUS_CHAN_DEFINE(auth_evt_chan, struct auth_evt, NULL, NULL, ZBUS_OBSERVERS(fsm_sub),
		 ZBUS_MSG_INIT(.method = AUTH_METHOD_NONE, .granted = false));

ZBUS_CHAN_DEFINE(cmd_chan, struct med_cmd_evt, NULL, NULL, ZBUS_OBSERVERS(fsm_sub),
		 ZBUS_MSG_INIT(.cmd = MED_CMD_HOME, .target_slot = 0));

ZBUS_CHAN_DEFINE(telemetry_chan, struct telemetry_evt, NULL, NULL, ZBUS_OBSERVERS_EMPTY,
		 ZBUS_MSG_INIT(.fsm_state = FSM_HOMING, .current_slot = 0, .locked = true,
			       .door_open = false, .smartplug_on = false, .bus_mv = 12000,
			       .current_ma = 120));

ZBUS_SUBSCRIBER_DEFINE(fsm_sub, 8);

static enum med_fsm_state fsm_state = FSM_HOMING;
static uint8_t pending_slot;
static bool smartplug_on;
static bool door_was_opened;
static int64_t state_entered_ms;
static struct k_mutex fsm_lock;

const char *med_fsm_state_str(enum med_fsm_state state)
{
	switch (state) {
	case FSM_HOMING:
		return "HOMING";
	case FSM_IDLE_LOCKED:
		return "IDLE_LOCKED";
	case FSM_AUTH_WAIT:
		return "AUTH_WAIT";
	case FSM_DISPENSING:
		return "DISPENSING";
	case FSM_UNLOCKED_READY:
		return "UNLOCKED_READY";
	case FSM_POWER_SAFE_UNLOCK:
		return "POWER_SAFE_UNLOCK";
	case FSM_FAULT:
		return "FAULT";
	default:
		return "UNKNOWN";
	}
}

const char *med_power_state_str(enum power_state state)
{
	switch (state) {
	case POWER_OK:
		return "OK";
	case POWER_BROWNOUT:
		return "BROWNOUT";
	case POWER_OVERCURRENT:
		return "OVERCURRENT";
	default:
		return "UNKNOWN";
	}
}

static void publish_telemetry(void)
{
	struct power_evt pwr = power_guard_get_latest();
	struct telemetry_evt tel = {
		.fsm_state = fsm_state,
		.current_slot = stepper_glide_current_slot(),
		.locked = solenoid_lock_is_locked(),
		.door_open = solenoid_lock_is_door_open(),
		.smartplug_on = smartplug_on,
		.bus_mv = pwr.bus_mv,
		.current_ma = pwr.current_ma,
	};

	zbus_chan_pub(&telemetry_chan, &tel, K_MSEC(50));
}

static void set_state(enum med_fsm_state next)
{
	if (fsm_state != next) {
		LOG_INF("FSM: %s -> %s", med_fsm_state_str(fsm_state), med_fsm_state_str(next));
		fsm_state = next;
		state_entered_ms = k_uptime_get();
		publish_telemetry();
	}
}

void dispenser_fsm_process_power_evt(const struct power_evt *evt)
{
	k_mutex_lock(&fsm_lock, K_FOREVER);

	if (evt->state != POWER_OK) {
		LOG_ERR("Anti-lockout guard triggered (%s: %d mV, %d mA) -> fail-safe unlock",
			med_power_state_str(evt->state), evt->bus_mv, evt->current_ma);
		solenoid_lock_pulse_unlock();
		set_state(FSM_POWER_SAFE_UNLOCK);
	} else if (fsm_state == FSM_POWER_SAFE_UNLOCK) {
		if (!solenoid_lock_is_door_open()) {
			solenoid_lock_engage();
			set_state(FSM_IDLE_LOCKED);
		}
	}

	k_mutex_unlock(&fsm_lock);
}

void dispenser_fsm_process_auth_evt(const struct auth_evt *evt)
{
	k_mutex_lock(&fsm_lock, K_FOREVER);

	if (fsm_state == FSM_POWER_SAFE_UNLOCK || fsm_state == FSM_FAULT) {
		k_mutex_unlock(&fsm_lock);
		return;
	}

	if (!evt->granted) {
		LOG_WRN("Authentication denied (method=%d)", evt->method);
		k_mutex_unlock(&fsm_lock);
		return;
	}

	if (fsm_state == FSM_AUTH_WAIT || fsm_state == FSM_IDLE_LOCKED) {
		set_state(FSM_DISPENSING);
		if (stepper_glide_goto_slot(pending_slot) == 0) {
			solenoid_lock_pulse_unlock();
			door_was_opened = false;
			smartplug_on = true;
			set_state(FSM_UNLOCKED_READY);
		} else {
			LOG_ERR("Stepper glide failed for slot %u", pending_slot);
			set_state(FSM_FAULT);
		}
	}

	k_mutex_unlock(&fsm_lock);
}

void dispenser_fsm_process_cmd_evt(const struct med_cmd_evt *evt)
{
	k_mutex_lock(&fsm_lock, K_FOREVER);

	switch (evt->cmd) {
	case MED_CMD_HOME:
		set_state(FSM_HOMING);
		if (stepper_glide_home() == 0) {
			if (power_guard_is_safe()) {
				solenoid_lock_engage();
				set_state(FSM_IDLE_LOCKED);
			} else {
				solenoid_lock_pulse_unlock();
				set_state(FSM_POWER_SAFE_UNLOCK);
			}
		} else {
			set_state(FSM_FAULT);
		}
		break;

	case MED_CMD_REQUEST_DOSE:
		if (fsm_state == FSM_IDLE_LOCKED && evt->target_slot < CONFIG_MED_NUM_SLOTS) {
			pending_slot = evt->target_slot;
			smartplug_on = true; /* Turn on bedside lamp / reminder plug */
			set_state(FSM_AUTH_WAIT);
		}
		break;

	case MED_CMD_EMERGENCY_UNLOCK:
		solenoid_lock_pulse_unlock();
		door_was_opened = false;
		set_state(FSM_UNLOCKED_READY);
		break;

	case MED_CMD_RELOCK:
		if (power_guard_is_safe() && !solenoid_lock_is_door_open()) {
			solenoid_lock_engage();
			smartplug_on = false;
			set_state(FSM_IDLE_LOCKED);
		}
		break;
	}

	k_mutex_unlock(&fsm_lock);
}

void dispenser_fsm_tick(void)
{
	int64_t elapsed;

	k_mutex_lock(&fsm_lock, K_FOREVER);
	elapsed = k_uptime_get() - state_entered_ms;

	if (fsm_state == FSM_UNLOCKED_READY) {
		bool open = solenoid_lock_is_door_open();

		if (open) {
			door_was_opened = true;
		} else if (door_was_opened || elapsed >= CONFIG_MED_UNLOCK_IDLE_TIMEOUT_MS) {
			if (power_guard_is_safe()) {
				solenoid_lock_engage();
				smartplug_on = false;
				set_state(FSM_IDLE_LOCKED);
			} else {
				set_state(FSM_POWER_SAFE_UNLOCK);
			}
		}
	} else if (fsm_state == FSM_AUTH_WAIT && elapsed >= CONFIG_MED_UNLOCK_IDLE_TIMEOUT_MS) {
		LOG_WRN("Auth wait timed out; returning to IDLE_LOCKED");
		smartplug_on = false;
		set_state(FSM_IDLE_LOCKED);
	}

	k_mutex_unlock(&fsm_lock);
}

static void fsm_thread_fn(void *p1, void *p2, void *p3)
{
	ARG_UNUSED(p1);
	ARG_UNUSED(p2);
	ARG_UNUSED(p3);

	const struct zbus_channel *chan;
	struct med_cmd_evt home_cmd = { .cmd = MED_CMD_HOME, .target_slot = 0 };

	dispenser_fsm_process_cmd_evt(&home_cmd);

	while (1) {
		if (zbus_sub_wait(&fsm_sub, &chan, K_MSEC(250)) == 0) {
			if (chan == &power_evt_chan) {
				struct power_evt evt;
				if (zbus_chan_read(&power_evt_chan, &evt, K_MSEC(20)) == 0) {
					dispenser_fsm_process_power_evt(&evt);
				}
			} else if (chan == &auth_evt_chan) {
				struct auth_evt evt;
				if (zbus_chan_read(&auth_evt_chan, &evt, K_MSEC(20)) == 0) {
					dispenser_fsm_process_auth_evt(&evt);
				}
			} else if (chan == &cmd_chan) {
				struct med_cmd_evt evt;
				if (zbus_chan_read(&cmd_chan, &evt, K_MSEC(20)) == 0) {
					dispenser_fsm_process_cmd_evt(&evt);
				}
			}
		}
		dispenser_fsm_tick();
	}
}

K_THREAD_DEFINE(fsm_tid, 2048, fsm_thread_fn, NULL, NULL, NULL, 4, 0, K_TICKS_FOREVER);

int dispenser_fsm_init(void)
{
	k_mutex_init(&fsm_lock);
	state_entered_ms = k_uptime_get();
	k_thread_start(fsm_tid);
	LOG_INF("Dispenser FSM started");
	return 0;
}

enum med_fsm_state dispenser_fsm_get_state(void)
{
	enum med_fsm_state s;

	k_mutex_lock(&fsm_lock, K_FOREVER);
	s = fsm_state;
	k_mutex_unlock(&fsm_lock);
	return s;
}

struct telemetry_evt dispenser_fsm_get_telemetry(void)
{
	struct power_evt pwr = power_guard_get_latest();
	struct telemetry_evt tel;

	k_mutex_lock(&fsm_lock, K_FOREVER);
	tel.fsm_state = fsm_state;
	tel.current_slot = stepper_glide_current_slot();
	tel.locked = solenoid_lock_is_locked();
	tel.door_open = solenoid_lock_is_door_open();
	tel.smartplug_on = smartplug_on;
	tel.bus_mv = pwr.bus_mv;
	tel.current_ma = pwr.current_ma;
	k_mutex_unlock(&fsm_lock);
	return tel;
}
