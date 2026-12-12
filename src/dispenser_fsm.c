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

ZBUS_MSG_SUBSCRIBER_DEFINE(fsm_sub);

/* Largest subscribed message wins; zbus copies message_size bytes. */
union fsm_message {
	struct power_evt power;
	struct auth_evt auth;
	struct med_cmd_evt cmd;
};

static enum med_fsm_state fsm_state = FSM_HOMING;
static uint8_t pending_slot;
static bool smartplug_on;
static bool door_was_opened;
static int64_t state_entered_ms;
static struct k_mutex fsm_lock;
/* Snapshot lets telemetry readers avoid blocking on long actuator moves. */
static struct telemetry_evt telemetry_snapshot;
static struct k_mutex telemetry_lock;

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
	case POWER_UNKNOWN:
		return "UNKNOWN";
	default:
		return "INVALID";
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

	k_mutex_lock(&telemetry_lock, K_FOREVER);
	telemetry_snapshot = tel;
	k_mutex_unlock(&telemetry_lock);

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
			smartplug_on = false;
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

	/*
	 * Only a pending dose request may be authorized. Accepting a scan in
	 * IDLE_LOCKED would dispense pending_slot (default 0) with no request.
	 */
	if (fsm_state != FSM_AUTH_WAIT) {
		LOG_WRN("Authorized scan ignored in state %s", med_fsm_state_str(fsm_state));
		k_mutex_unlock(&fsm_lock);
		return;
	}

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
		if (fsm_state != FSM_IDLE_LOCKED) {
			LOG_WRN("Dose request ignored in state %s",
				med_fsm_state_str(fsm_state));
			break;
		}
		if (evt->target_slot >= CONFIG_MED_NUM_SLOTS) {
			LOG_ERR("Dose request for invalid slot %u", evt->target_slot);
			break;
		}
		pending_slot = evt->target_slot;
		smartplug_on = true; /* Turn on bedside lamp / reminder plug */
		set_state(FSM_AUTH_WAIT);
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

	if (fsm_state == FSM_POWER_SAFE_UNLOCK) {
		/*
		 * Recovery may happen while the door is open: no new power event
		 * arrives when it later closes, so finish the transition here.
		 */
		if (power_guard_is_safe() && !solenoid_lock_is_door_open()) {
			solenoid_lock_engage();
			smartplug_on = false;
			set_state(FSM_IDLE_LOCKED);
		}
	} else if (fsm_state == FSM_UNLOCKED_READY) {
		bool open = solenoid_lock_is_door_open();

		if (open) {
			door_was_opened = true;
		} else if (door_was_opened) {
			if (power_guard_is_safe()) {
				solenoid_lock_engage();
				smartplug_on = false;
				set_state(FSM_IDLE_LOCKED);
			} else {
				set_state(FSM_POWER_SAFE_UNLOCK);
			}
		} else if (solenoid_lock_is_locked() ||
			   elapsed >= CONFIG_MED_UNLOCK_IDLE_TIMEOUT_MS) {
			/* Pulse ended before the door opened: re-arm the request. */
			LOG_WRN("Unlock window expired before door opened");
			smartplug_on = false;
			set_state(FSM_IDLE_LOCKED);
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
	union fsm_message msg;
	struct med_cmd_evt home_cmd = { .cmd = MED_CMD_HOME, .target_slot = 0 };

	dispenser_fsm_process_cmd_evt(&home_cmd);

	while (1) {
		/* Message subscriber: every published event is queued, not merged. */
		if (zbus_sub_wait_msg(&fsm_sub, &chan, &msg, K_MSEC(250)) == 0) {
			if (chan == &power_evt_chan) {
				dispenser_fsm_process_power_evt(&msg.power);
			} else if (chan == &auth_evt_chan) {
				dispenser_fsm_process_auth_evt(&msg.auth);
			} else if (chan == &cmd_chan) {
				dispenser_fsm_process_cmd_evt(&msg.cmd);
			}
		}
		dispenser_fsm_tick();
	}
}

K_THREAD_DEFINE(fsm_tid, 2048, fsm_thread_fn, NULL, NULL, NULL, 4, 0, K_TICKS_FOREVER);

void dispenser_fsm_reset(void)
{
	k_mutex_init(&fsm_lock);
	k_mutex_init(&telemetry_lock);
	fsm_state = FSM_HOMING;
	pending_slot = 0;
	smartplug_on = false;
	door_was_opened = false;
	state_entered_ms = k_uptime_get();
	telemetry_snapshot = (struct telemetry_evt){
		.fsm_state = fsm_state,
		.current_slot = 0,
		.locked = true,
		.door_open = false,
		.smartplug_on = false,
		.bus_mv = 0,
		.current_ma = 0,
	};
}

int dispenser_fsm_init(void)
{
	dispenser_fsm_reset();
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
	struct telemetry_evt tel;
	struct power_evt pwr;

	k_mutex_lock(&telemetry_lock, K_FOREVER);
	tel = telemetry_snapshot;
	k_mutex_unlock(&telemetry_lock);

	/* Refresh sensor/GPIO-backed fields without taking the FSM lock. */
	pwr = power_guard_get_latest();
	tel.current_slot = stepper_glide_current_slot();
	tel.locked = solenoid_lock_is_locked();
	tel.door_open = solenoid_lock_is_door_open();
	tel.bus_mv = pwr.bus_mv;
	tel.current_ma = pwr.current_ma;
	return tel;
}
