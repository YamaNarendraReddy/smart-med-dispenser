/*
 * SPDX-License-Identifier: Apache-2.0
 * ztest Unit Tests for Smart Med Dispenser
 */

#include <errno.h>
#include <string.h>
#include <zephyr/ztest.h>

#include "med_events.h"
#include "power_guard.h"
#include "solenoid_lock.h"
#include "stepper_glide.h"
#include "dispenser_fsm.h"
#include "med_mqtt.h"

static void *suite_setup(void)
{
	zassert_ok(power_guard_init(), "power guard init failed");
	zassert_ok(solenoid_lock_init(), "solenoid lock init failed");
	zassert_ok(stepper_glide_init(), "stepper init failed");
	return NULL;
}

static void test_before(void *fixture)
{
	ARG_UNUSED(fixture);

	/* Do not start the FSM thread; call its handlers directly. */
	dispenser_fsm_reset();
	solenoid_lock_init();
	stepper_glide_init();
	solenoid_lock_sim_set_door(false);
	power_guard_sim_inject(12000, 120);
	power_guard_poll_once();
}

ZTEST(smart_med_suite, test_power_guard_brownout_and_recovery)
{
	power_guard_sim_inject(12000, 150);
	power_guard_poll_once();
	zassert_true(power_guard_is_safe(), "12V nominal should be safe");

	/* 2 samples below threshold should NOT trip yet (3-sample debounce) */
	power_guard_sim_inject(9800, 150);
	power_guard_poll_once();
	power_guard_poll_once();
	zassert_true(power_guard_is_safe(), "2 samples should not trip brownout");

	/* 3rd sample trips brownout */
	power_guard_poll_once();
	zassert_false(power_guard_is_safe(), "3rd sample should trip brownout");
	zassert_equal(power_guard_get_latest().state, POWER_BROWNOUT);

	/* Recover */
	power_guard_sim_inject(12100, 150);
	power_guard_poll_once();
	zassert_true(power_guard_is_safe(), "Nominal voltage should recover");
}

ZTEST(smart_med_suite, test_fsm_dispense_and_antilockout)
{
	struct med_cmd_evt home = { .cmd = MED_CMD_HOME, .target_slot = 0 };

	dispenser_fsm_process_cmd_evt(&home);
	zassert_equal(dispenser_fsm_get_state(), FSM_IDLE_LOCKED);
	zassert_true(solenoid_lock_is_locked());

	/* Request dose for slot 3 */
	struct med_cmd_evt req = { .cmd = MED_CMD_REQUEST_DOSE, .target_slot = 3 };

	dispenser_fsm_process_cmd_evt(&req);
	zassert_equal(dispenser_fsm_get_state(), FSM_AUTH_WAIT);

	/* Unauthorized RFID should NOT unlock */
	struct auth_evt bad_auth = { .method = AUTH_METHOD_RFID, .granted = false };

	dispenser_fsm_process_auth_evt(&bad_auth);
	zassert_equal(dispenser_fsm_get_state(), FSM_AUTH_WAIT);
	zassert_true(solenoid_lock_is_locked());

	/* Authorized biometric unlocks & moves to slot 3 */
	struct auth_evt ok_auth = { .method = AUTH_METHOD_BIOMETRIC, .finger_id = 1,
				    .granted = true };

	dispenser_fsm_process_auth_evt(&ok_auth);
	zassert_equal(dispenser_fsm_get_state(), FSM_UNLOCKED_READY);
	zassert_false(solenoid_lock_is_locked());
	zassert_equal(stepper_glide_current_slot(), 3);

	/* Door opens then closes -> auto relock */
	solenoid_lock_sim_set_door(true);
	dispenser_fsm_tick();
	solenoid_lock_sim_set_door(false);
	dispenser_fsm_tick();
	zassert_equal(dispenser_fsm_get_state(), FSM_IDLE_LOCKED);
	zassert_true(solenoid_lock_is_locked());

	/* Brownout while locked -> anti-lockout fail-safe unlock */
	struct power_evt brownout = { .bus_mv = 9500, .current_ma = 100,
				      .state = POWER_BROWNOUT };

	dispenser_fsm_process_power_evt(&brownout);
	zassert_equal(dispenser_fsm_get_state(), FSM_POWER_SAFE_UNLOCK);
	zassert_false(solenoid_lock_is_locked());
}

ZTEST(smart_med_suite, test_auth_requires_pending_dose)
{
	struct med_cmd_evt home = { .cmd = MED_CMD_HOME, .target_slot = 0 };
	struct auth_evt ok_auth = { .method = AUTH_METHOD_RFID, .finger_id = 0,
				    .granted = true };

	dispenser_fsm_process_cmd_evt(&home);
	zassert_equal(dispenser_fsm_get_state(), FSM_IDLE_LOCKED);

	/* A valid tag while idle must not dispense anything. */
	dispenser_fsm_process_auth_evt(&ok_auth);
	zassert_equal(dispenser_fsm_get_state(), FSM_IDLE_LOCKED);
	zassert_true(solenoid_lock_is_locked());
	zassert_equal(stepper_glide_current_slot(), 0);
}

ZTEST(smart_med_suite, test_unlock_window_expiry_before_door_opens)
{
	struct med_cmd_evt home = { .cmd = MED_CMD_HOME, .target_slot = 0 };
	struct med_cmd_evt req = { .cmd = MED_CMD_REQUEST_DOSE, .target_slot = 2 };
	struct auth_evt ok_auth = { .method = AUTH_METHOD_BIOMETRIC, .finger_id = 1,
				    .granted = true };

	dispenser_fsm_process_cmd_evt(&home);
	dispenser_fsm_process_cmd_evt(&req);
	dispenser_fsm_process_auth_evt(&ok_auth);
	zassert_equal(dispenser_fsm_get_state(), FSM_UNLOCKED_READY);
	zassert_false(solenoid_lock_is_locked());

	/* Solenoid pulse ends without the door being opened. */
	solenoid_lock_sim_cutoff();
	zassert_true(solenoid_lock_is_locked());
	dispenser_fsm_tick();
	zassert_equal(dispenser_fsm_get_state(), FSM_IDLE_LOCKED);
}

ZTEST(smart_med_suite, test_power_safe_recovers_when_door_closes)
{
	struct med_cmd_evt home = { .cmd = MED_CMD_HOME, .target_slot = 0 };
	struct power_evt brownout = { .bus_mv = 9500, .current_ma = 100,
				      .state = POWER_BROWNOUT };
	struct power_evt recovered = { .bus_mv = 12000, .current_ma = 120,
				       .state = POWER_OK };

	dispenser_fsm_process_cmd_evt(&home);
	dispenser_fsm_process_power_evt(&brownout);
	zassert_equal(dispenser_fsm_get_state(), FSM_POWER_SAFE_UNLOCK);

	/* Power returns while the door is still open: no new event later. */
	solenoid_lock_sim_set_door(true);
	dispenser_fsm_process_power_evt(&recovered);
	zassert_equal(dispenser_fsm_get_state(), FSM_POWER_SAFE_UNLOCK);

	/* Tick must complete the relock once the door closes. */
	solenoid_lock_sim_set_door(false);
	dispenser_fsm_tick();
	zassert_equal(dispenser_fsm_get_state(), FSM_IDLE_LOCKED);
	zassert_true(solenoid_lock_is_locked());
}

ZTEST(smart_med_suite, test_mqtt_json_formatting)
{
	char buf[256];
	struct telemetry_evt tel = {
		.fsm_state = FSM_UNLOCKED_READY,
		.current_slot = 4,
		.locked = false,
		.door_open = true,
		.smartplug_on = true,
		.bus_mv = 11950,
		.current_ma = 420,
	};

	int len = med_mqtt_format_telemetry_json(&tel, buf, sizeof(buf));

	zassert_true(len > 0, "Telemetry JSON formatting failed");
	zassert_not_null(strstr(buf, "\"state\":\"UNLOCKED_READY\""), "Missing state");
	zassert_not_null(strstr(buf, "\"slot\":4"), "Missing slot");
	zassert_not_null(strstr(buf, "\"smartplug\":\"ON\""), "Missing smartplug ON");
}

ZTEST(smart_med_suite, test_mqtt_command_parser)
{
	struct med_cmd_evt cmd;

	zassert_ok(med_mqtt_parse_cmd("home", strlen("home"), &cmd));
	zassert_equal(cmd.cmd, MED_CMD_HOME);

	zassert_ok(med_mqtt_parse_cmd("relock", strlen("relock"), &cmd));
	zassert_equal(cmd.cmd, MED_CMD_RELOCK);

	zassert_ok(med_mqtt_parse_cmd("{\"cmd\":\"dose\",\"slot\":3}",
				      strlen("{\"cmd\":\"dose\",\"slot\":3}"), &cmd));
	zassert_equal(cmd.cmd, MED_CMD_REQUEST_DOSE);
	zassert_equal(cmd.target_slot, 3);

	/* Whitespace inside the JSON object must be tolerated. */
	zassert_ok(med_mqtt_parse_cmd("{\"cmd\": \"dose\", \"slot\": 5 }",
				      strlen("{\"cmd\": \"dose\", \"slot\": 5 }"), &cmd));
	zassert_equal(cmd.target_slot, 5);

	/* Remote unlock is opt-in and off by default. */
	zassert_equal(med_mqtt_parse_cmd("unlock", strlen("unlock"), &cmd), -EPERM);
	zassert_equal(med_mqtt_parse_cmd("{\"cmd\":\"unlock\"}",
					 strlen("{\"cmd\":\"unlock\"}"), &cmd), -EPERM);

	zassert_equal(med_mqtt_parse_cmd("bogus", strlen("bogus"), &cmd), -EINVAL);
	zassert_equal(med_mqtt_parse_cmd("{\"cmd\":\"dose\",\"slot\":99}",
					 strlen("{\"cmd\":\"dose\",\"slot\":99}"), &cmd),
		      -EINVAL);
}

ZTEST_SUITE(smart_med_suite, NULL, suite_setup, test_before, NULL, NULL);
