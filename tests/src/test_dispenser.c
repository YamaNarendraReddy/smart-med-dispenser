/*
 * SPDX-License-Identifier: Apache-2.0
 * ztest Unit Tests for Smart Med Dispenser
 */

#include <string.h>
#include <zephyr/ztest.h>

#include "med_events.h"
#include "power_guard.h"
#include "solenoid_lock.h"
#include "stepper_glide.h"
#include "dispenser_fsm.h"
#include "med_mqtt.h"

ZTEST(smart_med_suite, test_power_guard_brownout_and_recovery)
{
	power_guard_init();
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
	power_guard_sim_inject(12000, 120);
	power_guard_poll_once();
	solenoid_lock_init();
	stepper_glide_init();
	solenoid_lock_sim_set_door(false);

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
	struct auth_evt ok_auth = { .method = AUTH_METHOD_BIOMETRIC, .finger_id = 1, .granted = true };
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
	struct power_evt brownout = { .bus_mv = 9500, .current_ma = 100, .state = POWER_BROWNOUT };
	dispenser_fsm_process_power_evt(&brownout);
	zassert_equal(dispenser_fsm_get_state(), FSM_POWER_SAFE_UNLOCK);
	zassert_false(solenoid_lock_is_locked());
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

ZTEST_SUITE(smart_med_suite, NULL, NULL, NULL, NULL, NULL);
