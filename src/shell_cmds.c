/*
 * SPDX-License-Identifier: Apache-2.0
 * Zephyr Shell Diagnostics & Simulation Injection Commands
 */

#include <errno.h>
#include <stdlib.h>
#include <zephyr/shell/shell.h>

#include "dispenser_fsm.h"
#include "power_guard.h"
#include "med_auth.h"
#include "solenoid_lock.h"

static int parse_long(const char *str, long min, long max, long *out)
{
	char *end;
	long value;

	errno = 0;
	value = strtol(str, &end, 10);
	if (errno != 0 || end == str || *end != '\0' || value < min || value > max) {
		return -EINVAL;
	}

	*out = value;
	return 0;
}

static int cmd_med_status(const struct shell *sh, size_t argc, char **argv)
{
	ARG_UNUSED(argc);
	ARG_UNUSED(argv);
	struct telemetry_evt tel = dispenser_fsm_get_telemetry();
	struct power_evt pwr = power_guard_get_latest();

	shell_print(sh, "FSM State   : %s", med_fsm_state_str(tel.fsm_state));
	shell_print(sh, "Slot        : %u / %d", tel.current_slot, CONFIG_MED_NUM_SLOTS - 1);
	shell_print(sh, "Locked      : %s", tel.locked ? "YES" : "NO");
	shell_print(sh, "Door Open   : %s", tel.door_open ? "YES" : "NO");
	shell_print(sh, "Smart-Plug  : %s", tel.smartplug_on ? "ON" : "OFF");
	shell_print(sh, "Power Rail  : %d mV, %d mA (%s)",
		    tel.bus_mv, tel.current_ma, med_power_state_str(pwr.state));
	return 0;
}

static int cmd_med_home(const struct shell *sh, size_t argc, char **argv)
{
	ARG_UNUSED(argc);
	ARG_UNUSED(argv);
	struct med_cmd_evt cmd = { .cmd = MED_CMD_HOME, .target_slot = 0 };

	zbus_chan_pub(&cmd_chan, &cmd, K_MSEC(50));
	shell_print(sh, "Homing requested");
	return 0;
}

static int cmd_med_dose(const struct shell *sh, size_t argc, char **argv)
{
	long slot;

	if (argc < 2) {
		shell_error(sh, "Usage: med dose <slot 0-%d>", CONFIG_MED_NUM_SLOTS - 1);
		return -EINVAL;
	}

	if (parse_long(argv[1], 0, CONFIG_MED_NUM_SLOTS - 1, &slot) < 0) {
		shell_error(sh, "Invalid slot '%s' (expected 0-%d)",
			    argv[1], CONFIG_MED_NUM_SLOTS - 1);
		return -EINVAL;
	}

	struct med_cmd_evt cmd = { .cmd = MED_CMD_REQUEST_DOSE,
				   .target_slot = (uint8_t)slot };

	zbus_chan_pub(&cmd_chan, &cmd, K_MSEC(50));
	shell_print(sh, "Dose requested for slot %ld (waiting for auth)", slot);
	return 0;
}

static int cmd_med_unlock(const struct shell *sh, size_t argc, char **argv)
{
	ARG_UNUSED(argc);
	ARG_UNUSED(argv);
	struct med_cmd_evt cmd = { .cmd = MED_CMD_EMERGENCY_UNLOCK, .target_slot = 0 };

	zbus_chan_pub(&cmd_chan, &cmd, K_MSEC(50));
	shell_print(sh, "Emergency unlock triggered from local console");
	return 0;
}

static int cmd_med_relock(const struct shell *sh, size_t argc, char **argv)
{
	ARG_UNUSED(argc);
	ARG_UNUSED(argv);
	struct med_cmd_evt cmd = { .cmd = MED_CMD_RELOCK, .target_slot = 0 };

	zbus_chan_pub(&cmd_chan, &cmd, K_MSEC(50));
	shell_print(sh, "Relock requested");
	return 0;
}

static int cmd_med_power_sim(const struct shell *sh, size_t argc, char **argv)
{
#if !IS_ENABLED(CONFIG_MED_SHELL_SIM_COMMANDS)
	ARG_UNUSED(argc);
	ARG_UNUSED(argv);
	shell_error(sh, "Simulation commands disabled (CONFIG_MED_SHELL_SIM_COMMANDS)");
	return -ENOTSUP;
#else
	long mv, ma;

	if (argc < 3) {
		shell_error(sh, "Usage: med power <bus_mv> <current_ma>");
		return -EINVAL;
	}

	if (parse_long(argv[1], 0, 30000, &mv) < 0 ||
	    parse_long(argv[2], 0, 20000, &ma) < 0) {
		shell_error(sh, "Invalid power sample");
		return -EINVAL;
	}

	power_guard_sim_inject((int32_t)mv, (int32_t)ma);
	shell_print(sh, "Injected power sample: %ld mV, %ld mA", mv, ma);
	return 0;
#endif
}

static int cmd_med_auth_rfid(const struct shell *sh, size_t argc, char **argv)
{
#if !IS_ENABLED(CONFIG_MED_SHELL_SIM_COMMANDS)
	ARG_UNUSED(argc);
	ARG_UNUSED(argv);
	shell_error(sh, "Simulation commands disabled (CONFIG_MED_SHELL_SIM_COMMANDS)");
	return -ENOTSUP;
#else
	ARG_UNUSED(argc);
	ARG_UNUSED(argv);
	const uint8_t demo_uid[4] = { 0xDE, 0xAD, 0xBE, 0xEF };

	auth_sim_trigger_rfid(demo_uid, sizeof(demo_uid));
	shell_print(sh, "Simulated authorized RFID tag scan");
	return 0;
#endif
}

static int cmd_med_auth_bio(const struct shell *sh, size_t argc, char **argv)
{
#if !IS_ENABLED(CONFIG_MED_SHELL_SIM_COMMANDS)
	ARG_UNUSED(argc);
	ARG_UNUSED(argv);
	shell_error(sh, "Simulation commands disabled (CONFIG_MED_SHELL_SIM_COMMANDS)");
	return -ENOTSUP;
#else
	long fid = 1;

	if (argc >= 2 && parse_long(argv[1], 0, 0xFFFF, &fid) < 0) {
		shell_error(sh, "Invalid finger id '%s'", argv[1]);
		return -EINVAL;
	}

	auth_sim_trigger_biometric((uint16_t)fid);
	shell_print(sh, "Simulated biometric scan (finger_id=%ld)", fid);
	return 0;
#endif
}

SHELL_STATIC_SUBCMD_SET_CREATE(
	sub_med,
	SHELL_CMD(status, NULL, "Show dispenser status", cmd_med_status),
	SHELL_CMD(home, NULL, "Home stepper carousel", cmd_med_home),
	SHELL_CMD(dose, NULL, "Request dose: med dose <slot>", cmd_med_dose),
	SHELL_CMD(unlock, NULL, "Emergency solenoid unlock", cmd_med_unlock),
	SHELL_CMD(relock, NULL, "Relock the dispenser", cmd_med_relock),
	SHELL_CMD(power, NULL, "Inject sim power: med power <mv> <ma>", cmd_med_power_sim),
	SHELL_CMD(rfid, NULL, "Simulate authorized RFID scan", cmd_med_auth_rfid),
	SHELL_CMD(bio, NULL, "Simulate biometric scan: med bio [id]", cmd_med_auth_bio),
	SHELL_SUBCMD_SET_END
);

SHELL_CMD_REGISTER(med, &sub_med, "Smart Med Dispenser commands", NULL);
