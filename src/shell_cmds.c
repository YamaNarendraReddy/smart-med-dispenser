/*
 * SPDX-License-Identifier: Apache-2.0
 * Zephyr Shell Diagnostics & Simulation Injection Commands
 */

#include <stdlib.h>
#include <zephyr/shell/shell.h>

#include "dispenser_fsm.h"
#include "power_guard.h"
#include "med_auth.h"
#include "solenoid_lock.h"

static int cmd_med_status(const struct shell *sh, size_t argc, char **argv)
{
	ARG_UNUSED(argc);
	ARG_UNUSED(argv);
	struct telemetry_evt tel = dispenser_fsm_get_telemetry();

	shell_print(sh, "FSM State   : %s", med_fsm_state_str(tel.fsm_state));
	shell_print(sh, "Slot        : %u / %d", tel.current_slot, CONFIG_MED_NUM_SLOTS - 1);
	shell_print(sh, "Locked      : %s", tel.locked ? "YES" : "NO");
	shell_print(sh, "Door Open   : %s", tel.door_open ? "YES" : "NO");
	shell_print(sh, "Smart-Plug  : %s", tel.smartplug_on ? "ON" : "OFF");
	shell_print(sh, "Power Rail  : %d mV, %d mA", tel.bus_mv, tel.current_ma);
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
	if (argc < 2) {
		shell_error(sh, "Usage: med dose <slot>");
		return -EINVAL;
	}

	uint8_t slot = (uint8_t)atoi(argv[1]);
	struct med_cmd_evt cmd = { .cmd = MED_CMD_REQUEST_DOSE, .target_slot = slot };

	zbus_chan_pub(&cmd_chan, &cmd, K_MSEC(50));
	shell_print(sh, "Dose requested for slot %u (waiting for auth)", slot);
	return 0;
}

static int cmd_med_unlock(const struct shell *sh, size_t argc, char **argv)
{
	ARG_UNUSED(argc);
	ARG_UNUSED(argv);
	struct med_cmd_evt cmd = { .cmd = MED_CMD_EMERGENCY_UNLOCK, .target_slot = 0 };

	zbus_chan_pub(&cmd_chan, &cmd, K_MSEC(50));
	shell_print(sh, "Emergency unlock triggered");
	return 0;
}

static int cmd_med_power_sim(const struct shell *sh, size_t argc, char **argv)
{
	if (argc < 3) {
		shell_error(sh, "Usage: med power <bus_mv> <current_ma>");
		return -EINVAL;
	}

	int32_t mv = atoi(argv[1]);
	int32_t ma = atoi(argv[2]);

	power_guard_sim_inject(mv, ma);
	shell_print(sh, "Injected power sample: %d mV, %d mA", mv, ma);
	return 0;
}

static int cmd_med_auth_rfid(const struct shell *sh, size_t argc, char **argv)
{
	ARG_UNUSED(argc);
	ARG_UNUSED(argv);
	const uint8_t demo_uid[4] = { 0xDE, 0xAD, 0xBE, 0xEF };

	auth_sim_trigger_rfid(demo_uid, sizeof(demo_uid));
	shell_print(sh, "Simulated authorized RFID tag scan");
	return 0;
}

static int cmd_med_auth_bio(const struct shell *sh, size_t argc, char **argv)
{
	uint16_t fid = (argc >= 2) ? (uint16_t)atoi(argv[1]) : 1;

	auth_sim_trigger_biometric(fid);
	shell_print(sh, "Simulated biometric scan (finger_id=%u)", fid);
	return 0;
}

SHELL_STATIC_SUBCMD_SET_CREATE(
	sub_med,
	SHELL_CMD(status, NULL, "Show dispenser status", cmd_med_status),
	SHELL_CMD(home, NULL, "Home stepper carousel", cmd_med_home),
	SHELL_CMD(dose, NULL, "Request dose: med dose <slot>", cmd_med_dose),
	SHELL_CMD(unlock, NULL, "Emergency solenoid unlock", cmd_med_unlock),
	SHELL_CMD(power, NULL, "Inject sim power: med power <mv> <ma>", cmd_med_power_sim),
	SHELL_CMD(rfid, NULL, "Simulate authorized RFID scan", cmd_med_auth_rfid),
	SHELL_CMD(bio, NULL, "Simulate biometric scan: med bio [id]", cmd_med_auth_bio),
	SHELL_SUBCMD_SET_END
);

SHELL_CMD_REGISTER(med, &sub_med, "Smart Med Dispenser commands", NULL);
