/*
 * SPDX-License-Identifier: Apache-2.0
 * Smart Med Dispenser — Main Entry Point
 */

#include <zephyr/kernel.h>
#include <zephyr/logging/log.h>

#include "power_guard.h"
#include "stepper_glide.h"
#include "solenoid_lock.h"
#include "med_auth.h"
#include "dispenser_fsm.h"
#include "med_mqtt.h"

LOG_MODULE_REGISTER(main, LOG_LEVEL_INF);

int main(void)
{
	LOG_INF("=== Smart Med Dispenser (Zephyr RTOS) Booting ===");

	if (power_guard_init() < 0) {
		LOG_ERR("Power guard init failed");
	}
	if (solenoid_lock_init() < 0) {
		LOG_ERR("Solenoid lock init failed");
	}
	if (stepper_glide_init() < 0) {
		LOG_ERR("Stepper glide init failed");
	}
	if (auth_rfid_init() < 0) {
		LOG_ERR("RFID auth init failed");
	}
	if (auth_biometric_init() < 0) {
		LOG_ERR("Biometric auth init failed");
	}

	dispenser_fsm_init();
	med_mqtt_init();

	LOG_INF("All subsystems initialized");
	return 0;
}
