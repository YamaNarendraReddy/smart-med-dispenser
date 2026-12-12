/*
 * SPDX-License-Identifier: Apache-2.0
 * Stepper Glide Implementation using Zephyr stepper_ctrl API
 */

#include <zephyr/kernel.h>
#include <zephyr/device.h>
#include <zephyr/drivers/gpio.h>
#include <zephyr/drivers/stepper/stepper_ctrl.h>
#include <zephyr/logging/log.h>

#include "stepper_glide.h"

LOG_MODULE_REGISTER(stepper_glide, LOG_LEVEL_INF);

static uint8_t current_slot;
static bool homed;
static K_SEM_DEFINE(move_done_sem, 0, 1);

#if !IS_ENABLED(CONFIG_MED_SIM_MOCK_PERIPHERALS) && DT_HAS_ALIAS(stepper_glide)
static const struct device *const stepper_dev = DEVICE_DT_GET(DT_ALIAS(stepper_glide));
static const struct gpio_dt_spec stepper_en_gpio =
	GPIO_DT_SPEC_GET(DT_PATH(zephyr_user), stepper_en_gpios);
static const struct gpio_dt_spec home_sw_gpio =
	GPIO_DT_SPEC_GET(DT_PATH(zephyr_user), home_sw_gpios);

static void stepper_event_cb(const struct device *dev, const enum stepper_ctrl_event event,
			     void *user_data)
{
	ARG_UNUSED(dev);
	ARG_UNUSED(user_data);

	if (event == STEPPER_CTRL_EVENT_STEPS_COMPLETED || event == STEPPER_CTRL_EVENT_STOPPED) {
		k_sem_give(&move_done_sem);
	}
}

static void driver_set_enabled(bool en)
{
	gpio_pin_set_dt(&stepper_en_gpio, en ? 1 : 0);
}
#endif

int stepper_glide_init(void)
{
#if !IS_ENABLED(CONFIG_MED_SIM_MOCK_PERIPHERALS) && DT_HAS_ALIAS(stepper_glide)
	int rc;

	if (!device_is_ready(stepper_dev)) {
		LOG_ERR("Stepper controller device not ready");
		return -ENODEV;
	}

	if (!gpio_is_ready_dt(&stepper_en_gpio) || !gpio_is_ready_dt(&home_sw_gpio)) {
		LOG_ERR("Stepper EN or home switch GPIO not ready");
		return -ENODEV;
	}

	rc = gpio_pin_configure_dt(&stepper_en_gpio, GPIO_OUTPUT_INACTIVE);
	if (rc < 0) {
		return rc;
	}

	rc = gpio_pin_configure_dt(&home_sw_gpio, GPIO_INPUT);
	if (rc < 0) {
		return rc;
	}

	rc = stepper_ctrl_set_event_cb(stepper_dev, stepper_event_cb, NULL);
	if (rc < 0) {
		return rc;
	}

	rc = stepper_ctrl_set_microstep_interval(stepper_dev,
						 (uint64_t)CONFIG_MED_STEP_INTERVAL_US * 1000ULL);
	if (rc < 0) {
		return rc;
	}
#endif
	current_slot = 0;
	homed = false;
	LOG_INF("Stepper glide initialized (%d slots, %d steps/slot)",
		CONFIG_MED_NUM_SLOTS, CONFIG_MED_STEPS_PER_SLOT);
	return 0;
}

int stepper_glide_home(void)
{
#if IS_ENABLED(CONFIG_MED_SIM_MOCK_PERIPHERALS) || !DT_HAS_ALIAS(stepper_glide)
	k_msleep(20);
	current_slot = 0;
	homed = true;
	LOG_INF("[SIM] Stepper homed to slot 0");
	return 0;
#else
	const int32_t chunk = CONFIG_MED_HOME_CHUNK_STEPS;
	const int32_t max_home_steps = (CONFIG_MED_NUM_SLOTS + 1) * CONFIG_MED_STEPS_PER_SLOT;
	/* Nominal chunk time plus margin; only hit when a step event is lost. */
	const k_timeout_t chunk_timeout =
		K_MSEC((chunk * CONFIG_MED_STEP_INTERVAL_US) / 1000 + 250);
	int32_t steps_taken = 0;
	int rc = 0;

	driver_set_enabled(true);
	k_msleep(5);

	while (gpio_pin_get_dt(&home_sw_gpio) == 0 && steps_taken < max_home_steps) {
		k_sem_reset(&move_done_sem);
		rc = stepper_ctrl_move_by(stepper_dev, -chunk);
		if (rc < 0) {
			break;
		}
		if (k_sem_take(&move_done_sem, chunk_timeout) < 0) {
			rc = -ETIMEDOUT;
			break;
		}
		steps_taken += chunk;
	}

	if (rc == 0 && gpio_pin_get_dt(&home_sw_gpio) == 1) {
		stepper_ctrl_set_reference_position(stepper_dev, 0);
		current_slot = 0;
		homed = true;
		LOG_INF("Stepper homed in %d steps", steps_taken);
	} else if (rc == 0) {
		rc = -ETIMEDOUT;
		LOG_ERR("Homing failed: limit switch not reached within %d steps", max_home_steps);
	}

	driver_set_enabled(false);
	return rc;
#endif
}

int stepper_glide_goto_slot(uint8_t slot)
{
	if (slot >= CONFIG_MED_NUM_SLOTS) {
		return -EINVAL;
	}

	if (!homed) {
		int rc = stepper_glide_home();
		if (rc < 0) {
			return rc;
		}
	}

#if IS_ENABLED(CONFIG_MED_SIM_MOCK_PERIPHERALS) || !DT_HAS_ALIAS(stepper_glide)
	k_msleep(15);
	current_slot = slot;
	LOG_INF("[SIM] Stepper moved to slot %u", slot);
	return 0;
#else
	int32_t target_pos = (int32_t)slot * CONFIG_MED_STEPS_PER_SLOT;
	int rc;

	driver_set_enabled(true);
	k_msleep(5);
	k_sem_reset(&move_done_sem);

	rc = stepper_ctrl_move_to(stepper_dev, target_pos);
	if (rc == 0) {
		if (k_sem_take(&move_done_sem, K_SECONDS(15)) < 0) {
			stepper_ctrl_stop(stepper_dev);
			rc = -ETIMEDOUT;
		} else {
			current_slot = slot;
			LOG_INF("Stepper reached slot %u (pos %d)", slot, target_pos);
		}
	}

	driver_set_enabled(false);
	return rc;
#endif
}

uint8_t stepper_glide_current_slot(void)
{
	return current_slot;
}

bool stepper_glide_is_homed(void)
{
	return homed;
}
