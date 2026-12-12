/*
 * SPDX-License-Identifier: Apache-2.0
 * MOSFET 12V Solenoid Lock Implementation with Thermal Cutoff & Anti-Lockout Guard
 */

#include <zephyr/kernel.h>
#include <zephyr/sys/atomic.h>
#include <zephyr/drivers/gpio.h>
#include <zephyr/logging/log.h>

#include "solenoid_lock.h"
#include "power_guard.h"

LOG_MODULE_REGISTER(solenoid_lock, LOG_LEVEL_INF);

/* Written from the timer expiry (ISR context) and the FSM thread. */
static atomic_t locked_state = ATOMIC_INIT(1);
static bool sim_door_open;

#if !IS_ENABLED(CONFIG_MED_SIM_MOCK_PERIPHERALS) && DT_NODE_HAS_PROP(DT_PATH(zephyr_user), solenoid_gpios)
static const struct gpio_dt_spec solenoid_gpio =
	GPIO_DT_SPEC_GET(DT_PATH(zephyr_user), solenoid_gpios);
static const struct gpio_dt_spec door_reed_gpio =
	GPIO_DT_SPEC_GET(DT_PATH(zephyr_user), door_reed_gpios);
#endif

static void solenoid_cutoff_expiry(struct k_timer *timer)
{
	ARG_UNUSED(timer);
#if !IS_ENABLED(CONFIG_MED_SIM_MOCK_PERIPHERALS) && DT_NODE_HAS_PROP(DT_PATH(zephyr_user), solenoid_gpios)
	gpio_pin_set_dt(&solenoid_gpio, 0);
#endif
	/* De-energized is the locked state. Keep telemetry and FSM in sync. */
	atomic_set(&locked_state, 1);
}

K_TIMER_DEFINE(solenoid_cutoff_timer, solenoid_cutoff_expiry, NULL);

int solenoid_lock_init(void)
{
#if !IS_ENABLED(CONFIG_MED_SIM_MOCK_PERIPHERALS) && DT_NODE_HAS_PROP(DT_PATH(zephyr_user), solenoid_gpios)
	int rc;

	if (!gpio_is_ready_dt(&solenoid_gpio) || !gpio_is_ready_dt(&door_reed_gpio)) {
		LOG_ERR("Solenoid or door reed GPIO not ready");
		return -ENODEV;
	}

	rc = gpio_pin_configure_dt(&solenoid_gpio, GPIO_OUTPUT_INACTIVE);
	if (rc < 0) {
		return rc;
	}

	rc = gpio_pin_configure_dt(&door_reed_gpio, GPIO_INPUT);
	if (rc < 0) {
		return rc;
	}
#endif
	k_timer_stop(&solenoid_cutoff_timer);
	atomic_set(&locked_state, 1);
	LOG_INF("Solenoid lock initialized (max energize %d ms)", CONFIG_MED_SOLENOID_MAX_ON_MS);
	return 0;
}

int solenoid_lock_pulse_unlock(void)
{
	/* Note: unlocking IS allowed during brownout (anti-lockout fail-safe!) */
#if !IS_ENABLED(CONFIG_MED_SIM_MOCK_PERIPHERALS) && DT_NODE_HAS_PROP(DT_PATH(zephyr_user), solenoid_gpios)
	gpio_pin_set_dt(&solenoid_gpio, 1);
#endif
	atomic_set(&locked_state, 0);
	k_timer_start(&solenoid_cutoff_timer, K_MSEC(CONFIG_MED_SOLENOID_MAX_ON_MS), K_NO_WAIT);
	LOG_INF("Solenoid MOSFET energized -> UNLOCKED");
	return 0;
}

void solenoid_lock_engage(void)
{
	if (!power_guard_is_safe()) {
		LOG_WRN("Anti-lockout guard: refusing to engage lock during power fault");
		return;
	}

	k_timer_stop(&solenoid_cutoff_timer);
#if !IS_ENABLED(CONFIG_MED_SIM_MOCK_PERIPHERALS) && DT_NODE_HAS_PROP(DT_PATH(zephyr_user), solenoid_gpios)
	gpio_pin_set_dt(&solenoid_gpio, 0);
#endif
	atomic_set(&locked_state, 1);
	LOG_INF("Solenoid de-energized -> LOCKED");
}

bool solenoid_lock_is_locked(void)
{
	return atomic_get(&locked_state) != 0;
}

bool solenoid_lock_is_door_open(void)
{
#if !IS_ENABLED(CONFIG_MED_SIM_MOCK_PERIPHERALS) && DT_NODE_HAS_PROP(DT_PATH(zephyr_user), door_reed_gpios)
	/* Reed switch is active-low when door is closed -> !active means open */
	return gpio_pin_get_dt(&door_reed_gpio) == 0;
#else
	return sim_door_open;
#endif
}

void solenoid_lock_sim_set_door(bool open)
{
	sim_door_open = open;
}

void solenoid_lock_sim_cutoff(void)
{
	k_timer_stop(&solenoid_cutoff_timer);
	atomic_set(&locked_state, 1);
}
