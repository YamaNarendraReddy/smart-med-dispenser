/*
 * SPDX-License-Identifier: Apache-2.0
 * INA219 Anti-Lockout Power Guard Implementation
 */

#include <zephyr/kernel.h>
#include <zephyr/device.h>
#include <zephyr/drivers/sensor.h>
#include <zephyr/logging/log.h>

#include "power_guard.h"

LOG_MODULE_REGISTER(power_guard, LOG_LEVEL_INF);

#define FAULT_DEBOUNCE_SAMPLES 3

static struct power_evt latest_evt = {
	.bus_mv = 0,
	.current_ma = 0,
	.power_mw = 0,
	.state = POWER_UNKNOWN,
};

static struct k_mutex pwr_lock;
static uint8_t brownout_cnt;
static uint8_t overcurrent_cnt;

static int32_t sim_bus_mv = 12000;
static int32_t sim_current_ma = 120;

#if !IS_ENABLED(CONFIG_MED_SIM_MOCK_PERIPHERALS) && DT_HAS_COMPAT_STATUS_OKAY(ti_ina219)
static const struct device *const ina219_dev = DEVICE_DT_GET_ONE(ti_ina219);
#endif

static int read_ina219_sample(int32_t *bus_mv, int32_t *current_ma, int32_t *power_mw)
{
#if IS_ENABLED(CONFIG_MED_SIM_MOCK_PERIPHERALS) || !DT_HAS_COMPAT_STATUS_OKAY(ti_ina219)
	*bus_mv = sim_bus_mv;
	*current_ma = sim_current_ma;
	*power_mw = (sim_bus_mv * sim_current_ma) / 1000;
	return 0;
#else
	struct sensor_value v_bus, i_bus, p_bus;
	int rc;

	if (!device_is_ready(ina219_dev)) {
		return -ENODEV;
	}

	rc = sensor_sample_fetch(ina219_dev);
	if (rc < 0) {
		return rc;
	}

	sensor_channel_get(ina219_dev, SENSOR_CHAN_VOLTAGE, &v_bus);
	sensor_channel_get(ina219_dev, SENSOR_CHAN_CURRENT, &i_bus);
	sensor_channel_get(ina219_dev, SENSOR_CHAN_POWER, &p_bus);

	*bus_mv = (int32_t)(sensor_value_to_milli(&v_bus));
	*current_ma = (int32_t)(sensor_value_to_milli(&i_bus));
	*power_mw = (int32_t)(sensor_value_to_milli(&p_bus));
	return 0;
#endif
}

void power_guard_sim_inject(int32_t bus_mv, int32_t current_ma)
{
	k_mutex_lock(&pwr_lock, K_FOREVER);
	sim_bus_mv = bus_mv;
	sim_current_ma = current_ma;
	k_mutex_unlock(&pwr_lock);
}

void power_guard_poll_once(void)
{
	int32_t bus_mv = 0, current_ma = 0, power_mw = 0;
	enum power_state next_state = POWER_OK;
	enum power_state prev_state;
	struct power_evt evt;

	if (read_ina219_sample(&bus_mv, &current_ma, &power_mw) < 0) {
		LOG_ERR("INA219 sample failed; triggering fail-safe brownout");
		bus_mv = 0;
		next_state = POWER_BROWNOUT;
		goto publish;
	}

	if (bus_mv < CONFIG_MED_BROWNOUT_MV) {
		if (brownout_cnt < FAULT_DEBOUNCE_SAMPLES) {
			brownout_cnt++;
		}
	} else {
		brownout_cnt = 0;
	}

	if (current_ma > CONFIG_MED_OVERCURRENT_MA) {
		if (overcurrent_cnt < FAULT_DEBOUNCE_SAMPLES) {
			overcurrent_cnt++;
		}
	} else {
		overcurrent_cnt = 0;
	}

	if (brownout_cnt >= FAULT_DEBOUNCE_SAMPLES) {
		next_state = POWER_BROWNOUT;
	} else if (overcurrent_cnt >= FAULT_DEBOUNCE_SAMPLES) {
		next_state = POWER_OVERCURRENT;
	}

publish:
	k_mutex_lock(&pwr_lock, K_FOREVER);
	prev_state = latest_evt.state;
	latest_evt.bus_mv = bus_mv;
	latest_evt.current_ma = current_ma;
	latest_evt.power_mw = power_mw;
	latest_evt.state = next_state;
	evt = latest_evt;
	k_mutex_unlock(&pwr_lock);

	if (next_state != prev_state) {
		LOG_WRN("Power state transition: %s -> %s (%d mV, %d mA)",
			med_power_state_str(prev_state),
			med_power_state_str(next_state),
			bus_mv, current_ma);
		zbus_chan_pub(&power_evt_chan, &evt, K_MSEC(50));
	}
}

static void power_guard_thread_fn(void *p1, void *p2, void *p3)
{
	ARG_UNUSED(p1);
	ARG_UNUSED(p2);
	ARG_UNUSED(p3);

	while (1) {
		power_guard_poll_once();
		k_msleep(CONFIG_MED_POWER_POLL_MS);
	}
}

K_THREAD_DEFINE(power_guard_tid, 1536, power_guard_thread_fn, NULL, NULL, NULL, 5, 0, K_TICKS_FOREVER);

int power_guard_init(void)
{
	k_mutex_init(&pwr_lock);
	brownout_cnt = 0;
	overcurrent_cnt = 0;

#if !IS_ENABLED(CONFIG_MED_SIM_MOCK_PERIPHERALS) && DT_HAS_COMPAT_STATUS_OKAY(ti_ina219)
	if (!device_is_ready(ina219_dev)) {
		LOG_ERR("INA219 device not ready; latching power state UNKNOWN");
		latest_evt.state = POWER_UNKNOWN;
		/* Fail-safe: the FSM will refuse to lock with an unknown rail. */
		return -ENODEV;
	}
#endif
	/* Take one synchronous sample so the FSM never starts on a stale OK. */
	power_guard_poll_once();
	k_thread_start(power_guard_tid);
	LOG_INF("Power guard initialized (brownout < %d mV, overcurrent > %d mA)",
		CONFIG_MED_BROWNOUT_MV, CONFIG_MED_OVERCURRENT_MA);
	return 0;
}

bool power_guard_is_safe(void)
{
	bool safe;

	k_mutex_lock(&pwr_lock, K_FOREVER);
	safe = (latest_evt.state == POWER_OK);
	k_mutex_unlock(&pwr_lock);
	return safe;
}

struct power_evt power_guard_get_latest(void)
{
	struct power_evt copy;

	k_mutex_lock(&pwr_lock, K_FOREVER);
	copy = latest_evt;
	k_mutex_unlock(&pwr_lock);
	return copy;
}
