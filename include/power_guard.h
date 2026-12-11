/*
 * SPDX-License-Identifier: Apache-2.0
 * INA219 Anti-Lockout Power Guard
 */

#ifndef POWER_GUARD_H_
#define POWER_GUARD_H_

#include <stdbool.h>
#include <stdint.h>
#include "med_events.h"

#ifdef __cplusplus
extern "C" {
#endif

int power_guard_init(void);
void power_guard_poll_once(void);
bool power_guard_is_safe(void);
struct power_evt power_guard_get_latest(void);

/* Inject simulated voltage/current (used when CONFIG_MED_SIM_MOCK_PERIPHERALS=y or in ztest) */
void power_guard_sim_inject(int32_t bus_mv, int32_t current_ma);

#ifdef __cplusplus
}
#endif

#endif /* POWER_GUARD_H_ */
