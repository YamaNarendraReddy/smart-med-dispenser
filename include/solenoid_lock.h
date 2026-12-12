/*
 * SPDX-License-Identifier: Apache-2.0
 * MOSFET 12V Solenoid Lock + Door Reed Sensor Driver
 */

#ifndef SOLENOID_LOCK_H_
#define SOLENOID_LOCK_H_

#include <stdbool.h>

#ifdef __cplusplus
extern "C" {
#endif

int solenoid_lock_init(void);
int solenoid_lock_pulse_unlock(void);
void solenoid_lock_engage(void);
bool solenoid_lock_is_locked(void);
bool solenoid_lock_is_door_open(void);
void solenoid_lock_sim_set_door(bool open);
/* Simulate the thermal/pulse cutoff (tests). */
void solenoid_lock_sim_cutoff(void);

#ifdef __cplusplus
}
#endif

#endif /* SOLENOID_LOCK_H_ */
