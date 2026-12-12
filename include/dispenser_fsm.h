/*
 * SPDX-License-Identifier: Apache-2.0
 * Dispenser Finite State Machine
 */

#ifndef DISPENSER_FSM_H_
#define DISPENSER_FSM_H_

#include <stdint.h>
#include "med_events.h"

#ifdef __cplusplus
extern "C" {
#endif

int dispenser_fsm_init(void);
/* Reinitialize module state without starting the FSM thread (tests). */
void dispenser_fsm_reset(void);
enum med_fsm_state dispenser_fsm_get_state(void);
struct telemetry_evt dispenser_fsm_get_telemetry(void);

/* Exposed for deterministic ztest stepping */
void dispenser_fsm_process_power_evt(const struct power_evt *evt);
void dispenser_fsm_process_auth_evt(const struct auth_evt *evt);
void dispenser_fsm_process_cmd_evt(const struct med_cmd_evt *evt);
void dispenser_fsm_tick(void);

#ifdef __cplusplus
}
#endif

#endif /* DISPENSER_FSM_H_ */
