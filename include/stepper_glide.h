/*
 * SPDX-License-Identifier: Apache-2.0
 * Stepper Glide Carousel Controller (TMC2209 / DRV8825 STEP/DIR)
 */

#ifndef STEPPER_GLIDE_H_
#define STEPPER_GLIDE_H_

#include <stdint.h>
#include <stdbool.h>

#ifdef __cplusplus
extern "C" {
#endif

int stepper_glide_init(void);
int stepper_glide_home(void);
int stepper_glide_goto_slot(uint8_t slot);
uint8_t stepper_glide_current_slot(void);
bool stepper_glide_is_homed(void);

#ifdef __cplusplus
}
#endif

#endif /* STEPPER_GLIDE_H_ */
