/*
 * SPDX-License-Identifier: Apache-2.0
 * RFID (MFRC522 SPI) & Biometric (AS608/R307 UART) Authentication
 */

#ifndef MED_AUTH_H_
#define MED_AUTH_H_

#include <stdint.h>
#include <stdbool.h>
#include "med_events.h"

#ifdef __cplusplus
extern "C" {
#endif

int auth_rfid_init(void);
int auth_biometric_init(void);

/* Simulation / shell injection helpers */
void auth_sim_trigger_rfid(const uint8_t *uid, uint8_t len);
void auth_sim_trigger_biometric(uint16_t finger_id);

#ifdef __cplusplus
}
#endif

#endif /* MED_AUTH_H_ */
