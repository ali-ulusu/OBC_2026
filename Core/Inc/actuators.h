/*
 * actuators.h
 *
 *  Created on: 30 Tem 2026
 *      Author: BURHAN ULUSU
 */

#ifndef INC_ACTUATORS_H_
#define INC_ACTUATORS_H_


#include <stdint.h>
#include <stdbool.h>
#include <main.h>

void Actuators_Init(void);
void Actuators_Trigger_Separation(void);
void Actuators_Trigger_APAM(void);
void Actuators_Activate_SIGMA(void);
void Actuators_Stop_Motors(void);
void Actuators_Start_Buzzer(void);
void Actuators_Stop_Buzzer(void);
void Actuators_Trigger_SAW_Relay(bool state);


#endif /* INC_ACTUATORS_H_ */
