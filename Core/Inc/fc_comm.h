/*
 * fc_comm.h
 *
 *  Created on: 24 Tem 2026
 *      Author: BURHAN ULUSU
 */

#ifndef INC_FC_COMM_H_
#define INC_FC_COMM_H_

#include <stdint.h>

// F405'ten (ArduPilot) MAVLink ile gelen veriler
extern float fc_gps_lat;
extern float fc_gps_lon;
extern float fc_gps_alt;
extern uint8_t fc_connected;

// Fonksiyon prototipi
void MAVLink_Parse_Char(uint8_t c);

#endif /* INC_FC_COMM_H_ */
