/*
 * fc_comm.h
 *
 *  Created on: 24 Tem 2026
 *      Author: BURHAN ULUSU
 */

#ifndef INC_FC_COMM_H_
#define INC_FC_COMM_H_

#include <stdint.h>
#include "stm32f4xx_hal.h" // UART handle için gerekli
#include "mavlink/common/mavlink.h" // Kendi projendeki MAVLink klasör yoluna göre gerekirse düzelt

// F405'ten (ArduPilot) MAVLink ile gelen veriler
extern float fc_gps_lat;
extern float fc_gps_lon;
extern float fc_gps_alt;
extern float fc_vertical_speed; // Şimdilik F405'ten alınacak iniş hızı
extern float fc_pitch;
extern float fc_roll;
extern float fc_yaw;
extern float fc_battery_voltage;
extern uint8_t fc_connected;
extern UART_HandleTypeDef huart1; // F405 ile haberleştiğimiz UART portu (senin konfigürasyonuna göre değişebilir)
extern uint32_t last_gps_time;

// Fonksiyon prototipi
void MAVLink_Parse_Char(uint8_t c);

// MAVLink TX Fonksiyonları
void FC_Send_MAVLink_Message(mavlink_message_t *msg);
void FC_Send_Command_Long(uint16_t command, float param1, float param2, float param3, float param4, float param5, float param6, float param7);
void FC_Set_Servo(uint8_t servo_no, uint16_t pwm_value);
void FC_Send_Velocity_Target_NED(float vx, float vy, float vz, float yaw_rad);

#endif /* INC_FC_COMM_H_ */
