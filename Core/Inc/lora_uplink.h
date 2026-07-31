/*
 * lora_uplink.h
 *
 *  Created on: 31 Tem 2026
 *      Author: BURHAN ULUSU
 */

#ifndef INC_LORA_UPLINK_H_
#define INC_LORA_UPLINK_H_

#include "stm32f4xx_hal.h"
#include <stdint.h>
#include <stdbool.h>

// --- Python İstasyonu İle Aynı Protokol Sabitleri ---
#define UPLINK_SYNC1       0xAA
#define UPLINK_SYNC2       0x55
#define UPLINK_TERMINATOR  0xEF

#define OPCODE_SEPARATION  0x10
#define OPCODE_PARACHUTE   0x20
#define OPCODE_IOT         0x30

// Başlatma ve Ayrıştırma Fonksiyonları
void LoRa_Uplink_Init(UART_HandleTypeDef *huart);
void LoRa_Parse_Byte(uint8_t byte);


#endif /* INC_LORA_UPLINK_H_ */
