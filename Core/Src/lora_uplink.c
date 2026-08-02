/*
 * lora_uplink.c
 *
 *  Created on: 31 Tem 2026
 *      Author: BURHAN ULUSU
 */


#include "lora_uplink.h"
#include "actuators.h"
#include "state_machine.h"
#include "telemetry.h"
#include <string.h>

// 1 Baytlık Circular DMA Tamponu
uint8_t lora_rx_byte;
UART_HandleTypeDef *lora_uart;

// Ayrıştırıcı (Parser) Durumları
typedef enum {
    WAIT_SYNC1,
    WAIT_SYNC2,
    WAIT_OPCODE,
    WAIT_PAYLOAD,
    WAIT_CHECKSUM,
    WAIT_TERMINATOR
} ParserState_t;

static ParserState_t rx_state = WAIT_SYNC1;
static uint8_t current_opcode = 0;
static uint8_t payload_buffer[10];
static uint8_t payload_index = 0;
static uint8_t expected_payload_len = 0;
static uint8_t calculated_checksum = 0;

// DMA'yı başlatan ilk fonksiyon (main.c'de çağıracağız)
void LoRa_Uplink_Init(UART_HandleTypeDef *huart) {
    lora_uart = huart;
    // Sadece 1 baytlık çembersel (Circular) DMA başlatıyoruz
    HAL_UART_Receive_DMA(lora_uart, &lora_rx_byte, 1);
}

// Gelen her 1 bayt bu filtreden geçer (Gürültüye %100 dayanıklı)
void LoRa_Parse_Byte(uint8_t byte) {
    switch(rx_state) {

        case WAIT_SYNC1:
            if(byte == UPLINK_SYNC1) rx_state = WAIT_SYNC2;
            break;

        case WAIT_SYNC2:
            if(byte == UPLINK_SYNC2) rx_state = WAIT_OPCODE;
            else rx_state = WAIT_SYNC1; // Gürültüyse başa dön
            break;

        case WAIT_OPCODE:
            current_opcode = byte;
            calculated_checksum = byte; // XOR hesabı opcode ile başlar

            if(current_opcode == OPCODE_SEPARATION) {
                expected_payload_len = 0;
                rx_state = WAIT_CHECKSUM;
            }
            else if(current_opcode == OPCODE_PARACHUTE) {
                expected_payload_len = 0;
                rx_state = WAIT_CHECKSUM;
            }
            else if(current_opcode == OPCODE_IOT) {
                expected_payload_len = 6; // Örn: "2R0G1B"
                payload_index = 0;
                rx_state = WAIT_PAYLOAD;
            }
            else {
                rx_state = WAIT_SYNC1; // Bilinmeyen komut, paketi çöpe at
            }
            break;

        case WAIT_PAYLOAD:
            payload_buffer[payload_index++] = byte;
            calculated_checksum ^= byte; // XOR'lamaya devam et
            if(payload_index >= expected_payload_len) {
                rx_state = WAIT_CHECKSUM;
            }
            break;

        case WAIT_CHECKSUM:
            if(byte == calculated_checksum) {
                rx_state = WAIT_TERMINATOR;
            }
            else {
                rx_state = WAIT_SYNC1; // Checksum hatalı! Çöpe at.
            }
            break;

        case WAIT_TERMINATOR:
            if(byte == UPLINK_TERMINATOR) {
                // KOMUT BAŞARIYLA ALINDI VE DOĞRULANDI! EYLEME GEÇ:

                if(current_opcode == OPCODE_SEPARATION) {
                    StateMachine_Force_Separation();
                }
                else if(current_opcode == OPCODE_PARACHUTE) {
                    StateMachine_Force_APAM();
                }

                else if(current_opcode == OPCODE_IOT) {
                	// --- SENARYO 3: IOT GÖREVİ ---
                	// Gelen 6 baytlık şifreyi güvenli bir şekilde telemetri tamponuna kopyala.
                	// Bir sonraki saniyede telemetri paketi yere gönderilirken bu şifre otomatik olarak
                	// tüm dünyaya yayınlanacak (Broadcast) ve Yerdeki IoT İstasyonu bunu duyacaktır.

                	strncpy(iot_command_buffer, (char*)payload_buffer, 6);
                	iot_command_buffer[6] = '\0'; // String sonlandırıcıyı unutmayalım
                }
            }
            rx_state = WAIT_SYNC1; // Yeni paket için bekle
            break;
    }
}
