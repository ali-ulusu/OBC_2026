/*
 * actuators.c
 *
 *  Created on: 30 Tem 2026
 *      Author: BURHAN ULUSU
 */


#include "actuators.h"
#include "fc_comm.h"
#include "stm32f4xx_hal.h"

// Başlangıçta her şeyin kapalı olduğundan emin olalım
void Actuators_Init(void) {
    Actuators_Stop_Buzzer();
    Actuators_Trigger_SAW_Relay(false); // Z.I.R.H Rölesi kapalı
}

// AYRILMA (Separation): F405'in AUX1 (Servo 9) pinini 1900 PWM'e çeker.
void Actuators_Trigger_Separation(void) {
    // STM32'de PWM yok! Görevi F405'e devrediyoruz.
    FC_Set_Servo(9, 1900); // 9: ArduPilot'taki SERVO9_FUNCTION
}

// APAM (Acil Paraşüt): F405'in AUX2 (Servo 10) pinini 1900 PWM'e çeker.
void Actuators_Trigger_APAM(void) {
    FC_Set_Servo(10, 1900);
}

// SİGMA BAŞLAT (Motorları Çalıştır): F405'i ARM eder.
void Actuators_Activate_SIGMA(void) {
    // MAV_CMD_COMPONENT_ARM_DISARM (ID: 400), Param1: 1 (ARM)
    FC_Send_Command_Long(400, 1.0f, 0, 0, 0, 0, 0, 0);
}

// MOTORLARI DURDUR: F405'i DISARM (Force) eder.
void Actuators_Stop_Motors(void) {
    // MAV_CMD_COMPONENT_ARM_DISARM, Param1: 0 (DISARM), Param2: 21196 (Force disarm şifresi - ArduPilot güvenlik prosedürü)
    FC_Send_Command_Long(400, 0.0f, 21196.0f, 0, 0, 0, 0, 0);
}

// BUZZER AÇ (Kurtarma Modu İçin)
void Actuators_Start_Buzzer(void) {
    HAL_GPIO_WritePin(BUZZER_GPIO_Port, BUZZER_Pin, GPIO_PIN_SET);
}

// BUZZER KAPAT
void Actuators_Stop_Buzzer(void) {
    HAL_GPIO_WritePin(BUZZER_GPIO_Port, BUZZER_Pin, GPIO_PIN_RESET);
}

// TÜRKSAT-Z.I.R.H SAW FİLTRE RÖLESİ TETİKLEME
void Actuators_Trigger_SAW_Relay(bool state) {
    if(state) {
        HAL_GPIO_WritePin(SAW_RELAY_GPIO_Port, SAW_RELAY_Pin, GPIO_PIN_SET);
    }
    else {
        HAL_GPIO_WritePin(SAW_RELAY_GPIO_Port, SAW_RELAY_Pin, GPIO_PIN_RESET);
    }
}
