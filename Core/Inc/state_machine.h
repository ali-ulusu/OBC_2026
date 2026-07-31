/*
 * state_machine.h
 *
 *  Created on: 29 Tem 2026
 *      Author: BURHAN ULUSU
 */

#ifndef INC_STATE_MACHINE_H_
#define INC_STATE_MACHINE_H_


#include "main.h"
#include <stdbool.h> // bool, true, false tipleri için kapsülleme

// Şartnamedeki <UYDU STATÜSÜ> Tablosuna BİREBİR Uygun Enum (0-5 Arası)
typedef enum {
    STATE_READY           = 0, // Uçuşa Hazır (Kalibrasyon bitmiş, masada bekliyor)
    STATE_ASCEND          = 1, // Yükselme (Roket ateşlendi)
    STATE_MODEL_DESCEND   = 2, // Model Uydu İniş (Tepe noktasından ayrılmaya kadar)
    STATE_SEPARATION      = 3, // Ayrılma (1000m'de mekanizma tetiklenir)
    STATE_PAYLOAD_DESCEND = 4, // Görev Yükü İniş (SİGMA motorları, Hover ve APAM kontrolü)
    STATE_RESCUE          = 5  // Kurtarma (Yere 3m kala ve hız 0.5 altına inince)
} FlightState_t;

// Dışarıdan Erişilebilir (extern) Global Değişkenler
extern FlightState_t current_state;
extern char error_codes[5];          // [0]:İniş Hızı, [1]:GPS, [2]:Ayrılma, [3]:APAM, [4]:\0
extern bool rescue_telemetry_done;   // 60 saniye sonra telemetriyi kesmek için bayrak

// Dışarıdan Çağrılabilir Fonksiyon Prototipleri
void StateMachine_Init(void);
void StateMachine_Update(void);
void StateMachine_Force_Separation(void);
void StateMachine_Force_APAM(void) ;


#endif /* INC_STATE_MACHINE_H_ */
