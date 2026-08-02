/*
 * telemetry.h
 *
 *  Created on: 24 Tem 2026
 *      Author: BURHAN ULUSU
 */

#ifndef INC_TELEMETRY_H_
#define INC_TELEMETRY_H_


/* Gerekli Kütüphaneler */
#include "main.h"   // UART_HandleTypeDef tanımı ve HAL kütüphaneleri için şarttır
#include <stdint.h> // uint32_t gibi değişken tipleri için

/* Dışarıdan Erişilebilir Değişkenler (İsteğe bağlı, main'de okumak istersen) */
extern uint32_t packet_count;
extern char telemetry_buffer[300]; // 17 veri için genişletildi
extern char iot_command_buffer[7];
/* Dışarıdan Çağırılabilir (Public) Fonksiyon Prototipleri */
// Bu fonksiyon main.c içindeki while(1) döngüsünde çağrılacak
void Send_Telemetry_To_Ground_Station(UART_HandleTypeDef *huart);



#endif /* INC_TELEMETRY_H_ */
