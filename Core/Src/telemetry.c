/*
 * telemetry.c
 *
 * Created on: 24 Tem 2026
 * Author: BURHAN ULUSU
 */

#include "telemetry.h"
#include "fc_comm.h"   // GPS için
#include "sensors.h"   // İrtifa, Pitch, Roll, Yaw, Sıcaklık, Basınç için
#include "usbd_cdc_if.h"
#include <stdio.h>

uint32_t packet_count = 0;
char telemetry_buffer[256];

void Send_Telemetry_To_Ground_Station(UART_HandleTypeDef *huart) {

    // TÜRKSAT Formatı Taslağı: TAKIM_NO, PAKET_SAYACI, BASINÇ, İRTİFA(GY63), SICAKLIK, PITCH(MPU), ROLL(MPU), YAW(MPU), GPS_LAT(F405), GPS_LON(F405), GPS_ALT(F405)
    // NOT: pitch ve roll değerlerindeki sapmalar (pitch yaklaşık 6,872365591, roll -1,997096774) manuel olarak offset olarak çıkarılacak mı yoksa ilk anda offset başta mı hesaplanacak, bu değerlerin enreden geldiğine sonradan bakacağım
	int length = snprintf(telemetry_buffer, sizeof(telemetry_buffer),
                          "948417,%lu,%.2f,%.2f,%.2f,%.2f,%.2f,%.2f,%.6f,%.6f,%.2f\r\n",
                          packet_count,
                          my_sensors.pressure_Pa,     // GY-63'ten
                          my_sensors.filtered_alt_m,  // GY-63'ten
                          my_sensors.temperature_C,   // GY-63'ten
                          my_sensors.pitch,           // MPU-9250'den
                          my_sensors.roll,            // MPU-9250'den
                          my_sensors.yaw,             // MPU-9250'den
                          fc_gps_lat,                 // ArduPilot'tan
                          fc_gps_lon,                 // ArduPilot'tan
                          fc_gps_alt);                // ArduPilot'tan

    if (length > 0 && length < sizeof(telemetry_buffer)) {
        // Test aşamasında (Type-C'den) bilgisayara basıyoruz
        CDC_Transmit_FS((uint8_t*)telemetry_buffer, length);
        packet_count++;
    }


    /* // --- GERÇEK UÇUŞ İÇİN (LORA MODÜLÜ) ---
    // Kargodan modüller geldiğinde ve Type-C kablosu söküldüğünde
    // üstteki CDC_Transmit_FS satırını silip, aşağıdaki DMA kodunu aktif edeceğiz.

    if (huart->gState == HAL_UART_STATE_READY) {
        HAL_UART_Transmit_DMA(huart, (uint8_t*)telemetry_buffer, length);
        packet_count++;
    }
    */
}
