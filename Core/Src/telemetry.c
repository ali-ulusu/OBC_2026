/*
 * telemetry.c
 *
 * Created on: 24 Tem 2026
 * Author: BURHAN ULUSU
 */

#include "telemetry.h"
#include "fc_comm.h"
#include "sensors.h"
#include "state_machine.h"
#include <stdio.h>
#include <string.h>
#include "usbd_cdc_if.h"

// --- DIŞ DONANIM VE MODÜLLER ---
extern RTC_HandleTypeDef hrtc; // Zaman ve Backup Register için şart
// extern ADC_HandleTypeDef hadc1; // Pil gerilimi ölçümü için ileride açılacak
extern bool rescue_telemetry_done; // Kurtarma modu süre sonu bayrağı

// --- TELEMETRİ DEĞİŞKENLERİ ---
uint32_t packet_count = 1;
char telemetry_buffer[300]; // 17 veri için genişletildi

float battery_voltage = 0.0f; // Şimdilik 0, ADC ile güncellenecek
char iot_command_buffer[7] = "0R0G0B"; // Bonus 2 için RHRHRH

void Send_Telemetry_To_Ground_Station(UART_HandleTypeDef *huart) {

	// 1. KURTARMA ZAMAN AŞIMI (60 Saniye kuralı)
	if (rescue_telemetry_done) return;



	// 3. DMA ÇAKIŞMA KORUMASI (Önceki paket hala hatta mı?)
	if (huart->gState != HAL_UART_STATE_READY) return;


	// 4. GERÇEK ZAMANLI SAAT (RTC) OKUMASI
	RTC_TimeTypeDef sTime = {0};
	RTC_DateTypeDef sDate = {0};
	// Kural: STM32'de her zaman önce GetTime, sonra GetDate çağırılmalıdır (Hardware Lock kuralı)
	HAL_RTC_GetTime(&hrtc, &sTime, RTC_FORMAT_BIN);
	HAL_RTC_GetDate(&hrtc, &sDate, RTC_FORMAT_BIN);

	// İleride ADC ile Pil okuması yapılacaksa fonksiyonları buraya eklenecek.

	// 5. TAM ŞARTNAME FORMATINA GÖRE PAKETLEME (17 Veri)
	// Format: PAKET_NO, STATÜ, HATA, SAAT, BASINÇ, İRTİFA, İNİŞ_HIZI, SICAKLIK, PİL, LAT, LON, GPS_ALT, PITCH, ROLL, YAW, RHRHRH, TAKIM_NO
	snprintf(telemetry_buffer, sizeof(telemetry_buffer),
	         "%lu,%d,%s,%02d/%02d/20%02d %02d/%02d/%02d,%.2f,%.2f,%.2f,%.2f,%.2f,%.6f,%.6f,%.2f,%.2f,%.2f,%.2f,%s,948417\r\n",
	         packet_count,
	         current_state,
	         error_codes,
	         sDate.Date, sDate.Month, sDate.Year, sTime.Hours, sTime.Minutes, sTime.Seconds, // Tarih ve Saat
	         my_sensors.pressure_Pa,     // GY-63 Paskal (Düzeltme yapıldı)
	         my_sensors.filtered_alt_m,  // GY-63 Filtrelenmiş Yükseklik
	         fc_vertical_speed,          // F405'ten çekilen iniş hızı
	         my_sensors.temperature_C,   // GY-63 Sıcaklık
	         fc_battery_voltage,         // Pil (F405)
	         fc_gps_lat,                 // F405 GPS
	         fc_gps_lon,                 // F405 GPS
	         fc_gps_alt,                 // F405 GPS
	         fc_pitch,                   // F405 pitch
	         fc_roll,                    // F405 roll
	         fc_yaw,                     // F405 yaw
	         iot_command_buffer          // Bonus görev şifresi
	);

	uint16_t length = strlen(telemetry_buffer);
	// 6. PAKET SAYACINI RESETLERE KARŞI RTC BACKUP'A YAZ
	HAL_PWR_EnableBkUpAccess();
	HAL_RTCEx_BKUPWrite(&hrtc, RTC_BKP_DR1, packet_count);


	if (length > 0 && length < sizeof(telemetry_buffer)) {
	 	 // Test aşamasında (Type-C'den) bilgisayara basıyoruz
	     CDC_Transmit_FS((uint8_t*)telemetry_buffer, length);
	     packet_count++;
	}

	/*if (length > 0 && length < sizeof(telemetry_buffer)) {
	    HAL_UART_Transmit_DMA(huart, (uint8_t*)telemetry_buffer, length);
	    packet_count++;
	}*/
}


    /* // --- GERÇEK UÇUŞ İÇİN (LORA MODÜLÜ) ---
    // Kargodan modüller geldiğinde ve Type-C kablosu söküldüğünde
    // üstteki CDC_Transmit_FS satırını silip, aşağıdaki DMA kodunu aktif edeceğiz.

    if (huart->gState == HAL_UART_STATE_READY) {
        HAL_UART_Transmit_DMA(huart, (uint8_t*)telemetry_buffer, length);
        packet_count++;
    }
    */

