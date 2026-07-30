/*
 * sensors.h
 *
 * Created on: 24 Tem 2026
 * Author: BURHAN ULUSU
 */

#ifndef INC_SENSORS_H_
#define INC_SENSORS_H_

#include "main.h"
#include <math.h> // Açı hesaplamaları (atan2) ve irtifa formülü için şart!

typedef struct {
    // GY-63 (MS5611) Verileri
    float pressure_Pa;
    float temperature_C;
    float raw_alt_m;
    float filtered_alt_m;

    // MPU-9250 Verileri
    float pitch;
    float roll;
    float yaw;

    float accel_z_g; // YENİ EKLENEN: Gerçek fiziksel ivme (Hakem için)
} SensorData_t;

extern SensorData_t my_sensors;
extern uint8_t is_mpu9250_connected;
extern uint8_t is_ms5611_connected;
extern float ground_pressure_P0; // Referans Yer Basıncı

void Sensors_Init(void);
void Sensors_CalibrateGround(void); // YENİ: Kalibrasyon Fonksiyonu
void Sensors_Read_And_Filter(void);

#endif /* INC_SENSORS_H_ */
