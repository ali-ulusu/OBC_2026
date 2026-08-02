#include "sensors.h"

extern I2C_HandleTypeDef hi2c1;

SensorData_t my_sensors = {0};

uint8_t is_mpu9250_connected = 0;
uint8_t is_ms5611_connected = 0;

float ground_pressure_P0 = 101325.0f; // Başlangıçta deniz seviyesi (Kalibrasyonla değişecek)

#define MPU9250_I2C_ADDR (0x68 << 1)
#define MS5611_I2C_ADDR  (0x77 << 1)

// MS5611 Kalibrasyon Katsayıları (PROM)
uint16_t C[7];
uint32_t D1 = 0, D2 = 0;

// İrtifa Low-Pass Filtre Katsayısı (Alpha)
const float ALT_ALPHA = 0.15f;

// Complementary Filter için Delta Time değişkenleri
static uint32_t last_imu_time = 0;

// Non-Blocking Zamanlama ve Durum Yönetimi için Statik Değişkenler
static uint32_t ms5611_last_tick = 0;
static uint8_t ms5611_state = 0;

void Sensors_Init(void) {
    // 1. MPU-9250 BAŞLATMA
    if (HAL_I2C_IsDeviceReady(&hi2c1, MPU9250_I2C_ADDR, 3, 100) == HAL_OK) {
        is_mpu9250_connected = 1;
        uint8_t data = 0x00; // Uyku modundan çıkar
        HAL_I2C_Mem_Write(&hi2c1, MPU9250_I2C_ADDR, 0x6B, 1, &data, 1, 100);

        // Gyro ölçeğini yapılandırma: +/- 250 dps (0x00) -> 1 LSB = 131 dps
        data = 0x00;
        HAL_I2C_Mem_Write(&hi2c1, MPU9250_I2C_ADDR, 0x1B, 1, &data, 1, 100);

        data = 0x18;
        HAL_I2C_Mem_Write(&hi2c1, MPU9250_I2C_ADDR, 0x1C, 1, &data, 1, 100);
    } else {
        is_mpu9250_connected = 0;
    }

    // 2. MS5611 (GY-63) BAŞLATMA VE KALİBRASYON OKUMA
    if (HAL_I2C_IsDeviceReady(&hi2c1, MS5611_I2C_ADDR, 3, 100) == HAL_OK) {
        is_ms5611_connected = 1;

        uint8_t reset_cmd = 0x1E;
        HAL_I2C_Master_Transmit(&hi2c1, MS5611_I2C_ADDR, &reset_cmd, 1, 100);
        HAL_Delay(10); // Reset için kısa bekleme

        uint8_t buffer[2];
        for (int i = 1; i <= 6; i++) {
            uint8_t cmd = 0xA0 + (i * 2);
            HAL_I2C_Master_Transmit(&hi2c1, MS5611_I2C_ADDR, &cmd, 1, 100);
            HAL_I2C_Master_Receive(&hi2c1, MS5611_I2C_ADDR, buffer, 2, 100);
            C[i] = (buffer[0] << 8) | buffer[1];
        }
    } else {
        is_ms5611_connected = 0;
    }
}

// ---------------- YENİ: YER BASINCI KALİBRASYONU ----------------
void Sensors_CalibrateGround(void) {
    if (!is_ms5611_connected) return;

    float pressure_sum = 0.0f;
    const int sample_count = 50; // Yaklaşık 2.5 saniye sürecek
    uint8_t cmd, buffer[3];

    for(int i = 0; i < sample_count; i++) {
        // D1 (Basınç) Okuma
        cmd = 0x48; HAL_I2C_Master_Transmit(&hi2c1, MS5611_I2C_ADDR, &cmd, 1, 10);
        HAL_Delay(10);
        cmd = 0x00; HAL_I2C_Master_Transmit(&hi2c1, MS5611_I2C_ADDR, &cmd, 1, 10);
        HAL_I2C_Master_Receive(&hi2c1, MS5611_I2C_ADDR, buffer, 3, 10);
        uint32_t d1 = (buffer[0] << 16) | (buffer[1] << 8) | buffer[2];

        // D2 (Sıcaklık) Okuma
        cmd = 0x58; HAL_I2C_Master_Transmit(&hi2c1, MS5611_I2C_ADDR, &cmd, 1, 10);
        HAL_Delay(10);
        cmd = 0x00; HAL_I2C_Master_Transmit(&hi2c1, MS5611_I2C_ADDR, &cmd, 1, 10);
        HAL_I2C_Master_Receive(&hi2c1, MS5611_I2C_ADDR, buffer, 3, 10);
        uint32_t d2 = (buffer[0] << 16) | (buffer[1] << 8) | buffer[2];

        // Hesaplama
        int64_t dT = d2 - ((int64_t)C[5] << 8);
        int64_t OFF = ((int64_t)C[2] << 16) + ((C[4] * dT) >> 7);
        int64_t SENS = ((int64_t)C[1] << 15) + ((C[3] * dT) >> 8);
        int32_t P = (((d1 * SENS) >> 21) - OFF) >> 15;

        pressure_sum += (float)P;
        HAL_Delay(10);
    }

    ground_pressure_P0 = pressure_sum / (float)sample_count; // Yerdeki P0 referansı bulundu
    my_sensors.filtered_alt_m = 0.0f; // Kalkış irtifasını sıfırla
    last_imu_time = HAL_GetTick();    // İmu delta time başlangıcı
}

// ---------------- YENİ: COMPLEMENTARY FILTER (İVME + GYRO) ----------------
void MPU9250_Read_Angles(void) {
    if (!is_mpu9250_connected) return;

    uint8_t buffer[14]; // İvme(6) + Sıcaklık(2) + Gyro(6) = 14 Byte

    if (HAL_I2C_Mem_Read(&hi2c1, MPU9250_I2C_ADDR, 0x3B, 1, buffer, 14, 10) == HAL_OK) {
        // İvme (Accelerometer)
        int16_t accel_x_raw = (buffer[0] << 8) | buffer[1];
        int16_t accel_y_raw = (buffer[2] << 8) | buffer[3];
        int16_t accel_z_raw = (buffer[4] << 8) | buffer[5];

        // Jiroskop (Gyroscope) - buffer 8'den itibaren başlar
        int16_t gyro_x_raw = (buffer[8] << 8) | buffer[9];
        int16_t gyro_y_raw = (buffer[10] << 8) | buffer[11];
        int16_t gyro_z_raw = (buffer[12] << 8) | buffer[13];

        float ax = accel_x_raw / 2048.0f;
        float ay = accel_y_raw / 2048.0f;
        float az = accel_z_raw / 2048.0f;

        // Gyro Sensitivitesi: +/- 250 dps için LSB = 131.0
        float gx = gyro_x_raw / 131.0f;
        float gy = gyro_y_raw / 131.0f;

        // Delta Time (dt) hesaplama
        uint32_t current_time = HAL_GetTick();
        float dt = (current_time - last_imu_time) / 1000.0f;
        if(dt > 0.1f) dt = 0.05f; // İlk okuma veya donma koruması
        last_imu_time = current_time;

        // İvmeölçer tabanlı açılar
        float accel_roll  = atan2f(ay, az) * 57.29578f;
        float accel_pitch = atan2f(-ax, sqrtf(ay * ay + az * az)) * 57.29578f;

        // Complementary Filter: %98 Gyro (Ani hareketler), %2 İvmeölçer (Uzun vadeli yerçekimi doğrulaması)
        my_sensors.roll  = 0.98f * (my_sensors.roll  + gx * dt) + 0.02f * accel_roll;
        my_sensors.pitch = 0.98f * (my_sensors.pitch + gy * dt) + 0.02f * accel_pitch;


        // Not: gy ekseninin yönü sensörün karta lehimleniş şekline göre (+ veya -) ayarlanabilir.
        // Titreşimli ortamlarda (motor açıkken) %98 gyro filtresi pürüzsüz sonuç verecektir.

        // --- YAW AÇISI HESABI (TILT-COMPENSATED COMPASS) ---
        // Not: Aşağıdaki radyan çevrimleri ve trigonometrik hesaplar için #include <math.h> gereklidir.
        float mag_x = 0.0f;
        float mag_y = 0.0f;
        float mag_z = 0.0f;
        // Pitch ve Roll derecelerini radyana çeviriyoruz
        float pitch_rad = my_sensors.pitch * (M_PI / 180.0f);
        float roll_rad = my_sensors.roll * (M_PI / 180.0f);

        // Uydunun sağa-sola ve öne-arkaya yatıklığını (tilt) manyetik alan vektörlerinden arındırıyoruz.
        // DİKKAT: MPU9250 ve AK8963 eksenleri donanımsal olarak farklı yönlere bakabilir.
        // Eksenleri datasheete göre veya ampirik (deneyerek) eşleştirmen gerekebilir.
        float X_H = mag_x * cosf(pitch_rad) + mag_y * sinf(roll_rad) * sinf(pitch_rad) + mag_z * cosf(roll_rad) * sinf(pitch_rad);
        float Y_H = mag_y * cosf(roll_rad) - mag_z * sinf(roll_rad);

        // Atan2 fonksiyonu ile yönelim açısını (radyan) bulup dereceye çeviriyoruz.
        my_sensors.yaw = atan2f(Y_H, X_H) * (180.0f / M_PI);

        // 0 ile 360 derece arasına normalize ediyoruz (Kuzey 0, Doğu 90, Güney 180, Batı 270)
        if (my_sensors.yaw < 0.0f) {
            my_sensors.yaw += 360.0f;
        }

        // YENİ EKLENEN SATIR: Z ekseni fiziksel ivmesini kaydet (State Machine okuyabilsin diye)
        my_sensors.accel_z_g = az;
    }
}

// MS5611 Non-Blocking State Machine (Değişmedi, sadece P0 eklendi)
void MS5611_NonBlocking_Update(void) {
    if (!is_ms5611_connected) return;

    uint32_t current_time = HAL_GetTick();
    uint8_t buffer[3];
    uint8_t cmd;

    switch (ms5611_state) {
        case 0:
            cmd = 0x48;
            HAL_I2C_Master_Transmit(&hi2c1, MS5611_I2C_ADDR, &cmd, 1, 10);
            ms5611_last_tick = current_time;
            ms5611_state = 1;
            break;

        case 1:
            if ((current_time - ms5611_last_tick) >= 10) {
                cmd = 0x00;
                HAL_I2C_Master_Transmit(&hi2c1, MS5611_I2C_ADDR, &cmd, 1, 10);
                HAL_I2C_Master_Receive(&hi2c1, MS5611_I2C_ADDR, buffer, 3, 10);
                D1 = (buffer[0] << 16) | (buffer[1] << 8) | buffer[2];

                cmd = 0x58;
                HAL_I2C_Master_Transmit(&hi2c1, MS5611_I2C_ADDR, &cmd, 1, 10);
                ms5611_last_tick = current_time;
                ms5611_state = 2;
            }
            break;

        case 2:
            if ((current_time - ms5611_last_tick) >= 10) {
                cmd = 0x00;
                HAL_I2C_Master_Transmit(&hi2c1, MS5611_I2C_ADDR, &cmd, 1, 10);
                HAL_I2C_Master_Receive(&hi2c1, MS5611_I2C_ADDR, buffer, 3, 10);
                D2 = (buffer[0] << 16) | (buffer[1] << 8) | buffer[2];

                int64_t dT = D2 - ((int64_t)C[5] << 8);
                int32_t TEMP = 2000 + ((dT * C[6]) >> 23);
                int64_t OFF = ((int64_t)C[2] << 16) + ((C[4] * dT) >> 7);
                int64_t SENS = ((int64_t)C[1] << 15) + ((C[3] * dT) >> 8);
                int32_t P = (((D1 * SENS) >> 21) - OFF) >> 15;

                my_sensors.pressure_Pa = (float)P;
                my_sensors.temperature_C = (float)TEMP / 100.0f;

                // YENİDEN DÜZENLENEN İRTİFA FORMÜLÜ (101325.0f yerine ground_pressure_P0 kullanıldı)
                float raw_altitude = 44330.0f * (1.0f - powf((my_sensors.pressure_Pa / ground_pressure_P0), 0.190295f));

                my_sensors.filtered_alt_m = (ALT_ALPHA * raw_altitude) + ((1.0f - ALT_ALPHA) * my_sensors.filtered_alt_m);
                my_sensors.raw_alt_m = raw_altitude; // Eklendi (State Machine'de ani hız (dZ) hesabı için faydalı olabilir)

                ms5611_state = 0;
            }
            break;
    }
}

void Sensors_Read_And_Filter(void) {
    MPU9250_Read_Angles();
    MS5611_NonBlocking_Update();
}
