/*
 * autonomy.c
 *
 *  Created on: 2 Ağu 2026
 *      Author: BURHAN ULUSU
 */

#include "autonomy.h"
#include "fc_comm.h"
#include "stm32f4xx_hal.h"
#include <math.h>

// --- SPİRAL İNİŞ PARAMETRELERİ ---
#define SPIRAL_RADIUS_VELOCITY  3.0f  // m/s (Spiralin yanal genişleme hızı)
#define OMEGA                   0.5f  // rad/s (Dönüş hızı: ~12.5 saniyede 1 tam tur)
#define DESCENT_SPEED           9.0f  // m/s (Şartnamedeki 8-10 m/s aralığı)
#define HOVER_SPEED             0.0f  // m/s (İrtifa sabitleme hızı)

static uint32_t autonomy_start_tick = 0;

void Autonomy_Init(void) {
    autonomy_start_tick = HAL_GetTick();
}

void Autonomy_Update(bool is_hover_active) {
    if (autonomy_start_tick == 0) {
        autonomy_start_tick = HAL_GetTick();
    }

    float vx, vy, vz, yaw_target;

    if (is_hover_active) {
        // --- HOVERING EVRESİ ---
        // Tüm yönlerdeki hızları sıfırlıyoruz. F405 irtifayı ve konumu çiviler.
        vx = 0.0f;
        vy = 0.0f;
        vz = HOVER_SPEED;
        yaw_target = 0.0f;
    }
    else {
        // --- SPİRAL İNİŞ EVRESİ ---
        // Zaman (t) saniye cinsinden
        float t = (float)(HAL_GetTick() - autonomy_start_tick) / 1000.0f;

        // X ve Y Hız Vektörleri (STM32 FPU ile anlık trigonometrik hesaplama)
        vx = SPIRAL_RADIUS_VELOCITY * cosf(OMEGA * t);
        vy = SPIRAL_RADIUS_VELOCITY * sinf(OMEGA * t);

        // Z Hızı (MAVLink NED koordinat sisteminde aşağı yön pozitiftir)
        vz = DESCENT_SPEED;

        // Yaw Yönelimi: Aracın burnunu anlık gidiş yönüne (teğet) çevir
        yaw_target = atan2f(vy, vx);
    }

    // F405'e MAVLink SET_POSITION_TARGET_LOCAL_NED mesajı gönder (Non-blocking)
    FC_Send_Velocity_Target_NED(vx, vy, vz, yaw_target);
}
