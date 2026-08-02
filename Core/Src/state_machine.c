/*
 * state_machine.c
 *
 * Created on: 29 Tem 2026
 * Author: BURHAN ULUSU
 * * Açıklama: TMUY 2026 Şartnamesine ve PDR/CDR Uçuş Dinamikleri Analizine uygun,
 * asimetrik filtreleme ve hatalı tetikleme koruması (Sensor Arbitration) içeren
 * Otonom Uçuş Durum Makinesi.
 */

#include "state_machine.h"
#include "sensors.h"
#include "actuators.h"
#include "fc_comm.h"
#include "autonomy.h"
#include <math.h>
#include <string.h>

FlightState_t current_state = STATE_READY;

// Şartname: [0]:İniş Hızı, [1]:GPS, [2]:Ayrılma, [3]:APAM, [4]:Null Terminator
char error_codes[5] = "0000";

// --- Hız ve İvme (Kinematik) Hesabı Değişkenleri ---
static float last_altitude = 0.0f;
static float last_velocity = 0.0f;
static uint32_t last_time = 0;
static float current_vertical_velocity = 0.0f; // m/s

// --- Tepe Noktası Değişkenleri ---
static float max_altitude = 0.0f;

// --- Ayrılma (Separation) Değişkenleri ---
static uint32_t separation_trigger_time = 0;
static bool separation_triggered = false;
static bool is_separated = false;

// --- APAM Değişkenleri ---
static uint32_t apam_high_speed_start_time = 0;
static uint32_t apam_deploy_time = 0;
static bool apam_deployed = false;
static bool apam_verified = false;

// --- Motor Kontrol Bayrakları ---
static bool motors_started = false;
static bool motors_stopped = false;

// --- Hover (Bonus-1) Değişkenleri ---
static uint32_t hover_start_time = 0;
static bool hover_mode_active = false;     // Yazılımsal komut durumu
static bool is_physically_hovering = false;// Fiziksel gerçekleşme durumu
static bool is_hover_done = false;
static uint32_t last_autonomy_tick = 0;

// --- Hata Toleransı Sayacı ---
static uint8_t speed_error_counter = 0;

// --- Kurtarma Değişkenleri ---
static uint32_t rescue_start_time = 0;
bool rescue_telemetry_done = false; // main.c'den okunup telemetri yayını kesilecek


// ========================================================================
// YARDIMCI KİNEMATİK VE GÜVENLİK FONKSİYONLARI
// ========================================================================

static void Calculate_Kinematics(void) {
    uint32_t now = HAL_GetTick();
    float dt = (float)(now - last_time) / 1000.0f;

    // Sayısal türev hatasını önlemek için 50ms (20Hz) örnekleme
    if (dt >= 0.05f) {
        current_vertical_velocity = (my_sensors.filtered_alt_m - last_altitude) / dt;

        last_altitude = my_sensors.filtered_alt_m;
        last_velocity = current_vertical_velocity;
        last_time = now;
    }
}

static void Check_GPS_Timeout(void) {
    // 2.5 saniyeden uzun süre GPS paketi gelmezse hata bayrağını kaldır
    if ((HAL_GetTick() - last_gps_time) > 2500) {
        error_codes[1] = '1';
    } else {
        error_codes[1] = '0';
    }
}

static bool Detect_Separation(void) {
    // 1. FİZİKSEL ŞOK (IMU):
    // Durgun halde 1.0G okunur. Ayrılma anındaki sarsıntı veya düşüşe geçiş ivmeyi
    // anlık olarak 0.5G'nin altına düşürür veya 2.0G'nin üstüne çıkarır (Şok).
    float z_g_force = fabsf(my_sensors.accel_z_g);
    bool physical_jerk_detected = (z_g_force < 0.8f);

    // 2. YEDEKLİLİK: Hızın aerodinamik olarak 14.0 m/s'yi aşması
    if (physical_jerk_detected || fabsf(current_vertical_velocity) > 14.0f) {
        return true;
    }
    return false;
}

static bool Detect_APAM(void) {
    // 1. PARAŞÜT AÇILMA ŞOKU (IMU):
    // Z ekseninde normalin 3 katından fazla bir G kuvveti (Sarsıntı) hissettik mi?
    float z_g_force = fabsf(my_sensors.accel_z_g);
    bool parachute_shock_detected = (z_g_force > 3.0f);

    // 2. YEDEKLİLİK: İniş hızı güvenli terminal hıza (5 m/s altına) düştü mü?
    if (parachute_shock_detected || fabsf(current_vertical_velocity) <= 5.0f) {
        return true;
    }
    return false;
}

// PDR Raporundaki Hatalı Tetikleme Sensör Hakemi (Sensor Arbitration)
static bool Is_APAM_Condition_Met(void) {
    bool baro_overspeed = (fabsf(current_vertical_velocity) >= 16.0f);
    bool is_high_enough = (my_sensors.filtered_alt_m > 100.0f);

    // Barometre arızasına karşı yedeklilik: Sistem gerçekten serbest düşüşte mi?
    // Eğer ivme aşırı pozitif değilse (yani roket gibi yukarı fırlamıyorsa), barometreyi onayla.
    bool imu_confirms_fall = (my_sensors.accel_z_g < 5.0f);

    return (baro_overspeed && is_high_enough && imu_confirms_fall);
}

// ========================================================================
// MANUEL TELEKOMUT MÜDAHALE (OVERRIDE) FONKSİYONLARI
// ========================================================================

void StateMachine_Force_Separation(void) {
    // Eğer uydu zaten ayrılmış ve motorları falan açmışsa (Payload Descend, Rescue vs)
    // geçmişe dönmesini engellemek için güvenlik kontrolü yapıyoruz.
    if (current_state < STATE_SEPARATION) {
        current_state = STATE_SEPARATION; // Beyni zorla ayrılma evresine sok!
    }

    // Pimi fiziksel olarak çek
    Actuators_Trigger_Separation();

    // Durum makinesindeki sayaçları ve bayrakları o anki zamana göre senkronize et
    separation_trigger_time = HAL_GetTick();
    separation_triggered = true;

    // Not: Bu sayede state_machine main döngüsünün ilk turunda doğrudan
    // Detect_Separation() ile fiziksel şoku kusursuzca yakalayacaktır!
}

void StateMachine_Force_APAM(void) {
    // 1. Durum Koruması: Ayrılma doğrulanmadan (STATE_PAYLOAD_DESCEND öncesi)
    //    veya uydu yere indikten sonra (STATE_RESCUE) APAM AÇILAMAZ!
    if (current_state < STATE_PAYLOAD_DESCEND || current_state == STATE_RESCUE) {
        return;
    }

    // 2. Taşıyıcıdan Çıkış Penceresi (Clearance Window) Koruması:
    //    Ayrılma doğrulandıktan sonraki ilk 500ms içinde uydu tüpten süzülüyor olabilir.
    if (is_separated && (HAL_GetTick() - separation_trigger_time < 500)) {
        return;
    }

    // 3. Güvenlik: Motorları Kesin Olarak Kapat
    if(!motors_stopped){
        Actuators_Stop_Motors();
        motors_stopped = true;
    }

    // 4. Otonomi bayraklarını düşür (Hover iptal)
    hover_mode_active = false;
    is_physically_hovering = false;

    // 5. APAM Mekanizmasını Tetikle
    Actuators_Trigger_APAM();
    apam_deployed = true;
    apam_deploy_time = HAL_GetTick();
}


// ========================================================================
// ANA STATE MACHINE FONKSİYONLARI
// ========================================================================

void StateMachine_Init(void) {
    current_state = STATE_READY;
    last_altitude = my_sensors.filtered_alt_m;
    last_time = HAL_GetTick();
    strcpy(error_codes, "0000");
}

void StateMachine_Update(void) {
    Calculate_Kinematics();
    Check_GPS_Timeout();

    // Tepe Noktası (Apogee) Kaydı
    if (my_sensors.filtered_alt_m > max_altitude) {
        max_altitude = my_sensors.filtered_alt_m;
    }

    switch (current_state) {

        case STATE_READY:
            // Yer istasyonunda geri sayım biter, roket ateşlenir ve fırlatma tespit edilir.
            if (current_vertical_velocity > 5.0f || my_sensors.filtered_alt_m > 15.0f) {
                current_state = STATE_ASCEND;
            }
            break;

        case STATE_ASCEND:
            // Roket motoru durdu, tepe noktasından dönüş tespit edildi.
            if (current_vertical_velocity < -2.0f && my_sensors.filtered_alt_m < (max_altitude - 10.0f)) {
                current_state = STATE_MODEL_DESCEND;
            }
            break;

        case STATE_MODEL_DESCEND:
            // 1000m (+/-10m) Ayrılma İrtifasına ulaşıldı
            if (my_sensors.filtered_alt_m <= 1010.0f) {
                current_state = STATE_SEPARATION;
                separation_triggered = false;
                is_separated = false;
            }
            break;

        case STATE_SEPARATION:
            // 1. Ayrılmayı Tetikle (İlk defa veya başarısız olursa her 1.5 saniyede bir zorla)
            if (!separation_triggered || (HAL_GetTick() - separation_trigger_time > 1500 && !is_separated)) {
                Actuators_Trigger_Separation();
                separation_trigger_time = HAL_GetTick();
                separation_triggered = true;
            }

            // 2. Doğrulama
            if (Detect_Separation()) {
                is_separated = true;
                error_codes[2] = '0'; // Ayrılma Başarılı
                current_state = STATE_PAYLOAD_DESCEND;
            }
            // 3. Tetiklemeden 1 saniye geçmesine rağmen fiziksel şok yoksa Hata(1) ver
            else if (HAL_GetTick() - separation_trigger_time > 1000 && !is_separated) {
                error_codes[2] = '1';
            }
            break;

        case STATE_PAYLOAD_DESCEND:
            // --- SİGMA MOTOR AKTİVASYONU ---
            // Ayrılmadan ~0.5 saniye sonra görev yükü bağımsız hızını (14.4m/s) aldığında motorları aç
            if (!apam_deployed && !motors_started && is_separated) {
                if (HAL_GetTick() - separation_trigger_time > 500) {
                    Actuators_Activate_SIGMA();
                    motors_started = true;
                    Autonomy_Init();
                }
            }

            // --- BONUS 1: HOVER (Konum Koruma) ---
            if (my_sensors.filtered_alt_m <= 205.0f && my_sensors.filtered_alt_m >= 195.0f && !is_hover_done) {
                if (hover_start_time == 0) {
                    hover_start_time = HAL_GetTick();
                    hover_mode_active = true; // 1. Otonomi başladı, hız denetimini hemen askıya al!
                }

                if (fabsf(current_vertical_velocity) <= 1.0f) {
                    is_physically_hovering = true; // Uydu şu an GERÇEKTEN havada asılı.
                }
                else {
                    is_physically_hovering = false; // Rüzgar savurduysa bayrağı indir
                }

                if ((HAL_GetTick() - hover_start_time) >= 10000) {
                    hover_mode_active = false;
                    is_physically_hovering = false;
                    is_hover_done = true;
                }
            }
            else if (is_hover_done || my_sensors.filtered_alt_m < 190.0f) {
                // Güvenlik: Hover bittiyse veya rüzgar uydunun irtifasını kaybettirdiyse
                hover_mode_active = false;
                is_physically_hovering = false;
            }


            // --- OTONOMİ KOMUT AKIŞI (10 Hz / 100ms Periyotla MAVLink Gönderimi) ---
            if (motors_started && !apam_deployed) {
            	if (HAL_GetTick() - last_autonomy_tick >= 100) { // 100ms (10Hz) F405 besleme periyodu
            		last_autonomy_tick = HAL_GetTick();
                    Autonomy_Update(hover_mode_active); // Spiral veya Hover hız emrini fırlatır
                }
            }

            // --- İNİŞ HIZI KONTROLÜ (HATA 0) ---
            if (hover_mode_active) {
                error_codes[0] = '0'; // Hover'da hız 0 olacağı için hız hatasını maskele
                speed_error_counter = 0;
            }
            else {
                float speed = fabsf(current_vertical_velocity);
                if (speed < 8.0f || speed > 10.0f) {
                    speed_error_counter++;
                    if (speed_error_counter > 10) { // 0.5s tolerans (debounce)
                        error_codes[0] = '1';
                    }
                }
                else {
                    speed_error_counter = 0;
                    error_codes[0] = '0';
                }
            }

            // ========================================================
            // APAM (ACİL DURUM) KONTROLÜ
            // ========================================================
            if (Is_APAM_Condition_Met()) {
                if (apam_high_speed_start_time == 0) {
                    apam_high_speed_start_time = HAL_GetTick();
                }
                else if ((HAL_GetTick() - apam_high_speed_start_time) >= 10000) {
                    // Şartname: APAM tetiklenmediyse veya doğrulanamadıysa her 2 saniyede bir dene
                    if (!apam_deployed || (HAL_GetTick() - apam_deploy_time >= 2000 && !apam_verified)) {
                        if(!motors_stopped){
                            Actuators_Stop_Motors(); // ŞARTNAME: Önce motorlar durdurulmalı
                            motors_stopped = true;
                        }
                        Actuators_Trigger_APAM();
                        apam_deployed = true;
                        apam_deploy_time = HAL_GetTick();
                    }
                }
            }
            else {
                apam_high_speed_start_time = 0; // Hız 16'nın altına düşerse APAM geri sayımını iptal et
            }

            // APAM Doğrulama (Sarsıntı veya Terminal Hız)
            if (apam_deployed && !apam_verified) {
                if (Detect_APAM()) {
                    error_codes[3] = '1';
                    apam_verified = true;
                }
            }

            // --- YERE İNİŞ TESPİTİ ---
            // İrtifa 3m'nin altında ve hız 0.5 m/s'den düşükse yere inilmiştir
            if (my_sensors.filtered_alt_m <= 3.0f && fabsf(current_vertical_velocity) < 0.5f) {
                current_state = STATE_RESCUE;
            }
            break;


        case STATE_RESCUE:
            if (rescue_start_time == 0) {
                rescue_start_time = HAL_GetTick();
                Actuators_Start_Buzzer(); // Kurtarma ikazı (Buzzer/LED)
            }

            // Şartname: İndikten 60 saniye sonra RF yayını (telemetri) durdurulmalıdır
            if ((HAL_GetTick() - rescue_start_time) >= 60000) {
                rescue_telemetry_done = true;
            }
            break;
    }
}
