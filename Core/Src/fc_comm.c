#include "fc_comm.h"
#include "mavlink/common/mavlink.h"
#include "state_machine.h" // error_codes için eklendi

float fc_gps_lat = 0.0f;
float fc_gps_lon = 0.0f;
float fc_gps_alt = 0.0f;
float fc_vertical_speed = 0.0f;
float fc_pitch = 0.0f;
float fc_roll = 0.0f;
float fc_yaw = 0.0f;
float fc_battery_voltage = 0.0f;
uint8_t fc_connected = 0;
uint32_t last_gps_time = 0; // YENİ: GPS zaman aşımı takibi

// MAVLink Type Mask Ayarı (Bitmask)
// bit 0,1,2: x,y,z pozisyonunu yoksay (1+2+4 = 7)
// bit 3,4,5: vx,vy,vz hızlarını KULLAN (0)
// bit 6,7,8: ax,ay,az ivmelerini yoksay (64+128+256 = 448)
// bit 9: kuvveti yoksay (512)
// bit 10: yaw KULLAN (0)
// bit 11: yaw_rate yoksay (2048)
// Toplam Maske: 7 + 448 + 512 + 2048 = 3015 (Hex: 0x0BC7)

#define VELOCITY_YAW_MASK 0x0BC7

void MAVLink_Parse_Char(uint8_t c) {
    mavlink_message_t msg;
    mavlink_status_t status;

    if (mavlink_parse_char(MAVLINK_COMM_0, c, &msg, &status)) {
        switch (msg.msgid) {
            case MAVLINK_MSG_ID_HEARTBEAT:
                fc_connected = 1;
                break;

            case MAVLINK_MSG_ID_GLOBAL_POSITION_INT: {
                mavlink_global_position_int_t pos;
                mavlink_msg_global_position_int_decode(&msg, &pos);

                // MAVLink GPS koordinatlarını 1E7 formatında (tam sayı) gönderir. Dereceye çeviriyoruz.
                fc_gps_lat = (float)pos.lat / 10000000.0f;
                fc_gps_lon = (float)pos.lon / 10000000.0f;
                // MAVLink İrtifayı milimetre gönderir. Metreye çeviriyoruz.
                fc_gps_alt = (float)pos.relative_alt / 1000.0f;

                // Şimdilik F405'ten (MAVLink) alınıyor, ileride barometre türevine çevrilebilir.
                // MAVLink vz verisini mm/s olarak gönderir, metre/s'ye çeviriyoruz.
                fc_vertical_speed = (float)pos.vz / 1000.0f;
                last_gps_time = HAL_GetTick(); // Başarılı paket geldiğinde zamanı kaydet
                error_codes[1] = '0'; // GPS Hatası Yok
                break;
            }

            case MAVLINK_MSG_ID_ATTITUDE: {
            	mavlink_attitude_t att;
                mavlink_msg_attitude_decode(&msg, &att);

                // MAVLink radyan gönderir, dereceye çeviriyoruz (180 / PI = 57.2957795)
                fc_roll = att.roll * 57.2957795f;
                fc_pitch = att.pitch * 57.2957795f;

                // Yaw verisini 0-360 derece arasına standardize ediyoruz
                float yaw_deg = att.yaw * 57.2957795f;
                fc_yaw = (yaw_deg < 0) ? yaw_deg + 360.0f : yaw_deg;
                break;
            }

            case MAVLINK_MSG_ID_SYS_STATUS: {
            	mavlink_sys_status_t sys_status;
             	mavlink_msg_sys_status_decode(&msg, &sys_status);

                // F405 pil gerilimini milivolt (mV) cinsinden yollar, Volt'a (V) çeviriyoruz.
                fc_battery_voltage = (float)sys_status.voltage_battery / 1000.0f;
                break;
            }


        }
    }
}


// 1. MAVLink mesajını UART üzerinden DMA (veya IT) ile F405'e iletir. (Non-blocking)
void FC_Send_MAVLink_Message(mavlink_message_t *msg) {
    uint8_t buffer[MAVLINK_MAX_PACKET_LEN];
    uint16_t len = mavlink_msg_to_send_buffer(buffer, msg);

    // İşlemciyi bloklamamak için HAL_UART_Transmit_DMA veya IT kullanıyoruz!
    HAL_UART_Transmit_DMA(&huart1, buffer, len);
}

// 2. F405'e Genel MAVLink Komutu Gönderme (Örn: Arm/Disarm, Uçuş Modu Değiştirme)
void FC_Send_Command_Long(uint16_t command, float param1, float param2, float param3, float param4, float param5, float param6, float param7) {
    mavlink_message_t msg;
    // System ID: 255 (OBC yani biz), Component ID: 0, Target Sys: 1 (F405), Target Comp: 1
    mavlink_msg_command_long_pack(255, 0, &msg, 1, 1, command, 0, param1, param2, param3, param4, param5, param6, param7);
    FC_Send_MAVLink_Message(&msg);
}

// 3. F405 üzerindeki spesifik bir Servo/PWM kanalını tetikleme (Örn: Ayrılma mekanizması)
void FC_Set_Servo(uint8_t servo_no, uint16_t pwm_value) {
    // MAV_CMD_DO_SET_SERVO (Komut ID: 183)
    FC_Send_Command_Long(183, servo_no, pwm_value, 0, 0, 0, 0, 0);
}

void FC_Send_Velocity_Target_NED(float vx, float vy, float vz, float yaw_rad) {
    mavlink_message_t msg;

    // coord_frame: MAV_FRAME_LOCAL_NED (Değer: 1)
    // Parametre sıralaması: time_boot_ms, target_system, target_component, frame, type_mask, x, y, z, vx, vy, vz, ax, ay, az, yaw, yaw_rate
    mavlink_msg_set_position_target_local_ned_pack(
        255, 0, &msg,               // SysID (OBC), CompID, mesaj referansı
        HAL_GetTick(),              // Uptime
        1, 1,                       // Hedef Sistem (F405 = 1), Hedef Bileşen (1)
        MAV_FRAME_LOCAL_NED,        // Referans Sistemi
        VELOCITY_YAW_MASK,          // Sadece Hız ve Yaw kullanılacak!
        0.0f, 0.0f, 0.0f,           // X, Y, Z (Maskelendiği için F405 bunları umursamaz)
        vx, vy, vz,                 // UYGULANACAK HIZ VEKTÖRLERİ (m/s)
        0.0f, 0.0f, 0.0f,           // Ax, Ay, Az (Maskelendi)
        yaw_rad,                    // UYGULANACAK YAW AÇISI (Radyan)
        0.0f                        // Yaw Rate (Maskelendi)
    );

    FC_Send_MAVLink_Message(&msg); // DMA üzerinden F405'e ateşle
}
