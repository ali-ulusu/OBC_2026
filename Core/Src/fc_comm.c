#include "fc_comm.h"
#include "mavlink/common/mavlink.h"
#include "state_machine.h" // error_codes için eklendi

float fc_gps_lat = 0.0f;
float fc_gps_lon = 0.0f;
float fc_gps_alt = 0.0f;
uint8_t fc_connected = 0;
uint32_t last_gps_time = 0; // YENİ: GPS zaman aşımı takibi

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

                last_gps_time = HAL_GetTick(); // Başarılı paket geldiğinde zamanı kaydet
                error_codes[1] = '0'; // GPS Hatası Yok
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
