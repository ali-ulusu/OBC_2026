#include "fc_comm.h"
#include "mavlink/common/mavlink.h"

float fc_gps_lat = 0.0f;
float fc_gps_lon = 0.0f;
float fc_gps_alt = 0.0f;
uint8_t fc_connected = 0;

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
                break;
            }
        }
    }
}
