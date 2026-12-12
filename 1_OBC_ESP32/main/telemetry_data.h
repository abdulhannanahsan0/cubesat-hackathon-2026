#ifndef TELEMETRY_DATA_H
#define TELEMETRY_DATA_H

#include "ccsds_packet.h"

typedef enum {
    TELEM_TYPE_EPS,
    TELEM_TYPE_ATTITUDE_NAV,
    TELEM_TYPE_PAYLOAD,
    TELEM_TYPE_SENSOR_RAW,
    TELEM_TYPE_THERMAL_EVT,
    TELEM_TYPE_PAYLOAD_ACK,
    TELEM_TYPE_COMINT,
    TELEM_TYPE_SUN
} telemetry_data_type_t;

/* Field-validity flags so the packetizer merges only what a producer
   actually measured (a quaternion of exactly 0 is legal — never use
   the value itself as a validity test). */
#define TM_VALID_IMU      (1u << 0)
#define TM_VALID_GPS      (1u << 1)
#define TM_VALID_THERMAL  (1u << 2)
#define TM_VALID_PI5      (1u << 3)
/* SDR tuning state travels separately from the 10 s health snapshot. Without
   this, every TM_PERIODIC — which is built from a memset struct — would
   overwrite the centre frequency latched from the last COMINT detection with
   zeros, so the value would appear for a few seconds and then vanish. */
#define TM_VALID_SDR      (1u << 4)

typedef struct {
    telemetry_data_type_t type;
    uint8_t valid;               /* TM_VALID_* bitmap */
    union {
        eps_health_payload_t eps;
        attitude_nav_payload_t att_nav;
        payload_data_payload_t payload;
        sensor_raw_payload_t sensor_raw;
        thermal_event_payload_t thermal_evt;
        payload_ack_payload_t payload_ack;
        comint_payload_t comint;
        sun_sensor_payload_t sun;
    } data;
} telemetry_queue_item_t;

#endif // TELEMETRY_DATA_H
