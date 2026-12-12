#include "payload_chain.h"
#include <math.h>
#include <stdio.h>
#include <string.h>
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#include "freertos/task.h"
#include "esp_log.h"
#include "obc_time.h"
#include "obc_mode.h"
#include "pus.h"
#include "drivers/pi_icd.h"
#include "tasks/rpi5_link_task.h"

static const char *TAG = "PL_CHAIN";

#define GRANT_MARGIN_S      20     /* grant = Pi's own estimate + margin   */
#define GRANT_MAX_S        180     /* hard ceiling on one hand-over        */
#define FIRE_TO_REQ_MAX_S   90     /* capture must ask for the channel     */
#define ADCS_STREAM_MS     200     /* 5 Hz ADCS to the Pi while it holds it */
#define GATE_TIMEOUT_MS   3000     /* heltec link must ack a pause/resume  */

typedef enum { PC_IDLE, PC_ARMED, PC_FIRED, PC_HANDOVER, PC_PAYLOAD_TX } pc_state_t;
static const char *STATE_NAME[] = {"IDLE", "ARMED", "FIRED", "HANDOVER", "PAYLOAD_TX"};

static SemaphoreHandle_t s_mx;
static adcs_snapshot_t s_snap;
static pc_state_t s_state = PC_IDLE;
static channel_policy_t s_policy = CHANNEL_EXCLUSIVE;
static volatile link_gate_t s_gate = LINK_RUN;

static uint16_t s_plan_id = 0;
static uint8_t  s_mode = 0;
static uint16_t s_duration = 0;
static TickType_t s_fire_at = 0, s_fired_at = 0, s_grant_until = 0, s_gate_since = 0;
static uint16_t s_grant_s = 0;
static uint8_t  s_release_result = 0;

#define LOCK()   xSemaphoreTake(s_mx, portMAX_DELAY)
#define UNLOCK() xSemaphoreGive(s_mx)

static void set_state(pc_state_t st) {
    if (st != s_state) ESP_LOGI(TAG, "%s -> %s", STATE_NAME[s_state], STATE_NAME[st]);
    s_state = st;
}

/* ------------------------------------------------------------ ADCS snapshot */
void payload_chain_note_attitude(const attitude_nav_payload_t *att, bool valid) {
    if (!s_mx) return;
    LOCK();
    s_snap.q[0] = att->quaternion_w; s_snap.q[1] = att->quaternion_x;
    s_snap.q[2] = att->quaternion_y; s_snap.q[3] = att->quaternion_z;
    if (valid) {
        float w = att->quaternion_w / 16384.0f, x = att->quaternion_x / 16384.0f;
        float y = att->quaternion_y / 16384.0f, z = att->quaternion_z / 16384.0f;
        float n = sqrtf(w * w + x * x + y * y + z * z);
        if (n > 0.5f) {
            w /= n; x /= n; y /= n; z /= n;
            float sp = 2.0f * (w * y - z * x);
            if (sp > 1.0f) sp = 1.0f;
            if (sp < -1.0f) sp = -1.0f;
            const float R2CD = 18000.0f / (float)M_PI;   /* rad -> 0.01 deg */
            s_snap.rpy_cdeg[0] = (int16_t)lrintf(atan2f(2 * (w * x + y * z), 1 - 2 * (x * x + y * y)) * R2CD);
            s_snap.rpy_cdeg[1] = (int16_t)lrintf(asinf(sp) * R2CD);
            s_snap.rpy_cdeg[2] = (int16_t)lrintf(atan2f(2 * (w * z + x * y), 1 - 2 * (y * y + z * z)) * R2CD);
            s_snap.valid |= ADCS_VALID_ATT;
        }
    } else {
        s_snap.valid &= ~ADCS_VALID_ATT;
    }
    UNLOCK();
}

void payload_chain_note_raw(const sensor_raw_payload_t *raw) {
    if (!s_mx) return;
    LOCK();
    if (raw->present & 0x01) {                 /* BNO055: already 1/16 dps */
        for (int i = 0; i < 3; i++) s_snap.gyro[i] = raw->bno_gyro[i];
        s_snap.valid |= ADCS_VALID_RATES;
    } else if (raw->present & 0x04) {          /* MPU: 131 LSB/dps -> 1/16 dps */
        for (int i = 0; i < 3; i++) s_snap.gyro[i] = (int16_t)(raw->mpu_gyro[i] * 16 / 131);
        s_snap.valid |= ADCS_VALID_RATES;
    } else {
        s_snap.valid &= ~ADCS_VALID_RATES;
    }
    UNLOCK();
}

void payload_chain_get_snapshot(adcs_snapshot_t *out) {
    LOCK();
    *out = s_snap;
    UNLOCK();
    obc_time_now(&out->t_s, &out->t_ms);
    if (obc_time_is_valid()) out->valid |= ADCS_VALID_TIME;
    else out->valid &= ~ADCS_VALID_TIME;
}

/* 27-byte binary ADCS record streamed to the Pi (ICD ADCS_UPDATE). */
static size_t snapshot_to_wire(const adcs_snapshot_t *s, uint8_t *b) {
    size_t p = 0;
    b[p++] = s->t_s >> 24; b[p++] = s->t_s >> 16; b[p++] = s->t_s >> 8; b[p++] = s->t_s;
    b[p++] = s->t_ms >> 8; b[p++] = s->t_ms;
    for (int i = 0; i < 4; i++) { b[p++] = (uint16_t)s->q[i] >> 8; b[p++] = s->q[i] & 0xFF; }
    for (int i = 0; i < 3; i++) { b[p++] = (uint16_t)s->rpy_cdeg[i] >> 8; b[p++] = s->rpy_cdeg[i] & 0xFF; }
    for (int i = 0; i < 3; i++) { b[p++] = (uint16_t)s->gyro[i] >> 8; b[p++] = s->gyro[i] & 0xFF; }
    b[p++] = s->valid;
    return p;   /* 6 + 8 + 6 + 6 + 1 = 27 */
}

/* --------------------------------------------------------- telecommands */
bool payload_chain_schedule(uint16_t delay_s, uint8_t mode, uint16_t duration_s) {
    if (delay_s == 0 || delay_s > 3600 || mode > 1 || duration_s == 0 || duration_s > 120) {
        pus_event(PUS_SEV_LOW, PUS_EVT_IMAGING_FAILED, 1, 0);         /* 1 = bad args */
        return false;
    }
    LOCK();
    bool busy = s_state != PC_IDLE && s_state != PC_ARMED;
    if (!busy) {
        s_plan_id++;
        s_mode = mode;
        s_duration = duration_s;
        s_fire_at = xTaskGetTickCount() + pdMS_TO_TICKS((uint32_t)delay_s * 1000);
        set_state(PC_ARMED);
    }
    uint16_t plan = s_plan_id;
    UNLOCK();
    if (busy) {
        pus_event(PUS_SEV_LOW, PUS_EVT_IMAGING_FAILED, 2, 0);         /* 2 = busy */
        return false;
    }
    ESP_LOGI(TAG, "plan #%u: %s in %u s (dur %u s)", plan, mode ? "VIDEO" : "STILL", delay_s, duration_s);
    pus_event(PUS_SEV_INFO, PUS_EVT_IMAGING_SCHEDULED, delay_s, plan);
    return true;
}

void payload_chain_set_policy(channel_policy_t p) {
    s_policy = p;
    ESP_LOGI(TAG, "channel policy %s", p == CHANNEL_SHARED ? "SHARED (bonus)" : "EXCLUSIVE");
}

/* ------------------------------------------------------- from the Pi */
static void send_grant(uint8_t granted, uint16_t max_s) {
    uint8_t pl[4] = { granted, (uint8_t)s_policy, max_s >> 8, max_s & 0xFF };
    rpi5_send_frame(PI_PKT_CHANNEL_GRANT, pl, sizeof(pl));
}

void payload_chain_on_channel_request(uint8_t kind, uint32_t bytes, uint16_t est_s) {
    uint16_t grant_s = est_s + GRANT_MARGIN_S;
    if (grant_s > GRANT_MAX_S) grant_s = GRANT_MAX_S;
    ESP_LOGI(TAG, "Pi requests channel: kind %u, %lu bytes, ~%u s", kind, (unsigned long)bytes, est_s);

    LOCK();
    bool refuse = !obc_mode_payload_allowed() || s_state == PC_HANDOVER || s_state == PC_PAYLOAD_TX;
    if (!refuse) {
        s_grant_s = grant_s;
        if (s_policy == CHANNEL_SHARED) {
            s_grant_until = xTaskGetTickCount() + pdMS_TO_TICKS((uint32_t)grant_s * 1000);
            set_state(PC_PAYLOAD_TX);
        } else {
            s_gate = LINK_PAUSE_REQ;            /* heltec task flushes, then pauses */
            s_gate_since = xTaskGetTickCount();
            set_state(PC_HANDOVER);
        }
    }
    channel_policy_t pol = s_policy;
    UNLOCK();

    if (refuse) {
        pus_event(PUS_SEV_LOW, PUS_EVT_CHANNEL_DENIED, obc_mode_payload_allowed() ? 2 : 1, kind);
        send_grant(0, 0);
        return;
    }
    /* Announce before the link goes quiet: in EXCLUSIVE mode this is the last
       report the ground sees until the hand-back. */
    pus_event(PUS_SEV_INFO, PUS_EVT_CHANNEL_HANDOVER, pol, grant_s);
    if (pol == CHANNEL_SHARED) send_grant(1, grant_s);
}

void payload_chain_on_channel_release(uint8_t result, uint32_t bytes) {
    ESP_LOGI(TAG, "Pi releases channel: result %u, %lu bytes sent", result, (unsigned long)bytes);
    LOCK();
    s_release_result = result;
    if (s_state == PC_PAYLOAD_TX || s_state == PC_HANDOVER) {
        if (s_gate == LINK_RUN) {
            set_state(PC_IDLE);
            UNLOCK();
            pus_event(PUS_SEV_INFO, PUS_EVT_CHANNEL_RESUMED, 0, result);
            return;
        }
        s_gate = LINK_RESUME_REQ;
        s_gate_since = xTaskGetTickCount();
    }
    UNLOCK();
}

/* ------------------------------------------------- heltec link handshake */
link_gate_t payload_chain_link_gate(void) { return s_gate; }

void payload_chain_link_paused(void) {
    LOCK();
    if (s_gate == LINK_PAUSE_REQ) {
        s_gate = LINK_PAUSED;
        s_grant_until = xTaskGetTickCount() + pdMS_TO_TICKS((uint32_t)s_grant_s * 1000);
        set_state(PC_PAYLOAD_TX);
    }
    uint16_t g = s_grant_s;
    UNLOCK();
    send_grant(1, g);
}

void payload_chain_link_resumed(uint16_t replayed) {
    LOCK();
    s_gate = LINK_RUN;
    set_state(PC_IDLE);
    uint8_t res = s_release_result;
    UNLOCK();
    pus_event(PUS_SEV_INFO, PUS_EVT_CHANNEL_RESUMED, replayed, res);
}

/* ------------------------------------------------------------- task */
static void fire_capture(void) {
    adcs_snapshot_t s;
    payload_chain_get_snapshot(&s);
    char args[200];
    int n = snprintf(args, sizeof(args),
        "plan=%u;adcs_t=%lu.%03u;q=%.4f,%.4f,%.4f,%.4f;rpy=%.2f,%.2f,%.2f;"
        "gyro=%.2f,%.2f,%.2f;adcs_valid=%u;downlink=1",
        s_plan_id, (unsigned long)s.t_s, s.t_ms,
        s.q[0] / 16384.0, s.q[1] / 16384.0, s.q[2] / 16384.0, s.q[3] / 16384.0,
        s.rpy_cdeg[0] / 100.0, s.rpy_cdeg[1] / 100.0, s.rpy_cdeg[2] / 100.0,
        s.gyro[0] / 16.0, s.gyro[1] / 16.0, s.gyro[2] / 16.0, s.valid);
    if (s_mode == 1 && n > 0 && n < (int)sizeof(args) - 24)
        snprintf(args + n, sizeof(args) - n, ";dur=%u;timeout_sec=%u", s_duration, s_duration + 60);
    rpi5_send_action(s_mode == 1 ? "STREAM_VIDEO" : "CAPTURE_OPTICAL", args);
    pus_event(PUS_SEV_INFO, PUS_EVT_IMAGING_FIRED, s_mode, s_plan_id);
}

static void payload_chain_task(void *arg) {
    TickType_t last_stream = 0;
    for (;;) {
        vTaskDelay(pdMS_TO_TICKS(50));
        TickType_t now = xTaskGetTickCount();

        LOCK();
        pc_state_t st = s_state;
        bool fire = (st == PC_ARMED) && (int32_t)(now - s_fire_at) >= 0;
        if (fire) { set_state(PC_FIRED); s_fired_at = now; }
        bool fire_stale = (st == PC_FIRED) &&
                          (now - s_fired_at) > pdMS_TO_TICKS((FIRE_TO_REQ_MAX_S + s_duration) * 1000);
        if (fire_stale) set_state(PC_IDLE);
        bool expired = (st == PC_PAYLOAD_TX) && (int32_t)(now - s_grant_until) >= 0;
        bool expired_shared = false;
        if (expired) {
            s_release_result = 0xFF;            /* revoked by OBC */
            if (s_gate == LINK_PAUSED) { s_gate = LINK_RESUME_REQ; s_gate_since = now; }
            else { set_state(PC_IDLE); expired_shared = true; }
        }
        link_gate_t gate = s_gate;
        bool gate_stuck = (gate == LINK_PAUSE_REQ || gate == LINK_RESUME_REQ) &&
                          (now - s_gate_since) > pdMS_TO_TICKS(GATE_TIMEOUT_MS);
        UNLOCK();

        if (fire) fire_capture();
        if (fire_stale) pus_event(PUS_SEV_MEDIUM, PUS_EVT_IMAGING_FAILED, 3, s_plan_id); /* 3 = no request */
        if (expired) {
            ESP_LOGW(TAG, "grant expired — revoking channel from payload");
            if (expired_shared) pus_event(PUS_SEV_MEDIUM, PUS_EVT_CHANNEL_RESUMED, 0, 0xFF);
        }
        /* The Heltec link task performs the pause/resume. If it has not done
           so in 3 s, do not strand either side: complete the step here. */
        if (gate_stuck) {
            ESP_LOGW(TAG, "heltec link did not acknowledge gate %d — forcing", (int)gate);
            if (gate == LINK_PAUSE_REQ) payload_chain_link_paused();
            else payload_chain_link_resumed(0);
        }

        /* While the payload holds the channel, keep its ADCS view live. */
        if ((st == PC_PAYLOAD_TX || st == PC_HANDOVER) &&
            (now - last_stream) >= pdMS_TO_TICKS(ADCS_STREAM_MS)) {
            last_stream = now;
            adcs_snapshot_t s;
            payload_chain_get_snapshot(&s);
            uint8_t w[32];
            rpi5_send_frame(PI_PKT_ADCS_UPDATE, w, (uint8_t)snapshot_to_wire(&s, w));
        }
    }
}

void payload_chain_init(void) {
    s_mx = xSemaphoreCreateMutex();
    memset(&s_snap, 0, sizeof(s_snap));
    s_snap.q[0] = 16384;
    xTaskCreate(payload_chain_task, "pl_chain", 4096, NULL, 4, NULL);
}
