#include "hk_task.h"
#include <string.h>
#include "freertos/FreeRTOS.h"
#include "freertos/queue.h"
#include "freertos/task.h"
#include "esp_log.h"
#include "esp_system.h"
#include "esp_timer.h"
#include "queues.h"
#include "pus.h"
#include "obc_time.h"
#include "hk/hk_sched.h"
#include "tasks/packetizer_task.h"
#include "tasks/sd_card_task.h"
#include "tasks/heltec_link_task.h"

/*
 * Task 5 on the flight OBC: binds the portable HK scheduler (hk/hk_sched.c)
 * to real sources, the downlink queue and PUS verification. Telecommands
 * arrive from the Heltec link task through a queue, so the scheduler is only
 * ever touched from this one task — no locking inside hk_sched.c needed.
 */

static const char *TAG = "HK";
#define HK_TICK_MS 20

typedef struct { uint8_t subtype; uint8_t len; uint8_t data[64]; } hk_tc_t;
static QueueHandle_t s_tcq;

/* Latest state, refreshed once per tick so one acquisition cycle reads one
   consistent snapshot. */
static eps_health_payload_t   s_eps;
static attitude_nav_payload_t s_att;
static payload_data_payload_t s_pay;
static sensor_raw_payload_t   s_raw;

static uint32_t now_ms(void) { return (uint32_t)(esp_timer_get_time() / 1000); }
static void utc(uint32_t *s, uint16_t *ms) { obc_time_now(s, ms); }

static int32_t gyro16(int axis) {                       /* 1/16 deg/s */
    if (s_raw.present & 0x01) return s_raw.bno_gyro[axis];
    if (s_raw.present & 0x04) return s_raw.mpu_gyro[axis] * 16 / 131;
    return 0;
}

static bool acquire(uint16_t pid, int32_t *v) {
    bool pl = s_pay.pi5_status != 0;                     /* payload link alive */
    bool imu = (s_raw.present & 0x05) != 0;
    uint16_t tcs = 0, txs = 0;
    heltec_link_counters(&tcs, &txs);
    switch (pid) {
    case 0x0101: *v = s_eps.battery_voltage; return s_eps.battery_voltage != 0;
    case 0x0102: *v = s_eps.battery_current; return true;
    /* No pack thermistor fitted yet: the BMP180 sits next to the battery,
       so its temperature is the best available proxy. Unavailable if absent. */
    case 0x0103: *v = s_raw.bmp_temp; return (s_raw.present & 0x02) != 0;
    case 0x0104: { int32_t a = 0; for (int i = 0; i < 6; i++) a += s_eps.solar_panel_currents[i];
                   *v = a < 0 ? 0 : a; return true; }
    case 0x0105: *v = 0; return false;                  /* 3V3 rail not instrumented */
    case 0x0106: *v = s_eps.eps_status; return true;
    case 0x0201: *v = s_att.quaternion_w; return imu;
    case 0x0202: *v = s_att.quaternion_x; return imu;
    case 0x0203: *v = s_att.quaternion_y; return imu;
    case 0x0204: *v = s_att.quaternion_z; return imu;
    case 0x0205: *v = gyro16(0); return imu;
    case 0x0206: *v = gyro16(1); return imu;
    case 0x0207: *v = gyro16(2); return imu;
    case 0x0208: *v = imu ? 2 : 0; return true;
    case 0x0301: *v = s_eps.obc_temperature; return true;
    case 0x0302: *v = (int32_t)obc_time_uptime_s(); return true;
    case 0x0303: *v = (int32_t)esp_get_free_heap_size(); return true;
    case 0x0304: *v = tcs; return true;
    case 0x0305: *v = (int32_t)obc_time_boot_count(); return true;
    case 0x0401: *v = 0; return false;                  /* RSSI lives on the Heltec (APID 0x500) */
    case 0x0402: *v = txs; return true;
    case 0x0403: *v = tcs; return true;
    case 0x0404: *v = 1; return true;
    case 0x0501: *v = s_pay.system_state; return pl;
    case 0x0502: *v = s_pay.cpu_temp; return pl;
    case 0x0503: *v = s_pay.storage_used_pct; return pl;
    case 0x0504: *v = s_pay.cpu_load_pct; return pl;
    }
    *v = 0;
    return false;
}

static bool send(const uint8_t *pkt, size_t len) {
    if (len > MAX_CCSDS_PACKET_SIZE) return true;       /* cannot happen: HK_MAX_PKT fits */
    lora_tx_item_t it;
    memcpy(it.data, pkt, len);
    it.size = (uint8_t)len;
    if (xQueueSend(lora_tx_queue, &it, 0) != pdTRUE) return false;   /* back-pressure -> HK buffer */
    sd_archive_packet(pkt, len);
    return true;
}

static void verify(bool ok, uint8_t st, uint8_t code) {
    pus_verify(ok ? PUS_ST1_EXEC_OK : PUS_ST1_EXEC_FAIL, st, code);
}

static void log_text(const char *m) { ESP_LOGI(TAG, "%s", m); }

void hk_task_submit_tc(uint8_t subtype, const uint8_t *data, uint16_t len) {
    if (!s_tcq) return;
    hk_tc_t tc = { .subtype = subtype, .len = (uint8_t)(len > 64 ? 64 : len) };
    memcpy(tc.data, data, tc.len);
    if (xQueueSend(s_tcq, &tc, 0) != pdTRUE) pus_verify(PUS_ST1_EXEC_FAIL, subtype, PUS_FAIL_UNAVAILABLE);
}

void hk_task(void *arg) {
    s_tcq = xQueueCreate(8, sizeof(hk_tc_t));
    hk_port_t port = { now_ms, utc, acquire, send, verify, NULL, log_text };
    packetizer_get_snapshot(&s_eps, &s_att, &s_pay, &s_raw);
    hk_init(&port);

    TickType_t last = xTaskGetTickCount();
    for (;;) {
        hk_tc_t tc;
        while (xQueueReceive(s_tcq, &tc, 0) == pdTRUE) hk_handle_tc(tc.subtype, tc.data, tc.len);
        packetizer_get_snapshot(&s_eps, &s_att, &s_pay, &s_raw);
        hk_tick();
        vTaskDelayUntil(&last, pdMS_TO_TICKS(HK_TICK_MS));
    }
}
