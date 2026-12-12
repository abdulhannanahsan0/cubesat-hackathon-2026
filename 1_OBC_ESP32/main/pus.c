#include "pus.h"
#include <string.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/queue.h"
#include "esp_log.h"

static const char *TAG = "PUS";

/* A pending S1/S5 report, pre-serialised into its user-data bytes. The
   packetizer owns packet framing; this module only produces payloads. */
typedef struct {
    uint8_t service;
    uint8_t subtype;
    uint8_t len;
    uint8_t data[8];
} pus_report_t;

static QueueHandle_t s_reports = NULL;
static uint32_t s_dropped = 0;

void pus_init(void) {
    if (!s_reports) s_reports = xQueueCreate(16, sizeof(pus_report_t));
    if (!s_reports) ESP_LOGE(TAG, "report queue alloc failed — events will not downlink");
}

uint8_t *pus_write_tm_header(uint8_t *dst, uint8_t service, uint8_t subtype,
                             uint32_t t_s, uint16_t t_ms)
{
    static uint16_t msg_counter = 0;
    *dst++ = PUS_VERSION_TM;
    *dst++ = service;
    *dst++ = subtype;
    *dst++ = msg_counter >> 8;   *dst++ = msg_counter & 0xFF;
    msg_counter++;
    *dst++ = (t_s >> 24) & 0xFF; *dst++ = (t_s >> 16) & 0xFF;
    *dst++ = (t_s >> 8)  & 0xFF; *dst++ =  t_s        & 0xFF;
    *dst++ = t_ms >> 8;          *dst++ = t_ms & 0xFF;
    return dst;
}

static void enqueue(const pus_report_t *r) {
    if (!s_reports) return;
    /* Never block a producer: an event report is diagnostic, and stalling
       the sensor task to deliver one would be worse than losing it. */
    if (xQueueSend(s_reports, r, 0) != pdTRUE) {
        if (++s_dropped == 1)
            ESP_LOGW(TAG, "report queue full — dropping events (will not repeat this warning)");
    }
}

void pus_event(uint8_t severity, uint16_t event_id, uint16_t p1, uint16_t p2) {
    pus_report_t r = { .service = PUS_SVC_EVENT, .subtype = severity, .len = 6 };
    r.data[0] = event_id >> 8; r.data[1] = event_id & 0xFF;
    r.data[2] = p1 >> 8;       r.data[3] = p1 & 0xFF;
    r.data[4] = p2 >> 8;       r.data[5] = p2 & 0xFF;
    enqueue(&r);
    ESP_LOGI(TAG, "EVT sev=%u id=0x%04X p=(%u,%u)", severity, event_id, p1, p2);
}

void pus_verify(uint8_t subtype, uint8_t tc_id, uint8_t failure_code) {
    pus_report_t r = { .service = PUS_SVC_VERIFICATION, .subtype = subtype, .len = 2 };
    r.data[0] = tc_id;
    r.data[1] = failure_code;
    enqueue(&r);
}

size_t pus_pop_report(uint8_t *buf, size_t max) {
    if (!s_reports || max < 3) return 0;
    pus_report_t r;
    if (xQueueReceive(s_reports, &r, 0) != pdTRUE) return 0;
    if ((size_t)r.len + 2 > max) return 0;
    /* [service][subtype][data...] — the packetizer reads the first two bytes
       to fill the PUS header, then ships the rest as user data. */
    buf[0] = r.service;
    buf[1] = r.subtype;
    memcpy(buf + 2, r.data, r.len);
    return (size_t)r.len + 2;
}
