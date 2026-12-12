#include "espnow_comm.h"
#include "config.h"
#include "decoder.h"
#include <WiFi.h>
#include <esp_now.h>
#include <esp_wifi.h>
#include <esp_idf_version.h>

//
// Ground station ESP-NOW driver. Same structure as the satellite side:
// the receive callback (Wi-Fi task) only copies frames into a ring, and
// link_loop() decodes them in loop context, so decode_telemetry()'s
// Serial printing never runs inside the Wi-Fi task.
//

static const uint8_t BROADCAST_MAC[6] = {0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF};
static uint8_t peer_mac[6];
static bool peer_known = false;
static bool radio_ok = false;
static uint8_t tx_seq = 0;
static volatile uint32_t tx_ok = 0, tx_fail = 0;
static uint32_t rx_frames = 0;
static volatile uint32_t rx_foreign = 0;
static uint32_t last_rx_ms = 0;

bool link_peer_known() { return peer_known; }

#define RX_RING 16
static uint8_t  rx_buf[RX_RING][ESPNOW_MAX_FRAME];
static uint8_t  rx_len[RX_RING];
static uint8_t  rx_mac[RX_RING][6];
static int8_t   rx_rssi[RX_RING];
static volatile uint8_t rx_head = 0, rx_tail = 0;
static volatile int8_t  last_mgmt_rssi = 0;

static void rx_push(const uint8_t *mac, const uint8_t *data, int len, int rssi) {
    if (len < ESPNOW_HDR_LEN + 7 || len > ESPNOW_MAX_FRAME) return;
    if (data[0] != 'C' || data[1] != 'S' || data[2] != ESPNOW_NET_ID) { rx_foreign++; return; }
    uint8_t next = (rx_head + 1) % RX_RING;
    if (next == rx_tail) return;
    memcpy(rx_buf[rx_head], data, len);
    memcpy(rx_mac[rx_head], mac, 6);
    rx_len[rx_head] = (uint8_t)len;
    rx_rssi[rx_head] = (int8_t)rssi;
    rx_head = next;
}

#if ESP_IDF_VERSION >= ESP_IDF_VERSION_VAL(5, 0, 0)
static void on_recv(const esp_now_recv_info_t *info, const uint8_t *data, int len) {
    rx_push(info->src_addr, data, len, info->rx_ctrl ? info->rx_ctrl->rssi : 0);
}
#else
static void on_promisc(void *buf, wifi_promiscuous_pkt_type_t type) {
    if (type != WIFI_PKT_MGMT) return;
    last_mgmt_rssi = ((wifi_promiscuous_pkt_t *)buf)->rx_ctrl.rssi;
}
static void on_recv(const uint8_t *mac, const uint8_t *data, int len) {
    rx_push(mac, data, len, last_mgmt_rssi);
}
#endif

#if ESP_IDF_VERSION >= ESP_IDF_VERSION_VAL(5, 5, 0)
static void on_sent(const wifi_tx_info_t *, esp_now_send_status_t status) {
#else
static void on_sent(const uint8_t *, esp_now_send_status_t status) {
#endif
    if (status == ESP_NOW_SEND_SUCCESS) tx_ok++; else tx_fail++;
}

static void add_peer(const uint8_t *mac) {
    esp_now_peer_info_t p = {};
    memcpy(p.peer_addr, mac, 6);
    p.channel = ESPNOW_CHANNEL;
    p.ifidx = WIFI_IF_STA;
    p.encrypt = false;
    if (!esp_now_is_peer_exist(mac)) esp_now_add_peer(&p);
}

void link_init() {
    WiFi.mode(WIFI_STA);
    WiFi.disconnect();
    esp_wifi_set_promiscuous(true);
    esp_wifi_set_channel(ESPNOW_CHANNEL, WIFI_SECOND_CHAN_NONE);
#if ESP_IDF_VERSION >= ESP_IDF_VERSION_VAL(5, 0, 0)
    esp_wifi_set_promiscuous(false);
#else
    wifi_promiscuous_filter_t flt = { .filter_mask = WIFI_PROMIS_FILTER_MASK_MGMT };
    esp_wifi_set_promiscuous_filter(&flt);
    esp_wifi_set_promiscuous_rx_cb(on_promisc);
#endif
#if ESPNOW_LONG_RANGE
    esp_wifi_set_protocol(WIFI_IF_STA, WIFI_PROTOCOL_11B | WIFI_PROTOCOL_11G |
                                       WIFI_PROTOCOL_11N | WIFI_PROTOCOL_LR);
#endif
    esp_wifi_set_max_tx_power(ESPNOW_TX_POWER_QDBM);

    if (esp_now_init() != ESP_OK) {
        Serial.println("{\"type\":\"ERR\",\"msg\":\"esp_now_init failed\"}");
        return;
    }
    esp_now_register_recv_cb(on_recv);
    esp_now_register_send_cb(on_sent);
    add_peer(BROADCAST_MAC);
#ifdef ESPNOW_PEER_MAC
    static const uint8_t fixed[6] = ESPNOW_PEER_MAC;
    memcpy(peer_mac, fixed, 6);
    add_peer(peer_mac);
    peer_known = true;
#endif
    radio_ok = true;
    Serial.printf("{\"type\":\"INFO\",\"msg\":\"ESP-NOW ground link up: ch %d net 0x%02X MAC %s\"}\n",
                  ESPNOW_CHANNEL, ESPNOW_NET_ID, WiFi.macAddress().c_str());
}

void link_transmit_packet(const uint8_t *data, size_t length) {
    if (!radio_ok || length + ESPNOW_HDR_LEN > ESPNOW_MAX_FRAME) return;
    uint8_t f[ESPNOW_MAX_FRAME];
    f[0] = 'C'; f[1] = 'S'; f[2] = ESPNOW_NET_ID; f[3] = tx_seq++;
    memcpy(f + ESPNOW_HDR_LEN, data, length);
    /* Before the satellite has been heard, TCs go out broadcast so the very
       first command (e.g. PING) still reaches it. */
    esp_err_t e = esp_now_send(peer_known ? peer_mac : BROADCAST_MAC, f, length + ESPNOW_HDR_LEN);
    if (e != ESP_OK) {
        tx_fail++;
        Serial.printf("{\"type\":\"ERR\",\"msg\":\"esp_now_send %d\"}\n", (int)e);
    }
}

void link_loop() {
    while (rx_tail != rx_head) {
        uint8_t i = rx_tail;
        if (!peer_known || memcmp(peer_mac, rx_mac[i], 6) != 0) {
            memcpy(peer_mac, rx_mac[i], 6);
            add_peer(peer_mac);
            peer_known = true;
            Serial.printf("{\"type\":\"INFO\",\"msg\":\"satellite peer %02X:%02X:%02X:%02X:%02X:%02X\"}\n",
                          peer_mac[0], peer_mac[1], peer_mac[2], peer_mac[3], peer_mac[4], peer_mac[5]);
        }
        rx_frames++;
        last_rx_ms = millis();
        gs_last_rssi = rx_rssi[i];
        decode_telemetry(rx_buf[i] + ESPNOW_HDR_LEN, rx_len[i] - ESPNOW_HDR_LEN, rx_rssi[i], 0.0f);
        rx_tail = (rx_tail + 1) % RX_RING;
    }
}

void link_print_status_json() {
    Serial.printf("{\"status\":\"ok\",\"link\":{\"type\":\"ESP-NOW\",\"channel\":%d,\"net_id\":%u,"
                  "\"peer\":\"%02X:%02X:%02X:%02X:%02X:%02X\",\"peer_known\":%s,\"rssi\":%.0f,"
                  "\"last_rx_ms_ago\":%lu},\"stats\":{\"rx\":%lu,\"crc_err\":%lu,\"foreign\":%lu,"
                  "\"tx_ok\":%lu,\"tx_fail\":%lu,\"uptime\":%lu}}\n",
                  ESPNOW_CHANNEL, ESPNOW_NET_ID,
                  peer_mac[0], peer_mac[1], peer_mac[2], peer_mac[3], peer_mac[4], peer_mac[5],
                  peer_known ? "true" : "false", gs_last_rssi,
                  (unsigned long)(last_rx_ms ? millis() - last_rx_ms : 0),
                  (unsigned long)rx_frames, (unsigned long)crcErrors, (unsigned long)rx_foreign,
                  (unsigned long)tx_ok, (unsigned long)tx_fail, millis() / 1000);
}
