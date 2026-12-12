#include "espnow_comm.h"
#include "config.h"
#include "tc_handler.h"
#include <WiFi.h>
#include <esp_now.h>
#include <esp_wifi.h>
#include <esp_idf_version.h>

//
// ESP-NOW driver for the satellite transceiver.
//
//   * RX : the ESP-NOW receive callback runs in the Wi-Fi task, so it only
//          copies the frame into a small ring; link_update() (loop context)
//          validates and dispatches it — handle_tc_packet() may block for
//          a reboot, which must never happen inside the Wi-Fi task.
//   * TX : one frame in flight at a time. The send callback reports the
//          MAC-layer result; the next frame is only handed to ESP-NOW once
//          the previous one is confirmed or timed out, so the driver's own
//          internal queue can never overflow and silently drop telemetry.
//

static const uint8_t BROADCAST_MAC[6] = {0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF};
static uint8_t peer_mac[6];
static bool peer_known = false;
static bool radio_ok = false;

static bool tx_enabled = true;
static bool suspended = false;
static volatile uint16_t tx_failures = 0;

void link_set_tx_enabled(bool en) { tx_enabled = en; }
bool link_tx_is_enabled(void)     { return tx_enabled; }
void link_set_suspended(bool s) {
    if (s != suspended)
        Serial.printf("[LINK] downlink %s\n", s ? "SUSPENDED (payload owns the channel)" : "RESUMED");
    suspended = s;
}
bool link_is_suspended(void) { return suspended; }
bool link_is_ok() { return radio_ok; }
bool link_peer_known() { return peer_known; }
uint16_t link_tx_failures(void) { return tx_failures; }

// ---------------------------------------------------------------- RX ring
#define RX_RING 8
static uint8_t  rx_buf[RX_RING][ESPNOW_MAX_FRAME];
static uint8_t  rx_len[RX_RING];
static uint8_t  rx_mac[RX_RING][6];
static int8_t   rx_rssi[RX_RING];
static volatile uint8_t rx_head = 0, rx_tail = 0;
static volatile int8_t  last_mgmt_rssi = 0;

static void rx_push(const uint8_t *mac, const uint8_t *data, int len, int rssi) {
    if (len < ESPNOW_HDR_LEN + 7 || len > ESPNOW_MAX_FRAME) return;
    if (data[0] != 'C' || data[1] != 'S' || data[2] != ESPNOW_NET_ID) return;
    uint8_t next = (rx_head + 1) % RX_RING;
    if (next == rx_tail) return;               // ring full: drop newest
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
/* IDF 4.x (Arduino core 2.x) does not hand RSSI to the ESP-NOW callback.
   ESP-NOW frames are 802.11 action (management) frames, so a promiscuous
   management-frame hook sees the same frame first and records its RSSI. */
static void on_promisc(void *buf, wifi_promiscuous_pkt_type_t type) {
    if (type != WIFI_PKT_MGMT) return;
    last_mgmt_rssi = ((wifi_promiscuous_pkt_t *)buf)->rx_ctrl.rssi;
}
static void on_recv(const uint8_t *mac, const uint8_t *data, int len) {
    rx_push(mac, data, len, last_mgmt_rssi);
}
#endif

// ---------------------------------------------------------------- TX
#define TX_QUEUE_SIZE 32
static uint8_t tx_queue[TX_QUEUE_SIZE][ESPNOW_MAX_FRAME];
static uint8_t tx_lengths[TX_QUEUE_SIZE];
static uint8_t tx_head = 0, tx_tail = 0;
static volatile bool tx_in_flight = false;
static volatile bool tx_last_ok = false;
static uint32_t tx_start_ms = 0;
static uint8_t tx_seq = 0;

#if ESP_IDF_VERSION >= ESP_IDF_VERSION_VAL(5, 5, 0)
static void on_sent(const wifi_tx_info_t *, esp_now_send_status_t status) {
#else
static void on_sent(const uint8_t *, esp_now_send_status_t status) {
#endif
    tx_last_ok = (status == ESP_NOW_SEND_SUCCESS);
    if (!tx_last_ok) tx_failures++;          // no MAC ACK after retries
    tx_in_flight = false;
}

uint8_t link_queue_depth() {
    return (uint8_t)((tx_head + TX_QUEUE_SIZE - tx_tail) % TX_QUEUE_SIZE);
}
bool link_tx_idle() { return tx_head == tx_tail && !tx_in_flight; }

void link_queue_tx(const uint8_t* data, size_t length) {
    if (!data || length == 0 || length + ESPNOW_HDR_LEN > ESPNOW_MAX_FRAME) return;
    uint8_t next_head = (tx_head + 1) % TX_QUEUE_SIZE;
    if (next_head == tx_tail) tx_tail = (tx_tail + 1) % TX_QUEUE_SIZE;   // drop oldest
    uint8_t *f = tx_queue[tx_head];
    f[0] = 'C'; f[1] = 'S'; f[2] = ESPNOW_NET_ID; f[3] = tx_seq++;
    memcpy(f + ESPNOW_HDR_LEN, data, length);
    tx_lengths[tx_head] = (uint8_t)(length + ESPNOW_HDR_LEN);
    tx_head = next_head;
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
    esp_wifi_set_promiscuous(true);            // required to force the channel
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
        Serial.println("[LINK] esp_now_init FAILED");
        radio_ok = false;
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
    Serial.printf("[LINK] ESP-NOW up: ch %d, net 0x%02X, own MAC %s%s\n",
                  ESPNOW_CHANNEL, ESPNOW_NET_ID, WiFi.macAddress().c_str(),
                  ESPNOW_LONG_RANGE ? ", LR mode" : "");
}

void link_update() {
    if (!radio_ok) return;

    // 1. Drain received frames.
    while (rx_tail != rx_head) {
        uint8_t i = rx_tail;
        if (!peer_known || memcmp(peer_mac, rx_mac[i], 6) != 0) {
            memcpy(peer_mac, rx_mac[i], 6);
            add_peer(peer_mac);
            peer_known = true;
            Serial.printf("[LINK] ground station peer %02X:%02X:%02X:%02X:%02X:%02X\n",
                          peer_mac[0], peer_mac[1], peer_mac[2],
                          peer_mac[3], peer_mac[4], peer_mac[5]);
        }
        rssi_last_rx = rx_rssi[i];
        link_rx_count++;
        handle_tc_packet(rx_buf[i] + ESPNOW_HDR_LEN, rx_len[i] - ESPNOW_HDR_LEN);
        rx_tail = (rx_tail + 1) % RX_RING;
    }

    // 2. Previous frame still on the air? Give it 50 ms for the MAC ACK.
    if (tx_in_flight) {
        if (millis() - tx_start_ms < 50) return;
        tx_in_flight = false;
        tx_last_ok = false;
    }

    // 3. One frame per pass. Under TX inhibit the queue is drained without
    //    radiating (as before); while suspended it is held for later.
    if (tx_head == tx_tail || suspended) return;
    if (tx_enabled) {
        const uint8_t *dst = peer_known ? peer_mac : BROADCAST_MAC;
        tx_in_flight = true;
        tx_start_ms = millis();
        esp_err_t e = esp_now_send(dst, tx_queue[tx_tail], tx_lengths[tx_tail]);
        if (e != ESP_OK) {
            tx_in_flight = false;
            tx_failures++;
            return;                           // keep the frame, retry next pass
        }
        link_tx_count++;
    }
    tx_tail = (tx_tail + 1) % TX_QUEUE_SIZE;
}
