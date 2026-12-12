/* BENCH TEST BUILD ONLY - see bench_wifi.h. Compiled to nothing unless OBC_BENCH_WIFI=1. */
#include "bench_wifi.h"
#if OBC_BENCH_WIFI
#include <string.h>
#include <errno.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_log.h"
#include "esp_wifi.h"
#include "esp_event.h"
#include "esp_netif.h"
#include "lwip/sockets.h"
#include "nvs.h"
#include "esp_system.h"

static const char *TAG = "BENCH_WIFI";

/* ESP32 runs its own access point unless a network is given at build time: either an optional
   main/bench_wifi_creds.h with  #define BENCH_WIFI_SSID "name"  /  #define BENCH_WIFI_PASS "pass",
   or build_flags -DBENCH_WIFI_SSID=\"name\" -DBENCH_WIFI_PASS=\"pass\". (2.4 GHz networks only.) */
#if __has_include("bench_wifi_creds.h")
#include "bench_wifi_creds.h"
#endif
#ifndef BENCH_WIFI_SSID
#define BENCH_WIFI_SSID ""
#endif
#ifndef BENCH_WIFI_PASS
#define BENCH_WIFI_PASS ""
#endif
#define AP_SSID "CUBESAT-1"
#ifndef AP_PASS
#define AP_PASS "change-me-bench"   /* bench-only access point; override with -DAP_PASS=\"...\" */
#endif

static volatile int s_gs = -1, s_pi = -1;
static char s_ssid[33], s_pass[65];

static void wifi_event(void *arg, esp_event_base_t base, int32_t id, void *data)
{
    if (base == WIFI_EVENT && id == WIFI_EVENT_AP_STACONNECTED)
        ESP_LOGI(TAG, "a laptop joined %s", AP_SSID);
    else if (base == WIFI_EVENT && id == WIFI_EVENT_STA_DISCONNECTED) {
        ESP_LOGW(TAG, "not connected to %s - retrying (wrong password? 5 GHz-only hotspot?)", s_ssid);
        esp_wifi_connect();
    } else if (base == IP_EVENT && id == IP_EVENT_STA_GOT_IP) {
        ip_event_got_ip_t *e = (ip_event_got_ip_t *)data;
        ESP_LOGW(TAG, "joined %s as " IPSTR " - GS: socket://" IPSTR ":4000  Pi: socket://" IPSTR ":5000",
                 s_ssid, IP2STR(&e->ip_info.ip), IP2STR(&e->ip_info.ip), IP2STR(&e->ip_info.ip));
    }
}

/* One client per port; a new connection replaces the old one (a laptop that rebooted just reconnects). */
static void server_task(void *arg)
{
    int port = (int)(intptr_t)arg;
    volatile int *slot = port == 4000 ? &s_gs : &s_pi;
    int ls = socket(AF_INET, SOCK_STREAM, IPPROTO_IP);
    int yes = 1;
    setsockopt(ls, SOL_SOCKET, SO_REUSEADDR, &yes, sizeof yes);
    struct sockaddr_in a = { .sin_family = AF_INET, .sin_port = htons(port), .sin_addr.s_addr = htonl(INADDR_ANY) };
    if (bind(ls, (struct sockaddr *)&a, sizeof a) || listen(ls, 1)) {
        ESP_LOGE(TAG, "port %d: bind/listen failed (%d)", port, errno);
        vTaskDelete(NULL);
    }
    for (;;) {
        struct sockaddr_in peer; socklen_t pl = sizeof peer;
        int c = accept(ls, (struct sockaddr *)&peer, &pl);
        if (c < 0) { vTaskDelay(pdMS_TO_TICKS(100)); continue; }
        setsockopt(c, IPPROTO_TCP, TCP_NODELAY, &yes, sizeof yes);
        int old = *slot;
        *slot = c;
        if (old >= 0) close(old);
        ESP_LOGW(TAG, "%s connected from %s (port %d)", port == 4000 ? "ground station" : "payload computer",
                 inet_ntoa(peer.sin_addr), port);
    }
}

static void drop(volatile int *slot, int s)
{
    if (*slot == s) { *slot = -1; close(s); }
}

static void send_all(volatile int *slot, const void *buf, size_t n)
{
    int s = *slot;
    const uint8_t *p = buf;
    while (s >= 0 && n) {
        int w = send(s, p, n, MSG_DONTWAIT);
        if (w > 0) { p += w; n -= w; continue; }
        if (w < 0 && (errno == EAGAIN || errno == EWOULDBLOCK)) { vTaskDelay(1); continue; }
        drop(slot, s);
        return;
    }
}

bool bench_wifi_gs_connected(void) { return s_gs >= 0; }
void bench_wifi_gs_send(const void *buf, size_t n) { send_all(&s_gs, buf, n); }
void bench_wifi_pi_send(const void *buf, size_t n) { send_all(&s_pi, buf, n); }

int bench_wifi_gs_recv(uint8_t *buf, size_t max)
{
    int s = s_gs;
    if (s < 0) return 0;
    int r = recv(s, buf, max, MSG_DONTWAIT);
    if (r > 0) return r;
    if (r == 0 || (errno != EAGAIN && errno != EWOULDBLOCK)) drop(&s_gs, s);
    return 0;
}

int bench_wifi_pi_recv(uint8_t *buf, size_t max, int timeout_ms)
{
    int s = s_pi;
    if (s < 0) { vTaskDelay(pdMS_TO_TICKS(timeout_ms)); return 0; }
    struct timeval tv = { .tv_sec = timeout_ms / 1000, .tv_usec = (timeout_ms % 1000) * 1000 };
    fd_set fs; FD_ZERO(&fs); FD_SET(s, &fs);
    if (select(s + 1, &fs, NULL, NULL, &tv) <= 0) return 0;
    int r = recv(s, buf, max, 0);
    if (r > 0) return r;
    drop(&s_pi, s);
    return 0;
}

void bench_wifi_set_network(const char *ssid, const char *pass)
{
    nvs_handle_t h;
    if (nvs_open("benchwifi", NVS_READWRITE, &h) == ESP_OK) {
        nvs_set_str(h, "ssid", ssid);
        nvs_set_str(h, "pass", pass);
        nvs_commit(h);
        nvs_close(h);
    }
    ESP_LOGW(TAG, "Wi-Fi set to %s - restarting", ssid[0] ? ssid : "own network " AP_SSID);
    vTaskDelay(pdMS_TO_TICKS(300));
    esp_restart();
}

void bench_wifi_start(void)
{
    /* network: saved over USB (NVS) > build-time BENCH_WIFI_SSID > own access point */
    strncpy(s_ssid, BENCH_WIFI_SSID, sizeof s_ssid - 1);
    strncpy(s_pass, BENCH_WIFI_PASS, sizeof s_pass - 1);
    nvs_handle_t h;
    if (nvs_open("benchwifi", NVS_READONLY, &h) == ESP_OK) {
        size_t n1 = sizeof s_ssid, n2 = sizeof s_pass;
        char a[33] = {0}, b[65] = {0};
        if (nvs_get_str(h, "ssid", a, &n1) == ESP_OK && nvs_get_str(h, "pass", b, &n2) == ESP_OK) {
            strcpy(s_ssid, a);
            strcpy(s_pass, b);
        }
        nvs_close(h);
    }
    ESP_ERROR_CHECK(esp_netif_init());
    ESP_ERROR_CHECK(esp_event_loop_create_default());
    wifi_init_config_t cfg = WIFI_INIT_CONFIG_DEFAULT();
    ESP_ERROR_CHECK(esp_wifi_init(&cfg));
    esp_event_handler_register(WIFI_EVENT, ESP_EVENT_ANY_ID, wifi_event, NULL);
    esp_event_handler_register(IP_EVENT, IP_EVENT_STA_GOT_IP, wifi_event, NULL);
    if (strlen(s_ssid)) {
        esp_netif_create_default_wifi_sta();
        wifi_config_t w = {0};
        strncpy((char *)w.sta.ssid, s_ssid, sizeof w.sta.ssid);
        strncpy((char *)w.sta.password, s_pass, sizeof w.sta.password);
        ESP_ERROR_CHECK(esp_wifi_set_mode(WIFI_MODE_STA));
        ESP_ERROR_CHECK(esp_wifi_set_config(WIFI_IF_STA, &w));
        ESP_ERROR_CHECK(esp_wifi_start());
        esp_wifi_connect();
        ESP_LOGW(TAG, "joining Wi-Fi %s ... (2.4 GHz only; 'bench_check.py wifi --own' returns to CUBESAT-1)", s_ssid);
    } else {
        esp_netif_create_default_wifi_ap();
        wifi_config_t w = { .ap = { .ssid = AP_SSID, .ssid_len = sizeof(AP_SSID) - 1, .password = AP_PASS,
                                    .channel = 1, .max_connection = 4, .authmode = WIFI_AUTH_WPA2_PSK } };
        ESP_ERROR_CHECK(esp_wifi_set_mode(WIFI_MODE_AP));
        ESP_ERROR_CHECK(esp_wifi_set_config(WIFI_IF_AP, &w));
        ESP_ERROR_CHECK(esp_wifi_start());
        ESP_LOGW(TAG, "Wi-Fi network %s (password %s) up. GS: socket://192.168.4.1:4000  Pi: socket://192.168.4.1:5000",
                 AP_SSID, AP_PASS);
    }
    esp_wifi_set_ps(WIFI_PS_NONE);                 /* lowest latency for TM/TC */
    xTaskCreate(server_task, "gs_tcp", 4096, (void *)(intptr_t)4000, 5, NULL);
    xTaskCreate(server_task, "pi_tcp", 4096, (void *)(intptr_t)5000, 5, NULL);
}
#else
void bench_wifi_start(void) {}
void bench_wifi_set_network(const char *ssid, const char *pass) { (void)ssid; (void)pass; }
bool bench_wifi_gs_connected(void) { return false; }
void bench_wifi_gs_send(const void *buf, size_t n) { (void)buf; (void)n; }
int  bench_wifi_gs_recv(uint8_t *buf, size_t max) { (void)buf; (void)max; return 0; }
void bench_wifi_pi_send(const void *buf, size_t n) { (void)buf; (void)n; }
int  bench_wifi_pi_recv(uint8_t *buf, size_t max, int t) { (void)buf; (void)max; (void)t; return 0; }
#endif
