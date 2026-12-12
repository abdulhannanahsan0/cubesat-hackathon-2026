#ifndef BENCH_WIFI_H
#define BENCH_WIFI_H
/* BENCH TEST BUILD ONLY (OBC_BENCH_WIFI=1, PlatformIO env "bench_wifi") - NOT FOR FLIGHT.
   Two-laptop test bench: the OBC brings up its own Wi-Fi network and replaces both cables with TCP:
     port 4000  ground station  (RAW_CCSDS / TCPKT / TCCLTU lines - same protocol as the USB bench link)
     port 5000  payload computer (the Pi ICD byte stream that normally runs on UART1)            */
#include <stdint.h>
#include <stddef.h>
#include <stdbool.h>

#ifndef OBC_BENCH_WIFI
#define OBC_BENCH_WIFI 0
#endif

void bench_wifi_start(void);
/* Wi-Fi network for STA mode, saved in NVS (survives power-off); empty ssid = back to the own network.
   Restarts the OBC. Only reachable from the USB console line "WIFISET:<hex of ssid NUL password>". */
void bench_wifi_set_network(const char *ssid, const char *pass);
bool bench_wifi_gs_connected(void);
void bench_wifi_gs_send(const void *buf, size_t n);
int  bench_wifi_gs_recv(uint8_t *buf, size_t max);                 /* non-blocking, 0 = nothing */
void bench_wifi_pi_send(const void *buf, size_t n);
int  bench_wifi_pi_recv(uint8_t *buf, size_t max, int timeout_ms); /* waits up to timeout_ms */

#endif
