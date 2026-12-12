#ifndef CONFIG_H
#define CONFIG_H

#include <Arduino.h>

// Hardware Pin Assignments (Heltec WiFi LoRa 32 V3 — SX1262 now unused)
#define VEXT_CTRL  36
#define OLED_SDA   17
#define OLED_SCL   18
#define OLED_RST   21

// ESP-NOW link — MUST match cubesat_heltec/config.h (channel, net id, LR)
#define ESPNOW_CHANNEL        1
#define ESPNOW_NET_ID         0x5C
#define ESPNOW_LONG_RANGE     0
#define ESPNOW_TX_POWER_QDBM  60
#define ESPNOW_HDR_LEN        4
#define ESPNOW_MAX_FRAME      250
/* #define ESPNOW_PEER_MAC {0x48,0x27,0xE2,0x00,0x00,0x00} */

// CCSDS APIDs
#define APID_EPS_HEALTH     0x100
#define APID_ATTITUDE_NAV   0x200
#define APID_PAYLOAD_DATA   0x300
#define APID_SENSOR_RAW     0x210
#define APID_SUN_SENSOR     0x220
#define APID_OBC_HK         0x110
#define APID_GPS_POSITION   0x400
#define APID_CUBESAT_HK     0x500
#define APID_TC_ACK         0x600

#define APID_TC_DEFAULT     0x010

// Telecommand IDs
#define TC_REBOOT_OBC       0x01
#define TC_REBOOT_HELTEC    0x02
#define TC_SET_TM_RATE      0x03
#define TC_SAFE_MODE        0x04
#define TC_SET_LORA_PARAMS  0x05   /* retired with LoRa */
#define TC_GPS_POWER        0x06
#define TC_TIME_SYNC        0x07
#define TC_PI5_CONTROL      0x08
#define TC_REQUEST_HK       0x09
#define TC_PING             0x0A
#define TC_REQUEST_TM       0x0B
#define TC_ENABLE_TM        0x0C


extern uint32_t totalReceived;
extern uint32_t crcErrors;
extern uint32_t apidCounts[1024];

extern float gs_last_rssi;
extern float gs_last_snr;
extern uint16_t gs_last_apid;

#endif // CONFIG_H
