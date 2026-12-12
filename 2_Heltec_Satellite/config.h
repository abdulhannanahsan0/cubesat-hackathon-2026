#ifndef CONFIG_H
#define CONFIG_H

#include <Arduino.h>

// UART Pins
/* OBC link on J3 pins 15/16 = GPIO4/5.

   These were GPIO44/43, which are the ESP32-S3's UART0 pins — the ones wired
   to the CP2102 USB bridge and used by `Serial` for the console. obc_link_init()
   was therefore remapping UART2 straight onto the console pins, so two UART
   peripherals drove the same physical lines. Consequences, all observed:
     - console output died mid-line right after "[OLED] online", which looked
       like a hang in link_init() but was the print itself being cut off;
     - the OBC <-> Heltec link never carried a byte;
     - flashing this board failed with checksum errors, because the OBC was
       driving GPIO44 — the pin the ROM bootloader listens on.
   GPIO4/5 are free on the V3 (8-14 LoRa, 17/18/21 OLED, 36 Vext, 19/20 USB)
   and match the wiring table: OBC TX(GPIO17) -> GPIO4, OBC RX(GPIO16) <- GPIO5. */
#define OBC_RX_PIN 4
#define OBC_TX_PIN 5
#define OBC_BAUD   115200

#define GPS_RX_PIN 6
#define GPS_TX_PIN 7
#define GPS_BAUD   9600

// GPS diagnostics: when 1, print raw NMEA lines + a 1 Hz status summary to
// the USB serial monitor so you can see whether the module is talking,
// whether sentences pass checksum, and how many satellites it sees.
// Set to 0 once the GPS is confirmed working.
#define GPS_DEBUG  1

// Other Pins
#define VEXT_PIN   36
#define OLED_SDA   17
#define OLED_SCL   18
#define OLED_RST   21

// ESP-NOW link
/* ---- 2.4 GHz ESP-NOW RF plan -------------------------------------------
   TM/TC now runs over ESP-NOW instead of the SX1262. Both Heltecs MUST use
   the same channel and network id. Pick the channel deliberately:
     * Payload-chain "exclusive" policy (baseline): put ESP-NOW on the SAME
       channel as the Wi-Fi AP the Pi 5 and ground laptop share. The OBC then
       genuinely hands one channel to the payload and takes it back.
     * "shared" policy (bonus): put ESP-NOW on a non-overlapping channel
       (1 / 6 / 11) away from the AP so TM and video coexist.
   ----------------------------------------------------------------------- */
#define ESPNOW_CHANNEL        1
#define ESPNOW_NET_ID         0x5C     /* team id; frames with another id are ignored */
#define ESPNOW_LONG_RANGE     0        /* 1 = Espressif LR PHY (both ends must match) */
#define ESPNOW_TX_POWER_QDBM  60       /* quarter-dBm: 60 = 15 dBm */
#define ESPNOW_HDR_LEN        4
#define ESPNOW_MAX_FRAME      250
/* Optional: pin the ground station MAC instead of learning it.
   #define ESPNOW_PEER_MAC {0x48,0x27,0xE2,0x00,0x00,0x00} */

/* Internal OBC->transceiver control packet (never downlinked):
   APID 0x7F0, user data [0] = 1 suspend downlink / 0 resume. */
#define APID_LINK_CTRL      0x7F0

// APIDs
#define APID_EPS_HEALTH     0x100
#define APID_ATTITUDE_NAV   0x200
#define APID_PAYLOAD_DATA   0x300
#define APID_GPS_POSITION   0x400
#define APID_CUBESAT_HK     0x500
#define APID_TC_ACK         0x600
#define APID_TELECOMMAND    0x010

// Telecommand IDs
#define TC_REBOOT_OBC       0x01
#define TC_REBOOT_HELTEC    0x02
#define TC_SET_TM_RATE      0x03
#define TC_SAFE_MODE        0x04
#define TC_SET_LORA_PARAMS  0x05   /* retired with LoRa: NACKed */
#define TC_GPS_POWER        0x06
#define TC_TIME_SYNC        0x07
#define TC_PI5_CONTROL      0x08
#define TC_REQUEST_HK       0x09
#define TC_PING             0x0A
#define TC_REQUEST_TM       0x0B
#define TC_ENABLE_TM        0x0C

// Globals for State
extern uint32_t uptime_seconds;
extern uint8_t gps_status;
extern uint8_t obc_link_status;
extern uint32_t last_obc_rx_time;
extern int8_t rssi_last_rx;
extern int8_t snr_last_rx;
extern uint16_t link_tx_count;
extern uint16_t link_rx_count;

#endif // CONFIG_H
