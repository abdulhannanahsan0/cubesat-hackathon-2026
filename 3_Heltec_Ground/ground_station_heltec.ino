#include <Arduino.h>
#include <Wire.h>
#include "config.h"
#include "decoder.h"
#include "ccsds_packet.h"
#include "ssd1306_mini.h"
#include "espnow_comm.h"
#include "tc_builder.h"

//
// Ground Station Heltec V3 — main sketch
// FIX: OLED now renders a live RX status screen (previous driver had no
// framebuffer/text support, so the display stayed dead).
//

uint32_t totalReceived = 0;
uint32_t crcErrors = 0;
uint32_t apidCounts[1024] = {0};

float gs_last_rssi = 0;
float gs_last_snr = 0;
uint16_t gs_last_apid = 0;

static bool oled_ok = false;
static uint32_t last_oled_time = 0;

static void oled_status_screen() {
    if (!oled_ok) return;
    char line[24];
    ssd1306_clear();

    ssd1306_draw_string(0, 0, "GROUND STATION V3");
    ssd1306_draw_hline(0);

    snprintf(line, sizeof(line), "ESPNOW CH%d %s", ESPNOW_CHANNEL,
             link_peer_known() ? "LINKED" : "SEARCH");
    ssd1306_draw_string(0, 2, line);

    snprintf(line, sizeof(line), "RX:%lu ERR:%lu",
             (unsigned long)totalReceived, (unsigned long)crcErrors);
    ssd1306_draw_string(0, 3, line);

    snprintf(line, sizeof(line), "RSSI:%.0f dBm", gs_last_rssi);
    ssd1306_draw_string(0, 4, line);

    snprintf(line, sizeof(line), "LAST APID: 0x%03X", gs_last_apid);
    ssd1306_draw_string(0, 5, line);

    snprintf(line, sizeof(line), "UP %lus", (unsigned long)(millis() / 1000));
    ssd1306_draw_string(0, 6, line);

    ssd1306_display();
}

/* ---------------------------------------------------------------------
   OBC UART bridge — bench mode, no second radio required.

   With only one Heltec available there is nothing on the other end of the
   RF hop, so the ground data system would sit idle. This reads CCSDS frames
   straight off the OBC's UART (GPIO4/5, the same wiring the satellite build
   uses) and pushes them through the exact same decode_telemetry() path that
   ESP-NOW frames take. Everything downstream of the radio is therefore tested
   for real: PUS headers, CCSDS decommutation, JSON emission, the Python GDS
   and the dashboard. Only the RF hop itself is bypassed.

   Frames are CRC-checked here just as the satellite's obc_link does, so a
   corrupt UART byte cannot inject a bogus packet into the ground system.
   --------------------------------------------------------------------- */
/* The UART bridge exists so a single Heltec can exercise the whole ground
   chain with no radio on the far end. A real ground station has the RF hop,
   and leaving the bridge enabled there is actively misleading: frames could
   arrive by wire and be indistinguishable from frames that came over the
   air, so an RF fault would look like a working link. Set to 1 only when
   bench-testing without a satellite radio. */
#define GS_OBC_BRIDGE 0

#define OBC_BRIDGE_RX_PIN 4
#define OBC_BRIDGE_TX_PIN 5
#define OBC_BRIDGE_BAUD   115200

static uint8_t obc_buf[256];
static size_t  obc_idx = 0;
static size_t  obc_expected = 6;
static uint32_t obc_bytes = 0, obc_frames = 0, obc_crc_err = 0, obc_last_diag = 0;

static void obc_bridge_init() {
    Serial2.begin(OBC_BRIDGE_BAUD, SERIAL_8N1, OBC_BRIDGE_RX_PIN, OBC_BRIDGE_TX_PIN);
    Serial.println("{\"type\":\"INFO\",\"msg\":\"OBC UART bridge active on GPIO4/5 (bench mode, no RF)\"}");
}

void obc_bridge_send(const uint8_t *data, size_t len) {
    Serial2.write(data, len);
}

static void obc_bridge_update() {
    while (Serial2.available()) {
        uint8_t b = (uint8_t)Serial2.read();
        obc_bytes++;

        // Resync on a plausible CCSDS TM/TC header: version 0, sec hdr flag 1
        if (obc_idx == 0 && (b & 0xE8) != 0x08) continue;

        if (obc_idx < sizeof(obc_buf)) {
            obc_buf[obc_idx++] = b;
        } else {
            obc_idx = 0; obc_expected = 6; continue;
        }

        if (obc_idx == 6) {
            uint16_t data_length = ((uint16_t)obc_buf[4] << 8) | obc_buf[5];
            obc_expected = data_length + 7;
            if (obc_expected > sizeof(obc_buf) || obc_expected < 8) {
                obc_idx = 0; obc_expected = 6; continue;
            }
        }

        if (obc_idx >= 6 && obc_idx == obc_expected) {
            uint16_t crc_calc = calculate_crc16(obc_buf, obc_expected - 2);
            uint16_t crc_rx = ((uint16_t)obc_buf[obc_expected - 2] << 8) | obc_buf[obc_expected - 1];
            if (crc_calc == crc_rx) {
                obc_frames++;
                // rssi/snr are meaningless over a wire; report 0 rather than fake them
                decode_telemetry(obc_buf, obc_expected, 0.0f, 0.0f);
            } else {
                obc_crc_err++;
            }
            obc_idx = 0; obc_expected = 6;
        }
    }

    if (millis() - obc_last_diag >= 10000) {
        obc_last_diag = millis();
        Serial.printf("{\"type\":\"INFO\",\"msg\":\"OBC bridge bytes=%lu frames=%lu crc_err=%lu\"}\n",
                      (unsigned long)obc_bytes, (unsigned long)obc_frames,
                      (unsigned long)obc_crc_err);
    }
}

void setup() {
    Serial.begin(115200);
    delay(50);

    // Vext (active LOW) powers the onboard OLED — enable before I2C init
    pinMode(VEXT_CTRL, OUTPUT);
    digitalWrite(VEXT_CTRL, LOW);
    delay(100);

    oled_ok = ssd1306_init(OLED_SDA, OLED_SCL, OLED_RST);
    Serial.printf("[OLED] %s\n", oled_ok ? "online" : "NOT DETECTED (check Vext/I2C)");
    if (oled_ok) {
        ssd1306_clear();
        ssd1306_draw_string(0, 3, "  GS BOOTING...");
        ssd1306_display();
    }

    link_init();
#if GS_OBC_BRIDGE
    obc_bridge_init();
#else
    Serial.println("{\"type\":\"INFO\",\"msg\":\"ESP-NOW ground station - UART bridge disabled\"}");
#endif
    Serial.println("GS READY");
}

void loop() {
    link_loop();
#if GS_OBC_BRIDGE
    obc_bridge_update();
#endif
    process_serial_input();

    // OLED refresh at 2 Hz — throttled so it never delays RX servicing
    if (millis() - last_oled_time >= 500) {
        oled_status_screen();
        last_oled_time = millis();
    }
}
