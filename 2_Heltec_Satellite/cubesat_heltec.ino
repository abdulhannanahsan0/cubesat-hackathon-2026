#include <Arduino.h>
#include <Wire.h>
#include "config.h"
#include "ssd1306_mini.h"
#include "ccsds_packet.h"
#include "gps_parser.h"
#include "obc_link.h"
#include "espnow_comm.h"
#include "tc_handler.h"

//
// CubeSat Heltec V3 transceiver — main sketch
//
// FIXES vs previous version:
//  - OLED actually renders a live status screen now (driver previously had
//    no framebuffer/text support — screen appeared dead).
//  - GPS & HK payloads are serialized big-endian before packetization
//    (previously raw little-endian structs — GS decoded garbage).
//  - loop() is fully non-blocking; OLED refresh throttled to 2 Hz so it
//    never starves the GPS/OBC UART pumps or the radio.
//

// Globals (declared extern in config.h)
uint32_t uptime_seconds   = 0;
uint8_t  gps_status       = 0;
uint8_t  obc_link_status  = 0;
uint32_t last_obc_rx_time = 0;
int8_t   rssi_last_rx     = 0;
int8_t   snr_last_rx      = 0;
uint16_t link_tx_count    = 0;
uint16_t link_rx_count    = 0;

static uint32_t last_hk_time      = 0;
static uint32_t last_uptime_tick  = 0;
static uint32_t last_gps_pkt_time = 0;
static uint32_t last_oled_time    = 0;
static bool     oled_ok           = false;
static gps_position_payload_t last_gps = {0};

void request_hk_packet() {
    cubesat_hk_payload_t hk;
    hk.rssi_last_rx    = rssi_last_rx;
    hk.snr_last_rx     = 0;   /* ESP-NOW reports no SNR; field kept so the 8-byte 0x500 format is unchanged */
    hk.link_tx_count   = link_tx_count;
    hk.link_rx_count   = link_rx_count;
    hk.gps_status      = gps_status;
    hk.obc_link_status = obc_link_status;

    uint8_t wire[CUBESAT_HK_WIRE_SIZE];
    hk_payload_serialize(&hk, wire);

    uint8_t pkt[64];
    size_t pkt_len = 0;
    build_ccsds_packet(pkt, &pkt_len, APID_CUBESAT_HK, 0, wire, sizeof(wire));
    link_queue_tx(pkt, pkt_len);
}

static void oled_status_screen() {
    if (!oled_ok) return;
    char line[24];
    ssd1306_clear();

    ssd1306_draw_string(0, 0, "CUBESAT  TRX  V3");
    ssd1306_draw_hline(0);

    snprintf(line, sizeof(line), "UP %lus  Q:%u", (unsigned long)uptime_seconds, link_queue_depth());
    ssd1306_draw_string(0, 2, line);

    const char* gps_txt = (gps_status == 2) ? "FIX" : (gps_status == 1) ? "SRCH" : "OFF";
    snprintf(line, sizeof(line), "GPS %s SAT:%u", gps_txt, gps_get_live_sats());
    ssd1306_draw_string(0, 3, line);

    if (gps_status == 2) {
        snprintf(line, sizeof(line), "%.4f %.4f",
                 last_gps.latitude / 1e7, last_gps.longitude / 1e7);
        ssd1306_draw_string(0, 4, line);
    } else {
        ssd1306_draw_string(0, 4, "-- no position --");
    }

    snprintf(line, sizeof(line), "OBC:%s RSSI:%d", obc_link_status ? "UP" : "DN", rssi_last_rx);
    ssd1306_draw_string(0, 5, line);

    snprintf(line, sizeof(line), "TX:%u RX:%u %s",
             link_tx_count, link_rx_count,
             !link_is_ok() ? "RF-ERR" : link_is_suspended() ? "PL" : link_peer_known() ? "" : "SRCH");
    ssd1306_draw_string(0, 6, line);

    ssd1306_display();
}

void setup() {
    Serial.begin(115200);
    delay(50);
    Serial.println("\n[BOOT] CubeSat Heltec V3 transceiver");

    // Vext (active LOW) powers GPS *and* the onboard OLED — must be on
    // before any I2C traffic to the display.
    pinMode(VEXT_PIN, OUTPUT);
    digitalWrite(VEXT_PIN, LOW);
    delay(100); // OLED/GPS power settle

    oled_ok = ssd1306_init(OLED_SDA, OLED_SCL, OLED_RST);
    Serial.printf("[OLED] %s\n", oled_ok ? "online" : "NOT DETECTED (check Vext/I2C)");
    if (oled_ok) {
        ssd1306_clear();
        ssd1306_draw_string(0, 3, "  BOOTING...");
        ssd1306_display();
    }
    Serial.println("[BOOT] oled drawn");

    /* Electrical check on the GPS RX pin BEFORE the UART claims it.

       "bytes=0" cannot distinguish "no wire" from "wire present but the module
       is mute". A powered NEO-6M holds its TX line HIGH between sentences —
       that is the UART idle state — so an external source driving GPIO6 high
       against an internal pulldown proves the wire and the module's power are
       both there, and points the finger at baud or configuration instead.
       Nothing driving it either way means the wire or the power is missing. */
    {
        pinMode(GPS_RX_PIN, INPUT_PULLDOWN);
        delay(5);
        int withPD = digitalRead(GPS_RX_PIN);
        pinMode(GPS_RX_PIN, INPUT_PULLUP);
        delay(5);
        int withPU = digitalRead(GPS_RX_PIN);
        pinMode(GPS_RX_PIN, INPUT);

        const char *verdict;
        if (withPD == HIGH && withPU == HIGH)
            verdict = "DRIVEN HIGH — a powered device is holding the line idle. "
                      "Wire and power are good; suspect baud rate or module config.";
        else if (withPD == LOW && withPU == LOW)
            verdict = "DRIVEN LOW — something is holding the line down. Check for a "
                      "swapped TX/GND, a short, or a module held in reset.";
        else
            verdict = "FLOATING — nothing is connected to this pin, or the module has "
                      "no power. Check NEO-6M TX -> GPIO6 and VCC on the Ve (Vext) pin.";
        Serial.printf("[GPS] pin test GPIO%d: pulldown=%d pullup=%d -> %s\n",
                      GPS_RX_PIN, withPD, withPU, verdict);
        Serial.printf("[GPS] Vext control GPIO%d driven %s (LOW = rail ON)\n",
                      VEXT_PIN, digitalRead(VEXT_PIN) ? "HIGH" : "LOW");

        /* Is the line merely idle, or actually carrying data at a baud we are
           not listening at? Count edges directly. A wrong baud still produces
           edges (we would just frame them into garbage); a silent module
           produces none. This separates "configured wrong" from "not talking",
           which bytes=0 alone cannot. */
        pinMode(GPS_RX_PIN, INPUT);
        int last = digitalRead(GPS_RX_PIN);
        uint32_t edges = 0, tEnd = millis() + 600;
        while (millis() < tEnd) {
            int now = digitalRead(GPS_RX_PIN);
            if (now != last) { edges++; last = now; }
        }
        Serial.printf("[GPS] line activity: %lu edges in 600 ms -> %s\n",
                      (unsigned long)edges,
                      edges > 20 ? "DATA IS PRESENT (baud mismatch — scanning)"
                                 : "line is static (module is transmitting nothing)");

        if (edges > 20) {
            /* Walk the standard u-blox rates looking for NMEA. */
            static const uint32_t BAUDS[] = {9600, 38400, 115200, 57600, 19200, 4800};
            for (unsigned bi = 0; bi < sizeof(BAUDS)/sizeof(BAUDS[0]); bi++) {
                Serial1.begin(BAUDS[bi], SERIAL_8N1, GPS_RX_PIN, GPS_TX_PIN);
                delay(1200);
                uint32_t n = 0, dollars = 0;
                while (Serial1.available()) { if ((char)Serial1.read() == '$') dollars++; n++; }
                Serial.printf("[GPS]   %6lu baud: %lu bytes, %lu '$' %s\n",
                              (unsigned long)BAUDS[bi], (unsigned long)n,
                              (unsigned long)dollars, dollars ? "<-- NMEA FOUND" : "");
                Serial1.end();
                if (dollars) {
                    Serial.printf("[GPS] set GPS_BAUD to %lu in config.h\n",
                                  (unsigned long)BAUDS[bi]);
                    break;
                }
            }
        }
    }

    /* Last software cause worth eliminating: a module whose NMEA output was
       switched off through u-center. It would idle its TX high and send
       nothing — exactly what we see. Blast a UBX CFG-CFG "revert to defaults"
       plus CFG-RST cold start at every standard baud, then listen. If the
       module is merely misconfigured this brings it back; if it is dead or
       miswired nothing changes and we have ruled the last soft cause out. */
    {
        // UBX CFG-CFG: clearMask=all, saveMask=0, loadMask=all, devMask=BBR|FLASH
        static const uint8_t CFG_DEFAULT[] = {
            0xB5,0x62,0x06,0x09,0x0D,0x00,
            0xFF,0xFF,0x00,0x00, 0x00,0x00,0x00,0x00, 0xFF,0xFF,0x00,0x00, 0x17,
            0x2F,0xAE };
        // UBX CFG-RST: navBbrMask=0xFFFF (cold), resetMode=0x02 (controlled sw)
        static const uint8_t CFG_COLD[] = {
            0xB5,0x62,0x06,0x04,0x04,0x00, 0xFF,0xFF,0x02,0x00, 0x0E,0x61 };

        static const uint32_t BAUDS[] = {9600, 38400, 115200, 57600, 19200, 4800};
        bool woke = false;
        for (unsigned bi = 0; bi < sizeof(BAUDS)/sizeof(BAUDS[0]) && !woke; bi++) {
            Serial1.begin(BAUDS[bi], SERIAL_8N1, GPS_RX_PIN, GPS_TX_PIN);
            delay(60);
            Serial1.write(CFG_DEFAULT, sizeof(CFG_DEFAULT));
            Serial1.flush();
            delay(120);
            Serial1.write(CFG_COLD, sizeof(CFG_COLD));
            Serial1.flush();
            delay(1400);
            uint32_t n = 0, dollars = 0;
            while (Serial1.available()) { if ((char)Serial1.read() == '$') dollars++; n++; }
            Serial.printf("[GPS] reset @%6lu baud -> %lu bytes, %lu '$'%s\n",
                          (unsigned long)BAUDS[bi], (unsigned long)n,
                          (unsigned long)dollars, dollars ? "  <-- MODULE AWAKE" : "");
            Serial1.end();
            if (dollars) { woke = true;
                Serial.printf("[GPS] module responds at %lu baud — set GPS_BAUD accordingly\n",
                              (unsigned long)BAUDS[bi]); }
        }
        if (!woke)
            Serial.println("[GPS] no response to UBX reset at any baud — the module is not "
                           "talking on this wire. Remaining causes are hardware: wrong pin at "
                           "the module end, or a dead module.");
    }

    gps_init();
    Serial.println("[BOOT] gps uart up");
    obc_link_init();
    Serial.println("[BOOT] obc uart up");
    link_init();

    last_obc_rx_time = millis();
    Serial.println("[BOOT] all subsystems initialized");
}

void loop() {
    uint32_t now = millis();

    if (now - last_uptime_tick >= 1000) {
        uptime_seconds++;
        last_uptime_tick += 1000; // no drift accumulation
    }

    // Service subsystems every pass — all non-blocking
    gps_update();
    obc_link_update();
    link_update();

    // GPS_POSITION downlink at 1 Hz when fresh data exists
    gps_position_payload_t gps_payload;
    if (now - last_gps_pkt_time >= 1000 && gps_get_payload(&gps_payload)) {
        last_gps = gps_payload;
        uint8_t wire[GPS_POSITION_WIRE_SIZE];
        gps_payload_serialize(&gps_payload, wire);

        uint8_t pkt[64];
        size_t pkt_len = 0;
        build_ccsds_packet(pkt, &pkt_len, APID_GPS_POSITION, 0, wire, sizeof(wire));
        link_queue_tx(pkt, pkt_len);
        last_gps_pkt_time = now;
    }

    // Housekeeping every 5 s
    if (now - last_hk_time >= 5000) {
        request_hk_packet();
        last_hk_time = now;
    }

    // OLED refresh at 2 Hz (a full frame flush is ~25ms of I2C @400kHz)
    if (now - last_oled_time >= 500) {
        oled_status_screen();
        last_oled_time = now;
    }
}
