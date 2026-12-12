#include "obc_link.h"
#include "config.h"
#include "ccsds_packet.h"
#include "espnow_comm.h"

static uint8_t rx_buffer[256];
static size_t rx_idx = 0;
static size_t expected_length = 6; // At least primary header

/* Link diagnostics, printed once a second. The GPS counters proved that a
   raw byte count is the fastest way to tell "wired wrong" from "wired right
   but no data", so the OBC link gets the same treatment: bytes counts raw
   UART traffic, packets counts complete CCSDS frames, resync counts bytes
   thrown away looking for a header. */
static uint32_t obc_bytes = 0, obc_packets = 0, obc_resync = 0;
static uint32_t last_obc_diag = 0;

static void obc_scan_pins(void);   /* defined below */

void obc_link_init() {
    /* Electrical check on the OBC RX pin BEFORE the UART claims it.

       Same reasoning as the GPS pin test: "bytes=0" cannot distinguish "no
       wire" from "wire present but the OBC is mute". The OBC transmits
       continuously (~142 bytes/s), so three outcomes are distinguishable:
         FLOATING          -> nothing is attached to GPIO4 at all
         DRIVEN HIGH, 0 edges -> wire is there, OBC is not sending
         DRIVEN HIGH, N edges -> data is physically arriving; suspect baud */
    {
        pinMode(OBC_RX_PIN, INPUT_PULLDOWN);
        delay(5);
        int withPD = digitalRead(OBC_RX_PIN);
        pinMode(OBC_RX_PIN, INPUT_PULLUP);
        delay(5);
        int withPU = digitalRead(OBC_RX_PIN);
        pinMode(OBC_RX_PIN, INPUT);

        const char *verdict;
        if (withPD == HIGH && withPU == HIGH)
            verdict = "DRIVEN HIGH - the OBC TX line is connected and idling. "
                      "Wire and ground are good.";
        else if (withPD == LOW && withPU == LOW)
            verdict = "DRIVEN LOW - something is holding the line down. Check for "
                      "TX wired to GND, a short, or the OBC held in reset.";
        else
            verdict = "FLOATING - NOTHING IS CONNECTED to this pin. Check "
                      "OBC GPIO17 (TX2) -> Heltec GPIO4 (J3 pin 15), and common GND.";
        Serial.printf("[OBC] pin test GPIO%d: pulldown=%d pullup=%d -> %s\n",
                      OBC_RX_PIN, withPD, withPU, verdict);

        /* Count transitions directly. A live wire carrying 115200-baud traffic
           produces thousands of edges in 600 ms even if we are framing it
           wrong; a silent line produces none. */
        pinMode(OBC_RX_PIN, INPUT);
        int last = digitalRead(OBC_RX_PIN);
        uint32_t edges = 0, tEnd = millis() + 600;
        while (millis() < tEnd) {
            int now = digitalRead(OBC_RX_PIN);
            if (now != last) { edges++; last = now; }
        }
        Serial.printf("[OBC] line activity: %lu edges in 600 ms -> %s\n",
                      (unsigned long)edges,
                      edges ? "DATA IS ARRIVING on the wire"
                            : "line is static (nothing arriving)");
    }

    /* The pin probe above leaves GPIO4 detached from the UART peripheral:
       pinMode() tears down the GPIO-matrix routing, and a first begin() on a
       never-started UART does not fully re-establish it. An explicit
       end()/begin() cycle does. Without this the link reports bytes=0
       forever even on perfect wiring. */
    Serial2.begin(OBC_BAUD, SERIAL_8N1, OBC_RX_PIN, OBC_TX_PIN);
    Serial2.end();
    delay(2);
    Serial2.begin(OBC_BAUD, SERIAL_8N1, OBC_RX_PIN, OBC_TX_PIN);
    obc_link_status = 1;

    obc_scan_pins();
    /* The scan uses pinMode() on GPIO4 among others, which detaches it from
       the UART matrix — restore the routing the same way boot does. */
    Serial2.end();
    delay(2);
    Serial2.begin(OBC_BAUD, SERIAL_8N1, OBC_RX_PIN, OBC_TX_PIN);
}

/* Diagnostic: find which header pin the OBC's TX is actually landing on.
 *
 * An idle UART line is DRIVEN HIGH — a pulldown cannot pull it down, so
 * pd == pu. An unconnected pin follows whichever resistor is applied, so
 * pd != pu. That difference is the whole test, and it locates a misplaced
 * wire without a multimeter. LoRa (8-14), OLED (17/18/21), USB (19/20),
 * Vext (36) and the console (43/44) are excluded — probing those would
 * tear down peripherals that are already running.
 * Purely informational; remove once the harness is settled. */
static void obc_scan_pins(void) {
    static const int cand[] = {1,2,3,4,5,6,7,33,34,35,37,38,39,40,41,42,45,46,47,48};
    /* Release Serial2 first. GPIO5 is our OWN transmit pin: left attached it
       idles high and reports itself as "driven", which is indistinguishable
       from the OBC driving it. With the UART stopped, anything still driven
       is genuinely external. */
    Serial2.end();
    delay(5);
    Serial.println("[OBC] scanning header pins for an EXTERNALLY driven line...");
    bool found = false;
    for (unsigned i = 0; i < sizeof(cand)/sizeof(cand[0]); i++) {
        int pin = cand[i];
        pinMode(pin, INPUT_PULLDOWN); delay(3); int pd = digitalRead(pin);
        pinMode(pin, INPUT_PULLUP);   delay(3); int pu = digitalRead(pin);
        pinMode(pin, INPUT);
        int last = digitalRead(pin);
        uint32_t edges = 0, tEnd = millis() + 150;
        while (millis() < tEnd) {
            int now = digitalRead(pin);
            if (now != last) { edges++; last = now; }
        }
        if (pd == pu) {                       /* something is driving it */
            found = true;
            Serial.printf("[OBC]   GPIO%-2d: DRIVEN %s, %lu edges/150ms%s\n",
                          pin, pd ? "HIGH" : "LOW", (unsigned long)edges,
                          (pd && edges > 5) ? "  <-- LIVE UART DATA, this is the OBC TX"
                          : pd ? "  <-- idle UART line (connected, OBC not sending)"
                               : "  <-- held low: shorted to GND?");
        }
    }
    if (!found)
        Serial.println("[OBC]   no driven pin found - the OBC TX wire is not "
                       "landing on ANY scanned header pin (check the OBC end "
                       "and that GPIO17 is the pin you are on)");
    Serial.println("[OBC] scan done.");
}

void obc_link_update() {
    if (millis() - last_obc_rx_time > 10000) {
        obc_link_status = 0;
    }
    
    if (millis() - last_obc_diag >= 5000) {
        last_obc_diag = millis();
        Serial.printf("[OBC] link=%s | bytes=%lu packets=%lu resync=%lu\n",
                      obc_link_status ? "UP" : "DOWN",
                      (unsigned long)obc_bytes, (unsigned long)obc_packets,
                      (unsigned long)obc_resync);
        if (obc_bytes == 0) {
            /* Live re-probe. A boot-time-only test cannot tell whether the
               line went quiet later, and "driven high with no edges" is a
               very different fault from "floating". Release the UART, sample
               the pad, then hand it back. */
            Serial2.end();
            delay(2);
            pinMode(OBC_RX_PIN, INPUT_PULLDOWN);
            delay(5);
            int pd = digitalRead(OBC_RX_PIN);
            pinMode(OBC_RX_PIN, INPUT_PULLUP);
            delay(5);
            int pu = digitalRead(OBC_RX_PIN);
            pinMode(OBC_RX_PIN, INPUT);
            int last = digitalRead(OBC_RX_PIN);
            uint32_t edges = 0, tEnd = millis() + 600;
            while (millis() < tEnd) {
                int now = digitalRead(OBC_RX_PIN);
                if (now != last) { edges++; last = now; }
            }
            Serial2.begin(OBC_BAUD, SERIAL_8N1, OBC_RX_PIN, OBC_TX_PIN);

            const bool driven_hi = (pd == HIGH && pu == HIGH);
            const bool driven_lo = (pd == LOW  && pu == LOW);
            const bool floating  = !driven_hi && !driven_lo;
            const char *state = driven_hi ? "DRIVEN HIGH"
                              : driven_lo ? "DRIVEN LOW" : "FLOATING";
            /* Order matters here. An unconnected CMOS input is a high-impedance
               antenna: it picks up hundreds of noise transitions per 600 ms,
               which look identical to a busy data line if you only count edges.
               So the floating test has to be answered BEFORE the edge count,
               otherwise a disconnected wire reports itself as a baud mismatch
               and sends you off checking settings that were never wrong. */
            Serial.printf("[OBC] live probe GPIO%d: %s, %lu edges/600ms -> %s\n",
                          OBC_RX_PIN, state, (unsigned long)edges,
                          floating ? "nothing is driving this pin. Those edges are "
                                     "noise on an unconnected input, NOT data. Check "
                                     "OBC GPIO17 (TX2) -> Heltec GPIO4 and a COMMON GND"
                          : (edges > 20) ? "data present, but UART is not framing it (BAUD MISMATCH?)"
                          : driven_hi ? "line held high by a STATIC source "
                                        "(3V3 rail or an idle pin - NOT a transmitting UART)"
                                      : "line held low - check for a short or the OBC in reset");
        }
    }

    while (Serial2.available()) {
        uint8_t b = (uint8_t)Serial2.read();
        obc_bytes++;

        /* Resync: the first byte of a valid CCSDS TM/TC header from the
           OBC has version=0 and sec_hdr_flag=1 -> (b & 0xE8) == 0x08.
           Rejecting garbage here keeps one corrupt byte from desyncing
           the whole stream. */
        if (rx_idx == 0 && (b & 0xE8) != 0x08) {
            obc_resync++;
            continue;
        }

        if (rx_idx < sizeof(rx_buffer)) {
            rx_buffer[rx_idx++] = b;
        } else {
            rx_idx = 0;
            expected_length = 6;
            continue;
        }
        
        if (rx_idx == 6) {
            // Parsed header, extract length
            ccsds_primary_header_t* pri = (ccsds_primary_header_t*)rx_buffer;
            uint16_t data_length = (pri->data_length_msb << 8) | pri->data_length_lsb;
            expected_length = data_length + 7;
            
            if (expected_length > sizeof(rx_buffer)) {
                // Invalid length, reset
                rx_idx = 0;
                expected_length = 6;
            }
        }
        
        if (rx_idx >= 6 && rx_idx == expected_length) {
            /* Complete packet — verify CRC before spending airtime on it */
            uint16_t crc_calc = crc16_ccitt(rx_buffer, expected_length - 2);
            uint16_t crc_rx = ((uint16_t)rx_buffer[expected_length - 2] << 8) |
                              rx_buffer[expected_length - 1];
            if (crc_calc == crc_rx) {
                last_obc_rx_time = millis();
                obc_link_status = 1;
                obc_packets++;
                uint16_t apid = ((rx_buffer[0] & 0x07) << 8) | rx_buffer[1];
                if (apid == APID_LINK_CTRL) {
                    /* OBC hands the RF channel to / takes it back from the
                       payload. Internal only: never forwarded to the ground. */
                    if (expected_length >= 6 + 1 + 2)
                        link_set_suspended(rx_buffer[expected_length - 3] != 0);
                } else {
                    link_queue_tx(rx_buffer, expected_length);
                }
            } else {
                Serial.println("[OBC] CRC mismatch, frame dropped");
            }
            rx_idx = 0;
            expected_length = 6;
        }
    }
}

void obc_send_packet(const uint8_t* data, size_t length) {
    if (data && length > 0) {
        Serial2.write(data, length);
    }
}
