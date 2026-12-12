#include "gps_parser.h"
#include "config.h"
#include <string.h>
#include <stdlib.h>

//
// FIXES vs previous version:
//  1. strtok() collapses consecutive delimiters, so empty NMEA fields (",,")
//     shifted every subsequent field — with a cold GPS (mostly empty fields)
//     parsing was garbage and the fix never registered. Replaced with a
//     splitter that preserves empty fields.
//  2. GGA field index was off by one: field 6 is Fix Quality, field 7 is
//     satellite count, field 9 is altitude. The old code read fix quality as
//     "satellites" and HDOP as "altitude".
//  3. Arduino String buffer replaced with fixed char buffer (no heap
//     fragmentation in the hot 1kHz serial loop).
//  4. Accepts any talker ID ($GPxxx, $GNxxx, $BDxxx...) by matching sentence
//     type at offset 3.
//

static char nmea_buf[100];
static uint8_t nmea_len = 0;
static gps_position_payload_t current_gps_data;
static bool new_data_available = false;

// --- diagnostic counters (GPS_DEBUG) ---
static uint32_t dbg_bytes = 0;        // raw bytes received from module
static uint32_t dbg_sentences = 0;    // complete lines seen
static uint32_t dbg_checksum_ok = 0;  // lines passing checksum
static uint32_t dbg_checksum_bad = 0; // lines failing checksum
static uint32_t dbg_rmc = 0, dbg_gga = 0;
static uint32_t dbg_last_report = 0;

/* RX/TX auto-probe.

   "bytes=0" has two very different causes that look identical from the
   console: the module's TX is on the wrong pin (swapped data wires), or it
   is unpowered/dead. Rather than make someone guess and re-wire blind, try
   the alternate pin assignment every 6 s until bytes actually arrive, and
   say which one worked. Costs nothing once data is flowing. */
static bool gps_pins_swapped = false;
static uint32_t gps_probe_last = 0;

void gps_probe_swap() {
    gps_pins_swapped = !gps_pins_swapped;
    Serial1.end();
    delay(20);
    if (gps_pins_swapped)
        Serial1.begin(GPS_BAUD, SERIAL_8N1, GPS_TX_PIN, GPS_RX_PIN);  /* RX on 7 */
    else
        Serial1.begin(GPS_BAUD, SERIAL_8N1, GPS_RX_PIN, GPS_TX_PIN);  /* RX on 6 */
    Serial.printf("[GPS] no data yet — trying RX on GPIO%d (TX on GPIO%d)\n",
                  gps_pins_swapped ? GPS_TX_PIN : GPS_RX_PIN,
                  gps_pins_swapped ? GPS_RX_PIN : GPS_TX_PIN);
}

void gps_init() {
    // NEO-6M TX -> Heltec GPIO6 (RX), NEO-6M RX -> Heltec GPIO7 (TX)
    Serial1.begin(GPS_BAUD, SERIAL_8N1, GPS_RX_PIN, GPS_TX_PIN);
    memset(&current_gps_data, 0, sizeof(current_gps_data));
    gps_status = 1; // searching
}

// Split on ',' preserving empty fields. Returns field count. Mutates buf.
static int split_fields(char *buf, char *fields[], int max_fields) {
    int n = 0;
    fields[n++] = buf;
    for (char *p = buf; *p && n < max_fields; p++) {
        if (*p == ',') { *p = '\0'; fields[n++] = p + 1; }
        else if (*p == '*') { *p = '\0'; } // terminate before checksum
    }
    return n;
}

// "DDMM.MMMM"/"DDDMM.MMMM" + hemisphere -> degrees * 1e7
static int32_t parse_coord(const char *tok, const char *dir) {
    if (!tok || !*tok || !dir || !*dir) return 0;
    const char *dot = strchr(tok, '.');
    if (!dot || (dot - tok) < 3) return 0;

    int deg_len = (int)(dot - tok) - 2;
    char deg_str[4] = {0};
    if (deg_len > 3) return 0;
    memcpy(deg_str, tok, deg_len);

    long deg = atol(deg_str);
    double minutes = atof(tok + deg_len);
    double coord = (double)deg + minutes / 60.0;
    if (dir[0] == 'S' || dir[0] == 'W') coord = -coord;
    return (int32_t)(coord * 10000000.0);
}

static bool checksum_ok(const char *s, uint8_t len) {
    if (len < 4 || s[0] != '$') return false;
    const char *star = (const char *)memchr(s, '*', len);
    if (!star || (len - (star - s)) < 3) return false;
    uint8_t cs = 0;
    for (const char *p = s + 1; p < star; p++) cs ^= (uint8_t)*p;
    return cs == (uint8_t)strtol(star + 1, NULL, 16);
}

static uint8_t sats_in_view = 0;
uint8_t gps_get_sats_in_view(void){ return sats_in_view; }

static void parse_nmea_sentence(char *sentence, uint8_t len) {
#if GPS_DEBUG
    /* Print the raw line before we mutate it (split_fields writes '\0's). */
    Serial.printf("[GPS] %.*s\n", (int)len, sentence);
#endif
    if (!checksum_ok(sentence, len)) {
#if GPS_DEBUG
        dbg_checksum_bad++;
#endif
        return;
    }
#if GPS_DEBUG
    dbg_checksum_ok++;
#endif
    if (len < 7) return;

    // Match sentence type after 2-char talker ID ($GP.., $GN.., $BD..)
    const char *type = sentence + 3;

    char *fields[24];
    int nf = split_fields(sentence, fields, 24);

    /* GSV = satellites in view. This is how you watch a fix being acquired:
       sats-in-view climbs long before a fix is possible, so without it the
       console reads 0 satellites right up until the fix appears and looks
       like nothing is happening. */
    if (strncmp(type, "GSV", 3) == 0 && nf >= 4) {
        sats_in_view = (uint8_t)atoi(fields[3]);
        return;
    }

    if (strncmp(type, "RMC", 3) == 0 && nf >= 8) {
#if GPS_DEBUG
        dbg_rmc++;
#endif
        // RMC: [1]=time [2]=status [3]=lat [4]=N/S [5]=lon [6]=E/W [7]=speed(kn)
        if (fields[2][0] == 'A') {
            current_gps_data.fix_valid = 1;
            gps_status = 2;
            current_gps_data.latitude  = parse_coord(fields[3], fields[4]);
            current_gps_data.longitude = parse_coord(fields[5], fields[6]);
            if (fields[7][0])
                current_gps_data.speed = (uint16_t)(atof(fields[7]) * 514.444); // knots -> mm/s
            new_data_available = true;
        } else {
            current_gps_data.fix_valid = 0;
            gps_status = 1;
        }
    } else if (strncmp(type, "GGA", 3) == 0 && nf >= 10) {
#if GPS_DEBUG
        dbg_gga++;
#endif
        // GGA: [6]=fix quality [7]=num sats [8]=HDOP [9]=altitude (m)
        if (fields[7][0]) current_gps_data.num_satellites = (uint8_t)atoi(fields[7]);
        if (fields[9][0]) current_gps_data.altitude = (int32_t)(atof(fields[9]) * 1000.0); // m -> mm
        if (fields[6][0] && fields[6][0] != '0' && !current_gps_data.fix_valid) {
            // GGA reports a fix even if RMC hasn't arrived yet
            current_gps_data.fix_valid = 1;
            gps_status = 2;
        }
    }
}

void gps_update() {
    while (Serial1.available()) {
        char c = (char)Serial1.read();
        /* Counted unconditionally, NOT under #if GPS_DEBUG. Two things depend
           on it beyond printing: the RX-pin auto-probe uses "still zero bytes"
           as its trigger, so a compiled-out counter makes it swap pins forever
           and never receive anything; and the bench build reports the count as
           JSON with debug printing off. */
        dbg_bytes++;
        if (c == '\n') {
            nmea_buf[nmea_len] = '\0';
            if (nmea_len > 0) { dbg_sentences++; parse_nmea_sentence(nmea_buf, nmea_len); }
            nmea_len = 0;
        } else if (c != '\r') {
            if (nmea_len < sizeof(nmea_buf) - 1) nmea_buf[nmea_len++] = c;
            else nmea_len = 0; // oversize garbage — resync
        }
    }

    /* Link recovery runs unconditionally. It used to sit inside #if GPS_DEBUG
       together with the console print, so building with GPS_DEBUG=0 — as the
       bench ground station does, to keep its serial stream pure JSON — silently
       compiled out the RX-pin swap and the baud stepper. The link then had no
       way to recover from a wrong pin or a wrong rate at all. */
    /* Once per second, summarise link health so the failure mode is obvious:
       - bytes=0            -> nothing arriving: wiring/baud (swap RX/TX, check 9600)
       - bytes>0, cs_ok=0   -> data arriving but corrupt: wrong baud or noise
       - cs_ok>0, sats=0    -> module healthy, just hasn't acquired satellites
                               (cold start outdoors can take 30 s - several min)
       - sats>0, no fix     -> acquiring; needs >=4 sats and clear sky view    */
    uint32_t now = millis();

    /* Two distinct failures, two distinct recoveries:

         no bytes at all      -> wrong pin, so swap the RX assignment
         bytes but no sentences -> wrong baud, so step to the next rate

       The second case matters after a UBX factory reset, which can leave the
       module on a different rate than the one we opened with. Without it the
       link sits there counting garbage bytes forever and looks identical to a
       dead module. Locks in as soon as a checksum-valid sentence arrives. */
    static uint8_t baud_idx = 0;
    static const uint32_t BAUD_TRY[] = {9600, 38400, 115200, 57600, 19200, 4800};

    if (gps_probe_last != 0xFFFFFFFF && now - gps_probe_last >= 6000) {
        gps_probe_last = now;
        if (dbg_bytes == 0) {
            gps_probe_swap();
        } else if (dbg_sentences == 0) {
            baud_idx = (uint8_t)((baud_idx + 1) % (sizeof(BAUD_TRY)/sizeof(BAUD_TRY[0])));
            Serial1.end();
            delay(20);
            Serial1.begin(BAUD_TRY[baud_idx], SERIAL_8N1,
                          gps_pins_swapped ? GPS_TX_PIN : GPS_RX_PIN,
                          gps_pins_swapped ? GPS_RX_PIN : GPS_TX_PIN);
            dbg_bytes = 0;
            Serial.printf("[GPS] bytes but no valid sentences — trying %lu baud\n",
                          (unsigned long)BAUD_TRY[baud_idx]);
        }
    }
    if (dbg_sentences > 0 && gps_probe_last != 0xFFFFFFFF) {
        gps_probe_last = 0xFFFFFFFF;          /* lock in what works */
        Serial.printf("[GPS] LOCKED: RX on GPIO%d @ %lu baud — %lu sentences\n",
                      gps_pins_swapped ? GPS_TX_PIN : GPS_RX_PIN,
                      (unsigned long)BAUD_TRY[baud_idx], (unsigned long)dbg_sentences);
    }

#if GPS_DEBUG
    if (now - dbg_last_report >= 1000) {
        dbg_last_report = now;
        Serial.printf("[GPS] status=%u sats=%u inview=%u fix=%u | bytes=%lu sentences=%lu "
                      "cs_ok=%lu cs_bad=%lu rmc=%lu gga=%lu\n",
                      gps_status, current_gps_data.num_satellites, sats_in_view,
                      current_gps_data.fix_valid,
                      (unsigned long)dbg_bytes, (unsigned long)dbg_sentences,
                      (unsigned long)dbg_checksum_ok, (unsigned long)dbg_checksum_bad,
                      (unsigned long)dbg_rmc, (unsigned long)dbg_gga);
        if (dbg_bytes == 0)
            Serial.println("[GPS] WARNING: no bytes from module. Check: NEO-6M TX -> Heltec "
                           "GPIO6, GND common, module powered (Vext ON), baud 9600.");
    }
#endif
}

bool gps_get_payload(gps_position_payload_t* payload) {
    if (new_data_available) {
        memcpy(payload, &current_gps_data, sizeof(gps_position_payload_t));
        new_data_available = false;
        return true;
    }
    return false;
}

// Live satellite count from the most recent GGA, valid even before a fix so
// the OLED/console can show acquisition progress during search.
uint8_t gps_get_live_sats(void) {
    return current_gps_data.num_satellites;
}
