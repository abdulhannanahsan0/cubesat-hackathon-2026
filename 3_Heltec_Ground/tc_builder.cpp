#include "tc_builder.h"
#include "pus_ids.h"
#include "config.h"
#include "ccsds_packet.h"

#include "espnow_comm.h"

static uint16_t seq_cnt = 0;

static void build_and_send_tc_svc(uint8_t service, uint8_t cmd_id, const uint8_t *args, size_t args_len) {
    uint8_t packet[256];
    
    // Primary Header
    packet[0] = (0x00 << 5) | (CCSDS_TYPE_TC << 4) | (1 << 3) | ((APID_TC_DEFAULT >> 8) & 0x07);
    packet[1] = APID_TC_DEFAULT & 0xFF;
    packet[2] = (0x03 << 6) | ((seq_cnt >> 8) & 0x3F);
    packet[3] = seq_cnt & 0xFF;
    seq_cnt = (seq_cnt + 1) & 0x3FFF;
    
    // PUS TC secondary header (5 bytes), replacing the old 6-byte time stamp.
    //   [6] version 0x2N  (N = requested ack flags)
    //   [7] service        8 = function management
    //   [8] subtype        the command id, so the 0x01..0x53 space survives
    //   [9..10] source id  1 = this ground station
    // Arguments follow immediately at offset 11. There is no separate cmd_id
    // or args_len byte any more — the length is derived from the frame, which
    // is what the OBC and satellite now both expect.
    packet[6]  = 0x20 | PUS_ACK_ACCEPT | PUS_ACK_COMPLETE;
    packet[7]  = service;
    packet[8]  = cmd_id;
    packet[9]  = 0x00;
    packet[10] = 0x01;

    for (size_t i = 0; i < args_len; i++) {
        packet[11 + i] = args[i];
    }

    uint16_t data_len = 5 + args_len + 2 - 1;  // PUS sec_hdr(5) + args + CRC(2) - 1
    packet[4] = (data_len >> 8) & 0xFF;
    packet[5] = data_len & 0xFF;
    
    uint16_t packet_len = 6 + data_len + 1; // Primary + (data_len + 1)
    
    uint16_t crc = calculate_crc16(packet, packet_len - 2);
    packet[packet_len - 2] = (crc >> 8) & 0xFF;
    packet[packet_len - 1] = crc & 0xFF;
    
    link_transmit_packet(packet, packet_len);

    /* Bench mode: also push the telecommand straight down the OBC UART.
       With a single Heltec there is no satellite to relay an uplinked TC, so
       without this the command path could not be tested at all. Sending on
       both means the full loop works either way — over the air when a second
       board exists, over the wire when it does not. The OBC ignores nothing:
       it CRC-checks and executes identically from either source, and answers
       with a PUS S1 verification report that comes straight back up the same
       wire. */
    obc_bridge_send(packet, packet_len);
}

static void build_and_send_tc(uint8_t cmd_id, const uint8_t *args, size_t args_len) {
    build_and_send_tc_svc(PUS_SVC_FUNCTION, cmd_id, args, args_len);
}

/* ---- Task 5: PUS service 3 housekeeping commands ---------------------------
   Rates are in mHz (4000 = 4 Hz) so no float parsing is involved.
     HK_ENABLE <sid> | HK_DISABLE <sid> | HK_REPORT [sid|255] | HK_ONESHOT <sid>
     HK_RATE <sid> <mHz>
     HK_PARAMS <mHz> <0|1> <pid,pid,...>      e.g. HK_PARAMS 10000 1 0x0205,0x0206
     HK_SUBSYS <subsys> <mHz> <0|1>           1 EPS 2 ADCS 3 OBC 4 COMM 5 PAYLOAD
     HK_GROUP  <sid> <mHz> <0|1>
     HK_GATE <0|1> | HK_DEFAULTS                                                   */
static bool handle_hk_command(const String &cmd, const String &a) {
    uint8_t b[64]; size_t n = 0; uint8_t st;
    auto tok = [&](int i) -> String {            /* i-th space-separated token */
        int s = 0;
        for (int k = 0; k < i; k++) { s = a.indexOf(' ', s); if (s < 0) return ""; s++; }
        int e = a.indexOf(' ', s);
        return e < 0 ? a.substring(s) : a.substring(s, e);
    };
    auto num = [&](int i) -> uint32_t { return strtoul(tok(i).c_str(), NULL, 0); };
    if      (cmd == "HK_ENABLE")  { st = 5;  b[n++] = num(0); }
    else if (cmd == "HK_DISABLE") { st = 6;  b[n++] = num(0); }
    else if (cmd == "HK_REPORT")  { st = 9;  b[n++] = a.length() ? num(0) : 0xFF; }
    else if (cmd == "HK_ONESHOT") { st = 27; b[n++] = num(0); }
    else if (cmd == "HK_RATE")    { st = 31; uint16_t r = num(1); b[n++] = num(0); b[n++] = r >> 8; b[n++] = r & 0xFF; }
    else if (cmd == "HK_GATE")    { st = 140; b[n++] = num(0) ? 1 : 0; }
    else if (cmd == "HK_DEFAULTS"){ st = 141; }
    else if (cmd == "HK_PARAMS" || cmd == "HK_SUBSYS" || cmd == "HK_GROUP") {
        st = 128;
        bool params = cmd == "HK_PARAMS";
        uint16_t r = params ? num(0) : num(1);
        uint8_t act = (params ? num(1) : num(2)) ? 1 : 0;
        b[n++] = params ? 0 : (cmd == "HK_SUBSYS" ? 1 : 2);
        b[n++] = r >> 8; b[n++] = r & 0xFF; b[n++] = act;
        if (params) {
            String list = tok(2);
            size_t cnt_at = n++;
            uint8_t cnt = 0;
            int s = 0;
            while (s < (int)list.length() && n + 2 <= sizeof(b)) {
                int e = list.indexOf(',', s);
                if (e < 0) e = list.length();
                uint16_t pid = strtoul(list.substring(s, e).c_str(), NULL, 0);
                b[n++] = pid >> 8; b[n++] = pid & 0xFF; cnt++;
                s = e + 1;
            }
            b[cnt_at] = cnt;
        } else {
            b[n++] = num(0);
        }
    } else {
        return false;
    }
    build_and_send_tc_svc(PUS_SVC_HOUSEKEEPING, st, b, n);
    return true;
}

static void handle_single_command_line(String line) {
    if (line == "STATUS") {
        link_print_status_json();
        return;
    }
    
    if (!line.startsWith("TC ")) return;
    
    int space = line.indexOf(' ', 3);
    String cmdStr = (space == -1) ? line.substring(3) : line.substring(3, space);
    String argsStr = (space == -1) ? "" : line.substring(space + 1);
    if (cmdStr.startsWith("HK_") && handle_hk_command(cmdStr, argsStr)) return;

    uint8_t args[32];
    size_t args_len = 0;
    uint8_t cmd_id = 0;
    
    if (cmdStr == "PING") {
        cmd_id = TC_PING;
        uint16_t echo_id = argsStr.toInt();
        args[0] = (echo_id >> 8) & 0xFF;
        args[1] = echo_id & 0xFF;
        args_len = 2;
    } else if (cmdStr == "REBOOT_OBC") {
        cmd_id = TC_REBOOT_OBC;
    } else if (cmdStr == "REBOOT_HELTEC") {
        cmd_id = TC_REBOOT_HELTEC; // reboot the SATELLITE transceiver (was: ESP.restart() — rebooted the GS itself!)
    } else if (cmdStr == "SAFE_MODE") {
        cmd_id = TC_SAFE_MODE;
        args[0] = argsStr.toInt() & 0xFF;
        args_len = 1;
    } else if (cmdStr == "SET_LORA") {
        Serial.println("{\"type\":\"ERR\",\"msg\":\"SET_LORA retired: the link is ESP-NOW (channel set in config.h)\"}");
        return;
    } else if (cmdStr == "SCHEDULE_IMAGING") {
        // SCHEDULE_IMAGING <delay_s> [mode 0=still 1=video] [duration_s]
        cmd_id = TC_SCHEDULE_IMAGING;
        int s1 = argsStr.indexOf(' ');
        int s2 = (s1 == -1) ? -1 : argsStr.indexOf(' ', s1 + 1);
        uint16_t delay_s = (s1 == -1 ? argsStr : argsStr.substring(0, s1)).toInt();
        uint8_t  mode    = (s1 == -1) ? 0 : (s2 == -1 ? argsStr.substring(s1 + 1) : argsStr.substring(s1 + 1, s2)).toInt();
        uint16_t dur     = (s2 == -1) ? 10 : argsStr.substring(s2 + 1).toInt();
        if (delay_s == 0 || delay_s > 3600 || mode > 1 || dur == 0 || dur > 120) {
            Serial.println("{\"type\":\"ERR\",\"msg\":\"SCHEDULE_IMAGING <delay 1-3600 s> <mode 0|1> <duration 1-120 s>\"}");
            return;
        }
        args[0] = delay_s >> 8; args[1] = delay_s & 0xFF;
        args[2] = mode;
        args[3] = dur >> 8;     args[4] = dur & 0xFF;
        args_len = 5;
    } else if (cmdStr == "ADCS_LOG") {
        // ADCS_LOG <rate_hz> <duration_s> <flags: 1 SD, 2 console, 3 both>   (rate 0 = stop)
        cmd_id = TC_ADCS_LOG;
        int s1 = argsStr.indexOf(' '), s2 = argsStr.indexOf(' ', s1 + 1);
        uint16_t rate = argsStr.substring(0, s1).toInt();
        uint16_t dur = (s1 < 0) ? 60 : argsStr.substring(s1 + 1, s2 < 0 ? argsStr.length() : s2).toInt();
        uint8_t fl = (s2 < 0) ? 1 : argsStr.substring(s2 + 1).toInt();
        args[0] = rate >> 8; args[1] = rate & 0xFF; args[2] = dur >> 8; args[3] = dur & 0xFF; args[4] = fl;
        args_len = 5;
    } else if (cmdStr == "CHANNEL_POLICY") {
        // CHANNEL_POLICY <0 exclusive | 1 shared>
        cmd_id = TC_SET_CHANNEL_POLICY;
        args[0] = argsStr.toInt() ? 1 : 0;
        args_len = 1;
    } else if (cmdStr == "GPS_POWER") {
        cmd_id = TC_GPS_POWER;
        args[0] = argsStr.toInt() & 0xFF;
        args_len = 1;
    } else if (cmdStr == "TIME_SYNC") {
        cmd_id = TC_TIME_SYNC;
        uint32_t ts = (uint32_t) strtoul(argsStr.c_str(), NULL, 10);
        if (ts == 0) {
            Serial.println("{\"type\":\"ERR\",\"msg\":\"TIME_SYNC requires non-zero UTC epoch timestamp\"}");
            return;
        }
        args[0] = (ts >> 24) & 0xFF;
        args[1] = (ts >> 16) & 0xFF;
        args[2] = (ts >> 8) & 0xFF;
        args[3] = ts & 0xFF;
        args_len = 4;
    } else if (cmdStr == "PI5_CONTROL") {
        cmd_id = TC_PI5_CONTROL;
        args[0] = argsStr.toInt() & 0xFF;
        args_len = 1;
    } else if (cmdStr == "SET_TM_RATE") {
        cmd_id = TC_SET_TM_RATE;
        int sp = argsStr.indexOf(' ');
        if (sp != -1) {
            uint16_t apid = strtol(argsStr.substring(0, sp).c_str(), NULL, 16);
            uint16_t rate = argsStr.substring(sp + 1).toInt();
            args[0] = (apid >> 8) & 0xFF;
            args[1] = apid & 0xFF;
            args[2] = (rate >> 8) & 0xFF;
            args[3] = rate & 0xFF;
            args_len = 4;
        }
    } else if (cmdStr == "REQUEST_HK") {
        cmd_id = TC_REQUEST_HK;
    } else if (cmdStr == "REQUEST_TM") {
        cmd_id = TC_REQUEST_TM;
        uint16_t apid = strtol(argsStr.c_str(), NULL, 16);
        args[0] = (apid >> 8) & 0xFF;
        args[1] = apid & 0xFF;
        args_len = 2;
    } else if (cmdStr == "SDR_FREQ" || cmdStr == "SDR_RATE") {
        cmd_id = (cmdStr == "SDR_FREQ") ? TC_SDR_SET_FREQ : TC_SDR_SET_RATE;
        uint32_t v = strtoul(argsStr.c_str(), NULL, 10);
        args[0] = (v >> 24) & 0xFF; args[1] = (v >> 16) & 0xFF;
        args[2] = (v >> 8) & 0xFF;  args[3] = v & 0xFF;
        args_len = 4;
    } else if (cmdStr == "SDR_GAIN") {
        cmd_id = TC_SDR_SET_GAIN;
        args[0] = (uint8_t)(int8_t)argsStr.toInt();   // -1 = auto
        args_len = 1;
    } else if (cmdStr == "SDR_SCAN") {
        // SDR_SCAN <f_start> <f_stop> <step>
        cmd_id = TC_SDR_SCAN;
        int s1 = argsStr.indexOf(' '), s2 = argsStr.lastIndexOf(' ');
        if (s1 == -1 || s2 == s1) {
            Serial.println("{\"type\":\"ERR\",\"msg\":\"SDR_SCAN needs <start> <stop> <step> in Hz\"}");
            return;
        }
        uint32_t f0 = strtoul(argsStr.substring(0, s1).c_str(), NULL, 10);
        uint32_t f1 = strtoul(argsStr.substring(s1 + 1, s2).c_str(), NULL, 10);
        uint16_t st = (uint16_t)strtoul(argsStr.substring(s2 + 1).c_str(), NULL, 10);
        args[0]=(f0>>24)&0xFF; args[1]=(f0>>16)&0xFF; args[2]=(f0>>8)&0xFF; args[3]=f0&0xFF;
        args[4]=(f1>>24)&0xFF; args[5]=(f1>>16)&0xFF; args[6]=(f1>>8)&0xFF; args[7]=f1&0xFF;
        args[8]=(st>>8)&0xFF;  args[9]=st&0xFF;
        args_len = 10;
    } else if (cmdStr == "SDR_RECORD") {
        cmd_id = TC_SDR_RECORD;
        uint16_t sec = argsStr.toInt();
        args[0] = (sec >> 8) & 0xFF; args[1] = sec & 0xFF;
        args_len = 2;
    } else if (cmdStr == "SDR_SPECTRUM") {
        cmd_id = TC_SDR_GET_SPECTRUM;
        args[0] = argsStr.toInt() & 0xFF;
        args_len = 1;
    } else if (cmdStr == "SET_MODE") {
        cmd_id = TC_SET_MODE;
        args[0] = argsStr.toInt() & 0xFF;
        args_len = 1;
    } else if (cmdStr == "EPS_RAIL") {
        // EPS_RAIL <rail> <0|1>
        cmd_id = TC_EPS_RAIL;
        int sp = argsStr.indexOf(' ');
        args[0] = argsStr.substring(0, sp).toInt() & 0xFF;
        args[1] = argsStr.substring(sp + 1).toInt() ? 1 : 0;
        args_len = 2;
    } else if (cmdStr == "SET_BATT_THRESH") {
        // SET_BATT_THRESH <safe_mV> <survival_mV>
        cmd_id = TC_SET_BATT_THRESH;
        int sp = argsStr.indexOf(' ');
        uint16_t a = argsStr.substring(0, sp).toInt();
        uint16_t b = argsStr.substring(sp + 1).toInt();
        args[0]=(a>>8)&0xFF; args[1]=a&0xFF; args[2]=(b>>8)&0xFF; args[3]=b&0xFF;
        args_len = 4;
    } else if (cmdStr == "PI_POWER") {
        cmd_id = TC_PI_POWER;
        args[0] = argsStr.toInt() ? 1 : 0;
        args_len = 1;
    } else if (cmdStr == "GET_STATUS") {
        cmd_id = TC_PL_GET_STATUS;
    } else if (cmdStr == "CAPTURE_OPTICAL") {
        cmd_id = TC_PL_CAPTURE_OPTICAL;
    } else if (cmdStr == "CAPTURE_THERMAL") {
        cmd_id = TC_PL_CAPTURE_THERMAL;
    } else if (cmdStr == "CAPTURE_FUSION") {
        cmd_id = TC_PL_CAPTURE_FUSION;
    } else if (cmdStr == "RECORD_VIDEO") {
        // RECORD_VIDEO <seconds>
        cmd_id = TC_PL_RECORD_VIDEO;
        uint16_t d = argsStr.toInt();
        args[0] = (d >> 8) & 0xFF; args[1] = d & 0xFF;
        args_len = 2;
    } else if (cmdStr == "START_COMINT") {
        // START_COMINT <hz>
        cmd_id = TC_PL_START_COMINT;
        uint32_t f = strtoul(argsStr.c_str(), NULL, 10);
        args[0]=(f>>24)&0xFF; args[1]=(f>>16)&0xFF; args[2]=(f>>8)&0xFF; args[3]=f&0xFF;
        args_len = 4;
    } else if (cmdStr == "STOP_COMINT") {
        cmd_id = TC_PL_STOP_COMINT;
    } else if (cmdStr == "START_LIVE_COMINT") {
        // START_LIVE_COMINT <hz>
        cmd_id = TC_PL_START_LIVE_COMINT;
        uint32_t f = strtoul(argsStr.c_str(), NULL, 10);
        args[0]=(f>>24)&0xFF; args[1]=(f>>16)&0xFF; args[2]=(f>>8)&0xFF; args[3]=f&0xFF;
        args_len = 4;
    } else if (cmdStr == "STOP_LIVE_COMINT") {
        cmd_id = TC_PL_STOP_LIVE_COMINT;
    } else if (cmdStr == "START_SPECTRUM_SWEEP") {
        // START_SPECTRUM_SWEEP <start_hz> <stop_hz>
        cmd_id = TC_PL_SPECTRUM_SWEEP;
        int sp = argsStr.indexOf(' ');
        uint32_t a = strtoul(argsStr.substring(0, sp).c_str(), NULL, 10);
        uint32_t b = strtoul(argsStr.substring(sp + 1).c_str(), NULL, 10);
        args[0]=(a>>24)&0xFF; args[1]=(a>>16)&0xFF; args[2]=(a>>8)&0xFF; args[3]=a&0xFF;
        args[4]=(b>>24)&0xFF; args[5]=(b>>16)&0xFF; args[6]=(b>>8)&0xFF; args[7]=b&0xFF;
        args_len = 8;
    } else if (cmdStr == "START_TRIGGER_REC") {
        // START_TRIGGER_REC <hz>
        cmd_id = TC_PL_TRIGGER_REC;
        uint32_t f = strtoul(argsStr.c_str(), NULL, 10);
        args[0]=(f>>24)&0xFF; args[1]=(f>>16)&0xFF; args[2]=(f>>8)&0xFF; args[3]=f&0xFF;
        args_len = 4;
    } else if (cmdStr == "SET_TEMP_THRESH") {
        // SET_TEMP_THRESH <degC>  — uplinked as hundredths, integer on the wire
        cmd_id = TC_PL_SET_TEMP_THRESH;
        float tf = argsStr.toFloat() * 100.0f;
        int16_t t = (int16_t)(tf + (tf >= 0.0f ? 0.5f : -0.5f));
        args[0] = (t >> 8) & 0xFF; args[1] = t & 0xFF;
        args_len = 2;
    } else if (cmdStr == "START_THERM_MON") {
        // START_THERM_MON <seconds>
        cmd_id = TC_PL_START_THERM_MON;
        uint16_t i = argsStr.toInt();
        args[0] = (i >> 8) & 0xFF; args[1] = i & 0xFF;
        args_len = 2;
    } else if (cmdStr == "STOP_THERM_MON") {
        cmd_id = TC_PL_STOP_THERM_MON;
    } else if (cmdStr == "RUN_MISSION_SEQ") {
        // RUN_MISSION_SEQ <name> — the sequence name travels as raw text
        cmd_id = TC_PL_RUN_MISSION;
        args_len = argsStr.length();
        if (args_len > 32) args_len = 32;
        for (uint8_t i = 0; i < args_len; i++) args[i] = (uint8_t)argsStr[i];
    } else if (cmdStr == "ABORT_MISSION") {
        cmd_id = TC_PL_ABORT_MISSION;
    } else if (cmdStr == "ENTER_SAFE_MODE") {
        cmd_id = TC_PL_ENTER_SAFE_MODE;
    } else if (cmdStr == "EXIT_SAFE_MODE") {
        cmd_id = TC_PL_EXIT_SAFE_MODE;
    } else if (cmdStr == "REQUEST_DATA_SVC") {
        cmd_id = TC_PL_REQUEST_DATA_SVC;
    } else if (cmdStr == "CLOSE_DATA_SVC") {
        cmd_id = TC_PL_CLOSE_DATA_SVC;
    } else if (cmdStr == "GET_MANIFEST") {
        cmd_id = TC_PL_GET_MANIFEST;
    } else if (cmdStr == "SHUTDOWN") {
        cmd_id = TC_PL_SHUTDOWN;
    } else if (cmdStr == "CAM_CAPTURE") {
        cmd_id = TC_CAM_CAPTURE;
    } else if (cmdStr == "THERMAL_CAPTURE") {
        cmd_id = TC_THERMAL_CAPTURE;
    } else if (cmdStr == "CAM_INTERVAL") {
        cmd_id = TC_CAM_SET_INTERVAL;
        uint16_t s = argsStr.toInt();
        args[0] = (s >> 8) & 0xFF; args[1] = s & 0xFF;
        args_len = 2;
    } else if (cmdStr == "CAM_STOP") {
        cmd_id = TC_CAM_STOP_TIMELAPSE;
    } else if (cmdStr == "GET_FILE_LIST") {
        cmd_id = TC_GET_FILE_LIST;
    } else if (cmdStr == "DOWNLINK_FILE") {
        // DOWNLINK_FILE <id> <chunk>
        cmd_id = TC_DOWNLINK_FILE;
        int sp = argsStr.indexOf(' ');
        uint16_t id = argsStr.substring(0, sp).toInt();
        uint16_t ch = argsStr.substring(sp + 1).toInt();
        args[0]=(id>>8)&0xFF; args[1]=id&0xFF; args[2]=(ch>>8)&0xFF; args[3]=ch&0xFF;
        args_len = 4;
    } else if (cmdStr == "SELF_TEST") {
        cmd_id = TC_SELF_TEST;
    } else if (cmdStr == "GET_BOOT_INFO") {
        cmd_id = TC_GET_BOOT_INFO;
    } else if (cmdStr == "SENSOR_RESET") {
        cmd_id = TC_SENSOR_RESET;
        args[0] = strtoul(argsStr.c_str(), NULL, 0) & 0xFF;
        args_len = 1;
    } else if (cmdStr == "MAG_SAMPLE") {
        cmd_id = TC_MAG_SAMPLE;
    } else if (cmdStr == "TX_ENABLE") {
        cmd_id = TC_TX_ENABLE;
        args[0] = argsStr.toInt() ? 1 : 0;
        args_len = 1;
    } else if (cmdStr == "ENABLE_TM") {
        cmd_id = TC_ENABLE_TM;
        int sp = argsStr.indexOf(' ');
        if (sp != -1) {
            uint16_t apid = strtol(argsStr.substring(0, sp).c_str(), NULL, 16);
            uint8_t en = argsStr.substring(sp + 1).toInt() & 0xFF;
            args[0] = (apid >> 8) & 0xFF;
            args[1] = apid & 0xFF;
            args[2] = en;
            args_len = 3;
        }
    } else {
        Serial.println("UNKNOWN COMMAND");
        return;
    }
    
    build_and_send_tc(cmd_id, args, args_len);
}

void process_serial_input() {
    static char buf[256];
    static size_t idx = 0;

    while (Serial.available() > 0) {
        char c = (char)Serial.read();
        if (c == '\r') continue;
        if (c == '\n') {
            buf[idx] = '\0';
            if (idx > 0) {
                String line = String(buf);
                line.trim();
                if (line.length() > 0) {
                    handle_single_command_line(line);
                }
            }
            idx = 0;
        } else {
            if (idx < sizeof(buf) - 1) {
                buf[idx++] = c;
            } else {
                idx = 0; // overflow reset
            }
        }
    }
}
