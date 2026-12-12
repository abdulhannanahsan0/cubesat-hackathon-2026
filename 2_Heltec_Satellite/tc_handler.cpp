#include "tc_handler.h"
#include "pus_ids.h"
#include "config.h"
#include "ccsds_packet.h"
#include "espnow_comm.h"
#include "obc_link.h"

//
// FIXES vs previous version:
//  1. WIRE FORMAT MISMATCH: The ground station transmits TC payloads as
//     [cmd_id][args...] with NO args_len byte, but this handler cast the
//     payload to a struct with an args_len field — so the first argument
//     byte was misread as a length and almost every parameterized TC was
//     NACKed or misinterpreted. The handler now derives args_len from the
//     packet length, matching the GS tc_builder exactly.
//  2. No CRC verification was performed on incoming TCs; a corrupted frame
//     could trigger a reboot. CRC-16-CCITT is now checked before dispatch.
//  3. TC_REBOOT_HELTEC now drains the ACK out of the radio before restart.
//

void send_tc_ack(uint8_t cmd_id, uint8_t status, uint16_t echo_id) {
    tc_ack_payload_t ack = { cmd_id, status, echo_id };
    uint8_t wire[TC_ACK_WIRE_SIZE];
    tc_ack_serialize(&ack, wire);

    uint8_t pkt[64];
    size_t pkt_len = 0;
    build_ccsds_packet(pkt, &pkt_len, APID_TC_ACK, 0, wire, sizeof(wire));
    link_queue_tx(pkt, pkt_len);
}

void handle_tc_packet(const uint8_t* data, size_t length) {
    // Minimum: pri hdr(6) + PUS TC sec hdr(5) + CRC(2)
    if (length < PUS_TC_ARG_OFFSET + 2) return;

    // Integrity check before acting on anything
    uint16_t crc_calc = crc16_ccitt(data, length - 2);
    uint16_t crc_recv = be16_read(data + length - 2);
    if (crc_calc != crc_recv) {
        Serial.println("[TC] CRC failed, frame rejected");
        return;
    }

    uint16_t apid = ((data[0] & 0x07) << 8) | data[1];
    uint8_t  type = (data[0] >> 4) & 0x01;
    if (type != 1 || apid != APID_TELECOMMAND) return;

    // PUS TC wire format: [6]=version|ack, [7]=service, [8]=subtype(cmd id),
    // [9..10]=source id, [11..]=args, last 2 bytes = CRC. The command id now
    // lives in the PUS subtype field, so there is no cmd_id or args_len byte
    // in the user data at all.
    const uint8_t* args = data + PUS_TC_ARG_OFFSET;
    size_t args_len = length - PUS_TC_ARG_OFFSET - 2;
    uint8_t cmd_id = data[8];
    uint16_t echo_id = 0;

    Serial.printf("[TC] cmd 0x%02X, %u arg bytes\n", cmd_id, (unsigned)args_len);

    /* PUS service 3 (Task 5 housekeeping) is the OBC's business entirely. */
    if (data[7] == PUS_SVC_HOUSEKEEPING) {
        obc_send_packet(data, length);
        send_tc_ack(cmd_id, 0, echo_id);
        return;
    }

    switch (cmd_id) {
        case TC_REBOOT_OBC:
            obc_send_packet(data, length);
            send_tc_ack(cmd_id, 0, echo_id);
            break;

        case TC_REBOOT_HELTEC: {
            send_tc_ack(cmd_id, 0, echo_id);
            // Pump the link until the ACK has actually left (max 500 ms)
            for (int i = 0; i < 50 && !link_tx_idle(); i++) {
                link_update();
                delay(10);
            }
            delay(100);
            ESP.restart();
            break;
        }

        case TC_SET_LORA_PARAMS:
            /* The LoRa radio is gone; ESP-NOW has no SF/CR to retune.
               NACK so a stale ground script cannot believe it succeeded. */
            send_tc_ack(cmd_id, 1, echo_id);
            break;

        case TC_GPS_POWER:
            if (args_len >= 1) {
                digitalWrite(VEXT_PIN, args[0] ? LOW : HIGH); // Vext active LOW
                send_tc_ack(cmd_id, 0, echo_id);
            } else {
                send_tc_ack(cmd_id, 1, echo_id);
            }
            break;

        case TC_REQUEST_HK:
            request_hk_packet();
            send_tc_ack(cmd_id, 0, echo_id);
            break;

        case TC_PING:
            if (args_len >= 2) {
                echo_id = ((uint16_t)args[0] << 8) | args[1];
                send_tc_ack(cmd_id, 0, echo_id);
            } else {
                send_tc_ack(cmd_id, 1, 0);
            }
            break;

        case TC_TIME_SYNC:
            if (args_len >= 4) {
                obc_send_packet(data, length); // forward so OBC syncs UTC epoch
                send_tc_ack(cmd_id, 0, echo_id);
            } else {
                send_tc_ack(cmd_id, 1, echo_id);
            }
            break;

        // Radio-side command: the satellite owns its own transmitter
        case TC_TX_ENABLE:
            if (args_len >= 1) {
                link_set_tx_enabled(args[0] != 0);
                Serial.printf("[TC] TX %s\n", args[0] ? "ENABLED" : "INHIBITED");
                send_tc_ack(cmd_id, 0, echo_id);
            } else {
                send_tc_ack(cmd_id, 1, echo_id);
            }
            break;

        // Pure OBC commands: forward transparently. Everything in the SDR
        // (0x20-0x25), power (0x30-0x33), data (0x40-0x44) and imaging
        // (0x50-0x53) ranges is executed by the OBC and relayed to the Pi.
        case TC_SET_TM_RATE:
        case TC_SAFE_MODE:
        case TC_PI5_CONTROL:
        case TC_REQUEST_TM:
        case TC_ENABLE_TM:
        case TC_SDR_SET_FREQ: case TC_SDR_SET_RATE: case TC_SDR_SET_GAIN:
        case TC_SDR_SCAN:     case TC_SDR_RECORD:   case TC_SDR_GET_SPECTRUM:
        case TC_SET_MODE:     case TC_EPS_RAIL:     case TC_SET_BATT_THRESH:
        case TC_PI_POWER:
        case TC_GET_FILE_LIST: case TC_DOWNLINK_FILE: case TC_SELF_TEST:
        case TC_GET_BOOT_INFO: case TC_SENSOR_RESET: case TC_MAG_SAMPLE:
        case TC_CAM_CAPTURE:  case TC_THERMAL_CAPTURE:
        case TC_CAM_SET_INTERVAL: case TC_CAM_STOP_TIMELAPSE:
        // Pi 5 payload vocabulary (0x60-0x74). The Heltec has no opinion on
        // these — the OBC turns them into ICD frames for the payload.
        case TC_PL_GET_STATUS:       case TC_PL_CAPTURE_OPTICAL:
        case TC_PL_RECORD_VIDEO:     case TC_PL_CAPTURE_THERMAL:
        case TC_PL_START_COMINT:     case TC_PL_STOP_COMINT:
        case TC_PL_REQUEST_DATA_SVC: case TC_PL_CLOSE_DATA_SVC:
        case TC_PL_ENTER_SAFE_MODE:
        case TC_PL_EXIT_SAFE_MODE:   case TC_PL_SET_TEMP_THRESH:
        case TC_PL_START_THERM_MON:  case TC_PL_STOP_THERM_MON:
        case TC_PL_SPECTRUM_SWEEP:   case TC_PL_TRIGGER_REC:
        case TC_PL_CAPTURE_FUSION:   case TC_PL_RUN_MISSION:
        case TC_PL_ABORT_MISSION:    case TC_PL_GET_MANIFEST:
        case TC_PL_START_LIVE_COMINT: case TC_PL_STOP_LIVE_COMINT:
        case TC_PL_SHUTDOWN:
        case TC_SCHEDULE_IMAGING:    case TC_SET_CHANNEL_POLICY:
        case TC_ADCS_LOG:
            obc_send_packet(data, length);
            send_tc_ack(cmd_id, 0, echo_id);
            break;

        default:
            send_tc_ack(cmd_id, 1, echo_id); // NACK_INVALID
            break;
    }
}
