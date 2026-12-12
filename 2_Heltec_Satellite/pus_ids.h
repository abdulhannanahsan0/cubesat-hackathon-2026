#ifndef PUS_IDS_H
#define PUS_IDS_H

/*
 * Shared PUS + telecommand identifiers for the Arduino boards.
 * Must stay in lock-step with OBC_Firmware/main/pus.h and the Python decoder.
 */

#define PUS_VERSION_TM       0x20
#define PUS_VERSION_TC       0x20
#define PUS_TC_SEC_HDR_LEN   5
#define PUS_TM_SEC_HDR_LEN   11
#define PUS_TC_ARG_OFFSET    (6 + PUS_TC_SEC_HDR_LEN)   /* = 11 */

#define PUS_ACK_ACCEPT       0x01
#define PUS_ACK_START        0x02
#define PUS_ACK_PROGRESS     0x04
#define PUS_ACK_COMPLETE     0x08

#define PUS_SVC_VERIFICATION 1
#define PUS_SVC_HOUSEKEEPING 3
#define PUS_SVC_EVENT        5
#define PUS_SVC_FUNCTION     8
#define PUS_SVC_TEST        17

#define PUS_ST1_ACCEPT_OK    1
#define PUS_ST1_ACCEPT_FAIL  2
#define PUS_ST1_EXEC_OK      7
#define PUS_ST1_EXEC_FAIL    8
#define PUS_ST3_HK_REPORT   25
#define PUS_ST17_CONN_TEST   1
#define PUS_ST17_CONN_REPORT 2

#define PUS_SEV_INFO         1
#define PUS_SEV_LOW          2
#define PUS_SEV_MEDIUM       3
#define PUS_SEV_HIGH         4

/* ---- Telecommand ids (carried in the PUS TC subtype field) ---- */
#define TC_SDR_SET_FREQ      0x20
#define TC_SDR_SET_RATE      0x21
#define TC_SDR_SET_GAIN      0x22
#define TC_SDR_SCAN          0x23
#define TC_SDR_RECORD        0x24
#define TC_SDR_GET_SPECTRUM  0x25
#define TC_SET_MODE          0x30
#define TC_EPS_RAIL          0x31
#define TC_SET_BATT_THRESH   0x32
#define TC_PI_POWER          0x33
#define TC_GET_FILE_LIST     0x40
#define TC_DOWNLINK_FILE     0x41
#define TC_SELF_TEST         0x42
#define TC_GET_BOOT_INFO     0x43
#define TC_SENSOR_RESET      0x44
#define TC_TX_ENABLE         0x45
#define TC_MAG_SAMPLE        0x46
/* --- Pi 5 payload, Artas's action vocabulary. Executed by the OBC and
       relayed to the Pi over the binary ICD; the Heltec only forwards. */
#define TC_PL_GET_STATUS       0x60
#define TC_PL_CAPTURE_OPTICAL  0x61
#define TC_PL_RECORD_VIDEO     0x62
#define TC_PL_CAPTURE_THERMAL  0x64
#define TC_PL_START_COMINT     0x65
#define TC_PL_STOP_COMINT      0x66
#define TC_PL_REQUEST_DATA_SVC 0x67
#define TC_PL_CLOSE_DATA_SVC   0x68
#define TC_PL_ENTER_SAFE_MODE  0x69
#define TC_PL_EXIT_SAFE_MODE   0x6A
#define TC_PL_SET_TEMP_THRESH  0x6B
#define TC_PL_START_THERM_MON  0x6C
#define TC_PL_STOP_THERM_MON   0x6D
#define TC_PL_SPECTRUM_SWEEP   0x6E
#define TC_PL_TRIGGER_REC      0x6F
#define TC_PL_CAPTURE_FUSION   0x70
#define TC_PL_RUN_MISSION      0x71
#define TC_PL_ABORT_MISSION    0x72
#define TC_PL_GET_MANIFEST     0x73
#define TC_PL_SHUTDOWN         0x74
#define TC_PL_START_LIVE_COMINT 0x75
#define TC_PL_STOP_LIVE_COMINT  0x76
/* --- Task 3 payload chain --- */
#define TC_SCHEDULE_IMAGING     0x54  /* u16 delay_s, u8 mode(0 still,1 video), u16 duration_s */
#define TC_SET_CHANNEL_POLICY   0x55  /* u8: 0 exclusive hand-over, 1 shared (bonus) */
#define TC_ADCS_LOG             0x47  /* u16 rate_hz, u16 duration_s, u8 flags (1 SD, 2 console) */

#define TC_CAM_CAPTURE       0x50
#define TC_THERMAL_CAPTURE   0x51
#define TC_CAM_SET_INTERVAL  0x52
#define TC_CAM_STOP_TIMELAPSE 0x53

#endif /* PUS_IDS_H */
