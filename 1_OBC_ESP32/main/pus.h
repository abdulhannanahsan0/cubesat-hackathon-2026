#ifndef PUS_H
#define PUS_H

#include <stdint.h>
#include <stdbool.h>
#include <stddef.h>

/*
 * ECSS-E-ST-70-41 "PUS-lite" — the four services that earn their bytes on
 * this mission, and none of the rest.
 *
 *   S1  Request verification  — TC accepted / executed / failed, with a code.
 *   S3  Housekeeping          — the existing 0x100/0x200/0x210/0x300 reports.
 *   S5  Event reporting       — the big one. Onboard anomalies used to exist
 *                               only in the serial log, where nobody on the
 *                               ground could ever see them.
 *   S17 Test                  — connection test (the old PING).
 *
 * Deliberately NOT implemented: S11 scheduling, S12 monitoring, S13 large
 * data transfer, S15 storage. Real cost, no current need.
 *
 * Wire format: the CCSDS primary header is unchanged. What used to be a
 * bespoke 6-byte secondary header is now a PUS secondary header. All fields
 * big-endian, matching the rest of the link.
 *
 *   TM secondary header (11 bytes)        TC secondary header (5 bytes)
 *     u8  version   0x20                    u8  version+ack (0x2N)
 *     u8  service                           u8  service
 *     u8  subtype                           u8  subtype
 *     u16 msg_counter                       u16 source_id
 *     u32 time_seconds
 *     u16 time_ms
 */

#define PUS_VERSION_TM      0x20   /* PUS version 2, TM */
#define PUS_VERSION_TC      0x20   /* PUS version 2, TC (| ack flags) */
#define PUS_TM_SEC_HDR_LEN  11
#define PUS_TC_SEC_HDR_LEN  5

/* TC acknowledgement request flags (low nibble of the TC version byte) */
#define PUS_ACK_ACCEPT      0x01
#define PUS_ACK_START       0x02
#define PUS_ACK_PROGRESS    0x04
#define PUS_ACK_COMPLETE    0x08

/* ---- Services ---- */
#define PUS_SVC_VERIFICATION 1
#define PUS_SVC_HOUSEKEEPING 3
#define PUS_SVC_EVENT        5
#define PUS_SVC_FUNCTION     8   /* function management: TCs live here   */
#define PUS_SVC_TEST        17

/* Telecommands are carried as S8 (function management) with the command id
   in the subtype field, so the existing 0x01..0x45 id space survives intact
   and the ground station keeps its readable text interface. User arguments
   begin immediately after the 5-byte TC secondary header. */
#define PUS_TC_ARG_OFFSET   (6 + PUS_TC_SEC_HDR_LEN)   /* = 11 */

/* S1 subtypes */
#define PUS_ST1_ACCEPT_OK    1
#define PUS_ST1_ACCEPT_FAIL  2
#define PUS_ST1_EXEC_OK      7
#define PUS_ST1_EXEC_FAIL    8

/* S3 subtypes */
#define PUS_ST3_HK_REPORT   25

/* S5 subtypes = severity */
#define PUS_SEV_INFO         1
#define PUS_SEV_LOW          2
#define PUS_SEV_MEDIUM       3
#define PUS_SEV_HIGH         4

/* S17 subtypes */
#define PUS_ST17_CONN_TEST   1
#define PUS_ST17_CONN_REPORT 2

/* ---- S1 failure codes ---- */
#define PUS_FAIL_ILLEGAL_APID    1
#define PUS_FAIL_INCOMPLETE      2
#define PUS_FAIL_CRC             3
#define PUS_FAIL_ILLEGAL_TYPE    4
#define PUS_FAIL_ILLEGAL_SUBTYPE 5
#define PUS_FAIL_ILLEGAL_DATA    6
#define PUS_FAIL_UNAVAILABLE     7   /* subsystem absent or locked out */

/* ---- Event IDs (S5). Keep in sync with the ground decoder. ---- */
#define PUS_EVT_BOOT             0x0001
#define PUS_EVT_TIME_SET         0x0006
#define PUS_EVT_MODE_CHANGE      0x0002
#define PUS_EVT_MODE_REJECTED    0x0003
#define PUS_EVT_BATT_LOW         0x0004
#define PUS_EVT_BATT_CRITICAL    0x0005
#define PUS_EVT_SENSOR_LOST      0x0010
#define PUS_EVT_SENSOR_RECOVERED 0x0011
#define PUS_EVT_SENSOR_ABSENT    0x0012
#define PUS_EVT_BNO_MAG_DEAD     0x0013
#define PUS_EVT_MAG_SAMPLED      0x0015
#define PUS_EVT_MAG_CALIBRATED   0x0016   /* hard-iron offsets valid: p1 smallest axis span uT, p2 chip (0 HMC, 1 QMC) */
#define PUS_EVT_I2C_BUS_FAULT    0x0014
#define PUS_EVT_PI_LINK_LOST     0x0020
#define PUS_EVT_PI_LINK_UP       0x0021
#define PUS_EVT_PI_STORE_FAIL    0x0022
#define PUS_EVT_SDR_STARTED      0x0030
#define PUS_EVT_SDR_STOPPED      0x0031
#define PUS_EVT_IMAGE_CAPTURED   0x0032
#define PUS_EVT_TC_REJECTED      0x0040
#define PUS_EVT_HELTEC_LINK_LOST 0x0050
#define PUS_EVT_HELTEC_LINK_UP   0x0051
/* Task 3 payload chain */
#define PUS_EVT_IMAGING_SCHEDULED 0x0060  /* p1 delay_s, p2 plan id            */
#define PUS_EVT_IMAGING_FIRED     0x0061  /* p1 mode (0 still,1 video), p2 plan */
#define PUS_EVT_CHANNEL_HANDOVER  0x0062  /* p1 policy (0 excl,1 shared), p2 grant_s */
#define PUS_EVT_CHANNEL_RESUMED   0x0063  /* p1 TM packets replayed, p2 result (0xFF revoked) */
#define PUS_EVT_CHANNEL_DENIED    0x0064  /* p1 reason (1 mode lockout, 2 busy), p2 kind */
#define PUS_EVT_IMAGING_FAILED    0x0065  /* p1 reason (1 args, 2 busy, 3 no request), p2 plan */
/* ADCS experiments logger */
#define PUS_EVT_ADCS_LOG_START    0x0070  /* p1 rate Hz, p2 SD file index (0xFFFF none) */
#define PUS_EVT_ADCS_LOG_STOP     0x0071  /* p1 samples (sat.), p2 read errors */

/* Serialise a PUS TM secondary header into dst (PUS_TM_SEC_HDR_LEN bytes).
   Returns dst + PUS_TM_SEC_HDR_LEN. */
uint8_t *pus_write_tm_header(uint8_t *dst, uint8_t service, uint8_t subtype,
                             uint32_t t_s, uint16_t t_ms);

/* Queue an S5 event report for downlink. Safe to call from any task; drops
   the event (and says so once) rather than blocking if the queue is full. */
void pus_event(uint8_t severity, uint16_t event_id, uint16_t p1, uint16_t p2);

/* Queue an S1 verification report for a telecommand. */
void pus_verify(uint8_t subtype, uint8_t tc_id, uint8_t failure_code);

/* Drain one pending report into buf (max len). Returns bytes written, or 0
   if nothing is pending. Called by the packetizer. */
size_t pus_pop_report(uint8_t *buf, size_t max);

void pus_init(void);

#endif /* PUS_H */
