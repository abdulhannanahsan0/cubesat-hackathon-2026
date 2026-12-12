#ifndef HK_SCHED_H
#define HK_SCHED_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

/*
 * Task 5 — housekeeping acquisition, scheduling and packetization.
 *
 * Portable C (no RTOS calls): the OBC drives it from a FreeRTOS task, the
 * host test harness from a simulated clock. Everything platform-specific
 * comes through hk_port_t.
 *
 * Model
 *   * Parameters come from the generated database (hk_param_db.h).
 *   * Each parameter belongs to exactly one HK group (PUS "structure", SID)
 *     or is deactivated. A group has one acquisition rate; every period all
 *     its parameters are sampled together.
 *   * Samples are super-commutated: a group packs rate/1 Hz samples into one
 *     PUS (3,25) report (as many as fit), so a 4 Hz group yields ~1 packet/s
 *     with 4 time-tagged samples.
 *   * Changing the rate of a parameter subset MOVES those parameters into a
 *     group of the new rate (an existing one, or a newly allocated SID), so
 *     the change is visible as a different packet structure on the ground.
 *   * Safety-critical parameters can never be deactivated or slowed below
 *     their floor; their packets are the last to be evicted from the buffer.
 *   * If the downstream link is unavailable, finished packets are buffered
 *     (flagged "replayed") and flushed oldest-first when it returns.
 *
 * HK report (3,25) user data, big-endian:
 *   u8 sid | u16 config_version | u16 rate_mhz | u8 flags | u8 n_params |
 *   u8 n_samples | n_params * u16 param_id |
 *   n_samples * ( u16 age_ms | value[0] .. value[n_params-1] )
 *   flags: bit0 contains critical parameters, bit1 replayed from buffer,
 *          bit2 one-shot report, bit3 a source was unavailable (value 0).
 *   age_ms = packet time - acquisition time.
 *
 * Structure report (3,10): u8 sid | u8 enabled | u16 rate_mhz |
 *   u16 config_version | u8 samples_per_packet | u8 n | n * u16 param_id
 *
 * Telecommands (PUS service 3):
 *   (3,5)   enable SID             u8 sid
 *   (3,6)   disable SID            u8 sid
 *   (3,9)   report structures      u8 sid (0xFF = all)
 *   (3,27)  one-shot report        u8 sid
 *   (3,31)  set group rate         u8 sid, u16 rate_mhz
 *   (3,128) set parameter subset   u8 selector, u16 rate_mhz, u8 activate, ...
 *             selector 0: u8 n, n * u16 param_id
 *             selector 1: u8 subsystem id
 *             selector 2: u8 sid
 *   (3,140) downstream gate        u8 available (test hook for buffering)
 *   (3,141) restore default configuration
 */

#define HK_MAX_SIDS        8      /* SIDs 1..8; 1..3 are the defaults */
#define HK_MAX_DATA      104      /* user data per packet: fits the 128 B OBC frame */
#define HK_MAX_PKT       128
#define HK_OUT_RING       64      /* buffered packets while downstream is down */
#define HK_MAX_SPP        10

/* S1 failure codes (beyond the generic pus.h ones) */
#define HK_ERR_LENGTH       6     /* = PUS_FAIL_ILLEGAL_DATA */
#define HK_ERR_SUBTYPE      5     /* = PUS_FAIL_ILLEGAL_SUBTYPE */
#define HK_ERR_SID       0x20
#define HK_ERR_PARAM     0x21
#define HK_ERR_RATE      0x22     /* not one of the supported rates */
#define HK_ERR_RATE_MAX  0x23     /* above what the parameter's source allows */
#define HK_ERR_CRITICAL  0x24     /* would drop or slow safety-critical HK */
#define HK_ERR_NO_SID    0x25     /* no free group for the regrouped subset */
#define HK_ERR_TOO_LARGE 0x26     /* resulting group cannot fit one sample */
#define HK_ERR_CONFLICT  0x27     /* duplicate / contradictory request */

typedef struct {
    uint32_t (*now_ms)(void);                                   /* monotonic */
    void     (*utc)(uint32_t *s, uint16_t *ms);                 /* PUS time field */
    bool     (*acquire)(uint16_t pid, int32_t *value);          /* false = unavailable */
    bool     (*send)(const uint8_t *pkt, size_t len);           /* false = busy */
    void     (*verify)(bool ok, uint8_t tc_subtype, uint8_t code); /* S1 completion */
    void     (*log_acq)(uint8_t sid, uint16_t pid, uint32_t t_ms, int32_t value);
    void     (*log_text)(const char *msg);
} hk_port_t;

typedef struct {
    uint16_t config_version;
    uint32_t packets_sent, packets_buffered, packets_replayed;
    uint32_t dropped_normal, dropped_critical;
    uint32_t acquisitions, overruns, acquire_failures;
    uint8_t  buffer_depth;
    bool     downstream_available;
} hk_stats_t;

void hk_init(const hk_port_t *port);
void hk_tick(void);                                       /* call every 5..50 ms */
void hk_handle_tc(uint8_t subtype, const uint8_t *data, uint16_t len);
void hk_set_downstream(bool available);
void hk_get_stats(hk_stats_t *out);

/* Introspection for tests / displays */
int      hk_group_of(uint16_t pid);                       /* sid, 0 = inactive, -1 unknown */
uint16_t hk_group_rate(uint8_t sid);                      /* 0 if unused */

#endif /* HK_SCHED_H */
