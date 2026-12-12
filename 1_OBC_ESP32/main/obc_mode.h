#ifndef OBC_MODE_H
#define OBC_MODE_H

#include <stdint.h>
#include <stdbool.h>

/*
 * Spacecraft operating ("boot") modes, persisted in NVS so the OBC
 * boots back into the last commanded mode after a reset.
 *
 *   0 NOMINAL  — full ops: payload allowed, all telemetry streaming.
 *   1 SAFE     — Pi 5 commanded to shut down, SDR stopped. Bus telemetry
 *                continues at a reduced rate so the ground can diagnose.
 *   2 SURVIVAL — payload locked out plus a real minimum-power profile:
 *                EPS beacon only, 30 s cadence, reduced TX power.
 *
 * The current mode is downlinked in bits 5-6 of eps_status (APID 0x100);
 * bits 0-4 remain the sensor-presence bitmap.
 *
 * Mode demotion can also happen autonomously on low battery — see
 * obc_mode_check_battery(). Promotion back to NOMINAL is always a ground
 * decision.
 */

typedef enum {
    OBC_MODE_NOMINAL  = 0,
    OBC_MODE_SAFE     = 1,
    OBC_MODE_SURVIVAL = 2,
} obc_mode_t;

void        obc_mode_init(void);          /* load persisted mode at boot   */
obc_mode_t  obc_mode_get(void);
void        obc_mode_set(obc_mode_t m);   /* applies side effects + persists */
const char *obc_mode_name(obc_mode_t m);
uint8_t     obc_mode_status_bits(void);   /* (mode & 0x03) << 5             */

/* Replays a queued payload lock-out once the Pi UART driver exists.
   Called by rpi5_link_task after uart_driver_install(). */
void        obc_mode_deferred_apply(void);

/* Per-mode power/duty profile, read by the packetizer and radio. */
uint16_t    obc_mode_tm_period_ms(void);
int8_t      obc_mode_tx_power_dbm(void);
bool        obc_mode_payload_allowed(void);
bool        obc_mode_apid_enabled(uint16_t apid);

/* Autonomous safing on battery voltage (mV, 0 = no sensor fitted). */
void        obc_mode_check_battery(uint16_t batt_mv);
void        obc_mode_set_batt_thresholds(uint16_t safe_mv, uint16_t survival_mv);

#endif
