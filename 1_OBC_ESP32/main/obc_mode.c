#include "obc_mode.h"
#include "ccsds_packet.h"
#include "esp_log.h"
#include "nvs_flash.h"
#include "nvs.h"
#include "tasks/rpi5_link_task.h"
#include "pus.h"

static const char *TAG = "OBC_MODE";
#define NVS_NS  "obc"
#define NVS_KEY "mode"

static obc_mode_t s_mode = OBC_MODE_NOMINAL;

/* Deferred lock-out re-assert.

   DEFECT 1 (fixed): obc_mode_init() runs from app_main() BEFORE
   rpi5_link_task is created, so the UART driver it writes to does not exist
   yet. apply_side_effects() therefore called uart_write_bytes() on an
   uninstalled driver and the payload lock-out silently never happened — the
   exact opposite of what the header promised. The re-assert is now recorded
   here at init and replayed by obc_mode_deferred_apply(), which the Pi link
   task calls once its UART is actually up. */
static bool s_pending_lockout = false;

/* Autonomous safing thresholds, commandable via TC 0x32 (SET_BATT_THRESH).
   Defaults are per-cell 3.4 V and 3.2 V on a 4S pack. */
static uint16_t s_safe_mv     = 13600;
static uint16_t s_survival_mv = 12800;

const char *obc_mode_name(obc_mode_t m) {
    switch (m) {
        case OBC_MODE_NOMINAL:  return "NOMINAL";
        case OBC_MODE_SAFE:     return "SAFE";
        case OBC_MODE_SURVIVAL: return "SURVIVAL";
        default:                return "UNKNOWN";
    }
}

obc_mode_t obc_mode_get(void)        { return s_mode; }
uint8_t    obc_mode_status_bits(void){ return (uint8_t)((s_mode & 0x03) << 5); }

/* DEFECT 2 (fixed): SURVIVAL used to be byte-identical to SAFE apart from the
   enum value, so it saved no power at all. Each mode now carries a real
   telemetry-and-radio duty profile that the packetizer and radio read. */
uint16_t obc_mode_tm_period_ms(void) {
    switch (s_mode) {
        case OBC_MODE_SURVIVAL: return 30000;  /* beacon only, every 30 s */
        case OBC_MODE_SAFE:     return 5000;   /* reduced, still diagnosable */
        default:                return 1000;
    }
}

int8_t obc_mode_tx_power_dbm(void) {
    switch (s_mode) {
        case OBC_MODE_SURVIVAL: return 8;      /* cut PA draw            */
        case OBC_MODE_SAFE:     return 12;
        default:                return 14;
    }
}

bool obc_mode_payload_allowed(void) { return s_mode == OBC_MODE_NOMINAL; }

bool obc_mode_apid_enabled(uint16_t apid) {
    if (s_mode == OBC_MODE_NOMINAL) return true;
    if (s_mode == OBC_MODE_SAFE) {
        /* Keep health, attitude and the sun sensor; drop the bulky raw dump.
           Coarse sun data is small and is exactly what attitude recovery
           needs, so it deliberately survives safing. */
        return apid != APID_SENSOR_RAW;
    }
    /* SURVIVAL: EPS health only. */
    return apid == APID_EPS_HEALTH;
}

void obc_mode_set_batt_thresholds(uint16_t safe_mv, uint16_t survival_mv) {
    s_safe_mv = safe_mv;
    s_survival_mv = survival_mv;
    ESP_LOGI(TAG, "battery thresholds set: SAFE<%umV SURVIVAL<%umV", safe_mv, survival_mv);
}

static void persist(obc_mode_t m) {
    nvs_handle_t h;
    if (nvs_open(NVS_NS, NVS_READWRITE, &h) == ESP_OK) {
        nvs_set_u8(h, NVS_KEY, (uint8_t)m);
        nvs_commit(h);
        nvs_close(h);
    }
}

/* Safing the spacecraft safes the payload — it does not destroy it.
 *
 * This used to command a full Pi SHUTDOWN, which is a one-way door: the
 * payload halts, and nothing short of cycling its power rail brings it
 * back. The rail is switched by an EPS MOSFET that is not fitted yet, so
 * in practice a single safing event ended the mission until someone walked
 * over and replugged it. Worse, nothing ever sent EXIT_SAFE_MODE, and the
 * payload deliberately refuses to leave safe mode on its own authority —
 * so even with power the lock-out was permanent.
 *
 * The payload is now told to stop its instruments and enter its own safe
 * mode, which is recoverable, and NOMINAL releases it again. That makes
 * the OBC the authority over the payload's mode in both directions, which
 * is what the ICD says it is.
 *
 * If the EPS MOSFET is ever fitted, SURVIVAL is the mode where cutting the
 * payload rail outright becomes defensible — but do it with TC_PI_POWER,
 * so the OBC can also switch it back on. */
static void apply_side_effects(obc_mode_t m) {
    switch (m) {
    case OBC_MODE_SAFE:
    case OBC_MODE_SURVIVAL:
        rpi5_send_action("STOP_COMINT", NULL);
        rpi5_send_action("ENTER_SAFE_MODE", NULL);
        ESP_LOGW(TAG, "%s mode: payload instruments stopped, payload safed "
                 "(recoverable — NOMINAL will release it)", obc_mode_name(m));
        break;

    case OBC_MODE_NOMINAL:
        /* The payload cannot do this for itself by design. */
        rpi5_send_action("EXIT_SAFE_MODE", NULL);
        ESP_LOGI(TAG, "NOMINAL mode: payload released from safe mode");
        break;

    default:
        break;
    }
}

void obc_mode_set(obc_mode_t m) {
    if (m > OBC_MODE_SURVIVAL) {
        ESP_LOGW(TAG, "rejected invalid mode %d", m);
        pus_event(PUS_SEV_LOW, PUS_EVT_MODE_REJECTED, m, 0);
        return;
    }
    if (m == s_mode) { ESP_LOGI(TAG, "already in %s", obc_mode_name(m)); return; }
    ESP_LOGI(TAG, "MODE TRANSITION: %s -> %s", obc_mode_name(s_mode), obc_mode_name(m));
    pus_event(PUS_SEV_MEDIUM, PUS_EVT_MODE_CHANGE, (uint16_t)s_mode, (uint16_t)m);
    s_mode = m;
    apply_side_effects(m);
    persist(m);
}

/* DEFECT 3 (fixed): modes only ever changed on ground command, so a draining
   battery with no ground contact had nothing to stop it. Called once per
   second by the sensors task with the INA226 battery reading. Demotes only —
   climbing back out is a ground decision, never automatic, so a noisy rail
   cannot oscillate the spacecraft between modes. */
void obc_mode_check_battery(uint16_t batt_mv) {
    if (batt_mv == 0) return;              /* no INA226 fitted yet */

    if (batt_mv < s_survival_mv && s_mode != OBC_MODE_SURVIVAL) {
        ESP_LOGW(TAG, "battery %umV below %umV — autonomous SURVIVAL", batt_mv, s_survival_mv);
        pus_event(PUS_SEV_HIGH, PUS_EVT_BATT_CRITICAL, batt_mv, s_survival_mv);
        obc_mode_set(OBC_MODE_SURVIVAL);
    } else if (batt_mv < s_safe_mv && s_mode == OBC_MODE_NOMINAL) {
        ESP_LOGW(TAG, "battery %umV below %umV — autonomous SAFE", batt_mv, s_safe_mv);
        pus_event(PUS_SEV_HIGH, PUS_EVT_BATT_LOW, batt_mv, s_safe_mv);
        obc_mode_set(OBC_MODE_SAFE);
    }
}

void obc_mode_deferred_apply(void) {
    if (!s_pending_lockout) return;
    s_pending_lockout = false;
    ESP_LOGW(TAG, "asserting %s mode on the payload now its UART is up",
             obc_mode_name(s_mode));
    apply_side_effects(s_mode);
}

void obc_mode_init(void) {
    esp_err_t err = nvs_flash_init();
    if (err == ESP_ERR_NVS_NO_FREE_PAGES || err == ESP_ERR_NVS_NEW_VERSION_FOUND) {
        nvs_flash_erase();
        nvs_flash_init();
    }
    nvs_handle_t h;
    uint8_t v = OBC_MODE_NOMINAL;
    if (nvs_open(NVS_NS, NVS_READONLY, &h) == ESP_OK) {
        nvs_get_u8(h, NVS_KEY, &v);
        nvs_close(h);
    }
    s_mode = (v <= OBC_MODE_SURVIVAL) ? (obc_mode_t)v : OBC_MODE_NOMINAL;
    ESP_LOGI(TAG, "Booted in %s mode (persisted)", obc_mode_name(s_mode));

    /* Do NOT touch the Pi here — its UART driver is not installed until
       rpi5_link_task starts. Record it; the task replays it.
       This is queued for NOMINAL too, not just the safed modes: after an
       OBC reboot the payload may still be sitting in the safe mode a
       previous safing event put it in, and it will not leave on its own.
       Asserting the mode either way resynchronises the two. */
    s_pending_lockout = true;
    ESP_LOGI(TAG, "%s mode will be asserted on the payload once its link is up",
             obc_mode_name(s_mode));
}
