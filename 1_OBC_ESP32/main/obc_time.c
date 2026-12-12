#include "obc_time.h"
#include <sys/time.h>
#include <time.h>
#include "esp_attr.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "pus.h"

static const char *TAG = "OBC_TIME";

/* RTC slow memory, NOINIT section.

   RTC_NOINIT_ATTR, not RTC_DATA_ATTR: an uninitialised RTC_DATA_ATTR variable
   lands in .rtc.bss, which the bootloader zeroes on every reset including a
   software one — so the first version of this reported "cold boot" after every
   esp_restart and the whole point was lost. .rtc.noinit is left untouched by
   any reset and only holds garbage after a true power-on, which is exactly
   what the magic word is there to detect. */
#define TIME_MAGIC 0x54494D45u   /* 'TIME' */

static RTC_NOINIT_ATTR uint32_t s_magic;
static RTC_NOINIT_ATTR uint32_t s_boot_count;
static RTC_NOINIT_ATTR uint32_t s_last_known_utc;

static bool s_valid = false;
static int64_t s_boot_us = 0;

void obc_time_init(void)
{
    s_boot_us = esp_timer_get_time();

    if (s_magic == TIME_MAGIC) {
        s_boot_count++;
        /* The RTC kept counting through the reset, so the system clock is
           still correct — just confirm it looks sane rather than trusting it
           blindly. Anything before 2020 means the clock never really ran. */
        time_t now = time(NULL);
        if (now > 1577836800) {          /* 2020-01-01 */
            s_valid = true;
            ESP_LOGI(TAG, "RTC survived reset: UTC %lu, boot #%lu",
                     (unsigned long)now, (unsigned long)s_boot_count);
        } else if (s_last_known_utc > 1577836800) {
            /* Clock lost but we know roughly when we were last alive. Restore
               it and say so — a stale-but-close timestamp beats 1970, and the
               ground can see the caveat in the boot event. */
            struct timeval tv = { .tv_sec = (time_t)s_last_known_utc, .tv_usec = 0 };
            settimeofday(&tv, NULL);
            s_valid = true;
            ESP_LOGW(TAG, "RTC clock lost; restored last known UTC %lu (stale)",
                     (unsigned long)s_last_known_utc);
        } else {
            ESP_LOGW(TAG, "no valid time after reset — timestamps are uptime until TIME_SYNC");
        }
    } else {
        s_magic = TIME_MAGIC;
        s_boot_count = 1;
        s_last_known_utc = 0;
        s_valid = false;
        ESP_LOGI(TAG, "cold boot — no time reference until TIME_SYNC");
    }
}

void obc_time_set_utc(uint32_t utc_seconds)
{
    if (utc_seconds < 1577836800u) {
        ESP_LOGW(TAG, "TIME_SYNC rejected: %lu is before 2020", (unsigned long)utc_seconds);
        pus_event(PUS_SEV_LOW, PUS_EVT_TC_REJECTED, 0x07, PUS_FAIL_ILLEGAL_DATA);
        return;
    }
    uint32_t before = obc_time_now_s();
    struct timeval tv = { .tv_sec = (time_t)utc_seconds, .tv_usec = 0 };
    settimeofday(&tv, NULL);
    s_last_known_utc = utc_seconds;
    s_valid = true;

    int32_t delta = (int32_t)(utc_seconds - before);
    ESP_LOGI(TAG, "time set to UTC %lu (was %lu, jump %+ld s)",
             (unsigned long)utc_seconds, (unsigned long)before, (long)delta);
    pus_event(PUS_SEV_INFO, PUS_EVT_TIME_SET,
              (uint16_t)(utc_seconds >> 16), (uint16_t)(utc_seconds & 0xFFFF));
}

void obc_time_now(uint32_t *seconds, uint16_t *millis)
{
    struct timeval tv;
    gettimeofday(&tv, NULL);
    if (s_valid) {
        if (seconds) *seconds = (uint32_t)tv.tv_sec;
        if (millis)  *millis  = (uint16_t)(tv.tv_usec / 1000);
        /* Keep the RTC-backed copy fresh so a clock loss can be recovered
           to within a second or so instead of falling back to 1970. */
        s_last_known_utc = (uint32_t)tv.tv_sec;
    } else {
        /* Not synced: report monotonic uptime and let the ground see the
           time-invalid flag rather than shipping a fabricated UTC. */
        int64_t up_us = esp_timer_get_time() - s_boot_us;
        if (seconds) *seconds = (uint32_t)(up_us / 1000000);
        if (millis)  *millis  = (uint16_t)((up_us / 1000) % 1000);
    }
}

uint32_t obc_time_now_s(void)
{
    uint32_t s;
    obc_time_now(&s, NULL);
    return s;
}

bool     obc_time_is_valid(void)  { return s_valid; }
uint32_t obc_time_boot_count(void){ return s_boot_count; }

uint32_t obc_time_uptime_s(void)
{
    return (uint32_t)((esp_timer_get_time() - s_boot_us) / 1000000);
}
