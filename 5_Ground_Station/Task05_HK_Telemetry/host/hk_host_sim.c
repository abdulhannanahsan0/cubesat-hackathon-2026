/*
 * hk_host_sim.c — runs the flight HK scheduler (OBC_Firmware/main/hk/hk_sched.c,
 * compiled unchanged) against five simulated subsystems on a simulated clock,
 * and drives it with a scripted list of ground telecommands.
 *
 *   make && ./hk_host_sim scenario.txt out/
 *
 * Writes to out/:
 *   packets.log       one line per TM packet handed downstream: "<t_ms> <hex>"
 *   acquisitions.csv  every individual parameter acquisition (t_ms,sid,pid,value)
 *   tc_log.txt        each telecommand with its PUS S1 verdict and the log text
 *
 * The scheduler tick is jittered (20 ms nominal, 0-7 ms extra) like a real
 * RTOS task, so measured acquisition rates are genuinely measured.
 */
#include <errno.h>
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/stat.h>
#include "hk_sched.h"
#include "hk_param_db.h"

static uint32_t t_now;                 /* simulated ms since start */
static FILE *f_pkt, *f_acq, *f_tc;
static int payload_powered = 1;        /* scenario can power the payload off */
static int link_busy_ms = 0;           /* simulated transient TX back-pressure */
static unsigned tc_count;

static uint32_t now_ms(void) { return t_now; }
static void utc(uint32_t *s, uint16_t *ms) { *s = 1791460800u + t_now / 1000; *ms = t_now % 1000; }

/* ---------------------------------------------------- simulated subsystems */
static bool acquire(uint16_t pid, int32_t *v) {
    double t = t_now / 1000.0;
    switch (pid) {
    /* EPS */
    case 0x0101: *v = (int32_t)(14800 + 300 * sin(t / 30)); return true;          /* mV */
    case 0x0102: *v = (int32_t)(400 * sin(t / 20) - 150); return true;            /* mA */
    case 0x0103: *v = (int32_t)(2150 + 120 * sin(t / 60)); return true;           /* cdegC */
    case 0x0104: *v = (int32_t)(900 + 600 * sin(t / 45)); return true;
    case 0x0105: *v = 3300 + (int32_t)(10 * sin(t)); return true;
    case 0x0106: *v = 0x1F; return true;
    /* ADCS: slow tumble about z */
    case 0x0201: *v = (int32_t)(16384 * cos(t * 0.05)); return true;
    case 0x0202: *v = 0; return true;
    case 0x0203: *v = 0; return true;
    case 0x0204: *v = (int32_t)(16384 * sin(t * 0.05)); return true;
    case 0x0205: *v = (int32_t)(16 * 0.5 * sin(t)); return true;
    case 0x0206: *v = (int32_t)(16 * 0.3 * cos(t)); return true;
    case 0x0207: *v = (int32_t)(16 * 5.73); return true;                          /* 0.1 rad/s */
    case 0x0208: *v = 2; return true;
    /* OBC */
    case 0x0301: *v = (int32_t)(3800 + 50 * sin(t / 10)); return true;
    case 0x0302: *v = (int32_t)(t_now / 1000); return true;
    case 0x0303: *v = 210000 - (int32_t)(t_now / 1000) * 3; return true;
    case 0x0304: *v = (int32_t)tc_count; return true;
    case 0x0305: *v = 7; return true;
    /* COMM */
    case 0x0401: *v = -60 + (int32_t)(5 * sin(t / 7)); return true;
    case 0x0402: *v = (int32_t)(t_now / 200); return true;
    case 0x0403: *v = (int32_t)tc_count; return true;
    case 0x0404: *v = 1; return true;
    /* PAYLOAD — unavailable while powered off */
    case 0x0501: *v = payload_powered ? 1 : 0; return payload_powered;
    case 0x0502: *v = payload_powered ? 5500 + (int32_t)(300 * sin(t / 15)) : 0; return payload_powered;
    case 0x0503: *v = payload_powered ? 38 : 0; return payload_powered;
    case 0x0504: *v = payload_powered ? 20 + (int32_t)(10 * sin(t / 3)) : 0; return payload_powered;
    }
    *v = 0;
    return false;
}

static bool send_pkt(const uint8_t *p, size_t n) {
    if (link_busy_ms > 0) return false;
    fprintf(f_pkt, "%u ", t_now);
    for (size_t i = 0; i < n; i++) fprintf(f_pkt, "%02X", p[i]);
    fputc('\n', f_pkt);
    return true;
}

static void verify(bool ok, uint8_t st, uint8_t code) {
    fprintf(f_tc, "%9.3f  S1 %s  TC(3,%u)%s\n", t_now / 1000.0, ok ? "EXEC_OK  " : "EXEC_FAIL",
            st, ok ? "" : "");
    if (!ok) fprintf(f_tc, "           failure code 0x%02X\n", code);
}

static void log_acq(uint8_t sid, uint16_t pid, uint32_t t, int32_t v) {
    fprintf(f_acq, "%u,%u,0x%04X,%d\n", t, sid, pid, v);
}

static void log_text(const char *m) { fprintf(f_tc, "%9.3f  %s\n", t_now / 1000.0, m); }

/* ------------------------------------------------------------- scenario */
typedef struct { double t; int kind; uint8_t st; uint8_t data[64]; int len; char note[120]; } step_t;
enum { K_TC, K_PAYLOAD_POWER, K_LINK_BUSY };

static int load_scenario(const char *path, step_t *steps, int max) {
    FILE *f = fopen(path, "r");
    if (!f) { perror(path); exit(1); }
    char line[512];
    int n = 0;
    while (fgets(line, sizeof line, f) && n < max) {
        char *hash = strchr(line, '#');
        char note[120] = "";
        if (hash) { snprintf(note, sizeof note, "%s", hash + 1); note[strcspn(note, "\n")] = 0; *hash = 0; }
        char what[32], arg[256] = "";
        double t;
        int used = 0;
        if (sscanf(line, "%lf %31s %n", &t, what, &used) < 2) continue;
        for (char *c = line + used, *o = arg; *c && o < arg + sizeof arg - 1; c++)   /* hex may contain spaces */
            if (*c != ' ' && *c != '\t' && *c != '\n' && *c != '\r') { *o++ = *c; *o = 0; }
        step_t *s = &steps[n];
        memset(s, 0, sizeof *s);
        s->t = t;
        snprintf(s->note, sizeof s->note, "%s", note);
        if (!strcmp(what, "PAYLOAD_POWER")) { s->kind = K_PAYLOAD_POWER; s->len = atoi(arg); }
        else if (!strcmp(what, "LINK_BUSY_MS")) { s->kind = K_LINK_BUSY; s->len = atoi(arg); }
        else {
            s->kind = K_TC;
            s->st = (uint8_t)atoi(what);
            for (int i = 0; arg[2 * i] && arg[2 * i + 1] && i < 64; i++) {
                unsigned b; sscanf(arg + 2 * i, "%2x", &b); s->data[s->len++] = (uint8_t)b;
            }
        }
        n++;
    }
    fclose(f);
    return n;
}

int main(int argc, char **argv) {
    if (argc < 3) { fprintf(stderr, "usage: %s scenario.txt outdir [duration_s]\n", argv[0]); return 2; }
    mkdir(argv[2], 0755);
    char p[512];
    snprintf(p, sizeof p, "%s/packets.log", argv[2]);      f_pkt = fopen(p, "w");
    snprintf(p, sizeof p, "%s/acquisitions.csv", argv[2]); f_acq = fopen(p, "w");
    snprintf(p, sizeof p, "%s/tc_log.txt", argv[2]);       f_tc = fopen(p, "w");
    if (!f_pkt || !f_acq || !f_tc) { perror("open outputs"); return 1; }
    fprintf(f_acq, "t_ms,sid,pid,value\n");

    static step_t steps[256];
    int ns = load_scenario(argv[1], steps, 256), next = 0;
    double dur = argc > 3 ? atof(argv[3]) : 0;
    if (dur <= 0) dur = (ns ? steps[ns - 1].t : 0) + 30;

    hk_port_t port = { now_ms, utc, acquire, send_pkt, verify, log_acq, log_text };
    hk_init(&port);

    srand(42);
    while (t_now < dur * 1000) {
        while (next < ns && steps[next].t * 1000 <= t_now) {
            step_t *s = &steps[next++];
            fprintf(f_tc, "\n%9.3f  >>> %s\n", t_now / 1000.0, s->note[0] ? s->note : "(step)");
            if (s->kind == K_TC) {
                tc_count++;
                fprintf(f_tc, "%9.3f  TC(3,%u) data=", t_now / 1000.0, s->st);
                for (int i = 0; i < s->len; i++) fprintf(f_tc, "%02X", s->data[i]);
                fputc('\n', f_tc);
                hk_handle_tc(s->st, s->data, (uint16_t)s->len);
            } else if (s->kind == K_PAYLOAD_POWER) {
                payload_powered = s->len;
                fprintf(f_tc, "%9.3f  payload power %s\n", t_now / 1000.0, s->len ? "ON" : "OFF");
            } else {
                link_busy_ms = s->len;
                fprintf(f_tc, "%9.3f  transmitter back-pressure for %d ms\n", t_now / 1000.0, s->len);
            }
        }
        hk_tick();
        int step = 20 + rand() % 8;                       /* jittered RTOS tick */
        t_now += step;
        if (link_busy_ms > 0) link_busy_ms -= step;
    }

    hk_stats_t st;
    hk_get_stats(&st);
    fprintf(f_tc, "\n=== final statistics ===\nconfig_version %u\npackets sent %u (replayed %u, buffered %u)\n"
            "dropped normal %u critical %u\nacquisitions %u, overruns %u, acquisition failures %u\n"
            "buffer depth at end %u\n",
            st.config_version, st.packets_sent, st.packets_replayed, st.packets_buffered,
            st.dropped_normal, st.dropped_critical, st.acquisitions, st.overruns,
            st.acquire_failures, st.buffer_depth);
    printf("simulated %.0f s: %u packets, %u acquisitions, config v%u, %u TCs -> %s/\n",
           dur, st.packets_sent, st.acquisitions, st.config_version, tc_count, argv[2]);
    fclose(f_pkt); fclose(f_acq); fclose(f_tc);
    return 0;
}
