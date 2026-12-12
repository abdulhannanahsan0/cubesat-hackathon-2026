#include "hk_sched.h"
#include "hk_param_db.h"
#include <stdarg.h>
#include <stdio.h>
#include <string.h>

/* ------------------------------------------------------------------ state */
typedef struct {
    bool     used, enabled;
    uint16_t rate_mhz;
    uint32_t period_ms;
    uint32_t next_due_ms;
    uint8_t  n;                       /* parameters in this group */
    uint8_t  pidx[HK_N_PARAMS];       /* indices into HK_PARAMS, in packet order */
    uint8_t  spp;                     /* samples per packet */
    uint8_t  ns;                      /* samples accumulated */
    uint32_t t_acq[HK_MAX_SPP];
    uint8_t  vals[HK_MAX_DATA];       /* sample values, packed */
    uint16_t vals_len;
    bool     unavailable;             /* a source failed during this packet */
} group_t;

typedef struct { uint8_t len; bool critical; uint8_t data[HK_MAX_PKT]; } outpkt_t;

static hk_port_t  P;
static group_t    G[HK_MAX_SIDS + 1];          /* index = SID, [0] unused */
static int8_t     param_sid[HK_N_PARAMS];      /* 0 = deactivated */
static outpkt_t   ring[HK_OUT_RING];
static uint8_t    ring_head, ring_count;
static uint16_t   seq_count;
static uint16_t   cfg_ver = 1;
static bool       downstream = true;
static hk_stats_t S;

static void logf_(const char *fmt, ...) __attribute__((format(printf, 1, 2)));
static void logf_(const char *fmt, ...) {
    if (!P.log_text) return;
    char b[160];
    va_list ap;
    va_start(ap, fmt);
    vsnprintf(b, sizeof(b), fmt, ap);
    va_end(ap);
    P.log_text(b);
}

/* ------------------------------------------------------------- helpers */
static int pidx_of(uint16_t pid) {
    for (int i = 0; i < HK_N_PARAMS; i++)
        if (HK_PARAMS[i].id == pid) return i;
    return -1;
}

static bool rate_supported(uint16_t r) {
    for (int i = 0; i < HK_N_ALLOWED_RATES; i++)
        if (HK_ALLOWED_RATES[i] == r) return true;
    return false;
}

static uint16_t crc16(const uint8_t *d, size_t n) {
    uint16_t c = 0xFFFF;
    while (n--) {
        c ^= (uint16_t)(*d++) << 8;
        for (int i = 0; i < 8; i++) c = (c & 0x8000) ? (uint16_t)((c << 1) ^ 0x1021) : (uint16_t)(c << 1);
    }
    return c;
}

static uint16_t sample_bytes(const uint8_t *pidx, uint8_t n) {
    uint16_t s = 2;                                     /* age_ms */
    for (int i = 0; i < n; i++) s += HK_PARAMS[pidx[i]].size;
    return s;
}

static uint16_t header_bytes(uint8_t n) { return 8 + 2 * n; }

/* Samples per packet: ~1 packet per second for fast groups, but never more
   than fits in one frame. Returns 0 if not even one sample fits. */
static uint8_t compute_spp(uint16_t rate_mhz, const uint8_t *pidx, uint8_t n) {
    uint8_t spp = rate_mhz >= 1000 ? (uint8_t)(rate_mhz / 1000) : 1;
    if (spp > HK_MAX_SPP) spp = HK_MAX_SPP;
    while (spp > 0 && header_bytes(n) + spp * sample_bytes(pidx, n) > HK_MAX_DATA) spp--;
    return spp;
}

static bool group_critical(const group_t *g) {
    for (int i = 0; i < g->n; i++)
        if (HK_PARAMS[g->pidx[i]].critical) return true;
    return false;
}

static void put16(uint8_t *b, uint16_t v) { b[0] = v >> 8; b[1] = v & 0xFF; }

/* ------------------------------------------------------- packet output */
static size_t build_tm(uint8_t subtype, const uint8_t *ud, uint16_t ud_len, uint8_t *out) {
    uint32_t ts = 0; uint16_t tms = 0;
    if (P.utc) P.utc(&ts, &tms);
    uint16_t dlen = (uint16_t)(11 + ud_len + 2 - 1);
    out[0] = 0x08 | ((HK_APID >> 8) & 0x07);            /* TM, sec hdr */
    out[1] = HK_APID & 0xFF;
    out[2] = 0xC0 | ((seq_count >> 8) & 0x3F);
    out[3] = seq_count & 0xFF;
    seq_count = (seq_count + 1) & 0x3FFF;
    put16(out + 4, dlen);
    out[6] = 0x20; out[7] = 3; out[8] = subtype;          /* PUS-C TM, service 3 */
    put16(out + 9, seq_count);
    out[11] = ts >> 24; out[12] = ts >> 16; out[13] = ts >> 8; out[14] = ts;
    put16(out + 15, tms);
    memcpy(out + 17, ud, ud_len);
    size_t n = 17 + ud_len;
    put16(out + n, crc16(out, n));
    return n + 2;
}

/* Ring: drop the oldest NON-critical packet first so safety-critical HK
   survives the longest outage the ring can cover. */
static void ring_push(const uint8_t *pkt, size_t len, bool critical) {
    if (ring_count == HK_OUT_RING) {
        int victim = -1;
        for (int k = 0; k < ring_count; k++) {
            int i = (ring_head + k) % HK_OUT_RING;
            if (!ring[i].critical) { victim = k; break; }
        }
        if (victim < 0) { victim = 0; S.dropped_critical++; }
        else S.dropped_normal++;
        for (int k = victim; k > 0; k--)                  /* close the gap */
            ring[(ring_head + k) % HK_OUT_RING] = ring[(ring_head + k - 1) % HK_OUT_RING];
        ring_head = (ring_head + 1) % HK_OUT_RING;
        ring_count--;
    }
    outpkt_t *o = &ring[(ring_head + ring_count) % HK_OUT_RING];
    memcpy(o->data, pkt, len);
    o->len = (uint8_t)len;
    o->critical = critical;
    /* mark as replayed (flags byte of a 3,25 report) and re-seal the CRC */
    if (o->data[8] == 25) {
        o->data[17 + 5] |= 0x02;
        put16(o->data + len - 2, crc16(o->data, len - 2));
    }
    ring_count++;
    S.packets_buffered++;
}

static void output(const uint8_t *pkt, size_t len, bool critical) {
    if (ring_count == 0 && downstream && P.send(pkt, len)) {
        S.packets_sent++;
        return;
    }
    if (ring_count == 0) logf_("downstream unavailable: buffering HK");
    ring_push(pkt, len, critical);
}

static void flush_ring(void) {
    while (ring_count && downstream) {
        outpkt_t *o = &ring[ring_head];
        if (!P.send(o->data, o->len)) return;
        ring_head = (ring_head + 1) % HK_OUT_RING;
        ring_count--;
        S.packets_sent++;
        S.packets_replayed++;
        if (ring_count == 0) logf_("HK buffer drained (%lu replayed in total)", (unsigned long)S.packets_replayed);
    }
}

static void emit_group(uint8_t sid, group_t *g, uint8_t extra_flags) {
    if (g->ns == 0) return;
    uint8_t ud[HK_MAX_DATA];
    uint32_t now = P.now_ms();
    bool crit = group_critical(g);
    ud[0] = sid;
    put16(ud + 1, cfg_ver);
    put16(ud + 3, g->rate_mhz);
    ud[5] = (crit ? 0x01 : 0) | (g->unavailable ? 0x08 : 0) | extra_flags;
    ud[6] = g->n;
    ud[7] = g->ns;
    uint16_t p = 8;
    for (int i = 0; i < g->n; i++, p += 2) put16(ud + p, HK_PARAMS[g->pidx[i]].id);
    uint16_t sb = sample_bytes(g->pidx, g->n) - 2;
    for (int s = 0; s < g->ns; s++) {
        uint32_t age = now - g->t_acq[s];
        put16(ud + p, age > 0xFFFF ? 0xFFFF : (uint16_t)age);
        p += 2;
        memcpy(ud + p, g->vals + s * sb, sb);
        p += sb;
    }
    uint8_t pkt[HK_MAX_PKT];
    size_t len = build_tm(25, ud, p, pkt);
    output(pkt, len, crit);
    g->ns = 0;
    g->vals_len = 0;
    g->unavailable = false;
}

static void emit_structure(uint8_t sid) {
    group_t *g = &G[sid];
    uint8_t ud[HK_MAX_DATA];
    ud[0] = sid; ud[1] = g->enabled; put16(ud + 2, g->rate_mhz); put16(ud + 4, cfg_ver);
    ud[6] = g->spp; ud[7] = g->n;
    uint16_t p = 8;
    for (int i = 0; i < g->n && p + 2 <= HK_MAX_DATA; i++, p += 2) put16(ud + p, HK_PARAMS[g->pidx[i]].id);
    uint8_t pkt[HK_MAX_PKT];
    size_t len = build_tm(10, ud, p, pkt);
    output(pkt, len, group_critical(g));
}

/* ----------------------------------------------------------- acquisition */
static void acquire_into(uint8_t sid, group_t *g, uint32_t t) {
    uint16_t sb = sample_bytes(g->pidx, g->n) - 2;
    uint8_t *v = g->vals + g->ns * sb;
    for (int i = 0; i < g->n; i++) {
        const hk_param_def_t *d = &HK_PARAMS[g->pidx[i]];
        int32_t x = 0;
        if (!P.acquire(d->id, &x)) { S.acquire_failures++; g->unavailable = true; }
        if (P.log_acq) P.log_acq(sid, d->id, t, x);
        uint32_t u = (uint32_t)x;
        for (int b = d->size - 1; b >= 0; b--) { v[b] = u & 0xFF; u >>= 8; }
        v += d->size;
    }
    g->t_acq[g->ns++] = t;
    g->vals_len += sb;
    S.acquisitions++;
}

void hk_tick(void) {
    uint32_t now = P.now_ms();
    flush_ring();
    for (uint8_t sid = 1; sid <= HK_MAX_SIDS; sid++) {
        group_t *g = &G[sid];
        if (!g->used || !g->enabled || g->n == 0) continue;
        if ((int32_t)(now - g->next_due_ms) < 0) continue;
        uint32_t late = now - g->next_due_ms;
        if (late >= g->period_ms) {                       /* missed slots: do not burst */
            S.overruns += late / g->period_ms;
            g->next_due_ms += (late / g->period_ms) * g->period_ms;
        }
        g->next_due_ms += g->period_ms;                   /* absolute schedule: no drift */
        acquire_into(sid, g, now);
        if (g->ns >= g->spp) emit_group(sid, g, 0);
    }
}

/* ---------------------------------------------------------- configuration */
static void group_rebuild(uint8_t sid) {
    group_t *g = &G[sid];
    g->n = 0;
    for (int i = 0; i < HK_N_PARAMS; i++)
        if (param_sid[i] == sid) g->pidx[g->n++] = (uint8_t)i;
    g->spp = compute_spp(g->rate_mhz, g->pidx, g->n);
    g->ns = 0;
    g->vals_len = 0;
}

static void group_set_rate(uint8_t sid, uint16_t rate) {
    group_t *g = &G[sid];
    g->rate_mhz = rate;
    g->period_ms = 1000000UL / rate;
    g->next_due_ms = P.now_ms();
}

static void load_defaults(void) {
    memset(G, 0, sizeof(G));
    for (int i = 0; i < HK_N_DEFAULT_GROUPS; i++) {
        const hk_group_def_t *d = &HK_DEFAULT_GROUPS[i];
        G[d->sid].used = true;
        G[d->sid].enabled = d->enabled;
        group_set_rate(d->sid, d->rate_mhz);
    }
    for (int i = 0; i < HK_N_PARAMS; i++) param_sid[i] = (int8_t)HK_PARAMS[i].default_sid;
    for (uint8_t sid = 1; sid <= HK_MAX_SIDS; sid++)
        if (G[sid].used) group_rebuild(sid);
}

void hk_init(const hk_port_t *port) {
    P = *port;
    memset(&S, 0, sizeof(S));
    ring_head = ring_count = 0;
    downstream = true;
    cfg_ver = 1;
    load_defaults();
    logf_("HK scheduler up: %d parameters, %d groups, db v%d", HK_N_PARAMS, HK_N_DEFAULT_GROUPS, HK_DB_VERSION);
}

void hk_set_downstream(bool available) {
    if (available != downstream)
        logf_("downstream %s", available ? "AVAILABLE" : "UNAVAILABLE");
    downstream = available;
}

void hk_get_stats(hk_stats_t *out) {
    S.config_version = cfg_ver;
    S.buffer_depth = ring_count;
    S.downstream_available = downstream;
    *out = S;
}

int hk_group_of(uint16_t pid) {
    int i = pidx_of(pid);
    return i < 0 ? -1 : param_sid[i];
}

uint16_t hk_group_rate(uint8_t sid) {
    return (sid >= 1 && sid <= HK_MAX_SIDS && G[sid].used) ? G[sid].rate_mhz : 0;
}

/* Validate a rate for every parameter in a set. */
static uint8_t check_rate(const uint8_t *set, int n, uint16_t rate) {
    if (!rate_supported(rate)) return HK_ERR_RATE;
    for (int k = 0; k < n; k++) {
        const hk_param_def_t *d = &HK_PARAMS[set[k]];
        if (rate > d->max_rate_mhz) return HK_ERR_RATE_MAX;
        if (d->critical && rate < d->min_rate_mhz) return HK_ERR_CRITICAL;
    }
    return 0;
}

/* Move `set` into a group of `rate` (or deactivate it). Validates the whole
   outcome on a scratch copy first, so a rejected command changes nothing. */
static uint8_t apply_subset(const uint8_t *set, int n, uint16_t rate, bool activate) {
    if (!activate) {
        for (int k = 0; k < n; k++)
            if (HK_PARAMS[set[k]].critical) return HK_ERR_CRITICAL;
    } else {
        uint8_t e = check_rate(set, n, rate);
        if (e) return e;
    }

    int8_t trial[HK_N_PARAMS];
    memcpy(trial, param_sid, sizeof(trial));
    for (int k = 0; k < n; k++) trial[set[k]] = 0;

    uint8_t target = 0;
    if (activate) {
        /* 1) an existing group already at this rate that can take them */
        for (uint8_t sid = 1; sid <= HK_MAX_SIDS && !target; sid++) {
            if (!G[sid].used || G[sid].rate_mhz != rate || !G[sid].enabled) continue;
            uint8_t idx[HK_N_PARAMS]; uint8_t m = 0;
            for (int i = 0; i < HK_N_PARAMS; i++)
                if (trial[i] == sid || memchr(set, i, n)) idx[m++] = (uint8_t)i;
            if (compute_spp(rate, idx, m) > 0) target = sid;
        }
        /* 2) otherwise a free SID */
        bool fresh = false;
        if (!target) {
            for (uint8_t sid = HK_N_DEFAULT_GROUPS + 1; sid <= HK_MAX_SIDS && !target; sid++) {
                bool empty = !G[sid].used;
                if (G[sid].used) {                      /* dynamic group emptied by this move? */
                    empty = true;
                    for (int i = 0; i < HK_N_PARAMS; i++) if (trial[i] == sid) empty = false;
                }
                if (empty) { target = sid; fresh = true; }
            }
            if (!target) return HK_ERR_NO_SID;
            if (compute_spp(rate, set, (uint8_t)n) == 0) return HK_ERR_TOO_LARGE;
        }
        for (int k = 0; k < n; k++) trial[set[k]] = (int8_t)target;

        /* commit */
        for (uint8_t sid = 1; sid <= HK_MAX_SIDS; sid++)
            if (G[sid].used && G[sid].ns) emit_group(sid, &G[sid], 0);     /* no partial loss */
        memcpy(param_sid, trial, sizeof(trial));
        if (fresh) {
            G[target].used = true;
            G[target].enabled = true;
            group_set_rate(target, rate);
        }
    } else {
        for (uint8_t sid = 1; sid <= HK_MAX_SIDS; sid++)
            if (G[sid].used && G[sid].ns) emit_group(sid, &G[sid], 0);
        memcpy(param_sid, trial, sizeof(trial));
    }

    /* rebuild every group; release dynamic groups that are now empty */
    for (uint8_t sid = 1; sid <= HK_MAX_SIDS; sid++) {
        if (!G[sid].used) continue;
        group_rebuild(sid);
        if (G[sid].n == 0 && sid > HK_N_DEFAULT_GROUPS) {
            G[sid].used = false;
            logf_("SID %u released (empty)", sid);
        }
    }
    if (activate) logf_("%d parameter(s) -> SID %u @ %u mHz", n, target, rate);
    else logf_("%d parameter(s) deactivated", n);
    return 0;
}

static void config_changed(void) {
    cfg_ver++;
    for (uint8_t sid = 1; sid <= HK_MAX_SIDS; sid++)
        if (G[sid].used) emit_structure(sid);
}

static const char *ERRNAME(uint8_t e) {
    switch (e) {
    case HK_ERR_LENGTH: return "bad length";
    case HK_ERR_SUBTYPE: return "unsupported subtype";
    case HK_ERR_SID: return "unknown SID";
    case HK_ERR_PARAM: return "unknown parameter";
    case HK_ERR_RATE: return "unsupported rate";
    case HK_ERR_RATE_MAX: return "rate above parameter limit";
    case HK_ERR_CRITICAL: return "would degrade safety-critical HK";
    case HK_ERR_NO_SID: return "no free SID";
    case HK_ERR_TOO_LARGE: return "group does not fit a packet";
    case HK_ERR_CONFLICT: return "conflicting request";
    default: return "error";
    }
}

static bool sid_ok(uint8_t sid) { return sid >= 1 && sid <= HK_MAX_SIDS && G[sid].used; }

void hk_handle_tc(uint8_t st, const uint8_t *d, uint16_t len) {
    uint8_t err = 0;
    bool changed = false;

    switch (st) {
    case 5: case 6:
        if (len < 1) { err = HK_ERR_LENGTH; break; }
        if (!sid_ok(d[0])) { err = HK_ERR_SID; break; }
        if (st == 6 && group_critical(&G[d[0]])) { err = HK_ERR_CRITICAL; break; }
        if (st == 6 && G[d[0]].ns) emit_group(d[0], &G[d[0]], 0);
        G[d[0]].enabled = (st == 5);
        if (st == 5) G[d[0]].next_due_ms = P.now_ms();
        changed = true;
        break;

    case 9:
        if (len < 1) { err = HK_ERR_LENGTH; break; }
        if (d[0] == 0xFF) { for (uint8_t s = 1; s <= HK_MAX_SIDS; s++) if (G[s].used) emit_structure(s); }
        else if (sid_ok(d[0])) emit_structure(d[0]);
        else err = HK_ERR_SID;
        break;

    case 27:
        if (len < 1) { err = HK_ERR_LENGTH; break; }
        if (!sid_ok(d[0]) || G[d[0]].n == 0) { err = HK_ERR_SID; break; }
        {
            group_t tmp = G[d[0]];
            tmp.ns = 0; tmp.vals_len = 0;
            acquire_into(d[0], &tmp, P.now_ms());
            emit_group(d[0], &tmp, 0x04);
        }
        break;

    case 31: {
        if (len < 3) { err = HK_ERR_LENGTH; break; }
        uint8_t sid = d[0];
        uint16_t rate = (uint16_t)(d[1] << 8 | d[2]);
        if (!sid_ok(sid)) { err = HK_ERR_SID; break; }
        group_t *g = &G[sid];
        if ((err = check_rate(g->pidx, g->n, rate))) break;
        if (compute_spp(rate, g->pidx, g->n) == 0 && g->n) { err = HK_ERR_TOO_LARGE; break; }
        if (g->ns) emit_group(sid, g, 0);
        group_set_rate(sid, rate);
        group_rebuild(sid);
        logf_("SID %u rate -> %u mHz", sid, rate);
        changed = true;
        break;
    }

    case 128: {
        if (len < 5) { err = HK_ERR_LENGTH; break; }
        uint8_t sel = d[0];
        uint16_t rate = (uint16_t)(d[1] << 8 | d[2]);
        bool activate = d[3] != 0;
        uint8_t set[HK_N_PARAMS]; int n = 0;
        if (sel == 0) {
            uint8_t cnt = d[4];
            if (cnt == 0 || len < 5 + 2 * cnt) { err = HK_ERR_LENGTH; break; }
            for (int k = 0; k < cnt && !err; k++) {
                int i = pidx_of((uint16_t)(d[5 + 2 * k] << 8 | d[6 + 2 * k]));
                if (i < 0) err = HK_ERR_PARAM;
                else if (memchr(set, i, n)) err = HK_ERR_CONFLICT;
                else set[n++] = (uint8_t)i;
            }
        } else if (sel == 1) {
            for (int i = 0; i < HK_N_PARAMS; i++)
                if ((HK_PARAMS[i].id >> 8) == d[4]) set[n++] = (uint8_t)i;
            if (!n) err = HK_ERR_PARAM;
        } else if (sel == 2) {
            if (!sid_ok(d[4])) { err = HK_ERR_SID; break; }
            for (int i = 0; i < HK_N_PARAMS; i++) if (param_sid[i] == d[4]) set[n++] = (uint8_t)i;
            if (!n) err = HK_ERR_PARAM;
        } else {
            err = HK_ERR_CONFLICT;
        }
        if (!err) err = apply_subset(set, n, rate, activate);
        changed = !err;
        break;
    }

    case 140:
        if (len < 1) { err = HK_ERR_LENGTH; break; }
        hk_set_downstream(d[0] != 0);
        break;

    case 141:
        for (uint8_t sid = 1; sid <= HK_MAX_SIDS; sid++) if (G[sid].used && G[sid].ns) emit_group(sid, &G[sid], 0);
        load_defaults();
        logf_("configuration restored to defaults");
        changed = true;
        break;

    default:
        err = HK_ERR_SUBTYPE;
    }

    if (err) logf_("TC(3,%u) REJECTED: %s (code 0x%02X)", st, ERRNAME(err), err);
    else logf_("TC(3,%u) executed", st);
    if (P.verify) P.verify(err == 0, st, err);
    if (changed) config_changed();
}
