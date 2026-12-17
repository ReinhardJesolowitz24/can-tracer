// can_cfg.c - Konfiguration von der SD-Karte (11.12.2026). Format: KONFIGURATION.md.
//
// Grundsaetze:
//  - nur beim Start gelesen (app_main, vor allen Tasks) -> danach unveraenderlich, ohne Sperre lesbar
//  - Fehler in [profile]/[bus]   -> Profil faellt auf Classic 500k / SP 75 % zurueck (listen-only: sendet nie,
//                                   eine falsche Bitrate stoert den Bus also nicht)
//  - Fehler in [event]/[active]  -> nur EVT bzw. Aktiv-Modus gesperrt
//  - Hinweise/Fehler nennen Datei, Zeile, Schluessel - nie Werte oder DBC-Inhalte (Projektdaten)
#include "can_cfg.h"
#include "can_errlog.h"
#include "bsp/esp-bsp.h"
#include "esp_log.h"
#include "esp_heap_caps.h"
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <strings.h>
#include <ctype.h>
#include <stdarg.h>
#include <inttypes.h>

#define TAG "cancfg"
#define CFG_FILE_MAX   (16 * 1024)
#define MCP_SYSCLK_HZ  40000000u

static can_cfg_general_t s_gen;
static can_cfg_profile_t s_prof[CFG_N_PROFILES];

const can_cfg_general_t *can_cfg_general(void) { return &s_gen; }
const can_cfg_profile_t *can_cfg_profile(int p)
{
    return &s_prof[(p >= 0 && p < CFG_N_PROFILES) ? p : 0];
}

static void msg(const char *fmt, ...)
{
    char b[96];
    va_list ap; va_start(ap, fmt); vsnprintf(b, sizeof(b), fmt, ap); va_end(ap);
    ESP_LOGW(TAG, "%s", b);
    if (s_gen.n_msgs < CFG_MSG_MAX) strlcpy(s_gen.msgs[s_gen.n_msgs], b, sizeof(s_gen.msgs[0]));
    s_gen.n_msgs++;
}

// ---------------------------------------------------------------------------------------------
// INI-Lesen
// ---------------------------------------------------------------------------------------------
typedef void (*ini_cb_t)(void *ctx, const char *file, int line, const char *sec, const char *key, const char *val);

static char *trim(char *s)
{
    while (*s == ' ' || *s == '\t') s++;
    char *e = s + strlen(s);
    while (e > s && (e[-1] == ' ' || e[-1] == '\t' || e[-1] == '\r')) *--e = '\0';
    return s;
}

// false = Datei fehlt
static bool ini_read(const char *file, ini_cb_t cb, void *ctx)
{
    char path[48];
    snprintf(path, sizeof(path), "%s/%s", BSP_SD_MOUNT_POINT, file);
    FILE *f = fopen(path, "rb");
    if (!f) return false;
    char *buf = heap_caps_malloc(CFG_FILE_MAX + 1, MALLOC_CAP_SPIRAM);
    if (!buf) { fclose(f); msg("%s: out of memory", file); return true; }
    size_t n = fread(buf, 1, CFG_FILE_MAX + 1, f);
    fclose(f);
    if (n > CFG_FILE_MAX) { msg("%s: larger than 16 KB - ignored", file); heap_caps_free(buf); return true; }
    buf[n] = '\0';
    char sec[24] = "";
    int line = 0;
    char *p = buf;
    if ((uint8_t)p[0] == 0xEF && (uint8_t)p[1] == 0xBB && (uint8_t)p[2] == 0xBF) p += 3;   // UTF-8-BOM
    while (p && *p) {
        char *nl = strchr(p, '\n');
        if (nl) *nl = '\0';
        line++;
        char *s = trim(p);
        p = nl ? nl + 1 : NULL;
        if (!*s || *s == ';' || *s == '#') continue;
        if (*s == '[') {
            char *e = strchr(s, ']');
            if (!e) { msg("%s L%d: section without ]", file, line); sec[0] = '\0'; continue; }
            *e = '\0';
            strlcpy(sec, trim(s + 1), sizeof(sec));
            for (char *c = sec; *c; c++) *c = (char)tolower((unsigned char)*c);
            cb(ctx, file, line, sec, NULL, NULL);            // Abschnitt angekuendigt (Pruefung unbekannt)
            continue;
        }
        char *eq = strchr(s, '=');
        if (!eq) { msg("%s L%d: line without =", file, line); continue; }
        *eq = '\0';
        char *key = trim(s), *val = trim(eq + 1);
        if (*val == '"') {                                    // "..." woertlich (z.B. Passwort mit ; oder #)
            char *e = strchr(val + 1, '"');
            if (!e) { msg("%s L%d: closing \" missing", file, line); continue; }
            *e = '\0'; val++;
        } else {                                              // Kommentar: ; oder # nach Leerzeichen
            for (char *c = val; *c; c++)
                if ((*c == ';' || *c == '#') && (c == val || c[-1] == ' ' || c[-1] == '\t')) { *c = '\0'; break; }
            val = trim(val);
        }
        for (char *c = key; *c; c++) *c = (char)tolower((unsigned char)*c);
        cb(ctx, file, line, sec, key, val);
    }
    heap_caps_free(buf);
    return true;
}

// ---------------------------------------------------------------------------------------------
// Werte
// ---------------------------------------------------------------------------------------------
static bool p_u32(const char *v, uint32_t *out)
{
    if (!*v) return false;
    char *e; unsigned long x = strtoul(v, &e, 0);
    if (*e || v[0] == '-') return false;
    *out = (uint32_t)x;
    return true;
}
static bool p_dbl(const char *v, double *out)
{
    if (!*v) return false;
    char *e; double x = strtod(v, &e);
    if (*e) return false;
    *out = x;
    return true;
}
static bool p_bool(const char *v, bool *out)
{
    if (!strcasecmp(v, "yes") || !strcasecmp(v, "true") || !strcmp(v, "1") || !strcasecmp(v, "on"))  { *out = true;  return true; }
    if (!strcasecmp(v, "no")  || !strcasecmp(v, "false") || !strcmp(v, "0") || !strcasecmp(v, "off")) { *out = false; return true; }
    return false;
}
// CAN-ID: 0x123 (11 Bit) / 0x1ABCDE00x (Endung x = 29 Bit); auch dezimal
static bool p_id(const char *v, uint32_t *id, bool *ext)
{
    char b[24];
    strlcpy(b, v, sizeof(b));
    size_t n = strlen(b);
    *ext = false;
    if (n > 2 && (b[n - 1] == 'x' || b[n - 1] == 'X')) { b[n - 1] = '\0'; *ext = true; }
    uint32_t x;
    if (!p_u32(b, &x)) return false;
    if (*ext ? x > 0x1FFFFFFFu : x > 0x7FFu) return false;
    *id = x;
    return true;
}
static bool is_83(const char *s)
{
    const char *dot = strchr(s, '.');
    size_t base = dot ? (size_t)(dot - s) : strlen(s);
    if (base < 1 || base > 8) return false;
    if (dot && (strlen(dot + 1) > 3 || strchr(dot + 1, '.'))) return false;
    for (const char *c = s; *c; c++)
        if (!(isalnum((unsigned char)*c) || *c == '_' || *c == '-' || *c == '.')) return false;
    return true;
}

// Bit-Timing MCP2518FD (SYSCLK 40 MHz). Kleinster Vorteiler, Abtastpunkt auf ganze Zeitquanten gerundet.
// Felder im Register = Wert - 1. Nominal: TSEG1 2..256, TSEG2 1..128, SJW <= TSEG2. Daten: TSEG1 1..32, TSEG2 1..16.
static bool bit_timing(uint32_t br, int sp_pct, int sjw_pct, bool data, uint32_t *reg, double *sp_real)
{
    const uint32_t nmax = data ? 1 + 32 + 16 : 1 + 256 + 128;
    const uint32_t t1max = data ? 32 : 256, t2max = data ? 16 : 128;
    for (uint32_t brp = 1; brp <= 256; brp++) {
        uint64_t div = (uint64_t)brp * br;
        if (MCP_SYSCLK_HZ % div) continue;
        uint32_t n = (uint32_t)(MCP_SYSCLK_HZ / div);
        if (n > nmax) continue;
        if (n < 5) return false;
        uint32_t s = (n * (uint32_t)sp_pct + 50) / 100;      // Zeitquanten bis zum Abtastpunkt (inkl. Sync)
        uint32_t t1 = s - 1, t2 = n - s;
        if (s < 2 || t1 < (data ? 1u : 2u) || t1 > t1max || t2 < 1 || t2 > t2max) continue;
        uint32_t sjw = (n * (uint32_t)sjw_pct + 50) / 100;
        if (sjw < 1) sjw = 1;
        if (sjw > t2) sjw = t2;
        *reg = ((brp - 1) << 24) | ((t1 - 1) << 16) | ((t2 - 1) << 8) | (sjw - 1);
        *sp_real = 100.0 * s / n;
        return true;
    }
    return false;
}

// ---------------------------------------------------------------------------------------------
// TRACER.CFG
// ---------------------------------------------------------------------------------------------
static void gen_cb(void *ctx, const char *file, int line, const char *sec, const char *key, const char *val)
{
    (void)ctx;
    bool known_sec = !strcmp(sec, "general") || !strcmp(sec, "wifi");
    if (!key) { if (!known_sec) msg("%s L%d: unknown section", file, line); return; }
    if (!known_sec) return;
    uint32_t u;
    if (!strcmp(sec, "general") && !strcmp(key, "start_profile")) {
        // 17.12.2026 (Stufe 5): entfallen - jeder Kanal hat sein Profil (C0.CFG/C1.CFG)
        msg("%s L%d: start_profile no longer used (profile per channel: C0.CFG/C1.CFG)", file, line);
    } else if (!strcmp(sec, "general") && !strcmp(key, "start_channel")) {
        // 17.12.2026 Stufe 7: 2 = DUAL (beide Kanaele)
        if (p_u32(val, &u) && u <= 2) s_gen.start_channel = (int)u;
        else msg("%s L%d: start_channel invalid (0/1/2 = dual)", file, line);
    } else if (!strcmp(sec, "wifi") && !strcmp(key, "ssid")) {
        if (strlen(val) >= 1 && strlen(val) <= 32) strlcpy(s_gen.ssid, val, sizeof(s_gen.ssid));
        else msg("%s L%d: ssid empty or too long", file, line);
    } else if (!strcmp(sec, "wifi") && !strcmp(key, "password")) {
        if (strlen(val) <= 64) strlcpy(s_gen.password, val, sizeof(s_gen.password));
        else msg("%s L%d: password too long", file, line);
    } else if (!strcmp(sec, "wifi") && !strcmp(key, "ntp_server")) {
        if (strlen(val) < sizeof(s_gen.ntp_server)) strlcpy(s_gen.ntp_server, val, sizeof(s_gen.ntp_server));
        else msg("%s L%d: ntp_server too long", file, line);
    } else if (!strcmp(sec, "wifi") && !strcmp(key, "timezone")) {
        if (strlen(val) >= 3 && strlen(val) < sizeof(s_gen.timezone)) strlcpy(s_gen.timezone, val, sizeof(s_gen.timezone));
        else msg("%s L%d: timezone invalid", file, line);
    } else {
        msg("%s L%d: unknown key %s", file, line, key);
    }
}

// ---------------------------------------------------------------------------------------------
// C0.CFG / C1.CFG (17.12.2026, Stufe 5: ein Profil je Kanal; vorher DBC1.CFG/DBC2.CFG umschaltbar)
// ---------------------------------------------------------------------------------------------
typedef struct {
    can_cfg_profile_t *p;
    bool   bus_err, evt_err, act_err, evt_sec, act_sec;
    int    sp, sjw, dsp;
    bool   have_dbr;
    char   evt_msg[64], evt_sig[64];
    bool   have_above, have_below;
    bool   act_enabled, have_act_id, have_act_data;
} pctx_t;

static void prof_cb(void *ctx, const char *file, int line, const char *sec, const char *key, const char *val)
{
    pctx_t *c = ctx;
    can_cfg_profile_t *p = c->p;
    bool S_prof = !strcmp(sec, "profile"), S_bus = !strcmp(sec, "bus"), S_evt = !strcmp(sec, "event"),
         S_act = !strcmp(sec, "active");
    if (!key) {
        if (S_evt) c->evt_sec = true;
        else if (S_act) c->act_sec = true;
        else if (!S_prof && !S_bus) msg("%s L%d: unknown section", file, line);
        return;
    }
    uint32_t u; double d; bool b;
#define BAD(flag, k) do { msg("%s L%d: %s invalid", file, line, k); c->flag = true; } while (0)
    if (S_prof && !strcmp(key, "name")) {
        if (!*val) { BAD(bus_err, key); return; }
        strlcpy(p->name, val, 11);                                   // max. 10 Byte
        if (strlen(val) > 10) {
            size_t n = 10;                                           // nicht mitten in einer UTF-8-Folge kuerzen
            while (n > 0 && ((uint8_t)val[n] & 0xC0) == 0x80) n--;
            p->name[n] = '\0';
            msg("%s L%d: name cut to 10 characters", file, line);
        }
    } else if (S_prof && !strcmp(key, "dbc")) {
        if (is_83(val)) strlcpy(p->dbc_file, val, sizeof(p->dbc_file));
        else msg("%s L%d: dbc must be an 8.3 file name", file, line);
    } else if (S_bus && !strcmp(key, "mode")) {
        if (!strcasecmp(val, "classic")) p->fd = false;
        else if (!strcasecmp(val, "fd")) p->fd = true;
        else BAD(bus_err, key);
    } else if (S_bus && !strcmp(key, "bitrate")) {
        if (p_u32(val, &u) && u >= 10000 && u <= 1000000) p->bitrate = u; else BAD(bus_err, key);
    } else if (S_bus && !strcmp(key, "sample_point")) {
        if (p_u32(val, &u) && u >= 50 && u <= 90) c->sp = (int)u; else BAD(bus_err, key);
    } else if (S_bus && !strcmp(key, "sjw")) {
        if (p_u32(val, &u) && u >= 1 && u <= 50) c->sjw = (int)u; else BAD(bus_err, key);
    } else if (S_bus && !strcmp(key, "data_bitrate")) {
        if (p_u32(val, &u) && u >= 250000 && u <= 8000000) { p->data_bitrate = u; c->have_dbr = true; } else BAD(bus_err, key);
    } else if (S_bus && !strcmp(key, "data_sample_point")) {
        if (p_u32(val, &u) && u >= 50 && u <= 90) c->dsp = (int)u; else BAD(bus_err, key);
    } else if (S_bus && !strcmp(key, "iso_fd")) {
        if (p_bool(val, &b)) p->iso_fd = b; else BAD(bus_err, key);
    } else if (S_evt && !strcmp(key, "message")) {
        if (*val && strlen(val) < sizeof(c->evt_msg)) strlcpy(c->evt_msg, val, sizeof(c->evt_msg)); else BAD(evt_err, key);
    } else if (S_evt && !strcmp(key, "signal")) {
        if (*val && strlen(val) < sizeof(c->evt_sig)) strlcpy(c->evt_sig, val, sizeof(c->evt_sig)); else BAD(evt_err, key);
    } else if (S_evt && !strcmp(key, "trigger_above")) {
        if (p_dbl(val, &d)) { p->evt_above = d; c->have_above = true; } else BAD(evt_err, key);
    } else if (S_evt && !strcmp(key, "arm_below")) {
        if (p_dbl(val, &d)) { p->evt_below = d; c->have_below = true; } else BAD(evt_err, key);
    } else if (S_evt && !strcmp(key, "pre_s")) {
        if (p_u32(val, &u) && u >= 1 && u <= 30) p->evt_pre_s = (int)u; else BAD(evt_err, key);
    } else if (S_evt && !strcmp(key, "post_s")) {
        if (p_u32(val, &u) && u >= 1 && u <= 30) p->evt_post_s = (int)u; else BAD(evt_err, key);
    } else if (S_evt && !strcmp(key, "max_files")) {
        if (p_u32(val, &u) && u >= 1 && u <= 1000) p->evt_max_files = (int)u; else BAD(evt_err, key);
    } else if (S_act && !strcmp(key, "enabled")) {
        if (p_bool(val, &b)) c->act_enabled = b; else BAD(act_err, key);
    } else if (S_act && !strcmp(key, "id")) {
        if (p_id(val, &p->act_id, &p->act_ext)) c->have_act_id = true; else BAD(act_err, key);
    } else if (S_act && !strcmp(key, "cycle_ms")) {
        if (p_u32(val, &u) && u >= 10 && u <= 10000) p->act_cycle_ms = u; else BAD(act_err, key);
    } else if (S_act && !strcmp(key, "data")) {
        int n = 0; const char *s = val; bool ok = true;
        while (*s) {
            while (*s == ' ' || *s == '\t' || *s == ',') s++;
            if (!*s) break;
            char *e; unsigned long x = strtoul(s, &e, 16);
            if (e == s || x > 0xFF || n >= 8) { ok = false; break; }
            p->act_data[n++] = (uint8_t)x; s = e;
        }
        if (ok) { p->act_len = (uint8_t)n; c->have_act_data = true; } else BAD(act_err, key);
    } else if (S_prof || S_bus || S_evt || S_act) {
        msg("%s L%d: unknown key %s", file, line, key);
    }
#undef BAD
}

static void profile_defaults(can_cfg_profile_t *p, int idx)
{
    memset(p, 0, sizeof(*p));
    snprintf(p->name, sizeof(p->name), "C%d", idx);
    snprintf(p->file, sizeof(p->file), "C%d.CFG", idx);
    p->bitrate = 500000; p->iso_fd = true;
    p->evt_pre_s = 10; p->evt_post_s = 10; p->evt_max_files = 100;
    p->act_cycle_ms = 100;
}

static void load_profile(int idx)
{
    can_cfg_profile_t *p = &s_prof[idx];
    profile_defaults(p, idx);
    pctx_t c = { .p = p, .sp = 75, .sjw = 25, .dsp = 80 };
    double sp_real = 75.0, dsp_real = 0;
    p->file_found = s_gen.sd_ok && ini_read(p->file, prof_cb, &c);

    // Bus
    if (p->fd && !c.have_dbr) { msg("%s: data_bitrate missing (mode = fd)", p->file); c.bus_err = true; }
    if (p->fd && c.have_dbr && p->data_bitrate < p->bitrate) { msg("%s: data_bitrate < bitrate", p->file); c.bus_err = true; }
    if (!c.bus_err && !bit_timing(p->bitrate, c.sp, c.sjw, false, &p->nbtcfg, &sp_real)) {
        msg("%s: bitrate/sample_point not possible with 40 MHz", p->file); c.bus_err = true;
    }
    p->dbtcfg = 0x000E0303u;                                          // Classic: Datenphase ungenutzt
    if (!c.bus_err && p->fd && !bit_timing(p->data_bitrate, c.dsp, 25, true, &p->dbtcfg, &dsp_real)) {
        msg("%s: data_bitrate/data_sample_point not possible", p->file); c.bus_err = true;
    }
    p->bus_ok = !c.bus_err;
    if (!p->bus_ok) {                                                 // sicherer Rueckfall (listen-only)
        p->fd = false; p->iso_fd = true; p->bitrate = 500000; p->data_bitrate = 0;
        bit_timing(500000, 75, 25, false, &p->nbtcfg, &sp_real);
        p->dbtcfg = 0x000E0303u;
        size_t n = strlen(p->name);
        if (n > 10) n = 10;
        p->name[n] = '!'; p->name[n + 1] = '\0';
    }

    // DBC. Nutzen beide Kanaele dieselbe Datei (z. B. Testaufbau: beide am selben Bus), nur einmal laden und
    // die Tabelle teilen (unveraenderlich nach dem Start; Zeiger zeigen in denselben PSRAM-Speicher).
    const can_cfg_profile_t *same = NULL;
    for (int i = 0; i < idx && p->dbc_file[0]; i++)
        if (s_prof[i].dbc.msgs && !strcasecmp(s_prof[i].dbc_file, p->dbc_file)) same = &s_prof[i];
    if (same) {
        p->dbc = same->dbc;
    } else if (p->dbc_file[0]) {
        char path[48], err[80];
        snprintf(path, sizeof(path), "%s/%s", BSP_SD_MOUNT_POINT, p->dbc_file);
        if (!dbc_load(path, &p->dbc, err, sizeof(err))) msg("%s (%s): %s", p->dbc_file, p->file, err);
        else if (p->dbc.skipped) msg("%s: %d signals not supported (skipped)", p->dbc_file, p->dbc.skipped);
    }

    // EVT
    if (c.evt_sec && !c.evt_err) {
        bool ok = true;
        if (!p->dbc.msgs) { msg("%s: [event] needs a DBC", p->file); ok = false; }
        else if (!c.evt_msg[0] || !c.evt_sig[0] || !c.have_above || !c.have_below) {
            msg("%s: [event] incomplete", p->file); ok = false;
        } else {
            uint32_t id; bool ext;
            p->evt_msg = isdigit((unsigned char)c.evt_msg[0]) && p_id(c.evt_msg, &id, &ext)
                         ? dbc_find(&p->dbc, id, ext) : dbc_find_name(&p->dbc, c.evt_msg);
            p->evt_sig = dbc_find_sig(p->evt_msg, c.evt_sig);
            if (!p->evt_msg)      { msg("%s: [event] message not in the DBC", p->file); ok = false; }
            else if (!p->evt_sig) { msg("%s: [event] signal not in the message", p->file); ok = false; }
            else if (!(p->evt_below < p->evt_above)) { msg("%s: [event] arm_below must be < trigger_above", p->file); ok = false; }
        }
        p->evt_ok = ok;
    }
    if (!p->bus_ok) p->evt_ok = false;

    // Aktiv
    if (c.act_sec && !c.act_err && c.act_enabled) {
        if (!c.have_act_id || !c.have_act_data) msg("%s: [active] needs id and data", p->file);
        else p->act_ok = true;
    }
    if (!p->bus_ok) p->act_ok = false;

    // Beschreibung fuer Dateikoepfe (einmal hier: logger_task braucht kein Gleitkomma-printf)
    int n = snprintf(p->desc, sizeof(p->desc), "Profile %s (%s%s), %s %" PRIu32 " kbit/s SP %.1f %%",
                     p->name, p->file, !p->file_found ? " missing" : !p->bus_ok ? " faulty" : "",
                     p->fd ? "FD" : "classic", p->bitrate / 1000, sp_real);
    if (p->fd && n > 0 && n < (int)sizeof(p->desc))
        n += snprintf(p->desc + n, sizeof(p->desc) - n, " / %" PRIu32 " kbit/s SP %.1f %%%s",
                      p->data_bitrate / 1000, dsp_real, p->iso_fd ? "" : " non-ISO");
    if (n > 0 && n < (int)sizeof(p->desc)) {
        if (p->dbc.msgs) snprintf(p->desc + n, sizeof(p->desc) - n, ", DBC %s CRC32 %08" PRIX32, p->dbc_file, p->dbc.crc32);
        else             snprintf(p->desc + n, sizeof(p->desc) - n, ", no DBC");
    }
    ESP_LOGI(TAG, "%s | NBTCFG 0x%08" PRIX32 " DBTCFG 0x%08" PRIX32 " | EVT %s, Aktiv %s", p->desc,
             p->nbtcfg, p->dbtcfg, p->evt_ok ? "ja" : "nein", p->act_ok ? "ja" : "nein");
}

#if CT_DBC_TEST
// Abnahme des DBC-Parsers (Build-Ordner build_dbct): Tabelle aus der DBC von C0.CFG (SD) gegen die alte, per
// tools/dbc2c.py erzeugte und einkompilierte Tabelle. Ergebnis nur als Indizes/Feldnamen (keine Inhalte).
extern const dbc_msg_t g_dbc_msgs[];
extern const int       g_dbc_msg_count;
static char s_dbct[112] = "nicht gelaufen";
const char *can_cfg_dbct_result(void) { return s_dbct; }

static void dbc_compare(const dbc_table_t *t)
{
#define FAIL(...) do { snprintf(s_dbct, sizeof(s_dbct), __VA_ARGS__); ESP_LOGE(TAG, "DBC-VERGLEICH: %s", s_dbct); return; } while (0)
    if (!t->msgs) FAIL("FEHLER: DBC von C0.CFG nicht geladen");
    if (t->n_msgs != g_dbc_msg_count) FAIL("FEHLER: Botschaften %d statt %d", t->n_msgs, g_dbc_msg_count);
    int nsig = 0, nvt = 0;
    for (int i = 0; i < t->n_msgs; i++) {
        const dbc_msg_t *a = &t->msgs[i], *b = &g_dbc_msgs[i];
        if (a->id != b->id)                FAIL("FEHLER: Botschaft #%d id", i);
        if (a->ext != b->ext)              FAIL("FEHLER: Botschaft #%d ext", i);
        if (strcmp(a->name, b->name))      FAIL("FEHLER: Botschaft #%d name", i);
        if (a->dlc != b->dlc)              FAIL("FEHLER: Botschaft #%d dlc", i);
        if (a->n_sig != b->n_sig)          FAIL("FEHLER: Botschaft #%d Signalanzahl", i);
        for (int j = 0; j < a->n_sig; j++) {
            const dbc_sig_t *x = &a->sig[j], *y = &b->sig[j];
            nsig++;
            if (strcmp(x->name, y->name))  FAIL("FEHLER: #%d/%d name", i, j);
            if (strcmp(x->unit, y->unit))  FAIL("FEHLER: #%d/%d unit", i, j);
            if (x->start != y->start)      FAIL("FEHLER: #%d/%d start", i, j);
            if (x->len != y->len)          FAIL("FEHLER: #%d/%d len", i, j);
            if (x->flags != y->flags)      FAIL("FEHLER: #%d/%d flags %02X/%02X", i, j, x->flags, y->flags);
            if (memcmp(&x->factor, &y->factor, sizeof(float))) FAIL("FEHLER: #%d/%d factor", i, j);
            if (memcmp(&x->offset, &y->offset, sizeof(float))) FAIL("FEHLER: #%d/%d offset", i, j);
            if (x->dec != y->dec)          FAIL("FEHLER: #%d/%d dec", i, j);
            if (x->vt_n != y->vt_n)        FAIL("FEHLER: #%d/%d vt_n", i, j);
            for (int k = 0; k < x->vt_n; k++) {
                nvt++;
                if (x->vt[k].val != y->vt[k].val || strcmp(x->vt[k].txt, y->vt[k].txt))
                    FAIL("FEHLER: #%d/%d Wertetext %d", i, j, k);
            }
        }
    }
    snprintf(s_dbct, sizeof(s_dbct), "OK: %d Botschaften, %d Signale, %d Wertetexte identisch", t->n_msgs, nsig, nvt);
    ESP_LOGI(TAG, "DBC-VERGLEICH: %s", s_dbct);
#undef FAIL
}
#else
const char *can_cfg_dbct_result(void) { return NULL; }
#endif

void can_cfg_load(void)
{
    memset(&s_gen, 0, sizeof(s_gen));
    strlcpy(s_gen.timezone, "CET-1CEST,M3.5.0,M10.5.0/3", sizeof(s_gen.timezone));
    esp_err_t e = bsp_sdcard_mount();
    s_gen.sd_ok = (e == ESP_OK || e == ESP_ERR_INVALID_STATE);
    if (!s_gen.sd_ok) msg("SD card not readable - defaults");
    else if (!ini_read("TRACER.CFG", gen_cb, NULL)) msg("TRACER.CFG missing - defaults, Wi-Fi off");
    s_gen.wifi_ok = s_gen.ssid[0] != '\0';
    for (int i = 0; i < CFG_N_PROFILES; i++) load_profile(i);
#if CT_DBC_TEST
    dbc_compare(&s_prof[0].dbc);
#endif
    ESP_LOGI(TAG, "Konfiguration: Startkanal CAN_%d, WLAN %s, %d Hinweis(e)",
             s_gen.start_channel, s_gen.wifi_ok ? "konfiguriert" : "nicht konfiguriert", s_gen.n_msgs);
    // 17.12.2026 Fehlerspeicher: nur die Anzahl (die Hinweise selbst stehen in /api/ids cfg.msgs und am Display)
    if (!s_gen.sd_ok)       ct_err_add(CT_ERR_CFG, 0, "SD card not readable at start - defaults");
    else if (s_gen.n_msgs)  ct_err_add(CT_ERR_CFG, s_gen.n_msgs, "configuration: %d note(s), see /api/ids cfg.msgs",
                                       s_gen.n_msgs);
}
