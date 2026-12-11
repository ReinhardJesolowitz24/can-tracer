// Generische DBC-Signal-Dekodierung (Intel + Motorola, signed/unsigned, Faktor/Offset, Wertetabellen)
// 11.12.2026: + DBC-Parser (dbc_load). Regeln wie das fruehere Werkzeug tools/dbc2c.py, damit die Anzeige
// unveraendert bleibt (Abnahme: Build-Ordner build_dbct vergleicht beide Tabellen auf dem Geraet).
#include "can_dbc.h"
#include "esp_heap_caps.h"
#include "esp_log.h"
#include "esp_rom_crc.h"
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <ctype.h>
#include <math.h>
#include <inttypes.h>

#define TAG "candbc"

const dbc_msg_t *dbc_find(const dbc_table_t *t, uint32_t id, bool ext)
{
    if (!t || !t->msgs) return NULL;
    int lo = 0, hi = t->n_msgs - 1;                      // binaere Suche, Tabelle ist sortiert
    while (lo <= hi) {
        int mid = (lo + hi) / 2;
        const dbc_msg_t *m = &t->msgs[mid];
        if (m->id == id && m->ext == ext) return m;
        if (m->id < id || (m->id == id && !m->ext && ext)) lo = mid + 1;
        else hi = mid - 1;
    }
    return NULL;
}

const dbc_sig_t *dbc_find_sig(const dbc_msg_t *m, const char *name)
{
    for (int i = 0; m && i < m->n_sig; i++)
        if (strcmp(m->sig[i].name, name) == 0) return &m->sig[i];
    return NULL;
}

const dbc_msg_t *dbc_find_name(const dbc_table_t *t, const char *name)
{
    for (int i = 0; t && t->msgs && i < t->n_msgs; i++)
        if (strcmp(t->msgs[i].name, name) == 0) return &t->msgs[i];
    return NULL;
}

// Bitposition des i-ten Signalbits (Intel: LSB zuerst; Motorola: MSB zuerst, "Saegezahn"-Nummerierung)
static int bit_pos(const dbc_sig_t *s, int i)
{
    if (!(s->flags & DBC_MOTOROLA)) return s->start + i;
    int pos = s->start;
    for (int k = 0; k < i; k++) pos = (pos % 8 == 0) ? pos + 15 : pos - 1;
    return pos;
}

bool dbc_raw(const dbc_sig_t *s, const uint8_t *data, uint8_t len, int64_t *raw)
{
    uint64_t v = 0;
    for (int i = 0; i < s->len; i++) {
        int p = bit_pos(s, i);
        if (p < 0 || p / 8 >= len) return false;         // Frame zu kurz
        uint64_t bit = (data[p / 8] >> (p % 8)) & 1u;
        if (s->flags & DBC_MOTOROLA) v = (v << 1) | bit; // MSB zuerst
        else                         v |= bit << i;      // LSB zuerst
    }
    if ((s->flags & DBC_SIGNED) && s->len < 64 && (v >> (s->len - 1)) & 1u)
        v |= ~((1ULL << s->len) - 1);                    // Vorzeichen erweitern
    *raw = (int64_t)v;
    return true;
}

int dbc_format(const dbc_sig_t *s, int64_t raw, char *buf, size_t n)
{
    for (int i = 0; i < s->vt_n; i++)
        if (s->vt[i].val == raw) return snprintf(buf, n, "%s", s->vt[i].txt);

    if ((s->flags & DBC_INV_ALLONES) && (uint64_t)raw == ((1ULL << s->len) - 1))
        return snprintf(buf, n, "n/a");
    if ((s->flags & DBC_INV_MAXPOS) && raw == (int64_t)((1ULL << (s->len - 1)) - 1))
        return snprintf(buf, n, "n/a");

    const char *sp = s->unit[0] ? " " : "";
    if (s->factor == 1.0f && s->offset == 0.0f) {       // reine Ganzzahl: exakt, ohne float
        if (s->flags & DBC_SIGNED) return snprintf(buf, n, "%" PRId64 "%s%s", raw, sp, s->unit);
        return snprintf(buf, n, "%" PRIu64 "%s%s", (uint64_t)raw, sp, s->unit);
    }
    double phys = (s->flags & DBC_SIGNED) ? (double)raw : (double)(uint64_t)raw;
    phys = phys * s->factor + s->offset;
    return snprintf(buf, n, "%.*f%s%s", s->dec, phys, sp, s->unit);
}

void dbc_byte_range(const dbc_sig_t *s, int *first, int *last)
{
    int a = bit_pos(s, 0) / 8, b = bit_pos(s, s->len - 1) / 8;
    *first = a < b ? a : b;
    *last  = a < b ? b : a;
}

// =====================================================================================================
// DBC-Parser
// =====================================================================================================
#define DBC_MAX_BYTES  (2u * 1024u * 1024u)
#define DBC_MAX_MSGS   4000
#define DBC_MAX_SIGS   40000

typedef struct {                // Zwischenstand je Botschaft
    uint32_t raw_id;            // wie in der DBC (Bit 31 = Extended)
    const char *name;
    uint8_t  dlc;
    int      sig_first, sig_n;
} tmsg_t;

typedef struct {                // Zwischenstand je Signal
    const char *name, *unit;
    uint16_t start; uint8_t len;
    bool     intel, sgn, skip;
    float    factor_f, offset_f;
    double   factor, offset, max;
    const dbc_val_t *vt; int vt_n;
} tsig_t;

typedef struct {
    char   *pool; size_t pool_n, pool_used;
    bool    utf8;
} strpool_t;

// cp1252 0x80..0x9F -> Unicode (0 = unbelegt -> '?')
static const uint16_t s_cp1252[32] = {
    0x20AC,0,0x201A,0x0192,0x201E,0x2026,0x2020,0x2021,0x02C6,0x2030,0x0160,0x2039,0x0152,0,0x017D,0,
    0,0x2018,0x2019,0x201C,0x201D,0x2022,0x2013,0x2014,0x02DC,0x2122,0x0161,0x203A,0x0153,0,0x017E,0x0178 };

static bool is_utf8(const uint8_t *p, size_t n)
{
    for (size_t i = 0; i < n; ) {
        uint8_t c = p[i];
        int k;
        if (c < 0x80)                k = 0;
        else if ((c & 0xE0) == 0xC0) k = 1;
        else if ((c & 0xF0) == 0xE0) k = 2;
        else if ((c & 0xF8) == 0xF0) k = 3;
        else return false;
        if (k > 0 && i + (size_t)k >= n) return false;   // Folgebytes fehlen
        for (int j = 1; j <= k; j++) if ((p[i + j] & 0xC0) != 0x80) return false;
        i += 1 + (size_t)k;
    }
    return true;
}

// Zeichenkette in den Pool kopieren (bei cp1252-Datei nach UTF-8 umsetzen). NULL = Pool voll.
static const char *pool_put(strpool_t *sp, const char *s, size_t n)
{
    size_t need = sp->utf8 ? n + 1 : 3 * n + 1;
    if (sp->pool_used + need > sp->pool_n) return NULL;
    char *d = sp->pool + sp->pool_used, *o = d;
    if (sp->utf8) { memcpy(d, s, n); d += n; }
    else {
        for (size_t i = 0; i < n; i++) {
            uint8_t c = (uint8_t)s[i];
            uint32_t u = c < 0x80 ? c : c < 0xA0 ? s_cp1252[c - 0x80] : c;
            if (!u) u = '?';
            if (u < 0x80)       *d++ = (char)u;
            else if (u < 0x800) { *d++ = (char)(0xC0 | (u >> 6)); *d++ = (char)(0x80 | (u & 0x3F)); }
            else { *d++ = (char)(0xE0 | (u >> 12)); *d++ = (char)(0x80 | ((u >> 6) & 0x3F)); *d++ = (char)(0x80 | (u & 0x3F)); }
        }
    }
    *d++ = '\0';
    sp->pool_used += (size_t)(d - o);
    return o;
}

static bool is_w(char c) { return isalnum((unsigned char)c) || c == '_'; }
static const char *skip_ws(const char *p, const char *e) { while (p < e && (*p == ' ' || *p == '\t')) p++; return p; }
// \w+ lesen; false = kein Wortzeichen
static bool get_word(const char **pp, const char *e, const char **w, size_t *wn)
{
    const char *p = skip_ws(*pp, e), *s = p;
    while (p < e && is_w(*p)) p++;
    if (p == s) return false;
    *w = s; *wn = (size_t)(p - s); *pp = p;
    return true;
}
// nicht-leeres Token bis Leerzeichen/Doppelpunkt
static bool get_tok(const char **pp, const char *e, const char **w, size_t *wn)
{
    const char *p = skip_ws(*pp, e), *s = p;
    while (p < e && *p != ' ' && *p != '\t' && *p != ':') p++;
    if (p == s) return false;
    *w = s; *wn = (size_t)(p - s); *pp = p;
    return true;
}
static bool get_u64(const char **pp, const char *e, uint64_t *v)
{
    const char *p = skip_ws(*pp, e);
    if (p >= e || !isdigit((unsigned char)*p)) return false;
    uint64_t x = 0;
    while (p < e && isdigit((unsigned char)*p)) x = x * 10 + (uint64_t)(*p++ - '0');
    *v = x; *pp = p;
    return true;
}
static bool expect(const char **pp, const char *e, char c)
{
    const char *p = skip_ws(*pp, e);
    if (p >= e || *p != c) return false;
    *pp = p + 1;
    return true;
}
// Zahl bis zu einem der Endzeichen lesen (wie die Python-Regex [^,]+ / [^)]+): double + float getrennt geparst
static bool get_num(const char **pp, const char *e, char stop, double *d, float *f)
{
    const char *p = *pp, *s = p;
    while (p < e && *p != stop) p++;
    if (p >= e || p == s) return false;
    char tmp[48]; size_t n = (size_t)(p - s);
    if (n >= sizeof(tmp)) return false;
    memcpy(tmp, s, n); tmp[n] = '\0';
    char *end;
    *d = strtod(tmp, &end);
    while (*end == ' ' || *end == '\t') end++;
    if (end == tmp || *end) return false;
    if (f) *f = strtof(tmp, NULL);
    *pp = p + 1;                                          // Endzeichen ueberspringen
    return true;
}

static uint8_t decimals(double factor)
{
    char b[48];
    snprintf(b, sizeof(b), "%.6f", fabs(factor));
    char *dot = strchr(b, '.');
    if (!dot) return 0;
    int n = (int)strlen(dot + 1);
    while (n > 0 && dot[n] == '0') n--;
    return (uint8_t)(n > 4 ? 4 : n);
}

static int cmp_msg(const void *a, const void *b)
{
    const tmsg_t *x = a, *y = b;
    uint32_t ix = x->raw_id & 0x1FFFFFFFu, iy = y->raw_id & 0x1FFFFFFFu;
    if (ix != iy) return ix < iy ? -1 : 1;
    bool ex = x->raw_id & 0x80000000u, ey = y->raw_id & 0x80000000u;
    return (int)ex - (int)ey;
}

bool dbc_load(const char *path, dbc_table_t *t, char *err, size_t errn)
{
    memset(t, 0, sizeof(*t));
    err[0] = '\0';
    FILE *f = fopen(path, "rb");
    if (!f) { snprintf(err, errn, "Datei nicht gefunden"); return false; }
    fseek(f, 0, SEEK_END);
    long fl = ftell(f);
    fseek(f, 0, SEEK_SET);
    if (fl <= 0 || (unsigned long)fl > DBC_MAX_BYTES) {
        fclose(f);
        snprintf(err, errn, "Datei leer oder groesser als %u KB", (unsigned)(DBC_MAX_BYTES / 1024));
        return false;
    }
    size_t len = (size_t)fl;
    char *buf = heap_caps_malloc(len + 1, MALLOC_CAP_SPIRAM);
    if (!buf) { fclose(f); snprintf(err, errn, "kein Speicher"); return false; }
    size_t rd = fread(buf, 1, len, f);
    fclose(f);
    if (rd != len) { heap_caps_free(buf); snprintf(err, errn, "Lesefehler"); return false; }
    buf[len] = '\0';
    t->crc32 = esp_rom_crc32_le(0, (const uint8_t *)buf, len);

    // Durchgang 1: zaehlen
    int n_bo = 0, n_sg = 0, n_vt = 0;
    for (const char *p = buf, *e; p < buf + len; p = e + 1) {
        e = memchr(p, '\n', (size_t)(buf + len - p)); if (!e) e = buf + len;
        if (!strncmp(p, "BO_ ", 4)) n_bo++;
        else if (!strncmp(p, "VAL_ ", 5)) { for (const char *q = p; q < e; q++) if (*q == '"') n_vt++; }
        else { const char *q = p; while (q < e && (*q == ' ' || *q == '\t')) q++;
               if (q > p && !strncmp(q, "SG_ ", 4)) n_sg++; }
    }
    n_vt /= 2;
    if (n_bo > DBC_MAX_MSGS || n_sg > DBC_MAX_SIGS) {
        heap_caps_free(buf); snprintf(err, errn, "zu viele Botschaften/Signale (%d/%d)", n_bo, n_sg); return false;
    }

    strpool_t sp = { .utf8 = is_utf8((const uint8_t *)buf, len) };
    sp.pool_n = sp.utf8 ? len + 64 : 3 * len + 64;
    sp.pool   = heap_caps_malloc(sp.pool_n, MALLOC_CAP_SPIRAM);
    tmsg_t *tm = heap_caps_calloc(n_bo ? n_bo : 1, sizeof(tmsg_t), MALLOC_CAP_SPIRAM);
    tsig_t *ts = heap_caps_calloc(n_sg ? n_sg : 1, sizeof(tsig_t), MALLOC_CAP_SPIRAM);
    dbc_val_t *vt = heap_caps_calloc(n_vt ? n_vt : 1, sizeof(dbc_val_t), MALLOC_CAP_SPIRAM);
    int i_bo = 0, i_sg = 0, i_vt = 0, lineno = 0, mux = 0, flt = 0, badlen = 0, vtcut = 0;
    bool ok = sp.pool && tm && ts && vt;
    if (!ok) snprintf(err, errn, "kein Speicher");

    // Durchgang 2: lesen
    for (const char *p = buf, *e; ok && p < buf + len; p = e + 1) {
        e = memchr(p, '\n', (size_t)(buf + len - p)); if (!e) e = buf + len;
        lineno++;
        const char *le = e; if (le > p && le[-1] == '\r') le--;
        const char *w; size_t wn;
        if (!strncmp(p, "BO_ ", 4)) {
            // BO_ <id> <name>: <dlc> <sender>
            const char *q = p + 4; uint64_t id, dlc;
            if (!get_u64(&q, le, &id) || !get_word(&q, le, &w, &wn) || !expect(&q, le, ':') ||
                !get_u64(&q, le, &dlc) || id > 0xFFFFFFFFull || dlc > 255) {
                snprintf(err, errn, "Zeile %d: BO_ nicht lesbar", lineno); ok = false; break;
            }
            tmsg_t *m = &tm[i_bo++];
            m->raw_id = (uint32_t)id; m->dlc = (uint8_t)dlc; m->sig_first = i_sg; m->sig_n = 0;
            if (!(m->name = pool_put(&sp, w, wn))) { snprintf(err, errn, "kein Speicher"); ok = false; }
            continue;
        }
        const char *q = skip_ws(p, le);
        if (q > p && !strncmp(q, "SG_ ", 4)) {
            if (i_bo == 0) { snprintf(err, errn, "Zeile %d: SG_ vor dem ersten BO_", lineno); ok = false; break; }
            // SG_ <name> [mux] : <start>|<len>@<0|1><+|-> (<factor>,<offset>) [<min>|<max>] "<unit>"
            q += 4;
            const char *mw; size_t mwn; uint64_t st, ln;
            double fac, off, mn, mx; float facf, offf;
            if (!get_word(&q, le, &w, &wn)) { snprintf(err, errn, "Zeile %d: SG_ nicht lesbar", lineno); ok = false; break; }
            bool is_mux = false;
            const char *q2 = skip_ws(q, le);
            if (q2 < le && *q2 != ':') { if (get_tok(&q, le, &mw, &mwn)) is_mux = true; }
            if (!expect(&q, le, ':') || !get_u64(&q, le, &st) || !expect(&q, le, '|') || !get_u64(&q, le, &ln) ||
                !expect(&q, le, '@') || q >= le || (*q != '0' && *q != '1') || q + 1 >= le || (q[1] != '+' && q[1] != '-')) {
                snprintf(err, errn, "Zeile %d: SG_ nicht lesbar", lineno); ok = false; break;
            }
            bool intel = *q == '1', sgn = q[1] == '-';
            q += 2;
            if (!expect(&q, le, '(') || !get_num(&q, le, ',', &fac, &facf) || !get_num(&q, le, ')', &off, &offf) ||
                !expect(&q, le, '[') || !get_num(&q, le, '|', &mn, NULL) || !get_num(&q, le, ']', &mx, NULL) ||
                !expect(&q, le, '"')) {
                snprintf(err, errn, "Zeile %d: SG_ Skalierung nicht lesbar", lineno); ok = false; break;
            }
            const char *us = q; while (q < le && *q != '"') q++;
            if (q >= le) { snprintf(err, errn, "Zeile %d: SG_ Einheit nicht lesbar", lineno); ok = false; break; }
            tsig_t *s = &ts[i_sg++];
            tm[i_bo - 1].sig_n++;
            s->start = (uint16_t)(st > 4095 ? 4095 : st); s->len = (uint8_t)(ln > 255 ? 255 : ln);
            s->intel = intel; s->sgn = sgn;
            s->factor = fac; s->offset = off; s->max = mx; s->factor_f = facf; s->offset_f = offf;
            if (is_mux)                      { s->skip = true; mux++; }
            else if (ln < 1 || ln > 64 || st > 511) { s->skip = true; badlen++; }
            s->name = pool_put(&sp, w, wn);
            size_t un = (size_t)(q - us);
            if ((un == 4 && !strncmp(us, "degC", 4)) || (un == 5 && !strncmp(us, "deg C", 5)))
                s->unit = pool_put(&sp, "\xC2\xB0" "C", 3);                  // einheitlich °C
            else
                s->unit = pool_put(&sp, us, un);
            if (!s->name || !s->unit) { snprintf(err, errn, "kein Speicher"); ok = false; }
            continue;
        }
        if (!strncmp(p, "VAL_ ", 5)) {
            // VAL_ <id> <signal> <wert> "<text>" ... ;
            const char *r = p + 5; uint64_t id;
            if (!get_u64(&r, le, &id) || !get_word(&r, le, &w, &wn)) continue;   // VAL_ fuer Umgebungsvariablen o.ae.
            tsig_t *s = NULL;
            for (int k = 0; k < i_bo && !s; k++) {
                if (tm[k].raw_id != (uint32_t)id) continue;
                for (int j = 0; j < tm[k].sig_n; j++) {
                    tsig_t *c = &ts[tm[k].sig_first + j];
                    if (c->name && strlen(c->name) == wn && !strncmp(c->name, w, wn)) { s = c; break; }
                }
            }
            int first = i_vt, cnt = 0;
            for (;;) {
                r = skip_ws(r, le);
                if (r >= le || *r == ';') break;
                char *end; long v = strtol(r, &end, 10);
                if (end == r) break;
                r = skip_ws(end, le);
                if (r >= le || *r != '"') break;
                const char *ts0 = ++r; while (r < le && *r != '"') r++;
                if (r >= le) break;
                if (s && i_vt < n_vt && cnt < 255) {
                    vt[i_vt].val = (int32_t)v;
                    vt[i_vt].txt = pool_put(&sp, ts0, (size_t)(r - ts0));
                    if (!vt[i_vt].txt) { snprintf(err, errn, "kein Speicher"); ok = false; break; }
                    i_vt++; cnt++;
                } else if (s && cnt >= 255) vtcut++;
                r++;
            }
            if (s && cnt) { s->vt = &vt[first]; s->vt_n = cnt; }
            continue;
        }
        if (!strncmp(p, "SIG_VALTYPE_ ", 13)) {
            // SIG_VALTYPE_ <id> <signal> : <1|2> ;  (float/double -> nicht unterstuetzt)
            const char *r = p + 13; uint64_t id, ty;
            if (!get_u64(&r, le, &id) || !get_word(&r, le, &w, &wn) || !expect(&r, le, ':') || !get_u64(&r, le, &ty)) continue;
            if (ty == 0) continue;
            for (int k = 0; k < i_bo; k++) {
                if (tm[k].raw_id != (uint32_t)id) continue;
                for (int j = 0; j < tm[k].sig_n; j++) {
                    tsig_t *c = &ts[tm[k].sig_first + j];
                    if (!c->skip && strlen(c->name) == wn && !strncmp(c->name, w, wn)) { c->skip = true; flt++; }
                }
            }
        }
    }

    // Endgueltige Tabelle: uebersprungene Signale weg, Botschaften ohne Signale weg, sortiert
    int n_msg = 0, n_sig = 0;
    if (ok) {
        for (int k = 0; k < i_bo; k++) {
            int c = 0;
            for (int j = 0; j < tm[k].sig_n; j++) if (!ts[tm[k].sig_first + j].skip) c++;
            if (c) { n_msg++; n_sig += c; }
        }
        if (!n_msg) { snprintf(err, errn, "keine nutzbaren Botschaften"); ok = false; }
    }
    dbc_msg_t *msgs = NULL; dbc_sig_t *sigs = NULL;
    if (ok) {
        qsort(tm, (size_t)i_bo, sizeof(tmsg_t), cmp_msg);
        msgs = heap_caps_calloc((size_t)n_msg, sizeof(dbc_msg_t), MALLOC_CAP_SPIRAM);
        sigs = heap_caps_calloc((size_t)n_sig, sizeof(dbc_sig_t), MALLOC_CAP_SPIRAM);
        if (!msgs || !sigs) { snprintf(err, errn, "kein Speicher"); ok = false; }
    }
    if (ok) {
        int im = 0, is = 0;
        for (int k = 0; k < i_bo; k++) {
            int c = 0;
            for (int j = 0; j < tm[k].sig_n; j++) if (!ts[tm[k].sig_first + j].skip) c++;
            if (!c) continue;
            dbc_msg_t *m = &msgs[im++];
            m->id = tm[k].raw_id & 0x1FFFFFFFu; m->ext = (tm[k].raw_id & 0x80000000u) != 0;
            m->name = tm[k].name; m->dlc = tm[k].dlc; m->sig = &sigs[is]; m->n_sig = (uint16_t)c;
            for (int j = 0; j < tm[k].sig_n; j++) {
                const tsig_t *s = &ts[tm[k].sig_first + j];
                if (s->skip) continue;
                dbc_sig_t *d = &sigs[is++];
                uint8_t fl = 0;
                if (s->sgn)   fl |= DBC_SIGNED;
                if (!s->intel) fl |= DBC_MOTOROLA;
                if (!strncmp(s->name, "Reserved", 8) || strstr(s->name, "_Reserved")) fl |= DBC_HIDE;
                // Typische Ungueltig-Codes ausserhalb des DBC-Bereichs -> "n/a" (Regel wie dbc2c.py)
                bool plain = s->factor == 1.0 && s->offset == 0.0;
                if (plain && s->len < 64 && !s->sgn && s->max < (double)((1ULL << s->len) - 1)) fl |= DBC_INV_ALLONES;
                if (plain && s->len < 64 &&  s->sgn && s->max < (double)((1ULL << (s->len - 1)) - 1)) fl |= DBC_INV_MAXPOS;
                d->name = s->name; d->unit = s->unit; d->start = s->start; d->len = s->len; d->flags = fl;
                d->factor = s->factor_f; d->offset = s->offset_f; d->dec = decimals(s->factor);
                d->vt = s->vt; d->vt_n = (uint8_t)s->vt_n;
            }
        }
        t->msgs = msgs; t->n_msgs = n_msg; t->n_sigs = n_sig; t->skipped = mux + flt + badlen;
        // Pool wird bewusst nicht gekuerzt (Zeiger zeigen hinein; Verschnitt <= Dateigroesse, nur PSRAM)
        ESP_LOGI(TAG, "%s: %d Botschaften, %d Signale, %d Wertetexte, %d uebersprungen (Multiplex %d, float %d, "
                      "Laenge %d)%s, %s, CRC32 %08" PRIX32 ", Pool %u/%u B",
                 path, n_msg, n_sig, i_vt, t->skipped, mux, flt, badlen, vtcut ? ", Wertetabellen gekuerzt" : "",
                 sp.utf8 ? "UTF-8" : "cp1252", t->crc32, (unsigned)sp.pool_used, (unsigned)sp.pool_n);
    }
    heap_caps_free(buf);
    heap_caps_free(tm);
    heap_caps_free(ts);
    if (!ok) {
        heap_caps_free(msgs); heap_caps_free(sigs); heap_caps_free(vt); heap_caps_free(sp.pool);
        memset(t, 0, sizeof(*t));
        return false;
    }
    return true;
}
