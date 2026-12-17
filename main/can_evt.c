// Event-Trace (Konzept: KONZEPT_EVENT_TRACE.md)
//
// Ablauf:
//  - ingest_task legt bei EVT EIN jeden Frame in einen Ringpuffer (PSRAM, feste Eintragsgroesse,
//    Aeltestes wird ueberschrieben) und prueft das Triggersignal (Flanke mit Hysterese).
//  - Bei einem Event schreibt logger_task (can_evt_service) die Frames ab Event-pre_s
//    schrittweise in En_dddd.TMP und folgt dabei dem Ring bis Event+post_s. Danach
//    Umbenennen in En_dddd.CSV -> unvollstaendige Dateien sind nie als .CSV sichtbar.
//  - Ein Event waehrend einer laufenden Datei wird ignoriert (nur gezaehlt).
// 17.12.2026 Stufe 6: ein Event-Trace JE KANAL (Zustand evt_t, Trigger aus dem Profil des Kanals Cn.CFG,
// Dateien E0_dddd.CSV / E1_dddd.CSV mit eigener Nummer; bis v0.1.3 EVT_dddd.CSV). Einkanalig arbeitet nur
// der gewaehlte Kanal (beide Zustaende teilen sich dann den einen Ring: Kanalwechsel ist bei EVT gesperrt),
// im Zweikanal-Betrieb beide mit eigenem Ring.
// Interner RAM: nur Statusvariablen. Kein eigener Task.
#include "can_evt.h"
#include "can_cfg.h"              // 11.12.2026: Trigger aus [event] des Kanalprofils (SD-Karte)
#include "can_dbc.h"
#include "can_trace_view.h"
#include "can_time.h"
#include "can_sdw.h"              // 10.12.2026: gemeinsamer ausgerichteter SD-Schreibweg + Zeilenformat
#include "can_evt_test.h"         // 11.12.2026: nur EVT-Testfirmware (CT_EVT_TEST), sonst leer
#include "can_tracer.h"           // 16.12.2026: CT_DUAL_TEST (Kennung im Kopf)
#include "can_errlog.h"           // 17.12.2026: Fehlerspeicher
#include "esp_random.h"
#include "bsp/esp-bsp.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_heap_caps.h"
#include "esp_timer.h"
#include "esp_log.h"
#include <stdio.h>
#include <string.h>
#include <errno.h>
#include <inttypes.h>
#include <sys/stat.h>
#include <unistd.h>
#include <fcntl.h>

#define TAG "canevt"

// 65536 Frames x 80 B = 5,2 MB PSRAM je Ring. Reicht bei heute ~920 Frames/s fuer ~70 s,
// bei 100 % Buslast (~4500 Frames/s) noch fuer ~14 s (> pre_s + Schreibverzug; pre_s max. 30 s).
#define RING_N       65536u                 // Zweierpotenz
#define RING_MASK    (RING_N - 1)
#define RING_GUARD   512u                   // Abstand zum Schreibkopf, ab dem ein Eintrag als ueberholt gilt
#define WRITE_CHUNK  1500                   // Zeilen je Service-Aufruf (logger_task bleibt reaktiv)

typedef struct {
    int                 ch;                 // Kanal (= Profil Cn.CFG, Dateiname En_)
    can_trace_t        *ring;               // NULL = auf diesem Kanal kein Event-Trace
    uint32_t            head;               // naechster Schreibplatz, monoton (nur der Abnehmer des Kanals)
    uint32_t            start_seq;          // aeltester gueltiger Eintrag seit EVT EIN

    // Trigger-Definition: bei EVT EIN aus dem Kanalprofil uebernommen (Kanalwechsel ist bei EVT gesperrt)
    const dbc_msg_t    *msg;
    const dbc_sig_t    *sig;
    double              above, below;
    int                 pre_s, post_s;
    uint32_t            max_files;
    const char         *prof_desc;

    volatile bool       on;                 // Button
    volatile bool       armed;              // nur der Abnehmer schreibt (ausser beim Einschalten)
    volatile bool       busy;               // Abnehmer setzt (Event), service loescht (fertig)
    volatile uint32_t   files, ignored;
    volatile uint32_t   on_gen;             // zaehlt jedes EVT EIN (Testversion B: Takt neu starten)
    bool                trig_auto;          // Testversion B: aktuelles Event automatisch ausgeloest
    int64_t             et_next_us;         // Testversion B
    uint32_t            et_gen;

    // Event-Daten: vom Abnehmer VOR busy=true geschrieben, danach nur gelesen
    uint32_t            trig_seq;
    int64_t             trig_ts;
    int64_t             trig_raw;

    // Schreiber (nur logger_task)
    sdw_t               w;                  // offene En_dddd.TMP: w.fd >= 0
    uint32_t            cur;
    int64_t             end_ts;
    uint32_t            lines;
    int64_t             first_ts, last_ts;
    char                tmp[64], csv[64];
    char                name[16];           // fuer Anzeige
    volatile int64_t    disp_end_ts;        // Nachlauf-Ende fuer Anzeige (0 = noch unbekannt)
    uint32_t            logged_ign;
    bool                logged_armed;
} evt_t;

static evt_t        s_ev[CAN_CH_COUNT];
static portMUX_TYPE s_mux = portMUX_INITIALIZER_UNLOCKED;
static bool         s_dual;                 // Zweikanal-Betrieb: beide Kanaele mit eigenem Ring
static volatile uint32_t s_et_auto, s_et_ign_busy, s_et_ign_max;   // Testversion B: Bilanz (alle Kanaele)

static inline uint32_t head_get(const evt_t *v)
{
    taskENTER_CRITICAL(&s_mux);
    uint32_t h = v->head;
    taskEXIT_CRITICAL(&s_mux);
    return h;
}

static bool sig_invalid(const dbc_sig_t *s, int64_t raw)
{
    if ((s->flags & DBC_INV_ALLONES) && (uint64_t)raw == ((1ULL << s->len) - 1)) return true;
    if ((s->flags & DBC_INV_MAXPOS)  && raw == (int64_t)((1ULL << (s->len - 1)) - 1)) return true;
    return false;
}

// Zustaende, die bei EVT EIN mitmachen: einkanalig nur der gewaehlte Kanal, zweikanalig beide
static bool in_scope(const evt_t *v)
{
    return s_dual || v->ch == can_tracer_get_channel();
}

bool can_evt_init(void)
{
    s_dual = can_tracer_dual_channel() >= 0;
    for (int i = 0; i < CAN_CH_COUNT; i++) { s_ev[i].ch = i; s_ev[i].w.fd = -1; s_ev[i].pre_s = 10; s_ev[i].post_s = 10; }
    size_t before = heap_caps_get_free_size(MALLOC_CAP_SPIRAM);
    bool any = false;
    can_trace_t *shared = NULL;
    for (int i = 0; i < CAN_CH_COUNT; i++) {
        // einkanalig: ein Ring fuer beide (es arbeitet immer nur einer), sobald irgendein Profil [event] hat;
        // zweikanalig: je Kanal mit gueltigem [event] ein eigener Ring
        bool need = s_dual ? can_cfg_profile(i)->evt_ok
                           : (can_cfg_profile(0)->evt_ok || can_cfg_profile(1)->evt_ok);
        if (!need) continue;
        can_trace_t *r = (!s_dual && shared) ? shared
                       : heap_caps_malloc(RING_N * sizeof(can_trace_t), MALLOC_CAP_SPIRAM);
        // Dateipuffer: PSRAM, ausgerichtet (SD-DMA; NICHT newlib-malloc), siehe can_sdw.c
        if (!r || !sdw_init(&s_ev[i].w)) {
            ESP_LOGE(TAG, "kein PSRAM fuer Ringpuffer CAN_%d (%u KB) -> Event-Trace dort aus", i,
                     (unsigned)(RING_N * sizeof(can_trace_t) / 1024));
            ct_err_add(CT_ERR_EVT, i, "EVT: no PSRAM for ring buffer CAN_%d, EVT off there", i);
            if (r && r != shared) heap_caps_free(r);
            continue;
        }
        if (!s_dual) shared = r;
        s_ev[i].ring = r;
#if CT_EVT_TEST
        s_ev[i].head = ET_HEAD_START;        // Testversion B: 32-Bit-Ueberlauf ~71 s nach EVT EIN
#endif
        any = true;
    }
    if (!any) {
        ESP_LOGI(TAG, "kein Profil mit gueltigem [event] -> Event-Trace aus (kein Ringpuffer)");
        return false;
    }
    ESP_LOGI(TAG, "Event-Trace bereit (%s): Ring %u Frames = %u KB je Ring (PSRAM frei %u -> %u KB)",
             s_dual ? "je Kanal eigener Ring" : "ein Ring, gewaehlter Kanal",
             (unsigned)RING_N, (unsigned)(RING_N * sizeof(can_trace_t) / 1024),
             (unsigned)(before / 1024), (unsigned)(heap_caps_get_free_size(MALLOC_CAP_SPIRAM) / 1024));
    return true;
}

static bool evt_enable_one(evt_t *v)
{
    const can_cfg_profile_t *c = can_cfg_profile(v->ch);
    if (!v->ring || !c->evt_ok || v->on) return false;
    // (laeuft noch eine Datei, stammt sie aus demselben Profil: Kanalwechsel ist waehrenddessen gesperrt)
    v->msg = c->evt_msg; v->sig = c->evt_sig;
    v->above = c->evt_above; v->below = c->evt_below;
    v->pre_s = c->evt_pre_s; v->post_s = c->evt_post_s; v->max_files = (uint32_t)c->evt_max_files;
    v->prof_desc = c->desc;
    if (!v->busy) {                          // Vorgeschichte erst ab jetzt (alte Ringinhalte ungueltig)
        taskENTER_CRITICAL(&s_mux);
        v->start_seq = v->head;
        taskEXIT_CRITICAL(&s_mux);
    }
    v->armed = false;                        // erst scharf, wenn Signal unter arm_below war
    v->files = 0; v->ignored = 0;
    v->on_gen++;
    v->on = true;
    ESP_LOGI(TAG, "EVT EIN CAN_%d: wartet auf Signal < %g %s, dann Event bei > %g %s, -%d s/+%d s, max. %" PRIu32
             " Dateien", v->ch, v->below, v->sig->unit, v->above, v->sig->unit, v->pre_s, v->post_s, v->max_files);
    return true;
}

void can_evt_set_enabled(bool on)
{
    if (on) {
        for (int i = 0; i < CAN_CH_COUNT; i++) if (in_scope(&s_ev[i])) evt_enable_one(&s_ev[i]);
    } else {
        for (int i = 0; i < CAN_CH_COUNT; i++) {
            evt_t *v = &s_ev[i];
            if (!v->on) continue;
            v->on = false;
            ESP_LOGI(TAG, "EVT AUS CAN_%d (%" PRIu32 " Dateien, %" PRIu32 " ignoriert)%s", v->ch, v->files, v->ignored,
                     v->busy ? " - laufende Datei wird noch fertig geschrieben" : "");
        }
    }
}

bool can_evt_get_enabled(void)
{
    for (int i = 0; i < CAN_CH_COUNT; i++) if (s_ev[i].on) return true;
    return false;
}

// EVT einschaltbar: mindestens ein beteiligter Kanal hat Ring + gueltiges [event]
bool can_evt_available(void)
{
    for (int i = 0; i < CAN_CH_COUNT; i++)
        if (in_scope(&s_ev[i]) && s_ev[i].ring && can_cfg_profile(i)->evt_ok) return true;
    return false;
}

void can_evt_test_stats(uint32_t *autos, uint32_t *ign_busy, uint32_t *ign_max)
{
    *autos = s_et_auto; *ign_busy = s_et_ign_busy; *ign_max = s_et_ign_max;
}

// ---- Abnehmer des Kanals (can_ingest / can_ingest2): jeder Frame ----
void can_evt_on_frame(const can_trace_t *e)
{
    evt_t *v = &s_ev[e->ch];
    bool on = v->on;
    if (!v->ring || (!on && !v->busy)) return;  // aus und nichts in Arbeit -> keine Last

    uint32_t seq = v->head;                   // nur dieser Task schreibt head
    v->ring[seq & RING_MASK] = *e;
    taskENTER_CRITICAL(&s_mux);               // Eintrag erst danach sichtbar (Barriere)
    v->head = seq + 1;
    taskEXIT_CRITICAL(&s_mux);

#if CT_EVT_TEST
    // Testversion B (can_evt_test.h): automatische Events nach Frame-Zeitstempel, gemischte Abstaende
    if (on) {
        if (v->et_gen != v->on_gen) {             // EVT neu eingeschaltet -> Takt neu, erstes Event nach 70 s
            v->et_gen = v->on_gen;
            v->et_next_us = e->ts_us + (int64_t)ET_FIRST_S * 1000000;
        }
        if (e->ts_us >= v->et_next_us) {
            uint32_t r = esp_random() % 100;
            int64_t  span_ms = r < 60 ? 50000 + esp_random() % 20001 :      // 50..70 s
                               r < 80 ? 20000 + esp_random() % 10001 :      // 20..30 s (Ueberlappung)
                                         5000 + esp_random() % 10001;       //  5..15 s (waehrend Schreiben)
            v->et_next_us = e->ts_us + span_ms * 1000;
            s_et_auto++;
            if (v->busy)                         { s_et_ign_busy++; v->ignored++; }
            else if (v->files >= v->max_files)   { s_et_ign_max++;  v->ignored++; }
            else {
                v->trig_seq = seq; v->trig_ts = e->ts_us; v->trig_raw = 0; v->trig_auto = true;
                v->disp_end_ts = 0;
                taskENTER_CRITICAL(&s_mux);
                v->busy = true;
                taskEXIT_CRITICAL(&s_mux);
                return;
            }
        }
    }
#endif

    if (!on || !v->sig || e->id != v->msg->id || e->ext != v->msg->ext) return;
    int64_t raw;
    if (!dbc_raw(v->sig, e->data, e->len, &raw) || sig_invalid(v->sig, raw)) return;
    double val = (double)raw * v->sig->factor + v->sig->offset;

    if (val < v->below) { v->armed = true; return; }
    if (val > v->above && v->armed) {
        v->armed = false;                     // naechstes Event erst nach erneutem Unterschreiten
        if (v->busy || v->files >= v->max_files) { v->ignored++; return; }
        v->trig_seq = seq; v->trig_ts = e->ts_us; v->trig_raw = raw; v->trig_auto = false;
        v->disp_end_ts = 0;
        taskENTER_CRITICAL(&s_mux);           // Event-Daten vor busy sichtbar
        v->busy = true;
        taskEXIT_CRITICAL(&s_mux);
    }
}

// ---- logger_task ----
static void finish(evt_t *v, bool ok, const char *why)
{
    bool wok = v->w.fd >= 0;
    if (wok && !ok) {
        char t[96];
        int n = snprintf(t, sizeof(t), "# ABORTED: %s\n", why);
        if (n > (int)sizeof(t) - 1) n = sizeof(t) - 1;
        if (n > 0) wok = sdw_put(&v->w, t, (size_t)n);
    }
    if (wok) wok = sdw_flush(&v->w) && fsync(v->w.fd) == 0;
    if (v->w.fd >= 0) { wok = (close(v->w.fd) == 0) && wok; v->w.fd = -1; }
    v->w.fill = 0;
    if (wok && rename(v->tmp, v->csv) == 0) {
        v->files++;
        ESP_LOGI(TAG, "%s geschrieben: %" PRIu32 " Frames, t %.3f..%.3f s (Event %.3f s)%s%s, Stack-Reserve %u B",
                 v->name, v->lines, v->first_ts / 1e6, v->last_ts / 1e6, v->trig_ts / 1e6,
                 ok ? "" : " - ABGEBROCHEN: ", ok ? "" : why,
                 (unsigned)uxTaskGetStackHighWaterMark(NULL));
    } else {
        int en = v->w.last_err ? v->w.last_err : errno;
        ESP_LOGE(TAG, "%s: Schreibfehler auf SD (%s) -> EVT aus", v->name, strerror(en));
        ct_err_add(CT_ERR_EVT, en, "%s: closing failed (%s), EVT off", v->name, en == -1 ? "0 bytes" : strerror(en));
        v->on = false;                         // Button faellt zurueck (wie bei REC), wenn kein Kanal mehr an
    }
    if (!ok) ct_err_add(CT_ERR_EVT, 0, "%s aborted: %s", v->name, why);
    taskENTER_CRITICAL(&s_mux);
    v->busy = false;
    taskEXIT_CRITICAL(&s_mux);
}

static bool open_file(evt_t *v)
{
    if (!can_log_sd_mount()) return false;
    int i;
    for (i = 1; i < 10000; i++) {            // 8.3-Name (FATFS ohne lange Dateinamen)
        snprintf(v->csv, sizeof(v->csv), "%s/E%d_%04d.CSV", BSP_SD_MOUNT_POINT, v->ch, i);
        struct stat st;
        if (stat(v->csv, &st) != 0) break;
    }
    if (i >= 10000) return false;
    snprintf(v->tmp, sizeof(v->tmp), "%s/E%d_%04d.TMP", BSP_SD_MOUNT_POINT, v->ch, i);
    snprintf(v->name, sizeof(v->name), "E%d_%04d.CSV", v->ch, i);
    int fd = open(v->tmp, O_WRONLY | O_CREAT | O_TRUNC, 0666);
    if (fd < 0) return false;
    v->w.fd = fd; v->w.fill = 0; v->w.bytes = 0;
    char val[48];
    dbc_format(v->sig, v->trig_raw, val, sizeof(val));
    char uhr[40];                                    // 09.12.2026: Uhrzeit des Triggers (NTP)
    const char *q = can_time_format(v->trig_ts, uhr, sizeof(uhr));
    static char hdr[640];                            // static: nur logger_task (Stack schonen)
    int n = snprintf(hdr, sizeof(hdr),
                     "# Event %s%s%s.%s > %g %s (armed below %g %s): trigger t=%.6f s, value %s, window -%d s/+%d s"
                     ", time %s (%s), timestamps %s, channel %s, %s, %s\n",
                     CT_DUAL_TEST ? "[DUAL TEST] " : "",          // 16.12.2026: Zweikanal-Testfirmware
                     v->trig_auto ? "[EVT TEST auto] " : "", v->msg->name, v->sig->name, v->above, v->sig->unit,
                     v->below, v->sig->unit, v->trig_ts / 1e6, val, v->pre_s, v->post_s, uhr, q ? q : "no NTP",
                     can_tracer_ts_desc(), can_tracer_channel_name(v->ch), can_fw_desc(), v->prof_desc);
    if (n < 0) n = 0;
    if (n > (int)sizeof(hdr) - 2) { n = sizeof(hdr) - 2; hdr[n++] = '\n'; }   // (gekuerzt, Zeile bleibt ganz)
    static const char kopf[] = "time_s;id;fmt;dlc;data\n";
    if (!sdw_put(&v->w, hdr, (size_t)n) || !sdw_put(&v->w, kopf, sizeof(kopf) - 1)) {
        close(v->w.fd); v->w.fd = -1; v->w.fill = 0;
        return false;
    }
    return true;
}

static void service_one(evt_t *v)
{
    if (v->ignored != v->logged_ign) {
        if (v->ignored > v->logged_ign)
            ESP_LOGW(TAG, "CAN_%d: Event ignoriert (%s) - %" PRIu32 " ignoriert seit EIN", v->ch,
                     v->files >= v->max_files ? "Obergrenze erreicht" : "Datei in Arbeit", v->ignored);
        v->logged_ign = v->ignored;
    }
    if (v->armed != v->logged_armed) {
        v->logged_armed = v->armed;
        if (v->logged_armed && v->on && !v->busy) ESP_LOGI(TAG, "EVT scharf (CAN_%d)", v->ch);
    }
    if (!v->busy) return;

    if (v->w.fd < 0) {                        // neues Event: Datei anlegen, Startpunkt suchen
        v->end_ts = v->trig_ts + (int64_t)v->post_s * 1000000;
        v->disp_end_ts = v->end_ts;
        v->w.last_err = 0;
        errno = 0;
        if (!open_file(v)) {
            int en = v->w.last_err ? v->w.last_err : errno;
            ESP_LOGE(TAG, "Event-Datei CAN_%d nicht anlegbar (Karte fehlt/voll?) -> EVT aus", v->ch);
            ct_err_add(CT_ERR_EVT, en, "EVT CAN_%d: cannot create event file (%s), EVT off", v->ch,
                       en == -1 ? "0 bytes" : en ? strerror(en) : "no free name or card");
            v->on = false;
            taskENTER_CRITICAL(&s_mux); v->busy = false; taskEXIT_CRITICAL(&s_mux);
            return;
        }
        ESP_LOGI(TAG, "EVENT bei t=%.3f s -> %s (Nachlauf %d s)", v->trig_ts / 1e6, v->name, v->post_s);
        uint32_t head = head_get(v);
        int64_t  t0   = v->trig_ts - (int64_t)v->pre_s * 1000000;
        uint32_t c    = v->trig_seq;
        while (c != v->start_seq && (uint32_t)(head - (c - 1)) < RING_N - RING_GUARD &&
               v->ring[(c - 1) & RING_MASK].ts_us >= t0)
            c--;
        v->cur = c; v->lines = 0; v->first_ts = 0; v->last_ts = 0;
    }

    static char line[256];                    // nur logger_task
    for (int n = 0; n < WRITE_CHUNK; n++) {
        uint32_t head = head_get(v);
        if (v->cur == head) break;            // eingeholt -> auf neue Frames warten
        if ((uint32_t)(head - v->cur) >= RING_N - RING_GUARD) { finish(v, false, "ring buffer overflow (SD too slow?)"); return; }
        can_trace_t e = v->ring[v->cur & RING_MASK];
        if ((uint32_t)(head_get(v) - v->cur) >= RING_N - RING_GUARD) { finish(v, false, "ring buffer overflow (SD too slow?)"); return; }
        if (e.ts_us > v->end_ts) { finish(v, true, NULL); return; }

        // gleiches Zeilenformat wie die REC-Datei: gemeinsame Funktion (can_sdw.c)
        // 10.12.2026: Verluste vor dem Empfang (Warteschlange/Chip-FIFO) auch hier als "# LOSS:"-Zeile -
        // sie fehlen im Ring genauso wie im REC-Trace (Markierung steckt im Frame selbst).
        // Warteschlangen-Verlust beim ersten Frame der Datei nicht: er laege VOR dem Fenster. (FIFO-Vermerk
        // schon: die Luecke liegt in den folgenden <= 28 Zeilen.)
        // 15.12.2026: Umschaltung Aktiv-Modus als "# MODE:"-Zeile davor (gleicher Wortlaut wie im REC-Trace).
        uint32_t lq = v->lines ? e.lost_q : 0;
        int L = can_fmt_mode(line, sizeof(line), e.mode_ev, e.mode_multi);
        if (L > 0) L = sdw_put(&v->w, line, (size_t)L) ? 0 : -1;
        if (L == 0 && (lq || e.lost_hw)) {
            L = can_fmt_lost(line, sizeof(line), lq, e.lost_hw);
            if (L > 0) L = sdw_put(&v->w, line, (size_t)L) ? 0 : -1;
        }
        if (L >= 0) L = can_fmt_line(line, sizeof(line), &e);
        if (L < 0 || !sdw_put(&v->w, line, (size_t)L)) {
            int en = v->w.last_err ? v->w.last_err : errno;
            ESP_LOGE(TAG, "%s: Schreibfehler auf SD (%s) -> EVT aus", v->name, strerror(en));
            ct_err_add(CT_ERR_EVT, en, "%s: write failed (%s), EVT off", v->name, en == -1 ? "0 bytes" : strerror(en));
            close(v->w.fd); v->w.fd = -1; v->w.fill = 0; v->on = false;
            taskENTER_CRITICAL(&s_mux); v->busy = false; taskEXIT_CRITICAL(&s_mux);
            return;
        }
        if (!v->lines) v->first_ts = e.ts_us;
        v->last_ts = e.ts_us;
        v->lines++; v->cur++;
    }
    // Bus still (keine Frames nach dem Fenster): nach Fensterende trotzdem abschliessen
    if (v->cur == head_get(v) && esp_timer_get_time() > v->end_ts + 300000) finish(v, true, NULL);
}

void can_evt_service(void)
{
    for (int i = 0; i < CAN_CH_COUNT; i++) if (s_ev[i].ring) service_one(&s_ev[i]);
}

static void status_one(const evt_t *v, can_evt_status_t *st)
{
    memset(st, 0, sizeof(*st));
    st->avail   = v->ring && can_cfg_profile(v->ch)->evt_ok && in_scope(v);
    st->on      = v->on;
    st->armed   = v->armed;
    st->busy    = v->busy;
    st->files   = v->files;
    st->ignored = v->ignored;
    st->full    = v->files >= v->max_files;
    int64_t end = v->disp_end_ts;
    if (st->busy) {
        int64_t left_us = end ? end - esp_timer_get_time() : (int64_t)v->post_s * 1000000;
        st->left_s = left_us > 0 ? (int)((left_us + 999999) / 1000000) : 0;   // aufgerundet
    }
    strlcpy(st->name, v->name, sizeof(st->name));
}

void can_evt_get_status_ch(int ch, can_evt_status_t *st)
{
    status_one(&s_ev[ch & 1], st);
}

// Zusammengefasst fuer Knopf/Statuszeile: an/busy = irgendein Kanal, scharf/voll = alle eingeschalteten,
// Dateien/ignoriert = Summe, Name/Restzeit = laufendes Event (sonst zuletzt geschriebene Datei)
void can_evt_get_status(can_evt_status_t *st)
{
    can_evt_status_t s[CAN_CH_COUNT];
    for (int i = 0; i < CAN_CH_COUNT; i++) status_one(&s_ev[i], &s[i]);
    memset(st, 0, sizeof(*st));
    bool all_armed = true, all_full = true;
    int n_on = 0;
    for (int i = 0; i < CAN_CH_COUNT; i++) {
        st->avail |= s[i].avail;
        st->busy  |= s[i].busy;
        st->files += s[i].files;
        st->ignored += s[i].ignored;
        if (s[i].on) { n_on++; all_armed &= s[i].armed; all_full &= s[i].full; }
        if (s[i].busy && s[i].left_s >= st->left_s) { st->left_s = s[i].left_s; strlcpy(st->name, s[i].name, sizeof(st->name)); }
    }
    st->on    = n_on > 0;
    st->armed = n_on > 0 && all_armed;
    st->full  = n_on > 0 && all_full;
    if (!st->busy) {                          // keine laufende Datei: Name des gewaehlten Kanals
        int ch = can_tracer_get_channel() & 1;
        strlcpy(st->name, s[ch].name[0] ? s[ch].name : s[1 - ch].name, sizeof(st->name));
    }
}
