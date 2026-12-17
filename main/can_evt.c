// Event-Trace (Konzept: KONZEPT_EVENT_TRACE.md)
//
// Ablauf:
//  - ingest_task legt bei EVT EIN jeden Frame in einen Ringpuffer (PSRAM, feste Eintragsgroesse,
//    Aeltestes wird ueberschrieben) und prueft das Triggersignal (Flanke mit Hysterese).
//  - Bei einem Event schreibt logger_task (can_evt_service) die Frames ab Event-pre_s
//    schrittweise in EVT_dddd.TMP und folgt dabei dem Ring bis Event+post_s. Danach
//    Umbenennen in EVT_dddd.CSV -> unvollstaendige Dateien sind nie als .CSV sichtbar.
//  - Ein Event waehrend einer laufenden Datei wird ignoriert (nur gezaehlt).
// Interner RAM: nur Statusvariablen. Kein eigener Task.
#include "can_evt.h"
#include "can_cfg.h"              // 11.12.2026: Trigger aus [event] des aktiven Profils (SD-Karte)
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

// 65536 Frames x 80 B = 5,2 MB PSRAM. Reicht bei heute ~920 Frames/s fuer ~70 s,
// bei 100 % Buslast (~4500 Frames/s) noch fuer ~14 s (> pre_s + Schreibverzug; pre_s max. 30 s).
#define RING_N       65536u                 // Zweierpotenz
#define RING_MASK    (RING_N - 1)
#define RING_GUARD   512u                   // Abstand zum Schreibkopf, ab dem ein Eintrag als ueberholt gilt
#define WRITE_CHUNK  1500                   // Zeilen je Service-Aufruf (logger_task bleibt reaktiv)

static can_trace_t      *s_ring;
static uint32_t          s_head;            // naechster Schreibplatz, monoton (nur ingest_task schreibt)
static uint32_t          s_start_seq;       // aeltester gueltiger Eintrag seit EVT EIN
static portMUX_TYPE      s_mux = portMUX_INITIALIZER_UNLOCKED;

// Trigger-Definition: bei EVT EIN aus dem aktiven Profil uebernommen (Profilwechsel ist bei EVT gesperrt)
static const dbc_msg_t  *s_msg;
static const dbc_sig_t  *s_sig;
static double            s_above, s_below;
static int               s_pre_s = 10, s_post_s = 10;
static uint32_t          s_max_files = 100;
static const char       *s_prof_desc = "";
static const char       *s_ch_desc = "";       // 14.12.2026: Kanal bei EVT EIN (danach gesperrt)

static volatile bool     s_on;              // Button
static volatile bool     s_armed;           // nur ingest_task schreibt (ausser beim Einschalten)
static volatile bool     s_busy;            // ingest setzt (Event), service loescht (fertig)
static volatile uint32_t s_files, s_ignored;
static volatile uint32_t s_on_gen;          // zaehlt jedes EVT EIN (Testversion B: Takt neu starten)
static bool              s_trig_auto;       // Testversion B: aktuelles Event automatisch ausgeloest
static volatile uint32_t s_et_auto, s_et_ign_busy, s_et_ign_max;   // Testversion B: Bilanz

// Event-Daten: von ingest_task VOR s_busy=true geschrieben, danach nur gelesen
static uint32_t          s_trig_seq;
static int64_t           s_trig_ts;
static int64_t           s_trig_raw;

// Schreiber (nur logger_task)
// 10.12.2026: vorher FILE* + 8-KB-stdio-Puffer -> durch die Kopfzeile lag jeder Block schief zur Sektor-
// grenze -> Einzelsektor-Schreiben (~0,5 MB/s, teilt sich die Logger-Task mit dem REC-Trace)
static sdw_t             s_w = { .fd = -1 };   // offene EVT_dddd.TMP: s_w.fd >= 0
static uint32_t          s_cur;
static int64_t           s_end_ts;
static uint32_t          s_lines;
static int64_t           s_first_ts, s_last_ts;
static char              s_tmp[64], s_csv[64];
static char              s_name[16];        // fuer Anzeige
static volatile int64_t  s_disp_end_ts;     // Nachlauf-Ende fuer Anzeige (0 = noch unbekannt)

static inline uint32_t head_get(void)
{
    taskENTER_CRITICAL(&s_mux);
    uint32_t h = s_head;
    taskEXIT_CRITICAL(&s_mux);
    return h;
}

static bool sig_invalid(const dbc_sig_t *s, int64_t raw)
{
    if ((s->flags & DBC_INV_ALLONES) && (uint64_t)raw == ((1ULL << s->len) - 1)) return true;
    if ((s->flags & DBC_INV_MAXPOS)  && raw == (int64_t)((1ULL << (s->len - 1)) - 1)) return true;
    return false;
}

bool can_evt_init(void)
{
    bool any = false;
    for (int p = 0; p < CAN_PROFILE_COUNT; p++) any |= can_cfg_profile(p)->evt_ok;
    if (!any) {
        ESP_LOGI(TAG, "kein Profil mit gueltigem [event] -> Event-Trace aus (kein Ringpuffer)");
        return false;
    }
    size_t before = heap_caps_get_free_size(MALLOC_CAP_SPIRAM);
    s_ring = heap_caps_malloc(RING_N * sizeof(can_trace_t), MALLOC_CAP_SPIRAM);
    // Dateipuffer: PSRAM, ausgerichtet (SD-DMA; NICHT newlib-malloc), siehe can_sdw.c
    if (!s_ring || !sdw_init(&s_w)) {
        ESP_LOGE(TAG, "kein PSRAM fuer Ringpuffer (%u KB) -> Event-Trace aus",
                 (unsigned)(RING_N * sizeof(can_trace_t) / 1024));
        heap_caps_free(s_ring); s_ring = NULL;
        return false;
    }
#if CT_EVT_TEST
    s_head = ET_HEAD_START;                  // Testversion B: 32-Bit-Ueberlauf ~71 s nach EVT EIN
#endif
    ESP_LOGI(TAG, "Event-Trace bereit: Ring %u Frames = %u KB PSRAM (PSRAM frei %u -> %u KB)",
             (unsigned)RING_N, (unsigned)(RING_N * sizeof(can_trace_t) / 1024),
             (unsigned)(before / 1024), (unsigned)(heap_caps_get_free_size(MALLOC_CAP_SPIRAM) / 1024));
    return true;
}

void can_evt_set_enabled(bool on)
{
    if (!s_ring || on == s_on) return;
    if (on) {
        const can_cfg_profile_t *c = can_cfg_profile(can_tracer_get_profile());
        if (!c->evt_ok) return;
        // (laeuft noch eine Datei, stammt sie aus demselben Profil: Profilwechsel ist waehrenddessen gesperrt)
        s_msg = c->evt_msg; s_sig = c->evt_sig;
        s_above = c->evt_above; s_below = c->evt_below;
        s_pre_s = c->evt_pre_s; s_post_s = c->evt_post_s; s_max_files = (uint32_t)c->evt_max_files;
        s_prof_desc = c->desc;
        s_ch_desc = can_tracer_channel_desc();   // Kanalwechsel ist bei EVT EIN/busy gesperrt
        if (!s_busy) {                       // Vorgeschichte erst ab jetzt (alte Ringinhalte ungueltig)
            taskENTER_CRITICAL(&s_mux);
            s_start_seq = s_head;
            taskEXIT_CRITICAL(&s_mux);
        }
        s_armed = false;                     // erst scharf, wenn Signal unter arm_below war
        s_files = 0; s_ignored = 0;
        s_on_gen++;
        s_on = true;
        ESP_LOGI(TAG, "EVT EIN: wartet auf Signal < %g %s, dann Event bei > %g %s, -%d s/+%d s, max. %" PRIu32 " Dateien",
                 s_below, s_sig->unit, s_above, s_sig->unit, s_pre_s, s_post_s, s_max_files);
    } else {
        s_on = false;
        ESP_LOGI(TAG, "EVT AUS (%" PRIu32 " Dateien, %" PRIu32 " ignoriert)%s", s_files, s_ignored,
                 s_busy ? " - laufende Datei wird noch fertig geschrieben" : "");
    }
}

bool can_evt_get_enabled(void) { return s_on; }

void can_evt_test_stats(uint32_t *autos, uint32_t *ign_busy, uint32_t *ign_max)
{
    *autos = s_et_auto; *ign_busy = s_et_ign_busy; *ign_max = s_et_ign_max;
}

// ---- ingest_task: jeder Frame ----
void can_evt_on_frame(const can_trace_t *e)
{
    bool on = s_on;
    if (!s_ring || (!on && !s_busy)) return;  // aus und nichts in Arbeit -> keine Last

    uint32_t seq = s_head;                    // nur dieser Task schreibt s_head
    s_ring[seq & RING_MASK] = *e;
    taskENTER_CRITICAL(&s_mux);               // Eintrag erst danach sichtbar (Barriere)
    s_head = seq + 1;
    taskEXIT_CRITICAL(&s_mux);

#if CT_EVT_TEST
    // Testversion B (can_evt_test.h): automatische Events nach Frame-Zeitstempel, gemischte Abstaende
    static int64_t  et_next_us = 0;
    static uint32_t et_gen     = 0;
    if (on) {
        if (et_gen != s_on_gen) {                 // EVT neu eingeschaltet -> Takt neu, erstes Event nach 70 s
            et_gen = s_on_gen;
            et_next_us = e->ts_us + (int64_t)ET_FIRST_S * 1000000;
        }
        int64_t next_us = et_next_us;
        if (e->ts_us >= next_us) {
            uint32_t r = esp_random() % 100;
            int64_t  span_ms = r < 60 ? 50000 + esp_random() % 20001 :      // 50..70 s
                               r < 80 ? 20000 + esp_random() % 10001 :      // 20..30 s (Ueberlappung)
                                         5000 + esp_random() % 10001;       //  5..15 s (waehrend Schreiben)
            et_next_us = e->ts_us + span_ms * 1000;
            s_et_auto++;
            if (s_busy)                          { s_et_ign_busy++; s_ignored++; }
            else if (s_files >= s_max_files)     { s_et_ign_max++;  s_ignored++; }
            else {
                s_trig_seq = seq; s_trig_ts = e->ts_us; s_trig_raw = 0; s_trig_auto = true;
                s_disp_end_ts = 0;
                taskENTER_CRITICAL(&s_mux);
                s_busy = true;
                taskEXIT_CRITICAL(&s_mux);
                return;
            }
        }
    }
#endif

    if (!on || !s_sig || e->id != s_msg->id || e->ext != s_msg->ext) return;
    int64_t raw;
    if (!dbc_raw(s_sig, e->data, e->len, &raw) || sig_invalid(s_sig, raw)) return;
    double v = (double)raw * s_sig->factor + s_sig->offset;

    if (v < s_below) { s_armed = true; return; }
    if (v > s_above && s_armed) {
        s_armed = false;                      // naechstes Event erst nach erneutem Unterschreiten
        if (s_busy || s_files >= s_max_files) { s_ignored++; return; }
        s_trig_seq = seq; s_trig_ts = e->ts_us; s_trig_raw = raw; s_trig_auto = false;
        s_disp_end_ts = 0;
        taskENTER_CRITICAL(&s_mux);           // Event-Daten vor s_busy sichtbar
        s_busy = true;
        taskEXIT_CRITICAL(&s_mux);
    }
}

// ---- logger_task ----
static void finish(bool ok, const char *why)
{
    bool wok = s_w.fd >= 0;
    if (wok && !ok) {
        char t[96];
        int n = snprintf(t, sizeof(t), "# ABORTED: %s\n", why);
        if (n > (int)sizeof(t) - 1) n = sizeof(t) - 1;
        if (n > 0) wok = sdw_put(&s_w, t, (size_t)n);
    }
    if (wok) wok = sdw_flush(&s_w) && fsync(s_w.fd) == 0;
    if (s_w.fd >= 0) { wok = (close(s_w.fd) == 0) && wok; s_w.fd = -1; }
    s_w.fill = 0;
    if (wok && rename(s_tmp, s_csv) == 0) {
        s_files++;
        ESP_LOGI(TAG, "%s geschrieben: %" PRIu32 " Frames, t %.3f..%.3f s (Event %.3f s)%s%s, Stack-Reserve %u B",
                 s_name, s_lines, s_first_ts / 1e6, s_last_ts / 1e6, s_trig_ts / 1e6,
                 ok ? "" : " - ABGEBROCHEN: ", ok ? "" : why,
                 (unsigned)uxTaskGetStackHighWaterMark(NULL));
    } else {
        int en = s_w.last_err ? s_w.last_err : errno;
        ESP_LOGE(TAG, "%s: Schreibfehler auf SD (%s) -> EVT aus", s_name, strerror(en));
        ct_err_add(CT_ERR_EVT, en, "%s: closing failed (%s), EVT off", s_name, en == -1 ? "0 bytes" : strerror(en));
        s_on = false;                          // Button faellt zurueck (wie bei REC)
    }
    if (!ok) ct_err_add(CT_ERR_EVT, 0, "%s aborted: %s", s_name, why);
    taskENTER_CRITICAL(&s_mux);
    s_busy = false;
    taskEXIT_CRITICAL(&s_mux);
}

static bool open_file(void)
{
    if (!can_log_sd_mount()) return false;
    int i;
    for (i = 1; i < 10000; i++) {            // 8.3-Name (FATFS ohne lange Dateinamen)
        snprintf(s_csv, sizeof(s_csv), "%s/EVT_%04d.CSV", BSP_SD_MOUNT_POINT, i);
        struct stat st;
        if (stat(s_csv, &st) != 0) break;
    }
    if (i >= 10000) return false;
    snprintf(s_tmp, sizeof(s_tmp), "%s/EVT_%04d.TMP", BSP_SD_MOUNT_POINT, i);
    snprintf(s_name, sizeof(s_name), "EVT_%04d.CSV", i);
    int fd = open(s_tmp, O_WRONLY | O_CREAT | O_TRUNC, 0666);
    if (fd < 0) return false;
    s_w.fd = fd; s_w.fill = 0; s_w.bytes = 0;
    char val[48];
    dbc_format(s_sig, s_trig_raw, val, sizeof(val));
    char uhr[40];                                    // 09.12.2026: Uhrzeit des Triggers (NTP)
    const char *q = can_time_format(s_trig_ts, uhr, sizeof(uhr));
    static char hdr[640];                            // static: logger_task-Stack schonen (nur diese Task)
    int n = snprintf(hdr, sizeof(hdr),
                     "# Event %s%s%s.%s > %g %s (armed below %g %s): trigger t=%.6f s, value %s, window -%d s/+%d s"
                     ", time %s (%s), timestamps %s, channel %s, %s, %s\n",
                     CT_DUAL_TEST ? "[DUAL TEST] " : "",          // 16.12.2026: Zweikanal-Testfirmware
                     s_trig_auto ? "[EVT TEST auto] " : "", s_msg->name, s_sig->name, s_above, s_sig->unit, s_below, s_sig->unit,
                     s_trig_ts / 1e6, val, s_pre_s, s_post_s, uhr, q ? q : "no NTP", can_tracer_ts_desc(),
                     s_ch_desc, can_fw_desc(), s_prof_desc);   // 16.12.2026: + Firmware-Angabe
    if (n < 0) n = 0;
    if (n > (int)sizeof(hdr) - 2) { n = sizeof(hdr) - 2; hdr[n++] = '\n'; }   // (gekuerzt, Zeile bleibt ganz)
    static const char kopf[] = "time_s;id;fmt;dlc;data\n";
    if (!sdw_put(&s_w, hdr, (size_t)n) || !sdw_put(&s_w, kopf, sizeof(kopf) - 1)) {
        close(s_w.fd); s_w.fd = -1; s_w.fill = 0;
        return false;
    }
    return true;
}

void can_evt_service(void)
{
    static uint32_t logged_ign = 0;
    static bool     logged_armed = false;
    if (s_ignored != logged_ign) {
        if (s_ignored > logged_ign)
            ESP_LOGW(TAG, "Event ignoriert (%s) - %" PRIu32 " ignoriert seit EIN",
                     s_files >= s_max_files ? "Obergrenze erreicht" : "Datei in Arbeit", s_ignored);
        logged_ign = s_ignored;
    }
    if (s_armed != logged_armed) {
        logged_armed = s_armed;
        if (logged_armed && s_on && !s_busy) ESP_LOGI(TAG, "EVT scharf");
    }
    if (!s_busy) return;

    if (s_w.fd < 0) {                         // neues Event: Datei anlegen, Startpunkt suchen
        s_end_ts = s_trig_ts + (int64_t)s_post_s * 1000000;
        s_disp_end_ts = s_end_ts;
        s_w.last_err = 0;
        errno = 0;
        if (!open_file()) {
            int en = s_w.last_err ? s_w.last_err : errno;
            ESP_LOGE(TAG, "Event-Datei nicht anlegbar (Karte fehlt/voll?) -> EVT aus");
            ct_err_add(CT_ERR_EVT, en, "EVT: cannot create event file (%s), EVT off",
                       en == -1 ? "0 bytes" : en ? strerror(en) : "no free name or card");
            s_on = false;
            taskENTER_CRITICAL(&s_mux); s_busy = false; taskEXIT_CRITICAL(&s_mux);
            return;
        }
        ESP_LOGI(TAG, "EVENT bei t=%.3f s -> %s (Nachlauf %d s)", s_trig_ts / 1e6, s_name, s_post_s);
        uint32_t head = head_get();
        int64_t  t0   = s_trig_ts - (int64_t)s_pre_s * 1000000;
        uint32_t c    = s_trig_seq;
        while (c != s_start_seq && (uint32_t)(head - (c - 1)) < RING_N - RING_GUARD &&
               s_ring[(c - 1) & RING_MASK].ts_us >= t0)
            c--;
        s_cur = c; s_lines = 0; s_first_ts = 0; s_last_ts = 0;
    }

    static char line[256];
    for (int n = 0; n < WRITE_CHUNK; n++) {
        uint32_t head = head_get();
        if (s_cur == head) break;            // eingeholt -> auf neue Frames warten
        if ((uint32_t)(head - s_cur) >= RING_N - RING_GUARD) { finish(false, "ring buffer overflow (SD too slow?)"); return; }
        can_trace_t e = s_ring[s_cur & RING_MASK];
        if ((uint32_t)(head_get() - s_cur) >= RING_N - RING_GUARD) { finish(false, "ring buffer overflow (SD too slow?)"); return; }
        if (e.ts_us > s_end_ts) { finish(true, NULL); return; }

        // gleiches Zeilenformat wie CAN_dddd.CSV: gemeinsame Funktion (can_sdw.c)
        // 10.12.2026: Verluste vor dem Empfang (Warteschlange/Chip-FIFO) auch hier als "# VERLUST:"-Zeile -
        // sie fehlen im Ring genauso wie im REC-Trace (Markierung steckt im Frame selbst).
        // Warteschlangen-Verlust beim ersten Frame der Datei nicht: er laege VOR dem Fenster. (FIFO-Vermerk
        // schon: die Luecke liegt in den folgenden <= 28 Zeilen.)
        // 15.12.2026: Umschaltung Aktiv-Modus als "# MODE:"-Zeile davor (gleicher Wortlaut wie im REC-Trace).
        uint32_t lq = s_lines ? e.lost_q : 0;
        int L = can_fmt_mode(line, sizeof(line), e.mode_ev, e.mode_multi);
        if (L > 0) L = sdw_put(&s_w, line, (size_t)L) ? 0 : -1;
        if (L == 0 && (lq || e.lost_hw)) {
            L = can_fmt_lost(line, sizeof(line), lq, e.lost_hw);
            if (L > 0) L = sdw_put(&s_w, line, (size_t)L) ? 0 : -1;
        }
        if (L >= 0) L = can_fmt_line(line, sizeof(line), &e);
        if (L < 0 || !sdw_put(&s_w, line, (size_t)L)) {
            int en = s_w.last_err ? s_w.last_err : errno;
            ESP_LOGE(TAG, "%s: Schreibfehler auf SD (%s) -> EVT aus", s_name, strerror(en));
            ct_err_add(CT_ERR_EVT, en, "%s: write failed (%s), EVT off", s_name, en == -1 ? "0 bytes" : strerror(en));
            close(s_w.fd); s_w.fd = -1; s_w.fill = 0; s_on = false;
            taskENTER_CRITICAL(&s_mux); s_busy = false; taskEXIT_CRITICAL(&s_mux);
            return;
        }
        if (!s_lines) s_first_ts = e.ts_us;
        s_last_ts = e.ts_us;
        s_lines++; s_cur++;
    }
    // Bus still (keine Frames nach dem Fenster): nach Fensterende trotzdem abschliessen
    if (s_cur == head_get() && esp_timer_get_time() > s_end_ts + 300000) finish(true, NULL);
}

void can_evt_get_status(can_evt_status_t *st)
{
    memset(st, 0, sizeof(*st));
    st->avail   = s_ring && can_cfg_profile(can_tracer_get_profile())->evt_ok;
    st->on      = s_on;
    st->armed   = s_armed;
    st->busy    = s_busy;
    st->files   = s_files;
    st->ignored = s_ignored;
    st->full    = s_files >= s_max_files;
    int64_t end = s_disp_end_ts;
    if (st->busy) {
        int64_t left_us = end ? end - esp_timer_get_time() : (int64_t)s_post_s * 1000000;
        st->left_s = left_us > 0 ? (int)((left_us + 999999) / 1000000) : 0;   // aufgerundet
    }
    strlcpy(st->name, s_name, sizeof(st->name));
}
