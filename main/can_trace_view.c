#include "can_trace_view.h"
#include "can_tracer.h"
#include "can_errlog.h"
#include "can_dbc.h"
#include "can_wifi.h"
#include "can_evt.h"
#include "can_cfg.h"              // 11.12.2026: Profile/DBC/EVT/Aktiv von der SD-Karte
#include "can_time.h"
#include "can_sdw.h"              // gemeinsamer SD-Schreibweg + Zeilenformat (REC + EVT)
#include "can_vt.h"               // nur Verlust-Testfirmware (CT_VERLUST_TEST), sonst leer
#include "can_evt_test.h"         // nur EVT-Testfirmware (CT_EVT_TEST), sonst leer
#include "can_flood_test.h"       // nur Flut-Testfirmware (CT_FLOOD_TEST), sonst leer
#include "lvgl.h"
#include "bsp/esp-bsp.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/semphr.h"
#include "freertos/stream_buffer.h"
#include "esp_timer.h"
#include "esp_heap_caps.h"
#include "esp_log.h"
#include <string.h>
#include <stdio.h>
#include <sys/stat.h>
#include <dirent.h>
#include <unistd.h>
#include <fcntl.h>
#include "sdkconfig.h"
#include "esp_vfs_fat.h"
#include <inttypes.h>
#include <errno.h>
#include <assert.h>

#define MAX_IDS  128       // so viele unterschiedliche CAN-IDs zeigen wir
#define CHG_HOLD 10        // "Nachgluehen" geaenderter Bytes in Render-Ticks (10 = ~1 s)
#define INGEST_SLICE_US 100000   // can_ingest gibt nach 100 ms Dauerarbeit 1 Tick ab (Leerlauf-Task Kern 0)

typedef struct {
    uint32_t id; bool ext; bool fd;
    uint8_t  len; uint8_t data[64];
    uint8_t  hold[64];         // >0 = Byte kuerzlich geaendert -> orange
    uint64_t count;            // 10.12.2026: 64 Bit; nur unter s_model_mtx
    int64_t  last_ts, dt_us;   // Zykluszeit
} id_row_t;

static id_row_t         *s_model;   // MAX_IDS Zeilen, 20 KB in PSRAM (interner RAM: Display-DMA + WLAN)
static int               s_n_ids = 0;
static SemaphoreHandle_t s_model_mtx;
static volatile bool     s_frozen = false;
static uint64_t          s_total_rx = 0;   // alle empfangenen Frames (fuer Msg/s); nur unter s_model_mtx

static lv_obj_t *s_table;
static lv_obj_t *s_stats;
static lv_obj_t *s_logbtn;
static lv_obj_t *s_logbtn_lbl;
static lv_obj_t *s_profbtn;
static lv_obj_t *s_profbtn_lbl;
static lv_obj_t *s_chbtn;          // Kanal CAN 0 / CAN 1
static lv_obj_t *s_chbtn_lbl;
static lv_obj_t *s_actbtn;
static lv_obj_t *s_actbtn_lbl;
static lv_obj_t *s_physbtn_lbl;
static lv_obj_t *s_wifibtn;
static lv_obj_t *s_wifibtn_lbl;
static lv_obj_t *s_evtbtn;
static lv_obj_t *s_evtbtn_lbl;
static volatile bool s_phys = true;        // Daten-Spalte: true = DBC-Werte (wenn das Profil eine DBC hat), false = Hex

// ---- SD-Logging (entkoppelt ueber PSRAM-Stream-Buffer + Logger-Task) ----
// 10.12.2026: 128 KB -> 8 MB. SD-Karte stockt gelegentlich (gemessen bis 2,2 s, Karten-GC); 128 KB
// ueberbrueckten bei dichtem CAN-FD-Bus (~300 KB/s) nur ~0,4 s, 8 MB ~27 s. Prioritaet: Trace
// lueckenlos vor Bildrate. PSRAM hatte ~25 MB frei.
#if CT_VERLUST_TEST
#define LOG_SB_SIZE  VT_SB_SIZE             // Verlust-Test: absichtlich zu klein (can_vt.h)
#else
#define LOG_SB_SIZE  (8u * 1024u * 1024u)
#endif
static StreamBufferHandle_t s_log_sb   = NULL;
static volatile uint32_t s_log_sb_max  = 0;       // hoechster Fuellstand in der laufenden Aufnahme [B]
static volatile bool     s_want_log    = false;   // Button-Wunsch
static volatile bool     s_logging     = false;   // tatsaechlich aktiv
// 10.12.2026: Frame-Zeilen seit REC-Start, 64 Bit (32 Bit: Ueberlauf nach ~54 Tagen bei 917/s -> falsche
// Abschlusszeile). Schreiber nur logger_task; Zugriff aus anderen Tasks nur ueber log_lines_get()
// (64-Bit-Zugriff auf dem 32-Bit-Kern nicht atomar). VERLUST-/Kommentarzeilen zaehlen NICHT mit.
static volatile uint64_t s_log_lines   = 0;
static portMUX_TYPE      s_cnt_mux     = portMUX_INITIALIZER_UNLOCKED;
static uint64_t log_lines_get(void)
{
    taskENTER_CRITICAL(&s_cnt_mux);
    uint64_t v = s_log_lines;
    taskEXIT_CRITICAL(&s_cnt_mux);
    return v;
}
static void log_lines_set(uint64_t v)
{
    taskENTER_CRITICAL(&s_cnt_mux);
    s_log_lines = v;
    taskEXIT_CRITICAL(&s_cnt_mux);
}
static volatile uint32_t s_log_drops   = 0;       // Stream-Buffer voll
static volatile uint32_t s_log_wr_err  = 0;       // Schreibfehler seit Start (Aufnahme bricht dann ab)
static volatile uint32_t s_log_max_wr_ms   = 0;   // laengste fwrite(+fsync)-Dauer seit Start
static volatile uint32_t s_log_max_wr_at_s = 0;   // ... bei Uptime [s]
static char              s_log_path[80];
// 09.12.2026: automatischer Dateiwechsel. FAT32 erlaubt max. 4 GB je Datei (Nachtlauf: 38 KB/s ->
// nach ~31 h Schreibfehler + REC-Abbruch). Ab LOG_ROTATE_BYTES wird an einer Zeilengrenze nahtlos
// in die naechste freie CAN_xxxx.CSV gewechselt (Stream-Buffer puffert waehrenddessen).
#if CT_EVT_TEST
#define LOG_ROTATE_BYTES  (16u * 1024u * 1024u)     // EVT-Test: viele Dateiwechsel (~alle 7 min), can_evt_test.h
#else
#define LOG_ROTATE_BYTES  (1024u * 1024u * 1024u)   // 1 GiB
#endif
static sdw_t              s_lw = { .fd = -1 };      // Schreiber der Aufnahmedatei (s_lw.bytes = Dateigroesse)
static volatile uint32_t  s_log_parts = 0;          // Dateiwechsel in dieser Aufnahme

// 11.12.2026: nachgereichte Uhrzeit. Hatte der Dateikopf noch keine NTP-Zeit (REC kurz nach dem Einschalten),
// formatiert logger_task sie, sobald NTP da ist, nach s_uhr_line; ingest_task setzt die Zeile EINMAL vor die
// naechste Frame-Zeile (gleicher Send -> nie zwischen VERLUST-Vermerk und zugehoeriger Zeile):
//   "# Time 2026-12-11 08:49:30.123 CET (NTP) at time_s=12.345678"   (bis 14.12.2026: "# Uhrzeit ... bei ...")
// Damit ist jede Zeile der Datei auf Uhrzeit umrechenbar. Uebergabe: logger schreibt Text, dann
// s_uhr_ready (release); ingest liest ready (acquire), sendet, setzt s_uhr_done.
static char               s_uhr_line[128];
static volatile bool      s_uhr_ready = false;     // Text liegt bereit (logger -> ingest)
static volatile bool      s_uhr_done  = true;      // Datei hat NTP-Uhrzeit (Kopf oder Nachtrag)

// 09.12.2026 SD-STRESSTEST (Diagnose: 64-Byte-Bloecke mit veraltetem Inhalt in CAN_0012).
// 1 = NUR TESTFIRMWARE: Knopf "Log" (Beschriftung SDT/TEST) schreibt statt CAN-Zeilen ein
// pruefbares Muster mit voller Geschwindigkeit nach SDT_xxxx.TXT - gleicher Schreibweg
// (fwrite, 8-KB-PSRAM-Dateipuffer, fsync alle 2 s, Dateiwechsel 1 GiB). Normalbetrieb: 0!
// 10.12.2026: nicht mehr hier umstellen - Testfirmware wird separat gebaut (Umgebungsvariable
// Build-Ordner build_sdt -> CT_SD_STRESS=1, siehe main/CMakeLists.txt; Variante haengt am Ordnernamen).
#ifndef CT_SD_STRESS
#define CT_SD_STRESS 0
#endif
#if CT_SD_STRESS
#define LOG_NAME_FMT "%s/SDT_%04d.TXT"
static uint32_t s_sdt_seq;                          // laufende Musterzeile (auch ueber Dateiwechsel)
static uint32_t s_sdt_rng = 0x12345678u;
static uint32_t sdt_rand(void)
{
    uint32_t x = s_sdt_rng; x ^= x << 13; x ^= x >> 17; x ^= x << 5;
    return s_sdt_rng = x;
}
// Zeile k = "%010u;" + n x Buchstabe('a'+k%26) + "\n", n = 8 + ((k*2654435761) mod 2^32 >> 26) % 48.
// Blockgroesse zufaellig wie beim echten Stream (dort: was seit dem letzten Lesen anfiel).
static size_t sdt_fill(char *b, size_t cap)
{
    size_t want = 1 + sdt_rand() % cap, r = 0;
    while (r + 72 <= cap) {
        uint32_t k = s_sdt_seq++;
        uint32_t n = 8 + ((k * 2654435761u) >> 26) % 48;
        int h = snprintf(b + r, cap - r, "%010" PRIu32 ";", k);
        memset(b + r + h, 'a' + (int)(k % 26), n);
        b[r + h + n] = '\n';
        r += h + n + 1;
        if (r >= want) break;
    }
    return r;
}
// 10.12.2026 Stufe 2 des Tests: Generator-Task schreibt das Muster mit FESTER Rate durch den
// Stream-Buffer (wie der echte Empfang), der Logger macht kuenstliche Schreibpausen (= SD-Stocken).
// Erfolgskriterium: log.drops = 0, sdt_check ohne Abweichung (ein verworfener Block faellt dort als
// Sprung in der Zeilennummer auf), sb_max zeigt die tatsaechliche Pufferauslastung.
#define SDT_RATE_KBS     300      // Erzeugungsrate (dichter CAN-FD-Bus ~300 KB/s)
#define SDT_PAUSE_EVERY_S 120     // alle ... s
#define SDT_PAUSE_S       10      // ... so lange nicht schreiben (300 KB/s x 10 s = 3 MB im Puffer)
static void sdt_gen_task(void *arg)
{
    static char gbuf[4096];
    const size_t per_tick = (size_t)SDT_RATE_KBS * 1024u / 100u;   // je 10 ms
    size_t debt = 0;
    TickType_t last = xTaskGetTickCount();
    for (;;) {
        vTaskDelayUntil(&last, pdMS_TO_TICKS(10));
        if (!s_logging) { debt = 0; continue; }
        debt += per_tick;
        while (debt > 0) {
            size_t r = sdt_fill(gbuf, debt < sizeof(gbuf) ? (debt < 80 ? 80 : debt) : sizeof(gbuf));
            if (r == 0) break;
            // nur ganze Bloecke (wie der Empfang nur ganze Zeilen); voll -> Block fehlt, Pruefer sieht Sprung
            if (xStreamBufferSpacesAvailable(s_log_sb) >= r) xStreamBufferSend(s_log_sb, gbuf, r, 0);
            else s_log_drops++;
            debt = r >= debt ? 0 : debt - r;
        }
    }
}
#else
#define LOG_NAME_FMT "%s/CAN_%04d.CSV"
#endif
static SemaphoreHandle_t s_sd_mtx      = NULL;    // SD-Einbindung (Logger + WLAN-Download)
static bool              s_sd_mounted  = false;

// SD-Belegung + Loeschen (alles im logger_task ausgefuehrt; UI setzt nur Anforderungen)
static volatile int32_t  s_sd_free_mb  = -1;      // -1 = unbekannt (Karte noch nicht eingebunden)
static volatile int32_t  s_sd_total_mb = -1;
static volatile int      s_sd_n_can    = -1, s_sd_n_evt = -1;
static volatile bool     s_sd_req_scan = false;   // Belegung/Dateien neu lesen (bindet Karte ein)
static volatile bool     s_sd_req_del  = false;   // alle Logdateien loeschen
static char              s_sd_msg[64]  = "";      // kurze Rueckmeldung fuer die Statuszeile
static volatile int64_t  s_sd_msg_until = 0;
static int               s_dl_count    = 0;       // laufende WLAN-Downloads (unter s_sd_mtx)
static bool              s_sd_deleting = false;   // Loeschen laeuft (unter s_sd_mtx)

// SD-Karte einbinden (einmalig, gesperrt). Mehrfachaufruf unschaedlich.
bool can_log_sd_mount(void)
{
    if (!s_sd_mtx) return false;
    xSemaphoreTake(s_sd_mtx, portMAX_DELAY);
    // 11.12.2026: can_cfg_load() bindet die Karte schon beim Start ein. Ein zweites bsp_sdcard_mount()
    // scheitert dann NICHT mit INVALID_STATE, sondern schon am belegten SD-LDO -> Karte galt als fehlend
    // (EVT-Datei nicht anlegbar, /api/logs leer). Deshalb die Einbindung beim Start uebernehmen.
    if (!s_sd_mounted && can_cfg_general()->sd_ok) s_sd_mounted = true;
    if (!s_sd_mounted) {
        esp_err_t e = bsp_sdcard_mount();
        s_sd_mounted = (e == ESP_OK || e == ESP_ERR_INVALID_STATE);   // INVALID_STATE = schon eingebunden
        if (!s_sd_mounted) {
            ESP_LOGW("canlog", "SD-Karte nicht einbindbar: %s", esp_err_to_name(e));
            ct_err_add(CT_ERR_SD, e, "SD card mount failed (%s)", esp_err_to_name(e));
        }
    }
    bool ok = s_sd_mounted;
    xSemaphoreGive(s_sd_mtx);
    return ok;
}

// WLAN-Download anmelden: false, solange gerade geloescht wird (FATFS ohne Dateisperre ->
// eine offene Datei darf nicht geloescht werden). Bei true spaeter can_log_dl_end() aufrufen.
bool can_log_dl_begin(void)
{
    if (!s_sd_mtx) return false;
    xSemaphoreTake(s_sd_mtx, portMAX_DELAY);
    bool ok = !s_sd_deleting;
    if (ok) s_dl_count++;
    xSemaphoreGive(s_sd_mtx);
    return ok;
}

void can_log_dl_end(void)
{
    xSemaphoreTake(s_sd_mtx, portMAX_DELAY);
    if (s_dl_count > 0) s_dl_count--;
    xSemaphoreGive(s_sd_mtx);
}

// Vom Tracer erzeugte Dateien: 1 = CAN_dddd.CSV, 2 = EVT_dddd.CSV, 3 = EVT_dddd.TMP, 0 = fremd
static int log_file_kind(const char *n)
{
    if (strlen(n) != 12) return 0;
    for (int i = 4; i < 8; i++) if (n[i] < '0' || n[i] > '9') return 0;
    if (strncmp(n, "CAN_", 4) == 0 && strcmp(n + 8, ".CSV") == 0) return 1;
    if (strncmp(n, "EVT_", 4) == 0 && strcmp(n + 8, ".CSV") == 0) return 2;
    if (strncmp(n, "EVT_", 4) == 0 && strcmp(n + 8, ".TMP") == 0) return 3;
    return 0;
}

static void sd_msg(const char *m)
{
    strlcpy(s_sd_msg, m, sizeof(s_sd_msg));
    s_sd_msg_until = esp_timer_get_time() + 8000000;   // 8 s in der Statuszeile
}

// Belegung + Dateizahl lesen (logger_task). Mit FSInfo schnell; nur eingebundene Karte.
static void sd_scan(void)
{
    if (!s_sd_mounted) return;
    uint64_t total = 0, free_b = 0;
    if (esp_vfs_fat_info(BSP_SD_MOUNT_POINT, &total, &free_b) == ESP_OK) {
        s_sd_total_mb = (int32_t)(total >> 20);
        s_sd_free_mb  = (int32_t)(free_b >> 20);
    }
    int nc = 0, ne = 0;
    DIR *d = opendir(BSP_SD_MOUNT_POINT);
    if (d) {
        struct dirent *e;
        while ((e = readdir(d)) != NULL) {
            int k = log_file_kind(e->d_name);
            if (k == 1) nc++; else if (k >= 2) ne++;
        }
        closedir(d);
    }
    s_sd_n_can = nc; s_sd_n_evt = ne;
}

// Alle vom Tracer erzeugten Logdateien loeschen (logger_task). Fremde Dateien bleiben.
// Nur bei gestoppter Aufnahme, ohne laufende EVT-Datei und ohne laufenden WLAN-Download.
static void sd_delete_all(void)
{
    can_evt_status_t ev;
    can_evt_get_status(&ev);
    if (s_logging || ev.busy) { sd_msg("Delete refused: REC/EVT running"); return; }
    if (!can_log_sd_mount())  { sd_msg("Delete: no SD card");               return; }
    xSemaphoreTake(s_sd_mtx, portMAX_DELAY);
    bool dl = s_dl_count > 0;
    if (!dl) s_sd_deleting = true;
    xSemaphoreGive(s_sd_mtx);
    if (dl) { sd_msg("Delete refused: Wi-Fi download running"); return; }

    // Namen erst sammeln, dann loeschen (Verzeichnis nicht waehrend readdir veraendern)
    static char names[64][13];
    int deleted = 0, failed = 0;
    for (;;) {
        int n = 0;
        DIR *d = opendir(BSP_SD_MOUNT_POINT);
        if (!d) break;
        struct dirent *e;
        while (n < 64 && (e = readdir(d)) != NULL)
            if (log_file_kind(e->d_name)) strlcpy(names[n++], e->d_name, sizeof(names[0]));
        closedir(d);
        if (n == 0) break;
        int ok_round = 0;
        for (int i = 0; i < n; i++) {
            char path[64];
            snprintf(path, sizeof(path), "%s/%s", BSP_SD_MOUNT_POINT, names[i]);
            if (unlink(path) == 0) { deleted++; ok_round++; }
            else                   { failed++; ESP_LOGW("canlog", "%s nicht loeschbar (%s)", names[i], strerror(errno)); }
        }
        if (ok_round == 0) break;            // nichts mehr loeschbar -> keine Endlosschleife
    }

    xSemaphoreTake(s_sd_mtx, portMAX_DELAY);
    s_sd_deleting = false;
    xSemaphoreGive(s_sd_mtx);
    char m[64];
    if (failed) snprintf(m, sizeof(m), "SD: %d files deleted, %d ERRORS", deleted, failed);
    else        snprintf(m, sizeof(m), "SD: %d log files deleted", deleted);
    sd_msg(m);
    ESP_LOGW("canlog", "%s", m);
}

// SD-Verwaltung im logger_task: Anforderungen aus der UI + Belegung alle 30 s auffrischen
static void sd_housekeeping(void)
{
    static int64_t last = 0;
    int64_t now = esp_timer_get_time();
    if (s_sd_req_del) { s_sd_req_del = false; sd_delete_all(); sd_scan(); last = now; }
    if (s_sd_req_scan) { s_sd_req_scan = false; can_log_sd_mount(); sd_scan(); last = now; }
    else if (s_sd_mounted && (s_sd_free_mb < 0 || now - last > 30000000)) { sd_scan(); last = now; }
}

// Dateiname (ohne Pfad) der laufenden Aufnahme, sonst false
void can_log_get_stats(can_log_stats_t *s)
{
    s->lines = log_lines_get(); s->drops = s_log_drops; s->wr_err = s_log_wr_err;
    s->max_wr_ms = s_log_max_wr_ms; s->max_wr_at_s = s_log_max_wr_at_s;
    s->parts = s_log_parts; s->file_bytes = s_lw.bytes;
    s->sb_size = LOG_SB_SIZE; s->sb_max = s_log_sb_max;
    s->sb_now = s_log_sb ? (uint32_t)xStreamBufferBytesAvailable(s_log_sb) : 0;
}

bool can_log_active_name(char *buf, size_t n)
{
    if (!s_logging) return false;
    const char *p = strrchr(s_log_path, '/');
    strlcpy(buf, p ? p + 1 : s_log_path, n);
    return true;
}

// ---- Ingestion-Task: leert die Queue ins Modell (fasst KEIN LVGL an) ----
static void ingest_task(void *arg)
{
    can_trace_t e;
    // 15.12.2026 (Bus-Flut): Unter Dauerlast wird die Queue nie leer -> dieser Task (Prio 6, seit 16.12. Kern 0)
    // liefe ohne Pause, der Leerlauf-Task des Kerns kaeme nie dran (Task-Watchdog meldet nach 5 s). Darum nach
    // INGEST_SLICE_US ununterbrochener Arbeit 1 Tick abgeben; die Queue (256) puffert das (~5 Frames/ms).
    int64_t busy_t0 = 0;                          // 0 = Queue war zuletzt leer
    for (;;) {
        if (xQueueReceive(g_can_rx_q, &e, 0) != pdTRUE) {
            busy_t0 = 0;                          // leer -> normal blockierend warten
            if (xQueueReceive(g_can_rx_q, &e, portMAX_DELAY) != pdTRUE) continue;
        }
        int64_t now = esp_timer_get_time();
        if (busy_t0 == 0) busy_t0 = now;
        else if (now - busy_t0 >= INGEST_SLICE_US) { vTaskDelay(1); busy_t0 = esp_timer_get_time(); }
#if CT_VERLUST_TEST
        {   // Fehlereinspeisung (can_vt.h): Queue nicht abholen -> laeuft voll, rx_task verwirft
            static int64_t vt_done = -1;
            vt_maybe_pause(&vt_done, VT_Q_PHASE_S, VT_Q_PAUSE_MS);
        }
#endif

        xSemaphoreTake(s_model_mtx, portMAX_DELAY);
        if (!s_frozen) {                        // Freeze friert NUR die Anzeige ein, nicht das Log
            int idx = -1;
            for (int i = 0; i < s_n_ids; i++)
                if (s_model[i].id == e.id && s_model[i].ext == e.ext) { idx = i; break; }
            if (idx < 0 && s_n_ids < MAX_IDS) {
                idx = s_n_ids++;
                memset(&s_model[idx], 0, sizeof(id_row_t));
                s_model[idx].id = e.id; s_model[idx].ext = e.ext;
            }
            if (idx >= 0) {
                id_row_t *r = &s_model[idx];
                if (r->last_ts) {
                    int64_t d = e.ts_us - r->last_ts;
                    r->dt_us = r->dt_us ? (r->dt_us * 3 + d) / 4 : d;  // EMA-Glaettung
                }
                // geaenderte Bytes markieren (nicht beim allerersten Frame der ID)
                if (r->count > 0) {
                    for (int b = 0; b < e.len; b++)
                        if (b >= r->len || r->data[b] != e.data[b]) r->hold[b] = CHG_HOLD;
                }
                r->last_ts = e.ts_us; r->fd = e.fd; r->len = e.len;
                memcpy(r->data, e.data, e.len);
                r->count++;
            }
        }
        s_total_rx++;
        xSemaphoreGive(s_model_mtx);

        // --- Event-Trace: Ringpuffer (PSRAM) + Triggerpruefung; ohne EVT sofort zurueck ---
        can_evt_on_frame(&e);

        // --- SD-Logging: CSV-Zeile in den Stream-Buffer (nicht-blockierend) ---
        // 10.12.2026: Zeilenformat in can_fmt_line (can_sdw.c, schnell, gemeinsam mit EVT-Dateien).
        // 10.12.2026: Verluste stehen als "# VERLUST:"-Zeile an der Stelle im Trace (vor der ersten Zeile
        // danach). Fehlt eine Zeile wegen vollem SD-Puffer, wird das mit Anzahl und Zeitbereich vor der
        // naechsten Zeile vermerkt, die wieder Platz hat. Keine VERLUST-Zeile = lueckenlos.
        static bool     lg_prev  = false;
        static uint32_t pend_q   = 0;         // Queue-Verluste, deren Frame-Zeile selbst verworfen wurde
        static bool     pend_hw  = false;
        static uint8_t  pend_mode  = CT_MODE_EV_NONE;   // 15.12.2026: Umschaltung Aktiv-Modus, Zeile noch nicht geschrieben
        static bool     pend_multi = false;
        static uint32_t sb_lost  = 0;         // wegen vollem Stream-Buffer verworfene Zeilen (noch nicht vermerkt)
        static int64_t  sb_t0 = 0, sb_t1 = 0;
#if CT_FLOOD_TEST
        // 15.12.2026: Messzeilen der Flut-Testfirmware (can_flood_test.h), bis zum erfolgreichen Senden hier
        static char     ft_pend[2 * FT_LINE_MAX];
        static int      ft_n = 0;
        if (!(s_logging && !CT_SD_STRESS)) { ft_take_lines(NULL, 0); ft_n = 0; }   // ohne Aufnahme verwerfen
#endif
        if (!(s_logging && !CT_SD_STRESS)) lg_prev = false;
        if (s_logging && !CT_SD_STRESS) {         // im Stresstest schreibt nur der Mustergenerator
            if (!lg_prev) {                       // neue Aufnahme
                lg_prev = true; pend_q = 0; pend_hw = false; sb_lost = 0;
                pend_mode = CT_MODE_EV_NONE; pend_multi = false;
            }
#if CT_FLOOD_TEST
            // nur am Frame mit der MODE-Markierung abholen (ft_publish laeuft vor dem Lesen dieses Frames) -
            // sonst koennte die Zeile vor Frames rutschen, die noch vor dem Umschalten gelesen wurden
            if (ft_n == 0 && (e.mode_ev != CT_MODE_EV_NONE || pend_mode != CT_MODE_EV_NONE))
                ft_n = ft_take_lines(ft_pend, sizeof(ft_pend));
#endif
            pend_q += e.lost_q;
            pend_hw = pend_hw || e.lost_hw;
            if (e.mode_ev != CT_MODE_EV_NONE) {   // spaeterer Wechsel gewinnt, frueherer noch offen -> "mehrfach"
                pend_multi = pend_multi || e.mode_multi || pend_mode != CT_MODE_EV_NONE;
                pend_mode  = e.mode_ev;
            }
            // Uhrzeit-Nachtrag + MODE-Zeile + VERLUST-Zeilen + Frame-Zeile, EIN Send (static: Stack schonen)
            // (+ 2 Messzeilen in der Flut-Testfirmware)
            static char mk[128 + 200 + (CT_FLOOD_TEST ? 2 * 256 : 0) + 400 + 256];
            int M = 0;
            bool uhr = __atomic_load_n(&s_uhr_ready, __ATOMIC_ACQUIRE);
            if (uhr) {                            // 11.12.2026: Uhrzeit nachreichen (Text fertig vom logger_task)
                size_t U = strnlen(s_uhr_line, sizeof(s_uhr_line));
                memcpy(mk, s_uhr_line, U);
                M = (int)U;
            }
            if (pend_mode != CT_MODE_EV_NONE)     // vor den VERLUST-Zeilen: Verlust beim Umschalten gehoert dazu
                M += can_fmt_mode(mk + M, 200, pend_mode, pend_multi);
#if CT_FLOOD_TEST
            memcpy(mk + M, ft_pend, (size_t)ft_n);   // ft_n <= 2 * FT_LINE_MAX (= reservierter Platz)
            M += ft_n;
#endif
            if (sb_lost) {
                M += snprintf(mk + M, sizeof(mk) - M, "# LOSS: %" PRIu32 " lines dropped (SD buffer full), "
                              "time_s=%lld.%06lld to %lld.%06lld\n", sb_lost,
                              (long long)(sb_t0 / 1000000), (long long)(sb_t0 % 1000000),
                              (long long)(sb_t1 / 1000000), (long long)(sb_t1 % 1000000));
            }
            const int MK_MARKS = (int)sizeof(mk) - 256;   // alles vor der Frame-Zeile
            if (M < MK_MARKS - 256) M += can_fmt_lost(mk + M, 256, pend_q, pend_hw);   // gemeinsam mit EVT (can_sdw.c)
            if (M > MK_MARKS) M = MK_MARKS;       // (nicht erreichbar, max. ~128 + 150 [+ 2 x 230] + 260 Zeichen)
            // Frame-Zeile direkt hinter die Vermerke (gemeinsames Format mit EVT-Dateien, can_sdw.c)
            int L = can_fmt_line(mk + M, 256, &e);
            // Nur ganze Zeilen: Stream-Buffer schreibt sonst den passenden Teil -> halbe Zeile im Trace.
            // Einziger Schreiber ist dieser Task -> Platzpruefung + Senden ohne Wettlauf.
            // VERLUST-Zeilen und Frame-Zeile nur gemeinsam in EINEM Send (sonst Vermerk ohne folgende Zeile).
            if (xStreamBufferSpacesAvailable(s_log_sb) >= (size_t)(M + L)) {
                xStreamBufferSend(s_log_sb, mk, M + L, 0);
                pend_q = 0; pend_hw = false; sb_lost = 0;
                pend_mode = CT_MODE_EV_NONE; pend_multi = false;
#if CT_FLOOD_TEST
                ft_n = 0;
#endif
                if (uhr) { s_uhr_done = true; __atomic_store_n(&s_uhr_ready, false, __ATOMIC_RELEASE); }
            } else {
                s_log_drops++;
                if (sb_lost == 0) {
                    sb_t0 = e.ts_us;
                    ct_err_add(CT_ERR_SD, 0, "REC: SD buffer full, lines dropped (marked in the file)");
                }
                sb_lost++;
                sb_t1 = e.ts_us;
            }
        }
    }
}

// ---- 10.12.2026: AUSGERICHTETER SCHREIBWEG (gemeinsamer Baustein can_sdw.c, Begruendung dort) ----
// Der Logger liest den Stream-Buffer direkt in s_lw.buf und schreibt mit sdw_write_aligned.

// Puffer komplett schreiben + fsync (alle 2 s). Teilsektor am Ende ist ok.
static bool abuf_flush_sync(void)
{
    if (!sdw_flush(&s_lw)) return false;
    return fsync(s_lw.fd) == 0;
}

// Naechste freie CAN_xxxx.CSV suchen, anlegen, Kopfzeilen VOR den Pufferinhalt setzen (bei Dateiwechsel
// liegt dort der Rest der angebrochenen Zeile). false = kein Name frei / nicht anlegbar.
// Name wird erst lokal gebaut und dann uebernommen (s_log_path wird parallel vom WLAN gelesen).
static bool log_open_next(void)
{
    char path[sizeof(s_log_path)];
    bool name_free = false;
    // 8.3-Dateiname: FATFS ist mit LFN_NONE gebaut, "trace_000.csv" waere ungueltig
    for (int i = 0; i < 10000 && !name_free; i++) {
        snprintf(path, sizeof(path), LOG_NAME_FMT, BSP_SD_MOUNT_POINT, i);
        struct stat st;
        name_free = (stat(path, &st) != 0);
    }
    if (!name_free) {                     // alle 10 000 Namen belegt: NIE eine alte Datei ueberschreiben
        ESP_LOGW("canlog", "alle Namen CAN_0000..9999 belegt -> keine Aufnahme (Logs loeschen)");
        sd_msg("SD: CAN_0000..9999 all used - delete logs");
        ct_err_add(CT_ERR_SD, 0, "REC: all file names CAN_0000..9999 used");
        return false;
    }
    int fd = open(path, O_WRONLY | O_CREAT | O_TRUNC, 0666);
    if (fd < 0) {
        int en = errno;
        ESP_LOGW("canlog", "Datei %s nicht anlegbar (Karte fehlt/nicht FAT/voll?)", path);
        const char *fn = strrchr(path, '/');
        ct_err_add(CT_ERR_SD, en, "REC: cannot create %s (%s)", fn ? fn + 1 : path, strerror(en));
        return false;
    }
    // 09.12.2026: Kommentarzeile mit Uhrzeit (NTP) zu einem time_s-Wert -> absolute Zeit jeder Zeile
    // = Uhrzeit + (time_s - Bezug). Spalte time_s selbst bleibt unveraendert (Laufzeit ab Einschalten).
    int64_t now_us = esp_timer_get_time();
    char uhr[40];
    const char *q = can_time_format(now_us, uhr, sizeof(uhr));
    static char hdr[544];                             // static: nur logger_task (16.12.2026: +96 fuer Firmware-Angabe)
    // ohne Gleitkomma-printf (logger_task-Stack ist knapp bemessen)
    // 10.12.2026: Art der Zeitstempel in derselben Kommentarzeile (Pruefwerkzeuge erwarten EINE Kopfzeile)
    // 11.12.2026: + Profil/Busparameter/DBC (CRC32) - vorformatiert in can_cfg (Rueckverfolgbarkeit)
    // 14.12.2026: Kommentarzeilen englisch (Pruefwerkzeuge lesen alte deutsche und neue englische Zeilen)
    // 14.12.2026: + Kanal (CAN_0/CAN_1) - waehrend REC gesperrt, gilt also fuer die ganze Datei
    // 16.12.2026: + Firmware-Version und ELF-Kennung (can_fw_desc)
    // 16.12.2026: + "DUAL TEST " (Zweikanal-Test: zweiter Chip liest mit, in der Datei steht nur der aktive Kanal)
    int hlen = snprintf(hdr, sizeof(hdr), "# %s%sStart time %s (%s) at time_s=%lld.%06lld, timestamps %s, "
                        "channel %s, %s, %s\n"
                        "time_s;id;fmt;dlc;data\n",
                        CT_SD_STRESS ? "SD STRESS TEST " : CT_VERLUST_TEST ? "LOSS TEST " :
                        CT_EVT_TEST ? "EVT TEST " : CT_FLOOD_TEST ? "FLOOD TEST " : "",
                        CT_DUAL_TEST ? "DUAL TEST " : "", uhr,
                        q ? q : "no NTP", (long long)(now_us / 1000000), (long long)(now_us % 1000000),
                        can_tracer_ts_desc(), can_tracer_channel_desc(), can_fw_desc(),
                        can_cfg_profile(can_tracer_get_profile())->desc);
    if (hlen < 0) hlen = 0;
    if (hlen > (int)sizeof(hdr) - 1) hlen = sizeof(hdr) - 1;
    if (s_lw.fill + (size_t)hlen > SDW_BUF_SIZE) {      // (nicht erreichbar: Rest < 1 Zeile)
        close(fd);
        return false;
    }
    memmove(s_lw.buf + hlen, s_lw.buf, s_lw.fill);
    memcpy(s_lw.buf, hdr, hlen);
    s_lw.fill += hlen;
    s_uhr_done = q && strcmp(q, "NTP") == 0;          // 11.12.2026: sonst Uhrzeit nachreichen, sobald NTP da
    s_lw.fd = fd;
    s_lw.bytes = 0;                                   // Dateiposition (zaehlt geschriebene Bytes)
    strlcpy(s_log_path, path, sizeof(s_log_path));
    ESP_LOGI("canlog", "Logging -> %s", s_log_path);
    return true;
}

// 10.12.2026: Abschlusszeile jeder Datei mit den Verlusten seit REC-Start (Gesamtbilanz; die einzelnen
// Stellen stehen als "# VERLUST:"-Zeilen im Trace). Keine Verluste -> "VERLUSTE: keine".
static uint32_t s_log_ovf0, s_log_qd0;          // Zaehlerstaende bei REC-Start (Logger)
static bool log_trailer(const char *grund)
{
#if CT_SD_STRESS
    return true;                                // Stresstest: Datei nur Muster (Byte-Pruefung bis zum Ende)
#endif
    uint32_t ovf = g_can_hw_ovf >= s_log_ovf0 ? g_can_hw_ovf - s_log_ovf0 : g_can_hw_ovf;   // (Clear nullt)
    uint32_t qd  = g_can_drops  >= s_log_qd0  ? g_can_drops  - s_log_qd0  : g_can_drops;
    uint32_t ld  = s_log_drops;
    uint64_t ln  = s_log_lines;                 // nur logger_task schreibt -> eigener Lesezugriff ok
    char t[220];
    int n;
    if (ovf == 0 && qd == 0 && ld == 0)
        n = snprintf(t, sizeof(t), "# %s, %" PRIu64 " lines since REC start, LOSSES: none\n", grund, ln);
    else
        n = snprintf(t, sizeof(t), "# %s, %" PRIu64 " lines since REC start, LOSSES: CAN FIFO overflows %" PRIu32
                     ", queue %" PRIu32 " frames, SD buffer %" PRIu32 " lines (since REC start)\n",
                     grund, ln, ovf, qd, ld);
    if (n < 0) return true;
    if (n > (int)sizeof(t) - 1) n = sizeof(t) - 1;
    return sdw_write_direct(&s_lw, t, (size_t)n);
}

// Datei schliessen (fsync, close). Den Sammelpuffer schreibt der Aufrufer VORHER selbst (beim
// Dateiwechsel liegt dort der Zeilenrest fuer die naechste Datei!). false = Fehler
static bool log_close(void)
{
    bool ok = fsync(s_lw.fd) == 0;
    ok = (close(s_lw.fd) == 0) && ok;
    s_lw.fd = -1;
    return ok;
}

// Neue Bytes im Sammelpuffer (ab Position from) zaehlen: nur Frame-Zeilen, keine "#"-Zeilen
// (VERLUST-Vermerke), damit die Zahl in der Abschlusszeile = Datenzeilen im Trace ist.
// Zustand ueber Aufrufe hinweg (eine Zeile kann auf zwei Leseportionen verteilt sein).
static bool s_cl_start = true, s_cl_comment = false;
static void count_lines(size_t from, size_t n)
{
    uint32_t c = 0;
    for (size_t k = from; k < from + n; k++) {
        char ch = s_lw.buf[k];
        if (s_cl_start) { s_cl_comment = (ch == '#'); s_cl_start = false; }
        if (ch == '\n') { if (!s_cl_comment) c++; s_cl_start = true; }
    }
    if (c) {
        taskENTER_CRITICAL(&s_cnt_mux);
        s_log_lines += c;
        taskEXIT_CRITICAL(&s_cnt_mux);
    }
}

// ---- Logger-Task: Stream-Buffer -> SD-Datei (blockierende SD-Writes hier gekapselt) ----
static void logger_task(void *arg)
{
    int64_t last_sync = 0;
    bool buf_ok = sdw_init(&s_lw);                // Sammelpuffer PSRAM, ausgerichtet (Details can_sdw.c)
    assert(buf_ok);
    (void)buf_ok;

    for (;;) {
        can_evt_service();                        // Event-Datei schrittweise schreiben (eigene Datei)
        sd_housekeeping();                        // SD-Belegung / Loeschen (Anforderungen aus der UI)
        if (s_want_log && !s_logging) {           // Start angefordert
            can_log_sd_mount();                   // einmalig, gesperrt (auch vom WLAN-Download genutzt)
            s_lw.fill = 0;
            if (log_open_next()) {
                // 10.12.2026: NICHT xStreamBufferReset - das fuellt bei aktivem configASSERT den ganzen
                // Puffer (8 MB PSRAM) per memset INNERHALB einer Critical Section -> Kern ~50 ms ohne
                // Interrupts -> CAN-Chip-FIFO lief bei jedem REC-Start einmal ueber (CAN_0025 Zeile 3).
                // Stattdessen Altbestand (hoechstens eine Zeile vom letzten Stop) abholen und verwerfen;
                // Ziel = freier Teil des Sammelpuffers hinter den Kopfzeilen (s_lw.fill bleibt).
                while (xStreamBufferReceive(s_log_sb, s_lw.buf + s_lw.fill, SDW_BUF_SIZE - s_lw.fill, 0) > 0) { }
                log_lines_set(0); s_cl_start = true; s_cl_comment = false;
                s_log_drops = 0; s_log_parts = 0; s_log_sb_max = 0;
                s_log_ovf0 = g_can_hw_ovf; s_log_qd0 = g_can_drops;   // Bezug fuer die Abschlusszeile
                last_sync = esp_timer_get_time();
                s_logging = true;
            } else {
                s_want_log = false;               // Fehler -> Button zuruecksetzen
                continue;
            }
        }
        if (!s_want_log && s_logging) {           // Stop angefordert: Rest aus dem Stream-Buffer holen
            s_logging = false;
            bool ok = true;
            for (;;) {
                size_t r = xStreamBufferReceive(s_log_sb, s_lw.buf + s_lw.fill, SDW_BUF_SIZE - s_lw.fill, 0);
                if (r == 0) break;
                count_lines(s_lw.fill, r);
                s_lw.fill += r;
                if (ok) ok = sdw_write_aligned(&s_lw);
                if (!ok) s_lw.fill = 0;             // nach Fehler nur noch leeren
            }
            if (s_lw.fd >= 0) {
                if (ok) ok = sdw_write(&s_lw, s_lw.fill);             // Rest (Teilsektor am Dateiende ist ok)
                if (ok) ok = log_trailer("End: REC stopped");
                ok = log_close() && ok;
            }
            if (!ok) {
                s_log_wr_err++;
                int en = s_lw.last_err ? s_lw.last_err : errno;
                const char *fn = strrchr(s_log_path, '/');
                ct_err_add(CT_ERR_SD, en, "REC %s stop: write/close failed (%s)", fn ? fn + 1 : s_log_path,
                           en == -1 ? "0 bytes" : strerror(en));
            }
            s_lw.fill = 0;
            ESP_LOGI("canlog", "Logging beendet (%" PRIu64 " Zeilen)%s", (uint64_t)s_log_lines, ok ? "" : " MIT SCHREIBFEHLER");
            sd_scan();                            // Anzeige "SD frei" sofort aktualisieren
        }
        if (s_logging && s_lw.fd >= 0) {             // Laufender Betrieb
#if CT_SD_STRESS
            {   // kuenstliches SD-Stocken: alle SDT_PAUSE_EVERY_S fuer SDT_PAUSE_S nichts schreiben
                static int64_t next_pause = 0;
                int64_t now_p = esp_timer_get_time();
                if (next_pause == 0) next_pause = now_p + (int64_t)SDT_PAUSE_EVERY_S * 1000000;
                if (now_p >= next_pause) {
                    vTaskDelay(pdMS_TO_TICKS(SDT_PAUSE_S * 1000));
                    next_pause = esp_timer_get_time() + (int64_t)SDT_PAUSE_EVERY_S * 1000000;
                }
            }
#endif
#if CT_VERLUST_TEST
            {   // Fehlereinspeisung (can_vt.h): SD-Stocken nachstellen -> 64-KB-Puffer laeuft voll
                static int64_t vt_done = -1;
                vt_maybe_pause(&vt_done, VT_SD_PHASE_S, VT_SD_PAUSE_MS);
            }
#endif
            {
                uint32_t fill = (uint32_t)xStreamBufferBytesAvailable(s_log_sb);
                if (fill > s_log_sb_max) s_log_sb_max = fill;
            }
            // 11.12.2026: Kopf ohne NTP-Zeit und NTP jetzt da -> Uhrzeitzeile fuer ingest_task bereitlegen
            if (!s_uhr_done && !__atomic_load_n(&s_uhr_ready, __ATOMIC_ACQUIRE) && can_time_syncs() > 0) {
                int64_t now_u = esp_timer_get_time();
                char uhr_t[40];
                const char *q_u = can_time_format(now_u, uhr_t, sizeof(uhr_t));
                if (q_u && strcmp(q_u, "NTP") == 0) {
                    snprintf(s_uhr_line, sizeof(s_uhr_line), "# Time %s (NTP) at time_s=%lld.%06lld\n", uhr_t,
                             (long long)(now_u / 1000000), (long long)(now_u % 1000000));
                    __atomic_store_n(&s_uhr_ready, true, __ATOMIC_RELEASE);
                }
            }
            // Direkt in den Sammelpuffer lesen (Platz >= SDW_CHUNK, da nach jedem Durchlauf ausgerichtet
            // geschrieben wird und hoechstens < SDW_CHUNK Rest bleibt)
            size_t r = xStreamBufferReceive(s_log_sb, s_lw.buf + s_lw.fill, SDW_BUF_SIZE - s_lw.fill, pdMS_TO_TICKS(200));
            count_lines(s_lw.fill, r);
            s_lw.fill += r;

            int64_t t_wr = esp_timer_get_time();
            bool ok = true;
            const char *step = "write";               // 17.12.2026: welcher Schritt scheiterte (Fehlerspeicher)
            int  err_no = 0;
            s_lw.last_err = 0;
            if (s_lw.bytes + s_lw.fill >= LOG_ROTATE_BYTES) {
                step = "file change";
                // Dateiwechsel: bis einschliesslich letztem '\n' in die alte Datei (keine Zeile ueber zwei
                // Dateien), Rest bleibt im Puffer und kommt hinter die Kopfzeilen der neuen Datei
                size_t cut = s_lw.fill;
                while (cut > 0 && s_lw.buf[cut - 1] != '\n') cut--;
                if (cut > 0) {
                    char old[sizeof(s_log_path)];
                    strlcpy(old, s_log_path, sizeof(old));
                    ok = sdw_write_aligned(&s_lw);
                    if (ok) {                     // sdw_write_aligned kann vorn schon geschrieben haben
                        cut = s_lw.fill;
                        while (cut > 0 && s_lw.buf[cut - 1] != '\n') cut--;
                        ok = sdw_write(&s_lw, cut);
                    }
                    // Rest im Puffer gehoert in die NAECHSTE Datei -> Abschlusszeile direkt dahinter ok
                    if (ok) ok = log_trailer("End: file change, continued in the next CAN file");
                    if (ok) ok = log_close();
                    else if (s_lw.fd >= 0) { close(s_lw.fd); s_lw.fd = -1; }
                    if (ok) ok = log_open_next();
                    if (ok) {
                        s_log_parts++;
                        ESP_LOGI("canlog", "Dateiwechsel %s -> %s (Teil %" PRIu32 ")", old, s_log_path, s_log_parts + 1);
                    }
                    last_sync = esp_timer_get_time();
                }
            }
            if (ok && s_lw.fd >= 0) { step = "write"; ok = sdw_write_aligned(&s_lw); }
            int64_t now = esp_timer_get_time();
            if (ok && s_lw.fd >= 0 && now - last_sync > 2000000) {   // spaetestens alle 2 s alles auf die Karte
                step = "write+fsync";
                ok = abuf_flush_sync();
                last_sync = now;
            }
            if (!ok) err_no = s_lw.last_err ? s_lw.last_err : errno;
            // 08.12.2026 Diagnose: laengste Schreib-/fsync-Dauer (Zeitpunkt = Uptime) fuer WLAN
            uint32_t wr_ms = (uint32_t)((esp_timer_get_time() - t_wr) / 1000);
            if (wr_ms > s_log_max_wr_ms) { s_log_max_wr_ms = wr_ms; s_log_max_wr_at_s = (uint32_t)(t_wr / 1000000); }
            if (!ok || s_lw.fd < 0) {
                // Nie still weiter "REC" zeigen, wenn nichts mehr auf der Karte landet:
                // Aufnahme beenden -> Knopf faellt zurueck, Fehler im Log
                s_log_wr_err++;
                ESP_LOGE("canlog", "Schreibfehler auf SD (%s, %s) -> Aufnahme %s abgebrochen", step,
                         err_no == -1 ? "0 bytes written" : strerror(err_no), s_log_path);
                {
                    const char *fn = strrchr(s_log_path, '/');
                    ct_err_add(CT_ERR_SD, err_no, "REC %s aborted: %s failed (%s)", fn ? fn + 1 : s_log_path, step,
                               err_no == -1 ? "0 bytes" : strerror(err_no));
                }
                s_logging = false;
                s_want_log = false;
                if (s_lw.fd >= 0) { close(s_lw.fd); s_lw.fd = -1; }
                s_lw.fill = 0;
            }
        } else {
            vTaskDelay(pdMS_TO_TICKS(100));
        }
    }
}

// Trace-Tabelle + Zaehler leeren (nur im LVGL-Kontext aufrufen)
static void do_clear(void)
{
    xSemaphoreTake(s_model_mtx, portMAX_DELAY);
    s_n_ids = 0;
    xSemaphoreGive(s_model_mtx);
    g_can_drops = 0;
    g_can_hw_ovf = 0;
    lv_table_set_row_count(s_table, 1);             // nur Header behalten
}

// Zelle nur schreiben, wenn sich der Text geaendert hat (lv_table_set_cell_value
// rechnet Zeilenhoehen neu -> bei unveraenderten Zellen reine CPU-Verschwendung)
static void set_cell(uint16_t row, uint16_t col, const char *txt)
{
    const char *old = lv_table_get_cell_value(s_table, row, col);
    if (old && strcmp(old, txt) == 0) return;
    lv_table_set_cell_value(s_table, row, col, txt);
}

static void set_label(lv_obj_t *lbl, const char *txt)
{
    if (strcmp(lv_label_get_text(lbl), txt) != 0) lv_label_set_text(lbl, txt);
}

// Daten-Spalte als Hex: kuerzlich geaenderte Bytes orange (#E06000 ..#)
static void fmt_hex(char *dat, size_t sz, const id_row_t *m, const bool *chg)
{
    int  p = 0;
    bool in_span = false;
    for (int b = 0; b < m->len && p < (int)sz - 16; b++) {
        if (chg[b] && !in_span) { p += snprintf(dat + p, sz - p, "#E06000 "); in_span = true; }
        if (!chg[b] && in_span) { dat[p++] = '#'; in_span = false; }
        p += snprintf(dat + p, sz - p, "%02X ", m->data[b]);
    }
    if (in_span && p < (int)sz - 2) dat[p++] = '#';
    dat[p] = '\0';
}

// Daten-Spalte dekodiert: "Botschaft  Signal=Wert Einheit ..."; Signale mit geaenderten Bytes orange
static void fmt_phys(char *dat, size_t sz, const id_row_t *m, const bool *chg, const dbc_msg_t *msg)
{
    int p = snprintf(dat, sz, "#3070C0 %s#  ", msg->name);
    for (int i = 0; i < msg->n_sig && p < (int)sz - 128; i++) {   // 128 >= ein Eintrag inkl. Farbtag
        const dbc_sig_t *s = &msg->sig[i];
        if (s->flags & DBC_HIDE) continue;
        int64_t raw;
        char    v[48];
        if (dbc_raw(s, m->data, m->len, &raw)) dbc_format(s, raw, v, sizeof(v));
        else                                   snprintf(v, sizeof(v), "--");
        int b0, b1; bool c = false;
        dbc_byte_range(s, &b0, &b1);
        for (int b = b0; b <= b1 && b < 64; b++) c |= chg[b];
        p += snprintf(dat + p, sz - p, c ? "#E06000 %s=%s#   " : "%s=%s   ", s->name, v);
    }
    if (p > (int)sz - 1) p = sz - 1;
    dat[p] = '\0';
}

// ---- SD-Dialog (langer Druck auf "Log"): Belegung anzeigen, alle Logs loeschen mit Rueckfrage ----
// LVGL-Schrift ohne Umlaute -> "oe"/"ae".
static lv_obj_t *s_sd_box, *s_sd_box_lbl, *s_sd_box_del;

static void sd_box_close(void)
{
    if (!s_sd_box) return;
    lv_msgbox_close_async(s_sd_box);       // asynchron: wird aus dem Event eines eigenen Buttons gerufen
    s_sd_box = NULL; s_sd_box_lbl = NULL; s_sd_box_del = NULL;
}

static void sd_box_cancel_cb(lv_event_t *e) { sd_box_close(); }

static void sd_box_del_cb(lv_event_t *e)
{
    s_sd_req_del = true;                   // logger_task loescht (prueft REC/EVT/Download erneut)
    sd_msg("SD: deleting ...");
    sd_box_close();
}

static void log_long_cb(lv_event_t *e)
{
    if (s_sd_box) return;
    s_sd_req_scan = true;                  // aktuelle Belegung/Dateizahl holen (bindet Karte ein)
    s_sd_box = lv_msgbox_create(NULL);     // modal
    lv_msgbox_add_title(s_sd_box, "SD card");
    s_sd_box_lbl = lv_msgbox_add_text(s_sd_box, "Reading SD card ...");
    s_sd_box_del = lv_msgbox_add_footer_button(s_sd_box, "Delete all logs");
    lv_obj_set_style_bg_color(s_sd_box_del, lv_color_hex(0xCC3030), 0);
    lv_obj_add_event_cb(s_sd_box_del, sd_box_del_cb, LV_EVENT_CLICKED, NULL);
    lv_obj_add_state(s_sd_box_del, LV_STATE_DISABLED);   // erst freigeben, wenn Daten da sind
    lv_obj_t *c = lv_msgbox_add_footer_button(s_sd_box, "Cancel");
    lv_obj_add_event_cb(c, sd_box_cancel_cb, LV_EVENT_CLICKED, NULL);
}

// Dialogtext laufend aktualisieren (refresh_cb, 10 Hz)
static void sd_box_update(const can_evt_status_t *ev)
{
    if (!s_sd_box) return;
    char t[320];
    int  nc = s_sd_n_can, ne = s_sd_n_evt;
    int32_t fmb = s_sd_free_mb, tmb = s_sd_total_mb;
    bool blocked = s_logging || ev->busy;
    bool can_del = false;
    if (fmb < 0 || nc < 0) {
        snprintf(t, sizeof(t), "Reading SD card ...\n(No card? Then this message stays.)");
    } else {
        int n = snprintf(t, sizeof(t), "%.1f GB free of %.1f GB\nLog files: %d CAN, %d EVT\n\n",
                         fmb / 1024.0, tmb / 1024.0, nc, ne);
        if (blocked)
            snprintf(t + n, sizeof(t) - n, "Deleting is only possible when REC is stopped\nand no EVT recording is running.");
        else if (nc + ne == 0)
            snprintf(t + n, sizeof(t) - n, "No log files.");
        else {
            snprintf(t + n, sizeof(t) - n, "Delete all %d log files (CAN_*, EVT_*) PERMANENTLY?\n"
                                           "Other files on the card are kept.", nc + ne);
            can_del = true;
        }
    }
    set_label(s_sd_box_lbl, t);
    if (can_del) lv_obj_remove_state(s_sd_box_del, LV_STATE_DISABLED);
    else         lv_obj_add_state(s_sd_box_del, LV_STATE_DISABLED);
}

// ---- Render: lv_timer im LVGL-Kontext, gedrosselt (10 Hz, entkoppelt vom Bus) ----
static void refresh_cb(lv_timer_t *t)
{
    static uint64_t last_total = 0;
    static int      shown_prof = -1;
    char val[220];
    int  idx[MAX_IDS];

    // 17.12.2026 (Stufe 5): Profil = Kanal (C0.CFG/C1.CFG). Das Feld zeigt nur noch den Profilnamen des
    // gewaehlten Kanals (nicht bedienbar); es wechselt mit dem Kanal.
    can_profile_t prof = can_tracer_get_profile();
    if ((int)prof != shown_prof) {
        shown_prof = (int)prof;
        lv_label_set_text(s_profbtn_lbl, can_tracer_profile_name(prof));
    }
    const can_cfg_profile_t *pc = can_cfg_profile(prof);
    bool active = can_tracer_get_active();
    can_evt_status_t ev;
    can_evt_get_status(&ev);

    // Kanal gewechselt (vom rx_task umgesetzt)? -> anderer Bus: Tabelle leeren, Button beschriften.
    // Gesperrt waehrend REC (eine Datei = ein Bus), im Aktiv-Modus und bei EVT (Trigger aus dem Kanalprofil).
    // CAN 1 mit eigener Farbe, damit der Kanal auf einen Blick erkennbar ist; rot = Init-Fehler.
    {
        static int shown_ch = -1;
        int  ch    = can_tracer_get_channel();
        bool ch_ok = can_tracer_channel_ok();
        if (ch != shown_ch) {
            if (shown_ch >= 0) do_clear();
            shown_ch = ch;
        }
        set_label(s_chbtn_lbl, ch == 0 ? "CAN 0" : "CAN 1");
        lv_obj_set_style_bg_color(s_chbtn, lv_color_hex(!ch_ok ? 0xCC3030 : ch == 0 ? 0x2196F3 : 0x7B1FA2), 0);
        if (s_logging || active || ev.on || ev.busy) lv_obj_add_state(s_chbtn, LV_STATE_DISABLED);
        else                                         lv_obj_remove_state(s_chbtn, LV_STATE_DISABLED);
    }

    // Aktiv-Button: ROT = Tracer sendet/ACKt am Bus; nur bedienbar, wenn das Profil [active] konfiguriert hat
    set_label(s_actbtn_lbl, active ? "ACTIVE (TX)" : "Active: off");
    lv_obj_set_style_bg_color(s_actbtn, lv_color_hex(active ? 0xCC3030 : 0x607D8B), 0);
    if (!active && !pc->act_ok) lv_obj_add_state(s_actbtn, LV_STATE_DISABLED);
    else                                      lv_obj_remove_state(s_actbtn, LV_STATE_DISABLED);

    // Dekodieren nur mit der DBC des aktiven Profils
    bool decode = s_phys && pc->dbc.msgs != NULL;
    set_label(s_physbtn_lbl, s_phys ? "Phys" : "Hex");

    // Unter der Sperre NUR sortiert kopieren (+ Nachgluehen herunterzaehlen). Das teure
    // Formatieren/LVGL-Layout laeuft danach ohne Sperre -> ingest_task wird nie lange blockiert
    // (sonst laeuft bei 900 Frames/s die 256er-Queue in ~280 ms ueber -> Drops).
    // 20 KB -> PSRAM: interner RAM wird fuer Display-DMA-Puffer + WLAN (esp_hosted) gebraucht
    static id_row_t *snap = NULL;
    if (!snap) snap = heap_caps_malloc(MAX_IDS * sizeof(id_row_t), MALLOC_CAP_SPIRAM);
    if (!snap) return;
    xSemaphoreTake(s_model_mtx, portMAX_DELAY);
    int n = s_n_ids;
    for (int i = 0; i < n; i++) idx[i] = i;          // Index nach ID sortieren (Insertion Sort)
    for (int i = 1; i < n; i++) {
        int k = idx[i]; uint32_t key = s_model[k].id; int j = i - 1;
        while (j >= 0 && s_model[idx[j]].id > key) { idx[j + 1] = idx[j]; j--; }
        idx[j + 1] = k;
    }
    for (int r = 0; r < n; r++) {
        id_row_t *src = &s_model[idx[r]];
        snap[r] = *src;                              // Kopie enthaelt hold VOR dem Herunterzaehlen
        for (int b = 0; b < 64; b++) if (src->hold[b]) src->hold[b]--;
    }
    uint64_t total = s_total_rx;
    xSemaphoreGive(s_model_mtx);

    for (int r = 0; r < n; r++) {
        const id_row_t *m = &snap[r];
        uint16_t row = r + 1;                       // Zeile 0 = Header

        snprintf(val, sizeof(val), "%s%0*" PRIX32, m->ext ? "x" : "", m->ext ? 8 : 3, m->id);
        set_cell(row, 0, val);
        set_cell(row, 1, m->fd ? "FD" : "STD");
        snprintf(val, sizeof(val), "%u", m->len);
        set_cell(row, 2, val);

        // Daten: Hex oder dekodiert; geaenderte Bytes/Signale orange, mit Nachgluehen
        {
            static char dat[2048];
            bool chg[64];
            for (int b = 0; b < 64; b++) chg[b] = m->hold[b] > 0;
            const dbc_msg_t *msg = decode ? dbc_find(&pc->dbc, m->id, m->ext) : NULL;
            if (msg) fmt_phys(dat, sizeof(dat), m, chg, msg);
            else     fmt_hex(dat, sizeof(dat), m, chg);
            set_cell(row, 3, dat);
        }

        snprintf(val, sizeof(val), "%.1f", m->dt_us / 1000.0);
        set_cell(row, 4, val);
        snprintf(val, sizeof(val), "%" PRIu64, m->count);
        set_cell(row, 5, val);
    }

    uint32_t rate = (uint32_t)((total - last_total) * 10);   // pro 100ms -> pro Sekunde
    last_total = total;
    // Drops: Queue / Chip-FIFO-Ueberlauf (Ereignisse) / Log-Puffer
    // Verlust-Testfirmware unuebersehbar kennzeichnen (verwirft absichtlich Daten, can_vt.h)
    const char *vt = CT_VERLUST_TEST ? "LOSS TEST!  " : CT_EVT_TEST ? "EVT TEST!  " :
                     CT_FLOOD_TEST ? "FLOOD TEST!  " : "";
    if (s_logging)
        snprintf(val, sizeof(val), "%sREC %" PRIu64 " lines   IDs: %d   Msg/s: %" PRIu32
                 "   Drops: %" PRIu32 "/%" PRIu32 "/%" PRIu32 "%s",
                 vt, log_lines_get(), n, rate, g_can_drops, g_can_hw_ovf, s_log_drops,
                 s_frozen ? "  [FROZEN]" : "");
    else
        snprintf(val, sizeof(val), "%sIDs: %d   Msg/s: %" PRIu32 "   Drops: %" PRIu32 "/%" PRIu32 "   %s",
                 vt, n, rate, g_can_drops, g_can_hw_ovf, s_frozen ? "[FROZEN]" : "live");
    if (active) {                                   // NM-Sendebilanz anhaengen (kurz, Platz fuer SD-Anzeige)
        uint32_t ok, fail;
        can_tracer_get_nm_tx_stats(&ok, &fail);
        size_t l = strlen(val);
        snprintf(val + l, sizeof(val) - l, "   NM ok/err %" PRIu32 "/%" PRIu32, ok, fail);
    }
    // WLAN: Button-Zustand + SSID/IP in der Statuszeile
    {
        static const uint32_t col[] = { 0x607D8B, 0xE08000, 0x2E7D32, 0x8B1A1A };  // aus/startet/an/Fehler
        can_wifi_state_t ws = can_wifi_get_state();
        char wl[32];
        snprintf(wl, sizeof(wl), "%s", ws == CAN_WIFI_ON       ? "Wi-Fi: on" :
                                       ws == CAN_WIFI_STARTING ? "Wi-Fi ..." :
                                       ws == CAN_WIFI_ERROR    ? "Wi-Fi: error" : "Wi-Fi: off");
        // 12.12.2026: ohne SSID (keine SD-Karte / TRACER.CFG ohne [wifi]) nicht "Fehler" nach dem Druecken,
        // sondern von vornherein gesperrt mit Grund
        bool no_cfg = !can_cfg_general()->wifi_ok && (ws == CAN_WIFI_OFF || ws == CAN_WIFI_ERROR);
        if (no_cfg) snprintf(wl, sizeof(wl), "Wi-Fi: no CFG");
        set_label(s_wifibtn_lbl, wl);
        lv_obj_set_style_bg_color(s_wifibtn, lv_color_hex(col[no_cfg ? CAN_WIFI_OFF : ws]), 0);
        if (no_cfg) lv_obj_add_state(s_wifibtn, LV_STATE_DISABLED);
        else        lv_obj_remove_state(s_wifibtn, LV_STATE_DISABLED);
        if (ws == CAN_WIFI_ON) {                    // nur IP (SSID steht im Log), Platz fuer SD-Anzeige
            size_t l = strlen(val);
            snprintf(val + l, sizeof(val) - l, "   Wi-Fi %s", can_wifi_ip());
        }
    }
    // Event-Trace: Kurzinfo in der Statuszeile
    if (ev.on || ev.busy) {
        size_t l = strlen(val);
        if (ev.busy)
            snprintf(val + l, sizeof(val) - l, "   EVT -> %s %d s", ev.name, ev.left_s);
        else
            snprintf(val + l, sizeof(val) - l, "   EVT %" PRIu32 " files", ev.files);
        l = strlen(val);
        if (ev.ignored) snprintf(val + l, sizeof(val) - l, " (%" PRIu32 " ign.)", ev.ignored);
    }
    // SD: kurze Rueckmeldung (z.B. nach dem Loeschen) oder freier Speicher (sobald eingebunden)
    {
        size_t  l    = strlen(val);
        int32_t fmb  = s_sd_free_mb;
        const can_cfg_general_t *g = can_cfg_general();
        int64_t now = esp_timer_get_time();
        if (now < s_sd_msg_until)
            snprintf(val + l, sizeof(val) - l, "   %s", s_sd_msg);
        else if (!g->sd_ok)                             // 12.12.2026: dauerhaft, nicht nur 90 s
            snprintf(val + l, sizeof(val) - l, "   NO SD CARD: defaults - insert card and restart");
        else if (g->n_msgs && now < 90000000)         // 11.12.2026: Konfig-Hinweise die ersten 90 s
            snprintf(val + l, sizeof(val) - l, "   CFG: %s%s", g->msgs[(now / 4000000) % (g->n_msgs < CFG_MSG_MAX ? g->n_msgs : CFG_MSG_MAX)],
                     g->n_msgs > 1 ? " (+)" : "");
        else if (fmb >= 0)
            snprintf(val + l, sizeof(val) - l, "   SD %.1f GB free%s", fmb / 1024.0, fmb < 1024 ? " !" : "");
    }
    set_label(s_stats, val);
    sd_box_update(&ev);

    set_label(s_logbtn_lbl, CT_SD_STRESS ? (s_logging ? "TEST" : "SDT") :
                            CT_VERLUST_TEST ? (s_logging ? "VT-REC" : "VT-Log") :
                            CT_EVT_TEST ? (s_logging ? "ET-REC" : "ET-Log") :
                            CT_FLOOD_TEST ? (s_logging ? "FT-REC" : "FT-Log") : (s_logging ? "REC" : "Log"));
    lv_obj_set_style_bg_color(s_logbtn, lv_color_hex(s_logging ? 0xCC3030 : 0x2196F3), 0);
    // 12.12.2026: ohne SD-Karte beim Start keine Aufnahme (Karte wird nur beim Start eingebunden) ->
    // Log sperren statt stillem Zuruecksetzen; Grund steht dauerhaft in der Statuszeile
    if (!can_cfg_general()->sd_ok && !s_logging) lv_obj_add_state(s_logbtn, LV_STATE_DISABLED);
    else                                         lv_obj_remove_state(s_logbtn, LV_STATE_DISABLED);

    // EVT-Button: grau aus, gelb wartet (noch nicht scharf), gruen scharf, orange Event in Arbeit,
    // dunkelrot Obergrenze erreicht. Nur einschaltbar, wenn das Profil [event] konfiguriert hat.
    {
        const char *t; uint32_t c;
        if (ev.busy)              { t = "EVT ...";    c = 0xE08000; }
        else if (!ev.on)          { t = "EVT: off";   c = 0x607D8B; }
        else if (ev.full)         { t = "EVT full";   c = 0x8B1A1A; }
        else if (ev.armed)        { t = "EVT armed";  c = 0x2E7D32; }
        else                      { t = "EVT wait";   c = 0xB08800; }
        set_label(s_evtbtn_lbl, t);
        lv_obj_set_style_bg_color(s_evtbtn, lv_color_hex(c), 0);
        if (!ev.avail && !ev.on) lv_obj_add_state(s_evtbtn, LV_STATE_DISABLED);
        else                     lv_obj_remove_state(s_evtbtn, LV_STATE_DISABLED);
    }
}

// Recolor-Parsing nur fuer die Daten-Spalte (Spalte 3, nicht Header) aktivieren
static void table_draw_cb(lv_event_t *e)
{
    lv_draw_task_t *t = lv_event_get_draw_task(e);
    if (lv_draw_task_get_type(t) != LV_DRAW_TASK_TYPE_LABEL) return;
    lv_draw_dsc_base_t *base = lv_draw_task_get_draw_dsc(t);
    if (base == NULL || base->id1 == 0 || base->id2 != 3) return;  // id1=Zeile, id2=Spalte
    ((lv_draw_label_dsc_t *)base)->flag |= LV_TEXT_FLAG_RECOLOR;
}

static void freeze_cb(lv_event_t *e) { s_frozen = !s_frozen; }
// 14.12.2026: Sperrzeit nach jedem REC-Umschalten. Der Touch meldete beim Stoppen einmal zwei Tipper
// (0,33 s Abstand) -> REC aus und sofort wieder an (zusaetzliche 2-s-Datei). Gewolltes Stoppen und
// Neustarten dauert laenger als die Sperrzeit.
#define REC_LOCK_MS 1000
static void log_cb(lv_event_t *e)
{
    static uint32_t last_ms;
    static bool     done;
    if (done && lv_tick_elaps(last_ms) < REC_LOCK_MS) {
        ESP_LOGI("canlog", "REC-Tipp ignoriert (Sperrzeit %d ms nach letztem Umschalten)", REC_LOCK_MS);
        return;
    }
    last_ms = lv_tick_get();
    done = true;
    s_want_log = !s_want_log;
}
static void clear_cb(lv_event_t *e)  { do_clear(); }
static void phys_cb(lv_event_t *e)   { s_phys = !s_phys; }
static void evt_cb(lv_event_t *e)
{
    if (!can_evt_get_enabled() && !can_cfg_profile(can_tracer_get_profile())->evt_ok) return;
    can_evt_set_enabled(!can_evt_get_enabled());
}

static void channel_cb(lv_event_t *e)
{
    if (s_logging || can_tracer_get_active()) return;   // Sperre zusaetzlich zum DISABLED-Zustand
    can_tracer_set_channel((can_tracer_get_channel() + 1) % CAN_CH_COUNT);
}

static void active_cb(lv_event_t *e)
{
    can_tracer_set_active(!can_tracer_get_active());  // Treiber prueft das Profil ([active] konfiguriert?)
}

// Hinweis "KEINE SD-KARTE" ausblenden (Labels darin sind nicht klickbar -> Klick landet beim Kasten)
static void banner_cb(lv_event_t *e)
{
    lv_obj_delete_async(lv_event_get_current_target_obj(e));
}

static void wifi_cb(lv_event_t *e)
{
    // an/aus; auch waehrend "verbindet" abschaltbar (z.B. falsches Passwort -> Dauer-Retry)
    can_wifi_state_t st = can_wifi_get_state();
    can_wifi_set_enabled(st == CAN_WIFI_OFF || st == CAN_WIFI_ERROR);
}

// Button unten links bei x; w = feste Breite (0 = nach Inhalt), Label zentriert
static lv_obj_t *make_button(lv_obj_t *scr, int x, int w, lv_event_cb_t cb, const char *txt)
{
    lv_obj_t *b = lv_button_create(scr);
    if (w > 0) lv_obj_set_width(b, w);
    lv_obj_align(b, LV_ALIGN_BOTTOM_LEFT, x, -10);
    if (cb) lv_obj_add_event_cb(b, cb, LV_EVENT_CLICKED, NULL);
    lv_obj_t *l = lv_label_create(b);
    lv_label_set_text(l, txt);
    lv_obj_center(l);
    return b;
}

// ---- Snapshot fuer andere Module (WLAN): kurze Sperre, nur kopieren ----
int can_trace_view_snapshot(can_id_info_t *out, int max)
{
    if (!s_model_mtx) return 0;
    int idx[MAX_IDS];
    xSemaphoreTake(s_model_mtx, portMAX_DELAY);
    int n = s_n_ids;
    for (int i = 0; i < n; i++) idx[i] = i;
    for (int i = 1; i < n; i++) {
        int k = idx[i]; uint32_t key = s_model[k].id; int j = i - 1;
        while (j >= 0 && s_model[idx[j]].id > key) { idx[j + 1] = idx[j]; j--; }
        idx[j + 1] = k;
    }
    if (n > max) n = max;
    for (int r = 0; r < n; r++) {
        const id_row_t *m = &s_model[idx[r]];
        can_id_info_t  *o = &out[r];
        o->id = m->id; o->ext = m->ext; o->fd = m->fd; o->len = m->len;
        memcpy(o->data, m->data, sizeof(o->data));
        o->count = m->count; o->last_ts_us = m->last_ts; o->dt_us = m->dt_us;
    }
    xSemaphoreGive(s_model_mtx);
    return n;
}

// ---- Aufbau: nach LVGL-Init aus app_main aufrufen ----
void can_trace_view_create(void)
{
    s_model     = heap_caps_calloc(MAX_IDS, sizeof(id_row_t), MALLOC_CAP_SPIRAM);
    assert(s_model);   // 32 MB PSRAM -> scheitert nur bei kaputtem PSRAM
    s_model_mtx = xSemaphoreCreateMutex();
    s_sd_mtx    = xSemaphoreCreateMutex();

    bsp_display_lock(0);
    lv_obj_t *scr = lv_screen_active();

    s_table = lv_table_create(scr);
    lv_table_set_column_count(s_table, 6);
    lv_table_set_row_count(s_table, 1);
    lv_table_set_cell_value(s_table, 0, 0, "ID");
    lv_table_set_cell_value(s_table, 0, 1, "Type");
    lv_table_set_cell_value(s_table, 0, 2, "Len");
    lv_table_set_cell_value(s_table, 0, 3, "Data");
    lv_table_set_cell_value(s_table, 0, 4, "dt/ms");
    lv_table_set_cell_value(s_table, 0, 5, "Count");
    lv_table_set_column_width(s_table, 0, 90);    // ID
    lv_table_set_column_width(s_table, 1, 85);    // Typ (breiter -> kein Umbruch)
    lv_table_set_column_width(s_table, 2, 80);    // Len (Kopf "Len" ohne Umbruch)
    lv_table_set_column_width(s_table, 3, 505);   // Daten (dekodiert: mehrzeilig)
    lv_table_set_column_width(s_table, 4, 100);   // dt/ms
    lv_table_set_column_width(s_table, 5, 110);   // Count
    lv_obj_set_size(s_table, 1000, 500);           // Platz fuer Statuszeile UEBER den Buttons
    lv_obj_align(s_table, LV_ALIGN_TOP_MID, 0, 4);
    lv_obj_add_flag(s_table, LV_OBJ_FLAG_SEND_DRAW_TASK_EVENTS);   // fuer Recolor-Callback
    lv_obj_add_event_cb(s_table, table_draw_cb, LV_EVENT_DRAW_TASK_ADDED, NULL);

    // Buttonleiste: Buttons mit wechselndem Text haben feste Breite (kein Ueberlappen),
    // rechts bleibt Platz fuer das FPS-Overlay.
    lv_obj_t *lbl;
    // Breiten 08.12.2026 enger gesetzt (Kanal-Button dazu); laengste Texte: "AKTIV (sendet)" und
    // "WLAN verbindet" (~105 px). Ende bei x=891 -> rechts bleibt das FPS-Overlay frei.
    make_button(scr,  12,  75, freeze_cb,  "Freeze");
    make_button(scr,  95,  70, clear_cb,   "Clear");
    // Log: kurz = REC an/aus, lang = SD-Dialog (Belegung, Loeschen). SHORT_CLICKED kommt nach
    // langem Druck NICHT -> langer Druck schaltet REC nicht versehentlich um.
    s_logbtn  = make_button(scr, 173,  70, NULL,       "Log");     s_logbtn_lbl  = lv_obj_get_child(s_logbtn, 0);
    lv_obj_add_event_cb(s_logbtn, log_cb,      LV_EVENT_SHORT_CLICKED, NULL);
    lv_obj_add_event_cb(s_logbtn, log_long_cb, LV_EVENT_LONG_PRESSED,  NULL);
    lbl       = lv_obj_get_child(make_button(scr, 251,  70, phys_cb, "Phys"), 0); s_physbtn_lbl = lbl;
    // 17.12.2026 (Stufe 5): Profilname des Kanals, nur Anzeige (grau, nicht antippbar)
    s_profbtn = make_button(scr, 329, 110, NULL, "...");           s_profbtn_lbl = lv_obj_get_child(s_profbtn, 0);
    lv_obj_remove_flag(s_profbtn, LV_OBJ_FLAG_CLICKABLE);
    lv_obj_set_style_bg_color(s_profbtn, lv_color_hex(0x455A64), 0);
    s_chbtn   = make_button(scr, 447,  75, channel_cb, "CAN 0");   s_chbtn_lbl   = lv_obj_get_child(s_chbtn, 0);
    s_actbtn  = make_button(scr, 530, 125, active_cb,  "Active: off"); s_actbtn_lbl = lv_obj_get_child(s_actbtn, 0);
    s_wifibtn = make_button(scr, 663, 125, wifi_cb,    "Wi-Fi: off"); s_wifibtn_lbl = lv_obj_get_child(s_wifibtn, 0);
    s_evtbtn  = make_button(scr, 796,  95, evt_cb,     "EVT: off");   s_evtbtn_lbl  = lv_obj_get_child(s_evtbtn, 0);

    // Statuszeile eigene Zeile ueber den Buttons (kollidiert weder mit Buttons noch FPS-Overlay)
    s_stats = lv_label_create(scr);
    lv_obj_align(s_stats, LV_ALIGN_BOTTOM_LEFT, 16, -62);
    lv_label_set_text(s_stats, "live");

    // 12.12.2026: ohne SD-Karte grosser Hinweis ueber der Tabelle. Antippen blendet ihn aus (Live-Ansicht
    // frei); der Hinweis in der Statuszeile bleibt. Montserrat ohne Umlaute -> "ae" usw.
    if (!can_cfg_general()->sd_ok) {
        lv_obj_t *b = lv_obj_create(scr);
        lv_obj_set_size(b, 820, LV_SIZE_CONTENT);
        lv_obj_align(b, LV_ALIGN_TOP_MID, 0, 120);
        lv_obj_set_style_bg_color(b, lv_color_hex(0x8B1A1A), 0);
        lv_obj_set_style_bg_opa(b, LV_OPA_COVER, 0);
        lv_obj_set_style_border_color(b, lv_color_white(), 0);
        lv_obj_set_style_border_width(b, 3, 0);
        lv_obj_set_style_radius(b, 12, 0);
        lv_obj_set_style_pad_all(b, 20, 0);
        lv_obj_set_style_pad_row(b, 14, 0);
        lv_obj_set_flex_flow(b, LV_FLEX_FLOW_COLUMN);
        lv_obj_set_flex_align(b, LV_FLEX_ALIGN_CENTER, LV_FLEX_ALIGN_CENTER, LV_FLEX_ALIGN_CENTER);
        lv_obj_remove_flag(b, LV_OBJ_FLAG_SCROLLABLE);
        lv_obj_add_event_cb(b, banner_cb, LV_EVENT_CLICKED, NULL);

        lv_obj_t *t = lv_label_create(b);
        lv_obj_set_style_text_font(t, &lv_font_montserrat_26, 0);
        lv_obj_set_style_text_color(t, lv_color_white(), 0);
        lv_label_set_text(t, "NO SD CARD");

        lv_obj_t *s = lv_label_create(b);
        lv_obj_set_width(s, lv_pct(100));
        lv_obj_set_style_text_font(s, &lv_font_montserrat_20, 0);
        lv_obj_set_style_text_color(s, lv_color_white(), 0);
        lv_obj_set_style_text_align(s, LV_TEXT_ALIGN_CENTER, 0);
        lv_label_set_text(s, "Default settings: no recording, no EVT, no Wi-Fi.\n"
                             "Insert a card and restart the device.");

        lv_obj_t *h = lv_label_create(b);
        lv_obj_set_style_text_font(h, &lv_font_montserrat_16, 0);
        lv_obj_set_style_text_color(h, lv_color_hex(0xFFD0D0), 0);
        lv_label_set_text(h, "(tap to hide)");
    }

    lv_timer_create(refresh_cb, 100, NULL);         // 10 Hz Render
    bsp_display_unlock();

    // Stream-Buffer in PSRAM (absorbiert SD-Schreib-Bursts) + Logger-Task
    s_log_sb = xStreamBufferCreateWithCaps(LOG_SB_SIZE, 1, MALLOC_CAP_SPIRAM);
    configASSERT(s_log_sb);

    // Event-Trace: Ringpuffer im PSRAM; scheitert -> EVT-Button bleibt gesperrt, Rest laeuft normal
    can_evt_init();

    // 16.12.2026 (Zweikanal Stufe 4): can_ingest auf Kern 0. Kern 1 gehoert mcp_rx (hoechste Prioritaet,
    // liest beide Chips) - vorher teilten sich beide Kern 1, bei Fluten bekam can_ingest zu wenig Rechenzeit.
    xTaskCreatePinnedToCore(ingest_task, "can_ingest", 4096, NULL, 6, NULL, 0);
    xTaskCreatePinnedToCore(logger_task, "can_log",    4096, NULL, 5, NULL, tskNO_AFFINITY);
#if CT_SD_STRESS
    xTaskCreatePinnedToCore(sdt_gen_task, "sdt_gen",   4096, NULL, 6, NULL, 1);   // Kern 1 wie der echte Empfang
#endif
}
