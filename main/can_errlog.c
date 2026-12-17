// can_errlog.c - Fehlerspeicher (17.12.2026), Beschreibung in can_errlog.h.
//
// Ablage: ein Ring aus CT_ERR_N Eintraegen in einem PSRAM-Bereich, den der Start nicht loescht
// (CONFIG_SPIRAM_ALLOW_NOINIT_SEG_EXTERNAL_MEMORY, sdkconfig.defaults; auch der PSRAM-Speichertest beim Start
// laesst ihn aus). PSRAM liegt hinter einem Write-Back-Cache: geaenderte Zeilen stehen zunaechst nur im Cache
// und gingen bei einem Reset verloren -> nach jeder Aenderung esp_cache_msync (Cache -> PSRAM), wie im
// IDF-Test "Spiram test noinit memory". Gueltig ist der Bestand nur mit Kennwort, Version und CRC32.
#include "can_errlog.h"
#include "esp_attr.h"
#include "esp_cache.h"
#include "esp_log.h"
#include "esp_system.h"
#include "esp_timer.h"
#include "esp_rom_crc.h"
#include "freertos/FreeRTOS.h"
#include <inttypes.h>
#include <stdlib.h>
#include <stdarg.h>
#include <stddef.h>
#include <stdio.h>
#include <string.h>
#include <time.h>

#define TAG "errlog"
#define ERRLOG_MAGIC   0x4C525245u     // "ERRL"
#define ERRLOG_VERSION 1u
#define CACHE_LINE     128             // L2-Cache-Zeile (sdkconfig.defaults CONFIG_CACHE_L2_CACHE_LINE_128B)

typedef struct {
    uint32_t       magic, version;
    uint32_t       total;              // Eintraege seit dem Leeren
    uint32_t       seq;                // naechste laufende Nummer
    uint16_t       boot;               // aktuelle Start-Nummer
    uint16_t       head;               // naechster Schreibplatz
    uint32_t       n;                  // belegte Eintraege (<= CT_ERR_N)
    ct_err_entry_t e[CT_ERR_N];
    uint32_t       crc;                // CRC32 ueber alles davor
} errlog_body_t;

// Auf ganze Cache-Zeilen ausgerichtet und aufgerundet (esp_cache_msync verlangt das)
typedef union {
    errlog_body_t b;
    uint8_t       raw[(sizeof(errlog_body_t) + CACHE_LINE - 1) / CACHE_LINE * CACHE_LINE];
} errlog_t;

static EXT_RAM_NOINIT_ATTR errlog_t s_log __attribute__((aligned(CACHE_LINE)));
static portMUX_TYPE s_mux  = portMUX_INITIALIZER_UNLOCKED;
static bool         s_kept = false;    // Bestand aus frueheren Starts uebernommen
static bool         s_ready = false;
static volatile uint32_t s_sync_err = 0;   // esp_cache_msync fehlgeschlagen (sollte 0 bleiben)
static const char  *s_init_state = "none"; // Ergebnis der Pruefung beim Start (ct_err_init_state)

const char *ct_err_init_state(void) { return s_init_state; }

static uint32_t body_crc(void)
{
    return esp_rom_crc32_le(0, (const uint8_t *)&s_log.b, offsetof(errlog_body_t, crc));
}

static void flush(void)
{
    // Cache -> PSRAM (sonst ginge die Aenderung bei einem Reset verloren). Fehler nur melden.
    // Fehler nur zaehlen (keine Logausgabe: auch aus mcp_rx aufgerufen), Ausgabe in ct_err_init
    if (esp_cache_msync(&s_log, sizeof(s_log), ESP_CACHE_MSYNC_FLAG_DIR_C2M) != ESP_OK) s_sync_err++;
}

static const char *reset_name(esp_reset_reason_t r)
{
    switch (r) {
    case ESP_RST_POWERON:    return "POWERON";
    case ESP_RST_EXT:        return "EXT";
    case ESP_RST_SW:         return "SW";
    case ESP_RST_PANIC:      return "PANIC";
    case ESP_RST_INT_WDT:    return "INT_WDT";
    case ESP_RST_TASK_WDT:   return "TASK_WDT";
    case ESP_RST_WDT:        return "WDT";
    case ESP_RST_DEEPSLEEP:  return "DEEPSLEEP";
    case ESP_RST_BROWNOUT:   return "BROWNOUT";
    case ESP_RST_SDIO:       return "SDIO";
    case ESP_RST_USB:        return "USB";
    case ESP_RST_JTAG:       return "JTAG";
    case ESP_RST_EFUSE:      return "EFUSE";
    case ESP_RST_PWR_GLITCH: return "PWR_GLITCH";
    case ESP_RST_CPU_LOCKUP: return "CPU_LOCKUP";
    default:                 return "UNKNOWN";
    }
}

const char *ct_err_src_name(int src)
{
    static const char *const names[CT_ERR_SRC_COUNT] = { "boot", "sd", "evt", "can", "cfg", "wifi" };
    return (src >= 0 && src < CT_ERR_SRC_COUNT) ? names[src] : "?";
}

#if CT_ERR_TEST
// Testschritt im internen RTC-Speicher (ueberlebt Software-Reset sicher, unabhaengig vom PSRAM-Ergebnis)
static RTC_NOINIT_ATTR uint32_t s_test_magic, s_test_stage;
#define ERRT_MAGIC 0x54525245u   // "ERRT"

static void errt_cb(void *arg)
{
    (void)arg;
    if (s_test_stage == 0) {
        s_test_stage = 1;
        ct_err_add(CT_ERR_BOOT, 0, "ERR TEST: software reset now");
        esp_restart();
    } else if (s_test_stage == 1) {
        s_test_stage = 2;
        ct_err_add(CT_ERR_BOOT, 0, "ERR TEST: crash (abort) now");
        abort();
    } else {
        ct_err_add(CT_ERR_BOOT, 0, "ERR TEST: done");
    }
}

static void errt_start(esp_reset_reason_t r)
{
    if (s_test_magic != ERRT_MAGIC || r == ESP_RST_POWERON) { s_test_magic = ERRT_MAGIC; s_test_stage = 0; }
    ESP_LOGW(TAG, "FEHLERSPEICHER-TEST: Schritt %" PRIu32 " in 60 s (0 = SW-Reset, 1 = Absturz, 2 = Ende)",
             s_test_stage);
    static esp_timer_handle_t t;
    const esp_timer_create_args_t a = { .callback = errt_cb, .name = "errt" };
    if (esp_timer_create(&a, &t) == ESP_OK) esp_timer_start_once(t, 60 * 1000000LL);
}
#endif

void ct_err_init(void)
{
    errlog_body_t *b = &s_log.b;
    bool valid = b->magic == ERRLOG_MAGIC && b->version == ERRLOG_VERSION && b->n <= CT_ERR_N &&
                 b->head < CT_ERR_N && b->crc == body_crc();
    // Diagnose: warum verworfen? "magic" = Bereich geloescht/zufaellig (Speicher nicht erhalten),
    // "crc" = Kennwort da, Inhalt veraendert (z.B. Cache-Zeile nicht zurueckgeschrieben), "layout" = andere Version
    s_init_state = valid ? "kept" : b->magic != ERRLOG_MAGIC ? "magic" :
                   (b->version != ERRLOG_VERSION || b->n > CT_ERR_N || b->head >= CT_ERR_N) ? "layout" : "crc";
    if (valid) {
        b->boot++;
        s_kept = true;
    } else {
        memset(&s_log, 0, sizeof(s_log));
        b->magic = ERRLOG_MAGIC; b->version = ERRLOG_VERSION; b->boot = 1;
    }
    b->crc = body_crc();
    flush();
    s_ready = true;
    esp_reset_reason_t r = esp_reset_reason();
    ESP_LOGI(TAG, "Fehlerspeicher: %s (%s), Start %u, %" PRIu32 " Eintraege, Reset-Grund %s%s",
             valid ? "Bestand uebernommen" : "neu", s_init_state, b->boot, b->n, reset_name(r),
             s_sync_err ? " - CACHE-RUECKSCHREIBEN FEHLGESCHLAGEN" : "");
    ct_err_add(CT_ERR_BOOT, (int32_t)r, "start, reset reason %s", reset_name(r));
#if CT_ERR_TEST
    errt_start(r);
#endif
}

void ct_err_add(ct_err_src_t src, int32_t code, const char *fmt, ...)
{
    if (!s_ready) return;
    char txt[CT_ERR_TXT];
    va_list ap; va_start(ap, fmt); vsnprintf(txt, sizeof(txt), fmt, ap); va_end(ap);
    int64_t now_ms = esp_timer_get_time() / 1000;
    time_t  t = time(NULL);
    int64_t epoch = (t > 1767225600) ? (int64_t)t : 0;      // ab 2026-01-01 plausibel, sonst unbekannt

    errlog_body_t *b = &s_log.b;
    taskENTER_CRITICAL(&s_mux);
    // Gleiche Meldung im selben Start nur hochzaehlen - im ganzen Ring, nicht nur der letzte Eintrag: sonst
    // fuellen abwechselnde Wiederholungen (z.B. FIFO-Ueberlauf CAN_0/CAN_1 in einer Flut) die 16 Plaetze und
    // verdraengen seltene, wichtige Eintraege
    ct_err_entry_t *same = NULL;
    for (uint32_t i = 0; i < b->n; i++) {
        ct_err_entry_t *x = &b->e[i];
        if (x->boot == b->boot && x->src == src && x->code == code && !strcmp(x->txt, txt)) { same = x; break; }
    }
    if (same) {
        same->count++;
        same->last_t_ms = now_ms;
    } else {
        ct_err_entry_t *e = &b->e[b->head];
        memset(e, 0, sizeof(*e));
        e->seq = b->seq++; e->boot = b->boot; e->src = (uint8_t)src; e->count = 1; e->code = code;
        e->t_ms = e->last_t_ms = now_ms; e->epoch = epoch;
        memcpy(e->txt, txt, sizeof(e->txt));
        b->head = (uint16_t)((b->head + 1) % CT_ERR_N);
        if (b->n < CT_ERR_N) b->n++;
        b->total++;
    }
    b->crc = body_crc();
    taskEXIT_CRITICAL(&s_mux);
    flush();
    // Bewusst KEINE Logausgabe hier: ct_err_add wird auch aus mcp_rx aufgerufen, und eine UART-Ausgabe dort
    // blockiert den Empfang (15.12.2026, Chip-FIFO-Ueberlauf). Die Aufrufer loggen selbst (ggf. ueber dlog).
}

int ct_err_get(ct_err_entry_t *out, int max, uint32_t *total, uint16_t *boot, bool *kept)
{
    errlog_body_t *b = &s_log.b;
    int k = 0;
    taskENTER_CRITICAL(&s_mux);
    int n = (int)b->n;
    int first = (b->head + CT_ERR_N - n) % CT_ERR_N;        // aeltester Eintrag
    for (int i = 0; i < n && k < max; i++) out[k++] = b->e[(first + i) % CT_ERR_N];
    if (total) *total = b->total;
    if (boot)  *boot  = b->boot;
    taskEXIT_CRITICAL(&s_mux);
    if (kept) *kept = s_kept;
    return k;
}
