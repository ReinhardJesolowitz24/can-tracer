// ============================================================================
//  WLAN-Station (DHCP-Client) + HTTP-Server (nur lesend) fuer den CAN-Tracer.
//  WLAN-Funk laeuft auf dem ESP32-C6 (esp_hosted 1.4 ueber SDIO, passend zur
//  Werks-Firmware des C6), der P4 nutzt die normale esp_wifi-API (esp_wifi_remote).
//
//  Schritt 1 (Machbarkeit): GET /api/ids  -> JSON-Liste aller gesehenen IDs
//
//  Sicherheitsregeln:
//   - nur lesend: keine Sende-/Umschalt-Funktionen ueber WLAN
//   - WLAN standardmaessig aus, eigener Task mit niedriger Prioritaet
//   - ACHTUNG esp_hosted 1.4: haengt der C6 (SDIO), startet der Treiber den P4 neu
//     (nicht abschaltbar) -> laufende Aufnahme waere dann unterbrochen
// ============================================================================
#include "can_wifi.h"
#include "can_trace_view.h"
#include "can_tracer.h"
#include "can_dbc.h"
#include "esp_wifi.h"
#include "esp_netif.h"
#include "esp_event.h"
#include "esp_http_server.h"
#include "esp_timer.h"
#include "esp_log.h"
#include "esp_heap_caps.h"
#include "ct_hosted_patch.h"      // Zaehler der lokal gepatchten esp_hosted-Kopie
#include "can_time.h"             // Uhrzeit per NTP vom Gateway
#include "can_evt.h"              // Event-Trace-Bilanz in /api/ids
#include "can_cfg.h"              // 11.12.2026: WLAN-Zugang, Profile, Konfig-Hinweise von der SD-Karte
#include "can_errlog.h"           // 17.12.2026: Fehlerspeicher (/api/errors)
#include <time.h>
#include "esp_system.h"           // esp_reset_reason
#include "esp_app_desc.h"         // Firmware-Kennung (ELF-SHA-256, Build-Zeit)
#include "rom/cache.h"            // Cache_WriteBack_Addr: liegt der ROM-Patch (IDF 5.5.5) im Image?
#include "soc/soc.h"              // SOC_IROM_MASK_LOW/HIGH (ROM-Adressbereich)
#include "nvs_flash.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include <string.h>
#include <stdio.h>
#include <inttypes.h>
#include <stdarg.h>
#include <dirent.h>
#include <fcntl.h>
#include <unistd.h>
#include <sys/stat.h>
#include "esp_vfs_fat.h"
#include "bsp/esp-bsp.h"          // BSP_SD_MOUNT_POINT
#include <stdlib.h>

static const char *TAG = "can_wifi";

static volatile can_wifi_state_t s_state   = CAN_WIFI_OFF;
static volatile int              s_req     = -1;     // -1 keiner, 0 aus, 1 an
static volatile bool             s_want    = false;  // WLAN soll an sein (Reconnect erlaubt)
static volatile int64_t          s_retry_at = 0;     // esp_timer-Zeit fuer naechsten Verbindungsversuch, 0 = keiner
static volatile bool             s_connect_req = false; // STA_START gesehen -> wifi_task soll verbinden
static volatile uint32_t         s_ntp_gw  = 0;      // Gateway aus DHCP -> wifi_task startet NTP (0 = nichts zu tun)
static char                      s_ip[16]  = "";
static bool                      s_inited  = false;
static httpd_handle_t            s_httpd   = NULL;
static TaskHandle_t              s_task    = NULL;

// ---------- HTTP ----------
// Antworten werden komplett in einem PSRAM-Puffer aufgebaut und mit EINEM send verschickt
// (vorher ~40 Einzel-Chunks je Anfrage). httpd bedient Anfragen nacheinander -> static ok.
#define OUT_CAP   (48 * 1024)
#define SNAP_MAX  128

typedef struct { char *b; size_t n; bool ovf; } out_t;
static char          *s_outbuf = NULL;
static can_id_info_t *s_snap   = NULL;

static void out_printf(out_t *o, const char *fmt, ...)
{
    if (o->ovf) return;
    va_list ap; va_start(ap, fmt);
    int k = vsnprintf(o->b + o->n, OUT_CAP - o->n, fmt, ap);
    va_end(ap);
    if (k < 0 || (size_t)k >= OUT_CAP - o->n) { o->ovf = true; return; }
    o->n += k;
}

// JSON-String inkl. Anfuehrungszeichen, mit Escaping
static void out_jstr(out_t *o, const char *s)
{
    out_printf(o, "\"");
    for (; s && *s && !o->ovf; s++) {
        unsigned char ch = (unsigned char)*s;
        if (ch == '"' || ch == '\\') out_printf(o, "\\%c", ch);
        else if (ch < 0x20)          out_printf(o, "\\u%04x", ch);
        else                         out_printf(o, "%c", ch);
    }
    out_printf(o, "\"");
}

static void out_hex(out_t *o, const uint8_t *d, int len)
{
    out_printf(o, "\"");
    for (int i = 0; i < len && !o->ovf; i++) out_printf(o, "%02X", d[i]);
    out_printf(o, "\"");
}

// gemeinsame Felder einer ID (ohne schliessende Klammer)
static void out_id(out_t *o, const can_id_info_t *c, int64_t now, const dbc_msg_t *m)
{
    int64_t age_ms = c->last_ts_us ? (now - c->last_ts_us) / 1000 : -1;
    out_printf(o, "{\"id\":\"0x%0*" PRIX32 "\",\"ext\":%s,\"fd\":%s,\"len\":%u,\"count\":%" PRIu64
                  ",\"dt_ms\":%.1f,\"age_ms\":%" PRId64 ",\"data\":",
               c->ext ? 8 : 3, c->id, c->ext ? "true" : "false", c->fd ? "true" : "false",
               c->len, c->count, c->dt_us / 1000.0, age_ms);
    out_hex(o, c->data, c->len);
    if (m) { out_printf(o, ",\"name\":"); out_jstr(o, m->name); }
}

static bool http_bufs(httpd_req_t *req)
{
    if (!s_outbuf) s_outbuf = heap_caps_malloc(OUT_CAP, MALLOC_CAP_SPIRAM);
    if (!s_snap)   s_snap   = heap_caps_malloc(SNAP_MAX * sizeof(can_id_info_t), MALLOC_CAP_SPIRAM);
    if (s_outbuf && s_snap) return true;
    httpd_resp_send_err(req, HTTPD_500_INTERNAL_SERVER_ERROR, "out of memory");
    return false;
}

static esp_err_t send_json(httpd_req_t *req, out_t *o)
{
    if (o->ovf) { httpd_resp_send_err(req, HTTPD_500_INTERNAL_SERVER_ERROR, "response too large"); return ESP_FAIL; }
    httpd_resp_set_type(req, "application/json; charset=utf-8");   // "°C" auch fuer Nicht-Browser-Clients
    httpd_resp_set_hdr(req, "Cache-Control", "no-store");
    return httpd_resp_send(req, o->b, o->n);
}

// Webseite (main/web/index.html, per EMBED_TXTFILES eingebettet)
extern const char index_html_start[] asm("_binary_index_html_start");
extern const char index_html_end[]   asm("_binary_index_html_end");

static esp_err_t root_get(httpd_req_t *req)
{
    httpd_resp_set_type(req, "text/html; charset=utf-8");
    httpd_resp_set_hdr(req, "Cache-Control", "no-cache");
    return httpd_resp_send(req, index_html_start, strlen(index_html_start));
}

// GET /api/ids : alle IDs mit Rohdaten
// Reset-Grund des letzten Starts (Langzeittest: Neustart erkennen UND Ursache sehen)
static const char *reset_reason_str(esp_reset_reason_t r)
{
    switch (r) {
    case ESP_RST_POWERON:   return "POWERON";
    case ESP_RST_EXT:       return "EXT";
    case ESP_RST_SW:        return "SW";
    case ESP_RST_PANIC:     return "PANIC";
    case ESP_RST_INT_WDT:   return "INT_WDT";
    case ESP_RST_TASK_WDT:  return "TASK_WDT";
    case ESP_RST_WDT:       return "WDT";
    case ESP_RST_DEEPSLEEP: return "DEEPSLEEP";
    case ESP_RST_BROWNOUT:  return "BROWNOUT";
    case ESP_RST_SDIO:      return "SDIO";
    case ESP_RST_USB:       return "USB";
    case ESP_RST_JTAG:      return "JTAG";
    case ESP_RST_EFUSE:     return "EFUSE";
    case ESP_RST_PWR_GLITCH:return "PWR_GLITCH";
    case ESP_RST_CPU_LOCKUP:return "CPU_LOCKUP";
    default:                return "UNKNOWN";
    }
}

// 17.12.2026 Stufe 7: Kanal der Live-Ansicht aus "?ch=0/1" (nur lesend, aendert am Tracer nichts);
// ohne/ungueltig = der auf dem Display angezeigte Kanal. Einkanalig zaehlt nur der gewaehlte Kanal.
static int req_view_ch(httpd_req_t *req)
{
    char q[64] = "", v[8] = "";
    int ch = can_trace_view_channel();
    if (can_tracer_dual_channel() < 0) return ch;
    if (httpd_req_get_url_query_str(req, q, sizeof(q)) == ESP_OK &&
        httpd_query_key_value(q, "ch", v, sizeof(v)) == ESP_OK && (v[0] == '0' || v[0] == '1') && !v[1])
        ch = v[0] - '0';
    return ch;
}

static esp_err_t ids_get(httpd_req_t *req)
{
    if (!http_bufs(req)) return ESP_FAIL;
    int     vch   = req_view_ch(req);
    int     n     = can_trace_view_snapshot(vch, s_snap, SNAP_MAX);
    int64_t now   = esp_timer_get_time();
    can_profile_t prof = (can_profile_t)vch;                // Profil = Kanal (Cn.CFG)
    const dbc_table_t *dbt = &can_cfg_profile(prof)->dbc;  // DBC des Kanalprofils (NULL-Tabelle = keine)
    bool    names = dbt->msgs != NULL;
    out_t   o     = { .b = s_outbuf };

    out_printf(&o, "{\"uptime_ms\":%" PRId64 ",\"profile\":", now / 1000);
    out_jstr(&o, can_tracer_profile_name(prof));
    // 08.12.2026: Speicher-Telemetrie (Dauertest; esp_hosted-Absturz bei erschoepftem DMA-RAM)
    {
        const uint32_t caps = MALLOC_CAP_DMA | MALLOC_CAP_INTERNAL;
        ct_hosted_stats_t hs;
        ct_hosted_get_stats(&hs);
        out_printf(&o, ",\"mem\":{\"dma\":%u,\"dma_min\":%u,\"dma_blk\":%u,\"int\":%u,"
                       "\"rx_drop\":%" PRIu32 ",\"tx_drop\":%" PRIu32 ",\"pool\":%" PRIu32 ",\"pool_fail\":%" PRIu32
                       ",\"pool_rx\":%" PRIu32 ",\"pool_tx\":%" PRIu32 ",\"budget_hit\":%" PRIu32
                       ",\"sbuf0\":%" PRIu32 ",\"sbuf1\":%" PRIu32 ",\"stream_max\":%" PRIu32
                       ",\"stream_grow\":%" PRIu32 ",\"stream_grow_at_s\":%" PRIu32 ",\"stream_pkts_max\":%" PRIu32
                       ",\"rx_pkts\":%" PRIu32 ",\"rx_mcast\":%" PRIu32 ",\"stream_drop\":%" PRIu32 "}",
                   (unsigned)heap_caps_get_free_size(caps), (unsigned)heap_caps_get_minimum_free_size(caps),
                   (unsigned)heap_caps_get_largest_free_block(caps),
                   (unsigned)heap_caps_get_free_size(MALLOC_CAP_INTERNAL),
                   hs.rx_drop, hs.tx_drop, hs.pool_blocks, hs.pool_fail,
                   hs.pool_rx, hs.pool_tx, hs.budget_hit,
                   hs.sbuf0, hs.sbuf1, hs.stream_max,
                   hs.stream_grow, hs.stream_grow_at_s, hs.stream_pkts_max,
                   hs.rx_pkts, hs.rx_mcast, hs.stream_drop);
    }
    // 08.12.2026: Diagnose fuer Langzeittests ohne seriellen Monitor (nur lesend)
    {
        can_diag_t d; can_tracer_get_diag(&d);
        uint32_t nm_ok, nm_fail; can_tracer_get_nm_tx_stats(&nm_ok, &nm_fail);
        out_printf(&o, ",\"diag\":{\"rx\":%" PRIu64 ",\"drops\":%" PRIu32 ",\"hw_ovf\":%" PRIu32 ",\"isr\":%" PRIu32
                       ",\"rec\":%u,\"tec\":%u,\"flags\":%u,\"ch_ok\":%s,\"nm_ok\":%" PRIu32 ",\"nm_fail\":%" PRIu32 "}",
                   d.rx, g_can_drops, g_can_hw_ovf, d.isr, d.rec, d.tec, d.flags, d.ch_ok ? "true" : "false",
                   nm_ok, nm_fail);
        // 16.12.2026: Statusabfragen des Empfangs (Frames je Abfrage aus Differenzen von rx und sta)
        out_printf(&o, ",\"rd\":{\"batch\":%s,\"sta\":%" PRIu32 ",\"ci_bad\":%" PRIu32 ",\"stale\":%" PRIu32
                       ",\"spi_khz\":%d,\"spi_chk\":%" PRIu32 ",\"spi_err\":%" PRIu32 "}",
                   d.batch_ok ? "true" : "false", d.sta_reads, d.ci_bad, d.stale, d.spi_khz, d.spi_chk, d.spi_err);
        // 10.12.2026: Hardware-Zeitstempel (Abgleich-Abweichung, Neuabgleiche, Ersatz-/Rueckwaerts-Faelle)
        out_printf(&o, ",\"ts\":{\"hw\":%s,\"err_us\":%" PRId32 ",\"resync\":%" PRIu32 ",\"fallback\":%" PRIu32
                       ",\"back\":%" PRIu32 ",\"torn\":%" PRIu32 "}", d.ts_hw ? "true" : "false", d.ts_err_us,
                   d.ts_resync, d.ts_fallback, d.ts_back, d.ts_torn);
        // 16.12.2026 Zweikanal: Partner-Chip (nur im DUAL-Betrieb)
        if (d.dual)
            out_printf(&o, ",\"dual\":{\"ch\":%u,\"ok\":%s,\"rx\":%" PRIu64 ",\"hw_ovf\":%" PRIu32 ",\"ts_err_us\":%" PRId32
                           ",\"q_drops\":%" PRIu32 ",\"q_rx\":%" PRIu64 ",\"q_marked\":%" PRIu64 ",\"q_bad\":%" PRIu32 "}",
                       d.ch2, d.ok2 ? "true" : "false", d.rx2, d.ovf2, d.ts_err2_us,
                       d.q2_drops, d.q2_rx, d.q2_marked, d.q2_bad);
        // 17.12.2026 Stufe 6: "log" = Aufnahme des gewaehlten Kanals, "log1" = mitlesender Kanal (nur Zweikanal)
        for (int s = 0; s < 2; s++) {
            can_log_stats_t ls;
            if (!can_log_get_stats(s, &ls)) continue;
            out_printf(&o, ",\"%s\":{\"ch\":%d,\"on\":%s,\"file\":", s ? "log1" : "log", ls.ch, ls.on ? "true" : "false");
            if (ls.name[0]) out_jstr(&o, ls.name); else out_printf(&o, "null");
            out_printf(&o, ",\"lines\":%" PRIu64 ",\"drops\":%" PRIu32 ",\"wr_err\":%" PRIu32
                           ",\"max_wr_ms\":%" PRIu32 ",\"max_wr_at_s\":%" PRIu32
                           ",\"parts\":%" PRIu32 ",\"file_bytes\":%" PRIu32
                           ",\"sb_size\":%" PRIu32 ",\"sb_max\":%" PRIu32 ",\"sb_now\":%" PRIu32 "}",
                       ls.lines, ls.drops, ls.wr_err, ls.max_wr_ms, ls.max_wr_at_s,
                       ls.parts, ls.file_bytes, ls.sb_size, ls.sb_max, ls.sb_now);
        }
        {
            uint32_t gf, gr;
            can_gui_get_stats(&gf, &gr);
            out_printf(&o, ",\"gui\":{\"frames\":%" PRIu32 ",\"refr\":%" PRIu32 "}", gf, gr);
        }
        {
            // 10.12.2026: Firmware-Kennung zum Gegenpruefen nach dem Flashen. "elf" = Anfang der SHA-256
            // der ELF-Datei (vom Build eingetragen, aendert sich bei jeder Codeaenderung) -> Vergleich mit
            // Get-FileHash build*\lvgl_demo_v9.elf. "sdt" = Stresstest-Variante, "rom_patch" = Cache-
            // Writeback-Patch aktiv (Funktion liegt NICHT mehr im ROM-Adressbereich).
            const esp_app_desc_t *ad = esp_app_get_description();
            char sha[17];
            esp_app_get_elf_sha256(sha, sizeof(sha));
            uintptr_t wb = (uintptr_t)&Cache_WriteBack_Addr;
            bool rom_patch = !(wb >= SOC_IROM_MASK_LOW && wb < SOC_IROM_MASK_HIGH);
#ifndef CT_SD_STRESS
#define CT_SD_STRESS 0
#endif
#ifndef CT_VERLUST_TEST
#define CT_VERLUST_TEST 0
#endif
#ifndef CT_EVT_TEST
#define CT_EVT_TEST 0
#endif
#ifndef CT_FLOOD_TEST
#define CT_FLOOD_TEST 0
#endif
            out_printf(&o, ",\"fw\":{\"elf\":");
            out_jstr(&o, sha);
            out_printf(&o, ",\"ver\":");             // 16.12.2026: Version (git describe beim Bauen), wie im Dateikopf
            out_jstr(&o, ad->version);
            // (17.12.2026 Stufe 7: "dt" = Zweikanal-Testfirmware entfallen, DUAL ist Normalbetrieb -> "mode")
            out_printf(&o, ",\"sdt\":%s,\"vt\":%s,\"et\":%s,\"ft\":%s,\"errt\":%s,\"rom_patch\":%s,\"idf\":",
                       CT_SD_STRESS ? "true" : "false", CT_VERLUST_TEST ? "true" : "false",
                       CT_EVT_TEST ? "true" : "false", CT_FLOOD_TEST ? "true" : "false",
                       CT_ERR_TEST ? "true" : "false", rom_patch ? "true" : "false");
            out_jstr(&o, ad->idf_ver);
            out_printf(&o, ",\"build\":");
            char bt[40];
            snprintf(bt, sizeof(bt), "%s %s", ad->date, ad->time);
            out_jstr(&o, bt);
            out_printf(&o, "}");
        }
        out_printf(&o, ",\"sys\":{\"reset\":");
        out_jstr(&o, reset_reason_str(esp_reset_reason()));
        out_printf(&o, ",\"int_min\":%u,\"psram\":%u,\"psram_min\":%u}",
                   (unsigned)heap_caps_get_minimum_free_size(MALLOC_CAP_INTERNAL),
                   (unsigned)heap_caps_get_free_size(MALLOC_CAP_SPIRAM),
                   (unsigned)heap_caps_get_minimum_free_size(MALLOC_CAP_SPIRAM));
        {   // 17.12.2026: Fehlerspeicher kurz (Eintraege selbst: /api/errors)
            uint32_t et; uint16_t eb; bool ek;
            int en = ct_err_get(NULL, 0, &et, &eb, &ek);
            (void)en;
            out_printf(&o, ",\"err\":{\"boot\":%u,\"kept\":%s,\"total\":%" PRIu32 "}", eb, ek ? "true" : "false", et);
        }
        // 09.12.2026: Uhrzeit (NTP) - "uhr_q" = NTP / RTC / "" (unbekannt)
        char uhr[40];
        const char *q = can_time_format(now, uhr, sizeof(uhr));
        out_printf(&o, ",\"uhr\":");
        out_jstr(&o, uhr);
        out_printf(&o, ",\"uhr_q\":");
        out_jstr(&o, q ? q : "");
        out_printf(&o, ",\"ntp_syncs\":%" PRIu32, can_time_syncs());
        // 11.12.2026: RTC-Diagnose (Knopfzelle): hat die Uhrzeit den Start ueberlebt, wie genau war sie?
        can_time_rtc_diag_t r; can_time_get_rtc_diag(&r);
        out_printf(&o, ",\"rtc\":{\"boot_valid\":%s,\"reset\":%d,\"xtal32k\":%s,\"slow_hz\":%" PRIu32
                       ",\"vbat\":%d,\"ntp_korr_ms\":%" PRId64, r.boot_valid ? "true" : "false", r.reset_reason,
                   r.xtal32k ? "true" : "false", r.slow_hz, r.vbat_state, r.last_corr_ms);
        if (r.first_diff_ms != INT64_MIN) out_printf(&o, ",\"start_abw_ms\":%" PRId64 "}", r.first_diff_ms);
        else                              out_printf(&o, ",\"start_abw_ms\":null}");
        // 11.12.2026: Konfiguration von der SD-Karte (Profile, Hinweise). Keine DBC-Inhalte, kein WLAN-Passwort.
        {
            const can_cfg_general_t *g = can_cfg_general();
            // 17.12.2026 (Stufe 5): profiles[n] = Profil von Kanal CAN_n (Cn.CFG)
            out_printf(&o, ",\"cfg\":{\"sd\":%s,\"wifi\":%s,\"start_channel\":%d,\"profiles\":[",
                       g->sd_ok ? "true" : "false", g->wifi_ok ? "true" : "false", g->start_channel);
            for (int p = 0; p < CAN_PROFILE_COUNT; p++) {
                const can_cfg_profile_t *c = can_cfg_profile(p);
                out_printf(&o, "%s{\"ch\":%d,\"name\":", p ? "," : "", p);
                out_jstr(&o, c->name);
                out_printf(&o, ",\"file\":%s,\"bus_ok\":%s,\"desc\":", c->file_found ? "true" : "false",
                           c->bus_ok ? "true" : "false");
                out_jstr(&o, c->desc);
                out_printf(&o, ",\"nbtcfg\":\"%08" PRIX32 "\",\"dbtcfg\":\"%08" PRIX32 "\",\"dbc_msgs\":%d,\"dbc_sigs\":%d"
                               ",\"dbc_skipped\":%d,\"evt\":%s,\"active\":%s}",
                           c->nbtcfg, c->dbtcfg, c->dbc.n_msgs, c->dbc.n_sigs, c->dbc.skipped,
                           c->evt_ok ? "true" : "false", c->act_ok ? "true" : "false");
            }
            out_printf(&o, "],\"n_msgs\":%d,\"msgs\":[", g->n_msgs);
            for (int i = 0; i < g->n_msgs && i < CFG_MSG_MAX; i++) {
                if (i) out_printf(&o, ",");
                out_jstr(&o, g->msgs[i]);
            }
            out_printf(&o, "]");
            if (can_cfg_dbct_result()) { out_printf(&o, ",\"dbct\":"); out_jstr(&o, can_cfg_dbct_result()); }
            out_printf(&o, "}");
        }
        // 11.12.2026: Event-Trace-Bilanz (Testversion B: auto = automatische Events, davon ignoriert)
        // 17.12.2026 Stufe 6: Summe + je Kanal (ch[n] = Event-Trace von CAN_n, Dateien En_dddd.CSV)
        can_evt_status_t ev; can_evt_get_status(&ev);
        uint32_t et_a, et_b, et_m; can_evt_test_stats(&et_a, &et_b, &et_m);
        out_printf(&o, ",\"evt\":{\"on\":%s,\"busy\":%s,\"files\":%" PRIu32 ",\"ignored\":%" PRIu32
                       ",\"auto\":%" PRIu32 ",\"ign_busy\":%" PRIu32 ",\"ign_max\":%" PRIu32 ",\"ch\":[",
                   ev.on ? "true" : "false", ev.busy ? "true" : "false", ev.files, ev.ignored, et_a, et_b, et_m);
        for (int c = 0; c < CAN_CH_COUNT; c++) {
            can_evt_status_t ec; can_evt_get_status_ch(c, &ec);
            out_printf(&o, "%s{\"avail\":%s,\"on\":%s,\"armed\":%s,\"busy\":%s,\"files\":%" PRIu32
                           ",\"ignored\":%" PRIu32 ",\"last\":", c ? "," : "", ec.avail ? "true" : "false",
                       ec.on ? "true" : "false", ec.armed ? "true" : "false", ec.busy ? "true" : "false",
                       ec.files, ec.ignored);
            if (ec.name[0]) out_jstr(&o, ec.name); else out_printf(&o, "null");
            out_printf(&o, "}");
        }
        out_printf(&o, "]}");
    }
    // 17.12.2026 Stufe 7: mode = CAN0/CAN1/DUAL, ch = Kanal dieser Liste, view = auf dem Display angezeigt
    int dch = can_tracer_dual_channel();
    out_printf(&o, ",\"can\":%d,\"mode\":\"%s\",\"ch\":%d,\"view\":%d,\"active\":%s,\"n\":%d,\"ids\":[",
               can_tracer_get_channel(), dch >= 0 ? "DUAL" : can_tracer_get_channel() ? "CAN1" : "CAN0", vch,
               can_trace_view_channel(), can_tracer_get_active() ? "true" : "false", n);
    for (int i = 0; i < n; i++) {
        if (i) out_printf(&o, ",");
        out_id(&o, &s_snap[i], now, names ? dbc_find(dbt, s_snap[i].id, s_snap[i].ext) : NULL);
        out_printf(&o, "}");
    }
    out_printf(&o, "]}\n");
    return send_json(req, &o);
}

// GET /api/frame?id=0x123[&ext=1] : eine ID mit dekodierten Signalen
static esp_err_t frame_get(httpd_req_t *req)
{
    char q[64] = "", v[16] = "";
    if (httpd_req_get_url_query_str(req, q, sizeof(q)) != ESP_OK ||
        httpd_query_key_value(q, "id", v, sizeof(v)) != ESP_OK) {
        httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "parameter id missing, e.g. /api/frame?id=0x123");
        return ESP_FAIL;
    }
    uint32_t id  = strtoul(v, NULL, 16);
    bool     ext = false;
    if (httpd_query_key_value(q, "ext", v, sizeof(v)) == ESP_OK) ext = (v[0] == '1' || v[0] == 't');

    if (!http_bufs(req)) return ESP_FAIL;
    int vch = req_view_ch(req);                              // Stufe 7: &ch=0/1 im DUAL
    int n = can_trace_view_snapshot(vch, s_snap, SNAP_MAX);
    const can_id_info_t *c = NULL;
    for (int i = 0; i < n; i++) if (s_snap[i].id == id && s_snap[i].ext == ext) { c = &s_snap[i]; break; }
    if (!c) { httpd_resp_send_err(req, HTTPD_404_NOT_FOUND, "ID not seen"); return ESP_FAIL; }

    int64_t now = esp_timer_get_time();
    const dbc_msg_t *m = dbc_find(&can_cfg_profile((can_profile_t)vch)->dbc, c->id, c->ext);
    out_t o = { .b = s_outbuf };
    out_id(&o, c, now, m);
    out_printf(&o, ",\"dbc\":%s,\"signals\":[", m ? "true" : "false");
    bool first = true;
    for (int i = 0; m && i < m->n_sig; i++) {
        const dbc_sig_t *s = &m->sig[i];
        int64_t raw;
        if ((s->flags & DBC_HIDE) || !dbc_raw(s, c->data, c->len, &raw)) continue;
        char val[48];
        dbc_format(s, raw, val, sizeof(val));
        out_printf(&o, "%s{\"n\":", first ? "" : ",");
        out_jstr(&o, s->name);
        out_printf(&o, ",\"v\":");
        out_jstr(&o, val);
        out_printf(&o, ",\"raw\":%" PRId64 "}", raw);
        first = false;
    }
    out_printf(&o, "]}\n");
    return send_json(req, &o);
}

// ---------- SD-Aufzeichnungen (nur lesen/herunterladen, kein Loeschen) ----------
// Erlaubt sind nur die vom Tracer erzeugten Namen Cn_dddd.CSV (Logger) und En_dddd.CSV (Event-Trace),
// n = Kanal (seit Stufe 6), sowie die alten CAN_dddd.CSV / EVT_dddd.CSV. Ein Event-Trace in Arbeit heisst
// .TMP und ist hier unsichtbar -> kein Pfad-Trick.
static bool log_name_ok(const char *n)
{
    int k = can_log_file_kind(n);
    return k == 1 || k == 2;
}

// GET /api/logs : Dateiliste + Kartenbelegung
static esp_err_t logs_get(httpd_req_t *req)
{
    if (!http_bufs(req)) return ESP_FAIL;
    out_t o = { .b = s_outbuf };
    char active[16] = "";
    bool rec = can_log_active_name(active, sizeof(active));

    if (!can_log_sd_mount()) {
        out_printf(&o, "{\"mounted\":false,\"files\":[]}\n");
        return send_json(req, &o);
    }
    uint64_t total = 0, free_b = 0;
    esp_vfs_fat_info(BSP_SD_MOUNT_POINT, &total, &free_b);
    out_printf(&o, "{\"mounted\":true,\"total_mb\":%" PRIu64 ",\"free_mb\":%" PRIu64 ",\"active\":",
               total >> 20, free_b >> 20);
    if (rec) out_jstr(&o, active); else out_printf(&o, "null");
    {   // 17.12.2026 Stufe 6: laufende Datei des mitlesenden Kanals (nur Zweikanal)
        can_log_stats_t l1;
        if (can_log_get_stats(1, &l1)) {
            out_printf(&o, ",\"active1\":");
            if (l1.on && l1.name[0]) out_jstr(&o, l1.name); else out_printf(&o, "null");
        }
    }
    out_printf(&o, ",\"files\":[");

    DIR *d = opendir(BSP_SD_MOUNT_POINT);
    bool first = true;
    if (d) {
        struct dirent *e;
        char path[64];
        while ((e = readdir(d)) != NULL && !o.ovf) {
            if (!log_name_ok(e->d_name)) continue;
            struct stat st;
            snprintf(path, sizeof(path), "%s/%s", BSP_SD_MOUNT_POINT, e->d_name);
            if (stat(path, &st) != 0) continue;
            // 09.12.2026: st_size ist vorzeichenbehaftet 32 Bit -> ab 2 GB negativ. FAT32-Dateien sind
            // hoechstens 4 GB - 1, also als vorzeichenlose 32-Bit-Zahl ausgeben.
            out_printf(&o, "%s{\"name\":\"%s\",\"size\":%" PRIu32 "}", first ? "" : ",", e->d_name,
                       (uint32_t)st.st_size);
            first = false;
        }
        closedir(d);
    }
    out_printf(&o, "]}\n");
    return send_json(req, &o);
}

// GET /log/C0_0001.CSV : Datei herunterladen (in 16-KB-Bloecken)
#define DL_BLOCK (16 * 1024)
static esp_err_t log_download(httpd_req_t *req)
{
    char name[16];
    const char *p = req->uri + strlen("/log/");
    size_t n = strcspn(p, "?");
    if (n >= sizeof(name)) n = sizeof(name) - 1;
    memcpy(name, p, n); name[n] = '\0';
    if (!log_name_ok(name)) { httpd_resp_send_err(req, HTTPD_404_NOT_FOUND, "unknown file"); return ESP_FAIL; }

    if (can_log_is_active(name)) {               // 17.12.2026 Stufe 6: auch die Datei des mitlesenden Kanals
        httpd_resp_set_status(req, "409 Conflict");
        httpd_resp_sendstr(req, "recording still running - stop Log on the tracer first");
        return ESP_FAIL;
    }
    if (!can_log_sd_mount()) { httpd_resp_send_err(req, HTTPD_404_NOT_FOUND, "no SD card"); return ESP_FAIL; }

    static uint8_t *buf = NULL;            // httpd bedient Anfragen nacheinander -> static ok
    if (!buf) buf = heap_caps_aligned_alloc(64, DL_BLOCK, MALLOC_CAP_SPIRAM | MALLOC_CAP_DMA);
    if (!buf) buf = heap_caps_malloc(DL_BLOCK, MALLOC_CAP_SPIRAM);
    if (!buf) { httpd_resp_send_err(req, HTTPD_500_INTERNAL_SERVER_ERROR, "out of memory"); return ESP_FAIL; }

    // Am Tracer kann "Alle Logs loeschen" laufen: dann nicht oeffnen (FATFS ohne Dateisperre)
    if (!can_log_dl_begin()) {
        httpd_resp_set_status(req, "503 Service Unavailable");
        httpd_resp_sendstr(req, "SD card is being cleared");
        return ESP_FAIL;
    }
    char path[64];
    snprintf(path, sizeof(path), "%s/%s", BSP_SD_MOUNT_POINT, name);
    int fd = open(path, O_RDONLY);
    if (fd < 0) { can_log_dl_end(); httpd_resp_send_err(req, HTTPD_404_NOT_FOUND, "file not found"); return ESP_FAIL; }

    char disp[64];
    snprintf(disp, sizeof(disp), "attachment; filename=\"%s\"", name);
    httpd_resp_set_type(req, "text/csv; charset=utf-8");
    httpd_resp_set_hdr(req, "Content-Disposition", disp);

    int64_t t0 = esp_timer_get_time();
    size_t  sum = 0;
    esp_err_t err = ESP_OK;
    for (;;) {
        ssize_t r = read(fd, buf, DL_BLOCK);
        if (r < 0) { err = ESP_FAIL; ESP_LOGW(TAG, "%s: Lesefehler", name); break; }
        if (r == 0) break;
        if (httpd_resp_send_chunk(req, (const char *)buf, r) != ESP_OK) {   // z.B. Download abgebrochen
            err = ESP_FAIL; ESP_LOGW(TAG, "%s: Senden abgebrochen nach %u B", name, (unsigned)sum); break;
        }
        sum += r;
    }
    close(fd);
    can_log_dl_end();
    if (err != ESP_OK) return err;                 // httpd schliesst die Verbindung
    int64_t ms = (esp_timer_get_time() - t0) / 1000;
    ESP_LOGI(TAG, "Download %s: %u B in %" PRId64 " ms (%" PRId64 " KB/s), DMA frei %u B, Tiefststand seit Start %u B",
             name, (unsigned)sum, ms, ms ? (int64_t)sum / ms : 0,
             (unsigned)heap_caps_get_free_size(MALLOC_CAP_INTERNAL | MALLOC_CAP_DMA),
             (unsigned)heap_caps_get_minimum_free_size(MALLOC_CAP_INTERNAL | MALLOC_CAP_DMA));
    return httpd_resp_send_chunk(req, NULL, 0);
}

// GET /api/errors : Fehlerspeicher (17.12.2026, can_errlog.h), aeltester Eintrag zuerst. Nur Ursachen und
// Zahlen, keine CAN-Inhalte. t_ms = Laufzeit im jeweiligen Start ("boot"), time = Uhrzeit falls bekannt.
static esp_err_t errors_get(httpd_req_t *req)
{
    if (!http_bufs(req)) return ESP_FAIL;
    static ct_err_entry_t ent[CT_ERR_N];                 // static: httpd-Stack schonen (ein Server-Task)
    uint32_t total; uint16_t boot; bool kept;
    int n = ct_err_get(ent, CT_ERR_N, &total, &boot, &kept);
    out_t o = { .b = s_outbuf };
    out_printf(&o, "{\"boot\":%u,\"kept\":%s,\"init\":\"%s\",\"total\":%" PRIu32 ",\"n\":%d,\"max\":%d,\"entries\":[",
               boot, kept ? "true" : "false", ct_err_init_state(), total, n, CT_ERR_N);
    for (int i = 0; i < n; i++) {
        const ct_err_entry_t *e = &ent[i];
        out_printf(&o, "%s{\"seq\":%" PRIu32 ",\"boot\":%u,\"src\":\"%s\",\"code\":%" PRId32 ",\"count\":%" PRIu32
                       ",\"t_ms\":%" PRId64 ",\"last_t_ms\":%" PRId64 ",\"time\":",
                   i ? "," : "", e->seq, e->boot, ct_err_src_name(e->src), e->code, e->count, e->t_ms, e->last_t_ms);
        if (e->epoch) {
            char tb[32]; struct tm tm; time_t t = (time_t)e->epoch;
            localtime_r(&t, &tm);
            strftime(tb, sizeof(tb), "%Y-%m-%d %H:%M:%S", &tm);
            out_jstr(&o, tb);
        } else {
            out_printf(&o, "null");
        }
        out_printf(&o, ",\"txt\":");
        out_jstr(&o, e->txt);
        out_printf(&o, "}");
    }
    out_printf(&o, "]}\n");
    return send_json(req, &o);
}

static esp_err_t http_start(void)
{
    httpd_config_t cfg = HTTPD_DEFAULT_CONFIG();
    cfg.task_priority = 2;                    // unterhalb von CAN-Empfang (6) und Logger (5)
    cfg.stack_size    = 8192;                 // vsnprintf mit Gleitkomma
    cfg.max_open_sockets = 4;
    cfg.lru_purge_enable = true;
    cfg.uri_match_fn     = httpd_uri_match_wildcard;   // fuer /log/*
    cfg.send_wait_timeout = 10;                        // s; grosse Downloads ueber langsames WLAN
    esp_err_t err = httpd_start(&s_httpd, &cfg);
    if (err != ESP_OK) return err;
    static const httpd_uri_t u_root  = { .uri = "/",          .method = HTTP_GET, .handler = root_get };
    static const httpd_uri_t u_ids   = { .uri = "/api/ids",   .method = HTTP_GET, .handler = ids_get };
    static const httpd_uri_t u_frame = { .uri = "/api/frame", .method = HTTP_GET, .handler = frame_get };
    static const httpd_uri_t u_logs  = { .uri = "/api/logs",  .method = HTTP_GET, .handler = logs_get };
    static const httpd_uri_t u_dl    = { .uri = "/log/*",     .method = HTTP_GET, .handler = log_download };
    static const httpd_uri_t u_err   = { .uri = "/api/errors", .method = HTTP_GET, .handler = errors_get };
    httpd_register_uri_handler(s_httpd, &u_root);
    httpd_register_uri_handler(s_httpd, &u_ids);
    httpd_register_uri_handler(s_httpd, &u_frame);
    httpd_register_uri_handler(s_httpd, &u_logs);
    httpd_register_uri_handler(s_httpd, &u_dl);
    httpd_register_uri_handler(s_httpd, &u_err);
    return ESP_OK;
}

// ---------- WLAN (Station, DHCP-Client) ----------
#define RETRY_MS 5000      // Pause zwischen Verbindungsversuchen (kein Dauerfeuer bei falschem Passwort)

// Diagnose: wie viel interner (DMA-)RAM nach dem WLAN-Start uebrig bleibt
static void log_heap(const char *wo)
{
    ESP_LOGI(TAG, "%s: intern frei %u B (DMA %u B, groesster DMA-Block %u B)", wo,
             (unsigned)heap_caps_get_free_size(MALLOC_CAP_INTERNAL),
             (unsigned)heap_caps_get_free_size(MALLOC_CAP_INTERNAL | MALLOC_CAP_DMA),
             (unsigned)heap_caps_get_largest_free_block(MALLOC_CAP_INTERNAL | MALLOC_CAP_DMA));
}

static void wifi_event(void *arg, esp_event_base_t base, int32_t id, void *data)
{
    if (base == WIFI_EVENT && id == WIFI_EVENT_STA_START) {
        // NICHT hier esp_wifi_connect() aufrufen: esp_hosted 1.4 vertraegt keine gleichzeitigen
        // RPCs an den C6 (sync_rsp_table ohne Sperre -> zwei Anfragen teilen sich einen Eintrag ->
        // Warten auf geloeschtes Semaphor -> Absturz spinlock_acquire). Alle esp_wifi_*-Aufrufe
        // laufen deshalb nacheinander im wifi_task. Dieser Handler laeuft nach dem Default-Handler
        // (dessen RPCs sind dann fertig) und stoesst nur den Task an.
        if (s_want) { s_connect_req = true; if (s_task) xTaskNotifyGive(s_task); }
    } else if (base == WIFI_EVENT && id == WIFI_EVENT_STA_CONNECTED) {
        ESP_LOGI(TAG, "mit \"%s\" verbunden, warte auf DHCP", can_cfg_general()->ssid);
    } else if (base == WIFI_EVENT && id == WIFI_EVENT_STA_DISCONNECTED) {
        const wifi_event_sta_disconnected_t *d = data;
        s_ip[0] = '\0';
        if (s_want) {
            // haeufige Gruende: 2/15/204 = Passwort/Handshake, 201 = SSID nicht gefunden (2,4 GHz?)
            ESP_LOGW(TAG, "getrennt (Grund %d), neuer Versuch in %d s", d ? d->reason : -1, RETRY_MS / 1000);
            ct_err_add(CT_ERR_WIFI, d ? d->reason : -1, "Wi-Fi disconnected (reason %d), retrying", d ? d->reason : -1);
            s_state    = CAN_WIFI_STARTING;
            s_retry_at = esp_timer_get_time() + RETRY_MS * 1000LL;
            if (s_task) xTaskNotifyGive(s_task);          // Task rechnet die Wartezeit neu
        }
    } else if (base == IP_EVENT && id == IP_EVENT_STA_GOT_IP) {
        const ip_event_got_ip_t *e = data;
        snprintf(s_ip, sizeof(s_ip), IPSTR, IP2STR(&e->ip_info.ip));
        s_state = CAN_WIFI_ON;
        ESP_LOGI(TAG, "IP %s -> http://%s/api/ids", s_ip, s_ip);
        ct_hosted_prealloc();   // Stufe 3: falls ein Pool erst jetzt existiert (idempotent, fuellt nur auf)
        log_heap("nach IP");
        s_ntp_gw = e->ip_info.gw.addr;                    // NTP im wifi_task starten (Router = Zeitserver)
        if (s_task) xTaskNotifyGive(s_task);
    }
}

static esp_err_t wifi_init_once(void)
{
    esp_err_t err = nvs_flash_init();                   // esp_wifi braucht NVS
    if (err == ESP_ERR_NVS_NO_FREE_PAGES || err == ESP_ERR_NVS_NEW_VERSION_FOUND) {
        nvs_flash_erase();
        err = nvs_flash_init();
    }
    if (err != ESP_OK) { ESP_LOGE(TAG, "nvs_flash_init: %s", esp_err_to_name(err)); return err; }

    err = esp_netif_init();
    if (err != ESP_OK) return err;
    err = esp_event_loop_create_default();
    if (err != ESP_OK && err != ESP_ERR_INVALID_STATE) return err;
    esp_netif_t *sta = esp_netif_create_default_wifi_sta();
    if (sta) esp_netif_set_hostname(sta, CAN_WIFI_HOSTNAME);

    wifi_init_config_t wcfg = WIFI_INIT_CONFIG_DEFAULT();
    // SPIRAM_TRY_ALLOCATE_WIFI_LWIP (nur fuer lwIP auf dem P4 gedacht) schaltet die Vorgaben auf
    // statische TX- + Cache-TX-Puffer um. Diese Werte gehen per RPC an den C6 -> dort bewusst der
    // bewaehrte Stand ohne die Option: 32 dynamische TX-Puffer, kein Cache-TX.
    wcfg.tx_buf_type        = 1;    // dynamisch
    wcfg.static_tx_buf_num  = 0;
    wcfg.dynamic_tx_buf_num = 32;
    wcfg.cache_tx_buf_num   = 0;
    wcfg.feature_caps      &= ~(uint64_t)CONFIG_FEATURE_CACHE_TX_BUF_BIT;
    err = esp_wifi_init(&wcfg);                          // hier spricht der P4 zum ersten Mal mit dem C6
    if (err != ESP_OK) { ESP_LOGE(TAG, "esp_wifi_init: %s (C6/esp_hosted?)", esp_err_to_name(err)); return err; }
    esp_wifi_set_storage(WIFI_STORAGE_RAM);
    esp_event_handler_register(WIFI_EVENT, ESP_EVENT_ANY_ID, wifi_event, NULL);
    esp_event_handler_register(IP_EVENT, IP_EVENT_STA_GOT_IP, wifi_event, NULL);
    return ESP_OK;
}

static esp_err_t wifi_sta_start(void)
{
    esp_err_t err = esp_wifi_set_mode(WIFI_MODE_STA);
    if (err != ESP_OK) return err;

    wifi_config_t wc = {0};
    strlcpy((char *)wc.sta.ssid,     can_cfg_general()->ssid,     sizeof(wc.sta.ssid));
    strlcpy((char *)wc.sta.password, can_cfg_general()->password, sizeof(wc.sta.password));
    wc.sta.threshold.authmode = WIFI_AUTH_WPA2_PSK;     // nichts Schwaecheres als WPA2 annehmen
    wc.sta.sae_pwe_h2e        = WPA3_SAE_PWE_BOTH;      // WPA2/WPA3-Mischbetrieb am Router ok
    err = esp_wifi_set_config(WIFI_IF_STA, &wc);
    if (err != ESP_OK) return err;
    // Modem-Sleep aus: sonst wartet jede Anfrage bis zum naechsten Beacon (~100-300 ms).
    // VOR esp_wifi_start(): danach laufen Event-Handler mit eigenen RPCs (z.B. MAC abfragen) parallel.
    esp_err_t ps = esp_wifi_set_ps(WIFI_PS_NONE);
    if (ps != ESP_OK) ESP_LOGW(TAG, "esp_wifi_set_ps(NONE): %s (Antworten evtl. traege)", esp_err_to_name(ps));
    return esp_wifi_start();                             // -> STA_START -> wifi_task: esp_wifi_connect()
}

static void wifi_stop_all(void)
{
    s_want     = false;
    s_retry_at = 0;
    s_connect_req = false;
    if (s_httpd) { httpd_stop(s_httpd); s_httpd = NULL; }
    if (s_inited) esp_wifi_stop();
    s_ip[0] = '\0';
}

static void wifi_task(void *arg)
{
    for (;;) {
        TickType_t wait = portMAX_DELAY;
        if (s_retry_at) {
            int64_t ms = (s_retry_at - esp_timer_get_time()) / 1000;
            wait = ms > 0 ? pdMS_TO_TICKS(ms) : 0;
        }
        ulTaskNotifyTake(pdTRUE, wait);
        int req = s_req; s_req = -1;

        if (req == 1 && (s_state == CAN_WIFI_OFF || s_state == CAN_WIFI_ERROR)) {
            if (!can_cfg_general()->wifi_ok) {
                ESP_LOGE(TAG, "keine SSID: [wifi] ssid/password in TRACER.CFG (SD-Karte) eintragen");
                s_state = CAN_WIFI_ERROR;
                continue;
            }
            s_state = CAN_WIFI_STARTING;
            s_want  = true;
            log_heap("vor WLAN-Start");
            esp_err_t err = ESP_OK;
            if (!s_inited) {
                err = wifi_init_once(); s_inited = (err == ESP_OK);
                // Stufe 3: WLAN-Pools jetzt (Transport steht) bis zum Budget fest anlegen
                if (s_inited) ct_hosted_prealloc();
            }
            if (err == ESP_OK) err = http_start();
            if (err == ESP_OK) err = wifi_sta_start();
            if (err == ESP_OK) {
                ESP_LOGI(TAG, "verbinde mit \"%s\" ...", can_cfg_general()->ssid);
                log_heap("nach WLAN-Init");
            } else {
                ESP_LOGE(TAG, "WLAN-Start fehlgeschlagen: %s", esp_err_to_name(err));
                ct_err_add(CT_ERR_WIFI, err, "Wi-Fi start failed (%s)", esp_err_to_name(err));
                wifi_stop_all();
                s_state = CAN_WIFI_ERROR;
            }
        } else if (req == 0 && s_state != CAN_WIFI_OFF) {
            wifi_stop_all();
            s_state = CAN_WIFI_OFF;
            ESP_LOGI(TAG, "WLAN aus");
        } else if (s_want && s_retry_at && esp_timer_get_time() >= s_retry_at) {
            s_retry_at = 0;
            esp_wifi_connect();
        }
        if (s_want && s_connect_req) {                   // STA gestartet -> verbinden (hier, nicht im Event)
            s_connect_req = false;
            esp_wifi_connect();
        }
        if (s_ntp_gw) {                                  // nur lwIP, keine esp_wifi-RPCs
            uint32_t gw = s_ntp_gw; s_ntp_gw = 0;
            can_time_start_sntp(gw);
        }
    }
}

// ---------- Public ----------
void can_wifi_set_enabled(bool on)
{
    if (!s_task) {
        // niedrige Prioritaet, kein Kern-Pinning: darf CAN-Empfang/Logger nie verdraengen
        xTaskCreate(wifi_task, "can_wifi", 6144, NULL, 2, &s_task);
    }
    s_req = on ? 1 : 0;
    xTaskNotifyGive(s_task);
}

can_wifi_state_t can_wifi_get_state(void) { return s_state; }
const char      *can_wifi_ssid(void)      { return can_cfg_general()->ssid; }
const char      *can_wifi_ip(void)        { return s_ip; }
