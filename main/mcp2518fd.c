// ============================================================================
//  MCP2518FD CAN-FD Listen-Only-Empfaenger ueber SPI  (Waveshare 2-CH CAN FD HAT)
//  Auf HW verifiziert 2026-07-03 (CAN-FD-Bus 500k/2M, Abgleich mit einem Referenz-Interface).
//  2026-12-07: INT-Fix (MODIE->RXOVIE, MODIF wird geloescht), FIFO 28, HW-Overflow-Zaehler.
//  2026-12-07: Aktiv-Modus (opt-in): Normal-Mode (ACK) + zyklische Keep-Alive-Botschaft ueber TXQ.
//              Default bleibt Listen Only (null Bus-Einfluss).
//  2026-12-11: Profile (Bit-Timing, Keep-Alive) aus der SD-Konfiguration (can_cfg.h) statt fest im Code.
//  2026-12-16: Zustand je Chip in einer Kanal-Struktur (mcp_ch_t) statt in Einzelvariablen - Vorbereitung
//              fuer den Zweikanalbetrieb. Weiterhin ist genau EIN Kanal aktiv (s_c), Verhalten unveraendert.
//  2026-12-16: Zweikanal-Test (CT_DUAL_TEST): der andere Chip (s_c2) liest im Listen Only mit, Frames nur
//              gezaehlt. Beide INT-Pins wecken denselben Empfangs-Task (s_rx_wake).
//  2026-12-16: Schlankerer Lesepfad (Zweikanal-Flut: Empfangs-Task liess can_ingest verhungern): mehrere
//              Frames je Statusabfrage (rx_avail), UINC als 1-Byte-Schreiben, SPI-Bus dauerhaft belegt,
//              "leer" ueber den INT-Pegel. Altobjekt-Probe ueber Zeitstempel (Errata FIFOCI, im Flut-Test
//              2x 26 alte Frames in der Datei).
//  2026-12-16: SPI-Takt 10 -> 16 MHz (Datenblatt: <= 0,85 x SYSCLK/2 = 17 MHz) + laufende Leitungspruefung
//              (spi_check, 1x/s je Chip, Zaehler spi_err).
//  2026-12-17: Stufe 7: Zweikanal-Betrieb (DUAL) im laufenden Betrieb waehlbar (CAN 0 -> CAN 1 -> DUAL), statt
//              eigener Testfirmware. Im DUAL ist CAN_0 der gewaehlte Kanal (s_c), CAN_1 der Partner (s_c2).
//              Aktiv-Modus im DUAL fuer jeden Kanal, dessen Profil [active] hat (je eigene Keep-Alive).
//
//  Fuellt dieselbe g_can_rx_q / can_trace_t wie das TWAI-Backend, damit
//  can_trace_view.c unveraendert bleibt.
//
//  Referenz: MCP2518FD Datasheet DS20006027B + ACAN2517FD (C:\Data\CAN_FD_SPI)
// ============================================================================
#include "can_tracer.h"
#if USE_MCP2518FD

#include "driver/spi_master.h"
#include "driver/gpio.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/semphr.h"
#include "esp_timer.h"
#include "esp_log.h"
#include "esp_attr.h"
#include "esp_heap_caps.h"
#include "ct_hosted_patch.h"   // Zaehler aus der lokal gepatchten esp_hosted-Kopie
#include "can_vt.h"            // nur Verlust-Testfirmware (CT_VERLUST_TEST), sonst leer
#include "can_cfg.h"           // Profile (Bit-Timing, Keep-Alive) von der SD-Karte
#include "can_errlog.h"        // 17.12.2026: Fehlerspeicher (ct_err_add ohne Logausgabe -> auch in mcp_rx erlaubt)
#include "can_flood_test.h"    // nur Flut-Testfirmware (CT_FLOOD_TEST), sonst leer
#if CT_FLOOD_TEST
#include "esp_random.h"
#endif
#include <string.h>
#include <inttypes.h>
#include <stdarg.h>
#include <stdio.h>

// --- Verdrahtung P4 <-> HAT, alles ueber die gelbe HAT-Messleiste ----------
// IO46/47/48 sind auf dem P4-Board nicht als SPI nutzbar (board-intern belegt).
// HAT-Jumper VIOA/VIOB MUESSEN auf 3V3 stehen (P4 nicht 5-V-tolerant; bis 08.12.2026 standen
// sie auf 5V -> INT_1 hatte 4,7 V).
// 16.12.2026: Jeder Kanal hat seinen eigenen SPI-Host (CAN_0 = SPI2, CAN_1 = SPI3), Vorbereitung fuer den
// Zweikanalbetrieb. Ein Kanal wird beim ersten Waehlen angeschlossen und bleibt es dann; die Pins eines nie
// gewaehlten Kanals bleiben unberuehrt (wer nur CAN_0 verdrahtet, merkt nichts). Weiterhin empfaengt nur EIN
// Kanal: der andere Chip steht nach Reset im Configuration-Mode (kein ACK, keine Interrupts).
// Bis 16.12.2026 teilten sich beide Kanaele SPI2; beim Umschalten wurde der Bus abgebaut und neu aufgebaut.
typedef struct { int sclk, mosi, miso, cs, irq; spi_host_device_t host; } ch_pins_t;
static const ch_pins_t s_pins[CAN_CH_COUNT] = {
    { .sclk = 51, .mosi = 52, .miso = 50, .cs = 49, .irq = 34, .host = SPI2_HOST },  // CAN_0 (INT0: 07.12.2026 auf HW verifiziert)
    { .sclk = 28, .mosi = 29, .miso = 30, .cs = 31, .irq =  5, .host = SPI3_HOST },  // CAN_1 (08.12.2026 verdrahtet, linke Board-Leiste)
};
// 16.12.2026: 10 -> 16 MHz (Zweikanal-Flut: kuerzere Transfers). MCP2518FD-Datenblatt: SCK max 20 MHz, aber
// zugleich <= 0,85 x SYSCLK/2 = 17 MHz bei SYSCLK 40 MHz. 16 MHz = 80-MHz-Takt / 5. Laufende Kontrolle der
// Leitungen: spi_check (Muster in ein freies RAM-Wort schreiben und zuruecklesen, 1x/s je Chip).
#define SPI_CLK_HZ    (16 * 1000 * 1000)
// 17.12.2026 Stufe 6: 256 -> 1600 Eintraege (x 80 B = 125 KB je Kanal, PSRAM). 256 reichten bei einer Bus-Flut
// (~6850 Frames/s) nur ~37 ms Verzug von can_ingest; 1600 ueberbruecken ~230 ms (Flut) bzw. ~1,7 s (917/s).
#define RX_QUEUE_LEN  1600
#define RX_POLL_MS    2         // Sicherheitsnetz, falls INT nicht ankommt

// 10.12.2026: HARDWARE-ZEITSTEMPEL. Bisher bekam jeder Frame esp_timer-Zeit beim AUSLESEN -> gelegentlich
// 4-5 ms zu spaet (Lesepause), nach FIFO-Ueberlauf bis ~60 ms und der echte Verlustort unsichtbar
// (Verlust-Test A). Jetzt stempelt der MCP2518FD selbst (Time Base Counter, 1 us, am Frame-ANFANG/SOF
// wie der Linux-Treiber mcp251xfd); rx_task rechnet per gleitendem Abgleich (ts_sync) in die
// esp_timer-Zeitbasis um, damit time_s, NTP-Kopfzeile, EVT-Fenster usw. unveraendert gelten.
// CT_HW_TS=0 -> alter Weg (Software-Zeitstempel), z.B. fuer A/B-Vergleich.
#ifndef CT_HW_TS
#define CT_HW_TS 1
#endif
#if CT_HW_TS
#define RX_HDR        12        // ID, Flags, Zeitstempel (RXTSEN=1)
#define RX_FIFO_DEPTH 26        // TXQ 16 + 26 x (12 + 64) = 1992 <= 2048 Byte RAM (28 passen nicht mehr)
#else
#define RX_HDR        8         // ID, Flags
#define RX_FIFO_DEPTH 28        // TXQ 16 + 28 x (8 + 64) = 2032 <= 2048 Byte RAM
#endif
// 16.12.2026: Lage von FIFO1 im Chip-RAM (fuer das Lesen mehrerer Frames je Statusabfrage, rx_avail)
#define RX_OBJ_SIZE   (RX_HDR + 64)   // PLSIZE = 64 Byte
#define FIFO1_BASE    16              // RAM-Offset von FIFO1: die TXQ (1 Objekt, 16 Byte) liegt davor
// ---------------------------------------------------------------------------

// MCP2518FD SPI-Instruktionen (4-bit op im oberen Nibble des 16-bit Kommandos)
#define CMD_RESET     0x0000
#define CMD_READ      0x3000
#define CMD_WRITE     0x2000

// Register-Adressen (12 bit)
#define REG_C1CON        0x000
#define REG_C1NBTCFG     0x004
#define REG_C1DBTCFG     0x008
#define REG_C1TDC        0x00C
#define REG_C1TBC        0x010    // Time Base Counter (32 Bit)
#define REG_C1TSCON      0x014    // TBCPRE[9:0], TBCEN Bit 16, TSEOF Bit 17, TSRES Bit 18
#define REG_C1INT        0x01C
#define REG_C1TREC       0x034
#define REG_C1TXQCON     0x050
#define REG_C1TXQSTA     0x054
#define REG_C1TXQUA      0x058
#define REG_C1FIFOCON1   0x05C
#define REG_C1FIFOSTA1   0x060
#define REG_C1FIFOUA1    0x064
#define REG_C1FLTCON0    0x1D0
#define REG_C1FLTOBJ0    0x1F0
#define REG_C1MASK0      0x1F4
#define REG_OSC          0xE00
#define RAM_START        0x400

// Betriebsarten (C1CON.REQOP / OPMOD)
#define MODE_NORMAL_FD     0    // Normal, CAN FD (Profil mode = fd)
#define MODE_NORMAL_CAN20  6    // Normal, Classic CAN (FD-Frames -> Error Frame; Profil mode = classic)
#define MODE_LISTEN_ONLY   3
#define MODE_CONFIG        4

// TXQ: 1 Objekt, 8 Byte Payload (16 Byte RAM, liegt VOR FIFO1 -> Bilanz siehe RX_FIFO_DEPTH)
// TXAT=01 + C1CON.RTXAT=1: max. 3 Sendeversuche (kein Endlos-Retransmit, falls niemand ACKt)
#define TXQCON_CFG   (1u << 21)
#define TXQ_UINC     (1u << 8)
#define TXQ_TXREQ    (1u << 9)
#define TXQ_FRESET   (1u << 10)
#define TXQSTA_TXQNIF (1u << 0)   // 1 = nicht voll
#define TXQSTA_TXATIF (1u << 4)   // Sendeversuche erschoepft (TXAT) -> Fehlschlag
#define TXQSTA_TXABT  (1u << 7)   // Nachricht abgebrochen
// 08.12.2026: Fehlschlag wurde frueher NUR an TXABT erkannt. Bei erschoepften Versuchen (z.B.
// niemand am Bus, der ACKt) setzt der Chip aber TXATIF -> nm_ok zaehlte hoch, obwohl der TEC
// bei 128 (error passive) stand. TXERR zaehlt bewusst NICHT als Fehlschlag (wird auch gesetzt,
// wenn ein spaeterer Versuch noch gelingt).

// SPI OHNE DMA: Transfers <= 64 Byte laufen direkt ueber die SPI-Hardware-Register.
// Mit DMA verlangt der P4 64-Byte-Cache-Line-Ausrichtung von Adresse UND Laenge -> der
// Treiber legte bei jedem 6-Byte-Registerzugriff einen internen DMA-Hilfspuffer an
// (~3600 malloc/free pro Sekunde) und stuerzte ab, sobald WLAN den internen RAM belegt hatte.
#define SPI_MAX_XFER   64                     // SOC_SPI_MAXIMUM_BUFFER_SIZE ohne DMA
#define SPI_MAX_DATA   60                     // Nutzdaten je Transfer (2 Byte Befehl, Vielfaches von 4 fuer RAM)

// ---------- Zustand je Kanal (16.12.2026) ----------
// Alles, was zu EINEM MCP2518FD gehoert. Heute ist genau ein Kanal aktiv (s_c), der andere ruht (Chip im
// Configuration-Mode, bzw. noch nie angeschlossen: spi == NULL). Wer was schreibt, steht wie bisher dabei;
// "rx_task" = nur der Empfangs-Task.
typedef struct {
    int                    idx;            // 0 = CAN_0, 1 = CAN_1
    const ch_pins_t       *pins;
    spi_host_device_t      host;
    spi_device_handle_t    spi;            // NULL = SPI-Bus dieses Kanals (noch) nicht aufgebaut
    SemaphoreHandle_t      spi_mtx;        // schuetzt spi + tx/rx dieses Kanals (eigener SPI-Host je Kanal)
    volatile uint32_t      isr_hits;       // Diagnose: kommt INT ueberhaupt an? (INT weckt rx_task ueber s_rx_wake)
    volatile bool          ok;             // Init-/SPI-Pruefung bestanden
    // 16.12.2026 Zweikanal-Test: shadow = Chip liest mit. Eigene Zaehler statt rx_count/g_can_drops/
    // g_can_hw_ovf -> Datei und Diagnose des gewaehlten Kanals unveraendert. Stufe 4: seine Frames gehen
    // samt Verlust-Markierungen in die eigene Warteschlange (q = g_can_rx_q2).
    bool                   shadow;
    volatile uint64_t      rx_shadow;      // unter s_cnt_mux (64 Bit, siehe rx_count)
    volatile uint32_t      ovf_shadow;
    volatile uint32_t      q_drops_shadow; // Stufe 4: verworfen, weil q voll war
    // 17.12.2026 Stufe 7: Verluste dieses Chips fortlaufend, egal in welcher Rolle (Clear nullt sie nicht) ->
    // Abschlusszeile der Datei und Drops-Anzeige je Kanal. Nur rx_task schreibt.
    volatile uint32_t      tot_drops, tot_ovf;
    QueueHandle_t          q;              // Stufe 4: Ziel-Warteschlange dieses Chips (nur rx_task liest das Feld)
    // Bus-Profile: Timing-Register @ SYSCLK 40 MHz kommen aus can_cfg (aus Bitrate/Abtastpunkt berechnet,
    // Felder = Wert-1: BRP|TSEG1|TSEG2|SJW). Beispiel 500k/75 % -> 80 tq, NBTCFG 0x003A1313.
    volatile can_profile_t profile;        // Profil dieses Kanals (17.12.2026: fest, CAN_n -> Cn.CFG)
    uint32_t               fifocon1;       // gecachter FIFO1-Config-Wert

    // Empfang
    // 10.12.2026: 64 Bit (32 Bit liefen bei 917 Frames/s nach ~54 Tagen, bei voller FD-Last nach wenigen
    // Tagen ueber). P4 = 32-Bit-Kern -> 64-Bit-Zugriff nicht atomar: Schreiben UND Lesen aus anderen Tasks
    // nur unter s_cnt_mux (sonst kann ein Leser beim Uebertrag eine halb alte Zahl sehen).
    volatile uint64_t      rx_count;
    // 15.12.2026 (Bus-Flut): Lese-Schleife in Scheiben, Diagnose der Auslastung
    bool                   rx_more;        // rx_task: Schleife wegen RX_SLICE_US verlassen, FIFO nicht leer
    volatile uint32_t      rx_busy_us;     // laufende Summe Lesezeit (nur rx_task schreibt; diag bildet Differenz)
    volatile uint32_t      rx_skipped;     // laufende Summe: Frames, die wegen voller Queue nur freigegeben wurden
    // 16.12.2026 (Zweikanal-Flut): mehrere Frames je Statusabfrage (rx_avail)
    bool                   batch_ok;       // FIFO1 liegt wie erwartet bei FIFO1_BASE (in mcp_init geprueft)
    volatile uint32_t      rx_sta_reads;   // laufende Summe Statusabfragen (Frames je Abfrage = Diagnose)
    volatile uint32_t      rx_ci_bad;      // Statusabfragen mit unstimmigem FIFOCI/Flags -> 1 Frame (soll 0 sein)
    volatile uint32_t      rx_stale;       // im Stapel erkannte ALTE Objekte (Errata FIFOCI), nicht verwendet
    uint32_t               last_tbc;       // Chip-Zeitstempel des zuletzt gelesenen Frames (nur rx_task)
    // 16.12.2026 SPI-Takt 16 MHz: tatsaechlicher Takt + laufende Leitungspruefung (spi_check, nur rx_task)
    int                    spi_khz;
    volatile uint32_t      spi_chk, spi_err;

    // Markierungen fuer den naechsten Frame, der in die Queue kommt (nur rx_task)
    bool                   mark_hw;        // Chip-FIFO-Ueberlauf noch keinem Frame mitgegeben
    uint16_t               lost_q;         // seit letztem erfolgreichen Senden verworfene Frames
    uint8_t                mode_ev;        // 15.12.2026: Umschaltung Aktiv-Modus fuer die "# MODE:"-Zeile
    bool                   mode_multi;

    // Messwerte der letzten Umschaltung (Flut-Test-Zeile, nur rx_task)
    uint32_t               last_drain_us;
    bool                   last_drain_ok;
    uint32_t               last_switch_us;
    volatile uint32_t      diag_trec;      // letzter C1TREC-Wert aus diag_task (fuer WLAN-Diagnose)

    // Aktiv-Modus (nur rx_task schaltet um / sendet)
    volatile bool          active;         // Chip tatsaechlich im Normal-Mode
    volatile uint32_t      nm_ok, nm_fail;
    bool                   tx_pending;
    int64_t                next_nm_us;

#if CT_HW_TS
    // Hardware-Zeitbasis (nur rx_task bzw. vor dessen Start), Beschreibung bei ts_sync
    uint32_t               tb_ref32;       // zuletzt verarbeiteter TBC-Rohwert ...
    int64_t                tb_ref64;       // ... auf 64 Bit erweitert
    int64_t                ts_off;         // esp_timer-Zeit = TBC64 + ts_off
    int64_t                ts_last_sync;
    int64_t                ts_last;        // zuletzt vergebener Zeitstempel (Monotonie)
    bool                   ts_valid, ts_need_hard;
    int64_t                ts_slew;        // laufende Korrektur ...
    int64_t                ts_slew_tb;     // ... beginnt bei diesem TBC64-Stand
    volatile int32_t       ts_err_us;      // letzte Offset-Abweichung (Diagnose)
    volatile uint32_t      ts_resync, ts_fallback, ts_back, ts_torn;
#endif

    WORD_ALIGNED_ATTR uint8_t tx[SPI_MAX_XFER];   // SPI-Puffer, durch spi_mtx serialisiert
    WORD_ALIGNED_ATTR uint8_t rx[SPI_MAX_XFER];
} mcp_ch_t;

static mcp_ch_t           s_chs[CAN_CH_COUNT];
static mcp_ch_t *volatile s_c = &s_chs[0];      // aktiver Kanal (nur rx_task schaltet um, ausser beim Start)
static mcp_ch_t *volatile s_c2 = NULL;          // 16.12.2026 Zweikanal: Partner-Chip (sonst NULL; nur rx_task setzt)
static SemaphoreHandle_t  s_rx_wake;            // INT eines beliebigen Chips -> rx_task

// Summe eines Zaehlers ueber alle Kanaele. Die Diagnose zeigt Summen, damit die Werte wie bisher ueber einen
// Kanalwechsel hinweg weiterlaufen (vorher gab es je Zaehler nur eine Variable fuer beide Kanaele).
#define CH_SUM(field) ({ uint32_t sum_ = 0; for (int i_ = 0; i_ < CAN_CH_COUNT; i_++) sum_ += s_chs[i_].field; sum_; })

static const char *TAG = "mcp2518fd";

QueueHandle_t     g_can_rx_q   = NULL;
QueueHandle_t     g_can_rx_q2  = NULL;   // 16.12.2026 Stufe 4: Partner-Kanal im Zweikanal-Betrieb (Stufe 7: immer angelegt)
volatile uint32_t g_can_drops  = 0;   // Queue zum UI voll (gewaehlter Kanal; Clear nullt)
volatile uint32_t g_can_hw_ovf = 0;   // Chip-FIFO uebergelaufen (Ereignisse, >=1 Frame verloren; gewaehlter Kanal)

static portMUX_TYPE       s_cnt_mux  = portMUX_INITIALIZER_UNLOCKED;
// 16.12.2026 Stufe 4: Pruefzaehler des Abnehmers der zweiten Warteschlange (seit Stufe 6 can_ingest2)
static uint64_t           s_q2_rx, s_q2_marked;      // unter s_cnt_mux (64 Bit)
static volatile uint32_t  s_q2_bad;
#define RX_SLICE_US 5000                              // max. am Stueck in der Lese-Schleife, danach Anforderungen pruefen und sofort weiter
static bool rx_read_fifo(mcp_ch_t *c, int64_t budget_us);   // Lese-Schleife (unten bei rx_task)

static uint64_t rx_count_sum(void)
{
    uint64_t s = 0;
    taskENTER_CRITICAL(&s_cnt_mux);
    for (int i = 0; i < CAN_CH_COUNT; i++) s += s_chs[i].rx_count;
    taskEXIT_CRITICAL(&s_cnt_mux);
    return s;
}

// 15.12.2026 (Flut-Test, 4 Chip-FIFO-Ueberlaeufe direkt nach dem Ausschalten): Logzeilen aus dem Umschaltpfad
// nicht in mcp_rx ausgeben. Die Konsolen-UART blockiert den ausgebenden Task, sobald ihr Hardware-Puffer voll
// ist (~10 ms fuer zwei Zeilen), waehrend eine Flut den Chip-FIFO (26) in 5-7 ms fuellt.
// 1. Fassung (Ausgabe aufgeschoben bis FIFO leer) reichte nicht (3. Flut-Test, wieder 4 Ueberlaeufe, alle am
// ersten Frame einer DLC-8-Flut): direkt nach dem Ausschalten ist der FIFO kurz leer, weil die ECU erst ~4,7 ms
// spaeter mit der Flut beginnt -> genau dann wurde ausgegeben, mcp_rx stand ~10 ms, 26 Frames gelesen, Rest weg.
// Jetzt: Text hier nur formatieren und ohne Warten in eine Queue legen; ausgegeben wird im Task mcp_log
// (niedrige Prioritaet, Kern 0). Queue voll -> Zeile verworfen und gezaehlt (nur Diagnose, kein CAN-Verlust).
#define DLOG_N       16          // 17.12.2026 Stufe 7: 8 -> 16 (Start beider Chips im DUAL), Queue im PSRAM
typedef struct { esp_log_level_t lvl; char txt[120]; } dlog_t;
static QueueHandle_t     s_dlog_q    = NULL;
static volatile uint32_t s_dlog_lost = 0;
static void dlog(esp_log_level_t lvl, const char *fmt, ...)
{
    dlog_t d;
    d.lvl = lvl;
    va_list ap;
    va_start(ap, fmt);
    vsnprintf(d.txt, sizeof(d.txt), fmt, ap);
    va_end(ap);
    if (!s_dlog_q || xQueueSend(s_dlog_q, &d, 0) != pdTRUE) s_dlog_lost++;
}
static void dlog_task(void *arg)
{
    dlog_t d;
    uint32_t lost_seen = 0;
    for (;;) {
        if (xQueueReceive(s_dlog_q, &d, portMAX_DELAY) != pdTRUE) continue;
        ESP_LOG_LEVEL(d.lvl, TAG, "%s", d.txt);
        uint32_t lost = s_dlog_lost;
        if (lost != lost_seen) {
            ESP_LOGW(TAG, "%" PRIu32 " Logzeilen verworfen (Log-Queue voll)", lost - lost_seen);
            lost_seen = lost;
        }
    }
}

// 15.12.2026: Umschaltung Aktiv-Modus fuer die "# MODE:"-Zeile (nur rx_task). Haengt am naechsten Frame,
// der in die Queue kommt (wie die Verlust-Markierungen).
static void mode_event_ev(mcp_ch_t *c, uint8_t ev)
{
    if (c->mode_ev != CT_MODE_EV_NONE) c->mode_multi = true;   // vorige Umschaltung hing noch an keinem Frame
    c->mode_ev = ev;
}
static void mode_event(mcp_ch_t *c, bool now_active)
{
    mode_event_ev(c, now_active ? CT_MODE_EV_ON : CT_MODE_EV_OFF);
}

// 15.12.2026: Jeder Moduswechsel geht ueber den Config-Mode, und der setzt den Chip-FIFO zurueck. Frames, die
// dann noch ungelesen darin lagen, waren schon bestaetigt (ACK) und gingen bisher OHNE Vermerk verloren
// (rx_task schaltete gleich nach dem Aufwachen, vor dem Lesen). Deshalb vorher leerlesen. Gelingt das nicht
// (Dauerflut schneller als das Lesen), wird der Rest als Chip-FIFO-Verlust am naechsten Frame vermerkt.
#define RX_SWITCH_DRAIN_US 3000
static void rx_drain_before_switch(mcp_ch_t *c)
{
    int64_t t0 = esp_timer_get_time();
    c->last_drain_ok = rx_read_fifo(c, RX_SWITCH_DRAIN_US);
    c->last_drain_us = (uint32_t)(esp_timer_get_time() - t0);
    if (c->last_drain_ok) return;
    if (c->shadow) c->ovf_shadow++;                  // mitlesender Chip: eigener Zaehler (Stufe 4: Markierung
    else           g_can_hw_ovf++;                   // geht in seine Warteschlange)
    c->tot_ovf++;
    c->mark_hw = true;
    dlog(ESP_LOG_WARN, "Umschalten: Chip-FIFO nicht leer (Dauerflut) -> Rest verworfen, als FIFO-Verlust vermerkt");
}

// Kanal-Anforderung (nur rx_task schaltet um)
static volatile int        s_req_ch = -1;     // Wunsch (-1 = keiner)

// Aktiv-Modus-Anforderung (gilt fuer den aktiven Kanal)
static volatile int        s_req_active = -1; // Wunsch (-1 = keiner, 0 = aus, 1 = an)
#if CT_FLOOD_TEST
static volatile bool       s_ft_armed   = false;  // Bediener hat "Aktiv" eingeschaltet -> Zyklus laeuft
static volatile bool       s_ft_start   = false;  // Bediener hat (neu) eingeschaltet -> rx_task beginnt von vorn
static int64_t             s_ft_next_us = 0;      // nur rx_task (64 Bit, nicht atomar): naechster Wechsel, 0 = Start
static uint32_t            s_ft_cycles  = 0;      // nur rx_task: Anzahl "Aktiv aus"
#endif

// ---------- SPI-Primitive ----------
// 16.12.2026: spi == NULL (Bus des Kanals noch nicht aufgebaut) -> kein Zugriff, Lesen liefert 0.
static void reg_write32(mcp_ch_t *c, uint16_t addr, uint32_t val)
{
    uint16_t cmd = CMD_WRITE | (addr & 0x0FFF);
    xSemaphoreTake(c->spi_mtx, portMAX_DELAY);
    if (c->spi) {
        c->tx[0] = cmd >> 8;  c->tx[1] = cmd & 0xFF;
        c->tx[2] = val;       c->tx[3] = val >> 8;
        c->tx[4] = val >> 16; c->tx[5] = val >> 24;
        spi_transaction_t t = { .length = 6 * 8, .tx_buffer = c->tx };
        spi_device_polling_transmit(c->spi, &t);
    }
    xSemaphoreGive(c->spi_mtx);
}

// 16.12.2026: einzelnes Byte eines SFR schreiben (3 statt 6 Byte auf dem Bus; SFRs sind byteweise
// beschreibbar, RAM nicht) - fuer UINC in rx_take_one.
static void reg_write8(mcp_ch_t *c, uint16_t addr, uint8_t val)
{
    uint16_t cmd = CMD_WRITE | (addr & 0x0FFF);
    xSemaphoreTake(c->spi_mtx, portMAX_DELAY);
    if (c->spi) {
        c->tx[0] = cmd >> 8; c->tx[1] = cmd & 0xFF; c->tx[2] = val;
        spi_transaction_t t = { .length = 3 * 8, .tx_buffer = c->tx };
        spi_device_polling_transmit(c->spi, &t);
    }
    xSemaphoreGive(c->spi_mtx);
}

static uint32_t reg_read32(mcp_ch_t *c, uint16_t addr)
{
    uint16_t cmd = CMD_READ | (addr & 0x0FFF);
    uint32_t v = 0;
    xSemaphoreTake(c->spi_mtx, portMAX_DELAY);
    if (c->spi) {
        c->tx[0] = cmd >> 8; c->tx[1] = cmd & 0xFF;
        spi_transaction_t t = { .length = 6 * 8, .tx_buffer = c->tx, .rx_buffer = c->rx };
        spi_device_polling_transmit(c->spi, &t);
        v = c->rx[2] | (c->rx[3] << 8) | (c->rx[4] << 16) | ((uint32_t)c->rx[5] << 24);
    }
    xSemaphoreGive(c->spi_mtx);
    return v;
}

// Liest len Byte ab addr; laengere Bloecke (z.B. 72-Byte-RX-Objekt) in Stuecken zu 60 Byte
// (je eigener READ-Befehl mit fortgezaehlter Adresse; RAM-Zugriffe bleiben 4-Byte-ausgerichtet).
static void reg_read_buf(mcp_ch_t *c, uint16_t addr, uint8_t *dst, size_t len)
{
    xSemaphoreTake(c->spi_mtx, portMAX_DELAY);
    if (!c->spi) memset(dst, 0, len);
    while (c->spi && len > 0) {
        size_t   n   = len > SPI_MAX_DATA ? SPI_MAX_DATA : len;
        uint16_t cmd = CMD_READ | (addr & 0x0FFF);
        c->tx[0] = cmd >> 8; c->tx[1] = cmd & 0xFF;
        spi_transaction_t t = { .length = (2 + n) * 8, .tx_buffer = c->tx, .rx_buffer = c->rx };
        spi_device_polling_transmit(c->spi, &t);
        memcpy(dst, c->rx + 2, n);
        dst += n; addr += n; len -= n;
    }
    xSemaphoreGive(c->spi_mtx);
}

static void reg_write_buf(mcp_ch_t *c, uint16_t addr, const uint8_t *src, size_t len)
{
    configASSERT(len <= SPI_MAX_DATA);       // nur kleine Objekte (TXQ = 16 Byte)
    uint16_t cmd = CMD_WRITE | (addr & 0x0FFF);
    xSemaphoreTake(c->spi_mtx, portMAX_DELAY);
    if (c->spi) {
        c->tx[0] = cmd >> 8; c->tx[1] = cmd & 0xFF;
        memcpy(c->tx + 2, src, len);
        spi_transaction_t t = { .length = (2 + len) * 8, .tx_buffer = c->tx };
        spi_device_polling_transmit(c->spi, &t);
    }
    xSemaphoreGive(c->spi_mtx);
}

static void mcp_reset(mcp_ch_t *c)
{
    xSemaphoreTake(c->spi_mtx, portMAX_DELAY);
    if (c->spi) {
        c->tx[0] = CMD_RESET >> 8; c->tx[1] = CMD_RESET & 0xFF;
        spi_transaction_t t = { .length = 16, .tx_buffer = c->tx };
        spi_device_polling_transmit(c->spi, &t);
    }
    xSemaphoreGive(c->spi_mtx);
}

// ---------- Hardware-Zeitbasis (10.12.2026; Zustand je Kanal, nur rx_task bzw. vor dessen Start) ----------
// TBC zaehlt 1 us (TBCPRE=39 bei SYSCLK 40 MHz), 32 Bit -> Ueberlauf alle 71,6 min; tb_extend macht
// daraus 64 Bit (Bedingung: zwei verarbeitete Rohwerte liegen < 35 min auseinander - ts_sync liest alle
// 100 ms). Zuordnung esp_timer = TBC64 + ts_off_at(TBC64); der Offset wird bei jedem Abgleich nur sanft
// nachgefuehrt (max. 20 us je 100 ms = 200 ppm Quarzunterschied, verteilt ueber 50 ms statt Sprung),
// damit Abstaende zwischen Frames hardwaregenau bleiben.
#if CT_HW_TS
#define TS_SYNC_US      100000   // Abgleich TBC <-> esp_timer
#define TS_SLEW_MAX_US  20       // max. Offset-Korrektur je Abgleich
#define TS_RESYNC_US    20000    // Abweichung darueber -> harter Neuabgleich (z.B. TBC neu gestartet)
// 11.12.2026: Korrektur nicht als Sprung, sondern ueber TS_SPREAD_US verteilt (Messung CAN_0006: 11 Frame-
// Abstaende bis 6 us kuerzer als physikalisch moeglich = Korrektursprung zwischen zwei Frames). Damit ist
// die Zuordnung stetig; Steigung 1 +- 20/50000 > 0 -> bleibt streng monoton.
#define TS_SPREAD_US    50000    // < TS_SYNC_US: alte Korrektur ist vor der naechsten abgeschlossen

static int64_t ts_off_at(mcp_ch_t *c, int64_t tb64)
{
    int64_t dt = tb64 - c->ts_slew_tb;
    if (dt <= 0) return c->ts_off;
    if (dt >= TS_SPREAD_US) return c->ts_off + c->ts_slew;
    return c->ts_off + c->ts_slew * dt / TS_SPREAD_US;
}

static int64_t tb_extend(mcp_ch_t *c, uint32_t raw)
{
    int64_t v = c->tb_ref64 + (int32_t)(raw - c->tb_ref32);   // vorzeichenrichtig, auch ueber den Ueberlauf
    c->tb_ref32 = raw;
    c->tb_ref64 = v;
    return v;
}

// TBC lesen, eingerahmt von zwei esp_timer-Werten; Mitte = Zeitpunkt des TBC-Werts (+- wenige us).
// hard = Zuordnung neu setzen (nach Init/Kanalwechsel; oder automatisch bei grosser Abweichung).
// 11.12.2026: TBC wird ueber SPI byteweise gelesen, waehrend er weiterzaehlt -> ein Uebertrag zwischen
// zwei Bytes liefert einen zerrissenen Wert (gemessen: 1 Ausreisser -255 us = Uebertrag Byte 0 -> 1;
// bei Byte 1 -> 2 waeren es 65 ms und damit ein falscher harter Neuabgleich). Deshalb direkt zweimal
// lesen: beide Werte muessen vorwaerts und hoechstens um die gemessene Lesedauer auseinanderliegen,
// sonst ist einer zerrissen -> Messung verwerfen (zaehlt ts_torn), nochmal.
// (Frame-Zeitstempel betrifft das nicht: die schreibt der Chip selbst ins RAM.)
static void ts_sync(mcp_ch_t *c, bool hard)
{
    for (int tries = 0; tries < 5; tries++) {
        int64_t  a    = esp_timer_get_time();
        uint32_t raw  = reg_read32(c, REG_C1TBC);
        int64_t  m    = esp_timer_get_time();
        uint32_t raw2 = reg_read32(c, REG_C1TBC);
        int64_t  b    = esp_timer_get_time();
        c->ts_last_sync = b;
        if (b - a > 300) continue;                    // unterbrochen -> Messung unbrauchbar, nochmal
        if ((uint32_t)(raw2 - raw) > (uint32_t)(b - a) + 2) { c->ts_torn++; continue; }   // zerrissen
        int64_t mid = a + (m - a) / 2;                // Zeitpunkt des ersten Werts
        if (!hard && !c->ts_need_hard && c->ts_valid) {
            int64_t tb  = tb_extend(c, raw);
            int64_t off = ts_off_at(c, tb);           // aktuell gueltige Zuordnung an dieser Stelle
            int64_t err = (mid - tb) - off;
            c->ts_err_us = err > INT32_MAX ? INT32_MAX : err < -INT32_MAX ? -INT32_MAX : (int32_t)err;
            if (err <= TS_RESYNC_US && err >= -TS_RESYNC_US) {
                int64_t step = err / 16;              // gefiltert: Messrauschen mittelt sich heraus
                if (step >  TS_SLEW_MAX_US) step =  TS_SLEW_MAX_US;
                if (step < -TS_SLEW_MAX_US) step = -TS_SLEW_MAX_US;
                c->ts_off = off; c->ts_slew = step; c->ts_slew_tb = tb;   // stetig ab hier, Korrektur verteilt
                return;
            }
            ESP_LOGW(TAG, "Zeitbasis: Abweichung %" PRId64 " us -> Neuabgleich", err);
            ct_err_add(CT_ERR_CAN, c->idx, "CAN_%d: time base deviation, hard resync", c->idx);
        }
        c->tb_ref32 = raw; c->tb_ref64 = 0; c->ts_off = mid; c->ts_slew = 0; c->ts_slew_tb = 0;
        c->ts_valid = true; c->ts_need_hard = false; c->ts_err_us = 0;
        c->ts_resync++;
        return;
    }
}

// Zeitstempel eines Frames aus dem TBC-Rohwert. Unplausibel (spaeter als jetzt oder > 2 s alt) ->
// Lesezeit verwenden, zaehlen, harten Neuabgleich anfordern. Nie rueckwaerts (zaehlt ts_back).
static int64_t ts_frame(mcp_ch_t *c, uint32_t raw)
{
    int64_t now = esp_timer_get_time();
    int64_t ts  = now;
    if (c->ts_valid) { int64_t tb = tb_extend(c, raw); ts = tb + ts_off_at(c, tb); }
    if (c->ts_valid && (ts > now + 1000 || ts < now - 2000000)) {
        c->ts_fallback++;
        if (!c->ts_need_hard)
            ct_err_add(CT_ERR_CAN, c->idx, "CAN_%d: implausible chip timestamp, fallback time used", c->idx);
        c->ts_need_hard = true;
        ts = now;
    }
    if (ts < c->ts_last) { c->ts_back++; ts = c->ts_last; }
    c->ts_last = ts;
    return ts;
}
#endif

// FD-DLC -> Byte-Laenge
static uint8_t dlc2len(uint8_t dlc)
{
    static const uint8_t t[16] = { 0,1,2,3,4,5,6,7,8,12,16,20,24,32,48,64 };
    return t[dlc & 0x0F];
}

// Betriebsart anfordern (C1CON.REQOP) und auf OPMOD warten. 3 = Listen Only, 4 = Configuration
static bool mcp_set_mode(mcp_ch_t *c, uint32_t mode)
{
    uint32_t con = reg_read32(c, REG_C1CON);
    con &= ~(7u << 24);
    con |=  (mode << 24);
    reg_write32(c, REG_C1CON, con);
    for (int i = 0; i < 100; i++) {
        if (((reg_read32(c, REG_C1CON) >> 21) & 7) == mode) return true;
        vTaskDelay(pdMS_TO_TICKS(1));
    }
    return false;
}

// Bit-Timing eines Profils schreiben (nur im Configuration-Mode zulaessig), Readback pruefen
static bool mcp_apply_timing(mcp_ch_t *c, can_profile_t p)
{
    const can_cfg_profile_t *pc = can_cfg_profile(p);
    reg_write32(c, REG_C1NBTCFG, pc->nbtcfg);
    reg_write32(c, REG_C1DBTCFG, pc->dbtcfg);
    // ISO- oder Non-ISO-CAN-FD (C1CON.ISOCRCEN, nur im Configuration-Mode schreibbar)
    uint32_t con = reg_read32(c, REG_C1CON);
    if (pc->iso_fd) con |= (1u << 5); else con &= ~(1u << 5);
    reg_write32(c, REG_C1CON, con);
    uint32_t rb = reg_read32(c, REG_C1NBTCFG), rbd = reg_read32(c, REG_C1DBTCFG);
    // dlog statt direkter Ausgabe: verkuerzt beim Kanalwechsel die Zeit ohne Empfang (Config-Mode)
    dlog(ESP_LOG_INFO, "Profil %s: NBTCFG readback=0x%08" PRIx32 " (soll 0x%08" PRIx32 "), DBTCFG 0x%08" PRIx32,
         pc->name, rb, pc->nbtcfg, rbd);
    return rb == pc->nbtcfg && rbd == pc->dbtcfg;
}

// 17.12.2026 (Stufe 5): kein Profilwechsel im Betrieb mehr - jeder Kanal hat fest sein Profil (C0.CFG/C1.CFG).

// Aktiv-Modus an/aus (aus rx_task). Einschalten ueber Config-Mode (setzt TXQ/FIFOs zurueck).
static void mcp_switch_active(mcp_ch_t *c, bool on)
{
    const can_cfg_profile_t *pc = can_cfg_profile(c->profile);
    if (on && !pc->act_ok) {
        dlog(ESP_LOG_WARN, "Aktiv-Modus im Profil %s nicht konfiguriert ([active]) - ignoriert", pc->name);
        return;
    }
    // 15.12.2026: erst leerlesen (Config-Mode setzt den FIFO zurueck), Logzeilen aufgeschoben (dlog),
    // Umschaltung als "# MODE:"-Zeile am naechsten Frame (mode_event)
    rx_drain_before_switch(c);
    int64_t sw_t0 = esp_timer_get_time();                    // Dauer bis Zielmodus (Flut-Test-Zeile)
    // 15.12.2026 (2. Flut-Test: beim Ausschalten fehlte meist 1 Frame ohne Vermerk): Der Config-Mode wird erst
    // nach dem laufenden Frame wirksam. Diesen Frame bestaetigt der Chip noch (ACK), legt ihn ab und loescht ihn
    // beim Eintritt in den Config-Mode mit dem FIFO-Reset; die ECU wiederholt ihn nicht. Deshalb aus dem
    // Normal-Mode DIREKT nach Listen Only: laut MCP25XXFD Family Reference Manual (DS20005678E, Abschnitt 2.1,
    // Bild 2-1) sind nur Wechsel innerhalb der Normal- bzw. innerhalb der Debug-Modes verboten; Listen Only ist
    // ein Debug-Mode. Der Wechsel wird bei Bus Idle wirksam, FIFO und Empfang laufen weiter.
    // Gelingt er nicht (OPMOD bleibt), wie bisher ueber den Config-Mode.
    if (!on && c->active) {
        c->tx_pending = false;                               // im Listen Only wird TXREQ ignoriert
        if (mcp_set_mode(c, MODE_LISTEN_ONLY)) {
            c->last_switch_us = (uint32_t)(esp_timer_get_time() - sw_t0);
            c->active = false;
#if CT_HW_TS
            ts_sync(c, false);   // wie bei den anderen Moduswechseln
#endif
            mode_event_ev(c, CT_MODE_EV_OFF_DIRECT);
            dlog(ESP_LOG_INFO, "Aktiv-Modus aus -> Listen Only (direkt, FIFO erhalten)");
            return;
        }
        dlog(ESP_LOG_WARN, "direkter Wechsel nach Listen Only fehlgeschlagen (OPMOD=%" PRIu32 ") -> ueber Config",
             (reg_read32(c, REG_C1CON) >> 21) & 7);
    }
    bool ok = mcp_set_mode(c, MODE_CONFIG);
    c->tx_pending = false;
    if (on && ok && mcp_set_mode(c, pc->fd ? MODE_NORMAL_FD : MODE_NORMAL_CAN20)) {
        c->last_switch_us = (uint32_t)(esp_timer_get_time() - sw_t0);
#if CT_HW_TS
        ts_sync(c, false);   // Moduswechsel: falls der TBC neu gestartet ist, greift der Neuabgleich automatisch
#endif
        c->active     = true;
        c->next_nm_us = esp_timer_get_time();                // erste Keep-Alive-Botschaft sofort
        // 17.12.2026: sendet der andere Chip schon dieselbe Keep-Alive (gleiche ID + Zyklus), haengen beide
        // vermutlich am selben Bus -> um einen halben Zyklus versetzen. Sonst starten beide im selben Bit: bei
        // gleichen Daten verschmelzen sie zu einem Frame (Zaehlung schwankt), bei anderen Daten -> Bitfehler.
        // Getrennte Busse mit eigener ID/Zyklus: unveraendert.
        const mcp_ch_t *o = &s_chs[1 - c->idx];
        const can_cfg_profile_t *po = can_cfg_profile(o->profile);
        if (o->active && po->act_id == pc->act_id && po->act_ext == pc->act_ext && po->act_cycle_ms == pc->act_cycle_ms) {
            int64_t cyc = (int64_t)pc->act_cycle_ms * 1000LL, now = c->next_nm_us;
            int64_t t = o->next_nm_us + cyc / 2;
            while (t - cyc >= now) t -= cyc;
            while (t < now) t += cyc;
            c->next_nm_us = t;
            dlog(ESP_LOG_INFO, "CAN_%d: gleiche Keep-Alive wie CAN_%d -> um %" PRIu32 " ms versetzt",
                 c->idx, o->idx, pc->act_cycle_ms / 2);
        }
        mode_event(c, true);
        dlog(ESP_LOG_WARN, "AKTIV: Normal-Mode (ACK) + Keep-Alive alle %" PRIu32 " ms", pc->act_cycle_ms);
        return;
    }
    // aus, oder Einschalten fehlgeschlagen -> sicher zurueck in Listen Only
    c->active = false;
    bool lom = mcp_set_mode(c, MODE_LISTEN_ONLY);
    c->last_switch_us = (uint32_t)(esp_timer_get_time() - sw_t0);
#if CT_HW_TS
    ts_sync(c, false);
#endif
    mode_event(c, false);
    if (lom) {
        if (on) dlog(ESP_LOG_ERROR, "Aktiv-Modus konnte nicht gesetzt werden -> Listen Only");
        else    dlog(ESP_LOG_INFO, "Aktiv-Modus aus -> Listen Only");
    } else {
        dlog(ESP_LOG_ERROR, "Rueckkehr in Listen Only FEHLGESCHLAGEN (OPMOD=%" PRIu32 ")",
             (reg_read32(c, REG_C1CON) >> 21) & 7);
    }
}

// Keep-Alive senden (aus rx_task, alle act_cycle_ms des aktiven Profils).
// Ergebnis der vorigen Botschaft wird vorher ausgewertet (ok / nach 3 Versuchen abgebrochen).
static void mcp_nm_tick(mcp_ch_t *c)
{
    uint32_t con = reg_read32(c, REG_C1TXQCON);
    uint32_t sta = reg_read32(c, REG_C1TXQSTA);

    if (c->tx_pending) {
        if (con & TXQ_TXREQ) return;                         // laeuft noch -> nicht stapeln
        if (sta & (TXQSTA_TXABT | TXQSTA_TXATIF)) c->nm_fail++; else c->nm_ok++;
        c->tx_pending = false;
        reg_write32(c, REG_C1TXQSTA, 0);   // Ereignis-Bits loeschen (TXATIF/TXERR/TXLARB; Rest read-only)
    }
    if (!(sta & TXQSTA_TXQNIF)) {                            // abgebrochenes Objekt haengt -> TXQ leeren
        reg_write32(c, REG_C1TXQCON, con | TXQ_FRESET);
        for (int i = 0; i < 10 && (reg_read32(c, REG_C1TXQCON) & TXQ_FRESET); i++) vTaskDelay(1);
    }

    // Objekt: T0 = SID (Bit 0..10) | EID (Bit 11..28), T1 = DLC (Bit 0..3) | IDE (Bit 4), Classic-Frame (FDF=0).
    // ID, Laenge und Nutzdaten aus [active] der Konfiguration.
    const can_cfg_profile_t *pc = can_cfg_profile(c->profile);
    uint32_t t0 = pc->act_ext ? (((pc->act_id >> 18) & 0x7FFu) | ((pc->act_id & 0x3FFFFu) << 11)) : (pc->act_id & 0x7FFu);
    uint32_t t1 = (pc->act_len & 0x0Fu) | (pc->act_ext ? (1u << 4) : 0u);
    uint8_t obj[16] = {
        t0 & 0xFF, (t0 >> 8) & 0xFF, (t0 >> 16) & 0xFF, (t0 >> 24) & 0xFF,
        t1 & 0xFF, 0, 0, 0,
    };
    memcpy(obj + 8, pc->act_data, pc->act_len);
    uint16_t ua = reg_read32(c, REG_C1TXQUA) & 0xFFFF;
    reg_write_buf(c, RAM_START + ua, obj, sizeof(obj));
    reg_write32(c, REG_C1TXQCON, TXQCON_CFG | TXQ_UINC | TXQ_TXREQ);
    c->tx_pending = true;
}

// ---------- Init-Sequenz (prueft dabei die SPI-Verdrahtung des Kanals) ----------
// Rueckgabe true = alle Pruefungen bestanden und Chip im Listen-Only.
static bool mcp_init(mcp_ch_t *c)
{
    mcp_reset(c);
    vTaskDelay(pdMS_TO_TICKS(5));

    // Pruefung 1: nach dem Reset meldet der Chip den Configuration-Mode (OPMOD=4).
    // MISO/SCLK/CS tot oder offen -> 0x00000000 bzw. 0xFFFFFFFF -> OPMOD 0 bzw. 7.
    uint32_t con0  = reg_read32(c, REG_C1CON);
    bool     ok_rs = ((con0 >> 21) & 7) == MODE_CONFIG;

    // Oszillator: 40 MHz direkt (kein PLL, SCLKDIV=0 -> SYSCLK=40 MHz)
    reg_write32(c, REG_OSC, 0x00000000);
    bool ok_osc = false;
    for (int i = 0; i < 100; i++) {
        if (reg_read32(c, REG_OSC) & (1u << 10)) { ok_osc = true; break; }   // OSCRDY
        vTaskDelay(pdMS_TO_TICKS(1));
    }

    // Pruefung 2: RAM schreiben + zuruecklesen, zwei komplementaere Muster (jedes Bit einmal 0
    // und einmal 1 -> erkennt haengende/vertauschte MOSI-/MISO-Leitungen). Letztes RAM-Wort
    // 0xBFC ist unbenutzt (TXQ 16 + FIFO1 1992 bzw. ohne Zeitstempel 2016 Byte ab 0x400).
    bool ok_ram = true;
    static const uint32_t pat[2] = { 0x5AA5C33Cu, 0xA55A3CC3u };
    for (int i = 0; i < 2; i++) {
        reg_write32(c, RAM_START + 2044, pat[i]);
        if (reg_read32(c, RAM_START + 2044) != pat[i]) ok_ram = false;
    }

    // Bit-Timing des Profils (Pruefung 3: Readback)
    reg_write32(c, REG_C1TDC, 0x00020000);   // TDCMOD=Auto (fuer RX egal)
    bool ok_tim = mcp_apply_timing(c, c->profile);

    // RX-FIFO1: receive, RX_FIFO_DEPTH Nachrichten, 64-Byte-Payload, IRQ bei "nicht leer" + Overflow
    c->fifocon1 = (7u << 29)                          // PLSIZE = 64 Byte
                | ((uint32_t)(RX_FIFO_DEPTH - 1) << 24) // FSIZE
                | (CT_HW_TS ? (1u << 5) : 0)          // RXTSEN: Zeitstempel im Empfangsobjekt
                | (1u << 3)                           // RXOVIE
                | (1u << 0);                          // TFNRFNIE
    reg_write32(c, REG_C1FIFOCON1, c->fifocon1);
#if CT_HW_TS
    // Zeitbasis: TBCEN, Vorteiler 40 (TBCPRE = 39) -> 1 us; TSEOF = 0 / TSRES = 0 -> Stempel am Frame-Anfang
    reg_write32(c, REG_C1TSCON, (1u << 16) | 39u);
    bool ok_ts = reg_read32(c, REG_C1TSCON) == ((1u << 16) | 39u);
#if CT_VERLUST_TEST
    // Testfirmware: TBC kurz vor den 32-Bit-Ueberlauf setzen (0x12000000 us = 5,0 min vor 2^32), damit der
    // Ueberlauf (sonst erst nach 71,6 min) in jedem Testlauf vorkommt -> tb_extend wird mitgeprueft.
    reg_write32(c, REG_C1TBC, 0xEE000000u);
#endif
#else
    bool ok_ts = true;
#endif

    // Filter 0: alles akzeptieren -> FIFO1
    reg_write32(c, REG_C1FLTOBJ0, 0x00000000);
    reg_write32(c, REG_C1MASK0,   0x00000000);   // Maske 0 = don't care -> alle Frames
    reg_write32(c, REG_C1FLTCON0, 0x00000081);   // FLTEN0=1, F0BP=1 (Ziel FIFO1)

    // TXQ fuer den Aktiv-Modus (im Listen-Only wird nie ein TXREQ gesetzt)
    reg_write32(c, REG_C1TXQCON, TXQCON_CFG);

    // C1CON: TEF aus, TXQ ein, Sendeversuche begrenzt -- noch im Config-Mode
    // (ISOCRCEN = ISO/Non-ISO CAN FD setzt mcp_apply_timing je Profil)
    uint32_t con = reg_read32(c, REG_C1CON);
    con &= ~(1u << 19);   // STEF = 0
    con |=  (1u << 20);   // TXQEN = 1 (16 Byte RAM vor FIFO1)
    con |=  (1u << 16);   // RTXAT = 1 -> TXAT der TXQ gilt (3 Versuche)
    reg_write32(c, REG_C1CON, con);

    // 17.12.2026: Ab hier empfaengt der Chip (Listen Only) -> KEINE direkte Logausgabe mehr bis zur Rueckkehr in
    // rx_task: drei Zeilen auf der Konsolen-UART (115200 Baud) dauerten ~30 ms, bei 917 Frames/s lief der
    // FIFO (26) beim Kanalwechsel ueber (Fehlerspeicher: 2x "chip FIFO overflow" direkt beim Wechsel).
    // Gleiche Loesung wie im Aktiv-Umschaltpfad (15.12.): ueber die Log-Queue (dlog, Task mcp_log).
    bool ok_lom = mcp_set_mode(c, MODE_LISTEN_ONLY);
    dlog(ESP_LOG_INFO, "CAN_%d: OPMOD=%" PRIu32 " (3=ListenOnly erwartet)", c->idx, (reg_read32(c, REG_C1CON) >> 21) & 7);

    // 16.12.2026: Vor dem ersten UINC zeigt FIFOUA1 auf das erste FIFO1-Objekt (ankommende Frames aendern es
    // nicht) -> RAM-Lage pruefen. Abweichung: kein Fehler, nur weiter 1 Frame je Statusabfrage.
    uint32_t ua0 = reg_read32(c, REG_C1FIFOUA1);
    c->batch_ok = CT_HW_TS && ua0 == FIFO1_BASE;         // Stapel nur mit Chip-Zeitstempel (Altobjekt-Probe)
    if (!c->batch_ok)
        dlog(ESP_LOG_WARN, "CAN_%d: FIFOUA1 nach Init 0x%03" PRIx32 " statt 0x%03x -> Lesen ohne Stapel", c->idx, ua0,
             (unsigned)FIFO1_BASE);

    // Interrupts ERST JETZT freigeben: RXIE (Bit 17) + RXOVIE (Bit 27).
    // Frueher stand hier (1<<19) = MODIE: der eigene Moduswechsel setzte MODIF, das nie
    // geloescht wurde -> INT dauerhaft aktiv -> ISR feuerte nie, RX lief nur im 50-ms-Poll.
    // Das Schreiben der unteren 16 Bit mit 0 loescht zugleich MODIF & Co. (HS/C-Flags).
    reg_write32(c, REG_C1INT, (1u << 17) | (1u << 27));
#if CT_HW_TS
    ts_sync(c, true);    // Zeitbasis neu zuordnen (Chip-Reset startet den TBC neu)
#endif

    bool ok = ok_rs && ok_osc && ok_ram && ok_tim && ok_lom && ok_ts;
    if (ok) dlog(ESP_LOG_INFO, "CAN_%d: SPI-Pruefung OK (C1CON nach Reset 0x%08" PRIx32 ", OSC, RAM, Timing, "
                 "Listen Only, TS %s)", c->idx, con0, CT_HW_TS ? "HW" : "SW");
    // Fehlerfall direkt ausgeben (lang; der Kanal empfaengt dann ohnehin nicht verlaesslich)
    else    ESP_LOGE(TAG, "CAN_%d: SPI-Pruefung FEHLER: Reset-Mode %s (C1CON 0x%08" PRIx32 "), OSC %s, RAM %s, "
                     "Timing %s, Listen Only %s, TSCON %s -> Verdrahtung/VIO-Jumper pruefen", c->idx,
                     ok_rs ? "ok" : "FEHLER", con0, ok_osc ? "ok" : "FEHLER", ok_ram ? "ok" : "FEHLER",
                     ok_tim ? "ok" : "FEHLER", ok_lom ? "ok" : "FEHLER", ok_ts ? "ok" : "FEHLER");
    return ok;
}

// ---------- SPI-Bus + INT eines Kanals aufbauen (einmal, beim ersten Waehlen; danach bleibt er) ----------
static void IRAM_ATTR int_isr(void *arg);

static void bus_attach(mcp_ch_t *c)
{
    if (c->spi) return;                                // schon angeschlossen
    const ch_pins_t *p = c->pins;
    spi_bus_config_t bus = {
        .sclk_io_num = p->sclk, .mosi_io_num = p->mosi, .miso_io_num = p->miso,
        .quadwp_io_num = -1, .quadhd_io_num = -1, .max_transfer_sz = SPI_MAX_XFER,
    };
    // ohne DMA: keine Laufzeit-Allokation im SPI-Treiber (siehe mcp_ch_t.tx/rx)
    ESP_ERROR_CHECK(spi_bus_initialize(c->host, &bus, SPI_DMA_DISABLED));
    spi_device_interface_config_t dev = {
        .clock_speed_hz = SPI_CLK_HZ, .mode = 0, .spics_io_num = p->cs, .queue_size = 4,
    };
    spi_device_handle_t h;
    ESP_ERROR_CHECK(spi_bus_add_device(c->host, &dev, &h));
    // 16.12.2026: Jeder Kanal hat seinen eigenen Host mit genau diesem einen Geraet -> Bus dauerhaft belegen.
    // Sonst holt und gibt spi_device_polling_transmit die Bus-Sperre bei JEDEM Transfer (2-3 je Frame).
    ESP_ERROR_CHECK(spi_device_acquire_bus(h, portMAX_DELAY));
    spi_device_get_actual_freq(h, &c->spi_khz);
    // 17.12.2026 Stufe 7: dlog statt direkter Ausgabe - beim ersten DUAL empfaengt der andere Chip schon (s. mcp_init)
    dlog(ESP_LOG_INFO, "CAN_%d: SPI%d, Takt %d kHz", c->idx, c->host + 1, c->spi_khz);

    gpio_config_t io = {
        .pin_bit_mask = 1ULL << p->irq, .mode = GPIO_MODE_INPUT,
        .pull_up_en = GPIO_PULLUP_ENABLE, .intr_type = GPIO_INTR_NEGEDGE,  // INT aktiv-LOW
    };
    gpio_config(&io);
    gpio_isr_handler_add(p->irq, int_isr, c);
    xSemaphoreTake(c->spi_mtx, portMAX_DELAY);
    c->spi = h;                                        // ab jetzt duerfen die SPI-Primitive zugreifen
    xSemaphoreGive(c->spi_mtx);
}

// Kanalwechsel im laufenden Betrieb (aus rx_task; im Aktiv-Modus gesperrt)
static void mcp_switch_channel(int ch)
{
    mcp_ch_t *o = s_c, *n = &s_chs[ch];
    if (n == o) return;
    rx_read_fifo(o, RX_SWITCH_DRAIN_US);               // 15.12.2026: Rest des alten Kanals noch abholen (kein Vermerk:
                                                       // ein Rest gehoert zum alten Bus, nicht vor den ersten neuen Frame)
    mcp_reset(o);                                      // alter Chip -> Config-Mode, INT aus, kein Busverkehr (Bus bleibt)
    o->ok = false;
    n->ok = false;
    // 16.12.2026: Was bisher in gemeinsamen Variablen stand, geht auf den neuen Kanal ueber, damit sich nichts
    // aendert: noch keinem Frame mitgegebene Verlust-/MODE-Markierungen (sonst stimmte die Abschlusszeile
    // nicht mehr mit den Vermerken ueberein) und die Monotonie-Grenze der Zeitstempel.
    // 17.12.2026 (Stufe 5): das Profil NICHT - jeder Kanal behaelt sein eigenes (C0.CFG/C1.CFG).
    n->mark_hw    = o->mark_hw;    o->mark_hw    = false;
    n->lost_q     = o->lost_q;     o->lost_q     = 0;
    n->mode_ev    = o->mode_ev;    o->mode_ev    = CT_MODE_EV_NONE;
    n->mode_multi = o->mode_multi; o->mode_multi = false;
    n->rx_more    = false;         o->rx_more    = false;
#if CT_HW_TS
    if (n->ts_last < o->ts_last) n->ts_last = o->ts_last;
#endif
    bus_attach(n);                                     // nur beim ersten Waehlen dieses Kanals
    s_c = n;
    xSemaphoreTake(s_rx_wake, 0);                      // evtl. veraltete INT-Meldung verwerfen
    n->ok = mcp_init(n);
    if (!n->ok) ct_err_add(CT_ERR_CAN, ch, "CAN_%d: init failed after channel switch (SPI/mode/readback)", ch);
    dlog(ESP_LOG_WARN, "Kanal aktiv: CAN_%d (SCLK=%d MOSI=%d MISO=%d CS=%d INT=%d), Profil %s, %s",   // dlog: s. mcp_init
         ch, n->pins->sclk, n->pins->mosi, n->pins->miso, n->pins->cs, n->pins->irq,
         can_cfg_profile(n->profile)->name, n->ok ? "Listen Only" : "INIT FEHLERHAFT");
}

// ---------- 17.12.2026 Stufe 7: Zweikanal-Betrieb (DUAL) im laufenden Betrieb ----------
// Der Partner-Chip (der andere Kanal) liest mit eigener Warteschlange g_can_rx_q2 (-> can_ingest2: eigene Datei,
// eigener Event-Trace, eigene Tabelle). Nur rx_task (bzw. beim Start vor dessen Start). Im Aktiv-Modus gesperrt,
// REC/EVT sperren den Knopf.
static void dual_on(void)
{
    if (s_c2) return;
    mcp_ch_t *c2 = &s_chs[1 - s_c->idx];
    c2->ok         = false;
    c2->q          = g_can_rx_q2;
    c2->shadow     = true;
    c2->mark_hw    = false;               // nichts vom frueheren Einsatz als gewaehlter Kanal mitnehmen
    c2->lost_q     = 0;
    c2->mode_ev    = CT_MODE_EV_NONE;
    c2->mode_multi = false;
    c2->rx_more    = false;
    bus_attach(c2);                       // nur beim ersten Mal
    c2->ok = mcp_init(c2);
    if (!c2->ok) ct_err_add(CT_ERR_CAN, c2->idx, "CAN_%d: init failed for DUAL (SPI/mode/readback)", c2->idx);
    s_c2 = c2;                            // ab jetzt liest rx_task ihn mit (auch bei Init-Fehler: ok = false -> nicht)
    dlog(ESP_LOG_WARN, "DUAL: CAN_%d + CAN_%d (Partner %s, eigene Warteschlange -> eigene Datei)", s_c->idx,
         c2->idx, c2->ok ? "Listen Only" : "INIT FEHLERHAFT -> wird nicht gelesen");
}

static void dual_off(void)
{
    mcp_ch_t *c2 = s_c2;
    if (!c2) return;
    s_c2 = NULL;                          // rx_task liest ihn ab sofort nicht mehr
    mcp_reset(c2);                        // Config-Mode, INT aus, kein Busverkehr (SPI-Bus bleibt angeschlossen)
    c2->ok         = false;
    c2->shadow     = false;
    c2->q          = g_can_rx_q;          // falls er spaeter gewaehlter Kanal wird
    c2->mark_hw    = false;
    c2->lost_q     = 0;
    c2->mode_ev    = CT_MODE_EV_NONE;
    c2->mode_multi = false;
    c2->rx_more    = false;
    dlog(ESP_LOG_WARN, "DUAL aus: nur noch CAN_%d", s_c->idx);
}

// Betriebsart: 0/1 = ein Kanal, CAN_CH_DUAL = beide (gewaehlter Kanal dann immer CAN_0, Partner CAN_1)
static void mcp_switch_mode(int m)
{
    if (m == CAN_CH_DUAL) {
        if (s_c2) return;
        if (s_c->idx != 0) mcp_switch_channel(0);
        dual_on();
    } else {
        dual_off();
        mcp_switch_channel(m);
    }
}

// ---------- Aktiv-Modus fuer alle beteiligten Kanaele (Stufe 7) ----------
static inline bool act_cfg(const mcp_ch_t *c) { return can_cfg_profile(c->profile)->act_ok; }
static bool any_active(void)
{
    mcp_ch_t *c2 = s_c2;
    return s_c->active || (c2 && c2->active);
}
// Ein: jeder beteiligte Kanal, dessen Profil [active] hat (Partner nur mit bestandener Init). Aus: alle.
static void set_active_all(bool on)
{
    mcp_ch_t *cs[2] = { s_c, s_c2 };
    for (int i = 0; i < 2; i++) {
        mcp_ch_t *x = cs[i];
        if (!x || (on && (!act_cfg(x) || (x->shadow && !x->ok)))) continue;
        if (on != x->active) mcp_switch_active(x, on);
    }
}
// Fuehrender Kanal fuer den Flut-Test (Messzeile, Zustand): gewaehlter Kanal, wenn er [active] hat, sonst Partner
static mcp_ch_t *act_lead(void)
{
    mcp_ch_t *c2 = s_c2;
    if (act_cfg(s_c) || !c2 || !act_cfg(c2)) return s_c;
    return c2;
}

// ---------- INT-Handler + RX-Task ----------
static void IRAM_ATTR int_isr(void *arg)
{
    mcp_ch_t *c = (mcp_ch_t *)arg;
    BaseType_t hp = pdFALSE;
    c->isr_hits++;
    xSemaphoreGiveFromISR(s_rx_wake, &hp);
    if (hp) portYIELD_FROM_ISR();
}

#if CT_FLOOD_TEST
static uint32_t ft_rand_ms(uint32_t lo, uint32_t hi) { return lo + esp_random() % (hi - lo + 1); }

// ---- Messzeilen je Umschaltung (can_flood_test.h): rx_task schreibt, can_ingest holt ab (ft_take_lines) ----
typedef struct {
    uint32_t cycle, planned_ms, switch_us, drain_us, phase_ms, frames, skipped;
    uint8_t  busy_max;          // %
    bool     now_active, drain_ok;
} ft_info_t;
#define FT_RING 8
static ft_info_t         s_ft_ring[FT_RING];
static uint32_t          s_ft_wr = 0;           // nur unter s_ft_mux
static uint32_t          s_ft_rd = 0;           // nur can_ingest (unter s_ft_mux gelesen/geschrieben)
static uint32_t          s_ft_lost = 0;         // Zeilen, die wegen vollem Ring nicht mehr abgeholt wurden
static portMUX_TYPE      s_ft_mux = portMUX_INITIALIZER_UNLOCKED;
// Phase (nur rx_task)
static int64_t           s_ft_ph_t0 = 0;
static uint64_t          s_ft_ph_rx0 = 0;
static uint32_t          s_ft_ph_sk0 = 0;
static uint8_t           s_ft_busy_max = 0;
static int64_t           s_ft_win_t0 = 0;       // 100-ms-Fenster fuer rx_busy
static uint32_t          s_ft_win_b0 = 0;

static void ft_phase_begin(mcp_ch_t *c, int64_t now)
{
    s_ft_ph_t0 = now;
    s_ft_ph_rx0 = c->rx_count;                  // rx_task ist einziger Schreiber -> Lesen hier ohne Sperre ok
    s_ft_ph_sk0 = c->rx_skipped;
    s_ft_busy_max = 0;
    s_ft_win_t0 = now; s_ft_win_b0 = c->rx_busy_us;
}

// rx_busy in 100-ms-Fenstern, Maximum je Phase
static void ft_busy_tick(mcp_ch_t *c)
{
    int64_t now = esp_timer_get_time();
    int64_t dt  = now - s_ft_win_t0;
    if (dt < 100000) return;
    uint32_t b = c->rx_busy_us;
    uint32_t pct = (uint32_t)((uint64_t)(b - s_ft_win_b0) * 100u / (uint64_t)dt);
    if (pct > 100) pct = 100;
    if (pct > s_ft_busy_max) s_ft_busy_max = (uint8_t)pct;
    s_ft_win_t0 = now; s_ft_win_b0 = b;
}

// Nach einer Umschaltung: Werte der abgelaufenen Phase + der Umschaltung in den Ring, neue Phase beginnen
static void ft_publish(mcp_ch_t *c, bool now_active, uint32_t planned_ms)
{
    int64_t now = esp_timer_get_time();
    ft_busy_tick(c);
    ft_info_t f = {
        .cycle = s_ft_cycles, .planned_ms = planned_ms,
        .switch_us = c->last_switch_us, .drain_us = c->last_drain_us, .drain_ok = c->last_drain_ok,
        .phase_ms = (uint32_t)((now - s_ft_ph_t0) / 1000),
        .frames = (uint32_t)(c->rx_count - s_ft_ph_rx0), .skipped = c->rx_skipped - s_ft_ph_sk0,
        .busy_max = s_ft_busy_max, .now_active = now_active,
    };
    taskENTER_CRITICAL(&s_ft_mux);
    s_ft_ring[s_ft_wr % FT_RING] = f;
    s_ft_wr++;
    taskEXIT_CRITICAL(&s_ft_mux);
    ft_phase_begin(c, now);
}

int ft_take_lines(char *buf, size_t size)
{
    int M = 0;
    for (;;) {
        ft_info_t f;
        uint32_t lost = 0;
        taskENTER_CRITICAL(&s_ft_mux);
        if (s_ft_wr - s_ft_rd > FT_RING) {                // Ring uebergelaufen -> aelteste verloren
            lost = s_ft_wr - s_ft_rd - FT_RING;
            s_ft_rd = s_ft_wr - FT_RING;
        }
        bool have = (s_ft_rd != s_ft_wr);
        if (have) f = s_ft_ring[s_ft_rd % FT_RING];
        if (!buf) s_ft_rd = s_ft_wr;                      // verwerfen (keine Aufnahme)
        taskEXIT_CRITICAL(&s_ft_mux);
        if (!buf) { s_ft_lost = 0; return 0; }
        s_ft_lost += lost;
        if (!have) return M;
        if (size - (size_t)M < FT_LINE_MAX) return M;    // naechste Zeile beim naechsten Frame
        char lostx[48] = "";
        if (s_ft_lost) { snprintf(lostx, sizeof(lostx), " (%" PRIu32 " earlier lines lost)", s_ft_lost); }
        int L = snprintf(buf + M, FT_LINE_MAX,
                         "# FLOOD TEST: cycle %" PRIu32 ", active %s for %" PRIu32 " ms (planned); switch %" PRIu32
                         ".%" PRIu32 " ms, FIFO drained in %" PRIu32 ".%02" PRIu32 " ms%s; last phase (%s, %" PRIu32
                         " ms): %" PRIu32 " frames, %" PRIu32 " skipped, rx_busy max %u %%%s\n",
                         f.cycle, f.now_active ? "on" : "off", f.planned_ms,
                         f.switch_us / 1000, (f.switch_us % 1000) / 100, f.drain_us / 1000, (f.drain_us % 1000) / 10,
                         f.drain_ok ? "" : " (NOT EMPTY)", f.now_active ? "off" : "on", f.phase_ms,
                         f.frames, f.skipped, (unsigned)f.busy_max, lostx);
        if (L < 0) return M;
        if (L > FT_LINE_MAX - 1) L = FT_LINE_MAX - 1;     // (nicht erreichbar, max. ~230 Zeichen)
        buf[M + L - 1] = '\n';                            // bei Kuerzung trotzdem ganze Zeile
        M += L;
        s_ft_lost = 0;
        taskENTER_CRITICAL(&s_ft_mux);
        if (s_ft_wr - s_ft_rd <= FT_RING) s_ft_rd++;      // (sonst inzwischen uebergelaufen -> oben neu ordnen)
        taskEXIT_CRITICAL(&s_ft_mux);
    }
}

// Flut-Test (can_flood_test.h): Aktiv-Modus zufaellig aus/an, solange der Bediener ihn eingeschaltet hat.
// 17.12.2026 Stufe 7: schaltet wie der Knopf alle beteiligten Kanaele mit [active]; Zustand und Messzeile vom
// fuehrenden Kanal (act_lead).
static void ft_tick(void)
{
    mcp_ch_t *c = act_lead();
    int64_t now = esp_timer_get_time();
    if (s_ft_start) { s_ft_start = false; s_ft_next_us = 0; }
    if (s_ft_next_us == 0) {                              // gerade gestartet
        if (!c->active) {
            if (s_req_active < 0) {                       // Einschalten wurde abgelehnt (Profil ohne [active])
                s_ft_armed = false;
                dlog(ESP_LOG_ERROR, "FLUT-TEST nicht gestartet: Aktiv-Modus nicht moeglich");
            }
            return;                                       // sonst: Anforderung noch nicht abgearbeitet
        }
        s_ft_next_us = now + (int64_t)ft_rand_ms(FT_ON_MIN_MS, FT_ON_MAX_MS) * 1000;
        ft_phase_begin(c, now);
        dlog(ESP_LOG_WARN, "FLUT-TEST gestartet (an %d..%d ms, aus %d..%d ms)",
             FT_ON_MIN_MS, FT_ON_MAX_MS, FT_OFF_MIN_MS, FT_OFF_MAX_MS);
        return;
    }
    ft_busy_tick(c);
    if (now < s_ft_next_us) return;
    if (c->active) {
        uint32_t off = ft_rand_ms(FT_OFF_MIN_MS, FT_OFF_MAX_MS);
        s_ft_cycles++;
        set_active_all(false);
        ft_publish(c, false, off);
        dlog(ESP_LOG_WARN, "FLUT-TEST: Zyklus %" PRIu32 ", Aktiv aus fuer %" PRIu32 " ms", s_ft_cycles, off);
        s_ft_next_us = now + (int64_t)off * 1000;
    } else {
        uint32_t on = ft_rand_ms(FT_ON_MIN_MS, FT_ON_MAX_MS);
        set_active_all(true);
        if (!c->active) {
            s_ft_armed = false;
            dlog(ESP_LOG_ERROR, "FLUT-TEST beendet: Aktiv-Modus liess sich nicht wieder einschalten");
            return;
        }
        ft_publish(c, true, on);
        s_ft_next_us = now + (int64_t)on * 1000;
    }
}
#endif

// 16.12.2026 Zweikanal-Test: beide Chips abwechselnd in kurzen Scheiben lesen. Der Chip-FIFO (26) ist bei der
// hoechsten gemessenen Flutrate (6850 Frames/s) nach 3,8 ms voll -> keiner darf laenger warten als eine Scheibe
// des anderen.
#define RX_DUAL_SLICE_US 1000

// 16.12.2026 (SPI 16 MHz): Leitungspruefung im Betrieb. Wechselndes 32-Bit-Muster in das freie letzte RAM-Wort
// (0xBFC, siehe mcp_init) schreiben und zuruecklesen -> jedes Bit beider Richtungen (MOSI/MISO) wird
// regelmaessig mit 0 und 1 geprueft. Nur rx_task (kein Wettlauf mit Reset/Init beim Kanalwechsel).
#define SPI_CHECK_US 1000000
static void spi_check(mcp_ch_t *c)
{
    if (!c->spi || !c->ok) return;
    uint32_t pat = (c->spi_chk * 2654435761u) ^ ((c->spi_chk & 1) ? 0xA55A3CC3u : 0x5AA5C33Cu);
    reg_write32(c, RAM_START + 2044, pat);
    if (reg_read32(c, RAM_START + 2044) != pat) {
        c->spi_err++;
        dlog(ESP_LOG_ERROR, "SPI-Pruefung: RAM-Muster falsch zurueckgelesen (Leitung/Takt?)");
        ct_err_add(CT_ERR_CAN, c->idx, "CAN_%d: SPI check failed (pattern read back wrong)", c->idx);
    }
    c->spi_chk++;
}

static void rx_task(void *arg)
{
    int64_t spichk_last = 0;
    for (;;) {
        mcp_ch_t *c = s_c;                                   // aktiver Kanal (nur dieser Task schaltet um)
        mcp_ch_t *c2 = s_c2;                                 // Zweikanal-Test: mitlesender Chip (sonst NULL)
        // INT-getrieben; kurzer Timeout als Sicherheitsnetz (26er-FIFO reicht dann auch ohne INT).
        // Nach Abbruch durch RX_SLICE_US (FIFO nicht leer) nicht warten, nur Anforderungen abarbeiten.
        bool more = c->rx_more || (c2 && c2->rx_more);
        xSemaphoreTake(s_rx_wake, more ? 0 : pdMS_TO_TICKS(RX_POLL_MS));

        int rc = s_req_ch;                                   // Kanal/DUAL angefordert? (Stufe 7)
        if (rc >= 0) {
            s_req_ch = -1;
            if (any_active()) dlog(ESP_LOG_WARN, "Kanalwechsel im Aktiv-Modus gesperrt");
            else            { mcp_switch_mode(rc); c = s_c; c2 = s_c2; }
        }
        int ra = s_req_active;                               // Aktiv-Modus an/aus? (alle Kanaele mit [active])
        if (ra >= 0) { s_req_active = -1; set_active_all(ra); }
#if CT_FLOOD_TEST
        if (s_ft_armed) ft_tick();
#endif

#if CT_HW_TS
        // Zeitbasis-Abgleich alle 100 ms (haelt auch die 64-Bit-Erweiterung des TBC aktuell, Busruhe egal)
        if (c->ts_need_hard || esp_timer_get_time() - c->ts_last_sync >= TS_SYNC_US) ts_sync(c, c->ts_need_hard);
        if (c2 && c2->ok && (c2->ts_need_hard || esp_timer_get_time() - c2->ts_last_sync >= TS_SYNC_US))
            ts_sync(c2, c2->ts_need_hard);
#endif

        if (esp_timer_get_time() - spichk_last >= SPI_CHECK_US) {
            spichk_last = esp_timer_get_time();
            spi_check(c);
            if (c2) spi_check(c2);
        }

        // Keep-Alive je aktivem Kanal (Stufe 7: im DUAL auch der Partner, mit seinem eigenen Profil)
        for (int k = 0; k < 2; k++) {
            mcp_ch_t *x = k ? c2 : c;
            if (!x || !x->active || esp_timer_get_time() < x->next_nm_us) continue;
            int64_t cyc = (int64_t)can_cfg_profile(x->profile)->act_cycle_ms * 1000LL;
            x->next_nm_us += cyc;
            // kein Nachholen; 17.12.2026: im Raster bleiben (statt "ab jetzt"), damit der Versatz zum anderen
            // Kanal (mcp_switch_active) auch nach einer Verzoegerung erhalten bleibt
            while (x->next_nm_us < esp_timer_get_time()) x->next_nm_us += cyc;
            mcp_nm_tick(x);
        }

#if CT_VERLUST_TEST
        {   // Fehlereinspeisung (can_vt.h): Empfang kurz anhalten -> Chip-FIFO (28) laeuft ueber
            static int64_t vt_done = -1;
            vt_maybe_pause(&vt_done, VT_HW_PHASE_S, VT_HW_PAUSE_MS);
        }
#endif

        // 15.12.2026 (Lasttest Bus-Flut): Die Schleife laeuft hoechstens RX_SLICE_US am Stueck, dann geht es
        // oben weiter (Anforderungen Aktiv/Kanal/Profil, ts_sync) - vorher hing sie bei Dauerflut fest.
        // rx_more = FIFO war beim Abbruch noch nicht leer -> oben NICHT auf INT warten.
        if (!c2) {
            c->rx_more = !rx_read_fifo(c, RX_SLICE_US);
        } else {                                             // Zweikanal-Test: abwechselnd, aktiver Kanal zuerst
            c->rx_more = !rx_read_fifo(c, RX_DUAL_SLICE_US);
            if (c2->ok) c2->rx_more = !rx_read_fifo(c2, RX_DUAL_SLICE_US);
        }
    }
}

// Chip-FIFO lesen, bis er leer ist oder budget_us um sind (nur rx_task, auch aus den Umschaltfunktionen).
// Rueckgabe true = FIFO leer.
// UINC: gelesenen Frame im Chip freigeben (FIFO weiterschieben). 16.12.2026: nur Byte 1 von C1FIFOCON1
// schreiben (UINC = Bit 8; TXREQ/FRESET im selben Byte bleiben 0, wie vorher beim ganzen Register).
static inline void rx_uinc(mcp_ch_t *c) { reg_write8(c, REG_C1FIFOCON1 + 1, 0x01); }
static int  rx_avail(mcp_ch_t *c, uint32_t sta, uint16_t ua);
// 16.12.2026 Stufe 4: Zaehler je Rolle - gewaehlter Kanal wie bisher (rx_count, g_can_drops), mitlesender Chip
// eigene (rx_shadow, q_drops_shadow), damit Datei-Abschlusszeile und Diagnose des gewaehlten Kanals stimmen.
static inline void rx_count_frame(mcp_ch_t *c)
{
    taskENTER_CRITICAL(&s_cnt_mux);
    if (c->shadow) c->rx_shadow++; else c->rx_count++;
    taskEXIT_CRITICAL(&s_cnt_mux);
}
static inline void rx_count_drop(mcp_ch_t *c)
{
    if (c->shadow) c->q_drops_shadow++; else g_can_drops++;
    c->tot_drops++;
}
// 17.12.2026 Fehlerspeicher: Beginn einer Verlustserie (Warteschlange voll). Gleiche Folgeeintraege zaehlt
// ct_err_add nur hoch. Kostet einige us (CRC + Cache-Rueckschreiben), daher nur am Beginn einer Serie.
static void rx_err_queue_full(mcp_ch_t *c)
{
    ct_err_add(CT_ERR_CAN, c->idx, "CAN_%d: receive queue full, frames dropped (marked)", c->idx);
}
enum { RX_TOOK, RX_SKIPPED, RX_STALE };                  // Ergebnis von rx_take_one
static int  rx_take_one(mcp_ch_t *c, uint16_t ua, bool later_in_batch);

static bool rx_read_fifo(mcp_ch_t *c, int64_t budget_us)
{
    int64_t slice_t0 = esp_timer_get_time();
    bool empty = false, timeout = false;
    while (!timeout) {
        // FIFOSTA1 + FIFOUA1 liegen hintereinander (0x060/0x064) -> EIN Transfer statt zwei
        uint8_t su[8];
        reg_read_buf(c, REG_C1FIFOSTA1, su, sizeof(su));
        c->rx_sta_reads++;
        uint32_t sta = su[0] | (su[1] << 8) | (su[2] << 16) | ((uint32_t)su[3] << 24);
        if (sta & (1u << 3)) {                           // RXOVIF: Chip-FIFO war voll
            if (c->shadow) c->ovf_shadow++;              // mitlesender Chip: eigener Zaehler
            else           g_can_hw_ovf++;
            c->tot_ovf++;
            c->mark_hw = true;                           // naechster gelesene Frame traegt die Markierung
            ct_err_add(CT_ERR_CAN, c->idx, "CAN_%d: chip FIFO overflow (marked in the file)", c->idx);
            reg_write32(c, REG_C1FIFOSTA1, 0);           // RXOVIF loeschen (Rest read-only)
        }
        if (!(sta & 0x1)) { empty = true; break; }       // TFNRFNIF=0: FIFO leer
        uint16_t ua = su[4] | (su[5] << 8);

        // 16.12.2026 (Zweikanal-Flut): alle Frames, die laut dieser EINEN Statusabfrage schon da sind, am
        // Stueck abholen (vorher je Frame eine eigene Statusabfrage = 3 statt 2 Transfers je Frame).
        // Nach einem nur freigegebenen (ungelesenen) Frame oder einem erkannten Altobjekt neue Statusabfrage:
        // UINC gibt es nur fuer Objekte, die als echt belegt sind (Statusflag "nicht leer" bzw. Zeitstempel).
        int n = rx_avail(c, sta, ua);
        for (int k = 0; k < n; k++, ua += RX_OBJ_SIZE) {
            int r = rx_take_one(c, ua, k > 0);
            if (esp_timer_get_time() - slice_t0 >= budget_us) { timeout = true; break; }
            if (r != RX_TOOK) break;
        }
        // 16.12.2026: INT (aktiv LOW) haengt nur an "FIFO nicht leer" und "Ueberlauf" (C1INT: RXIE, RXOVIE) ->
        // HIGH = nichts mehr abzuholen, ohne SPI-Statusabfrage. Nur NACH mindestens einer echten Statusabfrage
        // je Aufruf (oben), damit der 2-ms-Poll als Rueckfallebene bei gestoertem INT weiter wirkt.
        // Noch LOW (Flag/Pegel kurz verzoegert) -> normale Statusabfrage.
        if (!timeout && gpio_get_level(c->pins->irq)) { empty = true; break; }
    }
    c->rx_busy_us += (uint32_t)(esp_timer_get_time() - slice_t0);   // Diagnose: Lesezeit je Sekunde
    return empty;
}

// 16.12.2026: Wie viele Frames liegen ab ua am Stueck im Chip-FIFO? Im Empfangs-FIFO ist FIFOCI der Index,
// in den der Chip den NAECHSTEN Frame schreibt, ua zeigt auf den naechsten zu lesenden -> Differenz
// (gleich + TFERFFIF = voll). Nur bis zum Ring-Ende, danach beginnt FIFO1 wieder bei FIFO1_BASE -> neue
// Statusabfrage. (So liest auch der Linux-Treiber mcp251xfd: Kopf aus FIFOCI, Schwanz aus FIFOUA.)
// Gegenprobe mit den Flags voll/halb voll; jede Ungereimtheit -> nur 1 Frame (alter Weg) + Zaehler ci_bad.
// Spaeter gelesenes FIFOCI kann nur GROESSER sein (neue Frames) -> n ist nie zu gross.
static int rx_avail(mcp_ch_t *c, uint32_t sta, uint16_t ua)
{
    if (!c->batch_ok) return 1;
    unsigned off = (unsigned)ua - FIFO1_BASE;            // ua < FIFO1_BASE -> riesig -> unten verworfen
    int      rd  = (int)(off / RX_OBJ_SIZE);
    int      ci  = (int)((sta >> 8) & 0x1F);
    bool     full = sta & (1u << 2), half = sta & (1u << 1);
    if (off % RX_OBJ_SIZE || rd >= RX_FIFO_DEPTH || ci >= RX_FIFO_DEPTH) goto bad;
    int n = (ci - rd + RX_FIFO_DEPTH) % RX_FIFO_DEPTH;
    if (n == 0) { if (!full) goto bad; n = RX_FIFO_DEPTH; }
    else if (full) goto bad;
    // grobe Probe (Grenze von "halb voll" bei 26 Plaetzen offen gelassen): faengt falsch gedeutetes FIFOCI
    if ((half && n < RX_FIFO_DEPTH / 2 - 1) || (!half && n > RX_FIFO_DEPTH / 2 + 1)) goto bad;
    return n < RX_FIFO_DEPTH - rd ? n : RX_FIFO_DEPTH - rd;
bad:
    c->rx_ci_bad++;
    return 1;
}

// Einen Frame an RAM-Offset ua verarbeiten und freigeben (UINC). Nur rx_read_fifo.
// later_in_batch = nicht das erste Objekt nach der Statusabfrage: dann ist es nur ueber FIFOCI als belegt
// ausgewiesen -> Altobjekt-Probe ueber den Zeitstempel (siehe unten), kein Ueberspringen ohne Lesen.
static int rx_take_one(mcp_ch_t *c, uint16_t ua, bool later_in_batch)
{
    // 15.12.2026: Queue voll -> Frame gar nicht erst lesen, nur zaehlen und freigeben. Vorher wurde
    // jeder verworfene Frame komplett ueber SPI gelesen; bei ~5100 Frames/s war mcp_rx dadurch
    // dauerbeschaeftigt und can_ingest (gleicher Kern, niedrigere Prioritaet) bekam fast keine
    // Rechenzeit -> statt ~3600/s kamen nur ~180 Frames/s in die Datei (Einbruch statt Saettigung).
    // Der Verlust bleibt exakt gezaehlt und wird am naechsten durchgekommenen Frame vermerkt.
    // 16.12.2026: Nur fuer das erste Objekt nach einer Statusabfrage (durch "nicht leer" belegt) - ein
    // weiteres Objekt des Stapels koennte ein Altobjekt sein und wird erst nach der Probe freigegeben.
    // 16.12.2026 Stufe 4: jeder Chip in seine eigene Warteschlange (c->q), auch der mitlesende.
    if (uxQueueSpacesAvailable(c->q) == 0) {
        if (later_in_batch) return RX_SKIPPED;           // ungelesen, NICHT freigegeben -> neue Statusabfrage
        rx_count_drop(c);
        if (c->lost_q == 0) rx_err_queue_full(c);        // Fehlerspeicher: einmal je Verlustserie
        if (c->lost_q < 0xFFFF) c->lost_q++;
        if (!c->shadow) c->rx_skipped++;                 // (Flut-Test-Zeile/Log: gewaehlter Kanal)
        rx_count_frame(c);
        rx_uinc(c);
        return RX_SKIPPED;
    }

    // 15.12.2026: Nur so viel lesen, wie der Frame hat. Erst Header + 8 Byte (Classic komplett,
    // 20 Byte in EINEM Transfer statt immer 76 Byte in zwei), Rest nur bei FD-Frames > 8 Byte.
    // RAM-Zugriffe bleiben 4-Byte-ausgerichtet (ua, RX_HDR und die Laengen sind Vielfache von 4).
    uint8_t obj[RX_HDR + 64];                        // Header (8 bzw. 12 mit Zeitstempel) + max 64 Daten
    reg_read_buf(c, RAM_START + ua, obj, RX_HDR + 8);
#if CT_HW_TS
    // 16.12.2026 Altobjekt-Probe (Errata MCP2518FD DS80000789: FIFOCI kann verfaelscht sein -> man liest ueber
    // das echte FIFO-Ende hinaus in alte Frames; im Flut-Test 2x je 26 alte Frames mit gleichem Zeitstempel in
    // der Datei). Gegenmittel wie im Linux-Treiber mcp251xfd: Zeitstempel. Ein echter Folge-Frame im Stapel ist
    // neuer als sein Vorgaenger, hoechstens 1 s (der Stapel wartet nie so lange). Sonst: Altobjekt -> nicht
    // verwenden, NICHT freigeben, neue Statusabfrage.
    uint32_t tbc = obj[8] | (obj[9] << 8) | (obj[10] << 16) | ((uint32_t)obj[11] << 24);
    if (later_in_batch) {
        uint32_t dt = tbc - c->last_tbc;                 // modulo 2^32 (TBC-Ueberlauf egal)
        if (dt == 0 || dt > 1000000u) { c->rx_stale++; return RX_STALE; }
    }
    c->last_tbc = tbc;
#endif

    uint32_t r0 = obj[0] | (obj[1] << 8) | (obj[2] << 16) | ((uint32_t)obj[3] << 24);
    uint32_t r1 = obj[4] | (obj[5] << 8) | (obj[6] << 16) | ((uint32_t)obj[7] << 24);

    can_trace_t e;
    bool ide = (r1 >> 4) & 1;                        // Extended?
    e.ext = ide;
    e.fd  = (r1 >> 7) & 1;                           // FDF
    e.len = dlc2len(r1 & 0x0F);
    if (e.len > 64) e.len = 64;
    if (e.len > 8) {
        size_t rest = ((e.len + 3u) & ~3u) - 8;      // auf 4 Byte aufgerundet, max 56 -> ein Transfer
        reg_read_buf(c, RAM_START + ua + RX_HDR + 8, obj + RX_HDR + 8, rest);
    }
    if (ide) {
        uint32_t sid = r0 & 0x7FF;
        uint32_t eid = (r0 >> 11) & 0x3FFFF;
        e.id = (sid << 18) | eid;                    // 29-bit
    } else {
        e.id = r0 & 0x7FF;                           // 11-bit
    }
#if CT_HW_TS
    // 3. Wort = TBC-Stand am Frame-Anfang (SOF), vom Chip beim Empfang gesetzt
    uint32_t r2 = obj[8] | (obj[9] << 8) | (obj[10] << 16) | ((uint32_t)obj[11] << 24);
    e.ts_us = ts_frame(c, r2);
#else
    e.ts_us = esp_timer_get_time();                  // Software: Zeit beim Auslesen
#endif
    memcpy(e.data, obj + RX_HDR, e.len);             // Daten hinter dem Header
    e.ch = (uint8_t)c->idx;                          // 16.12.2026 Stufe 4: Herkunft (Datei/Anzeige je Kanal)
    // 10.12.2026: Verluste am naechsten DURCHGEKOMMENEN Frame markieren (-> "# VERLUST:" im Trace)
    e.lost_hw = c->mark_hw;
    e.lost_q  = c->lost_q;
    e.mode_ev    = c->mode_ev;                       // 15.12.2026: Umschaltung Aktiv-Modus ("# MODE:")
    e.mode_multi = c->mode_multi;

    if (xQueueSend(c->q, &e, 0) != pdTRUE) {
        rx_count_drop(c);
        if (c->lost_q == 0) rx_err_queue_full(c);
        if (c->lost_q < 0xFFFF) c->lost_q++;         // Markierungen bleiben fuer den naechsten Frame
    } else {
        c->mark_hw = false;
        c->lost_q  = 0;
        c->mode_ev = CT_MODE_EV_NONE;
        c->mode_multi = false;
    }
    rx_count_frame(c);
    rx_uinc(c);
    return RX_TOOK;
}

// Diagnose: 1x/s empfangene Frames + Fehlerzaehler
static void diag_task(void *arg)
{
    for (;;) {
        vTaskDelay(pdMS_TO_TICKS(1000));
        static uint64_t last_rx = 0;
        uint64_t rx = rx_count_sum();
        mcp_ch_t *rc = s_c;
        uint32_t trec = reg_read32(rc, REG_C1TREC);
        if (rc->spi) rc->diag_trec = trec;        // fuer can_tracer_get_diag (WLAN); nicht, wenn gerade umgeschaltet
        mcp_ch_t *c = s_c;
        trec = c->diag_trec;
        // 15.12.2026: rx_busy = Anteil der Sekunde in der Lese-Schleife (Kern 1), skip = Frames/s, die wegen
        // voller Queue ungelesen freigegeben wurden (zaehlen auch in drops)
        // 16.12.2026: sta = Statusabfragen/s (Frames/s geteilt durch sta = Frames je Abfrage), ci_bad soll 0 bleiben
        static uint32_t last_busy = 0, last_skip = 0, last_sta = 0;
        uint32_t busy = CH_SUM(rx_busy_us), skip = CH_SUM(rx_skipped), sta = CH_SUM(rx_sta_reads);
        ESP_LOGI(TAG, "CAN_%d%s rx=%" PRIu64 " (+%" PRIu64 "/s) drops=%" PRIu32 " hw_ovf=%" PRIu32
                      " isr=%" PRIu32 " INT=%d REC=%" PRIu32 " TEC=%" PRIu32 " flags=0x%02" PRIx32
                      " %s nm_ok=%" PRIu32 " nm_fail=%" PRIu32 " rx_busy=%" PRIu32 "%% skip=+%" PRIu32 "/s"
                      " sta=+%" PRIu32 "/s ci_bad=%" PRIu32 " stale=%" PRIu32 " spi_err=%" PRIu32,
                 c->idx, c->ok ? "" : "(INIT-FEHLER)", rx, rx - last_rx, g_can_drops, g_can_hw_ovf, CH_SUM(isr_hits),
                 gpio_get_level(c->pins->irq), trec & 0xFF, (trec >> 8) & 0xFF, (trec >> 16) & 0xFF,
                 c->active ? "AKTIV" : "listen", CH_SUM(nm_ok), CH_SUM(nm_fail), (busy - last_busy) / 10000u,
                 skip - last_skip, sta - last_sta, CH_SUM(rx_ci_bad), CH_SUM(rx_stale), CH_SUM(spi_err));
        last_rx = rx; last_busy = busy; last_skip = skip; last_sta = sta;
        mcp_ch_t *c2 = s_c2;
        if (c2) {                                 // Zweikanal-Test: mitlesender Chip (rx_busy oben = beide)
            static uint64_t last_rx2 = 0, last_q2 = 0;
            taskENTER_CRITICAL(&s_cnt_mux);
            uint64_t rx2 = c2->rx_shadow, q2 = s_q2_rx, mk2 = s_q2_marked;
            taskEXIT_CRITICAL(&s_cnt_mux);
            ESP_LOGI(TAG, "  CAN_%d%s mitlesend rx=%" PRIu64 " (+%" PRIu64 "/s) hw_ovf=%" PRIu32 " INT=%d"
                          " | q2 ab=%" PRIu64 " (+%" PRIu64 "/s) drops=%" PRIu32 " vermerkt=%" PRIu64 " bad=%" PRIu32,
                     c2->idx, c2->ok ? "" : "(INIT-FEHLER)", rx2, rx2 - last_rx2, c2->ovf_shadow,
                     gpio_get_level(c2->pins->irq), q2, q2 - last_q2, c2->q_drops_shadow, mk2, s_q2_bad);
            last_rx2 = rx2; last_q2 = q2;
        }

        // 08.12.2026: Speicher-Telemetrie alle 10 s (Absturz esp_hosted bei erschoepftem internem
        // DMA-RAM waehrend WLAN-Download). dma=frei/Minimum seit Start, blk=groesster freier Block,
        // hosted=verworfene Pakete (statt Reset) und Pool-Bloecke (Pool gibt nie zurueck).
        static int mem_div = 0;
        if (++mem_div >= 10) {
            mem_div = 0;
            const uint32_t caps = MALLOC_CAP_DMA | MALLOC_CAP_INTERNAL;
            ct_hosted_stats_t hs;
            ct_hosted_get_stats(&hs);
            ESP_LOGI(TAG, "MEM dma=%u min=%u blk=%u int=%u | hosted rx_drop=%" PRIu32 " tx_drop=%" PRIu32
                          " pool=%" PRIu32 " (rx %" PRIu32 "/%d tx %" PRIu32 "/%d) budget_hit=%" PRIu32 " pool_fail=%" PRIu32,
                     (unsigned)heap_caps_get_free_size(caps), (unsigned)heap_caps_get_minimum_free_size(caps),
                     (unsigned)heap_caps_get_largest_free_block(caps),
                     (unsigned)heap_caps_get_free_size(MALLOC_CAP_INTERNAL),
                     hs.rx_drop, hs.tx_drop, hs.pool_blocks, hs.pool_rx, CT_BUDGET_RX_BLOCKS,
                     hs.pool_tx, CT_BUDGET_TX_BLOCKS, hs.budget_hit, hs.pool_fail);
            ESP_LOGI(TAG, "MEM stream=%" PRIu32 "+%" PRIu32 " max=%" PRIu32 " drop=%" PRIu32 " grow=%" PRIu32
                          " pkts_max=%" PRIu32 " | sta rx=%" PRIu32 " mcast=%" PRIu32,
                     hs.sbuf0, hs.sbuf1, hs.stream_max, hs.stream_drop, hs.stream_grow,
                     hs.stream_pkts_max, hs.rx_pkts, hs.rx_mcast);
        }
    }
}

// 17.12.2026 Stufe 6: Den zweiten Kanal liest jetzt can_ingest2 (can_trace_view.c: eigene Datei + EVT) statt
// des zaehlenden Platzhalters aus Stufe 4. Die Pruefungen bleiben: Kanal stimmt, Zeit laeuft nicht rueckwaerts,
// Verlust-Vermerke addieren sich zu den Verlusten der Warteschlange (Zaehler s_q2_* oben, /api/ids dual).
// Nur aus can_ingest2 aufrufen (ein Aufrufer -> last_ts ohne Sperre).
// Stufe 7: Partner ist immer CAN_1 (im DUAL ist CAN_0 der gewaehlte Kanal). Nach "DUAL aus" duerfen noch Frames in
// der Warteschlange liegen -> Kanal gegen CAN_1 pruefen, nicht gegen s_c2.
void can_tracer_dual_seen(const can_trace_t *e)
{
    static int64_t last_ts = 0;
    if (e->ch != 1 || e->ts_us < last_ts) s_q2_bad++;
    last_ts = e->ts_us;
    taskENTER_CRITICAL(&s_cnt_mux);
    s_q2_rx++;
    s_q2_marked += e->lost_q;
    taskEXIT_CRITICAL(&s_cnt_mux);
}

int can_tracer_dual_channel(void)
{
    mcp_ch_t *c2 = s_c2;
    return c2 ? c2->idx : -1;
}

const char *can_tracer_channel_name(int ch) { return ch == 0 ? "CAN_0" : "CAN_1"; }

// Verlust-Zaehler eines Kanals (Abschlusszeile der Datei, Drops-Anzeige), fortlaufend (Clear nullt sie nicht).
// Stufe 7: je Chip, unabhaengig von der Rolle (waehrend REC ist die Betriebsart gesperrt).
void can_tracer_loss_counts(int ch, uint32_t *hw_ovf, uint32_t *q_drops)
{
    const mcp_ch_t *c = &s_chs[ch & 1];
    *hw_ovf = c->tot_ovf; *q_drops = c->tot_drops;
}

bool can_tracer_ch_ok(int ch) { return s_chs[ch & 1].ok; }

// Aktiv-Modus einschaltbar: mindestens ein beteiligter Kanal hat [active] im Profil
bool can_tracer_active_avail(void)
{
    mcp_ch_t *c2 = s_c2;
    return act_cfg(s_c) || (c2 && act_cfg(c2));
}

// ---------- Public (gleiche Signatur wie TWAI-Backend) ----------
void can_tracer_start(void)
{
    // 17.12.2026 Stufe 6: Empfangswarteschlangen im PSRAM statt im internen RAM (bis dahin je 256 x 80 B = 20 KB).
    // Im Zweikanal-Test blieben sonst nur ~1 KB DMA-faehiger interner RAM; waehrend einer WLAN-Abfrage
    // scheiterte dann ein SD-Schreibzugriff (EIO, beide Aufnahmen abgebrochen). Zugriff nur aus Tasks.
    // 17.12.2026 Stufe 7: zweite Warteschlange immer (DUAL im Betrieb waehlbar), ebenfalls PSRAM.
    // Log-Queue (dlog) auch im PSRAM: 16 Zeilen, damit beim Start beider Chips nichts verloren geht.
    g_can_rx_q  = xQueueCreateWithCaps(RX_QUEUE_LEN, sizeof(can_trace_t), MALLOC_CAP_SPIRAM);
    g_can_rx_q2 = xQueueCreateWithCaps(RX_QUEUE_LEN, sizeof(can_trace_t), MALLOC_CAP_SPIRAM);
    s_dlog_q    = xQueueCreateWithCaps(DLOG_N, sizeof(dlog_t), MALLOC_CAP_SPIRAM);
    s_rx_wake   = xSemaphoreCreateBinary();
    configASSERT(g_can_rx_q && g_can_rx_q2 && s_dlog_q && s_rx_wake);

    // Kanal-Strukturen: beide Kanaele bekommen ihren Zustand, aufgebaut wird nur der Startkanal
    for (int i = 0; i < CAN_CH_COUNT; i++) {
        mcp_ch_t *c = &s_chs[i];
        c->idx     = i;
        c->pins    = &s_pins[i];
        c->host    = s_pins[i].host;
        c->spi     = NULL;
        c->spi_mtx = xSemaphoreCreateMutex();
        configASSERT(c->spi_mtx);
        c->profile = (can_profile_t)i;             // 17.12.2026 (Stufe 5): Kanal n -> Profil Cn.CFG, fest
        c->q       = g_can_rx_q;                   // Stufe 4: gewaehlter Kanal -> g_can_rx_q (Kanalwechsel egal)
        c->mode_ev = CT_MODE_EV_NONE;
        c->last_drain_ok = true;
    }

    // Startkanal aus TRACER.CFG (Standard CAN_0; 2 = DUAL, dann CAN_0 + CAN_1); die Pins eines nicht benutzten
    // Kanals bleiben unberuehrt (Chip nach Power-on im Config-Mode)
    gpio_install_isr_service(0);
    int sc = can_cfg_general()->start_channel;
    mcp_ch_t *c = &s_chs[sc == CAN_CH_DUAL ? 0 : (sc & 1)];
    s_c = c;
    bus_attach(c);
    c->ok = mcp_init(c);
    if (!c->ok) ct_err_add(CT_ERR_CAN, c->idx, "CAN_%d: init failed at start (SPI/mode/readback)", c->idx);
    if (sc == CAN_CH_DUAL) dual_on();          // vor dem Start von rx_task (Abnehmer: can_ingest2)

    // Hoechste Prioritaet: der Chip-FIFO fasst nur 28 Frames (~30 ms bei 920 Frames/s; RX per INT,
    // 2-ms-Poll nur als Rueckfallebene). esp_hosted-Tasks laufen mit Prio 23 ohne Kernbindung; beim C6-Start (SDIO-Init
    // + Konsolenausgabe) blockierten sie Kern 1 einmal laenger als 30 ms -> hw_ovf=1.
    // Der Task schlaeft fast immer und leert je Aufwachen nur wenige Frames -> andere Tasks kaum betroffen.
    xTaskCreatePinnedToCore(rx_task,   "mcp_rx",   4096, NULL, configMAX_PRIORITIES - 1, NULL, 1);
    xTaskCreatePinnedToCore(diag_task, "mcp_diag", 4096, NULL, 3, NULL, 0);   // 4096: + MEM-Zeile
    xTaskCreatePinnedToCore(dlog_task, "mcp_log",  3072, NULL, 2, NULL, 0);   // Logzeilen aus mcp_rx (dlog)

    ESP_LOGI(TAG, "MCP2518FD listen-only gestartet, CAN_%d%s, Profil %s (SCLK=%d MOSI=%d MISO=%d CS=%d INT=%d)",
             c->idx, s_c2 ? " + CAN_1 (DUAL)" : "", can_cfg_profile(c->profile)->name, c->pins->sclk, c->pins->mosi,
             c->pins->miso, c->pins->cs, c->pins->irq);
}

void can_tracer_set_channel(int ch)
{
    if (ch >= 0 && ch <= CAN_CH_DUAL) s_req_ch = ch;        // rx_task setzt es um (Stufe 7: auch DUAL)
}
int  can_tracer_get_channel(void) { return s_c->idx; }
bool can_tracer_channel_ok(void)  { return s_c->ok; }
const char *can_tracer_channel_desc(void) { return s_c->idx == 0 ? "CAN_0" : "CAN_1"; }

void can_tracer_set_active(bool on)
{
    s_req_active = on ? 1 : 0;                       // rx_task setzt es um
#if CT_FLOOD_TEST
    s_ft_start = on;                                 // Reihenfolge: erst Anforderung, dann Test (ft_tick)
    s_ft_armed = on;
#endif
}
bool can_tracer_get_active(void)
{
#if CT_FLOOD_TEST
    if (s_ft_armed) return true;                     // Test laeuft: Knopf "an", Kanal/Profil gesperrt, auch in Aus-Phasen
#endif
    return any_active();                             // Stufe 7: irgendein beteiligter Kanal
}
void can_tracer_get_nm_tx_stats(uint32_t *ok, uint32_t *fail) { *ok = CH_SUM(nm_ok); *fail = CH_SUM(nm_fail); }

void can_tracer_get_diag(can_diag_t *d)
{
    mcp_ch_t *c = s_c;
    uint32_t trec = c->diag_trec;
    d->rx = rx_count_sum();
    d->isr = CH_SUM(isr_hits);
    d->rec = trec & 0xFF; d->tec = (trec >> 8) & 0xFF; d->flags = (trec >> 16) & 0xFF;
    d->ch_ok = c->ok;
    d->sta_reads = CH_SUM(rx_sta_reads);
    d->ci_bad    = CH_SUM(rx_ci_bad);
    d->stale     = CH_SUM(rx_stale);
    d->spi_khz   = c->spi_khz;
    d->spi_chk   = CH_SUM(spi_chk);
    d->spi_err   = CH_SUM(spi_err);
    d->batch_ok  = c->batch_ok;
#if CT_HW_TS
    d->ts_hw = true;
    d->ts_err_us = c->ts_err_us; d->ts_resync = CH_SUM(ts_resync);
    d->ts_fallback = CH_SUM(ts_fallback); d->ts_back = CH_SUM(ts_back); d->ts_torn = CH_SUM(ts_torn);
#else
    d->ts_hw = false;
    d->ts_err_us = 0; d->ts_resync = 0; d->ts_fallback = 0; d->ts_back = 0; d->ts_torn = 0;
#endif
    mcp_ch_t *c2 = s_c2;
    d->dual = c2 != NULL;
    if (c2) {
        d->ch2 = (uint8_t)c2->idx;
        d->ok2 = c2->ok;
        taskENTER_CRITICAL(&s_cnt_mux);
        d->rx2 = c2->rx_shadow;
        taskEXIT_CRITICAL(&s_cnt_mux);
        d->ovf2 = c2->ovf_shadow;
        d->q2_drops = c2->q_drops_shadow;
        taskENTER_CRITICAL(&s_cnt_mux);
        d->q2_rx = s_q2_rx; d->q2_marked = s_q2_marked;
        taskEXIT_CRITICAL(&s_cnt_mux);
        d->q2_bad = s_q2_bad;
#if CT_HW_TS
        d->ts_err2_us = c2->ts_err_us;
#else
        d->ts_err2_us = 0;
#endif
    }
}

const char *can_tracer_ts_desc(void)
{
    return CT_HW_TS ? "hardware (MCP2518FD, start of frame)" : "software (when read)";
}

can_profile_t can_tracer_get_profile(void) { return s_c->profile; }

const char *can_tracer_profile_name(can_profile_t p)
{
    return (p < CAN_PROFILE_COUNT) ? can_cfg_profile(p)->name : "?";
}

#endif // USE_MCP2518FD
