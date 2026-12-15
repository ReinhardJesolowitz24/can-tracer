// ============================================================================
//  MCP2518FD CAN-FD Listen-Only-Empfaenger ueber SPI  (Waveshare 2-CH CAN FD HAT)
//  Auf HW verifiziert 2026-07-03 (CAN-FD-Bus 500k/2M, Abgleich mit einem Referenz-Interface).
//  2026-12-07: INT-Fix (MODIE->RXOVIE, MODIF wird geloescht), FIFO 28, HW-Overflow-Zaehler.
//  2026-12-07: Aktiv-Modus (opt-in): Normal-Mode (ACK) + zyklische Keep-Alive-Botschaft ueber TXQ.
//              Default bleibt Listen Only (null Bus-Einfluss).
//  2026-12-11: Profile (Bit-Timing, Keep-Alive) aus der SD-Konfiguration (can_cfg.h) statt fest im Code.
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
// Immer nur EIN Kanal aktiv: Umschalten gibt den SPI-Bus frei und baut ihn auf den Pins des
// anderen Kanals neu auf -> nie zwei Pinsaetze gleichzeitig getrieben.
typedef struct { int sclk, mosi, miso, cs, irq; } ch_pins_t;
static const ch_pins_t s_pins[CAN_CH_COUNT] = {
    { .sclk = 51, .mosi = 52, .miso = 50, .cs = 49, .irq = 34 },  // CAN_0 (INT0: 07.12.2026 auf HW verifiziert)
    { .sclk = 28, .mosi = 29, .miso = 30, .cs = 31, .irq =  5 },  // CAN_1 (08.12.2026 verdrahtet, linke Board-Leiste)
};
#define SPI_HOST_ID   SPI2_HOST
#define SPI_CLK_HZ    (10 * 1000 * 1000)   // 10 MHz (HAT erlaubt bis 20)
#define RX_QUEUE_LEN  256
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

// Bus-Profile: Timing-Register @ SYSCLK 40 MHz kommen aus can_cfg (aus Bitrate/Abtastpunkt berechnet,
// Felder = Wert-1: BRP|TSEG1|TSEG2|SJW). Beispiel 500k/75 % -> 80 tq, NBTCFG 0x003A1313.
static volatile can_profile_t s_profile     = CAN_PROFILE_1;        // aktiv (Start: TRACER.CFG)
static volatile int           s_req_profile = -1;                   // Wunsch (-1 = keiner)

static const char *TAG = "mcp2518fd";

QueueHandle_t     g_can_rx_q   = NULL;
volatile uint32_t g_can_drops  = 0;   // Queue zum UI voll
volatile uint32_t g_can_hw_ovf = 0;   // Chip-FIFO uebergelaufen (Ereignisse, >=1 Frame verloren)
static bool     s_mark_hw = false;    // nur rx_task: Ueberlauf noch keinem Frame mitgegeben
static uint16_t s_lost_q  = 0;        // nur rx_task: seit letztem erfolgreichen Senden verworfene Frames

static spi_device_handle_t s_spi;
static SemaphoreHandle_t   s_spi_mtx;
static SemaphoreHandle_t   s_int_sem;
static uint32_t            s_fifocon1;      // gecachter FIFO1-Config-Wert
// 10.12.2026: 64 Bit (32 Bit liefen bei 917 Frames/s nach ~54 Tagen, bei voller FD-Last nach wenigen
// Tagen ueber). P4 = 32-Bit-Kern -> 64-Bit-Zugriff nicht atomar: Schreiben UND Lesen aus anderen Tasks
// nur unter s_cnt_mux (sonst kann ein Leser beim Uebertrag eine halb alte Zahl sehen).
static volatile uint64_t   s_rx_count = 0;
static portMUX_TYPE        s_cnt_mux  = portMUX_INITIALIZER_UNLOCKED;
static volatile uint32_t   s_isr_hits = 0;  // Diagnose: kommt INT ueberhaupt an?
// 15.12.2026 (Bus-Flut): Lese-Schleife in Scheiben, Diagnose der Auslastung
#define RX_SLICE_US 5000                    // max. am Stueck in der Lese-Schleife, danach Anforderungen pruefen und sofort weiter
static bool                s_rx_more    = false;  // nur rx_task: Schleife wegen RX_SLICE_US verlassen, FIFO nicht leer
static volatile uint32_t   s_rx_busy_us = 0;      // laufende Summe Lesezeit (nur rx_task schreibt; diag bildet Differenz, Ueberlauf egal)
static volatile uint32_t   s_rx_skipped = 0;      // laufende Summe: Frames, die wegen voller Queue nur freigegeben wurden
static bool rx_read_fifo(int64_t budget_us);      // Lese-Schleife (unten bei rx_task)

// 15.12.2026 (Flut-Test, 4 Chip-FIFO-Ueberlaeufe direkt nach dem Ausschalten): Logzeilen aus dem Umschaltpfad
// nicht in mcp_rx ausgeben. Die Konsolen-UART blockiert den ausgebenden Task, sobald ihr Hardware-Puffer voll
// ist (~10 ms fuer zwei Zeilen), waehrend eine Flut den Chip-FIFO (26) in 5-7 ms fuellt.
// 1. Fassung (Ausgabe aufgeschoben bis FIFO leer) reichte nicht (3. Flut-Test, wieder 4 Ueberlaeufe, alle am
// ersten Frame einer DLC-8-Flut): direkt nach dem Ausschalten ist der FIFO kurz leer, weil die ECU erst ~4,7 ms
// spaeter mit der Flut beginnt -> genau dann wurde ausgegeben, mcp_rx stand ~10 ms, 26 Frames gelesen, Rest weg.
// Jetzt: Text hier nur formatieren und ohne Warten in eine Queue legen; ausgegeben wird im Task mcp_log
// (niedrige Prioritaet, Kern 0). Queue voll -> Zeile verworfen und gezaehlt (nur Diagnose, kein CAN-Verlust).
#define DLOG_N       8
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
static uint8_t s_mode_ev    = CT_MODE_EV_NONE;
static bool    s_mode_multi = false;
static void mode_event_ev(uint8_t ev)
{
    if (s_mode_ev != CT_MODE_EV_NONE) s_mode_multi = true;   // vorige Umschaltung hing noch an keinem Frame
    s_mode_ev = ev;
}
static void mode_event(bool now_active)
{
    mode_event_ev(now_active ? CT_MODE_EV_ON : CT_MODE_EV_OFF);
}

// 15.12.2026: Jeder Moduswechsel geht ueber den Config-Mode, und der setzt den Chip-FIFO zurueck. Frames, die
// dann noch ungelesen darin lagen, waren schon bestaetigt (ACK) und gingen bisher OHNE Vermerk verloren
// (rx_task schaltete gleich nach dem Aufwachen, vor dem Lesen). Deshalb vorher leerlesen. Gelingt das nicht
// (Dauerflut schneller als das Lesen), wird der Rest als Chip-FIFO-Verlust am naechsten Frame vermerkt.
#define RX_SWITCH_DRAIN_US 3000
static uint32_t s_last_drain_us  = 0;     // nur rx_task: Messwerte der letzten Umschaltung (Flut-Test-Zeile)
static bool     s_last_drain_ok  = true;
static uint32_t s_last_switch_us = 0;
static void rx_drain_before_switch(void)
{
    int64_t t0 = esp_timer_get_time();
    s_last_drain_ok = rx_read_fifo(RX_SWITCH_DRAIN_US);
    s_last_drain_us = (uint32_t)(esp_timer_get_time() - t0);
    if (s_last_drain_ok) return;
    g_can_hw_ovf++;
    s_mark_hw = true;
    dlog(ESP_LOG_WARN, "Umschalten: Chip-FIFO nicht leer (Dauerflut) -> Rest verworfen, als FIFO-Verlust vermerkt");
}
static volatile uint32_t   s_diag_trec = 0; // letzter C1TREC-Wert aus diag_task (fuer WLAN-Diagnose)

// Kanal (nur rx_task schaltet um)
static volatile int        s_ch     = 0;      // aktiver Kanal
static volatile int        s_req_ch = -1;     // Wunsch (-1 = keiner)
static volatile bool       s_ch_ok  = false;  // Init-/SPI-Pruefung des aktiven Kanals bestanden

// Aktiv-Modus (nur rx_task schaltet um / sendet)
static volatile bool       s_active     = false;  // Chip tatsaechlich im Normal-Mode
static volatile int        s_req_active = -1;     // Wunsch (-1 = keiner, 0 = aus, 1 = an)
static volatile uint32_t   s_nm_ok = 0, s_nm_fail = 0;
static bool                s_tx_pending = false;
static int64_t             s_next_nm_us = 0;
#if CT_FLOOD_TEST
static volatile bool       s_ft_armed   = false;  // Bediener hat "Aktiv" eingeschaltet -> Zyklus laeuft
static volatile bool       s_ft_start   = false;  // Bediener hat (neu) eingeschaltet -> rx_task beginnt von vorn
static int64_t             s_ft_next_us = 0;      // nur rx_task (64 Bit, nicht atomar): naechster Wechsel, 0 = Start
static uint32_t            s_ft_cycles  = 0;      // nur rx_task: Anzahl "Aktiv aus"
#endif

// SPI OHNE DMA: Transfers <= 64 Byte laufen direkt ueber die SPI-Hardware-Register.
// Mit DMA verlangt der P4 64-Byte-Cache-Line-Ausrichtung von Adresse UND Laenge -> der
// Treiber legte bei jedem 6-Byte-Registerzugriff einen internen DMA-Hilfspuffer an
// (~3600 malloc/free pro Sekunde) und stuerzte ab, sobald WLAN den internen RAM belegt hatte.
#define SPI_MAX_XFER   64                     // SOC_SPI_MAXIMUM_BUFFER_SIZE ohne DMA
#define SPI_MAX_DATA   60                     // Nutzdaten je Transfer (2 Byte Befehl, Vielfaches von 4 fuer RAM)
WORD_ALIGNED_ATTR static uint8_t s_tx[SPI_MAX_XFER];   // gemeinsam, durch s_spi_mtx serialisiert
WORD_ALIGNED_ATTR static uint8_t s_rx[SPI_MAX_XFER];

// ---------- SPI-Primitive ----------
static void reg_write32(uint16_t addr, uint32_t val)
{
    uint16_t cmd = CMD_WRITE | (addr & 0x0FFF);
    xSemaphoreTake(s_spi_mtx, portMAX_DELAY);
    s_tx[0] = cmd >> 8;  s_tx[1] = cmd & 0xFF;
    s_tx[2] = val;       s_tx[3] = val >> 8;
    s_tx[4] = val >> 16; s_tx[5] = val >> 24;
    spi_transaction_t t = { .length = 6 * 8, .tx_buffer = s_tx };
    spi_device_polling_transmit(s_spi, &t);
    xSemaphoreGive(s_spi_mtx);
}

static uint32_t reg_read32(uint16_t addr)
{
    uint16_t cmd = CMD_READ | (addr & 0x0FFF);
    xSemaphoreTake(s_spi_mtx, portMAX_DELAY);
    s_tx[0] = cmd >> 8; s_tx[1] = cmd & 0xFF;
    spi_transaction_t t = { .length = 6 * 8, .tx_buffer = s_tx, .rx_buffer = s_rx };
    spi_device_polling_transmit(s_spi, &t);
    uint32_t v = s_rx[2] | (s_rx[3] << 8) | (s_rx[4] << 16) | ((uint32_t)s_rx[5] << 24);
    xSemaphoreGive(s_spi_mtx);
    return v;
}

// Liest len Byte ab addr; laengere Bloecke (z.B. 72-Byte-RX-Objekt) in Stuecken zu 60 Byte
// (je eigener READ-Befehl mit fortgezaehlter Adresse; RAM-Zugriffe bleiben 4-Byte-ausgerichtet).
static void reg_read_buf(uint16_t addr, uint8_t *dst, size_t len)
{
    xSemaphoreTake(s_spi_mtx, portMAX_DELAY);
    while (len > 0) {
        size_t   n   = len > SPI_MAX_DATA ? SPI_MAX_DATA : len;
        uint16_t cmd = CMD_READ | (addr & 0x0FFF);
        s_tx[0] = cmd >> 8; s_tx[1] = cmd & 0xFF;
        spi_transaction_t t = { .length = (2 + n) * 8, .tx_buffer = s_tx, .rx_buffer = s_rx };
        spi_device_polling_transmit(s_spi, &t);
        memcpy(dst, s_rx + 2, n);
        dst += n; addr += n; len -= n;
    }
    xSemaphoreGive(s_spi_mtx);
}

static void reg_write_buf(uint16_t addr, const uint8_t *src, size_t len)
{
    configASSERT(len <= SPI_MAX_DATA);       // nur kleine Objekte (TXQ = 16 Byte)
    uint16_t cmd = CMD_WRITE | (addr & 0x0FFF);
    xSemaphoreTake(s_spi_mtx, portMAX_DELAY);
    s_tx[0] = cmd >> 8; s_tx[1] = cmd & 0xFF;
    memcpy(s_tx + 2, src, len);
    spi_transaction_t t = { .length = (2 + len) * 8, .tx_buffer = s_tx };
    spi_device_polling_transmit(s_spi, &t);
    xSemaphoreGive(s_spi_mtx);
}

static void mcp_reset(void)
{
    xSemaphoreTake(s_spi_mtx, portMAX_DELAY);
    s_tx[0] = CMD_RESET >> 8; s_tx[1] = CMD_RESET & 0xFF;
    spi_transaction_t t = { .length = 16, .tx_buffer = s_tx };
    spi_device_polling_transmit(s_spi, &t);
    xSemaphoreGive(s_spi_mtx);
}

// ---------- Hardware-Zeitbasis (10.12.2026; Zustand nur rx_task bzw. vor dessen Start) ----------
// TBC zaehlt 1 us (TBCPRE=39 bei SYSCLK 40 MHz), 32 Bit -> Ueberlauf alle 71,6 min; tb_extend macht
// daraus 64 Bit (Bedingung: zwei verarbeitete Rohwerte liegen < 35 min auseinander - ts_sync liest alle
// 100 ms). Zuordnung esp_timer = TBC64 + ts_off_at(TBC64); der Offset wird bei jedem Abgleich nur sanft
// nachgefuehrt (max. 20 us je 100 ms = 200 ppm Quarzunterschied, verteilt ueber 50 ms statt Sprung),
// damit Abstaende zwischen Frames hardwaregenau bleiben.
#if CT_HW_TS
#define TS_SYNC_US      100000   // Abgleich TBC <-> esp_timer
#define TS_SLEW_MAX_US  20       // max. Offset-Korrektur je Abgleich
#define TS_RESYNC_US    20000    // Abweichung darueber -> harter Neuabgleich (z.B. TBC neu gestartet)
static uint32_t s_tb_ref32;      // zuletzt verarbeiteter TBC-Rohwert ...
static int64_t  s_tb_ref64;      // ... auf 64 Bit erweitert
static int64_t  s_ts_off;        // esp_timer-Zeit = TBC64 + s_ts_off
static int64_t  s_ts_last_sync;
static int64_t  s_ts_last;       // zuletzt vergebener Zeitstempel (Monotonie)
static bool     s_ts_valid, s_ts_need_hard;
static volatile int32_t  s_ts_err_us;              // letzte Offset-Abweichung (Diagnose)
static volatile uint32_t s_ts_resync, s_ts_fallback, s_ts_back, s_ts_torn;
// 11.12.2026: Korrektur nicht als Sprung, sondern ueber TS_SPREAD_US verteilt (Messung CAN_0006: 11 Frame-
// Abstaende bis 6 us kuerzer als physikalisch moeglich = Korrektursprung zwischen zwei Frames). Damit ist
// die Zuordnung stetig; Steigung 1 +- 20/50000 > 0 -> bleibt streng monoton.
#define TS_SPREAD_US    50000    // < TS_SYNC_US: alte Korrektur ist vor der naechsten abgeschlossen
static int64_t  s_ts_slew;       // laufende Korrektur ...
static int64_t  s_ts_slew_tb;    // ... beginnt bei diesem TBC64-Stand

static int64_t ts_off_at(int64_t tb64)
{
    int64_t dt = tb64 - s_ts_slew_tb;
    if (dt <= 0) return s_ts_off;
    if (dt >= TS_SPREAD_US) return s_ts_off + s_ts_slew;
    return s_ts_off + s_ts_slew * dt / TS_SPREAD_US;
}

static int64_t tb_extend(uint32_t raw)
{
    int64_t v = s_tb_ref64 + (int32_t)(raw - s_tb_ref32);   // vorzeichenrichtig, auch ueber den Ueberlauf
    s_tb_ref32 = raw;
    s_tb_ref64 = v;
    return v;
}

// TBC lesen, eingerahmt von zwei esp_timer-Werten; Mitte = Zeitpunkt des TBC-Werts (+- wenige us).
// hard = Zuordnung neu setzen (nach Init/Kanalwechsel; oder automatisch bei grosser Abweichung).
// 11.12.2026: TBC wird ueber SPI byteweise gelesen, waehrend er weiterzaehlt -> ein Uebertrag zwischen
// zwei Bytes liefert einen zerrissenen Wert (gemessen: 1 Ausreisser -255 us = Uebertrag Byte 0 -> 1;
// bei Byte 1 -> 2 waeren es 65 ms und damit ein falscher harter Neuabgleich). Deshalb direkt zweimal
// lesen: beide Werte muessen vorwaerts und hoechstens um die gemessene Lesedauer auseinanderliegen,
// sonst ist einer zerrissen -> Messung verwerfen (zaehlt s_ts_torn), nochmal.
// (Frame-Zeitstempel betrifft das nicht: die schreibt der Chip selbst ins RAM.)
static void ts_sync(bool hard)
{
    for (int tries = 0; tries < 5; tries++) {
        int64_t  a    = esp_timer_get_time();
        uint32_t raw  = reg_read32(REG_C1TBC);
        int64_t  m    = esp_timer_get_time();
        uint32_t raw2 = reg_read32(REG_C1TBC);
        int64_t  b    = esp_timer_get_time();
        s_ts_last_sync = b;
        if (b - a > 300) continue;                    // unterbrochen -> Messung unbrauchbar, nochmal
        if ((uint32_t)(raw2 - raw) > (uint32_t)(b - a) + 2) { s_ts_torn++; continue; }   // zerrissen
        int64_t mid = a + (m - a) / 2;                // Zeitpunkt des ersten Werts
        if (!hard && !s_ts_need_hard && s_ts_valid) {
            int64_t tb  = tb_extend(raw);
            int64_t off = ts_off_at(tb);              // aktuell gueltige Zuordnung an dieser Stelle
            int64_t err = (mid - tb) - off;
            s_ts_err_us = err > INT32_MAX ? INT32_MAX : err < -INT32_MAX ? -INT32_MAX : (int32_t)err;
            if (err <= TS_RESYNC_US && err >= -TS_RESYNC_US) {
                int64_t step = err / 16;              // gefiltert: Messrauschen mittelt sich heraus
                if (step >  TS_SLEW_MAX_US) step =  TS_SLEW_MAX_US;
                if (step < -TS_SLEW_MAX_US) step = -TS_SLEW_MAX_US;
                s_ts_off = off; s_ts_slew = step; s_ts_slew_tb = tb;   // stetig ab hier, Korrektur verteilt
                return;
            }
            ESP_LOGW(TAG, "Zeitbasis: Abweichung %" PRId64 " us -> Neuabgleich", err);
        }
        s_tb_ref32 = raw; s_tb_ref64 = 0; s_ts_off = mid; s_ts_slew = 0; s_ts_slew_tb = 0;
        s_ts_valid = true; s_ts_need_hard = false; s_ts_err_us = 0;
        s_ts_resync++;
        return;
    }
}

// Zeitstempel eines Frames aus dem TBC-Rohwert. Unplausibel (spaeter als jetzt oder > 2 s alt) ->
// Lesezeit verwenden, zaehlen, harten Neuabgleich anfordern. Nie rueckwaerts (zaehlt s_ts_back).
static int64_t ts_frame(uint32_t raw)
{
    int64_t now = esp_timer_get_time();
    int64_t ts  = now;
    if (s_ts_valid) { int64_t tb = tb_extend(raw); ts = tb + ts_off_at(tb); }
    if (s_ts_valid && (ts > now + 1000 || ts < now - 2000000)) {
        s_ts_fallback++;
        s_ts_need_hard = true;
        ts = now;
    }
    if (ts < s_ts_last) { s_ts_back++; ts = s_ts_last; }
    s_ts_last = ts;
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
static bool mcp_set_mode(uint32_t mode)
{
    uint32_t con = reg_read32(REG_C1CON);
    con &= ~(7u << 24);
    con |=  (mode << 24);
    reg_write32(REG_C1CON, con);
    for (int i = 0; i < 100; i++) {
        if (((reg_read32(REG_C1CON) >> 21) & 7) == mode) return true;
        vTaskDelay(pdMS_TO_TICKS(1));
    }
    return false;
}

// Bit-Timing eines Profils schreiben (nur im Configuration-Mode zulaessig), Readback pruefen
static bool mcp_apply_timing(can_profile_t p)
{
    const can_cfg_profile_t *c = can_cfg_profile(p);
    reg_write32(REG_C1NBTCFG, c->nbtcfg);
    reg_write32(REG_C1DBTCFG, c->dbtcfg);
    // ISO- oder Non-ISO-CAN-FD (C1CON.ISOCRCEN, nur im Configuration-Mode schreibbar)
    uint32_t con = reg_read32(REG_C1CON);
    if (c->iso_fd) con |= (1u << 5); else con &= ~(1u << 5);
    reg_write32(REG_C1CON, con);
    uint32_t rb = reg_read32(REG_C1NBTCFG), rbd = reg_read32(REG_C1DBTCFG);
    ESP_LOGI(TAG, "Profil %s: NBTCFG readback=0x%08" PRIx32 " (soll 0x%08" PRIx32 "), DBTCFG 0x%08" PRIx32,
             c->name, rb, c->nbtcfg, rbd);
    return rb == c->nbtcfg && rbd == c->dbtcfg;
}

// Profilwechsel im laufenden Betrieb (aus rx_task): Config -> Timing -> Listen Only
// (nur im Listen-Only erlaubt; Aktiv-Modus blockiert den Wechsel, siehe can_tracer_set_profile)
static void mcp_switch_profile(can_profile_t p)
{
    rx_drain_before_switch();
    bool ok = mcp_set_mode(MODE_CONFIG);
    ok = mcp_apply_timing(p) && ok;
    ok = mcp_set_mode(MODE_LISTEN_ONLY) && ok;
    s_profile = p;
#if CT_HW_TS
    ts_sync(false);   // Moduswechsel: falls der TBC neu gestartet ist, greift der Neuabgleich automatisch
#endif
    if (ok) ESP_LOGI(TAG, "Profil aktiv: %s (Listen Only)", can_cfg_profile(p)->name);
    else    ESP_LOGE(TAG, "Profilwechsel auf %s FEHLERHAFT (Modus/Readback)", can_cfg_profile(p)->name);
}

// Aktiv-Modus an/aus (aus rx_task). Immer ueber Config-Mode (setzt TXQ/FIFOs zurueck).
static void mcp_switch_active(bool on)
{
    const can_cfg_profile_t *c = can_cfg_profile(s_profile);
    if (on && !c->act_ok) {
        dlog(ESP_LOG_WARN, "Aktiv-Modus im Profil %s nicht konfiguriert ([active]) - ignoriert", c->name);
        return;
    }
    // 15.12.2026: erst leerlesen (Config-Mode setzt den FIFO zurueck), Logzeilen aufgeschoben (dlog),
    // Umschaltung als "# MODE:"-Zeile am naechsten Frame (mode_event)
    rx_drain_before_switch();
    int64_t sw_t0 = esp_timer_get_time();                    // Dauer bis Zielmodus (Flut-Test-Zeile)
    // 15.12.2026 (2. Flut-Test: beim Ausschalten fehlte meist 1 Frame ohne Vermerk): Der Config-Mode wird erst
    // nach dem laufenden Frame wirksam. Diesen Frame bestaetigt der Chip noch (ACK), legt ihn ab und loescht ihn
    // beim Eintritt in den Config-Mode mit dem FIFO-Reset; die ECU wiederholt ihn nicht. Deshalb aus dem
    // Normal-Mode DIREKT nach Listen Only: laut MCP25XXFD Family Reference Manual (DS20005678E, Abschnitt 2.1,
    // Bild 2-1) sind nur Wechsel innerhalb der Normal- bzw. innerhalb der Debug-Modes verboten; Listen Only ist
    // ein Debug-Mode. Der Wechsel wird bei Bus Idle wirksam, FIFO und Empfang laufen weiter.
    // Gelingt er nicht (OPMOD bleibt), wie bisher ueber den Config-Mode.
    if (!on && s_active) {
        s_tx_pending = false;                                // im Listen Only wird TXREQ ignoriert
        if (mcp_set_mode(MODE_LISTEN_ONLY)) {
            s_last_switch_us = (uint32_t)(esp_timer_get_time() - sw_t0);
            s_active = false;
#if CT_HW_TS
            ts_sync(false);   // wie bei den anderen Moduswechseln
#endif
            mode_event_ev(CT_MODE_EV_OFF_DIRECT);
            dlog(ESP_LOG_INFO, "Aktiv-Modus aus -> Listen Only (direkt, FIFO erhalten)");
            return;
        }
        dlog(ESP_LOG_WARN, "direkter Wechsel nach Listen Only fehlgeschlagen (OPMOD=%" PRIu32 ") -> ueber Config",
             (reg_read32(REG_C1CON) >> 21) & 7);
    }
    bool ok = mcp_set_mode(MODE_CONFIG);
    s_tx_pending = false;
    if (on && ok && mcp_set_mode(c->fd ? MODE_NORMAL_FD : MODE_NORMAL_CAN20)) {
        s_last_switch_us = (uint32_t)(esp_timer_get_time() - sw_t0);
#if CT_HW_TS
        ts_sync(false);   // Moduswechsel (siehe mcp_switch_profile)
#endif
        s_active     = true;
        s_next_nm_us = esp_timer_get_time();                 // erste Keep-Alive-Botschaft sofort
        mode_event(true);
        dlog(ESP_LOG_WARN, "AKTIV: Normal-Mode (ACK) + Keep-Alive alle %" PRIu32 " ms", c->act_cycle_ms);
        return;
    }
    // aus, oder Einschalten fehlgeschlagen -> sicher zurueck in Listen Only
    s_active = false;
    bool lom = mcp_set_mode(MODE_LISTEN_ONLY);
    s_last_switch_us = (uint32_t)(esp_timer_get_time() - sw_t0);
#if CT_HW_TS
    ts_sync(false);
#endif
    mode_event(false);
    if (lom) {
        if (on) dlog(ESP_LOG_ERROR, "Aktiv-Modus konnte nicht gesetzt werden -> Listen Only");
        else    dlog(ESP_LOG_INFO, "Aktiv-Modus aus -> Listen Only");
    } else {
        dlog(ESP_LOG_ERROR, "Rueckkehr in Listen Only FEHLGESCHLAGEN (OPMOD=%" PRIu32 ")",
             (reg_read32(REG_C1CON) >> 21) & 7);
    }
}

// Keep-Alive senden (aus rx_task, alle act_cycle_ms des aktiven Profils).
// Ergebnis der vorigen Botschaft wird vorher ausgewertet (ok / nach 3 Versuchen abgebrochen).
static void mcp_nm_tick(void)
{
    uint32_t con = reg_read32(REG_C1TXQCON);
    uint32_t sta = reg_read32(REG_C1TXQSTA);

    if (s_tx_pending) {
        if (con & TXQ_TXREQ) return;                         // laeuft noch -> nicht stapeln
        if (sta & (TXQSTA_TXABT | TXQSTA_TXATIF)) s_nm_fail++; else s_nm_ok++;
        s_tx_pending = false;
        reg_write32(REG_C1TXQSTA, 0);   // Ereignis-Bits loeschen (TXATIF/TXERR/TXLARB; Rest read-only)
    }
    if (!(sta & TXQSTA_TXQNIF)) {                            // abgebrochenes Objekt haengt -> TXQ leeren
        reg_write32(REG_C1TXQCON, con | TXQ_FRESET);
        for (int i = 0; i < 10 && (reg_read32(REG_C1TXQCON) & TXQ_FRESET); i++) vTaskDelay(1);
    }

    // Objekt: T0 = SID (Bit 0..10) | EID (Bit 11..28), T1 = DLC (Bit 0..3) | IDE (Bit 4), Classic-Frame (FDF=0).
    // ID, Laenge und Nutzdaten aus [active] der Konfiguration.
    const can_cfg_profile_t *c = can_cfg_profile(s_profile);
    uint32_t t0 = c->act_ext ? (((c->act_id >> 18) & 0x7FFu) | ((c->act_id & 0x3FFFFu) << 11)) : (c->act_id & 0x7FFu);
    uint32_t t1 = (c->act_len & 0x0Fu) | (c->act_ext ? (1u << 4) : 0u);
    uint8_t obj[16] = {
        t0 & 0xFF, (t0 >> 8) & 0xFF, (t0 >> 16) & 0xFF, (t0 >> 24) & 0xFF,
        t1 & 0xFF, 0, 0, 0,
    };
    memcpy(obj + 8, c->act_data, c->act_len);
    uint16_t ua = reg_read32(REG_C1TXQUA) & 0xFFFF;
    reg_write_buf(RAM_START + ua, obj, sizeof(obj));
    reg_write32(REG_C1TXQCON, TXQCON_CFG | TXQ_UINC | TXQ_TXREQ);
    s_tx_pending = true;
}

// ---------- Init-Sequenz (prueft dabei die SPI-Verdrahtung des aktiven Kanals) ----------
// Rueckgabe true = alle Pruefungen bestanden und Chip im Listen-Only.
static bool mcp_init(void)
{
    mcp_reset();
    vTaskDelay(pdMS_TO_TICKS(5));

    // Pruefung 1: nach dem Reset meldet der Chip den Configuration-Mode (OPMOD=4).
    // MISO/SCLK/CS tot oder offen -> 0x00000000 bzw. 0xFFFFFFFF -> OPMOD 0 bzw. 7.
    uint32_t con0  = reg_read32(REG_C1CON);
    bool     ok_rs = ((con0 >> 21) & 7) == MODE_CONFIG;

    // Oszillator: 40 MHz direkt (kein PLL, SCLKDIV=0 -> SYSCLK=40 MHz)
    reg_write32(REG_OSC, 0x00000000);
    bool ok_osc = false;
    for (int i = 0; i < 100; i++) {
        if (reg_read32(REG_OSC) & (1u << 10)) { ok_osc = true; break; }   // OSCRDY
        vTaskDelay(pdMS_TO_TICKS(1));
    }

    // Pruefung 2: RAM schreiben + zuruecklesen, zwei komplementaere Muster (jedes Bit einmal 0
    // und einmal 1 -> erkennt haengende/vertauschte MOSI-/MISO-Leitungen). Letztes RAM-Wort
    // 0xBFC ist unbenutzt (TXQ 16 + FIFO1 1992 bzw. ohne Zeitstempel 2016 Byte ab 0x400).
    bool ok_ram = true;
    static const uint32_t pat[2] = { 0x5AA5C33Cu, 0xA55A3CC3u };
    for (int i = 0; i < 2; i++) {
        reg_write32(RAM_START + 2044, pat[i]);
        if (reg_read32(RAM_START + 2044) != pat[i]) ok_ram = false;
    }

    // Bit-Timing des Profils (Pruefung 3: Readback)
    reg_write32(REG_C1TDC, 0x00020000);      // TDCMOD=Auto (fuer RX egal)
    bool ok_tim = mcp_apply_timing(s_profile);

    // RX-FIFO1: receive, RX_FIFO_DEPTH Nachrichten, 64-Byte-Payload, IRQ bei "nicht leer" + Overflow
    s_fifocon1 = (7u << 29)                          // PLSIZE = 64 Byte
               | ((uint32_t)(RX_FIFO_DEPTH - 1) << 24) // FSIZE
               | (CT_HW_TS ? (1u << 5) : 0)          // RXTSEN: Zeitstempel im Empfangsobjekt
               | (1u << 3)                           // RXOVIE
               | (1u << 0);                          // TFNRFNIE
    reg_write32(REG_C1FIFOCON1, s_fifocon1);
#if CT_HW_TS
    // Zeitbasis: TBCEN, Vorteiler 40 (TBCPRE = 39) -> 1 us; TSEOF = 0 / TSRES = 0 -> Stempel am Frame-Anfang
    reg_write32(REG_C1TSCON, (1u << 16) | 39u);
    bool ok_ts = reg_read32(REG_C1TSCON) == ((1u << 16) | 39u);
#if CT_VERLUST_TEST
    // Testfirmware: TBC kurz vor den 32-Bit-Ueberlauf setzen (0x12000000 us = 5,0 min vor 2^32), damit der
    // Ueberlauf (sonst erst nach 71,6 min) in jedem Testlauf vorkommt -> tb_extend wird mitgeprueft.
    reg_write32(REG_C1TBC, 0xEE000000u);
#endif
#else
    bool ok_ts = true;
#endif

    // Filter 0: alles akzeptieren -> FIFO1
    reg_write32(REG_C1FLTOBJ0, 0x00000000);
    reg_write32(REG_C1MASK0,   0x00000000);   // Maske 0 = don't care -> alle Frames
    reg_write32(REG_C1FLTCON0, 0x00000081);   // FLTEN0=1, F0BP=1 (Ziel FIFO1)

    // TXQ fuer den Aktiv-Modus (im Listen-Only wird nie ein TXREQ gesetzt)
    reg_write32(REG_C1TXQCON, TXQCON_CFG);

    // C1CON: TEF aus, TXQ ein, Sendeversuche begrenzt -- noch im Config-Mode
    // (ISOCRCEN = ISO/Non-ISO CAN FD setzt mcp_apply_timing je Profil)
    uint32_t con = reg_read32(REG_C1CON);
    con &= ~(1u << 19);   // STEF = 0
    con |=  (1u << 20);   // TXQEN = 1 (16 Byte RAM vor FIFO1)
    con |=  (1u << 16);   // RTXAT = 1 -> TXAT der TXQ gilt (3 Versuche)
    reg_write32(REG_C1CON, con);

    bool ok_lom = mcp_set_mode(MODE_LISTEN_ONLY);
    ESP_LOGI(TAG, "OPMOD=%" PRIu32 " (3=ListenOnly erwartet)", (reg_read32(REG_C1CON) >> 21) & 7);

    // Interrupts ERST JETZT freigeben: RXIE (Bit 17) + RXOVIE (Bit 27).
    // Frueher stand hier (1<<19) = MODIE: der eigene Moduswechsel setzte MODIF, das nie
    // geloescht wurde -> INT dauerhaft aktiv -> ISR feuerte nie, RX lief nur im 50-ms-Poll.
    // Das Schreiben der unteren 16 Bit mit 0 loescht zugleich MODIF & Co. (HS/C-Flags).
    reg_write32(REG_C1INT, (1u << 17) | (1u << 27));
#if CT_HW_TS
    ts_sync(true);    // Zeitbasis neu zuordnen (Chip-Reset startet den TBC neu)
#endif

    bool ok = ok_rs && ok_osc && ok_ram && ok_tim && ok_lom && ok_ts;
    if (ok) ESP_LOGI(TAG, "CAN_%d: SPI-Pruefung OK (C1CON nach Reset 0x%08" PRIx32 ", OSC, RAM, Timing, Listen Only, "
                     "Zeitstempel %s)", s_ch, con0, CT_HW_TS ? "HW" : "SW");
    else    ESP_LOGE(TAG, "CAN_%d: SPI-Pruefung FEHLER: Reset-Mode %s (C1CON 0x%08" PRIx32 "), OSC %s, RAM %s, "
                     "Timing %s, Listen Only %s, TSCON %s -> Verdrahtung/VIO-Jumper pruefen", s_ch,
                     ok_rs ? "ok" : "FEHLER", con0, ok_osc ? "ok" : "FEHLER", ok_ram ? "ok" : "FEHLER",
                     ok_tim ? "ok" : "FEHLER", ok_lom ? "ok" : "FEHLER", ok_ts ? "ok" : "FEHLER");
    return ok;
}

// ---------- SPI-Bus + INT auf die Pins eines Kanals legen / wieder freigeben ----------
static void IRAM_ATTR int_isr(void *arg);

static void bus_attach(int ch)
{
    const ch_pins_t *p = &s_pins[ch];
    spi_bus_config_t bus = {
        .sclk_io_num = p->sclk, .mosi_io_num = p->mosi, .miso_io_num = p->miso,
        .quadwp_io_num = -1, .quadhd_io_num = -1, .max_transfer_sz = SPI_MAX_XFER,
    };
    // ohne DMA: keine Laufzeit-Allokation im SPI-Treiber (siehe s_tx/s_rx)
    ESP_ERROR_CHECK(spi_bus_initialize(SPI_HOST_ID, &bus, SPI_DMA_DISABLED));
    spi_device_interface_config_t dev = {
        .clock_speed_hz = SPI_CLK_HZ, .mode = 0, .spics_io_num = p->cs, .queue_size = 4,
    };
    ESP_ERROR_CHECK(spi_bus_add_device(SPI_HOST_ID, &dev, &s_spi));

    gpio_config_t io = {
        .pin_bit_mask = 1ULL << p->irq, .mode = GPIO_MODE_INPUT,
        .pull_up_en = GPIO_PULLUP_ENABLE, .intr_type = GPIO_INTR_NEGEDGE,  // INT aktiv-LOW
    };
    gpio_config(&io);
    gpio_isr_handler_add(p->irq, int_isr, NULL);
}

static void bus_detach(int ch)
{
    const ch_pins_t *p = &s_pins[ch];
    gpio_isr_handler_remove(p->irq);
    ESP_ERROR_CHECK(spi_bus_remove_device(s_spi));
    s_spi = NULL;
    ESP_ERROR_CHECK(spi_bus_free(SPI_HOST_ID));
    // Pins ausdruecklich freigeben: GPIO-Funktion, Ausgang aus, Pull-up an (CS bleibt high = abgewaehlt)
    gpio_reset_pin(p->sclk); gpio_reset_pin(p->mosi); gpio_reset_pin(p->miso);
    gpio_reset_pin(p->cs);   gpio_reset_pin(p->irq);
}

// Kanalwechsel im laufenden Betrieb (aus rx_task; im Aktiv-Modus gesperrt)
static void mcp_switch_channel(int ch)
{
    if (ch == s_ch) return;
    rx_read_fifo(RX_SWITCH_DRAIN_US);                  // 15.12.2026: Rest des alten Kanals noch abholen (kein Vermerk:
                                                       // ein Rest gehoert zum alten Bus, nicht vor den ersten neuen Frame)
    mcp_reset();                                     // alter Chip -> Config-Mode, INT aus, kein Busverkehr
    xSemaphoreTake(s_spi_mtx, portMAX_DELAY);          // diag_task darf waehrenddessen nicht zugreifen
    bus_detach(s_ch);
    s_ch    = ch;
    s_ch_ok = false;
    bus_attach(ch);
    xSemaphoreGive(s_spi_mtx);
    xSemaphoreTake(s_int_sem, 0);                      // evtl. veraltete INT-Meldung verwerfen
    s_ch_ok = mcp_init();
    ESP_LOGW(TAG, "Kanal aktiv: CAN_%d (SCLK=%d MOSI=%d MISO=%d CS=%d INT=%d), Profil %s, %s",
             ch, s_pins[ch].sclk, s_pins[ch].mosi, s_pins[ch].miso, s_pins[ch].cs, s_pins[ch].irq,
             can_cfg_profile(s_profile)->name, s_ch_ok ? "Listen Only" : "INIT FEHLERHAFT");
}

// ---------- INT-Handler + RX-Task ----------
static void IRAM_ATTR int_isr(void *arg)
{
    BaseType_t hp = pdFALSE;
    s_isr_hits++;
    xSemaphoreGiveFromISR(s_int_sem, &hp);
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

static void ft_phase_begin(int64_t now)
{
    s_ft_ph_t0 = now;
    s_ft_ph_rx0 = s_rx_count;                   // rx_task ist einziger Schreiber -> Lesen hier ohne Sperre ok
    s_ft_ph_sk0 = s_rx_skipped;
    s_ft_busy_max = 0;
    s_ft_win_t0 = now; s_ft_win_b0 = s_rx_busy_us;
}

// rx_busy in 100-ms-Fenstern, Maximum je Phase
static void ft_busy_tick(void)
{
    int64_t now = esp_timer_get_time();
    int64_t dt  = now - s_ft_win_t0;
    if (dt < 100000) return;
    uint32_t b = s_rx_busy_us;
    uint32_t pct = (uint32_t)((uint64_t)(b - s_ft_win_b0) * 100u / (uint64_t)dt);
    if (pct > 100) pct = 100;
    if (pct > s_ft_busy_max) s_ft_busy_max = (uint8_t)pct;
    s_ft_win_t0 = now; s_ft_win_b0 = b;
}

// Nach einer Umschaltung: Werte der abgelaufenen Phase + der Umschaltung in den Ring, neue Phase beginnen
static void ft_publish(bool now_active, uint32_t planned_ms)
{
    int64_t now = esp_timer_get_time();
    ft_busy_tick();
    ft_info_t f = {
        .cycle = s_ft_cycles, .planned_ms = planned_ms,
        .switch_us = s_last_switch_us, .drain_us = s_last_drain_us, .drain_ok = s_last_drain_ok,
        .phase_ms = (uint32_t)((now - s_ft_ph_t0) / 1000),
        .frames = (uint32_t)(s_rx_count - s_ft_ph_rx0), .skipped = s_rx_skipped - s_ft_ph_sk0,
        .busy_max = s_ft_busy_max, .now_active = now_active,
    };
    taskENTER_CRITICAL(&s_ft_mux);
    s_ft_ring[s_ft_wr % FT_RING] = f;
    s_ft_wr++;
    taskEXIT_CRITICAL(&s_ft_mux);
    ft_phase_begin(now);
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

// Flut-Test (can_flood_test.h): Aktiv-Modus zufaellig aus/an, solange der Bediener ihn eingeschaltet hat
static void ft_tick(void)
{
    int64_t now = esp_timer_get_time();
    if (s_ft_start) { s_ft_start = false; s_ft_next_us = 0; }
    if (s_ft_next_us == 0) {                              // gerade gestartet
        if (!s_active) {
            if (s_req_active < 0) {                       // Einschalten wurde abgelehnt (Profil ohne [active])
                s_ft_armed = false;
                dlog(ESP_LOG_ERROR, "FLUT-TEST nicht gestartet: Aktiv-Modus nicht moeglich");
            }
            return;                                       // sonst: Anforderung noch nicht abgearbeitet
        }
        s_ft_next_us = now + (int64_t)ft_rand_ms(FT_ON_MIN_MS, FT_ON_MAX_MS) * 1000;
        ft_phase_begin(now);
        dlog(ESP_LOG_WARN, "FLUT-TEST gestartet (an %d..%d ms, aus %d..%d ms)",
             FT_ON_MIN_MS, FT_ON_MAX_MS, FT_OFF_MIN_MS, FT_OFF_MAX_MS);
        return;
    }
    ft_busy_tick();
    if (now < s_ft_next_us) return;
    if (s_active) {
        uint32_t off = ft_rand_ms(FT_OFF_MIN_MS, FT_OFF_MAX_MS);
        s_ft_cycles++;
        mcp_switch_active(false);
        ft_publish(false, off);
        dlog(ESP_LOG_WARN, "FLUT-TEST: Zyklus %" PRIu32 ", Aktiv aus fuer %" PRIu32 " ms", s_ft_cycles, off);
        s_ft_next_us = now + (int64_t)off * 1000;
    } else {
        uint32_t on = ft_rand_ms(FT_ON_MIN_MS, FT_ON_MAX_MS);
        mcp_switch_active(true);
        if (!s_active) {
            s_ft_armed = false;
            dlog(ESP_LOG_ERROR, "FLUT-TEST beendet: Aktiv-Modus liess sich nicht wieder einschalten");
            return;
        }
        ft_publish(true, on);
        s_ft_next_us = now + (int64_t)on * 1000;
    }
}
#endif

static void rx_task(void *arg)
{
    for (;;) {
        // INT-getrieben; kurzer Timeout als Sicherheitsnetz (26er-FIFO reicht dann auch ohne INT).
        // Nach Abbruch durch RX_SLICE_US (FIFO nicht leer) nicht warten, nur Anforderungen abarbeiten.
        xSemaphoreTake(s_int_sem, s_rx_more ? 0 : pdMS_TO_TICKS(RX_POLL_MS));

        int req = s_req_profile;                             // Profilwechsel angefordert?
        if (req >= 0) {
            s_req_profile = -1;
            if (s_active) dlog(ESP_LOG_WARN, "Profilwechsel im Aktiv-Modus gesperrt");
            else          mcp_switch_profile((can_profile_t)req);
        }
        int rc = s_req_ch;                                   // Kanalwechsel angefordert?
        if (rc >= 0) {
            s_req_ch = -1;
            if (s_active) dlog(ESP_LOG_WARN, "Kanalwechsel im Aktiv-Modus gesperrt");
            else          mcp_switch_channel(rc);
        }
        int ra = s_req_active;                               // Aktiv-Modus an/aus?
        if (ra >= 0) { s_req_active = -1; if ((bool)ra != s_active) mcp_switch_active(ra); }
#if CT_FLOOD_TEST
        if (s_ft_armed) ft_tick();
#endif

#if CT_HW_TS
        // Zeitbasis-Abgleich alle 100 ms (haelt auch die 64-Bit-Erweiterung des TBC aktuell, Busruhe egal)
        if (s_ts_need_hard || esp_timer_get_time() - s_ts_last_sync >= TS_SYNC_US) ts_sync(s_ts_need_hard);
#endif

        if (s_active && esp_timer_get_time() >= s_next_nm_us) {
            s_next_nm_us += (int64_t)can_cfg_profile(s_profile)->act_cycle_ms * 1000LL;
            if (s_next_nm_us < esp_timer_get_time()) s_next_nm_us = esp_timer_get_time();  // kein Nachholen
            mcp_nm_tick();
        }

#if CT_VERLUST_TEST
        {   // Fehlereinspeisung (can_vt.h): Empfang kurz anhalten -> Chip-FIFO (28) laeuft ueber
            static int64_t vt_done = -1;
            vt_maybe_pause(&vt_done, VT_HW_PHASE_S, VT_HW_PAUSE_MS);
        }
#endif

        // 15.12.2026 (Lasttest Bus-Flut): Die Schleife laeuft hoechstens RX_SLICE_US am Stueck, dann geht es
        // oben weiter (Anforderungen Aktiv/Kanal/Profil, ts_sync) - vorher hing sie bei Dauerflut fest.
        // s_rx_more = FIFO war beim Abbruch noch nicht leer -> oben NICHT auf INT warten.
        s_rx_more = !rx_read_fifo(RX_SLICE_US);
    }
}

// Chip-FIFO lesen, bis er leer ist oder budget_us um sind (nur rx_task, auch aus den Umschaltfunktionen).
// Rueckgabe true = FIFO leer.
static bool rx_read_fifo(int64_t budget_us)
{
    int64_t slice_t0 = esp_timer_get_time();
    bool empty = false;
    for (;;) {
        // FIFOSTA1 + FIFOUA1 liegen hintereinander (0x060/0x064) -> EIN Transfer statt zwei
        uint8_t su[8];
        reg_read_buf(REG_C1FIFOSTA1, su, sizeof(su));
        uint32_t sta = su[0] | (su[1] << 8) | (su[2] << 16) | ((uint32_t)su[3] << 24);
        if (sta & (1u << 3)) {                           // RXOVIF: Chip-FIFO war voll
            g_can_hw_ovf++;
            s_mark_hw = true;                            // naechster gelesener Frame traegt die Markierung
            reg_write32(REG_C1FIFOSTA1, 0);              // RXOVIF loeschen (Rest read-only)
        }
        if (!(sta & 0x1)) { empty = true; break; }       // TFNRFNIF=0: FIFO leer
        uint16_t ua = su[4] | (su[5] << 8);

        // 15.12.2026: Queue voll -> Frame gar nicht erst lesen, nur zaehlen und freigeben. Vorher wurde
        // jeder verworfene Frame komplett ueber SPI gelesen; bei ~5100 Frames/s war mcp_rx dadurch
        // dauerbeschaeftigt und can_ingest (gleicher Kern, niedrigere Prioritaet) bekam fast keine
        // Rechenzeit -> statt ~3600/s kamen nur ~180 Frames/s in die Datei (Einbruch statt Saettigung).
        // Der Verlust bleibt exakt gezaehlt und wird am naechsten durchgekommenen Frame vermerkt.
        if (uxQueueSpacesAvailable(g_can_rx_q) == 0) {
            g_can_drops++;
            if (s_lost_q < 0xFFFF) s_lost_q++;
            s_rx_skipped++;
            taskENTER_CRITICAL(&s_cnt_mux);
            s_rx_count++;
            taskEXIT_CRITICAL(&s_cnt_mux);
            reg_write32(REG_C1FIFOCON1, s_fifocon1 | (1u << 8));  // UINC: FIFO weiterschieben
            if (esp_timer_get_time() - slice_t0 >= budget_us) break;
            continue;
        }

        // 15.12.2026: Nur so viel lesen, wie der Frame hat. Erst Header + 8 Byte (Classic komplett,
        // 20 Byte in EINEM Transfer statt immer 76 Byte in zwei), Rest nur bei FD-Frames > 8 Byte.
        // RAM-Zugriffe bleiben 4-Byte-ausgerichtet (ua, RX_HDR und die Laengen sind Vielfache von 4).
        uint8_t obj[RX_HDR + 64];                        // Header (8 bzw. 12 mit Zeitstempel) + max 64 Daten
        reg_read_buf(RAM_START + ua, obj, RX_HDR + 8);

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
            reg_read_buf(RAM_START + ua + RX_HDR + 8, obj + RX_HDR + 8, rest);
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
        e.ts_us = ts_frame(r2);
#else
        e.ts_us = esp_timer_get_time();                  // Software: Zeit beim Auslesen
#endif
        memcpy(e.data, obj + RX_HDR, e.len);             // Daten hinter dem Header
        // 10.12.2026: Verluste am naechsten DURCHGEKOMMENEN Frame markieren (-> "# VERLUST:" im Trace)
        e.lost_hw = s_mark_hw;
        e.lost_q  = s_lost_q;
        e.mode_ev    = s_mode_ev;                        // 15.12.2026: Umschaltung Aktiv-Modus ("# MODE:")
        e.mode_multi = s_mode_multi;

        if (xQueueSend(g_can_rx_q, &e, 0) != pdTRUE) {
            g_can_drops++;
            if (s_lost_q < 0xFFFF) s_lost_q++;           // Markierungen bleiben fuer den naechsten Frame
        } else {
            s_mark_hw = false;
            s_lost_q  = 0;
            s_mode_ev = CT_MODE_EV_NONE;
            s_mode_multi = false;
        }
        taskENTER_CRITICAL(&s_cnt_mux);
        s_rx_count++;
        taskEXIT_CRITICAL(&s_cnt_mux);

        reg_write32(REG_C1FIFOCON1, s_fifocon1 | (1u << 8));  // UINC: FIFO weiterschieben
        if (esp_timer_get_time() - slice_t0 >= budget_us) break;
    }
    s_rx_busy_us += (uint32_t)(esp_timer_get_time() - slice_t0);   // Diagnose: Lesezeit je Sekunde
    return empty;
}

// Diagnose: 1x/s empfangene Frames + Fehlerzaehler
static void diag_task(void *arg)
{
    for (;;) {
        vTaskDelay(pdMS_TO_TICKS(1000));
        static uint64_t last_rx = 0;
        taskENTER_CRITICAL(&s_cnt_mux);
        uint64_t rx = s_rx_count;
        taskEXIT_CRITICAL(&s_cnt_mux);
        uint32_t trec = reg_read32(REG_C1TREC);
        s_diag_trec = trec;                       // fuer can_tracer_get_diag (WLAN)
        // 15.12.2026: rx_busy = Anteil der Sekunde in der Lese-Schleife (Kern 1), skip = Frames/s, die wegen
        // voller Queue ungelesen freigegeben wurden (zaehlen auch in drops)
        static uint32_t last_busy = 0, last_skip = 0;
        uint32_t busy = s_rx_busy_us, skip = s_rx_skipped;
        ESP_LOGI(TAG, "CAN_%d%s rx=%" PRIu64 " (+%" PRIu64 "/s) drops=%" PRIu32 " hw_ovf=%" PRIu32
                      " isr=%" PRIu32 " INT=%d REC=%" PRIu32 " TEC=%" PRIu32 " flags=0x%02" PRIx32
                      " %s nm_ok=%" PRIu32 " nm_fail=%" PRIu32 " rx_busy=%" PRIu32 "%% skip=+%" PRIu32 "/s",
                 s_ch, s_ch_ok ? "" : "(INIT-FEHLER)", rx, rx - last_rx, g_can_drops, g_can_hw_ovf, s_isr_hits,
                 gpio_get_level(s_pins[s_ch].irq), trec & 0xFF, (trec >> 8) & 0xFF, (trec >> 16) & 0xFF,
                 s_active ? "AKTIV" : "listen", s_nm_ok, s_nm_fail, (busy - last_busy) / 10000u, skip - last_skip);
        last_rx = rx; last_busy = busy; last_skip = skip;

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

// ---------- Public (gleiche Signatur wie TWAI-Backend) ----------
void can_tracer_start(void)
{
    g_can_rx_q = xQueueCreate(RX_QUEUE_LEN, sizeof(can_trace_t));
    s_spi_mtx  = xSemaphoreCreateMutex();
    s_int_sem  = xSemaphoreCreateBinary();
    s_dlog_q   = xQueueCreate(DLOG_N, sizeof(dlog_t));
    configASSERT(g_can_rx_q && s_spi_mtx && s_int_sem && s_dlog_q);

    // Startkanal/-profil aus TRACER.CFG (Standard CAN_0 / Profil 1); die Pins des anderen Kanals bleiben
    // unberuehrt (Chip nach Power-on im Config-Mode)
    gpio_install_isr_service(0);
    s_ch      = can_cfg_general()->start_channel;
    s_profile = (can_profile_t)can_cfg_general()->start_profile;
    bus_attach(s_ch);
    s_ch_ok = mcp_init();

    // Hoechste Prioritaet: der Chip-FIFO fasst nur 28 Frames (~30 ms bei 920 Frames/s; RX per INT,
    // 2-ms-Poll nur als Rueckfallebene). esp_hosted-Tasks laufen mit Prio 23 ohne Kernbindung; beim C6-Start (SDIO-Init
    // + Konsolenausgabe) blockierten sie Kern 1 einmal laenger als 30 ms -> hw_ovf=1.
    // Der Task schlaeft fast immer und leert je Aufwachen nur wenige Frames -> andere Tasks kaum betroffen.
    xTaskCreatePinnedToCore(rx_task,   "mcp_rx",   4096, NULL, configMAX_PRIORITIES - 1, NULL, 1);
    xTaskCreatePinnedToCore(diag_task, "mcp_diag", 4096, NULL, 3, NULL, 0);   // 4096: + MEM-Zeile
    xTaskCreatePinnedToCore(dlog_task, "mcp_log",  3072, NULL, 2, NULL, 0);   // Logzeilen aus mcp_rx (dlog)

    ESP_LOGI(TAG, "MCP2518FD listen-only gestartet, CAN_%d, Profil %s (SCLK=%d MOSI=%d MISO=%d CS=%d INT=%d)",
             s_ch, can_cfg_profile(s_profile)->name, s_pins[s_ch].sclk, s_pins[s_ch].mosi, s_pins[s_ch].miso,
             s_pins[s_ch].cs, s_pins[s_ch].irq);
}

void can_tracer_set_channel(int ch)
{
    if (ch >= 0 && ch < CAN_CH_COUNT) s_req_ch = ch;        // rx_task setzt es um
}
int  can_tracer_get_channel(void) { return s_ch; }
bool can_tracer_channel_ok(void)  { return s_ch_ok; }
const char *can_tracer_channel_desc(void) { return s_ch == 0 ? "CAN_0" : "CAN_1"; }

void can_tracer_set_profile(can_profile_t p)
{
    if (p < CAN_PROFILE_COUNT) s_req_profile = (int)p;      // rx_task setzt es um
}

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
    return s_active;
}
void can_tracer_get_nm_tx_stats(uint32_t *ok, uint32_t *fail) { *ok = s_nm_ok; *fail = s_nm_fail; }

void can_tracer_get_diag(can_diag_t *d)
{
    uint32_t trec = s_diag_trec;
    taskENTER_CRITICAL(&s_cnt_mux);
    d->rx = s_rx_count;
    taskEXIT_CRITICAL(&s_cnt_mux);
    d->isr = s_isr_hits;
    d->rec = trec & 0xFF; d->tec = (trec >> 8) & 0xFF; d->flags = (trec >> 16) & 0xFF;
    d->ch_ok = s_ch_ok;
#if CT_HW_TS
    d->ts_hw = true;
    d->ts_err_us = s_ts_err_us; d->ts_resync = s_ts_resync;
    d->ts_fallback = s_ts_fallback; d->ts_back = s_ts_back; d->ts_torn = s_ts_torn;
#else
    d->ts_hw = false;
    d->ts_err_us = 0; d->ts_resync = 0; d->ts_fallback = 0; d->ts_back = 0; d->ts_torn = 0;
#endif
}

const char *can_tracer_ts_desc(void)
{
    return CT_HW_TS ? "hardware (MCP2518FD, start of frame)" : "software (when read)";
}

can_profile_t can_tracer_get_profile(void) { return s_profile; }

const char *can_tracer_profile_name(can_profile_t p)
{
    return (p < CAN_PROFILE_COUNT) ? can_cfg_profile(p)->name : "?";
}

#endif // USE_MCP2518FD
