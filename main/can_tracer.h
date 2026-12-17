#pragma once
#include <stdint.h>
#include <stdbool.h>
#include "freertos/FreeRTOS.h"
#include "freertos/queue.h"

// Backend-Auswahl:
//   0 = P4-internes TWAI (nur Classic CAN) -> can_tracer.c
//   1 = externer MCP2518FD ueber SPI (CAN FD, Waveshare 2-CH CAN FD HAT) -> mcp2518fd.c
#define USE_MCP2518FD 1

// Ein empfangener Frame: ISR -> Ingest-Task
typedef struct {
    uint32_t id;
    bool     ext : 1;    // 29-bit Extended?
    bool     fd  : 1;    // CAN-FD-Frame?
    // 10.12.2026: Verlust-Markierungen fuer "# VERLUST:"-Zeilen im SD-Trace (Groesse bleibt 80 B)
    bool     lost_hw : 1;   // Chip-FIFO-Ueberlauf erkannt, unmittelbar bevor dieser Frame gelesen wurde
    // 15.12.2026: Aktiv-Modus seit dem vorigen Frame umgeschaltet (-> "# MODE:"-Zeile im Trace).
    // CT_MODE_EV_ON/OFF = Zustand AB diesem Frame; mode_multi = mehrfach umgeschaltet seit dem vorigen Frame.
    uint8_t  mode_ev : 2;
    bool     mode_multi : 1;
    // 16.12.2026 (Zweikanal Stufe 4): Kanal, von dem der Frame stammt (0 = CAN_0, 1 = CAN_1; TWAI: 0)
    uint8_t  ch : 1;
    uint8_t  len;        // 0..64 (entpackte DLC)
    uint16_t lost_q;     // so viele Frames fehlen DIREKT VOR diesem (Queue voll), saettigt bei 65535
    uint8_t  data[64];
    int64_t  ts_us;      // Empfangszeit (esp_timer)
} can_trace_t;
_Static_assert(sizeof(can_trace_t) == 80, "can_trace_t-Groesse (Queue/Ringpuffer) unveraendert halten");
#define CT_MODE_EV_NONE 0
#define CT_MODE_EV_ON   1   // ab diesem Frame Aktiv-Modus (ACK + Keep-Alive)
#define CT_MODE_EV_OFF  2   // ab diesem Frame Listen Only (ueber Config-Mode, kurz kein Empfang)
#define CT_MODE_EV_OFF_DIRECT 3   // ab diesem Frame Listen Only, direkt umgeschaltet (Empfang lief weiter)

extern QueueHandle_t     g_can_rx_q;    // Ring-Buffer Richtung UI (gewaehlter Kanal)
// 16.12.2026 (Zweikanal Stufe 4): eigene Warteschlange fuer den zweiten Kanal - eine Flut auf einem Bus
// verdraengt keine Frames des anderen.
extern QueueHandle_t     g_can_rx_q2;   // (Stufe 7: beim MCP2518FD immer angelegt, TWAI: NULL)
extern volatile uint32_t g_can_drops;   // verworfene Frames (Queue voll, gewaehlter Kanal)
extern volatile uint32_t g_can_hw_ovf;  // Controller-FIFO-Ueberlaeufe (Ereignisse; 0 beim TWAI-Backend)

void can_tracer_start(void);

// --- Bus-Profile. 17.12.2026 (Stufe 5): EIN Profil je Kanal, fest - Kanal CAN_0 -> C0.CFG, CAN_1 -> C1.CFG
//     (SD-Karte, can_cfg.h). Profilnummer = Kanalnummer, kein Umschalten im Betrieb.
typedef enum {
    CAN_PROFILE_C0 = 0,
    CAN_PROFILE_C1 = 1,
    CAN_PROFILE_COUNT
} can_profile_t;

can_profile_t can_tracer_get_profile(void);              // Profil des gewaehlten Kanals
const char   *can_tracer_profile_name(can_profile_t p);  // Anzeigename aus der Konfiguration

// --- Kanal (HAT CAN_0 / CAN_1): immer nur EIN Kanal aktiv, Umschalten = SPI-Pins umschalten.
//     Start: CAN_0. Der nicht gewaehlte Chip wird per SPI-Reset in den Configuration-Mode gesetzt
//     (nimmt nicht am Bus teil), seine Pins werden freigegeben (hochohmig mit Pull-up).
#define CAN_CH_COUNT  2
//     Startkanal: TRACER.CFG (start_channel).
void can_tracer_set_channel(int ch);     // 0/1 oder CAN_CH_DUAL; asynchron, wirkt nach wenigen ms; gesperrt im Aktiv-Modus
int  can_tracer_get_channel(void);       // aktuell gewaehlter Kanal (0/1; im DUAL 0)
bool can_tracer_channel_ok(void);        // SPI-/Init-Pruefung des aktiven Kanals bestanden
// 14.12.2026: Name des aktiven Kanals fuer Dateikoepfe ("CAN_0"/"CAN_1" = Klemme auf dem HAT).
// Gilt fuer die ganze Datei: Kanalwechsel ist bei laufendem REC/EVT gesperrt.
const char *can_tracer_channel_desc(void);

// --- Aktiv-Modus (Default AUS): Tracer ACKt Frames und sendet zyklisch eine Keep-Alive-Botschaft,
//     damit ein einzelnes Steuergeraet ohne Restbus wach bleibt. Nur erlaubt, wenn das aktive Profil
//     einen gueltigen Abschnitt [active] hat (ID, Zyklus, Nutzdaten aus der Konfiguration).
//     Stufe 7: im DUAL jeder Kanal, dessen Profil [active] hat (je eigene Keep-Alive).
void can_tracer_set_active(bool on);                     // asynchron, wirkt nach wenigen ms
bool can_tracer_get_active(void);                        // tatsaechlich aktiv (irgendein Chip im Normal-Mode)
void can_tracer_get_nm_tx_stats(uint32_t *ok, uint32_t *fail);

// --- Zweikanal-Betrieb (DUAL). 16.12.2026 als Testfirmware, seit Stufe 7 (17.12.2026) im Betrieb waehlbar:
//     can_tracer_set_channel(CAN_CH_DUAL) bzw. TRACER.CFG start_channel = 2. Gewaehlter Kanal ist dann CAN_0
//     (g_can_rx_q -> can_ingest), CAN_1 liest als Partner ueber g_can_rx_q2 (-> can_ingest2): eigene Datei
//     (Cn_dddd.CSV, gleiche Nummer), eigener Event-Trace (En_dddd.CSV), eigene Tabelle (Ansicht umschaltbar).
//     Umschalten ist im Aktiv-Modus gesperrt (REC/EVT sperren den Knopf).
#define CAN_CH_DUAL 2
int  can_tracer_dual_channel(void);                      // Partner-Kanal im DUAL, -1 = einkanalig
bool can_tracer_ch_ok(int ch);                           // Init-/SPI-Pruefung eines Kanals bestanden
bool can_tracer_active_avail(void);                      // Aktiv-Modus einschaltbar (ein beteiligter Kanal hat [active])
const char *can_tracer_channel_name(int ch);             // "CAN_0"/"CAN_1" fuer Dateikoepfe (TWAI: on-board)
void can_tracer_loss_counts(int ch, uint32_t *hw_ovf, uint32_t *q_drops);   // Verlustzaehler je Kanal
void can_tracer_dual_seen(const can_trace_t *e);         // can_ingest2: entnommenen Frame pruefen/zaehlen

// --- Diagnose fuer WLAN (/api/ids), 08.12.2026: Werte der 1-s-Diagnose (kein SPI-Zugriff im Aufrufer)
typedef struct {
    uint64_t rx;        // empfangene Frames seit Start (10.12.2026: 64 Bit)
    uint32_t isr;       // INT-Flanken
    uint8_t  rec, tec;  // Empfangs-/Sendefehlerzaehler
    uint8_t  flags;     // C1TREC Bits 16..23 (EWARN/RXWARN/TXWARN/RXBP/TXBP/TXBO)
    bool     ch_ok;     // SPI-/Init-Pruefung des aktiven Kanals
    // 16.12.2026: Lesen mehrerer Frames je Statusabfrage (beide Chips zusammen)
    uint32_t sta_reads; // Statusabfragen seit Start (laeuft ueber, nur Differenzen nutzen)
    uint32_t ci_bad;    // unstimmige Statusabfragen (soll 0 sein)
    uint32_t stale;     // erkannte Altobjekte im Stapel (Errata FIFOCI; verworfen, nicht in der Datei)
    bool     batch_ok;  // aktiver Chip: FIFO1-Lage geprueft, Stapel-Lesen an
    int      spi_khz;   // 16.12.2026: tatsaechlicher SPI-Takt des aktiven Chips
    uint32_t spi_chk;   // laufende SPI-Leitungspruefungen (beide Chips)
    uint32_t spi_err;   // davon falsch zurueckgelesen (soll 0 sein)
    // 10.12.2026 Hardware-Zeitstempel (MCP2518FD): Abgleich mit esp_timer
    bool     ts_hw;        // Zeitstempel kommen vom CAN-Chip
    int32_t  ts_err_us;    // letzte Abweichung Chip-Zeitbasis <-> esp_timer vor Korrektur
    uint32_t ts_resync;    // harte Neuabgleiche (1 je Init/Kanalwechsel normal)
    uint32_t ts_fallback;  // Frames mit Ersatz-Zeitstempel (unplausibel) - soll 0 sein
    uint32_t ts_back;      // auf Vorgaenger angehobene Zeitstempel (waeren rueckwaerts) - soll 0 sein
    uint32_t ts_torn;      // verworfene Abgleich-Messungen (TBC beim SPI-Lesen zerrissen) - selten, harmlos
    // 16.12.2026 Zweikanal-Test: mitlesender zweiter Chip (dual = false -> Rest ohne Bedeutung)
    bool     dual;
    uint8_t  ch2;          // Kanalnummer des mitlesenden Chips
    bool     ok2;          // dessen SPI-/Init-Pruefung
    uint64_t rx2;          // dort empfangene Frames (gelesen oder wegen voller Warteschlange verworfen)
    uint32_t ovf2;         // dessen Chip-FIFO-Ueberlaeufe
    int32_t  ts_err2_us;   // dessen Zeitbasis-Abweichung
    // Stufe 4: Warteschlange g_can_rx_q2 und Abnehmer (Bilanz: rx2 = q2_rx + q2_drops + noch in der Queue)
    uint32_t q2_drops;     // verworfen, weil g_can_rx_q2 voll war
    uint64_t q2_rx;        // vom Abnehmer entnommen
    uint64_t q2_marked;    // Summe der Verlust-Vermerke (lost_q) in den entnommenen Frames (= q2_drops)
    uint32_t q2_bad;       // entnommene Frames mit falschem Kanal oder Zeit rueckwaerts (soll 0 sein)
} can_diag_t;
void can_tracer_get_diag(can_diag_t *d);
const char *can_tracer_ts_desc(void);   // Art der Zeitstempel (fuer Dateikoepfe)

// --- Anzeige-Diagnose (10.12.2026, main.c): Zaehler seit Start, Rate bildet der Abfrager.
//     frames = tatsaechlich gerenderte Bilder (LVGL RENDER_START), refr = Refresh-Durchlaeufe.
void can_gui_get_stats(uint32_t *frames, uint32_t *refr);
