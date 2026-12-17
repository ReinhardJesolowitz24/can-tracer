// Gemeinsamer SD-Schreibweg (10.12.2026) fuer REC-Trace (CAN_xxxx.CSV) und Event-Trace (EVT_xxxx.CSV)
// sowie gemeinsame Zeilenformatierung (beide Dateiarten haben garantiert dasselbe Zeilenformat).
//
// Warum: fopen/fwrite uebergaben dem SD-Treiber Quellen ohne passende Ausrichtung -> JEDER 512-B-Sektor
// einzeln (CMD24 + Status-Polling) -> bei ~500 KB/s stand das System (0 Bilder/s, CAN-Chip-FIFO-Ueberlauf).
// Hier: Sammelpuffer auf Cache-Zeile ausgerichtet (PSRAM ist DMA-faehig), write() in SDW_CHUNK-Bloecken
// an sektorgenauen Dateipositionen -> FATFS reicht direkt durch, Treiber schreibt per DMA (CMD25).
// Der Pufferanfang bleibt immer ausgerichtet (Rest wird nach jedem Schreiben nach vorn geschoben).
#pragma once
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include "can_tracer.h"

#define SDW_ALIGN     512u                  // SD-Sektor: Dateiposition fuer Direkt-DMA
#define SDW_CHUNK     (32u * 1024u)         // Schreibblock (Vielfaches von SDW_ALIGN)
#define SDW_BUF_SIZE  (2u * SDW_CHUNK)      // Sammelpuffer

typedef struct {
    char              *buf;      // SDW_BUF_SIZE, PSRAM, ausgerichtet
    size_t             fill;     // Bytes im Puffer
    int                fd;       // offene Datei, -1 = keine
    volatile uint32_t  bytes;    // Dateiposition (geschriebene Bytes), wird auch vom WLAN gelesen
    int                last_err; // 17.12.2026: letzter Schreibfehler (errno; -1 = write lieferte 0 Bytes)
} sdw_t;

bool sdw_init(sdw_t *w);                              // Puffer anlegen (einmalig); false = kein PSRAM
bool sdw_write(sdw_t *w, size_t n);                   // n Bytes vom Pufferanfang schreiben, Rest vorschieben
bool sdw_write_aligned(sdw_t *w);                     // alles schreiben, was ausgerichtet geht
bool sdw_put(sdw_t *w, const char *p, size_t n);      // anhaengen; volle Bloecke gehen ausgerichtet raus
bool sdw_flush(sdw_t *w);                             // ALLES schreiben (Teilsektor am Ende ok), ohne fsync
bool sdw_write_direct(sdw_t *w, const char *p, size_t n);   // an der Datei vorbei am Puffer (s. Aufrufer)

// CSV-Zeile "time_s;id;fmt;dlc;data\n" fuer einen Frame. line muss >= 256 B sein. Rueckgabe = Laenge.
int  can_fmt_line(char *line, size_t size, const can_trace_t *e);

// 10.12.2026: "# VERLUST:"-Zeilen fuer Verluste VOR dem Empfang (Warteschlange voll: lost_q Frames direkt
// davor; Chip-FIFO-Ueberlauf: lost_hw). Gemeinsam fuer REC- und EVT-Dateien (gleicher Wortlaut).
// buf >= 256 B. Rueckgabe = Laenge (0 = kein Verlust).
int  can_fmt_lost(char *buf, size_t size, uint32_t lost_q, bool lost_hw);

// 15.12.2026: "# MODE:"-Zeile, wenn der Aktiv-Modus seit dem vorigen Frame umgeschaltet wurde (mode_ev/mode_multi
// aus can_trace_t). Gemeinsam fuer REC- und EVT-Dateien. buf >= 200 B. Rueckgabe = Laenge (0 = kein Wechsel).
int  can_fmt_mode(char *buf, size_t size, uint8_t mode_ev, bool multi);

// 16.12.2026: "firmware v0.1.3-2-gb581dc0 (ELF 0ccce8e15)" fuer REC- und EVT-Dateikoepfe (Rueckverfolgbarkeit:
// mit welcher Software wurde gemessen). Statischer Text, max. ~70 Zeichen.
const char *can_fw_desc(void);
