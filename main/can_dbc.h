#pragma once
// Signal-Dekodierung nach DBC. 11.12.2026: Die Tabelle wird beim Start aus einer DBC-Datei auf der SD-Karte
// gelesen (dbc_load, PSRAM) - der Code enthaelt keine Projektdaten mehr. Je Profil eine Tabelle (can_cfg.h).
#include <stdint.h>
#include <stdbool.h>
#include <stddef.h>

#define DBC_SIGNED       0x01
#define DBC_MOTOROLA     0x02
#define DBC_HIDE         0x04   // nicht anzeigen (Reserved*)
#define DBC_INV_ALLONES  0x08   // unsigned: Rohwert "alle Bits 1" liegt ausserhalb des DBC-Bereichs -> "n/a"
#define DBC_INV_MAXPOS   0x10   // signed: groesster positiver Rohwert (0x7FFF..) ausserhalb -> "n/a"

typedef struct { int32_t val; const char *txt; } dbc_val_t;

typedef struct {
    const char *name;
    const char *unit;
    uint16_t    start;     // DBC-Startbit (Intel: LSB, Motorola: MSB)
    uint8_t     len;       // 1..64
    uint8_t     flags;     // DBC_*
    float       factor, offset;
    uint8_t     dec;       // Nachkommastellen fuer die Anzeige
    const dbc_val_t *vt;   // Wertetabelle oder NULL
    uint8_t     vt_n;
} dbc_sig_t;

typedef struct {
    uint32_t         id;
    bool             ext;
    const char      *name;
    uint8_t          dlc;
    const dbc_sig_t *sig;
    uint16_t         n_sig;
} dbc_msg_t;

// Eine geladene DBC (unveraenderlich nach dem Laden, daher ohne Sperre von allen Tasks lesbar)
typedef struct {
    const dbc_msg_t *msgs;      // nach (id, ext) sortiert; NULL = keine DBC
    int              n_msgs;
    int              n_sigs;
    int              skipped;   // nicht unterstuetzte Signale (Multiplex, float, Laenge) - uebersprungen
    uint32_t         crc32;     // ueber die ganze Datei (Rueckverfolgbarkeit im Dateikopf)
} dbc_table_t;

const dbc_msg_t *dbc_find(const dbc_table_t *t, uint32_t id, bool ext);

// DBC-Datei lesen (nur beim Start, aus app_main). false + err = Datei fehlt/unlesbar/zu gross/kein Inhalt.
// Fehlertexte enthalten nie Inhalte der DBC (Namen/IDs), nur Zeilennummern und Grund.
bool dbc_load(const char *path, dbc_table_t *t, char *err, size_t errn);

// Rohwert extrahieren (vorzeichenrichtig). false, wenn das Signal nicht im Frame liegt.
bool dbc_raw(const dbc_sig_t *s, const uint8_t *data, uint8_t len, int64_t *raw);

// Wert als Text: Wertetabellen-Text, "n/a" oder Zahl mit Einheit. Rueckgabe wie snprintf.
int dbc_format(const dbc_sig_t *s, int64_t raw, char *buf, size_t n);

// Byte-Bereich des Signals (fuer die Aenderungs-Markierung)
void dbc_byte_range(const dbc_sig_t *s, int *first, int *last);

// Signal per Name in einer Botschaft (NULL = nicht vorhanden)
const dbc_sig_t *dbc_find_sig(const dbc_msg_t *m, const char *name);
// Botschaft per Name (lineare Suche, nur beim Start benutzt)
const dbc_msg_t *dbc_find_name(const dbc_table_t *t, const char *name);
