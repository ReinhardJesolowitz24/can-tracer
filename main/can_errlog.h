// can_errlog - Fehlerspeicher (17.12.2026)
// Die letzten CT_ERR_N Probleme mit Ursache (Quelle, Fehlercode, kurzer Text) im PSRAM. Der Bereich wird beim
// Start NICHT geloescht (EXT_RAM_NOINIT_ATTR) -> Eintraege bleiben ueber einen Software-Reset (Absturz, Watchdog,
// Neustart) erhalten, bei Stromausfall natuerlich nicht. Gueltigkeit ueber Kennwort + CRC32.
// Bewusst NICHT auf der SD-Karte (wenn die Karte das Problem ist, waere der Eintrag sonst auch weg).
// Abfrage nur lesend per WLAN (/api/errors). Texte enthalten nie CAN-Inhalte (keine IDs/Daten/Signale),
// nur Ursachen, Dateinamen und Zahlen.
#pragma once
#include <stdint.h>
#include <stdbool.h>

#define CT_ERR_N     16
#define CT_ERR_TXT   56

// Testfirmware build_errt (CMakeLists): prueft, ob der Speicher Software-Reset und Absturz uebersteht.
// Nach dem Einschalten: 60 s -> esp_restart(), danach 60 s -> abort() (Absturz), danach Ruhe.
// Erwartung /api/errors: boot 3, kept true, Starts POWERON -> SW -> PANIC mit den Testeintraegen dazwischen.
#ifndef CT_ERR_TEST
#define CT_ERR_TEST 0
#endif

typedef enum {
    CT_ERR_BOOT = 0,   // Start (Reset-Grund)
    CT_ERR_SD,         // SD-Karte / REC-Datei
    CT_ERR_EVT,        // Event-Datei
    CT_ERR_CAN,        // CAN-Chip (Init, SPI, FIFO, Zeitbasis)
    CT_ERR_CFG,        // Konfiguration von der SD-Karte
    CT_ERR_WIFI,       // WLAN
    CT_ERR_SRC_COUNT
} ct_err_src_t;

typedef struct {
    uint32_t seq;        // laufende Nummer (ueber Resets hinweg)
    uint16_t boot;       // Start-Nummer, in der der Eintrag entstand (ueber Resets hinweg)
    uint8_t  src;        // ct_err_src_t
    uint8_t  _r;
    uint32_t count;      // so oft hintereinander gleich aufgetreten
    int32_t  code;       // errno / esp_err_t / Reset-Grund / sonstiger Zahlenwert
    int64_t  t_ms;       // Laufzeit beim ersten Auftreten [ms] (bezogen auf "boot")
    int64_t  last_t_ms;  // Laufzeit beim letzten Auftreten [ms]
    int64_t  epoch;      // Uhrzeit beim ersten Auftreten [s seit 1970], 0 = unbekannt (noch kein NTP)
    char     txt[CT_ERR_TXT];
} ct_err_entry_t;

// Frueh in app_main (vor allen Tasks): gueltigen Bestand uebernehmen, sonst leeren; Start + Reset-Grund eintragen.
void ct_err_init(void);

// Eintrag hinzufuegen (Task-Kontext, nicht aus ISR). Gleich wie der letzte Eintrag (Quelle, Code, Text, gleicher
// Start) -> nur dessen Zaehler und Zeitpunkt erhoeht. Thread-sicher.
void ct_err_add(ct_err_src_t src, int32_t code, const char *fmt, ...) __attribute__((format(printf, 3, 4)));

// Kopie fuer die Abfrage: bis zu max Eintraege, AELTESTER zuerst. Rueckgabe = Anzahl.
// total = Eintraege seit dem Leeren, boot = aktuelle Start-Nummer, kept = Bestand aus frueheren Starts uebernommen.
int  ct_err_get(ct_err_entry_t *out, int max, uint32_t *total, uint16_t *boot, bool *kept);
const char *ct_err_src_name(int src);
// Pruefung beim Start: "kept" = uebernommen; verworfen wegen "magic" (Bereich nicht erhalten), "crc" (Inhalt
// veraendert) oder "layout" (andere Version)
const char *ct_err_init_state(void);
