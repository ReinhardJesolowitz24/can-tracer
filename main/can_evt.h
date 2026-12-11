#pragma once
// Event-Trace: haelt bei einem CAN-Event die Frames von pre_s vor bis post_s nach dem
// Event in einer eigenen Datei EVT_dddd.CSV fest (Format wie CAN_dddd.CSV + Kommentarzeile).
// Trigger-Definition: Abschnitt [event] des aktiven Profils (SD-Karte, can_cfg.h); uebernommen bei EVT EIN.
// Ringpuffer im PSRAM, kein zusaetzlicher interner RAM.
#include <stdint.h>
#include <stdbool.h>
#include "can_tracer.h"

typedef struct {
    bool     avail;        // Ringpuffer vorhanden UND aktives Profil hat einen gueltigen [event]-Abschnitt
    bool     on;           // Button EIN
    bool     armed;        // scharf (Signal war unter der Scharf-Schwelle)
    bool     busy;         // Event in Arbeit (Nachlauf / Schreiben)
    bool     full;         // max_files erreicht
    uint32_t files;        // geschriebene Dateien seit Einschalten
    uint32_t ignored;      // ignorierte Events (Datei in Arbeit / voll) seit Einschalten
    int      left_s;       // verbleibender Nachlauf (nur busy)
    char     name[16];     // aktuelle bzw. letzte Datei
} can_evt_status_t;

bool can_evt_init(void);                       // einmalig vor dem Start der Tasks
void can_evt_set_enabled(bool on);             // Button (LVGL-Kontext)
bool can_evt_get_enabled(void);
void can_evt_on_frame(const can_trace_t *e);   // ingest_task: jeder empfangene Frame
void can_evt_service(void);                    // logger_task: schreibt die Datei schrittweise
void can_evt_get_status(can_evt_status_t *st);
// 11.12.2026 Testversion B (can_evt_test.h): automatische Events gesamt, davon ignoriert (Datei in Arbeit /
// Obergrenze). Geschriebene automatische Dateien = autos - ign_busy - ign_max. Normalfirmware: alles 0.
void can_evt_test_stats(uint32_t *autos, uint32_t *ign_busy, uint32_t *ign_max);
