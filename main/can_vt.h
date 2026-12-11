// can_vt.h - 10.12.2026: VERLUST-TEST (Fehlereinspeisung), NUR Testfirmware.
//
// Zweck: pruefen, ob JEDER Datenverlust als "# VERLUST:"-Zeile im SD-Trace landet (Diagnosedeckung der
// Verlust-Vermerke). Dazu werden die drei Verlustwege gezielt und zeitlich getrennt provoziert:
//
//   Takt 60 s (Zeitbasis esp_timer = Spalte time_s):
//     Sekunde 10: Logger-Task 4 s Pause + Stream-Buffer nur 64 KB  -> "SD-Puffer voll"     (~2 s Frames)
//     Sekunde 30: Ingest-Task 500 ms Pause (Queue 256 Frames)      -> "Empfangs-Warteschlange voll" (~200)
//     Sekunde 45: Empfangs-Task 60 ms Pause (Chip-FIFO 28 Frames)  -> "CAN-Chip-FIFO uebergelaufen" (~27)
//
// Gebaut wird sie NUR ueber den Build-Ordner build_vt (Variante haengt am Ordnernamen, main/CMakeLists.txt):
//   idf.py -B build_vt build
// Der normale Ordner "build" enthaelt davon nichts (alles hinter #if CT_VERLUST_TEST).
// Erkennbar: Statuszeile "VERLUST-TEST", Knopf "VT-Log"/"VT-REC", /api/ids fw.vt=true, Dateikopf.
#pragma once

#ifndef CT_VERLUST_TEST
#define CT_VERLUST_TEST 0
#endif

#if CT_VERLUST_TEST
#include <stdint.h>
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#define VT_CYCLE_S        60
#define VT_SD_PHASE_S     10      // Logger-Pause
#define VT_SD_PAUSE_MS    4000
#define VT_SB_SIZE        (64u * 1024u)   // Stream-Buffer statt 8 MB (reicht nur fuer ~1,7 s)
#define VT_Q_PHASE_S      30      // Ingest-Pause
#define VT_Q_PAUSE_MS     500
#define VT_HW_PHASE_S     45      // Empfangs-Pause
#define VT_HW_PAUSE_MS    60

// Je Aufrufer ein Zustand (*done = zuletzt bediente Taktnummer, Start -1). Pausiert hoechstens einmal
// je 60-s-Takt, sobald die Phase erreicht ist. Rueckgabe true = hat pausiert.
static inline bool vt_maybe_pause(int64_t *done, int phase_s, uint32_t pause_ms)
{
    const int64_t cyc_us = (int64_t)VT_CYCLE_S * 1000000;
    int64_t now = esp_timer_get_time();
    int64_t cyc = now / cyc_us;
    if (cyc == *done || now % cyc_us < (int64_t)phase_s * 1000000) return false;
    *done = cyc;
    vTaskDelay(pdMS_TO_TICKS(pause_ms));
    return true;
}
#endif
