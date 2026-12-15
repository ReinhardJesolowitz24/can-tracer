// can_flood_test.h - 15.12.2026: FLUT-TEST (Regressionstest Empfangspfad), NUR Testfirmware.
//
// Zweck: Bus-Flut automatisch und wiederholbar erzeugen. Ist der Tracer der einzige Teilnehmer, der ein ACK
// gibt (Pruefstand: nur ECU + Tracer), wiederholt die ECU nach "Aktiv aus" den gerade gesendeten Frame
// endlos (ACK-Fehler) -> je nach DLC ~3600..6100 Frames/s bei Classic 500k. Am 15.12.2026 brach damit der
// Empfang von v0.1.1 ein (~180 statt ~5100 Frames/s gespeichert), behoben in v0.1.2.
//
// Ablauf: Bediener schaltet "Aktiv" ein -> Test laeuft, bis er "Aktiv" wieder ausschaltet:
//   Aktiv an  FT_ON_MIN_MS..FT_ON_MAX_MS   (ECU wach, normaler Bus)
//   Aktiv aus FT_OFF_MIN_MS..FT_OFF_MAX_MS (Flut; bei laengerer Pause schlaeft die ECU ggf. ein)
// Zufaellige Dauern -> der Wechsel trifft jedes Mal einen anderen Frame der ECU (verschiedene DLC/Raten).
// Waehrend der Test laeuft, meldet can_tracer_get_active() "an" (Knopf, Sperre Kanal/Profil), auch in den
// Aus-Phasen.
// Kennzeichnung: Statuszeile "FLOOD TEST!", Knopf "FT-Log"/"FT-REC", REC-Kopf "# FLOOD TEST Start ...",
// /api/ids fw.ft=true, serielles Log "FLUT-TEST: Zyklus n ...".
// Gebaut NUR ueber den Build-Ordner build_flood (main/CMakeLists.txt):  idf.py -B build_flood build
// Abnahme: Werkzeuge in tools/ - jeder Verlust vermerkt (Ende-Zeile = Summe der Vermerke), Chip-FIFO 0,
// Fluten bis ~5100 Frames/s ohne Verlust.
//
// 15.12.2026: Je Umschaltung zusaetzlich eine Messzeile im REC-Trace (nur Zahlen, keine CAN-Inhalte):
//   # FLOOD TEST: cycle 12, active off for 2350 ms (planned); switch 1.9 ms, FIFO drained in 0.20 ms;
//     last phase (on, 6412 ms): 5870 frames, 0 skipped, rx_busy max 18 %
//   switch  = Dauer Config-Mode -> Zielmodus (Controller empfaengt nichts)
//   drained = Leerlesen vor dem Umschalten ("NOT EMPTY" = Rest verworfen und als FIFO-Verlust vermerkt)
//   frames/skipped = in der abgelaufenen Phase gelesen / wegen voller Queue nur freigegeben
//   rx_busy max = hoechster Anteil Lesezeit von mcp_rx in einem 100-ms-Fenster der Phase (Reserve)
#pragma once
#include <stddef.h>

#ifndef CT_FLOOD_TEST
#define CT_FLOOD_TEST 0
#endif

#if CT_FLOOD_TEST
#define FT_ON_MIN_MS    4000
#define FT_ON_MAX_MS   10000
#define FT_OFF_MIN_MS    300
#define FT_OFF_MAX_MS   4000
#define FT_LINE_MAX      256   // Laenge einer Messzeile (max. ~200 Zeichen)

// Messzeilen abholen (nur can_ingest): ganze Zeilen nach buf, so viele passen; Rueckgabe = Laenge.
// buf == NULL -> alle offenen verwerfen (keine Aufnahme laeuft).
int ft_take_lines(char *buf, size_t size);
#endif
