// can_evt_test.h - 11.12.2026: EVT-DAUERTEST (Testversion B), NUR Testfirmware.
//
// Zweck: Event-Trace unter uebertriebenen Bedingungen pruefen (Haltung: Sonderfaelle provozieren, die im
// Alltag selten sind -> Normalbetrieb abgesichert). Zusaetzlich zu echten Triggern vom Bus:
//   - automatische Events (Zeitbasis = Frame-Zeitstempel), Abstand zufaellig gemischt:
//       60 %: 50..70 s  (getrennte Events)
//       20 %: 20..30 s  (Vorfenster ueberlappt den Nachlauf des vorigen Events)
//       20 %:  5..15 s  (kommt waehrend noch geschrieben wird -> muss als "ignoriert" gezaehlt werden)
//     erstes Event 70 s nach EVT EIN
//   - Ringzaehler s_head startet bei 0xFFFF0000 -> 32-Bit-Ueberlauf nach 65536 Frames (~71 s nach EVT EIN,
//     im Nachlauf des ersten Events; normal erst nach ~54 Tagen)
//   - REC-Dateiwechsel alle 16 MB statt 1 GiB (~alle 7 min, auch waehrend EVT-Dateien geschrieben werden)
//   - max_files aus der Konfiguration (Vorgabe 100) bleibt -> nach gut 1 h greift die Obergrenze
// Kennzeichnung: Statuszeile "EVT-TEST!", Knopf "ET-Log"/"ET-REC", REC-Kopf "# EVT-TEST Start ...",
// EVT-Kopf "# Event [EVT-TEST automatisch] ...", /api/ids fw.et=true + evt_test{auto,ign_busy,ign_max}.
// Gebaut NUR ueber den Build-Ordner build_evt (main/CMakeLists.txt):  idf.py -B build_evt build
#pragma once

#ifndef CT_EVT_TEST
#define CT_EVT_TEST 0
#endif

#if CT_EVT_TEST
#define ET_HEAD_START      0xFFFF0000u
#define ET_FIRST_S         70
#endif
