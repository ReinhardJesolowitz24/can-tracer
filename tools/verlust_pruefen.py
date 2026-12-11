"""Verlust-Test (10.12.2026): prueft, ob JEDER Datenverlust im Trace vermerkt ist und jeder Vermerk stimmt.
Gibt KEINE CAN-Inhalte aus (nur Zeiten, Zaehler, Vermerk-Texte).

Aufruf:  python verlust_pruefen.py F:\\CAN_0001.CSV [F:\\EVT_0001.CSV ...]

Grundlage: der Bus ist periodisch (~917 Frames/s). Ein Verlust von N Frames erzeugt eine Zeitluecke von
grob N/Rate. Natuerliche Abstaende liegen unter ~14 ms (Zeitstempel-Jitter), daher gilt als LUECKE erst
> 20 ms (~18 Frames). Kleinere Verluste erkennt nur die Sekundenzaehlung (Fehlbetrag in einer Sekunde).

Abgleich:
  Warteschlange "N Frames direkt vor dieser Zeile": Luecke direkt vor der Zeile, N passt zur Lueckenlaenge
  SD-Puffer "N Zeilen ..., time_s=A bis B":          Luecke direkt vor der Zeile, umschliesst A..B, N passt
  Chip-FIFO "Luecke innerhalb der naechsten 28":     Luecke in den folgenden <= 29 Zeilen
  Jede Luecke > 20 ms muss durch einen Vermerk erklaert sein (sonst UNERKANNTER VERLUST = schlimmster Fall).
  Jeder Vermerk muss eine Luecke haben (sonst FEHLALARM), ausser bei sehr kleinem N.
  Abschlusszeile: Zeilenzahl und Verlustsummen muessen zu den Vermerken passen (nur bei REC-Dateien).
Zusaetzlich: Takt der Testfirmware (can_vt.h, 60 s: SD bei 10 s, Queue bei 30 s, FIFO bei 45 s) ->
Vermerke ausserhalb dieser Phasen werden als "nicht eingespeist" gemeldet (echte Verluste, kein Fehler).
"""
import re
import sys
import statistics
import collections

LUECKE = 0.020          # s
FIFO_TIEFE = 28
RE_Q = re.compile(r'# VERLUST: (\d+) Frames direkt vor dieser Zeile')
RE_SD = re.compile(r'# VERLUST: (\d+) Zeilen verworfen \(SD-Puffer voll\), time_s=([\d.]+) bis ([\d.]+)')
RE_HW = re.compile(r'# VERLUST: CAN-Chip-FIFO uebergelaufen')
RE_ENDE = re.compile(r'# Ende: .*?, (\d+) Zeilen seit REC-Start, VERLUSTE: (.*)$')
RE_ENDE_SUM = re.compile(r'CAN-FIFO-Ueberlaeufe (\d+), Warteschlange (\d+) Frames, SD-Puffer (\d+) Zeilen')


def phase(t):
    """Testtakt-Phase (can_vt.h): erwarteter Verlustweg zur Zeit t."""
    s = t % 60
    if 9.5 <= s <= 16:
        return 'SD'
    if 29.5 <= s <= 32:
        return 'Q'
    if 44.5 <= s <= 46.5:
        return 'HW'
    return None


def pruefe(path):
    ts = []                         # Zeit je Datenzeile
    marks = collections.defaultdict(list)   # Datenzeilen-Index -> [(art, N, A, B, text)]
    unbekannt = []
    uhr_nachtrag = 0
    ende = None
    abgebrochen = None
    kopf = None
    bad = 0
    with open(path, 'r', encoding='utf-8', errors='replace') as f:
        for line in f:
            line = line.rstrip('\r\n')
            if line.startswith('#'):
                i = len(ts)
                m = RE_Q.match(line)
                if m:
                    marks[i].append(('Q', int(m.group(1)), None, None)); continue
                m = RE_SD.match(line)
                if m:
                    marks[i].append(('SD', int(m.group(1)), float(m.group(2)), float(m.group(3)))); continue
                if RE_HW.match(line):
                    marks[i].append(('HW', None, None, None)); continue
                if line.startswith('# Ende:'):
                    ende = line; continue
                if line.startswith('# ABGEBROCHEN'):
                    abgebrochen = line; continue
                if line.startswith('# Uhrzeit ') and kopf is not None:
                    uhr_nachtrag += 1; continue       # 11.12.2026: nachgereichte NTP-Uhrzeit (kein Verlust)
                if kopf is None:
                    kopf = line; continue
                unbekannt.append(line[:80]); continue
            if not line[:1].isdigit():
                continue                    # Spaltenkopf
            p = line.split(';', 1)
            try:
                ts.append(float(p[0]))
            except ValueError:
                bad += 1

    n = len(ts)
    print(f"=== {path}")
    # Kopf NICHT ausgeben (EVT-Kopf enthaelt Signalnamen) - nur die Dateiart
    art = ('EVT' if kopf and kopf.startswith('# Event') else
           'REC VERLUST-TEST' if kopf and 'VERLUST-TEST' in kopf else 'REC' if kopf else '?')
    art = art.replace('REC', 'REC EVT-TEST', 1) if kopf and 'EVT-TEST Start' in kopf else art
    print(f"Dateiart: {art}" + (f", Uhrzeit nachgereicht: {uhr_nachtrag}x" if uhr_nachtrag else ""))
    if uhr_nachtrag > 1:
        unbekannt.append(f"{uhr_nachtrag} Uhrzeit-Nachtraege (erwartet hoechstens 1)")
    if n < 100:
        print("zu wenige Zeilen"); return False
    dt = [ts[i] - ts[i - 1] for i in range(1, n)]          # dt[i-1] = Abstand vor Zeile i
    back = sum(1 for d in dt if d < 0)
    per_s = collections.Counter(int(t) for t in ts)
    voll = [per_s[s] for s in range(int(ts[0]) + 1, int(ts[-1]))]
    rate = statistics.median(voll) if voll else 917
    print(f"Datenzeilen {n}, kaputt {bad}, rueckwaerts {back}, Dauer {ts[-1] - ts[0]:.0f} s, Rate (Median) {rate}/s")

    luecken = {i: dt[i - 1] for i in range(1, n) if dt[i - 1] > LUECKE}   # Index der Zeile NACH der Luecke
    erklaert = set()
    fehler = []
    hinweise = []
    zaehl = collections.Counter()
    summe = collections.Counter()
    nicht_eingespeist = collections.Counter()

    def passt(N, d):
        erwartet = d * rate - 1                 # verlorene Frames in einer Luecke der Laenge d (grob)
        return abs(N - erwartet) <= 12 + 0.06 * N, erwartet

    for i in sorted(marks):
        gruppe = marks[i]
        t_ref = ts[i] if i < n else ts[-1]
        for art, N, A, B in gruppe:
            zaehl[art] += 1
            if N:
                summe[art] += N
            if phase(t_ref) != art:
                nicht_eingespeist[art] += 1
        # Q und SD derselben Stelle zusammen gegen die Luecke direkt davor
        N_vor = sum(N for art, N, A, B in gruppe if art in ('Q', 'SD'))
        if N_vor:
            if i == 0 or i >= n:
                hinweise.append(f"Vermerk am Dateirand (Zeile {i}), nicht pruefbar")
            else:
                d = dt[i - 1]
                ok, erw = passt(N_vor, d)
                for art, N, A, B in gruppe:
                    if art == 'SD' and not (ts[i - 1] < A <= B < ts[i]):
                        fehler.append(f"SD-Vermerk t={t_ref:.3f}: Bereich {A:.6f}..{B:.6f} liegt nicht in der "
                                      f"Luecke {ts[i - 1]:.6f}..{ts[i]:.6f}")
                if i in luecken:
                    erklaert.add(i)
                    if not ok:
                        fehler.append(f"Vermerk t={t_ref:.3f}: {N_vor} Frames vermerkt, Luecke {d * 1000:.1f} ms "
                                      f"(~{erw:.0f} Frames erwartet)")
                elif N_vor >= 20:
                    fehler.append(f"FEHLALARM t={t_ref:.3f}: {N_vor} Frames vermerkt, aber keine Luecke "
                                  f"(Abstand {d * 1000:.1f} ms)")
                else:
                    hinweise.append(f"kleiner Verlust t={t_ref:.3f}: {N_vor} Frames, Abstand {d * 1000:.1f} ms")
        if any(art == 'HW' for art, N, A, B in gruppe):
            # Luecke direkt VOR dem Vermerk eingeschlossen (j = i): mit Software-Zeitstempeln erhalten die im
            # FIFO wartenden Frames erst beim Auslesen ihre Zeit -> Zeitluecke vor dem Block, Block gestaucht.
            kand = [j for j in range(max(i, 1), min(i + FIFO_TIEFE + 2, n)) if j in luecken]
            # Folgevermerk desselben Ueberlaufs (RXOVIF erneut gesetzt, solange der FIFO voll war)
            folge = any(any(a == 'HW' for a, *_ in marks[k]) for k in range(max(0, i - FIFO_TIEFE - 1), i))
            if kand:
                erklaert.update(kand[:1])
            elif folge:
                hinweise.append(f"FIFO-Folgevermerk t={t_ref:.3f} (derselbe Ueberlauf, FIFO war noch voll)")
            else:
                hinweise.append(f"FIFO-Vermerk t={t_ref:.3f}: keine Luecke > {LUECKE * 1000:.0f} ms in den "
                                f"folgenden {FIFO_TIEFE + 1} Zeilen (Verlust evtl. klein)")

    unerklaert = sorted(set(luecken) - erklaert)
    for i in unerklaert:
        fehler.append(f"UNERKANNTER VERLUST: Luecke {luecken[i] * 1000:.1f} ms bei t={ts[i]:.3f} ohne Vermerk")

    # Sekundenzaehlung: Fehlbetrag ohne Vermerk in der Naehe bzw. ausserhalb erklaerter Luecken
    mark_t = [ts[min(i, n - 1)] for i in marks]
    gedeckt = set()
    for i in erklaert:
        gedeckt.update(range(int(ts[i - 1]), int(ts[i]) + 1))
    for s in range(int(ts[0]) + 1, int(ts[-1])):
        if s in gedeckt:
            continue
        if per_s[s] < rate - 6 and not any(s - 1 <= t <= s + 2 for t in mark_t):
            fehler.append(f"Sekunde {s}: nur {per_s[s]} Frames (Median {rate}) ohne Vermerk")

    print(f"Luecken > {LUECKE * 1000:.0f} ms: {len(luecken)}, davon erklaert {len(luecken) - len(unerklaert)}")
    print(f"Vermerke: SD-Puffer {zaehl['SD']} ({summe['SD']} Zeilen), Warteschlange {zaehl['Q']} "
          f"({summe['Q']} Frames), Chip-FIFO {zaehl['HW']}")
    if sum(nicht_eingespeist.values()):
        print(f"  davon ausserhalb der Testphasen (echte, nicht eingespeiste Verluste): {dict(nicht_eingespeist)}")

    if ende:
        m = RE_ENDE.match(ende)
        if not m:
            fehler.append(f"Abschlusszeile nicht lesbar: {ende[:100]!r}")
        else:
            print(f"Abschluss: {m.group(1)} Zeilen, VERLUSTE: {m.group(2)}")
            if int(m.group(1)) != n:
                hinweise.append(f"Zeilenzahl Abschluss {m.group(1)} != Datei {n} (bei mehreren Dateien je REC "
                                f"normal: Abschluss zaehlt seit REC-Start)")
            s2 = RE_ENDE_SUM.search(m.group(2))
            if s2:
                ovf, q, sd = map(int, s2.groups())
                if (ovf, q, sd) != (zaehl['HW'], summe['Q'], summe['SD']):
                    hinweise.append(f"Summen Abschluss (FIFO {ovf}, Queue {q}, SD {sd}) != Vermerke dieser Datei "
                                    f"(FIFO {zaehl['HW']}, Queue {summe['Q']}, SD {summe['SD']}) - bei mehreren "
                                    f"Dateien je REC normal")
                else:
                    print("Abschluss-Summen = Summe der Vermerke: OK")
            elif zaehl:
                fehler.append("Abschluss meldet keine Verluste, Datei hat aber Vermerke")
    elif abgebrochen:
        hinweise.append(f"EVT abgebrochen: {abgebrochen[:80]}")
    else:
        hinweise.append("keine Abschlusszeile (EVT-Datei, oder Aufnahme nicht sauber beendet)")
    for u in unbekannt[:5]:
        hinweise.append(f"unbekannter Kommentar: {u}")
    if bad or back:
        fehler.append(f"{bad} kaputte Zeilen, {back} Zeitruecksprunge")

    for h in hinweise[:15]:
        print("  Hinweis:", h)
    for e in fehler[:30]:
        print("  FEHLER:", e)
    if len(fehler) > 30:
        print(f"  ... {len(fehler) - 30} weitere Fehler")
    urteil = "BESTANDEN (jeder Verlust vermerkt, jeder Vermerk belegt)" if not fehler else "NICHT BESTANDEN"
    print("URTEIL:", urteil)
    return not fehler


if __name__ == '__main__':
    if len(sys.argv) < 2:
        print(__doc__)
        sys.exit(2)
    ok = all([pruefe(p) for p in sys.argv[1:]])
    sys.exit(0 if ok else 1)
