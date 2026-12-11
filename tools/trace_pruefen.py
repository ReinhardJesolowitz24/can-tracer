"""Prueft einen CAN-Tracer-Trace (CAN_xxxx.CSV) auf Vollstaendigkeit. Gibt KEINE CAN-Inhalte aus.

Aufruf:  python trace_pruefen.py F:\\CAN_0025.CSV [weitere Dateien ...]

Meldet: Zeilen, kaputte Zeilen, Zeitspruenge, Rate, Luecken > 12 ms und - seit 10.12.2026 -
die "# VERLUST:"-Vermerke der Firmware sowie die Abschlusszeile ("# Ende: ..., VERLUSTE: ...").
Urteil:
  LUECKENLOS      = Abschlusszeile "VERLUSTE: keine", keine VERLUST-Vermerke, keine kaputten Zeilen
  VERLUSTE        = Firmware hat Verluste vermerkt (Stellen werden gelistet)
  UNVOLLSTAENDIG  = keine Abschlusszeile (Stromausfall, Karte gezogen, Aufnahme laeuft noch,
                    oder Firmware aelter als 10.12.2026) -> Vollstaendigkeit nicht belegt
"""
import sys
import collections


def pruefe(path):
    n = bad = back = 0
    first = last = prev = None
    gaps = []
    per_s = collections.Counter()
    header = None
    start_kommentar = None
    verlust = []            # (Zeilennummer, Text)
    uhr_nachtrag = []       # (Zeilennummer, Text) "# Uhrzeit ... (NTP) bei time_s=..."
    ende = None
    with open(path, 'r', encoding='utf-8', errors='replace') as f:
        for nr, line in enumerate(f, 1):
            line = line.rstrip('\r\n')
            if line.startswith('#'):
                if line.startswith('# VERLUST:'):
                    verlust.append((nr, line))
                elif line.startswith('# Ende:'):
                    ende = line
                elif line.startswith('# Uhrzeit ') and start_kommentar is not None:
                    uhr_nachtrag.append((nr, line))   # 11.12.2026: nachgereichte NTP-Uhrzeit (kein Verlust)
                elif start_kommentar is None:
                    start_kommentar = line
                else:
                    verlust.append((nr, 'UNBEKANNTER KOMMENTAR: ' + line[:80]))
                continue
            if header is None:
                header = line
                if not line[:1].isdigit():
                    continue
            p = line.split(';')
            if len(p) != 5:
                bad += 1
                continue
            try:
                t = float(p[0])
                dlc = int(p[3])
            except ValueError:
                bad += 1
                continue
            if p[4] != '' and len(p[4].replace(' ', '')) != 2 * dlc:
                bad += 1
            n += 1
            if first is None:
                first = t
            if prev is not None:
                dt = t - prev
                if dt < 0:
                    back += 1
                elif dt > 0.012:
                    gaps.append((dt, t))
            prev = last = t
            per_s[int(t)] += 1

    print(f"=== {path}")
    print(f"Start:  {start_kommentar!r}")
    for nr, txt in uhr_nachtrag:
        print(f"Uhrzeit nachgereicht (Zeile {nr}): {txt!r}")
    if len(uhr_nachtrag) > 1:
        verlust.append((0, f'UNERWARTET: {len(uhr_nachtrag)} Uhrzeit-Nachtraege (erwartet hoechstens 1)'))
    print(f"Kopf:   {header!r}")
    print(f"Zeilen: {n}, kaputt: {bad}, Zeit rueckwaerts: {back}")
    if n >= 2:
        dur = last - first
        print(f"Dauer:  {dur:.1f} s = {dur / 3600:.2f} h  (t {first:.3f} .. {last:.3f})")
        rates = [per_s[s] for s in range(int(first) + 1, int(last))]
        if rates and dur > 0:
            print(f"Rate:   Mittel {n / dur:.1f}/s, volle Sekunden min {min(rates)} max {max(rates)}")
    print(f"Luecken >12 ms: {len(gaps)}" + ("  (Hinweis - kann auch Busruhe sein)" if gaps else ""))
    for dt, t in sorted(gaps, reverse=True)[:5]:
        print(f"  {dt * 1000:.1f} ms bei t={t:.3f}")
    print(f"VERLUST-Vermerke: {len(verlust)}")
    for nr, txt in verlust[:20]:
        print(f"  Zeile {nr}: {txt}")
    if len(verlust) > 20:
        print(f"  ... {len(verlust) - 20} weitere")
    print(f"Abschluss: {ende!r}")

    if ende is None:
        urteil = "UNVOLLSTAENDIG (keine Abschlusszeile - Vollstaendigkeit nicht belegt)"
    elif verlust or bad or back or 'VERLUSTE: keine' not in ende:
        urteil = "VERLUSTE / FEHLER - Stellen siehe oben"
    else:
        urteil = "LUECKENLOS"
    print(f"URTEIL: {urteil}")
    return urteil == "LUECKENLOS"


if __name__ == '__main__':
    if len(sys.argv) < 2:
        print(__doc__)
        sys.exit(2)
    alle_ok = all([pruefe(p) for p in sys.argv[1:]])
    sys.exit(0 if alle_ok else 1)
