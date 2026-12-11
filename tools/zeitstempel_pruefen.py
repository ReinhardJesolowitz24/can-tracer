"""Zeitstempel-Plausibilitaet eines Traces (10./11.12.2026, fuer Hardware-Zeitstempel). Keine CAN-Inhalte.

Aufruf:  python zeitstempel_pruefen.py F:\\CAN_0001.CSV [--bitrate 500000]

Physik: Zeitstempel = Frame-Anfang (SOF). Der naechste Frame kann fruehestens beginnen, wenn der vorige
vorbei ist: Classic-Frame ohne Stuffing = 44 Bit (11-Bit-ID) bzw. 64 Bit (29-Bit-ID) + 8 je Datenbyte,
plus 3 Bit Pause. Ein kuerzerer Abstand ist ein Zeitstempelfehler.
  Messung 11.12.2026 (gleicher Bus, je ~20 min): Software-Zeitstempel ~93 000 Verstoesse (bis 60 us),
  Hardware-Zeitstempel 11 (bis 6 us, Korrektursprung des Abgleichs -> seitdem stetig verteilt).
CAN-FD-Frames (fmt nicht STD/EXT) werden nur gegen die Untergrenze 47 Bit geprueft.
"""
import sys
import collections

path = sys.argv[1]
bitrate = 500000
if '--bitrate' in sys.argv:
    bitrate = int(sys.argv[sys.argv.index('--bitrate') + 1])

prev = None
prev_bits = None
dts = []
verstoss = 0
verstoss_max = 0.0
n = 0
with open(path, encoding='utf-8', errors='replace') as f:
    for line in f:
        if not line[:1].isdigit():
            continue
        p = line.split(';', 4)
        t = float(p[0])
        fmt = p[2].strip().upper()
        try:
            dlc = int(p[3])
        except ValueError:
            dlc = 0
        if fmt == 'STD':
            bits = 44 + 8 * dlc + 3
        elif fmt == 'EXT':
            bits = 64 + 8 * dlc + 3
        else:
            bits = 47
        if prev is not None:
            d = t - prev
            dts.append(d)
            need = prev_bits / bitrate
            if d < need - 1e-6:
                verstoss += 1
                verstoss_max = max(verstoss_max, (need - d) * 1e6)
        prev, prev_bits = t, bits
        n += 1

dts_sorted = sorted(dts)
def q(p):
    return dts_sorted[min(len(dts_sorted) - 1, int(p * len(dts_sorted)))] * 1000
rueck = sum(1 for d in dts if d < 0)
gross = [d for d in dts if d > 0.012]
print(f"=== {path}")
print(f"Zeilen {n}; Abstaende ms: min {q(0):.3f}  1% {q(0.01):.3f}  50% {q(0.5):.3f}  99% {q(0.99):.3f}  "
      f"max {q(1.0):.1f}")
print(f"kuerzer als der vorige Frame dauert ({bitrate // 1000} kbit/s): {verstoss}"
      + (f" (bis {verstoss_max:.0f} us)" if verstoss else ""))
print(f"rueckwaerts: {rueck}")
print(f"Abstaende > 12 ms: {len(gross)}" + (f" (groesster {max(gross) * 1000:.1f} ms)" if gross else ""))
hist = collections.Counter(round(d * 1e4) / 10 for d in dts if d < 0.001)   # 0,1-ms-Klassen unter 1 ms
print("Verteilung < 1 ms (0,1-ms-Klassen):", dict(sorted(hist.items())))
print("URTEIL:", "PHYSIKALISCH PLAUSIBEL" if verstoss == 0 and rueck == 0 else "ZEITSTEMPELFEHLER")
