"""Physical plausibility of the timestamps in a recording (for hardware timestamps). No CAN content.

Usage:  python check_timestamps.py F:\\CAN_0001.CSV [--bitrate 500000]

Physics: timestamp = start of frame (SOF). The next frame can start at the earliest when the previous
one has ended: Classic frame without stuffing = 44 bits (11-bit ID) or 64 bits (29-bit ID) + 8 per
data byte, plus 3 bits interframe space. A shorter spacing is a timestamp error.
  Measurement 11.12.2026 (same bus, ~20 min each): software timestamps ~93 000 violations (up to 60 us),
  hardware timestamps 11 (up to 6 us, correction step of the alignment -> spread evenly since then).
CAN FD frames (fmt not STD/EXT) are only checked against the lower limit of 47 bits.
"""
import sys
import collections

if len(sys.argv) < 2:
    print(__doc__)
    sys.exit(2)
path = sys.argv[1]
bitrate = 500000
if '--bitrate' in sys.argv:
    bitrate = int(sys.argv[sys.argv.index('--bitrate') + 1])

prev = None
prev_bits = None
dts = []
violations = 0
violation_max = 0.0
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
                violations += 1
                violation_max = max(violation_max, (need - d) * 1e6)
        prev, prev_bits = t, bits
        n += 1

if not dts:
    print(f"=== {path}\ntoo few lines")
    sys.exit(1)
dts_sorted = sorted(dts)
def q(p):
    return dts_sorted[min(len(dts_sorted) - 1, int(p * len(dts_sorted)))] * 1000
back = sum(1 for d in dts if d < 0)
large = [d for d in dts if d > 0.012]
print(f"=== {path}")
print(f"Lines {n}; spacing ms: min {q(0):.3f}  1% {q(0.01):.3f}  50% {q(0.5):.3f}  99% {q(0.99):.3f}  "
      f"max {q(1.0):.1f}")
print(f"shorter than the previous frame lasts ({bitrate // 1000} kbit/s): {violations}"
      + (f" (up to {violation_max:.0f} us)" if violations else ""))
print(f"backwards: {back}")
print(f"spacing > 12 ms: {len(large)}" + (f" (largest {max(large) * 1000:.1f} ms)" if large else ""))
hist = collections.Counter(round(d * 1e4) / 10 for d in dts if d < 0.001)   # 0.1 ms classes below 1 ms
print("Distribution < 1 ms (0.1 ms classes):", dict(sorted(hist.items())))
ok = violations == 0 and back == 0
print("VERDICT:", "PHYSICALLY PLAUSIBLE" if ok else "TIMESTAMP ERRORS")
sys.exit(0 if ok else 1)
