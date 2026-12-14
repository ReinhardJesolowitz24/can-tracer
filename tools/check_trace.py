"""Checks a CAN tracer recording (CAN_nnnn.CSV) for completeness. Prints NO CAN content.

Usage:  python check_trace.py F:\\CAN_0025.CSV [more files ...]

Reports: lines, broken lines, time going backwards, rate, gaps > 12 ms, the loss markers written by
the firmware ("# LOSS: ...") and the closing line ("# End: ..., LOSSES: ...").
Verdict:
  COMPLETE    = closing line "LOSSES: none", no loss markers, no broken lines
  LOSSES      = the firmware recorded losses (positions are listed)
  UNVERIFIED  = no closing line (power cut, card pulled, recording still running, or firmware older
                than 10.12.2026) -> completeness not proven

Reads recordings with English comment lines (firmware from 14.12.2026) and with the older German ones.
"""
import sys
import collections

# comment line prefixes: (English, German before 14.12.2026)
LOSS = ('# LOSS:', '# VERLUST:')
END = ('# End:', '# Ende:')
TIME = ('# Time ', '# Uhrzeit ')
NO_LOSSES = ('LOSSES: none', 'VERLUSTE: keine')


def check(path):
    n = bad = back = 0
    first = last = prev = None
    gaps = []
    per_s = collections.Counter()
    header = None
    start_comment = None
    losses = []             # (line number, text)
    time_added = []         # (line number, text) "# Time ... (NTP) at time_s=..."
    end = None
    with open(path, 'r', encoding='utf-8', errors='replace') as f:
        for nr, line in enumerate(f, 1):
            line = line.rstrip('\r\n')
            if line.startswith('#'):
                if line.startswith(LOSS):
                    losses.append((nr, line))
                elif line.startswith(END):
                    end = line
                elif line.startswith(TIME) and start_comment is not None:
                    time_added.append((nr, line))     # wall-clock time added later via NTP (not a loss)
                elif start_comment is None:
                    start_comment = line
                else:
                    losses.append((nr, 'UNKNOWN COMMENT: ' + line[:80]))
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
    print(f"Start:  {start_comment!r}")
    for nr, txt in time_added:
        print(f"Time added (line {nr}): {txt!r}")
    if len(time_added) > 1:
        losses.append((0, f'UNEXPECTED: {len(time_added)} time lines added (expected at most 1)'))
    print(f"Header: {header!r}")
    print(f"Lines:  {n}, broken: {bad}, time backwards: {back}")
    if n >= 2:
        dur = last - first
        print(f"Length: {dur:.1f} s = {dur / 3600:.2f} h  (t {first:.3f} .. {last:.3f})")
        rates = [per_s[s] for s in range(int(first) + 1, int(last))]
        if rates and dur > 0:
            print(f"Rate:   mean {n / dur:.1f}/s, full seconds min {min(rates)} max {max(rates)}")
    print(f"Gaps > 12 ms: {len(gaps)}" + ("  (note - can also be a quiet bus)" if gaps else ""))
    for dt, t in sorted(gaps, reverse=True)[:5]:
        print(f"  {dt * 1000:.1f} ms at t={t:.3f}")
    print(f"Loss markers: {len(losses)}")
    for nr, txt in losses[:20]:
        print(f"  line {nr}: {txt}")
    if len(losses) > 20:
        print(f"  ... {len(losses) - 20} more")
    print(f"Closing line: {end!r}")

    if end is None:
        verdict = "UNVERIFIED (no closing line - completeness not proven)"
    elif losses or bad or back or not any(s in end for s in NO_LOSSES):
        verdict = "LOSSES / ERRORS - see positions above"
    else:
        verdict = "COMPLETE"
    print(f"VERDICT: {verdict}")
    return verdict == "COMPLETE"


if __name__ == '__main__':
    if len(sys.argv) < 2:
        print(__doc__)
        sys.exit(2)
    all_ok = all([check(p) for p in sys.argv[1:]])
    sys.exit(0 if all_ok else 1)
