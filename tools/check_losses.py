"""Loss check: is EVERY data loss in the recording marked, and is every marker correct?
Prints NO CAN content (only times, counters, marker texts).

Usage:  python check_losses.py F:\\C0_0001.CSV [F:\\E0_0001.CSV ...]
        python check_losses.py F:\\C1_0001.CSV --modes-from F:\\C0_0001.CSV   (dual test, same bus)

Basis: the bus is periodic (~917 frames/s here). Losing N frames leaves a time gap of roughly N/rate.
Natural spacing stays below ~14 ms (timestamp jitter), so a GAP is only counted above 20 ms (~18 frames).
Smaller losses are only found by counting frames per second (shortfall in one second).

Matching:
  queue "N frames dropped directly before this line": gap directly before the line, N fits the gap
  SD buffer "N lines dropped ..., time_s=A to B":      gap directly before the line, contains A..B, N fits
  chip FIFO "gap within the next 28 lines":            gap within the following <= 29 lines
  Every gap > 20 ms must be explained by a marker (otherwise UNDETECTED LOSS = worst case).
  Every marker must have a gap (otherwise FALSE ALARM), except for very small N.
  Closing line: line count and loss totals must match the markers (REC files only).
  Active mode switch "# MODE: ..." (firmware from 15.12.2026): a gap directly before it is explained by the
  switch (the controller is re-initialised for a few ms; a single ECU without ACK repeats its frame or goes
  silent until the tracer ACKs again). It is listed separately, not counted as a loss. The same applies to a
  gap of up to 250 ms within the first 5 lines after "active mode on" (the ECU delivers its pending frame,
  then may stay quiet before it resumes its schedule). The seconds around a
  switch are left out of the frames-per-second count (the ECU timing shifts across the second boundary).
  While active mode is OFF there is no expected rate (without ACK the sender floods or goes silent): these
  seconds are left out of the frames-per-second count and out of the median rate.
  --modes-from PARTNER.CSV (dual-channel test, BOTH channels on the SAME bus): take the active mode switches
  from the partner file (the recording of the channel that switched). The file of the listening channel has
  no "# MODE:" lines - its chip never switches - but it sees the same bus pauses. A gap of this file is
  explained if it lies completely (+-5 ms) inside a pause of the partner that ends at a switch: the same bus
  was quiet on both channels. Here such a pause may be split into pieces: the keep-alive frames the partner
  sends after switching on are only received by THIS chip, while the ECU may stay quiet a little longer.
  Each switch is also placed at the first line at or after (switch time - 5 ms) for the rate checks.
  Do not use it for channels on different buses: there a switch on one bus explains nothing on the other.
Also: cycle of the loss test firmware (can_vt.h, 60 s: SD at 10 s, queue at 30 s, FIFO at 45 s) ->
markers outside these phases are reported as "not injected" (real losses, not an error).

Reads recordings with English comment lines (firmware from 14.12.2026) and with the older German ones.
"""
import re
import sys
import bisect
import statistics
import collections

GAP = 0.020             # s
FIFO_DEPTH = 28
MODE_SETTLE_S = 0.050   # s after an active mode switch: sender may still be resuming its schedule
RESUME_LINES = 5        # gap within this many lines after "active mode on": ECU resuming after a flood ...
RESUME_MAX_S = 0.250    # ... explained up to this length (measured: ~120 ms)
PARTNER_TOL_S = 0.005   # --modes-from: tolerance between the partner file and this file (two chips)
# English (from 14.12.2026) | German (before)
RE_Q = re.compile(r'# (?:LOSS: (\d+) frames dropped directly before this line'
                  r'|VERLUST: (\d+) Frames direkt vor dieser Zeile)')
RE_SD = re.compile(r'# (?:LOSS: (\d+) lines dropped \(SD buffer full\), time_s=([\d.]+) to ([\d.]+)'
                   r'|VERLUST: (\d+) Zeilen verworfen \(SD-Puffer voll\), time_s=([\d.]+) bis ([\d.]+))')
RE_HW = re.compile(r'# (?:LOSS: CAN chip FIFO overflow|VERLUST: CAN-Chip-FIFO uebergelaufen)')
RE_END = re.compile(r'# (?:End|Ende): .*?, (\d+) (?:lines since REC start, LOSSES|Zeilen seit REC-Start, VERLUSTE): (.*)$')
RE_END_SUM = re.compile(r'(?:CAN FIFO overflows (\d+), queue (\d+) frames, SD buffer (\d+) lines'
                        r'|CAN-FIFO-Ueberlaeufe (\d+), Warteschlange (\d+) Frames, SD-Puffer (\d+) Zeilen)')
ABORTED = ('# ABORTED', '# ABGEBROCHEN')
MODE = '# MODE:'
TIME = ('# Time ', '# Uhrzeit ')


def groups(m):
    """Values of the matching alternative (the other alternative's groups are None)."""
    return [g for g in m.groups() if g is not None]


def phase(t):
    """Phase of the test cycle (can_vt.h): expected loss path at time t."""
    s = t % 60
    if 9.5 <= s <= 16:
        return 'SD'
    if 29.5 <= s <= 32:
        return 'Q'
    if 44.5 <= s <= 46.5:
        return 'HW'
    return None


def read_switches(path):
    """Active mode switches of a recording: [(time of the last data line before '# MODE:' (None at the start),
    time of the first data line after it, 'on'/'off')]."""
    out, pend, last = [], None, None
    with open(path, 'r', encoding='utf-8', errors='replace') as f:
        for line in f:
            if line.startswith(MODE):
                pend = 'on' if 'active mode on' in line else 'off'
                continue
            if not line[:1].isdigit():
                continue
            try:
                t = float(line.split(';', 1)[0])
            except ValueError:
                continue
            if pend:
                out.append((last, t, pend))
                pend = None
            last = t
    return out


def check(path, partner=None):
    ts = []                         # time of each data line
    marks = collections.defaultdict(list)   # data line index -> [(kind, N, A, B)]
    unknown = []
    modes = {}                      # data line index directly after a "# MODE:" line -> 'on' / 'off'
    time_added = 0
    end = None
    aborted = None
    head = None
    bad = 0
    with open(path, 'r', encoding='utf-8', errors='replace') as f:
        for line in f:
            line = line.rstrip('\r\n')
            if line.startswith('#'):
                i = len(ts)
                m = RE_Q.match(line)
                if m:
                    marks[i].append(('Q', int(groups(m)[0]), None, None)); continue
                m = RE_SD.match(line)
                if m:
                    g = groups(m)
                    marks[i].append(('SD', int(g[0]), float(g[1]), float(g[2]))); continue
                if RE_HW.match(line):
                    marks[i].append(('HW', None, None, None)); continue
                if line.startswith(MODE):
                    modes[i] = 'on' if 'active mode on' in line else 'off'; continue
                if line.startswith('# FLOOD TEST:'):
                    continue                # measurement line of the flood test firmware (check_trace.py)
                if line.startswith(('# End:', '# Ende:')):
                    end = line; continue
                if line.startswith(ABORTED):
                    aborted = line; continue
                if line.startswith(TIME) and head is not None:
                    time_added += 1; continue         # wall-clock time added later via NTP (not a loss)
                if head is None:
                    head = line; continue
                unknown.append(line[:80]); continue
            if not line[:1].isdigit():
                continue                    # column header
            p = line.split(';', 1)
            try:
                ts.append(float(p[0]))
            except ValueError:
                bad += 1

    n = len(ts)
    print(f"=== {path}")
    # do NOT print the header (an EVT header contains signal names) - only the file type
    kind = ('EVT' if head and head.startswith('# Event') else
            'REC LOSS TEST' if head and ('LOSS TEST' in head or 'VERLUST-TEST' in head) else 'REC' if head else '?')
    if head and ('EVT TEST Start' in head or 'EVT-TEST Start' in head):
        kind = kind.replace('REC', 'REC EVT TEST', 1)
    print(f"File type: {kind}" + (f", time added: {time_added}x" if time_added else ""))
    if time_added > 1:
        unknown.append(f"{time_added} time lines added (expected at most 1)")
    if n < 100:
        print("too few lines"); return False
    dt = [ts[i] - ts[i - 1] for i in range(1, n)]          # dt[i-1] = spacing before line i
    back = sum(1 for d in dt if d < 0)
    partner_gaps = set()            # --modes-from: gaps inside a partner pause that ends at a switch
    if partner:
        # switches of the partner channel (same bus) placed at the matching line of this file
        placed = 0
        for t_prev, t, st in partner:
            i = bisect.bisect_left(ts, t - PARTNER_TOL_S)
            if i <= 0 or i >= n:
                continue
            k1 = min(bisect.bisect_right(ts, t + PARTNER_TOL_S) + 1, n)
            if not any(k in modes for k in range(i, k1)):    # (this file may have its own "# MODE:" line there)
                modes[i] = st
                placed += 1
            # partner pause before this switch: gaps of this file lying completely inside it are the same pause
            if t_prev is not None and t - t_prev > GAP:
                j0 = max(1, bisect.bisect_left(ts, t_prev - PARTNER_TOL_S) + 1)
                j1 = bisect.bisect_right(ts, t + PARTNER_TOL_S)
                for j in range(j0, min(j1, n)):
                    if dt[j - 1] > GAP and ts[j - 1] >= t_prev - PARTNER_TOL_S:
                        partner_gaps.add(j)
        print(f"Active mode switches taken from the partner file: {placed} of {len(partner)}")
    per_s = collections.Counter(int(t) for t in ts)
    # seconds with active mode OFF (no expected rate). Before the first MODE line the state is the opposite
    # of that line; without MODE lines nothing is excluded.
    off_secs = set()
    if modes:
        idx = sorted(modes)
        state = 'off' if modes[idx[0]] == 'on' else 'on'
        bounds = [0] + idx + [n]
        for k in range(len(bounds) - 1):
            a, b = bounds[k], bounds[k + 1]
            if k > 0:
                state = modes[a]
            if state == 'off' and a < b:
                off_secs.update(range(int(ts[a]), int(ts[b - 1]) + 1))
    full = [per_s[s] for s in range(int(ts[0]) + 1, int(ts[-1])) if s not in off_secs]
    rate = statistics.median(full) if full else 917
    print(f"Data lines {n}, broken {bad}, backwards {back}, length {ts[-1] - ts[0]:.0f} s, rate (median) {rate}/s")

    gaps = {i: dt[i - 1] for i in range(1, n) if dt[i - 1] > GAP}   # index of the line AFTER the gap
    explained = set()
    errors = []
    notes = []
    small = []                      # small losses without a visible gap (a flood can produce thousands)
    count = collections.Counter()
    total = collections.Counter()
    not_injected = collections.Counter()

    def fits(N, d):
        expected = d * rate - 1                 # frames lost in a gap of length d (roughly)
        return abs(N - expected) <= 12 + 0.06 * N, expected

    for i in sorted(marks):
        group = marks[i]
        t_ref = ts[i] if i < n else ts[-1]
        for k, N, A, B in group:
            count[k] += 1
            if N:
                total[k] += N
            if phase(t_ref) != k:
                not_injected[k] += 1
        # queue and SD markers at the same position together against the gap directly before
        N_before = sum(N for k, N, A, B in group if k in ('Q', 'SD'))
        if N_before:
            if i == 0 or i >= n:
                notes.append(f"marker at the file edge (line {i}), cannot be checked")
            else:
                d = dt[i - 1]
                ok, exp = fits(N_before, d)
                for k, N, A, B in group:
                    if k == 'SD' and not (ts[i - 1] < A <= B < ts[i]):
                        errors.append(f"SD marker t={t_ref:.3f}: range {A:.6f}..{B:.6f} is not inside the "
                                      f"gap {ts[i - 1]:.6f}..{ts[i]:.6f}")
                if i in gaps:
                    explained.add(i)
                    if not ok and i in modes and N_before < exp:
                        # the gap contains an active mode switch: the sender may have been silent there
                        # (e.g. gave up repeating without ACK), so the gap length is no measure of the loss
                        notes.append(f"marker t={t_ref:.3f} at an active mode switch: {N_before} frames marked, "
                                     f"gap {d * 1000:.1f} ms (bus may have been quiet, not comparable)")
                    elif not ok:
                        errors.append(f"marker t={t_ref:.3f}: {N_before} frames marked, gap {d * 1000:.1f} ms "
                                      f"(~{exp:.0f} frames expected)")
                elif N_before >= 20:
                    errors.append(f"FALSE ALARM t={t_ref:.3f}: {N_before} frames marked, but no gap "
                                  f"(spacing {d * 1000:.1f} ms)")
                else:
                    small.append(f"small loss t={t_ref:.3f}: {N_before} frames, spacing {d * 1000:.1f} ms")
        if any(k == 'HW' for k, N, A, B in group):
            # include the gap directly BEFORE the marker (j = i): with software timestamps the frames waiting
            # in the FIFO only get their time when read -> gap before the block, block compressed.
            cand = [j for j in range(max(i, 1), min(i + FIFO_DEPTH + 2, n)) if j in gaps]
            # follow-up marker of the same overflow (RXOVIF set again while the FIFO was still full)
            follow = any(any(a == 'HW' for a, *_ in marks[k]) for k in range(max(0, i - FIFO_DEPTH - 1), i))
            if cand:
                explained.update(cand[:1])
            elif follow:
                notes.append(f"FIFO follow-up marker t={t_ref:.3f} (same overflow, FIFO was still full)")
            else:
                notes.append(f"FIFO marker t={t_ref:.3f}: no gap > {GAP * 1000:.0f} ms in the "
                             f"following {FIFO_DEPTH + 1} lines (loss possibly small)")

    mode_gaps = sorted(i for i in modes if i in gaps and i not in explained)
    explained.update(mode_gaps)
    pause_gaps = sorted(i for i in partner_gaps if i in gaps and i not in explained)
    explained.update(pause_gaps)
    # After a flood ends (active mode on, the tracer ACKs again) a single ECU delivers its pending frame and
    # may then stay quiet for a while before it resumes its schedule (flood tests 16./17.12.2026: about
    # 120 ms, 2 of ~200 switches, chip FIFO and queue without loss). A gap within the first few lines after
    # such a switch is explained by that, as long as it stays below RESUME_MAX_S.
    resume_gaps = sorted(i for i in gaps if i not in explained and gaps[i] <= RESUME_MAX_S
                         and any(modes.get(j) == 'on' for j in range(max(0, i - RESUME_LINES), i)))
    explained.update(resume_gaps)
    unexplained = sorted(set(gaps) - explained)
    for i in unexplained:
        errors.append(f"UNDETECTED LOSS: gap {gaps[i] * 1000:.1f} ms at t={ts[i]:.3f} without marker")

    # frames per second: shortfall without a marker nearby / outside explained gaps
    mark_t = [ts[min(i, n - 1)] for i in marks]
    covered = set()
    for i in explained:
        covered.update(range(int(ts[i - 1]), int(ts[i]) + 1))
    # around an active mode switch the ECU timing shifts (frames move across the second boundary).
    # After a flood ends (active mode on again) a sender may need a few ms to resume its schedule and skip
    # one cycle; if the switch is just before a second boundary, that shortfall lands in the next second
    # (flood test 16.12.2026: switch 0.7 ms before the boundary, one 10 ms burst = 9 frames missing,
    # although the controller had already received the next frame) -> MODE_SETTLE_S after the switch.
    for i in modes:
        if 0 < i < n:
            covered.update(range(int(ts[i - 1]), int(ts[i] + MODE_SETTLE_S) + 1))
    for s in range(int(ts[0]) + 1, int(ts[-1])):
        if s in covered or s in off_secs:
            continue
        if per_s[s] < rate - 6 and not any(s - 1 <= t <= s + 2 for t in mark_t):
            errors.append(f"second {s}: only {per_s[s]} frames (median {rate}) without marker")

    print(f"Gaps > {GAP * 1000:.0f} ms: {len(gaps)}, explained {len(gaps) - len(unexplained)}"
          + (f" (of these at an active mode switch: {len(mode_gaps)})" if mode_gaps else "")
          + (f" (inside a pause of the partner file: {len(pause_gaps)})" if pause_gaps else "")
          + (f" (ECU resuming after active mode on: {len(resume_gaps)})" if resume_gaps else ""))
    if modes:
        print(f"Active mode switched: {len(modes)}x (# MODE: lines)")
    print(f"Markers: SD buffer {count['SD']} ({total['SD']} lines), queue {count['Q']} "
          f"({total['Q']} frames), chip FIFO {count['HW']}")
    if sum(not_injected.values()) and kind.startswith('REC LOSS TEST'):
        print(f"  outside the test phases (real, not injected losses): {dict(not_injected)}")

    if end:
        m = RE_END.match(end)
        if not m:
            errors.append(f"closing line not readable: {end[:100]!r}")
        else:
            print(f"Closing line: {m.group(1)} lines, LOSSES: {m.group(2)}")
            if int(m.group(1)) != n:
                notes.append(f"line count closing line {m.group(1)} != file {n} (normal with several files "
                             f"per REC: the closing line counts since REC start)")
            s2 = RE_END_SUM.search(m.group(2))
            if s2:
                ovf, q, sd = map(int, groups(s2))
                if (ovf, q, sd) != (count['HW'], total['Q'], total['SD']):
                    notes.append(f"totals closing line (FIFO {ovf}, queue {q}, SD {sd}) != markers in this file "
                                 f"(FIFO {count['HW']}, queue {total['Q']}, SD {total['SD']}) - normal with "
                                 f"several files per REC")
                else:
                    print("Closing totals = sum of markers: OK")
            elif count:
                errors.append("closing line reports no losses, but the file has markers")
    elif aborted:
        notes.append(f"EVT aborted: {aborted[:80]}")
    else:
        notes.append("no closing line (EVT file, or recording not stopped cleanly)")
    for u in unknown[:5]:
        notes.append(f"unknown comment: {u}")
    if bad or back:
        errors.append(f"{bad} broken lines, {back} times backwards")

    for h in notes[:15]:
        print("  Note:", h)
    if small:
        print(f"  Note: {len(small)} small losses (< 20 frames, no gap > {GAP * 1000:.0f} ms), first ones:")
        for h in small[:3]:
            print("    ", h)
    for e in errors[:30]:
        print("  ERROR:", e)
    if len(errors) > 30:
        print(f"  ... {len(errors) - 30} more errors")
    verdict = "PASSED (every loss marked, every marker confirmed)" if not errors else "FAILED"
    print("VERDICT:", verdict)
    return not errors


if __name__ == '__main__':
    args = sys.argv[1:]
    partner = None
    if '--modes-from' in args:
        k = args.index('--modes-from')
        if k + 1 >= len(args):
            print(__doc__)
            sys.exit(2)
        partner = read_switches(args[k + 1])
        print(f"Partner file {args[k + 1]}: {len(partner)} active mode switches")
        del args[k:k + 2]
    if not args:
        print(__doc__)
        sys.exit(2)
    ok = all([check(p, partner) for p in args])
    sys.exit(0 if ok else 1)
