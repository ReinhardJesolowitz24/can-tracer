#!/usr/bin/env python3
"""Generate docs/wiring.svg: wiring between the Waveshare ESP32-P4-WIFI6-Touch-LCD-7B display board
and the Waveshare 2-CH CAN FD HAT.

Usage (from the repository root):
    python tools/make_wiring_svg.py [--out docs/wiring.svg] [--firmware main/mcp2518fd.c]

If you wire differently: edit WIRES below and the pin table s_pins in main/mcp2518fd.c.
Before writing, the script checks that the SPI and interrupt wires in WIRES match s_pins
in the firmware and stops with an error if they do not, so drawing and code cannot drift apart.
Only the Python standard library is needed.
"""
import argparse, os, re, sys

# ---------------------------------------------------------------------------------------------
# Connectors of the display board, pin labels as printed on the PCB (in order along the connector).
# A suffix "#n" makes a repeated label unique (e.g. a second GND); it is not drawn.
CONNECTORS = [
    ('can', 'CAN connector', 'PH2.0 4-pin', ['5V', 'GND', 'H', 'L']),
    ('r', 'Header', 'BAT … IO52', ['BAT', 'GND', '3V3', 'VO4', 'GND#2', 'IO46', 'IO47', 'IO48',
                                   'IO49', 'IO50', 'IO51', 'IO52']),
    ('l', 'Header', '3V3 … IO36', ['3V3', 'GND#3', 'IO2', 'IO3', 'IO4', 'IO5', 'IO28', 'IO29',
                                   'IO30', 'IO31', 'IO34', 'IO36']),
]
# Yellow 12-pin header of the HAT, top to bottom as printed.
HAT = ['INT_1', 'CE_1', 'SCLK_1', 'MOSI_1', 'MISO_1', 'INT_0', 'CE_0', 'SCLK_0', 'MOSI_0', 'MISO_0',
       'GND', '5V']
# The wires: (display connector, display pin label) -> HAT pin.
WIRES = [
    (('can', '5V'), '5V'), (('r', 'GND'), 'GND'),
    (('r', 'IO51'), 'SCLK_0'), (('r', 'IO52'), 'MOSI_0'), (('r', 'IO50'), 'MISO_0'),
    (('r', 'IO49'), 'CE_0'), (('l', 'IO34'), 'INT_0'),
    (('l', 'IO28'), 'SCLK_1'), (('l', 'IO29'), 'MOSI_1'), (('l', 'IO30'), 'MISO_1'),
    (('l', 'IO31'), 'CE_1'), (('l', 'IO5'), 'INT_1'),
]
# Hints next to unused display pins.
NOTES = [
    ('can', 'GND', 'do not connect (would bypass the isolation) →'),
    ('can', 'H', 'do not connect →'),
    ('can', 'L', 'do not connect →'),
    ('r', 'BAT', 'insulate the wire end →'),
    ('r', '3V3', 'insulate the wire end →'),
    ('r', 'VO4', 'insulate the wire end →'),
    ('r', 'IO47', 'IO46–48: no SPI output on this board →'),
    ('l', 'IO36', '1 kHz test signal of the firmware →'),
]
# ---------------------------------------------------------------------------------------------

C0, C1, PWR, GND, OFF = '#1f63c6', '#16884a', '#d62828', '#222222', '#9a9a9a'
W, H = 1320, 920


def check_firmware(path):
    """Compare WIRES with s_pins in the firmware: channel n = n-th entry of s_pins."""
    src = open(path, encoding='utf-8', errors='replace').read()
    rows = re.findall(r'\{\s*\.sclk\s*=\s*(\d+),\s*\.mosi\s*=\s*(\d+),\s*\.miso\s*=\s*(\d+),'
                      r'\s*\.cs\s*=\s*(\d+),\s*\.irq\s*=\s*(\d+)\s*\}', src)
    if not rows:
        sys.exit(f'error: no s_pins table found in {path}')
    names = ('SCLK', 'MOSI', 'MISO', 'CE', 'INT')
    fw = {f'{n}_{ch}': int(v) for ch, row in enumerate(rows) for n, v in zip(names, row)}
    drawn = {hat: int(lab[2:]) for (_, lab), hat in WIRES if lab.startswith('IO')}
    errors = [f'{k}: drawing IO{drawn.get(k)} / firmware IO{fw.get(k)}'
              for k in sorted(set(fw) | set(drawn)) if fw.get(k) != drawn.get(k)]
    if errors:
        sys.exit('error: WIRES does not match s_pins in the firmware:\n  ' + '\n  '.join(errors))
    print(f'checked against {path}: {len(fw)} signals match')


def build_svg():
    o = []

    def t(x, y, s, size=13, anchor='start', weight='normal', fill='#222', italic=False):
        st = ' font-style="italic"' if italic else ''
        o.append(f'<text x="{x}" y="{y}" font-size="{size}" text-anchor="{anchor}" '
                 f'font-weight="{weight}" fill="{fill}"{st}>{s}</text>')

    def rect(x, y, w, h, fill, stroke='#444', rx=6, sw=1.5, dash=None):
        d = f' stroke-dasharray="{dash}"' if dash else ''
        o.append(f'<rect x="{x}" y="{y}" width="{w}" height="{h}" rx="{rx}" fill="{fill}" '
                 f'stroke="{stroke}" stroke-width="{sw}"{d}/>')

    used = {}
    for (key, lab), _ in WIRES:
        used.setdefault(key, set()).add(lab)

    # ---- display board: connectors in one column ----
    STEP, DX = 21, 420
    rows = {}

    def connector(title, sub, y0, labels, key):
        h = len(labels) * STEP + 12
        rect(DX - 92, y0, 100, h, '#f3efe6', '#8a7f6a', 4)
        t(DX - 92, y0 - 8, title + '  <tspan font-weight="normal" fill="#555" font-size="11">'
          + sub + '</tspan>', 13, 'start', 'bold')
        for i, lab in enumerate(labels):
            y = y0 + 6 + STEP * i + STEP / 2
            o.append(f'<circle cx="{DX}" cy="{y}" r="4.2" fill="#c9b98f" stroke="#6b5f45"/>')
            on = lab in used.get(key, ())
            t(DX - 10, y + 4.5, lab.split('#')[0], 12, 'end', 'bold' if on else 'normal',
              '#222' if on else OFF)
            rows[(key, lab)] = (DX, y)
        return y0 + h

    rect(18, 58, 420, 830, '#fbfaf7', '#b5aa92', 10, 1.2, '6 4')
    t(30, 82, 'ESP32-P4-WIFI6-Touch-LCD-7B', 14, 'start', 'bold')
    t(30, 99, 'connectors on the back of the display board', 11, fill='#555')
    y = 140
    for i, (key, title, sub, labels) in enumerate(CONNECTORS):
        y = connector(title, sub, y if i == 0 else y + 46, labels, key)

    # ---- HAT yellow header ----
    HX, HY0, HSTEP = 860, 160, 46
    rect(HX - 14, HY0 - 70, 440, 12 * HSTEP + 100, '#eef3fb', '#7f93b5', 10, 1.2, '6 4')
    t(HX - 2, HY0 - 46, 'Waveshare 2-CH CAN FD HAT', 14, 'start', 'bold')
    t(HX - 2, HY0 - 29, 'yellow 12-pin header on the board edge (40-pin header unused)', 11, fill='#555')
    rect(HX - 8, HY0 - 14, 24, 12 * HSTEP - 4, '#f2c230', '#a07d00', 3)
    hrow = {}

    def colour(lab):
        return C1 if lab.endswith('_1') else C0 if lab.endswith('_0') else (GND if lab == 'GND' else PWR)

    for i, lab in enumerate(HAT):
        y = HY0 + HSTEP * i + 7
        o.append(f'<rect x="{HX - 1}" y="{y - 5}" width="10" height="10" fill="#d9d9d9" stroke="#555"/>')
        t(HX + 26, y + 5, lab, 13, 'start', 'bold', colour(lab))
        hrow[lab] = (HX - 1, y)
    for (a, b, s, col) in ((0, 4, 'channel CAN_1', C1), (5, 9, 'channel CAN_0', C0), (10, 11, 'supply', PWR)):
        y1, y2 = HY0 + HSTEP * a, HY0 + HSTEP * b + 14
        o.append(f'<path d="M{HX + 96} {y1} h8 V{y2} h-8" fill="none" stroke="{col}" stroke-width="1.5"/>')
        t(HX + 112, (y1 + y2) / 2 + 4, s, 12, 'start', 'bold', col)

    # ---- wires ----
    for src, dst in WIRES:
        x1, y1 = rows[src]
        x2, y2 = hrow[dst]
        col = colour(dst)
        sw = 3 if col in (PWR, GND) else 2.2
        o.append(f'<path d="M{x1 + 4} {y1} C{x1 + 260} {y1}, {x2 - 260} {y2}, {x2} {y2}" fill="none" '
                 f'stroke="{col}" stroke-width="{sw}" stroke-linecap="round" opacity="0.9"/>')

    # ---- notes for unused pins ----
    for key, lab, s in NOTES:
        _, y = rows[(key, lab)]
        t(DX - 100, y + 4, s, 11, 'end', 'normal', '#b35c00', True)

    # ---- jumper panel ----
    JX, JY = 760, 790
    rect(JX - 14, JY - 26, 554, 132, '#fff8e6', '#c9a227', 8)
    t(JX - 2, JY - 6, 'Jumpers on the HAT', 13, 'start', 'bold')
    lines = [('VIOA → 3V3A', 'logic level CAN_0 – never 5V (ESP32-P4 is not 5 V tolerant)', C0),
             ('VIOB → 3V3B', 'logic level CAN_1 – never 5V', C1),
             ('120R ON / OFF', 'termination per channel: ON only at a bus end (bus total 60 Ω)', '#222'),
             ('DC8~28V', 'unused – the HAT gets 5V/GND from the yellow header', '#222')]
    for i, (a, b, col) in enumerate(lines):
        t(JX - 2, JY + 18 + 24 * i, a, 12, 'start', 'bold', col)
        t(JX + 112, JY + 18 + 24 * i, b, 12, 'start', 'normal', '#333')

    # ---- legend ----
    LX, LY = 470, 32
    for i, (col, s) in enumerate(((C0, 'channel CAN_0'), (C1, 'channel CAN_1'), (PWR, '5 V supply'), (GND, 'ground'))):
        x = LX + i * 150
        o.append(f'<line x1="{x}" y1="{LY}" x2="{x + 30}" y2="{LY}" stroke="{col}" stroke-width="3"/>')
        t(x + 38, LY + 4, s, 12)
    t(LX, LY + 22, 'Labels are those printed on the PCBs. Wire colours here are for readability only; '
      'the supplied cables use other colours.', 11, fill='#555')

    return (f'<svg xmlns="http://www.w3.org/2000/svg" viewBox="0 0 {W} {H}" width="{W}" height="{H}" '
            f'font-family="Segoe UI, Helvetica, Arial, sans-serif">\n<rect width="{W}" height="{H}" fill="#ffffff"/>\n'
            + '\n'.join(o) + '\n</svg>\n')


def main():
    root = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument('--out', default=os.path.join(root, 'docs', 'wiring.svg'))
    ap.add_argument('--firmware', default=os.path.join(root, 'main', 'mcp2518fd.c'))
    a = ap.parse_args()
    check_firmware(a.firmware)
    svg = build_svg()
    with open(a.out, 'w', encoding='utf-8', newline='\n') as f:
        f.write(svg)
    print(f'written {a.out} ({len(svg)} bytes)')


if __name__ == '__main__':
    main()
