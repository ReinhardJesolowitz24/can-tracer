#!/usr/bin/env python3
"""Generate docs/wiring_boards.svg: both boards drawn after their real layout (back of the
Waveshare ESP32-P4-WIFI6-Touch-LCD-7B, component side of the Waveshare 2-CH CAN FD HAT) with the
wires between the connected pins.

Usage (from the repository root):
    python tools/make_boards_svg.py [--out docs/wiring_boards.svg] [--firmware main/mcp2518fd.c]

The connections are taken from tools/make_wiring_svg.py (CONNECTORS, HAT, WIRES) and checked against
the pin table s_pins in main/mcp2518fd.c before writing, like make_wiring_svg.py does.
The boards are own simplified drawings (not to scale, connectors slightly enlarged), not photos.
Only the Python standard library is needed.
"""
import argparse
import os
import sys

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from make_wiring_svg import CONNECTORS, HAT, WIRES, check_firmware  # noqa: E402  (single source)

C0, C1, PWR, GND, OFF = '#1f63c6', '#16884a', '#d62828', '#222222', '#9aa4b2'
PCB_D, PCB_H = '#1b4a86', '#1f5ca8'          # board colours
SILK, CREAM, SILVER, CHIP = '#ffffff', '#f1ede3', '#c9ced6', '#1c1c1c'
YELLOW, TERM = '#f2c230', '#3fa34d'
WARN = '#c1121f'                             # power requirement (red)
W, H = 1830, 1140

X0, Y0, SD = 80, 70, 0.5                     # display board: origin, scale (drawing based on 2000 x 1200)
HX0, HY0, SH = 1110, 560, 0.55               # HAT: origin, scale (drawing based on 1175 x 980)


def colour(hat_pin):
    return C1 if hat_pin.endswith('_1') else C0 if hat_pin.endswith('_0') else (GND if hat_pin == 'GND' else PWR)


def build_svg():
    o = []

    def t(x, y, s, size=13, anchor='start', weight='normal', fill='#222', rot=None, italic=False, halo=None):
        tr = f' transform="rotate({rot} {x:.1f} {y:.1f})"' if rot is not None else ''
        st = ' font-style="italic"' if italic else ''
        hl = (f' stroke="{halo}" stroke-width="3" paint-order="stroke" stroke-linejoin="round"' if halo else '')
        o.append(f'<text x="{x:.1f}" y="{y:.1f}" font-size="{size}" text-anchor="{anchor}" font-weight="{weight}" '
                 f'fill="{fill}"{st}{hl}{tr}>{s}</text>')

    def rect(x, y, w, h, fill, stroke='none', rx=3, sw=1.2, op=None):
        a = f' opacity="{op}"' if op else ''
        o.append(f'<rect x="{x:.1f}" y="{y:.1f}" width="{w:.1f}" height="{h:.1f}" rx="{rx}" fill="{fill}" '
                 f'stroke="{stroke}" stroke-width="{sw}"{a}/>')

    def circ(x, y, r, fill, stroke='none', sw=1.2):
        o.append(f'<circle cx="{x:.1f}" cy="{y:.1f}" r="{r:.1f}" fill="{fill}" stroke="{stroke}" stroke-width="{sw}"/>')

    def d(x, y):                              # display board coordinates
        return X0 + x * SD, Y0 + y * SD

    def h(x, y):                              # HAT coordinates
        return HX0 + x * SH, HY0 + y * SH

    def drect(x1, y1, x2, y2, fill, stroke='none', rx=3, f=None):
        f = f or d
        a, b = f(x1, y1)
        c, e = f(x2, y2)
        rect(a, b, c - a, e - b, fill, stroke, rx)
        return a, b, c, e

    def marker(x, y, n):                      # numbered note marker
        circ(x, y, 11, '#ffd166', '#7a5a00', 1.5)
        t(x, y + 4.5, str(n), 13, 'middle', 'bold', '#3a2a00')

    used = {}
    for (key, lab), hp in WIRES:
        used[(key, lab)] = colour(hp)
    pin = {}                                  # (connector, label) -> (x, y) wire start
    hpin = {}                                 # HAT label -> (x, y) wire end

    # ============================ display board (back side) ============================
    drect(15, 5, 1995, 1190, PCB_D, '#0f2e57', 14)
    for x, y in ((60, 45), (1945, 45), (60, 1140), (1945, 1140)):
        circ(*d(x, y), 14, '#e9ecef', '#8d99a6', 2)
        circ(*d(x, y), 6, '#7d8793')
    a, b = d(230, 140); circ(a, b, 46, '#b9a76a', '#7d6b33', 2); circ(a, b, 30, '#d9c98f'); t(a + 40, b + 58, 'RTC', 12, fill=SILK)
    for y, s in ((130, 'RESET'), (235, 'BOOT')):
        drect(38, y - 25, 78, y + 25, '#3a3f45'); t(*d(95, y + 8), s, 9, fill=SILK)
    x1, y1, x2, y2 = drect(365, 15, 475, 85, CREAM, '#8a7f6a'); t((x1 + x2) / 2, y2 + 16, 'SPK', 11, 'middle', fill=SILK)
    x1, y1, x2, y2 = drect(1255, 45, 1360, 115, CREAM, '#8a7f6a'); t((x1 + x2) / 2, y2 + 16, 'BAT', 11, 'middle', fill=SILK)
    x1, y1, x2, y2 = drect(1540, 10, 1705, 205, SILVER, '#7d8793', 4)
    t((x1 + x2) / 2, (y1 + y2) / 2 - 2, 'ESP32-C6', 11, 'middle', 'bold', '#333')
    t((x1 + x2) / 2, (y1 + y2) / 2 + 13, 'Wi-Fi 6', 10, 'middle', fill='#333')
    drect(1765, 12, 1840, 50, CREAM, '#8a7f6a'); t(*d(1802, 80), 'C6-UART', 9, 'middle', fill=SILK)
    drect(1940, 135, 1985, 240, '#3a3f45'); t(*d(1915, 230), 'ON  OFF', 9, fill=SILK, rot=-90)
    x1, y1, x2, y2 = drect(865, 270, 1140, 345, '#e6e2d6', '#8a7f6a'); t((x1 + x2) / 2, y2 + 16, 'CAMERA', 11, 'middle', fill=SILK)
    drect(915, 520, 1150, 600, '#e6e2d6', '#8a7f6a'); drect(905, 600, 1165, 680, '#c46a1c')
    x1, y1, x2, y2 = drect(585, 520, 850, 735, SILVER, '#7d8793', 5)
    t((x1 + x2) / 2, y1 + 30, 'ESP32-P4-Core', 13, 'middle', 'bold', '#333')
    t((x1 + x2) / 2, y1 + 50, 'ESP32-P4 + 32 MB PSRAM', 10, 'middle', fill='#333')
    a, b = d(1210, 265); c, e = d(1720, 990)
    o.append(f'<rect x="{a}" y="{b}" width="{c - a}" height="{e - b}" fill="none" stroke="#9db7dc" stroke-width="1.2"/>')
    t((a + c) / 2, (b + e) / 2, 'back of the 7" display', 12, 'middle', fill='#9db7dc', italic=True)
    t(*d(640, 895), 'ESP32-P4-WIFI6-Touch-LCD-7B', 14, weight='bold', fill=SILK)
    t(*d(640, 935), 'back side (connectors facing you)', 11, fill='#cfe0f5', italic=True)
    x1, y1, x2, y2 = drect(920, 965, 1120, 1140, SILVER, '#7d8793', 3)
    t((x1 + x2) / 2, (y1 + y2) / 2 + 4, 'TF card', 11, 'middle', 'bold', '#333')

    # left edge connectors (unused ones at real size, the CAN connector enlarged)
    for title, ys, labels in (('I2C', (330, 480), ['SCL', 'SDA', 'GND', 'VCC']),
                              ('UART', (505, 645), ['TXD', 'RXD', 'GND', 'VCC']),
                              ('RS485', (905, 1050), ['B', 'A', 'GND', '5V'])):
        x1, y1, x2, y2 = drect(25, ys[0], 95, ys[1], CREAM, '#8a7f6a')
        step = (y2 - y1) / len(labels)
        for i, s in enumerate(labels):
            t(x2 + 6, y1 + step * (i + 0.5) + 3.5, s, 8.5, fill='#b9c8dc')
        rect(x2 + 34, y1 + 2, 38, 15, SILK, rx=2); t(x2 + 53, y1 + 13, title, 10.5, 'middle', 'bold', PCB_D)
    can_labels = list(reversed(CONNECTORS[0][3]))           # top to bottom as on the board: L H GND 5V
    cx1, cy1 = d(25, 0)[0], 412
    step = 22
    rect(cx1, cy1, 36, step * 4 + 8, CREAM, '#8a7f6a')
    rect(cx1 + 70, cy1 - 20, 38, 15, SILK, rx=2); t(cx1 + 89, cy1 - 9, 'CAN', 10.5, 'middle', 'bold', PCB_D)
    for i, lab in enumerate(can_labels):
        y = cy1 + 4 + step * (i + 0.5)
        on = ('can', lab) in used
        circ(cx1 + 18, y, 5, '#d9c98f', used.get(('can', lab), '#6b5f45'), 2.5 if on else 1)
        t(cx1 + 44, y + 4, lab.split('#')[0], 12, weight='bold' if on else 'normal', fill=SILK if on else '#b9c8dc')
        pin[('can', lab)] = (cx1, y)
    t(cx1 + 84, cy1 + 4 + step * 2 + 4, '← L, H, GND: not connected', 11, fill='#ffd166', italic=True)
    t(cx1 + 116, cy1 - 12, 'NC 120R', 9, fill='#b9c8dc')
    t(cx1 + 116, cy1 + 1, '(on-board CAN, unused)', 9, fill='#b9c8dc', italic=True)

    # right edge USB connectors
    for title, ys, hl in (('USB-OTG', (515, 690), False), ('USB', (765, 890), True), ('USB TO UART', (950, 1080), False)):
        x1, y1, x2, y2 = drect(1880, ys[0], 1990, ys[1], SILVER, '#ffd166' if hl else '#7d8793', 4)
        t(x1 - 8, (y1 + y2) / 2 + 4, title, 11 if hl else 9.5, 'end', 'bold' if hl else 'normal',
          SILK if hl else '#b9c8dc')
        if hl:
            marker(x2 + 18, (y1 + y2) / 2, 3)
            # power requirement directly at the connector (measured 0.7 A, see README "Power supply")
            t(x2 + 40, (y1 + y2) / 2 + 9, '5 V / min. 800 mA power supply', 26, weight='bold', fill=WARN)

    # bottom headers (pin pitch enlarged for readability)
    HP = 24
    for key, cx_photo in (('l', 540), ('r', 1470)):
        labels = next(c[3] for c in CONNECTORS if c[0] == key)
        cx = d(cx_photo, 0)[0]
        x0 = cx - HP * (len(labels) - 1) / 2
        hy1, hy2 = 612, 648
        rect(x0 - 14, hy1, HP * (len(labels) - 1) + 28, hy2 - hy1, CREAM, '#8a7f6a')
        for i, lab in enumerate(labels):
            x = x0 + HP * i
            on = (key, lab) in used
            circ(x, (hy1 + hy2) / 2, 6, '#d9c98f', used.get((key, lab), '#6b5f45'), 3 if on else 1)
            t(x + 4.5, hy1 - 6, lab.split('#')[0], 11.5, weight='bold' if on else 'normal',
              fill=SILK if on else '#9fb3cc', rot=-90)
            pin[(key, lab)] = (x, hy2)
    xr = d(1470, 0)[0] - HP * 5.5 - 14       # left end of the right header (BAT, GND)
    marker(xr - 22, 630, 4)

    # ============================ HAT (component side) ============================
    a, b = h(0, 0); c, e = h(1175, 980)
    rect(a, b, c - a, e - b, PCB_H, '#123e78', 14)
    for x, y in ((65, 60), (1110, 60), (65, 920), (1110, 920)):
        circ(*h(x, y), 15, '#e9ecef', '#8d99a6', 2); circ(*h(x, y), 7, '#7d8793')
    # isolation slot
    drect(405, 95, 440, 480, '#ffffff', rx=8, f=h); drect(405, 465, 1010, 505, '#ffffff', rx=10, f=h)
    # power terminal (unused)
    x1, y1, x2, y2 = drect(150, 15, 300, 130, TERM, '#1f6a2b', 4, f=h)
    for sx in (190, 260):
        circ(*h(sx, 70), 14, '#cfd4da', '#666')
    t(*h(315, 55), 'DC8~28V', 12, weight='bold', fill=SILK); t(*h(315, 95), 'unused', 10, fill='#cfe0f5', italic=True)
    marker(*h(345, 130), 5)
    # CAN terminals + 120R jumpers
    for name, tx, jx in (('CAN_0', 440, 655), ('CAN_1', 760, 975)):
        x1, y1, x2, y2 = drect(tx, 15, tx + 200, 140, TERM, '#1f6a2b', 4, f=h)
        for i, s in enumerate('HLG'):
            sx = tx + 35 + 65 * i
            circ(*h(sx, 75), 15, '#cfd4da', '#666')
            t(*h(sx, 185), s, 12, 'middle', 'bold', SILK)
        o.append('<path d="M{:.1f} {:.1f} H{:.1f}" stroke="#cfe0f5" stroke-width="1"/>'.format(*h(tx, 205), h(tx + 200, 0)[0]))
        t(*h(tx + 100, 235), name, 12, 'middle', 'bold', SILK)
        drect(jx, 15, jx + 42, 145, YELLOW, '#a07d00', 3, f=h)
        for i, s in enumerate(('OFF', '120R', 'ON')):
            t(*h(jx + 55, 45 + 45 * i), s, 9.5, weight='bold', fill=SILK)
    marker(*h(1150, 110), 2)
    marker(*h(700, 230), 6)
    # chips
    for x1_, y1_, x2_, y2_, s in ((450, 275, 555, 615, 'DC/DC'), (715, 410, 900, 585, 'NSi8142'),
                                  (600, 255, 690, 345, '2562FD'), (885, 255, 975, 345, '2562FD'),
                                  (520, 630, 680, 715, 'MCP2518FD'), (885, 630, 1045, 715, 'MCP2518FD'),
                                  (240, 225, 340, 330, 'MP1584'), (235, 515, 340, 590, '')):
        x1, y1, x2, y2 = drect(x1_, y1_, x2_, y2_, CHIP, '#000', 2, f=h)
        if s:
            t((x1 + x2) / 2, (y1 + y2) / 2 + 3.5, s, 9.5 if len(s) > 6 else 10, 'middle', fill='#cfd4da',
              rot=-90 if s == 'DC/DC' else None)
    for x in (395, 765):
        drect(x, 640, x + 65, 715, SILVER, '#7d8793', 3, f=h)
    t(*h(428, 745), '40 MHz', 8.5, 'middle', fill='#cfe0f5'); t(*h(798, 745), '40 MHz', 8.5, 'middle', fill='#cfe0f5')
    drect(175, 365, 255, 490, SILVER, '#7d8793', 4, f=h)
    # VIOB / VIOA jumpers: 3 pins, cap drawn on the 3V3 side
    for lab, y, ty in (('3V3B   VIOB   5VB', 415, 400), ('3V3A   VIOA   5VA', 530, 600)):
        x1, y1, x2, y2 = drect(935, y, 1075, y + 40, '#2a2a2a', '#000', 2, f=h)
        pw = (x2 - x1) / 3
        for i in range(3):
            circ(x1 + pw * (i + 0.5), (y1 + y2) / 2, 3, '#d4af37')
        rect(x1 + 2, y1 - 3, pw * 2 - 4, y2 - y1 + 6, YELLOW, '#a07d00', 2)
        t((x1 + x2) / 2, h(0, ty)[1], lab, 10, 'middle', 'bold', SILK)
    marker(*h(1125, 505), 1)
    # 40-pin header (unused)
    for row in (885, 925):
        for i in range(20):
            circ(*h(160 + 44.7 * i, row), 4.5, '#2b2b2b', '#cfd4da', 1.2)
    t(*h(590, 965), '40-pin header: not used', 10, 'middle', fill='#cfe0f5', italic=True)
    t(*h(25, 775), 'PWR', 10, weight='bold', fill=SILK)
    t(*h(600, 830), 'Waveshare 2-CH CAN FD HAT', 13, 'middle', 'bold', SILK)
    # yellow 12-pin header
    x1, y1, x2, y2 = drect(12, 172, 58, 700, YELLOW, '#a07d00', 3, f=h)
    for i, lab in enumerate(HAT):
        y = h(0, 195 + 43.6 * i)[1]
        col = colour(lab)
        rect(x1 + 6, y - 6, 12, 12, '#3a3a3a', col, 1, 2.5)
        t(x2 + 8, y + 4.5, lab, 11.5, weight='bold', fill=SILK)
        hpin[lab] = (x1, y)

    # ============================ wires ============================
    order = sorted(WIRES, key=lambda w: -hpin[w[1]][1])     # draw lower ones first
    for (key, lab), hp in order:
        x1, y1 = pin[(key, lab)]
        x2, y2 = hpin[hp]
        col = colour(hp)
        sw = 3.6 if col in (PWR, GND) else 3
        if key == 'can':                     # cable leaves the CAN connector to the left, runs under the board
            dpath = (f'M{x1:.1f} {y1:.1f} C{x1 - 40:.1f} {y1:.1f}, {x1 - 40:.1f} {y1 + 40:.1f}, {x1 - 40:.1f} {y1 + 90:.1f} '
                     f'L{x1 - 40:.1f} {Y0 + 560:.1f} C{x1 - 40:.1f} {H - 60:.1f}, {x2 - 420:.1f} {y2 + 40:.1f}, {x2:.1f} {y2:.1f}')
        else:
            dy = y2 - y1
            dpath = (f'M{x1:.1f} {y1:.1f} C{x1:.1f} {y1 + 120 + 0.35 * dy:.1f}, {x2 - 230:.1f} {y2:.1f}, {x2:.1f} {y2:.1f}')
        o.append(f'<path d="{dpath}" fill="none" stroke="#ffffff" stroke-width="{sw + 2.4}" stroke-linecap="round" opacity="0.85"/>')
        o.append(f'<path d="{dpath}" fill="none" stroke="{col}" stroke-width="{sw}" stroke-linecap="round"/>')
    for (key, lab), hp in WIRES:              # tag with the display pin at the HAT end
        x2, y2 = hpin[hp]
        s = '5V (CAN conn.)' if key == 'can' else lab.split('#')[0]
        t(x2 - 10, y2 - 4, s, 10.5, 'end', 'bold', colour(hp), halo='#ffffff')

    # ============================ title, legend, notes ============================
    t(1110, 92, 'Wiring: display board ↔ 2-CH CAN FD HAT', 20, weight='bold')
    t(1110, 116, 'Drawn after the boards (simplified, not to scale, connectors enlarged).', 12, fill='#555')
    t(1110, 133, 'Pin labels as printed on the PCBs; wire colours only for readability.', 12, fill='#555')
    for i, (col, s) in enumerate(((C0, 'channel CAN_0'), (C1, 'channel CAN_1'), (PWR, '5 V supply'), (GND, 'ground'))):
        x = 1110 + i * 170
        o.append(f'<line x1="{x}" y1="160" x2="{x + 32}" y2="160" stroke="{col}" stroke-width="4" stroke-linecap="round"/>')
        t(x + 40, 164.5, s, 12.5)
    notes = [('VIOA / VIOB on 3V3 (never 5V): the ESP32-P4 pins are not 5 V tolerant.', '#222'),
             ('120R jumper ON only if the tracer is at a bus end (bus total ≈ 60 Ω).', '#222'),
             ('Power and flashing: connector "USB" (not "USB TO UART"), 5 V supply min. 800 mA.', '#222'),
             ('GND: second pin next to BAT. BAT, 3V3, VO4 stay free.', '#222'),
             ('DC8~28V unused: 5 V comes via the 5V wire – never use both.', '#222'),
             ('CAN bus: H / L / G terminal of CAN_0 or CAN_1 (one channel active at a time).', '#222')]
    for i, (s, col) in enumerate(notes):
        y = 208 + 30 * i
        marker(1121, y - 4, i + 1)
        t(1142, y + 1, s, 12.5, fill=col)
    t(1110, 208 + 30 * len(notes) + 8, 'Details: README, sections "Wiring", "Power supply" and "Jumpers on the HAT".', 11.5, fill='#555', italic=True)

    return (f'<svg xmlns="http://www.w3.org/2000/svg" viewBox="0 0 {W} {H}" width="{W}" height="{H}" '
            f'font-family="Segoe UI, Helvetica, Arial, sans-serif">\n<rect width="{W}" height="{H}" fill="#ffffff"/>\n'
            + '\n'.join(o) + '\n</svg>\n')


def main():
    root = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument('--out', default=os.path.join(root, 'docs', 'wiring_boards.svg'))
    ap.add_argument('--firmware', default=os.path.join(root, 'main', 'mcp2518fd.c'))
    a = ap.parse_args()
    check_firmware(a.firmware)
    svg = build_svg()
    with open(a.out, 'w', encoding='utf-8', newline='\n') as f:
        f.write(svg)
    print(f'written {a.out} ({len(svg)} bytes)')


if __name__ == '__main__':
    main()
