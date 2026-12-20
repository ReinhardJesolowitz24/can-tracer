# CAN-Tracer

A standalone CAN / CAN FD bus logger and live viewer built from two off-the-shelf Waveshare boards:
an ESP32-P4 board with a 7" touch display and a 2-channel isolated CAN FD HAT.

## Why this project?

Standalone CAN loggers and bus analysers are everyday tools in automotive and industrial work, but
professional hardware and software licences cost far more than most hobbyists, students or small
workshops can spend. Low-cost USB-CAN adapters are affordable, but they need a laptop on the bus the
whole time, and galvanic isolation is not always included.

CAN-Tracer sits in between and is far less expensive than professional equipment: two off-the-shelf
Waveshare boards and the cables that come with them – no custom PCB, no soldering, and with the
[prebuilt firmware](#prebuilt-firmware-no-esp-idf-needed) no toolchain either. It records on its own,
listen-only by default, shows the bus live on a 7" touch display, and every lost frame is marked in the
recording, so a gap in the trace never looks like a quiet bus.

## Features

- **Gap-free recording to microSD** (`C0_nnnn.CSV` / `C1_nnnn.CSV`), hardware timestamps from the CAN controller,
  every lost frame is marked in the file.
- **One or both channels**: CAN_0, CAN_1 or DUAL (both channels recorded at the same time, each into its
  own file), selected with the channel button.
- **Event trace**: a DBC signal crossing a threshold writes the frames from *n* seconds before to
  *n* seconds after the event into its own file (`E0_nnnn.CSV` / `E1_nnnn.CSV`).
- **Live view** on the display: message list with rates, raw hex or decoded DBC signals.
- **Read-only web page** over Wi-Fi: live messages and signals, download of the recordings.
- **Listen-only by default.** The tracer never sends on the bus unless the optional active mode is
  enabled in the configuration.
- **No project data in the firmware.** Bus parameters, DBC files, event triggers and Wi-Fi credentials
  live in text files on the SD card.

Priorities of the design: a complete trace first, display frame rate second.

![The tracer display in operation](docs/display.jpg)

*The display in operation (Classic CAN 500 kbit/s, ~900 frames/s): one line per CAN ID with format, DLC,
data decoded with the DBC (Phys view), cycle time in ms and frame count. Status line: recorded lines,
IDs, message rate, drops (receive queue / CAN chip FIFO / SD buffer), keep-alive frames sent ok/failed
(active mode only), Wi-Fi address, event files, free SD space. Buttons:
Freeze, Clear, REC, Phys/Hex, profile, channel, active mode, Wi-Fi, event trace.*

## Status

| | |
|---|---|
| Classic CAN 500 kbit/s, ~920 frames/s | long runs of 2 h, 6.1 h and 7.6 h without frame loss, 1 GiB file change, 20+ event files checked against the main recording |
| CAN FD | configuration and bit timing implemented, no load test yet |
| Channels | the HAT has two channels: CAN_0, CAN_1 or both at the same time (DUAL), selected on the display; DUAL tested with both channels on the same Classic CAN bus (1000 s, and a 38-minute bus flood test without loss; see [Dual-channel mode](#dual-channel-mode-dual)) |
| User interface | display and web page in English; serial log and code comments are in German |

## Hardware

| Part | Purpose | Links |
|---|---|---|
| Waveshare **ESP32-P4-WIFI6-Touch-LCD-7B** | ESP32-P4 (application), ESP32-C6 (Wi-Fi), 7" touch 1024×600, microSD | [product](https://www.waveshare.com/esp32-p4-wifi6-touch-lcd-7b.htm), [wiki](https://www.waveshare.com/wiki/ESP32-P4-WIFI6-Touch-LCD-7B) |
| Waveshare **2-CH CAN FD HAT** | 2× MCP2518FD (CAN FD controller, 40 MHz) + transceivers, galvanically isolated | [product](https://www.waveshare.com/2-ch-can-fd-hat.htm), [wiki](https://www.waveshare.com/wiki/2-CH_CAN_FD_HAT) |
| 2× cable PH2.0 12-pin → Dupont female | display board headers → yellow pin header of the HAT | included with the display board |
| 1× cable PH2.0 4-pin → Dupont female | 5 V from the CAN connector of the display board (only the 5V wire is used) | included with the display board |
| microSD card, FAT32, up to 32 GB | recordings and configuration | |
| USB-C power supply 5 V, **at least 800 mA** | power **and** flashing via the connector labelled **"USB"** (not "USB TO UART"); the tracer draws up to about 0.7 A, see [Power supply](#power-supply) | |

Cards formatted with exFAT (usual above 32 GB) are not supported; the tracer then shows "NO SD CARD".

Tip: if possible, format the card with the official SD Memory Card Formatter of the SD Association (https://www.sdcard.org/downloads/formatter/) before first use.
An expensive card is not needed: inexpensive brand cards of the class UHS-I U1 / Class 10 (tested with SanDisk Ultra and Intenso Premium, 32 GB) recorded both channels without loss (Classic CAN).

The HAT is **not** plugged onto a Raspberry Pi header; its 40-pin header stays unused.
All connections go through the **yellow 12-pin header** on the edge of the HAT.

### Connectors (labels as printed on the PCBs)

HAT, yellow pin header:

```
INT_1  CE_1  SCLK_1  MOSI_1  MISO_1  |  INT_0  CE_0  SCLK_0  MOSI_0  MISO_0  |  GND  5V
\________ channel CAN_1 _________/      \________ channel CAN_0 _________/        supply
```

Display board, two PH2.0 12-pin headers (pin order as printed, from one end to the other):

```
header "3V3 … IO36":   3V3  GND  IO2  IO3  IO4  IO5  IO28  IO29  IO30  IO31  IO34  IO36
header "BAT … IO52":   BAT  GND  3V3  VO4  GND  IO46 IO47  IO48  IO49  IO50  IO51  IO52
```

Display board, CAN connector (PH2.0 4-pin): `5V  GND  H  L` (5V = board 5 V from USB).

### Wiring (12 wires)

![Wiring between display board and HAT](docs/wiring.svg)

The same wiring drawn on both boards (back of the display board, component side of the HAT):

![Both boards with the wires between them](docs/wiring_boards.svg)

| HAT (yellow header) | Display board | Header | Function |
|---|---|---|---|
| **5V** | **5V** | 4-pin CAN connector, pin "5V" | supply of the HAT (incl. its isolated DC/DC converter) – **required** |
| **GND** | **GND** | "BAT … IO52", 2nd pin (next to BAT) | common ground – **required** |
| SCLK_0 | IO51 | "BAT … IO52" | CAN_0 SPI clock |
| MOSI_0 | IO52 | "BAT … IO52" | CAN_0 data P4 → HAT |
| MISO_0 | IO50 | "BAT … IO52" | CAN_0 data HAT → P4 |
| CE_0 | IO49 | "BAT … IO52" | CAN_0 chip select (active low) |
| INT_0 | IO34 | "3V3 … IO36" | CAN_0 interrupt (active low) |
| SCLK_1 | IO28 | "3V3 … IO36" | CAN_1 SPI clock |
| MOSI_1 | IO29 | "3V3 … IO36" | CAN_1 data P4 → HAT |
| MISO_1 | IO30 | "3V3 … IO36" | CAN_1 data HAT → P4 |
| CE_1 | IO31 | "3V3 … IO36" | CAN_1 chip select (active low) |
| INT_1 | IO5 | "3V3 … IO36" | CAN_1 interrupt (active low) |

- No 3V3 wire to the HAT: the yellow header has no 3V3 pin, the HAT generates its logic supply from 5 V.
- From the 4-pin CAN connector of the display board **only the 5V pin** is used. **Leave L, H and GND
  of that connector unconnected** (the on-board transceiver is not used). Connecting that GND to the bus
  ground would bypass the isolation of the HAT.
- Insulate unused wire ends of the supplied cables, especially **BAT, 3V3 and VO4** – loose Dupont
  ends can cause short circuits.
- Keep the SPI wires short; the firmware runs SPI at 16 MHz (MCP2518FD limit at 40 MHz system clock:
  17 MHz). It checks the wiring at start-up and, while running, writes and reads back a test pattern in
  each controller once per second (`/api/ids` → `rd.spi_err`, must stay 0). Firmware up to v0.1.3 ran
  SPI at 10 MHz.
- The pin assignment is defined in `main/mcp2518fd.c` (table `s_pins`). If you wire differently,
  change only this table – and, for an updated drawing, the list `WIRES` in
  `tools/make_wiring_svg.py`. `python tools/make_wiring_svg.py` regenerates `docs/wiring.svg` and refuses
  to do so if drawing and firmware table disagree. `python tools/make_boards_svg.py` does the same for
  `docs/wiring_boards.svg` (it uses the same `WIRES` list).

### Power supply

Both boards run from **one** 5 V supply at the connector labelled **"USB"** of the display board; the
HAT gets its 5 V through the 5V wire from the 4-pin CAN connector.

Current draw, measured with a USB meter at the connector "USB":

| State | Display board + HAT | Display board alone (5V wire unplugged) |
|---|---|---|
| plugged in, display on | 650 mA | 600 mA |
| flashing (display dark) | 550 mA | 480 mA |
| operation: trace running, Wi-Fi on, REC on | **700 mA** | – |

- Use a USB power supply or port that delivers **at least 800 mA** – for operation **and** for flashing.
  Even flashing draws more than the 500 mA a USB 2.0 port has to deliver. Many ports deliver more than
  their rating and it may work, but that is not guaranteed (the port may switch off or the voltage may
  drop, e.g. a reset during a recording or an aborted flash).
- Safe choices: a USB power supply rated ≥ 800 mA (e.g. 1 A or more), or a PC port specified for at
  least 900 mA – usually a USB-C port or a USB 3.x port (the blue ones). A USB-C connector alone does not
  guarantee it; check the specification of the PC if in doubt.
- The DC8~28V terminal of the HAT feeds the HAT's own 5 V regulator, whose output is the same 5 V rail as
  the 5V pin of the yellow header. Use **either the 5V wire or the DC8~28V terminal, never both** – two
  sources on one rail would feed back into the display board and the USB port.
- This project uses the 5V wire: both boards are switched on and off together, so the P4 never drives
  the SPI lines into an unpowered HAT.
- The GND wire is required in any case (reference for the SPI and interrupt signals).

### Jumpers on the HAT

| Jumper | Setting | Short reason |
|---|---|---|
| **VIOA** (3V3A / VIOA / 5VA) | **3V3A** | logic level of channel CAN_0 towards the P4 |
| **VIOB** (3V3B / VIOB / 5VB) | **3V3B** | logic level of channel CAN_1 towards the P4 |
| **120R** next to the CAN_0 terminal | ON or OFF | termination of CAN_0, see below |
| **120R** next to the CAN_1 terminal | ON or OFF | termination of CAN_1, see below |

**Set VIOA and VIOB to 3V3 before the first power-on.** The DC8~28V terminal of the HAT stays unused
(see [Power supply](#power-supply)).

#### VIOA / VIOB: 3.3 V, never 5 V

How the HAT is built: the MCP2518FD controllers sit on the P4 side and talk SPI directly with the P4.
The galvanic isolation is between controller and transceiver (digital isolator NSi8142 for TX/RX,
isolated DC/DC converter B0505LS for the bus side). VIOA and VIOB select the logic voltage of the
controller side, i.e. the high level of **MISO_x and INT_x, which drive P4 pins directly**.

- **3V3:** high level 3.3 V – matches the P4. The HAT generates the 3.3 V itself from the 5V wire;
  no 3V3 wire is needed (measured: INT_1 = 3.3 V).
- **5V:** the outputs try to drive 5 V. The ESP32-P4 GPIOs are not 5 V tolerant (absolute maximum
  about VDD + 0.3 V ≈ 3.6 V, see the ESP32-P4 datasheet). In our setup the jumpers were on 5V at first and
  **4.7 V** was measured on INT_1: the P4's clamp diodes conduct permanently.
  **It works anyway – that is what makes it dangerous.** The diodes are made for short spikes, not for
  continuous current; such a pin can fail after months, and the cause is then hard to find.
- **Assignment verified:** changing VIOB changed INT_1 from 4.7 V to 3.3 V, so VIOB = CAN_1 and VIOA = CAN_0.
- **Check after setting the jumpers:** power on, measure INT_0 and INT_1 against GND on the yellow header
  (the line is high while idle). Expected about 3.3 V. Anything clearly above 3.6 V means a jumper is on 5V.
- Set **both** jumpers to 3V3, even if you use only one channel: both MISO lines and both INT lines are
  wired to the P4.

#### 120R: termination

A CAN bus needs **exactly two 120 Ω terminators, one at each physical end of the cable**.
Measured between CAN_H and CAN_L this gives **60 Ω**. Each channel of the HAT has its own 120R jumper.

![When to set the 120R jumper](docs/termination.svg)

| Situation | 120R |
|---|---|
| Tracer is one end of the bus, e.g. a bench with one ECU (the ECU or its harness is the other end) | **ON** |
| Tracer replaces the terminator of another tool at the end of the cable (remove that terminator) | **ON** |
| Tracer is connected to an already terminated bus (vehicle, HIL, two terminated nodes) | **OFF**, short stub |
| Both HAT channels on the same bus | at most **one** of the two jumpers ON |

**Check with an ohmmeter** between CAN_H and CAN_L with all devices switched off
(a powered bus falsifies the reading):

| Reading | Meaning |
|---|---|
| **≈ 60 Ω** (about 50 … 65 Ω) | correct – two terminators. ISO 11898-2 allows about 100 … 130 Ω per terminator, plus a little cable resistance. |
| ≈ 120 Ω | only one terminator – one is missing |
| ≈ 40 Ω | three terminators – one too many, e.g. 120R ON on a bus that is already terminated |

What wrong termination looks like: missing termination gives reflections and unclean edges –
frames are lost or error frames appear, the faster CAN FD data phase is affected first, and an ECU may
recognise wake-up frames only sometimes. Too much termination lowers the differential voltage and the
noise margin.

The 4-pin CAN connector of the display board has its own 120 Ω (solder bridge "NC 120R / CAN" on the
display board). It does not matter here because H and L of that connector stay unconnected.

#### Listen-only on a bench with one ECU

By default the tracer is listen-only and does not acknowledge frames. If the ECU is the only other
node on the bus, nobody sends an ACK: the ECU repeats its frames and goes error-passive. Either add
another acknowledging node (e.g. a CAN interface) or allow the active mode in the profile
(`[active] enabled = yes`), which makes the tracer acknowledge frames and send a keep-alive message.

### Bus side

One green terminal **H / L / G** per channel:

- **H** = CAN_H, **L** = CAN_L
- **G** = bus ground (e.g. minus of the ECU's power supply, CAN_GND = DB9 pin 3).
  The bus side is isolated from the display board; without G the transceiver has no reference.

### Pins not to use

| Pin | Reason |
|---|---|
| IO46, IO47, IO48 | do not output SPI on this board (used on-board; verified with a logic analyser) |
| IO36 | the firmware outputs a 1 kHz test signal there (sign of life) |

### Lessons learned

- **Common ground is essential.** Without the GND wire MISO floats and all registers read 0x00,
  although clock and chip select look fine on a logic analyser.
- After start-up the firmware checks the SPI link of the active channel (reset values, RAM test,
  bit timing read-back). If it fails, the channel button turns **red**.

## SD card configuration

Without any configuration file the tracer works as a hex tracer: Classic CAN 500 kbit/s,
sample point 75 %, listen-only, channel CAN_0, Wi-Fi and event trace disabled.

**Without an SD card** the tracer starts the same way, but a large red notice "NO SD CARD" is
shown over the table (tap it to hide it; a short notice stays in the status line). The Log, Wi-Fi,
Active and EVT buttons are disabled. The card is only mounted at start-up: insert it and restart.

Examples with invented data are in [`sdcard_example/`](sdcard_example). Copy them to the root
directory of the card and adapt them.

| File | Content | if missing … |
|---|---|---|
| `TRACER.CFG` | start channel, Wi-Fi, optional NTP server and time zone | CAN_0, Wi-Fi button disabled |
| `C0.CFG` | profile of channel CAN_0: name, bus parameters, DBC file, event trigger, active mode | hex tracer, Classic 500k / SP 75 % |
| `C1.CFG` | profile of channel CAN_1: same keys as `C0.CFG` | same as above |
| `*.DBC` | DBC file referenced by `dbc =` in `C0.CFG` / `C1.CFG` (both may use the same file) | raw hex only, event trace disabled |

- **8.3 file names** (FAT without long file names), e.g. `MYBUS.DBC`.
- **Read only at start-up.** Changes take effect after a restart; the card is never read during recording.
- **One profile per channel:** CAN_0 always uses `C0.CFG`, CAN_1 always `C1.CFG`. The channel button
  (CAN 0 → CAN 1 → DUAL) switches the profile with the channel; the field next to it shows the `name` of
  the profile of the channel shown in the table. In DUAL mode this field is a button: tap it to show the
  other channel (eye symbol, blue = CAN 0, purple = CAN 1). Both channels are recorded either way.
- Up to firmware v0.1.3 the profiles were called `DBC1.CFG` / `DBC2.CFG` and could be switched
  independently of the channel (`start_profile` in `TRACER.CFG`). These files are no longer read:
  rename them to `C0.CFG` / `C1.CFG`. A remaining `start_profile` line is reported and ignored.

### Syntax

- INI: sections `[name]`, lines `key = value`, comments start with `;` or `#` (also after a value).
- Keys are case-insensitive. Numbers decimal or hex (`0x…`), decimal point `.`.
  Booleans `yes`/`no` (also `1`/`0`, `true`/`false`).
- CAN IDs: `0x123` = 11 bit, `0x1ABCDE00x` (suffix `x`) = 29 bit. For the event trigger the message
  name from the DBC is accepted as well.
- Values in `"…"` are taken literally (e.g. a password containing `;` or `#`).
- Problems are shown in the status line during the first 90 s after start (`CFG: …`) and in
  `/api/ids` → `cfg.msgs`. They name file, line and key, never values or DBC content.
- Error in `[profile]` or `[bus]`: the profile falls back to hex tracer, Classic 500k, listen-only,
  event trace and active mode disabled; the button shows `name!`. Listen-only never sends
  (no ACK, no error frames), so a wrong bit rate cannot disturb the bus.
- Error in `[event]` or `[active]`: only the event trace or the active mode is disabled.
- Unknown keys and sections are reported and ignored.

### TRACER.CFG

| Section | Key | Meaning | Default |
|---|---|---|---|
| general | start_channel | 0 = CAN_0, 1 = CAN_1, 2 = DUAL (both channels) | 0 |
| wifi | ssid, password | Wi-Fi credentials (**plain text on the card**) | – (Wi-Fi button disabled) |
| wifi | ntp_server | NTP server (IP or name) | gateway from DHCP |
| wifi | timezone | POSIX TZ string, e.g. `CET-1CEST,M3.5.0,M10.5.0/3` | `CET-1CEST,M3.5.0,M10.5.0/3` |

### C0.CFG / C1.CFG

| Section | Key | Meaning | Default / range |
|---|---|---|---|
| profile | name | display text, file header | `C0` / `C1`, max. 10 characters |
| profile | dbc | DBC file (8.3) | none |
| bus | mode | `classic` / `fd` | classic |
| bus | bitrate | nominal bit rate in bit/s | 500000 |
| bus | sample_point | nominal sample point in % | 75 (50..90) |
| bus | sjw | synchronisation jump width in % of the bit | 25 |
| bus | data_bitrate | fd only: data phase bit rate in bit/s | required for fd |
| bus | data_sample_point | fd only: data phase sample point in % | 80 |
| bus | iso_fd | ISO CAN FD (`yes`) or non-ISO (`no`) | yes |
| event | message | message name from the DBC or ID | required for event trace |
| event | signal | signal name from the DBC | required for event trace |
| event | trigger_above | event when the value rises above (physical unit) | required |
| event | arm_below | re-armed when the value falls below (hysteresis) | required, < trigger_above |
| event | pre_s / post_s | seconds before / after the event | 10 / 10 (1..30) |
| event | max_files | maximum number of event files per switch-on | 100 |
| active | enabled | allow active mode | no |
| active | id | keep-alive message ID | required if enabled |
| active | cycle_ms | keep-alive cycle | 100 (10..10000) |
| active | data | payload in hex, length = DLC | required if enabled |

**Bit timing** is calculated from bit rate and sample point (MCP2518FD, SYSCLK 40 MHz): smallest
possible prescaler, sample point rounded to whole time quanta. Bit rates that cannot be represented
exactly are rejected. The effective sample point is written to the file header.

**Active mode** makes the tracer acknowledge frames and send one keep-alive message cyclically,
so that a single ECU stays awake without the rest of the network. Only enable it if you know the
network management of that ECU.

### Supported DBC subset

- `BO_` (11/29 bit), `SG_` (Intel/Motorola, signed/unsigned, factor, offset, min/max, unit, 1..64 bit),
  `VAL_` value tables, `BA_ "VFrameFormat"` (CAN FD), DLC up to 64.
- Ignored: `CM_`, `BU_`, `BA_DEF_`, other attributes, `VAL_TABLE_`, signal groups.
- Not yet supported (signals are skipped and reported): multiplexed signals, float signals (`SIG_VALTYPE_`).

## Recording files

| File | Written when | Content |
|---|---|---|
| `Cn_nnnn.CSV` | REC is on; a new file every 1 GiB | all frames of channel CAN_*n* (`C0_` = CAN_0, `C1_` = CAN_1) |
| `En_nnnn.CSV` | EVT is armed and the trigger in the profile of CAN_*n* fires | frames of that channel from `pre_s` before to `post_s` after the event |

- **Numbering:** REC starts with the lowest number *nnnn* for which both `C0_nnnn.CSV` and
  `C1_nnnn.CSV` are free, also when only one channel is recorded. A number therefore stands for one
  recording; with two channels (DUAL, see below) both files have the same number. Event
  files are numbered per channel. Existing files are never overwritten.
- While an event file is being written it is called `En_nnnn.TMP`; it is renamed to `.CSV` when complete.
- **Card full or write error:** REC stops on all channels, and a red notice with the reason and the time is shown
  over the table (tap it to hide it; a short notice stays in the status line until REC is started again or the
  logs are deleted). The reason is also in the [error memory](#error-memory). The files then have no closing
  line, and the last line may be cut off.
- Firmware up to v0.1.3 wrote `CAN_nnnn.CSV` and `EVT_nnnn.CSV`. These files are still listed, can be
  downloaded and are removed by "Delete all logs".

Format: one frame per line, columns `time_s;id;fmt;dlc;data`, e.g.

```
12.345678;123;STD;8;01 02 03 04 05 06 07 08
```

- `time_s`: seconds since start-up, hardware timestamp of the start of frame (MCP2518FD).
- `id`: hex, 3 digits for 11 bit; 8 digits with prefix `x` for 29 bit.
- `fmt`: `STD` (Classic CAN) or `FD`.
- Lines starting with `#` are comments: file header with channel (`CAN_0`/`CAN_1`), firmware version,
  profile, bus parameters, DBC file name and CRC32, wall-clock time (if NTP is available), loss markers,
  active mode switches and the closing line of a recording:

```
# Start time 2026-12-14 10:00:00.000 CET (NTP) at time_s=12.709730, timestamps hardware (MCP2518FD, start of frame), channel CAN_1, firmware v0.1.4 (ELF 1a2b3c4d5), Profile ...
# Time 2026-12-14 10:00:02.634 CET (NTP) at time_s=15.343563            (only if NTP arrived after the start)
# LOSS: 40 frames dropped directly before this line (receive queue full)
# LOSS: 60 lines dropped (SD buffer full), time_s=71.000000 to 71.064340
# LOSS: CAN chip FIFO overflow (>=1 frame), gap within the next 28 lines (FIFO depth)
# MODE: active mode on from this line (ACK + keep-alive); CAN controller switched after the previous line, no reception for a few ms
# MODE: active mode off from this line (listen only); CAN controller switched directly after the previous line, reception not interrupted
# End: REC stopped, 20134415 lines since REC start, LOSSES: none
```

  No `# LOSS:` line and `LOSSES: none` in the closing line means the recording is complete.
  A `# MODE:` line is not a loss marker: the active mode was switched on or off between the previous line
  and this one. Switching on, the CAN controller passes through its configuration mode and receives nothing
  for a few milliseconds; frames sent on the bus in that moment are not in the recording. (A single ECU that
  only the tracer acknowledges repeats an unacknowledged frame, so usually nothing is missing.) Switching
  off goes directly from normal to listen-only mode (allowed by the MCP25XXFD Family Reference Manual,
  DS20005678, section 2.1): the controller keeps its receive FIFO and keeps receiving. Only if that fails
  does it fall back to the configuration mode, and the line then reads like the one for switching on.
  The firmware version in the header is the `git describe` result at build time (`v0.1.4` for a release,
  e.g. `v0.1.4-3-g1a2b3c4` for a build between releases, `-dirty` if the source had uncommitted changes),
  followed by the start of the SHA-256 of the ELF file, which identifies the exact build (same value as
  `fw.elf` in `/api/ids`). Firmware up to v0.1.3 writes no version.
  Firmware before 14.12.2026 wrote these lines in German (and without the channel); the check tools read both.

### Dual-channel mode (DUAL)

The channel button cycles **CAN 0 → CAN 1 → DUAL**; `start_channel = 2` in `TRACER.CFG` starts in DUAL.
Switching is blocked while REC, EVT or the active mode is on. In DUAL both MCP2518FD receive at the same
time, and each channel has its own path from the chip to the card: its own receive queue (a flood on one
bus cannot push out frames of the other), its own 8 MB SD buffer and its own file.

- **REC** writes `C0_nnnn.CSV` and `C1_nnnn.CSV` with the same number, each with its own header (channel,
  profile `Cn.CFG`) and a closing line with the losses of that channel.
- **EVT** arms the trigger of each channel from its own profile and writes `E0_nnnn.CSV` / `E1_nnnn.CSV`;
  a channel whose profile has no `[event]` section takes no part.
- **Active mode** switches every channel whose profile has an `[active]` section; each sends its own
  keep-alive message. If both channels are connected to the **same** bus, enable `[active]` in only one
  profile: otherwise two nodes send the same keep-alive message. If both profiles use the same keep-alive
  ID and cycle, the second channel sends half a cycle later, so that the two never start in the same bit
  (identical frames would merge into one, different data would cause bit errors).
- **Display:** the table shows one channel. The profile field becomes a button (eye symbol, blue = CAN 0,
  purple = CAN 1): tap it to show the other channel. The status line starts with the channel shown; its
  IDs, rate and drops belong to that channel, REC shows the lines of both files (`REC x + y lines`).
- **Web page:** buttons CAN 0 / CAN 1 next to the profile choose the channel shown on the page (only on
  the page, the tracer is not switched). `/api/ids?ch=0|1` and `/api/frame?…&ch=0|1` select the channel;
  without `ch` the channel shown on the display is used. `mode` is `CAN0`, `CAN1` or `DUAL`, `ch` the
  channel of the list, `view` the channel on the display.
- **Diagnostics in `/api/ids`:** `log` = recording of CAN_0, `log1` = recording of CAN_1, `evt.ch[n]` =
  event trace of CAN_*n*, `dual` = receive counters of CAN_1 (`rx` frames read, `q_rx` taken from the
  queue, `q_drops` dropped because the queue was full, `q_marked` sum of the loss marks carried by the
  frames – must equal `q_drops` –, `q_bad` frames with the wrong channel or a timestamp going backwards –
  must stay 0).

With both channels on the same bus, both files contain the same frames, except the keep-alive frames
(received only by the other chip) and the frames sent while a switching controller was not receiving
(1–2 ms when the active mode is switched on, seen only by the other chip). On the test bench (Classic CAN
500 kbit/s, ~917 frames/s) a 1000-second recording had 916,704 identical frames in both files with a
timestamp difference of 1 µs (median, at most 6 µs); see the bus flood test below for the result under
load. These tests were made with the dual-channel test firmware of 16./17.12.2026, which used the same
receive and recording path; from 17.12.2026 DUAL is part of the normal firmware.

## Wi-Fi and web page

Wi-Fi is switched on with a button on the display (off by default) and connects to the network
from `TRACER.CFG`. The IP address is shown on the display. The web page is **read-only**:
no CAN transmission, no switching, no deleting.

| URL | Content |
|---|---|
| `/` | web page: live messages, decoded signals, list of recordings |
| `/api/ids[?ch=0\|1]` | JSON: message list with rates, status, configuration summary, firmware (`fw.ver`, `fw.elf`), receive diagnostics (`rd`, see below); `ch` only in DUAL |
| `/api/frame?id=…&ext=0\|1[&ch=0\|1]` | JSON: last frame of one message (decoded if a DBC is loaded) |
| `/api/logs` | JSON: files on the SD card |
| `/log/<name>` | download of a recording (blocked while REC is running) |
| `/api/errors` | JSON: error memory (last 16 problems, see below) |

`rd` describes how the receive task reads the CAN controller: it fetches all frames that one status
read of the MCP2518FD reports as waiting (`batch`: enabled; `sta`: number of status reads since start,
compare with the frame counter). Because the FIFO index in that status can be wrong (MCP2518FD
errata, DS80000789), every further frame of such a batch must carry a newer hardware timestamp than its
predecessor; an older object is not used and not released (`stale` counts these cases). `ci_bad`
counts inconsistent status reads; both fall back to reading one frame at a time. `spi_khz` is the actual
SPI clock, `spi_chk` / `spi_err` the running wiring checks and how many of them failed.

### Error memory

The tracer keeps the last 16 problems in a small RAM area that survives a software reset, a crash
and a watchdog reset (not a power cycle). It answers "what went wrong?" afterwards, e.g. why a
recording stopped. Entries contain only causes and numbers, never CAN data. Read them with
`/api/errors` (oldest first); `/api/ids` → `err` shows only `boot` and `total`.

| Field | Meaning |
|---|---|
| `boot` | start counter since the memory was last cleared (power cycle or new firmware layout) |
| `kept` | `true`: entries from earlier starts were kept |
| `total` | entries created since cleared (older ones beyond 16 are overwritten) |
| `entries[].src` | `boot` (start + reset reason), `sd` (recording), `evt` (event trace), `can` (controller, SPI, FIFO, receive queue, time base), `cfg` (configuration notes), `wifi` |
| `entries[].code` | numeric detail: `errno`, ESP-IDF error code, reset reason, Wi-Fi reason or channel |
| `entries[].count` | how often the same message occurred in this start (`t_ms` first, `last_t_ms` last time, ms since start) |
| `entries[].time` | local time of the first occurrence if NTP time was available, otherwise `null` |
| `entries[].txt` | short description, e.g. `REC C0_0003.CSV aborted: write failed (I/O error)` |

The memory is not written to the SD card: it must also work when the card is the problem.

## Prebuilt firmware (no ESP-IDF needed)

Each [release](../../releases) contains a single merged
image `can_tracer_vX.Y.Z_esp32p4_merged.bin` (bootloader, partition table and application) and its
SHA-256 checksum. Flash it to address `0x0` with [esptool](https://github.com/espressif/esptool):

```
pip install esptool
python -m esptool --chip esp32p4 -p COMx write_flash 0x0 can_tracer_v0.1.0_esp32p4_merged.bin
```

- Connect the PC to the connector labelled **"USB"** on the display board. Use a port that delivers at
  least 800 mA, preferably USB-C or USB 3.x: even flashing draws about 550 mA, more than a USB 2.0 port
  has to deliver (see [Power supply](#power-supply)).
- The image is built for **ESP32-P4 chip revision v1.x** (esptool prints the revision when it
  connects). Chips of revision v3.x need a build from source with the matching chip revision setting.
- The SD card files (`TRACER.CFG`, `C0.CFG`, `C1.CFG`, `*.DBC`) are not part of the image; see
  [SD card configuration](#sd-card-configuration).

## Building and flashing

Requires **ESP-IDF 5.5.4**. The ROM cache write-back fix from ESP-IDF 5.5.5 is already included
(`components/esp_rom`). Newer IDF versions are untested.

```
idf.py set-target esp32p4
idf.py build
idf.py -p COMx flash
```

Dependencies are fetched by the IDF component manager (`main/idf_component.yml`); the versions are
pinned on purpose (Waveshare BSP 2.0.0, esp_lvgl_port < 2.9, esp_hosted 1.4.7 matching the factory
firmware of the ESP32-C6).

The build directory name selects a test variant (see `main/CMakeLists.txt`): `build` is the normal
firmware; `build_sdt`, `build_vt`, `build_evt`, `build_flood`, `build_swts`, `build_dbct` are test
builds (SD stress test, loss test, event test, bus flood test, software timestamps, DBC parser
comparison). The dual-channel test builds `build_dual` / `build_flood_dual` of 16./17.12.2026 are no
longer needed: DUAL is part of the normal firmware (see [Dual-channel mode](#dual-channel-mode-dual)),
and the bus flood test in DUAL is `build_flood` with the channel button on DUAL.

Task layout: `mcp_rx` (reads the chips, highest priority) runs alone on core 1; `can_ingest` (frames into
the display model, event ring buffer and the SD stream buffer) runs on core 0 together with the display
(in DUAL `can_ingest2` does the same for CAN_1) and WLAN. Up to firmware 1b8ba5b both shared core 1, and
reading two chips left too little time for `can_ingest` during floods. Each receive queue holds 1600
frames (125 KB in PSRAM; up to v0.1.3 256 frames in internal RAM), enough for ~230 ms at ~6850 frames/s.
In the dual-channel test the two 20 KB queues in internal RAM had left only ~1 KB of DMA-capable internal
memory; an SD write then failed with an I/O error while the web server was answering a request.

The **bus flood test** (`build_flood`) is meant as a regression test before a release. On a bench where
the tracer is the only node besides the ECU that acknowledges frames, switch the active mode on: the
test firmware then switches it off for 0.3–4 s and on again for 4–10 s at random. While it is off, the
ECU repeats the frame it was sending because nobody acknowledges it (~3600–6850 frames/s at
500 kbit/s, depending on the frame length). Record with REC and check the file with the tools below:
every loss must be marked. On the test bench all floods (up to ~6850 frames/s) were recorded without
loss. With both channels recorded (dual-channel test firmware, only CAN_0 in active mode) and the receive
queues of 256 frames, a 30-minute run with ~200 floods up to ~6850 frames/s lost 27 frames on CAN_0 in a
single flood (marked) and none on CAN_1; with 1600 frames per queue a 38-minute run with 254 floods up to
~6800 frames/s and 509 switches lost nothing on either channel (both files written, all event files of
both channels contained in the recording of their channel). With both channels in active mode on the same
bus (normal DUAL mode, keep-alive messages half a cycle apart) a 1.9-hour run with 734 floods up to
~6850 frames/s lost nothing on either channel (9.9 million lines per file). Every switch appears as a `# MODE:` line; pauses directly before such a line are the ECU
going silent without acknowledgement, and a pause of up to 250 ms within the first lines after "active
mode on" is the ECU resuming its schedule after the flood (measured ~120 ms). `check_losses.py` does not
count either as a loss. The test firmware adds a measurement
line per switch (numbers only), summarised by `check_trace.py`:

```
# FLOOD TEST: cycle 12, active off for 2350 ms (planned); switch 1.9 ms, FIFO drained in 0.20 ms; last phase (on, 6412 ms): 5870 frames, 0 skipped, rx_busy max 18 %
```

`switch` is the time until the controller is in the new mode (switching on: it does not receive during
this time; switching off directly: it keeps receiving, the time includes waiting for the bus to be idle), `FIFO drained` the time to empty the receive FIFO
before switching, `skipped` the frames dropped because the receive queue was full, and `rx_busy max` the
highest share of time the receive task spent reading the CAN controller within 100 ms (headroom).

### Check tools

`tools/` contains scripts that check a recording without printing CAN content (Python 3, standard
library only). Each ends with a `VERDICT:` line and returns exit code 0 only if the check passed.

| Script | Checks | Verdict |
|---|---|---|
| `check_trace.py F:\C0_0004.CSV` | completeness: lines, broken lines, rate, gaps, loss markers, closing line | `COMPLETE` / `LOSSES` / `UNVERIFIED` |
| `check_losses.py F:\C0_0004.CSV [F:\E0_0001.CSV ...]` | every gap > 20 ms has a loss marker (or an active mode switch) and every marker has a matching gap (assumes a periodic bus) | `PASSED` / `FAILED` |
| `check_losses.py F:\C1_0004.CSV --modes-from F:\C0_0004.CSV` | dual-channel test with both channels on the **same** bus: the listening channel's file has no `# MODE:` lines, so its pauses are explained by the pauses of the partner file that end at an active mode switch | `PASSED` / `FAILED` |
| `check_timestamps.py F:\C0_0004.CSV [--bitrate 500000]` | no two frames closer than the previous frame lasts, no time going backwards | `PHYSICALLY PLAUSIBLE` / `TIMESTAMP ERRORS` |
| `check_fw.ps1 -Ip <address>` | which build directory matches the firmware running on the tracer (over Wi-Fi) | – |

The tools read recordings with English comment lines and with the German ones of firmware before
14.12.2026.

## Third-party components

| Path | Origin | License |
|---|---|---|
| `components/esp_hosted` | Espressif esp_hosted 1.4.7, **locally patched**: drop a packet instead of `assert()` when internal DMA memory runs out; changes marked `CAN-Tracer-Patch` | Apache 2.0 |
| `components/esp_rom` | Espressif ESP-IDF, backport of the ROM cache write-back fix from ESP-IDF 5.5.5 | Apache 2.0 |
| `components/bsp_extra` | Espressif / Waveshare board support extras | Apache 2.0 |
| managed components (LVGL, BSP, esp_lvgl_port, esp_wifi_remote, …) | fetched by the component manager | see each component |

## License

The CAN-Tracer code is released under the [MIT License](LICENSE).
Third-party components keep their own licenses (see above).
