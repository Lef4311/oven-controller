# oven-controller

Arduino Uno (ATmega328P @ 16 MHz) between the oven's main board and its
keypad: it **simulates key presses** on the scanning keypad matrix and
**reads the four mode LEDs** from the oven's I2C bus.

Current firmware: **`oven-key-v3/`** (v3.8). Everything else in the repo is
earlier work and diagnostic tools (see the end of this file).

## Wiring

| Uno | oven | Uno side |
|-----|------|----------|
| D2-D6 | keypad rows 1-5 (driven by the oven, active LOW) | input only, never driven |
| D8-D11 | keypad columns 1-4 (oven inputs with pull-ups) | open-drain: hi-Z or LOW, never HIGH |
| A0 | I2C SCL | input only (passive sniffer) |
| A1 | I2C SDA | input only (passive sniffer) |
| GND | logic ground | common ground |

D0/D1 are the USB serial link; never connect them to the oven.

## Build & flash

```
arduino-cli compile -b arduino:avr:uno oven-key-v3
arduino-cli upload  -b arduino:avr:uno -p COM4 --verbose oven-key-v3
```

(`-p /dev/ttyACM0` on Linux.) Keep `--verbose`: a quiet upload can exit 0
without writing. Opening the serial port resets the Uno; wait for the
`BOOT oven-key v3.8` line.

## Host module (`host/oven.py`)

Python 3 + pyserial (`pip install pyserial`). The port is auto-detected
(Arduino USB vendor id 2341); pass `--port` / `port=` to override.

```
python host/oven.py press 2 2      # one clean tap, then prints the LED state
python host/oven.py watch          # print LED changes until Ctrl-C
python host/oven.py status
python host/oven.py shell          # interactive: "2 2", "leds", "watch", "?", "q"
```

```python
from oven import Oven
with Oven() as oven:
    oven.press(2, 2)            # ~150 ms tap, always released
    oven.leds                   # {'1/1': False, '2/2': True, ...}  live, blinks
    oven.selected               # '2/2' while its LED blinks, else None (stable)
    oven.on_led = lambda o: print(o.leds)   # called from the reader thread
```

Opening the port resets the Uno (~1.6 s until `BOOT`), so open it once and
keep the `Oven` object. `close()` always releases the key.

## Browser GUI (`host/gui.py`)

```
python host/gui.py               # then open http://127.0.0.1:8080
python host/gui.py --port COM4 --http 8080
```

A local web server (standard library + pyserial) with one page
(`host/gui.html`): the four mode LEDs live (blinking, the selected one
outlined), a 5 x 4 keypad where one click is one tap, and an event log. It
reconnects to the Arduino by itself. It binds to 127.0.0.1 only, because
the page presses real keys on the oven.

Key names are optional: put `host/keys.json` next to it, e.g.
`{"2/2": "Umluft", "2/3": "Grill"}`; unnamed keys show as `R/C`.

Endpoints: `GET /events` (Server-Sent Events, JSON state), `GET /state`,
`GET /keys`, `POST /press` with `{"row": 2, "col": 3}`, `GET /programs`,
`POST /programs` (`{"name", "segments", "old_name"}`), `POST /programs/delete`,
`POST /program/start` (`{"name"}`), `POST /program/stop`.

## Firing curve (Brennkurve)

Each segment is entered on the keypad exactly as by hand, started, and
watched until the oven reports its end; then the next segment follows:

```
Time 1 -> HHMM -> Enter     ramp time
Time 2 -> HHMM -> Enter     hold time
t1     -> temp -> Enter     target temperature (deg C)
Start  -> wait until the oven is idle again -> next segment
```

- In the GUI: section "Brennkurve". Several named curves (e.g. "585 Gold"):
  pick one in the list, edit name and segments, Speichern, Neu, Löschen;
  Brennkurve starten runs the selected curve, Abbrechen presses Stop. Curves
  are saved to `host/programs.json` (not in git: your own data; an old
  single-curve `program.json` is taken over as "Kurve 1"). Keypad buttons and
  the curve editor are locked while a curve runs.
- From the command line: `python host/firing.py curve.json`
  (`--dry` prints the key sequence only); Ctrl-C aborts and presses Stop.
- Times accept `01:30`, `0130` or plain minutes (`90`).
- End detection uses the `ST` lines: running = bit `02` of status1 (`02`/`22`
  while running, `00` idle and in the blank frame after Enter). Status2 is
  only a display symbol (`0A` and `02` both seen at idle). The Time 1 /
  Time 2 LEDs show ramp / hold.

Verified 2026-12-17 with a 2-segment test curve (00:01/00:01/50 C,
00:01/00:01/60 C): both segments entered, started and ended correctly. Abort
during a running segment also verified: Stop is pressed and the oven goes idle. Note: the oven extends the ramp until
the temperature is reached (first test: ramp LED 157 s for a 1 min ramp).

## Serial protocol

**1,000,000 baud** 8N1 (since v3.3; earlier firmware used 115200).
One command per line (`\n` or `\r`).

| send | reply | meaning |
|------|-------|---------|
| `R C` | `A R C FOLLOW` | press key row R (1-5) / column C (1-4) |
| `0 0` | `A 0 0` | release |
| - | `A 0 0 TIMEOUT` | auto-release 3 s after the last `R C` |
| `?` | `S ...`, `I ...`, `LED ...`, `ST ...` | status; also re-sends the LED and ST lines |
| `I1` / `I0` | `A I1` / `A I0` | raw I2C lines for 0x38-0x3B on / off (default off) |
| `IA` | `A Ia` | raw I2C lines for all addresses |
| `C R C` | edge list, `CE ...` | diagnostic: hold R/C as a mirror ~2.5 s and record row edges |
| `C 0 0` | edge list, `CE ...` | diagnostic: drive nothing, record a real press |
| `MP` / `MF` / `MA` | `A M...` | force PREDICT / FOLLOW / auto mode (FOLLOW is the default) |
| - | `BOOT ...` | the board reset |

**A key press is a tap:** send `R C`, then `0 0` about 150 ms later. That is
what a real finger does and it registers cleanly. Holding a key for 1-2.5 s
made the oven pause its scan or show an error.

Key map (`host/keys.json`, verified on the oven 2026-12-17 except where noted):

| row \ col | 1 (D8) | 2 (D9) | 3 (D10) | 4 (D11) |
|---|---|---|---|---|
| 1 (D2) | t1 | ? | ? | ? |
| 2 (D3) | Time Start | Time 1 | Time 2 | Start (not tested) |
| 3 (D4) | 7 | 4 | 1 | Stop |
| 4 (D5) | 8 | 5 | 2 | 0 |
| 5 (D6) | 9 | 6 | 3 | Enter (not tested) |

Digits are entered after t1 (t1, 1, 3, 4, 6 shows "1346"). 1/2-1/4 are unknown.

### LED lines

```
LED <1/1> <2/2> <2/3> <2/1> <b3b4>
LED 0 1 0 0 0002
```

Sent on every change of the four mode LEDs (`1` = lit), named by the key that
selects them, plus the raw bytes in hex. Only one LED is lit at a time and it
blinks (0.4 s on / 0.4 s off), so a line arrives about every 0.4 s while one is
selected. The selection clears by itself after a while. The sniffer pauses
while a key is held, so the first LED line follows a tap by ~0.3 s.

### ST lines (oven status)

```
ST <s1> <s2> <d0d1d2d3d4>
ST 22 02 0000F5EE01
```

On every change of the 0x3A display frame `90 00 <s1> <d0..d4> <s2>`:
`s1` bit `02` = a segment is running (`02`/`22` while running, `20` just
before the end, `00` idle); `s2` = a display symbol (`0A` or `02` at idle,
`00` in the blank frame after Enter); `d0..d4` = the display's segment
bytes (digits, not decoded yet).

### Raw I2C lines (`I1` / `IA`)

```
I 70a 00a 26a 00a 02a P
```

Wire bytes (address byte = 7-bit address << 1 | R/W), `a`/`n` = ACK/NACK,
`P` = ended by STOP, `-` = ended by a repeated START.

## How it works

**Keypad scan** (measured with `scan-capture/`): 12.5 us slots, rows back to
back with no gap, active LOW:

```
+0      D4 released
+25.0   D3 low 12.5 us   (row 2)
+37.5   D2 low 12.5 us   (row 1)
+50.0   D6 low 12.5 us   (row 5)
+62.5   no row
+75.0   D5 low 12.5 us   (row 4)
+87.5   D4 low ~21 us, or 25 ms after the last sweep (row 3)
```

3 sweeps per burst, a burst every 25 ms. A column must go LOW as its row goes
LOW and release when the row ends, or the next row sees a ghost key. An ISR
needs ~1.7 us just to start (why v2.x failed), so v3 uses no ISR: while a key is
held, interrupts are off and an assembly loop mirrors the row onto the column
within ~0.4 us.

**I2C** (~25 kHz, nearly 100 % busy): SCL high pulses are only 2.2-3.4 us, so
a pin-change ISR loses bits (the garbled data in the earlier captures). An
assembly polling loop samples every <= 0.56 us; decoding and output happen in
the >= 7.5 us SCL-low phase. Traffic at idle:

| 7-bit | frame | meaning |
|-------|-------|---------|
| 0x38 | `00 26 <b3> <b4>` | LED driver. 1/1 = b4.0, 2/2 = b4.1, 2/3 = b3.1, 2/1 = b3.0 |
| 0x3A | `90 00 <s1> <d0..d4> <s2>` | display + status (see ST lines) |
| 0x56 | write `08`, read 2 bytes | idle poll; while running more registers (e.g. `32 00` = 50, the target temperature) |
| 0x50 | EEPROM-like reads | only while running |

Captures of a segment entry and a test run: `captures/2026-12-17/`.

## Other sketches and tools

- `scan-capture/`: passive keypad scan timing capture (drives nothing).
- `v22/`, `from-claude/`, `oven-bisect/`, ...: earlier v1/v2 key-simulation
  attempts (ISR based, too slow).
- `i2c-capture/`, `i2c-key-hybrid/`, `i2c_decode.py`, `i2c-findings.md`:
  earlier I2C sniffing (pin-change ISR, loses bits).
- `oven-controller.ino` + `monitor.py`: the original pin monitor, documented
  below.

## Legacy: pin monitor (`oven-controller.ino`)

Pin monitoring on an Arduino Uno (ATmega328P @ 16 MHz), streaming continuously
over USB serial (CDC, 115200 baud).

### Channels

- Digital inputs (internal pull-ups enabled): **D2, D3, D4, D5, D6, D8, D9, D10, D11**
- Analog inputs (10-bit ADC, VCC reference): **A0, A1**

### Output format

One line per sample, space separated, no headers, no labels:

```
t  D2 D3 D4 D5 D6  D8 D9 D10 D11  A0 A1
```

- `t` — microseconds since boot. 1 µs resolution, zero jitter: a free-running
  Timer1 counter (16 MHz / 16) read directly, 16-bit wrap accumulated into
  32 bits, no interrupts. The timestamp is taken at the *start* of each sample.
- `D*` — 0/1
- `A*` — 0–1023

`<t>` wraps at 2^32 µs ≈ 71 minutes; the host can track continuity by the
deltas between consecutive lines.

### Timing (measured on the target)

The digital pins are latched in three direct port reads (a few ns). The two
ADC conversions dominate the sample block: **~450 µs** measured per sample.

Serial is a **sanity check, not a fast channel**: one full line is printed per
sample, and the print self-throttles the loop (no samples are dropped). On
this PC the USB-CDC link delivers bytes at ~150–170 µs each, so a line costs
~3–5 ms and **line spacing is ~4–6 ms (~170–250 lines/s)**. If faster
monitoring ever matters, gate or shorten the print — the samples (`t` +
values) are what the board guarantees, not the line arrival rhythm.

The board may occasionally brownout-reset under oven load (the 328P is
powered through the 16U2's USB supply): `t` restarts at ~0 and a line can be
truncated or carry one garbage byte (0xF0) at the reset point. The host
should resync on any `t` going backwards. A 1.024 s watchdog additionally
recovers hangs.

### Build & flash

```
cd ~/pro/oven-controller
arduino-cli compile -b arduino:avr:uno --warnings none .
arduino-cli upload -p /dev/ttyACM0 -b arduino:avr:uno --verbose .
```

The Uno is USB-CDC: port is `/dev/ttyACM0`, group `uucp` (koyo is a member).
The sketch blocks in `setup()` until the host opens the port, so nothing is
emitted until a reader attaches — and after a re-open it restarts immediately.
`--verbose` on upload is worth keeping: a quiet `arduino-cli upload` can exit
0 without writing (avrdude "New upload port" only = the 1200-baud reset touch
never landed).

### Reading the data

```
stty -F /dev/ttyACM0 115200 raw -echo
cat /dev/ttyACM0
```

The first line after opening the port is a fragment of an in-flight line —
discard it.

### Monitoring the inputs

- **Live TUI** (recommended): `python3 monitor.py`
  One row per channel: current value, seconds since its last change,
  total change count, and a sparkline of recent samples (digital:
  ▁▃█ activity; analog: 0–1023 bar plus min/max). A banner appears
  whenever the board's `t` restarts (brownout reset). `q`/Esc quits,
  `Ctrl-C` too. Any Python ≥3.6.
- **Plain digest** (pipeable): `python3 monitor.py --plain`
  One line per 0.5 s: `uptime  D2:1 D3:0 … A0:275 A1:277`.
- **Logging while watching**: `python3 monitor.py --log oven.log`
  appends the raw stream to the file alongside the display.
- **Zero-setup**: `stty -F /dev/ttyACM0 115200 raw -echo && cat /dev/ttyACM0`
  for the raw stream, or
  `stty -F /dev/ttyACM0 115200 raw -echo && cat /dev/ttyACM0 | awk '{k=substr($0, index($0,$2)); if (k!=p) print; p=k}'`
  to print a line only when the 11 inputs (ignoring `t`) change.
- **Record then analyze**: `timeout 3600 cat /dev/ttyACM0 > oven.log`,
  then any script over the file — every value change carries its exact
  µs timestamp in `t`.

### oven-loop-test/

Diagnostic sketch used to characterize the sampling loop and the serial cost
(loop counter + sample/print split timings). Not the production firmware.
