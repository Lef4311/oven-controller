# oven-controller

Pin monitoring on an Arduino Uno (ATmega328P @ 16 MHz), streaming continuously
over USB serial (CDC, 115200 baud).

## Channels

- Digital inputs (internal pull-ups enabled): **D2, D3, D4, D5, D6, D8, D9, D10, D11**
- Analog inputs (10-bit ADC, VCC reference): **A0, A1**

## Output format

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

## Timing (measured on the target)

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

## Build & flash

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

## Reading the data

```
stty -F /dev/ttyACM0 115200 raw -echo
cat /dev/ttyACM0
```

The first line after opening the port is a fragment of an in-flight line —
discard it.

## Monitoring the inputs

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

## oven-loop-test/

Diagnostic sketch used to characterize the sampling loop and the serial cost
(loop counter + sample/print split timings). Not the production firmware.
