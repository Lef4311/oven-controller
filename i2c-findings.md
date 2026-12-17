# Oven I2C Bus — Findings (2026-12-15)

Passive sniffing of the oven's I2C bus with the Uno (328P) sniffer. All runs on 2026-12-15, bus ~25 kHz SCL, ~450 STARTs/s, ~70–75 KB/s raw stream (~4.4 MB per 60 s).

## Setup

- **Sniffer**: `i2c-capture/i2c-capture.ino` (user's verbatim sketch) on the Uno, `/dev/ttyACM0` @ 1,000,000 8N1. Passive: A0 = SCL (PC0), A1 = SDA (PC1) floating inputs; PCMSK1 = 0x03; every pin-change edge streams one raw 2-bit state (bit0 = SCL, bit1 = SDA) through a 1024-byte ring buffer.
- **Decoder**: `i2c_decode.py` — replay (`FILE`), `--summary` (per-address ACK/NACK), or live. START = SDA falls while SCL high; STOP = SDA rises while SCL high; each byte samples on 8 SCL rising edges MSB-first, 9th = ACK (`a`/`n`).
- **Capture procedure** (`/tmp/cap1min.py`): opening the port asserts DTR → 328P auto-reset (ring buffer starts empty). A settle phase discards all bytes until the first true START (state 3→2), so the file starts exactly at `03 02` — no stale kernel/16U2-buffer data, no misaligned head. Then a 60 s window. The decoder drops an unclosed tail at EOF.
- **Vector-table gotcha**: on this board the verbatim `ISR(PCINT1_vect)` (vector word 4) is the working form — this toolchain's `iom328p.h` has the old layout without an INT2 slot. Binding the handler to `__vector_5` (word 5) yields 0-byte captures. Don't "fix" the sketch to `__vector_5` (the opposite applies to `oven-controller.ino`).

## Addressing

Standard **7-bit** I2C. Decoder hex values are raw 8-bit wire bytes: `wire = addr<<1 | R/W` (LSB = direction). 0x38 = wire 0x70 (W) / 0x71 (R); 0x3A = 0x74 / 0x75.

## Focus: 0x38 (wire 0x70)

Standing instruction: **analyses focus on 0x38 only.**

- Dominant bus traffic: **~165–170 write transactions/s** in every run.
- Every write is `00 XX …` to **register 0x00**: value **0x0026 (~70%)** or **0x004C (~30%)**, plus a 4th byte that **climbs slowly with real time** (00 → 01 → 02 → 04 across successive runs) — a counter/timer, not stimulus-driven.
- **~99.7% address-ACK** (~30–35 NACK per minute).
- **Read phase (0x71) is rare**: exactly one in the whole 1-min run5: `S 71a 40a 00a 01n … P` — register 0x40, slave returns 0x00, 0x01 (master NACKs to end the read), then 5 unclocked trailing bytes before STOP.
- Button presses on the oven keypad did **not** change 0x38's rate or pattern.

## Whole bus (run5, button-press run, 60 s)

Wire byte → 7-bit address, direction, total / ACK / NACK:

| wire | 7-bit | dir | total | ACK | NACK |
|------|-------|-----|-------|-----|------|
| 0x70 | 0x38 | W | 10153 | 10118 | 35 |
| 0x71 | 0x38 | R | 1 | 1 | 0 |
| 0x74 | 0x3A | W | 6817 | 6723 | 94 |
| 0x80 | 0x40 | W | 7412 | 7407 | 5 |
| 0x81 | 0x40 | R | 379 | 379 | 0 |
| 0x82 | 0x41 | W | 69 | 69 | 0 |
| 0x60 | 0x30 | W | 259 | 259 | 0 |
| 0x68 | 0x34 | W | 163 | 0 | 163 |
| 0x69 | 0x34 | R | 2 | 2 | 0 |
| 0xC0 | 0x60 | W | 760 | 671 | 89 |
| 0xC1 | 0x60 | R | 1 | 1 | 0 |
| 0xE0 | 0x70 | W | 158 | 158 | 0 |
| 0x78 | 0x3C | W | 42 | 0 | 42 |
| 0xE8 | 0x74 | W | 45 | 0 | 45 |
| 0xA0 | 0x50 | W | 52 | 52 | 0 |
| 0x51 | 0x28 | R | 2 | 2 | 0 |
| 0x20 | 0x10 | W | 5 | 5 | 0 |
| 0x38 | 0x1C | W | 1 | 1 | 0 |
| 0x50 | 0x28 | W | 1 | 1 | 0 |
| 0xD0 | 0x68 | W | 1 | 1 | 0 |
| 0x00 / 0x01 | 0x00 | W/R | 11 / 1 | all ACK | |
| 0x04 | 0x02 | W | 1 | 1 | 0 |

Notes:

- **0x3A**: steady ~113/s, writes of `90 00 00 00` + a 4-byte block + 2-byte suffix (~200 distinct payloads).
- **0x40** is the only device read regularly (379 reads/min, always ACKed).
- **Never-ACKed group** 0x34 / 0x3C / 0x74: the master keeps driving data bytes *after* the address NACK instead of STOPping — not clean I2C; the 0x34 group mirrors the 0x28 read (0x51) payloads.
- **0xC0 (0x60)** is the only address whose behavior visibly changed during the button-press run: 89 NACKs (vs a near-0 rate in the earlier quiet captures) — the likely signature of the keypresses, if any.

## Runs on disk (`i2c-capture/`)

| file | window | content |
|------|--------|---------|
| `capture-20261215-035551.bin` | 20 s | first baseline; 9,082 txns, 15 addresses |
| `capture-1min-20261215-041054.bin` | 60 s | run 1; 0x38 quiet window (61 payloads) |
| `capture-1min-20261215-041322.bin` | 60 s | run 2; 0x38 = 10,164 (314 payloads) |
| `capture-1min-20261215-041849.bin` | 60 s | run 3; 0x38 = 10,141 (174 payloads) |
| `capture-1min-run4-20261215-042517.bin` | 60 s | clean-START file, superseded (no button presses) |
| `capture-1min-run5-20261215-042711.bin` | 60 s | run 5, **button presses**; 26,659 txns |

Extracted 0x38 transaction listings: `txns_0x38_1min.txt`, `txns_0x38_1min_b.txt`, `txns_0x38_1min_c.txt`, `txns_0x38_run5.txt`, plus the 0x38+0x3A dump from the 20 s capture in `txns_0x38_0x3A.txt`.

## Open questions

- What 0x38 register 0x00 holds (0x0026/0x004C) and what the climbing 4th byte counts.
- What the rare 0x38 read (register 0x40 → 0x00/0x01) reports.
- Whether the 0xC0 NACK spike is the keypad response or coincidental drift — needs a paired run (presses vs no-presses) to confirm.
- Identity of the never-ACKed 0x34/0x3C/0x74 group.
