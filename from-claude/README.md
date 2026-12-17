# oven-controller v2: keypad key-press simulation

There are three files:

- `oven-controller.ino`: firmware for the Arduino Uno
- `oven_keys.py`: control tool for the Linux PC
- `README.md`: this file

## 1. Build and flash (Linux, arduino-cli)

Arduino needs the sketch inside a folder with the same name:

```bash
mkdir -p oven-controller && cp oven-controller.ino oven-controller/

# one-time setup
arduino-cli core update-index
arduino-cli core install arduino:avr

arduino-cli compile --fqbn arduino:avr:uno oven-controller
arduino-cli upload  --fqbn arduino:avr:uno -p /dev/ttyACM0 oven-controller
```

One compiler warning is expected: "pcint2_log appears to be a misspelled signal handler". It is harmless; see the comment in the code.

**Unplug D8–D11 from the oven before uploading.** Until the new firmware starts, the old firmware drives those pins HIGH.

## 2. Run

```bash
sudo apt install python3-serial      # or: pip install pyserial
sudo usermod -aG dialout $USER       # once, then log out and back in

./oven_keys.py status
./oven_keys.py press 3 2             # row 3 (D4) / column 2 (D9), 0.3 s
./oven_keys.py press 3 2 --hold 2    # long press
./oven_keys.py press 3 2 --verify    # also checks the event log
./oven_keys.py shell                 # interactive
./oven_keys.py monitor               # raw firmware output
```

Use `--port /dev/ttyUSB0` if the Uno shows up there.

Row numbers: 1–5 = D2–D6, driven by the oven.
Column numbers: 1–4 = D8–D11, pulled LOW by the Uno.

## 3. Key names (once the mapping is known)

Create `keys.json`:

```json
{ "START": [3, 2], "UP": [1, 4], "DOWN": [2, 4] }
```

Then:

```bash
./oven_keys.py --map keys.json press START
./oven_keys.py --map keys.json shell      # then type: START, UP 1.0, ...
```

## 4. Serial protocol (115200 baud), if you script it yourself

| send  | reply          | meaning                                   |
|-------|----------------|-------------------------------------------|
| `R C` | `A R C`        | arm key; re-send at least every 3 s to keep holding |
| `0 0` | `A 0 0`        | release                                   |
| `?`   | `S R C L1`     | status                                    |
| `L0` / `L1` | `A L0` / `A L1` | event log off / on               |
| –     | `A 0 0 TIMEOUT`| auto-release after 3 s without a refresh  |
| –     | `BOOT ...`     | the board reset                           |

Event lines have 12 fields: `<t_us> D2 D3 D4 D5 D6 D8 D9 D10 D11 A0 A1`.
Opening the port resets the Uno, so open it once and keep it open.
