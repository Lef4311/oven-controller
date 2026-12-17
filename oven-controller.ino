/*
 * oven-controller — keypad matrix + I2C monitor, Arduino Uno
 * (ATmega328P @ 16 MHz, USB-CDC serial)
 *
 * Wiring (Uno side of the oven keypad / I2C bus):
 *   A0, A1   I2C bus lines — SDA and SCL, which is which TBD
 *            (analyze_i2c.py identifies them from a recording).
 *            A0 is the pin-change trigger; A1 is sampled in the
 *            snapshot but does not trigger (a fast I2C line must not
 *            be allowed to storm the ISR — see the Port C note below).
 *            A0/A1 are pure analog pins (passive pull-up, no UART),
 *            so unlike D0/D1 they do not drive the oven's bus: on the
 *            Uno, D1 is the TX pin, and Serial.begin() turns it into
 *            an active output that corrupts whichever line sits on it.
 *   D2-D6    keypad ROWS — actively driven by the oven's own MCU,
 *            which scans them one at a time; here observed as inputs
 *   D8-D11   keypad COLUMNS — outputs with pull-ups (drive HIGH);
 *            driven LOW by the Uno to simulate a key press (the
 *            serial protocol below)
 *
 * ATmega328P port layout as seen on the Uno header:
 *   D0-D7 = PD0-PD7   (Port D)
 *   D8-D13 = PB0-PB5  (Port B)
 *   A0-A5 = PC0-PC5   (Port C)
 *   (328P Port A is not connected to the Uno header at all)
 *   PCINT groups: PCINT0/PCMSK0 = Port B,
 *                 PCINT1/PCMSK1 = Port C,
 *                 PCINT2/PCMSK2 = Port D
 *
 * Output: one line per edge event, space separated, no headers:
 *
 *   <t> <D0 D1> <D2 D3 D4 D5 D6> <D8 D9 D10 D11> <n>
 *
 *   t    microseconds since boot, 1 us resolution: a PCINT
 *        (pin-change interrupt) records the exact moment a line
 *        changes, timestamped by Timer1 (2 MHz raw tick, halved
 *        to us)
 *   D0/D1 0/1 level at that moment (the I2C bus lines)
 *   D*   0/1 level at that moment
 *   n    events still waiting in the ring after this line
 *        (backlog: 0 when the drain keeps up, >0 during bursts)
 *
 * Serial input (115200, ASCII): a line "R C" (two digits, then a
 * newline) simulates a key press at (row R, column C):
 * R = 1-5 (row pins D2-D6), C = 1-4 (column pins D8-D11). While
 * armed, the Uno drives column C LOW whenever row R is LOW — the
 * oven's scan pulse — and restores it HIGH when the row releases,
 * so the oven's column input reads the closed key. "0 C" (any C)
 * releases the key. Arming is handled in the main loop (CDC
 * throttle makes it ms-scale); the actual level mirror runs in the
 * Port D ISR, because a 16-36 us row pulse ends before the loop
 * wakes.
 *
 * Plus a heartbeat line (current state, n=0) every 100 ms when the
 * bus is quiet. The 115200 print self-throttles the event drain:
 * under an I2C burst lines are thinned out, but the t deltas keep
 * the true microsecond spacing. Reset (brownout or watchdog)
 * restarts t at ~1 ms and costs one truncated garbage line.
 *
 * NOTE: this avr-libc's iom328p.h vector table is the older
 * ATmega328 layout (no INT2 slot), so its PCINT0/1/2 vector
 * symbols (__vector_3/4/5) sit one low vs the real 328P
 * (__vector_4/5/6); the PCMSK registers themselves are the same
 * hardware (PCMSK0 = Port B, PCMSK1 = Port C, PCMSK2 = Port D).
 * The ISRs below define the real 328P __vector_4/5/6 (PCINT0 =
 * Port B = D8-D11, PCINT1 = Port C = A0/A1, PCINT2 = Port D =
 * D2-D6) the way the core does for USART/Timer0, and the unused
 * INT0/1/2 (D2, D3, A2) get empty handlers so their default
 * __bad_interrupt (an infinite loop) can never be reached.
 */

#include <avr/interrupt.h>
#include <avr/wdt.h>

// this avr-libc's iom328p.h places EICRA at the correct 328P SFR
// (MEM 0x69) but lacks EICRB (MEM 0x6A) entirely; the older header
// mapped it over WDTCSR (I/O 0x20), so it must not be written to the
// header's slot. The external interrupts INT0/1/2 (D2/D3/A2) are
// redundant here (already covered by the PCINTs on Ports D/C) and
// never fire (EIMSK is never set); edge-trigger them anyway so a
// held level cannot storm the empty handlers:
#define EICRB _SFR_MEM8(0x6A)    // 328P: MEM 0x6A (INT2 config)
#define ISC20 0
#define ISC21 1

#define RING 16          // event ring: 16 events (drop-oldest when full)

static volatile uint32_t ev_t[RING];   // 16-bit TCNT1 raw
static volatile uint16_t ev_s[RING];   // snapshot
static volatile uint8_t ev_w = 0;      // producer index
static uint8_t ev_r = 0;               // consumer index

// key-press simulation (serial "R C"): while a key is armed, its
// column mirrors the armed row's level — the oven drives row R
// LOW (scan pulse), the Uno drives column C LOW with it
static volatile uint8_t keyRow = 0;    // 0 = no key armed, else 1-5
static volatile uint8_t keyCol = 0;    // 1-4 (valid when keyRow != 0)

// snapshot layout: bits 0-1  = A0, A1 (PC0, PC1) = I2C
//                  2-6   = D2-D6 (PD2-PD6) = keypad rows
//                  7-10  = D8-D11 (PB0-PB3) = keypad columns
static uint16_t snap(void) {
  uint16_t s = 0;
  s |= (uint16_t)(PINC & 0x03);            // b0-1: A0, A1 (I2C)
  s |= ((uint16_t)(PIND & 0x7C) >> 2);     // b2-6: D2-D6 (rows)
  s |= ((uint16_t)(PINB & 0x0F) << 7);     // b7-10: D8-D11 (columns)
  return s;
}

static void pushEvent(uint16_t raw) {
  // keep the watchdog alive on every edge: an active I2C bus storms
  // this ISR faster than the main loop can run, and without this the
  // WDT would reset the board mid-recording (the original 15 ms WDT
  // bug reset it before the very first byte ever got out)
  wdt_reset();
  ev_t[ev_w] = (uint32_t)raw;
  ev_s[ev_w] = snap();
  ev_w = (uint8_t)((ev_w + 1) & (RING - 1));
}

// real ATmega328P interrupt vectors (datasheet), defined as the
// strong __vector_N symbols the startup vector table jumps to
// (the same scheme the core uses for USART0/Timer0):
//   __vector_4 = PCINT0 (Port B = D8-D11, keypad columns)
//   __vector_5 = PCINT1 (Port C = A0-A5: A0/A1 I2C)
//   __vector_6 = PCINT2 (Port D = D0-D7: D2-D6 keypad rows)
//
// The I2C (A0/A1, Port C) can toggle fast enough (~800k edges/s at
// 400 kHz on one line) that at the ~40-cycle ISR cost it exceeds
// 100% of the 16 MHz CPU, starving the main loop (the only place
// that prints) to 0 bytes — the original A0/A1 hang. Mitigation:
//   (1) only A0 (PCMSK1 bit0) triggers; A1 (bit1) is sampled in the
//       snapshot but does not trigger.
//   (2) after recording an I2C edge the ISR disarms the A0 trigger
//       (PCMSK1 &= ~0x01); the main loop re-arms it I2C_GAP later.
//       So the Port C ISR enters at most once per I2C_GAP (~10 kHz)
//       no matter how fast the bus toggles — this caps the raw
//       ENTRY rate (decimation alone did not: it cut recorded
//       events but not the ISR entry cost). Keypad edges (Ports D/B)
//       are separate and always recorded (the oven scans them slowly).
static volatile uint16_t i2c_reenable = 0; // TCNT1 raw when the A0 trigger re-arms
#define I2C_GAP 200                        // raw ticks; 1 tick = 0.5 us (100 us)
extern "C" {
// "used" is required: the sketch is compiled with -flto, whose
// garbage collection would otherwise drop these unreferenced ISRs
__attribute__((section(".text.4"), signal, used, externally_visible))
void __vector_4(void) { pushEvent(TCNT1); }   // Port B: keypad columns
__attribute__((section(".text.5"), signal, used, externally_visible))
void __vector_5(void) {                     // Port C: I2C (A0 trigger)
  pushEvent(TCNT1);                          // record A0/A1 + keypad state
  PCMSK1 = (uint8_t)(PCMSK1 & ~0x01);        // disarm: no re-entry on this
  i2c_reenable = (uint16_t)(TCNT1 + I2C_GAP); // edge; re-armed in the loop
}
__attribute__((section(".text.6"), signal, used, externally_visible))
void __vector_6(void) {
  pushEvent(TCNT1);                     // Port D: keypad rows
  // key simulation: mirror the armed row onto its column. Level,
  // not edge: even if a whole 16-36 us pulse nets out between two
  // ISR entries, the next sweep edge corrects the column
  if (keyRow) {
    uint8_t rbit = (uint8_t)(0x04 << (keyRow - 1));  // PD2-PD6
    uint8_t cbit = (uint8_t)(1 << (keyCol - 1));     // PB0-PB3
    if (PIND & rbit) PORTB |= cbit;
    else PORTB &= (uint8_t)~cbit;
  }
}

// unused external interrupts get empty handlers (the startup's
// weak defaults jump to __bad_interrupt = an infinite loop);
// they are also set to edge-triggered below, so a held-low
// level cannot storm them:
//   __vector_1 = INT0 (PD2 = D2, redundant: also PCINT2)
//   __vector_2 = INT1 (PD3 = D3, redundant: also PCINT2)
//   __vector_3 = INT2 (PC2 = A2, not monitored here)
__attribute__((section(".text.1"), signal, used, externally_visible))
void __vector_1(void) { }
__attribute__((section(".text.2"), signal, used, externally_visible))
void __vector_2(void) { }
__attribute__((section(".text.3"), signal, used, externally_visible))
void __vector_3(void) { }
}

static uint32_t tbase = 0;               // accumulated 16-bit wraps (raw ticks)
static uint16_t tlast = 0;

// raw ticks -> microseconds: the timer runs at 2 MHz (1 tick = 0.5 us)
static uint32_t usOf(uint32_t raw) { return raw >> 1; }

static uint32_t microNow(void) {
  uint16_t t = TCNT1;
  if (t < tlast) tbase += 0x10000;
  tlast = t;
  return usOf((uint32_t)t + tbase);
}

static void emit(uint32_t t, uint16_t s, uint8_t n) {
  // 12-column layout analyze_i2c.py parses:
  //   <t> <D2 D3 D4 D5 D6> <D8 D9 D10 D11> <A0 A1>
  Serial.print(t, DEC);
  for (int i = 0; i < 5; i++) {          // D2-D6 (rows)
    Serial.write(' ');
    Serial.write(((s >> (2 + i)) & 1) ? '1' : '0');
  }
  for (int i = 0; i < 4; i++) {          // D8-D11 (columns)
    Serial.write(' ');
    Serial.write(((s >> (7 + i)) & 1) ? '1' : '0');
  }
  for (int i = 0; i < 2; i++) {          // A0, A1 (I2C)
    Serial.write(' ');
    Serial.write(((s >> i) & 1) ? '1' : '0');
  }
  Serial.println();
}

// arm/release the simulated key; called from the main loop on a
// complete "R C" line. The fast path (level mirror) is the Port D
// ISR; this only reconfigures which column follows which row
static void armKey(uint8_t row, uint8_t col) {
  if (row > 5) return;                  // out of range: ignore the line
  uint8_t oldc = keyCol;
  if (row == 0) {                       // release (column value ignored)
    keyRow = 0;
    keyCol = 0;                         // zero first: the ISR stops mirroring
    if (oldc) PORTB |= (uint8_t)(1 << (oldc - 1));
    return;
  }
  if (col > 4) return;
  if (oldc && oldc != col)
    PORTB |= (uint8_t)(1 << (oldc - 1)); // restore the previous column
  keyRow = row;
  keyCol = col;
  // apply immediately: the row may already sit in a LOW pulse
  if (PIND & (uint8_t)(0x04 << (row - 1)))
    PORTB |= (uint8_t)(1 << (col - 1));
  else
    PORTB &= (uint8_t)~(1 << (col - 1));
}

void setup() {
  Serial.begin(115200);

  // nine lines: inputs with internal pull-ups
  // (driven lines overpower them; released/idle reads 1)
  DDRC = (uint8_t)(DDRC & ~0x03);  PORTC |= (uint8_t)0x03;   // A0-A1 (I2C)
  DDRD = (uint8_t)(DDRD & ~0x7C);  PORTD |= (uint8_t)0x7C;   // D2-D6 (rows)
  // D8-D11 (columns): outputs with pull-ups — DDR set + PORT High
  // drives the line HIGH; the 328P internal pull-up is active in
  // input mode only, so the driver is what holds it there
  DDRB = (uint8_t)(DDRB | 0x0F);   PORTB |= (uint8_t)0x0F;   // D8-D11 (columns)

  // free-running timestamp counter. Timer1 has no /16 prescaler,
  // so take /8 (16 MHz / 8 = 2 MHz, 1 tick = 0.5 us) and halve it
  // in usOf() for microsecond timestamps. (The core's init() put
  // Timer1 in phase-correct PWM; free it for the counter.)
  TCCR1A = 0;
  TCCR1B = 0;
  TCNT1 = 0;
  TCCR1B = (uint8_t)0x02;                // prescaler /8

  // ADC unused (A0/A1 are digital I2C levels here)
  ADCSRA = 0;

  // external interrupts: edge-triggered (change), so a held-low
  // level cannot storm the empty handlers:
  //   EICRA: ISC0 = INT0 (PD2 = D2), ISC1 = INT1 (PD3 = D3)
  //   EICRB: ISC2 = INT2 (PC2 = A2)
  EICRA = (uint8_t)((1 << ISC01) | (1 << ISC11));
  EICRB = (uint8_t)(1 << ISC21);

  // pin-change interrupts. Port C carries the I2C (A0/A1): only A0
  // (bit0) is masked for triggering (A1 is sampled in the snapshot);
  // the ISR disarms it after each recorded edge and the main loop
  // re-arms it I2C_GAP later, so a fast bus cannot storm the ISR.
  // Port D carries the keypad rows (D2-D6); Port B the columns.
  PCMSK0 = (uint8_t)0x0F;               // Port B: D8-D11
  PCMSK1 = (uint8_t)0x01;               // Port C: A0 (I2C trigger); A1 sampled only
  PCMSK2 = (uint8_t)0x7C;               // Port D: D2-D6 (rows)
  PCICR = (uint8_t)0x07;                // enable PCINT0/1/2
  sei();

  // watchdog, ~1.0 s: recovers true hangs / brownouts. One write with
  // WDCE set — the old two-line sequence left the WDT armed at 15 ms.
  // The ISR-side wdt_reset() (pushEvent) keeps it alive through
  // active-bus bursts, so it only fires on a genuine stall
  wdt_enable(WDTO_1S);

  if (!Serial) return;  // no-op on the Uno (HardwareSerial::operator bool
                        // is always true); kept for Leonardo/USB compatibility
}

static uint32_t lastEmit = 0;

static uint8_t rx_n = 0;                // digits collected on the current line
static uint8_t rx_d[2] = {0, 0};

void loop() {
  wdt_reset();                          // no watchdog self-resets:
                                        // remaining resets = brownout
  // serial: "R C" — first digit the row, second the column; the
  // newline applies it. Digits beyond the first two are ignored,
  // any other byte is a separator
  while (Serial.available()) {
    char c = (char)Serial.read();
    if (c >= '0' && c <= '9') {
      if (rx_n < 2) rx_d[rx_n++] = (uint8_t)(c - '0');
    } else if (c == '\n' || c == '\r') {
      if (rx_n == 2) armKey(rx_d[0], rx_d[1]);
      rx_n = 0;
    }
  }
  // re-arm the I2C trigger (disarmed by the Port C ISR after each
  // recorded edge) once I2C_GAP has elapsed since the disarm:
  if (!(PCMSK1 & 0x01) && (int16_t)(TCNT1 - i2c_reenable) >= 0)
    PCMSK1 = (uint8_t)(PCMSK1 | 0x01);
  uint8_t head = ev_w;
  while (ev_r != head) {                  // drain: newest events stay
    uint16_t raw = (uint16_t)ev_t[ev_r];
    if (raw < tlast) tbase += 0x10000;
    tlast = raw;
    ev_r = (uint8_t)((ev_r + 1) & (RING - 1));
    uint32_t t = usOf(tbase + (uint32_t)raw);
    lastEmit = t;
    emit(t, ev_s[ev_r], (uint8_t)((head - ev_r) & (RING - 1)));
  }
  if (ev_r == head) {                     // ring empty
    uint32_t now = microNow();
    if (now - lastEmit >= 100000) {       // heartbeat, 100 ms
      lastEmit = now;
      emit(now, snap(), 0);
    }
  }
}
