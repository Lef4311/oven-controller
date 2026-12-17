/*
 * oven-controller v2.2b — keypad key-press simulation + line monitor
 * Arduino Uno (ATmega328P @ 16 MHz)
 *
 * v2.2b: predecessor pre-pull. The oven samples D8-D11 in the first
 * ~1 us of each row pulse; the 1.7 us mirror alone always misses that
 * window, so a pressed key is only ever registered by accident of the
 * release tail landing on the NEXT row's pulse. The board now learns,
 * from observed sweep edges, which row precedes each row (release ->
 * fall within 5 ms, covering both fast ~30 us and slow ~700 us gaps),
 * and pulls the armed column the instant the predecessor releases —
 * D8-D11 is then already LOW at µs 0 of the armed row's pulse, exactly
 * like a physical button. The pre-pull is dropped the instant the
 * armed pulse ends (in the ISR), so later rows see no ghost column.
 * A 2 ms stale timeout in the main loop is the backstop.
 *
 * Wiring (Uno side):
 *   D2-D6   keypad ROWS (PD2-PD6). Driven by the oven (open collector,
 *           LOW = row selected). Uno: input only, never driven.
 *   D8-D11  keypad COLUMNS (PB0-PB3). Oven inputs with pull-ups.
 *           Uno: OPEN-DRAIN emulation. Idle = high-impedance input
 *           (PORT=0, DDR=0). Pressed = output LOW (PORT=0, DDR=1).
 *           The Uno never drives a column HIGH, so a real key pressed
 *           at the same time cannot short an Uno output against the
 *           oven's row driver.
 *   A0, A1  I2C bus (PC0, PC1). Input only, sampled for the log.
 *   GND     common ground with the oven's logic ground.
 *   D0/D1   USB serial. Never connect them to the oven.
 *
 * Serial (115200 baud, one command per line, '\n' or '\r'):
 *   "R C"   arm key at row R (1-5 = D2-D6) / column C (1-4 = D8-D11).
 *           While armed, column C is pulled LOW exactly while row R is
 *           LOW (mirrored in the Port D pin-change ISR) and released
 *           while row R is HIGH. Re-sending the same key only refreshes
 *           the hold timer.
 *   "0 0"   release (any second digit).
 *   "?"     status
 *   "L0"/"L1" event log off/on (off = lowest ISR latency while pressing)
 *
 *   Safety: an armed key is released automatically after MAX_HOLD_MS
 *   without a refresh, so a crashed host can never leave a key held.
 *
 * Replies (lines starting with a letter):
 *   "BOOT ..."          after every reset (host: detect resets)
 *   "A R C"             command applied (A 0 0 = released)
 *   "A 0 0 TIMEOUT"     auto-release
 *   "S R C L<0|1>"      status
 *   "E <text>"          rejected command
 *   "X <n>"             n log events dropped (ring full)
 *
 * Event lines (start with a digit), one per pin change, plus a
 * heartbeat every 100 ms when quiet. 12 fields:
 *   <t_us> D2 D3 D4 D5 D6 D8 D9 D10 D11 A0 A1
 * Snapshot is taken in the ISR right after the key mirror, so the
 * column state shown already includes the Uno's own pull-down.
 */

#include <avr/interrupt.h>
#include <avr/wdt.h>

#define USE_INTERNAL_PULLUPS 0   // 0: do not load the oven's lines

#define ROW_MASK 0x7C            // PD2..PD6 = D2..D6
#define COL_MASK 0x0F            // PB0..PB3 = D8..D11
#define I2C_MASK 0x03            // PC0..PC1 = A0, A1

#define RING 32                  // power of two
#define I2C_GAP 2000             // ticks (0.5 us) = 1 ms between I2C log entries
#define DRAIN_MAX 4              // max log lines printed per loop pass (~10 ms)
#define MAX_HOLD_MS 3000UL
#define TICKS_PER_MS 2000UL      // Timer1 at 2 MHz

// ---- key simulation state (shared with ISR) -------------------------
static volatile uint8_t armRowBit = 0;   // PDx bit of armed row, 0 = none
static volatile uint8_t armColBit = 0;   // PBx bit of armed column
static uint8_t armRow = 0, armCol = 0;   // numbers, main loop only
static uint32_t armSince = 0;            // ticks

// ---- v2.2b: predecessor learning + pre-pull -------------------------
// pred[r-1] = row number (1-5) that the sweep drives immediately
// BEFORE row r; 0 = not yet learned. Learned in the Port D ISR from
// (row released -> row fell within 5 ms) edge pairs.
static uint8_t pred[5] = {0, 0, 0, 0, 0};
static volatile uint8_t prevD = 0xFF;    // previous PIND snapshot (masked)
static uint8_t lastRelRow = 0;           // row that most recently went HIGH
static uint16_t lastRelT = 0;           // TCNT1 of that release
static volatile uint8_t prePulled = 0;   // armed column currently held pre-pull
static volatile uint16_t prePullT = 0;   // TCNT1 when the pre-pull started
static volatile uint16_t pullFires = 0;  // v2.2 diagnostic: trigger count
#define PREPULL_MAX 4000UL              // ticks (2 ms): stale pre-pull -> release

// v2.2c: main-loop wire sampler. While armed, sample the pins every
// ~10 ticks (5 us) and log on change. Gives µs visibility into what
// D8 actually does between ISR events (middle of the pulse).
static volatile uint16_t lastMainSample = 0;
static volatile uint16_t lastMainSnap = 0xFFFF;

// ---- 32-bit timestamp from Timer1 (0.5 us ticks) --------------------
static volatile uint16_t t1hi = 0;
ISR(TIMER1_OVF_vect) { t1hi++; }

static inline uint32_t ticksISR(void) {  // interrupts must be disabled
  uint16_t lo = TCNT1;
  uint16_t hi = t1hi;
  if ((TIFR1 & _BV(TOV1)) && lo < 0x8000) hi++;   // overflow not yet serviced
  return ((uint32_t)hi << 16) | lo;
}
static uint32_t ticksNow(void) {
  uint8_t sreg = SREG;
  cli();
  uint32_t t = ticksISR();
  SREG = sreg;
  return t;
}

// ---- event log ------------------------------------------------------
// snapshot bits: 0-1 = A0,A1 | 2-6 = D2..D6 | 7-10 = D8..D11
static inline uint16_t snap(void) {
  uint16_t s = (uint16_t)(PINC & I2C_MASK);
  s |= (uint16_t)(PIND & ROW_MASK);              // already at bits 2..6
  s |= (uint16_t)(PINB & COL_MASK) << 7;
  return s;
}

struct Ev { uint32_t t; uint16_t s; };
static volatile Ev ring[RING];
static volatile uint8_t wIdx = 0;
static volatile uint8_t rIdx = 0;
static volatile uint16_t dropped = 0;
static volatile uint8_t logOn = 1;

static inline void logEvent(void) {
  if (!logOn) return;
  uint16_t s = snap();
  uint8_t w = wIdx;
  uint8_t nx = (uint8_t)((w + 1) & (RING - 1));
  if (nx == rIdx) { dropped++; return; }         // full: drop newest
  ring[w].t = ticksISR();
  ring[w].s = s;
  wIdx = nx;
}

// ---- pin-change ISRs (avr-libc names = correct 328P vectors) --------
static volatile uint16_t i2cRearm = 0;

// Port D (rows D2..D6). The key mirror must react within the oven's
// ~12-36 us row pulse, so it is a naked assembly entry that saves only
// r24/r25/SREG, mirrors the armed row onto its column (~27 cycles =
// ~1.7 us after the edge), restores everything and then jumps into a
// normal ISR (pcint2_log) that does the logging and the reti.
// (the compiler warns "appears to be a misspelled signal handler" for
//  pcint2_log - expected and harmless: it is entered via jmp, not the
//  vector table, and must end with reti, which 'signal' provides)
extern "C" void pcint2_log(void) __attribute__((signal, used, externally_visible));

// single-bit row mask (0x04..0x40) -> row number 1-5; 0 if not exactly one bit
static uint8_t bitRow(uint8_t m) {
  if (m && (m & (uint8_t)(m - 1))) return 0;
  if (m & 0x04) return 1;
  if (m & 0x08) return 2;
  if (m & 0x10) return 3;
  if (m & 0x20) return 4;
  if (m & 0x40) return 5;
  return 0;
}

// C part of the Port D ISR (the naked-asm mirror already ran before the
// jump here). v2.2: learn the sweep's row order and pre-pull the armed
// column when its predecessor releases, so the column is LOW before the
// armed row's next pulse — the physical-button condition the 1.7 us
// mirror can never meet on its own.
void pcint2_log(void) {
  uint8_t now = (uint8_t)(PIND & ROW_MASK);
  // pin HIGH = row released (not selected); LOW = row selected:
  uint8_t fell = (uint8_t)(prevD & ~now & ROW_MASK);   // HIGH->LOW: row started driving
  uint8_t rel  = (uint8_t)(~prevD & now & ROW_MASK);   // LOW->HIGH: row released
  prevD = now;

  if (rel) {
    lastRelRow = bitRow(rel);
    lastRelT = (uint16_t)TCNT1;
  }
  if (fell) {
    uint8_t r = bitRow(fell);
    if (r) {
      if (armRowBit && r == bitRow(armRowBit)) {
        // armed pulse starts: keep the pull (gap pre-pull and/or mirror)
        if (armColBit) DDRB |= armColBit;
        prePulled = 1;
        prePullT = (uint16_t)TCNT1;
      } else if (armColBit && prePulled) {
        // another row's pulse starts -> drop the pull: its pulse must see
        // the column HIGH (no ghost buttons)
        DDRB &= (uint8_t)~armColBit;
        prePulled = 0;
      }
    }
  }
  // v2.2e: any row released while the armed row is still idle -> D8 LOW for
  // the rest of the gap. Mode-independent (no predecessor table): works in
  // fast and slow scan alike, no stale learning across UI mode changes.
  if (armRowBit && armColBit && (now & armRowBit) && rel) {
    DDRB |= armColBit;
    prePulled = 1;
    prePullT = (uint16_t)TCNT1;
    pullFires++;
  }
  // the armed row itself released -> drop the pull (net effect after the
  // block above: released exactly when the armed pulse ends)
  if (prePulled && armRowBit && (rel & armRowBit)) {
    DDRB &= (uint8_t)~armColBit;
    prePulled = 0;
  }
  logEvent();
}

ISR(PCINT2_vect, ISR_NAKED) {
  asm volatile(
    "push r24              \n\t"
    "in   r24, __SREG__    \n\t"
    "push r24              \n\t"
    "push r25              \n\t"
    "in   r25, %[pind]     \n\t"   // sample rows
    "lds  r24, %[rb]       \n\t"   // armed row bit (0 = none)
    "tst  r24              \n\t"
    "breq 2f               \n\t"
    "and  r25, r24         \n\t"   // armed row level
    "lds  r24, %[pp]       \n\t"   // v2.2d: pre-pull active?
    "tst  r24              \n\t"
    "brne 2f               \n\t"   // C code owns the pull; mirror hands off
    "lds  r24, %[cb]       \n\t"   // armed column bit
    "brne 1f               \n\t"   // row HIGH -> release
    "in   r25, %[ddrb]     \n\t"   // row LOW -> DDRB |= col (pull LOW)
    "or   r25, r24         \n\t"
    "out  %[ddrb], r25     \n\t"
    "rjmp 2f               \n\t"
    "1:                    \n\t"
    "in   r25, %[ddrb]     \n\t"   // DDRB &= ~col (hi-Z)
    "com  r24              \n\t"
    "and  r25, r24         \n\t"
    "out  %[ddrb], r25     \n\t"
    "2:                    \n\t"
    "pop  r25              \n\t"
    "pop  r24              \n\t"
    "out  __SREG__, r24    \n\t"
    "pop  r24              \n\t"
    "jmp  pcint2_log       \n\t"   // logging; it ends with reti
    :
    : [pind] "I" (_SFR_IO_ADDR(PIND)),
      [ddrb] "I" (_SFR_IO_ADDR(DDRB)),
      [rb]   "i" (&armRowBit),
      [cb]   "i" (&armColBit),
      [pp]   "i" (&prePulled)
  );
}

ISR(PCINT0_vect) {                 // Port B: columns D8..D11
  logEvent();
}

ISR(PCINT1_vect) {                 // Port C: A0 (I2C), throttled
  logEvent();
  PCMSK1 &= (uint8_t)~0x01;        // disarm, re-armed in loop after I2C_GAP
  i2cRearm = (uint16_t)(TCNT1 + I2C_GAP);
}

// ---- key arming (main loop) -----------------------------------------
static void armKey(uint8_t row, uint8_t col, bool quiet = false) {
  if (row == 0) {
    cli();
    armRowBit = 0;
    armColBit = 0;
    DDRB &= (uint8_t)~COL_MASK;    // release all columns
    prePulled = 0;
    sei();
    armRow = armCol = 0;
    if (!quiet) Serial.println(F("A 0 0"));
    return;
  }
  if (row > 5 || col < 1 || col > 4) {
    Serial.println(F("E range: row 1-5, col 1-4"));
    return;
  }
  if (row == armRow && col == armCol) {        // same key: refresh only
    armSince = ticksNow();
  } else {
    uint8_t rb = (uint8_t)(1 << (row + 1));    // row 1 -> PD2
    uint8_t cb = (uint8_t)(1 << (col - 1));    // col 1 -> PB0
    cli();
    DDRB &= (uint8_t)~COL_MASK;                // release previous column
    armRowBit = rb;
    armColBit = cb;
    prePulled = 0;
    if (!(PIND & rb)) DDRB |= cb;              // row may already be LOW
    sei();
    armRow = row;
    armCol = col;
    armSince = ticksNow();
  }
  Serial.print(F("A "));
  Serial.print(row);
  Serial.print(' ');
  Serial.println(col);
}

// ---- output ---------------------------------------------------------
static void emit(uint32_t ticks, uint16_t s) {
  Serial.print(ticks >> 1);                     // microseconds
  for (uint8_t i = 0; i < 5; i++) { Serial.write(' '); Serial.write(((s >> (2 + i)) & 1) ? '1' : '0'); }
  for (uint8_t i = 0; i < 4; i++) { Serial.write(' '); Serial.write(((s >> (7 + i)) & 1) ? '1' : '0'); }
  for (uint8_t i = 0; i < 2; i++) { Serial.write(' '); Serial.write(((s >> i) & 1) ? '1' : '0'); }
  Serial.println();
}

static char rx[16];
static uint8_t rxn = 0;

static void handleLine(void) {
  rx[rxn] = 0;
  if (rx[0] == '?') {
    Serial.print(F("S "));
    Serial.print(armRow); Serial.print(' ');
    Serial.print(armCol); Serial.print(F(" L"));
    Serial.println(logOn ? 1 : 0);
    // v2.2 diagnostic: learned predecessor table + trigger state
    Serial.print(F("P "));
    for (uint8_t i = 0; i < 5; i++) { Serial.print((int)pred[i]); Serial.print(' '); }
    Serial.print((int)lastRelRow); Serial.print(' ');
    Serial.print((int)prePulled); Serial.print(' ');
    Serial.println((int)pullFires);
    return;
  }
  if (rx[0] == 'L' || rx[0] == 'l') {
    if (rx[1] == '2') {            // v2.2b debug: stream Port-D edges only
      logOn = 1;
      PCICR = 0x04;
      Serial.println(F("A L2"));
      return;
    }
    logOn = (rx[1] == '1');
    // log off: only the row interrupt (key mirror) stays enabled
    PCICR = logOn ? 0x07 : 0x04;
    Serial.print(F("A L")); Serial.println(logOn ? 1 : 0);
    return;
  }
  if (rx[0] == 'H') {              // v2.2d diag: solid column hold
    if (rx[1] == '1') {            // D8 driven LOW for the whole press = physical press
      armColBit = 0x01;
      armRowBit = 0;               // no row choreography; mirror/trigger inactive
      prePulled = 0;
      DDRB |= armColBit;
      Serial.println(F("A H1"));
    } else {
      DDRB &= (uint8_t)~armColBit;
      armColBit = 0;
      Serial.println(F("A H0"));
    }
    return;
  }
  uint8_t d[2], n = 0;
  for (uint8_t i = 0; i < rxn; i++) {
    char c = rx[i];
    if (c >= '0' && c <= '9') { if (n < 2) d[n] = (uint8_t)(c - '0'); n++; }
  }
  if (n == 2) armKey(d[0], d[1]);
  else { Serial.print(F("E bad command: ")); Serial.println(rx); }
}

void setup() {
  MCUSR = 0;
  wdt_disable();                   // a WDT reset leaves the WDT running

  // all monitored lines high-impedance; columns open-drain (PORT = 0)
  DDRD &= (uint8_t)~ROW_MASK;
  DDRC &= (uint8_t)~I2C_MASK;
  DDRB &= (uint8_t)~COL_MASK;
  PORTB &= (uint8_t)~COL_MASK;     // must stay 0: DDR=1 then means LOW
#if USE_INTERNAL_PULLUPS
  PORTD |= ROW_MASK;
  PORTC |= I2C_MASK;
#else
  PORTD &= (uint8_t)~ROW_MASK;
  PORTC &= (uint8_t)~I2C_MASK;
#endif

  Serial.begin(115200);

  // Timer0 interrupt off: millis()/delay() are not used, and its ISR
  // would add up to ~4 us latency to the key mirror
  TIMSK0 = 0;

  // Timer1: free-running, /8 -> 2 MHz, overflow extends to 32 bit
  TCCR1A = 0;
  TCCR1B = 0;
  TCNT1 = 0;
  TIFR1 = _BV(TOV1);
  TIMSK1 = _BV(TOIE1);
  TCCR1B = _BV(CS11);

  ADCSRA = 0;

  prevD = (uint8_t)(PIND & ROW_MASK);          // v2.2: baseline for edge diff
  PCMSK0 = COL_MASK;               // Port B: D8..D11
  PCMSK1 = 0x01;                   // Port C: A0 only (throttled)
  PCMSK2 = ROW_MASK;               // Port D: D2..D6
  PCIFR  = 0x07;
  PCICR  = 0x07;
  sei();

  Serial.println(F("BOOT oven-controller v2.2e"));
  wdt_enable(WDTO_1S);
}

static uint32_t lastEmit = 0;
static uint32_t lastDropReport = 0;

void loop() {
  wdt_reset();

  while (Serial.available()) {
    char c = (char)Serial.read();
    if (c == '\n' || c == '\r') {
      if (rxn) handleLine();
      rxn = 0;
    } else if (rxn < sizeof(rx) - 1) {
      rx[rxn++] = c;
    }
  }

  // safety: auto-release
  if (armRow && (ticksNow() - armSince) > MAX_HOLD_MS * TICKS_PER_MS) {
    armKey(0, 0, true);
    Serial.println(F("A 0 0 TIMEOUT"));
  }

  // v2.2: release a stale pre-pull — the predecessor released but the
  // armed row never fell (sweep changed mid-press); don't ghost a column
  if (prePulled && armRowBit && (uint16_t)((uint16_t)TCNT1 - prePullT) > PREPULL_MAX
      && (PIND & armRowBit)) {
    cli();
    DDRB &= (uint8_t)~armColBit;
    prePulled = 0;
    sei();
  }

  // v2.2c: periodic wire sampling while armed (5 us period, log on change)
  if (armRowBit && (uint16_t)(TCNT1 - lastMainSample) >= 10) {
    lastMainSample = TCNT1;
    uint16_t s = snap();
    if (s != lastMainSnap) {
      lastMainSnap = s;
      logEvent();
    }
  }

  // re-arm the throttled I2C trigger
  if (!(PCMSK1 & 0x01) && (int16_t)(TCNT1 - i2cRearm) >= 0)
    PCMSK1 |= 0x01;

  // drain the log - BOUNDED. The ISRs can produce events far faster
  // than 115200 baud can print them (~380 lines/s). An unbounded
  // "while (rIdx != wIdx)" never exits under load, so wdt_reset() and
  // the serial command parser above are never reached again and the
  // watchdog resets the board every second (the v2.0 reset storm).
  // Print at most DRAIN_MAX lines per pass; the rest is dropped by the
  // ISR when the ring is full and reported as "X <n>".
  for (uint8_t k = 0; k < DRAIN_MAX && rIdx != wIdx; k++) {
    uint8_t i = rIdx;
    uint32_t t = ring[i].t;
    uint16_t s = ring[i].s;
    rIdx = (uint8_t)((i + 1) & (RING - 1));
    emit(t, s);
    lastEmit = t;
  }
  // drop report at most every 100 ms, so it cannot flood the line itself
  if (dropped && ticksNow() - lastDropReport >= 100UL * TICKS_PER_MS) {
    lastDropReport = ticksNow();
    cli();
    uint16_t d = dropped;
    dropped = 0;
    sei();
    Serial.print(F("X "));
    Serial.println(d);
  }

  // heartbeat
  uint32_t now = ticksNow();
  if (logOn && now - lastEmit >= 100UL * TICKS_PER_MS) {
    lastEmit = now;
    cli();
    uint16_t s = snap();
    sei();
    emit(now, s);
  }
}
