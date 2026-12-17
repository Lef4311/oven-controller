/*
 * i2c-key-hybrid — I2C (A0/A1) edge sniffer + v2.2e key pre-pull, one board.
 *
 * Purpose: see what the keypad MCU sends to the display (0x38/0x3A) while
 * (a) idle, (b) a v2.2e-style fake press is simulated, (c) a physical press
 * is made — to answer whether the matrix MCU ever reports our fake press.
 *
 * Core = i2c-capture.ino logic, verbatim in behaviour: 1024-byte ring,
 * one byte per PCINT event on A0 (SCL) / A1 (SDA), streamed at 1 Mbaud.
 *
 * Added (from oven-controller v2.2e):
 *   - Port D (rows D2-D6) PCINT2 with the naked-asm mirror + v2.2e
 *     mode-independent pre-pull logic (same code, no 12-field log).
 *   - Timer1 2 MHz 32-bit tick, WDT 1 s.
 *   - Serial commands at 1 Mbaud: "R C" arm (R 1-5, C 1-4), "0 0" release,
 *     "?" status, "H1"/"H0" solid D8 hold. MAX_HOLD 3 s auto-release.
 *
 * Stream hygiene: every ASCII write (BOOT marker, command replies, status)
 * is bracketed by 0x00 sentinel bytes pushed into the ring, so the host can
 * split the raw file on 0x00 and decode only the chunks between sentinels
 * (sentinel 0x00 = SCL 0, SDA 0 — an idle-ish state that a clean bus rarely
 * holds long, but it never repeats twice in a row).
 *
 * RAM: 1024 ring + ~130 misc < 2 KB.
 */
#include <Arduino.h>
#include <avr/interrupt.h>
#include <avr/wdt.h>

#define BUF_SIZE 1024
#define BUF_MASK (BUF_SIZE - 1)

#define ROW_MASK 0x7C            // PD2..PD6 = D2..D6
#define COL_MASK 0x0F            // PB0..PB3 = D8..D11
#define I2C_MASK 0x03            // PC0..PC1 = A0, A1

#define MAX_HOLD_MS 3000UL
#define TICKS_PER_MS 2000UL      // Timer1 at 2 MHz
#define PREPULL_MAX 4000UL       // 2 ms stale pre-pull backstop

// ---- I2C ring (i2c-capture core) --------------------------------------
static volatile uint8_t ringBuf[BUF_SIZE];
static volatile uint16_t head = 0;
static uint16_t tail = 0;

// ---- key simulation state (shared with ISR) ---------------------------
static volatile uint8_t armRowBit = 0;
static volatile uint8_t armColBit = 0;
static uint8_t armRow = 0, armCol = 0;
static uint32_t armSince = 0;
static volatile uint8_t prevD = 0xFF;
static volatile uint8_t prePulled = 0;
static volatile uint16_t prePullT = 0;
static volatile uint16_t pullFires = 0;

// ---- 32-bit timestamp (0.5 us ticks) -----------------------------------
static volatile uint16_t t1hi = 0;
ISR(TIMER1_OVF_vect) { t1hi++; }
static inline uint32_t ticksISR(void) {
  uint16_t lo = TCNT1;
  uint16_t hi = t1hi;
  if ((TIFR1 & _BV(TOV1)) && lo < 0x8000) hi++;
  return ((uint32_t)hi << 16) | lo;
}
static uint32_t ticksNow(void) {
  uint8_t sreg = SREG;
  cli();
  uint32_t t = ticksISR();
  SREG = sreg;
  return t;
}

static uint8_t bitRow(uint8_t m) {
  if (m && (m & (uint8_t)(m - 1))) return 0;
  if (m & 0x04) return 1;
  if (m & 0x08) return 2;
  if (m & 0x10) return 3;
  if (m & 0x20) return 4;
  if (m & 0x40) return 5;
  return 0;
}

// ---- Port D ISR: naked-asm mirror (v2.2e, verbatim) + C pre-pull ------
extern "C" void pcint2_log(void) __attribute__((signal, used, externally_visible));

void pcint2_log(void) {
  uint8_t now = (uint8_t)(PIND & ROW_MASK);
  uint8_t fell = (uint8_t)(prevD & ~now & ROW_MASK);
  uint8_t rel  = (uint8_t)(~prevD & now & ROW_MASK);
  prevD = now;
  if (fell) {
    uint8_t r = bitRow(fell);
    if (r) {
      if (armRowBit && r == bitRow(armRowBit)) {
        if (armColBit) DDRB |= armColBit;
        prePulled = 1;
        prePullT = (uint16_t)TCNT1;
      } else if (armColBit && prePulled) {
        DDRB &= (uint8_t)~armColBit;
        prePulled = 0;
      }
    }
  }
  if (armRowBit && armColBit && (now & armRowBit) && rel) {
    DDRB |= armColBit;
    prePulled = 1;
    prePullT = (uint16_t)TCNT1;
    pullFires++;
  }
  if (prePulled && armRowBit && (rel & armRowBit)) {
    DDRB &= (uint8_t)~armColBit;
    prePulled = 0;
  }
}

ISR(PCINT2_vect, ISR_NAKED) {
  asm volatile(
    "push r24              \n\t"
    "in   r24, __SREG__    \n\t"
    "push r24              \n\t"
    "push r25              \n\t"
    "in   r25, %[pind]     \n\t"
    "lds  r24, %[rb]       \n\t"
    "tst  r24              \n\t"
    "breq 2f               \n\t"
    "and  r25, r24         \n\t"
    "lds  r24, %[pp]       \n\t"
    "tst  r24              \n\t"
    "brne 2f               \n\t"
    "lds  r24, %[cb]       \n\t"
    "brne 1f               \n\t"
    "in   r25, %[ddrb]     \n\t"
    "or   r25, r24         \n\t"
    "out  %[ddrb], r25     \n\t"
    "rjmp 2f               \n\t"
    "1:                    \n\t"
    "in   r25, %[ddrb]     \n\t"
    "com  r24              \n\t"
    "and  r25, r24         \n\t"
    "out  %[ddrb], r25     \n\t"
    "2:                    \n\t"
    "pop  r25              \n\t"
    "pop  r24              \n\t"
    "out  __SREG__, r24    \n\t"
    "pop  r24              \n\t"
    "jmp  pcint2_log       \n\t"
    :
    : [pind] "I" (_SFR_IO_ADDR(PIND)),
      [ddrb] "I" (_SFR_IO_ADDR(DDRB)),
      [rb]   "i" (&armRowBit),
      [cb]   "i" (&armColBit),
      [pp]   "i" (&prePulled)
  );
}

// ---- Port C ISR: I2C state ring (i2c-capture, verbatim) ---------------
ISR(PCINT1_vect) {
  uint8_t state = PINC & 0x03;
  uint16_t nextHead = (head + 1) & BUF_MASK;
  if (nextHead != tail) {
    ringBuf[head] = state;
    head = nextHead;
  }
}

// ---- sentinel + ASCII helpers ------------------------------------------
static void ringSentinel(void) {
  uint16_t nextHead = (head + 1) & BUF_MASK;
  if (nextHead != tail) {
    ringBuf[head] = 0x00;
    head = nextHead;
  }
}

static void sendLine(const char *s) {
  ringSentinel();
  Serial.println(s);
  ringSentinel();
}

// ---- key arming ---------------------------------------------------------
static void armKey(uint8_t row, uint8_t col) {
  if (row == 0) {
    cli();
    armRowBit = 0;
    armColBit = 0;
    DDRB &= (uint8_t)~COL_MASK;
    prePulled = 0;
    sei();
    armRow = armCol = 0;
    char b[8];
    snprintf(b, sizeof(b), "A 0 0");
    sendLine(b);
    return;
  }
  if (row > 5 || col < 1 || col > 4) {
    sendLine("E range");
    return;
  }
  if (row == armRow && col == armCol) {
    armSince = ticksNow();          // refresh only
    char b[8];
    snprintf(b, sizeof(b), "A %d %d", row, col);
    sendLine(b);
    return;
  }
  uint8_t rb = (uint8_t)(1 << (row + 1));
  uint8_t cb = (uint8_t)(1 << (col - 1));
  cli();
  DDRB &= (uint8_t)~COL_MASK;
  armRowBit = rb;
  armColBit = cb;
  prePulled = 0;
  if (!(PIND & rb)) DDRB |= cb;
  sei();
  armRow = row;
  armCol = col;
  armSince = ticksNow();
  char b[8];
  snprintf(b, sizeof(b), "A %d %d", row, col);
  sendLine(b);
}

static char rx[16];
static uint8_t rxn = 0;

static void handleLine(void) {
  rx[rxn] = 0;
  if (rx[0] == '?') {
    char b[32];
    snprintf(b, sizeof(b), "S %d %d %d", armRow, armCol, (int)pullFires);
    sendLine(b);
    return;
  }
  if (rx[0] == 'H') {
    if (rx[1] == '1') {
      armColBit = 0x01;
      armRowBit = 0;
      prePulled = 0;
      DDRB |= armColBit;
      sendLine("A H1");
    } else {
      DDRB &= (uint8_t)~armColBit;
      armColBit = 0;
      sendLine("A H0");
    }
    return;
  }
  uint8_t d[2], n = 0;
  for (uint8_t i = 0; i < rxn; i++) {
    char c = rx[i];
    if (c >= '0' && c <= '9') { if (n < 2) d[n] = (uint8_t)(c - '0'); n++; }
  }
  if (n == 2) armKey(d[0], d[1]);
  else sendLine("E bad");
}

void setup() {
  MCUSR = 0;
  wdt_disable();

  DDRC &= (uint8_t)~I2C_MASK;
  PORTC &= (uint8_t)~I2C_MASK;
  DDRD &= (uint8_t)~ROW_MASK;
  PORTD &= (uint8_t)~ROW_MASK;
  DDRB &= (uint8_t)~COL_MASK;
  PORTB &= (uint8_t)~COL_MASK;

  TIMSK0 = 0;
  TCCR1A = 0;
  TCCR1B = 0;
  TCNT1 = 0;
  TIFR1 = _BV(TOV1);
  TIMSK1 = _BV(TOIE1);
  TCCR1B = _BV(CS11);
  ADCSRA = 0;

  Serial.begin(1000000);

  prevD = (uint8_t)(PIND & ROW_MASK);
  PCMSK0 = 0;                       // columns: no logging needed here
  PCMSK1 = 0x03;                    // A0 + A1
  PCMSK2 = ROW_MASK;
  PCIFR  = 0x07;
  PCICR  = 0x06;                    // PCIE1 (Port C) + PCIE2 (Port D)
  sei();

  wdt_enable(WDTO_1S);
}

static uint8_t booted = 0;

void loop() {
  wdt_reset();

  // drain the ring (i2c-capture core, verbatim)
  uint16_t currentHead = head;
  if (tail != currentHead) {
    uint16_t count = (currentHead > tail)
                    ? (currentHead - tail)
                    : (BUF_SIZE - tail);
    uint16_t written = Serial.write((const uint8_t*)&ringBuf[tail], count);
    tail = (tail + written) & BUF_MASK;
  }

  // commands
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
    armKey(0, 0);
  }
  // stale pre-pull backstop
  if (prePulled && armRowBit && (uint16_t)((uint16_t)TCNT1 - prePullT) > PREPULL_MAX
      && (PIND & armRowBit)) {
    cli();
    DDRB &= (uint8_t)~armColBit;
    prePulled = 0;
    sei();
  }

  // BOOT marker in the loop, not setup: the 16U2 only starts forwarding
  // data once the host opens the port (same quirk as every other build).
  if (!booted) {
    booted = 1;
    sendLine("BOOT i2c-key-hybrid");
  }
}
