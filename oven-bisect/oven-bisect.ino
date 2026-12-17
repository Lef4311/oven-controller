/*
 * oven-controller — keypad matrix + I2C monitor, Arduino Uno
 * (ATmega328P @ 16 MHz, USB-CDC serial)
 *
 * Wiring (Uno side of the oven keypad / I2C bus):
 *   D2-D6    keypad ROWS — actively driven by the oven's own MCU,
 *            which scans them one at a time; here observed as inputs
 *   D8-D11   keypad COLUMNS — inputs for now (the Uno will later
 *            drive these to simulate key presses; mapping pending)
 *   A0, A1   I2C bus lines — SDA and SCL, which is which TBD
 *            (analyze_i2c.py identifies them from a recording)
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
 *   <t> <D2 D3 D4 D5 D6> <D8 D9 D10 D11> <A0 A1> <n>
 *
 *   t    microseconds since boot, 1 us resolution: a PCINT
 *        (pin-change interrupt) records the exact moment any of
 *        the 11 lines changes, timestamped by Timer1 (2 MHz raw
 *        tick, halved to us)
 *   D*   0/1 level at that moment
 *   A*   0/1 digital level at that moment (I2C is digital)
 *   n    events still waiting in the ring after this line
 *        (backlog: 0 when the drain keeps up, >0 during bursts)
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

// snapshot layout: bits 0-4 = D2-D6 (PD2-PD6),
//                  5-8   = D8-D11 (PB0-PB3),
//                  9-10  = A0, A1 (PC0, PC1)
static uint16_t snap(void) {
  uint16_t s = 0;
  s |= ((uint16_t)(PIND & 0x7C) >> 2);   // b0-4
  s |= ((uint16_t)(PINB & 0x0F) << 5);   // b5-8
  s |= ((uint16_t)(PINC & 0x03) << 9);   // b9-10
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
//   __vector_4 = PCINT0 (Port B = D8-D11)
//   __vector_5 = PCINT1 (Port C = A0/A1 + A2-A5)
//   __vector_6 = PCINT2 (Port D = D2-D6)
//
// The I2C (Port C) line runs at up to 400 kHz, i.e. ~800k edges/s.
// At the ~40-cycle ISR cost that is >100% of the 16 MHz CPU, which
// starves the main loop (the only place that prints) to 0 bytes.
// So the I2C ISR decimates: it records at most one edge per I2C_GAP
// raw ticks (200 ticks = 100 us -> ~10 kHz recorded rate = ~2.5% CPU),
// which is still far above the bit period for SDA/SCL identification
// and byte decode. The keypad groups (Port B/D) stay fully
// edge-triggered: the oven's own MCU scans them at a low rate.
static volatile uint16_t i2c_last = 0;   // TCNT1 raw of last recorded I2C edge
#define I2C_GAP 200                       // raw ticks; 1 tick = 0.5 us
extern "C" {
// "used" is required: the sketch is compiled with -flto, whose
// garbage collection would otherwise drop these unreferenced ISRs
__attribute__((section(".text.4"), signal, used, externally_visible))
void __vector_4(void) { pushEvent(TCNT1); }
__attribute__((section(".text.5"), signal, used, externally_visible))
void __vector_5(void) {
  uint16_t t = TCNT1;
  if ((uint16_t)(t - i2c_last) < I2C_GAP) return;  // decimate the I2C storm
  i2c_last = t;
  pushEvent(t);
}
__attribute__((section(".text.6"), signal, used, externally_visible))
void __vector_6(void) { pushEvent(TCNT1); }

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
  Serial.print(t, DEC);
  for (int i = 0; i < 5; i++) {          // D2-D6
    Serial.write(' ');
    Serial.write(((s >> i) & 1) ? '1' : '0');
  }
  for (int i = 0; i < 4; i++) {          // D8-D11
    Serial.write(' ');
    Serial.write(((s >> (5 + i)) & 1) ? '1' : '0');
  }
  for (int i = 0; i < 2; i++) {          // A0, A1
    Serial.write(' ');
    Serial.write(((s >> (9 + i)) & 1) ? '1' : '0');
  }
  Serial.write(' ');
  Serial.print(n, DEC);                  // backlog
  Serial.println();
}

void setup() {
  Serial.begin(115200);

  // eleven lines: inputs with internal pull-ups
  // (driven lines overpower them; released/idle reads 1)
  DDRD = (uint8_t)(DDRD & ~0x7C);  PORTD |= (uint8_t)0x7C;   // D2-D6
  DDRB = (uint8_t)(DDRB & ~0x0F);  PORTB |= (uint8_t)0x0F;   // D8-D11
  DDRC = (uint8_t)(DDRC & ~0x03);  PORTC |= (uint8_t)0x03;   // A0/A1 (I2C)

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

  // pin-change interrupts
  PCMSK0 = (uint8_t)0x0F;               // Port B: D8-D11
  PCMSK1 = (uint8_t)0x00;               // BISECT B: Port C (I2C) off
  PCMSK2 = (uint8_t)0x7C;               // Port D: D2-D6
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

void loop() {
  wdt_reset();                          // no watchdog self-resets:
                                        // remaining resets = brownout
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
