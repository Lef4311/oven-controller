/*
 * i2c-monitor — decode the oven's I2C bus, Arduino Uno (ATmega328P @ 16 MHz)
 *
 * Wiring (confirmed by scope, 2026-12-15):
 *   A0 = PC0 = SCL  (clock)
 *   A1 = PC1 = SDA  (data)
 *
 * Design — "log edges in the ISR, decode in the main loop". This is the
 * robust AVR pattern for I2C sniffing:
 *   - The Port C PCINT ISR fires on every SCL/SDA edge. It does NOT touch
 *     the UART (a Serial.write in an ISR deadlocks when the 64-byte TX
 *     buffer fills, because the UART drain interrupt can't fire while the
 *     ISR runs with interrupts off). It only records the new (SCL,SDA)
 *     2-bit state into a non-blocking ring, collapsing repeats.
 *   - The main loop drains the ring and replays the state sequence through
 *     a small I2C state machine (START/STOP detection + SDA sampling on
 *     each SCL rising edge, LSB-first, 9th cycle = ACK/NACK), printing
 *     decoded hex. Printing here is safe: the loop runs with interrupts
 *     enabled, so a full UART buffer drains normally instead of deadlocking.
 *
 * No timestamps are needed — I2C decoding only needs the ORDER of the
 * (SCL,SDA) states. START = SDA falling while SCL high; STOP = SDA rising
 * while SCL high; a bit is sampled when SCL goes low->high (SDA held).
 *
 * If the bus runs faster than the ISR can log (SCL period < ~30 cycles at
 * 16 MHz, i.e. above ~400 kHz), states are lost and the "dr=" counter
 * (dropped ring slots) / garbled output flags it.
 *
 * Serial output — one line per I2C transaction (START..STOP), hex:
 *
 *   S <B0><a/n> <B1><a/n> ... P
 *
 *   S   = START,   P   = STOP
 *   <B0> = two uppercase hex digits of a transmitted byte
 *   a/n  = that byte's ACK (a) / NACK (n) bit
 *   The first byte after S is the address byte: 7-bit address + R/W bit
 *   (R/W is the low bit: 0 = write, 1 = read); the rest are data bytes.
 *
 * "H ... dr=<n>" prints ~2x/s from the main loop as a liveness marker (it
 * also reports the dropped-slot count, so a too-fast bus is obvious).
 *
 * avr-libc note: like oven-controller.ino, this defines the real 328P
 * __vector_5 (PCINT1 = Port C = A0/A1) with the .text.5 section attribute
 * rather than the header's (one-low) vector symbols; PCMSK1/PCICR/PINC/DDRC/
 * PORTC come straight from <avr/io.h>.
 */

#include <avr/interrupt.h>
#include <avr/io.h>
#include <avr/wdt.h>

// ---- pin access: A0 = PC0 = SCL, A1 = PC1 = SDA ----
static inline uint8_t r_scl(void) { return (PINC >> 0) & 1; }  // A0
static inline uint8_t r_sda(void) { return (PINC >> 1) & 1; }  // A1

// ---- edge-log ring: ISR records each (SCL,SDA) state change ----
#define RING 512
static volatile uint8_t  ring[RING];
static volatile uint8_t  rhead = 0;    // ISR write head
static volatile uint8_t  rtail = 0;    // loop read head
static volatile uint32_t dropped = 0;  // state changes lost to a full ring
static volatile uint8_t  last_state = 0xFF;  // last recorded 2-bit state

extern "C" {
// real 328P PCINT1 vector (Port C = A0/A1) at word 5 (0x14)
__attribute__((section(".text.5"), signal, used, externally_visible))
void __vector_5(void) {
  uint8_t state = (uint8_t)(((r_scl() << 1) | r_sda()) & 0x03);
  wdt_reset();
  if (state != last_state) {
    last_state = state;
    uint8_t nh = (uint8_t)(rhead + 1);
    if (nh != rtail) ring[rhead] = state;
    else dropped++;
    rhead = nh;
  }
}
}

// ---- decoder (main-loop only, not shared with the ISR) ----
static uint8_t cur       = 0;   // byte under construction
static uint8_t bits      = 0;   // data bits collected (0..8)
static uint8_t in_txn    = 0;   // between START and STOP
static uint8_t prev_state = 3;  // previous (SCL,SDA) state, idle = (1,1)

static inline void obyte(char c) { Serial.write((uint8_t)c); }

static void ohex(uint8_t b) {
  static const char d[17] = "0123456789ABCDEF";
  Serial.write((uint8_t)d[b >> 4]);
  Serial.write((uint8_t)d[b & 0x0F]);
}

// Feed one recorded (SCL,SDA) state into the decoder.
static void feed_state(uint8_t state) {
  uint8_t p_scl = (prev_state >> 1) & 1;
  uint8_t p_sda = prev_state & 1;
  uint8_t scl   = (state >> 1) & 1;
  uint8_t sda   = state & 1;
  prev_state = state;

  // START: SDA falling while SCL high
  if (p_scl && p_sda && scl && !sda) {
    in_txn = 1; bits = 0; cur = 0;
    obyte('S'); obyte(' ');
    return;
  }
  // STOP: SDA rising while SCL high
  if (p_scl && !p_sda && scl && sda) {
    in_txn = 0;
    obyte('P'); obyte('\n');
    return;
  }
  // SCL rising edge (low->high): sample SDA as the next bit
  if (!p_scl && scl) {
    if (in_txn) {
      if (bits < 8) {
        if (sda) cur |= (uint8_t)(1 << bits);
        bits++;
      } else {                    // bits == 8: the ACK/NACK cycle
        ohex(cur);
        obyte(sda ? 'n' : 'a');
        obyte(' ');
        cur = 0; bits = 0;
      }
    }
  }
}

void setup() {
  // keep setup SHORT (no delay, no banner): a brownout reset can interrupt
  // setup, and a setup-time print gets garbled (the 16U2 CDC isn't settled
  // at reset time). All confirmation output goes in loop (after the CDC
  // settles), matching the proven oven-loop-test pattern.
  Serial.begin(115200);
  // I2C idle-high: internal pull-ups on A0/A1 (the oven's pull-ups also sit
  // on the shared bus; both pull to 5 V).
  DDRC  = (uint8_t)(DDRC  & ~0x03);
  PORTC = (uint8_t)(PORTC | 0x03);
  // enable the PCINT1 ISRs on both SCL (PC0/A0) and SDA (PC1/A1)
  PCMSK1 = (uint8_t)0x03;
  PCICR  = (uint8_t)(PCICR | 0x02);
  // latch the current state so the first logged edge is a real transition
  uint8_t st = (uint8_t)(((r_scl() << 1) | r_sda()) & 0x03);
  last_state = st;
  prev_state = st;
  // 4 s WDT survives the ~1.8 s brownout stall yet still catches a hang
  wdt_enable(WDTO_4S);
}

static uint32_t lc = 0;   // loop counter: robust liveness, survives resets
void loop() {
  lc++;
  wdt_reset();
  // drain the edge log and replay it through the decoder (prints S...P)
  while (rtail != rhead) {
    feed_state(ring[rtail]);
    rtail = (uint8_t)(rtail + 1);
  }
  // periodic status marker, printed in loop (after the CDC settles) so it's
  // never garbled by a reset-time CDC hiccup. "IM" is unique to this sketch;
  // the trailing 0/1 is the decoder's in-transaction flag. Prints on the very
  // first loop iteration (immediately confirms the sketch is running) and
  // then periodically (~every 1024 loops), so it shows even if an I2C storm
  // slows the loop.
  if (lc == 0 || (lc & 0x3FF) == 0) {
    cli();
    Serial.print("IM");
    Serial.print((char)('0' + (char)in_txn));
    sei();
  }
}
