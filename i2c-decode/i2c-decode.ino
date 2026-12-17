/*
 * i2c-decode — decode the oven's I2C bus, Arduino Uno (ATmega328P @ 16 MHz)
 *
 * Wiring (scope-confirmed): A0 = PC0 = SCL, A1 = PC1 = SDA.
 * Bus rate measured at ~60 kHz (SCL period ~16.7 us, ~8.3 us per SCL phase).
 *
 * Why polling instead of a PCINT ISR:
 *   At 60 kHz a PCINT edge storm is ~60k interrupts/s ~ 75% of the CPU,
 *   which starves the main loop to silence (the failure mode of the ISR
 *   build). A bare main-loop poll runs at ~1-2 MHz (16-33 samples per SCL
 *   phase) and catches every edge with zero interrupt overhead.
 *
 * Why buffer-then-print (not per-byte print):
 *   One 115200-baud char is ~10 us, so a 4-char per-byte print is ~40 us.
 *   The next SCL rising edge arrives 16.7 us later, so a per-byte print
 *   would overrun it and drop bits. Instead the decoder stores each byte in
 *   RAM (a few cycles, no stall) and prints the whole frame in one shot on
 *   STOP, which lands in the idle gap between transactions.
 *
 * Decoder: START = SDA falling while SCL high; STOP = SDA rising while SCL
 * high; each SCL low->high samples one bit (LSB-first, 9th cycle = ACK/NACK).
 *
 * Output: one line per transaction, hex:
 *   S <b0><a/n> <b1><a/n> ... P
 *   S=START, P=STOP, <bn>=hex byte, a=ACK n=NACK. First byte = 7-bit
 *   address + R/W (low bit). '#' is a periodic liveness marker.
 */
#include <avr/io.h>

static inline uint8_t r_scl(void) { return (PINC >> 0) & 1; }  // A0
static inline uint8_t r_sda(void) { return (PINC >> 1) & 1; }  // A1

// ---- decoder state ----
static uint8_t prev_state = 3;   // previous (SCL<<1|SDA); idle = 3 (1,1)
static uint8_t cur   = 0;        // byte under construction
static uint8_t bits  = 0;        // data bits collected (0..8)
static uint8_t in_txn = 0;       // between START and STOP

// ---- frame buffer (filled during a transaction, printed on STOP) ----
#define MAXF 32
static uint8_t frame[MAXF];
static uint8_t ackb[MAXF];       // 1 = NACK (SDA high on the ACK cycle)
static uint8_t fn = 0;

static const char hx[16] = "0123456789ABCDEF";

static void print_frame(void) {
  static char out[4 + MAXF * 4 + 2];
  int n = 0;
  out[n++] = 'S'; out[n++] = ' ';
  for (uint8_t i = 0; i < fn; i++) {
    out[n++] = hx[frame[i] >> 4];
    out[n++] = hx[frame[i] & 0x0F];
    out[n++] = ackb[i] ? 'n' : 'a';
    out[n++] = ' ';
  }
  out[n++] = 'P'; out[n++] = '\n';
  Serial.write((uint8_t*)out, (size_t)n);   // one shot, in the idle gap
}

static void feed_state(uint8_t state) {
  uint8_t pscl = (prev_state >> 1) & 1;
  uint8_t psda = prev_state & 1;
  uint8_t scl  = (state >> 1) & 1;
  uint8_t sda  = state & 1;
  prev_state = state;

  if (pscl && psda && scl && !sda) {           // START
    in_txn = 1; bits = 0; cur = 0; fn = 0;
    return;
  }
  if (pscl && !psda && scl && sda) {           // STOP
    in_txn = 0;
    if (fn) print_frame();
    return;
  }
  if (!pscl && scl) {                          // SCL rising: sample SDA
    if (in_txn) {
      if (bits < 8) {
        if (sda) cur |= (uint8_t)(1 << bits);
        bits++;
      } else {                                 // 9th cycle = ACK/NACK
        if (fn < MAXF) {
          frame[fn] = cur;
          ackb[fn]  = sda ? 1 : 0;
          fn++;
        }
        cur = 0; bits = 0;
      }
    }
  }
}

static uint32_t lc = 0;

void setup() {
  Serial.begin(115200);
  // A0/A1 as inputs with internal pull-ups for idle-high (the oven's own
  // pull-ups sit in parallel on the bus; both pull to 5 V).
  DDRC  = (uint8_t)(DDRC  & ~0x03);
  PORTC = (uint8_t)(PORTC  | 0x03);
  // latch the current state so the first decoded edge is a real transition
  prev_state = (uint8_t)((r_scl() << 1) | r_sda());
}

void loop() {
  lc++;
  uint8_t state = (uint8_t)((r_scl() << 1) | r_sda());
  if (state != prev_state) {
    feed_state(state);
  }
  // liveness marker (~every 2M loop iterations), kept atomic so it never
  // splits a frame line
  if ((lc & 0x1FFFFF) == 0) {
    cli(); Serial.write((uint8_t)'#'); sei();
  }
}
