/*
 * i2c-decode2 — oven I2C decoder with repeated-START handling + raw log.
 *
 * A0 = PC0 = SCL, A1 = PC1 = SDA (scope-confirmed). Bus ~60 kHz
 * (SCL period ~16.7 us, ~8.3 us per phase). Uno ATmega328P @ 16 MHz.
 *
 * Polls (SCL,SDA) at ~1-2 MHz (16-33 samples per SCL phase) and feeds each
 * state change to two consumers:
 *
 *  1. DECODER — START and repeated START (Sr) are both (1,1)->(1,0); STOP is
 *     (1,0)->(1,1); each SCL rising edge samples one bit (LSB-first, the 9th
 *     cycle = ACK/NACK). A START/Sr while already in a transaction ends the
 *     current RUN (printed with no STOP marker) and starts a new one, so a
 *     multi-part transaction "S a1 d1 Sr a2 d2 P" comes out as two lines:
 *         S a1<n> d1<n>
 *         r a2<n> d2<n> P
 *     The 'r' prefix marks a run that began with a repeated START. This is
 *     what separates a clean 0x74 write from one glued to a following read.
 *
 *  2. RAW LOG — every (SCL,SDA) state change is recorded with a 12-bit
 *     loop-counter delta in a RAM ring buffer and flushed to serial when
 *     full, as "d<3hex><state>" (state = SCL<<1|SDA, 0-3). The deltas let a
 *     post-processor reconstruct the exact SCL/SDA edge timing to verify a
 *     specific address (0x70/0x74) bit-for-bit.
 *
 * Serial: 921600 (fast enough that the raw-log flush gaps stay short).
 *
 * Line types:
 *   S <b0><a/n> ... <bn><a/n> [P]    run started by a full START
 *   r <b0><a/n> ... <bn><a/n> [P]    run started by a repeated START
 *   d<3hex><state>                     raw state change (state 0-3)
 *   #                                  liveness marker
 */
#include <avr/io.h>

static inline uint8_t r_scl(void){ return (PINC >> 0) & 1; }  // A0
static inline uint8_t r_sda(void){ return (PINC >> 1) & 1; }  // A1

static const char hx[16] = "0123456789ABCDEF";

// ---------------- decoder ----------------
static uint8_t prev  = 3;    // previous (SCL<<1|SDA); idle = 3
static uint8_t cur   = 0;    // byte under construction
static uint8_t bits  = 0;    // data bits collected (0..8)
static uint8_t in_txn = 0;   // between START and STOP
static char    run_mk = 'S'; // marker of the run being built

#define MAXF 40
static uint8_t frame[MAXF];
static uint8_t ackb[MAXF];
static uint8_t fn = 0;

static void print_run(char marker, uint8_t with_p) {
  static char out[2 + MAXF * 4 + 2];
  int n = 0;
  out[n++] = marker; out[n++] = ' ';
  for (uint8_t i = 0; i < fn; i++) {
    out[n++] = hx[frame[i] >> 4];
    out[n++] = hx[frame[i] & 0x0F];
    out[n++] = ackb[i] ? 'n' : 'a';
    out[n++] = ' ';
  }
  if (with_p) out[n++] = 'P';
  out[n++] = '\n';
  Serial.write((uint8_t *)out, (size_t)n);
}

static void feed(uint8_t st) {
  uint8_t pscl = (prev >> 1) & 1, psda = prev & 1;
  uint8_t scl  = (st >> 1) & 1,   sda  = st & 1;
  prev = st;

  if (pscl && psda && scl && !sda) {            // START or Sr
    if (fn) print_run(run_mk, 0);               // end previous run (no STOP)
    run_mk  = in_txn ? 'r' : 'S';               // Sr if mid-transaction, else full
    in_txn  = 1; bits = 0; cur = 0; fn = 0;
    return;
  }
  if (pscl && !psda && scl && sda) {            // STOP
    if (fn) print_run(run_mk, 1);
    in_txn = 0; fn = 0; bits = 0; cur = 0; run_mk = 'S';
    return;
  }
  if (!pscl && scl && in_txn) {                 // SCL rising: sample SDA
    if (bits < 8) {
      if (sda) cur |= (uint8_t)(1u << bits);
      bits++;
    } else {                                    // 9th cycle = ACK/NACK
      if (fn < MAXF) { frame[fn] = cur; ackb[fn] = sda ? 1 : 0; fn++; }
      cur = 0; bits = 0;
    }
  }
}

// ---------------- raw transition log ----------------
static uint32_t lc = 0;       // free-running loop counter (timestamp)
static uint32_t last = 0;     // lc of the last logged change
#define RB 120
static uint16_t rd[RB];       // 12-bit lc delta per change
static uint8_t  rs[RB];       // state 0-3 per change
static uint8_t  rn = 0;
static uint8_t  rlog = 1;     // logging paused while flushing

static void flush_raw(void) {
  rlog = 0;
  static char out[RB * 6 + 2];
  int n = 0;
  for (uint8_t i = 0; i < rn; i++) {
    out[n++] = 'd';
    out[n++] = hx[rd[i] >> 8];
    out[n++] = hx[(rd[i] >> 4) & 0xF];
    out[n++] = hx[rd[i] & 0xF];
    out[n++] = (char)('0' + rs[i]);
    out[n++] = '\n';
  }
  Serial.write((uint8_t *)out, (size_t)n);
  rn = 0;
  rlog = 1;
}

static void log_change(uint8_t st) {
  if (!rlog) return;
  uint16_t dl = (uint16_t)(lc - last); last = lc;
  if (dl > 0xFFF) dl = 0xFFF;
  rd[rn] = dl; rs[rn] = st; rn++;
  if (rn >= RB) flush_raw();
}

void setup() {
  Serial.begin(921600);
  DDRC  = (uint8_t)(DDRC  & ~0x03);   // A0/A1 as inputs
  PORTC = (uint8_t)(PORTC  | 0x03);   // internal pull-ups on (oven's sit in parallel)
  prev  = (uint8_t)((r_scl() << 1) | r_sda());
  last  = lc;
}

void loop() {
  lc++;
  uint8_t st = (uint8_t)((r_scl() << 1) | r_sda());
  if (st != prev) { log_change(st); feed(st); }
  if ((lc & 0x1FFFFF) == 0) { cli(); Serial.write((uint8_t)'#'); sei(); }
}
