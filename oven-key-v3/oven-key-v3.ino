/*
 * oven-key-v3.8 - keypad key-press simulation, Arduino Uno (ATmega328P @ 16 MHz)
 *
 * Measured scan (scan-capture, 2026-12-17): 12.5 us slots, rows back to
 * back with no gap, active LOW:
 *   +0      D4 released (HIGH)
 *   +25.0   D3 low 12.5 us          (row 2)
 *   +37.5   D2 low 12.5 us          (row 1)   starts the instant D3 ends
 *   +50.0   D6 low 12.5 us          (row 5)
 *   +62.5   no row
 *   +75.0   D5 low 12.5 us          (row 4)
 *   +87.5   D4 low ~21 us (or 25 ms after the last sweep)   (row 3)
 * 3 sweeps per burst, a burst every 25 ms.
 *
 * Why v2.x missed: an ISR needs ~1.7 us just to start; a late pull misses
 * the oven's sampling point, a late release ghosts the NEXT row.
 *
 * v3: no ISR in the timing path. While a key is armed:
 *  FOLLOW mode (default for all keys since v3.2): pure mirror. The column
 *    is pulled within <=6 cycles of the row falling and released within
 *    <=6 cycles of it rising (interrupts off while held). Verified on the
 *    oven: ~150 ms taps of 1/1, 2/2, 2/3, 2/1 register cleanly. Holds of
 *    1-2.5 s made the oven pause its scan / show an error: tap, don't hold.
 *  PREDICT mode (only with "MP"; experimental, caused repeated presses)
 *    A tight asm loop (<=6 cycles) detects the predecessor edge one slot
 *    earlier (trigger). Interrupts go off; Timer1 compare A/B pull the
 *    column LEAD ticks before the armed row falls and release it TAIL
 *    ticks before the row rises. If the armed row does not fall within
 *    ~1.5 us of the pull (scan changed), the column is released at once
 *    (v3.1) so a wrong window cannot press another row's key. The trigger->row offsets are LEARNED
 *    at arm time over 8 sweeps with the same detection code, so fixed
 *    latencies cancel out.
 *    If an ISR ran just before the trigger was seen (late detection),
 *    that window is skipped rather than risk a ghost.
 *
 * I2C sniffer (v3.3/v3.4): the oven's SCL high pulses are only 2.2-3.4 us,
 * so a pin-change ISR loses bits. A polling asm loop (<= 9 cycles between
 * samples) decodes START/STOP/bits; all bookkeeping and output happens
 * right after SCL falls (>= 7.5 us of SCL low).
 *
 * Wiring: D2-D6 rows (inputs, never driven); D8-D11 columns, open-drain
 * (PORT=0, DDR=1 = LOW, DDR=0 = hi-Z). GND common. D0/D1 USB only.
 *
 * Serial 1,000,000 baud 8N1 (v3.3; was 115200), one command per line:
 *   "R C"       arm key row R (1-5 = D2-D6), column C (1-4 = D8-D11).
 *               Same key again = refresh hold timer. Auto-release after
 *               3 s without refresh.
 *   "0 0"       release
 *   "?"         status + timing diagnostics
 *   "W L T"     set LEAD and TAIL in ticks (1 tick = 62.5 ns); re-learns
 *   "C R C"     diagnostic: hold R/C as a mirror ~2.5 s, record row edges
 *               ("C 0 0" = passive: drive nothing, record a real press)
 *   I2C sniffer (A0 = SCL, A1 = SDA), always running while no key is held:
 *     LED lines (always): "LED <1/1> <2/2> <2/3> <2/1> <b3b4>" on every change of
 *               the four mode LEDs (0x38 frame 70 00 26 b3 b4; blink ~1 Hz).
 *               "?" also re-sends the current LED line.
 *     ST lines (always, v3.7): "ST <s1> <s2> <d0..d4>" on every change of the
 *               0x3A display frame: s1 bit 0x02 = a segment is running
 *               (s2 is a display symbol), d0..d4 = display segment bytes.
 *     "I1" / "I0" raw transaction lines for 0x38-0x3B on / off (default off),
 *     "IA" raw lines for all addresses: "I 70a 00a 26a P" (wire bytes,
 *               a/n = ACK/NACK, P = STOP, - = repeated START).
 *   "MF" / "MP" force FOLLOW / PREDICT mode for the next arm ("MA" = auto)
 * Replies: "BOOT ...", "A R C", "A 0 0", "A 0 0 TIMEOUT", "E ...",
 *   "L ..." (learn result), "S ..." / "T ..." / "D ..." (status)
 * Ticks are Timer1 @ 16 MHz (62.5 ns).
 */
#include <avr/io.h>
#include <avr/interrupt.h>
#include <avr/wdt.h>

#define ROW_MASK 0x7C
#define COL_MASK 0x0F
#define LEARN_N 8
#define HOLD_OVF 732               // 3 s in Timer1 overflows (4.096 ms)

// ---------------- interrupts (only outside the timing windows) ------
static volatile uint16_t isrT;     // TCNT1 at the end of the last ISR
static volatile uint8_t toCnt;     // trigger-wait timeout countdown (overflows)
static volatile uint16_t ovf;      // overflow counter (time base for hold timeout)

ISR(TIMER1_OVF_vect) {
  ovf++;
  if (toCnt && !--toCnt) GPIOR0 |= 1;   // abort the trigger wait
  isrT = TCNT1;
}

static volatile uint8_t rxb[32], rxw, rxr;
ISR(USART_RX_vect) {
  uint8_t c = UDR0, n = (uint8_t)((rxw + 1) & 31);
  if (n != rxr) { rxb[rxw] = c; rxw = n; }
  GPIOR0 |= 2;                         // tell the sniffer a command is coming
  isrT = TCNT1;
}

// ---------------- UART TX (blocking, only outside timing windows) ---
static void tx(char c) { while (!(UCSR0A & _BV(UDRE0))) ; UDR0 = c; }
static void txs(const char *s) { while (*s) tx(*s++); }
static void txu(uint32_t v) { char b[11]; uint8_t i = 0; do { b[i++] = '0' + v % 10; v /= 10; } while (v); while (i) tx(b[--i]); }
static void txi(int32_t v) { if (v < 0) { tx('-'); v = -v; } txu((uint32_t)v); }
static void sp() { tx(' '); }
static void nl() { tx('\r'); tx('\n'); }

// ---------------- polling primitives --------------------------------
// Wait until (PIND & m) is zero (LOW) / non-zero (HIGH). 3 samples per
// loop (gap <= 6 cycles), abort when bit ABIT of I/O register AREG is
// set. On detection DDRB = v is written immediately (<= 6+1 cycles
// after the edge). Returns 1 = detected, 0 = aborted (DDRB untouched).
#define WAITFN(NAME, BR, AREG, ABIT)                                        \
  static inline __attribute__((always_inline)) uint8_t NAME(uint8_t m, uint8_t v) { \
    uint8_t t, r;                                                           \
    asm volatile(                                                           \
      "1: in %[t], %[pind] \n\t and %[t], %[m] \n\t " BR " 2f \n\t"          \
      "   in %[t], %[pind] \n\t and %[t], %[m] \n\t " BR " 2f \n\t"          \
      "   in %[t], %[pind] \n\t and %[t], %[m] \n\t " BR " 2f \n\t"          \
      "   sbic %[areg], %[abit] \n\t rjmp 3f \n\t rjmp 1b \n\t"              \
      "2: out %[ddrb], %[v] \n\t ldi %[r], 1 \n\t rjmp 4f \n\t"              \
      "3: ldi %[r], 0 \n\t"                                                 \
      "4: \n\t"                                                             \
      : [t] "=&r"(t), [r] "=&d"(r)                                          \
      : [m] "r"(m), [v] "r"(v), [pind] "I"(_SFR_IO_ADDR(PIND)),             \
        [ddrb] "I"(_SFR_IO_ADDR(DDRB)), [areg] "I"(_SFR_IO_ADDR(AREG)),     \
        [abit] "I"(ABIT));                                                  \
    return r;                                                               \
  }
WAITFN(waitLowG,  "breq", GPIOR0, 0)       // abort: timeout flag (ISR)
WAITFN(waitHighG, "brne", GPIOR0, 0)
WAITFN(waitLowB,  "breq", TIFR1, OCF1B)    // abort: compare B (ints off)
WAITFN(waitHighB, "brne", TIFR1, OCF1B)

// wait for OCF1A then DDRB = v (<= 3 cycles jitter)
static inline __attribute__((always_inline)) void atCompA(uint8_t v) {
  asm volatile("1: sbis %[tifr], %[f] \n\t rjmp 1b \n\t out %[ddrb], %[v] \n\t"
               :: [tifr] "I"(_SFR_IO_ADDR(TIFR1)), [f] "I"(OCF1A),
                  [ddrb] "I"(_SFR_IO_ADDR(DDRB)), [v] "r"(v));
}
static inline __attribute__((always_inline)) void atCompB(uint8_t v) {
  asm volatile("1: sbis %[tifr], %[f] \n\t rjmp 1b \n\t out %[ddrb], %[v] \n\t"
               :: [tifr] "I"(_SFR_IO_ADDR(TIFR1)), [f] "I"(OCF1B),
                  [ddrb] "I"(_SFR_IO_ADDR(DDRB)), [v] "r"(v));
}

static uint16_t ovfNow(void) { cli(); uint16_t v = ovf; sei(); return v; }
static inline void armTimeout(void) { toCnt = 25; GPIOR0 &= (uint8_t)~1; }  // ~100 ms
static inline void armB(uint16_t at) { OCR1B = at; TIFR1 = _BV(OCF1B); }

// ---------------- key state ------------------------------------------
enum { M_AUTO, M_FOLLOW, M_PREDICT };
static uint8_t forceMode = M_AUTO;
static uint8_t armRow, armCol, mode;      // armRow 0 = idle
static uint8_t rm, cm, onV, offV;         // row mask, col mask, DDRB values
static uint8_t trigM, trigFall;           // predecessor trigger
static uint16_t armSince;
static uint8_t lead = 3, tail = 8;        // ticks

// learned offsets (ticks after trigger detection)
static uint16_t t1min, t1max, t2min, t2max;
static uint16_t onOff, offOff;
static uint8_t learned;

// diagnostics
static uint16_t nFire, nSkip, nLate, nMiss, nTo;
static int16_t leadMin, leadMax, tailMin, tailMax, crMin, crMax;
static void resetDiag(void) {
  nFire = nSkip = nLate = nMiss = nTo = 0;
  leadMin = tailMin = crMin = 32767; leadMax = tailMax = crMax = -32768;
}

// predecessor table, index row-1:  mask of trigger pin, 1 = falling edge
//   row1 D2 <- D3 falls (slot before)      row2 D3 <- D4 rises (2 slots before)
//   row3 D4 <- D5 falls                    row4 D5 <- D6 rises (gap slot)
//   row5 D6 <- D2 falls
static const uint8_t PRED_M[5] = { _BV(3), _BV(4), _BV(5), _BV(6), _BV(2) };
static const uint8_t PRED_F[5] = { 1, 0, 1, 0, 1 };

static void release(void) {
  cli(); DDRB &= (uint8_t)~COL_MASK; sei();
  armRow = armCol = 0; learned = 0;
}

static void arm(uint8_t row, uint8_t col) {
  if (row < 1 || row > 5 || col < 1 || col > 4) { txs("E range: row 1-5, col 1-4"); nl(); return; }
  armSince = ovfNow();
  if (row == armRow && col == armCol) { txs("A "); txu(row); sp(); txu(col); nl(); return; }
  release();
  armRow = row; armCol = col;
  rm = (uint8_t)(1 << (row + 1));
  cm = (uint8_t)(1 << (col - 1));
  offV = (uint8_t)(DDRB & ~COL_MASK);
  onV = (uint8_t)(offV | cm);
  trigM = PRED_M[row - 1]; trigFall = PRED_F[row - 1];
  mode = forceMode != M_AUTO ? forceMode : M_FOLLOW;   // v3.2: mirror by default (oven detects it reliably)
  learned = 0; resetDiag();
  txs("A "); txu(row); sp(); txu(col); txs(mode == M_FOLLOW ? " FOLLOW" : " PREDICT"); nl();
}

// wait for the trigger edge with interrupts on. 1 = seen.
static inline __attribute__((always_inline)) uint8_t waitTrigger(void) {
  armTimeout();
  if (trigFall) { if (!waitHighG(trigM, offV)) return 0; return waitLowG(trigM, offV); }
  else          { if (!waitLowG(trigM, offV))  return 0; return waitHighG(trigM, offV); }
}

// ---- learn: trigger -> armed row fall (t1) and rise (t2) ----------------
static void learnOnce(uint8_t i) {
  if (!waitTrigger()) { nTo++; return; }
  cli();
  uint16_t tD = TCNT1;
  armB(tD + 1600);                         // 100 us window
  if (!waitLowB(rm, offV)) { sei(); nMiss++; return; }
  uint16_t a = (uint16_t)(TCNT1 - tD);
  armB(tD + 1600);
  uint8_t ok2 = waitHighB(rm, offV);
  uint16_t b = (uint16_t)(TCNT1 - tD);
  sei();
  if ((uint16_t)(tD - isrT) < 64) { nSkip++; return; }
  if (a < t1min) t1min = a;
  if (a > t1max) t1max = a;
  if (ok2) { if (b < t2min) t2min = b; if (b > t2max) t2max = b; }
  (void)i;
}

static uint8_t learnPhase;
static void learnReset(void) { learnPhase = 0; t1min = t2min = 0xFFFF; t1max = t2max = 0; }

// ---- one predicted press window -----------------------------------------
static void pressOnce(void) {
  if (!waitTrigger()) { nTo++; return; }
  cli();
  uint16_t tD = TCNT1;
  if ((uint16_t)(tD - isrT) < 64) { sei(); nSkip++; return; }   // detection may be late
  uint16_t tOnT = tD + onOff;
  OCR1A = tOnT; armB(tOnT + lead + 24);  // B first = miss guard
  TIFR1 = _BV(OCF1A);
  if ((int16_t)(tOnT - TCNT1) < 8) { sei(); nLate++; return; }
  atCompA(onV);                           // column LOW
  uint16_t tOn = TCNT1;
  uint8_t fell = waitLowB(rm, onV);       // armed row must fall within ~1.5 us
  uint16_t tF = TCNT1;
  if (!fell) {                            // schedule wrong (scan changed):
    DDRB = offV;                          // release at once, no ghost key
    sei(); nFire++; nMiss++; return;
  }
  armB(tD + offOff);
  atCompB(offV);                          // column released
  uint16_t tOff = TCNT1;
  // measure column rise and armed-row rise after the release
  int16_t cr = -1, rr = -1;
  for (uint8_t k = 0; k < 120 && (cr < 0 || rr < 0); k++) {
    uint8_t b = PINB, d = PIND; uint16_t n = TCNT1;
    if (cr < 0 && (b & cm)) cr = (int16_t)(n - tOff);
    if (rr < 0 && (d & rm)) rr = (int16_t)(n - tOff);
  }
  sei();
  nFire++;
  int16_t le = (int16_t)(tF - tOn);
  if (le < leadMin) leadMin = le;
  if (le > leadMax) leadMax = le;
  if (rr >= 0) { if (rr < tailMin) tailMin = rr; if (rr > tailMax) tailMax = rr; }
  if (cr >= 0) { if (cr < crMin) crMin = cr; if (cr > crMax) crMax = cr; }
}

// ---- follow (mirror) ---------------------------------------------------
static void followOnce(void) {
  armTimeout();
  if (!waitHighG(rm, offV)) { nTo++; return; }
  armTimeout();
  if (!waitLowG(rm, onV)) { nTo++; return; }        // pull on detection
  cli();
  uint16_t tOn = TCNT1;
  // v3.6: interrupts off for at most 40 us (covers every 12.5 us slot, so
  // the release is exact). Was 3.75 ms: on row 3 (D4, LOW up to 25 ms
  // between bursts) that overran the 2-byte UART FIFO at 1 Mbaud and the
  // host's "0 0" got lost.
  armB(tOn + 640);
  uint8_t up = waitHighB(rm, offV);                 // release on detection
  sei();
  if (!up) {
    // long LOW: keep mirroring with interrupts on (the next row after D4
    // comes 25 us later, so an ISR delaying the release is harmless)
    armTimeout();
    if (!waitHighG(rm, offV)) { DDRB = offV; nTo++; }   // ~100 ms cap
  }
  nFire++;
}


// ---- capture: hold key as a mirror and record every row edge ----------
// "C R C": column C follows row R (pulled while R is LOW) for ~2.5 s or
// CAP_N edges, every row edge timestamped (ticks). Then printed as
//   <dt_ticks> <D2..D6> <D8..D11>  followed by "CE <n>"
#define CAP_N 150
static uint32_t capT[CAP_N]; static uint8_t capR[CAP_N], capC[CAP_N];
static uint16_t capOvf = 610;           // ~2.5 s
static void capture(uint8_t row, uint8_t col) {
  if (row > 5 || col > 4 || (row && !col)) { txs("E range"); nl(); return; }
  release();
  // row 0: passive, nothing driven (record a physical press)
  uint8_t m = row ? (uint8_t)(1 << (row + 1)) : 0, c = col ? (uint8_t)(1 << (col - 1)) : 0;
  uint8_t off = (uint8_t)(DDRB & ~COL_MASK), on = (uint8_t)(off | c);
  uint16_t n = 0, hi = 0;
  wdt_reset();
  cli();
  TIFR1 = _BV(TOV1);
  uint8_t why = 0;
  if (!m) {                      // passive: start on the first anomaly
    // 1 = a column LOW, 2 = a row other than D4 LOW > 125 us,
    // 3 = no row edge for > ~40 ms (scan stopped)
    uint16_t w = 0, tE = TCNT1; uint8_t q = 0, p0 = PIND & ROW_MASK;
    for (;;) {
      uint8_t r = PIND & ROW_MASK, cc = PINB & COL_MASK; uint16_t now = TCNT1;
      if (cc != COL_MASK && w > 24) { why = 1; break; }
      if (r != p0) { p0 = r; tE = now; q = 0; }
      else if ((r | _BV(4)) != ROW_MASK && (uint16_t)(now - tE) > 2000 && w > 24) { why = 2; break; }
      if (TIFR1 & _BV(TOV1)) {
        TIFR1 = _BV(TOV1); wdt_reset();
        if (++q > 10 && w > 24) { why = 3; break; }
        if (++w > 2440) { sei(); txs("CE 0 no press"); nl(); return; }
      }
    }
  }
  uint8_t pr = PIND & ROW_MASK;
  DDRB = (!m || (pr & m)) ? off : on;
  uint16_t t0 = TCNT1, tEdge = t0;
  uint8_t forced = 0;            // guard fired: column released while row still LOW
  while (n < CAP_N) {
    uint8_t r;
    for (;;) {
      r = PIND & ROW_MASK;
      if (r != pr) break;
      if (m && !forced && !(r & m) && (uint16_t)(TCNT1 - tEdge) > 2000) {
        // armed row LOW > 125 us (longer than any slot): release the column
        // and log a marker (bit 7) so the reaction of the row can be seen
        DDRB = off; forced = 1;
        uint16_t lo2 = TCNT1;
        capT[n] = ((uint32_t)hi << 16 | lo2) - t0; capR[n] = r | 0x80; capC[n] = PINB & COL_MASK;
        if (++n >= CAP_N) goto done;
      }
      if (TIFR1 & _BV(TOV1)) { TIFR1 = _BV(TOV1); hi++; wdt_reset(); }
      if (hi > capOvf) goto done;
    }
    if (r & m) forced = 0;
    DDRB = (!m || forced || (r & m)) ? off : on;
    uint16_t lo = TCNT1;
    tEdge = lo;
    if ((TIFR1 & _BV(TOV1)) && lo < 0x8000) { TIFR1 = _BV(TOV1); hi++; }
    capT[n] = ((uint32_t)hi << 16 | lo) - t0; capR[n] = r; capC[n] = PINB & COL_MASK; n++;
    pr = r;
  }
done:
  DDRB = off;
  sei();
  uint32_t prev = 0;
  for (uint16_t i = 0; i < n; i++) {
    wdt_reset();
    txu(capT[i] - prev); prev = capT[i]; sp();
    for (uint8_t b = 2; b <= 6; b++) tx(capR[i] & (1 << b) ? '1' : '0');
    sp(); for (uint8_t b = 0; b < 4; b++) tx(capC[i] & (1 << b) ? '1' : '0');
    if (capR[i] & 0x80) txs(" GUARD");
    nl();
  }
  txs("CE "); txu(n); txs(" trig "); txu(why); nl();
}


// ---- I2C sniffer (A0 = SCL = PC0, A1 = SDA = PC1), passive ---------------
// Runs whenever no key is armed. Tight polling (no pin-change ISR): START =
// SDA falls while SCL high, STOP = SDA rises while SCL high, data bit =
// SDA at SCL rising edge, 9th bit = ACK (LOW = ack). Nothing is processed
// at STOP (the bus is ~100 % busy): finished transactions are queued and
// printed one character per poll iteration, as
//   I <wire-byte><a|n> ... <P|->        (P = ended by STOP, - = by rep. START)
// Filter: wire address 0x70-0x77 (7-bit 0x38-0x3B, W and R); "IA" = all.
#define TXN_N 8
#define TXN_LEN 20
struct Txn { uint8_t n, stop, d; uint8_t b[TXN_LEN], a[TXN_LEN]; };
static Txn txq[TXN_N];
static uint8_t txW, txR;
static uint16_t sDrop, sTxn;
static uint8_t sniffOn = 1, sniffAll = 0, rawOn = 0;
static const char HEXD[] = "0123456789ABCDEF";

// ---- LED state from the 0x38 frame "70 00 26 <b3> <b4>" -------------------
// Found 2026-12-17: the four mode LEDs are bits of b3/b4 (one lit at a time,
// blinking ~1 Hz, so the state toggles with the blink):
//   key 1/1 = b4.0   key 2/2 = b4.1   key 2/3 = b3.1   key 2/1 = b3.0
// Reported on every change (3 identical frames in a row) as
//   LED <1/1> <2/2> <2/3> <2/1> <b3b4 hex>
static uint8_t ledB3 = 0xFF, ledB4 = 0xFF, candB3, candB4, candN, ledPend;
static void ledDecode(const uint8_t *b, uint8_t n) {   // (not Txn*: .ino prototypes)
  if (n < 5 || b[0] != 0x70 || b[1] != 0x00 || b[2] != 0x26) return;
  uint8_t b3 = b[3], b4 = b[4];
  if (b3 == candB3 && b4 == candB4) { if (candN < 255) candN++; }
  else { candB3 = b3; candB4 = b4; candN = 1; }
  if (candN == 3 && (b3 != ledB3 || b4 != ledB4)) { ledB3 = b3; ledB4 = b4; ledPend = 1; }
}
static char ledChar(uint8_t i) {           // "LED a b c d hhhh\r\n", i = 0..17
  static const char P[] = "LED ";
  if (i < 4) return P[i];
  if (i < 12) {
    if (i & 1) return ' ';
    uint8_t k = (uint8_t)((i - 4) >> 1);   // 0..3 = keys 1/1, 2/2, 2/3, 2/1
    uint8_t on = k == 0 ? (ledB4 & 1) : k == 1 ? (ledB4 & 2) : k == 2 ? (ledB3 & 2) : (ledB3 & 1);
    return on ? '1' : '0';
  }
  if (i == 12) return HEXD[ledB3 >> 4];
  if (i == 13) return HEXD[ledB3 & 15];
  if (i == 14) return HEXD[ledB4 >> 4];
  if (i == 15) return HEXD[ledB4 & 15];
  return i == 16 ? '\r' : '\n';
}


// wait for a change of PINC&3 (<= 9 cycles between samples). Returns the
// new state, or 0xFF if a command byte arrived (GPIOR0.1, set by the RX ISR)
// or Timer1 overflowed (TOV1 polled; its ISR is off while sniffing).
static inline __attribute__((always_inline)) uint8_t waitC(uint8_t prev) {
  uint8_t t;
  asm volatile(
    "1: in %[t], %[pinc] \n\t andi %[t], 3 \n\t cp %[t], %[pr] \n\t brne 2f \n\t"
    "   in %[t], %[pinc] \n\t andi %[t], 3 \n\t cp %[t], %[pr] \n\t brne 2f \n\t"
    "   in %[t], %[pinc] \n\t andi %[t], 3 \n\t cp %[t], %[pr] \n\t brne 2f \n\t"
    "   sbic %[gp], 1 \n\t rjmp 3f \n\t sbis %[tifr], %[tov] \n\t rjmp 1b \n\t"
    "3: ldi %[t], 0xFF \n\t"
    "2: \n\t"
    : [t] "=&d"(t)
    : [pr] "r"(prev), [pinc] "I"(_SFR_IO_ADDR(PINC)), [gp] "I"(_SFR_IO_ADDR(GPIOR0)),
      [tifr] "I"(_SFR_IO_ADDR(TIFR1)), [tov] "I"(TOV1));
  return t;
}

// output state machine: one character per call when the UART is free

// ---- oven status from the 0x3A display frame (v3.7) ------------------------
// Frame "74 90 00 <s1> <d0> <d1> <d2> <d3> <d4> <s2>" (wire bytes). Found
// 2026-12-17 with a test segment: running s1=02/22 (20 just before the end),
// idle s1=00. s2 is a display symbol, not a run flag (0A and 02 both seen
// at idle). d0-d4 = display segments
// (digits, not decoded yet). Reported on every change (3 identical frames)
// as  "ST <s1> <s2> <d0d1d2d3d4>".  "?" re-sends it.
static uint8_t stB[7] = {0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF};   // s1 s2 d0..d4
static uint8_t stC[7], stN, stPend;
static void stDecode(const uint8_t *b, uint8_t n) {
  if (n < 10 || b[0] != 0x74 || b[1] != 0x90 || b[2] != 0x00) return;
  uint8_t v[7] = { b[3], b[9], b[4], b[5], b[6], b[7], b[8] };
  uint8_t same = 1;
  for (uint8_t i = 0; i < 7; i++) if (v[i] != stC[i]) { same = 0; stC[i] = v[i]; }
  if (same) { if (stN < 255) stN++; } else stN = 1;
  if (stN == 3) {
    uint8_t diff = 0;
    for (uint8_t i = 0; i < 7; i++) if (stB[i] != v[i]) { diff = 1; stB[i] = v[i]; }
    if (diff) stPend = 1;
  }
}
static char stChar(uint8_t i) {           // "ST ss ss dddddddddd\r\n", i = 0..20
  if (i == 0) return 'S';
  if (i == 1) return 'T';
  if (i == 2 || i == 5 || i == 8) return ' ';
  if (i == 19) return '\r';
  if (i == 20) return '\n';
  uint8_t k = i < 5 ? 0 : i < 8 ? 1 : (uint8_t)(2 + ((i - 9) >> 1));
  uint8_t hi = i < 5 ? (i == 3) : i < 8 ? (i == 6) : !((i - 9) & 1);
  return HEXD[hi ? stB[k] >> 4 : stB[k] & 15];
}

static uint8_t oSt, oI, oS;
// one step per call, only at safe moments (SCL just fell, or bus idle):
// decode the oldest queued transaction, then print it (raw mode) and/or
// a pending LED line, one character at a time.
static void outChar(void) {
  if (oSt == 0) {
    if (txR != txW) {
      Txn *o = &txq[txR];
      if (!o->d) { o->d = 1; ledDecode(o->b, o->n); return; }
      if (o->d == 1) { o->d = 2; stDecode(o->b, o->n); return; }
      if (!rawOn) { txR = (uint8_t)((txR + 1) & (TXN_N - 1)); return; }
    }
    if (!(UCSR0A & _BV(UDRE0))) return;
    if (ledPend) { ledPend = 0; UDR0 = 'L'; oSt = 20; oI = 1; return; }
    if (stPend) { stPend = 0; UDR0 = 'S'; oSt = 21; oI = 1; return; }
    if (txR == txW) return;
    UDR0 = 'I'; oSt = 1; oI = 0; oS = 0; return;
  }
  if (!(UCSR0A & _BV(UDRE0))) return;
  if (oSt == 20) {                          // LED line
    UDR0 = ledChar(oI);
    if (++oI == 18) oSt = 0;
    return;
  }
  if (oSt == 21) {                          // ST line
    UDR0 = stChar(oI);
    if (++oI == 21) oSt = 0;
    return;
  }
  Txn *o = &txq[txR];
  char c;
  if (oSt == 1) {
    if (oI < o->n) {
      if (oS == 0) c = ' ';
      else if (oS == 1) c = HEXD[o->b[oI] >> 4];
      else if (oS == 2) c = HEXD[o->b[oI] & 15];
      else c = o->a[oI] ? 'n' : 'a';
      if (++oS == 4) { oS = 0; oI++; }
    } else { c = ' '; oSt = 2; }
  } else if (oSt == 2) { c = o->stop ? 'P' : '-'; oSt = 3; }
  else if (oSt == 3) { c = '\r'; oSt = 4; }
  else { c = '\n'; oSt = 0; txR = (uint8_t)((txR + 1) & (TXN_N - 1)); }
  UDR0 = c;
}

static void sniff(void) {
  TIMSK1 &= (uint8_t)~_BV(TOIE1);         // no Timer1 ISR while sniffing
  TIFR1 = _BV(TOV1);
  GPIOR0 &= (uint8_t)~2;
  // v3.5: a byte that arrived just before the flag was cleared would sit
  // unseen in rxb until the NEXT byte (lost "A R C" replies) - check it
  if (rxr != rxw) { TIMSK1 |= _BV(TOIE1); return; }
  uint8_t prev = PINC & 3, bitc = 0, cur = 0, ack = 0, active = 0, keep = 0;
  Txn *t = &txq[txW]; t->n = 0;
  for (;;) {
    uint8_t p = waitC(prev);
    if (p == 0xFF) {                         // housekeeping (not an edge)
      if (TIFR1 & _BV(TOV1)) { TIFR1 = _BV(TOV1); wdt_reset(); if (!active) { outChar(); outChar(); } }
      if (GPIOR0 & 2) { if (!oSt) break; outChar(); }
      continue;
    }
    if ((p ^ prev) & 1) {                    // SCL edge
      if (p & 1) {                           // rising: sample SDA
        if (active) {
          if (bitc < 8) cur = (uint8_t)((cur << 1) | (p >> 1));
          else ack = (uint8_t)(p >> 1);
          bitc++;
        }
      } else {                               // falling: the safe window
        if (bitc == 9) {
          if (t->n == 0) keep = sniffAll || ((cur & 0xF8) == 0x70);
          if (keep && t->n < TXN_LEN) { t->b[t->n] = cur; t->a[t->n] = ack; t->n++; }
          bitc = 0;
        }
        outChar();
      }
    } else if (p & 1) {                      // SDA edge while SCL high
      if (active && keep && t->n) {          // close the running transaction
        t->stop = (p & 2) ? 1 : 0; t->d = 0;
        uint8_t nx = (uint8_t)((txW + 1) & (TXN_N - 1));
        if (nx == txR) sDrop++; else { txW = nx; sTxn++; }
        t = &txq[txW];
      }
      t->n = 0;
      if (p & 2) active = 0;                 // STOP
      else { active = 1; bitc = 0; keep = 1; }   // (repeated) START
    }
    prev = p;
  }
  while (oSt) outChar();                     // finish the line in progress (state 0 = done)
  TIFR1 = _BV(TOV1);
  TIMSK1 |= _BV(TOIE1);
}

// ---- command parser ----------------------------------------------------
static char line[16]; static uint8_t ln;

static void status(void) {
  txs("S "); txu(armRow); sp(); txu(armCol); sp();
  txs(armRow ? (mode == M_FOLLOW ? "FOLLOW" : "PREDICT") : "-");
  txs(" lead "); txu(lead); txs(" tail "); txu(tail);
  txs(" fire "); txu(nFire); txs(" skip "); txu(nSkip); txs(" late "); txu(nLate);
  txs(" miss "); txu(nMiss); txs(" to "); txu(nTo); nl();
  if (armRow && mode == M_PREDICT) {
    txs("T learned "); txu(learned); txs(" t1 "); txu(t1min); tx('-'); txu(t1max);
    txs(" t2 "); txu(t2min); tx('-'); txu(t2max);
    txs(" on "); txu(onOff); txs(" off "); txu(offOff); nl();
    txs("D leadEff "); txi(leadMin); tx('/'); txi(leadMax);
    txs(" rowRiseAfterRelease "); txi(tailMin); tx('/'); txi(tailMax);
    txs(" colRise "); txi(crMin); tx('/'); txi(crMax); nl();
  }
}

static void handle(void) {
  line[ln] = 0;
  if (line[0] == '?') { status(); if (ledB3 != 0xFF) ledPend = 1; if (stB[0] != 0xFF) stPend = 1;   // v3.8: no placeholder lines before the first frame
    txs("I raw "); txu(rawOn); txs(" all "); txu(sniffAll);
    txs(" txn "); txu(sTxn); txs(" drop "); txu(sDrop); nl(); return; }
  if (line[0] == 'I' || line[0] == 'i') {        // I0 / I1 sniffer off/on, IA all addresses
    char c = line[1] | 0x20;
    if (c == '0') { rawOn = 0; sniffAll = 0; }
    else if (c == '1') { rawOn = 1; sniffAll = 0; }
    else if (c == 'a') { rawOn = 1; sniffAll = 1; }
    txs("A I"); tx(c); nl(); return;
  }
  if (line[0] == 'M' || line[0] == 'm') {
    char c = line[1] | 0x20;
    forceMode = c == 'f' ? M_FOLLOW : c == 'p' ? M_PREDICT : M_AUTO;
    txs("A M"); tx(c); nl(); return;
  }
  uint16_t n[3] = {0, 0, 0}; uint8_t k = 0, in = 0;
  for (uint8_t i = 0; i <= ln; i++) {
    char c = line[i];
    if (c >= '0' && c <= '9') { if (k < 3) n[k] = n[k] * 10 + (c - '0'); in = 1; }
    else if (in) { k++; in = 0; }
  }
  if ((line[0] == 'C' || line[0] == 'c') && k == 2) { capture((uint8_t)n[0], (uint8_t)n[1]); return; }
  if (line[0] == 'W' || line[0] == 'w') {
    if (k != 2 || n[0] > 150 || n[1] > 150) { txs("E W lead tail (ticks, <=150)"); nl(); return; }
    lead = (uint8_t)n[0]; tail = (uint8_t)n[1];
    if (armRow) { learned = 0; resetDiag(); }
    txs("A W "); txu(lead); sp(); txu(tail); nl(); return;
  }
  if (k == 2) {
    if (n[0] == 0) { release(); txs("A 0 0"); nl(); }
    else arm((uint8_t)n[0], (uint8_t)n[1]);
    return;
  }
  txs("E bad command: "); txs(line); nl();
}

static void pollUart(void) {
  while (rxr != rxw) {
    char c = (char)rxb[rxr]; rxr = (uint8_t)((rxr + 1) & 31);
    if (c == '\n' || c == '\r') { if (ln) handle(); ln = 0; }
    else if (ln < sizeof(line) - 1) line[ln++] = c;
  }
}

int main(void) {
  MCUSR = 0; wdt_disable();
  DDRD &= (uint8_t)~ROW_MASK; PORTD &= (uint8_t)~ROW_MASK;
  DDRB &= (uint8_t)~COL_MASK; PORTB &= (uint8_t)~COL_MASK;   // must stay 0
  // UART 1 Mbaud (U2X, UBRR 1), RX interrupt
  UCSR0A = _BV(U2X0); UBRR0 = 1;         // 1,000,000 baud (exact)
  UCSR0C = _BV(UCSZ01) | _BV(UCSZ00);
  UCSR0B = _BV(RXEN0) | _BV(TXEN0) | _BV(RXCIE0);
  // Timer0/2 untouched (off, no ISR). Timer1 free-running 16 MHz, OVF ISR.
  TCCR1A = 0; TCCR1B = 0; TCNT1 = 0; TIFR1 = 0xFF;
  TIMSK1 = _BV(TOIE1);
  TCCR1B = _BV(CS10);
  ADCSRA = 0;
  sei();
  txs("BOOT oven-key v3.8"); nl();
  wdt_enable(WDTO_1S);

  for (;;) {
    wdt_reset();
    pollUart();
    if (!armRow) { if (sniffOn) sniff(); continue; }
    if ((uint16_t)(ovfNow() - armSince) > HOLD_OVF) { release(); txs("A 0 0 TIMEOUT"); nl(); continue; }
    if (mode == M_FOLLOW) { followOnce(); continue; }
    if (!learned) {
      if (learnPhase == 0) learnReset();
      learnOnce(learnPhase);
      if (++learnPhase < LEARN_N + 4) continue;     // a few extra tries for skips
      learnPhase = 0;
      if (t1min == 0xFFFF || t2min == 0xFFFF || t1max - t1min > 16) {
        txs("E learn failed t1 "); txu(t1min); tx('-'); txu(t1max);
        txs(" t2 "); txu(t2min); tx('-'); txu(t2max); txs(" miss "); txu(nMiss); nl();
        release(); continue;
      }
      // pull LEAD before the earliest fall, release TAIL before the earliest rise
      onOff = (uint16_t)(t1min - lead);
      offOff = (uint16_t)(t2min - tail);
      learned = 1;
      txs("L t1 "); txu(t1min); tx('-'); txu(t1max); txs(" t2 "); txu(t2min); tx('-'); txu(t2max);
      txs(" on "); txu(onOff); txs(" off "); txu(offOff); nl();
      resetDiag();
      continue;
    }
    pressOnce();
  }
}
