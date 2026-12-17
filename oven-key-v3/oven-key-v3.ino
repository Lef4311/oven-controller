/*
 * oven-key-v3.2 - keypad key-press simulation, Arduino Uno (ATmega328P @ 16 MHz)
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
 *  PREDICT mode (rows 1, 2, 4, 5 by default)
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
 *  FOLLOW mode (row 3 = D4 by default): pure mirror. The column is pulled
 *    within <=6 cycles of the row falling and released within <=6 cycles
 *    of it rising (interrupts off while held).
 *
 * Wiring: D2-D6 rows (inputs, never driven); D8-D11 columns, open-drain
 * (PORT=0, DDR=1 = LOW, DDR=0 = hi-Z). GND common. D0/D1 USB only.
 *
 * Serial 115200 8N1, one command per line:
 *   "R C"       arm key row R (1-5 = D2-D6), column C (1-4 = D8-D11).
 *               Same key again = refresh hold timer. Auto-release after
 *               3 s without refresh.
 *   "0 0"       release
 *   "?"         status + timing diagnostics
 *   "W L T"     set LEAD and TAIL in ticks (1 tick = 62.5 ns); re-learns
 *   "C R C"     diagnostic: hold R/C as a mirror ~2.5 s, record row edges
 *               ("C 0 0" = passive: drive nothing, record a real press)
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
  armB(tOn + 60000);                                // 3.75 ms cap
  if (!waitHighB(rm, offV)) DDRB = offV;            // release on detection
  sei();
  nFire++;
}


// ---- capture: hold key as a mirror and record every row edge ----------
// "C R C": column C follows row R (pulled while R is LOW) for ~2.5 s or
// CAP_N edges, every row edge timestamped (ticks). Then printed as
//   <dt_ticks> <D2..D6> <D8..D11>  followed by "CE <n>"
#define CAP_N 220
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
  if (line[0] == '?') { status(); return; }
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
  // UART 115200 (U2X, UBRR 16), RX interrupt
  UCSR0A = _BV(U2X0); UBRR0 = 16;
  UCSR0C = _BV(UCSZ01) | _BV(UCSZ00);
  UCSR0B = _BV(RXEN0) | _BV(TXEN0) | _BV(RXCIE0);
  // Timer0/2 untouched (off, no ISR). Timer1 free-running 16 MHz, OVF ISR.
  TCCR1A = 0; TCCR1B = 0; TCNT1 = 0; TIFR1 = 0xFF;
  TIMSK1 = _BV(TOIE1);
  TCCR1B = _BV(CS10);
  ADCSRA = 0;
  sei();
  txs("BOOT oven-key v3.2"); nl();
  wdt_enable(WDTO_1S);

  for (;;) {
    wdt_reset();
    pollUart();
    if (!armRow) continue;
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
