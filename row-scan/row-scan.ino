/*
 * row-scan — row-scan verifier, Arduino Uno (ATmega328P @ 16 MHz, USB-CDC)
 *
 * The oven's own MCU drives the keypad rows on D2-D6: every ~25 ms
 * each row is pulsed for ~16 us (scope-measured). D2/D3/D5/D6 are
 * idle-high and pulsed LOW; D4 is idle-LOW and pulsed HIGH
 * (inverted). This sketch passively confirms that the Uno really
 * sees each of the 5 lines pulse in that pattern.
 *
 *   D2-D6  keypad ROWS — actively driven by the oven, observed as
 *            inputs with internal pull-ups (the oven's drive
 *            overpowers them; an idle-high row reads 1)
 *
 * Mechanism (same scheme as oven-controller.ino):
 *   - Timer1 free-running, /8 prescaler = 2 MHz (1 tick = 0.5 us),
 *     16-bit wrap accumulated into 32 bits -> us timestamps
 *   - PCINT2 (Port D) masked to exactly D2-D6 (PCMSK2 = 0x7C);
 *     D0/D1 (RX/TX) unmasked so the 115200 TX toggling never
 *     enters the ISR
 *   - the ISR (a few dozen cycles, no serial) books BOTH
 *     polarities per pin: every transition closes the previous
 *     level's episode (duration = now - previous transition) and
 *     starts the new one:
 *       low  episodes (fall->rise):  epL, lastL, minL, maxL
 *       high episodes (rise->fall):  epU, lastU, minU, maxU
 *     (The first closed episode per level is the partial one cut
 *     by the boot and is skipped for min/max. A pulse that falls
 *     and rises again before the ISR runs nets to no change and
 *     is not counted — the same property as the production
 *     snapshot ring.)
 *   - BLACK BOX (why this survives the oven's brownouts): the
 *     oven's load sags the shared 5 V and the 328P
 *     brownout-resets ~every 25-29 ms — phase-locked to the scan
 *     frame itself, so a 1 s summary never survives a session.
 *     The per-pin episode counts and last durations are therefore
 *     committed to the EEPROM (512 B, survives every reset).
 *     At each boot the record is READ (46 EEPROM reads) and
 *     printed before the board can die again:
 *       BB <t> P:<pat> H:<k> B:<boots> D2:<epL>/<lastL>/<epU>/<lastU> ...
 *     <t>      us since boot
 *     P        row pattern at print time (diagnostic: 27 = D4 only
 *              low, i.e. the idle state; any other value = a pulse
 *              is in flight on the wire at that instant)
 *     H        PCINT2 ISR entries since boot (diagnostic: > 0 = an
 *              edge reached the pins inside the boot's alive window)
 *     B        boot count since the EEPROM was last erased
 *              (wraps at 65535)
 *     <epL>    completed LOW episodes accumulated across ALL
 *              resets (the 16 us pulldowns for D2/D3/D5/D6)
 *     <lastL>  duration of the last low episode, us (~16 expected
 *              for the 4 normal pins, ~25000 when idle)
 *     <epU>    completed HIGH episodes accumulated (the 16 us
 *              pulses of the inverted D4)
 *     <lastU>  duration of the last high episode, us (~16 for
 *              D4, ~25000 for the 4 normal pins)
 *     The boot count is incremented at boot; the episode deltas
 *     are committed every 10 ms (eeprom_update_byte, so only
 *     changed bytes pay the ~3.3 ms write cycle and the whole
 *     write fits the ~28 ms brownout cycle). If a boot dies
 *     before its first tick, its episodes are counted by the
 *     following boot (no double count, one frame of lag).
 *   - one normal summary per 1000 ms (meaningful only when the
 *     board survives a full second, i.e. once the power is
 *     decoupled; during a brownout storm it never reaches the
 *     wire and the BB line is the data source):
 *       SUM <t> P:<pat> H:<k> <D2> ... <D6> ML:<n>/<pat>
 *     P        current 5-bit row pattern (bit0 = D2 ... bit4 =
 *              D6, 1 = high/idle, 0 = pulled low)
 *     H        PCINT2 ISR entries since the previous summary
 *              (measured edge rate; 0 = the rows are static)
 *     <Di>     <epL>/<lastL>/<minL>/<maxL>/<epU>/<lastU>/<minU>/
 *              <maxU> since boot (us durations)
 *     ML       falling edges seen with another row still low
 *              (n/<pattern>); informative, not an error — the
 *              oven may pulse rows simultaneously.
 *   - an "RS2" boot marker on the first loop iteration (a
 *     setup()-time print is clipped by the 16U2 CDC; the
 *     "2" marks this build for read-back verification).
 *
 * Confirmation: the BB line's per-pin episode counts climb boot
 * after boot and the last durations read ~16 us for the pulsed
 * level of every pin — epL for D2/D3/D5/D6, epU for the inverted
 * D4 — while the idle levels read ~25000 us. The first 46 EEPROM
 * bytes are the black box; the production log ring that shares
 * the same region loses a few events while this sketch runs (it
 * self-heals when the production sketch is reflashed).
 */

#include <avr/interrupt.h>
#include <avr/wdt.h>
#include <avr/eeprom.h>
#include <util/atomic.h>

// per-pin episode bookkeeping, index 0..4 = D2..D6. Defined in the
// preamble (before the first function) on purpose: arduino-cli's
// merged source injects forward declarations of all static
// functions at the top of the file, and pmCopy() returns one of
// these by value — the type must be complete before that block.
struct PinMon {
  uint32_t epL, epU;      // completed episodes since boot
  uint32_t lastL, lastU;  // duration of the last episode, us
  uint32_t minL, maxL;    // 0 = no full episode yet
  uint32_t minU, maxU;
  uint32_t startL, startH;// timestamp when the current level began
};

// this avr-libc's iom328p.h places EICRA at the correct 328P SFR
// (MEM 0x69) but lacks EICRB (MEM 0x6A) entirely; the older header
// mapped it over WDTCSR (I/O 0x20), so it must not be written to
// the header's slot. INT0/1/2 (D2, D3, A2) are redundant here
// (covered by the Port D PCINT2) and never fire (EIMSK is never
// set); edge-trigger them anyway so a held level cannot storm the
// empty handlers:
#define EICRB _SFR_MEM8(0x6A)    // 328P: MEM 0x6A (INT2 config)
#define ISC20 0
#define ISC21 1

static uint32_t tbase = 0;       // accumulated 16-bit wraps (raw ticks)
static uint16_t tlast = 0;       // last raw TCNT1 seen

// raw 2 MHz ticks -> us (1 tick = 0.5 us). ATOMIC: the ISR calls this
// too — without the lock, an ISR landing between the TCNT1 read and
// the tlast store leaves the caller seeing t < tlast and makes it
// double-count a wrap (32768-tick = 16.4 ms timestamp jump).
static uint32_t nowUs(void) {
  ATOMIC_BLOCK(ATOMIC_RESTORESTATE) {
    uint16_t t = TCNT1;
    if (t < tlast) tbase += 0x10000;
    tlast = t;
    return (tbase + (uint32_t)t) >> 1;
  }
}

// popcount for the 5-bit row pattern 0..31
static const uint8_t nlow_tab[32] = {
  0,1,1,2,1,2,2,3,1,2,2,3,2,3,3,4,
  1,2,2,3,2,3,3,4,2,3,3,4,3,4,4,5};

// copy one PinMon (struct defined in the preamble): a plain
// `dst = pm[i]` fails to compile (C++ can't
// bind const T& to a volatile T), so copy field by field — each
// 32-bit field as a 16-bit word pair, which under ATOMIC_BLOCK (cli)
// cannot be torn by the ISR.
static inline PinMon pmCopy(const volatile PinMon *p) {
  PinMon s;
  s.epL    = p->epL;
  s.lastL  = p->lastL;
  s.epU    = p->epU;
  s.lastU  = p->lastU;
  s.minL   = p->minL;
  s.maxL   = p->maxL;
  s.minU   = p->minU;
  s.maxU   = p->maxU;
  s.startL = p->startL;
  s.startH = p->startH;
  return s;
}
static volatile PinMon pm[5];          // volatile: written by the ISR,
                                       // read by the loop only as a
                                       // snapshot under ATOMIC_BLOCK
                                       // (32-bit fields tear on the AVR
                                       // otherwise)
static PinMon pm0[5];                  // snapshot at the last commit
                                       // (delta base; loop-only)
static volatile uint32_t isrHits = 0;  // PCINT2 entries since last summary
static volatile uint8_t lastPin = 0;   // previous PIND & 0x7C (ISR-written)
static volatile uint32_t mlCount = 0;  // falling edges with another row still low
static volatile uint8_t  mlPat = 0;    // last offending row pattern (0..31)

// RESET pin (PB6) low-episode monitor, main-loop sampling. If the
// shared ground sags under the oven's scan bursts, the RESET pin
// (10 k pull-up, 100 nF to the 16U2 DTR) can dip low enough to
// reset the chip — an external reset that no BOD disable helps
// against. The loop runs every few us, so a ~16 us transient is
// catchable; a missed pulse is a false negative, never a false
// positive (every sampled low is a real pin level).
static uint32_t rlowN = 0;   // closed low episodes since boot
static uint32_t rlast = 0;   // duration of the last low, us
static uint32_t rmin = 0, rmax = 0;
static uint32_t rstart = 0;  // 0 = pin currently high
static uint32_t rlow0 = 0;   // rlowN at last commit (delta base)

// ---- black box: the EEPROM survives the brownout resets ----
// 46 bytes: a boot counter plus the accumulated per-pin episode
// counts and last durations (u16; the counts wrap at 65535), plus
// the RESET-pin low count/last duration. Offsets 42-43 overlap the
// production log ring, so the FIRST read after a layout change is
// junk; it self-corrects at the first commit.
struct BB {
  uint16_t boots;
  struct { uint16_t epL, lastL, epU, lastU; } pin[5];
  uint16_t rlow;    // RESET pin (PB6) low episodes, accumulated
  uint16_t rlast;   // duration of the last one, us (capped)
} __attribute__((packed));
static BB bb;              // cached value = what is in the EEPROM
static BB bb_pending;      // value about to be written

static uint16_t cl16(uint32_t v) { return (uint16_t)(v > 65535 ? 65535 : v); }

extern "C" {
// real 328P __vector_6 = PCINT2 (Port D = D2-D6 rows), defined the
// way the core does it for USART/Timer0; the other weak defaults
// (INT0/1/2 = __vector_1/2/3) jump to __bad_interrupt (an infinite
// loop), so they get empty handlers. "used" is required: the sketch
// is compiled with -flto, whose garbage collection would drop these
// unreferenced ISRs.
__attribute__((section(".text.6"), signal, used, externally_visible))
void __vector_6(void) {
  wdt_reset();
  isrHits++;
  uint32_t t = nowUs();
  uint8_t cur = (uint8_t)(PIND & 0x7C);
  uint8_t diff = (uint8_t)(lastPin ^ cur);
  if (diff) {
    for (int i = 0; i < 5; i++) {
      uint8_t b = (uint8_t)(1 << (2 + i));
      if (!(diff & b)) continue;       // only the bits that changed
      if (cur & b) {                   // rising: close the low
                                       // episode, start a high one
        if (pm[i].epL > 0) {           // skip min/max for the partial
          uint32_t d = t - pm[i].startL;   // episode cut by the boot
          if (pm[i].minL == 0 || d < pm[i].minL) pm[i].minL = d;
          if (d > pm[i].maxL) pm[i].maxL = d;
        }
        pm[i].epL++;
        pm[i].lastL = t - pm[i].startL;
        pm[i].startH = t;
      } else {                         // falling: close the high
                                       // episode, start a low one
        if (pm[i].epU > 0) {
          uint32_t d = t - pm[i].startH;
          if (pm[i].minU == 0 || d < pm[i].minU) pm[i].minU = d;
          if (d > pm[i].maxU) pm[i].maxU = d;
        }
        pm[i].epU++;
        pm[i].lastU = t - pm[i].startH;
        pm[i].startL = t;
        if (nlow_tab[cur >> 2] >= 2) {
          mlCount++;
          mlPat = (uint8_t)(cur >> 2);
        }
      }
    }
    lastPin = cur;
  }
}
__attribute__((section(".text.1"), signal, used, externally_visible))
void __vector_1(void) { }   // INT0 (PD2 = D2, redundant: also PCINT2)
__attribute__((section(".text.2"), signal, used, externally_visible))
void __vector_2(void) { }   // INT1 (PD3 = D3, redundant: also PCINT2)
__attribute__((section(".text.3"), signal, used, externally_visible))
void __vector_3(void) { }   // INT2 (PC2 = A2, not monitored)
}

void setup() {
  Serial.begin(115200);

  // fuse probe: the 16U2 bootloader's fuse READ returns 0x00 (so a
  // fuse-write "verify" can't be trusted) — read FUSEH straight from
  // the chip via SPM instead. BODLEVEL = bits [3:1]: 011=4.3V,
  // 010=2.7V, 001=1.8V, 000=off.
  // raw bit numbers on purpose: this avr-libc's iom328p.h carries the
  // old m32-era SPMCSR layout (SPMEN=0, no FUSE); on the real 328P
  // SPMCSR.SPMEN = bit 2, SPMCSR.FUSE = bit 5.
  {
    // fingerprint the chip's SPM CSR layout:
    //  (r1) old 328: SPMEN=bit0 — sticky?
    //  (b)  old 328: Z=0x0000, SPMEN+SIGRD(0x21) -> FUSEH
    //  (c)  signature bytes Z=3/4/5: 328P=1E 95 14, 328=1E 95 05
    //  (a)  328P: SPMEN(2)+FUSE(5) one write -> FUSEH, done last
    // This 328P's SPM fuse read returns 0x00 (in-chip AND via the
    // 16U2 — all three fuse bytes read 0), so the BOD fuse can't be
    // verified cheaply. Disable the BOD in software instead — the
    // exact BODSE/BODS trick the 16U2 bootloader itself uses to
    // survive programming. BODS only clears on a true power-on
    // reset, not on a brownout reset, so one disable per boot covers
    // the whole run. 328P MCUCR: BODS=6 (0x40), BODSE=5 (0x20) — the
    // BODS bit may auto-clear within 3 cycles, so capture the
    // readback immediately into a variable (0x40 = latched, 0x00 =
    // not; the behavioral test — storm or no storm — is decisive).
    MCUCR = (uint8_t)(1 << 5);    // BODSE (standalone write: BODS
                                  // latches only if BODSE is set on
                                  // the very previous write)
    MCUCR = (uint8_t)(1 << 6);    // BODS
    uint8_t bod = MCUCR;          // immediate readback (~3 cycles)
    Serial.print("MCUCR:0x"); Serial.println(bod, HEX);
  }

  // rows: inputs with internal pull-ups (production config — the
  // oven's drive overpowers them; an idle-high row reads 1, the
  // idle-low D4 reads 0)
  DDRD = (uint8_t)(DDRD & ~0x7C);  PORTD |= (uint8_t)0x7C;   // D2-D6

  // RESET pin (PB6) as a monitored input: the core left it as a
  // plain input; add the internal pull-up on top of the external
  // 10 k so the idle state is solidly high
  DDRB = (uint8_t)(DDRB & ~0x40);
  PORTB |= (uint8_t)0x40;

  // free-running timestamp counter: no /16 prescaler on Timer1,
  // so take /8 (16 MHz / 8 = 2 MHz, 1 tick = 0.5 us) and halve it
  // in nowUs(). (The core's init() put Timer1 in phase-correct PWM;
  // free it for the counter.)
  TCCR1A = 0;
  TCCR1B = 0;
  TCNT1 = 0;
  TCCR1B = (uint8_t)0x02;

  // ADC unused
  ADCSRA = 0;

  // external interrupts edge-triggered (see the EICRB note above)
  EICRA = (uint8_t)((1 << ISC01) | (1 << ISC11));
  EICRB = (uint8_t)(1 << ISC21);

  // only the Port D pin-change interrupt, masked to exactly D2-D6
  PCMSK2 = (uint8_t)0x7C;
  PCICR  = (uint8_t)0x04;
  lastPin = (uint8_t)(PIND & 0x7C);   // no spurious event at boot
  sei();

  // the episode starts go to the boot moment (the first closed
  // episode per level is partial and is skipped for min/max)
  {
    uint32_t t0 = nowUs();
    for (int i = 0; i < 5; i++) {
      pm[i].startL = t0;
      pm[i].startH = t0;
      pm0[i].epL = pm0[i].epU = 0;
    }
  }

  // watchdog ~4 s: the loop kicks it every iteration, so it only
  // fires on a genuine multi-second stall; 4 s (rather than the
  // production 1 s) survives a brownout stall without self-reset
  // (the 16U2 gotcha in the oven-controller notes). One write with
  // WDCE set — a two-line sequence leaves the WDT armed at 15 ms.
  wdt_enable(WDTO_4S);

  if (!Serial) return;  // no-op on the Uno (HardwareSerial::operator
                        // bool is always true); kept for
                        // Leonardo/USB compatibility
}

static uint32_t lastSum = 0;
static uint32_t lastBb = 0;
static bool booted = false;

static void emitPin(uint8_t d, uint32_t epL, uint32_t lastL,
                    uint32_t minL, uint32_t maxL,
                    uint32_t epU, uint32_t lastU,
                    uint32_t minU, uint32_t maxU) {
  Serial.print(d);
  Serial.write(':');
  Serial.print(epL);
  Serial.write('/');
  Serial.print(lastL);
  Serial.write('/');
  Serial.print(minL);
  Serial.write('/');
  Serial.print(maxL);
  Serial.write('/');
  Serial.print(epU);
  Serial.write('/');
  Serial.print(lastU);
  Serial.write('/');
  Serial.print(minU);
  Serial.write('/');
  Serial.print(maxU);
}

void loop() {
  wdt_reset();
  uint32_t now = nowUs();
  // RESET pin low-episode sampler (see the rlowN comment above)
  if (PINB & 0x40) {
    if (rstart) {
      uint32_t d = now - rstart;
      rstart = 0;
      if (rmin == 0 || d < rmin) rmin = d;
      if (d > rmax) rmax = d;
      rlast = d;
      rlowN++;
    }
  } else if (!rstart) {
    rstart = now;
  }
  if (!booted) {
    Serial.println("RS2");  // boot marker, build 2 (atomic snapshot +
                            // update-byte EEPROM); the 16U2 CDC
                            // clips a setup()-time print
    booted = true;
    // black box: read the record the previous boot committed
    // (46 EEPROM reads — kept short so the print below reaches the
    // wire inside the ~28 ms brownout cycle), then print it. The
    // boot count is incremented HERE (once per boot); the 10 ms
    // commits carry only the episode deltas.
    for (int i = 0; i < (int)sizeof(bb); i++)
      ((uint8_t *)&bb)[i] = eeprom_read_byte((uint8_t *)i);
    bb.boots = (uint16_t)(bb.boots + 1);
    uint32_t hits;
    ATOMIC_BLOCK(ATOMIC_RESTORESTATE) {
      hits = isrHits;
      isrHits = 0;
    }
    Serial.print("BB ");
    Serial.print(nowUs());
    Serial.write(' ');
    Serial.print("P:");
    Serial.print((int)(lastPin >> 2));
    Serial.write(' ');
    Serial.print("H:");
    Serial.print(hits);
    Serial.write(' ');
    Serial.print("B:");
    Serial.print((unsigned)bb.boots);
    for (int i = 0; i < 5; i++) {
      Serial.write(' ');
      Serial.print(2 + i);
      Serial.write(':');
      Serial.print((unsigned)bb.pin[i].epL);
      Serial.write('/');
      Serial.print((unsigned)bb.pin[i].lastL);
      Serial.write('/');
      Serial.print((unsigned)bb.pin[i].epU);
      Serial.write('/');
      Serial.print((unsigned)bb.pin[i].lastU);
    }
    Serial.write(' ');
    Serial.print("R:");
    Serial.print((unsigned)bb.rlow);
    Serial.write('/');
    Serial.print((unsigned)bb.rlast);
    Serial.println();
  }
  // black box commit: every 10 ms, delta-based — the committed
  // totals are the last-committed values plus the episodes seen
  // since then (the RAM counters start at 0 on every reset).
  // Build 2: the 32-bit pm fields are snapshotted under an atomic
  // block (torn reads on the AVR corrupt the deltas), and
  // eeprom_update_byte() skips the ~3.3 ms write cycle for each
  // unchanged byte — in the storm only a few bytes change per boot,
  // so the whole write fits the ~28 ms alive window (a full
  // eeprom_write_byte pass over all 46 bytes took ~150 ms and got
  // torn by the reset; the per-byte compare also self-heals those
  // torn bytes). Interrupts stay ON during the write, so the ISRs
  // keep booking episodes and feeding nowUs() (the Timer1 wrap
  // period is 32.8 ms at 2 MHz).
  if (now - lastBb >= 10000) {
    lastBb = now;
    PinMon snap[5];
    ATOMIC_BLOCK(ATOMIC_RESTORESTATE) {
      for (int i = 0; i < 5; i++) snap[i] = pmCopy(&pm[i]);
    }
    bb_pending = bb;
    for (int i = 0; i < 5; i++) {
      bb_pending.pin[i].epL   = (uint16_t)(bb.pin[i].epL +
          (snap[i].epL - pm0[i].epL));
      bb_pending.pin[i].lastL = cl16(snap[i].lastL);
      bb_pending.pin[i].epU   = (uint16_t)(bb.pin[i].epU +
          (snap[i].epU - pm0[i].epU));
      bb_pending.pin[i].lastU = cl16(snap[i].lastU);
      pm0[i].epL = snap[i].epL;
      pm0[i].epU = snap[i].epU;
    }
    bb_pending.rlow = (uint16_t)(bb.rlow + (rlowN - rlow0));
    bb_pending.rlast = cl16(rlast);
    rlow0 = rlowN;
    if (memcmp(&bb_pending, &bb, sizeof(bb)) != 0) {
      for (int i = 0; i < (int)sizeof(bb); i++)
        eeprom_update_byte((uint8_t *)i, ((const uint8_t *)&bb_pending)[i]);
      bb = bb_pending;
      nowUs();   // refresh the wrap state after the write blocked the
                 // loop; without row edges no ISR would have done it
    }
  }
  // the 1 s summary (only reaches the wire when the board survives
  // a full second — i.e. once the power is decoupled)
  if (now - lastSum < 1000000) return;
  lastSum = now;
  uint32_t hits;
  PinMon snap[5];
  ATOMIC_BLOCK(ATOMIC_RESTORESTATE) {
    hits = isrHits;               // read+zero as one piece: an ISR
                                  // increment landing in the middle
                                  // of the 32-bit zero store would be
                                  // lost
    isrHits = 0;
    for (int i = 0; i < 5; i++) snap[i] = pmCopy(&pm[i]);
  }
  Serial.print("SUM ");
  Serial.print(now);
  Serial.write(' ');
  Serial.print("P:");
  Serial.print((int)(lastPin >> 2));
  Serial.write(' ');
  Serial.print("H:");
  Serial.print(hits);
  for (int i = 0; i < 5; i++) {
    Serial.write(' ');
    emitPin(2 + i, snap[i].epL, snap[i].lastL, snap[i].minL, snap[i].maxL,
             snap[i].epU, snap[i].lastU, snap[i].minU, snap[i].maxU);
  }
  Serial.write(' ');
  Serial.print("ML:");
  Serial.print((unsigned)mlCount);
  Serial.write('/');
  Serial.print((int)mlPat);
  Serial.write(' ');
  Serial.print("R:");             // RESET pin (PB6) low episodes
  Serial.print((unsigned)rlowN);  // since boot / last / min / max us
  Serial.write('/');
  Serial.print(rlast);
  Serial.write('/');
  Serial.print(rmin);
  Serial.write('/');
  Serial.println(rmax);
}
