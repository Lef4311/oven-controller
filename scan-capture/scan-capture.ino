/*
 * scan-capture - passive keypad scan timing capture, Arduino Uno
 *
 * Drives NOTHING: rows D2-D6 (PD2-PD6) and columns D8-D11 (PB0-PB3)
 * are high-impedance inputs without pull-ups.
 *
 * Interrupts off. Waits for the start of a scan burst (D4 rising), then
 * records every row edge with a Timer1 timestamp (16 MHz, 62.5 ns/tick)
 * using a 5-cycle poll loop on PIND only (resolution ~0.3 us), plus a
 * PINB (columns) snapshot taken right after each edge.
 * NEV edges per batch, then printed:
 *   B <batch> <n>
 *   <t_ticks_since_burst_start> <rows D2..D6> <cols D8..D11>
 *   E
 */
#include <avr/io.h>
#include <avr/interrupt.h>

#define ROW_MASK 0x7C
#define COL_MASK 0x0F
#define NEV 120

static uint16_t evT[NEV];
static uint8_t evR[NEV], evC[NEV];
static uint16_t batch = 0;

void setup() {
  DDRD &= ~ROW_MASK; PORTD &= ~ROW_MASK;
  DDRB &= ~COL_MASK; PORTB &= ~COL_MASK;
  Serial.begin(115200);
  TIMSK0 = 0;
  TCCR1A = 0; TCCR1B = 0; TIMSK1 = 0;
  TCCR1B = _BV(CS10);             // 16 MHz
  Serial.println(F("BOOT scan-capture2"));
}

static void bits(uint8_t v, uint8_t from, uint8_t n) {
  for (uint8_t i = 0; i < n; i++) Serial.write((v >> (from + i)) & 1 ? '1' : '0');
}

void loop() {
  uint8_t n = 0;
  Serial.flush();
  cli();
  // sync: D4 (PD4) low for a while, then rising = burst start
  while (PIND & _BV(4)) ;
  while (!(PIND & _BV(4))) ;
  TCNT1 = 0;
  uint8_t pr = PIND & ROW_MASK;
  while (n < NEV) {
    uint8_t r;
    while ((r = (PIND & ROW_MASK)) == pr) ;
    uint16_t t = TCNT1;
    evC[n] = PINB & COL_MASK;
    evT[n] = t; evR[n] = r; n++;
    pr = r;
    if (t > 8000) break;          // past the burst
  }
  sei();
  Serial.print(F("B ")); Serial.print(batch++); Serial.print(' '); Serial.println(n);
  for (uint8_t i = 0; i < n; i++) {
    Serial.print(evT[i]);
    Serial.write(' '); bits(evR[i], 2, 5);
    Serial.write(' '); bits(evC[i], 0, 4);
    Serial.println();
  }
  Serial.println('E');
}
