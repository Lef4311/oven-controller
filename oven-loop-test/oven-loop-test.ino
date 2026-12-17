// Loop-speed probe: identical sampling as oven-controller, but prints
// at most once per 1 ms and includes a free-running loop counter so the
// true loop rate is visible regardless of USB delivery rate.
//
// line: <loops_so_far> <t_us> <D2>..<D11> <A0> <A1>

void setup() {
  Serial.begin(115200);

  DDRB = (uint8_t)(DDRB & ~(1 << 0));  PORTB |= (uint8_t)(1 << 0);
  DDRD = (uint8_t)(DDRD & ~0x0F);      PORTD |= (uint8_t)0x0F;
  DDRC = (uint8_t)(DDRC & ~0x0F);      PORTC |= (uint8_t)0x0F;

  TCCR1A = 0;
  TCCR1B = 0;
  TCNT1 = 0;
  TCCR1B = (uint8_t)(1 << CS11);

  ADCSRB = 0;
  ADMUX = 0x40;
  ADCSRA = (uint8_t)((1 << ADEN) | (1 << ADPS2) | (1 << ADPS1) | (1 << ADPS0));
  ADCSRA |= (uint8_t)(1 << ADSC);
  while (ADCSRA & (1 << ADSC)) { }

  if (!Serial) return;
}

static uint32_t tbase = 0;
static uint16_t tlast = 0;

static uint32_t microNow() {
  uint16_t t = TCNT1;
  if (t < tlast) tbase += 0x10000;
  tlast = t;
  return (uint32_t)t + tbase;
}

static uint16_t adcRead(uint8_t ch) {
  ADMUX = (uint8_t)(0x40 | (ch & 0x07));
  ADCSRA |= (uint8_t)(1 << ADSC);
  while (ADCSRA & (1 << ADSC)) { }
  uint8_t lo = ADCL;
  uint8_t hi = ADCH;
  return (uint16_t)((hi << 8) | lo);
}

static uint32_t lastPrint = 0;
static uint32_t loops = 0;
static uint32_t rxc = 0;

void loop() {
  if (UCSR0A & (1 << RXC0)) { volatile uint8_t x = UDR0; rxc++; }

  uint32_t t = microNow();
  uint32_t t_sample_start = t;

  uint8_t dLo  = (uint8_t)(PIND & 0x0F);
  uint8_t dMid = (uint8_t)(PINB & 0x01);
  uint8_t dHi  = (uint8_t)(PINC & 0x0F);

  uint16_t a0 = adcRead(0);
  uint16_t a1 = adcRead(1);

  loops++;
  uint32_t t_after_sample = microNow();

  if (t_after_sample - lastPrint >= 1000) {
    lastPrint = t_after_sample;
    uint32_t t_cli = microNow();
    cli();
    Serial.print(loops, DEC); Serial.write(' ');
    Serial.print(t, DEC); Serial.write(' ');
    Serial.print((unsigned)(t_after_sample - t_sample_start), DEC); Serial.write(' ');
    uint8_t L = (uint8_t)(loops & 0x1F);            // 0..31 payload length
    for (uint8_t k = 0; k < L; k++) Serial.write('a');
    sei();
    Serial.println((unsigned)(microNow() - t_cli), DEC);
  }
}
