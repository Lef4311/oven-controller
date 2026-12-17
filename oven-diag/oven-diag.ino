// register-level ADC probe, prints once per second
void setup() {
  Serial.begin(115200);
  while (!Serial);
  ADCSRB = 0;
  ADMUX = 0x40;
  ADCSRA = (uint8_t)((1 << ADEN) | (1 << ADPS2) | (1 << ADPS1) | (1 << ADPS0));
  ADCSRA |= (uint8_t)(1 << ADSC);
  while (ADCSRA & (1 << ADSC)) { }
}

void dumpCh(uint8_t ch) {
  ADMUX = (uint8_t)(0x40 | ch);
  ADCSRA |= (uint8_t)(1 << ADSC);
  while (ADCSRA & (1 << ADSC)) { }
  uint8_t cl = ADCL;   // read low byte first (datasheet order)
  uint8_t chb = ADCH;
  Serial.print(ch, DEC);   Serial.print(' ');
  Serial.print((int)ADCSRB, HEX); Serial.print(' ');
  Serial.print((int)ADCSRA, HEX); Serial.print(' ');
  Serial.print((int)ADMUX,  HEX); Serial.print(' ');
  Serial.print("hi="); Serial.print((int)chb, DEC); Serial.print(' ');
  Serial.print("lo="); Serial.print((int)cl, DEC);  Serial.print(' ');
  Serial.print("rj="); Serial.print((uint16_t)chb | ((uint16_t)cl << 8), DEC); Serial.print(' ');
  uint16_t lj = (uint16_t)((chb << 2) | ((uint8_t)cl >> 6));
  Serial.print("lj="); Serial.println(lj, DEC);
}

void loop() {
  dumpCh(0);
  dumpCh(1);
  delay(1000);
}
