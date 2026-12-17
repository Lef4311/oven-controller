/*
 * i2c-passive — passive I2C monitor for A0 (SCL) and A1 (SDA), Arduino Uno.
 *
 * Modeled on the proven ~/test.ino passive pattern:
 *   - pure main-loop POLLING (no PCINT ISRs — an SCL/SDA edge storm starves
 *     the loop and kills the serial output, which is what the ISR build did)
 *   - high-impedance inputs, internal pull-ups OFF (the oven board provides
 *     its own pull-ups; matches the reference)
 *   - print-on-change over USB serial at 115200
 *
 * Reads the (SCL,SDA) 2-bit state every loop iteration and prints a
 * timestamped line whenever it changes. The millis() gaps give the bus rate.
 * This first confirms the bus is active on A0/A1; a START/STOP/bit decoder is
 * layered on top once activity is confirmed.
 */

static uint8_t letZ = 0xFF;   // last state: bit0 = A0 = SCL, bit1 = A1 = SDA

void setup() {
  // A0 = PC0 (SCL), A1 = PC1 (SDA): high-impedance inputs, internal
  // pull-ups OFF (the oven board has its own pull-ups, per the reference).
  DDRC  = (uint8_t)(DDRC  & ~0x03);
  PORTC = (uint8_t)(PORTC  & ~0x03);
  Serial.begin(115200);
}

void loop() {
  uint8_t z = PINC & 0x03;         // bit0 = A0 = SCL, bit1 = A1 = SDA
  if (z != letZ) {
    letZ = z;
    Serial.print(millis());
    Serial.print(F(" ms SCL="));
    Serial.print((z >> 0) & 1);    // A0 = SCL
    Serial.print(F(" SDA="));
    Serial.print((z >> 1) & 1);    // A1 = SDA
    Serial.println();
  }
}
