#include <Arduino.h>

// 1024-byte ring buffer (uses 50% of ATmega328P 2KB SRAM).
// Power-of-2 size allows fast bitwise AND (& 0x3FF) instead of slow modulo (%).
#define BUF_SIZE 1024
#define BUF_MASK (BUF_SIZE - 1)

volatile uint8_t ringBuf[BUF_SIZE];
volatile uint16_t head = 0;
uint16_t tail = 0;

void setup() {
  // 1. Configure A0 (PC0 / SCL) and A1 (PC1 / SDA) as floating inputs.
  // External I2C pull-up resistors on the target bus handle high states.
  DDRC &= ~((1 << DDC0) | (1 << DDC1));
  PORTC &= ~((1 << DDC0) | (1 << DDC1));

  // 2. Configure D2-D7 (PD2-PD7) and D8-D11 (PB0-PB3) as inputs.
  DDRD &= ~0b11111100; // D2-D7 inputs
  DDRB &= ~0b00001111; // D8-D11 inputs

  // 3. Disable Timer0 overflow interrupt (millis/micros) to prevent 
  // jitter and missed I2C edges during background timer ISRs.
  TIMSK0 &= ~(1 << TOIE0);

  // 4. Configure Pin Change Interrupt 1 for A0 (PCINT8) and A1 (PCINT9).
  PCICR |= (1 << PCIE1);                    // Enable PCINT[14:8] group
  PCMSK1 |= (1 << PCINT8) | (1 << PCINT9);  // Unmask A0 and A1 only
  PCIFR |= (1 << PCIF1);                    // Clear any pending flag before start

  // 5. Initialize UART at exact 1,000,000 baud (UBRR0 = 1 in U2X0 mode, 0.0% error).
  Serial.begin(1000000);
}

// Pin Change Interrupt Service Routine for Port C (A0-A5).
// Hardware automatically clears PCIF1 upon entering this vector.
ISR(PCINT1_vect) {
  // Read Port C immediately and mask only bit 0 (A0/SCL) and bit 1 (A1/SDA).
  // Byte format: 0b000000[SDA][SCL]
  uint8_t state = PINC & 0x03;
  uint16_t nextHead = (head + 1) & BUF_MASK;

  // Push to ring buffer if not full
  if (nextHead != tail) {
    ringBuf[head] = state;
    head = nextHead;
  }
}

void loop() {
  // Read volatile head once per loop iteration
  uint16_t currentHead = head;

  if (tail != currentHead) {
    // Calculate contiguous bytes available before buffer wrap-around
    uint16_t count = (currentHead > tail) 
                     ? (currentHead - tail) 
                     : (BUF_SIZE - tail);

    // Non-blocking chunk write to hardware UART TX buffer
    uint16_t written = Serial.write((const uint8_t*)&ringBuf[tail], count);
    tail = (tail + written) & BUF_MASK;
  }
}
