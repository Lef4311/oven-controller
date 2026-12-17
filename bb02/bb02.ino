#include <Arduino.h>
#include <avr/eeprom.h>
#include <avr/interrupt.h>
#include <util/atomic.h>

// Pins D2..D6 (Port D Bits 2..6 -> Maske 0x7C)
#define ROW_MASK 0x7C
// Spalten D8..D11 (Port B Bits 0..3 -> Maske 0x0F)
#define COL_MASK 0x0F

struct PinMetrics {
  uint32_t epL;    // Anzahl der LOW-Episoden (Active-Low Pulse vom 74LS138)
  uint32_t lastL;  // Dauer des letzten LOW-Pulses in us
  uint32_t minL;   // Kürzester LOW-Puls in us
  uint32_t maxL;   // Längster LOW-Puls in us
};

struct BlackBox {
  uint32_t magic;
  uint16_t boots;
  uint8_t  lastMcusr;     // Echter Reset-Grund aus MCUSR (0x04=Brownout, 0x02=ExtReset, 0x01=PowerOn, 0x00=Crash)
  uint8_t  reserved;
  uint32_t uptimeMs;
  uint32_t isrHits;
  uint16_t epL[5];
  uint16_t lastL[5];
};

static const uint32_t BB_MAGIC = 0x42423032UL; // "BB02"
static BlackBox EEMEM ee_bb;
static BlackBox bb;

// Volatile Variablen für die ISR
volatile PinMetrics pm[5];
volatile uint32_t fallTime[5];
volatile uint8_t  lastPinState = ROW_MASK;
volatile uint32_t isrHits = 0;

// 32-Bit Mikrosekunden-Zähler auf Basis von Timer1 (Prescaler 8 -> 0,5 us pro Tick)
volatile uint32_t tbase = 0;
volatile uint16_t tlast = 0;

// Reset-Grund ganz früh vor der Arduino-init() sichern
uint8_t mcusr_mirror __attribute__((section(".noinit")));

void get_mcusr(void) __attribute__((naked)) __attribute__((section(".init3")));
void get_mcusr(void) {
  mcusr_mirror = MCUSR;
  MCUSR = 0;
}

// Atomare Zeitmessung in Mikrosekunden
static inline uint32_t nowUs_unlocked() {
  uint16_t t = TCNT1;
  if (t < tlast) {
    tbase += 0x10000UL;
  }
  tlast = t;
  return (tbase + t) >> 1; // 2 Ticks = 1 us bei 16 MHz / Prescaler 8
}

uint32_t nowUs() {
  uint32_t res;
  ATOMIC_BLOCK(ATOMIC_RESTORESTATE) {
    res = nowUs_unlocked();
  }
  return res;
}

// Pin Change Interrupt für Port D (D2..D6)
ISR(PCINT2_vect) {
  uint8_t cur = PIND & ROW_MASK;
  uint32_t now = nowUs_unlocked();
  uint8_t changed = cur ^ lastPinState;

  if (!changed) return;

  isrHits++;

  for (uint8_t i = 0; i < 5; i++) {
    uint8_t bitMask = (1 << (i + 2)); // D2..D6
    if (changed & bitMask) {
      if (!(cur & bitMask)) {
        // Fallende Flanke: Row wurde vom 74LS138 aktiv auf LOW gezogen
        fallTime[i] = now;
      } else {
        // Steigende Flanke: Row ging zurück auf HIGH
        if (fallTime[i] != 0) {
          uint32_t dur = now - fallTime[i];
          pm[i].epL++;
          pm[i].lastL = dur;
          if (pm[i].minL == 0 || dur < pm[i].minL) pm[i].minL = dur;
          if (dur > pm[i].maxL) pm[i].maxL = dur;
          fallTime[i] = 0;
        }
      }
    }
  }
  lastPinState = cur;
}

void saveBlackBox() {
  eeprom_update_block(&bb, &ee_bb, sizeof(BlackBox));
}

void printResetReason(uint8_t mcusr) {
  Serial.print(F("MCUSR=0x"));
  Serial.print(mcusr, HEX);
  Serial.print(F(" ("));
  if (mcusr == 0) {
    Serial.print(F("NONE / Software-Jump-0x0000"));
  } else {
    if (mcusr & _BV(PORF))  Serial.print(F("PowerOn "));
    if (mcusr & _BV(EXTRF)) Serial.print(F("ExternalReset "));
    if (mcusr & _BV(BORF))  Serial.print(F("BrownOut "));
    if (mcusr & _BV(WDRF))  Serial.print(F("Watchdog "));
  }
  Serial.println(F(")"));
}

void setup() {
  // 1. Pins D2..D6 als reine Eingänge OHNE interne Pull-Ups konfigurieren
  // (Verhindert Rückwärtsspeisung in die 74LS138-Ausgänge)
  DDRD  &= ~ROW_MASK;
  PORTD &= ~ROW_MASK;

  // 1b. Spalten D8..D11 (PB0..PB3) als reine Eingänge, High-Z
  // (nach Reset zwar schon Inputs — hier explizit, damit eine spätere
  //  Änderung die Spalten nicht versehentlich treibt; PCINT0/PortB
  //  bewusst NICHT aktiviert, damit Spalten-Aktivität keine ISR
  //  auslöst; keine Onboard-Pull-downs an D9/D10 → kein DC-Lastpfad
  //  zurück in die Ofen-Spalten)
  DDRB  &= ~COL_MASK;
  PORTB &= ~COL_MASK;

  Serial.begin(115200);

  // 2. Vorherige BlackBox aus EEPROM laden & aktuellen Boot speichern
  eeprom_read_block(&bb, &ee_bb, sizeof(BlackBox));
  if (bb.magic != BB_MAGIC) {
    memset(&bb, 0, sizeof(BlackBox));
    bb.magic = BB_MAGIC;
  }

  Serial.println(F("\n--- BOOT / BLACKBOX REPORT ---"));
  Serial.print(F("Previous Boots: "));
  Serial.println(bb.boots);
  Serial.print(F("Current  "));
  printResetReason(mcusr_mirror);
  Serial.print(F("Last Saved Uptime: "));
  Serial.print(bb.uptimeMs);
  Serial.print(F(" ms | ISR Hits: "));
  Serial.println(bb.isrHits);

  for (uint8_t i = 0; i < 5; i++) {
    Serial.print(F("  D"));
    Serial.print(i + 2);
    Serial.print(F(": epL="));
    Serial.print(bb.epL[i]);
    Serial.print(F(" lastL="));
    Serial.print(bb.lastL[i]);
    Serial.println(F(" us"));
  }

  // Neuen Boot-Zähler & aktuellen Reset-Grund sofort sichern
  bb.boots++;
  bb.lastMcusr = mcusr_mirror;
  bb.uptimeMs = 0;
  saveBlackBox();

  // 3. Timer1 für 0,5 us Auflösung konfigurieren (Normal Mode, Prescaler 8)
  ATOMIC_BLOCK(ATOMIC_RESTORESTATE) {
    TCCR1A = 0;
    TCCR1B = _BV(CS11);
    TCNT1  = 0;
    tbase  = 0;
    tlast  = 0;
    lastPinState = PIND & ROW_MASK;
  }

  // 4. Pin Change Interrupts für PCINT18..22 (D2..D6) aktivieren
  PCIFR  |= _BV(PCIF2);   // Pending Flags löschen
  PCICR  |= _BV(PCIE2);   // Port D PCINT aktivieren
  PCMSK2 |= ROW_MASK;     // D2..D6 maskieren
}

void loop() {
  static uint32_t lastCommitMs = 0;
  static uint32_t lastPrintMs  = 0;
  uint32_t nowMs = millis();

  // Atomare Kopie der Messdaten ziehen
  PinMetrics pmCopy[5];
  uint32_t hitsCopy;
  ATOMIC_BLOCK(ATOMIC_RESTORESTATE) {
    for (uint8_t i = 0; i < 5; i++) {
      pmCopy[i].epL   = pm[i].epL;
      pmCopy[i].lastL = pm[i].lastL;
      pmCopy[i].minL  = pm[i].minL;
      pmCopy[i].maxL  = pm[i].maxL;
    }
    hitsCopy = isrHits;
    nowUs_unlocked(); // Hält Timer1-Überlauf aktuell, auch ohne Interrupts
  }

  // Alle 20 ms BlackBox im EEPROM aktualisieren (nur geänderte Bytes werden geschrieben)
  if (nowMs - lastCommitMs >= 20) {
    lastCommitMs = nowMs;
    bb.uptimeMs = nowMs;
    bb.isrHits  = hitsCopy;
    for (uint8_t i = 0; i < 5; i++) {
      bb.epL[i]   = (uint16_t)pmCopy[i].epL;
      bb.lastL[i] = (uint16_t)pmCopy[i].lastL;
    }
    saveBlackBox();
  }

  // Alle 500 ms Live-Status ausgeben
  if (nowMs - lastPrintMs >= 500) {
    lastPrintMs = nowMs;
    Serial.print(F("UP="));
    Serial.print(nowMs);
    Serial.print(F("ms | Hits="));
    Serial.print(hitsCopy);
    for (uint8_t i = 0; i < 5; i++) {
      Serial.print(F(" | D"));
      Serial.print(i + 2);
      Serial.print(F(":"));
      Serial.print(pmCopy[i].epL);
      Serial.print(F("("));
      Serial.print(pmCopy[i].lastL);
      Serial.print(F("us)"));
    }
    Serial.println();
  }
}
