
#include "config.h"
#include "encoder.h"


// Quadrature decode table
static const int8_t quadTable[16] = {
  0, -1, +1,  0,
  +1,  0,  0, -1,
  -1,  0,  0, +1,
  0, +1, -1,  0
};

// 상태(모듈 내부에 숨김)
static volatile long ticks1 = 0;
static volatile long ticks2 = 0;
static volatile uint8_t prevAB1 = 0;
static volatile uint8_t prevAB2 = 0;

static inline uint8_t readAB(uint8_t pinA, uint8_t pinB) {
  uint8_t a = (uint8_t)digitalRead(pinA);
  uint8_t b = (uint8_t)digitalRead(pinB);
  return (a << 1) | b;
}

// ISR은 파일 내부에서만 사용
static void encoderISR1() {
  uint8_t currAB = readAB(ENC1_A_PIN, ENC1_B_PIN);
  uint8_t idx = (prevAB1 << 2) | currAB;
  ticks1 -= quadTable[idx];
  prevAB1 = currAB;
}

static void encoderISR2() {
  uint8_t currAB = readAB(ENC2_A_PIN, ENC2_B_PIN);
  uint8_t idx = (prevAB2 << 2) | currAB;
  ticks2 -= quadTable[idx];
  prevAB2 = currAB;
}

namespace encoder {

void init() {
  pinMode(ENC1_A_PIN, INPUT_PULLUP);
  pinMode(ENC1_B_PIN, INPUT_PULLUP);
  pinMode(ENC2_A_PIN, INPUT_PULLUP);
  pinMode(ENC2_B_PIN, INPUT_PULLUP);

  prevAB1 = readAB(ENC1_A_PIN, ENC1_B_PIN);
  prevAB2 = readAB(ENC2_A_PIN, ENC2_B_PIN);

  attachInterrupt(digitalPinToInterrupt(ENC1_A_PIN), encoderISR1, CHANGE);
  attachInterrupt(digitalPinToInterrupt(ENC1_B_PIN), encoderISR1, CHANGE);
  attachInterrupt(digitalPinToInterrupt(ENC2_A_PIN), encoderISR2, CHANGE);
  attachInterrupt(digitalPinToInterrupt(ENC2_B_PIN), encoderISR2, CHANGE);

  noInterrupts();
  ticks1 = 0;
  ticks2 = 0;
  interrupts();
}

void get_ticks(long &t1, long &t2) {
  noInterrupts();
  t1 = ticks1;
  t2 = ticks2;
  interrupts();
}

void reset() {
  noInterrupts();
  ticks1 = 0;
  ticks2 = 0;
  prevAB1 = readAB(ENC1_A_PIN, ENC1_B_PIN);
  prevAB2 = readAB(ENC2_A_PIN, ENC2_B_PIN);
  interrupts();
}

} // namespace encoder
