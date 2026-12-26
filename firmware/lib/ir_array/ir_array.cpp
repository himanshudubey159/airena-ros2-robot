#include "ir_array.h"

#ifdef ARDUINO
#include <Arduino.h>
#endif

IrArray::IrArray(int leftPin, int centerPin, int rightPin, int activeState)
    : leftPin_(leftPin),
      centerPin_(centerPin),
      rightPin_(rightPin),
      activeState_(activeState) {}

void IrArray::begin() {
#ifdef ARDUINO
  // Note: ESP32 GPIOs 34, 35, 36 are input-only with no internal pull-ups/downs.
  pinMode(leftPin_, INPUT);
  pinMode(centerPin_, INPUT);
  pinMode(rightPin_, INPUT);
#endif
}

uint8_t IrArray::readBits() const {
#ifdef ARDUINO
  uint8_t bits = 0;
  if (digitalRead(leftPin_)   == activeState_) bits |= 0b001;
  if (digitalRead(centerPin_) == activeState_) bits |= 0b010;
  if (digitalRead(rightPin_)  == activeState_) bits |= 0b100;
  return bits;
#else
  return 0;
#endif
}
