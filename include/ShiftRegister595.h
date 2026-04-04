#pragma once

#include <Arduino.h>

class ShiftRegister595 {
public:
  static const uint8_t NUM_BYTES   = 3;   // 3 IC 74HC595
  static const uint8_t NUM_OUTPUTS = 24;  // 3 x 8 output

  ShiftRegister595(int dataPin, int latchPin, int clockPin);

  void begin();
  void setBit(uint8_t index, bool value);
  void clearAll();
  void writeOutputs();

private:
  int _dataPin;
  int _latchPin;
  int _clockPin;
  uint8_t _state[NUM_BYTES];
};
