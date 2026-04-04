#include <Arduino.h>

#include "ShiftRegister595.h"

ShiftRegister595::ShiftRegister595(int dataPin, int latchPin, int clockPin)
  : _dataPin(dataPin), _latchPin(latchPin), _clockPin(clockPin)
{
  for (uint8_t i = 0; i < NUM_BYTES; i++) {
    _state[i] = 0;
  }
}

void ShiftRegister595::begin()
{
  pinMode(_dataPin, OUTPUT);
  pinMode(_latchPin, OUTPUT);
  pinMode(_clockPin, OUTPUT);
  clearAll();
}

void ShiftRegister595::setBit(uint8_t index, bool value)
{
  if (index >= NUM_OUTPUTS) return;
  uint8_t byteIndex = index / 8;
  uint8_t bitIndex  = index % 8;

  if (value) {
    _state[byteIndex] |=  (1 << bitIndex);
  } else {
    _state[byteIndex] &= ~(1 << bitIndex);
  }
}

void ShiftRegister595::clearAll()
{
  for (uint8_t i = 0; i < NUM_BYTES; i++) {
    _state[i] = 0;
  }
  writeOutputs();
}

void ShiftRegister595::writeOutputs()
{
  digitalWrite(_latchPin, LOW);

  // Gửi từ byte cuối đến byte đầu (MSBFIRST)
  for (int i = NUM_BYTES - 1; i >= 0; i--) {
    shiftOut(_dataPin, _clockPin, MSBFIRST, _state[i]);
  }

  digitalWrite(_latchPin, HIGH);
}
