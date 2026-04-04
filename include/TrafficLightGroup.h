#pragma once

#include <Arduino.h>

#include "ShiftRegister595.h"

enum class LightColor {
  RED,
  YELLOW,
  GREEN
};

class TrafficLightGroup {
public:
  // baseIndex: bit đầu tiên của cụm (RED); tiếp theo là YELLOW, GREEN
  TrafficLightGroup(ShiftRegister595 &sr, uint8_t baseIndex);

  void set(bool red, bool yellow, bool green);
  void setColor(LightColor color);
  void off();

private:
  ShiftRegister595 &_sr;
  uint8_t _redIndex;
  uint8_t _yellowIndex;
  uint8_t _greenIndex;
};
