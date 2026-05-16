#pragma once

#include <Arduino.h>

struct TrafficLightPole {
  uint16_t straightGreen;
  uint16_t straightYellow;
  uint16_t straightRed;
  uint16_t leftGreen;
  uint16_t leftYellow;
  uint16_t leftRed;
};
