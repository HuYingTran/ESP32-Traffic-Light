#include <Arduino.h>

#include "TrafficLightGroup.h"

TrafficLightGroup::TrafficLightGroup(ShiftRegister595 &sr, uint8_t baseIndex)
  : _sr(sr), _redIndex(baseIndex), _yellowIndex(baseIndex + 1), _greenIndex(baseIndex + 2)
{
}

void TrafficLightGroup::set(bool red, bool yellow, bool green)
{
  _sr.setBit(_redIndex, red);
  _sr.setBit(_yellowIndex, yellow);
  _sr.setBit(_greenIndex, green);
}

void TrafficLightGroup::setColor(LightColor color)
{
  switch (color) {
    case LightColor::RED:
      set(true, false, false);
      break;
    case LightColor::YELLOW:
      set(false, true, false);
      break;
    case LightColor::GREEN:
      set(false, false, true);
      break;
  }
}

void TrafficLightGroup::off()
{
  set(false, false, false);
}
