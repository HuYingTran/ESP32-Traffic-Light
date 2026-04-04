#include <Arduino.h>

#include "TrafficController.h"

TrafficController::TrafficController(int dataPin,
                                     int latchPin,
                                     int clockPin)
  : _sr(dataPin, latchPin, clockPin),
    _groups{
      TrafficLightGroup(_sr, 0),   // group 0: bits 0,1,2
      TrafficLightGroup(_sr, 3),   // group 1: bits 3,4,5
      TrafficLightGroup(_sr, 6),   // group 2: bits 6,7,8
      TrafficLightGroup(_sr, 9),   // group 3: bits 9,10,11
      TrafficLightGroup(_sr, 12),  // group 4: bits 12,13,14
      TrafficLightGroup(_sr, 15)   // group 5: bits 15,16,17
    }
{
  _activeProfile     = ProfileId::NORMAL;
  _preferredDirection = Direction::A;
  _mode              = Mode::AUTO;
  _phase             = PhaseState::A_GREEN;
  _phaseStartMs      = 0;
  _phaseEndMs        = 0;
  _manualEndMs       = 0;
  _manualGroupIndex  = 0;
  _manualColor       = LightColor::RED;

  loadDefaultProfiles();
}

void TrafficController::begin()
{
  _sr.begin();
  allOff();
  // Bắt đầu từ pha A xanh
  enterPhase(PhaseState::A_GREEN);
}

void TrafficController::loadDefaultProfiles()
{
  // Hồ sơ giờ bình thường
  _profiles[static_cast<uint8_t>(ProfileId::NORMAL)] = {
    8000, // aGreen
    2000, // aYellow
    8000, // bGreen
    2000, // bYellow
    1000, // allRedAtoB
    1000  // allRedBtoA
  };

  // Giờ cao điểm: ưu tiên kéo dài hướng A
  _profiles[static_cast<uint8_t>(ProfileId::PEAK)] = {
    12000, // aGreen dài hơn
    3000,
    6000,
    2000,
    1000,
    1000
  };

  // Ban đêm: chu kỳ ngắn hơn
  _profiles[static_cast<uint8_t>(ProfileId::NIGHT)] = {
    4000,
    1500,
    4000,
    1500,
    1000,
    1000
  };
}

void TrafficController::setProfile(ProfileId id)
{
  _activeProfile = id;
  // Khi đổi kịch bản, đưa về trạng thái an toàn (all-red rồi sang A xanh)
  allRed();
  _sr.writeOutputs();
  enterPhase(PhaseState::A_GREEN);
}

void TrafficController::setProfileTiming(ProfileId id, const TimingProfile &profile)
{
  _profiles[static_cast<uint8_t>(id)] = profile;
}

TrafficController::TimingProfile TrafficController::getProfileTiming(ProfileId id) const
{
  return _profiles[static_cast<uint8_t>(id)];
}

bool TrafficController::extendCurrentGreen(unsigned long extraMs)
{
  if (extraMs == 0) return false;
  if (_mode != Mode::AUTO) return false;

  if (_phase == PhaseState::A_GREEN || _phase == PhaseState::B_GREEN) {
    _phaseEndMs += extraMs;
    return true;
  }
  return false;
}

bool TrafficController::manualOpenGroup(uint8_t groupIndex, LightColor color, unsigned long durationMs)
{
  if (groupIndex >= NUM_GROUPS || durationMs == 0) return false;

  // Chế độ manual: tất cả đỏ, chỉ mở 1 nhánh theo màu chỉ định
  _mode             = Mode::MANUAL_OVERRIDE;
  _manualEndMs      = millis() + durationMs;
  _manualGroupIndex = groupIndex;
  _manualColor      = color;

  allRed();
  _groups[_manualGroupIndex].setColor(_manualColor);
  _sr.writeOutputs();

  return true;
}

unsigned long TrafficController::getPhaseRemainingMs() const
{
  unsigned long now = millis();

  if (_mode == Mode::MANUAL_OVERRIDE) {
    if (now >= _manualEndMs) return 0;
    return _manualEndMs - now;
  }

  if (now >= _phaseEndMs) return 0;
  return _phaseEndMs - now;
}

void TrafficController::update()
{
  unsigned long now = millis();

  if (_mode == Mode::MANUAL_OVERRIDE) {
    if ((long)(now - _manualEndMs) >= 0) {
      // Kết thúc override, đưa tất cả về đỏ và quay lại AUTO
      allRed();
      _sr.writeOutputs();
      _mode = Mode::AUTO;
      enterPhase(PhaseState::A_GREEN);
    }
    return;
  }

  // AUTO mode
  if ((long)(now - _phaseEndMs) >= 0) {
    // Hết thời gian pha hiện tại -> chuyển pha
    switch (_phase) {
      case PhaseState::A_GREEN:
        enterPhase(PhaseState::A_YELLOW);
        break;
      case PhaseState::A_YELLOW:
        enterPhase(PhaseState::ALL_RED_A_TO_B);
        break;
      case PhaseState::ALL_RED_A_TO_B:
        enterPhase(PhaseState::B_GREEN);
        break;
      case PhaseState::B_GREEN:
        enterPhase(PhaseState::B_YELLOW);
        break;
      case PhaseState::B_YELLOW:
        enterPhase(PhaseState::ALL_RED_B_TO_A);
        break;
      case PhaseState::ALL_RED_B_TO_A:
        enterPhase(PhaseState::A_GREEN);
        break;
    }
  }
}

void TrafficController::enterPhase(PhaseState nextPhase)
{
  _phase        = nextPhase;
  _phaseStartMs = millis();

  const TimingProfile &p = _profiles[static_cast<uint8_t>(_activeProfile)];

  switch (_phase) {
    case PhaseState::A_GREEN:
      allOff();
      setDirectionA(LightColor::GREEN);
      setDirectionB(LightColor::RED);
      _phaseEndMs = _phaseStartMs + p.aGreen;
      break;
    case PhaseState::A_YELLOW:
      allOff();
      setDirectionA(LightColor::YELLOW);
      setDirectionB(LightColor::RED);
      _phaseEndMs = _phaseStartMs + p.aYellow;
      break;
    case PhaseState::ALL_RED_A_TO_B:
      allRed();
      _phaseEndMs = _phaseStartMs + p.allRedAtoB;
      break;
    case PhaseState::B_GREEN:
      allOff();
      setDirectionA(LightColor::RED);
      setDirectionB(LightColor::GREEN);
      _phaseEndMs = _phaseStartMs + p.bGreen;
      break;
    case PhaseState::B_YELLOW:
      allOff();
      setDirectionA(LightColor::RED);
      setDirectionB(LightColor::YELLOW);
      _phaseEndMs = _phaseStartMs + p.bYellow;
      break;
    case PhaseState::ALL_RED_B_TO_A:
      allRed();
      _phaseEndMs = _phaseStartMs + p.allRedBtoA;
      break;
  }

  _sr.writeOutputs();
}

void TrafficController::allOff()
{
  for (uint8_t i = 0; i < NUM_GROUPS; i++) {
    _groups[i].off();
  }
}

void TrafficController::allRed()
{
  for (uint8_t i = 0; i < NUM_GROUPS; i++) {
    _groups[i].setColor(LightColor::RED);
  }
}

void TrafficController::setDirectionA(LightColor color)
{
  for (uint8_t i = 0; i < 3; i++) {
    _groups[i].setColor(color);
  }
}

void TrafficController::setDirectionB(LightColor color)
{
  for (uint8_t i = 3; i < 6; i++) {
    _groups[i].setColor(color);
  }
}
