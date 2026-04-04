#pragma once

#include <Arduino.h>

#include "ShiftRegister595.h"
#include "TrafficLightGroup.h"

// Các chế độ thời gian (kịch bản): giờ bình thường, cao điểm, ban đêm
enum class ProfileId : uint8_t {
  NORMAL = 0,
  PEAK   = 1,
  NIGHT  = 2
};

// Hướng ưu tiên giao thông (2 hướng chính A/B)
enum class Direction : uint8_t {
  A = 0,
  B = 1
};

// Trạng thái pha hiện tại để giám sát / đếm ngược
enum class PhaseState : uint8_t {
  A_GREEN,
  A_YELLOW,
  ALL_RED_A_TO_B,
  B_GREEN,
  B_YELLOW,
  ALL_RED_B_TO_A
};

class TrafficController {
public:
  static const uint8_t NUM_GROUPS = 6;

  struct TimingProfile {
    unsigned long aGreen;      // Pha A xanh
    unsigned long aYellow;     // Pha A vàng
    unsigned long bGreen;      // Pha B xanh
    unsigned long bYellow;     // Pha B vàng
    unsigned long allRedAtoB;  // All-red khi chuyển A -> B
    unsigned long allRedBtoA;  // All-red khi chuyển B -> A
  };

  TrafficController(int dataPin,
                    int latchPin,
                    int clockPin);

  void begin();

  // Gọi thường xuyên trong loop() để cập nhật pha theo thời gian
  void update();

  // --- Cấu hình thời gian & kịch bản ---
  void setProfile(ProfileId id);
  ProfileId getProfile() const { return _activeProfile; }

  void setProfileTiming(ProfileId id, const TimingProfile &profile);
  TimingProfile getProfileTiming(ProfileId id) const;

  void setPreferredDirection(Direction dir) { _preferredDirection = dir; }
  Direction getPreferredDirection() const { return _preferredDirection; }

  // Kéo dài pha xanh hiện tại (phân luồng khi cần)
  bool extendCurrentGreen(unsigned long extraMs);

  // Mở riêng một nhánh (1 cụm đèn) trong thời gian ngắn, vẫn đảm bảo an toàn
  bool manualOpenGroup(uint8_t groupIndex, LightColor color, unsigned long durationMs);

  // --- Thông tin giám sát ---
  PhaseState getPhaseState() const { return _phase; }
  // thời gian còn lại của pha hiện tại (ms)
  unsigned long getPhaseRemainingMs() const;

private:
  enum class Mode : uint8_t {
    AUTO,
    MANUAL_OVERRIDE
  };

  ShiftRegister595 _sr;
  TrafficLightGroup _groups[NUM_GROUPS];

  TimingProfile _profiles[3];
  ProfileId _activeProfile;
  Direction _preferredDirection;

  Mode _mode;
  PhaseState _phase;
  unsigned long _phaseStartMs;
  unsigned long _phaseEndMs;

  // Manual override
  unsigned long _manualEndMs;
  uint8_t _manualGroupIndex;
  LightColor _manualColor;

  void loadDefaultProfiles();

  void allOff();
  void allRed();
  void setDirectionA(LightColor color); // Hướng A: group 0,1,2
  void setDirectionB(LightColor color); // Hướng B: group 3,4,5

  void enterPhase(PhaseState nextPhase);
  unsigned long currentPhaseDuration(const TimingProfile &p) const;
};
