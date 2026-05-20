#include <Arduino.h>
#include <WiFi.h>
#include <WebServer.h>
#include <WebSocketsServer.h>
#include <HTTPClient.h>
#include <ArduinoJson.h>
#include <FS.h>
#include <SPIFFS.h>
#include <ModbusMaster.h>

#include "WebApi.h"

// Cấu hình WiFi (thay bằng SSID/PASSWORD thực tế)
static const char *WIFI_SSID = "Cindy";
static const char *WIFI_PASS = "Cindy2001s";
static const char *FALLBACK_AP_SSID = "Smart_Trafic_01";
static const char *FALLBACK_AP_PASS = "123456789";

static WebServer server(80);
static WebSocketsServer wsServer(81);
static TrafficLightPole *g_poles = nullptr;
static size_t g_poleCount = 0;
static unsigned long g_wsLastMs = 0;
static const int kStatusLedPin = 2;
static bool g_wifiFallbackApMode = false;
static bool g_ledBlinkState = false;
static unsigned long g_ledLastToggleMs = 0;
static const unsigned long kLedBlinkIntervalMs = 300;

// Task handle cho heartbeat
static TaskHandle_t g_heartbeatTaskHandle = nullptr;
static QueueHandle_t g_heartbeatQueueHandle = nullptr;

enum class HeartbeatTaskCommand : uint8_t {
  FETCH_CONFIG = 1
};

static const uint8_t kModbusSlaveIds[] = {1, 2, 3, 4};
static const size_t kModbusSlaveCount = sizeof(kModbusSlaveIds) / sizeof(kModbusSlaveIds[0]);
static const uint16_t kModbusStartReg = 0x0000;
static const uint16_t kModbusTimestampReg = 0x0008;
static const unsigned long kModbusTimestampBootDelayMs = 2000;
static const unsigned long kModbusTimestampPeriodMs = 30000;
static const uint32_t kModbusBaud = 9600;
static const int kModbusRxPin = 13;
static const int kModbusTxPin = 14;
static HardwareSerial ModbusSerial(1);
static ModbusMaster g_modbus;
static unsigned long g_modbusTimestampNextMs = 0;

enum class ControlMode : uint8_t {
  AUTO,
  MANUAL,
  NIGHT
};

enum class PhaseState : uint8_t {
  A_GREEN,
  A_YELLOW,
  A_LEFT_GREEN,
  A_LEFT_YELLOW,
  B_GREEN,
  B_YELLOW,
  B_LEFT_GREEN,
  B_LEFT_YELLOW
};

enum class LightColor : uint8_t {
  RED,
  YELLOW,
  GREEN,
  OFF
};

struct TimingProfile {
  unsigned long aGreen;
  unsigned long aYellow;
  unsigned long aLeftGreen;
  unsigned long aLeftYellow;
  unsigned long bGreen;
  unsigned long bYellow;
  unsigned long bLeftGreen;
  unsigned long bLeftYellow;
};

struct PoleTiming {
  uint16_t straightGreen;
  uint16_t straightYellow;
  uint16_t straightRed;
  uint16_t leftRed1;
  uint16_t leftGreen;
  uint16_t leftYellow;
  uint16_t leftRed2;
  bool leftEnabled;
};

static const TimingProfile kDefaultTiming = {
  8000,
  2000,
  4000,
  1500,
  8000,
  2000,
  4000,
  1500
};

static ControlMode g_mode = ControlMode::AUTO;
static PhaseState g_phase = PhaseState::A_GREEN;
static unsigned long g_phaseStartMs = 0;
static unsigned long g_phaseEndMs = 0;
static unsigned long g_nightNextToggleMs = 0;
static bool g_nightBlinkOn = false;
static LightColor g_manualStraight[4] = {
  LightColor::RED,
  LightColor::RED,
  LightColor::RED,
  LightColor::RED
};
static LightColor g_manualLeft[4] = {
  LightColor::RED,
  LightColor::RED,
  LightColor::RED,
  LightColor::RED
};

// Cấu hình ứng dụng lưu trên SPIFFS
// netMode: "wifi" hoặc "4g" (hiện tại chỉ dùng cho UI, code vẫn kết nối WiFi)
struct AppConfig {
  String netMode;   // "wifi" (mặc định) hoặc "4g"
  String wifiSsid;
  String wifiPass;
  String simApn;
  String simUser;
  String simPass;
  String knownWifi; // danh sách SSID đã từng kết nối (phân tách bởi ",")
  String intersectionName;
  String directionA1Name;
  String directionA2Name;
  String directionB1Name;
  String directionB2Name;
  float  lat;
  float  lon;
};

static AppConfig g_config;
static TimingProfile g_timing = kDefaultTiming;
static PoleTiming g_poleTiming[4];

// Địa chỉ server trung tâm (có thể chuyển vào config sau)
static const char *REMOTE_SERVER_URL = "http://192.168.0.103:5001";
static const char *NODE_ID = "nga_tu_1"; // ID của node ESP32 này

// Heartbeat
static uint32_t g_configVersion = 0; // Phiên bản config hiện tại
static unsigned long g_heartbeatLastMs = 0; // Thời điểm gửi heartbeat cuối

// Khai báo trước để dùng trong các hàm phía trên
static void saveConfig();
static void initPoleTimingDefaults();
static void buildPoleTimingRegs(const PoleTiming &pole, size_t poleIndex, uint16_t regs[8]);
static bool syncModbusTiming(String &message);
static void syncModbusTimestampOffsets();
static void fetchRemoteConfig();
static void sendHeartbeatOnce();
static void requestHeartbeatFetchConfig();
static void startFallbackAccessPoint();
static void updateStatusLed();
static void handleSetRemotePoleTiming();

static const char *modeToString(ControlMode mode)
{
  switch (mode) {
    case ControlMode::AUTO:   return "AUTO";
    case ControlMode::MANUAL: return "MANUAL";
    case ControlMode::NIGHT:  return "NIGHT";
  }
  return "UNKNOWN";
}

static uint16_t modeToRegValue(ControlMode mode)
{
  switch (mode) {
    case ControlMode::AUTO:   return 0;
    case ControlMode::MANUAL: return 1;
    case ControlMode::NIGHT:  return 2;
  }
  return 0;
}

static void applyManualColorToRegs(LightColor color, uint16_t &red, uint16_t &yellow, uint16_t &green)
{
  red = 0;
  yellow = 0;
  green = 0;

  switch (color) {
    case LightColor::RED:
      red = 99;
      break;
    case LightColor::YELLOW:
      yellow = 99;
      break;
    case LightColor::GREEN:
      green = 99;
      break;
    case LightColor::OFF:
      break;
  }
}

static const char *phaseToString(PhaseState phase)
{
  switch (phase) {
    case PhaseState::A_GREEN:        return "A_GREEN";
    case PhaseState::A_YELLOW:       return "A_YELLOW";
    case PhaseState::A_LEFT_GREEN:   return "A_LEFT_GREEN";
    case PhaseState::A_LEFT_YELLOW:  return "A_LEFT_YELLOW";
    case PhaseState::B_GREEN:        return "B_GREEN";
    case PhaseState::B_YELLOW:       return "B_YELLOW";
    case PhaseState::B_LEFT_GREEN:   return "B_LEFT_GREEN";
    case PhaseState::B_LEFT_YELLOW:  return "B_LEFT_YELLOW";
  }
  return "UNKNOWN";
}

static const char *colorToString(LightColor color)
{
  switch (color) {
    case LightColor::RED:    return "R";
    case LightColor::YELLOW: return "Y";
    case LightColor::GREEN:  return "G";
    case LightColor::OFF:    return "O";
  }
  return "O";
}

static LightColor parseColor(const String &value)
{
  if (value == "G" || value == "g") return LightColor::GREEN;
  if (value == "Y" || value == "y") return LightColor::YELLOW;
  if (value == "R" || value == "r") return LightColor::RED;
  if (value == "O" || value == "o") return LightColor::OFF;
  return LightColor::RED;
}

static uint16_t toSecondsClamped(unsigned long ms)
{
  unsigned long sec = (ms + 500) / 1000;
  if (sec > 65535UL) sec = 65535UL;
  return static_cast<uint16_t>(sec);
}

static void setPoleTimingFromGroup(size_t idx, bool groupA, unsigned long totalMs)
{
  unsigned long straightGreen = groupA ? g_timing.aGreen : g_timing.bGreen;
  unsigned long straightYellow = groupA ? g_timing.aYellow : g_timing.bYellow;
  unsigned long leftGreen = groupA ? g_timing.aLeftGreen : g_timing.bLeftGreen;
  unsigned long leftYellow = groupA ? g_timing.aLeftYellow : g_timing.bLeftYellow;
  unsigned long straightRed = totalMs - straightGreen - straightYellow;
  unsigned long leftRed = totalMs - leftGreen - leftYellow;

  g_poleTiming[idx].straightGreen = toSecondsClamped(straightGreen);
  g_poleTiming[idx].straightYellow = toSecondsClamped(straightYellow);
  g_poleTiming[idx].straightRed = toSecondsClamped(straightRed);
  g_poleTiming[idx].leftGreen = toSecondsClamped(leftGreen);
  g_poleTiming[idx].leftYellow = toSecondsClamped(leftYellow);
  g_poleTiming[idx].leftRed1 = toSecondsClamped(leftRed);
  g_poleTiming[idx].leftRed2 = 0;
  g_poleTiming[idx].leftEnabled = true;
}

static void initPoleTimingDefaults()
{
  unsigned long totalMs = g_timing.aGreen + g_timing.aYellow + g_timing.aLeftGreen + g_timing.aLeftYellow +
                          g_timing.bGreen + g_timing.bYellow + g_timing.bLeftGreen + g_timing.bLeftYellow;
  setPoleTimingFromGroup(0, true, totalMs);
  setPoleTimingFromGroup(1, true, totalMs);
  setPoleTimingFromGroup(2, false, totalMs);
  setPoleTimingFromGroup(3, false, totalMs);
}

static void buildPoleTimingRegs(const PoleTiming &pole, size_t poleIndex, uint16_t regs[8])
{
  // Order: straightGreen, straightYellow, straightRed, leftRed1, leftGreen, leftYellow, leftRed2, mode
  if (g_mode == ControlMode::MANUAL && poleIndex < 4) {
    uint16_t straightRed = 0;
    uint16_t straightYellow = 0;
    uint16_t straightGreen = 0;
    uint16_t leftRed = 0;
    uint16_t leftYellow = 0;
    uint16_t leftGreen = 0;

    applyManualColorToRegs(g_manualStraight[poleIndex], straightRed, straightYellow, straightGreen);
    applyManualColorToRegs(g_manualLeft[poleIndex], leftRed, leftYellow, leftGreen);

    regs[0] = straightGreen;
    regs[1] = straightYellow;
    regs[2] = straightRed;
    regs[3] = leftRed;
    regs[4] = leftGreen;
    regs[5] = leftYellow;
    regs[6] = leftRed;
  } else {
    regs[0] = pole.straightGreen;
    regs[1] = pole.straightYellow;
    regs[2] = pole.straightRed;
    regs[3] = pole.leftEnabled ? pole.leftRed1 : 0;
    regs[4] = pole.leftEnabled ? pole.leftGreen : 0;
    regs[5] = pole.leftEnabled ? pole.leftYellow : 0;
    regs[6] = pole.leftEnabled ? pole.leftRed2 : 0;
  }

  regs[7] = modeToRegValue(g_mode);
}

// Tính CRC-16 Modbus (polynomial 0xA001)
static uint16_t modbusCrc16(const uint8_t *data, size_t len)
{
  uint16_t crc = 0xFFFF;
  for (size_t i = 0; i < len; ++i) {
    crc ^= data[i];
    for (uint8_t b = 0; b < 8; ++b) {
      if (crc & 0x0001)
        crc = (crc >> 1) ^ 0xA001;
      else
        crc >>= 1;
    }
  }
  return crc;
}

// In khung truyền Modbus RTU FC=0x10 (Write Multiple Registers)
static void printModbusTxFrame(uint8_t slaveId, uint16_t startReg, uint16_t qty, const uint16_t *regs)
{
  // Tính tổng kích thước frame: slave(1) + fc(1) + startReg(2) + qty(2) + byteCount(1) + data(2*qty) + crc(2)
  size_t dataLen = qty * 2;
  uint8_t frame[1 + 1 + 2 + 2 + 1 + 64 + 2]; // max 32 regs = 64 bytes data
  size_t idx = 0;

  frame[idx++] = slaveId;         // Slave address
  frame[idx++] = 0x10;            // Function code: Write Multiple Registers
  frame[idx++] = (startReg >> 8) & 0xFF;  // Starting register (hi)
  frame[idx++] = startReg & 0xFF;         // Starting register (lo)
  frame[idx++] = (qty >> 8) & 0xFF;       // Quantity of registers (hi)
  frame[idx++] = qty & 0xFF;              // Quantity of registers (lo)
  frame[idx++] = dataLen;                 // Byte count

  // Register data (big-endian)
  for (uint16_t r = 0; r < qty; ++r) {
    frame[idx++] = (regs[r] >> 8) & 0xFF;
    frame[idx++] = regs[r] & 0xFF;
  }

  // CRC-16 (little-endian: CRC lo trước, CRC hi sau)
  uint16_t crc = modbusCrc16(frame, idx);
  frame[idx++] = crc & 0xFF;
  frame[idx++] = (crc >> 8) & 0xFF;

  // In ra serial
  Serial.printf("[MB] tx frame slave=%u fc=0x10 len=%u bytes:", slaveId, idx);
  for (size_t i = 0; i < idx; ++i) {
    Serial.print(' ');
    if (frame[i] < 0x10) Serial.print('0');
    Serial.print(frame[i], HEX);
  }
  Serial.println();
}

static bool syncModbusTiming(String &message)
{
  String failed;
  uint16_t regs[8];

  for (size_t i = 0; i < kModbusSlaveCount; ++i) {
    buildPoleTimingRegs(g_poleTiming[i], i, regs);
    Serial.print(F("[Modbus] Slave "));
    Serial.print(kModbusSlaveIds[i]);
    Serial.print(F(": "));
    for (uint8_t r = 0; r < 8; ++r) {
      Serial.print(regs[r]);
      if (r < 7) Serial.print(F(", "));
      g_modbus.setTransmitBuffer(r, regs[r]);
    }
    Serial.println();

    // In chi tiết khung truyền Modbus RTU
    printModbusTxFrame(kModbusSlaveIds[i], kModbusStartReg, 8, regs);

    g_modbus.begin(kModbusSlaveIds[i], ModbusSerial);
    // clearTransmitBuffer đã được gọi SAU khi setTransmitBuffer → xóa sạch data!
    // Không cần clear nữa vì setTransmitBuffer đã ghi đúng vị trí
    uint8_t result = g_modbus.writeMultipleRegisters(kModbusStartReg, 8);
    if (result != g_modbus.ku8MBSuccess) {
      if (failed.length() > 0) failed += ',';
      failed += String(kModbusSlaveIds[i]) + "(err=" + String(result) + ")";
    }
  }

  if (failed.length() > 0) {
    message = "Failed IDs: " + failed;
    return false;
  }

  message = "OK";
  return true;
}

static void syncModbusTimestampOffsets()
{
  unsigned long baseSendMs = 0;

  for (size_t i = 0; i < kModbusSlaveCount; ++i) {
    unsigned long sendMs = millis();
    if (i == 0) {
      baseSendMs = sendMs;
    }

    unsigned long offsetMs = sendMs - baseSendMs;
    if (offsetMs > 65535UL) offsetMs = 65535UL;
    uint16_t timestampReg = static_cast<uint16_t>(offsetMs);

    g_modbus.begin(kModbusSlaveIds[i], ModbusSerial);
    g_modbus.setTransmitBuffer(0, timestampReg);
    uint8_t result = g_modbus.writeMultipleRegisters(kModbusTimestampReg, 1);
    if (result != g_modbus.ku8MBSuccess) {
      // Fallback cho firmware slave chỉ hỗ trợ FC06.
      result = g_modbus.writeSingleRegister(kModbusTimestampReg, timestampReg);
    }

    if (result == g_modbus.ku8MBSuccess) {
      Serial.printf("[Modbus][TS] slave=%u offsetMs=%u\n", kModbusSlaveIds[i], timestampReg);
    } else {
      Serial.printf("[Modbus][TS] slave=%u err=%u\n", kModbusSlaveIds[i], result);
    }

    // Chừa khoảng nghỉ ngắn giữa các slave để bus ổn định hơn.
    delay(2);
  }
}

static void applyColorToGroup(uint16_t &red, uint16_t &yellow, uint16_t &green, LightColor color)
{
  red = 0;
  yellow = 0;
  green = 0;

  switch (color) {
    case LightColor::RED:
      red = 1;
      break;
    case LightColor::YELLOW:
      yellow = 1;
      break;
    case LightColor::GREEN:
      green = 1;
      break;
    case LightColor::OFF:
      break;
  }
}

static void setPoleColors(TrafficLightPole &pole, LightColor straight, LightColor left)
{
  applyColorToGroup(pole.straightRed, pole.straightYellow, pole.straightGreen, straight);
  applyColorToGroup(pole.leftRed, pole.leftYellow, pole.leftGreen, left);
}

static String buildStatusJson()
{
  unsigned long now = millis();
  unsigned long remainingMs = 0;

  if (g_mode == ControlMode::AUTO) {
    if (now < g_phaseEndMs) remainingMs = g_phaseEndMs - now;
  } else if (g_mode == ControlMode::NIGHT) {
    if (now < g_nightNextToggleMs) remainingMs = g_nightNextToggleMs - now;
  }

  String json = "{";
  json += "\"mode\":\""; json += modeToString(g_mode); json += "\",";
  json += "\"phase\":\"";
  if (g_mode == ControlMode::MANUAL) json += "MANUAL";
  else if (g_mode == ControlMode::NIGHT) json += "NIGHT";
  else json += phaseToString(g_phase);
  json += "\",";
  json += "\"remainingMs\":"; json += String(remainingMs);

  if (g_mode == ControlMode::MANUAL) {
    json += ",\"manual\":{";
    json += "\"d1s\":\""; json += colorToString(g_manualStraight[0]); json += "\",";
    json += "\"d1l\":\""; json += colorToString(g_manualLeft[0]); json += "\",";
    json += "\"d2s\":\""; json += colorToString(g_manualStraight[1]); json += "\",";
    json += "\"d2l\":\""; json += colorToString(g_manualLeft[1]); json += "\",";
    json += "\"d3s\":\""; json += colorToString(g_manualStraight[2]); json += "\",";
    json += "\"d3l\":\""; json += colorToString(g_manualLeft[2]); json += "\",";
    json += "\"d4s\":\""; json += colorToString(g_manualStraight[3]); json += "\",";
    json += "\"d4l\":\""; json += colorToString(g_manualLeft[3]); json += "\"";
    json += "}";
  } else if (g_mode == ControlMode::NIGHT) {
    json += ",\"blinkOn\":"; json += (g_nightBlinkOn ? "true" : "false");
  }

  json += "}";
  return json;
}

static void enterPhase(PhaseState nextPhase)
{
  g_phase = nextPhase;
  g_phaseStartMs = millis();

  switch (g_phase) {
    case PhaseState::A_GREEN:
      g_phaseEndMs = g_phaseStartMs + g_timing.aGreen;
      break;
    case PhaseState::A_YELLOW:
      g_phaseEndMs = g_phaseStartMs + g_timing.aYellow;
      break;
    case PhaseState::A_LEFT_GREEN:
      g_phaseEndMs = g_phaseStartMs + g_timing.aLeftGreen;
      break;
    case PhaseState::A_LEFT_YELLOW:
      g_phaseEndMs = g_phaseStartMs + g_timing.aLeftYellow;
      break;
    case PhaseState::B_GREEN:
      g_phaseEndMs = g_phaseStartMs + g_timing.bGreen;
      break;
    case PhaseState::B_YELLOW:
      g_phaseEndMs = g_phaseStartMs + g_timing.bYellow;
      break;
    case PhaseState::B_LEFT_GREEN:
      g_phaseEndMs = g_phaseStartMs + g_timing.bLeftGreen;
      break;
    case PhaseState::B_LEFT_YELLOW:
      g_phaseEndMs = g_phaseStartMs + g_timing.bLeftYellow;
      break;
  }
}

static void setMode(ControlMode mode)
{
  g_mode = mode;
  if (g_mode == ControlMode::AUTO) {
    enterPhase(PhaseState::A_GREEN);
  } else if (g_mode == ControlMode::NIGHT) {
    g_nightBlinkOn = true;
    g_nightNextToggleMs = millis() + 1000;
  }
}

static void updateAutoMode()
{
  unsigned long now = millis();
  if ((long)(now - g_phaseEndMs) < 0) return;

  switch (g_phase) {
    case PhaseState::A_GREEN:
      enterPhase(PhaseState::A_YELLOW);
      break;
    case PhaseState::A_YELLOW:
      enterPhase(PhaseState::A_LEFT_GREEN);
      break;
    case PhaseState::A_LEFT_GREEN:
      enterPhase(PhaseState::A_LEFT_YELLOW);
      break;
    case PhaseState::A_LEFT_YELLOW:
      enterPhase(PhaseState::B_GREEN);
      break;
    case PhaseState::B_GREEN:
      enterPhase(PhaseState::B_YELLOW);
      break;
    case PhaseState::B_YELLOW:
      enterPhase(PhaseState::B_LEFT_GREEN);
      break;
    case PhaseState::B_LEFT_GREEN:
      enterPhase(PhaseState::B_LEFT_YELLOW);
      break;
    case PhaseState::B_LEFT_YELLOW:
      enterPhase(PhaseState::A_GREEN);
      break;
  }
}

static void updateNightMode()
{
  unsigned long now = millis();
  if ((long)(now - g_nightNextToggleMs) < 0) return;
  g_nightBlinkOn = !g_nightBlinkOn;
  g_nightNextToggleMs = now + 1000;
}

static void updateControlLoop()
{
  switch (g_mode) {
    case ControlMode::AUTO:
      updateAutoMode();
      break;
    case ControlMode::NIGHT:
      updateNightMode();
      break;
    case ControlMode::MANUAL:
      break;
  }
}

static void updatePolesFromState()
{
  if (!g_poles || g_poleCount == 0) return;

  if (g_mode == ControlMode::MANUAL) {
    for (size_t i = 0; i < g_poleCount && i < 4; ++i) {
      setPoleColors(g_poles[i], g_manualStraight[i], g_manualLeft[i]);
    }
    return;
  }

  if (g_mode == ControlMode::NIGHT) {
    LightColor blink = g_nightBlinkOn ? LightColor::YELLOW : LightColor::OFF;
    for (size_t i = 0; i < g_poleCount && i < 4; ++i) {
      setPoleColors(g_poles[i], blink, blink);
    }
    return;
  }

  LightColor dirA = LightColor::RED;
  LightColor dirB = LightColor::RED;

  switch (g_phase) {
    case PhaseState::A_GREEN:
      dirA = LightColor::GREEN;
      dirB = LightColor::RED;
      break;
    case PhaseState::A_YELLOW:
      dirA = LightColor::YELLOW;
      dirB = LightColor::RED;
      break;
    case PhaseState::A_LEFT_GREEN:
      dirA = LightColor::RED;
      dirB = LightColor::RED;
      break;
    case PhaseState::A_LEFT_YELLOW:
      dirA = LightColor::RED;
      dirB = LightColor::RED;
      break;
    case PhaseState::B_GREEN:
      dirA = LightColor::RED;
      dirB = LightColor::GREEN;
      break;
    case PhaseState::B_YELLOW:
      dirA = LightColor::RED;
      dirB = LightColor::YELLOW;
      break;
    case PhaseState::B_LEFT_GREEN:
    case PhaseState::B_LEFT_YELLOW:
      dirA = LightColor::RED;
      dirB = LightColor::RED;
      break;
  }

  LightColor leftA = LightColor::RED;
  LightColor leftB = LightColor::RED;

  if (g_phase == PhaseState::A_LEFT_GREEN) leftA = LightColor::GREEN;
  else if (g_phase == PhaseState::A_LEFT_YELLOW) leftA = LightColor::YELLOW;

  if (g_phase == PhaseState::B_LEFT_GREEN) leftB = LightColor::GREEN;
  else if (g_phase == PhaseState::B_LEFT_YELLOW) leftB = LightColor::YELLOW;

  if (g_poleCount > 0) setPoleColors(g_poles[0], dirA, leftA);
  if (g_poleCount > 1) setPoleColors(g_poles[1], dirA, leftA);
  if (g_poleCount > 2) setPoleColors(g_poles[2], dirB, leftB);
  if (g_poleCount > 3) setPoleColors(g_poles[3], dirB, leftB);
}

// Escape chuỗi để chèn vào JSON
static String jsonEscape(const String &s)
{
  String out;
  out.reserve(s.length() + 4);
  for (size_t i = 0; i < s.length(); ++i) {
    char c = s[i];
    if (c == '"' || c == '\\') {
      out += '\\';
      out += c;
    } else {
      out += c;
    }
  }
  return out;
}

// Thêm SSID vào danh sách đã từng kết nối thành công
static void addKnownWifi(const String &ssid)
{
  if (ssid.length() == 0) return;
  if (g_config.knownWifi.indexOf(ssid) >= 0) return; // đã có

  if (g_config.knownWifi.length() > 0) {
    g_config.knownWifi += ',';
  }
  g_config.knownWifi += ssid;
  saveConfig();
}

static void loadConfig()
{
  // Giá trị mặc định (fallback)
  g_config.netMode  = "prefer_wifi";
  g_config.wifiSsid = WIFI_SSID;
  g_config.wifiPass = WIFI_PASS;
  g_config.simApn   = "";
  g_config.simUser  = "";
  g_config.simPass  = "";
  g_config.knownWifi = "";
  g_config.intersectionName = "Ngã tư trung tâm";
  g_config.directionA1Name = "Hướng 1";
  g_config.directionA2Name = "Hướng 2";
  g_config.directionB1Name = "Hướng 3";
  g_config.directionB2Name = "Hướng 4";
  g_config.lat      = 0.0f;
  g_config.lon      = 0.0f;
  g_timing = kDefaultTiming;
  initPoleTimingDefaults();

  if (!SPIFFS.exists("/config.txt")) {
    Serial.println(F("[CFG] /config.txt not found, using defaults"));
    return;
  }

  File f = SPIFFS.open("/config.txt", "r");
  if (!f) {
    Serial.println(F("[CFG] Failed to open /config.txt"));
    return;
  }

  bool poleTimingLoaded = false;
  bool leftRedSplitLoaded[4] = {false, false, false, false};
  uint16_t legacyLeftRed[4] = {0, 0, 0, 0};
  bool legacyLeftRedSet[4] = {false, false, false, false};

  while (f.available()) {
    String line = f.readStringUntil('\n');
    line.trim();
    if (line.length() == 0 || line.startsWith("#")) continue;
    int eq = line.indexOf('=');
    if (eq < 0) continue;
    String key = line.substring(0, eq);
    String val = line.substring(eq + 1);
    key.trim();
    val.trim();

    if (key == "net_mode") g_config.netMode = val;
    else if (key == "wifi_ssid") g_config.wifiSsid = val;
    else if (key == "wifi_pass") g_config.wifiPass = val;
    else if (key == "sim_apn") g_config.simApn = val;
    else if (key == "sim_user") g_config.simUser = val;
    else if (key == "sim_pass") g_config.simPass = val;
    else if (key == "wifi_known") g_config.knownWifi = val;
    else if (key == "intersection_name") g_config.intersectionName = val;
    else if (key == "direction_a1_name") g_config.directionA1Name = val;
    else if (key == "direction_a2_name") g_config.directionA2Name = val;
    else if (key == "direction_b1_name") g_config.directionB1Name = val;
    else if (key == "direction_b2_name") g_config.directionB2Name = val;
    else if (key == "direction_a_name") g_config.directionA1Name = val; // tương thích cấu hình cũ
    else if (key == "direction_b_name") g_config.directionB1Name = val; // tương thích cấu hình cũ
    else if (key == "lat") g_config.lat = val.toFloat();
    else if (key == "lon") g_config.lon = val.toFloat();
    else if (key == "a_green") g_timing.aGreen = val.toInt();
    else if (key == "a_yellow") g_timing.aYellow = val.toInt();
    else if (key == "a_left_green") g_timing.aLeftGreen = val.toInt();
    else if (key == "a_left_yellow") g_timing.aLeftYellow = val.toInt();
    else if (key == "b_green") g_timing.bGreen = val.toInt();
    else if (key == "b_yellow") g_timing.bYellow = val.toInt();
    else if (key == "b_left_green") g_timing.bLeftGreen = val.toInt();
    else if (key == "b_left_yellow") g_timing.bLeftYellow = val.toInt();
    else if (key == "p1_sg") { g_poleTiming[0].straightGreen = val.toInt(); poleTimingLoaded = true; }
    else if (key == "p1_sy") g_poleTiming[0].straightYellow = val.toInt();
    else if (key == "p1_sr") g_poleTiming[0].straightRed = val.toInt();
    else if (key == "p1_lg") g_poleTiming[0].leftGreen = val.toInt();
    else if (key == "p1_ly") g_poleTiming[0].leftYellow = val.toInt();
    else if (key == "p1_lr") { legacyLeftRed[0] = val.toInt(); legacyLeftRedSet[0] = true; }
    else if (key == "p1_lr1") { g_poleTiming[0].leftRed1 = val.toInt(); leftRedSplitLoaded[0] = true; }
    else if (key == "p1_lr2") { g_poleTiming[0].leftRed2 = val.toInt(); leftRedSplitLoaded[0] = true; }
    else if (key == "p1_left") g_poleTiming[0].leftEnabled = (val.toInt() != 0);
    else if (key == "p2_sg") { g_poleTiming[1].straightGreen = val.toInt(); poleTimingLoaded = true; }
    else if (key == "p2_sy") g_poleTiming[1].straightYellow = val.toInt();
    else if (key == "p2_sr") g_poleTiming[1].straightRed = val.toInt();
    else if (key == "p2_lg") g_poleTiming[1].leftGreen = val.toInt();
    else if (key == "p2_ly") g_poleTiming[1].leftYellow = val.toInt();
    else if (key == "p2_lr") { legacyLeftRed[1] = val.toInt(); legacyLeftRedSet[1] = true; }
    else if (key == "p2_lr1") { g_poleTiming[1].leftRed1 = val.toInt(); leftRedSplitLoaded[1] = true; }
    else if (key == "p2_lr2") { g_poleTiming[1].leftRed2 = val.toInt(); leftRedSplitLoaded[1] = true; }
    else if (key == "p2_left") g_poleTiming[1].leftEnabled = (val.toInt() != 0);
    else if (key == "p3_sg") { g_poleTiming[2].straightGreen = val.toInt(); poleTimingLoaded = true; }
    else if (key == "p3_sy") g_poleTiming[2].straightYellow = val.toInt();
    else if (key == "p3_sr") g_poleTiming[2].straightRed = val.toInt();
    else if (key == "p3_lg") g_poleTiming[2].leftGreen = val.toInt();
    else if (key == "p3_ly") g_poleTiming[2].leftYellow = val.toInt();
    else if (key == "p3_lr") { legacyLeftRed[2] = val.toInt(); legacyLeftRedSet[2] = true; }
    else if (key == "p3_lr1") { g_poleTiming[2].leftRed1 = val.toInt(); leftRedSplitLoaded[2] = true; }
    else if (key == "p3_lr2") { g_poleTiming[2].leftRed2 = val.toInt(); leftRedSplitLoaded[2] = true; }
    else if (key == "p3_left") g_poleTiming[2].leftEnabled = (val.toInt() != 0);
    else if (key == "p4_sg") { g_poleTiming[3].straightGreen = val.toInt(); poleTimingLoaded = true; }
    else if (key == "p4_sy") g_poleTiming[3].straightYellow = val.toInt();
    else if (key == "p4_sr") g_poleTiming[3].straightRed = val.toInt();
    else if (key == "p4_lg") g_poleTiming[3].leftGreen = val.toInt();
    else if (key == "p4_ly") g_poleTiming[3].leftYellow = val.toInt();
    else if (key == "p4_lr") { legacyLeftRed[3] = val.toInt(); legacyLeftRedSet[3] = true; }
    else if (key == "p4_lr1") { g_poleTiming[3].leftRed1 = val.toInt(); leftRedSplitLoaded[3] = true; }
    else if (key == "p4_lr2") { g_poleTiming[3].leftRed2 = val.toInt(); leftRedSplitLoaded[3] = true; }
    else if (key == "p4_left") g_poleTiming[3].leftEnabled = (val.toInt() != 0);
    else if (key == "config_version") g_configVersion = val.toInt();
  }
  f.close();

  if (!poleTimingLoaded) {
    initPoleTimingDefaults();
  }

  for (size_t i = 0; i < 4; ++i) {
    if (!leftRedSplitLoaded[i] && legacyLeftRedSet[i]) {
      g_poleTiming[i].leftRed1 = legacyLeftRed[i];
      g_poleTiming[i].leftRed2 = 0;
    }
  }

  Serial.print(F("[CFG] Loaded SSID: "));
  Serial.println(g_config.wifiSsid);

  // Map giá trị cũ sang chế độ mới
  if (g_config.netMode == "wifi") {
    g_config.netMode = "wifi_only";
  } else if (g_config.netMode == "4g") {
    g_config.netMode = "sim_only";
  }
}

static void saveConfig()
{
  File f = SPIFFS.open("/config.txt", "w");
  if (!f) {
    Serial.println(F("[CFG] Failed to open /config.txt for write"));
    return;
  }

  f.println("net_mode=" + g_config.netMode);
  f.println("wifi_ssid=" + g_config.wifiSsid);
  f.println("wifi_pass=" + g_config.wifiPass);
  f.println("sim_apn=" + g_config.simApn);
  f.println("sim_user=" + g_config.simUser);
  f.println("sim_pass=" + g_config.simPass);
  f.println("wifi_known=" + g_config.knownWifi);
  f.println("intersection_name=" + g_config.intersectionName);
  f.println("direction_a1_name=" + g_config.directionA1Name);
  f.println("direction_a2_name=" + g_config.directionA2Name);
  f.println("direction_b1_name=" + g_config.directionB1Name);
  f.println("direction_b2_name=" + g_config.directionB2Name);
  f.println("lat=" + String(g_config.lat, 6));
  f.println("lon=" + String(g_config.lon, 6));
  f.println("a_green=" + String(g_timing.aGreen));
  f.println("a_yellow=" + String(g_timing.aYellow));
  f.println("a_left_green=" + String(g_timing.aLeftGreen));
  f.println("a_left_yellow=" + String(g_timing.aLeftYellow));
  f.println("b_green=" + String(g_timing.bGreen));
  f.println("b_yellow=" + String(g_timing.bYellow));
  f.println("b_left_green=" + String(g_timing.bLeftGreen));
  f.println("b_left_yellow=" + String(g_timing.bLeftYellow));
  f.println("p1_sg=" + String(g_poleTiming[0].straightGreen));
  f.println("p1_sy=" + String(g_poleTiming[0].straightYellow));
  f.println("p1_sr=" + String(g_poleTiming[0].straightRed));
  f.println("p1_lg=" + String(g_poleTiming[0].leftGreen));
  f.println("p1_ly=" + String(g_poleTiming[0].leftYellow));
  f.println("p1_lr1=" + String(g_poleTiming[0].leftRed1));
  f.println("p1_lr2=" + String(g_poleTiming[0].leftRed2));
  f.println("p1_lr=" + String(g_poleTiming[0].leftRed1 + g_poleTiming[0].leftRed2));
  f.println("p1_left=" + String(g_poleTiming[0].leftEnabled ? 1 : 0));
  f.println("p2_sg=" + String(g_poleTiming[1].straightGreen));
  f.println("p2_sy=" + String(g_poleTiming[1].straightYellow));
  f.println("p2_sr=" + String(g_poleTiming[1].straightRed));
  f.println("p2_lg=" + String(g_poleTiming[1].leftGreen));
  f.println("p2_ly=" + String(g_poleTiming[1].leftYellow));
  f.println("p2_lr1=" + String(g_poleTiming[1].leftRed1));
  f.println("p2_lr2=" + String(g_poleTiming[1].leftRed2));
  f.println("p2_lr=" + String(g_poleTiming[1].leftRed1 + g_poleTiming[1].leftRed2));
  f.println("p2_left=" + String(g_poleTiming[1].leftEnabled ? 1 : 0));
  f.println("p3_sg=" + String(g_poleTiming[2].straightGreen));
  f.println("p3_sy=" + String(g_poleTiming[2].straightYellow));
  f.println("p3_sr=" + String(g_poleTiming[2].straightRed));
  f.println("p3_lg=" + String(g_poleTiming[2].leftGreen));
  f.println("p3_ly=" + String(g_poleTiming[2].leftYellow));
  f.println("p3_lr1=" + String(g_poleTiming[2].leftRed1));
  f.println("p3_lr2=" + String(g_poleTiming[2].leftRed2));
  f.println("p3_lr=" + String(g_poleTiming[2].leftRed1 + g_poleTiming[2].leftRed2));
  f.println("p3_left=" + String(g_poleTiming[2].leftEnabled ? 1 : 0));
  f.println("p4_sg=" + String(g_poleTiming[3].straightGreen));
  f.println("p4_sy=" + String(g_poleTiming[3].straightYellow));
  f.println("p4_sr=" + String(g_poleTiming[3].straightRed));
  f.println("p4_lg=" + String(g_poleTiming[3].leftGreen));
  f.println("p4_ly=" + String(g_poleTiming[3].leftYellow));
  f.println("p4_lr1=" + String(g_poleTiming[3].leftRed1));
  f.println("p4_lr2=" + String(g_poleTiming[3].leftRed2));
  f.println("p4_lr=" + String(g_poleTiming[3].leftRed1 + g_poleTiming[3].leftRed2));
  f.println("p4_left=" + String(g_poleTiming[3].leftEnabled ? 1 : 0));
  f.println("config_version=" + String(g_configVersion));
  f.close();

  Serial.println(F("[CFG] Saved /config.txt"));
}

// Nhận timing từ server trung tâm qua HTTP POST
static void handleSetRemotePoleTiming()
{
  if (!server.hasArg("plain")) {
    server.send(400, "text/plain", "Missing body");
    return;
  }
  StaticJsonDocument<1024> doc;
  DeserializationError err = deserializeJson(doc, server.arg("plain"));
  if (err) {
    server.send(400, "text/plain", "JSON parse error");
    return;
  }
  for (int i = 0; i < 4; ++i) {
    String key = "p" + String(i + 1);
    if (!doc.containsKey(key)) continue;
    JsonObject item = doc[key];
    g_poleTiming[i].straightGreen = item["sg"] | g_poleTiming[i].straightGreen;
    g_poleTiming[i].straightYellow = item["sy"] | g_poleTiming[i].straightYellow;
    g_poleTiming[i].straightRed = item["sr"] | g_poleTiming[i].straightRed;
    g_poleTiming[i].leftRed1 = item["lr1"] | g_poleTiming[i].leftRed1;
    g_poleTiming[i].leftGreen = item["lg"] | g_poleTiming[i].leftGreen;
    g_poleTiming[i].leftYellow = item["ly"] | g_poleTiming[i].leftYellow;
    g_poleTiming[i].leftRed2 = item["lr2"] | g_poleTiming[i].leftRed2;
    g_poleTiming[i].leftEnabled = item.containsKey("leftEnabled")
                                      ? (item["leftEnabled"] != 0)
                                      : g_poleTiming[i].leftEnabled;
  }
  saveConfig();
  server.send(200, "text/plain", "OK");
}

// Gửi heartbeat lên server trung tâm mỗi 1 giây (chạy trong RTOS task)
static void heartbeatTask(void *pvParameters)
{
  Serial.println(F("[Heartbeat] Task started"));

  while (true) {
    HeartbeatTaskCommand cmd;
    if (g_heartbeatQueueHandle &&
        xQueueReceive(g_heartbeatQueueHandle, &cmd, pdMS_TO_TICKS(1000)) == pdTRUE) {
      if (cmd == HeartbeatTaskCommand::FETCH_CONFIG) {
        fetchRemoteConfig();
      }
    }

    sendHeartbeatOnce();
  }
}

static void sendHeartbeatOnce()
{
  if (WiFi.status() != WL_CONNECTED) {
    return;
  }

  HTTPClient http;
  String url = String(REMOTE_SERVER_URL) + "/api/node/" + NODE_ID + "/heartbeat";
  http.setTimeout(1500);
  http.begin(url);
  http.addHeader("Content-Type", "application/json");

  // Xây dựng JSON heartbeat
  StaticJsonDocument<1024> doc;
  unsigned long now = millis();
  doc["timestamp"] = (uint32_t)(now / 1000);
  doc["config_version"] = g_configVersion;

  JsonObject position = doc.createNestedObject("position");
  position["lat"] = g_config.lat;
  position["lon"] = g_config.lon;
  position["name"] = g_config.intersectionName;

  // Thêm trạng thái đèn 4 trụ
  for (int i = 0; i < 4; ++i) {
    String key = "p" + String(i + 1);
    JsonObject pole = doc.createNestedObject(key);
    pole["sg"] = g_poleTiming[i].straightGreen;
    pole["sy"] = g_poleTiming[i].straightYellow;
    pole["sr"] = g_poleTiming[i].straightRed;
    pole["lr1"] = g_poleTiming[i].leftRed1;
    pole["lg"] = g_poleTiming[i].leftGreen;
    pole["ly"] = g_poleTiming[i].leftYellow;
    pole["lr2"] = g_poleTiming[i].leftRed2;
    pole["leftEnabled"] = g_poleTiming[i].leftEnabled ? 1 : 0;
  }

  doc["mode"] = modeToString(g_mode);

  String payload;
  serializeJson(doc, payload);

  int code = http.POST(payload);
  if (code == 200) {
    String response = http.getString();
    StaticJsonDocument<512> respDoc;
    DeserializationError err = deserializeJson(respDoc, response);
    if (!err) {
      bool configChanged = respDoc["config_changed"] | false;
      uint32_t newVersion = respDoc["config_version"] | g_configVersion;

      if (configChanged) {
        Serial.println(F("[Heartbeat] Config changed, fetching new config..."));
        fetchRemoteConfig();
        g_configVersion = newVersion;
      }

      // Debug: in heartbeat response
      Serial.printf("[Heartbeat] v%d config_changed=%d\n", g_configVersion, configChanged);
    }
  } else {
    Serial.printf("[Heartbeat] Failed: HTTP %d\n", code);
  }
  http.end();
}

static void requestHeartbeatFetchConfig()
{
  if (!g_heartbeatQueueHandle) {
    return;
  }

  HeartbeatTaskCommand cmd = HeartbeatTaskCommand::FETCH_CONFIG;
  xQueueSend(g_heartbeatQueueHandle, &cmd, 0);
}

static void startFallbackAccessPoint()
{
  WiFi.mode(WIFI_AP_STA);
  bool apOk = WiFi.softAP(FALLBACK_AP_SSID, FALLBACK_AP_PASS);
  if (!apOk) {
    Serial.println(F("[WiFi] Failed to start fallback AP"));
    return;
  }

  g_wifiFallbackApMode = true;
  Serial.print(F("[WiFi] Fallback AP started: "));
  Serial.println(FALLBACK_AP_SSID);
  Serial.print(F("[WiFi] AP IP: "));
  Serial.println(WiFi.softAPIP());
}

static void updateStatusLed()
{
  if (!g_wifiFallbackApMode) {
    if (g_ledBlinkState) {
      g_ledBlinkState = false;
      digitalWrite(kStatusLedPin, LOW);
    }
    return;
  }

  unsigned long now = millis();
  if (now - g_ledLastToggleMs < kLedBlinkIntervalMs) {
    return;
  }

  g_ledLastToggleMs = now;
  g_ledBlinkState = !g_ledBlinkState;
  digitalWrite(kStatusLedPin, g_ledBlinkState ? HIGH : LOW);
}

// Lấy cấu hình từ server trung tâm (API mới theo node_id)
static void fetchRemoteConfig()
{
  if (WiFi.status() != WL_CONNECTED) return;

  HTTPClient http;
  String url = String(REMOTE_SERVER_URL) + "/api/node/" + NODE_ID + "/config";
  http.setTimeout(2500);
  http.begin(url);
  int code = http.GET();

  if (code == 200) {
    String payload = http.getString();
    StaticJsonDocument<2048> doc;
    DeserializationError err = deserializeJson(doc, payload);
    if (!err) {
      // Thông số timing
      for (int i = 0; i < 4; ++i) {
        String key = "p" + String(i + 1);
        if (!doc.containsKey(key)) continue;
        JsonObject item = doc[key];
        g_poleTiming[i].straightGreen = item["sg"] | g_poleTiming[i].straightGreen;
        g_poleTiming[i].straightYellow = item["sy"] | g_poleTiming[i].straightYellow;
        g_poleTiming[i].straightRed = item["sr"] | g_poleTiming[i].straightRed;
        g_poleTiming[i].leftRed1 = item["lr1"] | g_poleTiming[i].leftRed1;
        g_poleTiming[i].leftGreen = item["lg"] | g_poleTiming[i].leftGreen;
        g_poleTiming[i].leftYellow = item["ly"] | g_poleTiming[i].leftYellow;
        g_poleTiming[i].leftRed2 = item["lr2"] | g_poleTiming[i].leftRed2;
        g_poleTiming[i].leftEnabled = item.containsKey("leftEnabled")
                                          ? (item["leftEnabled"] != 0)
                                          : g_poleTiming[i].leftEnabled;
      }
      // Chế độ điều khiển
      if (doc.containsKey("mode")) {
        String mode = doc["mode"].as<String>();
        if (mode == "AUTO") g_mode = ControlMode::AUTO;
        else if (mode == "MANUAL") g_mode = ControlMode::MANUAL;
        else if (mode == "NIGHT") g_mode = ControlMode::NIGHT;
      }
      // Thông số bản đồ (nếu có)
      if (doc.containsKey("map")) {
        JsonObject map = doc["map"];
        g_config.intersectionName = map["name"] | g_config.intersectionName;
        g_config.lat = map["lat"] | g_config.lat;
        g_config.lon = map["lon"] | g_config.lon;
      }
      // Cập nhật version
      if (doc.containsKey("config_version")) {
        g_configVersion = doc["config_version"];
      }

      saveConfig();
      Serial.println(F("[RemoteConfig] Đã cập nhật cấu hình từ server trung tâm"));
    } else {
      Serial.println(F("[RemoteConfig] JSON parse error"));
    }
  } else {
    Serial.print(F("[RemoteConfig] Lỗi kết nối server trung tâm: "));
    Serial.println(code);
  }
  http.end();
}

void webApiBegin()
{
  setMode(ControlMode::AUTO);
  g_modbusTimestampNextMs = millis() + kModbusTimestampBootDelayMs;
  pinMode(kStatusLedPin, OUTPUT);
  digitalWrite(kStatusLedPin, LOW);

  // Khởi động SPIFFS để đọc file HTML giao diện
  if (!SPIFFS.begin(true)) {
    Serial.println(F("[SPIFFS] Mount failed"));
  } else {
    Serial.println(F("[SPIFFS] Mounted OK"));
  }

  // Đọc cấu hình (nếu có) từ SPIFFS
  loadConfig();

  ModbusSerial.begin(kModbusBaud, SERIAL_8N1, kModbusRxPin, kModbusTxPin);

  WiFi.mode(WIFI_STA);

  // Nếu chế độ không phải "sim_only" thì mới cố gắng kết nối WiFi
  if (g_config.netMode != "sim_only") {
    Serial.println(F("[WiFi] Connecting..."));
    const String ssid = g_config.wifiSsid.length() ? g_config.wifiSsid : WIFI_SSID;
    const String pass = g_config.wifiPass.length() ? g_config.wifiPass : WIFI_PASS;
    WiFi.begin(ssid.c_str(), pass.c_str());

    // Đợi kết nối WiFi với timeout, tránh block vô hạn
    const unsigned long connectStart = millis();
    const unsigned long connectTimeoutMs = 15000;
    while (WiFi.status() != WL_CONNECTED && (millis() - connectStart) < connectTimeoutMs) {
      delay(500);
      Serial.print('.');
    }

    if (WiFi.status() == WL_CONNECTED) {
      Serial.println();
      Serial.print(F("[WiFi] Connected, IP: "));
      Serial.println(WiFi.localIP());

      // Ghi nhận SSID đã kết nối thành công
      addKnownWifi(WiFi.SSID());

      g_heartbeatQueueHandle = xQueueCreate(4, sizeof(HeartbeatTaskCommand));
      if (!g_heartbeatQueueHandle) {
        Serial.println(F("[Heartbeat] Failed to create queue"));
      }

      // Tạo RTOS task cho heartbeat (chạy độc lập, không block web server)
      xTaskCreatePinnedToCore(
        heartbeatTask,           // Task function
        "HeartbeatTask",         // Name
        8192,                    // Stack size (bytes)
        NULL,                    // Parameters
        1,                       // Priority (1 = low, 2 = normal, 3 = high)
        &g_heartbeatTaskHandle,  // Task handle
        0                        // Core (0 = PRO CPU, 1 = APP CPU)
      );
      Serial.println(F("[Heartbeat] RTOS task created on core 0"));

      // Yêu cầu task heartbeat lấy config lần đầu sau khi đã khởi tạo xong
      requestHeartbeatFetchConfig();
    } else {
      Serial.println();
      Serial.println(F("[WiFi] Connect timeout, enabling fallback AP"));
      startFallbackAccessPoint();
    }
  } else {
    Serial.println(F("[WiFi] netMode=sim_only, bỏ qua kết nối WiFi (dùng cho SIM 4G ngoài)"));
    startFallbackAccessPoint();
  }

  // --- API & giao diện web ---

  // Trang root: giao diện điều khiển web
  server.on("/", []() {
    Serial.println(F("[HTTP] GET /"));

    File file = SPIFFS.open("/index.html", "r");
    if (!file) {
      server.send(500, "text/plain", "index.html not found in SPIFFS");
      return;
    }
    server.streamFile(file, "text/html");
    file.close();
  });

  // /status: JSON trạng thái điều khiển hiện tại
  server.on("/status", []() {
    Serial.println(F("[HTTP] GET /status"));
    server.send(200, "application/json", buildStatusJson());
  });

  // /setMode?mode=auto|manual|night
  server.on("/setMode", []() {
    Serial.println(F("[HTTP] GET /setMode"));
    if (!server.hasArg("mode")) {
      server.send(400, "text/plain", "missing mode");
      return;
    }

    String mode = server.arg("mode");
    if (mode == "auto") {
      setMode(ControlMode::AUTO);
    } else if (mode == "manual") {
      setMode(ControlMode::MANUAL);
    } else if (mode == "night") {
      setMode(ControlMode::NIGHT);
    } else {
      server.send(400, "text/plain", "invalid mode");
      return;
    }

    server.send(200, "text/plain", "OK");
  });

  // /setManual?d1s=R&d1l=R&d2s=Y&d2l=Y&d3s=G&d3l=G&d4s=R&d4l=R
  server.on("/setManual", []() {
    Serial.println(F("[HTTP] GET /setManual"));

    if (!server.hasArg("d1s") || !server.hasArg("d1l") ||
        !server.hasArg("d2s") || !server.hasArg("d2l") ||
        !server.hasArg("d3s") || !server.hasArg("d3l") ||
        !server.hasArg("d4s") || !server.hasArg("d4l")) {
      server.send(400, "text/plain", "missing params");
      return;
    }

    g_manualStraight[0] = parseColor(server.arg("d1s"));
    g_manualLeft[0] = parseColor(server.arg("d1l"));
    g_manualStraight[1] = parseColor(server.arg("d2s"));
    g_manualLeft[1] = parseColor(server.arg("d2l"));
    g_manualStraight[2] = parseColor(server.arg("d3s"));
    g_manualLeft[2] = parseColor(server.arg("d3l"));
    g_manualStraight[3] = parseColor(server.arg("d4s"));
    g_manualLeft[3] = parseColor(server.arg("d4l"));
    setMode(ControlMode::MANUAL);

    server.send(200, "text/plain", "OK");
  });

  // /getTiming: trả về JSON thời gian chu kỳ AUTO (ms)
  server.on("/getTiming", []() {
    Serial.println(F("[HTTP] GET /getTiming"));

    String json = "{";
    json += "\"aGreen\":"; json += String(g_timing.aGreen); json += ",";
    json += "\"aYellow\":"; json += String(g_timing.aYellow); json += ",";
    json += "\"aLeftGreen\":"; json += String(g_timing.aLeftGreen); json += ",";
    json += "\"aLeftYellow\":"; json += String(g_timing.aLeftYellow); json += ",";
    json += "\"bGreen\":"; json += String(g_timing.bGreen); json += ",";
    json += "\"bYellow\":"; json += String(g_timing.bYellow); json += ",";
    json += "\"bLeftGreen\":"; json += String(g_timing.bLeftGreen); json += ",";
    json += "\"bLeftYellow\":"; json += String(g_timing.bLeftYellow);
    json += "}";

    server.send(200, "application/json", json);
  });

  // /setTiming?aGreen=8000&aYellow=2000&aLeftGreen=4000&aLeftYellow=1500&bGreen=8000&bYellow=2000&bLeftGreen=4000&bLeftYellow=1500
  server.on("/setTiming", []() {
    Serial.println(F("[HTTP] GET /setTiming"));

    if (server.hasArg("aGreen")) g_timing.aGreen = server.arg("aGreen").toInt();
    if (server.hasArg("aYellow")) g_timing.aYellow = server.arg("aYellow").toInt();
    if (server.hasArg("aLeftGreen")) g_timing.aLeftGreen = server.arg("aLeftGreen").toInt();
    if (server.hasArg("aLeftYellow")) g_timing.aLeftYellow = server.arg("aLeftYellow").toInt();
    if (server.hasArg("bGreen")) g_timing.bGreen = server.arg("bGreen").toInt();
    if (server.hasArg("bYellow")) g_timing.bYellow = server.arg("bYellow").toInt();
    if (server.hasArg("bLeftGreen")) g_timing.bLeftGreen = server.arg("bLeftGreen").toInt();
    if (server.hasArg("bLeftYellow")) g_timing.bLeftYellow = server.arg("bLeftYellow").toInt();

    saveConfig();
    setMode(ControlMode::AUTO);
    server.send(200, "text/plain", "OK");
  });

  // /getPoleTiming: trả về JSON thời gian theo từng trụ (giây)
  server.on("/getPoleTiming", []() {
    Serial.println(F("[HTTP] GET /getPoleTiming"));

    String json = "{";
    for (size_t i = 0; i < 4; ++i) {
      if (i > 0) json += ",";
      String key = "p" + String(i + 1);
      json += "\"" + key + "\":{";
      json += "\"sg\":" + String(g_poleTiming[i].straightGreen) + ",";
      json += "\"sy\":" + String(g_poleTiming[i].straightYellow) + ",";
      json += "\"sr\":" + String(g_poleTiming[i].straightRed) + ",";
      json += "\"lg\":" + String(g_poleTiming[i].leftGreen) + ",";
      json += "\"ly\":" + String(g_poleTiming[i].leftYellow) + ",";
      json += "\"lr1\":" + String(g_poleTiming[i].leftRed1) + ",";
      json += "\"lr2\":" + String(g_poleTiming[i].leftRed2) + ",";
      json += "\"leftEnabled\":" + String(g_poleTiming[i].leftEnabled ? "true" : "false");
      json += "}";
    }
    json += "}";
    server.send(200, "application/json", json);
  });

  // /setPoleTiming?p1sg=5&p1sy=2&p1sr=15&p1lg=3&p1ly=1&p1lr=11&p1left=1&...
  server.on("/setPoleTiming", []() {
    Serial.println(F("[HTTP] GET /setPoleTiming"));

    for (size_t i = 0; i < 4; ++i) {
      String prefix = "p" + String(i + 1);
      if (server.hasArg(prefix + "sg")) g_poleTiming[i].straightGreen = server.arg(prefix + "sg").toInt();
      if (server.hasArg(prefix + "sy")) g_poleTiming[i].straightYellow = server.arg(prefix + "sy").toInt();
      if (server.hasArg(prefix + "sr")) g_poleTiming[i].straightRed = server.arg(prefix + "sr").toInt();
      if (server.hasArg(prefix + "lg")) g_poleTiming[i].leftGreen = server.arg(prefix + "lg").toInt();
      if (server.hasArg(prefix + "ly")) g_poleTiming[i].leftYellow = server.arg(prefix + "ly").toInt();
      if (server.hasArg(prefix + "lr1")) g_poleTiming[i].leftRed1 = server.arg(prefix + "lr1").toInt();
      if (server.hasArg(prefix + "lr2")) g_poleTiming[i].leftRed2 = server.arg(prefix + "lr2").toInt();
      if (server.hasArg(prefix + "lr")) {
        g_poleTiming[i].leftRed1 = server.arg(prefix + "lr").toInt();
        g_poleTiming[i].leftRed2 = 0;
      }
      if (server.hasArg(prefix + "left")) g_poleTiming[i].leftEnabled = (server.arg(prefix + "left").toInt() != 0);
    }

    saveConfig();
    server.send(200, "text/plain", "OK");
  });

  // /fetchRemoteConfig: yêu cầu lấy lại config từ server trung tâm
  server.on("/fetchRemoteConfig", HTTP_GET, []() {
    Serial.println(F("[HTTP] GET /fetchRemoteConfig"));
    requestHeartbeatFetchConfig();
    server.send(200, "text/plain", "QUEUED");
  });

  // /setRemotePoleTiming: nhận timing từ server trung tâm qua HTTP POST
  server.on("/setRemotePoleTiming", HTTP_POST, handleSetRemotePoleTiming);

  // /syncModbus: đồng bộ timing + mode sang 4 slave Modbus RTU
  server.on("/syncModbus", []() {
    Serial.println(F("[HTTP] GET /syncModbus"));

    String msg;
    bool ok = syncModbusTiming(msg);
    String json = "{";
    json += "\"ok\":"; json += ok ? "true" : "false"; json += ",";
    json += "\"message\":\""; json += jsonEscape(msg); json += "\"";
    json += "}";
    server.send(ok ? 200 : 500, "application/json", json);
  });


  // /scanWifi: quét mạng WiFi xung quanh và trả về JSON
  server.on("/scanWifi", []() {
    Serial.println(F("[HTTP] GET /scanWifi"));
    int n = WiFi.scanNetworks();
    String json = "[";
    for (int i = 0; i < n; ++i) {
      if (i > 0) json += ',';
      String ssid = WiFi.SSID(i);
      int32_t rssi = WiFi.RSSI(i);
      int32_t enc  = (int32_t)WiFi.encryptionType(i);
      json += "{\"ssid\":\"";
      json += jsonEscape(ssid);
      json += "\",\"rssi\":";
      json += String(rssi);
      json += ",\"enc\":";
      json += String(enc);
      json += "}";
    }
    json += "]";
    server.send(200, "application/json", json);
  });

  // /getConfig: trả về JSON cấu hình
  server.on("/getConfig", []() {
    Serial.println(F("[HTTP] GET /getConfig"));

    String json = "{";
    json += "\"netMode\":"; json += '\"'; json += jsonEscape(g_config.netMode); json += '\"'; json += ",";
    json += "\"wifiSsid\":"; json += '\"'; json += jsonEscape(g_config.wifiSsid); json += '\"'; json += ",";
    json += "\"wifiPass\":"; json += '\"'; json += jsonEscape(g_config.wifiPass); json += '\"'; json += ",";
    json += "\"knownWifi\":"; json += '\"'; json += jsonEscape(g_config.knownWifi); json += '\"'; json += ",";
    json += "\"simApn\":"; json += '\"'; json += jsonEscape(g_config.simApn); json += '\"'; json += ",";
    json += "\"simUser\":"; json += '\"'; json += jsonEscape(g_config.simUser); json += '\"'; json += ",";
    json += "\"simPass\":"; json += '\"'; json += jsonEscape(g_config.simPass); json += '\"'; json += ",";
    json += "\"intersectionName\":"; json += '\"'; json += jsonEscape(g_config.intersectionName); json += '\"'; json += ",";
    json += "\"directionA1Name\":"; json += '\"'; json += jsonEscape(g_config.directionA1Name); json += '\"'; json += ",";
    json += "\"directionA2Name\":"; json += '\"'; json += jsonEscape(g_config.directionA2Name); json += '\"'; json += ",";
    json += "\"directionB1Name\":"; json += '\"'; json += jsonEscape(g_config.directionB1Name); json += '\"'; json += ",";
    json += "\"directionB2Name\":"; json += '\"'; json += jsonEscape(g_config.directionB2Name); json += '\"'; json += ",";
    json += "\"lat\":"; json += String(g_config.lat, 6); json += ",";
    json += "\"lon\":"; json += String(g_config.lon, 6);
    json += "}";

    server.send(200, "application/json", json);
  });

  // /setConfig?mode=wifi|4g&wifi=...&pass=...&apn=...&simUser=...&simPass=...&lat=...&lon=...
  server.on("/setConfig", []() {
    Serial.println(F("[HTTP] GET /setConfig"));

    if (server.hasArg("mode")) {
      g_config.netMode = server.arg("mode");
    }
    if (server.hasArg("wifi")) {
      g_config.wifiSsid = server.arg("wifi");
    }
    if (server.hasArg("pass")) {
      g_config.wifiPass = server.arg("pass");
    }
    if (server.hasArg("lat")) {
      g_config.lat = server.arg("lat").toFloat();
    }
    if (server.hasArg("lon")) {
      g_config.lon = server.arg("lon").toFloat();
    }
    if (server.hasArg("apn")) {
      g_config.simApn = server.arg("apn");
    }
    if (server.hasArg("simUser")) {
      g_config.simUser = server.arg("simUser");
    }
    if (server.hasArg("simPass")) {
      g_config.simPass = server.arg("simPass");
    }
    if (server.hasArg("intersectionName")) {
      g_config.intersectionName = server.arg("intersectionName");
    }
    if (server.hasArg("directionA1Name")) {
      g_config.directionA1Name = server.arg("directionA1Name");
    }
    if (server.hasArg("directionA2Name")) {
      g_config.directionA2Name = server.arg("directionA2Name");
    }
    if (server.hasArg("directionB1Name")) {
      g_config.directionB1Name = server.arg("directionB1Name");
    }
    if (server.hasArg("directionB2Name")) {
      g_config.directionB2Name = server.arg("directionB2Name");
    }

    saveConfig();

    // Thử kết nối lại WiFi với cấu hình mới (nếu SSID được thay đổi)
    // (Lưu ý: netMode "4g" hiện chỉ lưu cho UI, phần cứng SIM chưa được triển khai)
    if (g_config.wifiSsid.length() > 0) {
      Serial.println(F("[WiFi] Reconnecting with new config..."));
      WiFi.disconnect();
      delay(100);
      WiFi.begin(g_config.wifiSsid.c_str(), g_config.wifiPass.c_str());
    }

    server.send(200, "text/plain", "OK");
  });

  // /trafficLightPole: trả về JSON dữ liệu cột đèn (4 hướng)
  server.on("/trafficLightPole", []() {
    Serial.println(F("[HTTP] GET /trafficLightPole"));

    if (!g_poles || g_poleCount == 0) {
      server.send(500, "application/json", "{\"error\":\"no pole\"}");
      return;
    }

    String json = "{";
    for (size_t i = 0; i < g_poleCount && i < 4; ++i) {
      if (i > 0) json += ",";
      String key = "d" + String(i + 1);
      json += "\"" + key + "\":{";
      json += "\"straightGreen\":"; json += String(g_poles[i].straightGreen); json += ",";
      json += "\"straightYellow\":"; json += String(g_poles[i].straightYellow); json += ",";
      json += "\"straightRed\":"; json += String(g_poles[i].straightRed); json += ",";
      json += "\"leftGreen\":"; json += String(g_poles[i].leftGreen); json += ",";
      json += "\"leftYellow\":"; json += String(g_poles[i].leftYellow); json += ",";
      json += "\"leftRed\":"; json += String(g_poles[i].leftRed);
      json += "}";
    }
    json += "}";

    server.send(200, "application/json", json);
  });

  server.begin();
  Serial.println(F("[HTTP] WebServer started on port 80"));

  wsServer.begin();
  wsServer.onEvent([](uint8_t clientId, WStype_t type, uint8_t *payload, size_t length) {
    if (type == WStype_CONNECTED) {
      String status = buildStatusJson();
      wsServer.sendTXT(clientId, status);
    } else if (type == WStype_TEXT) {
      (void)payload;
      (void)length;
    }
  });
  Serial.println(F("[WS] WebSocket server started on port 81"));
}

void webApiSetTrafficLightPoles(TrafficLightPole *poles, size_t count)
{
  g_poles = poles;
  g_poleCount = count;
}

void webApiLoop()
{
  unsigned long now = millis();
  if ((long)(now - g_modbusTimestampNextMs) >= 0) {
    syncModbusTimestampOffsets();
    g_modbusTimestampNextMs = now + kModbusTimestampPeriodMs;
  }

  updateControlLoop();
  updatePolesFromState();
  updateStatusLed();
  wsServer.loop();

  if ((long)(now - g_wsLastMs) >= 0) {
    if (now - g_wsLastMs >= 1000) {
      g_wsLastMs = now;
      String status = buildStatusJson();
      wsServer.broadcastTXT(status);
    }
  }
  server.handleClient();
}
