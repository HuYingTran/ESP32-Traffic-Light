#include <Arduino.h>
#include <WiFi.h>
#include <WebServer.h>
#include <WebSocketsServer.h>
#include <FS.h>
#include <SPIFFS.h>
#include <ModbusMaster.h>

#include "WebApi.h"

// Cấu hình WiFi (thay bằng SSID/PASSWORD thực tế)
static const char *WIFI_SSID = "Eup B48-2";
static const char *WIFI_PASS = "0700253609";

static WebServer server(80);
static WebSocketsServer wsServer(81);
static TrafficLightPole *g_poles = nullptr;
static size_t g_poleCount = 0;
static unsigned long g_wsLastMs = 0;

static const uint8_t kModbusSlaveIds[] = {1, 2, 3, 4};
static const size_t kModbusSlaveCount = sizeof(kModbusSlaveIds) / sizeof(kModbusSlaveIds[0]);
static const uint16_t kModbusStartReg = 0x0000;
static const uint32_t kModbusBaud = 9600;
static const int kModbusRxPin = 16;
static const int kModbusTxPin = 17;
static HardwareSerial ModbusSerial(1);
static ModbusMaster g_modbus;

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

// Khai báo trước để dùng trong các hàm phía trên
static void saveConfig();
static void buildPoleTimingRegs(bool groupA, uint16_t regs[6]);
static bool syncModbusTiming(String &message);

static const char *modeToString(ControlMode mode)
{
  switch (mode) {
    case ControlMode::AUTO:   return "AUTO";
    case ControlMode::MANUAL: return "MANUAL";
    case ControlMode::NIGHT:  return "NIGHT";
  }
  return "UNKNOWN";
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

static void buildPoleTimingRegs(bool groupA, uint16_t regs[6])
{
  unsigned long straightGreen = groupA ? g_timing.aGreen : g_timing.bGreen;
  unsigned long straightYellow = groupA ? g_timing.aYellow : g_timing.bYellow;
  unsigned long leftGreen = groupA ? g_timing.aLeftGreen : g_timing.bLeftGreen;
  unsigned long leftYellow = groupA ? g_timing.aLeftYellow : g_timing.bLeftYellow;

  unsigned long straightRed = groupA
    ? (g_timing.aLeftGreen + g_timing.aLeftYellow + g_timing.bGreen + g_timing.bYellow + g_timing.bLeftGreen + g_timing.bLeftYellow)
    : (g_timing.bLeftGreen + g_timing.bLeftYellow + g_timing.aGreen + g_timing.aYellow + g_timing.aLeftGreen + g_timing.aLeftYellow);

  unsigned long leftRed = groupA
    ? (g_timing.aGreen + g_timing.aYellow + g_timing.bGreen + g_timing.bYellow + g_timing.bLeftGreen + g_timing.bLeftYellow)
    : (g_timing.bGreen + g_timing.bYellow + g_timing.aGreen + g_timing.aYellow + g_timing.aLeftGreen + g_timing.aLeftYellow);

  // Order: straightGreen, straightYellow, straightRed, leftGreen, leftYellow, leftRed (seconds)
  regs[0] = toSecondsClamped(straightGreen);
  regs[1] = toSecondsClamped(straightYellow);
  regs[2] = toSecondsClamped(straightRed);
  regs[3] = toSecondsClamped(leftGreen);
  regs[4] = toSecondsClamped(leftYellow);
  regs[5] = toSecondsClamped(leftRed);
}

static bool syncModbusTiming(String &message)
{
  String failed;
  uint16_t regs[6];

  for (size_t i = 0; i < kModbusSlaveCount; ++i) {
    bool groupA = (i < 2);
    buildPoleTimingRegs(groupA, regs);
    g_modbus.begin(kModbusSlaveIds[i], ModbusSerial);
    g_modbus.clearTransmitBuffer();
    for (uint8_t r = 0; r < 6; ++r) {
      g_modbus.setTransmitBuffer(r, regs[r]);
    }
    uint8_t result = g_modbus.writeMultipleRegisters(kModbusStartReg, 6);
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

  if (!SPIFFS.exists("/config.txt")) {
    Serial.println(F("[CFG] /config.txt not found, using defaults"));
    return;
  }

  File f = SPIFFS.open("/config.txt", "r");
  if (!f) {
    Serial.println(F("[CFG] Failed to open /config.txt"));
    return;
  }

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
  }
  f.close();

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
  f.close();

  Serial.println(F("[CFG] Saved /config.txt"));
}

void webApiBegin()
{
  setMode(ControlMode::AUTO);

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

    // Đợi kết nối WiFi (đơn giản)
    while (WiFi.status() != WL_CONNECTED) {
      delay(500);
      Serial.print('.');
    }

    Serial.println();
    Serial.print(F("[WiFi] Connected, IP: "));
    Serial.println(WiFi.localIP());

    // Ghi nhận SSID đã kết nối thành công
    addKnownWifi(WiFi.SSID());
  } else {
    Serial.println(F("[WiFi] netMode=sim_only, bỏ qua kết nối WiFi (dùng cho SIM 4G ngoài)"));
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

  // /syncModbus: đồng bộ timing sang 4 slave Modbus RTU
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
  updateControlLoop();
  updatePolesFromState();
  wsServer.loop();

  unsigned long now = millis();
  if ((long)(now - g_wsLastMs) >= 0) {
    if (now - g_wsLastMs >= 1000) {
      g_wsLastMs = now;
      String status = buildStatusJson();
      wsServer.broadcastTXT(status);
    }
  }
  server.handleClient();
}
