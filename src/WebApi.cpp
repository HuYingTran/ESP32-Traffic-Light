#include <Arduino.h>
#include <WiFi.h>
#include <WebServer.h>
#include <FS.h>
#include <SPIFFS.h>

#include "WebApi.h"

// Cấu hình WiFi (thay bằng SSID/PASSWORD thực tế)
static const char *WIFI_SSID = "Eup B48-2";
static const char *WIFI_PASS = "0700253609";

static WebServer server(80);
static TrafficController *g_controller = nullptr;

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

// Khai báo trước để dùng trong các hàm phía trên
static void saveConfig();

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
  f.close();

  Serial.println(F("[CFG] Saved /config.txt"));
}

// Chuyển enum sang chuỗi để giám sát
static const char *phaseToString(PhaseState phase)
{
  switch (phase) {
    case PhaseState::A_GREEN:        return "A_GREEN";
    case PhaseState::A_YELLOW:       return "A_YELLOW";
    case PhaseState::ALL_RED_A_TO_B: return "ALL_RED_A_TO_B";
    case PhaseState::B_GREEN:        return "B_GREEN";
    case PhaseState::B_YELLOW:       return "B_YELLOW";
    case PhaseState::ALL_RED_B_TO_A: return "ALL_RED_B_TO_A";
  }
  return "UNKNOWN";
}

static const char *profileToString(ProfileId id)
{
  switch (id) {
    case ProfileId::NORMAL: return "NORMAL";
    case ProfileId::PEAK:   return "PEAK";
    case ProfileId::NIGHT:  return "NIGHT";
  }
  return "UNKNOWN";
}

static const char *directionToString(Direction dir)
{
  switch (dir) {
    case Direction::A: return "A";
    case Direction::B: return "B";
  }
  return "UNKNOWN";
}

void webApiBegin(TrafficController &controller)
{
  g_controller = &controller;

  // Khởi động SPIFFS để đọc file HTML giao diện
  if (!SPIFFS.begin(true)) {
    Serial.println(F("[SPIFFS] Mount failed"));
  } else {
    Serial.println(F("[SPIFFS] Mounted OK"));
  }

  // Đọc cấu hình (nếu có) từ SPIFFS
  loadConfig();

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
    if (!g_controller) {
      server.send(500, "text/plain", "no controller");
      return;
    }

    File file = SPIFFS.open("/index.html", "r");
    if (!file) {
      server.send(500, "text/plain", "index.html not found in SPIFFS");
      return;
    }
    server.streamFile(file, "text/html");
    file.close();
  });

  // /status: JSON chứa profile, pha hiện tại, thời gian còn lại
  server.on("/status", []() {
    Serial.println(F("[HTTP] GET /status"));
    if (!g_controller) {
      server.send(500, "application/json", "{\"error\":\"no controller\"}");
      return;
    }

    PhaseState phase = g_controller->getPhaseState();
    unsigned long remaining = g_controller->getPhaseRemainingMs();
    ProfileId profile = g_controller->getProfile();
    Direction dir = g_controller->getPreferredDirection();

    String json = "{";
    json += "\"phase\":\""; json += phaseToString(phase); json += "\",";
    json += "\"remainingMs\":"; json += String(remaining); json += ",";
    json += "\"profile\":\""; json += profileToString(profile); json += "\",";
    json += "\"preferredDirection\":\""; json += directionToString(dir); json += "\"";
    json += "}";

    server.send(200, "application/json", json);
  });

  // /setProfile?id=0|1|2
  server.on("/setProfile", []() {
    Serial.println(F("[HTTP] GET /setProfile"));
    if (!g_controller) {
      server.send(500, "text/plain", "no controller");
      return;
    }
    if (!server.hasArg("id")) {
      server.send(400, "text/plain", "missing id");
      return;
    }
    int id = server.arg("id").toInt();
    if (id < 0 || id > 2) {
      server.send(400, "text/plain", "id must be 0,1,2");
      return;
    }
    g_controller->setProfile(static_cast<ProfileId>(id));
    server.send(200, "text/plain", "OK");
  });

  // /extendGreen?ms=3000  -> kéo dài pha xanh hiện tại
  server.on("/extendGreen", []() {
    Serial.println(F("[HTTP] GET /extendGreen"));
    if (!g_controller) {
      server.send(500, "text/plain", "no controller");
      return;
    }
    if (!server.hasArg("ms")) {
      server.send(400, "text/plain", "missing ms");
      return;
    }
    unsigned long ms = server.arg("ms").toInt();
    bool ok = g_controller->extendCurrentGreen(ms);
    server.send(200, "text/plain", ok ? "OK" : "NOT_GREEN_PHASE");
  });

  // /manualOpen?group=0&color=G&R&Y&ms=5000
  server.on("/manualOpen", []() {
    Serial.println(F("[HTTP] GET /manualOpen"));
    if (!g_controller) {
      server.send(500, "text/plain", "no controller");
      return;
    }
    if (!server.hasArg("group") || !server.hasArg("color") || !server.hasArg("ms")) {
      server.send(400, "text/plain", "missing params");
      return;
    }
    int group = server.arg("group").toInt();
    String colorStr = server.arg("color");
    unsigned long ms = server.arg("ms").toInt();

    LightColor color = LightColor::RED;
    if (colorStr == "G") color = LightColor::GREEN;
    else if (colorStr == "Y") color = LightColor::YELLOW;

    bool ok = g_controller->manualOpenGroup(static_cast<uint8_t>(group), color, ms);
    server.send(200, "text/plain", ok ? "OK" : "INVALID");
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

  server.begin();
  Serial.println(F("[HTTP] WebServer started on port 80"));
}

void webApiLoop()
{
  server.handleClient();
}
