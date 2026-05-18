#include <Arduino.h>
#include <WiFi.h>
#include <HTTPClient.h>
#include <ArduinoJson.h>
#include "WebApi.h"

// Địa chỉ server trung tâm, có thể cho vào config
const char *REMOTE_SERVER_URL = "http://your-central-server/api/esp32-config";

void fetchRemoteConfig() {
  if (WiFi.status() != WL_CONNECTED) return;
  HTTPClient http;
  http.begin(REMOTE_SERVER_URL);
  int code = http.GET();
  if (code == 200) {
    String payload = http.getString();
    StaticJsonDocument<2048> doc;
    DeserializationError err = deserializeJson(doc, payload);
    if (!err) {
      // Lấy thông số timing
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
        g_poleTiming[i].leftEnabled = item.containsKey("leftEnabled") ? (item["leftEnabled"] != 0) : g_poleTiming[i].leftEnabled;
      }
      // Lấy thông số điều khiển đèn
      if (doc.containsKey("mode")) {
        String mode = doc["mode"].as<String>();
        if (mode == "AUTO") g_mode = ControlMode::AUTO;
        else if (mode == "MANUAL") g_mode = ControlMode::MANUAL;
        else if (mode == "NIGHT") g_mode = ControlMode::NIGHT;
      }
      // Lấy thông số bản đồ (nếu có)
      if (doc.containsKey("map")) {
        JsonObject map = doc["map"];
        g_config.intersectionName = map["name"] | g_config.intersectionName;
        g_config.lat = map["lat"] | g_config.lat;
        g_config.lon = map["lon"] | g_config.lon;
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
