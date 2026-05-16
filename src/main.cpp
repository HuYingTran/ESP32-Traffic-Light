#include <Arduino.h>

#include "TrafficLightPole.h"
#include "WebApi.h"

// ==========================
// Tạo đối tượng toàn cục
// ==========================

TrafficLightPole poles[4] = {
  {0, 0, 0, 0, 0, 0},
  {0, 0, 0, 0, 0, 0},
  {0, 0, 0, 0, 0, 0},
  {0, 0, 0, 0, 0, 0}
};

void setup()
{
  Serial.begin(115200);
  delay(1000);
  Serial.println(F("[BOOT] ESP32 Traffic Light starting..."));

  webApiSetTrafficLightPoles(poles, 4);
  webApiBegin(); // Khởi động WiFi + Web/API điều khiển
  Serial.println(F("[BOOT] Web API started"));
}

void loop()
{
  webApiLoop();             // Xử lý request từ web/app
}