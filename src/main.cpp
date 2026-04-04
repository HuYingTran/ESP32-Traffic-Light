#include <Arduino.h>

#include "TrafficController.h"
#include "WebApi.h"

// ==========================
// Cấu hình phần cứng
// ==========================

// Chân ESP32 nối với 74HC595
//  - SER (DS)      -> DATA_PIN
//  - SRCLK (SH_CP) -> CLOCK_PIN
//  - RCLK (ST_CP)  -> LATCH_PIN

const int DATA_PIN  = 23;  // chỉnh lại theo phần cứng
const int LATCH_PIN = 22;  // chỉnh lại theo phần cứng
const int CLOCK_PIN = 21;  // chỉnh lại theo phần cứng

// ==========================
// Tạo đối tượng toàn cục
// ==========================

TrafficController controller(DATA_PIN, LATCH_PIN, CLOCK_PIN);

void setup()
{
  Serial.begin(115200);
  delay(1000);
  Serial.println(F("[BOOT] ESP32 Traffic Light starting..."));

  controller.begin();
  Serial.println(F("[BOOT] TrafficController initialized"));

  webApiBegin(controller); // Khởi động WiFi + Web/API điều khiển
  Serial.println(F("[BOOT] Web API started"));
}

void loop()
{
  controller.update();      // Cập nhật pha theo thời gian (non-blocking)
  webApiLoop();             // Xử lý request từ web/app
}