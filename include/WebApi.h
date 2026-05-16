#pragma once

#include <Arduino.h>

#include "TrafficLightPole.h"

// Khởi tạo WiFi và WebServer, đăng ký các API điều khiển
void webApiBegin();

// Cung cấp dữ liệu cột đèn để API đọc
void webApiSetTrafficLightPoles(TrafficLightPole *poles, size_t count);

// Gọi thường xuyên trong loop() để xử lý request
void webApiLoop();
