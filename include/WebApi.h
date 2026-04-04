#pragma once

#include <Arduino.h>

#include "TrafficController.h"

// Khởi tạo WiFi và WebServer, đăng ký các API điều khiển
void webApiBegin(TrafficController &controller);

// Gọi thường xuyên trong loop() để xử lý request
void webApiLoop();
