#pragma once
// ESP32 내장 BLE 선언 / Native ESP32 BLE declarations.
// 지금은 사용하지 않습니다 (외장 BoT-nLE523 전용). MIRA_ENABLE_NATIVE_BLE가
// 0이면 SatelliteBle.cpp는 빈 함수만 제공합니다.
// Unused now (external module only); stubs while the macro is 0.
#include <ArduinoJson.h>
void startSatelliteBle();
void publishSatelliteBle(JsonDocument& frame);
void appendSatelliteBleStatus(JsonObject status);
