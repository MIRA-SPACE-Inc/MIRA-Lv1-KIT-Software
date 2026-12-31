#include <Arduino.h>
#include <WiFi.h>
#include <HTTPClient.h>
#include <ArduinoJson.h>
#include <atomic>
#include "BoardConfig.h"
#include "DashboardProbe.h"

namespace {
std::atomic<uint32_t> probing{0};

bool fetchPage(const String& origin) {
  WiFiClient client;
  HTTPClient request;
  request.setConnectTimeout(1800);
  request.setTimeout(2400);
  if (!request.begin(client, origin + "/launchpad/")) return false;
  const char* headers[] = {"Content-Type", "Content-Encoding"};
  request.collectHeaders(headers, 2);
  const int status = request.GET();
  const int size = request.getSize();
  const bool ok = status == 200 && size > 0 &&
    request.header("Content-Type").startsWith("text/html") &&
    request.header("Content-Encoding") == "gzip";
  Serial.printf("DASHBOARD HTTP page: status=%d bytes=%d verified=%s\n", status, size, ok ? "yes" : "no");
  request.end();
  return ok;
}

bool fetchTelemetry(const String& origin) {
  WiFiClient client;
  HTTPClient request;
  request.setConnectTimeout(1800);
  request.setTimeout(3000);
  if (!request.begin(client, origin + "/api/v1/telemetry")) return false;
  request.setAuthorization(HTTP_USER, HTTP_PASSWORD);
  const int status = request.GET();
  JsonDocument sample;
  const bool valid = status == 200 && request.getSize() > 0 && request.getSize() < 8000 &&
    !deserializeJson(sample, request.getString()) && sample["sensor_bus_ready"] == true &&
    sample["camera_ready"] == true && sample["environment"]["temperature_c"].is<float>();
  Serial.printf("DASHBOARD HTTP telemetry: status=%d sequence=%lu sensor_and_cam=%s\n", status,
                static_cast<unsigned long>(sample["sequence"] | 0UL), valid ? "yes" : "no");
  request.end();
  return valid;
}

bool fetchJpeg(const String& origin) {
  WiFiClient client;
  HTTPClient request;
  request.setConnectTimeout(1800);
  request.setTimeout(7000);
  if (!request.begin(client, origin + "/api/v1/photo")) return false;
  request.setAuthorization(HTTP_USER, HTTP_PASSWORD);
  const char* headers[] = {"Content-Type"};
  request.collectHeaders(headers, 1);
  const int status = request.GET();
  const int size = request.getSize();
  bool valid = status == 200 && size >= 4 && size <= 160000 &&
    request.header("Content-Type").startsWith("image/jpeg");
  uint8_t buffer[384], first[2]{}, last[2]{};
  size_t received = 0;
  while (valid && received < size_t(size)) {
    const size_t left = size_t(size) - received;
    const size_t length = left < sizeof(buffer) ? left : sizeof(buffer);
    const size_t bytes = request.getStream().readBytes(buffer, length);
    if (!bytes) { valid = false; break; }
    for (size_t i = 0; i < bytes; ++i) {
      if (received < 2) first[received] = buffer[i];
      last[0] = last[1];
      last[1] = buffer[i];
      ++received;
    }
  }
  valid = valid && received == size_t(size) && first[0] == 0xff && first[1] == 0xd8 &&
    last[0] == 0xff && last[1] == 0xd9;
  Serial.printf("DASHBOARD HTTP photo: status=%d bytes=%u JPEG=%s\n", status,
                unsigned(received), valid ? "yes" : "no");
  request.end();
  return valid;
}

void probeTask(void*) {
  const String origin = "http://" + WiFi.softAPIP().toString();
  if (fetchPage(origin)) {
    const bool sensors = fetchTelemetry(origin);
    const bool photo = fetchJpeg(origin);
    Serial.printf("DASHBOARD HTTP CHECK: %s\n", sensors && photo ? "PASS" : "FAIL");
  } else Serial.println("DASHBOARD HTTP CHECK: page failed");
  probing.store(0);
  vTaskDelete(nullptr);
}
}

void testDashboardHttp() {
  if (probing.exchange(1)) return;
  if (xTaskCreate(probeTask, "mira-http-test", 5120, nullptr, 1, nullptr) != pdPASS) {
    probing.store(0);
    Serial.println("DASHBOARD HTTP CHECK: could not start probe task");
  }
}
