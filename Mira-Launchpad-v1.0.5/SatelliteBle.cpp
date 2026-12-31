// ESP32 내장 BLE 코드 / Native ESP32 BLE code.
// 지금은 사용하지 않습니다. 블루투스는 외장 모듈(BoT-nLE523)만 씁니다.
// MIRA_ENABLE_NATIVE_BLE가 0이면 이 파일 전체가 컴파일에서 빠집니다.
// Unused now: Bluetooth is external-module only. With the macro at 0
// this whole file compiles to empty stubs.
#include "BoardConfig.h"
#if MIRA_ENABLE_NATIVE_BLE
#include <Arduino.h>
#include <BLEDevice.h>
#include <BLEUtils.h>
#include <BLEServer.h>
#include <BLEScan.h>
#include <BLEClient.h>
#include <BLERemoteService.h>
#include <BLERemoteCharacteristic.h>
#include <freertos/semphr.h>
#include <cmath>
#include <cstring>
#include "BoardConfig.h"
#include "SatelliteBle.h"

namespace {
constexpr char SERVICE[] = "4bd86121-03ae-4c8d-b656-f09f39a52601";
constexpr char FRAME_UUID[] = "4bd86121-03ae-4c8d-b656-f09f39a52602";
constexpr int peerLimit = 2;
constexpr uint8_t version = 1;
constexpr uint8_t T = 1, H = 2, P = 4, V = 8, D = 16, C = 32, CAMERA = 64;
static_assert(sizeof(BLE_SATELLITE_NAME) >= 2 && sizeof(BLE_SATELLITE_NAME) <= 17,
              "BLE name must be 1-16 UTF-8 bytes");

// 17 bytes, fits in the default ATT MTU; ESP32 devices use little-endian integers.
struct __attribute__((packed)) WireSample {
  uint8_t version, flags;
  uint16_t sequence;
  int16_t temperature;
  uint16_t humidity, pressure, voltage, distance;
  uint8_t rgb[3];
};
static_assert(sizeof(WireSample) == 17, "Unexpected BLE frame size");

struct PeerStatus {
  char address[18], name[17];
  int rssi;
  bool connected, hasSample;
  uint32_t sampleMs;
  WireSample sample;
};
struct Link {
  BLEClient* client = nullptr;
  BLERemoteCharacteristic* remote = nullptr;
  PeerStatus state{};
};

BLECharacteristic* localFrame;
SemaphoreHandle_t statusMutex;
PeerStatus publicPeers[peerLimit]{};
bool collectorRunning;
class AdvertiseOnDisconnect : public BLEServerCallbacks {
  void onDisconnect(BLEServer*) override { BLEDevice::startAdvertising(); }
} advertiseOnDisconnect;

void publishStatus(Link links[]) {
  if (xSemaphoreTake(statusMutex, pdMS_TO_TICKS(30)) != pdTRUE) return;
  for (int i = 0; i < peerLimit; ++i) publicPeers[i] = links[i].state;
  xSemaphoreGive(statusMutex);
}
void collect(void*) {
  Link links[peerLimit]{};
  BLEScan* scan = BLEDevice::getScan();
  scan->setActiveScan(true);
  scan->setInterval(160);
  scan->setWindow(60);
  uint32_t lastScan = millis() - 8000;
  for (;;) {
    int freeSlot = -1;
    for (int i = 0; i < peerLimit; ++i) {
      Link& link = links[i];
      link.state.connected = link.client && link.client->isConnected() && link.remote;
      if (!link.state.connected) {
        if ((!link.client || !link.client->isConnected()) && freeSlot < 0) freeSlot = i;
        continue;
      }
      const std::string value = link.remote->readValue();
      if (value.size() != sizeof(WireSample)) continue;
      WireSample next;
      memcpy(&next, value.data(), sizeof(next));
      if (next.version != version) continue;
      if (!link.state.hasSample || link.state.sample.sequence != next.sequence) {
        link.state.sample = next;
        link.state.sampleMs = millis();
        link.state.hasSample = true;
      }
    }
    publishStatus(links);
    if (freeSlot >= 0 && millis() - lastScan >= 8000) {
      // At most one new connection per brief scan. Only our telemetry service is eligible.
      BLEScanResults found = scan->start(1);
      for (int i = 0; i < found.getCount(); ++i) {
        auto device = found.getDevice(i);
        if (!device.isAdvertisingService(BLEUUID(SERVICE))) continue;
        const std::string address = device.getAddress().toString();
        bool known = false;
        for (int j = 0; j < peerLimit; ++j)
          if (links[j].state.connected && address == links[j].state.address) known = true;
        if (known) continue;
        auto& link = links[freeSlot];
        link.state = {};
        link.remote = nullptr;
        snprintf(link.state.address, sizeof(link.state.address), "%s", address.c_str());
        snprintf(link.state.name, sizeof(link.state.name), "%s", device.haveName() ? device.getName().c_str() : "MIRA peer");
        link.state.rssi = device.getRSSI();
        publishStatus(links);
        if (!link.client) link.client = BLEDevice::createClient();
        if (link.client && link.client->connect(&device)) {
          auto* service = link.client->getService(SERVICE);
          link.remote = service ? service->getCharacteristic(BLEUUID(FRAME_UUID)) : nullptr;
          if (!link.remote || !link.remote->canRead()) {
            link.remote = nullptr;
            link.client->disconnect();
          }
        }
        break;
      }
      scan->clearResults();
      lastScan = millis();
    }
    vTaskDelay(pdMS_TO_TICKS(1200));
  }
}

bool scaled(JsonVariantConst value, float factor, float min, float max, long& result) {
  if (value.isNull() || !value.is<float>()) return false;
  const float n = value.as<float>() * factor;
  if (!isfinite(n) || n < min || n > max) return false;
  result = std::lround(n);
  return true;
}
}

void startSatelliteBle() {
  if (!ENABLE_NATIVE_BLE) return;
  statusMutex = xSemaphoreCreateMutex();
  if (!statusMutex) return;
  BLEDevice::init(BLE_SATELLITE_NAME);
  auto* server = BLEDevice::createServer();
  server->setCallbacks(&advertiseOnDisconnect);
  auto* service = server->createService(SERVICE);
  localFrame = service->createCharacteristic(FRAME_UUID, BLECharacteristic::PROPERTY_READ);
  service->start();
  auto* advertising = BLEDevice::getAdvertising();
  BLEAdvertisementData advertisement, scanResponse;
  advertisement.setFlags(0x06);
  advertisement.setCompleteServices(BLEUUID(SERVICE));
  scanResponse.setName(BLE_SATELLITE_NAME);
  advertising->setAdvertisementData(advertisement);
  advertising->setScanResponseData(scanResponse);
  advertising->setScanResponse(true);
  advertising->start();
  if (BLE_COLLECT_PEERS)
    collectorRunning = xTaskCreate(collect, "mira-ble", 6144, nullptr, 1, nullptr) == pdPASS;
  Serial.printf("BLE advertising: %s; collector=%s\n", BLE_SATELLITE_NAME, collectorRunning ? "on" : "off");
}

void publishSatelliteBle(JsonDocument& doc) {
  if (!localFrame) return;
  WireSample frame{};
  frame.version = version;
  frame.sequence = doc["sequence"].as<uint32_t>();
  long n;
  if (scaled(doc["environment"]["temperature_c"],100,-32768,32767,n)) {frame.temperature=n;frame.flags|=T;}
  if (scaled(doc["environment"]["humidity_pct"],100,0,10000,n)) {frame.humidity=n;frame.flags|=H;}
  if (scaled(doc["environment"]["pressure_hpa"],10,0,65535,n)) {frame.pressure=n;frame.flags|=P;}
  if (scaled(doc["power"]["battery_v"],1000,0,65535,n)) {frame.voltage=n;frame.flags|=V;}
  if (scaled(doc["front_distance_mm"],1,0,65535,n)) {frame.distance=n;frame.flags|=D;}
  const auto rgb=doc["color"]["preview_rgb"].as<JsonArrayConst>();
  if (rgb.size()==3) {
    for (int i=0;i<3;++i) frame.rgb[i]=rgb[i].as<uint8_t>();
    frame.flags|=C;
  }
  if (doc["camera_ready"].as<bool>()) frame.flags|=CAMERA;
  localFrame->setValue(reinterpret_cast<uint8_t*>(&frame),sizeof(frame));
}

void appendSatelliteBleStatus(JsonObject status) {
  status["enabled"] = localFrame != nullptr;
  status["name"] = BLE_SATELLITE_NAME;
  status["collector"] = collectorRunning;
  auto peers = status["peers"].to<JsonArray>();
  if (!statusMutex) return;
  PeerStatus copy[peerLimit];
  if (xSemaphoreTake(statusMutex, pdMS_TO_TICKS(15)) != pdTRUE) return;
  memcpy(copy,publicPeers,sizeof(copy));
  xSemaphoreGive(statusMutex);
  for (auto& peer : copy) {
    if (!peer.address[0]) continue;
    auto item=peers.add<JsonObject>();
    item["address"]=peer.address; item["name"]=peer.name;
    item["connected"]=peer.connected;
    item["rssi_at_scan"]=peer.rssi;
    if (!peer.hasSample) continue;
    item["age_ms"]=millis()-peer.sampleMs;
    auto data=item["telemetry"].to<JsonObject>();
    const auto& frame=peer.sample;
    data["sequence"]=frame.sequence;
    if (frame.flags&T) data["temperature_c"]=frame.temperature/100.f;
    if (frame.flags&H) data["humidity_pct"]=frame.humidity/100.f;
    if (frame.flags&P) data["pressure_hpa"]=frame.pressure/10.f;
    if (frame.flags&V) data["battery_v"]=frame.voltage/1000.f;
    if (frame.flags&D) data["distance_mm"]=frame.distance;
    if (frame.flags&C) {
      auto rgb=data["rgb"].to<JsonArray>();
      for (auto channel:frame.rgb) rgb.add(channel);
    }
    data["camera_ready"]=bool(frame.flags&CAMERA);
  }
}

#else
// 내장 BLE를 끈 상태의 빈 함수들 / Empty stubs while native BLE is off.
#include "SatelliteBle.h"
void startSatelliteBle() {}
void publishSatelliteBle(JsonDocument&) {}
void appendSatelliteBleStatus(JsonObject) {}
#endif
