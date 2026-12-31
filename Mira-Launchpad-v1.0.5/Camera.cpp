// Separate translation unit: ESP camera and Adafruit Unified Sensor both define sensor_t.
#include <Arduino.h>
#include <WebServer.h>
#include <Wire.h>
#include <esp_camera.h>
#include <sdkconfig.h>
#include "Camera.h"
#include "BoardConfig.h"

static_assert(CONFIG_SCCB_HARDWARE_I2C_PORT1 == 1,
              "Camera SCCB needs controller 1 with the sensor bus on controller 0.");
static_assert(CAMERA_SCCB_SDA != I2C_SDA && CAMERA_SCCB_SDA != I2C_SCL &&
              CAMERA_SCCB_SCL != I2C_SDA && CAMERA_SCCB_SCL != I2C_SCL,
              "Camera SCCB and sensor I2C pins must be distinct.");

namespace {
struct CameraTiming { uint32_t xclkHz, sccbHz; };
constexpr CameraTiming timings[] = {
  {20000000, 50000}, {20000000, 25000}, {10000000, 25000}, {20000000, 10000},
  {20000000, 100000}
};
const char* detectedModel = nullptr;

camera_config_t cameraConfig(uint32_t xclkHz) {
  camera_config_t config{};
  // AI Thinker ESP32-CAM pin map. Wire1 configures SCCB separately.
  config.pin_pwdn = 32;
  config.pin_reset = -1;
  config.pin_xclk = 0;
  config.pin_sccb_sda = -1;
  config.pin_sccb_scl = -1;
  config.sccb_i2c_port = 1;
  config.pin_d7 = 35; config.pin_d6 = 34; config.pin_d5 = 39; config.pin_d4 = 36;
  config.pin_d3 = 21; config.pin_d2 = 19; config.pin_d1 = 18; config.pin_d0 = 5;
  config.pin_vsync = 25; config.pin_href = 23; config.pin_pclk = 22;
  config.xclk_freq_hz = xclkHz;
  config.ledc_timer = LEDC_TIMER_0;
  config.ledc_channel = LEDC_CHANNEL_0;
  config.pixel_format = PIXFORMAT_JPEG;
  config.frame_size = FRAMESIZE_QVGA;
  config.jpeg_quality = 15;
  config.fb_count = 1;
  config.fb_location = psramFound() ? CAMERA_FB_IN_PSRAM : CAMERA_FB_IN_DRAM;
  config.grab_mode = CAMERA_GRAB_WHEN_EMPTY;
  return config;
}
}

const char* cameraModel() { return detectedModel; }

bool startCamera() {
  if (!ENABLE_CAMERA) {
    Serial.println("Camera: disabled in BoardConfig.h");
    return false;
  }
  pinMode(32, OUTPUT);
  for (const auto timing : timings) {
    digitalWrite(32, HIGH);
    delay(100);
    Serial.printf("Camera: SCCB1 SDA=%d SCL=%d, SCCB=%lu Hz, XCLK=%lu Hz\n",
                  CAMERA_SCCB_SDA, CAMERA_SCCB_SCL,
                  static_cast<unsigned long>(timing.sccbHz),
                  static_cast<unsigned long>(timing.xclkHz));
    if (!Wire1.begin(CAMERA_SCCB_SDA, CAMERA_SCCB_SCL, timing.sccbHz)) {
      Serial.println("Camera SCCB controller start failed");
      break;
    }
    const camera_config_t config = cameraConfig(timing.xclkHz);
    const esp_err_t result = esp_camera_init(&config);
    if (result != ESP_OK) {
      Serial.printf("Camera init failed: %s (0x%08lX)\n", esp_err_to_name(result),
                    static_cast<unsigned long>(uint32_t(result)));
      Wire1.end();
      continue;
    }

    sensor_t* sensor = esp_camera_sensor_get();
    const unsigned pid = sensor ? sensor->id.PID : 0;
    detectedModel = pid == OV3660_PID ? "OV3660" : pid == OV2640_PID ? "OV2640" : nullptr;
    if (!detectedModel) {
      Serial.printf("Camera sensor PID 0x%04X unsupported\n", pid);
      esp_camera_deinit();
      Wire1.end();
      break;
    }
    if (ROTATE_CAMERA_180) {
      sensor->set_hmirror(sensor, 1);
      sensor->set_vflip(sensor, 1);
    }
    Serial.printf("Camera ready: %s PID 0x%04X\n", detectedModel, pid);
    return true;
  }
  digitalWrite(32, HIGH);
  Serial.println("Camera unavailable; the sensor bus is independent.");
  return false;
}

namespace {
bool verifiedJpeg(const camera_fb_t* frame) {
  return frame && frame->format == PIXFORMAT_JPEG && frame->buf && frame->len >= 4 &&
         frame->buf[0] == 0xff && frame->buf[1] == 0xd8 &&
         frame->buf[frame->len - 2] == 0xff && frame->buf[frame->len - 1] == 0xd9;
}

void logJpeg(const char* source, const camera_fb_t* frame) {
  Serial.printf("CAM JPEG %s: %u x %u, %u bytes\n", source, unsigned(frame->width),
                unsigned(frame->height), unsigned(frame->len));
}
}

bool testCameraJpeg() {
  camera_fb_t* frame = esp_camera_fb_get();
  const bool valid = verifiedJpeg(frame);
  if (valid) logJpeg("USB check", frame);
  else Serial.println("CAM JPEG USB check: invalid or missing frame");
  if (frame) esp_camera_fb_return(frame);
  return valid;
}

bool sendCameraJpeg(WebServer& http, int tokensRemaining, int tokensTotal) {
  camera_fb_t* frame = esp_camera_fb_get();
  const bool valid = verifiedJpeg(frame);
  if (valid) {
    // 헤더는 사진 본문보다 먼저 보내야 합니다. / Headers go before the body.
    http.sendHeader("X-Camera-Tokens-Remaining", String(tokensRemaining));
    http.sendHeader("X-Camera-Tokens-Total", String(tokensTotal));
    http.send_P(200, PSTR("image/jpeg"), reinterpret_cast<const char*>(frame->buf), frame->len);
    logJpeg("HTTP response", frame);
  } else {
    http.send(503, "text/plain", "Capture failed");
    Serial.println("CAM JPEG HTTP: invalid or missing frame");
  }
  if (frame) esp_camera_fb_return(frame);
  return valid;
}
