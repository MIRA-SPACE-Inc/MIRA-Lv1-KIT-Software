#include <WiFi.h>
#include <AsyncTCP.h>
#include <ESPAsyncWebServer.h>
#include <ArduinoJson.h>
#include "esp_camera.h"
#include <SPIFFS.h>
#include <FS.h>
#include <MadgwickAHRS.h>
#include <math.h>
#include <Preferences.h>
#include <stdlib.h>

// =====================================================
// NVS Config
// =====================================================
Preferences prefs;

struct Config {
  String ssid;
  String pass;
  String auth_user;
  String auth_pass;
  String device_id;
} cfg;

void loadConfig() {
  prefs.begin("mira-kit", true);
  cfg.ssid      = prefs.getString("ssid", "");
  cfg.pass      = prefs.getString("pass", "");
  cfg.auth_user = prefs.getString("user", "");
  cfg.auth_pass = prefs.getString("apass", "");
  cfg.device_id = prefs.getString("devid", "");
  prefs.end();

  if (cfg.auth_user.isEmpty()) cfg.auth_user = "MIRA";
  if (cfg.auth_pass.isEmpty()) cfg.auth_pass = "124512412";
  if (cfg.device_id.isEmpty()) cfg.device_id = "MIRA-Launchpad";
}

void saveConfig() {
  prefs.begin("mira-kit", false);
  prefs.putString("ssid",  cfg.ssid);
  prefs.putString("pass",  cfg.pass);
  prefs.putString("user",  cfg.auth_user);
  prefs.putString("apass", cfg.auth_pass);
  prefs.putString("devid", cfg.device_id);
  prefs.end();
}

// =====================================================
// UART to UNO
// =====================================================
HardwareSerial mySerial(2); // RX=GPIO14, TX=GPIO13

// =====================================================
// Camera Pins (AI Thinker ESP32-CAM)
// =====================================================
#define PWDN_GPIO_NUM   32
#define RESET_GPIO_NUM  -1
#define XCLK_GPIO_NUM    0
#define SIOD_GPIO_NUM   26
#define SIOC_GPIO_NUM   27
#define Y9_GPIO_NUM     35
#define Y8_GPIO_NUM     34
#define Y7_GPIO_NUM     39
#define Y6_GPIO_NUM     36
#define Y5_GPIO_NUM     21
#define Y4_GPIO_NUM     19
#define Y3_GPIO_NUM     18
#define Y2_GPIO_NUM      5
#define VSYNC_GPIO_NUM  25
#define HREF_GPIO_NUM   23
#define PCLK_GPIO_NUM   22
#define FLASH_GPIO       4

AsyncWebServer server(80);

// =====================================================
// Telemetry Buffer / CSV
// =====================================================
struct SensorData {
  String year, month, day, hour, minute, second;
  String ax, ay, az, gx, gy, gz;
  String mx, my, mz;
  String temp, pressure, altitude, humidity;
  String battRaw, lightRaw;
  String r, p, y;
  String qw, qx, qy, qz;
} dataBuf;

String csvData =
  "year,month,day,hour,minute,second,"
  "ax,ay,az,gx,gy,gz,mx,my,mz,"
  "temp,pressure,altitude,humidity,battRaw,lightRaw,"
  "r,p,y,qw,qx,qy,qz\n";

const size_t CSV_MAX_LEN = 60000;

// =====================================================
// AHRS
// =====================================================
Madgwick ahrs;
unsigned long lastAhrsMs = 0;

bool gyroCalibrated = false;
uint16_t calibCount = 0;
const uint16_t CALIB_SAMPLES = 200;

float gBiasX = 0, gBiasY = 0, gBiasZ = 0;

bool  magCalEnabled = false;
float magOffsetX = 0, magOffsetY = 0, magOffsetZ = 0;
float magScaleX  = 1, magScaleY  = 1, magScaleZ  = 1;

// =====================================================
// Utils
// =====================================================
static inline float s2f(const String& s) {
  char* endp;
  return strtof(s.c_str(), &endp);
}

uint8_t checksum8(const String& s) {
  uint8_t c = 0;
  for (size_t i = 0; i < s.length(); i++) {
    c ^= (uint8_t)s[i];
  }
  return c;
}

String toHex2(uint8_t v) {
  const char* h = "0123456789ABCDEF";
  String out;
  out += h[(v >> 4) & 0x0F];
  out += h[v & 0x0F];
  return out;
}

int hex2i(char c) {
  if (c >= '0' && c <= '9') return c - '0';
  if (c >= 'A' && c <= 'F') return c - 'A' + 10;
  if (c >= 'a' && c <= 'f') return c - 'a' + 10;
  return 0;
}

bool verifyFrame(const String& line, String& body) {
  int star = line.lastIndexOf('*');
  if (star < 0 || star + 2 >= (int)line.length()) return false;

  body = line.substring(0, star);
  String hx = line.substring(star + 1);
  if (hx.length() < 2) return false;

  uint8_t want = (hex2i(hx[0]) << 4) | hex2i(hx[1]);
  return checksum8(body) == want;
}

void sendFramedToUNO(const String& body) {
  uint8_t cs = checksum8(body);

  mySerial.print(body);
  mySerial.print('*');
  mySerial.print(toHex2(cs));
  mySerial.print('\r');

  Serial.print("[ESP32->UNO] ");
  Serial.print(body);
  Serial.print('*');
  Serial.println(toHex2(cs));
}

void sendIpToUNO(const IPAddress& ip) {
  sendFramedToUNO("IP!" + ip.toString());
}

void sendMsgToUNO(const String& msg) {
  sendFramedToUNO("MSG!" + msg);
}

void sendCmdToUNO(const String& cmd) {
  sendFramedToUNO("CMD!" + cmd);
}

// =====================================================
// CORS / Auth
// =====================================================
void addCORS(AsyncWebServerResponse* res) {
  res->addHeader("Access-Control-Allow-Origin", "*");
  res->addHeader("Access-Control-Allow-Methods", "GET,POST,OPTIONS");
  res->addHeader("Access-Control-Allow-Headers", "Authorization,Content-Type");
  res->addHeader("Access-Control-Allow-Private-Network", "true");
}

bool isAuthorized(AsyncWebServerRequest* req) {
  if (!req->authenticate(cfg.auth_user.c_str(), cfg.auth_pass.c_str())) {
    req->requestAuthentication();
    return false;
  }
  return true;
}

void handleOptions(AsyncWebServerRequest* req) {
  AsyncWebServerResponse* res = req->beginResponse(204);
  addCORS(res);
  req->send(res);
}

// =====================================================
// Camera
// =====================================================
bool initCamera() {
  camera_config_t cfgCam;
  cfgCam.ledc_channel = LEDC_CHANNEL_0;
  cfgCam.ledc_timer   = LEDC_TIMER_0;
  cfgCam.pin_d0       = Y2_GPIO_NUM;
  cfgCam.pin_d1       = Y3_GPIO_NUM;
  cfgCam.pin_d2       = Y4_GPIO_NUM;
  cfgCam.pin_d3       = Y5_GPIO_NUM;
  cfgCam.pin_d4       = Y6_GPIO_NUM;
  cfgCam.pin_d5       = Y7_GPIO_NUM;
  cfgCam.pin_d6       = Y8_GPIO_NUM;
  cfgCam.pin_d7       = Y9_GPIO_NUM;
  cfgCam.pin_xclk     = XCLK_GPIO_NUM;
  cfgCam.pin_pclk     = PCLK_GPIO_NUM;
  cfgCam.pin_vsync    = VSYNC_GPIO_NUM;
  cfgCam.pin_href     = HREF_GPIO_NUM;
  cfgCam.pin_sscb_sda = SIOD_GPIO_NUM;
  cfgCam.pin_sscb_scl = SIOC_GPIO_NUM;
  cfgCam.pin_pwdn     = PWDN_GPIO_NUM;
  cfgCam.pin_reset    = RESET_GPIO_NUM;

  // 카메라를 좀 더 가볍게
  cfgCam.xclk_freq_hz = 10000000;
  cfgCam.pixel_format = PIXFORMAT_JPEG;
  cfgCam.frame_size   = FRAMESIZE_QQVGA;
  cfgCam.jpeg_quality = 30;
  cfgCam.fb_count     = 1;

  #if defined(CAMERA_GRAB_LATEST)
    cfgCam.grab_mode = CAMERA_GRAB_LATEST;
  #endif

  esp_err_t err = esp_camera_init(&cfgCam);
  if (err != ESP_OK) {
    Serial.printf("esp_camera_init failed: 0x%x\n", err);
    return false;
  }

    sensor_t* s = esp_camera_sensor_get();
  if (s) {
    s->set_brightness(s, 0);
    s->set_contrast(s, 0);
    s->set_saturation(s, 0);

    // 180도 회전 효과
    s->set_vflip(s, 1);    // 상하 반전
    s->set_hmirror(s, 1);  // 좌우 반전
  }

  return true;
}

// =====================================================
// AHRS
// =====================================================
void eulerToQuat(float rDeg, float pDeg, float yDeg,
                 float& qw, float& qx, float& qy, float& qz) {
  const float r = rDeg * (float)M_PI / 180.0f;
  const float p = pDeg * (float)M_PI / 180.0f;
  const float y = yDeg * (float)M_PI / 180.0f;

  const float cy = cosf(y * 0.5f), sy = sinf(y * 0.5f);
  const float cp = cosf(p * 0.5f), sp = sinf(p * 0.5f);
  const float cr = cosf(r * 0.5f), sr = sinf(r * 0.5f);

  qw = cr * cp * cy + sr * sp * sy;
  qx = sr * cp * cy - cr * sp * sy;
  qy = cr * sp * cy + sr * cp * sy;
  qz = cr * cp * sy - sr * sp * cy;
}

void updateAHRS() {
  float ax = s2f(dataBuf.ax);
  float ay = s2f(dataBuf.ay);
  float az = s2f(dataBuf.az);
  float gx_deg = s2f(dataBuf.gx);
  float gy_deg = s2f(dataBuf.gy);
  float gz_deg = s2f(dataBuf.gz);
  float mx = s2f(dataBuf.mx);
  float my = s2f(dataBuf.my);
  float mz = s2f(dataBuf.mz);

  if (magCalEnabled) {
    mx = (mx - magOffsetX) * magScaleX;
    my = (my - magOffsetY) * magScaleY;
    mz = (mz - magOffsetZ) * magScaleZ;
  }

  unsigned long now = millis();
  float dt = (now - lastAhrsMs) / 1000.0f;
  if (dt <= 0) dt = 0.01f;
  lastAhrsMs = now;

  if (!gyroCalibrated) {
    gBiasX += gx_deg;
    gBiasY += gy_deg;
    gBiasZ += gz_deg;
    calibCount++;

    if (calibCount >= CALIB_SAMPLES) {
      gBiasX /= calibCount;
      gBiasY /= calibCount;
      gBiasZ /= calibCount;
      gyroCalibrated = true;
      Serial.printf("[AHRS] Gyro bias: %.3f, %.3f, %.3f deg/s\n", gBiasX, gBiasY, gBiasZ);
    }
  }

  const float DEG2RAD = 0.017453292519943295f;
  float gx = (gx_deg - (gyroCalibrated ? gBiasX : 0.0f)) * DEG2RAD;
  float gy = (gy_deg - (gyroCalibrated ? gBiasY : 0.0f)) * DEG2RAD;
  float gz = (gz_deg - (gyroCalibrated ? gBiasZ : 0.0f)) * DEG2RAD;

  bool hasMag = isfinite(mx) && isfinite(my) && isfinite(mz) &&
                (fabsf(mx) + fabsf(my) + fabsf(mz) > 1e-3f);

  if (hasMag) ahrs.update(gx, gy, gz, ax, ay, az, mx, my, mz);
  else        ahrs.updateIMU(gx, gy, gz, ax, ay, az);

  float rDeg = ahrs.getRoll();
  float pDeg = ahrs.getPitch();
  float yDeg = ahrs.getYaw();

  float qw, qx, qy, qz;
  eulerToQuat(rDeg, pDeg, yDeg, qw, qx, qy, qz);

  dataBuf.r  = String(rDeg, 2);
  dataBuf.p  = String(pDeg, 2);
  dataBuf.y  = String(yDeg, 2);
  dataBuf.qw = String(qw, 6);
  dataBuf.qx = String(qx, 6);
  dataBuf.qy = String(qy, 6);
  dataBuf.qz = String(qz, 6);
}

void appendCSV() {
  csvData +=
    dataBuf.year + "," + dataBuf.month + "," + dataBuf.day + "," +
    dataBuf.hour + "," + dataBuf.minute + "," + dataBuf.second + "," +
    dataBuf.ax + "," + dataBuf.ay + "," + dataBuf.az + "," +
    dataBuf.gx + "," + dataBuf.gy + "," + dataBuf.gz + "," +
    dataBuf.mx + "," + dataBuf.my + "," + dataBuf.mz + "," +
    dataBuf.temp + "," + dataBuf.pressure + "," + dataBuf.altitude + "," +
    dataBuf.humidity + "," + dataBuf.battRaw + "," + dataBuf.lightRaw + "," +
    dataBuf.r + "," + dataBuf.p + "," + dataBuf.y + "," +
    dataBuf.qw + "," + dataBuf.qx + "," + dataBuf.qy + "," + dataBuf.qz + "\n";

  if (csvData.length() > CSV_MAX_LEN) {
    csvData.remove(0, csvData.length() - CSV_MAX_LEN / 2);
  }
}

// =====================================================
// Wi-Fi / AP
// =====================================================
String apSuffix() {
  uint64_t mac = ESP.getEfuseMac();
  char buf[5];
  sprintf(buf, "%04X", (uint16_t)(mac & 0xFFFF));
  return String(buf);
}

void startAP() {
  String ssid = "MIRA-KIT-" + apSuffix();

  WiFi.mode(WIFI_AP);
  WiFi.softAPConfig(IPAddress(192, 168, 4, 1),
                    IPAddress(192, 168, 4, 1),
                    IPAddress(255, 255, 255, 0));
  WiFi.softAP(ssid.c_str(), "MIRAspace123", 1, 0, 2);

  IPAddress apIP = WiFi.softAPIP();
  Serial.printf("AP Mode: %s  IP:%s\n", ssid.c_str(), apIP.toString().c_str());

  sendMsgToUNO("AP_MODE");
  sendIpToUNO(apIP);
}

bool tryConnectSTA(uint32_t timeoutMs = 10000) {
  if (cfg.ssid.isEmpty()) return false;

  WiFi.mode(WIFI_STA);
  WiFi.setHostname(cfg.device_id.c_str());
  WiFi.begin(cfg.ssid.c_str(), cfg.pass.c_str());

  Serial.printf("Connecting to %s", cfg.ssid.c_str());
  uint32_t t0 = millis();

  while (WiFi.status() != WL_CONNECTED && millis() - t0 < timeoutMs) {
    delay(300);
    Serial.print('.');
  }
  Serial.println();

  if (WiFi.status() == WL_CONNECTED) {
    IPAddress ip = WiFi.localIP();
    Serial.printf("WiFi OK, IP: %s\n", ip.toString().c_str());
    sendMsgToUNO("STA_OK");
    sendIpToUNO(ip);
    return true;
  }

  Serial.println("WiFi connect failed");
  sendMsgToUNO("STA_FAIL");
  return false;
}

void reconnectWithCurrentConfig() {
  WiFi.disconnect(true, true);
  delay(300);

  if (!tryConnectSTA(10000)) {
    startAP();
  }
}

// =====================================================
// UART parser from UNO
// =====================================================
bool parseLine(const String& r) {
  String s;
  if (!verifyFrame(r, s)) return false;

  // CFG frame
  if (s.startsWith("CFG!")) {
    int i1 = s.indexOf('!', 0);
    int i2 = s.indexOf('!', i1 + 1);
    int i3 = s.indexOf('!', i2 + 1);
    int i4 = s.indexOf('!', i3 + 1);
    int i5 = s.indexOf('!', i4 + 1);

    if (i1 > 0 && i2 > i1 && i3 > i2 && i4 > i3 && i5 > i4) {
      cfg.ssid      = s.substring(i1 + 1, i2);
      cfg.pass      = s.substring(i2 + 1, i3);
      cfg.auth_user = s.substring(i3 + 1, i4);
      cfg.auth_pass = s.substring(i4 + 1, i5);
      cfg.device_id = s.substring(i5 + 1);
      saveConfig();

      Serial.println("[CFG] Saved from UNO");
      sendMsgToUNO("CFG_SAVED");

      // 저장 직후 새 설정으로 즉시 재접속
      reconnectWithCurrentConfig();
      return false;
    }
  }

  int i1 = s.indexOf('!');
  int i2 = s.indexOf('!', i1 + 1);
  int i3 = s.indexOf('!', i2 + 1);
  if (i1 < 0 || i2 < 0 || i3 < 0) return false;

  String rtc = s.substring(0, i1);
  String mpu = s.substring(i1 + 1, i2);
  String bme = s.substring(i2 + 1, i3);
  String adc = s.substring(i3 + 1);

  // RTC
  int p[5];
  p[0] = rtc.indexOf(',');
  for (int j = 1; j < 5; j++) p[j] = rtc.indexOf(',', p[j - 1] + 1);
  if (p[4] < 0) return false;

  dataBuf.year   = rtc.substring(0, p[0]);
  dataBuf.month  = rtc.substring(p[0] + 1, p[1]);
  dataBuf.day    = rtc.substring(p[1] + 1, p[2]);
  dataBuf.hour   = rtc.substring(p[2] + 1, p[3]);
  dataBuf.minute = rtc.substring(p[3] + 1, p[4]);
  dataBuf.second = rtc.substring(p[4] + 1);

  // MPU
  int q[9];
  q[0] = mpu.indexOf(':');
  for (int j = 1; j < 8; j++) q[j] = mpu.indexOf(':', q[j - 1] + 1);
  q[8] = mpu.length();
  if (q[7] < 0) return false;

  dataBuf.ax = mpu.substring(0, q[0]);
  dataBuf.ay = mpu.substring(q[0] + 1, q[1]);
  dataBuf.az = mpu.substring(q[1] + 1, q[2]);
  dataBuf.gx = mpu.substring(q[2] + 1, q[3]);
  dataBuf.gy = mpu.substring(q[3] + 1, q[4]);
  dataBuf.gz = mpu.substring(q[4] + 1, q[5]);
  dataBuf.mx = mpu.substring(q[5] + 1, q[6]);
  dataBuf.my = mpu.substring(q[6] + 1, q[7]);
  dataBuf.mz = mpu.substring(q[7] + 1, q[8]);

  // BME
  int b1 = bme.indexOf(':');
  int b2 = bme.indexOf(':', b1 + 1);
  int b3 = bme.indexOf(':', b2 + 1);
  if (b1 < 0 || b2 < 0 || b3 < 0) return false;

  dataBuf.temp     = bme.substring(0, b1);
  dataBuf.pressure = bme.substring(b1 + 1, b2);
  dataBuf.altitude = bme.substring(b2 + 1, b3);
  dataBuf.humidity = bme.substring(b3 + 1);

  // ADC
  int c = adc.indexOf(':');
  if (c < 0) return false;

  dataBuf.battRaw  = adc.substring(0, c);
  dataBuf.lightRaw = adc.substring(c + 1);

  return true;
}

// =====================================================
// HTTP Routes
// =====================================================
void registerRoutes() {
  const char* optPaths[] = {
    "/", "/data", "/capture", "/flash_on", "/flash_off",
    "/uno_led_on", "/uno_led_off", "/export_csv", "/health",
    "/config", "/start_ap", "/reboot"
  };

  for (auto p : optPaths) {
    server.on(p, HTTP_OPTIONS, handleOptions);
  }

  server.on("/", HTTP_GET, [](AsyncWebServerRequest* req) {
    AsyncWebServerResponse* res =
      req->beginResponse(200, "text/plain", "OK " + cfg.device_id);
    addCORS(res);
    req->send(res);
  });

  server.on("/health", HTTP_GET, [](AsyncWebServerRequest* req) {
    if (!isAuthorized(req)) return;

    StaticJsonDocument<256> d;
    d["ip"] = (WiFi.getMode() == WIFI_AP) ? WiFi.softAPIP().toString()
                                          : WiFi.localIP().toString();
    d["rssi"] = (WiFi.getMode() == WIFI_AP) ? 0 : WiFi.RSSI();
    d["uptime_ms"] = millis();
    d["device_id"] = cfg.device_id;

    String out;
    serializeJson(d, out);

    AsyncWebServerResponse* res = req->beginResponse(200, "application/json", out);
    addCORS(res);
    req->send(res);
  });

  server.on("/data", HTTP_GET, [](AsyncWebServerRequest* req) {
    if (!isAuthorized(req)) return;

    StaticJsonDocument<768> d;
    #define F(x) d[#x] = dataBuf.x
      F(year); F(month); F(day); F(hour); F(minute); F(second);
      F(ax); F(ay); F(az); F(gx); F(gy); F(gz);
      F(mx); F(my); F(mz);
      F(temp); F(pressure); F(altitude); F(humidity);
      F(battRaw); F(lightRaw);
      F(r); F(p); F(y);
      F(qw); F(qx); F(qy); F(qz);
    #undef F

    String out;
    serializeJson(d, out);

    AsyncWebServerResponse* res = req->beginResponse(200, "application/json", out);
    addCORS(res);
    req->send(res);
  });

  server.on("/capture", HTTP_GET, [](AsyncWebServerRequest* req) {
    if (!isAuthorized(req)) return;

    camera_fb_t* fb = esp_camera_fb_get();
    if (!fb) {
      AsyncWebServerResponse* res =
        req->beginResponse(503, "text/plain", "camera no frame");
      addCORS(res);
      req->send(res);
      return;
    }

    size_t totalLen = fb->len;
    uint8_t* basePtr = fb->buf;

    AsyncWebServerResponse* res = req->beginResponse(
      "image/jpeg",
      totalLen,
      [basePtr, totalLen, fb](uint8_t* buffer, size_t maxLen, size_t index) -> size_t {
        size_t toSend = (index >= totalLen) ? 0 : min(maxLen, totalLen - index);
        if (toSend) memcpy(buffer, basePtr + index, toSend);
        if (index + toSend >= totalLen) esp_camera_fb_return(fb);
        return toSend;
      }
    );

    addCORS(res);
    req->send(res);
  });

  server.on("/flash_on", HTTP_GET, [](AsyncWebServerRequest* req) {
    if (!isAuthorized(req)) return;
    digitalWrite(FLASH_GPIO, HIGH);
    AsyncWebServerResponse* res = req->beginResponse(204);
    addCORS(res);
    req->send(res);
  });

  server.on("/flash_off", HTTP_GET, [](AsyncWebServerRequest* req) {
    if (!isAuthorized(req)) return;
    digitalWrite(FLASH_GPIO, LOW);
    AsyncWebServerResponse* res = req->beginResponse(204);
    addCORS(res);
    req->send(res);
  });

  server.on("/uno_led_on", HTTP_GET, [](AsyncWebServerRequest* req) {
    if (!isAuthorized(req)) return;
    sendCmdToUNO("LED_ON");
    AsyncWebServerResponse* res = req->beginResponse(204);
    addCORS(res);
    req->send(res);
  });

  server.on("/uno_led_off", HTTP_GET, [](AsyncWebServerRequest* req) {
    if (!isAuthorized(req)) return;
    sendCmdToUNO("LED_OFF");
    AsyncWebServerResponse* res = req->beginResponse(204);
    addCORS(res);
    req->send(res);
  });

  server.on("/export_csv", HTTP_GET, [](AsyncWebServerRequest* req) {
    if (!isAuthorized(req)) return;
    AsyncWebServerResponse* res = req->beginResponse(200, "text/csv", csvData);
    addCORS(res);
    req->send(res);
  });

  server.on("/config", HTTP_GET, [](AsyncWebServerRequest* req) {
    if (!isAuthorized(req)) return;

    StaticJsonDocument<384> d;
    d["ssid"] = cfg.ssid;
    d["pass"] = String(cfg.pass.length(), '*');
    d["user"] = cfg.auth_user;
    d["devid"] = cfg.device_id;

    String out;
    serializeJson(d, out);

    AsyncWebServerResponse* res = req->beginResponse(200, "application/json", out);
    addCORS(res);
    req->send(res);
  });

  server.on("/config", HTTP_POST,
    [](AsyncWebServerRequest* req) {
      if (!isAuthorized(req)) return;
      AsyncWebServerResponse* res =
        req->beginResponse(200, "text/plain", "OK (reboot to apply)");
      addCORS(res);
      req->send(res);
    },
    NULL,
    [](AsyncWebServerRequest* req, uint8_t* data, size_t len, size_t index, size_t total) {
      if (!isAuthorized(req)) return;

      static String body;
      if (index == 0) body = "";
      body.reserve(total);
      body += String((const char*)data, len);

      if (index + len == total) {
        StaticJsonDocument<512> d;
        if (deserializeJson(d, body) == DeserializationError::Ok) {
          if (d.containsKey("ssid"))  cfg.ssid = (const char*)d["ssid"];
          if (d.containsKey("pass"))  cfg.pass = (const char*)d["pass"];
          if (d.containsKey("user"))  cfg.auth_user = (const char*)d["user"];
          if (d.containsKey("apass")) cfg.auth_pass = (const char*)d["apass"];
          if (d.containsKey("devid")) cfg.device_id = (const char*)d["devid"];
          saveConfig();
          sendMsgToUNO("CFG_UPDATED_WEB");
          reconnectWithCurrentConfig();
        }
      }
    }
  );

  server.on("/start_ap", HTTP_POST, [](AsyncWebServerRequest* req) {
    if (!isAuthorized(req)) return;
    startAP();
    AsyncWebServerResponse* res = req->beginResponse(200, "text/plain", "AP started");
    addCORS(res);
    req->send(res);
  });

  server.on("/reboot", HTTP_POST, [](AsyncWebServerRequest* req) {
    if (!isAuthorized(req)) return;
    AsyncWebServerResponse* res = req->beginResponse(200, "text/plain", "rebooting");
    addCORS(res);
    req->send(res);
    delay(200);
    ESP.restart();
  });
}

// =====================================================
// Setup / Loop
// =====================================================
void setup() {
  Serial.begin(115200);
  delay(200);

  mySerial.begin(38400, SERIAL_8N1, 14, 13);

  pinMode(FLASH_GPIO, OUTPUT);
  digitalWrite(FLASH_GPIO, LOW);

  SPIFFS.begin(true);
  loadConfig();

  sendMsgToUNO("BOOT");

  if (!tryConnectSTA(10000)) {
    startAP();
  }

  if (!initCamera()) {
    Serial.println("Camera init failed!");
    sendMsgToUNO("CAM_FAIL");
  } else {
    Serial.println("Camera OK");
    sendMsgToUNO("CAM_OK");
  }

  ahrs.begin(100);
  lastAhrsMs = millis();

  csvData.reserve(CSV_MAX_LEN + 512);

  registerRoutes();
  server.begin();

  Serial.println("HTTP server started (:80 only, no stream)");
}

void loop() {
  while (mySerial.available()) {
    String line = mySerial.readStringUntil('\r');
    line.trim();
    if (line.length() == 0) continue;

    if (parseLine(line)) {
      updateAHRS();
      appendCSV();
    }
  }
}