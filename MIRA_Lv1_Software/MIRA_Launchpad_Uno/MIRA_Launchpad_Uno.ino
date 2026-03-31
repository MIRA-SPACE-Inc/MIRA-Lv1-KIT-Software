#include <Wire.h>
#include <Seeed_BME280.h>
#include <FaBo9Axis_MPU9250.h>
#include "RTClib.h"
#include <SoftwareSerial.h>
#include <string.h>

const int batteryPin = A0;
const int lightPin   = A1;
const int ledPin     = 5;

SoftwareSerial mySerial(7, 4); // UNO RX=7, TX=4

const unsigned long IMU_PERIOD_MS           = 100;
const unsigned long BME_PERIOD_MS           = 1000;
const unsigned long ADC_PERIOD_MS           = 200;
const unsigned long TX_PERIOD_MS            = 100;
const unsigned long SERIAL_STATUS_PERIOD_MS = 1000;

unsigned long tIMU = 0;
unsigned long tBME = 0;
unsigned long tADC = 0;
unsigned long tTX = 0;
unsigned long tSerialStatus = 0;

const bool SERIAL_PRINT_RAW_TELEMETRY = false;

const float ADC_REF_V  = 5.0;
const float ADC_COUNTS = 1023.0;
const float R1 = 100000.0;
const float R2 = 100000.0;

float battVoltFromRaw(int raw) {
  return (raw * ADC_REF_V / ADC_COUNTS) * ((R1 + R2) / R2);
}

const char* CFG_WIFI_SSID  = "MIRA SPACE Inc. 2.4G";
const char* CFG_WIFI_PASS  = "miraspace0510";
// const char* CFG_WIFI_SSID  = "KT_GiGA_FDA0";
// const char* CFG_WIFI_PASS  = "ab75ck4602";
const char* CFG_AUTH_USER  = "MIRA";
const char* CFG_AUTH_PASS  = "124512412";
const char* CFG_DEVICE_ID  = "MIRA-Launchpad";

RTC_DS3231 rtc;
FaBo9Axis fabo_9axis(0x68);
BME280 bme280;

bool rtcOk = false;
bool imuOk = false;
bool bmeOk = false;

#define CALIB_SAMPLES 200
float bias_ax = 0, bias_ay = 0, bias_az = 0;
float bias_gx = 0, bias_gy = 0, bias_gz = 0;

char hex2[3];
char espLineBuf[96];
uint8_t espLinePos = 0;

char RTC_buf[24];
char MPU_buf[128];
char BME_buf[48];
char ADC_buf[24];

char lastEspIP[24]  = "N/A";
char lastEspMsg[32] = "NONE";

uint8_t checksum8_cstr(const char* s) {
  uint8_t c = 0;
  while (*s) c ^= (uint8_t)(*s++);
  return c;
}

const char* toHex2(uint8_t v) {
  const char* h = "0123456789ABCDEF";
  hex2[0] = h[(v >> 4) & 0xF];
  hex2[1] = h[v & 0xF];
  hex2[2] = '\0';
  return hex2;
}

int hex2i(char c) {
  if (c >= '0' && c <= '9') return c - '0';
  if (c >= 'A' && c <= 'F') return c - 'A' + 10;
  if (c >= 'a' && c <= 'f') return c - 'a' + 10;
  return 0;
}

bool verifyFrameCstr(const char* line, char* bodyOut, size_t bodyOutSize) {
  const char* star = strrchr(line, '*');
  if (!star) return false;

  size_t bodyLen = (size_t)(star - line);
  if (bodyLen == 0 || bodyLen + 1 > bodyOutSize) return false;
  if (strlen(star + 1) < 2) return false;

  memcpy(bodyOut, line, bodyLen);
  bodyOut[bodyLen] = '\0';

  uint8_t want = (hex2i(star[1]) << 4) | hex2i(star[2]);
  return checksum8_cstr(bodyOut) == want;
}

inline void ftoa3(float v, char* out) { dtostrf(v, 0, 3, out); }
inline void ftoa1(float v, char* out) { dtostrf(v, 0, 1, out); }

void scanI2C() {
  Serial.println(F("[I2C] scan start"));
  for (uint8_t addr = 1; addr < 127; addr++) {
    Wire.beginTransmission(addr);
    if (Wire.endTransmission() == 0) {
      Serial.print(F("[I2C] found 0x"));
      if (addr < 16) Serial.print('0');
      Serial.println(addr, HEX);
    }
  }
  Serial.println(F("[I2C] scan end"));
}

void calibrateMPU() {
  if (!imuOk) return;

  float sum_ax = 0, sum_ay = 0, sum_az = 0;
  float sum_gx = 0, sum_gy = 0, sum_gz = 0;

  Serial.println(F(">> Calibrating MPU9250..."));
  for (int i = 0; i < CALIB_SAMPLES; i++) {
    float ax, ay, az, gx, gy, gz, mx, my, mz;
    fabo_9axis.readAccelXYZ(&ax, &ay, &az);
    fabo_9axis.readGyroXYZ (&gx, &gy, &gz);
    sum_ax += ax; sum_ay += ay; sum_az += az;
    sum_gx += gx; sum_gy += gy; sum_gz += gz;
    delay(10);
  }

  bias_ax = sum_ax / CALIB_SAMPLES;
  bias_ay = sum_ay / CALIB_SAMPLES;
  bias_az = sum_az / CALIB_SAMPLES;
  bias_gx = sum_gx / CALIB_SAMPLES;
  bias_gy = sum_gy / CALIB_SAMPLES;
  bias_gz = sum_gz / CALIB_SAMPLES;

  Serial.println(F(">> Calibration complete."));
}

void handleEspLine(const char* line) {
  char body[80];
  if (!verifyFrameCstr(line, body, sizeof(body))) {
    Serial.print(F("[ESP32] Invalid frame: "));
    Serial.println(line);
    return;
  }

  if (strncmp(body, "IP!", 3) == 0) {
    strncpy(lastEspIP, body + 3, sizeof(lastEspIP) - 1);
    lastEspIP[sizeof(lastEspIP) - 1] = '\0';
    Serial.print(F("[ESP32 IP] "));
    Serial.println(lastEspIP);
    return;
  }

  if (strncmp(body, "MSG!", 4) == 0) {
    strncpy(lastEspMsg, body + 4, sizeof(lastEspMsg) - 1);
    lastEspMsg[sizeof(lastEspMsg) - 1] = '\0';
    Serial.print(F("[ESP32 MSG] "));
    Serial.println(lastEspMsg);
    return;
  }

  if (strncmp(body, "CMD!LED_ON", 10) == 0) {
    digitalWrite(ledPin, HIGH);
    Serial.println(F("[ESP32 CMD] LED ON"));
    return;
  }

  if (strncmp(body, "CMD!LED_OFF", 11) == 0) {
    digitalWrite(ledPin, LOW);
    Serial.println(F("[ESP32 CMD] LED OFF"));
    return;
  }

  Serial.print(F("[ESP32] "));
  Serial.println(body);
}

void readFromESP32() {
  while (mySerial.available()) {
    char c = (char)mySerial.read();

    if (c == '\r' || c == '\n') {
      if (espLinePos > 0) {
        espLineBuf[espLinePos] = '\0';
        handleEspLine(espLineBuf);
        espLinePos = 0;
      }
      continue;
    }

    if (espLinePos < sizeof(espLineBuf) - 1) {
      espLineBuf[espLinePos++] = c;
    } else {
      espLinePos = 0;
    }
  }
}

void sendConfigToESP32() {
  char cfg[192];
  snprintf(cfg, sizeof(cfg), "CFG!%s!%s!%s!%s!%s",
           CFG_WIFI_SSID, CFG_WIFI_PASS, CFG_AUTH_USER, CFG_AUTH_PASS, CFG_DEVICE_ID);

  uint8_t cs = checksum8_cstr(cfg);

  mySerial.print(cfg);
  mySerial.print('*');
  mySerial.print(toHex2(cs));
  mySerial.print('\r');

  Serial.print(F("[UNO->ESP32] CFG sent: "));
  Serial.print(cfg);
  Serial.print('*');
  Serial.println(toHex2(cs));
}

void updateRTCBuffer() {
  if (rtcOk) {
    DateTime dt = rtc.now();
    snprintf(RTC_buf, sizeof(RTC_buf), "%04d,%02d,%02d,%02d,%02d,%02d",
             dt.year(), dt.month(), dt.day(),
             dt.hour(), dt.minute(), dt.second());
  } else {
    snprintf(RTC_buf, sizeof(RTC_buf), "0000,00,00,00,00,00");
  }
}

void printStatus() {
  int battRaw = atoi(ADC_buf);
  float battV = battVoltFromRaw(battRaw);

  Serial.println();
  Serial.println(F("========== STATUS =========="));
  Serial.print(F("RTC: "));
  Serial.println(RTC_buf);

  Serial.print(F("ESP32 MSG: "));
  Serial.println(lastEspMsg);

  Serial.print(F("ESP32 IP : "));
  Serial.println(lastEspIP);

  if (imuOk) {
    Serial.print(F("IMU : "));
    Serial.println(MPU_buf);
  } else {
    Serial.println(F("IMU : NOT DETECTED"));
  }

  if (bmeOk) {
    Serial.print(F("BME : "));
    Serial.println(BME_buf);
  } else {
    Serial.println(F("BME : NOT DETECTED"));
  }

  Serial.print(F("ADC : "));
  Serial.println(ADC_buf);

  Serial.print(F("BATV: "));
  Serial.print(battV, 2);
  Serial.println(F(" V"));

  Serial.println(F("============================"));
}

void setup() {
  pinMode(batteryPin, INPUT);
  pinMode(lightPin, INPUT);
  pinMode(ledPin, OUTPUT);
  digitalWrite(ledPin, LOW);

  Serial.begin(115200);
  delay(5000);
  mySerial.begin(38400);
  Wire.begin();

  Serial.println(F("UNO start"));
  Serial.println(F("MPU9250 expected at 0x68 (AD0 HIGH)"));

  scanI2C();

  rtcOk = rtc.begin();
  if (!rtcOk) Serial.println(F("[RTC] init failed"));
  else        Serial.println(F("[RTC] init OK"));

  imuOk = fabo_9axis.begin();
  if (!imuOk) {
    Serial.println(F("[IMU] MPU9250 init fail"));
    Serial.println(F("[IMU] Check AD0/ADO -> HIGH and wiring"));
  } else {
    Serial.println(F("[IMU] MPU9250 init OK"));
    calibrateMPU();
  }

  bmeOk = bme280.init();
  if (!bmeOk) Serial.println(F("[BME280] init fail"));
  else        Serial.println(F("[BME280] init OK"));

  snprintf(RTC_buf, sizeof(RTC_buf), "0000,00,00,00,00,00");
  snprintf(MPU_buf, sizeof(MPU_buf), "0:0:0:0:0:0:0:0:0");
  snprintf(BME_buf, sizeof(BME_buf), "0:0:0:0");
  snprintf(ADC_buf, sizeof(ADC_buf), "0:0");

  delay(300);
  sendConfigToESP32();
  Serial.println(F("[UNO] setup done"));
}

void loop() {
  unsigned long now = millis();

  readFromESP32();
  updateRTCBuffer();

  if (imuOk && (now - tIMU >= IMU_PERIOD_MS)) {
    tIMU = now;

    float ax, ay, az, gx, gy, gz, mx, my, mz;
    fabo_9axis.readAccelXYZ(&ax, &ay, &az);
    fabo_9axis.readGyroXYZ (&gx, &gy, &gz);
    fabo_9axis.readMagnetXYZ(&mx, &my, &mz);

    ax -= bias_ax; ay -= bias_ay; az -= bias_az;
    gx -= bias_gx; gy -= bias_gy; gz -= bias_gz;

    char fax[12], fay[12], faz[12], fgx[12], fgy[12], fgz[12], fmx[12], fmy[12], fmz[12];
    ftoa3(ax, fax); ftoa3(ay, fay); ftoa3(az, faz);
    ftoa3(gx, fgx); ftoa3(gy, fgy); ftoa3(gz, fgz);
    ftoa3(mx, fmx); ftoa3(my, fmy); ftoa3(mz, fmz);

    snprintf(MPU_buf, sizeof(MPU_buf), "%s:%s:%s:%s:%s:%s:%s:%s:%s",
             fax, fay, faz, fgx, fgy, fgz, fmx, fmy, fmz);
  }

  if (bmeOk && (now - tBME >= BME_PERIOD_MS)) {
    tBME = now;

    float T = bme280.getTemperature();
    float P_pa = bme280.getPressure();
    float P_hPa = P_pa / 100.0f;
    float ALT = bme280.calcAltitude(P_pa);
    float H = bme280.getHumidity();

    char fT[12], fP[12], fALT[12], fH[12];
    ftoa1(T, fT);
    ftoa1(P_hPa, fP);
    ftoa1(ALT, fALT);
    ftoa1(H, fH);

    snprintf(BME_buf, sizeof(BME_buf), "%s:%s:%s:%s", fT, fP, fALT, fH);
  }

  if (now - tADC >= ADC_PERIOD_MS) {
    tADC = now;
    int battRaw = analogRead(batteryPin);
    int lightRaw = analogRead(lightPin);
    snprintf(ADC_buf, sizeof(ADC_buf), "%d:%d", battRaw, lightRaw);
  }

  if (now - tTX >= TX_PERIOD_MS) {
    tTX = now;

    char body[224];
    snprintf(body, sizeof(body), "%s!%s!%s!%s", RTC_buf, MPU_buf, BME_buf, ADC_buf);

    uint8_t cs = checksum8_cstr(body);
    mySerial.print(body);
    mySerial.print('*');
    mySerial.print(toHex2(cs));
    mySerial.print('\r');

    if (SERIAL_PRINT_RAW_TELEMETRY) {
      Serial.print(body);
      Serial.print('*');
      Serial.println(toHex2(cs));
    }
  }

  if (now - tSerialStatus >= SERIAL_STATUS_PERIOD_MS) {
    tSerialStatus = now;
    printStatus();
  }
}