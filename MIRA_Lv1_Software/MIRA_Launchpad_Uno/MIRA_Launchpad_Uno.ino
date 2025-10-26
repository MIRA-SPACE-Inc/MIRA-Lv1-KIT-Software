#include <Seeed_BME280.h>
#include <FaBo9Axis_MPU9250.h>
#include "RTClib.h"
#include <SoftwareSerial.h>

const int batteryPin = A0;
const int lightPin   = A1;
const int ledPin     = 5;

const unsigned long IMU_PERIOD_MS = 100;   // 10 Hz
const unsigned long BME_PERIOD_MS = 1000;  // 1 Hz
const unsigned long ADC_PERIOD_MS = 200;   // 5 Hz
const unsigned long TX_PERIOD_MS  = 100;   // 10 Hz

const float ADC_REF_V  = 5.0;
const float ADC_COUNTS = 1023.0;
const float R1 = 100000.0;
const float R2 = 100000.0;
float battVoltFromRaw(int raw) {
  float v_in = (raw * ADC_REF_V / ADC_COUNTS) * ((R1 + R2) / R2);
  return v_in;
}

const char* CFG_WIFI_SSID  = "";
const char* CFG_WIFI_PASS  = "";
const char* CFG_AUTH_USER  = "";
const char* CFG_AUTH_PASS  = "";
const char* CFG_DEVICE_ID  = "MIRA-L1-KIT";

RTC_DS3231  rtc;
FaBo9Axis   fabo_9axis;
BME280      bme280;
SoftwareSerial mySerial(7, 4); // RX=7, TX=4 (→ ESP32-CAM)

#define CALIB_SAMPLES 200
float bias_ax=0, bias_ay=0, bias_az=0;
float bias_gx=0, bias_gy=0, bias_gz=0;

uint8_t checksum8_cstr(const char* s) {
  uint8_t c = 0;
  while (*s) { c ^= (uint8_t)(*s++); }
  return c;
}
char hex2[3];
const char* toHex2(uint8_t v) {
  const char* h = "0123456789ABCDEF";
  hex2[0] = h[(v>>4)&0xF];
  hex2[1] = h[v&0xF];
  hex2[2] = '\0';
  return hex2;
}

inline void ftoa3(float v, char* out) { dtostrf(v, 0, 3, out); }
inline void ftoa1(float v, char* out) { dtostrf(v, 0, 1, out); }

char RTC_buf[24];    // "YYYY,MM,DD,hh,mm,ss"
char MPU_buf[128];   // "ax:ay:az:gx:gy:gz:mx:my:mz"
char BME_buf[48];    // "t:p:alt:h"
char ADC_buf[20];    // "battRaw:lightRaw"

unsigned long tIMU=0, tBME=0, tADC=0, tTX=0;

void calibrateMPU() {
  long sum_ax=0, sum_ay=0, sum_az=0;
  long sum_gx=0, sum_gy=0, sum_gz=0;
  Serial.println(F(">> Calibrating MPU9250... Keep device still."));
  for (int i=0; i<CALIB_SAMPLES; i++) {
    float ax, ay, az, gx, gy, gz, mx, my, mz;
    fabo_9axis.readAccelXYZ(&ax, &ay, &az);
    fabo_9axis.readGyroXYZ (&gx, &gy, &gz);
    sum_ax += ax; sum_ay += ay; sum_az += az;
    sum_gx += gx; sum_gy += gy; sum_gz += gz;
    delay(10);
  }
  bias_ax = sum_ax / (float)CALIB_SAMPLES;
  bias_ay = sum_ay / (float)CALIB_SAMPLES;
  bias_az = sum_az / (float)CALIB_SAMPLES;
  bias_gx = sum_gx / (float)CALIB_SAMPLES;
  bias_gy = sum_gy / (float)CALIB_SAMPLES;
  bias_gz = sum_gz / (float)CALIB_SAMPLES;
  Serial.println(F(">> Calibration complete."));
}

void setup() {
  pinMode(batteryPin, INPUT);
  pinMode(lightPin,   INPUT);
  pinMode(ledPin,     OUTPUT);
  digitalWrite(ledPin, LOW);

  Serial.begin(115200);
  mySerial.begin(38400); // ESP32 Speed
  Serial.println(F("UNO start"));

  // RTC
  if (!rtc.begin()) { Serial.println(F("RTC init failed")); while(1) delay(10); }
  if (rtc.lostPower()) rtc.adjust(DateTime(2025, 4, 9, 8, 0, 0));

  // IMU
  if (!fabo_9axis.begin()) { Serial.println(F("MPU9250 init fail")); while(1) delay(10); }

  // BME280
  if (!bme280.init()) { Serial.println(F("BME280 init fail")); while(1) delay(10); }

  calibrateMPU();

  if (CFG_WIFI_SSID && CFG_WIFI_SSID[0]) {
    // "CFG!ssid!pass!user!apass!devid*XX\r"
    char cfg[192];
    snprintf(cfg, sizeof(cfg), "CFG!%s!%s!%s!%s!%s",
             CFG_WIFI_SSID, CFG_WIFI_PASS, CFG_AUTH_USER, CFG_AUTH_PASS, CFG_DEVICE_ID);
    uint8_t cs = checksum8_cstr(cfg);
    mySerial.print(cfg);
    mySerial.print('*');
    mySerial.print(toHex2(cs));
    mySerial.print('\r');
    delay(50);
  }
}

void loop() {
  unsigned long now = millis();

  // 1) RTC
  {
    DateTime dt = rtc.now();
    snprintf(RTC_buf, sizeof(RTC_buf), "%04d,%02d,%02d,%02d,%02d,%02d",
             dt.year(), dt.month(), dt.day(), dt.hour(), dt.minute(), dt.second());
  }

  // 2) IMU (10 Hz)
  if (now - tIMU >= IMU_PERIOD_MS) {
    tIMU = now;
    float ax, ay, az, gx, gy, gz, mx, my, mz;
    fabo_9axis.readAccelXYZ(&ax,&ay,&az);
    fabo_9axis.readGyroXYZ (&gx,&gy,&gz);
    fabo_9axis.readMagnetXYZ(&mx,&my,&mz);
    ax -= bias_ax; ay -= bias_ay; az -= bias_az;
    gx -= bias_gx; gy -= bias_gy; gz -= bias_gz;

    char fax[12], fay[12], faz[12], fgx[12], fgy[12], fgz[12], fmx[12], fmy[12], fmz[12];
    ftoa3(ax,fax); ftoa3(ay,fay); ftoa3(az,faz);
    ftoa3(gx,fgx); ftoa3(gy,fgy); ftoa3(gz,fgz);
    ftoa3(mx,fmx); ftoa3(my,fmy); ftoa3(mz,fmz);

    snprintf(MPU_buf, sizeof(MPU_buf),
             "%s:%s:%s:%s:%s:%s:%s:%s:%s",
             fax,fay,faz, fgx,fgy,fgz, fmx,fmy,fmz);
  }

  // 3) BME (1 Hz)
  if (now - tBME >= BME_PERIOD_MS) {
    tBME = now;
    float T = bme280.getTemperature();
    float P_pa = bme280.getPressure();     // Pa
    float P_hPa = P_pa / 100.0f;           // hPa
    float ALT  = bme280.calcAltitude(P_pa);// m
    float H = bme280.getHumidity();

    char fT[12], fP[12], fALT[12], fH[12];
    ftoa1(T,  fT);
    ftoa1(P_hPa, fP);
    ftoa1(ALT,fALT);
    ftoa1(H,  fH);

    snprintf(BME_buf, sizeof(BME_buf), "%s:%s:%s:%s", fT, fP, fALT, fH);
  }

  // 4) ADC (5 Hz)
  if (now - tADC >= ADC_PERIOD_MS) {
    tADC = now;
    int battRaw  = analogRead(batteryPin);
    int lightRaw = analogRead(lightPin);
    snprintf(ADC_buf, sizeof(ADC_buf), "%d:%d", battRaw, lightRaw);
    // float v = battVoltFromRaw(battRaw);
  }

  // 5) send (10 Hz)
  if (now - tTX >= TX_PERIOD_MS) {
    tTX = now;

    char body[224];
    snprintf(body, sizeof(body), "%s!%s!%s!%s", RTC_buf, MPU_buf, BME_buf, ADC_buf);

    uint8_t cs = checksum8_cstr(body);

    mySerial.print(body);
    mySerial.print('*');
    mySerial.print(toHex2(cs));
    mySerial.print('\r');

    Serial.print(body);
    Serial.print('*');
    Serial.println(toHex2(cs));
  }

  // 6) ESP32-CAM
  if (mySerial.available()) {
    char cmd = mySerial.read();
    if (cmd == '1') { digitalWrite(ledPin, HIGH); Serial.println(F("LED ON")); }
    else if (cmd == '0') { digitalWrite(ledPin, LOW); Serial.println(F("LED OFF")); }
  }
}
