#include <Wire.h>
#include <Seeed_BME280.h>
#include <FaBo9Axis_MPU9250.h>
#include "RTClib.h"
#include <SoftwareSerial.h>
#include <math.h>
#include <string.h>

const int batteryPin = A0;
const int lightPin   = A1;
const int ledPin     = 5;

SoftwareSerial mySerial(7, 4); // UNO RX=7, TX=4

const uint32_t UART_BAUD = 19200;
const unsigned long TELEMETRY_PERIOD_MS = 100;
const unsigned long STATUS_PERIOD_MS = 2000;
const unsigned long CONFIG_RESEND_PERIOD_MS = 8000;
const uint8_t ADC_SAMPLE_COUNT = 4;

// #define CFG_WIFI_SSID "KT_GiGA_FDA0"
// #define CFG_WIFI_PASS "ab75ck4602"
#define CFG_WIFI_SSID "MIRA SPACE Inc. 2.4G"
#define CFG_WIFI_PASS "miraspace0510"
#define CFG_AUTH_USER "MIRASAT"
#define CFG_AUTH_PASS "124512412"
#define CFG_DEVICE_ID "MIRA-Launchpad"

RTC_DS3231 rtc;
FaBo9Axis fabo_9axis;
BME280 bme280;

bool rtcReady = false;
bool mpuReady = false;
bool bmeReady = false;

unsigned long lastTelemetrySentAt = 0;
unsigned long lastStatusAt = 0;
unsigned long lastConfigSentAt = 0;

#define CALIB_SAMPLES 200
float bias_ax = 0, bias_ay = 0, bias_az = 0;
float bias_gx = 0, bias_gy = 0, bias_gz = 0;
float gravityRefZ = 1.0f;

bool imuFilterPrimed = false;
float filt_ax = 0, filt_ay = 0, filt_az = 0;
float filt_gx = 0, filt_gy = 0, filt_gz = 0;
float filt_mx = 0, filt_my = 0, filt_mz = 0;
float filt_battRaw = 0, filt_lightRaw = 0;

const float ACCEL_ALPHA = 0.20f;
const float GYRO_ALPHA = 0.14f;
const float MAG_ALPHA = 0.18f;
const float ADC_ALPHA = 0.22f;
const float ACCEL_ZERO_DEADBAND = 0.015f;
const float AZ_GRAVITY_DEADBAND = 0.03f;
const float GYRO_ZERO_DEADBAND = 0.08f;

char espLineBuf[96];
uint8_t espLinePos = 0;

char lastEsp32Ip[20] = "N/A";

uint8_t checksum8_cstr(const char* s)
{
    uint8_t c = 0;
    while (*s)
    {
        c ^= (uint8_t)(*s++);
    }
    return c;
}

const char* toHex2(uint8_t v)
{
    static char hex2[3];
    const char* h = "0123456789ABCDEF";
    hex2[0] = h[(v >> 4) & 0x0F];
    hex2[1] = h[v & 0x0F];
    hex2[2] = '\0';
    return hex2;
}

int hex2i(char c)
{
    if (c >= '0' && c <= '9') return c - '0';
    if (c >= 'A' && c <= 'F') return c - 'A' + 10;
    if (c >= 'a' && c <= 'f') return c - 'a' + 10;
    return 0;
}

bool verifyFrameCstr(const char* line, char* bodyOut, size_t bodyOutSize)
{
    const char* star = strrchr(line, '*');
    if (!star) return false;

    const size_t bodyLen = (size_t)(star - line);
    if (bodyLen == 0 || bodyLen + 1 > bodyOutSize) return false;
    if (strlen(star + 1) < 2) return false;

    memcpy(bodyOut, line, bodyLen);
    bodyOut[bodyLen] = '\0';

    const uint8_t want = (hex2i(star[1]) << 4) | hex2i(star[2]);
    return checksum8_cstr(bodyOut) == want;
}

void sendFramedToESP32(const char* body)
{
    mySerial.print(body);
    mySerial.print('*');
    mySerial.print(toHex2(checksum8_cstr(body)));
    mySerial.print('\r');
    mySerial.flush();
}

void sendConfigToESP32()
{
    char cfg[96];
    snprintf(cfg, sizeof(cfg), "CFG!%s!%s!%s!%s!%s",
             CFG_WIFI_SSID, CFG_WIFI_PASS, CFG_AUTH_USER, CFG_AUTH_PASS, CFG_DEVICE_ID);
    sendFramedToESP32(cfg);

    Serial.print(F("[UNO->ESP32] CFG "));
    Serial.println(cfg);
}

void calibrateMPU()
{
    if (!mpuReady)
    {
        return;
    }

    float sum_ax = 0, sum_ay = 0, sum_az = 0;
    float sum_gx = 0, sum_gy = 0, sum_gz = 0;

    Serial.println(F(">> Calibrating MPU9250... Keep device still."));

    for (int i = 0; i < CALIB_SAMPLES; i++)
    {
        float ax, ay, az, gx, gy, gz, mx, my, mz;
        fabo_9axis.readAccelXYZ(&ax, &ay, &az);
        fabo_9axis.readGyroXYZ(&gx, &gy, &gz);
        sum_ax += ax;
        sum_ay += ay;
        sum_az += az;
        sum_gx += gx;
        sum_gy += gy;
        sum_gz += gz;
        delay(10);
    }

    bias_ax = sum_ax / CALIB_SAMPLES;
    bias_ay = sum_ay / CALIB_SAMPLES;
    const float meanAz = sum_az / CALIB_SAMPLES;
    gravityRefZ = meanAz >= 0.0f ? 1.0f : -1.0f;
    bias_az = meanAz - gravityRefZ;
    bias_gx = sum_gx / CALIB_SAMPLES;
    bias_gy = sum_gy / CALIB_SAMPLES;
    bias_gz = sum_gz / CALIB_SAMPLES;

    Serial.println(F(">> Calibration complete:"));
    Serial.print(F("   accel bias -> ax=")); Serial.print(bias_ax, 3);
    Serial.print(F(", ay=")); Serial.print(bias_ay, 3);
    Serial.print(F(", az=")); Serial.println(bias_az, 3);
    Serial.print(F("   accel ref  -> gravityZ=")); Serial.println(gravityRefZ, 3);
    Serial.print(F("   gyro  bias -> gx=")); Serial.print(bias_gx, 3);
    Serial.print(F(", gy=")); Serial.print(bias_gy, 3);
    Serial.print(F(", gz=")); Serial.println(bias_gz, 3);
}

float emaStep(float previous, float current, float alpha)
{
    return previous + alpha * (current - previous);
}

float snapDeadband(float value, float target, float band)
{
    return fabs(value - target) <= band ? target : value;
}

int readAnalogAverage(uint8_t pin, uint8_t samples)
{
    long sum = 0;
    for (uint8_t i = 0; i < samples; i++)
    {
        sum += analogRead(pin);
    }
    return (int)(sum / samples);
}

void handleEsp32Body(const char* body)
{
    if (strncmp(body, "IP!", 3) == 0)
    {
        strncpy(lastEsp32Ip, body + 3, sizeof(lastEsp32Ip) - 1);
        lastEsp32Ip[sizeof(lastEsp32Ip) - 1] = '\0';
        Serial.print(F("ESP32 IP : "));
        Serial.println(lastEsp32Ip);
        return;
    }

    if (strncmp(body, "MSG!", 4) == 0)
    {
        Serial.print(F("ESP32 MSG : "));
        Serial.println(body + 4);
        return;
    }

    if (strncmp(body, "CMD!LED_ON", 10) == 0)
    {
        digitalWrite(ledPin, HIGH);
        Serial.println(F("ESP32 command: LED ON"));
        return;
    }

    if (strncmp(body, "CMD!LED_OFF", 11) == 0)
    {
        digitalWrite(ledPin, LOW);
        Serial.println(F("ESP32 command: LED OFF"));
        return;
    }

    if (strncmp(body, "CMD!RTC_SET!", 12) == 0)
    {
        int year, month, day, hour, minute, second;
        if (sscanf(body + 12, "%d,%d,%d,%d,%d,%d", &year, &month, &day, &hour, &minute, &second) != 6)
        {
            Serial.println(F("ESP32 command: RTC payload invalid"));
            sendFramedToESP32("MSG!RTC_SET_FAIL");
            return;
        }

        if (!rtcReady)
        {
            rtcReady = rtc.begin();
        }

        if (!rtcReady)
        {
            Serial.println(F("ESP32 command: RTC unavailable"));
            sendFramedToESP32("MSG!RTC_SET_FAIL");
            return;
        }

        rtc.adjust(DateTime(year, month, day, hour, minute, second));
        Serial.print(F("ESP32 command: RTC updated to "));
        Serial.println(body + 12);
        sendFramedToESP32("MSG!RTC_SET_OK");
        return;
    }

    Serial.print(F("ESP32 raw : "));
    Serial.println(body);
}

void pollEsp32Frames()
{
    while (mySerial.available())
    {
        char c = (char)mySerial.read();

        if (c == '\r' || c == '\n')
        {
            if (espLinePos > 0)
            {
                espLineBuf[espLinePos] = '\0';

                char body[120];
                if (verifyFrameCstr(espLineBuf, body, sizeof(body)))
                {
                    handleEsp32Body(body);
                }
                else
                {
                    Serial.print(F("ESP32 invalid frame : "));
                    Serial.println(espLineBuf);
                }
                espLinePos = 0;
            }
            continue;
        }

        if (espLinePos < sizeof(espLineBuf) - 1)
        {
            espLineBuf[espLinePos++] = c;
        }
        else
        {
            espLinePos = 0;
        }
    }
}

void sendTelemetryToESP32()
{
    char rtcBuf[24];
    char mpuBuf[96];
    char bmeBuf[32];
    char adcBuf[16];
    char telemetryBody[192];

    DateTime now;
    if (rtcReady)
    {
        now = rtc.now();
    }
    else
    {
        unsigned long sec = millis() / 1000UL;
        now = DateTime(2025, 4, 9, 8, 0, 0) + TimeSpan(sec);
    }

    snprintf(rtcBuf, sizeof(rtcBuf), "%04d,%02d,%02d,%02d,%02d,%02d",
             now.year(), now.month(), now.day(),
             now.hour(), now.minute(), now.second());

    float ax = 0, ay = 0, az = 0, gx = 0, gy = 0, gz = 0, mx = 0, my = 0, mz = 0;
    if (mpuReady)
    {
        fabo_9axis.readAccelXYZ(&ax, &ay, &az);
        fabo_9axis.readGyroXYZ(&gx, &gy, &gz);
        fabo_9axis.readMagnetXYZ(&mx, &my, &mz);
        ax -= bias_ax; ay -= bias_ay; az -= bias_az;
        gx -= bias_gx; gy -= bias_gy; gz -= bias_gz;

        if (!imuFilterPrimed)
        {
            filt_ax = ax; filt_ay = ay; filt_az = az;
            filt_gx = gx; filt_gy = gy; filt_gz = gz;
            filt_mx = mx; filt_my = my; filt_mz = mz;
            imuFilterPrimed = true;
        }
        else
        {
            filt_ax = emaStep(filt_ax, ax, ACCEL_ALPHA);
            filt_ay = emaStep(filt_ay, ay, ACCEL_ALPHA);
            filt_az = emaStep(filt_az, az, ACCEL_ALPHA);
            filt_gx = emaStep(filt_gx, gx, GYRO_ALPHA);
            filt_gy = emaStep(filt_gy, gy, GYRO_ALPHA);
            filt_gz = emaStep(filt_gz, gz, GYRO_ALPHA);
            filt_mx = emaStep(filt_mx, mx, MAG_ALPHA);
            filt_my = emaStep(filt_my, my, MAG_ALPHA);
            filt_mz = emaStep(filt_mz, mz, MAG_ALPHA);
        }

        ax = snapDeadband(filt_ax, 0.0f, ACCEL_ZERO_DEADBAND);
        ay = snapDeadband(filt_ay, 0.0f, ACCEL_ZERO_DEADBAND);
        az = snapDeadband(filt_az, gravityRefZ, AZ_GRAVITY_DEADBAND);
        gx = snapDeadband(filt_gx, 0.0f, GYRO_ZERO_DEADBAND);
        gy = snapDeadband(filt_gy, 0.0f, GYRO_ZERO_DEADBAND);
        gz = snapDeadband(filt_gz, 0.0f, GYRO_ZERO_DEADBAND);
        mx = filt_mx; my = filt_my; mz = filt_mz;
    }

    char axBuf[12], ayBuf[12], azBuf[12], gxBuf[12], gyBuf[12], gzBuf[12], mxBuf[12], myBuf[12], mzBuf[12];
    dtostrf(ax, 0, 3, axBuf); dtostrf(ay, 0, 3, ayBuf); dtostrf(az, 0, 3, azBuf);
    dtostrf(gx, 0, 3, gxBuf); dtostrf(gy, 0, 3, gyBuf); dtostrf(gz, 0, 3, gzBuf);
    dtostrf(mx, 0, 3, mxBuf); dtostrf(my, 0, 3, myBuf); dtostrf(mz, 0, 3, mzBuf);
    snprintf(mpuBuf, sizeof(mpuBuf), "%s:%s:%s:%s:%s:%s:%s:%s:%s",
             axBuf, ayBuf, azBuf, gxBuf, gyBuf, gzBuf, mxBuf, myBuf, mzBuf);

    float temp = 0.0f, pressure = 0.0f, altitude = 0.0f, humidity = 0.0f;
    if (bmeReady)
    {
        float pressureRaw = bme280.getPressure();
        temp = bme280.getTemperature();
        pressure = pressureRaw / 100.0f;
        altitude = bme280.calcAltitude(pressureRaw);
        humidity = bme280.getHumidity();
    }
    char tBuf[10], pBuf[10], aBuf[10], hBuf[10];
    dtostrf(temp, 0, 1, tBuf); dtostrf(pressure, 0, 1, pBuf);
    dtostrf(altitude, 0, 1, aBuf); dtostrf(humidity, 0, 1, hBuf);
    snprintf(bmeBuf, sizeof(bmeBuf), "%s:%s:%s:%s", tBuf, pBuf, aBuf, hBuf);

    int battRaw = readAnalogAverage(batteryPin, ADC_SAMPLE_COUNT);
    int lightRaw = readAnalogAverage(lightPin, ADC_SAMPLE_COUNT);
    if (filt_battRaw == 0.0f && filt_lightRaw == 0.0f)
    {
        filt_battRaw = battRaw;
        filt_lightRaw = lightRaw;
    }
    else
    {
        filt_battRaw = emaStep(filt_battRaw, (float)battRaw, ADC_ALPHA);
        filt_lightRaw = emaStep(filt_lightRaw, (float)lightRaw, ADC_ALPHA);
    }
    snprintf(adcBuf, sizeof(adcBuf), "%d:%d", (int)lroundf(filt_battRaw), (int)lroundf(filt_lightRaw));

    snprintf(telemetryBody, sizeof(telemetryBody), "%s!%s!%s!%s", rtcBuf, mpuBuf, bmeBuf, adcBuf);
    sendFramedToESP32(telemetryBody);
    if (millis() - lastStatusAt >= STATUS_PERIOD_MS)
    {
        lastStatusAt = millis();
        Serial.print(F("TX len="));
        Serial.print(strlen(telemetryBody));
        Serial.print(F(" RTC="));
        Serial.print(rtcBuf);
        Serial.print(F(" BME="));
        Serial.print(bmeBuf);
        Serial.print(F(" ADC="));
        Serial.print(adcBuf);
        Serial.print(F(" ESP32_IP="));
        Serial.println(lastEsp32Ip);
    }
}

void setup()
{
    pinMode(batteryPin, INPUT);
    pinMode(lightPin, INPUT);
    pinMode(ledPin, OUTPUT);
    digitalWrite(ledPin, LOW);

    Serial.begin(115200);
    mySerial.begin(UART_BAUD);
    Wire.begin();

    Serial.println(F("System start"));
    Serial.print(F("UART baud : "));
    Serial.println(UART_BAUD);

    Serial.println(F("Initializing RTC..."));
    rtcReady = rtc.begin();
    if (!rtcReady)
    {
        Serial.println(F("RTC init failed, using fallback timestamp"));
    }
    else if (rtc.lostPower())
    {
        rtc.adjust(DateTime(2025, 4, 9, 8, 0, 0));
    }

    Serial.println(F("Initializing MPU9250..."));
    mpuReady = fabo_9axis.begin();
    if (!mpuReady)
    {
        Serial.println(F("MPU9250 init fail, telemetry will use 0 values"));
    }

    Serial.println(F("Initializing BME280..."));
    bmeReady = bme280.init();
    if (!bmeReady)
    {
        Serial.println(F("BME280 init fail, telemetry will use 0 values"));
    }

    if (mpuReady)
    {
        calibrateMPU();
    }

    sendConfigToESP32();
    lastConfigSentAt = millis();
}

void loop()
{
    pollEsp32Frames();

    if (strcmp(lastEsp32Ip, "N/A") == 0 && millis() - lastConfigSentAt >= CONFIG_RESEND_PERIOD_MS)
    {
        sendConfigToESP32();
        lastConfigSentAt = millis();
    }

    if (millis() - lastTelemetrySentAt >= TELEMETRY_PERIOD_MS)
    {
        lastTelemetrySentAt = millis();
        sendTelemetryToESP32();
    }
}
