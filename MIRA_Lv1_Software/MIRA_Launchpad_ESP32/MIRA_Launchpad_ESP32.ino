#include <WiFi.h>
#include <AsyncTCP.h>
#include <ESPAsyncWebServer.h>
#include <ArduinoJson.h>
#include "esp_camera.h"
#include <ctype.h>

String ssid_1;
String password_1;
String authUser_1;
String authPass_1;
String deviceId_1 = "MIRA-Launchpad";

const char* ssid;
const char* password;
const char* authUser;
const char* authPass;

const char* DEFAULT_SSID = "";
const char* DEFAULT_PASSWORD = "";
const char* DEFAULT_AUTH_USER = "";
const char* DEFAULT_AUTH_PASS = "";

const uint32_t UART_BAUD = 19200;
const int DEFAULT_CAPTURE_TOKEN_GRANT = 10;
const int MAX_CAPTURE_TOKENS = 1000;
const int MAX_CSV_ROWS = 200;
const unsigned long WIFI_RETRY_PERIOD_MS = 10000UL;
const unsigned long UART_CFG_TIMEOUT_MS = 8000UL;
const unsigned long TELEMETRY_LOG_PERIOD_MS = 2000UL;
const bool ENABLE_UART_TX_LOG = false;

HardwareSerial mySerial(2); // RX=GPIO14, TX=GPIO13
AsyncWebServer server(80);

struct SensorData
{
    String year, month, day, hour, minute, second;
    String ax, ay, az, gx, gy, gz;
    String mx, my, mz;
    String temp, pressure, altitude, humidity;
    String battRaw, lightRaw;
} dataBuf;

String csvData = "year,month,day,hour,minute,second,"
                 "ax,ay,az,gx,gy,gz,mx,my,mz,"
                 "temp,pressure,altitude,humidity,battRaw,lightRaw\n";

unsigned long lastTelemetryMs = 0;
String lastTelemetryRaw;
String lastSatelliteMessage = "BOOT";
int captureTokens = 0;
bool autoCaptureTokensGranted = false;
unsigned long lastTelemetryLogMs = 0;
unsigned long lastWifiReconnectAttemptMs = 0;
int csvRowCount = 0;

char uartLineBuf[320];
uint16_t uartLinePos = 0;
char hex2[3];

const char* wifiStatusText(wl_status_t status)
{
    switch (status)
    {
        case WL_IDLE_STATUS:    return "WL_IDLE_STATUS";
        case WL_NO_SSID_AVAIL:  return "WL_NO_SSID_AVAIL";
        case WL_SCAN_COMPLETED: return "WL_SCAN_COMPLETED";
        case WL_CONNECTED:      return "WL_CONNECTED";
        case WL_CONNECT_FAILED: return "WL_CONNECT_FAILED";
        case WL_CONNECTION_LOST:return "WL_CONNECTION_LOST";
        case WL_DISCONNECTED:   return "WL_DISCONNECTED";
        default:                return "WL_UNKNOWN";
    }
}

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

void sendFramedToUNO(const String& body)
{
    mySerial.print(body);
    mySerial.print('*');
    mySerial.print(toHex2(checksum8_cstr(body.c_str())));
    mySerial.print('\r');
    mySerial.flush();

    if (ENABLE_UART_TX_LOG)
    {
        Serial.print("[ESP32->UNO] ");
        Serial.println(body);
    }
}

void sendMsgToUNO(const String& msg)
{
    sendFramedToUNO("MSG!" + msg);
}

void sendCmdToUNO(const String& cmd)
{
    sendFramedToUNO("CMD!" + cmd);
}

void sendIpToUNO()
{
    if (WiFi.status() == WL_CONNECTED)
    {
        sendFramedToUNO("IP!" + WiFi.localIP().toString());
    }
}

void applyDefaultCredentials()
{
    ssid_1 = DEFAULT_SSID;
    password_1 = DEFAULT_PASSWORD;
    authUser_1 = DEFAULT_AUTH_USER;
    authPass_1 = DEFAULT_AUTH_PASS;
    deviceId_1 = "MIRA-Launchpad";

    ssid = ssid_1.c_str();
    password = password_1.c_str();
    authUser = authUser_1.c_str();
    authPass = authPass_1.c_str();
}

bool parseConfigBody(const char* body)
{
    if (strncmp(body, "CFG!", 4) != 0)
    {
        return false;
    }

    String s = String(body + 4);
    int p1 = s.indexOf('!');
    int p2 = s.indexOf('!', p1 + 1);
    int p3 = s.indexOf('!', p2 + 1);
    int p4 = s.indexOf('!', p3 + 1);
    if (p1 < 0 || p2 < 0 || p3 < 0)
    {
        return false;
    }

    ssid_1 = s.substring(0, p1);
    password_1 = s.substring(p1 + 1, p2);
    authUser_1 = s.substring(p2 + 1, p3);

    if (p4 >= 0)
    {
        authPass_1 = s.substring(p3 + 1, p4);
        deviceId_1 = s.substring(p4 + 1);
    }
    else
    {
        authPass_1 = s.substring(p3 + 1);
        deviceId_1 = "MIRA-Launchpad";
    }

    ssid_1.trim();
    password_1.trim();
    authUser_1.trim();
    authPass_1.trim();
    deviceId_1.trim();

    if (ssid_1.length() == 0 || password_1.length() == 0 || authUser_1.length() == 0 || authPass_1.length() == 0)
    {
        return false;
    }

    ssid = ssid_1.c_str();
    password = password_1.c_str();
    authUser = authUser_1.c_str();
    authPass = authPass_1.c_str();

    Serial.print("SSID : "); Serial.println(ssid);
    Serial.print("Password length : "); Serial.println(password_1.length());
    Serial.print("Auth User : "); Serial.println(authUser);
    return true;
}

bool waitForConfigFrame()
{
    unsigned long startMs = millis();

    while (millis() - startMs < UART_CFG_TIMEOUT_MS)
    {
        while (mySerial.available())
        {
            char c = (char)mySerial.read();
            if (c == '\r' || c == '\n')
            {
                if (uartLinePos == 0)
                {
                    continue;
                }

                uartLineBuf[uartLinePos] = '\0';
                uartLinePos = 0;

                char body[256];
                if (verifyFrameCstr(uartLineBuf, body, sizeof(body)) && parseConfigBody(body))
                {
                    Serial.println("UART config frame received");
                    return true;
                }

                Serial.print("Ignoring invalid config frame: ");
                Serial.println(uartLineBuf);
                continue;
            }

            if (uartLinePos < sizeof(uartLineBuf) - 1)
            {
                uartLineBuf[uartLinePos++] = c;
            }
            else
            {
                uartLinePos = 0;
            }
        }
        delay(10);
    }

    return false;
}

bool connectWifiWithRetry(uint8_t attempts, unsigned long timeoutMs)
{
    for (uint8_t attempt = 1; attempt <= attempts; attempt++)
    {
        WiFi.disconnect(true, true);
        delay(300);
        WiFi.mode(WIFI_STA);
        WiFi.begin(ssid, password);

        Serial.print("WiFi 연결 시도 ");
        Serial.print(attempt);
        Serial.print("/");
        Serial.print(attempts);
        Serial.print(" [");
        Serial.print(wifiStatusText(WiFi.status()));
        Serial.print("]");

        unsigned long wifiStart = millis();
        while (WiFi.status() != WL_CONNECTED && millis() - wifiStart < timeoutMs)
        {
            delay(500);
            Serial.print(".");
        }
        Serial.println();

        if (WiFi.status() == WL_CONNECTED)
        {
            Serial.println("WiFi 연결됨, IP: " + WiFi.localIP().toString());
            sendMsgToUNO("STA_OK");
            sendIpToUNO();
            return true;
        }

        Serial.print("WiFi 연결 실패 상태: ");
        Serial.println(wifiStatusText(WiFi.status()));
        sendMsgToUNO("STA_FAIL");
    }

    return false;
}

void writeJson(AsyncWebServerRequest* req, int code, const String& body)
{
    AsyncWebServerResponse* res = req->beginResponse(code, "application/json", body);
    res->addHeader("Access-Control-Allow-Origin", "*");
    req->send(res);
}

bool isAuthorized(AsyncWebServerRequest* req)
{
    if (!req->authenticate(authUser, authPass))
    {
        req->requestAuthentication();
        return false;
    }
    return true;
}

void handleOptions(AsyncWebServerRequest* req)
{
    AsyncWebServerResponse* res = req->beginResponse(204);
    res->addHeader("Access-Control-Allow-Origin", "*");
    res->addHeader("Access-Control-Allow-Methods", "GET,POST,OPTIONS");
    res->addHeader("Access-Control-Allow-Headers", "Authorization,Content-Type");
    req->send(res);
}

void appendCsvRow(const String& row)
{
    csvData += row;
    csvRowCount++;

    while (csvRowCount > MAX_CSV_ROWS)
    {
        const int headerEnd = csvData.indexOf('\n');
        if (headerEnd < 0)
        {
            break;
        }

        const int firstDataEnd = csvData.indexOf('\n', headerEnd + 1);
        if (firstDataEnd < 0)
        {
            csvData.remove(headerEnd + 1);
            csvRowCount = 0;
            break;
        }

        csvData.remove(headerEnd + 1, firstDataEnd - headerEnd);
        csvRowCount--;
    }
}

void grantCaptureTokens(int amount, const char* reason)
{
    if (amount <= 0)
    {
        return;
    }

    captureTokens += amount;
    if (captureTokens > MAX_CAPTURE_TOKENS)
    {
        captureTokens = MAX_CAPTURE_TOKENS;
    }

    Serial.print("Capture tokens granted: ");
    Serial.print(amount);
    Serial.print(" (");
    Serial.print(reason);
    Serial.print("), total=");
    Serial.println(captureTokens);
}

bool normalizeRtcPayload(const String& input, String& output)
{
    int values[6] = {0};
    int count = 0;
    String token;

    for (size_t i = 0; i < input.length(); i++)
    {
        char c = input[i];
        if (isdigit(static_cast<unsigned char>(c)))
        {
            token += c;
        }
        else if (token.length() > 0)
        {
            if (count >= 6) return false;
            values[count++] = token.toInt();
            token = "";
        }
    }

    if (token.length() > 0)
    {
        if (count >= 6) return false;
        values[count++] = token.toInt();
    }

    if (count != 6) return false;

    char buf[32];
    snprintf(buf, sizeof(buf), "%04d,%02d,%02d,%02d,%02d,%02d",
             values[0], values[1], values[2], values[3], values[4], values[5]);
    output = String(buf);
    return true;
}

void sendStatusJson(AsyncWebServerRequest* req)
{
    StaticJsonDocument<384> d;
    d["wifi_status"] = wifiStatusText(WiFi.status());
    d["wifi_connected"] = WiFi.status() == WL_CONNECTED;
    d["ip"] = WiFi.status() == WL_CONNECTED ? WiFi.localIP().toString() : "";
    d["capture_tokens"] = captureTokens;
    d["telemetry_age_ms"] = lastTelemetryMs == 0 ? -1 : (long)(millis() - lastTelemetryMs);
    d["last_satellite_message"] = lastSatelliteMessage;
    d["last_telemetry_size"] = lastTelemetryRaw.length();

    String out;
    serializeJson(d, out);
    writeJson(req, 200, out);
}

#define PWDN_GPIO_NUM    32
#define RESET_GPIO_NUM   -1
#define XCLK_GPIO_NUM     0
#define SIOD_GPIO_NUM    26
#define SIOC_GPIO_NUM    27
#define Y9_GPIO_NUM      35
#define Y8_GPIO_NUM      34
#define Y7_GPIO_NUM      39
#define Y6_GPIO_NUM      36
#define Y5_GPIO_NUM      21
#define Y4_GPIO_NUM      19
#define Y3_GPIO_NUM      18
#define Y2_GPIO_NUM       5
#define VSYNC_GPIO_NUM   25
#define HREF_GPIO_NUM    23
#define PCLK_GPIO_NUM    22

void initCamera()
{
    camera_config_t cfg = {.pin_pwdn       = PWDN_GPIO_NUM,
                           .pin_reset      = RESET_GPIO_NUM,
                           .pin_xclk       = XCLK_GPIO_NUM,
                           .pin_sscb_sda   = SIOD_GPIO_NUM,
                           .pin_sscb_scl   = SIOC_GPIO_NUM,
                           .pin_d7         = Y9_GPIO_NUM,
                           .pin_d6         = Y8_GPIO_NUM,
                           .pin_d5         = Y7_GPIO_NUM,
                           .pin_d4         = Y6_GPIO_NUM,
                           .pin_d3         = Y5_GPIO_NUM,
                           .pin_d2         = Y4_GPIO_NUM,
                           .pin_d1         = Y3_GPIO_NUM,
                           .pin_d0         = Y2_GPIO_NUM,
                           .pin_vsync      = VSYNC_GPIO_NUM,
                           .pin_href       = HREF_GPIO_NUM,
                           .pin_pclk       = PCLK_GPIO_NUM,
                           .xclk_freq_hz   = 20000000,
                           .ledc_timer     = LEDC_TIMER_0,
                           .ledc_channel   = LEDC_CHANNEL_0,
                           .pixel_format   = PIXFORMAT_JPEG,
                           .frame_size     = FRAMESIZE_HVGA,
                           .jpeg_quality   = 20,
                           .fb_count       = 1};
    esp_camera_init(&cfg);
}

bool parseTelemetryBody(const char* body)
{
    String r = String(body);

    int i1 = r.indexOf('!');
    int i2 = r.indexOf('!', i1 + 1);
    int i3 = r.indexOf('!', i2 + 1);
    if (i1 < 0 || i2 < 0 || i3 < 0)
    {
        return false;
    }

    String rtc = r.substring(0, i1);
    String mpu = r.substring(i1 + 1, i2);
    String bme = r.substring(i2 + 1, i3);
    String adc = r.substring(i3 + 1);

    int p[5];
    p[0] = rtc.indexOf(',');
    for (int j = 1; j < 5; j++)
    {
        p[j] = rtc.indexOf(',', p[j - 1] + 1);
    }
    if (p[0] < 0 || p[1] < 0 || p[2] < 0 || p[3] < 0 || p[4] < 0)
    {
        return false;
    }

    int q[8];
    q[0] = mpu.indexOf(':');
    for (int j = 1; j < 8; j++)
    {
        q[j] = mpu.indexOf(':', q[j - 1] + 1);
    }
    for (int j = 0; j < 8; j++)
    {
        if (q[j] < 0) return false;
    }

    int b1 = bme.indexOf(':');
    int b2 = bme.indexOf(':', b1 + 1);
    int b3 = bme.indexOf(':', b2 + 1);
    if (b1 < 0 || b2 < 0 || b3 < 0) return false;

    int c = adc.indexOf(':');
    if (c < 0) return false;

    dataBuf.year   = rtc.substring(0, p[0]);
    dataBuf.month  = rtc.substring(p[0] + 1, p[1]);
    dataBuf.day    = rtc.substring(p[1] + 1, p[2]);
    dataBuf.hour   = rtc.substring(p[2] + 1, p[3]);
    dataBuf.minute = rtc.substring(p[3] + 1, p[4]);
    dataBuf.second = rtc.substring(p[4] + 1);

    dataBuf.ax = mpu.substring(0, q[0]);
    dataBuf.ay = mpu.substring(q[0] + 1, q[1]);
    dataBuf.az = mpu.substring(q[1] + 1, q[2]);
    dataBuf.gx = mpu.substring(q[2] + 1, q[3]);
    dataBuf.gy = mpu.substring(q[3] + 1, q[4]);
    dataBuf.gz = mpu.substring(q[4] + 1, q[5]);
    dataBuf.mx = mpu.substring(q[5] + 1, q[6]);
    dataBuf.my = mpu.substring(q[6] + 1, q[7]);
    dataBuf.mz = mpu.substring(q[7] + 1);

    dataBuf.temp = bme.substring(0, b1);
    dataBuf.pressure = bme.substring(b1 + 1, b2);
    dataBuf.altitude = bme.substring(b2 + 1, b3);
    dataBuf.humidity = bme.substring(b3 + 1);

    dataBuf.battRaw = adc.substring(0, c);
    dataBuf.lightRaw = adc.substring(c + 1);

    appendCsvRow(dataBuf.year     + "," + dataBuf.month    + "," + dataBuf.day    + "," +
                 dataBuf.hour     + "," + dataBuf.minute   + "," + dataBuf.second + "," +
                 dataBuf.ax       + "," + dataBuf.ay       + "," + dataBuf.az     + "," +
                 dataBuf.gx       + "," + dataBuf.gy       + "," + dataBuf.gz     + "," +
                 dataBuf.mx       + "," + dataBuf.my       + "," + dataBuf.mz     + "," +
                 dataBuf.temp     + "," + dataBuf.pressure + "," + dataBuf.altitude + "," +
                 dataBuf.humidity + "," + dataBuf.battRaw  + "," + dataBuf.lightRaw + "\n");

    lastTelemetryMs = millis();
    lastTelemetryRaw = r;

    if (millis() - lastTelemetryLogMs >= TELEMETRY_LOG_PERIOD_MS)
    {
        lastTelemetryLogMs = millis();
        Serial.print("[TELEM RX] ");
        Serial.println(r);
    }

    if (!autoCaptureTokensGranted)
    {
        grantCaptureTokens(DEFAULT_CAPTURE_TOKEN_GRANT, "first-valid-telemetry");
        autoCaptureTokensGranted = true;
    }

    return true;
}

void processUnoBody(const char* body)
{
    if (strncmp(body, "MSG!", 4) == 0)
    {
        lastSatelliteMessage = String(body + 4);
        Serial.print("[UNO MSG] ");
        Serial.println(lastSatelliteMessage);
        return;
    }

    if (!parseTelemetryBody(body))
    {
        Serial.print("Invalid telemetry body: ");
        Serial.println(body);
    }
}

void pollUnoFrames()
{
    while (mySerial.available())
    {
        char c = (char)mySerial.read();

        if (c == '\r' || c == '\n')
        {
            if (uartLinePos > 0)
            {
                uartLineBuf[uartLinePos] = '\0';

                char body[280];
                if (verifyFrameCstr(uartLineBuf, body, sizeof(body)))
                {
                    processUnoBody(body);
                }
                else
                {
                    Serial.print("Invalid UART frame: ");
                    Serial.println(uartLineBuf);
                }
                uartLinePos = 0;
            }
            continue;
        }

        if (uartLinePos < sizeof(uartLineBuf) - 1)
        {
            uartLineBuf[uartLinePos++] = c;
        }
        else
        {
            uartLinePos = 0;
        }
    }
}

void setup()
{
    Serial.begin(115200);
    mySerial.begin(UART_BAUD, SERIAL_8N1, 14, 13);
    applyDefaultCredentials();

    Serial.print("UART baud : ");
    Serial.println(UART_BAUD);

    if (waitForConfigFrame())
    {
        Serial.println("Using UART credentials from UNO");
    }
    else
    {
        Serial.println("UART config timeout, using default credentials");
    }

    if (!connectWifiWithRetry(3, 10000UL))
    {
        Serial.println("초기 WiFi 연결 실패. loop에서 재시도합니다.");
    }

    initCamera();
    pinMode(4, OUTPUT);

    server.on("/data", HTTP_OPTIONS, handleOptions);
    server.on("/data", HTTP_GET, [](AsyncWebServerRequest* req)
    {
        if (!isAuthorized(req)) return;

        StaticJsonDocument<256> d;
        #define F(x) d[#x] = dataBuf.x
        F(year); F(month); F(day); F(hour); F(minute); F(second);
        F(ax); F(ay); F(az); F(gx); F(gy); F(gz);
        F(mx); F(my); F(mz);
        F(temp); F(pressure); F(altitude); F(humidity);
        F(battRaw); F(lightRaw);
        #undef F

        String out;
        serializeJson(d, out);
        AsyncWebServerResponse* res = req->beginResponse(200, "application/json", out);
        res->addHeader("Access-Control-Allow-Origin", "*");
        req->send(res);
    });

    server.on("/health", HTTP_OPTIONS, handleOptions);
    server.on("/health", HTTP_GET, [](AsyncWebServerRequest* req)
    {
        if (!isAuthorized(req)) return;
        sendStatusJson(req);
    });

    server.on("/rtc_reset", HTTP_OPTIONS, handleOptions);
    server.on("/rtc_reset", HTTP_POST, [](AsyncWebServerRequest* req)
    {
        if (!isAuthorized(req)) return;

        if (!req->hasParam("ts", true) && !req->hasParam("ts"))
        {
            writeJson(req, 400, "{\"ok\":false,\"error\":\"missing ts\"}");
            return;
        }

        String ts = req->hasParam("ts", true) ? req->getParam("ts", true)->value()
                                              : req->getParam("ts")->value();
        String rtcPayload;
        if (!normalizeRtcPayload(ts, rtcPayload))
        {
            writeJson(req, 400, "{\"ok\":false,\"error\":\"invalid ts format\"}");
            return;
        }

        sendCmdToUNO("RTC_SET!" + rtcPayload);
        lastSatelliteMessage = "RTC_SET_SENT";
        writeJson(req, 200, "{\"ok\":true}");
    });

    server.on("/token_grant", HTTP_OPTIONS, handleOptions);
    server.on("/token_grant", HTTP_POST, [](AsyncWebServerRequest* req)
    {
        if (!isAuthorized(req)) return;

        int amount = DEFAULT_CAPTURE_TOKEN_GRANT;
        if (req->hasParam("count", true))
        {
            amount = req->getParam("count", true)->value().toInt();
        }
        else if (req->hasParam("count"))
        {
            amount = req->getParam("count")->value().toInt();
        }

        if (amount <= 0)
        {
            writeJson(req, 400, "{\"ok\":false,\"error\":\"invalid count\"}");
            return;
        }

        grantCaptureTokens(amount, "dashboard");
        StaticJsonDocument<128> d;
        d["ok"] = true;
        d["capture_tokens"] = captureTokens;
        String out;
        serializeJson(d, out);
        writeJson(req, 200, out);
    });

    server.on("/cmd", HTTP_OPTIONS, handleOptions);
    server.on("/cmd", HTTP_POST, [](AsyncWebServerRequest* req)
    {
        if (!isAuthorized(req)) return;

        if (!req->hasParam("cmd", true) && !req->hasParam("cmd"))
        {
            writeJson(req, 400, "{\"ok\":false,\"error\":\"missing cmd\"}");
            return;
        }

        String cmd = req->hasParam("cmd", true) ? req->getParam("cmd", true)->value()
                                                : req->getParam("cmd")->value();
        cmd.trim();

        if (cmd.startsWith("GRANT_TOKENS"))
        {
            int amount = DEFAULT_CAPTURE_TOKEN_GRANT;
            int idx = cmd.lastIndexOf(' ');
            if (idx > 0)
            {
                amount = cmd.substring(idx + 1).toInt();
            }
            if (amount <= 0)
            {
                writeJson(req, 400, "{\"ok\":false,\"error\":\"invalid token amount\"}");
                return;
            }

            grantCaptureTokens(amount, "cmd");
            sendStatusJson(req);
            return;
        }

        if (cmd.startsWith("RTC_SET "))
        {
            String rtcPayload;
            if (!normalizeRtcPayload(cmd.substring(8), rtcPayload))
            {
                writeJson(req, 400, "{\"ok\":false,\"error\":\"invalid RTC payload\"}");
                return;
            }
            sendCmdToUNO("RTC_SET!" + rtcPayload);
            lastSatelliteMessage = "RTC_SET_SENT";
            writeJson(req, 200, "{\"ok\":true}");
            return;
        }

        if (cmd == "UNO_LED_ON")
        {
            sendCmdToUNO("LED_ON");
            writeJson(req, 200, "{\"ok\":true}");
            return;
        }

        if (cmd == "UNO_LED_OFF")
        {
            sendCmdToUNO("LED_OFF");
            writeJson(req, 200, "{\"ok\":true}");
            return;
        }

        writeJson(req, 400, "{\"ok\":false,\"error\":\"unknown cmd\"}");
    });

    server.on("/capture", HTTP_OPTIONS, handleOptions);
    server.on("/capture", HTTP_GET, [](AsyncWebServerRequest* req)
    {
        if (!isAuthorized(req)) return;

        if (captureTokens <= 0)
        {
            AsyncWebServerResponse* res = req->beginResponse(429, "text/plain", "capture token required");
            res->addHeader("Access-Control-Allow-Origin", "*");
            req->send(res);
            return;
        }

        camera_fb_t* fb = esp_camera_fb_get();
        if (fb == nullptr)
        {
            AsyncWebServerResponse* res = req->beginResponse(500, "text/plain", "Camera capture failed");
            res->addHeader("Access-Control-Allow-Origin", "*");
            req->send(res);
            return;
        }

        captureTokens--;
        AsyncWebServerResponse* res = req->beginResponse(
            "image/jpeg",
            fb->len,
            [fb](uint8_t* buffer, size_t maxLen, size_t index) -> size_t
            {
                if (index >= fb->len) return 0;
                size_t remaining = fb->len - index;
                size_t toCopy = remaining < maxLen ? remaining : maxLen;
                memcpy(buffer, fb->buf + index, toCopy);
                if (index + toCopy >= fb->len)
                {
                    esp_camera_fb_return(fb);
                }
                return toCopy;
            });
        res->addHeader("Access-Control-Allow-Origin", "*");
        res->addHeader("X-Capture-Tokens-Remaining", String(captureTokens));
        req->send(res);
    });

    server.on("/flash_on", HTTP_OPTIONS, handleOptions);
    server.on("/flash_on", HTTP_GET, [](AsyncWebServerRequest* req)
    {
        if (!isAuthorized(req)) return;
        digitalWrite(4, HIGH);
        AsyncWebServerResponse* res = req->beginResponse(204);
        res->addHeader("Access-Control-Allow-Origin", "*");
        req->send(res);
    });

    server.on("/flash_off", HTTP_OPTIONS, handleOptions);
    server.on("/flash_off", HTTP_GET, [](AsyncWebServerRequest* req)
    {
        if (!isAuthorized(req)) return;
        digitalWrite(4, LOW);
        AsyncWebServerResponse* res = req->beginResponse(204);
        res->addHeader("Access-Control-Allow-Origin", "*");
        req->send(res);
    });

    server.on("/uno_led_on", HTTP_OPTIONS, handleOptions);
    server.on("/uno_led_on", HTTP_GET, [](AsyncWebServerRequest* req)
    {
        if (!isAuthorized(req)) return;
        sendCmdToUNO("LED_ON");
        AsyncWebServerResponse* res = req->beginResponse(204);
        res->addHeader("Access-Control-Allow-Origin", "*");
        req->send(res);
    });

    server.on("/uno_led_off", HTTP_OPTIONS, handleOptions);
    server.on("/uno_led_off", HTTP_GET, [](AsyncWebServerRequest* req)
    {
        if (!isAuthorized(req)) return;
        sendCmdToUNO("LED_OFF");
        AsyncWebServerResponse* res = req->beginResponse(204);
        res->addHeader("Access-Control-Allow-Origin", "*");
        req->send(res);
    });

    server.on("/export_csv", HTTP_OPTIONS, handleOptions);
    server.on("/export_csv", HTTP_GET, [](AsyncWebServerRequest* req)
    {
        if (!isAuthorized(req)) return;
        AsyncWebServerResponse* res = req->beginResponse(200, "text/csv", csvData);
        res->addHeader("Access-Control-Allow-Origin", "*");
        req->send(res);
    });

    server.begin();
}

void loop()
{
    if (WiFi.status() != WL_CONNECTED && millis() - lastWifiReconnectAttemptMs >= WIFI_RETRY_PERIOD_MS)
    {
        lastWifiReconnectAttemptMs = millis();
        Serial.println("[WiFi] 재연결 시도");
        if (connectWifiWithRetry(1, 8000UL))
        {
            sendIpToUNO();
        }
    }

    pollUnoFrames();
}
