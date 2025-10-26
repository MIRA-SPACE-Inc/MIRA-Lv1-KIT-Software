<div align="center">

# 🛰️ MIRA Space **Level-1 Kit**  
**ESP32-CAM ↔ Arduino UNO Bridge** 

(AHRS + JSON API + MJPEG + AP Fallback)


[![License](https://img.shields.io/badge/License-MS--NC--1.0-121212)]()


[![Board](https://img.shields.io/badge/Board-AI%20Thinker%20ESP32--CAM-2ea44f)]()
[![Core](https://img.shields.io/badge/ESP32%20Core-2.0.17-blue)]()
[![AHRS](https://img.shields.io/badge/AHRS-Madgwick-ff69b4)]()
[![API](https://img.shields.io/badge/API-JSON%20%2B%20MJPEG-informational)]()

**English** · **[한국어](README.ko.md)**

</div>

---

## 📌 Overview (ENG)

**MIRA Level-1 Kit** bridges an Arduino UNO sensor stack (RTC + 9-DoF IMU + BME280 + ADC) to an **ESP32-CAM** that:
- serves a **JSON Telemetry/Control API on `:80`** (via `ESPAsyncWebServer`),
- streams **MJPEG on `:81/stream`** (via `esp_http_server`),
- computes **Madgwick AHRS** from UNO’s IMU data,
- and falls back to **AP mode** if STA Wi-Fi fails.

> Purpose-built for classroom → lab → field demos, and as the jump-off for our L2/L3 kits and sounding-rocket tests.

---

## 🧭 Table of Contents
- [🛰️ MIRA Space **Level-1 Kit**](#️-mira-space-level-1-kit)
  - [📌 Overview (ENG)](#-overview-eng)
  - [🧭 Table of Contents](#-table-of-contents)
  - [✨ Features](#-features)
  - [🧩 System Diagram](#-system-diagram)
  - [🔌 Hardware \& Wiring](#-hardware--wiring)
    - [**UART link**](#uart-link)
  - [🗂 Firmware Layout](#-firmware-layout)
  - [🛠 Setup \& Build](#-setup--build)
    - [ESP32-CAM (Arduino IDE)](#esp32-cam-arduino-ide)
    - [UNO (Arduino IDE)](#uno-arduino-ide)
  - [🌐 Boot \& Network Behavior](#-boot--network-behavior)
  - [📡 HTTP API (:80)](#-http-api-80)
    - [Endpoints](#endpoints)
  - [🎥 MJPEG Stream (:81/stream)](#-mjpeg-stream-81stream)
  - [🔐 Serial Frame Protocol](#-serial-frame-protocol)
    - [Telemetry frame](#telemetry-frame)
    - [Config bootstrap (optional)](#config-bootstrap-optional)
  - [🧮 AHRS \& Units](#-ahrs--units)
    - [Units](#units)
  - [📄 CSV Logger](#-csv-logger)
  - [🛡 Security Notes](#-security-notes)
  - [🧰 Troubleshooting](#-troubleshooting)
  - [🗃 Directory](#-directory)
  - [📜 License (summary)](#-license-summary)
  - [🛤 Roadmap](#-roadmap)

---

## ✨ Features

- **Dual servers**
  - `:80` JSON/Control via **ESPAsyncWebServer**
  - `:81/stream` MJPEG via **esp_http_server** (separate module)
- **AP fallback** if STA connect fails  
  SSID `MIRA-KIT-XXXX` (XXXX = last 4 hex of MAC), PW `MIRAspace123`, IP `192.168.4.1`
- **Basic Auth** for protected endpoints (default `MIRASat2` / `124512412`)
- **Madgwick AHRS** on ESP32 with gyro bias auto-cal (~2 s)
- **CSV buffer** (in-RAM, downloadable, rolling truncation)
- **UART bridge** (UNO ↔ ESP32) at **38400 bps** (ESP RX=GPIO14, TX=GPIO13)
- **LED controls**: ESP32-CAM flash (GPIO4) and UNO LED (D5) via serial

---

> [!WARNING]
> **ESP32/ESP32-CAM supports 2.4 GHz only (802.11 b/g/n).** Connecting to **5 GHz (802.11 ac/ax)** SSIDs will fail or be unstable.

**Recommended Router/AP Settings**
- Use a **2.4 GHz–only SSID** (e.g., `MyLab_2G`).
- If **Smart Connect / band steering** is enabled, **split** 2.4/5 GHz into separate SSIDs.
- Channel **1/6/11**, bandwidth **20 MHz**.
- Security **WPA2-PSK** (avoid WPA3-only).
- Disable “Wi-Fi 6 only” on 2.4 GHz; keep **b/g/n compatibility** enabled.
- Avoid captive portal / Enterprise (EAP); use simple PSK.
- If STA fails and AP fallback starts, recheck SSID/password and confirm the **2.4 GHz** band.


## 🧩 System Diagram

```mermaid
%%{init: {'flowchart': {'htmlLabels': false}} }%%
flowchart LR
  subgraph UNO[Arduino UNO 5V]
    RTC[DS3231 RTC]
    IMU[MPU9250 I2C]
    BME[BME280 I2C]
    ADC1[Battery A0]
    ADC2[Light A1]
    SS[SoftSerial RX7 TX4]
    LEDU[LED D5]
  end

  subgraph ESP[ESP32-CAM 3.3V]
    CAM[OV2640]
    AHRS[Madgwick AHRS]
    API[AsyncWebServer :80 JSON]
    MJPEG[esp_http_server :81/stream]
    NVS[Preferences NVS]
    FLASH[Flash GPIO4]
  end

  RTC --> UNO
  IMU --> UNO
  BME --> UNO
  ADC1 --> UNO
  ADC2 --> UNO
  SS -->|framed_38400| ESP
  ESP -->|AHRS_RPY_quat| API
  CAM --> MJPEG
  API -->|config_save| NVS
  API --> FLASH
  API -->|serial_1_or_0| LEDU
```


## 🔌 Hardware & Wiring

**Typical L1 BOM**
- ESP32-CAM (AI Thinker pinout)
- Arduino UNO (or UNO-compatible 5V)
- DS3231 RTC (I2C), MPU9250 (I2C), Seeed BME280 (I2C)
- LDR -> A1 (voltage divider), Battery sense -> A0 (e.g., R1=100k, R2=100k sample)
- LED on UNO D5
- Level shifter / resistor divider for UNO->ESP32 UART (required)
- I2C (UNO): A4 = SDA, A5 = SCL (add pull-ups if missing)


<div align="center">

### **UART link**

| Direction          | UNO Pin               | ESP32-CAM Pin | Note            |
|-------------------|-----------------------|---------------|-----------------|
| UNO -> ESP32 (TX) | Pin 4 (SoftSerial TX) | GPIO14 (RX)   | Shift to 3.3 V! |
| ESP32 -> UNO (TX) | GPIO13 (TX)           | Pin 7 (RX)    | 3.3 V is OK     |
| GND               | GND                   | GND           | Common ground   |

</div>

**Warning**  
Do not feed 5 V directly into ESP32 pins. Use a divider (e.g., 10k/20k) or a bidirectional level shifter.

**ESP32-CAM pins used**

```css
PWDN 32, XCLK 0, SIOD 26, SIOC 27,
Y2 5, Y3 18, Y4 19, Y5 21, Y6 36, Y7 39, Y8 34, Y9 35,
VSYNC 25, HREF 23, PCLK 22, FLASH 4, RESET -1
```

## 🗂 Firmware Layout

--- 
```bash
MIRA_Lv1_Software/
  MIRA_Launchpad_ESP32/
    MIRA_Launchpad_ESP32.ino          # JSON API, AHRS, AP/STA, CSV, routes
    stream_server.cpp                 # MJPEG server (esp_http_server)
    stream_server.h                   # void start_stream_server();
  MIRA_Launchpad_Uno/
    MIRA_Launchpad_Uno.ino            # RTC/IMU/BME/ADC sampling + framed UART
CODE_OF_CONDUCT.md
LICENSE.md
README.ko.md
README.md
```

We only include `esp_http_server.h` in `stream_server.cpp` (not in `MIRA_Launchpad_ESP32.ino`) to avoid symbol conflicts.


## 🛠 Setup & Build
### ESP32-CAM (Arduino IDE)
• ESP32 core: 2.0.17 (tested)
• Board: AI Thinker ESP32-CAM
• PSRAM: Enabled
• Upload: 115200 (or your stable value)
• Libraries: ESPAsyncWebServer, AsyncTCP, ArduinoJson, MadgwickAHRS
  (plus built-ins: Preferences, SPIFFS, FS, esp_camera)

### UNO (Arduino IDE)

• Libraries: RTClib (Adafruit), FaBo9Axis_MPU9250, Seeed_BME280, SoftwareSerial
• Serial: 115200 (USB monitor), 38400 (SoftwareSerial to ESP32)


## 🌐 Boot & Network Behavior
UNO boots → IMU bias calibration (`CALIB_SAMPLES=200`) → periodic sampling.

If you set these in UNO sketch:

```cpp
const char* CFG_WIFI_SSID="YourSSID";
const char* CFG_WIFI_PASS="YourPass";
const char* CFG_AUTH_USER="user";
const char* CFG_AUTH_PASS="pass";
const char* CFG_DEVICE_ID="MIRA-L1-KIT";
```

UNO sends `CFG!ssid!pass!user!apass!devid*CS\r` once to ESP32.

ESP32 loads NVS and attempts STA for 10 s; on failure → AP

SSID: `MIRA-KIT-XXXX`, PW: `SATPassword`, IP: `192.168.X.X`

## 📡 HTTP API (:80)
Auth: All endpoints except `/` require Basic Auth (default `SATName` / `SATPassword`).
CORS: `Access-Control-Allow-Origin: *` and `Access-Control-Allow-Private-Network: true`.

### Endpoints

• `GET /` → `OK <device_id>` (no auth)

• `GET /health` → `{ ip, rssi, uptime_ms, device_id }`

• `GET /data` → latest telemetry + AHRS (roll/pitch/yaw + quaternion)

• `GET /capture` → one JPEG

• `GET /export_csv` → CSV dump (RAM)

• `GET /config` → config (password masked)

• `POST /config` (raw JSON) → save to NVS; reboot to apply

• `POST /start_ap` → start AP immediately

• `POST /reboot` → reboot

• `GET /flash_on` / `GET /flash_off` → ESP32-CAM flash LED

• `GET /uno_led_on` / `GET /uno_led_off` → serial '1'/'0' to UNO

Examples

```bash
USER="MIRASat1"; PASS="123456789"; HOST="http://192.168.4.1"

curl -u "$USER:$PASS" "$HOST/health"
curl -u "$USER:$PASS" "$HOST/data"
curl -u "$USER:$PASS" "$HOST/capture" -o frame.jpg
curl -u "$USER:$PASS" "$HOST/export_csv" -o log.csv

curl -u "$USER:$PASS" -H "Content-Type: application/json" \
  -d '{"ssid":"LabWiFi","pass":"SuperSecret","user":"mira","apass":"mira123","devid":"MIRA-L1-01"}' \
  "$HOST/config"

curl -u "$USER:$PASS" -X POST "$HOST/reboot"
```


## 🎥 MJPEG Stream (:81/stream)


• URL: `http://<ip>:81/stream`

• Loop delay: `vTaskDelay(30)` → ~30–33 fps

• Easiest embed: `<img src="http://<ip>:81/stream">`


## 🔐 Serial Frame Protocol
### Telemetry frame

```php-template
<RTC> ! <MPU> ! <BME> ! <ADC> * <CS>\r
<RTC> = YYYY,MM,DD,hh,mm,ss

<MPU> = ax:ay:az:gx:gy:gz:mx:my:mz (floats)

<BME> = temp:pressure_hPa:altitude_m:humidity_%

<ADC> = battRaw:lightRaw (ints 0–1023)

<CS> = XOR-8 of body, printed as 2 hex chars
```

### Config bootstrap (optional)

```objectivec
CFG!ssid!pass!user!apass!devid*CS\r
```
Upon receipt, ESP32 saves immediately to NVS.


## 🧮 AHRS & Units
ESP32 runs Madgwick at nominal 100 Hz (`ahrs.begin(100)`), fed by latest UNO values.

• Gyro bias: ESP32 averages first 200 samples (~2 s). UNO also subtracts its bias by default; you may disable one side.

• Optional mag calibration: set `magCalEnabled=true` and fill `magOffset*` / `magScale*`.

• Output: Roll/Pitch/Yaw (deg) + quaternion `{qw,qx,qy,qz}`.

### Units

• Accel: g

• Gyro: deg/s

• Mag: µT

• Temp: °C

• Pressure: hPa

• Alt: m

• RH: %

ADC: raw (UNO @5V). See `battVoltFromRaw()` for battery volts.


## 📄 CSV Logger
In-RAM String capped at 60,000 chars; oldest half is truncated on overflow.

Download via `GET /export_csv`.

Not persisted to SPIFFS (SPIFFS mounted for future use).


## 🛡 Security Notes
Change default credentials immediately.

No TLS by default; avoid exposing device directly to the public internet.

Mixed-content rules: HTTPS dashboards often cannot fetch HTTP device streams. Use same-scheme HTTP locally or proxy.


## 🧰 Troubleshooting
`/health` not working → It’s auth-protected. Use `curl -u user:pass`.

camera no frame → Check PSRAM, power stability, ribbon seating, frame size, and lighting.

No serial data → 38400 both sides, shift UNO→ESP32 to 3.3 V, common GND.

AP didn’t appear → Wait full 10 s STA timeout or POST `/start_ap`.

CORS/Private Network → For HTTPS dashboards, use a local proxy or serve dashboard over HTTP on the same LAN.


## 🗃 Directory
```css
MIRA_Lv1_Software/
  MIRA_Launchpad_ESP32/
    MIRA_Launchpad_ESP32.ino
    stream_server.cpp
    stream_server.h
  MIRA_Launchpad_Uno/
    MIRA_Launchpad_Uno.ino
CODE_OF_CONDUCT.md
LICENSE.md
README.ko.md
README.md
```


## 📜 License (summary)
MiraSpace Non-Commercial Open License (MS-NC-1.0)
Use/modify/fork/distribute for non-commercial purposes with attribution.
Commercial use requires prior written permission from MiraSpace.
See [LICENSE.md](LICENSE.md) for the complete terms.


## 🛤 Roadmap
• L1 web dashboard (React/TS): live telemetry, attitude cube, MJPEG viewer

• L2–L3: STM32 OBC, ground station kit, long-range links (433/920 MHz)

• Sounding-rocket separation & recovery tests

• Global education programs and challenges



<div align="center">

Last updated: 2025-10-26 (KST) · © 2025 MiraSpace Inc.

</div>