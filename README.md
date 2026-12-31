<div align="center">

# 🛰️ MIRA Space **Level-1 Kit**
**Mira-Launchpad-v1.0.5 Firmware**

(ESP32-CAM satellite firmware + dashboard HTTP API)

[![License](https://img.shields.io/badge/License-MS--NC--1.0-121212)]()

[![Board](https://img.shields.io/badge/Board-AI%20Thinker%20ESP32--CAM-2ea44f)]()
[![Firmware](https://img.shields.io/badge/Firmware-Mira--Launchpad--v1.0.5-blue)]()
[![AHRS](https://img.shields.io/badge/AHRS-9--axis%20%2F%206--axis-ff69b4)]()
[![API](https://img.shields.io/badge/API-HTTP%20%2Fapi%2Fv1-informational)]()

**English** · **[한국어](README.ko.md)**

</div>

---

## 📌 Overview (ENG)

**Mira-Launchpad-v1.0.5** is the current flight/education firmware for the MIRA Launchpad Level 1 KIT (ML105), a 1U CubeSat assembly kit. A single ESP32-CAM reads every sensor on the main PCB, runs attitude fusion, drives the camera and LEDs, talks to a peer satellite over an external Bluetooth module, and serves the mission-control dashboard API over its own Wi-Fi access point.

- Attitude: **MPU9250** (9-axis, magnetometer included) ships as standard; the firmware also auto-detects **MPU6500** (6-axis, no magnetometer) by `WHO_AM_I` (`0x71` = MPU9250, `0x70` = MPU6500).
- Environment: BME280 (temperature / humidity / pressure), DS3231 RTC, ToF distance sensor, TCS34725 color sensor, 4× CdS light sensors, solar-panel INA power monitor.
- Camera: OV3660 ships first (OV2640 may be fitted when OV3660 stock runs out); the firmware reports the actual sensor PID.
- Dashboard: HTTP API under `/api/v1/*`, session-cookie login for the local dashboard, plus CORS + token-header authentication for the single-file HTML dashboard.

> Dashboard repository: [MIRA-SPACE-Inc/MIRA-Lv1-KIT-Dashboard](https://github.com/MIRA-SPACE-Inc/MIRA-Lv1-KIT-Dashboard)

---

## 🧭 Table of Contents
- [📌 Overview (ENG)](#-overview-eng)
- [✨ Features](#-features)
- [🧩 System Diagram](#-system-diagram)
- [🔌 Hardware & Wiring](#-hardware--wiring)
- [🗂 Firmware Layout](#-firmware-layout)
- [🛠 Setup & Build](#-setup--build)
- [🌐 Boot & Network Behavior](#-boot--network-behavior)
- [📡 HTTP API](#-http-api)
- [🎥 Camera](#-camera)
- [🔐 Telemetry Protocol](#-telemetry-protocol)
- [🧮 AHRS & Calibration](#-ahrs--calibration)
- [🛡 Security Notes](#-security-notes)
- [🧰 Troubleshooting](#-troubleshooting)
- [🗃 Directory](#-directory)
- [📜 License (summary)](#-license-summary)
- [🛤 Roadmap](#-roadmap)

---

## ✨ Features

- **Boot calibration first**: on power-on, before attitude fusion starts, the firmware collects still samples (300 samples; waits up to 12 s if the satellite is moving) and initializes roll/pitch — and yaw on MPU9250 — from the measured pose, so the dashboard starts settled instead of drifting.
- **Drift-resistant stillness detection**: stationary state is judged from raw sample scatter, not bias magnitude, so a still satellite can always re-estimate gyro bias online. No strong smoothing or deadband hides real motion.
- **Dual IMU support**: MPU9250 runs 9-axis fusion with magnetometer; MPU6500 runs 6-axis fusion with relative yaw and blank magnetometer fields. Saved calibration records the IMU model, so swapping modules never applies the other chip's bias.
- **Camera tokens**: 10 photo tokens at every power-on; one token is spent per successful capture, and tokens can be refilled from the dashboard without rebooting.
- **Safe mode**: restricts the satellite to minimal telemetry (CdS, battery/power, temperature, RTC/uptime, magnetometer when present, camera tokens), turns LEDs off except a red double-blink status LED, and keeps Wi-Fi/HTTP available for release. Rebooting also exits safe mode.
- **External Bluetooth (BoT-nLE523)**: main satellite (collector) / sub satellite roles are selected from the dashboard on the same firmware; satellites exchange `MIRA1` frames every second. The ESP32 built-in BLE is not used, so Bluetooth and camera work at the same time.
- **Unique names by default**: BLE name `MIRA-XXX` and AP name `MIRA-SAT-XXX` are generated per satellite from the ESP32 MAC, so two satellites never share a default name. Role, BLE name, and AP settings persist in NVS.
- **CORS + token authentication**: allowed origins only (`null` for `file://`, localhost, private-IP origins) are reflected; login can return a session token for the `X-Mira-Token` header, so the single-file HTML dashboard can connect directly. Cookie login remains for the local Vite dashboard.

> [!WARNING]
> **ESP32/ESP32-CAM supports 2.4 GHz only (802.11 b/g/n).** The satellite creates its own access point; connect the PC to the satellite AP (`MIRA-SAT-XXX`) to use the dashboard. A PC without Wi-Fi needs a USB Wi-Fi dongle.

---

## 🧩 System Diagram

```mermaid
%%{init: {'flowchart': {'htmlLabels': false}} }%%
flowchart LR
  subgraph SAT[ML105 Satellite - ESP32-CAM]
    IMU[MPU9250 / MPU6500]
    BME[BME280]
    RTC[DS3231 RTC]
    TOF[ToF distance]
    COL[TCS34725 color]
    CDS[CdS x4]
    CAM[OV3660 / OV2640]
    INA[Solar INA monitor]
    BLE[BoT-nLE523 external BLE]
    API[HTTP API /api/v1]
  end

  IMU --> API
  BME --> API
  RTC --> API
  TOF --> API
  COL --> API
  CDS --> API
  INA --> API
  CAM --> API
  BLE -->|MIRA1 frames| API
  API -->|Wi-Fi AP MIRA-SAT-XXX| DASH[Mission-control dashboard]
```

---

## 🔌 Hardware & Wiring

**Level 1 KIT main parts**

- ESP32-CAM (AI Thinker pinout) on the main PCB
- MPU9250 attitude sensor (MPU6500 also supported), BME280, DS3231 RTC
- ToF distance sensor, TCS34725 color sensor, 4× CdS light sensors
- OV3660 camera module (OV2640 may be fitted), solar panel with INA power monitor
- External Bluetooth module BoT-nLE523, 3,000 mAh lithium-polymer battery
- Sensor I2C bus: SDA GPIO13, SCL GPIO14; camera SCCB: SDA GPIO26, SCL GPIO27

Pin assignments, addresses, and board options live in `BoardConfig.h`. Read that file before changing wiring.

---

## 🗂 Firmware Layout

```bash
Mira-Launchpad-v1.0.5/
  Mira-Launchpad-v1.0.5.ino   # main sketch: sensors, AHRS, API, BLE, safe mode
  BoardConfig.h               # pins, addresses, AP/login defaults, options
  Camera.cpp / Camera.h       # camera capture and tokens
  DashboardHttp.cpp / .h      # dashboard HTTP, CORS, token authentication
  DashboardProbe.cpp / .h     # dashboard connection probe
  ExtBleProtocol.h            # external BLE (BoT-nLE523) protocol
  SatelliteBle.cpp / .h       # main/sub satellite link
  SensorChecks.h              # sensor identity checks (WHO_AM_I etc.)
  SensorJob.h                 # single-owner sensor task
  ColorMap.h                  # color-sensor mapping
  WhiteCalibration.h          # color white reference
  SccbRetry.cpp               # camera SCCB retry
  web_assets.h                # embedded web assets
README.md
README.ko.md
CODE_OF_CONDUCT.md
LICENSE.md
```

The sketch folder, sketch file, and firmware name are all **Mira-Launchpad-v1.0.5**. Keep them identical when copying the folder.

---

## 🛠 Setup & Build

### ESP32-CAM (Arduino IDE)

- Board: **AI Thinker ESP32-CAM**
- Libraries: **ArduinoJson**, **Adafruit BME280** (with Adafruit Unified Sensor); everything else is in the ESP32 core
- Open `Mira-Launchpad-v1.0.5/Mira-Launchpad-v1.0.5.ino` and upload
- Serial monitor: 115200 baud; the boot log prints `Firmware: Mira-Launchpad-v1.0.5`

> [!IMPORTANT]
> **Passwords**: the dashboard password (`HTTP_PASSWORD` in `BoardConfig.h`) must be **different from the Wi-Fi password (`AP_PASSWORD`) and at least 8 characters**. If this rule is not met, Wi-Fi still works but the HTTP API stays off and dashboard login fails. Replacing the whole firmware folder resets `BoardConfig.h` passwords to the file defaults, so set them again after every replacement. Change the defaults before use and never commit your real passwords.

---

## 🌐 Boot & Network Behavior

1. Power on with the satellite still on the desk. Boot calibration runs first (`AHRS boot calibration: keep the satellite still`); if it is moving, the firmware waits for stillness for up to 12 s.
2. The satellite starts its Wi-Fi AP (`MIRA-SAT-XXX`, default address `192.168.4.1`) and the HTTP API.
3. Connect the PC to the satellite AP, then open the dashboard and log in with the dashboard ID/password. The dashboard finds the satellite address automatically — there is no IP input field.

Role (main/sub), BLE name, and AP name/password can be changed from the dashboard and persist in NVS across reboots.

---

## 📡 HTTP API

Base: `http://192.168.4.1/api/v1/*` (address may differ if changed in `BoardConfig.h`).

- Login session cookie for the local dashboard; `X-Mira-Token` header token for the single-file HTML dashboard
- CORS reflects allowed origins only (`null`, localhost, private IP); public website origins are rejected
- Most changing commands are dashboard-only and require the `X-Mira-Client: dashboard` header plus a valid session/token, so opening a URL in the address bar will not execute them

Representative endpoints:

| Endpoint | Description |
|---|---|
| `GET /api/v1/telemetry` | full telemetry raw line (T line, 152 fields) |
| `GET /api/v1/attitude` | fast attitude raw line (A line, 24 fields) |
| `GET /api/v1/calib/status` | calibration state, safe mode, IMU model (`imu{model,who_am_i,has_magnetometer,filter,status}`) |
| `GET /api/v1/ble/ext/status` | external Bluetooth state, peer satellite, received text/telemetry |
| `GET /api/v1/session` | login session check (`204` valid, `401` expired/none) |
| `POST /api/v1/camera/tokens/refill` | refill camera tokens to 10 |
| `POST /api/v1/system/safe-mode` | enter/release safe mode |

In safe mode, capture, LED, color, calibration, and external BLE commands may be rejected with `409 safe_mode`. Magnetometer calibration on MPU6500 returns `409 magnetometer_not_present`.

---

## 🎥 Camera

- 10 tokens at power-on, one spent per successful capture, `403` when exhausted until refilled
- The dashboard preview and capture archive are shown mirrored (left-right); downloaded originals are unchanged
- The actual fitted module (OV3660/OV2640) is reported from the sensor PID

---

## 🔐 Telemetry Protocol

- **A line** (fast attitude): 24 fields
- **T line** (full telemetry): 152 fields; field 150 = remaining camera tokens, 151 = total tokens, 152 = `safe_mode`
- Peer satellites exchange `MIRA1` frames over external Bluetooth every second

---

## 🧮 AHRS & Calibration

- MPU9250: 9-axis fusion with magnetometer; MPU6500: 6-axis fusion, relative yaw
- Boot calibration measures gyro bias from still samples before fusion and initializes attitude from gravity (and magnetometer yaw on MPU9250)
- Manual calibration from the dashboard: gyro, accelerometer six-face, magnetometer (MPU9250 only), color white, ToF offset, CdS dark baseline, altitude reference, RTC
- Calibration is stored in NVS with the IMU model recorded; a different model's saved values are discarded and re-measured
- Manual gyro calibration ends as `failed_timeout` after 30 s if still samples cannot be collected

---

## 🛡 Security Notes

- Change the default AP and dashboard passwords before use; keep them different, dashboard password at least 8 characters
- No TLS on the satellite AP; do not expose the satellite directly to the public internet
- An HTTPS-hosted dashboard cannot fetch the satellite's HTTP API (mixed content). Use the local dashboard, the single-file HTML dashboard, or an HTTP page on the same network

---

## 🧰 Troubleshooting

- **Wi-Fi connects but dashboard login fails** → check the password rule above (`HTTP_PASSWORD` ≠ `AP_PASSWORD`, at least 8 characters)
- **Attitude drifts while still** → power on with the satellite still on the desk and watch the boot-calibration serial log; run gyro calibration from the dashboard
- **Peer satellite not listed** → the sub satellite waits for connection, so an empty list on the sub side before connecting is normal; confirm the two satellites have different roles (main/sub)
- **Camera capture rejected** → check remaining tokens (refill from the dashboard) and safe mode
- **Dashboard cannot find the satellite** → confirm the PC is connected to the satellite AP (`MIRA-SAT-XXX`) and the satellite is powered

---

## 🗃 Directory

```bash
Mira-Launchpad-v1.0.5/   # current firmware (this release)
MIRA_Lv1_Software/       # earlier ESP32/UNO sketches (kept for reference)
README.md
README.ko.md
CODE_OF_CONDUCT.md
LICENSE.md
```

---

## 📜 License (summary)

MiraSpace Non-Commercial Open License (MS-NC-1.0)
Use/modify/fork/distribute for non-commercial purposes with attribution.
Commercial use requires prior written permission from MiraSpace.
See [LICENSE.md](LICENSE.md) for the complete terms.

---

## 🛤 Roadmap

- Level 2 KIT: 1–3 km communications experiment (planned 2027)
- Level 3: sounding-rocket launch experiment to about 2 km
- Level 4: team stratospheric exploration
- Level 5: Earth low-orbit mission

<div align="center">

Last updated: 2026-12-31 (KST) · © 2026 MiraSpace Inc.

</div>
