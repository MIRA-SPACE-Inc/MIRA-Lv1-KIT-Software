<div align="center">

# 🛰️ MIRA Space **Level-1 Kit**  
**ESP32-CAM ↔ Arduino UNO 브리지**

(AHRS + JSON API + MJPEG + AP Fallback)

[![License](https://img.shields.io/badge/License-MS--NC--1.0-121212)]()


[![Board](https://img.shields.io/badge/Board-AI%20Thinker%20ESP32--CAM-2ea44f)]()
[![Core](https://img.shields.io/badge/ESP32%20Core-2.0.17-blue)]()
[![AHRS](https://img.shields.io/badge/AHRS-Madgwick-ff69b4)]()
[![API](https://img.shields.io/badge/API-JSON%20%2B%20MJPEG-informational)]()

**[English](README.md)** · **한국어**

</div>

---

## 📌 개요

**MIRA Level-1 Kit**은 Arduino UNO 센서 스택(RTC + 9-DoF IMU + BME280 + ADC)을 **ESP32-CAM**에 브리지하여
- `:80`에서 **JSON 텔레메트리/제어 API**(ESPAsyncWebServer),
- `:81/stream`에서 **MJPEG 스트림**(esp_http_server),
- UNO IMU 기반 **Madgwick AHRS** 계산,
- STA Wi-Fi 실패 시 **AP 모드**로 폴백
을 제공합니다.

수업실습 → 연구실 → 현장 데모를 목표로 설계되었고, L2/L3 키트 및 사운딩 로켓 테스트의 출발점으로 사용할 수 있습니다.

---

## 목차
- [🛰️ MIRA Space **Level-1 Kit**](#️-mira-space-level-1-kit)
  - [📌 개요](#-개요)
  - [목차](#목차)
  - [✨ 주요 특징](#-주요-특징)
  - [⚠️ 2.4GHz Wi-Fi 주의](#️-24ghz-wi-fi-주의)
  - [🧩 시스템 다이어그램](#-시스템-다이어그램)
  - [🔌 하드웨어 \& 배선](#-하드웨어--배선)
    - [UART 링크](#uart-링크)
  - [🗂 펌웨어 구조](#-펌웨어-구조)
  - [🛠 설정 \& 빌드](#-설정--빌드)
    - [ESP32-CAM (Arduino IDE)](#esp32-cam-arduino-ide)
    - [UNO (Arduino IDE)](#uno-arduino-ide)
  - [🌐 부팅 \& 네트워크 동작](#-부팅--네트워크-동작)
  - [📡 HTTP API (:80)](#-http-api-80)
    - [엔드포인트](#엔드포인트)
    - [예시](#예시)
  - [🎥 MJPEG 스트림 (:81/stream)](#-mjpeg-스트림-81stream)
  - [🔐 시리얼 프레임 프로토콜](#-시리얼-프레임-프로토콜)
    - [텔레메트리 프레임](#텔레메트리-프레임)
    - [부트스트랩 설정(옵션)](#부트스트랩-설정옵션)
  - [🧮 AHRS \& 단위](#-ahrs--단위)
  - [📄 CSV 로거](#-csv-로거)
  - [🛡 보안 안내](#-보안-안내)
  - [🧰 트러블슈팅](#-트러블슈팅)
  - [🗃 디렉터리](#-디렉터리)
  - [📜 라이선스 요약](#-라이선스-요약)
  - [🛤 로드맵](#-로드맵)

---

## ✨ 주요 특징

- **듀얼 서버**
  - `:80` JSON/제어(ESPAsyncWebServer)
  - `:81/stream` MJPEG(esp_http_server, 별도 모듈)
- **AP 폴백**: STA 연결 실패 시 AP 모드 전환  
  SSID `MIRA-KIT-XXXX`(XXXX=MAC 끝 4자리 hex), PW `MIRAspace123`, IP `192.168.4.1`
- **기본 인증(Basic Auth)**: 보호 엔드포인트(기본 `MIRASat2` / `124512412`)
- **Madgwick AHRS**: 자이로 바이어스 자동 캘리브레이션(~2초)
- **CSV 버퍼**: RAM 내 저장/다운로드(오버플로 시 롤링 절단)
- **UART 브리지**: UNO ↔ ESP32 @ **38400 bps** (ESP RX=GPIO14, TX=GPIO13)
- **LED 제어**: ESP32-CAM 플래시(GPIO4), UNO LED(D5) 시리얼 제어

---

## ⚠️ 2.4GHz Wi-Fi 주의

> [!WARNING]
> **ESP32/ESP32-CAM은 2.4GHz(802.11 b/g/n)만 지원**합니다. **5GHz(802.11 ac/ax)** SSID에 연결하면 실패하거나 불안정할 수 있습니다.

**권장 라우터/AP 설정**
- **2.4GHz 전용 SSID** 사용(예: `MyLab_2G`)
- **스마트 커넥트/밴드 스티어링** 사용 시 2.4/5GHz **SSID 분리**
- 채널 **1/6/11**, 대역폭 **20MHz**
- 보안 **WPA2-PSK**(WPA3-only 피하기)
- 2.4GHz에서 **b/g/n 호환** 옵션 유지(“Wi-Fi 6 only” 비활성화)
- 캡티브 포털/Enterprise(EAP) 대신 단순 PSK 권장
- STA 실패로 AP 폴백 시 SSID/비밀번호와 **2.4GHz 대역** 확인

---

## 🧩 시스템 다이어그램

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

## 🔌 하드웨어 & 배선

**일반 L1 BOM**
- ESP32-CAM (AI Thinker 핀맵)
- Arduino UNO(또는 호환 5V 보드)
- DS3231 RTC(I2C), MPU9250(I2C), Seeed BME280(I2C)
- LDR → A1(분압), 배터리 센스 → A0(예: R1=100k, R2=100k 샘플)
- UNO D5에 LED
- UNO→ESP32 UART **레벨시프터/저항 분압 필수**
- I2C(UNO): A4=SDA, A5=SCL(풀업 저항 필요 시 추가)

### UART 링크

| 방향               | UNO 핀                | ESP32-CAM 핀 | 비고               |
|--------------------|-----------------------|--------------|--------------------|
| UNO -> ESP32 (TX)  | Pin 4 (SoftSerial TX) | GPIO14 (RX)  | **3.3V로 시프트**  |
| ESP32 -> UNO (TX)  | GPIO13 (TX)           | Pin 7 (RX)   | 3.3V OK            |
| GND                | GND                   | GND          | 공통 접지          |

> **경고:** ESP32 핀에 5V 직접 인가 금지. 저항 분압(예: 10k/20k) 또는 양방향 레벨시프터 사용.

**ESP32-CAM 사용 핀**
```css
PWDN 32, XCLK 0, SIOD 26, SIOC 27,
Y2 5, Y3 18, Y4 19, Y5 21, Y6 36, Y7 39, Y8 34, Y9 35,
VSYNC 25, HREF 23, PCLK 22, FLASH 4, RESET -1
```

---

## 🗂 펌웨어 구조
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
심볼 충돌을 피하기 위해 `esp_http_server.h`는 `stream_server.cpp`에만 포함하고(`MIRA_Launchpad_ESP32.ino`에는 포함하지 않음) 사용합니다.


## 🛠 설정 & 빌드

### ESP32-CAM (Arduino IDE)

- ESP32 core: 2.0.17(테스트됨)

- Board: AI Thinker ESP32-CAM

- PSRAM: Enabled

- Upload: 115200(안정값 사용)

- Libraries: ESPAsyncWebServer, AsyncTCP, ArduinoJson, MadgwickAHRS
  (빌트인: Preferences, SPIFFS, FS, esp_camera)

### UNO (Arduino IDE)

- Libraries: RTClib(Adafruit), FaBo9Axis_MPU9250, Seeed_BME280, SoftwareSerial

- Serial: 115200(USB 모니터), 38400(ESP32와 SoftwareSerial)

## 🌐 부팅 & 네트워크 동작

UNO 부팅 → IMU 바이어스 캘리브레이션(`CALIB_SAMPLES=200`) → 주기 샘플링.

UNO 스케치에 다음을 설정한 경우:

~~~cpp
const char* CFG_WIFI_SSID="YourSSID";
const char* CFG_WIFI_PASS="YourPass";
const char* CFG_AUTH_USER="user";
const char* CFG_AUTH_PASS="pass";
const char* CFG_DEVICE_ID="MIRA-L1-KIT";
~~~

UNO는 최초 1회 `CFG!ssid!pass!user!apass!devid*CS\r` 프레임을 ESP32로 전송합니다.

ESP32는 NVS를 로드 후 10초간 STA 연결을 시도하고, 실패 시 AP로 전환합니다.  
SSID: `MIRA-KIT-XXXX`, PW: `SATPassword`, IP: `192.168.X.X`

---

## 📡 HTTP API (:80)

- **인증:** `/` 제외 모든 엔드포인트는 Basic Auth 필요(기본 `MIRASat2` / `124512412`)  
- **CORS:** `Access-Control-Allow-Origin: *`, `Access-Control-Allow-Private-Network: true`

### 엔드포인트

- `GET /` → `OK <device_id>`(무인증)
- `GET /health` → `{ ip, rssi, uptime_ms, device_id }`
- `GET /data` → 최신 텔레메트리 + AHRS(roll/pitch/yaw + quaternion)
- `GET /capture` → 단일 JPEG 캡처
- `GET /export_csv` → RAM CSV 덤프
- `GET /config` → 설정(비밀번호 마스킹)
- `POST /config` (raw JSON) → NVS 저장; 재부팅 필요
- `POST /start_ap` → 즉시 AP 시작
- `POST /reboot` → 재부팅
- `GET /flash_on` / `GET /flash_off` → ESP32-CAM 플래시 LED
- `GET /uno_led_on` / `GET /uno_led_off` → UNO에 시리얼 '1'/'0'

### 예시

~~~bash
USER="MIRASat1"; PASS="124512412"; HOST="http://192.168.4.1"

curl -u "$USER:$PASS" "$HOST/health"
curl -u "$USER:$PASS" "$HOST/data"
curl -u "$USER:$PASS" "$HOST/capture" -o frame.jpg
curl -u "$USER:$PASS" "$HOST/export_csv" -o log.csv

curl -u "$USER:$PASS" -H "Content-Type: application/json" \
  -d '{"ssid":"LabWiFi","pass":"SuperSecret","user":"mira","apass":"mira123","devid":"MIRA-L1-01"}' \
  "$HOST/config"

curl -u "$USER:$PASS" -X POST "$HOST/reboot"
~~~

---

## 🎥 MJPEG 스트림 (:81/stream)

- URL: `http://<ip>:81/stream`  
- 루프 지연: `vTaskDelay(30)` → 약 30–33 fps  
- 가장 쉬운 임베드: `<img src="http://<ip>:81/stream">`

---

## 🔐 시리얼 프레임 프로토콜

### 텔레메트리 프레임

~~~text
<RTC> ! <MPU> ! <BME> ! <ADC> * <CS>\r

<RTC> = YYYY,MM,DD,hh,mm,ss
<MPU> = ax:ay:az:gx:gy:gz:mx:my:mz (floats)
<BME> = temp:pressure_hPa:altitude_m:humidity_pct
<ADC> = battRaw:lightRaw (ints 0-1023)
<CS>  = XOR-8 of body, printed as 2 hex chars
~~~

### 부트스트랩 설정(옵션)

~~~text
CFG!ssid!pass!user!apass!devid*CS\r
~~~

수신 시 ESP32는 즉시 NVS에 저장합니다.

---

## 🧮 AHRS & 단위

ESP32는 최신 UNO 값을 사용해 100 Hz(`ahrs.begin(100)`)로 Madgwick을 실행합니다.

- 자이로 바이어스: ESP32가 초기 200샘플(~2초) 평균. UNO도 기본적으로 바이어스 보정하므로 한쪽만 유지 권장.
- 지자기 보정(옵션): `magCalEnabled=true`, `magOffset*` / `magScale*` 설정.
- 출력: Roll/Pitch/Yaw(deg) + quaternion `{qw,qx,qy,qz}`.

**단위**
- 가속도: g  
- 자이로: deg/s  
- 자력: uT  
- 온도: degC  
- 기압: hPa  
- 고도: m  
- 습도: %  
- ADC: raw(UNO @5V) — 배터리 전압은 `battVoltFromRaw()` 참고

---

## 📄 CSV 로거

- RAM 문자열 최대 60,000자. 초과 시 오래된 절반을 삭제(롤링).  
- `GET /export_csv`로 다운로드.  
- SPIFFS에는 영속 저장하지 않음(향후 용도).

---

## 🛡 보안 안내

- 기본 자격증명은 즉시 변경하세요.  
- 기본 HTTPS 없음(TLS 미적용). 공인 인터넷에 직접 노출하지 마세요.  
- HTTPS 대시보드에서 HTTP 디바이스 스트림은 혼합 콘텐츠로 차단될 수 있습니다. 같은 스킴(HTTP) 사용 또는 프록시를 사용하세요.

---

## 🧰 트러블슈팅

- `/health` 미동작 → 인증 필요. `curl -u user:pass` 사용.  
- 카메라 프레임 없음 → PSRAM/전원/플랫 케이블/프레임 사이즈/조도 점검.  
- 시리얼 데이터 없음 → 양쪽 38400, UNO→ESP32 3.3V 레벨, 공통 GND.  
- AP가 안 뜸 → STA 타임아웃 10초 대기 또는 `POST /start_ap`.  
- CORS/Private Network → HTTPS 환경에선 로컬 프록시 사용 또는 HTTP로 동일 네트워크에서 서비스.

---

## 🗃 디렉터리

~~~text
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
~~~

---

## 📜 라이선스 요약

MiraSpace Non-Commercial Open License (MS-NC-1.0)  
비상업적 목적에서의 사용/수정/포크/배포 허용(출처 표기).  
상업적 사용은 Mira Space의 사전 서면 허가가 필요합니다.  
자세한 내용은 [LICENSE.md](LICENSE.md)를 확인하세요.

---

## 🛤 로드맵

- L1 웹 대시보드(React/TS): 실시간 텔레메트리, 자세 큐브, MJPEG 뷰어  
- L2–L3: STM32 OBC, 지상국 키트, 장거리 링크(433/920 MHz)  
- 사운딩 로켓 분리/회수 테스트  
- 글로벌 교육 프로그램 및 챌린지

---

<div align="center">

마지막 업데이트: 2025-10-26 (KST) · © 2025 (주) 미라스페이스.

</div>
