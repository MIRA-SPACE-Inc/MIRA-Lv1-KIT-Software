<div align="center">

# 🛰️ MIRA Space **Level-1 Kit**
**Mira-Launchpad-v1.0.5 펌웨어**

(ESP32-CAM 위성 펌웨어 + 대시보드 HTTP API)

[![License](https://img.shields.io/badge/License-MS--NC--1.0-121212)]()

[![Board](https://img.shields.io/badge/Board-AI%20Thinker%20ESP32--CAM-2ea44f)]()
[![Firmware](https://img.shields.io/badge/Firmware-Mira--Launchpad--v1.0.5-blue)]()
[![AHRS](https://img.shields.io/badge/AHRS-9--axis%20%2F%206--axis-ff69b4)]()
[![API](https://img.shields.io/badge/API-HTTP%20%2Fapi%2Fv1-informational)]()

**[English](README.md)** · **한국어**

</div>

---

## 📌 개요

**Mira-Launchpad-v1.0.5**는 MIRA Launchpad Level 1 KIT(ML105, 1U 큐브위성 조립 키트)의 현재 펌웨어입니다. ESP32-CAM 하나가 메인 PCB의 모든 센서를 읽고, 자세 융합을 돌리고, 카메라와 LED를 제어하고, 외장 블루투스 모듈로 상대 위성과 통신하며, 자체 와이파이 AP로 미션 컨트롤 대시보드 API를 제공합니다.

- 자세 센서: **MPU9250**(9축, 지자기 포함) 출고가 기준이며, **MPU6500**(6축, 지자기 없음)도 `WHO_AM_I`(`0x71`=MPU9250, `0x70`=MPU6500)로 자동 인식합니다.
- 환경 센서: BME280(온도·습도·기압), DS3231 RTC, ToF 거리센서, TCS34725 컬러센서, CdS 광량 센서 4개, 솔라 패널 INA 전력 모니터.
- 카메라: OV3660으로 발송되며, 재고 소진 시 OV2640이 장착될 수 있습니다. 펌웨어는 실제 장착 모듈의 PID를 보고합니다.
- 대시보드: `/api/v1/*` HTTP API, 로컬 대시보드용 세션 쿠키 로그인과 단일 HTML 대시보드용 CORS·토큰 헤더 인증을 모두 지원합니다.

> 대시보드 저장소: [MIRA-SPACE-Inc/MIRA-Lv1-KIT-Dashboard](https://github.com/MIRA-SPACE-Inc/MIRA-Lv1-KIT-Dashboard)

---

## 목차
- [📌 개요](#-개요)
- [✨ 주요 특징](#-주요-특징)
- [🧩 시스템 다이어그램](#-시스템-다이어그램)
- [🔌 하드웨어 & 배선](#-하드웨어--배선)
- [🗂 펌웨어 구조](#-펌웨어-구조)
- [🛠 설정 & 빌드](#-설정--빌드)
- [🌐 부팅 & 네트워크 동작](#-부팅--네트워크-동작)
- [📡 HTTP API](#-http-api)
- [🎥 카메라](#-카메라)
- [🔐 텔레메트리 프로토콜](#-텔레메트리-프로토콜)
- [🧮 AHRS & 보정](#-ahrs--보정)
- [🛡 보안 안내](#-보안-안내)
- [🧰 트러블슈팅](#-트러블슈팅)
- [🗃 디렉터리](#-디렉터리)
- [📜 라이선스 요약](#-라이선스-요약)
- [🛤 로드맵](#-로드맵)

---

## ✨ 주요 특징

- **부팅 보정 먼저**: 전원을 켜면 자세 융합 전에 정지 샘플 300개를 모아 자이로 바이어스를 측정합니다(움직이고 있으면 최대 12초 대기). 롤·피치와 MPU9250의 요까지 실제 자세로 초기화해, 대시보드가 드리프트 없이 안정된 상태로 시작합니다.
- **드리프트에 강한 정지 판정**: 정지 상태는 바이어스 크기가 아니라 원값 산포로 판단하므로, 가만히 있는 위성은 언제든 온라인으로 바이어스를 다시 추정할 수 있습니다. 강한 스무딩이나 데드밴드로 실제 움직임을 숨기지 않습니다.
- **IMU 동시 지원**: MPU9250은 지자기 포함 9축 융합, MPU6500은 상대 요를 쓰는 6축 융합으로 동작하고 지자기 칸은 비어 있습니다. 보정 저장값에 IMU 모델을 기록해, 모듈을 교체해도 다른 칩의 바이어스가 적용되지 않습니다.
- **카메라 토큰**: 전원을 켤 때마다 촬영 토큰 10개를 받고, 촬영 성공 시 1개씩 차감됩니다. 재부팅 없이 대시보드에서 다시 채울 수 있습니다.
- **안전모드**: 최소 텔레메트리(CdS, 배터리/전력, 온도, RTC/가동 시간, 지자기(있을 때), 카메라 토큰)만 남기고 LED는 상태 LED 빨간불 이중 깜빡임만 유지합니다. 와이파이·HTTP는 해제용으로 살아 있고, 재부팅해도 해제됩니다.
- **외장 블루투스(BoT-nLE523)**: 같은 펌웨어에서 대시보드로 메인 위성(수집자)/서브 위성 역할을 선택하고, 1초마다 `MIRA1` 프레임을 교환합니다. ESP32 내장 BLE는 쓰지 않아 카메라와 동시에 사용할 수 있습니다.
- **위성마다 다른 기본 이름**: BLE 이름 `MIRA-XXX`와 AP 이름 `MIRA-SAT-XXX`를 ESP32 MAC으로 자동 생성해, 두 위성의 기본 이름이 겹치지 않습니다. 역할·BLE 이름·AP 설정은 NVS에 유지됩니다.
- **CORS·토큰 인증**: 허용 출처(`file://`의 `null`, localhost, 사설 IP)만 반영하고, 로그인 시 세션 토큰을 받아 `X-Mira-Token` 헤더로 인증할 수 있어 단일 HTML 대시보드가 직접 연결됩니다. 로컬 Vite 대시보드용 쿠키 로그인도 그대로입니다.

> [!WARNING]
> **ESP32/ESP32-CAM은 2.4GHz만 지원합니다(802.11 b/g/n).** 위성이 자체 AP를 만들므로, PC를 위성 AP(`MIRA-SAT-XXX`)에 연결해 대시보드를 사용하세요. 와이파이 없는 PC는 USB 와이파이 동글이 필요합니다.

---

## 🧩 시스템 다이어그램

```mermaid
%%{init: {'flowchart': {'htmlLabels': false}} }%%
flowchart LR
  subgraph SAT[ML105 위성 - ESP32-CAM]
    IMU[MPU9250 / MPU6500]
    BME[BME280]
    RTC[DS3231 RTC]
    TOF[ToF 거리센서]
    COL[TCS34725 컬러센서]
    CDS[CdS x4]
    CAM[OV3660 / OV2640]
    INA[솔라 INA 모니터]
    BLE[BoT-nLE523 외장 BLE]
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
  BLE -->|MIRA1 프레임| API
  API -->|와이파이 AP MIRA-SAT-XXX| DASH[미션 컨트롤 대시보드]
```

---

## 🔌 하드웨어 & 배선

**Level 1 KIT 주요 부품**

- 메인 PCB의 ESP32-CAM (AI Thinker 핀아웃)
- MPU9250 자세 센서(MPU6500도 지원), BME280, DS3231 RTC
- ToF 거리센서, TCS34725 컬러센서, CdS 광량 센서 4개
- OV3660 카메라 모듈(OV2640 장착 가능), INA 전력 모니터가 있는 솔라 패널
- 외장 블루투스 모듈 BoT-nLE523, 리튬폴리머 배터리 3,000mAh
- 센서 I2C 버스: SDA GPIO13, SCL GPIO14 / 카메라 SCCB: SDA GPIO26, SCL GPIO27

핀 할당, 주소, 보드 옵션은 `BoardConfig.h`에 있습니다. 배선을 바꾸기 전에 이 파일을 먼저 읽으세요.

---

## 🗂 펌웨어 구조

```bash
Mira-Launchpad-v1.0.5/
  Mira-Launchpad-v1.0.5.ino   # 메인 스케치: 센서, AHRS, API, BLE, 안전모드
  BoardConfig.h               # 핀, 주소, AP/로그인 기본값, 옵션
  Camera.cpp / Camera.h       # 카메라 촬영과 토큰
  DashboardHttp.cpp / .h      # 대시보드 HTTP, CORS, 토큰 인증
  DashboardProbe.cpp / .h     # 대시보드 연결 프로브
  ExtBleProtocol.h            # 외장 BLE(BoT-nLE523) 프로토콜
  SatelliteBle.cpp / .h       # 메인/서브 위성 링크
  SensorChecks.h              # 센서 식별 검사(WHO_AM_I 등)
  SensorJob.h                 # 단일 소유자 센서 태스크
  ColorMap.h                  # 컬러센서 매핑
  WhiteCalibration.h          # 컬러 화이트 기준
  SccbRetry.cpp               # 카메라 SCCB 재시도
  web_assets.h                # 내장 웹 자산
README.md
README.ko.md
CODE_OF_CONDUCT.md
LICENSE.md
```

스케치 폴더, 스케치 파일, 펌웨어 이름은 모두 **Mira-Launchpad-v1.0.5**입니다. 폴더를 복사할 때 이름을 똑같이 유지하세요.

---

## 🛠 설정 & 빌드

### ESP32-CAM (Arduino IDE)

- 보드: **AI Thinker ESP32-CAM**
- 라이브러리: **ArduinoJson**, **Adafruit BME280**(Adafruit Unified Sensor 포함), 나머지는 ESP32 코어 내장
- `Mira-Launchpad-v1.0.5/Mira-Launchpad-v1.0.5.ino`를 열어 업로드
- 시리얼 모니터: 115200 baud, 부팅 로그에 `Firmware: Mira-Launchpad-v1.0.5`가 찍힙니다

> [!IMPORTANT]
> **비밀번호 주의**: 대시보드 비밀번호(`BoardConfig.h`의 `HTTP_PASSWORD`)는 **와이파이 비밀번호(`AP_PASSWORD`)와 달라야 하고 8자리 이상**이어야 합니다. 조건을 못 맞추면 와이파이는 되는데 HTTP API가 꺼져 대시보드 로그인이 안 됩니다. 펌웨어 폴더 전체를 교체하면 `BoardConfig.h` 비밀번호가 파일 기본값으로 돌아가니 다시 설정하세요. 기본값은 사용 전에 바꾸고, 실제 비밀번호는 커밋하지 마세요.

---

## 🌐 부팅 & 네트워크 동작

1. 위성을 책상에 가만히 두고 전원을 켜세요. 부팅 보정이 먼저 돕니다(`AHRS boot calibration: keep the satellite still`). 움직이고 있으면 정지할 때까지 최대 12초 기다립니다.
2. 위성이 와이파이 AP(`MIRA-SAT-XXX`, 기본 주소 `192.168.4.1`)와 HTTP API를 시작합니다.
3. PC를 위성 AP에 연결하고 대시보드를 열어 ID/비밀번호로 로그인하세요. 대시보드가 위성 주소를 자동으로 찾으므로 IP 입력란은 없습니다.

역할(메인/서브), BLE 이름, AP 이름·비밀번호는 대시보드에서 바꿀 수 있고 재부팅 후에도 NVS에 유지됩니다.

---

## 📡 HTTP API

기본 주소: `http://192.168.4.1/api/v1/*` (`BoardConfig.h`에서 바꿨다면 그 주소)

- 로컬 대시보드용 로그인 세션 쿠키, 단일 HTML 대시보드용 `X-Mira-Token` 헤더 토큰
- CORS는 허용 출처(`null`, localhost, 사설 IP)만 반영하고 공개 웹사이트 출처는 거부합니다
- 대부분의 변경 명령은 대시보드 전용이라 `X-Mira-Client: dashboard` 헤더와 유효한 세션/토큰이 필요합니다. 주소창에 URL만 넣는 방식으로는 실행되지 않습니다

대표 엔드포인트:

| 엔드포인트 | 설명 |
|---|---|
| `GET /api/v1/telemetry` | 전체 텔레메트리 raw 줄(T줄, 152칸) |
| `GET /api/v1/attitude` | 빠른 자세 raw 줄(A줄, 24칸) |
| `GET /api/v1/calib/status` | 보정 상태, 안전모드, IMU 모델(`imu{model,who_am_i,has_magnetometer,filter,status}`) |
| `GET /api/v1/ble/ext/status` | 외장 블루투스 상태, 상대 위성, 받은 텍스트·텔레메트리 |
| `GET /api/v1/session` | 로그인 세션 확인(정상 `204`, 만료·없음 `401`) |
| `POST /api/v1/camera/tokens/refill` | 카메라 토큰 10개로 재부여 |
| `POST /api/v1/system/safe-mode` | 안전모드 진입/해제 |

안전모드에서는 촬영, LED, 컬러, 보정, 외장 BLE 명령이 `409 safe_mode`로 거부될 수 있습니다. MPU6500에서 지자기 보정을 호출하면 `409 magnetometer_not_present`를 반환합니다.

---

## 🎥 카메라

- 전원 시 토큰 10개, 촬영 성공 시 1개 차감, 소진 시 재부여 전까지 `403`
- 대시보드 프리뷰와 사진 기록은 좌우 반전으로 표시되고, 다운로드 원본은 그대로입니다
- 실제 장착 모듈(OV3660/OV2640)은 센서 PID로 보고됩니다

---

## 🔐 텔레메트리 프로토콜

- **A줄**(빠른 자세): 24칸
- **T줄**(전체 텔레메트리): 152칸, 150번=남은 카메라 토큰, 151번=전체 토큰, 152번=`safe_mode`
- 상대 위성과는 외장 블루투스로 1초마다 `MIRA1` 프레임을 교환합니다

---

## 🧮 AHRS & 보정

- MPU9250: 지자기 포함 9축 융합 / MPU6500: 6축 융합, 상대 요
- 부팅 보정이 융합 전에 정지 샘플로 자이로 바이어스를 측정하고 중력 방향(과 MPU9250 지자기 요)으로 자세를 초기화합니다
- 대시보드 수동 보정: 자이로, 가속도 6면, 지자기(MPU9250만), 컬러 화이트, ToF 오프셋, CdS 암전류, 고도 기준, RTC
- 보정값은 IMU 모델과 함께 NVS에 저장되며, 다른 모델의 저장값은 버리고 다시 측정합니다
- 수동 자이로 보정은 정지 샘플을 30초 안에 못 모으면 `failed_timeout`으로 끝납니다

---

## 🛡 보안 안내

- 기본 AP·대시보드 비밀번호는 사용 전에 바꾸고, 서로 다르게, 대시보드 비밀번호는 8자리 이상으로 두세요
- 위성 AP에는 TLS가 없습니다. 위성을 공개 인터넷에 직접 노출하지 마세요
- HTTPS로 배포된 대시보드는 위성의 HTTP API를 가져올 수 없습니다(혼합 콘텐츠). 로컬 대시보드, 단일 HTML 대시보드, 또는 같은 네트워크의 HTTP 페이지를 사용하세요

---

## 🧰 트러블슈팅

- **와이파이는 되는데 대시보드 로그인이 안 됨** → 위 비밀번호 규칙 확인(`HTTP_PASSWORD` ≠ `AP_PASSWORD`, 8자리 이상)
- **가만히 있는데 자세가 흐름** → 책상에 가만히 두고 전원을 켜 부팅 보정 시리얼 로그를 확인하고, 대시보드에서 자이로 보정을 실행하세요
- **상대 위성이 목록에 없음** → 서브 위성은 연결을 기다리는 쪽이라 연결 전 빈 목록이 정상입니다. 두 위성 역할이 메인/서브로 다른지 확인하세요
- **카메라 촬영 거부** → 남은 토큰(대시보드에서 재부여)과 안전모드를 확인하세요
- **대시보드가 위성을 못 찾음** → PC가 위성 AP(`MIRA-SAT-XXX`)에 연결됐는지, 위성 전원이 켜졌는지 확인하세요

---

## 🗃 디렉터리

```bash
Mira-Launchpad-v1.0.5/   # 현재 펌웨어 (이번 릴리스)
MIRA_Lv1_Software/       # 이전 ESP32/UNO 스케치 (참고용으로 유지)
README.md
README.ko.md
CODE_OF_CONDUCT.md
LICENSE.md
```

---

## 📜 라이선스 요약

MiraSpace Non-Commercial Open License (MS-NC-1.0)
출처 표기 시 비상업 목적의 사용·수정·포크·배포가 가능합니다.
상업적 사용은 MiraSpace의 사전 서면 허가가 필요합니다.
전체 조건은 [LICENSE.md](LICENSE.md)를 보세요.

---

## 🛤 로드맵

- Level 2 KIT: 1–3km 통신 실험 (2027년 출시 예정)
- Level 3: 사운딩 로켓 탑재 상공 2km 발사 실험
- Level 4: 팀 단위 성층권 탐험
- Level 5: 지구 저궤도 실제 임무 수행

<div align="center">

최종 업데이트: 2026-12-31 (KST) · © 2026 MiraSpace Inc.

</div>
