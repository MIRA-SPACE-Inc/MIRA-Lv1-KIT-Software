#pragma once
// =====================================================================
// 센서 태스크 작업 / Sensor-task jobs (HTTP -> sensor task)
// ---------------------------------------------------------------------
// I2C 버스는 센서 태스크 하나만 만집니다. HTTP 핸들러가 I2C 작업이
// 필요하면 여기에 적어 맡기고 결과를 기다립니다. 작업 칸은
// 하나뿐입니다: HTTP 핸들러 자체가 한 번에 하나만 실행되기
// 때문입니다 (WebServer handleClient는 loop()에서 차례로 처리).
// One sensor task owns the I2C bus. When an HTTP handler needs I2C
// work it fills in a SensorJob, hands it over and waits for the
// result. One slot is enough because HTTP handlers themselves run
// one at a time (handleClient is called serially from loop()).
// =====================================================================
#include <cstddef>
#include <cstdint>

enum SensorJobType : uint8_t {
  SENSOR_JOB_NONE = 0,
  SENSOR_JOB_RTC_WRITE,     // DS3231에 시각 쓰기
  SENSOR_JOB_COLOR_CONFIG,  // TCS3472 게인/적분시간 적용
  SENSOR_JOB_COLOR_RESET,   // TCS3472 다시 초기화
  SENSOR_JOB_RGB_MODE,      // D7/D8 수동 색 / 자동 복귀
  SENSOR_JOB_TX_START,      // 광학 TX 시작 (드라이버 확인 포함)
  SENSOR_JOB_BLE_SEND,      // 외장 BLE 모듈로 텍스트 송신
  SENSOR_JOB_BLE_CLEAR,     // 외장 BLE 수신 버퍼 비우기
  SENSOR_JOB_SAFE_ENTER,    // 안전모드 진입: RGB 끄기+상태 LED
};

struct SensorJob {
  SensorJobType type = SENSOR_JOB_NONE;
  // 입력 / inputs (핸들러가 채움)
  uint32_t epoch = 0;                    // RTC
  uint8_t gainCode = 0;                  // 색상 설정
  uint16_t cycles = 0;
  bool persist = false;
  bool resetCounters = false;            // 색상 리셋
  bool manual = false;                   // RGB 모드
  uint8_t rgb[3] = {0, 0, 0};
  bool blankForSample = true;
  uint16_t txSteps = 0, txRepeat = 1;    // 광학 TX (순서는 txSequence)
  uint32_t txSymbolMs = 100;
  char text[257] = "";                   // BLE 송신 텍스트 (최대 256자)
  // 결과 / results (센서 태스크가 채움)
  bool ok = false;
  int errorKind = 0;  // RTC: 1=없음 2=쓰기 실패, 공통 3=안전모드 거부
  char localTime[24] = "";
  uint8_t chipId = 0;
  uint8_t actualGainCode = 0;
  uint16_t actualCycles = 0;
  bool persistError = false;
  uint8_t priorMode = 0;  // TX 시작 전 LED 모드
  size_t sentBytes = 0;
};

// 작업 칸이 비었는가 (TX 순서를 채우기 전에 확인합니다).
// Is the job slot free? (Checked before filling a TX sequence.)
bool sensorJobSlotFree();
// 작업을 맡기고 결과를 기다립니다. 칸이 차 있거나 시간 초과면
// false입니다 (그때 작업은 실행되지 않거나 취소됩니다).
// Hand a job to the sensor task and wait for its result. False when
// the slot is busy or the wait times out (job then never runs).
bool runSensorJob(SensorJob& job, uint32_t timeoutMs = 5000);
