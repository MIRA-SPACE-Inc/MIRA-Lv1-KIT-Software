#pragma once
// =====================================================================
// 센서 값 검사 / Sensor value checks (물리적으로 가능한 범위인가?)
// ---------------------------------------------------------------------
// I2C 읽기가 깨지면 물리적으로 불가능한 값이 나올 수 있습니다.
// 그런 값은 버리고 빈 칸(무효)으로 보냅니다. 값을 평균내거나
// 부드럽게 만드는(스무딩) 검사가 아닙니다. 범위 안의 값은
// 읽은 그대로 보냅니다.
// A corrupted I2C read can produce physically impossible values.
// Those are dropped (published as an empty/invalid field) instead of
// being shown as real measurements. This is not smoothing: every
// in-range value is published exactly as read.
// =====================================================================
#include <cstdint>
#include <cmath>

// BME280 데이터시트 측정 범위 / BME280 datasheet measurement ranges.
inline bool validBmeTemperatureC(float t) {
  return std::isfinite(t) && t >= -40.f && t <= 85.f;
}
inline bool validBmeHumidityPct(float h) {
  return std::isfinite(h) && h >= 0.f && h <= 100.f;
}
inline bool validBmePressureHpa(float p) {
  return std::isfinite(p) && p >= 300.f && p <= 1100.f;
}

// CdS는 ADS1115(±4.096 V 설정, GND 기준 단극성)로 읽습니다.
// 음수 전압은 나올 수 없고, 4.096 V를 넘는 값도 없습니다.
// CdS channels are single-ended ADS1115 reads (±4.096 V range):
// a negative voltage, or one above full scale, cannot be real.
// (작은 오프셋 오차는 허용합니다 / small offset error is allowed.)
inline bool validCdsVoltage(float v) {
  return std::isfinite(v) && v >= -0.05f && v <= 4.096f;
}

// MPU9250/MPU6500 칩 온도. 동작 범위는 -40..85 °C이고, 칩 내부
// 온도는 주변보다 높을 수 있어 125 °C까지 허용합니다. 두 칩 모두
// 온도 환산식(333.87 LSB/°C, 오프셋 21 °C)이 같습니다.
// MPU9250/MPU6500 die temperature: operating range -40..85 °C, and
// the die runs hotter than ambient, so up to 125 °C is accepted.
// Both chips share the temperature scale (333.87 LSB/°C, +21 °C).
inline bool validImuTempC(float t) {
  return std::isfinite(t) && t >= -40.f && t <= 125.f;
}

// DS3231 날짜 검사 / DS3231 date check (2000..2099, 윤년 포함).
inline bool validRtcDate(int year, int month, int day) {
  if (year < 2000 || year > 2099 || month < 1 || month > 12 || day < 1)
    return false;
  static constexpr int kDaysInMonth[12] = {
      31, 28, 31, 30, 31, 30, 31, 31, 30, 31, 30, 31};
  int limit = kDaysInMonth[month - 1];
  const bool leap = (year % 4 == 0 && year % 100 != 0) || year % 400 == 0;
  if (month == 2 && leap) limit = 29;
  return day <= limit;
}

// ---- IMU 모델 판정 / IMU model identification ----
// WHO_AM_I(레지스터 0x75) 값으로 장착된 IMU를 구분합니다.
//   0x71 = MPU9250 (지자기 AK8963 내장, 9축 융합)
//   0x70 = MPU6500 (지자기 없음, 6축 융합)
// 그 외 값은 지원하지 않는 칩입니다 (wrong_id).
// 가속도·자이로 레지스터와 스케일(±2 g, ±250 °/s)은 두 칩이
// 같아서, 차이는 지자기 유무뿐입니다.
// Identify the fitted IMU from WHO_AM_I (register 0x75):
//   0x71 = MPU9250 (built-in AK8963 magnetometer, 9-axis fusion)
//   0x70 = MPU6500 (no magnetometer, 6-axis fusion)
// Anything else is an unsupported chip (wrong_id). Accel/gyro
// registers and scales (+-2 g, +-250 dps) are identical on both,
// so the magnetometer is the only difference.
enum class ImuModel : uint8_t { Unknown, Mpu9250, Mpu6500 };

inline ImuModel imuModelFromWhoAmI(uint8_t whoAmI) {
  if (whoAmI == 0x71) return ImuModel::Mpu9250;
  if (whoAmI == 0x70) return ImuModel::Mpu6500;
  return ImuModel::Unknown;
}

// 모델 이름. 모르는 칩이면 nullptr (JSON에 model 칸을 만들지 않음).
// Model name, or nullptr for an unknown chip (no JSON model field).
inline const char* imuModelName(ImuModel model) {
  if (model == ImuModel::Mpu9250) return "MPU9250";
  if (model == ImuModel::Mpu6500) return "MPU6500";
  return nullptr;
}

inline bool imuModelHasMagnetometer(ImuModel model) {
  return model == ImuModel::Mpu9250;  // AK8963은 MPU9250에만 있음
}

// 자세 융합 이름. 지자기가 있으면 9축, 없으면 6축(자이로+가속도).
// Fusion name: 9-axis with a magnetometer, 6-axis without.
inline const char* imuFusionFilterName(ImuModel model) {
  if (model == ImuModel::Mpu9250) return "fusion-9axis";
  if (model == ImuModel::Mpu6500) return "fusion-6axis";
  return nullptr;
}

// 예약 시각이 됐는가? millis()가 49일쯤 지나 0으로 돌아가도
// (wrap) 맞게 동작합니다.
// Is a scheduled time due? Correct across the millis() wrap
// (about every 49 days) because the difference is signed.
inline bool sensorTimeDue(uint32_t nowMs, uint32_t dueMs) {
  return int32_t(nowMs - dueMs) >= 0;
}
