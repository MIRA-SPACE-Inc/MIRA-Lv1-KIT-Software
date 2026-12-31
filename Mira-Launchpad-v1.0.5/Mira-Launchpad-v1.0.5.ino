// =====================================================================
// Mira-Launchpad-v1.0.5
// MIRA Launchpad Level 1 firmware / 미라 런치패드 레벨 1 펌웨어
// ---------------------------------------------------------------------
// 이 파일 하나가 위성의 두뇌입니다. 크게 6부분으로 나뉩니다.
// This one file is the satellite's brain, in six parts:
//   1) 자세 추정 AHRS (MPU9250/MPU6500 + x-io Fusion, 100 Hz)
// 안내: MPU9250 수급 사정으로 당분간 자세 센서는 MPU6500(6축,
// 지자기 없음)으로 제공됩니다. 펌웨어는 WHO_AM_I로 두 모델을 모두
// 인식하므로 MPU9250 장착 시에는 9축으로 자동 동작합니다.
// Note: due to MPU9250 supply constraints the attitude sensor ships
// as the MPU6500 (6-axis, no magnetometer) for now; both models are
// auto-detected by WHO_AM_I, so an MPU9250 runs 9-axis automatically.
//   2) 센서 읽기 Sensors (환경·색상·거리·전원·시계·조도)
//   3) Raw 텔레메트리 Raw telemetry (숫자만 콤마로 이어 보냄, JSON 아님)
//      순서표는 ~/workspace/mira-lv1-raw-protocol.md 를 보세요.
//   4) LED (상태 LED, RGB LED D7/D8, 색센서 조명, ESP32 내장 LED)
//   5) 명령 HTTP commands (보정·VLOP·RTC·사진·LED·외장 BLE) - JSON 유지
//   6) 시작 setup() / 반복 loop()
// I2C 버스(Wire, 컨트롤러 0)는 센서 태스크 하나만 만집니다.
// AHRS(100 Hz)·전체 텔레메트리(200 ms)·외장 BLE 브리지·광학 TX·
// HTTP 명령의 I2C 작업이 전부 그 태스크 안에서 순서대로 실행되므로,
// 버스 잠금(lock) 없이도 트랜잭션이 서로 끼어들 수 없습니다.
// HTTP 핸들러는 I2C를 직접 만지지 않고 센서 태스크에 작업을
// 맡긴 뒤 결과를 기다립니다 (SensorJob, 아래 참고).
// One sensor task owns the I2C bus (Wire, controller 0): the 100 Hz
// AHRS, the 200 ms telemetry sampler, the external-BLE bridge, the
// optical TX and every HTTP command's I2C work all run inside it, in
// sequence, so transactions can never interleave -- with no bus lock.
// HTTP handlers never touch I2C themselves; they hand a SensorJob to
// the sensor task and wait for its result (see SensorJob below).
// 측정값(measured)과 추정값(estimated)은 구분해서 보냅니다.
// 예: 배터리 전압은 측정값, 잔량 %는 전압으로 계산한 추정값입니다.
// =====================================================================
#include <Wire.h>
#include <atomic>
#include <Preferences.h>
#include <WiFi.h>
#include <time.h>
#include <esp_heap_caps.h>
#include <esp_mac.h>  // ESP32 고유 MAC 읽기 (자동 이름 만들기용)
#include <WebServer.h>
#include <ArduinoJson.h>
#include <Adafruit_BME280.h>
#include "Camera.h"
#include "DashboardProbe.h"
#include "DashboardHttp.h"
#include "BoardConfig.h"
#include "ColorMap.h"
#include "WhiteCalibration.h"
#include "ExtBleProtocol.h"  // 외장 BLE 글자 규칙 (내장 BLE 미사용)
#include "SensorChecks.h"    // 물리 범위 검사 (깨진 I2C 값 무효 처리)
#include "SensorJob.h"       // HTTP -> 센서 태스크 I2C 작업

// 펌웨어 이름·버전 (부팅 로그에 찍힙니다)
// Firmware name and version (printed in the boot log).
constexpr const char* FIRMWARE_NAME = "Mira-Launchpad-v1.0.5";

WebServer http(80);
Adafruit_BME280 bme;
bool sensorBusReady;
const char* sensorBusStatus = "disabled";
constexpr uint32_t SENSOR_RETRY_MS = 3000;
uint32_t sensorScanAttempt, lastSensorScanMs;
constexpr uint8_t I2C_FIRST_ADDR = 0x08, I2C_LAST_ADDR = 0x77;
uint8_t scanAddresses[I2C_LAST_ADDR - I2C_FIRST_ADDR + 1];
uint8_t scanAddressCount;
bool publishedSensorBusReady;
bool apiReady, apReady, cameraReady, bmeReady, colorReady, statusReady, rgbReady;
// mpuReady/bleReady는 HTTP 핸들러도 읽으므로 atomic입니다.
// mpuReady/bleReady are atomic: HTTP handlers read them too.
std::atomic<bool> mpuReady{false}, bleReady{false};
// 카메라 토큰 남은 개수입니다. 전원을 켜면 CAMERA_TOKEN_TOTAL(10)개로
// 시작하고, 사진 촬영에 성공할 때마다 1개씩 줄어듭니다. 저장하지
// 않으므로 전원을 껐다 켜면 다시 10개가 됩니다.
// std::atomic은 "여러 요청이 동시에 와도 한 개를 두 번 쓰지 않게"
// 지켜 주는 장치입니다. 남은 개수를 확인하고 줄이는 일을 한 번에 합니다.
// Camera tokens left. Starts at CAMERA_TOKEN_TOTAL (10) on power-on and
// drops by 1 per successful photo. Not saved: power off/on refills it,
// and POST /api/v1/camera/tokens/refill refills it without a restart.
// std::atomic makes "check and subtract" one indivisible step, so two
// requests arriving together can never spend the same token twice.
std::atomic<int> cameraTokensRemaining{CAMERA_TOKEN_TOTAL};

// ---- 안전/저전력 모드 Safe / low-power mode ----
// 켜면 주요 기능을 멈추고 최소 정보만 2초마다 보냅니다.
//   최소 정보: 온도, 지자기 3축(원값+보정 µT, MPU6500은 지자기가
//   없어 빈 칸이 정상), 전력 전부
//   (samplePower), CdS 4채널(sampleCds), RTC, uptime,
//   카메라 토큰, safe_mode (+ LED 꺼짐/AP 등 상태 칸).
//   비활성: AHRS 융합(자이로/가속도/쿼터니언 칸 비움), 카메라
//   촬영(409), 외장 BLE, 거리센서 ToF, 컬러센서와 그 조명
//   LED를 포함한 모든 LED (상태 LED 빨간 이중 깜빡임만 예외).
// Wi-Fi AP와 HTTP는 해제할 수 있게 그대로 둡니다.
// 부팅하면 항상 꺼진 상태로 시작하고, 저장(NVS)하지 않으므로
// 재부팅하면 자동으로 해제됩니다.
// ON stops the main functions and sends only minimal telemetry
// every 2 s: temperature, magnetometer 3 axes only (raw counts +
// corrected uT), all power fields (samplePower), CdS x4
// (sampleCds), RTC, uptime, camera tokens, safe_mode (plus
// LED-off/AP status fields). Disabled: AHRS fusion (gyro/accel/
// quaternion fields stay empty), camera capture (409), external
// BLE, ToF distance, colour sensor and every LED including its
// illumination LED (only the red status double-blink remains).
// Wi-Fi AP + HTTP stay up so it can be turned off again. Always
// starts OFF at boot and is never saved (reboot clears it).
// 켜고 끄기: POST /api/v1/system/safe-mode {"enabled":true|false}
std::atomic<bool> safeMode{false};
// 켜기 직전 LED 상태 (끄면 이 값으로 되돌립니다).
// LED states from just before entering (restored on exit).
std::atomic<bool> safeSavedLedCtlOn{true};
std::atomic<bool> safeSavedBuiltinLedOn{false};

// 토큰 1개를 먼저 예약합니다. 예약에 성공하면 true와 함께 예약 후
// 남은 개수를 remainingAfter에 넣어 줍니다. 0개면 false입니다.
// 촬영에 실패하면 refundCameraToken()으로 돌려줘야 합니다.
// Reserve one token first. On success returns true and the remaining
// count after reserving; false when none are left. Refund on failure.
bool reserveCameraToken(int& remainingAfter) {
  int current = cameraTokensRemaining.load();
  while (current > 0) {
    if (cameraTokensRemaining.compare_exchange_weak(current, current - 1)) {
      remainingAfter = current - 1;
      return true;
    }
    // 다른 요청이 먼저 바꿨으면 current가 새 값으로 바뀌어 다시 시도합니다.
    // Another request changed it first; current now holds the new value.
  }
  remainingAfter = 0;
  return false;
}

// 촬영에 실패했을 때 예약한 토큰 1개를 돌려줍니다 (전체 개수를 넘지 않음).
// Give one reserved token back after a failed capture (never above total).
void refundCameraToken() {
  int current = cameraTokensRemaining.load();
  while (current < CAMERA_TOKEN_TOTAL) {
    if (cameraTokensRemaining.compare_exchange_weak(current, current + 1)) return;
  }
}

// 토큰을 전체 개수(10개)로 다시 채웁니다. 위성을 재시작하지 않아도
// 대시보드의 토큰 재부여 버튼으로 충전할 수 있습니다.
// Refill tokens to the full count (10) without restarting the
// satellite: the dashboard refill button calls this.
int refillCameraTokens() {
  cameraTokensRemaining.store(CAMERA_TOKEN_TOTAL);
  return CAMERA_TOKEN_TOTAL;
}
// IMU state reported as imu_status in telemetry: ok | no_ack | wrong_id |
// init_failed | read_failed | not_started. A failed MPU used to stay failed
// forever (see initMpu): the status makes the failure visible instead of
// silently dropping the imu object from every sample.
const char* imuStatus = "not_started";
// 장착된 IMU 모델입니다. WHO_AM_I(0x75)가 0x71이면 MPU9250
// (지자기 AK8963 있음, 9축), 0x70이면 MPU6500(지자기 없음, 6축)
// 입니다. 판정 규칙은 SensorChecks.h의 imuModelFromWhoAmI 참고.
// 0 = 아직 모름(응답 없음/잘못된 ID). HTTP 보정 핸들러도 읽으므로
// atomic입니다. 지자기 유무는 모델에서 바로 계산합니다.
// Fitted IMU model: WHO_AM_I (0x75) 0x71 = MPU9250 (AK8963
// magnetometer, 9-axis), 0x70 = MPU6500 (no magnetometer, 6-axis).
// See imuModelFromWhoAmI in SensorChecks.h. 0 = not identified yet
// (no ACK / wrong ID). Atomic: HTTP calibration handlers read it.
// Magnetometer presence is derived from the model, never stored.
std::atomic<uint8_t> imuWhoAmI{0};
ImuModel imuModel() { return imuModelFromWhoAmI(imuWhoAmI.load()); }
bool imuHasMagnetometer() { return imuModelHasMagnetometer(imuModel()); }
uint32_t lastMpuAttemptMs;
uint32_t mpuFailSinceMs = 0;  // IMU 읽기가 연속 실패하기 시작한 시각 (0=정상)

// ---- IMU AHRS: x-io Fusion-style fusion, 100 Hz ----
// MPU9250은 지자기까지 쓰는 9축, MPU6500은 자이로+가속도만 쓰는
// 6축으로 같은 fusionUpdate()를 돌립니다 (hasMag=false).
// MPU9250 runs 9-axis fusion with the magnetometer; MPU6500 runs
// the same fusionUpdate() as 6-axis (gyro+accel, hasMag=false).
// Root-cause analysis of the old Mahony implementation (verified by
// reading Mira-Launchpad-v1.0.5.ino + mira-schematic/analysis.md):
//  1. Gyro bias (largest drift source): boot-only mean, no variance
//     check — a boot-time bump baked a wrong bias in forever. The slow
//     still re-bias (0.05%/step) could not recover it. Fixed: variance-
//     gated boot calibration + NVS-stored bias + still re-bias.
//     2026-12-30 field report (9250 and 6500 alike): still detection
//     used the bias-CORRECTED gyro magnitude (< 2 dps), so a wrong
//     bias (e.g. NVS bias from the other IMU module after a swap, or
//     a boot calibration discarded because the satellite moved) made
//     a resting satellite look like it was moving forever: no still
//     lock, no re-bias, calibration jobs never collected a sample.
//     Fixed: still detection is variance-based (raw gyro/accel
//     scatter over ~0.5 s), independent of the bias value; boot
//     calibration retries still blocks for up to 12 s and runs first
//     at power-on; stored calibration is tied to the IMU model.
//  2. No sensor fusion rejection: Mahony Kp 7.5 / Ki 1.7 drove the
//     quaternion with the FULL accel/mag error every step, so linear
//     acceleration and magnetic distortion were injected straight into
//     attitude, and the Ki integrator wound those errors up into slow
//     yaw creep. Fixed: Fusion-style proportional-only feedback
//     (no integral term; bias is handled by the explicit bias
//     estimator below) with gain 0.5, plus per-step acceleration and
//     magnetic rejection (see fusionUpdate()).
//  3. Uncalibrated accel: the old code only removed the gravity-
//     direction component of the accel bias (one axis of a 3-axis
//     problem). Fixed: 6-face offset+scale calibration, NVS-stored.
//  4. Uncalibrated mag: running min/max hard-iron offset only, no
//     soft-iron scale, never persisted (yaw jumped after every
//     rotate-once), and the AK8963 factory sensitivity adjustment
//     (ASA registers 0x10-0x12, typically +-10% per axis) was ignored.
//     Fixed: hard-iron offset + soft-iron scale + ASA factor, NVS.
//  5. AK8963 data path: mode 0x16 = 100 Hz continuous, 16-bit is
//     correct, and ST1/ST2 handling was correct (8-byte burst from
//     0x02 reads ST1, HXL..HZH little-endian, ST2; HOFL bit checked).
//     BUT the mode was written without the datasheet-required
//     power-down first, and the MPU had no DLPF / sample-rate divider
//     (default DLPF off, ~8 kHz internal rate -> unfiltered vibration
//     noise at 100 Hz polling). Fixed in initMpu(): SMPLRT_DIV=9
//     (100 Hz ODR), DLPF_CFG=3 (~41 Hz gyro / ~44 Hz accel bandwidth),
//     AK8963 power-down -> ASA read -> 100 Hz mode.
//  6. dt: millis() (1 ms quantum = 10% jitter at 10 ms steps).
//     Fixed: micros()-based measured dt, clamped to 5..50 ms.
//  7. No sensor-to-body frame: the quaternion was published in the
//     sensor-chip frame and the dashboard had to guess the mounting.
//     The schematic gives NO mounting orientation (analysis.md SS2.2),
//     so the firmware still cannot know it; it now applies an explicit
//     remap (BoardConfig SENSOR_AXIS_MAP/SIGN, identity by default)
//     that is the single place to fix once the gravity test below is
//     run on hardware. Quaternion meaning is unchanged (sensor/body
//     frame, [w,x,y,z] internally, [x,y,z,w] on the wire).
//  8. Mounting verification (hardware, still required): satellite
//     level, solar panel (+Z) up -> accel ~(0,0,+1) g; +X face down
//     -> (+1,0,0) g; +Y face down -> (0,+1,0) g. A 1 g reading on a
//     different axis, or opposite sign, means SENSOR_AXIS_MAP/SIGN
//     must change. The same test validates the 6-face calibration.
// Fusion choice: x-io Fusion AHRS (MIT) as an in-file port of its
// algorithm (proportional feedback, gain, acceleration/magnetic
// rejection), NOT the full Fusion library as an Arduino dependency.
// Rationale: no library is vendored in this repo, the Arduino IDE
// here has no library manager access, and the ESP32-CAM build is
// already RAM-tight (camera + Wi-Fi AP). A ~150-line port of
// the filter core gives the same maths with zero new dependency and
// keeps the existing quaternion/telemetry contract intact. Mahony
// was kept only as the reference for the gravity/magnetic error
// vectors; its Ki integrator and Kp 7.5 are gone.
// ===== 1) 자세 추정 AHRS / Attitude estimation (100 Hz) =====
constexpr uint32_t AHRS_PERIOD_MS = 10;  // 100 Hz internal update
constexpr float FUSION_GAIN = 0.5f;      // x-io Fusion default gain
constexpr float FUSION_GAIN_INITIAL = 4.0f;  // fast convergence after (re)start
constexpr uint32_t FUSION_INITIAL_MS = 3000;  // initial-gain window
constexpr float FUSION_ACCEL_REJECT_DEG = 15.0f;  // x-io Fusion accel rejection
constexpr float FUSION_MAG_REJECT_DEG = 20.0f;    // x-io Fusion mag rejection
constexpr float FUSION_ACCEL_NORM_MIN_G = 0.75f;
constexpr float FUSION_ACCEL_NORM_MAX_G = 1.25f;
constexpr float MAG_FIELD_MIN_UT = 20.0f;  // Seoul field is ~48-50 uT
constexpr float MAG_FIELD_MAX_UT = 70.0f;
constexpr int GYRO_CAL_SAMPLES = 300;  // 300 x ~10 ms = ~3 s, stationary
constexpr int ACCEL_FACE_SAMPLES = 100;  // ~1 s per face, stationary
constexpr float AK8963_UT_PER_COUNT = 0.15f;  // 16-bit, 0.15 uT/LSB
// 정지 판정은 바이어스 값이 아니라 흔들림(분산)으로 합니다.
// 보정된 자이로 크기로 판정하면 바이어스가 틀어졌을 때 가만히
// 있어도 움직이는 것으로 보여 보정이 영원히 안 됩니다 (2026-12-30
// 실물 보고). 원값 자이로/가속도의 약 0.5초 산포가 작으면 정지.
// Still detection uses scatter (variance), not the bias-corrected
// gyro magnitude: with a wrong bias a resting satellite otherwise
// looks like it is moving forever and can never re-calibrate
// (2026-12-30 field report, both IMU models).
constexpr float STILL_GYRO_STD_DPS = 0.5f;   // raw gyro scatter, dps
constexpr float STILL_ACCEL_STD_G = 0.03f;   // raw accel scatter, g
constexpr float STILL_ACCEL_NORM_MIN_G = 0.85f;
constexpr float STILL_ACCEL_NORM_MAX_G = 1.15f;
// 일정 속도로 계속 도는 경우 분산만으로는 정지와 구분이 안 됩니다.
// 원값 평균이 이보다 크면 회전으로 봅니다 (자이로 바이어스 자체는
// 보통 수 dps 이내입니다).
// A constant-rate rotation has low scatter too; a raw mean above
// this is treated as rotation (a real gyro bias is a few dps).
constexpr float STILL_RAW_GYRO_MAX_DPS = 15.0f;
constexpr uint32_t STILL_STEPS_FOR_LOCK = 50;  // 0.5 s at 100 Hz
constexpr int BOOT_CAL_BLOCK_SAMPLES = 50;     // 0.5 s still blocks
constexpr int BOOT_CAL_MIN_SAMPLES = 150;      // accept from 1.5 s still
constexpr uint32_t BOOT_CAL_TIMEOUT_MS = 12000;  // keep trying 12 s
constexpr uint32_t CALIB_JOB_TIMEOUT_MS = 30000;  // manual job limit
constexpr float MAG_RANGE_MIN_COUNTS = 200.f;  // per-axis min/max span before hard-iron is trusted
constexpr float DPS_TO_RAD = 0.0174532925f;
constexpr float RAD_TO_DPS = 57.2957795f;
// NVS calibration flags (namespace "mira-ahrs", key "cal-v1").
constexpr uint32_t CALIB_GYRO = 1, CALIB_ACCEL = 2, CALIB_MAG = 4;
float ahrsQ[4] = {1.f, 0.f, 0.f, 0.f};  // [w, x, y, z], sensor/body frame
float gyroBiasRadS[3] = {0.f, 0.f, 0.f};
float accelOffsetG[3] = {0.f, 0.f, 0.f};   // 6-face calibration offset, g
float accelScale[3] = {1.f, 1.f, 1.f};     // 6-face calibration scale
float magOffsetCounts[3] = {0.f, 0.f, 0.f};  // applied hard-iron offset, counts
float magScale[3] = {1.f, 1.f, 1.f};         // applied soft-iron scale
float magAsaFactor[3] = {1.f, 1.f, 1.f};     // AK8963 ASA sensitivity factor
float magFieldUt = 0.f;  // calibrated |B| in uT (0 = unknown yet)
uint32_t ahrsCalibFlags = 0;
float magMinCounts[3] = {0.f, 0.f, 0.f};
float magMaxCounts[3] = {0.f, 0.f, 0.f};
bool magMinMaxSeeded = false;
std::atomic<bool> ahrsCalibrated{false};  // HTTP 보정 핸들러도 읽음
bool ahrsReady = false;
bool ahrsStill = false;
uint32_t ahrsStillSteps = 0;
// 정지 판정용 원값 통계 (지수 이동 평균·분산, 약 0.5초 창).
// Raw-value statistics for still detection (EMA mean/variance,
// ~0.5 s window). Detection only; never fed into the attitude.
float stillGyroMeanDps[3] = {0.f, 0.f, 0.f};
float stillGyroVarDps[3] = {0.f, 0.f, 0.f};
float stillAccelMeanG[3] = {0.f, 0.f, 0.f};
float stillAccelVarG[3] = {0.f, 0.f, 0.f};
uint32_t stillStatsSamples = 0;
// 저장된 보정이 어느 IMU 모델 것인지 (9250/6500 교체 감지).
// Which IMU model the loaded calibration belongs to (swap check).
bool ahrsCalibLoaded = false;
uint8_t ahrsCalibWhoAmI = 0;
uint32_t ahrsStartMs = 0;
uint32_t ahrsLastUs = 0;
uint32_t ahrsStepCount = 0;
float ahrsRateHz = 0.f;  // measured Fusion step rate (1 s window)
uint32_t ahrsRateWindowUs = 0, ahrsRateWindowSteps = 0;
bool ahrsAccelRejected = false, ahrsMagRejected = false;
// 자세 스냅샷과 보정 상태를 지키는 mutex입니다. I2C를 읽는 동안에는
// 잡지 않습니다 (버스 잠금이 아닙니다). 잡는 구간은 복사·계산뿐이라
// 아주 짧습니다.
// Guards the attitude snapshot and calibration state only. It is
// never held across an I2C read (this is not a bus lock); it is held
// only for short copies/computations.
SemaphoreHandle_t ahrsStateMutex = nullptr;

// ---- Fast attitude snapshot (GET /api/v1/attitude) ----
// 센서 태스크의 100 Hz AHRS 스텝이 이 스냅샷을 최신으로 유지합니다
// (쿼터니언 + 보정된 자이로/가속도/자력 + 원값 카운트 + 순번).
// HTTP 핸들러는 I2C를 만지지 않고 이것만 복사해 가므로, 전체
// 텔레메트리(200 ms)와 상관없이 50 ms마다 물어볼 수 있습니다.
// 전체 텔레메트리의 IMU 칸도 이 스냅샷을 재사용합니다: 자세와
// 원값이 같은 순간의 값이고, MPU를 두 번 읽지 않습니다.
// The sensor task's 100 Hz AHRS step keeps this snapshot current
// (quaternion + corrected gyro/accel/mag + raw counts + sequence).
// The HTTP handler only copies it (no I2C), so the dashboard can poll
// it every 50 ms while full telemetry publishes every 200 ms. The
// telemetry IMU fields reuse the same snapshot: attitude and raw
// values come from the same instant, and the MPU is not read twice.
// Written by ahrsStep() and copied by readers under ahrsStateMutex,
// so nobody can see a half-updated snapshot.
struct AhrsSnapshot {
  uint32_t seq = 0;
  uint32_t stepMs = 0;
  float quat[4] = {1.f, 0.f, 0.f, 0.f};  // [w, x, y, z], like ahrsQ
  float gyroCorrDps[3] = {0.f, 0.f, 0.f};  // 보정 자이로 (몸체 좌표계)
  float accelCorrG[3] = {0.f, 0.f, 0.f};   // 보정 가속도 (몸체 좌표계), g
  float magUt[3] = {0.f, 0.f, 0.f};        // 보정 자력 (몸체 좌표계), uT
  bool magValid = false;
  bool ready = false, still = false, magCalibrated = false;
  bool accelRejected = false, magRejected = false;
  float rateHz = 0.f;
  uint32_t calibFlags = 0;
  // 전체 텔레메트리용 원값 (센서 좌표계, 읽은 그대로).
  // Raw counts for full telemetry (sensor frame, exactly as read).
  int16_t accelRaw[3] = {0, 0, 0}, gyroRaw[3] = {0, 0, 0};
  int16_t magRaw[3] = {0, 0, 0};
  int16_t tempRaw = 0;
  bool tempValid = false;
  // 보정값 복사본 (텔레메트리가 전역 변수를 직접 읽지 않게).
  // Calibration copies, so telemetry never reads the live globals.
  float gyroBiasDps[3] = {0.f, 0.f, 0.f};
  float accelBiasG[3] = {0.f, 0.f, 0.f};
  float accelScale[3] = {1.f, 1.f, 1.f};
  float magOffsetCounts[3] = {0.f, 0.f, 0.f};
  float magScale[3] = {1.f, 1.f, 1.f};
  float magFieldUt = 0.f;
};
AhrsSnapshot ahrsSnap;

// ---- 센서 태스크 작업 칸 / Sensor-job slot (SensorJob.h 참고) ----
SensorJob sensorJob;
// 0=빈 칸 1=대기 중 2=실행 중 3=완료 4=취소됨(핸들러 시간 초과)
// 5=핸들러가 채우는 중. 센서 태스크는 1일 때만 실행합니다.
// 0 free, 1 pending, 2 running, 3 done, 4 cancelled (handler timed
// out), 5 handler is filling it. The sensor task runs state 1 only.
std::atomic<uint8_t> sensorJobState{0};

// 센서 태스크 협력 스케줄러 (정의는 파일 뒤쪽). 긴 대기 중에도
// AHRS 100 Hz와 광학 TX, BLE 수신이 멈추지 않게 중간에 불러 줍니다.
// Cooperative sensor-task scheduler (defined later in the file).
// Long waits call these so the 100 Hz AHRS, optical TX and BLE
// draining keep running instead of stalling behind one wait.
void pumpSensorWork();
void sensorWaitMs(uint32_t ms);

// ---- Calibration jobs (POST /api/v1/calib/*) ----
// The HTTP handler only arms a job; the sensor task's 100 Hz AHRS
// step consumes the raw samples, so calibration never blocks HTTP
// or the telemetry sampler.
// Gyro: 300 still samples -> bias, NVS-saved. Accel face: 100 still
// samples with the named face DOWN (gravity along that sensor axis).
// Face order: 0:+X 1:-X 2:+Y 3:-Y 4:+Z 5:-Z. Mag: no AHRS job — the
// min/max tracker always runs; POST /calib/mag start/save/reset
// controls it (see handleCalibMag).
enum AhrsCalibJob : uint8_t { CALIB_JOB_NONE = 0, CALIB_JOB_GYRO, CALIB_JOB_ACCEL_FACE };
AhrsCalibJob calibJob = CALIB_JOB_NONE;
uint32_t calibJobId = 0, calibNextJobId = 1;
uint32_t calibJobStartMs = 0;  // 수동 보정 시간 제한 / job timeout
int calibFace = -1;
int calibSamples = 0;
double calibSum[3] = {0, 0, 0}, calibSumSq[3] = {0, 0, 0};
bool calibFaceDone[6] = {false, false, false, false, false, false};
float calibFaceMean[6][3] = {{0}};
char calibStatus[32] = "idle";
bool calibMagActive = false;

// ---- 거리센서·CdS 사용자 보정 / ToF + CdS user calibration ----
// 거리센서(ToF10120)는 설치 위치마다 몇 mm씩 어긋날 수 있어서,
// 자로 잰 실제 거리와 센서값의 차이(오프셋)를 저장해 더합니다.
// CdS 4채널은 빛이 없어도 작은 전압(암전류)이 나와서, 센서를
// 가린 상태의 값을 베이스라인으로 저장해 빼 줍니다.
// 둘 다 NVS("mira-calib")에 저장돼 재부팅해도 유지됩니다.
// The ToF10120 can read a few mm off depending on mounting, so we
// store offset = measured-with-a-ruler minus sensor value and add
// it to every reading. Each CdS channel shows a small voltage even
// in darkness (dark current), so we store the covered-sensor values
// as a baseline and subtract them. Both live in NVS ("mira-calib")
// and survive reboot. POST /api/v1/calib/tof, /api/v1/calib/cds.
std::atomic<int> tofOffsetMm{0};        // 더할 오프셋 / offset to add, mm
std::atomic<bool> tofCalibrated{false};
std::atomic<int> lastTofRawMm{-1};      // 최근 원값 / latest raw mm (-1 = 없음)
std::atomic<uint32_t> lastTofMs{0};     // 그 시각 / when it was read
std::atomic<float> cdsDarkV[4] = {};    // 채널별 베이스라인 / dark baseline, V
std::atomic<bool> cdsDarkCalibrated{false};
std::atomic<float> lastCdsRawV[4] = {}; // 최근 원값 / latest raw volts
std::atomic<bool> lastCdsValid[4] = {};
std::atomic<uint32_t> lastCdsMs{0};

// 부팅할 때 저장된 보정을 읽어 옵니다. / Load saved values at boot.
void loadSensorCalib() {
  Preferences nvs;
  if (!nvs.begin("mira-calib", true)) return;
  if (nvs.isKey("tof-off")) {
    tofOffsetMm.store(nvs.getInt("tof-off", 0));
    tofCalibrated.store(true);
  }
  float dark[4];
  if (nvs.getBytesLength("cds-dark") == sizeof(dark) &&
      nvs.getBytes("cds-dark", dark, sizeof(dark)) == sizeof(dark)) {
    bool ok = true;
    for (int i = 0; i < 4; ++i)
      if (!(dark[i] >= 0.f && dark[i] < 4.096f)) ok = false;
    if (ok) {
      for (int i = 0; i < 4; ++i) cdsDarkV[i].store(dark[i]);
      cdsDarkCalibrated.store(true);
    }
  }
  Serial.printf("Sensor calib: tof offset=%d mm (%s), cds dark %s\n",
                tofOffsetMm.load(), tofCalibrated.load() ? "saved" : "none",
                cdsDarkCalibrated.load() ? "saved" : "none");
}

// 보정값을 NVS에 저장합니다. reset이면 저장된 값을 지웁니다.
// Save one calibration to NVS; reset removes the stored value.
bool saveTofCalib() {
  Preferences nvs;
  if (!nvs.begin("mira-calib")) return false;
  if (tofCalibrated.load())
    return nvs.putInt("tof-off", tofOffsetMm.load()) == sizeof(int32_t);
  return !nvs.isKey("tof-off") || nvs.remove("tof-off");
}
bool saveCdsCalib() {
  Preferences nvs;
  if (!nvs.begin("mira-calib")) return false;
  if (!cdsDarkCalibrated.load())
    return !nvs.isKey("cds-dark") || nvs.remove("cds-dark");
  float dark[4];
  for (int i = 0; i < 4; ++i) dark[i] = cdsDarkV[i].load();
  return nvs.putBytes("cds-dark", dark, sizeof(dark)) == sizeof(dark);
}

void setCalibStatus(const char* s) {
  strncpy(calibStatus, s, sizeof(calibStatus) - 1);
  calibStatus[sizeof(calibStatus) - 1] = '\0';
}

bool ahrsMagCalibrated() {
  if (ahrsCalibFlags & CALIB_MAG) return true;
  if (!magMinMaxSeeded) return false;
  for (int i = 0; i < 3; ++i)
    if (magMaxCounts[i] - magMinCounts[i] <= MAG_RANGE_MIN_COUNTS) return false;
  return true;
}

// Sensor frame -> body frame remap (BoardConfig; identity until the
// gravity test in the header comment above proves otherwise).
void applySensorFrame(const float in[3], float out[3]) {
  for (int i = 0; i < 3; ++i) out[i] = SENSOR_AXIS_SIGN[i] * in[SENSOR_AXIS_MAP[i]];
}

struct AhrsCalibBlob {
  float gyroBias[3];   // rad/s
  float accOff[3];     // g
  float accScale[3];
  float magOff[3];     // counts
  float magScale[3];
  float magFieldUt;    // uT
  uint32_t flags;
};

// 보정값을 기본값으로 되돌립니다 (다른 IMU 모듈의 보정 폐기용).
// Reset calibration to defaults (discarding another module's data).
void resetAhrsCalibDefaults() {
  for (int i = 0; i < 3; ++i) {
    gyroBiasRadS[i] = 0.f;
    accelOffsetG[i] = 0.f;
    accelScale[i] = 1.f;
    magOffsetCounts[i] = 0.f;
    magScale[i] = 1.f;
    magMinCounts[i] = 0.f;
    magMaxCounts[i] = 0.f;
  }
  magMinMaxSeeded = false;
  magFieldUt = 0.f;
  ahrsCalibFlags = 0;
}

// 부팅 때 한 번만 읽습니다. whoAmI는 지금 장착된 칩입니다. 저장된
// 보정이 다른 모델(9250<->6500 교체) 것이면 바이어스가 전혀 달라
// 드리프트 원인이 되므로 버리고 부팅 보정으로 다시 잽니다.
// 모델 기록이 없는 옛 저장본은 그대로 받아들입니다.
// Loaded once per boot. whoAmI is the fitted chip; calibration saved
// for the other model (9250<->6500 swap) has a completely different
// bias and would itself cause drift, so it is discarded and the
// boot calibration re-measures. Old saves without a model record
// are accepted as before.
void loadAhrsCalib(uint8_t whoAmI) {
  Preferences nvs;
  AhrsCalibBlob b{};
  if (!nvs.begin("mira-ahrs", true) || nvs.getBytesLength("cal-v1") != sizeof(b) ||
      nvs.getBytes("cal-v1", &b, sizeof(b)) != sizeof(b) || !(b.flags & 7)) {
    Serial.println("AHRS calib: no stored calibration in NVS (mira-ahrs/cal-v1)");
    return;
  }
  const uint8_t storedWho = nvs.getUChar("imu-who", 0);
  if (storedWho && storedWho != whoAmI) {
    Serial.printf("AHRS calib: stored calibration is for WHO_AM_I=0x%02X, "
                  "fitted chip is 0x%02X; discarded, boot calibration will re-measure\n",
                  unsigned(storedWho), unsigned(whoAmI));
    resetAhrsCalibDefaults();
    return;
  }
  bool ok = true;
  for (int i = 0; i < 3; ++i) {
    if (!(b.accScale[i] > 0.5f && b.accScale[i] < 2.f) ||
        !(b.magScale[i] > 0.5f && b.magScale[i] < 2.f) ||
        fabsf(b.accOff[i]) > 0.5f || fabsf(b.magOff[i]) > 2000.f ||
        fabsf(b.gyroBias[i]) > 20.f * DPS_TO_RAD) ok = false;
  }
  if (!ok || !(b.magFieldUt >= 0.f && b.magFieldUt < 200.f)) {
    Serial.println("AHRS calib: stored blob failed sanity check, ignored");
    return;
  }
  for (int i = 0; i < 3; ++i) {
    gyroBiasRadS[i] = b.gyroBias[i];
    accelOffsetG[i] = b.accOff[i];
    accelScale[i] = b.accScale[i];
    magOffsetCounts[i] = b.magOff[i];
    magScale[i] = b.magScale[i];
    // Seed the min/max tracker around the stored offset so live
    // tracking can expand it without jumping the applied offset.
    magMinCounts[i] = b.magOff[i] - 250.f;
    magMaxCounts[i] = b.magOff[i] + 250.f;
  }
  magMinMaxSeeded = true;
  magFieldUt = b.magFieldUt;
  ahrsCalibFlags = b.flags & 7;
  Serial.printf("AHRS calib loaded from NVS: flags=%lu gyro_bias_dps=%.2f %.2f %.2f\n",
                (unsigned long)ahrsCalibFlags, gyroBiasRadS[0] * RAD_TO_DPS,
                gyroBiasRadS[1] * RAD_TO_DPS, gyroBiasRadS[2] * RAD_TO_DPS);
}

bool saveAhrsCalib() {
  AhrsCalibBlob b{};
  for (int i = 0; i < 3; ++i) {
    b.gyroBias[i] = gyroBiasRadS[i];
    b.accOff[i] = accelOffsetG[i];
    b.accScale[i] = accelScale[i];
    b.magOff[i] = magOffsetCounts[i];
    b.magScale[i] = magScale[i];
  }
  b.magFieldUt = magFieldUt;
  b.flags = ahrsCalibFlags;
  Preferences nvs;
  if (!nvs.begin("mira-ahrs") || nvs.putBytes("cal-v1", &b, sizeof(b)) != sizeof(b)) {
    Serial.println("AHRS calib: NVS save failed");
    return false;
  }
  // 어느 모델의 보정인지 함께 남깁니다 (교체 감지용).
  // Record which model this calibration belongs to (swap check).
  const uint8_t who = imuWhoAmI.load();
  if (who) nvs.putUChar("imu-who", who);
  return true;
}

bool readImuRaw(int16_t accel[3], int16_t gyro[3], int16_t& tempRaw) {
  uint8_t raw[14];
  if (!readReg(MPU9250_ADDR, 0x3b, raw, sizeof(raw))) return false;
  for (int i = 0; i < 3; ++i) {
    accel[i] = int16_t(wordAt(raw + 2 * i));
    gyro[i] = int16_t(wordAt(raw + 8 + 2 * i));
  }
  tempRaw = int16_t(wordAt(raw + 6));  // 칩 온도 원값 / die temperature
  return true;
}
bool readMagRaw(int16_t mag[3]) {
  // MPU6500에는 지자기(AK8963)가 없습니다. 읽으려 하면 매번 I2C
  // 실패와 지연만 생기므로, 모델이 9250일 때만 읽습니다. AHRS·
  // 직접 읽기·안전모드가 모두 이 함수를 거치므로 여기가 유일한
  // 관문입니다.
  // MPU6500 has no magnetometer (no AK8963): attempting the read
  // would only add an I2C failure and delay every step, so read
  // only on MPU9250. AHRS, the direct-read path and safe mode all
  // come through here, so this is the single gate.
  if (!imuHasMagnetometer()) return false;
  uint8_t m[8];
  // AK8963 burst from ST1 (0x02): ST1, HXL/HXH, HYL/HYH, HZL/HZH, ST2.
  // Reading ST2 clears DRDY so the next 100 Hz measurement can start.
  // m[7] bit 3 (HOFL) = magnetic overflow -> sample unusable.
  if (!readReg(0x0c, 0x02, m, 8) || !(m[0] & 1) || (m[7] & 8)) return false;
  for (int i = 0; i < 3; ++i) mag[i] = int16_t((uint16_t(m[2 + 2 * i]) << 8) | m[1 + 2 * i]);
  return true;
}

// 부팅 자세 초기화: 가만히 있을 때 잰 가속도(중력 방향)로 롤/피치를
// 바로 맞추고, 지자기 보정이 있을 때만 요까지 맞춥니다. 쿼터니언을
// 단위값에서 시작하면 기울어진 채 켰을 때 한동안 자세가 흘러갑니다.
// Boot attitude initialisation: roll/pitch straight from the gravity
// direction measured while still; yaw too when a mag calibration
// exists. Starting from identity makes a tilted power-on drift while
// the filter converges. accelG/magUt are sensor-frame, corrected.
void initAttitudeFromAccelMag(const float accelG[3], const float magUt[3],
                              bool useMag) {
  float a[3], m[3];
  applySensorFrame(accelG, a);
  applySensorFrame(magUt, m);
  const float aNorm = sqrtf(a[0] * a[0] + a[1] * a[1] + a[2] * a[2]);
  if (!(aNorm > 0.5f && aNorm < 1.5f)) return;
  const float ax = a[0] / aNorm, ay = a[1] / aNorm, az = a[2] / aNorm;
  const float roll = atan2f(ay, az);
  const float pitch = atan2f(-ax, sqrtf(ay * ay + az * az));
  float yaw = 0.f;
  if (useMag) {
    // 지자기를 수평면으로 되돌려 방위를 구합니다.
    // Tilt-compensate the mag vector back to the level frame.
    const float cp = cosf(roll), sp = sinf(roll);
    const float ct = cosf(pitch), st = sinf(pitch);
    const float y1 = cp * m[1] - sp * m[2];
    const float z1 = sp * m[1] + cp * m[2];
    const float x2 = ct * m[0] + st * z1;
    if (sqrtf(x2 * x2 + y1 * y1) > 1.f) yaw = -atan2f(y1, x2);
  }
  const float cy = cosf(yaw / 2), sy = sinf(yaw / 2);
  const float ct = cosf(pitch / 2), st = sinf(pitch / 2);
  const float cp = cosf(roll / 2), sp = sinf(roll / 2);
  ahrsQ[0] = cy * ct * cp + sy * st * sp;
  ahrsQ[1] = cy * ct * sp - sy * st * cp;
  ahrsQ[2] = cy * st * cp + sy * ct * sp;
  ahrsQ[3] = sy * ct * cp - cy * st * sp;
  Serial.printf("AHRS initial attitude: roll=%.1f pitch=%.1f yaw=%.1f deg%s\n",
                roll * RAD_TO_DPS, pitch * RAD_TO_DPS, yaw * RAD_TO_DPS,
                useMag ? " (mag)" : " (yaw from filter)");
}

// 전원을 켜면 가장 먼저 하는 보정입니다. 0.5초 블록 단위로 정지
// 여부를 분산으로 판정해, 정지 블록만 모아 자이로 바이어스를
// 평균냅니다. 움직이고 있으면 최대 12초까지 기다리며 다시 시도하고,
// 그래도 안 되면 저장된 바이어스를 쓰고 로그로 알립니다 (그 뒤에도
// 정지 시 온라인 재추정이 바이어스를 계속 바로잡습니다).
// 가속도 바이어스는 여기서 재지 않습니다 (6면 보정 사용).
// First thing at power-on. Samples are gathered in 0.5 s blocks;
// only blocks whose raw scatter says "still" are averaged into the
// gyro bias. If the satellite is moving it keeps retrying for up
// to 12 s, then falls back to the stored bias and says so in the
// log (the still re-bias estimator keeps correcting it afterwards).
// Accel bias is not estimated here (use the 6-face calibration).
void calibrateGyroBias() {
  Serial.println("AHRS boot calibration: keep the satellite still "
                 "(위성을 가만히 두세요)");
  // 센서 안정화 대기 / let the sensor settle after init.
  for (int i = 0; i < 30; ++i) {
    int16_t a[3], g[3], tempRaw;
    readImuRaw(a, g, tempRaw);
    sensorWaitMs(10);
  }
  double gSum[3] = {0, 0, 0}, aSum[3] = {0, 0, 0}, mSum[3] = {0, 0, 0};
  int n = 0, mN = 0;
  const uint32_t startMs = millis();
  uint32_t lastLogMs = startMs;
  bool stillSeen = false;
  while (n < GYRO_CAL_SAMPLES && millis() - startMs < BOOT_CAL_TIMEOUT_MS) {
    double bGSum[3] = {0, 0, 0}, bGSq[3] = {0, 0, 0};
    double bASum[3] = {0, 0, 0}, bASq[3] = {0, 0, 0}, bMSum[3] = {0, 0, 0};
    int bn = 0, bMN = 0;
    for (int i = 0; i < BOOT_CAL_BLOCK_SAMPLES; ++i) {
      int16_t a[3], g[3], m[3], tempRaw;
      if (readImuRaw(a, g, tempRaw)) {
        for (int k = 0; k < 3; ++k) {
          const double dps = g[k] / 131.0;
          const double acc = a[k] / 16384.0;
          bGSum[k] += dps; bGSq[k] += dps * dps;
          bASum[k] += acc; bASq[k] += acc * acc;
        }
        ++bn;
        if (readMagRaw(m)) {
          for (int k = 0; k < 3; ++k) bMSum[k] += m[k];
          ++bMN;
        }
      }
      sensorWaitMs(10);  // 기다리는 동안에도 다른 센서 작업은 계속됩니다
    }
    if (bn < BOOT_CAL_BLOCK_SAMPLES / 2) continue;  // 읽기 실패 블록
    bool still = true;
    double gMeanNormSq = 0, aMeanNormSq = 0;
    for (int k = 0; k < 3; ++k) {
      const double gMean = bGSum[k] / bn;
      const double aMean = bASum[k] / bn;
      const double gVar = bGSq[k] / bn - gMean * gMean;
      const double aVar = bASq[k] / bn - aMean * aMean;
      if (sqrt(gVar > 0 ? gVar : 0) > STILL_GYRO_STD_DPS) still = false;
      if (sqrt(aVar > 0 ? aVar : 0) > STILL_ACCEL_STD_G) still = false;
      gMeanNormSq += gMean * gMean;
      aMeanNormSq += aMean * aMean;
    }
    const double aNorm = sqrt(aMeanNormSq);
    if (sqrt(gMeanNormSq) > STILL_RAW_GYRO_MAX_DPS) still = false;
    if (aNorm < STILL_ACCEL_NORM_MIN_G || aNorm > STILL_ACCEL_NORM_MAX_G)
      still = false;
    if (still) {
      if (!stillSeen) {
        stillSeen = true;
        Serial.println("AHRS boot calibration: still detected, measuring...");
      }
      for (int k = 0; k < 3; ++k) {
        gSum[k] += bGSum[k];
        aSum[k] += bASum[k];
        mSum[k] += bMSum[k];
      }
      n += bn;
      mN += bMN;
    } else if (millis() - lastLogMs >= 2000) {
      lastLogMs = millis();
      Serial.printf("AHRS boot calibration: moving, waiting for still "
                    "(%d/%d samples, %lu ms left)\n",
                    n, GYRO_CAL_SAMPLES,
                    (unsigned long)(BOOT_CAL_TIMEOUT_MS - (millis() - startMs)));
    }
  }
  const uint32_t elapsedMs = millis() - startMs;
  if (n >= BOOT_CAL_MIN_SAMPLES) {
    float meanDps[3];
    for (int k = 0; k < 3; ++k) meanDps[k] = float(gSum[k] / n);
    if (ahrsStateMutex) xSemaphoreTake(ahrsStateMutex, portMAX_DELAY);
    for (int k = 0; k < 3; ++k) gyroBiasRadS[k] = meanDps[k] * DPS_TO_RAD;
    ahrsCalibFlags |= CALIB_GYRO;
    if (ahrsStateMutex) xSemaphoreGive(ahrsStateMutex);
    saveAhrsCalib();
    Serial.printf("AHRS gyro bias calibrated at boot from %d still samples "
                  "in %lu ms: %.2f %.2f %.2f dps\n",
                  n, (unsigned long)elapsedMs,
                  meanDps[0], meanDps[1], meanDps[2]);
  } else {
    Serial.printf("AHRS boot calibration: no still window in %lu ms "
                  "(%d samples); keeping stored bias %.2f %.2f %.2f dps, "
                  "still re-bias will correct it\n",
                  (unsigned long)elapsedMs, n,
                  gyroBiasRadS[0] * RAD_TO_DPS, gyroBiasRadS[1] * RAD_TO_DPS,
                  gyroBiasRadS[2] * RAD_TO_DPS);
  }
  // 정지 블록이 조금이라도 있으면 중력 방향으로 자세를 초기화합니다.
  // With any still block, initialise attitude from gravity.
  if (n >= BOOT_CAL_BLOCK_SAMPLES) {
    float accelG[3], magUt[3] = {0.f, 0.f, 0.f};
    for (int k = 0; k < 3; ++k)
      accelG[k] = (float(aSum[k] / n) - accelOffsetG[k]) * accelScale[k];
    bool useMag = false;
    if (mN >= BOOT_CAL_BLOCK_SAMPLES / 2 && imuHasMagnetometer() &&
        (ahrsCalibFlags & CALIB_MAG)) {
      float normSq = 0;
      for (int k = 0; k < 3; ++k) {
        magUt[k] = (float(mSum[k] / mN) - magOffsetCounts[k]) *
                   magScale[k] * AK8963_UT_PER_COUNT * magAsaFactor[k];
        normSq += magUt[k] * magUt[k];
      }
      const float norm = sqrtf(normSq);
      useMag = norm >= MAG_FIELD_MIN_UT && norm <= MAG_FIELD_MAX_UT;
    }
    if (ahrsStateMutex) xSemaphoreTake(ahrsStateMutex, portMAX_DELAY);
    initAttitudeFromAccelMag(accelG, magUt, useMag);
    if (ahrsStateMutex) xSemaphoreGive(ahrsStateMutex);
  }
  stillStatsSamples = 0;  // 정지 통계는 AHRS 시작부터 새로 / fresh stats
  ahrsCalibrated = true;
}

// x-io Fusion-style 9-axis update. Inputs are bias-corrected and
// sensor-to-body remapped: accel in g, gyro in rad/s, mag in uT.
// Proportional feedback only (no Ki integrator): the correction is
// gain * (accel error + mag error), where each error is the cross
// product of the estimated and measured field direction. A step whose
// accel or mag fails its rejection test contributes no error from
// that sensor (pure gyro integration for that step) instead of
// injecting linear acceleration / magnetic distortion into attitude.
// The quaternion is re-normalised every step.
void fusionUpdate(float ax, float ay, float az, float gx, float gy, float gz,
                  float mx, float my, float mz, bool hasMag, float dt, float gain,
                  bool& accelRejected, bool& magRejected) {
  accelRejected = false;
  magRejected = false;
  const float q0 = ahrsQ[0], q1 = ahrsQ[1], q2 = ahrsQ[2], q3 = ahrsQ[3];
  // Estimated gravity direction in the body frame.
  const float vx = 2.f * (q1 * q3 - q0 * q2);
  const float vy = 2.f * (q0 * q1 + q2 * q3);
  const float vz = q0 * q0 - q1 * q1 - q2 * q2 + q3 * q3;
  float ex = 0.f, ey = 0.f, ez = 0.f;
  const float aNorm = sqrtf(ax * ax + ay * ay + az * az);
  if (!(aNorm > 1e-6f)) {
    accelRejected = true;
  } else {
    const float axn = ax / aNorm, ayn = ay / aNorm, azn = az / aNorm;
    const float angleDeg =
        acosf(constrain(axn * vx + ayn * vy + azn * vz, -1.f, 1.f)) * RAD_TO_DPS;
    if (aNorm < FUSION_ACCEL_NORM_MIN_G || aNorm > FUSION_ACCEL_NORM_MAX_G ||
        angleDeg > FUSION_ACCEL_REJECT_DEG) {
      accelRejected = true;  // linear acceleration / shock: ignore accel this step
    } else {
      ex = ayn * vz - azn * vy;
      ey = azn * vx - axn * vz;
      ez = axn * vy - ayn * vx;
    }
  }
  if (hasMag) {
    const float mNorm = sqrtf(mx * mx + my * my + mz * mz);
    bool ok = mNorm > 1e-6f && mNorm >= MAG_FIELD_MIN_UT && mNorm <= MAG_FIELD_MAX_UT &&
              (magFieldUt <= 0.f || fabsf(mNorm - magFieldUt) < 0.35f * magFieldUt);
    float mxn = 0.f, myn = 0.f, mzn = 0.f;
    float wx = 0.f, wy = 0.f, wz = 0.f;
    if (ok) {
      mxn = mx / mNorm; myn = my / mNorm; mzn = mz / mNorm;
      // Reference direction of the Earth's field: project the measured
      // field onto the horizontal plane (bx, bz), then rotate back.
      const float hx = 2.f * mxn * (0.5f - q2 * q2 - q3 * q3) + 2.f * myn * (q1 * q2 - q0 * q3) + 2.f * mzn * (q1 * q3 + q0 * q2);
      const float hy = 2.f * mxn * (q1 * q2 + q0 * q3) + 2.f * myn * (0.5f - q1 * q1 - q3 * q3) + 2.f * mzn * (q2 * q3 - q0 * q1);
      const float hz = 2.f * mxn * (q1 * q3 - q0 * q2) + 2.f * myn * (q2 * q3 + q0 * q1) + 2.f * mzn * (0.5f - q1 * q1 - q2 * q2);
      const float bx = sqrtf(hx * hx + hy * hy);
      const float bz = hz;
      wx = 2.f * bx * (0.5f - q2 * q2 - q3 * q3) + 2.f * bz * (q1 * q3 - q0 * q2);
      wy = 2.f * bx * (q1 * q2 - q0 * q3) + 2.f * bz * (q0 * q1 + q2 * q3);
      wz = 2.f * bx * (q0 * q2 + q1 * q3) + 2.f * bz * (0.5f - q1 * q1 - q2 * q2);
      const float wNorm = sqrtf(wx * wx + wy * wy + wz * wz);
      const float angleDeg = wNorm > 1e-6f
          ? acosf(constrain((mxn * wx + myn * wy + mzn * wz) / wNorm, -1.f, 1.f)) * RAD_TO_DPS
          : 180.f;
      if (angleDeg > FUSION_MAG_REJECT_DEG) ok = false;  // magnetic distortion: ignore mag
    }
    if (!ok) {
      magRejected = true;
    } else {
      ex += myn * wz - mzn * wy;
      ey += mzn * wx - mxn * wz;
      ez += mxn * wy - myn * wx;
    }
  }
  gx += gain * ex; gy += gain * ey; gz += gain * ez;
  const float qDot0 = 0.5f * (-q1 * gx - q2 * gy - q3 * gz);
  const float qDot1 = 0.5f * (q0 * gx + q2 * gz - q3 * gy);
  const float qDot2 = 0.5f * (q0 * gy - q1 * gz + q3 * gx);
  const float qDot3 = 0.5f * (q0 * gz + q1 * gy - q2 * gx);
  ahrsQ[0] = q0 + qDot0 * dt;
  ahrsQ[1] = q1 + qDot1 * dt;
  ahrsQ[2] = q2 + qDot2 * dt;
  ahrsQ[3] = q3 + qDot3 * dt;
  const float norm = sqrtf(ahrsQ[0] * ahrsQ[0] + ahrsQ[1] * ahrsQ[1] + ahrsQ[2] * ahrsQ[2] + ahrsQ[3] * ahrsQ[3]);
  if (norm > 1e-6f) for (int i = 0; i < 4; ++i) ahrsQ[i] /= norm;
}

// Adopt the running min/max hard/soft-iron calibration as the applied
// one. Only auto-adopted while no NVS mag calibration exists, so a
// stored calibration never jumps mid-session; with a stored one the
// tracker is informational until POST /api/v1/calib/mag save.
void adoptMagMinMax() {
  if ((ahrsCalibFlags & CALIB_MAG) || !magMinMaxSeeded) return;
  float span[3];
  for (int i = 0; i < 3; ++i) {
    span[i] = magMaxCounts[i] - magMinCounts[i];
    if (span[i] <= MAG_RANGE_MIN_COUNTS) return;
  }
  const float avg = (span[0] + span[1] + span[2]) / 3.f;
  for (int i = 0; i < 3; ++i) {
    magOffsetCounts[i] = (magMaxCounts[i] + magMinCounts[i]) / 2.f;
    magScale[i] = constrain(avg / span[i], 0.5f, 2.f);
  }
}

// One 100 Hz Fusion step: read the IMU (and mag when ready), correct
// the bias, run the Fusion update, publish the snapshot. This runs
// only in the sensor task, which also runs the telemetry sampler, so
// the MPU read can never interleave with another I2C transaction and
// no bus lock is needed. The state mutex is taken only to copy the
// calibration values in and the snapshot out -- never across the I2C
// read -- so the attitude handler is never blocked behind a read.
// dt comes from micros(), not from a fixed 10 ms assumption.
// 센서 태스크 안에서만 실행됩니다. 텔레메트리 샘플러와 같은
// 태스크라 I2C 트랜잭션이 서로 끼어들 수 없고, 버스 잠금이
// 필요 없습니다.
void ahrsStep() {
  if (!mpuReady || !ahrsCalibrated) return;
  int16_t aRaw[3], gRaw[3], mRaw[3], tempRaw;
  const bool haveImu = readImuRaw(aRaw, gRaw, tempRaw);
  if (!haveImu) {
    // 읽기가 0.5초 넘게 계속 실패하면 칩이 죽은 것으로 보고
    // takeSample()이 다시 초기화하게 합니다. 한두 번의 실패는
    // 그 스텝만 건너뜁니다 (자세는 직전 값을 유지).
    // Continuous read failure for over 0.5 s means the chip is gone:
    // mark it so takeSample() re-initialises it. A single missed
    // step is just skipped; attitude keeps its last value.
    const uint32_t nowMs = millis();
    if (!mpuFailSinceMs) mpuFailSinceMs = nowMs;
    else if (nowMs - mpuFailSinceMs >= 500 && mpuReady) {
      mpuReady = false;
      ahrsReady = false;
      imuStatus = "read_failed";
    }
    return;
  }
  mpuFailSinceMs = 0;
  const bool haveMag = readMagRaw(mRaw);
  // 보정값을 복사해 옵니다. 자력 min/max 추적과 적용도 여기서
  // 합니다 (순수 계산이라 아주 짧습니다).
  // Copy the calibration values in; the mag min/max tracker and its
  // adoption also run here (pure maths, very short).
  float gyroBias[3], accOff[3], accScale[3], magOff[3], magSc[3];
  float mx = 0, my = 0, mz = 0;
  bool hasMag = false;
  if (ahrsStateMutex) xSemaphoreTake(ahrsStateMutex, portMAX_DELAY);
  if (haveMag) {
    if (!magMinMaxSeeded) {
      for (int i = 0; i < 3; ++i) { magMinCounts[i] = mRaw[i]; magMaxCounts[i] = mRaw[i]; }
      magMinMaxSeeded = true;
    } else {
      for (int i = 0; i < 3; ++i) {
        if (mRaw[i] < magMinCounts[i]) magMinCounts[i] = mRaw[i];
        if (mRaw[i] > magMaxCounts[i]) magMaxCounts[i] = mRaw[i];
      }
    }
    adoptMagMinMax();
    mx = (mRaw[0] - magOffsetCounts[0]) * magScale[0] * AK8963_UT_PER_COUNT * magAsaFactor[0];
    my = (mRaw[1] - magOffsetCounts[1]) * magScale[1] * AK8963_UT_PER_COUNT * magAsaFactor[1];
    mz = (mRaw[2] - magOffsetCounts[2]) * magScale[2] * AK8963_UT_PER_COUNT * magAsaFactor[2];
    hasMag = true;
    if (ahrsMagCalibrated()) {
      const float mNorm = sqrtf(mx * mx + my * my + mz * mz);
      magFieldUt = magFieldUt <= 0.f ? mNorm : magFieldUt + 0.001f * (mNorm - magFieldUt);
    }
  }
  for (int i = 0; i < 3; ++i) {
    gyroBias[i] = gyroBiasRadS[i];
    accOff[i] = accelOffsetG[i];
    accScale[i] = accelScale[i];
    magOff[i] = magOffsetCounts[i];
    magSc[i] = magScale[i];
  }
  // 지자기가 없는 MPU6500에서는 예전 보드에서 저장된 지자기 보정
  // (NVS)이 남아 있어도 보정됨/자기장 값으로 내보내지 않습니다.
  // On MPU6500 (no magnetometer) a mag calibration stored by a
  // previous board must not surface as calibrated/field values.
  const bool hasMagSensor = imuHasMagnetometer();
  const uint32_t calibFlags =
      hasMagSensor ? ahrsCalibFlags : (ahrsCalibFlags & ~CALIB_MAG);
  const float fieldUt = hasMagSensor ? magFieldUt : 0.f;
  const bool magCal = hasMagSensor && ahrsMagCalibrated();
  if (ahrsStateMutex) xSemaphoreGive(ahrsStateMutex);

  const uint32_t nowUs = micros();
  float dt = ahrsLastUs ? (nowUs - ahrsLastUs) / 1000000.f : 0.01f;
  ahrsLastUs = nowUs;
  if (!(dt > 0.f) || dt > 0.05f) {
    dt = 0.01f;  // measured dt; a late step never integrates a huge jump
    stillStatsSamples = 0;  // 긴 공백 뒤에는 정지 통계를 새로 / fresh stats after a gap
  }
  // Calibrated sensor-frame values, then the sensor->body remap.
  float aSens[3], gSens[3], mSens[3];
  for (int i = 0; i < 3; ++i) {
    aSens[i] = (aRaw[i] / 16384.f - accOff[i]) * accScale[i];
    gSens[i] = gRaw[i] / 131.f * DPS_TO_RAD - gyroBias[i];
    mSens[i] = i == 0 ? mx : (i == 1 ? my : mz);
  }
  float aBody[3], gBody[3], mBody[3];
  applySensorFrame(aSens, aBody);
  applySensorFrame(gSens, gBody);
  applySensorFrame(mSens, mBody);
  const float ax = aBody[0], ay = aBody[1], az = aBody[2];
  const float gx = gBody[0], gy = gBody[1], gz = gBody[2];
  // 정지 판정: 원값의 흔들림(분산)으로 봅니다. 바이어스가 틀어져
  // 있어도 가만히 있으면 산포는 작으므로 정지로 인정되고, 아래
  // 온라인 재추정이 바이어스를 바로잡습니다. (예전에는 보정된
  // 자이로 크기 < 2 dps가 조건이라, 바이어스가 2 dps 넘게 틀어지면
  // 영원히 움직이는 것으로 보여 보정이 안 됐습니다.)
  // Still detection from raw-value scatter (variance). A wrong bias
  // does not raise the scatter, so a resting satellite is recognised
  // and the re-bias below can fix the bias. (The old test, corrected
  // gyro < 2 dps, could never pass with a bias error above 2 dps.)
  {
    // 큰 움직임이 들어오면 통계를 버립니다. 안 그러면 분산이 천천히
    // 식어 멈춘 뒤에도 몇 초간 움직이는 것으로 보입니다.
    // A big motion resets the statistics; otherwise the variance
    // cools down slowly and stillness is recognised seconds late.
    if (stillStatsSamples >= 50) {
      bool bigMove = false;
      for (int i = 0; i < 3; ++i) {
        if (fabsf(gRaw[i] / 131.f - stillGyroMeanDps[i]) > 2.0f) bigMove = true;
        if (fabsf(aRaw[i] / 16384.f - stillAccelMeanG[i]) > 0.08f) bigMove = true;
      }
      if (bigMove) {
        stillStatsSamples = 0;
        for (int i = 0; i < 3; ++i) {
          stillGyroMeanDps[i] = gRaw[i] / 131.f;
          stillAccelMeanG[i] = aRaw[i] / 16384.f;
          stillGyroVarDps[i] = 0.f;
          stillAccelVarG[i] = 0.f;
        }
      }
    }
    const float alpha = stillStatsSamples < 50
                            ? 1.f / float(stillStatsSamples + 1)
                            : 0.02f;  // 약 0.5초 창 / ~0.5 s window
    for (int i = 0; i < 3; ++i) {
      const float gDps = gRaw[i] / 131.f;
      const float aG = aRaw[i] / 16384.f;
      const float gDelta = gDps - stillGyroMeanDps[i];
      const float aDelta = aG - stillAccelMeanG[i];
      stillGyroMeanDps[i] += alpha * gDelta;
      stillAccelMeanG[i] += alpha * aDelta;
      stillGyroVarDps[i] =
          (1.f - alpha) * (stillGyroVarDps[i] + alpha * gDelta * gDelta);
      stillAccelVarG[i] =
          (1.f - alpha) * (stillAccelVarG[i] + alpha * aDelta * aDelta);
    }
    ++stillStatsSamples;
  }
  const float rawAccelNorm = sqrtf(
      stillAccelMeanG[0] * stillAccelMeanG[0] +
      stillAccelMeanG[1] * stillAccelMeanG[1] +
      stillAccelMeanG[2] * stillAccelMeanG[2]);
  const float rawGyroMeanDps = sqrtf(
      stillGyroMeanDps[0] * stillGyroMeanDps[0] +
      stillGyroMeanDps[1] * stillGyroMeanDps[1] +
      stillGyroMeanDps[2] * stillGyroMeanDps[2]);
  bool stillNow = stillStatsSamples >= 50 &&
                  rawGyroMeanDps < STILL_RAW_GYRO_MAX_DPS &&
                  rawAccelNorm >= STILL_ACCEL_NORM_MIN_G &&
                  rawAccelNorm <= STILL_ACCEL_NORM_MAX_G;
  for (int i = 0; i < 3 && stillNow; ++i) {
    if (sqrtf(stillGyroVarDps[i]) > STILL_GYRO_STD_DPS) stillNow = false;
    if (sqrtf(stillAccelVarG[i]) > STILL_ACCEL_STD_G) stillNow = false;
  }
  if (stillNow) {
    if (++ahrsStillSteps >= STILL_STEPS_FOR_LOCK) ahrsStill = true;
  } else {
    ahrsStillSteps = 0;
    ahrsStill = false;
  }
  // Gain schedule: fast convergence for 3 s after start, then the
  // Fusion gain 0.5. While still-locked the gain is quartered — the
  // gyro still integrates, small corrections still apply, but accel/
  // mag noise can no longer jitter a resting satellite. This is gain
  // scheduling, not a deadband or smoothing filter: no measurement is
  // discarded or averaged away while moving.
  float gain = (millis() - ahrsStartMs < FUSION_INITIAL_MS) ? FUSION_GAIN_INITIAL : FUSION_GAIN;
  if (ahrsStill) gain *= 0.25f;
  bool accelRej = false, magRej = false;
  fusionUpdate(ax, ay, az, gx, gy, gz, mBody[0], mBody[1], mBody[2], hasMag, dt, gain,
               accelRej, magRej);
  ahrsAccelRejected = accelRej;
  ahrsMagRejected = magRej;
  ahrsReady = true;
  // Measured Fusion rate (1 s window) for the attitude endpoint.
  ++ahrsStepCount;
  ++ahrsRateWindowSteps;
  if (ahrsRateWindowUs == 0) ahrsRateWindowUs = nowUs;
  if (nowUs - ahrsRateWindowUs >= 1000000) {
    ahrsRateHz = ahrsRateWindowSteps * 1000000.f / float(nowUs - ahrsRateWindowUs);
    ahrsRateWindowUs = nowUs;
    ahrsRateWindowSteps = 0;
  }

  // Publish the snapshot, re-bias the gyro while still, and feed any
  // calibration job. All pure maths under the state mutex.
  if (ahrsStateMutex) xSemaphoreTake(ahrsStateMutex, portMAX_DELAY);
  // Stationary gyro re-bias (Fusion-style bias estimator): while still,
  // nudge the bias toward the RAW gyro (1% per step, ~1 s time
  // constant at 100 Hz) so a bias that drifted after boot is
  // re-learned without ever chasing motion. NOTE: the target must be
  // the raw gyro, not the bias-corrected one — steering toward the
  // corrected value would converge to half the true bias. The mag
  // feedback alone cannot hold yaw against a multi-dps bias (the
  // horizontal field fraction here is only ~0.4, so the yaw error
  // signal is ~0.17*sin(error)); the bias estimator is what keeps
  // still yaw drift near zero. Deliberately NOT persisted to NVS on
  // every step (flash wear); persist via POST /api/v1/calib/gyro.
  // Caveat (same class as any still-based estimator): a sustained
  // constant-rate rotation (low scatter, |accel| ~ 1 g) looks
  // "still" and is partly absorbed as bias over ~seconds. The raw
  // mean guard (STILL_RAW_GYRO_MAX_DPS) only catches fast rotation.
  if (ahrsStill) {
    for (int i = 0; i < 3; ++i)
      gyroBiasRadS[i] += (gRaw[i] / 131.f * DPS_TO_RAD - gyroBiasRadS[i]) * 0.01f;
  }
  // 수동 보정은 30초 안에 정지 샘플을 못 모으면 실패로 끝냅니다.
  // 예전에는 영원히 running이라 다시 시작할 수도 없었습니다.
  // A manual job that cannot collect still samples in 30 s fails
  // instead of running forever and blocking the next attempt.
  if (calibJob != CALIB_JOB_NONE &&
      millis() - calibJobStartMs > CALIB_JOB_TIMEOUT_MS) {
    calibJob = CALIB_JOB_NONE;
    setCalibStatus("failed_timeout");
    Serial.printf("AHRS calib job timed out (%d samples); keep the "
                  "satellite still and retry\n", calibSamples);
  }
  // Calibration jobs consume still samples only; a moved sample is
  // skipped, never averaged in.
  if (calibJob == CALIB_JOB_GYRO && stillNow) {
    for (int k = 0; k < 3; ++k) {
      const double dps = gRaw[k] / 131.0;
      calibSum[k] += dps;
      calibSumSq[k] += dps * dps;
    }
    if (++calibSamples >= GYRO_CAL_SAMPLES) {
      bool ok = true;
      float meanDps[3];
      for (int k = 0; k < 3; ++k) {
        meanDps[k] = float(calibSum[k] / calibSamples);
        const double var = calibSumSq[k] / calibSamples - double(meanDps[k]) * meanDps[k];
        if (sqrt(var > 0 ? var : 0) > 1.5) ok = false;
      }
      if (ok) {
        for (int k = 0; k < 3; ++k) gyroBiasRadS[k] = meanDps[k] * DPS_TO_RAD;
        ahrsCalibFlags |= CALIB_GYRO;
        saveAhrsCalib();
        setCalibStatus("done");
        Serial.printf("AHRS gyro bias calibrated (manual): %.2f %.2f %.2f dps\n",
                      meanDps[0], meanDps[1], meanDps[2]);
      } else {
        setCalibStatus("failed_moved");
        Serial.println("AHRS gyro calibration failed: moved during sampling");
      }
      calibJob = CALIB_JOB_NONE;
    }
  } else if (calibJob == CALIB_JOB_ACCEL_FACE && stillNow && calibFace >= 0 &&
             fabsf(aRaw[calibFace / 2] / 16384.f) > 0.8f) {
    // 해당 축이 중력을 거의 다 받는 자세에서만 모읍니다 (면 섞임 방지).
    // Only collect while the named axis carries almost all gravity,
    // so samples from another face can never mix in.
    for (int k = 0; k < 3; ++k) {
      const double g = aRaw[k] / 16384.0;
      calibSum[k] += g;
      calibSumSq[k] += g * g;
    }
    if (++calibSamples >= ACCEL_FACE_SAMPLES) {
      for (int k = 0; k < 3; ++k) calibFaceMean[calibFace][k] = float(calibSum[k] / calibSamples);
      calibFaceDone[calibFace] = true;
      setCalibStatus("face_done");
      calibJob = CALIB_JOB_NONE;
      // All six faces done: offset = (pos+neg)/2, scale = 2/(pos-neg)
      // per axis, in g. Validated before saving.
      bool all = true;
      for (int f = 0; f < 6; ++f) all = all && calibFaceDone[f];
      if (all) {
        bool ok = true;
        float off[3], sc[3];
        for (int axis = 0; axis < 3; ++axis) {
          const float pos = calibFaceMean[2 * axis][axis];
          const float neg = calibFaceMean[2 * axis + 1][axis];
          const float span = pos - neg;
          off[axis] = (pos + neg) / 2.f;
          sc[axis] = span != 0.f ? 2.f / span : 0.f;
          if (!(span > 1.6f && span < 2.4f) || fabsf(off[axis]) > 0.5f ||
              !(sc[axis] > 0.8f && sc[axis] < 1.25f)) ok = false;
        }
        if (ok) {
          for (int i = 0; i < 3; ++i) { accelOffsetG[i] = off[i]; accelScale[i] = sc[i]; }
          ahrsCalibFlags |= CALIB_ACCEL;
          saveAhrsCalib();
          setCalibStatus("done");
        } else {
          setCalibStatus("failed_range");
        }
      }
    }
  }
  // 스냅샷 발행 / publish the snapshot for attitude + telemetry.
  // No smoothing is added here: 강한 스무딩/데드밴드로 드리프트를
  // 숨기지 않습니다.
  for (int i = 0; i < 4; ++i) ahrsSnap.quat[i] = ahrsQ[i];
  for (int i = 0; i < 3; ++i) {
    ahrsSnap.gyroCorrDps[i] = gBody[i] * RAD_TO_DPS;
    ahrsSnap.accelCorrG[i] = aBody[i];
    ahrsSnap.magUt[i] = mBody[i];
    ahrsSnap.accelRaw[i] = aRaw[i];
    ahrsSnap.gyroRaw[i] = gRaw[i];
    ahrsSnap.magRaw[i] = hasMag ? mRaw[i] : 0;
    ahrsSnap.gyroBiasDps[i] = gyroBiasRadS[i] * RAD_TO_DPS;
    ahrsSnap.accelBiasG[i] = accelOffsetG[i];
    ahrsSnap.accelScale[i] = accelScale[i];
    ahrsSnap.magOffsetCounts[i] = magOff[i];
    ahrsSnap.magScale[i] = magSc[i];
  }
  ahrsSnap.tempRaw = tempRaw;
  // 칩 온도가 물리 범위를 벗어나면 그 칸만 무효로 보냅니다.
  // An out-of-range die temperature invalidates only that field.
  ahrsSnap.tempValid = validImuTempC(tempRaw / 333.87f + 21.0f);
  ahrsSnap.magValid = hasMag;
  ahrsSnap.ready = true;
  ahrsSnap.still = ahrsStill;
  ahrsSnap.magCalibrated = magCal;
  ahrsSnap.accelRejected = accelRej;
  ahrsSnap.magRejected = magRej;
  ahrsSnap.rateHz = ahrsRateHz;
  ahrsSnap.calibFlags = calibFlags;
  ahrsSnap.magFieldUt = fieldUt;
  ++ahrsSnap.seq;
  ahrsSnap.stepMs = millis();
  if (ahrsStateMutex) xSemaphoreGive(ahrsStateMutex);
}

// 10 Hz (100 ms) is not feasible on this single sampler: one takeSample()
// already spends ~36 ms on the TCS3472 integration plus up to ~4x8 ms on
// ADS1115 conversions, I2C reads for ~10 devices, external-BLE TX and JSON
// serialisation, leaving no headroom for Wi-Fi/HTTP at 100 ms. 500 ms
// (2 Hz) is the full-telemetry cadence: the slow sensors (temperature,
// humidity, pressure, battery, distance, colour) do not change faster
// than that in practice, and the gap leaves the CPU and Wi-Fi free for
// the lightweight GET /api/v1/attitude endpoint, which the dashboard
// polls every 50 ms straight from the 100 Hz Fusion filter without
// sampling anything. Do not raise the full-sample rate back to 200 ms
// to "make attitude faster" — attitude speed now comes from the
// attitude endpoint, not from this interval.
// 전체 텔레메트리 주기 / full-telemetry period: 200 ms (5 Hz).
// 한 번 읽는 데 색상 적분 ~24 ms + CdS 변환 ~32 ms + I2C 읽기가 들어
// 100 ms는 무리이고, 200 ms면 HTTP와 자세(100 Hz)에 여유가 남습니다.
// Raw 숫자열이라 JSON보다 훨씬 작아 전송 부담도 줄었습니다.
// 실물에서 자세 지터가 보이면 250~500 ms로 되돌리세요 (검증 필요).
constexpr uint32_t SAMPLE_INTERVAL_MS = 200;
constexpr uint32_t SAFE_SAMPLE_INTERVAL_MS = 2000;  // 안전모드: 2초마다
uint32_t sequence, bleRxBytes;
// LED_CTL (GPIO15, J10-4 -> J18-5): illumination LED of the TYE-CS001
// colour-sensor module. Schematic gives no active level, so the polarity
// is a BoardConfig assumption (LED_CTL_ACTIVE_HIGH) to verify on hardware.
// GPIO15 is an ESP32 strapping pin: only driven as an output after boot.
std::atomic<bool> ledCtlOn{true};
bool ledCtlReady;
bool rtcClockSynced;  // Set by POST /api/v1/rtc; cleared if DS3231 reports OSF.
uint32_t publishedSampleMs;
String snapshot("T");  // 최신 raw 전체 텔레메트리 한 줄
StaticSemaphore_t snapshotMutexStorage;
SemaphoreHandle_t snapshotMutex;
std::atomic<bool> samplingInTask{false};  // 센서 태스크가 도는가
// HTTP queues a request under snapshotMutex. The sampler owns I2C, NVS and progress.
uint32_t whiteRequestId;
bool whiteRequestPending;
uint32_t activeWhiteRequest;
uint8_t measurementChipId;
WhiteSamples whiteSamples;
WhiteReference storedWhite{};
const char* whiteStatus = "idle";

// ===== 2) 센서 읽기 도우미 / Sensor read helpers (I2C) =====
bool probe(uint8_t address) {
  Wire.beginTransmission(address);
  return Wire.endTransmission() == 0;
}
bool writeReg(uint8_t address, uint8_t reg, const uint8_t* bytes, size_t count) {
  Wire.beginTransmission(address);
  Wire.write(reg);
  Wire.write(bytes, count);
  return Wire.endTransmission() == 0;
}
bool write8(uint8_t address, uint8_t reg, uint8_t value) {
  return writeReg(address, reg, &value, 1);
}
// 안전모드 상태 LED: 빨간불만 1초에 빠르게 두 번 깜빡입니다.
// 0~100ms 켜짐, 100~200 꺼짐, 200~300 켜짐, 300~1000 꺼짐.
// 초록/파랑은 항상 꺼집니다. 패턴이 바뀔 때만 I2C로 씁니다.
// Safe-mode status LED: red double-blink once per second
// (on 0-100 ms, off 100-200, on 200-300, off 300-1000).
// Green/blue stay off. Writes over I2C only when the pattern flips.
// Called from the sensor task (pumpSensorWork) and safe samples
// only: loop()/HTTP never touch I2C, so nothing can interleave.
bool safeStatusRedOn() {
  const uint32_t phase = millis() % 1000;
  return phase < 100 || (phase >= 200 && phase < 300);
}
std::atomic<int> safeStatusLedState{-1};  // -1 모름, 0 꺼짐, 1 빨강
void applySafeStatusLed() {
  if (!statusReady) return;
  const int want = safeStatusRedOn() ? 1 : 0;
  if (safeStatusLedState.exchange(want) == want) return;  // 변화 없음
  // 상태 LED는 active-low입니다 (takeSample의 mask 로직과 같은 방식).
  const uint8_t mask = want ? 1 : 0;  // bit0 = 빨강 red only
  if (!write8(TCA9536_ADDR, 1, 0xf8 | ((~mask) & 7)))
    safeStatusLedState.store(-1);  // 실패하면 다음에 다시 시도
}

bool write16(uint8_t address, uint8_t reg, uint16_t value) {
  const uint8_t data[] = {uint8_t(value >> 8), uint8_t(value)};
  return writeReg(address, reg, data, sizeof(data));
}
bool readReg(uint8_t address, uint8_t reg, uint8_t* bytes, uint8_t count) {
  Wire.beginTransmission(address);
  Wire.write(reg);
  if (Wire.endTransmission(false) != 0 || Wire.requestFrom(address, count) != count) return false;
  for (uint8_t i = 0; i < count; ++i) bytes[i] = Wire.read();
  return true;
}
uint16_t wordAt(const uint8_t* bytes) {
  return (uint16_t(bytes[0]) << 8) | bytes[1];
}
bool read16(uint8_t address, uint8_t reg, uint16_t& value) {
  uint8_t bytes[2];
  if (!readReg(address, reg, bytes, sizeof(bytes))) return false;
  value = wordAt(bytes);
  return true;
}

bool estimateBatteryLevel(float volts, float& percent) {
  if (BATTERY_LEVEL_V[0] <= 0 || volts <= 0) return false;
  for (int i = 1; i < 5; ++i)
    if (BATTERY_LEVEL_V[i] <= BATTERY_LEVEL_V[i-1]) return false;
  percent = 100;
  for (int i = 1; i < 5; ++i) {
    if (volts <= BATTERY_LEVEL_V[i]) {
      float step = (volts - BATTERY_LEVEL_V[i-1]) /
                   (BATTERY_LEVEL_V[i] - BATTERY_LEVEL_V[i-1]);
      percent = 25 * (i - 1 + constrain(step, 0.f, 1.f));
      break;
    }
  }
  return true;
}

// Fallback when BATTERY_LEVEL_V is unfilled (all zero): linear estimate
// between 3.0 V (empty) and 4.2 V (full) for a single Li-Po cell. This is
// an ESTIMATE only -- published as battery_pct_est, never as a measured
// level. Note battery_v is the load-rail voltage after the kill switch and
// shunt (INA U6 bus), not the BAT+ terminal voltage, so the estimate also
// sags under load and while charging.
// 배터리 잔량 추정 / battery level estimate (추정값! measured 아님).
// 리튬폴리머는 전압이 직선으로 떨어지지 않습니다. 3.7 V 부근에서 오래
// 머물고 끝에서 급히 떨어지므로, 실제 방전 곡선 모양의 표를 씁니다.
// (예전 직선식 3.0 V=0%, 4.2 V=100%는 3.7 V에서 58%라고 했지만 실제로는
//  약 35%라서 잔량이 실제보다 훨씬 많아 보였습니다.)
// 부하가 걸리면 전압이 처지므로(sag) 충전 중/부하 중에는 오차가 큽니다.
bool estimateBatteryLevelLinear(float volts, float& percent) {
  if (volts <= 0) return false;
  static constexpr float kV[] = {3.00f, 3.30f, 3.50f, 3.60f, 3.70f, 3.75f,
                                 3.80f, 3.85f, 3.90f, 4.00f, 4.10f, 4.20f};
  static constexpr float kPct[] = {0, 5, 10, 20, 35, 50, 60, 70, 80, 90, 95, 100};
  constexpr int kN = sizeof(kV) / sizeof(kV[0]);
  if (volts <= kV[0]) { percent = 0; return true; }
  if (volts >= kV[kN - 1]) { percent = 100; return true; }
  for (int i = 1; i < kN; ++i) {
    if (volts <= kV[i]) {
      const float t = (volts - kV[i - 1]) / (kV[i] - kV[i - 1]);
      percent = kPct[i - 1] + t * (kPct[i] - kPct[i - 1]);
      return true;
    }
  }
  percent = 100;
  return true;
}

// INA219 vs INA226 auto-detection (schematic says INA219BIDCNT, the old
// code assumed INA226). The two chips share the 0x40-0x4F address scheme,
// so the address cannot tell them apart. INA226 has manufacturer/die ID
// registers 0xFE=0x5449 / 0xFF=0x2260; INA219 has no ID registers (only
// 0x00-0x05). Detection rule, per device, cached after the first sample:
//  - ID reads succeed and match -> INA226.
//  - ID reads succeed but do NOT match -> INA219 (per schematic).
//  - ID reads fail (NACK/timeout) -> unknown, no data published this
//    sample; detection is retried next sample (a transient NACK must not
//    misclassify an INA226 as an INA219).
// Scaling (both chips use power-on-default config, which this firmware
// never rewrites): INA226 bus 1.25 mV/LSB, shunt 2.5 uV/LSB;
// INA219 (default 0x399F) bus 4 mV/LSB, shunt 10 uV/LSB. Current is
// computed from the shunt voltage / SHUNT_OHMS on both chips, so the
// INA219 calibration register is never needed.
// (enum InaKind lives in BoardConfig.h -- see the note there.)
bool readIna(uint8_t address, InaKind& detected, float& busV, float& currentA,
             float& powerW, float& shuntMv, const char*& typeName) {
  if (!probe(address)) { detected = INA_UNKNOWN; return false; }
  if (detected == INA_UNKNOWN) {
    // 칩 판별 / chip detection. INA226만 ID 레지스터(0xFE/0xFF)가 있고
    // INA219는 그 주소가 없어서 읽기가 실패(NACK)할 수 있습니다.
    // 예전 코드는 ID 읽기가 실패하면 영원히 "모름"으로 남아 전원 값이
    // 아예 안 나왔습니다 (배터리/충전 표시가 안 되던 원인 중 하나).
    // 그래서 설정 레지스터 기본값도 함께 봅니다:
    //   INA219 기본값 0x399F, INA226 기본값 0x4127 (펌웨어는 안 바꿉니다)
    uint16_t manufacturer = 0, die = 0, config = 0;
    const bool idRead = read16(address, 0xfe, manufacturer) &&
                        read16(address, 0xff, die);
    const bool cfgRead = read16(address, 0x00, config);
    if (idRead && manufacturer == 0x5449 && (die & 0xfff0) == 0x2260)
      detected = INA226;
    else if (cfgRead && config == 0x4127)
      detected = INA226;
    else if (cfgRead && config == 0x399f)
      detected = INA219;
    else if (idRead)
      detected = INA219;  // ID 주소는 읽히는데 INA226이 아님
    else
      return false;  // 둘 다 실패: 다음 샘플에서 다시 시도
  }
  uint16_t bus, shunt;
  if (!read16(address, 0x02, bus) || !read16(address, 0x01, shunt)) {
    detected = INA_UNKNOWN;
    return false;
  }
  const float busLsb = detected == INA226 ? 0.00125f : 0.004f;
  const float shuntLsb = detected == INA226 ? 0.0000025f : 0.00001f;
  typeName = detected == INA226 ? "INA226" : "INA219";
  // 버스 전압 디코딩이 칩마다 다릅니다 / bus-voltage decode differs:
  //  INA219: 레지스터 상위 13비트만 전압이라 >>3 후 4 mV씩.
  //  INA226: 레지스터 전체가 전압이라 그대로 1.25 mV씩.
  // 예전 코드는 INA226에도 >>3을 해서 전압이 실제의 1/8로 나왔고,
  // 그래서 배터리 잔량이 늘 0% 근처로 보였습니다. (핵심 버그 수정)
  busV = detected == INA226 ? bus * busLsb : (bus >> 3) * busLsb;
  // INA219 bus range is 26 V, INA226 36 V; a rail here is a few volts.
  // Out-of-range decoding means the classification is wrong: drop the
  // sample and re-detect next time instead of publishing a wrong voltage.
  if (busV < 0 || busV > 30.f) { detected = INA_UNKNOWN; return false; }
  currentA = int16_t(shunt) * shuntLsb / SHUNT_OHMS;
  shuntMv = int16_t(shunt) * shuntLsb * 1000.f;
  powerW = busV * currentA;
  return true;
}

void samplePower(JsonObject power) {
  // 메인(U6, 0x44)과 솔라(U7, 0x45)는 따로 읽습니다. 하나가 실패해도
  // 다른 하나는 보여야 합니다. / Read independently.
  static InaKind mainKind = INA_UNKNOWN, solarKind = INA_UNKNOWN;
  float busV = 0, currentA = 0, powerW = 0, shuntMv = 0;
  float mainV = 0, mainA = 0, solarV = 0, solarA = 0;
  bool haveMain = false, haveSolar = false;
  const char* typeName = nullptr;
  if (readIna(INA226_ADDR, mainKind, busV, currentA, powerW, shuntMv, typeName)) {
    haveMain = true; mainV = busV; mainA = currentA;
    power["ina_main_type"] = typeName;
    // battery_v는 배터리 단자(BAT+)가 아니라 킬스위치+션트를 지난
    // 부하 레일 전압입니다 (스키매틱). 단자 전압은 전류x션트저항만큼
    // 더 높으므로 그만큼 보정한 추정값을 따로 보냅니다.
    power["battery_v"] = busV;
    const float terminalV = busV + currentA * SHUNT_OHMS;
    power["battery_terminal_v_est"] = terminalV;
    float estimate;
    if (estimateBatteryLevel(terminalV, estimate) ||
        estimateBatteryLevelLinear(terminalV, estimate)) {
      power["battery_pct_est"] = estimate;       // 추정값 estimated
      power["battery_pct_any"] = estimate;       // raw 프로토콜용
    }
    power["load_a"] = currentA;
    power["bus_power_w"] = busV * currentA;
    power["shunt_ohms"] = SHUNT_OHMS;
    power["shunt_mv"] = shuntMv;
  } else {
    power["ina_main_type"] = "unknown";
  }
  // Solar INA (U7, 0x45, schematic Sheet 3): previously never read.
  // solar_v is the panel-side bus voltage, solar_a the charge current
  // through the 0.1 ohm shunt R27; solar_w is their product. Positive
  // solar_a means current flowing from the panel into the board.
  if (readIna(INA_SOLAR_ADDR, solarKind, busV, currentA, powerW, shuntMv, typeName)) {
    haveSolar = true; solarV = busV; solarA = currentA;
    power["ina_solar_type"] = typeName;
    power["solar_status"] = "ok";
    power["solar_v"] = busV;
    power["solar_a"] = currentA;
    power["solar_w"] = powerW;
    power["solar_shunt_mv"] = shuntMv;
  } else {
    power["ina_solar_type"] = "unknown";
    power["solar_status"] = "unavailable";
  }
  // 충전 상태 판정 / charge-state inference (추정! TP4056의 CHRG/STDBY
  // 핀은 LED에만 연결되고 ESP32로는 안 들어오므로 직접 못 읽습니다).
  // USB 충전 전류도 재는 회로가 없어서, 솔라 전류와 전압 추세로 판단합니다.
  //   0 모름 unknown        1 솔라 충전 중 solar charging
  //   2 충전 완료 추정 full  3 방전 중 discharging (입력 없음)
  //   4 외부 전원 추정 external power suspected (USB 등, 전압 상승)
  static float trendRefV = 0;
  static uint32_t trendRefMs = 0;
  static bool rising = false;
  if (haveMain) {
    const uint32_t now = millis();
    if (trendRefMs == 0 || now - trendRefMs >= 30000) {
      if (trendRefMs != 0) rising = (mainV - trendRefV) > 0.025f;
      trendRefV = mainV;
      trendRefMs = now;
    }
  }
  int chargeState = 0;
  const bool solarIn = haveSolar && solarA > 0.02f;
  if (haveMain && solarIn && mainV >= 4.18f && solarA < 0.05f) chargeState = 2;
  else if (solarIn) chargeState = 1;
  else if (haveMain && rising) chargeState = 4;
  else if (haveMain) chargeState = 3;
  power["charge_state"] = chargeState;
  (void)solarV;
}

void sampleCds(JsonArray values) {
  if (!probe(ADS1115_ADDR)) return;
  for (uint16_t channel = 0; channel < 4; ++channel) {
    // Single shot, AIN relative to GND, ±4.096 V, 128 SPS.
    uint16_t config = 0xc383 | (channel << 12);
    bool ready = false;
    if (write16(ADS1115_ADDR, 1, config)) {
      uint32_t start = millis();
      do {
        sensorWaitMs(1);  // 변환 대기 중에도 AHRS는 계속 돕니다
        uint16_t status;
        if (!read16(ADS1115_ADDR, 1, status)) break;
        ready = status & 0x8000;
      } while (!ready && millis() - start < 15);
    }
    uint16_t raw = 0;
    const bool read = ready && read16(ADS1115_ADDR, 0, raw);
    const float volts = int16_t(raw) * 0.000125f;
    // 음수 등 물리적으로 불가능한 전압은 무효(null)로 보냅니다.
    // A physically impossible voltage is published as null.
    if (read && validCdsVoltage(volts)) {
      // 원값은 따로 기억해 둡니다 (암전류 캡처용). 화면에 보내는
      // 값은 베이스라인을 뺀 값이고, 0 아래로는 내려가지 않습니다.
      // Remember the raw volts for dark capture; the reported value
      // has the baseline subtracted and never goes below 0.
      lastCdsRawV[channel].store(volts);
      lastCdsValid[channel].store(true);
      const float shown = volts - cdsDarkV[channel].load();
      values.add(shown > 0.f ? shown : 0.f);
    } else {
      lastCdsValid[channel].store(false);
      values.add(nullptr);
    }
  }
  lastCdsMs.store(millis());
}

int bcd(uint8_t value) { return (value >> 4) * 10 + (value & 15); }
void sampleRtc(JsonObject rtc) {
  uint8_t data[7], status;
  if (!ENABLE_RTC) return;
  if (!readReg(DS3231_ADDR, 0, data, 7) || !readReg(DS3231_ADDR, 0x0f, &status, 1)) {
    rtc["status"] = "read_failed";
    return;
  }
  if (status & 0x80) {
    rtc["status"] = "clock_needs_setting";
    rtcClockSynced = false;
    return;
  }
  int h = (data[2] & 0x40) ? bcd(data[2] & 0x1f) % 12 + ((data[2] & 0x20) ? 12 : 0)
                            : bcd(data[2] & 0x3f);
  int s = bcd(data[0] & 0x7f), m = bcd(data[1] & 0x7f);
  int day = bcd(data[4] & 0x3f), month = bcd(data[5] & 0x1f);
  const int year = 2000 + ((data[5] & 0x80) ? 100 : 0) + bcd(data[6]);
  // 2월 31일 같은 불가능한 날짜도 무효로 봅니다 (깨진 읽기 방지).
  // Impossible dates (e.g. Feb 31) are invalid too.
  if (s > 59 || m > 59 || h > 23 || !validRtcDate(year, month, day)) {
    rtc["status"] = "invalid_time";
    return;
  }
  rtc["status"] = "ok";
  // Raw 프로토콜용 숫자 필드 / numeric fields for the raw protocol.
  rtc["year"] = year;
  rtc["month"] = month; rtc["day"] = day;
  rtc["hour"] = h; rtc["minute"] = m; rtc["second"] = s;
  // DS3231 내장 온도 센서 (레지스터 0x11/0x12, 0.25 C 단위).
  uint8_t tempRaw[2];
  if (readReg(DS3231_ADDR, 0x11, tempRaw, 2))
    rtc["temp_c"] = int8_t(tempRaw[0]) + (tempRaw[1] >> 6) * 0.25f;
  char localTime[24];
  snprintf(localTime, sizeof(localTime), "%04d-%02d-%02dT%02d:%02d:%02d",
           year, month, day, h, m, s);
  rtc["local_time"] = localTime;
  rtc["clock_synced"] = rtcClockSynced;
}

// imu JSON 객체에 모델 정보를 채웁니다: model / who_am_i /
// has_magnetometer. 칩을 아직 모르면(응답 없음·잘못된 ID) 아무
// 칸도 만들지 않습니다 — 모르는 것을 지어내지 않습니다.
// 텔레메트리 내부 문서(sampleImu/sampleMagOnly)와 보정 상태
// JSON(GET /api/v1/calib/status)이 같은 규칙을 씁니다. Raw T줄
// 152칸은 그대로라, 모델 정보는 JSON 경로로만 대시보드에 닿습니다.
// Fill the imu JSON object with model / who_am_i /
// has_magnetometer. While the chip is unidentified (no ACK /
// wrong ID) no field is created: nothing is invented. The
// telemetry document (sampleImu/sampleMagOnly) and the calib
// status JSON share this rule; the raw T line keeps its 152
// fields, so model info reaches the dashboard via JSON only.
void fillImuIdentity(JsonObject imu) {
  const uint8_t who = imuWhoAmI.load();
  const ImuModel model = imuModelFromWhoAmI(who);
  if (model == ImuModel::Unknown) return;
  imu["model"] = imuModelName(model);
  imu["who_am_i"] = unsigned(who);  // 113(0x71) 또는 112(0x70) 숫자
  imu["has_magnetometer"] = imuModelHasMagnetometer(model);
}

// (Re-)initialise the IMU (MPU9250 or MPU6500). Returns true when
// accel/gyro reads are usable.
// Called once at boot from setupSensors() and retried from takeSample() while
// the chip is not ready: a single WHO_AM_I NACK at boot (slow module power-up,
// loose socket contact, bus contention during the scan) used to disable the
// IMU permanently, because setupSensors() only re-ran while sensorBusReady
// was false. Delays: the chip needs settle time after the ID read / wake and
// after INT_PIN_CFG bypass enable before the AK8963 answers.
bool initMpu() {
  lastMpuAttemptMs = millis();
  mpuReady = false;
  uint8_t who;
  if (!readReg(MPU9250_ADDR, 0x75, &who, 1)) { imuStatus = "no_ack"; return false; }
  const ImuModel model = imuModelFromWhoAmI(who);
  if (model == ImuModel::Unknown) {
    // 지원하지 않는 칩입니다. 읽은 값을 로그에 남겨 실물에서 바로
    // 확인할 수 있게 하고, 모델 정보는 지웁니다.
    // Unsupported chip: log the value actually read so it can be
    // checked on hardware, and clear any previous model identity.
    imuWhoAmI = 0;
    imuStatus = "wrong_id";
    Serial.printf("IMU WHO_AM_I=0x%02X unsupported (expected 0x71 MPU9250 or 0x70 MPU6500)\n",
                  unsigned(who));
    return false;
  }
  imuWhoAmI = who;  // MPU9250(0x71) 또는 MPU6500(0x70) / either model
  // 저장된 보정은 부팅 때 한 번만 읽습니다. 재초기화 때마다 다시
  // 읽으면 온라인으로 바로잡은 바이어스가 옛 저장값으로 돌아갑니다.
  // 도중에 다른 모델로 바뀌었으면 보정을 버리고 다시 보정합니다.
  // Load stored calibration once per boot: reloading on every
  // re-init would undo the online re-bias. A model change mid-boot
  // discards the calibration and forces a fresh boot calibration.
  if (!ahrsCalibLoaded) {
    loadAhrsCalib(who);
    ahrsCalibLoaded = true;
    ahrsCalibWhoAmI = who;
  } else if (who != ahrsCalibWhoAmI) {
    Serial.printf("IMU model changed 0x%02X -> 0x%02X; discarding "
                  "calibration and re-calibrating\n",
                  unsigned(ahrsCalibWhoAmI), unsigned(who));
    if (ahrsStateMutex) xSemaphoreTake(ahrsStateMutex, portMAX_DELAY);
    resetAhrsCalibDefaults();
    if (ahrsStateMutex) xSemaphoreGive(ahrsStateMutex);
    ahrsCalibWhoAmI = who;
    ahrsCalibrated = false;
  }
  sensorWaitMs(10);
  // PWR_MGMT_1=1 (PLL clock, awake), SMPLRT_DIV=9 (100 Hz ODR with the
  // 1 kHz DLPF base rate), DLPF_CFG=3 (~41 Hz gyro / ~44 Hz accel, so
  // 100 Hz polling no longer sees unfiltered vibration noise),
  // GYRO +-250 dps, ACCEL +-2 g, I2C master off, bypass on (AK8963).
  // 가속도·자이로 설정은 MPU6500도 같습니다 (레지스터·스케일 동일).
  // The accel/gyro setup is identical on MPU6500 (same registers).
  mpuReady = write8(MPU9250_ADDR, 0x6b, 1) &&
             write8(MPU9250_ADDR, 0x19, 9) && write8(MPU9250_ADDR, 0x1a, 3) &&
             write8(MPU9250_ADDR, 0x1b, 0) && write8(MPU9250_ADDR, 0x1c, 0) &&
             write8(MPU9250_ADDR, 0x6a, 0) && write8(MPU9250_ADDR, 0x37, 2);
  if (!mpuReady) { imuStatus = "init_failed"; return false; }
  sensorWaitMs(10);
  // AK8963 초기화는 지자기가 있는 MPU9250에서만 합니다. MPU6500
  // 에서는 시도 자체를 하지 않습니다 (불필요한 I2C 실패 방지).
  // AK8963 setup only on MPU9250, which has the magnetometer.
  // On MPU6500 it is not even attempted (no pointless I2C failure).
  uint8_t magWho;
  if (imuHasMagnetometer() && readReg(0x0c, 0, &magWho, 1) && magWho == 0x48) {
    // AK8963 factory sensitivity adjustment (ASA, fuse ROM 0x10-0x12):
    // the old code ignored it, baking a per-axis scale error of
    // typically +-10% into yaw. ASA is only readable in power-down
    // mode, and the datasheet requires power-down before any mode
    // change, so: power-down -> read ASA -> 100 Hz continuous 16-bit.
    write8(0x0c, 0x0a, 0x00);
    sensorWaitMs(2);
    uint8_t asa[3];
    if (readReg(0x0c, 0x10, asa, 3))
      for (int i = 0; i < 3; ++i) magAsaFactor[i] = (asa[i] - 128) / 256.f + 1.f;
    write8(0x0c, 0x0a, 0x16); // AK8963 continuous 100 Hz, 16 bit
  }
  imuStatus = "ok";
  mpuFailSinceMs = 0;
  Serial.printf("IMU initialized: %s (WHO_AM_I=0x%02X, magnetometer=%s, %s)\n",
                imuModelName(model), unsigned(who),
                imuModelHasMagnetometer(model) ? "yes" : "no",
                imuFusionFilterName(model));
  // 전원을 켜면 보정부터 합니다 (정지 시 약 3초, 움직이면 최대
  // 12초까지 기다렸다가 저장값으로 시작). 자세 융합은 그 뒤부터.
  // Calibration first at power-on (~3 s still, up to 12 s waiting
  // for stillness, then the stored bias). Fusion starts after it.
  if (!ahrsCalibrated) calibrateGyroBias();
  ahrsStartMs = millis();
  ahrsLastUs = micros();
  ahrsReady = ahrsCalibrated;
  return true;
}

void sampleImu(JsonObject imu) {
  fillImuIdentity(imu);  // model/who_am_i/has_magnetometer (알 때만)
  // AHRS가 읽은 IMU 값을 그대로 재사용합니다. MPU를 다시 읽지
  // 않으므로 자세(쿼터니언)와 원값이 같은 순간의 값입니다.
  // Reuse the IMU values the AHRS step already read: no second MPU
  // read, so the quaternion and the raw values are one instant.
  pumpSensorWork();  // 스냅샷을 최신으로 / make the snapshot fresh
  AhrsSnapshot snap;
  if (ahrsStateMutex) xSemaphoreTake(ahrsStateMutex, portMAX_DELAY);
  snap = ahrsSnap;
  if (ahrsStateMutex) xSemaphoreGive(ahrsStateMutex);
  const bool fresh = snap.seq && millis() - snap.stepMs <= 100;
  if (!mpuReady || !fresh) {
    // AHRS가 아직 돌지 않을 때(보정 전 등)만 직접 읽습니다.
    // 그래도 센서 태스크 안이라 다른 I2C와 겹치지 않습니다.
    // Direct read only while the AHRS is not running yet (e.g.
    // before calibration). Still inside the sensor task, so it
    // cannot interleave with any other I2C transaction.
    if (!mpuReady) return;
    int16_t aRaw[3], gRaw[3], tempRaw;
    if (!readImuRaw(aRaw, gRaw, tempRaw)) return;
    if (validImuTempC(tempRaw / 333.87f + 21.0f))
      imu["temp_c"] = tempRaw / 333.87f + 21.0f;
    auto accel = imu["accel_g"].to<JsonArray>();
    auto gyro = imu["gyro_dps"].to<JsonArray>();
    auto gyroCorr = imu["gyro_dps_corr"].to<JsonArray>();
    float biasDps[3];
    if (ahrsStateMutex) xSemaphoreTake(ahrsStateMutex, portMAX_DELAY);
    for (int i = 0; i < 3; ++i) biasDps[i] = gyroBiasRadS[i] * RAD_TO_DPS;
    if (ahrsStateMutex) xSemaphoreGive(ahrsStateMutex);
    for (int i = 0; i < 3; ++i) {
      accel.add(aRaw[i] / 16384.f);
      const float dps = gRaw[i] / 131.f;
      gyro.add(dps);
      gyroCorr.add(dps - biasDps[i]);
    }
    int16_t mRaw[3];
    if (readMagRaw(mRaw)) {
      auto counts = imu["mag_counts"].to<JsonArray>();
      for (int i = 0; i < 3; ++i) counts.add(mRaw[i]);
    }
    return;
  }
  // IMU 내장 온도 / die temperature (범위 밖이면 칸을 비웁니다).
  if (snap.tempValid) imu["temp_c"] = snap.tempRaw / 333.87f + 21.0f;
  auto accel = imu["accel_g"].to<JsonArray>();
  auto gyro = imu["gyro_dps"].to<JsonArray>();
  auto gyroCorr = imu["gyro_dps_corr"].to<JsonArray>();
  for (int i = 0; i < 3; ++i) {
    accel.add(snap.accelRaw[i] / 16384.f);
    const float dps = snap.gyroRaw[i] / 131.f;
    gyro.add(dps);
    gyroCorr.add(dps - snap.gyroBiasDps[i]);  // bias-corrected gyro (dashboard dead reckoning uses this)
  }
  if (snap.magValid) {
    auto counts = imu["mag_counts"].to<JsonArray>();
    for (int i = 0; i < 3; ++i) counts.add(snap.magRaw[i]);
  }
  // Filtered attitude (x-io Fusion-style 9-axis, 100 Hz internal):
  // the dashboard prefers this quaternion and falls back to its own
  // accel/mag computation when it is absent (old firmware / AHRS not
  // ready). quat_xyzw is [x, y, z, w], sensor/body frame, normalised
  // every step. accel_g / gyro_dps / mag_counts above are kept RAW
  // (schema-compatible); accel_g_corr / mag_ut_corr are the calibrated
  // sensor-frame vectors (new fields only).
  if (snap.ready) {
    auto quat = imu["quat_xyzw"].to<JsonArray>();
    quat.add(snap.quat[1]); quat.add(snap.quat[2]);
    quat.add(snap.quat[3]); quat.add(snap.quat[0]);
    auto ahrs = imu["ahrs"].to<JsonObject>();
    // 9250은 9축, 6500은 6축. / 9-axis on 9250, 6-axis on 6500.
    ahrs["filter"] = imuFusionFilterName(imuModel());
    ahrs["rate_hz"] = 100;
    ahrs["fusion_rate_hz"] = snap.rateHz;
    ahrs["gain"] = FUSION_GAIN;
    ahrs["gain_initial"] = FUSION_GAIN_INITIAL;
    ahrs["accel_reject_deg"] = FUSION_ACCEL_REJECT_DEG;
    ahrs["mag_reject_deg"] = FUSION_MAG_REJECT_DEG;
    ahrs["accel_rejected"] = snap.accelRejected;
    // 지자기가 없으면(6500) 자력 기각 칸은 만들지 않습니다
    // (raw T줄 36번 빈 칸). / No mag_rejected field without a
    // magnetometer (raw T field 36 stays empty on MPU6500).
    if (imuHasMagnetometer()) ahrs["mag_rejected"] = snap.magRejected;
    auto gb = ahrs["gyro_bias_dps"].to<JsonArray>();
    auto ab = ahrs["accel_bias_g"].to<JsonArray>();
    auto asc = ahrs["accel_scale"].to<JsonArray>();
    auto mo = ahrs["mag_offset_counts"].to<JsonArray>();
    auto msc = ahrs["mag_scale"].to<JsonArray>();
    for (int i = 0; i < 3; ++i) {
      gb.add(snap.gyroBiasDps[i]);
      ab.add(snap.accelBiasG[i]);
      asc.add(snap.accelScale[i]);
      mo.add(snap.magOffsetCounts[i]);
      msc.add(snap.magScale[i]);
    }
    // 자기장 세기도 지자기 있을 때만 (raw T줄 33번, 6500은 빈 칸).
    // Field strength only with a magnetometer (T field 33).
    if (imuHasMagnetometer()) ahrs["mag_field_ut"] = snap.magFieldUt;
    ahrs["calib_flags"] = snap.calibFlags;
    ahrs["gyro_calibrated"] = bool(snap.calibFlags & CALIB_GYRO);
    ahrs["accel_calibrated"] = bool(snap.calibFlags & CALIB_ACCEL);
    ahrs["mag_calibrated"] = snap.magCalibrated;
    ahrs["still"] = snap.still;
    ahrs["ready"] = true;
    auto ac = imu["accel_g_corr"].to<JsonArray>();
    for (int i = 0; i < 3; ++i)
      ac.add((snap.accelRaw[i] / 16384.f - snap.accelBiasG[i]) * snap.accelScale[i]);
    if (snap.magValid) {
      auto mu = imu["mag_ut_corr"].to<JsonArray>();
      for (int i = 0; i < 3; ++i)
        mu.add((snap.magRaw[i] - snap.magOffsetCounts[i]) * snap.magScale[i] *
               AK8963_UT_PER_COUNT * magAsaFactor[i]);
    }
  }
}

// 안전모드 전용 지자기만 읽기 / Safe mode: magnetometer only.
// AHRS 융합은 멈춘 상태 그대로 두고, MPU9250 안의 AK8963 지자기
// (MPU6500은 지자기가 없어 모델 정보만 채우고 칸은 비웁니다)
// 3축만 읽어 평소 sampleImu와 같은 칸(mag_counts 원값 +
// mag_ut_corr 보정 µT)에 채웁니다. 자이로/가속도/쿼터니언/IMU
// 온도와 AHRS 칸은 만들지 않으므로 raw T줄에서 빈 칸이 됩니다.
// 보정식은 sampleImu/ahrsStep과 같은 식(하드아이언 오프셋·
// 소프트아이언 스케일·ASA)을 그대로 씁니다. 다만 최소/최대 추적과
// 자기장 세기 학습은 하지 않습니다 (융합이 멈춰 있으니 보정
// 상태도 건드리지 않음). 읽기 실패(DRDY 없음/오버플로)면 칸을
// 비워 두고 다음 2초 샘플에서 다시 읽습니다.
// 센서 태스크 안에서만 실행되고, 안전모드에서는 AHRS 스텝도
// 멈추므로 I2C를 쓰는 곳은 여기뿐입니다 (버스 잠금 불필요).
// Reads only the AK8963 3 axes into the same fields sampleImu
// uses (mag_counts + mag_ut_corr, same correction formula).
// Gyro/accel/quaternion/IMU-temp/AHRS fields are not created, so
// they stay empty on the raw T line. Min/max tracking and field
// learning are skipped: fusion is paused, calibration is frozen.
// A failed read leaves the fields empty until the next sample.
// Sensor task only; the AHRS step is paused in safe mode, so this
// is the only bus user and needs no lock.
void sampleMagOnly(JsonObject imu) {
  // 안전모드에서도 모델 정보는 채웁니다. MPU6500이면 지자기 칸이
  // 비어 있는 것이 정상이며, model/has_magnetometer=false가 그
  // 이유를 대시보드에 알려 줍니다 (오류가 아닙니다).
  // Model identity is filled even in safe mode: on MPU6500 the
  // empty magnetometer fields are normal, and
  // model/has_magnetometer=false tells the dashboard why.
  fillImuIdentity(imu);
  if (!mpuReady) return;  // 안전모드에서는 재초기화도 하지 않음
  if (!imuHasMagnetometer()) return;  // 6500: 읽을 지자기가 없음
  // 보정값 복사본 (보정 명령과 겹치지 않게 짧게만 잡습니다).
  float offset[3], scale[3];
  if (ahrsStateMutex) xSemaphoreTake(ahrsStateMutex, portMAX_DELAY);
  for (int i = 0; i < 3; ++i) {
    offset[i] = magOffsetCounts[i];
    scale[i] = magScale[i];
  }
  if (ahrsStateMutex) xSemaphoreGive(ahrsStateMutex);
  int16_t mRaw[3];
  if (readMagRaw(mRaw)) {  // AHRS와 공용인 기존 지자기 읽기 재사용
    auto counts = imu["mag_counts"].to<JsonArray>();
    auto corrected = imu["mag_ut_corr"].to<JsonArray>();
    for (int i = 0; i < 3; ++i) {
      counts.add(mRaw[i]);
      corrected.add((mRaw[i] - offset[i]) * scale[i] *
                    AK8963_UT_PER_COUNT * magAsaFactor[i]);
    }
  }
}

void setLedCtl(bool on) {
  if (!ENABLE_LED_CTL) return;
  digitalWrite(LED_CTL_PIN, (on == LED_CTL_ACTIVE_HIGH) ? HIGH : LOW);
  ledCtlOn.store(on);
}

// ---- VLOP: ML105 Visible Light Optical Payload (TCS34725 + D7/D8) ----
// The TCS34725 is the optical receiver, the LP5569-driven D7/D8 RGB LEDs
// are the optical transmitter. Three LED modes share the one driver:
//   AUTO   - existing behaviour: blank during the TCS integration, then
//            follow the measured colour (led-test / white preview too).
//   MANUAL - user RGB held by the sampler. By default the LEDs are still
//            blanked for each TCS sample and restored right after, so
//            the receiver does not measure its own transmitter; the
//            visible cost is a blanking dip once per sample (as long as
//            the integration time). blank_for_sample=false keeps the
//            LED on through the sample (illumination experiments) and
//            flags the sample led_on_during_sample.
//   TX     - a firmware-timed symbol sequence (OOK or RGB steps);
//            TCS sampling pauses (tcs34725=tx_paused) so blanking
//            cannot corrupt symbols. On completion/stop the previous
//            mode (AUTO or MANUAL colour) is restored.
// 색상/LED 구간, 광학 TX, HTTP 색상 명령은 전부 센서 태스크 안에서
// 순서대로 실행됩니다. HTTP 핸들러는 SensorJob으로 맡기므로
// opticalMutex 같은 잠금이 필요 없습니다. 색상 측정 중(적분 대기)
// 에는 광학 작업을 미루어 측정값을 깨지 않습니다.
// The colour/LED section, the optical TX and HTTP colour commands
// all run in sequence inside the sensor task (HTTP via SensorJob),
// so no optical mutex is needed. Optical jobs are deferred while a
// colour integration is in progress, so they cannot corrupt it.
constexpr uint8_t RGB_MODE_AUTO = 0, RGB_MODE_MANUAL = 1, RGB_MODE_TX = 2;
std::atomic<uint8_t> rgbMode{RGB_MODE_AUTO};
std::atomic<uint32_t> manualRgbPacked{0};   // (r<<16)|(g<<8)|b
std::atomic<bool> manualBlankForSample{true};
std::atomic<uint32_t> currentPwmPacked{0};  // last verified/written D7/D8 PWM
std::atomic<bool> whiteMeasuring{false};    // mirror of whiteStatus for HTTP guards

// 색상 측정 구간이 진행 중인가 (센서 태스크 전용 표시).
// 광학 SensorJob은 이 구간이 끝날 때까지 미뤄집니다.
// True while the colour section runs (sensor task only). Optical
// SensorJobs wait until it finishes.
bool opticalSectionActive = false;

const char* rgbModeName(uint8_t mode) {
  return mode == RGB_MODE_MANUAL ? "manual" : mode == RGB_MODE_TX ? "tx" : "auto";
}
uint32_t packRgb(uint8_t r, uint8_t g, uint8_t b) {
  return (uint32_t(r) << 16) | (uint32_t(g) << 8) | b;
}

bool setColor(uint8_t r, uint8_t g, uint8_t b) {
  // PCB sheet 4: LED0/1/2 = D7 R/G/B, LED3/4/5 = D8 R/G/B
// (schematic: D7/D8 are the RGB LEDs; D6 is a diode on Sheet 1).
  const uint8_t pwm[] = {r,g,b,r,g,b};
  constexpr uint8_t firstPwm = 0x16;
  if (!writeReg(LP5569_ADDR, firstPwm, pwm, sizeof(pwm))) return false;
  // The auto-increment guarantee in the driver datasheet covers writes.
  for (uint8_t i = 0; i < sizeof(pwm); ++i) {
    uint8_t actual;
    if (!readReg(LP5569_ADDR, firstPwm + i, &actual, 1) || actual != pwm[i]) return false;
  }
  currentPwmPacked.store(packRgb(r, g, b));
  return true;
}

bool startRgbDriver() {
  constexpr uint8_t current[] = {10,10,10,10,10,10}; // 1.0 mA per output
  if (!probe(LP5569_ADDR) ||
      !write8(LP5569_ADDR, 0x00, 0x00) || // Disable for clock/pump configuration.
      !write8(LP5569_ADDR, 0x2f, 0x59) || // Auto-increment, automatic charge pump, internal clock.
      !write8(LP5569_ADDR, 0x00, 0x40)) return false;
  sensorWaitMs(2);
  return write8(LP5569_ADDR, 0x01, 0) && write8(LP5569_ADDR, 0x02, 0) &&
         setColor(0,0,0) && writeReg(LP5569_ADDR, 0x22, current, sizeof(current));
}
// TCS3472 command bytes: 0x80 selects one register, 0xA0 auto-increments.
constexpr uint8_t TCS_COMMAND = 0x80;
constexpr uint8_t TCS_AUTO_INCREMENT = 0xa0;
constexpr uint8_t TCS_ENABLE = 0x00, TCS_ATIME = 0x01, TCS_CONTROL = 0x0f;
constexpr uint8_t TCS_ID = 0x12, TCS_STATUS = 0x13, TCS_CDATAL = 0x14;
constexpr uint8_t TCS_PON = 0x01, TCS_AEN = 0x02, TCS_AVALID = 0x01;
constexpr uint8_t TCS34725_ID = 0x44, TCS34727_ID = 0x4d;
// VLOP receiver configuration (POST /api/v1/color/config). Defaults keep
// the historical behaviour: gain 4x, 10 cycles = 24 ms integration.
// Datasheet (TCS3472): integration = cycles x 2.4 ms (ATIME = 256 -
// cycles, cycles 1..256 -> 2.4..614.4 ms); CONTROL AGAIN codes
// 0/1/2/3 = 1x/4x/16x/60x; max ADC count = min(65535, 1024 x cycles).
// Below ~150 ms integration, ripple saturation can start near 75% of
// the max count, so auto-exposure should target signal_level_pct < 75.
constexpr uint8_t TCS_DEFAULT_GAIN_CODE = 1;   // 4x
constexpr uint16_t TCS_DEFAULT_CYCLES = 10;    // 24 ms
constexpr uint16_t TCS_GAIN_VALUES[4] = {1, 4, 16, 60};
std::atomic<uint8_t> tcsGainCode{TCS_DEFAULT_GAIN_CODE};  // desired config
std::atomic<uint16_t> tcsCycles{TCS_DEFAULT_CYCLES};
std::atomic<bool> tcsConfigApplied{false};    // desired config read back OK
std::atomic<bool> tcsConfigPersisted{false};  // desired == NVS-stored config
std::atomic<uint32_t> tcsConfigAppliedMs{0};  // uptime of last verified apply
uint8_t tcsStoredGainCode = TCS_DEFAULT_GAIN_CODE;  // NVS copy (persisted)
uint16_t tcsStoredCycles = TCS_DEFAULT_CYCLES;
// Receiver health counters (reset on reboot, or POST /color/reset with
// reset_counters). valid = RGBC read OK (saturated reads included and
// also counted in saturated); invalid = attempt ended without RGBC;
// i2c_errors = failed I2C transactions to the TCS3472 itself.
std::atomic<uint32_t> colorSamplesValid{0}, colorSamplesInvalid{0};
std::atomic<uint32_t> colorSamplesSaturated{0}, colorI2cErrors{0};
std::atomic<uint32_t> colorLastSampleMs{0};   // uptime of last valid RGBC
std::atomic<uint32_t> colorLastAttemptMs{0};  // uptime of last attempt
std::atomic<bool> colorHasLast{false};
std::atomic<uint16_t> colorLastClear{0}, colorLastRed{0};
std::atomic<uint16_t> colorLastGreen{0}, colorLastBlue{0};

uint16_t tcsGainValue(uint8_t code) { return TCS_GAIN_VALUES[code & 3]; }
uint16_t tcsSaturationLimit(uint16_t cycles) {
  const uint32_t limit = 1024UL * cycles;
  return uint16_t(limit > 65535 ? 65535 : limit);
}
float tcsIntegrationMs(uint16_t cycles) { return cycles * 2.4f; }
// Fixed wait after AEN: RGBC init (~2.4 ms) + integration + margin.
// Scales with cycles, so a 614.4 ms integration stretches the whole
// telemetry sample past the 500 ms cadence (attitude is unaffected).
uint32_t tcsSettleMs(uint16_t cycles) {
  return uint32_t(cycles * 2.4f + 0.5f) + 12;
}

std::atomic<uint8_t> colorChipId{0};  // HTTP 상태 API도 읽음

const char* colorSensorModel(uint8_t id) {
  if (id == TCS34725_ID) return "TCS34725";
  if (id == TCS34727_ID) return "TCS34727";
  return nullptr;
}

bool tcsWrite(uint8_t reg, uint8_t value) {
  return write8(TCS3472_ADDR, TCS_COMMAND | reg, value);
}

// Write the desired gain/integration and read both registers back.
// Sensor task only, never mid-integration. Leaves
// ENABLE=0; the sampler powers PON/AEN per sample as before. On
// success actualGainCode/actualCycles hold the register values, which
// is what the config endpoint reports to the dashboard.
bool applyTcsConfigLocked(uint8_t& actualGainCode, uint16_t& actualCycles) {
  const uint8_t gainCode = tcsGainCode.load();
  const uint16_t cycles = tcsCycles.load();
  uint8_t atime = 0, control = 0;
  const bool ok = tcsWrite(TCS_ENABLE, 0) &&
                  tcsWrite(TCS_ATIME, uint8_t(256 - cycles)) &&
                  tcsWrite(TCS_CONTROL, gainCode) &&
                  readReg(TCS3472_ADDR, TCS_COMMAND | TCS_ATIME, &atime, 1) &&
                  readReg(TCS3472_ADDR, TCS_COMMAND | TCS_CONTROL, &control, 1) &&
                  tcsWrite(TCS_ENABLE, 0);
  if (!ok) {
    ++colorI2cErrors;
    tcsConfigApplied.store(false);
    return false;
  }
  actualCycles = uint16_t(256 - atime);
  actualGainCode = control & 3;
  const bool match = actualCycles == cycles && actualGainCode == gainCode;
  tcsConfigApplied.store(match);
  if (match) tcsConfigAppliedMs.store(millis());
  return match;
}

void refreshTcsPersistedFlag() {
  tcsConfigPersisted.store(tcsGainCode.load() == tcsStoredGainCode &&
                           tcsCycles.load() == tcsStoredCycles);
}

// Persisted VLOP config lives beside the white reference. Only an
// explicit persist:true writes NVS, so dashboard auto-exposure hunting
// does not wear flash; a non-persisted config reverts on reboot.
void loadVlopConfig() {
  Preferences nvs;
  if (nvs.begin("mira-color", true)) {
    const uint8_t gainCode = nvs.getUChar("vlop-gain", TCS_DEFAULT_GAIN_CODE);
    const uint16_t cycles = nvs.getUShort("vlop-cyc", TCS_DEFAULT_CYCLES);
    if (gainCode <= 3 && cycles >= 1 && cycles <= 256) {
      tcsStoredGainCode = gainCode;
      tcsStoredCycles = cycles;
      tcsGainCode.store(gainCode);
      tcsCycles.store(cycles);
    }
  }
  refreshTcsPersistedFlag();
}

bool saveVlopConfig() {
  Preferences nvs;
  if (!nvs.begin("mira-color") ||
      nvs.putUChar("vlop-gain", tcsGainCode.load()) != 1 ||
      nvs.putUShort("vlop-cyc", tcsCycles.load()) != 2) return false;
  tcsStoredGainCode = tcsGainCode.load();
  tcsStoredCycles = tcsCycles.load();
  refreshTcsPersistedFlag();
  return true;
}

const char* startColorSensor(JsonObject data) {
  uint8_t id;
  if (!readReg(TCS3472_ADDR, TCS_COMMAND | TCS_ID, &id, 1)) {
    ++colorI2cErrors;
    return "read_failed";
  }
  data["chip_id"] = id;
  const char* model = colorSensorModel(id);
  if (!model) return "wrong_device";
  data["model"] = model;
  if (!tcsWrite(TCS_ENABLE, TCS_PON)) {
    ++colorI2cErrors;
    return "init_failed";
  }
  sensorWaitMs(3); // Datasheet requires at least 2.4 ms between PON and RGBC enable.
  uint8_t actualGainCode;
  uint16_t actualCycles;
  if (!applyTcsConfigLocked(actualGainCode, actualCycles)) return "init_failed";
  colorChipId = id;
  colorReady = true;
  return "warming_up";
}

bool hasStoredWhite() {
  return colorReady && storedWhite.chipId == colorChipId.load();
}

void loadWhiteReference() {
  Preferences nvs;
  WhiteReference saved{};
  if (nvs.begin("mira-color", true) &&
      nvs.getBytesLength("white-v1") == sizeof(saved) &&
      nvs.getBytes("white-v1", &saved, sizeof(saved)) == sizeof(saved) &&
      // Capture conditions are unknown at load; only a clipped 65535
      // channel invalidates the stored ratios.
      validWhiteReference(saved, 65535)) storedWhite = saved;
}

void processWhiteSample(const uint16_t (&rgb)[3], uint16_t clear) {
  if (strcmp(whiteStatus, "measuring") != 0) return;
  if (measurementChipId && measurementChipId != colorChipId.load()) {
    whiteStatus = "sensor_error";
    return;
  }
  measurementChipId = colorChipId.load();
  whiteStatus = whiteSamples.add(rgb, clear);
  if (strcmp(whiteStatus, "ready") != 0) return;

  const WhiteReference next = whiteSamples.average(colorChipId.load());
  Preferences nvs;
  if (!validWhiteReference(next, tcsSaturationLimit(tcsCycles.load())) ||
      !nvs.begin("mira-color") ||
      nvs.putBytes("white-v1", &next, sizeof(next)) != sizeof(next)) {
    whiteStatus = "storage_error";
    return;
  }
  storedWhite = next;
  whiteStatus = "saved";
}

const char* sampleColor(JsonObject data, MappedColor& mapped) {
  colorLastAttemptMs.store(millis());
  if (!probe(TCS3472_ADDR)) {
    ++colorI2cErrors;
    ++colorSamplesInvalid;
    colorReady = false;
    tcsConfigApplied.store(false);
    return "no_ack";
  }
  if (!colorReady) {
    const char* status = startColorSensor(data);
    // warming_up is a successful (re)init; the first RGBC lands next
    // sample. Anything else is an invalid attempt.
    if (strcmp(status, "warming_up") != 0) ++colorSamplesInvalid;
    return status;
  }
  data["chip_id"] = colorChipId.load();
  data["model"] = colorSensorModel(colorChipId.load());

  // Integrate only while the PCB LEDs are blanked (AUTO and MANUAL
  // with blank_for_sample; the caller decides). Keep the ADC off
  // between samples. Waiting beyond the RGBC init + integration
  // interval avoids reading a prior frame; the wait scales with the
  // configured cycles.
  if (!tcsWrite(TCS_ENABLE, 0)) {
    ++colorI2cErrors;
    ++colorSamplesInvalid;
    colorReady = false;
    return "read_failed";
  }
  sensorWaitMs(3);
  if (!tcsWrite(TCS_ENABLE, TCS_PON)) {
    ++colorI2cErrors;
    ++colorSamplesInvalid;
    colorReady = false;
    return "read_failed";
  }
  sensorWaitMs(4); // Datasheet PON-to-AEN warm-up is at least 2.4 ms.
  if (!tcsWrite(TCS_ENABLE, TCS_PON | TCS_AEN)) {
    ++colorI2cErrors;
    ++colorSamplesInvalid;
    colorReady = false;
    return "read_failed";
  }
  // 적분 대기 중에도 AHRS/BLE 수신은 계속 돕니다 (같은 태스크라
  // I2C가 겹치지 않고, LED 블랭킹도 그대로 유지됩니다).
  // AHRS and BLE draining keep running during integration: same
  // task, so no I2C overlap and the LED blanking is untouched.
  sensorWaitMs(tcsSettleMs(tcsCycles.load()));
  uint8_t status = 0, channels[8];
  const bool statusRead = readReg(TCS3472_ADDR, TCS_COMMAND | TCS_STATUS, &status, 1);
  const bool integrated = statusRead && (status & TCS_AVALID);
  const bool channelsRead = integrated &&
      readReg(TCS3472_ADDR, TCS_AUTO_INCREMENT | TCS_CDATAL, channels, sizeof(channels));
  const bool stopped = tcsWrite(TCS_ENABLE, 0);
  if (!stopped || !statusRead || (integrated && !channelsRead)) {
    if (!stopped) ++colorI2cErrors;
    if (!statusRead) ++colorI2cErrors;
    if (integrated && !channelsRead) ++colorI2cErrors;
    ++colorSamplesInvalid;
    colorReady = false;
    return "read_failed";
  }
  if (!integrated) {
    ++colorSamplesInvalid;
    colorReady = false;
    return "conversion_timeout";
  }
  auto channel = [&channels](uint8_t offset) {
    return uint16_t(channels[offset] | (uint16_t(channels[offset + 1]) << 8));
  };
  const uint16_t clear = channel(0), red = channel(2), green = channel(4), blue = channel(6);
  const uint16_t limit = tcsSaturationLimit(tcsCycles.load());
  const bool saturated = clear >= limit || red >= limit ||
                         green >= limit || blue >= limit;
  ++colorSamplesValid;
  if (saturated) ++colorSamplesSaturated;
  colorLastSampleMs.store(millis());
  colorLastClear.store(clear);
  colorLastRed.store(red);
  colorLastGreen.store(green);
  colorLastBlue.store(blue);
  colorHasLast.store(true);
  data["clear"] = clear;
  data["red"] = red;
  data["green"] = green;
  data["blue"] = blue;
  data["gain"] = tcsGainValue(tcsGainCode.load());
  data["integration_ms"] = tcsIntegrationMs(tcsCycles.load());
  data["saturated"] = saturated;
  if (saturated) return "saturated";

  const uint16_t rgb[] = {red,green,blue};
  if (strcmp(whiteStatus, "measuring") == 0 && ENABLE_RGB_OUTPUTS && !rgbReady)
    whiteStatus = "led_blank_failed";
  processWhiteSample(rgb, clear);
  const bool stored = hasStoredWhite();
  const float whiteR = stored ? storedWhite.rgb[0] : WHITE_R;
  const float whiteG = stored ? storedWhite.rgb[1] : WHITE_G;
  const float whiteB = stored ? storedWhite.rgb[2] : WHITE_B;
  mapped = mapColor(red,green,blue,clear,whiteR,whiteG,whiteB);
  data["name"] = mapped.name;
  data["white_calibrated"] = whiteR > 0 && whiteG > 0 && whiteB > 0;
  auto preview = data["preview_rgb"].to<JsonArray>();
  preview.add(mapped.r); preview.add(mapped.g); preview.add(mapped.b);
  return "ok";
}

// VLOP metadata appended to every telemetry colour object, including
// samples with no fresh RGBC (tx_paused, led_test, no_ack, ...), so
// the dashboard always sees the receiver config and health. Fresh
// RGBC fields (clear/red/green/blue/name/preview_rgb) keep their
// existing meaning and are absent when there is no new reading;
// last_rgbc + last_sample_uptime_ms describe the most recent one.
void appendColorMeta(JsonObject data) {
  const uint8_t gainCode = tcsGainCode.load();
  const uint16_t cycles = tcsCycles.load();
  const uint16_t limit = tcsSaturationLimit(cycles);
  const uint8_t chipId = colorChipId.load();
  if (chipId && data["chip_id"].isNull()) {
    data["chip_id"] = chipId;
    data["model"] = colorSensorModel(chipId);
  }
  data["gain"] = tcsGainValue(gainCode);
  data["gain_code"] = gainCode;
  data["integration_ms"] = tcsIntegrationMs(cycles);
  data["integration_cycles"] = cycles;
  data["atime"] = uint8_t(256 - cycles);
  data["saturation_limit"] = limit;
  data["config_applied"] = tcsConfigApplied.load();
  data["config_persisted"] = tcsConfigPersisted.load();
  data["config_applied_uptime_ms"] = tcsConfigAppliedMs.load();
  data["samples_valid"] = colorSamplesValid.load();
  data["samples_invalid"] = colorSamplesInvalid.load();
  data["samples_saturated"] = colorSamplesSaturated.load();
  data["i2c_errors"] = colorI2cErrors.load();
  data["last_sample_uptime_ms"] = colorLastSampleMs.load();
  data["last_attempt_uptime_ms"] = colorLastAttemptMs.load();
  if (colorHasLast.load()) {
    auto last = data["last_rgbc"].to<JsonArray>();
    last.add(colorLastClear.load());
    last.add(colorLastRed.load());
    last.add(colorLastGreen.load());
    last.add(colorLastBlue.load());
  }
  if (!data["clear"].isNull()) {
    // Signal level of the fresh sample. clear_per_ms and
    // normalized_clear (per ms, per unit gain) stay comparable when
    // the dashboard changes exposure, unlike raw counts.
    const uint16_t clear = data["clear"].as<uint16_t>();
    const float ms = tcsIntegrationMs(cycles);
    float level = limit ? clear * 100.f / limit : 0.f;
    if (level > 100.f) level = 100.f;
    data["signal_level_pct"] = level;
    data["clear_per_ms"] = clear / ms;
    data["normalized_clear"] = clear / (ms * tcsGainValue(gainCode));
    // Ripple saturation risk below ~150 ms integration (datasheet):
    // counts can clip from ~75% of the max count.
    const uint16_t ripple = uint16_t(limit * 3UL / 4);
    data["near_saturation"] = cycles < 64 &&
        (clear >= ripple || data["red"].as<uint16_t>() >= ripple ||
         data["green"].as<uint16_t>() >= ripple ||
         data["blue"].as<uint16_t>() >= ripple);
    auto channels = data["saturated_channels"].to<JsonArray>();
    if (clear >= limit) channels.add("clear");
    if (data["red"].as<uint16_t>() >= limit) channels.add("red");
    if (data["green"].as<uint16_t>() >= limit) channels.add("green");
    if (data["blue"].as<uint16_t>() >= limit) channels.add("blue");
  }
}

constexpr uint16_t DEFAULT_LED_WHITE = (170U << 8) | 190U;
constexpr uint32_t LED_WHITE_PREVIEW_MS = 12000;
std::atomic<uint32_t> savedLedWhite{DEFAULT_LED_WHITE};
std::atomic<uint32_t> previewLedWhite{DEFAULT_LED_WHITE};
std::atomic<uint32_t> previewLedWhiteUntil{0};

MappedColor ledWhiteColor(uint16_t packed) {
  return {255, uint8_t(packed >> 8), uint8_t(packed), "white"};
}

void loadLedWhite() {
  Preferences nvs;
  if (nvs.begin("mira-led", true)) savedLedWhite.store(nvs.getUShort("white-v1", DEFAULT_LED_WHITE));
}

void previewLedWhiteFor(uint16_t packed) {
  previewLedWhite.store(packed);
  previewLedWhiteUntil.store(millis() + LED_WHITE_PREVIEW_MS);
}

std::atomic<uint32_t> ledTestRequested{0};
bool ledTestActive;
uint32_t ledTestStartedMs;

bool applyColorOutput(JsonObject optical, const MappedColor& output) {
  if (!setColor(output.r, output.g, output.b)) {
    setColor(0, 0, 0);
    rgbReady = false;
    optical["rgb_led"] = "write_failed";
    return false;
  }
  auto pwm = optical["rgb_led_pwm"].to<JsonArray>();
  pwm.add(output.r);
  pwm.add(output.g);
  pwm.add(output.b);
  return true;
}

bool runLedTest(JsonObject optical) {
  constexpr uint32_t PHASE_MS = 2000;
  static constexpr MappedColor phases[] = {
    {255,0,0,"red"}, {0,255,0,"green"}, {0,0,255,"blue"}, {0,0,0,"off"}
  };
  if (!rgbReady || strcmp(whiteStatus, "measuring") == 0) {
    ledTestActive = false;
    return false;
  }
  if (!ledTestActive && ledTestRequested.exchange(0)) {
    previewLedWhiteUntil.store(0);
    ledTestStartedMs = millis();
    ledTestActive = true;
  }
  if (!ledTestActive) return false;

  const uint32_t phase = (millis() - ledTestStartedMs) / PHASE_MS;
  if (phase >= sizeof(phases) / sizeof(phases[0])) {
    ledTestActive = false;
    return false;
  }
  optical["tcs34725"] = "led_test";
  optical["rgb_led_test"] = phases[phase].name;
  if (applyColorOutput(optical, phases[phase])) optical["rgb_led"] = "test";
  else ledTestActive = false;
  return true;
}

// ---- VLOP optical transmitter state (POST /api/v1/color/tx) ----
// Limits: symbol_ms 20..5000 (20 ms = 50 symbols/s; one LP5569 PWM
// burst write is ~1 ms at 100 kHz I2C, the rest is margin), at most
// 256 steps per sequence, at most 1024 steps and 60 s total
// including repeats. Symbols are written by the sensor task when
// due, so a symbol can be a few ms late while a telemetry section
// runs -- in exchange, its I2C write can never interleave with the
// AHRS or sampler reads.
constexpr uint16_t TX_MAX_STEPS = 256;
constexpr uint32_t TX_MIN_SYMBOL_MS = 20, TX_MAX_SYMBOL_MS = 5000;
constexpr uint32_t TX_MAX_TOTAL_STEPS = 1024, TX_MAX_DURATION_MS = 60000;
uint8_t txSequence[TX_MAX_STEPS][3];
uint16_t txStepCount = 0, txRepeat = 1;
std::atomic<uint32_t> txSymbolMsCfg{100};  // HTTP 상태 API도 읽음
// TX 상태 기계 (센서 태스크 전용) / TX state machine (sensor task).
uint16_t txStepIndex = 0, txRepeatIndex = 0;
uint32_t txDeadlineMs = 0;  // 다음 심볼 시각 / next symbol due time
uint8_t txPriorMode = RGB_MODE_AUTO;
std::atomic<bool> txActive{false}, txStopRequested{false};
std::atomic<uint32_t> txSymbolsSent{0}, txSymbolsTotal{0};
std::atomic<uint32_t> txStartedMs{0}, txLastDurationMs{0};
// 0 idle, 1 running, 2 completed, 3 stopped, 4 error
std::atomic<uint8_t> txResult{0};

const char* txResultName(uint8_t result) {
  switch (result) {
    case 1: return "running";
    case 2: return "completed";
    case 3: return "stopped";
    case 4: return "error";
    default: return "idle";
  }
}

void appendOpticalMeta(JsonObject optical) {
  const uint8_t mode = rgbMode.load();
  optical["rgb_led_mode"] = rgbModeName(mode);
  if (mode == RGB_MODE_MANUAL) {
    const uint32_t packed = manualRgbPacked.load();
    auto manual = optical["rgb_led_manual_rgb"].to<JsonArray>();
    manual.add(uint8_t(packed >> 16));
    manual.add(uint8_t(packed >> 8));
    manual.add(uint8_t(packed));
    optical["rgb_led_blank_for_sample"] = manualBlankForSample.load();
  }
  auto tx = optical["tx"].to<JsonObject>();
  tx["active"] = txActive.load();
  tx["result"] = txResultName(txResult.load());
  tx["symbols_sent"] = txSymbolsSent.load();
  tx["symbols_total"] = txSymbolsTotal.load();
  tx["symbol_ms"] = txSymbolMsCfg.load();
  tx["started_uptime_ms"] = txStartedMs.load();
  tx["last_duration_ms"] = txLastDurationMs.load();
}

// Sensor task only (see sampleColorAndLeds).
void sampleColorAndLedsLocked(JsonObject color, JsonObject optical) {
  if (safeMode.load()) {
    // 안전모드가 방금 켜졌으면 컬러센서를 읽지 않고 RGB를 다시
    // 켜지 않습니다. 상태는 비활성(disabled)으로 명시합니다.
    if (rgbReady && !setColor(0, 0, 0)) rgbReady = false;
    optical["tcs34725"] = "disabled";
    optical["rgb_led"] = "disabled";
    auto pwm = optical["rgb_led_pwm"].to<JsonArray>();
    pwm.add(0); pwm.add(0); pwm.add(0);
    return;
  }
  const uint8_t mode = rgbMode.load();
  // Never (re)start the driver mid-TX: startRgbDriver blanks the LEDs.
  if (mode != RGB_MODE_TX && ENABLE_RGB_OUTPUTS && !rgbReady)
    rgbReady = startRgbDriver();
  if (mode == RGB_MODE_TX) {
    // Receiver paused: blanking would corrupt the symbol stream.
    ledTestActive = false;
    optical["tcs34725"] = "tx_paused";
    optical["rgb_led"] = "tx";
    const uint32_t packed = currentPwmPacked.load();
    auto pwm = optical["rgb_led_pwm"].to<JsonArray>();
    pwm.add(uint8_t(packed >> 16));
    pwm.add(uint8_t(packed >> 8));
    pwm.add(uint8_t(packed));
    return;
  }
  if (mode == RGB_MODE_MANUAL) {
    ledTestActive = false;
    const uint32_t packed = manualRgbPacked.load();
    const MappedColor manual{uint8_t(packed >> 16), uint8_t(packed >> 8),
                             uint8_t(packed), "manual"};
    if (!ENABLE_RGB_OUTPUTS || !rgbReady) {
      optical["tcs34725"] = "rgb_blank_failed";
      optical["rgb_led"] = ENABLE_RGB_OUTPUTS ? "driver_unavailable" : "disabled";
      return;
    }
    if (manualBlankForSample.load()) {
      if (!setColor(0, 0, 0)) {
        rgbReady = false;
        if (strcmp(whiteStatus, "measuring") == 0) whiteStatus = "led_blank_failed";
        optical["tcs34725"] = "rgb_blank_failed";
        optical["rgb_led"] = "write_failed";
        return;
      }
    } else {
      // LED stays on through the integration (illumination mode).
      if (!setColor(manual.r, manual.g, manual.b)) {
        rgbReady = false;
        optical["tcs34725"] = "rgb_blank_failed";
        optical["rgb_led"] = "write_failed";
        return;
      }
      color["led_on_during_sample"] = true;
    }
    MappedColor mapped{0,0,0,"dark"};
    const char* status = sampleColor(color, mapped);
    optical["tcs34725"] = status;
    if (strcmp(whiteStatus, "measuring") == 0 && strcmp(status, "ok") != 0)
      whiteStatus = strcmp(status, "saturated") == 0 ? "saturated" : "sensor_error";
    if (applyColorOutput(optical, manual)) optical["rgb_led"] = "manual";
    return;
  }
  // AUTO: existing colour-follow behaviour, unchanged.
  if (runLedTest(optical)) return;
  const uint32_t previewUntil = previewLedWhiteUntil.load();
  if (rgbReady && previewUntil && int32_t(previewUntil - millis()) > 0 &&
      strcmp(whiteStatus, "measuring") != 0) {
    optical["tcs34725"] = "led_test";
    if (applyColorOutput(optical, ledWhiteColor(previewLedWhite.load())))
      optical["rgb_led"] = "white_preview";
    return;
  }
  // Blank before a measurement attempt, even when the sensor has stopped answering.
  if (rgbReady && !setColor(0,0,0)) {
    rgbReady = false;
    if (strcmp(whiteStatus, "measuring") == 0) whiteStatus = "led_blank_failed";
    optical["tcs34725"] = "rgb_blank_failed";
    optical["rgb_led"] = "write_failed";
    return;
  }

  MappedColor mapped{0,0,0,"dark"};
  const char* status = sampleColor(color, mapped);
  optical["tcs34725"] = status;
  if (strcmp(whiteStatus, "measuring") == 0 && strcmp(status, "ok") != 0)
    whiteStatus = strcmp(status, "saturated") == 0 ? "saturated" : "sensor_error";
  if (!ENABLE_RGB_OUTPUTS) optical["rgb_led"] = "disabled";
  else if (!rgbReady) optical["rgb_led"] = "driver_unavailable";
  else if (strcmp(status, "ok") != 0) optical["rgb_led"] = "off_invalid_sample";
  else if (mapped.r == 0 && mapped.g == 0 && mapped.b == 0) optical["rgb_led"] = "off_dark";
  else {
    const MappedColor output = strcmp(mapped.name, "white") == 0
      ? ledWhiteColor(savedLedWhite.load()) : ledPalette(mapped);
    if (applyColorOutput(optical, output)) optical["rgb_led"] = "applied";
  }
}

void sampleColorAndLeds(JsonObject color, JsonObject optical) {
  optical["rgb_led_interval_ms"] = SAMPLE_INTERVAL_MS;
  // 측정 구간 표시: 광학 SensorJob은 구간이 끝날 때까지 미뤄져
  // 적분 중인 측정값을 깨지 않습니다.
  // Mark the section so optical SensorJobs defer until it ends and
  // cannot corrupt an integration in progress.
  opticalSectionActive = true;
  sampleColorAndLedsLocked(color, optical);
  appendColorMeta(color);
  appendOpticalMeta(optical);
  opticalSectionActive = false;
}

// =====================================================================
// 외장 블루투스 모듈 전용 / External BLE module only (U13 BoT-nLE523)
// ESP32 내장 BLE는 사용하지 않습니다. 카메라와 동시에 쓸 수 있습니다.
// Native ESP32 BLE is unused, so Bluetooth works with the camera.
// ---------------------------------------------------------------------
// ESP32는 모듈과 직접 연결돼 있지 않습니다. 중간에 SC16IS750이라는
// I2C↔UART 브리지 칩(0x4D)이 있어서, I2C로 레지스터를 읽고 쓰면
// 모듈 쪽 UART로 글자가 오갑니다.
// The ESP32 talks to the module through an SC16IS750 I2C-to-UART
// bridge at 0x4D: register reads/writes over I2C become UART bytes.
//   보내기 TX: THR 레지스터(0x00)에 바이트를 쓰면 모듈로 나갑니다.
//   받기   RX: RXLVL(0x09)로 쌓인 개수를 보고 RHR(0x00)에서 꺼냅니다.
//   연결 핀:  IOState(0x0B) 비트 4(GPIO4)가 BLE_CONNECTED로 보입니다
//             (스키매틱 Sheet 5 추정, 극성은 실물 확인 필요).
// 레지스터 주소는 칩 규칙대로 3비트 왼쪽으로 밀어 씁니다 (reg << 3).
// 받은 글자는 최근 256자만 보관하고, 대시보드가 status API로 읽습니다.
// 줄 단위로도 해석합니다: +CONNECTED/+DISCONNECTED 알림, 스캔 결과,
// 상대 위성의 MIRA1 텔레메트리 줄 (규칙은 ExtBleProtocol.h 참고).
// 미연결 때는 AT 명령 모드, 연결되면 투명 UART(BYPASS) 모드입니다.
// AT 명령 끝은 CR(\r) 하나만 붙입니다. 대시보드 API 핸들러는 아래
// handleExtBleStatus/Connect/Disconnect/Role/Name/Send/Clear 입니다.
// 연결은 자동이 아닙니다. 메인 위성은 스캔만 계속해서 상대 이름·주소·
// 신호 세기(RSSI)를 갱신하고(거리 측정용), 대시보드 연결 버튼을 눌러
// connect_requested가 true가 됐을 때만 실제로 연결합니다. 끊기 버튼을
// 누르면 false로 돌아가 자동 재연결하지 않습니다.
// Connection is manual: the collector keeps scanning to refresh the
// peer name/address/RSSI, but only connects after the dashboard
// connect button sets connect_requested. 역할(메인 위성/서브 위성)과
// 이름은 NVS에 저장돼 재부팅해도 유지됩니다 (loadExtBleRole 참고).
// =====================================================================
constexpr size_t EXT_BLE_RX_TEXT_MAX = 512;  // 상대 텍스트만 보관할 글자 수
constexpr size_t EXT_BLE_RX_TELEMETRY_MAX = 2048;  // MIRA1 줄만 보관
constexpr size_t EXT_BLE_TX_TEXT_MAX = 256;  // 한 번에 보낼 수 있는 최대 바이트
// 받은 내용은 두 버퍼로 나눠 보관합니다: 상대가 보낸 텍스트만
// (extBleRxText)과 상대 텔레메트리 MIRA1 줄만(extBleRxTelemetryText).
// 모듈 알림(+OK, 스캔 결과 등)은 어느 쪽에도 넣지 않습니다.
// Received lines are split: peer text only vs MIRA1 telemetry only.
char extBleRxText[EXT_BLE_RX_TEXT_MAX + 1] = "";
size_t extBleRxTextLen = 0;
char extBleRxTelemetryText[EXT_BLE_RX_TELEMETRY_MAX + 1] = "";
size_t extBleRxTelemetryLen = 0;
uint32_t extBleTxBytes = 0;  // 누적 송신 바이트 (수신 카운터는 bleRxBytes)
// 모듈/상대 상태. 샘플러와 HTTP 핸들러가 함께 보므로 extBleMutex로
// 보호합니다. / Module and peer state, guarded by extBleMutex.
extble::ModuleInfo extBleInfo;      // AT+INFO?로 확인한 이름/역할/상태
bool extBleModuleReady = false;     // 모듈이 실제로 응답한 적 있는가
bool extBleInitDone = false;        // 부팅 초기 설정을 마쳤는가
uint8_t extBleInitAttempts = 0;     // 초기화 시도 횟수 (최대 3회)
uint32_t extBleNextInitMs = 0;      // 다음 초기화 재시도 시각
// 원하는 역할/이름 (런타임 값). 처음에는 BoardConfig 기본값이고,
// 부팅 때 NVS 저장값이 있으면 그 값으로 바뀝니다 (loadExtBleRole).
// 대시보드 POST /api/v1/ble/ext/role 로도 바꿀 수 있습니다.
// Desired role/name at run time: BoardConfig defaults first, then
// the NVS-saved value at boot, then dashboard changes.
bool extBleCollector = BLE_COLLECT_PEERS;  // true=메인 위성(Client), false=서브 위성(Server)
char extBleDesiredName[9] = BLE_SATELLITE_NAME;  // 원하는 광고 이름 (최대 8자)
bool extBleRoleFromNvs = false;     // 역할/이름이 NVS에서 왔는가
bool extBleApplyPending = false;    // 역할 변경을 모듈에 아직 반영 못 했는가
bool extBleConfigMatched = false;   // 모듈 이름/역할이 원하는 값과 같은가
// Module name/role match the desired config. While false the sampler
// keeps retrying the apply (see extBleTick): a module left in the
// wrong role neither scans (main) nor advertises (sub), so the peer
// list stays empty on BOTH dashboards with no other symptom.
uint8_t extBleApplyAttempts = 0;    // 반영 시도 횟수 (최대 3회)
uint32_t extBleNextApplyMs = 0;     // 다음 반영 재시도 시각
char extBleState[16] = "unknown";   // advertising/scanning/connected 등
char extPeerAddress[18] = "";       // 상대 주소 (연결 알림에서)
char extPeerName[17] = "";          // 연결한 상대 이름 (스캔 후보에서)
bool extPeerConnected = false;
bool extPeerHasRssi = false;        // 수집자만 스캔 때 알 수 있습니다
int extPeerRssi = 0;
// 대시보드 연결/연결끊기 버튼 상태. 기본값 false라 부팅해도 자동
// 연결하지 않습니다. true인 동안만 연결을 시도하고, 끊기거나 실패해도
// true인 동안만 다시 시도합니다. / Manual connect request flag.
bool extBleConnectRequested = false;
bool extBleDisconnectPending = false;  // 샘플러가 AT+DISCONNECT를 보낼 차례
bool extBleAdvOnPending = false;       // 서브: 광고 다시 켜기 대기
bool extBleAdvOff = false;             // 서브: 끊기 버튼으로 광고를 끈 상태
bool extBleAdvOffApplied = false;      // AT+ADVOFF를 실제로 보냈는가
extble::PeerFrame extPeerFrame;     // 상대가 보낸 마지막 측정값
bool extPeerHasFrame = false;
uint32_t extPeerFrameMs = 0;        // 마지막 프레임 받은 시각
// 초기화 대기용 응답 표시 / Reply flags for the init waits below.
bool extBleGotOk = false, extBleGotError = false;
bool extBleGotReady = false, extBleGotInfo = false;
bool extBleGotDisconnected = false;  // +DISCONNECTED 알림을 받았는가
// 수집자 스캔 순서: 찾기 -> 멈추기 -> 연결하기 / Collector scan steps.
enum ExtBleScanState { EXT_SCAN_IDLE, EXT_SCANNING, EXT_STOPPING, EXT_CONNECTING };
ExtBleScanState extScanState = EXT_SCAN_IDLE;
uint32_t extScanStartMs = 0, extStopStartMs = 0;
uint32_t extConnectStartMs = 0, extNextScanMs = 0;
bool extHasCandidate = false;       // 이번 스캔에서 찾은 후보 (가장 강한 신호)
extble::ScanHit extCandidate;
// 최근 스캔 후보는 따로 보관합니다. 스캔을 다시 시작해도 지우지 않아
// 대시보드가 상대 이름·주소·신호 세기를 계속 볼 수 있습니다.
// Last scan candidate, kept across scans for the dashboard display.
bool extHasLastCandidate = false;
extble::ScanHit extLastCandidate;
uint32_t extLastCandidateMs = 0;    // 후보 RSSI를 마지막으로 본 시각
char extBleLine[160] = "";          // 줄 단위 해석용 버퍼
size_t extBleLineLen = 0;
// 센서 태스크(수신)와 HTTP 핸들러(상태)가 같은 버퍼를 만지므로
// 짧게 잠그는 mutex입니다. I2C를 읽는 동안에는 잡지 않습니다.
// Guards the RX text buffer and counters (sensor task vs HTTP
// handlers). Never held across an I2C read.
SemaphoreHandle_t extBleMutex = nullptr;
bool extBleLock() {
  return !extBleMutex || xSemaphoreTake(extBleMutex, pdMS_TO_TICKS(100)) == pdTRUE;
}
void extBleUnlock() { if (extBleMutex) xSemaphoreGive(extBleMutex); }

// ESP32 칩마다 다른 고유 MAC을 읽습니다. BLE 모듈 주소는 공장에서
// 정해져 AT 명령으로 못 바꾸므로, 위성 이름과 AP 이름 뒤에 이 MAC에서
// 만든 3자리 접미사를 붙여 위성마다 저절로 다르게 만듭니다.
// Read the ESP32's unique factory MAC. The BLE module address cannot
// be changed by AT command, so names get a suffix from this MAC and
// differ per satellite automatically (see ExtBleProtocol.h).
bool readSatelliteMac(uint8_t mac[6]) {
  return esp_read_mac(mac, ESP_MAC_WIFI_STA) == ESP_OK;
}
// 저장값이 없을 때 쓰는 자동 이름 (예: "MIRA-8EF"). MAC을 못 읽으면
// BoardConfig 기본 이름으로 돌아갑니다.
// Automatic name when nothing is saved; falls back to BoardConfig.
void autoBleName(char* out, size_t outSize) {
  uint8_t mac[6];
  if (!readSatelliteMac(mac) || !extble::autoSatelliteName(mac, out, outSize))
    snprintf(out, outSize, "%s", BLE_SATELLITE_NAME);
}

// 원하는 역할/이름을 안전하게 복사해 옵니다. (잠금을 잡은 상태에서는
// 부르지 마세요. 그때는 extBleCollector/extBleDesiredName을 바로 읽습니다.)
// Copy the desired role/name under the lock.
void extBleDesiredSnapshot(bool& collector, char* nameOut, size_t nameSize) {
  collector = BLE_COLLECT_PEERS;
  autoBleName(nameOut, nameSize);
  if (extBleLock()) {
    collector = extBleCollector;
    snprintf(nameOut, nameSize, "%s", extBleDesiredName);
    extBleUnlock();
  }
}
// 부팅 때 NVS에 저장된 역할/이름을 불러옵니다. 저장값이 없거나
// 이름 규칙에 안 맞으면 ESP32 고유 MAC으로 만든 자동 이름을 씁니다.
// 옛 기본 이름(MIRA-A01/MIRA-B01)이 저장돼 있어도 마찬가지입니다.
// 그 이름은 사용자가 고른 게 아니라 옛 펌웨어/대시보드가 역할 변경
// 때 자동으로 저장한 값이라, 모든 위성이 같은 이름이 돼 서로를
// 상대 위성으로 알아보지 못합니다. 역할(메인/서브)은 그대로 두고
// 이름만 자동 고유 이름으로 바꿔 NVS에도 다시 저장합니다.
// 사용자가 직접 바꾼 다른 이름은 그대로 존중합니다.
// Load the saved role/name from NVS; otherwise use the automatic
// per-satellite name derived from the ESP32 MAC. A saved legacy
// default name (MIRA-A01/MIRA-B01) is migrated the same way: it was
// auto-saved by old firmware/dashboard role changes, not chosen by
// the user, and makes every satellite share one name. The saved
// role is kept, the new name is written back to NVS, and any other
// user-chosen name is respected as-is.
void loadExtBleRole() {
  Preferences nvs;
  const bool nvsOk = nvs.begin("mira-ble", true);
  const bool hasRole = nvsOk && nvs.isKey("collector");
  const bool collector = hasRole ? nvs.getBool("collector", BLE_COLLECT_PEERS)
                                 : BLE_COLLECT_PEERS;
  const String name = nvsOk ? nvs.getString("name", "") : String("");
  if (nvsOk) nvs.end();
  const bool legacyName = extble::isLegacyDefaultName(name.c_str());
  if (!extble::isValidSatelliteName(name.c_str()) || legacyName) {
    char autoName[9];
    autoBleName(autoName, sizeof(autoName));
    // 옛 기본 이름을 자동 이름으로 교체해 저장합니다. 저장에
    // 실패해도 이번 부팅에서는 자동 이름을 쓰고, 다음 부팅 때
    // 다시 시도합니다. / Persist the migration; on failure the
    // automatic name still applies this boot and retries next boot.
    bool migrated = false;
    if (legacyName && !extble::isLegacyDefaultName(autoName)) {
      Preferences writeNvs;
      if (writeNvs.begin("mira-ble")) {
        migrated = writeNvs.putBool("collector", collector) == 1 &&
                   writeNvs.putString("name", autoName) == strlen(autoName);
        writeNvs.end();
      }
    }
    if (extBleLock()) {
      extBleCollector = collector;
      snprintf(extBleDesiredName, sizeof(extBleDesiredName), "%s", autoName);
      extBleRoleFromNvs = hasRole;
      extBleUnlock();
    }
    if (legacyName) {
      Serial.printf(
          "External BLE role: %s name=%s (migrated from saved %s, %s)\n",
          extble::roleWord(collector), autoName, name.c_str(),
          migrated ? "saved to NVS" : "NVS save failed, retry next boot");
    } else {
      Serial.printf(
          "External BLE role: %s name=%s (automatic per-satellite name)\n",
          extble::roleWord(collector), autoName);
    }
    return;
  }
  if (extBleLock()) {
    extBleCollector = collector;
    snprintf(extBleDesiredName, sizeof(extBleDesiredName), "%s", name.c_str());
    extBleRoleFromNvs = true;
    extBleUnlock();
  }
  Serial.printf("External BLE role: %s name=%s (saved in NVS)\n",
                extble::roleWord(collector), name.c_str());
}
// 역할/이름을 NVS에 저장합니다. 재부팅해도 유지됩니다.
// Save the role/name to NVS so it survives reboot.
bool saveExtBleRole(bool collector, const char* name) {
  Preferences nvs;
  if (!nvs.begin("mira-ble")) return false;
  const bool ok = nvs.putBool("collector", collector) == 1 &&
                  nvs.putString("name", name) == strlen(name);
  nvs.end();
  return ok;
}

bool bridgeWrite(uint8_t reg, uint8_t value) {
  return write8(SC16IS750_ADDR, reg << 3, value);
}
bool startBridge() {
  if (!ENABLE_EXTERNAL_BLE || !BLE_UART_BAUD || !probe(SC16IS750_ADDR)) return false;
  uint16_t divisor = uint16_t((14745600UL + 8UL * BLE_UART_BAUD) / (16UL * BLE_UART_BAUD));
  if (!divisor) return false;
  // DLAB, divisor, 8N1, FIFO enabled. Leave BLE control GPIOs as inputs.
  // 보레이트 분주값 설정 후 8N1, FIFO 켜기. 모듈 제어 GPIO(BLE_MODE/
  // SLEEP/FACTORY/UART_OFF)는 비트 대응이 미확인이라 입력으로 둡니다.
  // 잘못 구동하면 슬립이나 공장초기화가 될 수 있어 건드리지 않습니다.
  return bridgeWrite(0x03, 0x80) && bridgeWrite(0, divisor & 255) &&
         bridgeWrite(1, divisor >> 8) && bridgeWrite(0x03, 0x03) &&
         bridgeWrite(0x02, 0x07) && bridgeWrite(0x0a, 0x00);
}
// 부팅 때 모듈이 응답하지 않았어도, API를 부를 때 다시 초기화를 시도합니다.
// 전원이 늦게 들어온 모듈도 재부팅 없이 테스트할 수 있게 하기 위해서입니다.
// Retry bridge init on API use if it was not ready at boot.
bool extBleEnsureReady() {
  if (!ENABLE_EXTERNAL_BLE) return false;
  if (bleReady) return true;
  bleReady = startBridge();
  return bleReady;
}
// 연결 핀 상태 읽기. 읽기에 성공하면 true를 돌려주고 high에 결과를
// 넣습니다. 비트 4(GPIO4) 추정은 실물 확인이 필요합니다.
// Read the connected pin; returns false when the read itself failed.
// 연결 핀 최근 값 (상태 API가 I2C 없이 읽을 수 있게 캐시합니다).
// Last connected-pin reading, cached so the status API needs no I2C.
std::atomic<bool> extBlePinHighCache{false};
bool extBleReadConnectedPin(bool& high) {
  uint8_t gpio;
  if (!bleReady || !readReg(SC16IS750_ADDR, 0x0b << 3, &gpio, 1)) return false;
  high = bool(gpio & 0x10);
  extBlePinHighCache.store(high);
  return true;
}
bool extBleConnectedPinHigh() {
  bool high = false;
  return extBleReadConnectedPin(high) && high;
}
// 한 줄을 버퍼 끝에 붙입니다(줄바꿈 포함). 가득 차면 오래된 줄부터
// 버리고 최근 내용만 남깁니다. mutex를 잡은 상태에서 부릅니다.
// Append one line; when full, drop the oldest lines.
void extBleAppendRxLineTo(char* buf, size_t& len, size_t maxLen,
                          const char* line, size_t lineLen) {
  if (!lineLen) return;
  if (lineLen > maxLen) {  // 너무 긴 줄은 뒤쪽만 남깁니다
    line += lineLen - maxLen;
    lineLen = maxLen;
  }
  while (len + lineLen + 1 > maxLen && len) {
    const char* nl = strchr(buf, '\n');
    const size_t drop = nl ? size_t(nl - buf) + 1 : len;
    memmove(buf, buf + drop, len - drop);
    len -= drop;
  }
  memcpy(buf + len, line, lineLen);
  len += lineLen;
  if (len < maxLen) buf[len++] = '\n';
  buf[len] = '\0';
}
// 받은 한 줄을 종류별로 나눠 보관합니다. 줄바꿈 없이 텍스트 뒤에
// MIRA1 줄이 바로 붙어 와도 "MIRA1," 위치에서 나눕니다.
// Split one received line into peer text / MIRA1 telemetry buffers.
void extBleStoreRxLine(const char* line) {
  const char* p = line;
  while (*p) {
    const char* frame = strstr(p, "MIRA1,");
    if (frame && frame != p) {  // 프레임 앞부분은 따로 분류합니다
      char head[160];
      size_t headLen = size_t(frame - p);
      if (headLen >= sizeof(head)) headLen = sizeof(head) - 1;
      memcpy(head, p, headLen);
      head[headLen] = '\0';
      extBleStoreRxLine(head);
      p = frame;
      continue;
    }
    const size_t lineLen = strlen(p);
    switch (extble::classifyRxLine(p)) {
      case extble::RxLineKind::Telemetry:
        extBleAppendRxLineTo(extBleRxTelemetryText, extBleRxTelemetryLen,
                             EXT_BLE_RX_TELEMETRY_MAX, p, lineLen);
        break;
      case extble::RxLineKind::Text:
        extBleAppendRxLineTo(extBleRxText, extBleRxTextLen,
                             EXT_BLE_RX_TEXT_MAX, p, lineLen);
        break;
      case extble::RxLineKind::Module:
        break;  // 모듈 알림은 어느 상자에도 넣지 않습니다
    }
    return;
  }
}
void extBleSetState(const char* state) {
  snprintf(extBleState, sizeof(extBleState), "%s", state);
}
// 모듈이 보낸 한 줄을 해석합니다. extBleMutex를 잡은 상태에서 부르며,
// 여기서는 상태만 바꾸고 명령 송신은 extBleTick/초기화가 맡습니다.
// Interpret one received line (mutex held); sending is done elsewhere.
void handleExtBleLine(const char* line) {
  if (!line[0]) return;
  if (strcmp(line, "+OK") == 0) { extBleGotOk = true; return; }
  if (strcmp(line, "+ERROR") == 0) { extBleGotError = true; return; }
  if (strcmp(line, "+READY") == 0) {
    extBleGotReady = true; extBleModuleReady = true;
    extBleSetState("ready"); return;
  }
  if (strcmp(line, "+ADVERTISING") == 0) {
    extBleModuleReady = true; extBleSetState("advertising"); return;
  }
  if (strcmp(line, "+SCANNING") == 0) { extBleSetState("scanning"); return; }
  if (strcmp(line, "+STOPPED") == 0) { extBleSetState("stopped"); return; }
  if (strcmp(line, "+CLIENT") == 0 || strcmp(line, "+MULTI") == 0) {
    extBleModuleReady = true; extBleSetState("stopped"); return;
  }
  char address[18];
  if (extble::parseConnected(line, address, sizeof(address))) {
    extBleModuleReady = true;
    // 메인 위성인데 연결 요청이 없으면, 연결 도중 끊기 버튼을 눌렀거나
    // 재부팅 전에 맺힌 연결입니다. 샘플러가 끊기를 시도하게 표시합니다.
    // (서브 위성은 들어오는 연결을 받는 게 정상이라 제외합니다.)
    if (extBleCollector && !extBleConnectRequested && !extPeerConnected)
      extBleDisconnectPending = true;
    extPeerConnected = true;
    snprintf(extPeerAddress, sizeof(extPeerAddress), "%s", address);
    if (extHasCandidate) {  // 스캔 때 본 신호 세기와 이름을 기록합니다
      extPeerRssi = extCandidate.rssi;
      extPeerHasRssi = true;
      snprintf(extPeerName, sizeof(extPeerName), "%s", extCandidate.name);
    } else if (extHasLastCandidate) {
      snprintf(extPeerName, sizeof(extPeerName), "%s", extLastCandidate.name);
    }
    extScanState = EXT_SCAN_IDLE;
    extBleSetState("connected");
    return;
  }
  if (strcmp(line, "+DISCONNECTED") == 0) {
    extBleGotDisconnected = true;
    extPeerConnected = false;
    extScanState = EXT_SCAN_IDLE;
    extNextScanMs = millis() + 2000;  // 수집자는 2초 뒤 다시 찾습니다
    extBleSetState("disconnected");
    return;
  }
  if (strcmp(line, "+FAIL") == 0) {  // 연결 시도 실패
    extScanState = EXT_SCAN_IDLE;
    extHasCandidate = false;
    extNextScanMs = millis() + 5000;
    extBleSetState("stopped");
    return;
  }
  extble::PeerFrame frame;
  if (extble::parsePeerFrame(line, frame)) {
    // 상대 측정값이 왔다는 것은 연결됐다는 뜻이기도 합니다.
    extBleModuleReady = true;
    extPeerFrame = frame;
    extPeerHasFrame = true;
    extPeerFrameMs = millis();
    if (!extPeerConnected) {
      // 위 +CONNECTED와 같은 이유: 요청 없는 메인 위성 연결은 끊기 시도.
      if (extBleCollector && !extBleConnectRequested)
        extBleDisconnectPending = true;
      extPeerConnected = true;
      extBleSetState("connected");
    }
    return;
  }
  // 스캔 결과는 바이트가 빠져 깨지거나 여러 줄이 겹쳐 올 수 있습니다.
  // 겹친 줄에서 모두 뽑고, 온전한 조각이 없으면 반복 조각을 겹쳐
  // 주소·이름을 복원합니다 (ExtBleProtocol.h extractScanHits 참고).
  // Scan lines may arrive damaged/merged; extract and recover them.
  extble::ScanHit hits[4];
  const size_t hitCount = extble::extractScanHits(line, hits, 4);
  if (hitCount) {
    extBleModuleReady = true;
    if (strstr(line, "+SCANNING")) extBleSetState("scanning");
    // 메인 위성은 MIRA- 이름 중 신호가 가장 강한 상대를 후보로 둡니다.
    // 이름이 조금 깨져도(MRA-B01 등) 상대로 봅니다.
    // (이 함수는 잠금을 잡은 상태라 런타임 변수를 바로 읽습니다.)
    for (size_t i = 0; i < hitCount; ++i) {
      if (!extBleCollector || extPeerConnected ||
          !extble::isPeerishName(hits[i].name, extBleDesiredName))
        continue;
      // 같은 상대면 신호가 약해져도 최신값으로 갱신합니다. 거리
      // 그래프는 가장 강한 값만이 아니라 지금 값을 봐야 하기 때문입니다.
      // Same peer: always refresh, even when the signal got weaker.
      if (extHasLastCandidate &&
          strcmp(hits[i].mac12, extLastCandidate.mac12) == 0) {
        extLastCandidate = hits[i];
        extLastCandidateMs = millis();
      }
      // 연결 후보는 이번 스캔에서 가장 강한 상대입니다.
      if (!extHasCandidate || hits[i].rssi > extCandidate.rssi) {
        extCandidate = hits[i];
        extHasCandidate = true;
        extLastCandidate = hits[i];
        extHasLastCandidate = true;
        extLastCandidateMs = millis();
      }
    }
    return;
  }
  extble::ModuleInfo info;
  if (extble::parseInfo(line, info)) {
    extBleInfo = info;
    extBleGotInfo = true;
    extBleModuleReady = true;
    if (!extPeerConnected) {  // 상태 단어를 소문자로 바꿔 보관
      char lower[16];
      size_t i = 0;
      for (; info.state[i] && i < sizeof(lower) - 1; ++i)
        lower[i] = char(tolower((unsigned char)info.state[i]));
      lower[i] = '\0';
      if (lower[0]) extBleSetState(lower);
    }
  }
}
// 모듈이 보낸 바이트를 FIFO에서 꺼내 텍스트 버퍼와 줄 해석에 반영합니다.
// 스캔 결과는 빠르게 쏟아지는데 FIFO는 64바이트뿐이라, 자주 비우지
// 않으면 넘쳐서 바이트가 빠지고 주소·이름이 깨집니다. 그래서 샘플러가
// 10ms마다 부르고, 한 번에 몰아서 읽습니다 (burst read).
// Scan results flood in; the 64-byte FIFO overflows and drops bytes
// unless drained often. Called every 10 ms, burst-reading the FIFO.
void drainBridge() {
  if (!bleReady) return;
  for (int round = 0; round < 8; ++round) {
    uint8_t count;
    if (!readReg(SC16IS750_ADDR, 0x09 << 3, &count, 1) || !count) return;
    if (count > 64) count = 64;
    uint8_t bytes[64];
    // RHR을 한 번에 읽으면 FIFO에서 차례로 꺼내집니다.
    if (!readReg(SC16IS750_ADDR, 0, bytes, count)) return;
    if (!extBleLock()) return;
    for (uint8_t i = 0; i < count; ++i) {
      // CR/LF에서 줄이 끝납니다. 줄바꿈이 빠져 여러 줄이 겹쳤으면,
      // 새 '+'가 시작될 때 앞부분을 먼저 해석합니다.
      // On a new '+' flush the merged previous chunk first.
      // 조각 몇 개는 모아 둬야 겹쳐 복원할 수 있어 120자에서 끊습니다.
      const bool flush = bytes[i] == '\r' || bytes[i] == '\n' ||
                         (bytes[i] == '+' && extBleLineLen >= 120);
      if (flush && extBleLineLen) {
        extBleLine[extBleLineLen] = '\0';
        extBleStoreRxLine(extBleLine);
        handleExtBleLine(extBleLine);
        extBleLineLen = 0;
      }
      if (bytes[i] != '\r' && bytes[i] != '\n') {
        if (extBleLineLen >= sizeof(extBleLine) - 1) {
          // 버퍼가 차면 버리지 말고 지금까지를 해석한 뒤 비웁니다.
          extBleLine[extBleLineLen] = '\0';
          extBleStoreRxLine(extBleLine);
          handleExtBleLine(extBleLine);
          extBleLineLen = 0;
        }
        extBleLine[extBleLineLen++] = char(bytes[i]);
      }
    }
    bleRxBytes += count;
    extBleUnlock();
  }
}
// 텍스트를 모듈 UART로 보냅니다. 실제로 쓴 바이트 수를 sent에 돌려줍니다.
// TX FIFO는 64바이트뿐이라, TXLVL(빈 공간)을 보며 나눠 씁니다.
// 9600 bps에서는 64바이트가 나가는 데 약 67ms 걸리므로 기다림이 필요합니다.
// AT 명령 교환이 진행 중인가 (센서 태스크 전용). 진행 중에는
// BLE 송신 SensorJob을 미루어 AT 글자와 섞이지 않게 합니다.
// Depth of AT exchanges in progress (sensor task only). BLE-send
// SensorJobs defer while one runs, so bytes cannot mix into it.
int extBleTransactionDepth = 0;
bool extBleSendText(const String& text, size_t& sent) {
  ++extBleTransactionDepth;
  sent = 0;
  const uint32_t deadlineMs = millis() + 2000;
  while (sent < text.length()) {
    uint8_t space;
    if (!readReg(SC16IS750_ADDR, 0x08 << 3, &space, 1)) break;  // TXLVL
    if (space == 0) {
      if (int32_t(millis() - deadlineMs) >= 0) break;  // 너무 오래 걸리면 중단
      sensorWaitMs(5);
      continue;
    }
    size_t chunk = text.length() - sent;
    if (chunk > space) chunk = space;
    if (chunk > 64) chunk = 64;  // FIFO 크기를 넘겨 쓰지 않습니다
    if (!writeReg(SC16IS750_ADDR, 0,
                  reinterpret_cast<const uint8_t*>(text.c_str()) + sent, chunk))
      break;
    sent += chunk;
  }
  if (sent && extBleLock()) {
    extBleTxBytes += uint32_t(sent);
    extBleUnlock();
  }
  --extBleTransactionDepth;
  return sent == text.length();
}

// AT 명령 한 줄 보내기. 끝은 CR(\r) 하나만 붙입니다 (매뉴얼 규칙).
bool extBleSendAt(const char* command) {
  String text(command);
  text += '\r';
  size_t sent = 0;
  return extBleSendText(text, sent);
}
void extBleClearReplyFlags() {
  if (extBleLock()) {
    extBleGotOk = extBleGotError = extBleGotReady = extBleGotInfo = false;
    extBleGotDisconnected = false;
    extBleUnlock();
  }
}
// 원하는 응답이 올 때까지 받으며 기다립니다. 시간 초과면 false입니다.
// 부팅이 멈추지 않도록 모든 대기에 시간 제한이 있습니다.
// Wait for a reply with a timeout, so boot never hangs on the module.
constexpr int EXT_WAIT_OK = 0, EXT_WAIT_INFO = 1, EXT_WAIT_READY = 2;
constexpr int EXT_WAIT_DISCONNECTED = 3;
bool extBleWait(int what, uint32_t timeoutMs) {
  ++extBleTransactionDepth;
  const uint32_t startMs = millis();
  bool result = false;
  while (millis() - startMs < timeoutMs) {
    drainBridge();
    const bool done = what == EXT_WAIT_OK ? extBleGotOk
                      : what == EXT_WAIT_INFO ? extBleGotInfo
                      : what == EXT_WAIT_DISCONNECTED ? extBleGotDisconnected
                                                      : extBleGotReady;
    if (done) { result = true; break; }
    if (extBleGotError && what != EXT_WAIT_READY) break;
    // AT 응답을 기다리는 동안에도 AHRS/광학 TX는 계속 돕니다.
    // AHRS and optical TX keep running while waiting for the reply.
    sensorWaitMs(10);
  }
  --extBleTransactionDepth;
  return result;
}
// AT+INFO?로 모듈 이름/역할/상태를 확인합니다.
bool extBleQueryInfo() {
  extBleClearReplyFlags();
  return extBleSendAt("AT+INFO?") && extBleWait(EXT_WAIT_INFO, 700);
}
// 모듈 자동 저장이 꺼져 있으면 역할/이름 변경이 저장되지 않습니다.
// 매뉴얼(7.12/7.18): AUTOSAVE=0이면 설정 명령은 메모리에 저장되지
// 않고, AT+ROLE은 1초 뒤 자동 리셋되므로 그 뒤에 AT+SAVE를 보내도
// 리셋으로 되돌아간 옛 역할이 저장됩니다. 그래서 바꾸기 전에
// AUTOSAVE를 켜 둡니다. 응답 "1"/"0"은 정보 줄이 아니라 텍스트로
// 오므로, 받은 텍스트 버퍼에서 확인합니다.
// With AUTOSAVE off, AT+ROLE resets after 1 s and reverts before a
// later AT+SAVE can store it, so the role never actually changes.
// Turn AUTOSAVE on before changing name/role (manual 7.12/7.18).
bool extBleEnsureAutosave() {
  char before[EXT_BLE_RX_TEXT_MAX + 1];
  size_t beforeLen = 0;
  if (extBleLock()) {
    snprintf(before, sizeof(before), "%s", extBleRxText);
    beforeLen = extBleRxTextLen;
    extBleUnlock();
  } else {
    before[0] = '\0';
  }
  if (!extBleSendAt("AT+AUTOSAVE?")) return false;
  sensorWaitMs(300);
  drainBridge();
  bool enabled = false, answered = false;
  if (extBleLock()) {
    // 새로 받은 부분만 봅니다. / Only look at the newly received tail.
    const char* tail = extBleRxTextLen >= beforeLen
                           ? extBleRxText + beforeLen
                           : extBleRxText;
    for (const char* q = tail; *q; ++q) {
      if (*q == '1' && (q == tail || q[-1] == '\n')) {
        enabled = true;
        answered = true;
      } else if (*q == '0' && (q == tail || q[-1] == '\n')) {
        answered = true;
      }
    }
    extBleUnlock();
  }
  if (!answered) {
    Serial.println("External BLE: no AT+AUTOSAVE? reply; continuing");
    return true;  // 모르면 기존 방식대로 진행합니다
  }
  if (enabled) return true;
  Serial.println("External BLE: AUTOSAVE was off; turning it on so role/name changes are stored");
  extBleClearReplyFlags();
  if (!extBleSendAt("AT+AUTOSAVE=1") || !extBleWait(EXT_WAIT_OK, 700))
    return false;
  extBleWait(EXT_WAIT_READY, 2500);  // 자동 리셋 뒤 +READY
  return extBleQueryInfo();
}
// 원하는 역할/이름을 모듈에 실제로 반영합니다. 부팅 초기 설정과
// 대시보드 역할 변경이 이 함수 하나를 함께 씁니다.
// 이름과 역할이 이미 맞으면 아무것도 바꾸지 않아, 매 부팅 모듈이
// 리셋되는 일이 없습니다. 바꾼 뒤에는 AT+SAVE로 저장합니다
// (모듈이 약 1초 뒤 리셋됩니다).
// 연결 중이면 먼저 AT+DISCONNECT로 끊습니다. 주의: 매뉴얼상 연결
// 중 AT 명령은 모듈의 AT/BYPASS 핀이 High일 때만 먹습니다. 핀이
// Low(BYPASS)면 이 글자는 상대 위성에게 데이터로 가고(상대는 모르는
// 줄이라 무시합니다) 연결이 안 끊길 수 있습니다. 그때는 반영을
// 미루고 false를 돌려줍니다. 실물에서 핀 상태를 확인해야 합니다.
// Apply the desired role/name to the module. Used both at boot and
// for dashboard role changes. Returns true when the module matches.
bool extBleApplyDesiredConfig() {
  if (!ENABLE_EXTERNAL_BLE || !bleReady) return false;
  bool collector;
  char desiredName[9];
  extBleDesiredSnapshot(collector, desiredName, sizeof(desiredName));
  const char desiredRole = collector ? 'C' : 'S';

  bool connected = false;
  extble::ModuleInfo lastInfo;
  if (extBleLock()) {
    connected = extPeerConnected;
    lastInfo = extBleInfo;
    extBleUnlock();
  }
  // 이미 원하는 역할/이름으로 연결 중이면 끊을 이유가 없습니다.
  // Already connected with the desired role/name: nothing to do.
  if (connected && lastInfo.valid && lastInfo.role == desiredRole &&
      strcmp(lastInfo.name, desiredName) == 0) {
    if (extBleLock()) { extBleConfigMatched = true; extBleUnlock(); }
    return true;
  }
  if (connected) {
    Serial.println("External BLE: disconnecting peer before role/name change");
    extBleClearReplyFlags();
    extBleSendAt("AT+DISCONNECT");
    extBleWait(EXT_WAIT_DISCONNECTED, 1500);
    if (extBleLock()) { connected = extPeerConnected; extBleUnlock(); }
    if (connected) {
      Serial.println("External BLE: still connected (AT/BYPASS pin low?); role change postponed");
      return false;
    }
    // 옛 상대 정보는 지웁니다. 역할이 바뀌면 새 상대를 다시 찾습니다.
    if (extBleLock()) {
      extPeerHasFrame = false;
      extPeerHasRssi = false;
      extPeerAddress[0] = '\0';
      extPeerName[0] = '\0';
      extHasCandidate = false;
      extHasLastCandidate = false;
      extScanState = EXT_SCAN_IDLE;
      extBleUnlock();
    }
  }
  // 스캔 중이었으면 멈춥니다. AT 명령과 스캔 결과가 섞이면 안 됩니다.
  bool scanning = false;
  if (extBleLock()) {
    scanning = extScanState == EXT_SCANNING || extScanState == EXT_STOPPING;
    extScanState = EXT_SCAN_IDLE;
    extHasCandidate = false;
    extHasLastCandidate = false;  // 역할/이름이 바뀌면 옛 후보는 버립니다
    extBleUnlock();
  }
  if (scanning) {
    extBleSendAt("AT+STOPSCAN");
    sensorWaitMs(400);  // 스캔 결과 줄이 다 지나갈 때까지 잠깐 기다립니다
    drainBridge();
  }

  if (!extBleQueryInfo()) {
    Serial.println("External BLE: no AT+INFO? reply (wiring/baud?)");
    return false;
  }
  // 바꿀 것이 있을 때만 자동 저장을 확인합니다 (매 부팅 리셋 방지).
  // Only touch AUTOSAVE when something actually has to change.
  {
    extble::ModuleInfo info;
    if (extBleLock()) { info = extBleInfo; extBleUnlock(); }
    const extble::ConfigDecision first =
        extble::decideConfig(info, desiredName, desiredRole);
    if ((first.changeName || first.changeRole) &&
        !extBleEnsureAutosave()) {
      Serial.println("External BLE: could not enable AUTOSAVE; role/name change postponed");
      return false;
    }
  }
  bool scanFilterSent = false;
  // 최대 2바퀴만 돕니다. 그래도 안 맞으면 포기합니다.
  for (int round = 0; round < 2; ++round) {
    extble::ModuleInfo info;
    if (extBleLock()) { info = extBleInfo; extBleUnlock(); }
    const extble::ConfigDecision decision =
        extble::decideConfig(info, desiredName, desiredRole);
    if (!decision.changeName && !decision.changeRole) break;
    bool changed = false;
    // 이름(AT+MANUF)은 Server 역할의 광고 이름입니다 (칩센 매뉴얼 7.34).
    // 역할을 Client로 먼저 바꾸면 광고가 없어 휴대폰 검색에 이름이
    // 안 보이므로, 이름부터 바꾸고 역할은 그다음에 바꿉니다.
    // Set the name before the role: AT+MANUF is the Server advertising
    // name, and a Client does not advertise at all.
    if (decision.changeName) {
      char command[24];
      snprintf(command, sizeof(command), "AT+MANUF=%s", desiredName);
      extBleClearReplyFlags();
      if (extBleSendAt(command) && extBleWait(EXT_WAIT_OK, 700))
        changed = true;
      else
        Serial.println("External BLE: AT+MANUF failed");
    }
    if (decision.changeRole) {
      char command[16];
      snprintf(command, sizeof(command), "AT+ROLE=%c", desiredRole);
      extBleClearReplyFlags();
      if (extBleSendAt(command) && extBleWait(EXT_WAIT_OK, 700)) {
        changed = true;
        extBleWait(EXT_WAIT_READY, 2500);  // 역할 변경 시 모듈 리셋
      } else {
        Serial.println("External BLE: AT+ROLE failed");
      }
      if (!extBleQueryInfo()) return false;
      if (extBleLock()) { info = extBleInfo; extBleUnlock(); }
    }
    if (collector && !scanFilterSent) {
      // 스캔 결과를 MIRA- 이름만으로 줄여 UART가 붐비지 않게 합니다.
      extBleClearReplyFlags();
      extBleSendAt("AT+SF=ON,MIRA-");
      extBleWait(EXT_WAIT_OK, 700);
      scanFilterSent = true;
    }
    if (!changed) break;
    extBleClearReplyFlags();
    if (extBleSendAt("AT+SAVE") && extBleWait(EXT_WAIT_OK, 700))
      extBleWait(EXT_WAIT_READY, 2500);  // 저장 후 모듈 리셋
    if (!extBleQueryInfo()) return false;
  }
  if (collector && !scanFilterSent) {
    // 설정이 이미 맞아도 스캔 필터는 한 번 겁니다 (저장 불필요).
    extBleClearReplyFlags();
    extBleSendAt("AT+SF=ON,MIRA-");
    extBleWait(EXT_WAIT_OK, 700);
  }
  if (!collector) {
    // 서브 위성(Server)는 Normal 광고여야 이름이 검색에 뜹니다.
    // 단, 대시보드 끊기 버튼으로 광고를 끈 상태(extBleAdvOff)면
    // 설정 반영 때 광고를 다시 켜지 않고 꺼진 채로 둡니다.
    // (연결 버튼을 누르면 extBleTick이 AT+ADVON으로 다시 켭니다.)
    // Server advertises in Normal type, unless the dashboard
    // disconnect button turned advertising off on purpose.
    bool advOff = false;
    if (extBleLock()) { advOff = extBleAdvOff; extBleUnlock(); }
    if (advOff) {
      extBleClearReplyFlags();
      extBleSendAt("AT+ADVOFF");  // 실물 미확인: 광고 끄기 명령
      extBleWait(EXT_WAIT_OK, 700);
      if (extBleLock()) { extBleAdvOffApplied = true; extBleUnlock(); }
    } else {
      extBleClearReplyFlags();
      extBleSendAt("AT+ADVTYPE=N");
      extBleWait(EXT_WAIT_OK, 700);
      extBleClearReplyFlags();
      extBleSendAt("AT+ADVON");
      extBleWait(EXT_WAIT_OK, 700);
    }
    extBleQueryInfo();
  }
  extble::ModuleInfo info;
  if (extBleLock()) {
    info = extBleInfo;
    // 메인 위성은 바로 스캔을 다시 시작합니다 (extBleTick이 맡습니다).
    extScanState = EXT_SCAN_IDLE;
    extNextScanMs = millis();
    extBleUnlock();
  }
  Serial.printf("External BLE module: name=%s role=%c state=%s address=%s (desired %s/%c, %s)\n",
                info.name, info.role ? info.role : '?', info.state,
                info.address, desiredName, desiredRole,
                extble::roleWord(collector));
  const bool matched =
      strcmp(info.name, desiredName) == 0 && info.role == desiredRole;
  if (extBleLock()) { extBleConfigMatched = matched; extBleUnlock(); }
  if (!matched)
    Serial.println("External BLE: name/role still differ from desired");
  // Client는 광고하지 않아 휴대폰 검색에 안 뜹니다. 검색에 보이는
  // CHIPSEN은 아직 Server 기본 이름인 다른 모듈입니다.
  // A Client never advertises; a CHIPSEN in phone search is another
  // module still in Server role with the factory name.
  if (desiredRole == 'C')
    Serial.println("External BLE: Client role, this satellite does not advertise (phone search shows the Server peer only)");
  return matched;
}

// 부팅 초기 설정. 실패해도 부팅은 계속됩니다. 모듈이 응답했는데도
// 이름/역할이 안 맞으면 포기하지 않고 샘플러가 계속 다시 반영합니다.
// 예전에는 여기서 포기해서, 모듈이 반대 역할로 남은 위성은 스캔도
// 광고도 하지 않아 양쪽 대시보드 상대 목록이 모두 비었습니다.
// Boot setup wrapper: if the module answered but its name/role do
// not match, the sampler keeps re-applying instead of giving up.
// Giving up left the module in the wrong role: it neither scanned
// nor advertised, so both dashboards showed an empty peer list.
void extBleInitModule() {
  if (!ENABLE_EXTERNAL_BLE || !bleReady || extBleInitDone) return;
  if (extPeerConnected) {  // 이미 연결됨: AT를 보내면 상대에게 갑니다
    extBleInitDone = true;
    return;
  }
  ++extBleInitAttempts;
  const bool matched = extBleApplyDesiredConfig();
  bool answered = false;
  if (extBleLock()) { answered = extBleModuleReady; extBleUnlock(); }
  if (answered) {
    extBleInitDone = true;
    if (extBleLock()) {
      // 안 맞으면 반영 대기로 넘겨 샘플러가 계속 다시 시도합니다.
      extBleApplyPending = !matched;
      extBleApplyAttempts = 0;
      extBleNextApplyMs = millis() + 15000;
      extBleUnlock();
    }
  } else {
    extBleNextInitMs = millis() + 10000;
  }
}
// 샘플러가 200ms마다 부르는 외장 BLE 주기 작업입니다.
// 연결 중이면 1초마다 내 측정값을 MIRA1 한 줄로 보냅니다 (내 이름 포함).
// 수집자는 미연결 때 계속 스캔해 상대 이름·주소·신호 세기를 갱신하고,
// 대시보드 연결 버튼(connect_requested)이 켜졌을 때만 연결합니다.
// 끊기 버튼을 누르면 여기서 AT+DISCONNECT를 시도합니다. 주의: 연결 중
// AT 명령은 모듈 AT/BYPASS 핀이 High일 때만 먹습니다. 핀이 Low면
// 글자가 상대에게 데이터로 가서 연결이 안 끊길 수 있습니다 (실물 확인 필요).
// Periodic work: 1 s peer frame; collector scans for name/RSSI and
// connects only on dashboard request; disconnect is attempted here.
uint32_t extBleLastTxMs = 0, extBleTxSeq = 0;
void extBleTick(JsonDocument& doc) {
  if (!ENABLE_EXTERNAL_BLE) return;
  // 안전모드: 스캔/연결/프레임 송신을 모두 멈춥니다.
  // Safe mode: no scanning, connecting or peer frames.
  if (safeMode.load()) return;
  uint32_t now = millis();
  if (!bleReady) {
    // 브리지가 늦게 준비되면 여기서 초기화를 이어서 합니다.
    if (sensorBusReady && now >= extBleNextInitMs) {
      extBleNextInitMs = now + 10000;
      if (extBleEnsureReady()) extBleInitModule();
    }
    return;
  }
  // 상태 복사본으로 판단하고, 송신은 잠금 밖에서 합니다.
  bool connected, moduleReady, hasCandidate, hasFrame;
  bool collector, applyPending, connectRequested;
  bool disconnectPending, advOnPending, advOff, advOffApplied;
  char desiredName[9];
  uint32_t nextApplyMs;
  ExtBleScanState scanState;
  uint32_t scanStartMs, stopStartMs, connectStartMs, nextScanMs, frameMs;
  extble::ScanHit candidate;
  if (!extBleLock()) return;
  connected = extPeerConnected;
  moduleReady = extBleModuleReady;
  collector = extBleCollector;
  applyPending = extBleApplyPending;
  nextApplyMs = extBleNextApplyMs;
  hasCandidate = extHasCandidate;
  candidate = extCandidate;
  scanState = extScanState;
  scanStartMs = extScanStartMs;
  stopStartMs = extStopStartMs;
  connectStartMs = extConnectStartMs;
  nextScanMs = extNextScanMs;
  hasFrame = extPeerHasFrame;
  frameMs = extPeerFrameMs;
  connectRequested = extBleConnectRequested;
  disconnectPending = extBleDisconnectPending;
  advOnPending = extBleAdvOnPending;
  advOff = extBleAdvOff;
  advOffApplied = extBleAdvOffApplied;
  snprintf(desiredName, sizeof(desiredName), "%s", extBleDesiredName);
  extBleUnlock();

  // 역할/이름 반영. HTTP 핸들러가 아니라 샘플러가 맡아야 AT 명령이
  // 스캔/프레임 송신과 섞이지 않습니다. 맞을 때까지 포기하지 않고
  // 다시 시도합니다 (처음 3번은 10초 간격, 그 뒤는 30초 간격).
  // 예전에는 3번 실패하면 포기해서 모듈이 반대 역할로 남았고, 그
  // 위성은 스캔도 광고도 하지 않아 상대 목록이 양쪽 다 비었습니다.
  // Apply role/name here in the sampler so AT commands never mix
  // with scanning or peer frames. Retry until it matches (10 s
  // apart, then 30 s): giving up after 3 tries left the module in
  // the wrong role, neither scanning nor advertising.
  if (applyPending && now >= nextApplyMs) {
    const bool matched = extBleApplyDesiredConfig();
    if (extBleLock()) {
      if (matched) {
        extBleApplyPending = false;
        extBleApplyAttempts = 0;
      } else {
        ++extBleApplyAttempts;
        extBleNextApplyMs = millis() + (extBleApplyAttempts < 3 ? 10000 : 30000);
        if (extBleApplyAttempts == 3)
          Serial.println("External BLE: config still not applied after 3 tries; will keep retrying every 30 s");
      }
      extBleUnlock();
    }
    return;  // 상태가 바뀌었으니 다음 틱부터 새 역할로 동작합니다
  }

  // 대시보드 끊기 버튼 처리. AT 명령은 HTTP 핸들러가 아니라 여기서
  // 보내야 스캔/프레임 송신과 섞이지 않습니다.
  // Dashboard disconnect: send the AT commands here in the sampler.
  if (disconnectPending) {
    if (extBleLock()) { extBleDisconnectPending = false; extBleUnlock(); }
    if (connected) {
      Serial.println("External BLE: disconnect requested from dashboard");
      extBleClearReplyFlags();
      extBleSendAt("AT+DISCONNECT");
      extBleWait(EXT_WAIT_DISCONNECTED, 1500);
      if (extBleLock()) { connected = extPeerConnected; extBleUnlock(); }
      if (connected)
        Serial.println("External BLE: still connected after AT+DISCONNECT (AT/BYPASS pin low?); press disconnect again to retry");
    }
    // 서브 위성은 들어오는 연결을 막을 수 없어서, 끊기 버튼을 누르면
    // 광고까지 끕니다 (AT+ADVOFF, 실물 미확인). 연결이 아직 안 끊겼으면
    // 아래 advOff 처리에서 끊긴 뒤에 광고를 끕니다.
    // A Server cannot refuse incoming connections, so disconnect
    // also turns advertising off (AT+ADVOFF, unverified on hardware).
    if (!collector && advOff && !connected) {
      extBleClearReplyFlags();
      extBleSendAt("AT+ADVOFF");
      extBleWait(EXT_WAIT_OK, 700);
      if (extBleLock()) { extBleAdvOffApplied = true; extBleUnlock(); }
      advOffApplied = true;
    }
    return;  // 다음 틱부터 새 상태로 동작합니다
  }
  // 광고 끄기가 아직 안 됐으면(연결이 늦게 끊긴 경우) 지금 끕니다.
  if (!collector && advOff && !advOffApplied && !connected && moduleReady) {
    extBleClearReplyFlags();
    extBleSendAt("AT+ADVOFF");
    extBleWait(EXT_WAIT_OK, 700);
    if (extBleLock()) { extBleAdvOffApplied = true; extBleUnlock(); }
    return;
  }
  // 서브 위성 연결 버튼: 꺼 둔 광고를 다시 켭니다.
  // Server connect button: turn advertising back on.
  if (advOnPending) {
    if (extBleLock()) { extBleAdvOnPending = false; extBleUnlock(); }
    if (!collector && !connected) {
      extBleClearReplyFlags();
      extBleSendAt("AT+ADVTYPE=N");
      extBleWait(EXT_WAIT_OK, 700);
      extBleClearReplyFlags();
      extBleSendAt("AT+ADVON");
      extBleWait(EXT_WAIT_OK, 700);
    }
    return;
  }

  if (!extBleInitDone && extBleInitAttempts < 3 && now >= extBleNextInitMs &&
      !connected) {
    extBleInitModule();
    now = millis();
  }

  // 연결 핀 보조 판정: 비트/극성을 실물로 확인한 뒤에만 씁니다.
  if (BLE_CONNECTION_POLARITY_VERIFIED) {
    bool pinHigh;
    if (extBleReadConnectedPin(pinHigh)) {
      const bool pinConnected = pinHigh == BLE_CONNECTED_ACTIVE_HIGH;
      if (pinConnected && !connected) {
        if (extBleLock()) {
          extPeerConnected = true;
          extBleSetState("connected");
          extBleUnlock();
        }
        connected = true;
      } else if (!pinConnected && connected && hasFrame &&
                 now - frameMs > 3000) {
        connected = false;  // 아래 침묵 판정과 같은 처리로 넘어갑니다
        frameMs = now - 10001;
      }
    }
  }
  // 프레임을 받던 상대가 10초 넘게 조용하면 연결이 끊긴 것으로 봅니다.
  if (connected && hasFrame && now - frameMs > 10000) {
    if (extBleLock()) {
      extPeerConnected = false;
      extScanState = EXT_SCAN_IDLE;
      extNextScanMs = now + 2000;
      extBleSetState("disconnected");
      extBleUnlock();
    }
    connected = false;
    scanState = EXT_SCAN_IDLE;
    nextScanMs = now + 2000;
    Serial.println("External BLE: peer silent for 10 s, treating as disconnected");
  }

  if (connected) {
    if (now - extBleLastTxMs < 1000) return;
    extBleLastTxMs = now;
    extble::PeerFrame out;
    out.sequence = ++extBleTxSeq;
    if (!doc["environment"]["temperature_c"].isNull()) {
      out.hasTemperature = true;
      out.temperatureC = doc["environment"]["temperature_c"].as<float>();
    }
    if (!doc["environment"]["humidity_pct"].isNull()) {
      out.hasHumidity = true;
      out.humidityPct = doc["environment"]["humidity_pct"].as<float>();
    }
    if (!doc["environment"]["pressure_hpa"].isNull()) {
      out.hasPressure = true;
      out.pressureHpa = doc["environment"]["pressure_hpa"].as<float>();
    }
    if (!doc["power"]["battery_v"].isNull()) {
      out.hasBattery = true;
      out.batteryV = doc["power"]["battery_v"].as<float>();
    }
    if (!doc["front_distance_mm"].isNull()) {
      out.hasDistance = true;
      out.distanceMm = doc["front_distance_mm"].as<int>();
    }
    const auto rgb = doc["color"]["preview_rgb"].as<JsonArrayConst>();
    if (rgb.size() == 3) {
      out.hasRgb = true;
      for (int i = 0; i < 3; ++i) out.rgb[i] = rgb[i].as<int>();
    }
    out.cameraReady = cameraReady;
    // 맨 끝 칸에 내 위성 이름을 넣습니다. 상대 대시보드가 이 이름으로
    // 위성 ID를 표시합니다. / Trailing field: my satellite name.
    snprintf(out.name, sizeof(out.name), "%s", desiredName);
    char line[112];
    if (extble::formatPeerFrame(line, sizeof(line), out) > 0) {
      size_t sent = 0;
      extBleSendText(String(line), sent);  // BYPASS로 상대에게 갑니다
    }
    return;
  }

  // 메인 위성만 상대를 찾습니다. 서브 위성(Server)는 광고하며 기다립니다.
  // 스캔은 연결 요청과 상관없이 계속합니다. 상대 이름·주소·신호 세기를
  // 갱신해서 대시보드 거리 측정에 쓰기 위해서입니다.
  // Scanning always runs (name/address/RSSI for distance display);
  // only the actual connect step waits for the dashboard button.
  if (!collector || !moduleReady) return;
  if (scanState == EXT_SCAN_IDLE && now >= nextScanMs) {
    if (extBleLock()) {
      extHasCandidate = false;
      extScanState = EXT_SCANNING;
      extScanStartMs = now;
      extBleUnlock();
    }
    if (!extBleSendAt("AT+STARTSCAN") && extBleLock()) {
      extScanState = EXT_SCAN_IDLE;
      extNextScanMs = now + 5000;
      extBleUnlock();
    }
  } else if (scanState == EXT_SCANNING && now - scanStartMs >= 3000) {
    if (extBleLock()) {
      extScanState = EXT_STOPPING;
      extStopStartMs = now;
      extBleUnlock();
    }
    extBleSendAt("AT+STOPSCAN");
  } else if (scanState == EXT_STOPPING && now - stopStartMs >= 400) {
    if (hasCandidate && connectRequested) {
      // 연결 버튼이 켜졌을 때만 후보에 연결합니다. 끊기거나 실패해도
      // connect_requested가 true인 동안은 다음 스캔에서 다시 시도합니다.
      char command[32];
      snprintf(command, sizeof(command), "AT+CONMAC=%s", candidate.mac12);
      if (extBleLock()) {
        extScanState = EXT_CONNECTING;
        extConnectStartMs = now;
        extBleUnlock();
      }
      Serial.printf("External BLE: connecting to %s (%s, RSSI %d)\n",
                    candidate.name, candidate.mac12, candidate.rssi);
      extBleSendAt(command);
    } else if (extBleLock()) {
      extScanState = EXT_SCAN_IDLE;
      // 후보를 봤으면 신호 세기 그래프가 이어지게 1초 뒤 다시 스캔하고,
      // 못 찾았으면 3초 뒤 다시 스캔합니다 (3초 스캔 + 짧은 대기).
      extNextScanMs = now + (hasCandidate ? 1000 : 3000);
      extBleUnlock();
    }
  } else if (scanState == EXT_CONNECTING && now - connectStartMs >= 8000) {
    if (extBleLock()) {
      extScanState = EXT_SCAN_IDLE;
      extHasCandidate = false;
      extNextScanMs = now + 5000;
      extBleSetState("stopped");
      extBleUnlock();
    }
  }
}

// raw 텔레메트리 123~147번 칸에 들어갈 값을 doc에 채웁니다.
// 키 이름(satellite_ble/peers)은 기존 순서표와 맞추기 위해 그대로 두고,
// 실제 값은 외장 모듈 기준입니다. 상대는 1대만 연결되므로 2번 슬롯
// (137~147)은 비어 있습니다.
// Fill raw fields 123-147 from the external module (peer slot 1 only).
// 연결 전이라도 최근(15초 이내) 스캔 후보가 있으면 peers[0]에 이름·
// 주소·신호 세기를 채웁니다. peer_count는 연결됐을 때만 1입니다.
// 이름은 JSON에만 있고 raw T줄 152칸 순서·개수는 그대로입니다.
// Before connecting, a fresh (<=15 s) scan candidate still fills
// peers[0] name/address/RSSI; peer_count stays 0 until connected.
void appendExtBleTelemetry(JsonDocument& doc) {
  bool moduleReady, connected, hasRssi, hasFrame, hasCandidate;
  bool collector = BLE_COLLECT_PEERS;  // 잠금 실패 시 기본값
  int rssi;
  uint32_t frameMs, candidateMs;
  char address[18], peerName[17];
  extble::PeerFrame frame;
  extble::ScanHit candidate;
  if (extBleLock()) {
    moduleReady = extBleModuleReady;
    connected = extPeerConnected;
    collector = extBleCollector;
    hasRssi = extPeerHasRssi;
    rssi = extPeerRssi;
    hasFrame = extPeerHasFrame;
    frame = extPeerFrame;
    frameMs = extPeerFrameMs;
    snprintf(address, sizeof(address), "%s", extPeerAddress);
    snprintf(peerName, sizeof(peerName), "%s", extPeerName);
    hasCandidate = extHasLastCandidate;
    candidate = extLastCandidate;
    candidateMs = extLastCandidateMs;
    extBleUnlock();
  } else {
    moduleReady = connected = hasRssi = hasFrame = hasCandidate = false;
    rssi = 0;
    frameMs = candidateMs = 0;
    address[0] = peerName[0] = '\0';
  }
  auto ble = doc["satellite_ble"].to<JsonObject>();
  ble["enabled"] = bleReady && moduleReady;  // 123: 외장 모듈 ready
  ble["collector"] = collector;              // 124: 메인 위성(수집자) 여부
  ble["peer_count"] = connected ? 1 : 0;     // 125: 연결된 상대 수
  auto peers = ble["peers"].to<JsonArray>();
  const bool freshCandidate =
      hasCandidate && millis() - candidateMs <= 15000;
  if (!connected && !hasFrame && !freshCandidate) return;
  auto peer = peers.add<JsonObject>();
  // 상대 이름: 프레임으로 받은 이름이 가장 정확하고, 없으면 스캔 후보
  // 이름, 그래도 없으면 연결할 때 기록한 이름을 씁니다.
  const char* shownName = "";
  if (hasFrame && frame.name[0]) shownName = frame.name;
  else if (!connected && hasCandidate) shownName = candidate.name;
  else if (peerName[0]) shownName = peerName;
  else if (hasCandidate) shownName = candidate.name;
  if (shownName[0]) peer["name"] = String(shownName);
  // 주소: 연결 중이면 연결 알림 주소, 아니면 최근 후보 주소를
  // 콜론 모양으로 바꿔 보여줍니다.
  char candidateAddress[18] = "";
  if (hasCandidate)
    extble::formatMacAddress(candidate.mac12, candidateAddress,
                             sizeof(candidateAddress));
  if (!connected && candidateAddress[0])
    peer["address"] = String(candidateAddress);
  else if (address[0])
    peer["address"] = String(address);
  else if (candidateAddress[0])
    peer["address"] = String(candidateAddress);
  // 신호 세기: 최근 스캔값이 우선입니다. 연결 중에는 스캔을 안 하므로
  // 연결 직전 스캔값이 그대로 남습니다 (연결 중 갱신 안 됨).
  if (hasCandidate)
    peer["rssi_at_scan"] = candidate.rssi;  // 126
  else if (hasRssi)
    peer["rssi_at_scan"] = rssi;  // 126 (Server는 모름: 빈 칸)
  if (!hasFrame) return;
  peer["age_ms"] = millis() - frameMs;       // 127: 데이터 나이
  auto data = peer["telemetry"].to<JsonObject>();
  if (frame.hasTemperature) data["temperature_c"] = frame.temperatureC;
  if (frame.hasHumidity) data["humidity_pct"] = frame.humidityPct;
  if (frame.hasPressure) data["pressure_hpa"] = frame.pressureHpa;
  if (frame.hasBattery) data["battery_v"] = frame.batteryV;
  if (frame.hasDistance) data["distance_mm"] = frame.distanceMm;
  if (frame.hasRgb) {
    auto rgb = data["rgb"].to<JsonArray>();
    for (int i = 0; i < 3; ++i) rgb.add(frame.rgb[i]);
  }
  data["camera_ready"] = frame.cameraReady;
}

void beginQueuedWhiteCalibration() {
  xSemaphoreTake(snapshotMutex, portMAX_DELAY);
  const uint32_t requested = whiteRequestId;
  xSemaphoreGive(snapshotMutex);
  if (requested == activeWhiteRequest) return;
  activeWhiteRequest = requested;
  measurementChipId = 0;
  whiteSamples = WhiteSamples{};
  whiteStatus = "measuring";
  whiteMeasuring.store(true);
}

void appendWhiteCalibration(JsonObject calibration) {
  calibration["status"] = whiteStatus;
  calibration["request_id"] = activeWhiteRequest;
  calibration["collected"] = whiteSamples.count;
  calibration["target"] = WHITE_SAMPLE_COUNT;
  calibration["stored"] = storedWhite.chipId != 0;
  calibration["applied"] = hasStoredWhite();
  if (storedWhite.chipId) {
    auto values = calibration["white_rgb"].to<JsonArray>();
    for (const auto channel : storedWhite.rgb) values.add(channel);
  }
}


// =====================================================================
// Raw 텔레메트리 / Raw telemetry (숫자만, JSON 아님)
// ---------------------------------------------------------------------
// 규칙은 딱 세 가지입니다. / Only three rules:
//   1) 값은 정해진 순서대로 콤마(,)로 이어 보냅니다. 이름은 안 보냅니다.
//   2) 값이 없으면(센서 없음/실패) 그 칸을 비웁니다. 예: 1.5,,3.2
//      칸 수는 항상 같으므로 순서가 밀리지 않습니다.
//   3) 첫 칸은 패킷 종류입니다. T=전체 텔레메트리, A=빠른 자세.
// 순서표와 샘플은 mira-lv1-raw-protocol.md 를 보세요.
// 명령(보정, VLOP, LED, RTC, 사진)은 기존 HTTP+JSON 그대로입니다.
// =====================================================================
std::atomic<bool> builtinLedOn{false};  // ESP32 내장 LED 상태

// 안전모드 중 명령 거부 도우미: 켜져 있으면 409를 보내고 true.
// Reject a command while safe mode is on (409 {"error":"safe_mode"}).
bool rejectIfSafeMode() {
  if (!safeMode.load()) return false;
  http.send(409, "application/json", "{\"error\":\"safe_mode\"}");
  return true;
}

// 안전모드 켜기/끄기. 켜면 모든 LED를 끄고(상태 LED 빨간 이중
// 깜빡임만 남김) LED 테스트/미리보기/광학 송신을 중단합니다.
// AHRS 융합·카메라 촬영(409)·외장 BLE·ToF·컬러센서도 비활성이
// 되고, 샘플은 최소 정보(온도/지자기/전력/CdS/RTC 등)만 2초마다
// 보냅니다 (takeSample의 안전모드 부분 참고).
// 끄면 LED_CTL과 내장 LED를 켜기 전 상태로 되돌리고, RGB LED와
// 상태 LED는 다음 샘플에서 평소대로 다시 그려집니다.
// Enter/leave safe mode. Entering darkens every LED (only the red
// status double-blink remains), stops LED test/preview/TX, and
// disables AHRS fusion, camera capture (409), external BLE, ToF
// and the colour sensor; samples carry minimal telemetry only.
// Leaving restores LED_CTL + built-in LED; RGB and status LEDs
// resume on the next sample (AUTO colour-follow or MANUAL colour).
void setSafeMode(bool enabled) {
  if (enabled == safeMode.load()) return;  // 이미 그 상태: 저장값 덮지 않음
  if (enabled) {
    // 되돌릴 수 있게 지금 LED 상태를 먼저 기억합니다.
    safeSavedLedCtlOn.store(ledCtlOn.load());
    safeSavedBuiltinLedOn.store(builtinLedOn.load());
    safeMode.store(true);  // 먼저 켜서 다른 작업이 멈추게 합니다
    txStopRequested.store(true);       // 광학 송신 중단 stop TX
    ledTestRequested.store(0);         // LED 테스트 취소
    previewLedWhiteUntil.store(0);     // 흰색 미리보기 취소
    setLedCtl(false);                  // 색센서 조명 끄기
    digitalWrite(BUILTIN_LED_PIN,      // ESP32 내장 LED 끄기
                 BUILTIN_LED_ACTIVE_HIGH ? LOW : HIGH);
    builtinLedOn.store(false);
    // RGB D7/D8 끄기와 빨간 이중 깜빡임 시작은 I2C라 센서 태스크에
    // 맡깁니다. 맡기기에 실패해도 다음 안전모드 샘플이 RGB를 끄고
    // 패턴은 센서 태스크가 계속 그립니다.
    // Darkening RGB + starting the blink is I2C work, so the sensor
    // task does it via a job. If the job cannot run, the next safe
    // sample still darkens RGB and the task keeps the pattern.
    SensorJob job;
    job.type = SENSOR_JOB_SAFE_ENTER;
    runSensorJob(job);
    Serial.println("Safe mode ON (red status LED double-blink)");
  } else {
    safeMode.store(false);
    safeStatusLedState.store(-1);  // 상태 LED는 샘플러가 다시 그림
    setLedCtl(safeSavedLedCtlOn.load());
    const bool builtin = safeSavedBuiltinLedOn.load();
    digitalWrite(BUILTIN_LED_PIN,
                 (builtin == BUILTIN_LED_ACTIVE_HIGH) ? HIGH : LOW);
    builtinLedOn.store(builtin);
    Serial.println("Safe mode OFF");
  }
}

// POST /api/v1/system/safe-mode {"enabled":true|false}
// 대시보드 세션이 필요합니다. 응답 {"ok":true,"safe_mode":bool}.
// 잘못된 본문이면 400입니다. 재부팅하면 항상 꺼진 상태로 시작합니다.
void handleSafeMode() {
  if (!authorizeDashboard(http)) return;
  JsonDocument body;
  if (!http.hasArg("plain") || !http.arg("plain").length() ||
      deserializeJson(body, http.arg("plain")) != DeserializationError::Ok ||
      !body["enabled"].is<bool>()) {
    http.send(400, "application/json",
              "{\"ok\":false,\"error\":\"invalid_safe_mode\"}");
    return;
  }
  const bool enabled = body["enabled"].as<bool>();
  setSafeMode(enabled);
  http.send(200, "application/json",
            String("{\"ok\":true,\"safe_mode\":") +
                (enabled ? "true" : "false") + "}");
}

// 값 하나를 콤마와 함께 붙입니다. decimals<0이면 정수, 아니면 소수점 자리.
// Append one value. Missing (null) values become an empty field.
void rawAdd(String& s, JsonVariantConst v, int decimals) {
  s += ',';
  if (v.isNull()) return;
  if (v.is<bool>()) { s += v.as<bool>() ? '1' : '0'; return; }
  char buf[32];
  if (decimals < 0) snprintf(buf, sizeof(buf), "%ld", (long)v.as<long>());
  else snprintf(buf, sizeof(buf), "%.*f", decimals, v.as<double>());
  s += buf;
}
// 상태 문자열을 숫자 코드로 바꿉니다. 모르는 값/없음은 빈 칸입니다.
// Turn a status string into a small numeric code (empty if unknown).
void rawCode(String& s, int code) {
  s += ',';
  if (code >= 0) s += code;
}
int codeFromList(JsonVariantConst v, const char* const* names, int count) {
  if (!v.is<const char*>()) return -1;
  const char* text = v.as<const char*>();
  for (int i = 0; i < count; ++i) if (strcmp(text, names[i]) == 0) return i;
  return -1;
}
int rtcStatusCode(JsonVariantConst v) {
  static const char* const k[] = {"ok", "read_failed", "clock_needs_setting", "invalid_time"};
  return codeFromList(v, k, 4);
}
int inaTypeCode(JsonVariantConst v) {
  if (!v.is<const char*>()) return -1;
  const char* t = v.as<const char*>();
  if (strcmp(t, "INA219") == 0) return 219;
  if (strcmp(t, "INA226") == 0) return 226;
  return 0;  // unknown / 모름
}
int colorNameCode(JsonVariantConst v) {
  static const char* const k[] = {"dark", "white", "red", "orange", "yellow",
                                  "green", "cyan", "blue", "purple", "pink", "manual"};
  return codeFromList(v, k, 11);
}
int tcsStatusCode(JsonVariantConst v) {
  static const char* const k[] = {"ok", "tx_paused", "rgb_blank_failed", "optical_busy",
                                  "led_test", "saturated", "warming_up", "no_ack",
                                  "read_failed", "conversion_timeout", "wrong_device",
                                  "init_failed", "disabled"};  // 12 = 안전모드 비활성
  return codeFromList(v, k, 13);
}
int rgbLedCode(JsonVariantConst v) {
  static const char* const k[] = {"applied", "manual", "tx", "test", "white_preview",
                                  "off_dark", "off_invalid_sample", "disabled",
                                  "driver_unavailable", "write_failed", "busy"};
  return codeFromList(v, k, 11);
}
int rgbModeCode(JsonVariantConst v) {
  static const char* const k[] = {"auto", "manual", "tx"};
  return codeFromList(v, k, 3);
}
int onOffCode(JsonVariantConst v) {
  static const char* const k[] = {"off", "on"};
  return codeFromList(v, k, 2);
}
int txResultCode(JsonVariantConst v) {
  // txResultName()의 반환값과 순서를 맞추세요. Keep in sync with txResultName().
  static const char* const k[] = {"idle", "running", "completed", "stopped", "error"};
  const int code = codeFromList(v, k, 5);
  return code >= 0 ? code : (v.is<const char*>() ? 9 : -1);
}
int distanceCode(JsonVariantConst v) {
  static const char* const k[] = {"ok", "out_of_range", "no_ack", "read_failed", "disabled"};
  return codeFromList(v, k, 5);
}
int whiteStatusCode(JsonVariantConst v) {
  static const char* const k[] = {"idle", "measuring", "saved", "saturated",
                                  "sensor_error", "led_blank_failed", "storage_error"};
  const int code = codeFromList(v, k, 7);
  return code >= 0 ? code : (v.is<const char*>() ? 9 : -1);
}
int cameraModelCode(JsonVariantConst v) {
  if (!v.is<const char*>()) return -1;
  const char* t = v.as<const char*>();
  if (strstr(t, "2640")) return 2640;
  if (strstr(t, "3660")) return 3660;
  return 0;
}
int busStatusCode(JsonVariantConst v) {
  static const char* const k[] = {"ok", "disabled", "wire_begin_failed", "bus_lines_low",
                                  "scan_timeout", "scan_error", "no_ack", "not_started"};
  const int code = codeFromList(v, k, 8);
  return code >= 0 ? code : (v.is<const char*>() ? 9 : -1);
}
int imuStatusCode(JsonVariantConst v) {
  static const char* const k[] = {"ok", "not_started", "no_ack", "wrong_id",
                                  "init_failed", "read_failed"};
  const int code = codeFromList(v, k, 6);
  return code >= 0 ? code : (v.is<const char*>() ? 9 : -1);
}


// 전체 텔레메트리 한 줄 만들기 / Build one full-telemetry line.
// 칸 순서는 mira-lv1-raw-protocol.md 순서표와 똑같습니다. 바꾸면 문서도 바꾸세요!
String buildRawTelemetry(JsonDocument& doc) {
  String s = "T";  // 1: packet type / 패킷 종류
  rawAdd(s, doc["sequence"], -1);  // 2: 순번 Sequence
  rawAdd(s, doc["uptime_ms"], -1);  // 3: 부팅 후 시간 Uptime
  rawAdd(s, doc["environment"]["temperature_c"], 2);  // 4: 온도 Temperature
  rawAdd(s, doc["environment"]["humidity_pct"], 2);  // 5: 습도 Humidity
  rawAdd(s, doc["environment"]["pressure_hpa"], 2);  // 6: 기압 Pressure
  rawAdd(s, doc["imu"]["accel_g"][0], 4);  // 7: 가속도 X Accel X (원값 raw)
  rawAdd(s, doc["imu"]["accel_g"][1], 4);  // 8: 가속도 Y Accel Y (원값 raw)
  rawAdd(s, doc["imu"]["accel_g"][2], 4);  // 9: 가속도 Z Accel Z (원값 raw)
  rawAdd(s, doc["imu"]["gyro_dps"][0], 3);  // 10: 자이로 X Gyro X (원값 raw)
  rawAdd(s, doc["imu"]["gyro_dps"][1], 3);  // 11: 자이로 Y Gyro Y (원값 raw)
  rawAdd(s, doc["imu"]["gyro_dps"][2], 3);  // 12: 자이로 Z Gyro Z (원값 raw)
  rawAdd(s, doc["imu"]["gyro_dps_corr"][0], 3);  // 13: 자이로 X 보정 Gyro X corrected
  rawAdd(s, doc["imu"]["gyro_dps_corr"][1], 3);  // 14: 자이로 Y 보정 Gyro Y corrected
  rawAdd(s, doc["imu"]["gyro_dps_corr"][2], 3);  // 15: 자이로 Z 보정 Gyro Z corrected
  rawAdd(s, doc["imu"]["mag_counts"][0], -1);  // 16: 자력 X Mag X (원값 raw)
  rawAdd(s, doc["imu"]["mag_counts"][1], -1);  // 17: 자력 Y Mag Y (원값 raw)
  rawAdd(s, doc["imu"]["mag_counts"][2], -1);  // 18: 자력 Z Mag Z (원값 raw)
  rawAdd(s, doc["imu"]["accel_g_corr"][0], 4);  // 19: 가속도 X 보정 Accel X corrected
  rawAdd(s, doc["imu"]["accel_g_corr"][1], 4);  // 20: 가속도 Y 보정 Accel Y corrected
  rawAdd(s, doc["imu"]["accel_g_corr"][2], 4);  // 21: 가속도 Z 보정 Accel Z corrected
  rawAdd(s, doc["imu"]["mag_ut_corr"][0], 2);  // 22: 자력 X 보정 Mag X corrected
  rawAdd(s, doc["imu"]["mag_ut_corr"][1], 2);  // 23: 자력 Y 보정 Mag Y corrected
  rawAdd(s, doc["imu"]["mag_ut_corr"][2], 2);  // 24: 자력 Z 보정 Mag Z corrected
  rawAdd(s, doc["imu"]["quat_xyzw"][0], 6);  // 25: 쿼터니언 x Quaternion x
  rawAdd(s, doc["imu"]["quat_xyzw"][1], 6);  // 26: 쿼터니언 y Quaternion y
  rawAdd(s, doc["imu"]["quat_xyzw"][2], 6);  // 27: 쿼터니언 z Quaternion z
  rawAdd(s, doc["imu"]["quat_xyzw"][3], 6);  // 28: 쿼터니언 w Quaternion w
  rawAdd(s, doc["imu"]["temp_c"], 2);  // 29: IMU 칩 온도 IMU temperature
  rawAdd(s, doc["imu"]["ahrs"]["ready"], -1);  // 30: 자세 준비 AHRS ready
  rawAdd(s, doc["imu"]["ahrs"]["still"], -1);  // 31: 정지 상태 Still
  rawAdd(s, doc["imu"]["ahrs"]["fusion_rate_hz"], 1);  // 32: 융합 속도 Fusion rate
  rawAdd(s, doc["imu"]["ahrs"]["mag_field_ut"], 2);  // 33: 자기장 세기 Magnetic field
  rawAdd(s, doc["imu"]["ahrs"]["calib_flags"], -1);  // 34: 보정 플래그 Calib flags (1=자이로 2=가속도 4=자력)
  rawAdd(s, doc["imu"]["ahrs"]["accel_rejected"], -1);  // 35: 가속도 기각 Accel rejected
  rawAdd(s, doc["imu"]["ahrs"]["mag_rejected"], -1);  // 36: 자력 기각 Mag rejected
  rawAdd(s, doc["rtc"]["year"], -1);  // 37: 연 Year
  rawAdd(s, doc["rtc"]["month"], -1);  // 38: 월 Month
  rawAdd(s, doc["rtc"]["day"], -1);  // 39: 일 Day
  rawAdd(s, doc["rtc"]["hour"], -1);  // 40: 시 Hour
  rawAdd(s, doc["rtc"]["minute"], -1);  // 41: 분 Minute
  rawAdd(s, doc["rtc"]["second"], -1);  // 42: 초 Second
  rawAdd(s, doc["rtc"]["temp_c"], 2);  // 43: RTC 온도 RTC temperature
  rawCode(s, rtcStatusCode(doc["rtc"]["status"]));  // 44: RTC 상태 코드 RTC status code
  rawAdd(s, doc["rtc"]["clock_synced"], -1);  // 45: 시계 동기화됨 Clock synced
  rawAdd(s, doc["power"]["battery_v"], 3);  // 46: 배터리 레일 전압 Battery rail voltage
  rawAdd(s, doc["power"]["battery_pct_any"], 1);  // 47: 배터리 잔량 추정 Battery level est.
  rawAdd(s, doc["power"]["load_a"], 4);  // 48: 부하 전류 Load current
  rawAdd(s, doc["power"]["bus_power_w"], 4);  // 49: 부하 전력 Load power
  rawAdd(s, doc["power"]["shunt_mv"], 3);  // 50: 메인 션트 전압 Main shunt voltage
  rawCode(s, inaTypeCode(doc["power"]["ina_main_type"]));  // 51: 메인 INA 종류 Main INA type (219/226/0)
  rawAdd(s, doc["power"]["solar_v"], 3);  // 52: 솔라 전압 Solar voltage
  rawAdd(s, doc["power"]["solar_a"], 4);  // 53: 솔라 전류 Solar current
  rawAdd(s, doc["power"]["solar_w"], 4);  // 54: 솔라 전력 Solar power
  rawAdd(s, doc["power"]["solar_shunt_mv"], 3);  // 55: 솔라 션트 전압 Solar shunt voltage
  rawCode(s, inaTypeCode(doc["power"]["ina_solar_type"]));  // 56: 솔라 INA 종류 Solar INA type (219/226/0)
  rawAdd(s, doc["power"]["battery_terminal_v_est"], 3);  // 57: 배터리 단자 전압 추정 Battery terminal V est. (레일+전류x션트)
  rawAdd(s, doc["power"]["charge_state"], -1);  // 58: 충전 상태 코드 Charge state code
  rawAdd(s, doc["cds_v"][0], 3);  // 59: CdS1 전압 CdS1 voltage
  rawAdd(s, doc["cds_v"][1], 3);  // 60: CdS2 전압 CdS2 voltage
  rawAdd(s, doc["cds_v"][2], 3);  // 61: CdS3 전압 CdS3 voltage
  rawAdd(s, doc["cds_v"][3], 3);  // 62: CdS4 전압 CdS4 voltage
  rawAdd(s, doc["color"]["clear"], -1);  // 63: Clear 카운트 Clear count
  rawAdd(s, doc["color"]["red"], -1);  // 64: Red 카운트 Red count
  rawAdd(s, doc["color"]["green"], -1);  // 65: Green 카운트 Green count
  rawAdd(s, doc["color"]["blue"], -1);  // 66: Blue 카운트 Blue count
  rawAdd(s, doc["color"]["gain"], -1);  // 67: 게인 Gain
  rawAdd(s, doc["color"]["integration_ms"], 1);  // 68: 적분시간 Integration time
  rawAdd(s, doc["color"]["saturated"], -1);  // 69: 포화 Saturated
  rawCode(s, colorNameCode(doc["color"]["name"]));  // 70: 색 이름 코드 Colour name code
  rawAdd(s, doc["color"]["preview_rgb"][0], -1);  // 71: 미리보기 R Preview R
  rawAdd(s, doc["color"]["preview_rgb"][1], -1);  // 72: 미리보기 G Preview G
  rawAdd(s, doc["color"]["preview_rgb"][2], -1);  // 73: 미리보기 B Preview B
  rawAdd(s, doc["color"]["white_calibrated"], -1);  // 74: 흰색 보정 적용 White calibrated
  rawAdd(s, doc["color"]["chip_id"], -1);  // 75: 칩 ID Chip ID (68=TCS34725, 77=TCS34727)
  rawAdd(s, doc["color"]["signal_level_pct"], 1);  // 76: 신호 레벨 Signal level
  rawAdd(s, doc["color"]["near_saturation"], -1);  // 77: 포화 근접 Near saturation
  rawAdd(s, doc["color"]["led_on_during_sample"], -1);  // 78: 측정 중 LED 켜짐 LED on during sample
  rawCode(s, tcsStatusCode(doc["optical_status"]["tcs34725"]));  // 79: 색센서 상태 코드 TCS status code
  rawCode(s, rgbLedCode(doc["optical_status"]["rgb_led"]));  // 80: RGB LED 상태 코드 RGB LED code
  rawAdd(s, doc["optical_status"]["rgb_led_pwm"][0], -1);  // 81: RGB LED PWM R
  rawAdd(s, doc["optical_status"]["rgb_led_pwm"][1], -1);  // 82: RGB LED PWM G
  rawAdd(s, doc["optical_status"]["rgb_led_pwm"][2], -1);  // 83: RGB LED PWM B
  rawCode(s, rgbModeCode(doc["optical_status"]["rgb_led_mode"]));  // 84: RGB 모드 코드 RGB mode (0=자동 1=수동 2=송신)
  rawAdd(s, doc["optical_status"]["rgb_led_manual_rgb"][0], -1);  // 85: 수동 RGB R Manual R
  rawAdd(s, doc["optical_status"]["rgb_led_manual_rgb"][1], -1);  // 86: 수동 RGB G Manual G
  rawAdd(s, doc["optical_status"]["rgb_led_manual_rgb"][2], -1);  // 87: 수동 RGB B Manual B
  rawAdd(s, doc["optical_status"]["rgb_led_blank_for_sample"], -1);  // 88: 측정 시 LED 끄기 Blank for sample
  rawCode(s, onOffCode(doc["optical_status"]["led_ctl"]));  // 89: 색센서 조명 LED_CTL (GPIO15)
  rawAdd(s, doc["optical_status"]["builtin_led_on"], -1);  // 90: ESP32 내장 LED Built-in LED (GPIO4)
  rawAdd(s, doc["optical_status"]["tx"]["active"], -1);  // 91: 광학 송신 중 TX active
  rawCode(s, txResultCode(doc["optical_status"]["tx"]["result"]));  // 92: 송신 결과 코드 TX result code
  rawAdd(s, doc["optical_status"]["tx"]["symbols_sent"], -1);  // 93: 송신한 심볼 Symbols sent
  rawAdd(s, doc["optical_status"]["tx"]["symbols_total"], -1);  // 94: 전체 심볼 Symbols total
  rawAdd(s, doc["optical_status"]["tx"]["symbol_ms"], -1);  // 95: 심볼 시간 Symbol time
  rawAdd(s, doc["front_distance_raw_mm"], -1);  // 96: 거리 원값 Distance raw
  rawAdd(s, doc["front_distance_mm"], -1);  // 97: 거리 (유효범위) Distance valid
  rawCode(s, distanceCode(doc["optical_status"]["distance"]));  // 98: 거리 상태 코드 Distance status code
  rawAdd(s, doc["optical_status"]["ack_0x52"], -1);  // 99: TOF 응답 TOF ACK (0x52)
  rawCode(s, whiteStatusCode(doc["white_calibration"]["status"]));  // 100: 보정 상태 코드 White calib status code
  rawAdd(s, doc["white_calibration"]["request_id"], -1);  // 101: 요청 번호 Request ID
  rawAdd(s, doc["white_calibration"]["collected"], -1);  // 102: 모은 샘플 Collected
  rawAdd(s, doc["white_calibration"]["target"], -1);  // 103: 목표 샘플 Target
  rawAdd(s, doc["white_calibration"]["stored"], -1);  // 104: 저장됨 Stored
  rawAdd(s, doc["white_calibration"]["applied"], -1);  // 105: 적용됨 Applied
  rawAdd(s, doc["white_calibration"]["white_rgb"][0], -1);  // 106: 흰색 기준 R White R
  rawAdd(s, doc["white_calibration"]["white_rgb"][1], -1);  // 107: 흰색 기준 G White G
  rawAdd(s, doc["white_calibration"]["white_rgb"][2], -1);  // 108: 흰색 기준 B White B
  rawAdd(s, doc["led_white_balance"]["green"], -1);  // 109: LED 흰색 밸런스 G LED white G
  rawAdd(s, doc["led_white_balance"]["blue"], -1);  // 110: LED 흰색 밸런스 B LED white B
  rawAdd(s, doc["status_led"]["red"], -1);  // 111: 빨강 Red
  rawAdd(s, doc["status_led"]["green"], -1);  // 112: 초록 Green
  rawAdd(s, doc["status_led"]["blue"], -1);  // 113: 파랑 Blue
  rawAdd(s, doc["camera_ready"], -1);  // 114: 카메라 준비 Camera ready
  rawCode(s, cameraModelCode(doc["camera_model"]));  // 115: 카메라 모델 코드 Camera model (2640/3660/0)
  rawAdd(s, doc["camera_enabled"], -1);  // 116: 카메라 사용 Camera enabled
  rawAdd(s, doc["ap_ready"], -1);  // 117: AP 준비 AP ready
  rawAdd(s, doc["ap_clients"], -1);  // 118: AP 접속자 AP clients
  rawAdd(s, doc["sensor_bus_ready"], -1);  // 119: 센서 버스 준비 Sensor bus ready
  rawCode(s, busStatusCode(doc["sensor_bus_status"]));  // 120: 센서 버스 상태 코드 Sensor bus status code
  rawCode(s, imuStatusCode(doc["imu_status"]));  // 121: IMU 상태 코드 IMU status code
  rawAdd(s, doc["sensor_bus_ack_count"], -1);  // 122: I2C 응답 개수 I2C ACK count
  rawAdd(s, doc["satellite_ble"]["enabled"], -1);  // 123: 외장 모듈 ready External module ready
  rawAdd(s, doc["satellite_ble"]["collector"], -1);  // 124: 수집자 여부 Collector (Client)
  rawAdd(s, doc["satellite_ble"]["peer_count"], -1);  // 125: 연결된 상대 수 Connected peer count (0/1)
  rawAdd(s, doc["satellite_ble"]["peers"][0]["rssi_at_scan"], -1);  // 126: 상대1 신호세기 Peer1 RSSI
  rawAdd(s, doc["satellite_ble"]["peers"][0]["age_ms"], -1);  // 127: 상대1 데이터 나이 Peer1 age
  rawAdd(s, doc["satellite_ble"]["peers"][0]["telemetry"]["temperature_c"], 2);  // 128: 상대1 온도 Peer1 temperature
  rawAdd(s, doc["satellite_ble"]["peers"][0]["telemetry"]["humidity_pct"], 2);  // 129: 상대1 습도 Peer1 humidity
  rawAdd(s, doc["satellite_ble"]["peers"][0]["telemetry"]["pressure_hpa"], 2);  // 130: 상대1 기압 Peer1 pressure
  rawAdd(s, doc["satellite_ble"]["peers"][0]["telemetry"]["battery_v"], 3);  // 131: 상대1 전압 Peer1 voltage
  rawAdd(s, doc["satellite_ble"]["peers"][0]["telemetry"]["distance_mm"], -1);  // 132: 상대1 거리 Peer1 distance
  rawAdd(s, doc["satellite_ble"]["peers"][0]["telemetry"]["rgb"][0], -1);  // 133: 상대1 색 R Peer1 R
  rawAdd(s, doc["satellite_ble"]["peers"][0]["telemetry"]["rgb"][1], -1);  // 134: 상대1 색 G Peer1 G
  rawAdd(s, doc["satellite_ble"]["peers"][0]["telemetry"]["rgb"][2], -1);  // 135: 상대1 색 B Peer1 B
  rawAdd(s, doc["satellite_ble"]["peers"][0]["telemetry"]["camera_ready"], -1);  // 136: 상대1 카메라 Peer1 camera ready
  rawAdd(s, doc["satellite_ble"]["peers"][1]["rssi_at_scan"], -1);  // 137: 상대2 신호세기 Peer2 RSSI
  rawAdd(s, doc["satellite_ble"]["peers"][1]["age_ms"], -1);  // 138: 상대2 데이터 나이 Peer2 age
  rawAdd(s, doc["satellite_ble"]["peers"][1]["telemetry"]["temperature_c"], 2);  // 139: 상대2 온도 Peer2 temperature
  rawAdd(s, doc["satellite_ble"]["peers"][1]["telemetry"]["humidity_pct"], 2);  // 140: 상대2 습도 Peer2 humidity
  rawAdd(s, doc["satellite_ble"]["peers"][1]["telemetry"]["pressure_hpa"], 2);  // 141: 상대2 기압 Peer2 pressure
  rawAdd(s, doc["satellite_ble"]["peers"][1]["telemetry"]["battery_v"], 3);  // 142: 상대2 전압 Peer2 voltage
  rawAdd(s, doc["satellite_ble"]["peers"][1]["telemetry"]["distance_mm"], -1);  // 143: 상대2 거리 Peer2 distance
  rawAdd(s, doc["satellite_ble"]["peers"][1]["telemetry"]["rgb"][0], -1);  // 144: 상대2 색 R Peer2 R
  rawAdd(s, doc["satellite_ble"]["peers"][1]["telemetry"]["rgb"][1], -1);  // 145: 상대2 색 G Peer2 G
  rawAdd(s, doc["satellite_ble"]["peers"][1]["telemetry"]["rgb"][2], -1);  // 146: 상대2 색 B Peer2 B
  rawAdd(s, doc["satellite_ble"]["peers"][1]["telemetry"]["camera_ready"], -1);  // 147: 상대2 카메라 Peer2 camera ready
  rawAdd(s, doc["ble_bridge"]["rx_bytes"], -1);  // 148: 브리지 수신 바이트 Bridge RX bytes
  rawAdd(s, doc["ble_bridge"]["connected_pin_high"], -1);  // 149: 연결 핀 Bridge connected pin
  rawAdd(s, doc["camera_tokens_remaining"], -1);  // 150: 남은 카메라 토큰 Camera tokens remaining
  rawAdd(s, doc["camera_tokens_total"], -1);  // 151: 전체 카메라 토큰 Camera tokens total
  rawAdd(s, doc["safe_mode"], -1);  // 152: 안전모드 Safe mode (1=켜짐)
  return s;
}

void setupSensors();

void takeSample() {
  // 센서 태스크 안에서만 실행됩니다. 구간 사이마다 pumpSensorWork()를
  // 불러 AHRS 100 Hz가 밀리지 않게 합니다.
  // Sensor task only. pumpSensorWork() between sections keeps the
  // 100 Hz AHRS on schedule while the sampler works. In safe mode
  // the AHRS step is paused inside pumpSensorWork().
  const bool safe = safeMode.load();
  // 안전모드에서는 센서 재초기화도 하지 않습니다.
  // (setupSensors가 LED_CTL을 다시 켜는 것도 막습니다.)
  if (!safe && ENABLE_SENSOR_BUS && !sensorBusReady && millis() - lastSensorScanMs >= SENSOR_RETRY_MS)
    setupSensors();
  if (!safe && sensorBusReady && !mpuReady && millis() - lastMpuAttemptMs >= SENSOR_RETRY_MS)
    initMpu();
  pumpSensorWork();
  JsonDocument doc;
  const uint32_t sampledMs = millis();
  doc["schema"] = "mira.cam-v1.sample";
  doc["sequence"] = ++sequence;
  doc["uptime_ms"] = sampledMs;
  doc["safe_mode"] = safe;  // raw T줄 152번 칸
  if (!safe) beginQueuedWhiteCalibration();
  const uint8_t apClients = apReady ? WiFi.softAPgetStationNum() : 0;
  if (sensorBusReady && safe) {
    // ---- 안전모드 최소 정보만 / Safe mode: minimal telemetry ----
    // 읽는 것: 온도, 지자기 3축만(AHRS 융합은 정지, 자이로/
    // 가속도/쿼터니언 칸은 비움), 전력 전부(samplePower 그대로),
    // CdS 4채널(sampleCds), RTC. uptime·카메라 토큰·safe_mode는
    // 아래 공통 부분에서 채웁니다.
    // 비활성: 거리센서 ToF(읽지 않음, 상태 disabled), 컬러센서
    // (읽지 않음, 상태 disabled, 조명 LED_CTL 포함 모든 LED off),
    // 카메라 촬영(servePhoto가 409로 거부, 토큰 유지), 외장 BLE.
    // 비워 둔 측정 칸은 raw T줄에서 빈 칸으로 나갑니다.
    // Reads: temperature, magnetometer only (fusion paused),
    // all power fields, CdS x4, RTC (+ uptime/tokens/safe_mode
    // below). Disabled: ToF, colour sensor + all LEDs, camera
    // capture (409), external BLE.
    ledTestActive = false;  // 진행 중이던 LED 테스트도 중단
    auto environment = doc["environment"].to<JsonObject>();
    if (bmeReady) {
      const float t = bme.readTemperature();
      if (validBmeTemperatureC(t)) environment["temperature_c"] = t;
    }
    sampleMagOnly(doc["imu"].to<JsonObject>());  // 지자기만 mag only
    sampleRtc(doc["rtc"].to<JsonObject>());
    pumpSensorWork();
    samplePower(doc["power"].to<JsonObject>());  // 전력 전부 all power
    sampleCds(doc["cds_v"].to<JsonArray>());     // CdS 값 포함 CdS x4
    pumpSensorWork();
    auto optical = doc["optical_status"].to<JsonObject>();
    optical["tcs34725"] = "disabled";   // 컬러센서 비활성 (79번=12)
    optical["rgb_led"] = "disabled";    // RGB LED 비활성 (80번=7)
    optical["distance"] = "disabled";   // ToF 비활성 (98번=4, 96/97/99 빈 칸)
    optical["led_ctl"] = "off";         // 컬러 조명 LED도 off 유지
    optical["builtin_led_on"] = false;
    optical["led_ctl_gpio"] = LED_CTL_PIN;
    auto pwm = optical["rgb_led_pwm"].to<JsonArray>();
    pwm.add(0); pwm.add(0); pwm.add(0);  // D7/D8 꺼짐
    appendOpticalMeta(optical);  // 모드/TX 상태만 (값은 그대로)
    if (statusReady) {
      // 상태 LED는 빨간 이중 깜빡임/꺼짐만 (센서 태스크가 그림).
      applySafeStatusLed();
      auto led = doc["status_led"].to<JsonObject>();
      led["red"] = safeStatusRedOn();
      led["green"] = false;
      led["blue"] = false;
    }
  } else if (sensorBusReady) {
    auto environment = doc["environment"].to<JsonObject>();
    if (bmeReady) {
      const float t = bme.readTemperature(), h = bme.readHumidity(), p = bme.readPressure();
      // 칸마다 물리 범위를 검사합니다. 범위 밖 값은 그 칸만 비웁니다
      // (깨진 I2C 읽기가 실제 측정값처럼 보이지 않게).
      // Each field is range-checked on its own; an out-of-range
      // value leaves only that field empty.
      if (validBmeTemperatureC(t)) environment["temperature_c"] = t;
      if (validBmeHumidityPct(h)) environment["humidity_pct"] = h;
      if (validBmePressureHpa(p / 100.f)) environment["pressure_hpa"] = p / 100.f;
    }
    pumpSensorWork();
    sampleImu(doc["imu"].to<JsonObject>());
    sampleRtc(doc["rtc"].to<JsonObject>());
    pumpSensorWork();
    samplePower(doc["power"].to<JsonObject>());
    sampleCds(doc["cds_v"].to<JsonArray>());
    pumpSensorWork();
    auto optical = doc["optical_status"].to<JsonObject>();
    sampleColorAndLeds(doc["color"].to<JsonObject>(), optical);
    pumpSensorWork();
    whiteMeasuring.store(strcmp(whiteStatus, "measuring") == 0);
    optical["led_ctl"] = ledCtlOn.load() ? "on" : "off";
    optical["builtin_led_on"] = builtinLedOn.load();
    optical["led_ctl_gpio"] = LED_CTL_PIN;
    // Address-only probes can help identify the fitted module without configuring it.
    const bool tofAck = probe(TOF10120_ADDR);
    optical["ack_0x52"] = tofAck;
    uint16_t mm;
    if (!ENABLE_TOF10120) optical["distance"] = "disabled";
    else if (!tofAck) optical["distance"] = "no_ack";
    else if (!read16(TOF10120_ADDR, 0, mm)) optical["distance"] = "read_failed";
    else {
      doc["front_distance_raw_mm"] = mm;  // 96번 칸: 센서 원값 그대로
      lastTofRawMm.store(mm);
      lastTofMs.store(millis());
      if (mm < 100 || mm > 1800) optical["distance"] = "out_of_range";
      else {
        optical["distance"] = "ok";
        // 97번 칸: 오프셋 보정을 적용한 거리 (음수 방지).
        // Field 97: offset-corrected distance, never negative.
        const int corrected = int(mm) + tofOffsetMm.load();
        doc["front_distance_mm"] = corrected > 0 ? corrected : 0;
      }
    }
    if (bleReady) {
      uint8_t gpio;
      auto ble = doc["ble_bridge"].to<JsonObject>();
      ble["rx_bytes"] = bleRxBytes;
      if (readReg(SC16IS750_ADDR, 0x0b << 3, &gpio, 1)) {
        ble["connected_pin_high"] = bool(gpio & 0x10);
        extBlePinHighCache.store(bool(gpio & 0x10));
        if (BLE_CONNECTION_POLARITY_VERIFIED)
          ble["connected"] = bool(gpio & 0x10) == BLE_CONNECTED_ACTIVE_HIGH;
      }
    }
    if (statusReady) {
      // Active-low status indicators. Red signals a camera error only when camera is enabled.
      // (안전모드가 방금 켜졌으면 빨간 이중 깜빡임만 남깁니다.)
      const uint8_t mask = safeMode.load()
          ? uint8_t(safeStatusRedOn() ? 1 : 0)
          : uint8_t((ENABLE_CAMERA && !cameraReady ? 1 : 0) |
                    (apClients ? 2 : 0) | (apReady ? 4 : 0));
      auto led = doc["status_led"].to<JsonObject>();
      const bool applied = write8(TCA9536_ADDR, 1, 0xf8 | ((~mask) & 7));
      led["status"] = applied ? "applied" : "write_failed";
      if (applied) {
        led["red"] = bool(mask & 1);
        led["green"] = bool(mask & 2);
        led["blue"] = bool(mask & 4);
      }
    }
  }
  appendWhiteCalibration(doc["white_calibration"].to<JsonObject>());
  auto ledWhite = doc["led_white_balance"].to<JsonObject>();
  const MappedColor whiteOutput = ledWhiteColor(savedLedWhite.load());
  ledWhite["green"] = whiteOutput.g;
  ledWhite["blue"] = whiteOutput.b;
  doc["camera_ready"] = cameraReady;
  if (cameraReady) doc["camera_model"] = cameraModel();
  doc["camera_enabled"] = ENABLE_CAMERA;
  doc["camera_tokens_remaining"] = cameraTokensRemaining.load();
  doc["camera_tokens_total"] = CAMERA_TOKEN_TOTAL;
  doc["ap_ready"] = apReady;
  doc["ap_clients"] = apClients;
  doc["sensor_bus_enabled"] = ENABLE_SENSOR_BUS;
  doc["sensor_bus_ready"] = sensorBusReady;
  doc["sensor_bus_status"] = sensorBusStatus;
  doc["imu_status"] = imuStatus;
  doc["sensor_bus_scan_attempt"] = sensorScanAttempt;
  doc["sensor_bus_sda"] = I2C_SDA;
  doc["sensor_bus_scl"] = I2C_SCL;
  doc["sensor_bus_ack_count"] = scanAddressCount;
  auto addresses = doc["sensor_bus_ack"].to<JsonArray>();
  for (uint8_t i = 0; i < scanAddressCount; ++i) addresses.add(scanAddresses[i]);
  pumpSensorWork();
  if (!safe) {
    extBleTick(doc);  // 외장 BLE: 프레임 송신/스캔/연결 (카메라와 동시 가능)
    appendExtBleTelemetry(doc);
  }  // 안전모드: BLE 칸(123~149)은 비워 둡니다
  pumpSensorWork();
  // 내부 계산 구조는 기존을 쓰고, 밖으로 나가는 텔레메트리만
  // raw 숫자열로 바꿉니다. / Internal doc stays; only the wire format is raw.
  String next = buildRawTelemetry(doc);
  // 시리얼 모니터에는 전체 텔레메트리 원문만 1초마다 한 줄 찍습니다.
  // 빠른 자세 값은 찍지 않습니다 (너무 빨라서 읽을 수 없습니다).
  // Serial: full-telemetry raw line only, once per second.
  static uint32_t lastSerialMs = 0;
  if (sampledMs - lastSerialMs >= 1000) {
    lastSerialMs = sampledMs;
    Serial.println(next);
  }
  xSemaphoreTake(snapshotMutex, portMAX_DELAY);
  snapshot = std::move(next);
  publishedSampleMs = sampledMs;
  publishedSensorBusReady = sensorBusReady;
  if (whiteRequestId == activeWhiteRequest && strcmp(whiteStatus, "measuring") != 0)
    whiteRequestPending = false;
  xSemaphoreGive(snapshotMutex);
}

void servePhoto() {
  if (!authorizeApi(http)) return;
  // 안전모드에서는 촬영하지 않습니다 (토큰도 줄지 않습니다).
  if (rejectIfSafeMode()) return;
  if (!cameraReady) { http.send(503, "text/plain", "Camera unavailable"); return; }
  // 먼저 토큰 1개를 예약합니다. 동시 요청이 와도 예약은 한 번에
  // 하나씩만 성공하므로, 토큰보다 많은 사진이 찍히지 않습니다.
  // Reserve one token first; atomic reservation means simultaneous
  // requests can never capture more photos than there are tokens.
  int remainingAfter = 0;
  if (!reserveCameraToken(remainingAfter)) {
    // 토큰이 0개면 찍지 않고 403으로 알려 줍니다.
    // No tokens left: do not capture, reply 403.
    char body[128];
    snprintf(body, sizeof(body),
             "{\"error\":\"camera_tokens_exhausted\","
             "\"camera_tokens_remaining\":0,\"camera_tokens_total\":%d}",
             CAMERA_TOKEN_TOTAL);
    http.send(403, "application/json", body);
    return;
  }
  // 촬영에 성공했을 때만 예약한 토큰을 쓴 것으로 확정합니다.
  // 실패하면 토큰을 돌려줘서 개수가 줄지 않습니다.
  // The token is spent only on a successful capture; on failure it is
  // refunded, so a failed shot never costs a token.
  if (!sendCameraJpeg(http, remainingAfter, CAMERA_TOKEN_TOTAL))
    refundCameraToken();
}

// 토큰 재부여 / Camera-token refill.
// POST /api/v1/camera/tokens/refill  {}  (대시보드 세션 필요)
// 토큰을 10개로 다시 채우고 남은/전체 개수를 JSON으로 돌려줍니다.
// Refills tokens to 10 and replies with remaining/total as JSON.
void handleCameraTokenRefill() {
  if (!authorizeDashboard(http)) return;
  const int remaining = refillCameraTokens();
  char body[96];
  snprintf(body, sizeof(body),
           "{\"ok\":true,\"camera_tokens_remaining\":%d,"
           "\"camera_tokens_total\":%d}",
           remaining, CAMERA_TOKEN_TOTAL);
  http.send(200, "application/json", body);
}
void queueWhiteCalibration() {
  if (!authorizeDashboard(http)) return;
  if (rejectIfSafeMode()) return;  // 안전모드에서는 거부 (409)
  // White capture needs blanked samples: not during TX, and not in
  // MANUAL illumination mode (blank_for_sample=false).
  if (rgbMode.load() == RGB_MODE_TX ||
      (rgbMode.load() == RGB_MODE_MANUAL && !manualBlankForSample.load())) {
    http.send(409, "application/json",
              String("{\"error\":\"rgb_mode_conflict\",\"mode\":\"") +
              rgbModeName(rgbMode.load()) + "\"}");
    return;
  }
  xSemaphoreTake(snapshotMutex, portMAX_DELAY);
  if (!publishedSensorBusReady) {
    xSemaphoreGive(snapshotMutex);
    http.send(503, "text/plain", "sensor_unavailable");
    return;
  }
  const bool alreadyPending = whiteRequestPending;
  if (!alreadyPending) {
    whiteRequestPending = true;
    if (++whiteRequestId == 0) ++whiteRequestId;
  }
  const uint32_t requested = whiteRequestId;
  xSemaphoreGive(snapshotMutex);
  // Multiple tabs can observe the same job without restarting a white capture.
  const String response = String("{\"request_id\":") + requested + "}";
  http.send(202, "application/json", response);
}

void queueLedTest() {
  if (!authorizeDashboard(http)) return;
  if (rejectIfSafeMode()) return;  // 안전모드에서는 거부 (409)
  if (rgbMode.load() != RGB_MODE_AUTO) {
    http.send(409, "application/json",
              String("{\"error\":\"rgb_mode_conflict\",\"mode\":\"") +
              rgbModeName(rgbMode.load()) + "\"}");
    return;
  }
  xSemaphoreTake(snapshotMutex, portMAX_DELAY);
  const bool ready = publishedSensorBusReady;
  xSemaphoreGive(snapshotMutex);
  if (!ready || !ENABLE_RGB_OUTPUTS) {
    http.send(503, "text/plain", "rgb_unavailable");
    return;
  }
  ledTestRequested.store(1);
  http.send(202, "application/json", "{}");
}

bool parseLedChannel(const String& value, uint8_t& channel) {
  if (value.isEmpty() || value.length() > 3) return false;
  unsigned result = 0;
  for (size_t i = 0; i < value.length(); ++i) {
    if (value[i] < '0' || value[i] > '9') return false;
    result = result * 10 + (value[i] - '0');
  }
  if (result > 255) return false;
  channel = result;
  return true;
}

void handleLedWhite() {
  if (!authorizeDashboard(http)) return;
  if (rejectIfSafeMode()) return;  // 안전모드에서는 거부 (409)
  if (rgbMode.load() != RGB_MODE_AUTO) {
    http.send(409, "application/json",
              String("{\"error\":\"rgb_mode_conflict\",\"mode\":\"") +
              rgbModeName(rgbMode.load()) + "\"}");
    return;
  }
  uint8_t green, blue;
  const String action = http.arg("action");
  if ((action != "preview" && action != "save") ||
      !parseLedChannel(http.arg("g"), green) || !parseLedChannel(http.arg("b"), blue)) {
    http.send(400, "application/json", "{\"error\":\"invalid_rgb\"}");
    return;
  }
  const uint16_t packed = (uint16_t(green) << 8) | blue;
  if (action == "save" && packed != savedLedWhite.load()) {
    Preferences nvs;
    if (!nvs.begin("mira-led") || nvs.putUShort("white-v1", packed) != sizeof(packed)) {
      http.send(500, "application/json", "{\"error\":\"storage_error\"}");
      return;
    }
    savedLedWhite.store(packed);
  }
  previewLedWhiteFor(packed);
  http.send(200, "application/json", "{}");
}


uint8_t toBcd(int value) { return uint8_t(((value / 10) << 4) | (value % 10)); }

// Write an epoch (seconds since 1970-01-01 UTC, as the dashboard sends)
// into the DS3231. DS3231 stores local wall-clock time with no timezone,
// so the epoch is converted with gmtime (UTC). Returns false when the
// epoch is outside the DS3231 year range 2000-2099 or a write fails.
// On success the OSF (oscillator-stop) flag is cleared.
bool writeRtcEpoch(uint32_t epoch, char* outIso, size_t outSize) {
  if (epoch < 1767225600UL || epoch > 4102444800UL) return false;  // 2026-01-01 .. 2099-12-31
  const time_t t = time_t(epoch);
  struct tm tmv {};
  if (!gmtime_r(&t, &tmv)) return false;
  const uint8_t data[] = {
    toBcd(tmv.tm_sec), toBcd(tmv.tm_min), toBcd(tmv.tm_hour),
    toBcd(tmv.tm_wday + 1),  // DS3231 day-of-week: 1=Sunday .. 7=Saturday
    toBcd(tmv.tm_mday), toBcd(tmv.tm_mon + 1), toBcd(tmv.tm_year - 100)};
  if (!writeReg(DS3231_ADDR, 0, data, sizeof(data))) return false;
  if (!write8(DS3231_ADDR, 0x0f, 0x00)) return false;  // Clear OSF.
  rtcClockSynced = true;
  if (outIso && outSize) {
    snprintf(outIso, outSize, "%04d-%02d-%02dT%02d:%02d:%02d",
             tmv.tm_year + 1900, tmv.tm_mon + 1, tmv.tm_mday,
             tmv.tm_hour, tmv.tm_min, tmv.tm_sec);
  }
  return true;
}

void handleRtc() {
  if (!authorizeDashboard(http)) return;
  uint32_t epoch = 0;
  bool haveEpoch = false;
  if (http.hasArg("plain") && http.arg("plain").length()) {
    JsonDocument body;
    if (deserializeJson(body, http.arg("plain")) == DeserializationError::Ok &&
        !body["epoch"].isNull()) {
      epoch = body["epoch"].as<uint32_t>();
      haveEpoch = true;
    }
  }
  if (!haveEpoch && http.hasArg("epoch")) {
    epoch = uint32_t(strtoul(http.arg("epoch").c_str(), nullptr, 10));
    haveEpoch = epoch != 0;
  }
  if (!haveEpoch) {
    http.send(400, "application/json", "{\"error\":\"invalid_epoch\"}");
    return;
  }
  if (epoch < 1767225600UL || epoch > 4102444800UL) {
    http.send(400, "application/json", "{\"error\":\"epoch_out_of_range\"}");
    return;
  }
  // I2C 쓰기는 센서 태스크가 합니다 (핸들러는 결과만 기다립니다).
  // The sensor task does the I2C write; the handler waits for it.
  SensorJob job;
  job.type = SENSOR_JOB_RTC_WRITE;
  job.epoch = epoch;
  if (!runSensorJob(job)) {
    http.send(503, "application/json", "{\"error\":\"sensor_busy\"}");
    return;
  }
  if (!job.ok) {
    if (job.errorKind == 1)
      http.send(503, "application/json", "{\"error\":\"rtc_unavailable\"}");
    else
      http.send(500, "application/json", "{\"error\":\"rtc_write_failed\"}");
    return;
  }
  const String response = String("{\"rtc\":\"ok\",\"epoch\":") + epoch +
                          ",\"local_time\":\"" + job.localTime + "\"}";
  http.send(200, "application/json", response);
}

// ESP32 내장 LED 켜기/끄기 / Built-in LED on/off.
// POST /api/v1/led/builtin  {"on":true}  또는  ?on=1 / ?on=0
// AI Thinker ESP32-CAM 모듈의 플래시 LED(GPIO4)입니다. PCB의 RGB LED
// D7/D8, 상태 LED, 색센서 조명(LED_CTL)과는 별개입니다.
// 주의: 플래시 LED는 밝고 전류를 많이 씁니다. 오래 켜 두면 뜨거워지고
// 배터리가 빨리 닳으므로, 사진 찍을 때 잠깐 켜는 용도로 쓰세요.
void handleBuiltinLed() {
  if (!authorizeDashboard(http)) return;
  if (rejectIfSafeMode()) return;  // 안전모드에서는 거부 (409)
  bool on;
  if (http.hasArg("plain") && http.arg("plain").length()) {
    JsonDocument body;
    if (deserializeJson(body, http.arg("plain")) != DeserializationError::Ok ||
        !body["on"].is<bool>()) {
      http.send(400, "application/json", "{\"error\":\"invalid_builtin_led\"}");
      return;
    }
    on = body["on"].as<bool>();
  } else if (http.hasArg("on") && (http.arg("on") == "0" || http.arg("on") == "1")) {
    on = http.arg("on") == "1";
  } else {
    http.send(400, "application/json", "{\"error\":\"invalid_builtin_led\"}");
    return;
  }
  if (rejectIfSafeMode()) return;  // 켜는 사이 안전모드가 켜졌을 수도 있음
  digitalWrite(BUILTIN_LED_PIN, (on == BUILTIN_LED_ACTIVE_HIGH) ? HIGH : LOW);
  builtinLedOn.store(on);
  http.send(200, "application/json",
            String("{\"builtin_led\":\"") + (on ? "on" : "off") +
                "\",\"gpio\":" + BUILTIN_LED_PIN + "}");
}

void handleLedCtl() {
  if (!authorizeDashboard(http)) return;
  if (rejectIfSafeMode()) return;  // 안전모드에서는 거부 (409)
  if (!ledCtlReady) {
    http.send(503, "application/json", "{\"error\":\"led_ctl_unavailable\"}");
    return;
  }
  bool on;
  if (http.hasArg("plain") && http.arg("plain").length()) {
    JsonDocument body;
    if (deserializeJson(body, http.arg("plain")) != DeserializationError::Ok ||
        !body["on"].is<bool>()) {
      http.send(400, "application/json", "{\"error\":\"invalid_led_ctl\"}");
      return;
    }
    on = body["on"].as<bool>();
  } else if (http.hasArg("on")) {
    const String value = http.arg("on");
    if (value != "0" && value != "1") {
      http.send(400, "application/json", "{\"error\":\"invalid_led_ctl\"}");
      return;
    }
    on = value == "1";
  } else {
    http.send(400, "application/json", "{\"error\":\"invalid_led_ctl\"}");
    return;
  }
  if (rejectIfSafeMode()) return;
  setLedCtl(on);
  const String response = String("{\"led_ctl\":\"") + (on ? "on" : "off") +
                          "\",\"gpio\":" + LED_CTL_PIN + "}";
  http.send(200, "application/json", response);
}

// ---- VLOP endpoints (ML105 optical payload) ----
// All dashboard-session only, like the other /api/v1/color/* routes.
//  POST /api/v1/color/config  {"gain":1|4|16|60,
//                              "integration_cycles":1..256 |
//                              "integration_ms":2.4..614.4,
//                              "persist":bool}
//    Either field may be omitted (partial update). integration_ms is
//    rounded to the nearest 2.4 ms cycle. The command is applied
//    between samples by the sensor task (SensorJob) and the
//    ATIME/CONTROL registers are read back, so a 200 response
//    carries the values
//    actually in the chip. If the sensor does not answer, the desired
//    config is kept pending (applied at next successful init) and
//    the response is 503 with applied:false. persist:true also
//    stores the config in NVS; otherwise it reverts on reboot.
//    Auto-exposure is deliberately dashboard logic: watch
//    color.saturated / signal_level_pct / near_saturation in
//    telemetry and step gain/integration here. A sample is known to
//    use the new config when last_sample_uptime_ms >
//    config_applied_uptime_ms.
//  GET  /api/v1/color/status  config + counters + LED mode + TX state
//  POST /api/v1/color/reset   {"reset_counters":bool} re-init the TCS
//  POST /api/v1/color/rgb     {"mode":"manual","rgb":[r,g,b],
//                              "blank_for_sample":bool} | {"mode":"auto"}
//  POST /api/v1/color/tx      {"symbols":[0,1,...] | "bits":"1010" |
//                              "sequence":[[r,g,b],...],
//                              "on_rgb":[r,g,b],"off_rgb":[r,g,b],
//                              "symbol_ms":20..5000,"repeat":1..}
//  POST /api/v1/color/tx/stop stop a running sequence (202)

bool parseVlopBody(JsonDocument& body) {
  if (!http.hasArg("plain") || !http.arg("plain").length()) return false;
  return deserializeJson(body, http.arg("plain")) == DeserializationError::Ok;
}

// Integer field that also accepts an integral JSON float (16.0).
bool vlopIntField(JsonDocument& body, const char* key, long& out, bool& present) {
  present = !body[key].isNull();
  if (!present) return true;
  if (body[key].is<int>()) { out = body[key].as<long>(); return true; }
  if (body[key].is<double>()) {
    const double value = body[key].as<double>();
    if (value == long(value)) { out = long(value); return true; }
  }
  return false;
}

bool vlopRgbField(JsonDocument& body, const char* key, uint8_t rgb[3],
                  bool& present) {
  present = !body[key].isNull();
  if (!present) return true;
  if (!body[key].is<JsonArray>()) return false;
  JsonArrayConst array = body[key].as<JsonArrayConst>();
  if (array.size() != 3) return false;
  for (int i = 0; i < 3; ++i) {
    if (!array[i].is<int>()) return false;
    const long value = array[i].as<long>();
    if (value < 0 || value > 255) return false;
    rgb[i] = uint8_t(value);
  }
  return true;
}

void sendRgbModeConflict() {
  http.send(409, "application/json",
            String("{\"error\":\"rgb_mode_conflict\",\"mode\":\"") +
            rgbModeName(rgbMode.load()) + "\"}");
}

bool whiteCalibrationBusy() {
  if (whiteMeasuring.load()) return true;
  xSemaphoreTake(snapshotMutex, portMAX_DELAY);
  const bool pending = whiteRequestPending;
  xSemaphoreGive(snapshotMutex);
  return pending;
}

void sendColorConfigJson(int code, bool applied, uint8_t gainCode,
                         uint16_t cycles, bool persistError, uint8_t chipId) {
  JsonDocument doc;
  doc["applied"] = applied;
  doc["gain"] = tcsGainValue(gainCode);
  doc["gain_code"] = gainCode;
  doc["integration_cycles"] = cycles;
  doc["atime"] = uint8_t(256 - cycles);
  doc["integration_ms"] = tcsIntegrationMs(cycles);
  doc["saturation_limit"] = tcsSaturationLimit(cycles);
  doc["persisted"] = tcsConfigPersisted.load();
  if (persistError) doc["persist_error"] = true;
  doc["config_applied_uptime_ms"] = tcsConfigAppliedMs.load();
  if (chipId) {
    doc["chip_id"] = chipId;
    doc["model"] = colorSensorModel(chipId);
  }
  String response;
  serializeJson(doc, response);
  http.send(code, "application/json", response);
}

void handleColorConfig() {
  if (!authorizeDashboard(http)) return;
  if (rejectIfSafeMode()) return;  // 안전모드에서는 거부 (409)
  JsonDocument body;
  const bool hasBody = parseVlopBody(body);
  long gain = 0, cyclesArg = 0;
  bool gainPresent = false, cyclesPresent = false, msPresent = false;
  double integrationMs = 0;
  bool persist = false;
  if (hasBody) {
    if (!vlopIntField(body, "gain", gain, gainPresent) ||
        !vlopIntField(body, "integration_cycles", cyclesArg, cyclesPresent)) {
      http.send(400, "application/json", "{\"error\":\"invalid_color_config\"}");
      return;
    }
    msPresent = !body["integration_ms"].isNull();
    if (msPresent) {
      if (!body["integration_ms"].is<double>() && !body["integration_ms"].is<int>()) {
        http.send(400, "application/json", "{\"error\":\"invalid_color_config\"}");
        return;
      }
      integrationMs = body["integration_ms"].as<double>();
    }
    if (!body["persist"].isNull()) {
      if (!body["persist"].is<bool>()) {
        http.send(400, "application/json", "{\"error\":\"invalid_color_config\"}");
        return;
      }
      persist = body["persist"].as<bool>();
    }
  } else {
    // Query-string form for bench testing: ?gain=16&cycles=42&persist=1
    gainPresent = http.hasArg("gain");
    if (gainPresent) gain = strtol(http.arg("gain").c_str(), nullptr, 10);
    cyclesPresent = http.hasArg("cycles");
    if (cyclesPresent) cyclesArg = strtol(http.arg("cycles").c_str(), nullptr, 10);
    msPresent = http.hasArg("integration_ms");
    if (msPresent) integrationMs = strtod(http.arg("integration_ms").c_str(), nullptr);
    persist = http.arg("persist") == "1" || http.arg("persist") == "true";
  }
  if (!gainPresent && !cyclesPresent && !msPresent) {
    http.send(400, "application/json",
              "{\"error\":\"invalid_color_config\",\"detail\":\"gain, integration_cycles or integration_ms required\"}");
    return;
  }
  uint8_t gainCode = tcsGainCode.load();
  if (gainPresent) {
    bool known = false;
    for (uint8_t i = 0; i < 4; ++i)
      if (gain == TCS_GAIN_VALUES[i]) { gainCode = i; known = true; }
    if (!known) {
      http.send(400, "application/json",
                "{\"error\":\"invalid_gain\",\"allowed\":[1,4,16,60]}");
      return;
    }
  }
  uint16_t cycles = tcsCycles.load();
  if (cyclesPresent) {
    if (cyclesArg < 1 || cyclesArg > 256) {
      http.send(400, "application/json",
                "{\"error\":\"invalid_integration_cycles\",\"min\":1,\"max\":256}");
      return;
    }
    cycles = uint16_t(cyclesArg);
  } else if (msPresent) {
    if (!(integrationMs >= 2.4 && integrationMs <= 614.4)) {
      http.send(400, "application/json",
                "{\"error\":\"invalid_integration_ms\",\"min\":2.4,\"max\":614.4,\"step_ms\":2.4}");
      return;
    }
    long rounded = long(integrationMs / 2.4 + 0.5);
    if (rounded < 1) rounded = 1;
    if (rounded > 256) rounded = 256;
    cycles = uint16_t(rounded);
  }
  // 적용과 레지스터 되읽기는 센서 태스크가 합니다.
  // The sensor task applies it and reads the registers back.
  SensorJob job;
  job.type = SENSOR_JOB_COLOR_CONFIG;
  job.gainCode = gainCode;
  job.cycles = cycles;
  job.persist = persist;
  if (!runSensorJob(job)) {
    http.send(503, "application/json", "{\"error\":\"optical_busy\"}");
    return;
  }
  if (!job.ok) {
    if (job.errorKind == 3) {
      http.send(409, "application/json", "{\"error\":\"safe_mode\"}");
      return;
    }
    JsonDocument doc;
    doc["error"] = "color_sensor_unavailable";
    doc["applied"] = false;
    doc["gain"] = tcsGainValue(gainCode);
    doc["integration_cycles"] = cycles;
    doc["integration_ms"] = tcsIntegrationMs(cycles);
    doc["persisted"] = tcsConfigPersisted.load();
    String response;
    serializeJson(doc, response);
    http.send(503, "application/json", response);
    return;
  }
  sendColorConfigJson(200, true, job.actualGainCode, job.actualCycles,
                      job.persistError, job.chipId);
}

void handleColorStatus() {
  if (!authorizeDashboard(http)) return;
  JsonDocument doc;
  doc["schema"] = "mira.cam-v1.vlop";
  doc["uptime_ms"] = millis();
  appendColorMeta(doc["color"].to<JsonObject>());
  appendOpticalMeta(doc["optical"].to<JsonObject>());
  String response;
  serializeJson(doc, response);
  http.send(200, "application/json", response);
}

void handleColorReset() {
  if (!authorizeDashboard(http)) return;
  if (rejectIfSafeMode()) return;  // 안전모드에서는 거부 (409)
  JsonDocument body;
  bool resetCounters = http.arg("reset_counters") == "1";
  if (parseVlopBody(body) && !body["reset_counters"].isNull()) {
    if (!body["reset_counters"].is<bool>()) {
      http.send(400, "application/json", "{\"error\":\"invalid_reset\"}");
      return;
    }
    resetCounters = body["reset_counters"].as<bool>();
  }
  SensorJob job;
  job.type = SENSOR_JOB_COLOR_RESET;
  job.resetCounters = resetCounters;
  if (!runSensorJob(job)) {
    http.send(503, "application/json", "{\"error\":\"optical_busy\"}");
    return;
  }
  if (!job.ok) {
    if (job.errorKind == 3) {
      http.send(409, "application/json", "{\"error\":\"safe_mode\"}");
      return;
    }
    http.send(503, "application/json",
              "{\"error\":\"color_sensor_unavailable\",\"applied\":false}");
    return;
  }
  JsonDocument doc;
  doc["reset"] = true;
  doc["applied"] = true;
  doc["chip_id"] = job.chipId;
  doc["model"] = colorSensorModel(job.chipId);
  doc["gain"] = tcsGainValue(job.actualGainCode);
  doc["integration_cycles"] = job.actualCycles;
  doc["integration_ms"] = tcsIntegrationMs(job.actualCycles);
  doc["counters_reset"] = resetCounters;
  String response;
  serializeJson(doc, response);
  http.send(200, "application/json", response);
}

void handleColorRgb() {
  if (!authorizeDashboard(http)) return;
  if (rejectIfSafeMode()) return;  // 안전모드에서는 거부 (409)
  JsonDocument body;
  if (!parseVlopBody(body)) {
    http.send(400, "application/json", "{\"error\":\"invalid_rgb_mode\"}");
    return;
  }
  const char* mode = body["mode"] | "";
  uint8_t rgb[3] = {0, 0, 0};
  bool rgbPresent = false;
  if (!vlopRgbField(body, "rgb", rgb, rgbPresent)) {
    http.send(400, "application/json", "{\"error\":\"invalid_rgb\"}");
    return;
  }
  const bool manual = strcmp(mode, "manual") == 0 ||
                      (mode[0] == '\0' && rgbPresent);
  const bool automatic = strcmp(mode, "auto") == 0;
  if (!manual && !automatic) {
    http.send(400, "application/json",
              "{\"error\":\"invalid_rgb_mode\",\"allowed\":[\"auto\",\"manual\"]}");
    return;
  }
  if (rgbMode.load() == RGB_MODE_TX) { sendRgbModeConflict(); return; }
  if (automatic) {
    SensorJob job;
    job.type = SENSOR_JOB_RGB_MODE;
    job.manual = false;
    if (!runSensorJob(job)) {
      http.send(503, "application/json", "{\"error\":\"optical_busy\"}");
      return;
    }
    if (job.errorKind == 3) {
      http.send(409, "application/json", "{\"error\":\"safe_mode\"}");
      return;
    }
    // Colour-follow resumes at the next sample (<= SAMPLE_INTERVAL_MS,
    // longer while a long integration is running).
    http.send(200, "application/json",
              "{\"mode\":\"auto\",\"applied\":true,\"takes_effect\":\"next_sample\"}");
    return;
  }
  if (!rgbPresent) {
    http.send(400, "application/json", "{\"error\":\"invalid_rgb\"}");
    return;
  }
  bool blank = true;
  if (!body["blank_for_sample"].isNull()) {
    if (!body["blank_for_sample"].is<bool>()) {
      http.send(400, "application/json", "{\"error\":\"invalid_rgb_mode\"}");
      return;
    }
    blank = body["blank_for_sample"].as<bool>();
  }
  if (!blank && whiteCalibrationBusy()) {
    http.send(409, "application/json", "{\"error\":\"white_calibration_busy\"}");
    return;
  }
  if (!ENABLE_RGB_OUTPUTS) {
    http.send(503, "application/json", "{\"error\":\"rgb_unavailable\"}");
    return;
  }
  SensorJob job;
  job.type = SENSOR_JOB_RGB_MODE;
  job.manual = true;
  job.rgb[0] = rgb[0];
  job.rgb[1] = rgb[1];
  job.rgb[2] = rgb[2];
  job.blankForSample = blank;
  if (!runSensorJob(job)) {
    http.send(503, "application/json", "{\"error\":\"optical_busy\"}");
    return;
  }
  if (!job.ok) {
    http.send(503, "application/json", "{\"error\":\"rgb_unavailable\"}");
    return;
  }
  JsonDocument doc;
  doc["mode"] = "manual";
  doc["applied"] = true;
  auto values = doc["rgb"].to<JsonArray>();
  values.add(rgb[0]); values.add(rgb[1]); values.add(rgb[2]);
  doc["blank_for_sample"] = blank;
  String response;
  serializeJson(doc, response);
  http.send(200, "application/json", response);
}

// Firmware-timed symbol transmitter, as a state machine in the
// sensor task: pumpSensorWork() calls opticalTxTick() when a symbol
// is due (no readback verify on the fast path, as before). A symbol
// can be a few ms late while a telemetry section runs, but its I2C
// write can never interleave with AHRS/sampler transactions.
// 광학 TX 상태 기계. 센서 태스크가 심볼 시각마다 한 개씩 씁니다.
void finishOpticalTx(uint8_t result) {
  // Restore the pre-TX mode (same task as the sampler, so no
  // blank/follow write can interleave with the restore).
  // 안전모드에서 중단됐으면 LED를 다시 켜지 않습니다.
  // Stopped by safe mode: keep the LEDs dark.
  if (safeMode.load()) {
    if (!setColor(0, 0, 0)) rgbReady = false;
    rgbMode.store(txPriorMode);
  } else if (txPriorMode == RGB_MODE_MANUAL) {
    const uint32_t packed = manualRgbPacked.load();
    if (!setColor(uint8_t(packed >> 16), uint8_t(packed >> 8), uint8_t(packed)))
      rgbReady = false;
    rgbMode.store(RGB_MODE_MANUAL);
  } else {
    if (!setColor(0, 0, 0)) rgbReady = false;
    rgbMode.store(RGB_MODE_AUTO);
  }
  txLastDurationMs.store(millis() - txStartedMs.load());
  txResult.store(result);  // 2 completed, 3 stopped, 4 error
  txActive.store(false);
}
void opticalTxTick() {
  if (!txActive.load()) return;
  if (txStopRequested.load()) { finishOpticalTx(3); return; }
  if (txSymbolsSent.load() >= txSymbolsTotal.load()) {
    // 마지막 심볼 시간을 다 보낸 뒤 원래 모드로 돌아갑니다.
    // Restore after the last symbol's full duration.
    if (sensorTimeDue(millis(), txDeadlineMs)) finishOpticalTx(2);
    return;
  }
  const uint8_t r = txSequence[txStepIndex][0];
  const uint8_t g = txSequence[txStepIndex][1];
  const uint8_t b = txSequence[txStepIndex][2];
  const uint8_t pwm[] = {r, g, b, r, g, b};
  if (!writeReg(LP5569_ADDR, 0x16, pwm, sizeof(pwm))) {
    rgbReady = false;
    finishOpticalTx(4);
    return;
  }
  currentPwmPacked.store(packRgb(r, g, b));
  txSymbolsSent.fetch_add(1);
  if (++txStepIndex >= txStepCount) {
    txStepIndex = 0;
    ++txRepeatIndex;
  }
  txDeadlineMs += txSymbolMsCfg.load();
}

void handleColorTx() {
  if (!authorizeDashboard(http)) return;
  if (rejectIfSafeMode()) return;  // 안전모드에서는 거부 (409)
  JsonDocument body;
  if (!parseVlopBody(body)) {
    http.send(400, "application/json", "{\"error\":\"invalid_tx\"}");
    return;
  }
  if (rgbMode.load() == RGB_MODE_TX || txActive.load()) {
    sendRgbModeConflict();
    return;
  }
  if (whiteCalibrationBusy()) {
    http.send(409, "application/json", "{\"error\":\"white_calibration_busy\"}");
    return;
  }
  if (!ENABLE_RGB_OUTPUTS) {
    http.send(503, "application/json", "{\"error\":\"rgb_unavailable\"}");
    return;
  }
  long symbolMs = 100, repeat = 1;
  bool symbolPresent = false, repeatPresent = false;
  if (!vlopIntField(body, "symbol_ms", symbolMs, symbolPresent) ||
      !vlopIntField(body, "repeat", repeat, repeatPresent) ||
      symbolMs < long(TX_MIN_SYMBOL_MS) || symbolMs > long(TX_MAX_SYMBOL_MS) ||
      repeat < 1 || repeat > 100) {
    http.send(400, "application/json",
              "{\"error\":\"invalid_tx_timing\",\"symbol_ms_min\":20,\"symbol_ms_max\":5000,\"repeat_min\":1,\"repeat_max\":100}");
    return;
  }
  uint8_t onRgb[3] = {255, 255, 255}, offRgb[3] = {0, 0, 0};
  bool onPresent = false, offPresent = false;
  if (!vlopRgbField(body, "on_rgb", onRgb, onPresent) ||
      !vlopRgbField(body, "off_rgb", offRgb, offPresent)) {
    http.send(400, "application/json", "{\"error\":\"invalid_rgb\"}");
    return;
  }
  // 순서를 채우기 전에 작업 칸이 비었는지 확인합니다. 칸이 차
  // 있으면 지금 도는 TX의 순서를 덮어쓰지 않게 거절합니다.
  // Check the job slot before filling the sequence, so a running
  // TX sequence is never overwritten.
  if (!sensorJobSlotFree()) {
    http.send(503, "application/json", "{\"error\":\"optical_busy\"}");
    return;
  }
  // Exactly one of: sequence (RGB steps), symbols (0/1 array), bits.
  const bool hasSequence = !body["sequence"].isNull();
  const bool hasSymbols = !body["symbols"].isNull();
  const bool hasBits = !body["bits"].isNull();
  if (hasSequence + hasSymbols + hasBits != 1) {
    http.send(400, "application/json",
              "{\"error\":\"invalid_tx\",\"detail\":\"one of sequence, symbols, bits required\"}");
    return;
  }
  uint16_t steps = 0;
  bool valid = true;
  if (hasSequence) {
    if (!body["sequence"].is<JsonArray>()) valid = false;
    else {
      JsonArrayConst array = body["sequence"].as<JsonArrayConst>();
      if (array.size() < 1 || array.size() > TX_MAX_STEPS) valid = false;
      else {
        for (JsonVariantConst entry : array) {
          if (!entry.is<JsonArray>()) { valid = false; break; }
          JsonArrayConst rgb = entry.as<JsonArrayConst>();
          if (rgb.size() != 3) { valid = false; break; }
          for (int i = 0; i < 3; ++i) {
            if (!rgb[i].is<int>() || rgb[i].as<long>() < 0 ||
                rgb[i].as<long>() > 255) { valid = false; break; }
            txSequence[steps][i] = uint8_t(rgb[i].as<long>());
          }
          if (!valid) break;
          ++steps;
        }
      }
    }
  } else if (hasSymbols) {
    if (!body["symbols"].is<JsonArray>()) valid = false;
    else {
      JsonArrayConst array = body["symbols"].as<JsonArrayConst>();
      if (array.size() < 1 || array.size() > TX_MAX_STEPS) valid = false;
      else {
        for (JsonVariantConst entry : array) {
          long value = -1;
          if (entry.is<bool>()) value = entry.as<bool>() ? 1 : 0;
          else if (entry.is<int>()) value = entry.as<long>();
          if (value != 0 && value != 1) { valid = false; break; }
          const uint8_t* rgb = value ? onRgb : offRgb;
          txSequence[steps][0] = rgb[0];
          txSequence[steps][1] = rgb[1];
          txSequence[steps][2] = rgb[2];
          ++steps;
        }
      }
    }
  } else {
    const char* bits = body["bits"] | "";
    const size_t length = strlen(bits);
    if (length < 1 || length > TX_MAX_STEPS) valid = false;
    else {
      for (size_t i = 0; i < length; ++i) {
        if (bits[i] != '0' && bits[i] != '1') { valid = false; break; }
        const uint8_t* rgb = bits[i] == '1' ? onRgb : offRgb;
        txSequence[steps][0] = rgb[0];
        txSequence[steps][1] = rgb[1];
        txSequence[steps][2] = rgb[2];
        ++steps;
      }
    }
  }
  if (!valid || !steps) {
    http.send(400, "application/json",
              "{\"error\":\"invalid_tx_sequence\",\"max_steps\":256}");
    return;
  }
  const uint32_t totalSteps = uint32_t(steps) * uint32_t(repeat);
  const uint32_t durationMs = totalSteps * uint32_t(symbolMs);
  if (totalSteps > TX_MAX_TOTAL_STEPS || durationMs > TX_MAX_DURATION_MS) {
    http.send(400, "application/json",
              "{\"error\":\"tx_too_long\",\"max_total_steps\":1024,\"max_duration_ms\":60000}");
    return;
  }
  // 드라이버 확인과 TX 시작은 센서 태스크가 합니다.
  // The sensor task checks the driver and starts the TX.
  SensorJob job;
  job.type = SENSOR_JOB_TX_START;
  job.txSteps = steps;
  job.txRepeat = uint16_t(repeat);
  job.txSymbolMs = uint32_t(symbolMs);
  if (!runSensorJob(job)) {
    http.send(503, "application/json", "{\"error\":\"optical_busy\"}");
    return;
  }
  if (!job.ok) {
    if (job.errorKind == 3) {
      http.send(409, "application/json", "{\"error\":\"safe_mode\"}");
      return;
    }
    http.send(503, "application/json", "{\"error\":\"rgb_unavailable\"}");
    return;
  }
  JsonDocument doc;
  doc["status"] = "transmitting";
  doc["mode"] = "tx";
  doc["prior_mode"] = rgbModeName(job.priorMode);
  doc["steps"] = steps;
  doc["repeat"] = repeat;
  doc["symbols_total"] = totalSteps;
  doc["symbol_ms"] = symbolMs;
  doc["estimated_duration_ms"] = durationMs;
  String response;
  serializeJson(doc, response);
  http.send(202, "application/json", response);
}

void handleColorTxStop() {
  if (!authorizeDashboard(http)) return;
  if (!txActive.load()) {
    http.send(409, "application/json", "{\"error\":\"tx_not_active\"}");
    return;
  }
  txStopRequested.store(true);
  http.send(202, "application/json", "{\"status\":\"stopping\"}");
}
// =====================================================================
// 센서 태스크 스케줄러 / Sensor-task scheduler (I2C 단일 소유자)
// ---------------------------------------------------------------------
// 이 태스크 하나가 I2C 버스를 소유합니다. AHRS(10 ms), 외장 BLE
// 수신 비우기(10 ms), 전체 텔레메트리(200 ms), 광학 TX 심볼,
// HTTP SensorJob이 전부 여기서 순서대로 실행됩니다. 버스 잠금은
// 없습니다. 동시 접근 자체가 없기 때문입니다.
// 긴 대기(색상 적분, AT 응답 등)는 sensorWaitMs()로 기다리며,
// 그 사이 pumpSensorWork()가 AHRS/TX/수신을 계속 돌립니다.
// One task owns the I2C bus: AHRS (10 ms), BLE draining (10 ms),
// full telemetry (200 ms), optical TX symbols and HTTP SensorJobs
// all run here, in sequence. There is no bus lock because there is
// no concurrent access to lock against. Long waits use
// sensorWaitMs(), which keeps AHRS/TX/draining running meanwhile.
// =====================================================================
uint32_t nextAhrsMs = 0, nextDrainMs = 0, lastSampleStartMs = 0;
bool inTakeSample = false;  // 텔레메트리 구간 안인가 (재진입 방지)
bool inSensorJob = false;   // SensorJob 실행 중인가 (중첩 방지)

bool sensorJobSlotFree() { return sensorJobState.load() == 0; }

// SensorJob 실행 (센서 태스크 전용). 결과는 sensorJob에 적습니다.
// Execute one SensorJob (sensor task only); results go to sensorJob.
void executeSensorJob() {
  sensorJob.ok = false;
  sensorJob.errorKind = 0;
  sensorJob.persistError = false;
  // 안전모드가 켜진 뒤에 도착한 광학 명령은 거부합니다 (409).
  // (RTC/BLE 명령은 안전모드에서도 기존대로 허용합니다.)
  // Optical commands arriving after safe mode started: reject.
  if (safeMode.load() &&
      (sensorJob.type == SENSOR_JOB_COLOR_CONFIG ||
       sensorJob.type == SENSOR_JOB_COLOR_RESET ||
       sensorJob.type == SENSOR_JOB_RGB_MODE ||
       sensorJob.type == SENSOR_JOB_TX_START)) {
    sensorJob.errorKind = 3;  // safe_mode
    return;
  }
  switch (sensorJob.type) {
    case SENSOR_JOB_SAFE_ENTER: {
      // RGB 끄기 + 빨간 이중 깜빡임 시작 (setSafeMode가 맡김).
      if (rgbReady && !setColor(0, 0, 0)) rgbReady = false;
      safeStatusLedState.store(-1);
      applySafeStatusLed();
      sensorJob.ok = true;
      break;
    }
    case SENSOR_JOB_RTC_WRITE: {
      if (!ENABLE_RTC || !probe(DS3231_ADDR)) {
        sensorJob.errorKind = 1;
        break;
      }
      sensorJob.ok = writeRtcEpoch(sensorJob.epoch, sensorJob.localTime,
                                   sizeof(sensorJob.localTime));
      if (!sensorJob.ok) sensorJob.errorKind = 2;
      break;
    }
    case SENSOR_JOB_COLOR_CONFIG: {
      tcsGainCode.store(sensorJob.gainCode);
      tcsCycles.store(sensorJob.cycles);
      refreshTcsPersistedFlag();
      uint8_t actualGainCode = sensorJob.gainCode;
      uint16_t actualCycles = sensorJob.cycles;
      const bool present = probe(TCS3472_ADDR);
      if (!present) ++colorI2cErrors;
      const bool applied = present &&
          applyTcsConfigLocked(actualGainCode, actualCycles);
      if (!applied) {
        // Force a full re-init next sample; desired config stays pending.
        colorReady = false;
        tcsConfigApplied.store(false);
      }
      if (sensorJob.persist && !saveVlopConfig())
        sensorJob.persistError = true;
      sensorJob.actualGainCode = actualGainCode;
      sensorJob.actualCycles = actualCycles;
      sensorJob.chipId = colorChipId.load();
      sensorJob.ok = applied;
      break;
    }
    case SENSOR_JOB_COLOR_RESET: {
      uint8_t id = 0;
      const bool idOk = readReg(TCS3472_ADDR, TCS_COMMAND | TCS_ID, &id, 1);
      const char* model = idOk ? colorSensorModel(id) : nullptr;
      bool ok = false;
      uint8_t actualGainCode = tcsGainCode.load();
      uint16_t actualCycles = tcsCycles.load();
      if (model && tcsWrite(TCS_ENABLE, 0) && tcsWrite(TCS_ENABLE, TCS_PON)) {
        sensorWaitMs(3);  // PON warm-up before register access completes init.
        ok = applyTcsConfigLocked(actualGainCode, actualCycles);
      } else if (!idOk) {
        ++colorI2cErrors;
      }
      if (ok) {
        colorChipId = id;
        colorReady = true;
      } else {
        colorReady = false;
        tcsConfigApplied.store(false);
      }
      if (sensorJob.resetCounters) {
        colorSamplesValid.store(0);
        colorSamplesInvalid.store(0);
        colorSamplesSaturated.store(0);
        colorI2cErrors.store(0);
      }
      sensorJob.chipId = id;
      sensorJob.actualGainCode = actualGainCode;
      sensorJob.actualCycles = actualCycles;
      sensorJob.ok = ok;
      break;
    }
    case SENSOR_JOB_RGB_MODE: {
      if (!sensorJob.manual) {
        rgbMode.store(RGB_MODE_AUTO);
        sensorJob.ok = true;
        break;
      }
      if (!rgbReady) rgbReady = startRgbDriver();
      const bool applied = rgbReady &&
          setColor(sensorJob.rgb[0], sensorJob.rgb[1], sensorJob.rgb[2]);
      if (!applied) rgbReady = false;
      if (applied) {
        manualRgbPacked.store(
            packRgb(sensorJob.rgb[0], sensorJob.rgb[1], sensorJob.rgb[2]));
        manualBlankForSample.store(sensorJob.blankForSample);
        rgbMode.store(RGB_MODE_MANUAL);
      }
      sensorJob.ok = applied;
      break;
    }
    case SENSOR_JOB_TX_START: {
      if (!rgbReady) rgbReady = startRgbDriver();
      if (!rgbReady) break;
      txStepCount = sensorJob.txSteps;
      txRepeat = sensorJob.txRepeat;
      txSymbolMsCfg.store(sensorJob.txSymbolMs);
      txPriorMode = rgbMode.load();
      sensorJob.priorMode = txPriorMode;
      txSymbolsTotal.store(uint32_t(txStepCount) * txRepeat);
      txSymbolsSent.store(0);
      txStepIndex = 0;
      txRepeatIndex = 0;
      txStopRequested.store(false);
      txResult.store(1);
      txStartedMs.store(millis());
      txDeadlineMs = millis();
      txActive.store(true);
      rgbMode.store(RGB_MODE_TX);
      ledTestRequested.store(0);
      previewLedWhiteUntil.store(0);
      sensorJob.ok = true;
      opticalTxTick();  // 첫 심볼은 바로 보냅니다 / first symbol now
      break;
    }
    case SENSOR_JOB_BLE_SEND: {
      size_t sent = 0;
      sensorJob.ok = extBleEnsureReady() &&
                     extBleSendText(String(sensorJob.text), sent);
      sensorJob.sentBytes = sent;
      break;
    }
    case SENSOR_JOB_BLE_CLEAR: {
      drainBridge();  // FIFO에 남은 바이트까지 먼저 비우고 지웁니다
      if (extBleLock()) {
        extBleRxTextLen = 0;
        extBleRxText[0] = '\0';
        extBleRxTelemetryLen = 0;
        extBleRxTelemetryText[0] = '\0';
        extBleLineLen = 0;
        bleRxBytes = 0;
        extBleTxBytes = 0;
        extBleUnlock();
      }
      sensorJob.ok = true;
      break;
    }
    default:
      break;
  }
}

// 대기 중인 SensorJob을 실행합니다 (미뤄야 하면 다음 기회에).
// Run the pending SensorJob, unless it must defer: optical jobs wait
// out a colour integration, BLE sends wait out an AT exchange.
void runPendingSensorJob() {
  if (inSensorJob) return;
  const uint8_t state = sensorJobState.load();
  if (state == 4) {  // 핸들러가 취소한 작업은 버립니다
    sensorJobState.store(0);
    return;
  }
  if (state != 1) return;
  const SensorJobType type = sensorJob.type;
  const bool optical = type == SENSOR_JOB_COLOR_CONFIG ||
                       type == SENSOR_JOB_COLOR_RESET ||
                       type == SENSOR_JOB_RGB_MODE ||
                       type == SENSOR_JOB_TX_START ||
                       type == SENSOR_JOB_SAFE_ENTER;
  if (optical && opticalSectionActive) return;
  if (type == SENSOR_JOB_BLE_SEND && extBleTransactionDepth > 0) return;
  uint8_t expected = 1;
  if (!sensorJobState.compare_exchange_strong(expected, 2)) return;
  inSensorJob = true;
  executeSensorJob();
  inSensorJob = false;
  sensorJobState.store(3);
}

// HTTP 핸들러용: 작업을 맡기고 결과를 기다립니다.
// For HTTP handlers: hand over a job and wait for its result.
bool runSensorJob(SensorJob& job, uint32_t timeoutMs) {
  uint8_t expected = 0;
  if (!sensorJobState.compare_exchange_strong(expected, 5)) return false;
  sensorJob = job;
  sensorJobState.store(1);
  if (!samplingInTask.load()) {
    // 센서 태스크를 못 만든 경우: loop()가 소유자라 핸들러가 직접
    // 실행해도 겹치지 않습니다.
    // No sensor task: loop() is the owner, so running it here in the
    // handler still cannot interleave with anything.
    sensorJobState.store(2);
    inSensorJob = true;
    executeSensorJob();
    inSensorJob = false;
    job = sensorJob;
    sensorJobState.store(0);
    return true;
  }
  uint32_t deadlineMs = millis() + timeoutMs;
  for (;;) {
    const uint8_t state = sensorJobState.load();
    if (state == 3) {
      job = sensorJob;
      sensorJobState.store(0);
      return true;
    }
    if (sensorTimeDue(millis(), deadlineMs)) {
      if (state == 1) {
        // 아직 시작 전이면 취소합니다. 실행 중이면 끝날 때까지
        // 더 기다립니다 (결과를 버리면 칸이 막힙니다).
        // Cancel only before it starts; once running, keep waiting
        // so the slot is always released cleanly.
        uint8_t pending = 1;
        if (sensorJobState.compare_exchange_strong(pending, 4))
          return false;
        continue;
      }
      if (state == 2) {
        deadlineMs = millis() + timeoutMs;
        continue;
      }
      return false;
    }
    vTaskDelay(pdMS_TO_TICKS(2));
  }
}

// 할 일이 된 AHRS/TX/작업/수신을 한 번씩 돌립니다.
// Run whatever is due: AHRS step, TX symbol, SensorJob, BLE drain.
void pumpSensorWork() {
  uint32_t now = millis();
  const bool safe = safeMode.load();
  // 안전모드에서는 AHRS 융합을 멈춥니다. Safe mode pauses AHRS.
  if (!safe && mpuReady && ahrsCalibrated && sensorTimeDue(now, nextAhrsMs)) {
    // 밀린 스텝은 몰아서 하지 않습니다 (같은 IMU 값을 반복해서
    // 적분하면 자세가 튑니다). dt는 실측값으로 보정됩니다.
    // Missed steps are skipped, never caught up in a burst
    // (re-integrating the same IMU sample would jump the attitude);
    // the measured dt compensates.
    nextAhrsMs = now + AHRS_PERIOD_MS;
    ahrsStep();
    now = millis();
  }
  if (txActive.load() &&
      (txStopRequested.load() || sensorTimeDue(now, txDeadlineMs)))
    opticalTxTick();
  runPendingSensorJob();
  if (safe) applySafeStatusLed();  // 빨간 이중 깜빡임 패턴
  now = millis();
  // 안전모드에서는 BLE를 멈추므로 수신 비우기도 건너뜁니다.
  if (!safe && sensorTimeDue(now, nextDrainMs)) {
    nextDrainMs = now + 10;
    drainBridge();
  }
}

// 기다리는 동안에도 센서 작업을 계속 돌리는 대기입니다.
// Wait that keeps sensor work running instead of stalling it.
void sensorWaitMs(uint32_t ms) {
  const uint32_t deadlineMs = millis() + ms;
  for (;;) {
    pumpSensorWork();
    const int32_t remainMs = int32_t(deadlineMs - millis());
    if (remainMs <= 0) break;
    vTaskDelay(pdMS_TO_TICKS(remainMs < 5 ? remainMs : 5));
  }
}

void sensorSchedulerTick(bool allowSample) {
  pumpSensorWork();
  // 안전모드에서는 2초마다, 평소에는 200 ms마다 샘플링합니다.
  // 안전모드를 끄면 간격이 짧아져 바로 샘플링합니다.
  // Safe mode samples every 2 s, normally every 200 ms; leaving
  // safe mode shortens the interval, so sampling resumes at once.
  const uint32_t interval =
      safeMode.load() ? SAFE_SAMPLE_INTERVAL_MS : SAMPLE_INTERVAL_MS;
  if (allowSample && !inTakeSample &&
      millis() - lastSampleStartMs >= interval) {
    lastSampleStartMs = millis();
    inTakeSample = true;
    takeSample();
    inTakeSample = false;
  }
}

void sensorTask(void*) {
  lastSampleStartMs = publishedSampleMs;
  nextAhrsMs = millis();
  nextDrainMs = millis();
  for (;;) {
    sensorSchedulerTick(true);
    // 다음 할 일까지 잡니다 (최대 10 ms). 작업이 들어오면 늦어도
    // 10 ms 안에 실행됩니다.
    // Sleep until the next due item (at most 10 ms), so a submitted
    // SensorJob runs within 10 ms.
    const uint32_t now = millis();
    uint32_t waitMs = 10;
    const uint32_t nextSampleMs =
        lastSampleStartMs +
        (safeMode.load() ? SAFE_SAMPLE_INTERVAL_MS : SAMPLE_INTERVAL_MS);
    const uint32_t dues[] = {nextAhrsMs, nextDrainMs, nextSampleMs};
    for (uint32_t due : dues) {
      const int32_t diff = int32_t(due - now);
      if (diff <= 0) waitMs = 0;
      else if (uint32_t(diff) < waitMs) waitMs = uint32_t(diff);
    }
    if (txActive.load()) {
      const int32_t diff = int32_t(txDeadlineMs - now);
      if (diff <= 0) waitMs = 0;
      else if (uint32_t(diff) < waitMs) waitMs = uint32_t(diff);
    }
    vTaskDelay(pdMS_TO_TICKS(waitMs ? waitMs : 1));
  }
}


// ---- AHRS calibration endpoints (POST /api/v1/calib/*) ----
// All three are dashboard-only (authorizeDashboard, like /rtc and the
// colour endpoints) and never block: they arm a job the sensor
// task's 100 Hz AHRS step consumes, or compute from the running
// min/max tracker. They touch no I2C, only calibration state.
//  POST /api/v1/calib/gyro  — re-measure gyro bias, ~3 s, keep the
//    satellite still. Body: {} . 202 {"job_id":N,"status":"running"}
//  POST /api/v1/calib/accel — one 6-face sample, ~1 s still, with the
//    named face DOWN. Body {"face":"px"|"nx"|"py"|"ny"|"pz"|"nz"} or
//    ?face=px. All six faces -> offset/scale computed + NVS-saved.
//  POST /api/v1/calib/mag   — Body {"action":"start"|"save"|"reset"}.
//    start: clear the min/max tracker, then rotate the satellite
//    through all orientations. save: compute hard-iron offset +
//    soft-iron scale from the tracker and persist to NVS. reset:
//    clear the stored mag calibration.
//  GET  /api/v1/calib/status — job state, imu{model,who_am_i,
//    has_magnetometer,filter,status}, per-face progress, offsets,
//    scales, mag spans, still flag, measured Fusion rate, safe_mode,
//    tof{offset_mm,calibrated} and cds{dark_v[4],calibrated}.
//  POST /api/v1/calib/tof — ToF offset: {"action":"set",
//    "reference_mm":N} or {"action":"reset"} (see handleCalibTof).
//  POST /api/v1/calib/cds — CdS dark baseline: {"action":"capture"}
//    (sensors covered) or {"action":"reset"} (see handleCalibCds).
//  POST /api/v1/color/white/reset — clear stored white reference.
bool calibMutexTake() {
  return !ahrsStateMutex || xSemaphoreTake(ahrsStateMutex, pdMS_TO_TICKS(100)) == pdTRUE;
}
void calibMutexGive() { if (ahrsStateMutex) xSemaphoreGive(ahrsStateMutex); }

void handleCalibGyro() {
  if (!authorizeDashboard(http)) return;
  if (rejectIfSafeMode()) return;  // 안전모드에서는 거부 (409)
  if (!mpuReady || !ahrsCalibrated) {
    http.send(503, "application/json", "{\"error\":\"ahrs_unavailable\"}");
    return;
  }
  if (!calibMutexTake()) { http.send(503, "text/plain", "attitude_busy"); return; }
  if (calibJob != CALIB_JOB_NONE) {
    calibMutexGive();
    http.send(409, "application/json", "{\"error\":\"calib_busy\"}");
    return;
  }
  calibJob = CALIB_JOB_GYRO;
  calibJobStartMs = millis();
  calibSamples = 0;
  calibSum[0] = calibSum[1] = calibSum[2] = 0;
  calibSumSq[0] = calibSumSq[1] = calibSumSq[2] = 0;
  calibJobId = calibNextJobId++;
  setCalibStatus("running");
  calibMutexGive();
  const String r = String("{\"job_id\":") + calibJobId + ",\"status\":\"running\"}";
  http.send(202, "application/json", r);
}

int calibFaceFromString(const String& f) {
  if (f == "px" || f == "+x") return 0;
  if (f == "nx" || f == "-x") return 1;
  if (f == "py" || f == "+y") return 2;
  if (f == "ny" || f == "-y") return 3;
  if (f == "pz" || f == "+z") return 4;
  if (f == "nz" || f == "-z") return 5;
  return -1;
}

void handleCalibAccel() {
  if (!authorizeDashboard(http)) return;
  if (rejectIfSafeMode()) return;  // 안전모드에서는 거부 (409)
  if (!mpuReady || !ahrsCalibrated) {
    http.send(503, "application/json", "{\"error\":\"ahrs_unavailable\"}");
    return;
  }
  String face = http.arg("face");
  if (face.isEmpty() && http.hasArg("plain") && http.arg("plain").length()) {
    JsonDocument body;
    if (deserializeJson(body, http.arg("plain")) == DeserializationError::Ok &&
        !body["face"].isNull()) face = body["face"].as<String>();
  }
  const int f = calibFaceFromString(face);
  if (f < 0) {
    http.send(400, "application/json", "{\"error\":\"invalid_face\"}");
    return;
  }
  if (!calibMutexTake()) { http.send(503, "text/plain", "attitude_busy"); return; }
  if (calibJob != CALIB_JOB_NONE) {
    calibMutexGive();
    http.send(409, "application/json", "{\"error\":\"calib_busy\"}");
    return;
  }
  calibJob = CALIB_JOB_ACCEL_FACE;
  calibFace = f;
  calibJobStartMs = millis();
  calibSamples = 0;
  calibSum[0] = calibSum[1] = calibSum[2] = 0;
  calibSumSq[0] = calibSumSq[1] = calibSumSq[2] = 0;
  calibJobId = calibNextJobId++;
  setCalibStatus("running");
  calibMutexGive();
  const String r = String("{\"job_id\":") + calibJobId + ",\"face\":\"" + face +
                   "\",\"status\":\"running\"}";
  http.send(202, "application/json", r);
}

void handleCalibMag() {
  if (!authorizeDashboard(http)) return;
  if (rejectIfSafeMode()) return;  // 안전모드에서는 거부 (409)
  if (imuModel() == ImuModel::Mpu6500) {
    // MPU6500에는 지자기(AK8963)가 없어 보정할 것이 없습니다.
    // 성공한 척하지 않고 사유와 함께 409로 거부합니다.
    // (자이로·가속도 보정은 6500에서도 그대로 동작합니다.)
    // MPU6500 has no magnetometer (no AK8963), so there is
    // nothing to calibrate: reject with 409 and the reason
    // instead of faking success. Gyro/accel calibration still
    // works on MPU6500.
    http.send(409, "application/json",
              "{\"error\":\"magnetometer_not_present\",\"model\":\"MPU6500\","
              "\"has_magnetometer\":false,"
              "\"reason\":\"MPU6500 has no magnetometer (no AK8963); "
              "mag calibration is not available\"}");
    return;
  }
  if (!mpuReady) {
    http.send(503, "application/json", "{\"error\":\"ahrs_unavailable\"}");
    return;
  }
  String action = http.arg("action");
  if (action.isEmpty() && http.hasArg("plain") && http.arg("plain").length()) {
    JsonDocument body;
    if (deserializeJson(body, http.arg("plain")) == DeserializationError::Ok &&
        !body["action"].isNull()) action = body["action"].as<String>();
  }
  if (action != "start" && action != "save" && action != "reset") {
    http.send(400, "application/json", "{\"error\":\"invalid_action\"}");
    return;
  }
  if (!calibMutexTake()) { http.send(503, "text/plain", "attitude_busy"); return; }
  String response;
  if (action == "start") {
    magMinMaxSeeded = false;
    calibMagActive = true;
    setCalibStatus("mag_collecting");
    response = "{\"action\":\"start\",\"status\":\"mag_collecting\"}";
  } else if (action == "reset") {
    for (int i = 0; i < 3; ++i) { magOffsetCounts[i] = 0; magScale[i] = 1; }
    magFieldUt = 0;
    ahrsCalibFlags &= ~CALIB_MAG;
    magMinMaxSeeded = false;
    calibMagActive = false;
    saveAhrsCalib();
    setCalibStatus("idle");
    response = "{\"action\":\"reset\",\"status\":\"idle\"}";
  } else {  // save
    bool ok = magMinMaxSeeded;
    float span[3] = {0, 0, 0};
    if (ok) {
      for (int i = 0; i < 3; ++i) {
        span[i] = magMaxCounts[i] - magMinCounts[i];
        if (span[i] <= MAG_RANGE_MIN_COUNTS) ok = false;
      }
    }
    if (!ok) {
      calibMutexGive();
      http.send(409, "application/json", "{\"error\":\"mag_span_too_small\"}");
      return;
    }
    const float avg = (span[0] + span[1] + span[2]) / 3.f;
    for (int i = 0; i < 3; ++i) {
      magOffsetCounts[i] = (magMaxCounts[i] + magMinCounts[i]) / 2.f;
      magScale[i] = constrain(avg / span[i], 0.5f, 2.f);
    }
    ahrsCalibFlags |= CALIB_MAG;
    calibMagActive = false;
    saveAhrsCalib();
    setCalibStatus("done");
    char buf[192];
    snprintf(buf, sizeof(buf),
             "{\"action\":\"save\",\"status\":\"done\",\"mag_offset_counts\":[%.1f,%.1f,%.1f],"
             "\"mag_scale\":[%.3f,%.3f,%.3f]}",
             magOffsetCounts[0], magOffsetCounts[1], magOffsetCounts[2],
             magScale[0], magScale[1], magScale[2]);
    response = buf;
  }
  calibMutexGive();
  http.send(200, "application/json", response);
}

void handleCalibStatus() {
  if (!authorizeApi(http)) return;
  if (!calibMutexTake()) { http.send(503, "text/plain", "attitude_busy"); return; }
  // 모델 정보: raw T줄 152칸은 그대로라, 대시보드는 이 JSON의
  // imu 객체로 모델을 압니다 (안전모드에서도 응답합니다).
  // Model identity: the raw T line keeps 152 fields, so the
  // dashboard learns the model from this JSON imu object
  // (answered in safe mode too). Unknown chip -> model null.
  const uint8_t who = imuWhoAmI.load();
  const ImuModel model = imuModelFromWhoAmI(who);
  const char* modelName = imuModelName(model);
  const char* filterName = imuFusionFilterName(model);
  char modelJson[16], filterJson[20];
  if (modelName) snprintf(modelJson, sizeof(modelJson), "\"%s\"", modelName);
  else snprintf(modelJson, sizeof(modelJson), "null");
  if (filterName) snprintf(filterJson, sizeof(filterJson), "\"%s\"", filterName);
  else snprintf(filterJson, sizeof(filterJson), "null");
  char buf[1152];
  snprintf(buf, sizeof(buf),
           "{\"schema\":\"mira.cam-v1.calib\",\"job_id\":%lu,\"job\":%d,\"status\":\"%s\","
           "\"still\":%s,\"fusion_rate_hz\":%.1f,\"safe_mode\":%s,"
           "\"imu\":{\"model\":%s,\"who_am_i\":%u,\"has_magnetometer\":%s,"
           "\"filter\":%s,\"status\":\"%s\"},"
           "\"gyro\":{\"calibrated\":%s,\"bias_dps\":[%.3f,%.3f,%.3f]},"
           "\"accel\":{\"calibrated\":%s,\"faces_done\":[%s,%s,%s,%s,%s,%s],"
           "\"offset_g\":[%.4f,%.4f,%.4f],\"scale\":[%.4f,%.4f,%.4f]},"
           "\"mag\":{\"calibrated\":%s,\"collecting\":%s,\"span_counts\":[%.0f,%.0f,%.0f],"
           "\"offset_counts\":[%.1f,%.1f,%.1f],\"scale\":[%.3f,%.3f,%.3f],\"field_ut\":%.1f},"
           "\"tof\":{\"offset_mm\":%d,\"calibrated\":%s},"
           "\"cds\":{\"dark_v\":[%.3f,%.3f,%.3f,%.3f],\"calibrated\":%s}}",
           (unsigned long)calibJobId, int(calibJob), calibStatus,
           ahrsStill ? "true" : "false", ahrsRateHz,
           safeMode.load() ? "true" : "false",
           modelJson, unsigned(who),
           imuModelHasMagnetometer(model) ? "true" : "false",
           filterJson, imuStatus,
           (ahrsCalibFlags & CALIB_GYRO) ? "true" : "false",
           gyroBiasRadS[0] * RAD_TO_DPS, gyroBiasRadS[1] * RAD_TO_DPS, gyroBiasRadS[2] * RAD_TO_DPS,
           (ahrsCalibFlags & CALIB_ACCEL) ? "true" : "false",
           calibFaceDone[0] ? "true" : "false", calibFaceDone[1] ? "true" : "false",
           calibFaceDone[2] ? "true" : "false", calibFaceDone[3] ? "true" : "false",
           calibFaceDone[4] ? "true" : "false", calibFaceDone[5] ? "true" : "false",
           accelOffsetG[0], accelOffsetG[1], accelOffsetG[2],
           accelScale[0], accelScale[1], accelScale[2],
           (imuModelHasMagnetometer(model) && ahrsMagCalibrated()) ? "true" : "false",
           calibMagActive ? "true" : "false",
           magMinMaxSeeded ? magMaxCounts[0] - magMinCounts[0] : 0.f,
           magMinMaxSeeded ? magMaxCounts[1] - magMinCounts[1] : 0.f,
           magMinMaxSeeded ? magMaxCounts[2] - magMinCounts[2] : 0.f,
           magOffsetCounts[0], magOffsetCounts[1], magOffsetCounts[2],
           magScale[0], magScale[1], magScale[2], magFieldUt,
           tofOffsetMm.load(), tofCalibrated.load() ? "true" : "false",
           cdsDarkV[0].load(), cdsDarkV[1].load(),
           cdsDarkV[2].load(), cdsDarkV[3].load(),
           cdsDarkCalibrated.load() ? "true" : "false");
  calibMutexGive();
  http.send(200, "application/json", buf);
}

// POST /api/v1/calib/tof — 거리센서 오프셋 보정 / ToF offset.
//   {"action":"set","reference_mm":500} : 자로 잰 실제 거리(mm)를
//     보내면, 최근 센서 원값과의 차이를 오프셋으로 저장합니다.
//     예) 센서 480, 실제 500 -> 오프셋 +20, 이후 480+20=500 표시.
//   {"action":"reset"} : 오프셋을 지웁니다 (0으로).
//   최근 유효 측정값이 없으면 409 {"error":"tof_no_reading"}.
//   set: offset = reference_mm - latest raw reading, saved to NVS.
//   reset clears it. 409 when there is no recent valid reading.
void handleCalibTof() {
  if (!authorizeDashboard(http)) return;
  if (rejectIfSafeMode()) return;  // 안전모드에서는 거부 (409)
  JsonDocument body;
  String action = http.arg("action");
  long referenceMm = http.arg("reference_mm").toInt();
  if (http.hasArg("plain") && http.arg("plain").length() &&
      deserializeJson(body, http.arg("plain")) == DeserializationError::Ok) {
    if (!body["action"].isNull()) action = body["action"].as<String>();
    if (!body["reference_mm"].isNull()) referenceMm = body["reference_mm"].as<long>();
  }
  if (action == "reset") {
    tofOffsetMm.store(0);
    tofCalibrated.store(false);
    if (!saveTofCalib()) {
      http.send(500, "application/json", "{\"error\":\"storage_error\"}");
      return;
    }
    http.send(200, "application/json",
              "{\"action\":\"reset\",\"offset_mm\":0,\"calibrated\":false}");
    return;
  }
  if (action != "set") {
    http.send(400, "application/json", "{\"error\":\"invalid_action\"}");
    return;
  }
  if (referenceMm < 0 || referenceMm > 3000) {
    http.send(400, "application/json", "{\"error\":\"invalid_reference\"}");
    return;
  }
  const int rawMm = lastTofRawMm.load();
  const bool fresh = rawMm >= 100 && rawMm <= 1800 &&
                     millis() - lastTofMs.load() < 5000;
  if (!fresh) {
    http.send(409, "application/json", "{\"error\":\"tof_no_reading\"}");
    return;
  }
  const int offset = int(referenceMm) - rawMm;
  tofOffsetMm.store(offset);
  tofCalibrated.store(true);
  if (!saveTofCalib()) {
    http.send(500, "application/json", "{\"error\":\"storage_error\"}");
    return;
  }
  char buf[128];
  snprintf(buf, sizeof(buf),
           "{\"action\":\"set\",\"offset_mm\":%d,\"calibrated\":true,"
           "\"raw_mm\":%d,\"reference_mm\":%ld}",
           offset, rawMm, referenceMm);
  http.send(200, "application/json", buf);
}

// POST /api/v1/calib/cds — CdS 암전류(다크) 보정 / CdS dark baseline.
//   {"action":"capture"} : 센서 4개를 모두 가린 상태에서 누르면,
//     지금 원값을 채널별 베이스라인으로 저장합니다. 이후 표시값은
//     원값에서 베이스라인을 뺀 값입니다 (0 미만 방지).
//   {"action":"reset"} : 베이스라인을 지웁니다.
//   최근 CdS 값이 없으면 409 {"error":"cds_no_reading"}.
//   capture stores the current raw volts (sensors covered) as the
//   per-channel baseline; reset clears it. 409 with no recent data.
void handleCalibCds() {
  if (!authorizeDashboard(http)) return;
  if (rejectIfSafeMode()) return;  // 안전모드에서는 거부 (409)
  JsonDocument body;
  String action = http.arg("action");
  if (http.hasArg("plain") && http.arg("plain").length() &&
      deserializeJson(body, http.arg("plain")) == DeserializationError::Ok &&
      !body["action"].isNull()) action = body["action"].as<String>();
  if (action == "reset") {
    for (int i = 0; i < 4; ++i) cdsDarkV[i].store(0.f);
    cdsDarkCalibrated.store(false);
    if (!saveCdsCalib()) {
      http.send(500, "application/json", "{\"error\":\"storage_error\"}");
      return;
    }
    http.send(200, "application/json",
              "{\"action\":\"reset\",\"dark_v\":[0,0,0,0],\"calibrated\":false}");
    return;
  }
  if (action != "capture") {
    http.send(400, "application/json", "{\"error\":\"invalid_action\"}");
    return;
  }
  bool fresh = millis() - lastCdsMs.load() < 5000;
  for (int i = 0; i < 4; ++i)
    if (!lastCdsValid[i].load()) fresh = false;
  if (!fresh) {
    http.send(409, "application/json", "{\"error\":\"cds_no_reading\"}");
    return;
  }
  for (int i = 0; i < 4; ++i) cdsDarkV[i].store(lastCdsRawV[i].load());
  cdsDarkCalibrated.store(true);
  if (!saveCdsCalib()) {
    http.send(500, "application/json", "{\"error\":\"storage_error\"}");
    return;
  }
  char buf[160];
  snprintf(buf, sizeof(buf),
           "{\"action\":\"capture\",\"dark_v\":[%.3f,%.3f,%.3f,%.3f],"
           "\"calibrated\":true}",
           cdsDarkV[0].load(), cdsDarkV[1].load(),
           cdsDarkV[2].load(), cdsDarkV[3].load());
  http.send(200, "application/json", buf);
}

// POST /api/v1/color/white/reset — 흰색 보정 초기화.
// 저장된 흰색 기준(NVS mira-color/white-v1)을 지웁니다. 기존
// /color/reset은 센서 재초기화라 흰색 기준을 지우지 않으므로,
// 초기화 전용 경로를 따로 둡니다.
// Clears the stored white reference. (/color/reset only re-inits
// the sensor; it does not clear the white calibration.)
void handleWhiteReset() {
  if (!authorizeDashboard(http)) return;
  if (rejectIfSafeMode()) return;  // 안전모드에서는 거부 (409)
  Preferences nvs;
  // 저장된 값이 원래 없어도 초기화는 성공으로 봅니다.
  // Nothing stored is still a successful reset.
  if (!nvs.begin("mira-color") ||
      (nvs.isKey("white-v1") && !nvs.remove("white-v1"))) {
    http.send(500, "application/json", "{\"error\":\"storage_error\"}");
    return;
  }
  storedWhite = WhiteReference{};
  whiteStatus = "idle";
  http.send(200, "application/json", "{\"ok\":true,\"stored\":false}");
}

// ---- 외장 블루투스 API / External BLE API ----
//  GET  /api/v1/ble/ext/status  상태 + 최근 수신 텍스트 (읽기 전용)
//       {"enabled":bool,"ready":bool,"connected_pin_high":bool,
//        "rx_bytes":n,"tx_bytes":n,"last_rx_text":"상대 텍스트만",
//        "last_rx_telemetry_text":"MIRA1 줄만","baud":9600,
//        "name":"MIRA-A01","role":"client","state":"connected",
//        "connected":bool,"peer_address":"5C:..."|null,"rssi":n|null,
//        "satellite_role":"mother"|"slave","collector":bool,
//        "desired_name":"MIRA-A01","role_source":"nvs"|"default",
//        "peer_name":"MIRA-B01"|null,"rssi_age_ms":n|null,
//        "connect_requested":bool,"module_address":"5C:..."|null,
//        "satellite_id":"MIRA-A01"}
//       name/role은 모듈이 AT+INFO?로 알려준 실제 값입니다 (모르면
//       원하는 설정값). satellite_role/collector/desired_name은
//       원하는 설정값이라, 역할 변경 직후에는 실제 값과 잠깐 다를
//       수 있습니다. peer_name/peer_address/rssi는 연결 전에도 최근
//       스캔 후보 값을 보여줍니다 (서브 위성은 프레임 이름만, rssi는
//       null). 후보가 오래됐는지는 rssi_age_ms로 대시보드가 판단합니다.
//       연결 중 rssi는 연결 직전 스캔값이라 갱신되지 않습니다.
//  POST /api/v1/ble/ext/connect {}     연결 버튼: connect_requested=true
//       메인 위성은 다음 스캔 후보에 연결하고, 서브 위성은 광고를
//       유지/다시 켭니다. 응답 {"ok":true,"connect_requested":true,
//       "connected":bool} (connected는 지금 이 순간의 상태).
//  POST /api/v1/ble/ext/disconnect {}  끊기 버튼: connect_requested=false
//       연결 중이면 샘플러가 AT+DISCONNECT를 시도하고, 이후 자동
//       재연결하지 않습니다. 서브 위성은 광고도 끕니다(AT+ADVOFF,
//       실물 미확인). 응답 {"ok":true,"connect_requested":false,
//       "connected":bool}.
//  POST /api/v1/ble/ext/role    {"role":"mother"|"slave","name":"MIRA-XXX"}
//       name은 생략 가능 (생략하거나 옛 기본 이름 MIRA-A01/MIRA-B01
//       이면 ESP32 MAC 기반 자동 고유 이름 MIRA-XXX 사용).
//       NVS에 저장하고 샘플러가 모듈에 반영합니다 (연결 중이면 해제
//       후 전환). 응답 {"ok":true,"role":"mother","name":"MIRA-XXX",
//       "collector":true}. 잘못된 role/name은 400 {"ok":false,...}.
//  POST /api/v1/ble/ext/name    {"name":"MIRA-XXX"}
//       이름만 변경하고 현재 역할은 유지합니다 (옛 기본 이름은
//       자동 고유 이름으로 교체). NVS에 저장하고
//       샘플러가 모듈에 반영합니다. 응답 {"ok":true,"name":...,
//       "role":"mother"|"slave","collector":bool}.
//  POST /api/v1/ble/ext/send    {"text":"..."} 를 모듈로 송신
//       {"ok":bool,"sent_bytes":n}
//  POST /api/v1/ble/ext/clear   수신 버퍼·카운터 초기화 {"ok":true}
// 인증은 기존 패턴 그대로입니다: 읽기는 authorizeApi(대시보드 세션
// 쿠키 또는 Basic), 명령(POST)은 authorizeDashboard(대시보드 세션
// 전용)입니다. 보낼 때 줄바꿈은 자동으로 붙이지 않습니다.
// AT 명령은 text 끝에 CR을 직접 넣으세요 (예: "AT\r"). 연결 중에는
// 보낸 글자가 상대 위성에게 그대로 갑니다 (BYPASS).
void handleExtBleStatus() {
  if (!authorizeApi(http)) return;
  // I2C는 만지지 않습니다. 연결 핀은 샘플러가 캐시한 최근 값이고,
  // 브리지 재초기화는 extBleTick이 10초마다 시도합니다.
  // No I2C here: the pin value is the sampler's cached reading and
  // extBleTick retries bridge init every 10 s.
  const bool ready = bleReady.load();
  // 버퍼와 카운터는 잠그고 복사합니다 (샘플러가 수신 중일 수 있음).
  String lastRx, lastRxTelemetry, name, state, peerAddress, peerName, moduleAddress;
  char autoName[9];
  autoBleName(autoName, sizeof(autoName));
  String desiredName = autoName;  // 잠금 실패 시 자동 이름
  uint32_t rxBytes = 0, txBytes = 0;
  char role = 0;
  bool connected = false, hasRssi = false, hasCandidate = false;
  bool configMatched = false;
  ExtBleScanState scanState = EXT_SCAN_IDLE;
  bool collector = BLE_COLLECT_PEERS, roleFromNvs = false;
  bool connectRequested = false;
  int rssi = 0;
  uint32_t candidateMs = 0;
  if (extBleLock()) {
    lastRx = extBleRxText;
    lastRxTelemetry = extBleRxTelemetryText;
    rxBytes = bleRxBytes;
    txBytes = extBleTxBytes;
    collector = extBleCollector;
    desiredName = extBleDesiredName;
    roleFromNvs = extBleRoleFromNvs;
    name = extBleInfo.valid ? extBleInfo.name : extBleDesiredName;
    role = extBleInfo.valid ? extBleInfo.role : (collector ? 'C' : 'S');
    if (extBleInfo.valid) moduleAddress = extBleInfo.address;
    state = extBleState;
    connected = extPeerConnected;
    configMatched = extBleConfigMatched;
    scanState = extScanState;
    connectRequested = extBleConnectRequested;
    // 상대 이름: 프레임 이름 > 최근 후보 이름 > 연결 때 기록한 이름.
    if (extPeerHasFrame && extPeerFrame.name[0])
      peerName = extPeerFrame.name;
    else if (!connected && extHasLastCandidate)
      peerName = extLastCandidate.name;
    else if (extPeerName[0])
      peerName = extPeerName;
    else if (extHasLastCandidate)
      peerName = extLastCandidate.name;
    // 상대 주소: 연결 중이면 연결 알림 주소, 아니면 최근 후보 주소.
    char candidateAddress[18] = "";
    if (extHasLastCandidate)
      extble::formatMacAddress(extLastCandidate.mac12, candidateAddress,
                               sizeof(candidateAddress));
    if (!connected && candidateAddress[0])
      peerAddress = candidateAddress;
    else if (extPeerAddress[0])
      peerAddress = extPeerAddress;
    else if (candidateAddress[0])
      peerAddress = candidateAddress;
    // 신호 세기: 최근 스캔값 우선. 연결 중이면 연결 직전 값입니다.
    if (extHasLastCandidate) {
      hasCandidate = true;
      hasRssi = true;
      rssi = extLastCandidate.rssi;
      candidateMs = extLastCandidateMs;
    } else {
      hasRssi = extPeerHasRssi;
      rssi = extPeerRssi;
    }
    extBleUnlock();
  }
  JsonDocument doc;
  doc["enabled"] = ENABLE_EXTERNAL_BLE;
  doc["ready"] = ready;
  doc["connected_pin_high"] = ready && extBlePinHighCache.load();
  doc["rx_bytes"] = rxBytes;
  doc["tx_bytes"] = txBytes;
  doc["last_rx_text"] = lastRx;  // 상대 텍스트만 (텔레메트리 제외)
  doc["last_rx_telemetry_text"] = lastRxTelemetry;  // MIRA1 줄만
  doc["baud"] = BLE_UART_BAUD;
  doc["name"] = name;
  doc["role"] = role == 'C' ? "client" : role == 'M' ? "multicon" : "server";
  doc["state"] = state;
  doc["connected"] = connected;
  if (peerAddress.length()) doc["peer_address"] = peerAddress;
  else doc["peer_address"] = nullptr;
  if (hasRssi) doc["rssi"] = rssi;
  else doc["rssi"] = nullptr;
  doc["satellite_role"] = extble::roleWord(collector);
  doc["collector"] = collector;
  doc["desired_name"] = desiredName;
  doc["role_source"] = roleFromNvs ? "nvs" : "default";
  if (peerName.length()) doc["peer_name"] = peerName;
  else doc["peer_name"] = nullptr;
  // 후보를 본 지 얼마나 됐는지. 오래된 값인지는 대시보드가 판단합니다.
  if (hasCandidate) doc["rssi_age_ms"] = millis() - candidateMs;
  else doc["rssi_age_ms"] = nullptr;
  doc["connect_requested"] = connectRequested;
  // 진단용: 모듈 이름/역할이 원하는 값과 같은지, 지금 스캔 상태인지.
  // false면 모듈이 반대 역할이라 스캔/광고가 안 되는 상태입니다.
  // Diagnostics: whether the module config matches, and scan state.
  doc["config_matched"] = configMatched;
  doc["scan_state"] = scanState == EXT_SCANNING ? "scanning"
                      : scanState == EXT_STOPPING ? "stopping"
                      : scanState == EXT_CONNECTING ? "connecting"
                                                     : "idle";
  if (moduleAddress.length()) doc["module_address"] = moduleAddress;
  else doc["module_address"] = nullptr;
  doc["satellite_id"] = desiredName;  // 내 위성 이름 (광고 이름)
  // 위성 고유번호: ESP32 MAC에서 만든 3자리. 이름/AP 이름 뒤 접미사와
  // 같아서, 두 대시보드가 같은 위성을 보고 있는지 바로 구분됩니다.
  // Per-satellite UID: the same 3-digit suffix used in the BLE/AP
  // names, so two dashboards on one satellite are easy to spot.
  uint8_t mac[6];
  if (readSatelliteMac(mac)) {
    char uid[4];
    snprintf(uid, sizeof(uid), "%03X",
             unsigned(extble::autoIdentitySuffix(mac)));
    doc["satellite_uid"] = uid;
  } else {
    doc["satellite_uid"] = nullptr;
  }
  String response;
  serializeJson(doc, response);
  http.send(200, "application/json", response);
}

// 대시보드 연결 버튼. 여기서는 "연결해 달라"는 표시만 하고, 실제
// AT 명령(스캔 후보 연결/광고 켜기)은 샘플러(extBleTick)가 보냅니다.
// 메인 위성은 스캔을 바로 다시 시작하게 해서 빨리 연결합니다.
// 서브 위성은 광고를 유지하는 것이 연결 준비라서, 끊기 버튼으로
// 꺼 둔 광고만 다시 켭니다. 본문 {}는 읽지 않습니다.
// Dashboard connect button: set the request flag; the sampler acts.
void handleExtBleConnect() {
  if (!authorizeDashboard(http)) return;
  // 브리지가 아직 준비 안 됐으면 extBleTick이 초기화를 이어서 합니다.
  // If the bridge is not ready yet, extBleTick keeps retrying init.
  bool connected = false;
  if (extBleLock()) {
    extBleConnectRequested = true;
    extBleDisconnectPending = false;
    connected = extPeerConnected;
    if (extBleCollector) {
      // 대기 중이었으면 바로 스캔해서 후보에 연결하게 합니다.
      if (extScanState == EXT_SCAN_IDLE) extNextScanMs = millis();
    } else if (extBleAdvOff) {
      extBleAdvOff = false;
      extBleAdvOffApplied = false;
      extBleAdvOnPending = true;  // 샘플러가 AT+ADVON을 보냅니다
    }
    extBleUnlock();
  }
  Serial.println("External BLE: connect requested from dashboard");
  JsonDocument doc;
  doc["ok"] = true;
  doc["connect_requested"] = true;
  doc["connected"] = connected;
  String response;
  serializeJson(doc, response);
  http.send(200, "application/json", response);
}

// 대시보드 연결끊기 버튼. connect_requested를 끄면 이후 자동 재연결은
// 없습니다. 연결 중이면 샘플러가 AT+DISCONNECT를 시도합니다 (AT/BYPASS
// 핀이 Low면 안 끊길 수 있어 실물 확인 필요). 스캔은 계속해서 상대
// 이름·신호 세기는 계속 갱신됩니다. 서브 위성은 들어오는 연결을 막을
// 수 없어 광고까지 끕니다 (AT+ADVOFF, 실물 미확인). 본문 {}는 안 읽습니다.
// Dashboard disconnect button: clear the request; sampler disconnects.
void handleExtBleDisconnect() {
  if (!authorizeDashboard(http)) return;
  bool connected = false;
  if (extBleLock()) {
    extBleConnectRequested = false;
    extBleAdvOnPending = false;
    extBleDisconnectPending = true;  // 샘플러가 처리합니다
    connected = extPeerConnected;
    if (!extBleCollector) extBleAdvOff = true;  // 서브: 광고도 끄기
    extBleUnlock();
  }
  Serial.println("External BLE: disconnect requested from dashboard");
  JsonDocument doc;
  doc["ok"] = true;
  doc["connect_requested"] = false;
  doc["connected"] = connected;
  String response;
  serializeJson(doc, response);
  http.send(200, "application/json", response);
}

// 역할(메인 위성/서브 위성)과 이름을 바꿉니다. 여기서는 검증하고 NVS에
// 저장한 뒤 "반영 대기" 표시만 합니다. 실제 AT 명령은 샘플러
// (extBleTick)가 보내므로 스캔/프레임 송신과 섞이지 않습니다.
// Change role/name: validate, save to NVS, mark pending. The sampler
// sends the AT commands, so they never mix with scanning/frames.
void handleExtBleRole() {
  if (!authorizeDashboard(http)) return;
  JsonDocument body;
  if (!http.hasArg("plain") || !http.arg("plain").length() ||
      deserializeJson(body, http.arg("plain")) != DeserializationError::Ok) {
    http.send(400, "application/json",
              "{\"ok\":false,\"error\":\"invalid_json\"}");
    return;
  }
  bool collector = false;
  const char* roleText = body["role"].as<const char*>();
  if (!extble::parseRoleWord(roleText, collector)) {
    http.send(400, "application/json",
              "{\"ok\":false,\"error\":\"invalid_role\"}");
    return;
  }
  // name을 생략하거나 옛 기본 이름(MIRA-A01/MIRA-B01)이 오면
  // 자동 고유 이름을 씁니다. 대시보드가 역할 변경 때 옛 기본
  // 이름을 함께 보내도 모든 위성이 같은 이름으로 돌아가지
  // 않습니다. 사용자가 직접 정한 다른 이름은 그대로 씁니다.
  // An omitted name, or a legacy default name sent by the
  // dashboard on a role change, becomes the automatic
  // per-satellite name; any other user-chosen name is kept.
  char autoName[9];
  autoBleName(autoName, sizeof(autoName));
  const char* name = autoName;
  if (!body["name"].isNull()) {
    const char* requested = body["name"].as<const char*>();
    if (!extble::isValidSatelliteName(requested)) {
      http.send(400, "application/json",
                "{\"ok\":false,\"error\":\"invalid_name\"}");
      return;
    }
    if (!extble::isLegacyDefaultName(requested)) name = requested;
  }
  if (!saveExtBleRole(collector, name)) {
    http.send(500, "application/json",
              "{\"ok\":false,\"error\":\"nvs_save_failed\"}");
    return;
  }
  // 잠금을 못 잡으면 원하는 역할이 안 바뀌는데도 성공으로 답하던
  // 문제가 있었습니다. 그때는 실패로 알려 대시보드가 다시 시도하게
  // 합니다. / If the lock fails the desired role would stay old
  // while we answered ok; report failure so the dashboard retries.
  bool roleLocked = false;
  for (int i = 0; i < 5 && !roleLocked; ++i) {
    roleLocked = extBleLock();
    if (!roleLocked) delay(20);
  }
  if (!roleLocked) {
    http.send(503, "application/json",
              "{\"ok\":false,\"error\":\"ble_busy\"}");
    return;
  }
  {
    extBleCollector = collector;
    snprintf(extBleDesiredName, sizeof(extBleDesiredName), "%s", name);
    extBleRoleFromNvs = true;
    // 역할이 바뀌면 연결 요청은 처음으로 되돌립니다 (자동 연결 방지).
    extBleConnectRequested = false;
    extBleDisconnectPending = false;
    extBleAdvOnPending = false;
    extBleAdvOff = false;
    extBleAdvOffApplied = false;
    extBleApplyPending = true;
    extBleApplyAttempts = 0;
    extBleNextApplyMs = millis();  // 다음 샘플러 틱에서 바로 반영
    extBleUnlock();
  }
  Serial.printf("External BLE role change requested: role=%s name=%s (saved to NVS, applying)\n",
                extble::roleWord(collector), name);
  JsonDocument doc;
  doc["ok"] = true;
  doc["role"] = extble::roleWord(collector);
  doc["name"] = name;
  doc["collector"] = collector;
  String response;
  serializeJson(doc, response);
  http.send(200, "application/json", response);
}

// 이름만 바꿉니다. 현재 역할(메인 위성/서브 위성)은 그대로 유지하고,
// NVS에 저장한 뒤 역할 변경과 같은 "반영 대기" 방식으로 모듈에
// 실제로 반영합니다 (샘플러의 extBleTick이 AT 명령을 보냅니다).
// Change only the name, keeping the current role. Saved to NVS and
// applied to the module through the same pending-apply path.
void handleExtBleName() {
  if (!authorizeDashboard(http)) return;
  JsonDocument body;
  if (!http.hasArg("plain") || !http.arg("plain").length() ||
      deserializeJson(body, http.arg("plain")) != DeserializationError::Ok) {
    http.send(400, "application/json",
              "{\"ok\":false,\"error\":\"invalid_json\"}");
    return;
  }
  const char* requested = body["name"].as<const char*>();
  if (!extble::isValidSatelliteName(requested)) {
    http.send(400, "application/json",
              "{\"ok\":false,\"error\":\"invalid_name\"}");
    return;
  }
  // 옛 기본 이름(MIRA-A01/MIRA-B01)은 자동 고유 이름으로 바꿔
  // 저장합니다. 응답의 name이 실제 적용되는 이름입니다.
  // Legacy default names are stored as the automatic
  // per-satellite name; the response name is what applies.
  char autoName[9];
  autoBleName(autoName, sizeof(autoName));
  const char* name =
      extble::isLegacyDefaultName(requested) ? autoName : requested;
  // 현재 역할을 그대로 가져와 이름과 함께 다시 저장합니다.
  bool collector;
  char currentName[9];
  extBleDesiredSnapshot(collector, currentName, sizeof(currentName));
  if (!saveExtBleRole(collector, name)) {
    http.send(500, "application/json",
              "{\"ok\":false,\"error\":\"nvs_save_failed\"}");
    return;
  }
  if (extBleLock()) {
    snprintf(extBleDesiredName, sizeof(extBleDesiredName), "%s", name);
    extBleRoleFromNvs = true;
    extBleApplyPending = true;
    extBleApplyAttempts = 0;
    extBleNextApplyMs = millis();  // 다음 샘플러 틱에서 바로 반영
    extBleUnlock();
  }
  Serial.printf("External BLE name change requested: role=%s name=%s (saved to NVS, applying)\n",
                extble::roleWord(collector), name);
  JsonDocument doc;
  doc["ok"] = true;
  doc["name"] = name;
  doc["role"] = extble::roleWord(collector);
  doc["collector"] = collector;
  String response;
  serializeJson(doc, response);
  http.send(200, "application/json", response);
}

void handleExtBleSend() {
  if (!authorizeDashboard(http)) return;
  JsonDocument body;
  const char* text = nullptr;
  if (http.hasArg("plain") && http.arg("plain").length() &&
      deserializeJson(body, http.arg("plain")) == DeserializationError::Ok)
    text = body["text"].as<const char*>();
  if (!text || !text[0] || strlen(text) > EXT_BLE_TX_TEXT_MAX) {
    http.send(400, "application/json",
              "{\"ok\":false,\"sent_bytes\":0,\"error\":\"invalid_text\"}");
    return;
  }
  // 송신은 센서 태스크가 합니다. AT 교환 중이면 그 뒤로 미뤄져
  // 명령 글자와 섞이지 않습니다.
  // The sensor task sends it, deferred behind any AT exchange so
  // the bytes cannot mix into a command.
  SensorJob job;
  job.type = SENSOR_JOB_BLE_SEND;
  snprintf(job.text, sizeof(job.text), "%s", text);
  const bool ran = runSensorJob(job);
  JsonDocument doc;
  doc["ok"] = ran && job.ok;
  doc["sent_bytes"] = ran ? job.sentBytes : 0;
  String response;
  serializeJson(doc, response);
  http.send(200, "application/json", response);
}

void handleExtBleClear() {
  if (!authorizeDashboard(http)) return;
  SensorJob job;
  job.type = SENSOR_JOB_BLE_CLEAR;
  if (!runSensorJob(job)) {
    http.send(503, "application/json", "{\"ok\":false,\"error\":\"sensor_busy\"}");
    return;
  }
  http.send(200, "application/json", "{\"ok\":true}");
}

// ===== 5) 명령 HTTP / HTTP commands (JSON 유지) =====
// ---- Wi-Fi AP 설정 / Wi-Fi AP settings ----
// AP 이름(SSID)과 비밀번호는 대시보드에서 바꿀 수 있고 NVS
// (namespace "mira-net")에 저장돼 재부팅해도 유지됩니다. 저장값이
// 없거나 규칙에 안 맞으면 BoardConfig의 AP_SSID/AP_PASSWORD를 씁니다.
// 규칙: SSID 1~32자, 비밀번호 8~63자, 대시보드 비밀번호
// (HTTP_PASSWORD)와 달라야 합니다. 비밀번호 자체는 API/시리얼로
// 절대 내보내지 않습니다.
// AP SSID/password can be changed from the dashboard and are saved
// in NVS ("mira-net"). Missing or invalid saved values fall back to
// the BoardConfig defaults. The password itself is never sent out.
char apSsid[33] = "";      // 지금 쓰는 AP 이름 (최대 32자 + 널 문자)
char apPassword[64] = "";  // 지금 쓰는 AP 비밀번호 (최대 63자 + 널)
bool apFromNvs = false;    // NVS 저장값을 쓰는 중인가
bool apConfigLoaded = false;
// AP 설정을 바꾸면 응답을 먼저 보낸 뒤 loop()에서 재부팅합니다.
// After an AP change, loop() reboots once the reply has been sent.
bool restartPending = false;
uint32_t restartAtMs = 0;

// SSID 규칙: 1~32자 (Wi-Fi 규격상 바이트 수 기준입니다).
// SSID rule: 1-32 bytes (the Wi-Fi limit is in bytes).
bool isValidApSsid(const char* ssid) {
  if (!ssid) return false;
  const size_t len = strlen(ssid);
  return len >= 1 && len <= 32;
}
// AP 비밀번호 규칙: 8~63자이고 대시보드 비밀번호와 달라야 합니다.
// 같으면 HTTP API가 꺼져 대시보드 로그인이 안 됩니다.
// AP password rule: 8-63 characters, different from HTTP_PASSWORD.
bool isValidApPassword(const char* password) {
  if (!password) return false;
  const size_t len = strlen(password);
  return len >= 8 && len <= 63 && strcmp(password, HTTP_PASSWORD) != 0;
}
// 부팅 때 한 번만 NVS 저장값을 불러옵니다. 규칙에 안 맞는 저장값은
// 버리고 BoardConfig 기본값을 씁니다 (잘못 저장돼도 AP가 살아남게).
// Load the saved AP settings once; invalid values fall back to the
// BoardConfig defaults so a bad save can never lock the AP away.
void loadApConfig() {
  if (apConfigLoaded) return;
  apConfigLoaded = true;
  // 기본 AP 이름에는 위성 고유 접미사를 붙입니다 (예: MIRA-SAT-8EF).
  // 위성마다 AP 이름이 달라 컴퓨터가 엉뚱한 위성에 붙는 일이 없습니다.
  // 대시보드에서 바꾼 이름(NVS 저장값)이 있으면 그쪽이 우선합니다.
  // Default SSID carries the per-satellite suffix (MIRA-SAT-8EF) so
  // computers cannot silently join the wrong satellite; a saved NVS
  // SSID still wins. 기본값이 너무 길면 비워 둡니다 (setupApi가 끕니다).
  uint8_t mac[6];
  if (!readSatelliteMac(mac) ||
      !extble::autoApSsid(AP_SSID, mac, apSsid, sizeof(apSsid))) {
    if (strlen(AP_SSID) <= 32)
      snprintf(apSsid, sizeof(apSsid), "%s", AP_SSID);
  }
  if (strlen(AP_PASSWORD) <= 63)
    snprintf(apPassword, sizeof(apPassword), "%s", AP_PASSWORD);
  Preferences nvs;
  if (!nvs.begin("mira-net", true)) return;
  const bool hasSsid = nvs.isKey("ssid");
  const bool hasPassword = nvs.isKey("password");
  const String ssid = nvs.getString("ssid", "");
  const String password = nvs.getString("password", "");
  nvs.end();
  if (!hasSsid || !hasPassword || !isValidApSsid(ssid.c_str()) ||
      !isValidApPassword(password.c_str()))
    return;  // 저장값 없음/규칙 위반 -> 기본값 유지
  snprintf(apSsid, sizeof(apSsid), "%s", ssid.c_str());
  snprintf(apPassword, sizeof(apPassword), "%s", password.c_str());
  apFromNvs = true;
}
// AP 설정을 NVS에 저장합니다. 재부팅해도 유지됩니다.
// Save the AP settings to NVS so they survive reboot.
bool saveApConfig(const char* ssid, const char* password) {
  Preferences nvs;
  if (!nvs.begin("mira-net")) return false;
  const bool ok = nvs.putString("ssid", ssid) == strlen(ssid) &&
                  nvs.putString("password", password) == strlen(password);
  nvs.end();
  return ok;
}

// GET /api/v1/system/ap : 지금 AP 이름과 출처만 알려줍니다.
// 비밀번호는 password_set으로만 표시하고 값은 보내지 않습니다.
// Report the current SSID and where it came from, never the password.
void handleSystemApGet() {
  if (!authorizeApi(http)) return;
  loadApConfig();
  JsonDocument doc;
  doc["ssid"] = apSsid;
  doc["source"] = apFromNvs ? "nvs" : "default";
  doc["password_set"] = apPassword[0] != '\0';
  String response;
  serializeJson(doc, response);
  http.send(200, "application/json", response);
}

// POST /api/v1/system/ap {"ssid":"...","password":"..."}
// password를 생략하거나 빈 문자열이면 지금 비밀번호를 유지합니다.
// 성공하면 NVS에 저장하고, 응답을 보낸 뒤 재부팅해 새 AP를 켭니다.
// 재부팅 후에는 새 SSID로 다시 접속해야 합니다.
// Change the AP settings. An omitted/empty password keeps the
// current one. On success the satellite reboots into the new AP.
void handleSystemApPost() {
  if (!authorizeDashboard(http)) return;
  loadApConfig();
  JsonDocument body;
  if (!http.hasArg("plain") || !http.arg("plain").length() ||
      deserializeJson(body, http.arg("plain")) != DeserializationError::Ok) {
    http.send(400, "application/json",
              "{\"ok\":false,\"error\":\"invalid_json\"}");
    return;
  }
  const char* ssid = body["ssid"].as<const char*>();
  if (!isValidApSsid(ssid)) {
    http.send(400, "application/json",
              "{\"ok\":false,\"error\":\"invalid_ssid\"}");
    return;
  }
  // 비밀번호: 생략/빈값이면 현재 값 유지, 있으면 그 값을 씁니다.
  const char* password = apPassword;
  if (!body["password"].isNull()) {
    const char* given = body["password"].as<const char*>();
    if (!given) {
      http.send(400, "application/json",
                "{\"ok\":false,\"error\":\"invalid_password\"}");
      return;
    }
    if (given[0]) password = given;
  }
  if (!isValidApPassword(password)) {
    JsonDocument doc;
    doc["ok"] = false;
    doc["error"] = strcmp(password, HTTP_PASSWORD) == 0
                       ? "password_same_as_http"
                       : "invalid_password";
    String response;
    serializeJson(doc, response);
    http.send(400, "application/json", response);
    return;
  }
  char newSsid[33], newPassword[64];
  snprintf(newSsid, sizeof(newSsid), "%s", ssid);
  snprintf(newPassword, sizeof(newPassword), "%s", password);
  if (!saveApConfig(newSsid, newPassword)) {
    http.send(500, "application/json",
              "{\"ok\":false,\"error\":\"nvs_save_failed\"}");
    return;
  }
  snprintf(apSsid, sizeof(apSsid), "%s", newSsid);
  snprintf(apPassword, sizeof(apPassword), "%s", newPassword);
  apFromNvs = true;
  Serial.printf("AP settings saved: SSID=%s (restarting to apply)\n", apSsid);
  JsonDocument doc;
  doc["ok"] = true;
  doc["ssid"] = apSsid;
  doc["restarting"] = true;
  String response;
  serializeJson(doc, response);
  http.send(200, "application/json", response);
  // 응답이 먼저 나가도록 1초 뒤 loop()에서 재부팅합니다.
  restartPending = true;
  restartAtMs = millis() + 1000;
}

void setupApi() {
  loadApConfig();  // NVS 저장값이 있으면 그 AP 설정을 사용합니다
  if (!isValidApSsid(apSsid) || strlen(apPassword) < 8 ||
      strlen(apPassword) > 63) {
    Serial.println("AP disabled: set AP_PASSWORD (8-63 characters)");
    return;
  }
  WiFi.mode(WIFI_AP);
  const IPAddress apIp(192, 168, 4, 1);
  apReady = WiFi.softAPConfig(apIp, apIp, IPAddress(255, 255, 255, 0)) &&
            WiFi.softAP(apSsid, apPassword, 1, false, 2);
  // Wi-Fi 송신 전력을 낮춰 피크 전류를 줄입니다. / Lower Wi-Fi TX power.
  // 이유: USB 입력 폴리퓨즈가 500 mA인데, 시스템 부하(ESP32+카메라
  // 수백 mA)와 충전 전류(약 321 mA)를 합치면 이를 넘어 V_IN이 무너지고
  // 충전 LED가 안 켜지거나 업로드가 실패할 수 있습니다 (스키매틱 Sheet 1).
  // 기본값 19.5 dBm -> 11 dBm이면 피크 전류가 크게 줄고, 교실 거리에서는
  // 보통 충분합니다. 거리가 부족하면 BoardConfig에서 올리세요.
  WiFi.setTxPower(WIFI_TX_POWER_DBM_X10 <= 85 ? WIFI_POWER_8_5dBm
                  : WIFI_TX_POWER_DBM_X10 <= 110 ? WIFI_POWER_11dBm
                  : WIFI_TX_POWER_DBM_X10 <= 130 ? WIFI_POWER_13dBm
                  : WIFI_TX_POWER_DBM_X10 <= 150 ? WIFI_POWER_15dBm
                  : WIFI_POWER_19_5dBm);
  if (!apReady) {
    Serial.println("AP start failed");
    return;
  }
  // AP 이름과 출처만 출력합니다. 비밀번호는 출력하지 않습니다.
  Serial.printf("AP SSID: %s (source: %s)\n", apSsid,
                apFromNvs ? "nvs" : "default");
  Serial.print("AP IP: ");
  Serial.println(WiFi.softAPIP());

  if (strlen(HTTP_PASSWORD) < 8 || strlen(HTTP_PASSWORD) > 63 ||
      strcmp(apPassword, HTTP_PASSWORD) == 0) {
    Serial.println("HTTP API disabled: set a distinct HTTP_PASSWORD (8-63 characters)");
    return;
  }
  attachDashboardRoutes(http);
  http.on("/api/v1/telemetry", HTTP_GET, [] {
    if (!authorizeApi(http)) return;
    xSemaphoreTake(snapshotMutex, portMAX_DELAY);
    const String payload = snapshot;
    const uint32_t sampledMs = publishedSampleMs;
    xSemaphoreGive(snapshotMutex);
    http.sendHeader("X-Mira-Sample-Age-Ms", String(millis() - sampledMs));
    http.send(200, "text/plain", payload);  // raw 숫자열 / raw numbers
  });
  // Fast attitude stream: the 100 Hz Fusion result only — quaternion,
  // bias-corrected gyro, step sequence and filter state. No I2C, no
  // other sensor, ~300 bytes, so the dashboard polls it every 50 ms
  // while full telemetry stays at 200 ms. Auth is the same as
  // /api/v1/telemetry (dashboard session cookie or Basic). The handler
  // copies the AHRS snapshot under ahrsStateMutex (2 ms timeout); if
  // the mutex is busy it resends the last line. Before the AHRS has
  // produced a step (or when the MPU is down) it answers 200 with
  // ready:false and no quaternion.
  // WebSocket decision (see report): NOT implemented. No WebSocket
  // library is vendored in this repo, the ESP32-CAM build is already
  // RAM-tight (camera + Wi-Fi AP + BLE), and the 50 ms / ~300 B HTTP
  // poll already delivers a fresh quaternion every step with no extra
  // connection state or reconnect logic. A WebSocket would save only
  // ~100 B of headers per frame.
  // 빠른 자세 스트림 / Fast attitude stream: GET /api/v1/attitude
  // 자세는 100 Hz(10 ms마다)로 계산됩니다. 이 핸들러는 I2C를 읽지 않고
  // 마지막 계산 결과만 raw 숫자열 한 줄로 복사해 보내므로 매우 빠릅니다.
  // 대시보드는 20 ms마다(50 Hz) 물어보는 것을 권장합니다. 매 응답에는
  // 순번(sequence)과 계산 시각(uptime_ms)이 들어 있어, 대시보드가
  // 자이로 값으로 다음 자세를 예측해 부드럽게 그릴 수 있습니다.
  // mutex가 바쁘면 503 대신 직전 줄을 다시 보냅니다 (빈틈=버벅임 방지).
  // 순서: A,순번,시각,준비,쿼터니언x,y,z,w,자이로x,y,z,가속도x,y,z,
  //       자력x,y,z,자력유효,정지,자력보정,융합Hz,가속도기각,자력기각,보정플래그
  http.on("/api/v1/attitude", HTTP_GET, [] {
    if (!authorizeApi(http)) return;
    static String lastLine;  // HTTP 스레드에서만 사용 / HTTP thread only
    AhrsSnapshot snap;
    if (!ahrsStateMutex ||
        xSemaphoreTake(ahrsStateMutex, pdMS_TO_TICKS(2)) != pdTRUE) {
      if (lastLine.length()) { http.send(200, "text/plain", lastLine); return; }
      http.send(200, "text/plain", String("A,0,") + millis() + ",0,,,,,,,,,,,,,,,,,,,,");
      return;
    }
    snap = ahrsSnap;
    xSemaphoreGive(ahrsStateMutex);
    char buf[320];
    if (!snap.ready || !snap.seq) {
      snprintf(buf, sizeof(buf), "A,0,%lu,0,,,,,,,,,,,,,,,,,,,,",
               (unsigned long)millis());
    } else {
      snprintf(buf, sizeof(buf),
               "A,%lu,%lu,1,%.6f,%.6f,%.6f,%.6f,%.3f,%.3f,%.3f,"
               "%.4f,%.4f,%.4f,%.2f,%.2f,%.2f,%d,%d,%d,%.1f,%d,%d,%lu",
               (unsigned long)snap.seq, (unsigned long)snap.stepMs,
               snap.quat[1], snap.quat[2], snap.quat[3], snap.quat[0],
               snap.gyroCorrDps[0], snap.gyroCorrDps[1], snap.gyroCorrDps[2],
               snap.accelCorrG[0], snap.accelCorrG[1], snap.accelCorrG[2],
               snap.magUt[0], snap.magUt[1], snap.magUt[2],
               snap.magValid ? 1 : 0, snap.still ? 1 : 0,
               snap.magCalibrated ? 1 : 0, snap.rateHz,
               snap.accelRejected ? 1 : 0, snap.magRejected ? 1 : 0,
               (unsigned long)snap.calibFlags);
    }
    lastLine = buf;
    http.send(200, "text/plain", lastLine);
  });
  http.on("/api/v1/photo", HTTP_GET, servePhoto);
  http.on("/api/v1/camera/tokens/refill", HTTP_POST, handleCameraTokenRefill);
  http.on("/api/v1/color/white", HTTP_POST, queueWhiteCalibration);
  http.on("/api/v1/color/led-test", HTTP_POST, queueLedTest);
  http.on("/api/v1/color/led-white", HTTP_POST, handleLedWhite);
  http.on("/api/v1/rtc", HTTP_POST, handleRtc);
  http.on("/api/v1/color/led-ctl", HTTP_POST, handleLedCtl);
  http.on("/api/v1/led/builtin", HTTP_POST, handleBuiltinLed);
  http.on("/api/v1/color/config", HTTP_POST, handleColorConfig);
  http.on("/api/v1/color/status", HTTP_GET, handleColorStatus);
  http.on("/api/v1/color/reset", HTTP_POST, handleColorReset);
  http.on("/api/v1/color/rgb", HTTP_POST, handleColorRgb);
  http.on("/api/v1/color/tx", HTTP_POST, handleColorTx);
  http.on("/api/v1/color/tx/stop", HTTP_POST, handleColorTxStop);
  http.on("/api/v1/calib/gyro", HTTP_POST, handleCalibGyro);
  http.on("/api/v1/calib/accel", HTTP_POST, handleCalibAccel);
  http.on("/api/v1/calib/mag", HTTP_POST, handleCalibMag);
  http.on("/api/v1/calib/status", HTTP_GET, handleCalibStatus);
  http.on("/api/v1/calib/tof", HTTP_POST, handleCalibTof);
  http.on("/api/v1/calib/cds", HTTP_POST, handleCalibCds);
  http.on("/api/v1/color/white/reset", HTTP_POST, handleWhiteReset);
  http.on("/api/v1/ble/ext/status", HTTP_GET, handleExtBleStatus);
  http.on("/api/v1/ble/ext/connect", HTTP_POST, handleExtBleConnect);
  http.on("/api/v1/ble/ext/disconnect", HTTP_POST, handleExtBleDisconnect);
  http.on("/api/v1/ble/ext/role", HTTP_POST, handleExtBleRole);
  http.on("/api/v1/ble/ext/name", HTTP_POST, handleExtBleName);
  http.on("/api/v1/ble/ext/send", HTTP_POST, handleExtBleSend);
  http.on("/api/v1/ble/ext/clear", HTTP_POST, handleExtBleClear);
  http.on("/api/v1/system/safe-mode", HTTP_POST, handleSafeMode);
  http.on("/api/v1/system/ap", HTTP_GET, handleSystemApGet);
  http.on("/api/v1/system/ap", HTTP_POST, handleSystemApPost);
  http.begin();
  apiReady = true;
  Serial.println("Dashboard ready: http://192.168.4.1/");
}

// ===== 6) 시작 / Startup =====
void setupSensors() {
  loadSensorCalib();  // 저장된 ToF 오프셋·CdS 암전류 / saved ToF/CdS calib
  lastSensorScanMs = millis();
  ++sensorScanAttempt;
  scanAddressCount = 0;
  Serial.printf("I2C sensor bus: controller 0, SDA=%d SCL=%d at 100 kHz, scan #%lu\n",
                I2C_SDA, I2C_SCL, static_cast<unsigned long>(sensorScanAttempt));
  if (!Wire.begin(I2C_SDA, I2C_SCL, 100000)) {
    sensorBusStatus = "wire_begin_failed";
    Serial.println("I2C start failed");
    return;
  }
  Wire.setTimeOut(20);
  const int sda = digitalRead(I2C_SDA), scl = digitalRead(I2C_SCL);
  Serial.printf("I2C idle GPIO levels: SDA=%d SCL=%d\n", sda, scl);
  if (!sda || !scl) {
    sensorBusStatus = "bus_lines_low";
    Serial.println("I2C scan skipped: at least one line is low while idle");
    return;
  }
  unsigned nack = 0, timeout = 0, other = 0;
  Serial.print("I2C ACK (7-bit):");
  for (uint8_t address = I2C_FIRST_ADDR; address <= I2C_LAST_ADDR; ++address) {
    // 스캔이 길어져도 AHRS/수신이 멈추지 않게 중간에 돌립니다.
    // (부팅 첫 스캔에서는 아직 할 일이 없어 그냥 지나갑니다.)
    if ((address & 0x0f) == 0) pumpSensorWork();
    Wire.beginTransmission(address);
    const uint8_t result = Wire.endTransmission();
    if (result == 0) {
      Serial.printf(" 0x%02X", unsigned(address));
      scanAddresses[scanAddressCount++] = address;
    } else if (result == 2) ++nack;
    else if (result == 5) ++timeout;
    else ++other;
  }
  Serial.printf("\nI2C scan result: ACK=%u address-NACK=%u timeout=%u other=%u\n",
                unsigned(scanAddressCount), nack, timeout, other);
  if (!scanAddressCount) {
    sensorBusStatus = timeout ? "scan_timeout" : other ? "scan_error" : "no_ack";
    Serial.println("I2C no devices answered; retry in 3 seconds");
    return;
  }
  sensorBusReady = true;
  sensorBusStatus = "ok";
  bmeReady = (probe(BME280_ADDR) && bme.begin(BME280_ADDR, &Wire)) ||
             (probe(0x77) && bme.begin(0x77, &Wire));
  initMpu();
  statusReady = probe(TCA9536_ADDR) && write8(TCA9536_ADDR, 1, 0xff) &&
                write8(TCA9536_ADDR, 3, 0xf8); // P0–P2 output, P3 input
  bleReady = startBridge();
  Serial.printf("External BLE (U13 BoT-nLE523 via SC16IS750 0x%02X): enabled=%s ready=%s baud=%lu\n",
                SC16IS750_ADDR, ENABLE_EXTERNAL_BLE ? "yes" : "no",
                bleReady ? "yes" : "no", (unsigned long)BLE_UART_BAUD);
  uint8_t colorId;
  if (readReg(TCS3472_ADDR, TCS_COMMAND | TCS_ID, &colorId, 1)) {
    const char* model = colorSensorModel(colorId);
    Serial.printf("J18 TYE-CS001 @ 0x%02X: chip ID 0x%02X (%s)\n",
                  TCS3472_ADDR, colorId, model ? model : "unsupported");
  }
  // LED_CTL (GPIO15): colour-sensor module illumination. Driven after boot
  // only (GPIO15 is a strapping pin); default on, matching the module's
  // presumed powered state. Polarity per LED_CTL_ACTIVE_HIGH (unverified).
  if (ENABLE_LED_CTL) {
    pinMode(LED_CTL_PIN, OUTPUT);
    setLedCtl(true);
    ledCtlReady = true;
  }
  Serial.printf("RTC ACK: DS3231 @ 0x%02X=%s; EEPROM @ 0x%02X=%s (writes only via POST /api/v1/rtc)\n",
                DS3231_ADDR, probe(DS3231_ADDR) ? "yes" : "no",
                RTC_EEPROM_ADDR, probe(RTC_EEPROM_ADDR) ? "yes" : "no");
  Serial.printf("INA shunt: %.3f ohm; main @ 0x%02X, solar @ 0x%02X (INA219/INA226 auto-detect)\n",
                SHUNT_OHMS, INA226_ADDR, INA_SOLAR_ADDR);
  // 실제 장착 모델을 표기합니다 (MPU9250/MPU6500, 모르면 none).
  // Print the model actually fitted (MPU9250/MPU6500, else none).
  const char* imuName = imuModelName(imuModel());
  Serial.printf("Sensors initialized: BME280=%s IMU=%s who_am_i=0x%02X (%s); TCS3472 status in optical_status\n",
                bmeReady ? "yes" : "no", imuName ? imuName : "none",
                unsigned(imuWhoAmI.load()), imuStatus);
}

void setup() {
  Serial.begin(115200);
  Serial.printf("Firmware: %s\n", FIRMWARE_NAME);
  // ESP32 내장 LED(GPIO4)는 기본 꺼짐. / Built-in LED starts off.
  pinMode(BUILTIN_LED_PIN, OUTPUT);
  digitalWrite(BUILTIN_LED_PIN, BUILTIN_LED_ACTIVE_HIGH ? LOW : HIGH);
  builtinLedOn.store(false);
  snapshotMutex = xSemaphoreCreateMutexStatic(&snapshotMutexStorage);
  // 아래 mutex들은 데이터 구조만 지킵니다. I2C 버스 잠금은 없습니다:
  // 버스는 센서 태스크 하나만 만집니다.
  // These mutexes guard data structures only. There is no I2C bus
  // lock: the sensor task is the bus's only user.
  ahrsStateMutex = xSemaphoreCreateMutex();  // 자세 스냅샷·보정 상태
  extBleMutex = xSemaphoreCreateMutex();  // 외장 BLE 수신 버퍼: 센서 태스크 vs HTTP
  if (ENABLE_SENSOR_BUS) setupSensors();
  else Serial.println("I2C sensor bus disabled in BoardConfig.h");
  loadExtBleRole();    // NVS에 저장된 역할/이름 불러오기 (없으면 기본값)
  extBleInitModule();  // 외장 BLE 이름/역할 맞추기 (실패해도 부팅 계속)
  cameraReady = startCamera();
  setupApi();
  loadWhiteReference();
  loadLedWhite();
  loadVlopConfig();  // before first takeSample so persisted gain/cycles apply
  Serial.printf("Dashboard internal RAM: free=%u largest=%u\n",
                unsigned(heap_caps_get_free_size(MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT)),
                unsigned(heap_caps_get_largest_free_block(MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT)));
  takeSample();
  // 센서 태스크: AHRS 100 Hz + 텔레메트리 200 ms + BLE 수신 + 광학
  // TX + HTTP SensorJob. 우선순위는 예전 AHRS/TX 태스크와 같은 2,
  // 스택은 구간 안에 겹쳐 실행되는 AHRS/작업만큼 키웠습니다.
  // Sensor task: 100 Hz AHRS + 200 ms telemetry + BLE draining +
  // optical TX + HTTP SensorJobs. Priority 2 (as the old AHRS/TX
  // tasks); stack grown for the AHRS/job work nested inside waits.
  samplingInTask = xTaskCreatePinnedToCore(sensorTask, "mira-sensor", 8192,
                                            nullptr, 2, nullptr,
                                            xPortGetCoreID()) == pdPASS;
  if (!samplingInTask)
    Serial.println("Sensor task unavailable; using the main loop");
}
void loop() {
  while (Serial.available() > 0) {
    const int key = Serial.read();
    if ((key == 't' || key == 'T') && !safeMode.load()) ledTestRequested.store(1);
    if ((key == 'w' || key == 'W') && !safeMode.load())
      previewLedWhiteFor(savedLedWhite.load());
    if ((key == 'h' || key == 'H') && apiReady) testDashboardHttp();
    if (key == 'p' || key == 'P') {
      if (cameraReady) testCameraJpeg();
      else Serial.println("CAM JPEG USB check: camera unavailable");
    }
  }
  if (apiReady) http.handleClient();
  // 외장 BLE 수신 비우기와 안전모드 상태 LED 패턴은 센서 태스크가
  // 합니다. loop()가 I2C를 만지면 샘플러와 겹칠 수 있어 하지
  // 않습니다.
  // BLE draining and the safe-mode status LED pattern are the
  // sensor task's job; loop() never touches I2C, so it cannot
  // interleave with the sampler.
  // AP 설정 변경 후 지연 재부팅: 응답 전송이 끝난 뒤에만 재부팅합니다.
  // Delayed reboot after an AP change, once the reply has been sent.
  if (restartPending && int32_t(millis() - restartAtMs) >= 0) {
    Serial.println("Restarting to apply new AP settings...");
    Serial.flush();
    ESP.restart();
  }
  if (!samplingInTask) sensorSchedulerTick(true);  // 태스크 없을 때만
  delay(2);
}
