#pragma once
#include <cstdint>
// The attached board returned 12 I2C ACKs with SDA GPIO13 and SCL GPIO14.
constexpr int I2C_SDA = 13;
constexpr int I2C_SCL = 14;
constexpr bool ENABLE_SENSOR_BUS = true; // Wire / I2C controller 0.
constexpr bool ENABLE_RTC = true; // DS3231 clock at 0x68; IMU (MPU9250/MPU6500) is at 0x69.
constexpr bool ENABLE_TOF10120 = true; // TOF10120 is on J11 (schematic Sheet 3), not J10;
                                        // verify J11 pin order and module supply first.
constexpr bool ENABLE_RGB_OUTPUTS = true; // D7/D8 on the LP5569 (schematic Sheet 4;
                                        // D6 is a diode on Sheet 1). Set false to disable color follow.
// 블루투스는 외장 모듈(U13 BoT-nLE523)로만 사용합니다. ESP32 내장
// BLE는 쓰지 않으므로 카메라와 동시에 사용할 수 있습니다.
// Bluetooth uses ONLY the external BoT-nLE523 module (U13); the ESP32
// native BLE stays off, so Bluetooth works together with the camera.
// SC16IS750(I2C 0x4D) UART 브리지로 모듈과 글자를 주고받습니다.
// 모듈 기본값: Server 역할, 광고 이름 CHIPSEN, UART 9600 8N1.
// 부팅 때 펌웨어가 AT 명령으로 이름/역할을 원하는 설정에 맞춥니다
// (Mira-Launchpad-v1.0.5.ino의 extBleApplyDesiredConfig 참고). 역할/이름은
// 대시보드에서 바꿀 수 있고 NVS에 저장돼 재부팅해도 유지됩니다.
// 아래 BLE_COLLECT_PEERS/BLE_SATELLITE_NAME은 저장값이 없을 때만
// 쓰는 기본값입니다. 대시보드 API:
// GET /api/v1/ble/ext/status, POST /api/v1/ble/ext/send,
// POST /api/v1/ble/ext/clear, POST /api/v1/ble/ext/role,
// POST /api/v1/ble/ext/name (이름만 변경, 역할 유지)
// (handleExtBle* 참고).
constexpr bool ENABLE_EXTERNAL_BLE = true;
constexpr uint32_t BLE_UART_BAUD = 9600;
// 연결 핀: 매뉴얼상 모듈 P15가 연결 시 HIGH입니다. 다만 스키매틱에서
// SC16IS750 GPIO 몇 번 비트인지(비트 4 추정)가 아직 확인되지 않아,
// 확인 전에는 이 핀을 연결 판정에 쓰지 않고 표시만 합니다.
// 실물에서 비트/극성을 확인하면 VERIFIED를 true로 바꾸세요.
constexpr bool BLE_CONNECTION_POLARITY_VERIFIED = false;
constexpr bool BLE_CONNECTED_ACTIVE_HIGH = true;
constexpr uint8_t TCS3472_ADDR = 0x29; // J18 TYE-CS001 module; validate the IC ID before RGBC reads.
constexpr uint8_t ADS1115_ADDR = 0x48, INA226_ADDR = 0x44;  // U6 main INA, 0x44.
constexpr uint8_t INA_SOLAR_ADDR = 0x45;  // U7 solar INA, 0x45 (schematic Sheet 3).
// INA219 vs INA226 is UNRESOLVED (schematic part: INA219BIDCNT). The
// firmware auto-detects the fitted chip per address at run time (see
// readIna() in Mira-Launchpad-v1.0.5.ino); do not hard-switch the driver to one chip.
// NOTE: this enum must live here, not in Mira-Launchpad-v1.0.5.ino. The Arduino
// sketch preprocessor inserts auto-generated function prototypes after
// the #includes, so a type used in a function signature (readIna's
// InaKind&) must already be declared at that point, or the build fails
// with "'InaKind' has not been declared".
enum InaKind : int8_t { INA_UNKNOWN = -1, INA219 = 0, INA226 = 1 };
// LED_CTL: GPIO15 drives the TYE-CS001 module illumination LED (J10-4 ->
// J18-5, schematic Sheets 2-3). The schematic gives no active level, so
// LED_CTL_ACTIVE_HIGH=true is an assumption to verify on hardware: if
// the LED behaves inverted, flip it. GPIO15 is a strapping pin, so it is
// only driven after boot (see setupSensors()).
constexpr int LED_CTL_PIN = 15;
constexpr bool LED_CTL_ACTIVE_HIGH = true;  // UNVERIFIED - check on hardware.
constexpr bool ENABLE_LED_CTL = true;
// ESP32 built-in LED / ESP32 내장 LED: AI Thinker ESP32-CAM module flash
// LED on GPIO4 (schematic Sheet 2: module LED1, J10-1/GPIO4 unconnected on
// the base board, so nothing else drives it; old dashboard flash_on/off).
// GPIO33 red status LED exists on some module revisions but is NOT in the
// schematic or sample code, so it is not used. Verify on hardware.
// 주의: 플래시 LED는 밝고 전류를 많이 쓰므로 켜 둔 채로 오래 두지 마세요.
constexpr int BUILTIN_LED_PIN = 4;
constexpr bool BUILTIN_LED_ACTIVE_HIGH = true;  // verify on hardware
constexpr uint8_t TCA9536_ADDR = 0x41, LP5569_ADDR = 0x32, SC16IS750_ADDR = 0x4d;
// IMU address 0x69: MPU9250 and MPU6500 share it (WHO_AM_I tells them apart).
constexpr uint8_t MPU9250_ADDR = 0x69, DS3231_ADDR = 0x68, TOF10120_ADDR = 0x52;
// Sensor-to-body frame remap for the IMU (MPU9250/MPU6500) quaternion. The schematic
// gives NO mounting orientation (analysis.md SS2.2: J15 is a socket, no
// PCB placement info), so this is identity until proven otherwise.
// body[i] = SENSOR_AXIS_SIGN[i] * sensor[SENSOR_AXIS_MAP[i]].
// Verify on hardware (gravity test): level, solar panel (+Z) up ->
// accel ~(0,0,+1) g; +X face down -> (+1,0,0) g; +Y face down ->
// (0,+1,0) g. A 1 g reading on another axis, or opposite sign, means
// MAP/SIGN must change here (and the dashboard mapping must match).
constexpr int8_t SENSOR_AXIS_MAP[3] = {0, 1, 2};
constexpr int8_t SENSOR_AXIS_SIGN[3] = {1, 1, 1};
constexpr uint8_t RTC_EEPROM_ADDR = 0x57, BME280_ADDR = 0x76;
constexpr float SHUNT_OHMS = 0.100f; // Fitted shunt confirmed by the PCB designer.
// AP 기본값 (NVS 저장값이 없을 때만 사용). 대시보드에서 AP 이름/
// 비밀번호를 바꾸면 NVS(namespace "mira-net")에 저장되고 이 기본값
// 보다 우선합니다. 규칙: SSID 1~32자, AP 비밀번호 8~63자이며
// 대시보드 비밀번호(HTTP_PASSWORD)와 달라야 합니다. 같거나 길이가
// 안 맞으면 HTTP API가 꺼져 대시보드 로그인이 안 됩니다.
// API: GET/POST /api/v1/system/ap (handleSystemAp* 참고).
// AP defaults, used only when NVS has no saved AP settings. The
// actual default SSID is AP_SSID plus a per-satellite suffix from the
// ESP32 MAC (e.g. "MIRA-SAT-8EF"), so each satellite's Wi-Fi name
// differs automatically. The AP password must be 8-63 characters and
// differ from HTTP_PASSWORD, otherwise the HTTP API stays off and
// dashboard login fails.
// 주의: 대시보드 비밀번호(HTTP_PASSWORD)는 8자리 이상이어야 하고
// 와이파이 비밀번호(AP_PASSWORD)와 달라야 합니다. 영문·숫자 조합은
// 상관없습니다. 조건을 못 맞추면 와이파이는 되는데 HTTP API가 꺼져
// 대시보드 로그인이 안 됩니다.
// NOTE: HTTP_PASSWORD must be at least 8 characters and must differ
// from AP_PASSWORD (letters/digits mix does not matter), otherwise
// Wi-Fi works but the HTTP API stays off and dashboard login fails.
constexpr char AP_SSID[] = "MIRA-SAT";
constexpr char AP_PASSWORD[] = "124512412";
constexpr char HTTP_USER[] = "MIRASAT";
constexpr char HTTP_PASSWORD[] = "MIRA0510";
// Optional white-card RGBC red/green/blue counts. All zero uses uncalibrated channel ratios.
constexpr float WHITE_R = 0, WHITE_G = 0, WHITE_B = 0;
// OV3660 or OV2640 on the AI Thinker module. SCCB uses I2C controller 1.
constexpr bool ENABLE_CAMERA = true; // OV3660 was verified with SCCB retries on this board.
constexpr int CAMERA_SCCB_SDA = 26, CAMERA_SCCB_SCL = 27;
constexpr bool ROTATE_CAMERA_180 = false; // Enable when the physical camera is inverted.
// 카메라 토큰: 전원을 켤 때마다 사진 촬영권 10개를 새로 받습니다.
// 사진 한 장을 성공적으로 찍을 때마다 1개씩 줄어들고, 0개가 되면
// 다시 채우기 전까지는 더 찍을 수 없습니다. 토큰은 저장되지 않으므로
// 전원을 껐다 켜거나 대시보드 토큰 재부여 버튼을 누르면 10개가 됩니다.
// Camera tokens: every power-on gives 10 photo tokens. Each successful
// photo uses 1 token; at 0, no more photos until refilled. Tokens are
// not saved: power off/on refills them, and the dashboard refill button
// (POST /api/v1/camera/tokens/refill) refills without a restart.
constexpr int CAMERA_TOKEN_TOTAL = 10;
// Optional voltage-based indicator. Fill with ascending measured voltages for
// 0/25/50/75/100% under the same battery and operating conditions. While
// this table is all zero, the firmware publishes the linear estimate
// battery_pct_est (3.0 V = 0%, 4.2 V = 100%) instead -- see
// estimateBatteryLevelLinear() in Mira-Launchpad-v1.0.5.ino.
constexpr float BATTERY_LEVEL_V[5] = {0, 0, 0, 0, 0};

// Wi-Fi TX power x10 dBm (110 = 11.0 dBm). Lower = less peak current,
// which matters for USB charging through the 500 mA polyfuse (Sheet 1).
// Wi-Fi 송신 전력. 낮을수록 피크 전류가 줄어 충전/업로드가 안정됩니다.
constexpr int WIFI_TX_POWER_DBM_X10 = 110;
// ESP32 내장 BLE는 사용하지 않습니다 (외장 모듈 전용, 위 참고).
// 0이면 SatelliteBle.cpp의 내장 BLE 코드가 아예 컴파일되지 않습니다.
// Native ESP32 BLE is unused; 0 compiles SatelliteBle.cpp out entirely.
#define MIRA_ENABLE_NATIVE_BLE 0
constexpr bool ENABLE_NATIVE_BLE = MIRA_ENABLE_NATIVE_BLE != 0;
// 기본 역할 (NVS 저장값이 없을 때만 사용). 대시보드에서 메인 위성/서브 위성을
// 바꾸면 그 값이 NVS에 저장되고 이 기본값보다 우선합니다.
// 메인 위성(수집자)는 true -> 모듈 역할 Client(C): 상대를 찾아 연결합니다.
// 서브 위성은 false -> 모듈 역할 Server(S): 광고하며 연결을 기다립니다.
// Default role, used only when NVS has no saved role. Main satellite
// (collector) = Client; sub satellite = Server. The dashboard can switch
// roles at run time; the saved NVS value wins over this default.
constexpr bool BLE_COLLECT_PEERS = true;
// 광고 이름의 기본값 (역할과 마찬가지로 NVS 저장값이 우선).
// 단, 옛 기본 이름 MIRA-A01/MIRA-B01이 저장돼 있으면 사용자가
// 고른 이름이 아니므로 부팅 때 자동 고유 이름으로 교체합니다.
// 저장값이 없으면 이 이름 대신 ESP32 고유 MAC으로 만든 자동 이름
// "MIRA-XXX"를 씁니다. 같은 펌웨어를 올려도 위성마다 이름이 달라
// 사용자가 이름을 따로 바꿔 주지 않아도 서로 연결할 수 있습니다.
// BLE 모듈 주소 자체는 공장에서 정해져 AT 명령으로 바꿀 수 없습니다.
// 최대 8자이며 "MIRA-"로 시작해야 수집자가 찾습니다.
// Client(메인 위성)는 광고하지 않아 휴대폰 검색에 보이지 않습니다.
// Fallback advertised name; a saved NVS name wins (except a saved
// legacy default MIRA-A01/MIRA-B01, migrated at boot), and with no
// saved name the firmware auto-generates "MIRA-XXX" from the MAC so
// every satellite differs without manual renaming. The module MAC
// itself is factory-set and cannot be changed by AT command. A Client
// (main satellite) does not advertise, so it never shows in search.
#define BLE_SATELLITE_NAME "MIRA-A01"
static_assert(sizeof(BLE_SATELLITE_NAME) >= 2 &&
                  sizeof(BLE_SATELLITE_NAME) <= 9,
              "BLE name must be 1-8 characters (BoT-nLE523 limit)");
