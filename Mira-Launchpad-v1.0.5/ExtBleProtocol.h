#pragma once
// =====================================================================
// 외장 블루투스 모듈(BoT-nLE523) 글자 규칙 / External BLE text rules
// ---------------------------------------------------------------------
// 이 파일은 Arduino 기능 없이 글자만 해석합니다. 그래서 컴퓨터에서도
// 그대로 테스트할 수 있습니다 (mira-firmware/tests 참고).
// This header only parses/formats text, with no Arduino dependency,
// so the same code can be unit-tested on a PC.
//
// 모듈이 보내는 글자 예 / Lines the module sends:
//   AT+INFO? 응답: 5C:F2:86:40:00:01,CHIPSEN,CLIENT[CENTRAL],STOPPED
//   스캔 결과:     +5CF286400002,-44,MIRA-B01
//   연결 알림:     +CONNECTED[5C:F2:86:40:00:01]
// 위성끼리 주고받는 텔레메트리 한 줄 / Peer telemetry line:
//   MIRA1,순번,온도,습도,기압,배터리V,거리mm,R,G,B,카메라,내이름 + CR
//   값이 없으면 그 칸을 비웁니다. 예: MIRA1,7,24.50,,1013.2,...
//   맨 끝 이름 칸은 나중에 추가됐습니다. 이름이 없는 옛 펌웨어 줄도
//   그대로 읽히고, 그때 이름은 빈 값입니다 (구 펌웨어 호환).
//   The trailing name field is new; old frames without it still
//   parse, with an empty name (backward compatible).
// =====================================================================
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>

namespace extble {

// AT+INFO? 응답을 담는 상자 / Parsed AT+INFO? reply.
struct ModuleInfo {
  bool valid = false;
  char address[18] = "";  // 모듈 주소 "5C:F2:..." / module MAC
  char name[9] = "";      // 광고 이름, 최대 8자 / advertised name, max 8
  char role = 0;          // 'C' 수집자(Client), 'S' 상대(Server), 'M'
  char state[16] = "";    // STOPPED, ADVERTISING 등 / module state word
};

// 스캔에서 찾은 상대 한 대 / One device found by scanning.
struct ScanHit {
  char mac12[13] = "";  // 콜론 없는 12자리 주소 / MAC without colons
  int rssi = 0;         // 신호 세기 dBm (0에 가까울수록 강함)
  char name[17] = "";
};

// 상대 위성이 보낸 측정값 한 줄 / One peer telemetry frame.
// hasX가 false이면 그 값은 비어 있었다는 뜻입니다.
struct PeerFrame {
  uint32_t sequence = 0;
  bool hasTemperature = false, hasHumidity = false, hasPressure = false;
  bool hasBattery = false, hasDistance = false, hasRgb = false;
  float temperatureC = 0, humidityPct = 0, pressureHpa = 0, batteryV = 0;
  int distanceMm = 0;
  int rgb[3] = {0, 0, 0};
  bool cameraReady = false;
  char name[17] = "";  // 보낸 위성 이름 (옛 펌웨어면 빈 값) / sender name
};

// 이름/역할을 바꿔야 하는지 판단 결과 / What config must change.
struct ConfigDecision {
  bool changeName = false;
  bool changeRole = false;
};

inline bool isHex(char c) {
  return (c >= '0' && c <= '9') || (c >= 'a' && c <= 'f') ||
         (c >= 'A' && c <= 'F');
}

// 글자 앞뒤 공백을 건너뛰고, 쉼표까지의 칸을 복사합니다.
// Copy one comma-separated field, trimming spaces. Returns next position.
inline const char* copyField(const char* p, char* out, size_t outSize) {
  while (*p == ' ') ++p;
  size_t n = 0;
  while (p[n] && p[n] != ',' && p[n] != '\r' && p[n] != '\n') ++n;
  size_t len = n;
  while (len > 0 && p[len - 1] == ' ') --len;  // 뒤 공백 제거
  if (len >= outSize) len = outSize - 1;
  memcpy(out, p, len);
  out[len] = '\0';
  return p[n] == ',' ? p + n + 1 : p + n;
}

// "5C:F2:86:40:00:01,CHIPSEN,CLIENT[CENTRAL],STOPPED" 해석하기.
// 역할 칸은 CLIENT[CENTRAL] / SERVER[PERIPHERAL] / MULTICON 형태입니다.
inline bool parseInfo(const char* line, ModuleInfo& out) {
  out = ModuleInfo{};
  if (!line) return false;
  char address[18], name[17], roleWord[32], state[16];
  const char* p = copyField(line, address, sizeof(address));
  if (*p == '\0' && !strchr(line, ',')) return false;
  p = copyField(p, name, sizeof(name));
  p = copyField(p, roleWord, sizeof(roleWord));
  copyField(p, state, sizeof(state));
  // 주소는 콜론 포함 17자, 이름은 1~8자여야 합니다.
  if (strlen(address) != 17 || address[2] != ':' || address[5] != ':')
    return false;
  for (int i = 0; i < 17; ++i)
    if (i % 3 != 2 && !isHex(address[i])) return false;
  if (!name[0] || strlen(name) > 8) return false;
  char role = 0;
  if (strstr(roleWord, "CLIENT") || strcmp(roleWord, "C") == 0) role = 'C';
  else if (strstr(roleWord, "SERVER") || strcmp(roleWord, "S") == 0) role = 'S';
  else if (strstr(roleWord, "MULTI") || strcmp(roleWord, "M") == 0) role = 'M';
  else return false;
  memcpy(out.address, address, sizeof(out.address));
  memcpy(out.name, name, strlen(name) + 1);
  memcpy(out.state, state, sizeof(out.state));
  out.role = role;
  out.valid = true;
  return true;
}


// 받은 한 줄의 종류 / What one received line is.
// 대시보드에서 "받은 문구"(상대 텍스트만)와 "받은 텔레메트리"
// (MIRA1 줄만)를 따로 보여주기 위해 나눕니다. 모듈 알림(+OK,
// +CONNECTED, 스캔 결과, AT+INFO? 응답)은 어느 쪽에도 넣지 않습니다.
// Split for the dashboard: peer text only vs MIRA1 telemetry only;
// module notices go to neither box.
enum class RxLineKind { Text, Telemetry, Module };
inline RxLineKind classifyRxLine(const char* line) {
  if (!line || !line[0]) return RxLineKind::Module;
  if (strncmp(line, "MIRA1,", 6) == 0) return RxLineKind::Telemetry;
  if (line[0] == '+') return RxLineKind::Module;
  if (strcmp(line, "OK") == 0 || strcmp(line, "ERROR") == 0)
    return RxLineKind::Module;
  ModuleInfo info;
  if (parseInfo(line, info)) return RxLineKind::Module;
  return RxLineKind::Text;
}

// 스캔 결과 한 조각 / One (possibly damaged) scan fragment.
// 바이트가 빠지면 주소가 11자리, 이름이 "MRA-B01"처럼 깨져 옵니다.
// Dropped bytes shorten the MAC or mangle the name, e.g. "MRA-B01".
struct ScanFragment {
  char mac[13] = "";   // 16진수 10~12자리 / 10-12 hex digits
  int rssi = 0;
  bool hasRssi = false;
  char name[17] = "";
};

namespace detail {
inline bool isNameChar(char c) {
  return (c >= 'A' && c <= 'Z') || (c >= 'a' && c <= 'z') ||
         (c >= '0' && c <= '9') || c == '-' || c == '_';
}
// '+' 위치에서 조각 하나 읽기. 쉼표가 빠져도 읽습니다.
// Read one fragment at a '+'. Missing commas are tolerated.
inline bool parseScanFragment(const char* p, ScanFragment& out) {
  out = ScanFragment{};
  if (!p || *p != '+') return false;
  ++p;
  size_t macLen = 0;
  while (isHex(p[macLen])) ++macLen;
  if (macLen < 10 || macLen > 12) return false;
  memcpy(out.mac, p, macLen);
  out.mac[macLen] = '\0';
  p += macLen;
  if (*p == ',') ++p;
  if (*p == '-') {  // RSSI: -44 형태 / RSSI like -44
    ++p;
    int value = 0, digits = 0;
    while (p[digits] >= '0' && p[digits] <= '9' && digits < 3) {
      value = value * 10 + (p[digits] - '0');
      ++digits;
    }
    if (digits && value <= 100) {
      out.rssi = -value;
      out.hasRssi = true;
      p += digits;
    }
  }
  if (*p == ',') ++p;
  size_t nameLen = 0;
  while (isNameChar(p[nameLen]) && nameLen < sizeof(out.name) - 1) ++nameLen;
  memcpy(out.name, p, nameLen);
  out.name[nameLen] = '\0';
  return out.hasRssi || nameLen >= 3;
}
// a의 글자가 순서대로 b 안에 다 들어 있는가 (빠진 글자 판정).
// Is a a subsequence of b? (True when bytes were only dropped.)
inline bool isSubsequence(const char* a, const char* b) {
  size_t i = 0;
  for (size_t j = 0; b[j] && a[i]; ++j)
    if (a[i] == b[j]) ++i;
  return a[i] == '\0';
}
// 두 조각을 겹쳐 원래 글자 복원하기 (가장 짧은 공통 상위수열).
// 예: "IRA-B01" + "MIRAB01" -> "MIRA-B01"
// Merge two fragments into the shortest string containing both.
inline bool mergeFragments(const char* a, const char* b, char* out,
                           size_t outSize) {
  const size_t la = strlen(a), lb = strlen(b);
  if (la > 16 || lb > 16) return false;
  // dp[i][j] = a 앞 i자, b 앞 j자를 담은 가장 짧은 길이
  uint8_t dp[17][17];
  for (size_t i = 0; i <= la; ++i) dp[i][0] = uint8_t(i);
  for (size_t j = 0; j <= lb; ++j) dp[0][j] = uint8_t(j);
  for (size_t i = 1; i <= la; ++i)
    for (size_t j = 1; j <= lb; ++j)
      dp[i][j] = a[i - 1] == b[j - 1]
                     ? dp[i - 1][j - 1] + 1
                     : uint8_t((dp[i - 1][j] < dp[i][j - 1] ? dp[i - 1][j]
                                                             : dp[i][j - 1]) +
                               1);
  const size_t len = dp[la][lb];
  if (len >= outSize) return false;
  size_t i = la, j = lb, k = len;
  out[k] = '\0';
  while (i > 0 && j > 0) {
    if (a[i - 1] == b[j - 1]) {
      out[--k] = a[--i];
      --j;
    } else if (dp[i - 1][j] <= dp[i][j - 1]) {
      out[--k] = a[--i];
    } else {
      out[--k] = b[--j];
    }
  }
  while (i > 0) out[--k] = a[--i];
  while (j > 0) out[--k] = b[--j];
  return true;
}
}  // namespace detail

// "+5CF286400002,-44,MIRA-B01" 해석하기 / Parse one scan result line.
// 줄 앞부분에 깨진 글자가 붙어 있어도 '+'부터 찾습니다.
// 쉼표가 빠진 "+5CF2864B28EF-37,MRA-B01" 형태도 읽습니다.
inline bool parseScanHit(const char* line, ScanHit& out) {
  out = ScanHit{};
  if (!line) return false;
  for (const char* p = line; *p; ++p) {
    if (*p != '+') continue;
    ScanFragment fragment;
    if (!detail::parseScanFragment(p, fragment)) continue;
    if (strlen(fragment.mac) != 12 || !fragment.hasRssi ||
        !fragment.name[0])
      continue;
    memcpy(out.mac12, fragment.mac, sizeof(out.mac12));
    memcpy(out.name, fragment.name, sizeof(out.name));
    out.rssi = fragment.rssi;
    return true;
  }
  return false;
}

// "+CONNECTED[5C:F2:86:40:00:01]" 에서 상대 주소 꺼내기.
inline bool parseConnected(const char* line, char* addressOut, size_t outSize) {
  if (!line) return false;
  const char* marker = strstr(line, "+CONNECTED[");  // 겹친 줄도 허용
  if (!marker) return false;
  const char* begin = marker + 11;
  const char* end = strchr(begin, ']');
  if (!end || end == begin) return false;
  size_t len = size_t(end - begin);
  if (len >= outSize) len = outSize - 1;
  memcpy(addressOut, begin, len);
  addressOut[len] = '\0';
  return true;
}

// 콜론 없는 12자리 주소를 "5C:F2:86:40:00:01" 모양으로 바꿉니다.
// 대시보드에 보여줄 주소는 연결 알림 주소와 같은 모양으로 맞춥니다.
// Format a 12-digit MAC as "5C:F2:86:40:00:01" for display.
inline bool formatMacAddress(const char* mac12, char* out, size_t outSize) {
  if (!mac12 || !out || outSize < 18 || strlen(mac12) != 12) return false;
  for (int i = 0; i < 12; ++i)
    if (!isHex(mac12[i])) return false;
  snprintf(out, outSize, "%c%c:%c%c:%c%c:%c%c:%c%c:%c%c", mac12[0], mac12[1],
           mac12[2], mac12[3], mac12[4], mac12[5], mac12[6], mac12[7],
           mac12[8], mac12[9], mac12[10], mac12[11]);
  return true;
}

// 상대 위성 이름인가요? "MIRA-"로 시작하고 내 이름과 달라야 합니다.
// Is this a peer satellite? Name starts with MIRA- and is not our own.
inline bool isPeerName(const char* name, const char* ownName) {
  return name && ownName && strncmp(name, "MIRA-", 5) == 0 &&
         strcmp(name, ownName) != 0;
}

// 위성 이름 규칙: 1~8자, 영문/숫자/하이픈만 쓸 수 있습니다.
// (모듈 광고 이름이 최대 8자라서 그보다 길면 잘려 버립니다.)
// Satellite name rule: 1-8 chars, letters/digits/hyphen only.
inline bool isValidSatelliteName(const char* name) {
  if (!name) return false;
  const size_t len = strlen(name);
  if (len < 1 || len > 8) return false;
  for (size_t i = 0; i < len; ++i) {
    const char c = name[i];
    const bool ok = (c >= 'A' && c <= 'Z') || (c >= 'a' && c <= 'z') ||
                    (c >= '0' && c <= '9') || c == '-';
    if (!ok) return false;
  }
  return true;
}

// 위성마다 자동으로 다른 이름 만들기 / Automatic per-satellite names
// ---------------------------------------------------------------------
// BLE 모듈 주소(MAC)는 공장에서 정해지는 값이라 AT 명령으로 바꿀 수
// 없습니다 (칩센 매뉴얼에 주소 변경 명령이 없습니다). 대신 ESP32
// 칩마다 다른 고유 MAC의 뒤쪽 12비트로 이름 뒤 3자리를 만듭니다.
// 예) MAC 끝이 ...:4B:28:EF 이면 이름은 "MIRA-8EF"가 됩니다.
// 같은 펌웨어를 여러 위성에 올려도 이름이 저절로 달라져, 서로를
// 상대 위성으로 알아볼 수 있습니다 (내 이름과 같은 상대는 제외되므로
// 이름이 같으면 연결 후보에서 빠집니다).
// The module MAC is factory-set and no AT command changes it, so the
// advertised name gets a 3-hex-digit suffix from the ESP32's own
// unique MAC instead. Same firmware on every satellite, yet each
// name differs automatically.
inline uint16_t autoIdentitySuffix(const uint8_t mac[6]) {
  if (!mac) return 0;
  // 마지막 바이트 전체 + 그 앞 바이트의 아래 4비트 (연속 생산된
  // 칩도 마지막 바이트가 달라 바로 구분됩니다).
  // Last byte plus the low nibble of the byte before it.
  return uint16_t(mac[5] | ((mac[4] & 0x0f) << 8));
}
inline bool autoSatelliteName(const uint8_t mac[6], char* out,
                              size_t outSize) {
  if (!mac || !out || outSize < 9) return false;  // "MIRA-XXX" + 널 문자
  snprintf(out, outSize, "MIRA-%03X", unsigned(autoIdentitySuffix(mac)));
  return true;
}
// Wi-Fi AP 이름도 같은 접미사를 붙입니다. 예) "MIRA-SAT-8EF"
// AP 이름이 위성마다 다르면 컴퓨터 두 대가 같은 위성에 잘못 붙어
// 두 대시보드에 같은 BLE 주소가 뜨는 일을 막을 수 있습니다.
// The AP SSID gets the same suffix, so two computers cannot silently
// join the same satellite and show the same BLE address twice.
inline bool autoApSsid(const char* base, const uint8_t mac[6], char* out,
                       size_t outSize) {
  if (!base || !mac || !out) return false;
  const int used = snprintf(out, outSize, "%s-%03X", base,
                            unsigned(autoIdentitySuffix(mac)));
  return used > 0 && size_t(used) < outSize && used <= 32;
}

// 이름이 깨져도 상대 위성으로 볼 수 있는가.
// "MIRA-" 다섯 글자 중 네 글자 이상이 순서대로 들어 있으면 봅니다.
// 예: MRA-B01, IRA-B01, MIRAB01 -> 상대. CHIPSEN -> 아님.
// Peer-like name even when damaged: 4+ of "MIRA-" in order.
inline bool isPeerishName(const char* name, const char* ownName) {
  if (!name || !ownName || strcmp(name, ownName) == 0) return false;
  if (isPeerName(name, ownName)) return true;
  // "MIRA-"와 가장 길게 겹치는 부분 수열 길이를 셉니다.
  // Longest common subsequence with "MIRA-".
  const char* want = "MIRA-";
  const size_t nameLen = strlen(name);
  uint8_t dp[17][6] = {};
  for (size_t i = 1; i <= nameLen && i <= 16; ++i)
    for (size_t j = 1; j <= 5; ++j)
      dp[i][j] = name[i - 1] == want[j - 1]
                     ? dp[i - 1][j - 1] + 1
                     : (dp[i - 1][j] > dp[i][j - 1] ? dp[i - 1][j]
                                                    : dp[i][j - 1]);
  return dp[nameLen <= 16 ? nameLen : 16][5] >= 4;
}

// 깨지고 겹친 수신 글자 전체에서 상대 한 대를 복원합니다.
// 같은 상대가 반복해서 보이므로, 조각들을 겹쳐 주소·이름을 되살립니다.
// 예: "+5CF264B28EF,-37,IRA-B01+5CF2864B28EF-37,MRA-B01"
//     -> 주소 5CF2864B28EF, 이름 MIRA-B01
// Recover one peer from a damaged, merged scan stream by voting
// across the repeated fragments of the same device.
inline bool extractScanHit(const char* text, ScanHit& out) {
  out = ScanHit{};
  if (!text) return false;
  ScanFragment fragments[16];
  size_t count = 0;
  for (const char* p = text; *p && count < 16; ++p)
    if (*p == '+' && detail::parseScanFragment(p, fragments[count])) ++count;
  if (!count) return false;

  // 주소 후보: 12자리 조각 그대로, 또는 두 조각을 겹쳐 만든 12자리.
  // 후보를 지지하는 조각이 많을수록 원래 주소일 가능성이 큽니다.
  char bestMac[13] = "";
  int bestScore = -1;
  for (size_t i = 0; i < count; ++i) {
    for (size_t j = i; j < count; ++j) {
      char candidate[13];
      if (i == j) {
        if (strlen(fragments[i].mac) != 12) continue;
        memcpy(candidate, fragments[i].mac, sizeof(candidate));
      } else if (!detail::mergeFragments(fragments[i].mac, fragments[j].mac,
                                         candidate, sizeof(candidate)) ||
                 strlen(candidate) != 12) {
        continue;
      }
      int score = 0;
      for (size_t k = 0; k < count; ++k)
        if (detail::isSubsequence(fragments[k].mac, candidate)) ++score;
      if (score > bestScore) {
        bestScore = score;
        memcpy(bestMac, candidate, sizeof(bestMac));
      }
    }
  }
  if (!bestMac[0]) return false;

  // 이름도 같은 방식으로 복원합니다. MIRA-로 시작하는 이름을 우대합니다.
  char bestName[17] = "";
  int bestNameScore = -1;
  for (size_t i = 0; i < count; ++i) {
    if (!fragments[i].name[0]) continue;
    for (size_t j = i; j < count; ++j) {
      if (!fragments[j].name[0]) continue;
      char candidate[17];
      if (i == j) {
        memcpy(candidate, fragments[i].name, sizeof(candidate));
      } else if (!detail::mergeFragments(fragments[i].name,
                                         fragments[j].name, candidate,
                                         sizeof(candidate))) {
        continue;
      }
      if (!isValidSatelliteName(candidate)) continue;
      int score = 0;
      for (size_t k = 0; k < count; ++k)
        if (fragments[k].name[0] &&
            detail::isSubsequence(fragments[k].name, candidate))
          ++score;
      if (strncmp(candidate, "MIRA-", 5) == 0) score += 100;
      if (score > bestNameScore) {
        bestNameScore = score;
        memcpy(bestName, candidate, sizeof(bestName));
      }
    }
  }
  if (!bestName[0]) return false;

  // RSSI는 주소가 맞는 조각 중 가장 강한 값. -3처럼 잘린 값은 버립니다
  // (실제 스캔 RSSI는 보통 -99~-10 범위입니다).
  int bestRssi = 0;
  bool hasRssi = false;
  for (size_t k = 0; k < count; ++k) {
    if (!fragments[k].hasRssi || fragments[k].rssi > -10) continue;
    if (!detail::isSubsequence(fragments[k].mac, bestMac)) continue;
    if (!hasRssi || fragments[k].rssi > bestRssi) bestRssi = fragments[k].rssi;
    hasRssi = true;
  }
  if (!hasRssi) {  // 범위 밖 값만 있으면 그중 가장 강한 값이라도 씁니다
    for (size_t k = 0; k < count; ++k)
      if (fragments[k].hasRssi &&
          (!hasRssi || fragments[k].rssi > bestRssi)) {
        bestRssi = fragments[k].rssi;
        hasRssi = true;
      }
  }
  if (!hasRssi) return false;
  memcpy(out.mac12, bestMac, sizeof(out.mac12));
  memcpy(out.name, bestName, sizeof(out.name));
  out.rssi = bestRssi;
  return true;
}

// 겹친 줄에서 스캔 결과를 모두 뽑습니다. 온전한 조각이 없으면
// 조각들을 겹쳐 복원한 결과 하나를 돌려줍니다.
// Extract every scan hit from a merged line; fall back to recovery.
inline size_t extractScanHits(const char* text, ScanHit* out, size_t maxOut) {
  if (!text || !out || !maxOut) return 0;
  size_t found = 0;
  for (const char* p = text; *p && found < maxOut; ++p) {
    if (*p != '+') continue;
    ScanFragment fragment;
    if (!detail::parseScanFragment(p, fragment)) continue;
    if (strlen(fragment.mac) != 12 || !fragment.hasRssi ||
        !fragment.name[0])
      continue;
    ScanHit hit;
    memcpy(hit.mac12, fragment.mac, sizeof(hit.mac12));
    memcpy(hit.name, fragment.name, sizeof(hit.name));
    hit.rssi = fragment.rssi;
    out[found++] = hit;
  }
  // 복원 결과가 온전한 조각과 같은 주소면, 복원된 이름/RSSI로 다듬습니다.
  // (예: 이름만 MRA-B01로 깨진 조각 -> MIRA-B01로 교체)
  ScanHit recovered;
  if (extractScanHit(text, recovered)) {
    bool merged = false;
    for (size_t i = 0; i < found; ++i) {
      if (strcmp(out[i].mac12, recovered.mac12) == 0) {
        out[i] = recovered;
        merged = true;
      }
    }
    if (!merged && !found) out[found++] = recovered;
  }
  return found;
}

// 역할 이름 <-> 수집자 여부. 메인 위성(mother)=수집자 Client,
// 서브 위성(slave)=상대 Server입니다. 대시보드 API와 같은 단어입니다.
// Role word <-> collector flag, same words as the dashboard API.
inline bool parseRoleWord(const char* word, bool& collectorOut) {
  if (!word) return false;
  if (strcmp(word, "mother") == 0) { collectorOut = true; return true; }
  if (strcmp(word, "slave") == 0) { collectorOut = false; return true; }
  return false;
}
inline const char* roleWord(bool collector) {
  return collector ? "mother" : "slave";
}
// 이름을 안 정했을 때 역할별 기본 이름 / Default name per role.
// 주의: 이제 이 이름들을 실제로 쓰지 않습니다. 모든 위성이 같은
// 이름이 되어 서로를 상대 위성으로 알아보지 못하기 때문입니다.
// 아래 isLegacyDefaultName으로 옛 저장값을 찾아 자동 고유 이름으로
// 바꾸는 데만 씁니다.
// NOTE: these names are no longer assigned. Every satellite would
// share one name and could not recognise each other as peers. They
// are only used to detect old saved values (isLegacyDefaultName)
// and migrate them to the automatic per-satellite name.
inline const char* defaultNameForRole(bool collector) {
  return collector ? "MIRA-A01" : "MIRA-B01";
}
// 옛 펌웨어/대시보드가 자동으로 저장하던 기본 이름인가요?
// 사용자가 직접 고른 이름이 아니라 역할 변경 때 저절로 저장된
// 값이라, 부팅 때 자동 고유 이름으로 교체해도 됩니다.
// Is this an old auto-saved default name? It was stored by a role
// change, not chosen by the user, so boot may replace it with the
// automatic per-satellite name.
inline bool isLegacyDefaultName(const char* name) {
  return name && (strcmp(name, "MIRA-A01") == 0 ||
                  strcmp(name, "MIRA-B01") == 0);
}

// 지금 설정과 원하는 설정을 비교합니다. 정보를 모르면 바꾸지 않습니다.
// (모른 채 매번 바꾸면 모듈이 매 부팅 리셋되는 일이 생길 수 있습니다.)
// Compare current vs desired. Unknown info means: change nothing.
inline ConfigDecision decideConfig(const ModuleInfo& info,
                                   const char* desiredName, char desiredRole) {
  ConfigDecision decision;
  if (!info.valid || !desiredName) return decision;
  decision.changeName = strcmp(info.name, desiredName) != 0;
  decision.changeRole = info.role != desiredRole;
  return decision;
}

namespace detail {
// 칸 하나를 숫자로 읽습니다. 비었거나 범위 밖이면 false입니다.
inline bool readFloat(const char* text, float min, float max, float& out) {
  if (!text[0]) return false;
  char* end = nullptr;
  const float value = strtof(text, &end);
  if (!end || *end != '\0' || value < min || value > max) return false;
  out = value;
  return true;
}
inline bool readInt(const char* text, int min, int max, int& out) {
  if (!text[0]) return false;
  char* end = nullptr;
  const long value = strtol(text, &end, 10);
  if (!end || *end != '\0' || value < min || value > max) return false;
  out = int(value);
  return true;
}
// 숫자 칸을 글자로 붙입니다. 값이 없으면 빈 칸만 남깁니다.
inline int appendFloat(char* buf, size_t size, int used, bool has, float value,
                       const char* format) {
  if (used < 0 || size_t(used) >= size) return -1;
  if (!has) return used + snprintf(buf + used, size - used, ",");
  return used + snprintf(buf + used, size - used, format, double(value));
}
inline int appendInt(char* buf, size_t size, int used, bool has, int value) {
  if (used < 0 || size_t(used) >= size) return -1;
  if (!has) return used + snprintf(buf + used, size - used, ",");
  return used + snprintf(buf + used, size - used, ",%d", value);
}
}  // namespace detail

// "MIRA1,7,24.50,40.10,1013.2,3.920,450,128,153,102,1,MIRA-B01" 해석하기.
// 맨 끝 이름 칸은 없어도 됩니다 (옛 펌웨어). 이름 규칙에 안 맞으면
// 이름만 빈 값으로 두고 나머지 측정값은 살립니다.
// The trailing name is optional; an invalid name is dropped only.
// 칸이 비었거나 범위 밖이면 그 칸만 버리고 나머지는 살립니다.
inline bool parsePeerFrame(const char* line, PeerFrame& out) {
  out = PeerFrame{};
  if (!line || strncmp(line, "MIRA1,", 6) != 0) return false;
  char field[24];
  const char* p = line + 6;
  int sequence = 0;
  p = copyField(p, field, sizeof(field));
  if (!detail::readInt(field, 0, 2000000000, sequence)) return false;
  out.sequence = uint32_t(sequence);
  p = copyField(p, field, sizeof(field));
  out.hasTemperature = detail::readFloat(field, -40, 85, out.temperatureC);
  p = copyField(p, field, sizeof(field));
  out.hasHumidity = detail::readFloat(field, 0, 100, out.humidityPct);
  p = copyField(p, field, sizeof(field));
  out.hasPressure = detail::readFloat(field, 300, 1200, out.pressureHpa);
  p = copyField(p, field, sizeof(field));
  out.hasBattery = detail::readFloat(field, 0, 6, out.batteryV);
  p = copyField(p, field, sizeof(field));
  out.hasDistance = detail::readInt(field, 0, 10000, out.distanceMm);
  bool rgbOk = true;
  for (int i = 0; i < 3; ++i) {
    p = copyField(p, field, sizeof(field));
    rgbOk = detail::readInt(field, 0, 255, out.rgb[i]) && rgbOk;
  }
  out.hasRgb = rgbOk;
  p = copyField(p, field, sizeof(field));
  int camera = 0;
  out.cameraReady = detail::readInt(field, 0, 1, camera) && camera == 1;
  // 마지막 이름 칸 (있으면). 규칙에 맞는 이름만 저장합니다.
  char name[17];
  copyField(p, name, sizeof(name));
  if (isValidSatelliteName(name)) memcpy(out.name, name, strlen(name) + 1);
  return true;
}

// 내 측정값을 한 줄 글자로 만듭니다. 끝에는 CR(\r)이 붙습니다.
// Format our telemetry as one line, ending with CR. Returns length or -1.
inline int formatPeerFrame(char* buf, size_t size, const PeerFrame& frame) {
  int used = snprintf(buf, size, "MIRA1,%lu", (unsigned long)frame.sequence);
  used = detail::appendFloat(buf, size, used, frame.hasTemperature,
                             frame.temperatureC, ",%.2f");
  used = detail::appendFloat(buf, size, used, frame.hasHumidity,
                             frame.humidityPct, ",%.2f");
  used = detail::appendFloat(buf, size, used, frame.hasPressure,
                             frame.pressureHpa, ",%.1f");
  used = detail::appendFloat(buf, size, used, frame.hasBattery, frame.batteryV,
                             ",%.3f");
  used = detail::appendInt(buf, size, used, frame.hasDistance, frame.distanceMm);
  for (int i = 0; i < 3; ++i)
    used = detail::appendInt(buf, size, used, frame.hasRgb, frame.rgb[i]);
  used = detail::appendInt(buf, size, used, true, frame.cameraReady ? 1 : 0);
  // 맨 끝에 내 이름 칸을 붙입니다. 이름이 비어도 쉼표는 남겨서
  // 칸 수가 항상 같게 합니다. / Always emit the name field.
  if (used < 0 || size_t(used) >= size) return -1;
  used += snprintf(buf + used, size - used, ",%s", frame.name);
  if (used < 0 || size_t(used) + 2 > size) return -1;
  buf[used++] = '\r';
  buf[used] = '\0';
  return used;
}

}  // namespace extble
