#include <Arduino.h>
#include <WebServer.h>
#include <esp_system.h>
#include <esp_timer.h>
#include "BoardConfig.h"
#include "DashboardHttp.h"
#include "web_assets.h"

namespace {
constexpr int64_t SESSION_IDLE_US = 30LL * 60 * 1000 * 1000;
constexpr char COOKIE_NAME[] = "mira_session";
constexpr char COOKIE_PREFIX[] = "mira_session=";
constexpr char COOKIE_FLAGS[] = "; Path=/api/v1/; HttpOnly; SameSite=Strict";
constexpr char CLIENT_HEADER[] = "X-Mira-Client";
constexpr char TOKEN_HEADER[] = "X-Mira-Token";
constexpr char AUTH_MODE_HEADER[] = "X-Mira-Auth-Mode";

struct Session {
  char token[33]{};
  int64_t lastSeen = 0;
};
Session sessions[2];

bool isDashboardRequest(WebServer& server) {
  return server.header(CLIENT_HEADER) == "dashboard";
}

// CORS를 허용할 출처인지 확인합니다. 단일 HTML 파일(file://)은
// Origin이 "null"로 오고, 로컬 개발은 localhost, 같은 와이파이의
// 다른 기기는 사설 IP 출처입니다. 공개 웹사이트 출처는 허용하지
// 않습니다. (HTTPS 사이트는 혼합 콘텐츠 차단으로 어차피 못 붙습니다.)
// Decide whether an Origin may use CORS. A single HTML file opened
// as file:// sends Origin "null"; local development uses localhost;
// another device on the same Wi-Fi has a private-IP origin. Public
// website origins are not allowed.
bool isAllowedOrigin(const String& origin) {
  if (origin == "null") return true;  // file:// 단일 HTML
  String rest = origin;
  if (rest.startsWith("http://")) rest = rest.substring(7);
  else if (rest.startsWith("https://")) rest = rest.substring(8);
  else return false;
  int end = rest.length();
  for (int i = 0; i < int(rest.length()); ++i) {
    if (rest[i] == ':' || rest[i] == '/') { end = i; break; }
  }
  String host = rest.substring(0, end);
  host.toLowerCase();
  if (host == "localhost" || host == "127.0.0.1" || host == "[::1]") return true;
  int a = -1, b = -1, c = -1, d = -1;
  if (sscanf(host.c_str(), "%d.%d.%d.%d", &a, &b, &c, &d) != 4) return false;
  if (a < 0 || a > 255 || b < 0 || b > 255 || c < 0 || c > 255 || d < 0 || d > 255) return false;
  if (a == 10 || a == 127) return true;
  if (a == 172 && b >= 16 && b <= 31) return true;
  if (a == 192 && b == 168) return true;
  return false;
}

// 허용된 출처에만 CORS 헤더를 붙입니다. "*"를 쓰지 않는 이유는
// 쿠키 인증(credentials)을 함께 쓰려면 출처를 정확히 반영해야
// 하고, 아무 웹사이트나 위성에 붙는 것도 막기 위해서입니다.
// Attach CORS headers only for an allowed origin. "*" cannot be
// used with credentialed requests, and reflecting only allowlisted
// origins keeps arbitrary websites away from the satellite.
void addCorsHeaders(WebServer& server) {
  const String origin = server.header("Origin");
  if (!origin.length() || !isAllowedOrigin(origin)) return;
  server.sendHeader("Access-Control-Allow-Origin", origin);
  server.sendHeader("Vary", "Origin");
  server.sendHeader("Access-Control-Allow-Credentials", "true");
  server.sendHeader("Access-Control-Allow-Methods", "GET, POST, DELETE, OPTIONS");
  server.sendHeader("Access-Control-Allow-Headers",
                    "Authorization, Content-Type, X-Mira-Client, X-Mira-Token, X-Mira-Auth-Mode");
  server.sendHeader("Access-Control-Expose-Headers", "X-Mira-Sample-Age-Ms");
  server.sendHeader("Access-Control-Max-Age", "600");
  if (server.header("Access-Control-Request-Private-Network") == "true") {
    server.sendHeader("Access-Control-Allow-Private-Network", "true");
  }
}

// 토큰 비교는 글자 수만큼 끝까지 비교합니다(타이밍 공격 방지).
// Compare tokens in constant time.
bool tokenEquals(const char* stored, const char* given) {
  if (!stored[0]) return false;
  uint8_t diff = 0;
  for (int i = 0; i < 32; ++i) diff |= uint8_t(stored[i] ^ given[i]);
  return diff == 0;
}

Session* findSessionByToken(const char* token) {
  const int64_t now = esp_timer_get_time();
  for (auto& slot : sessions) {
    if (slot.token[0] && now - slot.lastSeen < SESSION_IDLE_US && tokenEquals(slot.token, token)) {
      slot.lastSeen = now;
      return &slot;
    }
  }
  return nullptr;
}

// 세션 확인: 토큰 헤더(X-Mira-Token)를 먼저 보고, 없으면 기존
// 쿠키를 봅니다. 단일 HTML(file://)은 쿠키를 쓸 수 없어 토큰
// 헤더를 쓰고, 프록시/위성 내장 페이지는 쿠키 그대로 동작합니다.
// Session lookup: token header first (single HTML file, where
// cookies cannot work), then the existing cookie (proxy mode and
// the page served by the satellite itself).
Session* getSession(WebServer& server) {
  const String headerToken = server.header(TOKEN_HEADER);
  if (headerToken.length() == 32) {
    if (Session* slot = findSessionByToken(headerToken.c_str())) return slot;
  }
  const String cookies = server.header("Cookie");
  for (int offset = 0; offset < int(cookies.length());) {
    int end = cookies.indexOf(';', offset);
    if (end < 0) end = cookies.length();
    String cookie = cookies.substring(offset, end);
    cookie.trim();
    if (cookie.startsWith(COOKIE_PREFIX) && cookie.length() == sizeof(COOKIE_PREFIX) - 1 + 32) {
      const char* token = cookie.c_str() + sizeof(COOKIE_PREFIX) - 1;
      if (Session* slot = findSessionByToken(token)) return slot;
    }
    offset = end + 1;
  }
  return nullptr;
}

void startSession(WebServer& server) {
  if (!isDashboardRequest(server)) {
    server.send(403, "text/plain", "Dashboard client required");
    return;
  }
  if (!server.authenticate(HTTP_USER, HTTP_PASSWORD)) {
    server.send(401, "text/plain", "Invalid HTTP credentials");
    return;
  }
  Session* slot = getSession(server);
  const int64_t now = esp_timer_get_time();
  if (!slot) {
    slot = &sessions[0];
    for (auto& candidate : sessions) {
      if (!candidate.token[0] || now - candidate.lastSeen >= SESSION_IDLE_US) {
        slot = &candidate;
        break;
      }
      if (now - candidate.lastSeen > now - slot->lastSeen) slot = &candidate;
    }
  }
  // 토큰은 난수 128비트입니다. 추측할 수 없습니다.
  // The token is 128 bits of hardware randomness.
  uint8_t random[16];
  esp_fill_random(random, sizeof(random));
  for (size_t i = 0; i < sizeof(random); ++i) {
    snprintf(slot->token + 2 * i, 3, "%02x", unsigned(random[i]));
  }
  slot->lastSeen = now;
  server.sendHeader("Set-Cookie", String(COOKIE_PREFIX) + slot->token + COOKIE_FLAGS);
  if (server.header(AUTH_MODE_HEADER) == "token") {
    // 단일 HTML용: 토큰을 응답 본문으로도 돌려줍니다. 이후 요청은
    // X-Mira-Token 헤더에 이 값을 넣어 보냅니다. 만료는 쿠키와
    // 같은 30분 무활동 기준입니다.
    // For the single HTML file: also return the token in the body.
    // Later requests send it as the X-Mira-Token header. Idle expiry
    // is the same 30 minutes as the cookie session.
    server.send(200, "application/json",
                String("{\"ok\":true,\"token\":\"") + slot->token + "\"}");
    return;
  }
  server.send(204, "text/plain", "");
}
}

bool authorizeApi(WebServer& server) {
  addCorsHeaders(server);
  server.sendHeader("Cache-Control", "no-store");
  if (isDashboardRequest(server)) {
    if (getSession(server)) return true;
    server.send(401, "text/plain", "Dashboard login required");
    return false;
  }
  if (server.authenticate(HTTP_USER, HTTP_PASSWORD)) return true;
  server.requestAuthentication(BASIC_AUTH, "MIRA ESP32");
  return false;
}

bool authorizeDashboard(WebServer& server) {
  if (isDashboardRequest(server)) return authorizeApi(server);
  addCorsHeaders(server);
  server.sendHeader("Cache-Control", "no-store");
  server.send(403, "text/plain", "Dashboard client required");
  return false;
}

void attachDashboardRoutes(WebServer& server) {
  const char* headers[] = {"Cookie", "If-None-Match", CLIENT_HEADER, TOKEN_HEADER,
                           AUTH_MODE_HEADER, "Origin",
                           "Access-Control-Request-Private-Network"};
  server.collectHeaders(headers, sizeof(headers) / sizeof(headers[0]));
  const auto redirect = [&server] {
    server.sendHeader("Location", "/launchpad/");
    server.sendHeader("Cache-Control", "no-store");
    server.send(302, "text/plain", "");
  };
  server.on("/", HTTP_GET, redirect);
  server.on("/launchpad", HTTP_GET, redirect);
  for (const auto& item : launchpadAssets) {
    const LaunchpadAsset* asset = &item;
    server.on(asset->path, HTTP_GET, [&server, asset] {
      server.sendHeader("Cache-Control", "no-cache");
      server.sendHeader("ETag", asset->etag);
      if (server.header("If-None-Match") == asset->etag) {
        server.send(304, asset->mime, "");
        return;
      }
      server.sendHeader("Content-Encoding", "gzip");
      server.sendHeader("X-Content-Type-Options", "nosniff");
      if (strcmp(asset->path, "/launchpad/") == 0) {
        server.sendHeader("Content-Security-Policy",
          "default-src 'self'; style-src 'self' 'unsafe-inline'; img-src 'self' blob: data:; "
          "object-src 'none'; frame-ancestors 'none'; base-uri 'none'; form-action 'self'");
      }
      server.send_P(200, asset->mime, reinterpret_cast<const char*>(asset->data), asset->size);
    });
  }
  server.on("/api/v1/session", HTTP_POST, [&server] {
    addCorsHeaders(server);
    server.sendHeader("Cache-Control", "no-store");
    startSession(server);
  });
  server.on("/api/v1/session", HTTP_GET, [&server] {
    addCorsHeaders(server);
    server.sendHeader("Cache-Control", "no-store");
    const bool valid = isDashboardRequest(server) && getSession(server);
    server.send(valid ? 204 : 401, "text/plain", "");
  });
  server.on("/api/v1/session", HTTP_DELETE, [&server] {
    addCorsHeaders(server);
    server.sendHeader("Cache-Control", "no-store");
    if (!isDashboardRequest(server)) {
      server.send(403, "text/plain", "Dashboard client required");
      return;
    }
    if (Session* slot = getSession(server)) slot->token[0] = '\0';
    server.sendHeader("Set-Cookie", String(COOKIE_NAME) + "=; Max-Age=0" + COOKIE_FLAGS);
    server.send(204, "text/plain", "");
  });
  // CORS 프리플라이트(OPTIONS)는 경로마다 등록하지 않고 여기서
  // 한 번에 답합니다. 등록되지 않은 경로는 기존처럼 404입니다.
  // Answer every CORS preflight (OPTIONS) in one place; unknown
  // paths still get the usual 404.
  server.onNotFound([&server] {
    if (server.method() == HTTP_OPTIONS && server.uri().startsWith("/api/v1/")) {
      addCorsHeaders(server);
      server.sendHeader("Cache-Control", "no-store");
      server.send(204, "text/plain", "");
      return;
    }
    if (server.uri().startsWith("/api/v1/")) addCorsHeaders(server);
    server.send(404, "text/plain", "Not found");
  });
}
