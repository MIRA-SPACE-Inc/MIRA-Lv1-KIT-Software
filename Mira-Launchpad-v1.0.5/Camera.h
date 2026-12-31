#pragma once
class WebServer;
bool startCamera();
const char* cameraModel();
bool testCameraJpeg();
// 사진을 찍어 보냅니다. 성공하면 true, 실패하면 false를 돌려줍니다.
// 성공했을 때만 남은 토큰 수를 응답 헤더에 넣어 보냅니다.
// Capture and send one JPEG. Returns true on success, false on failure.
// Token headers are sent only on success.
bool sendCameraJpeg(WebServer& http, int tokensRemaining, int tokensTotal);
