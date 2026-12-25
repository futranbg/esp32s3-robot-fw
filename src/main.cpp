// Robot ESP32-S3 fw1.2.1 (fw1.2.0 + clearer watch face + glance on threshold peak + tuned radar UI) — gait onboard + stream RC + remote web + OLED
// Servo: [0] hong PHAI (1850=mo truoc), [1] hong TRAI (1150=mo truoc), [2] co chan PHAI (1850=nhon), [3] co chan TRAI (1150=nhon)
// OLED I2C SDA=16 SCL=17 (SH1106 1.3") ve mat bieu cam: idle chop mat / happy khi di / sleep sau 20s khong lenh / dizzy sau khi xoay / surprised khi stop
// API: /api/status /api/servo /api/servo-all /api/walk /api/turn /api/pose /api/stop /api/stream {"vx":-1..1,"wz":-1..1} (watchdog 350ms)
// Web dieu khien tai ch: /remote (joystick gui stream) — chi LAN, khong ra internet
#include <Arduino.h>
#include <Wire.h>
#include <U8g2lib.h>
#include <WiFi.h>
#include <ESPmDNS.h>
#include <WebServer.h>
#include <Preferences.h>
#include <ArduinoJson.h>
#include <WiFiClient.h>
#include <HTTPClient.h>
#include <ESP_I2S.h>
#include <WiFiClientSecure.h>
#include <Update.h>
#include <esp_system.h>
#include <WebSocketsServer.h>
#include "motion_lib_generated.h"
#include "csi_sense.h"
#include "radar_html.h"

const int servoPins[4] = {4, 5, 6, 7};
const int PWM_FREQ = 50;
const int PWM_RES = 14;
const int MIN_US = 1000;
const int MAX_US = 2000;
const int BAT_PIN = 1;  // ADC1_CH0 do pin 2S qua cau chia ap (GPIO1 la chan ADC, khong doi)
#define OLED_IS_SH1106 1
#if OLED_IS_SH1106
U8G2_SH1106_128X64_NONAME_F_HW_I2C u8g2(U8G2_R0, U8X8_PIN_NONE);
#else
U8G2_SSD1306_128X64_NONAME_F_HW_I2C u8g2(U8G2_R0, U8X8_PIN_NONE);
#endif

WebServer server(80);
WebSocketsServer webSocket(81);
bool wsAuthed[8] = {false};
int wsAuthCount = 0;
unsigned long wsLastPushMs = 0;
String robotPass = "";
String robotToken = "";
bool needAuth() {
  if (robotToken.length() > 0) {
    String h = server.header("X-Robot-Token");
    if (h.length() == robotToken.length() && h == robotToken) return false;
    if (server.hasArg("token") && server.arg("token") == robotToken) return false;
  }
  if (robotPass.length() == 0) return false;
  if (server.authenticate("robot", robotPass.c_str())) return false;
  server.requestAuthentication(); return true;
}
Preferences prefs;
bool demoMode = true;
bool staMode = false;
int servoUs[4] = {1500, 1500, 1500, 1500};
String myIp = "-";
unsigned long lastOledMs = 0;
unsigned long lastCmdMs = 0;
bool relaxed = false;
const unsigned long RELAX_IDLE_MS = 60000UL;
unsigned long lastStreamMs = 0;
unsigned long exprFlashUntil = 0;
int exprFlash = 0;
unsigned long wifiUpSince = 0;
int manualFace = -1;
unsigned long manualFaceUntil = 0;
String modeStr = "idle";
const char* FW_VERSION = "1.2.1";
const float ASYM_FWD = 0.02f;   // hieu chuan sine-asym: di tien
const float ASYM_BWD = -0.12f;  // di lui
const float MOTION_SPEED_US = 800.0f; // us/giay: toc do co dinh khi phat motion JSON (bo qua timestamp)
const char* OTA_MANIFEST_URL = "https://futranbg.github.io/esp32s3-robot-fw/manifest.json";
const char* OTA_FIRMWARE_URL = "https://futranbg.github.io/esp32s3-robot-fw/fw/firmware.bin";
bool partyActive = false;
float partyT = 0.0f;
bool otaBusy = false;
int otaPct = 0;
String otaMsg = "";
bool otaPending = false;
bool otaForceReq = false;

const float STEP_DUR = 0.55f;
const float AMP_US = 235.0f;
const float LIFT_US = 150.0f;
const float ROLL_AMP = 165.0f;  // bien do roll co chan (uS) — dồn trọng tâm ngang
struct Gait {
  bool active = false;
  bool stopping = false;
  bool stream = false;
  int dir = 1;
  int turn = 0;
  float turnMix = 0.0f;
  float stepDur = STEP_DUR;
  int totalSteps = 0;
  float phase = 0.0f;
  float amp = 0.0f;
  float ampTarget = 0.0f;
} gait;
struct PoseAnim { bool active=false; float t=0; int from[4]; int to[4]; } poseAnim;
// ---- Motion file player (JSON keyframes) ----
struct MFrame { float t; int us[4]; float m[4]; };
struct Motion {
  bool active = false;
  float t = 0; float dur = 0;
  int loops = 0; int loopsDone = 0;
  String name = "-";
  float asym = ASYM_FWD;
  float speed = MOTION_SPEED_US;
  int seg = 0; float segPos = 0.0f;
  int prevUs[4] = {1500,1500,1500,1500};
  std::vector<MFrame> fr;
} motion;
struct SeqSeg { const BuiltinMotion* bm = nullptr; int loops = 0; float speed = MOTION_SPEED_US; float asym = ASYM_FWD; };
const int SEQ_MAX = 12;
SeqSeg seqSegs[SEQ_MAX];
int seqLen = 0, seqIdx = 0;
bool seqActive = false;
// ---- Che do hoat dong + moi action bat dau bang 1500,1500,1500,1500 ----
enum ActionKind { ACT_NONE=0, ACT_GAIT, ACT_POSE, ACT_MOTION, ACT_PARTY, ACT_RELAX, ACT_OTA };
struct NeutralBlend {
  bool active=false; float t=0; float dur=0.35f;
  int from[4] = {1500,1500,1500,1500};
  ActionKind next = ACT_NONE;
  bool otaForce = false;
  int pDir=1, pTurn=0, pSteps=4; bool pStream=false;
  float pStepDur=STEP_DUR, pAmp=AMP_US, pTurnMix=1.0f;
  int pPose[4] = {1500,1500,1500,1500};
} nb;

int usToDuty(int us) {
  long d = (long)us * 16384L / 20000L;
  if (d < 0) d = 0; if (d > 16383) d = 16383; return (int)d;
}
void applyUs(int idx, int us) {
  us = constrain(us, MIN_US, MAX_US);
  servoUs[idx] = us;
  relaxed = false;
  ledcWrite(servoPins[idx], usToDuty(us));
}
void relaxServos() {
  // Chi goi sau khi servo da ve center (neutral blend); luc nghi van giu logic center 1500.
  for (int i = 0; i < 4; i++) { servoUs[i] = 1500; ledcWrite(servoPins[i], 0); }
  relaxed = true;
}
void wakeFromRelax() {
  if (!relaxed) return;
  relaxed = false;
  if (modeStr == "relax") modeStr = "idle";
  // Sau relax (thuc day): luon bat lai dung center 1500 truoc khi chay tiep action.
  for (int i = 0; i < 4; i++) ledcWrite(servoPins[i], usToDuty(1500));
  servoUs[0] = servoUs[1] = servoUs[2] = servoUs[3] = 1500;
}
void touchCmd() { lastCmdMs = millis(); wakeFromRelax(); }
float readBatteryV() {
  long s = 0; for (int i = 0; i < 8; i++) { s += analogRead(BAT_PIN); delay(2); }
  return (s / 8.0f) / 4095.0f * 3.3f * (133.0f / 33.0f);
}
int batteryPct(float v) {
  if (v >= 8.35f) return 100; if (v >= 7.9f) return 85; if (v >= 7.5f) return 65;
  if (v >= 7.15f) return 45; if (v >= 6.85f) return 25; if (v >= 6.6f) return 12;
  if (v >= 6.4f) return 5; return 0;
}
bool extractInt(const String& j, const char* key, int& out) {
  String pat = String("\"") + key + "\"";
  int p = j.indexOf(pat); if (p < 0) return false;
  int c = j.indexOf(':', p + pat.length()); if (c < 0) return false;
  out = j.substring(c + 1).toInt(); return true;
}
bool extractStr(const String& j, const char* key, String& out) {
  String pat = String("\"") + key + "\"";
  int p = j.indexOf(pat); if (p < 0) return false;
  int a = j.indexOf('"', j.indexOf(':', p + pat.length())); if (a < 0) return false;
  int b = j.indexOf('"', a + 1); if (b < 0) return false;
  out = j.substring(a + 1, b); return true;
}
float extractFloat(const String& j, const char* key, float def) {
  String pat = String("\"") + key + "\"";
  int p = j.indexOf(pat); if (p < 0) return def;
  int c = j.indexOf(':', p + pat.length()); if (c < 0) return def;
  return j.substring(c + 1).toFloat();
}
void cancelGait() { gait.active = false; gait.stopping = false; gait.stream = false; poseAnim.active = false; motion.active = false; partyActive = false; nb.active = false; nb.next = ACT_NONE; seqActive = false; }
void activateGaitNow(int dir, int turn, int steps, bool stream, float stepDur, float ampTarget, float turnMix) {
  demoMode = false; touchCmd();
  poseAnim.active = false;
  gait.dir = dir; gait.turn = turn; gait.turnMix = turnMix;
  gait.stepDur = stepDur;
  gait.totalSteps = max(1, steps);
  gait.phase = 0.0f; gait.amp = 0.0f; gait.ampTarget = ampTarget;
  gait.stopping = false; gait.stream = stream; gait.active = true;
}
void gaitEnd() {
  if (gait.turn != 0) { exprFlash = 2; exprFlashUntil = millis() + 1600; }
  bool wasStream = gait.stream;
  gait.active = false; gait.stream = false;
  for (int i = 0; i < 4; i++) applyUs(i, 1500);
  if (wasStream) demoMode = true;
}
void gaitUpdate(float dt) {
  if (!gait.active) return;
  float rate = gait.stopping ? 3.0f : 1.4f;
  gait.amp += (gait.ampTarget - gait.amp) * min(1.0f, dt * rate * 2.2f);
  float cycleDur = gait.stepDur * 2.0f;
  gait.phase += gait.dir * (2.0f * PI * dt / cycleDur);
  float totalPhase = PI * gait.totalSteps;
  float travelled = fabsf(gait.phase);
  if (!gait.stopping && !gait.stream && travelled >= totalPhase * 0.72f) { gait.stopping = true; gait.ampTarget = 0.0f; }
  if (gait.stopping && gait.amp < 8.0f) { gaitEnd(); return; }
  if (!gait.stream && travelled >= totalPhase && gait.amp < 8.0f) { gaitEnd(); return; }
  float asym = (gait.dir > 0 ? ASYM_FWD : ASYM_BWD) * (1.0f - fabsf(gait.turnMix));
  float ampR = gait.amp * (1.0f + asym), ampL = gait.amp * (1.0f - asym);
  float inner = gait.amp * (1.0f - 0.6f * fabsf(gait.turnMix));
  if (gait.turn < 0) ampL = inner; else if (gait.turn > 0) ampR = inner;
  float pR = gait.phase;
  float pL = gait.phase + PI;
  int hipRoff = (int)(ampR * sinf(pR));
  int hipLoffUs = (int)(ampL * sinf(pL));
  int usR = 1500 + hipRoff;
  int usL = 1500 - hipLoffUs;
  // Co chan la truc ROLL (Otto-style): don trong tam sang chan tru, lech pha 90 do so voi hong
  float rollScale = gait.amp / AMP_US;
  int ankR = 1500 + (int)(ROLL_AMP * rollScale * sinf(pR - gait.dir * PI / 2.0f));
  int ankL = 1500 - (int)(ROLL_AMP * rollScale * sinf(pL - gait.dir * PI / 2.0f));
  applyUs(0, usR); applyUs(1, usL); applyUs(2, ankR); applyUs(3, ankL);
}
void poseUpdate(float dt) {
  if (!poseAnim.active) return;
  poseAnim.t += dt / 0.6f;
  float t = min(1.0f, poseAnim.t);
  float e = t * t * (3.0f - 2.0f * t);
  for (int i = 0; i < 4; i++) applyUs(i, poseAnim.from[i] + (int)((poseAnim.to[i] - poseAnim.from[i]) * e));
  if (t >= 1.0f) poseAnim.active = false;
}
void startPose(const int target[4]) {
  demoMode = false; touchCmd(); gait.active = false; gait.stream = false;
  for (int i = 0; i < 4; i++) poseAnim.from[i] = servoUs[i];
  for (int i = 0; i < 4; i++) poseAnim.to[i] = target[i];
  poseAnim.t = 0; poseAnim.active = true;
}
String gaitStateStr() {
  if (!gait.active) return "none";
  String s = gait.stream ? "stream" : (gait.turn < 0 ? "turnL" : (gait.turn > 0 ? "turnR" : (gait.dir > 0 ? "fwd" : "back")));
  int half = (int)(fabsf(gait.phase) / PI);
  return s + " " + String(half) + "/" + String(gait.totalSteps);
}
// ---- OLED expressive face renderer (128x64 SH1106), face scaled 1.2x ----
enum FaceId { FACE_SMILE=0, FACE_CALM, FACE_WINK, FACE_TOUCHED, FACE_GRIN, FACE_BEAM, FACE_SUSPICIOUS, FACE_CRAZY, FACE_PAIN, FACE_ANNOYED, FACE_SAD, FACE_CRY, FACE_ANGRY, FACE_TEAR, FACE_PLEAD, FACE_VICTORY, FACE_THUMB, FACE_LOVE, FACE_SICK, FACE_WATCH };
const float FACE_SCALE = 1.2f;
int faceSx(int x) { return 64 + (int)lroundf(((float)x - 64.0f) * FACE_SCALE); }
int faceSy(int y) { return 32 + (int)lroundf(((float)y - 32.0f) * FACE_SCALE); }
int faceSv(int v) { return (int)lroundf((float)v * FACE_SCALE); }
struct FaceGfx {
  void setDrawColor(int c) { u8g2.setDrawColor(c); }
  void drawLine(int x0, int y0, int x1, int y1) { u8g2.drawLine(faceSx(x0), faceSy(y0), faceSx(x1), faceSy(y1)); }
  void drawHLine(int x, int y, int w) {
    if (w <= 0) return;
    int x0 = faceSx(x), x1 = faceSx(x + w - 1);
    if (x1 < x0) { int t = x0; x0 = x1; x1 = t; }
    u8g2.drawHLine(x0, faceSy(y), x1 - x0 + 1);
  }
  void drawVLine(int x, int y, int h) {
    if (h <= 0) return;
    int y0 = faceSy(y), y1 = faceSy(y + h - 1);
    if (y1 < y0) { int t = y0; y0 = y1; y1 = t; }
    u8g2.drawVLine(faceSx(x), y0, y1 - y0 + 1);
  }
  void fillEllipse(int cx, int cy, int rx, int ry) {
    if (rx < 1) rx = 1; if (ry < 1) ry = 1;
    int icx = faceSx(cx), icy = faceSy(cy);
    int srx = faceSv(rx), sry = faceSv(ry);
    if (srx < 1) srx = 1; if (sry < 1) sry = 1;
    for (int dy = -sry; dy <= sry; dy++) {
      float k = 1.0f - (float)(dy * dy) / (float)(sry * sry);
      int dx = (int)(srx * sqrtf(k > 0.0f ? k : 0.0f) + 0.5f);
      u8g2.drawHLine(icx - dx, icy + dy, 2 * dx + 1);
    }
  }
  void drawDisc(int x, int y, int r) { fillEllipse(x, y, r, r); }
  void drawCircle(int x, int y, int r) { u8g2.drawCircle(faceSx(x), faceSy(y), max(1, faceSv(r))); }
  void drawTriangle(int x0, int y0, int x1, int y1, int x2, int y2) { u8g2.drawTriangle(faceSx(x0), faceSy(y0), faceSx(x1), faceSy(y1), faceSx(x2), faceSy(y2)); }
  void drawRFrame(int x, int y, int w, int h, int r) {
    if (w <= 0 || h <= 0) return;
    int x0 = faceSx(x), x1 = faceSx(x + w - 1);
    int y0 = faceSy(y), y1 = faceSy(y + h - 1);
    if (x1 < x0) { int t = x0; x0 = x1; x1 = t; }
    if (y1 < y0) { int t = y0; y0 = y1; y1 = t; }
    u8g2.drawRFrame(x0, y0, x1 - x0 + 1, y1 - y0 + 1, max(1, faceSv(r)));
  }
};
FaceGfx faceG;
void fillEllipse(int cx, int cy, int rx, int ry) { faceG.fillEllipse(cx, cy, rx, ry); }
void drawCurve(int cx, int cy, int half, int depth, bool up) {
  if (half < 1) return;
  int px = cx - half, py = cy;
  for (int x = -half + 1; x <= half; x++) {
    float f = (float)x / (float)half;
    int y = cy + (int)((up ? -1.0f : 1.0f) * (float)depth * (1.0f - f * f));
    faceG.drawLine(px, py, cx + x, y); px = cx + x; py = y;
  }
}
void eyeOpen(int cx, int cy, int rx, int ry, int look, bool sparkle) {
  fillEllipse(cx, cy, rx, ry);
  int prx = rx / 2; if (prx < 1) prx = 1;
  int pry = ry / 2; if (pry < 1) pry = 1;
  faceG.setDrawColor(0); fillEllipse(cx + look, cy, prx, pry);
  if (sparkle) { faceG.setDrawColor(1); faceG.drawDisc(cx + look - 1, cy - 1, 1); }
  faceG.setDrawColor(1);
}
void eyeLine(int cx, int cy, int half) {
  faceG.drawLine(cx - half, cy, cx + half, cy);
  faceG.drawLine(cx - half + 1, cy + 1, cx + half - 1, cy + 1);
}
void browLine(int x1, int y1, int x2, int y2) {
  faceG.drawLine(x1, y1, x2, y2);
  faceG.drawLine(x1, y1 + 1, x2, y2 + 1);
}
void mouthSmile(int cx, int y, int half, int depth) { drawCurve(cx, y, half, depth, false); }
void mouthFrown(int cx, int y, int half, int depth) { drawCurve(cx, y, half, depth, true); }
void mouthOpen(int cx, int top, int hw, int h, int tongue) {
  if (hw < 1) hw = 1; if (h < 1) h = 1;
  int scx = faceSx(cx), stop = faceSy(top);
  int shw = max(1, faceSv(hw)), sh = max(1, faceSv(h));
  for (int dy = 0; dy <= sh; dy++) {
    float f = (float)dy / (float)sh;
    int dx = (int)(shw * sqrtf(1.0f - f * f) + 0.5f);
    u8g2.drawHLine(scx - dx, stop + dy, 2 * dx + 1);
  }
  if (tongue) { faceG.setDrawColor(0); fillEllipse(cx, top + h - 1, hw / 2, h / 4 > 0 ? h / 4 : 1); faceG.setDrawColor(1); }
}
void mouthWave(int cx, int cy, int half, int amp) {
  int px = cx - half, py = cy;
  for (int x = -half + 1; x <= half; x++) {
    int y = cy + (int)(amp * sinf((float)x * 0.9f));
    faceG.drawLine(px, py, cx + x, y); px = cx + x; py = y;
  }
}
void tearDrop(int x, int y, int s) {
  faceG.drawTriangle(x - s, y, x, y - s * 2, x + s, y);
  fillEllipse(x, y + 1, s, s + 1);
}
void iconPeace(int x, int y) {
  fillEllipse(x, y + 5, 5, 4);
  faceG.drawLine(x - 1, y + 2, x - 5, y - 7);
  faceG.drawLine(x + 1, y + 2, x + 5, y - 7);
  faceG.drawLine(x - 4, y + 5, x - 8, y + 2);
  faceG.setDrawColor(0); faceG.drawLine(x - 2, y + 5, x + 3, y + 5); faceG.setDrawColor(1);
}
void iconThumb(int x, int y) {
  fillEllipse(x, y + 4, 6, 5);
  fillEllipse(x - 5, y - 3, 2, 5);
  faceG.setDrawColor(0);
  faceG.drawLine(x - 2, y + 2, x + 3, y + 2);
  faceG.drawLine(x - 1, y + 5, x + 3, y + 5);
  faceG.setDrawColor(1);
}
void iconLove(int x, int y) {
  fillEllipse(x, y + 5, 5, 4);
  faceG.drawLine(x - 2, y + 3, x - 7, y - 1);
  faceG.drawLine(x - 1, y + 2, x - 1, y - 7);
  faceG.drawLine(x + 3, y + 3, x + 6, y - 5);
  fillEllipse(x + 3, y - 11, 2, 2); fillEllipse(x + 7, y - 11, 2, 2);
  faceG.drawLine(x + 1, y - 9, x + 9, y - 9); faceG.drawLine(x + 9, y - 9, x + 5, y - 5); faceG.drawLine(x + 5, y - 5, x + 1, y - 9);
}
void drawFace(FaceId f, unsigned long now) {
  bool blink = ((now + 1100UL) % 4300UL) < 130UL;
  int look = (int)(sinf((float)now / 1100.0f) * 1.5f);
  int lx = 40, rx = 88, ey = 24;
  switch (f) {
    case FACE_CALM: {
      int br = (int)(sinf((float)now / 1700.0f) * 1.0f);
      drawCurve(lx, ey - 2, 7, 4, false); drawCurve(rx, ey - 2, 7, 4, false);
      mouthSmile(64, 45 + br, 11, 4);
    } break;
    case FACE_WINK:
      eyeOpen(lx, ey, 7, 8, look, true);
      drawCurve(rx, ey + 1, 7, 4, true);
      mouthSmile(64, 44, 12, 5);
      break;
    case FACE_TOUCHED:
      eyeOpen(lx, ey, 8, 9, look / 2, true); eyeOpen(rx, ey, 8, 9, look / 2, true);
      browLine(lx - 8, 18, lx + 5, 13); browLine(rx + 8, 18, rx - 5, 13);
      mouthSmile(64, 45, 8, 3);
      faceG.drawDisc(lx - 5, ey + 10, 1); faceG.drawDisc(rx + 5, ey + 10, 1);
      break;
    case FACE_GRIN:
      drawCurve(lx, ey + 2, 7, 4, true); drawCurve(rx, ey + 2, 7, 4, true);
      mouthOpen(64, 41, 13, 10, 1);
      break;
    case FACE_BEAM:
      drawCurve(lx, ey + 1, 8, 5, true); drawCurve(rx, ey + 1, 8, 5, true);
      mouthOpen(64, 38, 17, 13, 1);
      faceG.setDrawColor(0); faceG.drawHLine(66 - 11, 43, 22); faceG.setDrawColor(1);
      break;
    case FACE_SUSPICIOUS:
      if (blink) { eyeLine(lx, ey, 7); eyeLine(rx, ey, 7); }
      else { eyeOpen(lx, ey, 6, 7, 2, false); fillEllipse(rx, ey + 1, 7, 3); faceG.setDrawColor(0); fillEllipse(rx + 1, ey + 1, 3, 1); faceG.setDrawColor(1); }
      browLine(lx - 8, 16, lx + 7, 15); browLine(rx + 8, 15, rx - 3, 10);
      faceG.drawLine(54, 46, 73, 44);
      break;
    case FACE_CRAZY: {
      int wob = (int)(sinf((float)now / 90.0f) * 1.5f);
      eyeOpen(lx + wob, ey, 9, 10, (int)(look * 2), true);
      eyeOpen(rx - wob, ey, 5, 6, -look, false);
      mouthWave(64, 45, 14, 3);
      fillEllipse(64, 49, 4, 3);
    } break;
    case FACE_PAIN:
      faceG.drawLine(lx - 7, ey - 6, lx + 5, ey); faceG.drawLine(lx - 7, ey + 6, lx + 5, ey);
      faceG.drawLine(rx + 7, ey - 6, rx - 5, ey); faceG.drawLine(rx + 7, ey + 6, rx - 5, ey);
      mouthWave(64, 46, 12, 3);
      break;
    case FACE_ANNOYED:
      browLine(lx - 8, 14, lx + 6, 19); browLine(rx + 8, 14, rx - 6, 19);
      eyeOpen(lx, ey, 6, 3, look, false); eyeOpen(rx, ey, 6, 3, look, false);
      faceG.drawRFrame(64 - 11, 43, 22, 7, 2);
      for (int i = -4; i <= 4; i += 4) faceG.drawVLine(64 + i, 44, 5);
      break;
    case FACE_SAD:
      browLine(lx - 8, 18, lx + 5, 13); browLine(rx + 8, 18, rx - 5, 13);
      eyeOpen(lx, ey, 6, 7, 0, false); eyeOpen(rx, ey, 6, 7, 0, false);
      mouthFrown(64, 47, 11, 5);
      break;
    case FACE_CRY: {
      drawCurve(lx, ey - 1, 7, 4, false); drawCurve(rx, ey - 1, 7, 4, false);
      browLine(lx - 8, 17, lx + 5, 12); browLine(rx + 8, 17, rx - 5, 12);
      int ty = 30 + (int)((now / 45UL) % 14UL);
      tearDrop(lx - 3, ty, 2); tearDrop(rx + 3, ty + 5, 2);
      mouthOpen(64, 43, 10, 10, 1);
    } break;
    case FACE_ANGRY: {
      browLine(lx - 8, 12, lx + 7, 19); browLine(rx + 8, 12, rx - 7, 19);
      eyeOpen(lx, ey, 6, 3, look, false); eyeOpen(rx, ey, 6, 3, look, false);
      mouthFrown(64, 46, 11, 4);
      int sy = 34 + (int)(sinf((float)now / 220.0f) * 2.0f);
      faceG.drawCircle(14, sy, 3); faceG.drawCircle(113, sy + 3, 3);
    } break;
    case FACE_TEAR: {
      browLine(lx - 8, 18, lx + 5, 13); browLine(rx + 8, 18, rx - 5, 13);
      eyeOpen(lx, ey, 7, 8, 0, true); eyeOpen(rx, ey, 7, 8, 0, true);
      int ty2 = 32 + (int)((now / 55UL) % 13UL);
      tearDrop(rx - 2, ty2, 2);
      mouthFrown(64, 47, 10, 4);
    } break;
    case FACE_PLEAD:
      eyeOpen(lx, ey, 8, 10, look / 2, true); eyeOpen(rx, ey, 8, 10, look / 2, true);
      browLine(lx - 8, 17, lx + 5, 11); browLine(rx + 8, 17, rx - 5, 11);
      drawCurve(64, 47, 5, 3, true);
      break;
    case FACE_VICTORY:
      drawCurve(30, 26, 7, 4, true); drawCurve(70, 26, 7, 4, true);
      mouthSmile(50, 44, 10, 4);
      iconPeace(108, 44);
      break;
    case FACE_THUMB:
      eyeOpen(30, ey, 7, 8, look, false); eyeOpen(70, ey, 7, 8, look, false);
      mouthOpen(50, 41, 10, 8, 1);
      iconThumb(108, 43);
      break;
    case FACE_LOVE:
      eyeOpen(30, ey, 7, 8, look, true); drawCurve(70, 26, 7, 4, true);
      mouthSmile(50, 44, 10, 4);
      iconLove(106, 45);
      break;
    case FACE_WATCH: {
      int wlook = (int)(sinf((float)now / 220.0f) * 3.8f);
      bool wblink = ((now + 500UL) % 1900UL) < 230UL;
      if (wblink) { eyeLine(lx, ey, 8); eyeLine(rx, ey, 8); }
      else { eyeOpen(lx, ey, 8, 9, wlook, true); eyeOpen(rx, ey, 8, 9, wlook, true); }
      mouthSmile(64, 44, 10, 4);
    } break;
    case FACE_SICK: {
      browLine(lx - 8, 17, lx + 5, 12); browLine(rx + 8, 17, rx - 5, 12);
      eyeLine(lx, ey + 1, 6); eyeLine(rx, ey + 1, 6);
      mouthWave(64, 46, 10, 2);
      faceG.drawLine(70, 45, 94, 38); fillEllipse(97, 37, 3, 3);
      faceG.setDrawColor(0); fillEllipse(97, 37, 1, 1); faceG.setDrawColor(1);
      tearDrop(18, 14 + (int)((now / 80UL) % 6UL), 2);
    } break;
    case FACE_SMILE:
    default:
      if (blink) { eyeLine(lx, ey, 7); eyeLine(rx, ey, 7); }
      else { eyeOpen(lx, ey, 7, 8, look, false); eyeOpen(rx, ey, 7, 8, look, false); }
      mouthSmile(64, 44, 12, 5);
      break;
  }
}
int faceFromName(const String& n) {
  if (n == "smile") return FACE_SMILE;
  if (n == "calm") return FACE_CALM;
  if (n == "wink") return FACE_WINK;
  if (n == "touched") return FACE_TOUCHED;
  if (n == "grin") return FACE_GRIN;
  if (n == "beam") return FACE_BEAM;
  if (n == "suspicious") return FACE_SUSPICIOUS;
  if (n == "crazy") return FACE_CRAZY;
  if (n == "pain") return FACE_PAIN;
  if (n == "annoyed") return FACE_ANNOYED;
  if (n == "sad") return FACE_SAD;
  if (n == "cry") return FACE_CRY;
  if (n == "angry") return FACE_ANGRY;
  if (n == "tear") return FACE_TEAR;
  if (n == "plead") return FACE_PLEAD;
  if (n == "victory") return FACE_VICTORY;
  if (n == "thumb") return FACE_THUMB;
  if (n == "love") return FACE_LOVE;
  if (n == "sick") return FACE_SICK;
  return -1;
}
void oledFace() {
  unsigned long now = millis();
  bool faceOnly = staMode && WiFi.status() == WL_CONNECTED && wifiUpSince > 0 && (now - wifiUpSince >= 60000UL);
  if (!faceOnly && now < 10000) {
    u8g2.clearBuffer();
    u8g2.setFont(u8g2_font_helvB14_tf); u8g2.drawStr(0, 15, "ROBOT S3");
    u8g2.setFont(u8g2_font_6x10_tf);
    u8g2.drawStr(0, 34, myIp.c_str());
    u8g2.drawStr(0, 47, staMode ? "robot-s3.local" : "Setup: RobotS3-Setup");
    u8g2.drawStr(0, 60, "Remote: /remote");
    u8g2.sendBuffer(); return;
  }
  if (otaBusy) {
    u8g2.clearBuffer();
    u8g2.setFont(u8g2_font_6x10_tf);
    u8g2.drawStr(28, 14, "OTA UPDATE");
    char ob[36]; snprintf(ob, sizeof(ob), "%d%% %s", otaPct, otaMsg.c_str());
    u8g2.drawStr(0, 30, ob);
    u8g2.drawFrame(6, 40, 116, 12);
    int ow = (int)(112L * otaPct / 100);
    if (ow > 0) u8g2.drawBox(8, 42, ow, 8);
    u8g2.drawStr(0, 62, FW_VERSION);
    u8g2.sendBuffer(); return;
  }
  FaceId fid = FACE_SMILE;
  if (manualFace >= 0 && now < manualFaceUntil) fid = (FaceId)manualFace;
  else {
    if (manualFace >= 0) manualFace = -1;
    bool robotBusy = gait.active || motion.active || seqActive || poseAnim.active || partyActive || nb.active || otaBusy || otaPending || (demoMode && !relaxed);
    bool csiWatch = csiSenseEnabled() && !robotBusy && (csiSensePresent() || csiSenseMotion() || csiSenseGlance());
    if (csiWatch) fid = FACE_WATCH;
    else if (relaxed) fid = FACE_CALM;
    else if (partyActive) fid = FACE_CRAZY;
    else if (now < exprFlashUntil) fid = (exprFlash == 1) ? FACE_WINK : FACE_VICTORY;
    else if (gait.active || motion.active || poseAnim.active || nb.active) fid = FACE_GRIN;
    else fid = FACE_SMILE;
  }
  u8g2.clearBuffer();
  drawFace(fid, now);
  if (!faceOnly) {
    float v = readBatteryV();
    char buf[40];
    snprintf(buf, sizeof(buf), "%s %.1fV %d%%", myIp.c_str(), v, batteryPct(v));
    u8g2.setFont(u8g2_font_6x10_tf); u8g2.drawStr(0, 62, buf);
  }
  u8g2.sendBuffer();
}
// ---- OTA auto qua GitHub Pages: doc manifest.json (version), tai fw/firmware.bin qua HTTPS ----
bool parseVer(const String& s, int v[3]) {
  int a=0,b=0,c=0;
  int n = sscanf(s.c_str(), "%d.%d.%d", &a, &b, &c);
  if (n == 3) { v[0]=a; v[1]=b; v[2]=c; return true; }
  if (n == 2) { v[0]=a; v[1]=b; v[2]=0; return true; }
  if (n == 1) { v[0]=a; v[1]=0; v[2]=0; return true; }
  return false;
}
bool isNewerVersion(const String& remote, const String& cur) {
  int r[3], c[3];
  if (!parseVer(remote, r) || !parseVer(cur, c)) return false;
  for (int i = 0; i < 3; i++) { if (r[i] != c[i]) return r[i] > c[i]; }
  return false;
}
bool fetchRemoteVersion(String& out) {
  if (WiFi.status() != WL_CONNECTED) return false;
  WiFiClientSecure client; client.setInsecure(); client.setTimeout(10);
  HTTPClient http; http.setTimeout(10000); http.setFollowRedirects(HTTPC_STRICT_FOLLOW_REDIRECTS);
  if (!http.begin(client, OTA_MANIFEST_URL)) return false;
  int code = http.GET();
  bool ok = false;
  if (code == HTTP_CODE_OK) {
    JsonDocument doc;
    if (!deserializeJson(doc, http.getString())) {
      out = doc["version"] | "";
      ok = out.length() > 0;
    }
  }
  http.end(); client.stop();
  return ok;
}
bool doOtaDownload(const String& remoteVer) {
  WiFiClientSecure client; client.setInsecure(); client.setTimeout(15);
  HTTPClient http; http.setTimeout(20000); http.setFollowRedirects(HTTPC_STRICT_FOLLOW_REDIRECTS);
  if (!http.begin(client, OTA_FIRMWARE_URL)) { otaMsg = "http_begin"; return false; }
  int code = http.GET();
  if (code != HTTP_CODE_OK) { otaMsg = String("http_") + code; http.end(); return false; }
  int len = http.getSize();
  if (len <= 0 || len > 3600000) { otaMsg = "bad_size"; http.end(); return false; }
  if (!Update.begin((size_t)len)) { otaMsg = "update_begin"; http.end(); return false; }
  WiFiClient* stream = http.getStreamPtr();
  uint8_t buf[2048];
  int written = 0; unsigned long lastMs = millis();
  while (written < len) {
    size_t avail = stream->available();
    if (avail > 0) {
      size_t want = avail < sizeof(buf) ? avail : sizeof(buf);
      int r = stream->readBytes(buf, want);
      if (r > 0) {
        if (Update.write(buf, r) != (size_t)r) { otaMsg = "flash_write"; Update.abort(); http.end(); return false; }
        written += r; otaPct = (int)(100L * written / len); lastMs = millis();
        if ((written & 0x7FFF) < 2048) oledFace();
      }
    } else if (millis() - lastMs > 15000) {
      otaMsg = "timeout"; Update.abort(); http.end(); return false;
    } else delay(1);
  }
  http.end();
  if (written != len) { otaMsg = "short_read"; Update.abort(); return false; }
  if (!Update.end(true)) { otaMsg = "update_end"; Update.abort(); return false; }
  otaMsg = "reboot"; otaPct = 100;
  Serial.printf("[ota] updated to %s OK, rebooting\n", remoteVer.c_str());
  oledFace(); delay(600); ESP.restart();
  return true;
}
void runOtaCheckAndUpdate(bool force) {
  otaBusy = true; otaPct = 0; otaMsg = "check";
  delay(50); oledFace();
  String rv; bool ok = false;
  if (!fetchRemoteVersion(rv)) otaMsg = "manifest_err";
  else if (!force && !isNewerVersion(rv, FW_VERSION)) otaMsg = "up_to_date";
  else { otaMsg = "download"; oledFace(); ok = doOtaDownload(rv); }
  if (!ok) {
    Serial.printf("[ota] fail: %s (remote=%s, cur=%s)\n", otaMsg.c_str(), rv.c_str(), FW_VERSION);
    otaBusy = false; otaPct = 0; modeStr = "idle";
    delay(1200); oledFace();
  }
}
// ---- Action scheduler: moi action di ve 1500,1500,1500,1500 truoc khi bat dau ----
void dispatchNeutral() {
  ActionKind k = nb.next; nb.next = ACT_NONE;
  if (k == ACT_GAIT) {
    activateGaitNow(nb.pDir, nb.pTurn, nb.pSteps, nb.pStream, nb.pStepDur,
                    nb.pStream ? nb.pAmp : AMP_US, nb.pTurnMix);
    modeStr = "idle";
  } else if (k == ACT_POSE) {
    for (int i = 0; i < 4; i++) { poseAnim.from[i] = 1500; poseAnim.to[i] = nb.pPose[i]; }
    poseAnim.t = 0; poseAnim.active = true; demoMode = false; modeStr = "idle";
  } else if (k == ACT_MOTION) {
    if (motion.fr.size() >= 2) { motion.t = 0; motion.loopsDone = 0; motion.active = true; demoMode = false; }
    modeStr = "idle";
  } else if (k == ACT_PARTY) {
    partyActive = true; partyT = 0.0f; demoMode = false; relaxed = false; modeStr = "party";
  } else if (k == ACT_RELAX) {
    relaxServos(); demoMode = false; modeStr = "relax";
  } else if (k == ACT_OTA) {
    relaxServos(); demoMode = false; otaForceReq = nb.otaForce; otaPending = true; modeStr = "ota";
  }
}
void neutralUpdate(float dt) {
  if (!nb.active) return;
  nb.t += dt / nb.dur;
  float t = min(1.0f, nb.t);
  float e = t * t * (3.0f - 2.0f * t);
  for (int i = 0; i < 4; i++) applyUs(i, nb.from[i] + (int)((1500 - nb.from[i]) * e));
  if (t >= 1.0f) {
    nb.active = false;
    for (int i = 0; i < 4; i++) applyUs(i, 1500);
    dispatchNeutral();
  }
}
void requestNeutral(ActionKind k, bool otaForce=false) {
  gait.active = false; gait.stopping = false; gait.stream = false;
  poseAnim.active = false; motion.active = false; partyActive = false;
  if (relaxed) wakeFromRelax();
  for (int i = 0; i < 4; i++) nb.from[i] = servoUs[i];
  nb.t = 0.0f; nb.dur = 0.35f; nb.next = k; nb.otaForce = otaForce; nb.active = true;
  demoMode = false; touchCmd();
}
void scheduleGait(int dir, int turn, int steps) {
  requestNeutral(ACT_GAIT);
  nb.pDir = dir; nb.pTurn = turn; nb.pSteps = steps; nb.pStream = false;
  nb.pStepDur = STEP_DUR; nb.pAmp = AMP_US; nb.pTurnMix = 1.0f;
  modeStr = "idle";
}
void schedulePose(const int tg[4]) {
  requestNeutral(ACT_POSE);
  for (int i = 0; i < 4; i++) nb.pPose[i] = tg[i];
  modeStr = "idle";
}
void partyUpdate(float dt) {
  partyT += dt;
  float s = 0.5f - 0.5f * cosf(2.0f * PI * partyT / 0.5f);
  applyUs(0, 1500); applyUs(1, 1500);
  applyUs(2, 1500 + (int)(500.0f * s));
  applyUs(3, 1500 - (int)(500.0f * s));
}
// Smooth motion engine fw1.0.4: constant-speed waypoint traversal, ignores frame timestamps,
// no neutral reset between motions, auto asym baked per motion, skips zero-distance frames.
void startMotionNow() {
  gait.active = false; gait.stopping = false; gait.stream = false;
  poseAnim.active = false; partyActive = false; nb.active = false; nb.next = ACT_NONE;
  if (relaxed) wakeFromRelax();
  for (int i = 0; i < 4; i++) motion.prevUs[i] = servoUs[i];
  motion.seg = 0; motion.segPos = 0.0f; motion.loopsDone = 0; motion.t = 0;
  motion.active = true; demoMode = false; modeStr = "idle";
  lastCmdMs = millis();
}
void motionUpdate(float dt) {
  if (!motion.active || motion.fr.empty()) return;
  if (dt > 0.05f) dt = 0.05f;
  lastCmdMs = millis();
  float remain = motion.speed * dt;
  int n = motion.fr.size();
  int guard = 0;
  while (motion.active && guard++ < n + 4) {
    if (motion.seg >= n) { motion.active = false; break; }
    int tgt[4];
    for (int i = 0; i < 4; i++) tgt[i] = motion.fr[motion.seg].us[i];
    float maxd = 0.0f;
    for (int i = 0; i < 4; i++) {
      float d = fabsf((float)tgt[i] - (float)motion.prevUs[i]);
      if (d > maxd) maxd = d;
    }
    if (maxd < 0.5f) {
      for (int i = 0; i < 4; i++) motion.prevUs[i] = tgt[i];
      motion.seg++;
      if (motion.seg >= n) {
        if (motion.loops == 0 || motion.loopsDone >= motion.loops) {
          motion.active = false;
          for (int i = 0; i < 4; i++) applyUs(i, tgt[i]);
          break;
        }
        motion.loopsDone++; motion.seg = 0;
      }
      continue;
    }
    if (motion.segPos + remain >= maxd) {
      float used = maxd - motion.segPos;
      for (int i = 0; i < 4; i++) { applyUs(i, tgt[i]); motion.prevUs[i] = tgt[i]; }
      remain -= used; motion.segPos = 0.0f; motion.seg++;
      if (motion.seg >= n) {
        if (motion.loops == 0 || motion.loopsDone >= motion.loops) { motion.active = false; break; }
        motion.loopsDone++; motion.seg = 0;
      }
      if (remain <= 0.0f) break;
    } else {
      motion.segPos += remain;
      float f = motion.segPos / maxd;
      for (int i = 0; i < 4; i++) {
        int u = (int)(motion.prevUs[i] + (tgt[i] - motion.prevUs[i]) * f + (tgt[i] >= motion.prevUs[i] ? 0.5f : -0.5f));
        applyUs(i, u);
      }
      break;
    }
  }
}
const BuiltinMotion* findBuiltin(const String& key) {
  for (int i = 0; i < MOTION_LIB_COUNT; i++) {
    if (key.equalsIgnoreCase(String(MOTION_LIB[i].id)) || key.equalsIgnoreCase(String(MOTION_LIB[i].name))) return &MOTION_LIB[i];
  }
  return nullptr;
}
void bakeMotionAsym() {
  for (auto &mf : motion.fr) {
    for (int j = 0; j < 2; j++) {
      float u = (float)mf.us[j];
      u = 1500.0f + (u - 1500.0f) * (j == 0 ? (1.0f + motion.asym) : (1.0f - motion.asym));
      mf.us[j] = constrain((int)(u + (u >= 0 ? 0.5f : -0.5f)), MIN_US, MAX_US);
    }
    mf.us[2] = constrain(mf.us[2], MIN_US, MAX_US);
    mf.us[3] = constrain(mf.us[3], MIN_US, MAX_US);
  }
}
void loadBuiltinIntoMotion(const BuiltinMotion* bm, int loops, float speed, float asym) {
  motion.fr.clear();
  motion.fr.reserve(bm->frameCount);
  for (int i = 0; i < bm->frameCount; i++) {
    MFrame mf; mf.t = i * 0.02f;
    for (int j = 0; j < 4; j++) mf.us[j] = (int)pgm_read_word(&bm->frames[i * 4 + j]);
    motion.fr.push_back(mf);
  }
  motion.name = String(bm->id);
  motion.loops = loops;
  motion.asym = asym;
  if (motion.asym > 0.4f) motion.asym = 0.4f; if (motion.asym < -0.4f) motion.asym = -0.4f;
  motion.speed = speed;
  if (motion.speed < 100.0f) motion.speed = 100.0f; if (motion.speed > 3000.0f) motion.speed = 3000.0f;
  bakeMotionAsym();
  motion.dur = (bm->frameCount - 1) * 0.02f;
}
void startSeqSegment() {
  if (!seqActive || seqIdx < 0 || seqIdx >= seqLen) { seqActive = false; return; }
  SeqSeg &s = seqSegs[seqIdx];
  loadBuiltinIntoMotion(s.bm, s.loops, s.speed, s.asym);
  startMotionNow();
}
void handleLibrary() {
  String out = "{\"motions\":[";
  for (int i = 0; i < MOTION_LIB_COUNT; i++) {
    if (i) out += ",";
    String ent = "{\"id\":\""; ent += MOTION_LIB[i].id;
    ent += "\",\"name\":\""; ent += MOTION_LIB[i].name;
    ent += "\",\"frames\":"; ent += String((unsigned int)MOTION_LIB[i].frameCount);
    ent += ",\"speed\":"; ent += String(MOTION_LIB[i].speed, 1);
    ent += ",\"asym\":"; ent += String(MOTION_LIB[i].asym, 3);
    ent += "}";
    out += ent;
  }
  out += "]}";
  server.send(200, "application/json", out);
}
bool startSequence(const String& seq, int& segments, String& first, String& err) {
  if (seq.length() == 0) { err = "no seq"; return false; }
  SeqSeg parsed[SEQ_MAX];
  int count = 0, pos = 0, len = seq.length();
  while (pos < len && count < SEQ_MAX) {
    while (pos < len && (seq.charAt(pos) == ',' || seq.charAt(pos) == ';' || seq.charAt(pos) == ' ' || seq.charAt(pos) == '\t' || seq.charAt(pos) == '\r' || seq.charAt(pos) == '\n')) pos++;
    if (pos >= len) break;
    int st = pos;
    while (pos < len && seq.charAt(pos) != ',' && seq.charAt(pos) != ';') pos++;
    String tok = seq.substring(st, pos); tok.trim();
    if (tok.length() == 0) continue;
    int star = tok.indexOf('*'); int at = tok.indexOf('@');
    int nameEnd = tok.length();
    if (star >= 0 && star < nameEnd) nameEnd = star;
    if (at >= 0 && at < nameEnd) nameEnd = at;
    String name = tok.substring(0, nameEnd); name.trim();
    const BuiltinMotion* bm = findBuiltin(name);
    if (!bm) { err = "unknown lib"; return false; }
    int loops = 0;
    if (star >= 0) { int e = (at >= 0 && at > star) ? at : tok.length(); String ss = tok.substring(star + 1, e); ss.trim(); loops = ss.toInt(); }
    if (loops < 0) loops = 0; if (loops > 100000) loops = 100000;
    float speed = bm->speed;
    if (at >= 0) { String ss = tok.substring(at + 1); ss.trim(); float sp = ss.toFloat(); if (sp > 0.0f) speed = sp; }
    if (speed < 100.0f) speed = 100.0f; if (speed > 3000.0f) speed = 3000.0f;
    parsed[count].bm = bm; parsed[count].loops = loops; parsed[count].speed = speed; parsed[count].asym = bm->asym; count++;
  }
  if (count == 0) { err = "empty seq"; return false; }
  for (int i = 0; i < count; i++) seqSegs[i] = parsed[i];
  seqLen = count; seqIdx = 0; seqActive = true;
  startSeqSegment();
  segments = seqLen; first = String(seqSegs[0].bm->id);
  return true;
}
void handlePlay() {
  if (needAuth()) return;
  String body = server.arg("plain");
  JsonDocument doc;
  if (deserializeJson(doc, body)) { server.send(400, "application/json", "{\"ok\":false,\"err\":\"json\"}"); return; }
  String seq = doc["seq"] | "";
  int segs = 0; String first, err;
  if (!startSequence(seq, segs, first, err)) { String ej = "{\"ok\":false,\"err\":\""; ej += err; ej += "\"}"; server.send(400, "application/json", ej); return; }
  char buf[96];
  snprintf(buf, sizeof(buf), "{\"ok\":true,\"segments\":%d,\"first\":\"%s\"}", segs, first.c_str());
  server.send(200, "application/json", buf);
}
void handleMotion() {
  if (needAuth()) return;
  seqActive = false;
  String body = server.arg("plain");
  JsonDocument doc;
  if (deserializeJson(doc, body)) { server.send(400, "application/json", "{\"ok\":false,\"err\":\"json\"}"); return; }
  String lib = doc["lib"] | "";
  if (lib.length() > 0) {
    const BuiltinMotion* bm = findBuiltin(lib);
    if (!bm) { server.send(404, "application/json", "{\"ok\":false,\"err\":\"unknown lib\"}"); return; }
    int loops = doc["loop"] | 0;
    if (loops < 0) loops = 0; if (loops > 100000) loops = 100000;
    float speed = doc["speed"] | bm->speed;
    float asym = doc["asym"] | bm->asym;
    loadBuiltinIntoMotion(bm, loops, speed, asym);
    if (motion.fr.size() < 2) { server.send(400, "application/json", "{\"ok\":false,\"err\":\"too few frames\"}"); return; }
    startMotionNow();
    char buf[160];
    snprintf(buf, sizeof(buf), "{\"ok\":true,\"lib\":\"%s\",\"frames\":%d,\"dur\":%.2f}", bm->id, (int)motion.fr.size(), motion.dur);
    server.send(200, "application/json", buf);
    return;
  }
  motion.fr.clear();
  JsonArray arr = doc["frames"];
  if (arr.isNull()) { server.send(400, "application/json", "{\"ok\":false,\"err\":\"no frames\"}"); return; }
  for (JsonObject fo : arr) {
    MFrame mf; mf.t = fo["t"] | 0.0f;
    JsonArray u = fo["us"];
    for (int i = 0; i < 4; i++) mf.us[i] = u[i] | 1500;
    motion.fr.push_back(mf);
  }
  if (motion.fr.size() < 2) { server.send(400, "application/json", "{\"ok\":false,\"err\":\"too few frames\"}"); return; }
  motion.name = doc["name"] | String("motion");
  motion.loops = doc["loop"] | 0;
  motion.asym = doc["asym"] | ASYM_FWD;
  if (motion.asym > 0.4f) motion.asym = 0.4f; if (motion.asym < -0.4f) motion.asym = -0.4f;
  motion.speed = doc["speed"] | MOTION_SPEED_US;
  if (motion.speed < 100.0f) motion.speed = 100.0f; if (motion.speed > 3000.0f) motion.speed = 3000.0f;
  bakeMotionAsym();
  motion.dur = motion.fr.back().t;
  startMotionNow();
  char buf[120];
  snprintf(buf, sizeof(buf), "{\"ok\":true,\"frames\":%d,\"dur\":%.2f}", (int)motion.fr.size(), motion.dur);
  server.send(200, "application/json", buf);
}
const char REMOTE_HTML[] = R"HTML(<!DOCTYPE html><html lang="vi"><head><meta charset="utf-8"><meta name="viewport" content="width=device-width,initial-scale=1,maximum-scale=1,user-scalable=no"><title>RobotS3 Remote</title><style>body{font-family:system-ui,sans-serif;background:#14161c;color:#eee;text-align:center;margin:0;padding:14px}h1{font-size:19px;margin:6px 0}#pad{width:210px;height:210px;margin:14px auto;border:3px solid #3a4152;border-radius:50%;position:relative;touch-action:none;background:#1b1f29}#knob{width:66px;height:66px;border-radius:50%;background:#ffb703;position:absolute;left:72px;top:72px;box-shadow:0 3px 8px rgba(0,0,0,.5)}.row button{background:#2a3040;color:#eee;border:1px solid #4a5468;border-radius:10px;padding:11px 13px;margin:4px;font-size:15px}.row button:active{background:#3d4a66}#st{color:#9fb4d8;font-size:13px;margin-top:8px;min-height:18px}</style></head><body><h1>RobotS3 — Điều khiển</h1><div>Kéo núm tròn: lên = tiến, xuống = lùi, trái/phải = xoay</div><div id="pad"><div id="knob"></div></div><div class="row"><button id="bWalk">Đi tới 4 bước</button><button id="bTip">Nhón chân</button><button id="bNeu">Đứng thẳng</button><button id="bStop">DỪNG</button></div><div class="row"><button id="bParty">Party</button><button id="bRelax">Relax</button><button id="bOta">OTA</button></div><div id="st">Sẵn sàng</div><script>const pad=document.getElementById('pad'),knob=document.getElementById('knob'),st=document.getElementById('st');let vx=0,wz=0,drag=false,last=0;function show(t){st.textContent=t}function send(vx,wz){fetch('/api/stream',{method:'POST',headers:{'Content-Type':'application/json'},body:JSON.stringify({vx:vx,wz:wz})}).then(r=>r.text()).then(()=>show('vx='+vx.toFixed(2)+' wz='+wz.toFixed(2))).catch(()=>show('Mất kết nối robot'))}function setKnob(dx,dy){knob.style.left=(72+dx)+'px';knob.style.top=(72+dy)+'px'}function upd(e){const r=pad.getBoundingClientRect(),cx=r.left+r.width/2,cy=r.top+r.height/2;let dx=e.clientX-cx,dy=e.clientY-cy;const m=Math.max(Math.abs(dx),Math.abs(dy)),lim=72;if(m>lim){dx*=lim/m;dy*=lim/m}vx=-dy/lim;wz=dx/lim;setKnob(dx,dy);const n=Date.now();if(n-last>90){last=n;send(vx,wz)}}pad.addEventListener('pointerdown',e=>{drag=true;pad.setPointerCapture(e.pointerId);upd(e)});pad.addEventListener('pointermove',e=>{if(drag)upd(e)});function end(){if(!drag)return;drag=false;setKnob(0,0);send(0,0)}pad.addEventListener('pointerup',end);pad.addEventListener('pointercancel',end);function post(u,b){fetch(u,{method:'POST',headers:{'Content-Type':'application/json'},body:b||'{}'}).then(()=>show('OK '+u)).catch(()=>show('Lỗi'))}document.getElementById('bStop').onclick=()=>post('/api/stop');document.getElementById('bTip').onclick=()=>post('/api/pose',JSON.stringify({name:'tiptoe'}));document.getElementById('bNeu').onclick=()=>post('/api/pose',JSON.stringify({name:'neutral'}));document.getElementById('bWalk').onclick=()=>post('/api/walk',JSON.stringify({dir:'fwd',steps:4}));document.getElementById('bParty').onclick=()=>post('/api/mode',JSON.stringify({mode:'party'}));document.getElementById('bRelax').onclick=()=>post('/api/mode',JSON.stringify({mode:'relax'}));document.getElementById('bOta').onclick=()=>post('/api/ota',JSON.stringify({force:true}));</script></body></html>)HTML";
void handleRemote() {
  if (needAuth()) return; server.send(200, "text/html", REMOTE_HTML); }
String setupFormHtml() {
  return "<html><body><h2>RobotS3 cau hinh</h2><form method=POST action=/save>SSID WiFi: <input name=ssid><br>Pass WiFi: <input name=pass type=password><br>Mat khau robot (mo /remote): <input name=rpass type=password><br><i>De trong muc nao thi giu nguyen muc do</i><br><button>Luu va khoi dong lai</button></form></body></html>";
}
void handleCfg() { if (needAuth()) return; server.send(200, "text/html", setupFormHtml()); }
void handleRoot() {
  if (staMode) { server.sendHeader("Location", "/remote"); server.send(303); return; }
  server.send(200, "text/html", setupFormHtml());
}
void handleSave() {
  prefs.putString("ssid", server.arg("ssid"));
  prefs.putString("pass", server.arg("pass"));
  String rp = server.arg("rpass"); if (rp.length() > 0) prefs.putString("rpass", rp);
  server.send(200, "text/plain", "Da luu. Khoi dong lai...");
  delay(800); ESP.restart();
}
String statusJson() {
  float v = readBatteryV();
  char buf[720];
  snprintf(buf, sizeof(buf), "{\"ip\":\"%s\",\"sta\":%s,\"demo\":%s,\"mode\":\"%s\",\"gait\":\"%s\",\"motion\":\"%s\",\"servo\":[%d,%d,%d,%d],\"batV\":%.2f,\"batPct\":%d,\"relaxed\":%s,\"otaBusy\":%s,\"fw\":\"%s\",\"present\":%s,\"sensing_motion\":%s}",
           myIp.c_str(), staMode ? "true" : "false", demoMode ? "true" : "false", modeStr.c_str(), gaitStateStr().c_str(), motion.active ? motion.name.c_str() : "-",
           servoUs[0], servoUs[1], servoUs[2], servoUs[3], v, batteryPct(v), relaxed ? "true" : "false", otaBusy ? "true" : "false", FW_VERSION,
           csiSensePresent() ? "true" : "false", csiSenseMotion() ? "true" : "false");
  return String(buf);
}
void handleSensing() {
  if (needAuth()) return;
  server.send(200, "application/json", csiSenseJson());
}
void handleRadarPage() {
  if (needAuth()) return;
  server.send(200, "text/html; charset=utf-8", RADAR_HTML);
}
void handleRadar() {
  if (needAuth()) return;
  server.send(200, "application/json", csiRadarJson());
}
void handleSense() {
  if (needAuth()) return;
  String body = server.arg("plain");
  JsonDocument doc;
  if (body.length() > 0 && deserializeJson(doc, body)) {
    server.send(400, "application/json", "{\"ok\":false,\"err\":\"json\"}");
    return;
  }
  bool hasEnabled = doc["enabled"].is<bool>();
  bool enVal = doc["enabled"].as<bool>();
  bool hasHold = !doc["hold_ms"].isNull();
  long holdVal = doc["hold_ms"].as<long>();
  if (hasHold && (!doc["hold_ms"].is<long>() || holdVal < 1000 || holdVal > 120000)) {
    server.send(400, "application/json", "{\"ok\":false,\"err\":\"hold_ms\"}");
    return;
  }
  bool hasThr = !doc["thr"].isNull();
  float thrVal = doc["thr"].as<float>();
  if (hasThr && (!doc["thr"].is<float>() || !(thrVal >= 0.001f && thrVal <= 5.0f))) {
    server.send(400, "application/json", "{\"ok\":false,\"err\":\"thr\"}");
    return;
  }
  bool calib = doc["calibrate"].is<bool>() && doc["calibrate"].as<bool>();
  if (hasEnabled) csiSenseSetEnabled(enVal);
  if (hasHold) csiSenseSetHoldMs((uint32_t)holdVal);
  if (hasThr) csiSenseSetThr(thrVal);
  if (calib && !csiSenseStartCalib(10000)) {
    server.send(409, "application/json", "{\"ok\":false,\"err\":\"busy\"}");
    return;
  }
  server.send(200, "application/json", csiSenseJson());
}
void handleStatus() { server.send(200, "application/json", statusJson()); }
void handleToken() {
  if (needAuth()) return;
  String out = "{\"token\":\""; out += robotToken; out += "\"}";
  server.send(200, "application/json", out);
}
void wsErr(uint8_t num, int id, const char* err) {
  String out = "{\"ok\":false,\"id\":"; out += String(id); out += ",\"err\":\""; out += err; out += "\"}";
  webSocket.sendTXT(num, out);
}
void wsEvent(uint8_t num, WStype_t type, uint8_t * payload, size_t length) {
  if (num >= 8) { if (type == WStype_CONNECTED) webSocket.disconnect(num); return; }
  if (type == WStype_DISCONNECTED) { if (wsAuthed[num]) { wsAuthed[num] = false; if (wsAuthCount > 0) wsAuthCount--; } return; }
  if (type == WStype_CONNECTED) {
    String req; req.reserve(length);
    for (size_t i = 0; i < length; i++) req += (char)payload[i];
    int ti = req.indexOf("token="); String tok = "";
    if (ti >= 0) { int st = ti + 6; int en = req.indexOf('&', st); if (en < 0) en = req.length(); tok = req.substring(st, en); tok.trim(); }
    if (robotToken.length() == 0 || tok != robotToken) { String msg = "{\"ok\":false,\"err\":\"auth\"}"; webSocket.sendTXT(num, msg); webSocket.disconnect(num); return; }
    wsAuthed[num] = true; wsAuthCount++;
    String st = statusJson(); webSocket.sendTXT(num, st);
    return;
  }
  if (type != WStype_TEXT) return;
  if (!wsAuthed[num]) { wsErr(num, -1, "auth"); webSocket.disconnect(num); return; }
  JsonDocument doc;
  if (deserializeJson(doc, payload, length)) { wsErr(num, -1, "json"); return; }
  int id = doc["id"] | -1;
  String cmd = doc["cmd"] | "";
  if (cmd == "status") { String st = statusJson(); webSocket.sendTXT(num, st); return; }
  if (cmd == "play") {
    int segs = 0; String first, err;
    String seq = doc["seq"] | "";
    if (!startSequence(seq, segs, first, err)) { wsErr(num, id, err.c_str()); return; }
    String out = "{\"ok\":true,\"id\":"; out += String(id); out += ",\"segments\":"; out += String(segs); out += ",\"first\":\""; out += first; out += "\"}";
    webSocket.sendTXT(num, out); return;
  }
  if (cmd == "motion") {
    String key = doc["lib"] | "";
    const BuiltinMotion* bm = findBuiltin(key);
    if (!bm) { wsErr(num, id, "unknown lib"); return; }
    int loops = doc["loop"] | 0; if (loops < 0) loops = 0; if (loops > 100000) loops = 100000;
    float speed = doc["speed"] | bm->speed; float asym = doc["asym"] | bm->asym;
    seqActive = false; loadBuiltinIntoMotion(bm, loops, speed, asym); startMotionNow();
    String out = "{\"ok\":true,\"id\":"; out += String(id); out += ",\"lib\":\""; out += String(bm->id); out += "\",\"frames\":"; out += String((int)motion.fr.size()); out += ",\"dur\":"; out += String(motion.dur, 2); out += "}";
    webSocket.sendTXT(num, out); return;
  }
  if (cmd == "stop") {
    if (otaBusy) { wsErr(num, id, "ota_busy"); return; }
    seqActive = false; touchCmd(); exprFlash = 1; exprFlashUntil = millis() + 900;
    const int tg[4] = {1500, 1500, 1500, 1500}; schedulePose(tg);
    String out = "{\"ok\":true,\"id\":"; out += String(id); out += ",\"stop\":true}";
    webSocket.sendTXT(num, out); return;
  }
  wsErr(num, id, "unknown cmd");
}
void handleServo() {
  if (needAuth()) return;
  String body = server.arg("plain"); int i = 0, us = 1500;
  extractInt(body, "i", i);
  if (extractInt(body, "us", us)) { cancelGait(); demoMode = false; touchCmd(); if (i >= 0 && i < 4) applyUs(i, us); server.send(200, "application/json", "{\"ok\":true}"); }
  else server.send(400, "application/json", "{\"ok\":false}");
}
void handleServoAll() {
  if (needAuth()) return;
  String body = server.arg("plain"); int us = 1500;
  if (extractInt(body, "us", us)) { cancelGait(); demoMode = false; touchCmd(); for (int k = 0; k < 4; k++) applyUs(k, us); server.send(200, "application/json", "{\"ok\":true}"); }
  else server.send(400, "application/json", "{\"ok\":false}");
}
void handleWalk() {
  if (needAuth()) return;
  String body = server.arg("plain"); String dir = "fwd"; int steps = 4;
  extractStr(body, "dir", dir); extractInt(body, "steps", steps);
  scheduleGait(dir == "back" ? -1 : 1, 0, steps * 2);
  server.send(200, "application/json", "{\"ok\":true,\"gait\":\"walk\",\"neutral_first\":true}");
}
void handleTurn() {
  if (needAuth()) return;
  String body = server.arg("plain"); String t = "right"; int steps = 6;
  extractStr(body, "turn", t); extractInt(body, "steps", steps);
  scheduleGait(1, t == "left" ? -1 : 1, steps * 2);
  server.send(200, "application/json", "{\"ok\":true,\"gait\":\"turn\",\"neutral_first\":true}");
}
void handlePose() {
  if (needAuth()) return;
  String body = server.arg("plain"); String name = "neutral";
  extractStr(body, "name", name);
  if (name == "tiptoe") { const int tg[4] = {1500, 1500, 1850, 1150}; schedulePose(tg); }
  else { const int tg[4] = {1500, 1500, 1500, 1500}; schedulePose(tg); }
  server.send(200, "application/json", "{\"ok\":true,\"pose\":\"" + name + "\"}");
}
void handleStop() {
  if (needAuth()) return;
  if (otaBusy) { server.send(200, "application/json", "{\"ok\":true,\"stop\":false,\"ota\":true}"); return; }
  seqActive = false; touchCmd(); exprFlash = 1; exprFlashUntil = millis() + 900;
  const int tg[4] = {1500, 1500, 1500, 1500};
  schedulePose(tg);
  server.send(200, "application/json", "{\"ok\":true,\"stop\":true}");
}
void handleMode() {
  if (needAuth()) return;
  String body = server.arg("plain"); String m = "";
  extractStr(body, "mode", m);
  bool force = body.indexOf("\"force\":true") >= 0;
  if (otaBusy && m != "ota") { server.send(409, "application/json", "{\"ok\":false,\"err\":\"ota_busy\"}"); return; }
  if (m == "party") { requestNeutral(ACT_PARTY); modeStr = "party"; }
  else if (m == "relax") { requestNeutral(ACT_RELAX); modeStr = "relax"; }
  else if (m == "ota") { requestNeutral(ACT_OTA, force); modeStr = "ota"; }
  else if (m == "idle" || m == "stand") { const int tg[4] = {1500,1500,1500,1500}; schedulePose(tg); }
  else { server.send(400, "application/json", "{\"ok\":false,\"err\":\"mode\"}"); return; }
  server.send(200, "application/json", "{\"ok\":true,\"mode\":\"" + m + "\",\"neutral_first\":true}");
}
void handleOta() {
  if (needAuth()) return;
  if (otaBusy) { server.send(409, "application/json", "{\"ok\":false,\"err\":\"ota_busy\"}"); return; }
  String body = server.arg("plain");
  bool force = body.indexOf("\"force\":false") < 0;  // mac dinh force=true khi goi /api/ota
  requestNeutral(ACT_OTA, force); modeStr = "ota";
  server.send(200, "application/json", "{\"ok\":true,\"mode\":\"ota\",\"force\":" + String(force ? "true" : "false") + "}");
}
void handleStream() {
  if (needAuth()) return;
  String body = server.arg("plain");
  float vx = constrain(extractFloat(body, "vx", 0.0f), -1.0f, 1.0f);
  float wz = constrain(extractFloat(body, "wz", 0.0f), -1.0f, 1.0f);
  touchCmd(); lastStreamMs = millis();
  demoMode = false; poseAnim.active = false;
  float spd = max(fabsf(vx), fabsf(wz));
  int dir = (vx >= 0) ? 1 : -1;
  int turn = (wz > 0.08f) ? 1 : ((wz < -0.08f) ? -1 : 0);
  float tmix = fabsf(wz);
  float sdur = (spd > 0.05f) ? constrain(STEP_DUR / max(spd, 0.15f), 0.4f, 1.8f) : STEP_DUR;
  if (gait.active && gait.stream) {
    gait.dir = dir; gait.ampTarget = AMP_US * spd; gait.stepDur = sdur;
    gait.turn = turn; gait.turnMix = tmix; gait.totalSteps = 100000;
  } else {
    requestNeutral(ACT_GAIT);
    nb.pDir = dir; nb.pTurn = turn; nb.pTurnMix = tmix; nb.pSteps = 100000;
    nb.pStream = true; nb.pAmp = AMP_US * spd; nb.pStepDur = sdur;
    modeStr = "idle";
  }
  server.send(200, "application/json", "{\"ok\":true,\"stream\":true}");
}
// ================= Google Web Speech STT (robot -> Google truc tiep, khong qua dien thoai) =================
// Endpoint: POST http://www.google.com/speech-api/v2/recognize (giong Web Speech API cua Chromium)
// Body gui len: FLAC 16kHz mono (tu ma hoa o day bang verbatim subframes) hoac WAV/PCM16LE roi tu chuyen.
const char* GOOGLE_STT_KEY = "AIzaSyBOti4mM-6x9WDnZIjIeyEU21OpBXqWBgw";

static uint8_t gCrc8(const uint8_t* d, size_t n) {
  uint8_t c = 0;
  for (size_t i = 0; i < n; i++) {
    c ^= d[i];
    for (int k = 0; k < 8; k++) c = (c & 0x80) ? (uint8_t)((c << 1) ^ 0x07) : (uint8_t)(c << 1);
  }
  return c;
}
static uint16_t gCrc16(const uint8_t* d, size_t n) {
  uint16_t c = 0;
  for (size_t i = 0; i < n; i++) {
    c ^= ((uint16_t)d[i]) << 8;
    for (int k = 0; k < 8; k++) c = (c & 0x8000) ? (uint16_t)((c << 1) ^ 0x8005) : (uint16_t)(c << 1);
  }
  return c;
}
static size_t gUtf8Num(uint32_t n, uint8_t* o) {
  if (n < 0x80) { o[0] = (uint8_t)n; return 1; }
  if (n < 0x800) { o[0] = 0xC0 | (n >> 6); o[1] = 0x80 | (n & 0x3F); return 2; }
  if (n < 0x10000) { o[0] = 0xE0 | (n >> 12); o[1] = 0x80 | ((n >> 6) & 0x3F); o[2] = 0x80 | (n & 0x3F); return 3; }
  o[0] = 0xF0 | (n >> 18); o[1] = 0x80 | ((n >> 12) & 0x3F); o[2] = 0x80 | ((n >> 6) & 0x3F); o[3] = 0x80 | (n & 0x3F);
  return 4;
}

// Minimal FLAC encoder: verbatim subframes, 16-bit mono, fixed block 4096, sample rate in STREAMINFO.
// Nguon: s (int16) hoac le (PCM16LE bytes) neu s==nullptr. Tra ve so byte da ghi.
static size_t flacEncodeMono(const int16_t* s, const uint8_t* le, size_t n, int rate, uint8_t* out) {
  const int BLK = 4096;
  size_t pos = 0;
  out[pos++] = 'f'; out[pos++] = 'L'; out[pos++] = 'a'; out[pos++] = 'C';
  out[pos++] = 0x80; out[pos++] = 0; out[pos++] = 0; out[pos++] = 34;
  uint8_t* si = out + pos; memset(si, 0, 34); pos += 34;
  si[0] = (BLK >> 8) & 0xFF; si[1] = BLK & 0xFF;
  si[2] = (BLK >> 8) & 0xFF; si[3] = BLK & 0xFF;
  uint64_t v = ((uint64_t)rate << 44) | (15ULL << 36) | ((uint64_t)n & 0xFFFFFFFFFULL);
  for (int i = 0; i < 8; i++) si[10 + i] = (uint8_t)(v >> (56 - 8 * i));
  size_t nBlocks = (n + BLK - 1) / BLK;
  for (size_t bn = 0; bn < nBlocks; bn++) {
    size_t frameStart = pos;
    uint8_t hdr[16]; int hp = 0;
    hdr[hp++] = 0xFF; hdr[hp++] = 0xF8; hdr[hp++] = 0xC0; hdr[hp++] = 0x08;
    hp += gUtf8Num((uint32_t)bn, hdr + hp);
    hdr[hp] = gCrc8(hdr, hp); hp++;
    memcpy(out + pos, hdr, hp); pos += hp;
    out[pos++] = 0x02;  // VERBATIM subframe, no wasted bits
    size_t start = bn * BLK;
    for (int i = 0; i < BLK; i++) {
      size_t idx = start + i;
      int16_t v16 = 0;
      if (idx < n) {
        if (s) v16 = s[idx];
        else { uint16_t lo = le[idx * 2]; uint16_t hi = ((uint16_t)le[idx * 2 + 1]) << 8; v16 = (int16_t)(lo | hi); }
      }
      out[pos++] = (uint8_t)((v16 >> 8) & 0xFF);
      out[pos++] = (uint8_t)(v16 & 0xFF);
    }
    uint16_t crc = gCrc16(out + frameStart, pos - frameStart);
    out[pos++] = (crc >> 8) & 0xFF;
    out[pos++] = crc & 0xFF;
  }
  return pos;
}

struct AudioPcm { const uint8_t* data; size_t len; int rate; int ch; };

static bool parseAudioBody(const uint8_t* body, size_t len, int defRate, int defCh, AudioPcm& a) {
  a.data = body; a.len = len; a.rate = defRate; a.ch = defCh;
  if (len >= 44 && !memcmp(body, "RIFF", 4) && !memcmp(body + 8, "WAVE", 4)) {
    size_t off = 12;
    while (off + 8 <= len) {
      uint32_t sz = 0; memcpy(&sz, body + off + 4, 4);
      if (!memcmp(body + off, "fmt ", 4) && off + 24 <= len) {
        uint16_t ch = 0; memcpy(&ch, body + off + 10, 2);
        uint32_t r = 0; memcpy(&r, body + off + 12, 4);
        uint16_t bits = 0; memcpy(&bits, body + off + 22, 2);
        if (ch == 1 || ch == 2) a.ch = ch;
        if (r >= 8000 && r <= 48000) a.rate = (int)r;
        if (bits != 16) return false;
      } else if (!memcmp(body + off, "data", 4)) {
        size_t dlen = (sz <= (len - (off + 8))) ? (size_t)sz : (len - (off + 8));
        a.data = body + off + 8; a.len = dlen;
        return true;
      }
      off += 8 + (size_t)sz + (sz & 1);
    }
    return false;
  }
  return true;  // raw PCM16LE
}

// Convert to mono 16k int16 buffer (caller frees). Returns nullptr on OOM.
static int16_t* audioToMono16k(const AudioPcm& a, size_t& outN) {
  outN = 0;
  if (a.len < 2 || a.ch < 1) return nullptr;
  size_t frames = a.len / (2 * a.ch);
  if (frames == 0) return nullptr;
  int16_t* tmp = (int16_t*)malloc(frames * sizeof(int16_t));
  if (!tmp) return nullptr;
  for (size_t i = 0; i < frames; i++) {
    if (a.ch == 1) {
      uint16_t lo = a.data[i * 2], hi = ((uint16_t)a.data[i * 2 + 1]) << 8;
      tmp[i] = (int16_t)(lo | hi);
    } else {
      uint16_t l0 = a.data[i * 4], l1 = ((uint16_t)a.data[i * 4 + 1]) << 8;
      uint16_t r0 = a.data[i * 4 + 2], r1 = ((uint16_t)a.data[i * 4 + 3]) << 8;
      int16_t l = (int16_t)(l0 | l1), r = (int16_t)(r0 | r1);
      tmp[i] = (int16_t)(((int)l + (int)r) / 2);
    }
  }
  if (a.rate == 16000) { outN = frames; return tmp; }
  size_t outNn = (size_t)((double)frames * 16000.0 / (double)a.rate + 0.5);
  if (outNn == 0) { free(tmp); return nullptr; }
  int16_t* out = (int16_t*)malloc(outNn * sizeof(int16_t));
  if (!out) { free(tmp); return nullptr; }
  double ratio = 16000.0 / (double)a.rate;
  for (size_t i = 0; i < outNn; i++) {
    double src = (double)i / ratio;
    size_t i0 = (size_t)src; if (i0 >= frames) i0 = frames - 1;
    size_t i1 = (i0 + 1 < frames) ? i0 + 1 : i0;
    double f = src - (double)i0;
    out[i] = (int16_t)lround((double)tmp[i0] * (1.0 - f) + (double)tmp[i1] * f);
  }
  free(tmp);
  outN = outNn;
  return out;
}

static String gJsonEsc(const String& s) {
  String o;
  for (size_t i = 0; i < s.length(); i++) {
    char c = s[i];
    if (c == '"' || c == '\\') o += '\\';
    if ((uint8_t)c >= 0x20) o += c;
  }
  return o;
}

// Core: audio bytes (WAV or PCM16LE) -> google STT -> outText/outConf.
static bool googleSttCore(const uint8_t* body, size_t len, int defRate, int defCh, const String& lang,
                          String& outText, float& outConf, String& err, int& httpCode, size_t& flacBytes) {
  outText = ""; outConf = -1; err = ""; httpCode = 0; flacBytes = 0;
  AudioPcm a;
  if (!parseAudioBody(body, len, defRate, defCh, a)) { err = "bad_audio_or_not_16bit"; return false; }
  const int16_t* mono = nullptr;
  const uint8_t* le = nullptr;
  size_t n = 0;
  int16_t* monoAlloc = nullptr;
  if (a.rate == 16000 && a.ch == 1) {
    n = a.len / 2; le = a.data;
  } else {
    monoAlloc = audioToMono16k(a, n);
    if (!monoAlloc) { err = "oom_convert"; return false; }
    mono = monoAlloc;
  }
  if (n == 0) { if (monoAlloc) free(monoAlloc); err = "empty_audio"; return false; }
  size_t nBlocks = (n + 4095) / 4096;
  size_t cap = 64 + nBlocks * (4096 * 2 + 32);
  uint8_t* flac = (uint8_t*)malloc(cap);
  if (!flac) { if (monoAlloc) free(monoAlloc); err = "oom_flac"; return false; }
  size_t flen = flacEncodeMono(mono, le, n, 16000, flac);
  if (monoAlloc) free(monoAlloc);
  flacBytes = flen;

  WiFiClient client;
  HTTPClient http;
  http.setTimeout(15000);
  String url = String("http://www.google.com/speech-api/v2/recognize?client=chromium&lang=") + lang +
               "&key=" + String(GOOGLE_STT_KEY) + "&pFilter=0";
  if (!http.begin(client, url)) { free(flac); err = "http_begin"; return false; }
  http.addHeader("Content-Type", "audio/x-flac; rate=16000");
  httpCode = http.POST(flac, flen);
  free(flac);
  if (httpCode != 200) { err = "http_" + String(httpCode); http.end(); return false; }
  String resp = http.getString();
  http.end();

  String best = ""; float bestConf = -1;
  int from = 0;
  while (true) {
    int i = resp.indexOf("\"transcript\":", from);
    if (i < 0) break;
    int q1 = resp.indexOf('"', i + 13);
    if (q1 < 0) break;
    int e = q1 + 1; bool esc = false;
    while (e < (int)resp.length()) {
      char c = resp[e];
      if (esc) esc = false;
      else if (c == '\\') esc = true;
      else if (c == '"') break;
      e++;
    }
    String t = resp.substring(q1 + 1, e);
    t.replace("\\\"", "\"");
    t.replace("\\\\", "\\");
    float conf = -1;
    int ci = resp.indexOf("\"confidence\":", e);
    if (ci >= 0 && ci < e + 60) conf = resp.substring(ci + 13).toFloat();
    if (t.length()) { best = t; bestConf = conf; }
    from = e + 1;
  }
  outText = best; outConf = bestConf;
  if (best.length() == 0) { err = "no_transcript"; return false; }
  return true;
}

void handleStt() {
  if (needAuth()) return;
  String lang = server.hasArg("lang") ? server.arg("lang") : "vi-VN";
  if (lang.length() == 0) lang = "vi-VN";
  int rate = server.hasArg("rate") ? server.arg("rate").toInt() : 16000;
  if (rate < 8000 || rate > 48000) rate = 16000;
  int ch = server.hasArg("channels") ? server.arg("channels").toInt() : 1;
  if (ch != 1 && ch != 2) ch = 1;
  String body = server.arg("plain");
  if (body.length() == 0) { server.send(400, "application/json", "{\"ok\":false,\"err\":\"empty_body\"}"); return; }
  touchCmd();
  unsigned long t0 = millis();
  String text, err; float conf = -1; int hc = 0; size_t fb = 0;
  bool ok = googleSttCore((const uint8_t*)body.c_str(), body.length(), rate, ch, lang, text, conf, err, hc, fb);
  String js = String("{\"ok\":") + (ok ? "true" : "false") +
              ",\"text\":\"" + gJsonEsc(text) + "\",\"confidence\":" + String(conf, 3) +
              ",\"lang\":\"" + gJsonEsc(lang) + "\",\"http\":" + String(hc) +
              ",\"flac_bytes\":" + String((unsigned long)fb) +
              ",\"ms\":" + String((unsigned long)(millis() - t0)) +
              ",\"heap\":" + String((unsigned long)ESP.getFreeHeap());
  if (!ok) js += ",\"err\":\"" + gJsonEsc(err) + "\"";
  js += "}";
  server.send(ok ? 200 : 502, "application/json", js);
}

// ---- I2S mic INMP441: WS=8, BCK=9, DAT=10 (GPIO1 giu cho ADC pin; pinout cap nhat) ----
// Dung ESP_I2S (arduino-esp32 4.x, IDF5): 32-bit slot -> transform 32_TO_16 (lay 16 bit cao).
static I2SClass micI2S;

static bool micInit() {
  micI2S.setPins(9, 8, -1, 10);  // bclk, ws, dout, din, mclk
  if (!micI2S.begin(I2S_MODE_STD, 16000, I2S_DATA_BIT_WIDTH_32BIT, I2S_SLOT_MODE_MONO, I2S_STD_SLOT_LEFT)) return false;
  if (!micI2S.configureRX(16000, I2S_DATA_BIT_WIDTH_32BIT, I2S_SLOT_MODE_MONO, I2S_RX_TRANSFORM_32_TO_16, I2S_STD_SLOT_LEFT)) return false;
  return true;
}

void handleListen() {
  if (needAuth()) return;
  int sec = server.hasArg("sec") ? server.arg("sec").toInt() : 2;
  if (sec < 1) sec = 1; if (sec > 4) sec = 4;
  String lang = server.hasArg("lang") ? server.arg("lang") : "vi-VN";
  if (lang.length() == 0) lang = "vi-VN";
  touchCmd();
  unsigned long t0 = millis();
  if (!micInit()) { server.send(500, "application/json", "{\"ok\":false,\"err\":\"i2s_init\"}"); return; }
  size_t wavLen = 0;
  uint8_t* wav = micI2S.recordWAV((size_t)sec, &wavLen);
  micI2S.end();
  if (!wav || wavLen < 100) { if (wav) free(wav); server.send(500, "application/json", "{\"ok\":false,\"err\":\"record_fail\"}"); return; }
  String text, err; float conf = -1; int hc = 0; size_t fb = 0;
  bool ok = googleSttCore(wav, wavLen, 16000, 1, lang, text, conf, err, hc, fb);
  free(wav);
  String js = String("{\"ok\":") + (ok ? "true" : "false") +
              ",\"text\":\"" + gJsonEsc(text) + "\",\"confidence\":" + String(conf, 3) +
              ",\"lang\":\"" + gJsonEsc(lang) + "\",\"wav_bytes\":" + String((unsigned long)wavLen) +
              ",\"http\":" + String(hc) +
              ",\"flac_bytes\":" + String((unsigned long)fb) +
              ",\"ms\":" + String((unsigned long)(millis() - t0)) +
              ",\"heap\":" + String((unsigned long)ESP.getFreeHeap());
  if (!ok) js += ",\"err\":\"" + gJsonEsc(err) + "\"";
  js += "}";
  server.send(ok ? 200 : 502, "application/json", js);
}

void handleFace() {
  if (needAuth()) return;
  String body = server.arg("plain"); String nm = "";
  unsigned long ms = 8000UL;
  if (body.length()) {
    JsonDocument doc;
    if (!deserializeJson(doc, body)) {
      nm = doc["face"] | "";
      unsigned long dm = doc["ms"] | 8000UL;
      if (dm < 200UL) dm = 200UL; if (dm > 600000UL) dm = 600000UL;
      ms = dm;
    }
  }
  if (nm.length() == 0) nm = server.arg("face");
  if (nm == "auto") { manualFace = -1; manualFaceUntil = 0; server.send(200, "application/json", "{\"ok\":true,\"face\":\"auto\"}"); return; }
  int fid = faceFromName(nm);
  if (fid < 0) { server.send(400, "application/json", "{\"ok\":false,\"err\":\"face name\"}"); return; }
  manualFace = fid; manualFaceUntil = millis() + ms;
  server.send(200, "application/json", "{\"ok\":true,\"face\":\"" + nm + "\"}");
}
void setupWiFiAndServer() {
  prefs.begin("robotcfg", false);
  String ssid = prefs.getString("ssid", "");
  String pass = prefs.getString("pass", "");
  robotPass = prefs.getString("rpass", "");
  robotToken = prefs.getString("rtok", "");
  if (robotToken.length() < 16) {
    char tbuf[33];
    snprintf(tbuf, sizeof(tbuf), "%08lx%08lx%08lx%08lx", (unsigned long)esp_random(), (unsigned long)esp_random(), (unsigned long)esp_random(), (unsigned long)esp_random());
    robotToken = tbuf; prefs.putString("rtok", robotToken);
  }
  if (ssid.length() > 0) {
    WiFi.mode(WIFI_STA); WiFi.begin(ssid.c_str(), pass.c_str());
    unsigned long t0 = millis();
    while (WiFi.status() != WL_CONNECTED && millis() - t0 < 10000) delay(250);
    if (WiFi.status() == WL_CONNECTED) { staMode = true; myIp = WiFi.localIP().toString(); MDNS.begin("robot-s3"); MDNS.addService("http", "tcp", 80); wifiUpSince = millis(); WiFi.setSleep(false); csiSenseBegin(); }
  }
  if (!staMode) { WiFi.mode(WIFI_AP); WiFi.softAP("RobotS3-Setup"); myIp = WiFi.softAPIP().toString(); }
  server.on("/", HTTP_GET, handleRoot);
  server.on("/remote", HTTP_GET, handleRemote);
  server.on("/cfg", HTTP_GET, handleCfg);
  server.on("/save", HTTP_POST, handleSave);
  server.on("/api/status", HTTP_GET, handleStatus);
  server.on("/api/servo", HTTP_POST, handleServo);
  server.on("/api/servo-all", HTTP_POST, handleServoAll);
  server.on("/api/walk", HTTP_POST, handleWalk);
  server.on("/api/turn", HTTP_POST, handleTurn);
  server.on("/api/pose", HTTP_POST, handlePose);
  server.on("/api/stop", HTTP_POST, handleStop);
  server.on("/api/stream", HTTP_POST, handleStream);
  server.on("/api/motion", HTTP_POST, handleMotion);
  server.on("/api/library", HTTP_GET, handleLibrary);
  server.on("/api/play", HTTP_POST, handlePlay);
  server.on("/api/face", HTTP_POST, handleFace);
  server.on("/api/stt", HTTP_POST, handleStt);
  server.on("/api/listen", HTTP_POST, handleListen);
  server.on("/api/mode", HTTP_POST, handleMode);
  server.on("/api/token", HTTP_GET, handleToken);
  server.on("/radar", HTTP_GET, handleRadarPage);
  server.on("/api/radar", HTTP_GET, handleRadar);
  server.on("/api/sensing", HTTP_GET, handleSensing);
  server.on("/api/sense", HTTP_POST, handleSense);
  server.on("/api/ota", HTTP_POST, handleOta);
  static const char* headerKeys[] = {"X-Robot-Token"};
  server.collectHeaders(headerKeys, 1);
  server.begin();
  webSocket.begin();
  webSocket.onEvent(wsEvent);
}
void setup() {
  Serial.begin(115200); delay(500);
  pinMode(16, INPUT_PULLUP); pinMode(17, INPUT_PULLUP);
  Wire.begin(16, 17); Wire.setClock(100000);
  u8g2.setBusClock(100000); u8g2.setI2CAddress(0x78); u8g2.begin();
  for (int i = 0; i < 4; i++) { ledcAttach(servoPins[i], PWM_FREQ, PWM_RES); applyUs(i, 1500); }
  setupWiFiAndServer();
  Serial.printf("WiFi %s ip=%s\n", staMode ? "STA" : "AP", myIp.c_str());
  lastCmdMs = millis();
  oledFace();
}
void loop() {
  static unsigned long lastMs = 0;
  unsigned long now = millis();
  float dt = (now - lastMs) / 1000.0f; lastMs = now;
  if (dt < 0) dt = 0; if (dt > 0.1f) dt = 0.1f;
  server.handleClient();
  webSocket.loop();
  if (wsAuthCount > 0 && millis() - wsLastPushMs >= 250) {
    wsLastPushMs = millis();
    String st = statusJson();
    for (int i = 0; i < 8; i++) if (wsAuthed[i]) webSocket.sendTXT(i, st);
  }
  bool csiMoving = gait.active || motion.active || seqActive || poseAnim.active || partyActive || nb.active || otaBusy || otaPending || (demoMode && !relaxed);
  csiSenseSetBusy(csiMoving);
  csiSenseLoop();
  if (WiFi.status() == WL_CONNECTED) { if (wifiUpSince == 0) wifiUpSince = millis(); } else wifiUpSince = 0;
  if (gait.stream && gait.active && now - lastStreamMs > 350) { gait.stopping = true; gait.ampTarget = 0.0f; }
  if (nb.active) neutralUpdate(dt);
  else if (motion.active) motionUpdate(dt);
  else if (seqActive) {
    if (seqIdx + 1 < seqLen) { seqIdx++; startSeqSegment(); }
    else seqActive = false;
  }
  else if (gait.active) gaitUpdate(dt);
  else if (poseAnim.active) poseUpdate(dt);
  else if (partyActive) partyUpdate(dt);
  else if (demoMode && !relaxed) {
    static float ph = 0.0f;
    ph += dt * (2.0f * PI / 2.4f);
    int hipOff = (int)(110.0f * sinf(ph));
    applyUs(0, 1500 + hipOff);
    applyUs(1, 1500 + hipOff);
    applyUs(2, 1500);
    applyUs(3, 1500);
  }
  if (otaPending && !otaBusy && !nb.active) { otaPending = false; runOtaCheckAndUpdate(otaForceReq); }
  // Tu dong kiem tra ban moi qua GitHub Pages khi robot ranh (sau boot 15s, roi moi 6h)
  unsigned long idleNow = millis();
  if (staMode && !otaBusy && !otaPending && !nb.active && !gait.active && !motion.active && !seqActive && !poseAnim.active && !partyActive && modeStr != "ota" && idleNow - lastCmdMs > 12000) {
    static unsigned long lastAutoOta = 0;
    bool due = (lastAutoOta == 0) ? (now > 15000) : (now - lastAutoOta > 6UL * 3600UL * 1000UL);
    if (due) {
      lastAutoOta = now;
      String rv;
      if (fetchRemoteVersion(rv) && isNewerVersion(rv, FW_VERSION)) {
        Serial.printf("[ota] auto update %s -> %s\n", FW_VERSION, rv.c_str());
        requestNeutral(ACT_OTA, false); modeStr = "ota";
      }
    }
  }
  if (!relaxed && !gait.active && !motion.active && !seqActive && !poseAnim.active && !partyActive && !nb.active && modeStr != "ota" && idleNow - lastCmdMs >= RELAX_IDLE_MS) {
    // Truoc khi relax: luon ve center [1500,1500,1500,1500] bang neutral blend, sau do moi ngat servo.
    requestNeutral(ACT_RELAX);
    modeStr = "relax";
    demoMode = false;
  }
  if (now - lastOledMs >= 80) { lastOledMs = now; oledFace(); }
}
