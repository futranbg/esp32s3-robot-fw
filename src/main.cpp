// Robot ESP32-S3 fw1.0.3 (smooth motion PCHIP + auto asym cho JSON motion) (auto asym theo huong + OTA auto + mode relax/party/ota + moi action bat dau 1500x4 + direct Google STT) — gait onboard + stream RC + remote web + OLED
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
String robotPass = "";
bool needAuth() { if (robotPass.length() == 0) return false; if (server.authenticate("robot", robotPass.c_str())) return false; server.requestAuthentication(); return true; }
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
String modeStr = "idle";
const char* FW_VERSION = "1.0.3";
const float ASYM_FWD = 0.02f;   // hieu chuan sine-asym: di tien
const float ASYM_BWD = -0.12f;  // di lui
const float MOTION_MAX_SLEW = 8000.0f; // us/giay: gioi han toc do servo khi phat motion JSON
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
  std::vector<MFrame> fr;
} motion;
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
  for (int i = 0; i < 4; i++) { servoUs[i] = 1500; ledcWrite(servoPins[i], 0); }
  relaxed = true;
}
void wakeFromRelax() {
  if (!relaxed) return;
  relaxed = false;
  if (modeStr == "relax") modeStr = "idle";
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
void cancelGait() { gait.active = false; gait.stopping = false; gait.stream = false; poseAnim.active = false; motion.active = false; partyActive = false; nb.active = false; nb.next = ACT_NONE; }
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
// ---- Bieu cam OLED ----
void drawEye(int cx, int mode, bool blink) {
  int cy = 26;
  if (mode == 2) { u8g2.drawLine(cx - 7, cy, cx + 7, cy); return; }
  if (mode == 3) { u8g2.drawLine(cx - 6, cy - 6, cx + 6, cy + 6); u8g2.drawLine(cx - 6, cy + 6, cx + 6, cy - 6); return; }
  if (mode == 1) {
    u8g2.drawLine(cx - 8, cy + 2, cx, cy - 7); u8g2.drawLine(cx, cy - 7, cx + 8, cy + 2);
    u8g2.drawLine(cx - 8, cy + 4, cx, cy - 5); u8g2.drawLine(cx, cy - 5, cx + 8, cy + 4);
    return;
  }
  if (blink) { u8g2.drawLine(cx - 7, cy, cx + 7, cy); return; }
  int r = (mode == 4) ? 7 : 5;
  int look = (int)((millis() / 2400) % 3) - 1;
  u8g2.drawDisc(cx + look * 2, cy, r);
}
void drawMouth(int mode) {
  int cx = 64;
  if (mode == 1) { for (int x = -10; x <= 10; x += 2) { float f = x / 10.0f; int y = 44 + (int)(6.0f * (1.0f - f * f)); u8g2.drawDisc(cx + x, y, 1); } }
  else if (mode == 2) { u8g2.drawLine(cx - 5, 50, cx + 5, 50); }
  else if (mode == 3) { for (int x = -10; x <= 10; x += 2) { int y = 48 + ((x / 2) % 2 == 0 ? -2 : 2); u8g2.drawDisc(cx + x, y, 1); } }
  else if (mode == 4) { u8g2.drawCircle(cx, 49, 4); }
  else { u8g2.drawLine(cx - 6, 49, cx + 6, 49); }
}
void oledFace() {
  if (millis() < 10000) {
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
  int mode = 0;
  unsigned long now = millis();
  if (relaxed) mode = 2;
  else if (now < exprFlashUntil) mode = (exprFlash == 1) ? 4 : 3;
  else if (gait.active || poseAnim.active || motion.active || partyActive) mode = 1;
  else if (!demoMode && lastCmdMs > 0 && now - lastCmdMs >= RELAX_IDLE_MS) mode = 2;
  bool blink = (mode == 0 || mode == 1) && ((now % 3200) < 130);
  u8g2.clearBuffer();
  drawEye(38, mode, blink);
  drawEye(90, mode, blink);
  drawMouth(mode);
  if (mode == 2) { u8g2.setFont(u8g2_font_6x10_tf); u8g2.drawStr(104, 12, "Z"); u8g2.drawStr(96, 20, "z"); }
  float v = readBatteryV();
  char buf[40];
  snprintf(buf, sizeof(buf), "%s %.1fV %d%%", myIp.c_str(), v, batteryPct(v));
  u8g2.setFont(u8g2_font_6x10_tf); u8g2.drawStr(0, 62, buf);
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
// Smooth motion engine: PCHIP cubic interpolation + auto asym + slew limit
void computeMotionSlopes() {
  int n = motion.fr.size();
  if (n < 2) return;
  for (int i = 0; i < n; i++) {
    for (int j = 0; j < 4; j++) {
      if (i == 0) {
        float h = motion.fr[1].t - motion.fr[0].t; if (h < 0.0001f) h = 0.0001f;
        motion.fr[0].m[j] = (motion.fr[1].us[j] - motion.fr[0].us[j]) / h;
      } else if (i == n - 1) {
        float h = motion.fr[n-1].t - motion.fr[n-2].t; if (h < 0.0001f) h = 0.0001f;
        motion.fr[n-1].m[j] = (motion.fr[n-1].us[j] - motion.fr[n-2].us[j]) / h;
      } else {
        float hp = motion.fr[i].t - motion.fr[i-1].t; if (hp < 0.0001f) hp = 0.0001f;
        float hn = motion.fr[i+1].t - motion.fr[i].t; if (hn < 0.0001f) hn = 0.0001f;
        float dp = (motion.fr[i].us[j] - motion.fr[i-1].us[j]) / hp;
        float dn = (motion.fr[i+1].us[j] - motion.fr[i].us[j]) / hn;
        if (dp * dn <= 0.0f) motion.fr[i].m[j] = 0.0f;
        else {
          float w1 = 2.0f * hn + hp, w2 = hn + 2.0f * hp;
          motion.fr[i].m[j] = (w1 + w2) / (w1 / dp + w2 / dn);
        }
      }
    }
  }
}
void motionUpdate(float dt) {
  if (!motion.active || motion.fr.empty()) return;
  if (dt > 0.05f) dt = 0.05f;
  motion.t += dt;
  int n = motion.fr.size();
  float out[4];
  bool finishing = false;
  if (motion.t >= motion.dur) {
    motion.loopsDone++;
    if (motion.loops == 0 || motion.loopsDone > motion.loops) {
      motion.active = false; finishing = true;
      for (int i = 0; i < 4; i++) out[i] = motion.fr.back().us[i];
    } else motion.t -= motion.dur;
  }
  if (!finishing) {
    int idx = 0;
    while (idx + 1 < n && motion.fr[idx + 1].t <= motion.t) idx++;
    if (idx + 1 >= n) { for (int i = 0; i < 4; i++) out[i] = motion.fr.back().us[i]; }
    else {
      MFrame &a = motion.fr[idx]; MFrame &b = motion.fr[idx + 1];
      float span = b.t - a.t; if (span < 0.0001f) span = 0.0001f;
      float s = (motion.t - a.t) / span; if (s < 0) s = 0; if (s > 1) s = 1;
      float s2 = s * s, s3 = s2 * s;
      float h00 = 2.0f*s3 - 3.0f*s2 + 1.0f;
      float h10 = s3 - 2.0f*s2 + s;
      float h01 = -2.0f*s3 + 3.0f*s2;
      float h11 = s3 - s2;
      for (int i = 0; i < 4; i++)
        out[i] = h00*a.us[i] + h10*span*a.m[i] + h01*b.us[i] + h11*span*b.m[i];
    }
  }
  int maxStep = (int)(MOTION_MAX_SLEW * dt);
  if (maxStep < 1) maxStep = 1;
  for (int i = 0; i < 4; i++) {
    float u = out[i];
    if (i == 0) u = 1500.0f + (u - 1500.0f) * (1.0f + motion.asym);
    else if (i == 1) u = 1500.0f + (u - 1500.0f) * (1.0f - motion.asym);
    int target = (int)(u >= 0.0f ? u + 0.5f : u - 0.5f);
    if (finishing) { applyUs(i, target); continue; }
    int cur = servoUs[i];
    if (target > cur + maxStep) target = cur + maxStep;
    if (target < cur - maxStep) target = cur - maxStep;
    applyUs(i, target);
  }
}
void handleMotion() {
  if (needAuth()) return;
  String body = server.arg("plain");
  JsonDocument doc;
  if (deserializeJson(doc, body)) { server.send(400, "application/json", "{\"ok\":false,\"err\":\"json\"}"); return; }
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
  computeMotionSlopes();
  motion.name = doc["name"] | String("motion");
  motion.loops = doc["loop"] | 0;
  motion.asym = doc["asym"] | ASYM_FWD;
  if (motion.asym > 0.4f) motion.asym = 0.4f; if (motion.asym < -0.4f) motion.asym = -0.4f;
  motion.dur = motion.fr.back().t;
  motion.t = 0; motion.loopsDone = 0; motion.active = false;
  requestNeutral(ACT_MOTION);
  char buf[120];
  snprintf(buf, sizeof(buf), "{\"ok\":true,\"frames\":%d,\"dur\":%.2f}", motion.fr.size(), motion.dur);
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
void handleStatus() {
  float v = readBatteryV();
  char buf[560];
  snprintf(buf, sizeof(buf), "{\"ip\":\"%s\",\"sta\":%s,\"demo\":%s,\"mode\":\"%s\",\"gait\":\"%s\",\"motion\":\"%s\",\"servo\":[%d,%d,%d,%d],\"batV\":%.2f,\"batPct\":%d,\"relaxed\":%s,\"otaBusy\":%s,\"fw\":\"%s\"}",
           myIp.c_str(), staMode ? "true" : "false", demoMode ? "true" : "false", modeStr.c_str(), gaitStateStr().c_str(), motion.active ? motion.name.c_str() : "-",
           servoUs[0], servoUs[1], servoUs[2], servoUs[3], v, batteryPct(v), relaxed ? "true" : "false", otaBusy ? "true" : "false", FW_VERSION);
  server.send(200, "application/json", buf);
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
  touchCmd(); exprFlash = 1; exprFlashUntil = millis() + 900;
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

void setupWiFiAndServer() {
  prefs.begin("robotcfg", false);
  String ssid = prefs.getString("ssid", "");
  String pass = prefs.getString("pass", "");
  robotPass = prefs.getString("rpass", "");
  if (ssid.length() > 0) {
    WiFi.mode(WIFI_STA); WiFi.begin(ssid.c_str(), pass.c_str());
    unsigned long t0 = millis();
    while (WiFi.status() != WL_CONNECTED && millis() - t0 < 10000) delay(250);
    if (WiFi.status() == WL_CONNECTED) { staMode = true; myIp = WiFi.localIP().toString(); MDNS.begin("robot-s3"); MDNS.addService("http", "tcp", 80); }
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
  server.on("/api/stt", HTTP_POST, handleStt);
  server.on("/api/listen", HTTP_POST, handleListen);
  server.on("/api/mode", HTTP_POST, handleMode);
  server.on("/api/ota", HTTP_POST, handleOta);
  server.begin();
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
  if (gait.stream && gait.active && now - lastStreamMs > 350) { gait.stopping = true; gait.ampTarget = 0.0f; }
  if (nb.active) neutralUpdate(dt);
  else if (motion.active) motionUpdate(dt);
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
  if (staMode && !otaBusy && !otaPending && !nb.active && !gait.active && !motion.active && !poseAnim.active && !partyActive && modeStr != "ota" && now - lastCmdMs > 12000) {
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
  if (!relaxed && !gait.active && !motion.active && !poseAnim.active && !partyActive && !nb.active && modeStr != "ota" && now - lastCmdMs >= RELAX_IDLE_MS) {
    for (int i = 0; i < 4; i++) applyUs(i, 1500);
    relaxServos();
    demoMode = false;
  }
  if (now - lastOledMs >= 250) { lastOledMs = now; oledFace(); }
}
