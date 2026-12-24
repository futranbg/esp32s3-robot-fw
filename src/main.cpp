// Robot ESP32-S3 fw0.5 — gait onboard + stream RC + remote web tren robot + bieu cam OLED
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

const int servoPins[4] = {4, 5, 6, 7};
const int PWM_FREQ = 50;
const int PWM_RES = 14;
const int MIN_US = 1000;
const int MAX_US = 2000;
const int BAT_PIN = 1;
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
struct MFrame { float t; int us[4]; };
struct Motion {
  bool active = false;
  float t = 0; float dur = 0;
  int loops = 0; int loopsDone = 0;
  String name = "-";
  std::vector<MFrame> fr;
} motion;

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
void cancelGait() { gait.active = false; gait.stopping = false; gait.stream = false; poseAnim.active = false; motion.active = false; }
void startGait(int dir, int turn, int steps) {
  demoMode = false; touchCmd();
  poseAnim.active = false;
  gait.stream = false;
  gait.dir = dir; gait.turn = turn; gait.turnMix = 1.0f;
  gait.stepDur = STEP_DUR;
  gait.totalSteps = max(1, steps);
  gait.phase = 0.0f; gait.ampTarget = AMP_US; gait.stopping = false; gait.active = true;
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
  float ampR = gait.amp, ampL = gait.amp;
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
  int mode = 0;
  unsigned long now = millis();
  if (relaxed) mode = 2;
  else if (now < exprFlashUntil) mode = (exprFlash == 1) ? 4 : 3;
  else if (gait.active || poseAnim.active) mode = 1;
  else if (!demoMode && lastCmdMs > 0 && now - lastCmdMs > 20000) mode = 2;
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
void motionUpdate(float dt) {
  if (!motion.active || motion.fr.empty()) return;
  motion.t += dt;
  if (motion.t >= motion.dur) {
    motion.loopsDone++;
    if (motion.loops == 0 || motion.loopsDone > motion.loops) {
      motion.active = false;
      MFrame &last = motion.fr.back();
      for (int i = 0; i < 4; i++) applyUs(i, last.us[i]);
      return;
    }
    motion.t -= motion.dur;
  }
  int n = motion.fr.size();
  int idx = 0;
  while (idx + 1 < n && motion.fr[idx + 1].t <= motion.t) idx++;
  if (idx + 1 >= n) { MFrame &last = motion.fr.back(); for (int i = 0; i < 4; i++) applyUs(i, last.us[i]); return; }
  MFrame &a = motion.fr[idx]; MFrame &b = motion.fr[idx + 1];
  float span = b.t - a.t; if (span < 0.0001f) span = 0.0001f;
  float f = (motion.t - a.t) / span; if (f < 0) f = 0; if (f > 1) f = 1;
  for (int i = 0; i < 4; i++) applyUs(i, a.us[i] + (int)((b.us[i] - a.us[i]) * f));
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
  motion.name = doc["name"] | String("motion");
  motion.loops = doc["loop"] | 0;
  motion.dur = motion.fr.back().t;
  motion.t = 0; motion.loopsDone = 0; motion.active = true;
  demoMode = false; gait.active = false; poseAnim.active = false; touchCmd();
  char buf[120];
  snprintf(buf, sizeof(buf), "{\"ok\":true,\"frames\":%d,\"dur\":%.2f}", motion.fr.size(), motion.dur);
  server.send(200, "application/json", buf);
}
const char REMOTE_HTML[] = R"HTML(<!DOCTYPE html><html lang="vi"><head><meta charset="utf-8"><meta name="viewport" content="width=device-width,initial-scale=1,maximum-scale=1,user-scalable=no"><title>RobotS3 Remote</title><style>body{font-family:system-ui,sans-serif;background:#14161c;color:#eee;text-align:center;margin:0;padding:14px}h1{font-size:19px;margin:6px 0}#pad{width:210px;height:210px;margin:14px auto;border:3px solid #3a4152;border-radius:50%;position:relative;touch-action:none;background:#1b1f29}#knob{width:66px;height:66px;border-radius:50%;background:#ffb703;position:absolute;left:72px;top:72px;box-shadow:0 3px 8px rgba(0,0,0,.5)}.row button{background:#2a3040;color:#eee;border:1px solid #4a5468;border-radius:10px;padding:11px 13px;margin:4px;font-size:15px}.row button:active{background:#3d4a66}#st{color:#9fb4d8;font-size:13px;margin-top:8px;min-height:18px}</style></head><body><h1>RobotS3 — Điều khiển</h1><div>Kéo núm tròn: lên = tiến, xuống = lùi, trái/phải = xoay</div><div id="pad"><div id="knob"></div></div><div class="row"><button id="bWalk">Đi tới 4 bước</button><button id="bTip">Nhón chân</button><button id="bNeu">Đứng thẳng</button><button id="bStop">DỪNG</button></div><div id="st">Sẵn sàng</div><script>const pad=document.getElementById('pad'),knob=document.getElementById('knob'),st=document.getElementById('st');let vx=0,wz=0,drag=false,last=0;function show(t){st.textContent=t}function send(vx,wz){fetch('/api/stream',{method:'POST',headers:{'Content-Type':'application/json'},body:JSON.stringify({vx:vx,wz:wz})}).then(r=>r.text()).then(()=>show('vx='+vx.toFixed(2)+' wz='+wz.toFixed(2))).catch(()=>show('Mất kết nối robot'))}function setKnob(dx,dy){knob.style.left=(72+dx)+'px';knob.style.top=(72+dy)+'px'}function upd(e){const r=pad.getBoundingClientRect(),cx=r.left+r.width/2,cy=r.top+r.height/2;let dx=e.clientX-cx,dy=e.clientY-cy;const m=Math.max(Math.abs(dx),Math.abs(dy)),lim=72;if(m>lim){dx*=lim/m;dy*=lim/m}vx=-dy/lim;wz=dx/lim;setKnob(dx,dy);const n=Date.now();if(n-last>90){last=n;send(vx,wz)}}pad.addEventListener('pointerdown',e=>{drag=true;pad.setPointerCapture(e.pointerId);upd(e)});pad.addEventListener('pointermove',e=>{if(drag)upd(e)});function end(){if(!drag)return;drag=false;setKnob(0,0);send(0,0)}pad.addEventListener('pointerup',end);pad.addEventListener('pointercancel',end);function post(u,b){fetch(u,{method:'POST',headers:{'Content-Type':'application/json'},body:b||'{}'}).then(()=>show('OK '+u)).catch(()=>show('Lỗi'))}document.getElementById('bStop').onclick=()=>post('/api/stop');document.getElementById('bTip').onclick=()=>post('/api/pose',JSON.stringify({name:'tiptoe'}));document.getElementById('bNeu').onclick=()=>post('/api/pose',JSON.stringify({name:'neutral'}));document.getElementById('bWalk').onclick=()=>post('/api/walk',JSON.stringify({dir:'fwd',steps:4}));</script></body></html>)HTML";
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
  char buf[430];
  snprintf(buf, sizeof(buf), "{\"ip\":\"%s\",\"sta\":%s,\"demo\":%s,\"gait\":\"%s\",\"motion\":\"%s\",\"servo\":[%d,%d,%d,%d],\"batV\":%.2f,\"batPct\":%d,\"relaxed\":%s}",
           myIp.c_str(), staMode ? "true" : "false", demoMode ? "true" : "false", gaitStateStr().c_str(), motion.active ? motion.name.c_str() : "-",
           servoUs[0], servoUs[1], servoUs[2], servoUs[3], v, batteryPct(v), relaxed ? "true" : "false");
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
  startGait(dir == "back" ? -1 : 1, 0, steps * 2);
  server.send(200, "application/json", "{\"ok\":true,\"gait\":\"walk\"}");
}
void handleTurn() {
  if (needAuth()) return;
  String body = server.arg("plain"); String t = "right"; int steps = 6;
  extractStr(body, "turn", t); extractInt(body, "steps", steps);
  startGait(1, t == "left" ? -1 : 1, steps * 2);
  server.send(200, "application/json", "{\"ok\":true,\"gait\":\"turn\"}");
}
void handlePose() {
  if (needAuth()) return;
  String body = server.arg("plain"); String name = "neutral";
  extractStr(body, "name", name);
  if (name == "tiptoe") { const int tg[4] = {1500, 1500, 1850, 1150}; startPose(tg); }
  else { const int tg[4] = {1500, 1500, 1500, 1500}; startPose(tg); }
  server.send(200, "application/json", "{\"ok\":true,\"pose\":\"" + name + "\"}");
}
void handleStop() {
  if (needAuth()) return;
  touchCmd(); exprFlash = 1; exprFlashUntil = millis() + 900;
  if (gait.active) { gait.stopping = true; gait.ampTarget = 0.0f; }
  else { const int tg[4] = {1500, 1500, 1500, 1500}; startPose(tg); }
  server.send(200, "application/json", "{\"ok\":true,\"stop\":true}");
}
void handleStream() {
  if (needAuth()) return;
  String body = server.arg("plain");
  float vx = constrain(extractFloat(body, "vx", 0.0f), -1.0f, 1.0f);
  float wz = constrain(extractFloat(body, "wz", 0.0f), -1.0f, 1.0f);
  touchCmd(); lastStreamMs = millis();
  demoMode = false; poseAnim.active = false;
  if (!gait.active || !gait.stream) { gait.phase = 0.0f; }
  gait.stream = true; gait.active = true; gait.stopping = false;
  gait.dir = (vx >= 0) ? 1 : -1;
  float spd = max(fabsf(vx), fabsf(wz));
  gait.ampTarget = AMP_US * spd;
  gait.stepDur = (spd > 0.05f) ? constrain(STEP_DUR / max(spd, 0.15f), 0.4f, 1.8f) : STEP_DUR;
  gait.turn = (wz > 0.08f) ? 1 : ((wz < -0.08f) ? -1 : 0);
  gait.turnMix = fabsf(wz);
  gait.totalSteps = 100000;
  server.send(200, "application/json", "{\"ok\":true,\"stream\":true}");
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
  if (motion.active) motionUpdate(dt);
  else if (gait.active) gaitUpdate(dt);
  else if (poseAnim.active) poseUpdate(dt);
  else if (demoMode && !relaxed) {
    static float ph = 0.0f;
    ph += dt * (2.0f * PI / 2.4f);
    int hipOff = (int)(110.0f * sinf(ph));
    applyUs(0, 1500 + hipOff);
    applyUs(1, 1500 + hipOff);
    applyUs(2, 1500);
    applyUs(3, 1500);
  }
  if (!relaxed && !gait.active && !motion.active && !poseAnim.active && now - lastCmdMs >= RELAX_IDLE_MS) {
    for (int i = 0; i < 4; i++) applyUs(i, 1500);
    relaxServos();
    demoMode = false;
  }
  if (now - lastOledMs >= 250) { lastOledMs = now; oledFace(); }
}
