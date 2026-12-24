// Robot ESP32-S3 fw0.4 — gait onboard 50Hz + OLED SH1106 + WiFi HTTP API
// Servo: [0] hong PHAI (1850=mo truoc), [1] hong TRAI (1150=mo truoc), [2] co chan PHAI (1850=nhon), [3] co chan TRAI (1150=nhon)
// OLED I2C SDA=GPIO16 SCL=GPIO17 (SH1106 1.3"). Pin do GPIO1 qua cau chia 100k/33k.
// Luu y an toan: KHONG quet servo bien do lon luc khoi dong — chi lac dui nhe (idle sway +/-110us) den khi co lenh API.
// API: GET /api/status | POST /api/servo {"i":N,"us":U} | POST /api/servo-all {"us":U}
//      POST /api/walk {"dir":"fwd|back","steps":N} | POST /api/turn {"turn":"left|right","steps":N}
//      POST /api/pose {"name":"tiptoe|neutral"} | POST /api/stop
#include <Arduino.h>
#include <Wire.h>
#include <U8g2lib.h>
#include <WiFi.h>
#include <ESPmDNS.h>
#include <WebServer.h>
#include <Preferences.h>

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
Preferences prefs;
bool demoMode = true;   // true = idle sway nhe luc khoi dong (khong quet lon)
bool staMode = false;
int servoUs[4] = {1500, 1500, 1500, 1500};
String myIp = "-";
unsigned long lastOledMs = 0;

const float STEP_DUR = 0.55f;
const float AMP_US = 235.0f;
const float LIFT_US = 150.0f;
const float AMP_TURN_INNER = 95.0f;
struct Gait {
  bool active = false;
  bool stopping = false;
  int dir = 1;
  int turn = 0;
  int totalSteps = 0;
  float phase = 0.0f;
  float amp = 0.0f;
  float ampTarget = 0.0f;
} gait;
struct PoseAnim { bool active=false; float t=0; int from[4]; int to[4]; } poseAnim;

int usToDuty(int us) {
  long d = (long)us * 16384L / 20000L;
  if (d < 0) d = 0; if (d > 16383) d = 16383; return (int)d;
}
void applyUs(int idx, int us) {
  us = constrain(us, MIN_US, MAX_US);
  servoUs[idx] = us;
  ledcWrite(servoPins[idx], usToDuty(us));
}
float readBatteryV() {
  long s = 0; for (int i = 0; i < 8; i++) { s += analogRead(BAT_PIN); delay(2); }
  return (s / 8.0f) / 4095.0f * 3.3f * (133.0f / 33.0f);
}
int batteryPct(float v) {
  if (v >= 8.35f) return 100;
  if (v >= 7.9f) return 85;
  if (v >= 7.5f) return 65;
  if (v >= 7.15f) return 45;
  if (v >= 6.85f) return 25;
  if (v >= 6.6f) return 12;
  if (v >= 6.4f) return 5;
  return 0;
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
void cancelGait() { gait.active = false; gait.stopping = false; poseAnim.active = false; }
void startGait(int dir, int turn, int steps) {
  demoMode = false;
  poseAnim.active = false;
  gait.dir = dir; gait.turn = turn;
  gait.totalSteps = max(1, steps);
  gait.phase = 0.0f;
  gait.ampTarget = AMP_US;
  gait.stopping = false;
  gait.active = true;
}
void gaitUpdate(float dt) {
  if (!gait.active) return;
  float rate = gait.stopping ? 3.0f : 1.4f;
  gait.amp += (gait.ampTarget - gait.amp) * min(1.0f, dt * rate * 2.2f);
  float cycleDur = STEP_DUR * 2.0f;
  gait.phase += gait.dir * (2.0f * PI * dt / cycleDur);
  float totalPhase = PI * gait.totalSteps;
  float travelled = fabsf(gait.phase);
  if (!gait.stopping && travelled >= totalPhase * 0.72f) { gait.stopping = true; gait.ampTarget = 0.0f; }
  if (travelled >= totalPhase && gait.amp < 8.0f) {
    gait.active = false;
    for (int i = 0; i < 4; i++) applyUs(i, 1500);
    return;
  }
  float ampR = gait.amp, ampL = gait.amp;
  if (gait.turn < 0) ampL = AMP_TURN_INNER * (gait.amp / AMP_US);
  if (gait.turn > 0) ampR = AMP_TURN_INNER * (gait.amp / AMP_US);
  float pR = gait.phase;
  float pL = gait.phase + PI;
  int hipRoff = (int)(ampR * sinf(pR));
  int hipLoffUs = (int)(ampL * sinf(pL));
  float liftR = LIFT_US * max(0.0f, cosf(pR)) * (gait.amp / AMP_US);
  float liftL = LIFT_US * max(0.0f, cosf(pL)) * (gait.amp / AMP_US);
  int usR = 1500 + hipRoff;
  int usL = 1500 - hipLoffUs;
  int ankR = 1500 - hipRoff - (int)liftR;
  int ankL = 1500 + hipLoffUs + (int)liftL;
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
  demoMode = false; gait.active = false;
  for (int i = 0; i < 4; i++) poseAnim.from[i] = servoUs[i];
  for (int i = 0; i < 4; i++) poseAnim.to[i] = target[i];
  poseAnim.t = 0; poseAnim.active = true;
}
String gaitStateStr() {
  if (!gait.active) return "none";
  int half = (int)(fabsf(gait.phase) / PI);
  String s = gait.turn < 0 ? "turnL" : (gait.turn > 0 ? "turnR" : (gait.dir > 0 ? "fwd" : "back"));
  return s + " " + String(half) + "/" + String(gait.totalSteps);
}
void oledDraw(const String& l1, const String& l2) {
  float v = readBatteryV();
  u8g2.clearBuffer();
  u8g2.setFont(u8g2_font_helvB14_tf); u8g2.drawStr(0, 15, "ROBOT S3");
  u8g2.setFont(u8g2_font_6x10_tf);
  u8g2.drawStr(0, 32, l1.c_str());
  u8g2.drawStr(0, 45, l2.c_str());
  char buf[32]; snprintf(buf, sizeof(buf), "Pin %.1fV %d%%", v, batteryPct(v));
  u8g2.drawStr(0, 58, buf);
  u8g2.sendBuffer();
}
void handleRoot() {
  if (staMode) { server.send(200, "text/plain", "Robot S3. API: /api/status /api/walk /api/turn /api/pose /api/stop"); return; }
  String html = "<html><body><h2>RobotS3 setup WiFi</h2><form method=POST action=/save>SSID: <input name=ssid><br>Pass: <input name=pass type=password><br><button>Luu va khoi dong lai</button></form></body></html>";
  server.send(200, "text/html", html);
}
void handleSave() {
  prefs.putString("ssid", server.arg("ssid"));
  prefs.putString("pass", server.arg("pass"));
  server.send(200, "text/plain", "Da luu. Khoi dong lai...");
  delay(800); ESP.restart();
}
void handleStatus() {
  float v = readBatteryV();
  char buf[320];
  snprintf(buf, sizeof(buf), "{\"ip\":\"%s\",\"sta\":%s,\"demo\":%s,\"gait\":\"%s\",\"servo\":[%d,%d,%d,%d],\"batV\":%.2f,\"batPct\":%d}",
           myIp.c_str(), staMode ? "true" : "false", demoMode ? "true" : "false", gaitStateStr().c_str(),
           servoUs[0], servoUs[1], servoUs[2], servoUs[3], v, batteryPct(v));
  server.send(200, "application/json", buf);
}
void handleServo() {
  String body = server.arg("plain"); int i = 0, us = 1500;
  extractInt(body, "i", i);
  if (extractInt(body, "us", us)) { cancelGait(); demoMode = false; if (i >= 0 && i < 4) applyUs(i, us); server.send(200, "application/json", "{\"ok\":true}"); }
  else server.send(400, "application/json", "{\"ok\":false}");
}
void handleServoAll() {
  String body = server.arg("plain"); int us = 1500;
  if (extractInt(body, "us", us)) { cancelGait(); demoMode = false; for (int k = 0; k < 4; k++) applyUs(k, us); server.send(200, "application/json", "{\"ok\":true}"); }
  else server.send(400, "application/json", "{\"ok\":false}");
}
void handleWalk() {
  String body = server.arg("plain"); String dir = "fwd"; int steps = 4;
  extractStr(body, "dir", dir); extractInt(body, "steps", steps);
  startGait(dir == "back" ? -1 : 1, 0, steps * 2);
  server.send(200, "application/json", "{\"ok\":true,\"gait\":\"walk\"}");
}
void handleTurn() {
  String body = server.arg("plain"); String t = "right"; int steps = 6;
  extractStr(body, "turn", t); extractInt(body, "steps", steps);
  startGait(1, t == "left" ? -1 : 1, steps * 2);
  server.send(200, "application/json", "{\"ok\":true,\"gait\":\"turn\"}");
}
void handlePose() {
  String body = server.arg("plain"); String name = "neutral";
  extractStr(body, "name", name);
  if (name == "tiptoe") { const int tg[4] = {1500, 1500, 1850, 1150}; startPose(tg); }
  else { const int tg[4] = {1500, 1500, 1500, 1500}; startPose(tg); }
  server.send(200, "application/json", "{\"ok\":true,\"pose\":\"" + name + "\"}");
}
void handleStop() {
  if (gait.active) { gait.stopping = true; gait.ampTarget = 0.0f; }
  else { const int tg[4] = {1500, 1500, 1500, 1500}; startPose(tg); }
  server.send(200, "application/json", "{\"ok\":true,\"stop\":true}");
}
void setupWiFiAndServer() {
  prefs.begin("robotcfg", false);
  String ssid = prefs.getString("ssid", "");
  String pass = prefs.getString("pass", "");
  if (ssid.length() > 0) {
    WiFi.mode(WIFI_STA); WiFi.begin(ssid.c_str(), pass.c_str());
    unsigned long t0 = millis();
    while (WiFi.status() != WL_CONNECTED && millis() - t0 < 10000) delay(250);
    if (WiFi.status() == WL_CONNECTED) { staMode = true; myIp = WiFi.localIP().toString(); MDNS.begin("robot-s3"); MDNS.addService("http", "tcp", 80); }
  }
  if (!staMode) { WiFi.mode(WIFI_AP); WiFi.softAP("RobotS3-Setup"); myIp = WiFi.softAPIP().toString(); }
  server.on("/", HTTP_GET, handleRoot);
  server.on("/save", HTTP_POST, handleSave);
  server.on("/api/status", HTTP_GET, handleStatus);
  server.on("/api/servo", HTTP_POST, handleServo);
  server.on("/api/servo-all", HTTP_POST, handleServoAll);
  server.on("/api/walk", HTTP_POST, handleWalk);
  server.on("/api/turn", HTTP_POST, handleTurn);
  server.on("/api/pose", HTTP_POST, handlePose);
  server.on("/api/stop", HTTP_POST, handleStop);
  server.begin();
}
void setup() {
  Serial.begin(115200); delay(500);
  pinMode(16, INPUT_PULLUP); pinMode(17, INPUT_PULLUP);
  Wire.begin(16, 17); Wire.setClock(100000);
  u8g2.setBusClock(100000); u8g2.setI2CAddress(0x78); u8g2.begin();
  u8g2.clearBuffer(); u8g2.setFont(u8g2_font_helvB14_tf); u8g2.drawStr(0, 15, "ROBOT S3");
  u8g2.setFont(u8g2_font_6x10_tf); u8g2.drawStr(0, 32, "fw0.4 gait"); u8g2.sendBuffer();
  for (int i = 0; i < 4; i++) { ledcAttach(servoPins[i], PWM_FREQ, PWM_RES); applyUs(i, 1500); }
  setupWiFiAndServer();
  Serial.printf("WiFi %s ip=%s\n", staMode ? "STA" : "AP", myIp.c_str());
  oledDraw(myIp, staMode ? "robot-s3.local" : "Setup: RobotS3-Setup");
}
void loop() {
  static unsigned long lastMs = 0;
  unsigned long now = millis();
  float dt = (now - lastMs) / 1000.0f; lastMs = now;
  if (dt < 0) dt = 0; if (dt > 0.1f) dt = 0.1f;
  server.handleClient();
  if (gait.active) gaitUpdate(dt);
  else if (poseAnim.active) poseUpdate(dt);
  else if (demoMode) {
    static float ph = 0.0f;
    ph += dt * (2.0f * PI / 2.4f);
    int hipOff = (int)(110.0f * sinf(ph));
    applyUs(0, 1500 + hipOff);
    applyUs(1, 1500 + hipOff);
    applyUs(2, 1500 - hipOff);
    applyUs(3, 1500 - hipOff);
  }
  if (now - lastOledMs >= 700) {
    lastOledMs = now;
    oledDraw(myIp, gait.active ? gaitStateStr() : (demoMode ? "IDLE lac dui nhe" : "API manual"));
  }
}
