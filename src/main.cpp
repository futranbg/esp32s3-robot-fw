// Robot ESP32-S3 fw0.3
// Servo MG90S: GPIO4 hong-trai, GPIO5 hong-phai, GPIO6 goi-trai, GPIO7 goi-phai (LEDC 50Hz)
// OLED I2C: SDA=GPIO16 SCL=GPIO17 VCC=3V3 — Mac dinh SH1106 (man xanh 1.3"); neu man 0.96" SSD1306 doi dong OLED_IS_SH1106 thanh 0
// Pin do o GPIO1 (ADC1) qua cau chia 100k/33k tu pin 2S
// WiFi: chua co cau hinh -> SoftAP RobotS3-Setup de nhap SSID/pass (luu NVS); co cau hinh -> STA + mDNS robot-s3.local
// HTTP API: GET /api/status | POST /api/servo {"i":0,"us":1500} | POST /api/servo-all {"us":1500} | POST /api/stop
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
bool demoMode = true;
bool staMode = false;
int servoUs[4] = {1500, 1500, 1500, 1500};
unsigned long lastCmdMs = 0;
unsigned long lastOledMs = 0;
String myIp = "-";

int usToDuty(int us) {
  long duty = (long)us * 16384L / 20000L;
  if (duty < 0) duty = 0;
  if (duty > 16383) duty = 16383;
  return (int)duty;
}
void setServoUs(int idx, int us) {
  us = constrain(us, MIN_US, MAX_US);
  servoUs[idx] = us;
  ledcWrite(servoPins[idx], usToDuty(us));
}
float readBatteryV() {
  long sum = 0;
  for (int i = 0; i < 8; i++) { sum += analogRead(BAT_PIN); delay(2); }
  float raw = sum / 8.0f;
  return raw / 4095.0f * 3.3f * (133.0f / 33.0f);
}
bool extractInt(const String& json, const char* key, int& out) {
  String pat = String("\"") + key + "\"";
  int p = json.indexOf(pat);
  if (p < 0) return false;
  int c = json.indexOf(':', p + pat.length());
  if (c < 0) return false;
  out = json.substring(c + 1).toInt();
  return true;
}
void oledDraw(const String& line1, const String& line2) {
  u8g2.clearBuffer();
  u8g2.setFont(u8g2_font_helvB14_tf);
  u8g2.drawStr(0, 15, "ROBOT S3");
  u8g2.setFont(u8g2_font_6x10_tf);
  u8g2.drawStr(0, 32, line1.c_str());
  u8g2.drawStr(0, 45, line2.c_str());
  char buf[32];
  snprintf(buf, sizeof(buf), "Pin %.1fV", readBatteryV());
  u8g2.drawStr(0, 58, buf);
  u8g2.sendBuffer();
}
void handleRoot() {
  if (staMode) { server.send(200, "text/plain", "Robot S3 dang chay. API: /api/status"); return; }
  String html = "<html><body><h2>RobotS3 setup WiFi</h2><form method=POST action=/save>SSID: <input name=ssid><br>Pass: <input name=pass type=password><br><button>Luu va khoi dong lai</button></form></body></html>";
  server.send(200, "text/html", html);
}
void handleSave() {
  String ssid = server.arg("ssid");
  String pass = server.arg("pass");
  prefs.putString("ssid", ssid);
  prefs.putString("pass", pass);
  server.send(200, "text/plain", "Da luu. Dang khoi dong lai...");
  delay(800);
  ESP.restart();
}
void handleStatus() {
  char buf[256];
  snprintf(buf, sizeof(buf), "{\"ip\":\"%s\",\"sta\":%s,\"demo\":%s,\"servo\":[%d,%d,%d,%d],\"batV\":%.2f}",
           myIp.c_str(), staMode ? "true" : "false", demoMode ? "true" : "false",
           servoUs[0], servoUs[1], servoUs[2], servoUs[3], readBatteryV());
  server.send(200, "application/json", buf);
}
void handleServo() {
  String body = server.arg("plain");
  int i = 0, us = 1500;
  extractInt(body, "i", i);
  if (extractInt(body, "us", us)) {
    if (i >= 0 && i < 4) { setServoUs(i, us); demoMode = false; lastCmdMs = millis(); }
    server.send(200, "application/json", "{\"ok\":true}");
  } else server.send(400, "application/json", "{\"ok\":false}");
}
void handleServoAll() {
  String body = server.arg("plain");
  int us = 1500;
  if (extractInt(body, "us", us)) {
    for (int k = 0; k < 4; k++) setServoUs(k, us);
    demoMode = false; lastCmdMs = millis();
    server.send(200, "application/json", "{\"ok\":true}");
  } else server.send(400, "application/json", "{\"ok\":false}");
}
void handleStop() {
  for (int k = 0; k < 4; k++) setServoUs(k, 1500);
  demoMode = false; lastCmdMs = millis();
  server.send(200, "application/json", "{\"ok\":true,\"stop\":true}");
}
void setupWiFiAndServer() {
  prefs.begin("robotcfg", false);
  String ssid = prefs.getString("ssid", "");
  String pass = prefs.getString("pass", "");
  if (ssid.length() > 0) {
    WiFi.mode(WIFI_STA);
    WiFi.begin(ssid.c_str(), pass.c_str());
    unsigned long t0 = millis();
    while (WiFi.status() != WL_CONNECTED && millis() - t0 < 10000) delay(250);
    if (WiFi.status() == WL_CONNECTED) {
      staMode = true;
      myIp = WiFi.localIP().toString();
      MDNS.begin("robot-s3");
      MDNS.addService("http", "tcp", 80);
    }
  }
  if (!staMode) {
    WiFi.mode(WIFI_AP);
    WiFi.softAP("RobotS3-Setup");
    myIp = WiFi.softAPIP().toString();
  }
  server.on("/", HTTP_GET, handleRoot);
  server.on("/save", HTTP_POST, handleSave);
  server.on("/api/status", HTTP_GET, handleStatus);
  server.on("/api/servo", HTTP_POST, handleServo);
  server.on("/api/servo-all", HTTP_POST, handleServoAll);
  server.on("/api/stop", HTTP_POST, handleStop);
  server.begin();
}
void setup() {
  Serial.begin(115200);
  delay(500);
  pinMode(16, INPUT_PULLUP);
  pinMode(17, INPUT_PULLUP);
  Wire.begin(16, 17);
  Wire.setClock(100000);
  u8g2.setBusClock(100000);
  u8g2.setI2CAddress(0x78);
  u8g2.begin();
  u8g2.clearBuffer();
  u8g2.setFont(u8g2_font_helvB14_tf);
  u8g2.drawStr(0, 15, "ROBOT S3");
  u8g2.setFont(u8g2_font_6x10_tf);
  u8g2.drawStr(0, 32, "OLED OK");
  u8g2.sendBuffer();
  for (int i = 0; i < 4; i++) {
    ledcAttach(servoPins[i], PWM_FREQ, PWM_RES);
    setServoUs(i, 1500);
  }
  setupWiFiAndServer();
  Serial.printf("WiFi mode=%s ip=%s\n", staMode ? "STA" : "AP", myIp.c_str());
  oledDraw(myIp, staMode ? "robot-s3.local" : "Setup: RobotS3-Setup");
}
void loop() {
  server.handleClient();
  if (demoMode) {
    static int phase = 0;
    static unsigned long lastStep = 0;
    static int us = MIN_US;
    static int dir = 1;
    if (millis() - lastStep >= 15) {
      lastStep = millis();
      us += dir * 5;
      if (us >= MAX_US) { us = MAX_US; dir = -1; }
      if (us <= MIN_US) { us = MIN_US; dir = 1; phase++; }
      for (int k = 0; k < 4; k++) setServoUs(k, us);
    }
  } else if (millis() - lastCmdMs > 8000) {
    for (int k = 0; k < 4; k++) setServoUs(k, 1500);
    lastCmdMs = millis();
  }
  if (millis() - lastOledMs >= 700) {
    lastOledMs = millis();
    char l2[40];
    snprintf(l2, sizeof(l2), "%s us=%d", demoMode ? "DEMO" : "API", servoUs[0]);
    oledDraw(myIp, l2);
  }
}
