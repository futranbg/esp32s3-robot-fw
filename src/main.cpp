// Robot ESP32-S3: quet 4 servo MG90S (LEDC) + hien thi OLED I2C SSD1306
// Servo: GPIO4 hong trai, GPIO5 hong phai, GPIO6 goi trai, GPIO7 goi phai
// OLED: SDA=GPIO16, SCL=GPIO17, VCC=3V3, dia chi 0x3C (du phong 0x3D)
#include <Arduino.h>
#include <Wire.h>
#include <Adafruit_GFX.h>
#include <Adafruit_SSD1306.h>

const int servoPins[4] = {4, 5, 6, 7};
const int PWM_FREQ = 50;
const int PWM_RES = 14;
const int MIN_US = 1000;
const int MAX_US = 2000;

Adafruit_SSD1306 display(128, 64, &Wire, -1);
bool oledOk = false;

int usToDuty(int us) {
  long duty = (long)us * 16384L / 20000L;
  if (duty < 0) duty = 0;
  if (duty > 16383) duty = 16383;
  return (int)duty;
}
void setServoUs(int idx, int us) { ledcWrite(servoPins[idx], usToDuty(us)); }

void oledInit() {
  Wire.begin(16, 17);
  if (display.begin(SSD1306_SWITCHCAPVCC, 0x3C) || display.begin(SSD1306_SWITCHCAPVCC, 0x3D)) {
    oledOk = true;
    display.clearDisplay();
    display.setTextColor(SSD1306_WHITE);
    display.setTextSize(2);
    display.setCursor(0, 0);
    display.println("ROBOT S3");
    display.setTextSize(1);
    display.setCursor(0, 26);
    display.println("OLED OK - Servo start");
    display.display();
  }
}

void oledStatus(const char *line, int us) {
  if (!oledOk) return;
  display.clearDisplay();
  display.setTextColor(SSD1306_WHITE);
  display.setTextSize(2);
  display.setCursor(0, 0);
  display.println("ROBOT S3");
  display.setTextSize(1);
  display.setCursor(0, 26);
  display.printf("%s\n", line);
  display.printf("Pulse: %d us\n", us);
  display.println("GPIO 4-7 | OLED 16/17");
  display.display();
}

void setup() {
  Serial.begin(115200);
  delay(500);
  oledInit();
  for (int i = 0; i < 4; i++) {
    ledcAttach(servoPins[i], PWM_FREQ, PWM_RES);
    setServoUs(i, 1500);
  }
  Serial.println("Servo+OLED test san sang");
  oledStatus("Ready", 1500);
}

void loop() {
  Serial.println("[1] Ca 4 servo quet cung nhau");
  for (int us = MIN_US; us <= MAX_US; us += 5) {
    for (int i = 0; i < 4; i++) setServoUs(i, us);
    if ((us % 100) == 0) oledStatus("Sweep ALL", us);
    delay(15);
  }
  for (int us = MAX_US; us >= MIN_US; us -= 5) {
    for (int i = 0; i < 4; i++) setServoUs(i, us);
    if ((us % 100) == 0) oledStatus("Sweep ALL", us);
    delay(15);
  }
  for (int idx = 0; idx < 4; idx++) {
    Serial.printf("[2] Servo %d (GPIO%d)\n", idx, servoPins[idx]);
    char buf[24];
    snprintf(buf, sizeof(buf), "Servo %d GPIO%d", idx, servoPins[idx]);
    for (int us = MIN_US; us <= MAX_US; us += 10) {
      setServoUs(idx, us);
      if ((us % 200) == 0) oledStatus(buf, us);
      delay(20);
    }
    for (int us = MAX_US; us >= MIN_US; us -= 10) {
      setServoUs(idx, us);
      if ((us % 200) == 0) oledStatus(buf, us);
      delay(20);
    }
    setServoUs(idx, 1500);
    oledStatus(buf, 1500);
    delay(300);
  }
}
