// Test quet 4 servo MG90S bang LEDC phan cung tren ESP32-S3
// Dau noi: GPIO4=hong trai, GPIO5=hong phai, GPIO6=goi trai, GPIO7=goi phai
// Canh bao: chi cap xung vao header servo khi board goc da tat STM8 (da thao chip)
#include <Arduino.h>

const int servoPins[4] = {4, 5, 6, 7};
const int PWM_FREQ = 50;          // chuan servo 50Hz
const int PWM_RES = 14;           // 14-bit duty (0..16383)
const int MIN_US = 1000;          // 1ms
const int MAX_US = 2000;          // 2ms

int usToDuty(int us) {
  long duty = (long)us * 16384L / 20000L;  // 20ms chu ky
  if (duty < 0) duty = 0;
  if (duty > 16383) duty = 16383;
  return (int)duty;
}

void setServoUs(int idx, int us) {
  ledcWrite(servoPins[idx], usToDuty(us));
}

void setup() {
  Serial.begin(115200);
  delay(500);
  for (int i = 0; i < 4; i++) {
    ledcAttach(servoPins[i], PWM_FREQ, PWM_RES);
    setServoUs(i, 1500);  // ve vi tri giua
  }
  Serial.println("Servo test san sang: quet tat ca + tung con...\n");
}

void loop() {
  // Chenh 1: ca 4 con quet cung nhau (do sut ap rail servo o day)
  Serial.println("[1] Ca 4 servo quet cung nhau");
  for (int us = MIN_US; us <= MAX_US; us += 5) {
    for (int i = 0; i < 4; i++) setServoUs(i, us);
    delay(15);
  }
  for (int us = MAX_US; us >= MIN_US; us -= 5) {
    for (int i = 0; i < 4; i++) setServoUs(i, us);
    delay(15);
  }

  // Chenh 2: tung con moot, con lai giu giua (kiem tra dung chan dung servo)
  for (int idx = 0; idx < 4; idx++) {
    Serial.printf("[2] Servo %d (GPIO%d)\n", idx, servoPins[idx]);
    for (int us = MIN_US; us <= MAX_US; us += 10) { setServoUs(idx, us); delay(20); }
    for (int us = MAX_US; us >= MIN_US; us -= 10) { setServoUs(idx, us); delay(20); }
    setServoUs(idx, 1500);
    delay(300);
  }
}
