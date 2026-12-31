/*
  DO LOI DAY: tim day IN cua motor va day coi dang nam o chan nao (ESP32-C3 SuperMini).
  An toan: chi dung dien tro keo ben trong va muc dong nho nhat (~5 mA). KHONG phat am ra coi.
  De MPU nam YEN tren mat ban, sat module motor. MPU: SDA=6 SCL=7.
*/
#include <Arduino.h>
#include <Wire.h>
#include "HWCDC.h"
#include "driver/gpio.h"
#if ARDUINO_USB_CDC_ON_BOOT
#define OUT Serial
#else
HWCDC OUT;
#endif

const int PINS[] = {0, 1, 2, 3, 4, 5, 10, 20, 21};
const int N = sizeof(PINS) / sizeof(PINS[0]);
int loai[N];  // 0 trong, 1 co tai ve G, 2 dinh 3.3, 3 giong chan dieu khien transistor

void nghiTatCa(int kieu) { for (int p : PINS) pinMode(p, kieu); }

// Do rung = do lech chuan cua gia toc (mg)
float rung(int ms) {
  double s = 0, s2 = 0; int n = 0; uint32_t t = millis();
  while (millis() - t < (uint32_t)ms) {
    Wire.beginTransmission(0x68); Wire.write(0x3B);
    if (Wire.endTransmission(false) == 0 && Wire.requestFrom(0x68, 6) == 6) {
      float a[3];
      for (float &v : a) { uint8_t h = Wire.read(), l = Wire.read(); v = (int16_t)(h << 8 | l) / 16.384f; }
      float g = sqrtf(a[0]*a[0] + a[1]*a[1] + a[2]*a[2]);
      s += g; s2 += (double)g * g; n++;
    }
  }
  if (n < 20) return -1;
  double m = s / n;
  return sqrt(max(0.0, s2 / n - m * m));
}

void setup() {
  nghiTatCa(INPUT_PULLDOWN);
  OUT.begin(115200);
  Wire.begin(6, 7, 400000); Wire.setTimeOut(20);
  uint8_t cfg[3][2] = {{0x6B, 0x01}, {0x1C, 0x00}, {0x1A, 0x00}};
  for (auto &c : cfg) { Wire.beginTransmission(0x68); Wire.write(c[0]); Wire.write(c[1]); Wire.endTransmission(); }
  delay(3000);
}

void loop() {
  static int vong = 0;
  OUT.printf("\n===== DO LAN %d =====\n[A] Dien ap chan (keo len / keo xuong)\n", ++vong);
  for (int i = 0; i < N; i++) {
    int p = PINS[i];
    pinMode(p, INPUT_PULLUP); delay(20); int len = digitalRead(p);
    int mv = p <= 4 ? analogReadMilliVolts(p) : -1;
    pinMode(p, INPUT_PULLUP); delay(5);
    if (p <= 4) len = digitalRead(p);
    pinMode(p, INPUT_PULLDOWN); delay(20); int xuong = digitalRead(p);
    loai[i] = xuong ? 2 : !len ? 1 : 0;
    const char *t = loai[i] == 2 ? "<- DINH 3.3 (hoac co keo len ngoai)" : loai[i] == 1 ? "<- CO LINH KIEN noi ve G" : "trong";
    if (mv >= 0) OUT.printf("    chan %-2d: %d / %d  %4d mV  %s\n", p, len, xuong, mv, t);
    else OUT.printf("    chan %-2d: %d / %d           %s\n", p, len, xuong, t);
  }
  nghiTatCa(INPUT_PULLDOWN); delay(600);
  float nen = rung(700);
  OUT.printf("[B] Rung khi moi chan keo xuong: %.0f mg\n[C] Thu tung chan: THAP / CAO\n", nen);
  for (int i = 0; i < N; i++) {
    int p = PINS[i];
    if (p == 10) { OUT.println("    chan 10: bo qua (de danh cho coi)"); continue; }
    if (loai[i] == 2) { OUT.printf("    chan %-2d: bo qua (dinh 3.3)\n", p); continue; }
    digitalWrite(p, LOW); pinMode(p, OUTPUT); gpio_set_drive_capability((gpio_num_t)p, GPIO_DRIVE_CAP_0);
    delay(500); float a = rung(500);
    digitalWrite(p, HIGH); delay(400); float b = rung(500);
    digitalWrite(p, LOW); pinMode(p, INPUT_PULLDOWN);
    bool doi = max(a, b) > 2.5f * min(a, b) + 8;
    OUT.printf("    chan %-2d: %4.0f / %4.0f mg %s\n", p, a, b, doi ? (b > a ? "<== MOTOR O DAY (cao = rung)" : "<== MOTOR O DAY (thap = rung)") : "");
  }
  nghiTatCa(INPUT_PULLDOWN);
  OUT.println("[D] Nghi 6 giay");
  delay(6000);
}
