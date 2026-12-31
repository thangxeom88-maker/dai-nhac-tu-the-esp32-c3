/*
  TEST TUNG LINH KIEN cho bo deo nguc NhacTuThe (ESP32-C3 SuperMini, core esp32 3.x)
  Noi day giong nhac_tu_the.ino: MPU SDA=6 SCL=7 AD0=G | motor IN=3 | module coi IN=10 (test xung)
  Mo Serial Monitor (115200). May tu lap lai: ESP32 -> MPU6050 -> motor -> coi -> xem goc 15 giay.
  KHONG deo khi dang test.
*/
#include <Arduino.h>
#include <Wire.h>
#include "HWCDC.h"

#if ARDUINO_USB_CDC_ON_BOOT
#define OUT Serial
#else
HWCDC OUT;  // in ra cong USB ke ca khi quen bat "USB CDC On Boot"
#endif

const int P_SDA = 6, P_SCL = 7, P_MOT = 3, P_BUZ = 10, P_LED8 = 8;
int vong = 0;

bool wr(uint8_t a, uint8_t r, uint8_t v) {
  Wire.beginTransmission(a); Wire.write(r); Wire.write(v);
  return Wire.endTransmission() == 0;
}
bool rd(uint8_t a, uint8_t r, uint8_t *b, int n) {
  Wire.beginTransmission(a); Wire.write(r);
  if (Wire.endTransmission(false) != 0 || Wire.requestFrom((int)a, n) != n) return false;
  for (int i = 0; i < n; i++) b[i] = Wire.read();
  return true;
}
bool acc(uint8_t a, float &x, float &y, float &z) {
  uint8_t b[6];
  if (!rd(a, 0x3B, b, 6)) return false;
  x = (int16_t)(b[0] << 8 | b[1]) / 16384.0f;
  y = (int16_t)(b[2] << 8 | b[3]) / 16384.0f;
  z = (int16_t)(b[4] << 8 | b[5]) / 16384.0f;
  return true;
}

uint8_t testMpu() {
  OUT.println("\n[2] MPU6050");
  // Chan bi keo xuong 0 = cham G hoac MPU chua co nguon
  pinMode(P_SDA, INPUT_PULLUP); pinMode(P_SCL, INPUT_PULLUP); delay(5);
  int sda = digitalRead(P_SDA), scl = digitalRead(P_SCL);
  OUT.printf("    Muc day: SDA=%d SCL=%d (dung: 1 1)\n", sda, scl);
  if (!sda || !scl) { OUT.println("    LOI: day SDA/SCL bi cham G, hoac MPU chua co nguon 3.3"); return 0; }
  Wire.begin(P_SDA, P_SCL, 100000); Wire.setTimeOut(20);
  uint8_t found = 0;
  for (uint8_t a = 8; a < 0x78; a++) {
    Wire.beginTransmission(a);
    if (Wire.endTransmission() == 0) { OUT.printf("    Thay thiet bi 0x%02X\n", a); if (a == 0x68 || a == 0x69) found = a; }
  }
  if (!found) { OUT.println("    LOI: khong thay MPU. Kiem VCC, GND, doi cho SDA/SCL, moi han"); Wire.end(); return 0; }
  if (found == 0x69) OUT.println("    CANH BAO: AD0 dang o muc cao. Noi AD0 vao G");
  uint8_t who = 0; rd(found, 0x75, &who, 1);
  OUT.printf("    Ma chip 0x%02X %s\n", who, who == 0x68 ? "(MPU6050)" : "(chip tuong tu, xem so do ben duoi)");
  wr(found, 0x6B, 0x01); wr(found, 0x1C, 0x00); wr(found, 0x1A, 0x04); delay(150);
  float sx = 0, sy = 0, sz = 0, mn = 9, mx = 0; int n = 0;
  for (int i = 0; i < 100; i++) {
    float x, y, z;
    if (acc(found, x, y, z)) { float g = sqrtf(x*x + y*y + z*z); sx += x; sy += y; sz += z; mn = min(mn, g); mx = max(mx, g); n++; }
    delay(5);
  }
  if (n < 95) { OUT.printf("    LOI: chi doc duoc %d/100 lan, day long hoac han kem\n", n); return 0; }
  float g = sqrtf(sx*sx + sy*sy + sz*sz) / n;
  OUT.printf("    Trong luc %.2f g (dung: 0.90-1.10), dao dong %.3f\n", g, mx - mn);
  bool ok = g > 0.90f && g < 1.10f;
  OUT.println(ok ? "    => MPU DAT" : "    => MPU CHUA DAT: de yen roi doi vong sau");
  return ok && found == 0x68 ? found : 0;
}

void testMotor(uint8_t mpu) {
  OUT.println("\n[3] MOTOR: rung 3 lan, moi lan 0.6 giay");
  // Neu MPU dat gan/chung mat ban voi motor thi do duoc do rung
  auto lac = [&]() {
    float mn = 9, mx = 0, x, y, z; int n = 0;
    uint32_t t = millis();
    while (millis() - t < 500) { if (acc(mpu, x, y, z)) { float g = sqrtf(x*x + y*y + z*z); mn = min(mn, g); mx = max(mx, g); n++; } delay(3); }
    return n ? mx - mn : -1.0f;
  };
  if (mpu) wr(mpu, 0x1A, 0x00);
  float nghi = mpu ? lac() : -1, rung = 0;
  for (int i = 0; i < 3; i++) {
    analogWrite(P_MOT, 180); delay(100);
    if (mpu) rung = max(rung, lac()); else delay(500);
    analogWrite(P_MOT, 0); delay(500);
  }
  if (mpu) {
    wr(mpu, 0x1A, 0x04);
    OUT.printf("    MPU do: luc nghi %.3f g, luc rung %.3f g\n", nghi, rung);
    OUT.println(rung > nghi * 2 + 0.02f ? "    => MOTOR CO RUNG (cam bien nhan thay)"
                                        : "    => Cam bien khong nhan thay rung: hay so tay vao motor");
  } else OUT.println("    => So tay vao motor: co rung la DAT");
}

void testCoi() {
  OUT.println("\n[4] COI: 3 tieng bip, nho den vua");
  int muc[3] = {20, 60, 128};
  for (int d : muc) { ledcWrite(P_BUZ, d); delay(200); ledcWrite(P_BUZ, 0); delay(400); }
  OUT.println("    => Nghe 3 bip la DAT. Chi 'tach' rat nho: dao chan coi, kiem tro 220");
}

void setup() {
  pinMode(P_MOT, OUTPUT); digitalWrite(P_MOT, LOW);
  pinMode(P_LED8, OUTPUT);
  OUT.begin(115200);
  analogWrite(P_MOT, 0);
  ledcAttachChannel(P_BUZ, 1500, 10, 2); ledcWrite(P_BUZ, 0);
  delay(3000);
}

void loop() {
  OUT.printf("\n========== VONG %d ==========\n", ++vong);
  OUT.printf("[1] ESP32: %s, %lu MHz, flash %lu MB, chay %lu giay\n", ESP.getChipModel(),
             (unsigned long)ESP.getCpuFreqMHz(), (unsigned long)(ESP.getFlashChipSize() >> 20), millis() / 1000UL);
  esp_reset_reason_t r = esp_reset_reason();
  OUT.println(r == ESP_RST_BROWNOUT ? "    CANH BAO: vua sut nguon. Kiem motor, cap USB" : "    => ESP32 DAT");
  uint8_t mpu = testMpu();
  testMotor(mpu);
  testCoi();
  OUT.println("\n[5] XEM GOC 15 giay: Y chi len, chip quay ra ngoai, nghieng thu");
  for (int i = 0; i < 30; i++) {
    digitalWrite(P_LED8, i & 1);
    float x, y, z;
    if (mpu && acc(mpu, x, y, z))
      OUT.printf("    nghieng phai %+4.0f do | truoc-sau %+4.0f do\n", atan2f(x, y) * 57.3f, atan2f(-z, y) * 57.3f);
    delay(500);
  }
  if (mpu) Wire.end();
}
