/*
  NHAC TU THE - thiet bi deo GIUA NGUC nhac nghieng than (ban thu, KHONG phai thiet bi y te)
  Bo mach : ESP32-C3 SuperMini, Arduino core "esp32" cua Espressif, ban 3.x. Khong can thu vien ngoai.

  NOI DAY
    GPIO6  SDA, GPIO7 SCL, 3V3, GND -> MPU6050 (GY-521), AD0 -> GND (dia chi 0x68)
    GPIO3  -> chan IN cua module motor 3 chan (VCC -> 3V3, GND -> GND), ben PHAI dai nguc, cach cam bien tren 8 cm
    GPIO10 -> chan I/O (S, IN) cua module coi 3 chan (VCC -> 3V3, GND -> GND). Khong can tro.
    OLED 0.91 inch I2C (dia chi 0x3C): SDA -> 6, SCL -> 7 (chung voi MPU), VCC -> 3V3, GND -> GND
    (tuy chon) GPIO5 -> nut nhan -> GND ; GPIO1 -> 330 ohm -> LED xanh -> GND
    NGUON: thu tren ban bang USB, rut pin truoc khi cam USB. Xem README.

  HUONG GAN CAM BIEN: giua nguc, tren xuong uc, mui ten Y in tren mach chi LEN TREN, mat co chip quay
  RA NGOAI (khi do mui ten X chi ve ben TRAI cua nguoi benh).
  Quy uoc: goc DUONG = than nghieng ve ben PHAI cua nguoi benh.
  May do THAN tren, khong biet dau va co dang lech ra sao.
  KHONG deo neu co may tao nhip tim hoac may cay trong nguc: motor va coi co nam cham.

  DUNG: bat may -> dien thoai vao Wi-Fi "NhacTuThe" -> mo http://192.168.4.1 (cap nhat truc tiep bang WebSocket)
        Can mat phang, nguong, cai dat va 20 buoi gan nhat duoc nho khi tat nguon.
        Tu the chuan da luu la mac dinh: bat may, than khop ban goc trong 4 do suot 3 giay thi tu canh; khac hon thi phai xac nhan dai nguc.
  NHAC: lech khoi tu the chuan da luu (mac dinh moi huong) qua nguong 3 giay -> rung ; coi xen giua cac nhip rung (chinh duoc tren web).
        Ve toi dich thi ca hai ngung ngay. Toi da 8 giay moi lan, roi nghi 10 giay (tu canh) / 20 giay (buoi tap).
        Tu dung: 3 lan lien khong sua duoc, het gio, mat cam bien, than lech tren 50 do so voi vi tri chuan (keu coi 10 giay).
  NUT : giu 1,5 giay = can chinh / xac nhan dai nguc ; bam ngan = bat dau / dung
*/

// ===================== PHAN TINH TOAN (kiem thu duoc tren may tinh) =====================
#include <math.h>
#include <stdint.h>

struct Vec { float x, y, z; };

// Uoc luong huong "len tren" trong he truc cam bien, ket hop gia toc ke va con quay.
struct Tilt {
  Vec u{0, 1, 0};
  bool init = false;
  Vec b{0, 0, 0};           // sai so con quay, tu tim lien tuc nho so voi trong luc
  float tb = 0;             // da bu duoc bao lau (giay)
  bool san() const { return init && tb > 8; }

  static bool norm(Vec &v) {
    float n = sqrtf(v.x * v.x + v.y * v.y + v.z * v.z);
    if (!(n > 1e-6f)) return false;
    v.x /= n; v.y /= n; v.z /= n;
    return true;
  }
  // a: g ; w: rad/s ; useAcc=false khi motor dang rung (rung lam nhieu gia toc ke)
  void update(Vec a, Vec w, float dt, bool useAcc) {
    float n = sqrtf(a.x * a.x + a.y * a.y + a.z * a.z);
    bool ok = useAcc && n > 0.85f && n < 1.15f;
    if (!init) {
      if (!ok) return;
      u = a; init = norm(u);
      return;
    }
    w.x -= b.x; w.y -= b.y; w.z -= b.z;
    // du/dt = -w x u
    Vec d{-(w.y * u.z - w.z * u.y), -(w.z * u.x - w.x * u.z), -(w.x * u.y - w.y * u.x)};
    u.x += d.x * dt; u.y += d.y * dt; u.z += d.z * dt;
    if (ok) {
      Vec g{a.x / n, a.y / n, a.z / n};
      float kb = dt / (0.7f * (tb < 10 ? 3.0f : 15.0f));   // 10 giay dau bu nhanh, sau do bu cham
      b.x = fmaxf(-0.35f, fminf(0.35f, b.x + kb * (u.y * g.z - u.z * g.y)));
      b.y = fmaxf(-0.35f, fminf(0.35f, b.y + kb * (u.z * g.x - u.x * g.z)));
      b.z = fmaxf(-0.35f, fminf(0.35f, b.z + kb * (u.x * g.y - u.y * g.x)));
      tb += dt;
      float k = dt / (0.7f + dt);
      u.x += k * (a.x / n - u.x); u.y += k * (a.y / n - u.y); u.z += k * (a.z / n - u.z);
    }
    if (!norm(u)) init = false;
  }
  float right() const { return atan2f(u.x, u.y) * 57.29578f; }  // + nghieng phai
  float fwd() const { return atan2f(-u.z, u.y) * 57.29578f; }   // + gap truoc, - ngua sau
};

// Can mat phang: xoay he truc cam bien sao cho huong 'len' do duoc trung voi truc Y.
struct CanBang {
  float m[9] = {1, 0, 0, 0, 1, 0, 0, 0, 1};
  bool dat(Vec u) {              // false neu lech qua 15 do: lap sai huong hoac tuong nghieng
    if (!Tilt::norm(u) || u.y < 0.966f) return false;
    // xoay ngan nhat dua u ve (0,1,0): v = u x y = (-u.z, 0, u.x), c = u.y
    float vx = -u.z, vz = u.x, k = 1.0f / (1.0f + u.y);
    float t[9] = {1 - vz * vz * k, -vz, vx * vz * k,
                  vz, 1 - (vx * vx + vz * vz) * k, -vx,
                  vx * vz * k, vx, 1 - vx * vx * k};
    for (int i = 0; i < 9; i++) m[i] = t[i];
    return true;
  }
  Vec nguoc(Vec a) const {     // tra ve he truc goc cua cam bien
    return Vec{m[0] * a.x + m[3] * a.y + m[6] * a.z, m[1] * a.x + m[4] * a.y + m[7] * a.z, m[2] * a.x + m[5] * a.y + m[8] * a.z};
  }
  Vec xoay(Vec a) const {
    return Vec{m[0] * a.x + m[1] * a.y + m[2] * a.z, m[3] * a.x + m[4] * a.y + m[5] * a.z, m[6] * a.x + m[7] * a.y + m[8] * a.z};
  }
};

// Goc (do) giua hai huong 'len': do lech tong the so voi tu the chuan, moi huong.
inline float gocGiua(Vec a, Vec b) {
  float cx = a.y * b.z - a.z * b.y, cy = a.z * b.x - a.x * b.z, cz = a.x * b.y - a.y * b.x;
  return atan2f(sqrtf(cx * cx + cy * cy + cz * cz), a.x * b.x + a.y * b.y + a.z * b.z) * 57.29578f;
}

// Tu dat nguong tu hai tu the do duoc tren chinh nguoi benh.
struct Channel {
  static constexpr float MIN_RANGE = 6.0f;  // khoang chinh toi thieu de nhac co y nghia
  float best = 0, usual = 0;                // goc tuyet doi (do)
  bool hasBest = false, hasUsual = false, enabled = false;
  float on = 8, off = 4;                    // nguong tinh tu vi tri chuan; 8 do la muc tam cho than
  uint8_t src = 0;                          // 0 tam, 1 do duoc, 2 dat tay

  bool propose() {
    enabled = false;
    if (!hasBest || !hasUsual) return false;
    float r = usual - best;
    if (r < MIN_RANGE) { enabled = true; return false; }   // giu nguong cu, khong tat nhac
    off = fmaxf(2.0f, 0.25f * r);
    on = fmaxf(off + 2.0f, 0.55f * r);
    enabled = true; src = 1;
    return true;
  }
  float dev(float angle) const { return angle - best; }
};

struct Coach {
  // tham so
  float delayS = 2.0f;      // lech lien tuc bao lau moi rung
  float maxCueS = 8.0f;     // rung toi da moi lan
  float restS = 20.0f;      // nghi sau khi rung het co ma chua sua duoc
  float successS = 5.0f;    // sua duoc trong khoang nay tinh la "tu sua"
  bool vibrate = true;      // tat ca rung lan coi = chi do (de so sanh)
  bool sound = true;
  float soundAfterS = 0.0f; // rung bao lau ma chua sua thi them coi
  // trang thai
  bool cue = false;
  float over = 0, cueT = 0, restT = 0;
  // so lieu buoi tap
  float totalS = 0, goodS = 0;
  uint16_t cues = 0, fixed = 0, missed = 0;
  uint8_t lienTiep = 0;     // so lan lien tiep khong sua duoc; 3 lan thi dung buoi tap

  void reset() {
    cue = false; over = cueT = restT = totalS = goodS = 0;
    cues = fixed = missed = 0; lienTiep = 0;
  }
  void step(float dt, const Channel &c, float d, bool cuDongNhanh = false) {
    totalS += dt;
    bool isOver = c.enabled && d > c.on;
    if (!isOver) goodS += dt;
    if (cue) {
      cueT += dt;
      if (d < c.off) {                  // ve toi dich: rung ngung ngay
        if (cueT <= successS) fixed++;
        lienTiep = 0;
        cue = false; over = 0;
      } else if (cueT >= maxCueS) {     // khong ep: ngung, cho nghi, bao nguoi ho tro
        missed++; lienTiep++;
        cue = false; restT = restS; over = 0;
      }
      return;
    }
    if (restT > 0) { restT -= dt; over = 0; return; }
    if (isOver && cuDongNhanh) return;  // dang quay dau/cu dong nhanh: tam chua tinh la lech
    over = isOver ? over + dt : 0;
    if (over >= delayS) { cue = true; cueT = 0; cues++; }
  }
  // Nhip rung 0,5 s bat / 0,3 s tat
  bool motorOn() const { return vibrate && cue && fmodf(cueT, 0.8f) < 0.5f; }
  // Bip 0,22 s xen giua hai nhip rung. Neu tat rung thi coi keu ngay.
  bool beepOn() const {
    if (!sound || !cue || cueT < (vibrate ? soundAfterS : 0.0f)) return false;
    float p = fmodf(cueT, 0.8f);
    return p >= 0.54f && p < 0.76f;
  }
};

// Than nghieng tren 50 do so voi vi tri chuan lien tuc 1,5 giay: co the nga hoac tuot dai
struct KhanCap {
  float t = 0;
  bool step(float dt, float goc) {
    t = goc > 50 ? t + dt : 0;
    return t >= 1.5f;
  }
};

// Canh tu dong: chi bat dau khi dau da o gan tu the chuan lien tuc 3 giay (da deo dung cho).
struct ChoDeo {
  float t = 0;
  bool step(float dt, bool dungTuThe) {
    t = dungTuThe ? t + dt : 0;
    if (t < 3) return false;
    t = 0;
    return true;
  }
};

// Can chinh tu the: dem nguoc, roi do nhieu lan 2 giay. Chi dat khi dau yen moi huong va cac lan do khop nhau.
struct CanChinh {
  static constexpr float YEN = 3.0f, KHOP = 3.0f, CUA = 2.0f, HAN = 45.0f;
  static constexpr uint8_t NGHI = 0, DEM = 1, DO = 2, XONG = 3, HONG = 4;
  uint8_t tt = NGHI, soLan = 3, dat = 0, lyDo = 0;   // lyDo: 1 dau dong, 2 cac lan khong khop, 3 cam bien sai chieu
  float t = 0, tDo = 0, tCua = 0, tDong = 9;
  Vec k[3], u0{0, 1, 0}, tong{0, 0, 0}, kq{0, 1, 0};

  void batDau(int lan, float dem) { tt = DEM; soLan = lan; dat = lyDo = 0; t = dem; tDo = tCua = 0; tDong = 9; }
  void moCua(Vec u) { u0 = u; tong = Vec{0, 0, 0}; tCua = 0; }
  bool dangDong() const { return tDong < 0.7f; }
  void step(float dt, Vec u) {
    if (tt == DEM) { t -= dt; if (t <= 0) { tt = DO; moCua(u); } return; }
    if (tt != DO) return;
    tDo += dt; tCua += dt; tDong += dt;
    if (gocGiua(u, u0) > YEN) { tDong = 0; lyDo = 1; moCua(u); }
    tong.x += u.x; tong.y += u.y; tong.z += u.z;
    if (tCua >= CUA) {
      Vec v = tong; Tilt::norm(v);
      if (gocGiua(v, Vec{0, 1, 0}) > 45) { tt = HONG; lyDo = 3; return; }
      bool khop = true;
      for (int i = 0; i < dat; i++) khop = khop && gocGiua(v, k[i]) <= KHOP;
      if (!khop) { dat = 0; lyDo = 2; }             // bat dau dem lai tu lan nay
      k[dat++] = v;
      if (dat >= soLan) {
        kq = Vec{0, 0, 0};
        for (int i = 0; i < dat; i++) { kq.x += k[i].x; kq.y += k[i].y; kq.z += k[i].z; }
        Tilt::norm(kq); tt = XONG; return;
      }
      moCua(u);
    }
    if (tDo > HAN) tt = HONG;
  }
};

// ----- Man hinh OLED 0.91" 128x32 (SSD1306) -----
const uint8_t SO[11][68] = {
{0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,192,224,240,240,120,56,56,56,120,248,240,224,192,0,0,0,255,255,255,255,0,0,0,0,0,0,0,255,255,255,255,0,0,0,3,7,15,31,30,28,28,28,30,15,15,7,3,0,0},
{0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,112,112,56,56,248,248,248,248,0,0,0,0,0,0,0,0,0,0,0,0,0,255,255,255,255,0,0,0,0,0,0,0,0,0,28,28,28,28,31,31,31,31,28,28,28,28,0,0},
{0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,240,112,120,56,56,56,56,56,120,240,240,224,192,0,0,0,0,0,0,0,128,192,224,224,240,248,127,127,31,15,0,0,0,0,28,30,31,31,31,31,31,29,28,28,28,28,28,0,0},
{0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,112,112,56,56,56,56,56,56,120,248,240,240,192,0,0,0,0,0,0,56,56,56,56,56,56,124,255,255,231,195,0,0,0,14,14,28,28,28,28,28,28,28,30,15,15,7,3,0},
{0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,128,192,240,248,120,248,248,248,248,0,0,0,0,224,248,252,255,207,199,195,192,192,255,255,255,255,192,192,192,0,1,1,1,1,1,1,1,1,1,31,31,31,31,1,1,1},
{0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,248,248,248,248,56,56,56,56,56,56,56,56,0,0,0,0,0,15,15,7,7,7,7,7,15,31,254,254,252,240,0,0,0,14,14,28,28,28,28,28,28,30,31,15,15,7,1,0},
{0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,128,224,224,240,112,56,56,56,56,56,56,120,112,0,0,0,254,255,255,255,28,14,14,14,14,14,30,252,252,248,240,0,0,0,3,7,15,14,28,28,28,28,28,30,15,15,7,1,0},
{0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,56,56,56,56,56,56,56,56,56,248,248,248,248,120,0,0,0,0,0,0,0,0,192,240,252,255,127,31,7,1,0,0,0,0,0,0,0,28,31,31,31,7,1,0,0,0,0,0,0},
{0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,192,240,240,248,120,56,56,56,56,56,120,248,240,240,224,0,0,195,247,247,255,62,28,28,28,28,28,62,255,247,247,193,0,0,3,7,15,15,30,28,28,28,28,28,30,15,15,7,3,0},
{0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,128,224,240,240,120,56,56,56,56,56,112,240,224,192,0,0,0,15,31,63,63,120,112,112,112,112,112,56,255,255,255,127,0,0,0,14,28,28,28,28,28,28,30,30,15,15,7,1,0,0},
{0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,240,240,240,240,240,240,240,240,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0}};
const uint8_t CHU[10][280] = {
{0,240,240,0,0,0,0,0,0,128,208,94,74,92,214,128,0,0,216,216,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,31,31,16,16,16,16,16,0,15,31,16,16,16,31,15,0,0,31,31,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,128,192,64,64,128,0,0,0,128,68,84,76,192,128,0,192,192,128,64,64,192,128,192,64,64,192,128,0,0,0,0,0,0,0,248,248,128,64,64,192,128,0,0,216,216,0,0,0,144,216,72,88,212,6,2,0,192,192,128,64,64,192,128,0,0,0,0,0,0,7,15,24,16,16,8,0,0,12,30,18,18,18,31,31,0,31,31,0,0,0,31,31,0,0,0,31,31,0,0,0,0,0,0,0,31,31,8,16,16,24,15,7,0,31,31,0,0,7,15,26,18,18,19,11,0,0,31,31,0,0,0,31,31,0,0,0,0,0},
{0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,192,224,48,16,16,16,16,48,0,0,0,216,216,0,0,192,216,8,16,24,192,192,224,0,0,0,0,0,192,192,0,0,0,0,192,192,0,0,144,216,72,88,208,0,0,0,192,192,128,64,64,192,128,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,7,15,24,16,16,16,17,31,31,0,0,31,31,0,0,15,31,16,16,8,31,31,0,0,0,0,0,0,0,131,143,252,120,15,3,0,0,7,15,26,18,18,19,11,0,0,31,31,0,0,0,31,31,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0},
{0,240,240,112,192,128,0,0,240,240,0,0,0,128,192,64,64,128,192,192,0,128,208,88,72,90,214,132,0,0,216,216,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,31,31,0,0,3,6,28,31,31,0,0,7,79,152,144,144,200,127,63,0,15,31,16,16,16,31,15,0,0,31,31,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,64,240,240,64,64,0,0,192,192,0,0,0,192,192,224,0,0,0,0,0,0,192,192,128,64,64,192,128,0,0,248,248,128,64,64,192,128,0,0,0,216,216,0,0,0,144,216,72,88,208,0,0,0,192,192,128,64,64,192,128,0,0,0,0,0,0,0,0,0,0,0,31,31,16,16,0,0,15,31,16,208,200,31,31,0,0,0,0,0,0,0,31,31,0,0,0,31,31,0,0,31,31,0,0,0,31,31,0,0,0,31,31,0,0,7,15,26,18,18,19,11,0,0,31,31,0,0,0,31,31,0,0,0,0,0,0,0,0,0,0},
{0,192,224,48,16,16,16,16,48,0,0,248,248,128,64,64,192,128,0,0,192,192,0,0,0,192,192,224,0,0,128,64,64,64,192,128,0,0,0,0,0,0,248,248,0,0,0,192,192,0,0,0,192,192,224,0,192,192,0,0,0,192,192,0,0,0,0,0,0,0,0,7,15,24,16,16,16,16,24,0,0,31,31,0,0,0,31,31,0,0,15,31,16,16,8,31,31,0,0,12,30,18,18,18,31,31,0,0,0,0,0,0,31,31,0,0,0,15,31,16,16,8,31,31,0,0,15,31,16,16,8,31,31,0,0,0,0,0,0,0,64,240,240,64,64,0,0,192,192,0,0,0,192,192,224,0,0,0,0,0,64,240,240,64,64,0,0,248,248,128,64,64,192,128,0,0,0,144,216,72,88,212,6,2,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,31,31,16,16,0,0,15,31,16,16,8,31,31,0,0,0,0,0,0,0,31,31,16,16,0,0,31,31,0,0,0,31,31,0,0,7,15,26,18,18,19,11,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0},
{0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,224,240,144,144,16,48,0,0,0,0,128,78,82,84,206,128,0,0,192,192,128,64,64,192,128,0,0,0,0,0,0,0,128,192,64,64,64,128,0,0,0,128,72,88,80,192,128,0,192,192,128,64,64,192,128,0,0,0,0,128,192,64,64,128,192,192,0,0,0,0,24,17,17,17,19,31,14,0,0,12,30,18,18,18,31,31,0,0,31,31,0,0,0,31,31,0,0,0,0,0,0,0,9,19,18,18,30,12,0,0,12,30,18,18,18,31,31,0,31,31,0,0,0,31,31,0,0,0,7,79,152,144,144,200,127,63,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0},
{0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,16,16,16,240,240,16,16,16,0,0,128,208,88,72,88,212,134,2,64,240,240,64,64,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,31,31,0,0,0,0,0,15,31,16,16,16,31,15,0,0,31,31,16,16,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0},
{0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,240,240,16,16,16,48,224,192,0,0,0,128,64,64,64,192,128,0,192,192,192,64,64,192,128,0,0,128,192,192,64,192,192,192,0,0,0,0,0,248,248,0,0,0,0,144,200,72,80,192,0,0,0,128,192,64,64,128,0,248,248,192,64,64,192,128,0,0,0,1,31,31,17,16,16,24,15,7,0,0,12,30,18,18,18,31,31,0,31,31,0,0,0,31,31,0,0,15,95,144,144,152,255,127,0,0,0,0,0,31,31,0,0,0,7,15,218,210,18,19,11,0,7,15,24,16,16,8,0,31,31,0,0,0,31,31,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0},
{0,224,240,144,144,16,48,0,0,0,192,192,4,20,12,192,192,224,0,0,0,128,64,64,64,192,128,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,24,17,17,17,19,31,14,0,0,15,31,16,16,8,31,31,0,0,0,12,30,18,18,18,31,31,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,64,240,240,64,64,0,0,192,192,0,0,0,192,192,224,0,0,0,0,0,64,240,240,64,64,0,0,248,248,128,64,64,192,128,0,0,0,144,216,72,88,212,6,2,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,31,31,16,16,0,0,15,31,16,16,8,31,31,0,0,0,0,0,0,0,31,31,16,16,0,0,31,31,0,0,0,31,31,0,0,7,15,26,18,18,19,11,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0},
{0,240,240,112,192,128,0,0,240,240,0,0,0,128,192,64,64,128,192,192,0,248,248,128,64,64,192,128,0,4,212,204,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,31,31,0,0,3,6,28,31,31,0,0,7,79,152,144,144,200,127,63,0,31,31,0,0,0,31,31,0,0,31,31,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,192,192,128,64,64,192,128,192,64,64,192,128,0,0,128,208,88,72,88,208,128,64,240,240,64,64,0,0,0,0,0,0,0,248,248,0,0,0,0,128,80,88,72,192,128,64,240,240,64,64,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,31,31,0,0,0,31,31,0,0,0,31,31,0,0,15,31,16,208,208,31,15,0,31,31,16,16,0,0,0,0,0,0,0,31,31,0,0,0,12,30,18,18,18,31,31,0,31,31,16,16,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0},
{0,240,240,0,128,192,96,48,16,0,0,216,216,0,0,0,0,144,216,72,90,218,6,0,192,192,128,64,64,192,128,192,64,64,192,128,0,0,0,0,0,64,240,240,64,64,0,0,0,192,192,128,64,64,0,0,128,64,64,64,192,128,0,0,0,0,0,0,0,0,0,31,31,1,3,6,12,24,16,0,0,31,31,0,0,0,7,15,26,18,18,19,11,0,31,31,0,0,0,31,31,0,0,0,31,31,0,0,0,0,0,0,31,31,16,16,0,0,0,31,31,0,0,0,0,12,30,18,18,18,31,31,0,0,0,0,0,0,0,0,0,248,248,128,64,64,192,128,0,0,0,128,72,88,80,192,128,0,0,0,0,0,0,0,192,192,128,64,64,192,128,0,0,0,128,192,64,64,128,192,192,0,0,128,64,64,64,192,128,0,192,192,0,0,0,0,192,192,0,0,0,0,0,0,0,0,0,0,0,0,0,31,31,8,16,16,24,15,7,0,12,30,18,18,18,31,31,0,0,0,0,0,0,0,31,31,0,0,0,31,31,0,0,7,79,152,144,144,200,127,63,0,12,30,18,18,18,31,31,0,0,131,143,252,120,15,3,0,0,0,0,0,0,0,0,0,0,0,0,0}};
enum Man : uint8_t { M_LOI, M_GIU, M_NGOI, M_CHUA, M_SAN, M_TOT, M_LECH, M_SUA, M_NGHI, M_KHAN };
uint8_t oledBuf[512];

void oledDan(const uint8_t *src, int w, int x0) {
  for (int pg = 0; pg < 4; pg++)
    for (int x = 0; x < w; x++)
      if (x0 + x >= 0 && x0 + x < 128) oledBuf[pg * 128 + x0 + x] |= src[pg * w + x];
}
// so: goc (do) hoac so giay con lai; coDo: ve them dau do
void oledVe(int m, int so, bool coSo, bool coDo) {
  for (uint8_t &b : oledBuf) b = 0;
  oledDan(CHU[m], 70, 58);
  if (!coSo) { oledDan(SO[10], 17, 8); oledDan(SO[10], 17, 27); return; }
  so = so > 99 ? 99 : so < -99 ? -99 : so;
  int a = so < 0 ? -so : so, x = 0;
  if (so < 0) { oledDan(SO[10], 17, -2); x = 14; }
  else if (a < 10) x = 17;
  else x = 6;
  if (a >= 10) { oledDan(SO[a / 10], 17, x); x += 17; }
  oledDan(SO[a % 10], 17, x); x += 18;
  if (coDo) { const uint8_t d[4] = {0x3C, 0x24, 0x24, 0x3C}; for (int i = 0; i < 4; i++) oledBuf[x + i] |= d[i] << 1; }
}

// ===================== PHAN CUNG =====================
#ifndef HOST_TEST
#include <Arduino.h>
#include <Wire.h>
#include <WiFi.h>
#include <Preferences.h>
#include <esp_http_server.h>
#include <atomic>

const char *AP_SSID = "NhacTuThe";
#include "wifi_local.h"

const int P_SDA = 6, P_SCL = 7, P_MOT = 3, P_BUZ = 10, P_BTN = 5, P_LED = 1;
const bool BUZZER_PASSIVE = false; // doi thanh true neu module chi keu 'tach' nho (loai thu dong)
bool coiKichThap = false;          // kieu dang dung
bool coiTuNhan = false;            // ket qua tu nhan khi bat may
uint8_t coiKieu = 0;               // chon tren web: 0 tu nhan, 1 kich cao, 2 kich thap
const int TONE_HZ = 1500;          // nguoi cao tuoi thuong nghe am tram ro hon am cao
const uint8_t ADDR_HEAD = 0x68;

struct Imu {
  uint8_t addr;
  Tilt t;
  Vec lastW{0, 0, 0}, lastA{0, 0, 0};
  CanBang can;
  uint8_t fails = 100;
  bool ok() const { return fails < 5 && t.init; }

  bool wr(uint8_t r, uint8_t v) {
    Wire.beginTransmission(addr); Wire.write(r); Wire.write(v);
    return Wire.endTransmission() == 0;
  }
  void begin() {
    // thuc day, loc 21 Hz, con quay +-500 do/s, gia toc +-2 g
    if (wr(0x6B, 0x01) && wr(0x1A, 0x04) && wr(0x1B, 0x08) && wr(0x1C, 0x00)) fails = 0;
    t.init = false;
  }
  Vec tocDo() const { Vec w = can.xoay(lastW); return Vec{w.x - t.b.x, w.y - t.b.y, w.z - t.b.z}; }
  void read(float dt, bool useAcc) {
    Wire.beginTransmission(addr); Wire.write(0x3B);
    if (Wire.endTransmission(false) != 0 || Wire.requestFrom((int)addr, 14) != 14) {
      if (fails < 100) fails++;
      return;
    }
    int16_t v[7];
    for (int i = 0; i < 7; i++) { uint8_t h = Wire.read(), l = Wire.read(); v[i] = (int16_t)((h << 8) | l); }
    if (!v[0] && !v[1] && !v[2]) { if (fails < 100) fails++; return; }  // chip vua khoi dong lai
    fails = 0;
    const float G = 1.0f / 16384.0f, W = 0.0174533f / 65.5f;
    lastW = Vec{v[4] * W, v[5] * W, v[6] * W};
    lastA = Vec{v[0] * G, v[1] * G, v[2] * G};
    t.update(can.xoay(lastA), can.xoay(lastW), dt, useAcc);
  }
};

const uint8_t ADDR_OLED = 0x3C;    // mot so man hinh dung 0x3D
const bool OLED_LON_NGUOC = false; // true neu chu bi lon nguoc

struct Oled {
  bool co = false;
  uint8_t trang = 4;      // trang dang gui; 4 = xong
  uint32_t tThu = 0, tVe = 0;
  bool lenh(const uint8_t *c, int n) {
    Wire.beginTransmission(ADDR_OLED); Wire.write((uint8_t)0x00); Wire.write(c, n);
    return Wire.endTransmission() == 0;
  }
  void batDau() {
    const uint8_t c[] = {0xAE, 0xD5, 0x80, 0xA8, 0x1F, 0xD3, 0x00, 0x40, 0x8D, 0x14, 0x20, 0x02,
                         (uint8_t)(OLED_LON_NGUOC ? 0xA0 : 0xA1), (uint8_t)(OLED_LON_NGUOC ? 0xC0 : 0xC8),
                         0xDA, 0x02, 0x81, 0x7F, 0xD9, 0xF1, 0xDB, 0x40, 0xA4, 0xA6};
    co = lenh(c, sizeof c);
    trang = 4;
  }
  // Moi nhip chi gui 1/4 man hinh de khong lam cham viec do goc
  void guiMotTrang() {
    if (!co || trang > 3) return;
    const uint8_t c[] = {(uint8_t)(0xB0 | trang), 0x00, 0x10};
    bool ok = lenh(c, 3);
    for (int i = 0; ok && i < 128; i += 32) {
      Wire.beginTransmission(ADDR_OLED); Wire.write((uint8_t)0x40); Wire.write(oledBuf + trang * 128 + i, 32);
      ok = Wire.endTransmission() == 0;
    }
    if (!ok) { co = false; return; }      // rut man hinh: may van chay binh thuong
    if (++trang == 4) { const uint8_t on = 0xAF; lenh(&on, 1); }
  }
};
Oled oled;

Imu head{ADDR_HEAD};
Channel ch;
Coach coach;
Preferences nho;

bool running = false;
float testT = -1;          // >= 0: dang thu rung va coi
float khanT = 0;           // > 0: dang bao khan, tinh bang giay con lai
KhanCap khan;
bool tuDongBat = true;     // da luu tu the thi tu canh, khong can bam Bat dau
bool tamNgung = false;     // bam Dung thi tam ngung den khi bam lai hoac bat lai may
bool dangTuDong = false;   // buoi hien tai do may tu bat
ChoDeo choDeo;
const int VOLUME = 3;      // am luong 1..10, chi co tac dung voi coi thu dong
float sessionMaxS = 300;   // tu dung sau 5 phut
int power = 255;           // cuong do rung 0..255
String note = "Sẵn sàng";

// lay mau trung binh cho "tot nhat" / "thuong ngay"
int capMode = 0, capN = 0;
float capT = 0, capLen = 3;
double sH = 0;
double ba[3];
float capMin = 0, capMax = 0;
Vec chuanU{0, 1, 0};       // tu the chuan da luu (huong 'len' trong he truc dau)
float chuanR = 0, chuanF = 0;
CanChinh cc;
Vec gocU{0, 1, 0};         // ban goc luu trong may, tu lan can chinh day du gan nhat
Vec duPhongU{0, 1, 0};     // ban truoc do, de khoi phuc
bool coChuanCu = false;    // da co ban goc
bool coDuPhong = false;
bool canNhanh = false;     // xac nhan bang do moi lan deo (2 lan do), khong phai can day du
bool choNhan = false;      // xac nhan thay khac ban goc tren 4 do, cho nguoi ho tro quyet dinh
Vec choU{0, 1, 0};
float lechGoc = 0;
bool daXacNhan = false;    // vi tri bang do da duoc xac nhan trong lan deo nay
float hoanT = 0;           // hoan tu canh de nguoi ho tro thu nghieng dau
float quayBu = 0;
const float LECH_DEO = 4.0f;   // khac ban goc qua muc nay thi khong tu canh
uint8_t huong = 0;         // 0 = nhac moi huong, 1 = chi nghieng phai
float quay = 0;            // quay dau trai-phai (do), uoc luong tu con quay, chi de hien thi

void datChuan(Vec u) {
  Tilt t; t.u = u; Tilt::norm(t.u);
  chuanU = t.u; chuanR = t.right(); chuanF = t.fwd(); quay = 0;
}
// Do lech dung de nhac: so voi tu the chuan da luu
float doLech() { return huong ? head.t.right() - chuanR : gocGiua(head.t.u, chuanU); }
bool daCan = false;

struct Row { int8_t d, r, f; uint8_t cue; };
const int LOGN = 1800;
Row logv[LOGN];
int logc = 0;
float logT = 0;

int8_t i8(float v) { return (int8_t)constrain((int)lroundf(v), -127, 127); }

void beep(bool on) {
  if (!BUZZER_PASSIVE) {
    if (!coiKichThap) { digitalWrite(P_BUZ, on ? HIGH : LOW); pinMode(P_BUZ, OUTPUT); }
    else if (on) { digitalWrite(P_BUZ, LOW); pinMode(P_BUZ, OUTPUT); }
    else pinMode(P_BUZ, INPUT_PULLUP);     // kich thap: tha chan ra thi coi tat
    return;
  }
  int d = on ? max(4, 512 * VOLUME * VOLUME / 100) : 0;
  ledcWrite(P_BUZ, coiKichThap ? 1023 - d : d);  // 512/1024 = to nhat
}
void quiet() { analogWrite(P_MOT, 0); beep(false); }
int bipK = 0; float bipT = 0;      // 1 dem nguoc, 2 dat, 3 chua dat
void bip(int k) { if (coach.sound) { bipK = k; bipT = 0; } }
bool bipBat(float dt) {
  if (!bipK) return false;
  bipT += dt;
  if (bipT > 0.5f) { bipK = 0; return false; }
  return bipK == 1 ? bipT < 0.08f : bipK == 2 ? bipT < 0.1f || (bipT > 0.2f && bipT < 0.3f) : bipT < 0.4f;
}

// ----- Nho trong may (con nguyen khi tat nguon) -----
struct Buoi { uint32_t luc; uint16_t giay; uint8_t dung, nhac, sua, hut; int8_t goc; uint8_t coNhac; };
const int BUOI_N = 20;
Buoi buoi[BUOI_N];           // moi nhat o dau
int buoiSo = 0;
uint32_t gioLech = 0;        // gio dien thoai - gio may (giay); 0 = chua biet
double sGoc = 0; uint32_t nGoc = 0;
bool guiLichSu = false, caiDatDoi = false;
uint32_t tDoi = 0;

void luuVec(const char *k, Vec v) { float c[3] = {v.x, v.y, v.z}; nho.putBytes(k, c, sizeof c); }
bool docVec(const char *k, Vec &v) {
  float c[3];
  if (nho.getBytesLength(k) != sizeof c || nho.getBytes(k, c, sizeof c) != sizeof c) return false;
  v = Vec{c[0], c[1], c[2]};
  return Tilt::norm(v);
}
void luuCaiDat() {
  nho.putFloat("on", ch.on); nho.putFloat("off", ch.off); nho.putUChar("src", ch.src);
  nho.putBool("v", coach.vibrate); nho.putBool("b", coach.sound); nho.putFloat("a", coach.soundAfterS);
  nho.putUChar("h", huong);
  nho.putFloat("dl", coach.delayS); nho.putInt("p", power); nho.putFloat("m", sessionMaxS);
  caiDatDoi = false;
}
void docBoNho() {
  if (nho.getUChar("bv", 0) < 2) { nho.putInt("p", 255); nho.putFloat("a", 0); }
  if (nho.getUChar("bv", 0) < 4) {      // chuyen tu tran sang giua nguc: vi tri va nguong cu khong con dung
    nho.remove("chuan"); nho.remove("chuan0"); nho.remove("zero");
    nho.putFloat("on", 8); nho.putFloat("off", 4); nho.putUChar("src", 0); nho.putFloat("dl", 3);
    nho.putUChar("bv", 4);
  }
  tuDongBat = nho.getBool("td", true);
  ch.on = constrain(nho.getFloat("on", 8), 4.0f, 30.0f);
  ch.off = constrain(nho.getFloat("off", 4), 1.0f, ch.on - 2);
  ch.src = nho.getUChar("src", 0);
  if (ch.src > 2) { ch.src = 0; ch.on = 8; ch.off = 4; }
  huong = nho.getUChar("h", 0) ? 1 : 0;
  coDuPhong = docVec("chuan0", duPhongU);
  coChuanCu = docVec("chuan", gocU);
  if (coChuanCu) { datChuan(gocU); ch.hasBest = ch.enabled = true; }   // van phai xac nhan vi tri bang do truoc khi canh
  coach.vibrate = nho.getBool("v", true); coach.sound = nho.getBool("b", true);
  coach.soundAfterS = constrain(nho.getFloat("a", 0), 0.0f, 6.0f);
  coach.delayS = constrain(nho.getFloat("dl", 3), 1.0f, 5.0f);
  power = constrain(nho.getInt("p", 255), 80, 255);
  sessionMaxS = constrain(nho.getFloat("m", 300), 60.0f, 900.0f);
  float z[3];
  if (nho.getBytesLength("zero") == sizeof z && nho.getBytes("zero", z, sizeof z) == sizeof z)
    daCan = head.can.dat(Vec{z[0], z[1], z[2]});
  size_t n = nho.getBytesLength("buoi");
  if (n && n <= sizeof buoi && n % sizeof(Buoi) == 0) buoiSo = nho.getBytes("buoi", buoi, n) / sizeof(Buoi);
}
void luuBuoi() {
  if (coach.totalS < 30) return;
  for (int i = BUOI_N - 1; i > 0; i--) buoi[i] = buoi[i - 1];
  buoi[0] = Buoi{gioLech ? gioLech + (uint32_t)(millis() / 1000) : 0, (uint16_t)coach.totalS,
                 (uint8_t)lroundf(100 * coach.goodS / coach.totalS), (uint8_t)min<int>(coach.cues, 255),
                 (uint8_t)min<int>(coach.fixed, 255), (uint8_t)min<int>(coach.missed, 255),
                 i8(nGoc ? sGoc / nGoc : 0), (uint8_t)((coach.vibrate || coach.sound ? 1 : 0) | 2)};
  if (buoiSo < BUOI_N) buoiSo++;
  nho.putBytes("buoi", buoi, buoiSo * sizeof(Buoi));
  guiLichSu = true;
}
void stopRun(const char *why) {
  bool dangChay = running;
  running = dangTuDong = false; choDeo.t = 0; coach.cue = false; quiet(); note = why;
  if (dangChay) luuBuoi();
}

void startCapture(int mode) {
  if (running) stopRun("Đã dừng để đo");
  quiet();
  if (!head.ok()) { note = "Lỗi cảm biến: kiểm tra dây"; return; }
  capMode = mode; capT = 0; capN = 0; sH = 0; capMin = 999; capMax = -999;
  for (int i = 0; i < 3; i++) ba[i] = 0;
  capLen = mode == 2 ? 20 : 3;
  note = mode == 3 ? "Đang cân, giữ cảm biến yên 3 giây..." : "Để bà ngồi tự nhiên 20 giây, không đỡ...";
}
void batDauCan(bool nhanh) {
  if (running) stopRun("");
  quiet();
  choNhan = daXacNhan = false; hoanT = 0; khanT = 0; testT = -1;
  if (!head.ok()) { note = "Lỗi cảm biến: kiểm tra dây"; return; }
  canNhanh = nhanh && coChuanCu;
  cc.batDau(canNhanh ? 2 : 3, 5);
  capMode = 1; capT = 0;
  note = "Chuẩn bị đo, đỡ người bà thẳng";
}
// Luu ban goc moi, ban cu thanh du phong
void luuGoc(Vec u) {
  if (coChuanCu) { duPhongU = gocU; coDuPhong = true; luuVec("chuan0", duPhongU); }
  gocU = u; coChuanCu = true; luuVec("chuan", gocU);
}
void dungTuThe(Vec u) {
  datChuan(u);
  ch.best = 0; ch.hasBest = ch.enabled = true; ch.hasUsual = false;
  daXacNhan = true; tamNgung = choNhan = false;
}
void xongCan() {
  capMode = 0;
  if (cc.tt == CanChinh::HONG) {
    note = cc.lyDo == 3 ? "Chưa lưu: cảm biến đeo sai chiều" : cc.lyDo == 2 ? "Chưa lưu: các lần đo chưa khớp nhau" : "Chưa lưu: bà chưa ngồi yên";
    bip(3);
    return;
  }
  if (canNhanh) {
    lechGoc = gocGiua(cc.kq, gocU);
    if (lechGoc > LECH_DEO) {
      choNhan = true; choU = cc.kq; bip(3);
      note = "Khác lần căn chỉnh trước, kiểm tra đai ngực";
      return;
    }
    dungTuThe(cc.kq);          // chi dung cho lan deo nay, khong ghi de ban goc nen khong bi lech dan
    note = "Đã xác nhận đai ngực, bắt đầu canh";
  } else {
    luuGoc(cc.kq); dungTuThe(cc.kq);
    hoanT = 45;
    note = "Đã lưu vị trí chuẩn của bà";
  }
  bip(2);
}
void finishCapture() {
  float h = sH / capN;
  if (capMode == 3) {
    float z[3] = {(float)(ba[0] / capN), (float)(ba[1] / capN), (float)(ba[2] / capN)};
    if (capMax - capMin > 2) note = "Chưa lưu: cảm biến bị rung, giữ yên rồi cân lại";
    else {
      CanBang cu = head.can;
      if (!head.can.dat(Vec{z[0], z[1], z[2]})) note = "Chưa lưu: lệch quá 15°. Mũi tên Y phải chỉ lên, áp sát tường";
      else {
        luuVec("zero", Vec{z[0], z[1], z[2]});
        daCan = true; head.t = Tilt();
        // doi vi tri chuan sang he truc moi, khong xoa
        if (coChuanCu) { gocU = head.can.xoay(cu.nguoc(gocU)); luuVec("chuan", gocU); datChuan(gocU); }
        if (coDuPhong) { duPhongU = head.can.xoay(cu.nguoc(duPhongU)); luuVec("chuan0", duPhongU); }
        daXacNhan = false;
        note = "Đã cân. Vị trí chuẩn của bà vẫn giữ nguyên";
      }
    }
    capMode = 0;
    return;
  }
  {
    ch.usual = h; ch.hasUsual = true;
    note = ch.propose() ? "Đã đặt ngưỡng, có thể bắt đầu"
                        : "Chưa thấy bà lệch rõ, giữ ngưỡng cũ. Đo lại khi không đỡ bà";
    luuCaiDat();
  }
  capMode = 0;
}
void startRun() {
  if (capMode) return;
  khanT = 0; khan.t = 0;
  if (!head.ok()) { note = "Lỗi cảm biến: kiểm tra dây"; return; }
  if (!ch.enabled) { note = "Hãy căn chỉnh cho bà trước"; return; }
  if (!daXacNhan) { note = "Hãy xác nhận đai ngực trước"; return; }
  coach.restS = dangTuDong ? 10 : 20;
  coach.reset(); sGoc = 0; nGoc = 0; logc = 0; logT = 0; running = true;
  note = dangTuDong ? "Đang tự canh tư thế"
       : coach.vibrate && coach.sound ? "Đang tập: rung và còi"
       : coach.vibrate ? "Đang tập: chỉ rung"
       : coach.sound ? "Đang tập: chỉ còi" : "Đang đo (không nhắc)";
}

const char PAGE[] = R"HTML(<!doctype html><html lang="vi"><head><meta charset="utf-8"><meta name="viewport" content="width=device-width,initial-scale=1">
<title>Nhắc tư thế</title><style>
:root{color-scheme:light;--nen:#eef2ef;--muc:#15241f;--phu:#52635c;--xanh:#1f5a4b;--nhat:#d5e3dc;--do:#ad3f1a;--the:#fff}
*{box-sizing:border-box}[hidden]{display:none!important}
body{margin:0;font:17px/1.45 system-ui,sans-serif;background:var(--nen);color:var(--muc);padding-bottom:76px}
main{max-width:520px;margin:auto;padding:12px 16px}
header{position:sticky;top:0;z-index:2;background:var(--xanh);color:#fff;padding:10px 16px;min-height:48px}
header.loi{background:var(--do)}header p{max-width:488px;margin:auto}
nav{position:fixed;inset:auto 0 0 0;background:var(--the);border-top:1px solid var(--nhat);display:flex;z-index:2}
nav button{flex:1;border:0;border-radius:0;background:none;color:var(--phu);padding:18px 4px;margin:0;font-size:15px}
nav button[aria-selected=true]{color:var(--xanh);box-shadow:inset 0 3px var(--xanh)}
h2{font-size:20px;margin:18px 0 6px}p{margin:6px 0}.s{color:var(--phu);font-size:15px}
button{width:100%;min-height:52px;margin:6px 0;padding:12px;font:inherit;font-weight:600;border:0;border-radius:10px;background:var(--xanh);color:#fff}
button.g{background:var(--nhat);color:var(--muc)}button.x{background:var(--do)}button:disabled{opacity:.45}
button:focus-visible,input:focus-visible{outline:3px solid #e0a13a;outline-offset:2px}
.so{font-size:64px;line-height:1.05;font-weight:650;font-variant-numeric:tabular-nums}
.hai{display:flex;gap:10px}.hai>div{flex:1;background:var(--the);border-radius:10px;padding:10px 12px}
#c3{display:block;width:100%;height:270px;background:#fff;border-radius:12px;touch-action:pan-y;cursor:grab}
.nut{display:flex;gap:6px}.nut button{min-height:44px;padding:6px 2px;font-size:15px}
select{width:100%;min-height:48px;font:inherit;padding:8px;border:1px solid #9db3a8;border-radius:10px;background:#fff;color:inherit;margin-top:6px}
.hai b{display:block;font-size:25px;line-height:1.2;font-variant-numeric:tabular-nums}
svg{display:block;width:100%;max-width:400px;margin:8px auto}svg text{font:15px system-ui;fill:var(--phu)}
#cham,#kim{transition:transform .12s linear}
label{display:flex;justify-content:space-between;gap:12px;margin:16px 0 0}input[type=range]{width:100%;height:36px;accent-color:var(--xanh)}
input[type=checkbox]{width:26px;height:26px;accent-color:var(--xanh)}
table{width:100%;border-collapse:collapse;font-size:15px;font-variant-numeric:tabular-nums}td,th{padding:9px 4px;text-align:right;border-bottom:1px solid var(--nhat)}td:first-child,th:first-child{text-align:left}
#st{position:sticky;bottom:72px;z-index:1;box-shadow:0 0 0 6px var(--nen)}
#cc{position:fixed;inset:0;z-index:5;background:var(--nen);overflow:auto;padding:16px 16px 28px}#cc>div{max-width:488px;margin:auto}
#cc h2{font-size:27px;line-height:1.2;margin:10px 0 8px}#cc p{font-size:19px}#cc ol{font-size:19px;padding-left:1.3em;margin:8px 0}#cc li{margin:8px 0}
#cc button{min-height:60px;font-size:19px}#cc .hinh{background:#fff;border-radius:12px;padding:6px;margin:10px 0}#cc .hinh svg{max-width:460px;margin:auto}
#cc .to{font-size:120px;line-height:1.1;text-align:center;font-weight:700;font-variant-numeric:tabular-nums}
.cham{display:flex;justify-content:center;gap:16px;margin:16px 0}.cham i{width:30px;height:30px;border-radius:50%;border:3px solid var(--xanh)}.cham i.co{background:var(--xanh)}
.bao{border-radius:10px;padding:12px 14px;background:#fff;font-weight:600}.bao.tot{background:#cfe6da}.bao.xau{background:#f3c6b1}
summary{font-size:20px;font-weight:650;margin:22px 0 6px;min-height:44px;cursor:pointer}
#tt{border-radius:12px;padding:12px 14px;margin:10px 0;background:#fff;font-size:22px;font-weight:650}#tt span{display:block;font-size:15px;font-weight:400}
#tt.t1{background:#cfe6da}#tt.t2{background:#f6e7bd}#tt.t3,#tt.t4{background:#f3c6b1}#tt.t7{background:#dfe4ee}#tt.t8{background:#f6e7bd}#tt.t5{background:#dfe4ee}#tt.t6{background:var(--do);color:#fff}
#kt{list-style:none;margin:6px 0;padding:0;background:#fff;border-radius:12px}#kt li{padding:10px 14px;border-bottom:1px solid var(--nen);display:flex;gap:10px}#kt li:last-child{border:0}
#kt li::before{content:"✓";color:var(--xanh);font-weight:700;width:1em}#kt li.chua::before{content:"✕";color:var(--do)}#kt li.nen::before{content:"!";color:#8a6100}</style></head><body>
<header id="hd"><p id="n" role="status">Đang kết nối...</p></header><main>

<div id="cc" role="dialog" aria-modal="true" aria-labelledby="ch" hidden><div>
<p class="s" id="cb"></p><h2 id="ch" tabindex="-1"></h2>
<div data-s="1"><div class="hinh"><svg viewBox="0 0 300 200" role="img" aria-label="Đai ngang ngực, cảm biến ở giữa xương ức, motor bên phải của bà"><ellipse cx="150" cy="26" rx="22" ry="27" fill="#e6c3a5"/><path d="M139 46h22v18h-22z" fill="#d9b393"/><path d="M112 62Q150 74 188 62Q216 66 222 92L230 178H208L202 112V194H98V112L92 178H70L78 92Q84 66 112 62Z" fill="#b9ccd2"/><path d="M98 108Q150 118 202 108V124Q150 134 98 124Z" fill="#1f5a4b"/><rect x="138" y="105" width="24" height="26" rx="3" fill="#18283c"/><path d="M150 126V110M145 115l5-6 5 6" stroke="#fff" stroke-width="2.5" fill="none"/><circle cx="114" cy="119" r="8" fill="#e0a13a"/><path d="M150 58V196" stroke="#ad3f1a" stroke-width="2.5" stroke-dasharray="6 5"/><path d="M106 119H52" stroke="#52635c" stroke-width="1.5"/><text x="4" y="115">Motor,</text><text x="4" y="133">bên phải</text><path d="M162 116H238" stroke="#52635c" stroke-width="1.5"/><text x="242" y="112">Cảm</text><text x="242" y="130">biến</text></svg></div>
<ol><li>Đai nằm ngang, cảm biến ở <b>chính giữa ngực, trên xương ức</b> (chỗ cứng), không nằm trên bụng.</li><li>Cảm biến <b>thẳng dưới hõm cổ</b>, mũi tên chỉ lên.</li><li>Đai vừa khít nhưng <b>luồn được hai ngón tay</b>, bà thở thoải mái, không cấn nách.</li></ol>
<label for="mt" style="justify-content:flex-start;font-size:19px"><input type="checkbox" id="mt" style="flex:none"><span>Bà <b>không có</b> máy tạo nhịp tim hay máy cấy trong ngực. Nếu có thì không đeo.</span></label><p class="bao" id="c1"></p></div>
<div data-s="2"><div class="hinh"><svg viewBox="0 0 320 190" role="img" aria-label="Hai vai ngang nhau, hõm cổ thẳng trên rốn, vai thẳng trên hông"><ellipse cx="84" cy="28" rx="18" ry="22" fill="#e6c3a5"/><path d="M75 44h18v16H75z" fill="#d9b393"/><path d="M54 60Q84 70 114 60Q136 64 140 84L146 148H130L126 98V168H42V98L38 148H22L28 84Q32 64 54 60Z" fill="#b9ccd2"/><path d="M42 98Q84 106 126 98V110Q84 118 42 110Z" fill="#1f5a4b"/><path d="M14 66H154M84 50V180" stroke="#ad3f1a" stroke-width="2.5" stroke-dasharray="6 5"/><ellipse cx="244" cy="28" rx="20" ry="22" fill="#e6c3a5"/><path d="M262 26l8 7-8 3z" fill="#e6c3a5"/><path d="M234 46h17v16h-17z" fill="#d9b393"/><path d="M224 62Q244 56 262 66Q272 92 266 112L264 142H302V166H222Q214 110 224 62Z" fill="#b9ccd2"/><path d="M220 96Q246 104 269 97V109Q246 116 219 108Z" fill="#1f5a4b"/><path d="M206 60V176H304" stroke="#6b7272" stroke-width="5" fill="none"/><path d="M243 50V182" stroke="#ad3f1a" stroke-width="2.5" stroke-dasharray="6 5"/><circle cx="243" cy="74" r="5" fill="#ad3f1a"/><circle cx="243" cy="154" r="5" fill="#ad3f1a"/></svg></div>
<ol><li>Cho bà ngồi ghế có tựa, hai bàn chân đặt trên sàn.</li><li>Nhìn từ trước: <b>hai vai ngang nhau, hõm cổ thẳng trên rốn</b>.</li><li>Nhìn từ bên: <b>vai thẳng trên hông</b>.</li></ol><p>Đỡ nhẹ hai bên thân, không kéo tay, <b>không ép</b>. Bà đau hoặc không về được thì để ở mức bà thoải mái.</p><p>Bấm nút rồi <b>buông điện thoại</b>. Máy đếm 5 giây để bạn dùng hai tay đỡ bà.</p></div>
<div data-s="3"><div class="to" id="c3s"></div><div class="cham" id="c3c"></div><p class="bao" id="c3b" role="status"></p></div>
<div data-s="4"><p>Đỡ bà, nghiêng nhẹ người sang <b>bên phải của bà</b> rồi nhìn máy báo. Bà khó chịu thì bỏ qua bước này.</p><p class="bao" id="c4" role="status"></p><div id="c4k"></div></div>
<div data-s="5"><p>Lần này khác lần căn chỉnh trước <b id="c5"></b>. Thường là do đai đeo lệch.</p><ol><li>Kiểm tra cảm biến nằm chính giữa ngực, thẳng dưới hõm cổ, đai không xoắn.</li><li>Đỡ bà ngồi thẳng theo vai và hông, rồi đo lại.</li></ol><p>Đo lại vẫn khác và đai đã đúng thì dùng vị trí mới.</p></div>
<button id="cn1"></button><button class="g" id="cn2"></button><button class="g" id="cn3">Đóng</button></div></div>
<section id="t0"><div id="khoi"><canvas id="c3" role="img" aria-label="Mô hình thân 3D theo trục Oxyz"></canvas>
<div class="nut"><button class="g" data-a="0.55" data-b="0.2">Chéo</button><button class="g" data-a="0" data-b="0">Trước</button><button class="g" data-a="3.1416" data-b="0">Sau</button><button class="g" data-a="1.5708" data-b="0">Bên phải</button></div>
<p id="huong" class="s"></p></div>
<div class="hai"><div>X trái–phải<b id="r">–</b><span class="s" id="rt"></span></div><div>Z trước–sau<b id="f">–</b><span class="s" id="ft"></span></div><div>Quay quanh Y<b id="w">–</b><span class="s" id="wt"></span></div></div>
<p class="s">Hình đậm là lúc này, nét xanh là vị trí chuẩn. Đầu và tay chỉ vẽ cho dễ nhìn, máy không đo. Kéo ngón tay để xoay. Góc quay chỉ là ước lượng, không dùng để nhắc.</p><h2>Thước cân</h2>
<svg viewBox="-125 -125 250 250" role="img" aria-label="Thước cân hai chiều">
<circle r="98" fill="#fff" stroke="#9db3a8"/><circle r="65.3" fill="none" stroke="#d5e3dc"/><circle r="32.7" fill="none" stroke="#d5e3dc"/>
<path d="M-98 0H98M0-98V98" stroke="#d5e3dc"/><line id="vach" y1="-90" y2="90" stroke="#ad3f1a" stroke-width="2" stroke-dasharray="5 5"/>
<circle id="vong" fill="none" stroke="#ad3f1a" stroke-width="2" stroke-dasharray="5 5"/><circle id="dich" r="13" fill="none" stroke="#1f5a4b" stroke-width="3"/><circle id="cham" r="9" fill="#15241f"/>
<text x="0" y="-106" text-anchor="middle">Trước</text><text x="0" y="118" text-anchor="middle">Sau</text><text x="103" y="5">P</text><text x="-114" y="5">T</text></svg>
<p class="s">Chấm đen là thân bà, P là bên phải của bà. Mỗi vòng là 10°. Vòng xanh là vị trí chuẩn, nét đứt đỏ là ngưỡng nhắc.</p>
</section>

<section id="t1" hidden><div id="dang" hidden></div><div id="tt" role="status"></div><div id="vtc"><p id="vc"></p>
<button onclick="mo(1,0)" id="b1">Căn chỉnh cho bà</button>
<button class="g" onclick="mo(2,1)" id="b5">Xác nhận đai ngực (10 giây)</button><p class="s" id="b5t">Làm mỗi lần đeo lại. Căn chỉnh đầy đủ chỉ cần khi đổi đai, gắn lại cảm biến hoặc bà đổi tư thế tập.</p>
</div>
<button onclick="g('tiep')" id="b4" hidden>Bật canh lại</button><p class="s" style="margin-top:16px"><span id="tl">Lệch so với vị trí chuẩn</span></p><div class="so" id="d">–</div>
<svg viewBox="0 0 300 44" role="img" aria-label="Vị trí so với ngưỡng"><rect y="12" width="300" height="16" rx="8" fill="#fff"/><rect id="vt" y="12" height="16" rx="8" fill="#9fc7b5"/><rect id="vd" y="12" height="16" fill="#eebfa9"/><rect id="kim" x="-3" y="4" width="6" height="32" rx="3" fill="#15241f"/></svg>
<p class="s" id="ng"></p>
<div id="chuan"><h2>Kiểm tra trước khi dùng</h2><ul id="kt"></ul>
<div id="tay"><label for="an" style="justify-content:flex-start;margin:12px 0"><input type="checkbox" id="an" style="flex:none"><span>Bà ngồi ghế có tựa, hoặc đứng có đai và hai người đỡ. Bà không đau, không chóng mặt.</span></label>
<button onclick="g('start');$('an').checked=false" id="b3">Bắt đầu tập</button></div><p class="s" id="tdg">Máy đang ở chế độ tự canh, không cần bấm bắt đầu. Luôn có người ở cạnh khi bà đứng.</p></div>
<div id="kq" hidden><div class="hai"><div>Đúng tư thế<b id="g1">–</b></div><div>Còn lại<b id="tg">–</b></div></div><p id="dem"></p></div>
<button class="x" onclick="g('stop')" id="st">Dừng</button></section>

<section id="t2" hidden><h2>Các buổi gần đây</h2><p class="s" id="tr">Chưa có buổi nào từ 30 giây trở lên.</p>
<table id="ls" hidden><thead><tr><th>Buổi</th><th>Phút</th><th>Đúng</th><th>Nhắc</th><th>Tự sửa</th><th>Nghiêng</th></tr></thead><tbody id="lb"></tbody></table>
<p class="s">Tự sửa: bà về đúng tư thế trong 5 giây. Nghiêng: trung bình so với vị trí chuẩn, số dương là sang phải.</p>
<button class="g" onclick="location='/csv'">Tải số liệu buổi gần nhất (CSV)</button><button class="g" onclick="confirm('Xóa toàn bộ lịch sử? Không khôi phục được.')&&g('xoals')">Xóa lịch sử</button></section>

<section id="t3" hidden><h2>Tự canh</h2><label>Tự nhắc theo vị trí chuẩn<input type="checkbox" id="td"></label><p class="s">Đeo xong, xác nhận đai ngực là máy tự canh. Bấm Dừng canh trước khi tháo.</p>
<h2>Hướng nhắc</h2><label for="h">Nhắc khi bà lệch</label><select id="h"><option value="0">Mọi hướng (trái, phải, trước, sau)</option><option value="1">Chỉ nghiêng sang phải</option></select>
<h2>Ngưỡng nhắc</h2><p class="s" id="sr"></p>
<label for="on">Bắt đầu nhắc khi lệch trên<b id="on_"></b></label><input type="range" id="on" min="4" max="30" data-u="°">
<label for="off">Ngừng nhắc khi còn dưới<b id="off_"></b></label><input type="range" id="off" min="1" max="20" data-u="°">
<label for="dl">Lệch liên tục bao lâu thì nhắc<b id="dl_"></b></label><input type="range" id="dl" min="1" max="5" step="0.5" data-u=" giây">
<h2>Rung và còi</h2><label>Rung<input type="checkbox" id="v"></label><label>Còi<input type="checkbox" id="b"></label><p class="s">Tắt cả hai để chỉ đo, không nhắc.</p>
<label for="ck">Kiểu còi</label><select id="ck"><option value="0">Tự nhận</option><option value="1">Kích mức cao</option><option value="2">Kích mức thấp</option></select><p class="s" id="ct"></p>
<label for="p">Cường độ rung<b id="p_"></b></label><input type="range" id="p" min="80" max="255" data-u="">
<label for="a">Rung bao lâu chưa sửa thì còi kêu<b id="a_"></b></label><input type="range" id="a" min="0" max="6" data-u=" giây">
<label for="m">Thời gian mỗi buổi<b id="m_"></b></label><input type="range" id="m" min="1" max="15" data-u=" phút">
<button class="g" onclick="g('test')">Thử rung và còi</button>
<details><summary>Nâng cao</summary>
<button class="g" id="b6" onclick="confirm('Đổi về vị trí chuẩn trước đó?')&&g('khoiphuc')">Khôi phục vị trí chuẩn trước đó</button>
<button class="g" onclick="g('usual')" id="b2">Đo tư thế thường ngày (20 giây)</button><p class="s">Để bà ngồi tự nhiên, không đỡ. Máy đề xuất ngưỡng riêng. Chưa đo thì dùng 8°.</p>
</details></section></main>
<nav role="tablist"><button role="tab" data-k="1">Theo dõi</button><button role="tab" data-k="0">3D</button><button role="tab" data-k="2">Kết quả</button><button role="tab" data-k="3">Cài đặt</button></nav>
<script>
const $=i=>document.getElementById(i),T=[...document.querySelectorAll('nav button')];let ws,cuoi=0,sua={},j0;
function tab(k){T.forEach(b=>b.setAttribute('aria-selected',b.dataset.k==k));for(let i=0;i<4;i++)$('t'+i).hidden=i!=k;if(k<2)$('t'+k).prepend($('khoi'));scrollTo(0,0)}
T.forEach(b=>b.onclick=()=>tab(+b.dataset.k));tab(1);
function g(c){if(ws&&ws.readyState==1)ws.send(c);else loi('Mất kết nối. Kiểm tra Wi-Fi NhacTuThe')}
function loi(t){$('n').textContent=t;$('hd').className='loi'}
const K=['on','off','dl','p','a','m'],C=['v','b','td'];
const ghi=k=>$(k+'_').textContent=String($(k).value).replace('.',',')+$(k).dataset.u;
K.forEach(k=>{$(k).oninput=()=>{sua[k]=Date.now();ghi(k)};$(k).onchange=()=>{sua[k]=Date.now();g('set '+k+' '+$(k).value)}});
$('ck').onchange=()=>{sua.ck=Date.now();g('set ck '+$('ck').value)};
$('h').onchange=()=>{sua.h=Date.now();g('set h '+$('h').value)};
C.forEach(k=>$(k).onchange=()=>{sua[k]=Date.now();g('set '+k+' '+(+$(k).checked))});
const kep=(x,a,b)=>Math.max(a,Math.min(b,x)),so=x=>(Math.abs(x)<.05?0:x).toFixed(1).replace('.',',')+'°',S=98/30;
function diem(x,y){x*=S;y*=-S;const h=Math.hypot(x,y),t=h>92?92/h:1;return `translate(${x*t}px,${y*t}px)`}
function ve(j){j.ur=j.u;if(j.hb){const q=xoay(j.bu,0)(j.u),D=180/Math.PI;j.u=q;j.bu=[0,1,0];j.r=Math.atan2(q[0],q[1])*D;j.f=Math.atan2(-q[2],q[1])*D;j.br=j.bf=0}j0=j;$('n').textContent=j.n;$('hd').className=j.ok?'':'loi';
const co=j.ok;$('r').textContent=co?so(Math.abs(j.r)):'–';$('rt').textContent=!co?'':Math.abs(j.r)<1?'thẳng':j.r>0?'sang phải':'sang trái';
$('f').textContent=co?so(Math.abs(j.f)):'–';$('ft').textContent=!co?'':Math.abs(j.f)<1?'thẳng':j.f>0?'gập trước':'ngả sau';
$('cham').style.transform=diem(j.r,j.f);$('dich').style.display=j.hb?'':'none';$('dich').style.transform=diem(j.br,j.bf);
const vx=kep((j.br+j.on)*S,-95,95);$('vach').style.display=j.hb&&j.en&&j.h?'':'none';$('vach').setAttribute('x1',vx);$('vach').setAttribute('x2',vx);
$('vong').style.display=j.hb&&j.en&&!j.h?'':'none';$('vong').style.transform=diem(j.br,j.bf);$('vong').setAttribute('r',j.on*S);
$('w').textContent=co?so(Math.abs(j.w)):'–';$('wt').textContent=!co||Math.abs(j.w)<3?'':j.w>0?'sang phải':'sang trái';
const dr=j.r-j.br,df=j.f-j.bf,ten=Math.abs(dr)>=Math.abs(df)||j.h?(dr>0?'nghiêng phải':'nghiêng trái'):df>0?'gập trước':'ngả sau';
$('huong').textContent=!co?'':!j.hb?'Chưa căn chỉnh.':j.d<j.off?'Đang đúng vị trí chuẩn.':`Đang lệch ${so(j.d)}, chủ yếu ${ten}.`;$('huong').style.color=co&&j.hb&&j.en&&j.d>j.on?'#ad3f1a':'';
$('tl').textContent=j.h?'Lệch phải so với vị trí chuẩn':'Lệch so với vị trí chuẩn, mọi hướng';if(!(Date.now()-sua.h<1500))$('h').value=j.h;if(!(Date.now()-sua.ck<1500))$('ck').value=j.ck;$('ct').textContent='Còi kêu mãi không tắt thì đổi sang kiểu khác. Máy tự nhận: '+(j.ct?'kích mức thấp.':'kích mức cao.');

$('d').textContent=co&&j.hb?so(j.d):'–';const X=x=>kep((x+10)*7.5,0,300);
$('vt').setAttribute('width',X(j.off));$('vd').setAttribute('x',X(j.on));$('vd').setAttribute('width',300-X(j.on));$('kim').style.transform=`translateX(${j.hb?X(j.d):75}px)`;
$('ng').textContent=!j.hb?'Chưa căn chỉnh.':`Nhắc khi trên ${j.on}°, ngừng khi dưới ${j.off}°.`;
const ban=j.run||j.cap||(j.tt==7&&j.xn);$('tay').hidden=!!j.td;$('tdg').hidden=!j.td;$('b4').hidden=j.tt!=8;$('st').textContent=j.td&&!j.cap?'Dừng canh':'Dừng';$('dang').hidden=!j.run;$('chuan').hidden=$('vtc').hidden=j.run;$('kq').hidden=!j.run&&!j.T;$('st').hidden=!ban;
$('b1').disabled=$('b2').disabled=$('b5').disabled=$('b3').disabled=!!j.cap||!co;if(!j.hb)$('b2').disabled=true;if(!j.hb||!j.xn||!$('an').checked)$('b3').disabled=true;$('b5').hidden=$('b5t').hidden=!j.hb;$('b1').className=j.hb?'g':'';$('b5').className=j.xn?'g':'';$('b6').disabled=!j.dp;$('vc').textContent=!j.hb?'Chưa căn chỉnh. Bấm nút dưới, máy sẽ chỉ từng bước.':j.xn?'Đã xác nhận cho lần đeo này.':'Đã có vị trí chuẩn, chưa xác nhận cho lần đeo này.';canve(j);trang(j);
$('g1').textContent=j.g+'%';const c=Math.max(0,j.m*60-j.T);$('tg').previousSibling.textContent=j.dt?'Đã canh':'Còn lại';$('tg').textContent=j.dt?Math.floor(j.T/60)+':'+String(Math.floor(j.T%60)).padStart(2,'0'):j.run?Math.floor(c/60)+':'+String(Math.floor(c%60)).padStart(2,'0'):'xong';
$('dem').textContent=`Nhắc ${j.q} lần, bà tự sửa trong 5 giây ${j.x} lần, không sửa được ${j.y} lần.`;
$('sr').textContent=['Đang dùng mức tạm 8°, chưa đo tư thế thường ngày.','Máy đề xuất theo số đo của bà.','Bạn đã đặt tay.','Khoảng chỉnh của bà dưới 6°. Kéo thanh để đặt tay.'][j.src];
K.forEach(k=>{if(!(Date.now()-sua[k]<1500)){$(k).value=j[k];ghi(k)}});C.forEach(k=>{if(!(Date.now()-sua[k]<1500))$(k).checked=j[k]})}
const TT=[['Chưa tập',''],['Đúng tư thế',''],['Đang lệch','Sẽ nhắc nếu bà chưa tự sửa.'],['Đang rung nhắc','Nói cho bà hướng cần sửa.'],['Rung và còi','Đỡ nhẹ bà về vị trí chuẩn, không ép.'],['Cho bà nghỉ','Bà chưa tự sửa được. Máy tạm ngừng nhắc.'],['Kiểm tra bà ngay','Thân lệch trên 50°. Có thể bà ngã hoặc đai tuột. Bấm Dừng để tắt còi.'],['Chờ đúng tư thế','Đỡ bà về vị trí chuẩn 3 giây, máy sẽ tự canh.'],['Đang tạm ngừng','Máy không nhắc cho đến khi bật lại.']];let ktCu='',ttCu=0;
function trang(j){const e=$('tt');e.className='t'+j.tt;const TX=j.tt==7&&!j.xn?['Kiểm tra đai ngực',j.d<4?'Giữ bà ngồi yên 3 giây, máy sẽ tự canh.':`Thân đang khác vị trí chuẩn ${so(j.d)}. Đỡ bà thẳng; vẫn khác thì bấm Xác nhận đai ngực.`]:!j.tt&&!j.hb?['Chưa căn chỉnh','Máy chưa nhắc cho đến khi căn chỉnh xong.']:TT[j.tt];const h=TX[0]+'|'+TX[1];if(e.dataset.h!=h){e.dataset.h=h;e.textContent=TX[0];const s=document.createElement('span');s.textContent=TX[1];e.append(s)}
if(j.tt==6){$('st').hidden=false;if(ttCu!=6)tab(1)}ttCu=j.tt;
const L=[[j.ok?0:1,j.ok?'Cảm biến hoạt động':'Mất cảm biến, kiểm tra dây'],!j.hb?[1,'Chưa căn chỉnh cho bà']:j.xn?[0,'Đã xác nhận đai ngực lần đeo này']:[2,'Chưa xác nhận đai ngực lần đeo này'],
[j.src?0:2,j.src?'Đã có ngưỡng riêng của bà':'Đang dùng ngưỡng tạm 8°'],[j.v||j.b?0:2,j.v||j.b?(j.v&&j.b?'Bật rung và còi':j.v?'Chỉ bật rung':'Chỉ bật còi'):'Rung và còi đều tắt, chỉ đo'],[j.o?0:2,j.o?'Màn hình OLED hoạt động':'Không thấy màn hình OLED, vẫn tập được']];
const k=JSON.stringify(L);if(k!=ktCu){ktCu=k;$('kt').replaceChildren(...L.map(([m,t])=>{const l=document.createElement('li');l.className=['','chua','nen'][m];l.textContent=t;return l}))}}
// ----- Tro ly can chinh -----
let buoc=0,nhanh=0,daDo=0;const LY=['Bà chưa ngồi yên.','Bà chưa ngồi yên. Đỡ bằng hai tay rồi đo lại.','Các lần đo chưa khớp nhau. Giữ bà yên ở một tư thế rồi đo lại.','Cảm biến đeo sai chiều. Mũi tên Y phải chỉ lên, chip quay ra ngoài.'];
function chu(i,t,l){const e=$(i);if(e.textContent!=t)e.textContent=t;if(l!==undefined)e.className='bao '+l}
function nut(a,b,c){[['cn1',a],['cn2',b],['cn3',c]].forEach(([i,x])=>{$(i).hidden=!x;if(x){$(i).textContent=x[0];$(i).onclick=x[1]}})}
function dong(){buoc=0;$('cc').hidden=true;tab(1)}
function huy(){g('huy');dong()}
function mo(b,n){if(n!==undefined)nhanh=n;buoc=b;$('cc').hidden=false;document.querySelectorAll('#cc [data-s]').forEach(e=>e.hidden=e.dataset.s!=b);
$('ch').textContent=['','Đeo đai ngực','Đỡ bà ngồi thẳng','Đang đo','Thử lại cho chắc','Kiểm tra đai ngực'][b];$('cb').textContent=nhanh?'Xác nhận đai ngực':'Căn chỉnh, bước '+Math.min(b,4)+' trên 4';
if(b==1)nut(['Tiếp tục',()=>mo(2)],0,['Đóng',huy]);
if(b==2)nut(['Bắt đầu đo',()=>{daDo=0;g(nhanh?'xn':'can');mo(3)}],nhanh?0:['Quay lại',()=>mo(1)],['Đóng',huy]);
if(b==3){daDo=0;nut(0,0,['Hủy',huy])}
if(b==4){$('c4k').append($('khoi'));nut(['Xong, bắt đầu canh',()=>{g('tiep');dong()}],['Căn chỉnh lại',()=>mo(1,0)],0)}
if(b==5)nut(['Đo lại',()=>{daDo=0;g('xn');mo(3)}],['Đai đã đúng, dùng vị trí mới',()=>{g('nhan');dong()}],['Đóng',huy]);
$('cc').scrollTop=0;$('ch').focus()}
function canve(j){if(!buoc){if(j.cap==1)mo(3,j.cq);return}
if(buoc==1){const sai=!j.ok||j.ur[1]<.7;chu('c1',!j.ok?'Mất cảm biến, kiểm tra dây':sai?'✕ Cảm biến đang ngược hoặc nằm ngang':'✓ Cảm biến đúng chiều',sai?'xau':'tot');$('cn1').disabled=sai||!$('mt').checked}else $('cn1').disabled=buoc==2&&!j.ok;
if(buoc==3){if(j.cap==1){daDo=1;const dem=j.cs==1;chu('c3s',dem?j.cd:'Giữ yên');$('c3s').style.fontSize=dem?'':'60px';const n=j.cl+'/'+j.cn;if($('c3c').dataset.n!=n){$('c3c').dataset.n=n;$('c3c').replaceChildren(...Array.from({length:j.cl},(_,i)=>{const e=document.createElement('i');if(i<j.cn)e.className='co';return e}))}
chu('c3b',dem?'Buông điện thoại, dùng hai tay đỡ bà.':j.dg?'Bà đang động, giữ yên thêm chút.':`Đang đo, đã được ${j.cn} trên ${j.cl} lần.`,!dem&&j.dg?'xau':'');nut(0,0,['Hủy',huy])}
else if(!j.ok){chu('c3s','!');chu('c3b','Mất cảm biến, kiểm tra dây rồi đo lại.','xau');nut(['Đo lại',()=>mo(2)],0,['Đóng',huy])}
else if(daDo==1){daDo=2;if(j.cho){mo(5);chu('c5',so(j.lg))}else if(j.cs==3){if(j.cq){$('c3s').style.fontSize='60px';chu('c3s','Xong');chu('c3b',`Khớp với lần trước, chỉ khác ${so(j.lg)}. Máy bắt đầu canh.`,'tot');nut(['Đóng',dong],0,0)}else mo(4)}
else{$('c3s').style.fontSize='60px';chu('c3s','Chưa được');chu('c3b',LY[j.lo]||LY[0],'xau');nut(['Đo lại',()=>mo(j.lo==3?1:2)],0,['Đóng',huy])}}}
if(buoc==4){const a=j.r-j.br,b=j.f-j.bf;let t='Đang chờ bạn nghiêng người bà sang phải...',l='';if(Math.hypot(a,b)>8){if(a>0&&Math.abs(b)<a*.6){t='✓ Máy thấy nghiêng phải. Đúng rồi.';l='tot'}else if(a<0&&Math.abs(b)<-a*.6){t='✕ Máy thấy nghiêng trái. Nếu bạn vừa nghiêng phải thì cảm biến bị lắp ngược mặt.';l='xau'}else{t='✕ Máy thấy gập trước hoặc ngả sau. Nếu bạn vừa nghiêng phải thì cảm biến lệch khỏi giữa ngực.';l='xau'}}if(l||!$('c4').className.includes('tot'))chu('c4',t,l)}}
function lich(h){$('ls').hidden=!h.length;$('tr').hidden=!!h.length;$('lb').replaceChildren(...h.map(e=>{const tr=document.createElement('tr');
const n=e[0]?new Date(e[0]*1000).toLocaleString('vi-VN',{day:'2-digit',month:'2-digit',hour:'2-digit',minute:'2-digit'}):'không rõ giờ';
[n+(e[7]&1?'':' (chỉ đo)')+(e[7]&2?'':' (đeo trán)'),(e[1]/60).toFixed(1).replace('.',','),e[2]+'%',e[3],e[4],e[6]+'°'].forEach(t=>{const d=document.createElement('td');d.textContent=t;tr.append(d)});return tr}))}
// ----- Mo hinh 3D. He truc: X trai, Y len, Z truoc mat (tay phai) -----
const cv=$('c3'),cx=cv.getContext('2d');let ga=.55,gb=.2,ma=ga,mb=gb,u=[0,1,0],quay=0;
document.querySelectorAll('.nut button').forEach(b=>b.onclick=()=>{ma=+b.dataset.a;mb=+b.dataset.b});
let keo=null;cv.onpointerdown=e=>{keo=[e.clientX,e.clientY];cv.setPointerCapture(e.pointerId)};cv.onpointerup=cv.onpointercancel=()=>keo=null;
cv.onpointermove=e=>{if(!keo)return;ma+=(e.clientX-keo[0])*.012;mb=kep(mb+(e.clientY-keo[1])*.01,-.9,1.2);ga=ma;gb=mb;keo=[e.clientX,e.clientY]};
function xoay(u,y){const n=Math.hypot(...u)||1,[a,b,c]=u.map(v=>v/n),k=1/Math.max(.05,1+b),x=-c,z=a,C=Math.cos(y),S=Math.sin(y);
return p=>{const X=(1-z*z*k)*p[0]-z*p[1]+x*z*k*p[2],Y=z*p[0]+(1-(x*x+z*z)*k)*p[1]-x*p[2],Z=x*z*k*p[0]+x*p[1]+(1-x*x*k)*p[2];return[C*X+S*Z,Y,-S*X+C*Z]}}
const M=[],eli=(o,s,nu,nv,mau)=>{const P=(i,j)=>{const t=Math.PI*i/nv,f=2*Math.PI*j/nu;return[o[0]+s[0]*Math.sin(t)*Math.sin(f),o[1]+s[1]*Math.cos(t),o[2]+s[2]*Math.sin(t)*Math.cos(f)]};
for(let i=0;i<nv;i++)for(let j=0;j<nu;j++){const v=[P(i,j),P(i+1,j),P(i+1,j+1),P(i,j+1)],m=[0,1,2].map(k=>(v[0][k]+v[1][k]+v[2][k]+v[3][k])/4);M.push({v,m,mau:typeof mau=='function'?mau(m):mau})}};
const dai=(m,k)=>m[1]>.78&&m[1]<.96?'bang':k;
eli([0,.86,0],[.56,.56,.33],20,18,m=>dai(m,'ao'));eli([0,.36,0],[.47,.5,.34],18,12,m=>dai(m,'ao'));
for(const k of[1,-1]){eli([.55*k,1.15,0],[.17,.18,.18],10,8,'ao');eli([.65*k,.74,.02],[.115,.44,.13],10,10,'tay')}
eli([0,1.45,0],[.13,.2,.14],10,6,'da');eli([0,1.86,.03],[.25,.33,.29],14,12,m=>m[1]>1.99||(m[2]<-.02&&m[1]>1.72)?'toc':'da');eli([0,1.83,.32],[.045,.07,.06],6,4,'da');
eli([0,.87,.33],[.12,.12,.05],6,4,'chip');
const MAU={da:[226,190,164],toc:[92,98,98],bang:[31,90,75],bang2:[173,63,26],ao:[176,199,207],tay:[196,212,218],chip:[24,40,60]};
function hinh(){requestAnimationFrame(hinh);if(!cv.offsetParent)return;const W=cv.clientWidth,H=cv.clientHeight,D=Math.min(2,devicePixelRatio||1);
if(cv.width!=W*D|0||cv.height!=H*D|0){cv.width=W*D|0;cv.height=H*D|0}
const j=j0;ga+=(ma-ga)*.15;gb+=(mb-gb)*.15;if(j&&j.ok){for(let i=0;i<3;i++)u[i]+=(j.u[i]-u[i])*.3;quay+=(j.w-quay)*.3}
cx.setTransform(D,0,0,D,0,0);cx.clearRect(0,0,W,H);const R=H*.32,OY=H*.87,ca=Math.cos(ga),sa=Math.sin(ga),cb=Math.cos(gb),sb=Math.sin(gb);
const n=p=>{const x=ca*p[0]+sa*p[2],z=-sa*p[0]+ca*p[2];return[W/2+R*x,OY-R*(cb*p[1]-sb*z),sb*p[1]+cb*z]};
const net=(a,b,m,d,g)=>{cx.beginPath();cx.moveTo(a[0],a[1]);cx.lineTo(b[0],b[1]);cx.strokeStyle=m;cx.lineWidth=d;cx.setLineDash(g||[]);cx.stroke();cx.setLineDash([])};
const chu=(t,p,m)=>{cx.font='600 14px system-ui';cx.textAlign='center';cx.textBaseline='middle';cx.lineWidth=4;cx.strokeStyle='#fff';cx.strokeText(t,p[0],p[1]);cx.fillStyle=m;cx.fillText(t,p[0],p[1])};
const T=[['X',[1.1,0,0],'#b0392b',.62],['Y',[0,1.55,0],'#1f7a4d',.85],['Z',[0,0,1.15],'#2b5fae',.33]],G0=v=>[v[0],v[1]+.9,v[2]];
[[[-1,0,0],[1,0,0]],[[0,0,-.8],[0,0,.8]],[[0,0,0],[0,2.45,0]]].forEach(a=>net(n(a[0]),n(a[1]),'#c9d4ce',1.5,[4,4]));
const F=xoay(u,-quay*Math.PI/180),sang=j&&j.hb&&j.en&&j.d>j.on;
const mat=M.map(o=>{const v=o.v.map(p=>n(F(p)));return{v,z:n(F(o.m))[2],o}}).sort((a,b)=>a.z-b.z);
for(const{v,o}of mat){const s=(v[2][0]-v[0][0])*(v[3][1]-v[1][1])-(v[2][1]-v[0][1])*(v[3][0]-v[1][0]);if(s>=0)continue;
const a=F(o.v[0]),b=F(o.v[2]),c=F(o.v[1]),e=F(o.v[3]),p=[0,1,2].map(k=>b[k]-a[k]),q=[0,1,2].map(k=>e[k]-c[k]),N=n([p[1]*q[2]-p[2]*q[1],p[2]*q[0]-p[0]*q[2],p[0]*q[1]-p[1]*q[0]]),nx=(N[0]-W/2)/R,ny=(OY-N[1])/R,nz=N[2],l=Math.hypot(nx,ny,nz)||1,L=.66+.34*Math.max(0,(-.35*nx+.55*ny+.75*nz)/l);
const m=MAU[o.mau=='bang'&&sang?'bang2':o.mau].map(k=>k*L|0);cx.fillStyle=cx.strokeStyle=`rgb(${m})`;cx.lineWidth=.8;cx.beginPath();v.forEach((p,i)=>i?cx.lineTo(p[0],p[1]):cx.moveTo(p[0],p[1]));cx.closePath();cx.fill();cx.stroke()}
if(j&&j.hb){const G=xoay(j.bu,0);cx.strokeStyle='rgba(31,122,77,.85)';cx.lineWidth=2.5;
const ve2=(f,k)=>{cx.beginPath();for(let i=0;i<=k;i++){const p=n(G(f(i/k)));i?cx.lineTo(p[0],p[1]):cx.moveTo(p[0],p[1])}cx.stroke()},P2=2*Math.PI;
ve2(t=>[.6*Math.sin(P2*t),.72+.72*Math.cos(P2*t),0],40);ve2(t=>[0,.72+.72*Math.cos(P2*t),.37*Math.sin(P2*t)],40);ve2(t=>[.28*Math.sin(P2*t),1.86+.36*Math.cos(P2*t),.03],30);ve2(t=>[-.74+1.48*t,1.18,0],1);ve2(t=>[0,2.35*t,0],1)}
T.forEach(a=>{const L=a[1].map(v=>v*a[3]);net(n(F(G0(L))),n(F(G0(a[1]))),a[2],3);chu(a[0],n(F(G0(a[1].map(v=>v*1.1)))),a[2])});
chu('Phải',n(F([-1,.62,0])),'#52635c')}
hinh();
function noi(){const w=ws=new WebSocket('ws://'+location.host+'/ws');cuoi=Date.now();
w.onopen=()=>w.send('hi '+Math.floor(Date.now()/1000));
w.onmessage=e=>{cuoi=Date.now();const j=JSON.parse(e.data);j.k=='h'?lich(j.h):ve(j)};
w.onclose=()=>{if(w!==ws)return;loi('Mất kết nối, đang nối lại...');setTimeout(noi,1000)}}
setInterval(()=>{if(ws&&Date.now()-cuoi>4000){const w=ws;ws=null;w.close();loi('Mất kết nối, đang nối lại...');noi()}},1000);noi();
</script></body></html>)HTML";


// 0 chua tap, 1 dung, 2 lech dang cho, 3 rung, 4 rung + coi, 5 nghi, 6 khan
int trangThai() {
  if (khanT > 0) return 6;
  if (!running) return !tuDongBat || !ch.hasBest || capMode || choNhan ? 0 : tamNgung ? 8 : 7;
  if (coach.cue) return coach.sound && coach.cueT >= (coach.vibrate ? coach.soundAfterS : 0) ? 4 : 3;
  if (coach.restT > 0) return 5;
  return doLech() > ch.on ? 2 : 1;
}

// Xu ly lenh tu trang web. Chi chay trong loop() nen khong tranh chap voi viec do goc.
void lamLenh(const char *c) {
  char k[8]; float v; unsigned long gio;
  if (!strcmp(c, "stop")) { capMode = 0; testT = -1; khanT = 0; tamNgung = tuDongBat; daXacNhan = choNhan = false; stopRun(tuDongBat ? "Đã tạm ngừng canh" : "Đã dừng"); }
  else if (!strcmp(c, "tiep")) { tamNgung = false; choDeo.t = 0; hoanT = 0; note = "Đã bật canh, chờ bà về vị trí chuẩn"; }
  else if (!strcmp(c, "can")) batDauCan(false);
  else if (!strcmp(c, "xn")) batDauCan(true);
  else if (!strcmp(c, "huy")) { if (capMode) capMode = 0; choNhan = false; hoanT = 0; note = coChuanCu ? "Đã hủy, vị trí chuẩn cũ vẫn giữ" : "Đã hủy"; }
  else if (!strcmp(c, "nhan")) { if (choNhan) { luuGoc(choU); dungTuThe(choU); note = "Đã dùng vị trí mới"; bip(2); } }
  else if (!strcmp(c, "khoiphuc")) {
    if (coDuPhong && !capMode) {
      if (running) stopRun("");
      Vec u = duPhongU; bool co = coChuanCu; Vec cu = gocU;
      gocU = u; coChuanCu = true; luuVec("chuan", gocU);
      coDuPhong = co; if (co) { duPhongU = cu; luuVec("chuan0", cu); } else nho.remove("chuan0");
      datChuan(gocU); ch.best = 0; ch.hasBest = ch.enabled = true; daXacNhan = choNhan = false;
      note = "Đã khôi phục vị trí chuẩn trước đó";
    }
  }
  else if (!strcmp(c, "usual")) { if (ch.hasBest) startCapture(2); else note = "Hãy căn chỉnh cho bà trước"; }
  else if (!strcmp(c, "start")) { if (!running) { dangTuDong = false; startRun(); } }
  else if (!strcmp(c, "test")) { if (dangTuDong) stopRun("");
    if (!running && !capMode) { testT = 0; note = "Đang thử rung rồi còi"; } }
  else if (!strcmp(c, "xoals")) { buoiSo = 0; nho.remove("buoi"); guiLichSu = true; }
  else if (sscanf(c, "hi %lu", &gio) == 1) { if (gio > 1700000000UL) gioLech = gio - millis() / 1000; guiLichSu = true; }
  else if (sscanf(c, "set %7s %f", k, &v) == 2 && v == v) {
    if (!strcmp(k, "v")) coach.vibrate = v > 0;
    else if (!strcmp(k, "b")) coach.sound = v > 0;
    else if (!strcmp(k, "a")) coach.soundAfterS = constrain(v, 0.0f, 6.0f);
    else if (!strcmp(k, "h")) {
      if (dangTuDong) stopRun("Đã đổi hướng nhắc");
      if (running) { note = "Dừng buổi tập trước khi đổi hướng nhắc"; return; }
      uint8_t moi = v > 0;
      if (moi != huong) {
        huong = moi;
        if (ch.src != 2) { ch.src = 0; ch.on = 8; ch.off = 4; ch.enabled = ch.hasBest; }  // so do cu tinh theo huong khac
      }
    }
    else if (!strcmp(k, "td")) {
      tuDongBat = v > 0; tamNgung = false; nho.putBool("td", tuDongBat);
      if (dangTuDong) stopRun("Đã tắt tự canh");
      if (tuDongBat && coChuanCu) ch.hasBest = ch.enabled = true;
      return;
    }
    else if (!strcmp(k, "ck")) {
      coiKieu = (uint8_t)constrain(v, 0.0f, 2.0f);
      coiKichThap = coiKieu ? coiKieu == 2 : coiTuNhan;
      nho.putUChar("coi", coiKieu);
      quiet();
      return;
    }
    else if (!strcmp(k, "dl")) coach.delayS = constrain(v, 1.0f, 5.0f);
    else if (!strcmp(k, "p")) power = (int)constrain(v, 80.0f, 255.0f);
    else if (!strcmp(k, "m")) sessionMaxS = 60 * constrain(v, 1.0f, 15.0f);
    else if (!strcmp(k, "on") || !strcmp(k, "off")) {
      if (k[1] == 'n') { ch.on = constrain(v, 4.0f, 30.0f); ch.off = min(ch.off, ch.on - 2); }
      else ch.off = constrain(v, 1.0f, ch.on - 2);
      ch.src = 2; ch.enabled = ch.hasBest;
    } else return;
    caiDatDoi = true; tDoi = millis();
  }
}

// May chu web + WebSocket (co san trong bo thu vien ESP32). Chay o tac vu rieng.
struct MayChu {
  static inline httpd_handle_t h = nullptr;
  static inline QueueHandle_t hang = nullptr;
  static inline std::atomic<bool> ban{false};
  struct Lenh { char c[40]; };

  static esp_err_t trang(httpd_req_t *q) {
    httpd_resp_set_type(q, "text/html; charset=utf-8");
    httpd_resp_set_hdr(q, "Cache-Control", "no-store");
    return httpd_resp_send(q, PAGE, sizeof(PAGE) - 1);
  }
  static esp_err_t csv(httpd_req_t *q) {
    if (running) { httpd_resp_set_status(q, "409 Conflict"); return httpd_resp_sendstr(q, "Hay bam Dung truoc khi tai"); }
    httpd_resp_set_type(q, "text/csv");
    httpd_resp_set_hdr(q, "Content-Disposition", "attachment; filename=buoi_tap.csv");
    char o[600]; int n = snprintf(o, sizeof o, "giay,lech_so_voi_chuan,nghieng_phai,truoc_sau,dang_nhac\n");
    for (int i = 0; i < logc; i++) {
      n += snprintf(o + n, sizeof o - n, "%d,%d,%d,%d,%d\n", i, logv[i].d, logv[i].r, logv[i].f, logv[i].cue);
      if (n > 560) { if (httpd_resp_send_chunk(q, o, n) != ESP_OK) return ESP_FAIL; n = 0; }
    }
    if (n) httpd_resp_send_chunk(q, o, n);
    return httpd_resp_send_chunk(q, nullptr, 0);
  }
  static esp_err_t ws(httpd_req_t *q) {
    if (q->method == HTTP_GET) return ESP_OK;             // bat tay xong
    httpd_ws_frame_t f = {};
    esp_err_t e = httpd_ws_recv_frame(q, &f, 0);
    if (e != ESP_OK) return e;
    Lenh l = {};
    if (f.len >= sizeof l.c) return ESP_FAIL;             // lenh qua dai: dong ket noi
    if (f.len) {
      f.payload = (uint8_t *)l.c;
      e = httpd_ws_recv_frame(q, &f, f.len);
      if (e != ESP_OK) return e;
    }
    if (f.type == HTTPD_WS_TYPE_TEXT) {
      if (!strcmp(l.c, "stop")) xQueueSendToFront(hang, &l, pdMS_TO_TICKS(50));
      else xQueueSend(hang, &l, pdMS_TO_TICKS(50));
    }
    return ESP_OK;
  }
  static void phat(void *p) {                             // chay trong tac vu may chu
    char *s = (char *)p;
    int fd[8]; size_t n = 8;
    if (httpd_get_client_list(h, &n, fd) == ESP_OK)
      for (size_t i = 0; i < n; i++)
        if (httpd_ws_get_fd_info(h, fd[i]) == HTTPD_WS_CLIENT_WEBSOCKET) {
          httpd_ws_frame_t f = {};
          f.type = HTTPD_WS_TYPE_TEXT; f.payload = (uint8_t *)s; f.len = strlen(s);
          if (httpd_ws_send_frame_async(h, fd[i], &f) != ESP_OK) httpd_sess_trigger_close(h, fd[i]);
        }
    free(s);
    ban = false;
  }
  static bool gui(const char *s) {                        // bo qua neu goi truoc chua gui xong
    if (!h || ban) return false;
    char *c = strdup(s);
    if (!c) return false;
    ban = true;
    if (httpd_queue_work(h, phat, c) != ESP_OK) { free(c); ban = false; return false; }
    return true;
  }
  static void batDau() {
    hang = xQueueCreate(12, sizeof(Lenh));
    httpd_config_t c = HTTPD_DEFAULT_CONFIG();
    c.stack_size = 6144; c.lru_purge_enable = true; c.send_wait_timeout = 2; c.recv_wait_timeout = 3;
    if (httpd_start(&h, &c) != ESP_OK) { h = nullptr; return; }
    httpd_uri_t u = {};
    u.method = HTTP_GET;
    u.uri = "/"; u.handler = trang; httpd_register_uri_handler(h, &u);
    u.uri = "/csv"; u.handler = csv; httpd_register_uri_handler(h, &u);
    u.uri = "/ws"; u.handler = ws; u.is_websocket = true; httpd_register_uri_handler(h, &u);
  }
  static void docLenh() { Lenh l; while (hang && xQueueReceive(hang, &l, 0) == pdTRUE) lamLenh(l.c); }
};

void guiTrangThai() {
  if (MayChu::ban) return;
  static char b[1700];
  if (guiLichSu) {
    int n = snprintf(b, sizeof b, "{\"k\":\"h\",\"h\":[");
    for (int i = 0; i < buoiSo; i++) {
      const Buoi &e = buoi[i];
      n += snprintf(b + n, sizeof b - n, "%s[%lu,%u,%u,%u,%u,%u,%d,%u]", i ? "," : "", (unsigned long)e.luc, e.giay, e.dung, e.nhac, e.sua, e.hut, e.goc, e.coNhac);
    }
    snprintf(b + n, sizeof b - n, "]}");
    if (MayChu::gui(b)) guiLichSu = false;
    return;
  }
  float r = head.t.right(), f = head.t.fwd();
  snprintf(b, sizeof b,
    "{\"k\":\"s\",\"ok\":%d,\"n\":\"%s\",\"r\":%.1f,\"f\":%.1f,\"d\":%.1f,\"hb\":%d,\"br\":%.1f,\"bf\":%.1f,\"en\":%d,"
    "\"on\":%.0f,\"off\":%.0f,\"src\":%d,\"run\":%d,\"cap\":%d,\"cue\":%d,\"g\":%.0f,\"T\":%.0f,\"q\":%u,\"x\":%u,\"y\":%u,"
    "\"u\":[%.3f,%.3f,%.3f],\"bu\":[%.3f,%.3f,%.3f],\"w\":%.0f,\"h\":%d,\"cu\":%d,\"tt\":%d,\"o\":%d,\"ck\":%d,\"ct\":%d,\"td\":%d,\"dt\":%d,\"cs\":%d,\"cd\":%d,\"cn\":%d,\"cl\":%d,\"lo\":%d,\"dg\":%d,\"cq\":%d,\"cho\":%d,\"lg\":%.1f,\"xn\":%d,\"dp\":%d,\"z\":%d,\"v\":%d,\"b\":%d,\"a\":%.0f,\"p\":%d,\"dl\":%.1f,\"m\":%.0f}",
    head.ok(), note.c_str(), r, f, ch.hasBest ? doLech() : 0.0f, ch.hasBest, chuanR, chuanF, ch.enabled, ch.on, ch.off, ch.src, running, capMode,
    coach.cue, coach.totalS > 0 ? 100 * coach.goodS / coach.totalS : 0.0f, coach.totalS, coach.cues, coach.fixed, coach.missed,
    head.t.u.x, head.t.u.y, head.t.u.z, chuanU.x, chuanU.y, chuanU.z, quay, huong, coChuanCu, trangThai(), oled.co, coiKieu, coiTuNhan, tuDongBat, dangTuDong,
    cc.tt, (int)ceilf(cc.t), cc.dat, cc.soLan, cc.lyDo, cc.dangDong(), canNhanh, choNhan, lechGoc, daXacNhan, coDuPhong,
    daCan, coach.vibrate, coach.sound, coach.soundAfterS, power, coach.delayS, sessionMaxS / 60);
  MayChu::gui(b);
}

void button() {
  static bool was = false, longDone = false;
  static uint32_t t0 = 0;
  bool d = digitalRead(P_BTN) == LOW;
  uint32_t now = millis();
  if (d && !was) { t0 = now; longDone = khanT > 0; khanT = 0; if (running) { tamNgung = tuDongBat; daXacNhan = false; stopRun("Đã dừng bằng nút"); longDone = true; } }
  if (d && !longDone && now - t0 > 1500) { longDone = true; batDauCan(coChuanCu); }
  if (!d && was && !longDone && now - t0 > 40) { if (tuDongBat && ch.hasBest) tamNgung = !tamNgung; else startRun(); }
  was = d;
}

bool apOk = false;

void setup() {
  pinMode(P_MOT, OUTPUT); 
  // Module kich THAP tu giu chan I/O o muc cao; kich CAO thi khong
  pinMode(P_BUZ, INPUT_PULLDOWN); delay(5);
  coiKichThap = digitalRead(P_BUZ) == HIGH;
  coiTuNhan = coiKichThap;
  nho.begin("nhactuthe", false);
  coiKieu = nho.getUChar("coi", 0);
  if (coiKieu) coiKichThap = coiKieu == 2;
  pinMode(P_LED, OUTPUT);
  analogWrite(P_MOT, 0);  // motor dung kenh PWM 0
  if (BUZZER_PASSIVE) ledcAttachChannel(P_BUZ, TONE_HZ, 10, 2);  // kenh 2: bo dinh thoi khac motor
  quiet();
  pinMode(P_BTN, INPUT_PULLUP);
  Wire.begin(P_SDA, P_SCL, 100000);
  Wire.setTimeOut(10);
  delay(100);
  docBoNho();
  head.begin();
  oled.batDau();
  Serial.begin(115200);
#if ARDUINO_USB_CDC_ON_BOOT
  Serial.setTxTimeoutMs(0);                      // khong cho may tinh doc, tranh lam cham viec do
#endif
  WiFi.persistent(false);
  WiFi.mode(WIFI_AP);
  apOk = WiFi.softAP(AP_SSID, AP_PASS, 6);       // kenh 6
  WiFi.setTxPower(WIFI_POWER_8_5dBm);            // nhieu bo C3 SuperMini phat loi o cong suat toi da
  MayChu::batDau();
}

void loop() {
  static uint32_t last = micros(), lastVib = 0, lastInit = 0, lastGui = 0;
  MayChu::docLenh();
  button();
  uint32_t us = micros();
  if (us - last < 20000) return;  // 50 Hz
  float dt = fminf((us - last) * 1e-6f, 0.1f);
  last = us;
  uint32_t now = millis();

  bool vibNow = running && coach.motorOn();
  if (vibNow || testT >= 0) lastVib = now;
  bool useAcc = now - lastVib > 100 || lastVib == 0;
  head.read(dt, useAcc);
  if (head.ok()) {   // toc do quay quanh truc thang dung; bo qua duoi 1 do/s de bot troi
    Vec w = head.tocDo();
    float q = -(w.x * head.t.u.x + w.y * head.t.u.y + w.z * head.t.u.z) * 57.29578f;
    if (capMode == 1 && cc.tt == CanChinh::DO && !cc.dangDong()) quayBu += (q - quayBu) * dt;   // dau yen: tim sai so quay
    q -= quayBu;
    if (fabsf(q) > 1) quay = constrain(quay + q * dt, -180.0f, 180.0f);
  }

  if (!head.ok()) {
    if (running) stopRun("Mất cảm biến: đã tắt rung");
    if (capMode) { capMode = 0; note = "Mất cảm biến khi đang đo"; }
    if (now - lastInit > 1000) {
      lastInit = now;
      if (head.fails >= 5) head.begin();
    }
  }
  if (capMode == 1) {
    int truoc = (int)ceilf(cc.t), datTruoc = cc.dat; uint8_t ttTruoc = cc.tt;
    cc.step(dt, head.t.u);
    if (cc.tt == CanChinh::DEM && ttTruoc == CanChinh::DEM && (int)ceilf(cc.t) != truoc) bip(1);
    if (cc.tt == CanChinh::DO) {
      if (cc.dat > datTruoc) bip(1);
      note = cc.dangDong() ? "Bà đang động, giữ yên thêm chút" : "Đang đo, giữ yên";
    }
    if (cc.tt == CanChinh::XONG || cc.tt == CanChinh::HONG) xongCan();
  }
  else if (capMode) {
    capT += dt; capN++;
    float gr = head.t.right();
    sH += capMode == 2 ? doLech() : gr;
    capMin = min(capMin, gr); capMax = max(capMax, gr);
    ba[0] += head.lastA.x; ba[1] += head.lastA.y; ba[2] += head.lastA.z;
    if (capT >= capLen) finishCapture();
  }
  if (running) {
    float d = doLech();
    Vec w = head.tocDo();
    coach.step(dt, ch, d, sqrtf(w.x * w.x + w.y * w.y + w.z * w.z) > 1.0f);   // ~57 do/giay
    sGoc += head.t.right() - chuanR; nGoc++;
    logT += dt;
    if (logT >= 1 && logc < LOGN) {
      logT -= 1;
      logv[logc++] = Row{i8(d), i8(head.t.right()), i8(head.t.fwd()), (uint8_t)coach.cue};
    }
    if (khan.step(dt, gocGiua(head.t.u, chuanU))) {
      stopRun("Kiểm tra bà ngay: thân nghiêng trên 50°");
      khanT = 10; daXacNhan = false;
    }
    else if (dangTuDong) {
      if (coach.lienTiep >= 3) { coach.lienTiep = 0; coach.restT = 60; }   // chua sua duoc 3 lan: cho nghi 1 phut roi canh tiep
      if (coach.totalS >= 900) { luuBuoi(); coach.totalS = coach.goodS = 0; coach.cues = coach.fixed = coach.missed = 0; sGoc = 0; nGoc = 0; }
    }
    else if (coach.lienTiep >= 3) stopRun("Đã dừng: 3 lần liền bà chưa sửa được, cho bà nghỉ");
    else if (coach.totalS >= sessionMaxS) stopRun("Hết giờ, cho bà nghỉ");
  }
  if (hoanT > 0) hoanT -= dt;
  if (!running && tuDongBat && !tamNgung && ch.hasBest && ch.enabled && !capMode && testT < 0 && khanT <= 0 && head.ok() && head.t.san() && !choNhan && hoanT <= 0) {
    // chua xac nhan lan deo nay: phai khop ban goc trong 4 do moi tu canh
    if (choDeo.step(dt, gocGiua(head.t.u, chuanU) < (daXacNhan ? ch.on : LECH_DEO))) { daXacNhan = dangTuDong = true; startRun(); }
  } else choDeo.t = 0;
  if (testT >= 0) { testT += dt; if (testT > 1.4f) { testT = -1; note = "Đã thử xong"; } }

  bool m = (running && coach.motorOn()) || (testT >= 0 && testT < 0.6f);
  analogWrite(P_MOT, m ? power : 0);
  if (khanT > 0) khanT -= dt;
  beep((running && coach.beepOn()) || testT > 1.0f || (khanT > 0 && fmodf(khanT, 1.0f) < 0.5f) || bipBat(dt));
  // Man hinh: ve lai 4 lan/giay; khong co man hinh thi 3 giay thu lai mot lan
  if (!oled.co) {
    if (now - oled.tThu > 3000) { oled.tThu = now; oled.batDau(); }
  } else if (oled.trang > 3 && now - oled.tVe > 250) {
    oled.tVe = now;
    float d = ch.hasBest ? doLech() : head.t.right();
    int g = (int)lroundf(d);
    if (khanT > 0) oledVe(M_KHAN, 0, false, false);
    else if (!head.ok()) oledVe(M_LOI, 0, false, false);
    else if (capMode == 1) oledVe(M_GIU, cc.tt == CanChinh::DEM ? (int)ceilf(cc.t) : cc.dat, true, false);
    else if (capMode) oledVe(capMode == 2 ? M_NGOI : M_GIU, (int)ceilf(capLen - capT), true, false);
    else if (!running) oledVe(ch.enabled ? M_SAN : M_CHUA, g, true, true);
    else oledVe(coach.cue ? M_SUA : coach.restT > 0 ? M_NGHI : d > ch.on ? M_LECH : M_TOT, g, true, true);
    oled.trang = 0;
  } else oled.guiMotTrang();
  static uint32_t tIn = 0;
  if (now - tIn >= 3000) {
    tIn = now;
    if (Serial.availableForWrite() > 120)
      Serial.printf("chay %lu s | khoi dong lai do %d | wifi %s %s kenh %d, %d may vao | web %s | MPU %s | OLED %s | coi kich %s | RAM %lu\n",
                    (unsigned long)(now / 1000), (int)esp_reset_reason(), apOk ? "OK" : "LOI", WiFi.softAPIP().toString().c_str(),
                    (int)WiFi.channel(), (int)WiFi.softAPgetStationNum(), MayChu::h ? "OK" : "LOI", head.ok() ? "OK" : "LOI",
                    oled.co ? "OK" : "khong thay", coiKichThap ? "thap" : "cao", (unsigned long)ESP.getFreeHeap());
  }
  if (now - lastGui >= 60) { lastGui = now; guiTrangThai(); }
  if (caiDatDoi && !running && now - tDoi > 2000) luuCaiDat();
  // LED: sang deu = trong nguong; nhay = loi cam bien
  bool err = !head.ok();
  digitalWrite(P_LED, err ? (now / 200) % 2 : (running && !coach.cue && coach.restT <= 0));
}
#endif
