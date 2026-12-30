/*
  ARM ROBOT - ESP32-S3 DevKitC-1 (BLE) - Manual & Otomatis
  (versi tanpa LED dan OLED)

  Wiring:
    I2C (satu bus)  : SDA = GPIO1, SCL = GPIO2
      - PCA9685 (0x40)  : CH0 Base, CH1 Shoulder, CH2 Elbow, CH3 Gripper (MG90S)
      - TCS34725 (0x29) : sensor warna
    GPIO4 : sensor IR obstacle

  Komunikasi : BLE Nordic UART Service
    Service : 6E400001-B5A3-F393-E0A9-E50E24DCCA9E
    RX      : 6E400002-B5A3-F393-E0A9-E50E24DCCA9E  (HP menulis)
    TX      : 6E400003-B5A3-F393-E0A9-E50E24DCCA9E  (ESP notifikasi)
    Nama BLE: "ArmRobot"

  Protokol (tiap perintah diakhiri newline):
    B<sudut> S<sudut> E<sudut> G<sudut> : gerak sendi (manual)
    H       : home (semua sendi HOME_*, gripper TUTUP)
    M1 / M0 : mode otomatis / manual
    X       : stop (tahan posisi, keluar dari otomatis)

  Balasan ke HP: "Mode: AUTO", "Mode: MANUAL", "STOP", "HOME",
                 "WARNA:Merah", "WARNA?", "SIKLUS n"

  Nilai di bawah HARUS sama dengan nilai di aplikasi HP:
    LIM_MIN, LIM_MAX, GBUKA (G_BUKA), GTUTUP (G_TUTUP)

  Library (Library Manager):
    Adafruit PWM Servo Driver Library, Adafruit TCS34725
*/

#include <Wire.h>
#include <Adafruit_PWMServoDriver.h>
#include <Adafruit_TCS34725.h>
#include <BLEDevice.h>
#include <BLEServer.h>
#include <BLEUtils.h>
#include <BLE2902.h>
#include <Preferences.h>

// Tipe data harus dideklarasikan paling atas (sebelum fungsi apa pun),
// kalau tidak Arduino IDE error: 'Pose' does not name a type
struct Pose { int b, s, e, g; unsigned long hold; };

// ---------- Pin ----------
#define PIN_SDA   1
#define PIN_SCL   2
#define PIN_IR    4

// ---------- Opsi ----------
#define IR_AKTIF_LOW      1  // 1 = modul IR keluaran LOW saat ada objek (umumnya), 0 = HIGH
#define AUTO_TUNGGU_OBJEK 1  // 1 = otomatis menunggu IR melihat objek, 0 = pakai kecerahan sensor warna
#define DEBUG_WARNA       1  // 1 = cetak nilai R G B C ke Serial Monitor (untuk kalibrasi)
#define DEBUG_SENSOR      1  // 1 = cetak status IR + warna ke Serial Monitor tiap 500 ms
#define TUNGGU_OBJEK_DIANGKAT 0  // 0 = setelah menolak, langsung looping lagi; 1 = tunggu objek diangkat dulu
#define KIRIM_IR_KE_HP    1  // 1 = kirim "IR:ADA" / "IR:KOSONG" ke HP saat status IR berubah

// ---------- BLE ----------
#define SERVICE_UUID "6E400001-B5A3-F393-E0A9-E50E24DCCA9E"
#define RX_UUID      "6E400002-B5A3-F393-E0A9-E50E24DCCA9E"
#define TX_UUID      "6E400003-B5A3-F393-E0A9-E50E24DCCA9E"

BLEServer         *pServer = nullptr;
BLECharacteristic *pTx     = nullptr;
volatile bool deviceConnected = false;
volatile bool putusFlag       = false;   // diset oleh callback, diproses di loop()

// ---------- Antrean byte dari BLE (callback -> loop) ----------
#define RB_SIZE 128
volatile uint8_t  rb[RB_SIZE];
volatile uint16_t rbHead = 0, rbTail = 0;

void rbPush(uint8_t ch) {
  uint16_t n = (rbHead + 1) % RB_SIZE;
  if (n != rbTail) { rb[rbHead] = ch; rbHead = n; }   // kalau penuh, byte dibuang
}
bool rbPop(uint8_t &ch) {
  if (rbTail == rbHead) return false;
  ch = rb[rbTail];
  rbTail = (rbTail + 1) % RB_SIZE;
  return true;
}

// ---------- Perangkat I2C ----------
Adafruit_PWMServoDriver pwm(0x40);
Adafruit_TCS34725 tcs(TCS34725_INTEGRATIONTIME_24MS, TCS34725_GAIN_4X);
bool tcsOK  = false;

// ---------- Servo lewat PCA9685 ----------
const uint8_t chans[4] = {0, 1, 2, 3};   // Base, Shoulder, Elbow, Gripper
const int US_MIN = 500;                   // lebar pulsa 0 derajat (us)
const int US_MAX = 2400;                  // lebar pulsa 180 derajat (us)

// Batas sendi lengan
const int LIM_MIN = 10;
const int LIM_MAX = 170;

// Gripper
const int G_BUKA  = 140;   // sudut besar = terbuka (samakan dengan GBUKA di aplikasi)
const int G_TUTUP = 20;    // sudut kecil = tertutup (samakan dengan GTUTUP di aplikasi)
// Batas aman gripper dibuat sedikit lebih lebar supaya angka dari HP tidak terpotong
const int G_MIN   = 5;
const int G_MAX   = 175;

const unsigned long STEP_MS = 15;         // jeda per langkah (makin kecil makin cepat)
const int GRIP_STEP = 10;                 // derajat per langkah gripper

float cur[4]   = {90, 90, 90, (float)G_BUKA};
int   tgt[4]   = {90, 90, 90, G_BUKA};
int   lastW[4] = {-1, -1, -1, -1};

// ---------- Mode ----------
bool autoMode    = false;
bool autoRunning = false;
bool stopped     = false;
bool servoAktif  = false;   // servo diam sampai ada perintah gerak pertama

// ---------- Pose home ----------
const int HOME_B = 90;
const int HOME_S = 90;
const int HOME_E = 90;

// ================= ANGKA KALIBRASI MODE OTOMATIS (masih perkiraan) =================
// Stasiun baca (tempat objek + sensor IR dan TCS34725) ada di sudut Base AMBIL_B.
// Tujuan per warna: urutan merah, hijau, biru. Ubah sesuai tata letak mejamu.
const int AMBIL_B = 0;
const int TARUH_B[3] = {180, 150, 120};   // merah, hijau, biru
const int NAIK_S  = 85;                   // posisi di atas objek
const int NAIK_E  = 150;
const int TURUN_S = 45;                   // posisi ambil / taruh
const int TURUN_E = 140;
const int G_JEPIT = G_TUTUP;              // naikkan (mis. 40) kalau servo gripper berdengung
const char *NAMA_WARNA[3] = {"Merah", "Hijau", "Biru"};

// Ambang warna (kalibrasi dengan DEBUG_WARNA = 1 dan Serial Monitor)
const float RASIO_MERAH = 1.10;
const float RASIO_HIJAU = 1.05;
const float RASIO_BIRU  = 1.05;
const float BATAS_C_MIN = 50;             // kecerahan minimum, di bawah ini dianggap "tidak ada"
const unsigned long T_STABIL = 400;       // objek harus terdeteksi sebegini lama (ms)
const unsigned long T_BACA   = 600;       // lama pengambilan sampel warna (ms)

const int URUTAN_MAX = 9;
Pose urutan[URUTAN_MAX];
int  urutanN = 0;            // jumlah langkah urutan yang sedang dipakai
bool urutanTolak = false;    // true = urutan "hampiri tanpa mencapit lalu pulang"


enum AutoState { AS_HOME, AS_TUNGGU, AS_BACA, AS_JALAN, AS_TOLAK };
AutoState autoState = AS_HOME;

int  seqIdx = 0;
bool waiting = false;
unsigned long waitStart  = 0;
unsigned long stabilStart = 0;
int  jumlahSiklus = 0;

// sampel warna
float sR = 0, sG = 0, sB = 0, sC = 0;
int   sN = 0;
unsigned long bacaStart = 0, bacaLast = 0;

// ---------- Sensor ----------
bool objek = false;                       // hasil sensor IR
uint16_t cr = 0, cg = 0, cb = 0, cc = 0;  // data TCS34725
const char *warnaTxt = "-";

String rxBuf = "";

// =====================================================
void sendBT(const String &s) {
  if (!deviceConnected || pTx == nullptr) return;
  String out = s;
  // +1 = ikut mengirim byte null; extension BluetoothLE membaca string yang diakhiri null
  pTx->setValue((uint8_t *)out.c_str(), out.length() + 1);
  pTx->notify();
}

int clampArm(int v)  { return constrain(v, LIM_MIN, LIM_MAX); }
int clampGrip(int v) { return constrain(v, G_MIN, G_MAX); }

void writeServo(int i, int angle) {
  int us = map(angle, 0, 180, US_MIN, US_MAX);
  pwm.writeMicroseconds(chans[i], us);
}

void setPose(const Pose &p) {
  tgt[0] = constrain(p.b, 0, 180);        // base boleh berputar penuh di mode otomatis
  tgt[1] = clampArm(p.s);
  tgt[2] = clampArm(p.e);
  tgt[3] = clampGrip(p.g);
}

bool atTarget() {
  for (int i = 0; i < 4; i++) if ((int)cur[i] != tgt[i]) return false;
  return true;
}

// g = sudut gripper saat home (G_TUTUP untuk perintah H, G_BUKA untuk mode otomatis)
void goHome(int g) {
  tgt[0] = constrain(HOME_B, 0, 180);
  tgt[1] = clampArm(HOME_S);
  tgt[2] = clampArm(HOME_E);
  tgt[3] = clampGrip(g);
}

// Berhenti di tempat: semua target disamakan dengan posisi sekarang
void stopNow() {
  for (int i = 0; i < 4; i++) tgt[i] = (int)cur[i];
  autoRunning = false;
  waiting = false;
}

void startAuto() {
  autoMode = true;
  autoRunning = true;
  waiting = false;
  stabilStart = 0;
  jumlahSiklus = 0;
  goHome(G_BUKA);          // mode otomatis mulai dengan gripper terbuka
  autoState = AS_HOME;
}

// =====================================================
// Warna
const char *namaWarna(int idx) {
  if (idx >= 0 && idx < 3) return NAMA_WARNA[idx];
  if (idx == -1) return "Lain";
  return "Tidak ada";
}

// ---------- Kalibrasi warna (diajarkan lewat perintah K0 / K1 / K2) ----------
// Disimpan sebagai proporsi warna: rn = R/(R+G+B), gn = G/(R+G+B). Tahan di NVS (tidak hilang saat restart).
Preferences prefs;
float refRN[3] = {0, 0, 0};
float refGN[3] = {0, 0, 0};
bool  refSet[3] = {false, false, false};
const float TOLERANSI = 0.07;             // jarak maksimum ke warna acuan (makin kecil makin ketat)
float lastJarak = -1;                     // untuk debug

bool semuaTerkalibrasi() { return refSet[0] && refSet[1] && refSet[2]; }

void simpanRef(int i) {
  if (!prefs.begin("warna", false)) return;
  prefs.putFloat((String("rn") + i).c_str(), refRN[i]);
  prefs.putFloat((String("gn") + i).c_str(), refGN[i]);
  prefs.putBool((String("ok") + i).c_str(), refSet[i]);
  prefs.end();
}

void muatRef() {
  if (!prefs.begin("warna", true)) return;      // belum pernah disimpan
  for (int i = 0; i < 3; i++) {
    refSet[i] = prefs.getBool((String("ok") + i).c_str(), false);
    refRN[i]  = prefs.getFloat((String("rn") + i).c_str(), 0);
    refGN[i]  = prefs.getFloat((String("gn") + i).c_str(), 0);
  }
  prefs.end();
}

// 0 merah, 1 hijau, 2 biru, -1 tidak dikenali, -2 tidak ada objek
int klasifikasi(float r, float g, float b, float c) {
  lastJarak = -1;
  if (c < BATAS_C_MIN) return -2;
  float sum = r + g + b;
  if (sum <= 0) return -2;

  // sudah diajari ketiga warna: pakai warna acuan terdekat
  if (semuaTerkalibrasi()) {
    float rn = r / sum, gn = g / sum;
    int best = -1;
    float bd = 1e9;
    for (int i = 0; i < 3; i++) {
      float dr = rn - refRN[i], dg = gn - refGN[i];
      float d = sqrtf(dr * dr + dg * dg);
      if (d < bd) { bd = d; best = i; }
    }
    lastJarak = bd;
    return (bd <= TOLERANSI) ? best : -1;
  }

  // belum dikalibrasi: pakai rasio sederhana
  if (r > g * RASIO_MERAH && r > b * RASIO_MERAH) return 0;
  if (g > r * RASIO_HIJAU && g > b * RASIO_HIJAU) return 1;
  if (b > r * RASIO_BIRU  && b > g * RASIO_BIRU)  return 2;
  return -1;
}

bool stasiunAda() {
#if AUTO_TUNGGU_OBJEK
  return objek;
#else
  return tcsOK && cc >= BATAS_C_MIN;
#endif
}

void mulaiBaca() {
  sR = sG = sB = sC = 0;
  sN = 0;
  bacaStart = millis();
  bacaLast = 0;
}

void sampelWarna() {
  if (!tcsOK) return;
  if (millis() - bacaLast < 60) return;
  bacaLast = millis();
  uint16_t r, g, b, c;
  tcs.getRawData(&r, &g, &b, &c);
  sR += r; sG += g; sB += b; sC += c;
  sN++;
}

// Ajarkan warna: taruh objek merah (K0) / hijau (K1) / biru (K2) di depan sensor, lalu kirim perintah
void ajarWarna(int idx) {
  if (!tcsOK) { sendBT("KAL ERR SENSOR"); return; }
  float r = 0, g = 0, b = 0, c = 0;
  int n = 0;
  unsigned long t0 = millis();
  while (millis() - t0 < 600) {
    uint16_t rr, gg, bb, cc2;
    tcs.getRawData(&rr, &gg, &bb, &cc2);
    r += rr; g += gg; b += bb; c += cc2;
    n++;
    delay(60);
  }
  r /= n; g /= n; b /= n; c /= n;
  float sum = r + g + b;
  if (c < BATAS_C_MIN || sum <= 0) {
    sendBT("KAL GAGAL (objek tidak terbaca)");
    Serial.println("KAL GAGAL: objek tidak terbaca (C terlalu kecil)");
    return;
  }
  refRN[idx] = r / sum;
  refGN[idx] = g / sum;
  refSet[idx] = true;
  simpanRef(idx);
  Serial.printf("KAL %s OK: R=%.0f G=%.0f B=%.0f C=%.0f (rn=%.3f gn=%.3f)\n",
                NAMA_WARNA[idx], r, g, b, c, refRN[idx], refGN[idx]);
  sendBT(String("KAL ") + NAMA_WARNA[idx] + " OK");
}

// Susun urutan ambil dan taruh untuk warna w
void bangunUrutan(int w) {
  int tb = TARUH_B[w];
  urutan[0] = {AMBIL_B, NAIK_S,  NAIK_E,  G_BUKA,  400};  // di atas objek
  urutan[1] = {AMBIL_B, TURUN_S, TURUN_E, G_BUKA,  500};  // turun
  urutan[2] = {AMBIL_B, TURUN_S, TURUN_E, G_JEPIT, 1000}; // jepit
  urutan[3] = {AMBIL_B, NAIK_S,  NAIK_E,  G_JEPIT, 500};  // angkat
  urutan[4] = {tb,      NAIK_S,  NAIK_E,  G_JEPIT, 500};  // putar ke tujuan
  urutan[5] = {tb,      TURUN_S, TURUN_E, G_JEPIT, 500};  // turun
  urutan[6] = {tb,      TURUN_S, TURUN_E, G_BUKA,  800};  // lepas
  urutan[7] = {tb,      NAIK_S,  NAIK_E,  G_BUKA,  400};  // angkat
  urutan[8] = {HOME_B,  HOME_S,  HOME_E,  G_BUKA,  800};  // kembali ke home
  urutanN = 9;
  urutanTolak = false;
}

// Warna bukan merah/hijau/biru: lengan menghampiri objek (gripper tetap terbuka,
// TIDAK mencapit), lalu naik dan kembali ke home
void bangunUrutanTolak() {
  urutan[0] = {AMBIL_B, NAIK_S,  NAIK_E,  G_BUKA, 400};  // di atas objek
  urutan[1] = {AMBIL_B, TURUN_S, TURUN_E, G_BUKA, 600};  // menghampiri, tanpa mencapit
  urutan[2] = {AMBIL_B, NAIK_S,  NAIK_E,  G_BUKA, 400};  // naik lagi
  urutan[3] = {HOME_B,  HOME_S,  HOME_E,  G_BUKA, 800};  // kembali ke home
  urutanN = 4;
  urutanTolak = true;
}

void putuskanWarna() {
  if (!tcsOK || sN == 0) {
    warnaTxt = "(sensor?)";
    sendBT("SENSOR WARNA ERR");
    waitStart = millis();
    autoState = AS_TOLAK;
    return;
  }
  float r = sR / sN, g = sG / sN, b = sB / sN, c = sC / sN;
  cr = (uint16_t)r; cg = (uint16_t)g; cb = (uint16_t)b; cc = (uint16_t)c;
  int w = klasifikasi(r, g, b, c);
  warnaTxt = namaWarna(w);

#if DEBUG_WARNA
  Serial.printf("Warna: R=%.0f G=%.0f B=%.0f C=%.0f rn=%.3f gn=%.3f jarak=%.3f -> %s (sampel %d)%s\n",
                r, g, b, c, (r + g + b) > 0 ? r / (r + g + b) : 0, (r + g + b) > 0 ? g / (r + g + b) : 0,
                lastJarak, warnaTxt, sN, semuaTerkalibrasi() ? " [terkalibrasi]" : " [belum dikalibrasi]");
#endif

  if (w >= 0) {
    bangunUrutan(w);
    seqIdx = 0;
    waiting = false;
    setPose(urutan[0]);
    sendBT(String("WARNA:") + warnaTxt);
    autoState = AS_JALAN;
  } else {
    // bukan merah/hijau/biru: tetap menghampiri, tidak mencapit, lalu pulang ke home
    bangunUrutanTolak();
    seqIdx = 0;
    waiting = false;
    setPose(urutan[0]);
    sendBT("WARNA?");
    autoState = AS_JALAN;
  }
}

// =====================================================
void handleCommand(String line) {
  line.trim();
  if (line.length() == 0) return;
  Serial.print("CMD: ");
  Serial.println(line);

  char c = toupper(line.charAt(0));
  int val = line.substring(1).toInt();

  // servo baru diaktifkan setelah ada perintah gerak
  if (c == 'H' || c == 'B' || c == 'S' || c == 'E' || c == 'G' || (c == 'M' && val == 1)) {
    servoAktif = true;
  }

  switch (c) {
    case 'M':
      stopped = false;
      if (val == 1) { startAuto(); sendBT("Mode: AUTO"); }
      else { autoMode = false; stopNow(); sendBT("Mode: MANUAL"); }
      break;
    case 'X':
      stopNow();
      autoMode = false;        // STOP selalu kembali ke manual
      stopped = true;
      sendBT("STOP");
      break;
    case 'H':
      if (!autoMode) { stopped = false; goHome(G_TUTUP); sendBT("HOME"); }
      break;
    case 'K':                  // K0 = ajari merah, K1 = hijau, K2 = biru, K9 = hapus kalibrasi
      if (autoMode) { sendBT("KAL: pakai mode manual"); break; }
      if (val >= 0 && val <= 2) ajarWarna(val);
      else if (val == 9) {
        for (int i = 0; i < 3; i++) { refSet[i] = false; simpanRef(i); }
        sendBT("KAL DIHAPUS");
      }
      break;
    case 'B': if (!autoMode) { stopped = false; tgt[0] = clampArm(val); }  break;
    case 'S': if (!autoMode) { stopped = false; tgt[1] = clampArm(val); }  break;
    case 'E': if (!autoMode) { stopped = false; tgt[2] = clampArm(val); }  break;
    case 'G': if (!autoMode) { stopped = false; tgt[3] = clampGrip(val); } break;
    default: break;
  }
}

// Data masuk dari BLE bisa terpotong-potong, jadi dikumpulkan per baris
void feedChar(char ch) {
  if (ch == '\0') return;   // extension BluetoothLE menambah byte null di akhir string
  if (ch == '\n' || ch == '\r') {
    if (rxBuf.length() > 0) {
      handleCommand(rxBuf);
      rxBuf = "";
    }
  } else if (rxBuf.length() < 32) {
    rxBuf += ch;
  }
}

// =====================================================
class ServerCB : public BLEServerCallbacks {
  void onConnect(BLEServer *s) { deviceConnected = true; }
  void onDisconnect(BLEServer *s) {
    deviceConnected = false;
    putusFlag = true;                // robot dihentikan di loop()
    BLEDevice::startAdvertising();   // supaya bisa disambung ulang
  }
};

class RxCB : public BLECharacteristicCallbacks {
  void onWrite(BLECharacteristic *c) {
    auto v = c->getValue();
    for (size_t i = 0; i < v.length(); i++) rbPush((uint8_t)v[i]);
  }
};

// =====================================================
void updateServos() {
  if (!servoAktif) return;

  static unsigned long last = 0;
  if (millis() - last < STEP_MS) return;
  last = millis();

  for (int i = 0; i < 4; i++) {
    if (i == 3) {
      // gripper: langkah besar supaya cepat
      int d = tgt[3] - (int)cur[3];
      if (abs(d) <= GRIP_STEP) cur[3] = tgt[3];
      else cur[3] += (d > 0 ? GRIP_STEP : -GRIP_STEP);
    } else {
      // Base, Shoulder, Elbow: 1 derajat per langkah
      if ((int)cur[i] < tgt[i]) cur[i] += 1;
      else if ((int)cur[i] > tgt[i]) cur[i] -= 1;
    }

    int a = (int)cur[i];
    if (a != lastW[i]) {             // tulis ke PCA9685 hanya kalau berubah
      writeServo(i, a);
      lastW[i] = a;
    }
  }
}

void runAuto() {
  if (!autoMode || !autoRunning) return;

  switch (autoState) {
    case AS_HOME:                                  // menuju home
      if (atTarget()) { autoState = AS_TUNGGU; stabilStart = 0; }
      break;

    case AS_TUNGGU:                                // tunggu objek di stasiun baca
      if (stasiunAda()) {
        if (stabilStart == 0) stabilStart = millis();
        else if (millis() - stabilStart >= T_STABIL) {
          mulaiBaca();
          autoState = AS_BACA;
        }
      } else {
        stabilStart = 0;
      }
      break;

    case AS_BACA:                                  // ambil sampel warna
      sampelWarna();
      if (millis() - bacaStart >= T_BACA) putuskanWarna();
      break;

    case AS_JALAN:                                 // jalankan urutan ambil dan taruh
      if (!atTarget()) { waiting = false; break; }
      if (!waiting) { waiting = true; waitStart = millis(); break; }
      if (millis() - waitStart >= urutan[seqIdx].hold) {
        seqIdx++;
        waiting = false;
        if (seqIdx >= urutanN) {
          if (urutanTolak) {
            // sudah di home; tunggu objek yang tidak dikenali diambil dulu
            sendBT("KEMBALI HOME");
            waitStart = millis();
            autoState = AS_TOLAK;
          } else {
            jumlahSiklus++;
            sendBT(String("SIKLUS ") + jumlahSiklus);
            autoState = AS_TUNGGU;
          }
          stabilStart = 0;
        } else {
          setPose(urutan[seqIdx]);
        }
      }
      break;

    case AS_TOLAK:                                 // setelah tolak / sensor error
#if TUNGGU_OBJEK_DIANGKAT
      if (!stasiunAda()) { autoState = AS_TUNGGU; stabilStart = 0; }
#else
      // jeda singkat lalu looping lagi (objek yang sama akan dibaca ulang)
      if (millis() - waitStart >= 1000) { autoState = AS_TUNGGU; stabilStart = 0; }
#endif
      break;
  }
}

// =====================================================
void readSensors() {
  // Sensor IR obstacle (GPIO4)
  int ir = digitalRead(PIN_IR);
  objek = IR_AKTIF_LOW ? (ir == LOW) : (ir == HIGH);

#if KIRIM_IR_KE_HP
  // kirim ke HP hanya saat status berubah (dan minimal berjarak 300 ms supaya tidak banjir)
  static int irTerakhir = -1;
  static unsigned long irKirim = 0;
  if ((int)objek != irTerakhir && millis() - irKirim >= 300) {
    irTerakhir = (int)objek;
    irKirim = millis();
    sendBT(objek ? "IR:ADA" : "IR:KOSONG");
  }
#endif

  // Sensor warna TCS34725 (tiap 400 ms supaya gerak servo tetap halus)
  static unsigned long lastTcs = 0;
  bool sedangBaca = (autoMode && autoRunning && autoState == AS_BACA);
  if (tcsOK && !sedangBaca && millis() - lastTcs >= 400) {
    lastTcs = millis();
    tcs.getRawData(&cr, &cg, &cb, &cc);
    warnaTxt = namaWarna(klasifikasi(cr, cg, cb, cc));
  }

#if DEBUG_SENSOR
  // tampilkan pembacaan sensor di Serial Monitor (115200)
  static unsigned long lastPrint = 0;
  if (millis() - lastPrint >= 500) {
    lastPrint = millis();
    Serial.printf("IR: %s | R=%u G=%u B=%u C=%u -> %s\n",
                  objek ? "ADA OBJEK" : "kosong",
                  cr, cg, cb, cc,
                  tcsOK ? warnaTxt : "(sensor?)");
  }
#endif
}

// =====================================================
void setup() {
  Serial.begin(115200);

  pinMode(PIN_IR, INPUT);

  Wire.begin(PIN_SDA, PIN_SCL);
  Wire.setClock(400000);

  // PCA9685
  Wire.beginTransmission(0x40);
  Serial.println(Wire.endTransmission() == 0 ? "PCA9685 OK (0x40)" : "PCA9685 TIDAK ditemukan di 0x40");
  pwm.begin();
  pwm.setOscillatorFrequency(27000000);
  pwm.setPWMFreq(50);                  // frekuensi servo 50 Hz
  delay(10);
  for (int i = 0; i < 4; i++) {
    pwm.setPWM(chans[i], 0, 4096);     // matikan sinyal servo saat baru menyala
  }

  // Sensor warna
  muatRef();
  tcsOK = tcs.begin();
  Serial.println(tcsOK ? "TCS34725 OK" : "TCS34725 tidak ditemukan");
  Serial.println(semuaTerkalibrasi() ? "Warna: sudah dikalibrasi" : "Warna: BELUM dikalibrasi (kirim K0, K1, K2)");

  // BLE
  BLEDevice::init("ArmRobot");
  pServer = BLEDevice::createServer();
  pServer->setCallbacks(new ServerCB());

  BLEService *svc = pServer->createService(SERVICE_UUID);

  pTx = svc->createCharacteristic(TX_UUID, BLECharacteristic::PROPERTY_NOTIFY);
  pTx->addDescriptor(new BLE2902());

  BLECharacteristic *pRx = svc->createCharacteristic(
      RX_UUID,
      BLECharacteristic::PROPERTY_WRITE | BLECharacteristic::PROPERTY_WRITE_NR);
  pRx->setCallbacks(new RxCB());

  svc->start();

  BLEAdvertising *adv = BLEDevice::getAdvertising();
  adv->addServiceUUID(SERVICE_UUID);
  adv->setScanResponse(true);
  BLEDevice::startAdvertising();

  Serial.println("BLE siap. Cari perangkat: ArmRobot");
}

void loop() {
  // 1) proses perintah dari antrean BLE
  uint8_t ch;
  while (rbPop(ch)) feedChar((char)ch);
  while (Serial.available()) feedChar((char)Serial.read());   // perintah dari Serial Monitor (pilih "Newline")

  // 2) koneksi putus -> berhenti dan kembali ke manual
  if (putusFlag) {
    putusFlag = false;
    autoMode = false;
    stopNow();
    rxBuf = "";
  }

  runAuto();
  updateServos();
  readSensors();
}