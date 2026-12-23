/*
  esp32_olcl.ino  —  FIRMWARE GABUNGAN OPEN-LOOP + CLOSED-LOOP
  EL4031 Sistem Kendali Multivariabel — Tugas Besar Kit 2

  Satu firmware, tiga percobaan. Berkas ini adalah gabungan dari
      Program-(Code)/Open-Loop-Kit-Pendulum/esp32_openloop/esp32_openloop.ino
  (REL / STEP / FORCE, perekaman 500 Hz ke RAM lalu dikirim sebagai CSV)
  dan
      Program-(Code)/Swing-Up-Kit-Pendulum_complete/esp32_swingup/esp32_swingup.ino
  (swing-up energi + handover LQR + observer ELO + modulator PDM), dengan dua
  perubahan perilaku yang diminta:

  (1) OPEN-LOOP, FORCE: gelombang `CENTRE` (wave 3) membuat cart berayun
      SIMETRIS terhadap nol dan memakai rel ke dua arah. Caranya: cart
      dipra-posisikan lebih dulu ke x0 = -X, lalu duty mengikuti kotak tiga
      tingkat +A selama T/4, -A selama T/2, +A selama T/4 dengan T = 1/f.
      Kecepatan dan posisi menerus, dan seluruh ayunan simetris +-X dengan
          X = ku*A / (32 * Mp * f^2)   [m]
      (prediksi tanpa gesekan; gesekan membuat nilai nyata lebih kecil).
      Gelombang lama (DOUBLET, SINE, SQUARE) TIDAK diubah supaya rekaman lama
      tetap bisa dibandingkan.
      Catatan fisika: (a) gelombang yang mulai dari nol amplitudo (sinus) pada
      cart yang diam TIDAK bisa simetris - kecepatannya v(t) = (A/w)(1-cos wt)
      >= 0 sehingga cart selalu berjalan satu arah; (b) duty di bawah
      Fs/ku ~ 0,70 tidak menggerakkan cart sama sekali, jadi gelombang CENTRE
      memakai kotak (|u| = A selalu di atas breakaway), bukan cosinus yang
      melewati daerah kaku setiap setengah periode; (c) karena X sebanding
      1/f^2, ayunan selebar rel dicapai pada f sekitar 2 Hz, bukan pada
      frekuensi alami pendulum (1,09 Hz) - untuk memompa pendulum pakai
      DOUBLET.

  (2) CLOSED-LOOP, `CLMODE 1`: fase balance saja. Tanpa kick dan tanpa
      swing-up: firmware diam (mode 0, u = 0) sampai pendulum ditegakkan manual
      dan |phi| <= 30 deg, lalu masuk fase balance LQR. `CLMODE 0` tetap
      perilaku lama (kick -> swing-up -> handover -> balance).

  Yang TIDAK berubah dari versi complete: model plant, gain LQR, observer ELO,
  syarat handover clMode 0, modulator PDM, protokol telemetri biner 40 bita,
  dan seluruh parameter di Matlab/parameter_plant.m.

  Protokol serial: 115200 8N1 (teks untuk perintah, biner 40 bita untuk
  telemetri closed-loop; open-loop mengirim CSV teks setelah uji selesai).

  Verifikasi level: dikompilasi + static check MATLAB. BELUM diuji di hardware.
*/

#include <Arduino.h>
#include <Preferences.h>
#include <driver/gpio.h>
#include <esp_timer.h>
#include <math.h>
#include <string.h>
#include <strings.h>

#include "swingup_core.h"

// ---------------- Varian observer ELO (satu berkas per varian) ----------------
// Ketiga varian ikut dikompilasi dan dapat dipilih kapan saja, tanpa unggah
// ulang firmware:
//     ELO 0 | 1 | 2     0 = baku (elo_baku.h), 1 = cepat (elo_cepat.h),
//                       2 = halus (elo_halus.h); ikut tersimpan dengan SAVE.
// Nilai bawaan saat boot diatur ELO_VARIAN di bawah (juga bisa ditimpa saat
// kompilasi: --build-property "compiler.cpp.extra_flags=-DELO_VARIAN=1").
// Varian yang aktif dicetak sebagai baris #ELO.
#ifndef ELO_VARIAN
  #define ELO_VARIAN 0            // 0 = baku, 1 = cepat, 2 = halus
#endif
#if (ELO_VARIAN < 0) || (ELO_VARIAN > 2)
  #error "ELO_VARIAN harus 0 (baku), 1 (cepat), atau 2 (halus)"
#endif

#include "elo_baku.h"
#include "elo_cepat.h"
#include "elo_halus.h"

static int eloSel = ELO_VARIAN;     // varian aktif; diubah perintah ELO atau LOAD
// Tabel gain ketiga varian dan fungsi applyElo() ada di bawah, sebelum
// defaultParams(), setelah struct Enc dideklarasikan. Lihat catatan di sana.


// ======================= KONFIGURASI HARDWARE =======================
const int PIN_X_A  = 32;   // encoder cart kanal A
const int PIN_X_B  = 33;   // encoder cart kanal B
const int PIN_TH_A = 25;   // encoder pendulum kanal A
const int PIN_TH_B = 26;   // encoder pendulum kanal B

// 0: dua PWM (IN1, IN2). 1: PWM + DIR. 2: L298N (EN = PWM, IN1/IN2 arah).
#define DRIVER_MODE 2
const int PIN_M1  = 18;   // mode 2: EN (PWM)
const int PIN_M2  = 21;   // mode 0/1 saja
const int PIN_IN1 = 19;   // mode 2: arah
const int PIN_IN2 = 21;   // mode 2: arah
#define MOTOR_DIR -1       // -1 bila arah motor terbalik (dapat diubah: DIR 1|-1)

// LED onboard: menyala tepat saat rekaman uji open-loop mulai (cuel pelepasan
// pendulum pada REL dan awal step/forcing).
const int PIN_LED = 2;

const uint32_t PWM_FREQ = 5000;
const uint8_t  PWM_BITS = 12;
const uint32_t PWM_MAX  = (1u << PWM_BITS) - 1;

uint32_t SERIAL_BAUD = 115200; //460800;

// Versi firmware, dicetak di baris #CFG (fw=...) supaya host dapat memastikan
// berkas yang diunggah memang firmware gabungan ini.
static const char* FW_VERSION = "2.0-olcl";

// ======================= PARAMETER DAN STATE =======================
static sw::Params P;
static sw::Cfg    C;

float xpc  = 0.100f / 2400.0f;      // m per count (x4), pulley 20T 5M
float thpc = 2.0f * PI / 4000.0f;   // rad per count (x4)
float vsup = 12.0f;                 // tegangan suplai, diagnostik
float xLim = 0.100f;                // batas |x| perangkat lunak [m]
float uMax = 1.00f;                 // saturasi duty [-]

volatile int32_t refX  = 0;
volatile int32_t refTh = 0;
volatile bool    refXok = false;
volatile bool    refThok = false;

bool     armed   = false;
bool     teleOn  = true;
uint16_t tdec    = 5;               // 1 sampel telemetri tiap tdec langkah (5 = 100 Hz)
uint8_t  seqNo   = 0;
uint32_t nOverrun = 0, nDrop = 0, nTick = 0;
uint16_t fallCnt = 0;
float    lastU   = 0.0f;

// Tanda motor dapat diubah saat berjalan (perintah DIR 1|-1) supaya polaritas
// bisa dikoreksi tanpa mengunggah ulang firmware. Nilai awal MOTOR_DIR.
int8_t   dirSign = MOTOR_DIR;

// ======================= OPEN-LOOP: TIPE DAN SETELAN =======================
// Uji open-loop memakai loop waktunya sendiri (tidak memanggil sw::step),
// dengan jadwal absolut esp_timer seperti loop kendali. Sampel disimpan ke RAM
// lebih dulu, baru dikirim sebagai CSV setelah uji selesai, supaya laju sampel
// tidak dibatasi baud serial.
//
// Tipe ini HARUS dideklarasikan sebelum definisi fungsi pertama berkas: Arduino
// menyisipkan prototipe fungsi tepat sebelum fungsi pertama, dan tipe yang
// dipakai di prototipe harus sudah dikenal di titik itu.
enum OlTest { OL_REL = 0, OL_STEP = 1, OL_FORCE = 2 };
enum OlWave { OL_DOUBLET = 0, OL_SINE = 1, OL_SQUARE = 2, OL_CENTRE = 3 };

struct OlCfg {
  uint8_t test;       // OlTest
  uint8_t wave;       // OlWave (hanya dipakai FORCE)
  float   duty;       // amplitudo duty [-]
  float   stepS;      // STEP: lama duty [s]
  float   freq;       // FORCE: frekuensi [Hz]
  float   dur;        // lama rekaman [s]
  float   x0;         // FORCE CENTRE: posisi awal cart [m]
  int     countdown;  // hitung mundur sebelum mulai [s]
};

static const float    OL_PRE_ROLL = 0.20f;    // u = 0 sebelum profil [s]
static const uint32_t OL_NMAX_REQ = 12000;    // 24 s @500 Hz, 10 bita/sampel

float    fsOl     = 500.0f;   // laju sampel uji open-loop [Hz]
bool     praPos   = true;     // pra-posisi otomatis pada FORCE CENTRE
float    xstartOv = NAN;      // > NaN = posisi awal pilihan (XSTART <mm>)
int16_t* olU  = nullptr;      // duty x1000
int32_t* olX  = nullptr;      // count cart
int32_t* olTh = nullptr;      // count pendulum
uint32_t olNmax = 0;

// ======================= ENCODER KUADRATUR (x4) =======================
struct Enc {
  volatile int32_t count;
  volatile uint8_t state;
  int pa, pb;
};
Enc encX  = {0, 0, PIN_X_A,  PIN_X_B};
Enc encTh = {0, 0, PIN_TH_A, PIN_TH_B};

static const DRAM_ATTR int8_t QEM[16] = {0, 1, -1, 0, -1, 0, 0, 1,
                                         1, 0, 0, -1, 0, -1, 1, 0};

void IRAM_ATTR encISR(void* arg) {
  Enc* e = (Enc*)arg;
  uint8_t s = (uint8_t)((gpio_get_level((gpio_num_t)e->pa) << 1) |
                        gpio_get_level((gpio_num_t)e->pb));
  e->count = e->count + QEM[(e->state << 2) | s];
  e->state = s;
}

void initEnc(Enc& e) {
  pinMode(e.pa, INPUT_PULLUP);
  pinMode(e.pb, INPUT_PULLUP);
  e.state = (uint8_t)((digitalRead(e.pa) << 1) | digitalRead(e.pb));
  attachInterruptArg(e.pa, encISR, &e, CHANGE);
  attachInterruptArg(e.pb, encISR, &e, CHANGE);
}

// ======================= PWM / MOTOR =======================
#if defined(ESP_ARDUINO_VERSION_MAJOR) && (ESP_ARDUINO_VERSION_MAJOR >= 3)
static void pwmInit(int pin, int ch)              { (void)ch; ledcAttach(pin, PWM_FREQ, PWM_BITS); }
static void pwmWrite(int pin, int ch, uint32_t d) { (void)ch; ledcWrite(pin, d); }
#else
static void pwmInit(int pin, int ch)              { ledcSetup(ch, PWM_FREQ, PWM_BITS); ledcAttachPin(pin, ch); }
static void pwmWrite(int pin, int ch, uint32_t d) { (void)pin; ledcWrite(ch, d); }
#endif

void initMotor() {
  pwmInit(PIN_M1, 0);
#if DRIVER_MODE == 0
  pwmInit(PIN_M2, 1);
  pwmWrite(PIN_M1, 0, 0);
  pwmWrite(PIN_M2, 1, 0);
#elif DRIVER_MODE == 1
  pinMode(PIN_M2, OUTPUT);
  pwmWrite(PIN_M1, 0, 0);
  digitalWrite(PIN_M2, LOW);
#else
  pinMode(PIN_IN1, OUTPUT);
  pinMode(PIN_IN2, OUTPUT);
  digitalWrite(PIN_IN1, LOW);
  digitalWrite(PIN_IN2, LOW);
  pwmWrite(PIN_M1, 0, 0);
#endif
}

// Duty bertanda, dibatasi [-uMax, +uMax]. Mengembalikan nilai yang diterapkan.
float setMotor(float u) {
  if (!isfinite(u)) u = 0.0f;
  u = constrain(u, -uMax, uMax);
  float duty = fabsf(u);
  if (duty > 1.0f) duty = 1.0f;
  uint32_t d = (uint32_t)(duty * PWM_MAX + 0.5f);
  bool fwd = ((u * (float)dirSign) >= 0);
#if DRIVER_MODE == 0
  if (fwd) { pwmWrite(PIN_M1, 0, d); pwmWrite(PIN_M2, 1, 0); }
  else     { pwmWrite(PIN_M1, 0, 0); pwmWrite(PIN_M2, 1, d); }
#elif DRIVER_MODE == 1
  pwmWrite(PIN_M1, 0, d);
  digitalWrite(PIN_M2, fwd ? HIGH : LOW);
#else
  digitalWrite(PIN_IN1, fwd ? HIGH : LOW);
  digitalWrite(PIN_IN2, fwd ? LOW  : HIGH);
  pwmWrite(PIN_M1, 0, d);
#endif
  return u;
}

// ======================= MODULATOR PDM (TIMER PERANGKAT KERAS) =======================
// Sigma-delta orde-1 dijalankan di ISR timer, BUKAN di loop kendali. Duty yang
// diminta (pdmUCmd, diperbarui tiap periode kendali Ts = 2 ms) direalisasikan
// sebagai pulsa +-pdmAmp pada carrier pdmFreq (0,5-8 kHz).
//
// Versi PDM lama memodulasi sekali per periode kendali, jadi motor menerima
// +-tegangan penuh selama 2 ms; pada carrier 2-5 kHz pulsa hanya 0,5-0,2 ms
// sehingga ripple arus (sebanding lama pulsa / induktansi motor) turun 4-10x.
// Simulasi Matlab/simulasi-pdm-gesek menunjukkan amplitudo cart fase balance
// turun dari 2,25 mm (500 Hz) menjadi 1,13 mm (2 kHz) dan 0,71 mm (5 kHz).
//
// Rata-rata pulsa pada satu periode kendali tetap sama dengan pdmUCmd, sehingga
// model plant F = ku*u dan estimator di swingup_core.cpp tetap berlaku.
volatile float pdmUCmd  = 0.0f;    // duty diminta (hasil saturasi step())
volatile float pdmAcc   = 0.0f;    // akumulator sigma-delta, |acc| < 1
volatile float pdmUlast = 0.0f;    // pulsa terakhir (dilaporkan di telemetri)
volatile float pdmAmp   = 1.00f;   // amplitudo pulsa, TERPISAH dari UMAX
volatile bool  pdmAktif = false;   // gerbang ISR: false = motor dipegang loop
uint32_t pdmFreq = 2000;           // carrier modulator [Hz]
uint8_t  pdmMode = 2;              // 0 = PWM, 1 = PDM fase balance, 2 = PDM penuh
hw_timer_t* timPdm = nullptr;

// Versi setMotor untuk ISR: tanpa pembatasan uMax (amplitudo pulsa diatur AMP)
// dan tanpa isfinite. Digit terakhir duty = 100 % supaya pulsanya benar-benar
// +-amplitudo penuh.
void IRAM_ATTR motorRaw(float u) {
  float duty = fabsf(u);
  if (duty > 1.0f) duty = 1.0f;
  uint32_t d = (uint32_t)(duty * PWM_MAX + 0.5f);
  bool fwd = ((u * (float)dirSign) >= 0);
#if DRIVER_MODE == 0
  if (fwd) { pwmWrite(PIN_M1, 0, d); pwmWrite(PIN_M2, 1, 0); }
  else     { pwmWrite(PIN_M1, 0, 0); pwmWrite(PIN_M2, 1, d); }
#elif DRIVER_MODE == 1
  pwmWrite(PIN_M1, 0, d);
  digitalWrite(PIN_M2, fwd ? HIGH : LOW);
#else
  digitalWrite(PIN_IN1, fwd ? HIGH : LOW);
  digitalWrite(PIN_IN2, fwd ? LOW  : HIGH);
  pwmWrite(PIN_M1, 0, d);
#endif
}

void IRAM_ATTR pdmISR() {
  if (!pdmAktif) return;
  const float amp = pdmAmp;
  float acc = pdmAcc + pdmUCmd / amp;
  float u;
  if (acc >= 0.0f) { acc -= 1.0f; u =  amp; }
  else             { acc += 1.0f; u = -amp; }
  pdmAcc   = acc;
  pdmUlast = u;
  motorRaw(u);
}

// Buat timer 1 MHz (1 tick = 1 us). API berbeda antara core ESP32 2.x dan 3.x.
void pdmSetup() {
#if defined(ESP_ARDUINO_VERSION_MAJOR) && (ESP_ARDUINO_VERSION_MAJOR >= 3)
  timPdm = timerBegin(1000000);
  timerAttachInterrupt(timPdm, &pdmISR);
  timerAlarm(timPdm, 1000000UL / pdmFreq, true, 0);
  timerStop(timPdm);
#else
  timPdm = timerBegin(1, 80, true);          // timer 1, divider 80 -> 1 MHz
  timerAttachInterrupt(timPdm, &pdmISR, true);
  timerAlarmWrite(timPdm, 1000000UL / pdmFreq, true);
  timerAlarmDisable(timPdm);
#endif
}

void pdmSetFreq(uint32_t f) {
  if (f < 500)  f = 500;
  if (f > 8000) f = 8000;
  pdmFreq = f;
  if (timPdm == nullptr) return;
#if defined(ESP_ARDUINO_VERSION_MAJOR) && (ESP_ARDUINO_VERSION_MAJOR >= 3)
  timerAlarm(timPdm, 1000000UL / pdmFreq, true, 0);
#else
  timerAlarmWrite(timPdm, 1000000UL / pdmFreq, true);
#endif
}

// Nyalakan/matikan alarm timer. ISR tetap memeriksa pdmAktif, jadi alarm boleh
// menyala sepanjang run sementara motor hanya digerakkan ISR saat gerbangnya
// aktif (pdmMode 1 -> hanya fase balance).
void pdmAlarm(bool on) {
  if (timPdm == nullptr) return;
  if (on) {
#if defined(ESP_ARDUINO_VERSION_MAJOR) && (ESP_ARDUINO_VERSION_MAJOR >= 3)
    timerStart(timPdm);
#else
    timerAlarmEnable(timPdm);
#endif
  } else {
#if defined(ESP_ARDUINO_VERSION_MAJOR) && (ESP_ARDUINO_VERSION_MAJOR >= 3)
    timerStop(timPdm);
#else
    timerAlarmDisable(timPdm);
#endif
  }
}

// Hentikan modulator dan kembalikan motor ke kendali loop (PWM biasa).
void pdmHenti() {
  pdmAktif = false;
  pdmAlarm(false);
  pdmAcc   = 0.0f;
  pdmUCmd  = 0.0f;
  pdmUlast = 0.0f;
}

// ======================= TELEMETRI =======================
static const uint8_t FRAME_HEAD0 = 0xA5;
static const uint8_t FRAME_HEAD1 = 0x5A;
static const size_t  FRAME_LEN   = 40;

struct __attribute__((packed)) TeleFrame {
  uint8_t  head0, head1, seq, flags, mode, rsv;
  float    v[8];      // xm, phim, xhat, phihat, xdhat, phidhat, u, dE
  uint16_t crc;       // CRC16-CCITT atas 38 bita pertama
};
static_assert(sizeof(TeleFrame) == FRAME_LEN, "ukuran frame telemetri harus 40 bita");

QueueHandle_t qTele = nullptr;

uint16_t crc16(const uint8_t* d, size_t n) {
  uint16_t crc = 0xFFFF;
  for (size_t i = 0; i < n; ++i) {
    crc ^= (uint16_t)d[i] << 8;
    for (int b = 0; b < 8; ++b)
      crc = (crc & 0x8000) ? (uint16_t)((crc << 1) ^ 0x1021) : (uint16_t)(crc << 1);
  }
  return crc;
}

void teleTask(void*) {
  TeleFrame f;
  for (;;) {
    if (xQueueReceive(qTele, &f, portMAX_DELAY) == pdTRUE)
      Serial.write((const uint8_t*)&f, FRAME_LEN);
  }
}

void pushTele(float xm, float phim, const sw::Tele& t, uint8_t flags) {
  if (!teleOn || qTele == nullptr) return;
  TeleFrame f;
  f.head0 = FRAME_HEAD0; f.head1 = FRAME_HEAD1;
  f.seq = seqNo++;
  f.flags = flags;
  f.mode = t.mode;
  f.rsv = 0;
  f.v[0] = xm;      f.v[1] = phim;
  f.v[2] = t.x;     f.v[3] = t.phi;
  f.v[4] = t.xdot;  f.v[5] = t.phidot;
  f.v[6] = t.u;     f.v[7] = t.dE;
  f.crc = crc16((const uint8_t*)&f, FRAME_LEN - 2);
  if (xQueueSend(qTele, &f, 0) != pdTRUE) ++nDrop;
}

// ======================= INTI KENDALI =======================
// ======================= TABEL VARIAN OBSERVER ELO =======================
// Ketiga gain dari elo_baku.h / elo_cepat.h / elo_halus.h, dipilih perintah
// ELO 0|1|2. Nama di dalam namespace header sengaja tetap ELO_NAMA,
// ELO_QSCALE, ELO_KGAIN, ELO_L supaya Matlab/swingup/sw_cek_elo_fw.m dapat
// membaca ketiga berkas dengan pola yang sama.
//
// Blok ini sengaja diletakkan di sini, bukan di dekat #include: Arduino
// menyisipkan prototipe fungsi tepat sebelum definisi fungsi pertama berkas,
// dan kalau blok ini naik ke atas, prototipe jatuh sebelum struct Enc
// dideklarasikan sehingga kompilasi gagal ("'Enc' was not declared").
struct EloVarian {
  const char*  nama;
  float        qscale;
  float        kgain;
  const float (*L)[2];
};

static const EloVarian ELO_SET[3] = {
  { elo_baku::ELO_NAMA,  elo_baku::ELO_QSCALE,  elo_baku::ELO_KGAIN,  elo_baku::ELO_L  },
  { elo_cepat::ELO_NAMA, elo_cepat::ELO_QSCALE, elo_cepat::ELO_KGAIN, elo_cepat::ELO_L },
  { elo_halus::ELO_NAMA, elo_halus::ELO_QSCALE, elo_halus::ELO_KGAIN, elo_halus::ELO_L },
};
static const int ELO_NVAR = 3;

// Salin gain varian terpilih ke parameter kendali. Dipakai saat boot
// (defaultParams), perintah ELO, LOAD, dan sebelum setiap run lewat sw::init.
void applyElo(sw::Params& p, int sel) {
  if (sel < 0 || sel >= ELO_NVAR) sel = 0;
  eloSel = sel;
  for (int i = 0; i < 4; ++i)
    for (int j = 0; j < 2; ++j) p.L[i][j] = ELO_SET[sel].L[i][j];
}

static int64_t tNext = 0;
static uint16_t telDiv = 0;

sw::Params defaultParams() {
  sw::Params p;
  memset(&p, 0, sizeof(p));

  p.Mp = 0.495f;  p.m = 0.175f;  p.l = 0.160f;  p.Jp = 5.844e-3f;
  p.ml = 0.028f;  p.Delta = 2.10878e-3f;
  p.ku = 5.6726f; p.beq = 0.970f; p.Fk = 2.235f; p.Fs = 3.967f;
  p.vs = 0.020f;  p.Bth = 1.938e-4f; p.Tk = 1.516689e-3f; p.ws = 0.020f;
  // vs2 = skala Stribeck [m/s]. 0 = gesek satu suku seperti firmware lama;
  // > 0 = gesek dua suku (Fs di dekat v = 0, turun ke Fk saat meluncur).
  // Nilainya disetel dari host: SET vs2 0.005
  p.vs2 = 0.0f;
  p.g  = 9.81f;
  p.mgl = p.m * p.g * p.l;
  p.Estar = 2.0f * p.mgl;
  p.B3 = p.Jp * p.ku / p.Delta;

  p.ke = 8.0f;    p.ki = 0.050f; p.aPump = 4.5f;
  p.wRef = 2.5f;  p.zRef = 0.70f;
  p.xRefMax = 0.080f; p.barRef = 0.75f;
  p.kp = 130.0f;  p.kd = 4.03f;  p.uSwMax = 1.0f;

  p.ffGain = 1.0f; p.ffSharp = 20.0f;

  p.Tramp = 0.400f; p.Tkick = 0.030f; p.uKick = 0.35f; p.IintMax = 2.0f;

  p.dEThr  = 0.010f;
  p.phiThr = 0.5235987756f;   // 30 derajat
  p.cartBoxX = 0.030f;
  p.cartBoxV = 0.150f;

  p.uMax = 1.0f;  p.xLim = 0.100f;  p.phiFall = 1.20f;

  p.Ts = 0.002f;  p.nsub = 2;

  // LQR balance (dokumen LQR bagian 4.4, desain A21)
  p.K[0] = -8.3333333333f; p.K[1] = 13.5842886405f;
  p.K[2] = -5.2359616203f; p.K[3] = 1.8312769643f;

  // Observer ELO: gain dari varian yang dipilih (tabel ELO_SET di atas).
  // Nilainya sama dengan hasil sw_elo_design.m untuk parameter di
  // Matlab/swingup/sw_elo_<nama>.m; kecocokannya diperiksa sw_cek_elo_fw.m.
  applyElo(p, eloSel);
  return p;
}

void showState() {
  Serial.printf("#CFG trig=%d visc=%d kick=%d est=%d pdm=%d clmode=%u "
                "xpc=%.9g thpc=%.9g xlim=%.3f umax=%.3f dir=%d baud=%lu tdec=%u "
                "fsol=%.0f olmax=%lu prapos=%d fw=%s\n",
                C.trigCart ? 1 : 0, C.visc ? 1 : 0, C.kick ? 1 : 0,
                (int)C.est, (int)C.pdmMode, (unsigned)C.clMode,
                (double)xpc, (double)thpc, (double)xLim, (double)uMax, (int)dirSign,
                (unsigned long)SERIAL_BAUD, tdec,
                (double)fsOl, (unsigned long)olNmax, praPos ? 1 : 0, FW_VERSION);
  Serial.printf("#GAIN ke=%.4f ki=%.4f apump=%.3f xref=%.4f kp=%.2f kd=%.3f\n",
                P.ke, P.ki, P.aPump, P.xRefMax, P.kp, P.kd);
  Serial.printf("#GESEK fk=%.4f fs=%.4f vs=%.5f vs2=%.5f beq=%.4f tk=%.6f "
                "ws=%.5f ffgain=%.4f\n",
                P.Fk, P.Fs, P.vs, P.vs2, P.beq, P.Tk, P.ws, P.ffGain);
  Serial.printf("#ELO varian=%s qscale=%.2f kgain=%.2f L31=%.3f L42=%.3f\n",
                ELO_SET[eloSel].nama, (double)ELO_SET[eloSel].qscale,
                (double)ELO_SET[eloSel].kgain,
                (double)P.L[2][0], (double)P.L[3][1]);
  Serial.printf("#EST est=%d (%s)\n", (int)C.est,
                C.est == 0 ? "beda hingga 5 sampel + prediksi 2 langkah"
                           : "ELO");
  Serial.printf("#CLMODE clmode=%u (%s)\n", (unsigned)C.clMode,
                C.clMode == 1 ? "balance saja: tunggu |phi| <= phiThr lalu LQR"
                              : "kick + swing-up + handover + balance");
  Serial.printf("#OL fsol=%.0f olmax=%lu prapos=%d xstart=%.4f\n",
                (double)fsOl, (unsigned long)olNmax, praPos ? 1 : 0,
                (double)xstartOv);
  Serial.printf("#PDM pdm=%d (%s) amp=%.3f fpdm=%lu gate=%s\n",
                (int)C.pdmMode,
                C.pdmMode == 0 ? "duty kontinu (PWM)"
                               : "timer sigma-delta, rata-rata = u",
                (double)pdmAmp, (unsigned long)pdmFreq,
                C.pdmMode == 1 ? "balance" : (C.pdmMode == 2 ? "semua mode" : "-"));
  Serial.printf("#REF x_count=%ld x_ref=%ld x_ok=%d th_count=%ld th_ref=%ld th_ok=%d\n",
                (long)encX.count, (long)refX, refXok ? 1 : 0,
                (long)encTh.count, (long)refTh, refThok ? 1 : 0);
  Serial.printf("#RUN armed=%d tick=%lu overrun=%lu drop=%lu\n",
                armed ? 1 : 0, (unsigned long)nTick,
                (unsigned long)nOverrun, (unsigned long)nDrop);
  if (refXok && refThok) {
    float th = (float)(encTh.count - refTh) * thpc;
    Serial.printf("#POS x=%.5f m th=%.5f rad phi=%.4f rad (%.1f deg) u=%.3f\n",
                  (float)(encX.count - refX) * xpc, th, th - PI,
                  (th - PI) * 180.0f / PI, lastU);
  }
}

void abortRun(const char* why) {
  armed = false;
  pdmHenti();
  setMotor(0.0f);
  lastU = 0.0f;
  Serial.printf("#WARN berhenti: %s\n", why);
}

// Uji arah: duty tetap sebentar tanpa kendali, lalu laporkan dx dan dtheta.
// Dipakai untuk memastikan tanda motor cocok dengan tanda encoder sebelum ARM.
// Catatan: gesekan statis kit ini butuh duty sekitar Fs/ku = 0,70 untuk lepas,
// jadi duty di bawah itu wajar tidak menggerakkan cart.
void jogTest(float duty, uint32_t ms) {
  if (armed) { Serial.println("#ERR sedang berjalan; kirim STOP dulu"); return; }
  if (duty >  0.95f) duty =  0.95f;
  if (duty < -0.95f) duty = -0.95f;
  if (ms == 0)   ms = 300;
  if (ms > 2000) ms = 2000;

  const float dutyBreak = (P.ku > 0.0f) ? P.Fs / P.ku : 0.0f;
  int32_t cx0 = encX.count, ct0 = encTh.count;
  float x0 = (float)(cx0 - refX) * xpc;
  Serial.printf("#JOG duty=%+.3f ms=%lu x0=%+.2f mm breakaway=%.2f xlim=%.3f umax=%.3f\n",
                duty, (unsigned long)ms, 1e3f * x0, dutyBreak, xLim, uMax);

  float applied = setMotor(duty);          // setMotor membatasi dengan uMax
  if (fabsf(applied - duty) > 0.005f)
    Serial.printf("#INFO duty dibatasi UMAX menjadi %+.3f; kirim UMAX 1.0 dulu\n", applied);

  uint32_t t0 = millis();
  int32_t  cPrev = encX.count;  uint32_t tPrev = t0;
  uint32_t tPrint = t0;  float vMax = 0.0f;  float vNow = 0.0f;
  while (millis() - t0 < ms) {
    delay(5);
    uint32_t tn = millis();
    float dt = (float)(tn - tPrev) * 0.001f;
    if (dt > 0.0f) {
      vNow = (float)(encX.count - cPrev) * xpc / dt;
      if (fabsf(vNow) > fabsf(vMax)) vMax = vNow;
    }
    cPrev = encX.count;  tPrev = tn;
    if ((tn - tPrint) >= 20) {          // jejak tiap ~20 ms
      tPrint = tn;
      Serial.printf("#JOGT pulse t=%lu cnt=%ld x=%+.2f mm v=%+.3f\n",
                    (unsigned long)(tn - t0), (long)(encX.count - refX),
                    1e3f * (float)(encX.count - refX) * xpc, vNow);
    }
    if (fabsf((float)(encX.count - refX) * xpc) > xLim) {
      Serial.println("#WARN jog dihentikan: batas |x| XLIM");
      break;
    }
  }

  // kecepatan saat duty dilepas, lalu pantau luncuran sampai berhenti
  int32_t  cRel = encX.count;  uint32_t tRel = millis();
  float vRel = vNow;                    // kecepatan sesaat, bukan puncak
  if (tRel > tPrev) {
    float dt = (float)(tRel - tPrev) * 0.001f;
    if (dt > 0.0f) vRel = (float)(cRel - cPrev) * xpc / dt;
  }
  setMotor(0.0f);
  Serial.printf("#JOGT lepas t=%lu cnt=%ld v=%+.3f\n",
                (unsigned long)(tRel - t0), (long)(cRel - refX), vRel);

  int32_t  cLast = cRel;  uint32_t tLast = tRel, tPrintC = tRel;
  uint32_t tBatas = tRel + 1200;
  while (millis() < tBatas) {
    delay(5);
    uint32_t tn = millis();
    float dt = (float)(tn - tLast) * 0.001f;
    if (dt <= 0.0f) continue;
    float v = fabsf((float)(encX.count - cLast) * xpc / dt);
    cLast = encX.count;  tLast = tn;
    if ((tn - tPrintC) >= 20) {
      tPrintC = tn;
      Serial.printf("#JOGT coast t=%lu cnt=%ld x=%+.2f mm v=%+.3f\n",
                    (unsigned long)(tn - tRel), (long)(encX.count - refX),
                    1e3f * (float)(encX.count - refX) * xpc, v);
    }
    if (v < 0.010f && (tn - tRel) > 60) break;      // dianggap sudah berhenti
    if (fabsf((float)(encX.count - refX) * xpc) > xLim) {
      Serial.println("#WARN coast dihentikan: batas |x| XLIM");
      break;
    }
  }

  int32_t dCnt  = encX.count - cRel;
  float dx      = (float)(encX.count  - cx0) * xpc;
  float dth     = (float)(encTh.count - ct0) * thpc;
  float dthd    = fabsf(dth) * 180.0f / PI;
  float coastM  = (float)dCnt * xpc;
  float meff    = (P.Jp > 0.0f) ? P.Delta / P.Jp : 0.0f;
  bool  ukur    = (fabsf(coastM) > 5.0e-4f) && (vRel != 0.0f);

  Serial.printf("#POS jog dx=%+.2f mm dth=%+.4f rad (%.2f deg) selama %lu ms\n",
                1e3f * dx, dth, dthd, (unsigned long)ms);
  if (fabsf(applied) > 0.0f)
    Serial.printf("#POS jog dx/duty=%+.1f mm per duty (duty terpakai %+.3f)\n",
                  1e3f * dx / applied, applied);
  if (ukur) {
    float aDec  = (vRel * vRel) / (2.0f * fabsf(coastM));
    float FkEst = meff * aDec;
    Serial.printf("#JOGD v_lepas=%+.3f m/s coast=%+.2f mm (%ld cnt) a=%+.2f m/s2 Fk_est=%.3f N (model %.3f N)\n",
                  vRel, 1e3f * coastM, (long)dCnt, aDec, FkEst, P.Fk);
  } else {
    Serial.printf("#JOGD v_lepas=%+.3f m/s coast=%+.2f mm (%ld cnt) a=n/a Fk_est=n/a (model %.3f N)\n",
                  vRel, 1e3f * coastM, (long)dCnt, P.Fk);
    Serial.println("#INFO luncuran terlalu pendek untuk menaksir Fk; lihat jejak #JOGT");
  }

  if (fabsf(dx) < 0.5f && fabsf(dthd) < 0.2f) {
    if (fabsf(applied) < dutyBreak - 0.02f)
      Serial.printf("#INFO belum bergerak: |duty| %.2f di bawah breakaway ~%.2f\n",
                    fabsf(applied), dutyBreak);
    else
      Serial.println("#INFO belum bergerak walau di atas breakaway: cek suplai motor dan driver");
  } else if (applied != 0.0f && dx * applied < 0.0f) {
    Serial.println("#INFO dx berlawanan tanda dengan duty: kirim DIR -1 (atau DIR 1) lalu ulangi");
  } else {
    Serial.println("#INFO dx searah duty: polaritas motor/encoder cart sudah konsisten");
  }
  showState();
}

void monitor() {
  while (Serial.available()) Serial.read();
  while (!Serial.available()) {
    showState();
    delay(200);
  }
  while (Serial.available()) Serial.read();
  Serial.println("#INFO monitor berhenti");
}

// ======================= OPEN-LOOP: REKAMAN DAN PROFIL =======================
// Alokasi buffer rekaman dilakukan saat uji open-loop pertama dipanggil, bukan
// saat boot: run closed-loop tidak perlu memakai 120 kB RAM ini. Bila alokasi
// gagal, ukuran diturunkan 1000 sampel sampai berhasil (minimum 2000).
bool olAlloc() {
  if (olU != nullptr) return true;
  uint32_t n = OL_NMAX_REQ;
  while (n >= 2000) {
    olU  = (int16_t*)malloc(n * sizeof(int16_t));
    olX  = (int32_t*)malloc(n * sizeof(int32_t));
    olTh = (int32_t*)malloc(n * sizeof(int32_t));
    if (olU && olX && olTh) { olNmax = n; return true; }
    if (olU)  { free(olU);  olU  = nullptr; }
    if (olX)  { free(olX);  olX  = nullptr; }
    if (olTh) { free(olTh); olTh = nullptr; }
    n -= 1000;
  }
  olNmax = 0;
  return false;
}

// Amplitudo ayunan cart yang dihasilkan gelombang CENTRE [m].
// CENTRE adalah gelombang kotak tiga tingkat +A (T/4), -A (T/2), +A (T/4).
// Profil periodiknya simetris terhadap nol bila cart mulai dari x0 = -X:
//   x(t) = -X + a_c*t^2/2 ... , dengan a_c = ku*A/Mp  (percepatan penuh)
// sehingga ayunan puncak-ke-puncak 2X dengan
//   X = a_c*T^2/32 = ku*A / (32*Mp*f^2)   [m]
// (padanan Fourier-nya X = (4/pi)*a_c/w^2, sama dalam 2%).
// Catatan: ini prediksi TANPA gesekan. Gesekan statik kit ini (Fs/ku ~ 0,70)
// membuat amplitudo nyata lebih kecil; karena itu |duty| harus di atas
// breakaway, dan nilai X di sini adalah batas atas.
float olAmpX(float duty, float freq) {
  if (freq <= 0.0f || P.Mp <= 0.0f || P.ku <= 0.0f) return 0.0f;
  return P.ku * fabsf(duty) / (32.0f * P.Mp * freq * freq);
}

// Profil duty uji open-loop. Semua uji memberi u = 0 selama OL_PRE_ROLL.
float olProfile(const OlCfg& c, float t) {
  if (c.test == OL_REL) return 0.0f;
  if (t < OL_PRE_ROLL) return 0.0f;
  const float tt = t - OL_PRE_ROLL;
  if (c.test == OL_STEP) return (tt < c.stepS) ? c.duty : 0.0f;

  const float T = 1.0f / c.freq;
  const float w = 2.0f * PI * c.freq;
  switch (c.wave) {
    case OL_SINE:
      return c.duty * sinf(w * tt);
    case OL_SQUARE: {
      const float ph = fmodf(tt, T) / T;
      return (ph < 0.5f) ? c.duty : -c.duty;
    }
    case OL_CENTRE: {
      // Kotak tiga tingkat: +A selama T/4, -A selama T/2, +A selama T/4.
      // Mulai dari +A (bukan 0) supaya cart berangkat dari x0 = -X menuju +X.
      // Kecepatan dan posisinya menerus; seluruh ayunan simetris terhadap nol.
      //
      // Mengapa kotak, bukan cosinus: duty di bawah Fs/ku ~ 0,70 tidak
      // menggerakkan cart sama sekali (gesekan statik). Cosinus melewati
      // daerah itu setiap setengah periode sehingga cart tersendat, sedangkan
      // kotak selalu |u| = A > breakaway.
      const float a = T / 4.0f;
      const float p = fmodf(tt, T);
      if (p < a)       return  c.duty;
      if (p < 3.0f*a)  return -c.duty;
      return c.duty;
    }
    default: {
      // DOUBLET: +A selama a, -A selama 2a, +A selama a, 0 sisanya (a = T/6).
      // Impuls dan perpindahan satu periode nol, tetapi seluruh ayunan cart
      // berada di SATU sisi nol (x berkisar 0..A*a^2), karena itu untuk
      // pemakaian rel dua arah dipakai gelombang CENTRE.
      const float a = T / 6.0f;
      const float p = fmodf(tt, T);
      if (p < a)      return  c.duty;
      if (p < 3.0f*a) return -c.duty;
      if (p < 4.0f*a) return  c.duty;
      return 0.0f;
    }
  }
}

// Pra-posisi cart ke `target` (meter, relatif titik nol) dengan pulsa pendek
// di atas breakaway. Ini gerakan PERSIAPAN, bukan bagian percobaan open-loop:
// dipakai agar FORCE CENTRE mulai dari ujung kiri sehingga ayunannya simetris.
// Tanpa umpan balik posisi, pulsa 18 ms diikuti jeda 18 ms supaya cart tidak
// meluncur melewati target (gesekan statik kit ini besar, Fs/ku ~ 0,70).
bool olMoveTo(float target, float tol, uint32_t ms) {
  if (!isfinite(target)) return false;
  if (fabsf(target) > xLim - 3.0e-3f) {
    target = (target > 0.0f ? 1.0f : -1.0f) * (xLim - 3.0e-3f);
    Serial.printf("#WARN target pra-posisi dibatasi XLIM menjadi %+.2f mm\n",
                  1e3f * target);
  }
  const float dBrk = (P.ku > 0.0f) ? P.Fs / P.ku : 0.70f;
  float dm = dBrk * 1.30f;
  if (dm > uMax) dm = uMax;
  if (dm <= dBrk) {
    Serial.printf("#ERR pra-posisi butuh duty > %.2f, tetapi UMAX = %.2f\n",
                  (double)dBrk, (double)uMax);
    return false;
  }

  const float x0 = (float)(encX.count - refX) * xpc;
  Serial.printf("#MOVE target=%+.2f mm dari %+.2f mm, duty pulsa %.2f\n",
                1e3f * target, 1e3f * x0, (double)dm);

  uint32_t t0 = millis(), tLast = t0;
  int32_t  cLast = encX.count;
  float    v = 0.0f;
  bool     ok = false;
  while (millis() - t0 < ms) {
    const float x   = (float)(encX.count - refX) * xpc;
    const float err = target - x;
    if (fabsf(err) <= tol) { ok = true; break; }
    if (fabsf(x) > xLim) {
      Serial.println("#WARN pra-posisi dihentikan: batas |x| XLIM");
      break;
    }
    const uint32_t tn = millis();
    const float dt = (float)(tn - tLast) * 1.0e-3f;
    if (dt > 1.0e-3f) {
      v = (float)(encX.count - cLast) * xpc / dt;
      cLast = encX.count;  tLast = tn;
    }
    // sudah dekat tetapi masih meluncur menjauhi target: biarkan berhenti
    if (fabsf(err) < 6.0e-3f && (v * err) > 0.02f) {
      setMotor(0.0f);
      delay(20);
      continue;
    }
    setMotor((err > 0.0f) ? dm : -dm);
    delay(18);
    setMotor(0.0f);
    delay(18);
  }
  setMotor(0.0f);
  delay(150);                       // tunggu benar-benar berhenti
  const float xf = (float)(encX.count - refX) * xpc;
  Serial.printf("#MOVE akhir=%+.2f mm galat=%+.2f mm (%s)\n",
                1e3f * xf, 1e3f * (xf - target),
                ok ? "ok" : "tidak mencapai target");
  return ok;
}

// Kirim header + n baris data + penutup. Data dikirim sebagai count mentah
// supaya konversi SI bisa diulang di host (xpc/thpc/refx/refth ada di header).
void olDump(const char* nama, const OlCfg& c, uint32_t n, uint32_t overrun,
            bool aborted) {
  Serial.printf("#BEGIN %s fs=%.3f n=%lu xpc=%.9g thpc=%.9g refx=%ld refth=%ld "
                "dir=%d xok=%d thok=%d aborted=%d overrun=%lu "
                "duty=%.4f freq=%.4f wave=%u stepms=%.1f x0=%.5f\n",
                nama, (double)fsOl, (unsigned long)n, (double)xpc, (double)thpc,
                (long)refX, (long)refTh, (int)dirSign,
                refXok ? 1 : 0, refThok ? 1 : 0,
                aborted ? 1 : 0, (unsigned long)overrun,
                (double)c.duty, (double)c.freq, (unsigned)c.wave,
                (double)(1e3f * c.stepS), (double)c.x0);
  for (uint32_t i = 0; i < n; ++i)
    Serial.printf("%lu,%d,%ld,%ld\n", (unsigned long)i, (int)olU[i],
                  (long)olX[i], (long)olTh[i]);
  Serial.println("#END");
}

// Satu uji open-loop penuh. Memblokir loop utama: selama uji berjalan tidak ada
// kendali closed-loop dan tidak ada telemetri biner (teleOn dimatikan sementara).
// Uji open-loop SELALU memakai PWM kontinu (bukan PDM): tujuannya mengukur
// plant pada model F = ku*u dengan duty kontinu.
void olRun(OlCfg c) {
  if (armed) { Serial.println("#ERR sedang berjalan; kirim STOP dulu"); return; }
  if (!refXok || !refThok) {
    Serial.println("#ERR referensi encoder belum valid. Homing lalu kirim ZERO.");
    return;
  }
  if (c.test != OL_REL && c.duty == 0.0f) {
    Serial.println("#ERR duty nol; ini sama dengan uji REL");
    return;
  }
  const float xnow = (float)(encX.count - refX) * xpc;
  if (fabsf(xnow) > xLim) {
    Serial.println("#ERR cart di luar XLIM; pusatkan dulu.");
    return;
  }
  if (!olAlloc()) {
    Serial.println("#ERR alokasi buffer rekaman gagal; jalankan ulang atau kurangi durasi");
    return;
  }

  uint32_t n = (uint32_t)(c.dur * fsOl + 0.5f);
  if (n > olNmax) {
    n = olNmax;
    Serial.printf("#INFO durasi dipotong menjadi %.2f s (batas memori %lu sampel)\n",
                  (double)((float)n / fsOl), (unsigned long)olNmax);
  }
  if (n < 10) { Serial.println("#ERR durasi terlalu pendek"); return; }

  // Uji open-loop selalu PWM dan tanpa telemetri biner.
  const bool telWas = teleOn;
  teleOn = false;
  pdmHenti();
  setMotor(0.0f);

  // Profil yang lebih besar dari UMAX akan terpotong setMotor(), sehingga
  // amplitudo hasil tidak sesuai rumus. Beri tahu sebelum uji jalan.
  if (fabsf(c.duty) > uMax)
    Serial.printf("#WARN |duty| %.3f > UMAX %.3f: profil dipotong, amplitudo "
                  "lebih kecil dari prediksi\n",
                  (double)fabsf(c.duty), (double)uMax);

  const char* nama = (c.test == OL_REL)   ? "REL" :
                     (c.test == OL_STEP)  ? "STEP" : "FORCE";
  Serial.printf("#INFO %s dur=%.2f s fs=%.0f Hz n=%lu wave=%u\n",
                nama, (double)c.dur, (double)fsOl, (unsigned long)n,
                (unsigned)c.wave);

  // Pra-posisi khusus FORCE CENTRE: hitung X, pindahkan cart ke -X.
  c.x0 = xnow;
  if (c.test == OL_FORCE && c.wave == OL_CENTRE) {
    const float X = olAmpX(c.duty, c.freq);
    const float dBrk = (P.ku > 0.0f) ? P.Fs / P.ku : 0.70f;
    float tgt = isfinite(xstartOv) ? xstartOv : -X;
    Serial.printf("#INFO CENTRE amplitude X=%.2f mm (duty %.3f, f %.3f Hz); "
                  "prediksi tanpa gesekan, ayunan nominal +-%.2f mm terhadap nol\n",
                  (double)(1e3f * X), (double)c.duty, (double)c.freq,
                  (double)(1e3f * X));
    Serial.printf("#INFO CENTRE pola +A(T/4) -A(T/2) +A(T/4); puncak-ke-puncak "
                  "%.1f mm, mulai dari x0 %+.1f mm\n",
                  (double)(2.0e3f * X), (double)(1e3f * tgt));
    if (fabsf(c.duty) <= dBrk)
      Serial.printf("#WARN |duty| %.3f <= breakaway Fs/ku %.3f: cart TIDAK akan "
                    "lepas dari gesekan statik; pakai duty >= %.2f\n",
                    (double)fabsf(c.duty), (double)dBrk, (double)(dBrk + 0.05f));
    if (X > 0.95f * xLim)
      Serial.printf("#WARN X %.2f mm > 0.95*XLIM %.2f mm: uji akan dihentikan XLIM; "
                    "naikkan frekuensi (X sebanding 1/f^2) atau turunkan duty\n",
                    (double)(1e3f * X), (double)(1e3f * xLim));
    if (praPos) {
      if (!olMoveTo(tgt, 2.0e-3f, 8000)) {
        Serial.println("#WARN pra-posisi tidak mencapai target; ayunan akan tidak simetris");
      }
    } else {
      Serial.println("#INFO pra-posisi dimatikan (PREPOS 0); letakkan cart di kiri secara manual");
    }
    c.x0 = (float)(encX.count - refX) * xpc;
    Serial.printf("#INFO posisi awal sebenarnya %+.2f mm (target %+.2f mm)\n",
                  (double)(1e3f * c.x0), (double)(1e3f * tgt));
  }

  if (c.test == OL_REL)
    Serial.println("#INFO Pegang pendulum di tegak. Rekaman mulai saat #GO/LED; lepaskan saat itu.");
  else if (c.test == OL_STEP)
    Serial.printf("#INFO duty=%.3f selama %.0f ms setelah pre-roll %.0f ms\n",
                  (double)c.duty, (double)(1e3f * c.stepS),
                  (double)(1e3f * OL_PRE_ROLL));
  else
    Serial.printf("#INFO duty=%.3f f=%.3f Hz gelombang=%s durasi %.2f s\n",
                  (double)c.duty, (double)c.freq,
                  (c.wave == OL_SINE)   ? "SINE" :
                  (c.wave == OL_SQUARE) ? "SQUARE" :
                  (c.wave == OL_CENTRE) ? "CENTRE" : "DOUBLET",
                  (double)c.dur);

  for (int kk = c.countdown; kk > 0; --kk) {
    Serial.printf("#INFO mulai dalam %d s\n", kk);
    const uint32_t t0 = millis();
    while (millis() - t0 < 1000) {
      if (Serial.available()) {
        const char ch = (char)Serial.read();
        if (ch == 'x' || ch == 'X') {
          setMotor(0.0f);
          teleOn = telWas;
          Serial.println("#WARN dibatalkan sebelum mulai");
          return;
        }
      }
      delay(5);
    }
  }
  while (Serial.available()) Serial.read();

  Serial.println("#GO");
  digitalWrite(PIN_LED, HIGH);

  const uint32_t Ts    = (uint32_t)(1.0e6f / fsOl + 0.5f);
  const int32_t  xlimC = (int32_t)(xLim / fabsf(xpc));
  uint32_t overrun = 0, cnt = n;
  bool aborted = false;
  const int64_t tStart = esp_timer_get_time() + 2000;

  for (uint32_t i = 0; i < n; ++i) {
    const int64_t due = tStart + (int64_t)i * (int64_t)Ts;
    int64_t now = esp_timer_get_time();
    while (now < due) now = esp_timer_get_time();
    if ((now - due) > (int64_t)Ts) ++overrun;

    const int32_t xc = encX.count, tc = encTh.count;
    if (labs((long)(xc - refX)) > xlimC) {
      aborted = true; cnt = i;
      Serial.println("#WARN batas posisi XLIM tercapai, uji dihentikan");
      break;
    }
    const float td = (float)i / fsOl;
    const float u  = setMotor(olProfile(c, td));
    olU[i]  = (int16_t)lroundf(u * 1000.0f);
    olX[i]  = xc;
    olTh[i] = tc;

    if (Serial.available()) {
      const char ch = (char)Serial.read();
      if (ch == 'x' || ch == 'X') {
        aborted = true; cnt = i + 1;
        Serial.println("#WARN dihentikan oleh pengguna");
        break;
      }
    }
  }
  setMotor(0.0f);
  digitalWrite(PIN_LED, LOW);

  float x0 = 0, x1 = 0, th0 = 0, th1 = 0;
  if (cnt > 0) {
    x0  = (float)(olX[0]        - refX)  * xpc;
    x1  = (float)(olX[cnt - 1]  - refX)  * xpc;
    th0 = (float)(olTh[0]       - refTh) * thpc;
    th1 = (float)(olTh[cnt - 1] - refTh) * thpc;
  }
  Serial.printf("#SUM mode=%s n=%lu dur=%.2f x0=%.4f x1=%.4f th0=%.4f th1=%.4f "
                "aborted=%d overrun=%lu\n",
                nama, (unsigned long)cnt, (double)((float)cnt / fsOl),
                (double)x0, (double)x1, (double)th0, (double)th1,
                aborted ? 1 : 0, (unsigned long)overrun);
  if (cnt >= 2) olDump(nama, c, cnt, overrun, aborted);
  else          Serial.println("#ERR tidak ada data");
  teleOn = telWas;                 // kembalikan setelan telemetri semula
}

void savePrefs() {
  Preferences pf;
  pf.begin("swingup", false);
  pf.putFloat("xpc", xpc);
  pf.putFloat("thpc", thpc);
  pf.putFloat("vsup", vsup);
  pf.putFloat("xlim", xLim);
  pf.putFloat("umax", uMax);
  pf.putUChar("trig", C.trigCart ? 1 : 0);
  pf.putUChar("visc", C.visc ? 1 : 0);
  pf.putUChar("kick", C.kick ? 1 : 0);
  pf.putUChar("est", C.est);
  pf.putUChar("pdm", C.pdmMode != 0 ? 1 : 0);      // kunci lama, kompatibilitas
  pf.putUChar("pdmode", C.pdmMode);                // 0/1/2
  pf.putFloat("pdmamp", pdmAmp);
  pf.putULong("pdmfreq", pdmFreq);
  pf.putUChar("elo", (uint8_t)eloSel);
  pf.putUShort("tdec", tdec);
  pf.putUChar("clmode", C.clMode);
  pf.putInt("dir", (int)dirSign);
  pf.putFloat("fsol", fsOl);
  pf.putUChar("prapos", praPos ? 1 : 0);
  // parameter gesek dan feedforward (bisa diubah dari host: SET fk/fs/vs/vs2/...)
  pf.putFloat("fk", P.Fk);
  pf.putFloat("fs", P.Fs);
  pf.putFloat("vs", P.vs);
  pf.putFloat("vs2", P.vs2);
  pf.putFloat("beq", P.beq);
  pf.putFloat("tk", P.Tk);
  pf.putFloat("ws", P.ws);
  pf.putFloat("ffgain", P.ffGain);
  pf.end();
}

void loadPrefs() {
  Preferences pf;
  pf.begin("swingup", true);
  xpc  = pf.getFloat("xpc", xpc);
  thpc = pf.getFloat("thpc", thpc);
  vsup = pf.getFloat("vsup", vsup);
  xLim = pf.getFloat("xlim", xLim);
  uMax = pf.getFloat("umax", uMax);
  C.trigCart = pf.getUChar("trig", C.trigCart ? 1 : 0) != 0;
  C.visc     = pf.getUChar("visc", C.visc ? 1 : 0) != 0;
  C.kick     = pf.getUChar("kick", C.kick ? 1 : 0) != 0;
  C.est      = pf.getUChar("est", C.est);
  // mode PDM: kunci baru "pdmode" (0/1/2); bila belum ada pakai kunci lama "pdm"
  uint8_t pm = pf.getUChar("pdmode", 255);
  if (pm > 2) pm = pf.getUChar("pdm", C.pdmMode != 0 ? 1 : 0) != 0 ? 2 : 0;
  C.pdmMode = pm;
  pdmAmp  = pf.getFloat("pdmamp", pdmAmp);
  pdmFreq = pf.getULong("pdmfreq", pdmFreq);
  tdec       = pf.getUShort("tdec", tdec);
  C.clMode   = pf.getUChar("clmode", C.clMode);
  dirSign    = (int8_t)pf.getInt("dir", dirSign);
  fsOl       = pf.getFloat("fsol", fsOl);
  praPos     = pf.getUChar("prapos", praPos ? 1 : 0) != 0;
  P.Fk     = pf.getFloat("fk", P.Fk);
  P.Fs     = pf.getFloat("fs", P.Fs);
  P.vs     = pf.getFloat("vs", P.vs);
  P.vs2    = pf.getFloat("vs2", P.vs2);
  P.beq    = pf.getFloat("beq", P.beq);
  P.Tk     = pf.getFloat("tk", P.Tk);
  P.ws     = pf.getFloat("ws", P.ws);
  P.ffGain = pf.getFloat("ffgain", P.ffGain);
  int el     = (int)pf.getUChar("elo", (uint8_t)eloSel);
  pf.end();
  applyElo(P, el);          // gain varian tersimpan -> parameter kendali
}

void startRun(int countdown) {
  if (armed) { Serial.println("#ERR sedang berjalan; kirim STOP dulu"); return; }
  if (!refXok || !refThok) {
    Serial.println("#ERR referensi encoder belum valid. Homing lalu kirim ZERO.");
    return;
  }
  if (fabsf((float)(encX.count - refX) * xpc) > xLim) {
    Serial.println("#ERR cart di luar XLIM; pusatkan dulu.");
    return;
  }
  for (int c = countdown; c > 0; --c) {
    Serial.printf("#INFO mulai dalam %d s\n", c);
    delay(1000);
  }
  while (Serial.available()) Serial.read();
  setMotor(0.0f);
  pdmHenti();
  P.xLim = xLim;
  P.uMax = uMax;
  sw::init(P, C);
  pdmSetFreq(pdmFreq);
  if (C.pdmMode != 0) pdmAlarm(true);   // ISR tetap digerbangi pdmAktif
  nTick = 0; nOverrun = 0; nDrop = 0; fallCnt = 0; telDiv = 0;
  lastU = 0.0f;
  tNext = esp_timer_get_time() + 2000;
  armed = true;
  Serial.printf("#OK armed trig=%d visc=%d kick=%d pdm=%d clmode=%u amp=%.3f fpdm=%lu\n",
                C.trigCart ? 1 : 0, C.visc ? 1 : 0, C.kick ? 1 : 0,
                (int)C.pdmMode, (unsigned)C.clMode,
                (double)pdmAmp, (unsigned long)pdmFreq);
}

void controlTick() {
  int32_t cx = encX.count;
  int32_t ct = encTh.count;
  float xm  = (float)(cx - refX)  * xpc;
  float thm = (float)(ct - refTh) * thpc;
  float phim = thm - PI;
  while (phim > PI)   phim -= 2.0f * PI;
  while (phim <= -PI) phim += 2.0f * PI;

  if (fabsf(xm) > xLim) { abortRun("batas |x| XLIM"); return; }

  sw::Tele t;
  float u = sw::step(xm, thm, t);

  // Realisasi duty: PDM lewat ISR timer, atau PWM langsung dari loop.
  // Gerbang mode: pdmMode 2 = semua mode, 1 = hanya fase balance (mode 3).
  // Mode 0 (menunggu pada CLMODE 1) SELALU lewat jalur PWM: modulator
  // sigma-delta dengan perintah nol menghasilkan pulsa +-amp bergantian
  // (rata-rata nol, tetapi motor bergetar) sehingga cart berdengung selama
  // pendulum masih ditegakkan manual. Jalur PWM memberi motor benar-benar 0.
  const bool modOn = ((C.pdmMode == 2) || (C.pdmMode == 1 && t.mode == 3)) &&
                     (t.mode != 0);
  if (modOn) {
    pdmUCmd  = u;            // duty yang diminta; rata-rata pulsa = nilai ini
    pdmAktif = true;         // ISR mulai menggerakkan motor
    lastU    = pdmUlast;     // yang dilaporkan = pulsa terakhir yang diterapkan
    t.u      = pdmUlast;
  } else {
    pdmAktif = false;        // motor dikembalikan ke loop
    lastU    = setMotor(u);
    t.u      = u;
  }
  ++nTick;

  if (t.mode == 3 && fabsf(t.phi) > P.phiFall) {
    if (++fallCnt > 125) { abortRun("pendulum jatuh (|phi| > 1,20 rad)"); return; }
  } else {
    fallCnt = 0;
  }

  if (++telDiv >= tdec) {
    telDiv = 0;
    uint8_t fl = (uint8_t)((t.flags & 0x09) | 0x10);
    pushTele(xm, phim, t, fl);
  }
}

// ======================= PERINTAH SERIAL =======================
void printHelp() {
  Serial.println(
    "#INFO ===== FIRMWARE GABUNGAN OPEN-LOOP + CLOSED-LOOP =====\n"
    "#INFO Umum\n"
    "  HELP / SHOW / POS / MON        bantuan, konfigurasi, posisi, monitor 5 Hz\n"
    "  ZERO / ZEROX / ZEROTH          set referensi (cart tengah, pendulum menggantung)\n"
    "  SETX <m/count>  SETTH <rad/count>  VSUP <V>  XLIM <m>  UMAX <duty>\n"
    "  DIR 1|-1     tanda motor (bawaan MOTOR_DIR); ikut SAVE\n"
    "  JOG <duty> <ms>  duty tetap sesaat tanpa kendali (uji arah + gesekan)\n"
    "  SAVE / LOAD / DEFAULTS   simpan, muat, atau kembalikan setelan ke bawaan\n"
    "#INFO CLOSED-LOOP\n"
    "  CLMODE 0|1   0 = kick + swing-up + handover + balance (bawaan)\n"
    "               1 = BALANCE SAJA: tanpa kick/swing-up, tunggu pendulum\n"
    "                   ditegakkan manual (|phi| <= 30 deg) lalu LQR\n"
    "  ARM [detik]  mulai kendali (countdown, bawaan 3 s)      STOP / X  hentikan\n"
    "  TRIG 0|1     0 = tiga syarat 6.1 saja; 1 = + kotak cart 30 mm / 0,15 m/s\n"
    "  VISC 0|1     suku viskos feedforward (beq/ku)*xdot\n"
    "  KICK 0|1     pulsa kick 0,35 duty selama 30 ms saat start (tidak dipakai\n"
    "               pada CLMODE 1)\n"
    "  TEL 0|1      telemetri biner on/off          TDEC <n>  desimasi (5 = 100 Hz)\n"
    "  SET <nama> <nilai>   ke, ki, apump, xref, kp, kd, ffsharp, ffgain,\n"
    "                       tramp, tkick, ukick, dan parameter GESEK:\n"
    "                       fk [N], fs [N], vs [m/s], vs2 [m/s] (=0 matikan\n"
    "                       dua suku), beq [N.s/m], tk [N.m], ws [rad/s]\n"
    "  ELO 0|1|2    varian observer: 0 baku, 1 cepat, 2 halus; ikut SAVE\n"
    "  EST 0|1      estimator: 0 = beda hingga tanpa lag (bawaan), 1 = ELO\n"
    "  PDM 0|1      ringkas: 0 = PWM, 1 = PDM penuh (sama dengan PDMMODE 2)\n"
    "  PDMMODE 0|1|2  realisasi duty: 0 PWM, 1 PDM hanya fase balance,\n"
    "                 2 PDM semua mode; ikut SAVE\n"
    "  FPDM <Hz>    carrier modulator PDM, 500..8000 (bawaan 2000); ikut SAVE\n"
    "  AMP <0..1>   amplitudo pulsa PDM, terpisah dari UMAX (bawaan 1,000)\n"
    "#INFO OPEN-LOOP (tanpa umpan balik; direkam ke RAM lalu dikirim CSV)\n"
    "  FSOL <Hz>    laju sampel uji open-loop, 100..1000 (bawaan 500)\n"
    "  REL <detik> [cd]                 u = 0, rekam pelepasan dari tegak\n"
    "  STEP <duty> <ms> [detik] [cd]    duty tetap 20..500 ms, pre-roll 200 ms\n"
    "  FORCE <duty> <f> <detik> [wave] [cd]\n"
    "        wave 0 = DOUBLET (bawaan, satu sisi nol)\n"
    "             1 = SINE    (cart berjalan satu arah)\n"
    "             2 = SQUARE  (cart berjalan satu arah)\n"
    "             3 = CENTRE  (cos, cart dipra-posisi ke -X: ayunan +-X\n"
    "                          SIMETRIS terhadap nol, memakai rel dua arah)\n"
    "  MOVEX <mm> [ms]  pra-posisi cart (gerakan persiapan, bukan percobaan)\n"
    "  XSTART <mm>|AUTO posisi awal pilihan untuk FORCE CENTRE (AUTO = -X)\n"
    "  PREPOS 0|1   pra-posisi otomatis pada FORCE CENTRE (bawaan 1)\n"
    "  X / STOP     hentikan sekarang. SELAMA uji open-loop berjalan, loop utama\n"
    "               diblokir sehingga hanya huruf 'x' yang terbaca sebagai batal;\n"
    "               saklar daya motor adalah satu-satunya stop seketika.\n"
    "#INFO Telemetri closed-loop: 40 bita, kerangka 0xA5 0x5A + CRC16.");
}

void handleSet(const String& s) {
  if (armed) { Serial.println("#ERR hentikan dulu sebelum mengubah gain"); return; }
  char key[16] = {0};
  float v = 0;
  if (sscanf(s.c_str(), "SET %15s %f", key, &v) != 2) {
    Serial.println("#ERR format: SET <nama> <nilai>");
    return;
  }
  if      (!strcasecmp(key, "ke"))      P.ke = v;
  else if (!strcasecmp(key, "ki"))      P.ki = v;
  else if (!strcasecmp(key, "apump"))   P.aPump = v;
  else if (!strcasecmp(key, "xref"))    P.xRefMax = v;
  else if (!strcasecmp(key, "kp"))      P.kp = v;
  else if (!strcasecmp(key, "kd"))      P.kd = v;
  else if (!strcasecmp(key, "ffsharp")) P.ffSharp = v;
  else if (!strcasecmp(key, "ffgain"))  P.ffGain = v;
  else if (!strcasecmp(key, "tramp"))   P.Tramp = v;
  else if (!strcasecmp(key, "tkick"))   P.Tkick = v;
  else if (!strcasecmp(key, "ukick"))   P.uKick = v;
  // --- parameter gesek: dipakai model estimasi (deriv) DAN feedforward ---
  else if (!strcasecmp(key, "fk"))      P.Fk = v;
  else if (!strcasecmp(key, "fs"))      P.Fs = v;
  else if (!strcasecmp(key, "vs"))      P.vs = v;
  else if (!strcasecmp(key, "vs2"))     P.vs2 = v;
  else if (!strcasecmp(key, "beq"))     P.beq = v;
  else if (!strcasecmp(key, "tk"))      P.Tk = v;
  else if (!strcasecmp(key, "ws"))      P.ws = v;
  else { Serial.println("#ERR nama parameter tidak dikenal"); return; }

  // penjagaan nilai yang membuat model tidak fisis
  if (P.vs  <= 1e-6f) P.vs  = 0.020f;
  if (P.ws  <= 1e-6f) P.ws  = 0.020f;
  if (P.vs2 <  0.0f)  P.vs2 = 0.0f;
  if (P.Fk  <  0.0f)  P.Fk  = 0.0f;
  if (P.Fs  <  P.Fk) { P.vs2 = 0.0f; Serial.println("#WARN Fs < Fk: gesek dua suku dimatikan (vs2 = 0)"); }

  sw::init(P, C);
  Serial.println("#INFO SET berlaku sekarang; kirim SAVE untuk menyimpan ke flash");
  showState();
}

void handleLine(String s) {
  s.trim();
  if (s.length() == 0) return;
  char cmd[16] = {0};
  float a = 0, b = 0, c = 0, d = 0, e = 0;
  int n = sscanf(s.c_str(), "%15s %f %f %f %f %f", cmd, &a, &b, &c, &d, &e);
  if (n < 1) return;

  if      (!strcasecmp(cmd, "HELP")) printHelp();
  else if (!strcasecmp(cmd, "SHOW")) showState();
  else if (!strcasecmp(cmd, "POS"))  showState();
  else if (!strcasecmp(cmd, "MON"))  monitor();
  else if (!strcasecmp(cmd, "ZERO")) {
    refX = encX.count; refTh = encTh.count; refXok = refThok = true;
    Serial.println("#OK zero (x dan theta)"); showState();
  }
  else if (!strcasecmp(cmd, "ZEROX"))  { refX  = encX.count;  refXok  = true; Serial.println("#OK zero x"); }
  else if (!strcasecmp(cmd, "ZEROTH")) { refTh = encTh.count; refThok = true; Serial.println("#OK zero theta"); }
  else if (!strcasecmp(cmd, "SETX")  && n >= 2 && a > 0) { xpc = a;  savePrefs(); Serial.println("#OK"); showState(); }
  else if (!strcasecmp(cmd, "SETTH") && n >= 2 && a > 0) { thpc = a; savePrefs(); Serial.println("#OK"); showState(); }
  else if (!strcasecmp(cmd, "VSUP")  && n >= 2 && a > 0) { vsup = a; savePrefs(); Serial.println("#OK"); }
  else if (!strcasecmp(cmd, "XLIM")  && n >= 2 && a > 0) { xLim = a; savePrefs(); Serial.println("#OK"); showState(); }
  else if (!strcasecmp(cmd, "UMAX")  && n >= 2 && a > 0 && a <= 1.0f) { uMax = a; savePrefs(); Serial.println("#OK"); showState(); }
  else if (!strcasecmp(cmd, "TRIG")  && n >= 2) { C.trigCart = (a != 0); sw::setCfg(C); savePrefs(); showState(); }
  else if (!strcasecmp(cmd, "VISC")  && n >= 2) { C.visc = (a != 0); sw::setCfg(C); savePrefs(); showState(); }
  else if (!strcasecmp(cmd, "KICK")  && n >= 2) { C.kick = (a != 0); sw::setCfg(C); savePrefs(); showState(); }
  else if (!strcasecmp(cmd, "PDM")   && n >= 2) {
    if (armed) { Serial.println("#ERR hentikan dulu sebelum mengubah PDM"); return; }
    C.pdmMode = (a != 0) ? 2 : 0;        // kompatibilitas: 1 = PDM penuh
    sw::setCfg(C); savePrefs(); sw::init(P, C); showState();
  }
  else if (!strcasecmp(cmd, "PDMMODE") && n >= 2) {
    if (armed) { Serial.println("#ERR hentikan dulu sebelum mengubah PDM"); return; }
    int m = (int)lroundf(a);
    if (m < 0 || m > 2) { Serial.println("#ERR PDMMODE 0|1|2 (0 PWM, 1 balance, 2 penuh)"); return; }
    C.pdmMode = (uint8_t)m;
    sw::setCfg(C); savePrefs(); sw::init(P, C); showState();
  }
  else if (!strcasecmp(cmd, "FPDM")  && n >= 2) {
    if (armed) { Serial.println("#ERR hentikan dulu sebelum mengubah carrier"); return; }
    if (a < 500.0f || a > 8000.0f) { Serial.println("#ERR FPDM 500..8000 Hz"); return; }
    pdmSetFreq((uint32_t)lroundf(a));
    savePrefs(); showState();
  }
  else if (!strcasecmp(cmd, "AMP")   && n >= 2) {
    if (armed) { Serial.println("#ERR hentikan dulu sebelum mengubah amplitudo"); return; }
    if (a <= 0.0f || a > 1.0f) { Serial.println("#ERR AMP 0..1"); return; }
    pdmAmp = a;
    const float dutyBreak = (P.ku > 0.0f) ? P.Fs / P.ku : 0.0f;
    if (pdmAmp <= dutyBreak)
      Serial.printf("#WARN amp %.3f <= Fs/ku %.3f: PDM tidak akan melepas gesekan statik\n",
                    (double)pdmAmp, (double)dutyBreak);
    savePrefs(); showState();
  }
  else if (!strcasecmp(cmd, "EST")   && n >= 2) {
    if (armed) { Serial.println("#ERR hentikan dulu sebelum mengubah estimator"); return; }
    C.est = (a != 0) ? 1 : 0; sw::setCfg(C); savePrefs(); sw::init(P, C); showState();
  }
  // ---------------- closed-loop: pilih titik masuk ----------------
  else if (!strcasecmp(cmd, "CLMODE") && n >= 2) {
    if (armed) { Serial.println("#ERR hentikan dulu sebelum mengubah CLMODE"); return; }
    const int m = (int)lroundf(a);
    if (m < 0 || m > 1) {
      Serial.println("#ERR CLMODE 0|1 (0 = swing-up lalu balance, 1 = balance saja)");
      return;
    }
    C.clMode = (uint8_t)m;
    sw::setCfg(C); sw::init(P, C); savePrefs(); showState();
  }
  // ---------------- open-loop: setelan dan uji ----------------
  else if (!strcasecmp(cmd, "FSOL")  && n >= 2 && a >= 100 && a <= 1000) {
    if (armed) { Serial.println("#ERR hentikan dulu sebelum mengubah FSOL"); return; }
    fsOl = a; savePrefs();
    Serial.printf("#OK fsol=%.0f Hz (batas memori %lu sampel = %.1f s)\n",
                  (double)fsOl, (unsigned long)olNmax,
                  (double)(olNmax > 0 ? (float)olNmax / fsOl : 0.0f));
  }
  else if (!strcasecmp(cmd, "XSTART")) {
    // XSTART <mm>   posisi awal pilihan untuk FORCE CENTRE
    // XSTART AUTO   hitung otomatis x0 = -X dari duty dan frekuensi
    xstartOv = (n >= 2 && a > -0.5f) ? a * 1.0e-3f : NAN;
    if (isfinite(xstartOv)) Serial.printf("#OK xstart=%+.2f mm\n", (double)(1e3f * xstartOv));
    else                    Serial.println("#OK xstart otomatis (-X)");
  }
  else if (!strcasecmp(cmd, "PREPOS") && n >= 2) {
    praPos = (a != 0); savePrefs();
    Serial.printf("#OK prapos=%d\n", praPos ? 1 : 0);
  }
  else if (!strcasecmp(cmd, "DIR")   && n >= 2 && (a == 1.0f || a == -1.0f)) {
    if (armed) { Serial.println("#ERR hentikan dulu sebelum mengubah DIR"); return; }
    dirSign = (a > 0.0f) ? 1 : -1; savePrefs();
    Serial.printf("#OK DIR %d (kirim SAVE bila ingin permanen)\n", (int)dirSign);
  }
  else if (!strcasecmp(cmd, "MOVEX") && n >= 2) {
    if (armed) { Serial.println("#ERR sedang berjalan; kirim STOP dulu"); return; }
    if (!refXok) { Serial.println("#ERR kirim ZERO dulu"); return; }
    const uint32_t ms = (n >= 3 && b > 0) ? (uint32_t)b : 8000;
    olMoveTo(a * 1.0e-3f, 2.0e-3f, ms);
    showState();
  }
  else if (!strcasecmp(cmd, "REL")   && n >= 2 && a > 0) {
    if (a < 0.3f || a > 15.0f) { Serial.println("#ERR durasi REL 0.3..15 s"); return; }
    OlCfg oc; oc.test = OL_REL; oc.wave = OL_DOUBLET; oc.duty = 0.0f;
    oc.stepS = 0.0f; oc.freq = 0.0f; oc.dur = a; oc.x0 = 0.0f;
    oc.countdown = (n >= 3) ? (int)b : 3;
    olRun(oc);
  }
  else if (!strcasecmp(cmd, "STEP")  && n >= 3) {
    const float duty = a, stepMs = b;
    if (fabsf(duty) < 0.02f || fabsf(duty) > 1.0f) { Serial.println("#ERR |duty| 0.02..1.0"); return; }
    if (stepMs < 20.0f || stepMs > 500.0f) { Serial.println("#ERR ms 20..500"); return; }
    OlCfg oc; oc.test = OL_STEP; oc.wave = OL_DOUBLET; oc.duty = duty;
    oc.stepS = stepMs * 1.0e-3f; oc.freq = 0.0f; oc.x0 = 0.0f;
    float dur = (n >= 4 && c > 0.0f) ? c : (OL_PRE_ROLL + oc.stepS + 1.0f);
    const float durMin = OL_PRE_ROLL + oc.stepS + 0.2f;
    if (dur < durMin) dur = durMin;
    if (dur > 15.0f)  dur = 15.0f;
    oc.dur = dur;
    oc.countdown = (n >= 5) ? (int)d : 1;
    olRun(oc);
  }
  else if (!strcasecmp(cmd, "FORCE") && n >= 4) {
    const float duty = a, freq = b, dur = c;
    const int wave = (n >= 5) ? (int)lroundf(d) : (int)OL_DOUBLET;
    if (fabsf(duty) < 0.02f || fabsf(duty) > 1.0f) { Serial.println("#ERR |duty| 0.02..1.0"); return; }
    if (freq < 0.2f || freq > 5.0f) { Serial.println("#ERR freq 0.2..5 Hz"); return; }
    if (dur < 0.5f || dur > 15.0f) { Serial.println("#ERR durasi FORCE 0.5..15 s"); return; }
    if (wave < 0 || wave > 3) { Serial.println("#ERR gelombang 0..3"); return; }
    OlCfg oc; oc.test = OL_FORCE; oc.wave = (uint8_t)wave; oc.duty = duty;
    oc.stepS = 0.0f; oc.freq = freq; oc.dur = dur; oc.x0 = 0.0f;
    oc.countdown = (n >= 6) ? (int)e : 1;
    olRun(oc);
  }
  else if (!strcasecmp(cmd, "DEFAULTS")) {
    if (armed) { Serial.println("#ERR hentikan dulu sebelum DEFAULTS"); return; }
    P = defaultParams();
    C.trigCart = false; C.visc = true; C.kick = true;
    C.est = 0; C.pdmMode = 2; C.clMode = 0;
    xpc = 0.100f / 2400.0f; thpc = 2.0f * PI / 4000.0f;
    xLim = 0.100f; uMax = 1.0f; vsup = 12.0f; tdec = 5;
    fsOl = 500.0f; praPos = true; xstartOv = NAN;
    pdmAmp = 1.0f; pdmFreq = 2000; dirSign = (int8_t)MOTOR_DIR;
    pdmSetFreq(pdmFreq);
    P.xLim = xLim; P.uMax = uMax;
    sw::init(P, C); savePrefs();
    Serial.println("#OK defaults"); showState();
  }
  else if (!strcasecmp(cmd, "ELO")   && n >= 2) {
    int e = (int)lroundf(a);
    if (e < 0 || e >= ELO_NVAR) {
      Serial.println("#ERR ELO 0|1|2 (0 baku, 1 cepat, 2 halus)");
      return;
    }
    if (armed) { Serial.println("#ERR hentikan dulu sebelum mengubah observer"); return; }
    applyElo(P, e);
    sw::init(P, C);
    savePrefs();
    showState();
  }
  else if (!strcasecmp(cmd, "TEL")   && n >= 2) { teleOn = (a != 0); Serial.printf("#OK telemetri %d\n", teleOn ? 1 : 0); }
  else if (!strcasecmp(cmd, "TDEC")  && n >= 2 && a >= 1 && a <= 50) { tdec = (uint16_t)a; savePrefs(); Serial.printf("#OK tdec=%u\n", tdec); }
  else if (!strcasecmp(cmd, "SET"))  handleSet(s);
  else if (!strcasecmp(cmd, "ARM") || !strcasecmp(cmd, "RUN")) {
    int cd = (n >= 2) ? (int)a : 3;
    if (cd < 0) cd = 0;
    startRun(cd);
  }
  else if (!strcasecmp(cmd, "JOG") && n >= 2) {
    uint32_t ms = (n >= 3 && b > 0) ? (uint32_t)b : 300;
    jogTest(a, ms);
  }
  else if (!strcasecmp(cmd, "STOP") || !strcasecmp(cmd, "X")) {
    armed = false; pdmHenti(); setMotor(0.0f); lastU = 0.0f; Serial.println("#OK stop");
  }
  else if (!strcasecmp(cmd, "SAVE")) {
    if (armed) { Serial.println("#ERR hentikan dulu sebelum SAVE (tulis flash mengganggu timer)"); return; }
    savePrefs(); Serial.println("#OK disimpan");
  }
  else if (!strcasecmp(cmd, "LOAD")) {
    if (armed) { Serial.println("#ERR hentikan dulu sebelum LOAD"); return; }
    loadPrefs(); sw::init(P, C); Serial.println("#OK dimuat"); showState();
  }
  else Serial.println("#ERR perintah tidak dikenal (ketik HELP)");
}

void handleSerial() {
  static String line;
  int budget = 128;                 // batasi kerja per pemanggilan
  while (Serial.available() && budget-- > 0) {
    char ch = (char)Serial.read();
    if (ch == '\n' || ch == '\r') {
      if (line.length()) { handleLine(line); line = ""; }
    } else if (line.length() < 96) {
      line += ch;
    }
  }
}

// ======================= SETUP / LOOP =======================
void setup() {
  Serial.begin(SERIAL_BAUD);
  delay(300);

  P = defaultParams();
  C.trigCart = false;     // bawaan: varian terbaru (tanpa kotak cart)
  C.visc     = true;      // bawaan: suku viskos aktif
  C.kick     = true;
  C.est      = 0;         // bawaan: estimator beda hingga tanpa lag
  C.pdmMode  = 2;         // bawaan: PDM di semua mode (seperti versi PDM lama)
  C.clMode   = 0;         // bawaan: kick + swing-up + handover + balance
  dirSign    = (int8_t)MOTOR_DIR;
  loadPrefs();
  P.xLim = xLim;
  P.uMax = uMax;
  sw::init(P, C);

  initMotor();
  pdmSetup();             // timer modulator; alarm baru menyala saat ARM
  initEnc(encX);
  initEnc(encTh);

  qTele = xQueueCreate(32, FRAME_LEN);
  xTaskCreatePinnedToCore(teleTask, "tele", 4096, nullptr, 5, nullptr, 0);

  Serial.printf("#INFO ESP32 OL+CL %s siap (open-loop REL/STEP/FORCE + closed-loop). Ketik HELP.\n",
                FW_VERSION);
  Serial.println("#INFO Homing manual lalu kirim ZERO sebelum uji apa pun.");
  Serial.printf("#INFO loop kendali %.1f Hz (Ts = %.1f ms), telemetri %u bita; "
                "uji open-loop %.0f Hz\n",
                1.0f / P.Ts, P.Ts * 1000.0f, (unsigned)FRAME_LEN, (double)fsOl);
  showState();
}

void loop() {
  handleSerial();

  if (!armed) {
    delay(1);
    return;
  }

  int64_t now = esp_timer_get_time();
  while (now < tNext) {                 // tunggu sampai deadline (jitter ~us)
    now = esp_timer_get_time();
  }
  if (now - tNext > (int64_t)(P.Ts * 1e6f) + 1) ++nOverrun;
  tNext += (int64_t)(P.Ts * 1e6f);

  controlTick();
}