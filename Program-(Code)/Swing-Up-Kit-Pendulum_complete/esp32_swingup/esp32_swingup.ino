/*
  esp32_swingup.ino  —  VERSI PDM
  EL4031 Sistem Kendali Multivariabel — Tugas Besar Kit 2
  Kendali swing-up energi + handover LQR + observer ELO pada ESP32.

  Berkas ini adalah salinan Program-(Code)/Swing-Up-Kit-Pendulum/esp32_swingup/
  dengan SATU perubahan perilaku: duty motor tidak lagi kontinu (PWM) tetapi
  direalisasikan sebagai PDM (pulse-density modulation) melalui modulator
  sigma-delta orde-1 di swingup_core.cpp langkah (4b). Seluruh angka parameter,
  gain, syarat handover, dan protokol serial TIDAK berubah.

    PDM 1 : motor selalu diberi duty +-UMAX; besarnya gaya diatur oleh fraksi
            waktu di tiap arah, rata-rata lokalnya sama dengan duty hasil
            saturasi. Bawaan saat boot.
    PDM 0 : kembali ke perilaku lama (duty kontinu lewat PWM 12 bit 5 kHz),
            berguna untuk membandingkan tanpa mengunggah ulang firmware.

  Alasan: pada kit ini |duty| harus melewati u0 = Fs/ku = 0,70 untuk lepas
  dari gesekan statis, sedangkan feedforward gesek hanya (Fk/ku) = 0,39 dan
  LQR tidak punya aksi integral. Akibatnya cart menempel dan meluncur jauh
  (ayunan 57-201 mm di fase balance). Dengan PDM, |ku*u| = ku*UMAX selalu di
  atas Fs, jadi kontak tidak pernah mengunci dan gesekan yang bekerja menjadi
  kinetik — persis seperti model dan feedforward yang sudah ada.
  Simulasi: p2p fase balance 34,9 mm -> 2,0 mm (lihat
  Matlab/alternatif-solusi-amplitudo-cart/).

  Target : ESP32 Dev Module (Arduino-ESP32 core 2.0.x atau 3.x), 240 MHz.
  Serial : 115200 baud 8N1 (cukup untuk TDEC 5 = 100 Hz; TDEC 1 = 500 Hz
           hanya muat pada 460800).

  Isi
  - Encoder kuadratur x4 dua kanal (cart dan pendulum) lewat interrupt.
  - Driver motor H-bridge dengan perintah duty bertanda (DRIVER_MODE).
  - Loop kendali 2 ms (500 Hz) dengan jadwal absolut esp_timer.
  - Inti kendali di swingup_core.cpp: model acuan cart berbatas + pelacak,
    feedforward gesek Coulomb, MODULATOR PDM, observer ELO, LQR, dan syarat
    handover.
  - Dua varian syarat trigger, dapat dipilih saat berjalan:
      TRIG 0 : tiga syarat bagian 6.1 saja (|dE|/E* <= 1%, |phi| <= 30 deg,
               phi*phidot <= 0) — varian terbaru, batas keras |x| = XLIM.
      TRIG 1 : tiga syarat itu ditambah kotak cart tabel 14
               (|x| <= 30 mm, |xdot| <= 0,15 m/s) — varian lama.
  - Tiga varian observer ELO, satu berkas per varian, semuanya ikut
    dikompilasi dan dapat diganti saat berjalan lewat perintah serial:
      ELO 0 : baku  (elo_baku.h)  — nilai dokumen, bawaan saat boot
      ELO 1 : cepat (elo_cepat.h) — galat estimasi paling cepat redam
      ELO 2 : halus (elo_halus.h) — derau estimasi paling kecil (T5 < 60 ms)
    Pilihan ikut tersimpan dengan SAVE; bawaan boot juga dapat ditetapkan saat
    kompilasi dengan -DELO_VARIAN=1. Pasangannya di host Matlab/swingup/
    sw_elo_<nama>.m, dan kecocokan angkanya diperiksa sw_cek_elo_fw.m. Varian
    yang aktif dicetak sebagai baris #ELO.
  - Suku viskos feedforward dapat dinyalakan/dimatikan saat berjalan:
      VISC 1 : u_ff = (Fk/ku)*tanh(...) + (beq/ku)*xdot     (bawaan laporan)
      VISC 0 : u_ff = (Fk/ku)*tanh(...) saja
  - Modulator PDM dapat dinyalakan/dimatikan saat berjalan lewat PDM 0|1.
  - Telemetri biner 40 bita per sampel (lihat README.md). Medan u berisi duty
    YANG DITERAPKAN, jadi pada PDM nilainya +-UMAX; nilai rata-ratanya harus
    direkonstruksi di host (sw_fw_host menyimpan R.uMean).

  Keselamatan
  - Motor 0 saat boot, saat tidak armed, setelah STOP, dan saat |x| > XLIM.
  - Setelah handover, |phi| > 1,20 rad selama 250 ms menghentikan motor.
  - Tidak ada penahan mekanis: XLIM adalah batas perangkat lunak.
  - PDM membuat arus motor bolak-balik penuh setiap 2 ms. Mulai dengan UMAX
    1,0 hanya bila suplai dan driver (L298N) sanggup; pantau suhu motor dan
    arus suplai. UMAX < Fs/ku (0,70) membuat PDM tidak lagi melepaskan cart
    dari gesekan statik, dan UMAX < 1,0 juga mengurangi otoritas swing-up.

  Catatan
  - Pin mengikuti firmware pengukuran kit; cocokkan dengan wiring.
  - Referensi encoder tidak disimpan saat reboot: lakukan ZERO.
  - Sudut: theta = 0 saat pendulum menggantung, phi = theta - pi.
  - Parameter plant tetap mengacu ke Matlab/parameter_plant.m; angkanya tidak
    diubah oleh versi PDM ini.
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
#define MOTOR_DIR -1       // -1 bila arah motor terbalik

const uint32_t PWM_FREQ = 5000;
const uint8_t  PWM_BITS = 12;
const uint32_t PWM_MAX  = (1u << PWM_BITS) - 1;

uint32_t SERIAL_BAUD = 115200; //460800;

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
  bool fwd = ((u * (float)MOTOR_DIR) >= 0);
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
  bool fwd = ((u * (float)MOTOR_DIR) >= 0);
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
  Serial.printf("#CFG trig=%d visc=%d kick=%d est=%d pdm=%d xpc=%.9g thpc=%.9g "
                "xlim=%.3f umax=%.3f baud=%lu tdec=%u\n",
                C.trigCart ? 1 : 0, C.visc ? 1 : 0, C.kick ? 1 : 0,
                (int)C.est, (int)C.pdmMode, xpc, thpc, xLim, uMax,
                (unsigned long)SERIAL_BAUD, tdec);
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
    Serial.println("#INFO dx berlawanan tanda dengan duty: balik MOTOR_DIR lalu unggah ulang");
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
  Serial.printf("#OK armed trig=%d visc=%d kick=%d pdm=%d amp=%.3f fpdm=%lu\n",
                C.trigCart ? 1 : 0, C.visc ? 1 : 0, C.kick ? 1 : 0,
                (int)C.pdmMode, (double)pdmAmp, (unsigned long)pdmFreq);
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
  const bool modOn = (C.pdmMode == 2) || (C.pdmMode == 1 && t.mode == 3);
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
    "#INFO Perintah (akhiri Enter):\n"
    "  HELP / SHOW / POS / MON        bantuan, konfigurasi, posisi, monitor 5 Hz\n"
    "  ZERO / ZEROX / ZEROTH          set referensi (cart tengah, pendulum menggantung)\n"
    "  SETX <m/count>  SETTH <rad/count>  VSUP <V>  XLIM <m>  UMAX <duty>\n"
    "  TRIG 0|1     0 = tiga syarat 6.1 saja; 1 = + kotak cart 30 mm / 0,15 m/s\n"
    "  VISC 0|1     suku viskos feedforward (beq/ku)*xdot\n"
    "  KICK 0|1     pulsa kick 0,35 duty selama 30 ms saat start\n"
    "  TEL 0|1      telemetri biner on/off          TDEC <n>  desimasi (5 = 100 Hz)\n"
    "  SET <nama> <nilai>   ke, ki, apump, xref, kp, kd, ffsharp, ffgain,\n"
    "                       tramp, tkick, ukick, dan parameter GESEK:\n"
    "                       fk [N], fs [N], vs [m/s], vs2 [m/s] (=0 matikan\n"
    "                       dua suku), beq [N.s/m], tk [N.m], ws [rad/s]\n"
    "                       (SET langsung berlaku; kirim SAVE untuk menyimpan)\n"
    "  ELO 0|1|2    varian observer: 0 baku, 1 cepat, 2 halus; ikut SAVE\n"
    "  EST 0|1      estimator: 0 = beda hingga tanpa lag (bawaan), 1 = ELO\n"
    "  PDM 0|1      ringkas: 0 = PWM, 1 = PDM penuh (sama dengan PDMMODE 2)\n"
    "  PDMMODE 0|1|2  realisasi duty: 0 PWM, 1 PDM hanya fase balance,\n"
    "                 2 PDM semua mode; ikut SAVE\n"
    "  FPDM <Hz>    carrier modulator PDM, 500..8000 (bawaan 2000); ikut SAVE\n"
    "  AMP <0..1>   amplitudo pulsa PDM, terpisah dari UMAX (bawaan 1,000);\n"
    "                 harus > Fs/ku (~0,70) agar gesekan statik tetap lepas\n"
    "  ARM [detik]  mulai kendali (countdown, bawaan 3 s)      STOP / X  hentikan\n"
    "  JOG <duty> <ms>  duty tetap sesaat tanpa kendali (uji arah motor vs encoder)\n"
    "                   kit ini butuh |duty| > ~0,70 untuk lepas dari gesekan statis;\n"
    "                   JOG juga dibatasi UMAX, kirim UMAX 1.0 dulu\n"
    "  SAVE / LOAD  simpan atau muat kalibrasi dan setelan ke flash\n"
    "  Telemetri: 40 bita, lihat README.md (kerangka 0xA5 0x5A + CRC16).");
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
  float a = 0, b = 0;
  int n = sscanf(s.c_str(), "%15s %f %f", cmd, &a, &b);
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

  Serial.println("#INFO ESP32 swing-up siap. Ketik HELP.");
  Serial.println("#INFO Homing manual lalu kirim ZERO sebelum ARM.");
  Serial.printf("#INFO loop kendali %.1f Hz (Ts = %.1f ms), telemetri %u bita\n",
                1.0f / P.Ts, P.Ts * 1000.0f, (unsigned)FRAME_LEN);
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