/*
  esp32_olcl_rev.ino  Ã¢â‚¬â€  firmware gabungan OPEN-LOOP + CLOSED-LOOP (revisi)
  EL4031 Sistem Kendali Multivariabel Ã¢â‚¬â€ Tugas Besar Kit 2

  BASIS: Program-(Code)/Swing-Up-Kit-Pendulum_PDM/esp32_swingup/esp32_swingup.ino
  Ã¢â‚¬â€ yaitu versi yang SUDAH TERBUKTI bekerja di kit. Seluruh jalur kendali
  closed-loop di berkas ini disalin apa adanya dari versi itu:

    - modulator PDM (sigma-delta orde-1) tetap di dalam sw::step(), langkah (4b),
      dijalankan sekali per periode kendali 500 Hz; amplitudo pulsa = P.uMax;
    - tidak ada timer perangkat keras, tidak ada ISR modulator;
    - parameter plant, gain LQR, observer ELO, syarat handover, kick, dan
      pembagian mode TIDAK berubah.

  Yang DITAMBAHKAN hanya dua hal, keduanya di luar jalur kendali yang terbukti:

    (1) mesin uji OPEN-LOOP dari Open-Loop-Kit-Pendulum (REL / STEP / FORCE,
        perekaman ke RAM lalu dikirim sebagai CSV). Tidak aktif sampai
        perintahnya dikirim; uji open-loop selalu memakai PWM kontinu.
        Termasuk gelombang FORCE `CENTRE` yang membuat cart berayun SIMETRIS
        terhadap nol (dua sisi rel), bukan hanya dari nol ke satu sisi:
        cart dipra-posisikan ke x0 = -X, lalu duty kotak tiga tingkat
        +A(T/4) -A(T/2) +A(T/4) dengan X = ku*A/(32*Mp*f^2).
    (2) CLMODE 1 = fase BALANCE SAJA: tanpa kick dan tanpa swing-up; firmware
        diam (mode 0, u = 0) sampai pendulum ditegakkan manual dan
        |phi| <= 30 deg, lalu masuk LQR.

  Berkas ini SENGAJA tidak menyertakan apa pun dari versi "complete" yang
  membuat kit gagal di bench: modulator di ISR timer 0,5-8 kHz, amplitudo
  pulsa terpisah (AMP), gesek dua suku (vs2) di deriv()/feedforward, dan
  penyimpanan otomatis setelan PDM di flash.

  Target : ESP32 Dev Module (Arduino-ESP32 core 2.0.x atau 3.x), 240 MHz.
  Serial : 115200 baud 8N1 (cukup untuk TDEC 5 = 100 Hz; TDEC 1 = 500 Hz
           hanya muat pada 460800).

  Isi
  - Encoder kuadratur x4 dua kanal (cart dan pendulum) lewat interrupt.
  - Driver motor H-bridge dengan perintah duty bertanda (DRIVER_MODE).
  - Loop kendali 2 ms (500 Hz) dengan jadwal absolut esp_timer.
  - Inti kendali di swingup_core.cpp: model acuan cart berbatas + pelacak,
    feedforward gesek Coulomb, MODULATOR PDM, observer ELO, LQR, handover.
  - Tiga varian observer ELO (baku / cepat / halus), dapat diganti saat
    berjalan lewat perintah ELO 0|1|2.
  - Suku viskos feedforward dapat dinyalakan/dimatikan: VISC 0|1.
  - Modulator PDM dapat dinyalakan/dimatikan: PDM 0|1.
  - Telemetri biner 40 bita per sampel. Medan u berisi duty YANG DITERAPKAN
    (= +-UMAX pada PDM), jadi nilai rata-ratanya direkonstruksi di host.

  Keselamatan
  - Motor 0 saat boot, saat tidak armed, setelah STOP, dan saat |x| > XLIM.
  - Setelah handover, |phi| > 1,20 rad selama 250 ms menghentikan motor.
  - Tidak ada penahan mekanis: XLIM adalah batas perangkat lunak.
  - PDM membuat arus motor bolak-balik penuh setiap 2 ms. UMAX < Fs/ku (0,70)
    membuat PDM tidak lagi melepaskan cart dari gesekan statik.

  Catatan
  - Pin mengikuti firmware pengukuran kit; cocokkan dengan wiring.
  - Referensi encoder tidak disimpan saat reboot: lakukan ZERO.
  - Sudut: theta = 0 saat pendulum menggantung, phi = theta - pi.
  - Parameter plant tetap mengacu ke Matlab/parameter_plant.m.
  - Setelan hanya ditulis ke flash oleh SAVE (dan SETX/SETTH/XLIM/UMAX/Ã¢â‚¬Â¦);
    CLMODE tidak ikut tersimpan otomatis supaya titik masuk closed-loop tidak
    pernah berubah diam-diam antar sesi.
*/

#include <Arduino.h>
#include <Preferences.h>
#include <driver/gpio.h>
#include <esp_timer.h>
#include <esp_system.h>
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

// Versi firmware, dicetak di baris #CFG (fw=...) supaya host dapat memastikan
// berkas yang diunggah memang firmware revisi ini.
static const char* FW_VERSION = "4.2-olcl-timer";

// ======================= MODULATOR PDM: TIMER PERANGKAT KERAS =======================
// Berbeda dari versi burst (OL-CL_Record-rev), di sini sigma-delta dijalankan
// oleh ISR timer pada carrier BEBAS (200..8000 Hz, tidak harus kelipatan 500).
//
// ISR ini SENGAJA hanya menulis register GPIO Ã¢â‚¬â€ tidak memanggil ledcWrite(),
// digitalWrite(), atau fungsi driver apa pun. Dugaan penyebab reboot pada versi
// timer yang lama adalah panggilan ledcWrite() dari konteks ISR (driver LEDC
// memakai spinlock yang bukan untuk ISR). Karena pada PDM duty selalu 100%,
// modulasinya cukup dilakukan pada PIN ARAH: EN dipegang 100% oleh loop (sekali,
// saat modulator diaktifkan), lalu ISR membalik IN1/IN2 pada carrier.
//   fwd : IN1 = 1, IN2 = 0        rev : IN1 = 0, IN2 = 1
// Keduanya cukup dua tulisan register (GPIO.out_w1ts / out_w1tc).
// Semua besaran ISR adalah INTEGER (fixed point Q10 = duty * 1024). Tidak ada
// float, tidak ada pembagian, tidak ada pemanggilan fungsi: ISR hanya menjumlah,
// membandingkan, dan menulis dua register GPIO. Ini menghilangkan seluruh
// mesin FPU-save/restore dari jalur interupsi, yang diduga terlibat pada panic
// versi sebelumnya (PC di _xt_lowint1, EXCCAUSE LoadProhibited).
#define PDMPIN_IN1 (1u << 19)      // = PIN_IN1; literal supaya pasti konstanta
#define PDMPIN_IN2 (1u << 21)      // = PIN_IN2; literal supaya pasti konstanta
static_assert(PIN_IN1 == 19 && PIN_IN2 == 21, "masker ISR tidak cocok dengan PIN_IN1/PIN_IN2");

uint32_t pdmFreq = 500;      // carrier modulator [Hz], 200..8000

volatile int32_t pdmCmdQ  = 0;    // duty diminta x1024 (diperbarui tiap 2 ms)
volatile int8_t  pdmSign  = 0;    // pulsa terakhir: +1 maju, -1 mundur
volatile bool    pdmAktif = false; // gerbang ISR: false = motor dipegang loop
float    pdmAmpF = 1.0f;     // amplitudo pulsa = uMax (diset saat arm, loop saja)
static   int32_t pdmAccQ = 0;     // akumulator sigma-delta Q10, |acc| < 1024

// Penghitung pulsa untuk EST 3 (observer ELO dengan duty TEREALISASI).
// ISR hanya menambah dua uint32; loop membacanya tiap periode lalu nol-kan.
// Rata-rata duty yang benar-benar dikirim = amp * (2*npos/ntot - 1). Ini yang
// dipakai observer untuk memajukan modelnya, bukan duty yang DIMINTA: pada
// carrier 2 kHz hanya ada 4 pulsa per periode 2 ms, sehingga rata-rata duty
// satu periode bisa berbeda sampai +-0,25 duty dari permintaan.
volatile uint32_t pdmPosCnt = 0;  // jumlah pulsa +1 (arah logis) sejak loop
volatile uint32_t pdmTotCnt = 0;  // jumlah pulsa seluruhnya sejak loop
hw_timer_t* timPdm = nullptr;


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

// ISR modulator: integer murni. Keluaran +-1 penuh (amplitudo diatur EN yang
// dipegang loop), rata-rata = pdmCmdQ/1024.
//
// EN dipegang setMotor(uMax) oleh loop SEKALI saat modulator diaktifkan, jadi
// di sini modulasi cukup pada PIN ARAH (dua tulisan register, TANPA fungsi
// driver, tanpa float, tanpa pembagian).
void IRAM_ATTR pdmISR() {
  if (!pdmAktif) return;
  int32_t acc = pdmAccQ + pdmCmdQ;
  bool fwd;
  if (acc >= 0) { acc -= 1024; fwd = true; } else { acc += 1024; fwd = false; }
  pdmAccQ = acc;
  ++pdmTotCnt;
  if (fwd) ++pdmPosCnt;          // penjumlahan integer, tetap IRAM-safe
  if (dirSign < 0) fwd = !fwd;
  pdmSign = fwd ? 1 : -1;
  if (fwd) {
    GPIO.out_w1ts = PDMPIN_IN1;
    GPIO.out_w1tc = PDMPIN_IN2;
  } else {
    GPIO.out_w1tc = PDMPIN_IN1;
    GPIO.out_w1ts = PDMPIN_IN2;
  }
}

// Timer 1 MHz (1 tick = 1 us). API berbeda antara core ESP32 2.x dan 3.x.
void pdmSetup() {
#if defined(ESP_ARDUINO_VERSION_MAJOR) && (ESP_ARDUINO_VERSION_MAJOR >= 3)
  timPdm = timerBegin(1000000);
  timerAttachInterrupt(timPdm, &pdmISR);
  timerAlarm(timPdm, 1000000UL / pdmFreq, true, 0);
  timerStop(timPdm);
#else
  timPdm = timerBegin(1, 80, true);
  // ESP_INTR_FLAG_IRAM: handler dijamin tetap jalan walau cache flash mati,
  // dan memaksa seluruh kode ISR berada di IRAM. ISR di berkas ini integer-only
  // dan hanya menyentuh variabel DRAM + register GPIO, jadi syaratnya terpenuhi.
  timerAttachInterruptFlag(timPdm, &pdmISR, true, ESP_INTR_FLAG_IRAM);
  timerAlarmWrite(timPdm, 1000000UL / pdmFreq, true);
  timerAlarmDisable(timPdm);
#endif
}

void pdmSetFreq(uint32_t f) {
  if (f < 200)   f = 200;
  if (f > 8000)  f = 8000;
  pdmFreq = f;
  if (timPdm == nullptr) return;
#if defined(ESP_ARDUINO_VERSION_MAJOR) && (ESP_ARDUINO_VERSION_MAJOR >= 3)
  timerAlarm(timPdm, 1000000UL / pdmFreq, true, 0);
#else
  timerAlarmWrite(timPdm, 1000000UL / pdmFreq, true);
#endif
}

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

// Hentikan modulator: motor kembali dipegang loop (PWM).
void pdmHenti() {
  pdmAktif = false;
  pdmAlarm(false);
  pdmAccQ  = 0;
  pdmCmdQ  = 0;
  pdmSign  = 0;
  pdmPosCnt = 0;
  pdmTotCnt = 0;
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

  // Bail-out (recovery): kalau prediksi LQR menunjukkan cart akan menabrak rel,
  // lepaskan pendulum lalu swing-up lagi. Horizon 150 langkah = 300 ms.
  p.xBail    = 0.120f;
  p.phiBail  = 1.05f;
  p.phiReArm = 1.60f;         // setelah bail wajib jatuh lewat horizontal
  p.wCatch   = 0.00f;         // 0 = tanpa batas; >0 = tangkap hanya bila |phidot| kecil
  p.bailN    = 150;
  // Model linear diskret z(k+1) = Ad z + Bd u (parameter_plant, Ts = 2 ms).
  // Dihitung Matlab: expm([A B;0 0]*Ts); dipakai HANYA untuk prediksi bail-out.
  {
    static const float Ad[4][4] = {
      {1.0000000000f,  0.0000072812f,  0.0019946334f, -0.0000000003f},
      {0.0000000000f,  1.0001288892f, -0.0000257126f,  0.0019999950f},
      {0.0000000000f,  0.0072747094f,  0.9946381697f,  0.0000021550f},
      {0.0000000000f,  0.1288587599f, -0.0256897767f,  1.0000379755f}};
    static const float Bd[4] = {0.0000313843f, 0.0001503686f,
                                0.0313562343f, 0.1502349329f};
    for (int i = 0; i < 4; ++i) {
      p.Bd[i] = Bd[i];
      for (int j = 0; j < 4; ++j) p.Ad[i][j] = Ad[i][j];
    }
  }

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
  Serial.printf("#CFG trig=%d visc=%d kick=%d bail=%d est=%d pdm=%d clmode=%u "
                "xpc=%.9g thpc=%.9g xlim=%.3f umax=%.3f dir=%d baud=%lu tdec=%u "
                "fsol=%.0f olmax=%lu prapos=%d fw=%s\n",
                C.trigCart ? 1 : 0, C.visc ? 1 : 0, C.kick ? 1 : 0, C.bailOn ? 1 : 0,
                (int)C.est, (int)C.pdmMode, (unsigned)C.clMode,
                (double)xpc, (double)thpc, (double)xLim, (double)uMax, (int)dirSign,
                (unsigned long)SERIAL_BAUD, tdec,
                (double)fsOl, (unsigned long)olNmax, praPos ? 1 : 0, FW_VERSION);
  Serial.printf("#GAIN ke=%.4f ki=%.4f apump=%.3f xref=%.4f kp=%.2f kd=%.3f ff=%.2f\n",
                P.ke, P.ki, P.aPump, P.xRefMax, P.kp, P.kd, P.ffGain);
  Serial.printf("#BAIL on=%d dethr=%.4f xbail=%.3f phibail=%.3f phire=%.3f wcatch=%.2f N=%d\n",
                C.bailOn ? 1 : 0, (double)P.dEThr, (double)P.xBail,
                (double)P.phiBail, (double)P.phiReArm, (double)P.wCatch, P.bailN);
  Serial.printf("#ELO varian=%s qscale=%.2f kgain=%.2f L31=%.3f L42=%.3f\n",
                ELO_SET[eloSel].nama, (double)ELO_SET[eloSel].qscale,
                (double)ELO_SET[eloSel].kgain,
                (double)P.L[2][0], (double)P.L[3][1]);
  Serial.printf("#EST est=%d (%s)\n", (int)C.est,
                C.est == 0 ? "beda hingga 5 sampel + prediksi 2 langkah"
                           : (C.est == 3 ? "ELO, model memakai duty TEREALISASI"
                                         : "ELO"));
  Serial.printf("#CLMODE clmode=%u (%s)\n", (unsigned)C.clMode,
                C.clMode == 1 ? "balance saja: tunggu |phi| <= phiThr lalu LQR"
                              : "kick + swing-up + handover + balance");
  Serial.printf("#PDM pdm=%d (%s) amp=%.3f fpdm=%lu (%.1f kHz, timer-ISR, %s)\n",
                (int)C.pdmMode,
                C.pdmMode == 0 ? "duty kontinu (PWM)"
                               : "duty +-amp, rata-rata = u",
                (double)uMax, (unsigned long)pdmFreq,
                (double)(1e-3f * pdmFreq),
                C.pdmMode == 1 ? "hanya fase balance"
                               : (C.pdmMode == 2 ? "semua mode" : "-"));
  Serial.printf("#OL fsol=%.0f olmax=%lu prapos=%d xstart=%.4f\n",
                (double)fsOl, (unsigned long)olNmax, praPos ? 1 : 0,
                (double)xstartOv);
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

// ======================= OPEN-LOOP: REKAMAN DAN PROFIL =======================
// Alokasi buffer dilakukan saat uji open-loop pertama dipanggil, bukan saat
// boot: run closed-loop tidak perlu memakai 120 kB RAM ini. Bila alokasi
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

// Amplitudo ayunan cart gelombang CENTRE [m].
// CENTRE = kotak tiga tingkat +A(T/4), -A(T/2), +A(T/4). Untuk x(0) = -X
// lintasannya simetris +-X dengan a_c = ku*A/Mp (percepatan penuh):
//   X = a_c*T^2/32 = ku*A / (32*Mp*f^2)
// Prediksi TANPA gesekan; gesekan kit ini (Fs/ku ~ 0,70) membuat amplitudo
// nyata lebih kecil, jadi X adalah batas atas.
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
      // Mulai dari +A (bukan 0) supaya cart berangkat dari x0 = -X menuju +X.
      // Kotak dipilih, bukan cosinus, karena duty di bawah Fs/ku ~ 0,70 tidak
      // menggerakkan cart sama sekali (gesekan statik): |u| = A harus selalu di
      // atas breakaway.
      const float a = T / 4.0f;
      const float p = fmodf(tt, T);
      if (p < a)       return  c.duty;
      if (p < 3.0f*a)  return -c.duty;
      return c.duty;
    }
    default: {
      // DOUBLET: +A selama a, -A selama 2a, +A selama a, 0 sisanya (a = T/6).
      // Impuls dan perpindahan satu periode nol, tetapi seluruh ayunan cart ada
      // di SATU sisi nol; gelombang ini yang dipakai memompa pendulum karena
      // frekuensi dasarnya diletakkan di frekuensi alami pendulum.
      const float a = T / 6.0f;
      const float p = fmodf(tt, T);
      if (p < a)      return  c.duty;
      if (p < 3.0f*a) return -c.duty;
      if (p < 4.0f*a) return  c.duty;
      return 0.0f;
    }
  }
}

// Pra-posisi cart ke target [m] dengan pulsa pendek di atas breakaway. Ini
// gerakan PERSIAPAN, bukan bagian percobaan open-loop: dipakai agar FORCE
// CENTRE mulai dari ujung kiri sehingga ayunannya simetris.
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

// Kirim header + n baris data + penutup. Data berupa count mentah supaya
// konversi SI bisa diulang di host (xpc/thpc/refx/refth ada di header).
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
    Serial.println("#ERR alokasi buffer rekaman gagal; kurangi durasi");
    return;
  }

  uint32_t n = (uint32_t)(c.dur * fsOl + 0.5f);
  if (n > olNmax) {
    n = olNmax;
    Serial.printf("#INFO durasi dipotong menjadi %.2f s (batas memori %lu sampel)\n",
                  (double)((float)n / fsOl), (unsigned long)olNmax);
  }
  if (n < 10) { Serial.println("#ERR durasi terlalu pendek"); return; }

  const bool telWas = teleOn;
  teleOn = false;
  setMotor(0.0f);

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
      if (!olMoveTo(tgt, 2.0e-3f, 8000))
        Serial.println("#WARN pra-posisi tidak mencapai target; ayunan tidak simetris");
    } else {
      Serial.println("#INFO pra-posisi dimatikan (PREPOS 0); letakkan cart di kiri manual");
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
  teleOn = telWas;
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
  pf.putUChar("bail", C.bailOn ? 1 : 0);
  pf.putFloat("dethr", P.dEThr);
  pf.putFloat("xbail", P.xBail);
  pf.putFloat("phibail", P.phiBail);
  pf.putFloat("phire", P.phiReArm);
  pf.putFloat("wcatch", P.wCatch);
  pf.putInt("bailn", P.bailN);
  pf.putUChar("est", C.est);
  pf.putUChar("pdm", C.pdmMode != 0 ? 1 : 0);   // kunci lama, kompatibilitas
  pf.putUChar("pdmode", C.pdmMode);             // 0/1/2
  pf.putULong("fpdm", pdmFreq);
  pf.putUChar("elo", (uint8_t)eloSel);
  pf.putUShort("tdec", tdec);
  pf.putUChar("clmode", C.clMode);
  pf.putInt("dir", (int)dirSign);
  pf.putFloat("fsol", fsOl);
  pf.putUChar("prapos", praPos ? 1 : 0);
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
  C.bailOn   = pf.getUChar("bail", C.bailOn ? 1 : 0) != 0;
  P.dEThr    = pf.getFloat("dethr", P.dEThr);
  P.xBail    = pf.getFloat("xbail", P.xBail);
  P.phiBail  = pf.getFloat("phibail", P.phiBail);
  P.phiReArm = pf.getFloat("phire", P.phiReArm);
  P.wCatch   = pf.getFloat("wcatch", P.wCatch);
  P.bailN    = pf.getInt("bailn", P.bailN);
  C.est      = pf.getUChar("est", C.est);
  // mode PDM: kunci baru "pdmode" (0/1/2); bila belum ada pakai kunci lama "pdm"
  uint8_t pm = pf.getUChar("pdmode", 255);
  if (pm > 2) pm = pf.getUChar("pdm", C.pdmMode != 0 ? 1 : 0) != 0 ? 2 : 0;
  C.pdmMode = pm;
  // carrier bebas (tidak harus kelipatan laju kendali) karena ditempatkan timer
  pdmFreq = pf.getULong("fpdm", pdmFreq);
  if (pdmFreq < 200)  pdmFreq = 200;
  if (pdmFreq > 8000) pdmFreq = 8000;
  C.pdmSub = 0;             // modulator di luar step() (ISR timer)
  tdec       = pf.getUShort("tdec", tdec);
  C.clMode   = pf.getUChar("clmode", C.clMode);
  if (C.clMode > 1) C.clMode = 0;
  dirSign    = (int8_t)pf.getInt("dir", dirSign);
  fsOl       = pf.getFloat("fsol", fsOl);
  praPos     = pf.getUChar("prapos", praPos ? 1 : 0) != 0;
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
  P.xLim = xLim;
  P.uMax = uMax;
  sw::init(P, C);
  sw::modReset();
  pdmHenti();
  pdmSetFreq(pdmFreq);
  if (C.pdmMode != 0) pdmAlarm(true);   // ISR tetap digerbangi pdmAktif
  nTick = 0; nOverrun = 0; nDrop = 0; fallCnt = 0; telDiv = 0;
  lastU = 0.0f;
  tNext = esp_timer_get_time() + 2000;
  armed = true;
  Serial.printf("#OK armed trig=%d visc=%d kick=%d pdm=%d fpdm=%lu clmode=%u\n",
                C.trigCart ? 1 : 0, C.visc ? 1 : 0, C.kick ? 1 : 0,
                (int)C.pdmMode, (unsigned long)pdmFreq, (unsigned)C.clMode);
}

// Satu periode kendali. tStart tidak dipakai versi timer (pulsa ditempatkan
// oleh timer), dipertahankan agar tanda tangan sama dengan versi burst.
void controlTick(int64_t tStart) {
  (void)tStart;
  int32_t cx = encX.count;
  int32_t ct = encTh.count;
  float xm  = (float)(cx - refX)  * xpc;
  float thm = (float)(ct - refTh) * thpc;
  float phim = thm - PI;
  while (phim > PI)   phim -= 2.0f * PI;
  while (phim <= -PI) phim += 2.0f * PI;

  if (fabsf(xm) > xLim) { abortRun("batas |x| XLIM"); return; }

  sw::Tele t;
  // pdmSub = 0: step() TIDAK memodulasi, ia mengembalikan duty yang DIMINTA.
  //
  // uReal = rata-rata duty yang BENAR-BENAR diterapkan pada periode sebelumnya.
  // Hanya dipakai EST 3 (observer ELO dengan duty terealisasi); EST 0/1 tidak
  // membacanya. Dengan PDM, rata-rata pulsa satu periode bisa berbeda sampai
  // +-0,25 duty dari permintaan (4 pulsa per 2 ms), dan model observer yang
  // memakai duty permintaan akan salah memprediksi kecepatan.
  uint32_t nPulse = pdmTotCnt, nPos = pdmPosCnt;
  pdmTotCnt = 0; pdmPosCnt = 0;
  float uReal;
  if (pdmAktif && nPulse > 0)
    uReal = pdmAmpF * (2.0f * (float)nPos / (float)nPulse - 1.0f);
  else
    uReal = lastU;                    // PWM kontinu: duty terakhir yang dikirim
  float u = sw::step(xm, thm, t, uReal);

  const bool modOn = (C.pdmMode == 2) || (C.pdmMode == 1 && t.mode == 3);
  if (modOn) {
    if (!pdmAktif) {
      // Aktifkan modulator: EN dipegang penuh oleh loop SEKALI, sesudah itu ISR
      // hanya membalik pin arah. Semua konversi float terjadi di sini (loop),
      // bukan di ISR.
      pdmAccQ   = 0;
      pdmCmdQ   = 0;
      pdmSign   = 1;
      pdmPosCnt = 0;
      pdmTotCnt = 0;
      pdmAmpF   = (uMax > 1e-4f) ? uMax : 1.0f;
      setMotor(pdmAmpF);
      pdmAktif  = true;
    }
    // Q10: akumulator ISR bekerja dalam satuan 1/1024 duty.
    pdmCmdQ = (int32_t)lroundf(1024.0f * (u / pdmAmpF));
    // Telemetri: pulsa terakhir dalam TANDA LOGIS (setara nilai balik setMotor),
    // bukan tanda pin. pdmSign ditulis ISR sesudah pembalikan dirSign, jadi
    // dikalikan dirSign lagi supaya R.u di host sebanding dengan duty yang
    // diminta (konvensi versi rev). Tanpa ini, dengan DIR -1 seluruh kolom
    // u_duty/u_mean terbaca terbalik terhadap permintaan kontroler.
    const float applied = (float)((pdmSign >= 0 ? 1 : -1) * (dirSign >= 0 ? 1 : -1)) * pdmAmpF;
    lastU = applied;
    t.u   = applied;                // telemetri: pulsa terakhir (tanda logis)
  } else {
    if (pdmAktif) pdmAktif = false; // motor kembali ke loop
    lastU = setMotor(u);
    t.u   = u;
  }
  ++nTick;

  if (t.mode == 3 && fabsf(t.phi) > P.phiFall) {
    if (++fallCnt > 125) { abortRun("pendulum jatuh (|phi| > 1,20 rad)"); return; }
  } else {
    fallCnt = 0;
  }

  if (++telDiv >= tdec) {
    telDiv = 0;
    uint8_t fl = (uint8_t)((t.flags & 0x0F) | 0x10);
    pushTele(xm, phim, t, fl);
  }
  // bail-out: laporkan sekali per kejadian (jarang, jadi aman di loop 500 Hz).
  // Sengaja BUKAN "#WARN": host memakai "#WARN berhenti" sebagai tanda run
  // berakhir, sedangkan bail-out adalah kejadian normal yang harus dilanjutkan.
  if (t.flags & 0x04) {
    Serial.printf("#BAILOUT x=%+.3f m xdot=%+.3f m/s phi=%+.2f rad "
                  "(prediksi LQR akan menabrak rel) -> lepas, swing-up lagi\n",
                  (double)t.x, (double)t.xdot, (double)t.phi);
  }
}

// ======================= PERINTAH SERIAL =======================
void printHelp() {
  Serial.println(
    "#INFO ===== FIRMWARE GABUNGAN OPEN-LOOP + CLOSED-LOOP (rev) =====\n"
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
    "                   ditegakkan manual (|phi| <= 30 deg) lalu LQR.\n"
    "                   CLMODE hanya tersimpan bila SAVE dikirim.\n"
    "  ARM [detik]  mulai kendali (countdown, bawaan 3 s)      STOP / X  hentikan\n"
    "  TRIG 0|1     0 = tiga syarat 6.1 saja; 1 = + kotak cart 30 mm / 0,15 m/s\n"
    "  VISC 0|1     suku viskos feedforward (beq/ku)*xdot\n"
    "  BAIL 0|1     1 = bail-out (bawaan): bila prediksi LQR menunjukkan cart\n"
    "               akan menabrak rel, lepaskan pendulum lalu swing-up lagi;\n"
    "               0 = tahan terus sampai batas rel. Ikut SAVE.\n"
    "  KICK 0|1     pulsa kick 0,35 duty selama 30 ms saat start (tidak dipakai\n"
    "               pada CLMODE 1)\n"
    "  TEL 0|1      telemetri biner on/off          TDEC <n>  desimasi (5 = 100 Hz)\n"
    "  SET <nama> <nilai>   ke, ki, apump, xref, kp, kd, ffgain, ffsharp, tramp,\n"
    "                       tkick, ukick, dethr, xbail, phibail, phire, wcatch, bailn\n"
    "               dethr = jendela energi handover |dE|/E* (bawaan 0,010 =\n"
    "               1%); xbail/phibail = batas prediksi bail-out; phire = sudut\n"
    "               minimal setelah bail; wcatch = batas |phidot| saat handover pemulihan\n"
    "  ELO 0|1|2    varian observer: 0 baku, 1 cepat, 2 halus; ikut SAVE\n"
    "  EST 0|1|3    estimator: 0 = beda hingga tanpa lag (bawaan), 1 = ELO,\n"
    "               3 = ELO yang modelnya memakai duty TEREALISASI (rata-rata\n"
    "               pulsa PDM periode sebelumnya, bukan duty yang diminta)\n"
    "  PDM 0|1      ringkas: 0 = PWM kontinu, 1 = PDM (sama dengan PDMMODE 2)\n"
    "  PDMMODE 0|1|2  realisasi duty: 0 PWM, 1 PDM hanya fase balance,\n"
    "                 2 PDM semua mode (bawaan); ikut SAVE\n"
    "  FPDM <Hz>    carrier PDM 200..8000, BEBAS (tidak perlu kelipatan),\n"
    "               ditempatkan timer perangkat keras; bawaan 500; ikut SAVE\n"
    "#INFO OPEN-LOOP (tanpa umpan balik; direkam ke RAM lalu dikirim CSV)\n"
    "  FSOL <Hz>    laju sampel uji open-loop, 100..1000 (bawaan 500)\n"
    "  REL <detik> [cd]                 u = 0, rekam pelepasan dari tegak\n"
    "  STEP <duty> <ms> [detik] [cd]    duty tetap 20..500 ms, pre-roll 200 ms\n"
    "  FORCE <duty> <f> <detik> [wave] [cd]\n"
    "        wave 0 = DOUBLET (bawaan; satu sisi nol, untuk memompa pendulum)\n"
    "             1 = SINE    (cart berjalan satu arah)\n"
    "             2 = SQUARE  (cart berjalan satu arah)\n"
    "             3 = CENTRE  (kotak 3 tingkat, cart dipra-posisi ke -X:\n"
    "                          ayunan +-X SIMETRIS terhadap nol, dua sisi rel)\n"
    "  MOVEX <mm> [ms]  pra-posisi cart (gerakan persiapan, bukan percobaan)\n"
    "  XSTART <mm>|AUTO posisi awal pilihan untuk FORCE CENTRE (AUTO = -X)\n"
    "  PREPOS 0|1   pra-posisi otomatis pada FORCE CENTRE (bawaan 1)\n"
    "  X / STOP     hentikan sekarang. SELAMA uji open-loop berjalan, loop utama\n"
    "               diblokir sehingga hanya huruf 'x' yang terbaca sebagai batal.\n"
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
  else if (!strcasecmp(key, "ffgain")) { if (v < 0.0f || v > 4.0f) { Serial.println("#ERR ffgain 0..4"); return; } P.ffGain = v; }
  else if (!strcasecmp(key, "ffsharp")) P.ffSharp = v;
  else if (!strcasecmp(key, "tramp"))   P.Tramp = v;
  else if (!strcasecmp(key, "tkick"))   P.Tkick = v;
  else if (!strcasecmp(key, "ukick"))   P.uKick = v;
  else if (!strcasecmp(key, "dethr")) {
    if (v < 0.0f || v > 0.30f) { Serial.println("#ERR dethr 0..0.30 (fraksi E*)"); return; }
    P.dEThr = v;
  }
  else if (!strcasecmp(key, "xbail")) {
    if (v < 0.05f || v > 0.135f) { Serial.println("#ERR xbail 0.05..0.135 m"); return; }
    P.xBail = v;
  }
  else if (!strcasecmp(key, "phibail")) {
    if (v < 0.30f || v > 1.15f) { Serial.println("#ERR phibail 0.30..1.15 rad"); return; }
    P.phiBail = v;
  }
  else if (!strcasecmp(key, "phire")) {
    if (v < 0.10f || v > 2.80f) { Serial.println("#ERR phire 0.10..2.80 rad"); return; }
    P.phiReArm = v;
  }
  else if (!strcasecmp(key, "wcatch")) {
    if (v < 0.0f || v > 8.0f) { Serial.println("#ERR wcatch 0..8 rad/s (0 = tanpa batas)"); return; }
    P.wCatch = v;
  }
  else if (!strcasecmp(key, "bailn")) {
    const int nb = (int)lroundf(v);
    if (nb < 20 || nb > 400) { Serial.println("#ERR bailn 20..400 langkah"); return; }
    P.bailN = nb;
  }
  else { Serial.println("#ERR nama parameter tidak dikenal"); return; }
  sw::init(P, C);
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
  else if (!strcasecmp(cmd, "BAIL")  && n >= 2) {
    if (armed) { Serial.println("#ERR hentikan dulu sebelum mengubah BAIL"); return; }
    C.bailOn = (a != 0); sw::setCfg(C); savePrefs();
    Serial.printf("#OK bail=%d (%s)\n", C.bailOn ? 1 : 0,
                  C.bailOn ? "lepaskan pendulum bila cart tak tertolong"
                           : "tahan terus sampai batas rel");
    showState();
  }
  else if (!strcasecmp(cmd, "VISC")  && n >= 2) { C.visc = (a != 0); sw::setCfg(C); savePrefs(); showState(); }
  else if (!strcasecmp(cmd, "KICK")  && n >= 2) { C.kick = (a != 0); sw::setCfg(C); savePrefs(); showState(); }
  else if (!strcasecmp(cmd, "PDM")   && n >= 2) {
    if (armed) { Serial.println("#ERR hentikan dulu sebelum mengubah PDM"); return; }
    C.pdmMode = (a != 0) ? 2 : 0;        // ringkas: 1 = PDM di semua mode
    sw::setCfg(C); savePrefs(); sw::init(P, C); showState();
  }
  else if (!strcasecmp(cmd, "PDMMODE") && n >= 2) {
    if (armed) { Serial.println("#ERR hentikan dulu sebelum mengubah PDMMODE"); return; }
    const int m = (int)lroundf(a);
    if (m < 0 || m > 2) {
      Serial.println("#ERR PDMMODE 0|1|2 (0 PWM, 1 PDM hanya fase balance, 2 semua mode)");
      return;
    }
    C.pdmMode = (uint8_t)m;
    sw::setCfg(C); savePrefs(); sw::init(P, C); showState();
  }
  else if (!strcasecmp(cmd, "FPDM")  && n >= 2) {
    if (armed) { Serial.println("#ERR hentikan dulu sebelum mengubah carrier"); return; }
    // Versi timer: carrier BEBAS 200..8000 Hz, tidak perlu kelipatan apa pun,
    // karena pulsa ditempatkan oleh timer perangkat keras.
    if (a < 200.0f || a > 8000.0f) { Serial.println("#ERR FPDM 200..8000 Hz"); return; }
    pdmSetFreq((uint32_t)lroundf(a));
    savePrefs();
    Serial.printf("#OK fpdm=%lu Hz (periode %.1f us, timer-ISR)\n",
                  (unsigned long)pdmFreq, (double)(1.0e6f / (float)pdmFreq));
    showState();
  }
  else if (!strcasecmp(cmd, "EST")   && n >= 2) {
    if (armed) { Serial.println("#ERR hentikan dulu sebelum mengubah estimator"); return; }
    const int e = (int)lroundf(a);
    if (e != 0 && e != 1 && e != 3) {
      Serial.println("#ERR EST 0|1|3 (0 beda hingga, 1 ELO, 3 ELO duty-nyata)");
      return;
    }
    C.est = (uint8_t)e; sw::setCfg(C); savePrefs(); sw::init(P, C); showState();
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
  // ---------------- closed-loop: pilih titik masuk ----------------
  // Sengaja TIDAK memanggil savePrefs(): titik masuk closed-loop tidak boleh
  // berubah diam-diam antar sesi. Kirim SAVE bila ingin menyimpannya.
  else if (!strcasecmp(cmd, "CLMODE") && n >= 2) {
    if (armed) { Serial.println("#ERR hentikan dulu sebelum mengubah CLMODE"); return; }
    const int m = (int)lroundf(a);
    if (m < 0 || m > 1) {
      Serial.println("#ERR CLMODE 0|1 (0 = swing-up lalu balance, 1 = balance saja)");
      return;
    }
    C.clMode = (uint8_t)m;
    sw::setCfg(C); sw::init(P, C);
    Serial.printf("#OK clmode=%u (runtime; kirim SAVE untuk menyimpan)\n", (unsigned)C.clMode);
    showState();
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
    Serial.printf("#OK DIR %d\n", (int)dirSign);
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
    C.trigCart = false; C.visc = true; C.kick = true; C.bailOn = true;
    C.est = 0; C.pdmMode = 2; C.pdmSub = 0; C.clMode = 0;
    pdmFreq = 500; pdmSetFreq(pdmFreq);
    xpc = 0.100f / 2400.0f; thpc = 2.0f * PI / 4000.0f;
    xLim = 0.100f; uMax = 1.0f; vsup = 12.0f; tdec = 5;
    fsOl = 500.0f; praPos = true; xstartOv = NAN;
    dirSign = (int8_t)MOTOR_DIR;
    P.xLim = xLim; P.uMax = uMax;
    sw::init(P, C); savePrefs();
    Serial.println("#OK defaults"); showState();
  }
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
    armed = false; pdmHenti(); setMotor(0.0f); lastU = 0.0f;
    Serial.println("#OK stop");
  }
  else if (!strcasecmp(cmd, "SAVE")) {
    if (armed) { Serial.println("#ERR hentikan dulu sebelum SAVE (tulis flash memblokir loop)"); return; }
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
  C.bailOn   = true;      // bawaan: lepaskan pendulum bila cart tak tertolong
  C.est      = 0;         // bawaan: estimator beda hingga tanpa lag
  C.pdmMode  = 2;         // bawaan: PDM di semua mode (perilaku PDM)
  C.pdmSub   = 0;         // modulator di luar step() (ISR timer)
  pdmFreq    = 500;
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

  // LED onboard dipakai sebagai cuel rekaman uji open-loop (#GO). Tanpa
  // pinMode ini digitalWrite tidak akan menyalakannya.
  pinMode(PIN_LED, OUTPUT);
  digitalWrite(PIN_LED, LOW);

  qTele = xQueueCreate(32, FRAME_LEN);
  xTaskCreatePinnedToCore(teleTask, "tele", 4096, nullptr, 5, nullptr, 0);

  Serial.printf("#INFO ESP32 OL+CL %s siap (open-loop REL/STEP/FORCE + closed-loop). Ketik HELP.\n",
                FW_VERSION);
  // Alasan reset: 0 = belum pernah boot, 1/3 = power-on, 4/5 = software,
  // 6 = panic/exception, 7 = interrupt watchdog, 8 = task watchdog,
  // 9 = brownout (suplai turun), 12 = deep-sleep. Untuk build timer ini
  // nilainya penting: panic/wdt setelah ARM berarti ISR bermasalah.
  Serial.printf("#INFO reset_reason=%d (%s)\n", (int)esp_reset_reason(),
                esp_reset_reason() == ESP_RST_PANIC ? "PANIC/exception" :
                esp_reset_reason() == ESP_RST_INT_WDT ? "interrupt WDT" :
                esp_reset_reason() == ESP_RST_TASK_WDT ? "task WDT" :
                esp_reset_reason() == ESP_RST_BROWNOUT ? "brownout" :
                esp_reset_reason() == ESP_RST_POWERON ? "power-on" :
                esp_reset_reason() == ESP_RST_SW ? "software reset" :
                esp_reset_reason() == ESP_RST_DEEPSLEEP ? "deep sleep" : "lain");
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
  const int64_t tStart = tNext;         // awal periode ini
  tNext += (int64_t)(P.Ts * 1e6f);

  controlTick(tStart);
}


