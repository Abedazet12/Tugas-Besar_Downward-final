/*
  esp32_pengukuran_pendulum.ino
  EL4031 Sistem Kendali Multivariabel — pengambilan data Langkah B dan C
  (Protokol_Pengukuran_Parameter_Pendulum_rev2.docx).

  Target : ESP32 Dev Module, Arduino IDE (ESP32 core 2.x atau 3.x)
  Serial : 115200 baud, 8N1 (samakan dengan pend_log.m)

  Fungsi
  - Membaca dua encoder kuadratur x4 (cart dan pendulum) lewat interrupt.
  - Menggerakkan motor lewat driver H-bridge dengan perintah DUTY bertanda.
  - Menjalankan SATU percobaan per perintah dari terminal: REC, SQ, PRBS,
    PULSE, RUN, RAMP, PULSES, PDM, COAST, HOLD, VSWEEP, TRI. Tidak ada
    urutan otomatis.
  - Merekam ke RAM lalu mengirim CSV ke PC setelah percobaan selesai.

  Uji model plant (ditambahkan agar parameter dapat divalidasi di rezim
  swing-up: duty sampai 1,0 dan kecepatan di atas 0,3 m/s)
  - RUN    : duty konstan. Memberi v_ss (kurva gaya-kecepatan di duty tinggi)
             dan a(0) (anggaran gaya motor), yang tidak ada di data C2
             karena C2 berhenti pada |u| = 0,9.
  - RAMP   : duty naik perlahan TEREKAM. Breakaway per arah + bentuk stiction.
  - PULSES : deret pulsa pendek (mis. 20 ms). Menguji apakah impuls memecah
             stiction, yaitu rezim yang dipakai PDM di pengendali.
  - PDM    : pulsa amplitudo penuh dengan fraksi q pada frekuensi f. Mengukur
             gaya rata-rata efektif skema aktuator pengendali.
  - COAST  : satu pulsa lalu motor bebas (EN=0, keluaran high-Z). Profil
             perlambatan memberi gesekan mekanis b_x sebagai fungsi kecepatan.


  Uji identifikasi gesek tambahan (rev3.0: T1, T3, T8)
  - HOLD   : dorong dengan duty awal sampai cart lepas (breakaway), lalu TURUNKAN
             duty ke nilai tahan dan pertahankan. Menjawab langsung "duty minimum
             untuk MEMPERTAHANKAN gerak", yaitu Fk/ku, tanpa perlu coast-down dan
             tanpa menurunkan posisi dua kali. Selisih duty tahan terhadap duty
             breakaway memisahkan Fk dari Fs secara eksplisit.
  - VSWEEP : cart ditahan pada KECEPATAN TETAP oleh pengendali PI di firmware.
             Pada keadaan tunak ku*u = beq*v + Fk, sehingga regresi u terhadap v
             memberi beq (kemiringan) dan Fk (intersep) secara titik demi titik.
             Ini satu-satunya uji yang memberi bentuk F(v) langsung, bukan satu
             pasangan parameter hasil fit peluruhan.

  Pengukuran tegangan suplai berbeban (opsional, runtime VS)
  - Semua parameter gesekan diturunkan lewat ku, dan ku bergantung pada tegangan
    suplai di bawah beban. Dengan pembagi tegangan pada PIN_VSENSE, tegangan
    ikut direkam sebagai kolom ke-5 (VS 1) sehingga penurunan tegangan
    (hipotesis "gaya aktuator hilang", protokol rev2 T12) dapat dibuktikan atau
    dibatalkan dari data yang sama. Default NONAKTIF: tanpa pembagi tegangan
    firmware berperilaku seperti sebelumnya (4 kolom), dan VS 1 dapat
    diaktifkan tanpa kompilasi ulang.

  Skala default (sesuai kit)
  - Cart   : 600 ppr, x4 = 2400 count/rev; pulley HTD 5M 20T = 100 mm/rev
             xpc = 0.100 / 2400 = 4.1666667e-5 m/count
  - Pendulum: 1000 ppr, x4 = 4000 count/rev
             thpc = 2*pi / 4000 = 1.5707963e-3 rad/count

  Keselamatan
  - Motor selalu 0 saat boot dan setelah percobaan.
  - |x| > XLIM menghentikan percobaan; kirim X/STOP untuk berhenti.
  - Mulai setiap percobaan dari tengah rel dan duty kecil.

  Perubahan v3.0 (protokol rev2) dan v3.1 (protokol rev3.0)
  - Vsense RUNTIME: VS 1 / VS 0 (tersimpan di Preferences), VSRATIO <r>.
    Tanpa pembagi biarkan VS 0: format data tetap 4 kolom, perilaku lain sama.
  - VSWEEP menerima jendela kecepatan dan coast tail: VSWEEP <v> <detik> [bias] [kp] [ki] [win_ms] [tail_s].
    Default 20 ms; pakai 40 ms untuk setpoint 0,02-0,03 m/s (resolusi count).
  - Ringkasan per mode dicetak sebelum #BEGIN: RUN (a(0), v_akhir), RAMP
    (u_break), COAST (v0, jarak), PULSES (perpindahan per pulsa),
    PDM (v akhir), HOLD dan VSWEEP (sudah ada sebelumnya).
  - Versi firmware dicetak di #VER (saat boot) dan di #CFG; host memeriksanya.

  Catatan
  - Pin di bawah adalah default firmware sebelumnya; cocokkan dengan wiring.
  - Referensi encoder tidak disimpan setelah reboot: lakukan ZERO.
  - Dikompilasi untuk esp32:esp32:esp32 (core 2.0.15) dengan arduino-cli;
    belum diunggah/diuji di hardware pada sesi ini.
*/

#include <Arduino.h>
#include <Preferences.h>
#include <driver/gpio.h>
#include <strings.h>
#include <stdlib.h>

// ======================= KONFIGURASI HARDWARE =======================
// Hindari pin strapping (0, 2, 12, 15) dan pin flash (6-11).
const int PIN_X_A  = 32;   // encoder cart, kanal A
const int PIN_X_B  = 33;   // encoder cart, kanal B
const int PIN_TH_A = 25;   // encoder pendulum, kanal A
const int PIN_TH_B = 26;   // encoder pendulum, kanal B

// DRIVER_MODE 0 : dua PWM (IN1, IN2). u>0: IN1=PWM, IN2=0.
// DRIVER_MODE 1 : PWM + DIR.
// DRIVER_MODE 2 : L298N tiga pin. EN = PWM (PIN_M1), IN1/IN2 = arah (digital).
#define DRIVER_MODE 2
const int PIN_M1  = 18;   // mode 2: EN (PWM)
const int PIN_M2  = 21;   // mode 0/1 saja
const int PIN_IN1 = 19;   // mode 2: arah
const int PIN_IN2 = 21;   // mode 2: arah
#define MOTOR_DIR -1       // ubah ke -1 bila arah motor terbalik

const uint32_t PWM_FREQ = 5000;   // Hz
const uint8_t  PWM_BITS = 12;
const uint32_t PWM_MAX  = (1u << PWM_BITS) - 1;

const uint32_t SERIAL_BAUD = 115200;
const uint32_t NMAX_REQ    = 18000;  // 36 s @ 500 Hz (10 byte/sampel)

// ======================= TEGANGAN SUPLAI (RUNTIME) =======================
// Pembagi: Vs --- R1 ---+--- R2 --- GND, titik tengah -> PIN_VSENSE.
//   Rasio = (R1 + R2) / R2. Contoh R1 = 30k, R2 = 10k -> rasio 4 (12 V -> 3 V).
// Aktifkan dengan VS 1 (disimpan di Preferences); tanpa pembagi biarkan 0
// sehingga format data tetap 4 kolom dan perilaku lama tidak berubah.
// PIN_VSENSE harus pin ADC1 (32-39) karena ADC2 tidak dipakai WiFi.
const char* FW_VERSION = "3.2-protokol-rev3-b0";
bool  vsEnable = false;              // kolom ke-5 aktif?
float vsRatio  = 4.0f;               // (R1 + R2) / R2
const int PIN_VSENSE = 34;
float vswin_s  = 0.020f;             // jendela estimasi kecepatan VSWEEP [s]

// ======================= KENDALI KECEPATAN (MODE VSWEEP) =======================
// Jendela estimasi kecepatan diatur per perintah (argumen ke-6 VSWEEP) dengan
// default vswin_s = 20 ms. Pada 500 Hz, 20 ms = 10 sampel -> resolusi
// 1 count / 20 ms = 2,1 mm/s. Untuk setpoint 0,02-0,03 m/s pakai 40 ms.
const uint16_t VSWIN_NMAX = 64;      // batas panjang jendela (64 sampel @2 kHz = 32 ms)
const float VSLEW_S   = 0.15f;       // [s] waktu lunak untuk menaikkan setpoint

// ======================= PARAMETER =======================
// Skala default kit. Nilai tersimpan di Preferences menimpa default ini.
float xpc   = 0.100f / 2400.0f;          // m per count (x4)
float thpc  = 2.0f * PI / 4000.0f;       // rad per count (x4)
float vsup  = 12.0f;                     // tegangan suplai [V], diagnostik
float umax  = 1.0f;                      // batas |u| duty
float xlim  = 0.20f;                     // batas |x| [m] untuk auto-stop
float fs    = 500.0f;                    // laju sampling [Hz]

Preferences prefs;

volatile int32_t refX   = 0;
volatile int32_t refTh  = 0;
volatile bool    refXok = false;
volatile bool    refThok = false;

// ======================= ENCODER KUADRATUR (x4) =======================
struct Enc {
  volatile int32_t count;
  volatile uint8_t state;
  int pa, pb;
};
Enc encX  = {0, 0, PIN_X_A,  PIN_X_B};
Enc encTh = {0, 0, PIN_TH_A, PIN_TH_B};

// indeks = (state_lama << 2) | state_baru, state = (A<<1)|B
static const DRAM_ATTR int8_t QEM[16] = { 0, 1,-1, 0,  -1, 0, 0, 1,   1, 0, 0,-1,   0,-1, 1, 0 };

void IRAM_ATTR encISR(void* arg) {
  Enc* e = (Enc*)arg;
  uint8_t s = (uint8_t)((gpio_get_level((gpio_num_t)e->pa) << 1) | gpio_get_level((gpio_num_t)e->pb));
  e->count = e->count + QEM[(e->state << 2) | s];
  e->state = s;
}

void initEnc(int which) {
  Enc& e = (which == 0) ? encX : encTh;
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
#else  // DRIVER_MODE == 2
  pinMode(PIN_IN1, OUTPUT);
  pinMode(PIN_IN2, OUTPUT);
  digitalWrite(PIN_IN1, LOW);
  digitalWrite(PIN_IN2, LOW);
  pwmWrite(PIN_M1, 0, 0);
#endif
}

// u dalam DUTY bertanda. Dibatasi [-umax, +umax]. Mengembalikan nilai diterapkan.
float setMotor(float u) {
  u = constrain(u, -umax, umax);
  float duty = fabsf(u);
  if (duty > 1.0f) duty = 1.0f;
  uint32_t d = (uint32_t)(duty * PWM_MAX + 0.5f);
  bool fwd = ((u * MOTOR_DIR) >= 0);
#if DRIVER_MODE == 0
  if (fwd) { pwmWrite(PIN_M1, 0, d); pwmWrite(PIN_M2, 1, 0); }
  else     { pwmWrite(PIN_M1, 0, 0); pwmWrite(PIN_M2, 1, d); }
#elif DRIVER_MODE == 1
  pwmWrite(PIN_M1, 0, d);
  digitalWrite(PIN_M2, fwd ? HIGH : LOW);
#else  // DRIVER_MODE == 2
  digitalWrite(PIN_IN1, fwd ? HIGH : LOW);
  digitalWrite(PIN_IN2, fwd ? LOW  : HIGH);
  pwmWrite(PIN_M1, 0, d);          // EN = PWM
#endif
  return u;
}

// ======================= PEREKAMAN =======================
int16_t* rec_u  = nullptr;   // duty * 1000
int32_t* rec_x  = nullptr;   // count mentah
int32_t* rec_th = nullptr;   // count mentah
int16_t* rec_v  = nullptr;   // tegangan suplai [mV]; cukup sampai 32,7 V
uint32_t nmax   = 0;
uint8_t  ncol   = 4;         // 4, atau 5 bila Vsense aktif

// Alokasi buffer rekaman. withVs=true menambah 2 byte/sampel; bila memori
// tidak cukup, nmax diturunkan 1000 sampel sampai berhasil.
bool allocBuffers(bool withVs) {
  if (rec_u)  { free(rec_u);  rec_u  = nullptr; }
  if (rec_x)  { free(rec_x);  rec_x  = nullptr; }
  if (rec_th) { free(rec_th); rec_th = nullptr; }
  if (rec_v)  { free(rec_v);  rec_v  = nullptr; }
  uint32_t n = NMAX_REQ;
  while (n >= 2000) {
    rec_u  = (int16_t*)malloc(n * sizeof(int16_t));
    rec_x  = (int32_t*)malloc(n * sizeof(int32_t));
    rec_th = (int32_t*)malloc(n * sizeof(int32_t));
    if (withVs) rec_v = (int16_t*)malloc(n * sizeof(int16_t));
    if (rec_u && rec_x && rec_th && (!withVs || rec_v)) {
      nmax = n;
      ncol = withVs ? 5 : 4;
      return true;
    }
    if (rec_u)  { free(rec_u);  rec_u  = nullptr; }
    if (rec_x)  { free(rec_x);  rec_x  = nullptr; }
    if (rec_th) { free(rec_th); rec_th = nullptr; }
    if (rec_v)  { free(rec_v);  rec_v  = nullptr; }
    n -= 1000;
  }
  nmax = 0;
  ncol = 4;
  return false;
}

// Mode percobaan. MD_RUN..MD_RAMP adalah uji model (gaya, gesekan, stiction,
// PDM) yang ditambahkan agar parameter plant dapat divalidasi di rezim yang
// dipakai swing-up: duty sampai 1,0 dan kecepatan di atas 0,3 m/s.
const int MD_REC = 0, MD_SQ = 1, MD_PRBS = 2, MD_PULSE = 3;
const int MD_RUN = 4, MD_COAST = 5, MD_PULSES = 6, MD_PDM = 7, MD_RAMP = 8;
const int MD_HOLD  = 10;  // breakaway lalu TURUNKAN duty: duty pertahankan gerak (T3)
const int MD_VSWEEP = 11; // kecepatan tetap dengan PI: kurva F(v) langsung (T1)
const int MD_TRI    = 12; // duty triangular lambat: backlash (T8)
float gP1 = 0, gP2 = 0, gP3 = 0, gP4 = 0;   // arti bergantung mode (lihat profileU)
float gVsweepDrive = 0, gVsweepTail = 0;    // durasi drive dan coast tail VSWEEP [s]

// PRBS deterministik dari indeks bit (hash 32-bit; seimbang, spektrum lebar).
static inline uint32_t prbsBit(uint32_t k) {
  uint32_t x = k * 747796405u + 2891336453u;
  x = ((x >> ((x >> 28) + 4)) ^ x) * 277803737u;
  x = (x >> 22) ^ x;
  return x & 1u;
}

// Profil duty. Jeda awal 0.2 s dengan u = 0 sebagai baseline.
float profileU(int m, float t) {
  const float lead = 0.2f;
  switch (m) {
    case MD_SQ: {
      if (t < lead) return 0;
      float tt = t - lead;
      if (tt >= gP3 * gP2) return 0;
      return (fmodf(tt, gP2) < gP2 * 0.5f) ? gP1 : -gP1;
    }
    case MD_PRBS: {
      if (t < lead) return 0;
      float tt = t - lead;
      if (tt >= gP3) return 0;
      uint32_t bit = (uint32_t)(tt / gP2);
      return prbsBit(bit) ? gP1 : -gP1;
    }
    case MD_PULSE:
      return (t >= lead && t < lead + gP2) ? gP1 : 0;
    case MD_RUN:                    // u konstan (gP1 duty)
      return (t < lead) ? 0 : gP1;
    case MD_COAST:                  // gP1 duty, gP2 lama pulsa [s]
      return (t >= lead && t < lead + gP2) ? gP1 : 0;
    case MD_TRI: {                  // gP1 amplitudo, gP2 periode [s], gP3 siklus
      if (t < lead) return 0;
      float tt = t - lead;
      if (tt >= gP3 * gP2) return 0;
      float ph = fmodf(tt, gP2) / gP2;
      float tri = 4.0f * fabsf(ph - 0.5f) - 1.0f;  // -1 -> +1 -> -1
      return gP1 * tri;
    }
    case MD_HOLD:                   // gP1 duty awal, gP2 t1 [s], gP3 duty tahan
      // Fase 1 memecah stiction, fase 2 menguji duty minimum yang masih
      // mempertahankan gerak. Bila gP3 = 0 fase 2 menjadi coast biasa.
      if (t < lead) return 0;
      if (t < lead + gP2) return gP1;
      return gP3;
    case MD_PULSES: {               // gP1 duty, gP2 ton [s], gP3 toff [s]
      if (t < lead) return 0;
      float per = gP2 + gP3;
      if (per <= 0) return 0;
      return (fmodf(t - lead, per) < gP2) ? gP1 : 0;
    }
    case MD_PDM: {                  // |gP1| = fraksi pulsa, gP2 = periode [s]
      if (t < lead) return 0;
      float per = (gP2 > 0) ? gP2 : 0.01f;
      float q = fabsf(gP1);
      if (q > 1.0f) q = 1.0f;
      if (fmodf(t - lead, per) >= q * per) return 0;
      return (gP1 >= 0) ? 1.0f : -1.0f;   // amplitudo penuh, bukan q
    }
    case MD_RAMP: {                 // gP1 duty_max, gP2 rate [duty/s], gP3 arah
      if (t < lead) return 0;
      float u = gP2 * (t - lead);
      if (u > gP1) u = gP1;
      return gP3 * u;
    }
    default:
      return 0;
  }
}

// ======================= KENDALI KECEPATAN (MODE VSWEEP) =======================
// Pengendali PI pada kecepatan cart. Dipakai HANYA untuk uji T1: mengukur duty
// tunak pada setpoint kecepatan, sehingga ku*u = beq*v + Fk dapat diregresi
// langsung. Pengendali ini bukan pengendali swing-up dan tidak dipakai di sana.
//
// Struktur: u = u_bias + Kp*(v_ref - v) + integral, dengan integral ber-clamp
// agar tidak menumpuk selama stiction menahan cart. u_bias (biasa diisi duty
// breakaway) diperlukan karena plant ini tidak bergerak sama sekali di bawah Fs,
// sehingga aksi integral murni akan tertinggal jauh.
namespace vs {
  int32_t hist[VSWIN_NMAX];
  uint16_t idx = 0, fill = 0, nwin = 10;
  float  integ = 0.0f, v = 0.0f, u = 0.0f;
  float  vRef = 0.0f, uBias = 0.0f, kp = 1.0f, ki = 2.0f;

  void reset(float vref, float ubias, float kp_, float ki_) {
    float w = vswin_s * fs;
    if (w < 2.0f) w = 2.0f;
    if (w > (float)VSWIN_NMAX) w = (float)VSWIN_NMAX;
    nwin = (uint16_t)(w + 0.5f);
    idx = 0; fill = 0; integ = 0.0f; v = 0.0f; u = 0.0f;
    vRef = vref; uBias = ubias; kp = kp_; ki = ki_;
    int32_t c = encX.count;
    for (uint16_t k = 0; k < nwin; k++) hist[k] = c;   // mulai dari keadaan diam
  }

  // Dipanggil sekali per sampel. t adalah waktu sejak pengendali aktif [s].
  float step(float t) {
    int32_t c = encX.count;
    hist[idx] = c;
    idx = (uint16_t)((idx + 1) % nwin);
    if (fill < nwin) fill++;
    if (fill >= nwin) {
      // setelah idx dinaikkan, hist[idx] adalah sampel tertua (nwin langkah lalu)
      int32_t c0 = hist[idx];
      v = (float)(c - c0) * xpc * fs / (float)nwin;
    }

    // Naikkan setpoint perlahan agar tidak ada lonjakan duty saat mulai.
    float ref = vRef;
    if (t < VSLEW_S) ref = vRef * (t / VSLEW_S);

    float e = ref - v;
    integ += ki * e / fs;
    integ = constrain(integ, -0.6f, 0.6f);
    u = uBias + kp * e + integ;
    u = constrain(u, -1.0f, 1.0f);
    return u;
  }
}

void dumpData(const char* name, uint32_t n, uint32_t overruns, bool aborted) {
  // #VSUP HARUS dicetak sebelum #BEGIN: host membaca #BEGIN lalu langsung
  // mengambil n baris data, sehingga baris apa pun di antaranya akan dianggap
  // sebagai data dan merusak pembacaan.
  if (ncol == 5 && rec_v != nullptr && n > 0) {
    int32_t vmin = 0x7FFFFFFF, vmax = -1;
    int64_t vsum = 0;
    for (uint32_t i = 0; i < n; i++) {
      int32_t v = rec_v[i];
      if (v < vmin) vmin = v;
      if (v > vmax) vmax = v;
      vsum += v;
    }
    Serial.printf("#VSUP mean=%.2f min=%.2f max=%.2f [V]\n",
                  (double)vsum / (double)n / 1000.0,
                  (double)vmin / 1000.0, (double)vmax / 1000.0);
  }
  Serial.printf("#BEGIN %s fs=%.3f n=%lu ncol=%u xpc=%.9g thpc=%.9g vsup=%.3f "
                "overruns=%lu aborted=%d refx=%ld refth=%ld xok=%d thok=%d "
                "vse=%d vswin=%.1f\n",
                name, fs, (unsigned long)n, (unsigned)ncol, xpc, thpc, vsup,
                (unsigned long)overruns, aborted ? 1 : 0,
                (long)refX, (long)refTh, refXok ? 1 : 0, refThok ? 1 : 0,
                (int)(ncol == 5 && rec_v != nullptr), 1000.0f * vswin_s);
  for (uint32_t i = 0; i < n; i++) {
    if (ncol == 5 && rec_v != nullptr)
      Serial.printf("%lu,%d,%ld,%ld,%d\n", (unsigned long)i, (int)rec_u[i],
                    (long)rec_x[i], (long)rec_th[i], (int)rec_v[i]);
    else
      Serial.printf("%lu,%d,%ld,%ld\n", (unsigned long)i, (int)rec_u[i],
                    (long)rec_x[i], (long)rec_th[i]);
  }
  Serial.println("#END");
}

void runExperiment(const char* name, int mode, float dur, int countdown);
void printHoldSummary(uint32_t cnt, bool aborted);
void printVsweepSummary(uint32_t cnt, bool aborted);
void printRunSummary(uint32_t cnt, bool aborted);
void printRampSummary(uint32_t cnt, bool aborted);
void printCoastSummary(const char* name, uint32_t cnt, bool aborted);
void printPulsesSummary(uint32_t cnt);
void printPdmSummary(uint32_t cnt);

void runExperiment(const char* name, int mode, float dur, int countdown) {
  if (mode != MD_REC && !refXok) {
    Serial.println("#ERR referensi x belum valid. Kirim ZERO setelah homing manual.");
    return;
  }
  uint32_t n = (uint32_t)(dur * fs);
  if (n > nmax) {
    n = nmax;
    Serial.printf("#INFO durasi dipotong menjadi %.1f s (batas memori)\n", n / fs);
  }
  if (n < 2) { Serial.println("#ERR durasi terlalu pendek"); return; }

  for (int c = countdown; c > 0; c--) {
    Serial.printf("#INFO mulai dalam %d s\n", c);
    delay(1000);
  }
  while (Serial.available()) Serial.read();

  const uint32_t Ts = (uint32_t)(1.0e6f / fs + 0.5f);
  const int32_t xlimC = (int32_t)(xlim / fabsf(xpc));
  uint32_t overruns = 0, cnt = n;
  bool aborted = false;
  uint32_t t0 = micros() + 2000;
  bool vsActive = false;
  if (mode == MD_VSWEEP) vsActive = false;   // diaktifkan setelah jeda 0,2 s

  for (uint32_t i = 0; i < n; i++) {
    uint32_t due = t0 + i * Ts;
    while ((int32_t)(micros() - due) < 0) { }
    if ((int32_t)(micros() - due) > (int32_t)Ts) overruns++;

    int32_t xc = encX.count, tc = encTh.count;
    if (mode != MD_REC) {
      int32_t xrel = xc - refX;
      if (labs((long)xrel) > xlimC) {
        aborted = true; cnt = i;
        Serial.println("#WARN batas posisi XLIM tercapai, tes dihentikan");
        break;
      }
    }
    float td = (float)i / fs;
    float u;
    if (mode == MD_VSWEEP) {
      const float driveEnd = 0.2f + gVsweepDrive;
      if (td < 0.2f) {
        u = setMotor(0.0f);
      } else if (td < driveEnd) {
        if (!vsActive) { vs::reset(gP1, gP2, gP3, gP4); vsActive = true; }
        u = setMotor(vs::step(td - 0.2f));
      } else {
        u = setMotor(0.0f);          // coast tail T1
      }
    } else {
      u = setMotor(profileU(mode, td));
    }
    rec_u[i]  = (int16_t)lroundf(u * 1000.0f);
    rec_x[i]  = xc;
    rec_th[i] = tc;
    // Tegangan pada pin dikali rasio pembagi -> mV suplai (int16).
    if (vsEnable && rec_v != nullptr) {
      uint32_t mv = analogReadMilliVolts(PIN_VSENSE);
      rec_v[i] = (int16_t)lroundf((float)mv * vsRatio);
    }

    if (Serial.available()) {
      char ch = (char)Serial.read();
      if (ch == 'X' || ch == 'x') {
        aborted = true; cnt = i + 1;
        Serial.println("#WARN dihentikan oleh pengguna");
        break;
      }
    }
  }
  setMotor(0);
  if (mode == MD_HOLD)  printHoldSummary(cnt, aborted);
  if (mode == MD_VSWEEP) printVsweepSummary(cnt, aborted);
  if (mode == MD_RUN)   printRunSummary(cnt, aborted);
  if (mode == MD_RAMP)  printRampSummary(cnt, aborted);
  if (mode == MD_COAST) printCoastSummary(name, cnt, aborted);
  if (mode == MD_PULSES) printPulsesSummary(cnt);
  if (mode == MD_PDM)    printPdmSummary(cnt);
  if (cnt >= 2) dumpData(name, cnt, overruns, aborted);
  else Serial.println("#ERR tes dihentikan sebelum ada data");
}

// ======================= RINGKASAN MODE HOLD / VSWEEP =======================
// Ringkasan dihitung dari data yang benar-benar direkam, sehingga angka yang
// tampil di terminal sama dengan yang akan diolah di host.
void printHoldSummary(uint32_t cnt, bool aborted) {
  const float lead = 0.2f;
  uint32_t i0 = (uint32_t)((lead + gP2) * fs);      // awal fase tahan
  if (cnt < 5 || i0 + 10 >= cnt) {
    Serial.println("#SUM HOLD data terlalu pendek untuk ringkasan");
    return;
  }
  // Kecepatan rata-rata pada 20% pertama dan 20% terakhir fase tahan:
  // keduanya harus sejenis bila duty tahan benar-benar mempertahankan gerak.
  uint32_t nSeg = (uint32_t)(0.2f * (cnt - i0));
  if (nSeg < 5) nSeg = 5;
  float vAwal = ((float)(rec_x[i0 + nSeg] - rec_x[i0]) * xpc) /
                ((float)nSeg / fs);
  float vAkhir = ((float)(rec_x[cnt - 1] - rec_x[cnt - 1 - nSeg]) * xpc) /
                 ((float)nSeg / fs);
  Serial.printf("#SUM HOLD u_awal=%.3f u_tahan=%.3f t1=%.3f s "
                "v_fase_tahan_awal=%.4f m/s v_akhir=%.4f m/s aborted=%d\n",
                gP1, gP3, gP2, vAwal, vAkhir, aborted ? 1 : 0);
  if (fabsf(vAkhir) < 2.0e-3f) {
    Serial.println("#INFO HOLD cart berhenti pada duty tahan ini: u_tahan < Fk/ku. "
                   "Naikkan u_tahan pada ulangan berikutnya.");
  } else if (fabsf(vAwal) > 1.0e-4f && (vAkhir / vAwal) < 0.6f) {
    Serial.println("#INFO HOLD kecepatan menurun di bawah 60%: duty tahan dekat "
                   "dengan Fk/ku, ulangi dengan langkah lebih halus.");
  }
}

void printVsweepSummary(uint32_t cnt, bool aborted) {
  const float lead = 0.2f;
  uint32_t iDrive = (uint32_t)((lead + gVsweepDrive) * fs);
  if (iDrive > cnt) iDrive = cnt;
  uint32_t i0 = (uint32_t)((lead + 0.5f * gVsweepDrive) * fs);
  if (i0 < (uint32_t)((lead + 0.2f) * fs)) i0 = (uint32_t)((lead + 0.2f) * fs);
  if (iDrive < i0 + 20) {
    Serial.println("#SUM VSWEEP data terlalu pendek untuk ringkasan");
    return;
  }
  uint32_t m = iDrive - i0;
  int64_t dx = (int64_t)rec_x[iDrive - 1] - (int64_t)rec_x[i0];
  float dt = (float)(iDrive - 1 - i0) / fs;
  float vMean = (float)dx * xpc / dt;
  double usum = 0.0, u2sum = 0.0;
  for (uint32_t i = i0; i < iDrive; i++) {
    float u = (float)rec_u[i] / 1000.0f;
    usum += u; u2sum += (double)u * u;
  }
  float uMean = (float)(usum / (double)m);
  float uStd = 0.0f;
  {
    double var = u2sum / (double)m - (double)uMean * (double)uMean;
    if (var > 0) uStd = (float)sqrt(var);
  }
  uint32_t nw = (uint32_t)(0.02f * fs);
  if (nw < 2) nw = 2;
  float vmin = 1e9f, vmax = -1e9f;
  for (uint32_t i = i0 + nw; i < iDrive; i++) {
    float v = (float)(rec_x[i] - rec_x[i - nw]) * xpc * fs / (float)nw;
    if (v < vmin) vmin = v;
    if (v > vmax) vmax = v;
  }
  Serial.printf("#SUM VSWEEP v_ref=%.4f v_mean=%.4f v_min=%.4f v_max=%.4f "
                "u_mean=%.4f u_std=%.4f win_ms=%.1f drive_s=%.2f tail_s=%.2f aborted=%d\n",
                gP1, vMean, vmin, vmax, uMean, uStd, 1000.0f * vswin_s,
                gVsweepDrive, gVsweepTail, aborted ? 1 : 0);
  float tol = 0.10f * fabsf(gP1) + 0.005f;
  if ((vmax - vmin) > 3.0f * tol)
    Serial.println("#INFO VSWEEP kecepatan belum tunak: perpanjang durasi atau "
                   "naikkan kp di perintah VSWEEP.");
  if (gVsweepTail > 0 && cnt > iDrive + 3) {
    float vTail = (float)(rec_x[cnt - 1] - rec_x[iDrive]) * xpc /
                  ((float)(cnt - 1 - iDrive) / fs);
    Serial.printf("#SUM VSWEEP tail_dx=%.4f tail_v_mean=%.4f\n",
                  (float)(rec_x[cnt - 1] - rec_x[iDrive]) * xpc, vTail);
  }
}

// ======================= RINGKASAN MODE TAMBAHAN =======================
// Angka di sini hanya umpan balik cepat; keputusan tetap dari berkas data.
// Solusi sistem linear 3x3 (eliminasi Gauss, pivoting sebagian).
static bool solve3(double A[3][3], double b[3], double x[3]) {
  double M[3][4];
  for (int i = 0; i < 3; i++) {
    for (int j = 0; j < 3; j++) M[i][j] = A[i][j];
    M[i][3] = b[i];
  }
  for (int k = 0; k < 3; k++) {
    int piv = k;
    for (int i = k + 1; i < 3; i++)
      if (fabs(M[i][k]) > fabs(M[piv][k])) piv = i;
    if (fabs(M[piv][k]) < 1e-12) return false;
    if (piv != k)
      for (int j = k; j < 4; j++) { double t = M[k][j]; M[k][j] = M[piv][j]; M[piv][j] = t; }
    for (int i = k + 1; i < 3; i++) {
      double f = M[i][k] / M[k][k];
      for (int j = k; j < 4; j++) M[i][j] -= f * M[k][j];
    }
  }
  for (int i = 2; i >= 0; i--) {
    double s = M[i][3];
    for (int j = i + 1; j < 3; j++) s -= M[i][j] * x[j];
    x[i] = s / M[i][i];
  }
  return true;
}

// RUN: a(0) dari regresi kuadratik x(t) pada 20-120 ms setelah duty naik.
void printRunSummary(uint32_t cnt, bool aborted) {
  const float lead = 0.2f;
  uint32_t i0 = (uint32_t)((lead + 0.020f) * fs);
  uint32_t i1 = (uint32_t)((lead + 0.120f) * fs);
  if (cnt < 5 || i1 >= cnt) {
    Serial.println("#SUM RUN data terlalu pendek untuk a(0)");
    return;
  }
  double A[3][3] = {{0, 0, 0}, {0, 0, 0}, {0, 0, 0}};
  double b[3] = {0, 0, 0}, c[3] = {0, 0, 0};
  for (uint32_t i = i0; i <= i1; i++) {
    double t = (double)(i - i0) / (double)fs;
    double x = (double)rec_x[i] * (double)xpc;
    double pw[3] = {1.0, t, t * t};
    for (int r = 0; r < 3; r++) {
      b[r] += pw[r] * x;
      for (int s = 0; s < 3; s++) A[r][s] += pw[r] * pw[s];
    }
  }
  if (!solve3(A, b, c)) {
    Serial.println("#SUM RUN regresi a(0) gagal");
    return;
  }
  uint32_t k = (uint32_t)(0.10f * fs);
  float vEnd = 0.0f;
  if (cnt > k + 1)
    vEnd = (float)(rec_x[cnt - 1] - rec_x[cnt - 1 - k]) * xpc * fs / (float)k;
  Serial.printf("#SUM RUN u=%.3f a0=%.3f v_end=%.3f t_rec=%.2f aborted=%d\n",
                gP1, (float)(2.0 * c[2]), vEnd, (float)cnt / fs,
                aborted ? 1 : 0);
}

// RAMP: duty saat cart mulai bergerak (>= 3 count bertahan 20 ms).
void printRampSummary(uint32_t cnt, bool aborted) {
  const float lead = 0.2f;
  uint32_t i0 = (uint32_t)(lead * fs);
  uint32_t hold = (uint32_t)(0.020f * fs);
  if (cnt < 5 || i0 + hold + 2 >= cnt) {
    Serial.println("#SUM RAMP data terlalu pendek");
    return;
  }
  int32_t x0 = rec_x[i0];
  int32_t im = -1;
  for (uint32_t i = i0 + hold; i < cnt; i++) {
    bool ok = true;
    for (uint32_t j = 0; j <= hold; j += (hold / 4 + 1)) {
      if (labs((long)(rec_x[i - j] - x0)) < 3) { ok = false; break; }
    }
    if (ok) { im = (int32_t)i; break; }
  }
  if (im < 0) {
    Serial.printf("#SUM RAMP u_break=-1 t_motion=-1 dir=%.0f aborted=%d\n",
                  gP3, aborted ? 1 : 0);
    return;
  }
  uint32_t nb = (uint32_t)(0.10f * fs);
  uint32_t ia = ((uint32_t)im > nb) ? ((uint32_t)im - nb) : 0;
  double us = 0.0;
  uint32_t nu = 0;
  for (uint32_t i = ia; i < (uint32_t)im; i++) {
    us += (double)rec_u[i] / 1000.0;
    nu++;
  }
  Serial.printf("#SUM RAMP u_break=%.4f t_motion=%.3f dir=%.0f aborted=%d\n",
                nu ? (float)(us / nu) : 0.0f, (float)im / fs, gP3,
                aborted ? 1 : 0);
}

// COAST: v0 pada 40 ms terakhir pulsa dan jarak sesudah pulsa.
void printCoastSummary(const char* name, uint32_t cnt, bool aborted) {
  const float lead = 0.2f;
  uint32_t i1 = (uint32_t)((lead + gP2) * fs);
  uint32_t k = (uint32_t)(0.04f * fs);
  if (cnt < 5 || i1 + k + 2 >= cnt) {
    Serial.printf("#SUM %s data terlalu pendek\n", name);
    return;
  }
  float v0 = (float)(rec_x[i1] - rec_x[i1 - k]) * xpc * fs / (float)k;
  float dx = (float)(rec_x[cnt - 1] - rec_x[i1]) * xpc;
  Serial.printf("#SUM %s v0=%.3f dx=%.4f ton_ms=%.1f aborted=%d\n",
                name, v0, dx, 1000.0f * gP2, aborted ? 1 : 0);
}

// PULSES: jumlah pulsa lengkap dan perpindahan per pulsa.
void printPulsesSummary(uint32_t cnt) {
  const float lead = 0.2f;
  float per = gP2 + gP3;
  if (per <= 0.0f) {
    Serial.println("#SUM PULSES parameter tidak sah");
    return;
  }
  float usado = (float)cnt / fs - lead;
  int np = (int)(usado / per);
  if (np < 1) {
    Serial.println("#SUM PULSES data terlalu pendek");
    return;
  }
  uint32_t i0 = (uint32_t)(lead * fs);
  if (i0 >= cnt - 1) {
    Serial.println("#SUM PULSES data terlalu pendek");
    return;
  }
  float dx = (float)(rec_x[cnt - 1] - rec_x[i0]) * xpc;
  Serial.printf("#SUM PULSES n_pulsa=%d dx=%.5f dx_per_pulsa=%.5f q=%.3f\n",
                np, dx, dx / (float)np, gP2 / per);
}

// PDM: kecepatan rata-rata 1 s terakhir dan fraksi aktif |q|.
void printPdmSummary(uint32_t cnt) {
  uint32_t n1 = (uint32_t)(1.0f * fs);
  uint32_t i0 = (cnt > n1) ? (cnt - n1) : 0;
  if (cnt < 5 || i0 + 2 >= cnt) {
    Serial.println("#SUM PDM data terlalu pendek");
    return;
  }
  float vEnd = (float)(rec_x[cnt - 1] - rec_x[i0]) * xpc * fs /
               (float)(cnt - 1 - i0);
  Serial.printf("#SUM PDM q=%.3f v_end=%.3f n=%lu\n",
                fabsf(gP1), vEnd, (unsigned long)cnt);
}

// ======================= KALIBRASI =======================
int32_t calx_c1  = 0;
int32_t calth_c1 = 0;

static inline float xMeters()  { return (float)(encX.count  - refX)  * xpc;  }
static inline float thRad()    { return (float)(encTh.count - refTh) * thpc; }

// ======================= PERINTAH SERIAL =======================
void printHelp() {
  Serial.println(
    "#INFO Perintah (akhiri dengan Enter):\n"
    "  HELP                     tampilkan bantuan ini\n"
    "  SHOW                     konfigurasi + status referensi\n"
    "  POS                      tampilkan x dan theta\n"
    "  ZERO                     refX=refTh=count sekarang (cart tengah, pendulum menggantung)\n"
    "  ZEROX / ZEROTH           set referensi x saja / theta saja\n"
    "  MON                      monitor 10 Hz; kirim sembarang karakter untuk berhenti\n"
    "  DEFAULTS                 kembalikan skala encoder default kit\n"
    "  SETX <m/count> SETTH <rad/count> VSUP <V> UMAX <duty> XLIM <m> FS <Hz>\n"
    "  CALX1 / CALX2 <m>        kalibrasi x: titik A -> CALX1, geser d ke +x -> CALX2 <d>\n"
    "  CALTH1 / CALTH2 <deg>    kalibrasi theta: titik A -> CALTH1, putar d derajat -> CALTH2 <d>\n"
    "  REC <detik> [countdown]  motor mati, rekam x dan theta (T6/T7/T8)\n"
    "  SQ <duty> <periode_s> <siklus>   gelombang persegi +-duty (C1/C2)\n"
    "  PRBS <duty> <bit_s> <detik>      PRBS +-duty (C3)\n"
    "  PULSE <duty> <durasi_s> <rekam_s> pulsa duty lalu rekam (cek tanda)\n"
    "  VS <0|1>                 kolom ke-5: tegangan suplai (pembagi harus terpasang)\n"
    "  VSRATIO <r>              rasio pembagi (R1+R2)/R2, default 4.0\n"
    "\n"
    "  --- Uji model plant (gaya, gesekan, stiction, PDM) ---\n"
    "  RUN <duty> <detik>               duty konstan, rekam (T5: v_ss dan a awal)\n"
    "  RAMP <+1|-1> <duty_max> <duty/s> duty naik perlahan, rekam (T2: breakaway)\n"
    "  PULSES <duty> <ton_ms> <toff_ms> <detik>  deret pulsa pendek (stiction)\n"
    "  PDM <q> <freq_Hz> <detik>        pulsa penuh dengan fraksi |q| (gaya rata-rata)\n"
    "  COAST <duty> <ton_ms> <detik>    satu pulsa lalu bebas, rekam (T4: b_x)\n"
    "\n"
    "  --- uji tambahan (T1, T3, T8) ---\n"
    "  TRI <duty> <periode_s> <siklus>  duty triangular lambat (T8 backlash)\n"
    "  HOLD <duty_awal> <t1_s> <duty_tahan> <detik>   (T3)\n"
    "        dorong sampai breakaway selama t1, lalu pertahankan duty_tahan.\n"
    "        Memberi duty minimum yang MASIH mempertahankan gerak = Fk/ku.\n"
    "  VSWEEP <v_m/s> <detik> [duty_bias] [kp] [ki] [win_ms] [tail_s]   (T1)\n"
    "        tahan cart pada kecepatan tetap; duty tunak memberi F(v) langsung.\n"
    "        duty_bias default 0.70 (breakaway), kp 1.0 duty/(m/s), ki 2.0,\n"
    "        win_ms default 20; pakai 40 untuk setpoint 0,02-0,03 m/s.\n"
    "        tail_s = coast tail setelah drive (untuk bx); contoh: VSWEEP 0.12 1.2 0.30 2.0 3.0 20 1.5\n"
    "  X / STOP                 hentikan tes yang sedang berjalan");
}

void showCfg() {
  Serial.printf("#CFG ver=%s xpc=%.9g thpc=%.9g vsup=%.3f umax=%.3f xlim=%.3f fs=%.1f "
                "nmax=%lu ncol=%u vse=%d vratio=%.2f vswin=%.1f baud=%lu\n",
                FW_VERSION, xpc, thpc, vsup, umax, xlim, fs,
                (unsigned long)nmax, (unsigned)ncol, vsEnable ? 1 : 0, vsRatio,
                1000.0f * vswin_s, (unsigned long)SERIAL_BAUD);
  Serial.printf("#REF x_count=%ld x_ref=%ld x_valid=%d  th_count=%ld th_ref=%ld th_valid=%d\n",
                (long)encX.count, (long)refX, refXok ? 1 : 0,
                (long)encTh.count, (long)refTh, refThok ? 1 : 0);
  if (refXok)  Serial.printf("#POS x=%.5f m\n", xMeters());
  else         Serial.println("#POS x=INVALID (homing belum dilakukan)");
  if (refThok) Serial.printf("#POS th=%.5f rad (%.2f deg)\n", thRad(), thRad() * 180.0f / PI);
  else         Serial.println("#POS th=INVALID (homing belum dilakukan)");
}

void posCmd() {
  if (refXok)  Serial.printf("#POS x=%.5f m\n", xMeters());
  else         Serial.println("#POS x=INVALID");
  if (refThok) Serial.printf("#POS th=%.5f rad (%.2f deg)\n", thRad(), thRad() * 180.0f / PI);
  else         Serial.println("#POS th=INVALID");
}

void monitor() {
  while (Serial.available()) Serial.read();
  while (!Serial.available()) {
    long xc = encX.count, tc = encTh.count;
    Serial.printf("#MON x_cnt=%ld th_cnt=%ld", xc, tc);
    if (refXok)  Serial.printf(" x=%.4f m", (xc - refX) * xpc);
    else         Serial.print(" x=INVALID");
    if (refThok) Serial.printf(" th=%.4f rad (%.1f deg)", (tc - refTh) * thpc, (tc - refTh) * thpc * 180.0f / PI);
    else         Serial.print(" th=INVALID");
    Serial.println();
    delay(100);
  }
  while (Serial.available()) Serial.read();
  Serial.println("#INFO monitor berhenti");
}

void saveCfg() {
  prefs.begin("ukur", false);
  prefs.putFloat("xpc",  xpc);
  prefs.putFloat("thpc", thpc);
  prefs.putFloat("vsup", vsup);
  prefs.putFloat("umax", umax);
  prefs.putFloat("xlim", xlim);
  prefs.putFloat("fs",   fs);
  prefs.putBool("vs",    vsEnable);
  prefs.putFloat("vratio", vsRatio);
  prefs.putFloat("vswin",  vswin_s);
  prefs.end();
}

void loadDefaults() {
  xpc  = 0.100f / 2400.0f;
  thpc = 2.0f * PI / 4000.0f;
  vsup = 12.0f;
  umax = 0.6f;
  xlim = 0.20f;
  fs   = 500.0f;
  vsEnable = false;
  vsRatio  = 4.0f;
  vswin_s  = 0.020f;
  saveCfg();
}

void handleLine(String s) {
  s.trim();
  if (s.length() == 0) return;
  char cmd[16] = {0};
  float a = 0, b = 0, c = 0, d = 0, e = 0, f = 0, g = 0;
  int n = sscanf(s.c_str(), "%15s %f %f %f %f %f %f %f", cmd, &a, &b, &c, &d, &e, &f, &g);
  if (n < 1) return;

  if      (!strcasecmp(cmd, "HELP"))   printHelp();
  else if (!strcasecmp(cmd, "SHOW"))   showCfg();
  else if (!strcasecmp(cmd, "POS"))    posCmd();
  else if (!strcasecmp(cmd, "DEFAULTS")) { loadDefaults(); Serial.println("#OK defaults"); showCfg(); }
  else if (!strcasecmp(cmd, "ZERO"))   { refX = encX.count; refTh = encTh.count; refXok = true; refThok = true; Serial.println("#OK zero (x,theta)"); showCfg(); }
  else if (!strcasecmp(cmd, "ZEROX"))  { refX = encX.count; refXok = true;  Serial.println("#OK zero x"); showCfg(); }
  else if (!strcasecmp(cmd, "ZEROTH")) { refTh = encTh.count; refThok = true; Serial.println("#OK zero th"); showCfg(); }
  else if (!strcasecmp(cmd, "MON"))    monitor();
  else if (!strcasecmp(cmd, "SETX")  && n >= 2 && a > 0) { xpc = a;  saveCfg(); Serial.println("#OK"); showCfg(); }
  else if (!strcasecmp(cmd, "SETTH") && n >= 2 && a > 0) { thpc = a; saveCfg(); Serial.println("#OK"); showCfg(); }
  else if (!strcasecmp(cmd, "VSUP")  && n >= 2 && a > 0) { vsup = a; saveCfg(); Serial.println("#OK"); showCfg(); }
  else if (!strcasecmp(cmd, "UMAX")  && n >= 2 && a > 0 && a <= 1.0f) { umax = a; saveCfg(); Serial.println("#OK"); showCfg(); }
  else if (!strcasecmp(cmd, "XLIM")  && n >= 2 && a > 0) { xlim = a; saveCfg(); Serial.println("#OK"); showCfg(); }
  else if (!strcasecmp(cmd, "FS")    && n >= 2 && a >= 50 && a <= 2000) { fs = a; saveCfg(); Serial.println("#OK"); showCfg(); }
  else if (!strcasecmp(cmd, "VS")    && n >= 2) {
    bool want = (a >= 0.5f);
    if (want && rec_v == nullptr) {
      if (!allocBuffers(true)) {
        allocBuffers(false);          // pulihkan buffer 4 kolom
        Serial.println("#ERR alokasi buffer Vsense gagal; VS tetap 0");
        want = false;
      }
    }
    vsEnable = want;
    ncol = (vsEnable && rec_v != nullptr) ? 5 : 4;
    if (vsEnable) pinMode(PIN_VSENSE, INPUT);
    saveCfg();
    Serial.printf("#OK VS %d ncol=%u\n", vsEnable ? 1 : 0, (unsigned)ncol);
    showCfg();
  }
  else if (!strcasecmp(cmd, "VSRATIO") && n >= 2 && a > 1.0f && a < 20.0f) {
    vsRatio = a; saveCfg();
    Serial.printf("#OK VSRATIO %.3f\n", vsRatio);
  }
  else if (!strcasecmp(cmd, "CALX1")) { calx_c1 = encX.count; Serial.printf("#OK CALX1 titik 1 = %ld count\n", (long)calx_c1); }
  else if (!strcasecmp(cmd, "CALX2") && n >= 2 && a > 0) {
    int32_t c2 = encX.count;
    int32_t dc = c2 - calx_c1;
    if (dc == 0) { Serial.println("#ERR cart belum digeser (delta count = 0)"); }
    else {
      float newxpc = fabsf(a) / fabsf((float)dc);
      xpc = newxpc; saveCfg();
      Serial.printf("#OK CALX dcount=%ld dist=%.4f m xpc=%.9g m/count\n", (long)dc, fabsf(a), xpc);
      showCfg();
    }
  }
  else if (!strcasecmp(cmd, "CALTH1")) { calth_c1 = encTh.count; Serial.printf("#OK CALTH1 titik 1 = %ld count\n", (long)calth_c1); }
  else if (!strcasecmp(cmd, "CALTH2") && n >= 2 && a > 0) {
    int32_t c2 = encTh.count;
    int32_t dc = c2 - calth_c1;
    if (dc == 0) { Serial.println("#ERR pendulum belum digeser (delta count = 0)"); }
    else {
      float ang_rad = fabsf(a) * PI / 180.0f;
      float newthpc = ang_rad / fabsf((float)dc);
      thpc = newthpc; saveCfg();
      Serial.printf("#OK CALTH dcount=%ld angle=%.3f deg thpc=%.9g rad/count\n", (long)dc, fabsf(a), thpc);
      showCfg();
    }
  }
  else if (!strcasecmp(cmd, "REC")   && n >= 2 && a > 0) {
    runExperiment("REC", MD_REC, a, (n >= 3) ? (int)b : 0);
  }
  else if (!strcasecmp(cmd, "SQ")    && n >= 4 && a != 0 && b > 0 && c >= 1) {
    gP1 = constrain(fabsf(a), 0.0f, 1.0f); gP2 = b; gP3 = floorf(c);
    runExperiment("SQ", MD_SQ, 0.2f + gP3 * gP2 + 0.5f, 0);
  }
  else if (!strcasecmp(cmd, "PRBS")  && n >= 4 && a > 0 && b > 0 && c > 0) {
    gP1 = constrain(fabsf(a), 0.0f, 1.0f); gP2 = b; gP3 = c;
    runExperiment("PRBS", MD_PRBS, 0.2f + gP3 + 0.5f, (n >= 5) ? (int)d : 0);
  }
  else if (!strcasecmp(cmd, "PULSE") && n >= 4 && b > 0 && c > 0) {
    gP1 = constrain(a, -1.0f, 1.0f); gP2 = b;
    runExperiment("PULSE", MD_PULSE, c, 0);
  }
  // --- uji model plant: duty tinggi, breakaway, stiction, PDM, gesekan ---
  else if (!strcasecmp(cmd, "RUN")   && n >= 3 && a != 0 && b > 0) {
    if (fabsf(a) > umax + 1e-6f)
      Serial.printf("#WARN |u|=%.3f > umax=%.3f; setMotor akan memotong. Kirim UMAX %.3f.\n",
                    fabsf(a), umax, fabsf(a));
    gP1 = constrain(a, -1.0f, 1.0f);
    runExperiment("RUN", MD_RUN, b, (n >= 4) ? (int)c : 0);
  }
  else if (!strcasecmp(cmd, "RAMP")  && n >= 4 && a != 0 && b > 0 && c > 0) {
    gP1 = constrain(b, 0.0f, 1.0f); gP2 = c; gP3 = (a >= 0) ? 1.0f : -1.0f;
    runExperiment("RAMP", MD_RAMP, gP1 / gP2 + 0.8f, 0);
  }
  else if (!strcasecmp(cmd, "TRI") && n >= 4 && a != 0 && b > 0 && c >= 1) {
    gP1 = constrain(a, -1.0f, 1.0f); gP2 = b; gP3 = floorf(c);
    runExperiment("TRI", MD_TRI, 0.2f + gP3 * gP2 + 0.5f, 0);
  }
  else if (!strcasecmp(cmd, "PULSES") && n >= 5 && a != 0 && b > 0 && c > 0 && d > 0) {
    if (fabsf(a) > umax + 1e-6f)
      Serial.printf("#WARN |u|=%.3f > umax=%.3f; kirim UMAX %.3f.\n", fabsf(a), umax, fabsf(a));
    gP1 = constrain(a, -1.0f, 1.0f); gP2 = b * 0.001f; gP3 = c * 0.001f;
    runExperiment("PULSES", MD_PULSES, d, 0);
  }
  else if (!strcasecmp(cmd, "PDM")   && n >= 4 && a != 0 && b > 0 && c > 0) {
    if (umax < 0.99f)
      Serial.printf("#WARN PDM memakai amplitudo penuh; umax=%.3f. Kirim UMAX 1.0.\n", umax);
    gP1 = constrain(a, -1.0f, 1.0f); gP2 = 1.0f / b;
    runExperiment("PDM", MD_PDM, c, 0);
  }
  else if (!strcasecmp(cmd, "COAST") && n >= 4 && a != 0 && b > 0 && c > 0) {
    if (fabsf(a) > umax + 1e-6f)
      Serial.printf("#WARN |u|=%.3f > umax=%.3f; kirim UMAX %.3f.\n", fabsf(a), umax, fabsf(a));
    gP1 = constrain(a, -1.0f, 1.0f); gP2 = b * 0.001f;
    runExperiment("COAST", MD_COAST, c, 0);
  }
  // --- uji identifikasi gesek tambahan (rev3 T1 dan T3) ---
  else if (!strcasecmp(cmd, "HOLD") && n >= 5 && a != 0 && b > 0 && d > 0) {
    // HOLD <duty_awal> <t1_s> <duty_tahan> <detik>
    if (c < 0) c = 0;
    if (fabsf(a) > umax + 1e-6f)
      Serial.printf("#WARN |u_awal|=%.3f > umax=%.3f; kirim UMAX %.3f.\n",
                    fabsf(a), umax, fabsf(a));
    gP1 = constrain(a, -1.0f, 1.0f);
    gP2 = b;
    gP3 = constrain(c, -1.0f, 1.0f);
    if (gP2 + d > 2.0f)
      Serial.printf("#WARN HOLD: t1 + durasi tahan = %.2f s. Bila u_tahan di atas "
                    "Fk/ku cart MENGAKSELERASI; periksa jarak terhadap ujung rel.\n",
                    gP2 + d);
    runExperiment("HOLD", MD_HOLD, 0.2f + gP2 + d, 0);
  }
  else if (!strcasecmp(cmd, "VSWEEP") && n >= 3 && a != 0 && b > 0) {
    // VSWEEP <v_m/s> <detik> [duty_bias] [kp] [ki]
    float bias = (n >= 4 && c > 0) ? c : 0.70f;
    float kp   = (n >= 5 && d > 0) ? d : 1.00f;
    float ki   = (n >= 6 && e > 0) ? e : 2.00f;
    float win  = (n >= 7 && f >= 5.0f && f <= 200.0f) ? f : 20.0f;
    vswin_s = win / 1000.0f;
    if (umax < 0.99f)
      Serial.printf("#WARN VSWEEP butuh otoritas penuh; umax=%.3f. Kirim UMAX 1.0.\n", umax);
    // VSWEEP tidak bisa berbalik sendiri. Bila jarak yang dibutuhkan melebihi
    // XLIM, percobaan akan dipotong sebelum tunak: kirim ZERO di ujung rel dan
    // pakai XLIM mendekati panjang rel, atau pendekkan durasi.
    if (fabsf(a) * b > 0.85f * xlim)
      Serial.printf("#WARN VSWEEP: |v|*detik = %.2f m mendekati XLIM %.2f m; "
                    "percobaan bisa terpotong sebelum tunak. ZERO di ujung rel "
                    "dan naikkan XLIM, atau pendekkan durasi.\n",
                    fabsf(a) * b, xlim);
    float tail = (n >= 8 && g > 0) ? g : 0.0f;
    gP1 = a; gP2 = bias; gP3 = kp; gP4 = ki;
    gVsweepDrive = b; gVsweepTail = tail;
    runExperiment("VSWEEP", MD_VSWEEP, 0.2f + b + tail, 0);
  }
  else if (!strcasecmp(cmd, "X") || !strcasecmp(cmd, "STOP")) { setMotor(0); Serial.println("#OK stop"); }
  else Serial.println("#ERR perintah tidak dikenal atau argumen salah (ketik HELP)");
}

// ======================= SETUP / LOOP =======================
void setup() {
  Serial.begin(SERIAL_BAUD);
  delay(300);
  prefs.begin("ukur", true);
  xpc  = prefs.getFloat("xpc",  xpc);
  thpc = prefs.getFloat("thpc", thpc);
  vsup = prefs.getFloat("vsup", vsup);
  umax = prefs.getFloat("umax", umax);
  xlim = prefs.getFloat("xlim", xlim);
  fs   = prefs.getFloat("fs",   fs);
  vsEnable = prefs.getBool("vs",    false);
  vsRatio  = prefs.getFloat("vratio", 4.0f);
  vswin_s  = prefs.getFloat("vswin",  0.020f);
  prefs.end();

  initMotor();
  initEnc(0);
  initEnc(1);

  if (!allocBuffers(vsEnable)) {
    Serial.println("#ERR alokasi buffer gagal; naikkan memori atau turunkan NMAX_REQ");
  }
  if (vsEnable) pinMode(PIN_VSENSE, INPUT);

  Serial.printf("#VER %s\n", FW_VERSION);
  Serial.println("#INFO ESP32 pengukuran pendulum siap. Ketik HELP.");
  Serial.println("#INFO Skala default pabrik: cart 600ppr x4 + 20T 5M; pendulum 1000ppr x4. Nilai aktif: lihat #CFG.");
  Serial.println("#INFO Referensi BELUM VALID. Homing manual lalu kirim ZERO.");
  showCfg();
}

void loop() {
  static String line;
  while (Serial.available()) {
    char ch = (char)Serial.read();
    if (ch == '\n' || ch == '\r') {
      if (line.length()) { handleLine(line); line = ""; }
    } else if (line.length() < 80) {
      line += ch;
    }
  }
}
