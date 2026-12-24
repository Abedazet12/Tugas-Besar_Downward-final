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
    PULSE, DZ, RUN, RAMP, PULSES, PDM, COAST, BRAKE. Tidak ada urutan otomatis.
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
  - BRAKE  : satu pulsa lalu motor DIHUBUNG-SINGKAT (EN=1, IN1=IN2=1) sehingga
             timbul pengereman dinamik. Selisih perlambatan terhadap COAST
             memberi redaman elektromagnetik b_em, sehingga
             beq = b_x + b_em dapat dipisahkan. Perintah ini ditambahkan untuk
             mengulang uji F5 dengan benar (lihat Subbab 7.3 laporan).

  Skala default (sesuai kit)
  - Cart   : 600 ppr, x4 = 2400 count/rev; pulley HTD 5M 20T = 100 mm/rev
             xpc = 0.100 / 2400 = 4.1666667e-5 m/count
  - Pendulum: 1000 ppr, x4 = 4000 count/rev
             thpc = 2*pi / 4000 = 1.5707963e-3 rad/count

  Keselamatan
  - Motor selalu 0 saat boot dan setelah percobaan.
  - |x| > XLIM menghentikan percobaan; kirim X/STOP untuk berhenti.
  - Mulai setiap percobaan dari tengah rel dan duty kecil.

  Catatan
  - Pin di bawah adalah default firmware sebelumnya; cocokkan dengan wiring.
  - Referensi encoder tidak disimpan setelah reboot: lakukan ZERO.
  - Sudah dikompilasi untuk esp32:esp32:esp32 (core 2.0.15) dengan
    arduino-cli 1.2.0; belum diunggah/diuji di hardware.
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

// Pengereman dinamik: motor dihubung-singkat lewat H-bridge (EN = 1,
// IN1 = IN2 = 1). Dipakai mode BRAKE.
//   - setMotor(0) pada DRIVER_MODE 0 dan 2 mematikan EN -> keluaran high-Z ->
//     motor terbuka -> tidak ada arus -> tidak ada redaman elektromagnetik.
//   - setBrake() menutup kedua keluaran sehingga arus sirkulasi timbul dan
//     motor mengerem. Selisih perlambatan COAST vs BRAKE memberi b_em.
// DRIVER_MODE 1 (PWM + DIR) tidak dapat mengerem tanpa wiring tambahan; pada
// mode itu brake jatuh ke setMotor(0) (coast biasa) dan dicatat di #CFG.
void setBrake() {
#if DRIVER_MODE == 2
  digitalWrite(PIN_IN1, HIGH);
  digitalWrite(PIN_IN2, HIGH);
  pwmWrite(PIN_M1, 0, PWM_MAX);       // EN = 1 (penuh)
#elif DRIVER_MODE == 0
  pwmWrite(PIN_M1, 0, PWM_MAX);
  pwmWrite(PIN_M2, 1, PWM_MAX);
#else
  setMotor(0);                        // mode 1: tidak ada pengereman
#endif
}

// ======================= PEREKAMAN =======================
int16_t* rec_u  = nullptr;   // duty * 1000
int32_t* rec_x  = nullptr;   // count mentah
int32_t* rec_th = nullptr;   // count mentah
uint32_t nmax   = 0;

// Mode percobaan. MD_RUN..MD_RAMP adalah uji model (gaya, gesekan, stiction,
// PDM) yang ditambahkan agar parameter plant dapat divalidasi di rezim yang
// dipakai swing-up: duty sampai 1,0 dan kecepatan di atas 0,3 m/s.
const int MD_REC = 0, MD_SQ = 1, MD_PRBS = 2, MD_PULSE = 3;
const int MD_RUN = 4, MD_COAST = 5, MD_PULSES = 6, MD_PDM = 7, MD_RAMP = 8;
const int MD_BRAKE = 9;   // seperti COAST, tetapi fase bebas memakai pengereman dinamik
float gP1 = 0, gP2 = 0, gP3 = 0;   // arti bergantung mode (lihat profileU)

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
    case MD_BRAKE:                  // profil sama dengan COAST; beda di keluaran motor
      return (t >= lead && t < lead + gP2) ? gP1 : 0;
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

void dumpData(const char* name, uint32_t n, uint32_t overruns, bool aborted) {
  Serial.printf("#BEGIN %s fs=%.3f n=%lu xpc=%.9g thpc=%.9g vsup=%.3f "
                "overruns=%lu aborted=%d refx=%ld refth=%ld xok=%d thok=%d\n",
                name, fs, (unsigned long)n, xpc, thpc, vsup,
                (unsigned long)overruns, aborted ? 1 : 0,
                (long)refX, (long)refTh, refXok ? 1 : 0, refThok ? 1 : 0);
  for (uint32_t i = 0; i < n; i++) {
    Serial.printf("%lu,%d,%ld,%ld\n", (unsigned long)i, (int)rec_u[i],
                  (long)rec_x[i], (long)rec_th[i]);
  }
  Serial.println("#END");
}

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
    // Mode BRAKE: setelah pulsa, motor tidak sekadar dimatikan tetapi
    // dihubung-singkat (pengereman dinamik). u tetap 0 pada rekaman, sehingga
    // pembeda COAST/BRAKE ada pada nama berkas dan durasi pulsa gP2.
    float td = (float)i / fs;
    float u;
    if (mode == MD_BRAKE && td >= 0.2f + gP2) {
      setBrake();
      u = 0.0f;
    } else {
      u = setMotor(profileU(mode, td));
    }
    rec_u[i]  = (int16_t)lroundf(u * 1000.0f);
    rec_x[i]  = xc;
    rec_th[i] = tc;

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
  if (cnt >= 2) dumpData(name, cnt, overruns, aborted);
  else Serial.println("#ERR tes dihentikan sebelum ada data");
}

// Deadzone: naikkan duty perlahan sampai cart bergerak (>= 3 count).
void runDeadzone(int dir, float umaxdz, float rate) {
  if (!refXok) {
    Serial.println("#ERR referensi x belum valid. Kirim ZERO setelah homing manual.");
    return;
  }
  const int32_t xlimC = (int32_t)(xlim / fabsf(xpc));
  int32_t x0 = encX.count;
  float u = 0;
  bool found = false;
  uint32_t due = micros();
  while (true) {
    due += 1000;
    while ((int32_t)(micros() - due) < 0) { }
    u += dir * rate * 0.001f;
    if (fabsf(u) > umaxdz) break;
    if (labs((long)(encX.count - refX)) > xlimC) break;
    setMotor(u);
    if (labs((long)(encX.count - x0)) >= 3) { found = true; break; }
    if (Serial.available()) { Serial.read(); break; }
  }
  setMotor(0);
  Serial.printf("#DZ dir=%d found=%d u=%.4f\n", dir, found ? 1 : 0, u);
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
    "  REC <detik> [countdown]  motor mati, rekam x dan theta (Langkah B)\n"
    "  SQ <duty> <periode_s> <siklus>   gelombang persegi +-duty (C1/C2)\n"
    "  PRBS <duty> <bit_s> <detik>      PRBS +-duty (C3)\n"
    "  PULSE <duty> <durasi_s> <rekam_s> pulsa duty lalu rekam (cek tanda)\n"
    "  DZ <+1|-1> <duty_max> <duty/s>   cari duty minimum cart mulai bergerak\n"
    "\n"
    "  --- Uji model plant (gaya, gesekan, stiction, PDM) ---\n"
    "  RUN <duty> <detik>               duty konstan, rekam (v_ss dan a awal)\n"
    "  RAMP <+1|-1> <duty_max> <duty/s> duty naik perlahan, rekam (breakaway)\n"
    "  PULSES <duty> <ton_ms> <toff_ms> <detik>  deret pulsa pendek (stiction)\n"
    "  PDM <q> <freq_Hz> <detik>        pulsa penuh dengan fraksi |q| (gaya rata-rata)\n"
    "  COAST <duty> <ton_ms> <detik>    satu pulsa lalu bebas, rekam (gesekan vs v)\n"
    "  BRAKE <duty> <ton_ms> <detik>    satu pulsa lalu motor dihubung-singkat (b_x + b_em)\n"
    "  X / STOP                 hentikan tes yang sedang berjalan");
}

void showCfg() {
  Serial.printf("#CFG xpc=%.9g thpc=%.9g vsup=%.3f umax=%.3f xlim=%.3f fs=%.1f "
                "nmax=%lu baud=%lu\n",
                xpc, thpc, vsup, umax, xlim, fs,
                (unsigned long)nmax, (unsigned long)SERIAL_BAUD);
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
  prefs.end();
}

void loadDefaults() {
  xpc  = 0.100f / 2400.0f;
  thpc = 2.0f * PI / 4000.0f;
  vsup = 12.0f;
  umax = 0.6f;
  xlim = 0.20f;
  fs   = 500.0f;
  saveCfg();
}

void handleLine(String s) {
  s.trim();
  if (s.length() == 0) return;
  char cmd[16] = {0};
  float a = 0, b = 0, c = 0, d = 0;
  int n = sscanf(s.c_str(), "%15s %f %f %f %f", cmd, &a, &b, &c, &d);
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
  else if (!strcasecmp(cmd, "DZ")    && n >= 4 && a != 0 && b > 0 && c > 0) {
    runDeadzone(a > 0 ? 1 : -1, b, c);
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
  else if (!strcasecmp(cmd, "BRAKE") && n >= 4 && a != 0 && b > 0 && c > 0) {
    if (fabsf(a) > umax + 1e-6f)
      Serial.printf("#WARN |u|=%.3f > umax=%.3f; kirim UMAX %.3f.\n", fabsf(a), umax, fabsf(a));
#if DRIVER_MODE == 1
    Serial.println("#WARN DRIVER_MODE 1 tidak mendukung brake; fase bebas menjadi coast biasa");
#endif
    gP1 = constrain(a, -1.0f, 1.0f); gP2 = b * 0.001f;
    runExperiment("BRAKE", MD_BRAKE, c, 0);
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
  prefs.end();

  initMotor();
  initEnc(0);
  initEnc(1);

  nmax = NMAX_REQ;
  while (nmax >= 1000) {
    rec_u  = (int16_t*)malloc(nmax * sizeof(int16_t));
    rec_x  = (int32_t*)malloc(nmax * sizeof(int32_t));
    rec_th = (int32_t*)malloc(nmax * sizeof(int32_t));
    if (rec_u && rec_x && rec_th) break;
    free(rec_u); free(rec_x); free(rec_th);
    rec_u = nullptr; rec_x = nullptr; rec_th = nullptr;
    nmax -= 1000;
  }
  if (!rec_u) nmax = 0;

  Serial.println("#INFO ESP32 pengukuran pendulum siap. Ketik HELP.");
  Serial.println("#INFO Skala default pabrik: cart 600ppr x4 + 20T 5M; pendulum 1000ppr x4. Nilai aktif: lihat #CFG.");
  Serial.println("#INFO Referensi BELUM VALID. Homing manual lalu kirim ZERO.");
  if (nmax == 0) Serial.println("#ERR alokasi buffer gagal.");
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
