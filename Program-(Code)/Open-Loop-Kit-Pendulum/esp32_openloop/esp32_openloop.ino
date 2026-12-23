/*
 * esp32_openloop.ino — firmware percobaan OPEN-LOOP untuk kit 2 (cart-pendulum).
 *
 * Tiga uji, semuanya tanpa umpan balik state:
 *   REL   : motor mati (u = 0), rekam pendulum dilepas dari posisi tegak.
 *   STEP  : duty tetap selama <ms>, lalu 0; ada pre-roll 0,2 s.
 *   FORCE : forcing periodik dengan tiga bentuk gelombang (lihat di bawah).
 *
 * Tujuan tiap uji (bukan stabilisasi — itu hanya bisa closed-loop):
 *   REL   : membuktikan ketidakstabilan tegak dan mengukur pole +7,72 rad/s.
 *   STEP  : mengukur ku dari percepatan awal cart (a vs duty).
 *   FORCE : memompa energi pendulum tanpa umpan balik; DOUBLET dipakai karena
 *           bentuk gelombang sederhana (sinus/kotak) membuat cart berjalan
 *           satu arah dan menabrak rel dalam < 1 siklus.
 *
 * Protokol serial: 115200 8N1, perintah diakhiri '\n', balasan diawali '#'.
 * Data dikirim sebagai CSV teks: #BEGIN <header> ... baris ... #END.
 *
 * Pin dan skala mengikuti Program-(Code)/Pengukuran-Kit-Pendulum (kit yang
 * sama). Verifikasi level: dikompilasi; BELUM diuji di hardware.
 */

#include <Arduino.h>
#include <Preferences.h>
#include <driver/gpio.h>
#include <strings.h>
#include <stdlib.h>
#include <math.h>

// ======================= KONFIGURASI HARDWARE =======================
const int PIN_X_A  = 32;   // encoder cart A
const int PIN_X_B  = 33;   // encoder cart B
const int PIN_TH_A = 25;   // encoder pendulum A
const int PIN_TH_B = 26;   // encoder pendulum B

#define DRIVER_MODE 2
const int PIN_M1  = 18;    // mode 2: EN (PWM)
const int PIN_M2  = 21;    // mode 0/1 saja
const int PIN_IN1 = 19;    // mode 2: arah
const int PIN_IN2 = 21;    // mode 2: arah

const int PIN_LED = 2;     // LED onboard: menyala tepat saat rekaman mulai

const uint32_t PWM_FREQ = 5000;    // Hz
const uint8_t  PWM_BITS = 12;
const uint32_t PWM_MAX  = (1u << PWM_BITS) - 1;
const uint32_t SERIAL_BAUD = 115200;

// Buffer 10 bita/sampel: 18 000 sampel = 36 s @500 Hz atau 18 s @1000 Hz.
const uint32_t NMAX_REQ = 18000;

const char* FW_VERSION = "1.0-openloop";

// ======================= PARAMETER (RUNTIME) =======================
float xpc  = 0.100f / 2400.0f;      // m/count, cart 600 ppr x4
float thpc = 2.0f * PI / 4000.0f;   // rad/count, pendulum 1000 ppr x4
float umax = 1.0f;                  // batas |u|
float xlim = 0.110f;                // batas |x| untuk auto-stop [m]
float fs   = 500.0f;                // laju sampling [Hz]
int   dirSign = -1;                 // tanda motor; ubah bila arah terbalik

Preferences prefs;
volatile int32_t refX = 0, refTh = 0;
volatile bool refXok = false, refThok = false;

// Jenis uji dan konfigurasi satu run. Diletakkan sebelum fungsi pertama
// karena Arduino menyisipkan prototipe fungsi tepat sebelum definisi fungsi
// pertama; tipe yang dipakai di prototipe harus sudah dikenal di titik itu.
enum TestKind { T_REL = 0, T_STEP = 1, T_FORCE = 2 };
enum WaveKind { W_DOUBLET = 0, W_SINE = 1, W_SQUARE = 2 };

struct RunCfg {
  TestKind test;
  float duty;
  float stepS;
  float freq;
  int   wave;
  float dur;
  int   countdown;
};

// Pre-roll 0,2 s pada STEP/FORCE memberi baseline u=0 yang cukup untuk
// memastikan waktu mulai langkah.
static const float PRE_ROLL = 0.20f;

// ======================= ENCODER KUADRATUR x4 =======================
struct Enc {
  volatile int32_t count;
  volatile uint8_t state;
  int pa, pb;
};
Enc encX  = {0, 0, PIN_X_A,  PIN_X_B};
Enc encTh = {0, 0, PIN_TH_A, PIN_TH_B};

static const DRAM_ATTR int8_t QEM[16] = {
  0, 1,-1, 0, -1, 0, 0, 1, 1, 0, 0,-1, 0,-1, 1, 0
};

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

// u = duty bertanda. Dibatasi [-umax, +umax]. Mengembalikan nilai diterapkan.
float setMotor(float u) {
  u = constrain(u, -umax, umax);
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

// ======================= BUFFER REKAMAN =======================
int16_t* rec_u  = nullptr;   // duty x1000
int32_t* rec_x  = nullptr;   // count mentah cart
int32_t* rec_th = nullptr;   // count mentah pendulum
uint32_t nmax   = 0;

bool allocBuffers() {
  if (rec_u)  { free(rec_u);  rec_u  = nullptr; }
  if (rec_x)  { free(rec_x);  rec_x  = nullptr; }
  if (rec_th) { free(rec_th); rec_th = nullptr; }
  uint32_t n = NMAX_REQ;
  while (n >= 2000) {
    rec_u  = (int16_t*)malloc(n * sizeof(int16_t));
    rec_x  = (int32_t*)malloc(n * sizeof(int32_t));
    rec_th = (int32_t*)malloc(n * sizeof(int32_t));
    if (rec_u && rec_x && rec_th) { nmax = n; return true; }
    if (rec_u)  { free(rec_u);  rec_u  = nullptr; }
    if (rec_x)  { free(rec_x);  rec_x  = nullptr; }
    if (rec_th) { free(rec_th); rec_th = nullptr; }
    n -= 1000;
  }
  nmax = 0;
  return false;
}

// ======================= PREFERENSI =======================
void loadPrefs() {
  prefs.begin("openloop", true);
  xpc    = prefs.getFloat("xpc",  xpc);
  thpc   = prefs.getFloat("thpc", thpc);
  umax   = prefs.getFloat("umax", umax);
  xlim   = prefs.getFloat("xlim", xlim);
  fs     = prefs.getFloat("fs",   fs);
  dirSign = (int)prefs.getInt("dir", dirSign);
  prefs.end();
}

void savePrefs() {
  prefs.begin("openloop", false);
  prefs.putFloat("xpc",  xpc);
  prefs.putFloat("thpc", thpc);
  prefs.putFloat("umax", umax);
  prefs.putFloat("xlim", xlim);
  prefs.putFloat("fs",   fs);
  prefs.putInt("dir", dirSign);
  prefs.end();
}

void loadDefaults() {
  xpc = 0.100f / 2400.0f;
  thpc = 2.0f * PI / 4000.0f;
  umax = 1.0f;
  xlim = 0.110f;
  fs   = 500.0f;
  dirSign = -1;
}

// ======================= PROFIL DUTY =======================
float profileU(const RunCfg& c, float t) {
  if (c.test == T_REL) return 0.0f;
  if (t < PRE_ROLL) return 0.0f;
  float tt = t - PRE_ROLL;
  if (c.test == T_STEP)
    return (tt < c.stepS) ? c.duty : 0.0f;

  // FORCE
  float T = 1.0f / c.freq;
  switch (c.wave) {
    case W_SINE:
      return c.duty * sinf(2.0f * (float)PI * c.freq * tt);
    case W_SQUARE: {
      float ph = fmodf(tt, T) / T;
      return (ph < 0.5f) ? c.duty : -c.duty;
    }
    default: {
      // DOUBLET: +A a, -A 2a, +A a, 0 selama sisa periode, dengan a = T/6.
      // Satu periode: impuls total nol dan perpindahan total nol, sehingga
      // cart kembali ke posisi awal; dua dorongan berjarak T/2 sehingga
      // memompa pendulum pada frekuensi alaminya.
      float a = T / 6.0f;
      float p = fmodf(tt, T);
      if (p < a)      return  c.duty;
      if (p < 3.0f*a) return -c.duty;
      if (p < 4.0f*a) return  c.duty;
      return 0.0f;
    }
  }
}

// ======================= PENGIRIMAN DATA =======================
void dumpData(const char* name, uint32_t n, uint32_t overruns, bool aborted) {
  Serial.printf("#BEGIN %s fs=%.3f n=%lu xpc=%.9g thpc=%.9g refx=%ld refth=%ld "
                "dir=%d xok=%d thok=%d aborted=%d overrun=%lu\n",
                name, fs, (unsigned long)n, xpc, thpc,
                (long)refX, (long)refTh, dirSign,
                refXok ? 1 : 0, refThok ? 1 : 0,
                aborted ? 1 : 0, (unsigned long)overruns);
  for (uint32_t i = 0; i < n; i++)
    Serial.printf("%lu,%d,%ld,%ld\n", (unsigned long)i, (int)rec_u[i],
                  (long)rec_x[i], (long)rec_th[i]);
  Serial.println("#END");
}

// ======================= EKSEKUSI UJI =======================
void runTest(const RunCfg& c) {
  if (!refXok || !refThok) {
    Serial.println("#ERR referensi belum valid. Homing manual lalu kirim ZERO "
                   "saat pendulum menggantung.");
    return;
  }
  if (c.test != T_REL && c.duty == 0.0f) {
    Serial.println("#ERR duty nol; ini sama dengan uji REL");
    return;
  }

  uint32_t n = (uint32_t)(c.dur * fs + 0.5f);
  if (n > nmax) {
    n = nmax;
    Serial.printf("#INFO durasi dipotong menjadi %.2f s (batas memori)\n",
                  (float)n / fs);
  }
  if (n < 10) { Serial.println("#ERR durasi terlalu pendek"); return; }

  const char* name = (c.test == T_REL) ? "REL" :
                     (c.test == T_STEP) ? "STEP" : "FORCE";
  Serial.printf("#INFO %s dur=%.2f s fs=%.0f Hz n=%lu\n", name, c.dur, fs,
                (unsigned long)n);
  if (c.test == T_REL)
    Serial.println("#INFO Pegang pendulum di tegak. Rekaman mulai saat LED menyala "
                   "dan baris #GO tercetak; lepaskan saat itu.");
  else if (c.test == T_STEP)
    Serial.printf("#INFO duty=%.3f selama %.0f ms setelah pre-roll %.0f ms\n",
                  c.duty, 1000.0f * c.stepS, 1000.0f * PRE_ROLL);
  else
    Serial.printf("#INFO duty=%.3f f=%.3f Hz gelombang=%s durasi %.2f s\n",
                  c.duty, c.freq,
                  (c.wave == W_SINE) ? "SINE" :
                  (c.wave == W_SQUARE) ? "SQUARE" : "DOUBLET", c.dur);

  for (int k = c.countdown; k > 0; k--) {
    Serial.printf("#INFO mulai dalam %d s\n", k);
    uint32_t t0 = millis();
    while (millis() - t0 < 1000) {
      if (Serial.available()) {
        char ch = (char)Serial.read();
        if (ch == 'x' || ch == 'X') {
          setMotor(0.0f);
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

  const uint32_t Ts = (uint32_t)(1.0e6f / fs + 0.5f);
  const int32_t xlimC = (int32_t)(xlim / fabsf(xpc));
  uint32_t overruns = 0, cnt = n;
  bool aborted = false;
  uint32_t tStart = micros() + 2000;

  for (uint32_t i = 0; i < n; i++) {
    uint32_t due = tStart + i * Ts;
    while ((int32_t)(micros() - due) < 0) { }
    if ((int32_t)(micros() - due) > (int32_t)Ts) overruns++;

    int32_t xc = encX.count, tc = encTh.count;
    if (labs((long)(xc - refX)) > xlimC) {   // REL pun dihentikan bila cart lari
      aborted = true; cnt = i;
      Serial.println("#WARN batas posisi XLIM tercapai, uji dihentikan");
      break;
    }
    float td = (float)i / fs;
    float u = setMotor(profileU(c, td));
    rec_u[i]  = (int16_t)lroundf(u * 1000.0f);
    rec_x[i]  = xc;
    rec_th[i] = tc;

    if (Serial.available()) {
      char ch = (char)Serial.read();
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
    x0  = (float)(rec_x[0]  - refX) * xpc;
    x1  = (float)(rec_x[cnt - 1] - refX) * xpc;
    th0 = (float)(rec_th[0] - refTh) * thpc;
    th1 = (float)(rec_th[cnt - 1] - refTh) * thpc;
  }
  Serial.printf("#SUM mode=%s n=%lu dur=%.2f x0=%.4f x1=%.4f th0=%.4f th1=%.4f "
                "aborted=%d overrun=%lu\n",
                name, (unsigned long)cnt, (float)cnt / fs, x0, x1, th0, th1,
                aborted ? 1 : 0, (unsigned long)overruns);

  if (cnt >= 2) dumpData(name, cnt, overruns, aborted);
  else Serial.println("#ERR tidak ada data");
}

// ======================= JOG (cek polaritas) =======================
void jogTest(float duty, uint32_t ms) {
  if (!refXok) { Serial.println("#ERR kirim ZERO dulu"); return; }
  if (duty >  0.95f) duty =  0.95f;
  if (duty < -0.95f) duty = -0.95f;
  if (ms == 0)   ms = 300;
  if (ms > 2000) ms = 2000;

  int32_t cx0 = encX.count, ct0 = encTh.count;
  Serial.printf("#JOG duty=%+.3f ms=%lu\n", duty, (unsigned long)ms);
  setMotor(duty);
  uint32_t t0 = millis();
  while (millis() - t0 < ms) {
    delay(5);
    if (fabsf((float)(encX.count - refX) * xpc) > xlim) {
      Serial.println("#WARN jog dihentikan: XLIM");
      break;
    }
  }
  setMotor(0.0f);
  float dx  = (float)(encX.count  - cx0) * xpc;
  float dth = (float)(encTh.count - ct0) * thpc;
  Serial.printf("#POS jog dx=%+.2f mm dth=%+.4f rad (%.2f deg)\n",
                1e3f * dx, dth, dth * 180.0f / (float)PI);
  if (fabsf(dx) < 5.0e-4f && fabsf(dth) * 180.0f / (float)PI < 0.2f)
    Serial.printf("#INFO belum bergerak: |duty| di bawah breakaway (Fs/ku ~ 0.70)\n");
}

// ======================= INFO / KONFIGURASI =======================
void showCfg() {
  Serial.printf("#CFG fw=%s fs=%.1f xpc=%.9g thpc=%.9g umax=%.2f xlim=%.3f "
                "dir=%d nmax=%lu tdec=0\n",
                FW_VERSION, fs, xpc, thpc, umax, xlim, dirSign,
                (unsigned long)nmax);
  Serial.printf("#REF x=%ld th=%ld xok=%d thok=%d\n",
                (long)refX, (long)refTh, refXok ? 1 : 0, refThok ? 1 : 0);
}

void printHelp() {
  Serial.println("#INFO Perintah open-loop:");
  Serial.println("  HELP, SHOW, POS, MON");
  Serial.println("  ZERO, ZEROX, ZEROTH");
  Serial.println("  SETX <m/count>, SETTH <rad/count>");
  Serial.println("  UMAX <duty>, XLIM <m>, FS <hz>, DIR <1|-1>");
  Serial.println("  REL <detik> [countdown]");
  Serial.println("  STEP <duty> <ms> [detik] [countdown]");
  Serial.println("  FORCE <duty> <freq_hz> <detik> [gelombang] [countdown]");
  Serial.println("        gelombang: 0 = DOUBLET (bawaan), 1 = SINE, 2 = SQUARE");
  Serial.println("  JOG <duty> <ms>");
  Serial.println("  X/STOP, SAVE, DEFAULTS");
  Serial.println("#INFO REL: u=0, lepas pendulum dari tegak saat #GO/LED.");
  Serial.println("#INFO STEP: duty tetap sesaat; mengukur a(0) vs duty.");
  Serial.println("#INFO FORCE: DOUBLET = dorongan ganda, cart kembali ke awal.");
}

void posCmd() {
  float x  = (float)(encX.count  - refX) * xpc;
  float th = (float)(encTh.count - refTh) * thpc;
  float ph = th - (float)PI;
  while (ph >  (float)PI) ph -= 2.0f * (float)PI;
  while (ph < -(float)PI) ph += 2.0f * (float)PI;
  Serial.printf("#POS x=%.5f m th=%.5f rad phi=%.5f rad (%.1f deg) u=0.000\n",
                x, th, ph, ph * 180.0f / (float)PI);
}

// ======================= PARSER PERINTAH =======================
void handleLine(String s) {
  s.trim();
  if (s.length() == 0) return;
  char cmd[16] = {0};
  float a = 0, b = 0, c = 0, d = 0, e = 0;
  int n = sscanf(s.c_str(), "%15s %f %f %f %f %f", cmd, &a, &b, &c, &d, &e);
  if (n < 1) return;

  if      (!strcasecmp(cmd, "HELP"))  printHelp();
  else if (!strcasecmp(cmd, "SHOW"))  showCfg();
  else if (!strcasecmp(cmd, "POS"))   posCmd();
  else if (!strcasecmp(cmd, "ZERO"))  { refX = encX.count; refTh = encTh.count;
                                        refXok = true; refThok = true;
                                        Serial.println("#OK zero (x,theta)"); }
  else if (!strcasecmp(cmd, "ZEROX")) { refX = encX.count; refXok = true;
                                        Serial.println("#OK zero x"); }
  else if (!strcasecmp(cmd, "ZEROTH")){ refTh = encTh.count; refThok = true;
                                        Serial.println("#OK zero th"); }
  else if (!strcasecmp(cmd, "SETX")  && n >= 2 && a > 0) { xpc = a;
                                        Serial.println("#OK SETX (kirim SAVE)"); showCfg(); }
  else if (!strcasecmp(cmd, "SETTH") && n >= 2 && a > 0) { thpc = a;
                                        Serial.println("#OK SETTH (kirim SAVE)"); showCfg(); }
  else if (!strcasecmp(cmd, "UMAX")  && n >= 2 && a > 0 && a <= 1.0f) { umax = a;
                                        Serial.printf("#OK UMAX %.3f\n", umax); }
  else if (!strcasecmp(cmd, "XLIM")  && n >= 2 && a > 0.02f && a <= 0.20f) { xlim = a;
                                        Serial.printf("#OK XLIM %.3f\n", xlim); }
  else if (!strcasecmp(cmd, "FS")    && n >= 2 && a >= 100 && a <= 1000) { fs = a;
                                        Serial.printf("#OK FS %.0f\n", fs); }
  else if (!strcasecmp(cmd, "DIR")   && n >= 2 && (a == 1.0f || a == -1.0f)) {
                                        dirSign = (a > 0) ? 1 : -1;
                                        Serial.printf("#OK DIR %d (kirim SAVE)\n", dirSign); }
  else if (!strcasecmp(cmd, "SAVE")) { savePrefs(); Serial.println("#OK saved"); }
  else if (!strcasecmp(cmd, "DEFAULTS")) { loadDefaults(); savePrefs();
                                        Serial.println("#OK defaults"); showCfg(); }
  else if (!strcasecmp(cmd, "JOG") && n >= 2) {
    uint32_t ms = (n >= 3 && b > 0) ? (uint32_t)b : 300;
    jogTest(a, ms);
  }
  else if (!strcasecmp(cmd, "REL") && n >= 2 && a > 0) {
    RunCfg cfg = { T_REL, 0.0f, 0.0f, 0.0f, W_DOUBLET, a, (n >= 3) ? (int)b : 3 };
    if (cfg.dur < 0.3f || cfg.dur > 15.0f) { Serial.println("#ERR durasi REL 0.3..15 s"); return; }
    runTest(cfg);
  }
  else if (!strcasecmp(cmd, "STEP") && n >= 3) {
    float duty = a;
    float stepS = b / 1000.0f;
    float dur = (n >= 4 && c > 0) ? c : (PRE_ROLL + stepS + 1.0f);
    int cd = (n >= 5) ? (int)d : 1;
    if (fabsf(duty) < 0.02f || fabsf(duty) > 1.0f) { Serial.println("#ERR |duty| 0.02..1.0"); return; }
    if (b < 20 || b > 500) { Serial.println("#ERR ms 20..500"); return; }
    if (dur < PRE_ROLL + stepS + 0.2f) dur = PRE_ROLL + stepS + 0.2f;
    if (dur > 15.0f) dur = 15.0f;
    RunCfg cfg = { T_STEP, duty, stepS, 0.0f, W_DOUBLET, dur, cd };
    runTest(cfg);
  }
  else if (!strcasecmp(cmd, "FORCE") && n >= 4) {
    float duty = a, freq = b, dur = c;
    int wave = (n >= 5) ? (int)d : W_DOUBLET;
    int cd   = (n >= 6) ? (int)e : 1;
    if (fabsf(duty) < 0.02f || fabsf(duty) > 1.0f) { Serial.println("#ERR |duty| 0.02..1.0"); return; }
    if (freq < 0.2f || freq > 5.0f) { Serial.println("#ERR freq 0.2..5 Hz"); return; }
    if (dur < 0.5f || dur > 15.0f) { Serial.println("#ERR durasi FORCE 0.5..15 s"); return; }
    if (wave < 0 || wave > 2) { Serial.println("#ERR gelombang 0/1/2"); return; }
    RunCfg cfg = { T_FORCE, duty, 0.0f, freq, wave, dur, cd };
    runTest(cfg);
  }
  else if (!strcasecmp(cmd, "STOP") || !strcasecmp(cmd, "X")) {
    setMotor(0.0f);
    Serial.println("#OK stop");
  }
  else if (!strcasecmp(cmd, "MON")) {
    for (int k = 0; k < 50; k++) {
      posCmd();
      delay(100);
      if (Serial.available()) { Serial.read(); break; }
    }
  }
  else {
    Serial.printf("#ERR perintah tidak dikenal: %s\n", cmd);
  }
}

// ======================= SETUP / LOOP =======================
void setup() {
  Serial.begin(SERIAL_BAUD);
  delay(300);

  pinMode(PIN_LED, OUTPUT);
  digitalWrite(PIN_LED, LOW);

  loadPrefs();
  initMotor();
  initEnc(encX);
  initEnc(encTh);

  if (!allocBuffers())
    Serial.println("#ERR alokasi buffer gagal; kurangi NMAX_REQ");

  Serial.printf("#INFO ESP32 open-loop %s siap. Ketik HELP.\n", FW_VERSION);
  Serial.println("#INFO Homing manual, lalu ZERO saat pendulum menggantung.");
  showCfg();
}

void loop() {
  static String line;
  while (Serial.available()) {
    char c = (char)Serial.read();
    if (c == '\n' || c == '\r') {
      if (line.length() > 0) { handleLine(line); line = ""; }
    } else if (line.length() < 96) {
      line += c;
    }
  }
  delay(2);
}
