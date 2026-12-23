/*
  swingup_core.h — inti kendali swing-up + ELO, tanpa ketergantungan Arduino.

  Dipakai oleh esp32_swingup.ino (target ESP32) dan, lewat salinan MATLAB
  fw_mirror.m, untuk memverifikasi bahwa urutan perhitungan di firmware sama
  dengan simulator rujukan Matlab/swingup/sw_sim_core.m.

  Konvensi (sama dengan laporan):
    theta : sudut dari vertikal BAWAH, theta = 0 menggantung
    phi   : simpangan dari TEGAK, phi = theta - pi
    z     : [x; phi; xdot; phidot]
    u     : duty -1..1, gaya aktuator F = ku*u

  VERSI PDM (folder Swing-Up-Kit-Pendulum_PDM): langkah (4b) ditambahkan.
  Duty yang dikirim ke motor TIDAK lagi kontinu, melainkan selalu +-P.uMax;
  besarnya gaya diatur oleh fraksi waktu di tiap arah (sigma-delta orde-1,
  modulator pdm). Rata-rata lokalnya tetap sama dengan duty hasil (4),
  sehingga model plant (F = ku*u) dan feedforward gesek yang sudah ada tetap
  berlaku. Dapat dimatikan saat berjalan dengan perintah PDM 0.

  Urutan satu langkah (Ts = 2 ms) HARUS sama dengan simulator:
    1. hitung Ep, dE dari state estimasi
    2. tentukan mode (kick / swing-up / balance) dan u_fb
    3. tambahkan feedforward gesek (Coulomb + viskos bila aktif)
    4. saturasi
    4b. modulator PDM: u -> +-P.uMax dengan rata-rata lokal = u  (PDM 1)
    5. evaluasi syarat handover pada estimasi (dua sampel berurutan)
    6. majukan observer (RK4 dengan u yang BENAR-BENAR diterapkan, lalu L)
    7. integrasikan galat energi untuk langkah berikutnya (bila masih swing-up)
*/
#ifndef SWINGUP_CORE_H
#define SWINGUP_CORE_H

#include <stdint.h>

namespace sw {

// ---------------------------------------------------------------- parameter
struct Params {
  // plant nominal (model observer dan feedforward)
  float Mp, m, l, Jp, ml, Delta, ku, beq, Fk, Fs, vs, Bth, Tk, ws, g;
  float mgl, Estar, B3;

  // kendali swing-up (model acuan + pelacak)
  float ke, ki, aPump, wRef, zRef, xRefMax, barRef, kp, kd, uSwMax;

  // feedforward gesek cart
  float ffGain, ffSharp;      // Coulomb: ffGain*(Fk/ku)*tanh(ffSharp*u_fb)

  // start-up
  float Tramp, Tkick, uKick, IintMax;

  // syarat handover
  float dEThr, phiThr, cartBoxX, cartBoxV;

  // keselamatan dan saturasi
  float uMax, xLim, phiFall;

  // diskretisasi
  float Ts;
  int   nsub;

  // gain LQR balance dan observer ELO
  float K[4];
  float L[4][2];
};

// ---------------------------------------------------------------- setelan
struct Cfg {
  bool trigCart;   // true = syarat trigger lengkap (termasuk kotak cart)
  bool visc;       // true = suku viskos feedforward aktif (ffBeq = 1)
  bool kick;       // true = pulsa kick saat start
  uint8_t est;     // estimator: 0 = beda hingga tanpa lag (bawaan), 1 = ELO
  // Realisasi duty (versi rev, tidak ada di firmware PDM):
  //   0 = PWM kontinu (duty = u)
  //   1 = PDM hanya di fase balance (mode 3)
  //   2 = PDM di semua mode (perilaku PDM, bawaan)
  uint8_t pdmMode;
  // Jumlah pulsa sigma-delta per periode kendali (1..16).
  //   1  = SATU langkah modulator per periode 2 ms, di dalam step() langkah (4b)
  //        -> perilaku PERSIS firmware PDM yang terbukti (carrier 500 Hz).
  //   >1 = modulator dilakukan pemanggil (esp32_olcl_rev.ino) sebagai burst
  //        pdmSub pulsa dalam satu periode, jadi carrier = pdmSub * 500 Hz.
  //        Pada kasus ini step() mengembalikan duty yang DIMINTA (bukan pulsa),
  //        karena satu pulsa tidak lagi mewakili satu periode.
  uint8_t pdmSub;
  // Titik masuk closed-loop (TAMBAHAN versi rev, tidak ada di versi PDM):
  //   0 = kick -> swing-up -> handover -> balance (perilaku PDM, bawaan)
  //   1 = BALANCE SAJA: tanpa kick dan tanpa swing-up; mode 0 (u = 0) sampai
  //       |phi| <= phiThr, lalu LQR. Dipakai untuk menegakkan pendulum manual.
  uint8_t clMode;
};

// ---------------------------------------------------------------- keluaran
struct Tele {
  float x, phi, xdot, phidot;   // estimasi ELO
  float u, Ep, dE;              // duty diterapkan, energi, galat energi
  uint8_t mode;                 // 0 diam, 1 kick, 2 swing-up, 3 balance
  uint8_t flags;                // bit0 trigger, bit1 batas rel, bit2 jatuh
};

// ---------------------------------------------------------------- API
void init(const Params& p, const Cfg& c);
void setCfg(const Cfg& c);
Cfg  getCfg();
void reset();                                    // mulai percobaan baru
float step(float yx, float yth, Tele& t);        // satu periode Ts
bool  isTriggered();

// Modulator sigma-delta orde-1, SATU langkah.
//   acc += uCmd/amp;  acc >= 0 -> +amp, acc -= 1;  selain itu -amp, acc += 1
// Dipakai step() sendiri (pdmSub = 1) dan oleh pemanggil yang menjalankan
// burst beberapa pulsa per periode (pdmSub > 1). Keadaan akumulator disimpan
// di dalam modul ini supaya pembagian pulsa tetap kontinu antar periode.
void  modReset();                                // akumulator <- 0
float modStep(float uCmd, float amp);            // pulsa +-amp berikutnya

}  // namespace sw

#endif  // SWINGUP_CORE_H
