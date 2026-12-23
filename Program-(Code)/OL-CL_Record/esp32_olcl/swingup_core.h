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

  VERSI OL-CL (folder OL-CL_Record, salinan versi complete + satu tambahan):
    - Cfg.clMode memilih titik masuk percobaan closed-loop:
        clMode 0 : kick -> swing-up -> handover -> balance (perilaku lama)
        clMode 1 : TANPA kick dan TANPA swing-up. Firmware menunggu (mode 0,
                   u = 0) sampai pendulum ditegakkan manual dan |phi| masuk
                   phiThr; setelah itu masuk fase balance. Dipakai untuk
                   menguji LQR saja.

  VERSI COMPLETE (folder Swing-Up-Kit-Pendulum_complete):
    - Modulator PDM DIPINDAH ke timer perangkat keras di esp32_swingup.ino
      (carrier 0,5-8 kHz), jadi langkah (4b) di sini DIHAPUS. Duty yang
      dikembalikan step() adalah duty yang DIMINTA (hasil saturasi), dan itulah
      yang dipakai estimator: pada carrier = laju kendali nilainya sama dengan
      pulsa sesaat, pada carrier lebih tinggi nilainya sama dengan rata-rata
      pulsa satu periode (dorongan bersih). Rata-rata pulsa = duty diminta,
      sehingga model plant (F = ku*u) tetap berlaku.
    - Gesekan cart dua suku: Ff = (Fk + (Fs-Fk)*exp(-(v/vs2)^2))*tanh(v/vs)
      bila P.vs2 > 0; bila P.vs2 = 0 rumusnya kembali satu suku Fk*tanh(v/vs).
      Rumus yang sama dipakai deriv() (model estimator), feedforward fase
      balance, dan Matlab/bandingkan_plant/plant_maju.m.

  Urutan satu langkah (Ts = 2 ms) HARUS sama dengan simulator:
    1. hitung Ep, dE dari state estimasi
    2. tentukan mode (kick / swing-up / balance) dan u_fb
    3. tambahkan feedforward gesek (Coulomb dua suku + viskos bila aktif)
    4. saturasi -> duty yang DIMINTA (modulator di luar berkas ini)
    5. evaluasi syarat handover pada estimasi (dua sampel berurutan)
    6. majukan observer (RK4 dengan duty yang diminta, lalu L)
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
  float vs2;                  // skala Stribeck [m/s]; 0 = gesek satu suku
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
  uint8_t pdmMode; // realisasi duty: 0 = PWM, 1 = PDM fase balance, 2 = PDM penuh
  // Titik masuk closed-loop: 0 = kick + swing-up + balance (bawaan),
  // 1 = balance saja (pendulum ditegakkan manual; kick dan swing-up dilewati).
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

}  // namespace sw

#endif  // SWINGUP_CORE_H
