/*
  elo_halus.h â€” parameter observer ELO varian "halus".

  Pasangan MATLAB host:
    Matlab/swingup/sw_elo_halus.m  parameter desain (qscale, qacc, kgain)
    Matlab/swingup/sw_elo_design.m yang menghitung L dari parameter itu
  Berkas ini memuat HASIL desain untuk ESP32: gain L 6 desimal. Kecocokan
  angka di kedua sisi diperiksa sw_cek_elo_fw.m di Matlab/swingup/.

  Cara memilih varian:
    - saat berjalan, tanpa kompilasi ulang: perintah serial  ELO 0|1|2
      (0 = baku, 1 = cepat, 2 = halus); pilihan ikut tersimpan dengan SAVE
    - bawaan saat boot: ELO_VARIAN di esp32_swingup.ino, atau saat kompilasi:
      arduino-cli compile --fqbn esp32:esp32:esp32 \
        --build-property "compiler.cpp.extra_flags=-DELO_VARIAN=2" "<folder sketch>"

  Struktur observer sama untuk semua varian (swingup_core.cpp, langkah 6):
    zhat(k+1) = f_d(zhat(k), u(k)) + L*(y(k) - C*zhat(k))
  Varian hanya mengubah L.

  Desain halus
    Q = 0,15*diag([0 0 (1*Ts)^2 (3*Ts)^2]), R = diag(xpc^2/12, thpc^2/12)
    L = 1,30 * L_Riccati
    rho(Ad - L*C) = 0,915 di tegak; 0,903..0,915 untuk phi 0..180 deg
    lantai derau kuantisasi: xdot 0,99 mm/s, phidot 5,3 mrad/s (4,4x lebih
    kecil daripada baku)
    waktu konvergensi galat T5 = 54 ms, T2 = 100 ms (baku 40/42 ms): syarat
    T5 < 60 ms terpenuhi, sedangkan titik yang lebih halus (qscale 0,02,
    kgain 1,5) memberi T5 94 ms sehingga ditolak
    kaskade tertutup 9/9 kondisi awal, termasuk uji gesek plant +20%
  Keuntungan praktis: duty fase balance 4,1x lebih halus dan galat RMS fase
  swing 5,5 mrad/s (baku 24,6 mrad/s).
*/
#ifndef ELO_HALUS_H
#define ELO_HALUS_H

// Isi dibungkus namespace supaya esp32_swingup.ino dapat memuat ketiga varian
// sekaligus (perintah serial "ELO 0|1|2") tanpa bentrok nama.
namespace elo_halus {

static const char  ELO_NAMA[]   = "halus";
static const float ELO_QSCALE   = 0.15f;
static const float ELO_KGAIN    = 1.30f;

// L (baris = [x; phi; xdot; phidot], kolom = [x_meas; phi_meas])
static const float ELO_L[4][2] = {
  {  0.515343f, -0.000005f},
  { -0.007439f,  0.175423f},
  { 63.655842f,  0.003153f},
  { -6.078049f,  6.346657f},
};

}  // namespace elo_halus

#endif  // ELO_HALUS_H
