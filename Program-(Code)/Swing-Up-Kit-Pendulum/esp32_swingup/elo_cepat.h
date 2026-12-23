/*
  elo_cepat.h â€” parameter observer ELO varian "cepat".

  Pasangan MATLAB host:
    Matlab/swingup/sw_elo_cepat.m  parameter desain (qscale, qacc, kgain)
    Matlab/swingup/sw_elo_design.m yang menghitung L dari parameter itu
  Berkas ini memuat HASIL desain untuk ESP32: gain L 6 desimal. Kecocokan
  angka di kedua sisi diperiksa sw_cek_elo_fw.m di Matlab/swingup/.

  Cara memilih varian:
    - saat berjalan, tanpa kompilasi ulang: perintah serial  ELO 0|1|2
      (0 = baku, 1 = cepat, 2 = halus); pilihan ikut tersimpan dengan SAVE
    - bawaan saat boot: ELO_VARIAN di esp32_swingup.ino, atau saat kompilasi:
      arduino-cli compile --fqbn esp32:esp32:esp32 \
        --build-property "compiler.cpp.extra_flags=-DELO_VARIAN=1" "<folder sketch>"

  Struktur observer sama untuk semua varian (swingup_core.cpp, langkah 6):
    zhat(k+1) = f_d(zhat(k), u(k)) + L*(y(k) - C*zhat(k))
  Varian hanya mengubah L.

  Desain cepat
    Q = 5*diag([0 0 (1*Ts)^2 (3*Ts)^2]), R = diag(xpc^2/12, thpc^2/12)
    L = 1,70 * L_Riccati          (kgain menggeser titik kerja; lihat catatan
                                   di sw_elo_design.m mengapa perlu)
    rho(Ad - L*C) = 0,767 di tegak; 0,758..0,767 untuk phi 0..180 deg
    lantai derau kuantisasi: xdot 5,2 mm/s, phidot 24,1 mrad/s
    waktu konvergensi galat T5 = 22 ms, T2 = 34 ms (baku 40 / 42 ms)
    kaskade tertutup 9/9 kondisi awal, termasuk uji gesek plant +20%
  Harga: duty fase balance 1,4x lebih kasar; titik yang lebih cepat lagi
  (qscale 10, kgain 2,0) hanya 5/9 tangkap karena derau masuk ke LQR.
*/
#ifndef ELO_CEPAT_H
#define ELO_CEPAT_H

// Isi dibungkus namespace supaya esp32_swingup.ino dapat memuat ketiga varian
// sekaligus (perintah serial "ELO 0|1|2") tanpa bentrok nama.
namespace elo_cepat {

static const char  ELO_NAMA[]   = "cepat";
static const float ELO_QSCALE   = 5.00f;
static const float ELO_KGAIN    = 1.70f;

// L (baris = [x; phi; xdot; phidot], kolom = [x_meas; phi_meas])
static const float ELO_L[4][2] = {
  {  1.212197f, -0.000011f},
  { -0.015530f,  0.496656f},
  {335.320495f,  0.003387f},
  {-14.632320f, 42.483160f},
};

}  // namespace elo_cepat

#endif  // ELO_CEPAT_H
