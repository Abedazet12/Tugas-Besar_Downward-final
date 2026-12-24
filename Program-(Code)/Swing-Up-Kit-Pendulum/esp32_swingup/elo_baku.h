/*
  elo_baku.h â€” parameter observer ELO varian "baku" (nilai dokumen).

  Pasangan MATLAB host:
    Matlab/swingup/sw_elo_baku.m   parameter desain (qscale, qacc, kgain)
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

  Desain baku
    Q = 10*diag([0 0 (1*Ts)^2 (3*Ts)^2]), R = diag(xpc^2/12, thpc^2/12)
    L = L_Riccati apa adanya (kgain = 1)
    rho(Ad - L*C) = 0,855 di tegak; 0,845..0,855 untuk phi 0..180 deg
    lantai derau kuantisasi: xdot 4,6 mm/s, phidot 22,9 mrad/s
    waktu konvergensi galat T5 = 40 ms (lihat sw_banding_elo.m)
  Ini varian yang dipakai seluruh dokumen dan hasil kompilasi yang tercatat
  di README.md. Angka L di atas berbeda â‰¤ 3,1e-5 dari versi firmware sebelum
  berkas ini dipecah per varian: angka lama dihitung dari parameter desain
  yang sudah dibulatkan, sekarang dihitung langsung oleh sw_elo_design.m dari
  sw_elo_baku.m (lihat dL pada keluaran sw_cek_elo_fw.m). Selisih itu tidak
  mengubah perilaku kendali.
*/
#ifndef ELO_BAKU_H
#define ELO_BAKU_H

// Isi dibungkus namespace supaya esp32_swingup.ino dapat memuat ketiga varian
// sekaligus (perintah serial "ELO 0|1|2") tanpa bentrok nama.
namespace elo_baku {

static const char  ELO_NAMA[]   = "baku";
static const float ELO_QSCALE   = 10.00f;
static const float ELO_KGAIN    = 1.00f;

// L (baris = [x; phi; xdot; phidot], kolom = [x_meas; phi_meas])
static const float ELO_L[4][2] = {
  {  0.776866f, -0.000006f},
  { -0.008721f,  0.337057f},
  {246.288861f,  0.001965f},
  { -9.341931f, 34.161108f},
};

}  // namespace elo_baku

#endif  // ELO_BAKU_H
