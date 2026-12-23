# Pengukuran Kit Pendulum — ESP32 + MATLAB

Program pengambilan data untuk uji **T0–T11** pada
`Protokol_Pengukuran_dan_Percobaan_Parameter_Model_Pendulum_rev2.1.docx`
(revisi 2.1: T11 menjadi uji lepas, T12 dicabut; dokumen ini menggantikan alur
"Langkah B/C" pada README versi sebelumnya).

| File | Fungsi |
|---|---|
| `esp32_pengukuran_pendulum/esp32_pengukuran_pendulum.ino` | Firmware ESP32 v3.0: encoder x4, PWM motor, perintah terminal, perekaman ke RAM lalu kirim CSV, ringkasan per mode, Vsense runtime. |
| `pend_log.m` | Skrip MATLAB: menu T0–T11, kirim perintah, terima data, simpan `.mat` + `.csv` + `meta/*.meta.txt`, plot. |
| `README.md` | Protokol komunikasi dan petunjuk singkat (dokumen ini). |

Semua percobaan dijalankan **satu per satu** dari menu MATLAB. Firmware tidak
menjalankan urutan otomatis; ia hanya mengeksekusi perintah yang dikirim.

**Versi.** Firmware v3.0 dan `pend_log.m` rev2.1 harus dipakai bersama. Firmware
tidak berubah dari rev2; host memeriksa `ver=` pada `#CFG`; firmware lama tidak
mendukung `VS`, `VSRATIO`, argumen `win_ms` pada `VSWEEP`, dan ringkasan `#SUM`
yang baru. Dukungan Vsense tetap ada di firmware tetapi **tidak dipakai**
protokol rev2.1 (T12 dicabut karena pembagi tegangan ke GPIO 34 tidak terpasang).

---

## 1. Perangkat dan wiring

Firmware memakai pin default berikut. **Cocokkan dengan wiring kit Anda
sebelum upload.**

| Sinyal | Pin ESP32 | Catatan |
|---|---|---|
| Encoder cart A / B | 32 / 33 | Quadrature x4, pull-up internal |
| Encoder pendulum A / B | 25 / 26 | Quadrature x4, pull-up internal |
| Driver motor IN1 / IN2 | 18 / 21 | Mode dua-PWM (`DRIVER_MODE 0`) |
| Driver ENA / ENB | — | Jumper HIGH bila PWM diberikan ke IN1/IN2 |
| Suplai driver | 12 V | GND driver dan GND ESP32 harus disambung |
| Motor | OUT1 / OUT2 L298N | Arah dapat dibalik lewat `MOTOR_DIR` atau tukar kabel |

Peringatan hardware:

- **Encoder 5 V jangan langsung ke ESP32.** ESP32 tidak 5 V-tolerant. Pakai
  level shifter atau pembagi tegangan, kecuali encoder memang open-collector
  yang ditarik ke 3,3 V.
- L298N memakai logika 5 V. Sinyal 3,3 V dari ESP32 umumnya masih terbaca,
  tetapi bila ragu gunakan level shifter.
- L298N memiliki drop tegangan sekitar 1,4–3 V. Ini masuk ke `ku` sebagai
  offset/deadzone; ukur deadzone (menu 8 = T2) sebelum memilih amplitudo.
- Gunakan bumper di kedua ujung rel dan mulai setiap tes dari tengah rel.

---

## 2. Arduino IDE

1. Board: **ESP32 Dev Module** (ESP32 Arduino core 2.x atau 3.x).
2. Buka `esp32_pengukuran_pendulum.ino`, pilih port, upload.
3. Buka Serial Monitor dengan baud **115200**, lalu ketik `HELP`.
4. Tutup Serial Monitor sebelum menjalankan MATLAB (port serial eksklusif).

Default yang dipakai firmware:

| Besaran | Nilai | Asal |
|---|---|---|
| `xpc` | `4.1666667e-5` m/count | 600 ppr ×4 = 2400 count/rev; pulley 20T HTD 5M = 100 mm/rev |
| `thpc` | `1.5707963e-3` rad/count | 1000 ppr ×4 = 4000 count/rev |
| `fs` | 500 Hz | dapat diubah dengan `FS <Hz>` |
| `xlim` | 0,20 m | auto-stop |
| `umax` | 1,0 duty | batas perintah |
| `nmax` | 18 000 sampel | 36 s @ 500 Hz |

`CALX`/`CALTH` menimpa nilai default dan disimpan di Preferences. `DEFAULTS`
mengembalikan nilai default kit di atas.

---

## 3. Perintah serial

Semua perintah diakhiri Enter dan dijawab dengan penanda `#...` sehingga host
dapat memeriksanya. Satuan: duty `u` bertanda `[-1, +1]` (bukan volt), sudut
`θ` dalam rad dari vertikal bawah, posisi `x` dalam meter dari titik `ZERO`.

| Perintah | Arti |
|---|---|
| `HELP`, `SHOW`, `POS` | bantuan, konfigurasi/referensi, posisi sekarang |
| `ZERO`, `ZEROX`, `ZEROTH` | set referensi x dan/atau θ di posisi sekarang |
| `MON` | monitor 10 Hz sampai ada karakter masuk |
| `DEFAULTS` | kembalikan skala bawaan (menghapus kalibrasi) |
| `SETX`, `SETTH`, `VSUP`, `UMAX`, `XLIM`, `FS` | set skala, tegangan, batas duty/posisi, laju sampling |
| `VS <0\|1>`, `VSRATIO <r>` | aktifkan kolom ke-5 (tegangan suplai) dan set rasio pembagi; tidak dipakai protokol rev2.1 (T12 dicabut) |
| `CALX1` / `CALX2 <m>` | kalibrasi posisi: titik A, geser `d` meter, kalibrasi |
| `CALTH1` / `CALTH2 <deg>` | kalibrasi sudut: titik A, putar `d` derajat, kalibrasi |
| `REC <detik> [countdown]` | motor mati, rekam x dan θ (T8, T10, T11) |
| `SQ`, `PRBS`, `PULSE` | uji lama (gelombang persegi, PRBS, cek tanda) |
| `DZ <±1> <duty_max> <duty/s>` | duty minimum saat cart mulai bergerak (offset b) |
| `RUN <duty> <detik>` | duty konstan (T6) |
| `RAMP <±1> <duty_max> <duty/s>` | duty naik perlahan (T2) |
| `PULSES <duty> <ton_ms> <toff_ms> <detik>` | deret pulsa pendek (T7) |
| `PDM <q> <f> <detik>` | pulsa amplitudo penuh dengan fraksi aktif \|q\| (T7) |
| `COAST <duty> <ton_ms> <detik>` | satu pulsa lalu motor terbuka (T4) |
| `BRAKE <duty> <ton_ms> <detik>` | satu pulsa lalu motor dihubung-singkat (T5) |
| `HOLD <u_awal> <t1> <u_tahan> <detik>` | breakaway lalu duty tahan (T3) |
| `VSWEEP <v> <detik> [bias] [kp] [ki] [win_ms]` | kecepatan tetap dengan PI (T1); `win_ms` default 20, pakai 40 untuk 0,02–0,03 m/s |
| `X` / `STOP` | hentikan percobaan yang berjalan |

Penanda keluaran: `#VER` (versi saat boot), `#CFG`, `#REF`, `#POS`, `#SUM`
(ringkasan per mode), `#DZ`, `#VSUP`, `#BEGIN ... #END` (blok data CSV), `#ERR`.

Kolom data: `i, u*1000, count_x, count_theta[, mV_suplai]`. Tidak ada kolom
waktu; waktu = `i/fs`. Batas memori 18 000 sampel (36 s @500 Hz, 18 s @1000 Hz).

---

## 4. MATLAB — peta menu ke uji protokol

Buka `pend_log.m`, tekan **Run**, hubungkan serial (menu 1). Parameter sesi
(massa, geometri, `S`, `ku`, `b`) disimpan di `data/sesi.mat` dan dipakai
sebagai nilai awal pada menu berikutnya.

| Menu | Uji | Perintah yang dikirim | Catatan |
|---|---|---|---|
| 3 | ZERO | `ZERO` | setiap kali posisi awal berubah |
| 4, 5 | C1, C2 | `CALX*`, `CALTH*` | skala 0,200 m dan 90° |
| 6 | T0 | — (POS/ZERO) | M, m, L, l, r, S; menghitung XLIM |
| 7 | T1 | `VSWEEP ...` | v = 0,02–0,08 m/s, dua arah |
| 8 | T2 | `DZ`, `RAMP ... 0.05` | b dari DZ, Fs = ku(u_b − b) |
| 9 | T3 | `HOLD 0.80 0.15 ...` | u_sustain, Fk |
| 10, 11 | T4, T5 | `COAST`, `BRAKE` | ton 120–500 ms, fit x(t) tertutup |
| 12 | T6 | `RUN <duty> 0.5` | regresi a(0) vs duty → ku |
| 13 | T7 | `PULSES`, `PDM`, `RUN` | q ≥ 0,75 agar rasio terdefinisi |
| 14 | T8 | `REC 30 3` | 10/25/40/60°, tiga tahap fit |
| 15 | T9 | POS | bisection sudut macet statik |
| 16 | T10 | `REC 0.6 3` | λ → Δ, Mp (batas atas) |
| 17 | T11 | `REC 5 3` | uji lepas dari θ₀ = 0,20 rad, motor mati |
| 18 | T11v | `REC 5 3` | uji lepas sesi validasi (data disisihkan) |
| 19 | — | — | lihat/ubah parameter sesi |
| 22 | uji lama | `SQ`, `PRBS`, `PULSE`, `DZ`, dll. | sudah digantikan menu 6–18 |

Setiap run disimpan sebagai `data/YYYYMMDD_HHMMSS_FFF_<tag>.mat` dan `.csv`,
plus `data/meta/<base>.meta.txt` berisi perintah, konfigurasi, `overruns`,
`aborted`, ringkasan `#SUM`, dan SHA-256 berkas CSV.

Aturan XLIM dihitung dari langkah bersih `S` (T0): satu arah dari ujung rel
`S − 0,02`, dua arah dari tengah `S/2 − 0,02`. Rel kit 0,275 m ujung-ke-ujung,
jadi `S` biasanya 0,22–0,25 m; nilai 0,25 m hanya sah bila `S ≥ 0,27 m`.

---

## 5. Urutan yang disarankan

Mengikuti protokol Bagian 12:

1. **Sesi A — pendulum dilepas/diklem.** C1–C7, T0 (menu 6), T2 (8), T3 (9),
   T4 (10), T5 (11), T6 (12), T1 (7), T7 (13).
2. **Sesi B — pendulum terpasang.** T8 (14), T9 (15), T10 (16), T11 (17), lalu
   ulangi T4 dan T11 (18) pada hari berbeda sebagai data validasi.
3. **Analisis.** Fit *grey-box*, validasi FIT, dan tanda tangan fisis dilakukan
   di skrip analisis terpisah; `pend_log.m` hanya mencetak metrik ringkas.

Antara run pada duty 1,0 beri jeda 30 s (T5: rekaman 2,0 s). Setelah selesai,
kirim `X`, matikan suplai, dan kembalikan `UMAX` serta `XLIM` ke nilai aman.

---

## 6. Batasan dan status pengujian

- Firmware v3.0 **sudah dikompilasi** untuk `esp32:esp32:esp32` (core 2.0.15)
  dengan arduino-cli: flash 336 505 byte (25%), global variable 22 696 byte
  (6%), sisa 304 984 byte untuk heap. Belum diunggah/diuji di hardware.
- `pend_log.m` **lolos `checkcode` MATLAB R2024b** tanpa error sintaks (hanya
  saran gaya `datestr`/`now`) dan inisialisasinya sudah dijalankan tanpa
  perangkat (menu tampil benar; `input` memerlukan jendela MATLAB interaktif).
  Belum dijalankan dengan perangkat serial: T11 (uji lepas) belum pernah
  dijalankan pada kit, sehingga ambang 0,15–0,25 rad dan pergeseran cart
  0,05 m adalah perkiraan dari geometri, bukan hasil ukur.
- Buffer rekaman: 4 kolom = 180 000 byte (18 000 sampel); dengan `VS 1`
  bertambah 36 000 byte (kolom tegangan `int16`). Bila alokasi gagal, firmware
  menurunkan `nmax` per 1000 sampel dan melaporkannya di `#CFG`. `VS 1` tidak
  dipakai protokol rev2.1.
- `attachInterruptArg` memerlukan ESP32 core 2.x/3.x. Untuk core 1.x, ganti
  dengan `attachInterrupt`.
- Pada 500 Hz, buffer 18 000 sampel cukup untuk 36 s. Bila `FS 1000`, durasi
  maksimum menjadi 18 s.
- Bila encoder berada di poros motor sebelum gearbox, `CALX` tetap benar
  karena diukur dari perpindahan cart; jangan memakai cek silang
  `2πr/count per rev` tanpa memperhitungkan rasio gear.
- Firmware bukan sistem keselamatan tersertifikasi. Gunakan saklar daya
  fisik/emergency stop; jangan mengandalkan perangkat lunak saja.
