# Swing-Up Kit Pendulum — firmware ESP32 dan host MATLAB

Kendali lengkap untuk Kit 2 (pendulum-cart) pada ESP32: swing-up energi,
handover ke LQR, dan observer ELO, salinan dari rancangan di `Matlab/swingup/`.
Dua varian syarat trigger dan suku viskos feedforward dapat dipilih saat
berjalan, tanpa kompilasi ulang. Varian observer ELO (baku, cepat, halus) juga
dapat dipilih saat berjalan lewat perintah `ELO`; setiap varian punya
berkasnya sendiri, satu di firmware dan satu di host MATLAB.

| Berkas | Isi |
|---|---|
| `esp32_swingup/esp32_swingup.ino` | Perangkat keras, encoder, motor, loop 2 ms, protokol serial, telemetri |
| `esp32_swingup/swingup_core.h/.cpp` | Inti kendali: model acuan + pelacak, feedforward, ELO, LQR, trigger |
| `esp32_swingup/elo_baku.h`, `elo_cepat.h`, `elo_halus.h` | Gain observer ELO per varian; pasangannya `Matlab/swingup/sw_elo_<nama>.m` |
| `sw_fw_host.m` | Host serial: perintah, rekam telemetri, gambar, simpan |
| `data/` | Rekaman telemetri (`fw_<nama>.mat`) |

Verifikasi rancangan (bukan kode yang dijalankan di kit) tetap di
`Matlab/swingup/`: `fw_mirror.m` adalah salinan algoritme yang sama dalam
MATLAB, dan `sw_fw_verifikasi.m` membandingkannya dengan simulator rujukan.

## 1. Perangkat keras yang diasumsikan

Pin mengikuti `Program-(Code)/Pengukuran-Kit-Pendulum`; cocokkan dengan wiring
sebelum menyalakan motor.

| Sinyal | Pin | Catatan |
|---|---|---|
| Encoder cart A / B | 32 / 33 | kuadratur x4, pull-up internal |
| Encoder pendulum A / B | 25 / 26 | kuadratur x4, pull-up internal |
| Driver EN (PWM) | 18 | `DRIVER_MODE 2` (L298N) |
| Driver IN1 / IN2 | 19 / 21 | arah |
| Serial | USB | 115200 baud 8N1 |

- Skala bawaan: cart 600 ppr x4 dengan pulley 20T 5M → `xpc = 4,1667e-5 m/count`;
  pendulum 1000 ppr x4 → `thpc = 1,5708e-3 rad/count`. Keduanya dapat diubah
  dengan `SETX`/`SETTH` dan disimpan di flash.
- `MOTOR_DIR` (bawaan `1`): ubah ke `-1` bila arah motor terbalik.
- PWM 5 kHz, 12 bit. `DRIVER_MODE` 0 = dua PWM, 1 = PWM+DIR, 2 = L298N.
- Sudut: `theta = 0` saat pendulum menggantung, `phi = theta - pi`.

## 2. Membangun dan mengunggah

Arduino IDE: papan **ESP32 Dev Module**, kecepatan CPU 240 MHz, upload 921600.

Atau `arduino-cli` (core 2.0.15 yang terpasang di mesin ini):

```
arduino-cli compile --fqbn esp32:esp32:esp32 "Program-(Code)/Swing-Up-Kit-Pendulum/esp32_swingup"
arduino-cli upload  --fqbn esp32:esp32:esp32 -p COM5 "Program-(Code)/Swing-Up-Kit-Pendulum/esp32_swingup"
```

Hasil kompilasi terakhir: 328 kB flash (25%), 22,7 kB RAM statis (6%).
Ketiga varian ELO ikut dikompilasi sekaligus, jadi ukurannya sama untuk
`ELO_VARIAN` 0/1/2: tiga matriks gain hanya menambah ~0,5 kB flash dan tidak
menambah RAM.

Varian observer ELO dapat diganti kapan saja, tanpa unggah ulang firmware:

| Perintah | Arti |
|---|---|
| `ELO 0` | baku — nilai dokumen (bawaan saat boot) |
| `ELO 1` | cepat — galat estimasi paling cepat redam (T5 22 ms) |
| `ELO 2` | halus — derau terkecil dengan T5 54 ms (< 60 ms) |

Perintah ditolak bila kendali sedang berjalan (`ARM`/`RUN`), langsung berlaku
setelah itu, dan pilihannya ikut tersimpan dengan `SAVE`. Dari MATLAB host:
`sw_fw_host('cmd', 'ELO 2')`. Varian yang aktif selalu tercetak sebagai baris
`#ELO varian=... qscale=... kgain=... L31=... L42=...`.

### 2.1 Estimator: beda hingga atau ELO

Firmware menyediakan dua estimator, dipilih dengan `EST 0|1` (tersimpan dengan
`SAVE`, bawaan `EST 0`):

| Perintah | Estimator | Lag fase | Derau kecepatan |
|---|---|---|---|
| `EST 0` | beda hingga 5 sampel simetris + prediksi model 2 langkah | 0,00° (semua frekuensi) | ≈ 5,7 mm/s RMS pada kuantisasi 41,7 µm |
| `EST 1` | ELO (galat fase −0,8°/Hz, mis. −7,9° pada 10 Hz) | halus, tetapi bergantung model |

Dari MATLAB host: `sw_fw_host('est', 0)` atau lewat opsi `arm`:

```matlab
R = sw_fw_host('arm', 12, struct('est',0,'tdec',5));
```

Balasan selalu memuat baris `#EST est=... (...)` dan `#CFG ... est=...`.

Nilai bawaan saat boot diatur `ELO_VARIAN` di `esp32_swingup.ino` (0/1/2;
nilai lain ditolak dengan `#error`) dan dapat ditimpa saat kompilasi:

```
arduino-cli compile --fqbn esp32:esp32:esp32 --build-property "compiler.cpp.extra_flags=-DELO_VARIAN=2" "Program-(Code)/Swing-Up-Kit-Pendulum/esp32_swingup"
```

Angka `ELO_L` di ketiga berkas header adalah hasil
`Matlab/swingup/sw_elo_<nama>.m` lewat `sw_elo_design.m`, dan
`sw_cek_elo_fw.m` memeriksa kecocokannya — jalankan setiap kali desain
diubah, sebelum mengompilasi.

## 3. Protokol serial

Perintah berupa baris teks diakhiri `\n`; balasan selalu dimulai `#`.

| Perintah | Arti |
|---|---|
| `HELP`, `SHOW`, `POS`, `MON` | bantuan, konfigurasi, posisi, monitor 5 Hz (sembarang tombol berhenti) |
| `ZERO`, `ZEROX`, `ZEROTH` | set referensi encoder (cart tengah, pendulum menggantung) |
| `SETX <m/count>`, `SETTH <rad/count>` | kalibrasi skala encoder |
| `XLIM <m>`, `UMAX <duty>`, `VSUP <V>` | batas |x|, saturasi duty, tegangan suplai (diagnostik) |
| `TRIG 0\|1` | **0** = tiga syarat bagian 6.1 saja (varian terbaru); **1** = ditambah kotak cart 30 mm / 0,15 m/s (varian lama) |
| `VISC 0\|1` | suku viskos feedforward `(beq/ku)*xdot` mati / hidup |
| `KICK 0\|1` | pulsa kick 0,35 duty selama 30 ms saat start |
| `ELO 0\|1\|2` | varian observer ELO: 0 baku, 1 cepat, 2 halus; langsung berlaku dan ikut tersimpan dengan `SAVE` |
| `EST 0\|1` | estimator: 0 = beda hingga tanpa lag (bawaan), 1 = ELO; langsung berlaku dan ikut tersimpan dengan `SAVE` |
| `TEL 0\|1`, `TDEC <n>` | telemetri on/off, desimasi (5 = 100 Hz, 1 = 500 Hz — hanya muat pada 460800) |
| `SET <nama> <nilai>` | `ke, ki, apump, xref, kp, kd, ffsharp, tramp, tkick, ukick` (hanya saat berhenti) |
| `ARM [detik]` / `RUN [detik]` | mulai kendali setelah countdown (bawaan 3 s) |
| `JOG <duty> <ms>` | duty tetap sesaat tanpa kendali (≤ 0,95 duty, ≤ 2000 ms), untuk menguji tanda motor vs encoder. Kit ini butuh \|duty\| > ~0,70 untuk lepas dari gesekan statis (`Fs/ku`), dan `JOG` tetap dibatasi `UMAX`. Firmware juga mengukur kecepatan lepas, jarak luncur, dan `Fk_est` lalu mencetaknya sebagai `#JOGD` |
| `STOP` / `X` | hentikan, motor 0 |
| `SAVE` / `LOAD` | simpan / muat kalibrasi dan setelan ke flash |

Balasan: `#OK ...` berhasil, `#ERR ...` gagal, `#WARN ...` dihentikan karena
batas keselamatan, `#CFG/#GAIN/#ELO/#REF/#RUN/#POS` berisi keadaan.

### Telemetri biner

Satu kerangka 40 bita, dikirim tiap `TDEC` langkah (bawaan 100 Hz):

| Offset | Tipe | Isi |
|---|---|---|
| 0–1 | `uint8` | `0xA5 0x5A` |
| 2 | `uint8` | nomor urut |
| 3 | `uint8` | flag: bit0 handover, bit3 tepi trigger, bit4 armed |
| 4 | `uint8` | mode: 0 diam, 1 kick, 2 swing-up, 3 balance |
| 5 | `uint8` | cadangan |
| 6–37 | 8 × `float32` LE | `xm, phim, xhat, phihat, xdot_hat, phidot_hat, u, dE` |
| 38–39 | `uint16` LE | CRC16-CCITT (polinom 0x1021, init 0xFFFF) atas bita 0–37 |

Penguraian di MATLAB ada di `sw_fw_host.m` (fungsi `extractFrames`).

### Host MATLAB

Jalankan dari folder ini (atau tambahkan folder ini ke path):

```matlab
sw_fw_host('open','COM5');                 % 115200 baud (bawaan)
sw_fw_host('cmd','ZERO');                  % cart tengah, pendulum menggantung
R = sw_fw_host('arm', 12, struct('trigCart',false,'visc',true));
sw_fw_host('plot', R);
sw_fw_host('save', R, 'trig0_visc1');      % -> data/fw_trig0_visc1.mat
sw_fw_host('close');
```

Aksi lain: `status`, `stop`, `cmd`, `selftest` (menguji parser telemetri tanpa
perangkat keras). Rekaman disimpan di `data/`.

`arm` mengirim `STOP`, `TRIG`, `VISC`, `KICK`, `TDEC`, `TEL 0`, lalu `ARM n` dan
**menunggu baris `#OK armed`** sebelum mulai merekam — bukan jeda tetap. Dengan
begitu run yang berhenti cepat (misalnya kena `XLIM`) tetap terekam sejak tick
pertama. Telemetri baru dinyalakan (`TEL 1`) setelah loop berjalan, jadi tidak
ada frame yang terbuang selama countdown. Di akhir, host mencetak semua baris
`#` yang sempat lewat (termasuk `#WARN` sebab berhenti), baris `#RUN` terakhir
(`tick`, `overrun`, `drop`), dan menyimpannya di `R.log`.

## 4. Hubungan dengan laporan

| Setelan firmware | Setelan MATLAB | Hasil (9 kondisi awal) |
|---|---|---|
| `TRIG 0`, `VISC 1` | `cfg.trigCart=false`, `cfg.ffBeq=1` | 9/9 trigger, 9/9 tangkap, t 3,14 s |
| `TRIG 0`, `VISC 0` | `ffBeq=0` | 9/9, 9/9 |
| `TRIG 1`, `VISC 1` | `trigCart=true`, `ffBeq=1` | 9/9, 9/9, t 5,39 s |
| `TRIG 1`, `VISC 0` | `trigCart=true`, `ffBeq=0` | 9/9, 9/9 |

Verifikasi salinan algoritme (di `Matlab/swingup/`): `sw_fw_verifikasi.m`
menjalankan `fw_mirror` (double dan single) di samping `sw_sim_core.m`.
Hasilnya: salinan double sama dengan rujukan sampai galat pembulatan (3×10⁻⁶ duty pada 20 ms pertama, lalu
menyimpang karena fase pompa memang peka), dan keempat konfigurasi memberi
keluaran yang sama persis (9/9 trigger, 9/9 tangkap) baik pada double maupun
float32. Selisih waktu handover pada float32: median 2–12 ms, maksimum 88 ms.

Varian observer ELO memakai jalur yang sama, satu berkas per varian:
`Matlab/swingup/sw_elo_<nama>.m` (parameter) → `sw_elo_design.m` (gain L) →
`esp32_swingup/elo_<nama>.h` (angka untuk ESP32), dan `sw_cek_elo_fw.m`
memastikan ketiganya masih cocok. Hasil simulasi ketiga varian ada di
`sw_banding_elo.m`: 9/9 trigger dan 9/9 tangkap untuk ketiganya, dengan
perbedaan di waktu konvergensi galat (22 / 40 / 54 ms) dan kekasaran duty
fase balance (0,120 / 0,086 / 0,021 per sampel).

## 5. Keselamatan

- Motor 0 saat boot, saat tidak `ARM`, setelah `STOP`, dan saat `|x| > XLIM`
  (bawaan 0,100 m) — tidak ada penahan mekanis.
- Setelah handover, `|phi| > 1,20 rad` selama 250 ms menghentikan motor.
- Loop kendali berjalan di core 1 dengan jadwal absolut `esp_timer`; telemetri
  dikirim task terpisah di core 0 melalui queue, sehingga pengiriman tidak
  menggeser periode sampling. Jumlah overrun dan frame yang dibuang dilaporkan
  pada `#RUN`.
- Firmware bukan sistem keselamatan bersertifikat: sediakan tombol daya motor
  dan mulai setiap uji dengan `UMAX` rendah serta cart di tengah rel.

## 6. Checklist bench pertama

1. Tanpa motor tersambung: nyalakan, cek `#CFG` dan `#ELO` (varian observer
   yang terunggah), pastikan `#REF ... ok=0`.
2. Putar tiap encoder dengan tangan, `MON` harus bergerak halus dan tandanya
   sesuai (cart +x ke kanan, pendulum `phi` naik ke arah tegak).
3. `ZERO` pada posisi cart tengah dan pendulum menggantung; periksa `#POS`
   (`phi` ≈ ±3,14 rad).
4. Uji polaritas motor–encoder: `UMAX 1.0` (JOG dibatasi `UMAX`), cart di tengah,
   lalu `JOG 0.8 300` dan `JOG -0.8 300`. `#POS jog dx=...` harus **searah**
   dengan tanda duty; kalau berlawanan, balik `MOTOR_DIR` lalu unggah ulang.
   Duty di bawah ~0,70 wajar tidak menggerakkan cart: gesekan statisnya
   `Fs/ku` = 0,70, jauh di atas breakaway model kinetik `Fk/ku` = 0,39.
5. `UMAX 1.0`, cart di tengah, pendulum di bawah: `ARM 3` dengan `TRIG 0`,
   durasi rekam ≥ 10 s. Dari menggantung **tepat** (φ = ±180°, φ̇ = 0) trigger
   baru tercapai sekitar 5,3 s; dengan offset 5–20° sekitar 3,1 s — jadi
   melepaskan pendulum sedikit miring menghemat ±2 s.
6. Ekskursi cart yang sah dari simulasi adalah 88–95 mm, sedangkan `XLIM`
   bawaan 0,100 m: margin hanya 5–12 mm. Bila run berhenti dengan
   `#WARN berhenti: batas |x| XLIM`, naikkan `XLIM 0.12` untuk bench (rel
   selebar ±0,1375 m) atau turunkan `SET xref 0.070`, jangan menyetel gain
   lebih dulu.
7. Setelah berhasil, ulangi dengan `TRIG 1` dan `VISC 0` untuk membandingkan.

## 7. Status verifikasi

- **Dikompilasi** untuk `esp32:esp32:esp32` core 2.0.15: 328 kB flash (25%),
  22,7 kB RAM statis (6%), tanpa peringatan; ketiga varian ikut dikompilasi
  dan `ELO_VARIAN` di luar 0..2 gagal dengan `#error` (diuji).
- **Disimulasikan**: salinan MATLAB `fw_mirror.m` diuji terhadap simulator
  rujukan pada empat konfigurasi; hasilnya identik.
- **Belum diuji di perangkat keras.** Pin, skala encoder, dan polaritas motor
  masih asumsi dari firmware pengukuran kit.
