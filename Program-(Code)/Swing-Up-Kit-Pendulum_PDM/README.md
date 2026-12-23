# Swing-Up Kit Pendulum — firmware PDM

Kendali lengkap Kit 2 (pendulum-cart) pada ESP32: swing-up energi, handover ke
LQR, dan observer ELO — sama dengan `../Swing-Up-Kit-Pendulum/`, dengan **satu
perubahan perilaku**: duty motor tidak lagi kontinu (PWM), melainkan
direalisasikan sebagai **PDM (pulse-density modulation)** oleh modulator
sigma-delta orde-1 di `swingup_core.cpp` langkah (4b).

Alasannya ada di `Matlab/analisis-amplitudo-cart-balance/`: pada kit ini
`|duty|` harus melewati `u0 = Fs/ku = 0,699` untuk lepas dari gesekan statis,
sedangkan feedforward gesek hanya `(Fk/ku) = 0,394` dan LQR tidak punya aksi
integral. Akibatnya cart menempel, lalu meluncur jauh ketika duty akhirnya
melewati `u0` — ayunan cart 57–201 mm di fase balance. Dengan PDM, `|ku·u|`
selalu di atas `Fs`, jadi kontak tidak pernah mengunci dan gesekan yang bekerja
menjadi kinetik — persis seperti model (`F = ku·u`) dan feedforward
`(Fk/ku)·tanh` yang sudah ada. Simulasi: p2p fase balance **34,9 mm → 2,0 mm**
(`Matlab/alternatif-solusi-amplitudo-cart/`).

**Angka parameter plant tetap mengacu ke `Matlab/parameter_plant.m`** dan tidak
diubah: 42 penetapan `p.*` di `swingup_core.cpp`/`.ino` identik dengan firmware
sebelumnya (diperiksa baris demi baris), dan `ku, Fk, Fs, beq, Jp, Bth, Tk, m,
l, Mp, vs, ws, g` sama persis dengan `parameter_plant.m`.

## 1. Apa yang berubah dan apa yang tidak

| | Berubah | Tidak berubah |
|---|---|---|
| `swingup_core.cpp` | langkah **(4b) modulator PDM**; `u` tidak lagi `const`; akumulator `pdmAcc` dan reset-nya | `deriv`, `predict`, `swingLaw`, estimator beda hingga, `estimateFd`, ELO |
| `swingup_core.h` | medan `Cfg.pdm`; dokumen urutan langkah | `Params`, `Tele`, API |
| `esp32_swingup.ino` | perintah `PDM 0\|1`, baris `#PDM`, `pdm=` pada `#CFG`/`#OK armed`, simpan-muat `pdm`, bawaan `C.pdm = true` | pin, encoder, PWM 5 kHz 12 bit, loop 2 ms, telemetri 40 bita, batas keselamatan, `JOG`, `MON` |
| `sw_fw_host.m` | aksi `pdm`, opsi `opt.pdm`, `R.uMean`, `R.pdm`, gambar duty | protokol baca, `extractFrames`, `save`, `jog`, `selftest` |
| `elo_*.h` | — | sama sekali tidak diubah |

Modulatornya:

```c
// (4b) setelah saturasi, sebelum syarat handover (5), observer (6), dan uPrev (6b)
if (C.pdm) {
  const float amp = (P.uMax > 1e-4f) ? P.uMax : 1.0f;
  pdmAcc += u / amp;
  if (pdmAcc >= 0.0f) { u =  amp; pdmAcc -= 1.0f; }
  else                { u = -amp; pdmAcc += 1.0f; }
}
```

Karena `|pdmAcc| < 1` selalu, rata-rata N sampel berbeda dari duty hasil
saturasi paling banyak `amp/N`. Letaknya **sebelum** langkah (6) dan (6b)
penting: estimator beda hingga dan observer ELO harus memakai duty yang
benar-benar diterapkan, bukan nilai kontinu sebelum modulasi.

## 2. Perangkat keras yang diasumsikan

Pin mengikuti `../Pengukuran-Kit-Pendulum`; cocokkan dengan wiring sebelum
menyalakan motor. Sama dengan firmware sebelumnya.

| Sinyal | Pin | Catatan |
|---|---|---|
| Encoder cart A / B | 32 / 33 | kuadratur x4, pull-up internal |
| Encoder pendulum A / B | 25 / 26 | kuadratur x4, pull-up internal |
| Driver EN (PWM) | 18 | `DRIVER_MODE 2` (L298N) |
| Driver IN1 / IN2 | 19 / 21 | arah |
| Serial | USB | 115200 baud 8N1 |

- Skala bawaan: cart `xpc = 4,1667e-5 m/count`, pendulum `thpc = 1,5708e-3
  rad/count`; dapat diubah dengan `SETX`/`SETTH` dan disimpan di flash.
- `MOTOR_DIR` (bawaan `-1`): ubah ke `+1` bila arah motor terbalik.
- Sudut: `theta = 0` saat menggantung, `phi = theta - pi`.

## 3. Membangun dan mengunggah

Sketch folder harus bernama sama dengan `.ino`-nya: `esp32_swingup`.

```
arduino-cli compile --fqbn esp32:esp32:esp32 "Program-(Code)/Swing-Up-Kit-Pendulum_PDM/esp32_swingup"
arduino-cli upload  --fqbn esp32:esp32:esp32 -p COM5 "Program-(Code)/Swing-Up-Kit-Pendulum_PDM/esp32_swingup"
```

Arduino IDE: papan **ESP32 Dev Module**, CPU 240 MHz, upload 921600.

Hasil kompilasi terakhir (core 2.0.15): **329.405 bita flash (25 %)**, **22.748
bita RAM statis (6 %)**, tanpa peringatan. Naik ±1,4 kB dari firmware PWM
karena tambahan perintah `PDM` dan baris diagnostik `#PDM`.

## 4. Protokol serial

Perintah berupa baris teks diakhiri `\n`; balasan selalu dimulai `#`. Semua
perintah firmware lama tetap ada; tambahannya satu baris yang ditandai **PDM**.

| Perintah | Arti |
|---|---|
| `HELP`, `SHOW`, `POS`, `MON` | bantuan, konfigurasi, posisi, monitor 5 Hz |
| `ZERO`, `ZEROX`, `ZEROTH` | set referensi encoder |
| `SETX <m/count>`, `SETTH <rad/count>` | kalibrasi skala encoder |
| `XLIM <m>`, `UMAX <duty>`, `VSUP <V>` | batas \|x\|, saturasi duty, tegangan suplai |
| `TRIG 0\|1` | 0 = tiga syarat bagian 6.1; 1 = + kotak cart 30 mm / 0,15 m/s |
| `VISC 0\|1` | suku viskos feedforward `(beq/ku)*xdot` |
| `KICK 0\|1` | pulsa kick 0,35 duty selama 30 ms saat start |
| `ELO 0\|1\|2` | varian observer: 0 baku, 1 cepat, 2 halus |
| `EST 0\|1` | estimator: 0 = beda hingga (bawaan), 1 = ELO |
| **`PDM 0\|1`** | **realisasi duty: 1 = PDM ±UMAX (bawaan), 0 = PWM kontinu; ikut `SAVE`** |
| `TEL 0\|1`, `TDEC <n>` | telemetri on/off, desimasi (5 = 100 Hz) |
| `SET <nama> <nilai>` | `ke, ki, apump, xref, kp, kd, ffsharp, tramp, tkick, ukick` |
| `ARM [detik]` / `RUN [detik]` | mulai kendali setelah countdown (bawaan 3 s) |
| `JOG <duty> <ms>` | duty tetap sesaat tanpa kendali (≤ 0,95 duty, ≤ 2000 ms) |
| `STOP` / `X` | hentikan, motor 0 |
| `SAVE` / `LOAD` | simpan / muat kalibrasi dan setelan ke flash |

Baris balasan tambahan: `#PDM pdm=<0|1> (<keterangan>) amp=<UMAX>`, dan
`#CFG` sekarang memuat `est=<0|1> pdm=<0|1>`. `PDM`/`EST`/`ELO` ditolak bila
kendali sedang berjalan.

### Telemetri biner

Kerangka tetap 40 bita (tidak diubah):

| Offset | Tipe | Isi |
|---|---|---|
| 0–1 | `uint8` | `0xA5 0x5A` |
| 2 | `uint8` | nomor urut |
| 3 | `uint8` | flag: bit0 handover, bit3 tepi trigger, bit4 armed |
| 4 | `uint8` | mode: 0 diam, 1 kick, 2 swing-up, 3 balance |
| 5 | `uint8` | cadangan |
| 6–37 | 8 × `float32` LE | `xm, phim, xhat, phihat, xdot_hat, phidot_hat, u, dE` |
| 38–39 | `uint16` LE | CRC16-CCITT |

**Yang berubah artinya hanya medan `u`:** pada PDM, `u` adalah duty YANG
DITERAPKAN, jadi nilainya selalu ±`UMAX` (bukan duty kontinu). Duty yang
diminta tidak dikirim karena kerangka tidak punya medan cadangan; host
merekonstruksi rata-ratanya sebagai `R.uMean` (rata-rata bergerak 210 ms).
Untuk analisis yang tepat, rekam dengan `TDEC 1` pada 460800.

## 5. Host MATLAB

Jalankan dari folder ini (atau tambahkan ke path):

```matlab
sw_fw_host('open','COM5');                       % 115200 baud
sw_fw_host('cmd','ZERO');                        % cart tengah, pendulum menggantung
R = sw_fw_host('arm', 12, struct('pdm',1,'visc',true));
sw_fw_host('plot', R);                           % duty: PDM + rata-ratanya
sw_fw_host('save', R, 'pdm1_visc1');             % -> data/fw_pdm1_visc1.mat
sw_fw_host('close');
```

Aksi lain: `status`, `pdm`, `est`, `elo`, `stop`, `cmd`, `selftest`. Untuk
membandingkan tanpa mengunggah ulang, jalankan satu run dengan `'pdm',1` lalu
satu run dengan `'pdm',0`.

`R` sekarang memuat `.pdm` (logis) dan `.uMean` selain medan lama.

## 6. Checklist bench pertama

Ikuti urutan ini; langkah 1–5 sama dengan firmware PWM.

1. Tanpa motor tersambung: nyalakan, cek `#CFG` memuat `pdm=1` dan `#PDM
   pdm=1 ... amp=1.000`, `#ELO`, dan `#REF ... ok=0`.
2. Putar tiap encoder dengan tangan; `MON` harus bergerak halus, tanda sesuai.
3. `ZERO` pada posisi cart tengah dan pendulum menggantung; periksa `#POS`.
4. Uji polaritas: `UMAX 1.0`, lalu `JOG 0.8 300` dan `JOG -0.8 300`. `#POS jog
   dx=...` harus searah dengan tanda duty. Duty di bawah ~0,70 wajar tidak
   menggerakkan cart (gesekan statis `Fs/ku` = 0,70).
5. `UMAX 1.0`, `PDM 0`, cart di tengah, pendulum di bawah: `ARM 3`, rekam ≥ 10
   s. Ini run **pembanding PWM**; simpan sebagai `fw_pwm_*`.
6. `PDM 1` lalu ulangi dengan kondisi awal sama dan rekam sebagai `fw_pdm_*`.
   Bandingkan **p2p posisi cart di fase balance** (bukan hanya `max|x|`):
   di simulasi 34,9 mm menjadi 2,0 mm.
7. Perhatikan bunyi dan suhu motor. PDM membuat arus bolak-balik penuh tiap
   2 ms; hentikan bila motor terasa panas atau suplai turun.

**Jangan menurunkan `UMAX` di bawah 1,0 untuk firmware ini.** Dua akibat dari
simulasi: (a) `UMAX < Fs/ku = 0,70` membuat PDM tidak lagi melepaskan cart dari
gesekan statik sehingga mekanismenya hilang; (b) `UMAX` juga menjadi amplitudo
pulsa PDM, dan simulasi dengan PDM penuh pada `UMAX 0,85` **gagal mencapai
handover 9/9** karena otoritas swing-up tinggal `0,85·ku − Fs = 0,85 N`
(setengah dari 1,71 N). Kalau puncak arus perlu diturunkan, batasi hanya pada
fase balance (jangan diterapkan di swing-up).

## 7. Hubungan dengan laporan

| Setelan | Hasil simulasi (`Matlab/alternatif-solusi-amplitudo-cart/`) |
|---|---|
| PWM (lama), `VISC 1` | p2p balance **34,9 mm**, 9/9 handover |
| PDM, `EST 0` | p2p balance **2,0 mm**, 9/9 |
| PDM, `EST 1` (ELO baku) | p2p balance **2,9 mm**, 9/9 |
| PDM, `UMAX 0,85` | **gagal handover 9/9** |

PDM tidak mengubah gelombang duty yang *diminta* — hanya cara
merealisasikannya — sehingga usaha kendali yang diminta justru turun
(u RMS 0,44 → 0,35).

## 8. Status verifikasi

- **Dikompilasi** untuk `esp32:esp32:esp32` core 2.0.15: 329.405 bita flash
  (25 %), 22.748 bita RAM statis (6 %), tanpa peringatan.
- **Diperiksa**: 42 penetapan `p.*` identik dengan firmware sebelumnya; `K`
  identik dengan `lqr/hasil/desain_lqr.mat`; `ku, Fk, Fs, beq, Jp, Bth, Tk, m,
  l, Mp, vs, ws, g` identik dengan `Matlab/parameter_plant.m`.
- **Disimulasikan** di `Matlab/alternatif-solusi-amplitudo-cart/` (plant +
  cermin firmware + modulator), bukan di perangkat.
- **Belum diuji di perangkat keras.** Pin, skala encoder, dan polaritas motor
  masih asumsi dari firmware pengukuran kit; modulator PDM belum pernah
  dijalankan pada driver L298N yang sebenarnya.
