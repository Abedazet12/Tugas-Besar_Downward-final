# Swing-Up Kit Pendulum — firmware "complete"

Firmware Kit 2 (pendulum-cart, ESP32) dengan **dua perubahan besar** dibanding
`../Swing-Up-Kit-Pendulum_PDM/`:

1. **Parameter gesek bisa disetel dari host** (`SET fk|fs|vs|vs2|beq|tk|ws|ffgain`),
   disimpan di flash (`SAVE`), dan **model gesek dua suku** dipakai bersama oleh
   model estimator (`deriv()`), feedforward fase balance, dan plant simulasi.
2. **Modulator PDM pindah ke timer perangkat keras** dengan carrier
   0,5–8 kHz (bawaan 2 kHz), pilihan **PDM balance saja / penuh / mati**, dan
   **amplitudo pulsa terpisah dari `UMAX`**.

Dokumentasi versi PDM lama (arsip) ada di `README-PDM-asli.md`. Pin, encoder,
protokol dasar, dan struktur telemetri **tidak berubah**.

## 1. Status verifikasi

- **Dikompilasi** `arduino-cli compile --fqbn esp32:esp32:esp32` (core 2.0.15):
  **338.825 bita flash (25 %)**, **22.824 bita RAM (6 %)**, tanpa peringatan.
  Naik 9.420 bita flash / 76 bita RAM dari versi PDM (329.405 / 22.748).
- **Diperiksa** statis: `checkcode` bersih untuk `sw_fw_host.m`.
- **Disimulasikan**: perilaku carrier 0,5/2/5 kHz dan model gesek dua suku
  dipelajari di `Matlab/simulasi-pdm-gesek/` (bukan firmware ini, tetapi plant
  dan hukum kendalinya sama).
- **BELUM diuji di perangkat.** Timer ISR, amplitudo pulsa, dan nilai gesek baru
  belum pernah dijalankan pada motor sebenarnya.

## 2. Yang berubah, berkas per berkas

| berkas | perubahan |
|---|---|
| `esp32_swingup.ino` | blok modulator timer (`pdmISR`, `pdmSetup`, `pdmSetFreq`, `pdmAlarm`, `pdmHenti`, `motorRaw`); perintah `PDMMODE`, `FPDM`, `AMP`; `SET` diperluas; `savePrefs`/`loadPrefs` menyimpan 8 parameter gesek + 3 setelan modulator; `#GESEK` dan `#PDM` baru; `SAVE`/`LOAD` ditolak saat armed |
| `esp32_swingup/swingup_core.h` | `Params.vs2` (skala Stribeck); `Cfg.pdm` (bool) → `Cfg.pdmMode` (0/1/2) |
| `esp32_swingup/swingup_core.cpp` | `ffric_cart()` dua suku; `deriv()` memakainya; feedforward fase balance memakai fungsi yang sama; langkah (4b) modulator **dihapus** |
| `sw_fw_host.m` | aksi baru `gesek`, `fpdm`, `amp`; `pdm` menerima 0/1/2; `arm` menerima `opt.pdm` 0/1/2; `R.pdmMode` dan `R.fpdm`; `#CFG pdm=<mode>` dibaca benar |
| `Matlab/swingup/cermin_firmware.m` | feedforward fase balance memakai `ffric_cart()` yang sama (agar simulasi = firmware) |
| `Matlab/bersama/plant_deriv.m` | menerima `P.vst` opsional (model dua suku) |

## 3. Model gesek dua suku

```text
Ff(v) = ( Fk + (Fs - Fk) * exp( -(v/vs2)^2 ) ) * tanh( v / vs )
```

- `vs2 > 0` → dua suku: gaya besar di dekat `v = 0` (mendekati `Fs`) dan turun
  ke `Fk` saat meluncur, transisi selebar `vs2`.
- `vs2 = 0` → kembali **satu suku** `Fk*tanh(v/vs)` seperti firmware lama
  (bawaan boot, jadi perilaku lama tetap bisa direproduksi).

Fungsi ini dipakai di **tiga tempat** dan harus tetap sama:

1. `deriv()` — model yang dipakai estimator beda hingga (prediksi 2 langkah) dan
   observer ELO,
2. feedforward fase balance — `uff = ffGain * Ff(xdot) / ku` (fase kick/swing-up
   tetap memakai bentuk lama `ffGain*(Fk/ku)*tanh(ffSharp*u_fb)`),
3. `Matlab/bandingkan_plant/plant_maju.m` dan `Matlab/bersama/plant_deriv.m`
   (plant simulasi).

## 4. Modulator PDM di timer

```text
pdmISR()  [IRAM, tiap 1/fpdm]        loop kendali (500 Hz)
  acc += uCmd / amp                   uCmd = saturasi(ufb + uff) dari step()
  if acc >= 0: acc -= 1; u = +amp     pdmUCmd  = uCmd
  else       : acc += 1; u = -amp     pdmAktif = modOn
  motorRaw(u)                         (motor digerakkan ISR, bukan loop)
```

- **Carrier** `fpdm` = 500–8000 Hz (timer 1 MHz, alarm `1e6/fpdm` tick).
  Bawaan **2000 Hz**. Pada 2 kHz satu pulsa 0,5 ms, jadi ripple arus turun 4x
  dibanding versi PDM lama (yang menahan ±tegangan penuh 2 ms).
- **Rata-rata pulsa satu periode kendali = `uCmd`** (sifat sigma-delta), jadi
  model plant `F = ku*u` dan estimator tetap sah. Pada `fpdm` = 500 Hz ini
  identik dengan firmware PDM lama.
- **Gerbang mode** (`PDMMODE`): `0` = PWM kontinu sepenuhnya, `1` = PDM hanya di
  fase balance (`mode == 3`), `2` = PDM di semua mode (kick, swing-up, balance).
- **Amplitudo** (`AMP`) terpisah dari `UMAX`: `UMAX` membatasi duty yang
  *diminta*, `AMP` menentukan besar pulsa. Harus `AMP > Fs/ku` (≈0,70) supaya
  cart tetap lepas dari gesekan statik.
- **Telemetri**: `t.u` diisi pulsa terakhir yang benar-benar diterapkan
  (`pdmUlast`), jadi pada PDM `|u| = AMP`; rata-ratanya tetap harus
  direkonstruksi host (`R.uMean`), dan tetap beralias pada TDEC > 1.

Konsekuensi simulasi (`Matlab/simulasi-pdm-gesek/`, median 9 kondisi awal,
`uMax` = 1,0):

| carrier | p2p balance | ripple kecepatan |
|---|---|---|
| 500 Hz (versi lama) | 2,25 mm | 31,4 mm/s |
| 2 kHz | 1,13 mm | 7,9 mm/s |
| 5 kHz | 0,71 mm | 3,1 mm/s |

## 5. Perintah baru dan yang berubah

| perintah | arti |
|---|---|
| `PDMMODE 0\|1\|2` | 0 PWM, 1 PDM fase balance, 2 PDM semua mode; ikut `SAVE` |
| `PDM 0\|1` | ringkas: 0 → `PDMMODE 0`, 1 → `PDMMODE 2` (kompatibilitas) |
| `FPDM <Hz>` | carrier modulator, 500–8000 (bawaan 2000); ikut `SAVE` |
| `AMP <0..1>` | amplitudo pulsa PDM, terpisah dari `UMAX`; ikut `SAVE` |
| `SET fk <N>` | gesek kinetik cart (`Fk`) |
| `SET fs <N>` | gesek statik / breakaway (`Fs`); bila `fs < fk`, dua suku dimatikan |
| `SET vs <m/s>` | skala `tanh` gesek cart |
| `SET vs2 <m/s>` | skala Stribeck; `0` = satu suku |
| `SET beq <N.s/m>` | redaman cart (juga dipakai suku viskos feedforward) |
| `SET tk <N.m>` | gesek kering poros pendulum |
| `SET ws <rad/s>` | skala `tanh` gesek poros |
| `SET ffgain <x>` | pengali feedforward Coulomb |

Catatan penting:

- `SET` **langsung berlaku** (memanggil `sw::init`), tapi **tidak** otomatis
  disimpan; kirim `SAVE` untuk menulis ke flash. Sebelumnya `SET` pun tidak
  persisten — sekarang kedelapan parameter gesek ikut tersimpan.
- `SET`, `PDMMODE`, `FPDM`, `AMP` ditolak saat `armed`.
- `SAVE`/`LOAD` sekarang **ditolak saat armed**: menulis flash mematikan cache
  sehingga ISR timer bisa gagal.
- `#CFG` memuat `pdm=<0|1|2>` (dulu 0/1). Skrip analisis di
  `Matlab/analisis-pdm-kit/` sudah membaca `R.pdmMode` dan tetap kompatibel
  dengan log lama.

## 6. Host MATLAB (`sw_fw_host.m`)

```matlab
sw_fw_host('open','COM5');
sw_fw_host('cmd','ZERO');
sw_fw_host('gesek', struct('fk',2.5,'fs',4.2,'vs2',0.004));  % dua suku
sw_fw_host('fpdm', 5000);                                    % carrier 5 kHz
sw_fw_host('amp', 0.85);                                     % pulsa 0,85
sw_fw_host('pdm', 1);                                        % PDM balance saja
sw_fw_host('cmd','SAVE');                                    % simpan ke flash
R = sw_fw_host('arm', 12, struct('pdm',1,'visc',true));
sw_fw_host('plot', R);
sw_fw_host('save', R, 'bal_5k_gesek2');
sw_fw_host('close');
```

`R` sekarang memuat `.pdmMode` (0/1/2) dan `.fpdm` (Hz) selain `.pdm` logis.

## 7. Checklist bench (sebelum percobaan panjang)

1. Tanpa motor: `SHOW` harus memuat `#GESEK ...` dan `#PDM pdm=2 ... fpdm=2000`.
2. `PDMMODE 1`, `FPDM 5000`, `AMP 1.0`, `ARM 3`: dengarkan motor — pada 5 kHz
   bunyinya jauh lebih halus daripada versi PDM lama (500 Hz).
3. `JOG 0.8 300` dan `JOG -0.8 300`: arah benar, dan `#JOGD` mencetak
   `breakaway=` serta `Fk_est=` — pakai angka itu untuk `SET fs` dan `SET fk`.
4. Uji creep: `SET fs` sedikit di atas hasil `breakaway*ku`, lalu `JOG` dengan
   duty di bawah dan di atas `fs/ku` untuk melihat apakah model dua suku masuk.
5. Rekam dengan `TDEC 1` (460800 baud) bila ingin menganalisis pulsa PDM;
   pada `TDEC 5` deret ±amp beralias.
6. Pantau suhu motor dan arus: pada `AMP` 1,0 setiap pulsa tetap ±tegangan
   penuh; carrier tinggi hanya memperpendek durasinya.

## 8. Risiko yang diketahui

- **ISR memanggil `digitalWrite`/`ledcWrite`** (fungsi di flash). Aman selama
  cache aktif; karena itu `SAVE`/`LOAD` dilarang saat run.
- **`AMP` terlalu rendah** (< `Fs/ku`) mematikan mekanisme PDM — firmware
  memberi peringatan saat `AMP` diset.
- **Carrier 5 kHz** menaikkan beban switching driver; L298N masih sanggup, tetapi
  EMI dan rugi switching naik. 2 kHz adalah titik aman untuk percobaan pertama.
- **Dua suku gesek belum diidentifikasi.** `vs2` bawaan 0 (nonaktif) justru
  supaya perilaku awal identik dengan firmware lama; nyalakan hanya setelah
  `Fs`/`Fk`/`vs2` diukur.
