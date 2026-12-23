# Pengukuran Kit Pendulum — ESP32 + MATLAB

Program pengambilan data untuk **Langkah B dan C** pada
`Protokol_Pengukuran_Parameter_Pendulum_rev2.docx`.

| File | Fungsi |
|---|---|
| `esp32_pengukuran_pendulum/esp32_pengukuran_pendulum.ino` | Firmware ESP32 (Arduino IDE): encoder x4, PWM motor, perintah terminal, perekaman ke RAM lalu kirim CSV. |
| `pend_log.m` | Skrip MATLAB: menu terminal, kirim perintah, terima data, simpan `.mat` + `.csv`, plot. |
| `README.md` | Dokumen ini. |

Semua percobaan dijalankan **satu per satu** dari menu MATLAB. Firmware tidak
menjalankan urutan otomatis; ia hanya mengeksekusi perintah yang dikirim.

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
  offset/deadzone; ukur deadzone (menu 10) sebelum memilih amplitudo.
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

| Perintah | Fungsi |
|---|---|
| `HELP` | daftar perintah |
| `SHOW` | konfigurasi + status referensi |
| `POS` | posisi `x` dan `θ` |
| `ZERO` | set referensi `x` dan `θ` sekarang (cart tengah, pendulum menggantung) |
| `ZEROX` / `ZEROTH` | set referensi salah satu |
| `MON` | monitor 10 Hz; kirim karakter apa pun untuk berhenti |
| `DEFAULTS` | kembalikan skala encoder default kit |
| `SETX <m/count>` / `SETTH <rad/count>` | set skala manual |
| `VSUP <V>` / `UMAX <duty>` / `XLIM <m>` / `FS <Hz>` | parameter operasi |
| `CALX1` lalu `CALX2 <m>` | kalibrasi posisi: titik A → geser sejauh `m` → CALX2 |
| `CALTH1` lalu `CALTH2 <deg>` | kalibrasi sudut: titik A → putar `deg` → CALTH2 |
| `REC <detik> [countdown]` | motor mati, rekam `x` dan `θ` (Langkah B) |
| `SQ <duty> <periode_s> <siklus>` | gelombang persegi ±duty (C1/C2) |
| `PRBS <duty> <bit_s> <detik>` | PRBS ±duty (C3) |
| `PULSE <duty> <durasi_s> <rekam_s>` | pulsa lalu rekam (cek tanda) |
| `DZ <+1\|-1> <duty_max> <duty/s>` | cari duty minimum cart bergerak |
| `RUN <duty> <detik> [countdown]` | duty konstan, rekam (uji A) |
| `RAMP <+1\|-1> <duty_max> <duty/s>` | ramp duty terekam (uji B) |
| `PULSES <duty> <ton_ms> <toff_ms> <detik>` | deret pulsa pendek (uji C) |
| `PDM <q> <freq_Hz> <detik>` | pulsa penuh dengan fraksi \|q\| (uji D) |
| `COAST <duty> <ton_ms> <detik>` | satu pulsa lalu bebas, rekam (uji E) |
| `BRAKE <duty> <ton_ms> <detik>` | satu pulsa lalu motor **dihubung-singkat** (pengereman dinamik), rekam (uji E2) |
| `X` / `STOP` | hentikan tes yang berjalan |

Format balasan data:

```
#BEGIN REC fs=500.000 n=12500 xpc=4.16666667e-05 thpc=0.00157079633 ...
overruns=0 aborted=0 refx=12345 refth=6789 xok=1 thok=1
0,0,12345,6789
1,0,12346,6789
...
#END
```

Kolom: `i, u_milli, x_count, θ_count`. `u` dibagi 1000 di MATLAB.

---

## 4. MATLAB

Buka `pend_log.m`, tekan **Run**. Menu:

1. Hubungkan serial (default `COM5`, baud 230400).
2. Status.
3. ZERO.
4. Kalibrasi `x`.
5. Kalibrasi `θ`.
6. Langkah B (REC).
7. Langkah C1/C2 (SQ).
8. Langkah C3 (PRBS).
9. Cek tanda (PULSE).
10. Deadzone.
11. Monitor.
12. Stop.
13. Putuskan serial.
14–19. Uji model plant (lihat §5).
20. Sapuan COAST multi-kecepatan (F5 diulang).
21. Sapuan BRAKE (motor dihubung-singkat).

Setiap percobaan disimpan otomatis ke `data/`:

- `YYYYmmdd_HHMMSS_<tag>.mat` — struct `d`
- `YYYYmmdd_HHMMSS_<tag>.csv` — `t_s, u_duty, x_m, theta_rad, x_count, theta_count`

Isi `d`: `t, u, x, th, xc, thc, fs, xpc, thpc, refx, refth, xok, thok,
name, cmd, tag, waktu, overruns, aborted`.

`x` dan `th` sudah dikonversi ke SI memakai `xpc`/`thpc` dan referensi saat
rekaman. Bila `xok`/`thok` = 0, lakukan ZERO lalu ulangi.

---

## 5. Urutan percobaan yang disarankan

### Persiapan

1. Waterpass rel. Dengan `u = 0` dan pendulum dilepas, cart tidak boleh drift.
2. `SHOW`, lalu `ZERO` (cart tengah, pendulum menggantung).
3. `CALX1` → geser cart 0,30 m → `CALX2 0.30`.
4. `CALTH1` → putar pendulum 70° → `CALTH2 70`.
5. `ZERO` ulang.
6. `DZ +1 0.4 0.1` dan `DZ -1 0.4 0.1`; catat deadzone.

### Langkah B — osilasi bebas

1. Kunci cart di tengah rel.
2. Gantung pendulum, `ZERO`, simpangkan 10–15°, tahan.
3. Menu 6: durasi 25 s. Rekaman mulai setelah hitung mundur 3 s;
   lepaskan pendulum tanpa dorongan saat hitung mundur.
4. Data tersimpan sebagai `B_osilasi`.

### Langkah C1 — satu massa (pendulum terikat)

1. Kunci pendulum di `θ = 0` ke badan cart (klem/zip tie kaku).
2. Menu 7: duty 0,15; periode 1,5 s; 6 siklus.
3. Tag `C1_terikat`.
4. `beq = (M+m)/τ1`, `ku = Kv·beq`, `Mp = M+m` (J/r² diabaikan).

### Langkah C2 — dua massa

1. Lepas pendulum; menu 7 → tag `C2_tanpa` → `τ0`.
2. Pasang dan kunci pendulum; menu 7 → tag `C2_terikat` → `τ1`.
3. Timbang cart + pendulum terkunci, kurangi `M` → `dm`.
4. `beq = dm/(τ1−τ0)`, `Mc = beq·τ0`, `Mp = Mc+m`, `ku = Kv0·beq`.

### Langkah C3 — grey-box

1. Pendulum bebas di posisi downward, cart di tengah.
2. Menu 8: duty 0,12; bit 0,2 s; durasi 15 s.
3. Tag `C_PRBS`.
4. Fit `[Mp, beq, ku]` pada model orde 4 (lihat protokol §C3).

### Uji model plant (menu 14–19)

Data C2 berhenti di \|u\| = 0,9 dan kecepatan 0,29 m/s, sedangkan swing-up
memakai duty sampai 1,0 dan kecepatan lebih tinggi. Enam uji berikut menutup
celah itu. Semua memakai bandul **dilepas atau diklem** (bukan bebas) supaya
plant yang diukur adalah cart saja.

| Menu | Perintah | Yang diukur | Tafsir |
|---|---|---|---|
| 14 | `RUN` duty 0,70–1,00 | `v_ss`, `a(0)` di duty tinggi | bila `v_ss(1,0)` ≫ 0,30 m/s atau `a(0)` ≫ 3,2 m/s², `Fk`/`ku` model terlalu pesimistis |
| 15 | `RAMP` ±1 | breakaway terekam per arah | `Fs`, asimetri, lompatan awal (stiction) |
| 16 | `PULSES` 20 ms | gerak di bawah gaya rata-rata `Fs` | apakah impuls memecah stiction (rezim PDM) |
| 17 | `PDM` q vs `RUN` q | `v` PDM / `v` kontinu | validitas peta fraksi pulsa → gaya rata-rata |
| 18 | `COAST` | perlambatan `a(v)` | `Fk(v)`: Coulomb datar vs Stribeck |
| 19 | `REC` + dorong tangan | gesekan tanpa motor | apakah ada yang mengikat (μ = 0,81 tidak wajar) |
| 20 | `COAST` sapuan (menu 20) | perlambatan pada beberapa `v0`, 3 ulangan | `Fk` dan `beq` terpisah (F5 diulang) |
| 21 | `BRAKE` sapuan (menu 21) | perlambatan dengan redaman `b_x + b_em` | pemisahan `b_em` dari selisih dengan uji 20 |

Peringatan:

- Uji 14–18 memakai `UMAX 1.0` dan `XLIM 0,12 m`. Nilai itu **disimpan di
  Preferences**; kirim `DEFAULTS` (atau `UMAX 0.6`, `XLIM 0.20`) setelah selesai.
- Uji 14: duty positif menggerakkan cart ke −x, jadi mulai dari ujung **+x**.
  Uji 15–18 mulai dari tengah rel.
- Mulai dari kecepatan nol, tangan jauh dari rel, dan siap memutus daya.
- Uji 19 butuh dorongan tangan pelan (bukan dilempar) agar tetap di dalam rel.

---

### Uji E1/E2 — sapuan COAST dan BRAKE (menu 20–21)

Uji F5 lama hanya memberi 32–35 sampel coasting sehingga `Fk` dan `beq` tidak
terpisah. Dua menu baru menjalankan sapuan panjang pulsa pada beberapa
kecepatan awal:

- **Menu 20 (`COAST`)**: setelah pulsa, EN = 0 sehingga keluaran L298N high-Z
  dan motor terbuka. Perlambatan hanya mencerminkan redaman mekanis `b_x`.
- **Menu 21 (`BRAKE`)**: setelah pulsa, perintah `BRAKE` menutup kedua keluaran
  H-bridge (EN = 1, IN1 = IN2 = 1) sehingga motor terhubung-singkat dan terjadi
  pengereman dinamik. Perlambatan mencerminkan `b_x + b_em`.

Selisih keduanya memberi redaman elektromagnetik `b_em`, sehingga
`beq = b_x + b_em` dapat dipisahkan. Prosedur:

1. Waterpass rel, lepas atau klem pendulum, `UMAX 1.0`, `XLIM 0.12`.
2. Menu 20: duty 1,0; panjang pulsa `[120 160 200 250 300]` ms; 3 ulangan;
   rekam 5 s; satu arah.
3. Ulangi untuk arah berlawanan (input arah `-1`).
4. Menu 21 dengan konfigurasi yang sama.
5. Setelah selesai kirim `DEFAULTS` (atau `UMAX 0.6`, `XLIM 0.20`).

Tiap run disimpan sebagai `UJI_coast_<ton>ms_<n>` atau `UJI_brake_<ton>ms_<n>`.
Ringkasan `v0`, jarak berhenti, dan waktu berhenti ditulis ke
`data/<tag>_sweep_<waktu>.csv`. Fitting parameter **belum** dilakukan di
`pend_log.m`; data diolah terpisah setelah terkumpul.

## 6. Batasan dan status pengujian

- Firmware **sudah dikompilasi** untuk `esp32:esp32:esp32` (core 2.0.15) dengan
  arduino-cli 1.2.0: flash 319 985 byte (24%), global variable 22 192 byte (6%).
  Belum diunggah/diuji di hardware.
- `pend_log.m` **lolos `checkcode` MATLAB R2024b** tanpa error sintaks (hanya
  saran gaya `datestr`/`now`). Belum dijalankan dengan perangkat serial.
- `attachInterruptArg` memerlukan ESP32 core 2.x/3.x. Untuk core 1.x, ganti
  dengan `attachInterrupt`.
- Pada 500 Hz, buffer 18 000 sampel cukup untuk 36 s. Bila `FS 1000`, durasi
  maksimum menjadi 18 s.
- Bila encoder berada di poros motor sebelum gearbox, `CALX` tetap benar
  karena diukur dari perpindahan cart; jangan memakai cek silang
  `2πr/count per rev` tanpa memperhitungkan rasio gear.
- Firmware bukan sistem keselamatan tersertifikasi. Gunakan saklar daya
  fisik/emergency stop; jangan mengandalkan perangkat lunak saja.
