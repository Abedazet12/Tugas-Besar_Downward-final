# OL-CL_Record — satu firmware, satu host untuk open-loop **dan** closed-loop

Folder ini menggabungkan dua percobaan yang sebelumnya terpisah menjadi **satu
firmware ESP32** dan **satu host MATLAB**:

| Asal | Isi |
|---|---|
| `Open-Loop-Kit-Pendulum/` | `REL`, `STEP`, `FORCE` — tanpa umpan balik state |
| `Swing-Up-Kit-Pendulum_complete/` | swing-up energi + handover LQR + observer ELO + modulator PDM |

Dua perilaku diubah sesuai permintaan (rinciannya di §2 dan §3):

1. **`FORCE` gelombang baru `CENTRE`** — cart berayun simetris terhadap nol dan
   memakai rel ke **dua** arah, bukan hanya dari nol ke kanan.
2. **`CLMODE 1` — fase balance saja** — tanpa kick dan tanpa swing-up: firmware
   diam sampai pendulum ditegakkan manual, lalu masuk LQR.

| Berkas | Isi |
|---|---|
| `esp32_olcl/esp32_olcl.ino` | Firmware gabungan: encoder, PWM, modulator PDM, loop kendali 500 Hz, mesin uji open-loop, protokol serial |
| `esp32_olcl/swingup_core.h`, `.cpp` | Inti kendali (swing-up, LQR, ELO, handover) + cabang `clMode` |
| `esp32_olcl/elo_baku.h`, `elo_cepat.h`, `elo_halus.h` | Tiga varian gain observer ELO |
| `olcl_host.m` | Host MATLAB tunggal: kedua jenis percobaan, plot, simpan, selftest |
| `PERINTAH-HOST.md` | Kartu referensi: semua perintah host, resep siap tempel, troubleshooting |
| `sw_fw_host_complete_arsip.m` | Arsip host versi closed-loop saja (tidak dipakai) |
| `data/` | Keluaran rekaman (dibuat otomatis oleh host) |

Konvensi tetap sama dengan laporan: `theta` dari vertikal **bawah**
(`ZERO` saat pendulum menggantung), `phi = wrap(theta - pi)`, `u` = duty
bertanda, `F = ku*u`.

---

## 1. Tiga percobaan, dua jalur rekaman

| Percobaan | Perintah | Umpan balik | Jalur rekaman |
|---|---|---|---|
| `REL` | `REL <detik> [cd]` | tidak ada (u = 0) | RAM 500 Hz → CSV setelah uji |
| `STEP` | `STEP <duty> <ms> [detik] [cd]` | tidak ada | RAM 500 Hz → CSV |
| `FORCE` | `FORCE <duty> <f> <detik> [wave] [cd]` | tidak ada | RAM 500 Hz → CSV |
| Closed-loop | `ARM [detik]` | LQR + ELO | telemetri biner 40 bita, 100 Hz (`TDEC 5`) |

Alasannya berbeda karena kebutuhannya berbeda:

- **Open-loop** butuh 500 Hz dengan waktu mulai yang pasti, dan uji bisa 15 s.
  Data disimpan ke RAM lebih dulu (12 000 sampel = 24 s @500 Hz, 10 bita per
  sampel) lalu dikirim sebagai CSV. Laju sampel jadi tidak dibatasi baud, dan
  pengiriman CSV berjalan setelah motor berhenti — tidak ada risiko kehilangan
  sampel di tengah uji.
- **Closed-loop** butuh aliran waktu nyata bersama estimator, jadi memakai
  telemetri biner yang sudah ada (40 bita/kerangka, CRC16). Pada `TDEC 1`
  (=500 Hz) firmware mengirim 20 kB/s sehingga baud harus 460800.

Uji open-loop **selalu memakai PWM kontinu**, bukan PDM, karena tujuannya
mengukur plant pada model `F = ku*u` dengan duty kontinu. `PDMMODE` hanya
berpengaruh pada percobaan closed-loop.

---

## 2. Perubahan 1 — `FORCE` gelombang `CENTRE` (ayunan dua sisi rel)

### Mengapa yang lama hanya ke satu sisi

Gelombang lama `DOUBLET` dibuat agar impuls dan perpindahan satu periode nol:

```
periode T = 1/f, a = T/6
+A selama a, -A selama 2a, +A selama a, 0 selama T/3
```

Dari cart diam di `x = 0`, perpindahan maksimumnya

```
x_max = a_c * a^2 = (ku*A/Mp) * (T/6)^2  ~ +268 mm pada duty 1,0 dan f = 1,09 Hz
```

dan lintasannya selalu **x >= 0**: cart berangkat dari nol, kembali ke nol, dan
tidak pernah ke kiri. Itu persis yang Anda amati. Nilai 268 mm juga menjelaskan
mengapa uji ini mudah dihentikan `XLIM` — ayunannya memang satu sisi dan besar.

### Mengapa "gelombang dimulai dari 0" tidak bisa simetris

Sinus yang mulai dari nol amplitudo pada cart diam memberi kecepatan

```
v(t) = (A/w) * (1 - cos(w t)) >= 0
```

Jadi cart **selalu** bergerak ke satu arah (menapak ke kanan, bukan berayun).
Setengah periode kemudian perpindahannya sudah `2*pi*A/w^2` (134 mm pada duty 1,
f = 1,09 Hz) — rel habis dalam satu periode.

Supaya simetris, gelombang harus **mulai dari ujung kiri**: cart diletakkan di
`x = -X`, lalu duty mulai dari `+A` dan berbalik. Yang "dimulai dari nol" bukan
amplitudo duty, melainkan **posisi**: nol berada di tengah ayunan.

### Yang dipakai: kotak tiga tingkat + pra-posisi

```
cart dipra-posisikan ke x0 = -X
u(t): +A selama T/4, -A selama T/2, +A selama T/4      (T = 1/f)
```

Kecepatan dan posisi menerus, dan untuk `x0 = -X` lintasannya simetris:

```
X = ku*A / (32 * Mp * f^2)   [m]        a_c = ku*A/Mp
```

`X` diperiksa numerik pada integrator ganda murni (`x'' = a_c*u`) selama 5
periode: lintasan berada dalam `[-X, +X]` (selisih < 2 %, galat integrasi), jadi
rumus di atas memang batas ayunan, bukan taksiran kasar.

**Mengapa kotak, bukan cosinus.** Pada kit ini cart tidak bergerak sama sekali
bila `|duty| < Fs/ku = 0,70` (gesekan statik). Cosinus melewati daerah itu setiap
setengah periode sehingga cart tersendat-sendat dan berhenti di tengah ayunan,
sedangkan kotak selalu `|u| = A`. Konsekuensinya `|duty|` **harus** di atas 0,70;
firmware memperingatkan bila tidak.

**Mengapa f sekitar 2 Hz, bukan 1,09 Hz.** `X` sebanding `1/f^2`:

| duty | f = 1,0 Hz | 1,5 Hz | 2,0 Hz | 2,5 Hz |
|---|---|---|---|---|
| 1,00 | ±358 mm | ±159 mm | ±90 mm | ±57 mm |
| 0,75 | ±269 mm | ±119 mm | ±67 mm | ±43 mm |

Jadi ayunan yang mengisi rel (`XLIM` 100 mm) tercapai pada **f ≈ 2 Hz**, bukan
pada frekuensi alami pendulum. Akibatnya `CENTRE` **tidak** memompa pendulum
(spektrum percepatannya di 2, 6, 10 Hz, sedangkan `f_n = 1,09 Hz`) — gunanya
memperlihatkan ayunan dua sisi rel dan menguji model cart. Untuk memompa
pendulum tetap pakai `DOUBLET` pada `f ≈ 1,09 Hz`.

**Batas kejujuran angka `X`.** `X` adalah prediksi **tanpa gesekan**; gesekan
statik/kinetik kit ini (Fs/ku ≈ 0,70, Fk/ku ≈ 0,39) akan membuat amplitudo nyata
**lebih kecil**. Karena itu `X` adalah batas atas: mulai dari f = 2,0 Hz lalu
turunkan frekuensi (amplitudo membesar) atau naikkan bila terlalu kecil. Jangan
memberi duty di bawah 0,70 — cart hanya akan menempel.

**Pra-posisi.** `MOVEX <mm>` (dan pra-posisi otomatis pada `CENTRE`) adalah
gerakan **persiapan**: pulsa 18 ms di atas breakaway, jeda 18 ms, berhenti bila
galat < 2 mm. Gerakan ini memakai encoder, tetapi percobaan yang direkam tetap
open loop. Bila ingin cart diletakkan dengan tangan, kirim `PREPOS 0` lalu
`XSTART <mm>` dan tempatkan cart manual.

---

## 3. Perubahan 2 — `CLMODE 1`: fase balance saja

```
CLMODE 0   kick -> swing-up -> handover -> balance      (bawaan, perilaku lama)
CLMODE 1   balance saja: tanpa kick, tanpa swing-up
```

Pada `CLMODE 1`, satu langkah kendali berjalan begini:

1. Estimator dan energi tetap dihitung (tidak ada yang berubah di situ).
2. Selama `|phi| > 30 deg` (di luar `phiThr`): **mode 0**, `u = 0` persis — tanpa
   pulsa kick, tanpa hukum swing-up, tanpa feedforward gesek. Cart tidak
   didorong sama sekali.
3. Syarat masuk balance disederhanakan menjadi `|phi| <= phiThr` selama 2 sampel
   berurutan. Syarat energi selalu terpenuhi saat pendulum ditegakkan, dan
   syarat `phi*phidot <= 0` tidak relevan untuk penempatan manual.
4. Setelah itu **mode 3**: LQR `u = -K*z` seperti biasa, termasuk feedforward
   gesek dan pengaman jatuh (`|phi| > 1,20 rad` selama 250 ms → motor 0).

Cara pakai di bench:

```matlab
olcl_host('clmode', 1);
R = olcl_host('arm', 10, struct('clmode',1));
```

Saat `#GO`/countdown, pegang pendulum mendekati tegak; lepaskan setelah
countdown. Begitu `|phi| <= 30 deg` terdeteksi, LQR langsung mengambil alih.
Catatan: pada `CLMODE 1` bit `flags` bit0 (`trigger`) menyala saat masuk balance,
bukan setelah swing-up — jadi `R.flags` tidak lagi berarti "handover dari
swing-up" pada mode ini.

Kedua mode memakai gain LQR, observer, dan parameter plant yang sama; yang
berbeda hanya titik masuknya.

---

## 4. Perangkat keras

Pin sama dengan firmware pengukuran/closed-loop kit yang sama:

| Sinyal | Pin | Catatan |
|---|---|---|
| Encoder cart A/B | 32 / 33 | kuadratur x4, pull-up internal |
| Encoder pendulum A/B | 25 / 26 | kuadratur x4, pull-up internal |
| Driver EN (PWM) | 18 | `DRIVER_MODE 2` (L298N) |
| Driver IN1 / IN2 | 19 / 21 | arah |
| LED onboard | 2 | menyala tepat saat rekaman open-loop mulai |
| Serial | USB | 115200 8N1 (460800 untuk `TDEC 1`) |

- Skala bawaan: cart `4,1667e-5 m/count`, pendulum `1,5708e-3 rad/count`.
- `DIR 1|-1` membalik tanda motor saat berjalan (bawaan `MOTOR_DIR = -1`), ikut
  `SAVE`. Uji dengan `JOG 0,8 300`: `dx` harus searah duty.
- `XLIM` bawaan 0,100 m; motor selalu dimatikan bila `|x| > XLIM`.

---

## 5. Membangun dan mengunggah

```
arduino-cli compile --fqbn esp32:esp32:esp32 "Program-(Code)/OL-CL_Record/esp32_olcl"
arduino-cli upload  --fqbn esp32:esp32:esp32 -p COM5 "Program-(Code)/OL-CL_Record/esp32_olcl"
```

Arduino IDE: papan **ESP32 Dev Module**, 240 MHz, upload 921600.

Hasil kompilasi terakhir (core `esp32:esp32` 2.0.15): **349 413 bita flash
(26 %)**, **22 856 bita RAM statis (6 %)**, tanpa peringatan. Selisih terhadap
`Swing-Up-Kit-Pendulum_complete` (338 825 / 22 824): +10 588 bita flash,
+32 bita RAM. Buffer rekaman open-loop (120 kB) dialokasikan **saat uji
open-loop pertama dipanggil**, bukan saat boot, sehingga run closed-loop tidak
memakainya.

---

## 6. Protokol serial

Perintah diakhiri `\n`; balasan diawali `#`. `SHOW` mencetak `#CFG` (termasuk
`clmode`, `fsol`, `olmax`, `prapos`, `fw=2.0-olcl`), `#GAIN`, `#GESEK`, `#ELO`,
`#EST`, `#CLMODE`, `#OL`, `#PDM`, `#REF`, `#RUN`.

| Perintah | Arti |
|---|---|
| `HELP` `SHOW` `POS` `MON` | bantuan, konfigurasi, posisi, monitor 5 Hz |
| `ZERO` `ZEROX` `ZEROTH` | referensi encoder (ZERO saat pendulum menggantung) |
| `SETX` `SETTH` `VSUP` `XLIM` `UMAX` `DIR` | skala, batas, tanda motor |
| `SET <nama> <nilai>` | `ke ki apump xref kp kd ffsharp ffgain tramp tkick ukick` dan gesek `fk fs vs vs2 beq tk ws` |
| `ELO 0\|1\|2` | varian observer (baku / cepat / halus) |
| `EST 0\|1` | estimator beda hingga / ELO |
| `PDM 0\|1` `PDMMODE 0\|1\|2` `FPDM <Hz>` `AMP <0..1>` | realisasi duty closed-loop |
| `CLMODE 0\|1` | titik masuk closed-loop |
| `ARM [detik]` | mulai kendali closed-loop (countdown, bawaan 3 s) |
| `X` / `STOP` | hentikan; **selama uji open-loop berjalan hanya huruf `x` yang terbaca** |
| `JOG <duty> <ms>` | pulsa sesaat; firmware melaporkan `v_lepas`, luncuran, `Fk_est`, `breakaway` |
| `FSOL <Hz>` | laju sampel open-loop, 100..1000 (bawaan 500) |
| `REL` `STEP` `FORCE` | tiga uji open-loop |
| `MOVEX <mm> [ms]` | pra-posisi cart |
| `XSTART <mm>\|AUTO` `PREPOS 0\|1` | posisi awal `CENTRE` |
| `SAVE` `LOAD` `DEFAULTS` | flash |

`SAVE`/`LOAD`/`DEFAULTS` dan hampir semua perubahan setelan **ditolak saat
armed**, karena menulis flash mematikan cache instruksi dan dapat mengganggu
ISR timer modulator.

Alur satu uji open-loop: perintah → (pra-posisi bila `CENTRE`) → hitung mundur →
`#GO` + LED → rekam → `#SUM` → `#BEGIN <header>` → `n` baris `i,u_milli,cx,cth`
→ `#END`. Header memuat `fs`, `xpc`, `thpc`, `refx`, `refth`, `dir`, `aborted`,
`overrun`, ditambah `duty`, `freq`, `wave`, `stepms`, `x0`. Data dikirim sebagai
count mentah supaya bisa diolah ulang.

---

## 7. Pemakaian host MATLAB

```matlab
cd "Program-(Code)/OL-CL_Record"
olcl_host('open','COM5');
olcl_host('status');
olcl_host('zero');                       % pendulum menggantung, cart di tengah

% ---------- open-loop ----------
R = olcl_host('rel', 4, 3);              % lepas pendulum dari tegak saat #GO
olcl_host('plot', R);  olcl_host('save', R, 'rel');

R = olcl_host('step', 0.8, 100);         % duty 0,8 selama 100 ms
olcl_host('save', R, 'step08');

R = olcl_host('force', 1.0, 2.0, 8, 3);  % CENTRE: ayunan +-90 mm dua sisi
olcl_host('plot', R);

R = olcl_host('force', 0.75, 1.09, 8, 0);% DOUBLET: memompa pendulum
olcl_host('save', R, 'force_doublet');

% ---------- closed-loop ----------
olcl_host('clmode', 1);                              % balance saja
R = olcl_host('arm', 10, struct('clmode',1,'pdm',1));
olcl_host('plot', R);

olcl_host('clmode', 0);                              % swing-up penuh
R = olcl_host('arm', 15, struct('clmode',0,'pdm',2,'elo',2));
olcl_host('save', R, 'swingup');

olcl_host('close');
```

Aksi lain: `set`, `gesek`, `elo`, `est`, `pdm`, `fpdm`, `amp`, `clmode`, `dir`,
`fss`, `jog`, `movex`, `stop`, `plot`, `save`, `selftest`.
`olcl_host('selftest')` menguji parser kerangka biner dan parser CSV (termasuk
`X` dan `x0` gelombang `CENTRE`) tanpa perangkat keras.

Setiap `save` menulis `data/olcl_<kind>_<tag>_<stempel>.mat`, `.csv`, dan
`.meta.txt` (header, argumen, log firmware). Nama berstempel: tidak menimpa
rekaman lama.

---

## 8. Prosedur tiap uji

**Persiapan semua uji** — `ZERO` saat pendulum menggantung dan cart di tengah;
`JOG 0,8 300` untuk memastikan `dx` searah duty; kalau terbalik kirim `DIR 1`
atau `DIR -1`.

**REL — pelepasan dari tegak.** Angkat pendulum ke tegak dan tahan; jalankan
`rel`; lepaskan saat `#GO`/LED. Jatuh 0,3–0,5 s. Yang diperiksa: pole loop
terbuka +7,72 rad/s pada data.

**STEP — step duty.** Cart di tengah, pendulum diam. `step 0.8 100`. Yang
diperiksa: `a(0)` vs duty untuk `ku`, dan jarak `dx` 80 ms. Mulai dari duty
0,7–0,8; duty 1,0 hanya ±0,15 s sebelum mentok.

**FORCE DOUBLET — pemompaan.** Pendulum diam, cart di tengah.
`force 0.75 1.09 8 0`. Bila amplitudo tidak tumbuh, geser f 0,95–1,25 Hz atau
balik tanda duty. Yang diperiksa: `|phi|` tumbuh tiap siklus.

**FORCE CENTRE — ayunan dua sisi.** `force 1.0 2.0 8 3`. Firmware
mempra-posisikan cart ke `-X` (±90 mm), lalu berayun melewati nol sampai `+X`.
Yang diperiksa: `x` melintasi nol ke dua arah, `x_min ≈ -X`, `x_max ≈ +X`
(lebih kecil dari prediksi karena gesekan), dan `u` selalu `±A`. Bila muncul
`#WARN X > 0.95*XLIM`, naikkan f (X ∝ 1/f²). Bila muncul `#WARN |duty| <=
breakaway`, naikkan duty ke ≥ 0,75.

**Closed-loop balance saja.** `clmode 1`, pegang pendulum dekat tegak, `arm`,
lepaskan setelah hitung mundur. Yang diperiksa: `mode` melompat 0 → 3 pada
`|phi| ≤ 30°`, tidak ada pulsa kick, dan setelah itu `|phi|` mengecil.

**Closed-loop swing-up penuh.** `clmode 0`, pendulum menggantung, `arm`. Yang
diperiksa: `mode` 1 → 2 → 3, saat handover `|phi|` 25–30° dan `|dE| ≤ 1 %`.

---

## 9. Keselamatan

- Motor 0 saat boot, saat tidak armed, setelah `STOP`, saat `|x| > XLIM`, dan
  selama `CLMODE 1` menunggu pendulum ditegakkan.
- `CENTRE` dengan duty 1,0 berarti motor menerima tegangan penuh bolak-balik
  setiap 0,125 s selama 8 s. Mulai dengan durasi pendek (3–4 s) dan pantau suhu
  motor serta arus suplai; L298N perlu heatsink pada arus ini.
- `REL` dan `FORCE CENTRE` mengandalkan tangan melepas/menahan tepat waktu.
  Siapkan bantalan dan tombol daya motor.
- ESP32 tidak 5 V-tolerant: encoder 5 V perlu level shifter/pembagi.
- Firmware bukan sistem keselamatan bersertifikat.

---

## 10. Status verifikasi

| Tingkat | Hasil |
|---|---|
| **Dikompilasi** | `esp32:esp32:esp32` core 2.0.15 — 349 413 B flash (26 %), 22 856 B RAM (6 %), tanpa peringatan |
| **Static check** | MATLAB R2024b `checkcode`: `olcl_host.m` 0 pesan, `cermin_firmware.m` 0 pesan |
| **Selftest host** | `olcl_host('selftest')` lulus: 3 kerangka biner + CSV `REL` dan `CENTRE` |
| **Uji regresi MATLAB** | `Matlab/robust_2kit/uji_mandiri_2kit` — 0 uji gagal; `cermin_firmware` identik dengan `kontroler_2kit` |
| **Cermin firmware** | `cermin_firmware.m` diperbarui dengan cabang `clMode`; tanpa `clMode` hasilnya identik bitwise dengan `clMode 0` (selisih 0,00e+00) |
| **Uji fungsional cabang baru** | `clMode 1`: `u ≡ 0` pada `|phi| = 1,14 rad` (tanpa trigger); pada `|phi| = 0,20 rad` trigger di sampel ke-3, lalu `u = -1` (LQR tersaturasi) |
| **Verifikasi rumus `X`** | Integrator ganda murni, 5 periode: `x ∈ [-X, +X]` dengan selisih < 2 % |
| **Belum** | **Belum diuji di perangkat keras.** Pin, skala, polaritas, breakaway, dan amplitudo nyata `CENTRE` masih asumsi dari firmware pengukuran kit. |

Berkas yang diubah di luar folder ini: `Matlab/swingup/cermin_firmware.m`
(ditambah cabang `clMode` agar tetap cermin dari `swingup_core.cpp`).
Folder `Open-Loop-Kit-Pendulum/` dan `Swing-Up-Kit-Pendulum_complete/` tidak
disentuh.
