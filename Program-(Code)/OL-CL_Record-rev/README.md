# OL-CL_Record-rev — firmware gabungan, basis PDM yang terbukti

Folder ini adalah **pembangunan ulang** `OL-CL_Record/` dengan basis
`Swing-Up-Kit-Pendulum_PDM/` — versi yang sudah berhasil menangkap pendulum di
kit. Tujuannya sama (open-loop + closed-loop dalam satu firmware dan satu host,
plus dua modifikasi yang diminta), tetapi **jalur kendali closed-loop disalin
apa adanya** dari versi PDM.

| Berkas | Isi |
|---|---|
| `esp32_olcl_rev/esp32_olcl_rev.ino` | Firmware gabungan berbasis PDM |
| `esp32_olcl_rev/swingup_core.h`, `.cpp` | Inti kendali PDM + cabang `clMode` |
| `esp32_olcl_rev/elo_baku.h`, `elo_cepat.h`, `elo_halus.h` | Tiga varian observer |
| `olcl_host.m` | Host MATLAB tunggal (open-loop + closed-loop) |
| `data/` | Keluaran rekaman (dibuat otomatis) |

---

## 1. Mengapa versi sebelumnya gagal

Bukan karena hukum kendali. Log di `OL-CL_Record/data/` menunjukkan:

| Bukti di log | Arti |
|---|---|
| `n = 0` dan `n = 3` sampel pada dua run | hampir tidak ada telemetri |
| `#CFG … x_ok=0 th_ok=0` pada SHOW **setelah** ARM | referensi encoder hilang |
| `#REF x_count=0 th_count=5` | count encoder ≈ 0 → board baru boot |
| banner `#INFO ESP32 OL+CL … siap` muncul **setelah** `#OK telemetri 1` | board **reboot** tepat setelah ARM |
| `#RUN armed=0 tick=0` | **nol** siklus kendali dieksekusi |

Jadi kedua run "gagal" itu sebenarnya **tidak pernah berjalan**: board restart
sekitar waktu ARM, sehingga `refX/refTh` hilang dan `startRun()` menolak dengan
`#ERR referensi encoder belum valid`. Host lama hanya memberi *warning* untuk
kasus ini, lalu merekam sisa buffer — hasilnya terlihat seperti "catch gagal".

Satu-satunya perubahan struktural di versi lama adalah **modulator PDM
dipindah ke ISR timer perangkat keras** (0,5–8 kHz). Itu satu-satunya kandidat
yang konsisten dengan reboot tepat saat `armed` berubah menjadi 1 — karena
`FPDM 500` pun tetap memakai ISR yang sama, uji (a) dan (b) keduanya gagal.
*Catatan jujur:* lokasi panic-nya tidak terekam (host membaca aliran biner),
jadi ini inferensi dari log, bukan bukti langsung. Untuk memastikan, lihat §7.

Versi ini menghapus total jalur itu.

---

## 2. Yang identik dengan firmware PDM (tidak disentuh)

Diverifikasi dengan `Compare-Object` terhadap
`Swing-Up-Kit-Pendulum_PDM/esp32_swingup/swingup_core.cpp` — satu-satunya
perbedaan adalah cabang `clMode`:

| Bagian | Status |
|---|---|
| Modulator sigma-delta `sw::modStep()`, rumus `acc += u/amp; acc>=0 → +amp` | **identik** (rumus dipindah ke fungsi, isinya sama) |
| `deriv()`, `swingLaw()`, `estimateFd()`, `pushHist()`, `predict()` | **identik** |
| Gain LQR `K`, tabel ELO, `defaultParams()` (semua angka plant & gain) | **identik** |
| Syarat handover `clMode 0` (\|dE\| ≤ 1 % E\*, \|phi\| ≤ 30°, phi·phidot ≤ 0, 2 sampel) | **identik** |
| Kick, pembagian mode, `setMotor()`, `startRun()` | **identik** (hanya tambahan field di `#OK armed`) |
| Feedforward gesek fase balance `ffGain·(Fk/ku)·tanh(φ̇/vs)` | **identik** (tetap satu suku) |
| Jalur default saat boot: `PDMMODE 2`, `FPDM 500` | **identik** — satu pulsa ±UMAX per periode 2 ms |
| Timer perangkat keras / ISR modulator | **tidak ada** (dihapus) |
| `AMP` terpisah dari `UMAX` | **tidak ada** — amplitudo pulsa selalu `UMAX` |

---

## 3. Yang ditambahkan

### 3.1 Mesin uji open-loop

`REL`, `STEP`, `FORCE` (gelombang 0–3), `MOVEX`, `FSOL`, `XSTART`, `PREPOS`,
LED sebagai cuel. Semua **dorman** sampai perintahnya dikirim; uji open-loop
selalu memakai PWM kontinu dan merekam ke RAM (12 000 sampel = 24 s @500 Hz)
lalu mengirim CSV. Kode ini hanya menyentuh `setMotor()` dan `Serial`, tidak
menyentuh jalur kendali.

Gelombang `CENTRE` (wave 3) menjawab permintaan "cart memakai rel dua sisi":
cart dipra-posisikan ke `x0 = -X`, lalu duty kotak tiga tingkat
`+A(T/4) −A(T/2) +A(T/4)` sehingga lintasannya simetris `±X` dengan

```
X = ku·A / (32·Mp·f²)   [m]      (prediksi tanpa gesekan = batas atas)
```

Kotak dipilih, bukan cosinus, karena duty di bawah `Fs/ku ≈ 0,70` tidak
menggerakkan cart sama sekali. Karena `X ∝ 1/f²`, ayunan selebar rel tercapai
pada `f ≈ 2 Hz` — di luar `f_n` pendulum, jadi `CENTRE` **tidak** memompa;
untuk memompa tetap pakai `DOUBLET` pada `f ≈ 1,09 Hz`.

### 3.2 `CLMODE 1` — fase balance saja

```
CLMODE 0 : kick → swing-up → handover → balance   (bawaan, perilaku PDM)
CLMODE 1 : tanpa kick, tanpa swing-up; mode 0 (u = 0) sampai |phi| ≤ 30°, lalu LQR
```

`CLMODE` **tidak** disimpan otomatis (hanya lewat `SAVE`) supaya titik masuk
closed-loop tidak pernah berubah diam-diam antar sesi. Ini pelajaran dari
versi lama, yang menyimpan setelan PDM setiap kali `TRIG`/`VISC`/`KICK`
dikirim host.

### 3.3 `DIR 1|-1` — tanda motor saat berjalan

Bawaan `MOTOR_DIR = -1`; dapat diubah tanpa unggah ulang dan ikut `SAVE`.

### 3.4 `PDMMODE 0|1|2` — di mana PDM dipakai

```
0 : PWM kontinu di semua mode
1 : PDM hanya di fase balance (mode 3); kick & swing-up memakai PWM
2 : PDM di semua mode (bawaan, perilaku PDM)
```

Gerbangnya ada di dalam `sw::step()` (bukan di luar), jadi estimator dan
feedforward melihat nilai yang benar-benar diterapkan pada mode itu.
`PDM 0|1` tetap ada sebagai alias ringkas (1 = PDM semua mode).

### 3.5 `FPDM <Hz>` — carrier, tanpa ISR

Carrier dinyatakan sebagai **kelipatan laju kendali 500 Hz**, karena modulator
dijalankan dari loop kendali:

| `FPDM` | pulsa/periode | mekanisme |
|---|---|---|
| 500 (bawaan) | 1 | satu langkah sigma-delta di dalam `sw::step()` — **jalur PDM asli** |
| 1000 | 2 | burst 2 pulsa dalam 2 ms |
| 2000 | 4 | burst 4 pulsa (lebar 0,5 ms) |
| 5000 | 10 | burst 10 pulsa (lebar 0,2 ms) |
| 8000 | 16 | burst 16 pulsa (lebar 0,125 ms) |

Burst dikerjakan `controlTick()`: setelah hukum kendali dihitung, pulsa ke-k
dikirim pada `tStart + k·(1/f)` lalu **ditahan** sampai pulsa berikutnya,
memakai waktu tunggu yang memang menganggur di antara dua deadline. Tidak ada
ISR, tidak ada timer — persis yang membuat versi sebelumnya reboot.

Efek yang terukur (simulasi algoritma, 200 periode, `amp` = 1):

| N | u = 0,30 | galat rata-rata per periode (maks) |
|---|---|---|
| 1 | 0,300000 | ±1,30 duty |
| 2 | 0,300000 | ±0,70 |
| 4 | 0,300000 | ±0,30 |
| 10 | 0,300000 | ±0,10 |

Rata-rata jendela selalu tepat sama dengan duty yang diminta; yang berubah
adalah **resolusi per periode** (±1/N). Jadi carrier lebih tinggi = permintaan
gaya lebih halus, sesuai alasan PDM sejak awal.

**Satu konsekuensi yang harus dicatat.** Pada `N = 1` estimator menerima
*pulsa* (±UMAX) seperti versi PDM. Pada `N > 1` satu pulsa tidak lagi mewakili
satu periode, jadi estimator menerima **duty yang diminta** (rata-rata burst).
Itu perubahan semantik yang hanya aktif bila Anda menaikkan `FPDM`; pada
bawaan 500 Hz jalurnya tetap persis versi PDM.

Batas praktis: burst harus selesai dalam 2 ms. Pada `N = 16` (Tp = 125 µs) sisa
waktu setelah hukum kendali hanya ~180 µs, sehingga carrier tinggi bersifat
*best effort*; `#RUN overrun` akan menunjukkan bila tidak tercapai.

### 3.6 `CLMODE` tidak disimpan otomatis

`CLMODE` hanya masuk flash bila `SAVE` dikirim, supaya titik masuk closed-loop
tidak pernah berubah diam-diam antar sesi.

### 3.4 Host yang menolak "gagal palsu"

`arm` sekarang:

1. Membaca `SHOW` lebih dulu dan **berhenti dengan error** bila
   `x_ok`/`th_ok` = 0 — dengan pesan "lakukan homing, pendulum menggantung,
   cart di tengah, lalu ZERO".
2. **Error**, bukan warning, bila `#OK armed` tidak diterima (menampilkan teks
   firmware yang tertangkap).
3. **Warning `olcl_host:reboot`** bila banner boot muncul di tengah aliran
   telemetri, dan mengisi `R.reboot = true`.

---

## 4. Kompilasi

| Build | Flash | RAM statis |
|---|---|---|
| `Swing-Up-Kit-Pendulum_PDM` (baseline, diukur ulang) | 329 405 B (25 %) | 22 748 B (6 %) |
| `OL-CL_Record-rev` | **341 905 B (26 %)** | **22 784 B (6 %)** |
| selisih | +12 500 B | +36 B |

Core `esp32:esp32` 2.0.15, tanpa peringatan.

```
arduino-cli compile --fqbn esp32:esp32:esp32 "Program-(Code)/OL-CL_Record-rev/esp32_olcl_rev"
arduino-cli upload  --fqbn esp32:esp32:esp32 -p COM5 "Program-(Code)/OL-CL_Record-rev/esp32_olcl_rev"
```

---

## 5. Perintah

Protokol sama dengan firmware PDM, ditambah perintah baru. `SHOW` mencetak
`#CFG` (dengan `clmode`, `dir`, `fsol`, `olmax`, `fw=3.1-olcl-rev`), `#GAIN`,
`#ELO`, `#EST`, `#CLMODE`, `#PDM`, `#OL`, `#REF`, `#RUN`, `#POS`.

| Perintah | Arti |
|---|---|
| `HELP` `SHOW` `POS` `MON` | bantuan, konfigurasi, posisi, monitor 5 Hz |
| `ZERO` `ZEROX` `ZEROTH` | referensi encoder (**ZERO saat pendulum menggantung**) |
| `SETX` `SETTH` `VSUP` `XLIM` `UMAX` `DIR` | skala, batas, tanda motor |
| `SET <nama> <nilai>` | `ke ki apump xref kp kd ffsharp tramp tkick ukick` |
| `ELO 0\|1\|2` `EST 0\|1` | observer dan estimator |
| `PDM 0\|1` | alias ringkas: 0 = PWM, 1 = PDM semua mode |
| `PDMMODE 0\|1\|2` | 0 PWM · 1 PDM hanya fase balance · 2 PDM semua mode (bawaan) |
| `FPDM <Hz>` | carrier 500..8000 kelipatan 500 (bawaan 500 = jalur PDM asli) |
| `CLMODE 0\|1` | titik masuk closed-loop (runtime; `SAVE` untuk menyimpan) |
| `TRIG` `VISC` `KICK` `TDEC` `TEL` | syarat handover, feedforward, kick, telemetri |
| `ARM [detik]` / `STOP` / `X` | mulai / hentikan |
| `JOG <duty> <ms>` | pulsa sesaat; melaporkan `v_lepas`, luncuran, `Fk_est`, `breakaway` |
| `FSOL <Hz>` | laju sampel open-loop, 100..1000 |
| `REL` `STEP` `FORCE` | uji open-loop |
| `MOVEX <mm> [ms]` `XSTART <mm>\|AUTO` `PREPOS 0\|1` | pra-posisi cart |
| `SAVE` `LOAD` `DEFAULTS` | flash (ditolak saat armed) |

Aksi host: `open close cmd status zero zerox zeroth set elo est pdm fpdm clmode
dir fss stop jog movex arm rel step force plot save selftest`.
**Tidak ada** `amp` dan `gesek`: amplitudo pulsa selalu `UMAX`, dan gesek tetap
satu suku — sesuai firmware.

---

## 6. Prosedur bench

```matlab
cd "Program-(Code)/OL-CL_Record-rev"
olcl_host('open','COM5');
olcl_host('status');            % periksa fw=3.1-olcl-rev, pdm=1, clmode=0, dir=-1

% WAJIB: homing manual, pendulum MENGGANTUNG, cart di tengah
olcl_host('zero');
olcl_host('jog', 0.8, 300);     % dx harus searah duty; kalau tidak: olcl_host('dir',1)

% closed-loop swing-up (perilaku PDM: PDM semua mode, carrier 500 Hz)
R = olcl_host(''arm'', 15, struct(''clmode'',0,''pdm'',2,''countdown'',3));

% PDM hanya di fase balance, carrier 2 kHz
R = olcl_host(''arm'', 15, struct(''clmode'',0,''pdm'',1,''fpdm'',2000));

% closed-loop balance saja
R = olcl_host('arm', 10, struct('clmode',1,'pdm',1));
```

Open-loop:

```matlab
R = olcl_host('rel', 4, 3);               % lepas pendulum dari tegak saat #GO
R = olcl_host('step', 0.8, 100);          % duty 0,8 selama 100 ms
R = olcl_host('force', 0.75, 1.09, 8, 0); % DOUBLET: memompa pendulum
R = olcl_host('force', 1.0, 2.0, 8, 3);   % CENTRE: ayunan ±90 mm dua sisi
olcl_host('plot', R);  olcl_host('save', R, 'tag');
```

Yang harus terlihat pada run closed-loop yang benar: `#OK armed … clmode=0`,
`R.mode` 1 → 2 → 3, dan `R.reboot = false`.

---

## 7. Jika masih gagal

| Gejala | Arti / tindakan |
|---|---|
| `error olcl_host:ref` saat `arm` | referensi belum di-ZERO (pesan host menyebutkan urutannya) |
| `error olcl_host:arm` | firmware menolak ARM; baca `#ERR` yang dicetak host |
| warning `olcl_host:reboot` | board restart di tengah run → periksa suplai motor, grounding, dan suhu L298N |
| `R.t` kosong padahal tidak ada warning | baud tidak cocok, atau `TEL` tidak menyala |
| pendulum tidak terangkat | cek `dir`, `UMAX 1.000`, `PDM 1`, dan `JOG` |
| catch gagal padahal `mode` sampai 3 | lihat `R.dE`/`R.phi` saat handover dan `R.uMean` setelahnya |

Untuk memastikan penyebab reboot pada versi lama (opsional, tidak perlu untuk
versi ini): buka **Serial Monitor biasa** 115200 pada firmware lama, kirim
`ARM 3`, dan baca pesan panic/backtrace yang tercetak saat board restart —
di situlah nama fungsi pelakunya terlihat.

---

## 8. Status verifikasi

| Tingkat | Hasil |
|---|---|
| **Dikompilasi** | 341 905 B flash (26 %), 22 784 B RAM (6 %), tanpa peringatan |
| **Kesetaraan jalur kendali** | diff `swingup_core.cpp` vs PDM: hanya cabang `clMode` dan gerbang `pdmMode`; rumus modulator, `deriv`, `swingLaw`, `estimateFd`, `defaultParams`, handover `clMode 0` identik |
| **Algoritma sub-pulsa** | uji numerik 200 periode untuk N = 1, 2, 4, 10: rata-rata jendela tepat sama dengan duty yang diminta; galat per periode maksimum ±1/N |
| **Static check** | `olcl_host.m` (rev): 0 pesan `checkcode` |
| **Selftest host** | lulus (parser biner 40 bita + CSV `REL`/`CENTRE`) |
| **Log kegagalan versi lama** | dianalisis: board reboot setelah ARM, `tick=0` (§1) |
| **Belum** | **belum diuji di perangkat keras** — termasuk apakah jalur PDM benar-benar kembali normal di board ini |
