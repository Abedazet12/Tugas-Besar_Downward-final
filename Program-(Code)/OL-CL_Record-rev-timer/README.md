# OL-CL_Record-rev-timer — modulator PDM di ISR timer

Sama dengan [OL-CL_Record-rev](../OL-CL_Record-rev/README.md), **satu perbedaan**:
modulator sigma-delta dijalankan oleh **ISR timer perangkat keras**, bukan dari
dalam loop kendali. Carrier jadi **bebas 200–8000 Hz** (tidak harus kelipatan
500 Hz), dan pulsanya tidak terikat jadwal loop.

Fitur lain identik dengan versi rev: `REL`/`STEP`/`FORCE`(+`CENTRE`),
`CLMODE 0|1`, `PDMMODE 0|1|2`, `DIR`, `FSOL`, `MOVEX`, host yang sama,
gesek tetap **satu suku**, amplitudo pulsa = `UMAX` (tidak ada `AMP`).

| Berkas | Isi |
|---|---|
| `esp32_olcl_timer/esp32_olcl_timer.ino` | Firmware: loop kendali + ISR modulator |
| `esp32_olcl_timer/swingup_core.h`, `.cpp` | Inti kendali (PDM base) + `clMode` + gerbang `pdmMode` |
| `esp32_olcl_timer/elo_*.h` | Tiga varian observer |
| `olcl_host.m` | Host MATLAB (sama dengan versi rev, `fpdm` 200–8000) |

---

## 1. Versi 4.0 panic, dan perbaikan 4.1

Versi pertama (`4.0-olcl-timer`) **panic** di kit. Buktinya terekam di `data_v1/`:

```
Guru Meditation Error: Core 1 panic'ed (LoadProhibited). Exception was unhandled.
PC      : 0x40084c10      EXCCAUSE: 0x0000001c (LoadProhibited)
EXCVADDR: 0x800858be      Backtrace: 0x40084c0d |<-CORRUPTED
#INFO reset_reason=4 (PANIC/exception)
```

Disimbolkan dengan ELF hasil build:

| Alamat | Simbol |
|---|---|
| `0x40084c0d`/`0x40084c10` | `_xt_lowint1` — pintu masuk interupsi level-1 (`xtensa_vectors.S:1118`) |
| `0x800858b2` (A0) | bukan bagian ELF: alamat flash/DROM yang **dibaca sebagai data** |

Dua fakta yang mempersempit penyebab:

1. Crash terjadi **tepat ketika ISR mulai benar-benar bekerja**, bukan saat alarm
   dinyalakan: pada `pdmMode=1` board hidup 1,6 s lalu panic begitu fase balance
   memasang PDM; pada `pdmMode=2` panic dalam 50 ms.
2. `CONFIG_FREERTOS_FPU_IN_ISR=y` (diperiksa di `sdkconfig` core 2.0.15), jadi
   float di ISR *seharusnya* boleh — teori "float di ISR" saja tidak menjelaskan.

**Perbaikan (4.1):** seluruh isi ISR dijadikan **integer fixed point Q10**
(duty × 1024). Tidak ada float, tidak ada pembagian, tidak ada pemanggilan fungsi.
Semua konversi float dikerjakan di loop:

```c
void IRAM_ATTR pdmISR() {              // integer murni
  if (!pdmAktif) return;
  int32_t acc = pdmAccQ + pdmCmdQ;     // Q10
  bool fwd;
  if (acc >= 0) { acc -= 1024; fwd = true; }
  else          { acc += 1024; fwd = false; }
  pdmAccQ = acc;
  if (dirSign < 0) fwd = !fwd;
  pdmSign = fwd ? 1 : -1;
  if (fwd) { GPIO.out_w1ts = PDMPIN_IN1; GPIO.out_w1tc = PDMPIN_IN2; }
  else     { GPIO.out_w1tc = PDMPIN_IN1; GPIO.out_w1ts = PDMPIN_IN2; }
}
```

Tambahan pengaman:

- ISR dipasang dengan **`ESP_INTR_FLAG_IRAM`** (`timerAttachInterruptFlag`), jadi
  handler tetap jalan walau cache flash mati; masker pin literal
  (`#define PDMPIN_IN1 (1u << 19)`) dengan `static_assert`, sehingga tidak ada
  pembacaan flash dari ISR.
- Disassembly (`objdump -d`) memastikan ISR hanya berisi `l32i / add / addmi /
  s32i / s8i`, tanpa `callx`, tanpa float, tanpa pembagian; literal di
  `_iram_text_start`.
- Modulasi hanya pada **pin arah** (EN dipegang `setMotor(uMax)` sekali oleh
  loop), jadi tidak ada `ledcWrite` dari konteks ISR.

**Hasil di kit (12-12-2026): panic hilang.** Dua run (`data/`, `pdmMode=1` dan
`2`, `FPDM 500`) berjalan 6,13 s dan 5,80 s tanpa `Guru Meditation`, tanpa
`reset_reason` PANIC, tidak ada banner boot di tengah run. Keduanya berhenti
karena **detektor jatuh bawaan firmware**:

```
#WARN berhenti: pendulum jatuh (|phi| > 1,20 rad)
```

Catatan jujur: penyebab pasti panic 4.0 belum terbukti (tidak ada probe); yang
terbukti adalah kapan ia terjadi dan bahwa beban non-trivial di ISR sekarang
hilang.

---

## 2. Kegagalan yang tersisa: handover saat cart di ujung ayunan

Pendulum berhasil diayun dan handover terjadi, tetapi LQR **kehilangan pendulum
±1 s kemudian** karena cart sudah mentok rel. Rekaman `data/` menunjukkan satu
pola yang konsisten.

| Run (12-12-2026) | x saat handover | max\|x\| fase balance | Hasil |
|---|---|---|---|
| `rev-timer` pdm1 | **−0,0741 m** | 0,128 | jatuh |
| `rev-timer` pdm2 | **+0,0774 m** | 0,134 | jatuh |
| `rev` burst `sw` | +0,0302 m | 0,118 | bertahan 26 s |
| `rev` burst `bal_elo0` | −0,0001 m | 0,047 | bertahan 29 s |
| `rev` burst `bal_vid` | +0,0001 m | 0,096 | bertahan 28 s |
| `rev` burst `bal_2` | −0,0001 m | 0,129 | jatuh |
| `rev` burst `bal_elo1` | +0,0002 m | 0,137 | jatuh |
| `rev` burst `bal_elo2` | −0,0000 m | 0,133 | jatuh |

Bacaan tabel itu: **batas praktis lintasan balance adalah \|x\| ≈ 0,12 m**
(85 % dari rel 0,140 m). Semua run yang melewati 0,128 m jatuh — termasuk tiga
run **versi burst** yang dulu dianggap "selalu berhasil". Jadi kegagalan ini
bukan khas versi timer; versi burst pun gagal bila catch-nya memaksa cart
mendarat di ujung rel.

Yang khas pada versi timer: **kedua** run handover tepat ketika cart berada di
ujung ayunan (`|x| ≈ xRefMax = 0,080 m`), sehingga LQR hanya punya ~0,06 m
ruang sebelum rel. Regresi duty-terpakai terhadap duty-diminta pada fase balance
memberi `slope = 1,05`, `offset = +0,03`, `corr = 0,91` — **modulator tidak
memberi galat penguatan**, jadi bukan itu penyebabnya.

Simulasi nominal (`catch_area`, `parameter_plant`, `K` firmware) dari keadaan
handover itu justru **konvergen** (cart tidak keluar dari [−0,074; 0]). Artinya
masalahnya bukan "di luar daerah catch", melainkan **margin**: di kit, lintasan
nyata melebar ke +0,086 lalu −0,128 (osilasi posisi), sementara simulasi nominal
tidak menangkap gesekan, kuantisasi encoder, dan derau estimator `EST 0`
(`phidot` rekaman melompat ±1,5 rad/s).

Kesimpulan operasional: **jangan biarkan handover terjadi saat cart jauh dari
tengah.** Firmware sudah punya knop untuk itu: `TRIG 1`.

---

## 3. Perubahan 4.2 (telemetri) dan cara memakai `TRIG`

**Bug telemetri yang diperbaiki.** `pdmSign` ditulis ISR *sesudah* pembalikan
`dirSign`, jadi dengan `DIR -1` (bawaan) kolom `u_duty`/`u_mean` di CSV
**terbalik tanda** terhadap duty yang diminta — pada data 12-12-2026 terlihat
sebagai `u_mean ≈ −demand`. Sekarang nilai telemetri dikembalikan ke tanda logis
(setara nilai balik `setMotor`), sehingga `R.u`/`R.uMean` sebanding dengan
permintaan kontroler, sama seperti versi rev. Ini hanya perbaikan pelaporan;
keluaran ke motor tidak berubah.

**`TRIG 1`** menambah dua syarat handover (selain energi, sudut, dan tanda
`phi·phidot`): cart harus berada dalam **±30 mm** dan kecepatannya **≤ 0,15 m/s**
pada dua sampel berurutan. Bila belum terpenuhi, firmware melanjutkan swing-up
(atau menunggu ayunan berikut) sampai cart lewat dekat tengah. Itu memberi LQR
ruang yang cukup — persis yang dimiliki semua run balance yang bertahan.

```matlab
olcl_host('trig',1);      % aktifkan kotak cart
olcl_host('save');        % simpan; TRIG ikut tersimpan
```

Kalau handover jadi terlalu jarang (swing-up berulang tanpa pernah masuk kotak),
longgarkan ke `cartBoxX` bawaan 30 mm → ubah di `defaultParams()` firmware
(`p.cartBoxX`), bukan di host.

---

## 4. Perbandingan dengan versi burst

| | `OL-CL_Record-rev` (burst) | `OL-CL_Record-rev-timer` (ini) |
|---|---|---|
| Pulsa dibentuk | di `controlTick()` | di ISR timer |
| Carrier | kelipatan 500 Hz (500…8000) | bebas 200…8000 Hz |
| Jitter pulsa | bergantung waktu komputasi loop | dari timer perangkat keras |
| Estimator menerima | duty diminta (N>1) / pulsa (N=1) | **duty diminta** |
| Risiko | rendah — sudah terbukti di kit | panic 4.0 sudah hilang, balance belum lolos |
| Flash / RAM | 341 905 B / 22 784 B | **351 405 B / 23 064 B** |

Keduanya memakai estimator yang sama untuk carrier > 500 Hz: satu pulsa tidak
lagi mewakili satu periode, jadi yang masuk ke model adalah **rata-rata** (duty
yang diminta). Pada 500 Hz versi burst tetap memakai pulsa (jalur PDM asli);
versi timer selalu memakai duty diminta.

---

## 5. Perintah

Sama dengan versi rev, satu perbedaan: `FPDM` menerima **200–8000 Hz bebas**.

| Perintah | Arti |
|---|---|
| `PDMMODE 0\|1\|2` | 0 PWM · 1 PDM hanya fase balance · 2 PDM semua mode (bawaan) |
| `FPDM <Hz>` | carrier 200–8000 Hz (bawaan 500), ditempatkan timer |
| `CLMODE 0\|1` | 0 swing-up+balance (bawaan) · 1 balance saja |
| `TRIG 0\|1` | 1 = handover hanya bila cart dalam ±30 mm dan ≤0,15 m/s |
| lainnya | `HELP` (lihat daftar lengkap di firmware) |

Host: `olcl_host('pdm',2)`, `olcl_host('fpdm',1700)`,
`olcl_host('arm',15,struct('pdm',2,'fpdm',2000,'trig',1))`.

---

## 6. Prosedur uji yang saya sarankan

Satu variabel berubah per langkah, supaya penyebabnya bisa dipisahkan:

```matlab
cd "Program-(Code)/OL-CL_Record-rev-timer"
olcl_host('open','COM5');
olcl_host('zero');                                  % pendulum menggantung, cart tengah
olcl_host('status');   % fw=4.2-olcl-timer, pdm=1, fpdm=500, trig=?
olcl_host('trig',1);  olcl_host('save');            % syarat kotak cart aktif

% 1) pembanding langsung dengan run yang jatuh: PDMMODE 1, FPDM 500
R = olcl_host('arm', 10, struct('pdm',1,'fpdm',500,'clmode',0));

% 2) bila sudah mau jatuh lagi: matikan PDM sama sekali (PDMMODE 0) -
%    kalau tetap jatuh, penyebabnya handover, bukan modulator
R = olcl_host('arm', 10, struct('pdm',0,'clmode',0));

% 3) uji modulator saja: pendulum ditegakkan manual, CLMODE 1
olcl_host('clmode',1);
R = olcl_host('arm', 10, struct('pdm',2,'fpdm',2000));
```

Yang dibaca setelah setiap run:

| Sinyal | Arti |
|---|---|
| `#INFO reset_reason=…` saat boot | bila bukan `power-on`/`software reset`, board crash di run sebelumnya |
| `#RUN … overrun=…` | beban loop; pada versi timer seharusnya ~0 |
| `R.x(1)` pada sampel pertama `mode==3` | posisi cart saat handover — inilah angka di tabel §2 |
| `max abs(R.x)` | bila > 0,12 m, di kit ini hampir pasti jatuh |
| `R.uMean` | sekarang bertanda benar; harus mendekati duty yang diminta, bukan menempel di ±1 |
| `R.reboot` (host) | `true` = banner boot muncul di tengah run |

Kalau langkah 3 (balance saja, tangan) **berhasil** berarti jalur PDM timer sehat
dan sisa masalahnya murni handover. Kalau langkah 3 juga jatuh, modulator timer
memang lebih buruk daripada burst: pada titik itu pakai
`OL-CL_Record-rev` (burst) untuk tugas besar, dan timer ini ditutup sebagai
eksperimen yang tidak lolos.

---

## 7. Status verifikasi

| Tingkat | Hasil |
|---|---|
| **Dikompilasi** | 351 405 B flash (26 %), 23 064 B RAM (7 %), tanpa peringatan |
| **Jalur kendali** | sama dengan versi rev: `deriv`, `swingLaw`, `estimateFd`, `defaultParams`; modulator hanya dipindah ke ISR |
| **ISR** | integer murni (Q10): tanpa float, tanpa pembagian, tanpa panggilan fungsi; dipasang dengan `ESP_INTR_FLAG_IRAM`; disassembly diverifikasi. Penambahan EST 3 hanya dua kenaikan `uint32` |
| **Static check** | `olcl_host.m`: 0 pesan `checkcode` |
| **Selftest host** | lulus |
| **Kesetaraan inti vs cermin** | `Matlab/verifikasi/core_est3_replay.m`: 15 000 langkah (EST 3 + bail-out + gangguan 12 N), mode dan flag sama, max\|Δu\| 4,9e-3 duty, max\|Δxdot\| 5,0e-6 m/s |
| **Konsistensi angka firmware** | `cek_konsistensi_firmware`: 72/72 butir cocok, bawaan 4/4 |
| **Diuji di kit** | panic 4.0 **hilang** (dua run, 6,1 s & 5,8 s, tanpa `reset_reason` PANIC); ELO diuji 12-12-2026 (§8) |
| **Belum diuji di kit** | `EST 3`, `SET FFGAIN`, `SET DETHR`, dan **bail-out** (§9) — semuanya sudah disimulasikan |
| **Belum lolos** | **balance setelah handover** — modus posisi cart; lihat §2 dan §8 |

---

## 8. Uji ELO di kit (12-12-2026): hasil, sebab, perbaikan

Delapan run berurutan (11.17–11.19) memakai firmware 4.2, `FPDM 2000`,
`TRIG 0`, `VISC 0`: empat dengan beda hingga (`#EST est=0`) dan empat dengan
ELO (`#EST est=1`, varian baku). Data: `data/`.

### 8.1 Hasil run

| Run | Estimator | Mode | Lama balance | max\|x\| | Hasil |
|---|---|---|---|---|---|
| `bal` | beda hingga | balance saja | 29,0 s | 17 mm | bertahan |
| `bal_2` | beda hingga | balance saja | 29,1 s | 75 mm | bertahan |
| `bal_elo` | ELO | balance saja | 6,2 s | **140 mm** | jatuh |
| `bal_elo_2` | ELO | balance saja | 29,2 s | 73 mm | bertahan |
| `sw` | beda hingga | swing-up | 25,8 s | 43 mm | bertahan |
| `sw_2` | beda hingga | swing-up | 25,6 s | 73 mm | bertahan |
| `sw_elo` | ELO | swing-up | 5,3 s | **140 mm** | jatuh |
| `sw_elo_2` | ELO | swing-up | 3,5 s | **139 mm** | jatuh |

Jadi ELO lolos 1 dari 4, beda hingga 4 dari 4. **Ketiga kegagalan ELO berakhir
dengan cart menabrak rel (|x| = 140 mm) saat pendulum masih tegak**, bukan
karena pendulum jatuh lebih dulu.

Rincian angka: `Matlab/estimator/hasil/analisis_elo_hw.txt` (dihitung
`analisis_elo_hw.m`), gambar `analisis_elo_hw.png`.

### 8.2 Estimator ELO-nya sendiri justru bagus

Dibandingkan turunan non-kausal 5 titik dari encoder (tanpa lag), pada fase
balance:

| Besaran | Beda hingga | ELO |
|---|---|---|
| Korelasi `xdot` estimasi vs turunan encoder | 0,85–0,95 | **0,985–0,996** |
| Korelasi `phidot` | 0,61–0,72 | **0,947–0,981** |
| Lag | 0 ms | 0 ms |
| Jitter `phidot` antar sampel | 0,23–0,32 rad/s | **0,06–0,10 rad/s** |
| RMS \|x estimasi − x encoder\| | 0 (memang disetel) | 0,14–0,41 mm |

Jadi ELO memang lebih halus **dan** tidak lebih lambat, dan posisinya tidak
melayang. Argumen "ELO gagal karena derau/lag/geser model posisi" tidak
didukung data ini.

### 8.3 Sebabnya: modus posisi cart, bukan estimator

Dua hal yang terlihat di data dan di simulasi:

1. **Handover ELO terjadi di posisi cart yang buruk.** Kondisi handover
   dievaluasi pada *state estimasi*. `sw_elo` memicu pada t = 3,82 s dengan
   |dE| = 0,91 % E\*, `phi` = −14,7° dan `phidot` = 1,2 rad/s — persis di ambang
   syarat energi — saat cart sudah di **x = −71,7 mm**. Dua run beda hingga
   memicu di t = 4,7–4,9 s saat cart di **x = −8 mm dan −2 mm**. Beda 2 ms pada
   `phidot` menggeser kapan ambang energi terpenuhi; pada ELO yang halus
   ambang itu terpenuhi lebih awal dan di titik ayunan yang salah.
2. **Modus posisi cart memang marginal di kit, dan gesek nyata lebih besar
   dari model.** Cermin firmware (`Matlab/swingup/cermin_firmware.m`) dengan
   plant `Fk` 2× model: beda hingga 74 mm, ELO 97 mm, dan **semua** estimator
   mendekati rel. Artinya yang membatasi bukan estimator, melainkan gesek yang
   tidak cocok dengan model feedforward (`Fk = 2,235 N` vs breakaway
   `Fs = 3,967 N`).

### 8.4 Perbaikan yang tersedia

**a. `TRIG 1` (wajib untuk run ELO).** Menutup kasus `sw_elo`: handover hanya
bila cart dalam ±30 mm dan |xdot| ≤ 0,15 m/s. Tidak menolong `sw_elo_2`
(handover di −18 mm) maupun `bal_elo` (cart di tengah), karena keduanya
kegagalan modus posisi.

**b. `SET FFGAIN` (baru, tanpa kompilasi ulang).** Penguat feedforward gesek
Coulomb. Simulasi PDM 2 kHz, 6 kondisi awal, 12 s (`uji_elo_ff.m`):

| Plant | Estimator | ff = 1,0 | ff = 1,5 | ff = 2,0 |
|---|---|---|---|---|
| nominal | beda hingga | 21,6 mm | 23,6 mm | 26,7 mm |
| nominal | ELO | 21,7 mm | 24,1 mm | 26,8 mm |
| `Fk` 2× | beda hingga | 73,6 mm | 51,2 mm | **22,7 mm** |
| `Fk` 2× | ELO | 97,5 mm | 75,7 mm | **51,7 mm** |

Menaikkan `FFGAIN` menolong besar bila gesek nyata di atas model, dengan
ongkos kecil bila model sudah pas. Mulai dari **1,3–1,5**, bukan langsung 2,0.

**c. `EST 3` — ELO dengan duty terealisasi (baru).** Model observer memakai
rata-rata pulsa PDM yang **benar-benar** dikirim pada periode sebelumnya
(dihitung ISR dengan dua pencacah `uint32`), bukan duty yang diminta; koreksi
dilakukan sebelum hukum kendali sehingga state yang dipakai berumur satu
sampel lebih segar. Pada carrier 2 kHz hanya ada 4 pulsa per periode, jadi
rata-rata duty satu periode bisa menyimpang sampai ±0,25 duty dari permintaan
— itulah galat model yang dihapus.

| Uji (PDM 2 kHz, cermin firmware) | Galat RMS `vx` | Galat RMS `phidot` | max\|x\| (`Fk` 2×) |
|---|---|---|---|
| EST 1 ELO lama | 5,2–7,1 mm/s | 38–61 mrad/s | 97,5 mm |
| EST 3 ELO duty-nyata | **3,5–5,1 mm/s** | 30–61 mrad/s | 96,5 mm |

Hasil `uji_elo_pdm.m`. Keuntungannya pada kualitas estimasi, **bukan** pada
ketahanan terhadap rel — jadi anggap ini penyempurnaan observer, bukan obat
kegagalan §8.1.

Catatan penting dari sapuan `kgain` (`uji_elo_gain.m`): `kgain` 0,5–2,0 hanya
mengubah max|x| < 5 % pada plant yang mismatch, dan **`kgain` 2,0 pada EST 3
tidak stabil** (6/6 run menabrak rel) karena L hasil Riccati bukan gain yang
boleh diskalakan sembarang pada struktur koreksi-sebelum-kendali. Jangan
memakai `EST 3` bersama `ELO 1`/`ELO 2` tanpa mendesain ulang L.

**d. Protokol uji.** Satu run bukan bukti: `bal_elo` dan `bal_elo_2` memakai
konfigurasi identik tetapi hasilnya berbeda. Minimal 2 repetisi per estimator,
dan yang dibandingkan adalah `max|x|` serta waktu sampai |x| > 0,10 m, bukan
hanya "bertahan/jatuh".

### 8.5 Urutan uji yang disarankan

```matlab
cd "Program-(Code)/OL-CL_Record-rev-timer"
olcl_host('open','COM5');
olcl_host('zero');
olcl_host('trig',1);  olcl_host('save');
olcl_host('clmode',1);                  % balance saja, tangan menegakkan

olcl_host('est',0); R = olcl_host('arm', 15, struct('pdm',1,'fpdm',2000));  % acuan
olcl_host('est',1); R = olcl_host('arm', 15, struct('pdm',1,'fpdm',2000));  % ELO lama
olcl_host('est',3); R = olcl_host('arm', 15, struct('pdm',1,'fpdm',2000));  % ELO duty-nyata
olcl_host('set','ffgain',1.3);          % bila max|x| masih > 80 mm, ulangi
```

Baca `#GAIN ... ff=…` di log untuk memastikan `FFGAIN` tercatat, dan
`#EST est=…` untuk memastikan estimator yang diuji.

### 8.6 Status

Ringkasan tingkat verifikasi ada di §7. Yang perlu diingat: analisis §8.1–8.2
berasal dari data kit, §8.4 dari simulasi; hanya `EST 0/1` yang sudah diuji
di kit, sedangkan `EST 3` dan `SET FFGAIN` baru dikompilasi, disimulasikan, dan
diperiksa kesetaraannya dengan cermin MATLAB.

---

## 9. Ambang energi yang bisa disetel + bail-out (recovery)

Dua tambahan atas permintaan 12-12-2026:

1. **`SET DETHR <fraksi>`** — jendela energi handover `|dE|/E*` yang sebelumnya
   tetap 1 %. Host: `olcl_host('set','dethr',0.02)`. Nilai tercatat di baris
   `#BAIL ... dethr=…` sehingga ikut terekam di log.
2. **Bail-out (recovery)** — bila LQR diperkirakan tidak bisa menahan cart
   tanpa menabrak rel, kontroler **melepaskan pendulum**, membiarkannya jatuh,
   lalu swing-up dan menangkap lagi. Bukan sekadar "mati saat mentok":
   keputusannya diambil sebelum rel tercapai.

### 9.1 Cara kerja bail-out

Tiap tick, selama mode balance (`mode 3`) di `CLMODE 0`, firmware:

1. memprediksi 150 langkah (300 ms) ke depan dengan **model linear diskret**
   `z(k+1) = Ad z + Bd u`, `u = sat(-K z + u_ff)`, mulai dari state estimasi.
   `Ad`, `Bd` di-hardcode di `defaultParams()` (hasil `expm` MATLAB, `Ts` 2 ms).
   Feedforward gesek dikurangkan lagi sebelum masuk model (`u_model = u - u_ff`),
   karena tugas feedforward memang membatalkan gesek nyata sedangkan model
   linear tidak memuat gesek. Tanpa koreksi itu prediksi terlalu jauh
   (0,15 m vs plant nyata 0,10 m pada `xdot` 0,35 m/s) dan bail-out terlalu
   sering — persis kejadian run 13:33 (§9.4).
2. **bail** bila salah satu terjadi:
   - prediksi `|x|` melewati `xBail` (bawaan 0,120 m; rel 0,140 m), atau
   - prediksi `|phi|` melewati `phiBail` (bawaan 1,05 rad), atau
   - `|x|` sudah melewati `1,25 xBail`, atau `|phi|` sudah melewati `phiBail`.
3. saat bail: `trig` dikosongkan, integral energi dan model acuan cart
   di-nol-kan, lalu `mustFall` diaktifkan. Selama `mustFall`, handover
   **dilarang** sampai `|phi| > phiReArm` (bawaan 1,60 rad ≈ 92°, yaitu lewat horizontal), jadi
   urutannya dijamin: balance → lepas → jatuh → swing-up → handover → balance
   (bukan langsung menangkap lagi di posisi cart yang sama).

Keputusan itu murah (150 × 4 keadaan, hanya tambah/kali) dan **tidak** memakai
float berat atau pembagian, jadi aman di loop 500 Hz.

Telemetri: bit `0x02` = bail pernah terjadi (menempel sepanjang run), bit
`0x04` = bail pada sampel itu; firmware juga mencetak
`#BAILOUT x=… xdot=… phi=…` sekali per kejadian. Sengaja **bukan** `#WARN`:
host memakai `#WARN berhenti` sebagai tanda run berakhir (lihat §9.4).

### 9.2 Hasil simulasi (PDM 2 kHz, cermin firmware)

Gangguan = gaya dorong pada cart 80 ms, 1 s setelah handover, `TRIG 1`.
`uji_bail.m`, 30 s, satu kondisi awal (pendulum menggantung, lalu swing-up),
`FFGAIN` 1,0 (FD) / 1,2 (ELO):

| Estimator | Gangguan | bail 0 | bail 1 |
|---|---|---|---|
| beda hingga | 12 N | **rel, gagal** | max\|x\| 87 mm, ditangkap lagi 6,2 s |
| beda hingga | 15 N | gagal (phi 69°) | max\|x\| 129 mm, ditangkap lagi 9,7 s |
| beda hingga | 20 N | rel | rel (tidak tertolong) |
| ELO | 9 N | **rel, gagal** | max\|x\| 88 mm, ditangkap lagi 7,4 s |
| ELO | 12 N | gagal (phi 69°) | max\|x\| 111 mm, ditangkap lagi 12,5 s |
| ELO | 15–20 N | rel | rel (tidak tertolong) |

Bacaan: bail-out menyelamatkan gangguan yang **masih ada waktu untuk bereaksi**
(±12–15 N·80 ms); gangguan 20 N mendorong cart 14 cm dalam ~50 ms sehingga
tidak ada kontroler yang bisa mencegahnya. Tanpa bail, kegagalan berakhir di
rel; dengan bail, kerugiannya hanya kehilangan pendulum yang di-swing-up ulang dari\ndasar (karena phiReArm 1,60 rad, bukan tangkap ulang 1 s kemudian).

### 9.3 Perintah

```matlab
olcl_host('bail',1);                      % aktifkan bail-out (bawaan firmware: 1)
olcl_host('set','dethr',0.02);            % jendela energi 2% (bawaan 1%)
olcl_host('set','xbail',0.100);           % batas prediksi lebih konservatif
olcl_host('set','phire',0.60);            % wajib jatuh lebih dalam dulu
olcl_host('bail',0);                      % nonaktifkan (perilaku lama)

% uji gangguan: balance dulu, lalu dorong cart
olcl_host('trig',1); olcl_host('save');
R = olcl_host('arm', 20, struct('pdm',1,'fpdm',2000,'bail',1));
```

`dethr`, `xbail`, `phibail`, `phire`, `wcatch`, `bailn`, dan `BAIL` ikut tersimpan bila
`SAVE` dikirim (tidak berubah diam-diam tanpa `SAVE`). Nilai efektifnya selalu
tercetak di baris `#BAIL` pada setiap `SHOW`/`ARM`, jadi ikut terekam di log.

Host menandai kejadian bail: `R.bail` bernilai `true` dan setelah run dicetak
`bail-out terjadi (flag 0x02) …`; urutan `R.mode` menunjukkan
`3 → 2 → 3` (balance → lepas → swing-up → balance lagi).

### 9.4 Run 13:33 yang berhenti tepat setelah bail-out

Gejala: firmware mencetak `#WARN bail-out: x=+0.001 m xdot=+0.362 m/s …`,
lalu run langsung berakhir (11,7 s) dan pendulum tidak di-swing-up lagi.

Sebabnya **bukan** firmware: `olcl_host.m` menghentikan akuisisi begitu
melihat `#WARN` di aliran serial (dulu satu-satunya `#WARN` saat run adalah
`#WARN berhenti: …`). Pesan bail-out memakai awalan yang sama, jadi host
mengira run sudah berhenti dan mengirim `STOP`.

Perbaikan:

- firmware mencetak `#BAILOUT …` (bukan `#WARN`);
- host hanya berhenti pada `#WARN berhenti` (abort sungguhan), bukan sembarang
  `#WARN`, dan mencatat `R.bail` dari bit `0x02`.

Selain itu, bail di run itu **marginal**: keadaan terekam (`x` = 1 mm,
`xdot` = 0,36 m/s, `phi` = −1°) diprediksi mencapai `|x|` = 0,105 m, sedangkan
simulasi plant nyata memberi 0,101 m — jadi LQR masih sanggup. Karena itu
`xBail` bawaan dinaikkan 0,105 → **0,120 m** (margin 20 mm ke rel) dan
prediksi sekarang memperhitungkan gesek (§9.1). Pada keadaan run itu prediksi
baru = 0,103–0,105 m, di bawah ambang 0,120 m → tidak bail.

### 9.5 Kenapa pemulihan berulang cepat (analisis `data_v5`)

Run `sw_elo_disturbance_20261212_141718` (EST 3, `ff=1,20`, `XB 0,105`,
`xlim 0,130`) menunjukkan pola **tangkap → bail → tangkap** berulang:

| t [s] | kejadian | keadaan |
|---|---|---|
| 5,22 | handover awal | x +24 mm, phi 29°, phidot −3,3 |
| 8,01 | **bail** | x −25 mm, xdot **+0,48** (cart lepas dari macet) |
| 8,98 | handover | x +13 mm, phi 27°, phidot −3,0 |
| 11,59 | **bail** | x +2 mm, phi 3,7°, phidot +1,0 |
| 13,31 | handover | x +6 mm, phi 29°, phidot −3,5 |
| 16,23 | **bail** | x −5 mm, phi 3,8°, phidot +1,1 |
| … | berulang sampai 30 s | |

Dua sebab, keduanya bukan "hukum swing-up terlalu agresif":

1. **Zona mati gesek statik.** Cart tertahan di −33,8 mm selama ≥0,3 s
   (`xm` tidak berubah satu count pun) sementara `u_mean` naik 0 → 0,52,
   lalu **lepas mendadak** dan meluncur 0,41 m/s. Feedforward hanya
   membatalkan gesek kinetik (`Fk` = 2,24 N); untuk lepas perlu `|u| > Fs/ku`
   ≈ 0,70 duty. Jadi koreksi kecil LQR tidak melakukan apa-apa sampai duty
   menumpuk, lalu cart melompat. `Fs` (3,967 N) sudah ada di firmware tetapi
   belum dipakai sebagai kompensasi.
2. **Batas rel.** Keadaan sesudah tangkapan (phi ≈ 4°, phidot ≈ 1,0 rad/s)
   menuntut cart berjalan **≈ 0,12 m** (simulasi plant nonlinear: max|x|
   0,106–0,117 m). Dengan rel 0,13 m dan `xBail` 0,105 m, kontroler memang
   harus bail — jadi bail di 11,59/16,23 itu benar, bukan salah picu.

Yang berubah sekarang: setelah bail, `phiReArm` 1,60 rad memaksa pendulum
jatuh lewat horizontal dulu, sehingga pemulihan adalah swing-up penuh
(6–12 s), bukan tangkap ulang 1 s kemudian yang langsung memicu bail lagi.
Opsi `SET WCATCH <rad/s>` disediakan bila ingin menangkap lebih pelan; catatan:
batas laju yang lebih ketat dari jendela energi (mis. 2,0 rad/s pada
`dethr` 1 %) membuat handover **tidak pernah** terpenuhi (sudah diuji), jadi
bawaan 0 = tanpa batas.

Sisa pekerjaan yang paling berdampak: **kompensasi gesek statik** (pakai `Fs`
saat `|xdot|` kecil, dengan transisi halus supaya tidak chattering). Itu yang
menghapus lompatan 0,4 m/s dan membuat pompa energi swing-up sinkron.



