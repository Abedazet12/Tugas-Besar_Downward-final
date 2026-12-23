# Analisis PDM vs PWM dari log uji kit

Perbandingan performa **realisasi duty** PDM (pulse-density modulation, sigma-delta
orde-1, pulsa +-UMAX tiap 2 ms) dengan **PWM kontinu** pada fase balance kit
pendulum-cart, memakai lima log uji 11-12-2026 di
`Program-(Code)/Swing-Up-Kit-Pendulum_PDM/data/`.

Jawaban singkat: **PDM tiga kali lebih baik** pada amplitudo cart fase balance
(median p2p 15-18 mm vs 53,6 mm), konsisten di ketiga run PDM, dengan **tuntutan
duty 25 % lebih kecil** dan **satu-satunya perbedaan mekanisme yang terukur**:
dengan PDM gaya aktuator tidak pernah masuk pita gesek statik. Tetapi PDM masih
**19x** di atas simulasi (2,0 mm), sedangkan PWM hanya 3x di atas simulasinya
(34,9 mm) - jadi masalah sisa amplitudo **bukan** pada realisasi duty.

## 1. Data dan setelan

Semua angka setelan dibaca dari `R.cfg` tiap berkas, bukan dari namanya
(`muat_log_pdm.m`). Telemetri 100 Hz (`TDEC 5`), `UMAX 1,0` untuk kelima run.

| log | est | visc | pdm | xlim | x_ref | balance mulai | durasi | catatan |
|---|---|---|---|---|---|---|---|---|
| `fw_fd_pdm` | 0 | 0 | 1 | 0,120 | 3,9 mm | 3,99 s | 20,5 s | pasangan bersih dgn `fw_fd_pwm` |
| `fw_fd_pwm` | 0 | 0 | 0 | 0,120 | 8,2 mm | 3,89 s | 20,5 s | pembanding PWM |
| `fw_elo_pdm` | 1 | 0 | 1 | 0,120 | -6,3 mm | 5,82 s | 20,5 s | |
| `fw_elo_pdm_visc` | 1 | 1 | 1 | 0,120 | -12,7 mm | 5,64 s | 20,5 s | flag beda dari run di atas |
| `fw_elo_pwm` | 1 | 0 | 0 | 0,130 | 11,5 mm | 3,81 s | 6,5 s | **berhenti sendiri** (xlim), tidak sebanding |

Hanya pasangan `fw_fd_pdm` vs `fw_fd_pwm` yang setelannya identik (`est=0`,
`visc=0`, `umax=1,0`, `xlim=0,120`); pasangan ELO berbeda `visc` dan `xlim` dan
run PWM-nya gagal, jadi dipakai sebagai bukti pendukung, bukan pembanding utama.

## 2. Dua macam "duty" (dan satu temuan metodologis)

Log menyimpan `u` (duty yang DITERAPKAN) dan `uMean` (rata-rata 210 ms dari `u`),
serta state estimasi. Ketiganya tidak dapat dipakai sembarangan:

1. **`u` pada PDM selalu +-1** - itu definisi modulatornya, bukan usaha kendali.
   Jadi `rms(u)=1,000` dan `|u|>=0,98` pada 100 % sampel PDM adalah **bukti
   modulator bekerja**, bukan ukuran usaha.
2. **`uMean` pada PDM beralias dan tidak boleh dipakai.** Pulsa PDM berjalan
   500 Hz; telemetri mencuplik tiap sampel ke-5, sehingga fase pulsa terkunci
   ke cuplikan. Gejalanya di data: `uMean` hanya bernilai kelipatan 1/21 dan
   mencapai +-0,90 sementara hukum kendali menuntut 0,4-0,5;
   `RMS(uMean - uCmd) = 0,39..0,48`. Jaminan modulator
   `mean(u) = uCmd +- 2/N` hanya berlaku untuk N langkah kendali **berurutan**,
   bukan untuk subsampelnya. (Pada PWM angkanya 0,29-0,34, murni efek
   penghalusan `movmean`, karena `u` dan `uCmd` identik sampai 1e-4.)
3. Karena itu **usaha kendali diukur dari `uCmd`** yang disusun ulang dari state
   estimasi dengan hukum firmware (`padankan_duty.m`):

   ```
   u_fb = -(K(1)*x + K(2)*phi + K(3)*xdot + K(4)*phidot)
   u_ff = (Fk/ku)*tanh(xdot/vs)        [+ (beq/ku)*xdot bila VISC 1]
   uCmd = sat(u_fb + u_ff, +-UMAX)
   ```

   Penyusunan ulang ini **terbukti tepat** pada `fw_fd_pwm`: galat RMS terhadap
   `u` terekam = 0,000 (batas pembulatan float32). Pada run ELO galatnya lebih
   besar karena telemetri menyimpan state sesudah langkah observer; hal ini
   dilaporkan, bukan dianggap kesalahan.

Metrik amplitudo dilaporkan dua cara: `p2p` satu jendela 5 s (untuk
kesinambungan dengan `analisis-amplitudo-cart-balance/`) dan **`p2p_geser_med`**,
yaitu median p2p bergerak 1 s sepanjang jendela. Yang kedua penting: `p2p` satu
jendela mudah dikuasai satu lonjakan. Contohnya `fw_elo_pdm_visc` - p2p 107,2 mm
tetapi median 17,8 mm karena 107 mm itu berasal dari dua lonjakan 60-80 mm,
bukan ayunan menerus.

Definisi "cart diam": jangkauan `xm` dalam 50 ms <= 1,05 count encoder (43,8 um).

## 3. Hasil

Jendela 5 s terakhir (t = 15,5..20,5 s), transien handover 1,5 s dibuang.

| log | p2p [mm] | **med [mm]** | rms [mm] | phi_p2p [deg] | uCmd rms | cmdSat [%] | dead_app [%] | diam_frac [%] |
|---|---|---|---|---|---|---|---|---|
| `fw_fd_pdm` | 38,6 | **17,5** | 12,7 | 1,80 | 0,512 | 9,8 | 0,0 | 8,8 |
| `fw_fd_pwm` | 103,7 | **53,6** | 34,4 | 4,95 | 0,683 | 27,4 | 56,8 | 3,2 |
| `fw_elo_pdm` | 28,2 | **15,1** | 7,7 | 2,93 | 0,393 | 0,0 | 0,0 | 0,2 |
| `fw_elo_pdm_visc` | 107,2 | **17,8** | 31,7 | 5,11 | 0,460 | 1,6 | 0,0 | 0,4 |
| `fw_elo_pwm` | 245,6 | **244,8** | 95,4 | 352 (jatuh) | 0,953 | 80,2 | 6,0 | 20,7 |

`med` = median p2p bergerak 1 s. `cmdSat` = bagian waktu kendali menuntut
|uCmd| >= 0,98. `dead_app` = bagian waktu |u terapan| < u0 = 0,699.

### Pasangan bersih: `fw_fd_pwm` vs `fw_fd_pdm`

| metrik | PWM | PDM | PWM/PDM |
|---|---|---|---|
| p2p 5 s [mm] | 103,7 | 38,6 | **2,69** |
| median p2p geser 1 s [mm] | 53,6 | 17,5 | **3,05** |
| persentil 90 p2p geser [mm] | 94,8 | 32,7 | 2,90 |
| rms [mm] | 34,4 | 12,7 | 2,70 |
| \|xm - mean\| maks [mm] | 54,0 | 24,2 | 2,23 |
| phi p2p / puncak [deg] | 4,95 / 2,79 | 1,80 / 0,90 | 2,75 / 3,10 |
| duty diminta rms [-] | 0,683 | 0,512 | 1,33 |
| tuntutan saturasi [%] | 27,4 | 9,8 | 2,80 |
| duty terapan di bawah u0 [%] | 56,8 | 0,0 | - |
| puncak spektrum `xm` | 0,33 Hz / 46,9 mm | 0,27 Hz / 18,0 mm | 2,60 |
| puncak kedua | 0,80 Hz / 7,2 mm | - | - |
| waktu handover [s] | 3,89 | 3,99 | 0,98 |

### Konsistensi antar run PDM

Median p2p bergerak 1 s pada 5 s terakhir: **17,5 / 15,1 / 17,8 mm** untuk
`fw_fd_pdm` / `fw_elo_pdm` / `fw_elo_pdm_visc` - sebaran hanya 1,18x, padahal
estimator, flag `visc`, dan posisi awal berbeda. Sebelumnya `fw_elo_pdm` dan
`fw_elo_pdm_visc` tampak berbeda 3,8x (28,2 vs 107,2 mm); ternyata perbedaan itu
dari metrik `p2p` yang dikuasai dua lonjakan di run `visc`. Run PWM yang valid
memberi 53,6 mm, yaitu **3,1x** di atas kelompok PDM.

## 4. Mengapa PDM lebih baik - dan apa yang belum beres

**Mekanisme (terukur, bukan dugaan).** `dead_app` memisahkan kedua kelompok
secara mutlak dan tidak bergantung lintasan:

- PWM: `u` terapan **= `uCmd`, jadi 56,8 % waktu gaya aktuator berada di bawah
  gaya breakaway Fs = 3,97 N dan hanya keluar dari pita itu dengan menyentuh
  saturasi 27,4 % waktu. Deret gayanya dwimoda (besar/mati) - pemicu limit
  cycle gesek yang memang bertahan sepanjang 16 s terakhir (puncak 78-80 mm
  pada t = 7, 10, 13, 16, 19 s).
- PDM: `|u|` terapan selalu 1,0 (0 % di bawah u0), sehingga gaya sewaktu-waktu
  selalu 5,67 N > Fs dan gesekan yang bekerja adalah gesekan kinetik Fk = 2,235 N
  - persis yang diasumsikan `deriv()` firmware dan feedforward (Fk/ku).
  `uCmd` yang diminta pun jauh lebih jarang menuntut saturasi (0,0-9,8 % vs
  27,4-80,2 % di semua run), jadi aktuator tidak lagi menjadi batas.

Konsekuensi lain: PDM meminta gaya lebih kecil (`uCmd` rms 0,512 vs 0,683),
tetapi menyebabkan gerak lebih kecil - arah yang benar untuk loop yang
sebelumnya "dipaksa" bekerja di daerah gesek statik.

**Harga yang dibayar.** `rms(u)` terapan PDM 1,000 vs PWM 0,683 -> arus/tegangan
motor RMS 1,46x, rugi tembaga I^2R sekitar **2,14x**, dan arus berbalik penuh tiap
2 ms. Suhu dan arus motor belum diukur.

**Yang belum beres.** Rasio perbaikan di perangkat (2,7-3,1x) jauh lebih kecil
daripada di simulasi (34,9 mm D0 -> 2,04 mm S3 = 17x). PDM di kit 38,6 mm,
**19x** di atas simulasi; PWM 103,7 mm, "hanya" 3x di atas simulasi D0 34,9 mm.
Artinya realisasi duty bukan lagi hambatan utama, dan sisa amplitudo menghukum
PDM **relatif lebih berat**. Kandidat penyebab (belum dipisahkan oleh data ini):

1. Gesekan/backlash nyata jauh lebih besar dari `Fs = 3,967 N`,
   `Fk = 2,235 N` di `parameter_plant.m` (handoff: median log 77,4 mm
   menyiratkan u0 kit > 0,90).
2. Pulsa +-1 tiap 2 ms tidak menghasilkan gaya +-5,67 N yang sama: konstanta
   waktu listrik motor L/R sebanding periode pulsa, dan L298N menjatuhkan
   ~1,4-2 V. Ini akan mengurangi otoritas gaya PDM **hanya** pada PDM.
3. Estimasi tetap menyumbang (`fw_elo_pdm` punya puncak 3,2 Hz / 4,4 mm -
   cocok dengan dugaan rattle 0,285 s di handoff, tetapi amplitudonya kecil,
   jadi bukan penyebab utama).

**Keterbatasan analisis ini.** Satu run per setelan; tidak ada ulangan dengan
kondisi awal identik, jadi sebaran run-ke-run tidak diketahui dan angka
"3x" adalah satu pasangan, bukan rerata. `fw_elo_pwm` gagal (jatuh, xlim 0,130)
dan tidak boleh dipakai sebagai pembanding. Fase balance juga belum tunak
(rms 5 s pertama -> terakhir: PWM 42,9 -> 34,4 mm, PDM 14,6 -> 12,7 mm), jadi
semua angka adalah amplitudo pada waktu yang sama, bukan amplitudo limit cycle.

## 5. Handover: mengapa `fw_elo_pdm` berputar 360 dulu

Syarat trigger (`swingup_core.cpp` baris 269-284, angka `Matlab/syarat_handover.m`,
identik):

| syarat | rumus | ambang |
|---|---|---|
| c1 energi | `\|dE\| <= dEThr*Estar`, `dE = Estar - Ep`, `Ep = 0,5*Jp*w^2 + mgl*(cos(phi)+1)` | 5,49 mJ (1 % dari 0,5494 J) |
| c2 sudut | `\|wrapPi(phi)\| <= phiThr` | 30 deg |
| c3 arah | `phi*w <= 0` (menuju tegak) | — |
| dwell | syarat benar pada `trigDwell` sampel berurutan | 2 sampel (4 ms) |
| TRIG 0 | kotak cart 30 mm / 0,15 m/s **tidak** disyaratkan | tidak aktif |

Karena `Ep` memuat energi kinetik, **syarat c1 bukan "dekat puncak" melainkan
sebuah cincin**: pada tiap sudut hanya satu rentang kecepatan yang lolos.

Rumus energi itu sendiri (firmware baris 222-223, cermin `cermin_firmware.m`
baris 47-48, `P.E_upright` di `parameter_plant.m`) adalah energi mekanik
**pendulum saja** dengan poros dianggap diam:

```
Ep   = 0,5*Jp*phidot^2 + mgl*(cos(phi) + 1)      -> Ep = 0 saat menggantung diam
Estar = 2*mgl                                     -> Ep di tegak, diam
dE   = Estar - Ep = mgl*(1 - cos(phi)) - 0,5*Jp*phidot^2
```

dengan `mgl = 0,27468 J`, `Estar = 0,54936 J`, `Jp = 5,844e-3 kg.m^2` (inersia
terhadap poros). Tidak termasuk energi kinetik cart maupun suku kopel
`ml*xdot*phidot*cos(phi)`; cart hanya masuk lewat `dEp/dt`:

```
dEp/dt = ml*cos(phi)*xdd*phidot - Bth*phidot^2 - Fp*phidot
       ~ ml*B3*u*phidot*cos(phi)        (dipakai sebagai Gpump di desain_swingup.m)
```

Itulah sebabnya pompa energi berbentuk `(ke*dE + ki*int(dE)) * (phidot*cos(phi))`.

| \|phi\| | w_min | w_max |
|---|---|---|
| 0 deg | 0,00 | 1,37 rad/s |
| 15 deg | 1,15 | 2,25 |
| 20 deg | 1,95 | 2,75 |
| 25 deg | 2,63 | 3,27 |
| 30 deg | 3,27 | 3,80 |

Yang terjadi di tiap log (`analisis_handover.m`):

| log | pintu sebelum trigger | nilai di pintu | sebab ditolak |
|---|---|---|---|
| `fw_fd_pdm` | 1 | 3,98 s: 26,2 deg, w -3,20, dE -1,8 mJ | lolos (pintu pertama) |
| `fw_fd_pwm` | 1 | 3,90 s: 26,0 deg, w +2,77, dE +5,4 mJ | lolos |
| `fw_elo_pdm` | 3 | 4,04 s: 16,1 deg, w +0,04, dE **+10,7** | c1 (kurang 2x) + c3 (titik balik) |
| | | 5,03 s: 0,4 deg, w **+2,01**, dE **-9,3** | c1 (kelebihan 1,7x) + c3 (sudah lewat) |
| | | 5,83 s: 25,6 deg, w +3,22, dE -5,4 | lolos |
| `fw_elo_pdm_visc` | 2 | 4,87 s: 0,2 deg, w +2,26, dE -15,1 | c1 + c3 |
| | | 5,64 s: 26,9 deg, w +3,44, dE -8,7 | c1 (marginal) lalu lolos |
| `fw_elo_pwm` | 1 | 3,82 s: 25,4 deg, w +3,05, dE +0,2 | lolos |

Temuan:

1. **Kelima run tertangkap pada \|phi\| = 25-27 deg dengan \|w\| = 2,5-3,4 rad/s**,
   yaitu di dalam cincin, **bukan di puncak**. Di puncak cincin hanya
   mengizinkan \|w\| <= 1,37 rad/s, sedangkan pendulum yang naik sampai puncak
   hampir selalu tiba lebih cepat dari itu (di log: 2,01 dan 2,26 rad/s, dua-duanya
   ditolak). Jadi syarat c1-lah yang menentukan, dan c2 (30 deg) hampir selalu
   sudah terpenuhi lebih dulu.
2. Pada `fw_elo_pdm` pintu pertama gagal karena **energi kurang 10,7 mJ**:
   pendulum berhenti 16 deg di bawah puncak (w ~ 0) lalu jatuh lagi. Pada
   lintasan puncak pertama (5,03 s) gagal karena **energi kelebihan 9,3 mJ**:
   tiba di puncak dengan 2,01 rad/s. Karena kelebihan itulah ia melewati puncak,
   berputar satu kali (\|w\| puncak 13,9 rad/s di titik terendah), lalu
   tertangkap pada 5,82 s di 26 deg saat kecepatannya sudah turun ke dalam cincin.
3. Bukan kesalahan estimator: pada 5,00 s `phim` = -3,1 deg vs `phihat` = -2,8 deg
   dan w = 1,81 rad/s, jadi ELO tidak "membohongi" syarat - energinya memang
   berlebih.
4. Penyebab struktural: pompa energi menambah **~21 mJ per ayunan** (dari +10,7 mJ
   pada 4,04 s ke -10,6 mJ pada 5,00 s), sedangkan lebar jendela hanya +-5,49 mJ.
   Jadi masuk cincin itu **4x lebih kecil daripada langkah pompa** - handover
   pertama terjadi karena beruntung. `fw_fd_pdm` beruntung pada pintu pertama
   (dE -1,8 mJ); `fw_elo_pdm` tidak.

Usulan (belum diuji, urut dari termurah):

- `dEThr` 1 % -> 2 %: pintu 4,04 s (16 deg, w ~ 0) akan diterima. Secara cincin,
  jendela 2 % mengizinkan \|w\| <= 1,94 rad/s di puncak dan 2,4-3,9 rad/s di
  25-30 deg, sedangkan LQR sudah terbukti menangkap 2,5-3,9 rad/s tanpa jatuh -
  jadi risikonya kecil. Uji di `Matlab/swingup/` (cermin firmware memakai
  `syarat_handover.m` yang sama) sebelum diunggah.
- Beri deadband pada pompa: bila `|dE| < ~20 mJ`, kecilkan `ke`/`ki` supaya
  penambahan terakhir kecil, bukan 21 mJ.
- Konsekuensi handover terlambat: waktu handover 3,98 -> 5,82 s dan pemakaian
  rel cart bertambah (puncak ~76 mm dari batas 120 mm); pada IC yang sedikit
  lebih buruk ini bisa menyentuh `xlim` seperti `fw_elo_pwm`.

## 6. Telemetri: pengukuran vs estimasi, dan apakah ELO bertunda

Kerangka 40 bita memuat **kedelapan** medan ini (`xm, phim, xhat, phihat,
xdot_hat, phidot_hat, u, dE`), jadi pengukuran dan estimasi ada sekaligus:

| medan | arti | di struct host |
|---|---|---|
| `xm`, `phim` | posisi cart dan `phi = theta - pi` dari encoder (terkuantisasi 41,7 um / 1,57 mrad) | `R.xm`, `R.phim` |
| `xhat`, `phihat`, `xdot_hat`, `phidot_hat` | state estimasi yang dipakai hukum kendali | `R.x`, **`R.phi`**, `R.xdot`, `R.phidot` |

Jebakan penamaan: **`R.phi` adalah ESTIMASI**, bukan pengukuran. Itu sebabnya
`muat_log.m` mengenali estimator dari `max|R.x - R.xm| <= 1e-6`: pada estimator
beda hingga posisi estimasi disalin persis dari pengukuran.

Pasangan di dalam satu kerangka **tidak sezaman**. `esp32_swingup.ino` baris 601
dan 614 memanggil `sw::step(xm, thm, t)` lalu `pushTele(xm, phim, t, fl)`, dan
`t.phi` diisi `swingup_core.cpp` baris 310 **sesudah** langkah (6) observer.
Jadi `phim` = pengukuran langkah k, `phihat` = estimasi langkah k+1 (2 ms di
depan) untuk EST 1; untuk EST 0 observer dilewati dan `zh[1]` = pengukuran
sehingga tidak ada selisih zaman.

Hasil `analisis_estimator_pdm.m` (kelima log):

| log | est | e_x [mm] | e_phi [mrad] | e_x balance | e_phi balance | tunda |
|---|---|---|---|---|---|---|
| `fw_fd_pdm` | 0 | 0,000 | 0,00 | 0,000 | 0,00 | - |
| `fw_fd_pwm` | 0 | 0,000 | 0,00 | 0,000 | 0,00 | - |
| `fw_elo_pdm` | 1 | 0,292 | 7,25 | 0,147 | 0,74 | **+0,04 ms** |
| `fw_elo_pdm_visc` | 1 | 0,304 | 7,22 | 0,163 | 1,06 | **+0,05 ms** |
| `fw_elo_pwm` | 1 | 0,544 | 12,11 | 0,427 | 8,24 | +0,06 ms |

Tiga kesimpulan:

1. **ELO tidak menimbulkan tunda yang berarti.** Inovasi `phim - phihat`
   hampir persis sebanding dengan kecepatan sudut: `e = -tau*phidot` dengan
   `tau = 2,04..2,06 ms` dan `r = -0,99` - yaitu tepat satu langkah kendali
   (2,00 ms) yang memang by design (estimasi dilangkahkan ke k+1). Setelah
   selisih zaman itu dikurangi, tunda terhadap keadaan sebenarnya tinggal
   **0,04-0,06 ms** (2-3 % dari satu sampel).
2. **Di fase balance inovasinya di bawah satu count encoder**: `e_phi` = 0,74-1,06 mrad
   vs LSB 1,57 mrad; `e_x` = 0,15-0,16 mm vs LSB 41,7 um. Jadi tidak ada galat
   tunak yang tersisa - model cukup akurat di titik kerja balance.
3. **Galat awal tidak perlu "dikonvergenkan"**: pada langkah pertama setelah
   ARM firmware menginisialisasi state dari pengukuran (`needInit`,
   `swingup_core.cpp` baris 204-211), sehingga inovasi 0,1 s pertama sudah
   0,55-1,07 mrad dan 0,03-0,06 mm. Yang tersisa hanya kecepatan yang mulai dari
   nol, dan itu meluruh dengan dinamika galat.

Dinamika galat itu dihitung dari gain firmware (`elo_baku.h`) dan `lin_model.m`:
`rho(Ad - L*C) = 0,8551` per sampel 2 ms -> `tau = 12,8 ms`, `T5` (galat <= 5 %)
= **38 ms** (cocok dengan catatan desain "T5 = 40 ms"). Ini **laju redaman
galat, bukan tunda transportasi**; pengaruhnya hanya terasa bila model meleset,
dan besarnya penyimpangan yang tersisa diestimasi dengan dinamika 12,8 ms itu.

Plotnya: `fig5_sensor_vs_estimasi.png` (satu log rinci: seluruh rekaman, zoom
1,5 s, dan detail 0,3 s dengan anak tangga 1 count) dan
`fig6_galat_semua_log.png` (galat kelima log dengan pita +-1 count). Terlihat
bahwa estimator beda hingga memberi garis galat **tepat nol**, sedangkan ELO
memberi galat +-1 mm saat swing-up dan +-0,1 mm di fase balance, dengan
estimasi tidak pernah duduk di atas grid count melainkan di antaranya.

### 6.1 Empat state, empat fase, versus beda hingga

`plot_state_estimator.m` menggambar `x, phi, xdot, phidot` untuk `fw_elo_pdm`
(fig7) dan `fw_elo_pwm` (fig8), masing-masing di-zoom pada start (kick),
swing-up, handover, dan balance, dengan tiga seri: sensor, ELO, dan **FD yang
dihitung ulang dari data encoder** (`fd_kecepatan.m`, rumus orde-4 yang sama
dengan `estimateFd`). Dua catatan penting:

- **Posisi/sudut FD = pengukuran persis** (`zh[0]=yx`, `zh[1]=phiW`), jadi kurva
  FD menempel di anak tangga sensor; yang benar-benar berbeda hanya kecepatan.
- **Kecepatan tidak punya kanal sensor**; encoder hanya memberi posisi. Jadi
  baris `xdot`/`phidot` membandingkan dua taksiran, bukan taksiran vs kebenaran.
- FD di sini dievaluasi pada laju telemetri 100 Hz dan tanpa prediksi 2 langkah
  (duty 500 Hz tidak terekam), sedangkan firmware menjalankannya pada 500 Hz
  dengan prediksi model. Jadi kurva FD di gambar adalah batas bawah mutunya.

Selisih ELO vs FD (RMS per fase, dari `plot_state_estimator`):

| fase | x [mm] | xdot [mm/s] | phidot [rad/s] |
|---|---|---|---|
| `fw_elo_pdm` start | 0,22 | 19,6 | 0,174 |
| swing-up | 0,58 | 22,1 | 0,225 |
| handover | 0,16 | 23,1 | 0,200 |
| balance | 0,13 | **37,1** | 0,143 |
| `fw_elo_pwm` start | 0,46 | 12,8 | 0,219 |
| balance | 0,48 | 19,5 | 0,309 |

Temuan yang muncul di sini: **estimasi kecepatan cart ELO jauh lebih berisik
daripada turunan beda hingga.** Sisa terhadap penghalusan 90 ms pada 2 s
terakhir: `xdot` ELO 32,4 mm/s vs FD 4,9 mm/s (`fw_elo_pdm`); `phidot` keduanya
sebanding (0,09 vs 0,08 rad/s). Mekanismenya aritmetika gain: `L31 = 246,3`
per meter, jadi satu count encoder (41,7 um) menyuntik `246,3 * 41,7e-6 =
10,3 mm/s` ke `xdot`, dan inovasi 5-20 count (yang terukur di balance) memberi
lonjakan 50-200 mm/s. Lewat `K(3) = -5,236` itu menjadi **0,17 duty RMS dither**
(bandingkan `uCmd` rms 0,51). Ini kandidat penyumbang sisa amplitudo cart yang
belum diuji; varian `ELO 2` (halus, gain lebih kecil) tersedia di firmware untuk
mengujinya tanpa mengubah parameter plant.

### 6.2 Meningkatkan ELO

Dua sumber galat yang bertentangan:

1. **Derau kuantisasi yang digandakan gain.** Satu count inovasi menyuntik
   `L31*xpc` ke `xdot` (dan `L42*thpc` ke `phidot`). Untuk varian baku:
   10,3 mm/s per count pada `xdot`, 53,7 mrad/s per count pada `phidot`.
2. **Galat model (gesekan) yang menggerakkan inovasi.** Desain mengasumsikan
   `R = diag(xpc^2/12, thpc^2/12)` = 12,0 um dan 0,45 mrad, sedangkan inovasi
   terukur 147 um (3,53 count) dan 0,74 mrad - **12x lebih besar di kanal x**.
   Artinya L sekarang disetel untuk pengukuran yang jauh lebih bersih daripada
   kenyataan, sehingga tiap count inovasi (yang sebagian besar berasal dari
   gesekan yang tidak dimodelkan) diperbesar 246x menjadi kecepatan.

`usul_elo.m` menakar ketiga varian firmware dengan inovasi terukur sebagai
penggerak:

| varian | L31 | L42 | rho | T5 | kick x | kick phi | dither | dither (gaya) |
|---|---|---|---|---|---|---|---|---|
| cepat | 335,3 | 42,5 | 0,767 | 23 ms | 13,97 mm/s/count | 66,7 mrad/s/count | 0,32 duty | 1,79 N |
| **baku** (dipakai) | 246,3 | 34,2 | 0,855 | 38 ms | 10,26 | 53,7 | **0,24** | **1,34 N** |
| halus | 63,7 | 6,3 | 0,915 | 67 ms | 2,65 | 10,0 | **0,058** | 0,33 N |

(dither = bagian duty yang dibangkitkan galat estimasi kecepatan lewat K3 dan
K4; terukur di log `fw_elo_pdm` 0,17 duty, sejalan dengan perkiraan 0,24 di
atas.) Bandingkan dengan `Fk = 2,23 N` dan `Fs - Fk = 1,73 N`: dither varian
baku setara **1,3 N gaya acak**, yaitu sebesar gaya gesek kinetik itu sendiri.

Karena inovasi didominasi galat model (bukan derau putih), menaikkan L justru
memperbesar dither tanpa memperbaiki akurasi, jadi arah perbaikannya **turunkan
L lebih dulu, benahi model kemudian**. Urut dari termurah:

1. **`ELO 2` (halus)** - satu perintah serial, tanpa kompilasi ulang. Dither
   turun ~4x (0,24 -> 0,06 duty), `T5` melambat 38 -> 67 ms. Perlu diuji karena
   syarat handover memakai state estimasi, jadi galat yang lebih lambat
   bereaksi bisa menggeser waktu trigger.
2. **Benahi model gesek** - inovasi 3,53 count setara gaya meleset ~1,3 N,
   sekelas `Fs - Fk = 1,73 N` yang memang tidak dimodelkan saat cart menempel.
   Firmware sudah punya alat identifikasi (`JOG`, baris `#JOGD ... Fk_est=`).
   Model yang benar membuat varian baku kembali tepat.
3. **Geser R ke inovasi terukur lalu hitung ulang L**, atau **tambahkan
   kecepatan beda hingga sebagai kanal pengukuran kedua** (`y2 = xdot_FD`,
   sudah dihitung firmware untuk `estimateFd`). Ini butuh ubah kode + unggah.
4. **Resolusi encoder** adalah lantai sebenarnya: 41,7 um / 1,57 mrad pada
   500 Hz berarti 20,8 mm/s per sampel, sehingga kecepatan "asli" tidak
   teramati di bawah ~5 mm/s (lantai desain 4,6 mm/s baku, 1,0 mm/s halus).
   Menaikkan resolusi (atau menstempel waktu tepi kuadratur) adalah satu-satunya
   cara menembus lantai itu.

Status: semua angka di atas adalah **perhitungan desain** dari `elo_gain.m`
(Riccati) dengan inovasi terukur sebagai masukan, **belum diuji di perangkat**.

## 7. Berkas

| Berkas | Isi |
|---|---|
| `parameter_pdm_kit.m` | setelan analisis + peta berkas; semua angka plant dari `Matlab/parameter_plant.m` |
| `muat_log_pdm.m` | pemuat log, pembaca flag dari `#CFG`, `iBal` |
| `padankan_duty.m` | susun ulang `uCmd` + galatnya terhadap acuan |
| `metrik_pdm.m` | metrik satu jendela (amplitudo, duty, diam, spektrum) |
| `spektrum_lokal.m`, `puncak_spektrum.m` | spektrum Hann satu sisi + pencari puncak, tanpa toolbox |
| `jalankan_analisis_pdm.m` | skrip utama: tabel layar, CSV, JSON, ringkasan, 4 gambar |
| `analisis_handover.m` | menilai ketiga syarat trigger pada tiap pintu dekat-tegak |
| `analisis_estimator_pdm.m` | isi kerangka telemetri, dinamika galat ELO, tunda terukur |
| `plot_sensor_vs_estimasi.m` | plot x dan phi: bacaan sensor vs estimasi (rinci + semua log) |
| `fd_kecepatan.m` | turunan simetris orde-4 dari encoder (cermin `estimateFd`) |
| `plot_state_estimator.m` | 4 state x 4 fase: sensor vs ELO vs beda hingga |
| `usul_elo.m` | kompromi varian ELO: dither duty vs T5 (pakai `elo_gain.m`) |
| `hasil/metrik_pdm.csv` | satu baris per log per jendela (`mantap`/`awal`/`akhir`) |
| `hasil/analisis_pdm.json` | semua angka, termasuk parameter plant dan referensi simulasi |
| `hasil/handover.csv` | syarat mana yang gagal di tiap pintu dekat-tegak |
| `hasil/estimator.csv` | inovasi dan tunda estimator per log |
| `hasil/fig5_sensor_vs_estimasi.png` | x dan phi: sensor vs estimasi, satu log rinci |
| `hasil/fig6_galat_semua_log.png` | galat sensor - estimasi kelima log (+-1 count) |
| `hasil/fig7_state_fw_elo_pdm.png` | 4 state x 4 fase untuk `fw_elo_pdm` |
| `hasil/fig8_state_fw_elo_pwm.png` | 4 state x 4 fase untuk `fw_elo_pwm` |
| `hasil/fig9_elo_tradeoff.png` | kurva kompromi varian ELO |
| `hasil/usul_elo.txt` | angka varian ELO dan usul perbaikan |
| `hasil/ringkasan_pdm_vs_pwm.txt` | tabel siap-salin untuk laporan |
| `hasil/fig1..4` | deret waktu, duty, spektrum, amplitudo berjalan |

Jalankan dari folder ini:

```matlab
jalankan_analisis_pdm
analisis_handover
analisis_estimator_pdm
plot_sensor_vs_estimasi
plot_state_estimator
usul_elo
```

Prasyarat: MATLAB R2020a+ (`movmax`, `exportgraphics`, `jsonencode`, `readtable`
dengan `VariableNamingRule`), `Matlab/parameter_plant.m` dan
`Matlab/bersama` pada jalur (diatur otomatis oleh `parameter_pdm_kit`), data di
`Program-(Code)/Swing-Up-Kit-Pendulum_PDM/data/`. `turunan_lokal.m` dari
`Matlab/analisis-amplitudo-cart-balance/` ikut ditambahkan ke jalur.

## 8. Status verifikasi

- **Diperiksa statis:** `checkcode` pada kedelapan berkas `.m` - tanpa temuan
  selain saran gaya (penekanan pesan yang tidak lagi berlaku, prealokasi, satu
  penugasan yang tidak terpakai).
- **Dijalankan:** `jalankan_analisis_pdm.m`, `analisis_handover.m`, dan
  `analisis_estimator_pdm.m` di MATLAB R2024b, kelima log terbaca, semua
  keluaran di `hasil/` terbuat ulang dari nol.
- **Diperiksa silang:** penyusunan ulang `uCmd` = 0,000 RMS terhadap `u`
  terekam pada `fw_fd_pwm` (hukum kendali dan konvensi tanda benar); flag tiap
  log cocok dengan `R.cfg`; p2p 5 s terakhir `fw_fd_pwm` 103,7 mm dan
  `fw_fd_pdm` 38,6 mm sama dengan analisis handoff.
- **Belum:** ulangan run, pengukuran arus/suhu motor, identifikasi ulang
  gesekan, pemisahan penyebab sisa amplitudo. Semua angka di atas adalah hasil
  olah data rekaman yang ada, bukan prediksi model.
