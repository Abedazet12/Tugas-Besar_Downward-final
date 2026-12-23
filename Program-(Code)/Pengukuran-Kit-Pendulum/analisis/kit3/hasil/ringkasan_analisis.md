# Analisis Data dan Fitting Parameter Model Plant Pendulum–Cart

**Kit data:** `kit3`  
**Folder data:** `data_kit3`  
**Dasar:** Protokol Pengukuran dan Percobaan Parameter Model Pendulum rev3.0 (amandemen)  
**Model:** Pers. (1)–(19) protokol; penurunan di `Penurunan_Model_Inverted_Pendulum_Cart_rev.docx`  

Laporan ini dihasilkan otomatis oleh `analisis/kit3/analisis_kit3.m`.

## 1. Data yang dianalisis

| Uji | Jumlah run | Keterangan |
|---|---|---|
| C8 | 6 | tunda aktuator 1000 Hz |
| T1 | 28 | peta drag tunak |
| T2 | 6 | breakaway ramp dua arah |
| T3 | 22 | duty tahan |
| T4 | 8 | coast (u = 0) |
| T5 | 36 | step duty 0,5–1,0 |
| T6 | 5 | osilasi bebas pendulum |
| T8 | 34 | kekakuan dan backlash |
| T7 | 0 | **tidak ada di dataset** |
| T9 | 0 | **tidak ada di dataset** |

T7 (dinamika terkopel bebas) dan T9 (validasi kontrol dengan firmware esp32_swingup) tidak tersedia, sehingga lapisan validasi kontrol Protokol Bab 6 TIDAK dapat dijalankan. Model yang dilaporkan karena itu belum boleh dipakai untuk desain kendali sampai T9 dijalankan (Protokol §6 aturan penolakan).

## 2. Hasil per uji

### 2.1 C8 — tunda aktuator

tau_d dari fit parabola: **0.00 ± 0.33 ms** (median ± simpangan baku, 3 run); penaksir onset 3 count: 15.50 ms. Nilai yang dipakai model: **0.00 ms** (tau_d < 1 ms: dipakai 0 (batas atas dilaporkan)). Kriteria protokol (konsisten ±0,5 ms) terpenuhi.

### 2.2 T1 — peta drag rezim motor aktif

Dari 28 run, **0 titik** memenuhi kriteria segmen tunak (|v − v_sp| ≤ 5%, std(u) ≤ 0,02, tidak saturasi). v maksimum yang tercapai 0.207 m/s.

Fit M1 tidak dapat dijalankan (titik valid kurang).

Untuk tetap melaporkan bentuk peta drag, dipakai subset longgar (|v|>0,02 m/s, |v|>0,5|v_sp|, std(u)<=0,05, tidak saturasi) berisi 8 run: `beq/ku = 0.6640`, `Fk/ku = 0.6944` (R² = 0.943, condition number = 22). Nilai ini **diagnostik**, bukan parameter final.

**T1 tidak memenuhi kriteria Tabel 7** (butuh ≥ 6 titik valid dan v_max ≥ 0,25 m/s). Sebab yang terbaca dari data: pada v_sp 0,03–0,12 m/s cart tidak bergerak sama sekali (gaya aktuator di bawah gesek statik), dan pada v_sp 0,18–0,30 m/s kecepatan tidak mencapai setpoint. Karena itu ku, beq, dan Fk TIDAK diambil dari regresi tunak T1, melainkan dari fit gabungan lintasan T1+T2+T3+T4+T5 (Protokol §5.1). T1 tetap dipakai sebagai data lintasan dan sebagai pemeriksaan bentuk F(v).

### 2.3 T2 — breakaway

u_b(+x) = **0.6552** duty (CV 3.0%), u_b(−x) = **0.6854** duty (CV 2.1%), asimetri 4.5%.

### 2.4 T3 — duty tahan

u_sustain = **0.710** duty (berhenti pada 0.670, bergerak pada 0.750; lebar selang 0.080 duty).

### 2.5 T4 — coast

v0 median 0.425 m/s, jarak berhenti median **1.5 mm**, perlambatan awal |a| = 5.23 m/s². Perlambatan saat duty nol jauh lebih besar daripada prediksi drive, sehingga b_x (u = 0) memang harus dipisahkan dari b_eq (Protokol 2.3): hasil fit gabungan b_x = 0.00 vs b_eq = 9.25 N·s/m.

Catatan penting: cart berhenti dalam hitungan milidetik setelah duty dilepas (jarak berhenti ~0, kadang negatif karena ada sisa simpangan balik beberapa count). Dengan kata lain T4 pada sesi ini TIDAK menangkap fase coast yang panjang; rekaman juga terpotong oleh batas XLIM (3 run berkode abort). Akibatnya b_x tidak dapat diidentifikasi dan dilaporkan sebagai parameter yang tidak teridentifikasi (CI di luar target).

### 2.6 T5 — pemeriksaan silang percepatan

Regresi a_awal terhadap duty pada run yang bergerak: a = 1.68 u -0.06 m/s² (R² = 0.770, 21 run).

Angka kemiringan itu **bukan** ku/Mp: jendela ukur baru dimulai setelah cart meluncur melewati 2 count, sehingga gaya gesek sudah naik dari nol dan beq·v sudah bekerja; intersepnya menyerap beq·v, bukan Fk. Protokol 4.6 butir 3 memang memperingatkan hal ini. Nilai yang dipakai adalah hasil fit trayektori penuh pada Bab 4, dan a(0) hanya dipakai sebagai tanda tangan pada Bab 5 (di situ model dan data diukur dengan prosedur yang sama).

Run dengan duty di bawah breakaway tidak bergerak sama sekali (|x| < 3 count selama 0,5 s). Ini bukti langsung bahwa model tanpa kondisi stik tidak dapat menggambarkan rezim duty rendah, dan menjadi dasar perbandingan model A/B/C di Bab 4.

### 2.7 T6 — osilasi bebas pendulum

Fit global 5 amplitudo: Jp = **5.8793e-03 kg·m²** (0.1% CI), b_th = **2.708e-04 N·m·s/rad**, Tk = **1.843e-03 N·m**, b2 = 0 (tidak signifikan).

FIT median **87.7%** (target ≥ 95%); periode data 0.920 s vs model 0.920 s vs teori 2π√(Jp/mgl) = 0.919 s; susut amplitudo per setengah siklus data 5.39% vs model 5.74%.

### 2.8 T8 — kekakuan dan backlash

Stiffness: |Δx| maks 5.53 mm; kx = NaN N/m (perlu model tambahan). TRI: puncak duty maksimum 0.95; sebagian run melewati breakaway

## 3. Parameter model final

| Simbol | Makna | Satuan | Jenis | Uji | Nilai | CI95 | Status |
|---|---|---|---|---|---|---|---|
| `M` | massa cart + translasi | kg | measured | T0 | 0.32 | – | dikunci |
| `m` | massa pendulum | kg | measured | T0 | 0.175 | – | dikunci |
| `L` | panjang total pendulum | m | measured | T0 | 0.32 | – | dikunci |
| `l` | poros ke pusat massa | m | measured | T0 | 0.16 | – | dikunci |
| `r` | jari-jari efektif pulley | m | measured | T0 | 0.01592 | – | dikunci |
| `S` | langkah bersih rel | m | measured | T0 | 0.245 | – | dikunci |
| `Mp` | massa translasi efektif | kg | measured | T0 | 0.495 | – | M+m+Jm/r^2 |
| `xpc` | skala encoder cart | m/count | measured | C1 | 4.167e-05 | – | dikunci |
| `thpc` | skala encoder sudut | rad/count | measured | C2 | 0.001571 | – | dikunci |
| `g` | gravitasi | m/s^2 | fixed | - | 9.81 | – | dikunci |
| `vs` | regularisasi tanh cart | m/s | fixed | C1 | 0.02083 | – | xpc*fs |
| `ws` | regularisasi tanh poros | rad/s | fixed | C2 | 0.02 | – | dikunci |
| `u_max` | batas duty | duty | fixed | - | 1 | – | dikunci |
| `ku` | gain gaya per duty | N/duty | identified | T1,T5 | 14.07 | 1.07 | CI 7.6% > 5% (di luar target); bootstrap sd 1.45 |
| `beq` | redaman viskos efektif drive aktif | N.s/m | identified | T1,T5 | 9.25 | 0.864 | CI 9.3% <= 10%; bootstrap sd 1.1 |
| `Fk` | gesek kinetik cart | N | identified | T1,T3,T5 | 10.12 | 0.758 | CI 7.5% <= 10%; bootstrap sd 1.07 |
| `Fs` | breakaway cart (efektif, b=0) | N | identified | T2,T5 | 10.14 | 0.758 | CI 7.5% <= 10%; bootstrap sd 0; tidak terpisah dari Fk (|rho|=1) |
| `bx` | redaman cart saat duty nol | N.s/m | identified | T4 | 4.434e-14 | 29.5 | tidak teridentifikasi (menempel batas); bootstrap sd 6.79e-15 |
| `vst` | skala Stribeck cart | m/s | conditional | T1 | NaN | – | tidak teridentifikasi; model M1 |
| `Jp` | inersia pendulum terhadap poros | kg.m^2 | identified | T6 | 0.005879 | 3.85e-06 | CI 0.1% <= 2% |
| `bth` | redaman viskos poros | N.m.s/rad | identified | T6 | 0.0002708 | 2.65e-05 | CI 9.8% <= 15% |
| `Tk` | gesek kering poros | N.m | identified | T6 | 0.001843 | 7.03e-05 | CI 3.8% <= 15% |
| `b2` | redaman kuadratik poros | N.m.s^2/rad^2 | conditional | T6 | 0 | – | tidak signifikan; tetap 0 |
| `taud` | tunda aktuator | s | identified | C8 | 0 | – | tau_d < 1 ms: dipakai 0 (batas atas dilaporkan) |
| `xb` | backlash translasi | m | conditional | T8 | NaN | – | tidak teridentifikasi (TRI di bawah breakaway) |
| `kx` | kekakuan tengah | N/m | conditional | T8 | NaN | – | ada gerak pemulihan; kx tidak teridentifikasi dari model sederhana |
| `ml` | m*l | kg.m | derived | - | 0.028 | – |  |
| `mgl` | m*g*l | N.m | derived | - | 0.2747 | – |  |
| `Delta` | determinan massa Mp*Jp-(ml)^2 | kg^2.m^2 | derived | - | 0.002126 | – |  |
| `E*` | energi upright | J | derived | - | 0.5494 | – | 2*mgl |
| `B3` | gain percepatan Jp*ku/Delta | m/s^2 per duty | derived | - | 38.9 | – |  |
| `u_break` | duty breakaway Fs/ku | duty | derived | T2 | 0.721 | – |  |
| `u_sustain` | duty tahan Fk/ku | duty | derived | T3 | 0.7196 | – |  |
| `v_ss@1.0` | (ku-Fk)/beq | m/s | derived | T1,T5 | 0.4265 | – | kecepatan tunak duty 1,0 |

## 4. Pemilihan model cart (AIC/BIC)

| Model | n param | SSE | AIC | BIC |
|---|---|---|---|---|
| A: M1 tanpa stik | 5 | 3.477e+10 | 188258.3 | 188295.5 |
| B: M1 + stik | 5 | 5.506e+09 | 164853.2 | 164890.5 |
| C: M2 Stribeck + stik | 6 | 5.506e+09 | 164855.4 | 164900.1 |

Model terpilih: **B: M1 + stik**. Kondisi stik (Pers. 181–182) terbukti diperlukan: tanpa kondisi itu model memprediksi gerak pada duty 0,5–0,7 padahal cart tidak bergerak (AIC turun 23405 poin dari model A). Model C (Stribeck, vst = 0.0200 m/s) hanya dilaporkan sebagai diagnostik: AIC-nya tidak memperbaiki model B dan vst tidak teridentifikasi karena data tidak memuat kecepatan di bawah vst (Protokol 5.3: jangan menambah suku Stribeck karena FIT membaik).

| Grup | n run | FIT [%] | NRMSE [%] |
|---|---|---|---|
| T1 | 28 | 73.9 | 338.8 |
| T2 | 6 | 75.2 | 221.3 |
| T3 | 22 | 69.4 | 273.6 |
| T4 | 8 | 96.8 | 14.6 |
| T5 | 36 | 96.1 | 17.1 |

FIT dihitung pada residu posisi terpusat per run (offset x0 adalah nuisance). FIT rendah pada T1/T2/T3 bukan karena parameternya salah nilai, melainkan karena model Coulomb halus tidak dapat menghasilkan gerak stick-slip berloncat seperti pada data.

Bootstrap per run (6 replika): sd ku 1.454, beq 1.10, Fk 1.07, bx 0.00. Nilai ini berbeda jauh dari CI formal (Jacobian) yang jauh lebih sempit; sesuai Protokol 5.1 butir 7, yang dipakai sebagai ketidakpastian utama adalah sebaran bootstrap dan selisih antar skema pembobotan.

**Sensitivitas pembobotan.** Bila bobot per kelompok uji disetarakan (bukan bobot per run), hasilnya ku = 13.40, beq = 8.59, Fk = 9.65 N, bx = 0.00 — berbeda 1.0 kali pada ku. Selisih ini adalah ukuran ketidakpastian struktural: data tidak menentukan satu titik parameter, hanya menentukan rentang. Nilai di tabel memakai skema bobot per run (bobot pengukuran) yang konsisten dengan tanda tangan fisis a(0) dan v_ss.

**Korelasi.** |rho| maksimum = 1.00. Nilai setinggi itu terjadi antara Fk dan Fs: pada model M1, Fs hanya menggeser ambang stik sehingga tidak terpisah dari Fk (Tabel 6). Karena itu Fk dan Fs dilaporkan sebagai satu nilai gesek (Fs ~ Fk), bukan dua parameter bebas.

## 5. Validasi dan tanda tangan fisis

| Tanda tangan | Uji | Prediksi | Terukur | Satuan | Galat | Toleransi | Status |
|---|---|---|---|---|---|---|---|
| a(0) duty 1,0 | T5 | 7.93 | 2.343 | m/s^2 | 70.5% | 10% | TIDAK |
| v_ss duty 1,0 | T5 | 0.4265 | 0.4449 | m/s | 4.3% | 10% | LOLOS |
| u_break | T2 | 0.721 | 0.6703 | duty | 7.0% | 3% | TIDAK |
| u_sustain | T3 | 0.7196 | 0.71 | duty | 1.3% | 3% | LOLOS |
| jarak berhenti coast | T4 | 0 | -0.1406 | mm | 63331869050582096.0% | 10% | TIDAK |
| periode pendulum | T6 | 0.9192 | 0.92 | s | 0.1% | 2% | LOLOS |
| susut amplitudo/1/2 siklus | T6 | 0.01342 | 0.01605 | rad | 19.6% | 15% | TIDAK |
| lambda cart bebas | - | 7.997 | NaN | rad/s | NaN% | 10% | TIDAK |

Validasi T4: galat jarak berhenti median 66.8% (target ≤ 10%), NRMSE 129.1% (target ≤ 10%). Validasi T5: FIT median 95.6%.

Model linear di sekitar upright menghasilkan kutub [0 7.078 -6.419 -26.3]. Δ = 2.1263e-03 kg²·m² (> 0: ya).

## 6. Identifiabilitas dan keterbatasan

1. **T1 gagal memenuhi kriteria.** Hanya 0 titik tunak valid dan v maksimum 0.207 m/s; ku/beq/Fk tidak dapat dipisahkan dari data tunak. Protokol Tabel 6 mensyaratkan rentang v yang lebar; data yang ada tidak memberikannya, sehingga nilai dari fit gabungan harus dibaca sebagai parameter efektif dengan korelasi tinggi.
2. **T7 dan T9 tidak ada.** Tidak ada data kopling bebas dan tidak ada validasi dengan kontroler sebenarnya. Model belum layak untuk desain kendali menurut aturan penolakan Protokol §6.
3. **Mp terkunci.** Mp = M + m = 0.495 kg dipakai tetap. Karena persamaan cart hanya menetapkan nisbah ku/Mp, beq/Mp, Fk/Mp, dan bx/Mp, seluruh nilai gaya dan redaman berskala linear terhadap Mp yang diasumsikan. Bila pendulum sebenarnya dilepas (massa cart M = 0.320 kg), nilai ekivalen adalah 0.646 kali nilai di tabel.
4. **Rentang duty sempit.** Data gerak kontinu hanya ada pada duty 0,80–1,00; duty 0,50–0,70 seluruhnya di bawah breakaway. Akibatnya Fk dan Fs praktis ditentukan oleh segelintir run dan korelasi antar parameter tinggi.
5. **Stick-slip.** Pada duty di sekitar breakaway cart bergerak berloncat (T2: loncatan sampai 0.1 mm dalam 50 ms) — perilaku yang tidak dapat diwakili model Coulomb halus. Residual pada T2/T3 karena itu lebih besar daripada T4/T5 dan bobot per run dipakai untuk mencegahnya mendominasi.
6. **Backlash tidak teridentifikasi.** TRI pada kit3 berjalan di bawah breakaway (puncak ≤ 0.95 duty), jadi x_b = 0 hanya dapat ditulis sebagai asumsi, bukan hasil ukur.

## 7. Cara menjalankan ulang

```matlab
cd('D:\ITB\Semester VII\Sistem Kendali Multivariabel\Tugas-Besar_Kit-2\Tugas-Besar_Downward-final\Program-(Code)\Pengukuran-Kit-Pendulum\analisis\kit3')
analisis_kit3
```

Skrip membutuhkan MATLAB R2024b dengan Optimization Toolbox (lsqnonlin). Semua fungsi bersama ada di `analisis/fungsi/`. Gambar dan tabel ditulis ke `analisis/kit3/hasil/`.
