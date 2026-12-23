# Analisis Data dan Fitting Parameter Model Plant Pendulum–Cart

**Kit data:** `kit2`  
**Folder data:** `data_kit2`  
**Dasar:** Protokol Pengukuran dan Percobaan Parameter Model Pendulum rev3.0 (amandemen)  
**Model:** Pers. (1)–(19) protokol; penurunan di `Penurunan_Model_Inverted_Pendulum_Cart_rev.docx`  

Laporan ini dihasilkan otomatis oleh `analisis/kit2/analisis_kit2.m`.

## 1. Data yang dianalisis

| Uji | Jumlah run | Keterangan |
|---|---|---|
| C8 | 12 | tunda aktuator 1000 Hz |
| T1 | 28 | peta drag tunak |
| T2 | 6 | breakaway ramp dua arah |
| T3 | 22 | duty tahan |
| T4 | 8 | coast (u = 0) |
| T5 | 36 | step duty 0,5–1,0 |
| T6 | 5 | osilasi bebas pendulum |
| T8 | 26 | kekakuan dan backlash |
| T7 | 0 | **tidak ada di dataset** |
| T9 | 0 | **tidak ada di dataset** |

T7 (dinamika terkopel bebas) dan T9 (validasi kontrol dengan firmware esp32_swingup) tidak tersedia, sehingga lapisan validasi kontrol Protokol Bab 6 TIDAK dapat dijalankan. Model yang dilaporkan karena itu belum boleh dipakai untuk desain kendali sampai T9 dijalankan (Protokol §6 aturan penolakan).

## 2. Hasil per uji

### 2.1 C8 — tunda aktuator

tau_d dari fit parabola: **0.00 ± 1.39 ms** (median ± simpangan baku, 5 run); penaksir onset 3 count: 12.00 ms. Nilai yang dipakai model: **0.00 ms** (tau_d < 1 ms: dipakai 0 (batas atas dilaporkan)). Kriteria protokol (konsisten ±0,5 ms) TIDAK terpenuhi.

### 2.2 T1 — peta drag rezim motor aktif

Dari 28 run, **0 titik** memenuhi kriteria segmen tunak (|v − v_sp| ≤ 5%, std(u) ≤ 0,02, tidak saturasi). v maksimum yang tercapai 0.216 m/s.

Fit M1 tidak dapat dijalankan (titik valid kurang).

Untuk tetap melaporkan bentuk peta drag, dipakai subset longgar (|v|>0,02 m/s, |v|>0,5|v_sp|, std(u)<=0,05, tidak saturasi) berisi 8 run: `beq/ku = 0.3350`, `Fk/ku = 0.7528` (R² = 0.738, condition number = 26). Nilai ini **diagnostik**, bukan parameter final.

**T1 tidak memenuhi kriteria Tabel 7** (butuh ≥ 6 titik valid dan v_max ≥ 0,25 m/s). Sebab yang terbaca dari data: pada v_sp 0,03–0,12 m/s cart tidak bergerak sama sekali (gaya aktuator di bawah gesek statik), dan pada v_sp 0,18–0,30 m/s kecepatan tidak mencapai setpoint. Karena itu ku, beq, dan Fk TIDAK diambil dari regresi tunak T1, melainkan dari fit gabungan lintasan T1+T2+T3+T4+T5 (Protokol §5.1). T1 tetap dipakai sebagai data lintasan dan sebagai pemeriksaan bentuk F(v).

### 2.3 T2 — breakaway

u_b(+x) = **0.6361** duty (CV 17.2%), u_b(−x) = **0.6500** duty (CV 13.1%), asimetri 2.2%.

### 2.4 T3 — duty tahan

u_sustain = **0.700** duty (berhenti pada 0.690, bergerak pada 0.710; lebar selang 0.020 duty).

### 2.5 T4 — coast

v0 median 0.580 m/s, jarak berhenti median **-0.6 mm**, perlambatan awal |a| = 5.14 m/s². Perlambatan saat duty nol jauh lebih besar daripada prediksi drive, sehingga b_x (u = 0) memang harus dipisahkan dari b_eq (Protokol 2.3): hasil fit gabungan b_x = 3.21 vs b_eq = 2.90 N·s/m.

Catatan penting: cart berhenti dalam hitungan milidetik setelah duty dilepas (jarak berhenti ~0, kadang negatif karena ada sisa simpangan balik beberapa count). Dengan kata lain T4 pada sesi ini TIDAK menangkap fase coast yang panjang; rekaman juga terpotong oleh batas XLIM (3 run berkode abort). Akibatnya b_x tidak dapat diidentifikasi dan dilaporkan sebagai parameter yang tidak teridentifikasi (CI di luar target).

### 2.6 T5 — pemeriksaan silang percepatan

Regresi a_awal terhadap duty pada run yang bergerak: a = 2.35 u -0.10 m/s² (R² = 0.798, 20 run).

Angka kemiringan itu **bukan** ku/Mp: jendela ukur baru dimulai setelah cart meluncur melewati 2 count, sehingga gaya gesek sudah naik dari nol dan beq·v sudah bekerja; intersepnya menyerap beq·v, bukan Fk. Protokol 4.6 butir 3 memang memperingatkan hal ini. Nilai yang dipakai adalah hasil fit trayektori penuh pada Bab 4, dan a(0) hanya dipakai sebagai tanda tangan pada Bab 5 (di situ model dan data diukur dengan prosedur yang sama).

Run dengan duty di bawah breakaway tidak bergerak sama sekali (|x| < 3 count selama 0,5 s). Ini bukti langsung bahwa model tanpa kondisi stik tidak dapat menggambarkan rezim duty rendah, dan menjadi dasar perbandingan model A/B/C di Bab 4.

### 2.7 T6 — osilasi bebas pendulum

Fit global 5 amplitudo: Jp = **5.9125e-03 kg·m²** (0.1% CI), b_th = **2.934e-04 N·m·s/rad**, Tk = **1.485e-03 N·m**, b2 = 0 (tidak signifikan).

FIT median **86.6%** (target ≥ 95%); periode data 0.920 s vs model 0.920 s vs teori 2π√(Jp/mgl) = 0.922 s; susut amplitudo per setengah siklus data 7.44% vs model 7.79%.

### 2.8 T8 — kekakuan dan backlash

Stiffness: |Δx| maks 0.04 mm; kx = 0.0 N/m (tidak signifikan). TRI: puncak duty maksimum 0.08; seluruh run di bawah breakaway sehingga x_b tidak teridentifikasi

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
| `ku` | gain gaya per duty | N/duty | identified | T1,T5 | 6.945 | 0.73 | CI 10.5% > 5% (di luar target); bootstrap sd 0.714 |
| `beq` | redaman viskos efektif drive aktif | N.s/m | identified | T1,T5 | 2.904 | 0.681 | CI 23.4% > 10% (di luar target); bootstrap sd 0.925 |
| `Fk` | gesek kinetik cart | N | identified | T1,T3,T5 | 5.258 | 0.532 | CI 10.1% > 10% (di luar target); bootstrap sd 0.501 |
| `Fs` | breakaway cart (efektif, b=0) | N | identified | T2,T5 | 5.278 | 0.532 | CI 10.1% > 10% (di luar target); bootstrap sd 0; tidak terpisah dari Fk (|rho|=1) |
| `bx` | redaman cart saat duty nol | N.s/m | identified | T4 | 3.211 | 25 | CI 777.5% > 15% (di luar target); bootstrap sd 11.3 |
| `vst` | skala Stribeck cart | m/s | conditional | T1 | NaN | – | tidak teridentifikasi; model M1 |
| `Jp` | inersia pendulum terhadap poros | kg.m^2 | identified | T6 | 0.005912 | 3.44e-06 | CI 0.1% <= 2% |
| `bth` | redaman viskos poros | N.m.s/rad | identified | T6 | 0.0002934 | 2.16e-05 | CI 7.4% <= 15% |
| `Tk` | gesek kering poros | N.m | identified | T6 | 0.001485 | 5.78e-05 | CI 3.9% <= 15% |
| `b2` | redaman kuadratik poros | N.m.s^2/rad^2 | conditional | T6 | 0 | – | tidak signifikan; tetap 0 |
| `taud` | tunda aktuator | s | identified | C8 | 0 | – | tau_d < 1 ms: dipakai 0 (batas atas dilaporkan) |
| `xb` | backlash translasi | m | conditional | T8 | NaN | – | tidak teridentifikasi (TRI di bawah breakaway) |
| `kx` | kekakuan tengah | N/m | conditional | T8 | 0 | – | cart tidak kembali ke tengah; kx = 0 |
| `ml` | m*l | kg.m | derived | - | 0.028 | – |  |
| `mgl` | m*g*l | N.m | derived | - | 0.2747 | – |  |
| `Delta` | determinan massa Mp*Jp-(ml)^2 | kg^2.m^2 | derived | - | 0.002143 | – |  |
| `E*` | energi upright | J | derived | - | 0.5494 | – | 2*mgl |
| `B3` | gain percepatan Jp*ku/Delta | m/s^2 per duty | derived | - | 19.16 | – |  |
| `u_break` | duty breakaway Fs/ku | duty | derived | T2 | 0.76 | – |  |
| `u_sustain` | duty tahan Fk/ku | duty | derived | T3 | 0.7571 | – |  |
| `v_ss@1.0` | (ku-Fk)/beq | m/s | derived | T1,T5 | 0.5807 | – | kecepatan tunak duty 1,0 |

## 4. Pemilihan model cart (AIC/BIC)

| Model | n param | SSE | AIC | BIC |
|---|---|---|---|---|
| A: M1 tanpa stik | 5 | 3.392e+10 | 186328.9 | 186366.1 |
| B: M1 + stik | 5 | 1.841e+10 | 178642.0 | 178679.2 |
| C: M2 Stribeck + stik | 6 | 1.841e+10 | 178644.4 | 178689.0 |

Model terpilih: **B: M1 + stik**. Kondisi stik (Pers. 181–182) terbukti diperlukan: tanpa kondisi itu model memprediksi gerak pada duty 0,5–0,7 padahal cart tidak bergerak (AIC turun 7687 poin dari model A). Model C (Stribeck, vst = 0.0200 m/s) hanya dilaporkan sebagai diagnostik: AIC-nya tidak memperbaiki model B dan vst tidak teridentifikasi karena data tidak memuat kecepatan di bawah vst (Protokol 5.3: jangan menambah suku Stribeck karena FIT membaik).

| Grup | n run | FIT [%] | NRMSE [%] |
|---|---|---|---|
| T1 | 28 | 49.0 | 598.8 |
| T2 | 6 | 36.0 | 468.1 |
| T3 | 22 | 48.2 | 433.9 |
| T4 | 5 | 78.1 | 83.2 |
| T5 | 36 | 68.1 | 141.5 |

FIT dihitung pada residu posisi terpusat per run (offset x0 adalah nuisance). FIT rendah pada T1/T2/T3 bukan karena parameternya salah nilai, melainkan karena model Coulomb halus tidak dapat menghasilkan gerak stick-slip berloncat seperti pada data.

Bootstrap per run (6 replika): sd ku 0.714, beq 0.92, Fk 0.50, bx 11.28. Nilai ini berbeda jauh dari CI formal (Jacobian) yang jauh lebih sempit; sesuai Protokol 5.1 butir 7, yang dipakai sebagai ketidakpastian utama adalah sebaran bootstrap dan selisih antar skema pembobotan.

**Sensitivitas pembobotan.** Bila bobot per kelompok uji disetarakan (bukan bobot per run), hasilnya ku = 19.75, beq = 9.43, Fk = 15.00 N, bx = 0.00 — berbeda 2.8 kali pada ku. Selisih ini adalah ukuran ketidakpastian struktural: data tidak menentukan satu titik parameter, hanya menentukan rentang. Nilai di tabel memakai skema bobot per run (bobot pengukuran) yang konsisten dengan tanda tangan fisis a(0) dan v_ss.

**Korelasi.** |rho| maksimum = 1.00. Nilai setinggi itu terjadi antara Fk dan Fs: pada model M1, Fs hanya menggeser ambang stik sehingga tidak terpisah dari Fk (Tabel 6). Karena itu Fk dan Fs dilaporkan sebagai satu nilai gesek (Fs ~ Fk), bukan dua parameter bebas.

## 5. Validasi dan tanda tangan fisis

| Tanda tangan | Uji | Prediksi | Terukur | Satuan | Galat | Toleransi | Status |
|---|---|---|---|---|---|---|---|
| a(0) duty 1,0 | T5 | 3.367 | 3.216 | m/s^2 | 4.5% | 10% | LOLOS |
| v_ss duty 1,0 | T5 | 0.5807 | 0.6131 | m/s | 5.6% | 10% | LOLOS |
| u_break | T2 | 0.76 | 0.6431 | duty | 15.4% | 3% | TIDAK |
| u_sustain | T3 | 0.7571 | 0.7 | duty | 7.5% | 3% | TIDAK |
| jarak berhenti coast | T4 | 2.57 | -0.4583 | mm | 117.8% | 10% | TIDAK |
| periode pendulum | T6 | 0.9218 | 0.92 | s | 0.2% | 2% | LOLOS |
| susut amplitudo/1/2 siklus | T6 | 0.01081 | 0.01154 | rad | 6.7% | 15% | LOLOS |
| lambda cart bebas | - | 7.966 | NaN | rad/s | NaN% | 10% | TIDAK |

Validasi T4: galat jarak berhenti median 69.4% (target ≤ 10%), NRMSE 459.3% (target ≤ 10%). Validasi T5: FIT median 62.4%.

Model linear di sekitar upright menghasilkan kutub [0 7.36 -10.725 -4.717]. Δ = 2.1427e-03 kg²·m² (> 0: ya).

## 6. Identifiabilitas dan keterbatasan

1. **T1 gagal memenuhi kriteria.** Hanya 0 titik tunak valid dan v maksimum 0.216 m/s; ku/beq/Fk tidak dapat dipisahkan dari data tunak. Protokol Tabel 6 mensyaratkan rentang v yang lebar; data yang ada tidak memberikannya, sehingga nilai dari fit gabungan harus dibaca sebagai parameter efektif dengan korelasi tinggi.
2. **T7 dan T9 tidak ada.** Tidak ada data kopling bebas dan tidak ada validasi dengan kontroler sebenarnya. Model belum layak untuk desain kendali menurut aturan penolakan Protokol §6.
3. **Mp terkunci.** Mp = M + m = 0.495 kg dipakai tetap. Karena persamaan cart hanya menetapkan nisbah ku/Mp, beq/Mp, Fk/Mp, dan bx/Mp, seluruh nilai gaya dan redaman berskala linear terhadap Mp yang diasumsikan. Bila pendulum sebenarnya dilepas (massa cart M = 0.320 kg), nilai ekivalen adalah 0.646 kali nilai di tabel.
4. **Rentang duty sempit.** Data gerak kontinu hanya ada pada duty 0,80–1,00; duty 0,50–0,70 seluruhnya di bawah breakaway. Akibatnya Fk dan Fs praktis ditentukan oleh segelintir run dan korelasi antar parameter tinggi.
5. **Stick-slip.** Pada duty di sekitar breakaway cart bergerak berloncat (T2: loncatan sampai 0.0 mm dalam 50 ms) — perilaku yang tidak dapat diwakili model Coulomb halus. Residual pada T2/T3 karena itu lebih besar daripada T4/T5 dan bobot per run dipakai untuk mencegahnya mendominasi.
6. **Backlash tidak teridentifikasi.** TRI pada kit2 berjalan di bawah breakaway (puncak ≤ 0.08 duty), jadi x_b = 0 hanya dapat ditulis sebagai asumsi, bukan hasil ukur.

## 7. Cara menjalankan ulang

```matlab
cd('D:\ITB\Semester VII\Sistem Kendali Multivariabel\Tugas-Besar_Kit-2\Tugas-Besar_Downward-final\Program-(Code)\Pengukuran-Kit-Pendulum\analisis\kit2')
analisis_kit2
```

Skrip membutuhkan MATLAB R2024b dengan Optimization Toolbox (lsqnonlin). Semua fungsi bersama ada di `analisis/fungsi/`. Gambar dan tabel ditulis ke `analisis/kit2/hasil/`.
