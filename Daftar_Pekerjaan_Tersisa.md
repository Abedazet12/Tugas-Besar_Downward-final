# Daftar Pekerjaan Tersisa — Tugas Besar EL4031 (Kit 2: cart–pendulum)

Disusun dari `Rules-Tugas-Besar.pdf` (bagian 2 format laporan, bagian 3 video,
bagian 4 rubrik) dan kondisi workspace per 8 Desember 2026.

## 1. Apa yang sudah ada (bukti)

| Sudah ada | Bukti |
|---|---|
| Model nonlinier, linearisasi, state-space kontinu | `Penurunan_Model_Inverted_Pendulum_Cart_rev.docx`, `Matlab/bersama/` |
| Identifikasi parameter + verifikasi model (7 gambar) | `Analisis_Parameter_Model_Pendulum_old-v1.docx`, `Matlab/verifikasi_model/hasil/` |
| Uji komponen & plant skala penuh, open-loop, 2 kit, terekam CSV | `Program-(Code)/Pengukuran-Kit-Pendulum/data_kit2` (152 run) dan `data_kit3` (153 run), masing-masing `.csv` + `.mat` + `meta/*.meta.txt` |
| Desain LQR + daerah catch + syarat handover | `Desain_Kontroler_LQR_dan_Syarat_Handover.docx`, `Matlab/lqr/hasil/` |
| Desain swing-up + 3 varian observer ELO (Riccati, ρ(Ad−LC)) | `Desain_Swing-Up_dan_Estimator.docx`, `Matlab/estimator/hasil/desain_elo.*` |
| Simulasi kaskade 9 kondisi × 4 estimator + robustness 150 plant | `Matlab/swingup/hasil/simulasi_swingup.txt`, `uji_robust_swingup.*` |
| Firmware ESP32 + host MATLAB, kompilasi OK, angka konsisten dengan desain | `Program-(Code)/Swing-Up-Kit-Pendulum/`, `Matlab/verifikasi/hasil/cek_konsistensi.txt` |
| 16 log hardware swing-up → balance (2 grup × trigCart × visc), **est=0 beda hingga**, 16/16 mencapai mode balance | `Program-(Code)/Swing-Up-Kit-Pendulum/data/*.mat` |

Yang **belum ada sama sekali**: laporan IEEE, video YouTube, slide presentasi,
diagram rangkaian, flowchart program, log hardware dengan `est=1` (ELO), dan
log hardware dengan gangguan saat closed-loop.

## 2. Pekerjaan tersisa

### A. Laporan akhir — rubrik penulisan 20 poin, sekarang 0

1. **Tulis laporan IEEE conference (Bahasa Inggris, ≤ 12 halaman)** dengan
   urutan wajib I–VI. Tujuh `.docx` yang ada adalah dokumen kerja berbahasa
   Indonesia, bukan laporan; tidak ada Introduction, Problem Statement,
   Research Method, Implementation, Result and Analysis, Conclusion, maupun
   daftar rujukan gaya IEEE. Ini prasyarat seluruh poin penulisan.
2. **II.a — model diskrit LTI.** Rule meminta model nonlinier, terlinearisasi,
   **dan diskrit**. `Ad`, `Bd` sudah dihitung di
   `Matlab/estimator/elo_gain.m:23` dan `verifikasi_model_pendulum.m:588`
   (Ts = 2 ms), tetapi belum pernah disajikan sebagai tabel dalam dokumen.
3. **II.b — spesifikasi desain eksplisit.** Belum ada pernyataan target terukur.
   Bahannya sudah ada: margin fase 76,4° @ 55,4 rad/s, waktu ganda loop 90 ms,
   luas catch 2,352 rad·rad/s, ekskursi cart maksimum 91,8 mm (simulasi),
   waktu trigger 3,1–5,3 s, batas `|phi|` 1,2 rad.
4. **III — metode dan pengujian kestabilan sebagai satu narasi.** Analitik dan
   komputasi sudah lengkap (Riccati, kutub loop tertutup, ρ(Ad−LC) 0,757–0,915
   pada 0–180°, Lyapunov energi, 36 run simulasi, 150 plant robustness); yang
   kurang hanya penyajian. Ini pembeda nilai 15 vs 20 di komponen perancangan.
5. **IV.a — diagram rangkaian.** Belum ada skema. Yang ada hanya tabel pin
   (`README.md` §1: encoder 32/33, 25/26; driver 18/19/21; suplai 12 V). Perlu
   skema ESP32–L298N–encoder–motor + foto wiring + catatan saturasi (`UMAX`,
   arus driver, `XLIM` 0,120 m).
6. **IV.b — flowchart program.** Tidak ada kata "flowchart"/"diagram alir" di
   seluruh dokumen. Perlu diagram alir: baca encoder → estimator → mode
   kick/swing-up/balance → saturasi → PWM → telemetri, termasuk pembagian task
   core 0/1 dan jadwal absolut 2 ms.
7. **Etika penulisan.** Laporan diperiksa Turnitin (batas AI 70%); dokumen kerja
   tidak boleh ditempel mentah-mentah, argumen harus ditulis ulang dan
   dijustifikasi dengan hasil pengujian, bukan asumsi.

### B. Implementasi & eksperimen — rubrik 30 poin, sekarang ±20–25

8. **Uji ELO di hardware (`EST 1`).** Sudah dicoba 12-12-2026: 8 run
   (4 beda hingga, 4 ELO baku) di `Program-(Code)/OL-CL_Record-rev-timer/data/`;
   ELO lolos 1/4, beda hingga 4/4. Analisis + perbaikan ada di README varian
   itu §8 (`Matlab/estimator/analisis_elo_hw.m`). Sisa pekerjaan: 3 varian
   `ELO 0/1/2` × 2 repetisi dengan `TRIG 1 VISC 1`, dan `EST 3` +
   `SET FFGAIN` yang baru dikompilasi tetapi belum diuji di kit.
9. **Uji closed-loop dengan gangguan.** Belum ada log dengan gangguan saat mode
   balance. Perlu dorongan/ketukan terukur pada cart, direkam, lalu dihitung
   waktu pemulihan dan simpangan puncak. Ini juga bahan wajib video.
10. **Ekspor log swing-up ke `.csv`/`.txt`.** `sw_fw_host.m:307-315` hanya
    menulis `fw_<nama>.mat`. Syarat "logging .csv/.txt" sebenarnya sudah
    terpenuhi oleh 305 CSV kampanye pengukuran, tetapi menyamakan format
    memudahkan lampiran data dan reproduksi.
11. **Dokumentasi pengujian komponen.** Uji T0–T11 sudah dijalankan pada dua
    kit (305 run, meta berisi SHA-256), tetapi tidak ada dokumen hasilnya:
    `analisis/kit2/hasil/` dan `analisis/kit3/hasil/` **kosong**, dan
    `Analisis_Parameter_Model_Pendulum_old-v1.docx` (26 Nov) **mendahului**
    data 5 Des. Perlu dipastikan: apakah data 5 Des menggantikan parameter
    (`parameter_plant.m` masih mengutip "old-v1") atau hanya validasi. Bila
    parameter berubah, desain LQR/swing-up dan angka firmware harus diulang.

### C. Analisis — rubrik 20 poin, sekarang ±10

12. **Analisis hasil eksperimen + perbandingan controller.** Belum ada bagian
    yang membandingkan: (a) estimator beda hingga vs ELO (simulasi sudah: RMS
    kecepatan 3,9 vs 5,2–7,5 mm/s, RMS duty balance 0,454 vs 0,148–0,186),
    (b) `TRIG 0` vs `TRIG 1` (waktu trigger 3,14 s vs 5,39 s di simulasi),
    (c) `VISC 0` vs `VISC 1`, (d) simulasi vs hardware (16/16 balance, |x|
    maksimum 0,077–0,103 m, `XLIM` hardware 0,120 m vs asumsi simulasi 0,100 m).
13. **Evaluasi multi-kondisi + rekomendasi.** Rubrik 20 poin meminta interpretasi,
    evaluasi di bawah berbagai kondisi, dan rekomendasi perbaikan. Bahan
    robustness ada; yang belum pembahasan berbasis data hardware (kenapa ELO
    lebih halus tetapi bergantung model, kenapa `TRIG 1` memperlambat trigger,
    pengaruh saturasi 1,0 dan lompatan duty) serta rekomendasi (batas `XLIM`,
    anti-windup, estimator adaptif, penambahan sensor).

### D. Video & presentasi — rubrik 10 poin, sekarang 0

14. **Video YouTube.** Tidak ada file video hardware dan tidak ada tautan
    YouTube di workspace (`.mp4` yang ada hanya animasi simulasi di
    `workspace-old-*`). Isi wajib sesuai rule: open-loop + gangguan, lalu
    closed-loop + gangguan.
15. **Slide presentasi.** Belum ada `.pptx`. Struktur: model → desain → hasil
    simulasi → hasil hardware → perbandingan → kesimpulan.

## 3. Perkiraan dampak ke nilai

| Komponen | Maks | Sekarang | Setelah item di atas |
|---|---|---|---|
| Perancangan pengendali | 20 | 15–20 (analitik + komputasi lengkap, kurang penyajian) | 20 |
| Implementasi hardware | 30 | 20–25 (ELO & gangguan belum; CSV sudah ada) | 30 |
| Penulisan laporan | 20 | 0 (belum ada laporan IEEE) | 20 |
| Analisis | 20 | 10 (analisis simulasi ada, eksperimen belum) | 20 |
| Presentasi | 10 | 0 | 10 |

## 4. Urutan eksekusi yang disarankan

1. Putuskan status data 5 Des (item 11) — menentukan apakah desain harus diulang.
2. Satu sesi bench: ELO 3 varian + closed-loop dengan gangguan (item 8–9),
   sekaligus merekam bahan video.
3. Analisis data + gambar perbandingan (item 12–13).
4. Tulis laporan IEEE, termasuk model diskrit, spesifikasi, rangkaian, flowchart
   (item 1–6).
5. Video YouTube dan slide (item 14–15).
