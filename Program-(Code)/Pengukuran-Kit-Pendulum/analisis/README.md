# Analisis Data dan Fitting Parameter Model Pendulum–Cart

Folder ini berisi skrip MATLAB untuk menganalisis data pengukuran kit pendulum
dan memfit parameter model plant sesuai
`Protokol_Pengukuran_dan_Percobaan_Parameter_Model_Pendulum_rev3.0_amandemen.docx`
(Pers. 1–19) serta dokumen penurunan model
`Penurunan_Model_Inverted_Pendulum_Cart_rev.docx`.

## Struktur

```
analisis/
├── fungsi/                   fungsi bersama (dipakai kedua kit)
│   ├── cfg_kit.m             parameter terukur/terkunci + jalur berkas + kriteria
│   ├── inventaris.m          pindai data_kitN, klasifikasi run dari nama + metadata
│   ├── muat_run.m            muat satu rekaman (CSV) menjadi struct sinyal
│   ├── sim_cart_batch.m      RK4 gerak cart (Pers. 15/16) untuk banyak run sekaligus
│   ├── sim_poros_batch.m     RK4 osilasi pendulum (Pers. 17), banyak run
│   ├── sim_plant.m           plant terkopel penuh (Pers. 1–9), untuk validasi/linearisasi
│   ├── analisis_tunda.m      C8  → tau_d
│   ├── analisis_drag.m       T1  → peta drag tunak, beq/ku, Fk/ku
│   ├── analisis_breakaway.m  T2  → u_break, Fs efektif
│   ├── analisis_sustain.m    T3  → u_sustain, Fk efektif
│   ├── analisis_coast.m      T4  → v0, jarak berhenti, perlambatan
│   ├── analisis_run.m        T5  → a(0), v(0,5), pemeriksaan silang
│   ├── analisis_osilasi.m    T6  → Jp, bth, Tk, b2 (fit global + AIC + jackknife)
│   ├── analisis_kekakuan.m   T8  → kx, xb
│   ├── fit_gabung.m          fit grey-box gabungan T1–T5 (Protokol §5.1)
│   ├── validasi_tanda_tangan.m  validasi + tanda tangan fisika (Bab 6)
│   ├── tulis_laporan.m       tabel hasil + ringkasan_analisis.md
│   ├── jalankan_analisis.m   pipeline satu kit
│   ├── ci_korelasi.m         CI dari Jacobian (QR) + matriks korelasi
│   ├── cari_segmen.m         segmen kontinu terpanjang
│   ├── pval_f.m              nilai p uji F tanpa Statistics Toolbox
│   ├── gbr_simpan.m          simpan gambar ke hasil/
│   └── simpan_csv.m          tulis tabel UTF-8 ke hasil/
├── kit2/
│   ├── analisis_kit2.m       driver untuk data_kit2
│   └── hasil/                gambar .png, tabel .csv, analisis_kit2.mat, ringkasan
└── kit3/
    ├── analisis_kit3.m       driver untuk data_kit3
    └── hasil/
```

## Cara menjalankan

```matlab
cd('<...>/Program-(Code)/Pengukuran-Kit-Pendulum/analisis/kit2')
analisis_kit2
```

atau untuk kit3: `cd(.../analisis/kit3); analisis_kit3`.

Kebutuhan: MATLAB R2024b + Optimization Toolbox (`lsqnonlin`). Waktu jalan
±3 menit per kit (sebagian besar untuk fit gabungan + bootstrap).

## Keluaran (`kitN/hasil/`)

| Berkas | Isi |
|---|---|
| `ringkasan_analisis.md` | laporan naratif: hasil per uji, tabel parameter, pemilihan model, validasi, keterbatasan |
| `parameter_model.csv` | tabel parameter bergaya Tabel 4/5 protokol (simbol, satuan, jenis, uji, nilai, CI95, status) |
| `metrik_*.csv` | metrik per run untuk setiap uji |
| `validasi_T4.csv`, `validasi_T5.csv`, `tanda_tangan.csv` | validasi model dan tanda tangan fisika (Tabel 8) |
| `korelasi_param.csv` | matriks korelasi parameter fit gabungan |
| `pemilihan_model_cart.csv`, `pemilihan_model_poros.csv` | perbandingan AIC/BIC |
| `C8_tunda_aktuator.png` … `T8_kekakuan_backlash.png` | gambar per uji |
| `gabung_contoh_run.png`, `gabung_residu.png`, `gabung_korelasi.png` | mutu fit gabungan |
| `validasi_T4.png`, `validasi_T5.png`, `validasi_model_linear.png` | validasi dan model linear |
| `analisis_kitN.mat` | seluruh struct hasil (dapat dimuat ulang) |

## Catatan metodologis

1. **Parameter terukur/terkunci** (M, m, L, l, r, S, xpc, thpc, g, vs, ws, u_max)
   ada di `cfg_kit.m` dan tidak difit. Nilai berasal dari T0 dan dokumen
   perancangan; ganti di satu tempat bila ada hasil T0 terbaru.
2. **Mp terkunci** pada 0,495 kg. Persamaan cart hanya menetapkan nisbah
   ku/Mp, beq/Mp, Fk/Mp, bx/Mp, sehingga semua nilai gaya/redaman berskala
   linear terhadap Mp yang diasumsikan.
3. **Fit gabungan** memakai seluruh lintasan T1–T5 (posisi, bukan turunan),
   kondisi awal x(0)=v(0)=0, offset posisi per run sebagai nuisance, bobot
   kuantisasi σx = xpc/√12, dan robustifikasi per run. Model A/B/C dipilih
   dengan AIC; model C (Stribeck) hanya diagnostik sesuai Protokol §5.3.
4. **Ketidakpastian** dilaporkan dari tiga sumber: CI formal Jacobian,
   bootstrap per run, dan sensitivitas skema pembobotan. CI formal selalu
   lebih sempit karena residu saling berkorelasi.
5. **T7 dan T9 tidak ada di dataset**, jadi validasi kontrol (lapisan terakhir
   Protokol Bab 6) belum dapat dijalankan. Model belum boleh dipakai untuk
   desain kendali sampai T9 dijalankan.
