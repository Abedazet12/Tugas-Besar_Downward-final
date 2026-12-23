# Matlab/ — desain dan verifikasi kendali

Folder ini adalah satu-satunya tempat desain kendali dihitung. Semua nilai plant
berasal dari `parameter_plant.m`; tidak ada angka plant yang ditulis ulang di
skrip lain. Angka kontroler yang dipakai firmware dibaca ulang dan dibandingkan
oleh `verifikasi/cek_konsistensi_firmware.m`.

## Struktur

```
Matlab/
├── parameter_plant.m            parameter plant (satu sumber, dipakai semua)
├── gain_swingup.m               gain swing-up (satu sumber angka)
├── syarat_handover.m            syarat handover + batas keselamatan (satu sumber)
│
├── bersama/                     model dan utilitas lintas folder
│   ├── lin_model.m              matriks A, B di sekitar posisi tegak
│   ├── plant_deriv.m            dinamika nonlinier + gesekan tanh
│   ├── rk4_prop.m               integrator RK4 satu periode kendali
│   └── wrap_pi.m                pembungkus sudut ke (-pi, pi]
│
├── lqr/                         desain kontroler balance
│   ├── desain_lqr.m             14 kandidat Bryson, penyaringan, desain A21
│   ├── catch_area.m             mesin sapuan daerah catch (vektor)
│   ├── sapuan_catch.m           sapuan halus, kotak handover, toleransi cart
│   ├── uji_robust_lqr.m         robustness terhadap ketidakpastian parameter
│   └── hasil/                   keluaran + fig/
│
├── swingup/                     desain hukum swing-up dan simulasi kaskade
│   ├── desain_swingup.m         besaran desain + sapuan gain
│   ├── cermin_firmware.m        salinan langkah demi langkah swingup_core.cpp
│   ├── simulasi_swingup.m       kaskade 9 kondisi awal x 4 estimator
│   ├── uji_robust_swingup.m     robustness terhadap mismatch parameter
│   └── hasil/                   keluaran + fig/
│
├── estimator/                   observer ELO
│   ├── varian_elo.m             parameter tiga varian (baku/cepat/halus)
│   ├── elo_gain.m               gain L dari Riccati + metrik derau
│   ├── desain_elo.m             gain, radius spektral, lantai derau
│   └── hasil/
│
├── verifikasi/
│   ├── cek_konsistensi_firmware.m   bandingkan angka firmware dengan desain
│   └── hasil/
│
├── bandingkan_plant/            plant fit terbaru vs plant old vs log percobaan
│   ├── bandingkan_plant.m       driver (replay duty + kaskade tertutup)
│   ├── plant_varian.m           empat varian: old, old+stik, fit kit2, fit kit3
│   ├── plant_maju.m             RK4 plant + kondisi stik + b_x + b2
│   ├── replay_duty.m            uji loop terbuka (hanya model plant)
│   ├── sim_kaskade.m            plant + cermin_firmware + estimator beda hingga
│   └── hasil/                   ringkasan .txt, CSV, MAT, fig1..fig4 .png
│
├── analisis-amplitudo-cart-balance/   diagnosis ayunan cart di fase balance
│   ├── jalankan_analisis.m      driver: metrik + verifikasi + simulasi + estimator
│   ├── parameter_analisis.m     setelan olah data + angka kontroler firmware
│   ├── muat_log.m               muat rekaman, kenali estimator (beda hingga/ELO)
│   ├── turunan_lokal.m          nilai + turunan 1/2 dengan regresi lokal
│   ├── metrik_balance.m         jangkauan, periode, duty, daerah mati gesek
│   ├── rekonstruksi_duty.m      susun ulang duty dari state estimasi terekam
│   ├── analisis_estimator.m     galat, dither, tunda, bias kecepatan
│   ├── sim_balance.m            lingkar tertutup fase balance (5 varian plant)
│   └── hasil/                   ringkasan .txt, JSON, fig1..fig4 .png
│
├── alternatif-solusi-amplitudo-cart/  simulasi usulan perbaikan
│   ├── jalankan_alternatif.m    driver: 10 solusi x 9 kondisi awal + 3 sapuan
│   ├── parameter_alternatif.m   setelan, plant, kontroler, daftar solusi
│   ├── modulator_pdm.m          modulator PDM sigma-delta orde-1
│   ├── plant_u0.m               plant dengan duty breakaway diatur (uji sensitivitas)
│   ├── sim_kaskade_alt.m        satu run: plant + cermin_firmware + modulator
│   ├── metrik_alt.m             metrik satu run (fokus fase balance)
│   └── hasil/                   ringkasan .txt, JSON, CSV, fig1..fig4 .png
│
└── verifikasi_model/            verifikasi model plant (sudah ada sebelumnya)
```

`bandingkan_plant/` memerlukan hasil `../Program-(Code)/Pengukuran-Kit-Pendulum/analisis/kitN/hasil/`
(skrip fitting rev3.0) di samping `lqr/hasil/desain_lqr.mat`.

Setiap skrip menulis ke `hasil/` di foldernya sendiri. Skrip yang membutuhkan
hasil desain LQR membaca `lqr/hasil/desain_lqr.mat`.

## Urutan menjalankan

Setiap skrip menambahkan folder yang diperlukan ke path secara otomatis, jadi
cukup `cd` ke folder skripnya (MATLAB R2024b):

| # | Perintah | Keluaran | Waktu |
|---|---|---|---|
| 1 | `cd lqr; desain_lqr` | `lqr/hasil/desain_lqr.*` | ±35 s |
| 2 | `cd lqr; sapuan_catch` | `lqr/hasil/sapuan_catch.*`, `lqr/hasil/fig/fig_catch.png` | ±20 s |
| 3 | `cd lqr; uji_robust_lqr` | `lqr/hasil/uji_robust_lqr.*` | ±3 menit |
| 4 | `cd estimator; desain_elo` | `estimator/hasil/desain_elo.*` | ±3 s |
| 5 | `cd swingup; desain_swingup` | `swingup/hasil/desain_swingup.*` | ±90 s |
| 6 | `cd swingup; sapuan_parameter` | `swingup/hasil/sapuan_parameter.*` | ±4 menit |
| 7 | `cd swingup; simulasi_swingup` | `swingup/hasil/simulasi_swingup.*`, `fig_kaskade.png`, `fig_estimator.png` | ±150 s |
| 8 | `cd swingup; uji_robust_swingup` | `swingup/hasil/uji_robust_swingup.*` | ±11 menit |
| 9 | `cd verifikasi; cek_konsistensi_firmware` | `verifikasi/hasil/cek_konsistensi.*` | ±5 s |
| 10 | `cd bandingkan_plant; bandingkan_plant` | `bandingkan_plant/hasil/*` | ±65 s |
| 11 | `cd analisis-amplitudo-cart-balance; jalankan_analisis` | `analisis-amplitudo-cart-balance/hasil/*` | ±60 s |
| 12 | `cd alternatif-solusi-amplitudo-cart; jalankan_alternatif` | `alternatif-solusi-amplitudo-cart/hasil/*` | ±180 s |

Skrip 2, 3, 5, 6, 7, dan 8 memuat `lqr/hasil/desain_lqr.mat`, jadi jalankan skrip 1
lebih dahulu. Skrip 11 dan 12 berdiri sendiri: masukannya rekaman telemetri di
`Program-(Code)/Swing-Up-Kit-Pendulum/data/` dan
`.../mungkin_data_elo/`, `estimator/hasil/desain_elo.json`, serta
`lqr/hasil/desain_lqr.mat`.

## Konvensi

- `phi = 0` saat tegak; `z = [x; phi; xdot; phidot]`; `u` = duty, `|u| <= 1`.
- `Ts = 2 ms`, `nsub = 2`; pengukuran dikuantisasi (`xpc`, `thpc`).
- Satuan SI. Ringkasan `.txt` memakai koma desimal; `.json`/`.mat` menyimpan
  angka penuh untuk diolah lagi.
- Dokumen desain di root workspace: `Desain_Kontroler_LQR_dan_Syarat_Handover.docx`
  dan `Desain_Swing-Up_dan_Estimator.docx`; keduanya memuat persamaan OMML yang
  bersesuaian dengan hukum di skrip ini.
