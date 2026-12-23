# bandingkan_plant/ — plant hasil fitting terbaru vs plant old vs log percobaan

Membandingkan tiga hal pada kondisi yang sama:

| Varian | Sumber | Ciri |
|---|---|---|
| `old` | `Matlab/parameter_plant.m` apa adanya (identifikasi rev2.1 / model nominal firmware) | tanpa kondisi stik, Fk 2,24 N, beq 0,97 |
| `oldS` | parameter `old` + kondisi stik Pers. 181–182 | nilai parameter sama, struktur berbeda |
| `baru2` | `analisis/kit2/hasil/analisis_kit2.mat` (fit rev3.0 data_kit2) | M1 + stik, Fk 5,26 N, beq 2,90 |
| `baru3` | `analisis/kit3/hasil/analisis_kit3.mat` (fit rev3.0 data_kit3) | M1 + stik, Fk 10,12 N, beq 9,25 |

Acuan: 16 log `Program-(Code)/Swing-Up-Kit-Pendulum/data/fw_*.mat`
(8 kit2 + 8 kit3, 100 Hz, 20,5 s) yang direkam dengan kontroler firmware dan
estimator beda hingga.

## Dua uji

1. **Replay duty terekam** (`replay_duty.m`) — duty dari log dimainkan pada
   tiap plant, loop terbuka. Kontroler dan estimator keluar dari loop, jadi
   yang diuji **hanya model plant**. Ukuran: NRMSE x pada 0–1 s, 0–4 s, dan
   total; ekskursi maksimum; waktu divergensi (|Δx| > 20 mm).
2. **Kaskade tertutup** (`sim_kaskade.m`) — plant + `cermin_firmware.m`
   (salinan `swingup_core.cpp`) + estimator beda hingga, Ts 2 ms, nsub 2,
   pengukuran terkuantisasi. Kontroler dan estimator memakai parameter
   **nominal** `parameter_plant.m` (seperti firmware sebenarnya), jadi
   perbedaan hasil murni berasal dari plant. Ukuran: waktu handover,
   ekskursi cart, amplitudo osilasi 1–3 s setelah handover, waktu settle,
   energi maksimum, keberhasilan balance.

## Berkas

```
bandingkan_plant.m       driver (jalankan ini)
plant_varian.m           daftar 4 varian plant
plant_maju.m             RK4 plant + kondisi stik + b_x + b2 (Pers. 1–9, 15, 17, 181–182)
replay_duty.m            uji 1
sim_kaskade.m            uji 2
metrik.m                 metrik kaskade (definisi sama untuk log dan simulasi)
muat_log.m               pemuat log + pembaca setelan #CFG dari log
rapikan_*.m, ambil.m     peringkas tabel
gambar_banding.m         gambar 1–4
hasil/                   ringkasan_bandingkan.txt, 3 CSV, 1 MAT, 6 PNG
```

## Cara menjalankan

```matlab
cd('<...>/Matlab/bandingkan_plant')
bandingkan_plant
```

Prasyarat: `analisis/kit2/hasil/analisis_kit2.mat` dan `analisis_kit3/...`
sudah ada (jalankan `analisis/kitN/analisis_kitN.m` lebih dahulu), serta
`Matlab/lqr/hasil/desain_lqr.mat`. Waktu ±65 s.

## Hasil ringkas (lihat `hasil/ringkasan_bandingkan.txt`)

- **Replay**: plant baru jauh lebih dekat ke data (NRMSE x 0–1 s: 19–42 %)
  daripada plant old (380–542 %); model old bahkan meluncur sampai 1,9–2,7 m
  padahal rel hanya 0,275 m. Ini bukti kuantitatif bahwa parameter old terlalu
  "ringan" untuk rezim duty besar.
- **Kaskade**: dengan kontroler apa adanya, plant old dan oldS mencapai
  handover 8/8 seperti log, tetapi osilasi cart-nya 1,3–1,6 mm sedangkan log
  19–28 mm. Menambahkan **kondisi stik** pada parameter yang sama (oldS)
  menghasilkan 10,1–10,8 mm dan settle 15,7–16,7 s — mendekati log
  (15,4–16,2 s). Jadi osilasi handover lebih ditentukan oleh **struktur gesek**
  daripada nilai parameternya.
- **Plant baru gagal kaskade** (baru2 0/8, baru3 1–2/8 handover, energi
  berhenti di 0,77–0,96 E*): kontroler masih memakai model nominal old
  (feedforward Fk/ku hanya 0,394 duty, sedangkan plant baru butuh 0,72–0,76),
  dan kondisi stik yang diidentifikasi tanpa pendulum terlalu tinggi untuk
  plant terkopel. Plant baru belum boleh dipakai untuk desain kendali sebelum
  T7/T9 dijalankan dan kontroler diuji ulang.
