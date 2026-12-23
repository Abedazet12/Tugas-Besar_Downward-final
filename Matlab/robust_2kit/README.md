# robust_2kit/ — satu kontroler swing-up + LQR untuk Kit 2 dan Kit 3

Folder ini berisi **sapuan ulang parameter kontroler** (hukum swing-up dan LQR)
untuk plant yang parameternya berasal dari hasil fitting terbaru
`Program-(Code)/Pengukuran-Kit-Pendulum/analisis/kit2` dan `kit3`, dengan
sasaran **satu set gain yang sama dipakai di kedua kit**.

Versi awal (`Matlab/swingup`, `Matlab/lqr`, `Matlab/parameter_plant.m`) **tidak
diubah** dan tidak dipakai sebagai dependensi kecuali sebagai pembanding yang
hanya dibaca. Seluruh plant, kontroler, dan skrip baru di folder ini mandiri:
`wrap_pi`, `plant_deriv_2kit`, `rk4_prop_2kit`, `lin_model_2kit` adalah salinan
tidak-berubah dari `Matlab/bersama` dengan nama sendiri, supaya folder ini dapat
dijalankan tanpa menambah/mengubah berkas versi awal.

## 1. Ringkasan hasil

| Besaran | Versi awal | Satu kontroler ini |
|---|---|---|
| Parameter plant | rev2.1 (ku 5,67; Fk 2,24; beq 0,97) | fit rev3.0 kit2/kit3 |
| Plant desain (nominal kontroler) | rev2.1 | titik tengah geometris kit2–kit3 |
| `aPump` | 4,50 | **3,25** m/s² |
| `kp` / `kd` | 130 / 4,03 | **90 / 2,54** |
| `ke` | 8,0 | **12,0** |
| `uKick` | 0,35 | **1,00** (duty breakaway 0,72–0,76) |
| `K` LQR | −8,33 / +13,58 / −5,24 / +1,83 | **−8,33 / +18,38 / −6,41 / +2,44** |

Hasil simulasi kaskade penuh (pengukuran terkuantisasi, estimator beda hingga,
Ts 2 ms) pada plant hasil fit:

| | Kit 2 | Kit 3 |
|---|---|---|
| handover (9 kondisi awal) | **0/9** | **9/9** |
| balance berhasil | 0/9 | **9/9** |
| waktu handover (median) | – | 7,97 s |
| ekskursi cart maksimum | 80 mm | 79 mm |
| osilasi handover | – | 8,0 mm |
| waktu settle | – | 1,20 s |
| \|φ\| maks fase balance | – | 0,033 rad |
| sudut terdekat ke tegak | **41,3°** | 0° |

Sedangkan gain versi awal pada plant hasil fit: kit2 hanya sampai **79,3°** dari
tegak (jauh dari syarat handover), kit3 **0/9**. Jadi sapuan ulang ini
memperbaiki margin kit2 sebesar 38° dan membuat kit3 berhasil penuh.

## 2. Temuan yang harus dibaca lebih dulu

**Dengan parameter hasil fit, Kit 2 belum dapat di-swing-up oleh hukum ini.**
Penyebabnya terukur, bukan dugaan:

1. Otoritas bersih kit2 hanya `a_net1 = B3·(1−Fk/ku) = 4,65 m/s²` (kit3
   10,91 m/s²); duty tahan gerak `Fk/ku = 0,757` (kit3 0,720) memakan 76 % dari
   rentang duty.
2. Kecepatan tunak cart kit2 `(ku−Fk)/beq = 0,58 m/s` (kit3 0,43 m/s).
3. Pompa energi berhenti pada `E/E* ≈ 0,83`, yaitu 48° dari tegak, sementara
   syarat handover menuntut `|dE|/E* ≤ 1 %` (≈ 11° dari tegak). Peningkatan
   `aPump` tidak menolong: di atas ~0,9·`a_net1` referensi jenuh (`wb → 0`) dan
   pompa justru mati.
4. Ambang skala gesek: bila `Fk`, `Fs`, `beq` dikalikan **0,80** (gesek 20 %
   lebih rendah dari hasil fit), kit2 langsung **3/3 handover dan balance**
   dengan gain yang sama. Pada 0,85 masih 25°, pada 0,90–1,00 gagal.
   Jadi kit2 hanya 20 % di luar keterjangkauan hukum ini.

Angka hasil fit berasal dari uji cart **tanpa pendulum** (T1/T2/T3/T5), dan
`analisis/kitN/hasil/ringkasan_analisis.md` mencatat bahwa uji T7/T9 tidak ada
sehingga model belum boleh dipakai untuk desain kendali. `bandingkan_plant`
juga sudah melaporkan hal yang sama dari sisi lain: dengan kontroler apa adanya,
plant baru gagal kaskade di simulasi **padahal log perangkat berhasil 8/8**.
Selisih model-vs-perangkat itu belum terselesaikan dan berada di luar lingkup
folder ini; yang dapat disimpulkan di sini adalah **pada model hasil fit, kit2
0,80× gesek dari ambang**.

Konsekuensi praktis: gain di folder ini adalah yang terbaik yang dapat dicapai
pada model hasil fit (margin kit2 naik 38°, gesek ambang 0,80), dan **siap
dipakai di kedua kit begitu gesek efektif plant terkopel dikonfirmasi ≤ 0,8×
nilai fit** (mis. lewat T7/T9). Bila ternyata gesek terkopel setinggi hasil fit,
hukum ini secara struktural tidak dapat men-swing-up kit2 dan perlu perubahan
hukum (umpan balik kecepatan cart, bukan hanya posisi), bukan sekadar gain.

## 3. Berkas

```
parameter_plant_2kit.m     parameter plant kit2/kit3 hasil fit + plant nominal
plant_deriv_2kit.m         turunan plant M1 (halus), dipakai kontroler & plant
plant_2kit.m               maju satu periode RK4 + kondisi stik + b_x (Pers. 15,181-182)
rk4_prop_2kit.m            RK4 input-ditahan (prediksi estimator)
lin_model_2kit.m           linearisasi di tegak (desain LQR)
wrap_pi.m                  bungkus sudut (salinan)
kontroler_2kit.m           salinan urutan swingup_core.cpp (HUKUM TIDAK BERUBAH)
gain_2kit.m                G dan K yang diserahkan (satu sumber angka)
syarat_2kit.m              syarat handover (nilai tidak diubah)
jalankan_kaskade_2kit.m    mesin simulasi kaskade (dipakai semua skrip lain)
catch_area_2kit.m          sapuan daerah catch LQR
desain_lqr_2kit.m          [1] sapuan gain LQR pada kedua plant
desain_swingup_2kit.m      [2] sapuan gain swing-up pada kedua plant
simulasi_2kit.m            [3] simulasi kaskade final + gambar
uji_robust_2kit.m          [4] varian plant, tunda, derau, skala gain
uji_mandiri_2kit.m         [5] uji kesamaan plant/hukum dan konsistensi angka
jalankan_semua_2kit.m      pemanggil seluruh urutan
hasil/                     .txt .mat .json + fig/
```

## 4. Cara menjalankan

```matlab
cd('<...>/Matlab/robust_2kit')
jalankan_semua_2kit          % ± 8 menit; atau satu per satu:
desain_lqr_2kit              % ± 80 s
desain_swingup_2kit          % ± 5 menit
simulasi_2kit                % ± 40 s
uji_robust_2kit              % ± 70 s
uji_mandiri_2kit             % ± 10 s
```

Prasyarat (hanya dibaca): `Matlab/lqr/hasil/desain_lqr.mat`,
`Matlab/parameter_plant.m`, `Matlab/gain_swingup.m`, `Matlab/syarat_handover.m`,
`Matlab/swingup/cermin_firmware.m`, dan
`Program-(Code)/Pengukuran-Kit-Pendulum/analisis/kitN/hasil/parameter_model.csv`.
MATLAB R2024b + Control System Toolbox (untuk `lqr`, `ss`, `margin`).

## 5. Asumsi dan keputusan desain

1. **Hukum kendali tidak diubah.** Diperiksa `uji_mandiri_2kit` bagian [2]:
   `kontroler_2kit` memberi duty yang **identik bitwise** dengan
   `Matlab/swingup/cermin_firmware.m` untuk 1500 sampel. Yang berubah hanya
   angka gain dan parameter nominal.
2. **Plant yang disimulasikan = parameter hasil fit apa adanya** (model M1,
   gesek Coulomb `tanh`, `b_x` saat duty nol, `b2 = 0`, `taud = 0`), dan
   diverifikasi angka-per-angka dengan `parameter_model.csv` (uji mandiri [3],
   selisih 0). Kondisi stik (Pers. 181–182) **tidak** dipakai untuk desain,
   karena ambangnya diidentifikasi tanpa pendulum; pengaruhnya diuji terpisah
   (varian "stik aktif") dan tidak mengubah hasil kit3.
3. **Plant nominal = titik tengah geometris kit2–kit3** untuk `ku, beq, Fk, Jp,
   Bth, Tk`. Dua kit berbeda kira-kira multiplikatif (ku 6,9 vs 14,1); rata-rata
   geometris meminimumkan simpangan logaritmik terburuk sehingga satu kontroler
   menghadapi rasio gain aktuator ±1,42, bukan 2,03 bila nominal diambil dari
   salah satu kit. (Diuji juga nominal = kit2; hasil kit2 tidak berubah.)
4. **LQR dipilih dengan aturan berurutan**: fraksi kotak handover kit terburuk,
   lalu peta catch kit terburuk, lalu norma gain terkecil, lalu kutub tercepat
   paling lambat. Kandidat A32 menang: 21 %/24 % (kit2/kit3), ‖K‖ 21,3,
   kutub dominan −2,40/−2,16 1/s, stabil untuk faktor gain aktuator k ≥ 0,108.
   Perbedaan antar kandidat kecil (semua 13–16 % peta catch); K lama pada plant
   baru memberi 18 %/22 %, jadi LQR bukan bagian yang kritis di sini.
5. **Metrik `phiMin` bersifat chaotik terhadap gain** (sistem pompa bang-bang
   jenuh): selisih 5–10° antar titik yang berdekatan adalah derau, bukan
   optimasi halus. Karena itu pemilihan memakai 6 kondisi awal dan penyaringan
   kit3 wajib 6/6, bukan satu titik terbaik hasil sapuan kasar.

## 6. Status verifikasi

| Uji | Status |
|---|---|
| `jalankan_semua_2kit` ujung-ke-ujung | **dijalankan**, selesai tanpa galat (460 s) |
| `checkcode` seluruh 18 berkas .m baru | **lulus**, 0 pesan |
| Uji mandiri plant vs `rk4_prop_2kit` | **lulus**, selisih 0 (200 langkah, 2 kolom) |
| Uji mandiri hukum vs `cermin_firmware` | **lulus**, selisih duty 0 (1500 sampel) |
| Parameter vs `parameter_model.csv` | **lulus**, selisih relatif 0 |
| Gain vs hasil desain | **lulus**, selisih ≤ 2,4e−4 |
| Simulasi kaskade kedua kit | **dijalankan** (kit3 9/9, kit2 0/9) |
| Uji robust 12 varian | **dijalankan** (lihat `hasil/uji_robust_2kit.txt`) |
| Konvergensi sub-langkah (nsub 2→16) | **diperiksa**: kesimpulan kit2 tidak berubah |
| Validasi pada perangkat (T9) | **belum** — di luar lingkup, data tidak tersedia |

Batas keberlakuan dari uji robust (`hasil/uji_robust_2kit.txt`): kit3 tetap
handover dan balance pada stik aktif, tunda aktuator 2 dan 4 ms, skala gain LQR
0,5× dan 1,5×, serta derau pengukuran agresif (0,5 mm / 1 mrad; 2/3 balance).
kit3 **gagal** bila gesek 1,20×, `ku` 0,85×, atau inersia/gesek poros naik
(`Jp` 1,10×, `Tk` 2×, `Bth` 2×) — konsisten dengan pompa yang bekerja dekat
batas saturasi, jadi variasi parameter plant >15 % perlu dinilai ulang.

## 7. Catatan riak duty fase balance

Fase balance memakai feedforward gesek `(Fk/ku)·tanh(v/vs)` dari hukum asli.
Dengan `vs = 0,0208 m/s` fungsi itu praktis `sign(v)`, sehingga duty beriak
±Fk/ku = ±0,74 (versi awal ±0,39). Pada simulasi: saturasi duty 15 %, ganti
tanda 125 kali/detik, tetapi cart hanya bergerak 6,4 mm RMS karena riak berada
**di dalam kerucut gesek**. Perilaku ini warisan hukum asli dan diperbesar oleh
rasio gesek hasil fit; perlu dinilai di perangkat (pemanasan/penguatan motor),
bukan diperbaiki dengan mengubah hukum di folder ini.
