# alternatif-solusi-amplitudo-cart â€” simulasi alternatif solusi ayunan cart

Folder ini mensimulasikan usulan perbaikan amplitudo ayunan cart di fase
balance, **dari swing-up sampai balance**, pada plant yang sama dan sembilan
kondisi awal yang sama, sehingga hasilnya dapat dibandingkan langsung.

Masalah yang diperbaiki (diagnosisnya di `../analisis-amplitudo-cart-balance/`):
duty breakaway `u0 = Fs/ku = 0,699` sedangkan feedforward gesek firmware hanya
`Fk/ku = 0,394`, dan LQR tidak punya aksi integral. Akibatnya pada sebagian
besar waktu balance gaya bersih yang bekerja pada cart ada di dalam daerah
mati gesek statik, cart menempel, lalu meluncur jauh ketika duty akhirnya
melewati `u0`.

## 1. Definisi solusi

| Kode | Perubahan |
|---|---|
| **D0** | baseline: PWM kontinu, FF `(Fk/ku)Â·tanh(vÌ‚/vs)`, estimator beda hingga |
| **S1** | modulator PDM sigma-delta **pada fase balance saja** |
| **S2** | **hanya feedforward** diubah memakai Fs: `ffGain` 1,0 â†’ `Fs/Fk` = 1,7749 |
| **S3** | **PDM penuh**, dari kick/swing-up sampai balance |
| **S1+S2** | gabungan S1 dan S2 |
| **S1-ELO** | S1 dengan estimator ELO varian baku (`EST 1`) |
| **S3-ELO** | S3 dengan estimator ELO varian baku |
| **S3@u85** | S3 dengan `UMAX` 0,85 (amplitudo pulsa PDM ikut 0,85) |
| **S3@u85-ELO** | S3 `UMAX` 0,85 dengan ELO |
| **S1@u85** | S1 dengan pulsa 0,85, tetapi saturasi perintah tetap 1,0 â†’ swing-up penuh |

PDM berarti: motor selalu diberi tegangan tetap, hanya **arahnya** yang dipilih
setiap sampel; besarnya gaya diatur oleh **fraksi waktu** di tiap arah lewat
modulator sigma-delta orde-1. Ini modulator di sisi aktuator, **bukan**
pengganti hukum kendali â€” K, estimator, dan feedforward tetap sama.

## 2. Menjalankan

```matlab
cd Matlab/alternatif-solusi-amplitudo-cart
jalankan_alternatif        % +-3 menit, MATLAB R2024b
```

Keluaran di `hasil/`: `ringkasan_alternatif.txt`, `solusi_alternatif.json`,
`metrik_per_ic.csv`, `sapuan_u0.csv`, `fig1`â€“`fig4` (.png).

## 3. Berkas

| Berkas | Isi |
|---|---|
| `jalankan_alternatif.m` | driver: 10 solusi x 9 kondisi awal, 3 sapuan, agregasi, gambar, ringkasan |
| `parameter_alternatif.m` | setelan, plant, kontroler, gain ELO, kondisi awal, daftar solusi |
| `modulator_pdm.m` | modulator sigma-delta orde-1 (state `acc`, `hold`, `amp`) |
| `plant_u0.m` | plant dengan duty breakaway diatur (ku tetap), untuk uji sensitivitas |
| `sim_kaskade_alt.m` | satu run kaskade: plant + `cermin_firmware` + modulator |
| `metrik_alt.m` | metrik satu run, ditekankan pada ayunan fase balance |

Dipakai ulang tanpa diubah: `../parameter_plant.m`, `../gain_swingup.m`,
`../syarat_handover.m`, `../bersama/*.m`, `../swingup/cermin_firmware.m`,
`../bandingkan_plant/plant_maju.m`,
`../analisis-amplitudo-cart-balance/turunan_lokal.m`,
`../lqr/hasil/desain_lqr.mat`, `../estimator/hasil/desain_elo.json`.

## 4. Hasil (median atas 9 kondisi awal, plant nominal + kondisi stik, 14 s)

| Solusi | est | handover | tHand [s] | max\|x\| [mm] | **p2p balance [mm]** | T [s] | u RMS diterapkan | u RMS diminta |
|---|---|---|---|---|---|---|---|---|
| D0 | 0 | 9/9 | 3,24 | 92,0 | **34,9** | 2,78 | 0,44 | 0,44 |
| **S1** | 0 | 9/9 | 3,24 | 92,0 | **2,1** (16x) | 1,85 | 1,00 | 0,35 |
| S2 | 0 | 9/9 | 4,14 | 91,3 | 14,0 (2,5x) | 0,28 | 0,60 | 0,60 |
| **S3** | 0 | 9/9 | 4,32 | 91,7 | **2,0** (17x) | 1,84 | 1,00 | 0,35 |
| S1+S2 | 0 | 9/9 | 4,14 | 91,3 | 13,0 (2,7x) | 0,28 | 1,00 | 0,58 |
| **S1-ELO** | 1 | 9/9 | 3,14 | 91,7 | **3,2** (11x) | 1,90 | 1,00 | 0,24 |
| **S3-ELO** | 1 | 9/9 | 3,25 | 92,0 | **2,9** (12x) | 1,98 | 1,00 | 0,23 |
| S3@u85 | 0 | **0/9** | â€“ | â€“ | â€“ | â€“ | â€“ | â€“ |
| S3@u85-ELO | 1 | **0/9** | â€“ | â€“ | â€“ | â€“ | â€“ | â€“ |
| S1@u85 | 0 | 9/9 | 3,24 | 92,0 | 4,1 (8,5x) | 2,04 | 0,85 | 0,40 |

Sapuan laju modulator (S1): 500 Hz â†’ 2,1 mm; 250 Hz â†’ 12,5 mm; 125 Hz â†’ 26,8 mm.

## 5. Sapuan duty breakaway (baseline D0, `ku` tetap, hanya Fs diskalakan)

| u0 = Fs/ku | Fs [N] | handover | p2p [mm] | T [s] |
|---|---|---|---|---|
| 0,40 | 2,269 | 9/9 | 5,0 | 2,65 |
| 0,50 | 2,836 | 9/9 | 22,3 | 1,70 |
| 0,60 | 3,404 | 9/9 | 28,7 | 2,19 |
| 0,70 | 3,971 | 9/9 | 36,4 | 2,66 |
| 0,80 | 4,538 | 9/9 | 42,3 | 3,20 |
| 0,90 | 5,105 | 9/9 | 57,5 | 4,40 |

Data lapangan (rekaman beda hingga, n = 16): median 77,4 mm, jangkauan
57,3â€“157,5 mm. Amplitudo itu baru tercapai pada u0 **di atas 0,90**.

## 6. Temuan

1. **S1 dan S3 praktis menghilangkan ayunan**, 34,9 â†’ 2,1 dan 2,0 mm, 9/9 pada
   semua kondisi awal. Usaha kendali yang *diminta* turun (u RMS 0,44 â†’ 0,35).
2. **PDM bekerja sama baiknya dengan ELO.** S1-ELO 3,2 mm dan S3-ELO 2,9 mm,
   hanya ~1,4x lebih besar daripada varian beda hingga, dan u RMS diminta malah
   paling rendah (0,23â€“0,24). Setelah PDM aktif, plant menjadi sesuai dengan
   model observer, sehingga keunggulan estimator beda hingga tidak lagi
   menentukan. Ini memperkuat kesimpulan diagnosis: estimator bukan pemicu.
3. **`UMAX` 0,85 pada PDM penuh (S3@u85) gagal 9/9 â€” tidak mencapai handover.**
   Sebabnya: pada PDM, amplitudo pulsa sekaligus batas rata-rata duty, sehingga
   swing-up kehilangan otoritas. Gaya bersih untuk breakaway turun dari
   `1,0Â·ku âˆ’ Fs = 1,71 N` menjadi `0,85Â·ku âˆ’ Fs = 0,85 N`, jadi pompa energi
   tidak mencapai jendela handover dalam 14 s. **`UMAX` 0,85 hanya boleh
   diterapkan pada fase balance**, bukan pada swing-up.
4. **S1@u85 (batas 0,85 hanya di balance) berhasil 9/9 dengan 4,1 mm.** Jadi
   menurunkan puncak duty 15 % masih menyisakan margin, tetapi amplitudonya
   dua kali lebih besar daripada pulsa penuh (4,1 vs 2,1 mm) karena
   `0,85 âˆ’ u0 = 0,15` tipis.
5. **Hipotesis "duty breakaway kit lebih kecil daripada 0,699" tidak terbukti.**
   Menurunkan u0 justru **menurunkan** amplitudo (0,40 â†’ 5,0 mm; 0,50 â†’ 22,3 mm),
   sedangkan data menunjukkan 57â€“158 mm. Arah yang benar adalah u0 **lebih
   besar**, bukan lebih kecil; jadi beda amplitudo simulasi vs data tidak dapat
   dijelaskan oleh duty breakaway yang lebih kecil.
6. **S2 memperbaiki sebagian tetapi mengubah bentuk ayunan**: 34,9 â†’ 14,0 mm,
   dari ayunan lambat 2,78 s menjadi *rattle* cepat 0,28 s, karena FF menjadi
   relai `(Fs/ku)Â·sign(vÌ‚)` yang digerakkan `vÌ‚` berderau.
7. **S1+S2 tidak lebih baik daripada S1** (13,0 mm): jangan digabung.

## 7. Catatan implementasi

Modulator dipasang di `swingup/cermin_firmware.m` **langkah (4b)**, yaitu
sesudah saturasi dan sebelum langkah (6) observer serta (6b) penyimpanan
`uPrev1`/`uPrev2`. Hook itu **tidak ada** di `swingup_core.cpp`; di firmware
asli modulator harus diletakkan di tempat yang sama, sebelum langkah (6).
Kalau diletakkan di `setMotor` (sesudah `step()` kembali), estimator beda
hingga maupun ELO akan memakai duty yang salah dan hasilnya menyesatkan.

## 8. Batasan

1. Plant memakai `parameter_plant.m` + kondisi stik. Amplitudo absolutnya lebih
   kecil daripada data; hasil sapuan [5] menunjukkan arah koreksi yang benar
   (friction lebih berat, bukan lebih ringan), sejalan dengan temuan 1
   `../bandingkan_plant/hasil/ringkasan_bandingkan.txt`.
2. Kondisi stik `plant_maju` memutuskan pada duty **sesaat**, sedangkan
   breakaway kit nyata juga bergantung riwayat gaya; model ini lebih permisif
   terhadap PDM.
3. Estimator ELO diuji hanya varian baku, bukan cepat/halus.
4. Belum diverifikasi di perangkat. Pemanasan motor, arus puncak suplai, dan
   kebisingan PDM harus diukur sebelum dipakai lama.

## 9. Status

- **Dijalankan** dengan MATLAB R2024b; `checkcode` bersih pada 6 berkas `.m`.
- **Disimulasikan**: 10 solusi x 9 kondisi awal + 3 laju x 9 + 6 u0 x 9
  = 171 run, masing-masing 14 s pada Ts = 2 ms.
- **Tidak diverifikasi di perangkat.**
