# Simulasi: PDM carrier tinggi x model gesek dua suku

Studi simulasi untuk tiga pertanyaan sekaligus:

1. Apakah plant dengan **gesek dua suku** (Fs di dekat nol, Fk saat meluncur,
   plus kondisi stik) mengubah kesimpulan PWM vs PDM?
2. Apakah menaikkan **carrier PDM** dari 500 Hz ke 2/5 kHz menolong?
3. Apakah **PDM penuh** masih perlu, atau cukup pada fase balance?

Ketiga faktor itu bisa dipilih lewat `parameter_gesek.m` (skenario), sehingga
perbandingannya setara satu variabel pada satu waktu.

## 1. Status

- **Disimulasikan** di MATLAB R2024b: 11 skenario x 9 kondisi awal, semua
  selesai (`checkcode` bersih, keluaran di `hasil/`).
- **Belum** diuji di perangkat. Perubahan firmware/host yang mengikuti studi ini
  (parameter gesek bisa disetel dari host, PDM carrier tinggi) belum dibuat.

## 2. Struktur

| berkas | isi |
|---|---|
| `parameter_gesek.m` | setelan, plant nominal, tiga tingkat gesek, 11 skenario, 9 IC |
| `sim_kaskade_gesek.m` | satu run: kendali 500 Hz + modulator K kali per periode |
| `metrik_gesek.m` | metrik standar (`metrik_alt`) + p2p geser median, dtPulsa, ripV |
| `jalankan_gesek.m` | loop skenario, tabel, 2 gambar, `hasil/` |

```matlab
cd('Matlab/simulasi-pdm-gesek')
jalankan_gesek
```

Prasyarat: `Matlab/parameter_plant.m`, `gain_swingup.m`, `syarat_handover.m`,
`lqr/hasil/desain_lqr.mat`, `estimator/hasil/desain_elo.json` (semua sudah ada),
plus `bandingkan_plant/plant_maju.m`, `swingup/cermin_firmware.m`,
`alternatif-solusi-amplitudo-cart/modulator_pdm.m` yang dipakai ulang.

## 3. Model gesek: tiga tingkat yang bisa dipilih

Tidak ada plant baru yang ditulis: `Matlab/bandingkan_plant/plant_maju.m` sudah
punya kondisi stik dan faktor Stribeck. Yang ditambahkan hanya satu hal kecil:
`Matlab/bersama/plant_deriv.m` (model di dalam kontroler/estimator) sekarang
menerima `P.vst` opsional dengan rumus yang sama, supaya model kontroler bisa
dipilih satu atau dua suku. Tanpa `P.vst`, hasilnya identik dengan sebelumnya.

| tingkat | rumus gaya gesek cart | kondisi stik |
|---|---|---|
| `satu` | `Fk*tanh(v/vs)` | tidak |
| `satuS` | `Fk*tanh(v/vs)` | ya (plant `oldS`) |
| `dua` | `(Fk + (Fs-Fk)*exp(-(v/vst)^2))*tanh(v/vs)` | ya |

- **`dua`** inilah "dua suku": suku `Fs` dominan di dekat `v = 0` dan meluruh
  selebar `vst`, suku `Fk` dominan saat meluncur. Bentuknya **turun** terhadap
  kecepatan (statik > kinetik), yaitu asal stick-slip.
- Kondisi stik menahan cart bila `|ku*u| <= Fs` **dan** cart diam; itu yang
  memberi breakaway nyata, karena fungsi tanh saja tidak bisa "menahan".
- `vst = 5 mm/s` adalah **parameter yang belum diidentifikasi** (satu tempat:
  `A.vst`). Ia harus dicari dari uji creep di bangku, bukan dari tebakan.

Tingkat `satuS` dipakai sebagai jangkar: ia plant yang menghasilkan D0 =
34,92 mm pada studi `alternatif-solusi-amplitudo-cart`, jadi studinya bisa
divalidasi.

## 4. Carrier PDM: bagaimana disimulasikan

`cermin_firmware` hanya dipanggil sekali per periode kendali, jadi modulator
dipindahkan ke **hook (4b)**: satu fungsi yang menghitung **seluruh pulsa satu
periode kendali** pada salinan state modulator, lalu

- plant dimajukan `K = fpdm*Ts` kali dengan tiap pulsa (`Ts/K` per pulsa),
- estimator menerima **rata-rata pulsa satu periode**.

Rata-rata itu penting: ia adalah dorongan bersih yang benar-benar diterima
plant. Pada `K = 1` (carrier = laju kendali) rata-rata itu **sama persis dengan
pulsa tunggal**, jadi perilakunya identik dengan firmware sekarang; pada
`K = 4` (2 kHz) atau `K = 10` (5 kHz) model 2 ms memang tidak dapat dan tidak
perlu mengikuti pulsa 0,2 ms.

`uMax` tetap **1,0** (sesuai permintaan); amplitudo pulsa = `uMax`.

## 5. Hasil (median 9 kondisi awal)

| skenario | gesek | model | carrier | ok | tHand | p2p | p2pMed | uCmd | dtPulsa | ripV |
|---|---|---|---|---|---|---|---|---|---|---|
| PWM-satuS | satu+stik | satu | - | 9/9 | 3,24 s | **34,17 mm** | 15,71 | 0,441 | 2,0 ms | 31,4 mm/s |
| PWM-dua | dua | satu | - | 9/9 | 3,16 | **30,96** | 16,17 | 0,445 | 2,0 | 31,4 |
| PWM-duaM | dua | dua | - | 9/9 | 3,21 | 30,71 | 15,88 | 0,446 | 2,0 | 31,4 |
| BAL-500 | dua | satu | 500 Hz | 9/9 | 3,16 | **2,25** | 1,42 | 0,339 | 2,0 | 31,4 |
| FULL-500 | dua | satu | 500 Hz | 9/9 | 4,14 | 2,08 | 1,42 | 0,348 | 2,0 | 31,4 |
| BAL-2k | dua | satu | 2 kHz | 9/9 | 3,24 | **1,13** | 0,42 | 0,424 | 0,5 | 7,9 |
| FULL-2k | dua | satu | 2 kHz | 9/9 | 3,28 | 1,33 | 0,42 | 0,413 | 0,5 | 7,9 |
| BAL-5k | dua | satu | 5 kHz | 9/9 | 3,16 | **0,71** | 0,33 | 0,434 | 0,2 | 3,1 |
| FULL-5k | dua | satu | 5 kHz | 9/9 | 3,24 | 0,63 | 0,33 | 0,442 | 0,2 | 3,1 |
| FULL-2kM | dua | dua | 2 kHz | 9/9 | 3,24 | 1,25 | 0,42 | 0,436 | 0,5 | 7,9 |
| BAL-2kM | dua | dua | 2 kHz | 9/9 | 3,17 | 1,17 | 0,38 | 0,435 | 0,5 | 7,9 |

`p2p` = jangkauan xm pada jendela balance; `p2pMed` = median p2p geser 1 s
(ukuran yang tidak dikuasai satu lonjakan); `ripV` = ripple kecepatan cart yang
ditimbulkan pulsa, `B3*uMax*Ts/K`.

### Temuan

1. **Validasi:** `PWM-satuS` memberi 34,17 mm, dalam 2 % dari D0 = 34,92 mm pada
   studi sebelumnya. Rantai simulasi (plant + cermin firmware) konsisten;
   selisih 2 % berasal dari urutan pembulatan rumus feedforward yang sekarang
   difaktorkan (`ffGain*ffric(v)/ku`), dan pada sistem stick-slip selisih sekecil
   itu memang bisa menggeser keputusan trigger.
2. **Gesek dua suku tidak menjelaskan amplitudo kit.** PWM: 34,17 -> 30,96 mm
   (-9 %). Jauh dari 103 mm di perangkat, jadi penyebab utamanya bukan bentuk
   kurva gesek. Kandidat yang tersisa: dinamika aktuator (arus, drop L298N,
   back-EMF) yang tidak dimodelkan di plant mana pun.
3. **PDM balance saja sudah cukup.** Pada 500 Hz: 2,25 mm (balance) vs 2,08 mm
   (penuh) - selisih 8 %, sementara PDM penuh justru **menunda handover**
   (4,14 s vs 3,16 s). Pada carrier tinggi keduanya praktis sama.
4. **Menaikkan carrier menolong lagi, 3x:** 2,25 (500 Hz) -> 1,13 (2 kHz) ->
   0,71 mm (5 kHz), dengan ripple kecepatan turun 10x (31,4 -> 3,1 mm/s).
   Jadi masalah "PDM terlalu kasar" memang nyata dan larut di carrier tinggi.
5. **Usaha kendali turun lalu kembali normal:** `uCmd` 0,339 (500 Hz) -> 0,434
   (5 kHz), mendekati nilai PWM 0,441. Pada 500 Hz loop harus meminta duty jauh
   lebih kecil karena pulsanya sudah memberi eksitasi besar.
6. **Model kontroler dua suku setara**, bukan lebih buruk: 1,25 vs 1,33 mm
   (penuh 2 kHz) dan 1,17 vs 1,13 mm (balance 2 kHz). Angka "lebih buruk" pada
   versi pertama README ini adalah artefak: waktu itu feedforward masih memakai
   gesek satu suku sehingga model dan kompensasi tidak sinkron. Setelah
   `cermin_firmware.m` memakai `ffric_cart()` yang sama dengan firmware, kedua
   varian model menjadi setara.

## 6. Keterbatasan

- **Simulasi saja.** Angka di atas bukan hasil kit; hardware masih 38,6 mm (PDM)
  dan 103,7 mm (PWM).
- `vst` belum diidentifikasi; hasil pada kolom `dua` sensitif terhadapnya.
- Plant tidak memuat dinamika aktuator (arus, induktansi, drop L298N, back-EMF).
  Itu kandidat utama sisa selisih 19x antara simulasi PDM dan kit.
- `est = 0` (beda hingga) di semua skenario, sesuai bawaan firmware. ELO bisa
  diaktifkan dengan mengubah `sk.est` di `parameter_gesek.m`.
- Sembilan kondisi awal yang sama dengan studi sebelumnya; sebaran run-ke-run
  tidak dapat diukur dari simulasi deterministik.

## 7. Langkah berikutnya (belum dikerjakan)

1. Firmware + host: `SET fk|fs|vs2|vs` (dan persistensi `savePrefs`) supaya
   parameter gesek bisa disetel tanpa kompilasi ulang; model gesek dua suku di
   `deriv()` dan di feedforward.
2. Firmware: modulator di timer pada 2-5 kHz, dengan pilihan **PDM balance saja**
   (gerbang `mode == 3`) dan **PDM penuh**, serta amplitudo pulsa terpisah dari
   `UMAX`.
3. Setelah parameter gesek diidentifikasi (uji JOG/coast + creep), ulangi studi
   ini dengan `vst` dan `Fs` hasil ukur, lalu bandingkan dengan kit.
