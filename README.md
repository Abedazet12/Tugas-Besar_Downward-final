# Pendulum Terbalik pada Cart — Tugas Besar EL4031

Repositori ini menghimpun model, desain kendali, implementasi, dan data pengujian untuk sistem pendulum terbalik pada cart (Kit 2). Kontroler mengayunkan pendulum dari posisi menggantung, mengambil alih kendali saat pendulum mendekati posisi tegak, lalu menjaga keseimbangannya dengan LQR. Implementasi perangkat keras memakai ESP32, encoder kuadratur, motor DC, dan driver L298N.

Isi repositori mencakup pekerjaan yang sudah dijalankan, termasuk simulasi, rekaman telemetri, data identifikasi plant, dan dokumen kerja. Folder ini bukan laporan akhir.

## Isi folder

| Lokasi | Isi |
|---|---|
| [Matlab/](Matlab/) | Parameter plant, model nonlinier, linearisasi, desain LQR, swing-up, estimator, verifikasi, dan analisis ketidakpastian. |
| [Program-(Code)/](Program-%28Code%29/) | Firmware ESP32, host MATLAB, perkakas pengukuran, serta beberapa versi firmware dan rekaman percobaan. Implementasi kendali utama ada di folder `Swing-Up-Kit-Pendulum`. |
| [Paper-&-References/](Paper-%26-References/) | PDF rujukan tentang pemodelan, LQR, dan swing-up pendulum. |
| [Daftar_Pekerjaan_Tersisa.md](Daftar_Pekerjaan_Tersisa.md) | Catatan status pekerjaan dan daftar hal yang belum diselesaikan. |
| `*.docx` dan `Rules-Tugas-Besar.pdf` | Dokumen kerja untuk penurunan model, identifikasi, desain, protokol pengukuran, dan ketentuan tugas. |
| [Session Summary/](Session%20Summary/) | Catatan serah terima singkat dari analisis sebelumnya. |
| `workspace-old-implementation/`, `workspace-old-v3/` | Salinan implementasi dan hasil lama. Keduanya dipertahankan sebagai arsip, bukan acuan utama. |

Dokumen kerja yang menjadi titik awal untuk memahami rancangan:

- [Penurunan_Model_Inverted_Pendulum_Cart_rev.docx](Penurunan_Model_Inverted_Pendulum_Cart_rev.docx)
- [Desain_Kontroler_LQR_dan_Syarat_Handover.docx](Desain_Kontroler_LQR_dan_Syarat_Handover.docx)
- [Desain_Swing-Up_dan_Estimator.docx](Desain_Swing-Up_dan_Estimator.docx)
- [Metode_dan_Strategi_Kontrol_Swing-Up_Inverted_Pendulum.docx](Metode_dan_Strategi_Kontrol_Swing-Up_Inverted_Pendulum.docx)
- [Analisis_Parameter_Model_Pendulum_old-v1.docx](Analisis_Parameter_Model_Pendulum_old-v1.docx)
- [Protokol_Pengukuran_dan_Percobaan_Parameter_Model_Pendulum_rev3.0_amandemen.docx](Protokol_Pengukuran_dan_Percobaan_Parameter_Model_Pendulum_rev3.0_amandemen.docx)

## Menjalankan simulasi dan desain

Skrip MATLAB dikembangkan dan dijalankan dengan MATLAB R2024b. Setiap folder desain menambahkan sendiri dependensi yang diperlukan ke path. Sebagai contoh, dari folder akar repositori:

```matlab
cd Matlab/lqr
desain_lqr
cd ../swingup
simulasi_swingup
```

`desain_lqr` menghasilkan `lqr/hasil/desain_lqr.mat` yang dipakai beberapa skrip berikutnya. Urutan lengkap, perkiraan waktu, dan penjelasan isi tiap folder ada di [Matlab/README.md](Matlab/README.md). Hasil simulasi dan gambar sudah tersimpan di masing-masing subfolder `hasil/`, sehingga hasil yang ada dapat diperiksa sebelum skrip dijalankan ulang.

## Menjalankan firmware

Firmware kendali utama ada di `Program-(Code)/Swing-Up-Kit-Pendulum/esp32_swingup`. Kode ini dibangun dengan core Arduino-ESP32 2.0.15. Contoh kompilasi dan unggah melalui `arduino-cli`:

```powershell
arduino-cli compile --fqbn esp32:esp32:esp32 "Program-(Code)/Swing-Up-Kit-Pendulum/esp32_swingup"
arduino-cli upload --fqbn esp32:esp32:esp32 -p COM5 "Program-(Code)/Swing-Up-Kit-Pendulum/esp32_swingup"
```

Contoh penggunaan host MATLAB, dengan port serial sesuai perangkat:

```matlab
cd('Program-(Code)/Swing-Up-Kit-Pendulum')
sw_fw_host('open','COM5')
sw_fw_host('cmd','ZERO')
R = sw_fw_host('arm', 12, struct('trigCart',false,'visc',true));
sw_fw_host('close')
```

`ZERO` dilakukan saat cart berada di tengah rel dan pendulum menggantung. Pin, skala encoder, arah motor, protokol serial, parameter keselamatan, dan prosedur pengujian dijelaskan di [README firmware](Program-%28Code%29/Swing-Up-Kit-Pendulum/README.md). Baca bagian tersebut dan periksa polaritas serta mekanik sebelum memberi daya pada motor. Firmware bukan sistem keselamatan bersertifikat, jadi sediakan cara memutus daya motor secara fisik.

Firmware [Swing-Up-Kit-Pendulum_PDM](Program-%28Code%29/Swing-Up-Kit-Pendulum_PDM/README.md) merupakan varian eksperimen yang mengganti PWM dengan modulator sigma-delta. Varian ini belum diuji pada perangkat keras. Folder [Pengukuran-Kit-Pendulum](Program-%28Code%29/Pengukuran-Kit-Pendulum/README.md) dan [Pengukuran-Kit-Pendulum_nominal-kontroler](Program-%28Code%29/Pengukuran-Kit-Pendulum_nominal-kontroler/README.md) berisi perkakas pengukuran plant. Beberapa folder lain menyimpan versi lama atau potret percobaan; periksa README masing-masing sebelum memakainya.

## Hasil dan batasan

- **Simulasi kaskade.** [Ringkasan simulasi swing-up](Matlab/swingup/hasil/simulasi_swingup.txt) mencatat 36/36 run mencapai handover dan tertangkap, yaitu 9 kondisi awal untuk masing-masing dari empat konfigurasi estimator. Simulasi memakai model `old-v1`, estimator beda hingga atau ELO, dengan periode kendali 2 ms. Ekskursi cart maksimum pada kelompok beda hingga mencapai 91,8 mm.
- **Rekaman hardware.** Folder [data firmware](Program-%28Code%29/Swing-Up-Kit-Pendulum/data/) berisi 16 rekaman `fw_k*.mat` dari dua kit, dua setelan trigger, dua setelan feedforward viskos, dan dua ulangan dengan estimator beda hingga. [Catatan pekerjaan](Daftar_Pekerjaan_Tersisa.md) mencatat 16/16 run mencapai mode balance. Rekaman mentahnya tersedia untuk dianalisis ulang.
- **Ayunan cart saat balance.** [Analisis amplitudo cart](Matlab/analisis-amplitudo-cart-balance/README.md) menemukan bahwa pendulum dapat tetap tegak sementara cart berayun dengan jangkauan 57–201 mm. Penyebab utamanya daerah mati gesekan statik. Simulasi PDM di [alternatif-solusi-amplitudo-cart](Matlab/alternatif-solusi-amplitudo-cart/README.md) menurunkan ayunan puncak-ke-puncak dari 34,9 mm menjadi 2,0 mm, tetapi hasil itu belum diverifikasi di perangkat keras.
- **Parameter plant.** Versi awal desain memakai parameter `old-v1`. [Matlab/robust_2kit/README.md](Matlab/robust_2kit/README.md) berisi evaluasi ulang dengan hasil fit kit 2 dan kit 3. Folder ini juga mencatat perbedaan antara prediksi model hasil fit dan perilaku yang terekam di perangkat.

Pengujian hardware dengan estimator ELO, gangguan saat closed-loop, laporan IEEE akhir, slide, dan video belum selesai menurut [Daftar_Pekerjaan_Tersisa.md](Daftar_Pekerjaan_Tersisa.md) per 8 Desember 2026. Daftar tersebut adalah catatan kerja dan tidak menggantikan evaluasi terhadap data terbaru.

Tidak ada lisensi eksplisit yang disertakan dalam repositori. Kode, dokumen, dan data tetap milik penulisnya masing-masing.
