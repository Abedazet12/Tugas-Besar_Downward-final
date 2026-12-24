# OL-CL_Record-rev-timer — firmware ESP32 dengan PDM timer-ISR

Folder ini berisi firmware gabungan open-loop dan closed-loop untuk pendulum terbalik pada cart (Kit 2), beserta host MATLAB dan rekaman pengujiannya. Kontroler menjalankan swing-up berbasis energi, handover, dan LQR untuk menjaga pendulum tegak. Estimator dapat memakai beda hingga atau extended Luenberger observer (ELO). Duty motor direalisasikan sebagai PDM sigma-delta oleh ISR timer perangkat keras dengan carrier 200–8000 Hz.

Versi firmware yang tercatat pada telemetri adalah `4.2-olcl-timer`. Rekaman pada `data_video-percobaan` berasal dari versi `4.0-olcl-timer`.

## Isi folder

| Berkas atau folder | Isi |
|---|---|
| [esp32_olcl_timer/esp32_olcl_timer.ino](esp32_olcl_timer/esp32_olcl_timer.ino) | Program utama ESP32: encoder, motor, loop kendali, ISR modulator, telemetri, dan perintah serial. |
| [esp32_olcl_timer/swingup_core.cpp](esp32_olcl_timer/swingup_core.cpp), [swingup_core.h](esp32_olcl_timer/swingup_core.h) | Hukum kendali, estimator, handover, feedforward, dan bail-out. |
| [esp32_olcl_timer/elo_baku.h](esp32_olcl_timer/elo_baku.h), [elo_cepat.h](esp32_olcl_timer/elo_cepat.h), [elo_halus.h](esp32_olcl_timer/elo_halus.h) | Gain tiga varian observer ELO. |
| [olcl_host.m](olcl_host.m) | Host MATLAB untuk uji open-loop, closed-loop, plotting, dan penyimpanan rekaman. |
| `data_kit2/` | Delapan run pengujian Kit 2, masing-masing dalam berkas `.mat`, `.csv`, dan `.meta.txt`. |
| `data_kit3/` | Delapan run pengujian Kit 3, termasuk run bail-out dan gangguan. |
| `data_disturbance-bail/` | Satu run gangguan dan pemulihan dengan EST 3, `FFGAIN` 1,20, serta bail-out aktif. |
| `data_video-percobaan/` | Dua rekaman pendek dari pengujian awal untuk keperluan video: balance saja dan swing-up. |

Total ada 19 run pada empat folder data. Setiap run memiliki rekaman `.mat` (struktur `R`), tabel `.csv`, dan log `.meta.txt` berisi konfigurasi efektif serta komunikasi serial. `olcl_host('save', R, tag)` tetap menulis ke folder `data/` dan membuatnya bila belum ada. Folder `data_*` di atas adalah kumpulan yang sudah dikelompokkan, bukan tujuan penyimpanan otomatis.

## Build dan upload

Sketch target ESP32 Dev Module dengan Arduino-ESP32 core 2.0.15. Dari akar repositori:

```powershell
arduino-cli compile --fqbn esp32:esp32:esp32 "Program-(Code)/OL-CL_Record-rev-timer/esp32_olcl_timer"
arduino-cli upload --fqbn esp32:esp32:esp32 -p COM5 "Program-(Code)/OL-CL_Record-rev-timer/esp32_olcl_timer"
```

Folder sketch sudah memiliki nama yang sama dengan berkas `.ino`, termasuk `swingup_core.*` dan tiga header ELO. Komentar di bagian atas `esp32_olcl_timer.ino` masih memuat deskripsi basis non-timer; implementasi yang ada di folder ini menggunakan modulator timer.

## Menjalankan host MATLAB

Buka MATLAB dari akar repositori, lalu contoh urutan berikut. Ganti `COM5` dengan port serial perangkat dan sesuaikan `struct` opsi dengan pengujian yang diinginkan.

```matlab
cd("Program-(Code)/OL-CL_Record-rev-timer")

olcl_host('open', 'COM5');
olcl_host('status');
olcl_host('zero');                 % cart di tengah, pendulum menggantung

R = olcl_host('arm', 15, struct('clmode',0,'pdm',2,'fpdm',2000,'est',0));
olcl_host('plot', R);
olcl_host('save', R, 'uji');       % ditulis ke data/
olcl_host('close');
```

`olcl_host('zero')` harus dilakukan dengan cart di tengah rel dan pendulum menggantung. `arm` memeriksa bahwa referensi encoder sudah valid sebelum menjalankan kendali. Host juga menyediakan `olcl_host('selftest')` untuk menguji parser tanpa perangkat keras. Deskripsi lengkap opsi, nama aksi, dan isi struktur `R` ada pada komentar header `olcl_host.m`.

## Perintah dan pilihan utama

| Kebutuhan | Perintah firmware | Aksi host |
|---|---|---|
| Mode PDM | `PDMMODE 0\|1\|2`: PWM, PDM hanya saat balance, atau PDM pada semua mode | `olcl_host('pdm', n)` |
| Frekuensi PDM | `FPDM <Hz>` untuk carrier 200–8000 Hz | `olcl_host('fpdm', Hz)` |
| Titik masuk closed-loop | `CLMODE 0` untuk kick → swing-up → balance; `CLMODE 1` untuk balance saja | `olcl_host('clmode', n)` |
| Syarat handover tambahan | `TRIG 1` membatasi handover ke cart dalam ±30 mm dan \|kecepatan\| ≤ 0,15 m/s | `olcl_host('trig', 0\|1)` |
| Estimator | `EST 0` beda hingga, `EST 1` ELO, `EST 3` ELO dengan duty PDM yang terealisasi | `olcl_host('est', n)` |
| Varian observer | `ELO 0\|1\|2`: baku, cepat, halus | `olcl_host('elo', n)` |
| Feedforward gesek | `SET FFGAIN <nilai>` | `olcl_host('set', 'ffgain', nilai)` |
| Bail-out | `BAIL 1` melepas pendulum lalu mencoba swing-up kembali saat prediksi cart akan keluar batas | `olcl_host('bail', 0\|1)` |
| Uji open-loop | `REL`, `STEP`, `FORCE`, `MOVEX` | `olcl_host('rel', ...)`, `step`, `force`, `movex` |

Konfigurasi efektif selalu dicatat di `.meta.txt`; nilai di dalam log adalah yang dipakai saat run, bukan sekadar nilai bawaan skrip. Ambang bail-out, penguatan feedforward, dan parameter singkat lain dapat diatur lewat `SET` dan disimpan ke flash dengan `SAVE`.

## Format telemetri closed-loop

Kolom CSV: `t_s, xm_m, phim_rad, x_m, phi_rad, xdot_mps, phidot_radps, u_duty, u_mean, dE_J, mode, flags`. Kolom dengan akhiran `m` adalah pengukuran encoder; kolom tanpa akhiran tersebut adalah state estimasi. `u_duty` adalah duty yang diterapkan dan pada PDM bernilai ±`UMAX`, sedangkan `u_mean` adalah rata-ratanya.

Nilai `mode` adalah 0 untuk diam, 1 untuk kick, 2 untuk swing-up, dan 3 untuk balance. `flags` adalah bitfield status telemetri; bit 0x02 menandai bail-out pernah terjadi dan bit 0x04 menandai bail-out pada sampel tersebut. Rekaman `data_video-percobaan` berdurasi sangat pendek (balance 1,6 s dan swing-up 0,05 s) karena dipilih sebagai potongan demonstrasi, bukan data evaluasi jangka panjang. Rekaman utama lainnya berdurasi sekitar 30 s.

## Keselamatan dan status

Firmware ini bersifat eksperimen dan bukan sistem keselamatan bersertifikat. PDM dapat mengalirkan arus motor bolak-balik penuh; perhatikan suhu motor, suplai daya, dan batas rel. Sediakan saklar daya fisik, verifikasi pemetaan pin dan polaritas motor–encoder, mulai dari tengah rel, dan periksa ulang `status` sebelum `arm`.

Log dengan `fw=4.2-olcl-timer` pada `data_kit2`, `data_kit3`, dan `data_disturbance-bail` mendokumentasikan pemakaian fitur-fitur di atas di perangkat. Konfigurasi aktual tiap run, termasuk estimator, `FFGAIN`, bail-out, gangguan, dan variasi mode, tercantum di berkas `.meta.txt` masing-masing. Beberapa run berakhir lebih awal atau mengalami pemulihan; baca seluruh log sebelum mengambil kesimpulan tentang keberhasilan suatu konfigurasi.
