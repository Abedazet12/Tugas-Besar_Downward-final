# analisis-amplitudo-cart-balance — sebab ayunan cart di fase balance

Fase balance kit ini (LQR menjaga pendulum di tegak) stabil: pendulum tetap
dalam +-2 derajat selama 13-17 s di semua rekaman. Yang tidak stabil adalah
posisi cart: cart berayun periodik dengan jangkauan **57-201 mm** dan periode
**1,9-5,7 s** tanpa mereda. Folder ini mencari sebabnya.

Pertanyaan yang dijawab: ayunan itu karena

- (a) estimator salah mengestimasi karena modelnya tidak memuat gesek statik,
- (b) estimator kurang cepat, atau
- (c) duty kendali tidak mengikutsertakan gesek statik sehingga perlu waktu
  agar duty melewati duty breakaway?

**Jawaban: (c) adalah sebab utamanya.** (a) dan (b) benar sebagai efek orde
dua, bukan pemicu. Rinciannya di `hasil/ringkasan_analisis.txt` bagian
JAWABAN, dan angkanya dihasilkan ulang setiap kali skrip dijalankan.

## 1. Menjalankan

```matlab
cd Matlab/analisis-amplitudo-cart-balance
jalankan_analisis          % +-3 menit, MATLAB R2024b
```

Semua keluaran ditulis ke `hasil/`. Skrip menambahkan sendiri folder
`Matlab/`, `Matlab/bersama/`, `Matlab/swingup/`, dan
`Matlab/bandingkan_plant/` ke path; tidak ada angka plant yang ditulis ulang
di sini (semua dari `../parameter_plant.m`, `../gain_swingup.m`,
`../syarat_handover.m`).

## 2. Data yang dianalisis

| Folder | Berkas | Estimator | Catatan |
|---|---|---|---|
| `data/` | 16 | beda hingga (`EST 0`) | 2 kit x 2 setelan trigger x 2 setelan VISC x 2 ulangan |
| `mungkin_data_elo/` | 2 | **ELO** (`EST 1`) | `fw_cart0_vis0`, `fw_cart0_vis1` |
| `mungkin_data_elo/` | 2 | beda hingga | **kembar** (isi identik dengan `data/fw_k2_c0v0.mat` dan `fw_k2_c0v1.mat`) |

Jadi dari empat berkas di `mungkin_data_elo/`, hanya dua yang benar-benar
rekaman ELO; dua lainnya salinan berkas `data/`. Hal ini terdeteksi otomatis
(`muat_log` + pemeriksaan berkas kembar) dan dilaporkan di ringkasan.

Estimator dikenali dari data, bukan dari nama berkas: estimator beda hingga
menyalin posisi terukur ke state estimasi (`zh(1) = yx`), sehingga
`xhat == xm` persis sampai pembulatan float32; pada rekaman ELO `xhat`
bergeser dari `xm` sampai 1,3 mm. Margin pemisahnya > 1000x.

## 3. Berkas

| Berkas | Isi |
|---|---|
| `jalankan_analisis.m` | driver: metrik, verifikasi, simulasi, estimator, gambar, ringkasan |
| `parameter_analisis.m` | setelan olah data + angka kontroler firmware + daftar berkas |
| `muat_log.m` | muat satu rekaman, kenali estimator, tandai awal fase balance |
| `turunan_lokal.m` | nilai/turunan 1/turunan 2 dengan regresi polinomial lokal (tanpa toolbox) |
| `metrik_balance.m` | jangkauan, periode, duty, bagian waktu di daerah mati, cart diam |
| `rekonstruksi_duty.m` | susun ulang duty dari state estimasi terekam (verifikasi K, ffGain, VISC) |
| `analisis_estimator.m` | galat, dither, tunda, dan bias kecepatan estimator |
| `sim_balance.m` | simulasi lingkar tertutup fase balance (plant + `cermin_firmware`) |

Berkas yang **dipakai ulang, tidak diubah**: `../parameter_plant.m`,
`../gain_swingup.m`, `../syarat_handover.m`, `../bersama/*.m`,
`../swingup/cermin_firmware.m`, `../bandingkan_plant/plant_maju.m`.

## 4. Metode dan hasil pokok

### 4.1 Hukum duty terverifikasi dari data

Dengan K dan `VISC` dari firmware, duty yang direkam dapat disusun ulang dari
state estimasi yang direkam dengan residu **< 7e-7** (pembulatan float32) pada
seluruh 16 rekaman beda hingga. Artinya angka K = [-8,3333  13,5843  -5,2360
1,8313], `ffGain = 1,0`, dan setelan `VISC` yang dipakai analisis ini
terverifikasi, bukan diasumsikan.

Pada rekaman ELO residunya 0,36. Sebabnya ada di firmware:
`swingup_core.cpp` menimpa `zh` dengan hasil observer (langkah 6) **sebelum**
telemetri diisi, sehingga telemetri ELO menyimpan state sesudah langkah,
bukan state yang dipakai menghitung duty. Ini bukan kesalahan analisis dan
tidak mempengaruhi kesimpulan (selisihnya satu periode 2 ms).

### 4.2 Model linear meramalkan cart berhenti

Kutub lingkar tertutup: -39,95, -12,0, -3,202 +- 1,608i. Semua Re < 0, zeta
terkecil 0,894, waktu redam 4/|Re| = 1,25 s. Model linear (tanpa gesek statik,
tanpa saturasi) tidak mungkin menghasilkan ayunan tunak 57-201 mm selama
13-17 s. Jadi ayunan itu berasal dari tak-linearitas, bukan dari dinamika
linear.

### 4.3 Daerah mati gesek statik menguasai fase balance

`u0 = Fs/ku = 0,699` duty (breakaway), sedangkan `Fk/ku = 0,394` duty (gesek
kinetik). Feedforward gesek firmware hanya memakai `Fk/ku`, jadi defisitnya
**0,305 duty = 1,73 N**, dan LQR tidak punya aksi integral untuk menutupnya.

Dengan duty dirata-ratakan 210 ms (dither 500 Hz tidak dapat memindahkan cart
karena amplitudonya < 3 um, jadi nilai rata-rata inilah gaya bersih yang
bekerja):

- rekaman beda hingga: **91-98%** waktu balance duty rata-rata masih di bawah
  `u0`, artinya cart tidak dapat bergerak;
- rekaman ELO: 36-39% (ayunannya memang jauh lebih besar, lihat 4.5).

Gerak cart terkumpul di sisa waktunya sebagai loncatan luncur. Pada
`hasil/fig2_siklus_duty.png` terlihat cart berhenti 0,7 s pada x = -48 mm
sambil duty dither, sementara phi turun ke -2,8 derajat; begitu duty rata-rata
melewati `u0`, cart meluncur dan menangkap pendulum.

### 4.4 Simulasi: gesek statik adalah syarat perlu

Simulasi lingkar tertutup 25 s (metrik 10 s terakhir), keadaan awal
x = 20 mm, phi = 0,57 deg, diam:

| varian plant | p2p [mm] | T [s] |
|---|---|---|
| model nominal (tanpa stik) | 0,4 | - |
| nominal + kondisi stik | 38,3 | 3,37 |
| tanpa gesek cart sama sekali | 20,1 | 0,26 |
| stik + feedforward Fs/ku (ffGain 1,775) | 14,0 | 0,28 |
| stik + estimator ELO baku | 33,8 | 1,18 |

Simulasi "nominal" sudah memuat kuantisasi encoder, estimator beda hingga,
dan seluruh deraunya; hasilnya cart berhenti (0,4 mm). Menambahkan kondisi
stik pada parameter yang **sama** memunculkan ayunan tunak dengan periode
3,37 s, di dalam rentang data. Jadi yang menentukan adalah **struktur** model
gesek, bukan nilai parameternya.

### 4.5 Estimator: efek, bukan pemicu

- Estimator beda hingga hanya memakai model untuk maju 2 langkah (4 ms).
  Batas atas galat yang dapat ditimbulkannya `B3 * 2*Ts * |u| = 0,063 m/s`
  pada duty 1; terukur sebagai derau pita tinggi 0,011 m/s, yaitu 0,058 duty
  lewat K3 — jauh di bawah defisit 0,305 duty.
- Tunda terukur: beda hingga **0,5 ms**, ELO -0,5 ms; pada 0,289 Hz itu hanya
  1 derajat fase. Estimator beda hingga memang tidak berlag fase.
- Dither terbesar datang dari derau `phidot` (0,39 duty), tetapi rata-rata nol
  pada daerah mati yang simetris: ia hanya dither, tidak menggeser titik kerja.
- Satu-satunya perbedaan sistematis: rekaman ELO punya p2p 193-201 mm terhadap
  median 75 mm pada rekaman beda hingga, dengan dither jauh lebih kecil
  (0,087 vs 0,39 duty) dan bagian waktu di daerah mati jauh lebih kecil
  (36-39% vs 91-98%). Arahnya konsisten dengan "dither yang lebih kecil ->
  cart lebih mudah tertahan -> loncatan luncur lebih jauh", tetapi hanya ada
  2 rekaman ELO dan tidak ada rekaman ulang dengan kondisi awal sama, jadi ini
  hipotesis, bukan hasil terkendali.

## 5. Batasan

1. **Amplitudo simulasi berstik (38 mm) lebih kecil daripada data (57-201 mm).**
   Penyebabnya keterbatasan parameter yang sudah tercatat di
   `../bandingkan_plant/hasil/ringkasan_bandingkan.txt` temuan 1: parameter
   `parameter_plant.m` (ku 5,67; Fk 2,24) lebih ringan daripada kit sebenarnya
   (fit rev3.0: ku 6,95/14,07; Fk 5,26/10,12). Rasio Fs/ku hampir sama
   (0,70 vs 0,72-0,76), jadi perbandingan **struktur** sah, tetapi amplitudo
   mutlak tidak dapat dicocokkan tanpa parameter baru.
2. Hanya 2 rekaman ELO, dan tidak ada pengulangan dengan kondisi awal sama.
3. Duty terekam adalah 1 dari tiap 5 sampel kendali (`TDEC 5`), sehingga dither
   500 Hz tidak dapat dipisahkan dari rata-rata 10 ms. Identifikasi gesek loop
   terbuka dari duty terekam **tidak** dilakukan karena alasan ini.
4. Tidak ada ground truth state di perangkat. Galat estimator diukur terhadap
   acuan olahan data yang galatnya sendiri dikalibrasi lewat simulasi
   (kolom `e_ref`).

## 6. Status

- **Dijalankan** dengan MATLAB R2024b (tanpa toolbox tambahan) dan
  `checkcode` bersih.
- **Numerik**: semua angka di `hasil/ringkasan_analisis.txt` dihasilkan skrip,
  bukan perkiraan.
- **Disimulasikan**: lima varian plant, satu keadaan awal, 25 s.
- **Tidak diverifikasi di perangkat**: tidak ada percobaan baru; seluruh
  analisis memakai rekaman yang sudah ada.
