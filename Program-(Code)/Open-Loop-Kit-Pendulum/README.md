# Open-Loop Kit Pendulum — firmware ESP32 dan host MATLAB

Percobaan **open-loop** (tanpa umpan balik state) untuk kit 2 cart–pendulum:
pelepasan dari tegak, step duty pendek, dan forcing periodik. Tujuannya
mengukur plant dan membuktikan sifat dasarnya, **bukan** menstabilkan pendulum
— stabilisasi dan swing-up hanya bisa closed-loop.

| Berkas | Isi |
|---|---|
| `esp32_openloop/esp32_openloop.ino` | Firmware: encoder x4, PWM, tiga profil uji, perekaman 500 Hz, kirim CSV |
| `ol_host.m` | Host MATLAB: buka port, jalankan uji, plot, simpan `.mat`/`.csv`/meta |
| `ol_analisis.m` | Metrik: fit pole `REL`, percepatan awal `STEP`, pertumbuhan `FORCE` |
| `data/` | Keluaran rekaman (dibuat otomatis oleh host) |

## 1. Tiga uji dan tujuannya

| Uji | Perintah | Input | Yang dibuktikan / diukur |
|---|---|---|---|
| `REL` | `REL <detik> [countdown]` | u = 0 | Ketidakstabilan tegak; pole +7,72 rad/s; waktu ganda 90 ms |
| `STEP` | `STEP <duty> <ms> [detik] [cd]` | duty tetap sesaat | Percepatan awal vs duty → `ku`; batas rail |
| `FORCE` | `FORCE <duty> <f> <detik> [wave] [cd]` | gelombang periodik | Pemompaan energi tanpa feedback; cart tidak boleh lari |

Konvensi: `theta` dari vertikal **bawah** (`ZERO` saat menggantung), `phi =
wrap(theta - pi)`, `u` = duty bertanda.

### Mengapa `REL` hanya bisa "jatuh"

Di tegak tidak ada ekuilibrium dengan `u != 0`: pada `phi = 0` kopling
cart–pendulum nol, sehingga gaya konstan hanya mempercepat cart. Dengan
`u = 0`, pole loop terbuka +7,7225 rad/s membuat simpangan tumbuh sebagai
`cosh(lambda t)`. Jadi satu-satunya respons open-loop di tegak adalah jatuh —
dan itu memang hasil yang ingin direkam.

### Mengapa `FORCE` memakai DOUBLET

Gelombang sinus atau kotak dari keadaan diam membuat cart berjalan satu arah
(percepatan simetris, tetapi cart mulai dari diam) dan menabrak rel dalam
kurang dari satu siklus. DOUBLET dibuat agar impulse dan perpindahan satu
periode nol:

```
periode T = 1/f, a = T/6
+A selama a, -A selama 2a, +A selama a, 0 selama T/3
```

Dua dorongan `+A` berjarak `T/2`, jadi memompa pendulum pada frekuensi
alaminya, sementara cart kembali ke posisi awal tiap periode. Frekuensi alami
pendulum kit ini `f_n = sqrt(m g l / Jp)/(2 pi) = 1,09 Hz`; mulai dari 1,09 Hz
dan geser 0,95–1,25 Hz bila amplitudo tidak tumbuh.

## 2. Perangkat keras

Pin sama dengan `Program-(Code)/Pengukuran-Kit-Pendulum` (kit yang sama):

| Sinyal | Pin | Catatan |
|---|---|---|
| Encoder cart A/B | 32/33 | kuadratur x4, pull-up internal |
| Encoder pendulum A/B | 25/26 | kuadratur x4, pull-up internal |
| Driver EN (PWM) | 18 | `DRIVER_MODE 2` (L298N) |
| Driver IN1/IN2 | 19/21 | arah |
| LED onboard | 2 | menyala tepat saat rekaman mulai (cuel pelepasan) |
| Serial | USB | 115200 8N1 |

- Skala bawaan: cart `4,1667e-5 m/count`, pendulum `1,5708e-3 rad/count`;
  dapat diubah `SETX`/`SETTH` lalu `SAVE`.
- `DIR 1|-1` membalik tanda motor; bawaan `-1` (sama dengan firmware
  pengukuran). Uji dengan `JOG 0,8 300`: `dx` harus searah duty.
- Duty di bawah `Fs/ku ≈ 0,70` tidak menggerakkan cart (gesekan statis);
  `Fk/ku ≈ 0,39` untuk gerak kinetik.
- Rel kit 0,275 m ujung-ke-ujung; `XLIM` bawaan 0,110 m dan motor dihentikan
  otomatis bila terlampaui.

## 3. Membangun dan mengunggah

Arduino IDE: papan **ESP32 Dev Module**, 240 MHz, upload 921600. Atau:

```
arduino-cli compile --fqbn esp32:esp32:esp32 "Program-(Code)/Open-Loop-Kit-Pendulum/esp32_openloop"
arduino-cli upload  --fqbn esp32:esp32:esp32 -p COM5 "Program-(Code)/Open-Loop-Kit-Pendulum/esp32_openloop"
```

Hasil kompilasi terakhir: 321 613 B flash (24%), 22 168 B RAM statis (6%).

## 4. Protokol serial

Perintah diakhiri `\n`, balasan diawali `#`.

| Perintah | Arti |
|---|---|
| `HELP`, `SHOW`, `POS`, `MON` | bantuan, konfigurasi, posisi, monitor 10 Hz |
| `ZERO`, `ZEROX`, `ZEROTH` | set referensi (ZERO saat pendulum menggantung) |
| `SETX`, `SETTH`, `UMAX`, `XLIM`, `FS`, `DIR` | skala, batas, laju sampling 100–1000 Hz, tanda motor |
| `REL <detik> [cd]` | u = 0; rekam pelepasan (0,3–15 s) |
| `STEP <duty> <ms> [detik] [cd]` | duty tetap 20–500 ms, pre-roll 0,2 s |
| `FORCE <duty> <f> <detik> [wave] [cd]` | `wave`: 0 DOUBLET (bawaan), 1 SINE, 2 SQUARE |
| `JOG <duty> <ms>` | duty tetap tanpa rekam, untuk cek polaritas |
| `X` / `STOP` | hentikan, motor 0 |
| `SAVE`, `DEFAULTS` | simpan / kembalikan setelan ke flash |

Alur satu uji: perintah → hitung mundur (`#INFO`) → `#GO` + LED → rekam →
`#SUM` → `#BEGIN <header>` → `n` baris `i,u_milli,cx,cth` → `#END`.

Baris data memakai count mentah; konversi ke SI memakai `xpc`, `thpc`, `refx`,
`refth` dari header, sehingga data bisa diolah ulang.

## 5. Pemakaian host MATLAB

```matlab
cd "Program-(Code)/Open-Loop-Kit-Pendulum"
ol_host('open','COM5');
ol_host('zero');                       % pendulum menggantung, cart di tengah

R = ol_host('rel', 4, 3);              % 4 s, hitung mundur 3 s
ol_host('plot', R);
ol_host('save', R, 'rel_5deg');
o = ol_analisis(R);                    % lambda, waktu ganda, R^2

R = ol_host('step', 0.8, 100);         % 0,8 duty selama 100 ms
o = ol_analisis(R);                    % a(0), rasio terhadap ku/Mp

R = ol_host('force', 0.75, 1.09, 6);   % DOUBLET, 6 s
o = ol_analisis(R);                    % amplitudo per siklus

ol_host('close');
```

`ol_host('selftest')` menguji parser tanpa perangkat keras. Setiap `save`
menulis `data/ol_<tag>_<stempel>.mat`, `.csv`, dan `.meta.txt` (header + log
firmware + argumen) — memenuhi syarat logging `.csv` untuk laporan.

## 6. Prosedur per uji

### REL — pelepasan dari tegak

1. `ZERO` saat pendulum menggantung; lalu angkat pendulum ke tegak
   (θ ≈ 180°, φ ≈ 0) dan tahan dengan tangan.
2. `R = ol_host('rel', 4, 3)`. Saat LED menyala dan `#GO` tercetak, lepaskan.
3. Jatuh berlangsung 0,3–0,5 s (dari 5° ≈ 0,46 s; dari 20° ≈ 0,28 s).
4. `ol_analisis(R)`: `lambda` harus dalam ±5–10% dari 7,7225 rad/s. Ulangi
   5–10 kali dari sudut 5–10°; jangan menahan cart saat motor aktif.

### STEP — step duty pendek

1. Cart di tengah, pendulum menggantung dan diam.
2. `ol_host('step', 0.8, 100)`: pre-roll 0,2 s, duty 0,8 selama 100 ms.
3. `dx(80 ms) ≈ 25 mm` pada model tanpa gesekan; `a(0)` terukur lebih kecil
   karena gesekan (rasio ≈ 0,87 pada duty 0,8).
4. Duty 1,0 hanya boleh ±0,15 s sebelum cart mentok; mulai dari 0,7–0,8.

### FORCE — forcing periodik

1. Pendulum menggantung dan diam, cart di tengah.
2. `ol_host('force', 0.75, 1.09, 6)` (DOUBLET). Bila amplitudo tidak tumbuh,
   geser frekuensi 0,95–1,25 Hz atau balik tanda duty.
3. `ol_analisis(R)` melaporkan `|phi|` awal/akhir dan pertumbuhan per siklus.
4. Uji SINE/SQUARE hanya untuk pembanding: cart akan berjalan satu arah dan
   uji berhenti di `XLIM`. Itu sendiri bukti mengapa swing-up memerlukan
   umpan balik.

## 7. Keselamatan

- Motor 0 saat boot, setelah uji, saat `STOP`, dan saat `|x| > XLIM`.
- `REL` mengandalkan tangan melepas tepat waktu; siapkan bantalan dan tombol
  daya motor. Firmware bukan sistem keselamatan bersertifikat.
- Mulai setiap sesi dengan `UMAX 0.8` dan `XLIM 0.110`, cart di tengah.
- ESP32 tidak 5 V-tolerant: encoder 5 V perlu level shifter/pembagi.

## 8. Status verifikasi

- **Dikompilasi** untuk `esp32:esp32:esp32` core 2.0.15: 321 613 B flash (24%),
  22 168 B RAM (6%), tanpa peringatan.
- **Static check** MATLAB R2024b `checkcode` untuk `ol_host.m` dan
  `ol_analisis.m`: bersih.
- **Selftest** parser (`ol_host('selftest')`) dan jalur analisis dengan data
  sintetis: lulus (lambda sintetis 7,72 rad/s, a(0) sintetis 8,00 m/s²).
- **Belum diuji di perangkat keras.** Pin, skala, dan polaritas masih asumsi
  dari firmware pengukuran kit.
