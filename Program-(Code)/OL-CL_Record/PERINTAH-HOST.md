# Rangkuman perintah host — `olcl_host.m`

Kartu referensi untuk menjalankan kit dengan firmware `esp32_olcl`
(folder [OL-CL_Record](README.md)). Semua perintah adalah pemanggilan fungsi
MATLAB dengan satu port serial yang dibuka sekali per sesi.

```matlab
cd "Program-(Code)/OL-CL_Record"      % host memakai persistent, bukan path
```

---

## 1. Alur sesi minimal

```matlab
olcl_host('open','COM5');       % buka port, cetak banner + #CFG
olcl_host('zero');              % pendulum MENGGANTUNG, cart di tengah
olcl_host('jog', 0.8, 300);     % cek arah: dx harus searah duty
olcl_host('close');             % STOP + TEL 0 + tutup
```

Urutannya penting: `ZERO` wajib sebelum uji apa pun (referensi encoder tidak
disimpan saat reboot), dan `JOG` memastikan tanda motor benar sebelum motor
digerakkan lebih lama.

---

## 2. Port, konsol, dan posisi

| Perintah | Argumen | Efek / kembalian |
|---|---|---|
| `olcl_host('open', port, baud)` | `port` ("COM5"), `baud` (115200) | buka port, kirim `SHOW`, kembalikan `cfg`. Bawaan `"COM3"`, `115200` |
| `olcl_host('close')` | — | `STOP` + `TEL 0`, tutup port |
| `olcl_host('cmd', teks, tunggu)` | teks perintah mentah, detik tunggu (0,6) | kirim apa pun, kembalikan balasan sebagai string |
| `olcl_host('status')` | — | `SHOW` → `cfg` (`#CFG`, `#GAIN`, `#GESEK`, `#ELO`, `#CLMODE`, …) |
| `olcl_host('zero')` | — | `ZERO` — nol untuk cart **dan** pendulum |
| `olcl_host('zerox')` / `('zeroth')` | — | nol hanya cart / hanya pendulum |
| `olcl_host('stop')` | — | `STOP` sekarang (motor 0) + `TEL 0` |
| `olcl_host('selftest')` | — | uji parser tanpa hardware (biner + CSV) |

---

## 3. Setelan

| Perintah | Argumen | Catatan |
|---|---|---|
| `olcl_host('set', nama, nilai)` | lihat tabel di bawah | `SET <nama> <nilai>`; langsung berlaku, `SAVE` untuk permanen |
| `olcl_host('gesek', s)` | `struct('fk',2.5,'fs',4.2,'vs2',0.004)` | banyak parameter sekaligus; medan: `fk fs vs vs2 beq tk ws ffgain` |
| `olcl_host('elo', n)` | 0 baku, 1 cepat, 2 halus | varian observer ELO |
| `olcl_host('est', n)` | 0 beda hingga, 1 ELO | estimator state |
| `olcl_host('pdm', n)` | 0 PWM, 1 PDM fase balance, 2 PDM semua mode | mengirim `PDMMODE` |
| `olcl_host('fpdm', hz)` | 500…8000 | carrier modulator |
| `olcl_host('amp', a)` | 0…1 | amplitudo pulsa, terpisah dari `UMAX`; harus > `Fs/ku` ≈ 0,70 |
| `olcl_host('clmode', n)` | 0 swing-up, 1 balance saja | titik masuk closed-loop |
| `olcl_host('dir', s)` | `1` atau `-1` | tanda motor |
| `olcl_host('fss', hz)` | 100…1000 | laju sampel uji open-loop (`FSOL`) |

Nama yang sah untuk `set`:

```
ke  ki  apump  xref  kp  kd  ffsharp  ffgain  tramp  tkick  ukick
fk  fs  vs  vs2  beq  tk  ws
```

Nilai bawaan yang perlu diingat: `ke 8,0` · `ki 0,050` · `apump 4,5` ·
`xref 0,080` · `kp 130` · `kd 4,03` · `ffgain 1,0` · `fk 2,235` · `fs 3,967`
· `vs 0,020` · `vs2 0` (dua suku mati) · `beq 0,970` · `tk 1,5167e-3` · `ws 0,020`.

Perintah keras juga tersedia lewat `cmd`: `SETX`, `SETTH`, `UMAX`, `XLIM`,
`VSUP`, `TDEC`, `TEL`, `TRIG`, `VISC`, `KICK`, `SAVE`, `LOAD`, `DEFAULTS`,
`POS`, `MON`, `HELP`.

> Semua perubahan setelan **ditolak saat motor armed** (`#ERR hentikan dulu`),
> karena menulis flash / mengubah gain di tengah run mengganggu timing.

---

## 4. Uji open-loop

| Perintah | Argumen | Hasil |
|---|---|---|
| `R = olcl_host('rel', dur, cd)` | durasi s (4), countdown s (3) | `R.kind = 'ol'`, u = 0 |
| `R = olcl_host('step', duty, ms, dur, cd)` | duty, lama ms, durasi s, countdown s | step duty setelah pre-roll 200 ms |
| `R = olcl_host('force', duty, f, dur, wave, cd)` | duty, Hz, durasi s, `wave`, countdown s | forcing periodik |
| `R = olcl_host('movex', mm, ms)` | target mm, batas waktu ms (8000) | pra-posisi cart, `R.akhir_mm`, `R.galat_mm` |

`wave` pada `force`:

| Nilai | Nama | Sifat |
|---|---|---|
| 0 | `DOUBLET` | ayunan **satu sisi** nol (+268 mm pada duty 1, f 1,09); dipakai **memompa** pendulum karena garis spektrumnya di `f_n` |
| 1 | `SINE` | cart berjalan satu arah (tidak dipakai) |
| 2 | `SQUARE` | cart berjalan satu arah (tidak dipakai) |
| 3 | `CENTRE` | ayunan **simetris ±X** terhadap nol; cart dipra-posisikan ke `-X`; `X = ku·A/(32·Mp·f²)` |

Isi `R` untuk open-loop: `kind test t x theta phi u fs cx cth duty freq wave
stepms x0 Xamp aborted overrun meta`.

---

## 5. Uji closed-loop

```matlab
R = olcl_host('arm', durasi, opt)
```

| Medan `opt` | Bawaan | Arti |
|---|---|---|
| `clmode` | `[]` (tak diubah) | `0` swing-up → balance, `1` balance saja |
| `trigCart` | `false` | `true` = syarat handover ditambah kotak cart 30 mm / 0,15 m/s |
| `visc` | `true` | suku viskos feedforward `(beq/ku)·xdot` |
| `kick` | `true` | pulsa kick 0,35 selama 30 ms (tidak dipakai pada `clmode 1`) |
| `countdown` | `3` | detik sebelum mulai |
| `tdec` | `5` | desimasi telemetri (5 = 100 Hz; 1 = 500 Hz, perlu 460800) |
| `est` | `[]` | `0` beda hingga, `1` ELO |
| `pdm` | `[]` | `0` PWM, `1` PDM balance, `2` PDM penuh |

Isi `R`: `kind t xm phim x phi xdot phidot u uMean pdm pdmMode fpdm clmode
dE mode flags fs cfg log`.

`R.mode`: `0` diam/menunggu · `1` kick · `2` swing-up · `3` balance.
`R.u`: duty **yang diterapkan** (pada PDM = `±amp`); `R.uMean` = rata-rata
bergerak 210 ms ≈ duty yang diminta.

---

## 6. JOG (uji arah dan gesekan)

```matlab
j = olcl_host('jog', 0.8, 300)     % duty 0,8 selama 300 ms
```

Mengembalikan `v_lepas`, `coast`, `Fk_est`, `breakaway`. Firmware juga
mencetak jejak `#JOGT` dan `#JOGD` (termasuk `Fk_est` hasil luncuran).
Duty di bawah `Fs/ku ≈ 0,70` wajar tidak menggerakkan cart — itu bukan kerusakan.

---

## 7. Keluaran dan penyimpanan

```matlab
olcl_host('plot', R)              % 3 panel (open-loop) atau 4 panel (closed-loop)
f = olcl_host('save', R, 'tag')   % f.csv, f.mat, f.meta.txt
```

Nama berkas: `data/olcl_<kind>_<tag>_<yyyyMMdd_HHmmss>.{mat,csv,meta.txt}`.
Berstempel waktu, jadi rekaman lama tidak tertimpa. `meta.txt` memuat header,
argumen, dan seluruh log firmware.

---

## 8. Resep siap tempel

**REL — pelepasan dari tegak**

```matlab
R = olcl_host('rel', 4, 3);        % angkat pendulum tegak, lepas saat #GO/LED
olcl_host('plot', R);  olcl_host('save', R, 'rel');
```

**STEP — mengukur `ku`**

```matlab
R = olcl_host('step', 0.8, 100);   % cart di tengah, pendulum diam
olcl_host('save', R, 'step08');
```

**FORCE — memompa pendulum (DOUBLET)**

```matlab
R = olcl_host('force', 0.75, 1.09, 8, 0);
% tidak tumbuh? geser f ke 1.15 / 1.20, atau balik tanda duty (-0.75)
```

**FORCE — ayunan dua sisi rel (CENTRE)**

```matlab
R = olcl_host('force', 1.0, 2.0, 8, 3);    % ±90 mm, dua sisi nol
% terlalu kecil? turunkan f (X ∝ 1/f²)   |   kena XLIM? naikkan f
```

**Closed-loop — swing-up penuh**

```matlab
olcl_host('clmode', 0);
R = olcl_host('arm', 15, struct('clmode',0,'pdm',2,'elo',2,'countdown',3));
```

**Closed-loop — balance saja (pendulum ditegakkan manual)**

```matlab
olcl_host('clmode', 1);
R = olcl_host('arm', 10, struct('clmode',1,'pdm',1));
% pegang pendulum dekat tegak saat countdown, lepas setelah #GO
% mode 0 (u=0) sampai |phi| <= 30 deg, lalu mode 3 (LQR)
```

---

## 9. Balasan firmware yang perlu dibaca

| Baris | Arti |
|---|---|
| `#CFG … fw=2.0-olcl` | konfirmasi versi & setelan; `clmode`, `fsol`, `olmax`, `prapos` |
| `#GO` | rekaman open-loop mulai (LED menyala) |
| `#SUM mode=… n=… x0=… x1=…` | ringkasan hasil sebelum dump CSV |
| `#BEGIN … / #END` | blok data open-loop (header + n baris) |
| `#WARN` | peringatan (batas rel, pra-posisi gagal, X > XLIM, duty di bawah breakaway) |
| `#ERR` | perintah ditolak — **host juga melempar error**, baca pesannya |
| `#OK armed clmode=…` | closed-loop benar-benar mulai; telemetri biner menyusul |

---

## 10. Jika ada masalah

| Gejala | Sebab / tindakan |
|---|---|
| `port belum dibuka` | jalankan `olcl_host('open',…)` dulu |
| `#ERR hentikan dulu` saat `set`/`pdm`/`clmode` | kirim `olcl_host('stop')` |
| `SAVE` ditolak | memang tidak boleh saat armed; `stop` dulu |
| tidak menerima `#GO` / `#BEGIN` | baud salah, atau firmware lain (`status` harus memuat `fw=2.0-olcl`) |
| `#WARN batas posisi XLIM` | ayunan terlalu besar: turunkan duty, naikkan `f`, atau perbesar `XLIM` |
| `#WARN \|duty\| <= breakaway` | pakai duty ≥ 0,75, kalau perlu `UMAX 1.0` |
| `#WARN X > 0.95*XLIM` | naikkan frekuensi (`X ∝ 1/f²`) |
| `#WARN pra-posisi tidak mencapai target` | target di luar `XLIM`, atau `UMAX` di bawah breakaway |
| `JOG` tanpa `#JOGD` | `UMAX` < duty yang diminta (kirim `cmd UMAX 1.0`) |
| `arm` selesai tanpa sampel | `TDEC`/baud tidak cocok; pada `TDEC 1` perlu 460800 |
| motor berdengung saat menunggu | normal untuk PDM; pada `clmode 1` mode 0 sudah dialihkan ke PWM (motor 0) |

---

## 11. Catatan teknis singkat

- Satu sesi MATLAB = satu port. Variabel `persistent` di host menyimpan
  objek `serialport`; `close` wajib sebelum mencabut kabel.
- Uji open-loop memakai `FSOL` (bawaan 500 Hz), **selalu PWM**, dan merekam ke
  RAM lalu mengirim CSV setelah uji selesai. Selama uji berjalan loop utama
  diblokir, jadi hanya huruf `x` yang membatalkan; `STOP` baru diproses setelah
  uji selesai.
- Closed-loop memakai telemetri biner 40 bita; host menyalakan `TEL 1` setelah
  `#OK armed` dan mematikannya lagi di akhir.
- Buffer open-loop 12 000 sampel = 24 s @500 Hz; permintaan lebih panjang
  dipotong firmware dengan pesan `#INFO durasi dipotong`.
