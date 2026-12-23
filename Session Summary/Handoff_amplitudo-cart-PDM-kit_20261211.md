# Handoff: amplitudo cart fase balance — uji PDM di kit

Date: 2026-12-11 | Session task(s): diagnosis amplitudo cart balance, simulasi 3 solusi, firmware PDM, uji kit + 5 log

## Goal

Menekan amplitudo cart di fase balance (target simulasi ≈2 mm p2p) dengan menerapkan S3 = PDM penuh pada kit, lalu menjelaskan mengapa amplitudo di perangkat keras masih jauh lebih besar dari simulasi.

## Status

- Done: diagnosis penyebab dominan = (c) hukum duty tidak memuat gesekan statis (`u0 = Fs/ku = 0.6993` vs feedforward `Fk/ku = 0.3940`; 91–98 % waktu balance rata-rata duty 210 ms di bawah `u0`). Estimator FD tanpa lag (≈0,5 ms); ELO lebih lambat tetapi bukan pemicu.
- Done: simulasi 3 solusi — D0 34,9 mm; S1 2,1; S2 14,0; S3 2,0; S3+ELO 2,9 mm. S3 @UMAX 0,85 gagal handover 9/9.
- Done: firmware + host PDM dibuat, dikompilasi bersih, diuji di kit 11 Des 2026; 5 log di `Program-(Code)/Swing-Up-Kit-Pendulum_PDM/data/`.
- In progress: analisis kuantitatif log (belum ada skrip/angka turunan).
- Not started: S1 di atas PDM, identifikasi ulang gesekan, batas arus/suhu.

## Hasil uji kit (11 Des 2026, telemetri 100 Hz)

Semua `umax=1.000`, `xlim=0.120` kecuali disebut. p2p dari `xm` (cart terukur), balance = `mode==3`.

| log | est | visc | pdm | balance mulai (s) | durasi (s) | p2p total (mm) | p2p 5 s akhir (mm) | rms 5 s akhir (mm) | peak \|phi\| (rad) |
|---|---|---|---|---|---|---|---|---|---|
| `fw_fd_pdm` | FD | 0 | 1 | 3,99 | 16,5 | 88,3 | 38,6 | 16,4 | 0,430 |
| `fw_elo_pdm` | ELO | 1 | 1 | 5,82 | 14,7 | 91,3 | 28,2 | 7,7 | 0,489 |
| `fw_elo_pdm_visc` | ELO | 1 | 1 | 5,64 | 14,9 | 119,0 | 107,2 | 33,2 | 0,476 |
| `fw_fd_pwm` | FD | 0 | 0 | 3,89 | 16,6 | 141,9 | 103,7 | 35,1 | 0,489 |
| `fw_elo_pwm` | ELO | 0 | 0 | 3,81 | 2,65 | 245,7 | — (jatuh) | 98,4 | 3,107 |

Fakta yang sudah pasti:

- PDM aktif: pada run pdm=1, `rms(u) = 1,000` dan 100 % sampel balance `|u| ≥ 0,98` (PWM: 27,4 % dan 44,0 %).
- PDM memperbaiki PWM pada kondisi sama (visc=0, FD): p2p 5 s akhir 103,7 → 38,6 mm, tetapi target 2 mm tetap jauh (~20×).
- `fw_elo_pdm` dan `fw_elo_pdm_visc` ber-`cfg` **identik** (visc=1, est=1, pdm=1, umax=1); bedanya hanya IC (`x_ref` −152 vs −305) → setelan sama memberi 28 mm vs 107 mm; hasil sensitif IC, bukan flag `visc`.
- `fw_elo_pwm` berhenti sendiri (`armed=0`, `xlim=0.130`) sesudah 2,65 s balance → tidak sebanding.
- `fw_elo_pdm` berosilasi ≈0,285 s (3,5 siklus/5 s) — dekat periode rattle S2 di simulasi (0,28 s); observasi, belum kesimpulan.

## Keputusan (dan alasan)

- S3 PDM penuh di firmware terpisah; folder `Swing-Up-Kit-Pendulum` asli tidak diubah agar perilaku PWM lama tetap bisa dirujuk.
- `UMAX` = 1,0 dan jangan diturunkan: pada PDM `UMAX` sekaligus amplitudo pulsa, jadi `UMAX < 0,70` mematikan breakaway dan S3 @0,85 gagal handover 9/9.
- Modulator di langkah (4b) — sesudah saturasi, sebelum handover/observer/`uPrev` — agar FD dan ELO melihat duty yang benar-benar diterapkan.
- Estimator tidak diubah (tidak terbukti bersalah).
- Ditolak: dither simetris (±) — setelah `uPrev2` ikut diperbaiki hasilnya lebih buruk (51,8 mm). Ditolak juga: menurunkan `UMAX` untuk membatasi arus — mematikan swing-up.

## Files

| Path | State | Notes |
|---|---|---|
| `Matlab/parameter_plant.m` | reference | sumber tunggal angka plant; **tidak diubah** |
| `Matlab/analisis-amplitudo-cart-balance/` | done | diagnosis + `hasil/`; verdict penyebab (c) |
| `Matlab/alternatif-solusi-amplitudo-cart/` | done | simulasi D0/S1/S2/S3, sapuan `u0`, sapuan rate |
| `Matlab/swingup/cermin_firmware.m` | edited | hook opsional `cfg.modFcn` di langkah (4b) |
| `Program-(Code)/Swing-Up-Kit-Pendulum_PDM/` | new | firmware PDM (`esp32_swingup/`), host `sw_fw_host.m`, `README.md`, dan `data/` berisi 5 log uji |

## Nilai kunci dan konvensi

- Plant: `ku 5,6726`, `Fk 2,235`, `Fs 3,967`, `beq 0,970`, `Jp 5,844e-3`, `Bth 1,938e-4`, `m 0,175`, `l 0,160`, `M 0,320`, `g 9,81`. `u0 = Fs/ku = 0,6993`; `Fk/ku = 0,3940`.
- `K = [-8,3333333333 13,5842886405 -5,2359616203 1,8312769643]`, `u = -(K*z)`.
- Konvensi: `phi = theta - pi` (0 = tegak), `z = [x; phi; xdot; phidot]`, `u` = duty, `F = ku*u`, loop 500 Hz, `Ts` 2 ms, telemetri 100 Hz (`TDEC 5`).
- Perintah firmware: `PDM 0|1`, `VISC 0|1` (visc=1 ⇒ `uff += (beq/ku)*zh[2]`), plus `EST`, `GAIN`, `ELO`, `UMAX`, `SAVE`, `ARM`.
- Log `.mat` berisi `R`: `t xm phim x phi xdot phidot u uMean pdm dE mode flags fs cfg log`. Flag run **hanya** di `R.cfg`.
- `muat_log.m` mengenali estimator dari `max|x - xm| ≤ 1e-6` (FD); hati-hati `muat_log.m` di `Matlab/bandingkan_plant/` pernah membayangi yang di folder analisis.

## Verification status

- Verified: kompilasi `arduino-cli --fqbn esp32:esp32:esp32` → 329.405 bita flash (25 %), 22.748 bita RAM (6 %), tanpa peringatan; `sw_fw_host` selftest 3 kerangka, galat 1,1e-7; `checkcode` 0 temuan.
- Verified: 42 penetapan `p.*` dan `K` identik dengan firmware PWM lama / `lqr/hasil/desain_lqr.mat`; 12 parameter plant selisih relatif 0 terhadap `parameter_plant.m`.
- Verified (data): flag `pdm`/`visc`/`est` tiap log dari `R.cfg`; PDM aktif dari `rms(u)=1,000`.
- UNVERIFIED: penyebab sisa amplitudo. Belum ada analisis spektral, pengukuran arus/suhu, atau run berulang dengan IC sama.
- UNVERIFIED: `u0` kit sebenarnya > 0,9 (implikasi sapuan `u0`: log median 77,4 mm ⇒ `u0 > 0,90`); hipotesis "breakaway lebih kecil" salah arah.

## Environment facts

- MATLAB `C:\Program Files\MATLAB\R2024b\bin\matlab.exe`; `-batch` mulai di root workspace → skrip harus `cd('Matlab/<folder>')`.
- `arduino-cli` di `C:\Users\abdaz\AppData\Local\Programs\Arduino IDE\resources\app\backend\resources\arduino-cli.exe`.
- `Get-ChildItem -Recurse` dari root gagal (path `workspace-old-implementation/.../backup_rev5` melewati batas panjang); `whos -file` pada log hanya menampilkan `R`, pakai `fieldnames(S.R)`.

## Open issues dan risks

- Amplitudo PDM di kit 28–107 mm, bukan 2 mm. Kandidat: gesekan/backlash nyata jauh lebih besar dari `parameter_plant.m`; respons motor terhadap pulsa ±1 tiap 2 ms tidak linear (arus RMS, induktansi, catu daya); estimasi tetap berkontribusi; p2p ikut menghitung transien handover.
- Dua run setelan identik berbeda 4× → satu run per konfigurasi tidak cukup.
- PDM menaikkan arus RMS motor (belum diukur); `UMAX` tidak boleh diturunkan sebagai kompromi.
- `fw_elo_pwm` terlalu pendek → jangan dipakai sebagai baseline.

## Next steps

1. Skrip di `Matlab/analisis-pdm-kit/`: p2p/rms fase mantap, spektrum `xm`, rata-rata duty 210 ms, PDM vs PWM dari flag `R.cfg`.
2. Verifikasi dugaan gesekan: `VISC 1` vs `VISC 0`, IC dan estimator sama, 3 ulangan.
3. Kalau > 20 mm: uji S1 (feedforward `Fs`, bukan `Fk`) di atas PDM, dan/atau estimasi ulang `Fs`/`beq`.
4. Catat arus dan suhu motor sebelum memperpanjang durasi uji.

## Resume prompt

Lanjutkan dari handoff `Session Summary/Handoff_amplitudo-cart-PDM-kit_20261211.md`. Firmware PDM sudah diuji di kit dan 5 log tersimpan di @Program-(Code)/Swing-Up-Kit-Pendulum_PDM/data/ (`fw_fd_pdm`, `fw_elo_pdm`, `fw_elo_pdm_visc`, `fw_fd_pwm`, `fw_elo_pwm`). Amplitudo cart fase balance masih 28–107 mm p2p padahal simulasi S3 memberi 2,0 mm, dan dua run dengan `cfg` identik berbeda 4×. Tugas: analisis kelima log itu (pakai parameter plant @Matlab/parameter_plant.m dan hasil simulasi @Matlab/alternatif-solusi-amplitudo-cart/), jelaskan penyebab sisa amplitudo, dan usulkan langkah berikutnya. Tulis analisis di folder `Matlab/analisis-pdm-kit/`, jawab dalam bahasa Indonesia, jangan mengubah `parameter_plant.m`.
