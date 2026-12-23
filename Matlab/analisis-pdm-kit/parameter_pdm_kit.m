function A = parameter_pdm_kit()
%PARAMETER_PDM_KIT Setelan analisis PDM vs PWM dari lima log uji kit 11-12-2026.
%
%   A = PARAMETER_PDM_KIT() mengumpulkan (a) peta berkas log, (b) setelan olah
%   data beserta alasan setiap ambang, (c) angka kontroler firmware yang dipakai
%   untuk menyusun ulang duty. Parameter plant TIDAK ditulis di sini: diambil
%   dari Matlab/parameter_plant.m supaya tidak ada angka ganda.
%
%   Yang BARU di berkas ini hanya ambang analisis dan peta berkas. Semua angka
%   plant (ku, Fk, Fs, beq, Jp, Bth, xpc, vs, umax) berasal dari parameter_plant.
%
%   Lihat juga MUAT_LOG_PDM, METRIK_PDM, SPEKTRUM_LOKAL, PADANKAN_DUTY,
%   JALANKAN_ANALISIS_PDM.

akar = fileparts(fileparts(mfilename('fullpath')));   % .../Matlab
A.akar = akar;
addpath(akar);
addpath(fullfile(akar, 'bersama'));
% Folder analisis sebelumnya: turunan_lokal.m dipakai ulang (regresi orde 2).
% Aman dari bentrok nama: pemuat log di sini bernama muat_log_pdm, bukan
% muat_log (yang punya salinan di Matlab/bandingkan_plant).
addpath(fullfile(akar, 'analisis-amplitudo-cart-balance'));

A.folder_hasil = fullfile(akar, 'analisis-pdm-kit', 'hasil');
A.folder_data  = fullfile(fileparts(akar), 'Program-(Code)', ...
    'Swing-Up-Kit-Pendulum_PDM', 'data');

% ---------------------- (a) peta berkas log ------------------------------
% Label dipakai di tabel dan gambar. Pasangan pembanding yang bersih:
%   PASANGAN_FD : fw_fd_pdm  vs fw_fd_pwm  (est=0, visc=0, umax=1,0, xlim=0,120)
%   PASANGAN_ELO: fw_elo_pdm vs fw_elo_pwm (visc dan xlim BEDA, PWM berhenti)
A.berkas = struct( ...
    'nama',  {'fw_fd_pdm', 'fw_fd_pwm', 'fw_elo_pdm', 'fw_elo_pdm_visc', 'fw_elo_pwm'}, ...
    'label', {'FD PDM',   'FD PWM',    'ELO PDM',    'ELO PDM visc',    'ELO PWM'}, ...
    'pasangan', {'FD',    'FD',        'ELO',        'ELO-ulang',       'ELO'});

% ---------------------- (b) setelan olah data ----------------------------
% Telemetri terekam pada 100 Hz (TDEC 5). Semua jendela di bawah dalam sekon.
% Lama transien handover yang dibuang. Handover di kit menimbulkan ayunan
% cart yang mereda dalam ~1,5 s (sama dengan analisis amplitudo sebelumnya);
% dibuang supaya yang diukur hanya ayunan fase balance.
A.Tbuang = 1.5;
% Panjang jendela metrik: 5 s. Cukup panjang untuk 3-12 siklus ayunan
% (0,28..1,6 s) sehingga p2p dan spektrum stabil, cukup pendek untuk melihat
% perubahan amplitudo di dalam satu run 15-17 s.
A.Tjendela = 5.0;
% Jendela regresi lokal (sama dengan analisis sebelumnya): 9 sampel = 90 ms,
% batas pita aman ~2,8 Hz, di atas frekuensi ayunan yang diukur.
A.W = 9;
% Ambang "cart diam" dari jangkauan posisi: satu count encoder cart =
% 41,7 um. Jangkauan <= 1 count selama >= 50 ms berarti cart benar-benar
% menempel (tidak ada gerak terukur), bukan sekadar lambat.
A.nDiam = 5;
% Ambang saturasi duty: pada PDM nilai yang diterapkan tepat +-UMAX.
A.uSat = 0.98;
% Pita pencarian frekuensi dominan [Hz]. Batas bawah 0,1 Hz di bawah ayunan
% balance terpanjang (1,6 s = 0,63 Hz); batas atas 5 Hz di atas rattle PDM
% yang teramati (~3,5 Hz) dan di bawah batas Nyquist 50 Hz.
A.pita = [0.1 5.0];

% ---------------------- (c) angka kontroler firmware ---------------------
% Sumber: Program-(Code)/Swing-Up-Kit-Pendulum_PDM/esp32_swingup/
%   esp32_swingup.ino (K LQR, ffGain, ffSharp) dan swingup_core.cpp
%   baris 242-250 (hukum balance + feedforward gesek + saturasi).
A.K       = [-8.3333333333, 13.5842886405, -5.2359616203, 1.8312769643];
A.ffGain  = 1.0;
A.ffSharp = 20.0;

% ---------------------- (d) besaran turunan plant ------------------------
P = parameter_plant();
A.P    = P;
A.u0   = P.Fs / P.ku;      % duty breakaway (batas gesek statik) [-]
A.uKin = P.Fk / P.ku;      % duty gesek kinetik [-]
A.defisit = A.u0 - A.uKin; % kekurangan feedforward saat diam [-]
end
