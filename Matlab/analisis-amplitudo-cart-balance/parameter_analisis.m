function A = parameter_analisis()
%PARAMETER_ANALISIS Setelan dan angka kontroler yang dipakai analisis.
%
%   A = PARAMETER_ANALISIS() mengumpulkan (a) setelan olah data, (b) angka
%   kontroler firmware yang relevan untuk fase balance, dan (c) daftar berkas
%   rekaman yang dianalisis. Parameter plant TIDAK ditulis di sini: semuanya
%   diambil dari Matlab/parameter_plant.m agar tidak ada angka ganda.
%
%   Satu-satunya angka baru di berkas ini adalah ambang analisis (jendela
%   penyaringan, ambang "diam", lama transien yang dibuang). Setiap ambang
%   disertai alasan pemilihannya.
%
%   Lihat juga MUAT_LOG, METRIK_BALANCE, REKONSTRUKSI_DUTY, ANALISIS_ESTIMATOR,
%   SIM_BALANCE, JALANKAN_ANALISIS.

akar = fileparts(fileparts(mfilename('fullpath')));   % .../Matlab
A.akar = akar;
% Folder desain yang dipakai ulang: model plant, cermin firmware, gain.
addpath(akar);
addpath(fullfile(akar, 'bersama'));
addpath(fullfile(akar, 'swingup'));
addpath(fullfile(akar, 'bandingkan_plant'));
A.folder_hasil = fullfile(akar, 'analisis-amplitudo-cart-balance', 'hasil');
A.folder_data  = fullfile(fileparts(akar), 'Program-(Code)', ...
    'Swing-Up-Kit-Pendulum');

% ---------------------- (a) setelan olah data ----------------------------
% Jendela regresi lokal. W = 9 sampel pada 100 Hz = 90 ms: batas atas pita
% aman sekitar 1/(4*W*Ts) = 2,8 Hz, jauh di atas frekuensi limit cycle
% (0,17..0,52 Hz), sedangkan derau kuantisasi turun ~3x dibanding W = 5.
A.W       = 9;
% Lama transien handover yang dibuang dari metrik fase balance [s].
% Handover di kit ini menimbulkan ayunan cart 20-30 mm yang mereda dalam
% ~1,5 s (bandingkan_plant: settle 0,6-16,7 s); dibuang agar metrik hanya
% mengukur ayunan tunak yang ditanyakan.
A.Tbuang  = 1.5;
% Ambang "cart diam" dari kecepatan acuan [m/s]. Satu count encoder = 41,7 um
% per 10 ms = 4,2 mm/s, jadi 1 mm/s berarti cart berada dalam fraksi count.
A.vDiam   = 1.0e-3;
% Ambang "diam" dari jangkauan posisi: jangkauan <= 1 count selama >= 50 ms.
A.nDiam   = 5;
% Jendela untuk memisahkan derau estimator dari gerak nyata. W = 5 sampel
% (50 ms) meloloskan gerak < +-5 Hz; gerak pendulum di fase balance ada di
% bawah 2 Hz (limit cycle 0,17..0,52 Hz), sehingga sisa (sinyal - nilai
% terhaluskan) didominasi derau kuantisasi dan derau estimator.
A.Wderau  = 5;

% ---------------------- (b) angka kontroler firmware ---------------------
% Sumber: Program-(Code)/Swing-Up-Kit-Pendulum/esp32_swingup/
%   esp32_swingup.ino baris 320-321 (K LQR), 306 (ffGain, ffSharp),
%   swingup_core.cpp baris 234-247 (hukum balance + feedforward gesek).
% Matriks K dipakai apa adanya: u_fb = -(K*z), z = [x; phi; xdot; phidot].
A.K      = [-8.3333333333, 13.5842886405, -5.2359616203, 1.8312769643];
A.ffGain = 1.0;     % pengali (Fk/ku) pada feedforward Coulomb
A.ffSharp= 20.0;    % ketajaman tanh(ffSharp*u) pada fase swing-up
A.Ts     = 0.002;   % periode kendali [s]
A.nsub   = 2;       % sub-langkah RK4
A.uMax   = 1.0;     % saturasi duty [-]

% ---------------------- (c) berkas rekaman -------------------------------
d1 = dir(fullfile(A.folder_data, 'data', 'fw_*.mat'));
d2 = dir(fullfile(A.folder_data, 'mungkin_data_elo', 'fw_*.mat'));
A.berkas = [ ...
    fullfile({d1.folder}, {d1.name}), ...
    fullfile({d2.folder}, {d2.name})];

% ---------------------- (d) syarat handover dan batas keselamatan ---------
% Diperlukan CERMIN_FIRMWARE meski fase balance sudah dipaksa aktif.
A.handover = syarat_handover();

% ---------------------- (e) ringkasan galat olah data --------------------
P = parameter_plant();
A.P = P;
A.u0     = P.Fs / P.ku;        % duty breakaway (gesek statik) [-]
A.uKin   = P.Fk / P.ku;        % duty gesek kinetik [-]
A.defisit = A.u0 - A.uKin;     % kekurangan feedforward saat diam [-]
end
