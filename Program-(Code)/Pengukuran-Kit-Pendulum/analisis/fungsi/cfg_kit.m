function P = cfg_kit(kit)
%CFG_KIT Konfigurasi parameter plant dan jalur berkas untuk satu kit data.
%
%   P = cfg_kit('kit2') atau P = cfg_kit('kit3').
%
%   Semua parameter di bawah adalah parameter TERUKUR atau TERKUNCI menurut
%   Protokol rev3.0 (Tabel 4: measured/fixed). Parameter yang diidentifikasi
%   TIDAK ada di sini; nilainya dihasilkan oleh fit di analisis_*.m.
%
%   Satuan: kg, m, s, rad, N, N.m, N.s/m, N.m.s/rad, duty (u dalam [-1,1]).
%   Konvensi sudut: theta dari vertikal BAWAH (0 = menggantung, pi = tegak);
%   duty positif mendorong cart ke +x dan membuat theta negatif
%   (lihat pend_log.m dan dokumen penurunan model).

% --- Jalur berkas -------------------------------------------------------
mf       = mfilename('fullpath');
akarFungsi = fileparts(mf);              % .../analisis/fungsi
P.akarAnalisis = fileparts(akarFungsi);  % .../analisis
P.akarPaket    = fileparts(P.akarAnalisis);  % .../Pengukuran-Kit-Pendulum
P.kit          = kit;
P.akarData     = fullfile(P.akarPaket, ['data_' kit]);
P.akarKit      = fullfile(P.akarAnalisis, kit);
P.akarHasil    = fullfile(P.akarKit, 'hasil');
if ~exist(P.akarHasil, 'dir'), mkdir(P.akarHasil); end
if ~exist(P.akarData, 'dir')
    error('cfg_kit:folderData', 'Folder data tidak ditemukan: %s', P.akarData);
end

% --- Parameter fisis terukur / tetap (Protokol rev3.0 Tabel 4) -----------
P.g    = 9.81;              % m/s^2  , fixed
P.Mp   = 0.495;             % kg     , measured (timbangan M + m)
P.m    = 0.175;             % kg     , measured (pendulum)
P.M    = P.Mp - P.m;        % kg     , derived: massa translasi tanpa pendulum
P.l    = 0.160;             % m      , measured (poros ke pusat massa)
P.L    = 2*P.l;             % m      , measured (panjang total): batang seragam
P.r    = 0.1/(2*pi);        % m      , 20T HTD 5M -> 0,1 m/rev
P.S    = 0.245;             % m      , langkah bersih rel (T0; rel 0,275 m)
P.xpc  = 4.1666667e-5;      % m/count
P.thpc = 1.5707963e-3;      % rad/count
P.umax = 1.0;               % duty
P.ws   = 0.020;             % rad/s, regularisasi tanh poros (fixed)

% --- Turunan ------------------------------------------------------------
P.ml    = P.m * P.l;        % kg.m
P.mgl   = P.m * P.g * P.l;  % N.m
P.JpRef = P.m * P.L^2/3;    % kg.m^2, batang seragam (acuan Jp)
P.Estar = 2 * P.mgl;        % J, energi upright
P.delta = P.Mp * P.JpRef - P.ml^2;   % kg^2.m^2 (acuan)

% --- Pengaturan analisis -------------------------------------------------
% Kecepatan regularisasi tanh cart: satu count encoder per sampel. Nilai ini
% bergantung fs, jadi dihitung per run di dalam fungsi simulasi.
P.vsKHz  = P.xpc * 1000;    % m/s pada fs = 1000 Hz (C8)
P.vsHz   = P.xpc * 500;     % m/s pada fs = 500 Hz (T1-T8)

% Jendela analisis segmen tunak (Protokol 4.2 butir 5)
P.opsi.vTolRel   = 0.05;    % |v_mean - v_sp| <= 5% v_sp
P.opsi.uStdMaks  = 0.02;    % duty
P.opsi.fraksiTunak = 0.5;   % pakai 50% terakhir run
P.opsi.durTunakMin = 0.3;   % s

% Kriteria penerimaan (Protokol Tabel 7)
P.krit.kuCI = 0.05; P.krit.beqCI = 0.10; P.krit.FkCI = 0.10;
P.krit.JpCI = 0.02; P.krit.bthCI = 0.15; P.krit.TkCI = 0.15;
P.krit.rhoMaks = 0.90;
P.krit.FITt6 = 95; P.krit.decayT6 = 0.15;

% Bobot kuantisasi (Pers. 18)
P.sigma.x = P.xpc / sqrt(12);
P.sigma.th = P.thpc / sqrt(12);

% Pengaturan optimisasi
P.opt.tampil = 'off';
P.opt.maksIter = 60;
P.opt.maksEval = 800;
P.opt.tolFun = 1e-7;
P.opt.clipSigma = 5;        % pemotongan residu (robustifikasi ringan)

% Seeding supaya bootstrap reprodusibel
P.opt.benih = 20261205;

% Warna standar gambar
P.warna.data   = [0.15 0.15 0.15];
P.warna.model  = [0.85 0.33 0.10];
P.warna.aksen   = [0.00 0.45 0.74];
P.warna.kedua  = [0.47 0.67 0.19];
end
