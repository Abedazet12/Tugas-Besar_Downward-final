function [P,cfg,G] = sw_params()
%SW_PARAMS Parameter plant, batas kit, dan setelan kendali swing-up.
%
%   [P,cfg,G] = SW_PARAMS()
%
%   Konvensi (sama dengan Matlab/verifikasi_model/verifikasi_model_pendulum.m):
%     theta : sudut dari vertikal BAWAH; theta = 0 menggantung, theta = pi tegak
%     phi   : simpangan dari TEGAK, phi = theta - pi
%     z     : state [x; phi; xdot; phidot]
%     u     : duty motor, -1..1; gaya aktuator F = ku*u
%
%   Nilai parameter adalah hasil identifikasi
%   (Analisis_Parameter_Model_Pendulum_rev3 bagian 6.3) dan tidak difit ulang
%   di sini. Gain LQR diambil dari Desain_LQR_dan_Area_Catch_Handover.docx
%   bagian 4.4 (desain A21) dan tidak dirancang ulang di folder ini.
%
%   Keluaran:
%     P   : parameter plant dan besaran turunannya
%     cfg : batas operasi, setelan simulasi, dan ambang handover bagian 6
%     G   : gain kontroler swing-up (nilai rancangan, lihat sw_design.m)

%% 1. PARAMETER PLANT (identifikasi, tidak difit ulang)
% Pilihan set plant lewat variabel lingkungan SKM_PLANT:
%   'rev5' (bawaan) : parameter usulan hasil refit 4 log firmware
%   'rev4'          : Tabel 9 laporan Analisis_Parameter_Model_Pendulum_rev4
%   'rev3'          : set yang dipakai desain LQR/swing-up sebelumnya
% Gain LQR (G.K) dan gain swing-up (bagian 3-4) TIDAK berubah oleh pilihan ini;
% yang berubah hanya parameter plant, sehingga desain lama tetap dapat dipakai.
selPlant = lower(getenv('SKM_PLANT'));
if isempty(selPlant), selPlant = 'rev5'; end
switch selPlant
    case 'rev3'
        v = [5.844e-3 1.938e-4 1.516689e-3 2.887 1.586 1.898 2.014];
    case 'rev4'
        v = [5.8532e-3 2.2570e-4 1.4652e-3 2.9814 1.6279 0.8540 2.1049];
    otherwise
        selPlant = 'rev5';
        v = [5.8532e-3 2.2570e-4 1.4652e-3 4.200 2.500 1.300 3.000];
end
P.M    = 0.320;        % massa cart + bagian translasi [kg]
P.m    = 0.175;        % massa pendulum [kg]
P.l    = 0.160;        % poros ke pusat massa pendulum [m]
P.L    = 0.320;        % panjang total pendulum [m]
P.g    = 9.81;         % gravitasi [m/s^2]
P.Mp   = 0.495;        % massa translasi total M+m [kg]
P.Jp   = v(1);         % inersia pendulum terhadap poros [kg.m^2]
P.Bth  = v(2);         % redaman poros [N.m.s/rad]
P.Tk   = v(3);         % torsi gesek kering poros [N.m]
P.ku   = v(4);         % gaya aktuator per duty [N/duty]
P.Fk   = v(5);         % gesekan kinetik cart [N]
P.beq  = v(6);         % redaman cart [N.s/m]
P.Fs   = v(7);         % gaya breakaway statik cart [N]
P.vs   = 0.020;        % skala penghalusan gesek cart [m/s]
P.ws   = 0.020;        % skala penghalusan gesek poros [rad/s]
P.setPlant = selPlant; % nama set yang dipakai (dicatat di ringkasan)

% Besaran turunan
P.ml    = P.m*P.l;                  % [kg.m]
P.mgl   = P.m*P.g*P.l;              % [N.m]
P.Delta = P.Mp*P.Jp - P.ml^2;       % determinan matriks massa [kg^2.m^2]
P.Estar = 2*P.mgl;                  % energi acuan tegak, persamaan (7) [J]
P.u0    = P.Fs/P.ku;                % duty untuk mengalahkan stiction [-]
% Laju injeksi energi orde satu: dEp/dt = Gpump*u*phidot*cos(phi) dengan
% Gpump = ml*B(3) dan B(3) = Jp*ku/Delta adalah kolom B baris xddot pada
% model linear (tabel 3 dokumen LQR, nilainya 15,72031 m/s^2 per duty).
% Faktor Jp/Delta muncul karena massa efektif cart yang dilihat poros adalah
% Delta/Jp = Mp - ml^2/Jp = 0,3608 kg, bukan Mp = 0,495 kg.
% [J/(duty.rad)]
P.Gpump = P.ml*P.Jp*P.ku/P.Delta;
P.Meff  = P.Delta/P.Jp;             % massa efektif cart yang dilihat poros [kg]

% Skala ketidakpastian model (studi sensitivitas); 1 = model terverifikasi
P.fricScale = 1.0;
P.mismatch  = 1.0;     % pengali Fk model plant (bukan model observer/kendali)

%% 2. BATAS OPERASI KIT (Desain_LQR_..._Handover.docx tabel 5)
P.relLen = 0.275;      % panjang rel ujung ke ujung [m]
P.xGeo   = P.relLen/2; % batas geometri titik tengah cart [m]
P.xLim   = 0.120;      % batas operasional |x| (XLIM firmware) [m]

%% 3. GAIN LQR BALANCE (desain A21, dokumen LQR bagian 4.4)
% u = -K*z, z = [x; phi; xdot; phidot], gain dalam duty per (m, rad, m/s, rad/s)
G.K = [-8.3333333333, 13.5842886405, -5.2359616203, 1.8312769643];

%% 4. SETELAN SIMULASI
cfg.Ts      = 2e-3;    % periode kendali [s] (FS 500 Hz firmware)
cfg.nsub    = 2;       % sub-langkah RK4 per periode (h = 1 ms)
cfg.uMax    = 1.0;     % saturasi duty [-]
cfg.xLim    = 0.100;   % batas |x| yang diminta (lebih ketat dari XLIM 0,12) [m]
cfg.phiFall = 1.20;    % |phi| > 1,20 rad dianggap jatuh [rad]
cfg.Tend    = 6.0;     % horizon uji tangkap setelah handover [s]
cfg.tHold   = 0.8;     % lama keadaan harus tenang di akhir horizon [s]
cfg.band    = [0.050; 0.017; 0.050; 0.100];  % kriteria diam [m;rad;m/s;rad/s]
cfg.TswMax  = 8.0;     % batas waktu fase swing-up sebelum dinyatakan gagal [s]

%% 5. AMBANG HANDOVER (dokumen LQR bagian 6.1, tabel 14)
cfg.dEThr   = 0.010;               % |dE|/E* <= 1,0%
cfg.phiThr  = deg2rad(30);         % |phi| <= 30 derajat
cfg.cartBox = [0.030 0.150];       % kotak tabel 14 bagian 5.6 (hanya dinilai)
cfg.cartBoxTrig = [0.030 0.450];   % toleransi cart terukur (pembanding lama)
cfg.trigCart = false;              % false = trigger TIDAK memakai posisi/kecepatan cart
% Trigger hanya memakai tiga syarat bagian 6.1: |dE|/E* <= 1%, |phi| <= 30 deg,
% phi*phidot <= 0. Kotak cart tabel 14 tetap diukur dan dilaporkan (Bagian 6.3),
% tetapi tidak lagi menentukan saat handover. Batas keras pemakaian rel adalah
% cfg.xLim = 0,100 m.
cfg.trigCartTol = false;
cfg.tFallback = 0;                 % 0 = tanpa trigger cadangan
cfg.trigDwell = 2;                 % kriteria harus terpenuhi 2 sampel berurutan

%% 6. PENGUKURAN ENCODER (kuantisasi 1 count)
cfg.xpc   = 4.1667e-5; % resolusi posisi cart [m/count]
cfg.thpc  = 1.5708e-3; % resolusi sudut pendulum [rad/count]
cfg.quant = true;      % true = pengukuran dikuantisasi

%% 7. OBSERVER ELO (extended Luenberger, gain tetap dari Riccati di tegak)
% Setiap varian punya berkasnya sendiri, satu untuk MATLAB host dan satu untuk
% firmware, berpasangan:
%
%   varian    MATLAB host (parameter desain)  firmware (gain L untuk ESP32)
%   'baku'    sw_elo_baku.m                   elo_baku.h
%   'cepat'   sw_elo_cepat.m                  elo_cepat.h
%   'halus'   sw_elo_halus.m                  elo_halus.h
%
% Berkas firmware ada di Program-(Code)/Swing-Up-Kit-Pendulum/esp32_swingup/;
% kecocokan angka L di keduanya diperiksa sw_cek_elo_fw.m.
%
% Semua varian memakai struktur observer yang sama dan R dari varians
% kuantisasi encoder (xpc^2/12, thpc^2/12); hanya gainnya berbeda:
%
%   L = kgain * L_Riccati(qscale, qacc)
%   Q = qscale*diag([0 0 (qacc(1)*Ts)^2 (qacc(2)*Ts)^2])
%
% Pengali kgain perlu ada karena keluarga gain Riccati murni (kgain = 1)
% terbatas: waktu konvergensi galat minimumnya sekitar 32 ms (qscale 10..20)
% dan memburuk bila qscale digeser jauh ke bawah maupun ke atas, sedangkan
% lantai deraunya naik seiring qscale. Arah "lebih cepat" karena itu tidak
% tersedia di keluarga Riccati murni dan dicapai dengan kgain > 1.
%
% Angka tiap varian dipilih dengan sw_banding_elo.m (metrik T5/T2 observer
% terbuka, lantai derau, dan hasil kaskade tertutup); rincian dan tabelnya ada
% di sana dan di kepala masing-masing berkas sw_elo_<nama>.m.
cfg.eloSet = [sw_elo_baku(), sw_elo_cepat(), sw_elo_halus()];
cfg.eloVariant = 'baku';                  % 'baku' | 'cepat' | 'halus'
% Resolusi varian: field lama eloQscale/eloQacc tetap diisi supaya semua
% skrip yang sudah ada (sw_design, sw_cascade, st_cascade, ...) tidak berubah.
iElo = find(strcmp({cfg.eloSet.nama}, cfg.eloVariant), 1);
if isempty(iElo)
    error('sw_params: varian ELO "%s" tidak ada di cfg.eloSet', cfg.eloVariant);
end
cfg.eloName   = cfg.eloSet(iElo).nama;
cfg.eloQscale = cfg.eloSet(iElo).qscale;
cfg.eloQacc   = cfg.eloSet(iElo).qacc;
cfg.eloKgain  = cfg.eloSet(iElo).kgain;

%% 8. KOMPENSASI GESEK CART (feedforward berbasis tanda sinyal kendali)
cfg.ffMode  = 'sign';  % 'sign' | 'vel' | 'none'  (fase swing-up)
% Fase balance memakai bentuk kecepatan persamaan (15): ELO sudah memberi
% kecepatan berlatensi ~6 ms, sehingga alasan dokumen 6.3 menolak bentuk
% kecepatan (filter 20 ms) tidak berlaku. Diukur pada sw_sensitivitas.m.
cfg.ffModeBal = 'vel';
cfg.ffGain  = 1.0;     % 1 = pembatalan penuh Fk
cfg.ffSharp = 20;      % ketajaman tanh(k*u): pita transisi +-0,1 duty [1/duty]
cfg.ffBeq   = 1.0;     % 1 = redaman viskos cart ikut dikompensasi

%% 9. START-UP DAN ANTI-WINDUP
% Pendulum diam tepat di titik menggantung memberi phidot*cos(phi) = 0
% sehingga hukum energi menghasilkan u = 0. Pulsa kick singkat memecah
% simetri itu; arahnya bebas karena masalahnya simetris.
cfg.kick  = true;
cfg.uKick = 0.35;      % duty pulsa kick (sebelum feedforward & saturasi) [-]
cfg.Tkick = 0.030;     % lama pulsa kick [s]
% Soft start pompa energi: bobot 0 -> 1 selama cfg.Tramp.
cfg.Tramp = 0.400;     % lama ramp start-up pompa [s]
cfg.IintMax = 2.0;     % batas |integral galat energi| (anti-windup) [J.s]

%% 10. GAIN SWING-UP (model acuan cart berbatas + pelacak posisi)
% Hukum lengkap ada di sw_hukum_swingup.m. Dua lapis:
%   model acuan : a_pompa = sat((ke*dE + ki*int dE)*phidot*cos(phi), +-aPump)
%                 x_r'' = a_pompa - wRef^2*x_r - 2*zRef*wRef*x_r', |x_r| <= xRefMax
%   pelacak     : u = a_ref/B3 + kp*(x_r - x) + kd*(v_r - xdot)
% Nilai di bawah adalah hasil sw_design.m; sw_cascade.m memuat ulang dari
% hasil/desain_swingup.mat bila berkas itu ada.
G.ke = 8.00;   % [m/s^2/(J.rad/s)] gain proporsional galat energi (pompa)
G.ki = 0.050;  % [m/s^2/(J.s.rad/s)] gain integral galat energi (pompa)
G.aPump = 4.50; % [m/s^2] batas percepatan pompa
% Model acuan: osilator teredam dengan frekuensi wRef dan rasio redaman zRef.
% Tanpa penghalang, amplitudo lintasan acuan pada frekuensi alam pendulum
% kira-kira (4/pi)*aPump/(wn^2 - wRef^2) = 1,273*4,50/58,3 = 0,098 m.
% Karena 98 mm > xRefMax = 80 mm, batas acuan aktif mencekik pada setiap
% siklus: amplitudo cart ditentukan xRefMax, bukan oleh aPump.
G.wRef = 2.50; % [rad/s] frekuensi alam model acuan
G.zRef = 0.70; % [-] rasio redaman model acuan
G.xRefMax = 0.080;  % [m] batas |x_r|
G.barRef = 0.75;    % [-] pompa mulai memudar pada barRef*xRefMax = 60 mm
% Pelacak posisi cart: bandwidth sqrt(B3*kp) = sqrt(15,72*130) = 45,2 rad/s,
% rasio redaman B3*kd/(2*sqrt(B3*kp)) = 0,70.
G.kp = 130.0;  % [duty/m]
G.kd = 4.03;   % [duty/(m/s)]
% Batas duty total fase swing-up (pompa + pelacak).
G.uSwMax = 1.00;
end




