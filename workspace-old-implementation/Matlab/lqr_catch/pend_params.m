function P = pend_params()
%PEND_PARAMS Parameter model pendulum-cart Kit 2 beserta turunannya.
%
%   Nilai parameter berasal dari identifikasi (Analisis_Parameter_Model_
%   Pendulum_rev3 bagian 6.3) dan konvensi model pada
%   verifikasi_model_pendulum.m. Tidak ada parameter yang difit ulang di sini.
%
%   Konvensi sudut: phi diukur dari posisi TEGAK (upright); phi = 0 saat
%   pendulum tegak. Ini sama dengan theta pada paper sumber (theta = 0 saat
%   tegak), sehingga persamaan energi paper dapat dipakai langsung dengan
%   mengganti theta -> phi. Model nonlinier di sini memakai phi = theta - pi
%   bila theta diukur dari vertikal bawah, seperti di verifikasi_model_pendulum.m.
%
%   State  : z = [x; phi; xdot; phidot]
%   Input  : u = duty motor, -1..1; gaya aktuator F = ku*u
%   Satuan : SI (m, rad, s, kg, N).

P.M    = 0.320;        % massa cart + bagian translasi [kg]
P.m    = 0.175;        % massa pendulum [kg]
P.l    = 0.160;        % poros ke pusat massa pendulum [m]
P.L    = 0.320;        % panjang total pendulum [m]
P.g    = 9.81;         % gravitasi [m/s^2]
P.Mp   = 0.495;        % massa translasi total M+m [kg]
% Pilihan set plant lewat variabel lingkungan SKM_PLANT:
%   'rev5' (bawaan) : parameter usulan hasil refit 4 log firmware
%   'rev4'          : Tabel 9 laporan Analisis_Parameter_Model_Pendulum_rev4
%   'rev3'          : set yang dipakai desain LQR/swing-up sebelumnya
% Gain kontroler tidak berubah oleh pilihan ini.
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
P.Jp   = v(1);         % inersia pendulum terhadap poros [kg.m^2]
P.Bth  = v(2);         % redaman poros [N.m.s/rad]
P.Tk   = v(3);         % torsi gesek kering poros [N.m]
P.ku   = v(4);         % gaya aktuator per duty [N/duty]
P.Fk   = v(5);         % gesekan kinetik cart [N]
P.beq  = v(6);         % redaman cart [N.s/m]
P.Fs   = v(7);         % gaya breakaway statik cart [N]
P.setPlant = selPlant; % nama set yang dipakai
P.vs   = 0.02;         % skala penghalusan gesek cart [m/s]
P.ws   = 0.02;         % skala penghalusan gesek poros [rad/s]

% Besaran turunan yang sering dipakai
P.ml    = P.m*P.l;                     % [kg.m]
P.mgl   = P.m*P.g*P.l;                 % [N.m]
P.Delta = P.Mp*P.Jp - P.ml^2;          % determinan matriks massa
P.Estar = 2*P.mgl;                     % energi acuan upright [J]
P.u0    = P.Fs/P.ku;                   % duty untuk mengalahkan stiction [-]

% Batas operasi kit
P.relLen = 0.275;      % panjang rel ujung ke ujung [m]
P.xGeo   = P.relLen/2; % batas geometri titik tengah cart [m]
P.xLim   = 0.12;       % batas operasional |x| (auto-stop XLIM) [m]
P.uMax   = 1.0;        % saturasi duty [-]

% Skala gesek cart untuk studi sensitivitas (1 = nominal, model terverifikasi)
P.fricScale = 1.0;

% Gain feedforward gesekan Coulomb cart. LQR dirancang pada model linear
% (yang tidak memuat Fk), sehingga gaya gesek Coulomb diumpankan-balik
% (feedforward) dan dibatalkan: u_ff = ffGain*Fk*tanh(xdot/vs)/ku.
% ffGain = 0 berarti tanpa kompensasi, 1 = pembatalan penuh.
P.ffGain = 1.0;
end
