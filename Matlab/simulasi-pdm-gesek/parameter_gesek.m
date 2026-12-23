function A = parameter_gesek()
%PARAMETER_GESEK Setelan studi: PDM frekuensi tinggi x model gesek dua suku.
%
%   A = PARAMETER_GESEK() mengumpulkan
%     (a) setelan simulasi (Ts, nsub, Tmax, desimasi log, jendela metrik),
%     (b) plant nominal, kontroler (K LQR, G swing-up, H handover, L ELO),
%     (c) tiga tingkat model gesek yang bisa dipilih,
%     (d) daftar skenario yang dibandingkan (PWM / PDM balance / PDM penuh,
%         carrier 500 / 2000 / 5000 Hz, model gesek di kontroler sama atau
%         tidak dengan plant),
%     (e) sembilan kondisi awal desain.
%
%   TIDAK ada angka plant baru di sini: parameter dasar dari
%   Matlab/parameter_plant.m, gain swing-up dari Matlab/gain_swingup.m, syarat
%   handover dari Matlab/syarat_handover.m, K dari Matlab/lqr/hasil, L dari
%   Matlab/estimator/hasil/desain_elo.json. Satu-satunya angka baru adalah
%   A.vst (skala kecepatan Stribeck) dan batas atas carrier yang disimulasikan.
%
%   Tingkat model gesek (medan .gesek pada skenario):
%     'satu'  : Ff = Fk*tanh(v/vs)                       (plant_deriv asli)
%     'satuS' : sama + kondisi stik (cart tertahan bila |ku*u| <= Fs dan diam)
%               -> plant 'oldS' pada Matlab/bandingkan_plant/plant_varian.m,
%                  yaitu plant yang menghasilkan D0 = 34,9 mm di studi lama
%     'dua'   : Stribeck (Fk + (Fs-Fk)*exp(-(v/vst)^2))*tanh(v/vs) + kondisi
%               stik. Ini "dua suku" yang dimaksud: suku Fs di dekat v = 0 dan
%               suku Fk saat meluncur, dengan transisi selebar vst.
%
%   Lihat juga SIM_KASKADE_GESEK, METRIK_GESEK, JALANKAN_GESEK.

akar = fileparts(fileparts(mfilename('fullpath')));      % .../Matlab
addpath(akar);
addpath(fullfile(akar, 'bersama'));
addpath(fullfile(akar, 'swingup'));
addpath(fullfile(akar, 'bandingkan_plant'));
addpath(fullfile(akar, 'estimator'));
addpath(fullfile(akar, 'alternatif-solusi-amplitudo-cart'));   % modulator_pdm, metrik_alt
addpath(fullfile(akar, 'analisis-amplitudo-cart-balance'));    % turunan_lokal

A.akar         = akar;
A.folder_hasil = fullfile(akar, 'simulasi-pdm-gesek', 'hasil');

% ------------------------- (a) setelan simulasi --------------------------
A.Ts   = 2e-3;     % periode kendali firmware [s]
A.nsub = 2;        % sub-langkah RK4 di dalam satu langkah plant
A.Tmax = 11.0;     % lama satu run [s]
A.tdec = 5;        % desimasi log = 100 Hz (sama dengan telemetri kit)
A.W    = 9;        % jendela regresi lokal untuk turunan [sampel]
A.Tbuang  = 1.5;   % transien handover yang dibuang [s]
A.TminBal = 3.0;   % jendela balance minimal agar metrik dianggap sah [s]
A.uMax = 1.00;     % saturasi duty sekaligus amplitudo pulsa PDM (tetap 1,0)

% ------------------------- (b) plant dan kontroler -----------------------
P = parameter_plant();
A.Pnom = P;
A.G    = gain_swingup();
A.H    = syarat_handover();

fLqr = fullfile(akar, 'lqr', 'hasil', 'desain_lqr.mat');
if exist(fLqr, 'file')
    S = load(fLqr);  A.K = S.K;
else
    [Al, Bl] = lin_model(P);
    Q = diag([1/0.12^2, 1/0.20^2, 1/0.50^2, 1/3.00^2]);
    A.K = lqr(Al, Bl, Q, 1);
end
A.K = A.K(:).';

fElo = fullfile(akar, 'estimator', 'hasil', 'desain_elo.json');
if ~exist(fElo, 'file')
    error('parameter_gesek:Elo', 'Jalankan Matlab/estimator/desain_elo.m dulu.');
end
E = jsondecode(fileread(fElo));
A.L = reshape(E.L(1, :), 4, 2);      % varian baku (elo_baku.h)

A.u0   = P.Fs / P.ku;               % duty breakaway nominal [-]
A.uKin = P.Fk / P.ku;               % duty gesek kinetik [-]

% ------------------------- (c) tingkat model gesek -----------------------
% vst = skala kecepatan Stribeck [m/s]. 5 mm/s dipilih supaya transisi
% Fs -> Fk selesai di bawah 10 mm/s, yaitu di bawah kecepatan kerja cart fase
% balance (RMS 60 mm/s) tetapi di atas derau kecepatan estimator. Angka ini
% BELUM diidentifikasi dari data; ia parameter yang harus dicari di bangku
% (uji creep di sekitar breakaway), karena itu disimpan di satu tempat.
A.vst = 0.005;
A.gesek = {'satu', 'satuS', 'dua'};

% ------------------------- (d) daftar skenario ---------------------------
% K (langkah modulator per periode kendali) = fpdm*Ts; K = 1 berarti carrier
% sama dengan laju kendali (perilaku firmware sekarang).
S = [];
S = tambah(S, A, 'PWM-satuS', 'PWM, gesek satu suku + stik (baseline studi lama)', ...
    'satuS', 'off', 0, 0, 'satu');
S = tambah(S, A, 'PWM-dua', 'PWM, plant gesek dua suku', ...
    'dua', 'off', 0, 0, 'satu');
S = tambah(S, A, 'PWM-duaM', 'PWM, plant dua suku, model kontroler dua suku', ...
    'dua', 'off', 0, 0, 'dua');
S = tambah(S, A, 'BAL-500', 'PDM balance saja, carrier 500 Hz', ...
    'dua', 'bal', 500, 0, 'satu');
S = tambah(S, A, 'FULL-500', 'PDM penuh, carrier 500 Hz (seperti di kit)', ...
    'dua', 'full', 500, 0, 'satu');
S = tambah(S, A, 'BAL-2k', 'PDM balance saja, carrier 2 kHz', ...
    'dua', 'bal', 2000, 0, 'satu');
S = tambah(S, A, 'FULL-2k', 'PDM penuh, carrier 2 kHz', ...
    'dua', 'full', 2000, 0, 'satu');
S = tambah(S, A, 'BAL-5k', 'PDM balance saja, carrier 5 kHz', ...
    'dua', 'bal', 5000, 0, 'satu');
S = tambah(S, A, 'FULL-5k', 'PDM penuh, carrier 5 kHz', ...
    'dua', 'full', 5000, 0, 'satu');
S = tambah(S, A, 'FULL-2kM', 'PDM penuh 2 kHz, model kontroler dua suku', ...
    'dua', 'full', 2000, 0, 'dua');
S = tambah(S, A, 'BAL-2kM', 'PDM balance 2 kHz, model kontroler dua suku', ...
    'dua', 'bal', 2000, 0, 'dua');
A.skenario = S;

% ------------------------- (e) kondisi awal ------------------------------
th0 = [-10 -5 0 5 10] * pi/180;
Z0  = [zeros(1,5); th0 - pi; zeros(1,5); zeros(1,5)];
Z0  = [Z0, [0; -pi+0.02; 0; 0.30], [0; -pi-0.02; 0; -0.30], ...
            [ 0.030; -pi; 0; 0], [-0.030; -pi; 0; 0]];
A.Z0  = Z0;
A.nIC = size(Z0, 2);
nama = cell(1, A.nIC);
for i = 1:5
    nama{i} = sprintf('x0=0, phi0=%+d deg', round(th0(i)*180/pi));
end
nama{6} = 'phi0=178,9 deg, phidot=0,30';
nama{7} = 'phi0=-178,9 deg, phidot=-0,30';
nama{8} = 'x0=+30 mm, hanging';
nama{9} = 'x0=-30 mm, hanging';
A.namaIC = nama;
end


% ======================================================================
function S = tambah(S, A, nama, label, gesek, pdm, fpdm, est, modelGesek)
%TAMBAH Satu skenario lengkap: plant, model kontroler, dan setelan modulator.
P = A.Pnom;

% --- plant yang disimulasikan -------------------------------------------
Pp = P;
Pp.stik = ~strcmp(gesek, 'satu');
Pp.bx   = Pp.beq;
Pp.b2   = 0;
Pp.taud = 0;
if strcmp(gesek, 'dua')
    Pp.vst = A.vst;
else
    Pp.vst = [];
end

% --- model di dalam kontroler/estimator ---------------------------------
Pm = P;
Pm.stik = false;         % plant_deriv tidak memakai kondisi stik
Pm.bx   = Pm.beq;
Pm.b2   = 0;
Pm.taud = 0;
if strcmp(modelGesek, 'dua')
    Pm.vst = A.vst;
else
    Pm.vst = [];
end

% --- mode yang dimodulasi dan jumlah langkah modulator per periode ------
switch pdm
    case 'off',  pdmAktif = false(1, 3);
    case 'bal',  pdmAktif = [false false true];
    otherwise,   pdmAktif = true(1, 3);
end
K = max(1, round(fpdm * A.Ts));

s = struct('nama', nama, 'label', label, 'gesek', gesek, ...
           'modelGesek', modelGesek, 'pdmOn', ~strcmp(pdm, 'off'), ...
           'pdmMode', pdm, 'pdmAktif', pdmAktif, 'fpdm', fpdm, ...
           'K', K, 'est', est, 'Pplant', Pp, 'Pmodel', Pm);
S = [S, s];
end
