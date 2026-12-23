function A = parameter_alternatif()
%PARAMETER_ALTERNATIF Setelan, plant, dan daftar solusi yang dibandingkan.
%
%   A = PARAMETER_ALTERNATIF() mengumpulkan:
%     (a) setelan simulasi kaskade (Ts, nsub, Tmax, desimasi log),
%     (b) plant yang disimulasikan, kontroler, gain ELO, dan sembilan kondisi
%         awal yang sama dengan Matlab/swingup/simulasi_swingup.m,
%     (c) daftar solusi (D0, S1, S2, S3, S1+S2, S1-ELO, S3-ELO, S3@85,
%         S3@85-ELO), sapuan laju PDM, dan sapuan duty breakaway.
%
%   Tidak ada angka plant yang ditulis di sini: semuanya dari
%   Matlab/parameter_plant.m, Matlab/gain_swingup.m, Matlab/syarat_handover.m,
%   Matlab/lqr/hasil/desain_lqr.mat, dan Matlab/estimator/hasil/desain_elo.json.
%
%   Lihat juga MODULATOR_PDM, PLANT_U0, SIM_KASKADE_ALT, METRIK_ALT,
%   JALANKAN_ALTERNATIF.

akar = fileparts(fileparts(mfilename('fullpath')));      % .../Matlab
addpath(akar);
addpath(fullfile(akar, 'bersama'));
addpath(fullfile(akar, 'swingup'));
addpath(fullfile(akar, 'bandingkan_plant'));
addpath(fullfile(akar, 'estimator'));
% turunan_lokal.m (regresi polinomial lokal, tanpa toolbox) dipakai bersama
% dengan folder analisis; tidak ada angka plant di berkas itu.
addpath(fullfile(akar, 'analisis-amplitudo-cart-balance'));

A.akar         = akar;
A.folder_hasil = fullfile(akar, 'alternatif-solusi-amplitudo-cart', 'hasil');

% ------------------------- (a) setelan simulasi --------------------------
A.Ts    = 2e-3;    % periode kendali firmware [s]
A.nsub  = 2;       % sub-langkah RK4
A.Tmax  = 14.0;    % lama satu run [s] (sama dengan simulasi_swingup)
A.tdec  = 5;       % desimasi log = 100 Hz, sama dengan telemetri
A.W     = 9;       % jendela regresi lokal untuk turunan (90 ms @100 Hz)
% Jendela penilaian fase balance: transien handover dibuang, lalu butuh
% minimal A.TminBal detik agar periode ayunan masih terukur.
A.Tbuang   = 2.0;  % [s] setelah handover
A.TminBal  = 3.0;  % [s]

% ------------------------- (b) plant dan kontroler -----------------------
P = parameter_plant();
A.Pnom = P;                       % parameter NOMINAL untuk kontroler+estimator
A.G    = gain_swingup();
A.H    = syarat_handover();

fLqr = fullfile(akar, 'lqr', 'hasil', 'desain_lqr.mat');
if exist(fLqr, 'file')
    S = load(fLqr);
    A.K = S.K;
else
    [Al, Bl] = lin_model(P);
    Q = diag([1/0.12^2, 1/0.20^2, 1/0.50^2, 1/3.00^2]);
    A.K = lqr(Al, Bl, Q, 1);
end
A.K = A.K(:).';

% Plant yang disimulasikan: parameter nominal + kondisi stik. Ini model kit
% yang paling dekat dengan data (bandingkan_plant: oldS), dan kondisi stik
% itulah yang menimbulkan ayunan balance yang dianalisis.
Qp = P;
Qp.stik = true;  Qp.bx = Qp.beq;  Qp.b2 = 0;  Qp.vst = [];  Qp.taud = 0;
A.Pplant = Qp;

A.u0   = P.Fs / P.ku;      % duty breakaway nominal [-]
A.uKin = P.Fk / P.ku;      % duty gesek kinetik [-]

% Gain observer ELO varian baku (sama dengan elo_baku.h di firmware).
fElo = fullfile(akar, 'estimator', 'hasil', 'desain_elo.json');
if exist(fElo, 'file')
    E    = jsondecode(fileread(fElo));
    A.L  = reshape(E.L(1, :), 4, 2);
    A.namaElo = 'baku';
else
    error('parameter_alternatif:Elo', ...
        'Berkas %s belum ada; jalankan Matlab/estimator/desain_elo.m dulu.', fElo);
end

% Amplitudo ayunan cart yang TERUKUR di data lapangan, dipakai sebagai acuan
% pada sapuan duty breakaway. Dibaca dari keluaran folder analisis
% (hasil/analisis_amplitudo.json, medan p2pLogMedian) supaya tidak ada angka
% yang ditulis dua kali. NaN bila folder analisis belum dijalankan.
% Catatan: tidak memanggil muat_log/metrik_balance di sini karena ada
% MUAT_LOG.M lain di Matlab/bandingkan_plant/ yang namanya bentrok.
A.p2pLogMedian = NaN;
A.p2pLogMin    = NaN;
A.p2pLogMax    = NaN;
A.p2pLogN      = 0;
fAna = fullfile(akar, 'analisis-amplitudo-cart-balance', 'hasil', ...
    'analisis_amplitudo.json');
if exist(fAna, 'file')
    try
        J = jsondecode(fileread(fAna));
        A.p2pLogMedian = J.p2pLogMedian;
        A.p2pLogMin    = J.p2pLogMin;
        A.p2pLogMax    = J.p2pLogMax;
        A.p2pLogN      = J.p2pLogN;
    catch
        A.p2pLogMedian = NaN;
    end
end

% Sembilan kondisi awal desain (identik dengan simulasi_swingup.m baris 44-47)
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

% ------------------------- (c) daftar solusi -----------------------------
% Medan tiap solusi (lihat BUAT_SOLUSI di bawah):
%   ffGain    : pengali (Fk/ku) pada feedforward gesek cart
%   pdm       : true = duty direalisasikan sebagai deretan +-pdmAmp
%   modeAktif : mode yang dimodulasi (1 kick, 2 swing-up, 3 balance)
%   hold      : sampel per pembaruan modulator (1 = 500 Hz)
%   est       : 0 = beda hingga (bawaan firmware), 1 = ELO
%   L         : gain observer ELO 4x2 (dipakai bila est = 1)
%   uMax      : saturasi duty; sekaligus amplitudo pulsa PDM
ffS = P.Fs / P.Fk;                 % ffGain yang setara memakai Fs
S = buat_solusi('D0', 'baseline: PWM, FF (Fk/ku), EST 0', ...
        1, false, [], 1, 0, A.L, 1.00);
S(end+1) = buat_solusi('S1', 'PDM fase balance saja, EST 0', ...
        1, true, 3, 1, 0, A.L, 1.00);
S(end+1) = buat_solusi('S2', 'hanya FF diubah ke Fs/ku, EST 0', ...
        ffS, false, [], 1, 0, A.L, 1.00);
S(end+1) = buat_solusi('S3', 'PDM penuh (kick..balance), EST 0', ...
        1, true, [1 2 3], 1, 0, A.L, 1.00);
S(end+1) = buat_solusi('S1+S2', 'PDM balance + FF Fs/ku, EST 0', ...
        ffS, true, 3, 1, 0, A.L, 1.00);
S(end+1) = buat_solusi('S1-ELO', 'PDM balance + estimator ELO', ...
        1, true, 3, 1, 1, A.L, 1.00);
S(end+1) = buat_solusi('S3-ELO', 'PDM penuh + estimator ELO', ...
        1, true, [1 2 3], 1, 1, A.L, 1.00);
S(end+1) = buat_solusi('S3@u85', 'PDM penuh, UMAX 0,85, EST 0', ...
        1, true, [1 2 3], 1, 0, A.L, 0.85);
S(end+1) = buat_solusi('S3@u85-ELO', 'PDM penuh, UMAX 0,85, ELO', ...
        1, true, [1 2 3], 1, 1, A.L, 0.85);
% UMAX 0,85 yang hanya membatasi FASE BALANCE: amplitudo pulsa PDM 0,85
% tetapi saturasi perintah tetap 1,0, sehingga swing-up tetap punya otoritas
% penuh. Ini versi yang masuk akal bila tujuannya menurunkan puncak arus.
S(end+1) = buat_solusi('S1@u85', 'PDM balance saja, pulsa 0,85, swing-up penuh', ...
        1, true, 3, 1, 0, A.L, 1.00, 0.85);
A.solusi = S;

% Sapuan laju PDM untuk S1 (hold 1/2/4 = 500/250/125 Hz). Dijalankan terpisah
% karena tujuannya memilih rate, bukan menambah solusi baru.
R = buat_solusi('S1@500Hz', 'S1 laju PDM 500 Hz', 1, true, 3, 1, 0, A.L, 1.00);
R(end+1) = buat_solusi('S1@250Hz', 'S1 laju PDM 250 Hz', 1, true, 3, 2, 0, A.L, 1.00);
R(end+1) = buat_solusi('S1@125Hz', 'S1 laju PDM 125 Hz', 1, true, 3, 4, 0, A.L, 1.00);
A.sapuanRate = R;

% Sapuan duty breakaway: plant baseline, ku TIDAK diubah, hanya Fs yang
% diskalakan lewat PLANT_U0 supaya u0 = Fs/ku menjadi nilai di bawah.
% Uji ini hanya untuk menjawab "apakah duty breakaway kit lebih kecil daripada
% 0,699"; Matlab/parameter_plant.m TIDAK diubah.
A.u0Sapuan = [0.40 0.50 0.60 0.70 0.80 0.90];
end


% ======================================================================
function s = buat_solusi(nama, label, ffGain, pdm, modeAktif, hold, est, L, uMax, pdmAmp)
%BUAT_SOLUSI Satu entri daftar solusi dengan medan yang selalu lengkap.
%   pdmAmp : amplitudo pulsa PDM; bawaan = uMax (pakai seluruh rentang yang
%            diizinkan saturasi). Nilai lebih kecil menurunkan puncak duty
%            tanpa menurunkan saturasi perintah.
if nargin < 10 || isempty(pdmAmp), pdmAmp = uMax; end
s = struct('nama', nama, 'label', label, 'ffGain', ffGain, 'pdm', pdm, ...
           'modeAktif', modeAktif, 'hold', hold, 'est', est, 'L', L, ...
           'uMax', uMax, 'pdmAmp', pdmAmp, ...
           'pdmAktifMode', logical([any(modeAktif == 1), ...
                                    any(modeAktif == 2), ...
                                    any(modeAktif == 3)]));
end
