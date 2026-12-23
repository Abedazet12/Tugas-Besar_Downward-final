%% ANALISIS_ESTIMATOR_PDM
% Dua pertanyaan yang dijawab skrip ini:
%   (1) apakah telemetri memuat phi TERUKUR dan phi ESTIMASI sekaligus?
%   (2) apakah observer ELO menimbulkan tunda, atau galatnya hanya di awal?
%
% Data: lima log uji di Program-(Code)/Swing-Up-Kit-Pendulum_PDM/data/.
% Teori: dinamika galat observer untuk model linear `lin_model.m` dengan gain L
% dari firmware (elo_baku.h), yaitu e(k+1) = (Ad - L*C) e(k) bila model tepat.
%
% Keluaran: hasil/estimator.csv dan tabel di layar.

clc;

A  = parameter_pdm_kit();
Ts = 0.002;                    % periode kendali firmware [s]

% ---------------------- (1) isi kerangka telemetri -----------------------
% Kerangka 40 bita (README firmware bagian 4): 8 float32 =
%   xm, phim, xhat, phihat, xdot_hat, phidot_hat, u, dE
% Jadi phi TERUKUR dan phi ESTIMASI dua-duanya ada.
fprintf('=== (1) Isi telemetri ===\n');
fprintf('kerangka: xm, phim, xhat, phihat, xdot_hat, phidot_hat, u, dE (8 float32)\n');
fprintf('  xm, phim            : pengukuran encoder (terkuantisasi xpc, thpc)\n');
fprintf('  xhat, phihat, xdot_hat, phidot_hat : state estimasi yang dipakai kendali\n');
fprintf('pemetaan host (sw_fw_host.m) -> R: phim -> R.phim, phihat -> R.phi,\n');
fprintf('  jadi R.phi adalah ESTIMASI, bukan pengukuran. R.x/R.phi = estimasi.\n\n');

% ---------------------- (2) gain L dan dinamika galat --------------------
L = baca_L_elo(fullfile(fileparts(A.akar), 'Program-(Code)', ...
    'Swing-Up-Kit-Pendulum_PDM', 'esp32_swingup', 'elo_baku.h'));
[Ac, ~] = lin_model(A.P);
Ad = expm(Ac*Ts);
C  = [1 0 0 0; 0 1 0 0];
Mg = Ad - L*C;
rho = max(abs(eig(Mg)));
tauP = -Ts/log(rho);          % konstanta waktu galat observer [s]
n5   = log(0.05)/log(rho);    % jumlah sampel sampai galat <= 5 %

fprintf('=== (2) Dinamika galat ELO (varian baku, model tepat) ===\n');
fprintf('L dari elo_baku.h, Ts = %.0f ms\n', 1e3*Ts);
fprintf('rho(Ad - L*C) = %.4f per sampel -> tau = %.1f ms, T5 (galat <= 5%%) = %.0f ms\n', ...
    rho, 1e3*tauP, 1e3*n5*Ts);
fprintf('  setara pole kontinu %.1f Hz; beda fase untuk sinyal galat frekuensi f:\n', ...
    1/(2*pi*tauP));
for f = [0.3 1 3.2]
    fprintf('    f = %4.1f Hz: %+5.1f deg (%+.1f ms)\n', f, ...
        -atan(2*pi*f*tauP)*180/pi, -1000*atan(2*pi*f*tauP)/(2*pi*f));
end
fprintf('Catatan: ini laju REDAMAN galat, bukan tunda transportasi.\n\n');

% ---------------------- (3) inovasi dan tunda terukur -------------------
% PENTING - pasangan di dalam satu kerangka telemetri tidak sezaman:
%   esp32_swingup.ino baris 601 dan 614 memanggil
%       sw::step(xm, thm, t)  lalu  pushTele(xm, phim, t, fl)
%   jadi 'phim' = pengukuran pada langkah k, sedangkan 'phihat' = t.phi yang
%   diisi swingup_core.cpp baris 310 SESUDAH langkah (6) observer, yaitu
%   estimasi untuk langkah k+1. Untuk ELO (est=1) kerangka itu karena itu
%   memuat estimasi 1 langkah (2 ms) DI DEPAN pengukurannya; untuk estimator
%   beda hingga (est=0) observer dilewati dan zh[1] = pengukuran, sehingga
%   tidak ada selisih zaman. Tunda yang dilaporkan di sini sudah dikurangi
%   selisih zaman itu, jadi angkanya = tunda terhadap keadaan sebenarnya.
if ~exist(A.folder_hasil, 'dir'), mkdir(A.folder_hasil); end
fid = fopen(fullfile(A.folder_hasil, 'estimator.csv'), 'w');
fprintf(fid, ['log,est,e_x_mm,e_phi_mrad,e_x_bal_mm,e_phi_bal_mrad,' ...
    'tau_phi_ms,r_phi,tau_x_ms,r_x,tunda_phi_ms,tunda_x_ms\n']);

fprintf('=== (3) Inovasi terukur (pengukuran - estimasi) ===\n');
fprintf('%-16s %3s %9s %10s %9s %10s %8s %6s %8s %6s %8s\n', 'log', 'est', ...
    'e_x[mm]', 'e_phi[mrad]', 'e_x_bal', 'e_phi_bal', 'tau_phi', 'r', ...
    'tau_x', 'r', 'tunda');
for k = 1:numel(A.berkas)
    b = A.berkas(k);
    R = muat_log_pdm(fullfile(A.folder_data, [b.nama '.mat']));

    % Inovasi: pengukuran dikurangi estimasi. phim dibungkus ke +-pi.
    ex = R.xm - R.x;
    ep = wrap_pi(R.phim - R.phi);

    % Buang 1 s pertama (transien arm) untuk statistik keseluruhan.
    m  = R.t > R.t(1) + 1.0;
    iB = round(R.mode) == 3;
    e_x   = 1e3*sqrt(mean(ex(m).^2));
    e_phi = 1e3*sqrt(mean(ep(m).^2));
    e_xb   = 1e3*sqrt(mean(ex(iB).^2));
    e_phib = 1e3*sqrt(mean(ep(iB).^2));

    % Tunda terukur: bila estimasi tertinggal tau, inovasi = -tau*kecepatan.
    % Kecepatan acuan dihitung zero-phase dari pengukuran (turunan_lokal), jadi
    % tidak menambah tunda ke pengukuran.
    [~, wr] = turunan_lokal(unwrap(R.phim), A.W, Ts_telem(R));
    [~, vr] = turunan_lokal(R.xm, A.W, Ts_telem(R));
    tw = -(sum(ep(m).*wr(m))/sum(wr(m).^2));
    tx = -(sum(ex(m).*vr(m))/sum(vr(m).^2));
    rw = kor(ep(m), wr(m));
    rx = kor(ex(m), vr(m));

    % Kurangi selisih zaman 1 langkah kendali (hanya untuk ELO).
    if R.est == 1
        tundaw = tw - Ts;
        tundax = tx - Ts;
    else
        tundaw = NaN; tundax = NaN;
    end

    fprintf('%-16s %3.0f %9.3f %10.2f %9.3f %10.2f %+8.2f %6.2f %+8.2f %6.2f %+8.2f\n', ...
        R.nama, R.est, e_x, e_phi, e_xb, e_phib, 1e3*tw, rw, 1e3*tx, rx, 1e3*tundaw);
    fprintf(fid, '%s,%.0f,%.4f,%.3f,%.4f,%.3f,%+.3f,%+.3f,%+.3f,%+.3f,%+.3f,%+.3f\n', ...
        R.nama, R.est, e_x, e_phi, e_xb, e_phib, 1e3*tw, rw, 1e3*tx, rx, ...
        1e3*tundaw, 1e3*tundax);
end
fclose(fid);
fprintf('\ntau      = koefisien regresi inovasi terhadap kecepatan pada pasangan\n');
fprintf('           apa adanya di log (1 langkah = 2 ms di depan untuk ELO).\n');
fprintf('tunda    = tau - 2 ms = tunda ESTIMASI terhadap keadaan sebenarnya.\n');
fprintf('LSB encoder: cart %.1f um, sudut %.2f mrad (= %.2f deg)\n', ...
    1e6*A.P.xpc, 1e3*A.P.thpc, rad2deg(A.P.thpc));
fprintf('selesai: %s\n', fullfile(A.folder_hasil, 'estimator.csv'));

% =========================================================================
function Ts = Ts_telem(R)
%TS_TELEM Periode sampel telemetri [s].
Ts = median(diff(R.t));
end

function r = kor(a, b)
%KOR Korelasi dua vektor kolom tanpa toolbox.
a = a - mean(a); b = b - mean(b);
r = sum(a.*b)/sqrt(sum(a.^2)*sum(b.^2));
end

function L = baca_L_elo(berkas)
%BACA_L_ELO Baca matriks L dari header firmware (satu sumber angka).
txt = fileread(berkas);
tok = regexp(txt, 'ELO_L\[4\]\[2\]\s*=\s*\{(.*?)\};', 'tokens', 'once');
if isempty(tok)
    error('analisis_estimator_pdm:BacaL', 'Blok ELO_L tidak ditemukan di %s.', berkas);
end
v = regexp(tok{1}, '[-+]?\d*\.?\d+(?:[eE][-+]?\d+)?', 'match');
v = str2double(v);
if numel(v) ~= 8
    error('analisis_estimator_pdm:BacaL', 'ELO_L harus 8 angka; didapat %d.', numel(v));
end
% Berkas ditulis baris per baris: [x; phi] tiap baris, jadi 4x2.
L = reshape(v, 2, 4).';
end
