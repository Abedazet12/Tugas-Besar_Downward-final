%% USUL_ELO
% Menakar varian observer ELO firmware terhadap dua hal yang bertentangan:
%   (a) galat model (gesekan statik) yang menggerakkan inovasi, dan
%   (b) derau kuantisasi encoder yang digandakan oleh gain L.
%
% Skor yang dipakai: "dither duty" = |K(3)|*dv + |K(4)|*dw, yaitu bagian duty
% yang dibangkitkan oleh galat estimasi kecepatan, dengan besar inovasi diambil
% dari DATA (bukan dari asumsi desain R = xpc^2/12):
%   sigma_inov x   = 3,5 count = 0,147 mm     (terukur di fase balance)
%   sigma_inov phi = 0,47 count = 0,74 mrad
% Rujukan: angka desain dari Matlab/estimator/{varian_elo,elo_gain}.m dan
% hasil/desain_elo.txt; K dari Matlab/analisis-pdm-kit/parameter_pdm_kit.m.
%
% Keluaran: hasil/usul_elo.txt dan hasil/fig9_elo_tradeoff.png
%
% Jalankan dari folder ini: usul_elo

clc; close all;

A = parameter_pdm_kit();
addpath(fullfile(A.akar, 'estimator'));       % varian_elo, elo_gain
if ~exist(A.folder_hasil, 'dir'), mkdir(A.folder_hasil); end

P   = A.P;
Ts  = 0.002;                                   % periode kendali firmware [s]
cfg = struct('Ts', Ts, 'xpc', P.xpc, 'thpc', P.thpc);

% Inovasi terukur (dari analisis_estimator_pdm; lihat hasil/estimator.csv)
sig_x   = 0.147e-3;                            % RMS inovasi posisi [m]
sig_phi = 0.74e-3;                             % RMS inovasi sudut [rad]

fid = fopen(fullfile(A.folder_hasil, 'usul_elo.txt'), 'w');
cetak = @(varargin) fprintf(fid, varargin{:});

fprintf('=== UKURAN MASALAH ===\n');
fprintf('asumsi desain R: sigma x = %.1f um (%.2f count), sigma phi = %.2f mrad (%.2f count)\n', ...
    1e6*sqrt(cfg.xpc^2/12), sqrt(1/12), 1e3*sqrt(cfg.thpc^2/12), sqrt(1/12));
fprintf('terukur        : sigma x = %.1f um (%.2f count), sigma phi = %.2f mrad (%.2f count)\n', ...
    1e6*sig_x, sig_x/P.xpc, 1e3*sig_phi, sig_phi/P.thpc);
fprintf('-> inovasi posisi %.0fx lebih besar dari derau yang diasumsikan filter,\n', ...
    sig_x/sqrt(cfg.xpc^2/12));
fprintf('   jadi L saat ini menyetel penguatan untuk pengukuran yang jauh lebih bersih.\n\n');

% ---------------------- varian firmware ---------------------------------
V = varian_elo();
fprintf('=== VARIAN FIRMWARE (gain dari elo_gain.m) ===\n');
fprintf('%-8s %8s %8s %7s %6s %10s %10s %10s %10s\n', 'varian', 'L31', 'L42', ...
    'rho', 'T5[ms]', 'kick x', 'kick phi', 'dither', 'dither_ku');
fprintf('%-8s %8s %8s %7s %6s %10s %10s %10s %10s\n', '', '[1/s]', '[1/s]', ...
    '[-]', '', '[mm/s/ct]', '[mrad/s/ct]', '[duty]', '[N]');
cetak('=== VARIAN FIRMWARE ===\n');
cetak('%-8s %8s %8s %7s %6s %10s %10s %10s\n', 'varian', 'L31', 'L42', 'rho', ...
    'T5[ms]', 'kick x', 'kick phi', 'dither');

res = struct('nama', {}, 'L31', {}, 'L42', {}, 'rho', {}, 'T5', {}, 'dither', {}, 'kgain', {});
for k = 1:numel(V)
    [L, info] = elo_gain(P, V(k), cfg);
    [dith, kickx, kickp] = skor(L, A, sig_x, sig_phi, P);
    T5 = 1e3*Ts*log(0.05)/log(info.rhoUp);
    res(end+1) = struct('nama', V(k).nama, 'L31', L(3,1), 'L42', L(4,2), ...
        'rho', info.rhoUp, 'T5', T5, 'dither', dith, 'kgain', V(k).kgain); %#ok<SAGROW>
    fprintf('%-8s %8.1f %8.1f %7.3f %6.0f %10.2f %10.2f %10.3f %10.3f\n', ...
        V(k).nama, L(3,1), L(4,2), info.rhoUp, T5, kickx, kickp, dith, dith*P.ku);
    cetak('%-8s %8.1f %8.1f %7.3f %6.0f %10.2f %10.2f %10.3f\n', ...
        V(k).nama, L(3,1), L(4,2), info.rhoUp, T5, kickx, kickp, dith);
end
fprintf('\n');
fprintf('kick     = kecepatan yang disuntikkan satu count inovasi (L*xpc, L*thpc)\n');
fprintf('dither   = |K3|*kick_x*sig_x + |K4|*kick_phi*sig_phi  (bagian duty dari galat estimasi)\n');
fprintf('dither_ku= dither dalam gaya [N]; bandingkan Fk = %.2f N, Fs - Fk = %.2f N\n', ...
    P.Fk, P.Fs - P.Fk);

% ---------------------- sapuan qscale (keluarga gain) -------------------
qL = logspace(-1.6, 1.3, 19);
dsw = nan(size(qL)); T5sw = nan(size(qL)); rsw = nan(size(qL));
for k = 1:numel(qL)
    v = struct('nama', 'sapuan', 'qscale', qL(k), 'qacc', [1.0 3.0], 'kgain', 1.0);
    [L, info] = elo_gain(P, v, cfg);
    [dsw(k), ~, ~] = skor(L, A, sig_x, sig_phi, P);
    T5sw(k) = 1e3*Ts*log(0.05)/log(info.rhoUp);
    rsw(k)  = info.rhoUp;
end

fig = figure('Visible', 'off', 'Color', 'w', 'Position', [100 60 900 560]);
semilogy(T5sw, dsw, 'k.-'); hold on;
for k = 1:numel(res)
    semilogy(res(k).T5, res(k).dither, 'o', 'MarkerSize', 10, 'LineWidth', 1.6);
    text(res(k).T5 + 2.5, res(k).dither*1.10, res(k).nama, 'FontSize', 10);
end
yline(0.17, 'r--');
text(21, 0.19, 'terukur dari log: 0,17 duty', 'Color', 'r', 'FontSize', 9);
grid on; xlim([20 140]);
xlabel('T5 = waktu galat <= 5 % [ms]');
ylabel('dither duty dari galat estimasi [-]');
title('Kompromi ELO: kecepatan konvergensi vs derau duty yang disuntikkan');
exportgraphics(fig, fullfile(A.folder_hasil, 'fig9_elo_tradeoff.png'), 'Resolution', 140);
close(fig);

% ---------------------- ringkasan usul ---------------------------------
fprintf('\n=== USUL, urut dari termurah ===\n');
fprintf('1. Coba ELO 2 (halus) lebih dulu: perintah serial, tanpa kompilasi ulang.\n');
fprintf('   dither turun dari %.2f ke %.2f duty (%.0fx), T5 melambat %.0f -> %.0f ms.\n', ...
    res(1).dither, res(3).dither, res(1).dither/res(3).dither, res(1).T5, res(3).T5);
fprintf('2. Perbaiki model gesek: inovasi %.2f count menunjukkan model meleset ~%.1f N,\n', ...
    sig_x/P.xpc, res(1).dither*P.ku);
fprintf('   sekelas Fs - Fk = %.2f N yang tidak dimodelkan saat cart menempel.\n', P.Fs - P.Fk);
fprintf('3. Kalau masih perlu, geser R ke inovasi terukur lalu hitung ulang L\n');
fprintf('   (setara menggeser qscale ke ~0,1-0,3), atau tambah kecepatan beda hingga\n');
fprintf('   sebagai kanal pengukuran kedua.\n');
fclose(fid);
fprintf('\nselesai: %s\n', fullfile(A.folder_hasil, 'usul_elo.txt'));

% =========================================================================
function [dith, kickx, kickp] = skor(L, A, sig_x, sig_phi, P)
%SKOR Dither duty dan suntikan kecepatan per count inovasi.
kickx = 1e3 * L(3,1) * P.xpc;          % [mm/s per count]
kickp = 1e3 * L(4,2) * P.thpc;         % [mrad/s per count]
dv = L(3,1) * sig_x;                   % [m/s]
dw = L(4,2) * sig_phi;                 % [rad/s]
dith = abs(A.K(3))*dv + abs(A.K(4))*dw;
end
