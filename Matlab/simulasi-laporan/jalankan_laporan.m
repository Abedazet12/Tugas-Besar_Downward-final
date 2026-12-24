%JALANKAN_LAPORAN Simulasi final untuk Bagian III-B laporan.
%
%   Menjalankan sembilan kondisi awal untuk studi balance (LQR) dan sembilan
%   kondisi awal untuk sistem lengkap, masing-masing dengan estimator beda
%   hingga dan ELO baku. Plant nominal, pengukuran terkuantisasi, periode
%   kendali 2 ms, dan rinisan PDM 2 kHz dipakai pada semua run.
%
%   Jalankan dari folder mana pun:
%       run(fullfile('Matlab','simulasi-laporan','jalankan_laporan.m'))
%
%   Keluaran: hasil/simulasi_laporan.mat, ringkasan_laporan.txt,
%   ringkasan_laporan.json, dan fig/fig_balance.png, fig/fig_lengkap.png.

clear; clc; close all;

here = fileparts(mfilename('fullpath'));
addpath(here);
A = parameter_laporan();
outDir = A.folder_hasil;
figDir = fullfile(outDir, 'fig');
if ~exist(outDir,'dir'), mkdir(outDir); end
if ~exist(figDir,'dir'), mkdir(figDir); end

% Sembilan kondisi awal, dua estimator.
B = cell(2,9);  C = cell(2,9);
tic;
for e = 0:1
    for j = 1:9
        B{e+1,j} = sim_laporan(A, 'balance', j, e);
        fprintf('balance %-3s %d/9: ok=%d settle=%.3f s max|x|=%.1f mm max|phi|=%.1f deg\n', ...
            A.namaEst{e+1}, j, B{e+1,j}.ok, B{e+1,j}.settleTime, ...
            1e3*B{e+1,j}.maxX, rad2deg(B{e+1,j}.maxPhi));
    end
end
for e = 0:1
    for j = 1:9
        C{e+1,j} = sim_laporan(A, 'lengkap', j, e);
        fprintf('lengkap %-3s %d/9: tHand=%s ok=%d max|x|=%.1f mm max|phi|=%.1f deg rmsU=%.3f\n', ...
            A.namaEst{e+1}, j, string(C{e+1,j}.tHand), C{e+1,j}.ok, ...
            1e3*C{e+1,j}.maxX, rad2deg(C{e+1,j}.maxPhi), C{e+1,j}.rmsU);
    end
end
fprintf('Simulasi selesai dalam %.1f s.\n', toc);

% --------------------------------------------------------------- agregat
S = struct();
S.balance.nOk = zeros(1,2);
S.balance.meanSettle = zeros(1,2);
S.balance.maxSettle = zeros(1,2);
S.balance.maxX = zeros(1,2);
S.balance.maxPhi = zeros(1,2);
S.balance.rmsXdotErr = zeros(1,2);
S.balance.rmsPhidotErr = zeros(1,2);
S.complete.nHand = zeros(1,2);
S.complete.nOk = zeros(1,2);
S.complete.tHand = nan(2,9);
S.complete.tHandMean = zeros(1,2);
S.complete.tHandStd = zeros(1,2);
S.complete.maxXMean = zeros(1,2);
S.complete.maxXWorst = zeros(1,2);
S.complete.maxPhiMean = zeros(1,2);
S.complete.maxPhiWorst = zeros(1,2);
S.complete.rmsUMean = zeros(1,2);
S.complete.rmsUworst = zeros(1,2);

for e = 1:2
    rb = B(e,:);
    S.balance.nOk(e) = sum(cellfun(@(r) r.ok, rb));
    st = cellfun(@(r) r.settleTime, rb);
    S.balance.meanSettle(e) = mean(st);
    S.balance.maxSettle(e) = max(st);
    S.balance.maxX(e) = max(cellfun(@(r) r.maxX, rb));
    S.balance.maxPhi(e) = max(cellfun(@(r) r.maxPhi, rb));
    S.balance.rmsXdotErr(e) = mean(cellfun(@(r) r.rmsXdotErr, rb));
    S.balance.rmsPhidotErr(e) = mean(cellfun(@(r) r.rmsPhidotErr, rb));

    rc = C(e,:);
    th = cellfun(@(r) r.tHand, rc);
    S.complete.tHand(e,:) = th;
    S.complete.nHand(e) = sum(~isnan(th));
    S.complete.nOk(e) = sum(cellfun(@(r) r.ok, rc));
    S.complete.tHandMean(e) = mean(th(~isnan(th)));
    S.complete.tHandStd(e) = std(th(~isnan(th)));
    mx = cellfun(@(r) r.maxX, rc);
    mp = cellfun(@(r) r.maxPhi, rc);
    mu = cellfun(@(r) r.rmsU, rc);
    S.complete.maxXMean(e) = mean(mx);
    S.complete.maxXWorst(e) = max(mx);
    S.complete.maxPhiMean(e) = mean(mp);
    S.complete.maxPhiWorst(e) = max(mp);
    S.complete.rmsUMean(e) = mean(mu);
    S.complete.rmsUworst(e) = max(mu);
end
S.balance.ic = A.X0;
S.complete.ic = A.Z0;

fid = fopen(fullfile(outDir,'ringkasan_laporan.txt'),'w');
fprintf(fid,'SIMULASI FINAL BAGIAN III-B\n');
fprintf(fid,'Plant nominal parameter_plant.m; Ts = %.1f ms; PDM %d Hz (%d pulsa/perioda)\n', ...
    1e3*A.Ts, A.fpdm, A.Kpdm);
fprintf(fid,'Feedforward Coulomb saja; trigger tanpa syarat cart; estimator FD dan ELO baku.\n\n');
fprintf(fid,'BALANCE: x0 {-20,0,20} mm, phi0 {-0.15,0,0.15} rad, diam.\n');
fprintf(fid,'  estimator  ok  settle rata-rata [s]  settle maks [s]  max|x| [mm]  max|phi| [deg]  RMS e_xdot [mm/s]  RMS e_phidot [rad/s]\n');
for e = 1:2
    fprintf(fid,'  %-9s %d/9 %10.3f %18.3f %14.1f %16.1f %19.2f %21.4f\n', ...
        A.namaEst{e}, S.balance.nOk(e), S.balance.meanSettle(e), ...
        S.balance.maxSettle(e), 1e3*S.balance.maxX(e), rad2deg(S.balance.maxPhi(e)), ...
        1e3*S.balance.rmsXdotErr(e), S.balance.rmsPhidotErr(e));
end
fprintf(fid,'\nLENGKAP: sembilan kondisi awal desain swing-up, Tmax = %.0f s.\n', A.Tmax);
fprintf(fid,'  estimator  handover  capture  mean tHand [s]  std [s]  mean max|x| [mm]  worst max|x| [mm]  mean max|phi| [deg]  worst [deg]  RMS u rata-rata  worst\n');
for e = 1:2
    fprintf(fid,'  %-9s %d/9 %d/9 %13.3f %8.3f %18.1f %19.1f %20.1f %12.1f %17.3f %8.3f\n', ...
        A.namaEst{e}, S.complete.nHand(e), S.complete.nOk(e), ...
        S.complete.tHandMean(e), S.complete.tHandStd(e), ...
        1e3*S.complete.maxXMean(e), 1e3*S.complete.maxXWorst(e), ...
        rad2deg(S.complete.maxPhiMean(e)), rad2deg(S.complete.maxPhiWorst(e)), ...
        S.complete.rmsUMean(e), S.complete.rmsUworst(e));
end
fprintf(fid,'\nWaktu handover per kondisi awal [s]:\n');
for j = 1:9
    fprintf(fid,'  IC %d: FD %.4f, ELO %.4f\n', j, ...
        S.complete.tHand(1,j), S.complete.tHand(2,j));
end
fprintf(fid,'\nRMS e_xdot seluruh run balance (mm/s): FD %.2f, ELO %.2f\n', ...
    1e3*S.balance.rmsXdotErr(1), 1e3*S.balance.rmsXdotErr(2));
fprintf(fid,'RMS e_phidot seluruh run balance (rad/s): FD %.3f, ELO %.3f\n', ...
    S.balance.rmsPhidotErr(1), S.balance.rmsPhidotErr(2));
fclose(fid);

fidj = fopen(fullfile(outDir,'ringkasan_laporan.json'),'w');
fprintf(fidj,'%s',jsonencode(S,'PrettyPrint',true));
fclose(fidj);

save(fullfile(outDir,'simulasi_laporan.mat'),'A','B','C','S','-v7.3');

% ------------------------------------------------------------- gambar
gambar_laporan(A, B, C, S, figDir);

fprintf('jalankan_laporan: selesai.\n');
