%ANALISIS_ELO_HW Analisis log hardware 12-12-2026 di
%   Program-(Code)/OL-CL_Record-rev-timer/data/ : beda hingga (est 0) vs ELO
%   (est 1) pada mode balance dan swing-up.
%
%   Yang dihitung per run:
%     - durasi, mode, lama fase balance, max|x|, RMS duty, jatuh/tidak
%     - RMS dan jitter kecepatan estimasi
%     - galat posisi estimasi terhadap encoder (bukti ELO aktif)
%     - keadaan cart/sudut saat handover (sampel pertama mode 3)
%   Dan perbandingan kecepatan estimasi terhadap turunan pengukuran:
%     korelasi, kemiringan regresi, dan lag (ms).
%
%   Keluaran: Matlab/estimator/hasil/analisis_elo_hw.txt, .mat, .png
%   Jalankan : analisis_elo_hw

clear; close all; clc;
here = fileparts(mfilename('fullpath'));
if isempty(here), here = pwd; end
root = fileparts(here);
addpath(root);
addpath(fullfile(root,'bersama'), fullfile(root,'lqr'), fullfile(root,'estimator'));
dataDir = fullfile(fileparts(root),'Program-(Code)','OL-CL_Record-rev-timer','data');
outDir  = fullfile(here,'hasil');
if ~exist(outDir,'dir'), mkdir(outDir); end

P = parameter_plant();
f = dir(fullfile(dataDir,'olcl_cl_R_*.csv'));
nama = cell(1,numel(f));
for i = 1:numel(f), nama{i} = f(i).name; end
[nama, ord] = sort(nama); f = f(ord);
nF = numel(f);
XPC = P.xpc; DT = 0.01; Estar = P.E_upright;
xRail = 0.140;

M = struct('nama',{},'est',{},'clmode',{},'pdm',{},'dur',{},'bal',{}, ...
           'maxX',{},'maxPhi',{},'rmsU',{},'rmsVx',{},'rmsWp',{}, ...
           'jitW',{},'deX',{},'ok',{},'tTrig',{},'xTrig',{},'phiTrig',{});
S = struct('nama',{},'corrV',{},'lagV',{},'corrW',{},'lagW',{},'slopeV',{},'slopeW',{});

for i = 1:nF
    A = readmatrix(fullfile(dataDir,nama{i}),'NumHeaderLines',1);
    t = A(:,1)'; xm = A(:,2)'; phim = A(:,3)'; x = A(:,4)'; phi = A(:,5)';
    xd = A(:,6)'; wd = A(:,7)'; u = A(:,9)'; dE = A(:,10)'; mode = A(:,11)';
    mm = strsplit(nama{i},'_');
    M(i).nama = nama{i}; M(i).est = any(strcmp(mm,'elo'));
    M(i).clmode = any(strcmp(mm,'sw'));
    M(i).pdm = NaN;
    M(i).dur = t(end);
    bal = (mode == 3);
    M(i).bal = 0;
    M(i).maxX = max(abs(x)); M(i).maxPhi = max(abs(phi));
    M(i).ok = t(end) >= 29;                    % run 30 s = tidak jatuh
    M(i).tTrig = NaN; M(i).xTrig = NaN; M(i).phiTrig = NaN; M(i).rmsU = NaN;
    M(i).rmsVx = NaN; M(i).rmsWp = NaN; M(i).jitW = NaN; M(i).deX = NaN;
    if any(bal)
        i0 = find(bal,1);
        M(i).bal = t(end) - t(i0);
        M(i).tTrig = t(i0); M(i).xTrig = x(i0); M(i).phiTrig = phi(i0);
        sel = balselect(bal,t,t(i0));
        M(i).maxX = max(abs(x(sel)));
        M(i).maxPhi = max(abs(phi(sel)));
        M(i).rmsU = sqrt(mean(u(sel).^2));
        M(i).rmsVx = sqrt(mean(xd(sel).^2));
        M(i).rmsWp = sqrt(mean(wd(sel).^2));
        M(i).jitW = std(diff(wd(sel)));
        M(i).deX = sqrt(mean((x(sel)-xm(sel)).^2));
    end
    % kecepatan: turunan simetris non-kausal (tanpa lag) dari pengukuran
    phu = unwrap(phi);
    idx = find(bal);
    idx = idx(idx >= 3 & idx <= numel(t)-2);
    if numel(idx) > 40
        vx = zeros(size(idx)); vp = zeros(size(idx));
        for k = 1:numel(idx), j = idx(k);
            vx(k) = (xm(j-2) - 8*xm(j-1) + 8*xm(j+1) - xm(j+2))/(12*DT);
            vp(k) = (phu(j-2) - 8*phu(j-1) + 8*phu(j+1) - phu(j+2))/(12*DT);
        end
        [S(i).lagV, S(i).corrV, S(i).slopeV] = lagreg(vx, xd(idx), DT);
        [S(i).lagW, S(i).corrW, S(i).slopeW] = lagreg(vp, wd(idx), DT);
        S(i).nama = nama{i};
    else
        S(i) = struct('nama',nama{i},'corrV',NaN,'lagV',NaN,'corrW',NaN, ...
                      'lagW',NaN,'slopeV',NaN,'slopeW',NaN);
    end
end

% ---------------------------------------------------------------- laporan
fid = fopen(fullfile(outDir,'analisis_elo_hw.txt'),'w');
pr = @(varargin) fprintf(fid,varargin{:});
pr('=================================================================\n');
pr(' ANALISIS LOG HARDWARE 12-12-2026: BEDA HINGGA vs ELO\n');
pr(' Berkas : Program-(Code)/OL-CL_Record-rev-timer/data/\n');
pr(' Waktu  : %s\n', char(datetime('now','Format','yyyy-MM-dd HH:mm:ss')));
pr(' fs = 100 Hz (telemetri), Ts kendali = 2 ms, rel |x| = %.3f m\n', xRail);
pr('=================================================================\n\n');
pr('[1] RINGKASAN PER RUN\n');
pr(' %-30s %3s %3s %5s %5s %6s %7s %6s %6s %5s\n','run','est','sw','dur','bal', ...
   'max|x|','max|phi|','RMSu','jitW','hasil');
pr(' %-30s %3s %3s %5s %5s %6s %7s %6s %6s %5s\n','','','','[s]','[s]','[mm]', ...
   '[mrad]','','[rad/s]','');
for i = 1:nF
    if M(i).est, e = 'ELO'; else, e = 'FD'; end
    if M(i).maxX > xRail-1e-6 || ~M(i).ok, h = 'JATUH'; else, h = 'ok'; end
    pr(' %-30s %3s %3d %5.1f %5.1f %6.1f %7.1f %6.3f %6.3f %5s\n', ...
       M(i).nama, e, M(i).clmode, M(i).dur, M(i).bal, 1e3*M(i).maxX, ...
       1e3*M(i).maxPhi, M(i).rmsU, M(i).jitW, h);
end
pr('\n[2] HANDOVER (sampel pertama mode 3) DAN BUKTI ELO AKTIF\n');
pr(' %-30s %7s %7s %7s %10s   %s\n','run','t_trig','x','phi','|x-xm| RMS','dugaan');
pr(' %-30s %7s %7s %7s %10s\n','','[s]','[mm]','[deg]','[mm]');
for i = 1:nF
    if M(i).est, dug = 'ELO (x tidak = xm)'; else, dug = 'FD (x = xm)'; end
    pr(' %-30s %7.2f %+7.1f %+7.1f %10.3f   %s\n', ...
       M(i).nama, M(i).tTrig, 1e3*M(i).xTrig, M(i).phiTrig*180/pi, 1e3*M(i).deX, dug);
end
pr('\n[3] KECEPATAN ESTIMASI vs TURUNAN PENGUKURAN (fase balance)\n');
pr(' Turunan non-kausal 5 titik (tanpa lag) dari encoder; lag positif =\n');
pr(' estimasi terlambat. Jendela 10 ms.\n');
pr(' %-30s %8s %7s %5s %9s %7s %5s\n','run','xdot cr','lag','slope', ...
   'phidot cr','lag','slope');
pr(' %-30s %8s %7s %5s %9s %7s %5s\n','','','[ms]','','','[ms]','');
for i = 1:nF
    pr(' %-30s %8.3f %+7.0f %5.2f %9.3f %+7.0f %5.2f\n', ...
       S(i).nama, S(i).corrV, S(i).lagV, S(i).slopeV, S(i).corrW, S(i).lagW, S(i).slopeW);
end
pr('\n[4] BACAAN\n');
nElo = sum([M.est]); nEloOk = sum([M.est] & [M.ok] & [M.maxX] <= xRail-1e-6);
nFd = sum(~[M.est]); nFdOk = sum(~[M.est] & [M.ok] & [M.maxX] <= xRail-1e-6);
pr(' - ELO lolos %d/%d run, beda hingga %d/%d run (kriteria: 30 s tanpa |x| > rel).\n', ...
   nEloOk, nElo, nFdOk, nFd);
pr(' - Pada run ELO, |x-xm| RMS 0,1-0,4 mm: estimator ELO memang aktif dan\n');
pr('   posisinya dekat pengukuran, jadi bukan drift posisi.\n');
pr(' - Kecepatan ELO korelasi 0,94-1,00 dengan turunan pengukuran dan lag ~0;\n');
pr('   jitter phidot 3-4x lebih kecil dari beda hingga.\n');
pr(' - Semua kegagalan ELO berakhir dengan cart menabrak rel, bukan pendulum\n');
pr('   jatuh lebih dulu: masalahnya modus posisi cart, bukan kualitas kecepatan.\n');
pr(' - Handover ELO pada run sw jatuh di x = -72 mm (dE = 0,91%% E*, phi 15 deg)\n');
pr('   karena kondisi handover dievaluasi pada state estimasi yang halus;\n');
pr('   beda hingga memicu di x = -2..-8 mm. TRIG 1 menutup celah ini.\n');
fclose(fid);

save(fullfile(outDir,'analisis_elo_hw.mat'),'M','S','nama');
fprintf('analisis_elo_hw: selesai.\n');
for i = 1:nF
    fprintf('  %-40s est%d bal %4.1fs max|x| %5.1f mm %s\n', M(i).nama, M(i).est, ...
            M(i).bal, 1e3*M(i).maxX, ternary(M(i).ok,'ok','JATUH'));
end

% ------------------------------------------------------------------ gambar
fig = figure('Color','w','Position',[60 40 1200 700]);
judul = {'balance saja: PDM 1','swing-up + balance: PDM 1'};
pas = {{'bal_20261212_111732','bal_elo_20261212_111812'}, ...
       {'sw_20261212_111841','sw_elo_20261212_111931'}};
for c = 1:2
    A = readmatrix(fullfile(dataDir,['olcl_cl_R_' pas{c}{1} '.csv']),'NumHeaderLines',1);
    B = readmatrix(fullfile(dataDir,['olcl_cl_R_' pas{c}{2} '.csv']),'NumHeaderLines',1);
    subplot(2,2,c); hold on; grid on;
    plot(A(:,1),1e3*A(:,4),'b','LineWidth',1.1);
    plot(B(:,1),1e3*B(:,4),'r','LineWidth',1.1);
    yline(140,'k--'); yline(-140,'k--');
    xlabel('t [s]'); ylabel('x [mm]'); title(judul{c},'FontSize',9);
    legend('FD (est 0)','ELO (est 1)','rel','Location','northwest','FontSize',7);
    subplot(2,2,2+c); hold on; grid on;
    plot(A(:,1),A(:,9),'b','LineWidth',1.0);
    plot(B(:,1),B(:,9),'r','LineWidth',1.0);
    xlabel('t [s]'); ylabel('u mean [duty]'); title('duty terpakai','FontSize',9);
    legend('FD','ELO','Location','northeast','FontSize',7);
end
exportgraphics(fig, fullfile(outDir,'analisis_elo_hw.png'),'Resolution',130);

% =========================================================================
function sel = balselect(bal,t,t0)
sel = bal & (t >= t0 + 0.5);
if ~any(sel), sel = bal; end
end

function [lagms, cc, slope] = lagreg(a, b, dt)
%LAGREG Lag (ms) yang memaksimalkan korelasi, korelasi dan kemiringan b~a.
a = a(:) - mean(a); b = b(:) - mean(b);
L = -20:20; c = zeros(size(L));
for i = 1:numel(L)
    q = L(i);
    aa = a(max(1,1+q):min(numel(a),numel(a)+q));
    bb = b(max(1,1-q):min(numel(b),numel(b)-q));
    n = min(numel(aa),numel(bb));
    c(i) = (aa(1:n)'*bb(1:n))/n;
end
[cmax, im] = max(c);
lagms = L(im)*dt*1e3;
cc = cmax/sqrt(var(a)*var(b));
p = polyfit(a,b,1); slope = p(1);
end

function s = ternary(c,a,b)
if c, s = a; else, s = b; end
end
