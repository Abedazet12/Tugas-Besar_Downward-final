%% SW_VERIFIKASI_REL
% Verifikasi batas rel |x| < 0,12 m TANPA penahan mekanis untuk hukum
% swing-up model acuan berbatas (sw_hukum_swingup.m).
%
% EL4031 Sistem Kendali Multivariabel - Tugas Besar Kit 2
%
% Yang diuji:
%   1. 9 kondisi awal baku (sama dengan sw_cascade.m)
%   2. kisi rapat kondisi awal: theta0 x x0 x phidot0 (bukan himpunan uji
%      desain) untuk menguji klaim |x| < cfg.xLim di luar titik desain
%   3. ketidakcocokan gesek cart (P.mismatch mengali Fk plant)
%   4. ketidakcocokan redaman cart (P.beq +-20%) lewat P.beq sementara
%
% Keluaran: hasil/angka_verifikasi_rel.json, hasil/ringkasan_verifikasi_rel.txt
%
% Jalankan dari folder Matlab/swingup:  matlab -batch "sw_verifikasi_rel"

clear; clc;
here = fileparts(mfilename('fullpath'));
if isempty(here), here = pwd; end
outDir = fullfile(here,'hasil');
if ~exist(outDir,'dir'), mkdir(outDir); end

diaryFile = fullfile(outDir,'ringkasan_verifikasi_rel.txt');
if exist(diaryFile,'file'), delete(diaryFile); end
diary(diaryFile); diary on;

[P,cfg,G] = sw_params();
fDes = fullfile(outDir,'desain_swingup.mat');
if exist(fDes,'file'), Sd = load(fDes); G = Sd.D.G; end
cfg.ffMode = 'sign';  cfg.ffModeBal = 'vel';
[L,C] = sw_elo_design(P,cfg);
opt0 = struct('Tmax',cfg.TswMax+cfg.Tend,'elo',true,'L',L,'trigger',true, ...
              'kick',true,'ff',cfg.ffMode,'recCols',[]);

fprintf('=================================================================\n');
fprintf(' VERIFIKASI BATAS REL |x| < %.0f mm TANPA PENAHAN MEKANIS\n', 1e3*cfg.xLim);
fprintf('=================================================================\n');
fprintf(' Waktu : %s\n', char(datetime('now','Format','yyyy-MM-dd HH:mm:ss')));
fprintf(' Gain  : ke=%.2f aPump=%.2f wRef=%.2f zRef=%.2f xRefMax=%.3f kp=%.0f kd=%.2f\n', ...
    G.ke,G.aPump,G.wRef,G.zRef,G.xRefMax,G.kp,G.kd);
fprintf(' Batas |x| = %.3f m (rel %.3f m); tidak ada clamp di plant\n', ...
    cfg.xLim, P.relLen);
fprintf('-----------------------------------------------------------------\n');

%% 1. 9 KONDISI AWAL BAKU
th0 = [-10 -5 0 5 10]*pi/180;
Z9  = [zeros(1,5); th0 - pi; zeros(1,5); zeros(1,5)];
Z9  = [Z9, [0; -pi+0.02; 0; 0.30], [0; -pi-0.02; 0; -0.30], ...
           [ 0.030; -pi; 0; 0], [-0.030; -pi; 0; 0]];
R9 = sw_sim_core(P,cfg,G,Z9,opt0);
m9 = R9.trig;
fprintf('[1] 9 KONDISI AWAL BAKU\n');
fprintf('    trigger %d/9, tertangkap %d/9, gugur rel %d/9\n', ...
    sum(R9.trig), sum(R9.ok), sum(~R9.railSwOK));
fprintf('    |x| maks fase swing-up : %.1f mm (cadangan %.1f mm)\n', ...
    1e3*max(R9.maxXsw), 1e3*(cfg.xLim - max(R9.maxXsw)));
fprintf('    |x_r| maks             : %.1f mm\n', 1e3*max(R9.maxXref));
fprintf('    saat trigger: |x| maks %.1f mm, |xdot| maks %.3f m/s, |phi| maks %.1f deg, |dE| maks %.2f%%\n', ...
    1e3*max(abs(R9.xTrig(m9))), max(abs(R9.vTrig(m9))), ...
    max(R9.phTrig(m9))*180/pi, 100*max(R9.ratTrig(m9)));

%% 2. KISI RAPAT KONDISI AWAL
thG = [-12 -6 0 6 12]*pi/180;
xG  = [-0.040 -0.020 0 0.020 0.040];
wG  = [-0.40 0 0.40];
[TH,XX,WW] = ndgrid(thG,xG,wG);
Zg = [XX(:).'; TH(:).' - pi; zeros(numel(TH),1).'; WW(:).'];
NG = size(Zg,2);
Rg = sw_sim_core(P,cfg,G,Zg,opt0);
mg = Rg.trig;
fprintf('\n[2] KISI RAPAT KONDISI AWAL: %d titik (theta0 x x0 x phidot0)\n', NG);
fprintf('    theta0 = %s deg; x0 = %s mm; phidot0 = %s rad/s\n', ...
    mat2str(thG*180/pi,3), mat2str(1e3*xG,4), mat2str(wG,2));
fprintf('    trigger %d/%d (%.1f%%), tertangkap %d/%d (%.1f%%)\n', ...
    sum(Rg.trig), NG, 100*mean(Rg.trig), sum(Rg.ok), NG, 100*mean(Rg.ok));
fprintf('    GUGUR BATAS REL %d/%d\n', sum(~Rg.railSwOK), NG);
fprintf('    |x| maks fase swing-up : %.1f mm (cadangan %.1f mm)\n', ...
    1e3*max(Rg.maxXsw), 1e3*(cfg.xLim - max(Rg.maxXsw)));
fprintf('    |x_r| maks             : %.1f mm\n', 1e3*max(Rg.maxXref));
if any(mg)
    fprintf('    saat trigger: |x| maks %.1f mm, |xdot| maks %.3f m/s, |phi| maks %.1f deg, |dE| maks %.2f%%\n', ...
        1e3*max(abs(Rg.xTrig(mg))), max(abs(Rg.vTrig(mg))), ...
        max(Rg.phTrig(mg))*180/pi, 100*max(Rg.ratTrig(mg)));
    fprintf('    kotak tabel 14 terpenuhi saat handover: %.1f%%\n', ...
        100*mean(~isnan(Rg.tBoxAll)));
    tt = Rg.tTrig(mg);  fprintf('    tTrig: min %.2f, median %.2f, maks %.2f s\n', ...
        min(tt), median(tt), max(tt));
end
bad = find(~Rg.railSwOK);
if ~isempty(bad)
    fprintf('    TITIK GUGUR (theta0, x0, phidot0, max|x|):\n');
    for i = bad(1:min(10,numel(bad)))
        fprintf('      %+6.1f deg %+7.1f mm %+5.2f rad/s -> %.1f mm\n', ...
            Zg(2,i)*180/pi, 1e3*Zg(1,i), Zg(4,i), 1e3*Rg.maxXsw(i));
    end
end

%% 3. KETIDAKCOCOKAN GESEK CART (Fs mengali Fk plant)
fprintf('\n[3] KETIDAKCOCOKAN GESEK CART (P.mismatch mengali Fk plant)\n');
fprintf('    mismatch   trigger   tangkap   gugur   |x|maks   |x|trig   |xdot|trig\n');
mm = [0.85 1.00 1.15];
res = struct('mm',{},'trig',{},'ok',{},'viol',{},'maxX',{},'maxXtr',{},'maxVtr',{});
for i = 1:numel(mm)
    P2 = P;  P2.mismatch = mm(i);
    Ri = sw_sim_core(P2,cfg,G,Z9,opt0);
    mi = Ri.trig;
    res(i) = struct('mm',mm(i),'trig',mean(Ri.trig),'ok',mean(Ri.ok), ...
        'viol',sum(~Ri.railSwOK),'maxX',max(Ri.maxXsw), ...
        'maxXtr',max(abs(Ri.xTrig(mi))),'maxVtr',max(abs(Ri.vTrig(mi))));
    fprintf('    %8.2f   %5.0f%%   %5.0f%%   %5d   %6.1f   %7.1f   %8.3f\n', ...
        mm(i), 100*mean(Ri.trig), 100*mean(Ri.ok), sum(~Ri.railSwOK), ...
        1e3*max(Ri.maxXsw), 1e3*max(abs(Ri.xTrig(mi))), max(abs(Ri.vTrig(mi))));
end

%% 4. KETIDAKCOCOKAN REDAMAN CART
fprintf('\n[4] KETIDAKCOCOKAN REDAMAN CART (beq plant, model kontroler tetap)\n');
fprintf('    beq        trigger   tangkap   gugur   |x|maks\n');
bb = [0.8 1.0 1.2];
for i = 1:numel(bb)
    P2 = P;  P2.beq = bb(i)*P.beq;
    Ri = sw_sim_core(P2,cfg,G,Z9,opt0);
    fprintf('    %5.3f      %5.0f%%   %5.0f%%   %5d   %6.1f mm\n', ...
        P2.beq, 100*mean(Ri.trig), 100*mean(Ri.ok), sum(~Ri.railSwOK), 1e3*max(Ri.maxXsw));
end

%% 5. RINGKASAN JSON
J = struct();
J.tanggal = char(datetime('now','Format','yyyy-MM-dd HH:mm:ss'));
J.ke = G.ke; J.aPump = G.aPump; J.xRefMax = G.xRefMax; J.kp = G.kp; J.kd = G.kd;
J.xLim = cfg.xLim;
J.n9 = 9; J.trig9 = sum(R9.trig); J.ok9 = sum(R9.ok); J.viol9 = sum(~R9.railSwOK);
J.maxX9 = max(R9.maxXsw); J.maxXref9 = max(R9.maxXref);
J.maxXtrig9 = max(abs(R9.xTrig(m9))); J.maxVtrig9 = max(abs(R9.vTrig(m9)));
J.maxPhTrig9 = max(R9.phTrig(m9)); J.maxDEtrig9 = max(R9.ratTrig(m9));
J.NG = NG; J.nTrigG = sum(Rg.trig); J.nOkG = sum(Rg.ok); J.nViolG = sum(~Rg.railSwOK);
J.maxXG = max(Rg.maxXsw); J.maxXrefG = max(Rg.maxXref);
J.maxXtrigG = max(abs(Rg.xTrig(mg))); J.maxVtrigG = max(abs(Rg.vTrig(mg)));
J.maxPhTrigG = max(Rg.phTrig(mg)); J.maxDEtrigG = max(Rg.ratTrig(mg));
J.box14G = mean(~isnan(Rg.tBoxAll));
J.tMedG = median(Rg.tTrig(mg)); J.tMaxG = max(Rg.tTrig(mg));
J.mismatch = res;
fid = fopen(fullfile(outDir,'angka_verifikasi_rel.json'),'w');
fprintf(fid,'%s',jsonencode(J)); fclose(fid);

fprintf('\nBerkas: %s\n', outDir);
diary off;
