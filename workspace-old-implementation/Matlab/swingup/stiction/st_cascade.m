%% ST_CASCADE
% Simulasi kaskade dengan KONTROLER YANG SAMA dengan laporan utama
% (sw_params.m, gain hasil sw_design, observer ELO sw_elo_design) tetapi
% plant-nya varian ber-gesek statik (st_advance.m). Model desain dan model
% nominal tidak diubah; yang dibandingkan adalah respons kaskade pada plant
% nominal (sw_sim_core) dan pada plant varian (st_sim_core).
%
% Kasus:
%   A. plant nominal                       (pembanding, sw_sim_core)
%   B. plant varian, Fs = 3,967 N          (model utama)
%   C. plant varian, cabang lepas Stribeck (sensitivitas)
%   D. sapuan Fs = 0 ... 1,5 Fs
%   E. sapuan duty pulsa kick pada plant varian
%
% Keluaran: hasil/stiction_varian.mat, hasil/ringkasan_stiction_varian.txt,
%           hasil/angka_stiction_varian.json, hasil/fig/fig_stiction_*.png
%
% Jalankan dari folder Matlab/swingup/stiction:  matlab -batch "st_cascade"

clear; close all; clc;
here = fileparts(mfilename('fullpath'));
if isempty(here), here = pwd; end
addpath(here);
up = fileparts(here);  addpath(up);
outDir = fullfile(here,'hasil');
figDir = fullfile(outDir,'fig');
if ~exist(outDir,'dir'), mkdir(outDir); end
if ~exist(figDir,'dir'), mkdir(figDir); end

diaryFile = fullfile(outDir,'ringkasan_stiction_varian.txt');
if exist(diaryFile,'file'), delete(diaryFile); end
diary(diaryFile); diary on;

[P,cfg,G,V] = st_params();
fDes = fullfile(up,'hasil','desain_swingup.mat');
if exist(fDes,'file')
    Sd = load(fDes);  G = Sd.D.G;
    fprintf('Gain dimuat dari %s (tidak diubah)\n', fDes);
else
    fprintf('PERINGATAN: %s tidak ada; memakai gain bawaan sw_params.\n', fDes);
end
[L,C,einfo] = sw_elo_design(P,cfg);

fprintf('=================================================================\n');
fprintf(' KASKADE PADA PLANT VARIAN DENGAN GESEK STATIK\n');
fprintf('=================================================================\n');
fprintf(' Waktu  : %s\n', char(datetime('now','Format','yyyy-MM-dd HH:mm:ss')));
fprintf(' Gain   : ke = %.2f, ki = %.3f, aPump = %.2f, xRefMax = %.3f, kp = %.0f, kd = %.2f (sama)\n', ...
    G.ke, G.ki, G.aPump, G.xRefMax, G.kp, G.kd);
fprintf(' ELO    : rho = %.4f; model observer = model nominal (tidak diubah)\n', einfo.rhoUp);
fprintf(' Fs     : %.3f N -> u0 = %.4f duty; ambang dengan FF %.4f duty\n', ...
    V.Fs, V.u0, V.uBreakFF);
fprintf(' Uji    : |dE|/E* <= %.1f%%, |phi| <= %.0f deg, |x| <= %.0f mm, |xdot| <= %.2f m/s (tabel 14)\n', ...
    100*cfg.dEThr, cfg.phiThr*180/pi, 1e3*cfg.cartBox(1), cfg.cartBox(2));
fprintf('=================================================================\n');

%% 1. KONDISI AWAL (sama dengan sw_cascade.m)
th0 = [-10 -5 0 5 10]*pi/180;
Z0  = [zeros(1,5); th0 - pi; zeros(1,5); zeros(1,5)];
Z0  = [Z0, [0; -pi+0.02; 0; 0.30], [0; -pi-0.02; 0; -0.30], ...
           [ 0.030; -pi; 0; 0], [-0.030; -pi; 0; 0]];
NIC = size(Z0,2);
opt = struct('Tmax',cfg.TswMax+cfg.Tend,'elo',true,'trigger',true, ...
             'kick',true,'ff',cfg.ffMode,'recCols',3,'L',L);

fprintf('\n[1] %d kondisi awal, ELO, pengukuran terkuantisasi, TS %.0f ms\n', ...
    NIC, 1e3*cfg.Ts);

%% 2. KASUS A: PLANT NOMINAL
fprintf('\n[2] KASUS A - plant nominal (model desain)\n');
RA = sw_sim_core(P,cfg,G,Z0,opt);
laporkan(RA,NIC,'nominal');

%% 3. KASUS B: PLANT VARIAN, Fs NOMINAL
fprintf('\n[3] KASUS B - plant varian, Fs = %.3f N, cabang lepas kinetic\n', V.Fs);
PB = varian(P,V,1.0,'kinetic');
RB = st_sim_core(PB,cfg,G,Z0,opt);
laporkan(RB,NIC,'stiction');
cetakStick(RB,'stiction');

%% 3b. KASUS B2: PLANT VARIAN DENGAN STATE SEBENARNYA (TANPA ELO)
fprintf('\n[3b] KASUS B2 - plant varian, state sebenarnya tanpa ELO dan tanpa kuantisasi\n');
cfgI = cfg;   cfgI.quant = false;
optI = opt;   optI.elo = false;
RB2 = st_sim_core(PB,cfgI,G,Z0,optI);
laporkan(RB2,NIC,'stic-noELO');
cetakStick(RB2,'stic-noELO');

%% 4. KASUS C: STRUBECK
fprintf('\n[4] KASUS C - plant varian, cabang lepas Stribeck\n');
PC = varian(P,V,1.0,'stribeck');
RC = st_sim_core(PC,cfg,G,Z0,opt);
laporkan(RC,NIC,'stribeck');
cetakStick(RC,'stribeck');

%% 5. KASUS D: SAPUAN Fs
fprintf('\n[5] KASUS D - sapuan Fs (kelipatan Fs identifikasi)\n');
scales = [0 0.25 0.50 0.75 1.00 1.25 1.50];
SW = struct('scale',{},'trig',{},'ok',{},'stk',{},'tMed',{},'nBreak',{}, ...
            'ratMax',{},'phMax',{},'xMax',{},'vMax',{},'stkMaxT',{}, ...
            'nRail',{},'nFall',{},'nCalm',{},'tTrig',{},'okEach',{},'trigEach',{});
fprintf('  %6s %8s %6s %6s %7s %7s %7s %7s %7s %8s\n', ...
    'Fs/FsN','Fs [N]','trig','ok','rel','jatuh','tenang','lengket%','t med','|dE|max');
for i = 1:numel(scales)
    Ps = varian(P,V,scales(i),'kinetic');
    Rs = st_sim_core(Ps,cfg,G,Z0,opt);
    m  = Rs.trig;
    if any(m)
        tMed = median(Rs.tTrig(m));  ratMax = max(Rs.ratTrig(m));
        phMax = max(Rs.phTrig(m));
    else
        tMed = NaN;  ratMax = NaN;  phMax = NaN;
    end
    nRail = sum(m & ~Rs.railOK);  nFall = sum(m & ~Rs.fallOK);
    nCalm = sum(m & Rs.railOK & Rs.fallOK & ~Rs.ok);
    fprintf('  %6.2f %8.3f %5.0f%% %5.0f%% %7d %7d %7d %8.1f %7.2f %7.3f%%\n', ...
        scales(i), Ps.Fs, 100*mean(Rs.trig), 100*mean(Rs.ok), ...
        nRail, nFall, nCalm, 100*mean(Rs.stkFrac), tMed, 100*ratMax);
    SW(i) = struct('scale',scales(i),'trig',mean(Rs.trig),'ok',mean(Rs.ok), ...
        'stk',mean(Rs.stkFrac),'tMed',tMed,'nBreak',mean(Rs.nBreak), ...
        'ratMax',ratMax,'phMax',phMax, ...
        'xMax',max(abs(Rs.xTrig(m))),'vMax',max(abs(Rs.vTrig(m))), ...
        'stkMaxT',max(Rs.stkMaxT),'nRail',nRail,'nFall',nFall,'nCalm',nCalm, ...
        'tTrig',Rs.tTrig,'okEach',Rs.ok,'trigEach',Rs.trig);
end
i0 = find(scales == 0,1);
fprintf('  Cek identitas: Fs = 0 memberi tTrig yang sama dengan plant nominal\n');
fprintf('    selisih maks |tTrig(Fs=0) - tTrig(nominal)| = %.3e s\n', ...
    max(abs(SW(i0).tTrig - RA.tTrig)));

%% 6. KASUS E: SAPUAN PULSA KICK
fprintf('\n[6] KASUS E - sapuan duty pulsa kick pada plant varian\n');
kicks = [0.55 0.70 0.85 1.00];
K = struct('uKick',{},'trig',{},'ok',{},'tMed',{},'stk',{});
fprintf('  %6s %8s %8s %9s %8s\n','u_kick','trig','ok','t med','lengket%');
for i = 1:numel(kicks)
    ck = cfg;  ck.uKick = kicks(i);
    Rk = st_sim_core(varian(P,V,1.0,'kinetic'),ck,G,Z0,opt);
    m = Rk.trig;
    if any(m), tMed = median(Rk.tTrig(m)); else, tMed = NaN; end
    fprintf('  %6.2f %7.0f%% %7.0f%% %9.2f %8.1f\n', kicks(i), ...
        100*mean(Rk.trig), 100*mean(Rk.ok), tMed, 100*mean(Rk.stkFrac));
    K(i) = struct('uKick',kicks(i),'trig',mean(Rk.trig),'ok',mean(Rk.ok), ...
                  'tMed',tMed,'stk',mean(Rk.stkFrac));
end

%% 7. GAMBAR
fsL = 9;  lw = 1.3;
c1 = [0.15 0.45 0.75];  c2 = [0.85 0.35 0.10];  c3 = [0.40 0.60 0.35];
cN = [0.55 0.55 0.55];

% (a) perbandingan nominal vs stiction untuk kondisi awal 3
HA = RA.H;  HB = RB.H;  nA = numel(HA.t);  nB = numel(HB.t);
tA = reshape(HA.t,1,[]);  tB = reshape(HB.t,1,[]);
phA = reshape(sw_wrap(HA.Z(2,1,1:nA)),1,[])*180/pi;
phB = reshape(sw_wrap(HB.Z(2,1,1:nB)),1,[])*180/pi;
epA = reshape(HA.Ep(1,1:nA),1,[])/P.Estar*100;
epB = reshape(HB.Ep(1,1:nB),1,[])/P.Estar*100;
xA  = reshape(HA.Z(1,1,1:nA),1,[])*1e3;
xB  = reshape(HB.Z(1,1,1:nB),1,[])*1e3;
uA  = reshape(HA.U(1,1:nA),1,[]);
uB  = reshape(HB.U(1,1:nB),1,[]);
stkB = reshape(HB.stk(1,1:nB),1,[]);

f = figure('Visible','off','Position',[60 60 900 720],'Color','w');
tTrA = RA.tTrig(3);  tTrB = RB.tTrig(3);
subplot(4,1,1); hold on; grid on;  ylim([-200 200]);
shade_stick(tB,stkB,[0.88 0.88 0.88]);
plot(tA,phA,'--','LineWidth',1.0,'Color',cN);
plot(tB,phB,'LineWidth',lw,'Color',c1);
yline(30,'r:'); yline(-30,'r:'); yline(0,'k:');
xline(tTrA,'--','Color',cN,'LineWidth',0.9);
xline(tTrB,':','Color',c1,'LineWidth',1.4);
ylabel('\phi [deg]');  xlim([0 max(tB)]);
title('Sudut dari tegak: nominal (putus-putus) vs plant ber-stiction; arsir = cart lengket','FontSize',fsL);
subplot(4,1,2); hold on; grid on;
shade_stick(tB,stkB,[0.88 0.88 0.88]);
plot(tA,epA,'--','LineWidth',1.0,'Color',cN);
plot(tB,epB,'LineWidth',lw,'Color',c2);
yline(99,'k:'); yline(101,'k:');
xline(tTrA,'--','Color',cN,'LineWidth',0.9);
xline(tTrB,':','Color',c1,'LineWidth',1.4);
ylabel('E_p/E^* [%]');  xlim([0 max(tB)]);  ylim([0 130]);
title('Energi pendulum terhadap E^* (garis titik-titik = banda 1%)','FontSize',fsL);
subplot(4,1,3); hold on; grid on;  ylim([-150 150]);
shade_stick(tB,stkB,[0.88 0.88 0.88]);
plot(tA,xA,'--','LineWidth',1.0,'Color',cN);
plot(tB,xB,'LineWidth',lw,'Color',c3);
yline(137.5,'k-.'); yline(-137.5,'k-.');
xline(tTrA,'--','Color',cN,'LineWidth',0.9);
xline(tTrB,':','Color',c1,'LineWidth',1.4);
ylabel('x [mm]');  xlim([0 max(tB)]);
title('Posisi cart; garis putus-titik hitam = batas geometri rel 137,5 mm','FontSize',fsL);
subplot(4,1,4); hold on; grid on;  ylim([-1.1 1.1]);
shade_stick(tB,stkB,[0.88 0.88 0.88]);
plot(tA,uA,'--','LineWidth',0.8,'Color',cN);
plot(tB,uB,'LineWidth',0.9,'Color',[0.25 0.25 0.25]);
yline(1,'k--'); yline(-1,'k--'); yline(G.uSwMax,'b:'); yline(-G.uSwMax,'b:');
xline(tTrA,'--','Color',cN,'LineWidth',0.9);
xline(tTrB,':','Color',c1,'LineWidth',1.4);
xlabel('t [s]'); ylabel('u [duty]');  xlim([0 max(tB)]);
title(sprintf('Duty total (sesudah feedforward); handover nominal %.2f s, stiction %.2f s', ...
    tTrA, tTrB),'FontSize',fsL);
print(f,'-dpng','-r150',fullfile(figDir,'fig_stiction_banding.png')); close(f);

% (b) ambang breakaway (dihitung di sini agar gambar tidak bergantung berkas lain)
cTab = [0.20 0.25 0.30 0.35 0.60 0.65 0.70 0.75];
xNo = zeros(size(cTab));  xFF = zeros(size(cTab));
for i = 1:numel(cTab)
    xNo(i) = cart_geser(cTab(i),false,P,cfg);
    xFF(i) = cart_geser(cTab(i),true ,P,cfg);
end
f = figure('Visible','off','Position',[60 60 720 400],'Color','w'); hold on; grid on;
plot(cTab,1e3*xNo,'o-','LineWidth',1.3,'MarkerSize',7, ...
    'Color',c3,'MarkerFaceColor',c3);
plot(cTab,1e3*xFF,'s-','LineWidth',1.3,'MarkerSize',7, ...
    'Color',c2,'MarkerFaceColor',c2);
xline(V.uBreakFF,'b--','LineWidth',1.2);
xline(V.u0,'k--','LineWidth',1.2);
xlabel('duty perintah u_{su} [duty]'); ylabel('|x| setelah 50 ms [mm]');
title('Ambang breakaway plant varian: tanpa feedforward (hijau) dan dengan FF tanda (oranye)','FontSize',fsL);
legend({'tanpa feedforward','dengan feedforward Coulomb', ...
    sprintf('(F_s-F_k)/k_u = %.3f',V.uBreakFF), sprintf('F_s/k_u = %.3f',V.u0)}, ...
    'Location','northwest','FontSize',7);
print(f,'-dpng','-r150',fullfile(figDir,'fig_stiction_ambang.png')); close(f);

% (c) sapuan Fs
f = figure('Visible','off','Position',[60 60 780 380],'Color','w');
subplot(1,2,1); hold on; grid on;
plot(scales,100*[SW.trig],'o-','LineWidth',1.4,'MarkerSize',7,'Color',c1, ...
    'MarkerFaceColor',c1);
plot(scales,100*[SW.ok],'s-','LineWidth',1.4,'MarkerSize',7,'Color',c2, ...
    'MarkerFaceColor',c2);
xline(1.0,'k:','Fs identifikasi','LabelVerticalAlignment','bottom');
xlabel('F_s / F_{s,identifikasi}'); ylabel('kondisi awal [%]');
title('Trigger dan tangkap LQR terhadap skala F_s','FontSize',fsL);
legend({'trigger','tangkap tabel 2'},'Location','southwest','FontSize',7);
ylim([-5 105]);
subplot(1,2,2); hold on; grid on;
plot(scales,100*[SW.stk],'d-','LineWidth',1.4,'MarkerSize',7,'Color',c3, ...
    'MarkerFaceColor',c3);
ylabel('sub-langkah lengket [%]'); xlabel('F_s / F_{s,identifikasi}');
title('Fraksi waktu cart lengket','FontSize',fsL);
print(f,'-dpng','-r150',fullfile(figDir,'fig_stiction_sapuan.png')); close(f);

%% 8. SIMPAN
S = struct();
S.tanggal = char(datetime('now','Format','yyyy-MM-dd HH:mm:ss'));
S.P = P; S.cfg = cfg; S.G = G; S.V = V; S.L = L;
S.Z0 = Z0;  S.NIC = NIC;
S.A = RA;  S.B = RB;  S.C = RC;  S.B2 = RB2;
S.sweep = SW;  S.kick = K;
S.fracTrigN = mean(RA.trig);  S.fracOkN = mean(RA.ok);
S.fracTrigS = mean(RB.trig);  S.fracOkS = mean(RB.ok);
S.fracTrigStrib = mean(RC.trig);  S.fracOkStrib = mean(RC.ok);
S.midEntri = mean(RB.nEpisode);
save(fullfile(outDir,'stiction_varian.mat'),'S');

J = struct();
J.Fs = V.Fs;  J.Fk = P.Fk;  J.u0 = V.u0;  J.uBreakFF = V.uBreakFF;
J.NIC = NIC;
J.nominal = ringkas(RA);
J.stiction = ringkas(RB);
J.stictionNoElo = ringkas(RB2);
J.stribeck = ringkas(RC);
J.fracOkS2 = mean(RB2.ok);
J.fracTrigS2 = mean(RB2.trig);
J.stkFracB = mean(RB.stkFrac);  J.stkFracSwingB = mean(RB.stkFracSw);
J.nBreakB = mean(RB.nBreak);    J.nEpisodeB = mean(RB.nEpisode);
J.stkMaxT = max(RB.stkMaxT);
J.sweep = SW;  J.kick = K;
J.kicks = kicks;
J.stkNorm = struct('mean',mean(RB.stkFrac),'max',max(RB.stkFrac));
J.ratMaxN = max(RA.ratTrig(RA.trig));  J.ratMaxS = max(RB.ratTrig(RB.trig));
J.phMaxN = max(RA.phTrig(RA.trig));    J.phMaxS = max(RB.phTrig(RB.trig));
J.xMaxN = max(abs(RA.xTrig(RA.trig))); J.xMaxS = max(abs(RB.xTrig(RB.trig)));
J.vMaxN = max(abs(RA.vTrig(RA.trig))); J.vMaxS = max(abs(RB.vTrig(RB.trig)));
J.tMedN = median(RA.tTrig(RA.trig));   J.tMedS = median(RB.tTrig(RB.trig));
J.rmsUN = mean(RA.rmsU);               J.rmsUS = mean(RB.rmsU);
J.cTab = cTab;  J.xNo = xNo;  J.xFF = xFF;
J.verif = [];
fVer = fullfile(outDir,'angka_verifikasi_stiction.json');
if exist(fVer,'file')
    try
        J.verif = jsondecode(fileread(fVer));
    catch
        J.verif = [];
    end
end
fid = fopen(fullfile(outDir,'angka_stiction_varian.json'),'w');
fprintf(fid,'%s',jsonencode(J));  fclose(fid);

fprintf('\nBerkas: %s\n', outDir);
diary off;

%% =====================================================================
function laporkan(R,NIC,nama)
hasStk = isfield(R,'stkFrac');
fprintf('  %-10s %3s %6s %7s %7s %6s %7s %8s %8s %4s\n', ...
    'kasus','#','tTrig','dEest','dEtrue','phi','x [mm]','xdot','lengket','ok');
for i = 1:NIC
    if hasStk, sStk = sprintf('%5.0f%%',100*R.stkFrac(i)); else, sStk = '    -'; end
    if R.trig(i)
        fprintf('  %-10s %3d %6.2f %6.3f%% %6.3f%% %6.1f %7.1f %8.3f %8s %4d\n', ...
            nama, i, R.tTrig(i), 100*R.ratTrig(i), 100*R.ratTrigT(i), ...
            R.phTrig(i)*180/pi, 1e3*R.xTrig(i), R.vTrig(i), sStk, R.ok(i));
    else
        fprintf('  %-10s %3d %6s %7s %7s %6s %7s %8s %8s %4d\n', ...
            nama, i, '-','-','-','-','-','-',sStk,0);
    end
end
m = R.trig;
fprintf('  Ringkas %s: trigger %d/%d, tangkap %d/%d\n', nama, ...
    sum(m), NIC, sum(R.ok), NIC);
if any(m)
    fprintf('    |dE|/E* maks %.3f%%, |phi| maks %.1f deg, |x| maks %.1f mm, |xdot| maks %.2f m/s\n', ...
        100*max(R.ratTrig(m)), max(R.phTrig(m))*180/pi, ...
        1e3*max(abs(R.xTrig(m))), max(abs(R.vTrig(m))));
end
end

%% ---------------------------------------------------------------------
function Pv = varian(P,V,scale,slip)
%VARIAN Salinan parameter plant dengan Fs efektif dan model cabang lepas.
Pv = P;
Pv.Fs = scale*V.FsNom;
Pv.slip = slip;
end

%% ---------------------------------------------------------------------
function s = ringkas(R)
if isfield(R,'stkFrac')
    stk = R.stkFrac;  nb = R.nBreak;  ne = R.nEpisode;
else
    stk = nan(size(R.trig));  nb = nan(size(R.trig));  ne = nan(size(R.trig));
end
s = struct('nTrig',sum(R.trig),'nOk',sum(R.ok), ...
    'fracTrig',mean(R.trig),'fracOk',mean(R.ok), ...
    'fracBox14',mean(~isnan(R.tBoxAll)),'fracBox3',mean(~isnan(R.tBox3)), ...
    'tTrig',R.tTrig,'ratTrig',R.ratTrig,'ratTrigT',R.ratTrigT, ...
    'phTrig',R.phTrig,'xTrig',R.xTrig,'vTrig',R.vTrig,'uTrig',R.uTrig, ...
    'stkFrac',stk,'nBreak',nb,'nEpisode',ne, ...
    'rmsU',R.rmsU,'maxU',R.maxU,'okEach',R.ok,'trigEach',R.trig);
end

%% ---------------------------------------------------------------------
function cetakStick(R,nama)
%CETAKSTICK Ringkasan gesek statik dan sebab kegagalan tangkap.
fprintf('  [%s] lengket %.1f%% sub-langkah: swing-up %.1f%%, balance %.1f%%\n', ...
    nama, 100*mean(R.stkFrac), 100*mean(R.stkFracSw), 100*mean(R.stkFracBal));
fprintf('  [%s] breakaway %.0f/run, episoda lengket %.0f, lengket terpanjang %.2f s\n', ...
    nama, mean(R.nBreak), mean(R.nEpisode), max(R.stkMaxT));
fprintf('  [%s] gagal: rel %d, jatuh %d, tidak tenang %d (dari %d)\n', ...
    nama, sum(R.trig & ~R.railOK), sum(R.trig & ~R.fallOK), ...
    sum(R.trig & R.railOK & R.fallOK & ~R.ok), numel(R.trig));
m = R.trig;
if any(m)
    fprintf('  [%s] fase balance: |x| maks %.1f mm, |phi| maks %.1f deg, |x| akhir %.1f mm\n', ...
        nama, 1e3*max(R.maxXbal(m)), max(R.maxPhBal(m))*180/pi, ...
        1e3*max(abs(R.xEnd(m))));
end
end

%% ---------------------------------------------------------------------
function shade_stick(tt,stk,col)
%SHADE_STICK Arsir selang waktu cart lengket.
d = diff([0 stk 0]);
s1 = find(d == 1);  s2 = find(d == -1) - 1;
yl = ylim;
for i = 1:numel(s1)
    patch([tt(s1(i)) tt(s2(i)) tt(s2(i)) tt(s1(i))], ...
          [yl(1) yl(1) yl(2) yl(2)], col, ...
          'EdgeColor','none','FaceAlpha',0.55);
end
end

%% ---------------------------------------------------------------------
function x = cart_geser(usu,useFF,P,cfg)
%CART_GESER Geser cart 50 ms dari keadaan diam pada duty perintah usu.
%   useFF = true -> duty plant = u_su + (Fk/ku)*tanh(20*u_su), yaitu
%   feedforward tanda sinyal kendali yang dipakai kontroler.
if useFF
    u = usu + (P.Fk/P.ku)*tanh(20*usu);
else
    u = usu;
end
z = [0; -pi; 0; 0];
nT = round(0.05/cfg.Ts);
for k = 1:nT
    z = st_advance(z,u,P,cfg.nsub,cfg.Ts/cfg.nsub);
end
x = abs(z(1));
end

