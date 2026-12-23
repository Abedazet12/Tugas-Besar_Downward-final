%% SW_CASCADE
% Simulasi kaskade lengkap: kick -> swing-up energi (persamaan 3 + 7.32)
% -> handover -> LQR balance, dengan estimasi state ELO dan duty kontinu.
%
% EL4031 Sistem Kendali Multivariabel - Tugas Besar Kit 2
%
% Yang diuji:
%   1. apakah swing-up membawa keadaan ke kotak handover bagian 6
%      (tiga syarat 6.1 + kotak cart tabel 14 dinilai terpisah),
%   2. apakah LQR kemudian menangkapnya menurut kriteria tabel 2 dokumen LQR
%      (|x| <= 0,12 m, |phi| < 1,20 rad, dan keadaan tenang pada 0,8 s terakhir
%       dari horizon 6 s).
%
% Keluaran: hasil/cascade.mat, hasil/ringkasan_cascade.txt,
%   hasil/angka_cascade.json, hasil/fig/fig_cascade*.png
%
% Jalankan dari folder Matlab/swingup setelah sw_design:
%   matlab -batch "sw_cascade"

clear; close all; clc;
here = fileparts(mfilename('fullpath'));
if isempty(here), here = pwd; end
outDir = fullfile(here,'hasil');
figDir = fullfile(outDir,'fig');
if ~exist(outDir,'dir'), mkdir(outDir); end

diaryFile = fullfile(outDir,'ringkasan_cascade.txt');
if exist(diaryFile,'file'), delete(diaryFile); end
diary(diaryFile); diary on;

[P,cfg,G] = sw_params();
fDes = fullfile(outDir,'desain_swingup.mat');
if exist(fDes,'file')
    Sd = load(fDes); G = Sd.D.G;
    fprintf('Gain dimuat dari %s\n', fDes);
else
    fprintf('PERINGATAN: %s tidak ada; memakai gain bawaan sw_params.\n', fDes);
end
[A,B] = sw_lin(P);
[L,C,einfo] = sw_elo_design(P,cfg);

fprintf('=================================================================\n');
fprintf(' KASKADE SWING-UP -> HANDOVER -> LQR\n');
fprintf('=================================================================\n');
fprintf(' Waktu  : %s\n', char(datetime('now','Format','yyyy-MM-dd HH:mm:ss')));
fprintf(' Gain   : ke = %.2f, ki = %.3f, aPump = %.2f m/s^2, wRef = %.2f, zRef = %.2f\n', ...
    G.ke, G.ki, G.aPump, G.wRef, G.zRef);
fprintf('          xRefMax = %.3f m (pudar pada %.2f), kp = %.0f, kd = %.2f, uSwMax = %.2f\n', ...
    G.xRefMax, G.barRef, G.kp, G.kd, G.uSwMax);
fprintf(' FF     : swing-up %s, balance %s\n', cfg.ffMode, cfg.ffModeBal);
fprintf(' ELO    : varian %s (qscale = %.2f, kgain = %.2f), rho = %.4f (tegak)\n', ...
    einfo.variant, einfo.qscale, einfo.kgain, einfo.rhoUp);
fprintf('          sigma_phidot = %.1f mrad/s (desain Riccati), %.1f mrad/s (derau kuantisasi)\n', ...
    1e3*einfo.sigma(4), 1e3*einfo.sigmaQ(4));
fprintf(' Trigger: |dE|/E* <= %.1f%%, |phi| <= %.0f deg, phi*phidot <= 0,\n', ...
    100*cfg.dEThr, cfg.phiThr*180/pi);
if cfg.trigCartTol
    fprintf('          |x| <= %.0f mm, |xdot| <= %.2f m/s (TOLERANSI, bukan tabel 14)\n', ...
        1e3*cfg.cartBoxTrig(1), cfg.cartBoxTrig(2));
else
    fprintf('          |x| <= %.0f mm, |xdot| <= %.2f m/s (tabel 14 apa adanya)\n', ...
        1e3*cfg.cartBox(1), cfg.cartBox(2));
end
fprintf(' Rel    : TIDAK ada penahan mekanis; |x| > %.0f mm = gugur\n', 1e3*cfg.xLim);
fprintf('=================================================================\n');

%% 1. KONDISI AWAL
th0 = [-10 -5 0 5 10]*pi/180;
Z0  = [zeros(1,5); th0 - pi; zeros(1,5); zeros(1,5)];
Z0  = [Z0, [0; -pi+0.02; 0; 0.30], [0; -pi-0.02; 0; -0.30], ...
           [ 0.030; -pi; 0; 0], [-0.030; -pi; 0; 0]];
NIC = size(Z0,2);
fprintf('\n[1] %d kondisi awal; kolom 3 (theta0 = 0, x0 = 0) untuk gambar\n', NIC);

%% 2. KASKADE DENGAN ELO
fprintf('\n[2] KASKADE DENGAN ELO DAN PENGUKURAN TERKUANTISASI\n');
optE = struct('Tmax',cfg.TswMax+cfg.Tend,'elo',true,'L',L,'trigger',true, ...
              'kick',true,'ff',cfg.ffMode,'recCols',3);
RE = sw_sim_core(P,cfg,G,Z0,optE);

fprintf('  %3s %6s %7s %7s %6s %7s %7s %6s %4s\n', ...
    '#','tTrig','dEest%','dEtrue%','phi','x[mm]','xdot','u','ok');
for i = 1:NIC
    if RE.trig(i)
        fprintf('  %3d %6.2f %7.3f %7.3f %6.1f %7.1f %7.3f %6.2f %4d\n', i, RE.tTrig(i), ...
            100*RE.ratTrig(i), 100*RE.ratTrigT(i), RE.phTrig(i)*180/pi, ...
            1e3*RE.xTrig(i), RE.vTrig(i), RE.uTrig(i), RE.ok(i));
    else
        fprintf('  %3d      -       -       -      -       -       -      -    0\n', i);
    end
end
fprintf('  Trigger tercapai    : %d/%d (%.0f%%)\n', sum(RE.trig), NIC, 100*mean(RE.trig));
fprintf('  Tertangkap tabel 2  : %d/%d (%.0f%%)\n', sum(RE.ok), NIC, 100*mean(RE.ok));
fprintf('  Gugur batas rel     : %d/%d (|x| > %.0f mm pada fase swing-up)\n', ...
    sum(~RE.railSwOK), NIC, 1e3*cfg.xLim);
fprintf('  |x| maks fase swing : %.1f mm; |x_r| maks %.1f mm\n', ...
    1e3*max(RE.maxXsw), 1e3*max(RE.maxXref));
m = RE.trig;
fprintf('  |dE|/E* saat trigger: maks %.3f%%, median %.3f%% (estimasi)\n', ...
    100*max(RE.ratTrig(m)), 100*median(RE.ratTrig(m)));
fprintf('                        maks %.3f%%, median %.3f%% (sebenarnya)\n', ...
    100*max(RE.ratTrigT(m)), 100*median(RE.ratTrigT(m)));
fprintf('  |phi| saat trigger  : maks %.1f deg, median %.1f deg\n', ...
    max(RE.phTrig(m))*180/pi, median(RE.phTrig(m))*180/pi);
fprintf('  |x| / |xdot|        : maks %.1f mm / %.3f m/s\n', ...
    1e3*max(abs(RE.xTrig(m))), max(abs(RE.vTrig(m))));
fprintf('  |u| maks seluruh run: %.2f; rms duty fase swing %.3f\n', ...
    max(RE.maxU), mean(RE.rmsU));
fprintf('  Kotak tabel 14 terpenuhi saat handover: %.0f%%\n', 100*mean(~isnan(RE.tBoxAll)));
fprintf('  Tiga syarat 6.1 terpenuhi            : %.0f%%\n', 100*mean(~isnan(RE.tBox3)));
okFail = RE.trig & ~RE.ok;
fprintf('  Gagal karena rel %.0f, jatuh %.0f, tidak tenang %.0f\n', ...
    sum(okFail & ~RE.railOK), sum(okFail & ~RE.fallOK), ...
    sum(okFail & RE.railOK & RE.fallOK));

%% 3. PEMBANDING: STATE SEBENARNYA (TANPA ELO DAN TANPA KUANTISASI)
fprintf('\n[3] PEMBANDING: STATE SEBENARNYA\n');
cfgI = cfg; cfgI.quant = false;
optI = optE; optI.elo = false;
RI = sw_sim_core(P,cfgI,G,Z0,optI);
fprintf('  Trigger %d/%d, tertangkap %d/%d\n', sum(RI.trig), NIC, sum(RI.ok), NIC);
H = RE.H;  nH = numel(H.t);
eRMSx = sqrt(mean((reshape(H.Zh(3,1,1:nH),1,[])-reshape(H.Z(3,1,1:nH),1,[])).^2));
eRMSw = sqrt(mean((reshape(H.Zh(4,1,1:nH),1,[])-reshape(H.Z(4,1,1:nH),1,[])).^2));
fprintf('  Galat RMS ELO: xdot %.1f mm/s, phidot %.1f mrad/s\n', 1e3*eRMSx, 1e3*eRMSw);

%% 4. GAMBAR
fsL = 9; lw = 1.2;
c1 = [0.15 0.45 0.75]; c2 = [0.85 0.35 0.10]; c3 = [0.40 0.60 0.35];
t = reshape(H.t,1,[]);  kT = RE.kTrig(3);
if ~isfinite(kT), kT = 1; end
phw = reshape(sw_wrap(H.Z(2,1,1:nH)),1,[]);
epr = reshape(H.Ep(1,1:nH),1,[])/P.Estar;
xx  = reshape(H.Z(1,1,1:nH),1,[]);
uu  = reshape(H.U(1,1:nH),1,[]);

f = figure('Visible','off','Position',[60 60 900 700],'Color','w');
subplot(4,1,1); hold on; grid on;
plot(t,phw*180/pi,'LineWidth',lw,'Color',c1);
yline(30,'r--'); yline(-30,'r--'); yline(0,'k:');
plot(t(kT),phw(kT)*180/pi,'rp','MarkerSize',13,'MarkerFaceColor','r');
ylabel('\phi [deg]'); title('Sudut dari tegak; titik merah = handover','FontSize',fsL);
subplot(4,1,2); hold on; grid on;
plot(t,100*epr,'LineWidth',lw,'Color',c2);
yline(99,'k--'); yline(101,'k--'); yline(100,'k:');
plot(t(kT),100*epr(kT),'rp','MarkerSize',13,'MarkerFaceColor','r');
ylabel('E_p/E^* [%]'); title('Energi pendulum dan banda target 1%','FontSize',fsL);
subplot(4,1,3); hold on; grid on;
plot(t,1e3*xx,'LineWidth',lw,'Color',c3);
yl = 1e3*max(cfg.xLim, max(abs(xx))+0.01);
ylim([-yl yl]);
yline(1e3*cfg.xLim,'r--','LineWidth',1.1); yline(-1e3*cfg.xLim,'r--','LineWidth',1.1);
yline(1e3*cfg.cartBox(1),'b:','LineWidth',1.0); yline(-1e3*cfg.cartBox(1),'b:','LineWidth',1.0);
ylabel('x [mm]');
title(sprintf(['Posisi cart; garis merah = batas rel %.0f mm (gugur), ' ...
    'titik-titik = kotak handover %.0f mm'], 1e3*cfg.xLim, 1e3*cfg.cartBox(1)), ...
    'FontSize',fsL);
subplot(4,1,4); hold on; grid on;
plot(t,uu,'LineWidth',0.8,'Color',[0.3 0.3 0.3]);
yline(1,'k--'); yline(-1,'k--'); yline(G.uSwMax,'b:'); yline(-G.uSwMax,'b:');
xlabel('t [s]'); ylabel('u [duty]');
title(sprintf('Duty; garis titik-titik: batas swing-up %.2f; handover t = %.2f s', ...
    G.uSwMax, RE.tTrig(3)),'FontSize',fsL);
print(f,'-dpng','-r150',fullfile(figDir,'fig_cascade.png')); close(f);

f = figure('Visible','off','Position',[60 60 620 460],'Color','w'); hold on; grid on;
phg = linspace(-3.2,3.2,600);
whg = sqrt(max(2*(P.Estar - P.mgl*(cos(phg)+1))/P.Jp,0));
plot(phg, whg,'k--','LineWidth',0.9); plot(phg,-whg,'k--','LineWidth',0.9);
plot(phw,reshape(H.Z(4,1,1:nH),1,[]),'-','LineWidth',0.9,'Color',c1);
xline( 30*pi/180,'r:','LineWidth',1.2); xline(-30*pi/180,'r:','LineWidth',1.2);
plot(phw(1),0,'ko','MarkerSize',7);
if RE.trig(3)
    plot(phw(kT),H.Z(4,1,kT),'rp','MarkerSize',13,'MarkerFaceColor','r');
end
xlabel('\phi [rad]'); ylabel('d\phi/dt [rad/s]');
title('Potret fase: trayektori, orbit heteroclinic (putus), batas 30^\circ','FontSize',fsL);
print(f,'-dpng','-r150',fullfile(figDir,'fig_fase_handover.png')); close(f);

f = figure('Visible','off','Position',[60 60 700 380],'Color','w'); hold on; grid on;
plot(RE.phTrig(m)*180/pi,100*RE.ratTrig(m),'o','MarkerSize',8,'LineWidth',1.4, ...
    'MarkerFaceColor',[0.55 0.75 0.95]);
plot(RE.phTrigT(m)*180/pi,100*RE.ratTrigT(m),'s','MarkerSize',7,'LineWidth',1.2);
yline(100*cfg.dEThr,'r--','LineWidth',1.2);
xline(cfg.phiThr*180/pi,'r--','LineWidth',1.2);
xlabel('|phi| saat trigger [deg]'); ylabel('|dE|/E^* [%]');
title('Keadaan saat handover terhadap kotak bagian 6','FontSize',fsL);
legend({'estimasi ELO','keadaan sebenarnya','batas 1% / 30^\circ'}, ...
    'Location','northeast','FontSize',7);
xlim([0 32]); ylim([0 1.3]);
print(f,'-dpng','-r150',fullfile(figDir,'fig_trigger.png')); close(f);

f = figure('Visible','off','Position',[60 60 850 380],'Color','w');
subplot(2,1,1); hold on; grid on;
plot(t,reshape(H.Zh(3,1,1:nH),1,[])-reshape(H.Z(3,1,1:nH),1,[]),'LineWidth',1.0);
yline(0,'k:'); ylabel('\delta{\itx}dot [m/s]');
title('Galat estimasi kecepatan cart oleh ELO','FontSize',fsL);
subplot(2,1,2); hold on; grid on;
plot(t,reshape(H.Zh(4,1,1:nH),1,[])-reshape(H.Z(4,1,1:nH),1,[]),'LineWidth',1.0,'Color',c2);
yline(0,'k:'); ylabel('\delta{\it\phi}dot [rad/s]'); xlabel('t [s]');
title('Galat estimasi kecepatan sudut oleh ELO','FontSize',fsL);
print(f,'-dpng','-r150',fullfile(figDir,'fig_elo.png')); close(f);

%% 5. SIMPAN
R = struct();
R.tanggal = char(datetime('now','Format','yyyy-MM-dd HH:mm:ss'));
R.P = P; R.cfg = cfg; R.G = G; R.L = L; R.Z0 = Z0; R.NIC = NIC;
R.ELO = RE; R.ideal = RI; R.eRMS = [eRMSx eRMSw];
R.fracTrig = mean(RE.trig); R.fracOk = mean(RE.ok);
R.fracBox14 = mean(~isnan(RE.tBoxAll)); R.fracBox3 = mean(~isnan(RE.tBox3));
save(fullfile(outDir,'cascade.mat'),'R');

J = struct();
J.ke = G.ke; J.ki = G.ki; J.aPump = G.aPump; J.wRef = G.wRef; J.zRef = G.zRef;
J.xRefMax = G.xRefMax; J.barRef = G.barRef; J.kp = G.kp; J.kd = G.kd;
J.uSwMax = G.uSwMax;
J.NIC = NIC; J.nTrig = sum(RE.trig); J.nOk = sum(RE.ok);
J.nRailViol = sum(~RE.railSwOK);
J.maxXsw = max(RE.maxXsw); J.maxXref = max(RE.maxXref); J.maxXcom = max(RE.maxXcom);
J.fracTrig = mean(RE.trig); J.fracOk = mean(RE.ok);
J.fracBox14 = mean(~isnan(RE.tBoxAll)); J.fracBox3 = mean(~isnan(RE.tBox3));
J.fracTrigI = mean(RI.trig); J.fracOkI = mean(RI.ok);
J.tTrig = RE.tTrig; J.ratTrig = RE.ratTrig; J.ratTrigT = RE.ratTrigT;
J.phTrig = RE.phTrig; J.phTrigT = RE.phTrigT;
J.xTrig = RE.xTrig; J.vTrig = RE.vTrig; J.uTrig = RE.uTrig;
J.wTrig = RE.wTrig;
J.maxU = max(RE.maxU); J.rmsU = mean(RE.rmsU);
J.eRMSx = eRMSx; J.eRMSw = eRMSw;
J.rhoUp = einfo.rhoUp; J.sigma = einfo.sigma;
J.eloVariant = einfo.variant; J.eloKgain = einfo.kgain; J.eloSigmaQ = einfo.sigmaQ;
J.okEach = RE.ok; J.trigEach = RE.trig;
J.railOK = RE.railOK; J.fallOK = RE.fallOK;
J.nRail = sum(okFail & ~RE.railOK); J.nFall = sum(okFail & ~RE.fallOK);
J.eloRMSx = eRMSx; J.eloRMSw = eRMSw;
fid = fopen(fullfile(outDir,'angka_cascade.json'),'w');
fprintf(fid,'%s',jsonencode(J)); fclose(fid);

fprintf('\nBerkas: %s\n', outDir);
diary off;



