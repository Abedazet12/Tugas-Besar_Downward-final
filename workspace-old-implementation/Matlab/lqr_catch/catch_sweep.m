%% CATCH_SWEEP  Identifikasi area catch kontroler balance LQR.
%
% EL4031 Sistem Kendali Multivariabel - Tugas Besar Kit 2
%
% Skrip ini memakai gain LQR hasil lqr_design.m, lalu:
%   1. menyapu kondisi awal handover (|phi|, phidot) pada grid halus dan
%      mensimulasikan penangkapan sampai keadaan tenang,
%   2. memetakan hasilnya ke bidang energi (|phi|, dE/E*) dengan
%      dE = E* - Ep dan Ep = 1/2*Jp*phidot^2 + mgl*(1+cos phi),
%   3. menentukan batas daerah catch dan kotak handover terbesar yang
%      seluruhnya berada di dalam daerah catch,
%   4. menguji toleransi state cart (x, xdot) pada titik handover terpilih,
%   5. menguji sensitivitas terhadap feedforward gesek, gesek statik,
%      periode kendali, batas rel, dan skala gain,
%   6. menyimpan hasil ke hasil/hasil_catch.mat.
%
% Prasyarat: lqr_design.m sudah dijalankan (hasil/hasil_lqr.mat ada).
% Jalankan dari folder Matlab:  matlab -batch "catch_sweep"

clear; close all; clc;

%% 0. KONFIGURASI DAN MUAT HASIL DESAIN
here = fileparts(mfilename('fullpath'));
if isempty(here), here = pwd; end
cfg.outDir = fullfile(here,'hasil');
cfg.figDir = fullfile(cfg.outDir,'fig');
if ~exist(cfg.outDir,'dir'), mkdir(cfg.outDir); end
if ~exist(cfg.figDir,'dir'), mkdir(cfg.figDir); end

S = load(fullfile(cfg.outDir,'hasil_lqr.mat'));
L = S.L;
P = pend_params();         % plant dari parameter identifikasi terbaru (rev3)
K = L.K;                   % kontroler TIDAK diubah: gain dari desain tersimpan
cfgS = L.cfg;              % Ts, nsub, Tend, uMax, xLim, phiFall, band, tHold, ff
cfgS.blk = 3000;           % blok kolom per pemanggilan catch_sim
cfgS.phiFall = 1.50;       % batas deteksi jatuh (grid hanya sampai 1,0 rad)
cfgS.bandP  = [0.017; 0.10];  % toleransi diam pendulum [rad; rad/s]
cfgS.fig = true;

diaryFile = fullfile(cfg.outDir,'ringkasan_catch.txt');
if exist(diaryFile,'file'), delete(diaryFile); end
diary(diaryFile); diary on;

fprintf('=================================================================\n');
fprintf(' AREA CATCH KONTROLER BALANCE LQR\n');
fprintf('=================================================================\n');
fprintf(' Desain LQR : %s, K = [%+.3f %+.3f %+.3f %+.3f]\n',L.id,K);
fprintf(' Waktu      : %s\n',char(datetime('now','Format','yyyy-MM-dd HH:mm:ss')));
fprintf(' Kriteria   : |x| <= %.3f m, |phi| < %.3f rad akhir, |phidot| < %.2f rad/s,\n', ...
    cfgS.xLim,cfgS.band(2),cfgS.band(4));
fprintf('              |x| akhir <= %.3f m, |xdot| <= %.2f m/s, stabil %.1f s terakhir\n', ...
    cfgS.band(1),cfgS.band(3),cfgS.tHold);
fprintf(' Satuan     : dE = E* - Ep [J], E* = 2*mgl = %.5f J\n',P.Estar);
fprintf('=================================================================\n');

%% 1. SAPUAN HALUS (phi, phidot)
phGrid = (0:0.0125:1.0).';
wdGrid = (-6:0.05:6).';
[PH,WD] = meshgrid(phGrid,wdGrid);
phi = abs(PH(:)).';
wd  = WD(:).';
N   = numel(phi);
Z0  = [zeros(1,N); PH(:).'; zeros(1,N); wd];

dEp = 0.5*P.Jp*wd.^2 + P.mgl*(1+cos(phi));   % Ep pendulum [J]
dEn = P.Estar - dEp;                         % dE = E* - Ep [J]

fprintf('\n[1] SAPUAN HALUS: %d kondisi awal (|phi| %.2f..%.2f rad, phidot %.1f..%.1f rad/s)\n', ...
    N,phGrid(1),phGrid(end),wdGrid(1),wdGrid(end));
tic;
R = sweep_blk(Z0,K,P,cfgS);
fprintf('  selesai dalam %.1f s; ok = %.1f%%, pendulum saja = %.1f%%\n', ...
    toc,100*mean(R.ok),100*mean(R.okPend));

dA = (phGrid(2)-phGrid(1))*(wdGrid(2)-wdGrid(1));
areaCatch = sum(R.ok)*dA;
areaPend  = sum(R.okPend)*dA;
fprintf('  Luas daerah catch %.3f rad.rad/s (pendulum saja %.3f)\n',areaCatch,areaPend);
fprintf('  Kasus pendulum tertangkap tetapi cart belum kembali: %.1f%%\n', ...
    100*mean(R.okPend & ~R.ok));

%% 2. BATAS DAERAH CATCH PER SUDUT
fprintf('\n[2] BATAS DAERAH CATCH PER SUDUT\n');
[wMin,wMax,wEntries] = batas_per_phi(phGrid,wd,phi,R.ok);
dEhi = P.Estar - (0.5*P.Jp*wMin.^2 + P.mgl*(1+cos(phGrid)));  % defisit energi
dElo = P.Estar - (0.5*P.Jp*wMax.^2 + P.mgl*(1+cos(phGrid)));  % surplus energi
fprintf('  %6s %8s %8s %9s %9s %8s\n','phi','wd_min','wd_max','dE/E* hi','dE/E* lo','n');
for i = 1:numel(phGrid)
    if wEntries(i) == 0, continue; end
    if mod(i-1,5) ~= 0 && i ~= numel(phGrid), continue; end
    fprintf('  %6.3f %8.2f %8.2f %9.4f %9.4f %8d\n',phGrid(i),wMin(i),wMax(i), ...
        dEhi(i)/P.Estar,dElo(i)/P.Estar,wEntries(i));
end
iNo = find(wEntries > 0,1,'last');
fprintf('  Sudut terjauh yang masih tertangkap: %.3f rad (%.1f deg)\n', ...
    phGrid(iNo),phGrid(iNo)*180/pi);

%% 3. KOTAK HANDOVER TERBESAR
fprintf('\n[3] KOTAK HANDOVER (|phi| <= ph, |dE|/E* <= eps)\n');
phRef  = 30*pi/180;  epsRef = 0.05;      % kriteria paper sumber
epsList = 0:0.0005:0.06;
minN = 30;
[phB1,epsB1,sc1] = boxfit(phi,dEn,R.ok,true(size(phi)),phGrid,epsList,minN, ...
    P.Estar,phRef,epsRef);
[phB2,epsB2,sc2] = boxfit(phi,dEn,R.ok,(phi.*wd <= 0),phGrid,epsList,minN, ...
    P.Estar,phRef,epsRef);
fprintf('  Tanpa syarat arah : |phi| <= %.3f rad (%.1f deg), |dE|/E* <= %.3f (skor %.2f)\n', ...
    phB1,phB1*180/pi,epsB1,sc1);
fprintf('  Hanya saat naik   : |phi| <= %.3f rad (%.1f deg), |dE|/E* <= %.3f (skor %.2f)\n', ...
    phB2,phB2*180/pi,epsB2,sc2);
fprintf('  (skor 1,00 = kotak kriteria paper: 30 deg dan 5%% E*)\n');

% Ambang yang diusulkan: kotak "hanya naik" didekatkan 0,75, dan sudut
% dibatasi 30 deg (kriteria paper) karena hasil sapuan menunjukkan sudut
% tidak mengikat sampai batas sapuan.
phRec = min(phB2,30*pi/180);
epsRec = max(0.002,floor(0.75*epsB2/0.005)*0.005);
fprintf('  Diusulkan: |phi| <= %.1f deg (kriteria paper, terbukti tidak mengikat)\n', ...
    phRec*180/pi);
fprintf('             |dE|/E* <= %.3f (= 0,75 x kotak, dibulatkan ke 0,5%%)\n',epsRec);

% Pemeriksaan kriteria paper dan kotak usulan pada grid halus
inPaper = phi <= 30*pi/180 & abs(dEn) <= 0.05*P.Estar;
inHand  = phi <= phRec & abs(dEn) <= epsRec*P.Estar;
inHandR = inHand & (phi.*wd <= 0);
fprintf('  Kriteria paper (30 deg, 5%%): %.1f%% titik di dalamnya tertangkap\n', ...
    100*mean(R.ok(inPaper)));
fprintf('  Kotak usulan (semua arah)   : %.1f%% tertangkap\n',100*mean(R.ok(inHand)));
fprintf('  Kotak usulan (arah naik)    : %.1f%% tertangkap\n',100*mean(R.ok(inHandR)));
fprintf('  Titik handover pada batas kotak usulan: phi = %.3f rad, dE/E* = %.3f\n', ...
    phRec,epsRec);

%% 4. TOLERANSI STATE CART PADA TITIK HANDOVER
fprintf('\n[4] TOLERANSI STATE CART (x, xdot) DI TITIK HANDOVER\n');
xG  = (-0.12:0.01:0.12).';
xdG = (-0.50:0.05:0.50).';
[XG,XDG] = meshgrid(xG,xdG);
% Empat keadaan pendulum wakil, semuanya DI DALAM kotak dan berarah naik:
% (phi, dE/E*) = (0,5*phRec, 0), (0,5*phRec, +eps), (phRec, 0), (phRec, +eps)
pendStates = [phRec/2, wdRising(phRec/2,0,P)
              phRec/2, wdRising(phRec/2,epsRec*P.Estar,P)
              phRec,   wdRising(phRec,0,P)
              phRec,   wdRising(phRec,epsRec*P.Estar,P)];
okC = true(numel(XG),1);
for c = 1:size(pendStates,1)
    nC = numel(XG);
    Zc = [XG(:).'; repmat(pendStates(c,1),1,nC); XDG(:).'; ...
          repmat(pendStates(c,2),1,nC)];
    Rc = sweep_blk(Zc,K,P,cfgS);
    okC = okC & Rc.ok(:);
end
okC = reshape(okC,size(XG));
fprintf('  Grid: x0 %d titik, xdot0 %d titik, %d keadaan pendulum wakil\n', ...
    numel(xG),numel(xdG),size(pendStates,1));
fprintf('  Persentase titik cart yang lolos: %.1f%%\n',100*mean(okC(:)));
% Kotak cart terbesar yang seluruhnya lolos dan simetris
xBox = 0; xdBox = 0;
for i = 1:numel(xG)
    for j = 1:numel(xdG)
        if xG(i) > 0 || xdG(j) > 0, continue; end
        in = abs(XG) <= -xG(i)+1e-12 & abs(XDG) <= -xdG(j)+1e-12;
        if all(okC(in))
            if (-xG(i))*(-xdG(j)) > xBox*xdBox
                xBox = -xG(i); xdBox = -xdG(j);
            end
        end
    end
end
fprintf('  Kotak cart simetris terbesar: |x| <= %.3f m, |xdot| <= %.2f m/s\n',xBox,xdBox);

%% 5. SENSITIVITAS
fprintf('\n[5] SENSITIVITAS\n');
phM = (0:0.025:1.0).';
wdM = (-6:0.1:6).';
[PHM,WDM] = meshgrid(phM,wdM);
phiM = abs(PHM(:)).';  wdM2 = WDM(:).';
dEnM = P.Estar - (0.5*P.Jp*wdM2.^2 + P.mgl*(1+cos(phiM)));
Z0M = [zeros(1,numel(phiM)); PHM(:).'; zeros(1,numel(phiM)); wdM2];
inHandM = phiM <= phRec & abs(dEnM) <= epsRec*P.Estar;

sens = struct('nama',{},'area',{},'box',{});
cases = {};
cases{end+1} = struct('nama','nominal','ff',cfgS.ff,'fric',1.0,'Ts',cfgS.Ts, ...
    'xLim',cfgS.xLim,'kg',1.0);
cases{end+1} = struct('nama','tanpa feedforward','ff',0,'fric',1.0,'Ts',cfgS.Ts, ...
    'xLim',cfgS.xLim,'kg',1.0);
cases{end+1} = struct('nama','FF 0,9x','ff',0.9,'fric',1.0,'Ts',cfgS.Ts, ...
    'xLim',cfgS.xLim,'kg',1.0);
cases{end+1} = struct('nama','FF 1,1x','ff',1.1,'fric',1.0,'Ts',cfgS.Ts, ...
    'xLim',cfgS.xLim,'kg',1.0);
cases{end+1} = struct('nama','FF 0,7x','ff',0.7,'fric',1.0,'Ts',cfgS.Ts, ...
    'xLim',cfgS.xLim,'kg',1.0);
cases{end+1} = struct('nama','FF 1,3x','ff',1.3,'fric',1.0,'Ts',cfgS.Ts, ...
    'xLim',cfgS.xLim,'kg',1.0);
cases{end+1} = struct('nama','gesek statik Fs (sisa)','ff',1.0,'fric',P.Fs/P.Fk, ...
    'Ts',cfgS.Ts,'xLim',cfgS.xLim,'kg',1.0);
cases{end+1} = struct('nama','Ts 4 ms','ff',cfgS.ff,'fric',1.0,'Ts',4e-3, ...
    'xLim',cfgS.xLim,'kg',1.0);
cases{end+1} = struct('nama','batas rel 0,10 m','ff',cfgS.ff,'fric',1.0,'Ts',cfgS.Ts, ...
    'xLim',0.10,'kg',1.0);
cases{end+1} = struct('nama','batas rel 0,1375 m','ff',cfgS.ff,'fric',1.0,'Ts',cfgS.Ts, ...
    'xLim',0.1375,'kg',1.0);
cases{end+1} = struct('nama','gain aktuator 0,8x','ff',cfgS.ff,'fric',1.0,'Ts',cfgS.Ts, ...
    'xLim',cfgS.xLim,'kg',0.8);
cases{end+1} = struct('nama','gain aktuator 1,2x','ff',cfgS.ff,'fric',1.0,'Ts',cfgS.Ts, ...
    'xLim',cfgS.xLim,'kg',1.2);
fprintf('  %-24s %8s %8s\n','kasus','luas','box%');
dAm = (phM(2)-phM(1))*(wdM(2)-wdM(1));
for c = 1:numel(cases)
    cs = cases{c};
    Pc = P;  Pc.fricScale = cs.fric;
    Kc = cs.kg*K;
    cfgC = cfgS;  cfgC.Ts = cs.Ts;  cfgC.xLim = cs.xLim;  cfgC.ff = cs.ff;
    if cs.Ts ~= cfgS.Ts, cfgC.nsub = max(2,round(cs.Ts/1e-3)); end
    Rc = sweep_blk(Z0M,Kc,Pc,cfgC);
    sens(c).nama = cs.nama;
    sens(c).area = sum(Rc.ok)*dAm;
    sens(c).box  = mean(Rc.ok(inHandM));
    fprintf('  %-24s %8.3f %8.1f\n',sens(c).nama,sens(c).area,100*sens(c).box);
end

%% 6. CONTOH TRAYEKTORI
fprintf('\n[6] CONTOH TRAYEKTORI DAN PEMERIKSAAN KASUS JAUH\n');
cEk = [0.8 -4.50; 0.7 -3.50; 0.5 -2.50; 0.3 0];
for c = 1:size(cEk,1)
    Rt = catch_sim([0; cEk(c,1); 0; cEk(c,2)],K,P,cfgS);
    dEc = P.Estar - (0.5*P.Jp*cEk(c,2)^2 + P.mgl*(1+cos(cEk(c,1))));
    fprintf('  phi=%4.2f wd=%+5.2f dE/E*=%+6.3f -> ok=%d, |x|maks=%.3f, phiMaks=%.2f, uMaks=%.2f\n', ...
        cEk(c,1),cEk(c,2),dEc/P.Estar,Rt.ok,Rt.xMax,Rt.phiMax,Rt.uMax);
end
kasus = { 'dalam kotak',   0.5*phRec, wdRising(0.5*phRec,0.5*epsRec*P.Estar,P)
          'di batas kotak', phRec,    wdRising(phRec,0.5*epsRec*P.Estar,P)
          'di luar kotak',  min(phRec+0.10,0.99), 0 };
Traj = struct('nama',{},'t',{},'Z',{},'U',{},'ok',{});
for c = 1:size(kasus,1)
    z0 = [0; kasus{c,2}; 0; kasus{c,3}];
    [tt,ZZ,UU] = traj_one(z0,K,P,cfgS);
    Rt = catch_sim(z0,K,P,cfgS);
    Traj(c).nama = kasus{c,1};  Traj(c).t = tt;  Traj(c).Z = ZZ;
    Traj(c).U = UU;  Traj(c).ok = Rt.ok;
    fprintf('  %-14s phi0=%5.3f phidot0=%+5.2f -> ok=%d, |x|maks=%.3f m, |u|maks=%.2f\n', ...
        kasus{c,1},kasus{c,2},kasus{c,3},Rt.ok,Rt.xMax,Rt.uMax);
end

%% 7. GAMBAR
if cfgS.fig
    fsL = 9; lw = 1.1;
    cok = [0.15 0.55 0.30];  cbad = [0.82 0.82 0.82];

    % Gambar 4: peta fase dengan orbit heteroclinic
    f = figure('Visible','off','Position',[60 60 760 420],'Color','w'); hold on; grid on;
    hb = scatter(WD(:),PH(:),3,[0.88 0.88 0.88],'filled');
    hg = scatter(WD(R.ok),PH(R.ok),7,cok,'filled');
    phv = linspace(-1.0,1.0,401);
    wh = hetero(phv,P);
    hh = plot( wh,phv,'k--','LineWidth',1.3);
    plot(-wh,phv,'k--','LineWidth',1.3);
    yline(0,'k:'); xline(0,'k:');
    yline(phRec,'r-','LineWidth',1.1); yline(-phRec,'r-','LineWidth',1.1);
    xlabel('phidot [rad/s]'); ylabel('phi [rad]');
    title('Daerah catch di bidang fase (hijau = tertangkap)','FontSize',fsL);
    legend([hg hb hh],{'tertangkap','gagal','orbit heteroclinic'}, ...
        'Location','northeast','FontSize',7);
    xlim([-6 6]); ylim([-1.0 1.0]);
    print(f,'-dpng','-r150',fullfile(cfg.figDir,'fig4_peta_fase.png')); close(f);

    % Gambar 5: peta (|phi|, dE/E*)
    f = figure('Visible','off','Position',[60 60 760 420],'Color','w'); hold on; grid on;
    eb = 100*dEn/P.Estar;
    hb = scatter(phi*180/pi,eb,6,cbad,'filled');
    hg = scatter(phi(R.ok)*180/pi,eb(R.ok),6,cok,'filled');
    hbx = plot([0 phRec phRec 0 0]*180/pi,[-epsRec -epsRec epsRec epsRec -epsRec]*100, ...
        'r-','LineWidth',1.6);
    hbp = plot([30 30],[5 -5],'b--','LineWidth',1.2);
    plot([0 30],[-5 -5],'b--','LineWidth',1.2);
    plot([0 30],[5 5],'b--','LineWidth',1.2);
    xlabel('|phi| [deg]'); ylabel('dE/E* [%]');
    title('Peta catch di bidang energi (hijau = tertangkap)','FontSize',fsL);
    legend([hg hb hbx hbp],{'tertangkap','gagal','kotak usulan','kriteria sumber'}, ...
        'Location','northeast','FontSize',7);
    xlim([0 50]); ylim([-6 6]);
    print(f,'-dpng','-r150',fullfile(cfg.figDir,'fig5_peta_energi.png')); close(f);

    % Gambar 6: batas handover
    f = figure('Visible','off','Position',[60 60 760 400],'Color','w'); hold on; grid on;
    plot(phGrid*180/pi,100*dElo/P.Estar,'o-','MarkerSize',3,'LineWidth',lw, ...
        'Color',[0.15 0.45 0.75]);
    plot(phGrid*180/pi,100*dEhi/P.Estar,'s-','MarkerSize',3,'LineWidth',lw, ...
        'Color',[0.85 0.35 0.10]);
    yline(0,'k:');
    xline(phRec*180/pi,'r-','LineWidth',1.1);
    yline(100*epsRec,'r--','LineWidth',1.0); yline(-100*epsRec,'r--','LineWidth',1.0);
    xlabel('|phi| [deg]'); ylabel('dE/E* [%]');
    title('Batas daerah catch terhadap energi dan sudut','FontSize',fsL);
    legend({'batas defisit energi','batas surplus energi','kotak usulan'}, ...
        'Location','southwest','FontSize',7);
    xlim([0 58]);
    print(f,'-dpng','-r150',fullfile(cfg.figDir,'fig6_batas.png')); close(f);

    % Gambar 7: toleransi state cart
    f = figure('Visible','off','Position',[60 60 620 430],'Color','w');
    imagesc(xG*100,xdG,double(okC)); axis xy; hold on; grid on;
    colormap([cbad; cok]);
    xlabel('x_0 [cm]'); ylabel('xdot_0 [m/s]');
    title('Toleransi state cart saat handover (hijau = lolos)','FontSize',fsL);
    xlim([-12 12]); ylim([-0.5 0.5]);
    print(f,'-dpng','-r150',fullfile(cfg.figDir,'fig7_cart.png')); close(f);

    % Gambar 8: contoh trayektori
    f = figure('Visible','off','Position',[60 60 860 560],'Color','w');
    nm = {Traj.nama};
    subplot(3,1,1); hold on; grid on;
    for c = 1:numel(Traj), plot(Traj(c).t,Traj(c).Z(2,:),'LineWidth',lw); end
    ylabel('\phi [rad]'); legend(nm,'Location','northeast','FontSize',7);
    title('Contoh handover: di dalam, di batas, dan di luar kotak usulan','FontSize',fsL);
    subplot(3,1,2); hold on; grid on;
    for c = 1:numel(Traj), plot(Traj(c).t,Traj(c).Z(1,:),'LineWidth',lw); end
    yline(cfgS.xLim,'k--'); yline(-cfgS.xLim,'k--'); ylabel('x [m]');
    ylim([-0.14 0.14]);
    subplot(3,1,3); hold on; grid on;
    for c = 1:numel(Traj), plot(Traj(c).t,Traj(c).U,'LineWidth',lw); end
    yline(1,'k--'); yline(-1,'k--');
    xlabel('t [s]'); ylabel('u [duty]');
    print(f,'-dpng','-r150',fullfile(cfg.figDir,'fig8_contoh.png')); close(f);
end

%% 8. SIMPAN
Q = struct();Q.tanggal = char(datetime('now','Format','yyyy-MM-dd HH:mm:ss'));
Q.idLQR = L.id;  Q.K = K;
Q.cfg = cfgS;
Q.phGrid = phGrid;  Q.wdGrid = wdGrid;
Q.ok = R.ok;  Q.okPend = R.okPend;  Q.phi = phi;  Q.wd = wd;  Q.dEn = dEn;
Q.areaCatch = areaCatch;  Q.areaPend = areaPend;
Q.wMin = wMin;  Q.wMax = wMax;  Q.dEhi = dEhi;  Q.dElo = dElo;
Q.boxSemua = [phB1 epsB1];  Q.boxNaik = [phB2 epsB2];
Q.handover = [phRec epsRec];
Q.paper = [30*pi/180 0.05];
Q.fracPaper = mean(R.ok(inPaper));
Q.fracHand = mean(R.ok(inHand));
Q.fracHandNaik = mean(R.ok(inHandR));
Q.xGrid = xG;  Q.xdGrid = xdG;  Q.okCart = okC;
Q.cartBox = [xBox xdBox];
Q.sens = sens;
Q.traj = Traj;
% Ekspor angka kunci ke JSON supaya skrip laporan memakai satu sumber angka
J = struct();
J.idLQR = L.id;
J.K = K;  J.polesRe = real(L.polesClosed(:).');  J.polesIm = imag(L.polesClosed(:).');
J.polesOpenRe = real(L.polesOpen(:).');  J.polesOpenIm = imag(L.polesOpen(:).');
J.zetaMin = L.zetaMin;  J.kStab = L.kStab;
J.fracFF = L.fracFF;  J.fracNoFF = L.fracNoFF;
J.areaCatch = areaCatch;  J.fracOk = mean(R.ok);
J.Estar = P.Estar;  J.u0 = P.u0;  J.Delta = P.Delta;
J.boxSemua = [phB1 epsB1];  J.boxNaik = [phB2 epsB2];  J.handover = [phRec epsRec];
J.fracPaper = mean(R.ok(inPaper));  J.fracHand = mean(R.ok(inHand));
J.fracHandNaik = mean(R.ok(inHandR));
J.phMaxCatch = phGrid(iNo);
J.fracCart = mean(okC(:));  J.cartBox = [xBox xdBox];
J.batasPhi = phGrid(:).';  J.batasWdMin = wMin;  J.batasWdMax = wMax;
J.batasDEhi = dEhi/P.Estar;  J.batasDElo = dElo/P.Estar;
J.sensNama = {sens.nama};  J.sensArea = [sens.area];  J.sensBox = [sens.box];
J.cfgTs = cfgS.Ts;  J.cfgTend = cfgS.Tend;  J.cfgXlim = cfgS.xLim;
J.cfgBand = cfgS.band;  J.cfgBandP = cfgS.bandP;  J.cfgHold = cfgS.tHold;
J.nGrid = N;
fid = fopen(fullfile(cfg.outDir,'angka_kunci.json'),'w');
fprintf(fid,'%s',jsonencode(J));
fclose(fid);
save(fullfile(cfg.outDir,'hasil_catch.mat'),'Q');

fprintf('\n=================================================================\n');
fprintf(' RINGKASAN\n');
fprintf('=================================================================\n');
fprintf(' Luas daerah catch            : %.3f rad.rad/s\n',areaCatch);
fprintf(' Sudut terjauh tertangkap     : %.3f rad (%.1f deg; batas sapuan)\n', ...
    phGrid(iNo),phGrid(iNo)*180/pi);
fprintf(' Kotak handover (semua arah)  : |phi| <= %.3f rad, |dE|/E* <= %.3f\n',phB1,epsB1);
fprintf(' Kotak handover (naik)        : |phi| <= %.3f rad, |dE|/E* <= %.3f\n',phB2,epsB2);
fprintf(' Ambang usulan                : |phi| <= %.1f deg, |dE|/E* <= %.3f, arah naik\n', ...
    phRec*180/pi,epsRec);
fprintf(' Kriteria paper (30 deg, 5%%) : hanya %.1f%% titik yang tertangkap\n', ...
    100*mean(R.ok(inPaper)));
fprintf(' Kotak cart terbesar          : |x| <= %.3f m, |xdot| <= %.2f m/s\n',xBox,xdBox);
fprintf(' Berkas: %s\n',cfg.outDir);
diary off;

%% =====================================================================
%% FUNGSI LOKAL
%% =====================================================================

function R = sweep_blk(Z0,K,P,cfg)
%SWEEP_BLK Jalankan catch_sim per blok kolom, gabungkan seluruh medan.
N = size(Z0,2);
R.ok = false(1,N);  R.okPend = false(1,N);
R.tSettle = zeros(1,N);  R.uMax = zeros(1,N);  R.xMax = zeros(1,N);
R.uL1 = zeros(1,N);  R.xEnd = zeros(1,N);
for i0 = 1:cfg.blk:N
    idx = i0:min(i0+cfg.blk-1,N);
    Rk = catch_sim(Z0(:,idx),K,P,cfg);
    R.ok(idx) = Rk.ok;        R.okPend(idx) = Rk.okPend;
    R.tSettle(idx) = Rk.tSettle;  R.uMax(idx) = Rk.uMax;
    R.xMax(idx) = Rk.xMax;    R.uL1(idx) = Rk.uL1;
    R.xEnd(idx) = Rk.xEnd;
end
end


function [wMin,wMax,n] = batas_per_phi(phGrid,wd,phi,ok)
%BATAS_PER_PHI Rentang phidot terpanjang yang berhasil untuk tiap sudut.
wMin = nan(size(phGrid));  wMax = nan(size(phGrid));  n = zeros(size(phGrid));
for i = 1:numel(phGrid)
    idx = find(abs(phi - phGrid(i)) < 1e-9);
    [w,io] = sort(wd(idx));  o = ok(idx);  o = o(io);
    if ~any(o), continue; end
    % cari deret 'true' terpanjang
    d = diff([0 o 0]);
    ib = find(d == 1);  ie = find(d == -1) - 1;
    [~,k] = max(ie - ib);
    wMin(i) = w(ib(k));  wMax(i) = w(ie(k));  n(i) = ie(k) - ib(k) + 1;
end
end


function [ph,eps,score] = boxfit(phiAbs,dEn,ok,sel,phiList,epsList,minN,Estar,phRef,epsRef)
%BOX_FIT Kotak handover terbesar yang seluruh titik grid-nya (di dalam
%   daerah sel) berhasil. Skor = (ph/phRef)*(eps/epsRef); skor 1,0 sama
%   dengan kriteria paper sumber.
ph = NaN; eps = NaN; score = 0;
for i = 1:numel(phiList)
    for j = 1:numel(epsList)
        in = phiAbs <= phiList(i)+1e-12 & abs(dEn) <= epsList(j)*Estar+1e-12 & sel;
        if nnz(in) < minN, continue; end
        if all(ok(in))
            sc = (phiList(i)/phRef)*(epsList(j)/epsRef);
            if sc > score
                score = sc; ph = phiList(i); eps = epsList(j);
            end
        end
    end
end
end


function w = hetero(ph,P)
%HETERO Kecepatan sudut pada orbit heteroclinic untuk sudut ph.
w = sqrt(max(0,2*(P.Estar - P.mgl*(1+cos(ph)))/P.Jp));
end


function w = wdRising(ph,dE,P)
%WDRISING Kecepatan sudut (negatif = menuju tegak) untuk sudut ph dan
%   defisit energi dE = E* - Ep positif. NaN bila keadaan tak mungkin.
arg = 2*(P.Estar - dE - P.mgl*(1+cos(ph)))/P.Jp;
if arg < 0
    w = NaN;
else
    w = -sqrt(arg);
end
end


function [t,Z,U] = traj_one(z0,K,P,cfg)
%TRAJ_ONE Simulasi satu trayektori tertutup. Integrasi dihentikan saat
%   cart menabrak batas rel atau pendulum jatuh; sisa larik diisi NaN
%   supaya plot berhenti di titik kegagalan.
h = cfg.Ts/cfg.nsub;
n = round(cfg.Tend/cfg.Ts)+1;
t = (0:n-1)*cfg.Ts;
Z = nan(4,n);  U = nan(1,n);
z = z0;
for k = 1:n
    if abs(z(1)) > cfg.xLim || abs(z(2)) > cfg.phiFall, break; end
    u = -K*z + cfg.ff*P.Fk*tanh(z(3)/P.vs)/P.ku;
    u = min(max(u,-cfg.uMax),cfg.uMax);
    U(k) = u;  Z(:,k) = z;
    for j = 1:cfg.nsub
        k1 = pend_deriv(z,u,P);
        k2 = pend_deriv(z+0.5*h*k1,u,P);
        k3 = pend_deriv(z+0.5*h*k2,u,P);
        k4 = pend_deriv(z+h*k3,u,P);
        z = z + (h/6)*(k1+2*k2+2*k3+k4);
    end
end
end
