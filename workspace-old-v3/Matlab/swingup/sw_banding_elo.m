%% SW_BANDING_ELO
% Perbandingan tiga varian parameter observer ELO (extended Luenberger) pada
% kaskade lengkap: kick -> swing-up energi -> handover -> LQR balance.
%
% EL4031 Sistem Kendali Multivariabel - Tugas Besar Kit 2
%
% Ketiga varian punya berkasnya sendiri: Matlab/swingup/sw_elo_<nama>.m untuk
% parameter desain, dan Program-(Code)/Swing-Up-Kit-Pendulum/esp32_swingup/
% elo_<nama>.h untuk gain L di firmware. sw_params.m bagian 7 mengumpulkannya
% menjadi cfg.eloSet, dan cfg.eloVariant memilih salah satu. Struktur observer,
% model prediksi, dan R tidak berubah; hanya gain L yang berbeda:
%
%   L = cfg.eloKgain * L_Riccati(cfg.eloQscale, cfg.eloQacc)
%
%   'baku'  : nilai seluruh dokumen dan firmware (qscale = 10, kgain = 1).
%   'cepat' : galat estimasi konvergen paling cepat yang masih lolos 9/9
%             kondisi awal (qscale = 5, kgain = 1,7); T5 22 ms vs 40 ms.
%   'halus' : titik paling halus yang masih memenuhi syarat T5 < 60 ms
%             (qscale = 0,15, kgain = 1,3); derau 4,4x dan duty 4,1x lebih
%             kecil daripada baku, dengan T5 54 ms. Titik yang lebih halus
%             (qscale 0,02; kgain 1,5; T5 94 ms) ditolak karena melewati
%             syarat itu.
%
% Kenapa ada pengali kgain: keluarga gain Riccati murni (kgain = 1) terbatas.
% Dengan R dari varians kuantisasi encoder dan Q yang hanya memuat derau
% kecepatan (Q posisi = 0), waktu konvergensi galat minimum di keluarga itu
% sekitar 32 ms (qscale 10..20) dan memburuk bila qscale digeser jauh ke bawah
% maupun ke atas, sedangkan lantai derau justru naik seiring qscale. Jadi arah
% "lebih cepat" tidak tersedia di keluarga Riccati murni dan dicapai dengan
% kgain > 1. Bagian [4] memetakan hal ini secara numerik.
%
% Yang diuji:
%   [1] desain ketiga varian: gain, radius spektral, kutub, lantai derau
%   [2] waktu konvergensi galat estimasi (observer terbuka, galat awal sengaja)
%   [3] kaskade tertutup pada 9 kondisi awal: handover, tangkap, galat, duty
%   [4] peta Pareto waktu konvergensi vs lantai derau di sekitar titik kerja
%
% Keluaran: hasil/elo/banding_elo.mat, hasil/elo/angka_elo.json,
%           hasil/elo/ringkasan_elo.txt, hasil/fig/fig_elo_*.png
%
% Jalankan dari folder Matlab/swingup:
%   matlab -batch "sw_banding_elo"

clear; close all; clc;
here = fileparts(mfilename('fullpath'));
if isempty(here), here = pwd; end
outDir = fullfile(here,'hasil','elo');
figDir = fullfile(here,'hasil','fig');
if ~exist(outDir,'dir'), mkdir(outDir); end
if ~exist(figDir,'dir'), mkdir(figDir); end

diaryFile = fullfile(outDir,'ringkasan_elo.txt');
if exist(diaryFile,'file'), delete(diaryFile); end
diary(diaryFile); diary on;

[P,cfg,G] = sw_params();
fDes = fullfile(here,'hasil','desain_swingup.mat');
if exist(fDes,'file')
    Sd = load(fDes);  G = Sd.D.G;
    fprintf('Gain swing-up dimuat dari %s\n', fDes);
else
    fprintf('Gain swing-up: nilai bawaan sw_params (desain_swingup.mat tidak ada)\n');
end

varN = {'baku','cepat','halus'};
varD = {'bawaan dokumen/firmware', 'konvergensi tercepat', 'derau terkecil'};
nVar = numel(varN);
Lset = cell(1,nVar);  INFO  = cell(1,nVar);
KONV = cell(1,nVar);  MET   = cell(1,nVar);
clr  = [0.15 0.45 0.75; 0.85 0.35 0.10; 0.25 0.55 0.35];

fprintf('=================================================================\n');
fprintf(' BANDING VARIAN PARAMETER OBSERVER ELO\n');
fprintf('=================================================================\n');
fprintf(' Waktu    : %s\n', char(datetime('now','Format','yyyy-MM-dd HH:mm:ss')));
fprintf(' Varian   : %s\n', strjoin(varN,' | '));
if cfg.quant, qTxt = 'aktif'; else, qTxt = 'nonaktif'; end
fprintf(' Data     : Ts = %.1f ms, kuantisasi encoder %s, xpc = %.2f um, thpc = %.3f mrad\n', ...
    1e3*cfg.Ts, qTxt, 1e6*cfg.xpc, 1e3*cfg.thpc);
fprintf(' Model    : %s\n', version);

%% 1. DESAIN KETIGA VARIAN
fprintf('\n[1] DESAIN OBSERVER: L = kgain * L_Riccati(Q,R)\n');
fprintf('  %-6s %7s %6s %9s %9s %9s %9s %8s %9s %10s %9s\n', ...
    'varian','qscale','kgain','L(1,1)','L(2,2)','L(3,1)','L(4,2)','rhoUp','rhoPhiMax', ...
    'tauDom[ms]','sgQw[mrad/s]');
for v = 1:nVar
    cV = set_varian(cfg,varN{v});
    [Lv,Cobs,info] = sw_elo_design(P,cV);
    Lset{v} = Lv;  INFO{v} = info;
    ev = eig(info.Ad - Lv*Cobs);
    sc = log(ev)/cfg.Ts;                    % kutub kontinu ekuivalen
    tauDom = -1e3/max(real(sc));            % tetapan waktu modus paling lambat [ms]
    fprintf('  %-6s %7.2f %6.2f %9.3f %9.3f %9.2f %9.2f %8.4f %9.4f %10.2f %9.2f\n', ...
        varN{v}, info.qscale, info.kgain, Lv(1,1), Lv(2,2), Lv(3,1), Lv(4,2), ...
        info.rhoUp, max(info.rhoPhi), tauDom, 1e3*info.sigmaQ(4));
end
fprintf('\n  Matriks gain (baris = [x; phi; xdot; phidot], kolom = [x_meas; phi_meas]):\n');
for v = 1:nVar
    fprintf('  L(%s) = ...\n', varN{v});
    for r = 1:4
        fprintf('      %11.4f  %11.4f\n', Lset{v}(r,1), Lset{v}(r,2));
    end
end
fprintf('  rhoPhi = radius spektral maksimum gain tetap pada sapuan phi 0..180 deg.\n');
fprintf('  sgQw   = simpangan baku galat phidot tunak akibat derau kuantisasi encoder.\n');

%% 2. WAKTU KONVERGENSI GALAT (OBSERVER TERBUKA)
% Plant didiamkan di titik menggantung (u = 0, z tetap), pengukuran
% terkuantisasi seperti pada plant, dan state awal estimasi sengaja diberi
% galat kecepatan. Yang terlihat murni dinamika galat e(k+1) = (Ad-L*C)e(k).
fprintf('\n[2] KONVERGENSI GALAT ESTIMASI (observer terbuka, plant diam di titik menggantung)\n');
fprintf('  galat awal: xdot = 0,30 m/s ; phidot = 0,60 rad/s\n');
fprintf('  %-6s %9s %9s %9s %9s %12s\n', 'varian','T5[ms]','T2[ms]','puncak','IAE[-]','galatAkhir');
for v = 1:nVar
    KONV{v} = uji_konv(P,cfg,Lset{v},0.60);
    S = KONV{v};
    fprintf('  %-6s %9.1f %9.1f %9.3f %9.3f %12.2e\n', varN{v}, 1e3*S.T5, 1e3*S.T2, ...
        S.puncak, S.IAE, S.E(end)/S.ref);
end
fprintf('  T5/T2 = waktu sampai ||e||_inf turun (dan tetap) di bawah 5%%/2%% galat awal;\n');
fprintf('  puncak = max||e||_inf / ||e_0||_inf (lonjakan sebelum meredam);\n');
fprintf('  IAE = Ts*sum(||e||_inf)/||e_0||_inf (galat terintegrasi, tanpa satuan).\n');

%% 3. KASKADE TERTUTUP PADA 9 KONDISI AWAL
% Plant sama untuk semua varian; yang berbeda hanya state yang masuk hukum
% kendali. Kolom 3 (theta0 = 0, x0 = 0) dipakai untuk gambar.
fprintf('\n[3] KASKADE TERTUTUP: 9 KONDISI AWAL, PLANT + KONTROLER\n');
th0 = [-10 -5 0 5 10]*pi/180;
Z0  = [zeros(1,5); th0 - pi; zeros(1,5); zeros(1,5)];
Z0  = [Z0, [0; -pi+0.02; 0; 0.30], [0; -pi-0.02; 0; -0.30], ...
           [ 0.030; -pi; 0; 0], [-0.030; -pi; 0; 0]];
NIC = size(Z0,2);
fprintf('  %d kondisi awal; fase: kick -> swing-up -> handover -> LQR (Tend = %.1f s)\n', ...
    NIC, cfg.Tend);

for v = 1:nVar
    opt = struct('Tmax',cfg.TswMax+cfg.Tend,'elo',true,'L',Lset{v},'trigger',true, ...
                 'kick',true,'ff',cfg.ffMode,'recCols',3);
    MET{v} = metrik(sw_sim_core(P,cfg,G,Z0,opt));
end

% Pembanding: state sebenarnya (tanpa ELO, tanpa kuantisasi)
cfgI = cfg;  cfgI.quant = false;
optI = struct('Tmax',cfg.TswMax+cfg.Tend,'elo',false,'L',zeros(4,2),'trigger',true, ...
              'kick',true,'ff',cfg.ffMode,'recCols',3);
MI = metrik(sw_sim_core(P,cfgI,G,Z0,optI));

fprintf('\n  %-6s %5s %4s %8s %9s %9s %9s %9s %9s %8s\n', ...
    'varian','trig','ok','tTrig[s]','rmsE3mm/s','rmsE4mr/s','sdE4bal','duR','dEtr[%]','maxXsw');
for v = 1:nVar
    M = MET{v};
    fprintf('  %-6s %5d %4d %8.2f %9.2f %9.2f %9.2f %9.4f %9.3f %8.1f\n', ...
        varN{v}, M.nTrig, M.nOk, M.tTrig, 1e3*M.rmsE3sw, 1e3*M.rmsE4sw, ...
        1e3*M.sdE4bal, M.duR, 100*M.dEtrMax, 1e3*M.maxXsw);
end
fprintf('  %-6s %5d %4d %8.2f %9s %9s %9s %9s %9s %8.1f\n', ...
    'tanpa', MI.nTrig, MI.nOk, MI.tTrig, '-', '-', '-', '-', '-', 1e3*MI.maxXsw);
fprintf('  rmsE3sw/rmsE4sw = galat RMS estimasi kecepatan cart/sudut selama swing-up;\n');
fprintf('  sdE4bal = simpangan baku galat phidot selama fase balance (derau);\n');
fprintf('  duR = RMS kenaikan duty per sampel selama balance (kekasaran duty);\n');
fprintf('  dEtr = galat |dE|/E* terbesar saat handover, estimasi vs keadaan sebenarnya.\n');

% Uji ketidakcocokan gesek plant: Fk plant +20% dari model observer/kendali
Pm = P;  Pm.mismatch = 1.2;
fprintf('\n  Uji ketidakcocokan: gesek Coulomb plant +20%% (model ELO/kendali tetap nominal)\n');
fprintf('  %-6s %5s %4s %9s %9s %9s\n', 'varian','trig','ok','rmsE3','rmsE4','maxXsw');
for v = 1:nVar
    opt = struct('Tmax',cfg.TswMax+cfg.Tend,'elo',true,'L',Lset{v},'trigger',true, ...
                 'kick',true,'ff',cfg.ffMode,'recCols',3);
    M = metrik(sw_sim_core(Pm,cfg,G,Z0,opt));
    fprintf('  %-6s %5d %4d %9.2f %9.2f %9.1f\n', varN{v}, M.nTrig, M.nOk, ...
        1e3*M.rmsE3sw, 1e3*M.rmsE4sw, 1e3*M.maxXsw);
end

%% 4. PETA PARETO WAKTU KONVERGENSI vs LANTAI DERAU
% Sapuan (qscale, kgain) di sekitar titik kerja; metrik sama dengan bagian [2].
fprintf('\n[4] PETA PARETO (qscale, kgain): T5 versus lantai derau phidot\n');
qGrid = [0.05 0.1 0.2 0.5 1 2 5 10 20 50];
kGrid = [0.6 0.8 1.0 1.3 1.7 2.0];
PAR = zeros(numel(qGrid)*numel(kGrid),4);   % [qscale kgain T5 sigmaQ4]
iP = 0;
for iq = 1:numel(qGrid)
    for ik = 1:numel(kGrid)
        cV = cfg;  cV.eloQscale = qGrid(iq);  cV.eloKgain = kGrid(ik);
        cV.eloName = 'grid';
        [Lv,~,info] = sw_elo_design(P,cV);
        S = uji_konv(P,cfg,Lv,1.00);
        iP = iP + 1;
        PAR(iP,:) = [qGrid(iq), kGrid(ik), 1e3*S.T5, info.sigmaQ(4)];
    end
end
fprintf('  %d titik desain. Titik varian:\n', size(PAR,1));
fprintf('  %-6s %7s %6s %9s %12s\n', 'varian','qscale','kgain','T5[ms]','sgQw[mrad/s]');
for v = 1:nVar
    S = KONV{v};
    fprintf('  %-6s %7.2f %6.2f %9.1f %12.2f\n', varN{v}, INFO{v}.qscale, INFO{v}.kgain, ...
        1e3*S.T5, 1e3*INFO{v}.sigmaQ(4));
end
% Titik optimum keluarga Riccati murni (kgain = 1) dan optimum seluruh grid,
% untuk menjelaskan kenapa variant "cepat" memakai kgain > 1.
iK1  = find(PAR(:,2) == 1);
[~,iBest] = min(PAR(iK1,3));
[~,iAll]  = min(PAR(:,3));
fprintf('  Keluarga Riccati murni (kgain = 1): T5 minimum %.1f ms pada qscale = %.2f ', ...
    PAR(iK1(iBest),3), PAR(iK1(iBest),1));
fprintf('(lantai derau %.2f mrad/s).\n', 1e3*PAR(iK1(iBest),4));
fprintf('  Seluruh grid               : T5 minimum %.1f ms pada qscale = %.2f, kgain = %.2f ', ...
    PAR(iAll,3), PAR(iAll,1), PAR(iAll,2));
fprintf('(lantai derau %.2f mrad/s).\n', 1e3*PAR(iAll,4));

% Batas atas varian cepat: titik tercepat grid diuji pada kaskade tertutup.
% Titik ini punya lantai derau lebih tinggi, jadi kegagalan tangkap di sini
% menunjukkan batas yang dipakai untuk memilih kgain varian 'cepat'.
cV = cfg;  cV.eloQscale = PAR(iAll,1);  cV.eloKgain = PAR(iAll,2);
cV.eloName = 'grid';
Lx = sw_elo_design(P,cV);
optX = struct('Tmax',cfg.TswMax+cfg.Tend,'elo',true,'L',Lx,'trigger',true, ...
              'kick',true,'ff',cfg.ffMode,'recCols',3);
MX = metrik(sw_sim_core(P,cfg,G,Z0,optX));
fprintf('  Uji kaskade titik tercepat grid: trigger %d/%d, tangkap %d/%d ', ...
    MX.nTrig, NIC, MX.nOk, NIC);
fprintf('(duR %.4f, sdE4bal %.2f mrad/s).\n', MX.duR, 1e3*MX.sdE4bal);
fprintf('  Varian cepat sengaja tidak diambil di titik itu: kegagalan tangkap\n');
fprintf('  (kriteria diam tabel 2) naik karena derau estimasi masuk ke hukum LQR.\n');

%% 5. GAMBAR
fsL = 9;  lw = 1.2;

% (a) konvergensi galat observer terbuka
f = figure('Visible','off','Position',[60 60 780 430],'Color','w'); hold on; grid on;
hL = zeros(1,nVar);
for v = 1:nVar
    S = KONV{v};
    hL(v) = plot(1e3*S.t, S.E/S.ref,'LineWidth',lw,'Color',clr(v,:));
    plot(1e3*S.T5, 0.05, 'o','MarkerSize',8,'MarkerFaceColor',clr(v,:), ...
        'MarkerEdgeColor','k','LineWidth',0.6);
end
set(gca,'YScale','log'); ylim([1e-4 3]); xlim([0 200]);
yline(0.05,'k--','5%'); yline(0.02,'k:','2%');
xlabel('t [ms]'); ylabel('||e||_\infty / ||e_0||_\infty');
title({'Konvergensi galat estimasi, observer terbuka','galat awal xdot 0,30 m/s dan phidot 0,60 rad/s'}, ...
    'FontSize',fsL);
legend(hL, varN, 'Location','northeast','FontSize',8);
print(f,'-dpng','-r150',fullfile(figDir,'fig_elo_konvergensi.png')); close(f);

% (b) galat estimasi selama kaskade tertutup (kolom 3)
f = figure('Visible','off','Position',[60 60 860 520],'Color','w');
ttl = {'Galat estimasi kecepatan cart','Galat estimasi kecepatan sudut'};
lbl = {'\delta{\itx}dot [m/s]','\delta{\it\phi}dot [rad/s]'};
for s = 1:2
    subplot(2,1,s); hold on; grid on;
    hh = zeros(1,nVar);
    for v = 1:nVar
        H = MET{v}.H;  nH = numel(H.t);
        if s == 1
            e = reshape(H.Zh(3,1,1:nH)-H.Z(3,1,1:nH),1,[]);
        else
            e = reshape(H.Zh(4,1,1:nH)-H.Z(4,1,1:nH),1,[]);
        end
        hh(v) = plot(1e3*H.t, 1e3*e, 'LineWidth',0.8, 'Color',clr(v,:));
        if isfinite(MET{v}.kTrig)
            xline(1e3*H.t(MET{v}.kTrig),'LineStyle','--','Color',clr(v,:), ...
                'LineWidth',0.8,'HandleVisibility','off');
        end
    end
    yline(0,'k:');
    ylabel(lbl{s}); title(ttl{s},'FontSize',fsL);
    if s == 1
        legend(hh, strcat({'baku','cepat','halus'}),'Location','northeast','FontSize',7);
    else
        xlabel('t [ms]');
    end
end
sgtitle('Kaskade tertutup, kolom 3 (theta_0 = 0); garis putus = handover','FontSize',10);
print(f,'-dpng','-r150',fullfile(figDir,'fig_elo_galat_kaskade.png')); close(f);

% (c) duty di fase balance: kekasaran duty akibat derau estimasi
f = figure('Visible','off','Position',[60 60 800 520],'Color','w');
subplot(2,1,1); hold on; grid on;
hD = zeros(1,nVar);
for v = 1:nVar
    H = MET{v}.H;  nH = numel(H.t);
    u = reshape(H.U(1,1:nH),1,[]);
    k0 = min(nH-1, round(MET{v}.tTrig/cfg.Ts) + round(1.00/cfg.Ts));
    k1 = min(nH, k0 + round(0.25/cfg.Ts));
    if ~isfinite(k0) || k1 <= k0
        k0 = max(1,nH-round(0.25/cfg.Ts));  k1 = nH;
    end
    idx = k0:k1;
    hD(v) = plot(1e3*H.t(idx), u(idx), 'LineWidth',0.9, 'Color',clr(v,:));
end
ylabel('u [duty]'); title('Duty 1,0-1,25 s setelah handover (kolom 3)','FontSize',fsL);
legend(hD, 'baku','cepat','halus','Location','northeast','FontSize',7);
subplot(2,1,2); hold on; grid on;
b = bar(1:nVar,[MET{1}.duR MET{2}.duR MET{3}.duR]);
b.FaceColor = 'flat';
for v = 1:nVar, b.CData(v,:) = clr(v,:); end
set(gca,'XTick',1:nVar,'XTickLabel',varN);
ylabel('RMS \Deltau per sampel [-]');
title('Kekasaran duty selama fase balance','FontSize',fsL);
print(f,'-dpng','-r150',fullfile(figDir,'fig_elo_duty.png')); close(f);

% (d) peta Pareto
f = figure('Visible','off','Position',[60 60 720 470],'Color','w'); hold on; grid on;
cm = parula(numel(kGrid));
for ik = 1:numel(kGrid)
    m = PAR(:,2) == kGrid(ik);
    plot(PAR(m,3), 1e3*PAR(m,4), 'o','MarkerSize',6,'Color',cm(ik,:), ...
        'MarkerFaceColor',cm(ik,:),'MarkerEdgeColor','none');
end
hV = zeros(1,nVar);
for v = 1:nVar
    S = KONV{v};
    hV(v) = plot(1e3*S.T5, 1e3*INFO{v}.sigmaQ(4), 'p','MarkerSize',16, ...
        'MarkerFaceColor',clr(v,:),'MarkerEdgeColor','k','LineWidth',1.0);
    text(1e3*S.T5+1.5, 1e3*INFO{v}.sigmaQ(4), varN{v}, 'FontSize',8, 'Color',clr(v,:));
end
xlabel('T5, waktu konvergensi galat [ms]');
ylabel('lantai derau \sigma_{\phi}dot [mrad/s]');
title({'Peta Pareto varian ELO','kanan-bawah = lebih baik; pentagon = titik varian'},'FontSize',fsL);
cb = colorbar; cb.Label.String = 'kgain';
colormap(cm); clim([min(kGrid) max(kGrid)]);
print(f,'-dpng','-r150',fullfile(figDir,'fig_elo_pareto.png')); close(f);

%% 6. SIMPAN
S = struct();
S.tanggal = char(datetime('now','Format','yyyy-MM-dd HH:mm:ss'));
S.P = P; S.cfg = cfg; S.G = G; S.Z0 = Z0;
S.varN = varN;  S.varD = varD;
S.L = Lset;     S.INFO = INFO;  S.KONV = KONV;
S.MET = MET;
S.METIdeal = MI;
S.pareto = PAR; S.qGrid = qGrid; S.kGrid = kGrid;
S.Pm = Pm;
save(fullfile(outDir,'banding_elo.mat'),'S');

J = struct();
J.tanggal = S.tanggal;
J.varian = varN;
J.qscale = cellfun(@(x) x.qscale, INFO);
J.kgain  = cellfun(@(x) x.kgain,  INFO);
J.L = Lset;
J.rhoUp = cellfun(@(x) x.rhoUp, INFO);
J.rhoPhiMax = cellfun(@(x) max(x.rhoPhi), INFO);
J.sigmaQ = cellfun(@(x) x.sigmaQ, INFO, 'UniformOutput', false);
J.T5 = cellfun(@(x) x.T5, KONV);
J.T2 = cellfun(@(x) x.T2, KONV);
J.puncak = cellfun(@(x) x.puncak, KONV);
J.IAE = cellfun(@(x) x.IAE, KONV);
J.nTrig = cellfun(@(x) x.nTrig, MET);
J.nOk   = cellfun(@(x) x.nOk,   MET);
J.tTrig = cellfun(@(x) x.tTrig, MET);
J.rmsE3sw = cellfun(@(x) x.rmsE3sw, MET);
J.rmsE4sw = cellfun(@(x) x.rmsE4sw, MET);
J.sdE4bal = cellfun(@(x) x.sdE4bal, MET);
J.duR = cellfun(@(x) x.duR, MET);
J.dEtrMax = cellfun(@(x) x.dEtrMax, MET);
J.maxXsw = cellfun(@(x) x.maxXsw, MET);
J.NIC = NIC;
J.pareto = PAR;
fid = fopen(fullfile(outDir,'angka_elo.json'),'w');
fprintf(fid,'%s',jsonencode(J)); fclose(fid);

fprintf('\nBerkas: %s\n', outDir);
fprintf('Gambar: %s\n', figDir);
diary off;

%% =====================================================================
function cV = set_varian(cfg,nama)
%SET_VARIAN Ambil satu baris cfg.eloSet menjadi cfg yang siap dipakai.
cV = cfg;
cV.eloVariant = nama;
i = find(strcmp({cfg.eloSet.nama}, nama), 1);
if isempty(i)
    error('sw_banding_elo: varian "%s" tidak ada di cfg.eloSet', nama);
end
cV.eloName   = cfg.eloSet(i).nama;
cV.eloQscale = cfg.eloSet(i).qscale;
cV.eloQacc   = cfg.eloSet(i).qacc;
cV.eloKgain  = cfg.eloSet(i).kgain;
end

%% ---------------------------------------------------------------------
function S = uji_konv(P,cfg,L,Tend)
%UJI_KONV Uji konvergensi observer terbuka.
%   Plant didiamkan di titik menggantung (u = 0), pengukuran dikuantisasi sama
%   seperti sw_sim_core, dan state awal estimasi diberi galat kecepatan.
%   Karena plant tidak bergerak, yang terekam murni dinamika galat
%   e(k+1) = (Ad - L*C)e(k) ditambah derau kuantisasi statis.
Ts = cfg.Ts;  nsub = cfg.nsub;  h = Ts/nsub;
Cobs = [1 0 0 0; 0 1 0 0];
z  = [0; -pi; 0; 0];                 % plant diam di titik menggantung
e0 = [0; 0; 0.30; 0.60];             % galat kecepatan awal yang disengaja
zh = [z(1:2); e0(3:4)];              % estimasi = keadaan sebenarnya + galat
nT = round(Tend/Ts);
E = zeros(1,nT);  e3 = E;  e4 = E;
for k = 1:nT
    y = [round(z(1)/cfg.xpc)*cfg.xpc; ...
         round(sw_wrap(z(2))/cfg.thpc)*cfg.thpc];
    ei = y - Cobs*zh;                % inovasi pada estimasi waktu k
    ei(2) = sw_wrap(ei(2));
    zp = zh;
    for j = 1:nsub                 % prediksi dengan model nonlinier penuh
        k1 = sw_deriv(zp,0,P);     k2 = sw_deriv(zp+0.5*h*k1,0,P);
        k3 = sw_deriv(zp+0.5*h*k2,0,P); k4 = sw_deriv(zp+h*k3,0,P);
        zp = zp + (h/6)*(k1+2*k2+2*k3+k4);
    end
    zh = zp + L*ei;
    zh(2) = sw_wrap(zh(2));
    et = z - zh;
    et(2) = sw_wrap(et(2));
    E(k)  = norm(et,inf);
    e3(k) = et(3);  e4(k) = et(4);
end
S.t = (0:nT-1)*Ts;
S.E = E;  S.e3 = e3;  S.e4 = e4;
S.ref = norm(e0,inf);
S.T5 = first_below(E,0.05*S.ref)*Ts;
S.T2 = first_below(E,0.02*S.ref)*Ts;
S.puncak = max(E)/S.ref;
S.IAE = Ts*sum(E)/S.ref;
end

%% ---------------------------------------------------------------------
function k = first_below(e,thr)
%FIRST_BELOW Indeks pertama setelah titik terakhir yang masih di atas ambang.
%   NaN bila galat tidak pernah turun di bawah ambang dalam jendela uji.
k = NaN;
if isempty(e) || e(end) > thr
    return;
end
k = 1;
for j = numel(e):-1:1
    if e(j) > thr
        k = j + 1;
        return;
    end
end
end

%% ---------------------------------------------------------------------
function M = metrik(R)
%METRIK Ringkasan metrik kaskade tertutup untuk kolom yang direkam (kolom 3).
M = struct();
M.nTrig = sum(R.trig);  M.nOk = sum(R.ok);
M.tTrig = R.tTrig(3);   M.kTrig = R.kTrig(3);
M.maxXsw = max(R.maxXsw);
M.maxU = max(R.maxU);
M.H = R.H;
H = R.H;  nH = numel(H.t);
e3 = reshape(H.Zh(3,1,1:nH)-H.Z(3,1,1:nH),1,[]);
e4 = reshape(H.Zh(4,1,1:nH)-H.Z(4,1,1:nH),1,[]);
uu = reshape(H.U(1,1:nH),1,[]);
md = reshape(H.mode(1,1:nH),1,[]);
swing = (md == 2);  bal = (md == 3);
if any(swing)
    M.rmsE3sw = sqrt(mean(e3(swing).^2));
    M.rmsE4sw = sqrt(mean(e4(swing).^2));
else
    M.rmsE3sw = nan;  M.rmsE4sw = nan;
end
if nnz(bal) > 2
    M.sdE4bal = std(e4(bal));
    M.maxE4bal = max(abs(e4(bal)));
    M.duR = sqrt(mean(diff(uu(bal)).^2));
    M.phMaxBal = 180/pi*max(abs(sw_wrap(reshape(H.Z(2,1,1:nH),1,[]))));
else
    M.sdE4bal = nan;  M.maxE4bal = nan;  M.duR = nan;  M.phMaxBal = nan;
end
if isfinite(M.kTrig)
    M.e3Trig = e3(M.kTrig);  M.e4Trig = e4(M.kTrig);
else
    M.e3Trig = nan;  M.e4Trig = nan;
end
if any(R.trig)
    M.dEtrMax = max(abs(R.ratTrig(R.trig) - R.ratTrigT(R.trig)));
else
    M.dEtrMax = nan;
end
end
