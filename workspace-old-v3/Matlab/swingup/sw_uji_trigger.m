%% SW_UJI_TRIGGER
% Uji syarat handover yang dilonggarkan: trigger hanya memakai
%   |dE|/E* <= 1%  &  |phi| <= 30 deg  &  phi*phidot <= 0
% tanpa syarat posisi/kecepatan cart, dengan batas keras |x| <= 0,10 m.
%
% Tiga setelan dibandingkan pada plant nominal dengan feedforward kinetik
% (bentuk yang dipakai laporan: 'sign' di swing-up, 'vel' di balance,
% ffBeq = 1):
%   A. lama    : trigger kotak cart 30 mm / 0,15 m/s, batas |x| 0,120 m
%   B. baru    : trigger tanpa kotak cart, batas keras |x| 0,100 m
%   C. baru+   : trigger tanpa kotak cart, batas |x| 0,120 m; |x| > 0,100 m
%                hanya dinilai (untuk memisahkan cause batas 0,1 m)
%
% Keluaran:
%   hasil/angka_uji_trigger.json
%   hasil/ringkasan_uji_trigger.txt
%   hasil/fig/fig_uji_trigger.png
%
% Jalankan dari folder Matlab/swingup:  matlab -batch "sw_uji_trigger"

clear; close all; clc;
here = fileparts(mfilename('fullpath'));
if isempty(here), here = pwd; end
outDir = fullfile(here,'hasil');
figDir = fullfile(outDir,'fig');
if ~exist(figDir,'dir'), mkdir(figDir); end

diaryFile = fullfile(outDir,'ringkasan_uji_trigger.txt');
if exist(diaryFile,'file'), delete(diaryFile); end
diary(diaryFile); diary on;

[P,cfg,G] = sw_params();
Sd = load(fullfile(outDir,'desain_swingup.mat'));
G = Sd.D.G;
cfg.ffMode = 'sign';  cfg.ffModeBal = 'vel';  cfg.ffBeq = 1;

%% Kondisi awal dan kisi uji (sama dengan pembanding sebelumnya)
th0 = [-10 -5 0 5 10]*pi/180;
Z0  = [zeros(1,5); th0 - pi; zeros(1,5); zeros(1,5)];
Z0  = [Z0, [0; -pi+0.02; 0; 0.30], [0; -pi-0.02; 0; -0.30], ...
           [ 0.030; -pi; 0; 0], [-0.030; -pi; 0; 0]];
NIC = size(Z0,2);
thG = [-12 -6 0 6 12]*pi/180;
xG  = [-0.040 -0.020 0 0.020 0.040];
wG  = [-0.40 0 0.40];
[TH,XX,WW] = ndgrid(thG,xG,wG);
Zg = [XX(:).'; TH(:).' - pi; zeros(numel(TH),1).'; WW(:).'];
NG = size(Zg,2);

nama = {'A lama (kotak cart, 0,12 m)', ...
        'B baru (tanpa kotak, 0,10 m)', ...
        'C baru + |x| 0,12 m (0,10 dinilai)'};
trigCart = [true false false];
xLim     = [0.120 0.100 0.120];
NC = numel(nama);

fprintf('=================================================================\n');
fprintf(' UJI SYARAT TRIGGER: TANPA KOTAK CART, BATAS |x| 0,100 m\n');
fprintf('=================================================================\n');
fprintf(' Waktu : %s\n', char(datetime('now','Format','yyyy-MM-dd HH:mm:ss')));
fprintf(' Plant nominal, feedforward kinetik (sign/vel, ffBeq = 1)\n');
fprintf(' Trigger: |dE|/E* <= %.0f%%, |phi| <= %.0f deg, phi*phidot <= 0\n\n', ...
        100*cfg.dEThr, cfg.phiThr*180/pi);

S = struct('nama',{},'nTrig',{},'nOk',{},'gridOk',{},'tMin',{},'tMed',{},'tMax',{}, ...
           'xtrMax',{},'vtrMax',{},'wtrMax',{},'nLuarKotak',{},'nCepat',{}, ...
           'maxXall',{},'nRailSw',{},'nRailBal',{},'nFall',{},'nQuiet',{}, ...
           'nNoTrig',{},'nXover01',{},'xtr',{},'vtr',{},'wtr',{},'ttr',{}, ...
           'ok',{},'gridOkEach',{},'gxtr',{},'gvtr',{},'gttr',{},'maxXallEach',{}, ...
           'railSw',{},'railBal',{},'fall',{},'tLastOut',{});
for ic = 1:NC
    cf = cfg;  cf.trigCart = trigCart(ic);  cf.xLim = xLim(ic);
    [L,~,~] = sw_elo_design(P,cf);
    opt = struct('Tmax',cf.TswMax+cf.Tend,'elo',true,'L',L,'trigger',true, ...
                 'kick',true,'ff',cf.ffMode,'recCols',1:NIC);
    R = sw_sim_core(P,cf,G,Z0,opt);
    optG = opt;  optG.recCols = 1:NG;
    Rg = sw_sim_core(P,cf,G,Zg,optG);

    m = R.trig;
    S(ic).nama = nama{ic};
    S(ic).nTrig = sum(m);
    S(ic).nOk = sum(R.ok);
    S(ic).gridOk = sum(Rg.ok);
    S(ic).tMin = min(R.tTrig(m));  S(ic).tMed = median(R.tTrig(m));  S(ic).tMax = max(R.tTrig(m));
    S(ic).xtrMax = max(abs(R.xTrig(m)));
    S(ic).vtrMax = max(abs(R.vTrig(m)));
    S(ic).wtrMax = max(abs(R.wTrig(m)));
    S(ic).nLuarKotak = sum(abs(R.xTrig(m)) > cfg.cartBox(1));
    S(ic).nCepat = sum(abs(R.vTrig(m)) > cfg.cartBox(2));
    S(ic).maxXall = max(R.maxXall);
    S(ic).nRailSw = sum(~R.railSwOK);
    S(ic).nRailBal = sum(~R.railOK);
    S(ic).nFall = sum(~R.fallOK);
    S(ic).nNoTrig = sum(~m);
    S(ic).nQuiet = sum(m & R.railSwOK & R.railOK & R.fallOK & ...
                       R.tLastOut > R.tTrig + cfg.Tend - cfg.tHold + 1e-9);
    S(ic).nXover01 = sum(R.maxXall > 0.100);
    S(ic).xtr = R.xTrig;  S(ic).vtr = R.vTrig;  S(ic).wtr = R.wTrig;
    S(ic).ttr = R.tTrig;  S(ic).ok = R.ok;
    S(ic).maxXallEach = R.maxXall;
    S(ic).railSw = R.railSwOK;  S(ic).railBal = R.railOK;
    S(ic).fall = R.fallOK;      S(ic).tLastOut = R.tLastOut;
    S(ic).gridOkEach = Rg.ok;
    S(ic).gxtr = Rg.xTrig;  S(ic).gvtr = Rg.vTrig;  S(ic).gttr = Rg.tTrig;

    fprintf(' %s\n', nama{ic});
    fprintf('   handover %d/%d,  lolos %d/%d (IC)  %d/%d (kisi)\n', ...
            S(ic).nTrig, NIC, S(ic).nOk, NIC, S(ic).gridOk, NG);
    fprintf('   t handover  %.2f .. %.2f s (median %.2f)\n', ...
            S(ic).tMin, S(ic).tMax, S(ic).tMed);
    fprintf('   |x| saat trigger maks %.1f mm (di luar kotak 30 mm: %d kasus)\n', ...
            1e3*S(ic).xtrMax, S(ic).nLuarKotak);
    fprintf('   |xdot| trigger maks %.3f m/s (di atas 0,15: %d kasus)\n', ...
            S(ic).vtrMax, S(ic).nCepat);
    fprintf('   |x| maks run %.1f mm;  gugur rel: swing %d, balance %d;  jatuh %d;', ...
            1e3*S(ic).maxXall, S(ic).nRailSw, S(ic).nRailBal, S(ic).nFall);
    fprintf('  belum tenang %d;  tanpa handover %d\n', S(ic).nQuiet, S(ic).nNoTrig);
    if xLim(ic) > 0.100
        fprintf('   |x| > 0,100 m pada %d/%d kasus (dinilai saja)\n', S(ic).nXover01, NIC);
    end
    fprintf('\n');
end

%% Rincian per kondisi awal pada setelan B
fprintf(' Rincian sembilan kondisi awal, setelan B:\n');
fprintf('  %-2s %7s %8s %9s %9s %8s  %s\n', '#','t trg','|x| mm','xdot mm/s','maks|x|','hasil','sebab');
ib = 2;
for j = 1:NIC
    fprintf('  %-2d %7.2f %8.1f %9.1f %9.1f  %-6s %s\n', j, S(ib).ttr(j), ...
        1e3*abs(S(ib).xtr(j)), 1e3*S(ib).vtr(j), 1e3*S(ib).maxXallEach(j), ...
        ternary(S(ib).ok(j),'lolos','gagal'), sebab(S(ib),j,cf));
end
fprintf('\n');

%% Gambar
f = figure('Visible','off','Position',[60 60 1080 420],'Color','w');
subplot(1,3,1);
Y = 100*[ [S.nOk].'/NIC , [S.gridOk].'/NG ];
hb = barh(1:NC, Y, 'grouped'); grid on;
hb(1).FaceColor = [0.30 0.50 0.75];  hb(2).FaceColor = [0.85 0.55 0.20];
set(gca,'YTick',1:NC,'YTickLabel',{'A lama','B baru 0,10','C baru 0,12'}, ...
    'YDir','reverse','FontSize',8);
legend(hb,{sprintf('9 titik desain (n=%d)',NIC),sprintf('kisi (n=%d)',NG)}, ...
    'Location','southoutside','Orientation','horizontal','FontSize',7);
xlim([0 105]); xlabel('lolos [%]'); title('Hasil tangkap','FontSize',9);

subplot(1,3,2);
TT = zeros(NC,2);
for ic = 1:NC
    m = S(ic).ok;
    TT(ic,1) = median(S(ic).ttr(m));
    TT(ic,2) = median(S(ic).tLastOut(m));
end
hb2 = barh(1:NC, TT, 'grouped'); grid on;
hb2(1).FaceColor = [0.30 0.50 0.75];  hb2(2).FaceColor = [0.55 0.70 0.45];
set(gca,'YTick',1:NC,'YTickLabel',{'A','B','C'},'YDir','reverse','FontSize',8);
legend(hb2,{'handover','tenang (total)'},'Location','southeast','FontSize',7);
xlim([0 7.5]); xlabel('t [s]'); title('Waktu median, 9 titik desain','FontSize',9);

subplot(1,3,3); hold on; grid on;
okg = S(ib).gridOkEach;  xs = 1e3*abs(S(ib).gxtr);  ts = S(ib).gttr;
plot(ts(okg), xs(okg),'o','MarkerSize',5,'MarkerFaceColor',[0.20 0.55 0.25], ...
     'MarkerEdgeColor','k');
plot(ts(~okg), xs(~okg),'s','MarkerSize',6,'MarkerFaceColor',[0.80 0.25 0.20], ...
     'MarkerEdgeColor','k');
yline(30,'k--','kotak lama 30 mm','FontSize',7,'LabelHorizontalAlignment','left');
yline(100,'r-','batas 0,10 m','FontSize',7,'LabelHorizontalAlignment','left');
xlabel('t handover [s]'); ylabel('|x| saat handover [mm]');
title('Setelan B, kisi 75 titik','FontSize',9);
legend({'lolos','gagal'},'Location','southeast','FontSize',7);
print(f,'-dpng','-r150',fullfile(figDir,'fig_uji_trigger.png')); close(f);

%% Simpan
save(fullfile(outDir,'uji_trigger.mat'),'S','NIC','NG');
J = struct();
J.nama = {S.nama};
J.nTrig = [S.nTrig];  J.nOk = [S.nOk];  J.gridOk = [S.gridOk];
J.tMin = [S.tMin];  J.tMed = [S.tMed];  J.tMax = [S.tMax];
J.xtrMax = [S.xtrMax];  J.vtrMax = [S.vtrMax];  J.wtrMax = [S.wtrMax];
J.nLuarKotak = [S.nLuarKotak];  J.nCepat = [S.nCepat];
J.maxXall = [S.maxXall];  J.nRailSw = [S.nRailSw];  J.nRailBal = [S.nRailBal];
J.nFall = [S.nFall];  J.nQuiet = [S.nQuiet];  J.nNoTrig = [S.nNoTrig];
J.nXover01 = [S.nXover01];
J.NIC = NIC;  J.NG = NG;
J.xtr = S(ib).xtr;  J.vtr = S(ib).vtr;  J.wtr = S(ib).wtr;
J.ttr = S(ib).ttr;  J.maxXallEach = S(ib).maxXall;  J.ok = S(ib).ok;
J.gxtr = S(ib).gxtr;  J.gvtr = S(ib).gvtr;  J.gttr = S(ib).gttr;
J.gridOkEach = S(ib).gridOkEach;
fid = fopen(fullfile(outDir,'angka_uji_trigger.json'),'w');
fprintf(fid,'%s',jsonencode(J)); fclose(fid);
fprintf(' Berkas: %s\n', outDir);
diary off;

%% ---------------------------------------------------------------------
function s = sebab(S,j,cfg)
if isnan(S.ttr(j))
    s = 'tanpa handover';
elseif ~S.railSw(j)
    s = '|x| lewat batas di swing-up';
elseif ~S.railBal(j)
    s = '|x| lewat batas di balance';
elseif ~S.fall(j)
    s = 'pendulum jatuh';
elseif S.tLastOut(j) > S.ttr(j) + cfg.Tend - cfg.tHold + 1e-9
    s = 'belum tenang di akhir';
else
    s = '-';
end
end

%% ---------------------------------------------------------------------
function y = ternary(c,a,b)
if c, y = a; else, y = b; end
end
