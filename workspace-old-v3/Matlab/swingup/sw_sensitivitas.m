%% SW_SENSITIVITAS
% Sensitivitas kaskade swing-up -> handover -> LQR terhadap pilihan
% implementasi dan ketidakcocokan model.
%
% EL4031 Sistem Kendali Multivariabel - Tugas Besar Kit 2
%
% Bagian A: kasus implementasi dan ketidakcocokan model
% Bagian B: tabel toleransi state cart saat handover (kotak tabel 14 vs
%           toleransi terukur)
%
% Keluaran: hasil/sensitivitas.mat, hasil/ringkasan_sensitivitas.txt,
%   hasil/angka_sensitivitas.json, hasil/fig/fig_sensitivitas.png
%
% Jalankan dari folder Matlab/swingup setelah sw_design:
%   matlab -batch "sw_sensitivitas"

clear; close all; clc;
here = fileparts(mfilename('fullpath'));
if isempty(here), here = pwd; end
outDir = fullfile(here,'hasil');
figDir = fullfile(outDir,'fig');
if ~exist(outDir,'dir'), mkdir(outDir); end

diaryFile = fullfile(outDir,'ringkasan_sensitivitas.txt');
if exist(diaryFile,'file'), delete(diaryFile); end
diary(diaryFile); diary on;

[P,cfg,G] = sw_params();
fDes = fullfile(outDir,'desain_swingup.mat');
if exist(fDes,'file'), Sd = load(fDes); G = Sd.D.G; end
[L,C,einfo] = sw_elo_design(P,cfg);

th0 = [-10 -5 0 5 10]*pi/180;
Z0  = [zeros(1,5); th0 - pi; zeros(1,5); zeros(1,5)];
Z0  = [Z0, [0; -pi+0.02; 0; 0.30], [0; -pi-0.02; 0; -0.30], ...
           [ 0.030; -pi; 0; 0], [-0.030; -pi; 0; 0]];
NIC = size(Z0,2);

fprintf('=================================================================\n');
fprintf(' SENSITIVITAS KASKADE SWING-UP -> HANDOVER -> LQR\n');
fprintf('=================================================================\n');
fprintf(' Waktu: %s\n', char(datetime('now','Format','yyyy-MM-dd HH:mm:ss')));
fprintf(' Gain : ke = %.2f, ki = %.3f, aPump = %.2f, xRefMax = %.3f, kp = %.0f, kd = %.2f\n', ...
    G.ke, G.ki, G.aPump, G.xRefMax, G.kp, G.kd);

%% A. KASUS IMPLEMENTASI DAN KETIDAKCOCOKAN MODEL
kasus = { ...
  'nominal',                    struct(),                          struct(), struct(); ...
  'tanpa ELO (state sebenarnya)', struct('elo',false),             struct('quant',false), struct(); ...
  'FF Coulomb swing-up: none',  struct(),                          struct('ffMode','none'), struct(); ...
  'FF Coulomb swing-up: vel',   struct(),                          struct('ffMode','vel'), struct(); ...
  'FF balance: sign',           struct(),                          struct('ffModeBal','sign'), struct(); ...
  'tanpa kompensasi viskos',    struct(),                          struct('ffBeq',0), struct(); ...
  'Fk plant 0,7x',              struct('mismatch',0.7),           struct(), struct(); ...
  'Fk plant 1,3x',              struct('mismatch',1.3),           struct(), struct(); ...
  'Ts 4 ms',                    struct('Ts',4e-3),                struct('Ts',4e-3), struct(); ...
  'tanpa syarat cart trigger',  struct(),                          struct('trigCart',false), struct() };

nK = size(kasus,1);
S = struct('nama',{},'trig',{},'ok',{},'box3',{},'box14',{},'maxX',{},'maxVx',{},'tMed',{});
fprintf('\n[A] %d kasus, %d kondisi awal\n', nK, NIC);
fprintf('  %-30s %6s %6s %6s %6s %8s %8s\n','kasus','trig','ok','box3','box14','max|x|','max|vx|');
for i = 1:nK
    Pk = P;  cf = cfg;
    mk = kasus{i,2};  ck = kasus{i,3};
    fn = fieldnames(mk);
    for q = 1:numel(fn), Pk.(fn{q}) = mk.(fn{q}); end
    fn = fieldnames(ck);
    for q = 1:numel(fn), cf.(fn{q}) = ck.(fn{q}); end
    if isfield(ck,'Ts')
        cf.Ts   = ck.Ts;
        cf.nsub = max(1,round(ck.Ts/1e-3));    % sub-langkah RK4 ~1 ms
    end
    opt = struct('Tmax',cf.TswMax+cf.Tend,'elo',true,'L',L,'trigger',true, ...
                 'kick',true,'ff',cf.ffMode);
    if isfield(ck,'elo'), opt.elo = ck.elo; end
    R = sw_sim_core(Pk,cf,G,Z0,opt);
    m = R.trig;
    if any(m)
        mX = max(abs(R.xTrig(m)));  mV = max(abs(R.vTrig(m)));  mT = median(R.tTrig(m));
    else
        mX = NaN;  mV = NaN;  mT = NaN;
    end
    S(end+1) = struct('nama',kasus{i,1},'trig',mean(m),'ok',mean(R.ok), ...
        'box3',mean(~isnan(R.tBox3)),'box14',mean(~isnan(R.tBoxAll)), ...
        'maxX',mX,'maxVx',mV, ...
        'tMed',mT); %#ok<SAGROW>
    fprintf('  %-30s %6.2f %6.2f %6.2f %6.2f %8.3f %8.3f\n', kasus{i,1}, ...
        S(end).trig, S(end).ok, S(end).box3, S(end).box14, S(end).maxX, S(end).maxVx);
end

%% B. TABEL TOLERANSI STATE CART SAAT HANDOVER
xL = [0.030 0.040 0.060 0.090];
vL = [0.150 0.250 0.450 0.800];
B14 = zeros(numel(xL),numel(vL));
Bok = zeros(numel(xL),numel(vL));
fprintf('\n[B] Toleransi cart: fraksi lolos kriteria tabel 2\n');
fprintf('  %10s | %8s %8s %8s %8s\n','|x| [mm]','0,15','0,25','0,45','0,80');
for i = 1:numel(xL)
    for j = 1:numel(vL)
        cf = cfg; cf.cartBoxTrig = [xL(i) vL(j)];
        opt = struct('Tmax',cf.TswMax+cf.Tend,'elo',true,'L',L,'trigger',true, ...
                     'kick',true,'ff',cf.ffMode);
        R = sw_sim_core(P,cf,G,Z0,opt);
        B14(i,j) = mean(R.ok);
        Bok(i,j) = mean(R.trig);
    end
    fprintf('  %10.0f | %8.2f %8.2f %8.2f %8.2f\n', 1e3*xL(i), B14(i,:));
end
fprintf('  (baris = |x| maksimum, kolom = |xdot| maksimum [m/s])\n');

%% C. GAMBAR
f = figure('Visible','off','Position',[60 60 900 360],'Color','w'); fsL = 9;
subplot(1,2,1);
barh([S.ok],'FaceColor',[0.35 0.55 0.75]); hold on; grid on;
set(gca,'YTick',1:nK,'YTickLabel',{S.nama},'FontSize',7);
xlabel('fraksi lolos kriteria tabel 2'); xlim([0 1.05]);
title('Sensitivitas terhadap pilihan implementasi','FontSize',fsL);
subplot(1,2,2);
imagesc(vL,1e3*xL,B14); colorbar; clim([0 1]);
set(gca,'YDir','normal'); xlabel('|xdot| maks [m/s]'); ylabel('|x| maks [mm]');
title('Fraksi lolos vs toleransi cart','FontSize',fsL);
print(f,'-dpng','-r150',fullfile(figDir,'fig_sensitivitas.png')); close(f);

%% D. SIMPAN
Z = struct();
Z.tanggal = char(datetime('now','Format','yyyy-MM-dd HH:mm:ss'));
Z.G = G; Z.cfg = cfg; Z.kasus = S; Z.xL = xL; Z.vL = vL; Z.B14 = B14; Z.Bok = Bok;
save(fullfile(outDir,'sensitivitas.mat'),'Z');

J = struct();
J.nama = {S.nama}; J.trig = [S.trig]; J.ok = [S.ok]; J.box3 = [S.box3];
J.box14 = [S.box14]; J.maxX = fillmissing([S.maxX],"constant",-1); J.maxVx = fillmissing([S.maxVx],"constant",-1); J.tMed = fillmissing([S.tMed],"constant",-1);
J.xL = xL; J.vL = vL; J.B14 = B14; J.Bok = Bok;
fid = fopen(fullfile(outDir,'angka_sensitivitas.json'),'w');
fprintf(fid,'%s',jsonencode(J)); fclose(fid);

fprintf('\nBerkas: %s\n', outDir);
diary off;






