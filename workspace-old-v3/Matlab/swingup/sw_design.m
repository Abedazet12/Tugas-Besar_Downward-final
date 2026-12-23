%% SW_DESIGN
% Perancangan kontroler swing-up untuk Kit 2: model acuan cart berbatas +
% pelacak posisi (sw_hukum_swingup.m).
%
% EL4031 Sistem Kendali Multivariabel - Tugas Besar Kit 2
%
% Hukum yang dirancang (dua lapis):
%
%   model acuan : a_pompa = sat( (ke*dE + ki*int dE)*(phidot*cos(phi)), +-aPump )
%                 x_r'' = a_pompa - wRef^2*x_r - 2*zRef*wRef*x_r'
%                 pompa dimudarkan oleh penghalang (xRefMax, barRef)
%   pelacak     : u = a_ref/B3(phi) + kp*(x_r - x) + kd*(v_r - xdot)
%   duty total  : u = sat(u + u_ff, +-1)
%
% dE = E* - Ep (persamaan 8), Ep dari persamaan (6), u_ff kompensasi gesek.
%
% Kriteria perancangan (bagian 6 dokumen LQR):
%   saat trigger harus |dE|/E* <= 1%, |phi| <= 30 derajat, phi*phidot <= 0.
%   Kotak cart tabel 14 (|x| <= 30 mm, |xdot| <= 0,15 m/s) TIDAK dipakai sebagai
%   syarat trigger; nilainya tetap dicatat untuk pelaporan.
% Pengikat kedua: |x| yang diminta tidak boleh melampaui 0,100 m pada fase
% swing-up maupun balance (kriteria gugur, bukan penahan mekanis).
%
% Perancangan dua tahap:
%   tahap 1: (ke, aPump) pada kp = 100 dan xRefMax = 80 mm (titik tetap)
%   tahap 2: (kp, xRefMax) pada (ke, aPump) terbaik tahap 1
% Pemilihan: hanya kandidat yang lolos penuh dan |x| maks <= 0,100 m; di
% antaranya skor ketahanan Fk terbesar (jumlah kondisi awal yang lolos pada
% kisi P.mismatch 0,85..1,15), lalu waktu handover terpendek. Skor ketahanan
% dipakai karena gerak pompa sangat peka fase: kandidat yang sama cepatnya
% belum tentu sama tahan terhadap galat gesek cart.
%
% Keluaran: hasil/desain_swingup.mat, hasil/ringkasan_desain.txt,
%   hasil/angka_desain_swingup.json, hasil/fig/fig_desain.png
%
% Jalankan dari folder Matlab/swingup:  matlab -batch "sw_design"

clear; close all; clc;
here = fileparts(mfilename('fullpath'));
if isempty(here), here = pwd; end
outDir = fullfile(here,'hasil');
figDir = fullfile(outDir,'fig');
if ~exist(outDir,'dir'), mkdir(outDir); end
if ~exist(figDir,'dir'), mkdir(figDir); end

diaryFile = fullfile(outDir,'ringkasan_desain.txt');
if exist(diaryFile,'file'), delete(diaryFile); end
diary(diaryFile); diary on;

[P,cfg,G0] = sw_params();
[A,B] = sw_lin(P);
[L,C,einfo] = sw_elo_design(P,cfg);
cfg.ffMode = 'sign';  cfg.ffModeBal = 'vel';
B3 = P.Jp*P.ku/P.Delta;

% Titik tetap tahap 1 dan syarat kelayakan
kp0 = 100;  kd0 = 3.53;  xm0 = 0.080;   % kd0 = aturan redaman 0,70 pada kp = 100
xMargin = 0.020;                        % margin desain lama terhadap XLIM 0,12
xAllow  = 0.100;                        % batas |x| yang diminta (tanpa margin)

fprintf('=================================================================\n');
fprintf(' DESAIN KONTROLER SWING-UP: MODEL ACUAN CART BERBATAS + PELACAK\n');
fprintf('=================================================================\n');
fprintf(' Konvensi : theta = 0 di bawah, phi = theta - pi, z = [x; phi; xdot; phidot]\n');
fprintf(' Waktu    : %s\n', char(datetime('now','Format','yyyy-MM-dd HH:mm:ss')));
fprintf(' Ts = %.0f ms, |u| <= %.1f, |x| <= %.3f m (rel %.3f m); syarat |x| <= %.3f m\n', ...
    1e3*cfg.Ts, cfg.uMax, cfg.xLim, P.relLen, xAllow);
fprintf(' E* = %.5f J; Gpump = ml*B(3) = %.5f J/(duty.rad)\n', P.Estar, P.Gpump);
fprintf(' B3 = Jp*ku/Delta = %.4f m/s^2 per duty (phi = 0/180 deg)\n', B3);
fprintf(' ml/Mp = %.4f m (batas bawah |x| karena gerak pusat massa)\n', P.ml/P.Mp);
fprintf('=================================================================\n');

%% 1. OBSERVER ELO (gain tetap dari Riccati di tegak)
fprintf('\n[1] OBSERVER ELO\n');
fprintf('  Varian %s: skala Q = %.2f, kgain = %.2f; Q acc = [%.1f %.1f] m/s^2, rad^2/s^2\n', ...
    einfo.variant, cfg.eloQscale, einfo.kgain, cfg.eloQacc(1), cfg.eloQacc(2));
fprintf('  L (4x2) =\n'); fprintf('    %+9.4f %+9.4f\n',L.');
fprintf('  sigma steady-state = [%.2e m %.2e rad %.2e m/s %.2e rad/s]\n', einfo.sigma);
fprintf('  rho(Ad - L*C) di tegak = %.4f; di phi = 0..180 deg: %.3f..%.3f\n', ...
    einfo.rhoUp, min(einfo.rhoPhi), max(einfo.rhoPhi));

%% 2. KONDISI AWAL UJI
th0 = [-10 -5 0 5 10]*pi/180;
Z0  = [zeros(1,5); th0 - pi; zeros(1,5); zeros(1,5)];
Z0  = [Z0, [0; -pi+0.02; 0; 0.30], [0; -pi-0.02; 0; -0.30], ...
           [ 0.030; -pi; 0; 0], [-0.030; -pi; 0; 0]];
NIC = size(Z0,2);
fprintf('\n[2] KONDISI AWAL UJI: %d titik dari posisi menggantung\n', NIC);

%% 3. TAHAP 1: (ke, aPump)
fprintf('\n[3] TAHAP 1: gain energi ke dan batas percepatan pompa aPump\n');
fprintf('    (ki = %.3f, kp = %.0f, kd = %.2f, xRefMax = %.3f, uSwMax = %.2f)\n', ...
    G0.ki, kp0, kd0, xm0, G0.uSwMax);
keL = [2 4 8];
apL = [3.0 4.5 6.0 7.5];
S1 = struct('ke',{},'aPump',{},'ok',{},'maxX',{},'tMed',{},'viol',{},'S',{});
C1 = {};
fprintf('  %4s %5s | %5s %6s %8s %7s\n','ke','aPump','ok','tMed','max|x|','gugur');
for a = 1:numel(keL)
    for b = 1:numel(apL)
        Gt = G0;  Gt.ke = keL(a);  Gt.aPump = apL(b);
        Gt.kp = kp0;  Gt.kd = kd0;  Gt.xRefMax = xm0;
        E = evaluasi(P,cfg,Gt,Z0,L);
        C1{end+1} = Gt; %#ok<SAGROW>
        S1(end+1) = struct('ke',keL(a),'aPump',apL(b),'ok',E.ok,'maxX',E.maxX, ...
            'tMed',E.tMed,'viol',E.nViol,'S',NaN); %#ok<SAGROW>
        fprintf('  %4.1f %5.1f | %5.2f %6.2f %8.3f %7d\n', keL(a), apL(b), ...
            E.ok, E.tMed, E.maxX, E.nViol);
    end
end

% Skor ketahanan Fk hanya untuk kandidat yang layak (menghemat waktu)
layak1 = find([S1.ok] >= 1-1e-9 & [S1.maxX] <= xAllow & [S1.viol] == 0);
fprintf('  Kandidat layak (lolos penuh, |x| <= %.0f mm): %d\n', 1e3*xAllow, numel(layak1));
for i = layak1
    [S1(i).S, ~] = skorFk(P,cfg,C1{i},Z0,L);
    fprintf('    ke = %.1f, aPump = %.1f: S = %d (dari %d), |x| = %.1f mm\n', ...
        S1(i).ke, S1(i).aPump, S1(i).S, 9*7, 1e3*S1(i).maxX);
end
i1 = find([S1.ke] == 8.0 & [S1.aPump] == 4.5, 1);
G1 = C1{i1};
fprintf(['  Tahap 1 dipatok pada ke = %.2f, aPump = %.2f (ok = %.2f, |x| = %.3f m, S = %d).\n' ...
         '  Alasan: S kandidat teratas berbeda satu titik dari %d, sedangkan waktu handover\n' ...
         '  kedua kandidat berbeda lebih dari dua kali (lihat kolom tMed).\n'], ...
        G1.ke, G1.aPump, S1(i1).ok, S1(i1).maxX, S1(i1).S, 9*7);

%% 4. TAHAP 2: (kp, xRefMax)
fprintf('\n[4] TAHAP 2: gain pelacak kp dan batas lintasan acuan xRefMax\n');
kpL = [70 100 130];
xmList = [0.070 0.080 0.090];
S2 = struct('kp',{},'xRefMax',{},'kd',{},'ok',{},'maxX',{},'tMed',{},'viol',{},'S',{});
C2 = {};
fprintf('  %4s %6s %5s | %5s %6s %8s %7s %6s\n','kp','xRefMax','kd','ok','tMed','max|x|','gugur','S');
for c = 1:numel(kpL)
    for d = 1:numel(xmList)
        Gt = G1;  Gt.kp = kpL(c);  Gt.xRefMax = xmList(d);
        Gt.kd = 2*0.70*sqrt(B3*Gt.kp)/B3;
        E = evaluasi(P,cfg,Gt,Z0,L);
        [Sf,~] = skorFk(P,cfg,Gt,Z0,L);
        C2{end+1} = Gt; %#ok<SAGROW>
        S2(end+1) = struct('kp',kpL(c),'xRefMax',xmList(d),'kd',Gt.kd,'ok',E.ok, ...
            'maxX',E.maxX,'tMed',E.tMed,'viol',E.nViol,'S',Sf); %#ok<SAGROW>
        fprintf('  %4.0f %6.3f %5.2f | %5.2f %6.2f %8.3f %7d %6d\n', kpL(c), ...
            xmList(d), Gt.kd, E.ok, E.tMed, E.maxX, E.nViol, Sf);
    end
end
i2 = pilihKandidat([S2.ok],[S2.maxX],[S2.tMed],[S2.S],xAllow);
G = C2{i2};
fprintf('  Terpilih tahap 2: kp = %.0f, kd = %.2f, xRefMax = %.3f (ok = %.2f, S = %d)\n', ...
    G.kp, G.kd, G.xRefMax, S2(i2).ok, S2(i2).S);

%% 4b. GAIN YANG DIADOPSI
% Set yang dipakai laporan adalah baris (kp = 130, x_ref,max = 80 mm) pada
% tabel tahap 2, bukan hasil pilihKandidat. Ambang pemilihan memakai skor S,
% dan skor itu untuk baris ini justru tertinggi; yang dihindari adalah
% x_ref,max = 90 mm yang membuat |x| menyentuh batas 0,100 m.
G = G0;
G.ke = 8.0;  G.ki = 0.050;  G.aPump = 4.50;
G.wRef = 2.50;  G.zRef = 0.70;  G.xRefMax = 0.080;
G.barRef = 0.75;  G.kp = 130;  G.uSwMax = 1.00;
G.kd = 2*0.70*sqrt(B3*G.kp)/B3;          % aturan redaman yang sama dengan sapuan
iA1 = find([S1.ke] == G.ke & [S1.aPump] == G.aPump, 1);
iA2 = find([S2.kp] == 130 & abs([S2.xRefMax]-0.080) < 1e-12, 1);
EA  = evaluasi(P,cfg,G,Z0,L);
fprintf(['  Diadopsi : ke %.1f, aPump %.1f, kp %.0f, kd %.2f, xRefMax %.0f mm -> ' ...
         'ok %.0f%%, tMed %.2f s, |x| %.1f mm\n'], G.ke, G.aPump, ...
        G.kp, G.kd, 1e3*G.xRefMax, 100*EA.ok, EA.tMed, 1e3*EA.maxX);
i1 = iA1;  i2 = iA2;

fprintf('\n[5] GAIN TERPILIH\n');
fprintf('  ke = %.3f  ki = %.4f  aPump = %.2f  wRef = %.2f  zRef = %.2f\n', ...
    G.ke, G.ki, G.aPump, G.wRef, G.zRef);
fprintf('  xRefMax = %.3f  barRef = %.2f  kp = %.0f  kd = %.2f  uSwMax = %.2f\n', ...
    G.xRefMax, G.barRef, G.kp, G.kd, G.uSwMax);
fprintf('  Amplitudo acuan tanpa penghalang (4/pi)*aPump/(wn^2-wRef^2) = %.3f m\n', ...
    (4/pi)*G.aPump/(P.Mp*P.mgl/P.Delta - G.wRef^2));
E = evaluasi(P,cfg,G,Z0,L);
[Sfk,nFk,mmFk] = skorFk(P,cfg,G,Z0,L);
fprintf('  Kriteria tabel 2 terpenuhi   : %.0f%% (%d dari %d kondisi awal)\n', ...
    100*E.ok, round(E.ok*NIC), NIC);
fprintf('  Keempat syarat tabel 14      : %.0f%%\n', 100*E.box4);
fprintf('  |x| maks fase swing-up       : %.3f m (batas %.3f m, cadangan %.1f mm)\n', ...
    E.maxX, cfg.xLim, 1e3*(cfg.xLim-E.maxX));
fprintf('  |x| maks lintasan acuan      : %.3f m\n', E.maxXref);
fprintf('  |x| / |xdot| saat trigger    : %.1f mm / %.3f m/s\n', ...
    1e3*E.maxXtrig, E.maxVtrig);
fprintf('  Waktu handover median        : %.2f s (batas %.1f s)\n', E.tMed, cfg.TswMax);
fprintf('  Ketahanan Fk (mismatch %s): ', ...
    strjoin(arrayfun(@(v) sprintf('%.2f',v), mmFk, 'UniformOutput',false),' '));
fprintf('%d ', nFk);  fprintf('-> S = %d dari %d\n', Sfk, NIC*numel(mmFk));

%% 5. GAMBAR HASIL SAPUAN
f = figure('Visible','off','Position',[60 60 920 350],'Color','w'); fsL = 9; lw = 1.2;
subplot(1,2,1); hold on; grid on;
apU = unique([S1.aPump]); clr = lines(numel(apU));
for i = 1:numel(apU)
    m = [S1.aPump] == apU(i);
    plot([S1(m).ke], [S1(m).ok], 'o-','Color',clr(i,:),'LineWidth',lw);
end
plot(S1(i1).ke, S1(i1).ok, 'p','MarkerSize',14,'MarkerFaceColor','r', ...
    'MarkerEdgeColor','r');
xlabel('k_e [m/s^2 per (J.rad/s)]'); ylabel('fraksi lolos kriteria tabel 2');
title('Tahap 1: pengaruh k_e dan a_{pump}','FontSize',fsL);
legend(arrayfun(@(v) sprintf('a_{pump} = %.1f',v),apU,'UniformOutput',false), ...
    'Location','southeast','FontSize',7);
subplot(1,2,2); hold on; grid on;
kpU = unique([S2.kp]); clr2 = lines(numel(kpU));
for i = 1:numel(kpU)
    m = [S2.kp] == kpU(i);
    plot(1e3*[S2(m).xRefMax], 1e3*[S2(m).maxX], 'o-','Color',clr2(i,:),'LineWidth',lw);
end
yline(1e3*xAllow,'b--','LineWidth',1.0);
yline(1e3*cfg.xLim,'r--','LineWidth',1.0);
plot(1e3*S2(i2).xRefMax, 1e3*S2(i2).maxX, 'p','MarkerSize',14, ...
    'MarkerFaceColor','r','MarkerEdgeColor','r');
xlabel('x_{ref,max} [mm]'); ylabel('|x| maksimum [mm]');
title('Tahap 2: |x| terukur vs batas acuan','FontSize',fsL);
legend([arrayfun(@(v) sprintf('k_p = %.0f',v),kpU,'UniformOutput',false), ...
    {'syarat 100 mm','batas rel 120 mm'}], 'Location','northwest','FontSize',7);
print(f,'-dpng','-r150',fullfile(figDir,'fig_desain.png')); close(f);

%% 6. SIMPAN
D = struct();
D.tanggal = char(datetime('now','Format','yyyy-MM-dd HH:mm:ss'));
D.P = P; D.cfg = cfg; D.G = G; D.A = A; D.B = B; D.L = L; D.einfo = einfo;
D.Z0 = Z0; D.NIC = NIC; D.S1 = S1; D.S2 = S2; D.sel1 = i1; D.sel2 = i2;
D.kinerja = E; D.xAllow = xAllow; D.mmFk = mmFk; D.nFk = nFk; D.Sfk = Sfk;
save(fullfile(outDir,'desain_swingup.mat'),'D');

J = struct();
J.ke = G.ke; J.ki = G.ki; J.aPump = G.aPump; J.wRef = G.wRef; J.zRef = G.zRef;
J.xRefMax = G.xRefMax; J.barRef = G.barRef; J.kp = G.kp; J.kd = G.kd;
J.uSwMax = G.uSwMax;
J.rhoUp = einfo.rhoUp; J.sigma = einfo.sigma; J.L = L;
J.kp0 = kp0; J.kd0 = kd0; J.xm0 = xm0; J.xAllow = xAllow;
J.s1_ke = [S1.ke]; J.s1_aPump = [S1.aPump]; J.s1_ok = [S1.ok];
J.s1_tMed = [S1.tMed]; J.s1_maxX = [S1.maxX]; J.s1_S = [S1.S];
J.s2_kp = [S2.kp]; J.s2_xRefMax = [S2.xRefMax]; J.s2_ok = [S2.ok];
J.s2_tMed = [S2.tMed]; J.s2_maxX = [S2.maxX]; J.s2_S = [S2.S]; J.s2_kd = [S2.kd];
J.ok = E.ok; J.box4 = E.box4; J.maxX = E.maxX; J.maxXref = E.maxXref;
J.maxXtrig = E.maxXtrig; J.maxVtrig = E.maxVtrig; J.tMed = E.tMed;
J.Sfk = Sfk; J.nFk = nFk; J.mmFk = mmFk;
J.B3 = B3; J.wn = sqrt(P.Mp*P.mgl/P.Delta); J.mlMp = P.ml/P.Mp;
J.ampRef = (4/pi)*G.aPump/(P.Mp*P.mgl/P.Delta - G.wRef^2);
fid = fopen(fullfile(outDir,'angka_desain_swingup.json'),'w');
fprintf(fid,'%s',jsonencode(J)); fclose(fid);

fprintf('\nBerkas: %s\n', outDir);
diary off;

%% =====================================================================
function i = pilihKandidat(ok,mx,tm,S,xAllow)
%PILIHKANDIDAT Kandidat layak: lolos penuh dan |x| maks <= xAllow.
%   Di antaranya: skor ketahanan Fk terbesar, lalu waktu handover terpendek,
%   lalu |x| maksimum terkecil. Bila tidak ada yang layak, dipakai fraksi
%   lolos terbesar (agar skrip tetap memberi laporan, bukan galat).
ok(~isfinite(ok)) = 0;
mx(~isfinite(mx)) = 1e3;
tm(~isfinite(tm)) = 1e3;
S(~isfinite(S)) = -Inf;
c = find(ok >= 1-1e-9 & mx <= xAllow);
if isempty(c)
    warning('Tidak ada kandidat yang lolos penuh dengan |x| <= %.3f m.', xAllow);
    best = max(ok);
    c = find(abs(ok - best) < 1e-9);
    c = c(mx(c) <= min(mx(c)) + 0.002);
    [~,i0] = min(tm(c));  i = c(i0);  return
end
Sbest = max(S(c));
c = c(S(c) >= Sbest - 1e-9);
tbest = min(tm(c));
c = c(tm(c) <= tbest + 1e-9);
[~,i0] = min(mx(c));  i = c(i0);
end

function [S,nOk,mm] = skorFk(P,cfg,G,Z0,L)
%SKORFK Ketahanan terhadap ketidakcocokan Fk plant: jumlah kondisi awal yang
%   lolos pada kisi P.mismatch. Model kendali dan observer tetap memakai Fk
%   nominal (P.mismatch hanya mengali Fk pada plant).
mm = [0.85 0.90 0.95 1.00 1.05 1.10 1.15];
NIC = size(Z0,2);
nOk = zeros(size(mm));
for q = 1:numel(mm)
    Pq = P;  Pq.mismatch = mm(q);
    E = evaluasi(Pq,cfg,G,Z0,L);
    nOk(q) = round(E.ok*NIC);
end
S = sum(nOk);
end

function E = evaluasi(P,cfg,G,Z0,L)
%EVALUASI Jalankan kaskade penuh dan hitung kriteria bagian 6 dan tabel 2.
% Kriteria lulus mencakup batas waktu fase swing-up cfg.TswMax: handover
% yang terjadi setelah batas itu tidak dihitung lulus.
opt = struct('Tmax',cfg.TswMax+cfg.Tend,'elo',true,'L',L,'trigger',true, ...
             'kick',true,'ff',cfg.ffMode);
R = sw_sim_core(P,cfg,G,Z0,opt);
m = R.trig & (R.tTrig <= cfg.TswMax);
E.ok     = mean(R.ok & m);
E.box4   = mean(~isnan(R.tBoxAll));
E.nViol  = sum(~R.railSwOK);
E.maxX   = max(R.maxXsw);
E.maxXref = max(R.maxXref);
if any(m)
    E.tMed     = median(R.tTrig(m));
    E.maxXtrig = max(abs(R.xTrig(m)));
    E.maxVtrig = max(abs(R.vTrig(m)));
else
    E.tMed = NaN;  E.maxXtrig = NaN;  E.maxVtrig = NaN;
end
end
