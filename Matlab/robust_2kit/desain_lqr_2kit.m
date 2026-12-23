%DESAIN_LQR_2KIT Sapuan ulang gain LQR untuk plant hasil fit kit2 dan kit3.
%
%   Model linear di tegak dari plant DESAIN nominal (titik tengah geometris
%   kit2 dan kit3). Kandidat aturan Bryson disaring dengan simulasi daerah
%   catch pada plant HASIL FIT kedua kit (nonlinier, gesek penuh), sehingga
%   satu K harus bekerja pada kedua plant.
%
%   Kriteria pilih: fraksi tertangkap TERBURUK di antara kedua kit. Kotak
%   handover (keadaan yang benar-benar diserahkan fase swing-up) diberi
%   bobot utama, peta catch luas sebagai penentu kedua.
%
%   Keluaran: hasil/desain_lqr_2kit.mat, .txt, .json, fig/fig_catch.png
%   Jalankan:  desain_lqr_2kit

clear; close all; clc;

here = fileparts(mfilename('fullpath'));
if isempty(here), here = pwd; end
addpath(here);
outDir = fullfile(here,'hasil');
figDir = fullfile(outDir,'fig');
if ~exist(outDir,'dir'), mkdir(outDir); end
if ~exist(figDir,'dir'), mkdir(figDir); end

[V, Pn] = parameter_plant_2kit('stik',false);
K2 = V(1).P; K3 = V(2).P;
Hs = syarat_2kit();
Ts = 2e-3; nsub = 2;
[An,Bn] = lin_model_2kit(Pn);

% K versi awal (parameter rev2.1) sebagai pembanding
mRoot = fileparts(here);                       % folder Matlab
S0 = load(fullfile(mRoot,'lqr','hasil','desain_lqr.mat'));
K_lama = S0.K;

% ---------------------------------------------------------------- kandidat
% Kolom: xm [m], pm [rad], vm [m/s], wm [rad/s] (skala Bryson); R = 1.
ids  = {'A11','A12','A13','A21','A22','A23','A31','A32','A33', ...
        'S1','S2','S3','S4','PAPER','B1','B2'};
grid = [0.12 0.50 0.50 3.00;
        0.12 0.50 0.50 1.00;
        0.12 0.50 0.50 0.50;
        0.12 0.20 0.50 3.00;
        0.12 0.20 0.50 1.00;
        0.12 0.20 0.50 0.50;
        0.12 0.10 0.50 3.00;
        0.12 0.10 0.50 1.00;
        0.12 0.10 0.50 0.50;
        0.05 0.20 0.50 1.00;
        0.30 0.20 0.50 1.00;
        0.12 0.20 0.20 1.00;
        0.12 0.20 1.00 1.00;
        0.10 0.05 0.10 0.05;
        0.20 0.20 0.50 1.00;
        0.40 0.20 0.50 1.00];

nG = numel(ids);
Kc = zeros(nG+1,4);
for i = 1:nG
    q = grid(i,:);
    Q = diag([1/q(1)^2, 1/q(2)^2, 1/q(3)^2, 1/q(4)^2]);
    Kc(i,:) = lqr(An,Bn,Q,1);
end
nG = nG + 1;
Kc(nG,:)  = K_lama;                   % pembanding versi awal
ids{nG}   = 'LAMA';
nC = size(Kc,1);

% ------------------------------------------------------------------- grid
% (a) peta catch luas: |phi| 0..1 rad, phidot -5..5 rad/s, cart 3 posisi
phA = 0:0.10:1.0;
wdA = -5:0.50:5;
xA  = [-0.03 0 0.03];
[PHA,WDA,XA] = ndgrid(phA,wdA,xA);
ZA = [XA(:).'; PHA(:).'; zeros(1,numel(PHA)); WDA(:).'];

% (b) kotak handover: keadaan yang benar-benar diserahkan fase swing-up
%     (|phi| <= 30 deg = 0,524 rad, |phidot| kecil, cart masih berayun)
phB = -0.54:0.18:0.54;
wdB = -1.5:0.5:1.5;
xB  = -0.08:0.04:0.08;
[PHB,WDB,XB] = ndgrid(phB,wdB,xB);
ZB = [XB(:).'; PHB(:).'; zeros(1,numel(PHB)); WDB(:).'];

optA = struct('Ts',Ts,'nsub',nsub,'tEnd',5.0,'tHold',0.8,'xLim',Hs.xLim, ...
              'phiFall',Hs.phiFall,'uMax',1.0);
optB = struct('Ts',Ts,'nsub',nsub,'tEnd',6.0,'tHold',1.0,'xLim',Hs.xLim, ...
              'phiFall',Hs.phiFall,'uMax',1.0);

% -------------------------------------------------------------- evaluasi
fracA2 = zeros(nC,1); fracA3 = zeros(nC,1);
fracB2 = zeros(nC,1); fracB3 = zeros(nC,1);
sat2   = zeros(nC,1); sat3   = zeros(nC,1);
maxReL = zeros(nC,2);  zMin = zeros(nC,2);  wFast = zeros(nC,1);
for i = 1:nC
    K = Kc(i,:);
    % kestabilan linear pada kedua kit (model linear masing-masing)
    [A2,B2] = lin_model_2kit(K2);
    [A3,B3] = lin_model_2kit(K3);
    p2 = eig(A2 - B2*K); p3 = eig(A3 - B3*K);
    maxReL(i,:) = [max(real(p2)), max(real(p3))];
    zMin(i,:)   = [min(-real(p2)./abs(p2)), min(-real(p3)./abs(p3))];
    wFast(i)    = max(abs(real([p2; p3])));

    Ra = catch_area_2kit(K,K2,Pn,ZA,optA);
    Rb = catch_area_2kit(K,K3,Pn,ZA,optA);
    fracA2(i) = Ra.frac;  fracA3(i) = Rb.frac;
    sat2(i) = mean(Ra.uSat); sat3(i) = mean(Rb.uSat);

    Ca = catch_area_2kit(K,K2,Pn,ZB,optB);
    Cb = catch_area_2kit(K,K3,Pn,ZB,optB);
    fracB2(i) = Ca.frac;  fracB3(i) = Cb.frac;
end

stabil = maxReL(:,1) < 0 & maxReL(:,2) < 0;
worstB = min(fracB2,fracB3);
worstA = min(fracA2,fracA3);
normK  = sqrt(sum(Kc.^2,2));
% Aturan pilih (berurutan, seluruh kandidat stabil linear di kedua kit):
%   1. fraksi kotak handover kit TERBURUK terbesar (keadaan yang benar-benar
%      diserahkan fase swing-up yang menentukan keberhasilan kaskade);
%   2. fraksi peta catch luas kit terburuk terbesar;
%   3. norma gain terkecil (usaha aktuator dan penguatan derau terkecil);
%   4. kutub tercepat paling lambat (paling tahan tunda dan riak kuantisasi).
ord = [];
idxS = find(stabil);
[~,ia] = sortrows([-worstB(idxS), -worstA(idxS), normK(idxS), wFast(idxS)]);
iSel = idxS(ia(1));
K = Kc(iSel,:);

% ------------------------------------------------------- analisis K terpilih
[A2,B2] = lin_model_2kit(K2);
[A3,B3] = lin_model_2kit(K3);
pcl2 = eig(A2 - B2*K);  pcl3 = eig(A3 - B3*K);
pcln = eig(An - Bn*K);

% margin pada plant nominal: rentang faktor gain aktuator k yang stabil
ks = logspace(-1.5,1,600);
stab = false(size(ks));
for i = 1:numel(ks), stab(i) = max(real(eig(An - ks(i)*Bn*K))) < 0; end
kMin = min(ks(stab));
if kMin <= ks(1), kMin = NaN; end
[~,Pm,~,Wcp] = margin(ss(An,Bn,K,0));
% faktor gain efektif tiap kit (rasio B3 plant terhadap plant desain)
kf2 = K2.B3/Pn.B3;  kf3 = K3.B3/Pn.B3;

% ------------------------------------------------------------------ laporan
fid = fopen(fullfile(outDir,'desain_lqr_2kit.txt'),'w');
pr = @(varargin) fprintf(fid,varargin{:});
pr('=================================================================\n');
pr(' DESAIN LQR SATU KONTROLER UNTUK KIT 2 DAN KIT 3 (PLANT HASIL FIT)\n');
pr('=================================================================\n');
pr(' Waktu        : %s\n', char(datetime('now','Format','yyyy-MM-dd HH:mm:ss')));
pr(' Plant desain : %s\n', Pn.sumber);
pr(' Plant simulasi: kit2 dan kit3 parameter_plant_2kit (M1 halus, stik mati)\n');
pr(' Konvensi     : phi = 0 tegak; z = [x; phi; xdot; phidot]; Ts %.1f ms\n', Ts*1e3);
pr(' Feedforward  : u = -K z + (Fk/ku) tanh(v/vs) + (beq/ku) v  (Pn)\n');
pr('=================================================================\n\n');

pr('[1] MODEL LINEAR PLANT DESAIN (nominal)\n');
pr('  Delta = Mp*Jp - (ml)^2 = %.6e\n', Pn.Delta);
pr('  A =\n'); pr('   %+10.5f %+10.5f %+10.5f %+10.5f\n', An.');
pr('  B = [%+10.5f; %+10.5f; %+10.5f; %+10.5f]\n', Bn);
pr('  Kutub open-loop (nominal) : %s\n', sprintf('%+.4f ', eig(An)));
pr('  B3 nominal %.2f | kit2 %.2f | kit3 %.2f m/s^2 per duty\n', ...
   Pn.B3, K2.B3, K3.B3);
pr('  Faktor gain efektif kit2 k = %.3f, kit3 k = %.3f\n\n', kf2, kf3);

pr('[2] KANDIDAT %d DESAIN DAN HASIL SAPUAN CATCH\n', nC);
pr('  id     K1      K2      K3      K4   | maxRe2 maxRe3 zMin2 zMin3 wMax');
pr(' | B2%%  B3%%  A2%%  A3%%  sat2 sat3\n');
for i = 1:nC
    pr(['  %-5s %+7.2f %+7.2f %+7.2f %+6.2f | %+6.2f %+6.2f %5.2f %5.2f %4.0f' ...
        ' | %4.0f %4.0f %4.0f %4.0f %4.0f %4.0f\n'], ids{i}, Kc(i,:), ...
        maxReL(i,1), maxReL(i,2), zMin(i,1), zMin(i,2), wFast(i), ...
        100*fracB2(i), 100*fracB3(i), 100*fracA2(i), 100*fracA3(i), ...
        100*sat2(i), 100*sat3(i));
end
pr('\n  B = kotak handover (%d titik), A = peta catch luas (%d titik);\n', ...
   size(ZB,2), size(ZA,2));
pr('  angka = persen titik yang tertangkap pada kit tersebut.\n');
pr('  Aturan pilih berurutan: (1) B kit TERBURUK terbesar, (2) A kit terburuk,\n');
pr('  (3) norma gain terkecil, (4) kutub tercepat paling lambat.\n');
pr('  Kandidat terpilih: %s\n\n', ids{iSel});

pr('[3] DESAIN TERPILIH\n');
pr('  K = [%s]\n', sprintf('%+.4f ', K));
pr('  ||K||_2 = %.3f\n', norm(K));
pr('  Kutub tercepat (kit2/kit3) = %.0f / %.0f 1/s\n', ...
   max(abs(real(pcl2))), max(abs(real(pcl3))));
pr('  Kutub closed-loop nominal (Re, Im):\n');
pp = sort(pcln,'ComparisonMethod','real');
for i = 1:4
    pr('    %+9.4f %+9.4f   (|z| %.3f, zeta %.3f, wn %.3f)\n', ...
        real(pp(i)), imag(pp(i)), abs(pp(i)), -real(pp(i))/abs(pp(i)), abs(pp(i)));
end
pr('  Kutub kit2: max Re %+.4f, zeta min %.3f\n', max(real(pcl2)), min(-real(pcl2)./abs(pcl2)));
pr('  Kutub kit3: max Re %+.4f, zeta min %.3f\n', max(real(pcl3)), min(-real(pcl3)./abs(pcl3)));
pr('  Closed-loop nominal stabil untuk faktor gain aktuator k in [%.3f, Inf]\n', kMin);
pr('  Margin fase %.1f deg pada %.1f rad/s (nominal)\n', Pm, Wcp);
pr('  Kotak handover tertangkap: kit2 %.0f %%, kit3 %.0f %%\n', ...
   100*fracB2(iSel), 100*fracB3(iSel));
pr('  Peta catch luas       : kit2 %.0f %%, kit3 %.0f %%\n', ...
   100*fracA2(iSel), 100*fracA3(iSel));

pr('\n[4] PEMBANDING: K VERSI AWAL PADA PLANT HASIL FIT\n');
iL = find(strcmp(ids,'LAMA'));
pr('  K lama = [%s]\n', sprintf('%+.4f ', K_lama));
pr('  Kotak handover: kit2 %.0f %%, kit3 %.0f %%\n', ...
   100*fracB2(iL), 100*fracB3(iL));
pr('  Peta catch luas: kit2 %.0f %%, kit3 %.0f %%\n', ...
   100*fracA2(iL), 100*fracA3(iL));
pr('  Kutub kit2 max Re %+.4f, kit3 max Re %+.4f\n', maxReL(iL,1), maxReL(iL,2));
fclose(fid);

save(fullfile(outDir,'desain_lqr_2kit.mat'),'Pn','K2','K3','An','Bn','K','Kc', ...
     'ids','grid','fracA2','fracA3','fracB2','fracB3','sat2','sat3','maxReL', ...
     'zMin','wFast','worstB','worstA','normK','iSel','kMin','Pm','Wcp', ...
     'kf2','kf3','K_lama','ZA','ZB','pcln');

S = struct('plant_desain',Pn.sumber,'K',K,'ids',ids,'Kc',Kc, ...
           'fracB2',fracB2,'fracB3',fracB3,'fracA2',fracA2,'fracA3',fracA3, ...
           'kMin',kMin,'margin_fase_deg',Pm,'wcp',Wcp,'kf2',kf2,'kf3',kf3, ...
           'terpilih',ids{iSel},'K_lama',K_lama);
fidj = fopen(fullfile(outDir,'desain_lqr_2kit.json'),'w');
fprintf(fidj,'%s',jsonencode(S,'PrettyPrint',true));
fclose(fidj);

% ------------------------------------------------------------------ gambar
f = figure('Visible','off','Position',[100 100 1000 420]);
Ra = catch_area_2kit(K,K2,Pn,ZA,optA);
Rb = catch_area_2kit(K,K3,Pn,ZA,optA);
for s = 1:2
    subplot(1,2,s);
    R = Ra; nm = 'Kit 2';
    if s == 2, R = Rb; nm = 'Kit 3'; end
    okA = reshape(R.ok, numel(phA), numel(wdA), numel(xA));
    M = 100*squeeze(mean(okA,3));
    imagesc(wdA, phA, M); axis xy; clim([0 100]); colorbar;
    xlabel('phidot [rad/s]'); ylabel('|phi| [rad]');
    title(sprintf('%s: tertangkap [%%] (K terpilih)', nm));
    hold on; yline(30*pi/180,'w--','30 deg');
end
print(f,'-dpng','-r120',fullfile(figDir,'fig_catch_2kit.png')); close(f);

fprintf('desain_lqr_2kit: selesai. K terpilih (%s) = [%s]\n', ids{iSel}, sprintf('%+.4f ',K));
fprintf('  kotak handover kit2 %.0f%%, kit3 %.0f%% | peta catch kit2 %.0f%%, kit3 %.0f%%\n', ...
    100*fracB2(iSel), 100*fracB3(iSel), 100*fracA2(iSel), 100*fracA3(iSel));
fprintf('  kutub kit2 maxRe %+.3f, kit3 maxRe %+.3f, kMin %.3f\n', ...
    max(real(pcl2)), max(real(pcl3)), kMin);
