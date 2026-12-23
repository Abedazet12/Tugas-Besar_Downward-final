%DESAIN_LQR Desain kontroler balance LQR untuk kit pendulum-cart 2.
%
%   Menghitung model linear di tegak dari parameter_plant.m, menyusun 14
%   kandidat desain dengan aturan Bryson, menyaring kandidat dengan sapuan
%   daerah catch kasar, lalu menganalisis desain terpilih (A21).
%
%   Keluaran: Matlab/<folder>/hasil/desain_lqr.mat, desain_lqr.txt, desain_lqr.json
%   Jalankan dari folder Matlab:  desain_lqr
%
%   Gain yang dihasilkan HARUS sama dengan p.K di esp32_swingup.ino;
%   kecocokannya diperiksa cek_konsistensi_firmware.m.

clear; close all; clc;

here   = fileparts(mfilename('fullpath'));
if isempty(here), here = pwd; end
root   = fileparts(here);          % folder Matlab
addpath(root);
addpath(fullfile(root,'bersama'), fullfile(root,'lqr'), ...
        fullfile(root,'swingup'), fullfile(root,'estimator'));
outDir = fullfile(here,'hasil');
if ~exist(outDir,'dir'), mkdir(outDir); end

P  = parameter_plant();
Hs = syarat_handover();
Ts = 2e-3;
nsub = 2;

[A,B] = lin_model(P);
polesOL = eig(A);

% ---------------------------------------------------------------- kandidat
% Kolom: xm [m], pm [rad], vm [m/s], wm [rad/s] (skala Bryson).
ids  = {'A11','A12','A13','A21','A22','A23','A31','A32','A33', ...
        'S1','S2','S3','S4','PAPER'};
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
        0.10 0.05 0.10 0.05];

nC = numel(ids);
Kc = zeros(nC,4); maxRe = zeros(nC,1); normK = zeros(nC,1);
for i = 1:nC
    q = grid(i,:);
    Q = diag([1/q(1)^2, 1/q(2)^2, 1/q(3)^2, 1/q(4)^2]);
    R = 1;
    Kc(i,:) = lqr(A,B,Q,R);
    maxRe(i) = max(real(eig(A - B*Kc(i,:))));
    normK(i) = norm(Kc(i,:));
end

% ------------------------------------------------- penyaringan area catch
% Grid kasar 861 titik: |phi| 0..1 rad, phidot -5..5 rad/s, cart di tengah.
phiC = 0:0.05:1.0;
wdC  = -5:0.25:5;
[PH,WD] = meshgrid(phiC,wdC);
Z0 = [zeros(1,numel(PH)); PH(:).'; zeros(1,numel(PH)); WD(:).'];

areaC = zeros(nC,1); fracC = zeros(nC,1);
for i = 1:nC
    Ri = catch_area(Kc(i,:),P,Z0,struct('Ts',Ts,'nsub',nsub,'tEnd',6.0, ...
                                        'xLim',Hs.xLim));
    areaC(i) = sum(Ri.ok)*0.05*0.25;   % luas = jumlah sel tertangkap x luas sel
    fracC(i) = Ri.frac;
end

% ------------------------------------------------------- desain terpilih
% A21 dipilih: daerah catch terbesar di antara kandidat yang mendarat pada
% kutub dominan wajar; dipakai firmware dan laporan.
iSel = find(strcmp(ids,'A21'));
K    = Kc(iSel,:);

Acl = A - B*K;
pcl = eig(Acl);

% Kutub dalam bentuk Re/Im/zeta/wn
zeta = -real(pcl)./abs(pcl);
wn   = abs(pcl);

% Rentang gain aktuator k yang menjaga kestabilan: A - k*B*K.
ks = logspace(-2,1,400);
stable = false(size(ks));
for i = 1:numel(ks)
    stable(i) = max(real(eig(A - ks(i)*B*K))) < 0;
end
kMin = min(ks(stable));
if kMin <= ks(1), kMin = NaN; end

% Margin loop. LQR memberi margin gain tak terbatas ke arah PENAMBAHAN dan
% terbatas ke arah PENURUNAN sebesar 1/kMin (kMin = gain aktuator terkecil
% yang masih stabil). Margin fase dihitung dari loop L(s) = K(sI-A)^-1 B.
sysL = ss(A,B,K,0);
[~,Pm,~,Wcp] = margin(sysL);
GMdown = 1/kMin;

% Otoritas aktuator dan gesek
FmaxN = P.ku;
u0    = P.Fs/P.ku;
Fnet  = P.ku*1.0 - P.Fk;

% ---------------------------------------------------------------- ringkasan
fid = fopen(fullfile(outDir,'desain_lqr.txt'),'w');
pr = @(varargin) fprintf(fid,varargin{:});
pr('=================================================================\n');
pr(' DESAIN LQR UNTUK PENDULUM-CART KIT 2\n');
pr('=================================================================\n');
pr(' Parameter   : parameter_plant.m (old-v1, sama dengan firmware)\n');
pr(' Waktu       : %s\n', char(datetime('now','Format','yyyy-MM-dd HH:mm:ss')));
pr(' Konvensi   : phi = 0 saat tegak; z = [x; phi; xdot; phidot]\n');
pr(' Periode     : Ts = %.1f ms, saturasi |u| <= 1.0\n', Ts*1e3);
pr(' Kriteria gugur: |x| <= %.3f m\n', Hs.xLim);
pr('=================================================================\n\n');

pr('[1] MODEL LINEAR DI SEKITAR UPRIGHT\n');
pr('  Delta = Mp*Jp - (ml)^2 = %.6e\n', P.Delta);
pr('  A =\n'); pr('   %+10.5f %+10.5f %+10.5f %+10.5f\n', A.');
pr('  B = [%+10.5f; %+10.5f; %+10.5f; %+10.5f]\n', B);
pr('  Kutub open-loop: %s\n', sprintf('%+.4f ', polesOL));
pr('  Kutub tak stabil terbesar Re = %+.4f 1/s (waktu ganda %.3f s)\n', ...
   max(real(polesOL)), log(2)/max(real(polesOL)));
pr('  Otoritas aktuator: F_max = %.3f N, stiction Fs = %.3f N (u0 = %.3f)\n', ...
   FmaxN, P.Fs, u0);
pr('  Gaya bersih pada duty 1,0 = %.3f N (akselerasi cart %.2f m/s^2)\n\n', ...
   Fnet, Fnet/(P.Mp));

pr('[2] KANDIDAT %d DESAIN\n', nC);
pr('  id        xm    pm    vm    wm |        K1        K2        K3        K4 |   maxRe    |K|\n');
for i = 1:nC
    pr('  %-6s %5.2f %5.2f %5.2f %5.2f | %+9.3f %+9.3f %+9.3f %+9.3f | %+8.3f %6.2f\n', ...
       ids{i}, grid(i,:), Kc(i,:), maxRe(i), normK(i));
end
pr('\n');

pr('[3] PENYARINGAN: SAPUAN KASAR AREA CATCH (%d kondisi awal)\n', numel(PH));
pr('  id        luas   frac%%\n');
for i = 1:nC
    pr('  %-6s %8.3f %6.1f\n', ids{i}, areaC(i), 100*fracC(i));
end
pr('\n  Desain terpilih: %s\n', ids{iSel});
pr('  K = [%s]\n', sprintf('%+.4f ', K));

pr('\n[4] ANALISIS LINEAR DESAIN TERPILIH\n');
pr('  Kutub closed-loop:\n');
pr('            Re         Im     zeta      wn [rad/s]\n');
for i = 1:4
    pr('    %+9.4f %+9.4f %8.3f %10.4f\n', real(pcl(i)), imag(pcl(i)), zeta(i), wn(i));
end
pr('  Norma gain ||K||_2 = %.3f\n', norm(K));
pr('  zeta minimum = %.3f (pada wn = %.3f rad/s)\n', min(zeta), wn(find(zeta==min(zeta),1)));
pr('  Closed-loop stabil untuk gain aktuator k in [%.3f, Inf]\n', kMin);
pr('  Margin gain ke arah penurunan = %.2f x (%.2f dB); margin fase = %.1f deg pada %.1f rad/s\n', ...
   GMdown, 20*log10(GMdown), Pm, Wcp);
pr('  Daerah catch kasar: %.3f rad.rad/s (%.1f%% titik)\n', areaC(iSel), 100*fracC(iSel));

pr('\n=================================================================\n');
pr(' RINGKASAN\n');
pr('=================================================================\n');
pr(' Desain terpilih : %s\n', ids{iSel});
pr(' K [duty per (m,rad,m/s,rad/s)] : [%s]\n', sprintf('%+.4f ', K));
pr(' Kutub real terjauh           : %+.4f 1/s\n', max(real(pcl)));
pr(' Rentang gain stabil         : k in [%.3f, Inf]\n', kMin);
fclose(fid);

save(fullfile(outDir,'desain_lqr.mat'),'P','Hs','A','B','K','pcl','ids','grid', ...
     'Kc','maxRe','normK','areaC','fracC','iSel','Pm','Wcp','GMdown','kMin');

S = struct();
S.parameter = 'parameter_plant.m';
S.K = K;
S.poles_cl_re = real(pcl);
S.poles_cl_im = imag(pcl);
S.normK = norm(K);
S.kMin = kMin;
S.gain_margin_down = GMdown;
S.phase_margin_deg = Pm;
S.wcp = Wcp;
S.catch_area_coarse = areaC(iSel);
S.catch_frac_coarse = fracC(iSel);
S.candidates = struct('id',ids,'grid',num2cell(grid,2)','K',num2cell(Kc,2)', ...
                     'maxRe',num2cell(maxRe)','normK',num2cell(normK)', ...
                     'area',num2cell(areaC)');
fidj = fopen(fullfile(outDir,'desain_lqr.json'),'w');
fprintf(fidj,'%s',jsonencode(S,'PrettyPrint',true));
fclose(fidj);

fprintf('desain_lqr: selesai. K = [%s]\n', sprintf('%+.4f ',K));
fprintf('  kutub real terjauh %+.4f, margin gain turun %.2f x, margin fase %.1f deg\n', ...
        max(real(pcl)), GMdown, Pm);
fprintf('  berkas: %s\n', outDir);
