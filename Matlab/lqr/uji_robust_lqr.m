%UJI_ROBUST_LQR Analisis robustness desain LQR terhadap ketidakpastian parameter.
%
%   Gain LQR dan feedforward dibekukan pada nilai nominal (seperti di firmware),
%   sedangkan plant diubah menurut ketidakpastian hasil identifikasi:
%     ku 5%, beq 10%, Fk 10%, Fs 10%, Jp 2%, Bth 15%, Tk 15%, m 2%, Mp 2%, l 1%
%   (batas kepercayaan yang dipakai pada protokol identifikasi).
%
%   Untuk setiap sampel dihitung:
%     [1] stabilitas linear closed-loop (kutub A - B*K pada plant tersampel)
%     [2] persentase titik di dalam kotak handover (1%, 30 deg, arah naik)
%         yang masih tertangkap
%     [3] ekskursi cart dan saturasi duty
%
%   Skala ketidakpastian 1x (batas CI) dan 2x (dua kali batas) dijalankan.
%
%   Keluaran: lqr/hasil/uji_robust_lqr.mat, .txt, .json
%   Jalankan: cd lqr; uji_robust_lqr

clear; close all; clc;

here   = fileparts(mfilename('fullpath'));
if isempty(here), here = pwd; end
root   = fileparts(here);
addpath(root);
addpath(fullfile(root,'bersama'), fullfile(root,'lqr'), ...
        fullfile(root,'swingup'), fullfile(root,'estimator'));
outDir = fullfile(here,'hasil');
if ~exist(outDir,'dir'), mkdir(outDir); end

S = load(fullfile(outDir,'desain_lqr.mat'));
K = S.K;
P = parameter_plant();
H = syarat_handover();
Estar = P.E_upright;
Ts = 2e-3;

% Ketidakpastian relatif 1 sigma / batas CI per parameter.
unc = struct('ku',0.05, 'beq',0.10, 'Fk',0.10, 'Fs',0.10, 'Jp',0.02, ...
             'Bth',0.15, 'Tk',0.15, 'm',0.02, 'Mp',0.02, 'l',0.01);
nm = fieldnames(unc);

rng(20261208,'twister');

% Titik uji di dalam kotak handover: |phi| <= 30 deg, |dE|/E* <= 1%, arah naik.
ph = linspace(0,H.phiThr,13);
dE = linspace(0,0.010*Estar,7);
[PH,DE] = meshgrid(ph,dE);
phv = PH(:).'; dEv = DE(:).';
w2  = 2*(Estar - dEv - P.mgl*(cos(phv)+1))/P.Jp;
Zbox = [zeros(1,numel(phv)); phv; zeros(1,numel(phv)); -sqrt(max(w2,0))];

opt = struct('Ts',Ts,'nsub',2,'tEnd',6.0,'tHold',0.8,'xLim',H.xLim,'ffP',P);

skala = [1.0 2.0];
nSamp = 150;
hasil = struct('skala',{},'stable',{},'fracBox',{},'maxX',{},'uSat',{},'worst',{});

for s = 1:numel(skala)
    st  = false(1,nSamp);
    fr  = zeros(1,nSamp);
    mx  = zeros(1,nSamp);
    us  = zeros(1,nSamp);
    Ps  = cell(1,nSamp);
    for i = 1:nSamp
        args = {};
        for k = 1:numel(nm)
            f = 1 + skala(s)*unc.(nm{k})*(2*rand-1);
            args(end+1:end+2) = {nm{k}, P.(nm{k})*f};
        end
        Pi = parameter_plant(args{:});
        Ps{i} = Pi;
        [Ai,Bi] = lin_model(Pi);
        st(i) = max(real(eig(Ai - Bi*K))) < 0;
        Ri = catch_area(K,Pi,Zbox,opt);
        fr(i) = Ri.frac;
        mx(i) = max(Ri.maxX);
        us(i) = max(Ri.uAbsMax);
    end
    [~,iw] = min(fr);
    hasil(s) = struct('skala',skala(s),'stable',st,'fracBox',fr, ...
                      'maxX',mx,'uSat',us,'worst',Ps{iw});
end

% ------------------------------------------------------------- ringkasan
fid = fopen(fullfile(outDir,'uji_robust_lqr.txt'),'w');
pr = @(varargin) fprintf(fid,varargin{:});
pr('=================================================================\n');
pr(' ROBUSTNESS DESAIN LQR TERHADAP KETIDAKPASTIAN PARAMETER\n');
pr('=================================================================\n');
pr(' Waktu      : %s\n', char(datetime('now','Format','yyyy-MM-dd HH:mm:ss')));
pr(' K (beku)   : [%s]\n', sprintf('%+.4f ',K));
pr(' Sampel     : %d per skala; sebaran uniform pada batas di bawah\n', nSamp);
pr(' Ketidakpastian (1x): ');
for k = 1:numel(nm), pr('%s %.0f%%  ', nm{k}, 100*unc.(nm{k})); end
pr('\n');
pr(' Kotak uji  : |phi| <= 30 deg, |dE|/E* <= 1%%, arah naik (%d titik)\n', ...
   numel(phv));
pr('=================================================================\n\n');

for s = 1:numel(skala)
    h = hasil(s);
    pr('[SKALA %.0fx]\n', h.skala);
    pr('  Stabilitas linear closed-loop : %d/%d sampel stabil\n', sum(h.stable), nSamp);
    pr('  Titik kotak tertangkap        : min %.1f%%, median %.1f%%, max %.1f%%\n', ...
       100*min(h.fracBox), 100*median(h.fracBox), 100*max(h.fracBox));
    pr('  Sampel dengan >= 90%% titik    : %d/%d\n', sum(h.fracBox >= 0.90), nSamp);
    pr('  Sampel dengan 100%% titik      : %d/%d\n', sum(h.fracBox >= 0.999), nSamp);
    pr('  Ekskursi cart maks            : %.1f mm (batas %.0f mm)\n', ...
       1000*max(h.maxX), 1000*H.xLim);
    pr('  Duty maksimum                 : %.2f\n\n', max(h.uSat));
end

pr('=================================================================\n');
pr(' RINGKASAN\n');
pr('=================================================================\n');
h1 = hasil(1);
pr(' Kesimpulan 1x: %d/%d stabil, kotak handover min %.1f%% (median %.1f%%)\n', ...
   sum(h1.stable), nSamp, 100*min(h1.fracBox), 100*median(h1.fracBox));
h2 = hasil(2);
pr(' Kesimpulan 2x: %d/%d stabil, kotak handover min %.1f%% (median %.1f%%)\n', ...
   sum(h2.stable), nSamp, 100*min(h2.fracBox), 100*median(h2.fracBox));
fclose(fid);

save(fullfile(outDir,'uji_robust_lqr.mat'),'K','P','H','unc','skala','nSamp', ...
     'hasil','phv','dEv','Zbox');

J = struct('K',K,'unc',unc,'skala',skala,'nSamp',nSamp);
for s = 1:numel(skala)
    J.stable_frac(s) = mean(hasil(s).stable);
    J.frac_min(s)    = min(hasil(s).fracBox);
    J.frac_median(s) = median(hasil(s).fracBox);
    J.frac_p10(s)    = lokal_p10(hasil(s).fracBox);
    J.frac_ge90(s)   = mean(hasil(s).fracBox >= 0.90);
end
fidj = fopen(fullfile(outDir,'uji_robust_lqr.json'),'w');
fprintf(fidj,'%s',jsonencode(J,'PrettyPrint',true));
fclose(fidj);

fprintf('uji_robust_lqr: selesai.\n');
for s = 1:numel(skala)
    fprintf('  %.0fx: stabil %d/%d, kotak min %.1f%%, median %.1f%%\n', ...
            skala(s), sum(hasil(s).stable), nSamp, ...
            100*min(hasil(s).fracBox), 100*median(hasil(s).fracBox));
end

% -------------------------------------------------------------------------
function v = lokal_p10(x)
%Lokal_p10 Persentil ke-10 tanpa toolbox statistik.
xs = sort(x(:));
n  = numel(xs);
pos = 1 + 0.10*(n-1);
lo  = floor(pos); hi = ceil(pos);
v   = xs(lo) + (pos-lo)*(xs(hi)-xs(lo));
end
