%SAPUAN_CATCH Area catch kontroler LQR dan verifikasi syarat handover.
%
%   Memakai desain A21 dari desain_lqr.m dan parameter_plant.m.
%   Menghasilkan:
%     [1] sapuan halus daerah catch + batas per sudut
%     [2] persentase titik tertangkap di dalam kotak handover (5%, 1%, 0,5%)
%         untuk semua arah dan hanya arah naik
%     [3] toleransi state cart di titik handover + kotak simetris terbesar
%     [4] sensitivitas (FF, gain, Ts, batas rel)
%
%   Keluaran: Matlab/hasil/sapuan_catch.mat, .txt, .json
%   Jalankan:  sapuan_catch   (setelah desain_lqr)

clear; close all; clc;

here   = fileparts(mfilename('fullpath'));
if isempty(here), here = pwd; end
root   = fileparts(here);          % folder Matlab
addpath(root);
addpath(fullfile(root,'bersama'), fullfile(root,'lqr'), ...
        fullfile(root,'swingup'), fullfile(root,'estimator'));
outDir = fullfile(here,'hasil');
if ~exist(outDir,'dir'), mkdir(outDir); end

P = parameter_plant();
H = syarat_handover();
Ts = 2e-3; nsub = 2;

fLqr = fullfile(outDir,'desain_lqr.mat');
if exist(fLqr,'file')
    S = load(fLqr);
    K = S.K;
else
    [A,B] = lin_model(P);
    Q = diag([1/0.12^2, 1/0.20^2, 1/0.50^2, 1/3.00^2]);
    K = lqr(A,B,Q,1);
end
Estar = 2*P.mgl;

opt0 = struct('Ts',Ts,'nsub',nsub,'tEnd',6.0,'tHold',0.8,'xLim',H.xLim);

% ------------------------------------------------------ [1] sapuan halus
dphi = 1/64; dwd = 0.04;
phiF = 0:dphi:1.0;
wdF  = -6:dwd:6;
[PH,WD] = meshgrid(phiF,wdF);
Z0 = [zeros(1,numel(PH)); PH(:).'; zeros(1,numel(PH)); WD(:).'];
Rf = catch_area(K,P,Z0,opt0);
areaF = sum(Rf.ok)*dphi*dwd;
fracF = Rf.frac;

% Batas per sudut: rentang phidot yang tertangkap pada tiap sudut.
phAll = PH(:).';
phiT = 0:0.0625:1.0;
bMin = nan(size(phiT)); bMax = nan(size(phiT)); bN = zeros(size(phiT));
for i = 1:numel(phiT)
    idx = abs(phAll - phiT(i)) < 1e-9;
    okRow = Rf.ok(idx);
    wRow  = WD(:).';
    wRow  = wRow(idx);
    bN(i) = sum(okRow);
    if any(okRow)
        bMin(i) = min(wRow(okRow));
        bMax(i) = max(wRow(okRow));
    end
end
if any(isfinite(bMin)), maxAngle = max(phiT(isfinite(bMin))); else, maxAngle = NaN; end

% -------------------------------------------------- [2] kotak handover
% Titik di dalam kotak |phi| <= 30 deg dan |dE|/E* <= eps, cart di tengah.
epsList = [0.05 0.01 0.005];
box = struct('eps',{},'dir',{},'frac',{},'n',{});
for e = 1:numel(epsList)
    eps = epsList(e);
    phB = linspace(0,H.phiThr,13);
    dEB = linspace(0,eps*Estar,7);
    [PB,DB] = meshgrid(phB,dEB);
    phv = PB(:).'; dEv = DB(:).';
    w2 = 2*(Estar - dEv - P.mgl*(cos(phv)+1))/P.Jp;
    wv = sqrt(max(w2,0));
    for arahUp = [0 1]    % 0 = semua arah, 1 = hanya arah naik (phi*w <= 0)
        if arahUp
            phUse = phv; wUse = -wv;
        else
            phUse = [phv, phv]; wUse = [wv, -wv];
        end
        Zb = [zeros(1,numel(phUse)); phUse; zeros(1,numel(phUse)); wUse];
        Rb = catch_area(K,P,Zb,opt0);
        box(end+1) = struct('eps',eps,'dir',arahUp,'frac',Rb.frac,'n',numel(phUse)); %#ok<SAGROW>
    end
end

% ------------------------------------------- [3] toleransi state cart
% Empat keadaan pendulum wakil di dalam kotak 1% arah naik.
phRep  = [0.10 0.20 0.30 0.15];
dERep  = [0.003 0.004 0.005 0.006];
xo = linspace(-0.060,0.060,13);
vo = linspace(-0.200,0.200,11);
[XO,VO] = meshgrid(xo,vo);
fracCart = zeros(2,1); boxX = zeros(2,1); boxV = zeros(2,1);
xLimList = [H.xLim 0.120];
for q = 1:numel(xLimList)
    optC = opt0; optC.xLim = xLimList(q);
    pass = true(size(XO));
    for r = 1:numel(phRep)
        w2 = 2*(Estar - dERep(r)*Estar - P.mgl*(cos(phRep(r))+1))/P.Jp;
        w  = -sqrt(max(w2,0));
        Zc = [XO(:).'; phRep(r)*ones(1,numel(XO)); VO(:).'; w*ones(1,numel(XO))];
        Rc = catch_area(K,P,Zc,optC);
        pass = pass & reshape(Rc.ok,size(XO));
    end
    fracCart(q) = mean(pass(:));
    for a = xo(xo>=0)
        for b = vo(vo>=0)
            sel = abs(XO) <= a + 1e-12 & abs(VO) <= b + 1e-12;
            if all(pass(sel)) && a*b > boxX(q)*boxV(q) + 1e-12
                boxX(q) = a; boxV(q) = b;
            end
        end
    end
end

% ------------------------------------------------------- [4] sensitivitas
sens = struct('nama',{},'area',{},'frac',{});
cases = {'nominal', struct(); ...
         'tanpa feedforward', struct('ff',false); ...
         'gain LQR 0.9x', struct('Kscale',0.9); ...
         'gain LQR 1.1x', struct('Kscale',1.1); ...
         'Ts 4 ms', struct('Ts',4e-3); ...
         'batas rel 0.120 m', struct('xLim',0.120)};
for c = 1:size(cases,1)
    o = opt0;
    Kc = K;
    nm = cases{c,1};
    mods = cases{c,2};
    fn = fieldnames(mods);
    for i = 1:numel(fn)
        if strcmp(fn{i},'Kscale'), Kc = K*mods.Kscale; else, o.(fn{i}) = mods.(fn{i}); end
    end
    if o.Ts ~= opt0.Ts, o.nsub = 2; end
    Zc = [zeros(1,numel(PH)); PH(:).'; zeros(1,numel(PH)); WD(:).'];
    Rc = catch_area(Kc,P,Zc,o);
    sens(end+1) = struct('nama',nm,'area',sum(Rc.ok)*dphi*dwd,'frac',Rc.frac); %#ok<SAGROW>
end

% --------------------------------------------------------------- ringkasan
fid = fopen(fullfile(outDir,'sapuan_catch.txt'),'w');
pr = @(varargin) fprintf(fid,varargin{:});
pr('=================================================================\n');
pr(' AREA CATCH KONTROLER BALANCE LQR\n');
pr('=================================================================\n');
pr(' Desain LQR : A21, K = [%s]\n', sprintf('%+.3f ',K));
pr(' Parameter  : parameter_plant.m (old-v1, sama dengan firmware)\n');
pr(' Waktu      : %s\n', char(datetime('now','Format','yyyy-MM-dd HH:mm:ss')));
pr(' Kriteria   : |x| <= %.3f m, |phi| < %.3f rad akhir, |phidot| < %.2f rad/s,\n', ...
   H.xLim, 0.017, 0.10);
pr('              |x| akhir <= 0.050 m, |xdot| <= 0.05 m/s, tenang %.1f s terakhir\n', 0.8);
pr(' Satuan     : dE = E* - Ep [J], E* = 2*mgl = %.5f J\n', Estar);
pr('=================================================================\n\n');

pr('[1] SAPUAN HALUS: %d kondisi awal (|phi| 0..1 rad, phidot -6..6 rad/s)\n', numel(PH));
pr('  ok = %.1f%%, luas daerah catch = %.3f rad.rad/s\n', 100*fracF, areaF);
pr('  Sudut terjauh yang masih tertangkap: %.3f rad (%.1f deg)\n\n', maxAngle, maxAngle*180/pi);

pr('[2] BATAS DAERAH CATCH PER SUDUT\n');
pr('     phi   wd_min   wd_max        n\n');
for i = 1:numel(phiT)
    pr('  %7.3f %8.2f %8.2f %8d\n', phiT(i), bMin(i), bMax(i), bN(i));
end
pr('\n');

pr('[3] TITIK TERTANGKAP DI DALAM KOTAK HANDOVER (|phi| <= 30 deg)\n');
pr('    |dE|/E*    arah         n   tertangkap\n');
for i = 1:numel(box)
    if box(i).dir, arah = 'naik'; else, arah = 'semua'; end
    pr('  %8.1f%%   %-6s %7d   %6.1f%%\n', 100*box(i).eps, arah, box(i).n, 100*box(i).frac);
end
pr('\n');

pr('[4] TOLERANSI STATE CART DI TITIK HANDOVER\n');
pr('  Grid x0 13 titik, xdot0 11 titik; 4 keadaan pendulum wakil di kotak 1%%\n');
for q = 1:numel(xLimList)
    pr('  Batas rel %.3f m: lolos %5.1f%%, kotak simetris |x| <= %.3f m, |xdot| <= %.3f m/s\n', ...
       xLimList(q), 100*fracCart(q), boxX(q), boxV(q));
end
pr('\n');

pr('[5] SENSITIVITAS\n');
pr('  kasus                        luas     frac%%\n');
for i = 1:numel(sens)
    pr('  %-26s %8.3f %8.1f\n', sens(i).nama, sens(i).area, 100*sens(i).frac);
end
fclose(fid);

% ------------------------------------------------------------- gambar
figDir = fullfile(outDir,'fig');
if ~exist(figDir,'dir'), mkdir(figDir); end
okM = reshape(Rf.ok,size(PH));
% Daerah catch simetris: (phi, wd) tertangkap ekuivalen dengan (-phi, -wd),
% jadi hasil sapuan phi >= 0 dicerminkan agar gambar mewakili seluruh bidang.
PA = [PH(okM),  -PH(okM)];
WA = [WD(okM),  -WD(okM)];
PN = [PH(~okM), -PH(~okM)];
WN = [WD(~okM), -WD(~okM)];
f = figure('Visible','off','Position',[100 100 820 460]);
plot(PN, WN, '.', 'Color', [0.85 0.85 0.85], 'MarkerSize', 3); hold on;
plot(PA, WA, '.', 'Color', [0.15 0.45 0.85], 'MarkerSize', 4);
xline(H.phiThr, 'k--', '30\circ'); xline(-H.phiThr, 'k--');
yline(0, 'k:');
xlabel('\phi [rad]'); ylabel('phidot [rad/s]');
title('Daerah catch LQR A21 (biru = tertangkap, abu-abu = gagal)');
grid on; axis([-1 1 -6 6]);
print(f,'-dpng','-r120',fullfile(figDir,'fig_catch.png')); close(f);

save(fullfile(outDir,'sapuan_catch.mat'),'K','P','H','phiF','wdF','Rf','areaF', ...
     'fracF','phiT','bMin','bMax','bN','maxAngle','box','fracCart','boxX','boxV','sens');

J = struct();
J.K = K; J.area = areaF; J.frac = fracF; J.maxAngle_rad = maxAngle;
J.phi = phiT; J.wd_min = bMin; J.wd_max = bMax;
J.box = box; J.fracCart = fracCart; J.boxX = boxX; J.boxV = boxV;
J.sens = sens;
fidj = fopen(fullfile(outDir,'sapuan_catch.json'),'w');
fprintf(fidj,'%s',jsonencode(J,'PrettyPrint',true));
fclose(fidj);

fprintf('sapuan_catch: selesai. luas %.3f rad.rad/s (%.1f%%), sudut maks %.1f deg\n', ...
        areaF, 100*fracF, maxAngle*180/pi);
for q = 1:numel(xLimList)
    fprintf('  batas rel %.3f m: kotak cart |x| <= %.3f m, |xdot| <= %.3f m/s\n', ...
            xLimList(q), boxX(q), boxV(q));
end
