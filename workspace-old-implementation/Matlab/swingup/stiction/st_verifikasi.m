%% ST_VERIFIKASI
% Verifikasi plant varian dengan gesek statik (stiction) sebelum dipakai
% pada simulasi kaskade. Enam pemeriksaan:
%
%   V1 identitas  : dengan Fk = Fs = 0, st_deriv sama dengan sw_deriv
%   V2 diam       : |F| < Fs -> cart tidak bergerak sama sekali (5 s)
%   V3 ambang     : duty breakaway tanpa feedforward = Fs/ku
%   V4 ambang FF  : duty breakaway dengan feedforward tanda = (Fs-Fk)/ku
%   V5 energi     : selama lengket dEp/dt hanya rugi poros (kerja cart nol)
%   V6 jarak jauh : pada |xdot| >> vs plant varian sama dengan model nominal
%
% Keluaran: hasil/verifikasi_stiction.mat, hasil/ringkasan_verifikasi_stiction.txt,
%           hasil/angka_verifikasi_stiction.json
%
% Jalankan dari folder Matlab/swingup/stiction:  matlab -batch "st_verifikasi"

clear; close all; clc;
here = fileparts(mfilename('fullpath'));
if isempty(here), here = pwd; end
addpath(here);
up = fileparts(here);  addpath(up);
outDir = fullfile(here,'hasil');
if ~exist(outDir,'dir'), mkdir(outDir); end

diaryFile = fullfile(outDir,'ringkasan_verifikasi_stiction.txt');
if exist(diaryFile,'file'), delete(diaryFile); end
diary(diaryFile); diary on;

[P,cfg,G,V] = st_params();
rng(1);

fprintf('=================================================================\n');
fprintf(' VERIFIKASI PLANT VARIAN DENGAN GESEK STATIK\n');
fprintf('=================================================================\n');
fprintf(' Waktu : %s\n', char(datetime('now','Format','yyyy-MM-dd HH:mm:ss')));
fprintf(' Fs    : %.4f N -> u0 = Fs/ku = %.4f duty\n', V.Fs, V.u0);
fprintf(' Fk    : %.4f N -> Fk/ku = %.4f duty\n', P.Fk, P.Fk/P.ku);
fprintf(' Ambang breakaway dengan feedforward: (Fs-Fk)/ku = %.4f duty\n', V.uBreakFF);
fprintf(' Model cabang lepas: %s; vStick = %.1e m/s\n', V.slip, V.vStick);
fprintf('-----------------------------------------------------------------\n');

T = cell(0,4);   % {kode, yang diperiksa, hasil, angka}

%% V1. IDENTITAS MODEL SAAT GESEK DINONAKTIFKAN
n = 2001;
zr = [ -0.05 + 0.10*rand(1,n);                      % x
       -pi + 2*pi*rand(1,n);                        % phi
       -0.6 + 1.2*rand(1,n);                        % xdot
       -4 + 8*rand(1,n) ];                          % phidot
ur = -1 + 2*rand(1,n);
P0 = P;  P0.Fk = 0;  P0.Fs = 0;
dA = st_deriv(zr,ur,P0,false(1,n));
dB = sw_deriv(zr,ur,P0);
e1 = max(abs(dA(:) - dB(:)));
fprintf('[V1] identitas dengan Fk = Fs = 0 : galat maks %.2e\n', e1);
T(end+1,:) = {'V1','st_deriv = sw_deriv bila gesek dinonaktifkan (2001 keadaan acak)', ...
    pass(e1 < 1e-12), sprintf('galat maks %.2e',e1)};

%% V2. DIAM MUTLAK BILA GAYA DI BAWAH Fs
fprintf('\n[V2] cart harus diam bila |F| < Fs\n');
fprintf('  %6s %9s %9s %11s %8s %9s\n','u','F [N]','|F|/Fs','max|x| [m]','break','max|Freq|');
uList = [0.20 0.40 0.60];
xmax = zeros(size(uList));  nbk = zeros(size(uList));  fmax = zeros(size(uList));
for i = 1:numel(uList)
    z = [0; -pi; 0; 0];
    nT = round(5/cfg.Ts);  xm = 0; nb = 0; fm = 0;
    for k = 1:nT
        [z,d] = st_advance(z,uList(i),P,cfg.nsub,cfg.Ts/cfg.nsub);
        xm = max(xm,abs(z(1)));  nb = nb + d.nBreak;  fm = max(fm,d.FreqMax);
    end
    xmax(i) = xm;  nbk(i) = nb;  fmax(i) = fm;
    fprintf('  %6.2f %9.3f %9.3f %11.3e %8d %9.3f\n', uList(i), ...
        P.ku*uList(i), abs(P.ku*uList(i))/V.Fs, xm, nb, fm);
end
e2 = max(xmax);
fprintf('  Geser maksimum cart: %.3e m (harus 0); breakaway: %d\n', e2, sum(nbk));
T(end+1,:) = {'V2','|F| < Fs: cart tidak bergerak (3 duty, 5 s)', ...
    pass(e2 == 0 && sum(nbk) == 0), sprintf('max|x| = %.1e m',e2)};

%% V3/V4. AMBANG BREAKAWAY
fprintf('\n[V3/V4] ambang breakaway (pulsa tetap 50 ms dari keadaan diam)\n');
cTab = [0.20 0.25 0.30 0.35 0.60 0.65 0.70 0.75];
xNo = zeros(size(cTab));  xFF = zeros(size(cTab));
for i = 1:numel(cTab)
    xNo(i) = cart_geser(cTab(i),false,P,cfg);
    xFF(i) = cart_geser(cTab(i),true ,P,cfg);
end
fprintf('  %8s %14s %14s\n','u_su','|x| 50 ms noFF','|x| 50 ms FF');
for i = 1:numel(cTab)
    fprintf('  %8.2f %14.3f %14.3f\n', cTab(i), 1e3*xNo(i), 1e3*xFF(i));
end
u3 = ambang(false,P,cfg);   u4 = ambang(true,P,cfg);
fprintf('  V3 ambang terukur tanpa FF : %.4f duty (teori Fs/ku = %.4f)\n', u3, V.u0);
fprintf('  V4 ambang terukur dengan FF: %.4f duty (teori (Fs-Fk)/ku = %.4f)\n', u4, V.uBreakFF);
e3 = abs(u3 - V.u0);  e4 = abs(u4 - V.uBreakFF);
T(end+1,:) = {'V3','ambang breakaway tanpa feedforward = Fs/ku', ...
    pass(e3 < 0.01), sprintf('%.4f vs %.4f duty',u3,V.u0)};
T(end+1,:) = {'V4','ambang breakaway dengan FF tanda = (Fs-Fk)/ku', ...
    pass(e4 < 0.01), sprintf('%.4f vs %.4f duty',u4,V.uBreakFF)};

%% V5. NERACA ENERGI SELAMA LENGKET
fprintf('\n[V5] selama lengket kerja cart nol: dEp/dt = -Bth*w^2 - Tk*w*tanh(w/ws)\n');
h  = 1e-5;  Ttot = 0.05;  u5 = 0.30;
n5 = round(Ttot/h);
z  = [0; -pi+0.5; 0; 0];
wt = zeros(1,n5+1);  tt = (0:n5)*h;  wt(1) = 0;
nStuck = 0;
for k = 1:n5
    [z,d] = st_advance(z,u5,P,1,h);
    wt(k+1) = z(4);  nStuck = nStuck + d.nStuck;
end
Ep = @(phi,w) 0.5*P.Jp*w.^2 + P.mgl*(cos(phi)+1);
dEp  = Ep(z(2),z(4)) - Ep(-pi+0.5,0);
Wpor = trapz(tt, -P.Bth*wt.^2 - P.Tk*wt.*tanh(wt/P.ws));
e5   = abs(dEp - Wpor)/max(abs(dEp),eps);
fprintf('  lengket pada %d/%d langkah; dEp = %.6e J, W_poros = %.6e J\n', ...
    nStuck, n5, dEp, Wpor);
fprintf('  galat relatif %.2e; geser cart %.3e m\n', e5, abs(z(1)));
T(end+1,:) = {'V5','lengket: dEp/dt = -Bth*w^2 - Tk*w*tanh(w/ws)', ...
    pass(e5 < 1e-3 && nStuck == n5 && abs(z(1)) == 0), ...
    sprintf('galat rel. %.1e',e5)};

%% V6. JAUH DARI TITIK LENGKET: HARUS SAMA DENGAN MODEL NOMINAL
m = 2001;
zr = [ -0.05 + 0.10*rand(1,m);
       -pi + 2*pi*rand(1,m);
       (0.2 + 0.6*rand(1,m)).*sign(randn(1,m));
       -4 + 8*rand(1,m) ];
ur = -1 + 2*rand(1,m);
dap = st_deriv(zr,ur,P,false(1,m));
dnm = sw_deriv(zr,ur,P);
e6  = max(abs(dap(:) - dnm(:)));
fprintf('\n[V6] pada |xdot| >= 0,2 m/s (10*vs): galat maks terhadap model nominal %.2e\n', e6);
T(end+1,:) = {'V6','|xdot| >= 10*vs: plant varian = model nominal', ...
    pass(e6 < 1e-12), sprintf('galat maks %.2e',e6)};

%% RINGKASAN
fprintf('\n=================================================================\n');
fprintf(' RINGKASAN VERIFIKASI (%d/%d lulus)\n', ...
    sum(cellfun(@(c) strcmp(c,'lulus'), T(:,3))), size(T,1));
fprintf('=================================================================\n');
for i = 1:size(T,1)
    fprintf('  %-4s %-58s %-7s %s\n', T{i,1}, T{i,2}, T{i,3}, T{i,4});
end

%% SIMPAN
Vs = struct();
Vs.tanggal = char(datetime('now','Format','yyyy-MM-dd HH:mm:ss'));
Vs.P = P; Vs.cfg = cfg; Vs.G = G; Vs.V = V;
Vs.T = T;  Vs.nPass = sum(cellfun(@(c) strcmp(c,'lulus'), T(:,3)));
Vs.e1 = e1; Vs.e2 = e2; Vs.e3 = e3; Vs.e4 = e4; Vs.e5 = e5; Vs.e6 = e6;
Vs.u3 = u3; Vs.u4 = u4; Vs.u0 = V.u0; Vs.uBreakFF = V.uBreakFF;
Vs.uList = uList; Vs.xmax = xmax; Vs.fmax = fmax;
Vs.cTab = cTab; Vs.xNo = xNo; Vs.xFF = xFF;
Vs.v2 = struct('u',uList,'xmax',xmax,'nBreak',nbk,'FreqMax',fmax);
save(fullfile(outDir,'verifikasi_stiction.mat'),'Vs');

J = struct('nPass',Vs.nPass,'nTest',size(T,1),'Fs',V.Fs,'Fk',P.Fk, ...
    'u0',V.u0,'uBreakFF',V.uBreakFF,'u3',u3,'u4',u4, ...
    'e1',e1,'e2',e2,'e3',e3,'e4',e4,'e5',e5,'e6',e6, ...
    'cTab',cTab,'xNo',xNo,'xFF',xFF,'kode',{T(:,1).'},'hasil',{T(:,3).'});
fid = fopen(fullfile(outDir,'angka_verifikasi_stiction.json'),'w');
fprintf(fid,'%s',jsonencode(J));  fclose(fid);

fprintf('\nBerkas: %s\n', outDir);
diary off;

%% =====================================================================
function s = pass(tf)
if tf, s = 'lulus'; else, s = 'GAGAL'; end
end

%% ---------------------------------------------------------------------
function x = cart_geser(usu,useFF,P,cfg)
%CART_GESER Geser cart 50 ms dari keadaan diam pada duty tertentu.
%   useFF = true -> duty plant = u_su + (Fk/ku)*tanh(20*u_su), yaitu
%   feedforward tanda sinyal kendali yang dipakai kontroler.
if useFF
    u = usu + (P.Fk/P.ku)*tanh(20*usu);
else
    u = usu;
end
z = [0; -pi; 0; 0];
nT = round(0.05/cfg.Ts);
for k = 1:nT
    z = st_advance(z,u,P,cfg.nsub,cfg.Ts/cfg.nsub);
end
x = abs(z(1));
end

%% ---------------------------------------------------------------------
function uThr = ambang(useFF,P,cfg)
%AMBANG Ambang breakaway dengan bisection pada duty perintah.
lo = 0;  hi = 1;
for it = 1:40
    mid = 0.5*(lo + hi);
    if cart_geser(mid,useFF,P,cfg) > 1e-3
        hi = mid;
    else
        lo = mid;
    end
end
uThr = 0.5*(lo + hi);
end
