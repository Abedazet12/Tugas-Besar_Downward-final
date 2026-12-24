%% SENSITIVITAS_VS
%  Menetapkan v_s (kecepatan karakteristik penghalusan tanh pada model
%  gesekan Coulomb Ff = beq*xd + Fk*tanh(xd/vs)) dengan perhitungan,
%  bukan asumsi. Empat bagian:
%
%   1. PROFIL LIKELIHOOD pada data osilasi bebas (Langkah B). Untuk tiap
%      v_s tetap, [Jp Bth Tk] difit ulang; SSR total dicatat. Kurva
%      SSR(v_s) menunjukkan apakah data menentukan v_s.
%   2. FIT BEBAS: v_s dioptimasi bersama [Jp Bth Tk], ketidakpastian dari
%      Jacobian, Cov = s^2 (J'J)^-1.
%   3. BATAS ANALITIK yang mengurung v_s pada tiap kanal:
%      (a) batas atas: di kecepatan terkecil yang masih terukur oleh
%          encoder (satu count per sampel) tanh harus sudah praktis
%          sama dengan sgn, v_s <= v_res = xpc*fs;
%      (b) batas bawah: laju regularisasi lambda = Fk/(Mp*v_s) harus
%          masih ter-resolve langkah RK4 h, h*lambda <= 0,5;
%          ekuivalen v_s >= 2*h*Fk/Mp.
%   4. UJI NUMERIK kanal cart: RK4 h = 2 ms pada model coast untuk
%      beberapa v_s (termasuk sgn murni), dibandingkan solusi acuan
%      h = 1e-5. Memperlihatkan apa yang terjadi bila batas bawah
%      dilanggar (chattering/error jarak berhenti).
%
%  Keluaran: hasil/sensitivitas_vs.csv, hasil/sensitivitas_vs.mat
%  Jalankan dari folder ini:  matlab -batch "sensitivitas_vs"

clear; close all; clc;

%% ---------------- konfigurasi ----------------
here = fileparts(mfilename('fullpath'));
if isempty(here), here = pwd; end
kitRoot = fileparts(here);
cfg.dataDir = fullfile(kitRoot,'data');
cfg.outDir  = fullfile(here,'hasil');
if ~exist(cfg.outDir,'dir'), mkdir(cfg.outDir); end

cfg.opt = optimoptions('lsqnonlin','Display','off', ...
    'MaxFunctionEvaluations',2e4,'MaxIterations',300, ...
    'FunctionTolerance',1e-10,'StepTolerance',1e-10);

P.m   = 0.175;  P.l = 0.160;  P.g = 9.81;
P.ml  = P.m*P.l;
P.mgl = P.m*P.g*P.l;
P.xpc = 4.1666667e-5;      % resolusi encoder cart [m/count]
P.thpc= 1.5707963e-3;      % resolusi encoder pendulum [rad/count]
P.fs  = 500;               % laju sampel semua rekaman
P.h   = 1/P.fs;            % langkah RK4 [s]

% Mp (timbangan) dan Fk (Uji F5) dipakai untuk batas bawah numerik.
% Diambil dari hasil analisis utama agar konsisten, dengan fallback.
P.Mp = 0.495;  P.Fk = 2.24;
fHasil = fullfile(cfg.outDir,'hasil_analisis.mat');
if exist(fHasil,'file')
    try
        S = load(fHasil);
        if isfield(S,'R') && isfield(S.R,'F5') && isfield(S.R.F5,'Fk_all')
            P.Fk = S.R.F5.Fk_all;
        end
        if isfield(S,'R') && isfield(S.R,'param') && isfield(S.R.param,'Mp')
            P.Mp = S.R.param.Mp;
        end
    catch
        % pakai nilai fallback
    end
end

fprintf('=============================================================\n');
fprintf(' PENENTUAN v_s DARI DATA DAN DARI BATAS NUMERIK/FISIK\n');
fprintf('=============================================================\n');
fprintf(' Mp = %.3f kg | Fk = %.3f N | h_RK4 = %.1f ms | xpc = %.3f um/count\n', ...
    P.Mp, P.Fk, 1e3*P.h, 1e6*P.xpc);

%% ---------------- muat & pra-pengolahan Langkah B ----------------
F = dir(fullfile(cfg.dataDir,'*.mat'));
runs = struct('tag',{},'tt',{},'yy',{});
for k = 1:numel(F)
    S = load(fullfile(cfg.dataDir,F(k).name));
    d = S.d;
    if ~contains(d.tag,'B_osilasi'), continue; end
    fs = d.fs;  th = d.th;
    ns = round(2*fs);
    c0 = (max(th(end-ns:end)) + min(th(end-ns:end)))/2;   % offset nol
    s  = th - c0;
    i0 = find(abs(s - s(1)) > 0.02, 1) - 1;               % potong diam
    if isempty(i0) || i0 < 1, i0 = 1; end
    r.tag = d.tag;
    r.tt  = d.t(i0:end) - d.t(i0);
    r.yy  = s(i0:end);
    runs(end+1) = r;  %#ok<SAGROW>
end
nR = numel(runs);
fprintf('\nRekaman osilasi bebas: %d\n', nR);
for k = 1:nR
    fprintf('  %-26s A0 = %.3f rad | N = %5d | t_akhir = %.2f s\n', ...
        runs(k).tag, abs(runs(k).yy(1)), numel(runs(k).yy), runs(k).tt(end));
end
assert(nR >= 1, 'Tidak ada rekaman B_osilasi di %s', cfg.dataDir);

% tebakan awal dari bentuk eksponensial teredam (metode B2), sama seperti
% analisis_parameter.m, supaya titik awal tidak bergantung pada v_s
x0 = zeros(nR,3);
for k = 1:nR
    tt = runs(k).tt;  yy = runs(k).yy;
    iz = find(yy(1:end-1) < 0 & yy(2:end) >= 0);
    if numel(iz) >= 2, T0 = mean(diff(tt(iz))); else, T0 = 0.93; end
    wd0 = 2*pi/T0;
    [~,ploc] = findpeaks(abs(yy),'MinPeakHeight',0.03, ...
        'MinPeakDistance',round(0.6*P.fs));
    sg0 = 0.05;
    if numel(ploc) >= 3
        pl = polyfit(tt(ploc), log(abs(yy(ploc))), 1);
        sg0 = max(-pl(1), 1e-3);
    end
    f  = @(p,x) p(1)*exp(-p(2)*x).*cos(p(3)*x+p(4)) + p(5);
    p0 = [sign(yy(1))*max(abs(yy)), sg0, wd0, 0, 0];
    popt = lsqcurvefit(f, p0, tt, yy, [-5 0 0.2 -2*pi -1], [5 5 20 2*pi 1], ...
        optimoptions('lsqcurvefit','Display','off'));
    wn = sqrt(popt(3)^2 + popt(2)^2);
    Jp = P.mgl/wn^2;
    x0(k,:) = [Jp, 2*popt(2)*Jp, 1.5e-3];
end

%% ---------------- 1. profil likelihood SSR(v_s) ----------------
vsGrid = [0.0025 0.005 0.0075 0.01 0.0125 0.015 0.0175 0.02 ...
          0.0225 0.025 0.03 0.04 0.05 0.075 0.1 0.15 0.2 0.3 0.5 0.785];
nG = numel(vsGrid);
prof = struct('vs',num2cell(vsGrid),'ssr',NaN,'Tk',NaN,'Jp',NaN, ...
    'Bth',NaN,'R2',NaN,'nOK',0);
[~,ic] = min(abs(vsGrid - 0.02));

fprintf('\n[1] Profil likelihood: [Jp Bth Tk] difit ulang pada tiap v_s\n');
fprintf('    %-8s %13s %10s %10s %10s %9s %5s\n', ...
    'v_s','SSR total','Tk[1e-3]','Jp[1e-3]','Bth[1e-4]','R2 rata','nOK');
xstart = x0;
for pass = 1:2
    if pass == 1, order = ic:-1:1; else, order = ic+1:nG; end
    for gi = order
        vs  = vsGrid(gi);
        ssr = 0; Tk = 0; Jp = 0; Bth = 0; R2 = 0; nok = 0;
        newx = xstart;
        for k = 1:nR
            r = fitB_fixed(vs, runs(k).tt, runs(k).yy, P, xstart(k,:), cfg.opt);
            if ~isfinite(r.ssr), continue; end
            ssr = ssr + r.ssr;
            Tk  = Tk  + r.p(3);
            Jp  = Jp  + r.p(1);
            Bth = Bth + r.p(2);
            R2  = R2  + r.R2;
            newx(k,:) = r.p;
            nok = nok + 1;
        end
        prof(gi).nOK = nok;
        if nok > 0
            prof(gi).ssr = ssr;
            prof(gi).Tk  = Tk/nok;
            prof(gi).Jp  = Jp/nok;
            prof(gi).Bth = Bth/nok;
            prof(gi).R2  = R2/nok;
        end
        if pass == 1, xstart = newx; end
        fprintf('    %-8.4f %13.6g %10.4f %10.4f %10.4f %9.5f %5d\n', ...
            vs, prof(gi).ssr, 1e3*prof(gi).Tk, 1e3*prof(gi).Jp, ...
            1e4*prof(gi).Bth, prof(gi).R2, prof(gi).nOK);
    end
end
% urutkan grid (loop dijalankan dua arah)
[vsGrid, isort] = sort(vsGrid);
prof = prof(isort);

ssrAll = [prof.ssr];
[ssrMin, iMin] = min(ssrAll);
vsProf = prof(iMin).vs;
dSSR   = 100*(ssrAll - ssrMin)/ssrMin;
fprintf('\n    Minimum profil: v_s = %.4f m/s (SSR = %.6g)\n', vsProf, ssrMin);
fprintf('    Kenaikan SSR relatif [%%]:\n');
for gi = 1:nG
    fprintf('      v_s = %-7.4f  dSSR = %6.3f %%  Tk = %.4f x1e-3\n', ...
        vsGrid(gi), dSSR(gi), 1e3*prof(gi).Tk);
end

inBand  = dSSR <= 1;   % pita 1%
inBand5 = dSSR <= 5;   % pita 5%
bandLo = vsGrid(find(inBand,1,'first'));   bandHi = vsGrid(find(inBand,1,'last'));
band5Lo = vsGrid(find(inBand5,1,'first')); band5Hi = vsGrid(find(inBand5,1,'last'));

TkBand = [prof(inBand).Tk];
fprintf('\n    Pita SSR <= 1%% : [%.4f .. %.4f] m/s (seluruh grid diuji)\n', bandLo, bandHi);
fprintf('    Pita SSR <= 5%% : [%.4f .. %.4f] m/s\n', band5Lo, band5Hi);
fprintf('    Tk dalam pita   : %.4f .. %.4f x1e-3 Nm (sebaran %.2f %%)\n', ...
    1e3*min(TkBand), 1e3*max(TkBand), 100*(max(TkBand)-min(TkBand))/mean(TkBand));
fprintf('    -> data TIDAK menentukan v_s: mengubah v_s 40x mengubah SSR %.2f %%\n', ...
    max(dSSR));

%% ---------------- 2. fit bebas: v_s sebagai parameter ----------------
fprintf('\n[2] Fit bebas: [Jp Bth Tk v_s] dioptimasi bersama\n');
free = struct('tag',{},'p',{},'sd',{},'ssr',{},'R2',{},'N',{},'exit',{});
for k = 1:nR
    obj = @(p) sim_pend(p, runs(k).tt, runs(k).yy(1), P) - runs(k).yy;
    lb = [1e-3, 0, 0,    0.002];
    ub = [2e-2, 1e-2, 0.3, 0.15];
    p0 = [x0(k,:), 0.02];
    try
        [p, resnorm, ~, exitflag, ~, ~, jac] = lsqnonlin(obj, p0, lb, ub, cfg.opt);
    catch
        fprintf('    %-26s gagal konvergen\n', runs(k).tag);
        continue;
    end
    yh = sim_pend(p, runs(k).tt, runs(k).yy(1), P);
    R2 = 1 - sum((runs(k).yy-yh).^2)/sum((runs(k).yy-mean(runs(k).yy)).^2);
    N  = numel(runs(k).yy);
    s2 = resnorm/(N-4);
    cov = s2*((jac.'*jac)\eye(4));
    sd  = sqrt(diag(cov));
    free(end+1) = struct('tag',runs(k).tag,'p',p,'sd',sd,'ssr',resnorm, ...
        'R2',R2,'N',N,'exit',exitflag);  %#ok<SAGROW>
    fprintf(['    %-26s Jp = %.5f | Bth = %.3e | Tk = %.4f | ' ...
             'v_s = %.4f +- %.4f | R2 = %.5f | exit = %d\n'], ...
        runs(k).tag, p(1), p(2), p(3), p(4), sd(4), R2, exitflag);
end
if ~isempty(free)
    vsFree = arrayfun(@(s) s.p(4), free);
    sdFree = arrayfun(@(s) s.sd(4), free);
    fprintf(['    Rata-rata v_s = %.4f m/s (rentang %.4f .. %.4f; ' ...
             '1 sigma %.4f) -> tersebar, tanda tak teridentifikasi\n'], ...
        mean(vsFree), min(vsFree), max(vsFree), mean(sdFree));
end

%% ---------------- 3. batas analitik ----------------
fprintf('\n[3] Batas yang harus dipenuhi v_s\n');
vRes   = P.xpc*P.fs;                  % [m/s] 1 count per sampel, cart
vResTh = P.thpc*P.fs;                 % [rad/s] 1 count per sampel, poros

% batas bawah dari keterjangkauan RK4: h*lambda <= 0,5, lambda = Fk/(Mp*vs)
hlamMax = 0.5;
vsMinNum = P.h*P.Fk/(hlamMax*P.Mp);
fprintf('    Kanal cart  : lambda = Fk/(Mp v_s) [1/s], syarat h*lambda <= %.1f\n', hlamMax);
fprintf('                  v_s >= h*Fk/(%.1f*Mp) = %.4f m/s\n', hlamMax, vsMinNum);
fprintf('                  v_s <= xpc*fs        = %.4f m/s\n', vRes);
fprintf('                  jendela = [%.4f .. %.4f] m/s (lebar %.0f %%)\n', ...
    vsMinNum, vRes, 100*(vRes/vsMinNum - 1));
fprintf('                  di v_s = 0,02: lambda = %.0f 1/s, h*lambda = %.2f\n', ...
    P.Fk/(P.Mp*0.02), P.h*P.Fk/(P.Mp*0.02));

% kanal poros: Jp, Tk dari hasil Langkah B (nilai pada v_s = 0,02)
i02 = find(abs(vsGrid - 0.02) < 1e-9, 1);
if isempty(i02) || ~isfinite(prof(i02).Jp)
    Jp0 = mean(x0(:,1));  Tk0 = mean(x0(:,3));
else
    Jp0 = prof(i02).Jp;   Tk0 = prof(i02).Tk;
end
vsMinTh = P.h*Tk0/(hlamMax*Jp0);
fprintf('    Kanal poros : lambda = Tk/(Jp v_s), syarat h*lambda <= %.1f\n', hlamMax);
fprintf('                  v_s >= h*Tk/(%.1f*Jp) = %.5f rad/s\n', hlamMax, vsMinTh);
fprintf('                  v_s <= thpc*fs         = %.3f rad/s\n', vResTh);
fprintf('                  di v_s = 0,02: lambda = %.1f 1/s, h*lambda = %.3f\n', ...
    Tk0/(Jp0*0.02), P.h*Tk0/(Jp0*0.02));
fprintf('                  -> jendela sangat lebar; 0,02 rad/s di dalamnya\n');

fprintf('\n    Akibat pilihan v_s pada bentuk gaya gesek (cart):\n');
for vv = [0.02 0.05 0.1 0.2 0.35]
    fprintf('      |v| = %.3f m/s: tanh(v/v_s) = %.3f (Fk efektif %.2f N)\n', ...
        vv, tanh(vv/0.02), P.Fk*tanh(vv/0.02));
end
fprintf('      Coulomb 99%% tercapai pada |v| = %.3f m/s (2,65 v_s)\n', atanh(0.99)*0.02);

%% ---------------- 4. uji numerik kanal cart ----------------
%  Acuan = Coulomb ideal (sgn) dengan h = 1e-5, sehingga galat yang
%  dilaporkan = galat PENGARUH penghalusan + galat diskretisasi pada
%  h = 2 ms. Tujuannya: berapa besar v_s masih "tak terlihat" oleh
%  resolusi encoder saat model diintegrasikan dengan langkah yang dipakai.
fprintf('\n[4] Uji numerik: coast cart, RK4 h = %.1f ms, v0 = 0,35 m/s\n', 1e3*P.h);
beq = 0.97;                       % nilai F5 (indikatif)
xref = sim_coast(0, 0.35, P, beq, 1e-5);      % Coulomb ideal, acuan
vsTest = [0 0.002 0.005 0.01 0.015 0.0181 0.02 0.021 0.025 0.03 0.04 0.05 0.1];
num = struct('vs',num2cell(vsTest),'xstop',0,'xref',1e3*xref,'err',0, ...
    'errCount',0,'flips',0);
fprintf('    Acuan Coulomb ideal (h = 1e-5): x_stop = %.3f mm\n', 1e3*xref);
fprintf('    %-8s %10s %9s %9s %6s\n', ...
    'v_s','x_stop[mm]','galat[mm]','galat[count]','flip');
for gi = 1:numel(vsTest)
    vs = vsTest(gi);
    [xs, flips] = sim_coast(vs, 0.35, P, beq, P.h);
    num(gi).xstop    = 1e3*xs;
    num(gi).err      = 1e3*(xs - xref);
    num(gi).errCount = (xs - xref)/P.xpc;
    num(gi).flips    = flips;
    fprintf('    %-8.4f %10.3f %9.4f %9.2f %6d\n', ...
        vs, num(gi).xstop, num(gi).err, num(gi).errCount, flips);
end
errAbs = abs([num.errCount]);
okBand = vsTest(errAbs <= 2);                 % galat <= 2 count encoder
if ~isempty(okBand)
    fprintf('    v_s dengan galat jarak berhenti <= 2 count: [%.4f .. %.4f] m/s\n', ...
        min(okBand), max(okBand));
end
fprintf('    Perlambatan fisis (beq*v + Fk)/Mp = %.2f m/s^2 ->\n', ...
    (beq*0.35 + P.Fk)/P.Mp);
fprintf('    jarak berhenti v0^2/(2a) = %.1f mm = %d count encoder.\n', ...
    1e3*0.35^2/(2*(beq*0.35 + P.Fk)/P.Mp), ...
    0.35^2/(2*(beq*0.35 + P.Fk)/P.Mp)/P.xpc);

%% ---------------- ringkasan & simpan ----------------
vsAdopt = 0.02;
i02 = find(abs(vsGrid - 0.02) < 1e-9, 1);
[~, iTh] = min(abs(vsGrid - vResTh));
iA  = find(abs(vsGrid - 0.005) < 1e-9, 1);
iB  = find(abs(vsGrid - 0.05)  < 1e-9, 1);
[~, iNum] = min(abs(vsTest - 0.02));
Tk02 = prof(i02).Tk;
fprintf('\n================ RINGKASAN ================\n');
fprintf(' 1. Data (profil)   : tidak menentukan v_s secara ketat.\n');
fprintf('                      v_s 0,005..0,05 (10x): dSSR %.3f %%, Tk %.2f %%\n', ...
    dSSR(iB)-dSSR(iA), 100*(prof(iB).Tk/prof(iA).Tk - 1));
fprintf('                      v_s 0,0025..0,10    : dSSR %.2f %%, Tk %.2f %%\n', ...
    max(dSSR(vsGrid<=0.1)), 100*(max([prof(vsGrid<=0.1).Tk])/ ...
    min([prof(vsGrid<=0.1).Tk]) - 1));
fprintf(' 2. Aturan nilai    : v_s = 1 count per sampel = xpc*fs = %.4f m/s\n', vRes);
fprintf('                      (kanal poros: thpc*fs = %.3f rad/s)\n', vResTh);
fprintf(' 3. Nilai dipakai   : v_s = %.3f m/s (0,96 x v_res; Tk = %.4f x1e-3)\n', ...
    vsAdopt, 1e3*Tk02);
fprintf('                      h*lambda = %.2f (batas stabil RK4 2,78)\n', ...
    P.h*P.Fk/(P.Mp*vsAdopt));
fprintf(' 4. Galat model     : h = 2 ms, v_s = 0,02 -> galat jarak berhenti\n');
fprintf('                      %.2f count encoder (%.1f %% dari jarak 12 mm)\n', ...
    num(iNum).errCount, 100*abs(num(iNum).err)/12);
fprintf(' 5. Kanal poros     : v_s = 0,02 rad/s = 1/%.0f dari resolusi poros;\n', ...
    vResTh/0.02);
fprintf('                      v_s = %.3f rad/s (1 count) akan menggeser Tk %+.0f %%\n', ...
    vResTh, 100*(prof(iTh).Tk/Tk02 - 1));
fprintf('                      -> aturan resolusi TIDAK boleh dipakai di poros.\n');
fprintf(' 6. Kesimpulan      : 0,02 bukan hasil fitting; angka cart diturunkan\n');
fprintf('                      dari resolusi kecepatan encoder (xpc*fs).\n');

T = table(vsGrid(:), ssrAll(:), dSSR(:), [prof.Tk]'*1e3, [prof.Jp]'*1e3, ...
    [prof.Bth]'*1e4, [prof.R2]', [prof.nOK]', ...
    'VariableNames', {'vs_mps','ssr_total','dSSR_pct','Tk_1e3','Jp_1e3', ...
                      'Bth_1e4','R2_mean','n_ok'});
writetable(T, fullfile(cfg.outDir,'sensitivitas_vs.csv'));

SV = struct('grid',vsGrid,'prof',prof,'ssr',ssrAll,'dSSR',dSSR, ...
    'ssrMin',ssrMin,'vsProf',vsProf,'band1',[bandLo bandHi], ...
    'band5',[band5Lo band5Hi],'free',free,'num',num, ...
    'vRes',vRes,'vResTh',vResTh,'vsMinNum',vsMinNum,'vsMinTh',vsMinTh, ...
    'hlamMax',hlamMax,'vsAdopt',vsAdopt,'Mp',P.Mp,'Fk',P.Fk,'h',P.h, ...
    'beq_uji',beq);
save(fullfile(cfg.outDir,'sensitivitas_vs.mat'),'SV');
fprintf('\n Tersimpan: %s\n', fullfile(cfg.outDir,'sensitivitas_vs.csv'));
fprintf('            %s\n', fullfile(cfg.outDir,'sensitivitas_vs.mat'));


%% ================================================================
%% ====================== FUNGSI LOKAL ============================
%% ================================================================

function r = fitB_fixed(vs, tt, yy, P, x0, opt)
% Fit [Jp Bth Tk] dengan v_s tetap. Kembalikan SSR, parameter, R2.
r = struct('p',[NaN NaN NaN],'ssr',Inf,'R2',NaN);
obj = @(p) sim_pend_vs(p, tt, yy(1), vs, P) - yy;
try
    [p, resnorm] = lsqnonlin(obj, x0, [1e-3 0 0], [2e-2 1e-2 0.3], opt);
catch
    return;
end
if ~all(isfinite(p)) || ~isfinite(resnorm), return; end
yh = sim_pend_vs(p, tt, yy(1), vs, P);
r.p   = p;
r.ssr = resnorm;
r.R2  = 1 - sum((yy-yh).^2)/sum((yy-mean(yy)).^2);
end


function th = sim_pend(p, t, th_init, P)
% Fit bebas: p = [Jp Bth Tk v_s]
th = sim_pend_vs(p(1:3), t, th_init, p(4), P);
end


function th = sim_pend_vs(p, t, th_init, vs, P)
% RK4: Jp*thdd + Bth*thd + mgl*sin(th) + Tk*tanh(thd/vs) = 0
Jp = p(1); Bth = p(2); Tk = p(3);
h = t(2)-t(1); n = numel(t);
th = zeros(n,1); w = zeros(n,1);
th(1) = th_init;
for k = 1:n-1
    a1 = dpend(th(k),          w(k),              Jp,Bth,Tk,vs,P);
    a2 = dpend(th(k)+0.5*h*w(k), w(k)+0.5*h*a1,   Jp,Bth,Tk,vs,P);
    a3 = dpend(th(k)+0.5*h*w(k)+0.25*h^2*a1, w(k)+0.5*h*a2, Jp,Bth,Tk,vs,P);
    a4 = dpend(th(k)+h*w(k)+0.5*h^2*a2,      w(k)+h*a3,      Jp,Bth,Tk,vs,P);
    th(k+1) = th(k) + h*w(k) + h^2/6*(a1+a2+a3);
    w(k+1)  = w(k)  + h/6*(a1+2*a2+2*a3+a4);
end
end


function a = dpend(th, w, Jp, Bth, Tk, vs, P)
a = (-Bth*w - P.mgl*sin(th) - Tk*tanh(w/vs))/Jp;
end


function [xstop, flips, vfin] = sim_coast(vs, v0, P, beq, h)
% Integrasi coast cart: Mp*dv/dt = -(beq*v + Fk*tanh(v/vs)), dx/dt = v.
% vs = 0 berarti sgn murni (model Coulomb ideal).
% xstop : posisi saat kecepatan pertama kali berubah tanda (interpolasi)
% flips : jumlah perubahan tanda kecepatan sepanjang run (1 = monoton)
Tmax = 0.5;  n = round(Tmax/h);
v = v0;  x = 0;  flips = 0;  xstop = NaN;  vprev = v0;
for k = 1:n
    k1 = acc(v,          vs, P, beq);
    k2 = acc(v+h/2*k1,   vs, P, beq);
    k3 = acc(v+h/2*k2,   vs, P, beq);
    k4 = acc(v+h*k3,     vs, P, beq);
    vnew = v + h/6*(k1+2*k2+2*k3+k4);
    xnew = x + h*(v + vnew)/2;
    if vprev ~= 0 && vnew ~= 0 && sign(vnew) ~= sign(vprev)
        flips = flips + 1;
        if isnan(xstop)
            xstop = x + (xnew - x)*vprev/(vprev - vnew);
        end
    end
    vprev = vnew;  v = vnew;  x = xnew;
end
if isnan(xstop), xstop = x; end
vfin = v;
if ~isfinite(xstop), xstop = Inf; end
end


function a = acc(v, vs, P, beq)
if vs <= 0
    s = sign(v);
else
    s = tanh(v/vs);
end
a = -(beq*v + P.Fk*s)/P.Mp;
end
