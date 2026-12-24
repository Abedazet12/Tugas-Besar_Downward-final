%% ANALISIS_PARAMETER
%  Identifikasi parameter model inverted pendulum on cart dari data
%  pengukuran kit (ESP32 + belt + motor DC).
%
%  EL4031 Sistem Kendali Multivariabel - Tugas Besar Kit 2
%
%  Skrip ini membaca semua rekaman di ../data (struct d dari pend_log.m),
%  menganalisis tiap kelompok percobaan sesuai
%  Protokol_Pengukuran_Parameter_Pendulum_rev2.docx, dan memfit parameter
%  model:
%
%     Mp    massa efektif cart            [kg]
%     beq   redaman ekuivalen cart        [N.s/m]
%     ku    gaya per satuan duty          [N/duty]
%     Jp    inersia pendulum thd poros    [kg.m^2]
%     Bth   redaman poros pendulum        [N.m.s/rad]
%     Fk    gesekan kinetik cart          [N]
%     Fs    gesekan statik (breakaway)    [N]
%
%  Keluaran:
%     hasil/hasil_analisis.mat   struct R (semua angka hasil)
%     hasil/hasil_analisis.json  versi JSON (dipakai pembuat laporan)
%     hasil/ringkasan.txt        ringkasan teks
%     hasil/fig/*.png            gambar untuk laporan
%
%  Catatan metodologi:
%   - x(t) dan theta(t) difit langsung (tidak didiferensialkan dua kali).
%     Turunan hanya dipakai untuk metrik diagnostik (v, a).
%   - Fit C3 memakai model nonlinier penuh (sin/cos) karena ayunan
%     pendulum mencapai |theta| ~ 1,8 rad, jauh di luar asumsi linear.
%   - Semua fitting memakai lsqnonlin/lsqcurvefit (Optimization Toolbox).

clear; close all; clc;

%% ======================= 0. KONFIGURASI =========================
here = fileparts(mfilename('fullpath'));
if isempty(here), here = pwd; end
kitRoot = fileparts(here);                       % .../Pengukuran-Kit-Pendulum
cfg.dataDir = fullfile(kitRoot,'data');
cfg.outDir  = fullfile(here,'hasil');
cfg.figDir  = fullfile(cfg.outDir,'fig');
if ~exist(cfg.figDir,'dir'), mkdir(cfg.figDir); end
cfg.opt = optimoptions('lsqnonlin','Display','off', ...
    'MaxFunctionEvaluations',2e4,'MaxIterations',200, ...
    'FunctionTolerance',1e-9,'StepTolerance',1e-9);

%% ---- Parameter terukur (Langkah A) ----
% Nilai dari pengukuran manual kit (timbangan, penggaris/kaliper).
P.m   = 0.175;      % massa pendulum [kg]
P.M   = 0.320;      % massa cart + bagian translasi [kg]
P.l   = 0.160;      % jarak poros ke pusat massa pendulum [m]
P.L   = 0.320;      % panjang total pendulum [m] (COM di tengah)
P.g   = 9.81;       % gravitasi [m/s^2]
P.rail = 0.275;     % panjang rel ujung ke ujung [m]
P.ml  = P.m*P.l;            % [kg.m]
P.mgl = P.m*P.g*P.l;        % [N.m]
P.Mtot = P.M + P.m;         % massa total translasi bila pendulum ikut [kg]
P.Jp_rod = P.m*P.L^2/3;     % batang homogen terhadap poros (pembanding)
P.I_rod  = P.m*P.L^2/12;    % batang homogen terhadap COM (pembanding)
P.xpc = 4.1666667e-5;       % resolusi encoder cart [m/count]
P.thpc= 1.5707963e-3;       % resolusi encoder pendulum [rad/count]
P.fs  = 500;                % laju sampel rekaman [Hz]

%% ---- Kecepatan karakteristik penghalusan gesekan v_s ----
% v_s bukan parameter hasil identifikasi: profil likelihood pada data
% osilasi bebas menunjukkan SSR berubah < 0,1 % untuk v_s 0,005..0,05
% (lihat sensitivitas_vs.m). Nilai ditetapkan dari resolusi alat:
%   kanal cart : v_s = satu count per sampel = xpc*fs = 0,0208 m/s.
%                Di skala ini daerah transisi tanh sama lebar dengan
%                kecepatan terkecil yang masih terukur, sehingga
%                tanh = sgn di seluruh rentang terukur. Uji numerik:
%                h*lambda = 0,45 (RK4 stabil sampai 2,78) dan galat
%                jarak berhenti coast 1,9 count encoder (0,6 %).
%   kanal poros: xpc analog (thpc*fs = 0,785 rad/s) TIDAK boleh dipakai
%                karena menggeser Tk +27 %. Poros memakai 0,02 rad/s
%                (= 1/39 resolusi poros); data hanya membatasi <~0,1.
P.vs_x  = floor(100*P.xpc*P.fs)/100;   % [m/s]  0,0208 -> 0,02 (cart)
P.vs_th = 0.02;                        % [rad/s] kanal poros

fprintf('=================================================================\n');
fprintf(' ANALISIS PARAMETER MODEL PENDULUM-CART\n');
fprintf(' data  : %s\n', cfg.dataDir);
fprintf(' keluar: %s\n', cfg.outDir);
fprintf('=================================================================\n');

%% ======================= 1. MUAT & AUDIT DATA ====================
[D, tags] = muat_data(cfg.dataDir);
fprintf('\n[1] Data termuat: %d berkas\n', numel(D));
R.audit = audit_data(D);

%% ======================= 2. LANGKAH B: OSILASI BEBAS =============
fprintf('\n[2] Langkah B - osilasi bebas pendulum (Jp, Bth)\n');
idxB = find(contains(tags,'B_osilasi'));
R.B = fit_B(D(idxB), P, cfg);
P.Jp_fit  = R.B.avg.Jp;
P.Bth_fit = R.B.avg.Bth;

%% ======================= 3. LANGKAH C2: ORDE SATU ================
fprintf('\n[3] Langkah C2 - respons cart orde satu (Mp, beq, ku)\n');
idxSQ = find(contains(tags,'TERIKAT') | contains(tags,'LEPAS'));
R.C2 = fit_C2(D(idxSQ), P, cfg);

%% ======================= 4. LANGKAH C3: GREY-BOX =================
fprintf('\n[4] Langkah C3 - grey-box nonlinier orde 4 (Mp, beq, ku, Fk)\n');
idxP = find(contains(tags,'C_PRBS'));
[R.C3, R.sign] = fit_C3(D(idxP), P, cfg);

%% ======================= 5. UJI F1: DUTY TINGGI ==================
fprintf('\n[5] Uji F1 - RUN duty tinggi (a(0), v_ss)\n');
idxF1 = find(contains(tags,'UJI_RUN'));
R.F1 = uji_F1(D(idxF1), P, R.C3);

%% ======================= 6. UJI F2: RAMP / BREAKAWAY =============
fprintf('\n[6] Uji F2 - RAMP breakaway (Fs)\n');
idxF2 = find(contains(tags,'UJI_RAMP'));
R.F2 = uji_F2(D(idxF2), P, R.F1.ku_est);

%% ======================= 7. UJI F3/F4: PULSA & PDM ===============
fprintf('\n[7] Uji F3/F4 - pulsa pendek dan PDM\n');
R.F3 = uji_F3(D(find(contains(tags,'UJI_PULSES'))), P);
R.F4 = uji_F4(D(find(contains(tags,'UJI_PDM') | contains(tags,'UJI_REF'))), P);

%% ======================= 8. UJI F5: COAST-DOWN ===================
fprintf('\n[8] Uji F5 - coast-down (beq, Fk)\n');
idxF5 = find(contains(tags,'UJI_coast'));
R.F5 = uji_F5(D(idxF5), P, P.Mtot);

%% ======================= 9. PARAMETER FINAL & VALIDASI ===========
fprintf('\n[9] Penetapan parameter final dan validasi\n');
[R.param, R.valid] = finalisasi(D, P, R, cfg);

%% ======================= 10. GAMBAR ==============================
fprintf('\n[10] Membuat gambar laporan\n');
buat_gambar(D, P, R, cfg);

%% ======================= 11. SIMPAN =============================
simpan_hasil(R, cfg);
tulis_ringkasan(R, cfg);
fprintf('\nSelesai. Hasil di %s\n', cfg.outDir);


%% ================================================================
%% ====================== FUNGSI LOKAL ============================
%% ================================================================

function [D, tags] = muat_data(dataDir)
% Muat semua .mat hasil pend_log.m menjadi cell array struct.
F = dir(fullfile(dataDir,'*.mat'));
D = cell(1,numel(F));
for k = 1:numel(F)
    S = load(fullfile(dataDir,F(k).name));
    d = S.d;
    D{k} = struct('file',F(k).name,'tag',d.tag,'name',d.name, ...
        'fs',d.fs,'t',d.t(:),'u',d.u(:),'x',d.x(:),'th',d.th(:), ...
        'aborted',d.aborted,'overruns',d.overruns,'cmd',d.cmd, ...
        'xpc',d.xpc,'thpc',d.thpc);
end
tags = cellfun(@(s) s.tag, D, 'UniformOutput', false);
end


function A = audit_data(D)
% Tabel audit: rentang sinyal, durasi, status rekaman.
n = numel(D);
A = struct('file',cell(1,n),'tag',cell(1,n),'mode',cell(1,n), ...
    'fs',0,'n',0,'dur',0,'umin',0,'umax',0,'xmin',0,'xmax',0, ...
    'thmin',0,'thmax',0,'aborted',0,'overruns',0);
fprintf('    %-42s %-22s %8s %9s %9s\n','file','tag','dur[s]','u range','|x|max');
for k = 1:n
    d = D{k};
    A(k).file = d.file;  A(k).tag = d.tag;  A(k).mode = d.name;
    A(k).fs = d.fs;      A(k).n = numel(d.t);  A(k).dur = d.t(end);
    A(k).umin = min(d.u); A(k).umax = max(d.u);
    A(k).xmin = min(d.x); A(k).xmax = max(d.x);
    A(k).thmin = min(d.th); A(k).thmax = max(d.th);
    A(k).aborted = d.aborted; A(k).overruns = d.overruns;
    fprintf('    %-42s %-22s %8.2f  %+5.2f..%+5.2f %9.4f%s\n', ...
        d.file, d.tag, d.t(end), min(d.u), max(d.u), max(abs(d.x)), ...
        ternary(d.aborted,'  ABORT',''));
end
bad = find(abs(cellfun(@(s) s.xpc, D) - 4.1666667e-5) > 1e-9 | ...
           abs(cellfun(@(s) s.thpc, D) - 1.5707963e-3) > 1e-9);
if isempty(bad)
    fprintf('    Skala encoder konsisten dengan default kit pada semua berkas.\n');
else
    fprintf('    PERINGATAN: %d berkas memakai skala encoder berbeda.\n', numel(bad));
end
end


%% ---------------- Langkah B ----------------
function B = fit_B(D, P, cfg)
% Fit osilasi bebas (metode B2 protokol) + refinement model nonlinier.
n = numel(D);
run = struct('file',cell(1,n),'tag',cell(1,n),'A0',0,'sigma',0,'wd',0, ...
    'wn',0,'T',0,'Jp',0,'Bth',0,'I',0,'R2',0,'Jp_nl',0,'Bth_nl',0, ...
    'Tk_nl',0,'R2_nl',0,'c0',0,'Arel',0,'trelease',0);
fprintf('    %-22s %7s %7s %8s %8s %8s %8s %7s %8s %7s\n', ...
    'tag','T[s]','A0[rad]','sigma','Jp[1e-3]','Bth[1e-3]','I[1e-3]','R2', ...
    'Jp_nl','R2_nl');
for k = 1:n
    d = D{k};  fs = d.fs;  t = d.t;  th = d.th;
    % pusat osilasi (offset nol encoder) dari 2 s terakhir
    ns = round(2*fs);
    c0 = (max(th(end-ns:end)) + min(th(end-ns:end)))/2;
    s = th - c0;
    % akhir segmen diam = awal gerak bebas
    i0 = find(abs(s - s(1)) > 0.02, 1) - 1;
    if isempty(i0) || i0 < 1, i0 = 1; end
    tt = t(i0:end) - t(i0);
    yy = s(i0:end);

    % --- tebakan awal dari zero crossing dan amplop puncak ---
    iz = find(yy(1:end-1) < 0 & yy(2:end) >= 0);
    if numel(iz) >= 2, T0 = mean(diff(tt(iz))); else, T0 = 0.93; end
    wd0 = 2*pi/T0;
    [~,ploc] = findpeaks(abs(yy),'MinPeakHeight',0.03, ...
        'MinPeakDistance',round(0.6*fs));
    sg0 = 0.05;
    if numel(ploc) >= 3
        pl = polyfit(tt(ploc), log(abs(yy(ploc))), 1);
        sg0 = max(-pl(1), 1e-3);
    end

    % --- metode B2 protokol: eksponensial teredam ---
    f = @(p,x) p(1)*exp(-p(2)*x).*cos(p(3)*x+p(4)) + p(5);
    p0 = [sign(yy(1))*max(abs(yy)), sg0, wd0, 0, 0];
    lb = [-5 0 0.2 -2*pi -1];
    ub = [ 5 5 20   2*pi  1];
    popt = lsqcurvefit(f, p0, tt, yy, lb, ub, ...
        optimoptions('lsqcurvefit','Display','off'));
    yh = f(popt, tt);
    R2 = 1 - sum((yy-yh).^2)/sum((yy-mean(yy)).^2);
    sig = popt(2);  wd = popt(3);
    wn = sqrt(wd^2 + sig^2);
    Jp = P.mgl/wn^2;
    Bth = 2*sig*Jp;
    I = Jp - P.ml*P.l;

    run(k).file=d.file; run(k).tag=d.tag;
    run(k).A0 = abs(popt(1)); run(k).sigma = sig; run(k).wd = wd;
    run(k).wn = wn; run(k).T = 2*pi/wd; run(k).Jp = Jp;
    run(k).Bth = Bth; run(k).I = I; run(k).R2 = R2; run(k).c0 = c0;
    run(k).trelease = t(i0);

    % --- refinement: model nonlinier + gesekan poros Coulomb ---
    obj = @(p) sim_pendulum(p, tt, yy(1), P) - yy;
    pnl = lsqnonlin(obj, [Jp, Bth, 0], [1e-3, 0, 0], ...
        [2e-2, 1e-2, 0.3], cfg.opt);
    yhn = sim_pendulum(pnl, tt, yy(1), P);
    run(k).Jp_nl = pnl(1); run(k).Bth_nl = pnl(2); run(k).Tk_nl = pnl(3);
    run(k).R2_nl = 1 - sum((yy-yhn).^2)/sum((yy-mean(yy)).^2);
    run(k).Arel = abs(yy(1));

    fprintf('    %-22s %7.3f %7.3f %8.3f %8.3f %8.3f %8.3f %7.4f %8.3f %7.4f\n', ...
        d.tag, run(k).T, run(k).A0, sig, 1e3*Jp, 1e3*Bth, 1e3*I, R2, ...
        1e3*pnl(1), run(k).R2_nl);
end
dev = mean(abs([run.Jp] - P.Jp_rod)./P.Jp_rod)*100;
avg = struct('Jp',mean([run.Jp_nl]),'Bth',mean([run.Bth_nl]), ...
    'Jp_lin',mean([run.Jp]),'Bth_lin',mean([run.Bth]), ...
    'Tk',mean([run.Tk_nl]),'T',mean([run.T]),'wn',mean([run.wn]), ...
    'Jp_sd',std([run.Jp_nl]),'Bth_sd',std([run.Bth_nl]), ...
    'I',mean([run.Jp_nl]) - P.ml*P.l, ...
    'R2_lin',mean([run.R2]),'R2_nl',mean([run.R2_nl]));
fprintf('    Jp linear = %.5f kg.m^2 (batang %.5f, selisih %+.1f%%), R2 = %.3f\n', ...
    avg.Jp_lin, P.Jp_rod, dev, avg.R2_lin);
fprintf('    Jp nonlin = %.5f +- %.5f | Bth = %.5f | Tk = %.5f N.m | R2 = %.3f\n', ...
    avg.Jp, avg.Jp_sd, avg.Bth, avg.Tk, avg.R2_nl);
fprintf('    I = Jp - m*l^2 = %.5f kg.m^2 (batang %.5f) | T = %.3f s\n', ...
    avg.I, P.I_rod, avg.T);
B = struct('run',run,'avg',avg);
end


function th = sim_pendulum(p, t, th_init, P)
% RK4: Jp*thdd + Bth*thd + mgl*sin(th) + Tk*tanh(thd/vs) = 0
Jp = p(1); Bth = p(2); Tk = p(3); vs = P.vs_th;
h = t(2)-t(1); n = numel(t);
th = zeros(n,1); w = zeros(n,1);
th(1) = th_init;
for k = 1:n-1
    a1 = dpend(th(k), w(k), Jp,Bth,Tk,vs,P);
    a2 = dpend(th(k)+0.5*h*w(k), w(k)+0.5*h*a1, Jp,Bth,Tk,vs,P);
    a3 = dpend(th(k)+0.5*h*w(k)+0.25*h^2*a1, w(k)+0.5*h*a2, Jp,Bth,Tk,vs,P);
    a4 = dpend(th(k)+h*w(k)+0.5*h^2*a2, w(k)+h*a3, Jp,Bth,Tk,vs,P);
    th(k+1) = th(k) + h*w(k) + h^2/6*(a1+a2+a3);
    w(k+1)  = w(k)  + h/6*(a1+2*a2+2*a3+a4);
end
end


function a = dpend(th, w, Jp, Bth, Tk, vs, P)
a = (-Bth*w - P.mgl*sin(th) - Tk*tanh(w/vs))/Jp;
end


%% ---------------- Langkah C2 ----------------
function C = fit_C2(D, P, cfg)
% Fit orde satu  Mc*xdd + beq*xd = ku*u  ->  Kv = ku/beq, tau = Mc/beq.
% Model diskrit ZOH eksak; x(t) difit langsung (tanpa diferensiasi).
n = numel(D);
run = struct('file',cell(1,n),'tag',cell(1,n),'duty',0,'period',0, ...
    'Kv',0,'tau',0,'R2',0,'drift',0);
fprintf('    %-28s %6s %6s %9s %9s %7s\n','tag','duty','T[s]','Kv','tau[s]','R2');
for k = 1:n
    d = D{k};  fs = d.fs;  t = d.t;  u = d.u;  x = d.x;
    tok = regexp(d.tag,'D([\d.]+)_P([\d.]+)','tokens');
    if isempty(tok), duty = max(abs(u)); period = NaN;
    else, duty = str2double(tok{1}{1}); period = str2double(tok{1}{2}); end

    ds = 2;                                  % 250 Hz cukup
    t2 = t(1:ds:end); u2 = u(1:ds:end); x2 = x(1:ds:end);

    obj = @(p) sim_ord1(p, t2, u2, x2(1)) - x2;
    p = lsqnonlin(obj, [0.5 0.1 0], [1e-4 1e-3 -1], [20 2 1], cfg.opt);
    xh = sim_ord1(p, t2, u2, x2(1));
    run(k).R2 = 1 - sum((x2-xh).^2)/sum((x2-mean(x2)).^2);
    run(k).file = d.file; run(k).tag = d.tag;
    run(k).duty = duty; run(k).period = period;
    run(k).Kv = p(1); run(k).tau = p(2);
    run(k).drift = x(end)-x(1);
    fprintf('    %-28s %6.2f %6.2f %9.3f %9.4f %7.3f\n', ...
        d.tag, duty, period, p(1), p(2), run(k).R2);
end

isL = contains({run.tag},'LEPAS');
isT = contains({run.tag},'TERIKAT');
C.run = run;
C.tau0 = mean([run(isL).tau]);  C.tau1 = mean([run(isT).tau]);
C.Kv0  = mean([run(isL).Kv]);   C.Kv1  = mean([run(isT).Kv]);
C.tau0_sd = std([run(isL).tau]); C.tau1_sd = std([run(isT).tau]);
C.dm   = P.m;
C.beq  = C.dm/(C.tau1-C.tau0);
C.Mc   = C.beq*C.tau0;
C.Mp   = C.Mc + P.m;
C.ku   = C.Kv0*C.beq;
C.R2_med = median([run.R2]);
fprintf('    C2: tau0=%.4f+-%.4f s | tau1=%.4f+-%.4f s | Kv0=%.3f | Kv1=%.3f\n', ...
    C.tau0,C.tau0_sd,C.tau1,C.tau1_sd,C.Kv0,C.Kv1);
fprintf('    C2: beq=%.2f N.s/m  Mc=%.3f kg  Mp=%.3f kg  ku=%.2f N/duty\n', ...
    C.beq,C.Mc,C.Mp,C.ku);
fprintf('    C2: R2 median = %.3f (fit orde satu pada data didominasi gesekan)\n', ...
    C.R2_med);
end


function x = sim_ord1(p, t, u, x0)
% Diskretisasi ZOH eksak  xdd = -(1/tau)*xd + (Kv/tau)*u
Kv = p(1); tau = p(2); v0 = p(3);
h = t(2)-t(1); n = numel(t);
ee = exp(-h/tau);
x = zeros(n,1); v = v0;  x(1) = x0;
for k = 1:n-1
    x(k+1) = x(k) + tau*v*(1-ee) + Kv*(h - tau*(1-ee))*u(k);
    v      = ee*v + Kv*(1-ee)*u(k);
end
end


%% ---------------- Langkah C3 ----------------
function [C, S] = fit_C3(D, P, cfg)
% Grey-box model nonlinier. Mp DITAHAN pada M+m hasil timbangan (Langkah A)
% karena gerak cart sangat kecil sehingga Mp tidak teridentifikasi dari data;
% parameter fit: [beq ku Fk].
% Jp, Bth dari Langkah B; m*l dan m*g*l dari Langkah A.
n = numel(D);
ds = 5;                                       % 100 Hz cukup
R = cell(1,n);
for k = 1:n
    d = D{k};
    R{k} = struct('t',d.t(1:ds:end),'u',d.u(1:ds:end), ...
        'x',d.x(1:ds:end),'th',d.th(1:ds:end), ...
        'wx',1/std(d.x(1:ds:end)),'wt',1/std(d.th(1:ds:end)), ...
        'q0',[d.x(1); d.th(1); 0; 0]);
end

% --- cek konvensi tanda theta ---
S = cek_tanda(R, P);
fprintf('    Konvensi tanda theta: %+d\n', S.theta_sign);

obj = @(p) res_c3([P.Mtot p(:).'], R, P, S.theta_sign);
p0 = [1.0, 5.5, 2.2];                        % [beq, ku, Fk]
lb = [0.05, 1.0, 0.0];
ub = [30.0, 12.0, 6.0];
[p,resnorm,resid,exitflag,~,~,J] = lsqnonlin(obj, p0, lb, ub, cfg.opt);

nres = numel(resid); dof = max(nres-numel(p),1);
s2 = resnorm/dof;
covp = s2*inv(full(J.')*J);
sd = sqrt(diag(covp)).';

C = struct();
C.Mp = P.Mtot; C.beq = p(1); C.ku = p(2); C.Fk = p(3);
C.Mp_fixed = true;
C.beq_sd = sd(1); C.ku_sd = sd(2); C.Fk_sd = sd(3);
C.exitflag = exitflag; C.Jp = P.Jp_fit; C.Bth = P.Bth_fit;
C.theta_sign = S.theta_sign;
C.RMSE_rel = sqrt(resnorm/nres);
C.resnorm_awal = norm(obj(p0));
fprintf('    Fit C3 (Mp=%.3f tetap): beq=%.2f | ku=%.2f | Fk=%.2f | exit=%d\n', ...
    C.Mp,C.beq,C.ku,C.Fk,exitflag);
C.run = struct('tag',cell(1,n),'R2x',0,'R2th',0,'fitpct_x',0,'fitpct_th',0, ...
    'xmax_sim',0);
fprintf('    Diagnostik: ekskursi model vs data\n');
for k = 1:n
    rk = R{k};
    q = sim_nonlin(rk.t, rk.u, rk.q0, [C.Mp C.beq C.ku C.Fk], S.theta_sign, P);
    C.run(k).tag = D{k}.tag;
    C.run(k).R2x = 1 - sum((rk.x-q(:,1)).^2)/sum((rk.x-mean(rk.x)).^2);
    C.run(k).R2th= 1 - sum((rk.th-q(:,2)).^2)/sum((rk.th-mean(rk.th)).^2);
    C.run(k).fitpct_x  = 100*(1-norm(rk.x-q(:,1))/norm(rk.x-mean(rk.x)));
    C.run(k).fitpct_th = 100*(1-norm(rk.th-q(:,2))/norm(rk.th-mean(rk.th)));
    C.run(k).xmax_sim = max(abs(q(:,1)));
    fprintf('    %-22s |x|maks model %7.2f m vs data %6.3f m | R2 x=%9.1f | R2 th=%9.1f\n', ...
        D{k}.tag, C.run(k).xmax_sim, max(abs(rk.x)), ...
        C.run(k).R2x, C.run(k).R2th);
end
end


function S = cek_tanda(R, P)
% Pilih konvensi tanda theta (polaritas encoder terhadap konvensi model).
S = struct('theta_sign',1,'rmse',inf,'sse',[0 0]);
for j = 1:2
    s = [1 -1];  s = s(j);
    e = 0;
    for k = 1:numel(R)
        rk = R{k};
        q = sim_nonlin(rk.t, rk.u, rk.q0, ...
            [P.Mtot 4.0 4.5 3.0], s, P);
        e = e + sum((rk.th - q(:,2)).^2);
    end
    S.sse(j) = e;
    if e < S.rmse, S.rmse = e; S.theta_sign = s; end
end
end


function r = res_c3(p, R, P, sgn)
r = [];
for k = 1:numel(R)
    rk = R{k};
    q = sim_nonlin(rk.t, rk.u, rk.q0, p, sgn, P);
    r = [r; (q(:,1)-rk.x)*rk.wx; (q(:,2)-rk.th)*rk.wt];   %#ok<AGROW>
end
end


function q = sim_nonlin(t, u, q0, p, sgn, P)
% RK4 model nonlinier cart-pendulum dengan theta terukur langsung.
% p = [Mp beq ku Fk]; sgn = polaritas encoder theta terhadap model.
Mp=p(1); beq=p(2); ku=p(3); Fk=p(4); vs=P.vs_x;
Jp = P.Jp_fit; Bth = P.Bth_fit;
ml = P.ml; mgl = P.mgl;
h = t(2)-t(1); n = numel(t);
q = zeros(n,4);  q(1,:) = q0(:).';
for k = 1:n-1
    uf = ku*u(k);
    qv = q(k,:).';
    k1 = deriv(qv,   uf, Mp,beq,Fk,vs,ml,mgl,Jp,Bth,sgn);
    k2 = deriv(qv+0.5*h*k1, uf, Mp,beq,Fk,vs,ml,mgl,Jp,Bth,sgn);
    k3 = deriv(qv+0.5*h*k2, uf, Mp,beq,Fk,vs,ml,mgl,Jp,Bth,sgn);
    k4 = deriv(qv+h*k3,     uf, Mp,beq,Fk,vs,ml,mgl,Jp,Bth,sgn);
    q(k+1,:) = (qv + h/6*(k1+2*k2+2*k3+k4)).';
end
end


function dq = deriv(qv, uf, Mp,beq,Fk,vs,ml,mgl,Jp,Bth,sgn)
% Model dengan theta pada konvensi terukur; sgn = +1/-1.
c = cos(qv(2)); sn = sin(qv(2));
D12 = sgn*ml*c;
h1 = uf - beq*qv(3) - Fk*tanh(qv(3)/vs) + D12*sn*qv(4)^2;
h2 = -Bth*qv(4) - mgl*sn;
det = Mp*Jp - D12^2;
dq = [qv(3); qv(4); ...
      (Jp*h1 - D12*h2)/det; ...
      (-D12*h1 + Mp*h2)/det];
end


%% ---------------- Uji F1 ----------------
function F = uji_F1(D, P, C3)
n = numel(D);
run = struct('file',cell(1,n),'tag',cell(1,n),'duty',0,'a0',0, ...
    'a0_motion',0,'vss',0,'vmax',0);
fprintf('    %-28s %6s %9s %9s %8s %8s\n', ...
    'tag','duty','a0[m/s2]','a0mot','vss[m/s]','vmax');
for k = 1:n
    d = D{k}; fs = d.fs; x = d.x; u = d.u; t = d.t;
    i0 = find(abs(u) > 0.05, 1);
    i1 = min(numel(t), i0 + round(0.12*fs));
    pp = polyfit(t(i0:i1)-t(i0), x(i0:i1), 2);
    a0 = 2*pp(1);
    % a(0) setelah cart lepas dari stiction
    v = gradient(movmean(x,5),1/fs);
    im = find(abs(v) > 2e-3, 1);
    if isempty(im), a0m = NaN;
    else
        im1 = min(numel(t), im + round(0.10*fs));
        pp2 = polyfit(t(im:im1)-t(im), x(im:im1), 2);
        a0m = 2*pp2(1);
    end
    i2 = round(0.60*numel(t)); i3 = round(0.95*numel(t));
    q = polyfit(t(i2:i3), x(i2:i3), 1);
    run(k).file=d.file; run(k).tag=d.tag; run(k).duty=max(abs(u));
    run(k).a0=a0; run(k).a0_motion=a0m; run(k).vss=q(1);
    run(k).vmax=max(abs(v));
    fprintf('    %-28s %6.2f %9.2f %9.2f %8.3f %8.3f%s\n', ...
        d.tag, run(k).duty, a0, a0m, q(1), max(abs(v)), ...
        ternary(d.aborted,'  (abort)',''));
end
lv = [run.duty];  a0m = [run.a0_motion];
o = ~isnan(a0m);
F = struct(); F.run = run;
pf = polyfit(lv(o), a0m(o), 1);
F.slope = pf(1);  F.u0 = -pf(2)/pf(1);
r = a0m(o) - polyval(pf,lv(o));
F.R2 = 1 - sum(r.^2)/sum((a0m(o)-mean(a0m(o))).^2);
F.ku_over_Mp = F.slope;
F.Mp_dipakai = P.Mtot;
F.ku_est = F.slope*P.Mtot;
F.Fs_est = F.ku_est*F.u0;
fprintf('    a(0) = %.2f*(u - %.3f), R2=%.4f -> ku/Mp=%.2f 1/(duty.s), u0=%.3f\n', ...
    F.slope,F.u0,F.R2,F.slope,F.u0);
fprintf('    dengan Mp=%.3f kg (M+m): ku=%.2f N/duty, Fs=%.2f N\n', ...
    P.Mtot, F.ku_est, F.Fs_est);
end


%% ---------------- Uji F2 ----------------
function F = uji_F2(D, P, ku)
% Deteksi breakaway: |v| > 2 mm/s bertahan 5 sampel DAN perpindahan
% kumulatif sesudahnya > 0,3 mm (menghindari picu palsu dari derau).
n = numel(D);
run = struct('file',cell(1,n),'tag',cell(1,n),'u_break',0, ...
    'v_break',0,'jump_mm',0,'dir',0,'dx_mm',0);
fprintf('    %-28s %9s %9s %9s %8s\n','tag','u_break','v[mm/s]','jump[mm]','dx[mm]');
for k = 1:n
    d = D{k}; fs = d.fs; x = d.x; u = d.u;
    v = gradient(movmean(x,5),1/fs);
    ab = abs(v) > 2e-3;
    i = [];
    for j = 1:numel(ab)-5
        if all(ab(j:j+4))
            i2 = min(numel(x), j + round(0.15*fs));
            if abs(x(i2)-x(j)) > 0.3e-3, i = j; break; end
        end
    end
    if isempty(i)
        run(k).u_break = NaN; run(k).v_break = NaN;
        run(k).jump_mm = NaN; run(k).dx_mm = NaN;
    else
        i2 = min(numel(x), i + round(0.05*fs));
        run(k).u_break = u(i); run(k).v_break = v(i);
        run(k).jump_mm = 1e3*(x(i2)-x(i));
        run(k).dx_mm = 1e3*(x(end)-x(i));
    end
    run(k).file = d.file; run(k).tag = d.tag;
    run(k).dir = sign(mean(u(abs(u)>0.05)));
    fprintf('    %-28s %9.3f %9.2f %9.2f %8.1f\n', d.tag, run(k).u_break, ...
        1e3*run(k).v_break, run(k).jump_mm, run(k).dx_mm);
end
up = [run([run.dir]>0).u_break];  un = [run([run.dir]<0).u_break];
F = struct(); F.run = run;
F.u_break_pos = median(up(~isnan(up)));
F.u_break_neg = median(abs(un(~isnan(un))));
F.asym_pct = 100*abs(F.u_break_pos-F.u_break_neg)/ ...
    mean([F.u_break_pos F.u_break_neg]);
F.ku_dipakai = ku;
F.Fs_est = ku*mean([F.u_break_pos F.u_break_neg]);
fprintf('    breakaway: +x %.3f duty, -x %.3f duty, asimetri %.1f%%\n', ...
    F.u_break_pos, F.u_break_neg, F.asym_pct);
fprintf('    Fs = ku*u_break = %.2f N (ku=%.2f dari F1)\n', F.Fs_est, ku);
end


%% ---------------- Uji F3 ----------------
function F = uji_F3(D, P)
n = numel(D);
run = struct('file',cell(1,n),'tag',cell(1,n),'duty',0,'ton',0, ...
    'toff',0,'q',0,'v_mean',0,'dx_mm',0,'np',0,'mm_per_pulse',0);
for k = 1:n
    d = D{k}; x = d.x; u = d.u; t = d.t;
    tok = regexp(d.tag,'PULSES_(\d+)_(\d+)','tokens');
    ton = str2double(tok{1}{1}); toff = str2double(tok{1}{2});
    q = ton/(ton+toff);
    i0 = round(0.40*numel(t)); i1 = round(0.95*numel(t));
    vm = (x(i1)-x(i0))/(t(i1)-t(i0));
    dx = 1e3*(x(end)-x(1));
    np = max(1,floor(t(end)*1000/(ton+toff)));
    run(k).file=d.file; run(k).tag=d.tag; run(k).duty=max(abs(u));
    run(k).ton=ton; run(k).toff=toff; run(k).q=q;
    run(k).v_mean=vm; run(k).dx_mm=dx; run(k).np=np;
    run(k).mm_per_pulse = dx/np;
    fprintf('    %-28s duty %.2f q=%.2f | v=%.4f m/s | dx=%6.1f mm | %.3f mm/pulsa\n', ...
        d.tag, run(k).duty, q, vm, dx, run(k).mm_per_pulse);
end
F = struct(); F.run = run;
end


%% ---------------- Uji F4 ----------------
function F = uji_F4(D, P)
qs = [0.30 0.50];
F = struct(); F.q = qs;
F.v_pdm = nan(1,2); F.v_run = nan(1,2); F.ratio = nan(1,2);
F.note = repmat({''},1,2);
fprintf('    %-8s %10s %10s %8s\n','q','v_PDM','v_RUN','rasio');
for j = 1:numel(qs)
    i1 = find(contains({D{1}.tag},'x'));              %#ok<NASGU>
    i1 = [];
    for k = 1:numel(D)
        if contains(D{k}.tag,sprintf('PDM_q%0.2f',qs(j))), i1 = k; end
        if contains(D{k}.tag,sprintf('REF_q%0.2f',qs(j))), i2 = k; end
    end
    if isempty(i1), continue; end
    v1 = meanVel(D{i1},0.40,0.95);
    v2 = meanVel(D{i2},0.40,0.95);
    F.v_pdm(j) = v1;  F.v_run(j) = v2;
    if abs(v2) < 1e-4
        F.note{j} = sprintf('RUN duty %.2f tidak bergerak (di bawah breakaway)',qs(j));
        fprintf('    %-8.2f %10.4f %10.4f %8s\n',qs(j),v1,v2,'tak hingga');
    else
        F.ratio(j) = v1/v2;
        fprintf('    %-8.2f %10.4f %10.4f %8.2f\n',qs(j),v1,v2,F.ratio(j));
    end
end
end


function v = meanVel(d, f0, f1)
n = numel(d.t); i0 = max(1,round(f0*n)); i1 = min(n,round(f1*n));
v = (d.x(i1)-d.x(i0))/(d.t(i1)-d.t(i0));
end


%% ---------------- Uji F5 ----------------
function F = uji_F5(D, P, Mp)
n = numel(D);
run = struct('file',cell(1,n),'tag',cell(1,n),'beq',0,'Fk',0, ...
    'R2',0,'vmax',0,'nseg',0);
fprintf('    %-28s %6s %9s %9s %8s %7s\n','tag','nseg','beq','Fk[N]','vmax','R2');
allv = []; alla = [];
for k = 1:n
    d = D{k}; fs = d.fs; x = d.x; u = d.u;
    vsg = gradient(movmean(x,5),1/fs);
    asg = gradient(movmean(vsg,9),1/fs);
    m = abs(u) < 0.02 & abs(vsg) > 0.02;
    run(k).file=d.file; run(k).tag=d.tag; run(k).nseg=nnz(m);
    if nnz(m) >= 10
        v = abs(vsg(m)); a = abs(asg(m));
        pp = polyfit(v,a,1);
        run(k).beq = pp(1)*Mp; run(k).Fk = pp(2)*Mp;
        yh = polyval(pp,v);
        run(k).R2 = 1 - sum((a-yh).^2)/sum((a-mean(a)).^2);
        run(k).vmax = max(v);
        allv = [allv; v];  alla = [alla; a];   %#ok<AGROW>
    end
    fprintf('    %-28s %6d %9.2f %9.2f %8.3f %7.3f\n', d.tag, run(k).nseg, ...
        run(k).beq, run(k).Fk, run(k).vmax, run(k).R2);
end
F = struct(); F.run = run;
if numel(allv) >= 10
    pp = polyfit(allv,alla,1);
    F.beq_all = pp(1)*Mp; F.Fk_all = pp(2)*Mp;
    F.R2_all = 1 - sum((alla-polyval(pp,allv)).^2)/sum((alla-mean(alla)).^2);
else
    F.beq_all = NaN; F.Fk_all = NaN; F.R2_all = NaN;
end
F.Mp_dipakai = Mp;
fprintf('    Gabungan: beq=%.2f N.s/m, Fk=%.2f N (R2=%.3f), Mp=%.3f kg\n', ...
    F.beq_all,F.Fk_all,F.R2_all,F.Mp_dipakai);
fprintf('    Catatan: hanya ~30 sampel coasting; R2 rendah -> beq tidak teridentifikasi.\n');
end


%% ---------------- Finalisasi ----------------
function [PR, V] = finalisasi(D, P, R, cfg)
% Tetapkan parameter final lalu validasi dengan simulasi nonlinier.
% Sumber tiap parameter didokumentasikan di laporan:
%   Jp, Bth      : Langkah B (fit nonlinier osilasi bebas)
%   Mp           : timbangan (M+m), bukan hasil fit cart (gerak terlalu kecil)
%   ku, Fs       : Uji F1 (a(0) vs duty, R2 = 0.9995)
%   Fk           : Uji F5 (coast-down, lemah)
%   beq          : Uji F5 (tidak teridentifikasi baik; lihat catatan)
PR = struct();
PR.m = P.m; PR.M = P.M; PR.l = P.l; PR.g = P.g;
PR.Jp = R.B.avg.Jp;  PR.Bth = R.B.avg.Bth;
PR.Jp_lin = R.B.avg.Jp_lin; PR.Bth_lin = R.B.avg.Bth_lin;
PR.Tk = R.B.avg.Tk;
PR.Mp = P.Mtot;
PR.ku = R.F1.ku_est;
PR.Fs = R.F1.Fs_est;
PR.u0 = R.F1.u0;
PR.Fk = R.F5.Fk_all;
PR.beq = R.F5.beq_all;
PR.Fk_range = [min([R.F5.run.Fk]) max([R.F5.run.Fk])];
PR.beq_range = [min([R.F5.run.beq]) max([R.F5.run.beq])];
PR.ml = P.ml; PR.mgl = P.mgl;
PR.umax = 1.0;
PR.u_break = mean([R.F2.u_break_pos R.F2.u_break_neg]);
PR.R2_C3 = mean([R.C3.run.R2x]);
PR.R2_B = R.B.avg.R2_nl;
% pembanding: nilai placeholder di dokumen penurunan model
PR.pembanding = struct('ku',4.9557,'beq',5.1138,'Fk',2.3767,'Fs',3.3810, ...
    'Mp',0.495,'Jp',P.Jp_rod);
P.Jp_fit = PR.Jp;  P.Bth_fit = PR.Bth;

% --- validasi: simulasi model final vs data PRBS ---
V = struct();
V.run = struct('tag',cell(1,4),'fitpct_x',0,'fitpct_th',0, ...
    'rmse_x',0,'rmse_th',0,'R2x',0,'R2th',0);
fprintf('    Validasi model final pada data PRBS:\n');
tags = cellfun(@(s) s.tag, D, 'UniformOutput', false);
idxP = find(contains(tags,'C_PRBS'));
k2 = 0;
for k = idxP
    d = D{k}; ds = 2;
    t=d.t(1:ds:end); u=d.u(1:ds:end);
    x=d.x(1:ds:end); th=d.th(1:ds:end);
    q = sim_nonlin(t,u,[x(1);th(1);0;0], ...
        [PR.Mp PR.beq PR.ku PR.Fk], R.sign.theta_sign, P);
    k2 = k2+1;
    V.run(k2).tag = d.tag;
    V.run(k2).rmse_x  = sqrt(mean((x-q(:,1)).^2));
    V.run(k2).rmse_th = sqrt(mean((th-q(:,2)).^2));
    V.run(k2).R2x  = 1 - sum((x-q(:,1)).^2)/sum((x-mean(x)).^2);
    V.run(k2).R2th = 1 - sum((th-q(:,2)).^2)/sum((th-mean(th)).^2);
    V.run(k2).fitpct_x  = 100*(1-norm(x-q(:,1))/norm(x-mean(x)));
    V.run(k2).fitpct_th = 100*(1-norm(th-q(:,2))/norm(th-mean(th)));
    fprintf('      %-24s fit x=%6.1f%% (RMSE %6.2f mm) | fit th=%6.1f%% (RMSE %.3f rad)\n', ...
        d.tag, V.run(k2).fitpct_x, 1e3*V.run(k2).rmse_x, ...
        V.run(k2).fitpct_th, V.run(k2).rmse_th);
end

% --- validasi model pendulum saja (data Langkah B) ---
V.fitpend = mean([R.B.run.R2_nl]);

% --- prediksi metrik F1 ---
V.duty = [R.F1.run.duty];
V.F1_meas_a0 = [R.F1.run.a0_motion];
V.F1_pred_a0_static = (PR.ku*V.duty - PR.Fs)/PR.Mp;
V.F1_meas_a0_prot = [R.F1.run.a0];
V.F1_meas_vss = [R.F1.run.vss];
V.F1_pred_vss = (PR.ku*V.duty - PR.Fk)./PR.beq;
fprintf('    Prediksi a(0)  : ');
for j = 1:numel(V.duty)
    fprintf('%.2f (ukur %.2f)  ', V.F1_pred_a0_static(j), V.F1_meas_a0(j));
end
fprintf('\n    Prediksi v_ss  : ');
for j = 1:numel(V.duty)
    fprintf('%.2f (ukur %.2f)  ', V.F1_pred_vss(j), V.F1_meas_vss(j));
end
fprintf('\n');
end


%% ---------------- Gambar ----------------
function buat_gambar(D, P, R, cfg)
tags = cellfun(@(s) s.tag, D, 'UniformOutput', false);
PR = R.param;
sgn = R.sign.theta_sign;
lw = 1.1; fsLab = 9;

% ---- Gambar 1: Langkah B ----
idx = find(contains(tags,'B_osilasi'));
f = figure('Position',[60 60 900 640],'Color','w');
for j = 1:numel(idx)
    d = D{idx(j)};  fs = d.fs;
    c0 = R.B.run(j).c0;
    i0 = max(1,round(R.B.run(j).trelease*fs));
    tt = d.t(i0:end) - d.t(i0);
    yy = d.th(i0:end) - c0;
    yhn = sim_pendulum([R.B.run(j).Jp_nl R.B.run(j).Bth_nl ...
        R.B.run(j).Tk_nl], tt, yy(1), P);
    subplot(numel(idx),1,j);
    plot(d.t(i0:end),yy,'Color',[.65 .65 .65],'LineWidth',lw); hold on; grid on;
    plot(d.t(i0:end),yhn,'r-','LineWidth',lw);
    ylabel('\theta [rad]');
    xlim([0 25]);
    title(sprintf('%s — T = %.3f s, J_p = %.3f\\times10^{-3} kg\\cdotm^2, R^2 = %.3f', ...
        strrep(d.tag,'_','\_'), R.B.run(j).T, 1e3*R.B.run(j).Jp_nl, ...
        R.B.run(j).R2_nl), 'FontSize',fsLab);
    if j == 1
        legend('ukur','model nonlinier','Location','northeast','FontSize',8);
    end
    if j == numel(idx), xlabel('t [s]'); end
end
print(f,'-dpng','-r150',fullfile(cfg.figDir,'fig1_B.png')); close(f);

% ---- Gambar 2: Langkah C2 (contoh fit) ----
sel = {'LEPAS_D0.8_P1.0','TERIKAT_D0.8_P1.0'};
f = figure('Position',[60 60 900 560],'Color','w');
for j = 1:2
    kd = find(contains(tags,sel{j}));
    if isempty(kd), continue; end
    d = D{kd};
    k = find(strcmp({R.C2.run.file}, d.file), 1);   % indeks di subset C2
    ds = 2; t2 = d.t(1:ds:end);
    xh = sim_ord1([R.C2.run(k).Kv R.C2.run(k).tau 0], t2, d.u(1:ds:end), d.x(1));
    subplot(2,1,j);
    plot(d.t,1e3*d.x,'Color',[.6 .6 .6],'LineWidth',lw); hold on; grid on;
    plot(t2,1e3*xh,'r-','LineWidth',lw);
    ylabel('x [mm]');
    legend('ukur','model orde satu','Location','northeast','FontSize',8);
    title(sprintf('%s — K_v=%.3f, \\tau=%.4f s, R^2=%.3f', ...
        strrep(d.tag,'_','\_'), R.C2.run(k).Kv, R.C2.run(k).tau, ...
        R.C2.run(k).R2),'FontSize',fsLab);
end
xlabel('t [s]');
print(f,'-dpng','-r150',fullfile(cfg.figDir,'fig2_C2.png')); close(f);

% ---- Gambar 3: Langkah C3 ----
idx = find(contains(tags,'C_PRBS'));
f = figure('Position',[60 60 950 700],'Color','w');
for j = 1:min(4,numel(idx))
    d = D{idx(j)}; ds = 2;
    t=d.t(1:ds:end); u=d.u(1:ds:end);
    x=d.x(1:ds:end); th=d.th(1:ds:end);
    q = sim_nonlin(t,u,[x(1);th(1);0;0], ...
        [PR.Mp PR.beq PR.ku PR.Fk], sgn, P);
    subplot(4,2,2*j-1);
    plot(t,1e3*x,'Color',[.6 .6 .6],'LineWidth',lw); hold on; grid on;
    plot(t,1e3*q(:,1),'r-','LineWidth',lw);
    ylabel('x [mm]'); ylim(1e3*max(abs(x))*[-1.3 1.3]);
    title(sprintf('%s (model |x| = %.1f m, di luar skala)', ...
        strrep(d.tag,'_','\_'), R.C3.run(j).xmax_sim),'FontSize',fsLab-1);
    subplot(4,2,2*j);
    plot(t,th,'Color',[.6 .6 .6],'LineWidth',lw); hold on; grid on;
    plot(t,q(:,2),'r-','LineWidth',lw);
    ylabel('\theta [rad]'); title(sprintf('model vs data, fit \\theta %.0f%%', ...
        R.C3.run(j).fitpct_th),'FontSize',fsLab-1);
    if j==min(4,numel(idx)), xlabel('t [s]'); end
end
print(f,'-dpng','-r150',fullfile(cfg.figDir,'fig3_C3.png')); close(f);

% ---- Gambar 4: F1 RUN ----
idx = find(contains(tags,'UJI_RUN'));
f = figure('Position',[60 60 950 420],'Color','w');
subplot(1,2,1);
for j = 1:numel(idx)
    d = D{idx(j)}; fs=d.fs; u=d.u; x=d.x; t=d.t;
    v = gradient(movmean(x,5),1/fs);
    plot(t-t(find(abs(u)>0.05,1)), v, 'LineWidth',lw); hold on;
end
grid on; xlabel('t sejak duty aktif [s]'); ylabel('v [m/s]');
legend(arrayfun(@(k) sprintf('duty %.2f',max(abs(D{idx(k)}.u))), ...
    1:numel(idx),'UniformOutput',false),'Location','northwest','FontSize',8);
title('Uji F1: kecepatan cart','FontSize',fsLab);
subplot(1,2,2);
plot([R.F1.run.duty],[R.F1.run.a0_motion],'o','MarkerSize',7,'LineWidth',1.5); hold on;
plot([R.F1.run.duty],[R.F1.run.a0],'s','MarkerSize',6);
xd = linspace(0.7,1.05,20);
plot(xd, R.F1.slope*(xd-R.F1.u0),'r-','LineWidth',1.2);
grid on; xlabel('|u| [duty]'); ylabel('a(0) [m/s^2]');
legend('a(0) setelah breakaway','a(0) protokol','regresi linier', ...
    'Location','northwest','FontSize',8);
title(sprintf('a(0) = %.2f(u - %.3f), R^2=%.3f',R.F1.slope,R.F1.u0,R.F1.R2), ...
    'FontSize',fsLab);
print(f,'-dpng','-r150',fullfile(cfg.figDir,'fig4_F1.png')); close(f);

% ---- Gambar 5: F2 RAMP ----
idx = find(contains(tags,'UJI_RAMP'));
f = figure('Position',[60 60 900 480],'Color','w');
for j = 1:numel(idx)
    d = D{idx(j)}; fs=d.fs;
    v = gradient(movmean(d.x,5),1/fs);
    subplot(numel(idx),1,j);
    plot(d.t,d.u,'b','LineWidth',lw); hold on; grid on;
    plot(d.t,v,'r','LineWidth',lw);
    ylabel('u, v'); legend('u [duty]','v [m/s]','Location','northwest','FontSize',7);
    title(strrep(d.tag,'_','\_'),'FontSize',fsLab-1); xlim([0 d.t(end)]);
end
xlabel('t [s]');
print(f,'-dpng','-r150',fullfile(cfg.figDir,'fig5_F2.png')); close(f);

% ---- Gambar 6: F5 COAST ----
idx = find(contains(tags,'UJI_coast'));
f = figure('Position',[60 60 900 380],'Color','w');
for j = 1:numel(idx)
    d = D{idx(j)}; fs=d.fs;
    vs = gradient(movmean(d.x,5),1/fs);
    as = gradient(movmean(vs,9),1/fs);
    m = abs(d.u) < 0.02 & abs(vs) > 0.02;
    subplot(1,2,j);
    plot(abs(vs(m)),abs(as(m)),'.','MarkerSize',8); hold on; grid on;
    vv = linspace(0,max(abs(vs(m))),20);
    plot(vv, R.F5.run(j).beq/PR.Mp*vv + R.F5.run(j).Fk/PR.Mp,'r-','LineWidth',1.2);
    xlabel('|v| [m/s]'); ylabel('|a| [m/s^2]');
    title(sprintf('%s — Fk=%.2f N, beq=%.2f', strrep(d.tag,'_','\_'), ...
        R.F5.run(j).Fk, R.F5.run(j).beq),'FontSize',fsLab-1);
end
print(f,'-dpng','-r150',fullfile(cfg.figDir,'fig6_F5.png')); close(f);

% ---- Gambar 7: F3/F4 PULSES & PDM ----
idx = find(contains(tags,'UJI_PULSES') | contains(tags,'UJI_PDM') | ...
    contains(tags,'UJI_REF'));
f = figure('Position',[60 60 950 700],'Color','w');
for j = 1:numel(idx)
    d = D{idx(j)};
    subplot(numel(idx),2,2*j-1); plot(d.t,d.u,'LineWidth',lw); grid on;
    ylabel('u'); title(strrep(d.tag,'_','\_'),'FontSize',fsLab-2);
    subplot(numel(idx),2,2*j); plot(d.t,1e3*d.x,'LineWidth',lw); grid on;
    ylabel('x [mm]');
end
xlabel('t [s]');
print(f,'-dpng','-r150',fullfile(cfg.figDir,'fig7_F3F4.png')); close(f);
end


%% ---------------- Simpan ----------------
function simpan_hasil(R, cfg)
save(fullfile(cfg.outDir,'hasil_analisis.mat'),'R');
txt = jsonencode(R,'PrettyPrint',true);
fid = fopen(fullfile(cfg.outDir,'hasil_analisis.json'),'w');
if fid < 0, warning('Tidak bisa menulis JSON'); return; end
fwrite(fid,txt); fclose(fid);
end


function tulis_ringkasan(R, cfg)
% Ringkasan teks datar untuk transkripsi cepat ke laporan.
fid = fopen(fullfile(cfg.outDir,'ringkasan.txt'),'w');
if fid < 0, return; end
P = R.param;
fprintf(fid,'RINGKASAN HASIL ANALISIS PARAMETER\n');
fprintf(fid,'================================\n\n');
fprintf(fid,'Langkah A (terukur): m=%.3f kg, M=%.3f kg, l=%.3f m, L=%.3f m, g=%.2f\n', ...
    P.m,P.M,P.l,0.32,P.g);
fprintf(fid,'Langkah B: Jp=%.6f kg.m^2 (sd %.6f), Bth=%.6f N.m.s/rad, T=%.4f s\n', ...
    P.Jp,R.B.avg.Jp_sd,P.Bth,R.B.avg.T);
fprintf(fid,'  linear: Jp=%.6f, Bth=%.6f; Tk=%.5f N.m\n', ...
    P.Jp_lin,P.Bth_lin,P.Tk);
fprintf(fid,'C2: tau0=%.4f s, tau1=%.4f s, Kv0=%.3f, beq=%.2f, Mc=%.3f, Mp=%.3f, ku=%.2f (R2 %.3f)\n', ...
    R.C2.tau0,R.C2.tau1,R.C2.Kv0,R.C2.beq,R.C2.Mc,R.C2.Mp,R.C2.ku,R.C2.R2_med);
fprintf(fid,'C3: Mp=%.4f (tetap) beq=%.2f+-%.2f ku=%.2f+-%.2f Fk=%.2f+-%.2f\n', ...
    R.C3.Mp,R.C3.beq,R.C3.beq_sd,R.C3.ku,R.C3.ku_sd,R.C3.Fk,R.C3.Fk_sd);
fprintf(fid,'  R2 per run: '); fprintf(fid,'%.3f ', [R.C3.run.R2x]); fprintf(fid,'\n');
fprintf(fid,'F1: slope=%.3f 1/(duty.s), u0=%.3f, R2=%.3f, ku_est=%.2f, Fs=%.2f\n', ...
    R.F1.slope,R.F1.u0,R.F1.R2,R.F1.ku_est,R.F1.Fs_est);
fprintf(fid,'F2: u_break +x=%.3f, -x=%.3f, asim=%.1f%%, Fs=%.2f N\n', ...
    R.F2.u_break_pos,R.F2.u_break_neg,R.F2.asym_pct,R.F2.Fs_est);
fprintf(fid,'F3:\n');
for k=1:numel(R.F3.run)
    r=R.F3.run(k);
    fprintf(fid,'  duty %.2f q=%.2f v=%.4f dx=%.1f mm %.3f mm/pulsa\n', ...
        r.duty,r.q,r.v_mean,r.dx_mm,r.mm_per_pulse);
end
fprintf(fid,'F4: q=0.30 v_PDM=%.4f v_RUN=%.4f | q=0.50 v_PDM=%.4f v_RUN=%.4f\n', ...
    R.F4.v_pdm(1),R.F4.v_run(1),R.F4.v_pdm(2),R.F4.v_run(2));
fprintf(fid,'F5: beq=%.2f, Fk=%.2f, R2=%.3f (beq rentang %.2f..%.2f)\n', ...
    R.F5.beq_all,R.F5.Fk_all,R.F5.R2_all, ...
    min([R.F5.run.beq]),max([R.F5.run.beq]));
fprintf(fid,'\nPARAMETER FINAL\n');
fprintf(fid,'  Mp   = %.4f kg   (timbangan M+m)\n', R.param.Mp);
fprintf(fid,'  Jp   = %.6f kg.m^2\n', R.param.Jp);
fprintf(fid,'  Bth  = %.6f N.m.s/rad\n', R.param.Bth);
fprintf(fid,'  ku   = %.3f N/duty\n', R.param.ku);
fprintf(fid,'  Fs   = %.3f N (u0 = %.3f duty)\n', R.param.Fs, R.param.u0);
fprintf(fid,'  Fk   = %.3f N\n', R.param.Fk);
fprintf(fid,'  beq  = %.2f N.s/m (lemah)\n', R.param.beq);
fprintf(fid,'Validasi C3 (final): '); fprintf(fid,'%.1f%% ', [R.valid.run.fitpct_x]); fprintf(fid,'\n');
fprintf(fid,'Validasi theta (final): '); fprintf(fid,'%.1f%% ', [R.valid.run.fitpct_th]); fprintf(fid,'\n');
fclose(fid);
end


function s = ternary(c,a,b)
if c, s=a; else, s=b; end
end
