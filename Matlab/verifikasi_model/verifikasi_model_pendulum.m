%% VERIFIKASI_MODEL_PENDULUM
% Verifikasi model inverted pendulum pada cart TANPA kontroler (open-loop):
% model nonlinier dan hasil linearisasi di sekitar posisi upright.
%
% EL4031 Sistem Kendali Multivariabel - Tugas Besar Kit 2
%
% Konvensi (dokumen penurunan model):
%   theta : sudut dari vertikal BAWAH; 0 = menggantung, pi = upright
%   phi   : simpangan dari upright, phi = theta - pi
%   z     : state [x; phi; xdot; phidot]
%   u     : duty motor (-1..1), gaya aktuator F = ku*u
%
% Parameter plant: nilai yang dipakai dokumen dan firmware, TIDAK difit ulang
%   di sini. Sumber nilai: Analisis_Parameter_Model_Pendulum_old-v1.docx
%   Tabel 1, Tabel 12, dan §6.3, disamakan dengan default parameter firmware
%   Program-(Code)/Swing-Up-Kit-Pendulum/esp32_swingup/esp32_swingup.ino
%   (angka penuh sebelum pembulatan dokumen). vs = ws = 0,02 (Lampiran D).
%
% Keluaran: hasil/verifikasi_model.mat, hasil/ringkasan_verifikasi.txt,
%   hasil/fig/fig1..fig7*.png
%
% Jalankan dari folder Matlab\verifikasi_model:
%   matlab -batch "verifikasi_model_pendulum"
% Dependensi: MATLAB dasar + ../parameter_plant.m (parameter plant bersama).
%   Diuji pada R2024b.
% =========================================================================

clear; close all; clc;

%% 0. KONFIGURASI
here = fileparts(mfilename('fullpath'));
if isempty(here), here = pwd; end
addpath(fileparts(here));   % parameter_plant.m ada di folder Matlab
cfg.outDir = fullfile(here,'hasil');
cfg.figDir = fullfile(cfg.outDir,'fig');
if ~exist(cfg.outDir,'dir'), mkdir(cfg.outDir); end
if ~exist(cfg.figDir,'dir'), mkdir(cfg.figDir); end
cfg.dt    = 1e-3;      % langkah integrasi nominal RK4 [s]
cfg.dtRef = 3.125e-4;  % langkah referensi uji konvergensi [s]
cfg.fig   = true;

diaryFile = fullfile(cfg.outDir,'ringkasan_verifikasi.txt');
if exist(diaryFile,'file'), delete(diaryFile); end
diary(diaryFile); diary on;

%% 1. PARAMETER
% Nilai plant diambil dari satu sumber bersama (Matlab/parameter_plant.m):
%   Analisis_Parameter_Model_Pendulum_old-v1.docx Tabel 1/12, §5.1, §6.3,
%   disamakan dengan default parameter esp32_swingup.ino.
% Tidak ada nilai yang ditulis ulang di skrip ini.
P = parameter_plant();
u0_lap = 0.699;        % u0 dokumen (Tabel 1); Fs/ku = 0,6993

% Varian gesekan: mdl0 = nominal (beq,Bth saja), mdlF = lengkap, mdlT = poros saja
mdl0 = struct('fric',false,'fricPivot',false);
mdlF = struct('fric',true, 'fricPivot',true);
mdlT = struct('fric',false,'fricPivot',true);

%% 2. LINEARISASI: matriks state-space
% z_dot = A z + B u; A,B mengikuti dokumen bagian 8.3 dan 9.
[A,B] = mat_lin(P);
Cm = [1 0 0 0; 0 1 0 0];      % y = [x; phi]
Dm = [0; 0];

%% 3. JUDUL
fprintf('=================================================================\n');
fprintf(' VERIFIKASI MODEL INVERTED PENDULUM TANPA KONTROLER\n');
fprintf(' EL4031 Sistem Kendali Multivariabel - Tugas Besar Kit 2\n');
fprintf('=================================================================\n');
fprintf(' Konvensi : theta dari vertikal bawah, upright theta = pi\n');
fprintf('            phi = theta - pi, z = [x; phi; xdot; phidot]\n');
fprintf(' Parameter: dokumen old-v1 / firmware (tidak difit ulang di sini)\n');
fprintf(' Waktu    : %s\n', char(datetime('now','Format','yyyy-MM-dd HH:mm:ss')));
fprintf('=================================================================\n');

CHK = struct('name',{},'pass',{},'detail',{},'value',{});

%% [1] PARAMETER DAN MATRIKS LINEAR
fprintf('\n[1] PARAMETER DAN MATRIKS LINEAR\n');
CHK = cek(CHK,'C1.1 Delta = Mp*Jp-(ml)^2 > 0', P.Delta > 0, ...
    sprintf('Delta = %.6e kg^2.m^2',P.Delta), P.Delta);
u0 = P.Fs/P.ku;
CHK = cek(CHK,'C1.2 u0 = Fs/ku konsisten dengan laporan', ...
    abs(u0-u0_lap) < 1e-3, sprintf('u0 = %.4f (laporan %.4f)',u0,u0_lap), u0);
devJp = 100*(P.Jp-P.Jp_rod)/P.Jp_rod;
fprintf('    [INFO] Jp = %.6e kg.m^2; batang homogen mL^2/3 = %.6e (selisih %+.1f%%)\n', ...
    P.Jp, P.Jp_rod, devJp);
fprintf('    [INFO] Mp = %.3f kg (M+m = %.3f); Jm/r^2 diabaikan\n', P.Mp, P.M+P.m);
fprintf('    [INFO] Fk = %.3f N, beq = %.3f N.s/m, Fs = %.3f N\n', P.Fk, P.beq, P.Fs);
fprintf('    [INFO] Gesek poros: Tk = %.4e N.m, ws = %.3f rad/s ', P.Tk, P.ws);
fprintf('(Tk/ws = %.4f N.m.s/rad)\n', P.Tk/P.ws);

% C1.3: nilai parameter harus sama dengan nilai dokumen (Tabel 1/12, §6.3).
% Batas 0,5% hanya menampung pembulatan dokumen (mis. ku 5,67 vs 5,6726).
docRef = struct('Jp',5.844e-3,'Bth',1.938e-4,'Tk',1.517e-3,'ku',5.67, ...
                'Fk',2.24,'beq',0.970,'Fs',3.97,'Mp',0.495, ...
                'vs',0.02,'ws',0.02);
nmPar  = fieldnames(docRef);
devDoc = zeros(numel(nmPar),1);
for k = 1:numel(nmPar)
    devDoc(k) = abs(P.(nmPar{k})/docRef.(nmPar{k}) - 1);
end
[kDev,kMax] = max(devDoc);
CHK = cek(CHK,'C1.3 Parameter = dokumen old-v1 (< 0,5%, pembulatan)', ...
    kDev < 5e-3, sprintf('selisih rel. terbesar %.2e pada %s',kDev,nmPar{kMax}), kDev);

fprintf('\n    State-space linear z = [x; phi; xdot; phidot] (z_dot = A z + B u):\n');
fprintf('      A =\n'); fprintf('        %+10.5f %+10.5f %+10.5f %+10.5f\n', A.');
fprintf('      B = [%+.5f; %+.5f; %+.5f; %+.5f]\n', B);
fprintf('      C = [x; phi] =\n'); fprintf('        %+10.5f %+10.5f %+10.5f %+10.5f\n', Cm.');
fprintf('      D = [%+.1f; %+.1f]\n', Dm);

%% [2] VERIFIKASI RUMUS LINEARISASI
fprintf('\n[2] VERIFIKASI RUMUS LINEARISASI\n');

% Benchmark angka dokumen bagian 11.4 (M=0,5; m=0,2; b=0,1; I=0,006; l=0,3)
Pb = struct();
Pb.Mp = 0.7;  Pb.ml = 0.06;  Pb.mgl = 0.2*9.8*0.3;
Pb.Jp = 0.006 + 0.2*0.3^2;   % Jp thd poros = 0.024 kg.m^2
Pb.beq = 0.1; Pb.Bth = 0;    Pb.ku = 1;
Pb.Delta = Pb.Mp*Pb.Jp - Pb.ml^2;
[Ab,Bb] = mat_lin(Pb);
Aref = [0 0 1 0; 0 0 0 1; 0 2.6727 -0.1818 0; 0 31.1818 -0.4545 0];
Bref = [0; 0; 1.8182; 4.5455];
errBm = max(abs([Ab-Aref, Bb-Bref]),[],'all');
CHK = cek(CHK,'C2.1 Benchmark dokumen (M=0,5; m=0,2; I=0,006; l=0,3)', ...
    errBm < 5e-4, sprintf('max|selisih| = %.2e (acuan 4 desimal)',errBm), errBm);

% A,B analitik vs Jacobian complex-step model nonlinier di upright
[Anum,Bnum] = jac_cs(P,zeros(4,1),mdl0);
errJ = max(abs([Anum-A, Bnum-B]),[],'all');
CHK = cek(CHK,'C2.2 Jacobian numerik = A,B analitik (upright)', ...
    errJ < 1e-9, sprintf('max|selisih| = %.2e',errJ), errJ);

%% [3] ANALISIS KUTUB (model linear tanpa gesek Coulomb)
fprintf('\n[3] ANALISIS KUTUB MODEL LINEAR (tanpa gesek Coulomb)\n');
poles_up = eig(A);
tulis_kutub('upright',poles_up);

Pa = P; Pa.beq = 0; Pa.Bth = 0;
[Aund,~] = mat_lin(Pa);
pund = eig(Aund);
pu = pund(abs(real(pund)) > 1e-6);
lam_th = sqrt(P.Mp*P.mgl/P.Delta);
errLam = abs(abs(real(pu(1)))-lam_th)/lam_th;
CHK = cek(CHK,'C3.1 Kutub tak teredam = +-sqrt(Mp*mgl/Delta)', errLam < 1e-6, ...
    sprintf('|Re| = %.6f vs %.6f rad/s (galat %.1e)',abs(real(pu(1))),lam_th,errLam), errLam);
CHK = cek(CHK,'C3.2 Upright tidak stabil (ada kutub Re > 0)', ...
    max(real(poles_up)) > 0, sprintf('max Re = %+.4f 1/s (tau = %.3f s)', ...
    max(real(poles_up)),1/max(real(poles_up))), max(real(poles_up)));

% Hanging: Jacobian nonlinier pada z = [0; -pi; 0; 0]
zHang = [0; -pi; 0; 0];
[Ah0,~] = jac_cs(Pa,zHang,mdl0);
ph0 = eig(Ah0);
ph0 = ph0(abs(imag(ph0)) > 1e-6);
if isempty(ph0)
    ws = NaN; errW = inf;
else
    ws = abs(imag(ph0(1)));
    errW = abs(ws-lam_th)/lam_th;
end
CHK = cek(CHK,'C3.3 Hanging stabil & frekuensi = sqrt(Mp*mgl/Delta)', ...
    max(real(ph0)) < 1e-6 && errW < 1e-3, ...
    sprintf('max Re = %.2e, omega = %.6f vs %.6f rad/s',max(real(ph0)),ws,lam_th), errW);

[AhL,~] = jac_cs(P,zHang,mdl0);
poles_hang_lin = eig(AhL);
tulis_kutub('hanging',poles_hang_lin);
poles_hang_undamped = ph0;

% Informasi saja: kutub upright bila gesek Coulomb halus ikut aktif
[AfD,BfD] = jac_cs(P,zeros(4,1),mdlF);
poles_up_fric = eig(AfD);
fprintf('    [INFO] Kutub upright dengan gesek Coulomb (Fk+Tk): max Re = %+.4f 1/s ', ...
    max(real(poles_up_fric)));
fprintf('(nominal %+.4f)\n', max(real(poles_up)));
errJf = max(abs([AfD-A, BfD-B]),[],'all');
fprintf('    [INFO] A,B nominal tidak memuat Fk/Tk (dokumen bagian 7.1);\n');
fprintf('           Jacobian dengan gesek aktif menyimpang %.2e dari A,B.\n',errJf);

%% [4] PERBANDINGAN NONLINIER vs LINEAR
fprintf('\n[4] PERBANDINGAN NONLINIER vs LINEAR (tanpa gesek Coulomb)\n');
amps   = [0.01 0.05 0.20];   % phi_0 [rad]
Tcmp   = 0.15;               % horizon pendek [s]
rerr   = zeros(1,numel(amps));
tcmp   = [];
ZnlC   = cell(1,numel(amps));
ZliC   = cell(1,numel(amps));
for j = 1:numel(amps)
    z0 = [0; amps(j); 0; 0];
    [tcmp, ZnlC{j}] = sim_nonlin(P,z0,@(tt) 0,Tcmp,cfg.dt,mdl0);
    [~,    ZliC{j}] = sim_lin(A,B,z0,@(tt) 0,Tcmp,cfg.dt);
    rerr(j) = max(abs(ZnlC{j}(:,2)-ZliC{j}(:,2))) / max(abs(ZnlC{j}(:,2)));
end
z0 = [0; 1e-3; 0; 0];  Tu = 0.4;
[tu, Znu] = sim_nonlin(P,z0,@(tt) 0,Tu,cfg.dt,mdl0);
[~,  Zlu] = sim_lin(A,B,z0,@(tt) 0,Tu,cfg.dt);
rerr_u = max(abs(Znu(:,2)-Zlu(:,2))) / max(abs(Znu(:,2)));
labAmp = arrayfun(@(a) sprintf('%6.0f',1e3*a),amps,'UniformOutput',false);
fprintf('    phi0[mrad] : %8s %8s %8s | 1 (uji halus)\n', labAmp{:});
fprintf('    galat rel. : %8.2e %8.2e %8.2e | %.2e\n', rerr, rerr_u);
ratio = rerr(3)/rerr(1);
CHK = cek(CHK,'C4.1 Galat nonlinier-linear < 0,1% pada phi0=1 mrad', ...
    rerr_u < 1e-3, sprintf('galat = %.2e',rerr_u), rerr_u);
CHK = cek(CHK,'C4.2 Galat tumbuh kuadratik thd amplitudo', ...
    ratio > 200 && ratio < 800, ...
    sprintf('rasio galat (200/10 mrad) = %.0f (teori ~400)',ratio), ratio);
fprintf('    [INFO] Linearisasi sah untuk |phi| kecil; galat ~ C*phi0^2.\n');

%% [5] KONSERVASI ENERGI (tanpa redaman & tanpa gesekan, u = 0)
fprintf('\n[5] KONSERVASI ENERGI (tanpa redaman & tanpa gesekan, u = 0)\n');
[te, Ze] = sim_nonlin(Pa,[0; -pi; 0; 2],@(tt) 0,5,cfg.dt,mdl0);
Ee = energi(Ze,P);
driftE = max(abs(Ee-Ee(1)))/abs(Ee(1));
CHK = cek(CHK,'C5.1 Energi total kekal (drift < 0,1%)', driftE < 1e-3, ...
    sprintf('drift maks = %.2e, E0 = %.5f J',driftE,Ee(1)), driftE);
fprintf('    [INFO] Uji ini memakai beq = Bth = 0 (sistem konservatif);\n');
fprintf('           redaman beq/Bth membuat energi turun monoton (bukan uji).\n');

%% [6] HUKUM GESEK CART
fprintf('\n[6] HUKUM GESEK CART\n');
vchk = [-1 -0.2 -1e-3 0 1e-3 0.2 1];
Fchk = P.Fk*tanh(vchk/P.vs);
symerr = max(abs(Fchk + Fchk(end:-1:1)));
CHK = cek(CHK,'C6.1 F(-v) = -F(v) dan |F| -> Fk (v >> vs)', ...
    symerr < 1e-12 && all(abs(Fchk(abs(vchk)>=0.2))/P.Fk - 1 < 1e-6), ...
    sprintf('asimetri = %.1e, F(1 m/s)/Fk = %.6f',symerr,Fchk(end)/P.Fk), symerr);
vsm = 1e-3;
slope = P.Fk/P.vs;
rlin = (P.Fk*tanh(vsm/P.vs)) / (slope*vsm);
CHK = cek(CHK,'C6.2 Linearisasi v->0: F = (Fk/vs)*v', abs(rlin-1) < 1e-3, ...
    sprintf('rasio = %.6f; Fk/vs = %.2f N.s/m',rlin,slope), rlin);
fprintf('    [INFO] Fk/vs = %.2f N.s/m jauh di atas beq = %.3f N.s/m;\n',slope,P.beq);
fprintf('           model linear dokumen TIDAK memuat gesek Coulomb, jadi\n');
fprintf('           linearisasi penuh di v=0 akan jauh lebih teredam.\n');

%% [7] PENGUATAN CART (open-loop, tanpa gesek Coulomb)
fprintf('\n[7] RESPONS CART TERHADAP DUTY (tanpa gesek Coulomb)\n');
uv = [0.005 0.01 0.02 0.05];
vss_th = P.ku*uv/P.beq;

% (a) kesetimbangan eksak z = [0; -pi; v_ss; 0] untuk u tetap
z0e = [0; -pi; 0; 0];
devss = zeros(size(uv));
for j = 1:numel(uv)
    z0e(3) = vss_th(j);
    [~, Zj] = sim_nonlin(P,z0e,@(tt) uv(j),5,cfg.dt,mdl0);
    devss(j) = max(abs(Zj(:,3)-vss_th(j)))/vss_th(j);
end
CHK = cek(CHK,'C7.1 v_ss = ku*u/beq adalah kesetimbangan eksak', ...
    max(devss) < 1e-9, sprintf('simpangan rel. maks = %.1e (5 s)',max(devss)), max(devss));

% (b) step duty dari keadaan diam
vss_sim = zeros(size(uv));
tv = []; Zv = [];
for j = 1:numel(uv)
    [tj, Zj] = sim_nonlin(P,[0; -pi; 0; 0],@(tt) uv(j),8,cfg.dt,mdl0);
    n1 = max(1,round(0.9*numel(tj)));
    vss_sim(j) = mean(Zj(n1:end,3));
    if j == 2, tv = tj; Zv = Zj; end
end
errv = max(abs(vss_sim-vss_th)./abs(vss_th));
labU = arrayfun(@(x) sprintf('%9.3f',x),uv,'UniformOutput',false);
fprintf('    u[duty]  : %9s %9s %9s %9s\n', labU{:});
fprintf('    v_ss sim : %9.4f %9.4f %9.4f %9.4f m/s\n', vss_sim);
fprintf('    v_ss teori ku*u/beq: %9.4f %9.4f %9.4f %9.4f m/s\n', vss_th);
CHK = cek(CHK,'C7.2 v akhir step mendekati v_ss (< 0,1%)', errv < 1e-3, ...
    sprintf('galat rel. maks = %.1e (osilasi sisa pendulum)',errv), errv);

%% [8] KONVERGENSI INTEGRATOR RK4
fprintf('\n[8] KONVERGENSI INTEGRATOR RK4\n');
dtv = [1.25e-3 2.5e-3 5e-3 1e-2];
T8  = 1;  z0i = [0; -pi; 0; 2];
[~, Zr] = sim_nonlin(P,z0i,@(tt) 0,T8,cfg.dtRef,mdl0);
phi_ref = Zr(end,2);
errv_dt = zeros(size(dtv));
for j = 1:numel(dtv)
    [~, Zj] = sim_nonlin(P,z0i,@(tt) 0,T8,dtv(j),mdl0);
    errv_dt(j) = abs(Zj(end,2)-phi_ref);
end
pfit = polyfit(log(dtv),log(errv_dt),1);
order = pfit(1);
CHK = cek(CHK,'C8.1 Orde konvergensi RK4 ~ 4', order > 3.5 && order < 4.5, ...
    sprintf('orde terestimasi = %.2f',order), order);
[~, Z1] = sim_nonlin(P,z0i,@(tt) 0,2,1e-3,mdl0);
[~, Z2] = sim_nonlin(P,z0i,@(tt) 0,2,2.5e-4,mdl0);
Z2s = Z2(1:4:end,:);                       % selaraskan grid 1 ms
dconv = max(abs(Z1(:,2)-Z2s(:,2)));
CHK = cek(CHK,'C8.2 Hasil dt=1 ms vs dt=0,25 ms sama (< 1e-4 rad)', ...
    dconv < 1e-4, sprintf('max|selisih phi| = %.2e rad',dconv), dconv);

%% [9] TORSI GESEK KERING POROS (Tk)
fprintf('\n[9] TORSI GESEK KERING POROS (Tk = %.4e N.m, ws = %.3f rad/s)\n', ...
    P.Tk, P.ws);

% Hukum torsi gesek poros
wchk = [-1 -0.2 -1e-3 0 1e-3 0.2 1];
Fchk_t = P.Tk*tanh(wchk/P.ws);
symerr_t = max(abs(Fchk_t + Fchk_t(end:-1:1)));
CHK = cek(CHK,'C9.1 Torsi poros simetris dan |T| -> Tk (|w| >> ws)', ...
    symerr_t < 1e-12 && all(abs(Fchk_t(abs(wchk)>=0.2))/P.Tk - 1 < 1e-6), ...
    sprintf('asimetri = %.1e, T(1 rad/s)/Tk = %.6f',symerr_t,Fchk_t(end)/P.Tk), symerr_t);
wsm = 1e-3;
rslope = (P.Tk*tanh(wsm/P.ws)) / ((P.Tk/P.ws)*wsm);
CHK = cek(CHK,'C9.2 Linearisasi w->0: T = (Tk/ws)*w', abs(rslope-1) < 1e-3, ...
    sprintf('rasio = %.6f; Tk/ws = %.4f N.m.s/rad',rslope,P.Tk/P.ws), rslope);
fprintf('    [INFO] Tk/ws = %.4f N.m.s/rad vs Bth = %.2e -> rasio %.0f;\n', ...
    P.Tk/P.ws, P.Bth, (P.Tk/P.ws)/P.Bth);
fprintf('           angka ini artefak regularisasi tanh, bukan linearisasi fisik.\n');

% Redaman osilasi bebas oleh Tk (hanya Tk aktif)
A0 = 0.20;                      % amplitudo awal dari hanging [rad]
Tdec = 25;
Pt = Pa;                        % beq = Bth = 0: hanya gesek kering poros
[td, Zd] = sim_nonlin(Pt,[0; -pi+A0; 0; 0],@(tt) 0,Tdec,cfg.dt,mdlT);
[~,  Z0] = sim_nonlin(Pt,[0; -pi+A0; 0; 0],@(tt) 0,Tdec,cfg.dt,mdl0);
delta_d = Zd(:,2) + pi;         % simpangan dari hanging [rad]
delta_0 = Z0(:,2) + pi;
ipk = zeros(1,numel(td));
npk = 0;
for k = 2:numel(td)-1
    if abs(delta_d(k)) >= abs(delta_d(k-1)) && abs(delta_d(k)) > abs(delta_d(k+1)) ...
            && abs(delta_d(k)) > 0.02
        npk = npk + 1;
        ipk(npk) = k;
    end
end
ipk = ipk(1:npk);
Apk = abs(delta_d(ipk));
tpk = td(ipk);
nA  = min(6,numel(Apk));
Apk = Apk(1:nA);  tpk = tpk(1:nA);
dA_sim = mean(-diff(Apk));
Am     = mean(Apk(1:end-1));
dA_th  = 2*P.Tk*Am/(P.mgl*sin(Am));   % Coulomb: turun amplitudo per 1/2 siklus
CHK = cek(CHK,'C9.3 Tk meredam ayunan: deltaA = 2*Tk/(mgl) per 1/2 siklus', ...
    abs(dA_sim/dA_th-1) < 0.08, ...
    sprintf('simulasi %.5f vs teori %.5f rad (galat %+.1f%%)', ...
    dA_sim,dA_th,100*(dA_sim/dA_th-1)), dA_sim);

% Dengan Tk pendulum berhenti; tanpa Tk tetap berayun
n1s  = numel(td)-round(1/cfg.dt);
rest = max(abs(Zd(n1s:end,4)));
amp0 = max(abs(delta_0(n1s:end)));
CHK = cek(CHK,'C9.4 Dengan Tk berhenti; tanpa Tk tetap berayun', ...
    rest < 1e-2 && amp0 > 0.1*A0, ...
    sprintf('|w| akhir = %.1e rad/s; amplitudo tanpa Tk = %.3f rad',rest,amp0), rest);

% Tk tidak mengubah kesetimbangan cart (torsi fungsi phidot)
z0e2 = [0; -pi; P.ku*0.05/P.beq; 0];
[~, Zt] = sim_nonlin(P,z0e2,@(tt) 0.05,5,cfg.dt,mdlT);
devT = max(abs(Zt(:,3)-z0e2(3)))/z0e2(3);
CHK = cek(CHK,'C9.5 Tk tidak mengubah kesetimbangan cart v_ss', ...
    devT < 1e-9, sprintf('simpangan rel. maks = %.1e (5 s, u=0,05)',devT), devT);

%% 10. GAMBAR
if cfg.fig
    lw = 1.2; fsL = 9;

    % Gambar 1: nonlinier vs linear + skala galat
    f = figure('Visible','off','Position',[60 60 980 380],'Color','w');
    subplot(1,2,1); hold on; grid on;
    clr = lines(numel(amps));
    hnl = gobjects(numel(amps),1);
    hln = gobjects(1,1);
    for j = 1:numel(amps)
        hnl(j) = plot(tcmp,ZnlC{j}(:,2),'-','Color',clr(j,:),'LineWidth',lw);
        hln    = plot(tcmp,ZliC{j}(:,2),'--','Color',clr(j,:),'LineWidth',1.0);
    end
    lab = arrayfun(@(a) sprintf('\\phi_0 = %d mrad (nonlinier)',1e3*a), ...
        amps,'UniformOutput',false);
    legend([hnl; hln], [lab, {'linear (putus-putus)'}], ...
        'Location','northwest','FontSize',7);
    xlabel('t [s]'); ylabel('\phi [rad]');
    title('Nonlinier (garis) vs linear (putus-putus)','FontSize',fsL);
    subplot(1,2,2); loglog(amps,rerr,'o-','LineWidth',lw); hold on; grid on;
    loglog(amps,rerr(1)*(amps/amps(1)).^2,'k--','LineWidth',1.0);
    xlabel('amplitudo awal \phi_0 [rad]'); ylabel('galat relatif maks');
    title('Galat ~ \phi_0^2 (linearisasi orde satu)','FontSize',fsL);
    legend('simulasi','acuan \propto \phi_0^2','Location','northwest','FontSize',7);
    print(f,'-dpng','-r150',fullfile(cfg.figDir,'fig1_nonlin_vs_lin.png')); close(f);

    % Gambar 2: peta kutub
    f = figure('Visible','off','Position',[60 60 620 460],'Color','w'); hold on; grid on;
    plot(real(poles_up),imag(poles_up),'rx','MarkerSize',10,'LineWidth',1.8);
    plot(real(poles_hang_lin),imag(poles_hang_lin),'bo', ...
        'MarkerSize',7,'LineWidth',1.4);
    xline(0,'k:'); yline(0,'k:');
    xlabel('Re(s) [1/s]'); ylabel('Im(s) [rad/s]');
    title('Kutub model linear: upright (x) vs hanging (o)','FontSize',fsL);
    legend({'upright','hanging'},'Location','northeast','FontSize',8);
    print(f,'-dpng','-r150',fullfile(cfg.figDir,'fig2_kutub.png')); close(f);

    % Gambar 3: energi + potret fase
    f = figure('Visible','off','Position',[60 60 900 360],'Color','w');
    subplot(1,2,1);
    plot(te,(Ee-Ee(1))/abs(Ee(1)),'LineWidth',lw); grid on;
    xlabel('t [s]'); ylabel('(E-E_0)/|E_0| [-]');
    title(sprintf('Drift energi maks %.1e (relatif)',driftE),'FontSize',fsL);
    subplot(1,2,2);
    plot(Ze(:,2)+pi,Ze(:,4),'LineWidth',1.0); grid on;
    xlabel('\delta = \phi + \pi [rad]'); ylabel('d\phi/dt [rad/s]');
    title('Potret fase pendulum (tanpa gesekan)','FontSize',fsL);
    print(f,'-dpng','-r150',fullfile(cfg.figDir,'fig3_energi.png')); close(f);

    % Gambar 4: hukum gesek
    f = figure('Visible','off','Position',[60 60 900 360],'Color','w');
    vg = linspace(-0.25,0.25,2001);
    subplot(1,2,1);
    plot(vg,P.Fk*tanh(vg/P.vs),'LineWidth',lw); hold on; grid on;
    yline(P.Fk,'k--'); yline(-P.Fk,'k--');
    xlabel('xdot [m/s]'); ylabel('F_{gesek} [N]');
    title(sprintf('F_k tanh(xdot/v_s), v_s = %.2f m/s',P.vs),'FontSize',fsL);
    legend('model','\pmF_k','Location','northwest','FontSize',7);
    subplot(1,2,2);
    vz = linspace(-5e-3,5e-3,501);
    plot(vz,P.Fk*tanh(vz/P.vs),'LineWidth',1.6); hold on; grid on;
    plot(vz,P.Fk/P.vs*vz,'r--','LineWidth',1.2);
    xlabel('xdot [m/s]'); ylabel('F_{gesek} [N]');
    title(sprintf('Linear v\\rightarrow0: F \\approx %.1f xdot',P.Fk/P.vs),'FontSize',fsL);
    legend('tanh','Fk/vs . xdot','Location','northwest','FontSize',7);
    print(f,'-dpng','-r150',fullfile(cfg.figDir,'fig4_gesek.png')); close(f);

    % Gambar 5: respons cart
    f = figure('Visible','off','Position',[60 60 900 360],'Color','w');
    subplot(1,2,1);
    plot(tv,Zv(:,3),'LineWidth',lw); hold on; grid on;
    yline(vss_th(2),'r--','v_{ss} teori');
    xlabel('t [s]'); ylabel('xdot [m/s]');
    title('Respons kecepatan cart untuk u = 0,01','FontSize',fsL);
    subplot(1,2,2);
    plot(uv,vss_sim,'o','MarkerSize',8,'LineWidth',1.5); hold on; grid on;
    plot(uv,vss_th,'k-','LineWidth',1.1);
    xlabel('u [duty]'); ylabel('v_{ss} [m/s]');
    title('v_{ss} = k_u u / b_{eq}','FontSize',fsL);
    legend('simulasi','teori','Location','northwest','FontSize',7);
    print(f,'-dpng','-r150',fullfile(cfg.figDir,'fig5_cart.png')); close(f);

    % Gambar 6: konvergensi integrator
    f = figure('Visible','off','Position',[60 60 620 420],'Color','w');
    loglog(dtv,errv_dt,'o-','LineWidth',1.4); hold on; grid on;
    ref = errv_dt(1)*(dtv/dtv(1)).^4;
    loglog(dtv,ref,'k--','LineWidth',1.0);
    xlabel('\Deltat [s]'); ylabel('|\phi(T) - \phi_{ref}(T)| [rad]');
    title(sprintf('Konvergensi RK4: orde \\approx %.2f',order),'FontSize',fsL);
    legend('simulasi','acuan \\propto \\Deltat^4','Location','southeast','FontSize',7);
    print(f,'-dpng','-r150',fullfile(cfg.figDir,'fig6_konvergensi.png')); close(f);

    % Gambar 7: torsi gesek poros + redaman ayunan
    f = figure('Visible','off','Position',[60 60 900 360],'Color','w');
    wg = linspace(-0.25,0.25,2001);
    subplot(1,2,1);
    plot(wg,P.Tk*tanh(wg/P.ws),'LineWidth',lw); hold on; grid on;
    yline(P.Tk,'k--'); yline(-P.Tk,'k--');
    xlabel('phidot [rad/s]'); ylabel('T_{gesek poros} [N.m]');
    title(sprintf('T_k tanh(\\omega/\\omega_s), \\omega_s = %.2f rad/s',P.ws),'FontSize',fsL);
    legend('model','\pmT_k','Location','northwest','FontSize',7);
    subplot(1,2,2);
    plot(td,delta_d,'LineWidth',1.0); hold on; grid on;
    plot(td,delta_0,'--','LineWidth',1.0);
    xlabel('t [s]'); ylabel('\delta = \phi + \pi [rad]');
    title('Ayunan bebas: dengan T_k (garis) vs tanpa (putus-putus)','FontSize',fsL);
    legend('dengan T_k','tanpa T_k','Location','northeast','FontSize',7);
    print(f,'-dpng','-r150',fullfile(cfg.figDir,'fig7_torsi_poros.png')); close(f);
end

%% 11. SIMPAN
V = struct();
V.tanggal = char(datetime('now','Format','yyyy-MM-dd HH:mm:ss'));
V.P = P;
V.A = A; V.B = B; V.C = Cm; V.D = Dm;
V.chk = CHK;
V.poles_upright = poles_up;
V.poles_hanging = poles_hang_lin;
V.poles_upright_fric = poles_up_fric;
V.lam_th = lam_th;
V.rel_err_amp = rerr; V.amps = amps; V.rel_err_1mrad = rerr_u;
V.energy_drift = driftE;
V.vss_sim = vss_sim; V.vss_th = vss_th; V.dev_equilibrium = devss;
V.integrator_order = order; V.dt_err = errv_dt; V.dt_list = dtv;
V.Tk = P.Tk; V.ws = P.ws;
V.torsi_poros_slope = P.Tk/P.ws;
V.decay_per_halfcycle_sim = dA_sim;
V.decay_per_halfcycle_th = dA_th;
V.amp_peaks = Apk; V.peak_times = tpk;
V.rest_speed = rest;
V.catatan = ['Model open-loop; Fs tidak dimodelkan kontinu; Coulomb halus ' ...
    'Fk*tanh(xdot/vs) pada cart dan Tk*tanh(phidot/ws) pada poros; ' ...
    'konvensi theta dari vertikal bawah.'];
save(fullfile(cfg.outDir,'verifikasi_model.mat'),'V');

%% 12. RINGKASAN
nPass = sum([CHK.pass]);
nFail = numel(CHK) - nPass;
fprintf('\n=================================================================\n');
fprintf(' RINGKASAN VERIFIKASI: %d LULUS, %d GAGAL (dari %d pemeriksaan)\n', ...
    nPass, nFail, numel(CHK));
fprintf('=================================================================\n');
for k = 1:numel(CHK)
    if CHK(k).pass, tag = 'LULUS'; else, tag = 'GAGAL'; end
    fprintf('  [%s] %s\n', tag, CHK(k).name);
end
fprintf('\n Berkas keluaran: %s\n', cfg.outDir);
if nFail == 0
    fprintf(' Status: SEMUA PEMERIKSAAN LULUS\n');
else
    fprintf(' Status: ADA PEMERIKSAAN YANG GAGAL - periksa detail di atas\n');
end
fprintf('=================================================================\n');
diary off;


%% =====================================================================
%% FUNGSI LOKAL
%% =====================================================================

%% ---------------------- MODEL NONLINIER ------------------------------
% Dokumen bagian 7 dan 7.1, dalam koordinat phi = theta - pi:
%   D(phi)*[xdd; phidd] = h(phi,xdot,phidot,u)
%   D   = [Mp, -ml*cos(phi); -ml*cos(phi), Jp]
%   h1  = ku*u - beq*xdot - Fk*tanh(xdot/vs) - ml*sin(phi)*phidot^2
%   h2  = -Bth*phidot - Tk*tanh(phidot/ws) + mgl*sin(phi)
function dz = f_nonlin(z,u,P,mdl)
c = cos(z(2)); s = sin(z(2));
Ff = 0;  Fp = 0;
if mdl.fric
    Ff = P.Fk*tanh(z(3)/P.vs);
end
if mdl.fricPivot
    Fp = P.Tk*tanh(z(4)/P.ws);
end
D = [P.Mp, -P.ml*c; -P.ml*c, P.Jp];
h = [P.ku*u - P.beq*z(3) - Ff - P.ml*s*z(4)^2;
     -P.Bth*z(4) - Fp + P.mgl*s];
acc = D\h;
dz = [z(3); z(4); acc(1); acc(2)];
end

%% ------------------------- LINEARISASI -------------------------------
% Dokumen bagian 8.3 dan 9: A,B di sekitar upright (phi = 0),
% Delta = Mp*Jp - (ml)^2. Fk dan Tk tidak dilinearisasi (bagian 7.1).
function [A,B] = mat_lin(P)
D = P.Delta;
A = [0 0 1 0;
     0 0 0 1;
     0  P.ml*P.mgl/D, -P.Jp*P.beq/D, -P.ml*P.Bth/D;
     0  P.Mp*P.mgl/D, -P.ml*P.beq/D, -P.Mp*P.Bth/D];
B = [0; 0; P.Jp*P.ku/D; P.ml*P.ku/D];
end

%% ------------------------ UTILITAS -----------------------------------

function [Acs,Bcs] = jac_cs(P,z0,mdl)
% Jacobian df/dz dan df/du dengan complex-step (akurasi mesin).
hcs = 1e-20;
Acs = zeros(4);
for j = 1:4
    dzv = zeros(4,1);  dzv(j) = 1i*hcs;
    Acs(:,j) = imag(f_nonlin(z0+dzv,0,P,mdl))/hcs;
end
Bcs = imag(f_nonlin(z0,1i*hcs,P,mdl))/hcs;
end


function [t,Z] = sim_nonlin(P,z0,ufun,T,dt,mdl)
% Integrasi RK4 langkah tetap untuk model nonlinier.
n = round(T/dt) + 1;
t = (0:n-1).'*dt;
Z = zeros(n,4);
Z(1,:) = z0(:).';
for k = 1:n-1
    uk = ufun(t(k));
    zk = Z(k,:).';
    f1 = f_nonlin(zk,            uk,P,mdl);
    f2 = f_nonlin(zk+0.5*dt*f1,  uk,P,mdl);
    f3 = f_nonlin(zk+0.5*dt*f2,  uk,P,mdl);
    f4 = f_nonlin(zk+   dt*f3,   uk,P,mdl);
    Z(k+1,:) = (zk + dt/6*(f1+2*f2+2*f3+f4)).';
end
end


function [t,Z] = sim_lin(A,B,z0,ufun,T,dt)
% Integrasi eksak model linear (ZOH) lewat eksponensial matriks.
n = round(T/dt) + 1;
t = (0:n-1).'*dt;
M  = expm([A B; zeros(1,5)]*dt);
Ad = M(1:4,1:4);
Bd = M(1:4,5);
Z = zeros(n,4);
Z(1,:) = z0(:).';
for k = 1:n-1
    Z(k+1,:) = (Ad*Z(k,:).' + Bd*ufun(t(k))).';
end
end


function E = energi(z,P)
% Energi total (tanpa gesekan): T + V, theta = pi + phi.
E = 0.5*P.Mp*z(:,3).^2 ...
    - P.ml*cos(z(:,2)).*z(:,3).*z(:,4) ...
    + 0.5*P.Jp*z(:,4).^2 ...
    + P.mgl*(1+cos(z(:,2)));
end


function CHK = cek(CHK,name,pass,detail,value)
% Tambah satu pemeriksaan + cetak hasilnya.
k = numel(CHK) + 1;
CHK(k).name = name;
CHK(k).pass = logical(pass);
CHK(k).detail = detail;
CHK(k).value = value;
if pass, tag = 'LULUS'; else, tag = 'GAGAL'; end
fprintf('  [%s] %-56s %s\n',tag,name,detail);
end


function tulis_kutub(nama,p)
% Cetak kutub beserta redaman dan frekuensi alami.
fprintf('    Kutub %-8s:',nama);
for k = 1:numel(p)
    if abs(imag(p(k))) > 1e-9
        fprintf('  %+.3f%+.3fi',real(p(k)),imag(p(k)));
    else
        fprintf('  %+.3f',real(p(k)));
    end
end
fprintf('\n');
wn = abs(p);
zeta = -real(p)./max(wn,eps);
fprintf('      %-10s %10s %10s %8s %10s\n','','Re','Im','zeta','wn[rad/s]');
for k = 1:numel(p)
    fprintf('      %-10s %+10.4f %+10.4f %8.3f %10.4f\n','', ...
        real(p(k)),imag(p(k)),zeta(k),wn(k));
end
end
