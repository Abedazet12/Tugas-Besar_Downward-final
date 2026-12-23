%SIM_STICTION Simulasi plant ber-stiction dengan kontroler nominal (tanpa tahu stiction).
%
%   Tujuan: memprediksi perilaku cart pada mode balance bila plant nyata
%   memiliki gesek statis (Fs) dan Stribeck, sedangkan kontroler, observer
%   ELO/beda hingga, dan feedforward gesek memakai model nominal
%   parameter_plant.m yang hanya mengenal Fk*tanh(v/vs).
%
%   Plant (Ptrue): state machine stick-slip
%     - stick : xddot = 0, v = 0; gaya gesek statis yang diperlukan dihitung
%               dari kendala; lepas bila |F_req| > Fs (dead zone sejati).
%     - slip  : gesek kinetik Fk*tanh(v/veps), veps kecil (0,1 mm/s) supaya
%               mendekati Coulomb.
%   Kontroler: urutan langkah sama dengan swingup_core.cpp (estimator, LQR K,
%   feedforward Fk/ku*tanh(v/vs), saturasi |u| <= 1). Plant memakai gesek
%   nyata; model observer/feedforward tidak mengetahui Fs.
%
%   Keluaran: Matlab/stiction/hasil/sim_stiction.txt, .mat, .png
%   Jalankan : sim_stiction

clear; close all; clc;
here = fileparts(mfilename('fullpath'));
if isempty(here), here = pwd; end
root = fileparts(here);                 % folder Matlab
addpath(root);
addpath(fullfile(root,'bersama'), fullfile(root,'lqr'), ...
        fullfile(root,'swingup'), fullfile(root,'estimator'));
outDir = fullfile(here,'hasil');
if ~exist(outDir,'dir'), mkdir(outDir); end

P   = parameter_plant();                % model nominal (dipakai kontroler)
cfg = struct('Ts',2e-3,'xpc',P.xpc,'thpc',P.thpc,'Pff',P,'tau',0);
V   = varian_elo();
L   = cell(1,numel(V));
for i = 1:numel(V), [L{i},~] = elo_gain(P,V(i),cfg); end
S = load(fullfile(root,'lqr','hasil','desain_lqr.mat')); K = S.K;

% Plant nyata: dua rezim gesek yang sama-sama tidak diketahui kontroler.
Phw         = P;                         % (a) dead zone stiction sejati
Phw.fric    = 'stick';
Phw.veps    = 1e-4;      % penajam gesek kinetik [m/s]
Phw.vstick  = 2e-4;      % ambang deteksi berhenti [m/s]
Phw.nsub    = 4;         % sub-langkah 0,5 ms untuk resolusi stick-slip

Psm         = P;                         % (b) Stribeck halus (merayap)
Psm.fric    = 'smooth';
Psm.veps    = 5e-4;
Psm.vstr    = 0.020;
Psm.nsub    = 4;

z0   = [0; 0.04; 0; 0];
Tend = 60.0;

scen = { ...
  'nominal (tanh), ELO baku',    P,   'elo',1,'full'; ...
  'stiction, FD (EST 0)',        Phw, 'fd', 1,'full'; ...
  'stiction, ELO baku',          Phw, 'elo',1,'full'; ...
  'stiction, ELO cepat',         Phw, 'elo',2,'full'; ...
  'stiction, ELO halus',         Phw, 'elo',3,'full'; ...
  'stiction, ELO pos + vel FD',  Phw, 'elo_hyb',1,'full'; ...
  'Stribeck halus, FD (EST 0)',  Psm, 'fd', 1,'full'; ...
  'Stribeck halus, ELO baku',    Psm, 'elo',1,'full'; ...
};
nS = size(scen,1);
R  = cell(nS,1);
for s = 1:nS
    R{s} = sim_run(scen{s,2},P,L,K,cfg,z0,Tend,scen{s,3},scen{s,4},scen{s,5});
end

% ---------------------------------------------------------------- laporan
fid = fopen(fullfile(outDir,'sim_stiction.txt'),'w');
pr = @(varargin) fprintf(fid,varargin{:});
pr('=================================================================\n');
pr(' SIMULASI PLANT BER-STICTION DENGAN KONTROLER NOMINAL\n');
pr('=================================================================\n');
pr(' Waktu      : %s\n', char(datetime('now','Format','yyyy-MM-dd HH:mm:ss')));
pr(' Parameter  : parameter_plant.m (nominal, tanpa Fs di model)\n');
pr(' Plant (a)  : stiction dead zone; Fs = %.3f N, Fk = %.3f N, veps = %.1f mm/s\n', ...
   Phw.Fs, Phw.Fk, 1e3*Phw.veps);
pr(' Plant (b)  : Stribeck halus; vstr = %.1f mm/s, veps = %.1f mm/s\n', ...
   1e3*Psm.vstr, 1e3*Psm.veps);
pr(' Ambang lepas teoretis u0 = Fs/ku = %.3f duty\n', Phw.Fs/Phw.ku);
pr(' Kontroler  : K = [%s], feedforward Fk/ku*tanh(v/vs), vs = %.3f m/s\n', ...
   sprintf('%+.4f ',K), P.vs);
pr(' Aktuator   : lag orde-1 tau = %.0f ms (tidak dimodelkan observer)\n', 1e3*cfg.tau);
pr(' Awal       : x0 = %.3f m, phi0 = %.1f mrad, Tend = %.0f s, Ts = %.1f ms\n', ...
   z0(1), 1e3*z0(2), Tend, 1e3*cfg.Ts);
pr('=================================================================\n\n');

pr(' Tabel: jendela tunak = 20 s terakhir\n');
pr(' kasus                      A akhir   T osc   max|phi|  tertahan  u lepas  phi lepas  RMS u   n\n');
pr('                              [mm]      [s]     [mrad]      [%%]    [duty]   [mrad]      [-]  slip\n');
for s = 1:nS
    M = metrik(R{s});
    pr(' %-24s %8.1f %7.2f %8.1f %9.0f %8.3f %10.1f %7.3f %4d\n', ...
       scen{s,1}, 1e3*M.amp, M.T, 1e3*M.maxphi, 100*M.fracStuck, ...
       M.uLepas, 1e3*M.phiLepas, M.rmsu, M.nSlip);
end

pr('\n Catatan pembacaan:\n');
pr('  A akhir    : amplitudo |x - rata-rata| pada 20 s terakhir.\n');
pr('  T osc      : periode dari zero crossing x yang menanjak.\n');
pr('  tertahan   : fraksi sampel saat plant berada di mode stick.\n');
pr('  u lepas    : median |u| tepat sebelum transisi stick -> slip.\n');
pr('  phi lepas  : median |phi| pada saat yang sama.\n');
pr('  Kedua besaran itu yang harus dibandingkan dengan log hardware.\n\n');

% perkiraan ambang lepas dari geometri loop (tanpa stiction di model).
pr(' Pembanding analitik (plant diam, v = 0 -> feedforward = 0):\n');
pr('   lepas hanya bila |K*[x;phi;0;0]| >= u0 = %.3f duty\n', Phw.Fs/Phw.ku);
pr('   dengan x = 0: |phi| >= %.1f mrad (%.1f deg)\n', ...
   1e3*(Phw.Fs/Phw.ku)/abs(K(2)), (180/pi)*(Phw.Fs/Phw.ku)/abs(K(2)));
fclose(fid);

save(fullfile(outDir,'sim_stiction.mat'),'P','Phw','cfg','V','L','K','scen','R');

% ---------------------------------------------------------------- gambar
cols = lines(nS);
fig = figure('Color','w','Position',[80 50 1100 650]);
for s = 1:nS
    subplot(3,3,s); hold on; grid on;
    plot(R{s}.t, 1e3*R{s}.Z(1,:), 'k', 'LineWidth',1.0);
    xlim([0 Tend]); ylim([-60 60]);
    xlabel('t [s]'); ylabel('x [mm]');
    title(sprintf('%s  (A=%.0f mm)',scen{s,1},1e3*metrik(R{s}).amp), ...
          'FontSize',9,'Interpreter','none');
end
exportgraphics(fig, fullfile(outDir,'sim_stiction.png'),'Resolution',150);

% Zoom satu siklus: x, phi, u, dan fase tertahan.
iZ = 3;                                  % ELO baku
t1 = Tend - 16; t2 = Tend - 2;
i1 = find(R{iZ}.t >= t1,1); i2 = find(R{iZ}.t <= t2,1,'last');
fig = figure('Color','w','Position',[80 50 900 700]);
subplot(4,1,1); hold on; grid on;
yl = [-60 60];
st = R{iZ}.stuck; d = diff([false st false]);
s0 = find(d == 1); s1 = find(d == -1) - 1;
for j = 1:numel(s0)                      % arsir fase cart tertahan
    if s1(j) < i1 || s0(j) > i2, continue; end
    a = R{iZ}.t(max(s0(j),i1)); b = R{iZ}.t(min(s1(j),i2));
    patch([a b b a],[yl(1) yl(1) yl(2) yl(2)],[0.85 0.9 1], ...
          'EdgeColor','none','FaceAlpha',0.6);
end
plot(R{iZ}.t, 1e3*R{iZ}.Z(1,:), 'k');
xlim([t1 t2]); ylim(yl);
ylabel('x [mm]'); title(sprintf('%s: satu siklus stick-slip (arsir = tertahan)', ...
      scen{iZ,1}), 'Interpreter','none','FontSize',10);
subplot(4,1,2); hold on; grid on;
plot(R{iZ}.t, 1e3*R{iZ}.Z(2,:), 'k'); xlim([t1 t2]);
ylabel('\phi [mrad]');
subplot(4,1,3); hold on; grid on;
plot(R{iZ}.t, R{iZ}.U, 'k'); xlim([t1 t2]);
yline( Phw.Fs/Phw.ku,'r--','u0');
yline(-Phw.Fs/Phw.ku,'r--');
ylabel('u [duty]');
subplot(4,1,4); hold on; grid on;
plot(R{iZ}.t, 1e3*R{iZ}.ZH(3,:), 'Color',[0.85 0.33 0.10]);
plot(R{iZ}.t, 1e3*R{iZ}.Z(3,:), 'k');
xlim([t1 t2]); ylabel('\it{}x\rm{}dot [mm/s]');
legend('estimasi ELO','asli','Location','northeast');
xlabel('t [s]');
exportgraphics(fig, fullfile(outDir,'sim_stiction_zoom.png'),'Resolution',150);

fprintf('sim_stiction: selesai.\n  %s\n', fullfile(outDir,'sim_stiction.txt'));
for s = 1:nS
    M = metrik(R{s});
    fprintf('  %-24s A=%5.1f mm  T=%4.2f s  tertahan=%3.0f%%  u_lepas=%.3f\n', ...
            scen{s,1}, 1e3*M.amp, M.T, 100*M.fracStuck, M.uLepas);
end

% =========================================================================
function R = sim_run(Ptrue,Pmod,L,K,cfg,z0,Tend,est,sel,ffMode)
%SIM_RUN Satu run diskret: plant ber-stiction + kontroler nominal.
Ts = cfg.Ts; Pff = cfg.Pff; n = round(Tend/Ts);
fric = 'none';
if isfield(Ptrue,'fric'), fric = Ptrue.fric; end
stuck = strcmp(fric,'stick');
nsub = 2; if isfield(Ptrue,'nsub'), nsub = Ptrue.nsub; end
z = z0(:);
qx = quantv(z(1),cfg.xpc,true); qp = wrap_pi(quantv(z(2),cfg.thpc,true));
zh = [qx; qp; 0; 0];
Hx = zeros(1,5); Hp = zeros(1,5); nh = 0; phiCont = qp; phiPrev = qp;
u1 = 0; u2 = 0; uAct = 0; alpha = 1 - exp(-Ts/cfg.tau);
Z = zeros(4,n+1); ZH = zeros(4,n+1); U = zeros(1,n); ST = false(1,n);
Z(:,1) = z; ZH(:,1) = zh;
for k = 1:n
    yx  = quantv(z(1),cfg.xpc,true);
    yph = wrap_pi(quantv(z(2),cfg.thpc,true));
    phiCont = phiCont + wrap_pi(yph - phiPrev); phiPrev = yph;
    Hx = [yx Hx(1:4)]; Hp = [phiCont Hp(1:4)]; nh = min(nh+1,5);
    zfd = est_fd(Hx,Hp,nh,u1,u2,Pmod,Ts,yx,yph);
    if strcmp(est,'fd'), zh = zfd; end
    if strcmp(est,'elo_hyb')
        zc = [zh(1); zh(2); zfd(3); zfd(4)];
    else
        zc = zh;
    end
    u = -K*zc;
    switch ffMode
        case 'off'
        case 'fd'
            u = u + (Pff.Fk/Pff.ku)*tanh(zfd(3)/Pff.vs) + (Pff.beq/Pff.ku)*zfd(3);
        otherwise
            u = u + (Pff.Fk/Pff.ku)*tanh(zc(3)/Pff.vs) + (Pff.beq/Pff.ku)*zc(3);
    end
    u = min(max(u,-1),1);
    uAct = uAct + alpha*(u - uAct);            % lag aktuator (tak dimodelkan)
    switch fric
        case 'stick'
            [z, stuck] = plant_step(z,uAct,Ptrue,stuck,Ts,nsub);
        case 'smooth'
            h = Ts/nsub;
            for is = 1:nsub
                z = rk4_fun(z,h,@(zz) deriv_stribeck(zz,uAct,Ptrue));
            end
        otherwise
            z = rk4_prop(z,uAct,Ptrue,Ts,nsub);
    end
    if strcmp(est,'elo') || strcmp(est,'elo_hyb')
        innov = [yx - zh(1); wrap_pi(yph - zh(2))];
        zh = rk4_prop(zh,u,Pmod,Ts,2) + L{sel}*innov;
        zh(2) = wrap_pi(zh(2));
    end
    u2 = u1; u1 = u;
    Z(:,k+1) = z; ZH(:,k+1) = zh; U(k) = u; ST(k) = stuck;
end
R = struct('t',(0:n)*Ts,'Z',Z,'ZH',ZH,'U',[U U(end)],'stuck',[ST ST(end)]);
end

function [z, stuck] = plant_step(z,u,P,stuck,Ts,nsub)
%PLANT_STEP Satu periode kendali dengan state machine stick-slip.
h = Ts/nsub;
for i = 1:nsub
    if stuck
        Ff = static_force(z,u,P);
        if abs(Ff) <= P.Fs
            z = rk4_fun(z,h,@(zz) deriv_stick(zz,u,P));
        else
            stuck = false;
            z = rk4_fun(z,h,@(zz) deriv_slip(zz,u,P,sign(Ff)*P.Fs));
        end
    else
        z = rk4_fun(z,h,@(zz) deriv_slip(zz,u,P,[]));
        if abs(z(3)) < P.vstick
            Ff = static_force(z,u,P);
            if abs(Ff) <= P.Fs
                z(3) = 0; stuck = true;
            end
        end
    end
end
end

function Ff = static_force(z,u,P)
%STATIC_FORCE Gaya gesek yang diperlukan agar cart tetap diam (v = 0).
c = cos(z(2)); s = sin(z(2)); w = z(4);
Fp = P.Tk*tanh(w/P.ws);
phidd = (-P.Bth*w - Fp + P.mgl*s)/P.Jp;       % baris 2 dengan xddot = 0
Ff = P.ku*u - P.ml*s*w^2 + P.ml*c*phidd;      % baris 1 dengan xddot = 0
end

function dz = deriv_stick(z,u,P) %#ok<INUSL>
%DERIV_STICK Dinamika saat cart tertahan (xddot = 0, v = 0).
w = z(4); s = sin(z(2));
Fp = P.Tk*tanh(w/P.ws);
dz = [0; w; 0; (-P.Bth*w - Fp + P.mgl*s)/P.Jp];
end

function dz = deriv_slip(z,u,P,FfFix)
%DERIV_SLIP Dinamika saat meluncur; FfFix = [] -> gesek kinetik tanh.
c = cos(z(2)); s = sin(z(2)); v = z(3); w = z(4);
if isempty(FfFix)
    Ff = P.Fk*tanh(v/P.veps);
else
    Ff = FfFix;
end
Fp = P.Tk*tanh(w/P.ws);
D12 = -P.ml*c;
h1 = P.ku*u - P.beq*v - Ff - P.ml*s*w^2;
h2 = -P.Bth*w - Fp + P.mgl*s;
detD = P.Mp*P.Jp - D12^2;
dz = [v; w; (h1*P.Jp - D12*h2)/detD; (P.Mp*h2 - h1*D12)/detD];
end

function dz = deriv_stribeck(z,u,P)
%DERIV_STRIBEck Gesek Stribeck halus (Fs > Fk) tanpa dead zone sejati.
c = cos(z(2)); s = sin(z(2)); v = z(3); w = z(4);
Ff = (P.Fk + (P.Fs - P.Fk)*exp(-abs(v)/P.vstr))*tanh(v/P.veps);
Fp = P.Tk*tanh(w/P.ws);
D12 = -P.ml*c;
h1 = P.ku*u - P.beq*v - Ff - P.ml*s*w^2;
h2 = -P.Bth*w - Fp + P.mgl*s;
detD = P.Mp*P.Jp - D12^2;
dz = [v; w; (h1*P.Jp - D12*h2)/detD; (P.Mp*h2 - h1*D12)/detD];
end

function z = rk4_fun(z,h,f)
%RK4_FUN Satu langkah RK4 dengan fungsi turunan f.
k1 = f(z); k2 = f(z + 0.5*h*k1); k3 = f(z + 0.5*h*k2); k4 = f(z + h*k3);
z = z + (h/6)*(k1 + 2*k2 + 2*k3 + k4);
end

function M = metrik(R)
%METRIK Ringkasan osilasi dan fase tertahan pada jendela tunak.
t = R.t; idx = t > max(t) - 20;
xs = R.Z(1,idx); ts = t(idx);
M.amp     = max(abs(xs - mean(xs)));
M.maxphi  = max(abs(R.Z(2,idx)));
M.rmsu    = sqrt(mean(R.U(idx).^2));
M.fracStuck = mean(R.stuck(idx));
% transisi stick -> slip yang makroskopis (cart benar-benar meluncur)
kb = find(R.stuck(1:end-1) & ~R.stuck(2:end));
i20 = find(t >= t(end)-20, 1);
kb = kb(kb > i20);
keep = false(size(kb));
for j = 1:numel(kb)
    k2 = min(kb(j)+30, size(R.Z,2));
    if max(abs(R.Z(3,kb(j):k2))) > 0.02, keep(j) = true; end
end
kb = kb(keep);
M.nSlip = numel(kb);
if isempty(kb)
    M.uLepas = NaN; M.phiLepas = NaN;
else
    k2 = min(kb+1, numel(R.U));      % duty yang memicu lepas
    M.uLepas   = median(abs(R.U(k2)));
    M.phiLepas = median(abs(R.Z(2,kb)));
end
xc = xs - mean(xs);
k = find(xc(1:end-1) < 0 & xc(2:end) >= 0);
if numel(k) >= 3
    M.T = mean(diff(ts))*mean(diff(k));
else
    M.T = NaN;
end
end

function zh = est_fd(Hx,Hp,nh,u1,u2,P,Ts,yx,yph)
%EST_FD Estimator beda hingga 5 sampel + prediksi 2 langkah (firmware).
if nh >= 5
    d  = 12*Ts;
    vx = (Hx(5) - 8*Hx(4) + 8*Hx(2) - Hx(1))/d;
    vp = (Hp(5) - 8*Hp(4) + 8*Hp(2) - Hp(1))/d;
    zz = [Hx(3); Hp(3); vx; vp];
    zz = rk4_prop(zz,u2,P,Ts,2);
    zz = rk4_prop(zz,u1,P,Ts,2);
    zh = [yx; yph; zz(3); zz(4)];
elseif nh >= 2
    zh = [yx; yph; (Hx(1)-Hx(2))/Ts; (Hp(1)-Hp(2))/Ts];
else
    zh = [yx; yph; 0; 0];
end
end

function q = quantv(v,scale,on)
%QUANTV Kuantisasi encoder.
if on, q = round(v/scale)*scale; else, q = v; end
end
