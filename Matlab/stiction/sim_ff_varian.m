%SIM_FF_VARIAN Perbandingan feedforward gesek terhadap plant ber-stiction.
%
%   Plant: stick-slip (dead zone Fs sejati) + Stribeck, sama dengan
%   sim_stiction.m. Kontroler: LQR K + observer ELO baku (kondisi yang gagal
%   di hardware). Feedforward gesek divariasikan:
%
%     'sekarang' : uff = (Fk/ku)*tanh(v/vs) + (beq/ku)*v        (firmware)
%     'switch'   : |v| > v_move -> (Fk/ku)*sign(v) + (beq/ku)*v
%                  |v| <= v_move -> sign(ufb)*(Fs/ku)
%     'blend'    : campuran linear keduanya pada pita 0..v_b
%     'stribeck' : uff = Fmag(v)*dir/ku,
%                  Fmag = Fk + (Fs-Fk)*exp(-|v|/vstr),
%                  dir = (1-w)*sat(ufb/u_eps) + w*sign(v), w = min(|v|/v_b,1)
%     'stribeck_halus' : varian 3 dengan semua arah dihaluskan (tanh),
%                  tanpa fungsi sign sama sekali.
%     'tanpa'    : tanpa feedforward (pembanding bawah)
%
%   Keluaran: Matlab/stiction/hasil/sim_ff_varian.txt, .mat, .png
%   Jalankan: sim_ff_varian

clear; close all; clc;
here = fileparts(mfilename('fullpath'));
if isempty(here), here = pwd; end
root = fileparts(here);
addpath(root);
addpath(fullfile(root,'bersama'), fullfile(root,'lqr'), ...
        fullfile(root,'swingup'), fullfile(root,'estimator'));
outDir = fullfile(here,'hasil');
if ~exist(outDir,'dir'), mkdir(outDir); end

P    = parameter_plant();
cfg  = struct('Ts',2e-3,'xpc',P.xpc,'thpc',P.thpc,'Pff',P);
cfg.v_move = 0.010;      % ambang "bergerak" [m/s]
cfg.v_b    = 0.020;      % lebar pita blend [m/s]
cfg.vstr   = 0.020;      % lebar Stribeck [m/s]
cfg.v_smooth = 0.010;    % penajam tanh untuk arah kecepatan [m/s]
cfg.u_eps  = 0.050;      % skala saturasi arah perintah [duty]
cfg.detune = 1.00;       % faktor detuning kompensasi gesek (0..1)
cfg.tau    = 0;          % lag aktuator (0 = seperti firmware)

V    = varian_elo();
[L,~] = elo_gain(P,V(1),cfg);
S = load(fullfile(root,'lqr','hasil','desain_lqr.mat')); K = S.K;

% Plant ber-stiction (dead zone sejati).
Phw       = P;
Phw.fric  = 'stick';
Phw.veps  = 1e-4;
Phw.vstick= 2e-4;
Phw.nsub  = 4;

z0   = [0; 0.04; 0; 0];
Tend = 60.0;

scen = {'sekarang','switch','blend','stribeck','stribeck_halus','tanpa'};
nS = numel(scen);
R = cell(1,nS); M = cell(1,nS);
for s = 1:nS
    R{s} = sim_run(Phw,P,L,K,cfg,z0,Tend,scen{s});
    M{s} = metrik(R{s},P);
end

% ---------------------------------------------------------------- laporan
fid = fopen(fullfile(outDir,'sim_ff_varian.txt'),'w');
pr = @(varargin) fprintf(fid,varargin{:});
pr('=================================================================\n');
pr(' PERBANDINGAN FEEDFORWARD GESEK PADA PLANT BER-STICTION\n');
pr('=================================================================\n');
pr(' Waktu     : %s\n', char(datetime('now','Format','yyyy-MM-dd HH:mm:ss')));
pr(' Plant     : stick-slip Fs = %.3f N, Fk = %.3f N, u0 = Fs/ku = %.3f duty\n', ...
   P.Fs, P.Fk, P.Fs/P.ku);
pr(' Kontroler : LQR K = [%s], observer ELO baku\n', sprintf('%+.4f ',K));
pr(' Parameter : v_move = %.0f mm/s, v_b = %.0f mm/s, vstr = %.0f mm/s, u_eps = %.2f\n', ...
   1e3*cfg.v_move, 1e3*cfg.v_b, 1e3*cfg.vstr, cfg.u_eps);
pr(' Awal      : phi0 = %.0f mrad, Tend = %.0f s (jendela tunak 20 s terakhir)\n', ...
   1e3*z0(2), Tend);
pr('=================================================================\n\n');

pr(' kasus       A[mm]  T[s]  maxphi  tertahan  dwell  u_tahan  phi_lepas  RMS u  sat%%  chatter\n');
pr('                             [mrad]     [%%]            [duty]     [mrad]      [-]        [duty/s]\n');
for s = 1:nS
    pr(' %-10s %6.1f %5.2f %7.1f %8.0f %6d %8.3f %10.1f %6.3f %5.1f %8.2f\n', ...
       scen{s}, 1e3*M{s}.amp, M{s}.T, 1e3*M{s}.maxphi, 100*M{s}.fstuck, ...
       M{s}.nStuck, M{s}.uStuck, 1e3*M{s}.phiLepas, M{s}.urms, ...
       100*M{s}.usat, M{s}.chatter);
end
pr('\n chatter = rata-rata |u(k)-u(k-1)|/Ts, ukuran kegagapan duty.\n');
pr(' Target: amplitudo dan fraksi tertahan turun tanpa chatter naik.\n');

% ------------------------------------------------- sapuan faktor detuning
det   = [0 0.3 0.5 0.6 0.7 0.8 1.0];
swVar = {'switch','stribeck'};
nD = numel(det);
SW = struct('var',{},'det',{},'A',{},'phi',{},'fstuck',{}, ...
            'chatter',{},'urms',{},'nst',{});
for a = 1:numel(swVar)
    for j = 1:nD
        c2 = cfg; c2.detune = det(j);
        Rr = sim_run(Phw,P,L,K,c2,z0,45.0,swVar{a});
        Mm = metrik(Rr,P);
        SW(end+1) = struct('var',swVar{a},'det',det(j),'A',Mm.amp, ...
                           'phi',Mm.maxphi,'fstuck',Mm.fstuck, ...
                           'chatter',Mm.chatter,'urms',Mm.urms,'nst',Mm.nStuck); %#ok<SAGROW>
    end
end
pr('\n=================================================================\n');
pr(' SAPUAN FAKTOR DETUNING (Tend 45 s, jendela 20 s terakhir)\n');
pr('=================================================================\n');
pr(' varian    det   A[mm]  maxphi  tertahan  stick  RMS u  chatter\n');
pr('                        [mrad]     [%%]               [duty/s]\n');
for k = 1:numel(SW)
    pr(' %-9s %5.2f %7.1f %7.1f %8.0f %6d %6.3f %8.1f\n', ...
       SW(k).var, SW(k).det, 1e3*SW(k).A, 1e3*SW(k).phi, ...
       100*SW(k).fstuck, SW(k).nst, SW(k).urms, SW(k).chatter);
end
pr('\n Titik seimbang: amplitudo turun tanpa chatter meledak.\n');
fclose(fid);

save(fullfile(outDir,'sim_ff_varian.mat'),'P','Phw','cfg','K','scen','R','M','SW');

% ---------------------------------------------------------------- gambar
fig = figure('Color','w','Position',[50 30 1200 1100]);
for s = 1:nS
    subplot(nS,3,3*(s-1)+1); hold on; grid on;
    arsir(R{s}.t, R{s}.stuck, [-200 200]);
    plot(R{s}.t, 1e3*R{s}.Z(1,:), 'k'); xlim([0 Tend]); ylim([-200 200]);
    ylabel('x [mm]'); title(sprintf('%s (A=%.0f mm)',scen{s},1e3*M{s}.amp), ...
          'FontSize',9);
    subplot(nS,3,3*(s-1)+2); hold on; grid on;
    plot(R{s}.t, 1e3*R{s}.Z(2,:), 'k'); xlim([0 Tend]);
    ylabel('\phi [mrad]');
    subplot(nS,3,3*(s-1)+3); hold on; grid on;
    plot(R{s}.t, R{s}.U, 'k'); xlim([0 Tend]);
    yline( P.Fs/P.ku,'r--'); yline(-P.Fs/P.ku,'r--');
    ylabel('u [duty]'); if s == nS, xlabel('t [s]'); end
end
exportgraphics(fig, fullfile(outDir,'sim_ff_varian.png'),'Resolution',150);

fig = figure('Color','w','Position',[60 50 920 380]);
mk = {'o-','s-'};
for a = 1:numel(swVar)
    sel = strcmp({SW.var}, swVar{a});
    subplot(1,2,1); hold on; grid on;
    plot([SW(sel).det], 1e3*[SW(sel).A], mk{a});
    subplot(1,2,2); hold on; grid on;
    plot([SW(sel).det], [SW(sel).chatter], mk{a});
end
subplot(1,2,1); xlabel('faktor detuning'); ylabel('amplitudo cart [mm]');
legend(swVar,'Location','northwest'); title('Amplitudo vs detuning');
subplot(1,2,2); xlabel('faktor detuning'); ylabel('chatter [duty/s]');
legend(swVar,'Location','northwest'); title('Kegagapan duty vs detuning');
exportgraphics(fig, fullfile(outDir,'sim_ff_detune.png'),'Resolution',150);

fprintf('sim_ff_varian: selesai.\n');
for s = 1:nS
    fprintf('  %-9s A=%5.1f mm  T=%.2f s  tertahan=%2.0f%%  phi_lepas=%5.1f mrad  RMS u=%.3f  chatter=%.2f\n', ...
        scen{s}, 1e3*M{s}.amp, M{s}.T, 100*M{s}.fstuck, 1e3*M{s}.phiLepas, ...
        M{s}.urms, M{s}.chatter);
end
fprintf('  --- sapuan detuning ---\n');
for a = 1:numel(swVar)
    sel = strcmp({SW.var}, swVar{a});
    A = [SW(sel).A]; C = [SW(sel).chatter]; D = [SW(sel).det];
    [~,ib] = min(A);
    fprintf('  %-8s A minimum %.1f mm pada det=%.2f (chatter %.0f)', ...
            swVar{a}, 1e3*A(ib), D(ib), C(ib));
    k2 = find(C < 40, 1, 'last');
    if ~isempty(k2), fprintf('; chatter <40 pada det<=%.2f (A=%.1f mm)', D(k2), 1e3*A(k2)); end
    fprintf('\n');
end

% =========================================================================
function R = sim_run(Ptrue,Pmod,L,K,cfg,z0,Tend,ffMode)
%SIM_RUN Loop firmware dengan varian feedforward gesek.
Ts = cfg.Ts; Pff = cfg.Pff; n = round(Tend/Ts);
stuck = true; nsub = Ptrue.nsub;
z = z0(:);
qx = quantv(z(1),cfg.xpc); qp = wrap_pi(quantv(z(2),cfg.thpc));
zh = [qx; qp; 0; 0];
Z = zeros(4,n+1); ZH = zeros(4,n+1); U = zeros(1,n); ST = false(1,n);
Z(:,1) = z; ZH(:,1) = zh;
for k = 1:n
    yx  = quantv(z(1),cfg.xpc);
    yph = wrap_pi(quantv(z(2),cfg.thpc));
    zc  = zh;                       % observer ELO (baku)
    ufb = -K*zc;
    v   = zc(3);
    switch ffMode
        case 'sekarang'
            uff = (Pff.Fk/Pff.ku)*tanh(v/Pff.vs) + (Pff.beq/Pff.ku)*v;
        case 'switch'
            if abs(v) > cfg.v_move
                uff = (Pff.Fk/Pff.ku)*sign(v) + (Pff.beq/Pff.ku)*v;
            else
                uff = sign(ufb)*(Pff.Fs/Pff.ku);
            end
        case 'blend'
            w = min(abs(v)/cfg.v_b, 1);
            umv = (Pff.Fk/Pff.ku)*sign(v) + (Pff.beq/Pff.ku)*v;
            uss = sign(ufb)*(Pff.Fs/Pff.ku);
            uff = (1-w)*uss + w*umv;
        case 'stribeck'
            Fmag = Pff.Fk + (Pff.Fs-Pff.Fk)*exp(-abs(v)/cfg.vstr);
            dirC = max(min(ufb/cfg.u_eps,1),-1);
            w = min(abs(v)/cfg.v_b,1);
            dir = (1-w)*dirC + w*sign(v);
            uff = (Fmag/Pff.ku)*dir;
        case 'stribeck_halus'
            Fmag = Pff.Fk + (Pff.Fs-Pff.Fk)*exp(-abs(v)/cfg.vstr);
            dirC = tanh(ufb/cfg.u_eps);
            w = min(abs(v)/cfg.v_b,1);
            dir = (1-w)*dirC + w*tanh(v/cfg.v_smooth);
            uff = (Fmag/Pff.ku)*dir;
        otherwise
            uff = 0;
    end
    u = min(max(ufb + cfg.detune*uff,-1),1);
    [z, stuck] = plant_step(z,u,Ptrue,stuck,Ts,nsub);
    innov = [yx - zh(1); wrap_pi(yph - zh(2))];
    zh = rk4_prop(zh,u,Pmod,Ts,2) + L*innov;
    zh(2) = wrap_pi(zh(2));
    Z(:,k+1) = z; ZH(:,k+1) = zh; U(k) = u; ST(k) = stuck;
end
R = struct('t',(0:n)*Ts,'Z',Z,'ZH',ZH,'U',[U U(end)],'stuck',[ST ST(end)]);
end

function [z, stuck] = plant_step(z,u,P,stuck,Ts,nsub)
%PLANT_STEP State machine stick-slip dengan gesek Stribeck.
h = Ts/nsub;
for i = 1:nsub
    if stuck
        Ff = static_force(z,u,P);
        if abs(Ff) <= P.Fs
            z = rk4_fun(z,h,@(zz) deriv_stick(zz,P));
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
c = cos(z(2)); s = sin(z(2)); w = z(4);
Fp = P.Tk*tanh(w/P.ws);
phidd = (-P.Bth*w - Fp + P.mgl*s)/P.Jp;
Ff = P.ku*u - P.ml*s*w^2 + P.ml*c*phidd;
end

function dz = deriv_stick(z,P)
w = z(4); s = sin(z(2));
Fp = P.Tk*tanh(w/P.ws);
dz = [0; w; 0; (-P.Bth*w - Fp + P.mgl*s)/P.Jp];
end

function dz = deriv_slip(z,u,P,FfFix)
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

function z = rk4_fun(z,h,f)
k1 = f(z); k2 = f(z + 0.5*h*k1); k3 = f(z + 0.5*h*k2); k4 = f(z + h*k3);
z = z + (h/6)*(k1 + 2*k2 + 2*k3 + k4);
end

function q = quantv(v,scale)
q = round(v/scale)*scale;
end

function M = metrik(R,P)
t = R.t(:)'; x = R.Z(1,:); phi = R.Z(2,:);
idx = t > max(t) - 20;
xs = x(idx); ts = t(idx);
M.amp = max(abs(xs - mean(xs)));
M.maxphi = max(abs(phi(idx)));
M.urms = sqrt(mean(R.U(idx).^2));
M.usat = mean(abs(R.U(idx)) >= 0.99);
M.chatter = mean(abs(diff(R.U(idx))))/ (t(2)-t(1));
M.fstuck = mean(R.stuck(idx));
% fase tertahan dari pengukuran posisi terkuantisasi
xm = R.Z(1,:);
still = abs(diff(xm)) <= 0.5*P.xpc;
d = diff([false still false]); s0 = find(d==1); s1 = find(d==-1)-1;
keep = (s1-s0+1) >= 3 & s0 >= find(idx,1) & s1 <= find(idx,1,'last');
s0 = s0(keep); s1 = s1(keep);
M.nStuck = numel(s0);
msk = false(1,numel(t));
for j = 1:numel(s0), msk(s0(j):s1(j)) = true; end
M.stuckMask = msk;
if isempty(s0)
    M.uStuck = NaN; M.phiLepas = NaN;
else
    M.uStuck = median(abs(R.U(msk)));
    M.phiLepas = median(abs(phi(s1)));
end
xc = xs - mean(xs);
kz = find(xc(1:end-1) < 0 & xc(2:end) >= 0);
if numel(kz) >= 3
    M.T = mean(diff(ts))*mean(diff(kz));
else
    M.T = NaN;
end
end

function arsir(t, msk, yl)
d = diff([false msk false]);
s0 = find(d == 1); s1 = find(d == -1) - 1;
for j = 1:numel(s0)
    a = t(s0(j)); b = t(min(s1(j),numel(t)));
    patch([a b b a],[yl(1) yl(1) yl(2) yl(2)],[0.85 0.9 1], ...
          'EdgeColor','none','FaceAlpha',0.6);
end
end
