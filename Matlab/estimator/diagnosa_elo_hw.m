%DIAGNOSA_ELO_HW Uji hipotesis penyebab osilasi cart besar pada mode balance
%   dengan observer ELO (tanpa data log; dari perilaku yang diamati).
%
%   Dua kandidat penyebab yang diuji:
%   H1. Model plant memakai gesek Coulomb teraturisasi tanh(v/vs), vs = 0,020
%       m/s (konstanta, bukan hasil identifikasi). Gesek nyata punya stiction
%       Fs = 3,97 N > Fk = 2,24 N. Selama cart lambat/tertahan, model
%       UNDERESTIMASI gaya gesek, sehingga ELO melaporkan "kecepatan hantu"
%       searah duty. Kecepatan hantu itu masuk ke suku -K3*xdot (+5,24) dan
%       ke feedforward (Fk/ku)*tanh(xdot/vs) -> gaya nyata searah, yaitu
%       umpan balik positif yang memompa osilasi stick-slip.
%   H2. Variasi kgain: L lebih besar -> koreksi inovasi lebih cepat dan
%       derau kuantisasi lebih besar -> cart lebih agresif.
%
%   Jalankan: diagnosa_elo_hw

clear; close all; clc;
here = fileparts(mfilename('fullpath'));
if isempty(here), here = pwd; end
root = fileparts(here);
addpath(root);
addpath(fullfile(root,'bersama'), fullfile(root,'lqr'), ...
        fullfile(root,'swingup'), fullfile(root,'estimator'));

P    = parameter_plant();
cfg  = struct('Ts',2e-3,'xpc',P.xpc,'thpc',P.thpc,'Pff',P);
V    = varian_elo();
L    = cell(1,numel(V));
for i = 1:numel(V), [L{i},~] = elo_gain(P,V(i),cfg); end
S = load(fullfile(root,'lqr','hasil','desain_lqr.mat')); K = S.K;

% Catat keluaran ke berkas.
dFile = fullfile(here,'hasil','diagnosa_elo_hw.txt');
if exist(dFile,'file'), delete(dFile); end
diary(dFile); diary on;
fprintf('DIAGNOSA ELO: uji hipotesis osilasi cart pada mode balance\n');
fprintf('Waktu: %s\n\n', char(datetime('now','Format','yyyy-MM-dd HH:mm:ss')));

% --- parameter plant "keras": Stribeck, Fs > Fk, transisi tajam -----------
Phw       = P;
Phw.vstr  = 0.020;      % skala penurunan Stribeck [m/s]
Phw.veps  = 5e-4;       % penajam tanda(v) [m/s]

z0   = [0; 0.04; 0; 0];
Tend = 40.0;

% ---- (1) kecepatan hantu saat cart tertahan -------------------------------
uUji = [0.10 0.20 0.30 0.40 0.60];
ghost = zeros(numel(V),numel(uUji));
for i = 1:numel(V)
    for j = 1:numel(uUji)
        ghost(i,j) = 1e3*ghost_vel(P,L{i},cfg,uUji(j));
    end
end
ffd = @(v) (P.Fk/P.ku)*tanh(v/P.vs) + (P.beq/P.ku)*v;
ghostDuty = -K(3)*ghost*1e-3 + ffd(ghost*1e-3);

% ---- (2) closed-loop ------------------------------------------------------
scen = { ...
  'model, ELO baku',    'model','elo',1,'full'; ...
  'model, FD',          'model','fd', 1,'full'; ...
  'Stribeck, ELO baku', 'hw',   'elo',1,'full'; ...
  'Stribeck, ELO cepat','hw',   'elo',2,'full'; ...
  'Stribeck, ELO halus','hw',   'elo',3,'full'; ...
  'Stribeck, FD',       'hw',   'fd', 1,'full'; ...
  'Stribeck, ELO baku, ff mati',    'hw','elo',1,'off'; ...
  'Stribeck, ELO baku, ff dari FD', 'hw','elo',1,'fd'; ...
  'Stribeck, ELO pos + FD vel',     'hw','elo_hyb',1,'full'; ...
  'Stribeck, ELO cepat, ff dari FD','hw','elo',2,'fd'; ...
};
nS = size(scen,1);
R  = cell(nS,1);
for s = 1:nS
    Pl = P; if strcmp(scen{s,2},'hw'), Pl = Phw; end
    R{s} = sim_hw(Pl,P,L,K,cfg,z0,Tend,scen{s,3},scen{s,4},true,scen{s,5});
end

fprintf('\n== Kecepatan hantu saat cart tertahan (xdot dilaporkan, mm/s) ==\n');
fprintf('  duty        %s\n', sprintf('%7.2f',uUji));
for i = 1:numel(V)
    fprintf('  %-8s %s\n', V(i).nama, sprintf('%7.1f',ghost(i,:)));
end
fprintf('  duty tambahan yang timbul (K3*xdot + feedforward):\n');
for i = 1:numel(V)
    fprintf('  %-8s %s\n', V(i).nama, sprintf('%7.3f',ghostDuty(i,:)));
end
fprintf('\n  u0 = Fs/ku = %.3f duty (ambang lepas); |K1|*10mm = %.3f duty;\n', ...
        P.Fs/P.ku, abs(K(1))*0.01);
fprintf('  feedforward gesek maksimum = %.3f duty.\n', P.Fk/P.ku);
fprintf('\n== Kecepatan hantu ELO baku bila model observer memuat stiction Fs ==\n');
g2 = zeros(1,numel(uUji));
for j = 1:numel(uUji), g2(j) = 1e3*ghost_vel(Phw,L{1},cfg,uUji(j)); end
fprintf('  Stribeck %s\n', sprintf('%7.1f',g2));

fprintf('\n== Closed-loop %.0f s, x0 = %.2f rad ==\n', Tend, z0(2));
fprintf('  %-20s %8s %9s %7s %8s %8s\n', ...
        'kasus','max|x|','A akhir','T osc','max|phi|','RMS u');
fprintf('  %-20s %8s %9s %7s %8s %8s\n', ...
        '','[mm]','[mm]','[s]','[mrad]','[-]');
for s = 1:nS
    M = met_hw(R{s});
    fprintf('  %-20s %8.1f %9.1f %7.2f %8.1f %8.4f\n', ...
            scen{s,1}, 1e3*max(abs(R{s}.Z(1,:))), 1e3*M.amp, ...
            M.T, 1e3*M.maxphi, M.rmsu);
end

% ---- gambar ------------------------------------------------------------
fig = figure('Color','w','Position',[60 40 1080 1150]);
for s = 1:nS
    subplot(4,3,s); hold on; grid on;
    plot(R{s}.t, 1e3*R{s}.Z(1,:), 'k', 'LineWidth',1.1);
    plot(R{s}.t, 1e3*R{s}.ZH(1,:), '--', 'Color',[0.85 0.33 0.10]);
    xlim([0 Tend]); ylim([-60 60]);
    xlabel('t [s]'); ylabel('x [mm]');
    title(scen{s,1},'FontSize',9,'Interpreter','none');
    if s == 1, legend('asli','estimasi','Location','southwest'); end
end
exportgraphics(fig, fullfile(here,'hasil','diagnosa_elo_hw.png'),'Resolution',150);
diary off;

% =========================================================================
function M = met_hw(R)
%MET_HW Metrik osilasi cart: amplitudo jendela akhir dan periodenya.
t = R.t; x = R.Z(1,:); idx = t > max(t) - 12;
xs = x(idx); ts = t(idx);
M.amp = max(abs(xs - mean(xs)));
M.maxphi = max(abs(R.Z(2,idx)));
M.rmsu = sqrt(mean(R.U(idx).^2));
xc = xs - mean(xs);
k = find(xc(1:end-1) < 0 & xc(2:end) >= 0);
if numel(k) >= 3
    M.T = mean(diff(ts))*mean(diff(k));
else
    M.T = NaN;
end
end

function v = ghost_vel(P,L,cfg,u)
%GHOST_VEL xdot tunak yang dilaporkan observer saat cart tertahan.
Ts = cfg.Ts; zh = [0;0;0;0];
for k = 1:4000
    innov = [0 - zh(1); 0 - zh(2)];
    if isfield(P,'vstr')
        zh = rk4_hw(zh,u,P,Ts) + L*innov;
    else
        zh = rk4_prop(zh,u,P,Ts,2) + L*innov;
    end
    zh(2) = wrap_pi(zh(2));
end
v = zh(3);
end

function R = sim_hw(Ptrue,Pmod,L,K,cfg,z0,Tend,est,sel,quant,ffMode)
%SIM_HW Loop firmware: ELO (est='elo') atau beda hingga (est='fd').
%   ffMode: 'full' feedforward gesek dari state estimasi (firmware),
%           'off'  feedforward dimatikan, 'fd' feedforward dari kecepatan
%           beda hingga (yang selalu dihitung di latar).
Ts = cfg.Ts; Pff = cfg.Pff; n = round(Tend/Ts);
z = z0(:);
qx = quantv(z(1),cfg.xpc,quant); qp = wrap_pi(quantv(z(2),cfg.thpc,quant));
zh = [qx; qp; 0; 0];
Hx = zeros(1,5); Hp = zeros(1,5); nh = 0; phiCont = qp; phiPrev = qp;
u1 = 0; u2 = 0;
Z = zeros(4,n+1); ZH = zeros(4,n+1); U = zeros(1,n);
Z(:,1) = z; ZH(:,1) = zh;
for k = 1:n
    yx  = quantv(z(1),cfg.xpc,quant);
    yph = wrap_pi(quantv(z(2),cfg.thpc,quant));
    phiCont = phiCont + wrap_pi(yph - phiPrev); phiPrev = yph;
    Hx = [yx Hx(1:4)]; Hp = [phiCont Hp(1:4)]; nh = min(nh+1,5);
    zfd = est_fd(Hx,Hp,nh,u1,u2,Pmod,Ts,yx,yph);
    if strcmp(est,'fd')
        zh = zfd;
    end
    if strcmp(est,'elo_hyb')
        zc = [zh(1); zh(2); zfd(3); zfd(4)];
    else
        zc = zh;
    end
    u = -K*zc;
    switch ffMode
        case 'off'
            % tanpa feedforward gesek
        case 'fd'
            u = u + (Pff.Fk/Pff.ku)*tanh(zfd(3)/Pff.vs) + (Pff.beq/Pff.ku)*zfd(3);
        otherwise
            u = u + (Pff.Fk/Pff.ku)*tanh(zc(3)/Pff.vs) + (Pff.beq/Pff.ku)*zc(3);
    end
    u = min(max(u,-1),1);
    z = step_plant(z,u,Ptrue,Ts);
    if strcmp(est,'elo') || strcmp(est,'elo_hyb')
        innov = [yx - zh(1); wrap_pi(yph - zh(2))];
        zh = rk4_prop(zh,u,Pmod,Ts,2) + L{sel}*innov;
        zh(2) = wrap_pi(zh(2));
    end
    u2 = u1; u1 = u;
    Z(:,k+1) = z; ZH(:,k+1) = zh; U(k) = u;
end
R = struct('t',(0:n)*Ts,'Z',Z,'ZH',ZH,'U',[U U(end)]);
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

function z = step_plant(z,u,P,Ts)
%STEP_PLANT Satu periode; 'hw' memakai gesek Stribeck (Fs > Fk).
if isfield(P,'vstr')
    z = rk4_hw(z,u,P,Ts);
else
    z = rk4_prop(z,u,P,Ts,2);
end
end

function z = rk4_hw(z,u,P,Ts)
%RK4_HW RK4 dengan gesek Stribeck: gaya naik ke Fs saat v -> 0.
h = Ts/2;
k1 = dhw(z,u,P);
k2 = dhw(z + 0.5*h*k1,u,P);
k3 = dhw(z + 0.5*h*k2,u,P);
k4 = dhw(z + h*k3,u,P);
z = z + (h/6)*(k1 + 2*k2 + 2*k3 + k4);
end

function dz = dhw(z,u,P)
%DHW Dinamika plant dengan gesek Stribeck (stiction Fs, kinetic Fk).
c = cos(z(2)); s = sin(z(2)); v = z(3); w = z(4);
Ff = (P.Fk + (P.Fs-P.Fk)*exp(-abs(v)/P.vstr))*tanh(v/P.veps);
Fp = P.Tk*tanh(w/P.ws);
D12 = -P.ml*c;
h1 = P.ku*u - P.beq*v - Ff - P.ml*s*w^2;
h2 = -P.Bth*w - Fp + P.mgl*s;
detD = P.Mp*P.Jp - D12^2;
dz = [v; w; (h1*P.Jp - D12*h2)/detD; (P.Mp*h2 - h1*D12)/detD];
end

function q = quantv(v,scale,on)
if on, q = round(v/scale)*scale; else, q = v; end
end
