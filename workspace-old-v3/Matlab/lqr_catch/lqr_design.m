%% LQR_DESIGN  Desain kontroler balance LQR dan penyaringan kandidat bobot.
%
% EL4031 Sistem Kendali Multivariabel - Tugas Besar Kit 2
%
% Skrip ini:
%   1. menyusun model linear z_dot = A z + B u di sekitar upright,
%   2. membangkitkan kandidat bobot Q,R dengan aturan Bryson,
%   3. menyaring kandidat dengan sapuan kasar area catch (LQR harus mampu
%      menangkap pendulum pada kondisi awal handover yang tersebar),
%   4. menganalisis desain terpilih secara linear (kutub, margin) dan
%      memverifikasinya pada model nonlinier penuh,
%   5. menyimpan hasil ke hasil/hasil_lqr.mat untuk dipakai catch_sweep.m.
%
% Konvensi: z = [x; phi; xdot; phidot], phi = 0 saat TEGAK, u = duty.
%
% Jalankan dari folder Matlab:  matlab -batch "lqr_design"
% Dependensi: Control System Toolbox (lqr, ss, margin, damp).

clear; close all; clc;

%% 0. KONFIGURASI
here = fileparts(mfilename('fullpath'));
if isempty(here), here = pwd; end
cfg.outDir = fullfile(here,'hasil');
cfg.figDir = fullfile(cfg.outDir,'fig');
if ~exist(cfg.outDir,'dir'), mkdir(cfg.outDir); end
if ~exist(cfg.figDir,'dir'), mkdir(cfg.figDir); end

cfg.Ts       = 2e-3;    % periode kendali [s] (FS 500 Hz di firmware)
cfg.nsub     = 2;       % sub-langkah RK4 per periode (h = 1 ms)
cfg.Tend     = 6.0;     % horizon uji tangkap [s]
cfg.uMax     = 1.0;     % saturasi duty [-]
cfg.xLim     = 0.12;    % batas |x| rel [m]
cfg.phiFall  = 1.20;    % |phi| > 1,20 rad dianggap pendulum jatuh
cfg.band     = [0.05; 0.017; 0.05; 0.10];  % [m; rad; m/s; rad/s]
cfg.tHold    = 0.8;     % lama harus tetap diam sebelum Tend [s]
cfg.ff       = 1.0;     % feedforward gesek (1 = batal penuh, 0 = tanpa)
cfg.fig      = true;

diaryFile = fullfile(cfg.outDir,'ringkasan_lqr.txt');
if exist(diaryFile,'file'), delete(diaryFile); end
diary(diaryFile); diary on;

P = pend_params();
[A,B] = pend_lin(P);

fprintf('=================================================================\n');
fprintf(' DESAIN LQR UNTUK PENDULUM-CART KIT 2\n');
fprintf('=================================================================\n');
fprintf(' Konvensi : phi = 0 saat tegak; z = [x; phi; xdot; phidot]\n');
fprintf(' Waktu    : %s\n', char(datetime('now','Format','yyyy-MM-dd HH:mm:ss')));
fprintf(' Periode kendali Ts = %.0f ms, saturasi |u| <= %.1f\n',1e3*cfg.Ts,cfg.uMax);
fprintf(' Batas rel |x| <= %.3f m (rel %.3f m ujung ke ujung)\n',cfg.xLim,P.relLen);
fprintf('=================================================================\n');

%% 1. MODEL LINEAR DAN KUTUB OPEN-LOOP
fprintf('\n[1] MODEL LINEAR DI SEKITAR UPRIGHT\n');
fprintf('  Delta = Mp*Jp - (ml)^2 = %.6e\n',P.Delta);
fprintf('  A =\n'); fprintf('    %+10.5f %+10.5f %+10.5f %+10.5f\n',A.');
fprintf('  B = [%+.5f; %+.5f; %+.5f; %+.5f]\n',B);
pol = eig(A);
fprintf('  Kutub open-loop:');
fprintf(' %+.4f',sort(real(pol)));
fprintf('\n');
fprintf('  Kutub tak stabil terbesar Re = %+.4f 1/s (waktu ganda %.3f s)\n', ...
    max(real(pol)),log(2)/max(real(pol)));

% Besaran bantu untuk analisis kelayakan
fprintf('  Otoritas aktuator: F_max = %.3f N, stiction Fs = %.3f N (u0 = %.3f)\n', ...
    P.ku, P.Fs, P.u0);
fprintf('  Gaya bersih pada duty 1,0 = %.3f N (akselerasi cart %.2f m/s^2)\n', ...
    P.ku-P.Fk,(P.ku-P.Fk)/P.Mp);

%% 2. KANDIDAT BOBOT (ATURAN BRYSON)
% Q = diag(1/xm^2, 1/pm^2, 1/vm^2, 1/wm^2), R = 1/um^2.
% Grid utama: pm (simpangan sudut yang ditoleransi) x wm (kecepatan sudut),
% dengan xm = 0,12 m (batas rel) dan vm = 0,50 m/s.
xm = 0.12;  vm = 0.50;  um = cfg.uMax;
pmList = [0.50 0.20 0.10];
wmList = [3.0 1.0 0.5];
C = struct('id',{},'pm',{},'wm',{},'xm',{},'vm',{},'Q',{},'R',{},'K',{}, ...
           'poles',{},'area',{},'phStat',{},'wdTop',{},'frac',{},'uMax',{}, ...
           'normK',{},'ok',{});
mkQ = @(xm_,pm_,vm_,wm_) diag([1/xm_^2, 1/pm_^2, 1/vm_^2, 1/wm_^2]);
ic = 0;
for i = 1:numel(pmList)
    for j = 1:numel(wmList)
        ic = ic + 1;
        C(ic).id = sprintf('A%d%d',i,j);
        C(ic).pm = pmList(i);  C(ic).wm = wmList(j);
        C(ic).xm = xm;         C(ic).vm = vm;
        C(ic).Q = mkQ(xm,pmList(i),vm,wmList(j));  C(ic).R = 1/um^2;
        [C(ic).K,~,C(ic).poles] = lqr(A,B,C(ic).Q,C(ic).R);
    end
end
% Varian sumbu cart di sekitar A22, dan aturan Bryson paper sebagai pembanding
V = { 'S1',    0.05, 0.20, 0.50, 1.0
      'S2',    0.30, 0.20, 0.50, 1.0
      'S3',    0.12, 0.20, 0.20, 1.0
      'S4',    0.12, 0.20, 1.00, 1.0
      'PAPER', 0.10, 0.05, 0.10, 0.05 };
for v = 1:size(V,1)
    ic = ic + 1;
    C(ic).id = V{v,1};
    C(ic).xm = V{v,2};  C(ic).pm = V{v,3};
    C(ic).vm = V{v,4};  C(ic).wm = V{v,5};
    C(ic).Q = mkQ(C(ic).xm,C(ic).pm,C(ic).vm,C(ic).wm);
    C(ic).R = 1/um^2;
    [C(ic).K,~,C(ic).poles] = lqr(A,B,C(ic).Q,C(ic).R);
end

fprintf('\n[2] KANDIDAT %d DESAIN\n',numel(C));
fprintf('  %-6s %5s %5s %5s %5s | %9s %9s %9s %9s | %7s %6s\n', ...
    'id','xm','pm','vm','wm','K1','K2','K3','K4','maxRe','|K|');
for k = 1:numel(C)
    C(k).normK = norm(C(k).K);
    fprintf('  %-6s %5.2f %5.2f %5.2f %5.2f | %+9.3f %+9.3f %+9.3f %+9.3f | %+7.3f %6.2f\n', ...
        C(k).id,C(k).xm,C(k).pm,C(k).vm,C(k).wm,C(k).K(1),C(k).K(2),C(k).K(3), ...
        C(k).K(4),max(real(C(k).poles)),C(k).normK);
end

%% 3. SAPUAN KASAR AREA CATCH UNTUK PENYARINGAN
fprintf('\n[3] PENYARINGAN: SAPUAN KASAR AREA CATCH\n');
phGrid = (0:0.05:1.0).';
wdGrid = (-5:0.25:5).';
[PH,WD] = meshgrid(phGrid,wdGrid);
phiAbs = abs(PH(:)).';  wd = WD(:).';
dEn = P.Estar - (0.5*P.Jp*wd.^2 + P.mgl*(1+cos(PH(:).')));   % E* - Ep [J]
Z0 = [zeros(1,numel(phiAbs)); PH(:).'; zeros(1,numel(phiAbs)); wd];
dA = phGrid(2)*0.25;    % luas satu sel grid [rad.rad/s]
fprintf('  Grid kasar: %d kondisi awal, sel %.4f rad.rad/s\n',numel(phiAbs),dA);
fprintf('  %-6s %7s %8s %8s %8s %8s\n','id','luas','frac%','phi@0','|wd|@0','max|u|');
for k = 1:numel(C)
    R = catch_sim(Z0,C(k).K,P,cfg);
    C(k).ok = R.ok;
    C(k).area = sum(R.ok)*dA;      % luas daerah catch di bidang (|phi|,|phidot|)
    C(k).frac = mean(R.ok);
    C(k).uMax = max(R.uMax);
    C(k).phStat = max([phiAbs(R.ok & abs(wd) < 1e-9) 0]);
    C(k).wdTop  = max([abs(wd(R.ok & phiAbs < 1e-9)) 0]);
    fprintf('  %-6s %7.2f %8.1f %8.3f %8.2f %8.2f\n',C(k).id,C(k).area, ...
        100*C(k).frac,C(k).phStat,C(k).wdTop,C(k).uMax);
end

% Pilih di antara grid Bryson (A**): luas terbesar. Kandidat yang luasnya
% dalam 1% dari maksimum dianggap seri; seri diputus oleh norm gain lebih
% kecil, supaya desain tidak lebih agresif dari yang diperlukan.
isA = cellfun(@(s) s(1) == 'A', {C.id});
areaA = [C(isA).area];
bestA = find(isA);
bestA = bestA(areaA >= max(areaA) - 0.01*max(areaA));
[~,ib] = min([C(bestA).normK]);
sel = bestA(ib);
fprintf('\n  Desain terpilih: %s (pm = %.2f rad, wm = %.2f rad/s)\n', ...
    C(sel).id,C(sel).pm,C(sel).wm);
fprintf('  Luas catch %.2f rad.rad/s, phi statis maks %.3f rad (%.1f deg), ', ...
    C(sel).area,C(sel).phStat,C(sel).phStat*180/pi);
fprintf('|phidot| maks di phi=0 %.2f rad/s\n',C(sel).wdTop);

K = C(sel).K;  Q = C(sel).Q;  R = C(sel).R;
fprintf('  K = [%+.4f %+.4f %+.4f %+.4f]\n',K);
fprintf('  Kutub closed-loop:\n');
pc = C(sel).poles;
fprintf('    %10s %10s %8s %10s\n','Re','Im','zeta','wn [rad/s]');
for k = 1:numel(pc)
    fprintf('    %+10.4f %+10.4f %8.3f %10.4f\n',real(pc(k)),imag(pc(k)), ...
        -real(pc(k))/abs(pc(k)),abs(pc(k)));
end

%% 4. ANALISIS LINEAR DESAIN TERPILIH
fprintf('\n[4] ANALISIS LINEAR DESAIN TERPILIH\n');
fprintf('  Norma gain ||K||_2 = %.3f\n',norm(K));
[wnL,zetaL] = damp(A-B*K);
[zmin,iz] = min(zetaL);
fprintf('  zeta minimum = %.3f (pada wn = %.3f rad/s)\n',zmin,wnL(iz));

% Rentang gain aktuator yang menjaga kestabilan (u = -k*K*z).
% Dipakai menggantikan GM/PM margin(): plant open-loop tidak stabil
% (kutub +7,72 1/s), sehingga margin() pada L(s) = K*(sI-A)^-1*B tidak
% dapat ditafsirkan langsung sebagai jarak ke batas kestabilan.
[kLo,kHi] = gain_range(A,B,K);
fprintf('  Closed-loop stabil untuk gain aktuator k in [%.3f, %.3f]\n',kLo,kHi);

% Pengaruh feedforward gesek terhadap kemampuan menangkap
cfgNoFF = cfg; cfgNoFF.ff = 0;
RnoFF = catch_sim(Z0,K,P,cfgNoFF);
Rff   = catch_sim(Z0,K,P,cfg);
fprintf('  Tangkap pada grid kasar: dengan feedforward %.1f%%, tanpa %.1f%%\n', ...
    100*mean(Rff.ok),100*mean(RnoFF.ok));

% Respon terhadap kondisi awal kecil: desain linear, nonlinier dengan
% feedforward, dan nonlinier tanpa feedforward.
z0 = [0; 0.05; 0; 0];
P0 = P; P0.fricScale = 0; P0.Tk = 0;   % model yang tepat sama dengan linear
[tlin,Zlin,Ulin] = sim_ic(A,B,K,z0,6,2e-4,cfg.uMax);
[tnl,Znl,Unl]   = sim_ic_nl(P0,K,z0,6,cfg.Ts,cfg.nsub,cfg.uMax,0);
[tnf,Znf,Unf]   = sim_ic_nl(P,K,z0,6,cfg.Ts,cfg.nsub,cfg.uMax,cfg.ff);
[tno,Zno,Uno]   = sim_ic_nl(P,K,z0,6,cfg.Ts,cfg.nsub,cfg.uMax,0);
eLin = max(abs(interp1(tnl,Znl(2,:),tlin)-Zlin(2,:)));
fprintf('  Uji phi0 = 0,05 rad: galat maks nonlinier-tanpa-gesek vs linear = %.2e rad\n',eLin);
fprintf('  Dengan gesek + FF : x akhir = %+.4f m, phi akhir = %+.5f rad, max|u| = %.2f, t_diam = %.1f s\n', ...
    Znf(1,end),Znf(2,end),max(Unf),waktu_diam(tnf,Znf,cfg.band));
fprintf('  Dengan gesek tanpa FF: x akhir = %+.4f m, phi akhir = %+.5f rad, max|u| = %.2f, t_diam = %.1f s\n', ...
    Zno(1,end),Zno(2,end),max(Uno),waktu_diam(tno,Zno,cfg.band));

%% 5. GAMBAR
if cfg.fig
    fsL = 9; lw = 1.2;
    % Gambar 1: peta kutub
    f = figure('Visible','off','Position',[60 60 620 430],'Color','w'); hold on; grid on;
    plot(real(pol),imag(pol),'kx','MarkerSize',10,'LineWidth',1.8);
    plot(real(pc),imag(pc),'bo','MarkerSize',7,'LineWidth',1.4);
    xline(0,'k:'); yline(0,'k:');
    xlabel('Re(s) [1/s]'); ylabel('Im(s) [rad/s]');
    title('Kutub open-loop (x) dan closed-loop LQR (o)','FontSize',fsL);
    print(f,'-dpng','-r150',fullfile(cfg.figDir,'fig1_kutub_lqr.png')); close(f);

    % Gambar 2: skrining kandidat
    f = figure('Visible','off','Position',[60 60 820 330],'Color','w');
    bar(1:numel(C),[C.area],'FaceColor',[0.35 0.55 0.75]); hold on; grid on;
    plot(sel,C(sel).area,'rp','MarkerSize',14,'MarkerFaceColor','r');
    set(gca,'XTick',1:numel(C),'XTickLabel',{C.id},'FontSize',8);
    xlim([0.4 numel(C)+0.6]);
    ylabel('luas daerah catch [rad.rad/s]');
    title('Hasil penyaringan: luas daerah catch per kandidat','FontSize',fsL);
    print(f,'-dpng','-r150',fullfile(cfg.figDir,'fig2_skrining.png')); close(f);

    % Gambar 3: respon LQR
    f = figure('Visible','off','Position',[60 60 860 520],'Color','w');
    c1 = [0.15 0.45 0.75]; c2 = [0.85 0.35 0.10]; c3 = [0.45 0.45 0.45];
    subplot(3,1,1); hold on; grid on;
    plot(tnl,Znl(2,:),'-','LineWidth',lw,'Color',c1);
    plot(tnf,Znf(2,:),'-','LineWidth',lw,'Color',c2);
    plot(tno,Zno(2,:),'--','LineWidth',lw,'Color',c3);
    ylabel('\phi [rad]'); title('Respons LQR dari \phi_0 = 0,05 rad, x_0 = 0','FontSize',fsL);
    legend('tanpa gesek Coulomb','gesek penuh + feedforward','gesek penuh tanpa feedforward', ...
        'Location','northeast','FontSize',7);
    subplot(3,1,2); hold on; grid on;
    plot(tnl,Znl(1,:),'-','LineWidth',lw,'Color',c1);
    plot(tnf,Znf(1,:),'-','LineWidth',lw,'Color',c2);
    plot(tno,Zno(1,:),'--','LineWidth',lw,'Color',c3);
    yline(cfg.xLim,'k--'); ylabel('x [m]');
    subplot(3,1,3); hold on; grid on;
    plot(tnl,Unl,'-','LineWidth',lw,'Color',c1);
    plot(tnf,Unf,'-','LineWidth',lw,'Color',c2);
    plot(tno,Uno,'--','LineWidth',lw,'Color',c3);
    yline(1,'k--'); yline(-1,'k--');
    xlabel('t [s]'); ylabel('u [duty]');
    print(f,'-dpng','-r150',fullfile(cfg.figDir,'fig3_respons_lqr.png')); close(f);
end

%% 6. SIMPAN
L = struct();
L.tanggal = char(datetime('now','Format','yyyy-MM-dd HH:mm:ss'));
L.P = P; L.A = A; L.B = B;
L.cfg = cfg;
L.kandidat = C;
L.sel = sel; L.id = C(sel).id;
L.K = K; L.Q = Q; L.R = R;
L.polesOpen = pol; L.polesClosed = pc;
L.kStab = [kLo kHi];
L.fracFF = mean(Rff.ok); L.fracNoFF = mean(RnoFF.ok);
L.zetaMin = zmin; L.normK = norm(K);
L.ujiPhi005 = struct('t',tnf,'Z',Znf,'U',Unf,'ZnoFF',Zno,'UnoFF',Uno,'tlin',tlin, ...
    'Zlin',Zlin,'Ulin',Ulin);
L.galat_lin_vs_nl = eLin;
L.phGrid = phGrid; L.wdGrid = wdGrid;
% Ekspor tabel kandidat ke JSON untuk skrip laporan
T = struct();
T.id = {C.id};  T.xm = [C.xm];  T.pm = [C.pm];  T.vm = [C.vm];  T.wm = [C.wm];
T.K1 = arrayfun(@(c) c.K(1), C);  T.K2 = arrayfun(@(c) c.K(2), C);
T.K3 = arrayfun(@(c) c.K(3), C);  T.K4 = arrayfun(@(c) c.K(4), C);
T.area = [C.area];  T.frac = [C.frac];  T.phStat = [C.phStat];
T.wdTop = [C.wdTop];  T.normK = [C.normK];
T.maxRe = arrayfun(@(c) max(real(c.poles)), C);
T.sel = C(sel).id;
fid = fopen(fullfile(cfg.outDir,'angka_desain.json'),'w');
fprintf(fid,'%s',jsonencode(T));
fclose(fid);
save(fullfile(cfg.outDir,'hasil_lqr.mat'),'L');

fprintf('\n=================================================================\n');
fprintf(' RINGKASAN\n');
fprintf('=================================================================\n');
fprintf(' Desain terpilih : %s\n',C(sel).id);
fprintf(' K [duty per (m,rad,m/s,rad/s)] : [%+.4f %+.4f %+.4f %+.4f]\n',K);
fprintf(' Kutub real terjauh           : %+.4f 1/s\n',max(real(pc)));
fprintf(' Rentang gain stabil         : k in [%.3f, %.3f]\n',kLo,kHi);
fprintf(' Tangkap grid kasar           : %.1f%% (FF) vs %.1f%% (tanpa FF)\n', ...
    100*mean(Rff.ok),100*mean(RnoFF.ok));
fprintf(' Luas daerah catch (kasar)   : %.2f rad.rad/s; |phi| statis maks %.3f rad\n', ...
    C(sel).area,C(sel).phStat);
fprintf(' Berkas: %s\n',cfg.outDir);
diary off;

%% =====================================================================
%% FUNGSI LOKAL
%% =====================================================================

function [t,Z,U] = sim_ic(A,B,K,z0,T,dt,uMax)
%SIM_IC Simulasi model linear dengan hukum u = sat(-K z), RK4 langkah tetap.
n = round(T/dt)+1; t = (0:n-1)*dt; Z = zeros(4,n); U = zeros(1,n);
Z(:,1) = z0;
for k = 1:n-1
    u = sat(-K*Z(:,k),uMax);  U(k) = u;
    f = @(zz) A*zz + B*u;
    k1 = f(Z(:,k)); k2 = f(Z(:,k)+0.5*dt*k1);
    k3 = f(Z(:,k)+0.5*dt*k2); k4 = f(Z(:,k)+dt*k3);
    Z(:,k+1) = Z(:,k) + (dt/6)*(k1+2*k2+2*k3+k4);
end
U(n) = sat(-K*Z(:,n),uMax);
end


function [t,Z,U] = sim_ic_nl(P,K,z0,T,Ts,nsub,uMax,ff)
%SIM_IC_NL Simulasi model nonlinier dengan kendali diskret (ZOH), feedforward
%   gesek, dan saturasi duty.
n = round(T/Ts)+1; t = (0:n-1)*Ts; Z = zeros(4,n); U = zeros(1,n);
h = Ts/nsub; z = z0;
for k = 1:n
    u = -K*z + ff*P.Fk*tanh(z(3)/P.vs)/P.ku;
    u = sat(u,uMax); U(k) = u;
    Z(:,k) = z;
    for j = 1:nsub
        k1 = pend_deriv(z,u,P);
        k2 = pend_deriv(z+0.5*h*k1,u,P);
        k3 = pend_deriv(z+0.5*h*k2,u,P);
        k4 = pend_deriv(z+h*k3,u,P);
        z = z + (h/6)*(k1+2*k2+2*k3+k4);
    end
end
end


function [kLo,kHi] = gain_range(A,B,K)
%GAIN_RANGE Rentang gain skalar k agar A - k*B*K stabil.
%   u = -k*K*z; k = 1 adalah desain nominal. Batas dicari dari perubahan
%   tanda max(real(eig(A-k*B*K))) pada grid logaritmik, lalu dipertajam
%   dengan fzero pada bracket yang tanda-nya berbeda.
f = @(k) max(real(eig(A-k*B*K)));
ks = logspace(-1,1,81);
vk = arrayfun(f,ks);
kLo = 0;  kHi = Inf;
iCh = find(diff(sign(vk)) ~= 0);
for i = iCh(:).'
    kk = fzero(f,[ks(i) ks(i+1)]);
    if kk <= 1
        kLo = max(kLo,kk);
    else
        kHi = min(kHi,kk);
    end
end
if ~(f(1) < 0)
    kLo = NaN;  kHi = NaN;
end
end


function u = sat(u,uMax)
%SAT Saturasi simetris.
u = min(max(u,-uMax),uMax);
end


function ts = waktu_diam(t,Z,band)
%WAKTU_DIAM Waktu terakhir keadaan masih di luar band (0 bila selalu di dalam).
ts = 0;
for k = 1:numel(t)
    if abs(Z(1,k)) > band(1) || abs(Z(2,k)) > band(2) || ...
       abs(Z(3,k)) > band(3) || abs(Z(4,k)) > band(4)
        ts = t(k);
    end
end
end
