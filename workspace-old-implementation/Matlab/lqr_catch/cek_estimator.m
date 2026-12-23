%% CEK_ESTIMATOR  Perbandingan estimator kecepatan untuk loop balance LQR.
%
% Menjawab pertanyaan: bagaimana jika kecepatan diestimasi dengan Kalman
% filter berbasis model (bentuk linear dari EKF di sekitar tegak), bukan
% dengan beda-hingga bacaan encoder yang difilter?
%
% Tiga estimator dibandingkan, semuanya memakai pengukuran encoder yang
% sama (terkuantisasi 1 count, xpc = 4,1667e-5 m, thpc = 1,5708e-3 rad):
%   ideal : seluruh state diketahui (acuan, dipakai di laporan)
%   ma    : posisi terukur + kecepatan beda-hingga 5 sampel (10 ms)
%   kf    : observer Kalman steady-state 4 state pada model linear,
%           pengukuran [x; phi] terkuantisasi
%
% Metrik: galat RMS kecepatan, tunda efektif (dari korelasi silang), luas
% daerah catch pada grid kasar, dan waktu tenang satu kasus.
%
% Jalankan dari folder Matlab/lqr_catch:  matlab -batch "cek_estimator"

clear; close all; clc;
here = fileparts(mfilename('fullpath'));
if isempty(here), here = pwd; end
outDir = fullfile(here,'hasil');

P = pend_params();  [A,B] = pend_lin(P);
S = load(fullfile(outDir,'hasil_lqr.mat'));
K = S.L.K;  cfg = S.L.cfg;
Ts = cfg.Ts;

diaryFile = fullfile(outDir,'ringkasan_estimator.txt');
if exist(diaryFile,'file'), delete(diaryFile); end
diary(diaryFile); diary on;

fprintf('=================================================================\n');
fprintf(' PERBANDINGAN ESTIMATOR KECEPATAN\n');
fprintf('=================================================================\n');
fprintf(' Ts = %.0f ms, K = [%.3f %.3f %.3f %.3f]\n',1000*Ts,K);
fprintf(' Waktu: %s\n',char(datetime('now','Format','yyyy-MM-dd HH:mm:ss')));

%% 1. Model diskret dan desain observer Kalman
M = expm([A B; zeros(1,5)]*Ts);
Ad = M(1:4,1:4);  Bd = M(1:4,5);
C  = [1 0 0 0; 0 1 0 0];

xpc  = 4.1667e-5;      % [m/count]
thpc = 1.5708e-3;      % [rad/count]
R = diag([xpc^2/12, thpc^2/12]);      % varians kuantisasi

% Proses noise: ketidakpastian model per langkah, dinyatakan sebagai
% random walk pada kecepatan (percepatan tak termodelkan).
qaV = [1.0 3.0];       % [m/s^2, rad/s^2] skala ketidakpastian
Qbase = diag([0 0 (qaV(1)*Ts)^2 (qaV(2)*Ts)^2]);

fprintf('\n[1] DESAIN OBSERVER KALMAN (steady-state)\n');
fprintf('  %-8s %10s %10s %10s %10s %10s\n','skala Q','sig_x[mm]','sig_ph[mrad]', ...
    'sig_vx[mm/s]','sig_wp[mrad/s]','maxRe est');
Qscale = [0.1 1 10 100];
Lk = cell(1,numel(Qscale));
for iq = 1:numel(Qscale)
    Q = Qscale(iq)*Qbase;
    Pk = eye(4);
    for it = 1:2000
        Pp = Ad*Pk*Ad' + Q;
        Sg = C*Pp*C' + R;
        L  = Pp*C'/Sg;
        Pk = (eye(4)-L*C)*Pp;
    end
    Lk{iq} = L;
    s = sqrt(diag(Pk));
    fprintf('  %-8.1f %10.3f %10.3f %10.3f %10.3f %10.2f\n',Qscale(iq), ...
        1e3*s(1),1e3*s(2),1e3*s(3),1e3*s(4),max(real(eig((eye(4)-L*C)*Ad))));
end
% Pilih skala yang memberi galat phi-dot terendah dengan pole estimator
% minimal 5x lebih cepat daripada kutub kontrol (-3,2 1/s).
L = Lk{3};      % skala 10
fprintf('  Dipakai: skala Q = %.1f (L 4x2 siap pakai)\n',Qscale(3));

%% 2. Grid kasar: luas daerah catch per estimator
fprintf('\n[2] DAERAH CATCH GRID KASAR (pengukuran terkuantisasi)\n');
[PH,WD] = meshgrid(0:0.05:1.0,-5:0.25:5);
phi = abs(PH(:)).';  wd = WD(:).';
Z0 = [zeros(1,numel(phi)); PH(:).'; zeros(1,numel(phi)); wd];
dA = 0.05*0.25;

% Qbase pada skala 1; L untuk beberapa skala sudah dihitung di [1].
Qmore = [100 1000 10000];
Lmore = cell(1,numel(Qmore));
for iq = 1:numel(Qmore)
    Q = Qmore(iq)*Qbase;
    Pk = eye(4);
    for it = 1:4000
        Pp = Ad*Pk*Ad' + Q;  Sg = C*Pp*C' + R;
        L  = Pp*C'/Sg;      Pk = (eye(4)-L*C)*Pp;
    end
    Lmore{iq} = L;
end
Lall = [Lk, Lmore];
Qall = [Qscale, Qmore];

est  = {'ideal','ma','kf3','kf5','nlo3','nlo5'};
nama = {'ideal (tanpa kuantisasi)', ...
        'beda-hingga + MA 10 ms', ...
        'KF linear, Q skala 10', ...
        'KF linear, Q skala 1000', ...
        'observer nonlinear, Q skala 10', ...
        'observer nonlinear, Q skala 1000'};
iL   = [1 1 3 6 3 6];
for i = 1:numel(est)
    Rr = simest(Z0,K,P,cfg,est{i},Ad,Bd,C,Lall{iL(i)},[xpc thpc]);
    fprintf('  %-34s tangkap %5.1f%%, luas %5.2f rad.rad/s\n', ...
        nama{i},100*mean(Rr.ok),sum(Rr.ok)*dA);
end

%% 3. Satu kasus: galat estimasi dan waktu tenang
fprintf('\n[3] SATU KASUS (phi0 = 0,20 rad, cart diam di tengah)\n');
z0 = [0;0.20;0;0];
for i = 1:numel(est)
    [Rr,Hist] = simest(z0,K,P,cfg,est{i},Ad,Bd,C,Lall{iL(i)},[xpc thpc]);
    evx = Hist.vest(1,:) - Hist.vtrue(1,:);
    evp = Hist.vest(2,:) - Hist.vtrue(2,:);
    tau = tunda_efektif(Hist.vest(2,:),Hist.vtrue(2,:),Ts);
    fprintf(['  %-34s ok=%d tSettle=%4.2f  RMS vx=%6.1f mm/s  RMS wp=%6.1f mrad/s' ...
             '  tunda wp=%+5.1f ms\n'],nama{i},Rr.ok,Rr.tSettle, ...
        1e3*sqrt(mean(evx.^2)),1e3*sqrt(mean(evp.^2)),1e3*tau);
end

%% 4. ELO gain tetap vs gain terjadwal di seluruh ruang kerja
fprintf('\n[4] SPEKTRAL RADIUS DINAMIKA GALAT OBSERVER DISKRET (Ad - L C)\n');
fprintf(['  %8s %11s %11s %11s %11s %10s\n','phi[deg]','rho ELO', ...
    'rho KF(phi)','sigma wp', 'B(4)', '||dL||/||L||']);
Q = Qscale(3)*Qbase;
for ph = 0:30:180
    z0 = [0; ph*pi/180; 0; 0];
    [J,Bp] = jac_cs(P,z0);
    Mm = expm([J Bp; zeros(1,5)]*Ts);
    Adp = Mm(1:4,1:4);  Bdp = Mm(1:4,5);
    Pk = eye(4);
    for it = 1:2000
        Pp = Adp*Pk*Adp' + Q;  Sg = C*Pp*C' + R;
        Lp = Pp*C'/Sg;         Pk = (eye(4)-Lp*C)*Pp;
    end
    r1 = max(abs(eig(Adp - L*C)));       % gain tetap (dirancang di tegak)
    r2 = max(abs(eig(Adp - Lp*C)));      % gain terjadwal per sudut
    fprintf('  %8.0f %11.3f %11.3f %11.1f %11.3f %10.2f\n',ph,r1,r2, ...
        1e3*sqrt(Pk(4,4)),Bp(4),norm(Lp-L,'fro')/norm(L,'fro'));
end
fprintf('  rho < 1 = dinamika galat lokal stabil pada sudut itu.\n');
fprintf('  Kolom terakhir: seberapa jauh gain Kalman harus berubah dari gain di tegak.\n');

diary off;
fprintf('\nSelesai. Ringkasan: %s\n',diaryFile);

%% =====================================================================
function [R,H] = simest(Z0,K,P,cfg,mode,Ad,Bd,C,L,q)
%SIMEST Simulasi tertutup dengan estimator kecepatan.
N = size(Z0,2);
z = Z0;                      % plant
zhat = [Z0(1:2,:); zeros(2,N)];   % observer (kf)
buf = repmat(Z0(1:2,:),1,1,6);    % riwayat 6 pengukuran (ma)
acc = zeros(2,N);
okRail = true(1,N);  okFall = true(1,N);  tOut = zeros(1,N);
dead = false(1,N);
h = cfg.Ts/cfg.nsub;  nPer = round(cfg.Tend/cfg.Ts);
nma = 5;
H.vest = zeros(2,nPer);  H.vtrue = zeros(2,nPer);
for k = 1:nPer
    y = [round(z(1,:)/q(1))*q(1); round(z(2,:)/q(2))*q(2)];
    switch mode
        case 'ideal'
            zc = z;
        case 'ma'
            buf = circshift(buf,1,3);
            buf(:,:,1) = y;
            vest = (buf(:,:,1) - buf(:,:,nma+1))/(nma*cfg.Ts);
            zc = [y; vest];
        case 'kf'
            zc = zhat;
        case {'kf3','kf5'}
            zc = zhat;
        case {'nlo3','nlo5'}
            zc = zhat;
    end
    u = -K*zc + cfg.ff*P.Fk*tanh(zc(3,:)/P.vs)/P.ku;
    u = min(max(u,-1),1);
    u(dead) = 0;
    for j = 1:cfg.nsub
        k1 = pend_deriv(z,u,P);
        k2 = pend_deriv(z+0.5*h*k1,u,P);
        k3 = pend_deriv(z+0.5*h*k2,u,P);
        k4 = pend_deriv(z+h*k3,u,P);
        z = z + (h/6)*(k1+2*k2+2*k3+k4);
    end
    if any(strcmp(mode,{'kf','kf3','kf5'}))
        zhat = Ad*zhat + Bd*u + L*(y - C*zhat);
    elseif any(strcmp(mode,{'nlo3','nlo5'}))
        zp = zhat;
        for j = 1:cfg.nsub
            f1 = pend_deriv(zp,u,P);
            f2 = pend_deriv(zp+0.5*h*f1,u,P);
            f3 = pend_deriv(zp+0.5*h*f2,u,P);
            f4 = pend_deriv(zp+h*f3,u,P);
            zp = zp + (h/6)*(f1+2*f2+2*f3+f4);
        end
        zhat = zp + L*(y - C*zp);
    end
    H.vest(:,k) = zc(3:4,1);
    H.vtrue(:,k) = z(3:4,1);
    okRail(abs(z(1,:)) > cfg.xLim) = false;
    okFall(abs(z(2,:)) > cfg.phiFall) = false;
    out = abs(z(1,:)) > cfg.band(1) | abs(z(2,:)) > cfg.band(2) | ...
          abs(z(3,:)) > cfg.band(3) | abs(z(4,:)) > cfg.band(4);
    tOut(out) = k*cfg.Ts;
    dead = dead | abs(z(1,:)) > cfg.xLim | abs(z(2,:)) > cfg.phiFall;
    z(:,dead) = 0;  zhat(:,dead) = 0;
end
R.ok = okRail & okFall & (tOut <= cfg.Tend - cfg.tHold);
R.tSettle = tOut;
end

function tau = tunda_efektif(vest,vtrue,Ts)%TUNDA_EFEKTIF Tunda tau yang meminimalkan RMS(vest(t) - vtrue(t-tau)).
n = numel(vtrue);
lag = -10:10;                      % dalam sampel (±20 ms)
e = zeros(size(lag));
for i = 1:numel(lag)
    L = lag(i);
    if L >= 0
        a = vest(1+L:end);  b = vtrue(1:end-L);
    else
        a = vest(1:end+L);  b = vtrue(1-L:end);
    end
    e(i) = sqrt(mean((a-b).^2));
end
[~,i] = min(e);
tau = lag(i)*Ts;
end

function [J,Bp] = jac_cs(P,z0)
%JAC_CS Jacobian df/dz dan df/du di titik z0 dengan complex step.
h = 1e-20;  J = zeros(4);
for j = 1:4
    e = zeros(4,1);  e(j) = 1i*h;
    J(:,j) = imag(pend_deriv(z0+e,0,P))/h;
end
Bp = imag(pend_deriv(z0,1i*h,P))/h;
end
