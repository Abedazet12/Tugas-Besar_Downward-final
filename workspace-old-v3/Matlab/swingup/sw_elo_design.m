function [L,C,info] = sw_elo_design(P,cfg)
%SW_ELO_DESIGN Gain tetap observer ELO (extended Luenberger) untuk pendulum-cart.
%
%   [L,C,info] = SW_ELO_DESIGN(P,cfg)
%
%   Struktur (dokumen LQR bagian 6.3): prediksi dengan model nonlinier penuh
%   (termasuk gesekan), lalu koreksi dengan gain tetap
%
%     zhat(k+1) = f_d(zhat(k), u(k)) + L*(y(k) - C*zhat(k))
%
%   Gain L dihitung sebagai gain Kalman steady-state pada model linear di
%   sekitar TEGAK (A,B dari sw_lin), dengan:
%     R = varians kuantisasi encoder (xpc^2/12, thpc^2/12)
%     Q = cfg.eloQscale * diag([0 0 (qv*Ts)^2 (qw*Ts)^2])
%   Q menyatakan percepatan tak termodelkan sebagai random walk pada kecepatan.
%
%   Varian parameter (sw_params bagian 7): cfg.eloQscale, cfg.eloQacc, dan
%   cfg.eloKgain dipilih bersama oleh cfg.eloVariant. Gain yang dipakai:
%
%     L = cfg.eloKgain * L_Riccati(Q,R)
%
%   kgain menggeser titik kerja di sepanjang keluarga gain Riccati. Alasannya:
%   keluarga Riccati murni (kgain = 1) terbatas. Dengan R dari varians
%   kuantisasi dan Q yang hanya memuat derau kecepatan (Q posisi = 0), waktu
%   konvergensi galat minimum di keluarga itu sekitar 32 ms (qscale 10..20) dan
%   memburuk bila qscale digeser jauh ke bawah maupun ke atas, sedangkan lantai
%   deraunya naik seiring qscale (sw_banding_elo.m bagian [4]). kgain = 1
%   memulihkan desain Riccati apa adanya, yaitu varian 'baku'.
%
%   Keluaran info memuat radius spektral rho(Ad - L*C) pada beberapa sudut,
%   gain yang dipakai (variant, qscale, qacc, kgain), kovarians desain Riccati
%   (sigma), dan lantai derau kuantisasi encoder untuk dinamika galat yang
%   benar-benar diterapkan (sigmaQ, berlaku untuk sembarang kgain).
%   Karena koreksi memakai inovasi pada waktu k (bentuk "current estimator"),
%   dinamika galat tepat e(k+1) = (Ad - L*C)*e(k) pada model linear.

Ts = cfg.Ts;
[A,B] = sw_lin(P);
C = [1 0 0 0; 0 1 0 0];

Md = expm([A B; zeros(1,5)]*Ts);
Ad = Md(1:4,1:4);
Bd = Md(1:4,5);

Rq = diag([cfg.xpc^2/12, cfg.thpc^2/12]);
Q  = cfg.eloQscale*diag([0 0 (cfg.eloQacc(1)*Ts)^2 (cfg.eloQacc(2)*Ts)^2]);

% Pengali gain varian dan namanya (sw_params bagian 7). Nilai bawaan kgain = 1
% menjaga agar pemanggil lama (yang hanya mengisi eloQscale/eloQacc) tetap
% mendapat gain Riccati apa adanya.
if isfield(cfg,'eloKgain') && ~isempty(cfg.eloKgain)
    kgain = cfg.eloKgain;
else
    kgain = 1;
end
if isfield(cfg,'eloName') && ~isempty(cfg.eloName)
    vname = cfg.eloName;
else
    vname = 'kustom';
end

Pk = eye(4);
for it = 1:2000
    Pp = Ad*Pk*Ad' + Q;
    Sg = C*Pp*C' + Rq;
    L  = Pp*C'/Sg;
    Pk = (eye(4)-L*C)*Pp;
end
L = kgain*L;                              % gain varian (kgain = 1: Riccati)

info.Ad = Ad;  info.Bd = Bd;  info.R = Rq;  info.Q = Q;
info.cov = Pk;
info.sigma = sqrt(diag(Pk)).';            % [m rad m/s rad/s] desain Riccati
info.variant = vname;
info.qscale  = cfg.eloQscale;  info.qacc = cfg.eloQacc;  info.kgain = kgain;
info.rhoUp = max(abs(eig(Ad - L*C)));     % radius spektral di tegak

% Lantai derau kuantisasi untuk dinamika galat yang benar-benar diterapkan:
%   e(k+1) = (Ad - L*C)*e(k) - L*v(k),  cov(v) = Rq
% Kovarians tunak Pn = G*Pn*G' + L*Rq*L' diselesaikan dengan iterasi titik
% tetap (G stabil), sehingga angkanya sah juga untuk kgain ~= 1, tidak seperti
% kovarians Riccati yang hanya berlaku pada gain Riccati itu sendiri.
Gerr = Ad - L*C;
Pn = zeros(4);
for it = 1:4000
    Pn = Gerr*Pn*Gerr' + L*Rq*L';
end
info.sigmaQ = sqrt(diag(Pn)).';           % [m rad m/s rad/s]

% Radius spektral gain tetap di seluruh rentang sudut (model Jacobian lokal).
phDeg = 0:15:180;
rho = zeros(size(phDeg));
for i = 1:numel(phDeg)
    [J,~] = jac_cs(P,[0; phDeg(i)*pi/180; 0; 0]);
    Mj = expm([J zeros(4,1); zeros(1,5)]*Ts);
    rho(i) = max(abs(eig(Mj(1:4,1:4) - L*C)));
end
info.phDeg = phDeg;
info.rhoPhi = rho;
end

function [J,Bp] = jac_cs(P,z0)
%JAC_CS Jacobian df/dz dan df/du di z0 dengan complex step (akurasi mesin).
h = 1e-20;
J = zeros(4);
for j = 1:4
    e = zeros(4,1);  e(j) = 1i*h;
    J(:,j) = imag(sw_deriv(z0+e,0,P))/h;
end
Bp = imag(sw_deriv(z0,1i*h,P))/h;
end
