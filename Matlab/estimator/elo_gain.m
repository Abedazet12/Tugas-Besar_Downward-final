function [L,info] = elo_gain(P,v,cfg)
%ELO_GAIN Gain observer ELO (extended Luenberger) dengan gain tetap.
%
%   [L,info] = ELO_GAIN(P,v,cfg)
%
%   P   : parameter plant (parameter_plant)
%   v   : satu entri varian_elo (nama, qscale, qacc, kgain)
%   cfg : struct dengan medan Ts, xpc, thpc
%
%   Struktur (dokumen LQR bagian 6.3):
%     zhat(k+1) = f_d(zhat(k),u(k)) + L*(y(k) - C*zhat(k))
%   Gain L dihitung sebagai gain Kalman tunak pada model linear di tegak:
%     Q = qscale*diag([0 0 (qacc(1)*Ts)^2 (qacc(2)*Ts)^2])
%     R = diag(xpc^2/12, thpc^2/12)         (varians kuantisasi encoder)
%     L = kgain * L_Riccati(Q,R)
%   kgain menggeser titik kerja di sepanjang keluarga gain Riccati; kgain = 1
%   memulihkan desain Riccati apa adanya (varian baku).

Ts = cfg.Ts;
[A,B] = lin_model(P);
C = [1 0 0 0; 0 1 0 0];

Md = expm([A B; zeros(1,5)]*Ts);
Ad = Md(1:4,1:4);
Bd = Md(1:4,5);

Rq = diag([cfg.xpc^2/12, cfg.thpc^2/12]);
Q  = v.qscale*diag([0 0 (v.qacc(1)*Ts)^2 (v.qacc(2)*Ts)^2]);

Pk = eye(4);
L  = zeros(4,2);
for it = 1:2000
    Pp = Ad*Pk*Ad' + Q;
    S  = C*Pp*C' + Rq;
    L  = Pp*C'/S;
    Pk = (eye(4) - L*C)*Pp;
end
L = v.kgain*L;

Gerr = Ad - L*C;
Pn = zeros(4);
for it = 1:4000
    Pn = Gerr*Pn*Gerr' + L*Rq*L';
end

info.Ad    = Ad;
info.Bd    = Bd;
info.Q     = Q;
info.R     = Rq;
info.cov   = Pk;
info.sigma = sqrt(diag(Pk)).';
info.sigmaQ = sqrt(diag(Pn)).';
info.rhoUp = max(abs(eig(Gerr)));
info.L     = L;
end
