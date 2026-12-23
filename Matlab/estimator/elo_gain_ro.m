function [L,info] = elo_gain_ro(P,v,cfg)
%ELO_GAIN_RO Gain observer ELO orde-reduksi (posisi & sudut diukur langsung).
%
%   [L,info] = ELO_GAIN_RO(P,v,cfg)
%
%   Struktur yang dituju (swingup_core.cpp, EST 2):
%     zhat(k)   = prediksi dari langkah sebelumnya (x, phi ikut model)
%     innov     = y(k) - C*zhat(k)
%     vhat(k)   = vhat_pred(k) + Lr*innov       (hanya kecepatan dikoreksi)
%     xhat(k)   = yx(k);  phihat(k) = yphi(k)   (posisi & sudut DIPAKSA = ukur)
%     zhat(k+1) = f_d(zhat(k),u(k))
%   Jadi L hanya 2x2 pada baris [xdot; phidot]; baris posisi/sudut nol.
%
%   Alasan: x dan phi keduanya diukur (encoder 500 Hz). Membiarkan model
%   merekonstruksi keduanya membuat loop posisi cart bergantung pada
%   kesesuaian model gesek (Fk, beq, ku). Data kit 12-12-2026 menunjukkan
%   justru modus posisi cart lambat yang tumbuh sampai rel pada ELO penuh.
%
%   Gain Lr = gain Kalman tunak sistem tereduksi
%     e_v(k+1) = A22 e_v(k) - Lr Cv e_v(k),  Cv = Ad(1:2,3:4)
%   dengan Q dari qacc*Ts dan R = varians kuantisasi encoder, sama seperti
%   elo_gain.m; kgain menggeser titik kerja sepanjang keluarga Riccati.

Ts = cfg.Ts;
[A,B] = lin_model(P);
Md = expm([A B; zeros(1,5)]*Ts);
Ad = Md(1:4,1:4);
A22 = Ad(3:4,3:4);
Cv  = Ad(1:2,3:4);

R  = diag([cfg.xpc^2/12, cfg.thpc^2/12]);
Qv = v.qscale*diag([(v.qacc(1)*Ts)^2, (v.qacc(2)*Ts)^2]);

Pk = eye(2);
Lr = zeros(2);
for it = 1:2000
    Pp = A22*Pk*A22' + Qv;
    S  = Cv*Pp*Cv' + R;
    Lr = Pp*Cv'/S;
    Pk = (eye(2) - Lr*Cv)*Pp;
end
Lr = v.kgain*Lr;

L = zeros(4,2);
L(3:4,:) = Lr;

Gerr = A22 - Lr*Cv;
Pn = zeros(2);
for it = 1:4000
    Pn = Gerr*Pn*Gerr' + Lr*R*Lr';
end

info.Ad    = Ad;
info.A22   = A22;
info.Cv    = Cv;
info.Lr    = Lr;
info.cov   = Pk;
info.sigma = sqrt(diag(Pk)).';
info.sigmaQ = sqrt(diag(Pn)).';
info.rhoUp = max(abs(eig(Gerr)));
info.eig   = eig(Gerr).';
end
