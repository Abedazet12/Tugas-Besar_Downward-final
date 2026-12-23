function R = catch_sim(Z0,K,P,cfg)
%CATCH_SIM Simulasi tangkap LQR untuk banyak kondisi awal sekaligus.
%
%   R = CATCH_SIM(Z0,K,P,CFG)
%
%   Masukan
%     Z0  : 4 x N kondisi awal saat handover, [x; phi; xdot; phidot]
%     K   : 1 x 4 gain LQR, hukum kendali u = -K*z
%     P   : struct parameter dari pend_params
%     CFG : Ts     periode kendali [s] (input ditahan / zero-order hold)
%           nsub   sub-langkah RK4 per periode kendali
%           Tend   horizon simulasi [s]
%           uMax   saturasi duty [-]
%           xLim   batas |x| rel [m]
%           phiFall batas |phi| yang dianggap pendulum jatuh [rad]
%           band   4x1 toleransi keadaan diam [m; rad; m/s; rad/s]
%           tHold  lama keadaan harus tetap di dalam band sebelum Tend [s]
%           ff     gain feedforward gesek: u = -K z + ff*Fk*tanh(xdot/vs)/ku
%
%   Keluaran R (semua 1 x N)
%     ok      true bila handover berhasil (pendulum DAN cart tenang)
%     okPend  true bila pendulum tenang dan tidak jatuh (kriteria cart diabaikan)
%     tSettle waktu terakhir keadaan keluar dari band [s]
%     uMax    |u| terbesar selama simulasi [-]
%     xMax    |x| terbesar [m]
%     phiMax  |phi| terbesar [rad]
%     uL1     integral |u| dt [duty.s]
%     xEnd    posisi cart di akhir simulasi [m]
%
%   Kolom yang sudah gagal (menabrak batas rel atau melewati phiFall)
%   dibekukan di z = 0 supaya tidak memperlambat sapuan; metrik kegagalan
%   sudah terekam sebelum pembekuan.

N = size(Z0,2);
if ~isfield(cfg,'bandP'), cfg.bandP = cfg.band(2:2:4); end
z = Z0;
uMaxAbs = zeros(1,N);
xAbsMax = zeros(1,N);
phiAbsMax = zeros(1,N);
uL1 = zeros(1,N);
tOut = zeros(1,N);
tOutP = zeros(1,N);
okRail = true(1,N);
okFall = true(1,N);
dead = false(1,N);

h = cfg.Ts/cfg.nsub;
nPer = round(cfg.Tend/cfg.Ts);

for k = 1:nPer
    % --- kendali: state feedback + feedforward gesek, lalu saturasi duty
    u = -K*z;
    if cfg.ff ~= 0
        u = u + cfg.ff*P.Fk*tanh(z(3,:)/P.vs)/P.ku;
    end
    u = min(max(u,-cfg.uMax),cfg.uMax);
    u(dead) = 0;

    % --- integrasi plant, input tetap selama satu periode kendali
    for j = 1:cfg.nsub
        k1 = pend_deriv(z,u,P);
        k2 = pend_deriv(z+0.5*h*k1,u,P);
        k3 = pend_deriv(z+0.5*h*k2,u,P);
        k4 = pend_deriv(z+h*k3,u,P);
        z = z + (h/6)*(k1+2*k2+2*k3+k4);
    end

    % --- metrik dan deteksi kegagalan
    aU = abs(u);
    uMaxAbs = max(uMaxAbs,aU);
    xAbsMax = max(xAbsMax,abs(z(1,:)));
    phiAbsMax = max(phiAbsMax,abs(z(2,:)));
    uL1 = uL1 + aU*cfg.Ts;

    okRail(abs(z(1,:)) > cfg.xLim) = false;
    okFall(abs(z(2,:)) > cfg.phiFall) = false;

    outside = abs(z(1,:)) > cfg.band(1) | abs(z(2,:)) > cfg.band(2) | ...
              abs(z(3,:)) > cfg.band(3) | abs(z(4,:)) > cfg.band(4);
    tOut(outside) = k*cfg.Ts;
    tOutP(abs(z(2,:)) > cfg.bandP(1) | abs(z(4,:)) > cfg.bandP(2)) = k*cfg.Ts;

    dead = dead | abs(z(1,:)) > cfg.xLim | abs(z(2,:)) > cfg.phiFall;
    z(:,dead) = 0;
end

R.okPend = okRail & okFall & (tOutP <= cfg.Tend - cfg.tHold);
R.ok = okRail & okFall & (tOut <= cfg.Tend - cfg.tHold);
R.tSettle = tOut;
R.uMax = uMaxAbs;
R.xMax = xAbsMax;
R.phiMax = phiAbsMax;
R.uL1 = uL1;
R.xEnd = z(1,:);
end
