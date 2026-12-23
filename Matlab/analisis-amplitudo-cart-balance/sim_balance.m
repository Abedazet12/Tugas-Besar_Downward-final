function S = sim_balance(Pplant, Pnom, G, cfg, z0, Tmax, A)
%SIM_BALANCE Simulasi lingkar tertutup fase balance: plant + kontroler firmware.
%
%   S = SIM_BALANCE(Pplant, Pnom, G, cfg, z0, Tmax, A)
%
%   Pplant : parameter plant yang DISIMULASIKAN (varian; lihat JALANKAN_ANALISIS)
%   Pnom   : parameter nominal firmware dari parameter_plant.m; dipakai
%            kontroler, estimator, dan feedforward gesek — persis firmware
%            yang tidak tahu parameter sebenarnya.
%   G      : gain_swingup() (ffGain dapat diubah untuk uji usulan perbaikan)
%   cfg    : .est, .visc, .kick, .trigCart, .K, .L, .uMax, .Ts, .nsub
%   z0     : keadaan awal plant [x; phi; xdot; phidot]
%   Tmax   : lama simulasi [s]
%   A      : parameter_analisis() (Ts, nsub, uMax, xpc lewat P)
%
%   Kontroler: CERMIN_FIRMWARE (Matlab/swingup) yang menyalin urutan
%   swingup_core.cpp langkah demi langkah. Plant: PLANT_MAJU
%   (Matlab/bandingkan_plant) yang memuat kondisi stik.
%
%   State internal firmware diinisialisasi dengan st.trig = true, sehingga
%   langkah pertama sudah berada di mode 3 (balance). Ini memisahkan
%   pertanyaan "ayunan cart di fase balance" dari proses swing-up/handover.
%
%   Keluaran S kompatibel dengan METRIK_BALANCE (t, xm, phim, x, phi, xdot,
%   phidot, u, mode, iBal, est), ditambah xdotAkhir.

Ts   = A.Ts;
nsub = A.nsub;
tdec = 5;                       % desimasi log: 100 Hz, sama dengan telemetri
nT   = round(Tmax / Ts);

S = struct();
S.t = zeros(nT, 1); S.xm = zeros(nT, 1); S.phim = zeros(nT, 1);
S.x = zeros(nT, 1); S.phi = zeros(nT, 1);
S.xdot = zeros(nT, 1); S.phidot = zeros(nT, 1);
S.u = zeros(nT, 1); S.mode = zeros(nT, 1);
% keadaan SEBENARNYA plant (tidak tersedia pada rekaman; dipakai mengukur
% galat estimator di ANALISIS_ESTIMATOR)
S.xtrue = zeros(nT, 1); S.phitrue = zeros(nT, 1);
S.xdottrue = zeros(nT, 1); S.phidottrue = zeros(nT, 1);
S.iBal = 1; S.est = cfg.est;

st = struct('xr', 0, 'vr', 0, 'integ', 0, 'zh', [0;0;0;0], 'trig', true, ...
            'cnt', 0, 'k', 0, 'needInit', true, 'fired', false, ...
            'xh5', zeros(5,1), 'ph5', zeros(5,1), 'nh5', 0, ...
            'phiCont', 0, 'phiPrev', 0, 'uPrev1', 0, 'uPrev2', 0);

z = z0(:);
klog = 0;
for i = 1:nT
    tt = (i - 1) * Ts;

    % pengukuran terkuantisasi (encoder): sama dengan simulasi_swingup
    yx  = round(z(1) / Pnom.xpc) * Pnom.xpc;
    phq = round(wrap_pi(z(2)) / Pnom.thpc) * Pnom.thpc;
    yth = wrap_pi(phq) + pi;

    [u, st, tel] = cermin_firmware(st, yx, yth, Pnom, G, A.handover, cfg);

    if mod(i - 1, tdec) == 0
        klog = klog + 1;
        S.t(klog) = tt;  S.xm(klog) = yx;  S.phim(klog) = phq;
        S.x(klog) = tel.x;  S.phi(klog) = tel.phi;
        S.xdot(klog) = tel.xdot;  S.phidot(klog) = tel.phidot;
        S.u(klog) = u;  S.mode(klog) = tel.mode;
        S.xtrue(klog) = z(1);  S.phitrue(klog) = wrap_pi(z(2));
        S.xdottrue(klog) = z(3);  S.phidottrue(klog) = z(4);
    end

    z = plant_maju(z, u, Pplant, Ts, nsub);
end

fn = fieldnames(S);
for j = 1:numel(fn)
    v = S.(fn{j});
    if isnumeric(v) && numel(v) == nT
        S.(fn{j}) = v(1:klog);
    end
end
S.xdotAkhir = z(3);
end
