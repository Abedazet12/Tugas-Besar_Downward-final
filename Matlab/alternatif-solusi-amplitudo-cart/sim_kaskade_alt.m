function R = sim_kaskade_alt(sol, A, ic, Pplant)
%SIM_KASKADE_ALT Satu run kaskade swing-up -> handover -> balance.
%
%   R = SIM_KASKADE_ALT(sol, A, ic)
%   R = SIM_KASKADE_ALT(sol, A, ic, Pplant)   plant lain (uji sensitivitas)
%
%   sol     : satu entri A.solusi (lihat PARAMETER_ALTERNATIF)
%   A       : keluaran PARAMETER_ALTERNATIF
%   ic      : nomor kondisi awal (kolom A.Z0)
%   Pplant  : parameter plant yang disimulasikan; bawaan A.Pplant
%
%   Urutan satu langkah sama dengan firmware, dengan modulator PDM di dalam
%   CERMIN_FIRMWARE (hook cfg.modFcn, sebelum observer dan sebelum uPrev):
%     pengukuran terkuantisasi -> CERMIN_FIRMWARE (estimasi, hukum kendali,
%     feedforward, saturasi, modulator, syarat handover, observer) ->
%     PLANT_MAJU. Dengan begitu estimator beda hingga maupun ELO memakai duty
%     yang benar-benar diterapkan, sama seperti kalau modulator dipasang di
%     swingup_core.cpp sebelum langkah (6).
%
%   Keluaran R (log 100 Hz):
%     t, xm, phim, xhat, phihat, xdot, phidot, u, uCmd, mode, trig, fired,
%     xtrue, phitrue, xdottrue, phidottrue, alasan
%     tHand, ok, maxX

if nargin < 4 || isempty(Pplant), Pplant = A.Pplant; end

P  = A.Pnom;  G = A.G;  H = A.H;
Ts = A.Ts;    nsub = A.nsub;
nT   = round(A.Tmax / Ts);
nLog = floor(nT / A.tdec) + 1;

G.ffGain = sol.ffGain;
cfg = struct('est', sol.est, 'visc', true, 'kick', true, ...
             'trigCart', H.trigCart, 'K', A.K, 'L', sol.L, ...
             'uMax', sol.uMax, 'Ts', Ts, 'nsub', nsub, ...
             'modFcn', [], 'modAktifMode', sol.pdmAktifMode);
if sol.pdm
    cfg.modFcn = @modulator_pdm;
end

z  = A.Z0(:, ic);
st = struct('xr', 0, 'vr', 0, 'integ', 0, 'zh', [0;0;0;0], 'trig', false, ...
            'cnt', 0, 'k', 0, 'needInit', true, 'fired', false, ...
            'xh5', zeros(5,1), 'ph5', zeros(5,1), 'nh5', 0, ...
            'phiCont', 0, 'phiPrev', 0, 'uPrev1', 0, 'uPrev2', 0);
if sol.pdm
    st.mod = struct('acc', 0, 'u', 0, 'n', 0, 'aktif', true, ...
                    'hold', sol.hold, 'amp', sol.pdmAmp, 'uCmd', 0);
end

R = struct();
R.t = nan(nLog,1);  R.xm = nan(nLog,1);  R.phim = nan(nLog,1);
R.xhat = nan(nLog,1); R.phihat = nan(nLog,1);
R.xdot = nan(nLog,1); R.phidot = nan(nLog,1);
R.u = nan(nLog,1);  R.uCmd = nan(nLog,1);  R.mode = nan(nLog,1);
R.trig = nan(nLog,1); R.fired = nan(nLog,1);
R.xtrue = nan(nLog,1); R.phitrue = nan(nLog,1);
R.xdottrue = nan(nLog,1); R.phidottrue = nan(nLog,1);

tHand = NaN;  fell = false;  fallCnt = 0;  maxX = 0;  klog = 0;
R.alasan = '';

for i = 1:nT
    yx  = round(z(1) / P.xpc) * P.xpc;
    phq = round(wrap_pi(z(2)) / P.thpc) * P.thpc;
    yth = wrap_pi(phq) + pi;

    [uApp, st, tel] = cermin_firmware(st, yx, yth, P, G, H, cfg);
    if sol.pdm
        uCmd = st.mod.uCmd;
    else
        uCmd = uApp;
    end

    if st.fired && isnan(tHand), tHand = (i-1)*Ts; end

    if mod(i-1, A.tdec) == 0
        klog = klog + 1;
        R.t(klog)      = (i-1)*Ts;
        R.xm(klog)     = yx;
        R.phim(klog)   = phq;
        R.xhat(klog)   = tel.x;
        R.phihat(klog) = tel.phi;
        R.xdot(klog)   = tel.xdot;
        R.phidot(klog) = tel.phidot;
        R.u(klog)      = uApp;
        R.uCmd(klog)   = uCmd;
        R.mode(klog)   = tel.mode;
        R.trig(klog)   = double(st.trig);
        R.fired(klog)  = double(st.fired);
        R.xtrue(klog)  = z(1);
        R.phitrue(klog)= wrap_pi(z(2));
        R.xdottrue(klog) = z(3);
        R.phidottrue(klog) = z(4);
    end

    maxX = max(maxX, abs(z(1)));

    z = plant_maju(z, uApp, Pplant, Ts, nsub);

    if st.trig && abs(wrap_pi(z(2))) > H.phiFall
        fallCnt = fallCnt + 1;
        if fallCnt > round(H.fallTime/Ts), fell = true; end
    else
        fallCnt = 0;
    end

    if abs(z(1)) > H.xLim
        R.alasan = 'batas |x| XLIM';  break
    end
    if fell
        R.alasan = 'jatuh setelah handover';  break
    end
end

fn = fieldnames(R);
for j = 1:numel(fn)
    v = R.(fn{j});
    if isnumeric(v) && numel(v) == nLog
        R.(fn{j}) = v(1:klog);
    end
end
R.tHand = tHand;
R.maxX  = maxX;
R.ok = ~isnan(tHand) && ~fell && maxX <= H.xLim;
end
