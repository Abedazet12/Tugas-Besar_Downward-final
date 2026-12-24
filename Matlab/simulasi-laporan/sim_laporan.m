function R = sim_laporan(A, jenis, ic, est)
%SIM_LAPORAN Simulasi balance saja atau sistem lengkap untuk satu estimator.
%
%   jenis : 'balance' (LQR dimulai langsung dari sekitar posisi tegak)
%           'lengkap' (kick -> swing-up -> handover -> LQR)
%   ic    : kolom kondisi awal A.X0 (balance) atau A.Z0 (lengkap)
%   est   : 0 = beda hingga, 1 = ELO baku
%
%   Kedua estimator memakai feedforward Coulomb tanpa suku viskos, trigger
%   handover tanpa syarat cart, dan PDM amplitudo penuh 2 kHz pada semua
%   fase. Pilihan ini sama untuk semua run; tidak ada penyetelan per run.

P = A.P;  G = A.G;  H = A.H;
Ts = A.Ts;  Kpdm = A.Kpdm;

if strcmp(jenis, 'lengkap')
    z = A.Z0(:, ic);
    Tmax = A.Tmax;
    kick = true;
    trigAwal = false;
else
    if ~strcmp(jenis, 'balance')
        error('sim_laporan:Jenis', 'Jenis harus balance atau lengkap.');
    end
    z = A.X0(:, ic);
    Tmax = A.TmaxBal;
    kick = false;
    trigAwal = true;                 % langsung LQR, tanpa kick/swing-up
end

if est == 1
    L = A.L;
elseif est == 0
    L = zeros(4, 2);
else
    error('sim_laporan:Estimator', 'Estimator harus 0 atau 1.');
end

cfg = struct('est', est, 'visc', false, 'kick', kick, 'trigCart', false, ...
             'K', A.Klqr, 'L', L, 'uMax', A.uMax, 'Ts', Ts, 'nsub', A.nsub, ...
             'modFcn', [], 'modAktifMode', true(1,3));

st = new_state();
st.trig = trigAwal;
st.mod = struct('acc', 0, 'u', 0, 'n', 0, 'aktif', true, 'hold', 1, ...
                'amp', A.uMax, 'K', Kpdm, 'pulses', zeros(Kpdm,1), ...
                'uMean', 0, 'uCmd', 0, 'pdmOn', true, ...
                'pdmAktif', true(1,3), 'aktifMod', true);
cfg.modFcn = @hook_pdm;

nT = round(Tmax / Ts);
vars = {'t','x','phi','xdot','phidot','xh','phih','xdoth','phidoth', ...
        'uCmd','uMean','mode','trig','fired'};
for k = 1:numel(vars)
    R.(vars{k}) = nan(nT, 1);
end

tHand = NaN;  fell = false;  fallCnt = 0;  maxX = 0;  maxPhi = NaN;
klog = 0;
alasan = '';

for i = 1:nT
    t = (i-1) * Ts;

    % Pengukuran encoder terkuantisasi.
    yx  = round(z(1) / P.xpc) * P.xpc;
    phq = round(wrap_pi(z(2)) / P.thpc) * P.thpc;
    yth = wrap_pi(phq) + pi;

    % Satu periode kendali: estimator, hukum kendali, feedforward, saturasi,
    % PDM, trigger, lalu observer. Tahap (4b) menyalakan modulator.
    [u, st, tel] = cermin_firmware(st, yx, yth, P, G, H, cfg);
    uCmd = st.mod.uCmd;
    pulses = st.mod.pulses;
    uMean = st.mod.uMean;

    if st.fired && isnan(tHand), tHand = t; end

    klog = klog + 1;
    R.t(klog)        = t;
    R.x(klog)        = z(1);
    R.phi(klog)      = wrap_pi(z(2));
    R.xdot(klog)     = z(3);
    R.phidot(klog)   = z(4);
    R.xh(klog)       = tel.x;
    R.phih(klog)     = tel.phi;
    R.xdoth(klog)    = tel.xdot;
    R.phidoth(klog)  = tel.phidot;
    R.uCmd(klog)     = uCmd;
    R.uMean(klog)    = uMean;
    R.mode(klog)     = tel.mode;
    R.trig(klog)     = double(st.trig);
    R.fired(klog)    = double(st.fired);

    maxX = max(maxX, abs(z(1)));
    if st.trig, maxPhi = max(maxPhi, abs(wrap_pi(z(2)))); end

    % Realisasi duty: K pulsa PDM, masing-masing ditahan Ts/K.
    for j = 1:Kpdm
        z = rk4_prop(z, pulses(j), P, Ts / Kpdm, A.nsub);
    end
    st.mod.aktifMod = true;          % PDM penuh pada semua mode

    if st.trig && abs(wrap_pi(z(2))) > H.phiFall
        fallCnt = fallCnt + 1;
        if fallCnt > round(H.fallTime / Ts), fell = true; end
    else
        fallCnt = 0;
    end
    maxX = max(maxX, abs(z(1)));

    if abs(z(1)) > H.xLim
        alasan = 'batas |x|'; break
    end
    if fell
        alasan = 'jatuh setelah handover'; break
    end
end

for k = 1:numel(vars)
    R.(vars{k}) = R.(vars{k})(1:klog);
end
R.jenis = jenis;  R.est = est;  R.ic = ic;
R.tHand = tHand;  R.maxX = maxX;  R.maxPhi = maxPhi;  R.alasan = alasan;
R.fell = fell;

t = R.t;  x = R.x;  phi = R.phi;  v = R.xdot;  w = R.phidot;

% Galat kecepatan terhadap state sebenarnya.
ex = R.xdoth - v;
ep = R.phidoth - w;
R.rmsXdotErr = sqrt(mean(ex.^2));
R.rmsPhidotErr = sqrt(mean(ep.^2));

% Pita posisi Tabel IV dan pita lengkap (termasuk kecepatan sesaat).
inPos = abs(x) <= 0.050 & abs(phi) <= 0.017;
inBand = inPos & abs(v) <= 0.050 & abs(w) <= 0.100;

if strcmp(jenis, 'lengkap')
    ok = false;  okPos = false;
    if ~isnan(tHand) && ~fell && maxX <= H.xLim
        tw = t >= tHand - 1e-12 & t <= tHand + 6.0 + 1e-12;
        akhir = t >= tHand + 5.2 - 1e-12;
        % Jendela harus lengkap sampai tHand + 6 s.
        ok = any(tw) && t(find(tw,1,'last')) >= tHand + 6.0 - 1e-12 && ...
             all(inBand(tw & akhir));
        okPos = any(tw) && t(find(tw,1,'last')) >= tHand + 6.0 - 1e-12 && ...
                all(inPos(tw & akhir));
    end
    R.ok = okPos;          % keberhasilan tangkap berdasarkan pita posisi
    R.okStrict = ok;       % termasuk kecepatan sesaat (ripple PDM)
    R.tHandOk = ~isnan(tHand);

    % Upaya kendali: RMS duty rata-rata selama jendela tangkap 6 s.
    if ~isnan(tHand)
        iw = t >= tHand & t <= tHand + 6.0;
        R.rmsU = sqrt(mean(R.uMean(iw).^2));
        R.meanAbsU = mean(abs(R.uMean(iw)));
        R.rmsUcmd = sqrt(mean(R.uCmd(iw).^2));
    else
        R.rmsU = NaN;  R.meanAbsU = NaN;  R.rmsUcmd = NaN;
    end
    R.settleTime = NaN;
else
    % Balance: stabil bila seluruh run tidak keluar rel dan pita posisi
    % terpenuhi pada 0,8 s terakhir. Waktu menetap = awal pita bertahan.
    idxAkhir = max(1, numel(t)-round(0.8/Ts)):numel(t);
    R.ok = maxX <= H.xLim && ~any(abs(phi) > H.phiFall) && all(inPos(idxAkhir));
    R.okStrict = maxX <= H.xLim && ~any(abs(phi) > H.phiFall) && ...
                 all(inBand(idxAkhir));
    bad = find(~inPos, 1, 'last');
    if isempty(bad)
        R.settleTime = 0;
    elseif bad < numel(t)
        R.settleTime = t(bad+1);
    else
        R.settleTime = NaN;
    end
    bad = find(~inBand, 1, 'last');
    if isempty(bad)
        R.settleTimeStrict = 0;
    elseif bad < numel(t)
        R.settleTimeStrict = t(bad+1);
    else
        R.settleTimeStrict = NaN;
    end
    R.tHandOk = true;
    R.rmsU = sqrt(mean(R.uMean.^2));
    R.meanAbsU = mean(abs(R.uMean));
    R.rmsUcmd = sqrt(mean(R.uCmd.^2));
end
end


function [u, m] = hook_pdm(uCmd, m)
% Semua pulsa satu periode dihitung lebih dulu; plant kemudian dimajukan
% dengan pulsa tersebut. Nilai yang dilihat estimator adalah rata-ratanya.
m.uCmd = uCmd;
if ~m.pdmOn || ~m.aktifMod
    m.pulses = uCmd * ones(m.K, 1);
    m.uMean = uCmd;
    u = uCmd;
    return
end
mc = m;
pulses = zeros(m.K, 1);
for j = 1:m.K
    [pulses(j), mc] = modulator_pdm(uCmd, mc);
end
m.acc = mc.acc;  m.u = mc.u;  m.n = mc.n;
m.pulses = pulses;
m.uMean = mean(pulses);
u = m.uMean;
end


function st = new_state()
st = struct('xr',0,'vr',0,'integ',0,'zh',[0;0;0;0],'trig',false,'cnt',0, ...
            'k',0,'needInit',true,'fired',false, ...
            'xh5',zeros(5,1),'ph5',zeros(5,1),'nh5',0, ...
            'phiCont',0,'phiPrev',0,'uPrev1',0,'uPrev2',0);
end
