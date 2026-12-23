function R = sim_kaskade_gesek(sk, A, ic)
%SIM_KASKADE_GESEK Satu run kaskade swing-up -> handover -> balance.
%
%   R = SIM_KASKADE_GESEK(sk, A, ic)
%
%   sk : satu entri A.skenario (parameter_gesek);  ic : kolom A.Z0
%
%   Perbedaan penting dibanding SIM_KASKADE_ALT: modulator PDM TIDAK dipanggil
%   sekali per periode kendali, melainkan K = fpdm*Ts kali, dan plant
%   dimajukan dengan tiap pulsa itu. Jadi carrier 2 kHz berarti 4 pulsa per
%   periode kendali 2 ms, carrier 5 kHz berarti 10 pulsa. Pada K = 1
%   hasilnya sama dengan firmware sekarang (satu pulsa per periode).
%
%   Urutan satu periode kendali:
%     (1) pengukuran terkuantisasi (xpc, thpc) dari state plant sebenarnya
%     (2) CERMIN_FIRMWARE: estimasi, hukum kendali, feedforward, saturasi,
%         syarat handover, observer. Modulator diganti HOOK_PDM yang
%         menghitung SELURUH pulsa satu periode pada salinan state modulator,
%         lalu mengembalikan rata-ratanya sebagai duty yang dilihat estimator.
%         Rata-rata itulah dorongan bersih yang benar-benar diterima plant
%         selama satu periode, sehingga model observer tetap konsisten:
%           - carrier = laju kendali (K = 1): rata-rata = pulsa itu sendiri,
%             sama persis dengan firmware yang memakai duty sesaat;
%           - carrier > laju kendali: rata-rata = duty yang diminta, karena
%             model 2 ms tidak dapat (dan tidak perlu) mengikuti pulsa 0,2 ms.
%     (3) plant dimajukan K kali dengan pulsa hasil (2)
%
%   Keluaran R (log 100 Hz): t, xm, phim, xhat, phihat, xdot, phidot, u,
%   uMean, uCmd, mode, trig, fired, xtrue, phitrue, xdottrue, phidottrue,
%   plus tHand, maxX, ok, alasan.

P      = sk.Pmodel;              % model di dalam kontroler dan estimator
Pplant = sk.Pplant;              % plant yang disimulasikan
G = A.G;  H = A.H;
Ts = A.Ts;
K  = sk.K;
nT   = round(A.Tmax / Ts);
nLog = floor(nT / A.tdec) + 1;

cfg = struct('est', sk.est, 'visc', true, 'kick', true, ...
             'trigCart', H.trigCart, 'K', A.K, 'L', A.L, ...
             'uMax', A.uMax, 'Ts', Ts, 'nsub', A.nsub, ...
             'modFcn', [], 'modAktifMode', true(1, 3));

% state modulator: satu struct, dipakai HOOK_PDM
st = struct('xr', 0, 'vr', 0, 'integ', 0, 'zh', [0;0;0;0], 'trig', false, ...
            'cnt', 0, 'k', 0, 'needInit', true, 'fired', false, ...
            'xh5', zeros(5,1), 'ph5', zeros(5,1), 'nh5', 0, ...
            'phiCont', 0, 'phiPrev', 0, 'uPrev1', 0, 'uPrev2', 0);
st.mod = struct('acc', 0, 'u', 0, 'n', 0, 'aktif', true, 'hold', 1, ...
                'amp', A.uMax, 'K', K, 'pulses', zeros(K, 1), ...
                'uMean', 0, 'uCmd', 0, 'pdmOn', sk.pdmOn, ...
                'pdmAktif', sk.pdmAktif, 'aktifMod', false);
if sk.pdmOn
    cfg.modFcn = @hook_pdm;
end

R = struct();
R.t = nan(nLog,1);  R.xm = nan(nLog,1);  R.phim = nan(nLog,1);
R.xhat = nan(nLog,1); R.phihat = nan(nLog,1);
R.xdot = nan(nLog,1); R.phidot = nan(nLog,1);
R.u = nan(nLog,1);  R.uMean = nan(nLog,1);  R.uCmd = nan(nLog,1);
R.mode = nan(nLog,1); R.trig = nan(nLog,1); R.fired = nan(nLog,1);
R.xtrue = nan(nLog,1); R.phitrue = nan(nLog,1);
R.xdottrue = nan(nLog,1); R.phidottrue = nan(nLog,1);

z = A.Z0(:, ic);
tHand = NaN;  fell = false;  fallCnt = 0;  maxX = 0;  klog = 0;
R.alasan = '';

for i = 1:nT
    % (1) pengukuran terkuantisasi, sama dengan encoder kit
    yx  = round(z(1) / P.xpc) * P.xpc;
    phq = round(wrap_pi(z(2)) / P.thpc) * P.thpc;
    yth = wrap_pi(phq) + pi;

    % (2) satu langkah kendali; HOOK_PDM sudah menyiapkan pulsa periode ini
    [uApp, st, tel] = cermin_firmware(st, yx, yth, P, G, H, cfg);
    if sk.pdmOn
        uCmd = st.mod.uCmd;
        up   = st.mod.pulses;
        uMean = st.mod.uMean;
    else
        % PWM: tidak ada modulator, satu nilai duty untuk seluruh periode
        uCmd  = uApp;
        up    = uCmd;
        uMean = uCmd;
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
        R.u(klog)      = up(1);              % pulsa pertama periode itu
        R.uMean(klog)  = uMean;              % rata-rata pulsa satu periode
        R.uCmd(klog)   = uCmd;
        R.mode(klog)   = tel.mode;
        R.trig(klog)   = double(st.trig);
        R.fired(klog)  = double(st.fired);
        R.xtrue(klog)  = z(1);
        R.phitrue(klog)     = wrap_pi(z(2));
        R.xdottrue(klog)    = z(3);
        R.phidottrue(klog)  = z(4);
    end

    maxX = max(maxX, abs(z(1)));

    % (3) plant dimajukan dengan tiap pulsa (ZOH selama Ts/K)
    for j = 1:K
        z = plant_maju(z, up(j), Pplant, Ts/K, A.nsub);
    end

    % mode untuk gating modulator pada periode BERIKUTNYA
    st.mod.aktifMod = sk.pdmAktif(min(max(tel.mode, 1), 3));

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
R.ok    = ~isnan(tHand) && ~fell && maxX <= H.xLim;
end


% ======================================================================
function [u, m] = hook_pdm(uCmd, m)
%HOOK_PDM Hitung semua pulsa satu periode kendali, kembalikan duty rata-ratanya.
%
%   Dipanggil dari CERMIN_FIRMWARE langkah (4b). Bila modulasi tidak aktif
%   pada mode itu, duty diteruskan apa adanya (PWM).
m.uCmd = uCmd;
if ~m.pdmOn || ~m.aktifMod
    m.pulses = uCmd * ones(m.K, 1);
    m.uMean  = uCmd;
    u = uCmd;
    return;
end
mc = m;                                  % kerja pada salinan state modulator
pulses = zeros(m.K, 1);
for j = 1:m.K
    [pulses(j), mc] = modulator_pdm(uCmd, mc);
end
m.acc = mc.acc;  m.u = mc.u;  m.n = mc.n;
m.pulses = pulses;
m.uMean  = mean(pulses);
u = m.uMean;                             % dorongan bersih satu periode
end
