function S = sim_kaskade(Pplant, z0, Pnom, G, H, cfg, Ts, nsub, Tmax, tdec)
%SIM_KASKADE Simulasi lingkar tertutup: plant + kontroler firmware + estimator.
%
%   S = SIM_KASKADE(Pplant, z0, Pnom, G, H, cfg, Ts, nsub, Tmax, tdec)
%
%   Pplant : parameter PLANT yang disimulasikan (varian yang dibandingkan)
%   Pnom   : parameter NOMINAL firmware (parameter_plant.m). Kontroler,
%            estimator beda hingga, dan feedforward gesek memakai Pnom —
%            persis seperti firmware yang tidak tahu parameter sebenarnya.
%   cfg    : .est (0 = beda hingga), .visc, .kick, .trigCart, .K, .L, .uMax
%   Ts,nsub: 2 ms dan 2 sub-langkah (sama dengan firmware)
%   tdec   : desimasi log (5 = 100 Hz, sama dengan telemetri)
%
%   Urutan satu langkah identik dengan cermin_firmware.m / swingup_core.cpp:
%   estimasi -> hukum kendali -> feedforward -> saturasi -> syarat handover
%   -> observer. Yang berbeda hanya objek yang dimajukan: Pplant, bukan Pnom.
%
%   Keluaran S: t, x, xm, phi, phim, u, mode, xdot, phidot, trig, tHand

nT   = round(Tmax/Ts);
nLog = floor(nT/tdec) + 1;
S.t = zeros(nLog,1); S.x = zeros(nLog,1); S.xm = zeros(nLog,1);
S.phi = zeros(nLog,1); S.phim = zeros(nLog,1); S.u = zeros(nLog,1);
S.mode = zeros(nLog,1); S.xdot = zeros(nLog,1); S.phidot = zeros(nLog,1);
S.Ep = zeros(nLog,1); S.trig = false(nLog,1);
S.tHand = NaN; S.zAkhir = z0; S.nLog = 0; S.alasan = '';

z = z0(:);
st = state_awal();
fallCnt = 0;
k = 0;

for i = 1:nT
    tt = (i-1)*Ts;
    % pengukuran terkuantisasi (encoder), sama dengan simulasi_swingup
    yx  = round(z(1)/Pnom.xpc)*Pnom.xpc;
    phq = round(wrap_pi(z(2))/Pnom.thpc)*Pnom.thpc;
    yth = wrap_pi(phq) + pi;

    [u, st, tel] = cermin_firmware(st, yx, yth, Pnom, G, H, cfg);

    if st.fired && isnan(S.tHand), S.tHand = tt; end

    if mod(i-1, tdec) == 0
        k = k + 1;
        if k > nLog, break; end
        S.t(k) = tt; S.x(k) = z(1); S.xm(k) = yx;
        S.phi(k) = wrap_pi(z(2)); S.phim(k) = wrap_pi(phq);
        S.u(k) = u; S.mode(k) = tel.mode;
        S.xdot(k) = tel.xdot; S.phidot(k) = tel.phidot;
        S.Ep(k) = tel.Ep; S.trig(k) = st.trig;
    end

    z = plant_maju(z, u, Pplant, Ts, nsub);

    if abs(z(1)) > H.xLim
        S.alasan = 'batas |x| XLIM'; break
    end
    if st.trig && abs(wrap_pi(z(2))) > H.phiFall
        fallCnt = fallCnt + 1;
        if fallCnt > round(H.fallTime/Ts)
            S.alasan = 'jatuh setelah handover'; break
        end
    else
        fallCnt = 0;
    end
end

S.nLog = k;
S.zAkhir = z;
fn = fieldnames(S);
for j = 1:numel(fn)
    if numel(S.(fn{j})) == nLog && k > 0
        S.(fn{j}) = S.(fn{j})(1:k);
    end
end
end


% ======================================================================
function st = state_awal()
%STATE_AWAL State internal firmware pada awal run (sama dengan simulasi_swingup).
st = struct('xr',0,'vr',0,'integ',0,'zh',[0;0;0;0],'trig',false,'cnt',0, ...
            'k',0,'needInit',true,'fired',false, ...
            'xh5',zeros(5,1),'ph5',zeros(5,1),'nh5',0, ...
            'phiCont',0,'phiPrev',0,'uPrev1',0,'uPrev2',0);
end
