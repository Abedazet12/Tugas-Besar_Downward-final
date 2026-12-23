function [R, T] = jalankan_kaskade_2kit(Pplant, Pnom, G, H, K, Z0, opt)
%JALANKAN_KASKADE_2KIT Simulasi kaskade swing-up -> handover -> LQR.
%
%   [R, T] = JALANKAN_KASKADE_2KIT(Pplant, Pnom, G, H, K, Z0, opt)
%
%   Pplant : parameter plant yang DISIMULASIKAN (kit2/kit3/varian uji)
%   Pnom   : parameter yang DIPERCAYA kontroler (plant nominal hasil
%            parameter_plant_2kit). Model inversi B3, feedforward gesek, dan
%            energi memakai Pnom -- seperti firmware yang tidak tahu
%            parameter kit yang dipasang.
%   G, H   : gain swing-up dan syarat handover
%   K      : gain LQR 1x4 (duty per [m rad m/s rad/s])
%   Z0     : 4 x N keadaan awal
%   opt    : setelan (semua opsional):
%            .Ts 2e-3  .nsub 2  .Tmax 14.0  .uMax 1.0
%            .est 0 (beda hingga) | 1 (ELO, butuh .L)
%            .L 4x2  .kick true  .visc true  .trigCart H.trigCart
%            .derau 0 (std derau posisi [m]), .derauPhi 0 [rad]
%            .tunda 0 (tunda aktuator [s], dibulatkan ke sampel)
%            .benih 1 (benih RNG per kondisi awal, agar reproducible)
%
%   Keluaran
%     R : struct 1xN metrik per kondisi awal (definisi sama dengan
%         Matlab/bandingkan_plant/metrik.m supaya dapat dibandingkan dengan
%         hasil log):
%         tHand, maxX, maxU, fell, alasan, Efrac (Ep maks / E*),
%         oscAmp (1-3 s setelah handover), tSettle, maxPhiBal, maxXBal,
%         uRmsBal, uSatFrac, okBal, ok
%     T : struct 1xN jejak (t, x, phi, u, mode, Ep) untuk gambar
%
%   Urutan satu langkah identik dengan kontroler_2kit / swingup_core.cpp.
%   Plant dimajukan plant_2kit (termasuk kondisi stik bila Pplant.stik).

if nargin < 7, opt = struct(); end
def = struct('Ts',2e-3, 'nsub',2, 'Tmax',14.0, 'uMax',1.0, ...
             'est',0, 'L',zeros(4,2), 'kick',true, 'visc',true, ...
             'trigCart',H.trigCart, 'derau',0, 'derauPhi',0, ...
             'tunda',0, 'benih',1);
fn = fieldnames(def);
for i = 1:numel(fn)
    if ~isfield(opt,fn{i}), opt.(fn{i}) = def.(fn{i}); end
end

Ts   = opt.Ts;
nsub = opt.nsub;
nT   = round(opt.Tmax/Ts);
nd   = round(opt.tunda/Ts);          % tunda dalam sampel
N    = size(Z0,2);

cfg = struct('est',opt.est, 'visc',opt.visc, 'kick',opt.kick, ...
             'trigCart',opt.trigCart, 'K',K, 'L',opt.L, ...
             'uMax',opt.uMax, 'Ts',Ts, 'nsub',nsub);

R = repmat(struct('tHand',NaN, 'maxX',0, 'maxU',0, 'fell',false, ...
    'alasan','', 'Efrac',0, 'EfracTrue',0, 'phiMin',NaN, 'oscAmp',NaN, ...
    'tSettle',NaN, 'maxPhiBal',NaN, 'maxXBal',NaN, 'uRmsBal',NaN, ...
    'uSatFrac',NaN, 'uSatAll',NaN, 'minAbsPhi',NaN, 'okBal',false, ...
    'ok',false, 'n',0), 1, N);
T = repmat(struct('t',[], 'x',[], 'phi',[], 'u',[], 'mode',[], 'Ep',[], ...
                  'Etrue',[]), 1, N);

for j = 1:N
    rng(opt.benih + j - 1, 'twister');       % reproducible per kondisi awal
    z  = Z0(:,j);
    st = state_awal_2kit();

    t   = zeros(1,nT);
    x   = zeros(1,nT);
    phi = zeros(1,nT);
    uu  = zeros(1,nT);
    md  = zeros(1,nT);
    Ep  = zeros(1,nT);
    EpT = zeros(1,nT);

    tHand = NaN; fell = false; alasan = 'selesai';
    maxX = 0; maxU = 0; Emax = 0; EmaxT = 0; fallCnt = 0; n = 0;
    nSat = 0; minPhi = pi;
    if nd > 0, uq = zeros(1,nd+1); end

    for i = 1:nT
        tt = (i-1)*Ts;

        % pengukuran encoder: kuantisasi (dan derau bila diminta)
        yx  = round(z(1)/Pnom.xpc)*Pnom.xpc;
        phq = round(wrap_pi(z(2))/Pnom.thpc)*Pnom.thpc;
        if opt.derau > 0 || opt.derauPhi > 0
            yx  = yx  + opt.derau*randn();
            phq = wrap_pi(phq + opt.derauPhi*randn());
        end
        yth = wrap_pi(phq) + pi;

        [u, st, tel] = kontroler_2kit(st, yx, yth, Pnom, G, H, cfg);

        % tunda aktuator (ZOH sebelum tunda)
        if nd > 0
            uapp = uq(1);
            uq = [uq(2:end), u];
        else
            uapp = u;
        end

        % rekam
        n = n + 1;
        t(n)=tt; x(n)=z(1); phi(n)=wrap_pi(z(2)); uu(n)=uapp; md(n)=tel.mode;
        Ep(n)=tel.Ep;
        EpT(n) = 0.5*Pplant.Jp*z(4)^2 + Pplant.mgl*(cos(z(2)) + 1);

        maxX = max(maxX, abs(z(1)));
        maxU = max(maxU, abs(uapp));
        Emax = max(Emax, tel.Ep);
        % energi SEBENARNYA (kebenaran plant), bukan estimasi kontroler
        eT = 0.5*Pplant.Jp*z(4)^2 + Pplant.mgl*(cos(z(2)) + 1);
        EmaxT = max(EmaxT, eT);
        nSat = nSat + (abs(uapp) >= 0.999*opt.uMax);
        minPhi = min(minPhi, abs(wrap_pi(z(2))));
        if st.fired && isnan(tHand), tHand = tt; end

        % jatuh hanya dinilai setelah handover
        if st.trig
            if abs(wrap_pi(z(2))) > H.phiFall
                fallCnt = fallCnt + 1;
                if fallCnt > round(H.fallTime/Ts)
                    fell = true; alasan = 'jatuh setelah handover'; break
                end
            else
                fallCnt = 0;
            end
        end

        z = plant_2kit(z, uapp, Pplant, Ts, nsub);

        if abs(z(1)) > H.xLim, alasan = 'batas |x| XLIM'; break; end
    end

    t = t(1:n); x = x(1:n); phi = phi(1:n); uu = uu(1:n);
    md = md(1:n); Ep = Ep(1:n); EpT = EpT(1:n);

    r = R(j);
    r.tHand  = tHand;
    r.maxX   = maxX;
    r.maxU   = maxU;
    r.fell   = fell;
    r.alasan = alasan;
    r.Efrac  = Emax/Pnom.E_upright;
    r.EfracTrue = EmaxT/Pplant.E_upright;
    r.n      = n;
    r.uSatAll   = nSat/max(n,1);
    if isfinite(minPhi)
        r.minAbsPhi = minPhi;
        r.phiMin    = minPhi;
    end

    if ~isnan(tHand)
        m = t >= tHand + 1.0 & t <= tHand + 3.0;
        if nnz(m) > 5, r.oscAmp = (max(x(m)) - min(x(m)))/2; end

        % fase balance dinilai 0,5 s setelah handover (syarat trigger masih
        % mengizinkan |phi| sampai 30 deg pada 0,5 s pertama)
        iB = find(t >= tHand + 0.5, 1);
        if isempty(iB), iB = find(t >= tHand, 1); end
        if ~isempty(iB)
        xb = x(iB:end); pb = phi(iB:end); tb = t(iB:end); ub = uu(iB:end);
        r.maxPhiBal = max(abs(pb));
        r.maxXBal   = max(abs(xb));
        r.uRmsBal   = sqrt(mean(ub.^2));
        r.uSatFrac  = mean(abs(ub) >= 0.999*opt.uMax);
        k = find(abs(xb) >= 0.005, 1, 'last');
        if isempty(k)
            r.tSettle = 0;
        elseif k < numel(tb)
            r.tSettle = tb(k+1) - tHand;
        end
        r.okBal = (r.maxPhiBal < 0.35) && (r.maxXBal <= H.xLim);
        end
    end

    r.ok = ~isnan(tHand) && ~fell && maxX <= H.xLim && r.okBal;
    if isnan(tHand) && strcmp(alasan,'selesai'), alasan = 'tidak handover'; end
    r.alasan = alasan;

    R(j) = r;
    T(j) = struct('t',t, 'x',x, 'phi',phi, 'u',uu, 'mode',md, 'Ep',Ep, ...
                  'Etrue',EpT);
end
end
