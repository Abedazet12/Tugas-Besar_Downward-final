function [u, st, tel] = kontroler_2kit(st, yx, yth, P, G, H, cfg)
%KONTROLER_2KIT Satu langkah kendali; salinan urutan swingup_core.cpp.
%
%   [u, st, tel] = KONTROLER_2KIT(st, yx, yth, P, G, H, cfg)
%
%   HUKUM KENDALI TIDAK BERUBAH dibanding versi awal
%   (Matlab/swingup/cermin_firmware.m). Berkas ini salinan fungsi tersebut
%   dengan satu perbedaan: model prediksi memakai rk4_prop_2kit (parameter
%   kit hasil fit). Badan fungsi sengaja dibiarkan identik baris demi baris
%   supaya kesamaan hukum dapat diperiksa (uji_mandiri_2kit.m membandingkan
%   keluaran kedua fungsi untuk input yang sama).
%
%   st  : state internal firmware (lihat state_awal_2kit)
%   yx  : pengukuran posisi cart [m];  yth : pengukuran sudut [rad]
%   P   : parameter plant yang DIPERCAYA kontroler (plant nominal)
%   G   : gain swing-up (gain_2kit)
%   H   : syarat handover (syarat_2kit)
%   cfg : .est (0 = beda hingga 5 sampel, 1 = ELO), .visc, .kick, .trigCart,
%         .K (1x4), .L (4x2), .uMax, .Ts, .nsub
%
%   Urutan langkah identik dengan komentar swingup_core.h:
%     0. estimator (beda hingga memakai pengukuran langkah ini)
%     1. Ep, dE dari state estimasi
%     2. mode (kick / swing-up / balance) dan u_fb
%     3. feedforward gesek
%     4. saturasi -> duty yang diterapkan
%     5. syarat handover pada estimasi (2 sampel berurutan)
%     6. observer ELO (propagasi + koreksi L)
%     7. integral galat energi untuk langkah berikutnya

PI_F = pi;
phiMeas = wrap_pi(yth - PI_F);

% (0) estimator: riwayat pengukuran
if st.needInit
    st.zh = [yx; phiMeas; 0; 0];
    st.phiCont = phiMeas;
    st.phiPrev = phiMeas;
    st.needInit = false;
else
    st.phiCont = st.phiCont + wrap_pi(phiMeas - st.phiPrev);
    st.phiPrev = phiMeas;
end
st.xh5 = [yx; st.xh5(1:4)];
st.ph5 = [st.phiCont; st.ph5(1:4)];
st.nh5 = min(st.nh5 + 1, 5);
if cfg.est == 0
    st = estimate_fd(st, yx, phiMeas, P, cfg);
end

% (1) besaran energi
phi = st.zh(2);
w   = st.zh(4);
Ep  = 0.5*P.Jp*w^2 + P.mgl*(cos(phi) + 1);
dE  = P.E_upright - Ep;
tNow = st.k*cfg.Ts;

% (2) mode dan umpan balik
nKick = round(G.Tkick/cfg.Ts);
if cfg.kick && st.k < nKick
    mode = 1; ufb = G.uKick;
elseif ~st.trig
    mode = 2;
    [ufb, st] = swing_law(st, P, G, dE, tNow, cfg);
else
    mode = 3;
    ufb = -(cfg.K*st.zh);
end

% (3) feedforward gesek cart
if mode == 1 || mode == 2
    uff = G.ffGain*(P.Fk/P.ku)*tanh(G.ffSharp*ufb);
else
    uff = G.ffGain*(P.Fk/P.ku)*tanh(st.zh(3)/P.vs);
end
if cfg.visc
    uff = uff + (P.beq/P.ku)*st.zh(3);
end

% (4) saturasi
u = min(max(ufb + uff, -cfg.uMax), cfg.uMax);

% (5) syarat handover pada estimasi
st.fired = false;
if ~st.trig
    hit = abs(dE) <= H.dEThr*P.E_upright && abs(wrap_pi(phi)) <= H.phiThr && ...
          (phi*w <= 0);
    if cfg.trigCart
        hit = hit && abs(st.zh(1)) <= H.cartBox(1) && abs(st.zh(3)) <= H.cartBox(2);
    end
    if hit, st.cnt = st.cnt + 1; else, st.cnt = 0; end
    if st.cnt >= H.trigDwell
        st.trig  = true;
        st.fired = true;
        st.integ = 0;
    end
end

% (6) observer ELO
if cfg.est ~= 0
    innov = [yx - st.zh(1); wrap_pi(phiMeas - st.zh(2))];
    st.zh = rk4_prop_2kit(st.zh, u, P, cfg.Ts, cfg.nsub);
    st.zh = st.zh + cfg.L*innov;
    st.zh(2) = wrap_pi(st.zh(2));
end

% (6b) duty untuk prediksi dua langkah estimator beda hingga
st.uPrev2 = st.uPrev1;
st.uPrev1 = u;

% (7) integral galat energi
if mode == 2
    st.integ = min(max(st.integ + cfg.Ts*dE, -G.IintMax), G.IintMax);
end

tel = struct('x',st.zh(1), 'phi',st.zh(2), 'xdot',st.zh(3), ...
             'phidot',st.zh(4), 'u',u, 'Ep',Ep, 'dE',dE, 'mode',mode);
st.k = st.k + 1;
end

% -------------------------------------------------------------------------
function st = estimate_fd(st, yx, phiW, P, cfg)
%ESTIMATE_FD Turunan simetris orde-4 pada sampel k-2 + prediksi 2 langkah.
if st.nh5 >= 5
    d  = 12*cfg.Ts;
    vx = (st.xh5(5) - 8*st.xh5(4) + 8*st.xh5(2) - st.xh5(1))/d;
    vp = (st.ph5(5) - 8*st.ph5(4) + 8*st.ph5(2) - st.ph5(1))/d;
    z  = [st.xh5(3); st.ph5(3); vx; vp];
    z  = rk4_prop_2kit(z, st.uPrev2, P, cfg.Ts, cfg.nsub);
    z  = rk4_prop_2kit(z, st.uPrev1, P, cfg.Ts, cfg.nsub);
    st.zh = [yx; wrap_pi(phiW); z(3); z(4)];
elseif st.nh5 >= 2
    st.zh = [yx; wrap_pi(phiW); ...
             (st.xh5(1) - st.xh5(2))/cfg.Ts; ...
             (st.ph5(1) - st.ph5(2))/cfg.Ts];
else
    st.zh = [yx; wrap_pi(phiW); 0; 0];
end
st.zh(2) = wrap_pi(st.zh(2));
end

% -------------------------------------------------------------------------
function [ufb, st] = swing_law(st, P, G, dE, tNow, cfg)
%SWING_LAW Model acuan cart berbatas + pelacak posisi (sw_hukum_swingup).
cphi  = cos(st.zh(2));
mlc   = P.ml*cphi;
B3loc = P.Jp*P.ku/(P.Mp*P.Jp - mlc^2);

aP = (G.ke*dE + G.ki*st.integ)*(st.zh(4)*cphi);
aP = min(max(aP,-G.aPump),G.aPump);

wStart = min(max(tNow/G.Tramp,0),1);
wb = min(max((G.xRefMax - abs(st.xr))/(G.xRefMax*(1 - G.barRef)),0),1);
aP = aP*wStart*wb;

aEff  = aP - G.wRef^2*st.xr - 2*G.zRef*G.wRef*st.vr;
vrNew = st.vr + cfg.Ts*aEff;
xrNew = st.xr + cfg.Ts*vrNew;
if abs(xrNew) > G.xRefMax
    xrNew = min(max(xrNew,-G.xRefMax),G.xRefMax);
    vrNew = 0;
end
st.xr = xrNew;
st.vr = vrNew;

ufb = aEff/B3loc + G.kp*(xrNew - st.zh(1)) + G.kd*(vrNew - st.zh(3));
ufb = min(max(ufb,-G.uSwMax),G.uSwMax);
end
