function [u, st, tel] = cermin_firmware(st, yx, yth, P, G, H, cfg)
%CERMIN_FIRMWARE Satu langkah kendali, salinan urutan swingup_core.cpp.
%
%   [u, st, tel] = CERMIN_FIRMWARE(st, yx, yth, P, G, H, cfg)
%
%   st  : state internal firmware (lihat simulasi_swingup untuk inisialisasi)
%   yx  : pengukuran posisi cart [m];  yth : pengukuran sudut [rad]
%   P   : parameter plant (parameter_plant)
%   G   : gain swing-up (gain_swingup)
%   H   : syarat handover (syarat_handover)
%   cfg : .est (0 = beda hingga 5 sampel, 1 = ELO, 3 = ELO dengan duty
%         TEREALISASI; ketiganya ada di firmware EST 0|1|3), .visc, .kick,
%         .trigCart, .K (1x4), .L (4x2), .uMax, .Ts, .nsub, .clMode (opsional).
%         Nilai .est = 2 (ELO orde-reduksi: posisi & sudut dipaksa dari
%         pengukuran) HANYA ada di cermin ini, tidak dikirim ke firmware: di
%         uji_elo_balance.m hasilnya lebih buruk pada plant yang mismatch,
%         karena koreksi kecepatan dari selisih posisi memperkuat kuantisasi.
%
%   clMode (opsional, bawaan 0) memilih titik masuk closed-loop, sama dengan
%   Cfg.clMode di swingup_core.h:
%     0 : kick -> swing-up -> handover -> balance (perilaku lama)
%     1 : balance saja. Tanpa kick dan tanpa swing-up; selama |phi| > phiThr
%         firmware diam (mode 0, u = 0), setelah itu LQR. Dipakai untuk
%         percobaan "pendulum ditegakkan manual lalu balance".
%
%   Urutan langkah identik dengan komentar swingup_core.h:
%     0. estimator (beda hingga memakai pengukuran langkah ini)
%     0a. bawaan setelan bail-out dan ambang energi dEThr
%     1. Ep, dE dari state estimasi
%     1b. bail-out: prediksi LQR, lepaskan pendulum bila cart tak tertolong
%     2. mode (kick / swing-up / balance) dan u_fb
%     3. feedforward gesek
%     4. saturasi -> duty yang diterapkan
%     5. syarat handover pada estimasi (2 sampel berurutan)
%     6. observer ELO (propagasi + koreksi L)
%     7. integral galat energi untuk langkah berikutnya

PI_F = pi;
phiMeas = wrap_pi(yth - PI_F);

% (0a) bawaan setelan bail-out dan ambang energi (boleh ditimpa lewat cfg)
if ~isfield(cfg,'bail')    || isempty(cfg.bail),    cfg.bail = false;   end
if ~isfield(cfg,'xBail')   || isempty(cfg.xBail),   cfg.xBail = 0.120;  end
if ~isfield(cfg,'phiBail') || isempty(cfg.phiBail), cfg.phiBail = 1.05; end
if ~isfield(cfg,'phiReArm')|| isempty(cfg.phiReArm),cfg.phiReArm = 1.60; end
if ~isfield(cfg,'wCatch')  || isempty(cfg.wCatch),  cfg.wCatch = 2.00;   end
if ~isfield(cfg,'bailN')   || isempty(cfg.bailN),   cfg.bailN = 150;    end
if ~isfield(cfg,'Ad')      || isempty(cfg.Ad),      cfg.Ad = zeros(4);  end
if ~isfield(cfg,'Bd')      || isempty(cfg.Bd),      cfg.Bd = zeros(4,1);end
if ~isfield(st,'mustFall'), st.mustFall = false; end
if ~isfield(st,'recover'),  st.recover  = false; end
if ~isfield(st,'bailed'),   st.bailed   = false; end
if ~isfield(st,'bailNow'),  st.bailNow  = false; end
if ~isfield(st,'predMax'),  st.predMax  = NaN;   end
cfg.ffGain = G.ffGain;      % dipakai prediksi bail-out
dEthr = H.dEThr;
if isfield(cfg,'dEThr') && ~isempty(cfg.dEThr), dEthr = cfg.dEThr; end
balOnly = isfield(cfg, 'clMode') && ~isempty(cfg.clMode) && cfg.clMode == 1;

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
elseif cfg.est == 2
    % ELO orde-reduksi (EST 2): st.zh adalah PREDIKSI untuk waktu k. Inovasi
    % mengoreksi kecepatan saja; posisi dan sudut dipaksa sama dengan
    % pengukuran, jadi loop posisi tidak bergantung model. Sama dengan
    % swingup_core.cpp langkah (0b).
    innov = [yx - st.zh(1); wrap_pi(phiMeas - st.zh(2))];
    st.zh = st.zh + cfg.L2*innov;
    st.zh(1) = yx;
    st.zh(2) = wrap_pi(phiMeas);
elseif cfg.est == 3
    % ELO dengan duty TEREALISASI (EST 3, usulan): majukan dulu dengan
    % rata-rata duty yang BENAR-BENAR dikirim modulator pada periode
    % sebelumnya (bukan duty yang diminta), baru koreksi dengan pengukuran
    % langkah ini. Sama dengan swingup_core.cpp langkah (0c).
    uR = 0;
    if isfield(cfg,'uReal') && ~isempty(cfg.uReal), uR = cfg.uReal; end
    st.zh = rk4_prop(st.zh, uR, P, cfg.Ts, cfg.nsub);
    st.zh(2) = wrap_pi(st.zh(2));
    innov = [yx - st.zh(1); wrap_pi(phiMeas - st.zh(2))];
    st.zh = st.zh + cfg.L*innov;
    st.zh(2) = wrap_pi(st.zh(2));
end

% (1) besaran energi
phi = st.zh(2);
w   = st.zh(4);
Ep  = 0.5*P.Jp*w^2 + P.mgl*(cos(phi) + 1);
dE  = P.E_upright - Ep;
tNow = st.k*cfg.Ts;

% (1b) BAIL-OUT: bila LQR diperkirakan tidak bisa menyelamatkan cart tanpa
% menabrak rel (atau pendulum sudah tidak mungkin ditangkap), lepaskan
% pendulum: keluar dari mode balance, kembalikan model acuan swing-up ke nol,
% dan wajibkan pendulum jatuh dulu (|phi| > cfg.phiReArm) sebelum handover
% berikutnya. Sama dengan swingup_core.cpp langkah (1b).
st.bailNow = false;
if st.trig && cfg.bail && ~balOnly
    [bad, mxPred] = bail_predict(st.zh, P, cfg);
    if abs(st.zh(2)) > cfg.phiBail || abs(st.zh(1)) > cfg.xBail*1.25
        bad = true;
    end
    if bad
        st.trig = false; st.cnt = 0; st.integ = 0;
        st.xr = 0; st.vr = 0;
        st.mustFall = true; st.bailed = true; st.recover = true; st.bailNow = true;
        st.predMax = mxPred;
    end
end

% (2) mode dan umpan balik
% clMode 1 (balance saja): tanpa kick dan tanpa swing-up; menunggu (mode 0,
% u = 0) sampai |phi| <= phiThr lalu mode 3 = LQR. Sama dengan swingup_core.cpp.
nKick = round(G.Tkick/cfg.Ts);
if cfg.kick && ~balOnly && st.k < nKick
    mode = 1; ufb = G.uKick;
elseif ~st.trig
    if balOnly
        mode = 0; ufb = 0;
    else
        mode = 2;
        [ufb, st] = swing_law(st, P, G, dE, tNow, cfg);
    end
else
    mode = 3;
    ufb = -(cfg.K*st.zh);
end

% (3) feedforward gesek cart
if mode == 1 || mode == 2
    uff = G.ffGain*(P.Fk/P.ku)*tanh(G.ffSharp*ufb);
elseif mode == 3
    % fase balance: gaya gesek model dibagi ku, ikut dua suku bila P.vst > 0.
    % Sama dengan ffric_cart() di swingup_core.cpp versi complete.
    uff = G.ffGain*ffric_cart(P, st.zh(3))/P.ku;
else
    uff = 0;                 % mode 0: motor nol, tanpa feedforward
end
if cfg.visc && mode ~= 0
    uff = uff + (P.beq/P.ku)*st.zh(3);
end

% (4) saturasi
u = min(max(ufb + uff, -cfg.uMax), cfg.uMax);

% (4b) HOOK MODULATOR - TAMBAHAN, BUKAN bagian swingup_core.cpp.
% Dipakai Matlab/alternatif-solusi-amplitudo-cart untuk menguji realisasi duty
% sebagai PDM (|u| tetap, rata-rata lokal = u_cmd). Letaknya sengaja DI SINI,
% sebelum langkah (6) observer dan (6b) penyimpanan uPrev, supaya estimator
% beda hingga maupun observer ELO sama-sama memakai duty yang benar-benar
% diterapkan. Bila cfg.modFcn kosong (keadaan bawaan), langkah ini dilewati
% dan perilakunya identik dengan firmware asli.
if isfield(cfg, 'modFcn') && ~isempty(cfg.modFcn) && isfield(st, 'mod')
    aktifMod = true;
    if isfield(cfg, 'modAktifMode') && numel(cfg.modAktifMode) >= mode
        aktifMod = logical(cfg.modAktifMode(mode));
    end
    if aktifMod
        [u, st.mod] = cfg.modFcn(u, st.mod);
    end
end

% (5) syarat handover pada estimasi
% clMode 1: cukup |phi| <= phiThr (syarat energi dan tanda phi*phidot tidak
% relevan untuk penempatan manual). Sama dengan swingup_core.cpp.
st.fired = false;
if ~st.trig
    if st.mustFall
        % setelah bail: tunggu pendulum benar-benar jatuh, baru boleh handover
        if abs(wrap_pi(phi)) > cfg.phiReArm
            st.mustFall = false;
        end
        hit = false;
    elseif balOnly
        hit = abs(wrap_pi(phi)) <= H.phiThr;
    else
        hit = abs(dE) <= dEthr*P.E_upright && abs(wrap_pi(phi)) <= H.phiThr && ...
              (phi*w <= 0);
    end
    if st.recover && cfg.wCatch > 0
        % pemulihan setelah bail: jangan tangkap pendulum yang masih cepat
        hit = hit && abs(w) <= cfg.wCatch;
    end
    if cfg.trigCart
        hit = hit && abs(st.zh(1)) <= H.cartBox(1) && abs(st.zh(3)) <= H.cartBox(2);
    end
    if hit, st.cnt = st.cnt + 1; else, st.cnt = 0; end
    if st.cnt >= H.trigDwell
        st.trig  = true;
        st.fired = true;
        st.integ = 0;
        st.recover = false;
    end
end

% (6) observer ELO
if cfg.est == 1
    innov = [yx - st.zh(1); wrap_pi(phiMeas - st.zh(2))];
    st.zh = rk4_prop(st.zh, u, P, cfg.Ts, cfg.nsub);
    st.zh = st.zh + cfg.L*innov;
    st.zh(2) = wrap_pi(st.zh(2));
elseif cfg.est == 2
    % prediksi ke waktu k+1; koreksi kecepatan sudah dilakukan di langkah (0b)
    st.zh = rk4_prop(st.zh, u, P, cfg.Ts, cfg.nsub);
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
             'phidot',st.zh(4), 'u',u, 'Ep',Ep, 'dE',dE, 'mode',mode, ...
             'bail',st.bailNow, 'bailed',st.bailed, 'predMax',st.predMax);
st.k = st.k + 1;
end

% -------------------------------------------------------------------------
function [bad, mx] = bail_predict(zh, P, cfg)
%BAIL_PREDICT Prediksi LQR linear diskret: apakah |x| akan melewati xBail
%   sebelum cart berbalik? Model kecil (4 keadaan, horizon ~150 langkah =
%   300 ms) supaya bisa dijalankan tiap tick di firmware. Feedforward gesek
%   dianggap tetap sepanjang horizon (satu tanh per tick) supaya duty yang
%   diprediksi sebanding dengan yang benar-benar diterapkan.
bad = false; mx = 0; z = zh(:);
um = 1;
if isfield(cfg,'uMax') && ~isempty(cfg.uMax), um = cfg.uMax; end
% feedforward gesek dianggap tetap sepanjang horizon (satu tanh), supaya
% prediksi memakai duty yang sebanding dengan yang benar-benar diterapkan
uff0 = 0;
if isfield(cfg,'visc') && ~isempty(cfg.visc) && cfg.visc
    uff0 = (P.beq/P.ku)*zh(3);
end
uff0 = uff0 + cfg.ffGain*(P.Fk/P.ku)*tanh(zh(3)/P.vs);
for i = 1:cfg.bailN
    u = -(cfg.K*z) + uff0;
    u = min(max(u, -um), um);
    u = u - uff0;      % gesek nyata membatalkan feedforward (model tanpa gesek)
    z = cfg.Ad*z + cfg.Bd*u;
    if abs(z(1)) > mx, mx = abs(z(1)); end
    if abs(z(1)) > cfg.xBail || abs(z(2)) > cfg.phiBail
        bad = true; return;
    end
end
end

% -------------------------------------------------------------------------
function F = ffric_cart(P, v)
%FFRIC_CART Gaya gesek cart [N]: satu suku atau dua suku (Stribeck).
%   Sama dengan ffric_cart() di swingup_core.cpp versi complete dan dengan
%   gesek_cart() di Matlab/bandingkan_plant/plant_maju.m.
if isfield(P, 'vst') && ~isempty(P.vst) && P.vst > 0
    r = v/P.vst;
    F = (P.Fk + (P.Fs - P.Fk)*exp(-r*r))*tanh(v/P.vs);
else
    F = P.Fk*tanh(v/P.vs);
end
end

% -------------------------------------------------------------------------
function st = estimate_fd(st, yx, phiW, P, cfg)
%ESTIMATE_FD Turunan simetris orde-4 pada sampel k-2 + prediksi 2 langkah.
if st.nh5 >= 5
    d  = 12*cfg.Ts;
    vx = (st.xh5(5) - 8*st.xh5(4) + 8*st.xh5(2) - st.xh5(1))/d;
    vp = (st.ph5(5) - 8*st.ph5(4) + 8*st.ph5(2) - st.ph5(1))/d;
    z  = [st.xh5(3); st.ph5(3); vx; vp];
    z  = rk4_prop(z, st.uPrev2, P, cfg.Ts, cfg.nsub);
    z  = rk4_prop(z, st.uPrev1, P, cfg.Ts, cfg.nsub);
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


