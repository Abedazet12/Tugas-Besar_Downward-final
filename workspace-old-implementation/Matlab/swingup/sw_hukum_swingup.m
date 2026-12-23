function [ufb,aux] = sw_hukum_swingup(zc,dE,integ,P,cfg,G,wStart,xr,vr)
%SW_HUKUM_SWINGUP Hukum swing-up: model acuan cart berbatas + pelacak posisi.
%
%   [ufb,aux] = SW_HUKUM_SWINGUP(zc,dE,integ,P,cfg,G,wStart,xr,vr)
%
%   zc     : 4 x n keadaan kendali [x; phi; xdot; phidot]
%   dE     : 1 x n galat energi E* - Ep                          [J]
%   integ  : 1 x n integral galat energi (anti-windup di inti)    [J.s]
%   wStart : 1 x n bobot start-up pompa 0..1 (cfg.Tramp)
%   xr,vr  : 1 x n keadaan model acuan cart [m, m/s]
%
%   STRUKTUR (dua lapis)
%
%   1. Model acuan (lintasan cart yang diizinkan)
%
%        a_pompa = sat( (ke*dE + ki*int dE) * phidot*cos(phi), +-G.aPump )
%        v_r'    = a_pompa - G.wRef^2*x_r - 2*G.zRef*G.wRef*v_r
%        x_r'    = v_r,      |x_r| <= G.xRefMax   (batas keras)
%
%      a_pompa adalah hukum pompa energi klasik yang ditulis sebagai
%      PERCEPATAN cart, bukan duty. Karena tenaga pompa
%
%        dEp/dt = ml*cos(phi)*xddot*phidot = ml*a_pompa*(cos(phi)*phidot)
%               = ml*(ke*dE+ki*int dE)*(cos(phi)*phidot)^2  >= 0,
%
%      pompa selalu MENAMBAH energi pendulum (tidak bergantung tanda phidot
%      dan tidak pernah mengeluarkan energi) - sifat yang hilang begitu duty
%      disaturasi lalu bercampur dengan umpan balik posisi.
%      Suku -wRef^2*x_r - 2*zRef*wRef*v_r menahan x_r tetap di sekitar nol,
%      dan |x_r| <= xRefMax adalah batas keras: amplitudo lintasan acuan
%      tidak dapat melebihi G.xRefMax berapa pun besar galat energinya.
%
%   2. Pelacak posisi cart (bukan pengatur pusat massa)
%
%        u = a_ref/B3 + kp*(x_r - x) + kd*(v_r - xdot)
%        a_ref = a_pompa - wRef^2*x_r - 2*zRef*wRef*v_r,   B3 = Jp*ku/Delta
%
%      B3 = 15,7203 m/s^2 per duty adalah kolom B baris xddot pada model
%      linear (tabel 3 dokumen LQR), jadi a_ref/B3 adalah feedforward duty
%      untuk mempercepat cart sebesar a_ref. Suku kp, kd menolak reaksi
%      pendulum pada cart.
%
%   MENGAPA PELACAKAN POSISI, BUKAN HUKUM ENERGI LANGSUNG
%   Hukum energi langsung pada duty (u = ke*dE*phidot*cos(phi) + kc*(...))
%   menghasilkan |x| yang tumbuh sampai ratusan milimeter: begitu duty
%   tersaturasi, percepatan satu sisi bertahan hampir setengah periode alam
%   (0,39 s) dan memindahkan cart sejauh ~0,08*a meter sebelum arah pompa
%   berbalik. Dengan model acuan, lintasan cart DIBATASI lebih dulu, lalu
%   pelacak memaksa cart mengikutinya; percepatan yang benar-benar bekerja
%   pada pendulum tetap a_pompa. Batas |x| menjadi batas rancangan, bukan
%   akibat sampingan.
%
%   Keluaran
%     ufb : 1 x n duty fase swing-up, tersaturasi +-G.uSwMax, belum memuat
%           feedforward gesek.
%     aux : .aRef .aRefEff .xRef .vRef .xRefNew .vRefNew .aPump .ePos .eVel

if nargin < 9 || isempty(vr), vr = zeros(size(zc(1,:))); end
if nargin < 8 || isempty(xr), xr = zeros(size(zc(1,:))); end
if nargin < 7 || isempty(wStart), wStart = 1; end

Ts = cfg.Ts;
% Keuntungan duty -> percepatan cart. Pada model penuh, det(D) = Mp*Jp -
% (ml*cos(phi))^2 bergantung sudut, sehingga B3(phi) = Jp*ku/det(D) turun
% dari 15,72 m/s^2 per duty (phi = 0 atau 180 derajat) ke 11,46 m/s^2 per
% duty (phi = +-90 derajat). Feedforward memakai nilai lokal ini supaya
% kesalahan pelacakan tidak sistematis.
cphi  = cos(zc(2,:));
B3loc = P.Jp*P.ku./(P.Mp*P.Jp - (P.ml*cphi).^2);
B3    = P.Jp*P.ku/P.Delta;              % nilai nominal (phi = 0), untuk laporan

% (1) pompa energi sebagai percepatan cart, dibatasi G.aPump
aPump = (G.ke*dE + G.ki*integ).*(zc(4,:).*cos(zc(2,:)));
aPump = min(max(aPump,-G.aPump),G.aPump);
% penghalang amplitudo lintasan acuan: otoritas pompa memudar saat |x_r|
% mendekati xRefMax, sehingga |x_r| <= xRefMax dipenuhi tanpa saturasi keras.
% Ini tidak mengurangi pompa yang berguna: percepatan pompa memuncak di dasar
% ayunan (phi = 180 derajat, |phidot| maksimum) tepat ketika cart berada di
% tengah lintasan, dan menuju nol di titik balik cart.
wb = min(max((G.xRefMax - abs(xr))/(G.xRefMax*(1 - G.barRef)),0),1);
aPump = wStart.*wb.*aPump;

% (2) dinamika model acuan (osilator teredam yang digerakkan pompa)
aEff  = aPump - G.wRef^2*xr - 2*G.zRef*G.wRef*vr;
vrNew = vr + Ts*aEff;
xrNew = xr + Ts*vrNew;
% batas keras amplitudo lintasan acuan
hit   = abs(xrNew) > G.xRefMax;
xrNew = min(max(xrNew,-G.xRefMax),G.xRefMax);
vrNew(hit) = 0;

% (3) pelacak posisi: feedforward percepatan acuan + umpan balik PD
ePos = xrNew - zc(1,:);
eVel = vrNew - zc(3,:);
ufb  = aEff./B3loc + G.kp*ePos + G.kd*eVel;
ufb  = min(max(ufb,-G.uSwMax),G.uSwMax);

if nargout > 1
    aux = struct('aRef',aEff,'aPump',aPump,'xRef',xrNew,'vRef',vrNew, ...
                 'xRefNew',xrNew,'vRefNew',vrNew,'ePos',ePos,'eVel',eVel);
end
end
