function [G, K] = gain_2kit()
%GAIN_2KIT Gain kontroler robust dua kit (satu sumber angka).
%
%   [G, K] = GAIN_2KIT() mengembalikan gain fase swing-up G dan gain LQR K
%   yang dipakai bersama untuk Kit 2 dan Kit 3.
%
%   HUKUM KENDALI TIDAK BERUBAH dibanding versi awal (Matlab/gain_swingup.m
%   dan Matlab/lqr/desain_lqr.m); yang berubah hanya NILAI gain, hasil
%   sapuan ulang pada parameter plant hasil fit (parameter_plant_2kit).
%
%   Struktur hukum swing-up (kontroler_2kit, swingLaw):
%     a_pompa = sat((ke*dE + ki*int dE) * phidot*cos(phi), +-aPump)
%     x_r''   = a_pompa - wRef^2*x_r - 2*zRef*wRef*x_r',  |x_r| <= xRefMax
%     u       = a_eff/B3(phi) + kp*(x_r - x) + kd*(v_r - xdot)
%
%   Perubahan terhadap versi awal dan alasannya (rincian di hasil/):
%     aPump 4,50 -> 3,25 : otoritas bersih kit2 hanya a_net1 = 4,65 m/s^2;
%                          aPump di atas ~0,7*a_net1 membuat referensi jenuh
%                          dan pompa berhenti (wb -> 0).
%     kp     130 -> 90   : bandwidth pelacak sqrt(B3*kp) turun dari 60 ke
%                          50 rad/s; kp 130 pada plant fit membuat pelacak
%                          menjenuhkan duty dan cart memantul di batas rel.
%     kd    4,03 -> 2,54 : mengikuti aturan desain zeta 0,7 pada kp baru.
%     ke     8,0 -> 12,0 : pompa lebih awal mencapai batas aPump.
%     uKick 0,35 -> 1,00 : duty breakaway plant fit 0,72-0,76, kick lama
%                          (0,35) tidak mampu melepas cart dari gesek statik.
%   Nilai lain (ki, wRef, zRef, xRefMax, barRef, ffGain, ffSharp, Tramp,
%   Tkick, IintMax, uSwMax) TIDAK diubah.
%
%   Satuan: ke [m/s^2/(J.rad/s)], ki [m/s^2/(J.s.rad/s)], aPump [m/s^2],
%   wRef [rad/s], xRefMax [m], kp [duty/m], kd [duty/(m/s)],
%   K [duty per (m, rad, m/s, rad/s)].
%
%   Lihat juga KONTROLER_2KIT, DESAIN_SWINGUP_2KIT, DESAIN_LQR_2KIT.

% ------------------------------- SWING-UP --------------------------------
G.ke      = 12.00;   % gain proporsional galat energi (pompa)
G.ki      = 0.050;   % gain integral galat energi (pompa)
G.aPump   = 3.25;    % batas percepatan pompa [m/s^2]
G.wRef    = 2.50;    % frekuensi alam model acuan [rad/s]
G.zRef    = 0.70;    % rasio redaman model acuan [-]
G.xRefMax = 0.080;   % batas amplitudo lintasan acuan [m]
G.barRef  = 0.75;    % pompa memudar mulai 0,75*xRefMax [-]
G.kp      = 90.0;    % pelacak posisi cart [duty/m]
G.kd      = 2.542;   % pelacak kecepatan cart = 2*zRef*sqrt(kp/B3n)
G.uSwMax  = 1.00;    % saturasi duty fase swing-up [-]
G.ffGain  = 1.0;     % 1 = pembatalan penuh Fk
G.ffSharp = 20.0;    % ketajaman tanh(ffSharp*u) [1/duty]
G.Tramp   = 0.400;   % lama ramp start-up pompa [s]
G.Tkick   = 0.030;   % lama pulsa kick [s]
G.uKick   = 1.00;    % duty pulsa kick [-]
G.IintMax = 2.0;     % batas |integral galat energi| [J.s]

% --------------------------------- LQR -----------------------------------
% Kandidat A32 pada desain_lqr_2kit.m: fraksi kotak handover kit terburuk
% 21 % (kit2) dan 24 % (kit3), norma gain terkecil di antara kandidat terbaik.
% Kutub closed-loop kit2 -2,40 1/s, kit3 -2,16 1/s; stabil untuk faktor
% gain aktuator k >= 0,108.
K = [-8.3333, +18.3797, -6.4122, +2.4414];
end
