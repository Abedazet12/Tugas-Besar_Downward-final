function G = gain_swingup()
%GAIN_SWINGUP Gain hukum swing-up yang dipakai firmware (satu sumber angka).
%
%   G = GAIN_SWINGUP() mengembalikan gain fase swing-up. Nilai di bawah
%   identik dengan blok defaultParams() di esp32_swingup.ino (baris 301-306)
%   dan diperiksa ulang oleh cek_konsistensi_firmware.m.
%
%   Struktur hukum (swingup_core.cpp, swingLaw):
%     a_pompa = sat((ke*dE + ki*int dE) * phidot*cos(phi), +-aPump)
%     x_r''   = a_pompa - wRef^2*x_r - 2*zRef*wRef*x_r',  |x_r| <= xRefMax
%     u       = a_eff/B3(phi) + kp*(x_r - x) + kd*(v_r - xdot)
%
%   Satuan: ke [m/s^2/(J.rad/s)], ki [m/s^2/(J.s.rad/s)], aPump [m/s^2],
%   wRef [rad/s], xRefMax [m], kp [duty/m], kd [duty/(m/s)].

G.ke      = 8.00;    % gain proporsional galat energi (pompa)
G.ki      = 0.050;   % gain integral galat energi (pompa)
G.aPump   = 4.50;    % batas percepatan pompa [m/s^2]
G.wRef    = 2.50;    % frekuensi alam model acuan [rad/s]
G.zRef    = 0.70;    % rasio redaman model acuan [-]
G.xRefMax = 0.080;   % batas amplitudo lintasan acuan [m]
G.barRef  = 0.75;    % pompa memudar mulai 0,75*xRefMax [-]
G.kp      = 130.0;   % pelacak posisi cart [duty/m]
G.kd      = 4.03;    % pelacak kecepatan cart [duty/(m/s)]
G.uSwMax  = 1.00;    % saturasi duty fase swing-up [-]

% Feedforward gesek dan start-up (sama dengan cfg di MATLAB old dan .ino).
G.ffGain  = 1.0;     % 1 = pembatalan penuh Fk
G.ffSharp = 20.0;    % ketajaman tanh(ffSharp*u) [1/duty]
G.Tramp   = 0.400;   % lama ramp start-up pompa [s]
G.Tkick   = 0.030;   % lama pulsa kick [s]
G.uKick   = 0.35;    % duty pulsa kick [-]
G.IintMax = 2.0;     % batas |integral galat energi| [J.s]
end
