function H = syarat_2kit()
%SYARAT_2KIT Syarat handover yang dipakai kontroler robust dua kit.
%
%   H = SYARAT_2KIT() mengembalikan syarat trigger dan batas keselamatan.
%
%   NILAI TIDAK DIUBAH dari Matlab/syarat_handover.m (bagian 6.1 dokumen
%   LQR): |dE|/E* <= 1 %, |phi| <= 30 deg, phi*phidot <= 0, dua sampel
%   berurutan, kotak cart tidak menjadi syarat. Yang disetel ulang pada
%   pekerjaan ini hanya GAIN kontroler (LQR dan hukum swing-up), bukan syarat
%   handover, sehingga perbandingan dengan versi awal bersih.
%
%   Kotak cart |x| <= 30 mm, |xdot| <= 0,15 m/s tetap dinilai di laporan
%   (H.trigCart = false berarti tidak dipakai sebagai syarat trigger).

H.dEThr     = 0.010;              % |dE|/E* <= 1,0 %
H.phiThr    = 30*pi/180;          % |phi| <= 30 derajat (0,5236 rad)
H.trigDwell = 2;                  % syarat harus terpenuhi 2 sampel berurutan
H.trigCart  = false;              % false = kotak cart tidak menjadi syarat
H.cartBox   = [0.030 0.150];      % |x| <= 30 mm, |xdot| <= 0,15 m/s (dinilai)
H.xLim      = 0.100;              % batas keras |x| [m]
H.phiFall   = 1.20;               % |phi| > 1,20 rad dianggap jatuh [rad]
H.fallTime  = 0.250;              % lama |phi| > phiFall sebelum motor mati [s]
end
