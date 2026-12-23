function H = syarat_handover()
%SYARAT_HANDOVER Syarat handover yang dipakai firmware (satu sumber angka).
%
%   H = SYARAT_HANDOVER() mengembalikan tiga syarat trigger bagian 6.1
%   dokumen LQR (|dE|/E* <= 1%, |phi| <= 30 deg, phi*phidot <= 0), jumlah
%   sampel berurutan, kotak cart tabel 14 (dinilai, bukan syarat pada
%   TRIG 0), serta batas keselamatan.
%
%   Nilai identik dengan esp32_swingup.ino (baris 310-315) dan diperiksa
%   ulang oleh cek_konsistensi_firmware.m.

H.dEThr     = 0.010;              % |dE|/E* <= 1,0%
H.phiThr    = 30*pi/180;          % |phi| <= 30 derajat (0,5236 rad)
H.trigDwell = 2;                  % syarat harus terpenuhi 2 sampel berurutan
H.trigCart  = false;              % false = kotak cart tidak menjadi syarat
H.cartBox   = [0.030 0.150];      % |x| <= 30 mm, |xdot| <= 0,15 m/s (dinilai)
H.xLim      = 0.100;              % batas keras |x| [m]
H.phiFall   = 1.20;               % |phi| > 1,20 rad dianggap jatuh [rad]
H.fallTime  = 0.250;              % lama |phi| > phiFall sebelum motor dimatikan [s]
end
