function V = varian_elo()
%VARIAN_ELO Parameter desain tiga varian observer ELO.
%
%   V = VARIAN_ELO() mengembalikan struct array dengan medan:
%     nama   : 'baku' | 'cepat' | 'halus'
%     qscale : skala Q proses (lihat elo_gain)
%     qacc   : [ax aw] ketidakpastian percepatan [m/s^2, rad/s^2]
%     kgain  : pengali gain Riccati (1 = Riccati apa adanya)
%
%   Angka identik dengan header elo_baku.h / elo_cepat.h / elo_halus.h di
%   firmware; kecocokan gain L diperiksa cek_konsistensi_firmware.m.

V = struct('nama', {}, 'qscale', {}, 'qacc', {}, 'kgain', {});
V(1) = struct('nama','baku',  'qscale',10.00, 'qacc',[1.0 3.0], 'kgain',1.00);
V(2) = struct('nama','cepat', 'qscale', 5.00, 'qacc',[1.0 3.0], 'kgain',1.70);
V(3) = struct('nama','halus', 'qscale', 0.15, 'qacc',[1.0 3.0], 'kgain',1.30);
end
