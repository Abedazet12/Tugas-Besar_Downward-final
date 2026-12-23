function e = sw_elo_halus()
%SW_ELO_HALUS Parameter observer ELO varian "halus" (derau estimasi terkecil).
%
%   e = SW_ELO_HALUS() mengembalikan parameter varian sebagai struct:
%     e.nama       nama varian
%     e.qscale     skala Q proses (lihat sw_elo_design)
%     e.qacc       [ax aw] ketidakpastian percepatan [m/s^2, rad/s^2]
%     e.kgain      pengali gain Riccati (1 = Riccati apa adanya)
%     e.keterangan ringkasan sifat varian
%
%   Gain tidak disimpan di sini: sw_elo_design menghitungnya dari parameter
%     L = kgain * L_Riccati(qscale, qacc)
%   sehingga berkas ini satu-satunya sumber angka desain.
%
%   Pasangan di firmware:
%     Program-(Code)/Swing-Up-Kit-Pendulum/esp32_swingup/elo_halus.h
%   Berkas itu memuat gain L yang sama (6 desimal) untuk ESP32; kecocokannya
%   diperiksa sw_cek_elo_fw.m.
%
%   Titik kerja (qscale 0,15; kgain 1,3) adalah titik paling halus yang masih
%   memenuhi syarat T5 < 60 ms: derau kuantisasi 4,4x lebih kecil dan duty
%   fase balance 4,1x lebih halus daripada baku, dengan T5 54 ms. Titik yang
%   lebih halus (qscale 0,02; kgain 1,5) memberi derau 8,5x lebih kecil
%   tetapi T5 94 ms, jadi ditolak untuk syarat ini.
%
%   Nilai desain (sw_banding_elo.m, MATLAB R2024b):
%     L =
%        0,515343  -0,000005
%       -0,007439   0,175423
%       63,655842   0,003153
%       -6,078049   6,346657
%   rho(Ad-L*C) = 0,915 di tegak (0,903..0,915 pada phi 0..180 deg);
%   lantai derau phidot 5,3 mrad/s (baku 22,9); T5 galat 54 ms dan T2 100 ms
%   (baku 40/42 ms). Keuntungan: galat RMS fase swing 5,5 mrad/s (baku 24,6)
%   dan duty fase balance 4,1x lebih halus.

e = struct();
e.nama       = 'halus';
e.qscale     = 0.15;
e.qacc       = [1.0 3.0];
e.kgain      = 1.30;
e.keterangan = 'derau kuantisasi 4,4x lebih kecil dan duty 4,1x lebih halus; T5 54 ms (< 60 ms)';
end
