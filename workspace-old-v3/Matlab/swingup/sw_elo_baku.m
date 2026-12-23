function e = sw_elo_baku()
%SW_ELO_BAKU Parameter observer ELO varian "baku" (nilai dokumen dan firmware).
%
%   e = SW_ELO_BAKU() mengembalikan parameter varian sebagai struct:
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
%     Program-(Code)/Swing-Up-Kit-Pendulum/esp32_swingup/elo_baku.h
%   Berkas itu memuat gain L yang sama (6 desimal) untuk ESP32; kecocokannya
%   diperiksa sw_cek_elo_fw.m.
%
%   Nilai desain (sw_banding_elo.m, MATLAB R2024b):
%     L =
%        0,776866  -0,000006
%       -0,008721   0,337057
%      246,288861   0,001965
%       -9,341931  34,161108
%   rho(Ad-L*C) = 0,855 di tegak (0,845..0,855 pada phi 0..180 deg);
%   lantai derau phidot 22,9 mrad/s; T5 galat 40 ms.
%
%   Catatan: angka L di atas berbeda ≤3,1e-5 dari p.L yang tertulis langsung
%   di esp32_swingup.ino sebelum varian dipecah per berkas (angka lama dibuat
%   dari parameter desain yang sudah dibulatkan). Perilaku kendali sama;
%   elo_baku.h sekarang memakai angka di atas supaya kedua sisi identik.

e = struct();
e.nama       = 'baku';
e.qscale     = 10.0;
e.qacc       = [1.0 3.0];
e.kgain      = 1.00;
e.keterangan = 'bawaan dokumen dan firmware; rho(tegak) = 0,855';
end
