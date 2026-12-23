function e = sw_elo_cepat()
%SW_ELO_CEPAT Parameter observer ELO varian "cepat" (galat estimasi cepat redam).
%
%   e = SW_ELO_CEPAT() mengembalikan parameter varian sebagai struct:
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
%     Program-(Code)/Swing-Up-Kit-Pendulum/esp32_swingup/elo_cepat.h
%   Berkas itu memuat gain L yang sama (6 desimal) untuk ESP32; kecocokannya
%   diperiksa sw_cek_elo_fw.m.
%
%   Titik kerja (qscale 5, kgain 1,7) dipilih dari peta Pareto sw_banding_elo.m
%   sebagai varian tercepat yang masih lolos 9/9 kondisi awal kaskade. Titik
%   tercepat grid (qscale 10, kgain 2,0; T5 18 ms) gagal 4/9 karena derau
%   estimasi masuk ke hukum LQR.
%
%   Nilai desain (sw_banding_elo.m, MATLAB R2024b):
%     L =
%        1,212197  -0,000011
%       -0,015530   0,496656
%      335,320495   0,003387
%      -14,632320  42,483160
%   rho(Ad-L*C) = 0,767 di tegak (0,758..0,767 pada phi 0..180 deg);
%   lantai derau phidot 24,1 mrad/s; T5 galat 22 ms (baku 40 ms).
%   Harga: duty fase balance 1,4x lebih kasar daripada baku.

e = struct();
e.nama       = 'cepat';
e.qscale     = 5.0;
e.qacc       = [1.0 3.0];
e.kgain      = 1.70;
e.keterangan = 'konvergensi tercepat (T5 22 ms vs 40 ms) dengan 9/9 tangkap; derau dan duty paling kasar';
end
