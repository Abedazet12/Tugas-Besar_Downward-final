function [vx, vp] = fd_kecepatan(x, phi, Ts)
%FD_KECEPATAN Turunan simetris orde-4 dari data encoder (cermin estimateFd).
%
%   [vx, vp] = FD_KECEPATAN(x, phi, Ts)
%
%   x   : posisi cart terukur [m], N x 1
%   phi : sudut terukur [rad], N x 1 (sudah menerus/unwrap bila perlu)
%   Ts  : periode sampel data [s]
%
%   Keluaran vx [m/s] dan vp [rad/s], N x 1; NaN pada 2 sampel pertama dan
%   terakhir karena rumusnya butuh k-2..k+2.
%
%   Rumusnya sama dengan estimateFd() di swingup_core.cpp baris 142-143:
%       f'(k) = [f(k-2) - 8 f(k-1) + 8 f(k+1) - f(k+2)] / (12 Ts)
%   BEDA satu hal: firmware mengevaluasinya berpusat di k-2 (tanpa melihat
%   masa depan) lalu memajukan state dua langkah dengan model memakai duty
%   500 Hz; di sini rumus yang sama dievaluasi berpusat di k (zero phase)
%   karena log telemetri 100 Hz tidak memuat duty pada 500 Hz. Jadi kurva FD
%   di gambar adalah "FD tanpa prediksi dua langkah", dievaluasi pada laju
%   telemetri sehingga derau kuantisasinya lebih besar daripada di firmware.
%
%   Penguatan derau rumus ini = sqrt(130)/(12 Ts) per count kuantisasi. Pada
%   Ts = 10 ms: 4,0 mm/s untuk cart (xpc = 41,7 um) dan 0,15 rad/s untuk
%   sudut (thpc = 1,57 mrad). Di firmware (Ts = 2 ms) angka itu 5x lebih besar
%   per sampel, tetapi state dimajukan dengan model sehingga deraunya tersaring.
%
%   Lihat juga PLOT_STATE_ESTIMATOR.

x   = double(x(:));
phi = double(phi(:));
n   = numel(x);
vx  = nan(n, 1);
vp  = nan(n, 1);
if n < 5
    return;
end
k = (3:n-2).';
d = 12 * Ts;
vx(k) = (x(k-2) - 8*x(k-1) + 8*x(k+1) - x(k+2)) / d;
vp(k) = (phi(k-2) - 8*phi(k-1) + 8*phi(k+1) - phi(k+2)) / d;
end
