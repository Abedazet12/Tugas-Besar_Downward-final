function M = metrik_balance(R, A)
%METRIK_BALANCE Metrik ayunan cart pada fase balance satu rekaman.
%
%   M = METRIK_BALANCE(R, A)
%
%   R : keluaran MUAT_LOG;  A : keluaran PARAMETER_ANALISIS
%
%   Keluaran M (semua skalar; NaN bila tidak terdefinisi):
%     t0,t1        : batas jendela analisis [s]
%     n            : jumlah sampel jendela
%     p2p, rms     : jangkauan dan simpangan baku xm [mm]
%     T, f         : periode dan frekuensi ayunan cart [s, Hz]
%     nSiklus      : jumlah persilangan rata-rata (setengah siklus)
%     u_rms, u_absmean : duty [-]
%     sat_frac     : bagian waktu |u| >= 0,999 (saturasi) [-]
%     dead_frac    : bagian waktu |u| < u0 = Fs/ku (di dalam daerah mati
%                    gesek statik) [-]
%     dead_lp      : bagian waktu |u| RATA-RATA 210 ms < u0; ukuran gaya
%                    bersih yang benar-benar bekerja pada cart [-]
%     kin_frac     : bagian waktu |u| < Fk/ku (di bawah gesek kinetik) [-]
%     diam_frac    : bagian waktu |v_acuan| < vDiam [-]
%     diam_maks    : durasi terpanjang cart benar-benar diam [s]
%     phi_p2p      : jangkauan phi pada jendela [deg]
%
%   Catatan: periode dihitung dari persilangan rata-rata xm dengan histeresis
%   sebesar 10% jangkauan, supaya derau kuantisasi di sekitar puncak tidak
%   menghasilkan persilangan palsu. Bila jumlah persilangan < 4, T = NaN.

M = struct('t0', NaN, 't1', NaN, 'n', 0, 'p2p', NaN, 'rms', NaN, ...
           'T', NaN, 'f', NaN, 'nSiklus', 0, 'u_rms', NaN, 'u_absmean', NaN, ...
           'sat_frac', NaN, 'dead_frac', NaN, 'dead_lp', NaN, 'kin_frac', NaN, ...
           'diam_frac', NaN, 'diam_maks', NaN, 'phi_p2p', NaN);

if isempty(R.iBal), return; end
i0 = R.iBal + round(A.Tbuang / median(diff(R.t)));
i0 = max(i0, R.iBal);
i1 = numel(R.t);
if i1 - i0 < 20, return; end

t  = R.t(i0:i1);
xm = R.xm(i0:i1);
ph = R.phi(i0:i1);
u  = R.u(i0:i1);
Ts = median(diff(t));

M.t0 = t(1); M.t1 = t(end); M.n = numel(t);
M.p2p = 1000 * (max(xm) - min(xm));
M.rms = 1000 * std(xm);
M.phi_p2p = rad2deg(max(ph) - min(ph));

% --- periode dari persilangan rata-rata dengan histeresis ---------------
xc = xm - mean(xm);
h  = 0.05 * (max(xm) - min(xm));       % histeresis 5% jangkauan
zc = zeros(numel(xc), 1);
nzc = 0;
arah = sign(xc(1));
for k = 2:numel(xc)
    if arah <= 0 && xc(k) > h
        arah = 1;  nzc = nzc + 1;  zc(nzc) = t(k);
    elseif arah >= 0 && xc(k) < -h
        arah = -1; nzc = nzc + 1;  zc(nzc) = t(k);
    end
end
zc = zc(1:nzc);
M.nSiklus = nzc;
if numel(zc) >= 4
    M.T = 2 * median(diff(zc));
    M.f = 1 / M.T;
end

% --- duty ---------------------------------------------------------------
M.u_rms     = sqrt(mean(u.^2));
M.u_absmean = mean(abs(u));
M.sat_frac  = mean(abs(u) >= 0.999);
M.dead_frac = mean(abs(u) <  A.u0);
M.kin_frac  = mean(abs(u) <  A.uKin);
% Bagian waktu duty RATA-RATA 210 ms di bawah u0. Ini ukuran yang paling
% dekat dengan gaya bersih yang benar-benar bekerja pada cart: dither 500 Hz
% tidak dapat memindahkan cart (amplitudo < 3 um), sedangkan nilai rata-rata
% 10 ms ke ataslah yang menentukan. Jendela 21 sampel = 210 ms dipilih supaya
% dither turun ~4,6x sementara gerak limit cycle (0,17..0,52 Hz) lolos.
M.dead_lp = mean(abs(turunan_lokal(u, 21, Ts)) < A.u0);

% --- cart diam ----------------------------------------------------------
[~, vref] = turunan_lokal(xm, A.W, Ts);
M.diam_frac = mean(abs(vref) < A.vDiam);

% durasi terpanjang jangkauan posisi <= 1 count
q = 4.1667e-5;                          % satu count encoder cart [m]
jangkauan = ones(numel(xm), 1);
for i = 1:numel(xm) - A.nDiam
    jangkauan(i) = max(xm(i:i+A.nDiam)) - min(xm(i:i+A.nDiam));
end
diam = jangkauan <= 1.05 * q;
panjang = 0; maks = 0;
for i = 1:numel(diam)
    if diam(i), panjang = panjang + 1; else, panjang = 0; end
    maks = max(maks, panjang);
end
M.diam_maks = maks * Ts;
end
