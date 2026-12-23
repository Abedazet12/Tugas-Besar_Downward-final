function M = metrik_alt(R, A)
%METRIK_ALT Metrik satu run, ditekankan pada ayunan cart di fase balance.
%
%   M = METRIK_ALT(R, A)   R = keluaran SIM_KASKADE_ALT, A = PARAMETER_ALTERNATIF
%
%   Keluaran:
%     ok       : handover berhasil, tidak jatuh, |x| tidak melewati XLIM
%     tHand    : waktu handover [s] (NaN bila gagal)
%     maxX     : |x| terbesar sepanjang run [mm]
%     nBal     : jumlah sampel jendela balance
%     p2p      : jangkauan xm pada jendela balance [mm]   <- amplitudo ayunan
%     T, f     : periode dan frekuensi ayunan cart [s, Hz]
%     phiMax   : |phi| sebenarnya terbesar pada jendela [deg]
%     uRms     : RMS duty YANG DITERAPKAN [-]
%     uCmdRms  : RMS duty yang DIMINTA hukum kendali [-] (pembanding PWM vs PDM)
%     uAbsMean : rata-rata |u| [-]
%     uAtas    : bagian waktu |u| INSTAN >= u0, yaitu bagian waktu gaya motor
%                melewati ambang breakaway. Pada PDM nilainya 1,00 karena
%                |u| = 1 tiap sampel; pada PWM ini ukuran langsung "berapa
%                sering perintah keluar dari daerah mati".
%     deadLP   : bagian waktu |u rata-rata 210 ms| < u0 = Fs/ku [-]
%     diam     : bagian waktu |v acuan| < 1 mm/s [-]
%
%   Jendela balance dimulai A.Tbuang detik setelah handover supaya transien
%   tangkap tidak masuk hitungan; bila sisa jendela < A.TminBal, metrik
%   ayunan dilaporkan NaN.

M = struct('ok', R.ok, 'tHand', R.tHand, 'maxX', 1000*R.maxX, 'nBal', 0, ...
           'p2p', NaN, 'T', NaN, 'f', NaN, 'phiMax', NaN, ...
           'uRms', NaN, 'uCmdRms', NaN, 'uAbsMean', NaN, 'uAtas', NaN, ...
           'deadLP', NaN, 'diam', NaN);

if ~R.ok || isnan(R.tHand), return; end

t0 = R.tHand + A.Tbuang;
if t0 >= R.t(end), return; end
i0 = find(R.t >= t0, 1, 'first');
if isempty(i0) || numel(R.t) - i0 + 1 < 5, return; end

t  = R.t(i0:end);
xm = R.xm(i0:end);
u  = R.u(i0:end);
uc = R.uCmd(i0:end);
Ts = median(diff(t));
M.nBal = numel(t);
if t(end) - t(1) < A.TminBal
    M.nBal = numel(t);
    return
end

M.p2p = 1000 * (max(xm) - min(xm));
M.phiMax = rad2deg(max(abs(R.phitrue(i0:end))));
M.uRms = sqrt(mean(u.^2));
M.uCmdRms = sqrt(mean(uc.^2));
M.uAbsMean = mean(abs(u));

% periode: persilangan rata-rata dengan histeresis 5% jangkauan
xc = xm - mean(xm);
h  = 0.05 * (max(xm) - min(xm));
zc = zeros(numel(xc), 1);  nzc = 0;  arah = sign(xc(1));
for k = 2:numel(xc)
    if arah <= 0 && xc(k) > h
        arah = 1;  nzc = nzc + 1;  zc(nzc) = t(k);
    elseif arah >= 0 && xc(k) < -h
        arah = -1; nzc = nzc + 1;  zc(nzc) = t(k);
    end
end
if nzc >= 4
    M.T = 2 * median(diff(zc(1:nzc)));
    M.f = 1 / M.T;
end

% bagian waktu duty rata-rata 210 ms di bawah u0 (dither 500 Hz dirata-ratakan)
uLP = turunan_lokal(u, 21, Ts);
M.deadLP = mean(abs(uLP) < A.u0);
M.uAtas  = mean(abs(u) >= A.u0);

[~, vref] = turunan_lokal(xm, A.W, Ts);
M.diam = mean(abs(vref) < 1e-3);
end
