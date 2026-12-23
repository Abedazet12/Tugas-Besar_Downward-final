function M = metrik_gesek(R, A, sk)
%METRIK_GESEK Metrik satu run: metrik standar + ukuran ripple PDM.
%
%   M = METRIK_GESEK(R, A, sk)
%
%   R  : keluaran SIM_KASKADE_GESEK;  A : PARAMETER_GESEK;  sk : satu skenario
%
%   Medan standar (ok, tHand, maxX, p2p, T, f, phiMax, uRms, uCmdRms,
%   uAbsMean, uAtas, deadLP, diam) dihitung oleh METRIK_ALT supaya angkanya
%   sebanding dengan studi sebelumnya. Tambahan di sini:
%     p2pMed   : median p2p GESER 1 s pada jendela balance [mm] - ukuran
%                amplitudo yang tidak dikuasai satu lonjakan
%     deadCmd  : bagian waktu |uCmd| < u0 (kendali menuntut gaya di bawah
%                breakaway) [-]
%     dtPulsa  : lama satu pulsa ditahan [ms] = Ts/K; ripple arus dan ripple
%                kecepatan sebanding dengan angka ini
%     ripV     : ripple kecepatan cart yang ditimbulkan pulsa [mm/s],
%                dihitung dari B3 = Jp*ku/Delta dan amplitudo pulsa
%     fpdm     : carrier efektif [Hz]

M = metrik_alt(R, A);
M.p2pMed  = NaN;
M.deadCmd = NaN;
M.dtPulsa = 1e3 * A.Ts / sk.K;
M.fpdm    = sk.fpdm;
M.ripV    = 1e3 * (A.Pnom.Jp*A.Pnom.ku/A.Pnom.Delta) * A.uMax * A.Ts / sk.K;

if ~R.ok || isnan(R.tHand), return; end
t0 = R.tHand + A.Tbuang;
i0 = find(R.t >= t0, 1, 'first');
if isempty(i0) || numel(R.t) - i0 + 1 < 5, return; end

xm = R.xm(i0:end);
uc = R.uCmd(i0:end);
Ts = median(diff(R.t));

% p2p geser 1 s
nG = max(3, round(1.0 / Ts));
if numel(xm) >= nG
    gmax = movmax(xm, [nG-1 0]);
    gmin = movmin(xm, [nG-1 0]);
    pg = 1000*(gmax(nG:end) - gmin(nG:end));
    M.p2pMed = median(pg);
end
M.deadCmd = mean(abs(uc) < A.u0);
end
