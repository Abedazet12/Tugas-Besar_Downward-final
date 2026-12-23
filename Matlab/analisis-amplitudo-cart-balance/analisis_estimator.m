function E = analisis_estimator(R, A, Ssim)
%ANALISIS_ESTIMATOR Galat, derau, dan tunda estimator pada fase balance.
%
%   E = ANALISIS_ESTIMATOR(R, A)             (tanpa kalibrasi acuan)
%   E = ANALISIS_ESTIMATOR(R, A, Ssim)       (acuan dikalibrasi dengan simulasi)
%
%   R    : keluaran MUAT_LOG
%   A    : keluaran PARAMETER_ANALISIS
%   Ssim : (opsional) keluaran SIM_BALANCE yang menyimpan keadaan SEBENARNYA
%          (xtrue, xdottrue, ...). Dipakai mengukur galat acuan olah data:
%          acuan kecepatan dihitung dengan jalur yang sama dari xm
%          terkuantisasi, lalu dibandingkan dengan kecepatan plant sebenarnya.
%          Tanpa Ssim, kolom "terkoreksi" bernilai NaN.
%
%   Keluaran E:
%     v_rms       : simpangan baku acuan kecepatan cart [m/s]
%     err_rms     : RMS(xdot_hat - v_acuan) [m/s]
%     err_ref     : RMS galat acuan sendiri (dari Ssim) [m/s]; NaN bila tanpa Ssim
%     err_koreksi : akar(err_rms^2 - err_ref^2) [m/s]
%     tunda_ms    : tunda yang memaksimumkan korelasi silang xdot_hat vs acuan [ms]
%     korelasi    : nilai korelasi silang di puncak [-]
%     derau_v     : RMS derau pita tinggi xdot_hat [m/s] (dither, rata-rata nol)
%     derau_w     : RMS derau pita tinggi phidot_hat [rad/s]
%     bias_v      : bias kecepatan dari neraca perpindahan [(m/s)]
%     du_v, du_w  : sumbangan derau itu ke duty lewat K(3) dan K(4) [-]
%     du_total    : du_v + du_w (batas atas; derau bukan bias, jadi ini
%                   DITHER pada duty, bukan pergeseran titik kerja)
%
%   Neraca perpindahan: bila xdot_hat tak berbias, integralnya sepanjang
%   jendela harus sama dengan perpindahan xm. Selisihnya dibagi lama jendela
%   memberi bias kecepatan tanpa memerlukan acuan apa pun.

E = struct('v_rms', NaN, 'err_rms', NaN, 'err_ref', NaN, 'err_koreksi', NaN, ...
           'tunda_ms', NaN, 'korelasi', NaN, 'derau_v', NaN, 'derau_w', NaN, ...
           'bias_v', NaN, 'du_v', NaN, 'du_w', NaN, 'du_total', NaN);

if isempty(R.iBal), return; end
i0 = R.iBal + round(A.Tbuang / median(diff(R.t)));
i0 = max(i0, 1);
i1 = numel(R.t);
if i1 - i0 < 40, return; end

t  = R.t(i0:i1);
Ts = median(diff(t));
xm = R.xm(i0:i1);
xd = R.xdot(i0:i1);
wd = R.phidot(i0:i1);

[~, vref] = turunan_lokal(xm, A.W, Ts);
E.v_rms   = std(vref);
E.err_rms = sqrt(mean((xd - vref).^2));

% --- galat acuan sendiri, diukur pada simulasi ---------------------------
if nargin >= 3 && ~isempty(Ssim) && isfield(Ssim, 'xdottrue')
    [~, vrefS] = turunan_lokal(Ssim.xm(:), A.W, median(diff(Ssim.t)));
    d = vrefS - Ssim.xdottrue(:);
    E.err_ref = sqrt(mean(d.^2));
end
if isfinite(E.err_ref)
    E.err_koreksi = sqrt(max(0, E.err_rms^2 - E.err_ref^2));
else
    E.err_koreksi = E.err_rms;
end

% --- tunda dari korelasi silang -----------------------------------------
% Dicari pada +-10 sampel (100 ms), lalu diperhalus dengan interpolasi
% parabola di sekitar puncak supaya resolusinya di bawah satu sampel.
% Kedua sinyal dihaluskan dulu (keluaran pertama TURUNAN_LOKAL) supaya derau
% tidak menentukan puncak korelasi.
xds = turunan_lokal(xd, A.Wderau, Ts);
vrs = turunan_lokal(vref, A.Wderau, Ts);
L = 10;
lags = -L:L;
c = zeros(numel(lags), 1);
for q = 1:numel(lags)
    lag = lags(q);
    if lag >= 0
        a = xds(1+lag:end); b = vrs(1:end-lag);
    else
        a = xds(1:end+lag); b = vrs(1-lag:end);
    end
    cc = corrcoef(a, b);
    c(q) = cc(1, 2);
end
[~, im] = max(c);
lagPuncak = lags(im);
delta = 0;
if im > 1 && im < numel(c)
    y1 = c(im-1); y2 = c(im); y3 = c(im+1);
    penyebut = y1 - 2*y2 + y3;
    if abs(penyebut) > eps
        delta = 0.5 * (y1 - y3) / penyebut;
        delta = max(min(delta, 0.5), -0.5);
    end
end
E.tunda_ms  = (lagPuncak + delta) * Ts * 1000;
E.korelasi  = c(im);

% --- derau pita tinggi (dither) -----------------------------------------
% Selisih terhadap nilai terhaluskan W = 5 (50 ms). Gerak pendulum dan cart
% di fase balance ada di bawah 2 Hz, jadi sisa ini adalah derau estimator.
xdsm = turunan_lokal(xd, A.Wderau, Ts);
wdsm = turunan_lokal(wd, A.Wderau, Ts);
E.derau_v = std(xd - xdsm);
E.derau_w = std(wd - wdsm);

% --- bias dari neraca perpindahan ---------------------------------------
E.bias_v = ((xm(end) - xm(1)) - trapz(t, xd)) / (t(end) - t(1));

% --- sumbangan ke duty ---------------------------------------------------
E.du_v = abs(A.K(3)) * E.derau_v;
E.du_w = abs(A.K(4)) * E.derau_w;
E.du_total = E.du_v + E.du_w;
end
