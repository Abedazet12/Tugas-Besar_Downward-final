function out = ol_analisis(R, doPlot)
%OL_ANALISIS Metrik dari satu rekaman open-loop (REL / STEP / FORCE).
%
%   out = ol_analisis(R)         hitung metrik + gambar
%   out = ol_analisis(R, false)  hitung metrik saja
%
%   REL   : pole tidak stabil lambda dari fit ln|phi| terhadap t, waktu ganda.
%   STEP  : percepatan awal a(0) dari fit kuadratik x(t) 80 ms pertama.
%   FORCE : amplitudo |phi| per siklus dan laju pertumbuhannya.
%
%   Semua angka diturunkan dari data rekaman; tidak ada parameter plant
%   yang ditanam di sini kecuali pembanding yang disebut namanya.

if nargin < 2, doPlot = true; end
if ~isstruct(R) || ~isfield(R, 'test')
    error('ol_analisis:input', 'R harus struct hasil ol_host.');
end

out = struct('test', upper(R.test));
if doPlot, figure('Name', sprintf('Analisis %s', out.test)); end

switch out.test
    case 'REL'
        out = analisisRel(R, out, doPlot);
    case 'STEP'
        out = analisisStep(R, out, doPlot);
    case 'FORCE'
        out = analisisForce(R, out, doPlot);
    otherwise
        error('ol_analisis:test', 'Jenis uji tidak dikenal: %s', out.test);
end
end

% ======================================================================
function out = analisisRel(R, out, doPlot)
fs = R.fs;
speed = [0; diff(R.phi)] * fs;
i0 = find(abs(speed) > 0.15, 1);
if isempty(i0)
    error('ol_analisis:rel', 'Tidak ada gerakan terdeteksi; pelepasan gagal?');
end
sel = (1:numel(R.phi))' >= i0 & abs(R.phi) >= 0.03 & abs(R.phi) <= 1.00;
if nnz(sel) < 10
    error('ol_analisis:rel', 'Jendela fit terlalu pendek (%d sampel).', nnz(sel));
end
tt = R.t(sel) - R.t(i0);
y = log(abs(R.phi(sel)));
p = polyfit(tt, y, 1);
lambda = p(1);
yhat = polyval(p, tt);
sse = sum((y - yhat).^2);
sst = sum((y - mean(y)).^2);
r2 = 1 - sse/sst;

out.t_release = R.t(i0);
out.lambda = lambda;
out.t_double = log(2) / lambda;
out.r2 = r2;
out.lambda_ref = 7.7225;           % kutub tak stabil model linear (dokumen LQR)
out.error_pct = 100 * (lambda - out.lambda_ref) / out.lambda_ref;

fprintf('REL: lepas t=%.3f s, lambda=%.3f rad/s (model %.3f, galat %+.1f%%), ', ...
        out.t_release, out.lambda, out.lambda_ref, out.error_pct);
fprintf('waktu ganda=%.1f ms, R2=%.4f\n', 1e3*out.t_double, out.r2);

if doPlot
    semilogy(R.t, abs(R.phi), '.', 'Color', [0.6 0.6 0.6]); hold on;
    semilogy(R.t(i0) + tt, exp(yhat), 'r-', 'LineWidth', 1.4);
    grid on; xlabel('t [s]'); ylabel('|\phi| [rad]');
    title(sprintf('REL: fit \\lambda = %.2f rad/s (model 7.72)', lambda));
    legend('data', 'fit eksponensial', 'Location', 'best');
end
end

% ======================================================================
function out = analisisStep(R, out, doPlot)
fs = R.fs;
i0 = find(abs(R.u) > 0.05, 1);
if isempty(i0)
    error('ol_analisis:step', 'Langkah duty tidak ditemukan.');
end
duty = sign(R.u(i0)) * max(abs(R.u));
nfit = min(round(0.080*fs), numel(R.t) - i0 - 2);
if nfit < 8
    error('ol_analisis:step', 'Data setelah langkah terlalu pendek.');
end
idx = (i0:i0+nfit)';
tt = R.t(idx) - R.t(i0);
p = polyfit(tt, R.x(idx), 2);
a0 = 2*p(1);
v0 = p(2);

% Pembanding tanpa gesekan: a = ku/Mp * duty (nilai desain, bukan hasil fit).
ku = 5.6726; Mp = 0.495;
a_pred = ku/Mp * duty;

out.t_step = R.t(i0);
out.duty = duty;
out.a0 = a0;
out.v0 = v0;
out.a_pred = a_pred;
out.ratio = a0 / a_pred;
out.dx_step = R.x(min(i0+nfit, end)) - R.x(i0);

fprintf('STEP: duty=%.3f, a(0)=%.2f m/s2 (tanpa gesekan %.2f, rasio %.2f), ', ...
        duty, a0, a_pred, out.ratio);
fprintf('v(0)=%.3f m/s, dx(80ms)=%.1f mm\n', v0, 1e3*out.dx_step);

if doPlot
    tiledlayout(2,1);
    nexttile;
    plot(R.t, 1e3*R.x, 'b'); grid on; hold on;
    plot(R.t(i0) + tt, 1e3*polyval(p, tt), 'r--', 'LineWidth', 1.2);
    ylabel('x [mm]'); title(sprintf('STEP %.2f duty: a(0)=%.2f m/s^2', duty, a0));
    legend('data', 'fit kuadratik 80 ms', 'Location', 'best');
    nexttile;
    stairs(R.t, R.u, 'k'); grid on; ylabel('u [duty]'); xlabel('t [s]');
end
end

% ======================================================================
function out = analisisForce(R, out, doPlot)
if ~isfield(R.meta.args, 'freq')
    error('ol_analisis:force', 'Frekuensi tidak tercatat di R.meta.args.');
end
f = R.meta.args.freq;
T = 1/f;
i0 = find(abs(R.u) > 0.05, 1);
if isempty(i0)
    error('ol_analisis:force', 'Forcing tidak ditemukan.');
end
tFor = R.t(i0:end) - R.t(i0);
phiFor = R.phi(i0:end);

ncyc = floor(tFor(end) / T);
if ncyc < 1
    error('ol_analisis:force', 'Kurang dari satu siklus.');
end
amp = zeros(ncyc, 1);
tcyc = zeros(ncyc, 1);
for k = 1:ncyc
    w = tFor >= (k-1)*T & tFor < k*T;
    amp(k) = max(abs(phiFor(w)));
    tcyc(k) = (k-0.5)*T;
end

out.freq = f;
out.n_cycles = ncyc;
out.amp = amp;
out.t_cycle = tcyc;
out.amp_first = amp(1);
out.amp_last = amp(end);
out.max_x = max(abs(R.x));
out.max_u = max(abs(R.u));
if ncyc >= 2
    q = polyfit(tcyc, amp, 1);
    out.growth_per_s = q(1);
    out.growth_per_cycle = q(1) * T;
else
    out.growth_per_s = NaN;
    out.growth_per_cycle = NaN;
end

fprintf('FORCE: f=%.3f Hz, %d siklus, |phi| %.1f -> %.1f deg, ', ...
        f, ncyc, rad2deg(out.amp_first), rad2deg(out.amp_last));
fprintf('pertumbuhan %.2f deg/siklus, |x|maks=%.1f mm\n', ...
        rad2deg(out.growth_per_cycle), 1e3*out.max_x);

if doPlot
    tiledlayout(2,1);
    nexttile;
    plot(R.t, rad2deg(R.phi), 'r'); grid on; hold on;
    plot(R.t(i0) + tcyc, rad2deg(amp), 'ko-', 'MarkerSize', 3);
    ylabel('\phi [deg]'); title(sprintf('FORCE %.2f Hz', f));
    legend('phi', 'puncak per siklus', 'Location', 'best');
    nexttile;
    stairs(R.t, R.u, 'k'); grid on; ylabel('u [duty]'); xlabel('t [s]');
end
end
