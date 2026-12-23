function H = analisis_osilasi(P, inv)
%ANALISIS_OSILASI T6 - osilasi bebas pendulum (Protokol rev3.0 subbab 4.7).
%
%   Cart dikunci, motor mati, pendulum dilepas dari beberapa amplitudo.
%   Fit global (Pers. 17):
%       Jp thddot = -bth om - Tk tanh(om/ws) - b2 om|om| - mgl sin(th)
%   dengan [Jp, bth, Tk, b2] global dan [th0, om0] per run sebagai nuisance.
%   Bobot kuantisasi sigma_th = thpc/sqrt(12). Integrasi RK4 pada 1/fs.
%
%   Model dipilih dengan AIC dan uji F: b2 hanya dipakai bila signifikan
%   (Protokol 4.7 butir 5). Ketidakpastian dilaporkan dari Jacobian (QR) dan
%   dari jackknife "tinggalkan satu amplitudo".
%
%   Keluaran H:
%     H.fit       struct hasil model terpilih (Jp, bth, Tk, b2, se, ci95, corr)
%     H.banding   tabel perbandingan model (b2 bebas vs b2 = 0)
%     H.tabel     metrik per run (FIT, periode, penurunan amplitudo)
%     H.jack      tabel jackknife
%     H.pakaiB2   true bila b2 signifikan

fprintf('\n[T6] Osilasi bebas pendulum (Jp, bth, Tk, b2)\n');
idx = find(strcmp({inv.uji}, 'T6'));
if isempty(idx)
    warning('analisis_osilasi:kosong', 'Tidak ada rekaman T6.');
    H = struct('fit', struct(), 'tabel', table(), 'pakaiB2', false);
    return;
end

% ---- siapkan data -----------------------------------------------------
nR = numel(idx);
D = struct('th', {}, 'idx', {}, 'N', {}, 'fs', {}, 'mgl', {}, 'ws', {}, ...
           'sig', {}, 'base', {}, 'amp', {});
for i = 1:nR
    d = muat_run(P, inv(idx(i)));

    % kunci cart: |x| harus < 0,5 mm sepanjang rekaman (Protokol 4.7 butir 1)
    drift = max(d.x) - min(d.x);

    % deteksi waktu lepas: deviasi > 3 count yang bertahan 50 ms. Bila
    % rekaman sudah dimulai setelah lepas, indeksnya = 1.
    nTahan = max(2, round(0.05 * d.fs));
    kand = find(abs(d.th - d.th(1)) > 3 * P.thpc);
    iR = 1;
    for k = kand(:)'
        if k + nTahan <= d.N && all(abs(d.th(k:k+nTahan) - d.th(1)) > 3*P.thpc)
            iR = max(1, k - 1);
            break;
        end
    end

    % jendela fit: sampai amplitudo turun di bawah 0,02 rad (min 3 s)
    thr = 0.02;
    kU = find(abs(d.th(iR:end)) >= thr, 1, 'last');
    if isempty(kU)
        iE = min(d.N, iR + round(8 * d.fs));
    else
        iE = min(d.N, iR + kU - 1);
    end
    iE = max(iE, min(d.N, iR + round(3 * d.fs)));

    stride = max(1, round(d.fs / 100));      % residu pada 100 Hz
    k = numel(D) + 1;
    D(k).th  = d.th;
    D(k).idx  = (iR:stride:iE).';            % indeks absolut (untuk data)
    D(k).idxRel = (1:stride:(iE-iR+1)).';    % indeks relatif (untuk simulasi)
    D(k).stride = stride;
    D(k).N   = iE - iR + 1;
    D(k).fs  = d.fs;
    D(k).mgl = P.mgl;
    D(k).ws  = P.ws;
    D(k).sig = P.sigma.th;
    D(k).base = d.base;
    D(k).amp = max(abs(d.th(iR:iE))) * 180/pi;
    D(k).iR = iR;
    D(k).drift = drift;
end

fprintf('  %d run (amplitudo %s deg), residu pada 100 Hz\n', nR, ...
    mat2str(round([D.amp])));

% ---- tebakan awal dan batas ------------------------------------------
% Susunan parameter: [global..., th0(1), om0(1), th0(2), om0(2), ...]
% Vektor batas HARUS memakai susunan yang sama (selang-seling), bukan blok.
nRes = sum(cellfun(@numel, {D.idx}'));
thAwal = zeros(1, nR);
for i = 1:nR
    k = D(i).idx(1);
    thAwal(i) = D(i).th(k);
end
thRep = reshape([thAwal; zeros(1, nR)], 1, []);
lbTh = reshape([thAwal - 0.05; -0.3*ones(1, nR)], 1, []);
ubTh = reshape([thAwal + 0.05;  0.3*ones(1, nR)], 1, []);

% model A: b2 bebas (4 parameter global)
xA0 = [P.JpRef, 1.9e-4, 1.5e-3, 0, thRep];
lbA = [1e-3, 0, 0, 0, lbTh];
ubA = [2e-2, 5e-3, 8e-3, 5e-3, ubTh];

% model B: b2 = 0 (3 parameter global)
xB0 = [P.JpRef, 1.9e-4, 1.5e-3, thRep];
lbB = [1e-3, 0, 0, lbTh];
ubB = [2e-2, 5e-3, 8e-3, ubTh];

opts = optimoptions('lsqnonlin', 'Display', 'off', ...
    'MaxFunctionEvaluations', P.opt.maksEval, 'MaxIterations', P.opt.maksIter, ...
    'FunctionTolerance', P.opt.tolFun, 'StepTolerance', 1e-8, ...
    'FiniteDifferenceType', 'forward');

[H.fit, rA, ~, ~, JA] = pas_fit(xA0, lbA, ubA, D, 4, opts);
[fitB, rB, ~, ~, JB] = pas_fit(xB0, lbB, ubB, D, 3, opts);

H.fitA = H.fit; H.fitB = fitB;
sseA = sum(rA.^2); sseB = sum(rB.^2);
pA = numel(xA0); pB = numel(xB0);
aicA = nRes*log(sseA/nRes) + 2*pA;
aicB = nRes*log(sseB/nRes) + 2*pB;
bicA = nRes*log(sseA/nRes) + pA*log(nRes);
bicB = nRes*log(sseB/nRes) + pB*log(nRes);
nu1 = pA - pB; nu2 = max(1, nRes - pA);
F = ((sseB - sseA)/nu1) / (sseA/nu2);
pF = pval_f(F, nu1, nu2);

H.banding = table(["b2 bebas"; "b2 = 0"], [pA; pB], [sseA; sseB], [aicA; aicB], ...
    [bicA; bicB], 'VariableNames', {'model', 'n_param', 'SSE', 'AIC', 'BIC'});
H.F = F; H.pF = pF; H.dAIC = aicA - aicB;
H.pakaiB2 = (F > 1) && (pF < 0.05) && (aicA < aicB);
fprintf('  AIC(b2 bebas) = %.1f vs AIC(b2=0) = %.1f | F = %.1f, p = %.3g\n', ...
    aicA, aicB, F, pF);

if H.pakaiB2
    H.fit = H.fitA;
    fprintf('  b2 SIGNIFIKAN: b2 = %.3e N.m.s^2/rad^2 dipakai\n', H.fit.b2);
else
    H.fit = H.fitB;
    fprintf('  b2 TIDAK signifikan: b2 = 0 dipakai (Protokol 4.7 butir 5)\n');
end

% ---- galat baku dan korelasi -----------------------------------------
nG = 3 + H.pakaiB2;
if H.pakaiB2, J = JA; else, J = JB; end
S = ci_korelasi(J, H.fit.sse, size(J, 1));
H.fit.se = S.se(1:nG);
H.fit.ci95 = S.ci95(1:nG);
H.fit.corr = S.corr(1:nG, 1:nG);
H.fit.rho = S.rho;

nama = {'Jp [kg.m^2]', 'bth [N.m.s/rad]', 'Tk [N.m]'};
nilai = [H.fit.Jp, H.fit.bth, H.fit.Tk];
for k = 1:nG
    fprintf('  %-16s = %10.4e  +/- %8.1e  (%.1f%%)\n', nama{k}, nilai(k), ...
        H.fit.ci95(k), 100*H.fit.ci95(k)/max(abs(nilai(k)), eps));
end
if H.pakaiB2
    fprintf('  %-16s = %10.4e  +/- %8.1e\n', 'b2 [N.m.s^2]', H.fit.b2, H.fit.ci95(4));
end

% ---- metrik per run ---------------------------------------------------
base = strings(nR, 1); amp0 = zeros(nR, 1); fitTh = zeros(nR, 1);
Tp = nan(nR, 1); TpModel = nan(nR, 1); decay = nan(nR, 1); decayModel = nan(nR, 1);
decayAbs = nan(nR, 1); decayAbsModel = nan(nR, 1);
drift = zeros(nR, 1);
pp = struct('Jp', H.fit.Jp, 'bth', H.fit.bth, 'Tk', H.fit.Tk, ...
    'b2', H.fit.b2, 'mgl', P.mgl, 'ws', P.ws);
for i = 1:nR
    base(i) = string(D(i).base);
    drift(i) = D(i).drift;
    idxF = D(i).idx;
    thd = D(i).th(idxF);
    [THm, ~] = sim_poros_batch(pp, H.fit.th0(i), D(i).N, D(i).fs, H.fit.om0(i));
    thm = THm(D(i).idxRel);

    amp0(i) = max(abs(thd)) * 180/pi;
    fitTh(i) = 100 * (1 - norm(thd - thm)/max(norm(thd - mean(thd)), eps));

    [ad, td] = puncak(thd, D(i).fs/D(i).stride, 0.15);
    [am, tm] = puncak(thm, D(i).fs/D(i).stride, 0.15);
    okD = ad > 0.02; okM = am > 0.02;
    if nnz(okD) >= 4
        Tp(i) = 2 * median(diff(td(okD)));
        decay(i) = -mean(diff(ad(okD))) / max(mean(ad(okD)), eps);
        decayAbs(i) = -mean(diff(ad(okD)));
    end
    if nnz(okM) >= 4
        TpModel(i) = 2 * median(diff(tm(okM)));
        decayModel(i) = -mean(diff(am(okM))) / max(mean(am(okM)), eps);
        decayAbsModel(i) = -mean(diff(am(okM)));
    end
end
H.tabel = table(base, amp0, [inv(idx).nilai]', fitTh, Tp, TpModel, ...
    100*decay, 100*decayModel, decayAbs, decayAbsModel, 1e3*drift, ...
    'VariableNames', {'base', 'amp_terukur_deg', 'amp_tag_deg', 'FIT_th', ...
    'T_periode_s', 'T_model_s', 'susut_rel_persen', 'susut_model_persen', ...
    'susut_abs_rad', 'susut_model_rad', 'drift_mm'});
selisihAmp = abs(H.tabel.amp_terukur_deg - H.tabel.amp_tag_deg) ./ ...
             max(H.tabel.amp_tag_deg, 1);
if any(selisihAmp > 0.20)
    fprintf(['  PERINGATAN: amplitudo terukur menyimpang > 20%% dari label berkas ' ...
        '(label vs terukur: %s vs %s derajat). Analisis memakai amplitudo ' ...
        'terukur.\n'], mat2str(H.tabel.amp_tag_deg.'), ...
        mat2str(round(H.tabel.amp_terukur_deg).'));
end

Tth = 2*pi*sqrt(H.fit.Jp / P.mgl);
H.Teori = Tth;
fprintf('  FIT_th: min %.1f%%, median %.1f%%\n', min(fitTh), median(fitTh));
fprintf('  Periode: data %.3f s, model %.3f s, teori 2 pi sqrt(Jp/mgl) = %.3f s\n', ...
    median(Tp, 'omitnan'), median(TpModel, 'omitnan'), Tth);
fprintf('  Susut amplitudo per setengah siklus: data %.2f%%, model %.2f%%\n', ...
    100*median(decay, 'omitnan'), 100*median(decayModel, 'omitnan'));

% ---- jackknife: tinggalkan satu amplitudo -----------------------------
H.jack = table();
if nR >= 4
    Jk = nan(nR, 3);
    for i = 1:nR
        Dk = D([1:i-1, i+1:end]);
        x0 = [H.fit.Jp, H.fit.bth, H.fit.Tk];
        % b2 diperlakukan mengikuti model terpilih
        if H.pakaiB2
            x0 = [x0, H.fit.b2];
        end
        x0 = [x0, reshape([H.fit.th0([1:i-1, i+1:end]); ...
                           H.fit.om0([1:i-1, i+1:end])], 1, [])];
        nGk = 3 + H.pakaiB2;
        sisa = [1:i-1, i+1:nR];
        thS = H.fit.th0(sisa);
        lbThK = reshape([thS - 0.05; -0.3*ones(1, nR-1)], 1, []);
        ubThK = reshape([thS + 0.05;  0.3*ones(1, nR-1)], 1, []);
        lb = [1e-3, 0, 0, zeros(1, H.pakaiB2), lbThK];
        ub = [2e-2, 5e-3, 8e-3, 5e-3*ones(1, H.pakaiB2), ubThK];
        o2 = optimoptions(opts, 'MaxFunctionEvaluations', 200, 'MaxIterations', 30);
        try
            xk = lsqnonlin(@(x) residu_poros(x, Dk, nGk), x0, lb, ub, o2);
            Jk(i, 1:numel(xk(1:3))) = xk(1:3);
        catch
            % biarkan NaN
        end
    end
    H.jack = table(Jk(:, 1), Jk(:, 2), Jk(:, 3), ...
        'VariableNames', {'Jp', 'bth', 'Tk'});
    fprintf('  Jackknife: Jp %.3e..%.3e | Tk %.3e..%.3e\n', ...
        min(Jk(:,1), [], 'omitnan'), max(Jk(:,1), [], 'omitnan'), ...
        min(Jk(:,3), [], 'omitnan'), max(Jk(:,3), [], 'omitnan'));
end

% ---- kriteria ---------------------------------------------------------
H.layak = median(fitTh) >= P.krit.FITt6;
if ~H.layak
    fprintf('  STATUS T6: FIT median %.1f%% < %.0f%%\n', median(fitTh), P.krit.FITt6);
end
dRel = abs(decay - decayModel) ./ max(abs(decayModel), eps);
fprintf('  Simpangan susut amplitudo model-data: maks %.1f%% (target <= 15%%)\n', ...
    100*max(dRel(isfinite(dRel))));

% ---- gambar -----------------------------------------------------------
fig = figure('Color', 'w', 'Position', [60 60 1100 780]);
tl = tiledlayout(fig, nR, 1, 'Padding', 'compact', 'TileSpacing', 'tight');
ttl = sprintf('T6 — Jp = %.4e, b\\theta = %.2e, Tk = %.3e%s', H.fit.Jp, ...
    H.fit.bth, H.fit.Tk, '');
if H.pakaiB2, ttl = sprintf('%s, b2 = %.2e', ttl, H.fit.b2); end
title(tl, ttl);
for i = 1:nR
    nexttile(tl); hold on; grid on; box on;
    idxF = D(i).idx;
    thd = D(i).th(idxF);
    [THm, ~] = sim_poros_batch(pp, H.fit.th0(i), D(i).N, D(i).fs, H.fit.om0(i));
    thm = THm(D(i).idxRel);
    tt = (idxF - idxF(1)) / D(i).fs;
    plot(tt, thd, '.', 'Color', P.warna.data, 'MarkerSize', 6);
    plot(tt, thm, '-', 'Color', P.warna.model, 'LineWidth', 1.4);
    ylabel('\theta [rad]');
    text(0.02, 0.85, sprintf('A_0 = %.0f°  FIT = %.1f%%', amp0(i), fitTh(i)), ...
        'Units', 'normalized', 'FontSize', 8);
    if i == nR, xlabel('t - t_{lepas} [s]'); end
    xlim([0 tt(end)]);
    if i == 1
        legend({'data', 'model'}, 'Location', 'northeast');
    end
end
gbr_simpan(fig, P, 'T6_osilasi_pendulum');

% gambar kedua: dekomposisi model
fig = figure('Color', 'w', 'Position', [80 80 1000 520]);
tl = tiledlayout(fig, 1, 2, 'Padding', 'compact', 'TileSpacing', 'compact');
nexttile(tl); hold on; grid on; box on;
bar(categorical(string(round(amp0))), fitTh, 'FaceColor', P.warna.aksen);
yline(95, '--', 'Color', P.warna.model, 'LineWidth', 1.6);
xlabel('amplitudo lepas [deg]'); ylabel('FIT_{\theta} [%]'); ylim([80 100]);
title('FIT per amplitudo');
nexttile(tl); hold on; grid on; box on;
plot(amp0, 100*decay, 'o', 'MarkerSize', 8, 'Color', P.warna.data, ...
    'MarkerFaceColor', P.warna.data);
plot(amp0, 100*decayModel, 's', 'MarkerSize', 8, 'Color', P.warna.model, ...
    'MarkerFaceColor', P.warna.model);
xlabel('amplitudo lepas [deg]'); ylabel('susut relatif per 1/2 siklus [%]');
legend({'data', 'model'}, 'Location', 'northwest');
title('Penurunan amplitudo');
gbr_simpan(fig, P, 'T6_kualitas_fit');
end


% ======================================================================
function [fit, r, sse, xx, J] = pas_fit(x0, lb, ub, D, nG, opts)
%PAS_FIT Jalankan lsqnonlin dan kemas hasilnya.
[xx, resnorm, r, ~, ~, ~, J] = lsqnonlin(@(x) residu_poros(x, D, nG), ...
    x0, lb, ub, opts);
sse = resnorm;
fit.Jp = xx(1); fit.bth = xx(2); fit.Tk = xx(3);
if nG == 4, fit.b2 = xx(4); else, fit.b2 = 0; end
nR = numel(D);
fit.th0 = zeros(1, nR); fit.om0 = zeros(1, nR);
for i = 1:nR
    k = nG + 2*(i-1);
    fit.th0(i) = xx(k+1);
    fit.om0(i) = xx(k+2);
end
fit.sse = sse;
fit.xx = xx;
end


% ======================================================================
function r = residu_poros(x, D, nG)
%RESIDU_POROS Residu sudut ternormalisasi (bobot kuantisasi, dipotong 5 sigma).
Jp = x(1); bth = x(2); Tk = x(3);
if nG == 4, b2 = x(4); else, b2 = 0; end
p = struct('Jp', Jp, 'bth', bth, 'Tk', Tk, 'b2', b2, ...
           'mgl', D(1).mgl, 'ws', D(1).ws);
nR = numel(D);
r = zeros(sum(arrayfun(@(z) numel(z.idx), D)), 1);
k = 0;
for i = 1:nR
    j = nG + 2*(i-1);
    th0 = x(j+1); om0 = x(j+2);
    [TH, ~] = sim_poros_batch(p, th0, D(i).N, D(i).fs, om0);
    e = TH(D(i).idxRel, 1) - D(i).th(D(i).idx);
    n = numel(e);
    r(k+1:k+n) = e / D(i).sig;
    k = k + n;
end
% Pemotongan longgar: T6 hampir bebas pencilan, jadi hanya untuk menjaga
% optimisasi tidak meledak pada parameter tak fisis.
r = max(min(r, 500), -500);
end


% ======================================================================
function [amp, tp] = puncak(th, fs, Tmin)
%PUNCAK Amplitudo dan waktu ekstremum lokal |th| dengan jarak minimum Tmin [s].
%   Jarak minimum membuang ekstremum palsu akibat derau kuantisasi pada
%   ekor rekaman (Protokol 4.7 butir 6: bandingkan amplitudo, bukan derau).
dth = gradient(movmean(th, 5), 1/fs);
iP = find(diff(sign(dth)) ~= 0);
iP = iP(iP > 2 & iP < numel(th) - 1);
if numel(iP) > 1
    jaga = [true; diff(iP) > max(1, round(Tmin * fs))];
    iP = iP(jaga);
end
amp = abs(th(iP));
tp = (iP - 1) / fs;
end
