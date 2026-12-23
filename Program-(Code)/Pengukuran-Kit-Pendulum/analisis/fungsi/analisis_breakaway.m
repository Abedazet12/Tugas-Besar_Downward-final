function H = analisis_breakaway(P, inv)
%ANALISIS_BREAKAWAY T2 - breakaway dua arah (Protokol rev3.0 subbab 4.3).
%
%   Ramp duty lambat (0,05 duty/s). Waktu gerak t_m = sampel pertama dengan
%   |x| > 3 count yang bertahan 20 ms. u_b = rata-rata duty 100 ms sebelum t_m.
%   F_s,eff = ku * mean(|u_b(+)|, |u_b(-)|)  (b = 0, Pers. 13).
%
%   Keluaran H:
%     H.tabel   metrik per run
%     H.ubPos, H.ubNeg, H.cvPos, H.cvNeg, H.asimetri, H.ub (nilai tunggal)
%     H.rasio   u_b ternormalisasi (Fs dalam duty; dikali ku setelah fit)

fprintf('\n[T2] Breakaway dua arah (Fs efektif)\n');
idx = find(strcmp({inv.uji}, 'T2'));
if isempty(idx)
    warning('analisis_breakaway:kosong', 'Tidak ada rekaman T2.');
    H = struct('tabel', table(), 'ub', NaN, 'ubPos', NaN, 'ubNeg', NaN, ...
               'asimetri', NaN, 'cvPos', NaN, 'cvNeg', NaN);
    return;
end

nR = numel(idx);
base = strings(nR, 1); arah = zeros(nR, 1); rep = zeros(nR, 1);
ub = nan(nR, 1); ubAkhir = nan(nR, 1); tm = nan(nR, 1);
jump = nan(nR, 1); laju = nan(nR, 1); nSamp = zeros(nR, 1);

for i = 1:nR
    d = muat_run(P, inv(idx(i)));
    base(i) = string(d.base); arah(i) = inv(idx(i)).arah; rep(i) = inv(idx(i)).rep;
    nSamp(i) = d.N;

    % laju ramp dari metadata perintah: RAMP <dir> <umaks> <laju>
    t = regexp(inv(idx(i)).perintah, 'RAMP\s+([-+0-9.]+)\s+([-+0-9.]+)\s+([-+0-9.]+)', ...
        'tokens', 'once');
    if ~isempty(t)
        laju(i) = str2double(t{3});
    else
        laju(i) = 0.05;
    end

    % waktu gerak: |x| > 3 count bertahan 20 ms
    nTahan = max(2, round(0.02 * d.fs));
    kand = find(abs(d.x) > 3 * P.xpc);
    iM = [];
    for k = kand(:)'
        if k + nTahan <= d.N && all(abs(d.x(k:k+nTahan)) > 3 * P.xpc)
            iM = k;
            break;
        end
    end
    if isempty(iM), continue; end
    tm(i) = d.t(iM);

    % u_b: rata-rata duty 100 ms sebelum gerak kontinu
    n100 = round(0.1 * d.fs);
    i0 = max(1, iM - n100);
    ub(i) = mean(d.u(i0:iM-1));

    % duty saat ramp berakhir (batas atas) untuk memeriksa apakah gerak
    % memang terjadi karena ramp, bukan karena creep awal
    ubAkhir(i) = max(abs(d.u));

    % loncatan 50 ms pertama setelah gerak (indikator stick-slip)
    iJ = min(d.N, iM + round(0.05 * d.fs));
    jump(i) = d.x(iJ) - d.x(iM);
end

H.tabel = table(base, arah, rep, laju, tm, ub, abs(ub), 1e3*jump, nSamp, ...
    'VariableNames', {'base', 'arah', 'rep', 'laju_duty_s', 't_gerak_s', ...
                      'u_b', 'u_b_abs', 'loncatan_mm', 'n_sampel'});

mP = arah > 0;
mN = arah < 0;
H.ubPos = median(abs(ub(mP)), 'omitnan');
H.ubNeg = median(abs(ub(mN)), 'omitnan');
H.cvPos = std(abs(ub(mP)), 'omitnan') / max(H.ubPos, eps);
H.cvNeg = std(abs(ub(mN)), 'omitnan') / max(H.ubNeg, eps);
H.ub = mean([H.ubPos, H.ubNeg], 'omitnan');
if isfinite(H.ubPos) && isfinite(H.ubNeg)
    H.asimetri = abs(H.ubNeg - H.ubPos) / H.ub;
else
    H.asimetri = NaN;
end
H.n = nnz(isfinite(ub));

fprintf('  %d run | u_b(+) = %.4f (CV %.1f%%) | u_b(-) = %.4f (CV %.1f%%)\n', ...
    H.n, H.ubPos, 100*H.cvPos, H.ubNeg, 100*H.cvNeg);
fprintf('  u_b rata-rata = %.4f duty | asimetri = %.1f%%\n', H.ub, 100*H.asimetri);
if H.asimetri > 0.10
    fprintf(['  PERINGATAN: asimetri > 10%%. Periksa rel, carriage, dan kabel ' ...
             'sebelum menyimpulkan gesek asimetris (Protokol 4.3 butir 5).\n']);
end

% --- gambar ------------------------------------------------------------
fig = figure('Color', 'w', 'Position', [80 80 1000 560]);
tl = tiledlayout(fig, 1, 2, 'Padding', 'compact', 'TileSpacing', 'compact');

nexttile(tl); hold on; grid on; box on;
for i = 1:nR
    d = muat_run(P, inv(idx(i)));
    plot(d.t, 1e3*d.x, '-', 'LineWidth', 1);
end
yline(3*1e3*P.xpc, '--', 'Color', P.warna.model);
yline(-3*1e3*P.xpc, '--', 'Color', P.warna.model);
xlabel('t [s]'); ylabel('x [mm]');
title('T2 — ramp duty: posisi cart');
legend({'run', '', 'ambang 3 count'}, 'Location', 'northwest');

nexttile(tl); hold on; grid on; box on;
plot(H.tabel.arah, abs(ub), 'o', 'MarkerSize', 8, 'LineWidth', 1.2, ...
    'Color', P.warna.aksen);
xline(1, ':', 'Color', [0.7 0.7 0.7]); xline(-1, ':', 'Color', [0.7 0.7 0.7]);
yline(H.ub, '-', 'Color', P.warna.model, 'LineWidth', 1.8);
xlim([-1.6 1.6]); xticks([-1 1]); xticklabels({'-x', '+x'});
ylabel('|u_b| [duty]');
title(sprintf('Breakaway: u_b = %.3f duty', H.ub));
gbr_simpan(fig, P, 'T2_breakaway');
end
