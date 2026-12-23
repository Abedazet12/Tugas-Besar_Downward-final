function H = analisis_run(P, inv)
%ANALISIS_RUN T5 - pemeriksaan silang percepatan (Protokol rev3.0 subbab 4.6).
%
%   Duty konstan 0,50-1,00 selama 0,5 s, 3 ulangan, dua arah. Yang dilaporkan
%   per run: v akhir, perpindahan, dan percepatan awal dari fit kuadratik pada
%   jendela pendek. Sesuai peringatan Protokol 4.6 butir 3, a(0) dari polinomial
%   kuadratik TIDAK dipakai sebagai satu-satunya sumber parameter; nilai ini
%   hanya pemeriksaan silang.
%
%   Regresi a_awal terhadap duty pada run yang bergerak memberi kemiringan
%   ku/Mp dan intersep -Fk/Mp (gesek yang bekerja setelah cart meluncur adalah
%   Fk, bukan Fs). Hasil ini dibandingkan dengan fit gabungan.
%
%   Keluaran H:
%     H.tabel   metrik per run
%     H.reg     struct (slope, intercept, R2, ku_eff, Fk_eff)

fprintf('\n[T5] Pemeriksaan silang percepatan\n');
idx = find(strcmp({inv.uji}, 'T5'));
if isempty(idx)
    warning('analisis_run:kosong', 'Tidak ada rekaman T5.');
    H = struct('tabel', table(), 'reg', struct());
    return;
end

nR = numel(idx);
base = strings(nR, 1); arah = zeros(nR, 1); rep = zeros(nR, 1);
uDuty = nan(nR, 1); vAkhir = nan(nR, 1); aAwal = nan(nR, 1);
xTotal = nan(nR, 1); bergerak = false(nR, 1); durasi = nan(nR, 1);

for i = 1:nR
    d = muat_run(P, inv(idx(i)));
    base(i) = string(d.base);
    arah(i) = inv(idx(i)).arah;
    rep(i)  = inv(idx(i)).rep;
    uDuty(i) = inv(idx(i)).nilai * arah(i);

    % awal step: sampel pertama dengan |u| melewati separuh puncak
    up = max(abs(d.u));
    iStep = find(abs(d.u) >= 0.5*up, 1);
    if isempty(iStep), continue; end
    durasi(i) = d.t(end) - d.t(iStep);

    % v akhir: 50 ms terakhir
    nWin = max(3, round(0.05 * d.fs));
    iA = max(iStep, d.N - nWin);
    vAkhir(i) = (d.x(d.N) - d.x(iA)) / (d.t(d.N) - d.t(iA));
    xTotal(i) = d.x(d.N) - d.x(iStep);
    bergerak(i) = abs(xTotal(i)) > 3 * P.xpc;

    % percepatan awal: fit kuadratik pada 120 ms pertama (dipotong bila cart
    % belum bergerak sehingga tidak ada informasi)
    iB = min(d.N, iStep + round(0.12 * d.fs));
    iGerak = find(abs(d.x - d.x(iStep)) > 2*P.xpc, 1);
    if isempty(iGerak) || iGerak + 8 > iB
        continue;
    end
    tau = d.t(iGerak:iB) - d.t(iGerak);
    xx  = d.x(iGerak:iB) - d.x(iGerak);
    if numel(tau) >= 6
        c = polyfit(tau, xx, 2);
        aAwal(i) = 2 * c(1);
    end
end

H.tabel = table(base, arah, rep, uDuty, vAkhir, aAwal, 1e3*xTotal, bergerak, ...
    durasi, 'VariableNames', {'base', 'arah', 'rep', 'u_duty', 'v_akhir', ...
    'a_awal', 'x_total_mm', 'bergerak', 'durasi_s'});

% ---- regresi a_awal terhadap duty pada run yang bergerak --------------
H.reg = struct('slope', NaN, 'intercept', NaN, 'R2', NaN, 'ku_eff', NaN, ...
               'Fk_eff', NaN, 'n', 0, 'uBreak', NaN);
m = bergerak & isfinite(aAwal) & abs(aAwal) > 0.05;
if nnz(m) >= 3
    A = [uDuty(m), ones(nnz(m), 1)];
    cf = A \ aAwal(m);
    yh = A * cf;
    sst = sum((aAwal(m) - mean(aAwal(m))).^2);
    H.reg.slope = cf(1);
    H.reg.intercept = cf(2);
    H.reg.n = nnz(m);
    if sst > 0, H.reg.R2 = 1 - sum((aAwal(m) - yh).^2)/sst; end
    H.reg.ku_eff = cf(1) * P.Mp;
    H.reg.Fk_eff = -cf(2) * P.Mp;
    if isfinite(H.reg.ku_eff) && H.reg.ku_eff ~= 0
        H.reg.uBreak = H.reg.Fk_eff / H.reg.ku_eff;
    end
    fprintf('  a_awal = %.2f u %+.2f (R^2 = %.3f, %d run bergerak)\n', ...
        cf(1), cf(2), H.reg.R2, H.reg.n);
    fprintf(['  -> nisbah ku/Mp ~ %.2f, Fk/Mp ~ %.2f. ANGKA INI BIAS KE BAWAH: ' ...
        'jendela ukur dimulai setelah cart meluncur, sehingga beq*v sudah ' ...
        'bekerja dan Fd sudah naik dari nol; intercept menyerap beq*v, bukan Fk. ' ...
        'Dipakai hanya sebagai pemeriksaan bentuk (Protokol 4.6 butir 3).\n'], ...
        cf(1), -cf(2));
else
    fprintf('  Regresi a(0) tidak dapat dilakukan (titik bergerak < 3).\n');
end

nGerak = nnz(bergerak);
fprintf('  %d run, %d bergerak (|x| > 3 count)\n', nR, nGerak);

% --- gambar ------------------------------------------------------------
fig = figure('Color', 'w', 'Position', [80 80 1000 620]);
tl = tiledlayout(fig, 2, 1, 'Padding', 'compact', 'TileSpacing', 'compact');

nexttile(tl); hold on; grid on; box on;
for i = 1:nR
    d = muat_run(P, inv(idx(i)));
    up = max(abs(d.u));
    iStep = find(abs(d.u) >= 0.5*up, 1);
    if isempty(iStep), continue; end
    if bergerak(i)
        col = P.warna.aksen;
    else
        col = [0.75 0.75 0.75];
    end
    plot(1e3*(d.t - d.t(iStep)), 1e3*(d.x - d.x(iStep)), '-', 'Color', col, ...
        'LineWidth', 1);
end
xlim([-20 320]); xlabel('t - t_{step} [ms]'); ylabel('x - x_{step} [mm]');
title('T5 — respons posisi terhadap step duty (abu-abu: tidak bergerak)');

nexttile(tl); hold on; grid on; box on;
plot(uDuty(bergerak), aAwal(bergerak), 'o', 'MarkerSize', 8, 'LineWidth', 1.2, ...
    'Color', P.warna.aksen, 'MarkerFaceColor', P.warna.aksen);
if isfinite(H.reg.slope)
    uu = linspace(min(uDuty(bergerak)) - 0.05, max(uDuty(bergerak)) + 0.05, 50);
    plot(uu, H.reg.slope*uu + H.reg.intercept, '-', 'Color', P.warna.model, ...
        'LineWidth', 1.8);
    xline(H.reg.uBreak, ':', 'Color', P.warna.kedua, 'LineWidth', 1.4);
end
yline(0, 'k-');
xlabel('u [duty]'); ylabel('a_{awal} [m/s^2]');
legend({'run bergerak', 'fit linier', 'u = F_k/k_u'}, 'Location', 'northwest');
title(sprintf('a_{awal} vs duty (kemiringan %.2f m/s^2 per duty)', H.reg.slope));
gbr_simpan(fig, P, 'T5_percepatan');
end
