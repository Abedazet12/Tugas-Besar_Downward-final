function H = analisis_sustain(P, inv)
%ANALISIS_SUSTAIN T3 - duty tahan (Protokol rev3.0 subbab 4.4).
%
%   Fase 1 (t1) memecah stikslip pada duty tinggi, fase 2 (t2) memakai duty
%   tahan yang diuji. Klasifikasi (Protokol 4.4 butir 3):
%       berhenti : |v_akhir| < 5 mm/s
%       bergerak : |v_akhir| > 20 mm/s dan |v_akhir/v_awal| > 0,6
%   u_sustain = titik tengah antara duty terbesar yang berhenti dan terkecil
%   yang bergerak; F_k,eff = ku |u_sustain| (Pers. 14).
%
%   Keluaran H:
%     H.tabel   metrik per run
%     H.kurva   tabel ringkas per level duty (mean |v_akhir|)
%     H.uStop, H.uMove, H.uSustain, H.lebar

fprintf('\n[T3] Duty tahan (Fk efektif)\n');
idx = find(strcmp({inv.uji}, 'T3'));
if isempty(idx)
    warning('analisis_sustain:kosong', 'Tidak ada rekaman T3.');
    H = struct('tabel', table(), 'kurva', table(), 'uSustain', NaN, ...
               'uStop', NaN, 'uMove', NaN, 'lebar', NaN);
    return;
end

nR = numel(idx);
base = strings(nR, 1); rep = zeros(nR, 1);
uTahan = nan(nR, 1); uAwal = nan(nR, 1);
vAwal = nan(nR, 1); vAkhir = nan(nR, 1); rasio = nan(nR, 1);
status = strings(nR, 1); xTotal = nan(nR, 1);

for i = 1:nR
    d = muat_run(P, inv(idx(i)));
    base(i) = string(d.base); rep(i) = inv(idx(i)).rep;
    uTahan(i) = inv(idx(i)).nilai;

    % parameter fase dari metadata: HOLD <u_awal> <t1> <u_tahan> <t2>
    t = regexp(inv(idx(i)).perintah, ...
        'HOLD\s+([-+0-9.]+)\s+([-+0-9.]+)\s+([-+0-9.]+)\s+([-+0-9.]+)', ...
        'tokens', 'once');
    if ~isempty(t)
        uAwal(i) = str2double(t{1});
        t1 = str2double(t{2});
        t2 = str2double(t{4});
    else
        uAwal(i) = 0.77; t1 = 0.15; t2 = 0.40;
    end

    % awal fase tahan: sampel pertama setelah lead-in dengan |u| mendekati u_tahan
    lead = 0.2;
    iMulai = find(d.t >= lead + t1 - 1/d.fs, 1);
    iAkhir = min(d.N, round((lead + t1 + t2) * d.fs) + 1);
    if isempty(iMulai) || iAkhir - iMulai < 6, continue; end

    nWin = max(3, round(0.10 * d.fs));
    iA = min(iAkhir, iMulai + nWin);
    iB = max(iMulai, iAkhir - nWin);
    vAwal(i)  = (d.x(iA) - d.x(iMulai)) / (d.t(iA) - d.t(iMulai));
    vAkhir(i) = (d.x(iAkhir) - d.x(iB)) / (d.t(iAkhir) - d.t(iB));
    if abs(vAwal(i)) > 1e-6
        rasio(i) = vAkhir(i) / vAwal(i);
    end
    xTotal(i) = d.x(iAkhir) - d.x(iMulai);

    if abs(vAkhir(i)) < 5e-3
        status(i) = "berhenti";
    elseif abs(vAkhir(i)) > 20e-3 && abs(rasio(i)) > 0.6
        status(i) = "bergerak";
    else
        status(i) = "dekat batas";
    end
end

H.tabel = table(base, rep, uAwal, uTahan, vAwal, vAkhir, rasio, ...
    1e3*xTotal, status, ...
    'VariableNames', {'base', 'rep', 'u_awal', 'u_tahan', 'v_awal', ...
                      'v_akhir', 'rasio', 'x_total_mm', 'status'});

% ---- ringkasan per level duty ----------------------------------------
ug = unique(uTahan(isfinite(uTahan)));
nU = numel(ug);
uLevel = ug; vAkhirMean = nan(nU, 1); vAwalMean = nan(nU, 1);
nBerhenti = zeros(nU, 1); nBergerak = zeros(nU, 1); nTotal = zeros(nU, 1);
for k = 1:nU
    m = uTahan == ug(k);
    vAkhirMean(k) = mean(abs(vAkhir(m)), 'omitnan');
    vAwalMean(k)  = mean(abs(vAwal(m)), 'omitnan');
    nBerhenti(k) = nnz(status(m) == "berhenti");
    nBergerak(k) = nnz(status(m) == "bergerak");
    nTotal(k) = sum(m);
end
H.kurva = table(uLevel, vAwalMean, vAkhirMean, nBerhenti, nBergerak, nTotal, ...
    'VariableNames', {'u_tahan', 'v_awal_mean', 'v_akhir_mean', ...
                      'n_berhenti', 'n_bergerak', 'n_total'});

% ---- u_sustain -------------------------------------------------------
H.uStop = NaN; H.uMove = NaN;
for k = 1:nU
    if nBerhenti(k) == nTotal(k) && nTotal(k) > 0
        H.uStop = max([H.uStop, ug(k)]);
    elseif nBergerak(k) > 0
        H.uMove = min([H.uMove, ug(k)]);
    end
end
H.lebar = NaN;
if isfinite(H.uStop) && isfinite(H.uMove)
    H.uSustain = 0.5 * (H.uStop + H.uMove);
    H.lebar = H.uMove - H.uStop;
    fprintf('  u_sustain = %.3f duty (berhenti di %.3f, bergerak di %.3f)\n', ...
        H.uSustain, H.uStop, H.uMove);
    if H.lebar > 0.04
        fprintf(['  PERINGATAN: lebar selang %.3f > 0,04 duty; transisi belum ' ...
                 'terlewati rapat.\n'], H.lebar);
    end
else
    H.uSustain = NaN;
    if ~isfinite(H.uMove)
        fprintf('  Semua level berhenti: tidak ada titik bergerak. Naikkan grid.\n');
    end
    if ~isfinite(H.uStop)
        fprintf('  Semua level bergerak: tidak ada titik berhenti. Turunkan grid.\n');
    end
end
fprintf('  %d run pada %d level duty (grid %s)\n', nR, nU, mat2str(ug(:).'));

% --- gambar ------------------------------------------------------------
fig = figure('Color', 'w', 'Position', [80 80 1000 560]);
tl = tiledlayout(fig, 1, 2, 'Padding', 'compact', 'TileSpacing', 'compact');

nexttile(tl); hold on; grid on; box on;
plot(ug, 1e3*vAwalMean, 'o-', 'LineWidth', 1.6, 'Color', P.warna.aksen, ...
    'MarkerFaceColor', P.warna.aksen);
plot(ug, 1e3*vAkhirMean, 's-', 'LineWidth', 1.6, 'Color', P.warna.model, ...
    'MarkerFaceColor', P.warna.model);
yline(5, '--', 'Color', [0.5 0.5 0.5]); yline(20, ':', 'Color', [0.5 0.5 0.5]);
if isfinite(H.uSustain)
    xline(H.uSustain, '-', sprintf('u_{sustain} = %.3f', H.uSustain), ...
        'Color', P.warna.kedua, 'LineWidth', 1.6);
end
xlabel('u_{tahan} [duty]'); ylabel('|v| [mm/s]');
legend({'v awal fase tahan', 'v akhir fase tahan', '5 mm/s', '20 mm/s'}, ...
    'Location', 'northwest');
title('T3 — kecepatan pada fase tahan');

nexttile(tl); hold on; grid on; box on;
for i = 1:nR
    d = muat_run(P, inv(idx(i)));
    lead = 0.2;
    plot(1e3*(d.t - lead), 1e3*d.x, '-', 'LineWidth', 0.9);
end
xlim([-50 500]); xlabel('t - lead [ms]'); ylabel('x [mm]');
title('T3 — perpindahan cart');
gbr_simpan(fig, P, 'T3_duty_tahan');
end
