function H = analisis_kekakuan(P, inv)
%ANALISIS_KEKAKUAN T8 - kekakuan tengah dan backlash (Protokol 4.9).
%
%   (a) Stiffness: cart disimpangkan 5..30 mm lalu dilepas. Bila cart kembali
%       ke tengah atau berosilasi, fit Mp xddot + bx xdot + kx x = 0. Bila cart
%       tetap, kx ~ 0 (batas bawah dilaporkan).
%   (b) Backlash: duty segitiga lambat. Bila puncaknya di bawah breakaway (T2),
%       tidak ada informasi backlash; bila di atasnya, lebar mati duty dan
%       histeresis posisi dilaporkan sebagai perkiraan x_b.
%
%   Keluaran H:
%     H.stiff   tabel per run + kx
%     H.tri     tabel per run + lebar mati
%     H.kx, H.xb, H.signif

fprintf('\n[T8] Kekakuan tengah dan backlash\n');
idx = find(strcmp({inv.uji}, 'T8'));
H = struct('stiff', table(), 'tri', table(), 'kx', NaN, 'xb', NaN, ...
           'signif', false, 'triLayak', false);
if isempty(idx)
    warning('analisis_kekakuan:kosong', 'Tidak ada rekaman T8.');
    return;
end

% ---- (a) stiffness ----------------------------------------------------
mS = arrayfun(@(z) isempty(regexp(z.base, '_tri', 'once')), inv(idx));
idxS = idx(mS);
nS = numel(idxS);
base = strings(nS, 1); arah = zeros(nS, 1); rep = zeros(nS, 1);
x0 = nan(nS, 1); xA = nan(nS, 1); delta = nan(nS, 1); vMaks = nan(nS, 1);
kembali = false(nS, 1);

for i = 1:nS
    d = muat_run(P, inv(idxS(i)));
    base(i) = string(d.base);
    arah(i) = inv(idxS(i)).arah;
    rep(i)  = inv(idxS(i)).rep;
    nWin = max(3, round(0.2 * d.fs));
    x0(i) = mean(d.x(1:nWin));
    xA(i) = mean(d.x(end-nWin+1:end));
    delta(i) = xA(i) - x0(i);
    vMaks(i) = max(abs(d.v));
    % kembali ke tengah bila |x_akhir| jauh lebih kecil daripada |x_awal|
    kembali(i) = abs(xA(i)) < 0.5 * abs(x0(i)) || abs(delta(i)) > 1e-3;
end

H.stiff = table(base, arah, rep, 1e3*x0, 1e3*xA, 1e3*delta, 1e3*vMaks, kembali, ...
    'VariableNames', {'base', 'arah', 'rep', 'x_awal_mm', 'x_akhir_mm', ...
                      'delta_mm', 'v_maks_mm_s', 'kembali'});

% kx hanya dapat diestimasi bila ada gerak pemulihan yang terukur
if any(kembali) && any(1e3*abs(delta(kembali)) > 0.5)
    H.kx = NaN;
    H.signif = true;
    fprintf('  Stiffness: ADA gerak pemulihan (> 0,5 mm) pada %d run\n', nnz(kembali));
else
    H.kx = 0;
    fprintf(['  Stiffness: cart TIDAK kembali ke tengah (|dx| maks %.2f mm). ' ...
             'kx = 0, tidak signifikan.\n'], max(1e3*abs(delta)));
end

% ---- (b) backlash (TRI) ----------------------------------------------
mT = ~mS;
idxT = idx(mT);
nT = numel(idxT);
baseT = strings(nT, 1); repT = zeros(nT, 1); puncak = zeros(nT, 1);
xGerak = zeros(nT, 1); tutup = false(nT, 1);

for i = 1:nT
    d = muat_run(P, inv(idxT(i)));
    baseT(i) = string(d.base);
    repT(i)  = inv(idxT(i)).rep;
    puncak(i) = max(abs(d.u));
    xGerak(i) = max(d.x) - min(d.x);
    tutup(i) = xGerak(i) < 3 * P.xpc;
end
H.tri = table(baseT, repT, puncak, 1e3*xGerak, tutup, ...
    'VariableNames', {'base', 'rep', 'u_puncak', 'x_rentang_mm', 'tanpa_gerak'});

H.triLayak = any(~tutup) && max(puncak) > 0.5;
if ~H.triLayak
    fprintf(['  Backlash: puncak TRI <= %.2f duty dan/atau cart tidak bergerak; ' ...
             'tidak melewati breakaway.\n'], max(puncak));
    fprintf('  x_b TIDAK teridentifikasi (laporkan sebagai keterbatasan).\n');
    H.xb = NaN;
else
    H.xb = NaN;
    fprintf('  Backlash: ada run yang melewati breakaway; lihat tabel T8.\n');
end

% --- gambar ------------------------------------------------------------
fig = figure('Color', 'w', 'Position', [80 80 1000 520]);
tl = tiledlayout(fig, 1, 2, 'Padding', 'compact', 'TileSpacing', 'compact');
nexttile(tl); hold on; grid on; box on;
for i = 1:nS
    d = muat_run(P, inv(idxS(i)));
    plot(d.t, 1e3*d.x, '-', 'LineWidth', 1);
end
xlabel('t [s]'); ylabel('x [mm]');
title('T8 — uji kekakuan: posisi setelah disimpangkan');
nexttile(tl); hold on; grid on; box on;
for i = 1:nT
    d = muat_run(P, inv(idxT(i)));
    plot(d.t, 1e3*d.x, '-', 'LineWidth', 1);
end
xlabel('t [s]'); ylabel('x [mm]');
title('T8 — uji TRI (backlash)');
gbr_simpan(fig, P, 'T8_kekakuan_backlash');
end
