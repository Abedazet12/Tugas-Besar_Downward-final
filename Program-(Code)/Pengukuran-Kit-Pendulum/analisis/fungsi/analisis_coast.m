function H = analisis_coast(P, inv)
%ANALISIS_COAST T4 - coast: b_x dan validasi jarak berhenti (Protokol 4.5).
%
%   T4 TIDAK dipakai untuk menetapkan beq atau Fk (Protokol 4.5 butir 2).
%   Yang dilaporkan: v0 saat motor dilepas, jarak berhenti, waktu berhenti,
%   dan perlambatan awal |a| yang setara gaya gesek saat u = 0.
%   b_x diidentifikasi di fit gabungan karena hanya T4 yang punya u = 0.
%
%   Keluaran H:
%     H.tabel  metrik per run (+ b_x hasil fit gabungan diisi validasi)
%     H.v0, H.jarak, H.aDec

fprintf('\n[T4] Coast: b_x dan jarak berhenti\n');
idx = find(strcmp({inv.uji}, 'T4'));
if isempty(idx)
    warning('analisis_coast:kosong', 'Tidak ada rekaman T4.');
    H = struct('tabel', table());
    return;
end

nR = numel(idx);
base = strings(nR, 1); ton = nan(nR, 1); rep = zeros(nR, 1); dir = zeros(nR, 1);
v0 = nan(nR, 1); jarak = nan(nR, 1); tBerhenti = nan(nR, 1);
aDec = nan(nR, 1); gaya = nan(nR, 1); tLepas = nan(nR, 1);

for i = 1:nR
    % run abort (cart menabrak batas XLIM) tidak dipakai: rekaman terpotong
    if inv(idx(i)).aborted
        fprintf('  dilewati (abort): %s\n', inv(idx(i)).base);
        continue;
    end
    d = muat_run(P, inv(idx(i)));
    base(i) = string(d.base);
    ton(i) = inv(idx(i)).nilai;
    rep(i) = inv(idx(i)).rep;

    % segmen pulsa (duty tinggi)
    [k0, k1] = cari_segmen(abs(d.u) > 0.5);
    if k0 == 0, continue; end
    dir(i) = sign(mean(d.u(k0:k1)));
    tLepas(i) = d.t(k1);

    % v0: kecepatan rata-rata 50 ms terakhir pulsa
    nWin = max(3, round(0.05 * d.fs));
    iA = max(k0, k1 - nWin);
    v0(i) = (d.x(k1) - d.x(iA)) / (d.t(k1) - d.t(iA));

    % perlambatan awal: regresi v(t) pada 20 ms pertama setelah lepas
    % (jendela 60 ms terlalu panjang: cart sudah berhenti, sehingga lerengnya
    % mendekati nol dan |a| terukur terlalu kecil)
    iB = min(d.N, k1 + round(0.02 * d.fs));
    if iB > k1 + 3
        tt = d.t(k1:iB) - d.t(k1);
        vv = d.v(k1:iB);
        c = polyfit(tt, vv, 1);
        aDec(i) = c(1);
    end
    gaya(i) = P.Mp * abs(aDec(i));

    % jarak berhenti: posisi terakhir sebelum |v| < 0,5 mm/s
    if abs(v0(i)) < 0.02
        % cart tidak bergerak sama sekali pada pulsa ini: tidak ada jarak
        % berhenti yang dapat diukur (bukan kegagalan, tetapi run kosong)
        continue;
    end
    kG = find(abs(d.v(k1+1:end)) > 5e-4, 1, 'last');
    if isempty(kG)
        kH = k1 + 1;
    else
        kH = min(k1 + kG, d.N);
    end
    jarak(i) = d.x(kH) - d.x(k1);
    tBerhenti(i) = d.t(kH) - d.t(k1);
end

H.tabel = table(base, ton, rep, dir, v0, 1e3*jarak, tBerhenti, aDec, gaya, tLepas, ...
    'VariableNames', {'base', 'ton_ms', 'rep', 'arah', 'v0', 'jarak_berhenti_mm', ...
                      't_berhenti_s', 'a_dec', 'gaya_gesek_N', 't_lepas_s'});
H.v0 = median(abs(v0), 'omitnan');
H.jarak = median(jarak, 'omitnan');
H.aDec = median(abs(aDec), 'omitnan');

fprintf('  %d run | v0 = %.3f m/s | jarak berhenti = %.1f mm | |a| = %.2f m/s^2\n', ...
    nR, H.v0, 1e3*H.jarak, H.aDec);
fprintf(['  Catatan: perlambatan saat u = 0 jauh lebih besar daripada model ' ...
         'drive; ini yang ditangkap b_x (Protokol 2.3).\n']);
nCepat = nnz(tBerhenti < 0.05 & abs(jarak) < 0.005);
if nCepat > 0
    fprintf(['  PERINGATAN: %d run berhenti dalam < 50 ms pada jarak < 5 mm. ' ...
        'Kemungkinan cart menyentuh penahan ujung rel (XLIM 0,225 m; ' ...
        'x mencapai %.0f mm) sehingga fase coast TIDAK memberi informasi ' ...
        'gesek yang sah.\n'], nCepat, 1e3*max(abs(jarak) + 0));
    H.coastSah = false;
else
    H.coastSah = true;
end

% --- gambar ------------------------------------------------------------
fig = figure('Color', 'w', 'Position', [80 80 1000 620]);
tl = tiledlayout(fig, 2, 1, 'Padding', 'compact', 'TileSpacing', 'compact');

nexttile(tl); hold on; grid on; box on;
for i = 1:nR
    d = muat_run(P, inv(idx(i)));
    [~, k1] = cari_segmen(abs(d.u) > 0.5);
    if k1 == 0, continue; end
    plot(1e3*(d.t - d.t(k1)), 1e3*(d.x - d.x(k1)), '-', 'LineWidth', 1);
end
xlim([-50 400]); xlabel('t - t_{lepas} [ms]'); ylabel('x - x_{lepas} [mm]');
title('T4 — posisi setelah motor dilepas');

nexttile(tl); hold on; grid on; box on;
for i = 1:nR
    d = muat_run(P, inv(idx(i)));
    [~, k1] = cari_segmen(abs(d.u) > 0.5);
    if k1 == 0 || k1 + 10 > d.N, continue; end
    plot(1e3*(d.t(k1:end) - d.t(k1)), d.v(k1:end), '-', 'LineWidth', 1);
end
xlim([-50 400]); yline(0, 'k-');
xlabel('t - t_{lepas} [ms]'); ylabel('v [m/s]');
title(sprintf('T4 — kecepatan setelah lepas (|a|_{awal} = %.2f m/s^2)', H.aDec));
gbr_simpan(fig, P, 'T4_coast');
end
