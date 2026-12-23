function H = analisis_drag(P, inv)
%ANALISIS_DRAG T1 - peta drag rezim motor aktif (Protokol rev3.0 subbab 4.2).
%
%   Pada keadaan tunak gaya aktuator sama dengan gaya gesek (Pers. 12):
%       u = (beq/ku) v + (Fk/ku) tanh(v/vs) + [(Fs-Fk)/ku] e^{-(v/vst)^2} tanh(v/vs)
%   dengan b = 0 (tanpa dead zone). Fit M1 hanya memakai dua suku pertama;
%   M2 menambahkan suku Stribeck dengan vst pada grid.
%
%   Segmen tunak diterima bila (Protokol 4.2 butir 5):
%       |v_mean - v_sp| <= 5% v_sp, std(u) <= 0,02, tidak saturasi
%   dan diambil 50% terakhir segmen aktif (minimal 0,3 s).
%
%   Keluaran H:
%     H.tabel     metrik per run
%     H.fitM1     struct (a = beq/ku, b = Fk/ku, R2, cond, n, se, sebaran)
%     H.fitM2     struct (vst terbaik, peningkatan F, p)
%     H.nValid    jumlah titik valid
%     H.layak     true bila kriteria Tabel 7 untuk T1 terpenuhi

fprintf('\n[T1] Peta drag rezim motor aktif\n');
idx = find(strcmp({inv.uji}, 'T1'));
if isempty(idx)
    warning('analisis_drag:kosong', 'Tidak ada rekaman T1.');
    H = struct('tabel', table(), 'nValid', 0, 'layak', false);
    return;
end

nR = numel(idx);
base = strings(nR, 1); arah = zeros(nR, 1); rep = zeros(nR, 1);
vsp = zeros(nR, 1); vMean = nan(nR, 1); uMean = nan(nR, 1); uStd = nan(nR, 1);
salah = nan(nR, 1); saturasi = false(nR, 1); durasi = nan(nR, 1);
nSampel = zeros(nR, 1); valid = false(nR, 1);

for i = 1:nR
    d = muat_run(P, inv(idx(i)));
    base(i) = string(d.base);
    arah(i) = inv(idx(i)).arah;
    rep(i)  = inv(idx(i)).rep;
    vsp(i)  = inv(idx(i)).nilai * arah(i);

    % segmen duty aktif terpanjang
    [k0, k1] = cari_segmen(abs(d.u) > 0.02);
    if k0 == 0 || (k1 - k0) < 0.15 * d.fs
        continue;
    end

    % 50% terakhir segmen, minimal 0,3 s
    nTunak = max(round(0.3 * d.fs), round(P.opsi.fraksiTunak * (k1 - k0)));
    i0 = max(k0, k1 - nTunak + 1);
    idxS = i0:k1;

    dt = d.t(idxS(end)) - d.t(idxS(1));
    vMean(i) = (d.x(idxS(end)) - d.x(idxS(1))) / dt;
    uMean(i) = mean(d.u(idxS));
    uStd(i)  = std(d.u(idxS));
    nSampel(i) = numel(idxS);
    durasi(i)  = dt;
    saturasi(i) = any(abs(d.u(idxS)) >= P.umax - 1e-3);

    if vsp(i) ~= 0
        salah(i) = abs(abs(vMean(i)) - abs(vsp(i))) / abs(vsp(i));
    end
    valid(i) = salah(i) <= P.opsi.vTolRel && uStd(i) <= P.opsi.uStdMaks && ...
               ~saturasi(i) && isfinite(vMean(i));
end

H.tabel = table(base, arah, rep, vsp, vMean, uMean, uStd, salah, durasi, ...
    nSampel, saturasi, valid, ...
    'VariableNames', {'base', 'arah', 'rep', 'v_sp', 'v_mean', 'u_mean', ...
                      'u_std', 'salah_rel', 'durasi_s', 'n_sampel', ...
                      'saturasi', 'valid'});
H.nValid = nnz(valid);
if H.nValid > 0
    H.vMaks = max(abs(vMean(valid)));
else
    % tidak ada titik valid: laporkan v maksimum yang benar-benar tercapai
    H.vMaks = max(abs(vMean), [], 'omitnan');
end

fprintf('  %d run, %d titik tunak valid (kriteria |v-v_sp| <= 5%%, std(u) <= 0,02)\n', ...
    nR, H.nValid);
if H.nValid > 0
    fprintf('  v valid: %.3f .. %.3f m/s | u: %.3f .. %.3f\n', ...
        min(abs(vMean(valid))), max(abs(vMean(valid))), ...
        min(uMean(valid)), max(uMean(valid)));
end

% ---- fit M1: u = a v + b tanh(v/vs), b = Fk/ku -------------------------
H.fitM1 = struct('a', NaN, 'b', NaN, 'R2', NaN, 'cond', NaN, 'n', 0, ...
                 'se', [NaN NaN], 'sse', NaN);
vV = vMean(valid); uV = uMean(valid); wV = 1 ./ max(uStd(valid), 0.005);
if H.nValid >= 3 && numel(unique(round(vV, 4))) >= 3
    A = [vV, tanh(vV / P.vsHz)];
    cf = wls(A, uV, wV);
    uh = A * cf;
    sst = sum((uV - mean(uV)).^2);
    H.fitM1.a = cf(1);
    H.fitM1.b = cf(2);
    H.fitM1.n = H.nValid;
    if sst > 0, H.fitM1.R2 = 1 - sum((uV - uh).^2)/sst; end
    Aw = A .* wV;
    cw = cond(Aw);
    if isfinite(cw), H.fitM1.cond = cw; else, H.fitM1.cond = Inf; end
    H.fitM1.sse = sum((wV .* (uV - uh)).^2);
    % galat baku koefisien
    dof = max(1, H.nValid - 2);
    s2 = H.fitM1.sse / dof;
    C = s2 * inv(Aw' * Aw);
    H.fitM1.se = sqrt(diag(C)).';

    fprintf('  M1: beq/ku = %.4f, Fk/ku = %.4f (R^2 = %.4f, cond = %.0f)\n', ...
        cf(1), cf(2), H.fitM1.R2, H.fitM1.cond);
    % faktor skala: beq = a ku, Fk = b ku (diisi setelah ku dari fit gabungan)
else
    fprintf('  M1 tidak dapat difit: titik valid < 3 atau v tidak beragam.\n');
end

% ---- subset LONGGA R (diagnostik, tidak memenuhi kriteria protokol) ----
% Protokol 4.2 mensyaratkan |v-v_sp| <= 5%. Pada dataset ini tidak ada run
% yang memenuhinya karena cart tidak mampu mengikuti setpoint. Supaya bentuk
% peta drag tetap dapat dilaporkan, dipakai subset "bergerak" dengan syarat
% yang lebih longgar; hasilnya HARUS dibaca sebagai diagnostik, bukan
% parameter final.
H.fitLonggar = struct('a', NaN, 'b', NaN, 'R2', NaN, 'cond', NaN, 'n', 0, ...
                      'se', [NaN NaN], 'syarat', '');
mGerak = abs(vMean) > 0.02 & abs(vMean) > 0.5*abs(vsp) & uStd <= 0.05 & ~saturasi;
H.nLonggar = nnz(mGerak);
if H.nLonggar >= 3
    vL = vMean(mGerak); uL = uMean(mGerak); wL = 1./max(uStd(mGerak), 0.005);
    A = [vL, tanh(vL / P.vsHz)];
    cf = wls(A, uL, wL);
    uh = A * cf;
    sst = sum((uL - mean(uL)).^2);
    H.fitLonggar.a = cf(1); H.fitLonggar.b = cf(2);
    H.fitLonggar.n = H.nLonggar;
    H.fitLonggar.sse = sum((wL.*(uL-uh)).^2);
    if sst > 0, H.fitLonggar.R2 = 1 - sum((uL-uh).^2)/sst; end
    H.fitLonggar.cond = cond(A .* wL);
    H.fitLonggar.syarat = sprintf(['|v|>0,02 m/s, |v|>0,5|v_sp|, std(u)<=0,05, ' ...
        'tidak saturasi']);
    fprintf(['  subset longgar (diagnostik, %d run): beq/ku = %.4f, Fk/ku = %.4f ' ...
        '(R^2 = %.3f, cond = %.0f)\n'], H.nLonggar, cf(1), cf(2), ...
        H.fitLonggar.R2, H.fitLonggar.cond);
end

% ---- fit M2 (Stribeck) pada grid vst ----------------------------------
H.fitM2 = struct('vst', NaN, 'a', NaN, 'b', NaN, 'c', NaN, 'sse', Inf, ...
                 'p', NaN, 'F', NaN, 'dipakai', false);
if H.nValid >= 5
    gridVst = 0.005:0.005:0.100;
    sse1 = H.fitM1.sse; best = Inf;
    for iv = 1:numel(gridVst)
        vst = gridVst(iv);
        A2 = [vV, tanh(vV/P.vsHz), exp(-(vV/vst).^2) .* tanh(vV/P.vsHz)];
        c2 = wls(A2, uV, wV);
        e2 = sum((wV .* (uV - A2*c2)).^2);
        if e2 < best
            best = e2;
            H.fitM2.vst = vst; H.fitM2.a = c2(1); H.fitM2.b = c2(2);
            H.fitM2.c = c2(3); H.fitM2.sse = e2;
        end
    end
    if isfinite(best) && sse1 > 0
        nu1 = 1; nu2 = max(1, H.nValid - 3);
        F = ((sse1 - best)/nu1) / (best/nu2);
        H.fitM2.F = F;
        H.fitM2.p = pval_f(F, nu1, nu2);
        H.fitM2.dipakai = H.fitM2.p < 0.05;
        fprintf('  M2: vst = %.3f m/s, F = %.1f, p = %.3f -> %s\n', ...
            H.fitM2.vst, F, H.fitM2.p, tf(H.fitM2.dipakai, 'signifikan', ...
            'tidak signifikan; M1 dipakai'));
    end
else
    fprintf('  M2 tidak diuji: titik valid < 5 (vst tidak teridentifikasi).\n');
end

% ---- kriteria keberterimaan Tabel 7 ----------------------------------
H.layak = H.nValid >= 6 && H.vMaks >= 0.25 && ...
          isfinite(H.fitM1.R2) && H.fitM1.R2 >= 0.99 && H.fitM1.cond < 100;
if ~H.layak
    fprintf(['  STATUS T1: TIDAK memenuhi Tabel 7 (butuh >= 6 titik, ' ...
             'v_maks >= 0,25 m/s, R^2 >= 0,99).\n']);
    fprintf(['  Sebab: cart tidak mencapai setpoint pada v_sp rendah (stikslip/' ...
             'gesek statik) sehingga titik tunak gugur.\n']);
else
    fprintf('  STATUS T1: memenuhi Tabel 7.\n');
end

% ---- gambar ----------------------------------------------------------
fig = figure('Color', 'w', 'Position', [80 80 1000 620]);
tl = tiledlayout(fig, 2, 1, 'Padding', 'compact', 'TileSpacing', 'compact');

nexttile(tl); hold on; grid on; box on;
plot(vMean(~valid), uMean(~valid), 'o', 'MarkerSize', 6, ...
    'Color', [0.65 0.65 0.65], 'MarkerFaceColor', [0.85 0.85 0.85]);
if H.nLonggar >= 3
    plot(vMean(mGerak), uMean(mGerak), 's', 'MarkerSize', 7, ...
        'Color', P.warna.kedua, 'MarkerFaceColor', P.warna.kedua);
end
if H.nValid > 0
    plot(vV, uV, 'o', 'MarkerSize', 8, 'Color', P.warna.aksen, ...
        'MarkerFaceColor', P.warna.aksen);
    vv = linspace(min(vV)*1.05, max(vV)*1.05, 100);
    plot(vv, H.fitM1.a*vv + H.fitM1.b*tanh(vv/P.vsHz), '-', ...
        'Color', P.warna.model, 'LineWidth', 1.8);
end
if H.nLonggar >= 3
    vv = linspace(min(vMean(mGerak))*1.05, max(vMean(mGerak))*1.05, 100);
    plot(vv, H.fitLonggar.a*vv + H.fitLonggar.b*tanh(vv/P.vsHz), '--', ...
        'Color', P.warna.kedua, 'LineWidth', 1.8);
end
yline(0, 'k-'); xline(0, 'k-');
xlabel('v_{mean} [m/s]'); ylabel('u_{mean} [duty]');
legend({'ditolak', 'bergerak (longgar)', 'valid', 'fit M1 valid', ...
    'fit longgar'}, 'Location', 'northwest');
title(sprintf('T1 - peta drag tunak (%d valid, %d bergerak, %d run)', ...
    H.nValid, H.nLonggar, nR));

nexttile(tl); hold on; grid on; box on;
if H.nLonggar >= 3
    resid = uMean(mGerak) - (H.fitLonggar.a*vMean(mGerak) + ...
        H.fitLonggar.b*tanh(vMean(mGerak)/P.vsHz));
    stem(vMean(mGerak), resid, 'filled', 'Color', P.warna.kedua);
    yline(0, 'k-');
    xlabel('v_{mean} [m/s]'); ylabel('residu u');
    title(sprintf('Residu subset longgar (R^2 = %.3f, cond = %.0f)', ...
        H.fitLonggar.R2, H.fitLonggar.cond));
else
    text(0.1, 0.5, 'tidak dapat difit', 'Units', 'normalized');
end
gbr_simpan(fig, P, 'T1_peta_drag');
end


% ======================================================================
function cf = wls(A, y, w)
%WLS Kuadrat terkecil terbobot (tanpa Statistics Toolbox).
Aw = A .* w(:);
yw = y(:) .* w(:);
cf = Aw \ yw;
end

function s = tf(kondisi, a, b)
if kondisi, s = a; else, s = b; end
end
