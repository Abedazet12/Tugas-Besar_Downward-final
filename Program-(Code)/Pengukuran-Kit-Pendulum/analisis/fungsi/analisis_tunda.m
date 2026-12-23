function H = analisis_tunda(P, inv)
%ANALISIS_TUNDA C8 - tunda aktuator dan loop (Protokol rev3.0 subbab 4.1).
%
%   Menaksir tunda tau_d dari rekaman step duty 0 -> 0,8 pada 1000 Hz.
%   Dua penaksir independen, keduanya dari posisi mentah (bukan turunan):
%     (1) onset  : sampel pertama dengan |x - x_step| >= 3 count yang
%                  bertahan 20 ms  -> tau_onset (memuat waktu naik mekanis)
%     (2) parabola: fit x(t) = x0 + 1/2 a (t - t0)^2 pada 120 ms pertama
%                  gerak; titik puncak t0 memberi tunda efektif tau_parab
%   tau_parab dipakai model karena tidak bergantung pada tingkat percepatan.
%
%   Keluaran H:
%     H.tabel  tabel per run
%     H.taud   nilai yang dipakai model [s]
%     H.med, H.sebar, H.n

fprintf('\n[C8] Tunda aktuator dan loop\n');
idx = find(strcmp({inv.uji}, 'C8'));
if isempty(idx)
    warning('analisis_tunda:kosong', 'Tidak ada rekaman C8.');
    H = struct('tabel', table(), 'taud', 0, 'med', NaN, 'sebar', NaN, 'n', 0);
    return;
end

nR = numel(idx);
base = strings(nR, 1); arah = zeros(nR, 1); rep = zeros(nR, 1);
uStep = zeros(nR, 1); tStep = zeros(nR, 1);
tOnset = nan(nR, 1); tParab = nan(nR, 1); aParab = nan(nR, 1);
xAkhir = nan(nR, 1); tBerhenti = nan(nR, 1);
fs = nan(nR, 1);

for i = 1:nR
    d = muat_run(P, inv(idx(i)));
    fs(i) = d.fs;
    base(i) = string(d.base); arah(i) = inv(idx(i)).arah; rep(i) = inv(idx(i)).rep;

    % --- awal step: sampel pertama dengan |u| melewati separuh puncak -----
    upuncak = max(abs(d.u));
    iStep = find(abs(d.u) >= 0.5 * upuncak, 1);
    if isempty(iStep), continue; end
    uStep(i) = d.u(iStep);
    tStep(i) = d.t(iStep);
    xRef = d.x(iStep);
    dx = abs(d.x - xRef);

    % --- penaksir 1: onset 3 count bertahan 20 ms -------------------------
    nTahan = max(2, round(0.02 * d.fs));
    kand = find(dx >= 3 * P.xpc);
    for k = kand(:)'
        if k + nTahan <= d.N && all(dx(k:k+nTahan) >= 3 * P.xpc)
            tOnset(i) = d.t(k) - tStep(i);
            break;
        end
    end

    % --- penaksir 2: parabola pada 120 ms pertama gerak -------------------
    iAkhir = min(d.N, iStep + round(0.12 * d.fs));
    % hentikan lebih awal bila cart sudah berhenti bergerak (stick-slip C8)
    if iAkhir > iStep + 10
        dv = abs(diff(d.x(iStep:iAkhir)));
        kStop = find(dv == 0 & [0; dv(1:end-1) == 0], 1);
        if ~isempty(kStop) && kStop > 8
            iAkhir = iStep + kStop - 2;
        end
    end
    iWin = iStep:max(iStep + 8, iAkhir);
    tau = d.t(iWin) - tStep(i);
    xx  = d.x(iWin) - xRef;
    if numel(tau) >= 6 && any(xx ~= 0)
        c = polyfit(tau, xx, 2);
        if c(1) > 0
            t0 = -c(2) / (2 * c(1));
            tParab(i) = min(max(t0, 0), 0.05);
            aParab(i) = 2 * c(1);
        end
    end

    % --- jarak dan waktu berhenti (diagnostik stick-slip) -----------------
    xAkhir(i) = d.x(end) - xRef;
    vb = d.v;
    kGerak = find(abs(vb) > 2e-3, 1, 'last');
    if ~isempty(kGerak) && kGerak > iStep
        tBerhenti(i) = d.t(kGerak) - tStep(i);
    end
end

H.tabel = table(base, arah, rep, fs, uStep, tStep, 1e3*tOnset, 1e3*tParab, ...
    aParab, 1e3*xAkhir, tBerhenti, ...
    'VariableNames', {'base', 'arah', 'rep', 'fs', 'u_step', 't_step', ...
                      'taud_onset_ms', 'taud_parab_ms', 'a_parab', ...
                      'x_akhir_mm', 't_berhenti_s'});

tP = tParab(isfinite(tParab));
tO = tOnset(isfinite(tOnset));
H.n = numel(tP);
H.med = median(tP);
H.sebar = std(tP);
H.medOnset = median(tO);
H.sebarOnset = std(tO);

% Protokol 4.1 butir 5: bila tau_d < 1 ms, tulis 0 dan laporkan batas atasnya.
if H.med < 1e-3
    H.taud = 0;
    H.catatan = 'tau_d < 1 ms: dipakai 0 (batas atas dilaporkan)';
else
    H.taud = H.med;
    H.catatan = 'tau_d dari fit parabola dipakai model';
end

fprintf('  %d run | tau_onset = %.2f +/- %.2f ms | tau_parab = %.2f +/- %.2f ms\n', ...
    H.n, 1e3*H.medOnset, 1e3*H.sebarOnset, 1e3*H.med, 1e3*H.sebar);
fprintf('  dipakai model: tau_d = %.2f ms (%s)\n', 1e3*H.taud, H.catatan);

% --- gambar -------------------------------------------------------------
fig = figure('Color', 'w', 'Position', [80 80 960 560]);
tl = tiledlayout(fig, 1, 2, 'Padding', 'compact', 'TileSpacing', 'compact');
nexttile(tl); hold on; grid on; box on;
for i = 1:nR
    d = muat_run(P, inv(idx(i)));
    upuncak = max(abs(d.u));
    iStep = find(abs(d.u) >= 0.5*upuncak, 1);
    if isempty(iStep) || ~isfinite(tParab(i)), continue; end
    tau = d.t - d.t(iStep);
    plot(1e3*tau, 1e3*(d.x - d.x(iStep)), '-', 'Color', [0.6 0.6 0.6], ...
        'LineWidth', 0.8);
end
tauG = linspace(0, 120, 200);
yG = mean(aParab(isfinite(aParab))) / 2 * (1e-3*tauG - H.med).^2 * 1e3;
plot(tauG, max(yG, 0), '-', 'Color', P.warna.model, 'LineWidth', 2);
xlim([-5 120]); xlabel('t - t_{step} [ms]'); ylabel('x - x_{step} [mm]');
title('Onset gerak cart (semua run C8)');
legend({'run', 'parabola rata-rata'}, 'Location', 'northwest');

nexttile(tl); hold on; grid on; box on;
histogram(1e3*tP, 10, 'FaceColor', P.warna.aksen);
xline(1e3*H.med, '--', 'Color', P.warna.model, 'LineWidth', 1.8);
xline(1, ':', 'Color', [0.4 0.4 0.4], 'LineWidth', 1.4);
xlabel('\tau_d dari fit parabola [ms]'); ylabel('jumlah run');
title(sprintf('Sebaran \\tau_d (median %.2f ms)', 1e3*H.med));
legend({'sebaran', 'median', 'ambang 1 ms'}, 'Location', 'best');
title(tl, sprintf('C8 — tunda aktuator, %d run', H.n));
gbr_simpan(fig, P, 'C8_tunda_aktuator');
end
