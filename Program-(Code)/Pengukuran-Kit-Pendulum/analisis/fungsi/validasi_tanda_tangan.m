function V = validasi_tanda_tangan(P, inv, H)
%VALIDASI_TANDA_TANGAN Validasi model final dan tanda tangan fisis (Bab 6).
%
%   Tiga lapisan validasi Protokol rev3.0 Bab 6 yang dapat dijalankan pada
%   dataset ini:
%     (1) konsistensi parameter (delta > 0, Jp vs mL^2/3, Mp >= M+m, gesek >= 0)
%     (2) validasi data: T4 (jarak berhenti, NRMSE) dan T5 (FIT, a(0), v(0,5))
%     (3) tanda tangan fisis Tabel 8 terhadap model dan data
%   T7 dan T9 tidak ada di dataset; lapisan validasi kontrol TIDAK dapat
%   dijalankan dan dicatat sebagai keterbatasan.
%
%   Keluaran V: .konsist, .t4, .t5, .tanda, .lin (A, B, kutub), .layak

fprintf('\n[VALIDASI] Validasi model final dan tanda tangan fisis\n');

% ---- model final ------------------------------------------------------
pc.ku  = H.gab.fit.ku;
pc.beq = H.gab.fit.beq;
pc.bx  = H.gab.fit.bx;
pc.Fk  = H.gab.fit.Fk;
pc.Fs  = H.gab.fit.Fs;
pc.model = H.gab.fit.model;
pc.stik  = H.gab.fit.stik;
pc.taud  = H.gab.fit.taud;
pc.vst   = H.gab.fit.vst;
pc.Mp  = P.Mp;
pc.vs  = P.vsHz;

pp.Jp = H.t6.fit.Jp;  pp.bth = H.t6.fit.bth;
pp.Tk = H.t6.fit.Tk;  pp.b2  = H.t6.fit.b2;

% ======================================================================
% (1) Konsistensi parameter
% ======================================================================
Delta = P.Mp * pp.Jp - P.ml^2;
lam   = sqrt(P.Mp * P.mgl / Delta);
V.lin.Delta = Delta;
V.lin.lambda = lam;
V.konsist = struct();
V.konsist.delta_pos = Delta > 0;
V.konsist.Jp_acuan = P.JpRef;
V.konsist.Jp_galat = (pp.Jp - P.JpRef) / P.JpRef;
V.konsist.Jp_ok = abs(V.konsist.Jp_galat) <= 0.05;
V.konsist.Mp_ok = P.Mp >= P.M + P.m - 1e-9;
V.konsist.gesek_ok = all([pc.ku, pc.beq, pc.Fk, pc.Fs, pc.bx, pp.Tk] >= 0);
V.konsist.layak = V.konsist.delta_pos && V.konsist.Mp_ok && ...
                  V.konsist.gesek_ok && V.konsist.Jp_ok;

fprintf('  Delta = %.4e kg^2.m^2 (>0: %s) | Jp = %.4e vs mL^2/3 = %.4e (%.1f%%)\n', ...
    Delta, tf(V.konsist.delta_pos), pp.Jp, P.JpRef, 100*V.konsist.Jp_galat);
fprintf('  lambda cart bebas = %.3f rad/s (prediksi; tidak ada data T7)\n', lam);

% ---- model linear di sekitar upright ---------------------------------
mp = P.m;
Dm = P.Mp * pp.Jp - P.ml^2;
A = [0 0 1 0;
     0 0 0 1;
     0  P.ml*P.mgl/Dm, -pp.Jp*pc.beq/Dm, -P.ml*pp.bth/Dm;
     0  P.Mp*P.mgl/Dm, -P.ml*pc.beq/Dm, -P.Mp*pp.bth/Dm];
Bv = [0; 0; pp.Jp*pc.ku/Dm; P.ml*pc.ku/Dm];
V.lin.A = A; V.lin.B = Bv;
V.lin.kutub = eig(A);
V.lin.C = [1 0 0 0; 0 1 0 0]; V.lin.D = [0; 0];
fprintf('  kutub model linear: %s\n', mat2str(round(V.lin.kutub, 3).'));

% ======================================================================
% (2) Validasi T4: jarak berhenti dan NRMSE x(t)
% ======================================================================
V.t4 = table();
idx = find(strcmp({inv.uji}, 'T4'));
if ~isempty(idx)
    n = numel(idx);
    base = strings(n, 1); v0 = nan(n, 1); jarakUkur = nan(n, 1);
    jarakModel = nan(n, 1); nrmse = nan(n, 1); galat = nan(n, 1);
    for i = 1:n
        if inv(idx(i)).aborted, continue; end
        d = muat_run(P, inv(idx(i)));
        base(i) = string(d.base);
        [Xm, Vm] = sim_run(P, d, pc);
        [k0, k1] = cari_segmen(abs(d.u) > 0.5);
        if k0 == 0, continue; end
        nWin = max(3, round(0.05 * d.fs));
        iA = max(k0, k1 - nWin);
        v0(i) = (d.x(k1) - d.x(iA)) / (d.t(k1) - d.t(iA));

        % jarak berhenti terukur (definisi sama dengan analisis_coast)
        kG = find(abs(d.v(k1+1:end)) > 5e-4, 1, 'last');
        if isempty(kG), kH = k1 + 1; else, kH = k1 + kG; end
        jarakUkur(i) = d.x(kH) - d.x(k1);

        % model: mulai dari posisi saat lepas, kecepatan dari model
        kM = find(abs(Vm(k1+1:end)) > 5e-4, 1, 'last');
        if isempty(kM), kHM = k1 + 1; else, kHM = k1 + kM; end
        jarakModel(i) = Xm(kHM) - Xm(k1);

        e = Xm - d.x;
        e = e - mean(e);
        nrmse(i) = 100 * norm(e) / max(max(d.x) - min(d.x), eps);
        galat(i) = (jarakModel(i) - jarakUkur(i)) / max(abs(jarakUkur(i)), 1e-9);
    end
    V.t4 = table(base, v0, 1e3*jarakUkur, 1e3*jarakModel, 100*galat, nrmse, ...
        'VariableNames', {'base', 'v0', 'jarak_ukur_mm', 'jarak_model_mm', ...
                          'galat_persen', 'NRMSE_persen'});
    V.t4_galatMed = median(abs(galat), 'omitnan');
    V.t4_nrmseMed = median(nrmse, 'omitnan');
    fprintf('  T4: galat jarak berhenti median %.1f%% (target <= 10%%), NRMSE median %.1f%%\n', ...
        100*V.t4_galatMed, V.t4_nrmseMed);
    V.t4_layak = V.t4_galatMed <= 0.10 && V.t4_nrmseMed <= 10;
else
    V.t4_galatMed = NaN; V.t4_nrmseMed = NaN; V.t4_layak = false;
end

% ======================================================================
% (3) Validasi T5: FIT, a(0), v(0,5 s)
% ======================================================================
V.t5 = table();
idx = find(strcmp({inv.uji}, 'T5'));
if ~isempty(idx)
    n = numel(idx);
    base = strings(n, 1); uD = nan(n, 1); fitv = nan(n, 1);
    aUkur = nan(n, 1); aModel = nan(n, 1); vUkur = nan(n, 1); vModel = nan(n, 1);
    for i = 1:n
        d = muat_run(P, inv(idx(i)));
        base(i) = string(d.base);
        arah = inv(idx(i)).arah;
        uD(i) = inv(idx(i)).nilai * arah;
        [Xm, Vm] = sim_run(P, d, pc);

        e = Xm - d.x;
        e = e - mean(e);
        fitv(i) = 100 * (1 - norm(e)/max(norm(d.x - mean(d.x)), eps));

        nWin = max(3, round(0.05 * d.fs));
        iA = max(1, d.N - nWin);
        vUkur(i)  = (d.x(d.N) - d.x(iA)) / (d.t(d.N) - d.t(iA));
        vModel(i) = (Xm(d.N) - Xm(iA)) / (d.t(d.N) - d.t(iA));

        % a(0): fit kuadratik pada jendela yang sama untuk data dan model
        up = max(abs(d.u));
        iStep = find(abs(d.u) >= 0.5*up, 1);
        if isempty(iStep), continue; end
        iG = find(abs(d.x - d.x(iStep)) > 2*P.xpc, 1);
        iB = min(d.N, iStep + round(0.12 * d.fs));
        if ~isempty(iG) && iG + 8 < iB
            tt = d.t(iG:iB) - d.t(iG);
            c1 = polyfit(tt, d.x(iG:iB) - d.x(iG), 2);
            c2 = polyfit(tt, Xm(iG:iB) - Xm(iG), 2);
            aUkur(i) = 2*c1(1);
            aModel(i) = 2*c2(1);
        end
    end
    V.t5 = table(base, uD, fitv, aUkur, aModel, vUkur, vModel, ...
        'VariableNames', {'base', 'u_duty', 'FIT_persen', 'a_ukur', ...
                          'a_model', 'v_ukur', 'v_model'});
    V.t5_fitMed = median(fitv, 'omitnan');
    m = abs(uD) >= 0.99;
    if any(m)
        % tanda tangan dibandingkan sebagai MAGNITUDO: run +1,0 dan -1,0
        % berarah berlawanan sehingga rata-rata bertanda saling meniadakan.
        V.a1_ukur = mean(abs(aUkur(m)), 'omitnan');
        V.a1_model = mean(abs(aModel(m)), 'omitnan');
        V.v1_ukur = mean(abs(vUkur(m)), 'omitnan');
        V.v1_model = mean(abs(vModel(m)), 'omitnan');
    else
        V.a1_ukur = NaN; V.a1_model = NaN; V.v1_ukur = NaN; V.v1_model = NaN;
    end
    fprintf('  T5: FIT median %.1f%%, rentang %.1f..%.1f%%\n', ...
        V.t5_fitMed, min(fitv), max(fitv));
    fprintf('      pada duty 1,0: a(0) ukur %.2f vs model %.2f m/s^2; v(0,5) ukur %.3f vs model %.3f m/s\n', ...
        V.a1_ukur, V.a1_model, V.v1_ukur, V.v1_model);
    V.t5_layak = V.t5_fitMed >= 85;
else
    V.t5_fitMed = NaN; V.t5_layak = false;
    V.a1_ukur = NaN; V.a1_model = NaN; V.v1_ukur = NaN; V.v1_model = NaN;
end

% ======================================================================
% (4) Tanda tangan fisis Tabel 8
% ======================================================================
uBreak = H.t2.ub;
uSust  = H.t3.uSustain;
aTorit = (pc.ku - pc.Fs) / P.Mp;
vTorit = (pc.ku - pc.Fk) / pc.beq;
Ttorit = 2*pi*sqrt(pp.Jp / P.mgl);
sTorit = 2*pp.Tk / P.mgl;

V.tanda = table( ...
    ["a(0) duty 1,0"; "v_ss duty 1,0"; "u_break"; "u_sustain"; ...
     "jarak berhenti coast"; "periode pendulum"; "susut amplitudo/1/2 siklus"; ...
     "lambda cart bebas"], ...
    ["T5"; "T5"; "T2"; "T3"; "T4"; "T6"; "T6"; "-"], ...
    [aTorit; vTorit; pc.Fs/pc.ku; pc.Fk/pc.ku; ...
     mean(V.t4.jarak_model_mm, 'omitnan'); Ttorit; sTorit; lam], ...
    [V.a1_ukur; V.v1_ukur; uBreak; uSust; ...
     mean(V.t4.jarak_ukur_mm, 'omitnan'); ...
     median(H.t6.tabel.T_periode_s, 'omitnan'); ...
     median(abs(H.t6.tabel.susut_abs_rad), 'omitnan'); NaN], ...
    ["m/s^2"; "m/s"; "duty"; "duty"; "mm"; "s"; "rad"; "rad/s"], ...
    [0.10; 0.10; 0.03; 0.03; 0.10; 0.02; 0.15; 0.10], ...
    'VariableNames', {'tanda_tangan', 'uji', 'prediksi', 'terukur', 'satuan', ...
                      'toleransi_rel'});
V.tanda.galat_rel = abs(V.tanda.terukur - V.tanda.prediksi) ./ ...
                    max(abs(V.tanda.prediksi), eps);
V.tanda.lolos = V.tanda.galat_rel <= V.tanda.toleransi_rel;
V.tanda.lolos(isnan(V.tanda.galat_rel)) = false;

fprintf('  Tanda tangan fisis:\n');
for i = 1:height(V.tanda)
    fprintf('    %-30s pred %9.4g  ukur %9.4g %-6s galat %5.1f%%  %s\n', ...
        V.tanda.tanda_tangan(i), V.tanda.prediksi(i), V.tanda.terukur(i), ...
        V.tanda.satuan(i), 100*V.tanda.galat_rel(i), ...
        tf(V.tanda.lolos(i), 'LOLOS', 'TIDAK'));
end

% ======================================================================
% Gambar validasi
% ======================================================================
if ~isempty(V.t4)
    fig = figure('Color', 'w', 'Position', [60 60 1000 620]);
    tl = tiledlayout(fig, 2, 1, 'Padding', 'compact', 'TileSpacing', 'compact');
    nexttile(tl); hold on; grid on; box on;
    plot(V.t4.jarak_ukur_mm, V.t4.jarak_model_mm, 'o', 'MarkerSize', 8, ...
        'Color', P.warna.aksen, 'MarkerFaceColor', P.warna.aksen);
    lim = [0 max([V.t4.jarak_ukur_mm; V.t4.jarak_model_mm])*1.1];
    plot(lim, lim, 'k--');
    xlim(lim); ylim(lim); axis square;
    xlabel('jarak berhenti terukur [mm]'); ylabel('model [mm]');
    title(sprintf('T4 — validasi jarak berhenti (galat median %.1f%%)', ...
        100*V.t4_galatMed));
    nexttile(tl); hold on; grid on; box on;
    bar([V.t4.jarak_ukur_mm, V.t4.jarak_model_mm], 'grouped');
    xlabel('run'); ylabel('jarak berhenti [mm]');
    legend({'terukur', 'model'}, 'Location', 'northwest');
    title('T4 — jarak berhenti per run');
    gbr_simpan(fig, P, 'validasi_T4');
end

if ~isempty(V.t5)
    fig = figure('Color', 'w', 'Position', [60 60 1000 620]);
    tl = tiledlayout(fig, 1, 2, 'Padding', 'compact', 'TileSpacing', 'compact');
    nexttile(tl); hold on; grid on; box on;
    uu = unique(V.t5.u_duty);
    fitm = zeros(numel(uu), 1);
    for k = 1:numel(uu), fitm(k) = median(V.t5.FIT_persen(V.t5.u_duty == uu(k))); end
    bar(categorical(string(uu)), fitm, 'FaceColor', P.warna.aksen);
    yline(85, '--', 'Color', P.warna.model);
    xlabel('duty'); ylabel('FIT_{x} [%]'); ylim([0 100]);
    title('T5 — FIT per duty');
    nexttile(tl); hold on; grid on; box on;
    plot(V.t5.a_ukur, V.t5.a_model, 'o', 'MarkerSize', 7, ...
        'Color', P.warna.aksen, 'MarkerFaceColor', P.warna.aksen);
    lim = [min([V.t5.a_ukur; V.t5.a_model])*1.1 max([V.t5.a_ukur; V.t5.a_model])*1.1];
    plot(lim, lim, 'k--'); xlim(lim); ylim(lim); axis square;
    xlabel('a(0) terukur [m/s^2]'); ylabel('a(0) model [m/s^2]');
    title('T5 — pemeriksaan silang a(0)');
    gbr_simpan(fig, P, 'validasi_T5');
end

% model linear: respons pole
fig = figure('Color', 'w', 'Position', [80 80 900 420]);
subplot(1, 2, 1);
plot(real(V.lin.kutub), imag(V.lin.kutub), 'x', 'MarkerSize', 12, ...
    'LineWidth', 2, 'Color', P.warna.model);
hold on; grid on; box on; xline(0, 'k-'); yline(0, 'k-');
xlabel('Re [1/s]'); ylabel('Im [1/s]');
title('Kutub model linear (upright)');
subplot(1, 2, 2); hold on; grid on; box on;
text(0.05, 0.8, sprintf('\\Delta = %.4e', Delta), 'Units', 'normalized');
text(0.05, 0.65, sprintf('\\lambda = %.2f rad/s', lam), 'Units', 'normalized');
text(0.05, 0.5, sprintf('ku = %.2f N/duty', pc.ku), 'Units', 'normalized');
text(0.05, 0.35, sprintf('beq = %.2f N.s/m', pc.beq), 'Units', 'normalized');
text(0.05, 0.2, sprintf('bx = %.2f N.s/m', pc.bx), 'Units', 'normalized');
text(0.05, 0.05, sprintf('Fs/ku = %.3f duty', pc.Fs/pc.ku), 'Units', 'normalized');
axis off; title('Ringkasan parameter model final');
gbr_simpan(fig, P, 'validasi_model_linear');

V.layak = V.konsist.layak && V.t4_layak && V.t5_layak;
end


% ======================================================================
function [X, Vv] = sim_run(P, d, pc)
%SIM_RUN Simulasi satu rekaman dengan model cart final.
p = struct('Mp', pc.Mp, 'ku', pc.ku, 'beq', pc.beq, 'bx', pc.bx, ...
           'Fk', pc.Fk, 'Fs', pc.Fs, 'vs', pc.vs, 'taud', pc.taud, ...
           'model', pc.model, 'stik', pc.stik);
if strcmpi(pc.model, 'M2'), p.vst = pc.vst; end
[X, Vv] = sim_cart_batch(p, d.u, d.fs, d.N);
X = X(:, 1); Vv = Vv(:, 1);
end


function s = tf(k, a, b)
%TF Teks 'ya'/'tidak' atau pilihan dua teks.
if nargin < 3
    if k, s = 'ya'; else, s = 'tidak'; end
else
    if k, s = a; else, s = b; end
end
end
