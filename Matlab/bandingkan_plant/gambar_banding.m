function gambar_banding(V, LOG, TRC, iRef, Tr, Tk, Tl, outDir, Ts, nsub, tdec)
%GAMBAR_BANDING Empat gambar pembanding plant vs log percobaan.
%
%   1. replay duty terekam: x(t) dan energi ternormalisasi E/E*
%   2. kaskade tertutup: phi (0-10 s), x, energi, duty
%   3. ringkasan metrik kaskade (batang) + garis acuan log
%   4. zoom fase balance: x(t) dan duty 4 s setelah handover
%
%   Energi dihitung dengan cara yang sama untuk semua kurva (termasuk log),
%   yaitu dari phi tersampel dengan turunan berfilter, memakai Jp dan mgl
%   nominal. Jadi perbandingan tidak bergantung pada estimator.

if ~exist(outDir, 'dir'), mkdir(outDir); end
Pnom = parameter_plant();
nP = numel(V);
lg = cell(1, nP);
for i = 1:nP, lg{i} = strrep(V(i).label, '\_', '_'); end
dtLog = LOG(1).dt;

% ======================================================================
% 1. Replay
% ======================================================================
for jr = 1:numel(iRef)
    if isnan(iRef(jr)), continue; end
    L = LOG(iRef(jr));
    f = figure('Color', 'w', 'Position', [80 80 1000 700]);
    tl = tiledlayout(f, 2, 1, 'Padding', 'compact', 'TileSpacing', 'compact');

    nexttile(tl); hold on; grid on; box on;
    plot(L.t, 1e3*L.xm, '.', 'Color', [0.40 0.40 0.40], 'MarkerSize', 5);
    for vi = 1:nP
        R = replay_duty(V(vi).P, L.t, L.u, L.z0, Ts, nsub, tdec);
        plot(R.t, 1e3*R.x, '-', 'Color', warna(vi), 'LineWidth', 1.2);
    end
    ylabel('x [mm]');
    xl = [-1 22];
    plot(xl, [137 137], 'k:', 'HandleVisibility', 'off');
    plot(xl, [-137 -137], 'k:', 'HandleVisibility', 'off');
    xlim(xl);
    legend([{'log percobaan'}, lg], 'Location', 'northwest', 'FontSize', 7);
    title(sprintf('Replay duty terekam — %s (loop terbuka)', strrep(L.nama, '_', '\_')));

    nexttile(tl); hold on; grid on; box on;
    plot(L.t, energi(L.phim, dtLog, Pnom), '.', 'Color', [0.40 0.40 0.40], ...
        'MarkerSize', 5);
    for vi = 1:nP
        R = replay_duty(V(vi).P, L.t, L.u, L.z0, Ts, nsub, tdec);
        plot(R.t, energi(R.phi, dtLog, Pnom), '-', 'Color', warna(vi), 'LineWidth', 1.2);
    end
    yline(1, 'k--', 'E^*');
    ylim([0 2.5]); ylabel('E_p / E^*'); xlabel('t [s]');
    title('Energi pendulum ternormalisasi');
    print(f, '-dpng', '-r140', fullfile(outDir, sprintf('fig1_replay_%s.png', L.kit)));
    close(f);
end

% ======================================================================
% 2. Kaskade tertutup
% ======================================================================
for jr = 1:numel(iRef)
    if isnan(iRef(jr)), continue; end
    L = LOG(iRef(jr));
    f = figure('Color', 'w', 'Position', [60 60 1050 820]);
    tl = tiledlayout(f, 4, 1, 'Padding', 'compact', 'TileSpacing', 'compact');
    tmax = L.t(end);

    % (a) sudut
    nexttile(tl); hold on; grid on; box on;
    plot(L.t, wrap_pi(L.phim)*180/pi, '.', 'Color', [0.40 0.40 0.40], 'MarkerSize', 5);
    for vi = 1:nP
        S = TRC{vi, jr};
        if isempty(S), continue; end
        plot(S.t, S.phim*180/pi, '-', 'Color', warna(vi), 'LineWidth', 1.1);
    end
    ylabel('\phi [deg]'); ylim([-200 200]); xlim([0 6]);
    title('Sudut pendulum, 0-6 s (0 = tegak; \pm180 = menggantung)');

    % (b) posisi
    nexttile(tl); hold on; grid on; box on;
    plot(L.t, 1e3*L.xm, '.', 'Color', [0.40 0.40 0.40], 'MarkerSize', 5);
    for vi = 1:nP
        S = TRC{vi, jr};
        if isempty(S), continue; end
        plot(S.t, 1e3*S.xm, '-', 'Color', warna(vi), 'LineWidth', 1.1);
    end
    ylabel('x [mm]'); xlim([0 tmax]);
    xl = [0 tmax];
    plot(xl, [100 100], 'k:', 'HandleVisibility', 'off');
    plot(xl, [-100 -100], 'k:', 'HandleVisibility', 'off');

    % (c) energi
    nexttile(tl); hold on; grid on; box on;
    plot(L.t, energi(L.phim, dtLog, Pnom), '.', 'Color', [0.40 0.40 0.40], 'MarkerSize', 5);
    for vi = 1:nP
        S = TRC{vi, jr};
        if isempty(S), continue; end
        plot(S.t, energi(S.phim, dtLog, Pnom), '-', 'Color', warna(vi), 'LineWidth', 1.1);
    end
    yline(1, 'k--', 'E^*'); ylim([0 2.5]); ylabel('E_p / E^*'); xlim([0 tmax]);

    % (d) duty
    nexttile(tl); hold on; grid on; box on;
    hh = plot(L.t, L.u, '.', 'Color', [0.40 0.40 0.40], 'MarkerSize', 5);
    nn = {'log percobaan'};
    for vi = 1:nP
        S = TRC{vi, jr};
        if isempty(S), continue; end
        hh(end+1) = plot(S.t, S.u, '-', 'Color', warna(vi), 'LineWidth', 0.9); %#ok<AGROW>
        nn{end+1} = lg{vi}; %#ok<AGROW>
    end
    ylabel('u [duty]'); xlabel('t [s]'); ylim([-1.05 1.05]); xlim([0 6]);
    legend(hh, nn, 'Orientation', 'horizontal', ...
        'Location', 'southoutside', 'FontSize', 7);

    title(tl, sprintf(['Kaskade: plant + kontroler firmware + estimator beda hingga' ...
        ' — %s'], strrep(L.nama, '_', '\_')));
    print(f, '-dpng', '-r140', fullfile(outDir, sprintf('fig2_kaskade_%s.png', L.kit)));
    close(f);
end

% ======================================================================
% 3. Ringkasan metrik
% ======================================================================
f = figure('Color', 'w', 'Position', [60 60 1100 640]);
tl = tiledlayout(f, 2, 2, 'Padding', 'compact', 'TileSpacing', 'compact');
med = {'tHand', 'Waktu handover [s]'; 'maxX', 'max|x| [mm]'; ...
       'oscAmp', 'Amplitudo osilasi 1-3 s [mm]'; 'tSettle', 'Waktu settle [s]'};
for p = 1:4
    nexttile(tl); hold on; grid on; box on;
    y = nan(numel(V), 2);
    for vi = 1:numel(V)
        for kk = 1:2
            m = Tk.kit == string(['kit' num2str(kk+1)]) & ...
                Tk.varian == string(V(vi).nama);
            if ~any(m), continue; end
            switch med{p, 1}
                case 'tHand',  y(vi, kk) = Tk.tHand(m);
                case 'maxX',   y(vi, kk) = 1e3*Tk.maxX(m);
                case 'oscAmp', y(vi, kk) = 1e3*Tk.oscAmp(m);
                otherwise,     y(vi, kk) = Tk.tSettle(m);
            end
        end
    end
    b = bar(y, 'grouped');
    b(1).FaceColor = [0.20 0.45 0.70]; b(2).FaceColor = [0.85 0.55 0.15];
    set(gca, 'XTick', 1:numel(V), 'XTickLabel', {V.nama});
    ylabel(med{p, 2});
    if p == 1
        legend(b, {'log kit2', 'log kit3'}, 'Location', 'northwest');
        title('Metrik kaskade (garis putus-putus = acuan log)');
    end
    for kk = 1:2
        switch med{p, 1}
            case 'tHand',  ref = Tl.tHand(kk);
            case 'maxX',   ref = 1e3*Tl.maxX(kk);
            case 'oscAmp', ref = 1e3*Tl.oscAmp(kk);
            otherwise,     ref = Tl.tSettle(kk);
        end
        if isfinite(ref)
            if kk == 1, cw = [0.20 0.45 0.70]; else, cw = [0.85 0.55 0.15]; end
            xl = xlim(gca);
            plot(xl, [ref ref], ':', 'Color', cw, 'LineWidth', 1.6, ...
                'HandleVisibility', 'off');
            xlim(xl);
        end
    end
end
title(tl, 'Ringkasan metrik kaskade: plant vs log percobaan');
print(f, '-dpng', '-r140', fullfile(outDir, 'fig3_metrik.png'));
close(f);

% ======================================================================
% 4. Zoom fase balance (4 s setelah handover): sumber osilasi handover
% ======================================================================
for jr = 1:numel(iRef)
    if isnan(iRef(jr)), continue; end
    L = LOG(iRef(jr));
    i3 = find(L.mode == 3, 1);
    if isempty(i3), continue; end
    t0 = L.t(i3);

    f = figure('Color', 'w', 'Position', [70 70 1000 640]);
    tl = tiledlayout(f, 2, 1, 'Padding', 'compact', 'TileSpacing', 'compact');

    nexttile(tl); hold on; grid on; box on;
    m = L.t >= t0 & L.t <= t0 + 4;
    hh = plot(L.t(m) - t0, 1e3*L.xm(m), '.-', 'Color', [0.40 0.40 0.40], ...
        'MarkerSize', 10);
    nn = {'log percobaan'};
    for vi = 1:nP
        S = TRC{vi, jr};
        if isempty(S), continue; end
        k3 = find(S.mode == 3, 1);
        if isempty(k3), continue; end
        mm = S.t >= S.t(k3) & S.t <= S.t(k3) + 4;
        hh(end+1) = plot(S.t(mm) - S.t(k3), 1e3*S.xm(mm), '-', ...
            'Color', warna(vi), 'LineWidth', 1.4); %#ok<AGROW>
        nn{end+1} = lg{vi}; %#ok<AGROW>
    end
    ylabel('x [mm]'); xlim([0 4]); grid on;
    legend(hh, nn, 'Location', 'northeast', 'FontSize', 7);
    title('Posisi cart 4 s setelah handover');

    nexttile(tl); hold on; grid on; box on;
    plot(L.t(m) - t0, L.u(m), '.-', 'Color', [0.40 0.40 0.40], 'MarkerSize', 10);
    for vi = 1:nP
        S = TRC{vi, jr};
        if isempty(S), continue; end
        k3 = find(S.mode == 3, 1);
        if isempty(k3), continue; end
        mm = S.t >= S.t(k3) & S.t <= S.t(k3) + 4;
        plot(S.t(mm) - S.t(k3), S.u(mm), '-', 'Color', warna(vi), 'LineWidth', 1.0);
    end
    xlabel('t - t_{handover} [s]'); ylabel('u [duty]'); xlim([0 4]);
    ylim([-1.05 1.05]); yline(0, 'k-');

    title(tl, sprintf('Fase balance — %s', strrep(L.nama, '_', '\_')));
    print(f, '-dpng', '-r140', fullfile(outDir, sprintf('fig4_balance_%s.png', L.kit)));
    close(f);
end

fprintf('  [gambar] fig1..fig4\n');
end


% ======================================================================
function c = warna(i)
%WARNA Palet tetap per varian plant.
P = [0.00 0.00 0.00;      % old
     0.00 0.45 0.74;      % oldS
     0.85 0.33 0.10;      % baru2
     0.47 0.67 0.19];     % baru3
c = P(mod(i-1, size(P,1)) + 1, :);
end


% ======================================================================
function e = energi(phi, dt, P)
%ENERGI Energi pendulum ternormalisasi dari phi tersampel.
%   E/E* = [0,5 Jp phidot^2 + mgl (cos phi + 1)] / (2 mgl)
%   phidot dari turunan berfilter (tidak memakai state estimator), supaya
%   log dan simulasi dihitung dengan cara yang sama.
phi = unwrap(phi(:));
w = gradient(movmean(phi, 5), dt);
e = (0.5*P.Jp*w.^2 + P.mgl*(cos(phi) + 1)) / (2*P.mgl);
end
