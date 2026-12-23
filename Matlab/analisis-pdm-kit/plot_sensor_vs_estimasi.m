%% PLOT_SENSOR_VS_ESTIMASI
% Plot posisi cart (x) dan sudut pendulum (phi) antara BACAAN SENSOR dan
% ESTIMASI state untuk kelima log, plus zoom supaya kuantisasi encoder dan
% selisih keduanya terlihat.
%
% Konvensi (lihat README.md bagian 6): kerangka telemetri memuat
%   xm, phim  = pengukuran encoder  ->  R.xm, R.phim
%   x,  phi   = state estimasi      ->  R.x,  R.phi
% dan untuk EST 1 pasangan itu tidak sezaman: phihat adalah estimasi satu
% langkah kendali (2 ms) di depan phim. Pada plot selisih, garis yang
% ditandai adalah selisih apa adanya di log.
%
% Keluaran: hasil/fig5_sensor_vs_estimasi.png (satu log, rinci)
%           hasil/fig6_galat_semua_log.png     (kelima log)
%
% Jalankan dari folder ini: plot_sensor_vs_estimasi

clc; close all;

A = parameter_pdm_kit();
if ~exist(A.folder_hasil, 'dir'), mkdir(A.folder_hasil); end
lsb_x = A.P.xpc;        % satu count encoder cart [m]
lsb_p = A.P.thpc;       % satu count encoder sudut [rad]

% ---------------------- muat semua log ----------------------------------
S = cell(1, numel(A.berkas));
for k = 1:numel(A.berkas)
    b = A.berkas(k);
    R = muat_log_pdm(fullfile(A.folder_data, [b.nama '.mat']));
    R.ex = R.xm - R.x;                  % galat posisi [m]
    R.ep = wrap_pi(R.phim - R.phi);     % galat sudut [rad]
    S{k} = struct('R', R, 'label', b.label);
end

% =========================================================================
% Gambar 1: satu log ELO secara rinci (fw_elo_pdm)
% =========================================================================
kD = 3;                                  % fw_elo_pdm
R  = S{kD}.R;
t  = R.t;
Ts = median(diff(t));
xm = R.xm;  xh = R.x;
phm = unwrap(R.phim);  phh = unwrap(R.phi);

% jendela zoom: 1,5 s terakhir fase balance
i1 = numel(t);
i0 = max(1, i1 - round(1.5/Ts));
tz = t(i0:i1);

% jendela detail: 0,3 s dengan JANGKAUAN POSISI TERKECIL di fase balance,
% supaya anak tangga kuantisasi (1 count = 41,7 um) benar-benar terlihat.
nw = round(0.3/Ts);
jbest = Inf;
jd0 = max(1, R.iBal + 20);
for a = max(1, R.iBal+20) : numel(t) - nw - 1
    rr = max(R.xm(a:a+nw)) - min(R.xm(a:a+nw));
    if rr < jbest
        jbest = rr;
        jd0 = a;
    end
end
jd1 = min(numel(t), jd0 + nw);
td  = t(jd0:jd1);
x0  = R.xm(jd0);
p0  = R.phim(jd0);
nx  = (R.xm(jd0:jd1) - x0)/lsb_x;   nxh = (R.x(jd0:jd1)  - x0)/lsb_x;
np  = wrap_pi(R.phim(jd0:jd1) - p0)/lsb_p;  nph = wrap_pi(R.phi(jd0:jd1) - p0)/lsb_p;

fig = figure('Visible', 'off', 'Color', 'w', 'Position', [60 40 1050 860]);

subplot(3, 2, 1);
stairs(t, 1e3*xm, '-', 'Color', [0.62 0.62 0.62], 'LineWidth', 2.2); hold on;
plot(t, 1e3*xh, '--b', 'LineWidth', 1.0);
grid on; xlabel('t [s]'); ylabel('x [mm]');
legend({'sensor (xm)', 'estimasi (xhat)'}, 'Location', 'best');
title(sprintf('%s (est=%d): posisi cart', R.nama, R.est), 'Interpreter', 'none');

subplot(3, 2, 2);
plot(t, rad2deg(phm), '-', 'Color', [0.62 0.62 0.62], 'LineWidth', 2.2); hold on;
plot(t, rad2deg(phh), '--b', 'LineWidth', 1.0);
grid on; xlabel('t [s]'); ylabel('phi [deg] (unwrap)');
legend({'sensor (phim)', 'estimasi (phihat)'}, 'Location', 'best');
title('sudut pendulum', 'Interpreter', 'none');

subplot(3, 2, 3);
stairs(tz, 1e3*xm(i0:i1), '-', 'Color', [0.62 0.62 0.62], 'LineWidth', 2.2); hold on;
plot(tz, 1e3*xh(i0:i1), '--b', 'LineWidth', 1.1);
grid on; xlabel('t [s]'); ylabel('x [mm]');
title('zoom 1,5 s: posisi cart', 'Interpreter', 'none');

subplot(3, 2, 4);
stairs(tz, 1e3*wrap_pi(R.phim(i0:i1) - R.phim(i0)), '-', ...
    'Color', [0.62 0.62 0.62], 'LineWidth', 2.2); hold on;
plot(tz, 1e3*wrap_pi(R.phi(i0:i1) - R.phim(i0)), '--b', 'LineWidth', 1.1);
grid on; xlabel('t [s]'); ylabel('phi - phi(awal) [mrad]');
title('zoom 1,5 s: sudut pendulum', 'Interpreter', 'none');

subplot(3, 2, 5);
stairs(td, nx, '-', 'Color', [0.5 0.5 0.5], 'LineWidth', 2.4); hold on;
plot(td, nxh, '--b', 'LineWidth', 1.4);
grid on; xlabel('t [s]'); ylabel('x - x(awal) [count]');
y1 = floor(min([nx; nxh]))-0.5;  y2 = ceil(max([nx; nxh]))+0.5;
ylim([y1 y2]);
paso = max(1, ceil((y2-y1)/18));
yticks(ceil(y1):paso:floor(y2));
title(sprintf('detail 0,3 s: anak tangga 1 count = %.1f um', 1e6*lsb_x), ...
    'Interpreter', 'none');

subplot(3, 2, 6);
stairs(td, np, '-', 'Color', [0.5 0.5 0.5], 'LineWidth', 2.4); hold on;
plot(td, nph, '--b', 'LineWidth', 1.4);
grid on; xlabel('t [s]'); ylabel('phi - phi(awal) [count]');
y1 = floor(min([np; nph]))-0.5;  y2 = ceil(max([np; nph]))+0.5;
ylim([y1 y2]);
paso = max(1, ceil((y2-y1)/18));
yticks(ceil(y1):paso:floor(y2));
title(sprintf('detail 0,3 s: 1 count = %.2f mrad', 1e3*lsb_p), ...
    'Interpreter', 'none');

exportgraphics(fig, fullfile(A.folder_hasil, 'fig5_sensor_vs_estimasi.png'), ...
    'Resolution', 140);
close(fig);

% =========================================================================
% Gambar 2: galat kelima log
% =========================================================================
fig = figure('Visible', 'off', 'Color', 'w', 'Position', [80 60 1100 900]);
nL = numel(S);
for k = 1:nL
    Rk = S{k}.R;
    subplot(nL, 2, 2*(k-1)+1);
    plot(Rk.t, 1e3*Rk.ex, 'Color', [0 0.35 0.75]); hold on;
    yline(1e3*lsb_x, 'k:'); yline(-1e3*lsb_x, 'k:');
    grid on; ylim(1.2*[min([1e3*Rk.ex; 1e3*lsb_x]) max([1e3*Rk.ex; 1e3*lsb_x])]);
    ylabel('x - xhat [mm]');
    title(sprintf('%s (est=%d): galat posisi', Rk.nama, Rk.est), 'Interpreter', 'none');
    if k == nL, xlabel('t [s]'); end

    subplot(nL, 2, 2*k);
    plot(Rk.t, 1e3*Rk.ep, 'Color', [0.75 0 0]); hold on;
    yline(1e3*lsb_p, 'k:'); yline(-1e3*lsb_p, 'k:');
    grid on; ylabel('phi - phihat [mrad]');
    title(sprintf('%s: galat sudut (titik-titik = +-1 count)', Rk.nama), ...
        'Interpreter', 'none');
    if k == nL, xlabel('t [s]'); end
end
exportgraphics(fig, fullfile(A.folder_hasil, 'fig6_galat_semua_log.png'), ...
    'Resolution', 140);
close(fig);

% =========================================================================
% Ringkasan angka
% =========================================================================
fprintf('=== Galat sensor - estimasi (seluruh rekaman) ===\n');
fprintf('%-16s %3s %10s %10s %10s %10s\n', 'log', 'est', ...
    'rms e_x', 'maks e_x', 'rms e_phi', 'maks e_phi');
fprintf('%-16s %3s %10s %10s %10s %10s\n', '', '', '[count]', '[count]', '[count]', '[count]');
for k = 1:nL
    Rk = S{k}.R;
    fprintf('%-16s %3.0f %10.2f %10.2f %10.2f %10.2f\n', Rk.nama, Rk.est, ...
        sqrt(mean((Rk.ex/lsb_x).^2)), max(abs(Rk.ex/lsb_x)), ...
        sqrt(mean((Rk.ep/lsb_p).^2)), max(abs(Rk.ep/lsb_p)));
end
fprintf('\n1 count: cart %.2f um, sudut %.2f mrad (%.3f deg)\n', ...
    1e6*lsb_x, 1e3*lsb_p, rad2deg(lsb_p));
fprintf('selesai: fig5 dan fig6 di %s\n', A.folder_hasil);
