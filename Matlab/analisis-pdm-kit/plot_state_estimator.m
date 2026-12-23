%% PLOT_STATE_ESTIMATOR
% Semua state (x, phi, xdot, phidot) untuk dua log ELO, dibandingkan tiga cara:
%   (1) SENSOR   : xm, phim (pengukuran encoder; hanya posisi/sudut)
%   (2) ELO      : xhat, phihat, xdot_hat, phidot_hat dari firmware (R.x, ...)
%   (3) FD       : estimator beda hingga yang dihitung ULANG dari data encoder
%                  (posisi = pengukuran, kecepatan = turunan simetris orde-4
%                  dengan koefisien estimateFd; lihat FD_KECEPATAN)
% Masing-masing di-zoom pada empat fase: start (kick), swing-up, handover,
% balance.
%
% Keluaran: hasil/fig7_state_fw_elo_pdm.png dan fig8_state_fw_elo_pwm.png
%
% Jalankan dari folder ini: plot_state_estimator

clc; close all;

A = parameter_pdm_kit();
if ~exist(A.folder_hasil, 'dir'), mkdir(A.folder_hasil); end

% Jendela zoom per log: [t_awal t_akhir] untuk start, swing-up, handover, balance.
J1 = [0.00 0.50; 2.60 3.60; 5.40 6.20; 18.50 20.50];   % fw_elo_pdm (trig 5,82 s)
J2 = [0.00 0.50; 2.00 3.00; 3.40 4.20;  4.60  6.45];   % fw_elo_pwm (trig 3,81 s)
K  = struct('nama', {'fw_elo_pdm', 'fw_elo_pwm'}, 'jendela', {J1, J2}, ...
            'berkas', {'fig7_state_fw_elo_pdm', 'fig8_state_fw_elo_pwm'});
fase = {'start (kick)', 'swing-up', 'handover', 'balance'};
state = {'x', 'phi', 'xdot', 'phidot'};
satuan = {'x [mm]', 'phi - phi(t0) [deg]', 'xdot [mm/s]', 'phidot [rad/s]'};

warna = struct('sensor', [0.62 0.62 0.62], 'elo', [0 0.30 0.75], ...
    'fd', [0.00 0.55 0.00]);

for i = 1:numel(K)
    R  = muat_log_pdm(fullfile(A.folder_data, [K(i).nama '.mat']));
    Ts = median(diff(R.t));

    % --- besaran turunan -------------------------------------------------
    % phi menerus untuk diferensiasi, dan estimasi diikat ke phi terukur
    % (selisihnya < 1 deg) supaya tidak ada loncatan +-360.
    phm_u = unwrap(R.phim);
    ph_elo_u = phm_u + wrap_pi(R.phi - R.phim);
    ph_fd_u  = phm_u;                       % FD: posisi/sudut = pengukuran
    [vx_fd, vp_fd] = fd_kecepatan(R.xm, phm_u, Ts);

    % --- gambar ----------------------------------------------------------
    fig = figure('Visible', 'off', 'Color', 'w', 'Position', [40 30 1500 1080]);
    for r = 1:4
        for c = 1:4
            subplot(4, 4, (r-1)*4 + c);
            t0 = K(i).jendela(c, 1);
            t1 = K(i).jendela(c, 2);
            sl = R.t >= t0 & R.t <= t1;
            tt = R.t(sl);

            switch state{r}
                case 'x'
                    stairs(tt, 1e3*R.xm(sl), '-', 'Color', warna.sensor, ...
                        'LineWidth', 2.2); hold on;
                    plot(tt, 1e3*R.x(sl), '-', 'Color', warna.elo, 'LineWidth', 1.3);
                    plot(tt, 1e3*R.xm(sl), '--', 'Color', warna.fd, 'LineWidth', 1.1);
                case 'phi'
                    y0 = phm_u(find(sl, 1, 'first'));
                    stairs(tt, rad2deg(phm_u(sl)    - y0), '-', 'Color', warna.sensor, ...
                        'LineWidth', 2.2); hold on;
                    plot(tt, rad2deg(ph_elo_u(sl) - y0), '-', 'Color', warna.elo, 'LineWidth', 1.3);
                    plot(tt, rad2deg(ph_fd_u(sl)  - y0), '--', 'Color', warna.fd, 'LineWidth', 1.1);
                case 'xdot'
                    plot(tt, 1e3*R.xdot(sl), '-', 'Color', warna.elo, 'LineWidth', 1.3); hold on;
                    plot(tt, 1e3*vx_fd(sl), '--', 'Color', warna.fd, 'LineWidth', 1.1);
                case 'phidot'
                    plot(tt, R.phidot(sl), '-', 'Color', warna.elo, 'LineWidth', 1.3); hold on;
                    plot(tt, vp_fd(sl), '--', 'Color', warna.fd, 'LineWidth', 1.1);
            end
            grid on; box on;
            set(gca, 'FontSize', 7);
            if r == 1
                title(fase{c}, 'FontSize', 9);
            end
            if c == 1
                ylabel(satuan{r}, 'FontSize', 8);
            end
            if r == 4
                xlabel('t [s]', 'FontSize', 8);
            end
            if c == 1
                if r <= 2
                    lg = legend({'sensor', 'ELO', 'FD'}, 'FontSize', 6, ...
                        'Location', 'best');
                else
                    lg = legend({'ELO', 'FD'}, 'FontSize', 6, 'Location', 'best');
                end
                lg.Box = 'off';
            end
        end
    end
    sgtitle(sprintf(['%s: state sensor vs ELO vs beda hingga (FD dihitung dari ' ...
        'encoder pada laju telemetri 100 Hz); baris = state, kolom = fase'], ...
        K(i).nama), 'Interpreter', 'none', 'FontSize', 11);

    exportgraphics(fig, fullfile(A.folder_hasil, [K(i).berkas '.png']), ...
        'Resolution', 120);
    close(fig);

    % --- selisih ELO vs FD per fase --------------------------------------
    fprintf('\n=== %s: RMS(ELO - FD) per fase ===\n', R.nama);
    fprintf('  %-14s %10s %12s %12s\n', 'fase', 'x [mm]', 'xdot [mm/s]', 'phidot [rad/s]');
    for c = 1:4
        sl = R.t >= K(i).jendela(c, 1) & R.t <= K(i).jendela(c, 2);
        dx = 1e3*(R.x(sl) - R.xm(sl));
        dv = 1e3*(R.xdot(sl) - vx_fd(sl));
        dw = R.phidot(sl) - vp_fd(sl);
        fprintf('  %-14s %10.2f %12.2f %12.3f\n', fase{c}, ...
            sqrt(mean(dx.^2, 'omitnan')), sqrt(mean(dv.^2, 'omitnan')), ...
            sqrt(mean(dw.^2, 'omitnan')));
    end

    % --- ringkasan angka untuk 2 s terakhir (fase balance/paling akhir) ---
    bl = R.t > R.t(end) - 2;
    fprintf('=== %s (Ts telemetri %.0f ms) ===\n', R.nama, 1e3*Ts);
    fprintf('  sisa derau kecepatan terhadap penghalusan 90 ms (2 s terakhir):\n');
    vxf = fillmissing(vx_fd, 'linear', 'EndValues', 'nearest');
    wpf = fillmissing(vp_fd, 'linear', 'EndValues', 'nearest');
    vs0 = turunan_lokal(R.xdot, A.W, Ts);
    ws0 = turunan_lokal(R.phidot, A.W, Ts);
    vf0 = turunan_lokal(vxf, A.W, Ts);
    wf0 = turunan_lokal(wpf, A.W, Ts);
    fprintf('    xdot   : ELO %.2f mm/s   FD %.2f mm/s\n', ...
        1e3*std(R.xdot(bl) - vs0(bl)), 1e3*std(vxf(bl) - vf0(bl)));
    fprintf('    phidot : ELO %.3f rad/s  FD %.3f rad/s\n', ...
        std(R.phidot(bl) - ws0(bl)), std(wpf(bl) - wf0(bl)));
end
fprintf('\nselesai: fig7 dan fig8 di %s\n', A.folder_hasil);
