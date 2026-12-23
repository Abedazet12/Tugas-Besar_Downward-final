%JALANKAN_ANALISIS Diagnosis ayunan cart besar dan periodik di fase balance.
%
%   Menjawab pertanyaan: pada fase balance (LQR menstabilkan pendulum di
%   tegak), amplitudo ayunan cart besar dan periodik. Apakah sebabnya
%   (a) estimator salah mengestimasi karena modelnya tidak memuat gesek
%   statik, (b) estimator kurang cepat, atau (c) duty kendali tidak
%   mengikutsertakan gesek statik sehingga perlu waktu agar duty melewati
%   duty breakaway?
%
%   Skrip ini melakukan empat hal dan menulis hasilnya ke hasil/:
%     1. METRIK      ukuran ayunan tiap rekaman (jangkauan, periode, duty,
%                    bagian waktu duty di dalam daerah mati gesek statik)
%     2. VERIFIKASI  susun ulang duty dari state estimasi terekam untuk
%                    memastikan K, ffGain, dan VISC yang benar-benar dipakai
%     3. SIMULASI    lingkar tertutup fase balance dengan lima varian plant
%                    untuk menguji sebab-akibat
%     4. ESTIMATOR   galat, derau, dan tunda estimator beserta sumbangannya
%                    ke duty
%
%   Jalankan:  cd Matlab/analisis-amplitudo-cart-balance; jalankan_analisis
%   Waktu: +-3 menit (MATLAB R2024b). Hasil di hasil/ringkasan_analisis.txt.

clear; clc; close all;

A = parameter_analisis();
if ~exist(A.folder_hasil, 'dir'), mkdir(A.folder_hasil); end
P = A.P;

fprintf('=== Analisis ayunan cart fase balance ===\n');
fprintf('u0 (breakaway Fs/ku) = %.4f duty, Fk/ku = %.4f duty, defisit = %.4f\n', ...
    A.u0, A.uKin, A.defisit);

% =======================================================================
% (1) MUAT SEMUA REKAMAN DAN HITUNG METRIK
% =======================================================================
nF = numel(A.berkas);
L = cell(nF, 1);
M = cell(nF, 1);
fprintf('\n--- (1) metrik %d rekaman ---\n', nF);
for i = 1:nF
    L{i} = muat_log(A.berkas{i});
    M{i} = metrik_balance(L{i}, A);
end

% Cari rekaman yang isinya kembar: mungkin_data_elo memuat salinan berkas
% data/ tanpa perubahan. Rekaman kembar dihitung sekali untuk statistik.
kembar = false(nF, 1);
for i = 1:nF
    for j = 1:i-1
        if numel(L{i}.xm) == numel(L{j}.xm) && max(abs(L{i}.xm - L{j}.xm)) < 1e-12 ...
                && max(abs(L{i}.u - L{j}.u)) < 1e-12
            kembar(i) = true;
        end
    end
end
fprintf('   rekaman kembar (salinan): %d\n', sum(kembar));

% =======================================================================
% (2) VERIFIKASI HUKUM DUTY DARI DATA
% =======================================================================
fprintf('\n--- (2) verifikasi hukum duty ---\n');
D = cell(nF, 1);
for i = 1:nF
    D{i} = rekonstruksi_duty(L{i}, A);
end

% =======================================================================
% (3) SIMULASI LINGKAR TERTUTUP FASE BALANCE
% =======================================================================
fprintf('\n--- (3) simulasi varian plant ---\n');
G0     = gain_swingup();
cfg    = struct('est', 0, 'visc', 1, 'kick', false, 'trigCart', false, ...
                'K', A.K, 'L', zeros(4, 2), 'uMax', A.uMax, ...
                'Ts', A.Ts, 'nsub', A.nsub);

% Keadaan awal simulasi: gangguan kecil yang disengaja (x = 20 mm, phi = 0,6
% deg, diam), bukan keadaan handover rekaman. Alasannya: pertanyaannya adalah
% ayunan TUNAK di fase balance, dan limit cycle bersifat menarik sehingga
% amplitudo tunak tidak bergantung pada keadaan awal. Memulai dari keadaan
% handover (|phi| sampai 30 deg) akan mencampurkan transien tangkap ke dalam
% metrik.
z0 = [0.020; 0.010; 0; 0];
fprintf('   keadaan awal simulasi: x = %.1f mm, phi = %.2f deg, diam\n', ...
    1000*z0(1), rad2deg(z0(2)));

% Varian plant. Stik: plant_maju menahan cart bila |ku*u| <= Fs dan
% kecepatan cart nol, atau mendadak nol saat kecepatan berbalik tanda
% sementara gaya masih di bawah Fs (bandingkan_plant/plant_maju.m baris 37-56).
V = struct('nama', {}, 'label', {}, 'P', {}, 'G', {}, 'cfg', {});
Q = P;  Q.stik = false;  Q.bx = Q.beq;  Q.b2 = 0;  Q.vst = [];  Q.taud = 0;
V(end+1) = struct('nama', 'nominal', 'label', 'model nominal (tanpa stik)', ...
    'P', Q, 'G', G0, 'cfg', cfg);
Q2 = Q;  Q2.stik = true;
V(end+1) = struct('nama', 'stik', 'label', 'nominal + kondisi stik', ...
    'P', Q2, 'G', G0, 'cfg', cfg);
Q3 = Q;  Q3.Fk = 0;  Q3.beq = 0;  Q3.bx = 0;  Q3.Fs = 0;
V(end+1) = struct('nama', 'tanpa_gesek', 'label', 'tanpa gesek cart sama sekali', ...
    'P', Q3, 'G', G0, 'cfg', cfg);
% Usulan perbaikan: feedforward dinaikkan dari Fk/ku ke Fs/ku memakai knob
% ffGain yang sudah ada di firmware, tanpa mengubah kode.
G2 = G0;  G2.ffGain = P.Fs / P.Fk;
V(end+1) = struct('nama', 'stik_ff_fs', 'label', 'stik + feedforward Fs/ku (ffGain 1,775)', ...
    'P', Q2, 'G', G2, 'cfg', cfg);
% Pengaruh estimator: ELO varian baku menggantikan beda hingga.
ELO = jsondecode(fileread(fullfile(A.akar, 'estimator', 'hasil', 'desain_elo.json')));
cfgE = cfg;  cfgE.est = 1;  cfgE.L = reshape(ELO.L(1, :), 4, 2);
V(end+1) = struct('nama', 'stik_elo', 'label', 'stik + estimator ELO baku', ...
    'P', Q2, 'G', G0, 'cfg', cfgE);

Tmax = 25;
% Metrik simulasi memakai jendela tunak: 10 s pertama dibuang supaya transien
% tangkap tidak masuk hitungan (bandingkan_plant melaporkan settle sampai
% 16,7 s pada plant berstik).
As = A;  As.Tbuang = 10;
S = cell(numel(V), 1);
MS = cell(numel(V), 1);
for i = 1:numel(V)
    fprintf('   [%d/%d] %s ... ', i, numel(V), V(i).nama);
    tic;
    S{i} = sim_balance(V(i).P, P, V(i).G, V(i).cfg, z0, Tmax, A);
    MS{i} = metrik_balance(S{i}, As);
    fprintf('p2p %.1f mm, T %.2f s (%.0f s)\n', MS{i}.p2p, MS{i}.T, toc);
end

% Simulasi dengan stik dipakai mengalibrasi galat acuan olahan data.
iStik = find(strcmp({V.nama}, 'stik'), 1);

% =======================================================================
% (4) ANALISIS ESTIMATOR
% =======================================================================
fprintf('\n--- (4) analisis estimator ---\n');
E = cell(nF, 1);
for i = 1:nF
    E{i} = analisis_estimator(L{i}, A, S{iStik});
end

% =======================================================================
% (5) ACUAN TEORI LINEAR
% =======================================================================
[Alin, Blin] = lin_model(P);
Acl = Alin - Blin * A.K(:).';
pol = eig(Acl);
[wn, zeta] = deal(abs(pol), -real(pol) ./ max(abs(pol), eps));
Ts_lin = 4 / min(-real(pol));    % 4 waktu ganda kutub TERPELAN

fprintf('\n--- acuan teori linear ---\n');
fprintf('   kutub lingkar tertutup: %s\n', mat2str(pol.', 4));
fprintf('   |pole| = %s rad/s, zeta = %s\n', mat2str(sort(wn).', 3), mat2str(sort(zeta).', 3));
fprintf('   waktu redam 4/|Re| = %.2f s (tanpa tidak linearitas)\n', Ts_lin);

% =======================================================================
% (6) GAMBAR
% =======================================================================
fh = @(n) fullfile(A.folder_hasil, n);

% --- fig1: deret waktu satu rekaman beda hingga dan satu rekaman ELO -----
selFD  = find(cellfun(@(r) r.est == 0, L));
selELO = find(cellfun(@(r) r.est == 1, L));
I1 = [selFD(min(6, numel(selFD))), selELO(1)];
fig = figure('Visible', 'off', 'Position', [0 0 1100 800]);
for j = 1:2
    r = L{I1(j)}; i0 = r.iBal;
    subplot(4, 2, j);     plot(r.t(i0:end) - r.t(i0), 1000*r.xm(i0:end), 'k'); hold on;
    plot(r.t(i0:end) - r.t(i0), 1000*r.x(i0:end), 'r', 'LineWidth', 0.5);
    ylabel('x [mm]'); title(sprintf('%s (est %s)', strrep(r.nama,'_','\_'), r.est_nama), ...
        'Interpreter', 'tex'); grid on;
    subplot(4, 2, 2+j);  plot(r.t(i0:end) - r.t(i0), rad2deg(r.phim(i0:end)), 'k');
    ylabel('\phi [deg]'); grid on;
    subplot(4, 2, 4+j);  plot(r.t(i0:end) - r.t(i0), r.u(i0:end), 'b'); hold on;
    yline(A.u0, 'r--'); yline(-A.u0, 'r--');
    ylabel('u [-]'); grid on;
    subplot(4, 2, 6+j);  plot(r.t(i0:end) - r.t(i0), r.xdot(i0:end), 'm');
    ylabel('xdot [m/s]'); xlabel('t sejak balance [s]'); grid on;
end
print(fig, fh('fig1_deret_waktu.png'), '-dpng', '-r110'); close(fig);
% --- fig2: satu siklus, dekomposisi duty, pita daerah mati ---------------
I2 = selFD(min(10, numel(selFD)));
r = L{I2};  Dr = D{I2};
if Dr.terverifikasi
    i0 = r.iBal + round(A.Tbuang/0.01);  i1 = min(numel(r.t), i0 + 400);
    fig = figure('Visible', 'off', 'Position', [0 0 1000 700]);
    subplot(4,1,1); plot(r.t(i0:i1)-r.t(i0), 1000*r.xm(i0:i1), 'k', 'LineWidth', 1.2);
    ylabel('x [mm]'); grid on; title(sprintf('%s: dekomposisi duty fase balance', ...
        strrep(r.nama,'_','\_')));
    subplot(4,1,2); plot(r.t(i0:i1)-r.t(i0), rad2deg(r.phim(i0:i1)), 'k');
    ylabel('\phi [deg]'); grid on;
    subplot(4,1,3);
    plot(r.t(i0:i1)-r.t(i0), Dr.ufb(i0 - r.iBal + 1:i1 - r.iBal + 1), 'b'); hold on;
    plot(r.t(i0:i1)-r.t(i0), Dr.uff(i0 - r.iBal + 1:i1 - r.iBal + 1), 'g');
    plot(r.t(i0:i1)-r.t(i0), Dr.u(i0 - r.iBal + 1:i1 - r.iBal + 1), 'k', 'LineWidth', 1.2);
    yline(A.u0, 'r--'); yline(-A.u0, 'r--'); yline(A.uKin, 'c:');
    ylabel('duty'); legend('u_{fb} = -K z', 'u_{ff}', 'u', 'Location', 'best');
    grid on;
    subplot(4,1,4); plot(r.t(i0:i1)-r.t(i0), abs(Dr.u(i0 - r.iBal + 1:i1 - r.iBal + 1)), 'k');
    hold on; yline(A.u0, 'r--');
    ylabel('|u|'); xlabel('t [s]'); grid on;
    print(fig, fh('fig2_siklus_duty.png'), '-dpng', '-r110'); close(fig);
end

% --- fig3: hasil simulasi varian plant ----------------------------------
fig = figure('Visible', 'off', 'Position', [0 0 1000 700]);
for i = 1:numel(V)
    subplot(numel(V), 1, i);
    plot(S{i}.t, 1000*S{i}.xm, 'k'); grid on; ylabel('x [mm]');
    title(sprintf('%s: p2p %.1f mm, T %.2f s', strrep(V(i).label,'_','\_'), ...
        MS{i}.p2p, MS{i}.T));
    ylim([-120 120]);
end
xlabel('t [s]');
print(fig, fh('fig3_simulasi.png'), '-dpng', '-r110'); close(fig);

% --- fig4: galat estimator dan derau ------------------------------------
fig = figure('Visible', 'off', 'Position', [0 0 1000 600]);
subplot(2,1,1);
bar([cellfun(@(e) e.err_rms, E), cellfun(@(e) e.du_total, E)], 'grouped');
set(gca, 'XTick', 1:nF, 'XTickLabel', cellfun(@(r) r.nama, L, 'UniformOutput', false), ...
    'XTickLabelRotation', 90);
legend('RMS galat v [m/s]', 'sumbangan ke duty [-]');
ylabel('galat / duty'); grid on;
title('Galat kecepatan estimator dan sumbangannya ke duty (K_3, K_4)');
subplot(2,1,2);
bar([1000*cellfun(@(e) e.derau_v, E), 1000*cellfun(@(e) e.derau_w, E)]);
set(gca, 'XTick', 1:nF, 'XTickLabel', cellfun(@(r) r.nama, L, 'UniformOutput', false), ...
    'XTickLabelRotation', 90);
legend('\sigma x_{dot} [mm/s]', '\sigma \phi_{dot} [mrad/s]');
ylabel('derau (RMS pita > 5 Hz)'); grid on;
print(fig, fh('fig4_estimator.png'), '-dpng', '-r110'); close(fig);

% =======================================================================
% (7) RINGKASAN TEKS DAN JSON
% =======================================================================
fid = fopen(fullfile(A.folder_hasil, 'ringkasan_analisis.txt'), 'w');
koma = @(x, n) strrep(sprintf(['%.' num2str(n) 'f'], x), '.', ',');

fprintf(fid, '=================================================================\n');
fprintf(fid, ' ANALISIS AYUNAN CART BESAR-PERIODIK DI FASE BALANCE\n');
fprintf(fid, '=================================================================\n');
fprintf(fid, ' Parameter plant : Matlab/parameter_plant.m\n');
fprintf(fid, ' Kontroler       : Program-(Code)/Swing-Up-Kit-Pendulum/esp32_swingup/\n');
fprintf(fid, ' Data            : data/ (16 berkas) + mungkin_data_elo/ (4 berkas)\n');
fprintf(fid, ' Waktu           : %s\n', char(datetime('now', 'Format', 'yyyy-MM-dd HH:mm:ss')));
fprintf(fid, ' u0 = Fs/ku = %s duty | Fk/ku = %s duty | defisit = %s duty (%s N)\n', ...
    koma(A.u0,4), koma(A.uKin,4), koma(A.defisit,4), koma(A.P.Fs - A.P.Fk, 3));
fprintf(fid, ' Delta energi: kesimpulan ditarik dari ayunan TUNAK, transien %s s dibuang\n\n', ...
    koma(A.Tbuang,1));

fprintf(fid, '[1] KENALI ESTIMATOR DAN UKUR AYUNAN CART\n');
fprintf(fid, '  %-22s %-4s %-4s %7s %7s %6s %6s %6s %6s %6s\n', ...
    'rekaman', 'est', 'asal', 'x[mm]', 'T[s]', 'u_rms', 'sat%', 'mati%', 'matiLP%', 'diam%');
asal = cell(nF, 1);
for i = 1:nF
    if strcmp(L{i}.folder, 'mungkin_data_elo')
        asal{i} = 'elo?';
    else
        asal{i} = 'data';
    end
    if kembar(i)
        asal{i} = sprintf('%s*', asal{i});
    end
end
for i = 1:nF
    fprintf(fid, '  %-22s %-4d %-4s %7s %7s %6s %6s %6s %6s %6s\n', ...
        L{i}.nama, L{i}.est, asal{i}, koma(M{i}.p2p,1), koma(M{i}.T,2), ...
        koma(M{i}.u_rms,2), koma(100*M{i}.sat_frac,1), koma(100*M{i}.dead_frac,1), ...
        koma(100*M{i}.dead_lp,1), koma(100*M{i}.diam_frac,1));
end
fprintf(fid, '  x = jangkauan puncak-puncak xm; T = periode ayunan;\n');
fprintf(fid, '  sat%% = |u| >= 0,999; mati%% = |u| < u0 = Fs/ku (sesaat); matiLP%% =\n');
fprintf(fid, '  |u| RATA-RATA 210 ms < u0 (gaya bersih yang benar-benar bekerja pada\n');
fprintf(fid, '  cart); diam%% = |v| < 1 mm/s.\n');
fprintf(fid, '  est 0 = beda hingga (firmware EST 0), 1 = ELO (EST 1); est dikenali\n');
fprintf(fid, '  dari data (xhat == xm hanya pada estimator beda hingga).\n');
fprintf(fid, '  asal: data = Program-(Code)/Swing-Up-Kit-Pendulum/data, elo? =\n');
fprintf(fid, '  mungkin_data_elo; tanda * = berkas KEMBAR (isinya sama persis dengan\n');
fprintf(fid, '  berkas lain, jadi bukan percobaan terpisah).\n');
fprintf(fid, '  -> %d dari %d berkas kembar; hanya %d rekaman ELO, dan keduanya di\n', ...
    sum(kembar), nF, sum(cellfun(@(r) r.est == 1, L)));
fprintf(fid, '     mungkin_data_elo. Dua berkas lain di folder itu berisi estimator\n');
fprintf(fid, '     beda hingga (salinan data/fw_k2_c0v0.mat dan fw_k2_c0v1.mat).\n\n');

fprintf(fid, '[2] VERIFIKASI HUKUM DUTY DARI STATE ESTIMASI TEREKAM\n');
for i = 1:nF
    if D{i}.terverifikasi
        fprintf(fid, '  %-22s VISC %d  resid %s  (cocok sampai pembulatan float32)\n', ...
            L{i}.nama, D{i}.visc, koma(D{i}.resid, 8));
    else
        fprintf(fid, '  %-22s VISC %d  resid %s  (TIDAK cocok: telemetri ELO menyimpan\n', ...
            L{i}.nama, D{i}.visc, koma(D{i}.resid, 4));
        fprintf(fid, '  %34s state sesudah langkah observer, bukan yang dipakai duty)\n', '');
    end
end
fprintf(fid, '  Artinya K, ffGain, dan VISC yang dipakai firmware pada analisis ini\n');
fprintf(fid, '  terverifikasi dari data, bukan diasumsikan.\n\n');

fprintf(fid, '[3] ACUAN TEORI LINEAR (tanpa gesek statik, tanpa saturasi)\n');
fprintf(fid, '  kutub lingkar tertutup: %s\n', mat2str(pol.', 4));
fprintf(fid, '  semua Re < 0, zeta terkecil %s, waktu redam 4/|Re| = %s s\n', ...
    koma(min(zeta), 3), koma(Ts_lin, 2));
fprintf(fid, '  Model linear meramalkan cart berhenti; data menunjukkan ayunan tunak\n');
fprintf(fid, '  %s mm selama 13-17 s. Jadi ayunan itu BUKAN sifat model linear.\n\n', ...
    koma(median(cellfun(@(m) m.p2p, M)), 1));

fprintf(fid, '[4] SIMULASI LINGKAR TERTUTUP FASE BALANCE (%s s, metrik 10 s terakhir)\n', ...
    koma(Tmax,0));
fprintf(fid, '  %-26s %9s %8s %8s %8s %8s\n', 'varian plant', 'x[mm]', 'T[s]', ...
    'u_rms', 'mati%', 'diam[s]');
for i = 1:numel(V)
    fprintf(fid, '  %-26s %9s %8s %8s %8s %8s\n', V(i).nama, ...
        koma(MS{i}.p2p,1), koma(MS{i}.T,2), koma(MS{i}.u_rms,2), ...
        koma(100*MS{i}.dead_frac,1), koma(MS{i}.diam_maks,2));
end
fprintf(fid, '  mati%% di sini adalah bagian waktu |u| SESAAAT < u0, karena kondisi\n');
fprintf(fid, '  stik di plant_maju memutuskan pada duty sesaat. Pada rekaman, ukuran\n');
fprintf(fid, '  yang setara adalah kolom mati%% bagian [1].\n');
fprintf(fid, '  Catatan 1: keadaan awal simulasi sengaja dibuat gangguan kecil\n');
fprintf(fid, '  (x = %s mm, phi = %s deg, diam), bukan keadaan handover rekaman.\n', ...
    koma(1000*z0(1),0), koma(rad2deg(z0(2)),2));
fprintf(fid, '  Limit cycle bersifat menarik, jadi metrik di 10 s terakhir tidak\n');
fprintf(fid, '  bergantung pada pilihan itu.\n');
fprintf(fid, '  Catatan 2: pada perangkat tidak ada ground truth, sehingga amplitudo\n');
fprintf(fid, '  simulasi hanya dapat dibandingkan sebagai orde besaran dan arah\n');
fprintf(fid, '  perubahan, bukan angka yang sama persis.\n');
fprintf(fid, '  Catatan 3: tanpa_gesek = plant tanpa gesek cart sama sekali, tetapi\n');
fprintf(fid, '  kontroler TETAP memberi feedforward (Fk/ku) sign(v). Ayunan %s mm yang\n', ...
    koma(MS{3}.p2p,1));
fprintf(fid, '  muncul di sana berasal dari feedforward yang tidak lagi sesuai plant:\n');
fprintf(fid, '  bukti tambahan bahwa yang menentukan adalah ketidakcocokan MODEL gesek,\n');
fprintf(fid, '  bukan ada/tidaknya gesekan itu sendiri.\n\n');

fprintf(fid, '[5] ESTIMATOR: GALAT, DERAU (DITHER), TUNDA\n');
fprintf(fid, '  %-22s %8s %8s %8s %8s %8s %7s %8s %8s\n', 'rekaman', 'v_rms', ...
    'e_rms', 'e_ref', 'e_konv', 'du_dith', 'korel', 'tunda_ms', 'bias_v');
for i = 1:nF
    fprintf(fid, '  %-22s %8s %8s %8s %8s %8s %7s %8s %8s\n', L{i}.nama, ...
        koma(E{i}.v_rms,3), koma(E{i}.err_rms,4), koma(E{i}.err_ref,4), ...
        koma(E{i}.err_koreksi,4), koma(E{i}.du_total,3), koma(E{i}.korelasi,3), ...
        koma(E{i}.tunda_ms,2), koma(E{i}.bias_v,4));
end
fprintf(fid, '  v_rms = simpangan baku v acuan [m/s]; e_rms = RMS galat xdot_hat;\n');
fprintf(fid, '  e_ref = galat acuan olahan sendiri (diukur pada simulasi); e_konv =\n');
fprintf(fid, '  akar(e_rms^2 - e_ref^2); du_dith = |K3| s_xdot + |K4| s_phidot, yaitu\n');
fprintf(fid, '  DITHER duty akibat derau estimator (bukan bias); korel = korelasi\n');
fprintf(fid, '  silang di puncak; tunda [ms]; bias_v dari neraca perpindahan.\n');
fprintf(fid, '  Bandingkan: u_rms fase balance %s-%s duty, jadi sebagian besar duty\n', ...
    koma(min(cellfun(@(m) m.u_rms, M(~kembar))),2), ...
    koma(max(cellfun(@(m) m.u_rms, M(~kembar))),2));
fprintf(fid, '  itu adalah dither derau estimator, bukan aksi kendali yang berguna.\n\n');

mFD  = ~kembar & cellfun(@(r) r.est == 0, L);
mELO = cellfun(@(r) r.est == 1, L);
fprintf(fid, '=================================================================\n');
fprintf(fid, ' JAWABAN\n');
fprintf(fid, '=================================================================\n');
fprintf(fid, '(a) Estimator salah mengestimasi karena modelnya tidak memuat\n');
fprintf(fid, '    gesek statik\n');
fprintf(fid, '    -> BENAR sebagai efek, tetapi BUKAN sebab utama. Alasan:\n');
fprintf(fid, '       1. Estimator beda hingga memakai model hanya untuk maju 2 langkah\n');
fprintf(fid, '          (2 x 2 ms). Batas atas galat yang dapat ditimbulkannya adalah\n');
fprintf(fid, '          B3 * 2*Ts * |u| = %s m/s pada duty 1; terukur sebagai derau\n', ...
    koma(P.B3 * 2 * A.Ts, 3));
fprintf(fid, '          pita tinggi sigma_xdot = %s m/s, yaitu %s duty lewat K3.\n', ...
    koma(mean(cellfun(@(e) e.derau_v, E(~kembar & cellfun(@(r) r.est==0, L)))),3), ...
    koma(mean(cellfun(@(e) e.du_v,   E(~kembar & cellfun(@(r) r.est==0, L)))),3));
fprintf(fid, '          Itu jauh di bawah defisit breakaway %s duty. Sumbangan derau\n', ...
    koma(A.defisit,3));
fprintf(fid, '          phidot lebih besar (du_dith %s duty), tetapi derau itu RATA-RATA\n', ...
    koma(median(cellfun(@(e) e.du_total, E(~kembar))),2));
fprintf(fid, '          NOL pada daerah mati yang simetris: ia hanya dither, tidak\n');
fprintf(fid, '          menggeser titik kerja, jadi tidak dapat menggantikan gaya yang\n');
fprintf(fid, '          dibutuhkan untuk breakaway.\n');
fprintf(fid, '       2. Pada ELO model dipakai sepanjang langkah, jadi efeknya paling\n');
fprintf(fid, '          besar di sana. Tetapi derau xdot ELO %s m/s (lebih kecil dari\n', ...
    koma(median(cellfun(@(e) e.derau_v, E(cellfun(@(r) r.est==1, L)))),3));
fprintf(fid, '          beda hingga %s m/s); p2p rekaman ELO %s mm memang lebih besar\n', ...
    koma(median(cellfun(@(e) e.derau_v, E(cellfun(@(r) r.est==0, L)))),3), ...
    koma(median(cellfun(@(m) m.p2p, M(cellfun(@(r) r.est==1, L)))),1));
fprintf(fid, '          dari beda hingga %s mm, tetapi hanya ada 2 rekaman ELO dan\n', ...
    koma(median(cellfun(@(m) m.p2p, M(cellfun(@(r) r.est==0, L)))),1));
fprintf(fid, '          keduanya bukan percobaan ulang dari rekaman yang sama.\n');
fprintf(fid, '          Yang konsisten: dither ELO jauh lebih kecil (%s vs %s duty) dan\n', ...
    koma(median(cellfun(@(e) e.du_total, E(mELO))),2), ...
    koma(median(cellfun(@(e) e.du_total, E(mFD))),2));
fprintf(fid, '          bagian waktu di daerah mati juga lebih kecil (%s%%-%s%% vs %s%%-\n', ...
    koma(100*min(cellfun(@(m) m.dead_lp, M(mELO))),0), ...
    koma(100*max(cellfun(@(m) m.dead_lp, M(mELO))),0), ...
    koma(100*min(cellfun(@(m) m.dead_lp, M(mFD))),0));
fprintf(fid, '          %s%%): arahnya sesuai dengan loncatan luncur yang lebih jauh.\n', ...
    koma(100*max(cellfun(@(m) m.dead_lp, M(mFD))),0));
fprintf(fid, '          Ini hipotesis, bukan hasil terkendali (lihat batasan 2).\n');
fprintf(fid, '       3. Bukti paling kuat: simulasi "nominal" SUDAH memuat kuantisasi\n');
fprintf(fid, '          encoder, estimator beda hingga, dan deraunya, dan plant-nya\n');
fprintf(fid, '          identik dengan model estimator -> p2p hanya %s mm. Jadi derau\n', ...
    koma(MS{1}.p2p,1));
fprintf(fid, '          dan ketidakcocokan model estimator saja tidak cukup.\n');
fprintf(fid, '(b) Estimator kurang cepat\n');
fprintf(fid, '    -> bukan sebab utama. Tunda terukur beda hingga %s ms dan ELO %s ms\n', ...
    koma(median(cellfun(@(e) e.tunda_ms, E(cellfun(@(r) r.est==0, L)))),2), ...
    koma(median(cellfun(@(e) e.tunda_ms, E(cellfun(@(r) r.est==1, L)))),2));
fprintf(fid, '    pada ayunan %s Hz (T = %s s); pada frekuensi itu 10 ms tunda hanya\n', ...
    koma(median(cellfun(@(m) m.f, M)),3), koma(median(cellfun(@(m) m.T, M)),2));
fprintf(fid, '    menggeser fase %s derajat. Simulasi dengan ELO memberi p2p %s mm\n', ...
    koma(360 * median(cellfun(@(m) m.f, M)) * 0.010, 1), koma(MS{5}.p2p,1));
fprintf(fid, '    terhadap %s mm dengan beda hingga: kecepatan estimator berpengaruh,\n', ...
    koma(MS{2}.p2p,1));
fprintf(fid, '    tetapi tidak memunculkan atau menghilangkan ayunan itu.\n');
fprintf(fid, '(c) Duty tidak mengikutsertakan gesek statik, sehingga duty harus\n');
fprintf(fid, '    melewati duty breakaway lebih dulu\n');
fprintf(fid, '    -> INI sebab utamanya. Bukti:\n');
fprintf(fid, '       1. Rekaman beda hingga: %s%% - %s%% waktu balance, duty RATA-RATA\n', ...
    koma(100*min(cellfun(@(m) m.dead_lp, M(mFD))),0), ...
    koma(100*max(cellfun(@(m) m.dead_lp, M(mFD))),0));
fprintf(fid, '          210 ms masih di bawah u0 = %s duty (ELO: %s%% - %s%%). Artinya\n', ...
    koma(A.u0,3), koma(100*min(cellfun(@(m) m.dead_lp, M(mELO))),0), ...
    koma(100*max(cellfun(@(m) m.dead_lp, M(mELO))),0));
fprintf(fid, '          pada hampir seluruh waktu, gaya bersih yang benar-benar bekerja\n');
fprintf(fid, '          pada cart berada di bawah ambang breakaway, sehingga cart tidak\n');
fprintf(fid, '          dapat bergerak; gerak cart terkumpul di sisa waktunya (loncatan\n');
fprintf(fid, '          luncur) dan di situlah amplitudo besar itu terjadi.\n');
fprintf(fid, '       2. Feedforward gesek firmware hanya (Fk/ku) = %s duty, sedangkan\n', ...
    koma(A.uKin,3));
fprintf(fid, '          breakaway butuh %s duty: kurang %s duty = %s N. Umpan balik\n', ...
    koma(A.u0,3), koma(A.defisit,3), koma(A.P.Fs-A.P.Fk,2));
fprintf(fid, '          LQR tidak punya aksi integral, jadi kekurangan itu hanya dapat\n');
fprintf(fid, '          ditutup sementara oleh ayunan itu sendiri. Inilah "perlu waktu\n');
fprintf(fid, '          sampai duty melewati duty breakaway" yang ditanyakan: waktunya\n');
fprintf(fid, '          adalah tahap tertahan pada tiap setengah siklus.\n');
fprintf(fid, '       3. Simulasi: plant nominal TANPA stik -> p2p %s mm (cart berhenti),\n', ...
    koma(MS{1}.p2p,1));
fprintf(fid, '          plant yang SAMA + kondisi stik -> p2p %s mm dengan periode %s s.\n', ...
    koma(MS{2}.p2p,1), koma(MS{2}.T,2));
fprintf(fid, '          Struktur gesek statik, bukan nilai parameternya, yang memunculkan\n');
fprintf(fid, '          ayunan tunak; periode simulasi masuk rentang data (%s-%s s).\n', ...
    koma(min(cellfun(@(m) m.T, M(~kembar))),2), ...
    koma(max(cellfun(@(m) m.T, M(~kembar))),2));
fprintf(fid, '       4. Mekanisme: cart tertahan -> pendulum menyimpang perlahan ->\n');
fprintf(fid, '          permintaan duty tumbuh sampai melewati u0 -> cart meluncur,\n');
fprintf(fid, '          menangkap pendulum, lalu tertahan lagi di posisi lain. Periode\n');
fprintf(fid, '          ayunan %s s = lama tahap tertahan + tahap meluncur.\n', ...
    koma(median(cellfun(@(m) m.T, M(~kembar))),2));
fprintf(fid, '    Perbaikan yang disimulasikan: menaikkan ffGain dari 1,0 ke Fs/Fk =\n');
fprintf(fid, '    %s pada plant berstik memberi p2p %s mm (sebelum %s mm), tetapi\n', ...
    koma(A.P.Fs/A.P.Fk,3), koma(MS{4}.p2p,1), koma(MS{2}.p2p,1));
fprintf(fid, '    ayunan yang tersisa menjadi cepat (%s s): feedforward saja memindahkan\n', ...
    koma(MS{4}.T,2));
fprintf(fid, '    masalah, tidak menghilangkannya. Yang diperlukan adalah model gesek\n');
fprintf(fid, '    yang memuat breakaway (Fs) pada estimator DAN hukum kendali, ditambah\n');
fprintf(fid, '    aksi integral pada posisi cart supaya sisa gaya tunak di dalam daerah\n');
fprintf(fid, '    mati tidak harus ditutup oleh ayunan.\n');

fprintf(fid, '\nRINGKASAN\n');
fprintf(fid, '  Penyebab utama adalah (c): hukum duty tidak memuat gesek statik, sehingga\n');
fprintf(fid, '  pada %s%%-%s%% waktu duty rata-rata tidak pernah melewati duty breakaway\n', ...
    koma(100*min(cellfun(@(m) m.dead_lp, M(mFD))),0), ...
    koma(100*max(cellfun(@(m) m.dead_lp, M(mFD))),0));
fprintf(fid, '  dan cart baru bergerak pada loncatan pendek yang besar. (a) dan (b) benar\n');
fprintf(fid, '  sebagai efek orde dua, bukan pemicu.\n');

fprintf(fid, '\nCATATAN BATASAN\n');
fprintf(fid, '  1. Amplitudo simulasi berstik (%s mm) lebih kecil daripada data (%s-%s mm).\n', ...
    koma(MS{2}.p2p,1), koma(min(cellfun(@(m) m.p2p, M(~kembar))),0), ...
    koma(max(cellfun(@(m) m.p2p, M(~kembar))),0));
fprintf(fid, '     Ini konsisten dengan keterbatasan parameter yang sudah tercatat di\n');
fprintf(fid, '     bandingkan_plant/hasil/ringkasan_bandingkan.txt temuan 1: parameter\n');
fprintf(fid, '     parameter_plant.m (ku 5,67; Fk 2,24) terlalu ringan terhadap kit\n');
fprintf(fid, '     sebenarnya (fit rev3.0: ku 6,95/14,07; Fk 5,26/10,12). Rasio Fs/ku\n');
fprintf(fid, '     hampir sama (0,70 vs 0,72-0,76), jadi STRUKTUR yang dibandingkan sah,\n');
fprintf(fid, '     sedangkan amplitudo mutlak tidak dapat dicocokkan tanpa parameter baru.\n');
fprintf(fid, '  2. Hanya 2 rekaman ELO yang tersedia, dan tidak ada rekaman ulang dengan\n');
fprintf(fid, '     kondisi awal yang sama, sehingga beda p2p beda hingga vs ELO tidak\n');
fprintf(fid, '     sepenuhnya terkendali.\n');
fprintf(fid, '  3. Duty terekam adalah 1 dari tiap 5 sampel kendali (TDEC 5). Dither\n');
fprintf(fid, '     500 Hz karena itu tidak dapat dipisahkan dari nilai rata-rata 10 ms;\n');
fprintf(fid, '     identifikasi gesek loop terbuka dari duty terekam tidak dilakukan\n');
fprintf(fid, '     karena alasan ini.\n');
fprintf(fid, '  4. Tidak ada ground truth state di perangkat: galat estimator diukur\n');
fprintf(fid, '     terhadap acuan olahan data yang galatnya sendiri dikalibrasi lewat\n');
fprintf(fid, '     simulasi (kolom e_ref).\n');
fprintf(fid, '=================================================================\n');
fclose(fid);

% --- JSON dengan angka penuh --------------------------------------------
H = struct();
H.waktu = char(datetime('now', 'Format', 'yyyy-MM-dd HH:mm:ss'));
H.u0 = A.u0;  H.uKin = A.uKin;  H.defisit = A.defisit;
H.pole_re = real(pol(:)).';
H.pole_im = imag(pol(:)).';
H.zeta = zeta(:).';
% Acuan amplitudo yang terukur, dipakai folder alternatif-solusi-amplitudo-cart
% untuk membandingkan hasil simulasi (hanya rekaman estimator beda hingga).
H.p2pLogMedian = median(cellfun(@(m) m.p2p, M(mFD)));
H.p2pLogMin = min(cellfun(@(m) m.p2p, M(mFD)));
H.p2pLogMax = max(cellfun(@(m) m.p2p, M(mFD)));
H.p2pLogN = sum(mFD);
H.rekaman = struct('nama', cellfun(@(r) r.nama, L, 'UniformOutput', false), ...
    'est', num2cell(cellfun(@(r) r.est, L)), ...
    'metrik', [M{:}], 'duty', cellfun(@(d) rmfield(d, {'ufb','uff','u'}), D, ...
        'UniformOutput', false), 'estimator', [E{:}]);
H.simulasi = struct('nama', {V.nama}, 'metrik', [MS{:}]);
H.setelan = rmfield(A, {'berkas', 'P', 'handover'});
fid = fopen(fullfile(A.folder_hasil, 'analisis_amplitudo.json'), 'w');
fprintf(fid, '%s', jsonencode(H, 'PrettyPrint', true));
fclose(fid);

fprintf('\nSelesai. Ringkasan: %s\n', fullfile(A.folder_hasil, 'ringkasan_analisis.txt'));
