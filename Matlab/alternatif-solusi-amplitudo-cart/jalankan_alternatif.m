%JALANKAN_ALTERNATIF Simulasi alternatif solusi ayunan cart, swing-up s.d. balance.
%
%   Membandingkan pada plant yang sama dan sembilan kondisi awal yang sama:
%
%     D0        : baseline, duty PWM kontinu, feedforward (Fk/ku), EST 0
%     S1        : modulator PDM sigma-delta pada fase balance saja
%     S2        : hanya feedforward diubah memakai Fs (ffGain = Fs/Fk)
%     S3        : PDM penuh, dari kick/swing-up sampai balance
%     S1+S2     : gabungan
%     S1-ELO    : S1 dengan estimator ELO varian baku
%     S3-ELO    : S3 dengan estimator ELO varian baku
%     S3@u85    : S3 dengan UMAX 0,85 (amplitudo pulsa PDM juga 0,85)
%     S3@u85-ELO: S3 UMAX 0,85 dengan ELO
%
%   Ditambah dua sapuan:
%     - laju modulator PDM S1 (500 / 250 / 125 Hz)
%     - duty breakaway u0 = Fs/ku (ku tetap, hanya Fs diskalakan) untuk
%       baseline: menguji apakah duty breakaway kit lebih kecil daripada 0,699
%
%   Jalankan:  cd Matlab/alternatif-solusi-amplitudo-cart; jalankan_alternatif
%   Waktu: +-3 menit (MATLAB R2024b). Keluaran di hasil/.

clear; clc; close all;

A = parameter_alternatif();
if ~exist(A.folder_hasil, 'dir'), mkdir(A.folder_hasil); end
P = A.Pnom;
% pemformat angka dengan koma desimal untuk berkas .txt
koma = @(x, n) strrep(sprintf(['%.' num2str(n) 'f'], x), '.', ',');

fprintf('=== Alternatif solusi ayunan cart (swing-up s.d. balance) ===\n');
fprintf('u0 = Fs/ku = %.4f | Fk/ku = %.4f | ffGain S2 = %.4f\n', ...
    A.u0, A.uKin, P.Fs/P.Fk);
fprintf('Plant: parameter_plant.m + kondisi stik | %d kondisi awal | %.0f s\n\n', ...
    A.nIC, A.Tmax);

% =======================================================================
% (1) SEMUA SOLUSI x SEMUA KONDISI AWAL
% =======================================================================
nS = numel(A.solusi);
Mall = cell(nS, A.nIC);
Rall = cell(nS, A.nIC);
for s = 1:nS
    tic;
    fprintf('[%d/%d] %-12s ', s, nS, A.solusi(s).nama);
    for ic = 1:A.nIC
        Rall{s, ic} = sim_kaskade_alt(A.solusi(s), A, ic);
        Mall{s, ic} = metrik_alt(Rall{s, ic}, A);
        fprintf('%s', char('a' + (Rall{s,ic}.ok == false)));
    end
    fprintf(' (%.0f s)\n', toc);
end
fprintf('  pola huruf: a = berhasil, b = gagal\n');

% =======================================================================
% (2) SAPUAN LAJU PDM
% =======================================================================
nR = numel(A.sapuanRate);
RateM = cell(nR, A.nIC);
for s = 1:nR
    for ic = 1:A.nIC
        R = sim_kaskade_alt(A.sapuanRate(s), A, ic);
        RateM{s, ic} = metrik_alt(R, A);
    end
end

% =======================================================================
% (3) SAPUAN DUTY BREAKAWAY (plant baseline, ku tetap)
% =======================================================================
nU = numel(A.u0Sapuan);
U0M = cell(nU, A.nIC);
Puji = cell(nU, 1);
for k = 1:nU
    Puji{k} = plant_u0(A.Pplant, A.u0Sapuan(k));
    for ic = 1:A.nIC
        R = sim_kaskade_alt(A.solusi(1), A, ic, Puji{k});
        U0M{k, ic} = metrik_alt(R, A);
    end
end

% =======================================================================
% (4) AGREGASI
% =======================================================================
Agg = cell(nS, 1);
for s = 1:nS, Agg{s} = agregat([Mall{s, :}]); end
AggR = cell(nR, 1);
for s = 1:nR, AggR{s} = agregat([RateM{s, :}]); end
AggU = cell(nU, 1);
for k = 1:nU, AggU{k} = agregat([U0M{k, :}]); end

% Sebab kegagalan per solusi (kosong bila semua berhasil)
Sebab = repmat({''}, nS, 1);
for s = 1:nS
    if Agg{s}.ok == Agg{s}.n, continue; end
    rs = cell(A.nIC, 1);
    for ic2 = 1:A.nIC
        if Rall{s, ic2}.ok, continue; end
        a = Rall{s, ic2}.alasan;
        if isempty(a), a = 'tidak mencapai handover'; end
        rs{ic2} = a;
    end
    rs = rs(~cellfun(@isempty, rs));
    [uu, ~, jj] = unique(rs);
    bagian = cell(numel(uu), 1);
    for k = 1:numel(uu)
        bagian{k} = sprintf('%s (%d run)', uu{k}, sum(jj == k));
    end
    Sebab{s} = strjoin(bagian, ', ');
end

fprintf('\n%-12s %3s %5s %7s %7s %8s %7s %7s %7s\n', 'solusi', 'est', 'ok', ...
    'tHand', 'maxX', 'p2p', 'T', 'uRms', 'uCmd');
for s = 1:nS
    g = Agg{s};
    fprintf('%-12s %3d %2d/%2d %7.2f %7.1f %8.1f %7.2f %7.2f %7.2f\n', ...
        A.solusi(s).nama, A.solusi(s).est, g.ok, g.n, g.tHand, g.maxX, g.p2p, ...
        g.T, g.uRms, g.uCmdRms);
    if ~isempty(Sebab{s})
        fprintf('    gagal: %s\n', Sebab{s});
    end
end

fprintf('\n%-10s %6s %5s %7s %8s %7s\n', 'u0', 'Fs[N]', 'ok', 'tHand', 'p2p', 'T');
for k = 1:nU
    g = AggU{k};
    fprintf('%-10.2f %6.3f %2d/%2d %7.2f %8.1f %7.2f\n', A.u0Sapuan(k), ...
        Puji{k}.Fs, g.ok, g.n, g.tHand, g.p2p, g.T);
end

% u0 yang setara dengan amplitudo data log (bila datanya ada)
uCocok = NaN;
uKet = 'tidak dihitung';
if isfinite(A.p2pLogMedian)
    pp = cellfun(@(g) g.p2p, AggU);
    okp = isfinite(pp);
    if sum(okp) >= 2
        if A.p2pLogMedian >= max(pp(okp))
            uKet = sprintf('lebih besar dari u0 maksimum sapuan (%s)', ...
                koma(max(A.u0Sapuan(okp)), 2));
        elseif A.p2pLogMedian <= min(pp(okp))
            uKet = sprintf('lebih kecil dari u0 minimum sapuan (%s)', ...
                koma(min(A.u0Sapuan(okp)), 2));
        else
            uCocok = interp1(pp(okp), A.u0Sapuan(okp), A.p2pLogMedian, 'linear');
            uKet = sprintf('%s duty (interpolasi)', koma(uCocok, 2));
        end
    end
    fprintf('  p2p median data log = %.1f mm -> u0 setara %s\n', ...
        A.p2pLogMedian, uKet);
end

% =======================================================================
% (5) GAMBAR
% =======================================================================
fh = @(n) fullfile(A.folder_hasil, n);
ic  = 3;                                   % phi0 = 0 deg: kasus paling lambat
pilih = [1 2 4 6 7 10];                    % D0 S1 S3 S1-ELO S3-ELO S1@u85
nP = numel(pilih);

fig = figure('Visible', 'off', 'Position', [0 0 1150 1000]);
for q = 1:nP
    s = pilih(q);  R = Rall{s, ic};
    if isnan(R.tHand), continue; end
    i0 = find(R.t >= R.tHand, 1, 'first');
    subplot(nP, 2, 2*q-1);
    plot(R.t, 1000*R.xm, 'k'); grid on; ylabel('x [mm]'); ylim([-110 110]);
    title(sprintf('%s  (p2p balance %.1f mm)', A.solusi(s).nama, Agg{s}.p2p), ...
        'Interpreter', 'none');
    subplot(nP, 2, 2*q);
    plot(R.t(i0:end), R.u(i0:end), 'b'); hold on;
    plot(R.t(i0:end), R.uCmd(i0:end), 'r', 'LineWidth', 0.6);
    yline(A.u0, 'k--'); yline(-A.u0, 'k--');
    grid on; ylabel('duty'); ylim([-1.15 1.15]);
    legend('u diterapkan', 'u diminta', 'Location', 'best');
end
xlabel('t [s]');
print(fig, fh('fig1_deret_waktu.png'), '-dpng', '-r100'); close(fig);

fig = figure('Visible', 'off', 'Position', [0 0 950 430]);
y = cellfun(@(g) g.p2p, Agg);  lo = y;  hi = y;
for s = 1:nS, lo(s) = Agg{s}.p2pMin; hi(s) = Agg{s}.p2pMax; end
bar(y); hold on;
errorbar(1:nS, y, y - lo, hi - y, 'k', 'LineStyle', 'none');
set(gca, 'XTick', 1:nS, 'XTickLabel', {A.solusi.nama}, 'XTickLabelRotation', 20);
ylabel('p2p cart fase balance [mm]'); grid on;
title('Amplitudo ayunan cart fase balance (median, min-maks 9 kondisi awal)');
print(fig, fh('fig2_amplitudo.png'), '-dpng', '-r110'); close(fig);

fig = figure('Visible', 'off', 'Position', [0 0 760 430]);
yu = cellfun(@(g) g.p2p, AggU);
plot(A.u0Sapuan, yu, 'o-', 'LineWidth', 1.4); hold on;
yline(A.u0, 'k--'); hold on;
xlabel('duty breakaway u_0 = F_s/k_u (k_u tetap)'); grid on;
ylabel('p2p cart fase balance [mm]');
title('Baseline: pengaruh duty breakaway terhadap amplitudo ayunan');
print(fig, fh('fig3_sapuan_u0.png'), '-dpng', '-r110'); close(fig);

fig = figure('Visible', 'off', 'Position', [0 0 700 420]);
yr = cellfun(@(g) g.p2p, AggR);
bar(yr); set(gca, 'XTick', 1:nR, 'XTickLabel', {A.sapuanRate.nama});
ylabel('p2p cart fase balance [mm]'); grid on;
title('S1: pengaruh laju modulator PDM');
print(fig, fh('fig4_sapuan_rate.png'), '-dpng', '-r110'); close(fig);

% =======================================================================
% (6) RINGKASAN TEKS, CSV, JSON
% =======================================================================
fid = fopen(fh('ringkasan_alternatif.txt'), 'w');

fprintf(fid, '=================================================================\n');
fprintf(fid, ' ALTERNATIF SOLUSI AYUNAN CART BESAR DI FASE BALANCE\n');
fprintf(fid, '=================================================================\n');
fprintf(fid, ' Waktu   : %s\n', char(datetime('now', 'Format', 'yyyy-MM-dd HH:mm:ss')));
fprintf(fid, ' Plant   : Matlab/parameter_plant.m + kondisi stik (PLANT_MAJU)\n');
fprintf(fid, ' Kontroler: Matlab/swingup/cermin_firmware.m (salinan swingup_core.cpp\n');
fprintf(fid, '            + hook modulator PDM di langkah (4b), lihat catatan [7])\n');
fprintf(fid, ' Estimator: beda hingga (EST 0) dan ELO baku (%s)\n', A.namaElo);
fprintf(fid, ' Kasus   : %d kondisi awal x %.0f s, swing-up -> handover -> balance\n', ...
    A.nIC, A.Tmax);
fprintf(fid, ' u0 nominal = Fs/ku = %s duty | Fk/ku = %s duty\n\n', ...
    koma(A.u0,4), koma(A.uKin,4));

fprintf(fid, '[1] DEFINISI SOLUSI\n');
fprintf(fid, '  D0    : duty PWM kontinu (sekarang), EST 0.\n');
fprintf(fid, '  S1    : PDM sigma-delta pada fase balance saja, |u| = 1 tiap sampel,\n');
fprintf(fid, '          rata-rata lokal = u_cmd.\n');
fprintf(fid, '  S2    : hanya feedforward diubah: (Fs/ku) tanh, ffGain = Fs/Fk = %s.\n', ...
    koma(P.Fs/P.Fk, 4));
fprintf(fid, '  S3    : PDM penuh, dari kick dan swing-up sampai balance.\n');
fprintf(fid, '  S1+S2 : PDM balance + feedforward Fs/ku.\n');
fprintf(fid, '  S1-ELO, S3-ELO : S1 / S3 dengan estimator ELO baku (EST 1).\n');
fprintf(fid, '  S3@u85, S3@u85-ELO : S3 dengan UMAX 0,85; amplitudo pulsa PDM ikut\n');
fprintf(fid, '          0,85 sehingga puncak duty dan puncak arus turun. PDM masih\n');
fprintf(fid, '          bekerja selama 0,85 > u0 = %s.\n\n', koma(A.u0,3));

fprintf(fid, '[2] RINGKASAN PER SOLUSI (median atas kondisi awal yang berhasil)\n');
fprintf(fid, '  %-12s %3s %9s %5s %7s %7s %8s %8s %7s %7s %7s %8s %7s\n', ...
    'solusi', 'est', 'uMax/amp', 'ok', 'tHand', 'maxX', 'p2p', 'T', 'uRms', ...
    'uCmd', 'uAtas%', 'matiLP%', 'phiMax');
for s = 1:nS
    g = Agg{s};
    fprintf(fid, '  %-12s %3d %9s %2d/%2d %7s %7s %8s %8s %7s %7s %7s %8s %7s\n', ...
        A.solusi(s).nama, A.solusi(s).est, ...
        sprintf('%s/%s', koma(A.solusi(s).uMax,2), koma(A.solusi(s).pdmAmp,2)), ...
        g.ok, g.n, koma(g.tHand,2), koma(g.maxX,1), koma(g.p2p,1), koma(g.T,2), ...
        koma(g.uRms,2), koma(g.uCmdRms,2), koma(100*g.uAtas,0), ...
        koma(100*g.deadLP,0), koma(g.phiMax,2));
end
fprintf(fid, '  ok = handover + tidak jatuh + |x| <= XLIM; tHand [s]; maxX [mm];\n');
fprintf(fid, '  uMax/amp = saturasi perintah / amplitudo pulsa PDM (PDM hanya\n');
fprintf(fid, '  aktif pada mode yang dipilih solusi, lihat [1]).\n');
fprintf(fid, '  p2p, T = jangkauan dan periode ayunan cart pada jendela balance\n');
fprintf(fid, '  (%s s setelah handover); uRms = RMS duty DITERAPKAN; uCmd = RMS\n', koma(A.Tbuang,1));
fprintf(fid, '  duty DIMINTA (ukuran usaha kendali yang sebanding antar solusi);\n');
fprintf(fid, '  uAtas%% = bagian waktu |u| instan >= u0 (PDM selalu 100%%);\n');
fprintf(fid, '  matiLP%% = bagian waktu |u rata-rata 210 ms| < u0; phiMax [deg].\n');
if any(~cellfun(@isempty, Sebab))
    fprintf(fid, '  Sebab kegagalan:\n');
    for s = 1:nS
        if ~isempty(Sebab{s})
            fprintf(fid, '    %-12s %s\n', A.solusi(s).nama, Sebab{s});
        end
    end
end
fprintf(fid, '\n');

fprintf(fid, '[3] SAPUAN DUTY BREAKAWAY (baseline D0, ku TIDAK diubah)\n');
fprintf(fid, '  %-6s %8s %5s %7s %8s %7s %8s\n', 'u0', 'Fs [N]', 'ok', 'tHand', ...
    'p2p', 'T', 'matiLP%');
for k = 1:nU
    g = AggU{k};
    fprintf(fid, '  %-6s %8s %2d/%2d %7s %8s %7s %8s\n', koma(A.u0Sapuan(k),2), ...
        koma(Puji{k}.Fs,3), g.ok, g.n, koma(g.tHand,2), koma(g.p2p,1), ...
        koma(g.T,2), koma(100*g.deadLP,0));
end
if isfinite(A.p2pLogMedian)
    fprintf(fid, '  p2p data log (rekaman beda hingga, n = %d): median %s mm,\n', ...
        A.p2pLogN, koma(A.p2pLogMedian,1));
    fprintf(fid, '  jangkauan %s - %s mm. Sumber:\n', ...
        koma(A.p2pLogMin,1), koma(A.p2pLogMax,1));
    fprintf(fid, '  analisis-amplitudo-cart-balance/hasil/analisis_amplitudo.json.\n');
    fprintf(fid, '  u0 yang menghasilkan amplitudo median itu di simulasi: %s.\n', uKet);
end
fprintf(fid, '  Catatan: perubahan Fs di sini HANYA untuk uji sensitivitas ini.\n');
fprintf(fid, '  Matlab/parameter_plant.m tidak diubah (Fs tetap 3,967 N).\n');
k70 = find(abs(A.u0Sapuan - 0.70) < 1e-9, 1);
if isempty(k70), k70 = 1; end
fprintf(fid, '  Titik u0 = 0,70 pada sapuan memakai Fs = 0,70*ku = %s N, sedikit\n', ...
    koma(Puji{k70}.Fs, 4));
fprintf(fid, '  di atas nominal %s N, sehingga p2p-nya (%s mm) berbeda tipis dari\n', ...
    koma(A.Pnom.Fs, 3), koma(AggU{k70}.p2p, 1));
fprintf(fid, '  D0 (%s mm): ayunan ini memang berada di sekitar ambang.\n\n', ...
    koma(Agg{1}.p2p, 1));

fprintf(fid, '[4] RINCIAN PER KONDISI AWAL\n');
fprintf(fid, '  %-12s %-2s %-34s %6s %7s %7s %8s\n', 'solusi', 'ic', 'kondisi awal', ...
    'tHand', 'maxX', 'p2p', 'T');
for s = 1:nS
    for ic2 = 1:A.nIC
        m = Mall{s, ic2};
        fprintf(fid, '  %-12s %-2d %-34s %6s %7s %7s %8s\n', A.solusi(s).nama, ic2, ...
            A.namaIC{ic2}, koma(m.tHand,2), koma(m.maxX,1), koma(m.p2p,1), koma(m.T,2));
    end
end
fprintf(fid, '\n');

fprintf(fid, '[5] SAPUAN LAJU PDM (S1)\n');
fprintf(fid, '  %-12s %5s %8s %8s %7s\n', 'varian', 'ok', 'p2p', 'T', 'uRms');
for s = 1:nR
    g = AggR{s};
    fprintf(fid, '  %-12s %2d/%2d %8s %8s %7s\n', A.sapuanRate(s).nama, g.ok, g.n, ...
        koma(g.p2p,1), koma(g.T,2), koma(g.uRms,2));
end
fprintf(fid, '  Rate tinggi lebih baik: pada rate rendah tiap pulsa terlalu panjang,\n');
fprintf(fid, '  ripple kecepatan cart besar, estimator membacanya lalu LQR mengoreksi.\n\n');

fprintf(fid, '[6] TEMUAN\n');
for s = 1:nS
    g = Agg{s};
    fprintf(fid, '  %-12s p2p %s mm (%sx D0)  T %s s  uCmd %s  ok %d/%d\n', ...
        A.solusi(s).nama, koma(g.p2p,1), koma(Agg{1}.p2p/max(g.p2p, eps),1), ...
        koma(g.T,2), koma(g.uCmdRms,2), g.ok, g.n);
end
fprintf(fid, '\n');

fprintf(fid, '[7] CATATAN IMPLEMENTASI\n');
fprintf(fid, '  Modulator dipasang di CERMIN_FIRMWARE langkah (4b), yaitu SESUDAH\n');
fprintf(fid, '  saturasi dan SEBELUM langkah (6) observer serta (6b) penyimpanan\n');
fprintf(fid, '  uPrev1/uPrev2. Dengan begitu estimator beda hingga DAN observer ELO\n');
fprintf(fid, '  sama-sama memakai duty yang benar-benar diterapkan. Hook itu tidak ada\n');
fprintf(fid, '  di swingup_core.cpp; di firmware asli modulator harus diletakkan di\n');
fprintf(fid, '  tempat yang sama, sebelum langkah (6).\n\n');

fprintf(fid, '[8] BATASAN\n');
fprintf(fid, '  1. Plant memakai parameter nominal + kondisi stik; amplitudo mutlaknya\n');
fprintf(fid, '     lebih kecil daripada data (lihat [3] untuk arah koreksinya).\n');
fprintf(fid, '  2. Kondisi stik PLANT_MAJU memutuskan pada duty sesaat, sedangkan\n');
fprintf(fid, '     breakaway kit nyata juga bergantung riwayat gaya; model ini lebih\n');
fprintf(fid, '     permisif terhadap PDM.\n');
fprintf(fid, '  3. Belum diverifikasi di perangkat. Pemanasan motor, arus puncak suplai,\n');
fprintf(fid, '     dan kebisingan PDM harus diukur sebelum dipakai lama.\n');
fprintf(fid, '=================================================================\n');
fclose(fid);

% --- CSV ----------------------------------------------------------------
fid = fopen(fh('metrik_per_ic.csv'), 'w');
fprintf(fid, 'solusi,ic,nama_ic,ok,tHand_s,maxX_mm,p2p_mm,T_s,phiMax_deg,uRms,uCmdRms,uAtas,deadLP,diam\n');
for s = 1:nS
    for ic2 = 1:A.nIC
        m = Mall{s, ic2};
        fprintf(fid, '%s,%d,"%s",%d,%.4f,%.2f,%.2f,%.4f,%.3f,%.4f,%.4f,%.4f,%.4f,%.4f\n', ...
            A.solusi(s).nama, ic2, A.namaIC{ic2}, m.ok, m.tHand, m.maxX, m.p2p, ...
            m.T, m.phiMax, m.uRms, m.uCmdRms, m.uAtas, m.deadLP, m.diam);
    end
end
fclose(fid);

fid = fopen(fh('sapuan_u0.csv'), 'w');
fprintf(fid, 'u0,Fs_N,ok,n,p2p_mm,p2p_min,p2p_max,T_s,tHand_s,maxX_mm\n');
for k = 1:nU
    g = AggU{k};
    fprintf(fid, '%.4f,%.6f,%d,%d,%.2f,%.2f,%.2f,%.4f,%.4f,%.2f\n', ...
        A.u0Sapuan(k), Puji{k}.Fs, g.ok, g.n, g.p2p, g.p2pMin, g.p2pMax, ...
        g.T, g.tHand, g.maxX);
end
fclose(fid);

% --- JSON ---------------------------------------------------------------
FsU = cellfun(@(p) p.Fs, Puji);
H = struct();
H.waktu = char(datetime('now', 'Format', 'yyyy-MM-dd HH:mm:ss'));
H.u0 = A.u0;  H.uKin = A.uKin;  H.ffGainS2 = P.Fs/P.Fk;
H.solusi = struct('nama', {A.solusi.nama}, 'label', {A.solusi.label}, ...
    'est', num2cell([A.solusi.est]), 'uMax', num2cell([A.solusi.uMax]), ...
    'ffGain', num2cell([A.solusi.ffGain]), 'pdm', num2cell([A.solusi.pdm]), ...
    'ringkas', Agg(:).');
H.sapuan_rate = struct('nama', {A.sapuanRate.nama}, 'ringkas', AggR(:).');
H.sapuan_u0 = struct('u0', num2cell(A.u0Sapuan(:).'), ...
    'Fs', num2cell(FsU(:).'), 'ringkas', AggU(:).');
H.u0_setara_data = uCocok;
H.per_ic = [Mall{:}];
fid = fopen(fh('solusi_alternatif.json'), 'w');
fprintf(fid, '%s', jsonencode(H, 'PrettyPrint', true));
fclose(fid);

fprintf('\nSelesai. Ringkasan: %s\n', fh('ringkasan_alternatif.txt'));


% ======================================================================
function G = agregat(M)
%AGREGAT Ringkas satu set metrik (struct array) atas beberapa kondisi awal.
G = struct('n', numel(M), 'ok', sum([M.ok]), 'tHand', NaN, 'maxX', NaN, ...
           'p2p', NaN, 'p2pMin', NaN, 'p2pMax', NaN, 'T', NaN, ...
           'uRms', NaN, 'uCmdRms', NaN, 'uAtas', NaN, 'deadLP', NaN, ...
           'phiMax', NaN);
if G.ok == 0, return; end
iok = find([M.ok]);
G.tHand = median([M(iok).tHand]);
G.maxX  = max([M.maxX]);
i2 = iok(isfinite([M(iok).p2p]));
if isempty(i2), return; end
G.p2p = median([M(i2).p2p]);
G.p2pMin = min([M(i2).p2p]);
G.p2pMax = max([M(i2).p2p]);
if any(isfinite([M(i2).T])), G.T = median([M(i2).T], 'omitnan'); end
G.uRms    = median([M(i2).uRms]);
G.uCmdRms = median([M(i2).uCmdRms]);
G.uAtas   = median([M(i2).uAtas]);
G.deadLP  = median([M(i2).deadLP]);
G.phiMax  = median([M(i2).phiMax]);
end
