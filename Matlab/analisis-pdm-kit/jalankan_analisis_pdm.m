%% JALANKAN_ANALISIS_PDM
% Bandingkan performa PDM vs PWM pada fase balance dari lima log uji kit
% 11-12-2026 di Program-(Code)/Swing-Up-Kit-Pendulum_PDM/data/.
%
% Menghasilkan (di Matlab/analisis-pdm-kit/hasil/):
%   metrik_pdm.csv              satu baris per log, semua metrik
%   analisis_pdm.json           seluruh angka untuk rujukan laporan
%   ringkasan_pdm_vs_pwm.txt    tabel siap-salin untuk laporan
%   fig1_deret_waktu.png        xm(t) tiap log, penanda awal balance
%   fig2_duty.png               duty diterapkan dan diminta (PDM vs PWM)
%   fig3_spektrum.png           spektrum xm fase mantap
%   fig4_amplitudo_berjalan.png p2p bergerak 1 s sepanjang fase balance
%
% Jalankan dari folder ini:  jalankan_analisis_pdm
% Prasyarat: Matlab/parameter_plant.m dan Matlab/bersama pada jalur (diatur
% otomatis oleh PARAMETER_PDM_KIT), MATLAB R2020a atau lebih baru
% (memakai movmax/movmin/exportgraphics/jsonencode).

clc; close all;

A = parameter_pdm_kit();
if ~exist(A.folder_hasil, 'dir')
    mkdir(A.folder_hasil);
end
nL = numel(A.berkas);
fprintf('=== ANALISIS PDM vs PWM: %d log uji kit ===\n', nL);
fprintf('data      : %s\n', A.folder_data);
fprintf('u0 = Fs/ku = %.4f, Fk/ku = %.4f, defisit = %.4f\n\n', ...
    A.u0, A.uKin, A.defisit);

% =========================================================================
% (1) Muat setiap log, lalu hitung metrik pada tiga jendela
% =========================================================================
S = cell(1, nL);
for k = 1:nL
    b = A.berkas(k);
    R = muat_log_pdm(fullfile(A.folder_data, [b.nama '.mat']));
    S{k} = struct('label', b.label, 'pasangan', b.pasangan, 'R', R, ...
        'iA', [], 'i0', [], 'i0a', [], 'i1a', []);
end

% Jendela dihitung dari laju telemetri yang BENAR-BENAR terekam (100 Hz),
% bukan dari laju kendali parameter_plant.fs (500 Hz).
fsT  = S{1}.R.fs;
nWin = round(A.Tjendela * fsT);
fprintf('telemetri %.0f Hz; jendela metrik %.0f s = %d sampel; ' , fsT, A.Tjendela, nWin);
fprintf('transien handover dibuang %.1f s\n\n', A.Tbuang);

for k = 1:nL
    R  = S{k}.R;
    i1 = numel(R.t);
    if isempty(R.iBal)
        warning('jalankan:TanpaBalance', '%s tidak pernah masuk mode balance.', R.nama);
        continue;
    end
    iA = min(i1, R.iBal + round(A.Tbuang * fsT));   % buang transien handover
    S{k}.iA  = iA;
    S{k}.i0  = max(iA, i1 - nWin + 1);              % 5 s terakhir
    S{k}.i0a = iA;                                  % 5 s pertama fase mantap
    S{k}.i1a = min(i1, iA + nWin - 1);

    S{k}.M  = metrik_pdm(R, A, iA, i1);             % seluruh fase mantap
    S{k}.Mk = metrik_pdm(R, A, S{k}.i0, i1);        % 5 s akhir
    S{k}.Ma = metrik_pdm(R, A, S{k}.i0a, S{k}.i1a); % 5 s pertama
end

% =========================================================================
% (2) Tabel: setelan tiap log (semua dari R.cfg, bukan dari nama berkas)
% =========================================================================
fprintf('--- (1) Setelan dan cakupan setiap log (dibaca dari R.cfg) ---\n');
fprintf('%-16s %4s %4s %4s %4s %6s %6s %8s %8s %8s %6s\n', ...
    'log', 'est', 'visc', 'pdm', 'trg', 'umax', 'xlim', 'xref_mm', 't_bal', 'dur', 'nSamp');
for k = 1:nL
    R = S{k}.R;
    fprintf('%-16s %4.0f %4.0f %4.0f %4.0f %6.3f %6.3f %8.1f %8.2f %8.2f %6d\n', ...
        R.nama, R.est, R.visc, R.pdm, R.trg, R.umax, R.xlim, R.xref_mm, ...
        R.t(max(1, R.iBal)) - R.t(1), R.t(end) - R.t(1), numel(R.t));
end

% =========================================================================
% (3) Tabel: metrik fase mantap, jendela 5 s terakhir
% =========================================================================
kol = {'p2p','p2p_geser_med','p2p_geser_p90','rms','maks','phi_p2p','phi_maks','fdom', ...
       'u_cmd_rms','cmd_sat','u_app_rms','app_sat','dead_cmd','dead_app', ...
       'diam_frac','diam_maks','diam_n','uMean_bias'};
jud = {'p2p','p2pMed','p2pP90','rms','maks','phiP2P','phiMax','fdom', ...
       'uCmd','cmdSat','uApp','appSat','deadC','deadA','diam','diamMx','nDiam','uMbias'};
unt = {'mm','mm','mm','mm','mm','deg','deg','Hz','-','%','-','%','%','%','%','s','#','-'};
fmt = {'%7.1f','%7.1f','%7.1f','%6.1f','%6.1f','%7.1f','%7.1f','%6.2f', ...
       '%6.3f','%6.1f','%6.3f','%6.1f','%6.1f','%6.1f','%6.1f','%7.2f','%5.0f','%6.3f'};

fprintf('\n--- (2) Metrik fase mantap, jendela %.0f s terakhir (t = %.1f..%.1f s) ---\n', ...
    A.Tjendela, S{1}.Mk.t0, S{1}.Mk.t1);

% dua baris kepala: nama dan satuan
fprintf('%-16s', 'log');
for j = 1:numel(kol), fprintf(' %-6s', jud{j}); end
fprintf('\n%-16s', '');
for j = 1:numel(kol), fprintf(' %-6s', unt{j}); end
fprintf('\n');

for k = 1:nL
    M = S{k}.Mk;
    fprintf('%-16s', S{k}.R.nama);
    for j = 1:numel(kol)
        fprintf([' ' fmt{j}], nilai_metrik(M, kol{j}));
    end
    fprintf('\n');
end

% =========================================================================
% (4) Perkembangan dalam satu run: 5 s pertama vs 5 s terakhir
% =========================================================================
fprintf('\n--- (3) Ayunan 5 s pertama fase mantap vs 5 s terakhir (mereda atau menetap?) ---\n');
fprintf('%-16s %9s %9s %9s %9s %8s %8s %8s\n', 'log', 'p2p_awal', 'p2p_akh', ...
    'med_awal', 'med_akh', 'rasio', 'rms_awal', 'rms_akh');
for k = 1:nL
    Ma = S{k}.Ma; Mk = S{k}.Mk;
    fprintf('%-16s %9.1f %9.1f %9.1f %9.1f %8.2f %8.1f %8.1f\n', ...
        S{k}.R.nama, Ma.p2p, Mk.p2p, Ma.p2p_geser_med, Mk.p2p_geser_med, ...
        Ma.p2p_geser_med/max(Mk.p2p_geser_med, 1e-9), Ma.rms, Mk.rms);
end

% =========================================================================
% (5) Pasangan pembanding PWM vs PDM
% =========================================================================
fprintf('\n--- (4) PWM vs PDM pada pasangan setelan yang sama ---\n');
pasangan = {'FD', 'fw_fd_pwm', 'fw_fd_pdm'; ...
            'ELO', 'fw_elo_pwm', 'fw_elo_pdm'};
banding = struct('pasangan', {}, 'catatan', {}, 'baris', {});
for p = 1:size(pasangan, 1)
    nama = pasangan(p, :);
    iPwm = cari_log(S, nama{2});
    iPdm = cari_log(S, nama{3});
    catatan = '';
    if strcmp(nama{1}, 'ELO')
        catatan = ['PWM berhenti sendiri (xlim 0.130, durasi 2.65 s); ' ...
                   'visc PWM=0 vs PDM=1'];
    else
        catatan = ['est=0, visc=0, umax=1.0, xlim=0.120; ' ...
                   'satu-satunya pasangan setelan identik'];
    end
    fprintf('\n  pasangan %s: %s (PWM) vs %s (PDM)\n', nama{1}, nama{2}, nama{3});
    fprintf('  catatan: %s\n', catatan);
    fprintf('  %-14s %12s %12s %12s\n', 'metrik', 'PWM', 'PDM', 'PWM/PDM');
    daftar = {'p2p','p2p_geser_med','p2p_geser_p90','rms','maks','phi_p2p', ...
              'u_cmd_rms','cmd_sat','dead_cmd','dead_app','diam_maks','f1','a1','f2','a2'};
    u1 = {'mm','mm','mm','mm','mm','deg','-','%','%','%','s','Hz','mm','Hz','mm'};
    for j = 1:numel(daftar)
        v1 = nilai_metrik(S{iPwm}.Mk, daftar{j});
        v2 = nilai_metrik(S{iPdm}.Mk, daftar{j});
        if v2 == 0 || isnan(v2) || isnan(v1)
            ras = NaN;
        else
            ras = v1/v2;
        end
        fprintf('  %-14s %7.2f %-4s %7.2f %-4s %7.2f\n', ...
            [daftar{j} ' [' u1{j} ']'], v1, '', v2, '', ras);
    end
    banding(p).pasangan = nama{1};              %#ok<SAGROW>
    banding(p).catatan  = catatan;              %#ok<SAGROW>
    banding(p).pwm      = S{iPwm}.Mk;           %#ok<SAGROW>
    banding(p).pdm      = S{iPdm}.Mk;           %#ok<SAGROW>
end

% =========================================================================
% (6) Referensi simulasi (dibaca dari hasil simulasi yang sudah ada)
% =========================================================================
csvSim = fullfile(A.akar, 'alternatif-solusi-amplitudo-cart', 'hasil', ...
    'metrik_per_ic.csv');
sim = baca_sim(csvSim);
if ~isempty(sim)
    fprintf('\n--- (5) Referensi simulasi (%s) ---\n', 'alternatif-solusi-amplitudo-cart');
    fprintf('  %-8s %6s %12s %10s %10s\n', 'solusi', 'n', 'p2p_med', 'uEff_med', 'T_med');
    for j = 1:numel(sim)
        fprintf('  %-8s %6d %9.2f mm %10.3f %9.2f s\n', sim(j).nama, ...
            sim(j).n, sim(j).p2p, sim(j).uRms, sim(j).T);
    end
end

% =========================================================================
% (7) Gambar
% =========================================================================
warna = lines(nL);

% fig1: deret waktu xm
fig = figure('Visible', 'off', 'Color', 'w', 'Position', [100 100 900 780]);
for k = 1:nL
    subplot(nL, 1, k);
    R = S{k}.R;
    plot(R.t, 1000*R.xm, 'Color', warna(k, :)); hold on;
    if ~isempty(R.iBal)
        xline(R.t(R.iBal), 'k--');
        yline(1000*R.xlim, 'r:'); yline(-1000*R.xlim, 'r:');
    end
    grid on; ylabel('x_m [mm]');
    title(sprintf('%s (pdm=%d, est=%d)', R.nama, R.pdm, R.est), 'Interpreter', 'none');
    if k == nL, xlabel('t [s]'); end
    ylim([-1.1 1.1]*1000*R.xlim);
end
exportgraphics(fig, fullfile(A.folder_hasil, 'fig1_deret_waktu.png'), 'Resolution', 140);
close(fig);

% fig2: duty diterapkan dan diminta, 6 s terakhir tiap run
fig = figure('Visible', 'off', 'Color', 'w', 'Position', [100 100 900 780]);
for k = 1:nL
    subplot(nL, 1, k);
    R = S{k}.R;
    t1 = R.t(end);
    sel = R.t >= t1 - 6;
    plot(R.t(sel), R.u(sel), 'Color', [0.75 0.75 0.75]); hold on;
    plot(R.t(sel), R.uMean(sel), 'b', 'LineWidth', 1.2);
    yline(A.u0, 'k--'); yline(-A.u0, 'k--');
    grid on; ylim([-1.15 1.15]); ylabel('u [-]');
    title(sprintf('%s (pdm=%d, est=%d): u terapan (abu) dan uMean 210 ms (biru)', ...
        R.nama, R.pdm, R.est), 'Interpreter', 'none');
    if k == nL, xlabel('t [s]'); end
end
exportgraphics(fig, fullfile(A.folder_hasil, 'fig2_duty.png'), 'Resolution', 140);
close(fig);

% fig3: spektrum fase mantap
fig = figure('Visible', 'off', 'Color', 'w', 'Position', [100 100 900 700]);
kumpulan = {[2 1], 'FD: PWM vs PDM'; [5 3], 'ELO: PWM vs PDM'};
for p = 1:2
    subplot(2, 1, p);
    for m = 1:2
        k = kumpulan{p, 1}(m);
        R = S{k}.R;
        sl = (S{k}.iA:numel(R.t)).';
        [f, amp] = spektrum_lokal(R.xm(sl), fsT, A.pita);
        plot(f, 1000*amp, 'Color', warna(k, :)); hold on;
    end
    grid on; xlim(A.pita); xlabel('f [Hz]'); ylabel('|X| [mm]');
    legend({S{kumpulan{p,1}(1)}.R.nama, S{kumpulan{p,1}(2)}.R.nama}, ...
        'Interpreter', 'none', 'Location', 'northeast');
    title(['Spektrum x_m fase mantap, ' kumpulan{p, 2}], 'Interpreter', 'none');
end
exportgraphics(fig, fullfile(A.folder_hasil, 'fig3_spektrum.png'), 'Resolution', 140);
close(fig);

% fig4: p2p bergerak 1 s sepanjang fase balance
fig = figure('Visible', 'off', 'Color', 'w', 'Position', [100 100 900 500]);
nGes = round(1.0 * fsT);
for k = 1:nL
    R = S{k}.R;
    if isempty(R.iBal), continue; end
    sl = (R.iBal:numel(R.t)).';
    x = R.xm(sl);
    if numel(x) < nGes + 3, continue; end
    p2pG = zeros(numel(x) - nGes + 1, 1);
    jmax = movmax(x, [nGes-1 0]);
    jmin = movmin(x, [nGes-1 0]);
    p2pG = 1000*(jmax(nGes:end) - jmin(nGes:end));
    tG = R.t(sl(nGes:end)) - R.t(R.iBal);
    plot(tG, p2pG, 'Color', warna(k, :), 'LineWidth', 1.3); hold on;
end
grid on; xlabel('waktu sejak awal balance [s]'); ylabel('p2p geser 1 s [mm]');
legend({S{1}.label, S{2}.label, S{3}.label, S{4}.label, S{5}.label}, ...
    'Location', 'northeast');
title('Amplitudo cart berjalan: mereda atau menetap?');
exportgraphics(fig, fullfile(A.folder_hasil, 'fig4_amplitudo_berjalan.png'), 'Resolution', 140);
close(fig);

% =========================================================================
% (8) Berkas keluaran
% =========================================================================
tulis_csv(fullfile(A.folder_hasil, 'metrik_pdm.csv'), S, kol);
tulis_json(fullfile(A.folder_hasil, 'analisis_pdm.json'), A, S, banding, sim);
tulis_ringkasan(fullfile(A.folder_hasil, 'ringkasan_pdm_vs_pwm.txt'), A, S, banding, sim, kol);

fprintf('\nselesai: hasil di %s\n', A.folder_hasil);

% =========================================================================
% Fungsi lokal
% =========================================================================
function v = nilai_metrik(M, nama)
%NILAI_METRIK Ambil satu metrik dengan skala tampilan (persen untuk fraksi).
switch nama
    case {'cmd_sat', 'app_sat', 'dead_cmd', 'dead_app', 'diam_frac'}
        v = 100 * M.(nama);
    otherwise
        v = M.(nama);
end
if isempty(v)
    v = NaN;
end
end

% -------------------------------------------------------------------------
function k = cari_log(S, nama)
%CARI_LOG Indeks log dalam sel S berdasarkan nama berkas.
k = [];
for i = 1:numel(S)
    if strcmp(S{i}.R.nama, nama)
        k = i;
        return;
    end
end
error('jalankan:CariLog', 'Log %s tidak ada di daftar.', nama);
end

% -------------------------------------------------------------------------
function sim = baca_sim(berkas)
%BACA_SIM Median p2p, RMS duty, dan periode simulasi per skenario.
sim = [];
if ~isfile(berkas)
    return;
end
try
    Tb = readtable(berkas, 'Delimiter', ',', 'VariableNamingRule', 'preserve');
catch
    return;
end
if ~all(ismember({'solusi','p2p_mm'}, Tb.Properties.VariableNames))
    return;
end
nama = string(Tb.solusi);
daftar = unique(nama, 'stable');
for j = 1:numel(daftar)
    sel = nama == daftar(j);
    p2p = Tb.p2p_mm(sel);
    p2p = p2p(~isnan(p2p));
    if isempty(p2p), continue; end
    sim(end+1).nama = char(daftar(j));      %#ok<AGROW>
    sim(end).n    = numel(p2p);             %#ok<AGROW>
    sim(end).p2p  = median(p2p);            %#ok<AGROW>
    sim(end).uRms = median(Tb.uCmdRms(sel), 'omitnan');   %#ok<AGROW>
    sim(end).T    = median(Tb.T_s(sel), 'omitnan');        %#ok<AGROW>
end
end

% -------------------------------------------------------------------------
function tulis_csv(berkas, S, kol)
%TULIS_CSV Satu baris per log per jendela.
fid = fopen(berkas, 'w');
if fid < 0, return; end
fprintf(fid, 'log,est,visc,pdm,umax,xlim,xref_mm,t_bal_s,dur_s,window,t0_s,t1_s');
for j = 1:numel(kol), fprintf(fid, ',%s', kol{j}); end
fprintf(fid, ',f1,a1,f2,a2\n');
jendela = {'mantap', 'akhir', 'awal'};
for k = 1:numel(S)
    R = S{k}.R;
    if isempty(R.iBal), continue; end
    M = {S{k}.M, S{k}.Mk, S{k}.Ma};
    for w = 1:3
        fprintf(fid, '%s,%d,%d,%d,%.3f,%.3f,%.1f,%.2f,%.2f,%s,%.2f,%.2f', ...
            R.nama, R.est, R.visc, R.pdm, R.umax, R.xlim, R.xref_mm, ...
            R.t(R.iBal) - R.t(1), R.t(end) - R.t(1), jendela{w}, M{w}.t0, M{w}.t1);
        for j = 1:numel(kol)
            fprintf(fid, ',%.6g', nilai_metrik(M{w}, kol{j}));
        end
        fprintf(fid, ',%.3g,%.4g,%.3g,%.4g\n', M{w}.f1, M{w}.a1, M{w}.f2, M{w}.a2);
    end
end
fclose(fid);
end

% -------------------------------------------------------------------------
function tulis_json(berkas, A, S, banding, sim)
%TULIS_JSON Seluruh angka analisis dalam satu objek.
J = struct();
J.konvensi = ['phi = theta - pi; z = [x; phi; xdot; phidot]; u = duty; ' ...
    'F = ku*u; uMean = rata-rata bergerak 210 ms duty terapan'];
J.u0 = A.u0; J.uKin = A.uKin; J.defisit = A.defisit;
J.parameter_plant = rmfield(A.P, {'sumber'});
Lc = {};
for k = 1:numel(S)
    R = S{k}.R;
    e = struct('nama', R.nama, 'label', S{k}.label, ...
        'est', R.est, 'visc', R.visc, 'pdm', R.pdm, ...
        'umax', R.umax, 'xlim', R.xlim, 'xref_mm', R.xref_mm, ...
        't_bal_s', NaN, 'dur_s', R.t(end) - R.t(1), ...
        'mantap', ringkas_metrik(S{k}.M), ...
        'akhir', ringkas_metrik(S{k}.Mk), ...
        'awal', ringkas_metrik(S{k}.Ma));
    if ~isempty(R.iBal)
        e.t_bal_s = R.t(R.iBal) - R.t(1);
    end
    Lc{end+1} = e;   %#ok<AGROW>
end
if isempty(Lc)
    J.log = struct([]);
else
    J.log = [Lc{:}];
end

Pc = {};
for p = 1:numel(banding)
    Pc{end+1} = struct('nama', banding(p).pasangan, ...   %#ok<AGROW>
        'catatan', banding(p).catatan, ...
        'pwm', ringkas_metrik(banding(p).pwm), ...
        'pdm', ringkas_metrik(banding(p).pdm));
end
if isempty(Pc)
    J.pasangan = struct([]);
else
    J.pasangan = [Pc{:}];
end
if ~isempty(sim)
    J.simulasi = sim;
end
teks = jsonencode(J, 'PrettyPrint', true);
fid = fopen(berkas, 'w');
if fid >= 0
    fprintf(fid, '%s\n', teks);
    fclose(fid);
end
end

% -------------------------------------------------------------------------
function r = ringkas_metrik(M)
%RINGKAS_METRIK Salinan metrik tanpa deret panjang (ucmd, diam_dur).
r = rmfield(M, {'ucmd', 'diam_dur'});
end

% -------------------------------------------------------------------------
function tulis_ringkasan(berkas, A, S, banding, sim, kol)
%TULIS_RINGKASAN Tabel siap-salin untuk laporan.
fid = fopen(berkas, 'w');
if fid < 0, return; end
cetak = @(varargin) fprintf(fid, varargin{:});

cetak('ANALISIS PDM vs PWM DARI LOG UJI KIT (11-12-2026)\n');
cetak('Sumber data: Program-(Code)/Swing-Up-Kit-Pendulum_PDM/data/*.mat\n');
cetak('Parameter plant: Matlab/parameter_plant.m\n');
cetak('Skrip: Matlab/analisis-pdm-kit/jalankan_analisis_pdm.m\n');
cetak('u0 = Fs/ku = %.4f ; Fk/ku = %.4f ; defisit = %.4f\n\n', A.u0, A.uKin, A.defisit);

cetak('(1) Setelan per log, dibaca dari R.cfg\n');
cetak('%-16s %4s %4s %3s %6s %6s %8s %8s %8s\n', 'log', 'est', 'visc', 'pdm', ...
    'umax', 'xlim', 'xref_mm', 't_bal', 'dur');
for k = 1:numel(S)
    R = S{k}.R;
    cetak('%-16s %4.0f %4.0f %3.0f %6.3f %6.3f %8.1f %8.2f %8.2f\n', ...
        R.nama, R.est, R.visc, R.pdm, R.umax, R.xlim, R.xref_mm, ...
        R.t(max(1, R.iBal)) - R.t(1), R.t(end) - R.t(1));
end

cetak('\n(2) Metrik fase mantap, jendela %.0f s terakhir\n', A.Tjendela);
cetak('%-16s', 'log');
for j = 1:numel(kol), cetak(' %6s', kol{j}); end
cetak('\n');
for k = 1:numel(S)
    cetak('%-16s', S{k}.R.nama);
    for j = 1:numel(kol)
        cetak(' %6.2f', nilai_metrik(S{k}.Mk, kol{j}));
    end
    cetak('\n');
end

cetak('\n(3) Merada atau menetap: 5 s pertama vs 5 s terakhir fase mantap\n');
cetak('%-16s %10s %10s %10s %10s %8s\n', 'log', 'p2p_awal', 'p2p_akhir', ...
    'med_awal', 'med_akhir', 'rasio');
for k = 1:numel(S)
    cetak('%-16s %10.1f %10.1f %10.1f %10.1f %8.2f\n', S{k}.R.nama, ...
        S{k}.Ma.p2p, S{k}.Mk.p2p, S{k}.Ma.p2p_geser_med, ...
        S{k}.Mk.p2p_geser_med, ...
        S{k}.Ma.p2p_geser_med/max(S{k}.Mk.p2p_geser_med, 1e-9));
end

for p = 1:numel(banding)
    cetak('\n(4) Pasangan %s: PWM vs PDM\n', banding(p).pasangan);
    cetak('catatan: %s\n', banding(p).catatan);
    cetak('%-16s %10s %10s %10s\n', 'metrik', 'PWM', 'PDM', 'PWM/PDM');
    daftar = {'p2p','p2p_geser_med','p2p_geser_p90','rms','maks','phi_p2p','phi_maks', ...
              'u_cmd_rms','u_cmd_absmean','cmd_sat','dead_cmd','dead_app', ...
              'diam_frac','diam_maks','f1','a1','f2','a2'};
    for j = 1:numel(daftar)
        v1 = nilai_metrik(banding(p).pwm, daftar{j});
        v2 = nilai_metrik(banding(p).pdm, daftar{j});
        if abs(v2) < 1e-9
            ras = NaN;            % rasio tak bermakna (pembagi nol)
        else
            ras = v1/v2;
        end
        cetak('%-16s %10.2f %10.2f %10.2f\n', daftar{j}, v1, v2, ras);
    end
end

if ~isempty(sim)
    cetak('\n(5) Referensi simulasi (median 9 IC)\n');
    cetak('%-8s %3s %14s %10s %8s\n', 'solusi', 'n', 'p2p_med', 'uEff_med', 'T_med');
    for j = 1:numel(sim)
        cetak('%-8s %3d %11.2f mm %10.3f %6.2f s\n', sim(j).nama, sim(j).n, ...
            sim(j).p2p, sim(j).uRms, sim(j).T);
    end
end
fclose(fid);
end
