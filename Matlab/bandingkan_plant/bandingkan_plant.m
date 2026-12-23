%BANDINGKAN_PLANT Bandingkan plant hasil fitting terbaru, plant old, dan log.
%
%   Tiga hal dibandingkan pada kondisi yang sama:
%     [A] PLANT OLD    : Matlab/parameter_plant.m apa adanya (tanpa stik),
%                        yaitu plant yang dipakai plant_deriv.m dan seluruh
%                        desain LQR/swing-up.
%     [B] PLANT BARU   : hasil fitting rev3.0 data_kit2 dan data_kit3
%                        (analisis/kitN/hasil/analisis_kitN.mat), M1 + stik.
%     [C] LOG PERCOBAAN: Program-(Code)/Swing-Up-Kit-Pendulum/data/fw_*.mat
%                        (kontroler firmware, estimator beda hingga, 100 Hz).
%
%   Dua uji dijalankan untuk setiap pasangan (plant x log):
%     1. REPLAY  : duty terekam dimainkan pada plant (loop terbuka). Yang diuji
%                  hanya model plant; kontroler tidak ikut.
%     2. KASKADE : plant + cermin_firmware.m (kontroler & estimator beda
%                  hingga menjalankan parameter NOMINAL firmware, bukan plant)
%                  -> dibandingkan waktu handover, ekskursi cart, osilasi.
%
%   Keluaran di bandingkan_plant/hasil/: CSV, TXT, MAT, dan PNG.
%   Jalankan:  cd bandingkan_plant; bandingkan_plant

clear; close all; clc;

here = fileparts(mfilename('fullpath'));
if isempty(here), here = pwd; end
root = fileparts(here);                       % folder Matlab
addpath(root);
addpath(fullfile(root, 'bersama'), fullfile(root, 'swingup'), ...
        fullfile(root, 'lqr'),  fullfile(root, 'estimator'));
outDir = fullfile(here, 'hasil');
if ~exist(outDir, 'dir'), mkdir(outDir); end

fprintf('=============================================================\n');
fprintf(' PERBANDINGAN PLANT: fitting terbaru vs plant old vs log\n');
fprintf('=============================================================\n');

% ------------------------------------------------------------ parameter
Pnom = parameter_plant();
G    = gain_swingup();
H    = syarat_handover();
Ts   = 2e-3;  nsub = 2;  tdec = 5;            % 500 Hz kendali, 100 Hz log
Tmax = 20.5;

fLqr = fullfile(root, 'lqr', 'hasil', 'desain_lqr.mat');
if exist(fLqr, 'file')
    L = load(fLqr); K = L.K;
else
    [A, B] = lin_model(Pnom);
    K = lqr(A, B, diag([1/0.12^2 1/0.20^2 1/0.50^2 1/3.00^2]), 1);
    fprintf('  (desain_lqr.mat tidak ada; K dihitung ulang dari parameter old)\n');
end

V = plant_varian();
fprintf('\nVarian plant:\n');
for i = 1:numel(V)
    P = V(i).P;
    fprintf('  %-6s ku=%6.2f beq=%6.2f Fk=%5.2f Fs=%5.2f bx=%5.2f Jp=%.4e Tk=%.3e stik=%d\n', ...
        V(i).nama, P.ku, P.beq, P.Fk, P.Fs, P.bx, P.Jp, P.Tk, P.stik);
end

% ---------------------------------------------------------------- log
datalog = fullfile(fileparts(root), 'Program-(Code)', 'Swing-Up-Kit-Pendulum', 'data');
LOG = muat_log(datalog);
fprintf('\nLog percobaan: %d rekaman (%d kit2, %d kit3), fs %.0f Hz, %.1f s\n', ...
    numel(LOG), nnz(strcmp({LOG.kit}, 'kit2')), nnz(strcmp({LOG.kit}, 'kit3')), ...
    1/LOG(1).dt, LOG(1).t(end));

estLog = unique([LOG.est]);
if any(estLog ~= 0)
    fprintf(['  CATATAN: ada log yang direkam dengan EST %s; simulasi memakai ' ...
        'EST 0 (beda hingga) sesuai permintaan.\n'], mat2str(estLog(:).'));
end

% ------------------------------------------------------------- jalankan
nP = numel(V); nL = numel(LOG);
rep = struct('varian', {}, 'log', {}, 'kit', {}, 'nrmseX1', {}, 'nrmseX4', {}, ...
             'nrmseX', {}, 'nrmsePhi', {}, 'tDiv', {}, 'dxAkhir', {}, 'maxXm', {});
kas = struct('varian', {}, 'log', {}, 'kit', {}, 'tHand', {}, 'maxX', {}, ...
             'oscAmp', {}, 'tSettle', {}, 'maxPhiBal', {}, 'uRmsBal', {}, ...
             'okBal', {}, 'alasan', {}, 'maxEp', {});

fprintf('\nMenjalankan %d replay + %d kaskade...\n', nP*nL, nP*nL);
iRef = [find(strcmp({LOG.kit}, 'kit2'), 1), find(strcmp({LOG.kit}, 'kit3'), 1)];
TRC  = cell(nP, numel(iRef));       % jejak kaskade untuk gambar
t0 = tic;
for vi = 1:nP
    for li = 1:nL
        % ---------------- (1) replay duty ----------------
        R = replay_duty(V(vi).P, LOG(li).t, LOG(li).u, LOG(li).z0, Ts, nsub, tdec);
        n = min(numel(R.t), numel(LOG(li).t));
        eX = R.x(1:n) - LOG(li).xm(1:n);
        eP = wrap_pi(R.phi(1:n) - LOG(li).phim(1:n));
        tS = R.t(1:n);
        m1 = tS <= 1.0;
        m4 = tS <= 4.0;
        r.nrmseX1 = 100*norm(eX(m1))/max(norm(LOG(li).xm(m1) - mean(LOG(li).xm(m1))), eps);
        r.nrmseX4 = 100*norm(eX(m4))/max(norm(LOG(li).xm(m4) - mean(LOG(li).xm(m4))), eps);
        r.nrmseX  = 100*norm(eX)/max(norm(LOG(li).xm - mean(LOG(li).xm)), eps);
        r.nrmsePhi = 100*norm(eP)/max(norm(LOG(li).phim - mean(LOG(li).phim)), eps);
        kD = find(abs(eX) > 0.020, 1);
        if isempty(kD), r.tDiv = NaN; else, r.tDiv = tS(kD); end
        r.dxAkhir = abs(R.x(n) - LOG(li).xm(n));
        r.maxXm   = max(abs(R.x));
        r.varian = V(vi).nama; r.log = LOG(li).nama; r.kit = LOG(li).kit;
        rep(end+1) = r; %#ok<SAGROW>

        % ---------------- (2) kaskade tertutup ----------------
        cfg = struct('est', 0, 'visc', LOG(li).visc, 'kick', LOG(li).kick, ...
                     'trigCart', LOG(li).trigCart, 'K', K, 'L', zeros(4,2), ...
                     'uMax', 1.0, 'Ts', Ts, 'nsub', nsub);
        S = sim_kaskade(V(vi).P, LOG(li).z0, Pnom, G, H, cfg, Ts, nsub, Tmax, tdec);
        M = metrik(S.t, S.xm, S.phim, S.u, S.mode, H.xLim);
        c.varian = V(vi).nama; c.log = LOG(li).nama; c.kit = LOG(li).kit;
        c.tHand = M.tHand; c.maxX = M.maxX; c.oscAmp = M.oscAmp;
        c.tSettle = M.tSettle; c.maxPhiBal = M.maxPhiBal;
        c.uRmsBal = M.uRmsBal; c.okBal = M.okBal; c.alasan = S.alasan;
        c.maxEp = max(S.Ep)/Pnom.E_upright;
        kas(end+1) = c; %#ok<SAGROW>

        % simpan jejak kaskade untuk gambar (satu log acuan per kit)
        jr = find(iRef == li, 1);
        if ~isempty(jr), TRC{vi, jr} = S; end
    end
    fprintf('  %-6s selesai (%d/%d) — %.0f s\n', V(vi).nama, vi, nP, toc(t0));
end

% metrik log sebagai acuan
for li = 1:nL
    ML = metrik(LOG(li).t, LOG(li).xm, LOG(li).phim, LOG(li).u, LOG(li).mode, H.xLim);
    LOG(li).m = ML;
end

% --------------------------------------------------------- tabel ringkas
Tr = rapikan_replay(rep, V);
Tk = rapikan_kaskade(kas, V);
Tl = rapikan_log(LOG);

% ---------------------------------------------------------------- tulis
fid = fopen(fullfile(outDir, 'ringkasan_bandingkan.txt'), 'w');
pr = @(varargin) fprintf(fid, varargin{:});
pr('=================================================================\n');
pr(' PERBANDINGAN PLANT: FITTING TERBARU vs PLANT OLD vs LOG PERCOBAAN\n');
pr('=================================================================\n');
pr(' Waktu   : %s\n', char(datetime('now', 'Format', 'yyyy-MM-dd HH:mm:ss')));
pr(' Log     : %s (%d rekaman @ 100 Hz)\n', datalog, nL);
pr(' Kendali : cermin firmware (Ts %.1f ms, nsub %d), estimator beda hingga (EST 0)\n', ...
    Ts*1e3, nsub);
pr(' Plant   :\n');
for i = 1:nP
    pr('   %-6s %s\n        ku=%.3f beq=%.3f Fk=%.3f Fs=%.3f bx=%.3f Jp=%.4e Bth=%.3e Tk=%.3e stik=%d\n', ...
        V(i).nama, V(i).sumber, V(i).P.ku, V(i).P.beq, V(i).P.Fk, V(i).P.Fs, ...
        V(i).P.bx, V(i).P.Jp, V(i).P.Bth, V(i).P.Tk, V(i).P.stik);
end
pr('\n');

pr('[1] ACUAN LOG PERCOBAAN (kontroler & estimator firmware sebenarnya)\n');
pr('  kit     n   tHand   max|x|   osilasi   settle   max|phi|   u RMS   balance\n');
pr('               [s]     [mm]     [mm]      [s]       [rad]            n/n\n');
for i = 1:height(Tl)
    pr('  %-6s %2d %6.2f %8.1f %9.2f %8.2f %9.3f %8.3f   %d/%d\n', Tl.kit(i), ...
        Tl.n(i), Tl.tHand(i), 1e3*Tl.maxX(i), 1e3*Tl.oscAmp(i), Tl.tSettle(i), ...
        Tl.maxPhiBal(i), Tl.uRmsBal(i), Tl.nOk(i), Tl.n(i));
end
pr('\n');

pr('[2] REPLAY DUTY TEREKAM (loop terbuka, yang diuji hanya model plant)\n');
pr('  plant  kit     n   NRMSE x    NRMSE x   NRMSE x   NRMSE phi   max|x|   t divergen\n');
pr('                   (0-1 s)[%]  (0-4 s)[%]  (total)[%]     [%]       model      [s]\n');
for i = 1:height(Tr)
    pr('  %-6s %-6s %2d %10.1f %11.1f %10.1f %10.1f %9.1f %11s\n', Tr.varian(i), ...
        Tr.kit(i), Tr.n(i), Tr.nrmseX1(i), Tr.nrmseX4(i), Tr.nrmseX(i), ...
        Tr.nrmsePhi(i), 1e3*Tr.maxX(i), angka(Tr.tDiv(i), '%.2f'));
end
pr('  NRMSE memakai sinyal log sebagai acuan. max|x| model = ekskursi terbesar\n');
pr('  model selama replay (rel hanya 0,275 m: > 137 mm berarti keluar rel).\n');
pr('  t divergen = waktu pertama |x_model - x_log| > 20 mm.\n\n');

pr('[3] KASKADE TERTUTUP (plant + kontroler firmware + estimator beda hingga)\n');
pr('  plant  kit     n  handover  tHand   max|x|   osilasi  settle  max|phi|  E/Emaks  balance\n');
pr('                      n/n      [s]     [mm]      [mm]      [s]      [rad]             n/n\n');
for i = 1:height(Tk)
    pr('  %-6s %-6s %2d %8d %7s %8.1f %9s %8s %8.3f %8.2f %6d/%d\n', Tk.varian(i), ...
        Tk.kit(i), Tk.n(i), Tk.nHand(i), angka(Tk.tHand(i), '%.2f'), ...
        1e3*Tk.maxX(i), angka(1e3*Tk.oscAmp(i), '%.1f'), ...
        angka(Tk.tSettle(i), '%.2f'), Tk.maxPhiBal(i), Tk.maxEp(i), ...
        Tk.nOk(i), Tk.n(i));
end
pr('  E/Emaks = energi pendulum ternormalisasi tertinggi yang tercapai (1,00 = upright).\n\n');

pr('[4] TEMUAN UTAMA\n');
nR = @(var, kit, kol) ambil(Tr, var, kit, kol);
nK = @(var, kit, kol) ambil(Tk, var, kit, kol);
pr('  1. REPLAY duty terekam (yang diuji hanya model plant): plant baru jauh lebih\n');
pr('     dekat ke data daripada plant old.\n');
pr('       NRMSE x 0-1 s : old %.0f%% / %.0f%%, baru2 %.0f%% / %.0f%%, baru3 %.0f%% / %.0f%% (kit2/kit3)\n', ...
    nR('old','kit2','nrmseX1'), nR('old','kit3','nrmseX1'), ...
    nR('baru2','kit2','nrmseX1'), nR('baru2','kit3','nrmseX1'), ...
    nR('baru3','kit2','nrmseX1'), nR('baru3','kit3','nrmseX1'));
pr('       max|x| model  : old %.2f / %.2f m (rel hanya 0,275 m), baru2 %.0f / %.0f mm, baru3 %.0f / %.0f mm\n', ...
    nR('old','kit2','maxX'), nR('old','kit3','maxX'), ...
    1e3*nR('baru2','kit2','maxX'), 1e3*nR('baru2','kit3','maxX'), ...
    1e3*nR('baru3','kit2','maxX'), 1e3*nR('baru3','kit3','maxX'));
pr('     Artinya pada rezim duty besar (dipakai swing-up) parameter old terlalu\n');
pr('     "ringan" (Fk 2,24 N; beq 0,97) sehingga cart meluncur jauh lebih cepat\n');
pr('     daripada kit sebenarnya. Ini bukti kuantitatif untuk diagnosis amandemen\n');
pr('     rev3.0: parameter rev2.1 tidak mewakili rezim motor aktif.\n');
pr('  2. KASKADE TERTUTUP dengan kontroler firmware apa adanya:\n');
pr('       handover: log %d/%d (kit2) dan %d/%d (kit3); old %.0f/8 dan %.0f/8; oldS %.0f/8 dan %.0f/8;\n', ...
    Tl.nOk(1), Tl.n(1), Tl.nOk(2), Tl.n(2), nK('old','kit2','nHand'), ...
    nK('old','kit3','nHand'), nK('oldS','kit2','nHand'), nK('oldS','kit3','nHand'));
pr('                 baru2 %.0f/8 dan %.0f/8; baru3 %.0f/8 dan %.0f/8\n', ...
    nK('baru2','kit2','nHand'), nK('baru2','kit3','nHand'), ...
    nK('baru3','kit2','nHand'), nK('baru3','kit3','nHand'));
pr('       tHand   : log %.2f / %.2f s; old %.2f / %.2f s; oldS %.2f / %.2f s\n', ...
    Tl.tHand(1), Tl.tHand(2), nK('old','kit2','tHand'), nK('old','kit3','tHand'), ...
    nK('oldS','kit2','tHand'), nK('oldS','kit3','tHand'));
pr('       osilasi : log %.1f / %.1f mm; old %.1f / %.1f mm; oldS %.1f / %.1f mm\n', ...
    1e3*Tl.oscAmp(1), 1e3*Tl.oscAmp(2), 1e3*nK('old','kit2','oscAmp'), ...
    1e3*nK('old','kit3','oscAmp'), 1e3*nK('oldS','kit2','oscAmp'), ...
    1e3*nK('oldS','kit3','oscAmp'));
pr('  3. Struktur stik lebih menentukan osilasi handover daripada nilai parameter:\n');
pr('     parameter old TANPA stik memberi cart nyaris tanpa osilasi (%.1f mm, settle %.2f s);\n', ...
    1e3*min([nK('old','kit2','oscAmp'), nK('old','kit3','oscAmp')]), ...
    min([nK('old','kit2','tSettle'), nK('old','kit3','tSettle')]));
pr('     menambahkan kondisi stik pada parameter yang SAMA (oldS) memberi %.1f mm dan\n', ...
    nK('oldS','kit2','oscAmp')*1e3);
pr('     settle %.1f s, mendekati log (%.1f mm, %.1f s).\n', ...
    nK('oldS','kit2','tSettle'), 1e3*Tl.oscAmp(1), Tl.tSettle(1));
pr('  4. BATASAN PENAFSIRAN: plant baru lolos uji replay tetapi gagal kaskade.\n');
pr('     Sebab yang paling mungkin, dan tidak dapat dipisahkan dari data ini:\n');
pr('       (a) kontroler/estimator memakai parameter NOMINAL old, sehingga plant\n');
pr('           baru menerima duty yang tidak cocok (feedforward Fk/ku firmware\n');
pr('           hanya %.3f duty, sedangkan kebenaran plant baru %.3f-%.3f duty);\n', ...
    Pnom.Fk/Pnom.ku, V(3).P.Fk/V(3).P.ku, V(4).P.Fk/V(4).P.ku);
pr('       (b) kondisi stik diidentifikasi dari uji cart tanpa pendulum, lalu\n');
pr('           diterapkan pada plant terkopel; gaya reaksi pendulum dapat memecah\n');
pr('           stik sehingga ambang efektif saat swing-up lebih rendah;\n');
pr('       (c) Fk hasil fitting (%.1f N kit2, %.1f N kit3) besar terhadap gaya total,\n', ...
    V(3).P.Fk, V(4).P.Fk);
pr('           sehingga gaya bersih pada duty 1,0 tinggal %.1f N dan %.1f N.\n', ...
    V(3).P.ku - V(3).P.Fk, V(4).P.ku - V(4).P.Fk);
pr('     Plant baru karena itu BELUM boleh dipakai untuk desain kendali sebelum\n');
pr('     T7/T9 dijalankan dan kontroler diuji ulang pada plant tersebut.\n\n');

pr('[5] CATATAN PENTING\n');
pr('  a. Kendali memakai parameter NOMINAL firmware (parameter_plant.m) pada\n');
pr('     ketiga varian plant. Jadi perbedaan hasil murni berasal dari plant,\n');
pr('     bukan dari kontroler yang "ditala ulang" untuk tiap plant.\n');
pr('  b. Replay memakai duty 100 Hz (desimasi telemetri) yang ditahan 10 ms;\n');
pr('     duty asli berubah tiap 2 ms, sehingga replay hanya aproksimasi.\n');
pr('  c. Log merekam xm/phim (pengukuran terkuantisasi) dan state estimasi;\n');
pr('     tidak ada kebenaran acuan (ground truth) pada perangkat.\n');
pr('  d. Parameter hasil fitting hanya berlaku untuk Mp = 0,495 kg (locked).\n');
fclose(fid);

% CSV
simpan_csv(Tr, outDir, 'replay_duty');
simpan_csv(Tk, outDir, 'kaskade_tertutup');
simpan_csv(Tl, outDir, 'acuan_log');
save(fullfile(outDir, 'bandingkan_plant.mat'), 'V', 'Tr', 'Tk', 'Tl', ...
     'rep', 'kas', 'LOG', 'Pnom', 'G', 'H', 'K', 'Ts', 'nsub', 'tdec');

% --------------------------------------------------------------- gambar
gambar_banding(V, LOG, TRC, iRef, Tr, Tk, Tl, outDir, Ts, nsub, tdec);

fprintf('\nSelesai %.0f s. Keluaran: %s\n', toc(t0), outDir);
fprintf('%s', fileread(fullfile(outDir, 'ringkasan_bandingkan.txt')));
