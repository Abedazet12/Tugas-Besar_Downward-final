function H = jalankan_analisis(kit)
%JALANKAN_ANALISIS Pipeline analisis dan fitting parameter satu kit data.
%
%   H = jalankan_analisis('kit2') menjalankan seluruh tahap Protokol rev3.0
%   pada folder data_kit2: C8 (tunda), T6 (poros), T1-T5 (cart), T8
%   (kekakuan/backlash), fit gabungan, validasi, lalu menulis tabel + laporan
%   ke analisis/kit2/hasil/.
%
%   Tahap yang gagal dicatat di H.gagal dan pipeline tetap berjalan sampai
%   tahap yang masih mungkin, supaya satu kegagalan tidak menghapus hasil lain.

t0 = tic;
P = cfg_kit(kit);

fprintf('=============================================================\n');
fprintf(' ANALISIS PARAMETER MODEL PENDULUM-CART — %s\n', upper(kit));
fprintf(' Protokol rev3.0 | data: %s\n', P.akarData);
fprintf(' hasil: %s\n', P.akarHasil);
fprintf('=============================================================\n');

inv = inventaris(P);
fprintf('\nInventaris: %d rekaman dikenali\n', numel(inv));
uji = string({inv.uji});
uu = unique(uji, 'stable');
for i = 1:numel(uu)
    fprintf('  %-3s %3d run\n', uu(i), nnz(uji == uu(i)));
end

H = struct();
H.kit = kit;
H.waktu = datestr(now, 'yyyy-mm-dd HH:MM:SS');
H.inv = inv;
H.gagal = {};

% ---- mata rantai analisis ---------------------------------------------
H = tahap(H, 'C8  tunda aktuator', @(h) isi(h, 'c8', analisis_tunda(P, inv)));
H = tahap(H, 'T6  osilasi pendulum', @(h) isi(h, 't6', analisis_osilasi(P, inv)));
H = tahap(H, 'T1  peta drag', @(h) isi(h, 't1', analisis_drag(P, inv)));
H = tahap(H, 'T2  breakaway', @(h) isi(h, 't2', analisis_breakaway(P, inv)));
H = tahap(H, 'T3  duty tahan', @(h) isi(h, 't3', analisis_sustain(P, inv)));
H = tahap(H, 'T4  coast', @(h) isi(h, 't4', analisis_coast(P, inv)));
H = tahap(H, 'T5  step duty', @(h) isi(h, 't5', analisis_run(P, inv)));
H = tahap(H, 'T8  kekakuan/backlash', @(h) isi(h, 't8', analisis_kekakuan(P, inv)));

% fit gabungan membutuhkan H.c8, H.t2, H.t4, H.t5
if semua_ada(H, {'c8', 't2', 't4', 't5'})
    H = tahap(H, 'GABUNG fit grey-box cart', @(h) isi(h, 'gab', fit_gabung(P, inv, h)));
else
    fprintf(2, '  [LEWAT] fit gabungan: tahap prasyarat gagal\n');
    H.gagal{end+1} = 'fit gabungan dilewati (prasyarat gagal)';
end

if semua_ada(H, {'gab', 't6', 't2', 't3', 't4', 't5', 't8', 'c8'})
    H = tahap(H, 'VALIDASI model final', @(h) isi(h, 'val', ...
        validasi_tanda_tangan(P, inv, h)));
else
    fprintf(2, '  [LEWAT] validasi: tahap prasyarat gagal\n');
    H.gagal{end+1} = 'validasi dilewati (prasyarat gagal)';
end

% ---- simpan -----------------------------------------------------------
if isfield(H, 'gab')
    H.gab = rmfield(H.gab, 'data');   % dataset besar tidak perlu disimpan
end
berkasMat = fullfile(P.akarHasil, ['analisis_' kit '.mat']);
save(berkasMat, 'H', 'inv', '-v7.3');
fprintf('\n  [simpan] %s\n', ['analisis_' kit '.mat']);

% ---- laporan ----------------------------------------------------------
if isfield(H, 'gab') && isfield(H, 'val')
    try
        tulis_laporan(P, inv, H);
    catch ME
        fprintf(2, '  [GAGAL] laporan: %s\n', ME.message);
        H.gagal{end+1} = ['laporan: ' ME.message];
    end
else
    fprintf(2, '  [LEWAT] laporan: hasil fit gabungan/validasi tidak lengkap\n');
end

% ---- ringkasan layar --------------------------------------------------
fprintf('\n=============================================================\n');
fprintf(' RINGKASAN %s\n', upper(kit));
fprintf('=============================================================\n');
if isfield(H, 'gab')
    g = H.gab.fit;
    fprintf('  ku   = %8.3f N/duty   (CI95 %.3f)\n', g.ku, g.ci95(1));
    fprintf('  beq  = %8.3f N.s/m   (CI95 %.3f)\n', g.beq, g.ci95(2));
    fprintf('  Fk   = %8.3f N       (CI95 %.3f)\n', g.Fk, g.ci95(3));
    fprintf('  Fs   = %8.3f N       (CI95 %.3f)\n', g.Fs, g.ci95(4));
    fprintf('  bx   = %8.3f N.s/m   (CI95 %.3f)\n', g.bx, g.ci95(5));
    fprintf('  model cart: %s | tau_d = %.2f ms\n', g.model, 1e3*g.taud);
end
if isfield(H, 't6')
    s = H.t6.fit;
    fprintf('  Jp   = %8.4e kg.m^2 (CI95 %.2e)\n', s.Jp, s.ci95(1));
    fprintf('  bth  = %8.3e N.m.s/rad\n', s.bth);
    fprintf('  Tk   = %8.3e N.m\n', s.Tk);
    fprintf('  b2   = %8.3e N.m.s^2/rad^2 %s\n', s.b2, ...
        ternario(H.t6.pakaiB2, '(signifikan)', '(tidak signifikan)'));
end
if isfield(H, 'val')
    fprintf('  validasi: T4 galat %.1f%%, T5 FIT %.1f%%, tanda tangan %d/8 lolos\n', ...
        100*H.val.t4_galatMed, H.val.t5_fitMed, nnz(H.val.tanda.lolos));
end
if ~isempty(H.gagal)
    fprintf('\n  TAHAP BERMASALAH:\n');
    for i = 1:numel(H.gagal)
        fprintf('    - %s\n', H.gagal{i});
    end
end
fprintf('\n  Selesai dalam %.1f s. Hasil: %s\n', toc(t0), P.akarHasil);
fprintf('=============================================================\n');
end


% ======================================================================
function h = isi(h, nama, nilai)
%ISI Setel satu medan struct.
h.(nama) = nilai;
end


% ======================================================================
function ok = semua_ada(H, daftar)
%SEMUA_ADA Periksa bahwa semua medan ada dan tidak kosong.
ok = true;
for i = 1:numel(daftar)
    if ~isfield(H, daftar{i}) || isempty(H.(daftar{i}))
        ok = false;
        return;
    end
end
end


% ======================================================================
function H = tahap(H, nama, fh)
%TAHAP Jalankan satu tahap analisis dengan penanganan galat.
t = tic;
try
    H = fh(H);
    fprintf('  [OK] %-28s %6.1f s\n', nama, toc(t));
catch ME
    fprintf(2, '  [GAGAL] %-25s %s\n', nama, ME.message);
    if ~isfield(H, 'gagal'), H.gagal = {}; end
    H.gagal{end+1} = sprintf('%s: %s', nama, ME.message);
    if ~isempty(ME.stack)
        fprintf(2, '          di %s baris %d\n', ME.stack(1).name, ME.stack(1).line);
    end
end
end


function s = ternario(k, a, b)
if k, s = a; else, s = b; end
end
