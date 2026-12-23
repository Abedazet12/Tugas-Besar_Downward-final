function inv = inventaris(P)
%INVENTARIS Pindai folder data satu kit dan klasifikasikan setiap rekaman.
%
%   inv = inventaris(P) mengembalikan struct array dengan medan:
%     base    : nama dasar berkas (tanpa ekstensi), mis. 20261205_145146_950_T1_p_v120_r1
%     uji     : kode uji protokol ('C8','T1',...,'T8')
%     arah    : +1 / -1 / NaN (arah duty atau arah simpangan)
%     nilai   : parameter uji (m/s untuk T1, duty untuk T3/T5, ms untuk T4,
%               derajat untuk T6, mm untuk T8-stiff)
%     rep     : nomor ulangan
%     fs      : laju cuplik [Hz] (dari metadata)
%     n       : jumlah sampel
%     perintah: perintah firmware yang dipakai (dari metadata)
%     ujiSum  : kode uji menurut metadata firmware ('VSWEEP','RUN',...)

berkas = dir(fullfile(P.akarData, '*.csv'));
inv = struct('base', {}, 'uji', {}, 'arah', {}, 'nilai', {}, 'rep', {}, ...
             'fs', {}, 'n', {}, 'perintah', {}, 'ujiSum', {}, 'aborted', {});
k = 0;
for i = 1:numel(berkas)
    [~, base] = fileparts(berkas(i).name);

    % hanya berkas yang berpola <stempel>_<tag>
    if isempty(regexp(base, '^\d{8}_\d{6}_\d{3}_', 'once')), continue; end
    tag = regexprep(base, '^\d{8}_\d{6}_\d{3}_', '');

    [uji, arah, nilai, rep] = urai_tag(tag);
    if isempty(uji), continue; end

    mfile = fullfile(P.akarData, 'meta', [base '.meta.txt']);
    [fs, n, perintah, ujiSum, aborted] = baca_meta(mfile);
    if isnan(n) || n <= 0
        n = jumlah_baris(fullfile(P.akarData, berkas(i).name));
    end

    k = k + 1;
    inv(k).base     = base;
    inv(k).uji      = uji;
    inv(k).arah     = arah;
    inv(k).nilai    = nilai;
    inv(k).rep      = rep;
    inv(k).fs       = fs;
    inv(k).n        = n;
    inv(k).perintah = perintah;
    inv(k).ujiSum   = ujiSum;
    inv(k).aborted  = aborted;
end

if isempty(inv)
    error('inventaris:kosong', 'Tidak ada rekaman dikenali di %s', P.akarData);
end

% urutkan menurut kode uji, lalu nilai, lalu ulangan
daftar = {'C8', 'T1', 'T2', 'T3', 'T4', 'T5', 'T6', 'T7', 'T8', 'T9'};
kode = zeros(numel(inv), 1);
for i = 1:numel(inv)
    j = find(strcmp(daftar, inv(i).uji), 1);
    if isempty(j), j = 99; end
    kode(i) = j;
end
[~, urut] = sortrows([kode, [inv.nilai]', [inv.rep]']);
inv = inv(urut);
end


% ======================================================================
function [uji, arah, nilai, rep] = urai_tag(tag)
%URAI_TAG Pecah tag berkas menjadi kode uji, arah, nilai, dan ulangan.
uji = ''; arah = NaN; nilai = NaN; rep = NaN;

tok = regexp(tag, '^([A-Z]\d+[a-z]?)_(.*)$', 'tokens', 'once');
if isempty(tok), return; end
uji  = tok{1};
sisa = tok{2};

% awalan arah p_/n_ (dipakai T1, T2, T5, C8, T8)
if strncmp(sisa, 'p_', 2)
    arah = +1; sisa = sisa(3:end);
elseif strncmp(sisa, 'n_', 2)
    arah = -1; sisa = sisa(3:end);
end

switch uji
    case 'T1'   % v030 -> 0,030 m/s
        t = regexp(sisa, '^v(\d+)_r(\d+)$', 'tokens', 'once');
        if ~isempty(t), nilai = str2double(t{1})/1000; rep = str2double(t{2}); end
    case {'T2', 'C8'}
        t = regexp(sisa, '^r(\d+)$', 'tokens', 'once');
        if ~isempty(t), rep = str2double(t{1}); end
    case 'T3'   % hold_0.55_1
        t = regexp(sisa, '^hold_([\d.]+)_(\d+)$', 'tokens', 'once');
        if ~isempty(t), nilai = str2double(t{1}); rep = str2double(t{2}); end
    case 'T4'   % coast_300ms_1
        t = regexp(sisa, '^coast_(\d+)ms_(\d+)$', 'tokens', 'once');
        if ~isempty(t), nilai = str2double(t{1}); rep = str2double(t{2}); end
    case 'T5'   % u050 -> 0,50 duty
        t = regexp(sisa, '^u(\d+)_r(\d+)$', 'tokens', 'once');
        if ~isempty(t), nilai = str2double(t{1})/100; rep = str2double(t{2}); end
    case 'T6'   % osilasi_A10_1
        t = regexp(sisa, '^osilasi_A(\d+)_(\d+)$', 'tokens', 'once');
        if ~isempty(t), nilai = str2double(t{1}); rep = str2double(t{2}); end
    case 'T8'
        t = regexp(sisa, '^stiff_(\d+)_r(\d+)$', 'tokens', 'once');
        if ~isempty(t)
            nilai = str2double(t{1}); rep = str2double(t{2});
            return;
        end
        t = regexp(sisa, '^tri_(\d+)_r(\d+)$', 'tokens', 'once');
        if ~isempty(t)
            nilai = str2double(t{1})/100; rep = str2double(t{2});
            return;
        end
        t = regexp(sisa, '^tri_r(\d+)$', 'tokens', 'once');
        if ~isempty(t)
            nilai = 0.08; rep = str2double(t{1});
        end
    otherwise
        % uji lain (T7, T9) belum ada di dataset ini
end
end


% ======================================================================
function [fs, n, perintah, ujiSum, aborted] = baca_meta(mfile)
%BACA_META Ambil fs, n, perintah, kode uji, dan status abort dari metadata.
fs = NaN; n = NaN; perintah = ''; ujiSum = ''; aborted = false;
if ~exist(mfile, 'file'), return; end
txt = fileread(mfile);
fs      = ambil_angka(txt, 'fs_Hz');
n       = ambil_angka(txt, 'n_sampel');
perintah = ambil_teks(txt, 'perintah');
ujiSum   = ambil_teks(txt, 'uji');
a = ambil_angka(txt, 'aborted');
aborted = isfinite(a) && a ~= 0;
end

function v = ambil_angka(txt, kunci)
v = NaN;
t = regexp(txt, [kunci '\s*:\s*([-+0-9.eE]+)'], 'tokens', 'once');
if ~isempty(t), v = str2double(t{1}); end
end

function s = ambil_teks(txt, kunci)
s = '';
t = regexp(txt, [kunci '\s*:\s*([^\r\n]*)'], 'tokens', 'once');
if ~isempty(t), s = strtrim(t{1}); end
end


% ======================================================================
function n = jumlah_baris(berkas)
%JUMLAH_BARIS Hitung jumlah baris data (tanpa header) tanpa membaca seluruh isi.
fid = fopen(berkas, 'r');
if fid < 0, n = NaN; return; end
c = onCleanup(@() fclose(fid));
n = 0;
while ~feof(fid)
    ln = fgetl(fid);
    if ischar(ln), n = n + 1; end
end
n = n - 1;   % buang header
end
