function d = muat_run(P, run)
%MUAT_RUN Muat satu rekaman menjadi struct sinyal.
%
%   d = muat_run(P, run) dengan run adalah satu elemen struct dari INVENTARIS.
%
%   Medan keluaran (satuan SI):
%     t   waktu [s]              u   duty [-1,1]
%     x   posisi cart [m]        th  sudut dari vertikal bawah [rad]
%     xc  hitungan encoder cart  thc hitungan encoder sudut
%     fs  laju cuplik [Hz]       base nama berkas
%
%   Data mentah (x, th) dipakai apa adanya; tidak ada penyaringan di sini
%   supaya pemrosesan hilir dapat memilih filter sendiri (Protokol 5.1).

berkas = fullfile(P.akarData, [run.base '.csv']);
if ~exist(berkas, 'file')
    error('muat_run:berkas', 'Berkas tidak ada: %s', berkas);
end

M = readmatrix(berkas, 'Delimiter', ',', 'NumHeaderLines', 1);
if size(M, 2) < 4
    error('muat_run:kolom', 'Kolom CSV kurang dari 4 pada %s', run.base);
end

d.base = run.base;
d.t    = M(:, 1);
d.u    = M(:, 2);
d.x    = M(:, 3);
d.th   = M(:, 4);
if size(M, 2) >= 6
    d.xc  = M(:, 5);
    d.thc = M(:, 6);
else
    d.xc  = d.x / P.xpc;
    d.thc = d.th / P.thpc;
end

% fs: utamakan metadata, lalu beda waktu, lalu asumsi protokol
d.fs = run.fs;
if ~isfinite(d.fs) || d.fs <= 0
    dt = diff(d.t);
    dt = dt(dt > 0);
    if isempty(dt)
        d.fs = 500;
    else
        d.fs = 1 / median(dt);
    end
end
d.N = numel(d.t);

% kecepatan regularisasi tanh cart untuk fs rekaman ini (Protokol 2.3)
d.vs = P.xpc * d.fs;

% kecepatan dan kecepatan sudut terfilter fase-nol untuk metrik/diagnostik.
% TIDAK dipakai sebagai data fitting (Protokol 5.3: jangan turunan kedua).
nSmooth = max(3, 2*round(d.fs/100) + 1);      % ~10 ms
d.v  = turunan_halus(d.x,  d.fs, nSmooth);
d.om = turunan_halus(d.th, d.fs, nSmooth);
end


% ======================================================================
function dv = turunan_halus(y, fs, nWin)
%TURUNAN_HALUS Turunan pertama dengan penghalusan moving-average.
%   Dipakai hanya untuk metrik, bukan untuk fitting model.
if numel(y) < 3, dv = zeros(size(y)); return; end
ys = movmean(y, nWin);
dv = gradient(ys, 1/fs);
end
