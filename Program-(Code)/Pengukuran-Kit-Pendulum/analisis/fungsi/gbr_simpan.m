function gbr_simpan(fig, P, nama)
%GBR_SIMPAN Simpan gambar ke folder hasil kit lalu tutup figure.
%
%   gbr_simpan(fig, P, 'nama_berkas') menulis <akarHasil>/<nama_berkas>.png
%   pada 150 dpi. Figure ditutup supaya banyak gambar dapat dibuat sekaligus.

if ~exist(P.akarHasil, 'dir'), mkdir(P.akarHasil); end
berkas = fullfile(P.akarHasil, [nama '.png']);
try
    exportgraphics(fig, berkas, 'Resolution', 150);
    fprintf('    [gambar] %s\n', [nama '.png']);
catch ME
    warning('gbr_simpan:gagal', 'Gagal menyimpan %s: %s', nama, ME.message);
end
close(fig);
end
