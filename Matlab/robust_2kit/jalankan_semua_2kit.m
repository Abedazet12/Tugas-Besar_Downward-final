%JALANKAN_SEMUA_2KIT Jalankan seluruh rantai desain, simulasi, dan uji.
%
%   Urutan (setiap skrip berdiri sendiri dan dapat dijalankan terpisah):
%     1. desain_lqr_2kit       sapuan gain LQR pada kedua plant fit
%     2. desain_swingup_2kit   sapuan gain hukum swing-up pada kedua plant
%     3. simulasi_2kit         simulasi kaskade final + gambar
%     4. uji_robust_2kit       varian plant, tunda, derau, skala gain
%     5. uji_mandiri_2kit      kesamaan plant/hukum dan konsistensi angka
%
%   Prasyarat berkas versi awal (hanya dibaca, tidak diubah):
%     Matlab/lqr/hasil/desain_lqr.mat   -> K versi awal sebagai pembanding
%     Matlab/parameter_plant.m, gain_swingup.m, syarat_handover.m
%       -> pangkal perbandingan di desain_swingup_2kit bagian [0]
%     Matlab/swingup/cermin_firmware.m  -> uji kesamaan hukum di uji_mandiri
%
%   Catatan: setiap skrip di bawah diawali `clear`, sehingga variabel ruang
%   kerja pemanggil ikut terhapus. Waktu mulai karena itu disimpan sebagai
%   application data (setappdata), bukan variabel biasa.
%
%   Jalankan:  jalankan_semua_2kit

here = fileparts(mfilename('fullpath'));
if isempty(here), here = pwd; end
addpath(here);
setappdata(0,'robust_2kit_t0',tic);

fprintf('\n=========== 1/5 desain_lqr_2kit ===========\n');
desain_lqr_2kit;

fprintf('\n=========== 2/5 desain_swingup_2kit ===========\n');
desain_swingup_2kit;

fprintf('\n=========== 3/5 simulasi_2kit ===========\n');
simulasi_2kit;

fprintf('\n=========== 4/5 uji_robust_2kit ===========\n');
uji_robust_2kit;

fprintf('\n=========== 5/5 uji_mandiri_2kit ===========\n');
uji_mandiri_2kit;

fprintf('\nselesai dalam %.0f s. Hasil: %s\n', toc(getappdata(0,'robust_2kit_t0')), ...
        fullfile(here,'hasil'));
