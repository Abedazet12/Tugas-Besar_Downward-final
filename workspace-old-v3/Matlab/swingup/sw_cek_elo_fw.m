function ok = sw_cek_elo_fw()
%SW_CEK_ELO_FW Periksa kecocokan gain ELO di berkas firmware dengan desain MATLAB.
%
%   OK = SW_CEK_ELO_FW() membaca ketiga berkas varian di firmware
%     Program-(Code)/Swing-Up-Kit-Pendulum/esp32_swingup/elo_<nama>.h
%   lalu membandingkan isinya dengan hasil MATLAB untuk varian yang sama:
%     - nama varian (ELO_NAMA)
%     - qscale dan kgain (ELO_QSCALE, ELO_KGAIN)
%     - seluruh 8 elemen gain L (ELO_L)
%
%   L MATLAB dihitung sw_elo_design dari parameter sw_elo_<nama>.m. Berkas
%   firmware menyimpan angka itu dengan 6 desimal, jadi toleransi 2e-6.
%   Bila ada yang tidak cocok, fungsi ini berhenti dengan error supaya
%   ketidakcocokan tidak lolos tanpa terlihat (misalnya angka yang tidak ikut
%   diperbarui setelah desain ulang).
%
%   Kebutuhan: hanya MATLAB dasar (fileread + regexp). Tanpa toolbox.

here = fileparts(mfilename('fullpath'));
if isempty(here), here = pwd; end
addpath(here);
root  = fileparts(fileparts(here));                 % folder proyek
fwDir = fullfile(root,'Program-(Code)','Swing-Up-Kit-Pendulum','esp32_swingup');

[P,cfg,~] = sw_params();
nama = {'baku','cepat','halus'};
tolL = 2e-6;    % [duty/(m atau rad)] berkas firmware membulatkan 6 desimal
tolK = 1e-6;

fprintf('=================================================================\n');
fprintf(' CEK GAIN ELO FIRMWARE vs DESAIN MATLAB\n');
fprintf('=================================================================\n');
fprintf(' Folder firmware: %s\n', fwDir);
fprintf(' Toleransi: |dL| <= %.1e, |dqscale| <= %.1e, |dkgain| <= %.1e\n\n', ...
    tolL, tolK, tolK);
fprintf('  %-6s %-26s %8s %8s %11s %11s %6s\n', ...
    'varian','berkas','dqscale','dkgain','dL_maks','dL_rel','status');

ok = true;
for v = 1:numel(nama)
    berkas = fullfile(fwDir, ['elo_' nama{v} '.h']);
    if ~exist(berkas,'file')
        fprintf('  %-6s %-26s tidak ada\n', nama{v}, ['elo_' nama{v} '.h']);
        ok = false;
        continue;
    end
    H = baca_header(berkas);

    % Desain MATLAB untuk varian yang sama
    e = sw_elo_varian(nama{v});
    cV = cfg;
    cV.eloName = e.nama;  cV.eloQscale = e.qscale;
    cV.eloQacc = e.qacc;  cV.eloKgain  = e.kgain;
    [L,~,~] = sw_elo_design(P,cV);

    dq = abs(H.qscale - e.qscale);
    dk = abs(H.kgain  - e.kgain);
    dL = abs(H.L - L);
    dLmax = max(dL(:));
    dLrel = dLmax/max(abs(L(:)));
    cocok = strcmp(H.nama,e.nama) && dq <= tolK && dk <= tolK && dLmax <= tolL;
    ok = ok && cocok;

    if cocok, st = 'OK'; else, st = 'BEDA'; end
    fprintf('  %-6s %-26s %8.1e %8.1e %11.2e %11.1e %6s\n', ...
        nama{v}, ['elo_' nama{v} '.h'], dq, dk, dLmax, dLrel, st);
    if ~strcmp(H.nama,e.nama)
        fprintf('         nama di berkas "%s", seharusnya "%s"\n', H.nama, e.nama);
    end
end

fprintf('\n');
if ok
    fprintf(' HASIL: ketiga berkas firmware cocok dengan desain MATLAB.\n');
    fprintf(' Jalankan ulang skrip ini setiap kali sw_elo_<nama>.m atau\n');
    fprintf(' sw_elo_design.m diubah, sebelum mengompilasi firmware.\n');
else
    fprintf(' HASIL: ADA BERKAS YANG TIDAK COCOK. Perbarui angka ELO_L di\n');
    fprintf(' berkas yang bertanda BEDA dengan hasil sw_banding_elo.m.\n');
    error('sw_cek_elo_fw: gain ELO firmware tidak cocok dengan desain MATLAB');
end
fprintf('=================================================================\n');
end

%% =====================================================================
function H = baca_header(berkas)
%BACA_HEADER Ambil nama, qscale, kgain, dan matriks ELO_L dari berkas header.
txt = fileread(berkas);

tok = regexp(txt, 'ELO_NAMA\[\]\s*=\s*"([^"]*)"', 'tokens', 'once');
if isempty(tok)
    error('sw_cek_elo_fw: ELO_NAMA tidak ditemukan di %s', berkas);
end
H.nama = tok{1};

H.qscale = skalar(txt,'ELO_QSCALE',berkas);
H.kgain  = skalar(txt,'ELO_KGAIN', berkas);

blk = regexp(txt, 'ELO_L\[4\]\[2\]\s*=\s*\{(.*?)\};', 'tokens', 'once');
if isempty(blk)
    error('sw_cek_elo_fw: ELO_L[4][2] tidak ditemukan di %s', berkas);
end
angka = regexp(blk{1}, '[-+]?[0-9]*\.?[0-9]+(?:[eE][-+]?[0-9]+)?', 'match');
nilai = str2double(angka);
if numel(nilai) ~= 8
    error('sw_cek_elo_fw: ELO_L di %s berisi %d angka, harusnya 8', ...
        berkas, numel(nilai));
end
% Urutan di berkas: L11 L12 L21 L22 ... (baris-mayor) -> reshape 2x4 lalu transpos
H.L = reshape(nilai,2,4).';
end

%% ---------------------------------------------------------------------
function v = skalar(txt,nama,berkas)
%SKALAR Ambil satu konstanta float dari teks header (mis. "ELO_QSCALE = 5.0f").
tok = regexp(txt, [nama '\s*=\s*([-+]?[0-9]*\.?[0-9]+)'], 'tokens', 'once');
if isempty(tok)
    error('sw_cek_elo_fw: %s tidak ditemukan di %s', nama, berkas);
end
v = str2double(tok{1});
end
