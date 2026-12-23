%% PEND_LOG  Logging data ESP32 sesuai Protokol Pengukuran rev3.0 (T0-T9 + C8)
%  EL4031 Sistem Kendali Multivariabel - Tugas Besar Kit 2
%  Pasangan firmware: esp32_pengukuran_pendulum.ino v3.2-protokol-rev3-b0
%
%  Cara pakai: tekan Run, hubungkan serial (menu 1), isi parameter sesi
%  (menu 6 = T0), lalu jalankan uji satu per satu. Tidak ada urutan otomatis.
%
%  Data disimpan di ./data sebagai .mat dan .csv, plus metadata .meta.txt.
%
%  Konvensi (dokumen penurunan model):
%    theta : sudut dari vertikal BAWAH; 0 = menggantung, pi = upright
%    phi   = theta - pi
%    duty positif menggerakkan cart ke +x dan membuat theta NEGATIF
%    fs    : 500 Hz default; 1000 Hz hanya untuk C8 pendek (batas 18000 sampel)
%    XLIM  : relatif titik ZERO. Satu arah dari ujung = S - 0,02;
%            dua arah dari tengah = S/2 - 0,02. S diukur pada menu 6 (T0).
%
%  Peta menu -> uji protokol (Protokol rev3.0, deret T1-T9):
%     6  T0   massa, geometri, langkah bersih rel S (pengukuran dasar)
%     7  T1   peta drag rezim motor aktif: VSWEEP lebar + coast tail
%     8  T2   RAMP breakaway dua arah (Fs efektif, b=0)
%     9  T3   HOLD duty tahan (Fk, u_sustain)
%    10  T4   COAST sapuan (b_x)
%    11  T5   RUN pemeriksaan silang percepatan (ku)
%    12  T6   osilasi bebas pendulum (Jp, Bth, Tk, b2)
%    13  T7   uji lepas terkopel, motor mati (data grey-box)
%    14  T7v  uji lepas sesi validasi (data disisihkan)
%    15  T8   kekakuan tengah dan backlash (kx, xb)
%    16  T9   validasi kontrol (gunakan firmware esp32_swingup)
%    17  C8   tunda aktuator/loop
%
%  T9 tidak dijalankan oleh firmware pengukuran ini; gunakan esp32_swingup
%  dan sw_fw_host.m. Semua uji lain memakai firmware pengukuran rev3.0.
%  BRAKE/T5 lama dan PDM/T7 lama tidak dipakai pada protokol rev3.0.
%
%  Parameter sesi disimpan di ./data/sesi.mat; fungsi membacanya lewat
%  helper sesi(). Nilai yang belum diisi memakai prior dokumen model.
%
%  Catatan: analisis akhir (fit grey-box, validasi, tanda tangan fisis)
%  dilakukan di skrip analisis terpisah, bukan di sini.

clear; clc; close all;

BAUD = 115200;
scriptDir = fileparts(mfilename('fullpath'));
if isempty(scriptDir), scriptDir = pwd; end
dataDir  = fullfile(scriptDir, 'data');
sesiFile = fullfile(dataDir, 'sesi.mat');
if ~exist(dataDir, 'dir'), mkdir(dataDir); end

S = muatSesi(sesiFile);
sesi(S);                      % simpan di persistent agar fungsi lokal membacanya
s = [];

fprintf('=====================================================\n');
fprintf(' PEND_LOG rev3.0 - protokol T0-T9 + C8\n');
fprintf(' Baud %d | data: %s\n', BAUD, dataDir);
fprintf(' S = %.3f m | XLIM satu arah %.3f m | XLIM tengah %.3f m\n', ...
    getf(S, 'S', NaN), xlimUjung(S), xlimTengah(S));
if isnan(getf(S, 'S', NaN))
    fprintf(' >>> S belum diukur. Jalankan menu 6 (T0) sebelum uji gerak.\n');
end
fprintf('=====================================================\n');

while true
    fprintf('\n---------------- MENU (protokol rev3.0) ----------------\n');
    fprintf('  1. Hubungkan serial (cek versi firmware)\n');
    fprintf('  2. Status (#CFG / #REF / #POS) dan parameter sesi\n');
    fprintf('  3. ZERO (cart di posisi awal uji, pendulum menggantung)\n');
    fprintf('  4. Kalibrasi posisi cart (CALX)\n');
    fprintf('  5. Kalibrasi sudut pendulum (CALTH)\n');
    fprintf('  6. T0  : massa, geometri, langkah bersih S\n');
    fprintf('  7. T1  : peta drag motor aktif (VSWEEP + coast tail)\n');
    fprintf('  8. T2  : breakaway dua arah (RAMP; b=0)\n');
    fprintf('  9. T3  : HOLD duty tahan\n');
    fprintf(' 10. T4  : COAST (b_x)\n');
    fprintf(' 11. T5  : RUN pemeriksaan silang percepatan\n');
    fprintf(' 12. T6  : osilasi bebas pendulum\n');
    fprintf(' 13. T7  : uji lepas terkopel (motor mati)\n');
    fprintf(' 14. T7v : uji lepas sesi validasi\n');
    fprintf(' 15. T8  : kekakuan tengah dan backlash\n');
    fprintf(' 16. T9  : validasi kontrol (firmware esp32_swingup)\n');
    fprintf(' 17. C8  : tunda aktuator/loop\n');
    fprintf(' 18. Parameter sesi (tampilkan / ubah)\n');
    fprintf(' 19. Monitor 10 s\n');
    fprintf(' 20. Stop motor (X)\n');
    fprintf(' 21. Uji lama: SQ / PRBS / PULSE / RUN / dorong\n');
    fprintf(' 22. Putuskan serial\n');
    fprintf('  0. Keluar\n');
    fprintf('-----------------------------------------------------\n');

    p = input('Pilih menu: ');
    if isempty(p), continue; end

    switch p
        case 0
            break;

        case 1
            if ~isempty(s), clear s; s = []; end
            port = input('Port (mis. COM5): ', 's');
            if isempty(port), port = 'COM5'; end
            try
                s = connectSerial(port, BAUD);
                C = bacaCfg(s);
                fprintf('Firmware: %s | ncol %d | vse %d | vswin %.1f ms\n', ...
                    C.ver, C.ncol, C.vse, C.vswin);
                if ~startsWith(C.ver, '3.')
                    fprintf(['PERINGATAN: firmware lama. Perintah VS/VSRATIO dan argumen\n' ...
                        'win_ms/tail VSWEEP memerlukan firmware v3.2 (unggah ulang .ino).\n']);
                end
            catch ME
                fprintf('Gagal membuka %s: %s\n', port, ME.message);
                s = [];
            end

        case 2
            if isempty(s), warnNoSerial(); else, say(s, 'SHOW'); end
            tampilSesi(S);

        case 3
            if isempty(s), warnNoSerial(); else, doZero(s); end

        case 4
            if isempty(s), warnNoSerial(); else, doCalX(s); end

        case 5
            if isempty(s), warnNoSerial(); else, doCalTh(s); end

        case 6
            S = doT0(s, S, sesiFile);
            sesi(S);

        case 7
            if isempty(s), warnNoSerial(); else, doT1(s, dataDir, S); end

        case 8
            if isempty(s), warnNoSerial(); else, doT2(s, dataDir); end

        case 9
            if isempty(s), warnNoSerial(); else, doT3(s, dataDir); end

        case 10
            if isempty(s), warnNoSerial(); else, doT4(s, dataDir); end

        case 11
            if isempty(s), warnNoSerial(); else, doT5(s, dataDir, S); end

        case 12
            if isempty(s), warnNoSerial(); else, doT6(s, dataDir); end

        case 13
            if isempty(s), warnNoSerial(); else, doT7(s, dataDir, false); end

        case 14
            if isempty(s), warnNoSerial(); else, doT7(s, dataDir, true); end

        case 15
            if isempty(s), warnNoSerial(); else, doT8(s, dataDir, S); end

        case 16
            doT9();

        case 17
            if isempty(s), warnNoSerial(); else, doC8(s, dataDir, S); end

        case 18
            S = muatSesi(sesiFile);
            sesi(S);
            tampilSesi(S);
            S = ubahSesi(S, sesiFile);
            sesi(S);

        case 19
            if isempty(s), warnNoSerial(); else, doMon(s, 10); end

        case 20
            if isempty(s), warnNoSerial(); else, doStop(s); end

        case 21
            if isempty(s)
                warnNoSerial();
            else
                fprintf(['\n  1. SQ   2. PRBS   3. PULSE\n' ...
                    '  4. RUN sapuan lama   5. RAMP lama   6. COAST satu pulsa\n' ...
                    '  7. Dorong tangan (lama)\n']);
                q = input('  Pilih: ');
                if q == 1, doSQ(s, dataDir); end
                if q == 2, doPRBS(s, dataDir); end
                if q == 3, doPulse(s, dataDir); end
                                if q == 4, doRunSweep(s, dataDir); end
                if q == 5, doRamp(s, dataDir); end
                if q == 6, doCoast(s, dataDir); end
                if q == 7, doHandPush(s, dataDir); end
            end

        case 22
            if ~isempty(s)
                clear s; s = [];
                fprintf('Serial diputus.\n');
            else
                fprintf('Serial memang belum terhubung.\n');
            end

        otherwise
            fprintf('Pilihan tidak dikenal.\n');
    end
end

if ~isempty(s)
    try
        writeline(s, 'X');
        pause(0.2);
    catch
    end
    clear s;
end
fprintf('Selesai.\n');


%% ===================== FUNGSI LOKAL =====================

function warnNoSerial()
fprintf('Serial belum terhubung. Pilih menu 1 dulu.\n');
end

function s = connectSerial(port, baud)
s = serialport(port, baud);
configureTerminator(s, "LF");
s.Timeout = 120;
pause(2.5);                 % ESP32 reset saat port dibuka
flush(s);
fprintf('Terhubung ke %s @ %d baud.\n', port, baud);
say(s, 'SHOW');
fprintf(['Setelah tersambung, menu 1 mencetak versi firmware. Firmware v3.2 ' ...
    'memerlukan perintah VS/VSRATIO dan argumen win_ms pada VSWEEP.\n']);
end

function say(s, cmd)
% Kirim perintah pendek dan tampilkan balasan sampai ~0.6 s.
flush(s);
writeline(s, cmd);
pause(0.15);
t0 = tic;
while toc(t0) < 0.6
    if s.NumBytesAvailable > 0
        disp(strtrim(readline(s)));
    else
        pause(0.02);
    end
end
end

function d = runExp(s, cmd, tag, dataDir)
% Kirim satu perintah percobaan, terima #BEGIN ... #END, simpan.
flush(s);
writeline(s, cmd);
fprintf('Menunggu data: %s\n', cmd);

hdr = "";
sumLines = strings(0, 1);
t0 = tic;
while true
    if toc(t0) > 180
        error('Timeout menunggu #BEGIN. Periksa koneksi/baud.');
    end
    if s.NumBytesAvailable == 0
        pause(0.01);
        continue;
    end
    ln = strtrim(readline(s));
    if startsWith(ln, '#BEGIN')
        hdr = ln;
        break;
    end
    if startsWith(ln, '#ERR')
        error('Firmware: %s', ln);
    end
    if startsWith(ln, '#SUM')
        sumLines(end+1, 1) = ln; %#ok<AGROW>
        fprintf('  %s\n', ln);
        continue;
    end
    if ~isempty(ln)
        disp(ln);
    end
end

h = parseHeader(hdr);
if isnan(h.fs) || isnan(h.xpc) || isnan(h.thpc)
    error('Header #BEGIN tidak lengkap: %s', hdr);
end
N = h.n;
if N < 2
    error('Firmware melaporkan n=%d (data kosong).', N);
end
if h.ncol ~= 4 && h.ncol ~= 5
    error('Header #BEGIN melaporkan ncol=%d; seharusnya 4 atau 5.', h.ncol);
end

raw = zeros(N, h.ncol);
for k = 1:N
    ln = readline(s);
    v = sscanf(ln, '%f,%f,%f,%f,%f');
    if numel(v) ~= h.ncol
        error('Data tidak lengkap pada sampel %d (%d dari %d kolom): "%s"', ...
            k, numel(v), h.ncol, ln);
    end
    raw(k, :) = v(1:h.ncol).';
end
ln = strtrim(readline(s));
if ~startsWith(ln, '#END')
    warning('Penutup #END tidak ditemukan: "%s"', ln);
end

d.t   = (0:N-1).' / h.fs;
d.u   = raw(:, 2) / 1000;                 % duty
d.xc  = raw(:, 3);
d.thc = raw(:, 4);
d.x   = (d.xc  - h.refx)  * h.xpc;
d.th  = (d.thc - h.refth) * h.thpc;
d.ncol = h.ncol;
if h.ncol == 5
    % Kolom ke-5 adalah tegangan suplai berbeban [V]; hanya muncul bila VS
    % diaktifkan di firmware. Protokol rev2.1 tidak memakainya (T12 dicabut).
    d.v = raw(:, 5) / 1000;
else
    d.v = [];
end

d.name = h.name;
d.cmd  = cmd;
d.tag  = tag;
d.fs   = h.fs;
d.xpc  = h.xpc;
d.thpc = h.thpc;
d.refx = h.refx;
d.refth = h.refth;
d.xok  = h.xok;
d.thok = h.thok;
d.overruns = h.overruns;
d.aborted  = h.aborted;
d.waktu = datestr(now, 'yyyy-mm-dd HH:MM:SS');
d.sum   = sumLines;

if ~d.xok || ~d.thok
    warning('Referensi belum valid saat rekaman (xok=%d, thok=%d).', d.xok, d.thok);
end

[base, matFile, csvFile] = saveData(d, tag, dataDir);
tulisMeta(d, base, dataDir);
fprintf('Data: %s | %.2f s @ %.0f Hz | overrun %d | aborted %d\n', ...
    h.name, N/h.fs, h.fs, h.overruns, h.aborted);
fprintf('Tersimpan:\n  %s\n  %s\n', matFile, csvFile);
fprintf('(base: %s)\n', base);

plotData(d);
end

function h = parseHeader(hdr)
h = struct('name', '', 'fs', NaN, 'n', 0, 'ncol', 4, 'xpc', NaN, 'thpc', NaN, ...
           'vsup', NaN, 'overruns', 0, 'aborted', 0, ...
           'refx', 0, 'refth', 0, 'xok', 1, 'thok', 1);
tok = regexp(hdr, '(\w+)=([-+\d.eE]+)', 'tokens');
for k = 1:numel(tok)
    key = tok{k}{1};
    val = str2double(tok{k}{2});
    if isfield(h, key)
        h.(key) = val;
    end
end
t = regexp(hdr, '#BEGIN\s+(\S+)', 'tokens');
if ~isempty(t)
    h.name = t{1}{1};
end
end

function [base, matFile, csvFile] = saveData(d, tag, dataDir)
stamp = datestr(now, 'yyyymmdd_HHMMSS_FFF');
base = sprintf('%s_%s', stamp, tag);
matFile = fullfile(dataDir, [base '.mat']);
csvFile = fullfile(dataDir, [base '.csv']);

save(matFile, 'd');

T = table(d.t, d.u, d.x, d.th, d.xc, d.thc, ...
    'VariableNames', {'t_s', 'u_duty', 'x_m', 'theta_rad', ...
                      'x_count', 'theta_count'});
if ~isempty(d.v)
    T.vsup_V = d.v;
end
writetable(T, csvFile);
end

function plotData(d)
figure('Name', sprintf('%s — %s', d.tag, d.name));
subplot(3, 1, 1);
plot(d.t, d.u, 'LineWidth', 1); grid on;
ylabel('u [duty]');
title(sprintf('%s (%s), fs = %.0f Hz', d.tag, d.name, d.fs));

subplot(3, 1, 2);
plot(d.t, d.x, 'LineWidth', 1); grid on;
ylabel('x [m]');

subplot(3, 1, 3);
plot(d.t, d.th, 'LineWidth', 1); grid on;
ylabel('\theta [rad]');
xlabel('t [s]');
end

function doZero(s)
fprintf('\n--- ZERO ---\n');
fprintf('Tempatkan cart di TENGAH rel dan pendulum DIAM MENGGANTUNG.\n');
input('Tekan Enter untuk ZERO...', 's');
say(s, 'ZERO');
end

function doCalX(s)
fprintf('\n--- Kalibrasi posisi cart ---\n');
fprintf('Letakkan cart di titik A (bebas), lalu tekan Enter.\n');
input('Enter untuk CALX1...', 's');
say(s, 'CALX1');
dist = input('Jarak geser terukur [m] (mis. 0.30): ');
if isempty(dist), dist = 0.30; end
fprintf('Geser cart sejauh %.4f m ke arah +x, lalu tekan Enter.\n', dist);
input('Enter untuk CALX2...', 's');
say(s, sprintf('CALX2 %.6f', dist));
end

function doCalTh(s)
fprintf('\n--- Kalibrasi sudut pendulum ---\n');
fprintf('Letakkan pendulum di sudut A, lalu tekan Enter.\n');
input('Enter untuk CALTH1...', 's');
say(s, 'CALTH1');
ang = input('Sudut putar terukur [deg] (mis. 70): ');
if isempty(ang), ang = 70; end
fprintf('Putar pendulum sebesar %.1f derajat, lalu tekan Enter.\n', ang);
input('Enter untuk CALTH2...', 's');
say(s, sprintf('CALTH2 %.3f', ang));
end

function doB(s, dataDir)
fprintf('\n--- T6: osilasi bebas pendulum (Jp, Tk, Bth, b2) ---\n');
fprintf('Amplitudo lepas menentukan CAKUPAN KECEPATAN yang teridentifikasi:\n');
fprintf('  lepas 10 deg -> theta_dot maks 1,2 rad/s (17%% dari 7 rad/s)\n');
fprintf('  lepas 15 deg -> 1,8 rad/s (26%%)\n');
fprintf('  lepas 60 deg -> 7,2 rad/s (103%%, mencakup seluruh rezim swing-up)\n');
fprintf('Karena itu pakai DUA amplitudo yang berjauhan: 60 deg untuk cakupan dan\n');
fprintf('10 deg untuk mengontrol bias redaman kuadratik (theta_dot^2).\n');
fprintf('Pasangan 8/15 derajat TIDAK memisahkan Tk dari Bth: rasio kerja viskos\n');
fprintf('terhadap Coulomb hanya berubah dari 0,10 ke 0,18.\n\n');
fprintf('Persiapan:\n');
fprintf('  * Kunci cart di TENGAH rel dengan klem kaku (lebih baik daripada\n');
fprintf('    menghubung-singkat motor).\n');
fprintf('  * Pastikan cart benar-benar tidak bergeser; bila |x| > 0,5 mm selama\n');
fprintf('    rekaman, model poros tetap tidak sah.\n');
fprintf('  * fs 500 Hz (36 s = batas memori 18000 sampel). Pada 60 deg seluruh\n');
fprintf('    peluruhan sampai 25%% amplitudo butuh ~33 s.\n\n');
input('Tekan Enter untuk ZERO (cart terkunci, pendulum menggantung)...', 's');
say(s, 'ZERO');
say(s, 'FS 500');
amps = input('Amplitudo lepas [deg], mis. [10 25 40 60 80] ([10 25 40 60 80]): ');
if isempty(amps), amps = [10 25 40 60 80]; end
rep = input('Ulangan per amplitudo (3): ');
if isempty(rep), rep = 3; end
dcap = input('Durasi rekam [s], maksimum 36 (30): ');
if isempty(dcap), dcap = 30; end
dcap = min(dcap, 36);

rows = nan(numel(amps) * rep, 5);   % [amp v_th_maks x_drift_mm n_ekstrem R2?]
k = 0;
for ia = 1:numel(amps)
    for j = 1:rep
        k = k + 1;
        fprintf('\n[A%d %d/%d] amplitudo %.0f deg, ulangan %d/%d\n', ...
            ia, ia, numel(amps), amps(ia), j, rep);
        fprintf('  Simpangkan pendulum %.0f derajat, tahan, lalu LEPAS tanpa\n', amps(ia));
        fprintf('  dorongan saat hitung mundur 3 s berjalan.\n');
        input('  Tekan Enter untuk mulai...', 's');
        tag = sprintf('T6_osilasi_A%02d_%d', round(amps(ia)), j);
        try
            d = runExp(s, sprintf('REC %.2f 3', dcap), tag, dataDir);
        catch ME
            fprintf('  Gagal: %s\n', ME.message);
            continue;
        end
        [vth, xdr, next] = metrikPendulum(d);
        rows(k, :) = [amps(ia), vth, 1e3*xdr, next, d.overruns];
        fprintf('  theta_dot maks = %.2f rad/s | |x| bergeser = %.2f mm | ekstrem = %d\n', ...
            vth, 1e3*xdr, next);
        if xdr > 0.5e-3
            fprintf(['  PERINGATAN: cart bergeser %.2f mm. Identifikasi poros tidak\n' ...
                '  sah bila cart tidak benar-benar terkunci. Kencangkan klem.\n'], 1e3*xdr);
        end
    end
end

ok = ~isnan(rows(:, 2));
fprintf('\nRingkasan T6:\n');
fprintf('%8s %12s %12s %10s\n', 'A0 [deg]', 'thd maks', '|x| mm', 'ekstrem');
for i = find(ok).'
    fprintf('%8.0f %12.2f %12.2f %10.0f\n', rows(i, 1), rows(i, 2), rows(i, 3), rows(i, 4));
end
if any(ok)
    T = table(rows(ok, 1), rows(ok, 2), rows(ok, 3), rows(ok, 4), ...
        'VariableNames', {'A0_deg', 'thd_maks_radps', 'x_drift_mm', 'n_ekstrem'});
    out = fullfile(dataDir, sprintf('b_amplitudo_%s.csv', datestr(now, 'yyyymmdd_HHMMSS')));
    writetable(T, out);
    fprintf('Ringkasan disimpan: %s\n', out);
end
fprintf(['\nLangkah berikutnya (di skrip analisis): fit [Jp, Bth, Tk] pada tiap\n' ...
    'rekaman dengan model penuh. Bth dari rekaman 60 deg dan 10 deg TIDAK akan\n' ...
    'sama persis (bias theta_dot^2 ~10%% pada 60 deg); laporkan rentangnya,\n' ...
    'bukan satu angka. Tk harus konsisten < 10%% antar amplitudo; bila tidak,\n' ...
    'ada torsi di luar poros (kabel, gesekan sensor, bantalan terlalu kencang).\n']);
end


function [vth, xdrift, next] = metrikPendulum(d)
% vth     : perkiraan |theta_dot| maksimum di titik terendah [rad/s]
% xdrift  : pergeseran cart sepanjang rekaman [m] (harus < 0,5 mm)
% next    : jumlah ekstrem sudut (puncak + lembah)
% theta_dot dihitung dari energi, bukan dari turunan: untuk lepasan dari diam,
% theta_dot_max^2 = 2*mgl*(1 - cos A0)/Jp. mgl dan Jp di bawah adalah nilai
% acuan kit (l = 0,16 m, Jp = 5,844e-3) dan hanya dipakai sebagai diagnostik
% cakupan kecepatan, bukan sebagai parameter hasil identifikasi.
mglRef = 0.175 * 9.81 * 0.160;
JpRef  = 5.844e-3;
dt = 1 / d.fs;
th = movmean(d.th, 5);
dth = gradient(th, dt);
ip = find(diff(sign(dth)) ~= 0);
next = numel(ip);
thc = th - mean(th(end - min(end, round(2*d.fs)):end));   % buang offset nol
A0 = max(abs(thc));
vth = NaN;
if A0 > 0
    vth = sqrt(2 * mglRef * (1 - cos(min(A0, pi))) / JpRef);
end
xdrift = max(d.x) - min(d.x);
end

function doSQ(s, dataDir)
fprintf('\n--- Langkah C1/C2: gelombang persegi ---\n');
fprintf('C1: pendulum TERIKAT di theta=0.  C2: run 1 tanpa pendulum,\n');
fprintf('run 2 dengan pendulum terikat. Rel waterpass, cart di tengah.\n');
input('Tekan Enter untuk ZERO...', 's');
say(s, 'ZERO');
amp = input('Duty (0.15): ');
if isempty(amp), amp = 0.15; end
T = input('Periode [s] (1.5): ');
if isempty(T), T = 1.5; end
cyc = input('Jumlah siklus (6): ');
if isempty(cyc), cyc = 6; end
tag = input('Tag file (C_SQ): ', 's');
if isempty(tag), tag = 'C_SQ'; end
runExp(s, sprintf('SQ %.3f %.3f %d', amp, T, cyc), tag, dataDir);
end

function doPRBS(s, dataDir)
fprintf('\n--- Langkah C3: PRBS ---\n');
fprintf('Pendulum BEBAS di posisi downward, cart di tengah rel.\n');
input('Tekan Enter untuk ZERO...', 's');
say(s, 'ZERO');
amp = input('Duty (0.12): ');
if isempty(amp), amp = 0.12; end
bit = input('Bit time [s] (0.2): ');
if isempty(bit), bit = 0.2; end
dur = input('Durasi PRBS [s] (15): ');
if isempty(dur), dur = 15; end
runExp(s, sprintf('PRBS %.3f %.3f %.2f', amp, bit, dur), 'C_PRBS', dataDir);
end

function doPulse(s, dataDir)
fprintf('\n--- Cek tanda ---\n');
fprintf('Pendulum menggantung, cart di tengah, tangan jauh dari kit.\n');
input('Tekan Enter untuk ZERO + PULSE +0.20 selama 0.3 s...', 's');
say(s, 'ZERO');
runExp(s, 'PULSE 0.20 0.3 2', 'cek_tanda', dataDir);
end

function doRunSweep(s, dataDir)
fprintf('\n--- Uji A: sapuan duty tinggi (RUN) ---\n');
fprintf('Tujuan: v_ss dan a(0) pada duty 0,9-1,0. Data C2 berhenti di |u|=0,9,\n');
fprintf('jadi gaya pada duty penuh selama ini hanya ekstrapolasi linier.\n\n');
fprintf('Persiapan:\n');
fprintf('  * Bandul DILEPAS atau DIKLEM (jangan dibiarkan bebas).\n');
fprintf('  * Rel waterpass; tangan jauh dari rel saat run dimulai.\n');
fprintf('  * Skrip mengatur XLIM 0,12 m dan UMAX sesuai level duty.\n');
fprintf('  * Tiap run: taruh cart di UJUNG rel yang BERLAWANAN dengan arah gerak.\n');
fprintf('    (duty positif menggerakkan cart ke -x, jadi mulai dari ujung +x).\n\n');
sgn = input('Arah uji (+1 duty positif, -1 duty negatif) (1): ');
if isempty(sgn), sgn = 1; end
lev = input('Level |duty| (0.7:0.1:1.0): ');
if isempty(lev), lev = [0.7 0.8 0.9 1.0]; end
dur = input('Durasi tiap run [s] (0.70): ');
if isempty(dur), dur = 0.70; end
tg = input('Tag awalan (UJI_RUN): ', 's');
if isempty(tg), tg = 'UJI_RUN'; end

rows = nan(numel(lev), 5);      % [duty v_ss v_peak a0 xpp]
for k = 1:numel(lev)
    fprintf('\n[%d/%d] duty = %.2f\n', k, numel(lev), lev(k));
    input('  Taruh cart di ujung rel, lalu Enter...', 's');
    say(s, sprintf('UMAX %.2f', max(lev(k), 0.05)));
    say(s, 'XLIM 0.12');
    say(s, 'ZERO');
    try
        d = runExp(s, sprintf('RUN %.3f %.2f', sgn*lev(k), dur), ...
            sprintf('%s_%0.2f', tg, lev(k)), dataDir);
    catch ME
        fprintf('  Gagal: %s\n', ME.message);
        continue;
    end
    vss = vfit(d, 0.50, 0.90);
    vpk = vpeak(d);
    a0  = aInit(d, 0.12);
    xpp = max(d.x) - min(d.x);
    rows(k, :) = [lev(k), abs(vss), vpk, a0, xpp];
    fprintf('  v_ss = %.3f m/s | v_puncak = %.3f | a(0) = %.2f m/s^2 | x = %.0f mm | aborted = %d\n', ...
        vss, vpk, a0, 1e3*xpp, d.aborted);
end

ok = ~isnan(rows(:, 2));
fprintf('\nRingkasan sapuan duty (v dalam m/s, a dalam m/s^2):\n');
fprintf('%6s %9s %9s %9s %8s\n', 'duty', 'v_ss', 'v_puncak', 'a(0)', 'x_mm');
for k = find(ok).'
    fprintf('%6.2f %9.3f %9.3f %9.2f %8.0f\n', rows(k, 1), rows(k, 2), ...
        rows(k, 3), rows(k, 4), 1e3*rows(k, 5));
end
if any(ok)
    T = table(rows(ok, 1), rows(ok, 2), rows(ok, 3), rows(ok, 4), 1e3*rows(ok, 5), ...
        'VariableNames', {'duty', 'v_ss_mps', 'v_peak_mps', 'a0_mps2', 'x_pp_mm'});
    out = fullfile(dataDir, sprintf('uji_runsweep_%s.csv', datestr(now, 'yyyymmdd_HHMMSS')));
    writetable(T, out);
    fprintf('Ringkasan disimpan: %s\n', out);
end
fprintf(['\nTafsir: kalau v_ss(1,00) jauh di atas 0,30 m/s atau a(0) jauh di atas\n' ...
    '3,2 m/s^2, maka Fk = 3,94 N dan ku = 5,47 N/duty terlalu pesimistis dan\n' ...
    'batas kelayakan swing-up harus dihitung ulang.\n']);
end


function doRamp(s, dataDir)
fprintf('\n--- Uji B: ramp terekam (RAMP) ---\n');
fprintf('Tujuan: breakaway per arah, TEREKAM.\n');
fprintf('Breakaway adalah Fs; selisih +x dan -x menunjukkan gesekan asimetris.\n\n');
fprintf('Bandul DILEPAS atau DIKLEM. Rel waterpass.\n\n');
dmax = input('Duty maksimum ramp (0.80): ');
if isempty(dmax), dmax = 0.80; end
rate = input('Rate ramp [duty/s] (0.05): ');
if isempty(rate), rate = 0.05; end
fprintf('Ramp %.3f duty/s sampai %.2f duty (%.1f s per arah).\n', rate, dmax, dmax/rate);
say(s, 'UMAX 1.0');
res = nan(2, 3);                % [u_break jmp_mm t_break]
for j = 1:2
    dirn = 3 - 2*j;             % +1 lalu -1
    fprintf('\nArah %+d: taruh cart di TENGAH rel, lalu Enter...\n', dirn);
    input('  ...', 's');
    say(s, 'XLIM 0.12');
    say(s, 'ZERO');
    try
        d = runExp(s, sprintf('RAMP %d %.3f %.3f', dirn, dmax, rate), ...
            sprintf('UJI_RAMP_%+d', dirn), dataDir);
    catch ME
        fprintf('  Gagal: %s\n', ME.message);
        continue;
    end
    [ub, tb, jmp] = breakaway(d);
    res(j, :) = [ub, 1e3*jmp, tb];
    fprintf('  u_break = %.4f duty (t = %.2f s), lompatan 50 ms pertama = %.2f mm\n', ub, tb, 1e3*jmp);
end
fprintf('\nRingkasan breakaway:\n');
fprintf('  arah +1: u = %.4f duty\n', res(1, 1));
fprintf('  arah -1: u = %.4f duty\n', res(2, 1));
fprintf('  asimetri = %.4f duty (%.2f N bila ku = 5,47 N/duty)\n', ...
    abs(res(1, 1) - res(2, 1)), 5.47 * abs(res(1, 1) - res(2, 1)));
end


function doPulses(s, dataDir)
fprintf('\n--- Uji C: pulsa pendek (PULSES) ---\n');
fprintf('Tujuan: apakah impuls MEMECAH stiction ketika gaya rata-rata di bawah Fs.\n');
fprintf('Ini rezim yang dipakai PDM di pengendali; model gesekan kontinu\n');
fprintf('memprediksi cart tidak bergerak sama sekali.\n\n');
fprintf('Bandul DILEPAS atau DIKLEM. Rel waterpass.\n\n');
% Matriks protokol: ton 10..50 ms, toff 80 ms, duty 1,0 (T7 butir 2).
tons = [10 15 20 30 50];
cfg  = [ones(numel(tons), 1), tons(:), 80 * ones(numel(tons), 1)];
dur = input('Durasi tiap run [s] (4.0): ');
if isempty(dur), dur = 4.0; end
S = sesi();
say(s, 'UMAX 1.0');
say(s, sprintf('XLIM %.3f', xlimUjung(S)));
rows = nan(size(cfg, 1), 5);    % [duty q v_mean dx_mm n_pulsa]
for k = 1:size(cfg, 1)
    fprintf('\n[%d/%d] duty %.2f, ton %d ms, toff %d ms\n', k, size(cfg, 1), ...
        cfg(k, 1), cfg(k, 2), cfg(k, 3));
    input('  Taruh cart di UJUNG rel, lalu Enter...', 's');
    say(s, 'ZERO');
    try
        d = runExp(s, sprintf('PULSES %.3f %d %d %.2f', cfg(k, 1), cfg(k, 2), cfg(k, 3), dur), ...
            sprintf('UJI_PULSES_%02d_%02d', cfg(k, 2), cfg(k, 3)), dataDir);
    catch ME
        fprintf('  Gagal: %s\n', ME.message);
        continue;
    end
    q  = cfg(k, 2) / (cfg(k, 2) + cfg(k, 3));
    vb = meanVel(d, 0.40, 0.95);
    dx = d.x(end) - d.x(1);
    np = max(1, floor(dur * 1000 / (cfg(k, 2) + cfg(k, 3))));
    rows(k, :) = [cfg(k, 1), q, vb, 1e3*dx, np];
    fprintf('  q = %.2f | v_rata = %.3f m/s | dx = %.1f mm (%d pulsa, %.2f mm/pulsa)\n', ...
        q, vb, 1e3*dx, np, 1e3*dx/np);
end
fprintf('\nRingkasan pulsa pendek:\n');
fprintf('%6s %6s %10s %10s %8s\n', 'duty', 'q', 'v_rata', 'dx_mm', 'pulsa');
for k = 1:size(rows, 1)
    if ~isnan(rows(k, 3))
        fprintf('%6.2f %6.2f %10.3f %10.1f %8d\n', rows(k, 1), rows(k, 2), ...
            rows(k, 3), rows(k, 4), rows(k, 5));
    end
end
fprintf(['\nTafsir: bila cart bergerak pada q = 0,20 dengan duty 1,0 (gaya rata-rata\n' ...
    '1,1 N, jauh di bawah Fs = 3,9 N), maka stiction TIDAK menghalangi aktuasi\n' ...
    'impuls dan model gesekan kontinu kita terlalu pesimistis.\n']);
end


function doPDMcompare(s, dataDir)
fprintf('\n--- Uji D: PDM vs duty kontinu ---\n');
fprintf('Tujuan: memvalidasi asumsi aktuator pengendali, yaitu pulsa penuh\n');
fprintf('100 Hz dengan fraksi q menghasilkan gaya rata-rata yang sama dengan\n');
fprintf('duty kontinu q.\n\n');
fprintf('Bandul DILEPAS atau DIKLEM. Rel waterpass.\n\n');
fprintf(['Bandingkan hanya pada q di atas breakaway (>= 0,70). Di bawah itu\n' ...
    'duty kontinu tidak menggerakkan cart sehingga rasio tidak terdefinisi.\n']);
qs = input('Fraksi q (mis. [0.75 0.85 1.00]): ');
if isempty(qs), qs = [0.75 0.85 1.00]; end
freq = input('Frekuensi PDM [Hz] (100): ');
if isempty(freq), freq = 100; end
dur = input('Durasi tiap run [s] (2.0): ');
if isempty(dur), dur = 2.0; end
S = sesi();
say(s, 'UMAX 1.0');
say(s, sprintf('XLIM %.3f', xlimUjung(S)));
rows = nan(numel(qs), 3);       % [q v_pdm v_kontinu]
for k = 1:numel(qs)
    fprintf('\n[%d/%d] q = %.2f\n', k, numel(qs), qs(k));
    input('  PDM: taruh cart di TENGAH rel, lalu Enter...', 's');
    say(s, 'ZERO');
    try
        d1 = runExp(s, sprintf('PDM %.3f %.1f %.2f', qs(k), freq, dur), ...
            sprintf('UJI_PDM_q%0.2f', qs(k)), dataDir);
    catch ME
        fprintf('  Gagal PDM: %s\n', ME.message);
        continue;
    end
    input('  RUN kontinu: taruh cart di TENGAH rel lagi, lalu Enter...', 's');
    say(s, 'ZERO');
    try
        d2 = runExp(s, sprintf('RUN %.3f %.2f', qs(k), dur), ...
            sprintf('UJI_REF_q%0.2f', qs(k)), dataDir);
    catch ME
        fprintf('  Gagal RUN: %s\n', ME.message);
        continue;
    end
    v1 = meanVel(d1, 0.40, 0.95);
    v2 = meanVel(d2, 0.40, 0.95);
    rows(k, :) = [qs(k), v1, v2];
    fprintf('  v(PDM q=%.2f @%.0f Hz) = %.3f m/s | v(RUN duty %.2f) = %.3f m/s | rasio %.2f\n', ...
        qs(k), freq, v1, qs(k), v2, v1/max(abs(v2), 1e-6));
end
fprintf('\nRingkasan PDM vs kontinu (rasio = v_PDM / v_RUN):\n');
fprintf('%6s %10s %12s %8s\n', 'q', 'v_PDM', 'v_kontinu', 'rasio');
for k = 1:size(rows, 1)
    if ~isnan(rows(k, 2))
        fprintf('%6.2f %10.3f %12.3f %8.2f\n', rows(k, 1), rows(k, 2), rows(k, 3), ...
            rows(k, 2)/max(abs(rows(k, 3)), 1e-6));
    end
end
fprintf(['\nTafsir: rasio ~1 berarti peta q -> gaya rata-rata pengendali sah.\n' ...
    'Rasio < 1 berarti PDM kurang efektif (stiction/coast) dan gaya harus\n' ...
    'dikalibrasi naik.\n']);
end


function doCoast(s, dataDir)
fprintf('\n--- Uji E: coast-down (COAST) ---\n');
fprintf('Tujuan: gesekan sebagai fungsi kecepatan. Satu pulsa lalu motor bebas;\n');
fprintf('profil perlambatan memberi Fk dan beq pada kecepatan yang lebih tinggi\n');
fprintf('daripada data C2 (yang berhenti di 0,29 m/s).\n\n');
fprintf('Bandul DILEPAS atau DIKLEM. Rel waterpass.\n\n');
duty = input('Duty pulsa (1.0): ');
if isempty(duty), duty = 1.0; end
ton = input('Lama pulsa [ms] (250): ');
if isempty(ton), ton = 250; end
rec = input('Durasi rekam [s] (4.0): ');
if isempty(rec), rec = 4.0; end
input('Taruh cart di TENGAH rel, lalu Enter...', 's');
say(s, sprintf('UMAX %.2f', max(duty, 0.05)));
say(s, 'XLIM 0.12');
say(s, 'ZERO');
d = runExp(s, sprintf('COAST %.3f %d %.2f', duty, round(ton), rec), 'UJI_coast', dataDir);
Mp = input('Massa total Mp [kg] (0.495): ');
if isempty(Mp), Mp = 0.495; end
ok = ~isempty(d.v);
if ok
    fprintf('\nTegangan suplai selama run: rata-rata %.2f V, minimum %.2f V.\n', ...
        mean(d.v), min(d.v));
    fprintf(['Bila minimum jauh di bawah rata-rata pada saat duty aktif, penyebab\n' ...
        'gaya aktuator hilang (laporan analisis 3.4) terbukti dan ku harus diukur\n' ...
        'pada tegangan berbeban.\n']);
end
f = fitCoastRun(d, Mp);
if isempty(f)
    fprintf('Fit gagal: segmen bebas terlalu pendek. Perpanjang pulsa atau pakai T4.\n');
else
    fprintf('\nFit fase bebas (x(t), bukan turunan kedua):\n');
    fprintf('  beq = %.3f N.s/m   Fk = %.3f N   tau = %.3f s   R^2 = %.4f\n', ...
        f.beq, f.Fk, f.tau, f.R2);
    fprintf('  v0 = %.3f m/s | sampel terpakai = %d\n', f.v0meas, f.n);
    if f.hitBound
        fprintf(['  PERINGATAN: satu parameter menempel di batas. Periksa apakah\n' ...
            '  segmen bebas benar-benar dimulai saat motor dilepas.\n']);
    end
end
% Diagnostik: perlambatan vs kecepatan (hanya untuk melihat bentuknya, BUKAN
% untuk menentukan parameter - turunan kedua terlalu berderau).
vs = gradient(movmean(d.x, 5), 1 / d.fs);
as = gradient(movmean(vs, 9), 1 / d.fs);
figure('Name', 'Uji E: gesekan vs kecepatan');
plot(abs(vs), abs(as), '.', 'MarkerSize', 6); grid on; hold on;
m = abs(d.u) < 0.02 & abs(vs) > 0.02;
if nnz(m) > 10 && ~isempty(f)
    vv = linspace(0, max(abs(vs(m))), 20);
    plot(vv, (f.beq*vv + f.Fk)/Mp, 'r-', 'LineWidth', 1.5);
    legend('data', 'model hasil fit x(t)', 'Location', 'northwest');
end
xlabel('|v| [m/s]'); ylabel('|a| [m/s^2]');
title('Perlambatan saat motor mati');
fprintf(['\nCatatan: beq dari satu peluruhan pendek tetap BATAS ATAS koefisien\n' ...
    'viskos, karena setiap penyimpangan bentuk gesekan diserap ke beq.\n' ...
    'Untuk memisahkan Fk dan beq dengan benar, jalankan T1/T4 (sapuan v0).\n']);
end


function doCoastSweep(s, dataDir)
% Sapuan panjang pulsa untuk T4 (COAST).
% Tujuan: banyak titik perlambatan pada rentang kecepatan lebih lebar dan
% dengan ulangan, agar bx dapat diidentifikasi. Parameter TIDAK difit di
% sini; fitting dilakukan terpisah setelah data terkumpul.
nmCmd = 'COAST';  tagPre = 'T4_coast';
fprintf('\n--- T4: sapuan COAST (pulsa lalu motor bebas) ---\n');
fprintf('Fase lambat memakai motor terbuka (EN=0): redaman = b_x saja.\n\n');
fprintf('Persiapan: pendulum DILEPAS/diklem, rel waterpass, cart mulai di ujung\n');
fprintf('rel yang berlawanan dengan arah gerak. Uji satu kali dulu untuk memastikan\n');
fprintf('cart tidak menabrak ujung rel sebelum pulsa selesai.\n\n');
fprintf(['Rentang kecepatan menentukan apakah beq dapat dipisahkan dari Fk.\n' ...
    'Pada v0 = 0,42 m/s gaya viskos hanya 15-19%% gaya Coulomb; untuk 50/50\n' ...
    'perlu v = 2,3 m/s yang tidak mungkin di rel 0,275 m. Karena itu pakai\n' ...
    'ton sepanjang mungkin yang masih muat: 120..600 ms, bukan berhenti di 300.\n' ...
    'Pulsa panjang butuh jarak: v0 = 0,6 m/s menempuh ~85 mm (pulsa + coast).\n' ...
    'Mulai dari UJUNG rel dan set XLIM mendekati panjang rel.\n\n']);

duty = input('Duty pulsa (1.0): ');
if isempty(duty), duty = 1.0; end
tons = input('Panjang pulsa [ms], mis. [300 400 500 600]: ');
if isempty(tons), tons = [300 400 500 600]; end
rep  = input('Ulangan per titik (2): ');
if isempty(rep), rep = 2; end
recDef = 2.5;
rec  = input(sprintf('Durasi rekam tiap run [s] (%.1f): ', recDef));
if isempty(rec), rec = recDef; end
sgn  = input('Arah pulsa (+1 atau -1) (1): ');
if isempty(sgn), sgn = 1; end
S    = sesi();
xlm  = input(sprintf('XLIM [m] (%.3f = S - 0.02): ', xlimUjung(S)));
if isempty(xlm), xlm = xlimUjung(S); end
Mp   = input(sprintf('Massa total Mp [kg] (%.3f): ', getf(S, 'Mp', 0.495)));
if isempty(Mp), Mp = getf(S, 'Mp', 0.495); end

say(s, sprintf('UMAX %.2f', max(abs(duty), 0.05)));
say(s, sprintf('XLIM %.3f', xlm));

n = numel(tons) * rep;
baris = nan(n, 7);            % [ton v0 jarak t_berhenti aborted beq Fk]
k = 0;
for it = 1:numel(tons)
    for j = 1:rep
        k = k + 1;
        fprintf('\n[%d/%d] ton = %d ms, ulangan %d/%d\n', k, n, round(tons(it)), j, rep);
        input('  Taruh cart di ujung rel, lalu Enter...', 's');
        say(s, 'ZERO');
        cmd = sprintf('%s %.3f %d %.2f', nmCmd, sgn*abs(duty), round(tons(it)), rec);
        tag = sprintf('%s_%03dms_%d', tagPre, round(tons(it)), j);
        try
            d = runExp(s, cmd, tag, dataDir);
        catch ME
            fprintf('  Gagal: %s\n', ME.message);
            continue;
        end
        [v0, dx, tb] = metrikCoast(d);
        f = fitCoastRun(d, Mp);
        if isempty(f), f = struct('beq', NaN, 'Fk', NaN, 'R2', NaN); end
        baris(k, :) = [tons(it), v0, 1e3*dx, tb, d.aborted, f.beq, f.Fk];
        if d.aborted, suf = ' | ABORT'; else, suf = ''; end
        fprintf('  v0 = %.3f m/s | jarak = %6.1f mm | t = %.3f s | beq = %5.2f Fk = %.2f (R2 %.2f)%s\n', ...
            v0, 1e3*dx, tb, f.beq, f.Fk, f.R2, suf);
    end
end

ok = ~isnan(baris(:, 2));
if any(ok)
    T = table(baris(ok,1), baris(ok,2), baris(ok,3), baris(ok,4), baris(ok,5), ...
        baris(ok,6), baris(ok,7), ...
        'VariableNames', {'ton_ms','v0_mps','jarak_berhenti_mm','t_berhenti_s', ...
                          'aborted','beq_Ns_m','Fk_N'});
    out = fullfile(dataDir, sprintf('%s_sweep_%s.csv', lower(tagPre), ...
        datestr(now, 'yyyymmdd_HHMMSS')));
    writetable(T, out);
    fprintf('\nRingkasan disimpan: %s\n', out);
    fprintf('%6s %10s %12s %10s %8s %8s\n', 'ton', 'v0 [m/s]', 'jarak [mm]', ...
        't [s]', 'beq', 'Fk');
    for i = 1:size(T, 1)
        fprintf('%6d %10.3f %12.1f %10.3f %8.2f %8.2f\n', T.ton_ms(i), T.v0_mps(i), ...
            T.jarak_berhenti_mm(i), T.t_berhenti_s(i), T.beq_Ns_m(i), T.Fk_N(i));
    end
    trenBeq(T.ton_ms, T.v0_mps, T.beq_Ns_m, T.Fk_N);
    fprintf(['\nCatatan: angka beq/Fk di atas adalah hasil fit PER RUN pada x(t).\n' ...
        'Fit final (COAST + HOLD + VSWEEP bersama) dilakukan di skrip\n' ...
        'analisis. Yang harus diperiksa di sini hanya TREN beq terhadap v0.\n']);
else
    fprintf('Tidak ada data sah.\n');
end
fprintf(['\nUMAX/XLIM tersimpan di Preferences. Kirim DEFAULTS (atau UMAX 0.6 dan\n' ...
    'XLIM 0.20) setelah selesai agar pengukuran lain tidak terpotong.\n']);
end


function doHoldSweep(s, dataDir)
% Uji T3: duty minimum yang masih MEMPERTAHANKAN gerak (Fk/ku).
% Terpisah dari breakaway (Fs/ku), sehingga memisahkan Fk dari Fs tanpa
% coast-down dan tanpa menurunkan posisi dua kali.
fprintf('\n--- Uji T3: duty pertahankan gerak (HOLD) ---\n');
fprintf('Gagasan: setelah cart LEPAS dari stiction, TURUNKAN duty. Bila duty tahan\n');
fprintf('masih menggerakkan cart, maka ku*u_tahan > Fk + beq*v. Batas antara\n');
fprintf('"masih bergerak" dan "berhenti" adalah u_sustain = Fk/ku, terpisah dari\n');
fprintf('breakaway u_break = Fs/ku. Selisih keduanya adalah stiction.\n');
fprintf('Prediksi: u_sustain sekitar 0,68; grid 0,55-0,75 duty.\n\n');
fprintf('PENTING: pakai t1 pendek. Bila u_tahan di atas u_sustain cart\n');
fprintf('MENGAKSELERASI, jadi jarak membengkak cepat. Dengan t1 = 0,15 s dan\n');
fprintf('t2 = 0,40 s jarak total masih sekitar 0,1 m. Mulai dari UJUNG rel,\n');
fprintf('lalu ZERO di sana.\n\n');

uAwal = input('Duty fase breakaway (0.80): ');
if isempty(uAwal), uAwal = 0.80; end
t1 = input('Lama fase breakaway [s] (0.15): ');
if isempty(t1), t1 = 0.15; end
ut = input('Duty tahan yang diuji, mis. 0.55:0.02:0.75: ');
if isempty(ut), ut = 0.55:0.02:0.75; end
t2 = input('Lama fase tahan [s] (0.40): ');
if isempty(t2), t2 = 0.40; end
rep = input('Ulangan per titik (2): ');
if isempty(rep), rep = 2; end
sgn = input('Arah (+1 atau -1) (1): ');
if isempty(sgn), sgn = 1; end
S = sesi();
xlm = input('XLIM [m] (0.15; fase tahan dapat mempercepat cart): ');
if isempty(xlm), xlm = 0.15; end
ku  = input(sprintf('ku [N/duty] (%.3f): ', getf(S, 'ku', 5.67)));
if isempty(ku), ku = getf(S, 'ku', 5.67); end

say(s, sprintf('UMAX %.2f', max(abs(uAwal), 0.05)));
say(s, sprintf('XLIM %.3f', xlm));

n = numel(ut) * rep;
baris = nan(n, 5);          % [u_tahan v_awal v_akhir rasio aborted]
k = 0;
for it = 1:numel(ut)
    for j = 1:rep
        k = k + 1;
        fprintf('\n[%d/%d] u_tahan = %.3f, ulangan %d/%d\n', k, n, ut(it), j, rep);
        input('  Taruh cart di ujung rel, lalu Enter...', 's');
        say(s, 'ZERO');
        cmd = sprintf('HOLD %.3f %.3f %.3f %.2f', sgn*uAwal, t1, sgn*ut(it), t2);
        tag = sprintf('T3_hold_%0.2f_%d', ut(it), j);
        try
            d = runExp(s, cmd, tag, dataDir);
        catch ME
            fprintf('  Gagal: %s\n', ME.message);
            continue;
        end
        [va, vb, st] = metrikHold(d, t1, t2);
        baris(k, :) = [ut(it), va, vb, vb/max(abs(va), 1e-9), d.aborted];
        fprintf('  v_awal = %+.3f m/s | v_akhir = %+.3f m/s | %s%s\n', ...
            va, vb, st, ternaryS(d.aborted, ' | ABORT', ''));
    end
end

ok = ~isnan(baris(:, 1));
if ~any(ok)
    fprintf('Tidak ada data sah.\n');
    return;
end
T = table(baris(ok,1), baris(ok,2), baris(ok,3), baris(ok,4), baris(ok,5), ...
    'VariableNames', {'u_tahan','v_awal_mps','v_akhir_mps','rasio','aborted'});
out = fullfile(dataDir, sprintf('uji_hold_%s.csv', datestr(now, 'yyyymmdd_HHMMSS')));
writetable(T, out);

fprintf('\nRingkasan HOLD (gerak = |v_akhir| > 5 mm/s):\n');
fprintf('%9s %10s %10s %9s %10s\n', 'u_tahan', 'v_awal', 'v_akhir', 'rasio', 'status');
for i = 1:size(T, 1)
    if abs(T.v_akhir_mps(i)) < 5e-3
        st = 'berhenti';
    elseif abs(T.rasio(i)) < 0.6
        st = 'dekat batas';
    else
        st = 'bergerak';
    end
    fprintf('%9.3f %10.3f %10.3f %9.2f %10s\n', T.u_tahan(i), T.v_awal_mps(i), ...
        T.v_akhir_mps(i), T.rasio(i), st);
end

% u_sustain: titik tengah antara u_tahan terbesar yang BERHENTI dan
% u_tahan terkecil yang BERGERAK, pada grid yang diuji.
ug = unique(T.u_tahan);
uStop = -Inf; uMove = Inf;
for i = 1:numel(ug)
    m = T.u_tahan == ug(i);
    vEnd = mean(abs(T.v_akhir_mps(m)));
    if vEnd < 5e-3
        uStop = max(uStop, ug(i));
    else
        uMove = min(uMove, ug(i));
    end
end
fprintf('\n');
if isfinite(uMove) && isfinite(uStop)
    uSus = 0.5 * (uMove + uStop);
    fprintf('u_sustain ~ %.3f duty (antara %.3f berhenti dan %.3f bergerak)\n', ...
        uSus, uStop, uMove);
    fprintf('Fk = ku*u_sustain = %.2f N (ku = %.3f N/duty)\n', ku * uSus, ku);
    fprintf('Bandingkan dengan Fk dari coast-down (T4). Selisih > 20%%\n');
    fprintf('berarti F(v) tidak datar di dekat nol (Stribeck) atau ada offset.\n');
    if ~isfinite(uStop) || uStop <= 0
        fprintf(['PERINGATAN: tidak ada titik yang berhenti. Semua u_tahan yang\n' ...
            'diuji masih menggerakkan cart. Turunkan rentang u_tahan.\n']);
    end
    if ~isfinite(uMove) || uMove > 10
        fprintf(['PERINGATAN: tidak ada titik yang bergerak. Semua u_tahan yang\n' ...
            'diuji menghentikan cart. Naikkan rentang u_tahan.\n']);
    end
else
    fprintf('u_sustain belum dapat ditentukan: perlebar rentang u_tahan.\n');
end
fprintf('Ringkasan disimpan: %s\n', out);
end


function [va, vb, status] = metrikHold(d, t1, t2)
% Kecepatan rata-rata pada awal dan akhir fase tahan.
lead = 0.2;
fs = d.fs;
i0 = round((lead + t1) * fs) + 1;
i1 = min(numel(d.t), round((lead + t1 + t2) * fs));
if i0 + 8 > i1
    va = NaN; vb = NaN; status = 'data pendek';
    return;
end
nSeg = max(5, round(0.2 * (i1 - i0)));
segA = i0:min(i1, i0 + nSeg);
segB = max(i0, i1 - nSeg):i1;
va = (d.x(segA(end)) - d.x(segA(1))) / (d.t(segA(end)) - d.t(segA(1)));
vb = (d.x(segB(end)) - d.x(segB(1))) / (d.t(segB(end)) - d.t(segB(1)));
if abs(vb) < 5e-3
    status = 'berhenti';
elseif abs(va) > 1e-4 && abs(vb / va) < 0.6
    status = 'melambat';
else
    status = 'bergerak';
end
end


function doVsweep(s, dataDir)
% Uji T1: duty tunak pada kecepatan tetap. Pada keadaan tunak
%   ku*u = beq*v + Fk   ->  regresi |u| terhadap |v| memberi beq dan Fk.
% Tidak perlu menurunkan posisi (sumber derau terbesar pada uji gesekan),
% dan hasilnya adalah kurva F(v) titik demi titik, bukan satu pasangan hasil
% fit peluruhan.
fprintf('\n--- Uji T1: kecepatan tetap (VSWEEP) ---\n');
fprintf('Cart ditahan pada kecepatan tetap oleh pengendali PI di firmware. Pada\n');
fprintf('keadaan tunak, duty rata-rata memenuhi ku*u = beq*v + Fk. Regresi u\n');
fprintf('terhadap v memberi beq (kemiringan) dan Fk (intersep) TANPA diferensiasi.\n\n');
fprintf(['Setpoint rendah (0,02-0,08 m/s) paling berharga: di situlah coast-down\n' ...
    'tidak punya daya pisah sama sekali dan di situlah Stribeck berada. Pakai\n' ...
    'setpoint rendah di sini, sapuan COAST (T4) untuk kecepatan tinggi.\n\n']);
fprintf(['Jarak: v*dur harus < XLIM. Pada 0,05 m/s selama 4 s = 0,20 m, jadi\n' ...
    'ZERO di UJUNG rel dan XLIM ~0,25. Percobaan akan terpotong bila tidak.\n\n']);
fprintf('Pendulum DILEPAS/diklem. Rel waterpass.\n\n');

S = sesi();
vs  = input('Setpoint |v| [m/s], mis. [0.02 0.03 0.05 0.08]: ');
if isempty(vs), vs = [0.02 0.03 0.05 0.08]; end
dur = input('Durasi tiap run [s] (4): ');
if isempty(dur), dur = 4; end
bias = input('Duty bias / breakaway [duty] (0.70): ');
if isempty(bias), bias = 0.70; end
kp  = input('Gain proporsional kp [duty/(m/s)] (1.0): ');
if isempty(kp), kp = 1.0; end
ki  = input('Gain integral ki [duty/(m/s)/s] (2.0): ');
if isempty(ki), ki = 2.0; end
rep = input('Ulangan per titik (2): ');
if isempty(rep), rep = 2; end
sgn = input('Arah (+1 atau -1) (1): ');
if isempty(sgn), sgn = 1; end
xlm = input(sprintf('XLIM [m] (%.3f = S - 0.02): ', xlimUjung(S)));
if isempty(xlm), xlm = xlimUjung(S); end
ku  = input(sprintf('ku [N/duty] (%.3f): ', getf(S, 'ku', 5.67)));
if isempty(ku), ku = getf(S, 'ku', 5.67); end
win = input('Jendela kecepatan [ms] (40 untuk v <= 0.03, selain itu 20): ');
if isempty(win), win = 20; end

say(s, 'UMAX 1.0');
say(s, sprintf('XLIM %.3f', xlm));

n = numel(vs) * rep;
baris = nan(n, 6);          % [v_sp v_mean u_mean u_std v_min v_max]
k = 0;
for iv = 1:numel(vs)
    vmax = abs(vs(iv));
    if vmax * dur > 0.9 * xlm
        fprintf(['\nSetpoint %.3f m/s x %.1f s = %.2f m melebihi 90%% XLIM (%.2f m).\n' ...
            'Durasi dipotong menjadi %.1f s.\n'], vmax, dur, vmax*dur, xlm, 0.9*xlm/vmax);
    end
    durR = min(dur, 0.9 * xlm / max(vmax, 1e-3));
    for j = 1:rep
        k = k + 1;
        fprintf('\n[%d/%d] setpoint %+.3f m/s, ulangan %d/%d (durasi %.1f s)\n', ...
            k, n, sgn*vs(iv), j, rep, durR);
        input('  Taruh cart di ujung rel, lalu Enter...', 's');
        say(s, 'ZERO');
        w = win;
        if abs(vmax) <= 0.03 && win == 20
            w = 40;    % jendela 20 ms hanya memuat satu count pada 0,02 m/s
        end
        cmd = sprintf('VSWEEP %.4f %.2f %.3f %.3f %.3f %d', ...
            sgn*vmax, durR, bias, kp, ki, round(w));
        tag = sprintf('UJI_vsweep_%0.3f_%d', vs(iv), j);
        try
            d = runExp(s, cmd, tag, dataDir);
        catch ME
            fprintf('  Gagal: %s\n', ME.message);
            continue;
        end
        m = metrikVsweep(d);
        baris(k, :) = [vs(iv), m.vMean, m.uMean, m.uStd, m.vMin, m.vMax];
        fprintf('  v = %+.4f (min %+.4f, maks %+.4f) | u = %.4f +/- %.4f%s\n', ...
            m.vMean, m.vMin, m.vMax, m.uMean, m.uStd, ternaryS(d.aborted, ' | ABORT', ''));
        if abs(m.vMean - sgn*vmax) > 0.15*max(vmax, 1e-3) + 0.005
            fprintf(['  PERINGATAN: kecepatan tidak mencapai setpoint. Naikkan kp/ki,\n' ...
                '  periksa duty bias, atau perpanjang durasi.\n']);
        end
    end
end

ok = ~isnan(baris(:, 2));
if ~any(ok)
    fprintf('Tidak ada data sah.\n');
    return;
end
T = table(baris(ok,1), baris(ok,2), baris(ok,3), baris(ok,4), baris(ok,5), baris(ok,6), ...
    'VariableNames', {'v_setpoint','v_mean','u_mean','u_std','v_min','v_max'});
out = fullfile(dataDir, sprintf('uji_vsweep_%s.csv', datestr(now, 'yyyymmdd_HHMMSS')));
writetable(T, out);

fprintf('\nRingkasan VSWEEP:\n');
fprintf('%10s %10s %10s %9s\n', 'v [m/s]', 'u_mean', 'u_std', 'F [N]');
for i = 1:size(T, 1)
    fprintf('%10.4f %10.4f %10.4f %9.3f\n', T.v_mean(i), T.u_mean(i), ...
        T.u_std(i), ku*T.u_mean(i));
end

% Regresi |u| terhadap |v|: ku*u = beq*v + Fk  ->  u = (beq/ku)*v + Fk/ku
X = abs(T.v_mean);
Y = abs(T.u_mean);
if numel(unique(round(X, 6))) >= 2
    A = [X, ones(size(X))];
    cf = A \ Y;
    beq = cf(1) * ku;  Fk = cf(2) * ku;
    yh = A * cf;
    sst = sum((Y - mean(Y)).^2);
    if sst > 0, R2 = 1 - sum((Y - yh).^2)/sst; else, R2 = NaN; end
    fprintf('\nRegresi u terhadap v (%d titik, satu arah):\n', numel(X));
    fprintf('  u = %.4f*v + %.4f   (R^2 = %.4f)\n', cf(1), cf(2), R2);
    fprintf('  beq = %.3f N.s/m     Fk = %.3f N\n', beq, Fk);
    fprintf(['\nPERIKSA: bila R^2 rendah atau titik menyimpang sistematis dari garis,\n' ...
        'maka F(v) TIDAK berbentuk Coulomb + viskos. Laporkan kurva F(v), bukan\n' ...
        'pasangan beq/Fk.\n']);
    figure('Name', 'Uji T1: F(v) dari kecepatan tetap');
    plot(X, ku*Y, 'o', 'MarkerSize', 6, 'LineWidth', 1.2); hold on; grid on;
    vv = linspace(0, max(X)*1.05, 20);
    plot(vv, ku*(cf(1)*vv + cf(2)), 'r-', 'LineWidth', 1.4);
    xlabel('|v| [m/s]'); ylabel('F = ku*u [N]');
    legend('data', 'fit Coulomb + viskos', 'Location', 'northwest');
    title('Gaya gesek vs kecepatan pada keadaan tunak');
else
    fprintf('\nHanya satu kecepatan yang berhasil: tidak dapat diregresi.\n');
end
fprintf('Ringkasan disimpan: %s\n', out);
fprintf(['\nUMAX/XLIM tersimpan di Preferences. Kirim DEFAULTS (atau UMAX 0.6 dan\n' ...
    'XLIM 0.20) setelah selesai agar pengukuran lain tidak terpotong.\n']);
end


function m = metrikVsweepT1(d, durDrive, tail_s)
% Metrik T1: segmen tunak sebelum coast tail.
lead = 0.2;
iDrive = round((lead + durDrive) * d.fs);
if iDrive > numel(d.t), iDrive = numel(d.t); end
i0 = round((lead + 0.5 * durDrive) * d.fs);
if i0 < round((lead + 0.2) * d.fs), i0 = round((lead + 0.2) * d.fs); end
if iDrive < i0 + 10
    i0 = max(1, iDrive - 10);
end
idx = i0:iDrive;
m.vMean = (d.x(idx(end)) - d.x(idx(1))) / (d.t(idx(end)) - d.t(idx(1)));
m.uMean = mean(d.u(idx));
m.uStd  = std(d.u(idx));
nw = max(2, round(0.02 * d.fs));
m.vMin = NaN; m.vMax = NaN;
if numel(idx) > nw
    vl = (d.x(idx(nw+1:end)) - d.x(idx(1:end-nw))) * d.fs / nw;
    m.vMin = min(vl); m.vMax = max(vl);
end
m.tail_s = tail_s;
end


function m = metrikVsweep(d)
% Jendela tunak: buang 1,2 s pertama (slew setpoint + pendekatan kecepatan).
lead = 0.2;
i0 = round((lead + 1.2) * d.fs);
if i0 < 1, i0 = 1; end
if i0 + 10 > numel(d.t)
    i0 = max(1, numel(d.t) - 10);
end
idx = i0:numel(d.t);
dt = d.t(idx(end)) - d.t(idx(1));
m.vMean = (d.x(idx(end)) - d.x(idx(1))) / dt;
m.uMean = mean(d.u(idx));
m.uStd  = std(d.u(idx));
nw = max(2, round(0.02 * d.fs));
m.vMin = NaN; m.vMax = NaN;
if numel(idx) > nw
    vl = (d.x(idx(nw+1:end)) - d.x(idx(1:end-nw))) * d.fs / nw;
    m.vMin = min(vl);
    m.vMax = max(vl);
end
end


function f = fitCoastRun(d, Mp, vmin, iStart)
% Fit POSISI x(t) fase bebas terhadap solusi analitik orde satu:
%   x(t) = x0 + (v0 + vf)*tau*(1 - exp(-t/tau)) - vf*t
%   tau = Mp/beq,  vf = Fk/beq  ->  beq = Mp/tau, Fk = vf*beq
% Parameter fit: [x0, vf, tau, v0].
%
% iStart (opsional) menandai sampel pertama fase bebas. Default: sampel
% terakhir dengan |u| > 0,05 (akhir pulsa COAST). Untuk dorongan tangan
% (REC, u selalu 0) berikan indeks puncak kecepatan, yaitu saat tangan lepas.
%
% Estimator ini menggantikan regresi |a| terhadap |v| yang dipakai versi
% sebelumnya. Turunan kedua dari count terkuantisasi (41,7 um) menghasilkan
% derau ~21 mm/s per sampel dan |a| orde m/s^2, sehingga R^2 jatuh ke 0,01.
% Dengan fit posisi langsung, seluruh derau kuantisasi tetap terpakai.
if nargin < 3 || isempty(vmin), vmin = 0.02; end
f = [];
fs = d.fs;
if nargin >= 4 && ~isempty(iStart)
    i1 = iStart;
else
    i1 = find(abs(d.u) > 0.05, 1, 'last');
end
if isempty(i1) || i1 + 12 > numel(d.t)
    return;
end
tt = d.t(i1:end) - d.t(i1);
xx = d.x(i1:end);
vs = gradient(movmean(xx, 5), 1/fs);
kk = find(abs(vs) > vmin, 1, 'last');
if isempty(kk) || kk < 12
    return;
end
tt = tt(1:kk);
xx = xx(1:kk);
if numel(tt) < 12
    return;
end
i6 = min(7, numel(xx));
v0g = (xx(i6) - xx(1)) / max(tt(i6) - tt(1), 1/fs);
p0 = [xx(1), 2.0, 0.15, v0g];
lb = [xx(1) - 0.02, 0, 1e-3, 0.00];
ub = [xx(1) + 0.02, 100, 5.0, 3.0];
modelfun = @(p, t) p(1) + (p(4) + p(2)) .* p(3) .* (1 - exp(-t ./ p(3))) - p(2) .* t;
opts = optimoptions('lsqcurvefit', 'Display', 'off');
try
    p = lsqcurvefit(modelfun, p0, tt, xx, lb, ub, opts);
catch
    f = [];
    return;
end
beq = Mp / p(3);
Fk  = p(2) * beq;
yh  = modelfun(p, tt);
sst = sum((xx - mean(xx)).^2);
if sst > 0, R2 = 1 - sum((xx - yh).^2)/sst; else, R2 = NaN; end
hitBound = any(p <= lb + 1e-9) || any(p >= ub - 1e-9);
f = struct('beq', beq, 'Fk', Fk, 'R2', R2, 'tau', p(3), 'v0fit', p(4), ...
           'v0meas', v0g, 'n', numel(tt), 'hitBound', hitBound);
end


function trenBeq(ton, v0, beq, Fk)
% Deteksi kesalahan struktur gesekan dari ketergantungan beq pada v0.
% Semua ulangan pada satu ton dibagi rata; bila beq pada v0 rendah jauh lebih
% besar daripada pada v0 tinggi, F(v) tidak datar dan model satu Fk + beq
% konstan tidak sah. Kriteria: rasio > 1,5 (lihat rev3 Langkah F5).
uton = unique(ton);
if numel(uton) < 2
    return;
end
vbar = nan(size(uton));
bbar = nan(size(uton));
fbar = nan(size(uton));
for i = 1:numel(uton)
    m = ton == uton(i);
    vbar(i) = mean(v0(m), 'omitnan');
    bbar(i) = mean(beq(m), 'omitnan');
    fbar(i) = mean(Fk(m), 'omitnan');
end
[~, ord] = sort(vbar);
vbar = vbar(ord); bbar = bbar(ord); fbar = fbar(ord);
fprintf('\nTren beq terhadap v0 (rata-rata per panjang pulsa):\n');
fprintf('%10s %10s %10s %10s\n', 'ton [ms]', 'v0 [m/s]', 'beq', 'Fk');
for i = 1:numel(vbar)
    fprintf('%10.0f %10.3f %10.3f %10.3f\n', uton(ord(i)), vbar(i), bbar(i), fbar(i));
end
bLo = bbar(1); bHi = bbar(end);
if isfinite(bLo) && isfinite(bHi) && bHi > 0
    r = bLo / bHi;
    fprintf('  rasio beq(v0 rendah) / beq(v0 tertinggi) = %.2f\n', r);
    if r > 1.5
        fprintf(['  >>> TIDAK LULUS: beq bergantung pada v0 secara sistematis. Model\n' ...
            '  Fk konstan + beq konstan tidak sah pada rentang ini. Laporkan F(v)\n' ...
            '  (dan uji Stribeck), jangan memakai satu angka beq.\n']);
    else
        fprintf(['  LULUS: tidak ada tren sistematis. Syarat "sebaran < 10%% antar\n' ...
            '  ulangan" tidak cukup untuk membuktikan ini; tren terhadap v0 inilah\n' ...
            '  yang menentukan.\n']);
    end
end
end


function out = ternaryS(cond, a, b)
if cond, out = a; else, out = b; end
end


function [v0, dx, tb] = metrikCoast(d)
% Metrik kualitas data (bukan fitting parameter).
%   v0 : kecepatan rata-rata 40 ms terakhir sebelum pulsa berakhir
%   dx : perpindahan dari akhir pulsa sampai cart berhenti (|v| < 2 mm/s)
%   tb : waktu dari akhir pulsa sampai berhenti
fs = d.fs;  x = d.x;  u = d.u;  t = d.t;
i1 = find(abs(u) > 0.05, 1, 'last');
if isempty(i1)
    v0 = NaN; dx = NaN; tb = NaN; return;
end
i0 = max(1, i1 - round(0.04*fs));
v0 = (x(i1) - x(i0)) / (t(i1) - t(i0));
v = gradient(movmean(x, 5), 1/fs);
j = find(abs(v(i1:end)) > 2e-3, 1, 'last');
if isempty(j)
    i2 = i1;
else
    i2 = i1 + j - 1;
end
dx = x(i2) - x(i1);
tb = t(i2) - t(i1);
end


function doHandPush(s, dataDir)
% Uji F6. Diperluas dari satu dorongan menjadi matriks beberapa kekuatan
% dorongan dengan ulangan, karena satu dorongan tidak memberi rentang v0 dan
% tidak dapat dipakai memisahkan Fk dari beq.
fprintf('\n--- Uji F: dorong tangan, motor mati (REC) ---\n');
fprintf('Tujuan: gesekan mekanis carriage TANPA motor, sebagai pembanding F5.\n');
fprintf('Bila Fk(tangan) jauh lebih kecil dari Fk(COAST), hambatan utama berasal\n');
fprintf('dari penggerak (belt/bearing/motor), bukan dari carriage.\n\n');
fprintf('Diperluas: dorong dengan KEKUATAN BERBEDA (pelan, sedang, kuat) x ulangan.\n');
fprintf('Satu dorongan tidak memberi rentang v0 sehingga Fk dan beq tidak terpisah.\n');
fprintf('Dorong SEPANJANG REL (aksial). Dorongan miring membebani rel dan\n');
fprintf('menaikkan Fk palsu.\n\n');
fprintf('Persiapan: bandul DILEPAS/DIKLEM, rel waterpass, motor TIDAK diberi duty.\n\n');

dur  = input('Durasi rekam tiap run [s] (8): ');
if isempty(dur), dur = 8; end
npush = input('Jumlah tingkat kekuatan dorongan (3): ');
if isempty(npush), npush = 3; end
rep  = input('Ulangan per tingkat (3): ');
if isempty(rep), rep = 3; end
Mp   = input('Massa total Mp [kg] (0.495): ');
if isempty(Mp), Mp = 0.495; end

n = npush * rep;
baris = nan(n, 5);          % [tingkat v0 beq Fk R2]
k = 0;
for ip = 1:npush
    for j = 1:rep
        k = k + 1;
        fprintf('\n[%d/%d] dorongan %d/%d (pelan -> kuat), ulangan %d/%d\n', ...
            k, n, ip, npush, j, rep);
        fprintf('  Dorong SEKALI sepanjang rel saat hitung mundur, lalu lepas.\n');
        input('  Tekan Enter untuk mulai...', 's');
        say(s, 'ZERO');
        tag = sprintf('UJI_dorong_%d_%d', ip, j);
        try
            d = runExp(s, sprintf('REC %.2f 3', dur), tag, dataDir);
        catch ME
            fprintf('  Gagal: %s\n', ME.message);
            continue;
        end
        [iPk, vPk] = puncakPush(d);
        if isempty(iPk)
            fprintf('  Tidak terdeteksi gerak: dorongan terlalu lemah atau tidak terekam.\n');
            continue;
        end
        f = fitCoastRun(d, Mp, 0.02, iPk);
        if isempty(f)
            fprintf('  v_puncak = %.3f m/s, tetapi segmen bebas terlalu pendek untuk fit.\n', vPk);
            continue;
        end
        baris(k, :) = [ip, vPk, f.beq, f.Fk, f.R2];
        fprintf('  v_puncak = %.3f m/s | beq = %.3f | Fk = %.3f N | R2 = %.3f\n', ...
            vPk, f.beq, f.Fk, f.R2);
    end
end

ok = ~isnan(baris(:, 2));
if ~any(ok)
    fprintf('Tidak ada data sah.\n');
    return;
end
T = table(baris(ok,1), baris(ok,2), baris(ok,3), baris(ok,4), baris(ok,5), ...
    'VariableNames', {'dorongan','v_puncak_mps','beq_Ns_m','Fk_N','R2'});
out = fullfile(dataDir, sprintf('uji_dorong_%s.csv', datestr(now, 'yyyymmdd_HHMMSS')));
writetable(T, out);
fprintf('\nRingkasan dorong tangan:\n');
fprintf('%9s %10s %10s %9s %8s\n', 'dorongan', 'v_puncak', 'beq', 'Fk', 'R2');
for i = 1:size(T, 1)
    fprintf('%9d %10.3f %10.3f %9.2f %8.3f\n', T.dorongan(i), T.v_puncak_mps(i), ...
        T.beq_Ns_m(i), T.Fk_N(i), T.R2(i));
end
Fkm = mean(T.Fk_N, 'omitnan');
fprintf('\nFk rata-rata = %.2f N (rentang %.2f-%.2f)\n', Fkm, min(T.Fk_N), max(T.Fk_N));
if Fkm < 1.5
    fprintf(['Fk di bawah 1,5 N: carriage jauh lebih ringan dari taksiran. Bila Fk(COAST)\n' ...
        'jauh lebih besar, hambatan utama berasal dari penggerak (belt/bearing/motor),\n' ...
        'bukan dari carriage.\n']);
else
    fprintf(['Fk >= 1,5 N: hambatan memang berasal dari carriage. Periksa kelurusan rel,\n' ...
        'kebersihan bearing, dan tegangan belt.\n']);
end
trendPush(T);
fprintf('Ringkasan disimpan: %s\n', out);
end


function [iPk, vPk] = puncakPush(d)
% Indeks dan nilai puncak kecepatan selama dorongan tangan. Setelah puncak ini
% cart bergerak bebas (tangan sudah lepas).
fs = d.fs;
nw = max(3, round(0.02 * fs));
vs = gradient(movmean(d.x, nw), 1 / fs);
iPk = [];
vPk = NaN;
i0 = max(1, round(0.5 * fs));            % buang 0,5 s awal (sisa sentuhan)
if i0 + 5 > numel(vs), return; end
[~, j] = max(abs(vs(i0:end)));
iPk = i0 + j - 1;
vPk = vs(iPk);
if abs(vPk) < 5e-3
    iPk = [];
end
end


function trendPush(T)
% Periksa apakah beq bergantung pada kekuatan dorongan (yaitu pada v0).
if numel(unique(T.dorongan)) < 2, return; end
uv = unique(T.dorongan);
b = nan(size(uv)); v = nan(size(uv));
for i = 1:numel(uv)
    m = T.dorongan == uv(i);
    b(i) = mean(T.beq_Ns_m(m), 'omitnan');
    v(i) = mean(T.v_puncak_mps(m), 'omitnan');
end
[~, o] = sort(v);
b = b(o);
if numel(b) >= 2 && b(end) > 0 && b(1) / b(end) > 1.5
    fprintf(['\nPERINGATAN: beq dorongan terendah > 1,5x beq dorongan tertinggi.\n' ...
        'Itu tanda F(v) tidak datar; laporkan F(v), bukan satu beq.\n']);
end
end


function v = vfit(d, f0, f1)
% Kecepatan tunak: regresi linier x(t) pada fraksi f0..f1 rekaman.
n = numel(d.t);
i0 = max(1, round(f0 * n)); i1 = min(n, round(f1 * n));
if i1 - i0 < 5, v = NaN; return; end
p = polyfit(d.t(i0:i1), d.x(i0:i1), 1);
v = p(1);
end


function v = vpeak(d)
% Kecepatan puncak dari turunan yang dihaluskan 20 ms.
n = max(3, round(0.02 * d.fs));
vv = gradient(movmean(d.x, n), 1 / d.fs);
i0 = round(0.2 * numel(vv));
v = max(abs(vv(i0:end)));
end


function a = aInit(d, win)
% Percepatan awal: parabola pada jendela pertama setelah duty aktif.
i0 = find(abs(d.u) > 0.05, 1);
if isempty(i0), a = NaN; return; end
i1 = min(numel(d.t), i0 + round(win * d.fs));
if i1 - i0 < 8, a = NaN; return; end
tt = d.t(i0:i1) - d.t(i0);
p = polyfit(tt, d.x(i0:i1), 2);
a = 2 * p(1);
end


function v = meanVel(d, f0, f1)
% Kecepatan rata-rata dari selisih posisi pada dua fraksi rekaman.
n = numel(d.t);
i0 = max(1, round(f0 * n)); i1 = min(n, round(f1 * n));
if i1 <= i0, v = NaN; return; end
v = (d.x(i1) - d.x(i0)) / (d.t(i1) - d.t(i0));
end


function [ub, tb, jmp] = breakaway(d)
% Duty dan waktu saat cart pertama bergerak lebih dari 2 mm/s (bertahan).
% Resolusi encoder 0,042 mm, jadi ambang lebih kecil dari ~4 mm/s akan
% menangkap kuantisasi, bukan gerak.
vv = gradient(movmean(d.x, max(5, round(0.03 * d.fs))), 1 / d.fs);
above = abs(vv) > 2e-3;
i = [];
for k = 1:numel(above) - 2
    if all(above(k:k + 2)), i = k; break; end
end
if isempty(i), ub = NaN; tb = NaN; jmp = NaN; return; end
ub = d.u(i); tb = d.t(i);
i2 = min(numel(d.x), i + round(0.05 * d.fs));
jmp = d.x(i2) - d.x(i);
end


function doMon(s, secs)
fprintf('\n--- Monitor %.0f s (kirim X untuk berhenti) ---\n', secs);
flush(s);
writeline(s, 'MON');
t0 = tic;
while toc(t0) < secs
    if s.NumBytesAvailable > 0
        disp(strtrim(readline(s)));
    else
        pause(0.05);
    end
end
writeline(s, 'X');
pause(0.3);
flush(s);
end

function doStop(s)
flush(s);
writeline(s, 'X');
pause(0.2);
fprintf('Perintah stop dikirim.\n');
end


%% ===================== SESI, METADATA, UTILITAS =====================

function v = getf(S, name, def)
% Ambil field numerik dari struct sesi; kembalikan def bila kosong/NaN.
v = def;
if isstruct(S) && isfield(S, name)
    x = S.(name);
    if isnumeric(x) && isscalar(x) && ~isempty(x) && isfinite(x)
        v = x;
    end
end
end


function S = sesi(newS)
% Penyimpanan parameter sesi di dalam sesi MATLAB (persistent).
persistent cur
if nargin >= 1 && ~isempty(newS)
    cur = newS;
end
if isempty(cur)
    cur = struct();
end
S = cur;
end


function S = muatSesi(f)
% Nilai awal = prior dokumen model; ditimpa oleh sesi.mat bila ada.
S = struct('M', 0.320, 'm', 0.175, 'L', 0.320, 'l', 0.160, 'r', 0.015915, ...
           'Mp', [], 'ml', [], 'mgl', [], 'S', [], 'Jp', [], ...
           'ku', 5.6726);
if exist(f, 'file')
    try
        tmp = load(f);
        if isfield(tmp, 'S') && isstruct(tmp.S)
            fn = fieldnames(tmp.S);
            for k = 1:numel(fn)
                S.(fn{k}) = tmp.S.(fn{k});
            end
            fprintf('Sesi dimuat: %s\n', f);
        end
    catch ME
        fprintf('Peringatan: %s tidak terbaca (%s); memakai prior.\n', f, ME.message);
    end
end
end


function simpanSesi(S, f)
try
    save(f, 'S');
catch ME
    fprintf('Gagal menyimpan sesi: %s\n', ME.message);
end
end


function x = xlimUjung(S)
% XLIM untuk uji satu arah: ZERO di ujung rel, sisa 2 cm sebelum penahan.
x = max(0.05, getf(S, 'S', 0.24) - 0.02);
end


function x = xlimTengah(S)
% XLIM untuk uji dua arah: ZERO di tengah rel.
x = max(0.04, getf(S, 'S', 0.24) / 2 - 0.02);
end


function tampilSesi(S)
fprintf('\n--- Parameter sesi ---\n');
fprintf(' M    = %.4f kg      m = %.4f kg\n', getf(S,'M',NaN), getf(S,'m',NaN));
fprintf(' L    = %.4f m       l = %.4f m       r = %.5f m\n', ...
    getf(S,'L',NaN), getf(S,'l',NaN), getf(S,'r',NaN));
fprintf(' Mp   = %.4f kg      ml = %.4f       mgl = %.4f\n', ...
    getf(S,'Mp',NaN), getf(S,'ml',NaN), getf(S,'mgl',NaN));
fprintf(' Jp   = %.6g kg.m^2  S = %.4f m\n', getf(S,'Jp',NaN), getf(S,'S',NaN));
fprintf(' ku   = %.4f N/duty\n', getf(S,'ku',NaN));
fprintf(' XLIM : satu arah %.3f m | tengah %.3f m\n', xlimUjung(S), xlimTengah(S));
end


function S = ubahSesi(S, sesiFile)
fprintf('\nKosongkan input untuk mempertahankan nilai sekarang.\n');
S.M = askNum('M [kg]', getf(S,'M',0.320));
S.m = askNum('m [kg]', getf(S,'m',0.175));
S.L = askNum('L [m]', getf(S,'L',0.320));
S.l = askNum('l [m]', getf(S,'l',0.160));
S.r = askNum('r [m]', getf(S,'r',0.015915));
S.S = askNum('S langkah bersih [m]', getf(S,'S',0.24));
S.Jp = askNum('Jp [kg.m^2]', getf(S,'Jp',5.8532e-3));
S.ku = askNum('ku [N/duty]', getf(S,'ku',5.6726));
S.Mp = S.M + S.m;
S.ml = S.m * S.l;
S.mgl = S.m * 9.81 * S.l;
simpanSesi(S, sesiFile);
fprintf('Sesi diperbarui.\n');
tampilSesi(S);
end


function v = askNum(txt, def)
r = input(sprintf('%s (%.6g): ', txt, def));
if isempty(r) || ~isnumeric(r) || ~isscalar(r) || ~isfinite(r)
    v = def;
else
    v = r;
end
end


function C = bacaCfg(s)
% Baca #CFG dari firmware (versi, fs, xlim, ncol, vse).
C = struct('ver', '?', 'ncol', 4, 'fs', NaN, 'xlim', NaN, 'umax', NaN, ...
           'xpc', NaN, 'thpc', NaN, 'vse', 0, 'vswin', NaN, 'nmax', NaN);
flush(s);
writeline(s, 'SHOW');
lines = strings(0, 1);
t0 = tic;
while toc(t0) < 1.0
    if s.NumBytesAvailable > 0
        lines(end+1, 1) = strtrim(readline(s)); %#ok<AGROW>
    else
        pause(0.02);
    end
end
for k = 1:numel(lines)
    ln = lines(k);
    if ~startsWith(ln, '#CFG')
        continue;
    end
    tok = regexp(ln, '(\w+)=([^\s]+)', 'tokens');
    for j = 1:numel(tok)
        key = tok{j}{1};
        val = tok{j}{2};
        if ~isfield(C, key)
            continue;
        end
        if strcmp(key, 'ver')
            C.ver = val;
        else
            C.(key) = str2double(val);
        end
    end
end
end


function x = bacaX(s)
% Baca x dari #POS (meter). NaN bila referensi belum valid.
x = NaN;
flush(s);
writeline(s, 'POS');
t0 = tic;
while toc(t0) < 0.8
    if s.NumBytesAvailable > 0
        ln = strtrim(readline(s));
        tok = regexp(ln, 'x=([-+\d.eE]+)', 'tokens');
        if ~isempty(tok)
            x = str2double(tok{1}{1});
            return;
        end
    else
        pause(0.02);
    end
end
end


function th = bacaTh(s)
% Baca theta dari #POS (rad).
th = NaN;
flush(s);
writeline(s, 'POS');
t0 = tic;
while toc(t0) < 0.8
    if s.NumBytesAvailable > 0
        ln = strtrim(readline(s));
        tok = regexp(ln, 'th=([-+\d.eE]+)', 'tokens');
        if ~isempty(tok)
            th = str2double(tok{1}{1});
            return;
        end
    else
        pause(0.02);
    end
end
end


function [ok, lastLine] = cmdWait(s, cmd, tmax, marker)
% Kirim perintah yang butuh waktu (mis. RUN) dan tunggu penanda tertentu.
ok = false;
lastLine = '';
flush(s);
writeline(s, cmd);
t0 = tic;
while toc(t0) < tmax
    if s.NumBytesAvailable > 0
        ln = strtrim(readline(s));
        if ~isempty(ln)
            fprintf('  %s\n', ln);
        end
        if startsWith(ln, marker)
            ok = true;
            lastLine = ln;
            return;
        end
        if startsWith(ln, '#ERR')
            return;
        end
    else
        pause(0.02);
    end
end
end


function tulisMeta(d, base, dataDir)
% Metadata + checksum berkas CSV (protokol Bagian 6.3).
md = fullfile(dataDir, 'meta');
if ~exist(md, 'dir')
    mkdir(md);
end
fid = fopen(fullfile(md, [base '.meta.txt']), 'w');
if fid < 0
    return;
end
fprintf(fid, 'run_id       : %s\n', base);
fprintf(fid, 'uji          : %s\n', d.name);
fprintf(fid, 'perintah     : %s\n', d.cmd);
fprintf(fid, 'waktu        : %s\n', d.waktu);
fprintf(fid, 'fs_Hz        : %.3f\n', d.fs);
fprintf(fid, 'n_sampel     : %d\n', numel(d.t));
fprintf(fid, 'xpc_m_count  : %.9g\n', d.xpc);
fprintf(fid, 'thpc_rad_cnt : %.9g\n', d.thpc);
fprintf(fid, 'refx_count   : %d\n', d.refx);
fprintf(fid, 'refth_count  : %d\n', d.refth);
fprintf(fid, 'overruns     : %d\n', d.overruns);
fprintf(fid, 'aborted      : %d\n', d.aborted);
fprintf(fid, 'ncol         : %d\n', d.ncol);
if ~isempty(d.v)
    fprintf(fid, 'vs_mean_V    : %.3f\n', mean(d.v, 'omitnan'));
    fprintf(fid, 'vs_min_V     : %.3f\n', min(d.v));
end
if isfield(d, 'sum')
    for k = 1:numel(d.sum)
        fprintf(fid, 'ringkas      : %s\n', d.sum(k));
    end
end
fprintf(fid, 'sha256_csv   : %s\n', sha256file(fullfile(dataDir, [base '.csv'])));
fclose(fid);
end


function h = sha256file(f)
h = 'unavailable';
try
    if ~exist(f, 'file')
        return;
    end
    md = java.security.MessageDigest.getInstance('SHA-256');
    fid = fopen(f, 'r');
    b = fread(fid, Inf, '*uint8');
    fclose(fid);
    dg = typecast(md.digest(b), 'uint8');
    h = lower(reshape(dec2hex(dg, 2).', 1, []));
catch
    h = 'unavailable';
end
end


%% ===================== T0 =====================

function S = doT0(s, S, sesiFile)
fprintf('\n--- T0: massa, geometri, langkah bersih rel ---\n');
fprintf('Rel 0,275 m ujung-ke-ujung. S adalah langkah bersih pusat cart\n');
fprintf('antara dua penahan; S inilah acuan semua XLIM.\n\n');
S.M = askNum('Massa cart M [kg]', getf(S,'M',0.320));
S.m = askNum('Massa pendulum m [kg]', getf(S,'m',0.175));
S.L = askNum('Panjang total L [m]', getf(S,'L',0.320));
S.l = askNum('Poros ke pusat massa l [m]', getf(S,'l',0.160));
S.r = askNum('Jari-jari efektif pulley r [m]', getf(S,'r',0.015915));

Senc = NaN;
if ~isempty(s)
    fprintf('\nVerifikasi S dengan encoder (dua kali ZERO/POS):\n');
    input('  Letakkan cart di penahan A, lalu Enter...', 's');
    say(s, 'ZERO');
    pause(0.3);
    input('  Geser perlahan sampai penahan B, lalu Enter...', 's');
    xb = bacaX(s);
    if isfinite(xb)
        Senc = abs(xb);
        fprintf('  S dari encoder = %.4f m\n', Senc);
    else
        fprintf('  Encoder belum siap (referensi invalid); lewati verifikasi.\n');
    end
end
def = 0.24;
if isfinite(Senc), def = Senc; end
S.S = askNum('Langkah bersih S [m] dari mistar', def);

S.Mp  = S.M + S.m;
S.ml  = S.m * S.l;
S.mgl = S.m * 9.81 * S.l;
S.ku  = askNum('ku awal [N/duty] (diperbarui oleh T6)', getf(S,'ku',5.6726));

fprintf('\nMp = %.4f kg | ml = %.4f kg.m | mgl = %.4f N.m\n', S.Mp, S.ml, S.mgl);
fprintf('XLIM: satu arah %.3f m | dua arah %.3f m\n', xlimUjung(S), xlimTengah(S));
if isfinite(Senc) && abs(S.S - Senc) > 0.02
    fprintf('PERINGATAN: S mistar (%.3f) dan S encoder (%.3f) berbeda > 2 cm.\n', S.S, Senc);
end
simpanSesi(S, sesiFile);
sesi(S);
fprintf('Tersimpan: %s\n', sesiFile);
end


%% ===================== T2 =====================

function doT2(s, dataDir)
fprintf('\n--- T2: breakaway (Fs efektif, b = 0) ---\n');
fprintf('Hanya RAMP dua arah; tidak ada uji DZ. Fs efektif = ku*mean(|u_b|).\n');
fprintf('Pendulum dilepas/diklem; rel waterpass; UMAX 1.0.\n\n');
S = sesi();
if isnan(getf(S, 'S', NaN))
    fprintf('Jalankan T0 (menu 6) lebih dahulu.\n');
    return;
end
say(s, 'UMAX 1.0');
say(s, sprintf('XLIM %.3f', xlimUjung(S)));
ku = getf(S, 'ku', NaN);
if isnan(ku)
    ku = askNum('ku sementara [N/duty] (pakai prior bila T1/T5 belum)', 5.6726);
end
rep = 3;
rows = nan(2*rep, 3);                 % [dir, u_b, t_m]
k = 0;
for dir = [1 -1]
    for r = 1:rep
        k = k + 1;
        fprintf('\n[%d/%d] RAMP arah %+d, ulangan %d/%d\n', k, 2*rep, dir, r, rep);
        input('  Cart di UJUNG rel yang berlawanan arah gerak, lalu Enter...', 's');
        say(s, 'ZERO');
        tag = sprintf('T2_%s_r%d', arahTag(dir), r);
        try
            d = runExp(s, sprintf('RAMP %d 0.80 0.05', dir), tag, dataDir);
        catch ME
            fprintf('  Gagal: %s\n', ME.message);
            continue;
        end
        [ub, tm] = breakawayU(d, 3, 0.020);
        rows(k, :) = [dir, ub, tm];
        fprintf('  u_b = %.4f (%.1f ms) | Fs efektif arah ini = %.3f N\n', ...
            ub, 1e3*tm, ku*abs(ub));
    end
end

fprintf('\nRingkasan T2 (b = 0; Fs efektif = ku*|u_b|, ku = %.4f):\n', ku);
fprintf('%6s %10s %12s\n', 'arah', 'u_b', 'Fs_eff [N]');
for dir = [1 -1]
    m = rows(:,1) == dir & isfinite(rows(:,2));
    if ~any(m), continue; end
    ub = mean(rows(m,2), 'omitnan');
    fprintf('%6d %10.4f %12.3f\n', dir, ub, ku*abs(ub));
end
for dir = [1 -1]
    m = rows(:,1) == dir & isfinite(rows(:,2));
    if nnz(m) >= 2
        cv = std(rows(m,2)) / abs(mean(rows(m,2)));
        fprintf('  CV u_b arah %+d = %.1f%% (kriteria <= 3%%)\n', dir, 100*cv);
    end
end
up = mean(rows(rows(:,1)==1, 2), 'omitnan');
un = mean(rows(rows(:,1)==-1, 2), 'omitnan');
if isfinite(up) && isfinite(un)
    FsEff = ku * mean(abs([up un]));
    S.Fs = FsEff;
    S.ub = mean(abs([up un]));
    simpanSesi(S, fullfile(dataDir, 'sesi.mat'));
    sesi(S);
    fprintf('  Fs efektif (rata-rata dua arah) = %.3f N\n', FsEff);
    fprintf('  b = 0 (offset driver diserap ke Fs/Fk efektif)\n');
    fprintf('  Asimetri |u_b+ - |u_b-|| / mean = %.1f%%\n', ...
        100*abs(up - abs(un)) / mean(abs([up un])));
end
end


function t = arahTag(dir)
if dir > 0, t = 'p'; else, t = 'n'; end
end


function [ub, tm] = breakawayU(d, thrCount, hold_s)
% u_b = duty rata-rata 100 ms sebelum gerak; gerak = |dx| > thrCount count
% bertahan hold_s. Mengikuti T2 butir 4 protokol.
ub = NaN; tm = NaN;
i0 = find(abs(d.u) > 0.02, 1);
if isempty(i0)
    return;
end
dx = abs(d.xc - d.xc(i0));
hold = max(1, round(hold_s * d.fs));
im = [];
for i = i0 + hold : numel(dx)
    if all(dx(i-hold:i) > thrCount)
        im = i;
        break;
    end
end
if isempty(im)
    return;
end
nb = max(2, round(0.10 * d.fs));
ia = max(i0, im - nb);
ub = mean(d.u(ia:im-1));
tm = d.t(im) - d.t(i0);
end


%% ===================== T6 =====================

function [a0, vEnd] = accelWindow(d, t0, t1)
% Percepatan awal dari parabola x(t) pada jendela [t0 t1] setelah duty naik.
a0 = NaN; vEnd = NaN;
i0 = find(abs(d.u) > 0.05, 1);
if isempty(i0)
    return;
end
j0 = i0 + round(t0 * d.fs);
j1 = i0 + round(t1 * d.fs);
if j1 > numel(d.x) || j1 - j0 < 8
    return;
end
tt = d.t(j0:j1) - d.t(j0);
p = polyfit(tt, d.x(j0:j1), 2);
a0 = 2 * p(1);
k = max(2, round(0.10 * d.fs));
if numel(d.x) > k + 1
    vEnd = (d.x(end) - d.x(end - k)) / (d.t(end) - d.t(end - k));
end
end


%% ===================== T9 =====================

function doT9Static(s, dataDir)
fprintf('\n--- T9: sudut macet statik poros ---\n');
fprintf('Pendulum yang berhenti tetap pada |theta| < theta_s = Tk/(mgl).\n');
fprintf('Bisection antara 0 (pasti macet) dan 1,5 deg (pasti kembali).\n');
fprintf('Resolusi 1 count = 0,090 deg, jadi hasil ini pemeriksaan +-30%%, \n');
fprintf('bukan pengganti T8.\n\n');
S = sesi();
mgl = getf(S, 'mgl', 0.2747);
if isempty(s)
    fprintf('T9 memerlukan POS: hubungkan serial dulu.\n');
    return;
end
input('Kunci cart di tengah rel, motor mati. Lalu Enter...', 's');
say(s, 'ZERO');
lo = 0.0; hi = 1.5;
hasil = zeros(0, 2);                 % [sudut_deg macet]
for it = 1:8
    mid = (lo + hi) / 2;
    fprintf('\nUji %d/8: letakkan pendulum pada %.3f deg.\n', it, mid);
    input('  Tahan di sudut itu, lepaskan, tunggu 1 s, lalu Enter...', 's');
    th1 = bacaTh(s);
    pause(1.0);
    th2 = bacaTh(s);
    if ~isfinite(th1) || ~isfinite(th2)
        fprintf('  POS tidak terbaca; ulangi langkah ini.\n');
        continue;
    end
    stuck = abs(th1 - th2) < 1.6e-3 && abs(th1) > 0.8e-3;
    hasil(end+1, :) = [mid, double(stuck)]; %#ok<AGROW>
    fprintf('  theta1 = %+0.4f rad, theta2 = %+0.4f rad -> %s\n', th1, th2, ...
        ternaryS(stuck, 'MACET', 'kembali'));
    if stuck
        lo = mid;
    else
        hi = mid;
    end
end
ths = (lo + hi) / 2;                  % derajat
Tk = mgl * sin(ths * pi / 180);
fprintf('\nBatas = %.3f deg = %.2f count = %.5f rad\n', ths, ...
    ths * pi / 180 / 1.5708e-3, ths * pi / 180);
fprintf('Tk,static = mgl*sin(theta_s) = %.4e N.m\n', Tk);
Tk8 = getf(S, 'Tk', NaN);
if isfinite(Tk8) && Tk8 > 0
    fprintf('Bandingkan T8: Tk = %.4e N.m | selisih %.0f%% (kriteria <= 30%%)\n', ...
        Tk8, 100 * abs(Tk - Tk8) / Tk8);
end
try
    T = array2table(hasil, 'VariableNames', {'sudut_deg', 'macet'});
    writetable(T, fullfile(dataDir, sprintf('T9_stall_%s.csv', datestr(now, 'yyyymmdd_HHMMSS'))));
catch
end
end


%% ===================== (lama) T10 =====================

function doT10(s, dataDir, S)
fprintf('\n--- T10: divergensi kecil di sekitar upright ---\n');
fprintf('lambda^2 = Mp*mgl/Delta; dari lambda dan geometri diperoleh Delta\n');
fprintf('dan Mp. Skala waktunya cepat: lambda ~ 8 rad/s -> 0,33 s untuk\n');
fprintf('mencapai 0,35 rad dari 0,03 rad. Rekaman 0,6 s sudah cukup.\n\n');
Jp  = askNum('Jp [kg.m^2] (isi setelah T8)', getf(S, 'Jp', 5.8532e-3));
mgl = getf(S, 'mgl', 0.2747);
ml  = getf(S, 'ml', 0.0280);
Mp  = getf(S, 'Mp', 0.495);
M   = getf(S, 'M', 0.320);
mm  = getf(S, 'm', 0.175);
say(s, sprintf('XLIM %.3f', xlimTengah(S)));
fprintf('Cart di TENGAH rel, motor mati, deviasi awal 0,03 rad (1,7 deg).\n');

n = 10;
lam = nan(n, 1);
lamx = nan(n, 1);
for k = 1:n
    if mod(k, 2) == 0
        sgn = -1;
    else
        sgn = 1;
    end
    fprintf('\nRun %d/%d: pegang pendulum pada %+0.3f rad.\n', k, n, sgn * 0.03);
    input('  Lepas tanpa dorongan saat hitung mundur, lalu Enter...', 's');
    tag = sprintf('T10_%s_r%d', arahTag(sgn), k);
    try
        d = runExp(s, 'REC 0.6 3', tag, dataDir);
    catch ME
        fprintf('  Gagal: %s\n', ME.message);
        continue;
    end
    phi = wrapPi(d.th - pi);
    lam(k) = lambdaFit(d.t, abs(phi), 0.06, 0.25);
    dx = abs(d.x - d.x(1));
    if max(dx) > 0
        lamx(k) = lambdaFit(d.t, dx, 0.05 * max(dx), 0.20 * max(dx));
    end
    fprintf('  lambda(phi) = %.2f rad/s | lambda(x) = %.2f rad/s | max|phi| = %.2f\n', ...
        lam(k), lamx(k), max(abs(phi)));
end

lamM = median(lam, 'omitnan');
lamS = std(lam, 'omitnan');
fprintf('\nlambda = %.3f +- %.3f rad/s (%d run)\n', lamM, lamS, nnz(isfinite(lam)));
if lamM <= 0
    fprintf('lambda tidak valid; periksa pelepasan dan XLIM.\n');
    return;
end
fprintf('Reprodusibilitas = %.1f%% (kriteria <= 5%%)\n', 100 * lamS / lamM);
if nnz(isfinite(lamx)) >= 3
    fprintf('lambda dari ln|x| = %.3f (harus sama dalam 10%%)\n', median(lamx, 'omitnan'));
end

den = (lamM^2 * Jp / mgl) - 1;
if den <= 0.02
    fprintf(['Penyebut Delta mendekati nol: Mp tidak dapat ditetapkan dari T10.\n' ...
        'Pakai Mp = M + m dan catat pada laporan.\n']);
    return;
end
Delta = ml^2 / den;
MpId  = lamM^2 * Delta / mgl;
fprintf('\nDelta = %.4e kg^2.m^2 | Mp(T10) = %.4f kg | Mp(M+m) = %.4f kg\n', ...
    Delta, MpId, Mp);
fprintf('Jm/r^2 = Mp(T10) - (M+m) = %+.4f kg\n', MpId - (M + mm));
fprintf(['Catatan: perubahan Mp 10%% hanya mengubah lambda ~1,7%%, jadi Mp(T10)\n' ...
    'adalah batas atas, bukan pengukuran presisi.\n']);
end


function y = wrapPi(x)
y = mod(x + pi, 2 * pi) - pi;
end


function lam = lambdaFit(t, y, y0, y1)
% Kemiringan ln|y| terhadap t pada selang y0..y1.
lam = NaN;
m = y >= y0 & y <= y1;
if nnz(m) < 20
    return;
end
p = polyfit(t(m), log(y(m)), 1);
lam = p(1);
end


%% ===================== T7: uji lepas =====================

function doRelease(s, dataDir, isVal)
% Protokol rev3.0: T7 adalah uji lepas, bukan dorongan tangan. Pendulum
% terpasang, motor mati (REC), cart di tengah rel. Batang dipegang pada
% theta0 lalu dilepas tanpa dorongan; reaksi kopling menggerakkan cart hanya
% beberapa sentimeter sehingga rel tidak tersentuh. Amplitudo awal dapat
% diulang, sedangkan dorongan tangan tidak.
fprintf('\n--- T7: uji lepas terkopel (motor mati) ---\n');
if isVal
    fprintf('SESI VALIDASI: data ini disisihkan dan tidak dipakai fitting.\n');
end
fprintf('Pendulum terpasang, cart di TENGAH rel, motor mati (X).\n');
fprintf('Rekaman berjalan setelah hitung mundur 3 s: lepas batang tepat pada\n');
fprintf('saat hitung mundur habis, tanpa dorongan, lalu jangan menyentuh apa pun.\n\n');

S = sesi();
if isnan(getf(S, 'S', NaN))
    fprintf('Jalankan T0 (menu 6) lebih dahulu.\n');
    return;
end
th0 = askNum('Sudut lepas |theta0| [rad] (0,20)', 0.20);
dur = askNum('Durasi rekam [s]', 5);
rep = askNum('Ulangan per tanda', 6);
mgl = getf(S, 'mgl', 0.2747);
Jp  = getf(S, 'Jp', 5.8532e-3);
Tper = 2 * pi * sqrt(Jp / mgl);
fprintf('\nPeriode acuan 2*pi*sqrt(Jp/mgl) = %.3f s; %.1f s memuat ~%.0f siklus.\n', ...
    Tper, dur, dur / Tper);
fprintf('XLIM tengah = %.3f m (REC tidak memotong; batas ini hanya untuk periksa).\n', ...
    xlimTengah(S));
say(s, 'X');
pause(0.2);

pref = 'T7';
if isVal, pref = 'T7v'; end

rows = nan(2 * rep, 9);      % [tanda A0 Amax T/2 turun xrange xmax vmax aborted]
k = 0;
for sgn = [1 -1]
    for r = 1:rep
        k = k + 1;
        fprintf('\n[%d/%d] lepas %+0.3f rad, ulangan %d/%d\n', ...
            k, 2 * rep, sgn * th0, r, rep);
        input(sprintf('  Pegang batang pada %+0.3f rad (cart di tengah), lalu Enter...', ...
            sgn * th0), 's');
        say(s, 'ZERO');
        tag = sprintf('%s_%s_r%d', pref, arahTag(sgn), r);
        try
            d = runExp(s, sprintf('REC %g 3', dur), tag, dataDir);
        catch ME
            fprintf('  Gagal: %s\n', ME.message);
            continue;
        end
        m = metrikLepas(d, sgn * th0);
        if ~m.ok
            fprintf('  Lepas tidak terdeteksi; ulangi (amplitudo awal terlalu kecil?).\n');
            continue;
        end
        if m.xrange < 2e-3
            fprintf(['  PERINGATAN: cart hanya bergerak %.2f mm. Klem cart masih\n' ...
                '  terpasang atau belt lepas; run tidak dipakai.\n'], 1e3*m.xrange);
            continue;
        end
        rows(k, :) = [sgn, m.A0, m.Amax, m.halfT, m.drop, ...
            m.xrange, m.xmax, m.vmax, d.aborted];
        fprintf(['  A0 = %.3f rad | Amax = %.3f | T/2 = %.3f s | turun %.4f rad/half\n' ...
                 '  cart: rentang %.3f m, |x| maks %.3f m, v maks %.2f m/s, aborted %d\n'], ...
                 m.A0, m.Amax, m.halfT, m.drop, m.xrange, m.xmax, m.vmax, d.aborted);
        if m.Amax > 0.30
            fprintf('  Catatan: |theta| > 0,30 rad; kopling mulai nonlinear.\n');
        end
        if m.xmax > 0.9 * xlimTengah(S)
            fprintf('  PERINGATAN: cart hampir menyentuh penahan; kurangi theta0.\n');
        end
    end
end

ok = ~isnan(rows(:, 2)) & rows(:, 9) == 0;
nok = nnz(ok);
if nok == 0
    fprintf('\nTidak ada run sah. Periksa penguncian cart, ZERO, dan hitung mundur.\n');
    return;
end

A0 = rows(ok, 2);
fprintf('\n%d/%d run sah. A0 = %.3f +- %.3f rad (CV %.1f%%, kriteria <= 5%%)\n', ...
    nok, numel(ok), mean(A0), std(A0), 100 * std(A0) / mean(A0));
fprintf('T/2 = %.3f s | turun %.4f rad per setengah siklus (%.1f%% dari A0)\n', ...
    median(rows(ok, 4), 'omitnan'), median(rows(ok, 5), 'omitnan'), ...
    100 * median(rows(ok, 5), 'omitnan') / mean(A0));
if nnz(isfinite(rows(ok, 6))) > 0
    fprintf('Cart bergeser %.3f m (maks). Bila > 0,9 XLIM, kurangi theta0.\n', ...
        max(rows(ok, 6)));
end
fprintf(['Data dipakai pada fit grey-box (Subbagian 8.9): x(t) dan theta(t)\n' ...
    'dengan u = 0 sepanjang rekaman. T/2 dan peluruhan di atas dipakai sebagai\n' ...
    'nilai awal T8, bukan sebagai hasil identifikasi.\n']);

T = table(rows(ok, 1), rows(ok, 2), rows(ok, 3), rows(ok, 4), rows(ok, 5), ...
    rows(ok, 6), rows(ok, 7), rows(ok, 8), ...
    'VariableNames', {'tanda', 'A0_rad', 'Amax_rad', 'Thalf_s', 'turun_rad', ...
    'xrange_m', 'xmax_m', 'vmax_mps'});
out = fullfile(dataDir, sprintf('%s_ringkas_%s.csv', pref, ...
    datestr(now, 'yyyymmdd_HHMMSS')));
writetable(T, out);
fprintf('Ringkasan: %s\n', out);
end


function m = metrikLepas(d, th0)
% Ringkasan uji lepas dari satu rekaman REC: amplitudo awal terukur, amplop
% puncak, periode setengah siklus, peluruhan amplitudo, dan gerak cart.
m = struct('ok', false, 'A0', NaN, 'Amax', NaN, 'halfT', NaN, ...
    'drop', NaN, 'xrange', NaN, 'xmax', NaN, 'vmax', NaN);

th = d.th(:);
i0 = find(abs(th) < 0.995 * abs(th0), 1, 'first');
if isempty(i0) || i0 < 3
    return;
end
m.A0 = mean(abs(th(1:i0 - 1)));

ths = movmean(th, 3);
dth = gradient(ths, 1 / d.fs);
ie = find(diff(sign(dth)) ~= 0);
ie = ie(ie > i0);
if numel(ie) < 2
    return;
end

A  = abs(ths(ie));
te = d.t(ie);
m.Amax  = max(abs(ths));
m.halfT = median(diff(te));
kk = (0:numel(A) - 1).';
if numel(A) >= 3
    p = polyfit(kk, A, 1);
    m.drop = -p(1);              % penurunan amplitudo per setengah siklus [rad]
end

dx = d.x - d.x(1);
m.xrange = max(dx) - min(dx);
m.xmax   = max(abs(dx));
v = movmean([0; diff(d.x)] * d.fs, 20);
m.vmax   = max(abs(v));
m.ok     = true;
end

%% ===================== WRAPPER UJI REV3.0 =====================

function doT1(s, dataDir, S)
fprintf('\n--- T1: peta drag rezim motor aktif ---\n');
fprintf('VSWEEP lebar 0,03-0,30 m/s, dua arah, feedforward + PI, coast tail.\n');
fprintf('Pendulum dilepas/diklem; rel waterpass; cart mulai di ujung rel.\n\n');
ku   = getf(S, 'ku', 5.6726);
Fk0  = getf(S, 'Fk', 2.20);
beq0 = getf(S, 'beq', 1.00);
vs   = 0.020833;
vsp  = [0.03 0.05 0.08 0.12 0.18 0.25 0.30];
rep  = 2;
Sx   = getf(S, 'S', 0.24);
xlm  = max(0.05, Sx - 0.02);
say(s, 'UMAX 1.0');
say(s, sprintf('XLIM %.3f', xlm));
say(s, 'FS 500');
rows = nan(2*numel(vsp)*rep, 7);
k = 0;
for dir = [1 -1]
    for iv = 1:numel(vsp)
        v = dir * vsp(iv);
        dur = min(1.2, 0.65 * xlm / max(abs(v), 1e-3));
        if dur < 0.35
            fprintf('  Setpoint %.2f m/s terlalu cepat untuk rel; lewati.\n', v);
            continue;
        end
        tail = 0.0;
        if abs(v) <= 0.12, tail = min(1.0, 0.15 * xlm / max(abs(v), 1e-3)); end
        bias = (Fk0/ku)*tanh(v/vs) + (beq0/ku)*v;
        bias = max(-0.95, min(0.95, bias));
        win = 20;
        if abs(v) <= 0.03, win = 40; end
        for r = 1:rep
            k = k + 1;
            fprintf('\n[%d/%d] v = %+0.3f m/s, ulangan %d/%d (durasi %.2f s, tail %.1f s)\n', ...
                k, size(rows,1), v, r, rep, dur, tail);
            input('  Cart di UJUNG rel yang berlawanan arah gerak, lalu Enter...', 's');
            say(s, 'ZERO');
            tag = sprintf('T1_%s_v%03d_r%d', arahTag(dir), round(1000*abs(v)), r);
            cmd = sprintf('VSWEEP %.4f %.3f %.4f 2.0 4.0 %d %.2f', ...
                v, dur, bias, win, tail);
            try
                d = runExp(s, cmd, tag, dataDir);
            catch ME
                fprintf('  Gagal: %s\n', ME.message);
                continue;
            end
            m = metrikVsweepT1(d, dur, tail);
            rows(k,:) = [v, m.vMean, m.uMean, m.uStd, m.vMin, m.vMax, d.aborted];
            fprintf('  v = %+.4f (min %+.4f, maks %+.4f) | u = %.4f +/- %.4f%s\n', ...
                m.vMean, m.vMin, m.vMax, m.uMean, m.uStd, ternaryS(d.aborted~=0,' | ABORT',''));
        end
    end
end
ok = isfinite(rows(:,2));
if any(ok)
    T = table(rows(ok,1), rows(ok,2), rows(ok,3), rows(ok,4), rows(ok,5), rows(ok,6), rows(ok,7), ...
        'VariableNames', {'v_setpoint','v_mean','u_mean','u_std','v_min','v_max','aborted'});
    out = fullfile(dataDir, sprintf('T1_ringkas_%s.csv', datestr(now,'yyyymmdd_HHMMSS')));
    writetable(T, out);
    fprintf('\nRingkasan T1: %s\n', out);
else
    fprintf('Tidak ada data T1 sah.\n');
end
end

function doT3(s, dataDir)
doHoldSweep(s, dataDir);
end

function doT4(s, dataDir)
doCoastSweep(s, dataDir);
end

function doT6(s, dataDir)
doB(s, dataDir);
end

function doT7(s, dataDir, isVal)
doRelease(s, dataDir, isVal);
end

function doT9()
fprintf('\n--- T9: validasi kontrol (firmware esp32_swingup) ---\n');
fprintf('T9 TIDAK dijalankan oleh firmware pengukuran ini.\n');
fprintf('Langkah:\n');
fprintf('  1. Unggah Program-(Code)/Swing-Up-Kit-Pendulum/esp32_swingup.\n');
fprintf('  2. Jalankan sw_fw_host.m: ARM 3 dengan TRIG 0, VISC 1, KICK 1, EST 0.\n');
fprintf('  3. Rekam 4 run: offset +10 dan -10 deg, 2 ulangan per kondisi.\n');
fprintf('  4. Simpan telemetri ke data/fw_*.mat; analisis memakai duty terukur.\n');
fprintf('Data T9 dipakai untuk validasi, bukan fitting parameter.\n');
end


function doT5(s, dataDir, S)
fprintf('\n--- T5: RUN pemeriksaan silang percepatan ---\n');
fprintf('Pendulum dilepas/diklem. Duty 0,50-1,00; 3 ulangan; dua arah; 0,5 s.\n');
fprintf('Fit trayektori penuh dilakukan di skrip analisis; di sini data disimpan.\n\n');
Mp = getf(S, 'Mp', 0.495);
say(s, 'UMAX 1.0');
say(s, sprintf('XLIM %.3f', xlimUjung(S)));
duties = 0.50:0.10:1.00;
rep = 3;
rows = nan(2*numel(duties)*rep, 5);
k = 0;
for dir = [1 -1]
    for id = 1:numel(duties)
        for r = 1:rep
            k = k + 1;
            fprintf('\n[%d/%d] RUN %+0.2f, ulangan %d/%d\n', k, size(rows,1), dir*duties(id), r, rep);
            input('  Cart di UJUNG rel yang berlawanan arah gerak, lalu Enter...', 's');
            say(s, 'ZERO');
            tag = sprintf('T5_%s_u%03d_r%d', arahTag(dir), round(100*duties(id)), r);
            try
                d = runExp(s, sprintf('RUN %.3f 0.5', dir*duties(id)), tag, dataDir);
            catch ME
                fprintf('  Gagal: %s\n', ME.message);
                continue;
            end
            a0 = aInit(d, 0.12);
            v05 = vfit(d, 0.55, 0.95);
            rows(k,:) = [dir, duties(id), a0, v05, d.aborted];
            fprintf('  a0 = %.3f m/s^2 | v(0,5 s) = %.3f m/s | aborted %d\n', a0, v05, d.aborted);
        end
    end
end
ok = isfinite(rows(:,3));
if any(ok)
    T = table(rows(ok,1), rows(ok,2), rows(ok,3), rows(ok,4), rows(ok,5), ...
        'VariableNames', {'arah','duty','a0_mps2','v05_mps','aborted'});
    out = fullfile(dataDir, sprintf('T5_ringkas_%s.csv', datestr(now,'yyyymmdd_HHMMSS')));
    writetable(T, out);
    fprintf('Ringkasan T5: %s\n', out);
end
end


function doT8(s, dataDir, S)
fprintf('\n--- T8: kekakuan tengah dan/atau TRI backlash ---\n');
fprintf('Pendulum DILEPAS. Cart di tengah, motor mati.\n');
fprintf('Mode: 1 = stiffness + TRI, 2 = stiffness saja, 3 = TRI saja.\n');
mode = input('Pilih mode T8 (1): ');
if isempty(mode), mode = 1; end
doStiff = ismember(mode, [1 2]);
doTri   = ismember(mode, [1 3]);
if ~doStiff && ~doTri
    fprintf('Mode tidak sah; dibatalkan.\n');
    return;
end
say(s, 'UMAX 0.60');
say(s, sprintf('XLIM %.3f', min(0.12, xlimTengah(S))));
say(s, 'FS 500');
input('Cart di TENGAH rel, lalu Enter untuk ZERO...', 's');
say(s, 'ZERO');

if doStiff
    fprintf('\nBagian A: simpangkan cart +-5/10/20/30 mm, lepas, rekam 2 s.\n');
    dispmm = [5 10 20 30];
    rep = 3;
    for sg = [1 -1]
        for id = 1:numel(dispmm)
            for r = 1:rep
                fprintf('\nStiffness: %+d mm, ulangan %d/%d\n', sg*dispmm(id), r, rep);
                fprintf('  Simpangkan cart %+d mm dengan batang lunak, tahan, lalu lepas\n', sg*dispmm(id));
                fprintf('  saat hitung mundur 3 s berjalan.\n');
                input('  Tekan Enter untuk mulai...', 's');
                tag = sprintf('T8_stiff_%s%02d_r%d', arahTag(sg), dispmm(id), r);
                try
                    d = runExp(s, 'REC 2 3', tag, dataDir);
                catch ME
                    fprintf('  Gagal: %s\n', ME.message);
                    continue;
                end
                dx = d.x - d.x(1);
                fprintf('  x awal %.2f mm, x akhir %.2f mm, rentang %.2f mm\n', ...
                    1e3*dx(1), 1e3*dx(end), 1e3*(max(dx)-min(dx)));
            end
        end
    end
end

if doTri
    ampTri = askNum('Peak duty TRI [duty] (0,20; naikkan bila perlu melewati breakaway)', 0.20);
    perTri = askNum('Periode TRI [s]', 2.0);
    cycTri = askNum('Siklus TRI', 3);
    ampTri = min(abs(ampTri), 0.95);
    umaxTri = min(1.0, max(0.60, ampTri + 0.05));
    fprintf('\nBagian B: duty triangular peak +-%.2f, perioda %.1f s, %d siklus.\n', ...
        ampTri, perTri, round(cycTri));
    say(s, sprintf('UMAX %.2f', umaxTri));
    fprintf('Backlash: TRI peak %.2f, 2 ulangan.\n', ampTri);
    for r = 1:2
        input('  Cart di TENGAH rel, lalu Enter...', 's');
        say(s, 'ZERO');
        tag = sprintf('T8_tri_%03d_r%d', round(100*ampTri), r);
        cmdTri = sprintf('TRI %.3f %.2f %d', ampTri, perTri, round(cycTri));
        try
            d = runExp(s, cmdTri, tag, dataDir);
        catch ME
            fprintf('  Gagal: %s\n', ME.message);
            continue;
        end
        fprintf('  TRI selesai: x rentang %.2f mm\n', 1e3*(max(d.x)-min(d.x)));
    end
end

fprintf(['\nCatatan: fit kx/bx dan histeresis dilakukan di skrip analisis.\n' ...
    'T8 hanya perlu diulang bila T9 menunjukkan osilasi cart.\n']);
end


function doC8(s, dataDir, S)
fprintf('\n--- C8: tunda aktuator dan loop ---\n');
fprintf('Step duty 0 -> 0,8 selama 100 ms, rekam 1 s pada 1000 Hz.\n');
fprintf('Pendulum dilepas; cart di ujung rel.\n\n');
say(s, 'UMAX 1.0');
say(s, sprintf('XLIM %.3f', xlimUjung(S)));
say(s, 'FS 1000');
for dir = [1 -1]
    for r = 1:3
        fprintf('\n[%s %d/3] step %+0.1f\n', arahTag(dir), r, dir*0.8);
        input('  Cart di ujung rel yang berlawanan arah, lalu Enter...', 's');
        say(s, 'ZERO');
        tag = sprintf('C8_%s_r%d', arahTag(dir), r);
        try
            d = runExp(s, sprintf('RUN %.1f 1.0', dir*0.8), tag, dataDir);
        catch ME
            fprintf('  Gagal: %s\n', ME.message);
            continue;
        end
        i0 = find(abs(d.u) > 0.05, 1, 'first');
        if ~isempty(i0)
            fprintf('  step terdeteksi pada sampel %d (t = %.4f s); data tersimpan.\n', ...
                i0, d.t(i0));
        end
    end
end
say(s, 'FS 500');
fprintf('C8 selesai. Analisis tunda dilakukan di skrip analisis.\n');
end

