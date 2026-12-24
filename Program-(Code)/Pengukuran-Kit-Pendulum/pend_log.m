%% PEND_LOG  Logging data ESP32 untuk Langkah B dan C
%  EL4031 Sistem Kendali Multivariabel
%  Pasangan firmware: esp32_pengukuran_pendulum.ino
%
%  Kebutuhan : MATLAB R2019b+ (serialport), Control System Toolbox tidak wajib.
%  Cara pakai: buka file ini di MATLAB, tekan Run, lalu pilih menu.
%              Tutup Serial Monitor Arduino IDE sebelum menghubungkan.
%
%  Data disimpan di folder ./data sebagai .mat (struct d) dan .csv.
%  Setiap percobaan dijalankan satu per satu dari menu; tidak ada urutan
%  otomatis. Firmware hanya mengeksekusi perintah yang dikirim.
%
%  Struktur d:
%    d.t      waktu [s]              d.u      duty [-]
%    d.x      posisi cart [m]        d.th     sudut pendulum [rad]
%    d.xc     count cart             d.thc    count pendulum
%    d.fs, d.xpc, d.thpc, d.refx, d.refth, d.xok, d.thok
%    d.name (REC/SQ/PRBS/PULSE/RUN/RAMP/PULSES/PDM/COAST), d.cmd, d.tag, d.waktu
%
%  Uji model plant (menu 14-19), untuk memvalidasi parameter di rezim yang
%  dipakai swing-up: duty sampai 1,0 dan kecepatan di atas 0,3 m/s.
%    14. sapuan duty 0,70-1,00 (RUN)  -> v_ss dan a(0) di duty tinggi
%    15. ramp terekam (RAMP)          -> breakaway per arah
%    16. pulsa pendek (PULSES)        -> stiction di bawah gaya impuls
%    17. PDM 100 Hz (PDM) vs RUN      -> gaya rata-rata efektif aktuator
%    18. coast-down (COAST)           -> gesekan sebagai fungsi kecepatan
%    19. dorong tangan, motor mati (REC) -> gesekan mekanis tanpa motor
%    20. sapuan COAST multi-kecepatan -> F5 diulang (banyak v0, banyak ulangan)
%    21. sapuan BRAKE                 -> redaman total b_x + b_em (motor
%        dihubung-singkat). Selisih dengan menu 20 memberi komponen b_em.
%
%  Catatan BRAKE: pada DRIVER_MODE 2, setMotor(0) mematikan EN sehingga motor
%  terbuka (high-Z) dan hanya b_x yang terukur. Perintah BRAKE menutup kedua
%  keluaran H-bridge (EN=1, IN1=IN2=1) sehingga timbul pengereman dinamik.
%  Firmware harus sudah memuat perintah BRAKE (esp32_pengukuran_pendulum.ino).
%
%  Catatan: lolos checkcode MATLAB R2024b (tanpa error sintaks); belum
%  dijalankan dengan perangkat serial pada sesi ini.

clear; clc; close all;

BAUD = 115200;                       % harus sama dengan SERIAL_BAUD firmware
scriptDir = fileparts(mfilename('fullpath'));
if isempty(scriptDir), scriptDir = pwd; end
dataDir = fullfile(scriptDir, 'data');
if ~exist(dataDir, 'dir'), mkdir(dataDir); end

s = [];                              % serialport object
fprintf('=====================================================\n');
fprintf(' PEND_LOG — logging Langkah B dan C\n');
fprintf(' Baud %d | data: %s\n', BAUD, dataDir);
fprintf('=====================================================\n');

while true
    fprintf('\n---------------- MENU ----------------\n');
    fprintf('  1. Hubungkan serial\n');
    fprintf('  2. Tampilkan status (#CFG / #REF / #POS)\n');
    fprintf('  3. ZERO (cart tengah, pendulum menggantung)\n');
    fprintf('  4. Kalibrasi posisi cart (CALX)\n');
    fprintf('  5. Kalibrasi sudut pendulum (CALTH)\n');
    fprintf('  6. Langkah B : rekam osilasi bebas (REC)\n');
    fprintf('  7. Langkah C1/C2 : gelombang persegi (SQ)\n');
    fprintf('  8. Langkah C3 : PRBS\n');
    fprintf('  9. Cek tanda (PULSE)\n');
    fprintf(' 10. Deadzone (DZ +1 dan -1)\n');
    fprintf(' 11. Monitor 10 s\n');
    fprintf(' 12. Stop motor (X)\n');
    fprintf(' 13. Putuskan serial\n');
    fprintf(' --- uji model plant (duty tinggi, gesekan, stiction, PDM) ---\n');
    fprintf(' 14. Uji A: sapuan duty 0,70-1,00 (RUN)\n');
    fprintf(' 15. Uji B: ramp terekam (RAMP)\n');
    fprintf(' 16. Uji C: pulsa pendek (PULSES)\n');
    fprintf(' 17. Uji D: PDM 100 Hz vs duty kontinu\n');
    fprintf(' 18. Uji E: coast-down (COAST)\n');
    fprintf(' 19. Uji F: dorong tangan, motor mati (REC)\n');
    fprintf(' 20. Uji E1: sapuan COAST multi-kecepatan (F5 diulang)\n');
    fprintf(' 21. Uji E2: sapuan BRAKE (motor dihubung-singkat)\n');
    fprintf('  0. Keluar\n');
    fprintf('--------------------------------------\n');

    p = input('Pilih menu: ');
    if isempty(p), continue; end

    switch p
        case 0
            break;

        case 1
            if ~isempty(s)
                clear s; s = [];
            end
            port = input('Port (mis. COM5): ', 's');
            if isempty(port), port = 'COM5'; end
            try
                s = connectSerial(port, BAUD);
            catch ME
                fprintf('Gagal membuka %s: %s\n', port, ME.message);
                s = [];
            end

        case 2
            if isempty(s), warnNoSerial(); else, say(s, 'SHOW'); end

        case 3
            if isempty(s), warnNoSerial(); else, doZero(s); end

        case 4
            if isempty(s), warnNoSerial(); else, doCalX(s); end

        case 5
            if isempty(s), warnNoSerial(); else, doCalTh(s); end

        case 6
            if isempty(s), warnNoSerial(); else, doB(s, dataDir); end

        case 7
            if isempty(s), warnNoSerial(); else, doSQ(s, dataDir); end

        case 8
            if isempty(s), warnNoSerial(); else, doPRBS(s, dataDir); end

        case 9
            if isempty(s), warnNoSerial(); else, doPulse(s, dataDir); end

        case 10
            if isempty(s), warnNoSerial(); else, doDZ(s); end

        case 11
            if isempty(s), warnNoSerial(); else, doMon(s, 10); end

        case 12
            if isempty(s), warnNoSerial(); else, doStop(s); end

        case 13
            if ~isempty(s)
                clear s; s = [];
                fprintf('Serial diputus.\n');
            else
                fprintf('Serial memang belum terhubung.\n');
            end

        case 14
            if isempty(s), warnNoSerial(); else, doRunSweep(s, dataDir); end

        case 15
            if isempty(s), warnNoSerial(); else, doRamp(s, dataDir); end

        case 16
            if isempty(s), warnNoSerial(); else, doPulses(s, dataDir); end

        case 17
            if isempty(s), warnNoSerial(); else, doPDMcompare(s, dataDir); end

        case 18
            if isempty(s), warnNoSerial(); else, doCoast(s, dataDir); end

        case 19
            if isempty(s), warnNoSerial(); else, doHandPush(s, dataDir); end

        case 20
            if isempty(s), warnNoSerial(); else, doCoastSweep(s, dataDir, false); end

        case 21
            if isempty(s), warnNoSerial(); else, doCoastSweep(s, dataDir, true); end

        otherwise
            fprintf('Pilihan tidak dikenal.\n');
    end
end

if ~isempty(s)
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

raw = zeros(N, 4);
for k = 1:N
    ln = readline(s);
    v = sscanf(ln, '%f,%f,%f,%f');
    if numel(v) ~= 4
        error('Data tidak lengkap pada sampel %d: "%s"', k, ln);
    end
    raw(k, :) = v.';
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

if ~d.xok || ~d.thok
    warning('Referensi belum valid saat rekaman (xok=%d, thok=%d).', d.xok, d.thok);
end

[base, matFile, csvFile] = saveData(d, tag, dataDir);
fprintf('Data: %s | %.2f s @ %.0f Hz | overrun %d | aborted %d\n', ...
    h.name, N/h.fs, h.fs, h.overruns, h.aborted);
fprintf('Tersimpan:\n  %s\n  %s\n', matFile, csvFile);
fprintf('(base: %s)\n', base);

plotData(d);
end

function h = parseHeader(hdr)
h = struct('name', '', 'fs', NaN, 'n', 0, 'xpc', NaN, 'thpc', NaN, ...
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
fprintf('\n--- Langkah B: osilasi bebas pendulum ---\n');
fprintf('1. Kunci cart di tengah rel dengan klem kaku.\n');
fprintf('2. Gantung pendulum, lalu ZERO.\n');
fprintf('3. Simpangkan 10-15 derajat dan tahan.\n');
fprintf('4. Setelah Enter, rekaman mulai dengan hitung mundur 3 s;\n');
fprintf('   lepaskan pendulum tanpa dorongan saat hitung mundur.\n');
input('Tekan Enter untuk ZERO + mulai...', 's');
say(s, 'ZERO');
dur = input('Durasi rekam [s] (25): ');
if isempty(dur), dur = 25; end
runExp(s, sprintf('REC %.2f 3', dur), 'B_osilasi', dataDir);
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

function doDZ(s)
fprintf('\n--- Deadzone ---\n');
fprintf('Cart di tengah, pendulum dilepas/terikat sesuai rencana.\n');
fprintf('Pastikan sudah ZERO (menu 3) sebelum DZ.\n');
um = input('Duty maksimum (0.40): ');
if isempty(um), um = 0.40; end
rate = input('Rate [duty/s] (0.10): ');
if isempty(rate), rate = 0.10; end
input('Tekan Enter untuk ZERO + mulai DZ...', 's');
say(s, 'ZERO');
for dirn = [1 -1]
    flush(s);
    writeline(s, sprintf('DZ %d %.3f %.3f', dirn, um, rate));
    t0 = tic;
    got = false;
    while toc(t0) < 30
        if s.NumBytesAvailable > 0
            ln = strtrim(readline(s));
            if startsWith(ln, '#DZ')
                fprintf('%s\n', ln);
                got = true;
                break;
            end
            if ~isempty(ln), disp(ln); end
        else
            pause(0.02);
        end
    end
    if ~got
        fprintf('Tidak ada balasan #DZ untuk arah %+d.\n', dirn);
    end
end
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
fprintf('Tujuan: breakaway per arah, TEREKAM (DZ lama hanya melaporkan duty).\n');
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
cfg = [1.0 20 80; 1.0 20 30; 0.8 20 80];    % [duty ton_ms toff_ms]
dur = input('Durasi tiap run [s] (3.0): ');
if isempty(dur), dur = 3.0; end
say(s, 'UMAX 1.0');
say(s, 'XLIM 0.12');
rows = nan(size(cfg, 1), 5);    % [duty q v_mean dx_mm n_pulsa]
for k = 1:size(cfg, 1)
    fprintf('\n[%d/%d] duty %.2f, ton %d ms, toff %d ms\n', k, size(cfg, 1), ...
        cfg(k, 1), cfg(k, 2), cfg(k, 3));
    input('  Taruh cart di TENGAH rel, lalu Enter...', 's');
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
qs = input('Fraksi q (mis. [0.3 0.5]): ');
if isempty(qs), qs = [0.3 0.5]; end
freq = input('Frekuensi PDM [Hz] (100): ');
if isempty(freq), freq = 100; end
dur = input('Durasi tiap run [s] (2.0): ');
if isempty(dur), dur = 2.0; end
say(s, 'UMAX 1.0');
say(s, 'XLIM 0.12');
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
[beq, Fk, R2, vs, as] = fitFriction(d, Mp);
fprintf('\nFit perlambatan (motor mati):\n');
fprintf('  |a| = %.2f*|v| + %.2f   (R^2 = %.3f)\n', beq/Mp, Fk/Mp, R2);
fprintf('  beq = %.2f N.s/m   Fk = %.2f N\n', beq, Fk);
fprintf('  v maks pada segmen = %.3f m/s\n', max(abs(vs)));
fprintf(['\nTafsir: bila Fk hasil fit JAUH lebih kecil dari 3,94 N, model gesekan\n' ...
    'konstan kita terlalu pesimistis dan swing-up mungkin layak.\n']);
figure('Name', 'Uji E: gesekan vs kecepatan');
plot(abs(vs), abs(as), '.', 'MarkerSize', 6); grid on; hold on;
m = abs(d.u) < 0.02 & abs(vs) > 0.02;
if nnz(m) > 10
    p = polyfit(abs(vs(m)), abs(as(m)), 1);
    vv = linspace(0, max(abs(vs(m))), 20);
    plot(vv, polyval(p, vv), 'r-', 'LineWidth', 1.5);
    legend('data', 'fit linier', 'Location', 'northwest');
end
xlabel('|v| [m/s]'); ylabel('|a| [m/s^2]');
title('Perlambatan saat motor mati');
end


function doCoastSweep(s, dataDir, useBrake)
% Sapuan panjang pulsa untuk F5 (COAST) atau F5b (BRAKE).
% Tujuan: banyak titik perlambatan pada rentang kecepatan lebih lebar dan
% dengan ulangan, agar Fk dan beq dapat dipisahkan. Parameter TIDAK difit di
% sini; fitting dilakukan terpisah setelah data terkumpul.
if useBrake
    nmCmd = 'BRAKE';  tagPre = 'UJI_brake';
    fprintf('\n--- Uji E2: sapuan BRAKE (pulsa lalu motor dihubung-singkat) ---\n');
    fprintf('Fase lambat memakai pengereman dinamik: redaman = b_x + b_em.\n');
    fprintf('Jalankan juga menu 20 (COAST) sebagai pembanding.\n\n');
else
    nmCmd = 'COAST';  tagPre = 'UJI_coast';
    fprintf('\n--- Uji E1: sapuan COAST (pulsa lalu motor bebas) ---\n');
    fprintf('Fase lambat memakai motor terbuka (EN=0): redaman = b_x saja.\n\n');
end
fprintf('Persiapan: pendulum DILEPAS/diklem, rel waterpass, cart mulai di ujung\n');
fprintf('rel yang berlawanan dengan arah gerak. Uji satu kali dulu untuk memastikan\n');
fprintf('cart tidak menabrak ujung rel sebelum pulsa selesai.\n\n');

duty = input('Duty pulsa (1.0): ');
if isempty(duty), duty = 1.0; end
tons = input('Panjang pulsa [ms], mis. [120 160 200 250 300]: ');
if isempty(tons), tons = [120 160 200 250 300]; end
rep  = input('Ulangan per titik (3): ');
if isempty(rep), rep = 3; end
rec  = input('Durasi rekam tiap run [s] (5): ');
if isempty(rec), rec = 5; end
sgn  = input('Arah pulsa (+1 atau -1) (1): ');
if isempty(sgn), sgn = 1; end

say(s, sprintf('UMAX %.2f', max(abs(duty), 0.05)));
say(s, 'XLIM 0.12');

n = numel(tons) * rep;
baris = nan(n, 6);            % [ton v0 jarak t_berhenti aborted overruns]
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
        baris(k, :) = [tons(it), v0, 1e3*dx, tb, d.aborted, d.overruns];
        if d.aborted, suf = ' | ABORT'; else, suf = ''; end
        fprintf('  v(akhir pulsa) = %.3f m/s | jarak berhenti = %6.1f mm | t = %.3f s%s\n', ...
            v0, 1e3*dx, tb, suf);
    end
end

ok = ~isnan(baris(:, 2));
if any(ok)
    T = table(baris(ok,1), baris(ok,2), baris(ok,3), baris(ok,4), baris(ok,5), ...
        'VariableNames', {'ton_ms','v0_mps','jarak_berhenti_mm','t_berhenti_s','aborted'});
    out = fullfile(dataDir, sprintf('%s_sweep_%s.csv', lower(tagPre), ...
        datestr(now, 'yyyymmdd_HHMMSS')));
    writetable(T, out);
    fprintf('\nRingkasan disimpan: %s\n', out);
    fprintf('%6s %10s %12s %10s\n', 'ton', 'v0 [m/s]', 'jarak [mm]', 't [s]');
    for i = 1:size(T, 1)
        fprintf('%6d %10.3f %12.1f %10.3f\n', T.ton_ms(i), T.v0_mps(i), ...
            T.jarak_berhenti_mm(i), T.t_berhenti_s(i));
    end
    fprintf(['\nCatatan: fitting Fk/beq TIDAK dilakukan di sini. Kumpulkan dulu\n' ...
        'data COAST dan BRAKE pada beberapa v0, lalu olah bersama di skrip analisis.\n']);
else
    fprintf('Tidak ada data sah.\n');
end
fprintf(['\nUMAX/XLIM tersimpan di Preferences. Kirim DEFAULTS (atau UMAX 0.6 dan\n' ...
    'XLIM 0.20) setelah selesai agar pengukuran lain tidak terpotong.\n']);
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
fprintf('\n--- Uji F: dorong tangan, motor mati (REC) ---\n');
fprintf('Tujuan: gesekan mekanis carriage tanpa motor (cek apakah ada yang\n');
fprintf('mengikat). Model kita memakai Fk = 3,94 N, setara mu = 0,81, yang\n');
fprintf('tidak wajar untuk carriage beroda.\n\n');
fprintf('Persiapan: bandul DILEPAS/DIKLEM, rel waterpass, motor TIDAK diberi duty.\n');
fprintf('Setelah hitung mundur, dorong cart pelan dengan tangan sekali, lalu lepas.\n\n');
dur = input('Durasi rekam [s] (8): ');
if isempty(dur), dur = 8; end
input('Tekan Enter untuk mulai...', 's');
say(s, 'ZERO');
d = runExp(s, sprintf('REC %.2f 3', dur), 'UJI_dorong', dataDir);
Mp = input('Massa total Mp [kg] (0.495): ');
if isempty(Mp), Mp = 0.495; end
[beq, Fk, R2, vs, as] = fitFriction(d, Mp);
fprintf('\nFit dorong tangan:\n');
fprintf('  |a| = %.2f*|v| + %.2f   (R^2 = %.3f)\n', beq/Mp, Fk/Mp, R2);
fprintf('  beq = %.2f N.s/m   Fk = %.2f N\n', beq, Fk);
fprintf('  v maks = %.3f m/s\n', max(abs(vs)));
fprintf(['\nTafsir: Fk tangan < 1,5 N berarti carriage ini jauh lebih ringan dari\n' ...
    'yang diidentifikasi (3,94 N). Gesekan 3,94 N menandakan belt terlalu\n' ...
    'kencang, bearing kotor, atau rel tidak lurus.\n']);
figure('Name', 'Uji F: gesekan dorong tangan');
plot(abs(vs), abs(as), '.', 'MarkerSize', 6); grid on; hold on;
m = abs(vs) > 0.02;
if nnz(m) > 10
    p = polyfit(abs(vs(m)), abs(as(m)), 1);
    vv = linspace(0, max(abs(vs(m))), 20);
    plot(vv, polyval(p, vv), 'r-', 'LineWidth', 1.5);
    legend('data', 'fit linier', 'Location', 'northwest');
end
xlabel('|v| [m/s]'); ylabel('|a| [m/s^2]');
title('Perlambatan setelah dorongan tangan');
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


function [beq, Fk, R2, vs, as] = fitFriction(d, Mp)
% Fit |a| = (beq*|v| + Fk)/Mp pada bagian motor mati.
vs = gradient(movmean(d.x, 5), 1 / d.fs);
as = gradient(movmean(vs, 9), 1 / d.fs);
m = abs(d.u) < 0.02 & abs(vs) > 0.02;
beq = NaN; Fk = NaN; R2 = NaN;
if nnz(m) < 10, return; end
v = abs(vs(m)); a = abs(as(m));
p = polyfit(v, a, 1);
beq = p(1) * Mp; Fk = p(2) * Mp;
yh = polyval(p, v);
ss = sum((a - yh).^2);
sst = sum((a - mean(a)).^2);
if sst > 0, R2 = 1 - ss / sst; else, R2 = NaN; end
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
