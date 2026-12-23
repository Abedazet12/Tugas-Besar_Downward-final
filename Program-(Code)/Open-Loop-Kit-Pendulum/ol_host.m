function out = ol_host(action, varargin)
%OL_HOST Host MATLAB untuk firmware open-loop kit 2 (REL / STEP / FORCE).
%
%   ol_host('open','COM5')            buka port, baca #CFG
%   ol_host('close')                  tutup port
%   ol_host('cmd','SHOW')             kirim perintah mentah
%   ol_host('status')                 struct konfigurasi firmware
%   ol_host('zero')                   ZERO (pendulum menggantung, cart tengah)
%   R = ol_host('rel', 4)             rekam pelepasan dari tegak (u = 0)
%   R = ol_host('step', 0.8, 100)     step duty 0,8 selama 100 ms
%   R = ol_host('force', 0.75, 1.09, 6)   forcing DOUBLET 6 s
%   R = ol_host('force', 0.75, 1.09, 6, 1)  gelombang SINE
%   ol_host('jog', 0.8, 300)          cek polaritas motor (open-loop)
%   ol_host('plot', R)                gambar x, phi, u
%   ol_host('save', R, 'rel_5deg')    simpan .mat + .csv + meta .txt
%   ol_host('selftest')               uji parser tanpa hardware
%
%   Data mentah yang disimpan adalah count encoder; konversi ke meter/rad
%   memakai xpc/thpc dari header #BEGIN, sehingga data dapat diolah ulang.
%   Konvensi: theta dari vertikal bawah, phi = wrap(theta - pi).
%
%   Verifikasi: checkcode + selftest (tanpa hardware). Belum diuji di kit.

persistent S
if isempty(S)
    S = struct('sp', [], 'port', '', 'baud', 115200, 'cfg', struct());
end

switch lower(action)
    case 'open'
        port = varargin{1};
        baud = 115200;
        if numel(varargin) >= 2 && ~isempty(varargin{2}), baud = varargin{2}; end
        if ~isempty(S.sp)
            try
                delete(S.sp);
            catch
            end
            S.sp = [];
        end
        S.sp = serialport(port, baud, "Timeout", 30);
        configureTerminator(S.sp, "LF");
        flush(S.sp);
        S.port = port; S.baud = baud;
        % SHOW membuang banner boot yang mungkin masih tersisa.
        lines = sendCmd(S.sp, 'SHOW', ["#CFG" "#ERR"], 60);
        S.cfg = parseCfg(lines);
        fprintf('Terbuka %s @ %d. Firmware: %s\n', port, baud, S.cfg.fw);
        out = S.cfg;

    case 'close'
        if ~isempty(S.sp)
            try
                writeline(S.sp, 'STOP');
            catch
            end
            try
                delete(S.sp);
            catch
            end
            S.sp = [];
        end
        out = true;

    case 'stop'
        ensureOpen(S);
        writeline(S.sp, 'STOP');
        out = true;

    case 'cmd'
        ensureOpen(S);
        out = sendCmd(S.sp, varargin{1}, ["#OK" "#ERR" "#CFG" "#POS"], 80);

    case 'status'
        ensureOpen(S);
        lines = sendCmd(S.sp, 'SHOW', ["#CFG" "#ERR"], 60);
        S.cfg = parseCfg(lines);
        out = S.cfg;

    case 'zero'
        ensureOpen(S);
        out = sendCmd(S.sp, 'ZERO', ["#OK" "#ERR"], 20);

    case 'rel'
        ensureOpen(S);
        dur = 4.0; cd = 3;
        if numel(varargin) >= 1 && ~isempty(varargin{1}), dur = varargin{1}; end
        if numel(varargin) >= 2 && ~isempty(varargin{2}), cd  = varargin{2}; end
        cmd = sprintf('REL %.3f %d', dur, round(cd));
        out = runCapture(S, cmd, struct('test','REL','dur',dur,'countdown',cd));

    case 'step'
        ensureOpen(S);
        duty = varargin{1};
        ms   = varargin{2};
        dur  = 0.20 + ms/1000 + 1.0;
        cd   = 1;
        if numel(varargin) >= 3 && ~isempty(varargin{3}), dur = varargin{3}; end
        if numel(varargin) >= 4 && ~isempty(varargin{4}), cd  = varargin{4}; end
        cmd = sprintf('STEP %.4f %d %.3f %d', duty, round(ms), dur, round(cd));
        out = runCapture(S, cmd, struct('test','STEP','duty',duty,'ms',ms, ...
                                        'dur',dur,'countdown',cd));

    case 'force'
        ensureOpen(S);
        duty = varargin{1};
        freq = varargin{2};
        dur  = varargin{3};
        wave = 0; cd = 1;
        if numel(varargin) >= 4 && ~isempty(varargin{4}), wave = varargin{4}; end
        if numel(varargin) >= 5 && ~isempty(varargin{5}), cd   = varargin{5}; end
        cmd = sprintf('FORCE %.4f %.4f %.3f %d %d', duty, freq, dur, wave, round(cd));
        out = runCapture(S, cmd, struct('test','FORCE','duty',duty,'freq',freq, ...
                                        'dur',dur,'wave',wave,'countdown',cd));

    case 'jog'
        ensureOpen(S);
        duty = varargin{1};
        ms = 300;
        if numel(varargin) >= 2 && ~isempty(varargin{2}), ms = varargin{2}; end
        sendCmd(S.sp, sprintf('JOG %.3f %d', duty, round(ms)), ["#POS" "#ERR"], 40);
        out = true;

    case 'plot'
        plotRun(varargin{1});
        out = true;

    case 'save'
        R = varargin{1};
        tag = 'run';
        if numel(varargin) >= 2 && ~isempty(varargin{2}), tag = varargin{2}; end
        out = saveRun(R, tag);

    case 'selftest'
        out = selftest();

    otherwise
        error('ol_host:action', 'Aksi tidak dikenal: %s', action);
end
end

% ======================================================================
function ensureOpen(S)
if isempty(S.sp)
    error('ol_host:port', 'Port belum dibuka. Jalankan ol_host(''open'',''COMx'').');
end
end

function lines = sendCmd(sp, txt, expect, maxLines)
% Kirim satu perintah dan baca sampai salah satu awalan `expect` muncul.
writeline(sp, txt);
lines = strings(0,1);
for k = 1:maxLines
    ln = strtrim(readline(sp));
    lines(end+1,1) = ln; %#ok<AGROW>
    if startsWith(ln, "#ERR")
        error('ol_host:fw', '%s', ln);
    end
    for e = expect
        if startsWith(ln, e), return; end
    end
end
error('ol_host:timeout', 'Tidak ada balasan yang diharapkan untuk "%s".', txt);
end

function cfg = parseCfg(lines)
cfg = struct('fw', "", 'raw', lines);
for i = 1:numel(lines)
    ln = lines(i);
    if ~startsWith(ln, "#CFG"), continue; end
    tok = regexp(ln, '(\w+)=([^\s]+)', 'tokens');
    for k = 1:numel(tok)
        key = tok{k}{1}; val = tok{k}{2};
        num = str2double(val);
        if isnan(num), cfg.(key) = val; else, cfg.(key) = num; end
    end
end
end

% ======================================================================
function R = runCapture(S, cmd, args)
% Kirim perintah uji, tunggu #GO, baca header #BEGIN, n baris data, #END.
sp = S.sp;
writeline(sp, cmd);
logLines = strings(0,1);

try
    goSeen = false;
    for k = 1:200
        ln = strtrim(readline(sp));
        logLines(end+1,1) = ln; %#ok<AGROW>
        if startsWith(ln, "#GO"), goSeen = true; break; end
        if startsWith(ln, "#ERR"), error('ol_host:fw', '%s', ln); end
    end
    if ~goSeen, error('ol_host:timeout', 'Tidak menerima #GO.'); end

    hdr = "";
    for k = 1:8
        ln = strtrim(readline(sp));
        logLines(end+1,1) = ln; %#ok<AGROW>
        if startsWith(ln, "#BEGIN"), hdr = ln; break; end
        if startsWith(ln, "#ERR"), error('ol_host:fw', '%s', ln); end
    end
    if hdr == "", error('ol_host:timeout', 'Tidak menerima #BEGIN.'); end

    h = parseHeader(hdr);
    n = round(h.n);
    if ~isfinite(n) || n < 2
        error('ol_host:header', 'Jumlah sampel tidak valid pada header: %s', hdr);
    end

    raw = zeros(n, 4);
    for i = 1:n
        ln = strtrim(readline(sp));
        v = sscanf(ln, '%d,%d,%d,%d');
        if numel(v) < 4
            error('ol_host:data', 'Baris data %d rusak: "%s"', i, ln);
        end
        raw(i,:) = v(:)';
    end

    endLn = strtrim(readline(sp));
    logLines(end+1,1) = endLn;
    if ~startsWith(endLn, "#END")
        warning('ol_host:end', 'Penanda #END tidak ditemukan (dapat "%s").', endLn);
    end
catch err
    try
        writeline(sp, 'STOP');
    catch
    end
    rethrow(err);
end

R = buildRun(h, raw, args, logLines, S.port);
cfg = S.cfg;
if isfield(cfg, 'fs') && abs(cfg.fs - R.fs) > 1e-6
    fprintf('Catatan: fs header %.1f Hz (CFG %.1f Hz).\n', R.fs, cfg.fs);
end
fprintf('Rekaman %s: %d sampel, %.2f s @ %.0f Hz, aborted=%d\n', ...
        R.test, numel(R.t), R.t(end) + 1/R.fs, R.fs, R.aborted);
end

function h = parseHeader(hdr)
parts = split(strtrim(hdr));
h = struct('name', "", 'n', 0);
if numel(parts) >= 2, h.name = parts(2); end
tok = regexp(hdr, '(\w+)=([^\s]+)', 'tokens');
for k = 1:numel(tok)
    key = tok{k}{1}; val = tok{k}{2};
    num = str2double(val);
    if isnan(num), h.(key) = val; else, h.(key) = num; end
end
h.name = upper(char(h.name));
end

function R = buildRun(h, raw, args, logLines, port)
i   = raw(:,1);
u   = raw(:,2) / 1000;
cx  = raw(:,3);
cth = raw(:,4);
fs  = h.fs;
t   = i / fs;
x   = (cx - h.refx) * h.xpc;
th  = (cth - h.refth) * h.thpc;
phi = wrapPi(th - pi);

R = struct();
R.test   = char(h.name);
R.t      = t;
R.x      = x;
R.theta  = th;
R.phi    = phi;
R.u      = u;
R.fs     = fs;
R.cx     = cx;
R.cth    = cth;
R.aborted = logical(h.aborted);
R.overrun = h.overrun;
R.meta   = struct('header', h, 'args', args, 'port', port, ...
                  'snapshot', datetime('now'), 'log', logLines);
end

function y = wrapPi(a)
y = mod(a + pi, 2*pi) - pi;
end

% ======================================================================
function plotRun(R)
t = R.t;
figure('Name', sprintf('Open-loop %s', R.test));

subplot(3,1,1);
plot(t, 1e3*R.x, 'b'); grid on;
ylabel('x [mm]'); title(sprintf('%s — posisi cart', R.test));

subplot(3,1,2);
plot(t, R.phi*180/pi, 'r'); grid on;
ylabel('\phi [deg]'); title('simpangan pendulum dari tegak');

subplot(3,1,3);
stairs(t, R.u, 'k'); grid on;
ylabel('u [duty]'); xlabel('t [s]'); title('perintah duty (open-loop)');
ylim([-1.05 1.05]);
end

% ======================================================================
function f = saveRun(R, tag)
here = fileparts(mfilename('fullpath'));
outDir = fullfile(here, 'data');
if ~isfolder(outDir), mkdir(outDir); end
stamp = char(datetime('now', 'Format', 'yyyyMMdd_HHmmss'));
base = sprintf('ol_%s_%s', tag, stamp);

T = table(R.t, R.x, R.phi, R.u, R.cx, R.cth, ...
    'VariableNames', {'t_s','x_m','phi_rad','u_duty','count_x','count_theta'});
csvFile = fullfile(outDir, [base '.csv']);
writetable(T, csvFile);
matFile = fullfile(outDir, [base '.mat']);
save(matFile, 'R');

txtFile = fullfile(outDir, [base '.meta.txt']);
fid = fopen(txtFile, 'w');
fprintf(fid, 'test=%s\n', R.test);
fprintf(fid, 'waktu=%s\n', char(R.meta.snapshot));
fprintf(fid, 'port=%s\n', R.meta.port);
fprintf(fid, 'header=%s\n', R.meta.header.header);
fprintf(fid, 'fs=%.3f n=%d\n', R.fs, numel(R.t));
fprintf(fid, 'args=%s\n', char(jsonencode(R.meta.args)));
fprintf(fid, '--- log firmware ---\n');
for k = 1:numel(R.meta.log)
    fprintf(fid, '%s\n', R.meta.log(k));
end
fclose(fid);

f = struct('csv', csvFile, 'mat', matFile, 'meta', txtFile);
fprintf('Disimpan:\n  %s\n  %s\n  %s\n', csvFile, matFile, txtFile);
end

% ======================================================================
function msg = selftest()
% Bangun capture sintetis dan uji parser tanpa hardware.
hdr = "#BEGIN REL fs=500.000 n=5 xpc=4.16666667e-05 thpc=0.00157079633 " + ...
      "refx=0 refth=0 dir=-1 xok=1 thok=1 aborted=0 overrun=0";
raw = [0 0 0 2000; 1 0 1 2001; 2 0 2 2002; 3 0 3 2003; 4 0 4 2004];
h = parseHeader(hdr);
if h.n ~= 5 || abs(h.fs - 500) > 1e-9
    error('ol_host:selftest', 'Header salah diurai.');
end
if abs(h.xpc - 4.16666667e-05) > 1e-12
    error('ol_host:selftest', 'xpc salah diurai.');
end
R = buildRun(h, raw, struct('test','REL'), "uji", 'SELFTEST');
if numel(R.t) ~= 5 || abs(R.t(2) - 0.002) > 1e-12
    error('ol_host:selftest', 'Waktu salah.');
end
if abs(R.theta(1) - pi) > 1e-6
    error('ol_host:selftest', 'theta awal salah: %g', R.theta(1));
end
if abs(R.phi(1)) > 1e-6
    error('ol_host:selftest', 'phi awal harus 0 saat tegak.');
end
if abs(R.x(3) - 2*4.16666667e-05) > 1e-12
    error('ol_host:selftest', 'Konversi x salah.');
end
msg = sprintf('SELFTEST OK: n=%d, fs=%.1f, phi(0)=%.3f rad, x(3)=%.3f mm', ...
              numel(R.t), R.fs, R.phi(1), 1e3*R.x(3));
fprintf('%s\n', msg);
end
