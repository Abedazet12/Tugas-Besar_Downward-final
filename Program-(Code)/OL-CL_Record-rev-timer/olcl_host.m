function out = olcl_host(action, varargin)
%OLCL_HOST Host MATLAB tunggal untuk firmware esp32_olcl_rev (open-loop + closed-loop).
%
%   Firmware rev-timer = basis Swing-Up-Kit-Pendulum_PDM + mesin uji open-loop
%   + CLMODE + PDMMODE, dengan modulator sigma-delta dijalankan ISR TIMER
%   (carrier bebas 200..8000 Hz). ISR-nya hanya menulis register GPIO, tidak
%   memanggil driver LEDC. Tidak ada AMP: amplitudo pulsa = UMAX.
%   Versi tanpa timer (modulator di loop) ada di OL-CL_Record-rev.
%
%   Satu berkas host untuk SATU firmware gabungan:
%     - percobaan OPEN-LOOP  : REL, STEP, FORCE (+ MOVEX pra-posisi)
%     - percobaan CLOSED-LOOP: swing-up + handover + balance, atau balance saja
%
%   Port dan firmware
%     olcl_host('open', port, baud)   buka port, bawaan "COM3", 115200
%     olcl_host('close')              STOP, matikan telemetri, tutup port
%     olcl_host('cmd', 'SHOW', detik) kirim perintah mentah, kembalikan balasan
%     olcl_host('status')             tampilkan #CFG/#GAIN/#ELO/#CLMODE/#PDM
%
%   PRASYARAT KERAS: homing manual, lalu ZERO saat pendulum MENGGANTUNG dan
%   cart di tengah. `arm` memeriksa x_ok/th_ok lebih dulu dan MENOLAK berjalan
%   bila referensi belum ada â€” tanpa itu firmware tidak akan mengeksekusi satu
%   tick pun, dan kegagalan akan terlihat seperti "catch gagal".
%   Sudut: theta = 0 menggantung, phi = theta - pi.
%
%   Setelan (berlaku sekarang, kirim 'cmd','SAVE' untuk menyimpan)
%     olcl_host('set','kp',120)       SET <nama> <nilai>; nama: ke ki apump xref
%                                     kp kd ffgain ffsharp tramp tkick ukick
%     olcl_host('elo', n)             varian observer 0 baku | 1 cepat | 2 halus
%     olcl_host('est', n)             estimator 0 beda hingga | 1 ELO |
%                                     3 ELO dengan duty PDM terealisasi
%     olcl_host('pdm', n)             PDMMODE: 0 PWM | 1 PDM fase balance |
%                                     2 PDM semua mode
%     olcl_host('fpdm', hz)           carrier PDM, BEBAS 200..8000 Hz
%                                     (ditempatkan timer perangkat keras;
%                                      bawaan 500 Hz)
%     olcl_host('clmode', n)          titik masuk closed-loop:
%                                       0 = kick + swing-up + balance (bawaan)
%                                       1 = BALANCE SAJA (pendulum ditegakkan
%                                           manual, tanpa kick/swing-up)
%     olcl_host('trig', v)            syarat handover tambahan: 1 = cart harus
%                                     dalam +-30 mm dan <= 0,15 m/s (mencegah
%                                     LQR menerima tongkat saat cart di ujung rel)
%     olcl_host('bail', v)            1 = bail-out (bawaan): bila prediksi LQR
%                                     menunjukkan cart akan menabrak rel, lepas
%                                     pendulum lalu swing-up dan tangkap lagi;
%                                     0 = tahan terus sampai batas rel
%     olcl_host('dir', s)             tanda motor 1 | -1
%     olcl_host('fss', hz)            laju sampel open-loop FSOL, 100..1000
%
%   Parameter bail-out yang bisa disetel dari host (SET <nama> <nilai>):
%     dethr    jendela energi handover |dE|/E*  (bawaan 0,010 = 1%)
%     xbail    batas prediksi |x| bail-out [m]   (bawaan 0,105 / 0.11) 
%     phibail  |phi| dianggap tak tertolong [rad] (bawaan 1,05)
%     phire    |phi| wajib dilampaui dulu setelah bail (bawaan 1,60 rad)
%     wcatch   setelah bail: batas |phidot| saat handover (bawaan 2,0 rad/s)
%     bailn    horizon prediksi [langkah]        (bawaan 150 = 300 ms)
%
%   Catatan: firmware rev TIDAK punya parameter gesek yang bisa disetel dari
%   host (tidak ada SET fk/fs/vs) dan tidak punya gesek dua suku. Itu sengaja:
%   jalur kendali disalin apa adanya dari firmware PDM yang terbukti bekerja.
%
%   Closed-loop
%     R = olcl_host('arm', durasi, opt)  ARM lalu rekam telemetri biner
%       opt.clmode   [] (tidak diubah) | 0 swing-up | 1 balance saja
%       opt.trigCart false (tiga syarat 6.1) | true (+ kotak cart 30 mm/0,15 m/s)
%       opt.visc     true (suku viskos aktif)
%       opt.kick     true (pulsa kick 30 ms)
%       opt.countdown detik sebelum mulai (bawaan 3)
%       opt.tdec     desimasi telemetri (bawaan 5 = 100 Hz; 1 = 500 Hz, 460800)
%       opt.est      [] | 0 beda hingga | 1 ELO | 3 ELO duty-nyata
%       opt.bail     [] | false | true (bail-out, lihat olcl_host('bail',v))
%       opt.pdm      [] | 0 PWM | 1 PDM fase balance | 2 PDM semua mode
%       opt.fpdm     [] | carrier PDM 200..8000 Hz (bebas, ditempatkan timer)
%       R.kind 'cl', .t .xm .phim (ukur), .x .phi .xdot .phidot (estimasi),
%       .u (duty diterapkan; PDM = +-UMAX), .uMean (rata-rata 210 ms),
%       .dE .mode .flags .fs .pdm .pdmMode .fpdm .clmode .cfg .log .reboot
%
%   Open-loop (tanpa umpan balik; firmware merekam ke RAM lalu mengirim CSV)
%     R = olcl_host('rel', durasi, countdown)
%     R = olcl_host('step', duty, ms, durasi, countdown)
%     R = olcl_host('force', duty, freq, durasi, wave, countdown)
%       wave 0 DOUBLET (bawaan, ayunan satu sisi nol, untuk memompa pendulum)
%            1 SINE    (cart berjalan satu arah)
%            2 SQUARE  (cart berjalan satu arah)
%            3 CENTRE  -> ayunan SIMETRIS +-X terhadap nol, memakai rel dua
%                        arah. Cart dipra-posisi ke -X, lalu duty kotak tiga
%                        tingkat +A(T/4) -A(T/2) +A(T/4), dengan
%                        X = ku*A/(32*Mp*f^2)  [m]  (prediksi tanpa gesekan).
%                        Karena X sebanding 1/f^2, ayunan selebar rel dicapai
%                        pada f sekitar 2 Hz, bukan pada f_n pendulum.
%       R.kind 'ol', .t .x .theta .phi .u .cx .cth .fs .test .wave .duty
%       .freq .x0 .Xamp .aborted .overrun .meta
%     olcl_host('movex', mm, ms)      pra-posisi cart (gerakan persiapan)
%     olcl_host('stop')               STOP; juga membatalkan uji open-loop
%
%   JOG (uji arah/gesekan, tidak merekam)
%     olcl_host('jog', duty, ms)      firmware melaporkan v_lepas, luncuran,
%                                     Fk_est, dan breakaway = Fs/ku
%
%   Lain-lain
%     olcl_host('plot', R)            gambar menurut R.kind
%     olcl_host('save', R, tag)       tulis data/olcl_<kind>_<tag>_<stempel>.mat
%                                     + .csv + .meta.txt
%     olcl_host('selftest')           uji parser tanpa perangkat keras
%
%   Verifikasi: dikompilasi untuk ESP32 core 2.0.15, checkcode bersih, selftest
%   lulus. BELUM diuji di perangkat keras.
%
%   Contoh open-loop
%     olcl_host('open','COM5');
%     olcl_host('zero');
%     R = olcl_host('rel', 4, 3);                 olcl_host('plot', R);
%     R = olcl_host('step', 0.8, 100);            olcl_host('save', R, 'step08');
%     R = olcl_host('force', 1.0, 2.0, 8, 3);     % CENTRE, ayunan +-90 mm dua sisi
%     R = olcl_host('force', 0.75, 1.09, 8, 0);   % DOUBLET, memompa pendulum
%     olcl_host('close');
%
%   Contoh closed-loop balance saja
%     olcl_host('open','COM5');
%     olcl_host('zero');
%     olcl_host('clmode', 1);                     % tanpa swing-up
%     R = olcl_host('arm', 10, struct('clmode',1,'pdm',1));
%     olcl_host('plot', R);
%     olcl_host('close');

persistent S
if isempty(S)
    S = struct('sp', [], 'port', "", 'baud', 115200, 'cfg', struct(), ...
               'buf', uint8([]));
end

switch lower(action)
    case 'open'
        port = "COM3";  baud = 115200;
        if numel(varargin) >= 1 && ~isempty(varargin{1}), port = string(varargin{1}); end
        if numel(varargin) >= 2 && ~isempty(varargin{2}), baud = double(varargin{2}); end
        if ~isempty(S.sp) && isvalid(S.sp), clear S.sp; end
        S.sp = serialport(port, baud, 'Timeout', 10);
        configureTerminator(S.sp, "LF");
        flush(S.sp);
        pause(1.5);
        S.port = port;  S.baud = baud;  S.buf = uint8([]);
        % SHOW membuang banner boot yang mungkin masih tersisa.
        writeline(S.sp, "SHOW");
        txt = drainText(S.sp, 1.2);
        fprintf('%s\n', txt);
        S.cfg = parseCfg(txt);
        fprintf('Terbuka %s @ %d. Firmware: %s\n', port, baud, fwVersion(txt));
        out = S.cfg;

    case 'close'
        if ~isempty(S.sp) && isvalid(S.sp)
            try
                writeline(S.sp, "STOP");
                writeline(S.sp, "TEL 0");
            catch
            end
            pause(0.2);  clear S.sp;
        end
        out = true;

    case 'cmd'
        requireOpen(S);
        cmd = string(varargin{1});
        tunggu = 0.6;
        if numel(varargin) >= 2 && ~isempty(varargin{2}), tunggu = double(varargin{2}); end
        writeline(S.sp, cmd);
        out = drainText(S.sp, tunggu);
        fprintf('%s\n', out);

    case 'status'
        requireOpen(S);
        writeline(S.sp, "SHOW");
        out = drainText(S.sp, 1.0);
        S.cfg = parseCfg(out);
        fprintf('%s\n', out);

    case 'zero'
        requireOpen(S);
        writeline(S.sp, "ZERO");
        out = drainText(S.sp, 0.8);
        fprintf('%s\n', out);

    case 'zerox'
        requireOpen(S);
        writeline(S.sp, "ZEROX");
        out = drainText(S.sp, 0.5);
        fprintf('%s\n', out);

    case 'zeroth'
        requireOpen(S);
        writeline(S.sp, "ZEROTH");
        out = drainText(S.sp, 0.5);
        fprintf('%s\n', out);

    case 'set'
        % SET <nama> <nilai>: gain kendali dan penguat feedforward gesek
        % (ffgain). Nilai berlaku seketika; kirim 'save' untuk menyimpan.
        requireOpen(S);
        if numel(varargin) < 2
            error('olcl_host:set', 'pakai olcl_host(''set'', nama, nilai)');
        end
        nama = lower(string(varargin{1}));
        sah = ["ke" "ki" "apump" "xref" "kp" "kd" "ffsharp" "ffgain" ...
               "tramp" "tkick" "ukick" "dethr" "xbail" "phibail" "phire" "wcatch" "bailn"];
        if ~ismember(nama, sah)
            error('olcl_host:set', 'nama parameter tidak dikenal: %s', nama);
        end
        writeline(S.sp, sprintf("SET %s %.6g", nama, double(varargin{2})));
        pause(0.15);
        out = drainText(S.sp, 0.5);
        fprintf('%s\n', out);
        checkErr(out, 'SET');

    case 'elo'
        requireOpen(S);
        n = double(varargin{1});
        if ~ismember(n, [0 1 2])
            error('olcl_host:elo', 'varian ELO harus 0 (baku), 1 (cepat), 2 (halus)');
        end
        writeline(S.sp, sprintf("ELO %d", n));
        out = drainText(S.sp, 0.8);
        fprintf('%s\n', out);
        if ~contains(string(out), "#ELO")
            warning('olcl_host:elo', '#ELO tidak terlihat; periksa versi firmware');
        end

    case 'est'
        requireOpen(S);
        n = double(varargin{1});
        if ~ismember(n, [0 1 3])
            error('olcl_host:est', 'estimator harus 0 (beda hingga), 1 (ELO), atau 3 (ELO duty-nyata)');
        end
        writeline(S.sp, sprintf("EST %d", n));
        out = drainText(S.sp, 0.8);
        fprintf('%s\n', out);

    case 'pdm'
        % 0 = PWM kontinu, 1 = PDM hanya fase balance, 2 = PDM semua mode.
        requireOpen(S);
        n = double(varargin{1});
        if ~ismember(n, [0 1 2])
            error('olcl_host:pdm', 'PDMMODE 0 (PWM), 1 (PDM balance), atau 2 (PDM semua mode)');
        end
        writeline(S.sp, sprintf("PDMMODE %d", n));
        out = drainText(S.sp, 0.8);
        fprintf('%s\n', out);
        if ~contains(string(out), "#PDM")
            warning('olcl_host:pdm', '#PDM tidak terlihat; periksa versi firmware');
        end

    case 'fpdm'
        % Carrier modulator versi timer: BEBAS 200..8000 Hz (tidak harus
        % kelipatan laju kendali, karena pulsa ditempatkan timer perangkat keras).
        requireOpen(S);
        hz = round(double(varargin{1}));
        if hz < 200 || hz > 8000
            error('olcl_host:fpdm', 'FPDM 200..8000 Hz');
        end
        writeline(S.sp, sprintf("FPDM %d", hz));
        out = drainText(S.sp, 0.8);
        fprintf('%s\n', out);
        if ~contains(string(out), "#PDM")
            warning('olcl_host:fpdm', '#PDM tidak terlihat; periksa versi firmware');
        end

    case 'clmode'
        requireOpen(S);
        n = double(varargin{1});
        if ~ismember(n, [0 1])
            error('olcl_host:clmode', ['CLMODE 0 (swing-up lalu balance) atau ' ...
                                       '1 (balance saja)']);
        end
        writeline(S.sp, sprintf("CLMODE %d", n));
        out = drainText(S.sp, 0.8);
        fprintf('%s\n', out);
        if ~contains(string(out), "#CLMODE")
            warning('olcl_host:clmode', '#CLMODE tidak terlihat; periksa versi firmware');
        end

    case 'trig'
        % Syarat handover tambahan (kotak cart). Knop ini yang mencegah LQR
        % menerima tongkat saat cart sudah di ujung ayunan: run 12-12-2026
        % handover di |x| = 0,074 m lalu jatuh karena cart mentok rel.
        requireOpen(S);
        v = double(varargin{1});
        if ~ismember(v, [0 1])
            error('olcl_host:trig', 'TRIG 0 (tiga syarat 6.1) atau 1 (+ kotak cart)');
        end
        writeline(S.sp, sprintf("TRIG %d", v));
        out = drainText(S.sp, 0.5);
        fprintf('%s\n', out);

    case 'bail'
        % Bail-out: lepaskan pendulum bila LQR diperkirakan tidak bisa menahan
        % cart sebelum rel, lalu swing-up dan tangkap lagi.
        requireOpen(S);
        v = double(varargin{1});
        if ~ismember(v, [0 1])
            error('olcl_host:bail', 'BAIL 0 (tahan sampai rel) atau 1 (lepaskan)');
        end
        writeline(S.sp, sprintf("BAIL %d", v));
        out = drainText(S.sp, 0.5);
        fprintf('%s\n', out);
        if ~contains(string(out), "#BAIL") && ~contains(string(out), "#OK bail")
            warning('olcl_host:bail', '#BAIL tidak terlihat; periksa versi firmware');
        end

    case 'dir'
        requireOpen(S);
        s = double(varargin{1});
        if ~ismember(s, [1 -1])
            error('olcl_host:dir', 'DIR harus 1 atau -1');
        end
        writeline(S.sp, sprintf("DIR %d", s));
        out = drainText(S.sp, 0.5);
        fprintf('%s\n', out);

    case 'fss'
        requireOpen(S);
        hz = double(varargin{1});
        if hz < 100 || hz > 1000
            error('olcl_host:fss', 'FSOL 100..1000 Hz');
        end
        writeline(S.sp, sprintf("FSOL %.0f", hz));
        out = drainText(S.sp, 0.5);
        fprintf('%s\n', out);

    case 'stop'
        requireOpen(S);
        writeline(S.sp, "STOP");
        writeline(S.sp, "TEL 0");
        out = drainText(S.sp, 0.4);
        fprintf('%s\n', out);

    case 'jog'
        % Uji arah/gesekan: satu pulsa JOG; firmware mengukur kecepatan lepas
        % dan jarak luncur karena host tidak bisa menyampel selama pulsa.
        requireOpen(S);
        duty = 0.8;  ms = 300;
        if numel(varargin) >= 1 && ~isempty(varargin{1}), duty = double(varargin{1}); end
        if numel(varargin) >= 2 && ~isempty(varargin{2}), ms   = double(varargin{2}); end
        ms = round(ms);
        fprintf('JOG %+g selama %d ms; firmware mengukur v_lepas dan luncuran...\n', duty, ms);
        writeline(S.sp, sprintf("JOG %g %d", duty, ms));
        [okJog, balas] = waitFor(S.sp, "#JOGD", ms / 1000 + 4.0);
        fprintf('%s', balas);
        out = struct('kind', "jog", 'log', char(balas), 'coast', NaN, ...
                     'Fk_est', NaN, 'v_lepas', NaN);
        tok = regexp(char(balas), ...
            '#JOGD v_lepas=([-+0-9.eE]+) m/s coast=([-+0-9.eE]+) mm', 'tokens', 'once');
        if ~isempty(tok)
            out.v_lepas = str2double(tok{1});
            out.coast   = str2double(tok{2}) * 1e-3;
        end
        tok = regexp(char(balas), 'Fk_est=([-+0-9.eE]+) N', 'tokens', 'once');
        if ~isempty(tok), out.Fk_est = str2double(tok{1}); end
        tok = regexp(char(balas), 'breakaway=([-+0-9.eE]+)', 'tokens', 'once');
        if ~isempty(tok), out.breakaway = str2double(tok{1}); end
        if contains(string(balas), "#ERR")
            warning('olcl_host:jog', 'firmware menolak JOG; lihat #ERR di atas');
        elseif ~okJog
            warning('olcl_host:jog', 'tidak menerima #JOGD; periksa baud dan UMAX');
        end

    case 'movex'
        % Pra-posisi cart (gerakan persiapan). mm relatif titik nol.
        requireOpen(S);
        mm = double(varargin{1});
        ms = 8000;
        if numel(varargin) >= 2 && ~isempty(varargin{2}), ms = round(double(varargin{2})); end
        writeline(S.sp, sprintf("MOVEX %.2f %d", mm, ms));
        [okM, balas] = waitFor(S.sp, "#MOVE akhir", ms / 1000 + 4.0);
        fprintf('%s', balas);
        out = struct('kind', "move", 'log', char(balas), 'ok', okM, ...
                     'akhir_mm', NaN, 'galat_mm', NaN);
        tok = regexp(char(balas), '#MOVE akhir=([-+0-9.]+) mm galat=([-+0-9.]+) mm', ...
                     'tokens', 'once');
        if ~isempty(tok)
            out.akhir_mm = str2double(tok{1});
            out.galat_mm = str2double(tok{2});
        end
        if ~okM, warning('olcl_host:movex', 'tidak menerima #MOVE akhir'); end

    case 'arm'
        out = runClosedLoop(S, varargin{:});

    case 'rel'
        requireOpen(S);
        dur = 4.0;  cd = 3;
        if numel(varargin) >= 1 && ~isempty(varargin{1}), dur = double(varargin{1}); end
        if numel(varargin) >= 2 && ~isempty(varargin{2}), cd  = double(varargin{2}); end
        out = runOpenLoop(S, sprintf('REL %.3f %d', dur, round(cd)), ...
                          struct('test', 'REL', 'dur', dur, 'countdown', cd));

    case 'step'
        requireOpen(S);
        if numel(varargin) < 2
            error('olcl_host:step', 'pakai olcl_host(''step'', duty, ms, ...)');
        end
        duty = double(varargin{1});  ms = double(varargin{2});
        dur = 0.20 + ms / 1000 + 1.0;  cd = 1;
        if numel(varargin) >= 3 && ~isempty(varargin{3}), dur = double(varargin{3}); end
        if numel(varargin) >= 4 && ~isempty(varargin{4}), cd  = double(varargin{4}); end
        out = runOpenLoop(S, sprintf('STEP %.4f %d %.3f %d', duty, round(ms), dur, round(cd)), ...
                          struct('test', 'STEP', 'duty', duty, 'ms', ms, ...
                                 'dur', dur, 'countdown', cd));

    case 'force'
        requireOpen(S);
        if numel(varargin) < 3
            error('olcl_host:force', 'pakai olcl_host(''force'', duty, freq, durasi, ...)');
        end
        duty = double(varargin{1});  freq = double(varargin{2});
        dur  = double(varargin{3});
        wave = 0;  cd = 1;
        if numel(varargin) >= 4 && ~isempty(varargin{4}), wave = double(varargin{4}); end
        if numel(varargin) >= 5 && ~isempty(varargin{5}), cd   = double(varargin{5}); end
        out = runOpenLoop(S, sprintf('FORCE %.4f %.4f %.3f %d %d', ...
                          duty, freq, dur, round(wave), round(cd)), ...
                          struct('test', 'FORCE', 'duty', duty, 'freq', freq, ...
                                 'dur', dur, 'wave', wave, 'countdown', cd));

    case 'plot'
        plotRun(varargin{1});
        out = true;

    case 'save'
        R = varargin{1};
        tag = 'run';
        if numel(varargin) >= 2 && ~isempty(varargin{2}), tag = char(varargin{2}); end
        out = saveRun(R, tag);

    case 'selftest'
        out = selftest();

    otherwise
        error('olcl_host:action', 'aksi tidak dikenal: %s', action);
end
end

% =====================================================================
% CLOSED-LOOP: rekam telemetri biner 40 bita
% =====================================================================
function R = runClosedLoop(S, durasi, opt)
requireOpen(S);
sp = S.sp;
if nargin < 1, durasi = 10; end
if nargin < 2 || isempty(durasi), durasi = 10; end
durasi = double(durasi);
if nargin < 3 || isempty(opt), opt = struct(); end
dasar = struct('trigCart', false, 'visc', true, 'kick', true, ...
               'countdown', 3, 'tdec', 5, 'est', [], 'pdm', [], 'fpdm', [], ...
               'clmode', [], 'bail', []);
f = fieldnames(opt);
for i = 1:numel(f), dasar.(f{i}) = opt.(f{i}); end
opt = dasar;

fs = 500 / double(opt.tdec);

% (0) Prasyarat: referensi encoder harus sudah di-ZERO. Tanpa ini firmware
% menolak ARM ("#ERR referensi encoder belum valid") dan run tidak pernah
% berjalan â€” dulu kegagalan ini hanya menjadi warning sehingga terlihat
% seperti "catch gagal" padahal tidak ada satu tick pun yang dieksekusi.
writeline(sp, "SHOW");
refTxt = drainText(sp, 0.8);
okX = regexp(char(refTxt), 'x_ok=(\d)', 'tokens', 'once');
okT = regexp(char(refTxt), 'th_ok=(\d)', 'tokens', 'once');
if isempty(okX) || isempty(okT) || str2double(okX{1}) == 0 || str2double(okT{1}) == 0
    fprintf('%s\n', refTxt);
    error('olcl_host:ref', ...
        ['referensi encoder belum valid (x_ok/th_ok = 0). Lakukan homing, ' ...
         'letakkan pendulum MENGGANTUNG dan cart di tengah, lalu kirim ZERO ' ...
         'sebelum ARM.']);
end

writeline(sp, "STOP");  pause(0.2);  drainText(sp, 0.3);
if ~isempty(opt.est)
    if ~ismember(double(opt.est), [0 1 3])
        error('olcl_host:arm', 'opt.est harus 0 (beda hingga), 1 (ELO), atau 3 (ELO duty-nyata)');
    end
    writeline(sp, sprintf("EST %d", double(opt.est)));
    pause(0.2);  drainText(sp, 0.3);
end
if ~isempty(opt.pdm)
    if ~ismember(double(opt.pdm), [0 1 2])
        error('olcl_host:arm', 'opt.pdm harus 0 (PWM), 1 (PDM balance), atau 2 (PDM semua mode)');
    end
    writeline(sp, sprintf("PDMMODE %d", double(opt.pdm)));
    pause(0.2);  drainText(sp, 0.3);
end
if ~isempty(opt.fpdm)
    hz = round(double(opt.fpdm));
    if hz < 200 || hz > 8000
        error('olcl_host:arm', 'opt.fpdm harus 200..8000 Hz');
    end
    writeline(sp, sprintf("FPDM %d", hz));
    pause(0.2);  drainText(sp, 0.3);
end
if ~isempty(opt.clmode)
    if ~ismember(double(opt.clmode), [0 1])
        error('olcl_host:arm', 'opt.clmode harus 0 (swing-up) atau 1 (balance saja)');
    end
    writeline(sp, sprintf("CLMODE %d", double(opt.clmode)));
    pause(0.2);  drainText(sp, 0.3);
end
writeline(sp, sprintf("TRIG %d", opt.trigCart));
writeline(sp, sprintf("VISC %d", opt.visc));
writeline(sp, sprintf("KICK %d", opt.kick));
if ~isempty(opt.bail)
    writeline(sp, sprintf("BAIL %d", logical(opt.bail)));
    pause(0.2);  drainText(sp, 0.3);
end
writeline(sp, sprintf("TDEC %d", opt.tdec));
writeline(sp, "TEL 0");               % telemetri dinyalakan setelah loop jalan
pause(0.3);
cfgTxt = drainText(sp, 0.5);

% Tunggu "#OK armed", bukan jeda tetap: run yang berhenti cepat (kena XLIM)
% tetap terekam sejak tick pertama. Kegagalan di sini FATAL: tanpa "#OK armed"
% tidak ada satu pun sampel kendali, jadi men lanjutkan hanya menghasilkan
% rekaman kosong yang menyesatkan.
writeline(sp, sprintf("ARM %d", round(opt.countdown)));
fprintf('menunggu countdown %d s ...\n', round(opt.countdown));
[okArm, armTxt] = waitFor(sp, "#OK armed", opt.countdown + 6);
fprintf('%s', armTxt);
if ~okArm
    error('olcl_host:arm', ...
        ['firmware tidak mengirim "#OK armed". Kemungkinan: #ERR (referensi ' ...
         'belum valid / cart di luar XLIM), board reboot, atau baud salah. ' ...
         'Lihat teks firmware di atas.']);
end
flush(sp);
writeline(sp, "TEL 1");
S.buf = uint8([]);  rawAll = uint8([]);

maxN = ceil(durasi * fs) + 100;
T   = nan(maxN, 1);  XM = T;  PHM = T;  X = T;  PH = T;  XD = T;  PHD = T;
U   = T;  DE = T;  MD = nan(maxN, 1);  FL = nan(maxN, 1);
n = 0;  t0 = tic;  belum = true;
while toc(t0) < durasi + 0.5
    pause(0.05);
    nb = sp.NumBytesAvailable;
    if nb > 0
        chunk = read(sp, nb, 'uint8');
        chunk = chunk(:).';
        rawAll = [rawAll, chunk];                    %#ok<AGROW>
        [frames, S.buf] = extractFrames([S.buf, chunk]);
        for i = 1:size(frames, 1)
            n = n + 1;
            if n > maxN, break; end
            fl = frames(i, :);
            T(n)   = (n - 1) / fs;
            XM(n)  = fl(1);  PHM(n) = fl(2);
            X(n)   = fl(3);  PH(n)  = fl(4);
            XD(n)  = fl(5);  PHD(n) = fl(6);
            U(n)   = fl(7);  DE(n)  = fl(8);
            MD(n)  = fl(10); FL(n) = fl(9);
        end
        if ~isempty(frames) && belum
            belum = false;
            fprintf('sampel pertama pada t = %.3f s setelah "#OK armed"\n', toc(t0));
        end
        ekor = char(rawAll(max(1, numel(rawAll) - 300):end));
        % Hanya abort sungguhan yang mengakhiri run: firmware mencetak
        % "#WARN berhenti: <sebab>". Peringatan lain (mis. "#BAILOUT") adalah
        % kejadian yang harus dibiarkan berjalan â€” dulu setiap "#WARN"
        % menghentikan akuisisi sehingga bail-out terlihat seperti mati.
        if contains(string(ekor(:).'), "#WARN berhenti")
            break;
        end
    end
end
writeline(sp, "STOP");
writeline(sp, "TEL 0");
pause(0.25);
rawAll = [rawAll, uint8(char(drainText(sp, 0.4)))];

% semua baris teks yang sempat lewat, untuk melihat sebab berhenti
baris = regexp(char(rawAll(:).'), '#[ -~]{2,}', 'match');
if ~isempty(baris)
    baris = unique(string(baris), 'stable');
    fprintf('--- teks dari firmware ---\n%s\n', baris);
end
pesan = baris(contains(string(baris), ["#WARN", "#ERR"]));
if ~isempty(pesan)
    warning('olcl_host:run', 'firmware melaporkan: %s', strjoin(cellstr(pesan), ' | '));
end

% Deteksi reboot di tengah run: banner boot hanya tercetak sekali saat setup,
% jadi kemunculannya di sini berarti board restart (data setelahnya tidak sah).
diboot = contains(string(char(rawAll(:).')), 'ESP32 OL+CL');
if diboot
    warning('olcl_host:reboot', ...
        ['board ter-reboot selama run (banner boot terlihat di aliran data). ' ...
         'Data hanya sah sampai titik itu; periksa suplai motor dan grounding.']);
end

writeline(sp, "SHOW");
stTxt = string(splitlines(strtrim(drainText(sp, 0.8))));
runLn = stTxt(contains(stTxt, "#RUN"));
if ~isempty(runLn), fprintf('akhir: %s\n', runLn(1)); end

m = ~isnan(T);
Uu = U(m);
if isempty(Uu)
    uMean = Uu;
else
    % Rata-rata bergerak 210 ms: pada PDM, .u berisi +-amp sehingga nilai ini
    % adalah pendekatan duty yang diminta; pada PWM sama dengan .u.
    w = max(1, round(0.210 * fs));
    uMean = movmean(Uu, w, 'Endpoints', 'shrink');
end
cfgStr = char(cfgTxt);
% #CFG kini memuat pdm=<0|1|2> dan fpdm=<Hz>. R.pdm dipertahankan logis
% (mode > 0) supaya skrip analisis lama tetap jalan.
pdmMode = 0;
tok = regexp(cfgStr, 'pdm=(\d)', 'tokens', 'once');
if ~isempty(tok), pdmMode = str2double(tok{1}); end
fpd = regexp(cfgStr, 'fpdm=(\d+)', 'tokens', 'once');
if isempty(fpd), fpdm = NaN; else, fpdm = str2double(fpd{1}); end
clm = regexp(cfgStr, 'clmode=(\d)', 'tokens', 'once');
if isempty(clm), clMode = NaN; else, clMode = str2double(clm{1}); end
if isnan(clMode)
    tokC = regexp(char(armTxt), 'clmode=(\d)', 'tokens', 'once');
    if ~isempty(tokC), clMode = str2double(tokC{1}); end
end

R = struct('kind', "cl", 't', T(m), 'xm', XM(m), 'phim', PHM(m), ...
           'x', X(m), 'phi', PH(m), 'xdot', XD(m), 'phidot', PHD(m), ...
           'u', Uu, 'uMean', uMean, 'pdm', pdmMode > 0, 'pdmMode', pdmMode, ...
           'fpdm', fpdm, 'clmode', clMode, 'dE', DE(m), 'mode', MD(m), ...
           'flags', FL(m), 'bail', any(bitand(uint8(FL(m)), uint8(2))), ...
           'fs', fs, 'cfg', cfgStr, 'log', char(rawAll(:).'), ...
           'reboot', diboot);
fprintf('terekam %d sampel (%.2f s) pada %.0f Hz\n', numel(R.t), ...
        numel(R.t) / fs, fs);
if R.bail
    fprintf(['bail-out terjadi (flag 0x02): pendulum dilepas lalu ' ...
             'di-swing-up lagi; lihat R.mode (3 -> 2 -> 3) dan baris #BAILOUT.\n']);
end
if isempty(R.t)
    fprintf(['tidak ada kerangka terbaca. Periksa baud host vs firmware, TEL 1, ' ...
             'dan apakah #WARN muncul di atas.\n']);
end
end

% =====================================================================
% OPEN-LOOP: kirim perintah, tunggu #GO, baca header + n baris + #END
% =====================================================================
function R = runOpenLoop(S, cmd, args)
sp = S.sp;
tOld = sp.Timeout;
sp.Timeout = 45;                      % rekaman berjalan tanpa keluaran serial
cleanup = onCleanup(@() set_timeout(sp, tOld));

writeline(sp, cmd);
logLines = strings(0, 1);
try
    goSeen = false;
    for k = 1:400
        ln = strtrim(readline(sp));
        logLines(end+1, 1) = ln;                        %#ok<AGROW>
        if startsWith(ln, "#GO"), goSeen = true; break; end
        if startsWith(ln, "#ERR"), error('olcl_host:fw', '%s', ln); end
    end
    if ~goSeen, error('olcl_host:timeout', 'tidak menerima #GO'); end

    hdr = "";
    for k = 1:8
        ln = strtrim(readline(sp));
        logLines(end+1, 1) = ln;                        %#ok<AGROW>
        if startsWith(ln, "#BEGIN"), hdr = ln; break; end
        if startsWith(ln, "#ERR"), error('olcl_host:fw', '%s', ln); end
    end
    if hdr == "", error('olcl_host:timeout', 'tidak menerima #BEGIN'); end

    h = parseHeader(hdr);
    n = round(h.n);
    if ~isfinite(n) || n < 2
        error('olcl_host:header', 'jumlah sampel tidak valid: %s', hdr);
    end
    raw = zeros(n, 4);
    for i = 1:n
        ln = strtrim(readline(sp));
        v = sscanf(ln, '%d,%d,%d,%d');
        if numel(v) < 4
            error('olcl_host:data', 'baris data %d rusak: "%s"', i, ln);
        end
        raw(i, :) = v(:).';
    end
    endLn = strtrim(readline(sp));
    logLines(end+1, 1) = endLn;
    if ~startsWith(endLn, "#END")
        warning('olcl_host:end', 'penanda #END tidak ditemukan (dapat "%s")', endLn);
    end
catch err
    try
        writeline(sp, 'STOP');            % jangan tinggalkan motor menyala
    catch
    end
    rethrow(err);
end

R = buildOlRun(h, raw, args, logLines, S.port);
if isfield(S.cfg, 'fsol') && abs(S.cfg.fsol - R.fs) > 1e-6
    fprintf('catatan: fs header %.1f Hz (CFG %.0f Hz)\n', R.fs, S.cfg.fsol);
end
fprintf('rekaman %s: %d sampel, %.2f s @ %.0f Hz, aborted=%d, overrun=%d\n', ...
        R.test, numel(R.t), numel(R.t) / R.fs, R.fs, R.aborted, R.overrun);
if isfinite(R.Xamp)
    fprintf('FORCE CENTRE: X nominal %.1f mm, posisi awal %+.1f mm\n', ...
            1e3 * R.Xamp, 1e3 * R.x0);
end
end

function h = parseHeader(hdr)
% Urai "#BEGIN NAME key=value ..." menjadi struct.
parts = split(strtrim(hdr));
h = struct('name', "", 'n', 0, 'header', hdr);if numel(parts) >= 2, h.name = parts(2); end
tok = regexp(hdr, '(\w+)=([^\s]+)', 'tokens');
for k = 1:numel(tok)
    key = tok{k}{1};
    val = str2double(tok{k}{2});
    if isnan(val) && ~strcmpi(tok{k}{2}, 'nan'), h.(key) = tok{k}{2};
    else, h.(key) = val; end
end
h.name = upper(char(h.name));
end

function R = buildOlRun(h, raw, args, logLines, port)
% Konversi count mentah ke SI memakai skala dari header (bisa diolah ulang).
i   = raw(:, 1);
u   = raw(:, 2) / 1000;
cx  = raw(:, 3);
cth = raw(:, 4);
fs  = h.fs;
t   = i / fs;
x   = (cx - h.refx) * h.xpc;
th  = (cth - h.refth) * h.thpc;
phi = wrapPi(th - pi);

logging = char(strjoin(logLines, newline));
tokX = regexp(logging, 'CENTRE amplitude X=([-+0-9.eE]+) mm', 'tokens', 'once');
if isempty(tokX), Xamp = NaN; else, Xamp = str2double(tokX{1}) * 1e-3; end

if isfield(h, 'duty'),   duty = h.duty;   else, duty = NaN; end
if isfield(h, 'freq'),   freq = h.freq;   else, freq = NaN; end
if isfield(h, 'wave'),   wave = h.wave;   else, wave = NaN; end
if isfield(h, 'stepms'), stepms = h.stepms; else, stepms = NaN; end
if isfield(h, 'x0'),     x0 = h.x0;       else, x0 = NaN; end

R = struct('kind', "ol", 'test', char(h.name), 't', t, 'x', x, ...
           'theta', th, 'phi', phi, 'u', u, 'fs', fs, 'cx', cx, 'cth', cth, ...
           'duty', duty, 'freq', freq, 'wave', wave, 'stepms', stepms, ...
           'x0', x0, 'Xamp', Xamp, ...
           'aborted', logical(h.aborted), 'overrun', h.overrun, ...
           'meta', struct('header', h, 'args', args, 'port', port, ...
                          'snapshot', datetime('now'), 'log', logLines));
end

% =====================================================================
function y = wrapPi(a)
y = mod(a + pi, 2 * pi) - pi;
end

function requireOpen(S)
if isempty(S.sp) || ~isvalid(S.sp)
    error('olcl_host:port', 'port belum dibuka: panggil olcl_host(''open'', port)');
end
end

function checkErr(txt, apa)
if contains(string(txt), "#ERR")
    error('olcl_host:fw', 'firmware menolak %s; lihat pesan di atas', apa);
end
end

function set_timeout(sp, t)
% Kembalikan Timeout port seperti semula (dipakai onCleanup runOpenLoop).
try
    if ~isempty(sp) && isvalid(sp), sp.Timeout = t; end
catch
end
end

function txt = drainText(sp, detik)
txt = "";
t0 = tic;
while toc(t0) < detik
    if sp.NumBytesAvailable > 0
        txt = txt + readline(sp) + newline;
    else
        pause(0.02);
    end
end
end

function [ok, txt] = waitFor(sp, pat, detik)
% Tunggu satu baris teks yang memuat pat (mis. "#OK armed").
ok = false;  txt = "";  t0 = tic;
while toc(t0) < detik
    if sp.NumBytesAvailable > 0
        s = readline(sp);
        txt = txt + s + newline;
        if contains(string(s), pat), ok = true; return; end
    else
        pause(0.02);
    end
end
end

function cfg = parseCfg(txt)
% Semua pasangan key=value dari baris #CFG (nilai numerik jadi double).
cfg = struct();
lines = string(splitlines(string(txt)));
for i = 1:numel(lines)
    ln = lines(i);
    if ~startsWith(ln, "#CFG"), continue; end
    tok = regexp(ln, '(\w+)=([^\s]+)', 'tokens');
    for k = 1:numel(tok)
        val = str2double(tok{k}{2});
        if isnan(val) && ~strcmpi(tok{k}{2}, 'nan')
            cfg.(tok{k}{1}) = tok{k}{2};
        else
            cfg.(tok{k}{1}) = val;
        end
    end
end
end

function v = fwVersion(txt)
v = "tidak terbaca";
tok = regexp(char(txt), 'fw=(\S+)', 'tokens', 'once');
if ~isempty(tok), v = string(tok{1}); end
end

% =====================================================================
function plotRun(R)
if isstring(R) || ischar(R) || isempty(R)
    error('olcl_host:plot', 'plot butuh struct hasil rekaman');
end
if ~isfield(R, 'kind'), R.kind = "ol"; end
switch R.kind
    case "ol",  plotOl(R);
    case "cl",  plotCl(R);
    otherwise,  error('olcl_host:plot', 'jenis rekaman tidak dikenal: %s', R.kind);
end
end

function plotOl(R)
figure('Name', sprintf('Open-loop %s', R.test), 'Color', 'w', ...
       'Position', [80 80 900 640]);
subplot(3, 1, 1);
plot(R.t, 1e3 * R.x, 'b'); grid on;
ylabel('x [mm]'); title(sprintf('%s â€” posisi cart', R.test), 'FontSize', 9);
subplot(3, 1, 2);
plot(R.t, R.phi * 180 / pi, 'r'); grid on;
ylabel('\phi [deg]'); title('simpangan pendulum dari tegak', 'FontSize', 9);
subplot(3, 1, 3);
stairs(R.t, R.u, 'k'); grid on;
ylabel('u [duty]'); xlabel('t [s]');
title('perintah duty (open-loop, PWM)', 'FontSize', 9);
ylim([-1.05 1.05]);
end

function plotCl(R)
figure('Color', 'w', 'Position', [80 80 900 720]);
subplot(4, 1, 1);
plot(R.t, R.phim * 180 / pi, 'Color', [0.5 0.5 0.5]); hold on; grid on;
plot(R.t, R.phi * 180 / pi, 'LineWidth', 1.2);
yline(30, 'k--'); yline(-30, 'k--');
ylabel('\phi [deg]'); legend({'ukur', 'estimasi'}, 'Location', 'best', 'FontSize', 7);
title('Sudut dari tegak', 'FontSize', 9);
subplot(4, 1, 2);
plot(R.t, R.xm * 1e3, 'Color', [0.5 0.5 0.5]); hold on; grid on;
plot(R.t, R.x * 1e3, 'LineWidth', 1.2);
yline(100, 'r--'); yline(-100, 'r--');
ylabel('x [mm]'); title('Posisi cart', 'FontSize', 9);
subplot(4, 1, 3);
isPdm = isfield(R, 'pdm') && R.pdm;
h1 = plot(R.t, R.u, 'Color', [0.55 0.55 1.0], 'LineWidth', 0.6); hold on; grid on;
if isPdm && isfield(R, 'uMean')
    h2 = plot(R.t, R.uMean, 'b', 'LineWidth', 1.2);
    legend([h1 h2], {'u diterapkan (PDM)', 'rata-rata 210 ms'}, ...
           'Location', 'best', 'FontSize', 7);
else
    legend(h1, {'u diterapkan'}, 'Location', 'best', 'FontSize', 7);
end
yline(1, 'k--'); yline(-1, 'k--');
ylabel('u [duty]');
if isPdm
    title('Duty: PDM (+-amp) dan rata-ratanya', 'FontSize', 9);
else
    title('Duty (PWM kontinu)', 'FontSize', 9);
end
subplot(4, 1, 4);
plot(R.t, 100 * R.dE / 0.54936, 'LineWidth', 1.0); grid on; hold on;
yline(1, 'k--'); yline(-1, 'k--');
ylabel('\DeltaE/E^* [%]'); xlabel('t [s]');
title('Galat energi (estimasi)', 'FontSize', 9);
end

% =====================================================================
function f = saveRun(R, tag)
% Simpan .mat + .csv + .meta.txt dengan nama berstempel; tidak menimpa.
here = fileparts(mfilename('fullpath'));
outDir = fullfile(here, 'data');
if ~isfolder(outDir), mkdir(outDir); end
stamp = char(datetime('now', 'Format', 'yyyyMMdd_HHmmss'));
jenis = char(R.kind);
base = sprintf('olcl_%s_%s_%s', jenis, tag, stamp);

if strcmp(jenis, 'cl')
    T = table(R.t, R.xm, R.phim, R.x, R.phi, R.xdot, R.phidot, R.u, ...
              R.uMean, R.dE, R.mode, R.flags, ...
              'VariableNames', {'t_s', 'xm_m', 'phim_rad', 'x_m', 'phi_rad', ...
                                'xdot_mps', 'phidot_radps', 'u_duty', ...
                                'u_mean', 'dE_J', 'mode', 'flags'});
    meta = sprintf(['kind=cl\nt_modality=%s\ntest=CL\nfs=%.3f n=%d\n' ...
                    'pdmMode=%d fpdm=%g clmode=%g\ntdec=%.3f\ncfg=%s\n'], ...
                   'biner 40 bita', R.fs, numel(R.t), R.pdmMode, R.fpdm, ...
                   R.clmode, 500 / R.fs, R.cfg);
else
    T = table(R.t, R.x, R.theta, R.phi, R.u, R.cx, R.cth, ...
              'VariableNames', {'t_s', 'x_m', 'theta_rad', 'phi_rad', ...
                                'u_duty', 'count_x', 'count_theta'});
    meta = sprintf(['kind=ol\ntest=%s\nfs=%.3f n=%d\nheader=%s\nargs=%s\n' ...
                    'duty=%g freq=%g wave=%g x0_m=%g Xamp_m=%g\n' ...
                    'aborted=%d overrun=%d\n'], ...
                   R.test, R.fs, numel(R.t), R.meta.header.header, ...
                   char(jsonencode(R.meta.args)), R.duty, R.freq, R.wave, ...
                   R.x0, R.Xamp, R.aborted, R.overrun);
end
csvFile  = fullfile(outDir, [base '.csv']);
matFile  = fullfile(outDir, [base '.mat']);
txtFile  = fullfile(outDir, [base '.meta.txt']);
writetable(T, csvFile);
save(matFile, 'R');
fid = fopen(txtFile, 'w');
fprintf(fid, '%s', meta);
fprintf(fid, 'waktu=%s\nport=%s\n- - - log firmware - - -\n', ...
        char(datetime('now')), char(R.meta.port));
fclose(fid);
f = struct('csv', csvFile, 'mat', matFile, 'meta', txtFile);
fprintf('disimpan:\n  %s\n  %s\n  %s\n', csvFile, matFile, txtFile);
end

% =====================================================================
function [F, rest] = extractFrames(buf)
% Ambil kerangka 40 bita: A5 5A seq flags mode rsv, 8 float LE, CRC16.
F = zeros(0, 10);
rest = buf;
while numel(rest) >= 40
    k = find(rest(1:min(end, 200)) == 165, 1, 'first');
    if isempty(k), rest = uint8([]); return; end
    rest = rest(k:end);
    if numel(rest) < 40, return; end
    if rest(2) ~= 90
        rest = rest(2:end); continue;
    end
    raw = rest(1:40);
    if crc16(raw(1:38)) ~= double(raw(39)) + 256 * double(raw(40))
        rest = rest(2:end); continue;
    end
    v = typecast(raw(7:38), 'single');
    F(end+1, :) = [double(v(:)).' double(raw(4)) double(raw(5))]; %#ok<AGROW>
    rest = rest(41:end);
end
end

function c = crc16(d)
c = uint16(65535);
for i = 1:numel(d)
    c = bitxor(c, bitshift(uint16(d(i)), 8));
    for b = 1:8
        if bitand(c, uint16(32768))
            c = bitxor(bitshift(c, 1), uint16(4129));
        else
            c = bitshift(c, 1);
        end
    end
end
end

% =====================================================================
function ok = selftest()
% Uji parser tanpa perangkat keras: (a) kerangka biner 40 bita (closed-loop),
% (b) header + baris CSV (open-loop) termasuk gelombang CENTRE.
ok = true;

vals = [0.1234 -3.1416 0.0010 3.0000 -0.5000 2.5000 -0.7500 0.0110];
buf = uint8([]);
for k = 1:3
    fr = zeros(1, 40, 'uint8');
    fr(1) = 165; fr(2) = 90; fr(3) = uint8(k); fr(4) = 17; fr(5) = 2; fr(6) = 0;
    fr(7:38) = typecast(single(vals), 'uint8');
    c = crc16(fr(1:38));
    fr(39) = uint8(mod(double(c), 256));
    fr(40) = uint8(floor(double(c) / 256));
    buf = [buf, fr];                                   %#ok<AGROW>
end
buf = [uint8('#OK armed') buf uint8(' sisa')];
[F, rest] = extractFrames(buf);
if size(F, 1) ~= 3 || max(abs(F(1, 1:8) - vals)) > 1e-6 || numel(rest) ~= 5
    error('olcl_host:selftest', 'kerangka biner gagal diurai');
end
fprintf('selftest biner : %d kerangka, galat %.1e, sisa %d bita\n', ...
        size(F, 1), max(abs(F(1, 1:8) - vals)), numel(rest));

hdr = "#BEGIN REL fs=500.000 n=5 xpc=4.16666667e-05 thpc=0.00157079633 " + ...
      "refx=0 refth=0 dir=-1 xok=1 thok=1 aborted=0 overrun=0 " + ...
      "duty=0.0000 freq=0.0000 wave=0 stepms=0.0 x0=0.00000";
raw = [0 0 0 2000; 1 0 1 2001; 2 0 2 2002; 3 0 3 2003; 4 0 4 2004];
h = parseHeader(hdr);
if h.n ~= 5 || abs(h.fs - 500) > 1e-9 || abs(h.xpc - 4.16666667e-05) > 1e-12
    error('olcl_host:selftest', 'header open-loop salah diurai');
end
R = buildOlRun(h, raw, struct('test', 'REL'), "#GO", 'SELFTEST');
if numel(R.t) ~= 5 || abs(R.t(2) - 0.002) > 1e-12
    error('olcl_host:selftest', 'sumbu waktu salah');
end
if abs(R.theta(1) - pi) > 1e-6 || abs(R.phi(1)) > 1e-6
    error('olcl_host:selftest', 'konversi sudut salah');
end
if abs(R.x(3) - 2 * 4.16666667e-05) > 1e-12
    error('olcl_host:selftest', 'konversi posisi salah');
end

% CENTRE: X terbaca dari log #INFO firmware
hdrC = "#BEGIN FORCE fs=500.000 n=4 xpc=4.16666667e-05 thpc=0.00157079633 " + ...
       "refx=0 refth=0 dir=-1 xok=1 thok=1 aborted=0 overrun=0 " + ...
       "duty=0.4500 freq=1.0900 wave=3 stepms=0.0 x0=-0.05210";
rawC = [0 450 100 2000; 1 450 103 2000; 2 450 106 2000; 3 450 109 2000];
hC = parseHeader(hdrC);
logC = ["#GO", "#INFO CENTRE amplitude X=52.10 mm (duty 0.450, f 1.090 Hz); ..."];
RC = buildOlRun(hC, rawC, struct('test', 'FORCE', 'wave', 3), logC, 'SELFTEST');
if abs(RC.Xamp - 52.10e-3) > 1e-9 || abs(RC.x0 + 52.10e-3) > 1e-9
    error('olcl_host:selftest', 'X amplitudo CENTRE salah: %g', RC.Xamp);
end
if abs(RC.u(1) - 0.45) > 1e-12 || RC.wave ~= 3
    error('olcl_host:selftest', 'profil CENTRE salah diurai');
end
fprintf('selftest open-loop: n=%d, phi(0)=%.3f rad, X=%+.1f mm, x0=%+.1f mm\n', ...
        numel(R.t), R.phi(1), 1e3 * RC.Xamp, 1e3 * RC.x0);
fprintf('SELFTEST OK\n');
end

