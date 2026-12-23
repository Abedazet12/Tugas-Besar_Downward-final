function out = sw_fw_host(action, varargin)
%SW_FW_HOST Host MATLAB untuk firmware esp32_swingup versi complete (protokol di README).
%
%   sw_fw_host('open', port, baud)      buka port, bawaan "COM3", 115200 baud
%   sw_fw_host('cmd', 'TRIG 0', detik)  kirim satu perintah, kembalikan balasan
%                                       (detik = lama menunggu balasan, bawaan 0,6)
%   sw_fw_host('status')                tampilkan #CFG/#GAIN/#ELO/#EST/#PDM/#REF/#RUN
%   sw_fw_host('elo', n)                pilih varian observer ELO: 0 baku,
%                                       1 cepat, 2 halus (tanpa unggah ulang;
%                                       firmware menjawab dengan baris #ELO)
%   sw_fw_host('est', 0|1)              pilih estimator: 0 = beda hingga
%                                       tanpa lag (bawaan), 1 = ELO
%                                       (firmware menjawab #EST)
%   sw_fw_host('pdm', 0|1|2)            realisasi duty: 0 = PWM kontinu,
%                                       1 = PDM hanya fase balance, 2 = PDM
%                                       semua mode (firmware menjawab #PDM)
%   sw_fw_host('fpdm', Hz)              carrier modulator PDM, 500..8000
%   sw_fw_host('amp', a)                amplitudo pulsa PDM (terpisah dari UMAX)
%   sw_fw_host('gesek', s)              setel parameter gesek dari struct, mis.
%                                       struct('fk',2.5,'fs',4.2,'vs2',0.004);
%                                       medan: fk fs vs vs2 beq tk ws ffgain
%                                       (berlaku sampai reboot; 'cmd','SAVE'
%                                       untuk menyimpan)
%   sw_fw_host('arm', durasi, opt)      ARM lalu rekam telemetri selama durasi
%   sw_fw_host('jog', duty, ms)         pulsa JOG; firmware mengukur v_lepas,
%                                       jarak luncur, dan Fk_est (uji gesekan)
%   sw_fw_host('stop')                  kirim STOP dan matikan telemetri
%   sw_fw_host('plot', R)               gambar hasil rekaman
%   sw_fw_host('save', R, nama)         simpan R ke data/fw_<nama>.mat
%   sw_fw_host('close')                 tutup port
%
%   opt (struct, opsional) untuk 'arm':
%     .trigCart  false (bawaan) = tiga syarat 6.1 saja, true = + kotak cart
%     .visc      true (bawaan)  = suku viskos aktif
%     .kick      true (bawaan)
%     .countdown detik sebelum mulai (bawaan 3)
%     .tdec      desimasi telemetri (bawaan 5 = 100 Hz)
%     .est       estimator: [] (bawaan, tidak diubah) | 0 beda hingga | 1 ELO
%     .pdm       [] (bawaan) | 0 PWM | 1 PDM balance | 2 PDM penuh
%
%   R yang dikembalikan 'arm':
%     .t [s], .xm .phim (pengukuran), .x .phi .xdot .phidot (estimasi),
%     .u (duty YANG DITERAPKAN; pada PDM selalu +-amp), .uMean (rata-rata
%     bergerak 210 ms dari .u, pendekatan duty yang diminta; pada PWM sama
%     dengan .u), .pdm (true bila PDM aktif), .pdmMode (0/1/2), .fpdm,
%     .dE, .mode, .flags, .fs (laju sampel telemetri), .cfg (teks),
%     .log (teks mentah firmware)
%
%   Catatan PDM: karena telemetri hanya menyimpan 1 dari tiap TDEC sampel
%   kendali, .uMean adalah taksiran rata-rata, bukan rata-rata sebenarnya
%   (galatnya berorde amp/√N_w). Untuk analisis yang tepat, rekam dengan
%   TDEC 1 pada 460800.
%
%   Contoh
%     sw_fw_host('open','COM5');
%     sw_fw_host('cmd','ZERO');                  % cart tengah, pendulum menggantung
%     sw_fw_host('gesek', struct('fs',4.2,'vs2',0.004));   % gesek dua suku
%     R = sw_fw_host('arm', 12, struct('pdm',1,'visc',true));
%     sw_fw_host('plot', R);
%     sw_fw_host('save', R, 'pdm_bal_2k');
%     sw_fw_host('close');

persistent sp buf
if isempty(buf), buf = uint8([]); end

switch lower(action)
    case 'open'
        port = "COM3";  baud = 115200;
        if numel(varargin) >= 1 && ~isempty(varargin{1}), port = string(varargin{1}); end
        if numel(varargin) >= 2 && ~isempty(varargin{2}), baud = double(varargin{2}); end
        if ~isempty(sp) && isvalid(sp), clear sp; end
        sp = serialport(port, baud, 'Timeout', 2);
        configureTerminator(sp, "LF");
        flush(sp);
        pause(1.5);
        txt = drainText(sp, 1.0);
        fprintf('%s\n', txt);
        buf = uint8([]);
        out = txt;

    case 'close'
        if ~isempty(sp) && isvalid(sp)
            try
                writeline(sp, "STOP");
                writeline(sp, "TEL 0");
            catch
            end
            pause(0.2); clear sp;
        end
        out = true;

    case 'cmd'
        requireOpen(sp);
        cmd = string(varargin{1});
        tunggu = 0.6;
        if numel(varargin) >= 2 && ~isempty(varargin{2}), tunggu = double(varargin{2}); end
        writeline(sp, cmd);
        out = drainText(sp, tunggu);
        fprintf('%s\n', out);

    case 'status'
        requireOpen(sp);
        writeline(sp, "SHOW");
        out = drainText(sp, 0.8);
        fprintf('%s\n', out);

    case 'elo'
        % Pilih varian observer ELO tanpa unggah ulang firmware (lihat README
        % bagian 2). Firmware menolak bila kendali sedang berjalan dan menjawab
        % dengan #ELO berisi varian yang aktif.
        requireOpen(sp);
        n = double(varargin{1});
        if ~ismember(n, [0 1 2])
            error('sw_fw_host: varian ELO harus 0 (baku), 1 (cepat), 2 (halus)');
        end
        writeline(sp, sprintf("ELO %d", n));
        out = drainText(sp, 0.8);
        fprintf('%s\n', out);
        if ~contains(string(out), "#ELO")
            warning('sw_fw_host: balasan #ELO tidak terlihat; periksa versi firmware atau waktu tunggu');
        end

    case 'est'
        % Pilih estimator tanpa unggah ulang firmware. 0 = beda hingga tanpa
        % lag (bawaan firmware), 1 = ELO. Firmware menjawab dengan #EST.
        requireOpen(sp);
        n = double(varargin{1});
        if ~ismember(n, [0 1])
            error('sw_fw_host: estimator harus 0 (beda hingga) atau 1 (ELO)');
        end
        writeline(sp, sprintf("EST %d", n));
        out = drainText(sp, 0.8);
        fprintf('%s\n', out);
        if ~contains(string(out), "#EST")
            warning('sw_fw_host: balasan #EST tidak terlihat; periksa versi firmware atau waktu tunggu');
        end

    case 'pdm'
        % Pilih realisasi duty tanpa unggah ulang firmware.
        %   0 = PWM kontinu, 1 = PDM hanya fase balance, 2 = PDM semua mode.
        % (1 = PDM penuh pada firmware versi PDM lama.) Firmware menjawab
        % dengan #PDM dan #CFG (pdm=<mode>).
        requireOpen(sp);
        n = double(varargin{1});
        if ~ismember(n, [0 1 2])
            error('sw_fw_host: mode PDM harus 0 (PWM), 1 (balance), atau 2 (penuh)');
        end
        writeline(sp, sprintf("PDMMODE %d", n));
        out = drainText(sp, 0.8);
        fprintf('%s\n', out);
        if ~contains(string(out), "#PDM")
            warning('sw_fw_host: balasan #PDM tidak terlihat; periksa versi firmware atau waktu tunggu');
        end

    case 'fpdm'
        % Carrier modulator PDM [Hz], 500..8000. Butuh firmware versi complete.
        requireOpen(sp);
        hz = round(double(varargin{1}));
        if hz < 500 || hz > 8000
            error('sw_fw_host: FPDM 500..8000 Hz');
        end
        writeline(sp, sprintf("FPDM %d", hz));
        out = drainText(sp, 0.7);
        fprintf('%s\n', out);

    case 'amp'
        % Amplitudo pulsa PDM (terpisah dari UMAX), 0..1. Harus > Fs/ku.
        requireOpen(sp);
        a = double(varargin{1});
        if a <= 0 || a > 1
            error('sw_fw_host: AMP 0..1');
        end
        writeline(sp, sprintf("AMP %.4f", a));
        out = drainText(sp, 0.7);
        fprintf('%s\n', out);

    case 'gesek'
        % Setel parameter gesek tanpa unggah ulang, mis.
        %   sw_fw_host('gesek', struct('fk',2.5,'fs',4.2,'vs2',0.004))
        % Medan yang tidak disebut tidak diubah. Nilai berlaku sampai reboot
        % kecuali diikuti sw_fw_host('cmd','SAVE'). Parameter ini dipakai
        % model estimator (deriv) DAN feedforward sekaligus.
        requireOpen(sp);
        if numel(varargin) < 1 || ~isstruct(varargin{1})
            error('sw_fw_host: gesek butuh struct, mis. struct(''fk'',2.5)');
        end
        s = varargin{1};
        nama = fieldnames(s);
        sah = {'fk', 'fs', 'vs', 'vs2', 'beq', 'tk', 'ws', 'ffgain'};
        for i = 1:numel(nama)
            nm = lower(nama{i});
            if ~ismember(nm, sah)
                error('sw_fw_host: parameter gesek tidak dikenal: %s', nama{i});
            end
            writeline(sp, sprintf("SET %s %.6g", nm, double(s.(nama{i}))));
            pause(0.15);  drainText(sp, 0.25);
        end
        writeline(sp, "SHOW");
        out = drainText(sp, 0.9);
        fprintf('%s\n', out);
        if ~contains(string(out), "#GESEK")
            warning('sw_fw_host: #GESEK tidak terlihat; firmware mungkin versi lama');
        end

    case 'stop'
        requireOpen(sp);
        writeline(sp, "STOP");
        writeline(sp, "TEL 0");
        out = drainText(sp, 0.4);
        fprintf('%s\n', out);

    case 'arm'
        requireOpen(sp);
        guard = onCleanup(@() fw_stop_quiet(sp));   % motor 0 walau galat
        durasi = 10;
        if numel(varargin) >= 1 && ~isempty(varargin{1}), durasi = double(varargin{1}); end
        opt = struct('trigCart', false, 'visc', true, 'kick', true, ...
                     'countdown', 3, 'tdec', 5, 'est', [], 'pdm', []);
        if numel(varargin) >= 2 && ~isempty(varargin{2})
            f = fieldnames(varargin{2});
            for i = 1:numel(f), opt.(f{i}) = varargin{2}.(f{i}); end
        end
        fs = 500 / double(opt.tdec);

        writeline(sp, "STOP");  pause(0.2);  drainText(sp, 0.3);
        if ~isempty(opt.est)
            if ~ismember(double(opt.est),[0 1])
                error('sw_fw_host: opt.est harus 0 (beda hingga) atau 1 (ELO)');
            end
            writeline(sp, sprintf("EST %d", double(opt.est)));
            pause(0.2);  drainText(sp, 0.3);
        end
        if ~isempty(opt.pdm)
            if ~ismember(double(opt.pdm),[0 1 2])
                error('sw_fw_host: opt.pdm harus 0 (PWM), 1 (PDM balance), atau 2 (PDM penuh)');
            end
            writeline(sp, sprintf("PDMMODE %d", double(opt.pdm)));
            pause(0.2);  drainText(sp, 0.3);
        end
        writeline(sp, sprintf("TRIG %d", opt.trigCart));
        writeline(sp, sprintf("VISC %d", opt.visc));
        writeline(sp, sprintf("KICK %d", opt.kick));
        writeline(sp, sprintf("TDEC %d", opt.tdec));
        writeline(sp, "TEL 0");            % telemetri menyala setelah loop jalan
        pause(0.3);
        cfgTxt = drainText(sp, 0.5);

        % Tunggu "#OK armed", bukan jeda tetap: run yang berhenti cepat
        % (mis. kena XLIM) tetap terekam sejak tick pertama.
        writeline(sp, sprintf("ARM %d", round(opt.countdown)));
        fprintf('menunggu countdown %d s ...\n', round(opt.countdown));
        [okArm, armTxt] = waitFor(sp, "#OK armed", opt.countdown + 6);
        fprintf('%s', armTxt);
        if ~okArm
            warning('sw_fw_host:arm', ...
                'tidak menerima "#OK armed"; periksa #ERR pada teks di atas');
        end
        flush(sp);
        writeline(sp, "TEL 1");
        buf = uint8([]);  rawAll = uint8([]);

        % rekam kerangka biner
        maxN  = ceil(durasi * fs) + 100;
        T  = nan(maxN,1);  XM = T; PHM = T; X = T; PH = T; XD = T; PHD = T;
        U  = T; DE = T;  MD = nan(maxN,1); FL = nan(maxN,1);
        n = 0;  t0 = tic;  belum = true;
        while toc(t0) < durasi + 0.5
            pause(0.05);
            nb = sp.NumBytesAvailable;
            if nb > 0
                chunk = read(sp, nb, 'uint8');
                chunk = chunk(:).';            % selalu vektor baris
                buf = [buf, chunk];            %#ok<AGROW>
                rawAll = [rawAll, chunk];      %#ok<AGROW>
            end
            [frames, buf] = extractFrames(buf);
            for i = 1:size(frames,1)
                n = n + 1;
                if n > maxN, break; end
                f = frames(i,:);
                T(n)   = (n-1)/fs;
                XM(n)  = f(1);  PHM(n) = f(2);
                X(n)   = f(3);  PH(n)  = f(4);
                XD(n)  = f(5);  PHD(n) = f(6);
                U(n)   = f(7);  DE(n)  = f(8);
                MD(n)  = f(10);  FL(n) = f(9);   % kolom 9 = flags, 10 = mode
            end
            if ~isempty(frames) && belum
                belum = false;
                fprintf('sampel pertama pada t = %.3f s setelah "#OK armed"\n', toc(t0));
            end
            % firmware berhenti: sisa aliran hanya teks #WARN
            ekor = char(rawAll(max(1, numel(rawAll)-300):end));
            if contains(string(ekor(:).'), "#WARN")
                break;
            end
        end
        writeline(sp, "STOP");
        writeline(sp, "TEL 0");            % jangan tinggalkan telemetri menyala
        pause(0.25);
        rawAll = [rawAll, uint8(char(drainText(sp, 0.4)))];

        % semua baris teks yang sempat lewat, untuk melihat sebab berhenti
        baris = regexp(char(rawAll(:).'), '#[ -~]{2,}', 'match');
        if ~isempty(baris)
            baris = unique(string(baris), 'stable');
            fprintf('--- teks dari firmware ---\n');
            fprintf('%s\n', baris);
        end
        pesan = baris(contains(string(baris), ["#WARN","#ERR"]));
        if ~isempty(pesan)
            warning('sw_fw_host:run', 'firmware melaporkan: %s', ...
                strjoin(cellstr(pesan), ' | '));
        end

        % keadaan akhir: tick, overrun, frame dibuang
        writeline(sp, "SHOW");
        st = string(splitlines(strtrim(drainText(sp, 0.8))));
        runLn = st(contains(st, "#RUN"));
        if ~isempty(runLn)
            fprintf('akhir: %s\n', runLn(1));
        end

        m = ~isnan(T);
        Uu = U(m);
        % Rata-rata bergerak 210 ms: pada PDM, .u berisi +-UMAX sehingga nilai
        % ini adalah pendekatan duty yang diminta; pada PWM sama dengan .u.
        if isempty(Uu)
            uMean = Uu;
        else
            w = max(1, round(0.210 * fs));
            uMean = movmean(Uu, w, 'Endpoints', 'shrink');
        end
        cfgStr = char(cfgTxt);
        % Mode PDM dibaca dari #CFG (pdm=<mode>) supaya 0/1/2 terbaca benar;
        % R.pdm dipertahankan logis (mode > 0) agar skrip analisis lama tetap
        % jalan, dan R.pdmMode memuat mode sebenarnya.
        pdmMode = 0;
        tokPdm = regexp(cfgStr, 'pdm=(\d)', 'tokens', 'once');
        if ~isempty(tokPdm)
            pdmMode = str2double(tokPdm{1});
        elseif contains(cfgStr, 'pdm=1')
            pdmMode = 2;         % firmware lama: pdm=1 berarti PDM penuh
        end
        fpd = regexp(cfgStr, 'fpdm=(\d+)', 'tokens', 'once');
        if isempty(fpd), fpdm = NaN; else, fpdm = str2double(fpd{1}); end
        R = struct('t',T(m),'xm',XM(m),'phim',PHM(m),'x',X(m),'phi',PH(m), ...
                   'xdot',XD(m),'phidot',PHD(m),'u',Uu,'uMean',uMean, ...
                   'pdm',pdmMode > 0,'pdmMode',pdmMode,'fpdm',fpdm,'dE',DE(m), ...
                   'mode',MD(m),'flags',FL(m),'fs',fs,'cfg',cfgStr, ...
                   'log', char(rawAll(:).'));
        out = R;
        fprintf('terekam %d sampel (%.2f s) pada %.0f Hz\n', numel(R.t), ...
                numel(R.t)/fs, fs);
        if isempty(R.t)
            fprintf(['tidak ada kerangka terbaca. Periksa: baud host vs firmware, ' ...
                     'TEL 1, dan apakah #WARN muncul di atas.\n']);
        end

    case 'jog'
        % Uji arah/gesekan: satu pulsa JOG; firmware yang mengukur kecepatan
        % lepas dan jarak luncur, karena host tidak bisa menyampel selama pulsa.
        requireOpen(sp);
        duty = 0.8;  ms = 300;
        if numel(varargin) >= 1 && ~isempty(varargin{1}), duty = double(varargin{1}); end
        if numel(varargin) >= 2 && ~isempty(varargin{2}), ms   = double(varargin{2}); end
        ms = round(ms);

        fprintf('JOG %+g selama %d ms; firmware mengukur v_lepas dan luncuran...\n', duty, ms);
        writeline(sp, sprintf("JOG %g %d", duty, ms));
        [okJog, balas] = waitFor(sp, "#JOGD", ms / 1000 + 3.5);
        fprintf('%s', balas);
        out = struct('log', char(balas), 'coast', NaN, 'Fk_est', NaN, 'v_lepas', NaN);
        tok = regexp(char(balas), ...
            '#JOGD v_lepas=([-+0-9.eE]+) m/s coast=([-+0-9.eE]+) mm', 'tokens', 'once');
        if ~isempty(tok)
            out.v_lepas = str2double(tok{1});
            out.coast   = str2double(tok{2}) * 1e-3;
        end
        tok = regexp(char(balas), 'Fk_est=([-+0-9.eE]+) N', 'tokens', 'once');
        if ~isempty(tok), out.Fk_est = str2double(tok{1}); end

        if contains(string(balas), "#ERR")
            warning('sw_fw_host:jog', 'firmware menolak JOG; lihat #ERR di atas');
        elseif ~okJog
            warning('sw_fw_host:jog', ...
                ['tidak menerima #JOGD. Firmware lama? HELP harus memuat JOG, ' ...
                 'dan pastikan UMAX 1.0.']);
        else
            if isnan(out.Fk_est)
                fprintf('luncur %.2f mm; Fk tidak terukur (luncuran < 1 mm)\n', ...
                    1e3*out.coast);
            else
                fprintf('luncur %.1f mm, Fk_est %.2f N (model 2,24 N)\n', ...
                    1e3*out.coast, out.Fk_est);
            end
        end

    case 'plot'
        R = varargin{1};
        figure('Color','w','Position',[80 80 900 720]);
        subplot(4,1,1);
        plot(R.t, R.phim*180/pi, 'Color',[0.5 0.5 0.5]); hold on; grid on;
        plot(R.t, R.phi*180/pi, 'LineWidth',1.2);
        yline(30,'k--'); yline(-30,'k--');
        ylabel('\phi [deg]'); legend({'ukur','estimasi'},'Location','best','FontSize',7);
        title('Sudut dari tegak','FontSize',9);
        subplot(4,1,2);
        plot(R.t, R.xm*1e3, 'Color',[0.5 0.5 0.5]); hold on; grid on;
        plot(R.t, R.x*1e3, 'LineWidth',1.2);
        yline(100,'r--'); yline(-100,'r--');
        ylabel('x [mm]'); title('Posisi cart','FontSize',9);
        subplot(4,1,3);
        isPdm = isfield(R,'pdm') && R.pdm;
        h1 = plot(R.t, R.u, 'Color',[0.55 0.55 1.0], 'LineWidth',0.6); hold on; grid on;
        if isPdm && isfield(R,'uMean')
            h2 = plot(R.t, R.uMean, 'b', 'LineWidth',1.2);
            legend([h1 h2], {'u diterapkan (PDM)','rata-rata 210 ms'}, ...
                   'Location','best','FontSize',7);
        else
            legend(h1, {'u diterapkan'}, 'Location','best','FontSize',7);
        end
        yline(1,'k--'); yline(-1,'k--');
        ylabel('u [duty]');
        if isPdm
            title('Duty: PDM (+-U_{MAX}) dan rata-ratanya','FontSize',9);
        else
            title('Duty (PWM kontinu)','FontSize',9);
        end
        subplot(4,1,4);
        plot(R.t, 100*R.dE/0.54936, 'LineWidth',1.0); grid on; hold on;
        yline(1,'k--'); yline(-1,'k--');
        ylabel('\DeltaE/E^* [%]'); xlabel('t [s]');
        title('Galat energi (estimasi)','FontSize',9);
        out = true;

    case 'save'
        R = varargin{1};
        nama = 'rekam';
        if numel(varargin) >= 2, nama = char(varargin{2}); end
        here = fileparts(mfilename('fullpath'));
        outDir = fullfile(here,'data');
        if ~exist(outDir,'dir'), mkdir(outDir); end
        f = fullfile(outDir, sprintf('fw_%s.mat', nama));
        save(f, 'R');
        fprintf('disimpan: %s\n', f);
        out = f;

    case 'selftest'
        out = fw_selftest();

    otherwise
        error('sw_fw_host:aksi', 'aksi tidak dikenal: %s', action);
end
end

% ---------------------------------------------------------------------
function fw_stop_quiet(sp)
% Kirim STOP dan matikan telemetri; dipakai onCleanup pada aksi 'arm'.
try
    if ~isempty(sp) && isvalid(sp)
        writeline(sp, "STOP");
        writeline(sp, "TEL 0");
    end
catch
end
end

function requireOpen(sp)
if isempty(sp) || ~isvalid(sp)
    error('sw_fw_host:port', 'port belum dibuka: panggil sw_fw_host(''open'',port)');
end
end

function txt = drainText(sp, detik)
txt = "";
t0 = tic;
while toc(t0) < detik
    if sp.NumBytesAvailable > 0
        s = readline(sp);
        txt = txt + s + newline;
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

function [F, rest] = extractFrames(buf)
% Ambil kerangka 40 bita: A5 5A seq flags mode rsv, 8 float LE, CRC16.
F = zeros(0,10);
rest = buf;
while numel(rest) >= 40
    k = find(rest(1:min(end,200)) == 165, 1, 'first');
    if isempty(k), rest = uint8([]); return; end
    rest = rest(k:end);
    if numel(rest) < 40, return; end
    if rest(2) ~= 90
        rest = rest(2:end); continue;
    end
    raw = rest(1:40);
    if crc16(raw(1:38)) ~= double(raw(39)) + 256*double(raw(40))
        rest = rest(2:end); continue;
    end
    v = typecast(raw(7:38), 'single');     % 8 float little-endian
    F(end+1,:) = [double(v(:)).' double(raw(4)) double(raw(5))]; %#ok<AGROW>
    rest = rest(41:end);
end
end

function c = crc16(d)
c = uint16(65535);
for i = 1:numel(d)
    c = bitxor(c, bitshift(uint16(d(i)), 8));
    for b = 1:8
        if bitand(c, uint16(32768))
            c = bitxor(bitshift(c,1), uint16(4129));
        else
            c = bitshift(c,1);
        end
    end
end
end

function ok = fw_selftest()
% Bangun kerangka persis seperti firmware, lalu uraikan dengan extractFrames.
vals = [0.1234 -3.1416 0.0010 3.0000 -0.5000 2.5000 -0.7500 0.0110];
buf = uint8([]);
for k = 1:3
    f = zeros(1,40,'uint8');
    f(1) = 165; f(2) = 90; f(3) = uint8(k); f(4) = 17; f(5) = 2; f(6) = 0;
    f(7:38) = typecast(single(vals), 'uint8');
    c = crc16(f(1:38));
    f(39) = uint8(mod(double(c), 256));
    f(40) = uint8(floor(double(c)/256));
    buf = [buf f];                                    %#ok<AGROW>
end
buf = [uint8('#OK armed') buf uint8(' sisa')];
[F, rest] = extractFrames(buf);
ok = (size(F,1) == 3) && (max(abs(F(1,1:8) - vals)) < 1e-6) && ...
     (numel(rest) == 5);
fprintf('selftest protokol: %d kerangka terbaca, galat nilai %.1e, sisa %d bita\n', ...
        size(F,1), max(abs(F(1,1:8) - vals)), numel(rest));
end
