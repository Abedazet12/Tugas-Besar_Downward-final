%CEK_KONSISTENSI_FIRMWARE Bandingkan angka firmware dengan desain MATLAB.
%
%   Membaca esp32_swingup.ino dan elo_*.h, lalu membandingkan:
%     [1] parameter plant di firmware dengan parameter_plant.m
%     [2] gain LQR p.K dengan hasil desain (A21)
%     [3] gain swing-up dengan gain_swingup.m
%     [4] syarat handover dan batas dengan syarat_handover.m
%     [5] gain observer ELO dengan desain_elo / elo_gain
%     [6] setelan bawaan (TRIG/VISC/KICK/EST) dan estimator bawaan
%
%   Keluaran: Matlab/hasil/cek_konsistensi.txt, .json
%   Jalankan:  cek_konsistensi_firmware

clear; clc;

here   = fileparts(mfilename('fullpath'));
if isempty(here), here = pwd; end
root   = fileparts(here);          % folder Matlab
addpath(root);
addpath(fullfile(root,'bersama'), fullfile(root,'lqr'), ...
        fullfile(root,'swingup'), fullfile(root,'estimator'));
outDir = fullfile(here,'hasil');
fwDir  = fullfile(root,'..','Program-(Code)','Swing-Up-Kit-Pendulum','esp32_swingup');
if ~exist(outDir,'dir'), mkdir(outDir); end

P = parameter_plant();
G = gain_swingup();
H = syarat_handover();
V = varian_elo();

ino = fileread(fullfile(fwDir,'esp32_swingup.ino'));
[A,B] = lin_model(P);
Kref  = lqr(A,B,diag([1/0.12^2 1/0.20^2 1/0.50^2 1/3.00^2]),1);

% --------------------------------------------------------------- [1..4]
baris = struct('kelompok',{},'nama',{},'fw',{},'ref',{},'tol',{});
add = @(kl,nm,fw,rf,tl) struct('kelompok',kl,'nama',nm,'fw',fw,'ref',rf,'tol',tl);

baris(end+1) = add('plant','Mp',       numf(ino,'p\.Mp\s*=\s*([-+0-9.eE]+)'), P.Mp, 1e-9);
baris(end+1) = add('plant','m',        numf(ino,'p\.m\s*=\s*([-+0-9.eE]+)'), P.m, 1e-9);
baris(end+1) = add('plant','l',        numf(ino,'p\.l\s*=\s*([-+0-9.eE]+)'), P.l, 1e-9);
baris(end+1) = add('plant','Jp',       numf(ino,'p\.Jp\s*=\s*([-+0-9.eE]+)'), P.Jp, 1e-12);
baris(end+1) = add('plant','ku',       numf(ino,'p\.ku\s*=\s*([-+0-9.eE]+)'), P.ku, 1e-9);
baris(end+1) = add('plant','beq',      numf(ino,'p\.beq\s*=\s*([-+0-9.eE]+)'), P.beq, 1e-9);
baris(end+1) = add('plant','Fk',       numf(ino,'p\.Fk\s*=\s*([-+0-9.eE]+)'), P.Fk, 1e-9);
baris(end+1) = add('plant','Fs',       numf(ino,'p\.Fs\s*=\s*([-+0-9.eE]+)'), P.Fs, 1e-9);
baris(end+1) = add('plant','Bth',      numf(ino,'p\.Bth\s*=\s*([-+0-9.eE]+)'), P.Bth, 1e-12);
baris(end+1) = add('plant','Tk',       numf(ino,'p\.Tk\s*=\s*([-+0-9.eE]+)'), P.Tk, 1e-12);
baris(end+1) = add('plant','vs',       numf(ino,'p\.vs\s*=\s*([-+0-9.eE]+)'), P.vs, 1e-9);
baris(end+1) = add('plant','ws',       numf(ino,'p\.ws\s*=\s*([-+0-9.eE]+)'), P.ws, 1e-9);
baris(end+1) = add('plant','g',        numf(ino,'p\.g\s*=\s*([-+0-9.eE]+)'), P.g, 1e-9);

nmK = {'K1','K2','K3','K4'};
for i = 1:4
    pat = sprintf('p\\.K\\[%d\\]\\s*=\\s*([-+0-9.eE]+)',i-1);
    baris(end+1) = add('LQR',nmK{i},numf(ino,pat),Kref(i),1e-8); %#ok<SAGROW>
end

nmG = {'ke','ki','aPump','wRef','zRef','xRefMax','barRef','kp','kd','uSwMax', ...
       'ffGain','ffSharp','Tramp','Tkick','uKick','IintMax'};
for i = 1:numel(nmG)
    pat = sprintf('p\\.%s\\s*=\\s*([-+0-9.eE]+)',nmG{i});
    baris(end+1) = add('swingup',nmG{i},numf(ino,pat),G.(nmG{i}),1e-6); %#ok<SAGROW>
end

baris(end+1) = add('handover','dEThr',   numf(ino,'p\.dEThr\s*=\s*([-+0-9.eE]+)'), H.dEThr, 1e-12);
baris(end+1) = add('handover','phiThr',  numf(ino,'p\.phiThr\s*=\s*([-+0-9.eE]+)'), H.phiThr, 1e-9);
baris(end+1) = add('handover','cartBoxX',numf(ino,'p\.cartBoxX\s*=\s*([-+0-9.eE]+)'), H.cartBox(1), 1e-9);
baris(end+1) = add('handover','cartBoxV',numf(ino,'p\.cartBoxV\s*=\s*([-+0-9.eE]+)'), H.cartBox(2), 1e-9);
baris(end+1) = add('batas','uMax',   numf(ino,'p\.uMax\s*=\s*([-+0-9.eE]+)'), 1.0, 1e-9);
baris(end+1) = add('batas','xLim',   numf(ino,'p\.xLim\s*=\s*([-+0-9.eE]+)'), H.xLim, 1e-9);
baris(end+1) = add('batas','phiFall',numf(ino,'p\.phiFall\s*=\s*([-+0-9.eE]+)'), H.phiFall, 1e-9);
baris(end+1) = add('diskret','Ts',   numf(ino,'p\.Ts\s*=\s*([-+0-9.eE]+)'), 2e-3, 1e-12);
baris(end+1) = add('diskret','nsub', numf(ino,'p\.nsub\s*=\s*([-+0-9.eE]+)'), 2, 1e-12);

% --------------------------------------------------------------- [5] ELO
hdr = {'elo_baku.h','elo_cepat.h','elo_halus.h'};
for i = 1:numel(V)
    ht  = fileread(fullfile(fwDir,hdr{i}));
    qs  = numf(ht,'ELO_QSCALE\s*=\s*([-+0-9.eE]+)');
    kg  = numf(ht,'ELO_KGAIN\s*=\s*([-+0-9.eE]+)');
    blk = regexp(ht,'ELO_L\[4\]\[2\]\s*=\s*\{(.*?)\};','tokens','once');
    Lfw = reshape(str2double(regexp(blk{1},'[-+]?\d*\.?\d+','match')),2,4).';
    Lref = elo_gain(P,V(i),struct('Ts',2e-3,'xpc',P.xpc,'thpc',P.thpc));
    baris(end+1) = add('ELO',sprintf('%s qscale',V(i).nama),qs,V(i).qscale,1e-6); %#ok<SAGROW>
    baris(end+1) = add('ELO',sprintf('%s kgain',V(i).nama),kg,V(i).kgain,1e-6); %#ok<SAGROW>
    for r = 1:4
        for c = 1:2
            baris(end+1) = add('ELO',sprintf('%s L(%d,%d)',V(i).nama,r,c), ...
                               Lfw(r,c),Lref(r,c),5e-6); %#ok<SAGROW>
        end
    end
end

% ------------------------------------------------------- [6] setelan bawaan
trigFw = strcmp(tok1(ino,'C\.trigCart\s*=\s*(true|false)'),'true');
viscFw = strcmp(tok1(ino,'C\.visc\s*=\s*(true|false)'),'true');
kickFw = strcmp(tok1(ino,'C\.kick\s*=\s*(true|false)'),'true');
estFw  = numf(ino,'C\.est\s*=\s*(\d)');
bawaan = { ...
  'TRIG bawaan (C.trigCart)', double(trigFw), double(H.trigCart); ...
  'VISC bawaan (C.visc)',     double(viscFw), 1; ...
  'KICK bawaan (C.kick)',     double(kickFw), 1; ...
  'EST bawaan (C.est)',       estFw,          0};

% ------------------------------------------------------------- evaluasi
status = false(size(baris));
for i = 1:numel(baris)
    d = abs(baris(i).fw - baris(i).ref);
    status(i) = isfinite(d) && d <= baris(i).tol;
end
stBawaan = cell2mat(bawaan(:,2)) == cell2mat(bawaan(:,3));
adaFD    = ~isempty(strfind(ino,'beda hingga')); %#ok<STREMP>

% ------------------------------------------------------------- keluaran
fid = fopen(fullfile(outDir,'cek_konsistensi.txt'),'w');
pr = @(varargin) fprintf(fid,varargin{:});
pr('=================================================================\n');
pr(' KONSISTENSI FIRMWARE DENGAN DESAIN MATLAB\n');
pr('=================================================================\n');
pr(' Firmware : %s\n', fwDir);
pr(' Waktu    : %s\n', char(datetime('now','Format','yyyy-MM-dd HH:mm:ss')));
pr('=================================================================\n\n');

kl = unique({baris.kelompok},'stable');
for k = 1:numel(kl)
    idx = strcmp({baris.kelompok},kl{k});
    pr('[%s]\n', upper(kl{k}));
    pr('  %-16s %14s %14s %11s  status\n','nama','firmware','MATLAB','selisih');
    for i = find(idx)
        pr('  %-16s %14.8g %14.8g %11.1e  %s\n', baris(i).nama, ...
           baris(i).fw, baris(i).ref, abs(baris(i).fw - baris(i).ref), ...
           tf(status(i)));
    end
    pr('\n');
end

pr('[SETELAN BAWAAN]\n');
for i = 1:size(bawaan,1)
    pr('  %-26s firmware %g, MATLAB %g  %s\n', bawaan{i,1}, bawaan{i,2}, ...
       bawaan{i,3}, tf(stBawaan(i)));
end
pr('  %-26s %s\n', 'estimator beda hingga ada di firmware', tf(adaFD));
pr('\n');

nPass = sum(status);
pr('=================================================================\n');
pr(' RINGKASAN: %d/%d butir cocok, %d tidak cocok; setelan bawaan %d/%d\n', ...
   nPass, numel(status), numel(status)-nPass, sum(stBawaan), size(bawaan,1));
pr('=================================================================\n');
fclose(fid);

save(fullfile(outDir,'cek_konsistensi.mat'),'baris','status','bawaan','stBawaan','adaFD');

J = struct();
J.firmware = fwDir;
J.butir = baris;
J.status = status;
J.bawaan = bawaan;
J.bawaan_status = stBawaan;
J.estimator_fd_ada = adaFD;
J.n_pass = nPass;
J.n_total = numel(status);
fidj = fopen(fullfile(outDir,'cek_konsistensi.json'),'w');
fprintf(fidj,'%s',jsonencode(J,'PrettyPrint',true));
fclose(fidj);

fprintf('cek_konsistensi: %d/%d butir cocok, bawaan %d/%d\n', ...
        nPass, numel(status), sum(stBawaan), size(bawaan,1));
if nPass < numel(status)
    gagal = baris(~status);
    for i = 1:numel(gagal)
        fprintf('  TIDAK COCOK: %s (%s): firmware %.8g, MATLAB %.8g\n', ...
                gagal(i).nama, gagal(i).kelompok, gagal(i).fw, gagal(i).ref);
    end
end

% -------------------------------------------------------------------------
function v = numf(txt,pat)
%NUMF Ambil satu angka dari teks dengan pola regexp bertoken.
tok = regexp(txt,pat,'tokens','once');
if isempty(tok)
    v = NaN;
else
    v = str2double(tok{1});
end
end

function s = tf(b)
if b, s = 'COCOK'; else, s = 'BEDA'; end
end

function s = tok1(txt,pat)
t = regexp(txt,pat,'tokens','once');
if isempty(t)
    s = '';
else
    s = strtrim(t{1});
end
end
