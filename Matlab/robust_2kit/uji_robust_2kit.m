%UJI_ROBUST_2KIT Uji robust kontroler pada kedua kit: parameter, tunda, derau.
%
%   Satu set gain (gain_2kit) diuji pada sekumpulan varian plant dan
%   keadaan loop. Yang dinilai: keberhasilan handover, keberhasilan
%   balance, waktu handover, dan ekskursi cart. Varian yang gagal adalah
%   batas keberlakuan kontroler.
%
%   Keluaran: hasil/uji_robust_2kit.mat, .txt, .json
%   Jalankan:  uji_robust_2kit   (setelah desain_* dan simulasi_2kit)

clear; close all; clc;

here = fileparts(mfilename('fullpath'));
if isempty(here), here = pwd; end
addpath(here);
outDir = fullfile(here,'hasil');
if ~exist(outDir,'dir'), mkdir(outDir); end

[V, Pn] = parameter_plant_2kit('stik',false);
H = syarat_2kit();
[G, K] = gain_2kit();
Ts = 2e-3; nsub = 2; Tmax = 20;

th0 = [-10 -5 0 5 10]*pi/180;
Z0  = [zeros(1,5); th0-pi; zeros(1,5); zeros(1,5)];
Z0  = [Z0, [0;-pi+0.02;0;0.30], [0;-pi-0.02;0;-0.30], ...
           [0.030;-pi;0;0], [-0.030;-pi;0;0]];
ic  = [1 3 6];
nIC = numel(ic);

% ---------------------------------------------------------------- varian
% .nama, .ubah(P) -> P, .K, .opt (tambahan)
var = {};
var{end+1} = struct('nama','nominal (fit, stik mati)','ubah',@(P)P,'K',K, ...
                    'opt',struct());
var{end+1} = struct('nama','stik aktif','ubah',@(P)setf(P,'stik',true), ...
                    'K',K,'opt',struct());
var{end+1} = struct('nama','gesek 0,80x','ubah',@(P)skalagesek(P,0.80), ...
                    'K',K,'opt',struct());
var{end+1} = struct('nama','gesek 1,20x','ubah',@(P)skalagesek(P,1.20), ...
                    'K',K,'opt',struct());
var{end+1} = struct('nama','ku 0,85x','ubah',@(P)setf(P,'ku',P.ku*0.85), ...
                    'K',K,'opt',struct());
var{end+1} = struct('nama','ku 1,15x','ubah',@(P)setf(P,'ku',P.ku*1.15), ...
                    'K',K,'opt',struct());
var{end+1} = struct('nama','tunda aktuator 2 ms','ubah',@(P)P,'K',K, ...
                    'opt',struct('tunda',2e-3));
var{end+1} = struct('nama','tunda aktuator 4 ms','ubah',@(P)P,'K',K, ...
                    'opt',struct('tunda',4e-3));
var{end+1} = struct('nama','derau posisi 0,5 mm','ubah',@(P)P,'K',K, ...
                    'opt',struct('derau',0.5e-3,'derauPhi',1e-3));
var{end+1} = struct('nama','LQR K 0,50x','ubah',@(P)P,'K',0.5*K,'opt',struct());
var{end+1} = struct('nama','LQR K 1,50x','ubah',@(P)P,'K',1.5*K,'opt',struct());
var{end+1} = struct('nama','Jp 1,10x, Tk 2x, Bth 2x', ...
                    'ubah',@(P)setf(setf(setf(P,'Jp',P.Jp*1.1),'Tk',P.Tk*2), ...
                                    'Bth',P.Bth*2), 'K',K,'opt',struct());

% --------------------------------------------------------------- jalankan
hasil = struct('nama',{},'nHand2',{},'nOk2',{},'max2',{},'phi2',{}, ...
               'nHand3',{},'nOk3',{},'max3',{},'t3',{});
fprintf('%-26s | kit2: hand ok maxX phiMin | kit3: hand ok tMed maxX\n', 'varian');
for i = 1:numel(var)
    v = var{i};
    r2 = []; r3 = [];
    for k = 1:2
        P = v.ubah(V(k).P);
        [R,~] = jalankan_kaskade_2kit(P,Pn,G,H,v.K,Z0(:,ic), ...
            struct('Tmax',Tmax,'Ts',Ts,'nsub',nsub,'est',0, ...
                   'tunda',nilai(v.opt,'tunda',0), ...
                   'derau',nilai(v.opt,'derau',0), ...
                   'derauPhi',nilai(v.opt,'derauPhi',0)));
        if k == 1, r2 = R; else, r3 = R; end
    end
    hasil(end+1) = struct('nama',v.nama, ...
        'nHand2',sum(~isnan([r2.tHand])), 'nOk2',sum([r2.ok]), ...
        'max2',max([r2.maxX]), 'phi2',min([r2.phiMin]), ...
        'nHand3',sum(~isnan([r3.tHand])), 'nOk3',sum([r3.ok]), ...
        'max3',max([r3.maxX]), 't3',median([r3.tHand],'omitnan')); %#ok<SAGROW>
    fprintf('%-26s | %4d %3d %4.0f %6.1f | %4d %3d %5.2f %4.0f\n', v.nama, ...
        hasil(end).nHand2, hasil(end).nOk2, 1e3*hasil(end).max2, ...
        180/pi*hasil(end).phi2, hasil(end).nHand3, hasil(end).nOk3, ...
        hasil(end).t3, 1e3*hasil(end).max3);
end

% ----------------------------------------------------------------- laporan
fid = fopen(fullfile(outDir,'uji_robust_2kit.txt'),'w');
pr = @(varargin) fprintf(fid,varargin{:});
pr('=================================================================\n');
pr(' UJI ROBUST KONTROLER (SATU GAIN) PADA KIT 2 DAN KIT 3\n');
pr('=================================================================\n');
pr(' Waktu   : %s\n', char(datetime('now','Format','yyyy-MM-dd HH:mm:ss')));
pr(' Kontroler: gain_2kit, Pnom nominal fit, Ts %.0f ms\n', Ts*1e3);
pr(' Plant   : parameter_plant_2kit kit2/kit3, diubah menurut varian\n');
pr(' Uji     : %d kondisi awal per kit, horizon %.0f s\n', nIC, Tmax);
pr('=================================================================\n\n');
pr('  varian                     | kit2 hand ok  maxX  phiMin | kit3 hand ok  tMed  maxX\n');
pr('                             |        n/%d      [mm]  [deg] |        n/%d       [s]  [mm]\n', nIC, nIC);
for i = 1:numel(hasil)
    pr('  %-26s | %4d %3d %5.0f %7.1f | %4d %3d %5.2f %5.0f\n', hasil(i).nama, ...
        hasil(i).nHand2, hasil(i).nOk2, 1e3*hasil(i).max2, 180/pi*hasil(i).phi2, ...
        hasil(i).nHand3, hasil(i).nOk3, hasil(i).t3, 1e3*hasil(i).max3);
end
pr('\n  Catatan pembacaan:\n');
pr('  - kit2 tidak mencapai handover pada gesek hasil fit; kolom phiMin\n');
pr('    mengukur margin energi (sudut terdekat ke tegak) dan harus turun\n');
pr('    bila gesek berkurang (bandingkan baris gesek 0,80x).\n');
pr('  - kit3 harus tetap handover dan balance pada semua varian itulah\n');
pr('    batas keberlakuan satu kontroler ini.\n');
fclose(fid);

save(fullfile(outDir,'uji_robust_2kit.mat'),'Pn','V','G','K','H','Z0','ic','var','hasil');
fidj = fopen(fullfile(outDir,'uji_robust_2kit.json'),'w');
fprintf(fidj,'%s',jsonencode(struct('hasil',hasil),'PrettyPrint',true));
fclose(fidj);

fprintf('\nuji_robust_2kit: selesai.\n');
fprintf('  kit3 handover pada %d/%d varian, kit2 pada %d/%d varian\n', ...
    nnz([hasil.nHand3] == nIC), numel(hasil), nnz([hasil.nHand2] == nIC), numel(hasil));

% =========================================================================
function s = nilai(opt,nm,def)
%NILAI Ambil medan opt dengan nilai bawaan.
if isfield(opt,nm), s = opt.(nm); else, s = def; end
end

function P = setf(P,nm,v)
%SETF Setel satu medan.
P.(nm) = v;
end

function P = skalagesek(P,s)
%SKALAGESEK Skalakan gesek cart (Fk, Fs, beq, bx).
P.Fk = P.Fk*s; P.Fs = P.Fs*s; P.beq = P.beq*s; P.bx = P.beq;
end
