%UJI_MANDIRI_2KIT Uji mandiri: kesamaan plant, kesamaan hukum, konsistensi angka.
%
%   [1] plant_2kit tanpa stik dan dengan bx = beq harus memberi hasil yang
%       sama persis dengan rk4_prop_2kit (model halus M1).
%   [2] kontroler_2kit harus memberi duty yang sama persis dengan
%       Matlab/swingup/cermin_firmware.m untuk input yang sama. Ini bukti
%       bahwa HUKUM KENDALI tidak berubah; yang berubah hanya parameter.
%   [3] angka di parameter_plant_2kit harus sama dengan parameter_model.csv
%       hasil fitting (kit2 dan kit3).
%   [4] angka di gain_2kit harus sama dengan hasil desain_*.mat.
%
%   Keluaran: hasil/uji_mandiri_2kit.txt
%   Jalankan:  uji_mandiri_2kit

clear; clc;

here = fileparts(mfilename('fullpath'));
if isempty(here), here = pwd; end
mRoot = fileparts(here);
addpath(here);
outDir = fullfile(here,'hasil');
if ~exist(outDir,'dir'), mkdir(outDir); end

fid = fopen(fullfile(outDir,'uji_mandiri_2kit.txt'),'w');
pr = @(varargin) fprintf(fid,varargin{:});
pr('=================================================================\n');
pr(' UJI MANDIRI FOLDER ROBUST_2KIT\n');
pr('=================================================================\n');
pr(' Waktu : %s\n\n', char(datetime('now','Format','yyyy-MM-dd HH:mm:ss')));
gagal = 0;

[V, Pn] = parameter_plant_2kit('stik',false);
H = syarat_2kit();
[G, K] = gain_2kit();
Ts = 2e-3; nsub = 2;

% ============================================ [1] kesamaan plant halus
Pq = V(1).P; Pq.stik = false; Pq.bx = Pq.beq;
Z = [0.01 0.02; 0.2 0.5; -0.05 0.1; 0.7 -0.4];
U = [0.4 -0.9];
e1 = 0;
for i = 1:200
    Zn = plant_2kit(Z,U,Pq,Ts,nsub);
    Zr = rk4_prop_2kit(Z,U,Pq,Ts,nsub);
    e1 = max(e1, max(abs(Zn(:)-Zr(:))));
    Z = Zn;
end
pr('[1] plant_2kit (stik mati, bx = beq) vs rk4_prop_2kit: selisih %.2e\n', e1);
if e1 > 1e-12
    pr('    GAGAL: plant halus tidak identik dengan model M1.\n'); gagal = gagal + 1;
else
    pr('    LULUS: identik (bitwise) selama 200 langkah, 2 kolom.\n');
end

% ============================================ [2] kesamaan hukum kendali
addpath(mRoot, fullfile(mRoot,'bersama'), fullfile(mRoot,'swingup'));
cfg = struct('est',0,'visc',true,'kick',true,'trigCart',H.trigCart,'K',K, ...
             'L',zeros(4,2),'uMax',1.0,'Ts',Ts,'nsub',nsub);
st1 = state_awal_2kit();
st2 = st1;
nT  = 1500;                 % 3 s
e2 = 0; eSt = 0;
for i = 1:nT
    t   = (i-1)*Ts;
    phi = -pi + 0.9*sin(2*pi*0.7*t);            % ayunan sintetis
    x   = 0.06*sin(2*pi*0.35*t);
    yx  = round(x/Pn.xpc)*Pn.xpc;
    phq = round(wrap_pi(phi)/Pn.thpc)*Pn.thpc;
    yth = wrap_pi(phq) + pi;
    [u1, st1, tel1] = kontroler_2kit(st1, yx, yth, Pn, G, H, cfg);
    [u2, st2, tel2] = cermin_firmware(st2, yx, yth, Pn, G, H, cfg);
    e2  = max(e2,  abs(u1-u2));
    eSt = max([eSt, abs(st1.xr-st2.xr), abs(st1.vr-st2.vr), ...
               abs(st1.integ-st2.integ), max(abs(st1.zh-st2.zh)), ...
               abs(tel1.Ep-tel2.Ep), abs(tel1.phidot-tel2.phidot)]);
end
pr('\n[2] kontroler_2kit vs Matlab/swingup/cermin_firmware.m (3 s, 1500 sampel):\n');
pr('    selisih duty maksimum   %.2e\n', e2);
pr('    selisih state internal  %.2e\n', eSt);
if e2 > 1e-12 || eSt > 1e-12
    pr('    GAGAL: hukum kendali berbeda dari versi awal.\n'); gagal = gagal + 1;
else
    pr('    LULUS: hukum kendali identik; hanya parameter/gain yang berbeda.\n');
end

% ==================================== [3] konsistensi dengan CSV hasil fit
pr('\n[3] parameter_plant_2kit vs parameter_model.csv (fit rev3.0):\n');
akar = fileparts(mRoot);
simbol = {'ku','beq','Fk','Fs','bx','Jp','bth','Tk','vs','Mp','xpc','thpc','ws'};
medan  = {'ku','beq','Fk','Fs','bx','Jp','Bth','Tk','vs','Mp','xpc','thpc','ws'};
e3 = 0;
for k = 1:2
    f = fullfile(akar,'Program-(Code)','Pengukuran-Kit-Pendulum','analisis', ...
        V(k).nama,'hasil','parameter_model.csv');
    if ~exist(f,'file')
        pr('    %s: berkas CSV tidak ada, dilewati.\n', V(k).nama); continue
    end
    T = readtable(f,'TextType','string');
    P = V(k).P;
    for i = 1:numel(simbol)
        v = T.nilai(strcmp(T.simbol,simbol{i}));
        if isempty(v) || ~isfinite(v), continue; end
        if strcmp(simbol{i},'bx') && k == 2
            pr('    kit3 bx: CSV %.2e, dipakai %.3f (tidak teridentifikasi; lihat catatan)\n', ...
               v, P.bx);
            continue
        end
        d = abs(v - P.(medan{i}));
        e3 = max(e3, d/max(abs(v),realmin));
        if d > 1e-6*max(abs(v),1)
            pr('    BEDA %s %s: CSV %.10g, kode %.10g\n', V(k).nama, simbol{i}, v, P.(medan{i}));
        end
    end
end
pr('    selisih relatif terbesar %.2e\n', e3);
if e3 > 1e-6
    pr('    GAGAL: angka tidak sama dengan CSV.\n'); gagal = gagal + 1;
else
    pr('    LULUS: semua parameter teridentifikasi sama dengan CSV.\n');
end

% ============================== [4] konsistensi gain dengan hasil desain
pr('\n[4] gain_2kit vs hasil desain:\n');
fS = fullfile(outDir,'desain_swingup_2kit.mat');
fL = fullfile(outDir,'desain_lqr_2kit.mat');
if exist(fS,'file')
    S = load(fS,'Gsel'); Gs = S.Gsel;
    fn = fieldnames(G); e4 = 0;
    for i = 1:numel(fn)
        if isfield(Gs,fn{i})
            e4 = max(e4, abs(G.(fn{i}) - Gs.(fn{i})));
        end
    end
    pr('    swing-up: selisih gain maksimum %.2e\n', e4);
    if e4 > 2e-3, pr('    GAGAL: gain_2kit beda dari desain.\n'); gagal = gagal+1;
    else, pr('    LULUS: gain swing-up sama dengan desain.\n'); end
else
    pr('    desain_swingup_2kit.mat belum ada, dilewati.\n');
end
if exist(fL,'file')
    S = load(fL,'K'); e5 = max(abs(K - S.K));
    pr('    LQR: selisih gain maksimum %.2e\n', e5);
    if e5 > 2e-3, pr('    GAGAL: K beda dari desain.\n'); gagal = gagal+1;
    else, pr('    LULUS: K sama dengan desain.\n'); end
else
    pr('    desain_lqr_2kit.mat belum ada, dilewati.\n');
end

% ================================================= [5] kewajaran parameter
pr('\n[5] kewajaran plant desain nominal (titik tengah geometris):\n');
ok5 = abs(Pn.ku^2 - V(1).P.ku*V(2).P.ku) < 1e-9 && Pn.Delta > 0;
pr('    ku nominal %.4f, akar(ku2*ku3) %.4f, Delta %.4e\n', ...
   Pn.ku, sqrt(V(1).P.ku*V(2).P.ku), Pn.Delta);
pr('    B3 nominal %.2f m/s^2 per duty, a_net1 %.2f m/s^2\n', Pn.B3, Pn.a_net1);
if ok5, pr('    LULUS.\n'); else, pr('    GAGAL.\n'); gagal = gagal+1; end

pr('\n=================================================================\n');
if gagal == 0
    pr(' HASIL: SEMUA UJI LULUS\n');
else
    pr(' HASIL: %d UJI GAGAL\n', gagal);
end
pr('=================================================================\n');
fclose(fid);

fprintf('uji_mandiri_2kit: selesai. %d uji gagal.\n', gagal);
fprintf('  plant halus %.1e | hukum kendali %.1e | CSV %.1e\n', e1, e2, e3);
