%UJI_ELO_GAIN Sapuan bandwidth observer ELO (kgain) pada plant yang cocok
%   dan tidak cocok dengan model. PDM dipulsa 2 kHz seperti firmware timer.
%
%   Pertanyaan: karena model gesek kit lebih besar dari model nominal
%   (Fk 2,235 N vs breakaway 3,967 N), apakah menaikkan bandwidth observer
%   (lebih percaya pengukuran, kurang percaya model) mengurangi simpangan cart?
%
%   Struktur: EST 1 (ELO lama, prediksi pakai duty DIMINTA, koreksi setelah
%   propagasi) dan EST 3 (prediksi pakai duty TEREALISASI, koreksi sebelum
%   kendali). Gain L dihitung elo_gain.m untuk tiap kgain.
%
%   Keluaran: Matlab/estimator/hasil/uji_elo_gain.txt/.mat
%   Jalankan : uji_elo_gain

clear; close all; clc;
here = fileparts(mfilename('fullpath'));
if isempty(here), here = pwd; end
root = fileparts(here);
addpath(root);
addpath(fullfile(root,'bersama'), fullfile(root,'lqr'), ...
        fullfile(root,'swingup'), fullfile(root,'estimator'));
outDir = fullfile(here,'hasil');
if ~exist(outDir,'dir'), mkdir(outDir); end

P   = parameter_plant();
G   = gain_swingup();
H   = syarat_handover();
Ts  = 2e-3; nsub = 2; npul = 4; Tpul = Ts/npul;
SL  = load(fullfile(root,'lqr','hasil','desain_lqr.mat')); K = SL.K;

kgs = [0.5 1.0 2.0];
EST = struct('nama',{},'est',{},'L',{});
for i = 1:numel(kgs)
    v = struct('nama','baku','qscale',10.0,'qacc',[1 3],'kgain',kgs(i));
    L = elo_gain(P,v,struct('Ts',Ts,'xpc',P.xpc,'thpc',P.thpc));
    EST(end+1) = struct('nama',sprintf('ELO-1 kgain %.1f',kgs(i)),'est',1,'L',L);
    EST(end+1) = struct('nama',sprintf('ELO-3 kgain %.1f',kgs(i)),'est',3,'L',L);
end

PL = struct('nama',{},'P',{});
PL(1) = struct('nama','nominal','P',P);
p = P; p.Fk = 2.00*P.Fk;  PL(end+1) = struct('nama','Fk 2x','P',p);
p = P; p.ku = 0.80*P.ku;  PL(end+1) = struct('nama','ku -20%','P',p);

Z0 = [ 0.000  0.000  0.000  0.020 -0.020  0.000;
       0.000  0.010 -0.010  0.004 -0.004  0.006;
       0.000  0.000  0.000  0.000  0.000  0.000;
       0.000  0.000  0.000  0.000  0.000  0.000];
nIC = size(Z0,2); Tmax = 12; nT = round(Tmax/Ts); xRail = 0.140;

fprintf('uji_elo_gain: %d plant x %d estimator x %d IC\n', numel(PL), numel(EST), nIC);
R = struct('plant',{},'est',{},'ic',{},'ok',{},'maxX',{},'rmsU',{},'rmsVx',{},'rmsWp',{});
for a = 1:numel(PL)
    Pt = PL(a).P;
    for c = 1:numel(EST)
        for j = 1:nIC
            cfg = struct('est',EST(c).est,'visc',true,'kick',false,'trigCart',false, ...
                         'K',K,'L',EST(c).L,'L2',zeros(4,2),'uMax',1.0,'Ts',Ts, ...
                         'nsub',nsub,'clMode',1,'uReal',0);
            z = Z0(:,j); st = new_state();
            ok = true; maxX = 0; acc = 0; uReal = 0; iEnd = nT;
            ub = zeros(1,nT); evx = zeros(1,nT); evp = zeros(1,nT);
            for i = 1:nT
                yx  = round(z(1)/P.xpc)*P.xpc;
                phq = round(wrap_pi(z(2))/P.thpc)*P.thpc;
                cfg.uReal = uReal;
                [u, st, tel] = cermin_firmware(st, yx, wrap_pi(phq)+pi, P, G, H, cfg);
                ub(i) = u;
                if i > 5, evx(i) = tel.xdot - z(3); evp(i) = tel.phidot - z(4); end
                sp = zeros(1,npul);
                for q = 1:npul
                    acc = acc + u;
                    if acc >= 0, acc = acc - 1; sp(q) = 1; else, acc = acc + 1; sp(q) = -1; end
                end
                uReal = mean(sp);
                for q = 1:npul, z = rk4_prop(z, sp(q), Pt, Tpul, 1); end
                maxX = max(maxX, abs(z(1)));
                if abs(z(1)) > xRail || abs(wrap_pi(z(2))) > H.phiFall, ok = false; iEnd = i; break; end
            end
            k = numel(R)+1;
            R(k).plant = PL(a).nama; R(k).est = EST(c).nama; R(k).ic = j;
            R(k).ok = ok; R(k).maxX = maxX;
            R(k).rmsU = sqrt(mean(ub(1:iEnd).^2));
            R(k).rmsVx = sqrt(mean(evx(6:iEnd).^2));
            R(k).rmsWp = sqrt(mean(evp(6:iEnd).^2));
        end
        fprintf('  %-8s %-18s selesai\n', PL(a).nama, EST(c).nama);
    end
end

fid = fopen(fullfile(outDir,'uji_elo_gain.txt'),'w');
pr = @(varargin) fprintf(fid,varargin{:});
pr('=================================================================\n');
pr(' SAPUAN BANDWIDTH OBSERVER ELO (kgain) - PDM dipulsa %d Hz\n', npul/Ts);
pr('=================================================================\n');
pr(' Waktu : %s\n', char(datetime('now','Format','yyyy-MM-dd HH:mm:ss')));
pr(' %-8s %-18s  lolos  max|x|[mm]  RMS u  RMSerr vx  RMSerr wp\n');
for a = 1:numel(PL)
    for c = 1:numel(EST)
        sel = strcmp({R.plant},PL(a).nama) & strcmp({R.est},EST(c).nama);
        rr = R(sel);
        pr(' %-8s %-18s %3d/%d %10.1f %7.3f %9.1f %10.1f\n', PL(a).nama, EST(c).nama, ...
           sum([rr.ok]), numel(rr), 1e3*max([rr.maxX]), mean([rr.rmsU]), ...
           1e3*mean([rr.rmsVx]), 1e3*mean([rr.rmsWp]));
    end
    pr('\n');
end
fclose(fid);
save(fullfile(outDir,'uji_elo_gain.mat'),'P','K','EST','PL','Z0','R','kgs');
fprintf('uji_elo_gain: selesai.\n');

function st = new_state()
st = struct('xr',0,'vr',0,'integ',0,'zh',[0;0;0;0],'trig',false,'cnt',0, ...
            'k',0,'needInit',true,'fired',false, ...
            'xh5',zeros(5,1),'ph5',zeros(5,1),'nh5',0, ...
            'phiCont',0,'phiPrev',0,'uPrev1',0,'uPrev2',0);
end
