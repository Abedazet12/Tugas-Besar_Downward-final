%UJI_ELO_BALANCE Uji closed-loop mode balance: estimator beda hingga vs ELO
%   (lama) vs ELO orde-reduksi (EST 2, usulan), pada plant nominal dan pada
%   plant yang TIDAK cocok dengan model (ku, Fk, beq, Mp, gesek statik).
%
%   Tujuan: menjawab kenapa ELO yang lebih halus justru gagal di kit, dan
%   memeriksa apakah ELO orde-reduksi (posisi/sudut dari pengukuran) memulihkan
%   ketahanan setara beda hingga.
%
%   Mode: balance saja (clMode 1), mulai dari keadaan hampir tegak, 20 s,
%   pengukuran encoder dikuantisasi, plant nonlinear + gesek tanh.
%
%   Keluaran: Matlab/estimator/hasil/uji_elo_balance.txt/.mat/.csv
%   Jalankan : uji_elo_balance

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
Ts  = 2e-3; nsub = 2; nsubP = 2;
SL  = load(fullfile(root,'lqr','hasil','desain_lqr.mat')); K = SL.K;

% ------------------------------------------------------------- estimator
V  = varian_elo();
nv = numel(V);
Lold = cell(1,nv); Lro = cell(1,nv); info = cell(1,nv);
for i = 1:nv
    Lold{i} = elo_gain(P,V(i),struct('Ts',Ts,'xpc',P.xpc,'thpc',P.thpc));
    [Lro{i},info{i}] = elo_gain_ro(P,V(i),struct('Ts',Ts,'xpc',P.xpc,'thpc',P.thpc));
end
EST = struct('nama',{},'est',{},'L',{},'L2',{});
EST(1) = struct('nama','FD   (est 0)',        'est',0,'L',zeros(4,2),'L2',zeros(4,2));
EST(2) = struct('nama','ELO lama baku (1)',   'est',1,'L',Lold{1},     'L2',zeros(4,2));
EST(3) = struct('nama','ELO-RO baku (2)',     'est',2,'L',zeros(4,2),  'L2',Lro{1});
EST(4) = struct('nama','ELO-RO cepat (2)',    'est',2,'L',zeros(4,2),  'L2',Lro{2});
EST(5) = struct('nama','ELO-RO halus (2)',    'est',2,'L',zeros(4,2),  'L2',Lro{3});

% ---------------------------------------------------------------- plant
PL = struct('nama',{},'P',{});
PL(1) = struct('nama','nominal',        'P',P);
p = P; p.ku = 0.80*P.ku;                 PL(end+1) = struct('nama','ku -20%','P',p);
p = P; p.ku = 1.20*P.ku;                 PL(end+1) = struct('nama','ku +20%','P',p);
p = P; p.Fk = 1.50*P.Fk;                 PL(end+1) = struct('nama','Fk +50%','P',p);
p = P; p.beq = 2.00*P.beq;               PL(end+1) = struct('nama','beq 2x','P',p);
p = P; p.Mp = 1.10*P.Mp; p.Jp = 1.10*P.Jp; p.ml = 1.10*P.ml; p.mgl = 1.10*P.mgl;
                                         PL(end+1) = struct('nama','massa +10%','P',p);
p = P; p.vst = 0.010; p.Fs = 3.967;      PL(end+1) = struct('nama','statik (Stribeck)','P',p);

% -------------------------------------------------------- kondisi awal
Z0 = [ 0.000  0.000  0.000  0.020 -0.020  0.000;
       0.000  0.010 -0.010  0.004 -0.004  0.006;
       0.000  0.000  0.000  0.000  0.000  0.000;
       0.000  0.000  0.000  0.000  0.000  0.000];
nIC = size(Z0,2);
Tmax = 20; nT = round(Tmax/Ts);
xRail = 0.140;

fprintf('uji_elo_balance: %d plant x %d estimator x %d kondisi awal\n', ...
        numel(PL), numel(EST), nIC);
fprintf('  L(ELO lama) baku  : xdot %+8.3f %+7.3f phidot %+8.3f %+7.3f\n', Lold{1});
fprintf('  Lr(ELO-RO) baku   : xdot %+8.3f %+7.3f phidot %+8.3f %+7.3f  rho %.3f\n', ...
        Lro{1}(3,1),Lro{1}(3,2),Lro{1}(4,1),Lro{1}(4,2), info{1}.rhoUp);
fprintf('  Lr(ELO-RO) cepat  : xdot %+8.3f %+7.3f phidot %+8.3f %+7.3f  rho %.3f\n', ...
        Lro{2}(3,1),Lro{2}(3,2),Lro{2}(4,1),Lro{2}(4,2), info{2}.rhoUp);
fprintf('  Lr(ELO-RO) halus  : xdot %+8.3f %+7.3f phidot %+8.3f %+7.3f  rho %.3f\n', ...
        Lro{3}(3,1),Lro{3}(3,2),Lro{3}(4,1),Lro{3}(4,2), info{3}.rhoUp);

R = struct('plant',{},'est',{},'ic',{},'ok',{},'maxX',{},'maxPhi',{}, ...
           'rmsU',{},'rmsVx',{},'rmsWp',{},'jitW',{},'jitV',{});
k = 0;
for a = 1:numel(PL)
    Pt = PL(a).P;
    for c = 1:numel(EST)
        for j = 1:nIC
            cfg = struct('est',EST(c).est,'visc',true,'kick',false, ...
                         'trigCart',false,'K',K,'L',EST(c).L,'L2',EST(c).L2, ...
                         'uMax',1.0,'Ts',Ts,'nsub',nsub,'clMode',1);
            z  = Z0(:,j);
            st = new_state();
            ok = true; maxX = 0; maxPhi = 0; ub = zeros(1,nT);
            evx = zeros(1,nT); evp = zeros(1,nT); wv = zeros(1,nT);
            for i = 1:nT
                yx  = round(z(1)/P.xpc)*P.xpc;
                phq = round(wrap_pi(z(2))/P.thpc)*P.thpc;
                [u, st, tel] = cermin_firmware(st, yx, wrap_pi(phq)+pi, P, G, H, cfg);
                ub(i) = u;
                if i > 5
                    evx(i) = tel.xdot - z(3);
                    evp(i) = tel.phidot - z(4);
                end
                z = rk4_prop(z, u, Pt, Ts, nsubP);
                wv(i) = z(4);
                maxX = max(maxX, abs(z(1))); maxPhi = max(maxPhi, abs(wrap_pi(z(2))));
                if abs(z(1)) > xRail || abs(wrap_pi(z(2))) > H.phiFall
                    ok = false; break;
                end
            end
            k = k + 1;
            R(k).plant = PL(a).nama; R(k).est = EST(c).nama; R(k).ic = j;
            R(k).ok = ok; R(k).maxX = maxX; R(k).maxPhi = maxPhi;
            R(k).rmsU = sqrt(mean(ub(1:i).^2));
            R(k).rmsVx = sqrt(mean(evx(6:i).^2));
            R(k).rmsWp = sqrt(mean(evp(6:i).^2));
        end
        fprintf('  %-18s %-20s selesai\n', PL(a).nama, EST(c).nama);
    end
end

% ------------------------------------------------------------- laporan
fid = fopen(fullfile(outDir,'uji_elo_balance.txt'),'w');
pr = @(varargin) fprintf(fid,varargin{:});
pr('=================================================================\n');
pr(' UJI CLOSED-LOOP BALANCE: BEDA HINGGA vs ELO vs ELO ORDE-REDUKSI\n');
pr('=================================================================\n');
pr(' Waktu    : %s\n', char(datetime('now','Format','yyyy-MM-dd HH:mm:ss')));
pr(' Plant    : parameter_plant.m; controller & estimator memakai P nominal\n');
pr(' Mode     : balance saja (clMode 1), %d s, Ts %.0f ms, encoder dikuantisasi\n', Tmax, 1e3*Ts);
pr(' Gugur    : |x| > %.3f m (rel kit) atau |phi| > %.2f rad\n', xRail, H.phiFall);
pr(' Plant uji: %d varian (mismatch model), %d kondisi awal\n\n', numel(PL), nIC);

pr('[1] RINGKASAN PER PLANT x ESTIMATOR (gagal = menabrak rel / jatuh)\n');
pr(' %-20s %-20s  lolos  max|x|[mm]  max|phi|[mrad]  RMS u   RMSerr vx  RMSerr wp\n');
pr('                                                                [mm/s]     [mrad/s]\n');
for a = 1:numel(PL)
    for c = 1:numel(EST)
        sel = strcmp({R.plant},PL(a).nama) & strcmp({R.est},EST(c).nama);
        rr = R(sel);
        nok = sum([rr.ok]);
        pr(' %-20s %-20s %3d/%d %9.1f %13.1f %8.3f %8.1f %10.1f\n', ...
           PL(a).nama, EST(c).nama, nok, numel(rr), ...
           1e3*max([rr.maxX]), 1e3*max([rr.maxPhi]), mean([rr.rmsU]), ...
           1e3*mean([rr.rmsVx]), 1e3*mean([rr.rmsWp]));
    end
    pr('\n');
end

tot = zeros(numel(EST),2);
for c = 1:numel(EST)
    sel = strcmp({R.est},EST(c).nama);
    tot(c,:) = [sum([R(sel).ok]), sum(sel)];
end
pr('[2] TOTAL LINTAS SEMUA PLANT\n');
for c = 1:numel(EST)
    pr('  %-20s lolos %3d/%3d (%.0f%%)\n', EST(c).nama, tot(c,1), tot(c,2), ...
       100*tot(c,1)/tot(c,2));
end
pr('\n Catatan: estimator memakai model nominal; plant yang mismatch adalah\n');
pr(' pengganti ketidaktentuan kit. RMSerr = galat RMS estimasi kecepatan.\n');
fclose(fid);

save(fullfile(outDir,'uji_elo_balance.mat'),'P','K','V','EST','PL','Z0','R','Lold','Lro','info');
fprintf('uji_elo_balance: selesai. Lihat %s\n', fullfile(outDir,'uji_elo_balance.txt'));
for c = 1:numel(EST)
    fprintf('  %-20s lolos %3d/%3d\n', EST(c).nama, tot(c,1), tot(c,2));
end

% -------------------------------------------------------------------------
function st = new_state()
st = struct('xr',0,'vr',0,'integ',0,'zh',[0;0;0;0],'trig',false,'cnt',0, ...
            'k',0,'needInit',true,'fired',false, ...
            'xh5',zeros(5,1),'ph5',zeros(5,1),'nh5',0, ...
            'phiCont',0,'phiPrev',0,'uPrev1',0,'uPrev2',0);
end
