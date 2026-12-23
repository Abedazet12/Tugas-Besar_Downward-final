%UJI_ELO_PDM Uji closed-loop balance dengan modulator PDM yang DIPULSA
%   (bukan rata-rata duty), seperti firmware versi timer: carrier 2 kHz,
%   loop 500 Hz -> 4 pulsa per periode kendali.
%
%   Yang diuji: apakah observer ELO kehilangan ketahanan karena model observer
%   memakai duty yang DIMINTA, sementara plant menerima pulsa +-1 yang
%   rata-rata per periodenya berbeda (galat sampai 0,25 duty = 1,4 N).
%
%   Estimator:
%     EST 0 : beda hingga (acuan, tidak memakai model input kecuali prediksi
%             2 langkah dengan duty DIMINTA)
%     EST 1 : ELO lama (prediksi dengan duty DIMINTA)
%     EST 3 : ELO dengan duty TEREALISASI (prediksi periode berikutnya memakai
%             rata-rata pulsa yang baru saja dikirim modulator)
%
%   Keluaran: Matlab/estimator/hasil/uji_elo_pdm.txt/.mat
%   Jalankan : uji_elo_pdm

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
Ts  = 2e-3; nsub = 2;
npul = 4;                 % 2000 Hz / 500 Hz
Tpul = Ts/npul;
SL  = load(fullfile(root,'lqr','hasil','desain_lqr.mat')); K = SL.K;

V  = varian_elo();
Lold = elo_gain(P,V(1),struct('Ts',Ts,'xpc',P.xpc,'thpc',P.thpc));
EST = struct('nama',{},'est',{},'L',{});
EST(1) = struct('nama','FD  (est 0)',        'est',0,'L',zeros(4,2));
EST(2) = struct('nama','ELO lama (est 1)',   'est',1,'L',Lold);
EST(3) = struct('nama','ELO duty-nyata (3)','est',3,'L',Lold);

PL = struct('nama',{},'P',{});
PL(1) = struct('nama','nominal','P',P);
p = P; p.ku = 0.80*P.ku;  PL(end+1) = struct('nama','ku -20%','P',p);
p = P; p.Fk = 1.50*P.Fk;  PL(end+1) = struct('nama','Fk +50%','P',p);
p = P; p.vst = 0.010; p.Fs = 3.967; PL(end+1) = struct('nama','statik','P',p);

Z0 = [ 0.000  0.000  0.000  0.020 -0.020  0.000;
       0.000  0.010 -0.010  0.004 -0.004  0.006;
       0.000  0.000  0.000  0.000  0.000  0.000;
       0.000  0.000  0.000  0.000  0.000  0.000];
nIC = size(Z0,2);
Tmax = 12; nT = round(Tmax/Ts);
xRail = 0.140;

fprintf('uji_elo_pdm: %d plant x %d estimator x %d IC, pulsa %d x %.1f ms\n', ...
        numel(PL), numel(EST), nIC, npul, 1e3*Tpul);

R = struct('plant',{},'est',{},'ic',{},'ok',{},'maxX',{},'maxPhi',{}, ...
           'rmsU',{},'rmsVx',{},'rmsWp',{},'tFail',{});
for a = 1:numel(PL)
    Pt = PL(a).P;
    for c = 1:numel(EST)
        for j = 1:nIC
            cfg = struct('est',EST(c).est,'visc',true,'kick',false, ...
                         'trigCart',false,'K',K,'L',EST(c).L,'L2',zeros(4,2), ...
                         'uMax',1.0,'Ts',Ts,'nsub',nsub,'clMode',1,'uReal',0);
            z  = Z0(:,j); st = new_state();
            ok = true; maxX = 0; maxPhi = 0; acc = 0; uReal = 0; iEnd = nT;
            ub = zeros(1,nT); evx = zeros(1,nT); evp = zeros(1,nT);
            for i = 1:nT
                yx  = round(z(1)/P.xpc)*P.xpc;
                phq = round(wrap_pi(z(2))/P.thpc)*P.thpc;
                cfg.uReal = uReal;              % pulsa periode SEBELUMNYA
                [u, st, tel] = cermin_firmware(st, yx, wrap_pi(phq)+pi, P, G, H, cfg);
                ub(i) = u;
                if i > 5
                    evx(i) = tel.xdot - z(3);
                    evp(i) = tel.phidot - z(4);
                end
                % modulator sigma-delta orde-1, npul pulsa per periode
                sp = zeros(1,npul);
                for q = 1:npul
                    acc = acc + u;
                    if acc >= 0, acc = acc - 1; sp(q) = 1; else, acc = acc + 1; sp(q) = -1; end
                end
                uReal = mean(sp);
                for q = 1:npul
                    z = rk4_prop(z, sp(q), Pt, Tpul, 1);
                end
                maxX = max(maxX, abs(z(1))); maxPhi = max(maxPhi, abs(wrap_pi(z(2))));
                if abs(z(1)) > xRail || abs(wrap_pi(z(2))) > H.phiFall
                    ok = false; iEnd = i; break;
                end
            end
            k = numel(R) + 1;
            R(k).plant = PL(a).nama; R(k).est = EST(c).nama; R(k).ic = j;
            R(k).ok = ok; R(k).maxX = maxX; R(k).maxPhi = maxPhi;
            R(k).rmsU = sqrt(mean(ub(1:iEnd).^2));
            R(k).rmsVx = sqrt(mean(evx(6:iEnd).^2));
            R(k).rmsWp = sqrt(mean(evp(6:iEnd).^2));
            R(k).tFail = iEnd*Ts;
        end
        fprintf('  %-10s %-18s selesai\n', PL(a).nama, EST(c).nama);
    end
end

fid = fopen(fullfile(outDir,'uji_elo_pdm.txt'),'w');
pr = @(varargin) fprintf(fid,varargin{:});
pr('=================================================================\n');
pr(' UJI CLOSED-LOOP DENGAN PDM DIPULSA (carrier %d Hz, %d pulsa/periode)\n', ...
   npul/Ts, npul);
pr('=================================================================\n');
pr(' Waktu  : %s\n', char(datetime('now','Format','yyyy-MM-dd HH:mm:ss')));
pr(' Model observer/controller memakai P nominal + duty DIMINTA (EST 1)\n');
pr(' atau duty TEREALISASI rata-rata pulsa periode sebelumnya (EST 3).\n');
pr(' Mode   : balance saja, %d s, Ts %.0f ms, rel %.3f m\n\n', Tmax, 1e3*Ts, xRail);
pr(' %-10s %-18s  lolos  max|x|[mm]  max|phi|[mrad]  RMS u  RMSerr vx  RMSerr wp\n');
for a = 1:numel(PL)
    for c = 1:numel(EST)
        sel = strcmp({R.plant},PL(a).nama) & strcmp({R.est},EST(c).nama);
        rr = R(sel);
        pr(' %-10s %-18s %3d/%d %10.1f %13.1f %7.3f %9.1f %10.1f\n', ...
           PL(a).nama, EST(c).nama, sum([rr.ok]), numel(rr), ...
           1e3*max([rr.maxX]), 1e3*max([rr.maxPhi]), mean([rr.rmsU]), ...
           1e3*mean([rr.rmsVx]), 1e3*mean([rr.rmsWp]));
    end
    pr('\n');
end
pr('[2] TOTAL\n');
for c = 1:numel(EST)
    sel = strcmp({R.est},EST(c).nama);
    pr('  %-18s lolos %3d/%3d (%3.0f%%)  median waktu gagal %.1f s\n', ...
       EST(c).nama, sum([R(sel).ok]), sum(sel), 100*mean([R(sel).ok]), ...
       median([R(sel & ~[R.ok]).tFail]));
end
fclose(fid);
save(fullfile(outDir,'uji_elo_pdm.mat'),'P','K','EST','PL','Z0','R');
fprintf('uji_elo_pdm: selesai.\n');
for c = 1:numel(EST)
    sel = strcmp({R.est},EST(c).nama);
    fprintf('  %-18s lolos %3d/%3d\n', EST(c).nama, sum([R(sel).ok]), sum(sel));
end

function st = new_state()
st = struct('xr',0,'vr',0,'integ',0,'zh',[0;0;0;0],'trig',false,'cnt',0, ...
            'k',0,'needInit',true,'fired',false, ...
            'xh5',zeros(5,1),'ph5',zeros(5,1),'nh5',0, ...
            'phiCont',0,'phiPrev',0,'uPrev1',0,'uPrev2',0);
end
