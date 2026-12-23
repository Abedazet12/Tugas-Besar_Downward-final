%UJI_ELO_FF Uji penguatan feedforward gesek (ffGain) saat gesek plant lebih
%   besar dari model, untuk kedua estimator. PDM dipulsa 2 kHz.
%
%   Latar: pada plant Fk 2x model, semua estimator (beda hingga dan ELO)
%   menyimpang sampai ~100 mm; jadi modus posisi cart dibatasi gesek, bukan
%   estimator. ffGain menaikkan kompensasi Coulomb tanpa mengubah estimator.
%
%   Keluaran: Matlab/estimator/hasil/uji_elo_ff.txt/.mat
%   Jalankan : uji_elo_ff

clear; close all; clc;
here = fileparts(mfilename('fullpath'));
if isempty(here), here = pwd; end
root = fileparts(here);
addpath(root);
addpath(fullfile(root,'bersama'), fullfile(root,'lqr'), ...
        fullfile(root,'swingup'), fullfile(root,'estimator'));
outDir = fullfile(here,'hasil');
if ~exist(outDir,'dir'), mkdir(outDir); end

P = parameter_plant();
G0 = gain_swingup(); H = syarat_handover();
Ts = 2e-3; nsub = 2; npul = 4; Tpul = Ts/npul;
SL = load(fullfile(root,'lqr','hasil','desain_lqr.mat')); K = SL.K;
L  = elo_gain(P, struct('nama','baku','qscale',10.0,'qacc',[1 3],'kgain',1.0), ...
              struct('Ts',Ts,'xpc',P.xpc,'thpc',P.thpc));

PL = struct('nama',{},'P',{});
PL(1) = struct('nama','nominal','P',P);
p = P; p.Fk = 2.00*P.Fk; PL(end+1) = struct('nama','Fk 2x','P',p);

Z0 = [ 0.000  0.000  0.000  0.020 -0.020  0.000;
       0.000  0.010 -0.010  0.004 -0.004  0.006;
       0.000  0.000  0.000  0.000  0.000  0.000;
       0.000  0.000  0.000  0.000  0.000  0.000];
nIC = size(Z0,2); Tmax = 12; nT = round(Tmax/Ts); xRail = 0.140;

ffs = [1.0 1.5 2.0];
est = [0 1 3];
namaEst = {'FD','ELO-1','ELO-3'};

R = struct('plant',{},'est',{},'ff',{},'ok',{},'maxX',{},'rmsU',{});
for a = 1:numel(PL)
    Pt = PL(a).P;
    for e = 1:numel(est)
        for g = 1:numel(ffs)
            G = G0; G.ffGain = ffs(g);
            for j = 1:nIC
                cfg = struct('est',est(e),'visc',true,'kick',false,'trigCart',false, ...
                             'K',K,'L',L,'L2',zeros(4,2),'uMax',1.0,'Ts',Ts, ...
                             'nsub',nsub,'clMode',1,'uReal',0);
                z = Z0(:,j); st = new_state();
                ok = true; maxX = 0; acc = 0; uReal = 0; iEnd = nT;
                ub = zeros(1,nT);
                for i = 1:nT
                    yx  = round(z(1)/P.xpc)*P.xpc;
                    phq = round(wrap_pi(z(2))/P.thpc)*P.thpc;
                    cfg.uReal = uReal;
                    [u, st, ~] = cermin_firmware(st, yx, wrap_pi(phq)+pi, P, G, H, cfg);
                    ub(i) = u;
                    sp = zeros(1,npul);
                    for q = 1:npul
                        acc = acc + u;
                        if acc >= 0, acc = acc - 1; sp(q) = 1; else, acc = acc + 1; sp(q) = -1; end
                    end
                    uReal = mean(sp);
                    for q = 1:npul, z = rk4_prop(z, sp(q), Pt, Tpul, 1); end
                    maxX = max(maxX, abs(z(1)));
                    if abs(z(1)) > xRail || abs(wrap_pi(z(2))) > H.phiFall
                        ok = false; iEnd = i; break;
                    end
                end
                k = numel(R)+1;
                R(k).plant = PL(a).nama; R(k).est = namaEst{e}; R(k).ff = ffs(g);
                R(k).ok = ok; R(k).maxX = maxX; R(k).rmsU = sqrt(mean(ub(1:iEnd).^2));
            end
        end
        fprintf('  %-8s %-6s selesai\n', PL(a).nama, namaEst{e});
    end
end

fid = fopen(fullfile(outDir,'uji_elo_ff.txt'),'w');
pr = @(varargin) fprintf(fid,varargin{:});
pr('=================================================================\n');
pr(' PENGARUH ffGain TERHADAP SIMPANGAN CART (PDM dipulsa %d Hz)\n', npul/Ts);
pr('=================================================================\n');
pr(' Waktu : %s\n', char(datetime('now','Format','yyyy-MM-dd HH:mm:ss')));
pr(' %-8s %-6s %5s  lolos  max|x|[mm]  RMS u\n','plant','est','ff');
for a = 1:numel(PL)
    for e = 1:numel(est)
        for g = 1:numel(ffs)
            sel = strcmp({R.plant},PL(a).nama) & strcmp({R.est},namaEst{e}) & ...
                  abs([R.ff]-ffs(g)) < 1e-9;
            rr = R(sel);
            pr(' %-8s %-6s %5.1f %5d/%d %10.1f %7.3f\n', PL(a).nama, namaEst{e}, ...
               ffs(g), sum([rr.ok]), numel(rr), 1e3*max([rr.maxX]), mean([rr.rmsU]));
        end
        pr('\n');
    end
end
fclose(fid);
save(fullfile(outDir,'uji_elo_ff.mat'),'P','K','L','PL','Z0','ffs','est','R');
fprintf('uji_elo_ff: selesai.\n');

function st = new_state()
st = struct('xr',0,'vr',0,'integ',0,'zh',[0;0;0;0],'trig',false,'cnt',0, ...
            'k',0,'needInit',true,'fired',false, ...
            'xh5',zeros(5,1),'ph5',zeros(5,1),'nh5',0, ...
            'phiCont',0,'phiPrev',0,'uPrev1',0,'uPrev2',0);
end
