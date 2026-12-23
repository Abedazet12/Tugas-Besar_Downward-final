%UJI_ROBUST_SWINGUP Robustness kaskade swing-up terhadap mismatch parameter.
%
%   Kontroler, observer, feedforward, dan syarat handover dibekukan pada nilai
%   nominal (seperti firmware); plant disimulasikan dengan parameter tersampel
%   pada batas ketidakpastian identifikasi. Yang diuji adalah apakah handover
%   dan tangkapan tetap terjadi ketika model tidak sama dengan plant.
%
%   Keluaran: swingup/hasil/uji_robust_swingup.mat, .txt, .json
%   Jalankan: cd swingup; uji_robust_swingup

clear; close all; clc;

here   = fileparts(mfilename('fullpath'));
if isempty(here), here = pwd; end
root   = fileparts(here);
addpath(root);
addpath(fullfile(root,'bersama'), fullfile(root,'lqr'), ...
        fullfile(root,'swingup'), fullfile(root,'estimator'));
outDir = fullfile(here,'hasil');
if ~exist(outDir,'dir'), mkdir(outDir); end

P    = parameter_plant();
G    = gain_swingup();
H    = syarat_handover();
S    = load(fullfile(root,'lqr','hasil','desain_lqr.mat'));
K    = S.K;
Ts   = 2e-3; nsub = 2;

unc = struct('ku',0.05, 'beq',0.10, 'Fk',0.10, 'Fs',0.10, 'Jp',0.02, ...
             'Bth',0.15, 'Tk',0.15, 'm',0.02, 'Mp',0.02, 'l',0.01);
nm = fieldnames(unc);

rng(424242,'twister');
nSamp = 20;
skala = 1.0;

th0 = [-10 -5 0 5 10]*pi/180;
Z0  = [zeros(1,5); th0 - pi; zeros(1,5); zeros(1,5)];
Z0  = [Z0, [0; -pi+0.02; 0; 0.30], [0; -pi-0.02; 0; -0.30], ...
            [ 0.030; -pi; 0; 0], [-0.030; -pi; 0; 0]];
nIC = size(Z0,2);
nT  = round(12.0/Ts);

cfg = struct('est',0,'visc',true,'kick',true,'trigCart',H.trigCart, ...
             'K',K,'L',zeros(4,2),'uMax',1.0,'Ts',Ts,'nsub',nsub);

hasil = repmat(struct('faktor',[],'nTrig',0,'nOk',0,'tMed',NaN, ...
                      'maxX',0,'fell',0), 1, nSamp+1);
for s = 0:nSamp          % s = 0: plant nominal (baseline)
    if s == 0
        Pi = P; faktor = ones(numel(nm),1);
    else
        uncv   = cellfun(@(f) unc.(f), nm);
        faktor = 1 + skala*uncv.*(2*rand(numel(nm),1)-1);
        args = cell(1,2*numel(nm));
        for k = 1:numel(nm)
            args{2*k-1} = nm{k};
            args{2*k}   = P.(nm{k})*faktor(k);
        end
        Pi = parameter_plant(args{:});
    end

    tT = nan(1,nIC); okS = false(1,nIC); mx = zeros(1,nIC); fellS = false(1,nIC);
    for j = 1:nIC
        z  = Z0(:,j);
        st = struct('xr',0,'vr',0,'integ',0,'zh',[0;0;0;0],'trig',false, ...
            'cnt',0,'k',0,'needInit',true,'fired',false,'xh5',zeros(5,1), ...
            'ph5',zeros(5,1),'nh5',0,'phiCont',0,'phiPrev',0, ...
            'uPrev1',0,'uPrev2',0);
        tTrig = NaN; fell = false; fallCnt = 0; maxX = 0;
        xh = zeros(1,nT); phh = zeros(1,nT);
        for i = 1:nT
            t  = (i-1)*Ts;
            yx = round(z(1)/P.xpc)*P.xpc;
            phq = round(wrap_pi(z(2))/P.thpc)*P.thpc;
            [u, st, ~] = cermin_firmware(st, yx, wrap_pi(phq)+pi, P, G, H, cfg);
            maxX = max(maxX, abs(z(1)));
            xh(i) = z(1); phh(i) = wrap_pi(z(2));
            if st.trig
                if abs(wrap_pi(z(2))) > H.phiFall
                    fallCnt = fallCnt + 1;
                    if fallCnt > round(H.fallTime/Ts), fell = true; end
                else
                    fallCnt = 0;
                end
            end
            if st.fired && isnan(tTrig), tTrig = t; end
            z = rk4_prop(z, u, Pi, Ts, nsub);
            if abs(z(1)) > H.xLim, break; end
            if fell, break; end
        end
        ok = false;
        if ~isnan(tTrig) && ~fell && maxX <= H.xLim
            iTrig = round(tTrig/Ts);
            iEndW = iTrig + round(6.0/Ts);
            if iEndW <= nT - 1
                idx = (iTrig+1):(iEndW+1);
                out = abs(xh(idx)) > 0.05 | abs(phh(idx)) > 0.017;
                q   = find(out,1,'last');
                ok  = isempty(q) || (idx(q) <= iEndW+1 - round(0.8/Ts));
            end
        end
        tT(j) = tTrig; okS(j) = ok; mx(j) = maxX; fellS(j) = fell;
    end
    hasil(s+1) = struct('faktor',faktor,'nTrig',sum(~isnan(tT)), ...
        'nOk',sum(okS),'tMed',median(tT(~isnan(tT))), ...
        'maxX',max(mx),'fell',sum(fellS));
    fprintf('  sampel %2d: handover %d/%d, tangkap %d/%d, max|x| %.1f mm\n', ...
            s, sum(~isnan(tT)), nIC, sum(okS), nIC, 1e3*max(mx));
end

% ------------------------------------------------------------- ringkasan
fid = fopen(fullfile(outDir,'uji_robust_swingup.txt'),'w');
pr = @(varargin) fprintf(fid,varargin{:});
pr('=================================================================\n');
pr(' ROBUSTNESS KASKADE SWING-UP TERHADAP MISMATCH PARAMETER\n');
pr('=================================================================\n');
pr(' Waktu     : %s\n', char(datetime('now','Format','yyyy-MM-dd HH:mm:ss')));
pr(' Kontroler : nominal (cermin firmware), EST 0, TRIG 0, VISC 1\n');
pr(' Plant     : parameter tersampel, batas 1x CI identifikasi\n');
pr(' Ketidakpastian: ');
for k = 1:numel(nm), pr('%s %.0f%%  ', nm{k}, 100*unc.(nm{k})); end
pr('\n');
pr(' Sampel    : %d (+1 baseline nominal), %d kondisi awal, horizon 12 s\n', ...
   nSamp, nIC);
pr('=================================================================\n\n');

pr('  #   handover  tangkap  t median [s]  max|x| [mm]  jatuh\n');
for s = 1:numel(hasil)
    lbl = 'nom';
    if s > 1, lbl = sprintf('%2d', s-1); end
    pr('  %-3s %5d/%d %7d/%d %11s %12.1f %6d\n', lbl, hasil(s).nTrig, nIC, ...
       hasil(s).nOk, nIC, ...
       sprintf('%.2f',hasil(s).tMed), 1e3*hasil(s).maxX, hasil(s).fell);
end

base = hasil(1);
pr('\n RINGKASAN\n');
pr('  Baseline nominal        : handover %d/%d, tangkap %d/%d\n', ...
   base.nTrig, nIC, base.nOk, nIC);
sem = hasil(2:end);
pr('  Sampel mismatch         : %d\n', numel(sem));
pr('  Handover 9/9            : %d/%d sampel\n', sum([sem.nTrig] == nIC), numel(sem));
pr('  Tangkap 9/9             : %d/%d sampel\n', sum([sem.nOk] == nIC), numel(sem));
pr('  Handover minimum        : %d/9; tangkap minimum: %d/9\n', ...
   min([sem.nTrig]), min([sem.nOk]));
pr('  Ekskursi cart maksimum  : %.1f mm\n', 1e3*max([sem.maxX]));
pr('  Jatuh (total)           : %d\n', sum([sem.fell]));
fclose(fid);

save(fullfile(outDir,'uji_robust_swingup.mat'),'P','G','H','K','unc','skala', ...
     'nSamp','hasil','nIC');

J = struct();
J.unc = unc; J.skala = skala; J.nSamp = nSamp; J.nIC = nIC;
J.hasil = hasil;
J.handover_all = sum([hasil(2:end).nTrig] == nIC);
J.tangkap_all  = sum([hasil(2:end).nOk] == nIC);
fidj = fopen(fullfile(outDir,'uji_robust_swingup.json'),'w');
fprintf(fidj,'%s',jsonencode(J,'PrettyPrint',true));
fclose(fidj);

fprintf('uji_robust_swingup: selesai. handover 9/9 pada %d/%d sampel, tangkap 9/9 pada %d/%d\n', ...
        sum([hasil(2:end).nTrig] == nIC), numel(sem), ...
        sum([hasil(2:end).nOk] == nIC), numel(sem));
