%SIMULASI_SWINGUP Simulasi kaskade swing-up -> handover -> LQR, cermin firmware.
%
%   Memakai cermin_firmware.m (salinan urutan swingup_core.cpp), parameter
%   parameter_plant.m, gain gain_swingup.m, dan syarat handover
%   syarat_handover.m. Pengukuran encoder dikuantisasi (xpc, thpc).
%
%   Yang dijalankan:
%     [1] sembilan kondisi awal desain, estimator beda hingga (EST 0, bawaan)
%         dan ELO ketiga varian (EST 1)
%     [2] galat estimasi RMS terhadap state sebenarnya
%     [3] sensitivitas gain swing-up terhadap keberhasilan handover
%
%   Keluaran: Matlab/hasil/simulasi_swingup.mat, .txt, .json, fig/*.png
%   Jalankan:  simulasi_swingup   (setelah desain_lqr)

clear; close all; clc;

here   = fileparts(mfilename('fullpath'));
if isempty(here), here = pwd; end
root   = fileparts(here);          % folder Matlab
addpath(root);
addpath(fullfile(root,'bersama'), fullfile(root,'lqr'), ...
        fullfile(root,'swingup'), fullfile(root,'estimator'));
outDir = fullfile(here,'hasil');
figDir = fullfile(outDir,'fig');
if ~exist(outDir,'dir'), mkdir(outDir); end
if ~exist(figDir,'dir'), mkdir(figDir); end

P  = parameter_plant();
G  = gain_swingup();
H  = syarat_handover();
Ts = 2e-3; nsub = 2;

fLqr = fullfile(root,'lqr','hasil','desain_lqr.mat');
if exist(fLqr,'file')
    S = load(fLqr); K = S.K;
else
    [A,B] = lin_model(P);
    Q = diag([1/0.12^2, 1/0.20^2, 1/0.50^2, 1/3.00^2]);
    K = lqr(A,B,Q,1);
end

% --------------------------------------------------------- kondisi awal
th0 = [-10 -5 0 5 10]*pi/180;
Z0  = [zeros(1,5); th0 - pi; zeros(1,5); zeros(1,5)];
Z0  = [Z0, [0; -pi+0.02; 0; 0.30], [0; -pi-0.02; 0; -0.30], ...
            [ 0.030; -pi; 0; 0], [-0.030; -pi; 0; 0]];
nIC = size(Z0,2);

% ------------------------------------------------------------ konfigurasi
V = varian_elo();
Lv = cell(1,numel(V));
for i = 1:numel(V)
    Lv{i} = elo_gain(P,V(i),struct('Ts',Ts,'xpc',P.xpc,'thpc',P.thpc));
end
configs = [ ...
    struct('nama','EST 0 beda hingga','est',0,'L',zeros(4,2)); ...
    struct('nama','EST 1 ELO baku',   'est',1,'L',Lv{1}); ...
    struct('nama','EST 1 ELO cepat',  'est',1,'L',Lv{2}); ...
    struct('nama','EST 1 ELO halus',  'est',1,'L',Lv{3})];

runOpt = struct('Tmax',14.0);
nT = round(runOpt.Tmax/Ts);

% ------------------------------------------------------------- simulasi
res = struct('cfg',{},'tTrig',{},'ok',{},'maxX',{},'maxU',{},'fell',{}, ...
             'rmsVx',{},'rmsWp',{},'maxPhi',{},'rmsUbal',{});
trace = struct('t',{},'x',{},'phi',{},'u',{},'wtrue',{},'what',{});
for c = 1:numel(configs)
    cfg = struct('est',configs(c).est, 'visc',true, 'kick',true, ...
                 'trigCart',H.trigCart, 'K',K, 'L',configs(c).L, ...
                 'uMax',1.0, 'Ts',Ts, 'nsub',nsub);
    for j = 1:nIC
        z  = Z0(:,j);
        st = new_state();
        tTrig = NaN; fell = false; maxX = 0; maxU = 0; maxPhi = 0;
        fallCnt = 0;
        ub = zeros(1,1500);   % duty 3 detik terakhir (riak fase balance)
        tr = struct('t',zeros(1,nT),'x',zeros(1,nT),'phi',zeros(1,nT), ...
                    'u',zeros(1,nT),'wtrue',zeros(1,nT),'what',zeros(1,nT));
        evx = []; evp = [];
        for i = 1:nT
            t = (i-1)*Ts;
            yx  = round(z(1)/P.xpc)*P.xpc;
            phq = round(wrap_pi(z(2))/P.thpc)*P.thpc;
            yth = wrap_pi(phq) + pi;

            [u, st, tel] = cermin_firmware(st, yx, yth, P, G, H, cfg);

            % rekam
            tr.t(i)=t; tr.x(i)=z(1); tr.phi(i)=z(2); tr.u(i)=u;
            tr.wtrue(i)=z(4); tr.what(i)=tel.phidot;
            if i > 5
                evx(end+1) = tel.xdot - z(3); %#ok<SAGROW>
                evp(end+1) = tel.phidot - z(4); %#ok<SAGROW>
            end

            maxX = max(maxX, abs(z(1))); maxU = max(maxU, abs(u));
            if i > nT - 1500, ub(i - (nT-1500)) = u; end
            if st.trig
                maxPhi = max(maxPhi, abs(wrap_pi(z(2))));
                if abs(wrap_pi(z(2))) > H.phiFall
                    fallCnt = fallCnt + 1;
                    if fallCnt > round(H.fallTime/Ts), fell = true; end
                else
                    fallCnt = 0;
                end
            end
            if st.fired && isnan(tTrig), tTrig = t; end

            z = rk4_prop(z, u, P, Ts, nsub);

            if abs(z(1)) > H.xLim, break; end
            if fell, break; end
        end

        ok = false;
        if ~isnan(tTrig) && ~fell && maxX <= H.xLim
            % Jendela penilaian 6 s setelah trigger, memakai indeks sampel
            % (bukan selisih waktu) supaya tidak terpengaruh pembulatan.
            iTrig = round(tTrig/Ts);
            iEndW = iTrig + round(6.0/Ts);
            if iEndW <= nT - 1
                idx = (iTrig+1):(iEndW+1);
                out = abs(tr.x(idx)) > 0.05 | abs(wrap_pi(tr.phi(idx))) > 0.017;
                q   = find(out,1,'last');
                ok  = isempty(q) || (idx(q) <= iEndW+1 - round(0.8/Ts));
            end
        end

        res(end+1) = struct('cfg',configs(c).nama,'tTrig',tTrig,'ok',ok, ...
                            'maxX',maxX,'maxU',maxU,'fell',fell, ...
                            'rmsVx',sqrt(mean(evx.^2)),'rmsWp',sqrt(mean(evp.^2)),'rmsUbal',rms(ub), ...
                            'maxPhi',maxPhi); %#ok<SAGROW>
        if j == 3
            trace(end+1) = struct('t',tr.t,'x',tr.x,'phi',tr.phi,'u',tr.u, ...
                                  'wtrue',tr.wtrue,'what',tr.what); %#ok<SAGROW>
        end
    end
end

% -------------------------------------------------- sensitivitas gain
Gs = {G, G};
Gs{2}.xRefMax = 0.060;
Gs{3} = G; Gs{3}.xRefMax = 0.100;
Gs{4} = G; Gs{4}.ke = 6.4;
namaS = {'nominal','xRefMax 0.060','xRefMax 0.100','ke 0.8x'};
sens = struct('nama',{},'nTrig',{},'nOk',{},'tMed',{},'maxX',{});
for s = 1:numel(Gs)
    cfg = struct('est',0,'visc',true,'kick',true,'trigCart',H.trigCart, ...
                 'K',K,'L',zeros(4,2),'uMax',1.0,'Ts',Ts,'nsub',nsub);
    tT = nan(1,nIC); mx = zeros(1,nIC); okS = false(1,nIC);
    for j = 1:nIC
        z = Z0(:,j); st = new_state(); fell = false; maxX = 0; tTrig = NaN;
        for i = 1:nT
            t = (i-1)*Ts;
            yx  = round(z(1)/P.xpc)*P.xpc;
            phq = round(wrap_pi(z(2))/P.thpc)*P.thpc;
            [u, st, ~] = cermin_firmware(st, yx, wrap_pi(phq)+pi, P, Gs{s}, H, cfg);
            maxX = max(maxX, abs(z(1)));
            if st.fired && isnan(tTrig), tTrig = t; end
            if abs(wrap_pi(z(2))) > H.phiFall && st.trig, fell = true; end
            z = rk4_prop(z, u, P, Ts, nsub);
            if abs(z(1)) > H.xLim || fell, break; end
        end
        tT(j) = tTrig; mx(j) = maxX;
        okS(j) = ~isnan(tTrig) && ~fell && maxX <= H.xLim;
    end
    sens(end+1) = struct('nama',namaS{s},'nTrig',sum(~isnan(tT)), ...
                         'nOk',sum(okS),'tMed',median(tT(~isnan(tT))), ...
                         'maxX',max(mx)); %#ok<SAGROW>
end

% ------------------------------------------------------------- keluaran
fid = fopen(fullfile(outDir,'simulasi_swingup.txt'),'w');
pr = @(varargin) fprintf(fid,varargin{:});
pr('=================================================================\n');
pr(' SIMULASI KASKADE: SWING-UP -> HANDOVER -> LQR\n');
pr('=================================================================\n');
pr(' Waktu     : %s\n', char(datetime('now','Format','yyyy-MM-dd HH:mm:ss')));
pr(' Parameter : parameter_plant.m (old-v1, sama dengan firmware)\n');
pr(' Kontroler : salinan firmware (cermin_firmware.m), Ts %.1f ms, nsub %d\n', Ts*1e3, nsub);
pr(' Trigger   : |dE|/E* <= %.1f%%, |phi| <= %.0f deg, phi*phidot <= 0, %d sampel\n', ...
   100*H.dEThr, H.phiThr*180/pi, H.trigDwell);
pr(' Batas     : |x| <= %.3f m (gugur), |phi| > %.2f rad (jatuh)\n', H.xLim, H.phiFall);
pr('=================================================================\n\n');

pr('[1] HASIL PER KONDISI AWAL\n');
pr('  cfg                 #  tTrig   max|x|   max|u|   RMS vx   RMS wp   RMS u(akhir)  ok\n');
pr('                           [s]     [mm]                    [mm/s] [mrad/s]\n');
for c = 1:numel(configs)
    for j = 1:nIC
        i = (c-1)*nIC + j;
        pr('  %-18s %2d %6.2f %8.1f %8.2f %8.1f %8.1f %10.3f    %d\n', ...
           res(i).cfg, j, res(i).tTrig, 1e3*res(i).maxX, res(i).maxU, ...
           1e3*res(i).rmsVx, 1e3*res(i).rmsWp, res(i).rmsUbal, res(i).ok);
    end
    nT_ = sum(~isnan([res((c-1)*nIC+(1:nIC)).tTrig]));
    nO_ = sum([res((c-1)*nIC+(1:nIC)).ok]);
    pr('  --> handover %d/%d, tertangkap %d/%d\n\n', nT_, nIC, nO_, nIC);
end

pr('[2] RINGKASAN ESTIMATOR (galat RMS seluruh run, terhadap state sebenarnya)\n');
pr('  cfg                 vx [mm/s]   wp [mrad/s]   u_bal RMS\n');
for c = 1:numel(configs)
    sel = (c-1)*nIC + (1:nIC);
    pr('  %-18s %9.1f %12.1f %11.3f\n', configs(c).nama, ...
       1e3*mean([res(sel).rmsVx]), 1e3*mean([res(sel).rmsWp]), mean([res(sel).rmsUbal]));
end
pr('\n');

pr('[3] SENSITIVITAS GAIN SWING-UP (EST 0)\n');
pr('  kasus             handover   max|x| [mm]\n');
for i = 1:numel(sens)
    pr('  %-16s %5d/%d %12.1f\n', sens(i).nama, sens(i).nTrig, nIC, 1e3*sens(i).maxX);
end
fclose(fid);

save(fullfile(outDir,'simulasi_swingup.mat'),'P','G','H','K','V','configs', ...
     'Z0','res','sens','trace');

% ------------------------------------------------------------- gambar
c1 = find(strcmp({res.cfg},'EST 0 beda hingga'));
c2 = find(strcmp({res.cfg},'EST 1 ELO baku'));
if ~isempty(trace)
    f = figure('Visible','off','Position',[100 100 900 600]);
    subplot(3,1,1);
    plot(trace(1).t, wrap_pi(trace(1).phi)*180/pi,'b'); hold on;
    plot(trace(2).t, wrap_pi(trace(2).phi)*180/pi,'r--');
    yline(30,'k:'); yline(-30,'k:');
    ylabel('\phi [deg]'); grid on; legend('EST 0','EST 1 ELO','30^o','Location','best');
    title('Kaskade dari keadaan menggantung (kondisi awal 3)');
    subplot(3,1,2);
    plot(trace(1).t, 1e3*trace(1).x,'b'); hold on;
    plot(trace(2).t, 1e3*trace(2).x,'r--');
    yline(100,'k:'); yline(-100,'k:');
    ylabel('x [mm]'); grid on;
    subplot(3,1,3);
    plot(trace(1).t, trace(1).u,'b'); hold on;
    plot(trace(2).t, trace(2).u,'r--');
    ylabel('u [duty]'); xlabel('t [s]'); grid on;
    print(f,'-dpng','-r120',fullfile(figDir,'fig_kaskade.png')); close(f);

    f = figure('Visible','off','Position',[100 100 900 400]);
    plot(trace(1).t, 1e3*(trace(1).what - trace(1).wtrue),'b'); hold on;
    plot(trace(2).t, 1e3*(trace(2).what - trace(2).wtrue),'r--');
    xlim([0 3]); ylim([-400 400]);
    ylabel('galat \phi dot [mrad/s]'); xlabel('t [s]'); grid on;
    legend('EST 0','EST 1 ELO','Location','best');
    title('Galat estimasi kecepatan sudut pada fase swing-up');
    print(f,'-dpng','-r120',fullfile(figDir,'fig_estimator.png')); close(f);
end

J = struct();
J.syarat = H; J.gain = G;
J.hasil = res; J.sens = sens;
fidj = fopen(fullfile(outDir,'simulasi_swingup.json'),'w');
fprintf(fidj,'%s',jsonencode(J,'PrettyPrint',true));
fclose(fidj);

fprintf('simulasi_swingup: selesai.\n');
for c = 1:numel(configs)
    sel = (c-1)*nIC + (1:nIC);
    fprintf('  %-18s handover %d/%d, tertangkap %d/%d\n', configs(c).nama, ...
            sum(~isnan([res(sel).tTrig])), nIC, sum([res(sel).ok]), nIC);
end

% -------------------------------------------------------------------------
function st = new_state()
%NEW_STATE State internal firmware pada awal run.
st = struct('xr',0,'vr',0,'integ',0,'zh',[0;0;0;0],'trig',false,'cnt',0, ...
            'k',0,'needInit',true,'fired',false, ...
            'xh5',zeros(5,1),'ph5',zeros(5,1),'nh5',0, ...
            'phiCont',0,'phiPrev',0,'uPrev1',0,'uPrev2',0);
end
