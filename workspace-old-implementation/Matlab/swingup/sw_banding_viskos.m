%% SW_BANDING_VISKOS
% Perbandingan enam varian: plant nominal / gesek statik / Stribeck, masing-
% masing dengan feedforward Coulomb saja dan Coulomb + suku viskos.
%
% Keluaran:
%   hasil/angka_banding_viskos.json
%   hasil/ringkasan_banding_viskos.txt
%   hasil/fig/fig_banding_nominal.png
%   hasil/fig/fig_banding_stiction.png
%   hasil/fig/fig_banding_stribeck.png
%   hasil/fig/fig_banding_ringkas.png
%
% Jalankan dari folder Matlab/swingup:  matlab -batch "sw_banding_viskos"

clear; close all; clc;
here = fileparts(mfilename('fullpath'));
if isempty(here), here = pwd; end
addpath(fullfile(here,'stiction'));
outDir = fullfile(here,'hasil');
figDir = fullfile(outDir,'fig');
if ~exist(figDir,'dir'), mkdir(figDir); end

diaryFile = fullfile(outDir,'ringkasan_banding_viskos.txt');
if exist(diaryFile,'file'), delete(diaryFile); end
diary(diaryFile); diary on;

[P,cfg,G] = sw_params();
Sd = load(fullfile(outDir,'desain_swingup.mat'));
G = Sd.D.G;
cfg.ffMode = 'sign';  cfg.ffModeBal = 'vel';
[Ps,cfS,~,Vs] = st_params();
cfS.ffMode = cfg.ffMode;  cfS.ffModeBal = cfg.ffModeBal;

th0 = [-10 -5 0 5 10]*pi/180;
Z0  = [zeros(1,5); th0 - pi; zeros(1,5); zeros(1,5)];
Z0  = [Z0, [0; -pi+0.02; 0; 0.30], [0; -pi-0.02; 0; -0.30], ...
           [ 0.030; -pi; 0; 0], [-0.030; -pi; 0; 0]];
NIC = size(Z0,2);
Z3  = [0; -pi; 0; 0];

thG = [-12 -6 0 6 12]*pi/180;
xG  = [-0.040 -0.020 0 0.020 0.040];
wG  = [-0.40 0 0.40];
[TH,XX,WW] = ndgrid(thG,xG,wG);
Zg = [XX(:).'; TH(:).' - pi; zeros(numel(TH),1).'; WW(:).'];
NG = size(Zg,2);

plantName = {'nominal','stiction','stribeck'};
ffName    = {'kin','vis'};
ffLabel   = {'Coulomb saja','Coulomb + viskos'};

fprintf('=================================================================\n');
fprintf(' PERBANDINGAN FEEDFORWARD: COULOMB SAJA vs COULOMB + VISKOS\n');
fprintf('=================================================================\n');
fprintf(' Waktu : %s\n', char(datetime('now','Format','yyyy-MM-dd HH:mm:ss')));
fprintf(' %d kondisi awal + kisi %d titik\n', NIC, NG);

S = struct('plant',{},'ff',{},'nTrig',{},'nOk',{},'tMed',{},'tMin',{},'tMax',{}, ...
           'maxDE',{},'maxDEtrue',{},'maxPh',{},'maxXtrig',{},'maxVtrig',{}, ...
           'maxXsw',{},'rmsU',{},'gridOk',{},'gridMaxX',{}, ...
           'tTrig',{},'ratTrig',{},'ratTrigT',{},'phTrig',{},'xTrig',{},'vTrig',{},'okEach',{});

fprintf('\n %-10s %-18s %5s %5s %7s %7s %8s %8s %7s %6s\n', 'plant','feedforward', ...
    'trig','ok','t med','|x|mm','|dE|max','|x|trig','|v|trig','kisi');
for ip = 1:3
    for iq = 1:2
        bq = iq - 1;
        cf = cfg;  cf.ffBeq = bq;
        if ip == 1
            [L,~,~] = sw_elo_design(P,cf);
            runIt = @(PP,ZZ,oo) sw_sim_core(PP,cf,G,ZZ,oo);
            PP = P;
        else
            cfs = cfS;  cfs.ffBeq = bq;
            [Ls,~,~] = sw_elo_design(Ps,cfs);
            runIt = @(PP,ZZ,oo) st_sim_core(PP,cfs,G,ZZ,oo);
            PP = Ps;  PP.Fs = Vs.FsNom;
            if ip == 2, PP.slip = 'kinetic'; else, PP.slip = 'stribeck'; end
            cf = cfs;
            L = Ls;
        end
        opt = struct('Tmax',cf.TswMax+cf.Tend,'elo',true,'L',L,'trigger',true, ...
                     'kick',true,'ff',cf.ffMode,'recCols',1:NIC);
        R = runIt(PP,Z0,opt);
        optG = opt;  optG.recCols = 3;
        Rg = runIt(PP,Zg,optG);

        m = R.trig;
        okA = R.ok & m;
        S(end+1) = struct('plant',plantName{ip},'ff',ffName{iq}, ...
            'nTrig',sum(m),'nOk',sum(R.ok),'tMed',median(R.tTrig(m)), ...
            'tMin',min(R.tTrig(m)),'tMax',max(R.tTrig(m)), ...
            'maxDE',max(R.ratTrig(m)),'maxDEtrue',max(R.ratTrigT(m)), ...
            'maxPh',max(R.phTrig(m)),'maxXtrig',max(abs(R.xTrig(m))), ...
            'maxVtrig',max(abs(R.vTrig(m))),'maxXsw',max(R.maxXsw), ...
            'rmsU',mean(R.rmsU),'gridOk',sum(Rg.ok),'gridMaxX',max(Rg.maxXsw), ...
            'tTrig',R.tTrig,'ratTrig',R.ratTrig,'ratTrigT',R.ratTrigT,'phTrig',R.phTrig, ...
            'xTrig',R.xTrig,'vTrig',R.vTrig,'okEach',R.ok); %#ok<SAGROW>

        fprintf(' %-10s %-18s %4d/%d %4d/%d %7.2f %7.1f %8.3f %8.1f %7.3f %4d/%d\n', ...
            plantName{ip}, ffLabel{iq}, sum(m), NIC, sum(R.ok), NIC, ...
            S(end).tMed, 1e3*S(end).maxXsw, 100*S(end).maxDE, ...
            1e3*S(end).maxXtrig, S(end).maxVtrig, S(end).gridOk, NG);
    end
end

%% Gambar per plant: satu kasus (theta0 = 0, x0 = 0), dua varian feedforward
cK = [0.85 0.35 0.10];  cV = [0.15 0.45 0.75];  cL = [cK; cV];  ls = {'--','-'};
for ip = 1:3
    HH = {};
    for iq = 1:2
        bq = iq - 1;
        cf = cfg;  cf.ffBeq = bq;
        if ip == 1
            [L,~,~] = sw_elo_design(P,cf);
            PP = P;
            opt = struct('Tmax',cf.TswMax+cf.Tend,'elo',true,'L',L,'trigger',true, ...
                         'kick',true,'ff',cf.ffMode,'recCols',1);
            R = sw_sim_core(PP,cf,G,Z3,opt);
        else
            cfs = cfS;  cfs.ffBeq = bq;
            [Ls,~,~] = sw_elo_design(Ps,cfs);
            PP = Ps;  PP.Fs = Vs.FsNom;
            if ip == 2, PP.slip = 'kinetic'; else, PP.slip = 'stribeck'; end
            opt = struct('Tmax',cfs.TswMax+cfs.Tend,'elo',true,'L',Ls,'trigger',true, ...
                         'kick',true,'ff',cfs.ffMode,'recCols',1);
            R = st_sim_core(PP,cfs,G,Z3,opt);
            cf = cfs;
        end
        HH{iq} = R; %#ok<SAGROW>
    end

    f = figure('Visible','off','Position',[60 60 900 760],'Color','w');
    fsL = 9; lw = 1.3;
    subplot(4,1,1); hold on; grid on;
    hleg = gobjects(1,2);
    for iq = 1:2
        Hh = HH{iq}.H;  n = numel(Hh.t);
        hleg(iq) = plot(Hh.t, squeeze(sw_wrap(Hh.Z(2,1,1:n)))*180/pi, 'LineWidth',lw, ...
            'Color',cL(iq,:),'LineStyle',ls{iq});
        kT = HH{iq}.kTrig(1);
        if isfinite(kT)
            plot(Hh.t(kT), sw_wrap(Hh.Z(2,1,kT))*180/pi,'p','MarkerSize',12, ...
                'MarkerFaceColor',cL(iq,:),'MarkerEdgeColor','k','HandleVisibility','off');
        end
    end
    yline(30,'k--'); yline(-30,'k--');
    ylabel('\phi [deg]'); title('Sudut dari tegak','FontSize',fsL);
    legend(hleg, ffLabel, 'Location','northeast','FontSize',7);
    xlim([0 14]);
    subplot(4,1,2); hold on; grid on;
    for iq = 1:2
        Hh = HH{iq}.H;  n = numel(Hh.t);
        plot(Hh.t, 100*squeeze(Hh.Ep(1,1:n)).'/P.Estar, 'LineWidth',lw, ...
            'Color',cL(iq,:),'LineStyle',ls{iq});
    end
    yline(99,'k:'); yline(101,'k:');
    ylabel('E_p/E^* [%]'); title('Energi pendulum','FontSize',fsL);
    xlim([0 14]);
    subplot(4,1,3); hold on; grid on;
    for iq = 1:2
        Hh = HH{iq}.H;  n = numel(Hh.t);
        plot(Hh.t, 1e3*squeeze(Hh.Z(1,1,1:n)).', 'LineWidth',lw, ...
            'Color',cL(iq,:),'LineStyle',ls{iq});
    end
    yline(1e3*cfg.xLim,'r--','LineWidth',1.1);
    yline(-1e3*cfg.xLim,'r--','LineWidth',1.1);
    ylabel('x [mm]'); title('Posisi cart','FontSize',fsL);
    xlim([0 14]);
    subplot(4,1,4); hold on; grid on;
    for iq = 1:2
        Hh = HH{iq}.H;  n = numel(Hh.t);
        plot(Hh.t, squeeze(Hh.U(1,1:n)).', 'LineWidth',0.9, ...
            'Color',cL(iq,:),'LineStyle',ls{iq});
    end
    yline(1,'k--'); yline(-1,'k--');
    xlabel('t [s]'); ylabel('u [duty]'); title('Duty total','FontSize',fsL);
    xlim([0 14]);
    print(f,'-dpng','-r150',fullfile(figDir,sprintf('fig_banding_%s.png',plantName{ip})));
    close(f);
end

%% Gambar ringkas: jumlah lolos per varian
lab = cell(1,6);  okN = zeros(1,6);  okG = zeros(1,6);
q = 0;
for ip = 1:3
    for iq = 1:2
        q = q + 1;
        i = find(strcmp({S.plant},plantName{ip}) & strcmp({S.ff},ffName{iq}));
        okN(q) = S(i).nOk;  okG(q) = S(i).gridOk;
        lab{q} = sprintf('%s — %s', plantName{ip}, ffLabel{iq});
    end
end
f = figure('Visible','off','Position',[60 60 900 320],'Color','w');
subplot(1,2,1);
barh(1:6, okN, 'FaceColor',[0.35 0.55 0.75]); grid on;
set(gca,'YTick',1:6,'YTickLabel',lab,'YDir','reverse','FontSize',7);
xlim([0 9]); xlabel('lolos dari 9 titik desain');
title('Sembilan titik desain','FontSize',9);
subplot(1,2,2);
barh(1:6, okG, 'FaceColor',[0.85 0.55 0.20]); grid on;
set(gca,'YTick',1:6,'YTickLabel',lab,'YDir','reverse','FontSize',7);
xlim([0 75]); xlabel('lolos dari 75 titik kisi');
title('Kisi 75 titik','FontSize',9);
print(f,'-dpng','-r150',fullfile(figDir,'fig_banding_ringkas.png')); close(f);

%% Simpan
save(fullfile(outDir,'banding_viskos.mat'),'S','NIC','NG');
J = struct();
J.plant = {S.plant};  J.ff = {S.ff};
J.nTrig = [S.nTrig];  J.nOk = [S.nOk];
J.tMed = [S.tMed];    J.tMin = [S.tMin];   J.tMax = [S.tMax];
J.maxDE = [S.maxDE];  J.maxDEtrue = [S.maxDEtrue];  J.maxPh = [S.maxPh];
J.maxXtrig = [S.maxXtrig];  J.maxVtrig = [S.maxVtrig];
J.maxXsw = [S.maxXsw];  J.rmsU = [S.rmsU];
J.gridOk = [S.gridOk];  J.gridMaxX = [S.gridMaxX];
J.tTrig = S(1).tTrig;  J.NIC = NIC;  J.NG = NG;
J.tt = [S.tTrig];  J.dE = [S.ratTrig];  J.dEtrue = [S.ratTrigT];
J.ph = [S.phTrig];  J.xx = [S.xTrig];  J.vv = [S.vTrig];  J.okEach = [S.okEach];
fid = fopen(fullfile(outDir,'angka_banding_viskos.json'),'w');
fprintf(fid,'%s',jsonencode(J)); fclose(fid);

fprintf('\nBerkas: %s\n', outDir);
diary off;
