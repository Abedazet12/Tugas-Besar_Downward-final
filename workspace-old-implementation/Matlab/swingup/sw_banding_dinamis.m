%% SW_BANDING_DINAMIS
% Empat bentuk feedforward gesek cart pada tiga model plant:
%   kin   : Coulomb berbasis tanda (swing-up) / kecepatan (balance), tanpa viskos
%   vis   : sama dengan kin + suku viskos (ffBeq = 1)
%   strib : Coulomb berbentuk kurva Stribeck: Fh = Fk + kappa*(Fs-Fk)*exp(-(v/vs)^2)
%   pulse : Coulomb kecepatan + pulsa breakaway saat cart terdeteksi diam
%
% Kontroler, observer, ambang handover, dan kriteria penilaian SAMA untuk
% keempat varian; yang berubah hanya bentuk feedforward.
%
% Keluaran:
%   hasil/angka_banding_dinamis.json
%   hasil/ringkasan_banding_dinamis.txt
%   hasil/fig/fig_dinamis_<plant>.png
%   hasil/fig/fig_dinamis_ringkas.png
%
% Jalankan dari folder Matlab/swingup:  matlab -batch "sw_banding_dinamis"

clear; close all; clc;
here = fileparts(mfilename('fullpath'));
if isempty(here), here = pwd; end
addpath(fullfile(here,'stiction'));
outDir = fullfile(here,'hasil');
figDir = fullfile(outDir,'fig');
if ~exist(figDir,'dir'), mkdir(figDir); end

diaryFile = fullfile(outDir,'ringkasan_banding_dinamis.txt');
if exist(diaryFile,'file'), delete(diaryFile); end
diary(diaryFile); diary on;

[P,cfg,G] = sw_params();
Sd = load(fullfile(outDir,'desain_swingup.mat'));
G = Sd.D.G;
[Ps,cfS,~,Vs] = st_params();

%% Setelan varian feedforward
ffn   = {'kin','vis','strib','pulse'};
ffSw  = {'sign','sign','strib','pulse'};
ffBal = {'vel','vel','strib','pulse'};
ffBeq = [0 1 1 1];
ffLab = {'Coulomb saja','Coulomb + viskos','Stribeck (kappa 0,70)','Coulomb + pulsa'};
NV = numel(ffn);

dyn = struct('ffDynKappa',0.70, 'ffDynVs',0.020, 'ffDynFsMargin',1.05, ...
             'ffDynTpulse',0.025, 'ffDynTcool',0.150, 'ffDynUdem',0.050, ...
             'ffDynTdet',0.060);
cfg = set_dyn(cfg,dyn);   cfS = set_dyn(cfS,dyn);

cfg.ffMode = ffSw{1};  cfg.ffModeBal = ffBal{1};  cfg.ffBeq = ffBeq(1);
cfS.ffMode = ffSw{1};  cfS.ffModeBal = ffBal{1};  cfS.ffBeq = ffBeq(1);

%% Kondisi awal dan kisi uji (sama dengan sw_banding_viskos.m)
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

fprintf('=================================================================\n');
fprintf(' FEEDFORWARD STATIS vs DINAMIS (GESEK CART)\n');
fprintf('=================================================================\n');
fprintf(' Waktu : %s\n', char(datetime('now','Format','yyyy-MM-dd HH:mm:ss')));
fprintf(' %d kondisi awal + kisi %d titik\n', NIC, NG);
fprintf(' Setelan dinamis: kappa %.2f, mFs %.2f, Tp %.0f ms, Tc %.0f ms,', ...
        dyn.ffDynKappa, dyn.ffDynFsMargin, 1e3*dyn.ffDynTpulse, 1e3*dyn.ffDynTcool);
fprintf(' Udem %.2f, Tdet %.0f ms\n\n', dyn.ffDynUdem, 1e3*dyn.ffDynTdet);

S = struct('plant',{},'ff',{},'nTrig',{},'nOk',{},'tMed',{},'tMin',{},'tMax',{}, ...
           'maxDE',{},'maxDEtrue',{},'maxPh',{},'maxXtrig',{},'maxVtrig',{}, ...
           'maxXsw',{},'rmsU',{},'gridOk',{},'gridMaxX',{},'ffFire',{},'ffPulseT',{}, ...
           'tTrig',{},'ratTrig',{},'ratTrigT',{},'phTrig',{},'xTrig',{},'vTrig',{}, ...
           'okEach',{},'gridOkEach',{});

fprintf(' %-10s %-22s %7s %7s %7s %8s %7s %6s %5s\n', 'plant','feedforward', ...
    'trig','ok','t med','|x|mm','|dE|','kisi','pls');
for ip = 1:3
    for iv = 1:NV
        if ip == 1
            cf = cfg;
            cf.ffMode = ffSw{iv};  cf.ffModeBal = ffBal{iv};  cf.ffBeq = ffBeq(iv);
            [L,~,~] = sw_elo_design(P,cf);
            runIt = @(PP,ZZ,oo) sw_sim_core(PP,cf,G,ZZ,oo);
            PP = P;
        else
            cfs = cfS;
            cfs.ffMode = ffSw{iv};  cfs.ffModeBal = ffBal{iv};  cfs.ffBeq = ffBeq(iv);
            [Ls,~,~] = sw_elo_design(Ps,cfs);
            runIt = @(PP,ZZ,oo) st_sim_core(PP,cfs,G,ZZ,oo);
            PP = Ps;  PP.Fs = Vs.FsNom;
            if ip == 2, PP.slip = 'kinetic'; else, PP.slip = 'stribeck'; end
            cf = cfs;  L = Ls;
        end
        opt = struct('Tmax',cf.TswMax+cf.Tend,'elo',true,'L',L,'trigger',true, ...
                     'kick',true,'ff',cf.ffMode,'recCols',1:NIC);
        R = runIt(PP,Z0,opt);
        optG = opt;  optG.recCols = 3;
        Rg = runIt(PP,Zg,optG);

        m = R.trig;
        S(end+1) = struct('plant',plantName{ip},'ff',ffn{iv}, ...
            'nTrig',sum(m),'nOk',sum(R.ok),'tMed',median(R.tTrig(m)), ...
            'tMin',min(R.tTrig(m)),'tMax',max(R.tTrig(m)), ...
            'maxDE',max(R.ratTrig(m)),'maxDEtrue',max(R.ratTrigT(m)), ...
            'maxPh',max(R.phTrig(m)),'maxXtrig',max(abs(R.xTrig(m))), ...
            'maxVtrig',max(abs(R.vTrig(m))),'maxXsw',max(R.maxXsw), ...
            'rmsU',mean(R.rmsU),'gridOk',sum(Rg.ok),'gridMaxX',max(Rg.maxXsw), ...
            'ffFire',R.ffFire,'ffPulseT',R.ffPulseT, ...
            'tTrig',R.tTrig,'ratTrig',R.ratTrig,'ratTrigT',R.ratTrigT, ...
            'phTrig',R.phTrig,'xTrig',R.xTrig,'vTrig',R.vTrig, ...
            'okEach',R.ok,'gridOkEach',Rg.ok); %#ok<SAGROW>

        fprintf(' %-10s %-22s %4d/%d %4d/%d %7.2f %7.1f %7.3f %4d/%d %5d\n', ...
            plantName{ip}, ffLab{iv}, sum(m), NIC, sum(R.ok), NIC, ...
            S(end).tMed, 1e3*S(end).maxXsw, 100*S(end).maxDE, S(end).gridOk, NG, ...
            round(S(end).ffFire));
    end
end

%% Gambar per plant: satu kasus, empat varian
cA = [0.85 0.35 0.10; 0.15 0.45 0.75; 0.10 0.55 0.25; 0.55 0.25 0.65];
ls = {'--','-','-.',':'};
for ip = 1:3
    HH = {};
    for iv = 1:NV
        if ip == 1
            cf = cfg;
            cf.ffMode = ffSw{iv};  cf.ffModeBal = ffBal{iv};  cf.ffBeq = ffBeq(iv);
            [L,~,~] = sw_elo_design(P,cf);
            PP = P;
            opt = struct('Tmax',cf.TswMax+cf.Tend,'elo',true,'L',L,'trigger',true, ...
                         'kick',true,'ff',cf.ffMode,'recCols',1);
            R = sw_sim_core(PP,cf,G,Z3,opt);
        else
            cfs = cfS;
            cfs.ffMode = ffSw{iv};  cfs.ffModeBal = ffBal{iv};  cfs.ffBeq = ffBeq(iv);
            [Ls,~,~] = sw_elo_design(Ps,cfs);
            PP = Ps;  PP.Fs = Vs.FsNom;
            if ip == 2, PP.slip = 'kinetic'; else, PP.slip = 'stribeck'; end
            opt = struct('Tmax',cfs.TswMax+cfs.Tend,'elo',true,'L',Ls,'trigger',true, ...
                         'kick',true,'ff',cfs.ffMode,'recCols',1);
            R = st_sim_core(PP,cfs,G,Z3,opt);
        end
        HH{iv} = R; %#ok<SAGROW>
    end

    f = figure('Visible','off','Position',[60 60 900 760],'Color','w');
    fsL = 9; lw = 1.3;
    subplot(4,1,1); hold on; grid on;
    hleg = gobjects(1,NV);
    for iv = 1:NV
        Hh = HH{iv}.H;  n = numel(Hh.t);
        hleg(iv) = plot(Hh.t, squeeze(sw_wrap(Hh.Z(2,1,1:n)))*180/pi, 'LineWidth',lw, ...
            'Color',cA(iv,:),'LineStyle',ls{iv});
        kT = HH{iv}.kTrig(1);
        if isfinite(kT)
            plot(Hh.t(kT), sw_wrap(Hh.Z(2,1,kT))*180/pi,'p','MarkerSize',11, ...
                'MarkerFaceColor',cA(iv,:),'MarkerEdgeColor','k','HandleVisibility','off');
        end
    end
    yline(30,'k--'); yline(-30,'k--');
    ylabel('\phi [deg]'); title('Sudut dari tegak','FontSize',fsL);
    legend(hleg, ffLab, 'Location','northeast','FontSize',7);
    xlim([0 14]);
    subplot(4,1,2); hold on; grid on;
    for iv = 1:NV
        Hh = HH{iv}.H;  n = numel(Hh.t);
        plot(Hh.t, 100*squeeze(Hh.Ep(1,1:n)).'/P.Estar, 'LineWidth',lw, ...
            'Color',cA(iv,:),'LineStyle',ls{iv});
    end
    yline(99,'k:'); yline(101,'k:');
    ylabel('E_p/E^* [%]'); title('Energi pendulum','FontSize',fsL);
    xlim([0 14]);
    subplot(4,1,3); hold on; grid on;
    for iv = 1:NV
        Hh = HH{iv}.H;  n = numel(Hh.t);
        plot(Hh.t, 1e3*squeeze(Hh.Z(1,1,1:n)).', 'LineWidth',lw, ...
            'Color',cA(iv,:),'LineStyle',ls{iv});
    end
    yline(1e3*cfg.xLim,'r--','LineWidth',1.1);
    yline(-1e3*cfg.xLim,'r--','LineWidth',1.1);
    ylabel('x [mm]'); title('Posisi cart','FontSize',fsL);
    xlim([0 14]);
    subplot(4,1,4); hold on; grid on;
    for iv = 1:NV
        Hh = HH{iv}.H;  n = numel(Hh.t);
        plot(Hh.t, squeeze(Hh.U(1,1:n)).', 'LineWidth',0.9, ...
            'Color',cA(iv,:),'LineStyle',ls{iv});
    end
    yline(1,'k--'); yline(-1,'k--');
    xlabel('t [s]'); ylabel('u [duty]'); title('Duty total','FontSize',fsL);
    xlim([0 14]);
    print(f,'-dpng','-r150',fullfile(figDir,sprintf('fig_dinamis_%s.png',plantName{ip})));
    close(f);
end

%% Gambar ringkas
lab = cell(1,3*NV);  okN = zeros(1,3*NV);  okG = zeros(1,3*NV);  q = 0;
for ip = 1:3
    for iv = 1:NV
        q = q + 1;
        i = find(strcmp({S.plant},plantName{ip}) & strcmp({S.ff},ffn{iv}));
        okN(q) = S(i).nOk;  okG(q) = S(i).gridOk;
        lab{q} = sprintf('%s — %s', plantName{ip}, ffn{iv});
    end
end
f = figure('Visible','off','Position',[60 60 900 460],'Color','w');
subplot(1,2,1);
barh(1:q, okN, 'FaceColor',[0.35 0.55 0.75]); grid on;
set(gca,'YTick',1:q,'YTickLabel',lab,'YDir','reverse','FontSize',7);
xlim([0 NIC]); xlabel(sprintf('lolos dari %d titik desain',NIC));
title('Sembilan titik desain','FontSize',9);
subplot(1,2,2);
barh(1:q, okG, 'FaceColor',[0.85 0.55 0.20]); grid on;
set(gca,'YTick',1:q,'YTickLabel',lab,'YDir','reverse','FontSize',7);
xlim([0 NG]); xlabel(sprintf('lolos dari %d titik kisi',NG));
title('Kisi 75 titik','FontSize',9);
print(f,'-dpng','-r150',fullfile(figDir,'fig_dinamis_ringkas.png')); close(f);

%% Simpan
save(fullfile(outDir,'banding_dinamis.mat'),'S','NIC','NG');
J = struct();
J.plant = {S.plant};  J.ff = {S.ff};
J.nTrig = [S.nTrig];  J.nOk = [S.nOk];
J.tMed = [S.tMed];    J.tMin = [S.tMin];   J.tMax = [S.tMax];
J.maxDE = [S.maxDE];  J.maxDEtrue = [S.maxDEtrue];  J.maxPh = [S.maxPh];
J.maxXtrig = [S.maxXtrig];  J.maxVtrig = [S.maxVtrig];
J.maxXsw = [S.maxXsw];  J.rmsU = [S.rmsU];
J.gridOk = [S.gridOk];  J.gridMaxX = [S.gridMaxX];
J.ffFire = [S.ffFire];  J.ffPulseT = [S.ffPulseT];
J.NIC = NIC;  J.NG = NG;
J.tt = [S.tTrig];  J.dE = [S.ratTrig];  J.dEtrue = [S.ratTrigT];
J.ph = [S.phTrig];  J.xx = [S.xTrig];  J.vv = [S.vTrig];
J.okEach = [S.okEach];  J.gridOkEach = [S.gridOkEach];
J.setelan = dyn;
fid = fopen(fullfile(outDir,'angka_banding_dinamis.json'),'w');
fprintf(fid,'%s',jsonencode(J)); fclose(fid);

fprintf('\nBerkas: %s\n', outDir);
diary off;

%% ---------------------------------------------------------------------
function c = set_dyn(c,dyn)
f = fieldnames(dyn);
for i = 1:numel(f)
    c.(f{i}) = dyn.(f{i});
end
end
