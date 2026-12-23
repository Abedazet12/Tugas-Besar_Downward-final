%% SW_SAPUAN_PULSA
% Sapuan setelan pulsa breakaway (mode 'pulse') pada tiga model plant.
% Tujuannya memeriksa apakah hasil mode 'pulse' di sw_banding_dinamis.m
% bergantung tajam pada setelan yang dipilih, dan fase mana yang menolong.
%
% Keluaran:
%   hasil/angka_sapuan_pulsa.json
%   hasil/ringkasan_sapuan_pulsa.txt
%
% Jalankan dari folder Matlab/swingup:  matlab -batch "sw_sapuan_pulsa"

clear; close all; clc;
here = fileparts(mfilename('fullpath'));
if isempty(here), here = pwd; end
addpath(fullfile(here,'stiction'));
outDir = fullfile(here,'hasil');

diaryFile = fullfile(outDir,'ringkasan_sapuan_pulsa.txt');
if exist(diaryFile,'file'), delete(diaryFile); end
diary(diaryFile); diary on;

[P,cfg,G] = sw_params();
Sd = load(fullfile(outDir,'desain_swingup.mat'));
G = Sd.D.G;
[Ps,cfS,~,Vs] = st_params();

%% Setelan yang disapu
% nama, ffMode swing-up, ffMode balance, margin Fs, Tp [s], Tc [s], Udem
nama = {'base Tp25 mFs1,05', 'Tp15', 'Tp40', 'mFs1,15', 'mFs1,02', ...
        'hanya swing-up', 'hanya balance'};
swM  = {'pulse','pulse','pulse','pulse','pulse','pulse','sign'};
balM = {'pulse','pulse','pulse','pulse','pulse','vel','pulse'};
mFs  = [1.05 1.05 1.05 1.15 1.02 1.05 1.05];
Tp   = [0.025 0.015 0.040 0.025 0.025 0.025 0.025];
Tc   = [0.150 0.150 0.150 0.150 0.150 0.150 0.150];
Udem = [0.050 0.050 0.050 0.050 0.050 0.050 0.050];
NS = numel(nama);

th0 = [-10 -5 0 5 10]*pi/180;
Z0  = [zeros(1,5); th0 - pi; zeros(1,5); zeros(1,5)];
Z0  = [Z0, [0; -pi+0.02; 0; 0.30], [0; -pi-0.02; 0; -0.30], ...
           [ 0.030; -pi; 0; 0], [-0.030; -pi; 0; 0]];
NIC = size(Z0,2);
thG = [-12 -6 0 6 12]*pi/180;
xG  = [-0.040 -0.020 0 0.020 0.040];
wG  = [-0.40 0 0.40];
[TH,XX,WW] = ndgrid(thG,xG,wG);
Zg = [XX(:).'; TH(:).' - pi; zeros(numel(TH),1).'; WW(:).'];
NG = size(Zg,2);

plantName = {'nominal','stiction','stribeck'};
fprintf('=================================================================\n');
fprintf(' SAPUAN SETELAN PULSA BREAKAWAY\n');
fprintf('=================================================================\n');
fprintf(' Waktu : %s   (%d IC, kisi %d)\n\n', ...
        char(datetime('now','Format','yyyy-MM-dd HH:mm:ss')), NIC, NG);
fprintf(' %-10s %-18s %7s %7s %7s %6s %7s\n', ...
        'plant','setelan','ok','kisi','t med','pls','pulseT');

S = struct('plant',{},'set',{},'nOk',{},'gridOk',{},'tMed',{},'maxXsw',{}, ...
           'ffFire',{},'ffPulseT',{},'gridMaxX',{});
for ip = 1:3
    for is = 1:NS
        dyn = struct('ffDynKappa',0.70,'ffDynVs',0.020,'ffDynFsMargin',mFs(is), ...
                     'ffDynTpulse',Tp(is),'ffDynTcool',Tc(is), ...
                     'ffDynUdem',Udem(is),'ffDynTdet',0.060);
        if ip == 1
            cf = cfg;  cf.ffMode = swM{is};  cf.ffModeBal = balM{is};  cf.ffBeq = 1;
            cf = set_dyn(cf,dyn);
            [L,~,~] = sw_elo_design(P,cf);
            runIt = @(PP,ZZ,oo) sw_sim_core(PP,cf,G,ZZ,oo);
            PP = P;
        else
            cfs = cfS;  cfs.ffMode = swM{is};  cfs.ffModeBal = balM{is};  cfs.ffBeq = 1;
            cfs = set_dyn(cfs,dyn);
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
        S(end+1) = struct('plant',plantName{ip},'set',nama{is}, ...
            'nOk',sum(R.ok),'gridOk',sum(Rg.ok),'tMed',median(R.tTrig(m)), ...
            'maxXsw',max(R.maxXsw),'ffFire',R.ffFire,'ffPulseT',R.ffPulseT, ...
            'gridMaxX',max(Rg.maxXsw)); %#ok<SAGROW>
        fprintf(' %-10s %-18s %3d/%d %3d/%d %7.2f %6d %7.2f\n', ...
            plantName{ip}, nama{is}, S(end).nOk, NIC, S(end).gridOk, NG, ...
            S(end).tMed, round(S(end).ffFire), S(end).ffPulseT);
    end
end

save(fullfile(outDir,'sapuan_pulsa.mat'),'S','NIC','NG');
J = struct();
J.plant = {S.plant};  J.set = {S.set};
J.nOk = [S.nOk];  J.gridOk = [S.gridOk];  J.tMed = [S.tMed];
J.maxXsw = [S.maxXsw];  J.ffFire = [S.ffFire];  J.ffPulseT = [S.ffPulseT];
J.gridMaxX = [S.gridMaxX];  J.NIC = NIC;  J.NG = NG;
fid = fopen(fullfile(outDir,'angka_sapuan_pulsa.json'),'w');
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
