%FIG_LAPORAN Colour figures for the report (English labels).
%   Writes four PNGs to Matlab/hasil/fig_laporan/:
%     fig_catch.png  LQR catch region in the (phi, phidot) plane
%     fig_cand.png   sweep of the 14 Bryson candidates
%     fig_lin.png    linear closed-loop response from phi0 = 5 deg
%     fig_swup.png   cascade simulation, finite difference vs ELO
%
%   Run from the Matlab folder:  fig_laporan

clear; close all; clc;

here = fileparts(mfilename('fullpath'));
if isempty(here), here = pwd; end
addpath(here);
addpath(fullfile(here,'bersama'), fullfile(here,'lqr'), ...
        fullfile(here,'swingup'), fullfile(here,'estimator'));
outDir = fullfile(here,'hasil','fig_laporan');
if ~exist(outDir,'dir'), mkdir(outDir); end

C1 = [0 0.4470 0.7410];
C2 = [0.8500 0.3250 0.0980];
C3 = [0.9290 0.6940 0.1250];
CG = [0.70 0.70 0.70];
set(groot,'defaultAxesColorOrder',[C1; C2; C3]);
set(groot,'defaultAxesFontSize',8,'defaultTextFontSize',8);
set(groot,'defaultLineLineWidth',1.0);
set(groot,'defaultAxesTickDir','in');

PHI = char(966);        % phi
PSI = char(952);        % theta

P = parameter_plant();
S = load(fullfile(here,'lqr','hasil','desain_lqr.mat'));
K = S.K; A = S.A; B = S.B; Ts = 2e-3;

% ------------------------------------------------------- 1) catch region
ph = linspace(-1, 1, 41);
wd = linspace(-6, 6, 61);
[PH, WD] = meshgrid(ph, wd);
Z0 = [zeros(1,numel(PH)); PH(:).'; zeros(1,numel(PH)); WD(:).'];
R  = catch_area(K, P, Z0);
okm = reshape(R.ok, size(PH));
areaC = R.frac * (max(ph)-min(ph)) * (max(wd)-min(wd));

f = figure('Position',[100 100 440 340],'Color','w');
ax = axes; hold(ax,'on');
scatter(PH(~okm), WD(~okm), 5, CG, 'filled');
scatter(PH(okm),  WD(okm),  8, C1, 'filled');
plot([30 30]*pi/180, [-6 6], '--', 'Color', C2, 'LineWidth', 0.9);
plot([-30 -30]*pi/180, [-6 6], '--', 'Color', C2, 'LineWidth', 0.9);
xlabel([PHI ' [rad]']);
ylabel([PHI char(775) ' [rad/s]']);
xlim([-1 1]); ylim([-4 4]); box on; grid on;
title(sprintf('catch region %.2f rad.rad/s (%.1f %%)', areaC, 100*R.frac));
exportgraphics(f, fullfile(outDir,'fig_catch.png'), 'Resolution', 320);

% ------------------------------------------------- 2) 14 Bryson candidates
f = figure('Position',[100 100 440 300],'Color','w');
ax = axes; hold(ax,'on');
for i = 1:numel(S.areaC)
    if i == S.iSel
        scatter(S.maxRe(i), S.areaC(i), 46, C2, 'filled');
    else
        scatter(S.maxRe(i), S.areaC(i), 26, C1, 'filled');
    end
end
text(S.maxRe(S.iSel)-0.15, S.areaC(S.iSel)+0.06, 'A21', 'Color', C2, ...
     'FontWeight','bold', 'HorizontalAlignment','right');
text(S.maxRe(end)-0.1, S.areaC(end)-0.1, 'PAPER', 'Color', C1, ...
     'HorizontalAlignment','right');
xlabel('dominant closed-loop pole Re [1/s]');
ylabel('catch area [rad.rad/s]');
grid on; box on; xlim([-6 0.2]); ylim([0 2.4]);
exportgraphics(f, fullfile(outDir,'fig_cand.png'), 'Resolution', 320);

% ------------------------------- 3) linear closed-loop, phi0 = 5 deg
t  = (0:Ts:3).';
z  = [0; 5*pi/180; 0; 0];
Z  = zeros(numel(t),4); U = zeros(numel(t),1);
for i = 1:numel(t)
    Z(i,:) = z.';
    u  = max(min(-K*z, 1), -1);
    U(i) = u;
    z  = z + Ts*(A*z + B*u);
end

f = figure('Position',[100 100 440 400],'Color','w');
subplot(3,1,1); plot(t, Z(:,2)*180/pi, 'Color', C1);
ylabel([PHI ' [deg]']); grid on; box on; ylim([-3 5.5]); xlim([0 3]);
subplot(3,1,2); plot(t, 1000*Z(:,1), 'Color', C1);
ylabel('x [mm]'); grid on; box on; xlim([0 3]);
subplot(3,1,3); plot(t, U, 'Color', C1);
ylabel('u [duty]'); xlabel('time [s]'); grid on; box on;
ylim([-1.1 1.1]); xlim([0 3]);
exportgraphics(f, fullfile(outDir,'fig_lin.png'), 'Resolution', 320);

% ----------------------------- 4) cascade simulation, one initial state
D  = load(fullfile(here,'swingup','hasil','simulasi_swingup.mat'));
tr = D.trace;
iF = 1; iE = 2;
tF = tr(iF).t;

f = figure('Position',[100 100 450 470],'Color','w');
subplot(4,1,1); hold on; grid on; box on;
plot(tF, tr(iF).phi*180/pi, 'Color', C1);
plot(tF, tr(iE).phi*180/pi, 'Color', C2);
ylabel([PHI ' [deg]']); ylim([-195 195]); xlim([0 14]);
legend({'finite difference','ELO'}, 'Location','southeast', 'Box','off');
subplot(4,1,2); hold on; grid on; box on;
plot(tF, 1000*tr(iF).x, 'Color', C1);
plot(tF, 1000*tr(iE).x, 'Color', C2);
plot([0 14], [100 100], '--', 'Color', CG);
plot([0 14], [-100 -100], '--', 'Color', CG);
ylabel('x [mm]'); xlim([0 14]); ylim([-110 110]);
subplot(4,1,3); hold on; grid on; box on;
plot(tF, tr(iF).u, 'Color', C1);
plot(tF, tr(iE).u, 'Color', C2);
ylabel('u [duty]'); xlim([0 14]); ylim([-1.15 1.15]);
subplot(4,1,4); hold on; grid on; box on;
m = tF >= 6 & tF <= 7;
plot(tF(m), tr(iF).u(m), 'Color', C1);
plot(tF(m), tr(iE).u(m), 'Color', C2);
ylabel('u [duty]'); xlabel('time [s]'); xlim([6 7]); ylim([-1.15 1.15]);
exportgraphics(f, fullfile(outDir,'fig_swup.png'), 'Resolution', 320);

fprintf('fig_laporan: done (%s)\n', outDir);
