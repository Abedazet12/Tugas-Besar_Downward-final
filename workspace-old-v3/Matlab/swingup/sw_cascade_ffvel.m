%% SW_CASCADE_FFVEL
% Kaskade swing-up -> handover -> LQR dengan feedforward fase swing-up
% berbasis KECEPATAN (varian), sebagai pembanding jalur sw_cascade.m yang
% memakai feedforward berbasis tanda sinyal kendali.
%
% EL4031 Sistem Kendali Multivariabel - Tugas Besar Kit 2
%
% Gain dimuat dari hasil/desain_ffvel.mat (dirancang sw_design_ffvel.m).
% Setelan lain identik dengan sw_cascade.m: ELO, pengukuran terkuantisasi,
% duty kontinu 2 ms, trigger bagian 6 dengan kotak cart terukur, dan
% feedforward fase balance berbasis kecepatan.
%
% Keluaran: hasil/cascade_ffvel.mat, hasil/ringkasan_cascade_ffvel.txt,
%   hasil/angka_cascade_ffvel.json, hasil/fig/fig_ffvel.png,
%   hasil/fig/fig_banding_ff.png
%
% Jalankan dari folder Matlab/swingup:  matlab -batch "sw_cascade_ffvel"

clear; close all; clc;
here = fileparts(mfilename('fullpath'));
if isempty(here), here = pwd; end
outDir = fullfile(here,'hasil');
figDir = fullfile(outDir,'fig');

diaryFile = fullfile(outDir,'ringkasan_cascade_ffvel.txt');
if exist(diaryFile,'file'), delete(diaryFile); end
diary(diaryFile); diary on;

[P,cfg,G] = sw_params();
fD = fullfile(outDir,'desain_swingup.mat');
if exist(fD,'file')
    Sd = load(fD); G = Sd.D.G;
    fprintf('Gain desain swing-up dimuat dari %s (hukum sama, FF = vel)\\n', fD);
else
    error('Jalankan sw_design dulu.');
end
[L,C,einfo] = sw_elo_design(P,cfg);
cfg.ffMode = 'vel';
cfg.ffModeBal = 'vel';

fprintf('=================================================================\n');
fprintf(' KASKADE - FEEDFORWARD SWING-UP BERBASIS KECEPATAN\n');
fprintf('=================================================================\n');
fprintf(' Waktu : %s\n', char(datetime('now','Format','yyyy-MM-dd HH:mm:ss')));
fprintf(' Gain  : ke = %.2f, ki = %.3f, aPump = %.2f, xRefMax = %.3f, kp = %.0f, kd = %.2f\n', ...
    G.ke, G.ki, G.aPump, G.xRefMax, G.kp, G.kd);
fprintf(' u_ff  : (Fk/ku)*tanh(xdot/vs) + (beq/ku)*xdot   [persamaan (15)]\n');
fprintf('=================================================================\n');

th0 = [-10 -5 0 5 10]*pi/180;
Z0  = [zeros(1,5); th0 - pi; zeros(1,5); zeros(1,5)];
Z0  = [Z0, [0; -pi+0.02; 0; 0.30], [0; -pi-0.02; 0; -0.30], ...
           [ 0.030; -pi; 0; 0], [-0.030; -pi; 0; 0]];
NIC = size(Z0,2);

opt = struct('Tmax',cfg.TswMax+cfg.Tend,'elo',true,'L',L,'trigger',true, ...
             'kick',true,'ff','vel','recCols',3);
RE = sw_sim_core(P,cfg,G,Z0,opt);

fprintf('\n[1] HASIL PER KONDISI AWAL\n');
fprintf('  %3s %6s %7s %7s %6s %7s %7s %6s %4s\n', ...
    '#','tTrig','dEest%','dEtrue%','phi','x[mm]','xdot','u','ok');
for i = 1:NIC
    if RE.trig(i)
        fprintf('  %3d %6.2f %7.3f %7.3f %6.1f %7.1f %7.3f %6.2f %4d\n', i, RE.tTrig(i), ...
            100*RE.ratTrig(i), 100*RE.ratTrigT(i), RE.phTrig(i)*180/pi, ...
            1e3*RE.xTrig(i), RE.vTrig(i), RE.uTrig(i), RE.ok(i));
    else
        fprintf('  %3d      -       -       -      -       -       -      -    0\n', i);
    end
end
m = RE.trig;
fprintf('  Trigger %d/%d (%.0f%%), tertangkap tabel 2 %d/%d (%.0f%%)\n', ...
    sum(m), NIC, 100*mean(m), sum(RE.ok), NIC, 100*mean(RE.ok));
fprintf('  |dE|/E* maks %.3f%%, median %.3f%% (estimasi)\n', ...
    100*max(RE.ratTrig(m)), 100*median(RE.ratTrig(m)));
fprintf('  |phi| maks %.1f deg, median %.1f deg\n', ...
    max(RE.phTrig(m))*180/pi, median(RE.phTrig(m))*180/pi);
fprintf('  |x| maks %.1f mm; |xdot| maks %.3f m/s\n', ...
    1e3*max(abs(RE.xTrig(m))), max(abs(RE.vTrig(m))));
fprintf('  Tiga syarat 6.1 %.0f%%; kotak tabel 14 %.0f%%\n', ...
    100*mean(~isnan(RE.tBox3)), 100*mean(~isnan(RE.tBoxAll)));
fprintf('  |u| maks %.2f; rms duty fase swing %.3f\n', max(RE.maxU), mean(RE.rmsU));

%% 2. Pembanding varian tanda sinyal kendali
fprintf('\n[2] PEMBANDING: VARIAN TANDA SINYAL KENDALI\n');
J1 = struct('ok',NaN,'trig',NaN,'tMed',NaN,'maxX',NaN,'maxVx',NaN, ...
            'ratMax',NaN,'phMed',NaN,'rmsU',NaN,'maxU',NaN,'tTrig',nan(1,NIC));
fC = fullfile(outDir,'cascade.mat');
if exist(fC,'file')
    S1 = load(fC);
    J1.ok = S1.R.fracOk;  J1.trig = S1.R.fracTrig;
    J1.maxU = max(S1.R.ELO.maxU);  J1.rmsU = mean(S1.R.ELO.rmsU);
    mm = S1.R.ELO.trig;
    J1.tMed  = median(S1.R.ELO.tTrig(mm));
    J1.maxX  = max(abs(S1.R.ELO.xTrig(mm)));
    J1.maxVx = max(abs(S1.R.ELO.vTrig(mm)));
    J1.ratMax = max(S1.R.ELO.ratTrig(mm));
    J1.phMed  = median(S1.R.ELO.phTrig(mm));
    J1.tTrig  = S1.R.ELO.tTrig;
    fprintf('  tanda sinyal: trigger %.0f%%, tertangkap %.0f%%, |dE| maks %.3f%%, ', ...
        100*J1.trig, 100*J1.ok, 100*J1.ratMax);
    fprintf('|phi| median %.1f deg, t_h %.2f s\n', J1.phMed*180/pi, J1.tMed);
    fprintf('  kecepatan   : trigger %.0f%%, tertangkap %.0f%%, |dE| maks %.3f%%, ', ...
        100*mean(m), 100*mean(RE.ok), 100*max(RE.ratTrig(m)));
    fprintf('|phi| median %.1f deg, t_h %.2f s\n', median(RE.phTrig(m))*180/pi, ...
        median(RE.tTrig(m)));
else
    fprintf('  cascade.mat tidak ada; pembanding dilewati.\n');
end

%% 3. Gambar: kasus nominal varian kecepatan
H = RE.H;  nH = numel(H.t);
t = reshape(H.t,1,[]);  kT = RE.kTrig(3);  if ~isfinite(kT), kT = 1; end
phw = reshape(sw_wrap(H.Z(2,1,1:nH)),1,[]);
epr = reshape(H.Ep(1,1:nH),1,[])/P.Estar;
xx  = reshape(H.Z(1,1,1:nH),1,[]);
uu  = reshape(H.U(1,1:nH),1,[]);
c1 = [0.15 0.45 0.75]; c2 = [0.85 0.35 0.10]; c3 = [0.40 0.60 0.35];
fsL = 9; lw = 1.2;

f = figure('Visible','off','Position',[60 60 900 700],'Color','w');
subplot(4,1,1); hold on; grid on;
plot(t,phw*180/pi,'LineWidth',lw,'Color',c1);
yline(30,'r--'); yline(-30,'r--'); yline(0,'k:');
plot(t(kT),phw(kT)*180/pi,'rp','MarkerSize',13,'MarkerFaceColor','r');
ylabel('\phi [deg]'); title('Varian kecepatan: sudut dari tegak','FontSize',fsL);
subplot(4,1,2); hold on; grid on;
plot(t,100*epr,'LineWidth',lw,'Color',c2);
yline(99,'k--'); yline(101,'k--'); yline(100,'k:');
plot(t(kT),100*epr(kT),'rp','MarkerSize',13,'MarkerFaceColor','r');
ylabel('E_p/E^* [%]'); title('Energi pendulum','FontSize',fsL);
subplot(4,1,3); hold on; grid on;
plot(t,1e3*xx,'LineWidth',lw,'Color',c3);
yline(30,'r--'); yline(-30,'r--');
ylabel('x [mm]'); title('Posisi cart','FontSize',fsL);
subplot(4,1,4); hold on; grid on;
plot(t,uu,'LineWidth',0.8,'Color',[0.3 0.3 0.3]);
yline(1,'k--'); yline(-1,'k--'); yline(G.uSwMax,'b:'); yline(-G.uSwMax,'b:');
xlabel('t [s]'); ylabel('u [duty]');
title(sprintf('Duty; handover t = %.2f s', RE.tTrig(3)),'FontSize',fsL);
print(f,'-dpng','-r150',fullfile(figDir,'fig_ffvel.png')); close(f);

%% 4. Gambar: pembanding kedua varian pada kasus yang sama
if exist(fC,'file')
    S1 = load(fC);
    H1 = S1.R.ELO.H;  n1 = numel(H1.t);  t1 = reshape(H1.t,1,[]);
    ph1 = reshape(sw_wrap(H1.Z(2,1,1:n1)),1,[]);
    ep1 = reshape(H1.Ep(1,1:n1),1,[])/P.Estar;
    u1  = reshape(H1.U(1,1:n1),1,[]);
    f = figure('Visible','off','Position',[60 60 900 560],'Color','w');
    subplot(3,1,1); hold on; grid on;
    plot(t1,ph1*180/pi,'LineWidth',1.1,'Color',c1);
    plot(t,phw*180/pi,'LineWidth',1.1,'Color',c2);
    yline(30,'r--'); yline(-30,'r--');
    ylabel('\phi [deg]'); title('Sudut dari tegak: tanda sinyal (biru) vs kecepatan (oranye)','FontSize',fsL);
    legend({'tanda sinyal kendali','kecepatan'},'Location','southeast','FontSize',7);
    subplot(3,1,2); hold on; grid on;
    plot(t1,100*ep1,'LineWidth',1.1,'Color',c1);
    plot(t,100*epr,'LineWidth',1.1,'Color',c2);
    yline(99,'k--'); yline(101,'k--');
    ylabel('E_p/E^* [%]'); title('Energi pendulum','FontSize',fsL);
    subplot(3,1,3); hold on; grid on;
    plot(t1,u1,'LineWidth',0.8,'Color',c1);
    plot(t,uu,'LineWidth',0.8,'Color',c2);
    yline(1,'k--'); yline(-1,'k--');
    xlabel('t [s]'); ylabel('u [duty]'); title('Duty','FontSize',fsL);
    print(f,'-dpng','-r150',fullfile(figDir,'fig_banding_ff.png')); close(f);
end

%% 5. Simpan
R = struct();
R.tanggal = char(datetime('now','Format','yyyy-MM-dd HH:mm:ss'));
R.P = P; R.cfg = cfg; R.G = G; R.L = L; R.Z0 = Z0; R.NIC = NIC;
R.ELO = RE; R.ffMode = 'vel';
R.fracTrig = mean(RE.trig); R.fracOk = mean(RE.ok);
R.tMed = median(RE.tTrig(m)); R.maxX = max(abs(RE.xTrig(m)));
R.maxVx = max(abs(RE.vTrig(m))); R.ratMax = max(RE.ratTrig(m));
R.phMed = median(RE.phTrig(m)); R.rmsU = mean(RE.rmsU); R.maxU = max(RE.maxU);
R.fracBox3 = mean(~isnan(RE.tBox3)); R.fracBox14 = mean(~isnan(RE.tBoxAll));
save(fullfile(outDir,'cascade_ffvel.mat'),'R');

J = struct();
J.ke = G.ke; J.ki = G.ki; J.aPump = G.aPump; J.xRefMax = G.xRefMax; J.kp = G.kp; J.kd = G.kd;
J.ffMode = 'vel'; J.NIC = NIC;
J.nTrig = sum(RE.trig); J.nOk = sum(RE.ok);
J.fracTrig = mean(RE.trig); J.fracOk = mean(RE.ok);
J.fracBox3 = mean(~isnan(RE.tBox3)); J.fracBox14 = mean(~isnan(RE.tBoxAll));
J.tTrig = RE.tTrig; J.ratTrig = RE.ratTrig; J.ratTrigT = RE.ratTrigT;
J.phTrig = RE.phTrig; J.xTrig = RE.xTrig; J.vTrig = RE.vTrig; J.uTrig = RE.uTrig;
J.maxU = max(RE.maxU); J.rmsU = mean(RE.rmsU);
J.tMed = R.tMed; J.maxX = R.maxX; J.maxVx = R.maxVx; J.ratMax = R.ratMax;
J.phMed = R.phMed; J.okEach = RE.ok; J.trigEach = RE.trig;
J.signOk = J1.ok; J.signTrig = J1.trig; J.signTMed = J1.tMed;
J.signMaxX = J1.maxX; J.signMaxVx = J1.maxVx; J.signRatMax = J1.ratMax;
J.signPhMed = J1.phMed; J.signRmsU = J1.rmsU; J.signMaxU = J1.maxU;
fid = fopen(fullfile(outDir,'angka_cascade_ffvel.json'),'w');
fprintf(fid,'%s',jsonencode(J)); fclose(fid);

fprintf('\nBerkas: %s\n', outDir);
diary off;




