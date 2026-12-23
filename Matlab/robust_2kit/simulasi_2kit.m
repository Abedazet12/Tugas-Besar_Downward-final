%SIMULASI_2KIT Simulasi kaskade swing-up -> handover -> LQR pada kedua kit.
%
%   Kontroler yang disimulasikan adalah yang diserahkan: gain_2kit (satu set
%   gain untuk kedua kit) + kontroler_2kit (salinan hukum firmware) +
%   parameter nominal hasil fit (parameter_plant_2kit). Plant yang
%   dimajukan adalah plant hasil fit kit2 dan kit3 (M1 halus).
%
%   Kondisi awal: 9 titik desain (sudut -10..+10 derajat dari menggantung,
%   dua titik dengan kecepatan 0,3 rad/s, dua titik cart +-30 mm).
%
%   Metrik mengikuti definisi Matlab/bandingkan_plant/metrik.m supaya dapat
%   dibandingkan dengan log percobaan.
%
%   Keluaran: hasil/simulasi_2kit.mat, .txt, .json, fig/*.png
%   Jalankan:  simulasi_2kit   (setelah desain_lqr_2kit dan desain_swingup_2kit)

clear; close all; clc;

here = fileparts(mfilename('fullpath'));
if isempty(here), here = pwd; end
addpath(here);
outDir = fullfile(here,'hasil');
figDir = fullfile(outDir,'fig');
if ~exist(outDir,'dir'), mkdir(outDir); end
if ~exist(figDir,'dir'), mkdir(figDir); end

[V, Pn] = parameter_plant_2kit('stik',false);
H = syarat_2kit();
[G, K] = gain_2kit();
Ts = 2e-3; nsub = 2;
Tmax = 22;                 % kit3 handover paling lambat ~10 s + 12 s balance

th0 = [-10 -5 0 5 10]*pi/180;
Z0  = [zeros(1,5); th0-pi; zeros(1,5); zeros(1,5)];
Z0  = [Z0, [0;-pi+0.02;0;0.30], [0;-pi-0.02;0;-0.30], ...
           [0.030;-pi;0;0], [-0.030;-pi;0;0]];
nIC = size(Z0,2);

opt = struct('Tmax',Tmax,'Ts',Ts,'nsub',nsub,'est',0);

R2 = []; R3 = []; T2 = []; T3 = [];
for k = 1:2
    if k == 1, P = V(1).P; else, P = V(2).P; end
    [R,T] = jalankan_kaskade_2kit(P,Pn,G,H,K,Z0,opt);
    if k == 1, R2 = R; T2 = T; else, R3 = R; T3 = T; end
end

% --------------------------------------------------------------- ringkasan
s2 = rekap(R2); s3 = rekap(R3);

% riak duty fase balance (sifat hukum feedforward gesek tanh(v/vs)):
% saturasi sesaat dan laju ganti tanda
u3 = []; xb3 = [];
for j = 1:nIC
    i3 = find(T3(j).mode == 3, 1);
    if ~isempty(i3)
        u3  = [u3,  T3(j).u(i3:end)];  %#ok<AGROW>
        xb3 = [xb3, T3(j).x(i3:end)];  %#ok<AGROW>
    end
end
riak3 = struct('sat',mean(abs(u3) >= 0.999), ...
               'ganti',mean(abs(diff(sign(u3))) > 0)/Ts, 'x',rms(xb3));
riak2 = struct('sat',NaN,'ganti',NaN);

fid = fopen(fullfile(outDir,'simulasi_2kit.txt'),'w');
pr = @(varargin) fprintf(fid,varargin{:});
pr('=================================================================\n');
pr(' SIMULASI KASKADE SATU KONTROLER PADA KIT 2 DAN KIT 3 (PLANT FIT)\n');
pr('=================================================================\n');
pr(' Waktu     : %s\n', char(datetime('now','Format','yyyy-MM-dd HH:mm:ss')));
pr(' Kontroler : gain_2kit (satu set gain), kontroler_2kit, Pnom nominal fit\n');
pr(' Plant     : kit2 dan kit3 parameter_plant_2kit (M1 halus, stik mati)\n');
pr(' Simulasi  : Ts %.0f ms, nsub %d, pengukuran terkuantisasi, EST 0\n', Ts*1e3, nsub);
pr('             horizon %.0f s, batas |x| %.3f m, |phi| jatuh %.2f rad\n', ...
   Tmax, H.xLim, H.phiFall);
pr('=================================================================\n\n');

pr('[1] HASIL PER KONDISI AWAL\n');
pr('  #   kit2: tHand  maxX  phiMin  ok | kit3: tHand  maxX  osc  settle  maxPhi ok\n');
pr('            [s]   [mm]  [deg]      |        [s]   [mm] [mm]   [s]    [rad]\n');
for j = 1:nIC
    pr('  %2d  %12.2f %5.0f %6.1f %3d | %10.2f %5.0f %5.1f %6.2f %7.3f %2d\n', ...
        j, R2(j).tHand, 1e3*R2(j).maxX, 180/pi*R2(j).phiMin, R2(j).ok, ...
        R3(j).tHand, 1e3*R3(j).maxX, 1e3*R3(j).oscAmp, R3(j).tSettle, ...
        R3(j).maxPhiBal, R3(j).ok);
end

pr('\n[2] RINGKASAN PER KIT (median kecuali dinyatakan lain)\n');
pr('  besaran                    kit2        kit3\n');
pr('  handover                  %2d/%d       %2d/%d\n', s2.nHand, nIC, s3.nHand, nIC);
pr('  balance berhasil (ok)     %2d/%d       %2d/%d\n', s2.nOk, nIC, s3.nOk, nIC);
pr('  waktu handover            %6.2f s    %6.2f s\n', s2.tMed, s3.tMed);
pr('  ekskursi cart maksimum    %6.0f mm   %6.0f mm\n', 1e3*s2.maxX, 1e3*s3.maxX);
pr('  amplitudo osilasi handover %5.1f mm   %5.1f mm\n', 1e3*s2.osc, 1e3*s3.osc);
pr('  waktu settle              %6.2f s    %6.2f s\n', s2.settle, s3.settle);
pr('  |phi| maks fase balance   %6.3f rad  %6.3f rad\n', s2.maxPhi, s3.maxPhi);
pr('  RMS duty fase balance     %6.2f      %6.2f\n', s2.uRms, s3.uRms);
pr('  energi sebenarnya maks    %6.2f E*   %6.2f E*\n', s2.Etrue, s3.Etrue);
pr('  sudut terdekat ke tegak   %6.1f deg  %6.1f deg\n', 180/pi*s2.phiMin, 180/pi*s3.phiMin);
pr('  saturasi duty balance     %6s      %5.0f %%\n', '-', 100*riak3.sat);
pr('  ganti tanda duty /detik   %6s      %5.0f\n', '-', riak3.ganti);
pr('\n  Riak duty fase balance berasal dari feedforward gesek tanh(v/vs) yang\n');
pr('  bersifat tanda pada vs %.4f m/s dengan Fk/ku = %.3f (versi awal 0,394).\n', ...
   Pn.vs, Pn.Fk/Pn.ku);
pr('  Amplitudo riak ~Fk/ku ada DI DALAM kerucut gesek, jadi cart tidak ikut\n');
pr('  bergerak (x rms %.1f mm); tetapi beban duty bolak-balik perlu dinilai di\n', ...
   1e3*riak3.x);
pr('  perangkat (pemanasan/penguatan motor).\n');

pr('\n[3] PEMBANDING DENGAN LOG PERCOBAAN (kontroler versi awal, firmware)\n');
pr('  Acuan (bandingkan_plant/hasil, 8 log per kit):\n');
pr('    kit2 tHand 4,55 s, max|x| 80,9 mm, osilasi 19,5 mm, settle 15,4 s, 8/8\n');
pr('    kit3 tHand 5,15 s, max|x| 77,9 mm, osilasi 28,2 mm, settle 16,2 s, 7/8\n');
pr('  Simulasi ini (parameter fit, satu gain):\n');
pr('    kit2 handover %d/%d, kit3 handover %d/%d.\n', s2.nHand, nIC, s3.nHand, nIC);
pr('  Selisih ini dibahas di hasil/desain_swingup_2kit.txt bagian [4]:\n');
pr('  pada parameter fit, otoritas kit2 tidak cukup untuk melewati E*.\n');
fclose(fid);

save(fullfile(outDir,'simulasi_2kit.mat'),'Pn','V','G','K','H','Z0','R2','R3','s2','s3', ...
     'T2','T3','Tmax');

J = struct('G',G,'K',K,'Z0',Z0,'rekap_kit2',s2,'rekap_kit3',s3);
fidj = fopen(fullfile(outDir,'simulasi_2kit.json'),'w');
fprintf(fidj,'%s',jsonencode(J,'PrettyPrint',true));
fclose(fidj);

% ------------------------------------------------------------------ gambar
% (1) kaskade kit3 dari keadaan menggantung (kondisi awal 3)
j = 3;
f = figure('Visible','off','Position',[100 100 900 700]);
subplot(4,1,1);
plot(T3(j).t, 180/pi*T3(j).phi,'b'); hold on;
yline(30,'k:'); yline(-30,'k:');
ylabel('\phi [deg]'); grid on; title('Kaskade kit3: dari menggantung (kontroler sama)');
subplot(4,1,2);
plot(T3(j).t, 1e3*T3(j).x,'b'); yline(100,'r:'); yline(-100,'r:');
ylabel('x [mm]'); grid on;
subplot(4,1,3);
plot(T3(j).t, T3(j).u,'b'); yline(1,'k:'); yline(-1,'k:');
ylabel('u [duty]'); grid on;
subplot(4,1,4);
plot(T3(j).t, T3(j).Etrue/Pn.E_upright,'b'); hold on; yline(1,'k:');
ylabel('E / E*'); xlabel('t [s]'); grid on;
print(f,'-dpng','-r120',fullfile(figDir,'fig_kaskade_kit3.png')); close(f);

% (2) kit2: mengapa tidak handover
f = figure('Visible','off','Position',[100 100 900 700]);
subplot(4,1,1);
plot(T2(j).t, 180/pi*T2(j).phi,'r'); hold on;
yline(30,'k:'); yline(-30,'k:');
ylabel('\phi [deg]'); grid on; title('Kit2: energi berhenti di bawah E* (tidak handover)');
subplot(4,1,2);
plot(T2(j).t, 1e3*T2(j).x,'r'); yline(100,'r:'); yline(-100,'r:');
ylabel('x [mm]'); grid on;
subplot(4,1,3);
plot(T2(j).t, T2(j).u,'r'); yline(1,'k:'); yline(-1,'k:');
ylabel('u [duty]'); grid on;
subplot(4,1,4);
plot(T2(j).t, T2(j).Etrue/Pn.E_upright,'r'); hold on;
plot(T3(j).t, T3(j).Etrue/Pn.E_upright,'b'); yline(1,'k:');
ylabel('E / E*'); xlabel('t [s]'); grid on; legend('kit2','kit3','E*','Location','southeast');
print(f,'-dpng','-r120',fullfile(figDir,'fig_kaskade_kit2.png')); close(f);

% (3) metrik per kondisi awal
f = figure('Visible','off','Position',[100 100 900 380]);
subplot(1,2,1);
bar([ [R3.tHand]' , [R3.oscAmp]'*1e3 ]); grid on;
xlabel('kondisi awal'); legend('t_{hand} [s]','osilasi [mm]','Location','best');
title('Kit3: waktu handover dan osilasi');
subplot(1,2,2);
bar([ [R3.tSettle]' , [R3.maxPhiBal]'*1e3 ]); grid on;
xlabel('kondisi awal'); legend('settle [s]','max|\phi| balance [mrad]','Location','best');
title('Kit3: settle dan simpangan sudut');
print(f,'-dpng','-r120',fullfile(figDir,'fig_metrik_kit3.png')); close(f);

fprintf('simulasi_2kit: selesai.\n');
fprintf('  kit2: handover %d/%d (phiMin %.1f deg), kit3: handover %d/%d ok %d/%d\n', ...
    s2.nHand, nIC, 180/pi*s2.phiMin, s3.nHand, nIC, s3.nOk, nIC);
fprintf('  kit3 tHand median %.2f s, osilasi %.1f mm, settle %.2f s\n', ...
    s3.tMed, 1e3*s3.osc, s3.settle);
fprintf('  berkas: %s\n', outDir);

% =========================================================================
function s = rekap(R)
%REKAP Ringkasan satu kit dari struct metrik per kondisi awal.
s = struct('nHand',sum(~isnan([R.tHand])), 'nOk',sum([R.ok]), ...
           'tMed',median([R.tHand],'omitnan'), 'maxX',max([R.maxX]), ...
           'osc',median([R.oscAmp],'omitnan'), ...
           'settle',median([R.tSettle],'omitnan'), ...
           'maxPhi',max([R.maxPhiBal]), 'uRms',mean([R.uRmsBal],'omitnan'), ...
           'Etrue',max([R.EfracTrue]), 'phiMin',min([R.phiMin]));
if ~isfinite(s.tMed), s.tMed = NaN; end
end
