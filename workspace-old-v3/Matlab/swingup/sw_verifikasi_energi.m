%% SW_VERIFIKASI_ENERGI
% Verifikasi persamaan energi dan hukum kendali swing-up pada model Kit 2
% dengan konvensi theta = 0 di posisi MENGGANTUNG (downward).
%
% EL4031 Sistem Kendali Multivariabel - Tugas Besar Kit 2
%
% Yang diperiksa:
%   E1  definisi energi persamaan (6)-(8) dan kesetaraannya dengan bentuk
%       energi potensial pada koordinat theta (theta = 0 di bawah)
%   E2  neraca daya: energi total dan energi pendulum (kerja poros)
%   E3  laju injeksi energi oleh duty, sign( dEp/dt ) = sign( u*phidot*cos(phi) )
%   E4  persamaan (9) orbit heteroclinic dan persamaan (10) sudut berhenti
%   E5  kesetaraan hukum kendali (7.32) pada dua konvensi sudut, dan tanda
%
% Konvensi model: theta dari vertikal BAWAH (theta = 0 menggantung,
% theta = pi tegak), phi = theta - pi. State z = [x; phi; xdot; phidot].
% Semua persamaan memakai phi; kesetaraan dengan theta diuji eksplisit pada
% E1.2 dan E5.1, yaitu tepat tempat kesalahan tanda paling mudah terjadi.
%
% Keluaran: hasil/verifikasi_energi.mat, hasil/ringkasan_energi.txt,
%   hasil/angka_energi.json, hasil/fig/fig_energi.png
%
% Jalankan dari folder Matlab/swingup:  matlab -batch "sw_verifikasi_energi"

clear; close all; clc;
here = fileparts(mfilename('fullpath'));
if isempty(here), here = pwd; end
cfgOut.outDir = fullfile(here,'hasil');
cfgOut.figDir = fullfile(cfgOut.outDir,'fig');
if ~exist(cfgOut.outDir,'dir'), mkdir(cfgOut.outDir); end
if ~exist(cfgOut.figDir,'dir'), mkdir(cfgOut.figDir); end

diaryFile = fullfile(cfgOut.outDir,'ringkasan_energi.txt');
if exist(diaryFile,'file'), delete(diaryFile); end
diary(diaryFile); diary on;

[P,cfg] = sw_params();
[A,B] = sw_lin(P);
CHK = struct('id',{},'name',{},'pass',{},'detail',{},'value',{});

fprintf('=================================================================\n');
fprintf(' VERIFIKASI PERSAMAAN ENERGI DAN HUKUM KENDALI SWING-UP\n');
fprintf('=================================================================\n');
fprintf(' Konvensi : theta dari vertikal BAWAH (theta = 0 menggantung)\n');
fprintf('            phi = theta - pi (phi = 0 tegak), z = [x; phi; xdot; phidot]\n');
fprintf(' Waktu    : %s\n', char(datetime('now','Format','yyyy-MM-dd HH:mm:ss')));
fprintf('=================================================================\n');

%% E1. DEFINISI ENERGI DAN KESETARAAN KONVENSI
fprintf('\n[E1] DEFINISI ENERGI (persamaan 6-8) DAN KONVENSI SUDUT\n');

% E1.1 nilai energi di dua posisi khas
Ep_hang = sw_energi(pi,0,P);            % phi = +pi  -> theta = 0 (menggantung)
Ep_up   = sw_energi(0,0,P);             % phi = 0    -> theta = pi (tegak)
err1 = abs(Ep_hang) + abs(Ep_up - P.Estar);
CHK = cek(CHK,'E1.1','Ep(menggantung) = 0 dan Ep(tegak) = E* = 2mgl', ...
    err1 < 1e-12, sprintf('Ep(hang) = %.3e J; Ep(tegak) = %.9f J (2mgl = %.9f)', ...
    Ep_hang, Ep_up, P.Estar), err1);

% E1.2 energi potensial pada koordinat theta: V = mgl*(1-cos(theta))
th  = linspace(-pi,pi,2001);
phi = th - pi;
Vth = P.mgl*(1 - cos(th));
Vph = P.mgl*(1 + cos(phi));
err2 = max(abs(Vth - Vph));
CHK = cek(CHK,'E1.2','V = mgl(1-cos theta) identik dengan mgl(1+cos phi), phi = theta-pi', ...
    err2 < 1e-12, sprintf('max|selisih| = %.2e J pada 2001 titik',err2), err2);

% E1.3 energi acuan dan ambang handover dalam joule
dE1pct = cfg.dEThr*P.Estar;
CHK = cek(CHK,'E1.3','Ambang 1,0% E* dalam joule', true, ...
    sprintf('1,0%% E* = %.5f J; defisit awal dari menggantung = %.5f J', ...
    dE1pct, P.Estar), dE1pct);

fprintf('    [INFO] E* = 2*mgl = %.5f J; mgl = %.5f J; Jp = %.4e kg.m^2\n', ...
    P.Estar, P.mgl, P.Jp);
fprintf('    [INFO] Energi acuan potensial di titik menggantung: Ep(theta=0) = 0\n');

%% E2. NERACA DAYA
fprintf('\n[E2] NERACA DAYA ENERGI TOTAL DAN ENERGI PENDULUM\n');

Pf = P;  Pf.Fk = 0;  Pf.beq = 0;  Pf.Bth = 0;  Pf.Tk = 0;   % konservatif
rng(7);
nT = 2001;
zr = [0.05*(rand(1,nT)-0.5); (2*rand(1,nT)-1)*2.5; ...
      0.3*(rand(1,nT)-0.5); (2*rand(1,nT)-1)*5];
ur = 0.8*(2*rand(1,nT)-1);
dz = sw_deriv(zr,ur,P);           % model lengkap (dengan gesekan)
hcs = 1e-20;

% E2.1 dE_total/dt = (ku*u - Ff)*xdot - Bth*phidot^2 - Tk*phidot*tanh(phidot/ws)
dEt_num = imag(sw_energi_total(zr + 1i*hcs*dz, P))/hcs;
Ff = P.fricScale*P.Fk*tanh(zr(3,:)/P.vs);
Fp = P.Tk*tanh(zr(4,:)/P.ws);
dEt_th = (P.ku*ur - P.beq*zr(3,:) - Ff).*zr(3,:) ...
         - P.Bth*zr(4,:).^2 - Fp.*zr(4,:);
err21 = max(abs(dEt_num - dEt_th)) / max(abs(dEt_num));
CHK = cek(CHK,'E2.1','dE_total/dt = (ku*u - Ff)*xdot - Bth*w^2 - Tk*w*tanh(w/ws)', ...
    err21 < 1e-10, sprintf('galat relatif maks = %.2e (%d keadaan acak)',err21,nT), err21);

% E2.2 dEp/dt = ml*cos(phi)*xddot*phidot - Bth*phidot^2 - Tk*phidot*tanh(phidot/ws)
Ep = sw_energi(zr(2,:),zr(4,:),P);
dEp_num = imag(sw_energi(zr(2,:) + 1i*hcs*dz(2,:), zr(4,:) + 1i*hcs*dz(4,:), P))/hcs;
dEp_th = P.ml*cos(zr(2,:)).*dz(3,:).*zr(4,:) ...
         - P.Bth*zr(4,:).^2 - Fp.*zr(4,:);
err22 = max(abs(dEp_num - dEp_th)) / max(abs(dEp_num));
CHK = cek(CHK,'E2.2','dEp/dt = ml*cos(phi)*xddot*phidot - Bth*w^2 - Tk*w*tanh(w/ws)', ...
    err22 < 1e-10, sprintf('galat relatif maks = %.2e; Ep dihitung dari persamaan (6)',err22), err22);

% E2.3 Ep tidak kekal bila cart bergerak, E_total kekal (tanpa redaman)
[te,Ze] = sim_free(Pf,[0;-2.6;0.8;0.0],2.0,1e-3);   % cart bebas, u = 0
Ee_tot = sw_energi_total(Ze,P);
Ep_e   = sw_energi(Ze(2,:),Ze(4,:),P);
drift_tot = max(abs(Ee_tot - Ee_tot(1)))/abs(Ee_tot(1));
span_ep   = max(Ep_e) - min(Ep_e);
CHK = cek(CHK,'E2.3','E_total kekal tetapi Ep berubah bila cart bergerak', ...
    drift_tot < 1e-3 && span_ep > 1e-3, ...
    sprintf('drift E_total = %.2e; rentang Ep = %.4f J',drift_tot,span_ep), drift_tot);

fprintf('    [INFO] Suku ml*cos(phi)*xddot*phidot adalah kerja yang dilakukan poros\n');
fprintf('           yang bergerak; suku inilah yang dipakai untuk memompa energi.\n');

%% E3. LAJU INJEKSI ENERGI DAN TANDA KENDALI
fprintf('\n[E3] LAJU INJEKSI ENERGI OLEH DUTY\n');
B3 = B(3);                             % xddot per duty pada model linear
Gp = P.ml*B3;
fprintf('    [INFO] B(3) = Jp*ku/Delta = %.5f m/s^2 per duty (tabel 3 dokumen LQR)\n',B3);
fprintf('    [INFO] massa efektif cart dilihat poros Delta/Jp = %.5f kg (Mp = %.3f kg)\n', ...
    P.Meff, P.Mp);
fprintf('    [INFO] Gpump = ml*B(3) = %.5f J/s per duty per (rad/s)\n',Gp);
CHK = cek(CHK,'E3.1','Gpump = ml*Jp*ku/Delta = ml*B(3)', ...
    abs(Gp - P.Gpump) < 1e-12 && abs(Gp - 0.44019) < 1e-3, ...
    sprintf('Gpump = %.5f J/(duty.rad/s); perkiraan ku/Mp memberi %.5f', ...
    Gp, P.ml*P.ku/P.Mp), Gp);

% E3.2 identitas tertutup tanpa gesekan (diturunkan dari D(phi)*[xdd;phidd] = h):
%   dEp/dt = [ ml*Jp*ku*u*w*cos(phi)
%              + ml^2*mgl*cos(phi)^2*sin(phi)*w
%              - ml^2*Jp*cos(phi)*sin(phi)*w^3 ] / Delta(phi)
%   Delta(phi) = Mp*Jp - (ml*cos(phi))^2, yaitu determinan matriks massa pada
%   sudut phi (Delta(0) = Delta = 2,10878e-3; Delta(pi/2) = Mp*Jp = 2,89278e-3).
cph = cos(zr(2,:));  sph = sin(zr(2,:));  wph = zr(4,:);
Dphi = P.Mp*P.Jp - (P.ml*cph).^2;
dEp_th2 = ( P.ml*P.Jp*P.ku*ur.*wph.*cph ...
          + P.ml^2*P.mgl*cph.^2.*sph.*wph ...
          - P.ml^2*P.Jp*cph.*sph.*wph.^3 )./Dphi;
dzc = sw_deriv(zr,ur,Pf);
dEp_num2 = imag(sw_energi(zr(2,:) + 1i*hcs*dzc(2,:), zr(4,:) + 1i*hcs*dzc(4,:), Pf))/hcs;
err32 = max(abs(dEp_num2 - dEp_th2)) / max(abs(dEp_num2));
CHK = cek(CHK,'E3.2','dEp/dt = [ml*Jp*ku*u*w*cos(phi) + suku kopling]/Delta(phi)', ...
    err32 < 1e-10, sprintf(['galat relatif maks = %.2e (tanpa gesekan, %d titik); ' ...
    'Delta(phi) berkisar %.4e..%.4e'],err32,nT,min(Dphi),max(Dphi)), err32);

% E3.3 rasio terukur di sin(phi) = 0 sama dengan Gpump
phTest = [-pi, 0, pi];
uTest  = [0.3, -0.5, 0.2];
wTest  = 0.02;
rat = zeros(1,numel(phTest));
for i = 1:numel(phTest)
    zt = [0; phTest(i); 0.05; wTest];
    dzt = sw_deriv(zt,uTest(i),Pf);
    num = imag(sw_energi(zt(2)+1i*hcs*dzt(2), zt(4)+1i*hcs*dzt(4), P))/hcs;
    den = uTest(i)*zt(4)*cos(zt(2));
    rat(i) = num/den;
end
err33 = max(abs(rat/Gp - 1));
CHK = cek(CHK,'E3.3','dEp/dt / (u*w*cos(phi)) = Gpump di phi = 0 dan phi = +-pi', ...
    err33 < 1e-10, sprintf('rasio = %.6f / %.6f / %.6f (Gpump = %.6f); galat %.1e', ...
    rat(1),rat(2),rat(3),Gp,err33), err33);

% E3.4 tanda: hukum dengan +ke menaikkan Ep, dengan -ke menurunkan
z0 = [0; -2.85; 0; 0.60];
[dEp_pos,~] = uji_tanda(z0,Pf,cfg,+1);
[dEp_neg,~] = uji_tanda(z0,Pf,cfg,-1);
CHK = cek(CHK,'E3.4','Sign(u*w*cos(phi)) = sign(dEp/dt): +ke menaikkan Ep', ...
    dEp_pos > 0 && dEp_neg < 0, ...
    sprintf('delta Ep 50 ms: +ke %+.2e J, -ke %+.2e J',dEp_pos,dEp_neg), dEp_pos);

fprintf('    [INFO] Maka u = +ke*dE*w*cos(phi) dengan dE = E*-Ep menaikkan energi,\n');
fprintf('           sesuai persamaan (7.32) sumber; tanda sebaliknya akan melemahkan.\n');

%% E4. ORBIT HETEROCLINIC DAN SUDUT BERHENTI
fprintf('\n[E4] PERSAMAAN (9) ORBIT HETEROCLINIC DAN (10) SUDUT BERHENTI\n');

% E4.1 persamaan (10) dengan poros terkunci (xddot = 0)
ratDEF = [0.001 0.005 0.01 0.015 0.02 0.03 0.05];
phSt_th = acos(1 - ratDEF*P.Estar/P.mgl);
phSt_sim = zeros(size(ratDEF));
for i = 1:numel(ratDEF)
    dE = ratDEF(i)*P.Estar;
    ph0 = 1.0;
    Ep0 = P.mgl*(cos(ph0)+1);
    w0 = -sqrt(max(2*(P.Estar - dE - Ep0)/P.Jp,0));   % naik menuju tegak
    [~,Zs] = sim_locked(Pf,ph0,w0,2.0,2e-4);
    j = find(Zs(4,:) >= 0, 1, 'first');
    if isempty(j), phSt_sim(i) = Zs(2,end); else, phSt_sim(i) = Zs(2,j); end
end
err41 = max(abs(phSt_sim - phSt_th));
CHK = cek(CHK,'E4.1','Persamaan (10): 1-cos(phi_st) = dE/mgl (poros terkunci)', ...
    err41 < 2e-3, sprintf('max|selisih| = %.1e rad (%.2f derajat) atas 7 defisit', ...
    err41, err41*180/pi), err41);

% E4.2 persamaan (9) invarian dan cocok dengan tabel 10 dokumen LQR
phH   = [0.125 0.250 0.375 0.500 0.625 0.750 0.875 1.000];
wHet  = -sqrt(2*(P.Estar - P.mgl*(cos(phH)+1))/P.Jp);
wDoc  = [-0.86 -1.71 -2.56 -3.39 -4.22 -5.02 -5.81 -6.57];
err42b = max(abs(wHet - wDoc));
% invariansi: mulai tepat di orbit, Ep harus tetap E*
[~,Zh] = sim_locked(Pf,1.0,-sqrt(2*(P.Estar - P.mgl*(cos(1.0)+1))/P.Jp),12,2e-3);
EpH = sw_energi(Zh(2,:),Zh(4,:),P);
err42 = max(abs(EpH - P.Estar))/P.Estar;
CHK = cek(CHK,'E4.2','Persamaan (9): orbit invarian dan cocok dengan tabel 10 dokumen LQR', ...
    err42 < 1e-3 && err42b < 1e-2, ...
    sprintf('drift Ep di orbit = %.1e; max|phidot_het - tabel 10| = %.3f rad/s',err42,err42b), err42);

%% E5. KESETARAAN HUKUM KENDALI PADA DUA KONVENSI
fprintf('\n[E5] HUKUM KENDALI (7.32) PADA KONVENSI theta = 0 DI BAWAH\n');

% E5.1 u_phi = (ke*dE + ki*I)*phidot*cos(phi)  vs  u_th = -(ke*dE + ki*I)*thdot*cos(th)
ke = 0.30;  ki = 0.010;  Ii = 0.8;
thG  = linspace(-pi,pi,721);
phiG = thG - pi;                 % phi = theta - pi (tanpa pembungkusan: uji identitas)
wg   = linspace(-6,6,25);
[PH,WG] = meshgrid(phiG,wg);
TH = PH + pi;
dEG = P.Estar - sw_energi(PH,WG,P);
u_phi = (ke*dEG + ki*Ii).*WG.*cos(PH);
u_th  = -(ke*dEG + ki*Ii).*WG.*cos(TH);
err51 = max(abs(u_phi(:) - u_th(:)));
CHK = cek(CHK,'E5.1','u_phi = (ke*dE+ki*I)*phidot*cos(phi) identik dengan -(...)*thetadot*cos(theta)', ...
    err51 < 1e-12, sprintf('max|selisih| = %.2e duty atas %d titik',err51,numel(PH)), err51);

% E5.2 dengan koordinat theta model, tanda phi hilang: cos(phi) = -cos(theta)
err52 = max(abs(cos(PH(:)) + cos(TH(:))));
CHK = cek(CHK,'E5.2','cos(phi) = -cos(theta) sehingga tanda hukum berbalik di koordinat theta', ...
    err52 < 1e-12, sprintf('max|cos(phi)+cos(theta)| = %.2e',err52), err52);

% E5.3 residu kuadrat terkecil: memakai tanda salah menurunkan energi
z1 = [0; -2.85; 0; 0.80];
dEp_ok  = uji_tanda(z1,Pf,cfg,+1);
dEp_bad = uji_tanda(z1,Pf,cfg,-1);
CHK = cek(CHK,'E5.3','Hukum dengan tanda salah (tanpa flip konvensi) melemahkan energi', ...
    dEp_ok > 0 && dEp_bad < 0, ...
    sprintf('delta Ep 50 ms: tanda benar %+.2e J, tanda tanpa flip %+.2e J',dEp_ok,dEp_bad), dEp_ok);

%% 6. GAMBAR
f = figure('Visible','off','Position',[60 60 980 760],'Color','w');
lw = 1.2; fsL = 9;

subplot(2,2,1); hold on; grid on;
plot(te,sw_energi(Ze(2,:),Ze(4,:),P)/P.Estar,'LineWidth',lw);
plot(te,sw_energi_total(Ze,P)/P.Estar,'--','LineWidth',lw);
yline(1,'k:');
xlabel('t [s]'); ylabel('E/E^* [-]');
title('Ep (garis) tidak kekal, E_{total} (putus) kekal','FontSize',fsL);
legend('E_p persamaan (6)','E total','Location','southeast','FontSize',7);

subplot(2,2,2); hold on; grid on;
thd = linspace(-pi,pi,361);
plot(thd*180/pi, P.mgl*(1-cos(thd))*1e3,'LineWidth',lw);
xlabel('\theta [deg] dari vertikal bawah'); ylabel('V [mJ]');
title('V = mgl(1-cos\theta): 0 di \theta=0, 2mgl di \theta=180^\circ','FontSize',fsL);

subplot(2,2,3); hold on; grid on;
plot(phSt_th*180/pi,phSt_sim*180/pi,'o','MarkerSize',7,'LineWidth',1.4);
plot([0 30],[0 30],'k--');
xlabel('phi_{st} persamaan (10) [deg]'); ylabel('phi_{st} simulasi [deg]');
title('Sudut berhenti: teori vs simulasi poros terkunci','FontSize',fsL);

subplot(2,2,4); hold on; grid on;
plot(phH,wHet,'o-','LineWidth',lw);
plot(phH,wDoc,'k--','LineWidth',1.0);
xlabel('|phi| [rad]'); ylabel('phidot_{het} [rad/s]');
title('Persamaan (9) vs tabel 10 dokumen LQR','FontSize',fsL);
legend('persamaan (9)','tabel 10','Location','southwest','FontSize',7);
print(f,'-dpng','-r150',fullfile(cfgOut.figDir,'fig_energi.png')); close(f);

%% 7. SIMPAN
nPass = sum([CHK.pass]);  nFail = numel(CHK) - nPass;
fprintf('\n=================================================================\n');
fprintf(' RINGKASAN: %d LULUS, %d GAGAL dari %d pemeriksaan\n',nPass,nFail,numel(CHK));
fprintf('=================================================================\n');
for i = 1:numel(CHK)
    if CHK(i).pass, tag = 'LULUS'; else, tag = 'GAGAL'; end
    fprintf('  [%s] %-6s %s\n',tag,CHK(i).id,CHK(i).name);
end
diary off;

V = struct(); V.P = P; V.A = A; V.B = B; V.chk = CHK;
V.Ep_hang = Ep_hang; V.Ep_up = Ep_up; V.Gpump = Gp; V.B3 = B3; V.Meff = P.Meff;
V.phSt_th = phSt_th; V.phSt_sim = phSt_sim; V.ratDEF = ratDEF;
V.wHet = wHet; V.wDoc = wDoc; V.phH = phH;
V.te = te; V.Ep_e = Ep_e; V.Etot = Ee_tot; V.Ze = Ze;
save(fullfile(cfgOut.outDir,'verifikasi_energi.mat'),'V');

J = struct();
J.id = {CHK.id}; J.pass = [CHK.pass]; J.value = [CHK.value]; J.detail = {CHK.detail};
J.Estar = P.Estar; J.mgl = P.mgl; J.Gpump = Gp; J.B3 = B3; J.Meff = P.Meff;
J.Gpump_naive = P.ml*P.ku/P.Mp;
J.phSt_th = phSt_th; J.phSt_sim = phSt_sim; J.ratDEF = ratDEF;
J.wHet = wHet; J.wDoc = wDoc; J.phH = phH;
J.dE1pct = dE1pct; J.nPass = nPass; J.nFail = nFail;
fid = fopen(fullfile(cfgOut.outDir,'angka_energi.json'),'w');
fprintf(fid,'%s',jsonencode(J)); fclose(fid);

fprintf('\nBerakhir. Berkas: %s\n',cfgOut.outDir);


%% =====================================================================
function CHK = cek(CHK,id,name,pass,detail,value)
k = numel(CHK) + 1;
CHK(k).id = id; CHK(k).name = name; CHK(k).pass = logical(pass);
CHK(k).detail = detail; CHK(k).value = value;
if pass, tag = 'LULUS'; else, tag = 'GAGAL'; end
fprintf('  [%s] %-6s %s\n',tag,id,name);
fprintf('           %s\n',detail);
end

function [t,Z] = sim_free(P,z0,T,dt)
%SIM_FREE Integrasi RK4 model penuh (cart bebas) tanpa kendali.
n = round(T/dt)+1;
t = (0:n-1).'*dt;
Z = zeros(4,n);
Z(:,1) = z0(:);
for k = 1:n-1
    zk = Z(:,k);
    k1 = sw_deriv(zk,0,P);
    k2 = sw_deriv(zk+0.5*dt*k1,0,P);
    k3 = sw_deriv(zk+0.5*dt*k2,0,P);
    k4 = sw_deriv(zk+dt*k3,0,P);
    Z(:,k+1) = zk + dt/6*(k1+2*k2+2*k3+k4);
end
end

function [t,Z] = sim_locked(P,ph0,w0,T,dt)
%SIM_LOCKED Integrasi pendulum dengan poros TERKUNCI (xddot = 0).
%   Dipakai untuk memeriksa persamaan (9) dan (10), yang diturunkan dengan
%   poros diam. Model: Jp*phidd = -Bth*phidot - Tk*tanh(phidot/ws) + mgl*sin(phi)
n = round(T/dt)+1;
t = (0:n-1).'*dt;
Z = zeros(4,n);
Z(:,1) = [0; ph0; 0; w0];
s = [ph0; w0];
f = @(q) [q(2); (-P.Bth*q(2) - P.Tk*tanh(q(2)/P.ws) + P.mgl*sin(q(1)))/P.Jp];
for k = 1:n-1
    a1 = f(s);
    a2 = f(s + 0.5*dt*a1);
    a3 = f(s + 0.5*dt*a2);
    a4 = f(s + dt*a3);
    s = s + dt/6*(a1 + 2*a2 + 2*a3 + a4);
    Z(2,k+1) = s(1);
    Z(4,k+1) = s(2);
end
end

function [dEp,u] = uji_tanda(z0,P,cfg,sgn)
%UJI_TANDA Simulasi 50 ms dengan hukum energi bersimbol sgn*(+ke).
T = 0.05; dt = 1e-3;
ke = 0.30;
z = z0;  Ep0 = sw_energi(z(2),z(4),P);
u = 0;
for k = 1:round(T/dt)
    [~,dE] = sw_energi(z(2),z(4),P);
    u = sgn*ke*dE*z(4)*cos(z(2));
    u = min(max(u,-cfg.uMax),cfg.uMax);
    k1 = sw_deriv(z,u,P);
    k2 = sw_deriv(z+0.5*dt*k1,u,P);
    k3 = sw_deriv(z+0.5*dt*k2,u,P);
    k4 = sw_deriv(z+dt*k3,u,P);
    z = z + dt/6*(k1+2*k2+2*k3+k4);
end
dEp = sw_energi(z(2),z(4),P) - Ep0;
end

