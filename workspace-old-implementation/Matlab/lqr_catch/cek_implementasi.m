%% CEK_IMPLEMENTASI  Pemeriksaan isu implementasi Bagian 6.3/7 laporan.
%
% Menjawab tiga pertanyaan diskusi:
%   1. Apakah lag filter kecepatan masih aman bagi loop LQR? Berapa margin
%      tunda loop, dan berapa besar daerah catch yang hilang?
%   2. Bagaimana bentuk feedforward gesek berbasis tanda sinyal kendali, dan
%      apakah ia lebih tahan terhadap lag filter daripada bentuk xdot?
%   3. Apakah aktuasi kontinu atau PDM yang lebih baik untuk mode balance?
%
% Metode: plant nonlinier terverifikasi + K dari hasil_lqr.mat (desain A21).
% Filter kecepatan dimodelkan sebagai filter orde satu pada xdot dan phidot;
% PDM dimodelkan sebagai pulsa penuh 1 duty di awal tiap periode T.
%
% Jalankan dari folder Matlab:  matlab -batch "cek_implementasi"

clear; close all; clc;
here = fileparts(mfilename('fullpath'));
if isempty(here), here = pwd; end
outDir = fullfile(here,'hasil');

P = pend_params();  [A,B] = pend_lin(P);
S = load(fullfile(outDir,'hasil_lqr.mat'));
K = S.L.K;  cfg = S.L.cfg;

diaryFile = fullfile(outDir,'ringkasan_implementasi.txt');
if exist(diaryFile,'file'), delete(diaryFile); end
diary(diaryFile); diary on;

fprintf('=================================================================\n');
fprintf(' PEMERIKSAAN ISU IMPLEMENTASI (filter kecepatan, FF, PDM)\n');
fprintf('=================================================================\n');
fprintf(' K = [%.4f %.4f %.4f %.4f], Ts = %.0f ms\n',K,1000*cfg.Ts);
fprintf(' Waktu: %s\n',char(datetime('now','Format','yyyy-MM-dd HH:mm:ss')));

%% 1. Kutub dengan filter dan margin tunda
p0 = eig(A-B*K);
fprintf('\n[1] EFEK FILTER KECEPATAN PADA LOOP LQR\n');
fprintf('  Kutub tanpa filter:');
fprintf('  %+.3f%+.3fj',[real(p0) imag(p0)].');
fprintf('\n');
fprintf('  %-10s %12s %20s\n','tau','max Re','kutub dominan');
for tau = [0.005 0.010 0.020 0.040 0.080]
    F  = [0 0 1 0; 0 0 0 1]/tau;
    Aa = [A zeros(4,2); F -eye(2)/tau];
    Ba = [B; 0; 0];
    Ka = [K(1) K(2) 0 0 K(3) K(4)];
    p  = eig(Aa-Ba*Ka);
    [mr,im] = max(real(p));
    fprintf('  %7.1f ms %12.4f   %+.3f%+.3fj\n',1000*tau,mr,real(p(im)),imag(p(im)));
end

w = logspace(-2,3,40000);
Lw = zeros(size(w));
for k = 1:numel(w), Lw(k) = K*((1i*w(k)*eye(4)-A)\B); end
idx = find(diff(sign(abs(Lw)-1)) ~= 0);
fprintf('  Margin tunda (loop L = K(sI-A)^-1 B):\n');
for k = idx(:).'
    fprintf('    |L|=1 pada %.2f rad/s, fase %+.1f deg -> %.1f ms\n', ...
        w(k),angle(Lw(k))*180/pi,1000*((angle(Lw(k))+pi)/w(k)));
end

% Galat energi akibat state tidak se-waktu (phi kini, phidot tertunda)
dtau = 0.010;  phidd = 75.3;  wd0 = 2.0;
dEp = P.Jp*wd0*phidd*dtau;
fprintf('  Galat Ep bila phi kini tetapi phidot tertunda %.0f ms (phidd=%.0f, phidot=%.1f):\n', ...
    1000*dtau,phidd,wd0);
fprintf('    dEp = Jp*phidot*phidd*dtau = %.4f J = %.2f%% E*\n',dEp,100*dEp/P.Estar);

%% 2. Daerah catch untuk varian feedforward dan aktuasi
fprintf('\n[2] DAERAH CATCH GRID KASAR (861 kondisi awal)\n');
[PH,WD] = meshgrid(0:0.05:1.0,-5:0.25:5);
phi = abs(PH(:)).';  wd = WD(:).';
Z0 = [zeros(1,numel(phi)); PH(:).'; zeros(1,numel(phi)); wd];
dA = 0.05*0.25;

C = {};
C{end+1} = mk('FF xdot (pers. 15), kontinu',       0.000,'xdot', 0.000);
C{end+1} = mk('FF xdot, filter 20 ms',             0.020,'xdot', 0.000);
C{end+1} = mk('FF tanda-u (Fk), kontinu',          0.000,'cmd',  0.000);
C{end+1} = mk('FF tanda-u (Fs), kontinu',          0.000,'cmdfs',0.000);
C{end+1} = mk('FF tanda-u (Fs), filter 20 ms',     0.020,'cmdfs',0.000);
C{end+1} = mk('FF tanda-u (Fs), PDM 20 ms',        0.000,'cmdfs',0.020);
C{end+1} = mk('FF xdot + breakaway, kontinu',      0.000,'hyb',  0.000);
C{end+1} = mk('FF xdot + breakaway, PDM 20 ms',    0.000,'hyb',  0.020);
C{end+1} = mk('FF tanda-u (Fs), bitstream 2 ms',   0.000,'cmdfs',-0.002);
C{end+1} = mk('tanpa FF, kontinu',                 0.000,'none', 0.000);
C{end+1} = mk('tanpa FF, PDM 20 ms',               0.000,'none', 0.020);
fprintf('  %-36s %8s %8s %8s\n','kasus','tangkap','luas','ripple');
for i = 1:numel(C)
    R = simf(Z0,K,P,cfg,C{i});
    fprintf('  %-36s %7.1f%% %8.2f %8.4f\n',C{i}.nama,100*mean(R.ok), ...
        sum(R.ok)*dA,R.ripple);
end

fprintf('\n  PDM dengan periode lain (FF tanda-u Fs):\n');
for T = [0.020 0.040 0.100]
    R = simf(Z0,K,P,cfg,mk('pdm',0,'cmdfs',T));
    fprintf('    T=%5.1f ms (%4.1f Hz): tangkap %5.1f%%, luas %5.2f\n', ...
        1000*T,1/T,100*mean(R.ok),sum(R.ok)*dA);
end

%% 3. Ripple kecepatan pada keadaan tenang
fprintf('\n[3] RIPPLE xdot PADA KEADAAN TENANG (phi0 = 0,05 rad, 1,5 s terakhir)\n');
z0 = [0;0.05;0;0];
for i = [1 3 4 6 7]
    R = simf(z0,K,P,cfg,C{i});
    fprintf('  %-36s %.4f m/s\n',C{i}.nama,R.ripple);
end

fprintf('\n[4] DIAGNOSA SATU KASUS MUDAH (phi0 = 0,05 rad, cart diam di tengah)\n');
for i = [1 4 6 9]
    R = simf(z0,K,P,cfg,C{i});
    fprintf('  %-36s ok=%d  tSettle=%5.2f s  x akhir=%+.4f m  ripple=%.4f\n', ...
        C{i}.nama,R.ok,R.tSettle,R.xEnd,R.ripple);
end

fprintf('\n[5] PENGARUH LEBAR BAND KEKALMIAN PADA PDM\n');
cfgL = cfg;  cfgL.band = 2*cfg.band;
fprintf('  band longgar: |x|<=%.2f m, |phi|<=%.3f rad, |xdot|<=%.2f m/s, |phidot|<=%.2f rad/s\n', ...
    cfgL.band(1),cfgL.band(2),cfgL.band(3),cfgL.band(4));
for i = [1 4 6 9 10 11]
    Ra = simf(Z0,K,P,cfg, C{i});
    Rb = simf(Z0,K,P,cfgL,C{i});
    fprintf('  %-36s band sempit %5.1f%%, band longgar %5.1f%%\n', ...
        C{i}.nama,100*mean(Ra.ok),100*mean(Rb.ok));
end

diary off;
fprintf('\nSelesai. Ringkasan: %s\n',diaryFile);

%% =====================================================================
function c = mk(nama,tau,ff,Tpdm)
c = struct('nama',nama,'tau',tau,'ff',ff,'Tpdm',Tpdm);
end

function R = simf(Z0,K,P,cfg,c)
%SIMF Simulasi tertutup: plant 4 state + filter kecepatan 2 state.
%   c.tau  konstanta waktu filter pada xdot dan phidot [s] (0 = tanpa filter)
%   c.ff   'xdot' | 'cmd' | 'cmdfs' | 'hyb' | 'none'
%   c.Tpdm periode PDM [s] (0 = duty kontinu)
N = size(Z0,2);
s = [Z0; Z0(3:4,:)];
dead = false(1,N);
okRail = true(1,N);  okFall = true(1,N);  tOut = zeros(1,N);
h = cfg.Ts/cfg.nsub;  nPer = round(cfg.Tend/cfg.Ts);
nP = max(1,round(c.Tpdm/cfg.Ts));
iSum = max(1,round(0.75*nPer));
acc1 = zeros(1,N);  acc2 = zeros(1,N);  nAcc = 0;  acc = zeros(1,N);
for k = 1:nPer
    zm = s(1:4,:);
    if c.tau > 0, zm(3:4,:) = s(5:6,:); end
    u  = -K*zm;
    vf = s(5,:);  if c.tau == 0, vf = s(3,:); end
    switch c.ff
        case 'xdot',  uff = P.Fk*tanh(vf/P.vs)/P.ku;
        case 'cmd',   uff = P.Fk*tanh(40*u)/P.ku;
        case 'cmdfs', uff = P.Fs*tanh(40*u)/P.ku;
        case 'hyb'
            uff = P.Fk*tanh(vf/P.vs)/P.ku + ...
                  (P.Fs-P.Fk)*tanh(40*u)/P.ku.*(abs(vf) < 0.01);
        otherwise,    uff = 0;
    end
    u = u + cfg.ff*uff;
    u = min(max(u,-1),1);
    if c.Tpdm > 0
        q  = abs(u);
        ph = mod(k-1,nP);
        u  = sign(u).*(ph < q*nP);
    elseif c.Tpdm < 0
        % bitstream 2 ms (sigma-delta orde satu): pulsa penuh satu sampel
        acc = acc + abs(u);
        pu  = acc >= 1;
        acc = acc - pu;
        u   = sign(u).*pu;
    end
    u(dead) = 0;
    for j = 1:cfg.nsub
        if c.tau > 0
            k1 = f6(s,u,P,c.tau); k2 = f6(s+0.5*h*k1,u,P,c.tau);
            k3 = f6(s+0.5*h*k2,u,P,c.tau); k4 = f6(s+h*k3,u,P,c.tau);
        else
            k1 = f4(s,u,P); k2 = f4(s+0.5*h*k1,u,P);
            k3 = f4(s+0.5*h*k2,u,P); k4 = f4(s+h*k3,u,P);
        end
        s = s + (h/6)*(k1+2*k2+2*k3+k4);
    end
    okRail(abs(s(1,:)) > cfg.xLim) = false;
    okFall(abs(s(2,:)) > cfg.phiFall) = false;
    out = abs(s(1,:)) > cfg.band(1) | abs(s(2,:)) > cfg.band(2) | ...
          abs(s(3,:)) > cfg.band(3) | abs(s(4,:)) > cfg.band(4);
    tOut(out) = k*cfg.Ts;
    if k > iSum
        acc1 = acc1 + s(3,:);  acc2 = acc2 + s(3,:).^2;  nAcc = nAcc + 1;
    end
    dead = dead | abs(s(1,:)) > cfg.xLim | abs(s(2,:)) > cfg.phiFall;
    s(:,dead) = 0;
end
R.ok = okRail & okFall & (tOut <= cfg.Tend - cfg.tHold);
R.tSettle = tOut;  R.xEnd = s(1,:);
m = acc1/max(nAcc,1);
R.ripple = mean(sqrt(max(acc2/max(nAcc,1) - m.^2,0)));
end

function d = f4(s,u,P)
%F4 Plant 4 state dengan dua state filter dibiarkan nol.
d = [pend_deriv(s(1:4,:),u,P); zeros(2,size(s,2))];
end

function d = f6(s,u,P,tau)
%F6 Plant 4 state + filter orde satu pada xdot dan phidot.
d = [pend_deriv(s(1:4,:),u,P); (s(3:4,:)-s(5:6,:))/tau];
end
