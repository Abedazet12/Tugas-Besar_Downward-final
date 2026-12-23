%DESAIN_SWINGUP Desain dan verifikasi gain hukum swing-up.
%
%   Menghitung besaran desain (B3, amplitudo acuan, bandwidth pelacak),
%   menjalankan sapuan gain pada kaskade penuh (cermin firmware), lalu
%   memilih gain yang dipakai firmware.
%
%   Keluaran: Matlab/hasil/desain_swingup.mat, .txt, .json
%   Jalankan:  desain_swingup   (setelah desain_lqr)

clear; close all; clc;

here   = fileparts(mfilename('fullpath'));
if isempty(here), here = pwd; end
root   = fileparts(here);          % folder Matlab
addpath(root);
addpath(fullfile(root,'bersama'), fullfile(root,'lqr'), ...
        fullfile(root,'swingup'), fullfile(root,'estimator'));
outDir = fullfile(here,'hasil');
if ~exist(outDir,'dir'), mkdir(outDir); end

P  = parameter_plant();
G0 = gain_swingup();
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

% ------------------------------------------------------ besaran desain
[A,B] = lin_model(P);
B3nom = B(3);
B3min = P.Jp*P.ku/(P.Mp*P.Jp - P.ml^2);              % phi = 0 atau 180 deg
B3mid = P.Jp*P.ku/(P.Mp*P.Jp - (P.ml*cos(pi/2))^2);  % phi = 90 deg
wnP   = sqrt(P.Mp*P.mgl/P.Delta);                    % frekuensi alam pendulum
AmpRef = (4/pi)*G0.aPump/(wnP^2 - G0.wRef^2);        % amplitudo acuan tanpa batas
bwTrac = sqrt(B3nom*G0.kp);                          % bandwidth pelacak [rad/s]
zTrac  = B3nom*G0.kd/(2*bwTrac);                     % rasio redaman pelacak
Gpump  = P.ml*B3nom;                                 % dEp/dt = Gpump*u*phidot*cos(phi)

% -------------------------------------------------- kondisi awal (9 titik)
th0 = [-10 -5 0 5 10]*pi/180;
Z0  = [zeros(1,5); th0 - pi; zeros(1,5); zeros(1,5)];
Z0  = [Z0, [0; -pi+0.02; 0; 0.30], [0; -pi-0.02; 0; -0.30], ...
            [ 0.030; -pi; 0; 0], [-0.030; -pi; 0; 0]];

% ------------------------------------------------------------ sapuan gain
keL     = [6.4 8.0 9.6];
xRefL   = [0.070 0.080 0.090];
grid = struct('ke',{},'xRefMax',{},'nTrig',{},'tMed',{},'maxX',{});
for a = 1:numel(keL)
    for b = 1:numel(xRefL)
        Gt = G0; Gt.ke = keL(a); Gt.xRefMax = xRefL(b);
        cfg = struct('est',0,'visc',true,'kick',true,'trigCart',H.trigCart, ...
                     'K',K,'L',zeros(4,2),'uMax',1.0,'Ts',Ts,'nsub',nsub);
        tT = nan(1,size(Z0,2)); mx = zeros(1,size(Z0,2));
        for j = 1:size(Z0,2)
            z = Z0(:,j);
            st = struct('xr',0,'vr',0,'integ',0,'zh',[0;0;0;0],'trig',false, ...
                'cnt',0,'k',0,'needInit',true,'fired',false,'xh5',zeros(5,1), ...
                'ph5',zeros(5,1),'nh5',0,'phiCont',0,'phiPrev',0, ...
                'uPrev1',0,'uPrev2',0);
            for i = 1:round(14.0/Ts)
                t  = (i-1)*Ts;
                yx = round(z(1)/P.xpc)*P.xpc;
                phq = round(wrap_pi(z(2))/P.thpc)*P.thpc;
                [u, st, ~] = cermin_firmware(st, yx, wrap_pi(phq)+pi, P, Gt, H, cfg);
                mx(j) = max(mx(j), abs(z(1)));
                if st.fired && isnan(tT(j)), tT(j) = t; end
                z = rk4_prop(z, u, P, Ts, nsub);
                if abs(z(1)) > H.xLim, break; end
            end
        end
        grid(end+1) = struct('ke',keL(a),'xRefMax',xRefL(b), ...
                             'nTrig',sum(~isnan(tT)), ...
                             'tMed',median(tT(~isnan(tT))), ...
                             'maxX',max(mx)); %#ok<SAGROW>
    end
end

% ------------------------------------------------------------- keluaran
fid = fopen(fullfile(outDir,'desain_swingup.txt'),'w');
pr = @(varargin) fprintf(fid,varargin{:});
pr('=================================================================\n');
pr(' DESAIN HUKUM SWING-UP (MODEL ACUAN + PELACAK)\n');
pr('=================================================================\n');
pr(' Parameter : parameter_plant.m (old-v1, sama dengan firmware)\n');
pr(' Waktu     : %s\n', char(datetime('now','Format','yyyy-MM-dd HH:mm:ss')));
pr('=================================================================\n\n');

pr('[1] BESARAN DESAIN\n');
pr('  B3 nominal (phi = 0/180 deg)  = %.4f m/s^2 per duty\n', B3nom);
pr('  B3 pada phi = 90 deg          = %.4f m/s^2 per duty\n', B3mid);
pr('  Gpump = ml*B3 (injeksi energi)= %.4f J/(duty.rad)\n', Gpump);
pr('  Frekuensi alam pendulum wn    = %.4f rad/s (T = %.3f s)\n', wnP, 2*pi/wnP);
pr('  Amplitudo acuan tanpa batas   = %.4f m > xRefMax = %.3f m -> batas aktif\n', ...
   AmpRef, G0.xRefMax);
pr('  Pelacak: bandwidth %.2f rad/s, redaman %.2f (target 0,7)\n\n', bwTrac, zTrac);

pr('[2] GAIN TERPILIH (sama dengan gain_swingup.m dan firmware)\n');
pr('  ke = %.2f, ki = %.3f, aPump = %.2f m/s^2\n', G0.ke, G0.ki, G0.aPump);
pr('  wRef = %.2f rad/s, zRef = %.2f, xRefMax = %.3f m, barRef = %.2f\n', ...
   G0.wRef, G0.zRef, G0.xRefMax, G0.barRef);
pr('  kp = %.1f duty/m, kd = %.2f duty/(m/s), uSwMax = %.2f\n', ...
   G0.kp, G0.kd, G0.uSwMax);
pr('  kick %.2f duty x %.0f ms, Tramp %.2f s, IintMax %.1f J.s\n\n', ...
   G0.uKick, 1e3*G0.Tkick, G0.Tramp, G0.IintMax);

pr('[3] SAPUAN GAIN PADA KASKADE PENUH (9 kondisi awal, EST 0)\n');
pr('  ke     xRefMax   handover   t median [s]   max|x| [mm]\n');
for i = 1:numel(grid)
    pr('  %4.1f   %6.3f     %d/9       %6.2f        %8.1f\n', ...
       grid(i).ke, grid(i).xRefMax, grid(i).nTrig, grid(i).tMed, 1e3*grid(i).maxX);
end
pr('\n  Semua kombinasi memakai batas |x| = %.3f m dan trigger yang sama.\n', H.xLim);
fclose(fid);

save(fullfile(outDir,'desain_swingup.mat'),'P','G0','H','K','grid','B3nom', ...
     'B3mid','Gpump','wnP','AmpRef','bwTrac','zTrac');

J = struct('B3nom',B3nom,'B3mid',B3mid,'Gpump',Gpump,'wnP',wnP, ...
           'AmpRef',AmpRef,'bwTrac',bwTrac,'zTrac',zTrac,'G',G0,'grid',grid);
fidj = fopen(fullfile(outDir,'desain_swingup.json'),'w');
fprintf(fidj,'%s',jsonencode(J,'PrettyPrint',true));
fclose(fidj);

fprintf('desain_swingup: selesai. B3 = %.3f..%.3f, bw pelacak %.1f rad/s\n', ...
        B3mid, B3nom, bwTrac);
for i = 1:numel(grid)
    fprintf('  ke=%.1f xRef=%.3f: handover %d/9, tMed %.2f s, max|x| %.1f mm\n', ...
            grid(i).ke, grid(i).xRefMax, grid(i).nTrig, grid(i).tMed, 1e3*grid(i).maxX);
end
