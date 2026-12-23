%UJI_BAIL Uji bail-out: bila gangguan besar membuat LQR tidak mungkin
%   menyelamatkan cart tanpa menabrak rel, lepaskan pendulum, biarkan jatuh,
%   lalu swing-up dan tangkap lagi.
%
%   Skenario: kick + swing-up + handover + balance (clMode 0), gangguan
%   berupa gaya dorong pada cart sesaat setelah balance tercapai. Bandingkan
%   bail-out mati (bail 0) vs hidup (bail 1), estimator beda hingga vs ELO,
%   dengan FFGAIN 1,0 (FD) dan 1,2 (ELO).
%
%   Keluaran: Matlab/estimator/hasil/uji_bail.txt/.mat
%   Jalankan : uji_bail

clear; close all; clc;
here = fileparts(mfilename('fullpath'));
if ~isempty(here), root = fileparts(here); else, root = pwd; end
addpath(root);
addpath(fullfile(root,'bersama'), fullfile(root,'lqr'), ...
        fullfile(root,'swingup'), fullfile(root,'estimator'));
outDir = fullfile(here,'hasil');
if ~exist(outDir,'dir'), mkdir(outDir); end

P = parameter_plant();
G = gain_swingup(); H = syarat_handover();
Ts = 2e-3; nsub = 2;
SL = load(fullfile(root,'lqr','hasil','desain_lqr.mat')); K = SL.K;
[A,B] = lin_model(P);
Md = expm([A B; zeros(1,5)]*Ts);
Ad = Md(1:4,1:4); Bd = Md(1:4,5);
V = varian_elo();
L1 = elo_gain(P,V(1),struct('Ts',Ts,'xpc',P.xpc,'thpc',P.thpc));

cfg0 = struct('bail',true,'xBail',0.120,'phiBail',1.05,'phiReArm',1.60, ...
              'bailN',150,'Ad',Ad,'Bd',Bd,'dEThr',H.dEThr,'wCatch',0.00);

% skenario: mulai menggantung, swing-up, lalu dorong cart pada t<Tdur
Tmax = 30; nT = round(Tmax/Ts);
tDist = 7.0; Tdur = 0.080;

kasus = struct('nama',{},'est',{},'ff',{},'bail',{},'Fdist',{});
ffs = [1.0 1.2];          % FD 1,0 ; ELO 1,2 (hasil tuning kit 12-12)
Fd  = [0 9 12 15 20];
for f = 1:2
    for bl = [false true]
        for Fv = Fd
            kasus(end+1) = struct('nama',sprintf('%s ff%.1f bail%d F%g', ...
                ternary(f==1,'FD','ELO'), ffs(f), bl, Fv), ...
                'est', ternary(f==1,0,1), 'ff',ffs(f), 'bail',bl, 'Fdist',Fv);
        end
    end
end

R = struct('nama',{},'maxX',{},'nBail',{},'mode',{},'ok',{},'tAkhir',{}, ...
           'phiAkhir',{},'xAkhir',{},'predBail',{},'tRecatch',{});
fprintf('uji_bail: %d kasus, %d s\n', numel(kasus), Tmax);
for c = 1:numel(kasus)
    cfg = cfg0; cfg.bail = kasus(c).bail; cfg.est = kasus(c).est;
    cfg.visc = true; cfg.kick = true; cfg.trigCart = true;
    cfg.K = K; cfg.L = L1; cfg.uMax = 1.0; cfg.Ts = Ts; cfg.nsub = nsub;
    cfg.clMode = 0;
    Gk = G; Gk.ffGain = kasus(c).ff;

    z = [0; -pi; 0; 0]; st = new_state();
    maxX = 0; nB = 0; pred = NaN; fell = false; aborted = false;
    tTrig = NaN; tRecatch = NaN;
    for i = 1:nT
        t = (i-1)*Ts;
        yx  = round(z(1)/P.xpc)*P.xpc;
        phq = round(wrap_pi(z(2))/P.thpc)*P.thpc;
        [u, st, tel] = cermin_firmware(st, yx, wrap_pi(phq)+pi, P, Gk, H, cfg);
        maxX = max(maxX, abs(tel.x));
        if st.fired && isnan(tTrig), tTrig = t; end
        if tel.bail
            nB = nB + 1; pred = tel.predMax; tRecatch = NaN;
        elseif nB > 0 && st.trig && isnan(tRecatch)
            tRecatch = t;                 % berhasil ditangkap lagi
        end
        ud = u;
        % gangguan gaya pada cart, 1 s setelah handover (saat LQR bekerja)
        if ~isnan(tTrig) && t >= tTrig + 1.0 && t < tTrig + 1.0 + Tdur
            ud = u + kasus(c).Fdist/P.ku;
        end
        z = rk4_prop(z, ud, P, Ts, nsub);
        if abs(z(1)) > 0.140
            aborted = true; maxX = 0.140; break;
        end
        if st.trig && abs(wrap_pi(z(2))) > H.phiFall
            fell = true; break;
        end
    end
    modeA = tel.mode; phiA = wrap_pi(z(2)); xA = z(1);
    railHit = aborted || maxX > 0.1395;
    ok = ~railHit && ~fell && modeA == 3 && abs(phiA) < 0.15 && abs(xA) < 0.10;
    R(c) = struct('nama',kasus(c).nama,'maxX',maxX,'nBail',nB, ...
                  'mode',modeA,'ok',ok,'tAkhir',(i-1)*Ts,'phiAkhir',phiA, ...
                  'xAkhir',xA,'predBail',pred,'tRecatch',tRecatch);
    fprintf('  %-26s max|x| %5.1f mm  bail %d  akhir mode %d phi %+5.1f deg  %s%s\n', ...
            kasus(c).nama, 1e3*maxX, nB, modeA, phiA*180/pi, ...
            ternary(ok,'OK','gagal'), ternary(railHit,' (rel)',''));
end

fid = fopen(fullfile(outDir,'uji_bail.txt'),'w');
pr = @(varargin) fprintf(fid,varargin{:});
pr('=================================================================\n');
pr(' UJI BAIL-OUT: GANGGUAN BESAR SAAT BALANCE, LALU SWING-UP LAGI\n');
pr('=================================================================\n');
pr(' Waktu : %s\n', char(datetime('now','Format','yyyy-MM-dd HH:mm:ss')));
pr(' Gangguan: gaya %s N pada cart selama %.0f ms, 1 s setelah handover\n', ...
   mat2str(Fd), 1e3*Tdur);
pr(' Ctrl   : gain %s, TRIG 1, bail xBail %.3f m / phiBail %.2f rad / horizon %d\n\n', ...
   'A21', cfg0.xBail, cfg0.phiBail, cfg0.bailN);
pr(' %-26s %8s %5s %7s %7s %8s %7s  %s\n','kasus','max|x|','bail','mode','phi', ...
   'x akhir','re-catch','hasil');
pr(' %-26s %8s %5s %7s %7s %8s %7s\n','','[mm]','','akhir','[deg]','[mm]','[s]');
for c = 1:numel(R)
    pr(' %-26s %8.1f %5d %7d %+7.1f %8.1f %7s  %s\n', R(c).nama, ...
       1e3*R(c).maxX, R(c).nBail, R(c).mode, R(c).phiAkhir*180/pi, ...
       1e3*R(c).xAkhir, ternary(isnan(R(c).tRecatch),'-',sprintf('%.2f',R(c).tRecatch)), ...
       ternary(R(c).ok,'OK','gagal'));
end
pr('\n Catatan: "bail" = jumlah kejadian bail-out; setelah bail firmware wajib\n');
pr(' melihat |phi| > phiReArm dulu sebelum boleh handover lagi, sehingga\n');
pr(' urutannya: balance -> lepas -> jatuh -> swing-up -> handover -> balance.\n');
fclose(fid);
save(fullfile(outDir,'uji_bail.mat'),'P','K','Ad','Bd','cfg0','kasus','Fd','R');
fprintf('uji_bail: selesai.\n');

% =========================================================================
function st = new_state()
st = struct('xr',0,'vr',0,'integ',0,'zh',[0;0;0;0],'trig',false,'cnt',0, ...
            'k',0,'needInit',true,'fired',false, ...
            'xh5',zeros(5,1),'ph5',zeros(5,1),'nh5',0, ...
            'phiCont',0,'phiPrev',0,'uPrev1',0,'uPrev2',0, ...
            'mustFall',false,'bailed',false,'recover',false,'bailNow',false,'predMax',NaN);
end

function s = ternary(c,a,b)
if c, s = a; else, s = b; end
end

