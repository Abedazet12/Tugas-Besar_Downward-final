%CORE_EST3_REPLAY Uji kesetaraan inti kendali firmware vs cermin MATLAB untuk
%   EST 3 + bail-out: swing-up, handover, lalu gangguan 12 N sehingga LQR
%   tidak mungkin menahan cart -> firmware harus bail, pendulum jatuh,
%   swing-up lagi, dan menangkap lagi.
%
%   core_est3.cpp (dibangun dengan g++) menjalankan loop tertutup dengan plant
%   nominal dan menulis jejak (yx, yth, uReal, u, xdot, phidot, mode, flags).
%   Skrip ini memutar ulang y/u yang sama melalui cermin_firmware.m dan
%   membandingkan duty, state estimasi, mode, dan flag tiap langkah.
%
%   Jalankan: core_est3_replay   (butuh g++ di PATH)

here = fileparts(mfilename('fullpath'));
if isempty(here), here = pwd; end
root = fileparts(here);
addpath(root);
addpath(fullfile(root,'bersama'), fullfile(root,'lqr'), ...
        fullfile(root,'swingup'), fullfile(root,'estimator'));
outDir = fullfile(here,'hasil');
if ~exist(outDir,'dir'), mkdir(outDir); end

exe  = fullfile(here,'core_est3.exe');
cpp  = fullfile(here,'core_est3.cpp');
core = fullfile(fileparts(root),'Program-(Code)','OL-CL_Record-rev-timer', ...
                'esp32_olcl_timer');
trace = fullfile(outDir,'core_trace.csv');

if ~exist(exe,'file')
    cmd = sprintf(['g++ -O2 -std=c++14 -I "%s" "%s" "%s" -o "%s"'], ...
                  core, cpp, fullfile(core,'swingup_core.cpp'), exe);
    fprintf('membangun: %s\n', cmd);
    [st, msg] = system(cmd);
    if st ~= 0, error('core_est3_replay:build', 'g++ gagal: %s', msg); end
end
[st, msg] = system(sprintf('"%s" "%s"', exe, trace));
if st ~= 0, error('core_est3_replay:run', 'exe gagal: %s', msg); end

P = parameter_plant(); G = gain_swingup(); H = syarat_handover();
SL = load(fullfile(root,'lqr','hasil','desain_lqr.mat')); K = SL.K;
V = varian_elo();
L = elo_gain(P,V(1),struct('Ts',2e-3,'xpc',P.xpc,'thpc',P.thpc));
A = readmatrix(trace,'NumHeaderLines',1);

% konstanta float yang sama dengan firmware (bukan expm, supaya prediksi
% bail-out di kedua sisi memakai angka yang identik)
Ad = [1.0000000000  0.0000072812  0.0019946334 -0.0000000003; ...
      0.0000000000  1.0001288892 -0.0000257126  0.0019999950; ...
      0.0000000000  0.0072747094  0.9946381697  0.0000021550; ...
      0.0000000000  0.1288587599 -0.0256897767  1.0000379755];
Bd = [0.0000313843; 0.0001503686; 0.0313562343; 0.1502349329];

st = struct('xr',0,'vr',0,'integ',0,'zh',[0;0;0;0],'trig',false,'cnt',0, ...
            'k',0,'needInit',true,'fired',false,'xh5',zeros(5,1), ...
            'ph5',zeros(5,1),'nh5',0,'phiCont',0,'phiPrev',0, ...
            'uPrev1',0,'uPrev2',0,'mustFall',false,'bailed',false,'recover',false, ...
            'bailNow',false,'predMax',NaN);
cfg = struct('est',3,'visc',true,'kick',true,'trigCart',true,'K',K, ...
             'L',L,'L2',zeros(4,2),'uMax',1.0,'Ts',2e-3,'nsub',2, ...
             'clMode',0,'uReal',0,'bail',true,'xBail',0.120,'phiBail',1.05, ...
             'phiReArm',1.60,'bailN',150,'wCatch',0.0,'Ad',Ad,'Bd',Bd,'dEThr',H.dEThr);
du = 0; dv = 0; dw = 0; dmode = 0; dflag = 0; nBail = 0; iDiv = 0;
for i = 1:size(A,1)
    cfg.uReal = A(i,4);
    [u, st, tel] = cermin_firmware(st, A(i,2), A(i,3), P, G, H, cfg);
    du = max(du, abs(u - A(i,5)));
    dv = max(dv, abs(tel.xdot - A(i,6)));
    dw = max(dw, abs(tel.phidot - A(i,7)));
    dmode = max(dmode, abs(double(tel.mode) - A(i,10)));
    dflag = max(dflag, abs(double(tel.bailed)*2 + double(tel.bail) * 4 - ...
                           mod(A(i,11), 8)));
    if tel.bail, nBail = nBail + 1; end
    if iDiv == 0 && (abs(tel.xdot - A(i,6)) > 1e-3 || double(tel.mode) ~= A(i,10))
        iDiv = i;
    end
end
fprintf(['core_est3_replay: %d langkah, bail %d, max|du| %.2e duty, ' ...
         'max|dvx| %.2e m/s, max|dwp| %.2e rad/s, mode%s, flags%d, divergen di %d\n'], ...
        size(A,1), nBail, du, dv, dw, ternary(dmode == 0,' sama',' BEDA'), ...
        dflag, iDiv);
fid = fopen(fullfile(outDir,'core_est3_replay.txt'),'w');
fprintf(fid, ['langkah %d\nbail %d\nmax|du| %.3e\nmax|dvx| %.3e\nmax|dwp| %.3e\n' ...
              'mode sama: %d\nmax|dflags| %d\ndivergen di langkah %d\n'], ...
        size(A,1), nBail, du, dv, dw, dmode == 0, dflag, iDiv);
fclose(fid);

function s = ternary(c,a,b)
if c, s = a; else, s = b; end
end
