%% CEK_STICTION
% Uji tambahan (bukan bagian hasil utama laporan): bagaimana kaskade
% berperilaku bila gesek STATIK cart dimodelkan pada plant.
%
% Model nominal (sw_deriv.m) hanya memuat gesek kinetik terhaluskan
% F_k*tanh(xdot/vs) dan redaman b_eq; pada xdot = 0 gayanya nol, sehingga
% cart bergerak untuk duty sekecil apa pun. Plant nyata memiliki breakaway
% F_s = 3,967 N (duty setara u0 = F_s/ku = 0,699).
%
% Model gesek statik yang dipakai di sini (state "lengket"):
%   Cart dianggap lengket bila |xdot| < 1e-4 m/s DAN gaya yang harus
%   disediakan lantai untuk menahannya masih di bawah F_s:
%       F_req = ku*u - ml*sin(phi)*w^2 + ml*cos(phi)*phi_dd
%   dengan phi_dd dari poros terkunci, Jp*phi_dd = -Bth*w - Tk*tanh(w/ws)
%   + mgl*sin(phi). Selama lengket: xddot = 0, xdot = 0.
%   Bila |F_req| > F_s cart lepas dan gesek kinetik F_k*tanh(xdot/vs) aktif.
%
% Keluaran: hasil/stiction.mat, hasil/ringkasan_stiction.txt
%
% Jalankan dari folder Matlab/swingup:  matlab -batch "cek_stiction"

clear; close all; clc;
here = fileparts(mfilename('fullpath'));
if isempty(here), here = pwd; end
outDir = fullfile(here,'hasil');

diaryFile = fullfile(outDir,'ringkasan_stiction.txt');
if exist(diaryFile,'file'), delete(diaryFile); end
diary(diaryFile); diary on;

[P,cfg,G] = sw_params();
fDes = fullfile(outDir,'desain_swingup.mat');
if exist(fDes,'file'), Sd = load(fDes); G = Sd.D.G; end
[L,C,einfo] = sw_elo_design(P,cfg);
[A,B] = sw_lin(P);

fprintf('=================================================================\n');
fprintf(' UJI GESEK STATIK (STICTION) PADA PLANT\n');
fprintf('=================================================================\n');
fprintf(' Waktu : %s\n', char(datetime('now','Format','yyyy-MM-dd HH:mm:ss')));
fprintf(' F_s = %.3f N -> u0 = F_s/ku = %.4f duty\n', P.Fs, P.Fs/P.ku);
fprintf(' F_k = %.3f N -> F_k/ku   = %.4f duty\n', P.Fk, P.Fk/P.ku);
fprintf(' Jadi cart hanya lepas bila |u_total| > %.4f duty\n', P.Fs/P.ku);
fprintf(' Ambang pada sinyal kendali (sesudah feedforward Coulomb):\n');
fprintf('   |u_su| > u0 - Fk/ku = %.4f duty\n', P.Fs/P.ku - P.Fk/P.ku);
fprintf(' Pulsa kick: u_su = %.3f duty -> u_total = %.3f duty -> F = %.3f N\n', ...
    cfg.uKick, cfg.uKick + (P.Fk/P.ku), (cfg.uKick + P.Fk/P.ku)*P.ku);

%% 1. ANGKA GEOMETRI UNTUK DISKUSI u_sw
fprintf('\n[1] ANGKA PENDUKUNG DISKUSI\n');
wn2 = P.Mp*P.mgl/P.Delta;
Adu = B(3)/wn2;
fprintf('  wn^2 = Mp*mgl/Delta = %.4f rad^2/s^2 (wn = %.4f rad/s)\n', wn2, sqrt(wn2));
fprintf('  A per duty = B(3)/wn^2 = %.5f m/duty\n', Adu);
for us = [0.35 0.45 0.60 0.80 1.00]
    fprintf('    u_sw = %.2f -> A = %.4f m ; u_sw + Fk/ku = %.4f duty\n', ...
        us, Adu*us, us + P.Fk/P.ku);
end
fprintf('  Catatan: laporan menulis A = 0,148 m pada u_sw = 0,60;\n');
fprintf('  hitung ulang memberi %.4f m (selisih ~1%%, pembulatan teks).\n', Adu*0.60);

%% 2. KASKADE DENGAN PLANT BER-STICTION
fprintf('\n[2] KASKADE DENGAN STICTION PADA PLANT\n');
th0 = [-10 -5 0 5 10]*pi/180;
Z0  = [zeros(1,5); th0 - pi; zeros(1,5); zeros(1,5)];
Z0  = [Z0, [0; -pi+0.02; 0; 0.30], [0; -pi-0.02; 0; -0.30], ...
           [ 0.030; -pi; 0; 0], [-0.030; -pi; 0; 0]];
NIC = size(Z0,2);

kickL = [0.55 0.80];
fprintf('  %-22s %5s %6s %6s %6s %8s %8s %7s\n','kasus','kick','trig','ok','box3', ...
    'stick%','max|x|','tTrig');
R = struct('kick',{},'trig',{},'ok',{},'box3',{},'stick',{},'maxX',{},'tMed',{});
for i = 1:numel(kickL)
    cf = cfg; cf.uKick = kickL(i);
    [out, fl] = sim_stiction(P,cf,G,Z0,L,true);
    m = out.trig;
    if any(m), mX = max(abs(out.xTrig(m))); mT = median(out.tTrig(m));
    else, mX = NaN; mT = NaN; end
    fprintf('  %-22s %5.2f %6.2f %6.2f %6.2f %8.1f %8.3f %7.2f\n', ...
        'stiction, sign FF', kickL(i), mean(m), mean(out.ok), ...
        mean(~isnan(out.tBox3)), 100*fl.fracStuck, mX, mT);
    R(end+1) = struct('kick',kickL(i),'trig',mean(m),'ok',mean(out.ok), ...
        'box3',mean(~isnan(out.tBox3)),'stick',100*fl.fracStuck,'maxX',mX,'tMed',mT);
end
% pembanding: plant nominal
opt = struct('Tmax',cfg.TswMax+cfg.Tend,'elo',true,'L',L,'trigger',true, ...
             'kick',true,'ff',cfg.ffMode);
Rn = sw_sim_core(P,cfg,G,Z0,opt);
fprintf('  %-22s %5.2f %6.2f %6.2f %6.2f %8s %8.3f %7.2f\n', ...
    'nominal (tanpa stiction)', cfg.uKick, mean(Rn.trig), mean(Rn.ok), ...
    mean(~isnan(Rn.tBox3)), '-', max(abs(Rn.xTrig(Rn.trig))), ...
    median(Rn.tTrig(Rn.trig)));

%% 3. SEBARAN PER KONDISI AWAL
fprintf('\n[3] SEBARAN PER KONDISI AWAL (kick %.2f duty)\n', cfg.uKick);
[out1, fl1] = sim_stiction(P,cfg,G,Z0,L,true);
fprintf('  %3s %8s %5s %6s %9s %9s\n','#','tTrig','ok','box3','cart diam%','rel tersentuh');
for i = 1:NIC
    tt = out1.tTrig(i); if ~isfinite(tt), tt = NaN; end
    fprintf('  %3d %8.2f %5d %6d %9.1f %9d\n', i, tt, out1.ok(i), ...
        ~isnan(out1.tBox3(i)), 100*fl1.fracRest(i), fl1.railHit(i) > 0);
end
fprintf('  Rata-rata |xdot| < 1 mm/s pada %.1f%% sampel.\n', 100*mean(fl1.fracRest));

%% 4. SIMPAN
Z = struct();
Z.tanggal = char(datetime('now','Format','yyyy-MM-dd HH:mm:ss'));
Z.P = P; Z.cfg = cfg; Z.G = G; Z.R = R;
Z.AperDuty = Adu; Z.u0 = P.Fs/P.ku; Z.uBreak = P.Fs/P.ku - P.Fk/P.ku;
Z.fracStuck1 = fl1.fracStuck; Z.nEvent1 = fl1.nEvent;
save(fullfile(outDir,'stiction.mat'),'Z');

fprintf('\nBerkas: %s\n', outDir);
diary off;


%% =====================================================================
function [R,fl] = sim_stiction(P,cfg,G,Z0,L,useElo)
%SIM_STICTION Kaskade dengan plant ber-gesek statik; struktur sama dengan
%   sw_sim_core, tetapi langkah plant memakai model lengket/lepas.
Ts = cfg.Ts; nsub = cfg.nsub; h = Ts/nsub;
N = size(Z0,2); nT = round((cfg.TswMax+cfg.Tend)/Ts)+1;
t = (0:nT-1).'*Ts;
z = Z0;  y = [Z0(1:2,:)];
zhat = [y; zeros(2,N)];
trig = false(1,N); cnt = zeros(1,N); integ = zeros(1,N);
tTrig = nan(1,N); xTrig = nan(1,N); vTrig = nan(1,N);
railOK = true(1,N); fallOK = true(1,N); tLastOut = zeros(1,N);
tBox3 = nan(1,N);
stuckCnt = 0; nSamp = 0; nEvent = 0; seg = zeros(0,3);
restVec = zeros(1,N); railVec = zeros(1,N);
wasStuck = false;
segStart = 0; segU = 0; segN = 0;
nKick = round(cfg.Tkick/Ts);

for k = 1:nT
    tk = t(k);
    y = [round(z(1,:)/cfg.xpc)*cfg.xpc; round(sw_wrap(z(2,:))/cfg.thpc)*cfg.thpc];
    if useElo, zc = zhat; else, zc = z; zc(1:2,:) = y; end
    mKick = ~trig & (k <= nKick);
    mSw  = ~trig & ~mKick;
    mBal = trig;
    [~,dEc] = sw_energi(zc(2,:),zc(4,:),P);

    u = zeros(1,N); uf = zeros(1,N);
    if any(mKick)
        uf(mKick) = cfg.uKick;
        u(mKick)  = sat(uf(mKick) + ff(uf(mKick),zc(:,mKick),P,cfg,cfg.ffMode), cfg.uMax);
    end
    if any(mSw)
        m = mSw;
        ufb = (G.ke*dEc(m) + G.ki*integ(m)).*(zc(4,m).*cos(zc(2,m))) ...
              + G.kc*(cfg.xRef - zc(1,m)) + G.kv*(cfg.vRef - zc(3,m));
        ufb = min(max(ufb,-G.uSwMax),G.uSwMax);
        uf(m) = ufb;
        u(m)  = sat(uf(m) + ff(uf(m),zc(:,m),P,cfg,cfg.ffMode), cfg.uMax);
    end
    if any(mBal)
        m = mBal;
        uf(m) = -G.K*zc(:,m);
        u(m)  = sat(uf(m) + ff(uf(m),zc(:,m),P,cfg,cfg.ffModeBal), cfg.uMax);
    end

    % ---- langkah plant dengan model lengket/lepas
    stk = false(1,N);
    for j = 1:nsub
        [stk, z] = substep(z,u,P,h);
    end
    nSamp = nSamp + N;
    stuckCnt = stuckCnt + sum(stk);
    restVec = restVec + double(abs(z(3,:)) < 1e-3);
    railVec = railVec + double(abs(z(1,:)) >= P.xGeo - 1e-9);
    e = stk(1);
    if e && ~wasStuck
        segStart = tk; segU = u(1); segN = 0;
    elseif e
        segU = segU + u(1); segN = segN + 1;
    elseif wasStuck
        nEvent = nEvent + 1;
        seg(end+1,:) = [segStart, tk, segU/max(segN,1)]; %#ok<AGROW>
    end
    wasStuck = e;

    hitEnd = abs(z(1,:)) > P.xGeo;
    if any(hitEnd)
        z(1,hitEnd) = sign(z(1,hitEnd))*P.xGeo;  z(3,hitEnd) = 0;
    end
    if useElo
        zp = zhat;
        for j = 1:nsub, zp = rk4(zp,u,P,h); end
        zhat = zp + L*(y - [1 0 0 0; 0 1 0 0]*zhat);
        zhat(2,:) = sw_wrap(zhat(2,:));
    end
    if any(mSw)
        integ(mSw) = integ(mSw) + Ts*dEc(mSw);
        integ = max(min(integ,cfg.IintMax),-cfg.IintMax);
    end
    integ(trig) = 0;

    if any(~trig)
        idx = find(~trig);
        eOK = abs(dEc(idx)) <= cfg.dEThr*P.Estar;
        aOK = abs(sw_wrap(zc(2,idx))) <= cfg.phiThr;
        dOK = zc(2,idx).*zc(4,idx) <= 0;
        cOK = (abs(zc(1,idx)) <= cfg.cartBoxTrig(1)) & (abs(zc(3,idx)) <= cfg.cartBoxTrig(2));
        hit = eOK & aOK & dOK & cOK;      % trigger yang sama dengan sw_sim_core
        i3 = (eOK & aOK & dOK) & isnan(tBox3(idx));
        if any(i3), tBox3(idx(i3)) = tk; end
        cnt(idx) = (cnt(idx)+1).*double(hit);
        fire = idx(cnt(idx) >= cfg.trigDwell);
        if ~isempty(fire)
            for q = 1:numel(fire)
                j = fire(q);
                trig(j) = true; tTrig(j) = tk;
                xTrig(j) = zc(1,j); vTrig(j) = zc(3,j);
            end
        end
    end
    if any(mBal)
        phw = abs(sw_wrap(z(2,:)));
        outb = abs(z(1,:)) > cfg.band(1) | phw > cfg.band(2) | ...
               abs(z(3,:)) > cfg.band(3) | abs(z(4,:)) > cfg.band(4);
        inWin = trig & (tk <= tTrig + cfg.Tend + Ts/2);
        tLastOut(inWin & outb) = tk;
        railOK(inWin & abs(z(1,:)) > cfg.xLim) = false;
        fallOK(inWin & phw > cfg.phiFall) = false;
    end
    if mod(k,250) == 0 && all(trig) && (min(tTrig) + cfg.Tend < tk)
        break
    end
end
R = struct('trig',trig,'ok',trig & railOK & fallOK & ...
    (tLastOut <= tTrig + cfg.Tend - cfg.tHold + 1e-9),'tTrig',tTrig, ...
    'xTrig',xTrig,'vTrig',vTrig,'tBox3',tBox3);
fl = struct('fracStuck',stuckCnt/max(nSamp,1),'nEvent',nEvent,'seg',seg, ...
    'fracRest',restVec/max(round(nSamp/N),1),'railHit',railVec);
end

function [stk, z] = substep(z,u,P,h)
%SUBSTEP Satu sub-langkah RK4: status lengket/lepas ditentukan di awal
%   sub-langkah lalu dipakai untuk keempat tahap RK4.
c = cos(z(2,:)); s = sin(z(2,:)); w = z(4,:);
phi_dd = (-P.Bth*w - P.Tk*tanh(w/P.ws) + P.mgl*s)/P.Jp;   % poros terkunci
Freq = P.ku*u - P.ml*s.*w.^2 + P.ml*c.*phi_dd;
stk = abs(z(3,:)) < 1e-4 & abs(Freq) <= P.Fs;
k1 = deriv_st(z,u,P,stk);
k2 = deriv_st(z+0.5*h*k1,u,P,stk);
k3 = deriv_st(z+0.5*h*k2,u,P,stk);
k4 = deriv_st(z+h*k3,u,P,stk);
z = z + (h/6)*(k1+2*k2+2*k3+k4);
end

function dz = deriv_st(z,u,P,stk)
dz = sw_deriv(z,u,P);
if any(stk)
    c = cos(z(2,:)); s = sin(z(2,:)); w = z(4,:);
    dd = (-P.Bth*w - P.Tk*tanh(w/P.ws) + P.mgl*s)/P.Jp;
    dz(1,stk) = 0;
    dz(3,stk) = 0;
    dz(4,stk) = dd(stk);
end
end

function zp = rk4(zp,u,P,h)
k1 = sw_deriv(zp,u,P);
k2 = sw_deriv(zp+0.5*h*k1,u,P);
k3 = sw_deriv(zp+0.5*h*k2,u,P);
k4 = sw_deriv(zp+h*k3,u,P);
zp = zp + (h/6)*(k1+2*k2+2*k3+k4);
end

function uo = ff(ufb,z,P,cfg,mode)
switch mode
    case 'sign'
        uo = cfg.ffGain*(P.Fk/P.ku)*tanh(cfg.ffSharp*ufb);
    case 'vel'
        uo = cfg.ffGain*(P.Fk/P.ku)*tanh(z(3,:)/P.vs);
    otherwise
        uo = zeros(size(ufb));
end
uo = uo + cfg.ffBeq*(P.beq/P.ku)*z(3,:);
end

function uo = sat(u,mx)
uo = min(max(u,-mx),mx);
end



