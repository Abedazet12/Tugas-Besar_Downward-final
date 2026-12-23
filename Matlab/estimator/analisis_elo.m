%ANALISIS_ELO Audit kuantitatif observer ELO (Matlab/estimator).
%
%   Menjawab tiga pertanyaan:
%     1. Berapa cepat galat estimasi konvergen dan seberapa dekat estimasi ke
%        state asli (model cocok, ada kuantisasi encoder)?
%     2. Apakah estimasi menimbulkan lag ke kontroler?
%     3. Seberapa besar galat estimasi bila parameter plant salah
%        (uncertainty hasil identifikasi)?
%
%   Metode
%     - Modal: eig(Ad - L*C), tetapan waktu, waktu redam 50%/95%.
%     - Simulasi nonlinier diskret identik firmware: plant RK4 nsub=2,
%       kuantisasi encoder, ELO bentuk prediktor (inovasi di k, propagasi
%       dengan u_k, koreksi L*inovasi).
%     - Lag: uji struktural (prediktor memakai u_k), korelasi silang
%       kecepatan asli vs estimasi, dan perbandingan closed-loop umpan balik
%       state asli vs state estimasi.
%     - Uncertainty: Monte Carlo pada batas ketidakpastian identifikasi
%       (dokumen LQR bagian 11) + sapuan satu-per-satu +/-50%, plus gain DC
%       model-error (I - G)^-1.
%
%   Keluaran: Matlab/estimator/hasil/analisis_elo.txt, .mat, .png
%   Jalankan : analisis_elo

clear; close all; clc;

here = fileparts(mfilename('fullpath'));
if isempty(here), here = pwd; end
root = fileparts(here);                 % folder Matlab
addpath(root);
addpath(fullfile(root,'bersama'), fullfile(root,'lqr'), ...
        fullfile(root,'swingup'), fullfile(root,'estimator'));
outDir = fullfile(here,'hasil');
if ~exist(outDir,'dir'), mkdir(outDir); end

P    = parameter_plant();
cfg  = struct('Ts',2e-3,'xpc',P.xpc,'thpc',P.thpc,'Pff',P);
Ts   = cfg.Ts;
V    = varian_elo();
nV   = numel(V);
C    = [1 0 0 0; 0 1 0 0];

[A,B] = lin_model(P);
Md = expm([A B; zeros(1,5)]*Ts);
Ad = Md(1:4,1:4);
Bd = Md(1:4,5);

% Gain LQR dari desain_lqr.mat agar analisis memakai loop yang sebenarnya.
K = [-8.3333 13.5843 -5.2360 1.8313];
fK = fullfile(root,'lqr','hasil','desain_lqr.mat');
if exist(fK,'file')
    S = load(fK); K = S.K;
end

% ------------------------------------------------------- 1. modal galat
L   = cell(1,nV);
G   = cell(1,nV);
lam = cell(1,nV);
for i = 1:nV
    [L{i},~] = elo_gain(P,V(i),cfg);
    G{i}  = Ad - L{i}*C;
    lam{i} = eig(G{i});
end

% Konsistensi dengan hasil desain yang tersimpan.
dL = NaN;
fD = fullfile(outDir,'desain_elo.mat');
if exist(fD,'file')
    D = load(fD);
    dL = 0;
    for i = 1:min(nV,numel(D.L)), dL = max(dL, max(abs(D.L{i}(:)-L{i}(:)))); end
end

% Waktu redam nonlinier (model cocok, tanpa kuantisasi): galat awal kecepatan.
z0  = [0; 0; 0; 0];
e0  = [0; 0; 0.30; 1.00];
Tcv = 0.40;
conv = cell(1,nV);
for i = 1:nV
    R = sim_open(P,L{i},cfg,z0,z0+e0,Tcv);
    nrm = sqrt(sum((R.ZH-R.Z).^2,1));
    nrm = nrm/nrm(1);
    conv{i}.t = R.t; conv{i}.nrm = nrm;
    conv{i}.t50 = first_below(R.t,nrm,0.50);
    conv{i}.t05 = first_below(R.t,nrm,0.05);
    conv{i}.t01 = first_below(R.t,nrm,0.01);
end

% --------------------------------------------------------- 2. lag
% (a) struktural: H(z) = (zI-G)^-1 L C harus memetakan lintasan plant yang
% sah ke dirinya sendiri (prediksi memakai u_k), jadi tidak ada tunda fase.
wUji = [0.5 1 2 3 5 10 20 50];
lagerr = zeros(1,nV);
for i = 1:nV
    worst = 0;
    for w = wUji
        zz = exp(1i*w*Ts);
        Vd = (zz*eye(4)-Ad)\Bd;            % lintasan plant tersampel, u = 1
        H  = (zz*eye(4)-G{i})\(L{i}*C*Vd + Bd);
        worst = max(worst, norm(H - Vd)/norm(Vd));
    end
    lagerr(i) = worst;
end

% (b)+(c) simulasi closed-loop: umpan balik state asli vs estimasi.
zc0  = [0; 0.15; 0; 0];
Tcl  = 4.0;
clTrue = sim_elo(P,P,L{1},K,cfg,zc0,Tcl,'true',true,true);
clEst  = cell(1,nV);
for i = 1:nV
    clEst{i} = sim_elo(P,P,L{i},K,cfg,zc0,Tcl,'est',true,true);
end
lagTrue = lag_ms(clTrue.Z(4,:), clTrue.ZH(4,:), Ts);
% galat model tipikal (batas identifikasi) untuk melihat lag akibat mismatch.
Ptyp = parameter_plant('ku',P.ku*1.05,'beq',P.beq*1.10,'Fk',P.Fk*1.10, ...
                       'Jp',P.Jp*0.98,'Bth',P.Bth*1.15,'Tk',P.Tk*1.15);
clTyp = sim_elo(P,Ptyp,L{1},K,cfg,zc0,Tcl,'est',true,true);
lagTyp = lag_ms(clTyp.Z(4,:), clTyp.ZH(4,:), Ts);

% ------------------------------------------------- 3. uncertainty
par  = {'ku','beq','Fk','Jp','Bth','Tk','m','Mp','l'};
rel  = [0.05 0.10 0.10 0.02 0.15 0.15 0.02 0.02 0.01];
nP   = numel(par);
mcN  = 120;
rng(1,'twister');
delta = 2*rand(mcN,nP) - 1;
Mc = struct('rms_v',zeros(mcN,1),'rms_w',zeros(mcN,1), ...
            'max_w',zeros(mcN,1),'max_phi',zeros(mcN,1),'ok',true(mcN,1));
for k = 1:mcN
    Pm = ubah_param(P,par,rel.*delta(k,:));
    R  = sim_elo(P,Pm,L{1},K,cfg,zc0,3.0,'true',true,true);
    M  = metrik(R);
    Mc.rms_v(k)   = M.rms(3);
    Mc.rms_w(k)   = M.rms(4);
    Mc.max_w(k)   = M.maxabs(4);
    Mc.max_phi(k) = M.maxabs(2);
    Mc.ok(k)      = all(isfinite(R.Z(:,end))) && max(abs(R.Z(2,:))) < 1.20;
end

% Baseline: model cocok, dengan dan tanpa kuantisasi (lantai galat).
Rbase  = sim_elo(P,P,L{1},K,cfg,zc0,3.0,'true',true,true);
Mbase  = metrik(Rbase);
Rideal = sim_elo(P,P,L{1},K,cfg,zc0,3.0,'true',true,false);
Mideal = metrik(Rideal);

% Sapuan satu-per-satu +/-50% dan +/-20% (koefisien galat relatif).
oatF = [0.20 0.50];
OAT = struct('par',{},'f',{},'rms_v',{},'rms_w',{},'max_w',{});
for p = 1:nP
    for f = oatF
        for s = [-1 1]
            Pm = ubah_param(P,par(p),f*s);
            R  = sim_elo(P,Pm,L{1},K,cfg,zc0,3.0,'true',true,true);
            M  = metrik(R);
            OAT(end+1) = struct('par',par{p},'f',f*s,'rms_v',M.rms(3), ...
                                'rms_w',M.rms(4),'max_w',M.maxabs(4)); %#ok<SAGROW>
        end
    end
end

% Sudut ekstrem: semua parameter pada batas, tanda sama.
Pplus  = ubah_param(P,par,rel);
Pminus = ubah_param(P,par,-rel);
Rplus  = sim_elo(P,Pplus ,L{1},K,cfg,zc0,3.0,'true',true,true);
Rminus = sim_elo(P,Pminus,L{1},K,cfg,zc0,3.0,'true',true,true);
Mplus  = metrik(Rplus);
Mminus = metrik(Rminus);
% Konsekuensi closed-loop bila estimasi dipakai di loop.
Cplus  = sim_elo(P,Pplus ,L{1},K,cfg,zc0,Tcl,'est',true,true);
Cminus = sim_elo(P,Pminus,L{1},K,cfg,zc0,Tcl,'est',true,true);
MclP   = metrik(Cplus);
MclM   = metrik(Cminus);

% Gain DC model-error: e_ss = (I-G)^-1 * delta_f.
Gdc = cell(1,nV);
biasV = zeros(1,nV); biasW = zeros(1,nV);
for i = 1:nV
    Gdc{i} = inv(eye(4)-G{i});
    biasV(i) = norm(Gdc{i}*[0;0;Ts;0]);   % [m/s] per 1 m/s^2 galat percepatan
    biasW(i) = norm(Gdc{i}*[0;0;0;Ts]);   % [rad/s] per 1 rad/s^2
end
nrmGdc = cellfun(@norm,Gdc);

% Derau kuantisasi -> derau duty: std(K*e) = sqrt(sum((K.*sigmaQ).^2)).
sigQ = zeros(nV,4);
for i = 1:nV
    [~,info] = elo_gain(P,V(i),cfg);
    sigQ(i,:) = info.sigmaQ;
end
dutyStd = sqrt(sum((ones(nV,1)*K .* sigQ).^2, 2));

% ------------------------------------------------------------- laporan
fid = fopen(fullfile(outDir,'analisis_elo.txt'),'w');
pr = @(varargin) fprintf(fid,varargin{:});
pr('=================================================================\n');
pr(' AUDIT OBSERVER ELO: KONVERGENSI, LAG, DAN KETIDAKPASTIAN PARAMETER\n');
pr('=================================================================\n');
pr(' Waktu     : %s\n', char(datetime('now','Format','yyyy-MM-dd HH:mm:ss')));
pr(' Ts        : %.1f ms (500 Hz), K = [%s]\n', Ts*1e3, sprintf('%+.4f ',K));
pr(' Model     : parameter_plant.m (nominal), gesek tanh, RK4 nsub = 2\n');
if isnan(dL)
    pr(' Cek L     : desain_elo.mat tidak ada (L dihitung ulang)\n\n');
else
    pr(' Cek L     : selisih maks |L - desain_elo.mat| = %.2e\n\n', dL);
end

pr('-----------------------------------------------------------------\n');
pr(' 1. KECEPATAN KONVERGENSI GALAT (model cocok)\n');
pr('-----------------------------------------------------------------\n');
pr(' Galat mengikuti e(k+1) = (Ad - L*C) e(k); rho = radius spektral.\n');
pr(' varian   rho     kutub terlambat      tau      T50     T95     T95sim\n');
pr('                          [1/s]        [ms]     [ms]    [ms]     [ms]\n');
for i = 1:nV
    rho = max(abs(lam{i}));
    [~,imax] = max(abs(lam{i}));
    tau = -Ts/log(rho);
    pr(' %-7s %.4f  %+7.3f %+7.3f   %6.1f  %6.1f  %6.1f   %6.1f\n', ...
       V(i).nama, rho, real(lam{i}(imax)), imag(lam{i}(imax)), ...
       1e3*tau, 1e3*Ts*log(0.5)/log(rho), 1e3*Ts*log(0.05)/log(rho), ...
       1e3*conv{i}.t05);
end
pr('\n Kutub per varian (|lambda|, sudut, tau mode):\n');
for i = 1:nV
    pr('  %-7s', V(i).nama);
    [~,ord] = sort(abs(lam{i}),'descend');
    for j = 1:4
        l = lam{i}(ord(j));
        pr('  %.3f@%+5.1fdeg(tau %4.1f ms)', abs(l), angle(l)*180/pi, ...
           -1e3*Ts/log(abs(l)));
    end
    pr('\n');
end
pr('\n Simulasi nonlinier dari galat awal [0 0 0,3 m/s 1,0 rad/s]:\n');
pr('  varian   T50 [ms]  T95 [ms]  T99 [ms]\n');
for i = 1:nV
    pr('  %-7s  %7.1f   %7.1f   %7.1f\n', V(i).nama, ...
       1e3*conv{i}.t50, 1e3*conv{i}.t05, 1e3*conv{i}.t01);
end

pr('\n-----------------------------------------------------------------\n');
pr(' 2. LAG KE KONTROLER\n');
pr('-----------------------------------------------------------------\n');
pr(' Struktur firmware: inovasi y(k) dipakai, lalu state dipropagasi dengan\n');
pr(' u(k) yang baru diterapkan (prediktor satu langkah). Jadi estimasi yang\n');
pr(' dipakai di langkah k adalah prediksi untuk waktu k, bukan nilai k-1.\n');
pr(' Uji analitik |H(e^jwTs)V - V|/|V| (0 bila tanpa tunda fase):\n');
for i = 1:nV
    pr('   %-7s : %.2e\n', V(i).nama, lagerr(i));
end
pr(' Umur pengukuran pada estimasi yang dipakai: 1 sampel = %.0f ms.\n', 1e3*Ts);
pr(' Lag korelasi silang phidot (model cocok)     : %+.2f ms\n', 1e3*lagTrue);
pr(' Lag korelasi silang phidot (mismatch tipikal): %+.2f ms\n', 1e3*lagTyp);
pr('\n Closed-loop, x0 = 0,15 rad, umpan balik state asli vs estimasi:\n');
pr('  kasus            max|phi|  t_s 0,02   sisa |x|   RMS u\n');
pr('                    [mrad]      [s]       [mm]      [-]\n');
mt = metrik(clTrue);
pr('  state asli        %6.1f    %6.2f     %6.2f   %6.4f\n', ...
   1e3*mt.maxphi, mt.tset, 1e3*abs(clTrue.Z(1,end)), mt.rmsu);
for i = 1:nV
    me = metrik(clEst{i});
    pr('  ELO %-7s      %6.1f    %6.2f     %6.2f   %6.4f\n', ...
       V(i).nama, 1e3*me.maxphi, me.tset, 1e3*abs(clEst{i}.Z(1,end)), me.rmsu);
end
pr('\n Derau kuantisasi -> derau duty (std):\n');
for i = 1:nV
    pr('   %-7s : sigma v %.1f mm/s, sigma w %.1f mrad/s -> %.4f duty (%.1f%% u_max)\n', ...
       V(i).nama, 1e3*sigQ(i,3), 1e3*sigQ(i,4), dutyStd(i), 100*dutyStd(i));
end

pr('\n-----------------------------------------------------------------\n');
pr(' 3. KETIDAKPASTIAN PARAMETER (estimator memakai model nominal)\n');
pr('-----------------------------------------------------------------\n');
pr(' Galat tidak dapat membuat e(k) tak stabil: dinamika galat tetap\n');
pr(' (Ad - L*C) (rho < 1); mismatch hanya menjadi masukan bias delta_f.\n');
pr(' Bias tunak untuk galat model percepatan 0,1 m/s^2 atau 0,1 rad/s^2:\n');
for i = 1:nV
    pr('   %-7s : xdot %5.1f mm/s, phidot %5.1f mrad/s\n', V(i).nama, ...
       100*biasV(i), 100*biasW(i));
end
pr('\n Monte Carlo %d plant, parameter model disampel seragam pada batas\n', mcN);
pr(' ketidakpastian identifikasi (ku 5%%, beq 10%%, Fk 10%%, Jp 2%%, Bth 15%%,\n');
pr(' Tk 15%%, m 2%%, Mp 2%%, l 1%%). Plant asli nominal; loop memakai state\n');
pr(' asli sehingga yang terukur murni galat estimator.\n\n');
pr(' Baseline model cocok (kuantisasi saja): RMS xdot %.1f mm/s, RMS phidot %.1f mrad/s\n', ...
   1e3*Mbase.rms(3), 1e3*Mbase.rms(4));
pr(' Baseline tanpa kuantisasi (galat nol)  : RMS xdot %.2e mm/s, RMS phidot %.2e mrad/s\n\n', ...
   1e3*Mideal.rms(3), 1e3*Mideal.rms(4));
pr('                  median      p95       maks\n');
pr(' RMS galat xdot  %6.1f    %6.1f    %6.1f  mm/s\n', ...
   1e3*median(Mc.rms_v), 1e3*prctile(Mc.rms_v,95), 1e3*max(Mc.rms_v));
pr(' RMS galat phidot%6.1f    %6.1f    %6.1f  mrad/s\n', ...
   1e3*median(Mc.rms_w), 1e3*prctile(Mc.rms_w,95), 1e3*max(Mc.rms_w));
pr(' maks galat phidot %6.1f   %6.1f    %6.1f  mrad/s\n', ...
   1e3*median(Mc.max_w), 1e3*prctile(Mc.max_w,95), 1e3*max(Mc.max_w));
pr(' maks galat phi    %6.2f   %6.2f    %6.2f  mrad\n', ...
   1e3*median(Mc.max_phi), 1e3*prctile(Mc.max_phi,95), 1e3*max(Mc.max_phi));
pr(' Run valid        %d dari %d\n', sum(Mc.ok), mcN);
pr('\n Sapuan satu-per-satu (perubahan RMS galat phidot, mrad/s):\n');
pr(' param   -50%%     -20%%     +20%%     +50%%\n');
for p = 1:nP
    v = [NaN NaN NaN NaN];
    for j = 1:numel(OAT)
        if strcmp(OAT(j).par,par{p})
            switch OAT(j).f
                case -0.5, v(1) = 1e3*OAT(j).rms_w;
                case -0.2, v(2) = 1e3*OAT(j).rms_w;
                case  0.2, v(3) = 1e3*OAT(j).rms_w;
                case  0.5, v(4) = 1e3*OAT(j).rms_w;
            end
        end
    end
    pr(' %-5s %7.1f  %7.1f  %7.1f  %7.1f\n', par{p}, v);
end
pr('\n Sudut ekstrem semua parameter (tanda sama):\n');
pr('  kasus        RMS xdot   RMS phidot  maks phidot  maks phi\n');
pr('                 [mm/s]     [mrad/s]    [mrad/s]     [mrad]\n');
pr('  semua +batas  %6.1f     %7.1f     %7.1f     %6.2f\n', ...
   1e3*Mplus.rms(3), 1e3*Mplus.rms(4), 1e3*Mplus.maxabs(4), 1e3*Mplus.maxabs(2));
pr('  semua -batas  %6.1f     %7.1f     %7.1f     %6.2f\n', ...
   1e3*Mminus.rms(3), 1e3*Mminus.rms(4), 1e3*Mminus.maxabs(4), 1e3*Mminus.maxabs(2));
pr('\n Konsekuensi closed-loop bila estimasi dipakai di loop (x0 = 0,15 rad):\n');
pr('  kasus        max|phi|  sisa |x|   RMS u  stabil\n');
pr('                [mrad]      [mm]      [-]\n');
pr('  nominal       %6.1f    %6.2f   %6.4f   ya\n', ...
   1e3*metrik(clEst{1}).maxphi, 1e3*abs(clEst{1}.Z(1,end)), metrik(clEst{1}).rmsu);
pr('  +batas        %6.1f    %6.2f   %6.4f   %s\n', ...
   1e3*MclP.maxphi, 1e3*abs(Cplus.Z(1,end)), MclP.rmsu, ya_tidak(all(isfinite(Cplus.Z(:,end)))));
pr('  -batas        %6.1f    %6.2f   %6.4f   %s\n', ...
   1e3*MclM.maxphi, 1e3*abs(Cminus.Z(1,end)), MclM.rmsu, ya_tidak(all(isfinite(Cminus.Z(:,end)))));
fclose(fid);

save(fullfile(outDir,'analisis_elo.mat'),'P','cfg','V','L','G','lam','K', ...
     'conv','lagerr','lagTrue','lagTyp','Mc','OAT','Mplus','Mminus', ...
     'MclP','MclM','sigQ','dutyStd','Gdc','nrmGdc','biasV','biasW', ...
     'Mbase','Mideal');

% ------------------------------------------------------------- gambar
fig = figure('Color','w','Position',[100 100 980 680]);
subplot(2,2,1); hold on; grid on;
cols = lines(nV);
for i = 1:nV
    semilogy(1e3*conv{i}.t, conv{i}.nrm, 'Color',cols(i,:), 'LineWidth',1.4);
end
for i = 1:nV
    rho = max(abs(lam{i}));
    semilogy(1e3*conv{i}.t, rho.^(conv{i}.t/Ts), '--', 'Color',cols(i,:));
end
set(gca,'YScale','log'); xlabel('waktu [ms]');
ylabel('||e|| / ||e(0)||');
nm = {V.nama};
lg = [nm, cellfun(@(s) [s ' (\rho^k)'], nm, 'UniformOutput',false)];
legend(lg,'Location','northeast');
title('Konvergensi galat estimasi');
ylim([1e-3 1]);

subplot(2,2,2); hold on; grid on;
plot(1e3*clEst{1}.t, 1e3*clEst{1}.Z(2,:), 'k', 'LineWidth',1.2);
plot(1e3*clEst{1}.t, 1e3*clEst{1}.ZH(2,:), '--', 'Color',cols(1,:));
xlabel('waktu [ms]'); ylabel('\phi [mrad]');
legend('asli','estimasi ELO baku');
title('Pelacakan sudut (model cocok)');

subplot(2,2,3); hold on; grid on;
ew = clTyp.ZH(4,:) - clTyp.Z(4,:);
ew = sqrt(movmean(ew.^2,25));
plot(1e3*clTyp.t, 1e3*ew, 'Color',cols(2,:), 'LineWidth',1.2);
xlabel('waktu [ms]'); ylabel('RMS bergerak galat \phi̇ [mrad/s] (25 sampel)');
title('Galat kecepatan sudut, mismatch tipikal');

subplot(2,2,4); hold on; grid on;
histogram(1e3*Mc.rms_w, 15, 'FaceColor',cols(1,:));
xlabel('RMS galat \phi̇ [mrad/s]'); ylabel('jumlah plant');
title(sprintf('Monte Carlo %d plant (batas identifikasi)',mcN));
exportgraphics(fig, fullfile(outDir,'analisis_elo.png'), 'Resolution',150);
close(fig);

fprintf('analisis_elo: selesai.\n');
fprintf('  laporan: %s\n', fullfile(outDir,'analisis_elo.txt'));

% =========================================================================
function Pm = ubah_param(P,par,f)
%UBAH_PARAM Kembalikan parameter_plant dengan sebagian parameter diskalakan.
if isscalar(f) && ~isscalar(par), f = f*ones(size(par)); end
argin = {};
for j = 1:numel(par)
    argin{end+1} = par{j};              %#ok<AGROW>
    argin{end+1} = P.(par{j})*(1+f(j)); %#ok<AGROW>
end
Pm = parameter_plant(argin{:});
end

function q = quantv(v,scale,on)
%QUANTV Kuantisasi encoder (pembulatan ke count terdekat).
if on, q = round(v/scale)*scale; else, q = v; end
end

function R = sim_elo(Ptrue,Pmod,L,K,cfg,z0,Tend,ctrlSrc,estOn,quant)
%SIM_ELO Satu run diskret identik urutan langkah firmware.
Ts = cfg.Ts; Pff = cfg.Pff;
n  = round(Tend/Ts);
z  = z0(:);
zh = [quantv(z(1),cfg.xpc,quant); wrap_pi(quantv(z(2),cfg.thpc,quant)); 0; 0];
Z  = zeros(4,n+1); ZH = zeros(4,n+1); U = zeros(1,n);
Z(:,1) = z; ZH(:,1) = zh;
for k = 1:n
    yx  = quantv(z(1),cfg.xpc,quant);
    yph = wrap_pi(quantv(z(2),cfg.thpc,quant));
    if strcmp(ctrlSrc,'est'), zc = zh; else, zc = z; end
    u = -K*zc;
    u = u + (Pff.Fk/Pff.ku)*tanh(zc(3)/Pff.vs) + (Pff.beq/Pff.ku)*zc(3);
    u = min(max(u,-1),1);
    z = rk4_prop(z,u,Ptrue,Ts,2);
    if estOn
        innov = [yx - zh(1); wrap_pi(yph - zh(2))];
        zh = rk4_prop(zh,u,Pmod,Ts,2) + L*innov;
        zh(2) = wrap_pi(zh(2));
    else
        zh = z;
    end
    Z(:,k+1) = z; ZH(:,k+1) = zh; U(k) = u;
end
R = struct('t',(0:n)*Ts,'Z',Z,'ZH',ZH,'U',[U U(end)]);
end

function R = sim_open(P,L,cfg,z0,zh0,Tend)
%SIM_OPEN Plant dan observer tanpa umpan balik (u = 0), model cocok.
Ts = cfg.Ts; n = round(Tend/Ts);
z = z0(:); zh = zh0(:);
Z = zeros(4,n+1); ZH = zeros(4,n+1);
Z(:,1) = z; ZH(:,1) = zh;
for k = 1:n
    yx = z(1); yph = z(2);
    z = rk4_prop(z,0,P,Ts,2);
    innov = [yx - zh(1); wrap_pi(yph - zh(2))];
    zh = rk4_prop(zh,0,P,Ts,2) + L*innov;
    zh(2) = wrap_pi(zh(2));
    Z(:,k+1) = z; ZH(:,k+1) = zh;
end
R = struct('t',(0:n)*Ts,'Z',Z,'ZH',ZH);
end

function M = metrik(R)
%METRIK Galat estimator dan ringkasan closed-loop.
E = R.ZH - R.Z;
E(2,:) = wrap_pi(E(2,:));
idx = R.t > 0.3;
M.rms    = sqrt(mean(E(:,idx).^2,2));
M.maxabs = max(abs(E(:,idx)),[],2);
phi = R.Z(2,:);
M.maxphi = max(abs(phi(2:end)));
M.tset = NaN;
bad = find(abs(phi) > 0.02, 1, 'last');
if ~isempty(bad), M.tset = R.t(bad); end
M.rmsu = sqrt(mean(R.U.^2));
end

function t = first_below(tv,y,thr)
%FIRST_BELOW Waktu pertama y turun di bawah ambang.
k = find(y < thr, 1, 'first');
if isempty(k), t = NaN; else, t = tv(k); end
end

function d = lag_ms(a,b,Ts)
%LAG_MS Tunda b terhadap a dari puncak korelasi silang (interpolasi parabol).
a = a(:) - mean(a); b = b(:) - mean(b);
maxLag = 25;
c = zeros(1,2*maxLag+1);
for j = -maxLag:maxLag
    if j >= 0
        u = a(1:end-j); v = b(1+j:end);
    else
        u = a(1-j:end); v = b(1:end+j);
    end
    c(j+maxLag+1) = (u.'*v)/(norm(u)*norm(v)+eps);
end
[~,im] = max(c);
if im > 1 && im < numel(c)
    y0 = c(im-1); y1 = c(im); y2 = c(im+1);
    den = y0 - 2*y1 + y2;
    if abs(den) > eps, off = 0.5*(y0-y2)/den; else, off = 0; end
else
    off = 0;
end
d = (im - maxLag - 1 + off)*Ts;
end

function s = ya_tidak(tf)
%YA_TIDAK Teks status stabil.
if tf, s = 'ya'; else, s = 'tidak'; end
end
