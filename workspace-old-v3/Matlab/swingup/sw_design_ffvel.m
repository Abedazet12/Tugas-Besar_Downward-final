%% SW_DESIGN_FFVEL
% Varian feedforward berbasis KECEPATAN untuk fase swing-up.
%
% EL4031 Sistem Kendali Multivariabel - Tugas Besar Kit 2
%
% Berkas ini adalah pasangan terpisah dari sw_design.m. Hukum swing-up dan
% seluruh setelan simulasi sama persis; yang berbeda HANYA argumen kompensasi
% gesek cart pada fase swing-up:
%
%   sw_design.m      : u_ff = (Fk/ku)*tanh(k*u_su) + (beq/ku)*xdot   (tanda
%                      sinyal kendali, dokumen LQR bagian 6.3)
%   sw_design_ffvel.m: u_ff = (Fk/ku)*tanh(xdot/vs) + (beq/ku)*xdot  (kecepatan,
%                      persamaan (15) dokumen LQR)
%
% Alasan varian ini masuk akal: ELO sudah memberi estimasi kecepatan dengan
% tunda ~6 ms, sehingga keberatan dokumen 6.3 terhadap bentuk kecepatan
% (filter rata-rata 20 ms yang menambah tunda) tidak berlaku di sini.
% Konsekuensi yang harus diterima: pada xdot = 0 feedforward ikut nol, jadi
% cart baru bergerak bila |u_su| > Fk/ku = 0,394 duty (dead band yang tidak
% ada pada bentuk tanda sinyal kendali).
%
% Gain varian ini dirancang ulang dengan prosedur dan kriteria yang sama
% seperti sw_design.m (dua tahap, kriteria tabel 2 dokumen LQR), sehingga
% hasil kedua varian dapat dibandingkan langsung.
%
% Keluaran: hasil/desain_ffvel.mat, hasil/ringkasan_desain_ffvel.txt,
%   hasil/angka_desain_ffvel.json
%
% Jalankan dari folder Matlab/swingup:  matlab -batch "sw_design_ffvel"

clear; close all; clc;
here = fileparts(mfilename('fullpath'));
if isempty(here), here = pwd; end
outDir = fullfile(here,'hasil');

diaryFile = fullfile(outDir,'ringkasan_desain_ffvel.txt');
if exist(diaryFile,'file'), delete(diaryFile); end
diary(diaryFile); diary on;

[P,cfg,G0] = sw_params();
[A,B] = sw_lin(P);
[L,C,einfo] = sw_elo_design(P,cfg);
cfg.ffMode = 'vel';          % <-- satu-satunya perbedaan perancangan
cfg.ffModeBal = 'vel';

fprintf('=================================================================\n');
fprintf(' DESAIN KONTROLER SWING-UP - FEEDFORWARD BERBASIS KECEPATAN\n');
fprintf('=================================================================\n');
fprintf(' Waktu : %s\n', char(datetime('now','Format','yyyy-MM-dd HH:mm:ss')));
fprintf(' u_ff  = (Fk/ku)*tanh(xdot_hat/vs) + (beq/ku)*xdot_hat\n');
fprintf(' Dead band: cart bergerak bila |u_su| > Fk/ku = %.4f duty\n', P.Fk/P.ku);
fprintf(' ELO   : rho = %.4f, sigma_phidot = %.1f mrad/s\n', ...
    einfo.rhoUp, 1e3*einfo.sigma(4));
fprintf('=================================================================\n');

%% Kondisi awal uji (sama dengan sw_design.m)
th0 = [-10 -5 0 5 10]*pi/180;
Z0  = [zeros(1,5); th0 - pi; zeros(1,5); zeros(1,5)];
Z0  = [Z0, [0; -pi+0.02; 0; 0.30], [0; -pi-0.02; 0; -0.30], ...
           [ 0.030; -pi; 0; 0], [-0.030; -pi; 0; 0]];
NIC = size(Z0,2);

%% Tahap 1: (ke, ki)
fprintf('\n[1] TAHAP 1: gain energi (ke, ki); kc = 0.30, uSwMax = 0.60\n');
keL = [4 8 16 32];
kiL = [0.05 0.10 0.20];
kcRef = 0.30;  swRef = 0.60;
S1 = struct('ke',{},'ki',{},'ok',{},'box3',{},'maxX',{},'maxVx',{},'tMed',{});
fprintf('  %5s %6s | %6s %6s %8s %8s %7s\n','ke','ki','ok','box3','max|x|','max|vx|','tMed');
for a = 1:numel(keL)
    for b = 1:numel(kiL)
        Gt = G0; Gt.ke = keL(a); Gt.ki = kiL(b); Gt.kc = kcRef; Gt.kv = 0; Gt.uSwMax = swRef;
        E = evaluasi(P,cfg,Gt,Z0,L);
        S1(end+1) = struct('ke',keL(a),'ki',kiL(b),'ok',E.ok,'box3',E.box3, ...
            'maxX',E.maxX,'maxVx',E.maxVx,'tMed',E.tMed); %#ok<SAGROW>
        fprintf('  %5.1f %6.3f | %6.2f %6.2f %8.3f %8.3f %7.2f\n', keL(a), kiL(b), ...
            E.ok, E.box3, E.maxX, E.maxVx, E.tMed);
    end
end
i1 = pilih(S1);
G1 = G0; G1.ke = S1(i1).ke; G1.ki = S1(i1).ki; G1.kc = kcRef; G1.kv = 0; G1.uSwMax = swRef;
fprintf('  Terpilih: ke = %.2f, ki = %.3f (ok = %.2f)\n', G1.ke, G1.ki, S1(i1).ok);

%% Tahap 2: (kc, uSwMax)
fprintf('\n[2] TAHAP 2: kc dan batas duty uSwMax\n');
kcL = [0.15 0.30 0.60];
swL = [0.35 0.45 0.60];
S2 = struct('kc',{},'uSw',{},'ok',{},'box3',{},'maxX',{},'maxVx',{},'tMed',{});
fprintf('  %5s %5s | %6s %6s %8s %8s %7s\n','kc','uSw','ok','box3','max|x|','max|vx|','tMed');
for c = 1:numel(kcL)
    for d = 1:numel(swL)
        Gt = G1; Gt.kc = kcL(c); Gt.uSwMax = swL(d);
        E = evaluasi(P,cfg,Gt,Z0,L);
        S2(end+1) = struct('kc',kcL(c),'uSw',swL(d),'ok',E.ok,'box3',E.box3, ...
            'maxX',E.maxX,'maxVx',E.maxVx,'tMed',E.tMed); %#ok<SAGROW>
        fprintf('  %5.2f %5.2f | %6.2f %6.2f %8.3f %8.3f %7.2f\n', kcL(c), swL(d), ...
            E.ok, E.box3, E.maxX, E.maxVx, E.tMed);
    end
end
i2 = pilihAkhir(S2);
G = G1;  G.kc = S2(i2).kc;  G.uSwMax = S2(i2).uSw;

fprintf('\n[3] GAIN TERPILIH (varian kecepatan)\n');
fprintf('  ke = %.3f  ki = %.4f  kc = %.3f  kv = %.3f  uSwMax = %.3f\n', ...
    G.ke, G.ki, G.kc, G.kv, G.uSwMax);
E = evaluasi(P,cfg,G,Z0,L);
fprintf('  Lolos kriteria tabel 2 : %.0f%% (%d/%d)\n', 100*E.ok, round(E.ok*NIC), NIC);
fprintf('  Tiga syarat 6.1        : %.0f%%\n', 100*E.box3);
fprintf('  |x| maks / |xdot| maks : %.3f m / %.3f m/s\n', E.maxX, E.maxVx);
fprintf('  Waktu handover median  : %.2f s\n', E.tMed);

%% Simpan
D = struct();
D.tanggal = char(datetime('now','Format','yyyy-MM-dd HH:mm:ss'));
D.P = P; D.cfg = cfg; D.G = G; D.A = A; D.B = B; D.L = L; D.einfo = einfo;
D.Z0 = Z0; D.NIC = NIC; D.S1 = S1; D.S2 = S2; D.sel1 = i1; D.sel2 = i2;
D.kinerja = E; D.ffMode = 'vel';
save(fullfile(outDir,'desain_ffvel.mat'),'D');

J = struct();
J.ke = G.ke; J.ki = G.ki; J.kc = G.kc; J.kv = G.kv; J.uSwMax = G.uSwMax;
J.ffMode = 'vel';
J.s1_ke = [S1.ke]; J.s1_ki = [S1.ki]; J.s1_ok = [S1.ok]; J.s1_box3 = [S1.box3];
J.s1_tMed = [S1.tMed]; J.s1_maxX = [S1.maxX];
J.s2_kc = [S2.kc]; J.s2_uSw = [S2.uSw]; J.s2_ok = [S2.ok]; J.s2_tMed = [S2.tMed];
J.ok = E.ok; J.box3 = E.box3; J.box4 = E.box4; J.maxX = E.maxX;
J.maxVx = E.maxVx; J.tMed = E.tMed;
J.deadBand = P.Fk/P.ku;
fid = fopen(fullfile(outDir,'angka_desain_ffvel.json'),'w');
fprintf(fid,'%s',jsonencode(J)); fclose(fid);

fprintf('\nBerkas: %s\n', outDir);
diary off;


%% =====================================================================
function E = evaluasi(P,cfg,G,Z0,L)
opt = struct('Tmax',cfg.TswMax+cfg.Tend,'elo',true,'L',L,'trigger',true, ...
             'kick',true,'ff',cfg.ffMode);
R = sw_sim_core(P,cfg,G,Z0,opt);
m = R.trig;
E.ok   = mean(R.ok);
E.box3 = mean(~isnan(R.tBox3));
E.box4 = mean(~isnan(R.tBoxAll));
if any(m)
    E.tMed  = median(R.tTrig(m));
    E.maxX  = max(abs(R.xTrig(m)));
    E.maxVx = max(abs(R.vTrig(m)));
else
    E.tMed = NaN;  E.maxX = NaN;  E.maxVx = NaN;
end
end

function i = pilih(S)
ok = [S.ok];  mx = [S.maxX];
best = max(ok);
c = find(abs(ok - best) < 1e-9);
mx(~isfinite(mx)) = 1e3;
[~,i0] = min(mx(c));
i = c(i0);
end

function i = pilihAkhir(S)
ok = [S.ok];  tm = [S.tMed];
best = max(ok);
c = find(abs(ok - best) < 1e-9);
tm(~isfinite(tm)) = 1e6;
[~,i0] = min(tm(c));
i = c(i0);
end
