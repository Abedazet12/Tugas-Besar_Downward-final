%DESAIN_SWINGUP_2KIT Sapuan ulang gain hukum swing-up pada plant hasil fit.
%
%   Tahapan (semua simulasi memakai kontroler_2kit, pengukuran terkuantisasi,
%   estimator beda hingga, Ts 2 ms, nsub 2):
%     [0] pangkal: gain lama pada plant fit (menunjukkan masalahnya) dan
%         gain baru pada plant fit
%     [1] sapuan kasar di KIT 2 saja (kit terlemah, otoritas terendah):
%         aPump x kp x ke. Ukuran: phiMin (sudut terdekat ke tegak)
%     [2] sapuan halus 3 kandidat terbaik pada KEDUA kit + penyaringan:
%         kit3 wajib handover semua kondisi awal
%     [3] sapuan satu-parameter di sekitar gain terpilih (kedua kit)
%     [4] ambang skala gesek kit2: pada skala berapa handover tercapai
%
%   Keluaran: hasil/desain_swingup_2kit.mat, .txt, .json
%   Jalankan:  desain_swingup_2kit   (setelah desain_lqr_2kit)

clear; close all; clc;

here = fileparts(mfilename('fullpath'));
if isempty(here), here = pwd; end
mRoot = fileparts(here);                       % folder Matlab (versi awal)
addpath(here);
addpath(mRoot);                                % parameter_plant/gain_swingup lama
outDir = fullfile(here,'hasil');
if ~exist(outDir,'dir'), mkdir(outDir); end

[V, Pn] = parameter_plant_2kit('stik',false);
H  = syarat_2kit();
Ts = 2e-3; nsub = 2; Tmax = 14;
[Gbaru, K] = gain_2kit();

S0 = load(fullfile(mRoot,'lqr','hasil','desain_lqr.mat'));
K_lama = S0.K;
P_lama = parameter_plant();
G_lama = gain_swingup();

th0 = [-10 -5 0 5 10]*pi/180;
Z0  = [zeros(1,5); th0-pi; zeros(1,5); zeros(1,5)];
Z0  = [Z0, [0;-pi+0.02;0;0.30], [0;-pi-0.02;0;-0.30], ...
           [0.030;-pi;0;0], [-0.030;-pi;0;0]];
icC = [3 6 9];        % 3 kondisi awal untuk sapuan (0 deg, +0.02, x=-0.03)
nICc = numel(icC);

opts = struct('Tmax',Tmax,'nsub',nsub,'Ts',Ts);

% ============================================================ [0] PANGKAL
kaso = { 'gain lama / Pnom lama', G_lama, P_lama, K_lama; ...
         'gain lama / Pnom baru', G_lama, Pn,     K;      ...
         'gain baru / Pnom baru', Gbaru,  Pn,     K       };
fprintf('[0] PANGKAL\n');
pangk = struct('nama',{},'kit2',{},'kit3',{});
for i = 1:size(kaso,1)
    G = kaso{i,2}; Pm = kaso{i,3}; Ki = kaso{i,4};
    r2 = ringkas(G,V(1).P,Pm,H,Ki,Z0(:,icC),opts);
    r3 = ringkas(G,V(2).P,Pm,H,Ki,Z0(:,icC),opts);
    pangk(end+1) = struct('nama',kaso{i,1},'kit2',r2,'kit3',r3); %#ok<SAGROW>
    fprintf('  %-22s kit2 hand %d/%d phiMin %5.1f | kit3 hand %d/%d tMed %5.2f\n', ...
        kaso{i,1}, r2(1), nICc, 180/pi*r2(3), r3(1), nICc, r3(5));
end

% ======================================================= [1] SAPUAN KASAR
% Kit 2 saja: aPump x kp x ke. aPump dibatasi otoritas bersih kit2
% (a_net1 = 4,65 m/s^2) dan referensi tak boleh jenuh (aPump < wRef^2*xRefMax
% akan mematikan pompa, jadi dipakai wRef 2,5 dan xRefMax 0,08 seperti awal).
aPL = [2.0 2.5 3.0 3.5];
kpL = [60 90 120];
keL = [8 12];
n1  = numel(aPL)*numel(kpL)*numel(keL);
sap1 = struct('aPump',{},'kp',{},'ke',{},'nHand',{},'phiMin',{}, ...
              'maxX',{},'Etrue',{},'uSat',{});
fprintf('\n[1] SAPUAN KASAR kit2: %d kombinasi\n', n1);
for a = aPL
    for kp = kpL
        for ke = keL
            G = Gbaru; G.aPump = a; G.kp = kp; G.ke = ke;
            G.kd = 2*G.zRef*sqrt(kp/Pn.B3);      % aturan desain zeta zRef
            r = ringkas(G,V(1).P,Pn,H,K,Z0(:,icC),opts);
            sap1(end+1) = struct('aPump',a,'kp',kp,'ke',ke,'nHand',r(1), ...
                'phiMin',r(3),'maxX',r(4),'Etrue',r(6),'uSat',r(7)); %#ok<SAGROW>
        end
    end
end
fprintf('  aPump  kp   ke  | hand  phiMin  Etrue  sat%%\n');
for i = 1:numel(sap1)
    fprintf('  %5.1f %4d %4d | %4d  %6.1f  %5.2f  %3.0f\n', sap1(i).aPump, ...
        sap1(i).kp, sap1(i).ke, sap1(i).nHand, 180/pi*sap1(i).phiMin, ...
        sap1(i).Etrue, 100*sap1(i).uSat);
end

% ======================================================== [2] SAPUAN HALUS
% 3 kandidat terbaik (phiMin terkecil) lalu tetangga aPump/kp, dinilai pada
% KEDUA kit dengan 6 kondisi awal.
[~,ord] = sort([sap1.phiMin]);
sap2 = struct('aPump',{},'kp',{},'ke',{},'h2',{},'p2',{},'h3',{},'t3',{},'x3',{});
for i = 1:3
    s = sap1(ord(i));
    for da = [-0.25 0 0.25]
        for dk = [-30 0 30]
            a = s.aPump + da; kp = s.kp + dk;
            if a < 1.5 || a > 4.0 || kp < 30 || kp > 200, continue; end
            G = Gbaru; G.aPump = a; G.kp = kp; G.ke = s.ke;
            G.kd = 2*G.zRef*sqrt(kp/Pn.B3);
            r2 = ringkas(G,V(1).P,Pn,H,K,Z0(:,1:6),opts);
            r3 = ringkas(G,V(2).P,Pn,H,K,Z0(:,1:6),opts);
            sap2(end+1) = struct('aPump',a,'kp',kp,'ke',s.ke,'h2',r2(1), ...
                'p2',r2(3),'h3',r3(1),'t3',r3(5),'x3',r3(4)); %#ok<SAGROW>
        end
    end
end
% aturan pilih: kit3 wajib handover 6/6, lalu phiMin kit2 terkecil,
% lalu ekskursi cart kit3 terkecil.
layak = [sap2.h3] == 6;
if ~any(layak)
    warning('desain_swingup_2kit:TidakLayak', ...
        'Tidak ada kandidat yang membuat kit3 handover 6/6; dipakai kit3 terbaik.');
    [~,i2] = max([sap2.h3]);
else
    idx = find(layak);
    [~,j] = sortrows([[sap2(idx).p2]', [sap2(idx).x3]']);
    i2 = idx(j(1));
end
Gsel = Gbaru; Gsel.aPump = sap2(i2).aPump; Gsel.kp = sap2(i2).kp; ...
Gsel.ke = sap2(i2).ke; Gsel.kd = 2*Gsel.zRef*sqrt(Gsel.kp/Pn.B3);
fprintf('\n[2] SAPUAN HALUS: %d kandidat, layak (kit3 6/6) %d\n', ...
    numel(sap2), nnz(layak));
fprintf('  terpilih: aPump %.2f kp %.0f kd %.2f ke %.0f (kit2 phiMin %.1f deg)\n', ...
    Gsel.aPump, Gsel.kp, Gsel.kd, Gsel.ke, 180/pi*sap2(i2).p2);

% =================================================== [3] SAPUAN SATU-PARAM
uji = { 'ke',[8 12 16]; 'ki',[0 0.05 0.15]; 'aPump',[2.75 3.0 3.25]; ...
        'wRef',[2.0 2.5 3.0]; 'xRefMax',[0.07 0.08 0.09]; ...
        'kp',[90 120 150]; 'zRef',[0.5 0.7 0.9]; 'ffGain',[0.9 1.0]; ...
        'uKick',[0.85 1.0]; 'Tramp',[0.2 0.4]};
sap3 = struct('param',{},'nilai',{},'h2',{},'p2',{},'h3',{},'x2',{},'x3',{});
fprintf('\n[3] SAPUAN SATU-PARAMETER\n');
for u = 1:size(uji,1)
    par = uji{u,1};
    for v = 1:numel(uji{u,2})
        G = Gsel; G.(par) = uji{u,2}(v);
        if strcmp(par,'kp'), G.kd = 2*G.zRef*sqrt(G.kp/Pn.B3); end
        r2 = ringkas(G,V(1).P,Pn,H,K,Z0(:,icC),opts);
        r3 = ringkas(G,V(2).P,Pn,H,K,Z0(:,icC),opts);
        sap3(end+1) = struct('param',par,'nilai',uji{u,2}(v),'h2',r2(1), ...
            'p2',r2(3),'h3',r3(1),'x2',r2(4),'x3',r3(4)); %#ok<SAGROW>
        fprintf('  %-8s %6.3g | kit2 hand %d phiMin %5.1f | kit3 hand %d maxX %4.0f\n', ...
            par, uji{u,2}(v), r2(1), 180/pi*r2(3), r3(1), 1e3*r3(4));
    end
end

% ================================================ [4] AMBANG SKALA GESEK
skala = [1.0 0.95 0.90 0.85 0.80 0.70];
amb = struct('skala',{},'nHand',{},'phiMin',{},'maxX',{});
for s = skala
    Pq = V(1).P;
    Pq.Fk = Pq.Fk*s; Pq.Fs = Pq.Fs*s; Pq.beq = Pq.beq*s; Pq.bx = Pq.beq;
    r = ringkas(Gsel,Pq,Pn,H,K,Z0(:,icC),opts);
    amb(end+1) = struct('skala',s,'nHand',r(1),'phiMin',r(3),'maxX',r(4)); %#ok<SAGROW>
end
iAmb = find([amb.nHand] > 0, 1, 'first');   % skala menurun: yang pertama = ambang
fprintf('\n[4] AMBANG GESEK kit2 (gain terpilih)\n');
for i = 1:numel(amb)
    fprintf('  skala %.2f | hand %d/%d  phiMin %5.1f  maxX %4.0f mm\n', ...
        amb(i).skala, amb(i).nHand, nICc, 180/pi*amb(i).phiMin, 1e3*amb(i).maxX);
end

% ================================================================= LAPORAN
fid = fopen(fullfile(outDir,'desain_swingup_2kit.txt'),'w');
pr = @(varargin) fprintf(fid,varargin{:});
pr('=================================================================\n');
pr(' DESAIN HUKUM SWING-UP SATU KONTROLER UNTUK KIT 2 DAN KIT 3\n');
pr('=================================================================\n');
pr(' Waktu      : %s\n', char(datetime('now','Format','yyyy-MM-dd HH:mm:ss')));
pr(' Plant      : parameter_plant_2kit (M1 halus, stik mati); kontroler Pn\n');
pr(' Kontroler  : kontroler_2kit (hukum sama dengan firmware), Ts %.0f ms\n', Ts*1e3);
pr(' Pengukuran : terkuantisasi (xpc %.2e m, thpc %.4f rad), EST 0\n', ...
   Pn.xpc, Pn.thpc);
pr(' Kriteria   : handover |dE|/E* <= 1%%, |phi| <= 30 deg, phi*phidot <= 0\n');
pr('=================================================================\n\n');

pr('[0] PANGKAL: GAIN LAMA vs BARU PADA PLANT HASIL FIT\n');
pr('  kasus                  kit2 hand/ok  phiMin   | kit3 hand/ok  tMed\n');
for i = 1:numel(pangk)
    r2 = pangk(i).kit2; r3 = pangk(i).kit3;
    pr('  %-22s %d/%d   %d/%d  %6.1f   | %d/%d   %d/%d  %5.2f\n', pangk(i).nama, ...
        r2(1), nICc, r2(2), nICc, 180/pi*r2(3), r3(1), nICc, r3(2), nICc, r3(5));
end
pr('\n  Catatan: kit2 TIDAK mencapai handover pada plant fit dengan gain lama\n');
pr('  maupun sesudah sapuan; yang dapat diperbaiki adalah margin energinya\n');
pr('  (phiMin turun dari %.0f deg menjadi %.0f deg = energi ambang naik dari\n', ...
   180/pi*pangk(1).kit2(3), 180/pi*pangk(3).kit2(3));
pr('  %.2f menjadi %.2f E*). Sebabnya diurai di [4] dan di README.\n\n', ...
   pangk(1).kit2(6), pangk(3).kit2(6));

pr('[1] SAPUAN KASAR (kit2, %d kondisi awal, %d kombinasi)\n', nICc, numel(sap1));
pr('  aPump  kp   ke  | hand  phiMin[deg]  Etrue  sat%%\n');
for i = 1:numel(sap1)
    pr('  %5.1f %4d %4d | %4d  %8.1f  %8.2f  %4.0f\n', sap1(i).aPump, ...
        sap1(i).kp, sap1(i).ke, sap1(i).nHand, 180/pi*sap1(i).phiMin, ...
        sap1(i).Etrue, 100*sap1(i).uSat);
end

pr('\n[2] SAPUAN HALUS (kedua kit, 6 kondisi awal, %d kandidat)\n', numel(sap2));
pr('  aPump  kp   ke  | kit2 hand phiMin | kit3 hand tMed  maxX\n');
for i = 1:numel(sap2)
    pr('  %5.2f %4d %4d | %4d      %6.1f | %4d    %5.2f %5.0f\n', sap2(i).aPump, ...
        sap2(i).kp, sap2(i).ke, sap2(i).h2, 180/pi*sap2(i).p2, sap2(i).h3, ...
        sap2(i).t3, 1e3*sap2(i).x3);
end
pr('\n  Gain terpilih: aPump %.2f, kp %.1f, kd %.2f, ke %.1f\n', ...
   Gsel.aPump, Gsel.kp, Gsel.kd, Gsel.ke);

pr('\n[3] SAPUAN SATU-PARAMETER DI SEKITAR GAIN TERPILIH\n');
pars = unique({sap3.param},'stable');
for u = 1:numel(pars)
    pr('  [%s]\n', pars{u});
    pr('    nilai    kit2 hand  phiMin   maxX  | kit3 hand  maxX\n');
    for i = find(strcmp({sap3.param},pars{u}))
        pr('    %6.3g   %4d      %6.1f  %5.0f  | %4d      %5.0f\n', sap3(i).nilai, ...
            sap3(i).h2, 180/pi*sap3(i).p2, 1e3*sap3(i).x2, sap3(i).h3, ...
            1e3*sap3(i).x3);
    end
end

pr('\n[4] AMBANG SKALA GESEK KIT2 (Fk, Fs, beq dikali skala)\n');
pr('  skala  hand/3   phiMin[deg]  maxX[mm]\n');
for i = 1:numel(amb)
    pr('  %5.2f   %d/%d     %8.1f   %7.0f\n', amb(i).skala, amb(i).nHand, ...
        nICc, 180/pi*amb(i).phiMin, 1e3*amb(i).maxX);
end
if ~isempty(iAmb)
    pr('\n  Handover kit2 tercapai pada skala gesek <= %.2f dari hasil fit,\n', ...
       amb(iAmb).skala);
    pr('  yaitu bila gesek efektif plant terkopel %.0f %% lebih rendah daripada\n', ...
       100*(1/amb(iAmb).skala - 1));
    pr('  angka hasil uji cart tanpa pendulum (Fk %.2f N, beq %.2f N.s/m).\n', ...
       V(1).P.Fk, V(1).P.beq);
end

pr('\n=================================================================\n');
pr(' RINGKASAN GAIN YANG DISERAHKAN (harus sama dengan gain_2kit.m)\n');
pr('=================================================================\n');
pr('  ke %.2f  ki %.3f  aPump %.2f  wRef %.2f  zRef %.2f\n', ...
   Gsel.ke, Gsel.ki, Gsel.aPump, Gsel.wRef, Gsel.zRef);
pr('  xRefMax %.3f  barRef %.2f  kp %.1f  kd %.2f  uSwMax %.2f\n', ...
   Gsel.xRefMax, Gsel.barRef, Gsel.kp, Gsel.kd, Gsel.uSwMax);
pr('  ffGain %.2f  ffSharp %.1f  Tramp %.2f  Tkick %.3f  uKick %.2f  IintMax %.1f\n', ...
   Gsel.ffGain, Gsel.ffSharp, Gsel.Tramp, Gsel.Tkick, Gsel.uKick, Gsel.IintMax);
fclose(fid);

save(fullfile(outDir,'desain_swingup_2kit.mat'),'Pn','V','H','Gsel','Gbaru', ...
     'G_lama','K','K_lama','pangk','sap1','sap2','sap3','amb','icC','uji');

J = struct('terpilih',Gsel,'pangkal',pangk,'sapuan_kasar',sap1, ...
           'sapuan_halus',sap2,'sapuan_satu_param',sap3,'ambang_gesek',amb);
fidj = fopen(fullfile(outDir,'desain_swingup_2kit.json'),'w');
fprintf(fidj,'%s',jsonencode(J,'PrettyPrint',true));
fclose(fidj);

fprintf('\ndesain_swingup_2kit: selesai. aPump %.2f kp %.1f kd %.2f ke %.1f\n', ...
    Gsel.aPump, Gsel.kp, Gsel.kd, Gsel.ke);
if ~isempty(iAmb)
    fprintf('  ambang gesek kit2: handover tercapai pada skala <= %.2f\n', ...
        amb(iAmb).skala);
end

% =========================================================================
function r = ringkas(G,Pplant,Pnom,H,K,Z0,opts)
%RINGKAS Ringkasan satu konfigurasi pada satu plant.
%   r = [nHand nOk phiMin maxX tMed Etrue uSat]
[R,~] = jalankan_kaskade_2kit(Pplant,Pnom,G,H,K,Z0,opts);
tT = [R.tHand];
r = [sum(~isnan(tT)), sum([R.ok]), min([R.phiMin]), max([R.maxX]), ...
     median(tT(~isnan(tT))), max([R.EfracTrue]), mean([R.uSatAll])];
if isnan(r(5)), r(5) = NaN; end
end
