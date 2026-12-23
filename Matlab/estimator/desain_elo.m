%DESAIN_ELO Gain observer ELO untuk tiga varian (baku / cepat / halus).
%
%   Menghitung L dari parameter_plant.m dengan elo_gain.m, memeriksa radius
%   spektral dinamika galat di seluruh rentang sudut, dan menuliskan angka
%   siap-pakai untuk header firmware elo_<nama>.h.
%
%   Keluaran: Matlab/<folder>/hasil/desain_elo.mat, .txt, .json
%   Jalankan:  desain_elo

clear; close all; clc;

here   = fileparts(mfilename('fullpath'));
if isempty(here), here = pwd; end
root   = fileparts(here);          % folder Matlab
addpath(root);
addpath(fullfile(root,'bersama'), fullfile(root,'lqr'), ...
        fullfile(root,'swingup'), fullfile(root,'estimator'));
outDir = fullfile(here,'hasil');
if ~exist(outDir,'dir'), mkdir(outDir); end

P   = parameter_plant();
cfg = struct('Ts',2e-3,'xpc',P.xpc,'thpc',P.thpc);
V   = varian_elo();
nV  = numel(V);

L    = cell(1,nV);
info = cell(1,nV);
rhoA = zeros(nV,7);
phDeg = 0:30:180;
for i = 1:nV
    [L{i},info{i}] = elo_gain(P,V(i),cfg);
    for a = 1:numel(phDeg)
        J  = jac_plant(P,phDeg(a)*pi/180);
        Ad = expm(J*cfg.Ts);
        rhoA(i,a) = max(abs(eig(Ad - L{i}*[1 0 0 0; 0 1 0 0])));
    end
end

% --------------------------------------------------------------- ringkasan
fid = fopen(fullfile(outDir,'desain_elo.txt'),'w');
pr = @(varargin) fprintf(fid,varargin{:});
pr('=================================================================\n');
pr(' DESAIN OBSERVER ELO (EXTENDED LUENBERGER, GAIN TETAP)\n');
pr('=================================================================\n');
pr(' Parameter : parameter_plant.m (old-v1, sama dengan firmware)\n');
pr(' Waktu     : %s\n', char(datetime('now','Format','yyyy-MM-dd HH:mm:ss')));
pr(' Ts = %.1f ms; R = diag(xpc^2/12, thpc^2/12) = diag(%.3e, %.3e)\n', ...
   cfg.Ts*1e3, P.xpc^2/12, P.thpc^2/12);
pr(' Struktur  : zhat(k+1) = f_d(zhat(k),u(k)) + L*(y(k) - C*zhat(k))\n');
pr('=================================================================\n\n');

for i = 1:nV
    pr('[%d] VARIAN %s  (qscale = %.2f, qacc = [%.1f %.1f], kgain = %.2f)\n', ...
       i, upper(V(i).nama), V(i).qscale, V(i).qacc(1), V(i).qacc(2), V(i).kgain);
    pr('  L (baris = [x; phi; xdot; phidot], kolom = [x_meas; phi_meas])\n');
    for r = 1:4
        pr('    %+10.6f  %+10.6f\n', L{i}(r,1), L{i}(r,2));
    end
    pr('  rho(Ad-L*C) di tegak = %.4f; rentang 0..180 deg = %.4f..%.4f\n', ...
       info{i}.rhoUp, min(rhoA(i,:)), max(rhoA(i,:)));
    pr('  sigma desain Riccati  : x %.1f um, phi %.2f mrad, xdot %.1f mm/s, phidot %.1f mrad/s\n', ...
       1e6*info{i}.sigma(1), 1e3*info{i}.sigma(2), 1e3*info{i}.sigma(3), 1e3*info{i}.sigma(4));
    pr('  lantai derau kuantisasi: xdot %.1f mm/s, phidot %.1f mrad/s\n\n', ...
       1e3*info{i}.sigmaQ(3), 1e3*info{i}.sigmaQ(4));
end

pr('[4] RADIUS SPEKTRAL TERHADAP SUDUT\n');
pr('  phi [deg] %s\n', sprintf('%9d', phDeg));
for i = 1:nV
    pr('  %-8s   %s\n', V(i).nama, sprintf('%9.4f', rhoA(i,:)));
end
pr('  rho < 1 = dinamika galat lokal stabil pada sudut itu.\n');
fclose(fid);

save(fullfile(outDir,'desain_elo.mat'),'P','cfg','V','L','info','rhoA','phDeg');

J = struct();
J.Ts = cfg.Ts; J.xpc = P.xpc; J.thpc = P.thpc;
J.varian = V;
for i = 1:nV
    J.L{i} = L{i};
    J.rhoUp(i) = info{i}.rhoUp;
    J.sigmaQ{i} = info{i}.sigmaQ;
end
J.rhoA = rhoA; J.phDeg = phDeg;
fidj = fopen(fullfile(outDir,'desain_elo.json'),'w');
fprintf(fidj,'%s',jsonencode(J,'PrettyPrint',true));
fclose(fidj);

fprintf('desain_elo: selesai.\n');
for i = 1:nV
    fprintf('  %-6s rho(tegak) %.4f  sigmaQ(phidot) %.1f mrad/s\n', ...
            V(i).nama, info{i}.rhoUp, 1e3*info{i}.sigmaQ(4));
end

% -------------------------------------------------------------------------
function J = jac_plant(P,phi)
%JAC_PLANT Jacobian df/dz di z = [0; phi; 0; 0], u = 0 (complex step).
h = 1e-20;
z0 = [0; phi; 0; 0];
J = zeros(4);
for j = 1:4
    e = zeros(4,1); e(j) = 1i*h;
    J(:,j) = imag(plant_deriv(z0 + e, 0, P))/h;
end
end
