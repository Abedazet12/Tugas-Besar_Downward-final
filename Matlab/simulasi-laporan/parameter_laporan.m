function A = parameter_laporan()
%PARAMETER_LAPORAN Setelan simulasi yang dilaporkan pada Bagian III-B.
%
%   Plant dan pengukuran mengikuti model nominal parameter_plant.m. Kedua
%   estimator (beda hingga dan ELO baku) memakai hukum kendali, kondisi awal,
%   dan cara realisasi duty yang sama. Modulator PDM disimulasikan dengan K
%   pulsa per periode kendali; plant dimajukan untuk setiap pulsa.
%
%   Keluaran ada di Matlab/simulasi-laporan/hasil/.

akar = fileparts(fileparts(mfilename('fullpath')));
A.akar = akar;
A.folder_hasil = fullfile(akar, 'simulasi-laporan', 'hasil');
addpath(akar, fullfile(akar, 'bersama'), fullfile(akar, 'swingup'), ...
        fullfile(akar, 'estimator'));
addpath(fullfile(akar, 'alternatif-solusi-amplitudo-cart'));

A.Ts    = 2e-3;
A.nsub  = 2;
A.uMax  = 1.0;
A.fpdm  = 2000;
A.Kpdm  = round(A.fpdm * A.Ts);       % 4 pulsa per periode kendali
A.Tmax  = 14.0;                       % simulasi sistem lengkap [s]
A.TmaxBal = 6.0;                      % simulasi balance saja [s]

A.P = parameter_plant();
A.G = gain_swingup();
A.H = syarat_handover();

S = load(fullfile(akar, 'lqr', 'hasil', 'desain_lqr.mat'));
A.Klqr = S.K(:).';

E = jsondecode(fileread(fullfile(akar, 'estimator', 'hasil', 'desain_elo.json')));
A.L = reshape(E.L(1, :, :), 4, 2);    % varian baku, urutan x phi xdot phidot

% Sembilan kondisi awal sistem lengkap, sama dengan desain swing-up.
th0 = [-10 -5 0 5 10] * pi / 180;
Z0 = [zeros(1,5); th0 - pi; zeros(1,5); zeros(1,5)];
Z0 = [Z0, [0; -pi+0.02; 0; 0.30], [0; -pi-0.02; 0; -0.30], ...
            [ 0.030; -pi; 0; 0], [-0.030; -pi; 0; 0]];
A.Z0 = Z0;

% Kondisi awal balance: sudut dan posisi cart di sekitar posisi tegak.
[xx, pp] = meshgrid([-0.020 0 0.020], [-0.15 0 0.15]);
A.X0 = [reshape(xx, 1, []); reshape(pp, 1, []); zeros(2, 9)];
A.namaEst = {'FD', 'ELO'};
end
