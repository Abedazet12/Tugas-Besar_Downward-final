function [P,cfg,G,V] = st_params()
%ST_PARAMS Parameter untuk varian plant dengan gesek statik (stiction).
%
%   [P,cfg,G,V] = ST_PARAMS()
%
%   Varian plant dibuat TERPISAH dari model nominal. Berkas sw_params.m,
%   sw_deriv.m, dan seluruh berkas desain di Matlab/swingup/ tidak diubah:
%   fungsi ini memuat parameter nominal apa adanya lalu menambahkan
%   parameter gesek statik. Model nominal tetap menjadi model desain.
%
%   Model gesek cart pada varian ini adalah model lengket-lepas (stick-slip):
%     - cabang LENGKET : |xdot| < vStick dan gaya yang harus disediakan
%                        lantai masih <= Fs. Cart tidak bergerak (xddot = 0)
%                        dan pendulum berayun pada poros yang terkunci.
%     - cabang LEPAS   : cart bergerak; gesek mengikuti hukum kinetik
%                        Fk*tanh(xdot/vs) seperti model nominal.
%   Gaya yang harus disediakan lantai untuk menahan cart (persamaan 11
%   bagian 9 laporan):
%     F_req = ku*u - ml*sin(phi)*phidot^2 + ml*cos(phi)*phi_dd_lock
%     phi_dd_lock = (-Bth*phidot - Tk*tanh(phidot/ws) + mgl*sin(phi))/Jp
%
%   Keluaran:
%     P   : parameter plant nominal + field varian (P.Fs efektif, P.slip, ...)
%     cfg : setelan simulasi dan ambang handover (tidak diubah)
%     G   : gain kontroler terpilih (tidak diubah)
%     V   : setelan varian plant

here = fileparts(mfilename('fullpath'));
if isempty(here), here = pwd; end
up = fileparts(here);                 % Matlab/swingup
if exist(up,'dir'), addpath(up); end

[P,cfg,G] = sw_params();

%% Setelan varian plant (gesek statik)
V            = struct();
V.FsNom      = P.Fs;      % dari sw_params (rev4: 2,105 N), tidak difit ulang
V.FsScale    = 1.0;       % pengali Fs untuk sapuan; 0 = plant nominal
V.vStick     = 1e-4;      % ambang |xdot| untuk status lengket [m/s]
V.slip       = 'kinetic'; % 'kinetic' | 'stribeck'  (cabang lepas)
V.vsStrib    = 0.020;     % lebar transisi Stribeck [m/s]
V.Fs         = V.FsScale*V.FsNom;

% Besaran turunan yang dipakai sebagai ambang pada laporan
V.u0         = V.Fs/P.ku;                       % duty breakaway tanpa FF
V.uBreakFF   = max(V.Fs - P.Fk,0)/P.ku;         % duty breakaway dengan FF Coulomb

% Field varian dimasukkan ke P supaya fungsi plant cukup menerima P
P.Fs      = V.Fs;
P.FsNom   = V.FsNom;
P.vStick  = V.vStick;
P.slip    = V.slip;
P.vsStrib = V.vsStrib;
end
