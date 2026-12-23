function dz = plant_deriv_2kit(z,u,P,bc)
%PLANT_DERIV_2KIT Dinamika halus pendulum-cart hasil fitting.
%
%   dz = PLANT_DERIV_2KIT(z,u,P)        % redaman cart = P.beq
%   dz = PLANT_DERIV_2KIT(z,u,P,bc)     % redaman cart = bc (1xN atau skalar)
%
%   z : 4 x N keadaan [x; phi; xdot; phidot] (kolom = kondisi awal)
%   u : 1 x N duty motor (skalar akan diperluas)
%   dz: turunan waktu, ukuran sama dengan z
%
%   Model M1 protokol rev3.0 (Pers. 1-9): gesek Coulomb cart Fk*tanh(v/vs),
%   gesek poros Tk*tanh(w/ws) + b2*w*|w|, redaman viskos poros Bth.
%   BENTUK fungsinya identik dengan Matlab/bersama/plant_deriv.m; nilainya
%   dari parameter_plant_2kit.
%
%   Argumen bc dipakai untuk memisahkan redaman cart saat duty aktif (beq)
%   dari saat duty nol (bx, Pers. 15); pemanggilan 3 argumen memakai beq,
%   yaitu keadaan yang dipakai kontroler (predict() di swingup_core.cpp
%   memakai bentuk halus ini).
%
%   Plant yang disimulasikan dimajukan oleh plant_2kit, yang menambahkan
%   kondisi stik (Pers. 181-182) di atas fungsi ini.

if nargin < 4 || isempty(bc), bc = P.beq; end
if isscalar(u), u = repmat(u,1,size(z,2)); end
if isfield(P,'b2') && ~isempty(P.b2), b2 = P.b2; else, b2 = 0; end
    % medan opsional: struct parameter versi awal tidak punya b2

c  = cos(z(2,:));
s  = sin(z(2,:));
v  = z(3,:);
w  = z(4,:);
Ff = P.Fk*tanh(v/P.vs);
Fp = P.Tk*tanh(w/P.ws) + b2*w.*abs(w);
D12 = -P.ml*c;

h1 = P.ku*u - bc.*v - Ff - P.ml*s.*w.^2;
h2 = -P.Bth*w - Fp + P.mgl*s;
detD = P.Mp*P.Jp - D12.^2;

dz = [v; w; ...
      (h1*P.Jp - D12.*h2)./detD; ...
      (P.Mp*h2 - h1.*D12)./detD];
end
