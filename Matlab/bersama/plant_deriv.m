function dz = plant_deriv(z,u,P)
%PLANT_DERIV Dinamika nonlinier pendulum-cart dengan gesekan tanh.
%
%   dz = PLANT_DERIV(z,u,P)
%
%   z : 4 x N keadaan [x; phi; xdot; phidot] (N >= 1; kolom = kondisi awal)
%   u : 1 x N duty motor
%   dz: turunan waktu, ukuran sama dengan z
%
%   Konvensi: theta dari vertikal bawah, phi = theta - pi;
%   gaya aktuator F = ku*u; gesekan Coulomb dihaluskan tanh dengan skala
%   vs (cart, m/s) dan ws (poros, rad/s). Sama dengan sw_deriv.m pada
%   workspace old dan dengan deriv() di swingup_core.cpp.

c  = cos(z(2,:));
s  = sin(z(2,:));
v  = z(3,:);
w  = z(4,:);
% Gesekan cart: Coulomb tanh. Bila P.vst diisi, ditambah faktor Stribeck
% (Fk + (Fs-Fk)*exp(-(v/vst)^2)), yaitu bentuk dua suku: besar di dekat v = 0
% (mendekati Fs) dan turun ke Fk saat meluncur. Rumus dan urutan faktor sama
% dengan gesek_cart() di Matlab/bandingkan_plant/plant_maju.m. Tanpa P.vst
% hasilnya identik dengan versi satu suku sebelumnya.
t  = tanh(v/P.vs);
if isfield(P, 'vst') && ~isempty(P.vst)
    Ff = (P.Fk + (P.Fs - P.Fk).*exp(-(v./P.vst).^2)) .* t;
else
    Ff = P.Fk .* t;
end
Fp = P.Tk*tanh(w/P.ws);
D12 = -P.ml*c;

h1 = P.ku*u - P.beq*v - Ff - P.ml*s.*w.^2;
h2 = -P.Bth*w - Fp + P.mgl*s;
detD = P.Mp*P.Jp - D12.^2;

dz = [v; w; ...
      (h1*P.Jp - D12.*h2)./detD; ...
      (P.Mp*h2 - h1.*D12)./detD];
end
