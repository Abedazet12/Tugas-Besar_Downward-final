function [A,B] = lin_model(P)
%LIN_MODEL Model linear pendulum-cart di sekitar posisi tegak.
%
%   [A,B] = LIN_MODEL(P)
%
%   Konvensi: phi = 0 saat tegak, z = [x; phi; xdot; phidot], u = duty.
%   Gesekan Coulomb (Fk, Tk) TIDAK dilinearisasi (dihilangkan), sesuai
%   Penurunan_Model_Inverted_Pendulum_Cart_rev.docx bagian 7.1; yang tersisa
%   hanya redaman viskos beq (cart) dan Bth (poros).
%
%   Matriks ini dipakai untuk desain LQR dan desain observer ELO, bukan
%   untuk hukum swing-up (yang bekerja pada model nonlinier dan energi).

D = P.Delta;
A = [0  0              1                0;
     0  0              0                1;
     0  P.ml*P.mgl/D   -P.Jp*P.beq/D   -P.ml*P.Bth/D;
     0  P.Mp*P.mgl/D   -P.ml*P.beq/D   -P.Mp*P.Bth/D];
B = [0; 0; P.Jp*P.ku/D; P.ml*P.ku/D];
end
