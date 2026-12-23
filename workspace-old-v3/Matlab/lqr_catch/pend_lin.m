function [A,B] = pend_lin(P)
%PEND_LIN Matriks state-space hasil linearisasi di sekitar upright (phi = 0).
%
%   z_dot = A z + B u, z = [x; phi; xdot; phidot], u = duty.
%   Gesekan Coulomb (Fk, Tk) tidak dilinearisasi, mengikuti dokumen
%   penurunan model bagian 7.1. Delta = Mp*Jp - (ml)^2.

D = P.Delta;
A = [0  0              1                0;
     0  0              0                1;
     0  P.ml*P.mgl/D   -P.Jp*P.beq/D   -P.ml*P.Bth/D;
     0  P.Mp*P.mgl/D   -P.ml*P.beq/D   -P.Mp*P.Bth/D];
B = [0; 0; P.Jp*P.ku/D; P.ml*P.ku/D];
end
