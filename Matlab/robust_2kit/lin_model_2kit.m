function [A,B] = lin_model_2kit(P)
%LIN_MODEL_2KIT Model linear pendulum-cart di tegak untuk parameter kit.
%
%   [A,B] = LIN_MODEL_2KIT(P)
%
%   Konvensi: phi = 0 saat tegak, z = [x; phi; xdot; phidot], u = duty.
%   Gesek Coulomb (Fk, Tk) tidak dilinearisasi (dihilangkan); yang tersisa
%   hanya redaman viskos beq (cart) dan Bth (poros). Sama dengan
%   Matlab/bersama/lin_model.m.

D = P.Delta;
A = [0  0              1                0;
     0  0              0                1;
     0  P.ml*P.mgl/D   -P.Jp*P.beq/D   -P.ml*P.Bth/D;
     0  P.Mp*P.mgl/D   -P.ml*P.beq/D   -P.Mp*P.Bth/D];
B = [0; 0; P.Jp*P.ku/D; P.ml*P.ku/D];
end
