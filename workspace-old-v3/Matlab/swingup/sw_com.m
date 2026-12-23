function [Xc,Vc] = sw_com(z,P)
%SW_COM Posisi dan kecepatan pusat massa cart relatif titik tengah rel.
%
%   [Xc,Vc] = SW_COM(z,P), z berukuran 4 x N (satu keadaan per kolom).
%
%     Xc = x - (ml/Mp)*sin(phi)             [m]
%     Vc = xdot - (ml/Mp)*cos(phi)*phidot   [m/s]
%
%   Neraca momentum horizontal sistem cart-pendulum (gaya luar hanya
%   aktuator dan gesek rel) memberi
%
%     Mp*Xddot_c = ku*u - beq*xdot - Ff,        Mp = M + m
%
%   sehingga Xc adalah satu-satunya moda yang digerakkan aktuator secara
%   langsung (integrator ganda). Kebalikannya,
%
%     x = Xc + (ml/Mp)*sin(phi)
%
%   Jadi gerak cart terdiri dari (i) gerak pusat massa Xc yang dikendalikan
%   dan (ii) gerak (ml/Mp)*sin(phi) yang wajib mengikuti ayunan pendulum.
%   Suku kedua itulah yang membatasi |x| dari bawah: |x| <= |Xc| + ml/Mp.
Xc = z(1,:) - (P.ml/P.Mp)*sin(z(2,:));
Vc = z(3,:) - (P.ml/P.Mp)*cos(z(2,:)).*z(4,:);
end
