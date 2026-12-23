function dz = st_deriv(z,u,P,stk)
%ST_DERIV Turunan state plant varian dengan gesek statik (stick-slip).
%
%   dz = ST_DERIV(z,u,P,stk), z berukuran 4 x N, u berukuran 1 x N,
%   stk berukuran 1 x N (true = cart lengket). dz berukuran 4 x N.
%
%   Matriks massa D(phi) dan gaya poros identik dengan model nominal
%   sw_deriv.m. Yang berbeda hanya gesek cart:
%
%   Cabang LEPAS (stk = false):
%     h1 = ku*u - beq*xdot - Ff - ml*sin(phi)*phidot^2   ,  Ff = st_gesek(xdot)
%     h2 = -Bth*phidot - Tk*tanh(phidot/ws) + mgl*sin(phi)
%     [Mp, -ml*cos(phi); -ml*cos(phi), Jp] * [xddot; phi_dd] = [h1; h2]
%
%   Cabang LENGKET (stk = true):
%     xddot = 0 dan xdot = 0, sehingga baris pertama dipenuhi oleh gesek
%     statik (tidak dimodelkan sebagai gaya, tetapi sebagai kendala), dan
%     pendulum berayun pada poros terkunci:
%       Jp*phi_dd = h2  ->  phi_dd = (-Bth*phidot - Tk*tanh + mgl*sin(phi))/Jp
%     Kekuatan gesek statik yang dipakai adalah |F_req| <= Fs, lihat
%     st_advance.m.
%
%   Konvensi tanda sama dengan sw_deriv.m: phi = theta - pi, theta diukur
%   dari vertikal bawah; state z = [x; phi; xdot; phidot]; F = ku*u.

c = cos(z(2,:));
s = sin(z(2,:));
v = z(3,:);
w = z(4,:);

Ff = st_gesek(v,P);
Fp = P.Tk*tanh(w/P.ws);

D11 = P.Mp;
D12 = -P.ml*c;
D21 = D12;
D22 = P.Jp;

h1 = P.ku*u - P.beq*v - Ff - P.ml*s.*w.^2;
h2 = -P.Bth*w - Fp + P.mgl*s;

detD = D11*D22 - D12.*D21;
a1 = (h1.*D22 - D12.*h2)./detD;
a2 = (D11.*h2 - h1.*D21)./detD;

dz = [v; w; a1; a2];

if nargin > 3 && any(stk)
    k = find(stk);
    dz(1,k) = 0;              % cart lengket: posisi tetap
    dz(3,k) = 0;              % percepatan nol, ditahan gesek statik
    dz(4,k) = h2(k)/P.Jp;     % poros terkunci (xddot = 0)
end
end
