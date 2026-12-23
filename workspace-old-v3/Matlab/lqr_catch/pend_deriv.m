function dz = pend_deriv(z,u,P)
%PEND_DERIV Turunan state model nonlinier, tervektorisasi atas kolom.
%
%   dz = PEND_DERIV(z,u,P) dengan z berukuran 4 x N (satu keadaan per kolom)
%   dan u berukuran 1 x N (duty). Mengembalikan dz berukuran 4 x N.
%
%   D(phi) = [Mp, -ml*cos(phi); -ml*cos(phi), Jp]
%   h1     = ku*u - beq*xdot - Ff - ml*sin(phi)*phidot^2
%   h2     = -Bth*phidot - Fp + mgl*sin(phi)
%   Ff = fricScale*Fk*tanh(xdot/vs),  Fp = Tk*tanh(phidot/ws)
%
%   Vektorisasi dipakai agar sapuan ribuan kondisi awal dapat dijalankan
%   sekaligus; bentuk skalar tetap memberi hasil yang sama dengan
%   verifikasi_model_pendulum.m.

c = cos(z(2,:));
s = sin(z(2,:));
Ff = P.fricScale*P.Fk*tanh(z(3,:)/P.vs);
Fp = P.Tk*tanh(z(4,:)/P.ws);

D11 = P.Mp;
D12 = -P.ml*c;
D21 = D12;
D22 = P.Jp;

h1 = P.ku*u - P.beq*z(3,:) - Ff - P.ml*s.*z(4,:).^2;
h2 = -P.Bth*z(4,:) - Fp + P.mgl*s;

detD = D11*D22 - D12.*D21;
a1 = (h1.*D22 - D12.*h2)./detD;
a2 = (D11.*h2 - h1.*D21)./detD;

dz = [z(3,:); z(4,:); a1; a2];
end
