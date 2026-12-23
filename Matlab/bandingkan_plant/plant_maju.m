function z = plant_maju(z, u, P, Ts, nsub)
%PLANT_MAJU Majukan state plant satu periode kendali (RK4 + kondisi stik).
%
%   z = PLANT_MAJU(z, u, P, Ts, nsub)
%
%   z   : 4 x 1 keadaan [x; phi; xdot; phidot], phi = 0 saat tegak
%   u   : duty (skalar), gaya aktuator F = ku*u
%   P   : parameter plant; medan yang dipakai:
%         Mp, ml, Jp, mgl, m, ku, beq, Fk, vs, Bth, Tk, ws
%         opsional: bx (default beq), Fs, stik (default false), b2 (default 0),
%                   vst (default [] = tanpa Stribeck), taud (default 0)
%   Ts  : periode kendali [s]; nsub : jumlah sub-langkah RK4
%
%   Model sama dengan plant_deriv.m (Pers. 1-9 protokol) DITAMBAH dua hal
%   yang dipakai hasil fitting rev3.0:
%     - redaman cart b_x saat |u| = 0 (Pers. 15), beq saat duty aktif;
%     - kondisi stik (Pers. 181-182): cart tertahan bila |ku*u| <= Fs dan
%       cart diam; pendulum tetap berayun terhadap pivot diam.
%   Bila P.stik = false, hasilnya identik dengan plant_deriv.m.

if ~isfield(P, 'stik') || isempty(P.stik), P.stik = false;   end
if ~isfield(P, 'bx')   || isempty(P.bx),   P.bx   = P.beq;   end
if ~isfield(P, 'b2')   || isempty(P.b2),   P.b2   = 0;       end
if ~isfield(P, 'Fs')   || isempty(P.Fs),   P.Fs   = 0;       end
if ~isfield(P, 'vst'),                     P.vst  = [];      end
if ~isfield(P, 'taud') || isempty(P.taud), P.taud = 0;       end

% tunda aktuator: pergeseran dilakukan pemanggil (ZOH), di sini hanya
% peringatan agar tidak senyap
if P.taud > 0 && Ts > 0
    % tunda sub-sampel tidak dimodelkan di sini (nilai fitting 0)
end

h = Ts / nsub;
for i = 1:nsub
    % kondisi stik diperiksa pada awal tiap sub-langkah
    tertahan = P.stik && abs(P.ku*u) <= P.Fs && abs(z(3)) < 1e-9;
    if tertahan
        k1 = d_poros(z,          P);
        k2 = d_poros(z + 0.5*h*k1, P);
        k3 = d_poros(z + 0.5*h*k2, P);
        k4 = d_poros(z + h*k3,     P);
    else
        k1 = d_penuh(z,          u, P);
        k2 = d_penuh(z + 0.5*h*k1, u, P);
        k3 = d_penuh(z + 0.5*h*k2, u, P);
        k4 = d_penuh(z + h*k3,     u, P);
    end
    zn = z + (h/6)*(k1 + 2*k2 + 2*k3 + k4);

    % kecepatan cart berbalik tanda sementara gaya di bawah Fs -> menempel
    if P.stik && ~tertahan && abs(P.ku*u) <= P.Fs && z(3) ~= 0 && ...
            sign(zn(3)) ~= sign(z(3))
        zn(3) = 0;
    end
    z = zn;
end
end


% ======================================================================
function dz = d_penuh(z, u, P)
%D_PENUH Dinamika terkopel penuh (sama dengan plant_deriv.m + bx + b2).
phi = z(2); v = z(3); w = z(4);
c = cos(phi); s = sin(phi);

Ff = gesek_cart(v, P);
Fp = gesek_poros(w, P);
if abs(u) < 1e-12
    bc = P.bx;
else
    bc = P.beq;
end

h1 = P.ku*u - bc*v - Ff - P.ml*s.*w.^2;
h2 = -P.Bth*w - Fp + P.mgl*s;
D12 = -P.ml*c;
detD = P.Mp*P.Jp - D12.^2;

dz = [v; w; ...
      (h1*P.Jp - D12.*h2)./detD; ...
      (P.Mp*h2 - h1.*D12)./detD];
end


% ======================================================================
function dz = d_poros(z, P)
%D_POROS Pendulum dengan pivot diam (dipakai saat cart tertahan stik).
w = z(4);
dz = [0; w; 0; (-P.Bth*w - gesek_poros(w, P) + P.mgl*sin(z(2)))/P.Jp];
end


% ======================================================================
function F = gesek_cart(v, P)
%GESEK_CART Gesek cart: Coulomb tanh, opsional + Stribeck (model M2).
t = tanh(v / P.vs);
if ~isempty(P.vst)
    F = (P.Fk + (P.Fs - P.Fk).*exp(-(v./P.vst).^2)) .* t;
else
    F = P.Fk .* t;
end
end


% ======================================================================
function T = gesek_poros(w, P)
%GESEK_POROS Gesek poros: kering tanh + redaman kuadratik b2 (Pers. 9).
T = P.Tk*tanh(w / P.ws) + P.b2*w.*abs(w);
end
