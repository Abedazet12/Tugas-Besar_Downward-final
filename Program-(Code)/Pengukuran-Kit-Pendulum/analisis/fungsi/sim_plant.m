function [Z, dZ] = sim_plant(p, u, fs, z0, opsi)
%SIM_PLANT Simulasi plant terkopel penuh (Protokol rev3.0 Pers. 1-9).
%
%   [Z, dZ] = sim_plant(p, u, fs, z0, opsi)
%     p    : struct parameter (lihat bawah)
%     u    : N x 1 atau N x R duty (ZOH, boleh berdelay)
%     fs   : laju cuplik [Hz]
%     z0   : 4 x R keadaan awal [x; th; vx; om]
%     opsi : .taud [s], .model ('M1'/'M2'), .stik (bool), .bebas (bool)
%   Z    : N x 4 x R keadaan;  dZ : N x R percepatan cart [m/s^2]
%
%   Medan p: Mp, m, l, Jp, ku, beq, bx, Fk, Fs, vst, vs, bth, Tk, b2, mgl, ws
%
%   Konvensi: theta dari vertikal bawah; Fa = ku u bekerja ke +x.
%       Mp xddot - ml cos(phi) phiddot = h1,   phi = theta - pi
%      -ml cos(phi) xddot + Jp phiddot = h2
%   Ditulis dengan theta langsung (cos(phi) = -cos(theta), sin(phi) = -sin(theta)):
%       Mp xddot + ml cos(th) thddot = Fa - beq xdot - Fd + ml sin(th) om^2
%       ml cos(th) xddot + Jp thddot = -bth om - Td - mgl sin(th)
%
%   Dipakai untuk validasi model final dan untuk analisis linearisasi;
%   fitting dilakukan pada uji terpisah (T1-T6) sesuai Protokol 2.7.

R  = size(u, 2);
N  = size(u, 1);
if nargin < 5, opsi = struct(); end
if ~isfield(opsi, 'taud'),  opsi.taud  = 0;   end
if ~isfield(opsi, 'model'), opsi.model = 'M1'; end
if ~isfield(opsi, 'stik'),  opsi.stik  = false; end

nd = round(opsi.taud * fs);
if nd > 0 && nd < N
    u = [zeros(nd, R); u(1:N-nd, :)];
end

h = 1/fs;
m2 = strcmpi(opsi.model, 'M2');
bx = 0; if isfield(p, 'bx'), bx = p.bx; end
b2 = 0; if isfield(p, 'b2'), b2 = p.b2; end
vst = 0; if isfield(p, 'vst'), vst = p.vst; end

Z  = zeros(N, 4, R);
dZ = zeros(N, R);

z = z0;
Z(1, :, :) = reshape(z, [1 4 R]);

for k = 1:N-1
    uk = u(k, :);
    bk = p.beq * ones(1, R);
    bk(abs(uk) < 1e-12) = bx;

    k1 = turunan(z,               uk, bk, p, m2, vst, b2);
    k2 = turunan(z + 0.5*h*k1,    uk, bk, p, m2, vst, b2);
    k3 = turunan(z + 0.5*h*k2,    uk, bk, p, m2, vst, b2);
    k4 = turunan(z + h*k3,        uk, bk, p, m2, vst, b2);

    z = z + (h/6) * (k1 + 2*k2 + 2*k3 + k4);

    if opsi.stik
        % cart tertahan bila gaya di bawah Fs dan cart (hampir) diam
        F = p.ku * uk;
        tahan = (abs(z(3, :)) < 1e-9) & (abs(F) <= p.Fs);
        if any(tahan)
            z(3, tahan) = 0;
            z(4, tahan) = z(4, tahan);   % pendulum tetap berayun
        end
    end

    Z(k+1, :, :) = reshape(z, [1 4 R]);
    dZ(k+1, :)  = k1(3, :);
end
end


% ======================================================================
function dz = turunan(z, uk, bk, p, m2, vst, b2)
%TURUNAN Turunan keadaan [x; th; vx; om].
x  = z(1, :); th = z(2, :); vx = z(3, :); om = z(4, :);   %#ok<NASGU>

F  = p.ku * uk;
tt = tanh(vx ./ p.vs);
if m2
    Fd = (p.Fk + (p.Fs - p.Fk) .* exp(-(vx ./ vst).^2)) .* tt;
else
    Fd = p.Fk .* tt;
end
Td = p.Tk * tanh(om ./ p.ws) + b2 .* om .* abs(om);

c   = p.ml * cos(th);
h1  = F - bk .* vx - Fd + p.ml * sin(th) .* om.^2;
h2  = -p.bth .* om - Td - p.mgl * sin(th);
Del = p.Mp * p.Jp - c.^2;

dz = [vx;
      om;
      (p.Jp * h1 - c .* h2) ./ Del;
      (p.Mp * h2 - c .* h1) ./ Del];
end
