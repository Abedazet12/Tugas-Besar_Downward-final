function [X, V] = sim_cart_batch(p, U, fs, Rlen)
%SIM_CART_BATCH Simulasi gerak cart saja untuk banyak run sekaligus.
%
%   Model (Protokol rev3.0 Pers. 15/16 dengan pendulum terlepas):
%       Mp xddot = ku u(t-taud) - beq xdot - Fd(xdot)
%   dan untuk u = 0 dipakai bx sebagai pengganti beq (Pers. 15 + 2.3).
%
%   [X, V] = sim_cart_batch(p, U, fs, Rlen)
%     p      : struct parameter (lihat di bawah)
%     U      : N x R matriks duty, tiap kolom satu run (di-pad dengan 0)
%     fs     : laju cuplik [Hz] (sama untuk semua kolom)
%     Rlen   : 1 x R panjang sah tiap run (sampel); kolom di luar itu diabaikan
%   X, V     : N x R posisi [m] dan kecepatan [m/s]; X(1,:) = 0, V(1,:) = 0
%
%   Medan p:
%     Mp, ku, beq, bx, Fk, Fs, vs   (satuan SI; bx dipakai saat |u| = 0)
%     taud   tunda aktuator [s] (dibulatkan ke sampel terdekat)
%     model  'M1' (Coulomb) atau 'M2' (Coulomb + Stribeck)
%     vst    skala Stribeck [m/s], hanya untuk M2
%     beq0   true -> beq dipakai juga saat u = 0 (tanpa pemisahan bx)
%     stik   true -> tambahkan kondisi stik (Protokol 7.1 Pers. 181-182)
%
%   Integrasi RK4 dengan langkah 1/fs dan input ZOH.

N = size(U, 1);
R = size(U, 2);
if nargin < 4 || isempty(Rlen), Rlen = N * ones(1, R); end

% --- tunda aktuator: geser duty sebesar nd sampel, isi nol di depan -------
nd = round(p.taud * fs);
if nd > 0 && nd < N
    U = [zeros(nd, R); U(1:N-nd, :)];
end

h = 1/fs;
Mp  = p.Mp;  ku = p.ku;  beq = p.beq;
Fk  = p.Fk;  Fs = p.Fs;  vs = p.vs;
m2  = isfield(p, 'model') && strcmpi(p.model, 'M2');
vst = 0; if m2 && isfield(p, 'vst'), vst = p.vst; end
bx = 0; if isfield(p, 'bx'), bx = p.bx; end
pakaiBx = true;                                  % default: pisahkan bx (Protokol 2.3)
if isfield(p, 'beq0') && p.beq0, pakaiBx = false; end
stik = isfield(p, 'stik') && p.stik;

X = zeros(N, R);
V = zeros(N, R);
x = zeros(1, R);
v = zeros(1, R);

% redaman yang berlaku per sampel: beq saat duty aktif, bx saat duty nol
if pakaiBx
    B = beq * ones(N, R);
    B(abs(U) < 1e-12) = bx;
else
    B = beq;
end

for k = 1:N-1
    uk = U(k, :);
    bk = B(k, :);
    F  = ku * uk;

    % kolom yang tertahan oleh gesek statik
    if stik
        tertahan = (abs(v) < 1e-9) & (abs(F) <= Fs);
    else
        tertahan = false(1, R);
    end

    a1 = acc(v,  F, bk, m2, vst, Mp, Fk, Fs, vs);
    v2 = v + 0.5*h*a1;
    a2 = acc(v2, F, bk, m2, vst, Mp, Fk, Fs, vs);
    v3 = v + 0.5*h*a2;
    a3 = acc(v3, F, bk, m2, vst, Mp, Fk, Fs, vs);
    v4 = v + h*a3;
    a4 = acc(v4, F, bk, m2, vst, Mp, Fk, Fs, vs);

    xn = x + (h/6) * (v + 2*v2 + 2*v3 + v4);
    vn = v + (h/6) * (a1 + 2*a2 + 2*a3 + a4);

    if stik
        % kolom yang tetap tertahan: tidak bergerak
        if any(tertahan)
            xn(tertahan) = x(tertahan);
            vn(tertahan) = 0;
        end
        % kecepatan berbalik tanda sementara gaya di bawah Fs -> menempel
        menempel = (v ~= 0) & (sign(vn) ~= sign(v)) & (abs(F) <= Fs);
        if any(menempel)
            xn(menempel) = x(menempel);
            vn(menempel) = 0;
        end
    end

    X(k+1, :) = xn;
    V(k+1, :) = vn;
    x = xn;
    v = vn;
end

% kolom di luar panjang sah tidak dipakai pemanggil; tidak perlu dipotong
end


% ======================================================================
function a = acc(vv, F, bk, m2, vst, Mp, Fk, Fs, vs)
%ACC Percepatan cart untuk satu langkah RK4.
t  = tanh(vv ./ vs);
if m2
    fd = (Fk + (Fs - Fk) .* exp(-(vv ./ vst).^2)) .* t;
else
    fd = Fk .* t;
end
a = (F - bk .* vv - fd) ./ Mp;
end
