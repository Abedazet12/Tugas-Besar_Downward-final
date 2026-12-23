function z = plant_2kit(z,u,P,Ts,nsub)
%PLANT_2KIT Majukan state plant hasil fitting satu periode kendali.
%
%   z = PLANT_2KIT(z,u,P,Ts,nsub)
%
%   z   : 4 x N keadaan [x; phi; xdot; phidot] (kolom = run paralel)
%   u   : 1 x N duty (skalar akan diperluas); ZOH selama satu periode Ts
%   Ts  : periode kendali [s]; nsub : jumlah sub-langkah RK4
%   P   : parameter plant (parameter_plant_2kit). Medan yang dipakai:
%         Mp, ml, Jp, mgl, ku, beq, vs, Fk, Bth, Tk, ws,
%         opsional: bx (bawaan beq), Fs (bawaan 0), b2 (bawaan 0),
%                   stik (bawaan false).
%
%   Model sama dengan plant_deriv_2kit DITAMBAH dua hal dari fit rev3.0:
%     - redaman cart b_x saat |u| = 0 (Pers. 15), beq saat duty aktif;
%     - kondisi stik (Pers. 181-182): cart tertahan bila |ku*u| <= Fs dan
%       cart diam; pendulum tetap berayun terhadap pivot diam.
%   Bila P.stik = false dan P.bx = P.beq, hasilnya identik dengan
%   rk4_prop_2kit (diperiksa uji_mandiri_2kit.m). Pemakaian b_x tidak
%   bergantung pada P.stik, sama seperti plant_maju.m.
%
%   Alasan memakai plant_2kit untuk plant: struktur inilah yang dipakai
%   waktu parameter diidentifikasi (plant_varian.m 'baru2'/'baru3'), jadi
%   simulasi lingkar tertutup menilai kontroler pada model yang sama dengan
%   model hasil fit, bukan pada versi yang lebih halus.

if ~isfield(P,'stik') || isempty(P.stik), P.stik = false; end
if ~isfield(P,'bx')   || isempty(P.bx),   P.bx   = P.beq; end
if ~isfield(P,'b2')   || isempty(P.b2),   P.b2   = 0;     end
if ~isfield(P,'Fs')   || isempty(P.Fs),   P.Fs   = 0;     end

if isscalar(u), u = repmat(u,1,size(z,2)); end
bc = P.beq*ones(1,size(z,2));                 % redaman saat duty aktif
bc(abs(u) < 1e-12) = P.bx;                    % Pers. 15: b_x saat duty nol

h = Ts/nsub;
for i = 1:nsub
    % kondisi stik diperiksa di awal tiap sub-langkah
    tertahan = P.stik & abs(P.ku*u) <= P.Fs & abs(z(3,:)) < 1e-9;
    k1 = deriv(z,            u, P, bc, tertahan);
    k2 = deriv(z + 0.5*h*k1, u, P, bc, tertahan);
    k3 = deriv(z + 0.5*h*k2, u, P, bc, tertahan);
    k4 = deriv(z + h*k3,     u, P, bc, tertahan);
    zn = z + (h/6)*(k1 + 2*k2 + 2*k3 + k4);

    % kecepatan cart berbalik tanda sementara gaya di bawah Fs -> menempel
    if P.stik
        lepas = ~tertahan & abs(P.ku*u) <= P.Fs & z(3,:) ~= 0 & ...
                sign(zn(3,:)) ~= sign(z(3,:));
        zn(3,lepas) = 0;
    end
    z = zn;
end
end

% =========================================================================
function dz = deriv(z,u,P,bc,tertahan)
%DERIV Dinamika penuh, dengan penimpaan untuk kolom yang tertahan stik.
dz = plant_deriv_2kit(z,u,P,bc);
if any(tertahan)
    w  = z(4,tertahan);
    Fp = P.Tk*tanh(w/P.ws) + P.b2*w.*abs(w);
    dz(1,tertahan) = 0;                     % cart benar-benar diam
    dz(3,tertahan) = 0;
    dz(4,tertahan) = (-P.Bth*w - Fp + P.mgl*sin(z(2,tertahan)))/P.Jp;
end
end
