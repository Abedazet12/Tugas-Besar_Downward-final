function F = st_gesek(v,P)
%ST_GESEK Gesek cart pada cabang LEPAS (slip) varian plant gesek statik.
%
%   F = ST_GESEK(v,P), v = xdot [m/s], F = gaya gesek [N].
%
%   Dua pilihan hukum, keduanya memakai parameter identifikasi:
%     'kinetic'  : F = Fk*tanh(v/vs)
%                  sama dengan model nominal sw_deriv.m. Ini model utama,
%                  karena Fk = 2,235 N adalah tingkat gesek kinetik yang
%                  terukur dan Fs = 3,967 N adalah gaya breakaway.
%     'stribeck' : F = (Fk + (Fs-Fk)*exp(-(v/vsStrib)^2))*tanh(v/vs)
%                  transisi halus dari Fs pada v -> 0 ke Fk pada |v| besar
%                  (kurva Stribeck). Dipakai hanya sebagai kasus sensitivitas
%                  pada bagian 9.4 laporan; bukan model utama.
%
%   Pada v = 0 kedua hukum memberi F = 0; penahanan cart saat diam tidak
%   diambil dari sini, melainkan dari cabang lengket di st_advance.m.

switch P.slip
    case 'kinetic'
        F = P.Fk*tanh(v/P.vs);
    case 'stribeck'
        F = (P.Fk + (P.Fs - P.Fk)*exp(-(v/P.vsStrib).^2)).*tanh(v/P.vs);
    otherwise
        error('st_gesek:model','P.slip tidak dikenal: %s',P.slip);
end
end
