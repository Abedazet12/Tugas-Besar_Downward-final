function [V, Pn] = parameter_plant_2kit(varargin)
%PARAMETER_PLANT_2KIT Parameter plant hasil fitting Kit 2 dan Kit 3.
%
%   [V, Pn] = PARAMETER_PLANT_2KIT() mengembalikan
%     V  : struct array 1x2, V(1) = kit2, V(2) = kit3, medan:
%            .nama .label .sumber .ringkas .catatan .P
%     Pn : plant DESAIN nominal, yaitu titik tengah geometris dari parameter
%          teridentifikasi kit2 dan kit3 (lihat bagian NOMINAL di bawah).
%
%   Semua angka teridentifikasi diambil apa adanya dari hasil fitting rev3.0:
%     Program-(Code)/Pengukuran-Kit-Pendulum/analisis/kit{N}/hasil/parameter_model.csv
%   Parameter terukur/terkunci (M, m, L, l, Mp, xpc, thpc, g, vs, ws, umax)
%   sama untuk kedua kit.
%
%   Opsi (pasangan nama-nilai):
%     'stik'  true|false  kondisi stik pada plant (bawaan true, seperti
%                         plant_varian.m 'baru2'/'baru3')
%
%   Konvensi sama dengan Matlab/parameter_plant.m:
%     theta dari vertikal BAWAH, phi = theta - pi (0 = tegak),
%     z = [x; phi; xdot; phidot], u = duty, gaya aktuator F = ku*u,
%     saturasi |u| <= umax. Satuan SI.
%
%   Struktur plant yang dipakai (sama dengan fit rev3.0, model M1 + stik):
%     Mp*xddot - ml*cos(phi)*phiddot = ku*u - b*v - Fk*tanh(v/vs) - ml*sin(phi)*w^2
%     -ml*cos(phi)*xddot + Jp*phiddot = -Bth*w - Tk*tanh(w/ws) + mgl*sin(phi)
%     b = beq bila duty aktif, bx bila |u| = 0
%     stik: cart tertahan bila |ku*u| <= Fs dan cart diam (Pers. 181-182).
%   Gesek Stribeck (vst) tidak dipakai: model M1 terpilih; b2 = 0 karena
%   tidak signifikan pada kedua fit.
%
%   CATATAN PENTING (dari analisis/kitN/hasil/ringkasan_analisis.md):
%   uji T7/T9 tidak ada di dataset sehingga model terkopel BELUM divalidasi
%   pada lingkar tertutup; parameter Fk/Fs diidentifikasi dari uji cart tanpa
%   pendulum. Karena itu desain diuji juga pada varian stik mati dan pada
%   variasi parameter (uji_robust_2kit.m).
%
%   Lihat juga PLANT_2KIT, PLANT_DERIV_2KIT, LIN_MODEL_2KIT.

% ------------------------------- OPSI ------------------------------------
opsi = struct('stik', true);
if mod(nargin,2) ~= 0
    error('parameter_plant_2kit:ArgPasangan', ...
        'Argumen harus pasangan nama-nilai (jumlah argumen genap).');
end
for k = 1:2:nargin
    nm = char(varargin{k});
    if ~isfield(opsi,nm)
        error('parameter_plant_2kit:NamaTidakDikenal', ...
            'Opsi tidak dikenal: %s (hanya ''stik'').', nm);
    end
    opsi.(nm) = varargin{k+1};
end

% ---------------------- PARAMETER TERUKUR / TERKUNCI ---------------------
% Sama pada kedua kit (parameter_model.csv, jenis "measured"/"fixed").
B = struct();
B.M    = 0.320;          % massa cart + translasi non-pendulum [kg]
B.m    = 0.175;          % massa pendulum [kg]
B.L    = 0.320;          % panjang total pendulum [m]
B.l    = 0.160;          % poros ke pusat massa [m]
B.g    = 9.81;           % gravitasi [m/s^2]
B.Mp   = 0.495;          % massa translasi efektif (M+m+Jm/r^2) [kg]
B.vs   = 0.0208333335;   % skala tanh gesek cart, xpc*fs [m/s]
B.ws   = 0.020;          % skala tanh gesek poros [rad/s]
B.umax = 1.0;            % saturasi duty [-]
B.xlim = 0.100;          % batas |x| perangkat lunak [m]
B.fs   = 500;            % laju cuplik pengukuran [Hz]
B.fpdm = 100;            % frekuensi PDM [Hz]
B.xpc  = 4.1666667e-05;  % skala encoder cart [m/count]
B.thpc = 0.0015707963;   % skala encoder sudut [rad/count]
B.b2   = 0;              % redaman kuadratik poros (tidak signifikan)
B.taud = 0;              % tunda aktuator (fit: < 1 ms, dipakai 0) [s]
B.vst  = [];             % tanpa Stribeck (model M1)

% -------------------- PARAMETER TERIDENTIFIKASI (FIT) --------------------
% Kolom: ku [N/duty], beq [N.s/m], Fk [N], Fs [N], bx [N.s/m],
%        Jp [kg.m^2], bth [N.m.s/rad], Tk [N.m].
F2 = struct('ku',6.94452287382102,   'beq',2.9044899815638, ...
            'Fk',5.25783729906784,   'Fs',5.27783729906784, ...
            'bx',3.2107598820733,    'Jp',0.00591246765742146, ...
            'Bth',0.000293386561780546, 'Tk',0.00148509732665492);
F3 = struct('ku',14.0699604811472,   'beq',9.25034534275926, ...
            'Fk',10.1244400020362,   'Fs',10.1444400020362, ...
            'bx',0,                  'Jp',0.00587930631280443, ...
            'Bth',0.000270828437296712, 'Tk',0.00184287712662705);

% bx kit3: hasil fit 4,4e-14 dengan CI 665 % (menempel batas bawah, tidak
% teridentifikasi). Redaman nol saat duty nol tidak fisis; dipakai beq
% sebagai penaksir terbaik besaran yang sama dan dicatat di .catatan.
cat2 = {'bx dari T4 (CI 777%, lemah)'};
cat3 = {'bx tidak teridentifikasi (4e-14, menempel batas); dipakai beq', ...
        'kx tidak teridentifikasi (ada gerak pemulihan)'};

V = struct('nama',{},'label',{},'sumber',{},'ringkas',{},'catatan',{},'P',{});
F = {F2, F3};
nama = {'kit2','kit3'};
label = {'Kit 2 (fit rev3.0)','Kit 3 (fit rev3.0)'};
cat = {cat2, cat3};
for i = 1:2
    P = B;
    fn = fieldnames(F{i});
    for k = 1:numel(fn), P.(fn{k}) = F{i}.(fn{k}); end
    if i == 2, P.bx = P.beq; end            % lihat catatan di atas
    P.stik = logical(opsi.stik);
    P.sumber = sprintf(['analisis/%s/hasil/parameter_model.csv (fit rev3.0, ' ...
                        'model M1 + stik)'], nama{i});
    P = lengkapi(P);
    entri = struct('nama',nama{i},'label',label{i},'sumber',P.sumber, ...
                   'ringkas',ringkas(P),'catatan',[],'P',P);
    entri.catatan = cat{i};
    V(end+1) = entri; %#ok<AGROW>
end

% ------------------------------- NOMINAL --------------------------------
% Plant desain: titik tengah GEOMETRIS parameter teridentifikasi. Dua kit
% berbeda kira-kira secara multiplikatif pada ku, gesek, dan redaman
% (ku 6,9 vs 14,1 N/duty); rata-rata geometris meminimumkan simpangan
% logaritmik terburuk, sehingga satu kontroler menghadapi rasio gain
% aktuator +-akar(ku3/ku2) = +-1,42 (bukan 2,03 bila desain diambil dari
% salah satu kit). Parameter terukur dan konstanta regularisasi tetap.
Pn = B;
Pn.ku  = sqrt(F2.ku*F3.ku);
Pn.beq = sqrt(F2.beq*F3.beq);
Pn.Fk  = sqrt(F2.Fk*F3.Fk);
Pn.Jp  = sqrt(F2.Jp*F3.Jp);
Pn.Bth = sqrt(F2.Bth*F3.Bth);
Pn.Tk  = sqrt(F2.Tk*F3.Tk);
Pn.Fs  = Pn.Fk + 0.02;      % kedua fit: Fs = Fk + 0,02 N
Pn.bx  = Pn.beq;            % tanpa pemisahan b_x
Pn.stik = logical(opsi.stik);
Pn.sumber = 'titik tengah geometris kit2 dan kit3 (parameter_plant_2kit.m)';
Pn = lengkapi(Pn);
end

% =========================================================================
function P = lengkapi(P)
%LENGKAPI Hitung besaran turunan dan penanda desain.
P.ml    = P.m*P.l;                          % [kg.m]
P.mgl   = P.m*P.g*P.l;                      % [N.m]
P.Delta = P.Mp*P.Jp - P.ml^2;               % determinan massa [kg^2.m^2]
if ~(P.Delta > 0)
    error('parameter_plant_2kit:Delta','Delta = Mp*Jp-(ml)^2 harus > 0.');
end
P.B3    = P.Jp*P.ku/P.Delta;                % xddot/duty pada phi = 0/180 deg
P.B3mid = P.ku/P.Mp;                        % xddot/duty pada phi = 90 deg
P.wnP   = sqrt(P.Mp*P.mgl/P.Delta);         % frekuensi alam pendulum [rad/s]
P.E_upright = 2*P.mgl;                      % energi di tegak [J]
P.u_break   = P.Fs/P.ku;                    % duty breakaway [-]
P.u_sustain = P.Fk/P.ku;                    % duty tahan gerak [-]
P.a_net1    = P.B3*(1 - P.Fk/P.ku);         % xddot bersih duty 1, phi=0 [m/s^2]
P.a_net1mid = P.B3mid*(1 - P.Fk/P.ku);      % idem pada phi = 90 deg
P.F_net1    = P.ku - P.Fk;                  % gaya bersih duty 1 [N]
P.Tpdm      = 1/P.fpdm;                     % periode PDM [s]
P.kmax      = P.a_net1/2;                   % akselerasi model acuan yang masih
                                            % terjangkau dengan margin 50 % [m/s^2]
end

% =========================================================================
function s = ringkas(P)
%RINGKAS Satu baris parameter untuk tabel/laporan.
s = sprintf(['ku=%.3f beq=%.3f Fk=%.3f Fs=%.3f bx=%.3f Jp=%.4e ' ...
             'Bth=%.3e Tk=%.3e stik=%d'], P.ku, P.beq, P.Fk, P.Fs, P.bx, ...
            P.Jp, P.Bth, P.Tk, P.stik);
end
