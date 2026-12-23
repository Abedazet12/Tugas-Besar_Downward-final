function P = parameter_plant(varargin)
%PARAMETER_PLANT Parameter plant inverted pendulum pada cart (satu sumber nilai).
%
%   P = PARAMETER_PLANT() mengembalikan struct berisi parameter plant kit
%   pendulum-cart. Berkas ini adalah SATU-SATUNYA tempat nilai parameter
%   ditulis; skrip verifikasi, desain LQR/observer, dan simulasi swing-up
%   memanggilnya agar tidak terjadi selisih nilai antar berkas.
%
%   P = PARAMETER_PLANT('nama',nilai,...) mengganti sebagian parameter dasar,
%   lalu besaran turunan dihitung ulang. Dipakai untuk uji sensitivitas:
%       P = parameter_plant('beq',5.114);      % beq identifikasi lama
%       P = parameter_plant('vs',0.0208,'ws',0.02);
%   Nama besaran turunan (ml, mgl, Delta, u0, Tpdm, Jp_rod, I_cm, B3,
%   E_upright, sumber) tidak boleh ditimpa; ubah parameter dasarnya.
%
%   Konvensi (sama dengan Penurunan_Model_Inverted_Pendulum_Cart_rev.docx):
%     theta : sudut dari vertikal BAWAH (0 = menggantung, pi = upright)
%     phi   : simpangan dari upright, phi = theta - pi
%     z     : [x; phi; xdot; phidot]
%     u     : duty motor, saturasi |u| <= umax; gaya aktuator F = ku*u
%   Satuan SI: kg, m, s, rad, N, N.m.
%
%   Sumber nilai (acuan tunggal, angka dibulatkan dokumen dicantumkan):
%     Analisis_Parameter_Model_Pendulum_old-v1.docx Tabel 1, Tabel 12,
%       bagian 5.1, dan bagian 6.3         -> parameter hasil identifikasi
%     Program-(Code)/Swing-Up-Kit-Pendulum/esp32_swingup/esp32_swingup.ino
%       (default parameter firmware)       -> angka penuh sebelum pembulatan
%   Nilai vs dan ws adalah konstanta regularisasi tanh yang ditetapkan,
%   bukan parameter teridentifikasi (dokumen Lampiran D). Field yang nilainya
%   belum terukur tidak disediakan (mis. P.rail, P.phiFall) agar tidak ada
%   angka rekaan; tambahkan di sini bila sudah diukur.
%
%   Lihat juga VERIFIKASI_MODEL_PENDULUM.

% ---------------------------- PARAMETER DASAR ----------------------------
% Terukur (Langkah A / T0).
P.M    = 0.320;       % massa cart + translasi non-pendulum [kg]
P.m    = 0.175;       % massa pendulum [kg]
P.l    = 0.160;       % poros ke pusat massa [m]
P.L    = 0.320;       % panjang total pendulum [m]  (L = 2l, batang)
P.g    = 9.81;        % gravitasi [m/s^2]
P.Mp   = 0.495;       % massa translasi total, M+m; Jm/r^2 tidak terpisah [kg]

% Teridentifikasi (dokumen Tabel 1 / Tabel 12; nilai firmware penuh).
P.Jp   = 5.844e-3;    % inersia pendulum thd poros  (doc 5,844e-3) [kg.m^2]
P.Bth  = 1.938e-4;    % redaman viskos poros        (doc 1,938e-4) [N.m.s/rad]
P.Tk   = 1.516689e-3; % gesek kering poros          (doc 1,517e-3) [N.m]
P.ku   = 5.6726;      % gaya per duty               (doc 5,67)     [N/duty]
P.Fk   = 2.235;       % gesek kinetik cart          (doc 2,24)     [N]
P.beq  = 0.970;       % redaman ekuivalen cart      (doc 0,97)     [N.s/m]
P.Fs   = 3.967;       % gaya breakaway statik       (doc 3,97)     [N]

% Konstanta regularisasi dan batas (ditetapkan, bukan hasil fit).
P.vs   = 0.020;       % skala tanh gesek cart  (Lampiran D)         [m/s]
P.ws   = 0.020;       % skala tanh gesek poros (Lampiran D)         [rad/s]
P.umax = 1.0;         % saturasi duty                              [-]
P.xlim = 0.100;       % batas |x| perangkat lunak (firmware)       [m]
P.fpdm = 100;         % frekuensi PDM (dokumen penurunan bagian 10)  [Hz]

% Akuisisi: skala encoder dan laju sampel.
P.fs   = 500;         % laju sampel pengukuran                     [Hz]
P.xpc  = 4.1667e-5;   % skala encoder cart                         [m/count]
P.thpc = 1.5708e-3;   % skala encoder sudut                        [rad/count]

% ------------------------------- TIMPA --------------------------------
if nargin > 0
    if mod(nargin,2) ~= 0
        error('parameter_plant:ArgPasangan', ...
            'Argumen harus berupa pasangan nama-nilai (jumlah argumen genap).');
    end
    turunan = {'ml','mgl','Delta','u0','Tpdm','Jp_rod','I_cm', ...
               'B3','E_upright','sumber'};
    for k = 1:2:nargin
        nm = varargin{k};
        if ~(ischar(nm) || (isstring(nm) && isscalar(nm)))
            error('parameter_plant:NamaArgumen', ...
                'Nama parameter harus teks, bukan %s.', class(nm));
        end
        nm = char(nm);
        if any(strcmp(nm,turunan))
            error('parameter_plant:BesaranTurunan', ...
                '%s adalah besaran turunan; ubah parameter dasarnya.', nm);
        end
        if ~isfield(P,nm)
            error('parameter_plant:NamaTidakDikenal', ...
                'Parameter tidak dikenal: %s.', nm);
        end
        P.(nm) = varargin{k+1};
    end
end

P = hitung_turunan(P);
end

% =========================================================================
function P = hitung_turunan(P)
%HITUNG_TURUNAN Hitung ulang besaran turunan dari parameter dasar.
P.ml    = P.m*P.l;                     % [kg.m]
P.mgl   = P.m*P.g*P.l;                 % [N.m]
P.Delta = P.Mp*P.Jp - P.ml^2;          % determinan matriks massa [kg^2.m^2]
if ~(P.Delta > 0)
    error('parameter_plant:Delta', ...
        'Delta = Mp*Jp-(ml)^2 harus > 0; didapat %.3e.', P.Delta);
end
P.u0     = P.Fs/P.ku;                  % duty breakaway [duty]
P.Tpdm   = 1/P.fpdm;                   % periode PDM [s]
P.Jp_rod = P.m*P.L^2/3;                % pembanding batang homogen [kg.m^2]
P.I_cm   = P.Jp - P.m*P.l^2;           % inersia thd pusat massa [kg.m^2]
P.B3     = P.Jp*P.ku/P.Delta;          % gain percepatan cart [m/s^2 per duty]
P.E_upright = 2*P.mgl;                 % energi di upright [J]
P.sumber = ['Analisis_Parameter_Model_Pendulum_old-v1.docx ' ...
            'Tabel 1/Tabel 12 bagian 5.1/6.3 + default firmware ' ...
            'esp32_swingup.ino'];
end
