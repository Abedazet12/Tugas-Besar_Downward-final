function V = plant_varian()
%PLANT_VARIAN Daftar varian plant yang dibandingkan.
%
%   V = PLANT_VARIAN() mengembalikan struct array dengan medan:
%     nama   : pengenal singkat ('old','oldS','baru2','baru3')
%     label  : teks untuk tabel/gambar
%     P      : parameter plant siap pakai untuk PLANT_MAJU
%     sumber : asal angka
%
%   Varian:
%     old   : Matlab/parameter_plant.m apa adanya (identifikasi rev2.1 /
%             model nominal firmware), TANPA kondisi stik. Ini plant yang
%             dipakai plant_deriv.m dan seluruh desain LQR/swing-up.
%     oldS  : parameter sama, tetapi DITAMBAH kondisi stik (Pers. 181-182).
%             Dipakai untuk memisahkan pengaruh NILAI parameter dari
%             pengaruh STRUKTUR model.
%     baru2 : hasil fitting data_kit2 (analisis/kit2), M1 + stik, b_x dipisah.
%     baru3 : hasil fitting data_kit3 (analisis/kit3).
%
%   Catatan: parameter hasil fitting memakai Mp = 0.495 kg (terkunci) dan
%   vs = xpc*fs = 0.020833 m/s; parameter old memakai vs = 0.020 m/s.

Pold = parameter_plant();

V = struct('nama', {}, 'label', {}, 'P', {}, 'sumber', {});

% --- (1) old: sama dengan plant_deriv.m ---------------------------------
Q = Pold;
Q.stik = false;
Q.bx   = Q.beq;      % tanpa pemisahan b_x: u = 0 memakai beq
Q.b2   = 0;
Q.vst  = [];
Q.taud = 0;
V(end+1) = struct('nama', 'old', ...
    'label', 'old (parameter\_plant, tanpa stik)', 'P', Q, ...
    'sumber', 'Analisis_Parameter_Model_Pendulum_old-v1 + esp32_swingup.ino');

% --- (2) oldS: parameter old + kondisi stik -----------------------------
Q2 = Q;
Q2.stik = true;
V(end+1) = struct('nama', 'oldS', ...
    'label', 'old + stik', 'P', Q2, 'sumber', 'parameter sama dengan (1)');

% --- (3,4) hasil fitting terbaru ---------------------------------------
kit = {'kit2', 'baru2', 'baru3'; 'kit3', 'baru3', 'baru3'};   %#ok<NASGU>
daftar = {'kit2', 'baru2'; 'kit3', 'baru3'};
for i = 1:size(daftar, 1)
    [Pf, ket] = baca_fit(daftar{i, 1}, Pold);
    V(end+1) = struct('nama', daftar{i, 2}, ...
        'label', sprintf('baru %s (fit terbaru)', daftar{i, 1}), ...
        'P', Pf, 'sumber', ket); %#ok<AGROW>
end
end


% ======================================================================
function [P, ket] = baca_fit(kit, Pold)
%BACA_FIT Ambil parameter hasil fitting dari analisis/kitN/hasil.
akar = fileparts(fileparts(fileparts(mfilename('fullpath'))));   % .../Tugas-Besar_...
f = fullfile(akar, 'Program-(Code)', 'Pengukuran-Kit-Pendulum', 'analisis', ...
    kit, 'hasil', ['analisis_' kit '.mat']);
if ~exist(f, 'file')
    error('plant_varian:berkas', ['Hasil fitting %s belum ada: %s\n' ...
        'Jalankan dulu analisis/%s/analisis_%s.m'], kit, f, kit, kit);
end
S = load(f, 'H');
H = S.H;
g = H.gab.fit;
s = H.t6.fit;

P = Pold;
P.ku   = g.ku;
P.beq  = g.beq;
P.Fk   = g.Fk;
P.Fs   = g.Fs;
P.bx   = g.bx;
P.Jp   = s.Jp;
P.Bth  = s.bth;
P.Tk   = s.Tk;
P.b2   = 0;  if isfinite(s.b2), P.b2 = s.b2; end
P.stik = true;
P.vst  = [];
if isfinite(g.vst)
    P.vst = g.vst;      % model M2 (Stribeck) hanya bila dipilih AIC
end
P.taud = g.taud;
P.vs   = Pold.xpc * 500;   % vs pemakaian saat fitting (500 Hz)

ket = sprintf('analisis/%s: %s, tau_d %.1f ms', kit, g.model, 1e3*g.taud);
end
