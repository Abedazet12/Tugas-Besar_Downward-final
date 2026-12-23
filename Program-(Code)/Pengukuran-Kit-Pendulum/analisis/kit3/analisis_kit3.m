%% ANALISIS_KIT3 — analisis data dan fitting parameter model plant pendulum–cart
%  EL4031 Sistem Kendali Multivariabel — Tugas Besar Kit 2
%
%  Data  : Program-(Code)/Pengukuran-Kit-Pendulum/data_kit3/
%  Dasar : Protokol_Pengukuran_dan_Percobaan_Parameter_Model_Pendulum_rev3.0
%          (amandemen), Pers. (1)–(19); model dari
%          Penurunan_Model_Inverted_Pendulum_Cart_rev.docx
%
%  Yang dijalankan (berurutan):
%    C8  tunda aktuator tau_d
%    T6  osilasi bebas pendulum  -> Jp, b_th, Tk, b2
%    T1  peta drag tunak         -> pemeriksaan beq/ku, Fk/ku
%    T2  breakaway               -> Fs efektif
%    T3  duty tahan              -> Fk efektif
%    T4  coast                   -> b_x dan validasi jarak berhenti
%    T5  step duty               -> pemeriksaan silang ku
%    T8  kekakuan dan backlash   -> kx, x_b
%    fit grey-box gabungan T1..T5 -> ku, beq, Fk, Fs, bx (AIC: M1/M1+stik/M2)
%    validasi + tanda tangan fisis (Protokol Bab 6)
%
%  Keluaran: analisis/kit3/hasil/  (gambar .png, tabel .csv, analisis_kit3.mat,
%            ringkasan_analisis.md)
%
%  Kebutuhan: MATLAB R2024b + Optimization Toolbox (lsqnonlin).
%  Jalankan dengan menekan Run, atau:  cd('.../analisis/kit3'); analisis_kit3

clear; clc; close all;

kit = 'kit3';

% --- pastikan folder fungsi bersama ada di path ------------------------
akarSkrip  = fileparts(mfilename('fullpath'));
akarFungsi = fullfile(fileparts(akarSkrip), 'fungsi');
if ~isfolder(akarFungsi)
    % cadangan bila dijalankan dari luar folder skrip
    akarFungsi = fullfile(pwd, 'fungsi');
end
addpath(akarFungsi);

fprintf('Folder fungsi: %s\n', akarFungsi);

H = jalankan_analisis(kit);

% --- variabel tetap di workspace untuk eksplorasi lanjut ---------------
P = cfg_kit(kit);
