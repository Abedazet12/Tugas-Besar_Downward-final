function R = muat_log_pdm(berkas)
%MUAT_LOG_PDM Muat satu log uji kit PDM dan baca flag dari R.cfg.
%
%   R = MUAT_LOG_PDM(berkas) membaca berkas .mat keluaran
%   sw_fw_host('save',...) dan mengembalikan struct:
%     nama, folder : nama berkas dan folder induknya
%     t, xm, phim  : waktu [s], posisi cart terukur [m], phi terukur [rad]
%     x, phi       : state estimasi (xhat, phihat) yang dipakai firmware
%     xdot, phidot : kecepatan estimasi [m/s, rad/s]
%     u            : duty YANG DITERAPKAN. Pada PDM selalu +-umax (modulasi
%                    sigma-delta), pada PWM = duty kontinu yang diminta.
%     uMean        : rata-rata bergerak 210 ms dari u, dihitung host
%                    (sw_fw_host.m baris 266-273). Pada PDM ini pendekatan
%                    duty yang DIMINTA hukum kendali; pada PWM sama dengan u.
%     pdm, est, visc, kick, umax, xlim, xref, trg : flag dari #CFG [logika/angka]
%     iBal         : indeks sampel pertama mode 3 (balance), [] bila tak ada
%     mode, flags, dE : medan telemetri lain
%
%   Sumber flag: baris '#CFG trig=.. visc=.. kick=.. est=.. pdm=.. umax=..
%   xlim=..' yang dicetak firmware (esp32_swingup.ino baris 360). R.cfg memuat
%   teks itu; bila satu run memuat beberapa #CFG (beberapa kali ARM) dipakai
%   kemunculan TERAKHIR, yaitu setelan yang berlaku saat run yang terekam.
%
%   Lihat juga METRIK_PDM, PARAMETER_PDM_KIT, JALANKAN_ANALISIS_PDM.

S = load(berkas);
if ~isfield(S, 'R')
    error('muat_log_pdm:Isi', 'Berkas %s tidak memuat struct R.', berkas);
end
Raw = S.R;

R = struct();
[~, R.nama] = fileparts(berkas);
[~, induk]  = fileparts(fileparts(berkas));
R.folder = induk;

R.t      = double(Raw.t(:));
R.xm     = double(Raw.xm(:));
R.phim   = double(Raw.phim(:));
R.x      = double(Raw.x(:));
R.phi    = double(Raw.phi(:));
R.xdot   = double(Raw.xdot(:));
R.phidot = double(Raw.phidot(:));
R.u      = double(Raw.u(:));
R.mode   = double(Raw.mode(:));
R.flags  = double(Raw.flags(:));
R.dE     = double(Raw.dE(:));
if isfield(Raw, 'uMean') && numel(Raw.uMean) == numel(R.u)
    R.uMean = double(Raw.uMean(:));
else
    % Berkas lama tanpa uMean: bangun dengan jendela 21 sampel (210 ms).
    R.uMean = movmean(R.u, 21, 'Endpoints', 'shrink');
end
R.fs = 1 / median(diff(R.t));

% ---------------------- flag dari teks #CFG ------------------------------
cfg = char(Raw.cfg);
R.cfg = cfg;
baris = regexp(cfg, '#CFG[^\n]*', 'match');
if isempty(baris)
    error('muat_log_pdm:Cfg', 'Berkas %s tidak memuat baris #CFG.', berkas);
end
R.cfg_terpakai = baris{end};
R.trg = baca_nilai(R.cfg_terpakai, 'trig', NaN);
R.visc = baca_nilai(R.cfg_terpakai, 'visc', NaN);
R.kick = baca_nilai(R.cfg_terpakai, 'kick', NaN);
R.est  = baca_nilai(R.cfg_terpakai, 'est',  NaN);
R.pdm  = baca_nilai(R.cfg_terpakai, 'pdm',  NaN);
% Firmware complete memakai pdm=0|1|2 (0 PWM, 1 PDM balance, 2 PDM penuh);
% firmware PDM lama memakai pdm=0|1. R.pdm tetap logis agar skrip lama jalan.
R.pdmMode = R.pdm;
if isfinite(R.pdmMode)
    R.pdm = double(R.pdmMode > 0);
end
R.umax = baca_nilai(R.cfg_terpakai, 'umax', NaN);
R.xlim = baca_nilai(R.cfg_terpakai, 'xlim', NaN);

% Offset referensi encoder x_ref: menunjukkan di mana cart berdiri saat ZERO
% ditekan (satu count = 41,7 um), bukan kondisi awal dinamik.
ref = regexp(cfg, '#REF[^\n]*x_ref=(-?\d+)', 'tokens', 'once');
if isempty(ref)
    R.xref_mm = NaN;
else
    R.xref_mm = str2double(ref{1}) * 4.16667e-5 * 1000;
end

% ---------------------- awal fase balance -------------------------------
R.iBal = find(R.mode == 3, 1, 'first');
if isempty(R.iBal)
    R.iBal = [];
end
end

% =========================================================================
function v = baca_nilai(teks, nama, bawaan)
%BACA_NILAI Ambil nilai angka dari potongan teks '... nama=nilai ...'.
tok = regexp(teks, ['\<' nama '=(-?[0-9.]+(?:[eE][-+]?[0-9]+)?)'], ...
    'tokens', 'once');
if isempty(tok)
    v = bawaan;
else
    v = str2double(tok{1});
end
end
