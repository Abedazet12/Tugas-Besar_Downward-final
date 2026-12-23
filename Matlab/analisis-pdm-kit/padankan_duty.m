function D = padankan_duty(R, A, i0, i1)
%PADANKAN_DUTY Susun ulang duty yang diminta hukum kendali dari log.
%
%   D = PADANKAN_DUTY(R, A, i0, i1)
%
%   Hukum yang disusun ulang (swingup_core.cpp mode 3, baris 242-250):
%     u_fb = -(K(1)*x + K(2)*phi + K(3)*xdot + K(4)*phidot)
%     u_ff = ffGain*(Fk/ku)*tanh(xdot/vs)  [+ (beq/ku)*xdot bila VISC 1]
%     u    = sat(u_fb + u_ff, +-umax)
%   memakai state estimasi yang terekam (x, phi, xdot, phidot).
%
%   Keluaran D:
%     visc    : 0/1 pilihan VISC yang dipakai (diambil dari flag #CFG run itu,
%               bukan dari pencarian galat terkecil)
%     ucmd    : duty hasil susun ulang, N x 1 [-]
%     rms, maks : RMS dan galat terbesar |ucmd - acuan| [-]
%     korelasi: korelasi ucmd dengan acuan [-]
%
%   Acuan pembanding TIDAK diambil di dalam fungsi ini:
%     - PWM: acuan = R.u  (duty kontinu yang diminta = yang diterapkan),
%            galat yang wajar <= 1e-4 (pembulatan float32). Pada fw_fd_pwm
%            galat terukur 0,000, jadi penyusunan ulang ini terbukti tepat.
%     - PDM: acuan = R.uMean, tetapi R.u TIDAK bisa dipakai (selalu +-1) dan
%            R.uMean sendiri beralias karena telemetri 100 Hz mencuplik pulsa
%            500 Hz. Galat PDM karena itu hanya ukuran cuplik, bukan ukuran
%            kesalahan hukum kendali.
%
%   Catatan ELO: pada rekaman est=1 telemetri menyimpan state SESUDAH langkah
%   observer, sedangkan u dihitung dari state SEBELUM langkah itu. Karena itu
%   galat susun ulang pada run ELO selalu lebih besar daripada run FD; hal ini
%   dilaporkan, bukan dianggap kesalahan.
%
%   Lihat juga METRIK_PDM, JALANKAN_ANALISIS_PDM.

D = struct('visc', NaN, 'ucmd', [], 'rms', NaN, 'maks', NaN, 'korelasi', NaN);

if isempty(R.iBal)
    return;
end
i1 = min(i1, numel(R.t));
if i0 < 1 || i1 <= i0
    return;
end
sl = (i0:i1).';

z   = [R.x(sl), R.phi(sl), R.xdot(sl), R.phidot(sl)];
ufb = -(z * A.K(:));

ff0 = A.ffGain * (A.P.Fk / A.P.ku) * tanh(z(:,3) / A.P.vs);
ff1 = ff0 + (A.P.beq / A.P.ku) * z(:,3);

% Batas saturasi: UMAX yang tercatat di #CFG run itu (bukan bawaan plant).
uMax = A.P.umax;
if isfield(R, 'umax') && isfinite(R.umax) && R.umax > 0
    uMax = R.umax;
end

uA = min(max(ufb + ff0, -uMax), uMax);   % VISC 0
uB = min(max(ufb + ff1, -uMax), uMax);   % VISC 1

% Acuan pembanding: pada PWM uMean hampir sama dengan u, jadi dipakai u yang
% eksak. Pada PDM tidak ada acuan bebas: uMean terekam beralias karena
% pencuplikan 100 Hz dari pulsa 500 Hz, sehingga galat di laporan PDM
% (D.rms, D.maks) TIDAK boleh dibaca sebagai kesalahan hukum kendali.
% R.pdm > 0 mencakup pdm=1 (firmware lama) dan pdm=1|2 (firmware complete).
if R.pdm > 0
    acuan = R.uMean(sl);
else
    acuan = R.u(sl);
end

% Pilihan VISC diambil dari #CFG (fakta run), bukan dari pencarian galat,
% supaya pembandingan tidak memilih sendiri apa yang mau dibuktikan.
if isfield(R, 'visc') && isfinite(R.visc) && R.visc == 1
    D.visc = 1;  D.ucmd = uB;  D.rms = sqrt(mean((uB - acuan).^2));
else
    D.visc = 0;  D.ucmd = uA;  D.rms = sqrt(mean((uA - acuan).^2));
end
D.maks = max(abs(D.ucmd - acuan));

a = D.ucmd - mean(D.ucmd);
b = acuan  - mean(acuan);
if sum(a.^2) > 0 && sum(b.^2) > 0
    D.korelasi = sum(a.*b)/sqrt(sum(a.^2)*sum(b.^2));
end
end
