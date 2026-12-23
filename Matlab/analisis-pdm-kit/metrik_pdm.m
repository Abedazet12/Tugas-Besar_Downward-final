function M = metrik_pdm(R, A, i0, i1)
%METRIK_PDM Metrik satu jendela waktu dari satu log fase balance.
%
%   M = METRIK_PDM(R, A, i0, i1)
%
%   R  : keluaran MUAT_LOG_PDM;  A : keluaran PARAMETER_PDM_KIT
%   i0 : indeks sampel pertama jendela;  i1 : indeks sampel terakhir
%
%   PENTING - dua macam duty yang dibedakan di sini:
%     u   (R.u)     : duty YANG DITERAPKAN. Pada PDM selalu +-UMAX (modulasi),
%                     pada PWM = duty kontinu. Hanya bermakna untuk PWM.
%     uCmd          : duty YANG DIMINTA hukum kendali, disusun ulang dari state
%                     estimasi terekam oleh PADANKAN_DUTY. Inilah ukuran usaha
%                     kendali yang sebanding antara PDM dan PWM.
%     R.uMean       : rata-rata 210 ms dari u TERAPAN yang terekam pada 100 Hz.
%                     Pada PDM nilai ini TIDAK dapat dipakai sebagai duty yang
%                     diminta. Buktinya dari data: uMean hanya berkelipatan
%                     1/21 dan mencapai +-0,90 sementara hukum kendali menuntut
%                     0,4-0,5; RMS galatnya 0,39-0,48. Sebabnya, pulsa PDM
%                     berjalan 500 Hz dan telemetri mencuplik tiap sampel ke-5
%                     sehingga fase pulsa terkunci ke cuplikan: jaminan
%                     mean(N langkah) = uCmd +- 2/N hanya berlaku untuk N
%                     langkah kendali berurutan, bukan untuk subsampelnya.
%
%   Keluaran M (skalar semua; NaN bila tak terdefinisi):
%     t0,t1,dur,n     : batas dan panjang jendela [s, sampel]
%     p2p,rms,maks    : jangkauan, simpangan baku, |simpangan| terbesar xm
%                       terhadap rata-ratanya [mm]
%     p2p_geser_med, p2p_geser_p90 : median dan persentil 90 dari p2p geser
%                       1 s sepanjang jendela [mm] - ukuran amplitudo yang
%                       tidak dikuasai satu lonjakan
%     phi_p2p,phi_rms,phi_maks : sama untuk phi = theta-pi [deg]
%     rho             : korelasi xm dengan phi [-]
%     u_cmd_rms, u_cmd_absmean, u_cmd_maks : duty yang DIMINTA [-]
%     cmd_sat         : bagian waktu |uCmd| >= 0,98 (kendali menuntut saturasi)
%     u_app_rms, app_sat : duty yang DITERAPKAN dan bagian |u| >= 0,98
%     dead_cmd, dead_app : bagian waktu |uCmd| < u0 dan |u| < u0 (di bawah
%                       duty breakaway Fs/ku) [-]
%     kin_cmd         : bagian waktu |uCmd| < Fk/ku [-]
%     uMean_bias      : RMS(uMean - uCmd) - ukuran galat cuplik PDM [-]
%     diam_frac, diam_maks, diam_n : bagian waktu cart diam, durasi diam
%                       terpanjang, dan jumlah episode diam [-]
%     fdom, adom      : puncak utama spektrum xm [Hz, mm]
%     f1,a1,f2,a2     : dua puncak teratas spektrum xm [Hz, mm]
%     diam_dur        : durasi semua episode diam [s]
%     ucmd, resid     : duty susun ulang dan RMS galat terhadap acuannya
%
%   Definisi "cart diam": jangkauan xm dalam jendela 50 ms (A.nDiam sampel)
%   <= 1,05 count encoder (41,7 um). Dipakai jangkauan, bukan kecepatan,
%   supaya tidak bergantung pada penyaring turunan.
%
%   Lihat juga MUAT_LOG_PDM, SPEKTRUM_LOKAL, PUNCAK_SPEKTRUM, PADANKAN_DUTY.

M = struct('t0', NaN, 't1', NaN, 'dur', 0, 'n', 0, ...
    'p2p', NaN, 'p2p_geser_med', NaN, 'p2p_geser_p90', NaN, ...
    'rms', NaN, 'maks', NaN, ...
    'phi_p2p', NaN, 'phi_rms', NaN, 'phi_maks', NaN, 'rho', NaN, ...
    'u_cmd_rms', NaN, 'u_cmd_absmean', NaN, 'u_cmd_maks', NaN, 'cmd_sat', NaN, ...
    'u_app_rms', NaN, 'app_sat', NaN, ...
    'dead_cmd', NaN, 'dead_app', NaN, 'kin_cmd', NaN, 'uMean_bias', NaN, ...
    'diam_frac', NaN, 'diam_maks', NaN, 'diam_n', 0, 'diam_dur', [], ...
    'fdom', NaN, 'adom', NaN, 'f1', NaN, 'a1', NaN, 'f2', NaN, 'a2', NaN, ...
    'ucmd', NaN, 'resid', NaN);

i1 = min(i1, numel(R.t));
if i0 < 1 || i1 <= i0
    return;
end
sl = (i0:i1).';
t  = R.t(sl);
xm = R.xm(sl);
ph = R.phi(sl);
u  = R.u(sl);
uM = R.uMean(sl);
Ts = median(diff(R.t));

M.t0 = t(1); M.t1 = t(end); M.dur = t(end) - t(1); M.n = numel(t);

% ---------------------- gerak cart dan pendulum -------------------------
xr = xm - mean(xm);
M.p2p  = 1000*(max(xm) - min(xm));
M.rms  = 1000*std(xm);
M.maks = 1000*max(abs(xr));
M.phi_p2p  = rad2deg(max(ph) - min(ph));
M.phi_rms  = rad2deg(std(ph));
M.phi_maks = rad2deg(max(abs(ph)));
a = xr - mean(xr);  b = ph - mean(ph);
if sum(a.^2) > 0 && sum(b.^2) > 0
    M.rho = sum(a.*b)/sqrt(sum(a.^2)*sum(b.^2));
end

% ---------------------- duty diminta (susun ulang hukum) ----------------
D = padankan_duty(R, A, i0, i1);
uc = D.ucmd;
M.ucmd  = uc;
M.resid = D.rms;

M.u_cmd_rms     = sqrt(mean(uc.^2));
M.u_cmd_absmean = mean(abs(uc));
M.u_cmd_maks    = max(abs(uc));
M.cmd_sat       = mean(abs(uc) >= A.uSat);
M.dead_cmd      = mean(abs(uc) < A.u0);
M.kin_cmd       = mean(abs(uc) < A.uKin);

% ---------------------- duty diterapkan --------------------------------
M.u_app_rms = sqrt(mean(u.^2));
M.app_sat   = mean(abs(u) >= A.uSat);
M.dead_app  = mean(abs(u)  < A.u0);

% Galat rata-rata terekam vs duty diminta: pada PDM inilah ukuran cuplik.
M.uMean_bias = sqrt(mean((uM - uc).^2));

% ---------------------- amplitudo robust ---------------------------------
% p2p satu jendela mudah dikuasai satu lonjakan. Karena itu dihitung juga
% p2p GESER 1 s: median dan persentil 90 sepanjang jendela. Median inilah
% ukuran amplitudo yang sebanding antar run; p2p jendela tetap dilaporkan
% untuk kesinambungan dengan analisis sebelumnya.
nG = max(3, round(1.0 / Ts));
if numel(xm) >= nG
    gmax = movmax(xm, [nG-1 0]);
    gmin = movmin(xm, [nG-1 0]);
    pg = 1000*(gmax(nG:end) - gmin(nG:end));
    M.p2p_geser_med = median(pg);
    pg = sort(pg);
    M.p2p_geser_p90 = pg(max(1, ceil(0.9*numel(pg))));
end

% ---------------------- episode cart diam -------------------------------
q = A.P.xpc;                     % satu count encoder cart [m]
jmax = movmax(xm, [A.nDiam 0]);
jmin = movmin(xm, [A.nDiam 0]);
diam = (jmax - jmin) <= 1.05*q;
M.diam_frac = mean(diam);

d = diff([false; diam(:); false]);
iA = find(d == 1);
iB = find(d == -1) - 1;
if ~isempty(iA)
    M.diam_dur = (iB - iA + 1) * Ts;
end
M.diam_n    = numel(M.diam_dur);
M.diam_maks = max([0; M.diam_dur(:)]);

% ---------------------- spektrum ----------------------------------------
[~, ~, fdom, adom] = spektrum_lokal(xm, 1/Ts, A.pita);
M.fdom = fdom;
M.adom = 1000*adom;
P = puncak_spektrum(xm, 1/Ts, A.pita, 2);
M.f1 = P.f(1); M.a1 = 1000*P.a(1);
M.f2 = P.f(2); M.a2 = 1000*P.a(2);
end
