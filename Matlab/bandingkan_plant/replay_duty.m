function R = replay_duty(P, tlog, ulog, z0, Ts, nsub, tdec)
%REPLAY_DUTY Mainkan ulang duty terekam pada satu model plant (loop terbuka).
%
%   R = REPLAY_DUTY(P, tlog, ulog, z0, Ts, nsub, tdec)
%
%   Metode ini adalah bentuk paling langsung dari uji Protokol 4.10 butir 4
%   ("simulasikan model final dengan duty terukur"): kontroler dan estimator
%   dikeluarkan dari loop, sehingga yang diuji HANYA model plant-nya.
%
%   tlog, ulog : duty terekam (laju 1/(Ts*tdec), biasanya 100 Hz)
%   z0         : keadaan awal [x; phi; xdot; phidot]
%   Ts, nsub   : periode kendali dan jumlah sub-langkah RK4 (2 ms, 2)
%   tdec       : desimasi log (5 = 100 Hz)
%
%   Keluaran R: t, x, phi, u (semua pada laju log), plus tDiv (waktu saat
%   |x_model - x_log| pertama melewati 20 mm; diisi pemanggil).

nT = round(tlog(end)/Ts);
nLog = floor(nT/tdec);
t = zeros(nLog, 1); x = zeros(nLog, 1); phi = zeros(nLog, 1); u = zeros(nLog, 1);

z = z0;
k = 0;
for i = 1:nT
    tt = (i-1)*Ts;
    % duty dari log, ditahan (ZOH) pada laju kendali
    iu = min(numel(ulog), max(1, floor(tt/(Ts*tdec)) + 1));
    uu = ulog(iu);

    if mod(i-1, tdec) == 0
        k = k + 1;
        if k > nLog, break; end
        t(k) = tt; x(k) = z(1); phi(k) = wrap_pi(z(2)); u(k) = uu;
    end
    z = plant_maju(z, uu, P, Ts, nsub);
end

R.t = t(1:k); R.x = x(1:k); R.phi = phi(1:k); R.u = u(1:k);
R.z0 = z0;
end
