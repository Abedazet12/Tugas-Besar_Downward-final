function [u, m] = modulator_pdm(uCmd, m)
%MODULATOR_PDM Modulasi kerapatan pulsa (sigma-delta orde-1) duty motor.
%
%   [u, m] = MODULATOR_PDM(uCmd, m)
%
%   uCmd : duty yang DIMINTA hukum kendali, |uCmd| <= 1 (keluaran LQR +
%          feedforward, sudah disaturasi)
%   m    : state modulator (struct) dengan medan
%            aktif : true bila modulasi dinyalakan pada langkah ini
%            acc   : akumulator galat [-]
%            u     : nilai yang sedang ditahan (tahanan antar pembaruan)
%            n     : penghitung sampel
%            hold  : jumlah sampel per pembaruan (1 = tiap sampel kendali)
%            amp   : amplitudo pulsa (bawaan 1). Dengan amp < 1, pulsa
%                    bernilai +amp / -amp, sehingga puncak duty dan puncak
%                    arus turun, tetapi rata-rata tetap mengikuti uCmd selama
%                    |uCmd| <= amp. PDM berhenti bekerja bila amp < u0.
%   u    : duty yang DITERAPKAN ke motor
%
%   Saat m.aktif = false, u = uCmd (duty kontinu seperti PWM sekarang).
%
%   Saat aktif, u hanya bernilai +amp atau -amp (tegangan tetap, arah saja
%   yang dipilih) dan rata-rata lokalnya mengikuti uCmd:
%
%       acc <- acc + uCmd
%       acc >= 0 -> u = +amp, acc <- acc - amp
%       acc <  0 -> u = -amp, acc <- acc + amp
%
%   Karena |acc| < amp selalu, rata-rata N sampel memenuhi
%       mean(u) = uCmd + (acc_awal - acc_akhir)/N,  galat <= 2*amp/N.
%
%   Alasan fisis: dengan |u| = 1 setiap sampel, gaya |ku*u| = 5,67 N selalu
%   di atas Fs = 3,97 N, sehingga gesekan statik tidak pernah mengunci cart.
%   Gesekan yang bekerja menjadi kinetik (Fk) - persis yang diasumsikan
%   deriv() pada firmware, plant_deriv.m, dan feedforward (Fk/ku).
%
%   Penggunaan di firmware: modulator harus dipasang SEBELUM langkah (6b)
%   swingup_core.cpp yang menyimpan uPrev1/uPrev2, supaya prediksi dua
%   langkah estimator memakai duty yang benar-benar diterapkan.
%
%   Lihat juga SIM_KASKADE_ALT.

m.uCmd = uCmd;      % disimpan supaya pemanggil bisa membandingkan diminta vs diterapkan

if m.aktif
    if mod(m.n, m.hold) == 0
        amp = 1;
        if isfield(m, 'amp') && ~isempty(m.amp), amp = m.amp; end
        uC = uCmd;
        if uC >  amp, uC =  amp; end
        if uC < -amp, uC = -amp; end
        m.acc = m.acc + uC;
        if m.acc >= 0
            m.u   =  amp;
            m.acc = m.acc - amp;
        else
            m.u   = -amp;
            m.acc = m.acc + amp;
        end
    end
    u = m.u;
else
    u = uCmd;
end
m.n = m.n + 1;
end
