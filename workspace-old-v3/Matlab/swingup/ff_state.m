function s = ff_state(n)
%FF_STATE State awal feedforward dinamis untuk N kolom simulasi.
%
%   s = FF_STATE(n)
%
%   Dipakai oleh ff_cart.m mode 'pulse'. Setiap medan adalah vektor 1 x n:
%     dir      : arah pulsa breakaway terakhir (+1 / -1)
%     tPulse   : sisa waktu pulsa aktif [s]
%     tCool    : sisa waktu jeda sebelum pulsa berikutnya [s]
%     nFire    : jumlah pulsa yang sudah dipicu
%     tPulseTot: akumulasi waktu pulsa aktif [s]
s = struct('dir', ones(1,n), 'tPulse', zeros(1,n), 'tCool', zeros(1,n), ...
           'nFire', zeros(1,n), 'tPulseTot', zeros(1,n));
end
