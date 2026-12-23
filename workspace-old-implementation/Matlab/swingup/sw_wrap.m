function p = sw_wrap(p)
%SW_WRAP Bungkus sudut ke selang (-pi, pi].
%
%   Dipakai untuk menilai |phi| (sudut dari tegak) dan |theta| (sudut dari
%   bawah) setelah pendulum berputar penuh, dan untuk kriteria "tidak jatuh".
%   Dinamika plant sendiri tidak memerlukan pembungkusan karena hanya memakai
%   sin(phi) dan cos(phi).

p = mod(p + pi, 2*pi) - pi;
p(p <= -pi) = p(p <= -pi) + 2*pi;
end
