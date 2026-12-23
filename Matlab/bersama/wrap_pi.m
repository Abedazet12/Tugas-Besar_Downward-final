function a = wrap_pi(a)
%WRAP_PI Bungkus sudut ke rentang (-pi, pi].
%
%   a = WRAP_PI(a) bekerja untuk skalar maupun larik (elementwise).
%   Padanan wrapPi() di swingup_core.cpp.

a = mod(a + pi, 2*pi) - pi;
end
