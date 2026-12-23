function a = wrap_pi(a)
%WRAP_PI Bungkus sudut ke rentang (-pi, pi].
%
%   a = WRAP_PI(a) bekerja elementwise untuk skalar maupun larik.
%   Identik dengan Matlab/bersama/wrap_pi.m dan wrapPi() di swingup_core.cpp.

a = mod(a + pi, 2*pi) - pi;
end
