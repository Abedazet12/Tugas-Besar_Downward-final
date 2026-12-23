function z = rk4_prop_2kit(z,u,P,Ts,nsub)
%RK4_PROP_2KIT Majukan state satu periode kendali dengan RK4, input ditahan.
%
%   z = RK4_PROP_2KIT(z,u,P,Ts,nsub)
%
%   z : 4 x N keadaan, u : 1 x N duty (ZOH satu periode Ts)
%   Ts : periode kendali [s]; nsub : jumlah sub-langkah (h = Ts/nsub)
%
%   Padanan predict() di swingup_core.cpp (nsub = 2, h = 1 ms). Memakai
%   model halus plant_deriv_2kit; sama dengan Matlab/bersama/rk4_prop.m.

h = Ts/nsub;
for i = 1:nsub
    k1 = plant_deriv_2kit(z,             u, P);
    k2 = plant_deriv_2kit(z + 0.5*h*k1,  u, P);
    k3 = plant_deriv_2kit(z + 0.5*h*k2,  u, P);
    k4 = plant_deriv_2kit(z + h*k3,      u, P);
    z = z + (h/6)*(k1 + 2*k2 + 2*k3 + k4);
end
end
