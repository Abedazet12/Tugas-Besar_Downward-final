function z = rk4_prop(z,u,P,Ts,nsub)
%RK4_PROP Majukan state satu periode kendali dengan RK4 dan input ditahan.
%
%   z = RK4_PROP(z,u,P,Ts,nsub)
%
%   z   : 4 x N keadaan, u : 1 x N duty (ZOH selama satu periode Ts)
%   Ts  : periode kendali [s];  nsub : jumlah sub-langkah RK4 (h = Ts/nsub)
%
%   Sama dengan predict() di swingup_core.cpp (nsub = 2, h = 1 ms).

h = Ts/nsub;
for i = 1:nsub
    k1 = plant_deriv(z,          u, P);
    k2 = plant_deriv(z + 0.5*h*k1, u, P);
    k3 = plant_deriv(z + 0.5*h*k2, u, P);
    k4 = plant_deriv(z + h*k3,     u, P);
    z = z + (h/6)*(k1 + 2*k2 + 2*k3 + k4);
end
end
