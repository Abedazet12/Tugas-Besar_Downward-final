function [TH, OM] = sim_poros_batch(p, th0, N, fs, om0)
%SIM_POROS_BATCH Simulasi osilasi pendulum dengan poros terkunci, banyak run.
%
%   Model (Protokol rev3.0 Pers. 17):
%       Jp thddot = -bth om - Tk tanh(om/ws) - b2 om|om| - mgl sin(th)
%
%   [TH, OM] = sim_poros_batch(p, th0, N, fs, om0)
%     p    : struct dengan medan Jp, bth, Tk, b2 (boleh 0), mgl, ws
%     th0  : 1 x R sudut awal [rad] untuk tiap run
%     N    : jumlah langkah (semua run sama panjang)
%     fs   : laju cuplik [Hz]
%     om0  : 1 x R kecepatan sudut awal [rad/s], default 0
%   TH, OM : N x R sudut [rad] dan kecepatan sudut [rad/s]
%
%   Integrasi RK4 langkah 1/fs.

R  = numel(th0);
if nargin < 5 || isempty(om0), om0 = zeros(1, R); end
h  = 1/fs;
Jp = p.Jp; bth = p.bth; Tk = p.Tk; b2 = p.b2; mgl = p.mgl; ws = p.ws;

TH = zeros(N, R);
OM = zeros(N, R);
th = th0(:).';
om = om0(:).';
TH(1, :) = th;
OM(1, :) = om;

for k = 1:N-1
    a1 = acc(om,           th, Jp, bth, Tk, b2, mgl, ws);
    th2 = th + 0.5*h*om;
    om2 = om + 0.5*h*a1;
    a2 = acc(om2,          th2, Jp, bth, Tk, b2, mgl, ws);
    th3 = th + 0.5*h*om2;
    om3 = om + 0.5*h*a2;
    a3 = acc(om3,          th3, Jp, bth, Tk, b2, mgl, ws);
    th4 = th + h*om3;
    om4 = om + h*a3;
    a4 = acc(om4,          th4, Jp, bth, Tk, b2, mgl, ws);

    th = th + (h/6) * (om + 2*om2 + 2*om3 + om4);
    om = om + (h/6) * (a1 + 2*a2 + 2*a3 + a4);
    TH(k+1, :) = th;
    OM(k+1, :) = om;
end
end


% ======================================================================
function a = acc(om, th, Jp, bth, Tk, b2, mgl, ws)
%ACC Percepatan sudut pendulum.
a = (-bth*om - Tk*tanh(om/ws) - b2*om.*abs(om) - mgl*sin(th)) / Jp;
end
