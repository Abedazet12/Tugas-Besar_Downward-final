function [z,d] = st_advance(z,u,P,nsub,h,stkPrevIn)
%ST_ADVANCE Satu periode kendali plant varian gesek statik.
%
%   [z,d] = ST_ADVANCE(z,u,P,nsub,h)
%   [z,d] = ST_ADVANCE(z,u,P,nsub,h,stkPrevIn)
%
%   Langkah RK4 dengan input ditahan (ZOH) seperti sw_sim_core.m, tetapi
%   status lengket/lepas ditentukan di awal setiap sub-langkah dan dipakai
%   untuk keempat tahap RK4 sub-langkah itu. Selama lengket kecepatan cart
%   dipaksa tepat nol supaya tidak ada creep numerik.
%
%   stkPrevIn (opsional) = status lengket pada akhir periode sebelumnya,
%   dipakai agar perpindahan lengket->lepas di batas periode ikut terhitung.
%
%   Keluaran d:
%     .nStuck  jumlah sub-langkah lengket seluruh kolom
%     .nSlip   jumlah sub-langkah lepas seluruh kolom
%     .nBreak  jumlah perpindahan lengket -> lepas (breakaway) seluruh kolom
%     .stkCnt  jumlah sub-langkah lengket per kolom (1 x N)
%     .brkCnt  jumlah breakaway per kolom (1 x N)
%     .stkEnd  status lengket pada akhir periode (1 x N logical)
%     .FreqMax |F_req| maksimum selama lengket [N]

if nargin < 4 || isempty(nsub), nsub = 2; end
if nargin < 5 || isempty(h)
    error('st_advance:h','h (panjang sub-langkah) wajib diisi.');
end
N  = size(z,2);
if nargin < 6 || isempty(stkPrevIn), stkPrevIn = false(1,N); end

prev = stkPrevIn(:).';
nStuck = 0;  nSlip = 0;  nBreak = 0;
stkCnt = zeros(1,N);  brkCnt = zeros(1,N);
FreqMax = zeros(1,N);

for j = 1:nsub
    [stk,Freq] = stick_mask(z,u,P);
    nb = prev & ~stk;                     % lengket -> lepas
    nBreak = nBreak + sum(nb);
    brkCnt = brkCnt + double(nb);
    prev   = stk;
    nStuck = nStuck + sum(stk);
    nSlip  = nSlip  + sum(~stk);
    stkCnt = stkCnt + double(stk);
    if any(stk)
        FreqMax(stk) = max(FreqMax(stk), abs(Freq(stk)));
        z(3,stk) = 0;                    % kecepatan cart lengket tepat nol
    end

    k1 = st_deriv(z,           u,P,stk);
    k2 = st_deriv(z + 0.5*h*k1,u,P,stk);
    k3 = st_deriv(z + 0.5*h*k2,u,P,stk);
    k4 = st_deriv(z +     h*k3,u,P,stk);
    z  = z + (h/6)*(k1 + 2*k2 + 2*k3 + k4);

    if any(stk), z(3,stk) = 0; end
end

d = struct('nStuck',nStuck,'nSlip',nSlip,'nBreak',nBreak, ...
           'stkCnt',stkCnt,'brkCnt',brkCnt,'stkEnd',prev,'FreqMax',FreqMax);
end

%% ---------------------------------------------------------------------
function [stk,Freq] = stick_mask(z,u,P)
%STICK_MASK Status lengket dan gaya penahan yang diperlukan lantai.
%   F_req = ku*u - ml*sin(phi)*phidot^2 + ml*cos(phi)*phi_dd_lock
%   Cart lengket bila |xdot| < vStick dan |F_req| <= Fs.
v   = z(3,:);
phi = z(2,:);
w   = z(4,:);
s   = sin(phi);
c   = cos(phi);
phiddL = (-P.Bth*w - P.Tk*tanh(w/P.ws) + P.mgl*s)/P.Jp;  % poros terkunci
Freq   = P.ku*u - P.ml*s.*w.^2 + P.ml*c.*phiddL;
stk    = abs(v) < P.vStick & abs(Freq) <= P.Fs;
end
