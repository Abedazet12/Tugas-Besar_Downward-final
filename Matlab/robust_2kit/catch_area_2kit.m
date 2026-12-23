function R = catch_area_2kit(K,Pplant,Pnom,Z0,opt)
%CATCH_AREA_2KIT Sapuan daerah catch kontroler balance LQR (simulasi tertutup).
%
%   R = CATCH_AREA_2KIT(K,Pplant,Pnom,Z0,opt)
%
%   K      : gain LQR 1x4 (duty per [m rad m/s rad/s])
%   Pplant : parameter plant yang disimulasikan (kit2/kit3/varian)
%   Pnom   : parameter yang dipercaya kontroler (feedforward gesek)
%   Z0     : 4 x N keadaan awal, z = [x; phi; xdot; phidot]
%   opt    : .Ts .nsub .tEnd .tHold .band .xLim .phiFall .uMax .ff .ffGain
%
%   Kriteria "tertangkap" (sama dengan Matlab/lqr/catch_area.m):
%     |x| <= xLim sepanjang simulasi, tidak jatuh, dan keadaan berada dalam
%     pita band = [|x| |phi| |xdot| |phidot|] pada tHold detik terakhir.
%
%   Umpan balik memakai state sebenarnya (batas atas kinerja; pengaruh
%   estimator diuji di uji_robust_2kit). Feedforward gesek sama dengan
%   fase balance firmware, memakai Pnom (parameter yang dipercaya kontroler):
%     u = -K*z + ffGain*(Fk/ku)*tanh(xdot/vs) + (beq/ku)*xdot
%
%   Keluaran R: .ok (1xN) .frac .maxX .fell .tOut .uSat .uRms .uMax

if nargin < 5, opt = struct(); end
def = struct('Ts',2e-3, 'nsub',2, 'tEnd',5.0, 'tHold',0.8, ...
             'band',[0.050 0.017 0.050 0.100], 'xLim',0.100, ...
             'phiFall',1.20, 'uMax',1.0, 'ff',true, 'ffGain',1.0);
fn = fieldnames(def);
for i = 1:numel(fn)
    if ~isfield(opt,fn{i}), opt.(fn{i}) = def.(fn{i}); end
end

N   = size(Z0,2);
nT  = round(opt.tEnd/opt.Ts);
Z   = Z0;

maxX = zeros(1,N);
fell = false(1,N);
tOut = -inf(1,N);
uSat = zeros(1,N);
uSq  = zeros(1,N);

ffk = opt.ffGain*(Pnom.Fk/Pnom.ku);
ffb = Pnom.beq/Pnom.ku;

for i = 1:nT
    t = (i-1)*opt.Ts;
    u = -K*Z;
    if opt.ff
        u = u + ffk*tanh(Z(3,:)/Pnom.vs) + ffb*Z(3,:);
    end
    u = min(max(u,-opt.uMax),opt.uMax);

    uSat = uSat + (abs(u) >= 0.999*opt.uMax);
    uSq  = uSq + u.^2;

    Z = plant_2kit(Z,u,Pplant,opt.Ts,opt.nsub);

    maxX = max(maxX, abs(Z(1,:)));
    ph   = wrap_pi(Z(2,:));
    out  = abs(Z(1,:)) > opt.band(1) | abs(ph) > opt.band(2) | ...
           abs(Z(3,:)) > opt.band(3) | abs(Z(4,:)) > opt.band(4);
    tOut(out) = t;
    fell = fell | abs(ph) > opt.phiFall;
end

ok = ~fell & maxX <= opt.xLim & (tOut <= opt.tEnd - opt.tHold);

R.ok    = ok;
R.frac  = mean(ok);
R.maxX  = maxX;
R.fell  = fell;
R.tOut  = tOut;
R.uSat  = uSat/nT;
R.uRms  = sqrt(uSq/nT);
R.uMax  = 0;   % disediakan pemanggil bila perlu (tidak disimpan tiap langkah)
R.band  = opt.band;
end
