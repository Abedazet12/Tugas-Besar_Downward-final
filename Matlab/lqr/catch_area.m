function R = catch_area(K,P,Z0,opt)
%CATCH_AREA Sapuan daerah catch kontroler balance LQR (simulasi tertutup).
%
%   R = CATCH_AREA(K,P,Z0,opt)
%
%   K  : gain LQR 1x4 (duty per [m rad m/s rad/s])
%   P  : parameter plant (parameter_plant)
%   Z0 : 4 x N keadaan awal, z = [x; phi; xdot; phidot]
%   opt: setelan (semua opsional, ada bawaannya):
%        .Ts .nsub .tEnd .tHold .band .xLim .phiFall .uMax .ff .ffGain
%
%   Kriteria "tertangkap" (dokumen LQR Tabel 2, disesuaikan ke batas
%   firmware |x| <= 0.100 m):
%     |x| <= xLim sepanjang simulasi, tidak jatuh (|phi| < phiFall),
%     dan |x| <= 0.05 m, |phi| <= 0.017 rad, |xdot| <= 0.05 m/s,
%     |phidot| <= 0.10 rad/s bertahan tHold detik terakhir dari tEnd.
%
%   Umpan balik memakai state sebenarnya (batas atas kinerja; pengaruh
%   estimator diuji terpisah di simulasi_swingup). Feedforward gesek sama
%   dengan firmware fase balance:
%     u = -K*z + ffGain*(Fk/ku)*tanh(xdot/vs) + (beq/ku)*xdot
%
%   Keluaran R: .ok (1xN logical), .frac, .maxX, .fell, .tOut, .band

if nargin < 4, opt = struct(); end
def = struct('Ts',2e-3, 'nsub',2, 'tEnd',6.0, 'tHold',0.8, ...
             'band',[0.050 0.017 0.050 0.100], 'xLim',0.100, ...
             'phiFall',1.20, 'uMax',1.0, 'ff',true, 'ffGain',1.0, 'ffP',[]);
fn = fieldnames(def);
for i = 1:numel(fn)
    if ~isfield(opt,fn{i}), opt.(fn{i}) = def.(fn{i}); end
end
if isempty(opt.ffP), opt.ffP = P; end

N  = size(Z0,2);
nT = round(opt.tEnd/opt.Ts);
Z  = Z0;

maxX     = zeros(1,N);
fell     = false(1,N);
tOut     = -inf(1,N);
uAbsMax  = zeros(1,N);

for i = 1:nT
    t = (i-1)*opt.Ts;
    u = -K*Z;
    if opt.ff
        u = u + opt.ffGain*(opt.ffP.Fk/opt.ffP.ku)*tanh(Z(3,:)/opt.ffP.vs) + ...
                (opt.ffP.beq/opt.ffP.ku)*Z(3,:);
    end
    u = min(max(u,-opt.uMax),opt.uMax);
    uAbsMax = max(uAbsMax, abs(u));

    Z = rk4_prop(Z,u,P,opt.Ts,opt.nsub);

    maxX = max(maxX, abs(Z(1,:)));
    ph   = wrap_pi(Z(2,:));
    out  = abs(Z(1,:)) > opt.band(1) | abs(ph) > opt.band(2) | ...
           abs(Z(3,:)) > opt.band(3) | abs(Z(4,:)) > opt.band(4);
    tOut(out) = t;
    fell = fell | abs(ph) > opt.phiFall;
end

ok = ~fell & maxX <= opt.xLim & (tOut <= opt.tEnd - opt.tHold);

R.ok      = ok;
R.frac    = mean(ok);
R.maxX    = maxX;
R.fell    = fell;
R.tOut    = tOut;
R.uAbsMax = uAbsMax;
R.band    = opt.band;
R.opt     = opt;
end
