function [uff, ffs] = ff_cart(ufb,z,P,cfg,mode,ffs,mask,stuck)
%FF_CART Kompensasi gesek cart, statis maupun dinamis.
%
%   [uff,ffs] = FF_CART(ufb,z,P,cfg,mode,ffs,mask,stuck)
%
%   uff  : 1 x N duty tambahan; nol di luar mask
%   ufb  : 1 x N duty umpan balik (dipakai mode 'sign' dan 'pulse')
%   z    : 4 x N state (z(3,:) = kecepatan cart, biasanya dari ELO)
%   mode :
%     'none'  : tanpa kompensasi Coulomb, hanya suku viskos bila ffBeq = 1
%     'sign'  : u_ff = ffGain*(Fk/ku)*tanh(ffSharp*u_fb)
%     'vel'   : u_ff = ffGain*(Fk/ku)*tanh(xdot/vs)
%     'strib' : u_ff = ffGain*(Fh/ku)*tanh(xdot/vs) dengan
%               Fh = Fk + kappa*(Fs-Fk)*exp(-(xdot/vsS)^2)
%               (kebalikan kurva Stribeck; kappa = 0 memberi 'vel')
%     'pulse' : 'vel' ditambah pulsa breakaway. Bila cart terdeteksi diam
%               (stuck) sementara umpan balik masih menuntut gerak, duty
%               total dipaksa ke arah tuntutan itu sebesar A = mFs*Fs/ku
%               selama Tp, lalu jeda Tc sebelum boleh memicu lagi.
%   ffs  : state feedforward dinamis (lihat ff_state.m); [] = mulai baru
%   mask : kolom yang dihitung (default semua kolom)
%   stuck: 1 x N logis, cart diam menurut pengukuran posisi. Bila kosong,
%          dipakai ambang kecepatan |xdot| < vDet.
%
%   Suku viskos (cfg.ffBeq = 1) selalu ditambahkan pada semua mode:
%     u_ff = u_ff + ffBeq*(beq/ku)*xdot.
%
%   Parameter mode dinamis dibaca dari cfg dengan nilai bawaan berikut:
%     cfg.ffDynKappa    = 0.70  porsi hump Stribeck yang dikompensasi
%     cfg.ffDynVs       = 0.020 lebar transisi Stribeck [m/s]
%     cfg.ffDynFsMargin = 1.05  pengali Fs untuk pulsa breakaway
%     cfg.ffDynTpulse   = 0.025 lama pulsa [s]
%     cfg.ffDynTcool    = 0.150 jeda antar pulsa [s]
%     cfg.ffDynUdem     = 0.050 ambang |u_fb| agar pulsa boleh dipicu [duty]
%     cfg.ffDynVdet     = 0.005 ambang diam bila 'stuck' tidak diberikan [m/s]

n = size(z,2);
if nargin < 6 || isempty(ffs),   ffs  = ff_state(n); end
if nargin < 7 || isempty(mask),  mask = true(1,n);   end
vDet = cfgget(cfg,'ffDynVdet',0.005);
if nargin < 8 || isempty(stuck), stuck = abs(z(3,:)) < vDet; end
m = mask & true(1,n);

uff = zeros(1,n);
switch mode
    case 'sign'
        uff(m) = cfg.ffGain*(P.Fk/P.ku)*tanh(cfg.ffSharp*ufb(m));
    case 'vel'
        uff(m) = cfg.ffGain*(P.Fk/P.ku)*tanh(z(3,m)/P.vs);
    case 'strib'
        kap = cfgget(cfg,'ffDynKappa',0.70);
        vsS = cfgget(cfg,'ffDynVs',0.020);
        Fh  = P.Fk + kap*(P.Fs - P.Fk)*exp(-(z(3,m)/vsS).^2);
        uff(m) = cfg.ffGain*(Fh/P.ku).*tanh(z(3,m)/P.vs);
    case 'pulse'
        [uff, ffs] = pulse_term(uff,ufb,z,P,cfg,m,stuck,ffs);
    case 'none'
        % hanya suku viskos
    otherwise
        error('ff_cart:mode','mode tidak dikenal: %s',mode);
end
uff(m) = uff(m) + cfg.ffBeq*(P.beq/P.ku)*z(3,m);
end

%% ---------------------------------------------------------------------
function [uff, ffs] = pulse_term(uff,ufb,z,P,cfg,m,stuck,ffs)
%PULSE_TERM Bagian pulsa dari mode 'pulse': timer, pemicu, dan penimpaan.
dt   = cfg.Ts;
Tp   = cfgget(cfg,'ffDynTpulse',0.025);
Tc   = cfgget(cfg,'ffDynTcool',0.150);
Udem = cfgget(cfg,'ffDynUdem',0.050);
mFs  = cfgget(cfg,'ffDynFsMargin',1.05);
A    = mFs*P.Fs/P.ku;

% basis Coulomb kinetik (sama dengan mode 'vel') di kolom mask
uff(m) = cfg.ffGain*(P.Fk/P.ku)*tanh(z(3,m)/P.vs);

% majukan timer pulsa dan jeda
ffs.tPulse(m) = max(ffs.tPulse(m) - dt, 0);
ffs.tCool(m)  = max(ffs.tCool(m)  - dt, 0);
ffs.tPulseTot(m) = ffs.tPulseTot(m) + dt*(ffs.tPulse(m) > 0);

% pemicu pulsa: cart diam, tidak sedang pulsa/jeda, umpan balik menuntut
fire = m & stuck & ffs.tPulse <= 0 & ffs.tCool <= 0 & abs(ufb) >= Udem;
if any(fire)
    ffs.dir(fire)    = sign(ufb(fire));
    ffs.tPulse(fire) = Tp;
    ffs.tCool(fire)  = Tp + Tc;
    ffs.nFire(fire)  = ffs.nFire(fire) + 1;
end

% pulsa aktif menimpa basis: duty total dipaksa ke arah tuntutan sebesar A
act = m & ffs.tPulse > 0 & ffs.dir ~= 0;
uff(act) = ffs.dir(act).*max(0, A - abs(ufb(act)));
end

%% ---------------------------------------------------------------------
function v = cfgget(cfg,name,def)
if isfield(cfg,name) && ~isempty(cfg.(name))
    v = cfg.(name);
else
    v = def;
end
end
