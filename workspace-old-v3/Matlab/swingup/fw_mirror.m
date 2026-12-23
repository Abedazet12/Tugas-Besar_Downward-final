function R = fw_mirror(cfgIn)
%FW_MIRROR Salinan MATLAB dari firmware esp32_swingup (urutan sama persis).
%
%   R = FW_MIRROR() menjalankan algoritme firmware pada plant nominal
%   (sw_deriv.m) untuk sembilan kondisi awal, dengan setelan bawaan
%   firmware: trigger tanpa kotak cart dan suku viskos aktif.
%
%   R = FW_MIRROR(cfgIn) memakai setelan:
%     cfgIn.trigCart  false = tiga syarat 6.1 saja (bawaan firmware)
%                     true  = ditambah kotak cart 30 mm / 0,15 m/s
%     cfgIn.visc      true  = suku viskos feedforward aktif
%     cfgIn.kick      true  = pulsa kick saat start
%     cfgIn.prec      'single' (bawaan, sama dengan float ESP32) atau 'double'
%     cfgIn.Tmax      horizon [s] (bawaan 14)
%     cfgIn.Z0        4 x N keadaan awal (bawaan sembilan titik desain)
%
%   Dengan prec = 'double', fungsi ini adalah salinan algoritme yang sama
%   tanpa pembulatan float32; keluarannya harus sama dengan sw_sim_core.m.
%   Dengan prec = 'single' (bawaan), yang diuji adalah perilaku pada
%   presisi float ESP32. Plant selalu double (model terverifikasi).
%
%   Keluaran R:
%     .t .x .phi .xhat .xdhat .phat .u .mode   riwayat (nT x N)
%     .tTrig .trig .ok .maxX .maxDE .nTrig .nOk

if nargin < 1 || isempty(cfgIn), cfgIn = struct(); end
if ~isfield(cfgIn,'trigCart'), cfgIn.trigCart = false;  end
if ~isfield(cfgIn,'visc'),     cfgIn.visc     = true;   end
if ~isfield(cfgIn,'kick'),     cfgIn.kick     = true;   end
if ~isfield(cfgIn,'prec'),     cfgIn.prec     = 'single'; end
if ~isfield(cfgIn,'Tmax'),     cfgIn.Tmax     = 14.0;   end
if ~isfield(cfgIn,'Z0')
    th0 = [-10 -5 0 5 10]*pi/180;
    Z0  = [zeros(1,5); th0 - pi; zeros(1,5); zeros(1,5)];
    Z0  = [Z0, [0; -pi+0.02; 0; 0.30], [0; -pi-0.02; 0; -0.30], ...
               [ 0.030; -pi; 0; 0], [-0.030; -pi; 0; 0]];
    cfgIn.Z0 = Z0;
end

pr = cfgIn.prec;
S  = @(x) cast(x, pr);          % semua besaran kendali memakai presisi ini

[P,cfg,G] = sw_params();
[Lelo,~,~] = sw_elo_design(P,cfg);

p = struct();
p.Mp = S(P.Mp); p.m = S(P.m); p.l = S(P.l); p.Jp = S(P.Jp);
p.ml = S(P.ml); p.ku = S(P.ku); p.beq = S(P.beq);
p.Fk = S(P.Fk); p.vs = S(P.vs); p.Bth = S(P.Bth);
p.Tk = S(P.Tk); p.ws = S(P.ws); p.g = S(P.g);
p.mgl = p.m*p.g*p.l;
p.Estar = S(2)*p.mgl;
p.ke = S(G.ke); p.ki = S(G.ki); p.aPump = S(G.aPump);
p.wRef = S(G.wRef); p.zRef = S(G.zRef);
p.xRefMax = S(G.xRefMax); p.barRef = S(G.barRef);
p.kp = S(G.kp); p.kd = S(G.kd); p.uSwMax = S(G.uSwMax);
p.ffGain = S(cfg.ffGain); p.ffSharp = S(cfg.ffSharp);
p.Tramp = S(cfg.Tramp); p.Tkick = S(cfg.Tkick);
p.uKick = S(cfg.uKick); p.IintMax = S(cfg.IintMax);
p.dEThr = S(cfg.dEThr); p.phiThr = S(cfg.phiThr);
p.cartBoxX = S(cfg.cartBox(1)); p.cartBoxV = S(cfg.cartBox(2));
p.uMax = S(cfg.uMax); p.xLim = S(cfg.xLim);
p.Ts = S(cfg.Ts); p.nsub = cfg.nsub;
p.K = S(G.K);
p.L = S(Lelo);

Z0 = cfgIn.Z0;
N  = size(Z0,2);
nT = round(double(cfgIn.Tmax) / double(p.Ts));

R.t = (0:nT-1).' * double(p.Ts);
R.x = zeros(nT,N); R.phi = R.x; R.xhat = R.x; R.u = R.x;
R.xdhat = R.x; R.phat = R.x;
R.mode = zeros(nT,N,'uint8');
R.tTrig = nan(1,N); R.trig = false(1,N); R.ok = false(1,N);
R.maxX = zeros(1,N); R.maxDE = zeros(1,N);

nKick = uint32(round(double(p.Tkick)/double(p.Ts)));

for j = 1:N
    z = Z0(:,j);
    xr = S(0); vr = S(0); integ = S(0);
    zh = zeros(4,1,pr);
    trig = false; cnt = 0; k = uint32(0); needInit = true;
    tLastOut = -inf; fell = false;

    for i = 1:nT
        yx  = S(round(double(z(1))/double(cfg.xpc))*double(cfg.xpc));
        thq = S(round(double(sw_wrap(z(2) + pi))/double(cfg.thpc))*double(cfg.thpc));
        phim = S(sw_wrap(double(thq) - pi));

        if needInit
            zh(1) = yx; zh(2) = phim; zh(3) = S(0); zh(4) = S(0); needInit = false;
        end

        phi = zh(2); w = zh(4);
        Ep = S(0.5)*p.Jp*w*w + p.mgl*(cos(phi)+S(1));
        dE = p.Estar - Ep;
        tNow = S(k)*p.Ts;

        if cfgIn.kick && k < nKick
            mode = uint8(1); ufb = p.uKick;
        elseif ~trig
            mode = uint8(2);
            cphi = cos(phi);
            B3loc = p.Jp*p.ku/(p.Mp*p.Jp - (p.ml*cphi)^2);
            aP = (p.ke*dE + p.ki*integ)*(w*cphi);
            aP = min(max(aP,-p.aPump),p.aPump);
            wStart = min(max(tNow/p.Tramp,S(0)),S(1));
            wb = min(max((p.xRefMax-abs(xr))/(p.xRefMax*(S(1)-p.barRef)), ...
                         S(0)),S(1));
            aP = aP*wStart*wb;
            aEff = aP - p.wRef*p.wRef*xr - S(2)*p.zRef*p.wRef*vr;
            vrNew = vr + p.Ts*aEff;
            xrNew = xr + p.Ts*vrNew;
            if abs(xrNew) > p.xRefMax
                xrNew = min(max(xrNew,-p.xRefMax),p.xRefMax); vrNew = S(0);
            end
            xr = xrNew; vr = vrNew;
            ufb = aEff/B3loc + p.kp*(xrNew-zh(1)) + p.kd*(vrNew-zh(3));
            ufb = min(max(ufb,-p.uSwMax),p.uSwMax);
        else
            mode = uint8(3);
            ufb = -(p.K(1)*zh(1) + p.K(2)*zh(2) + p.K(3)*zh(3) + p.K(4)*zh(4));
        end

        if mode == 1 || mode == 2
            uff = p.ffGain*(p.Fk/p.ku)*tanh(p.ffSharp*ufb);
        else
            uff = p.ffGain*(p.Fk/p.ku)*tanh(zh(3)/p.vs);
        end
        if cfgIn.visc, uff = uff + (p.beq/p.ku)*zh(3); end
        u = min(max(ufb+uff,-p.uMax),p.uMax);

        if ~trig
            hit = (abs(dE) <= p.dEThr*p.Estar) && ...
                  (abs(phi) <= p.phiThr) && ((phi*w) <= 0);
            if cfgIn.trigCart
                hit = hit && (abs(zh(1)) <= p.cartBoxX) && (abs(zh(3)) <= p.cartBoxV);
            end
            if hit, cnt = cnt + 1; else, cnt = 0; end
            if cnt >= 2
                trig = true; integ = S(0);
                R.tTrig(j) = R.t(i);
            end
        end

        % observer: inovasi pada estimasi waktu k, lalu propagasi dan koreksi
        innov = [yx - zh(1); S(sw_wrap(double(phim - zh(2))))];
        zh = fw_predict(zh, u, p, pr);
        zh = zh + p.L*innov;
        zh(2) = S(sw_wrap(double(zh(2))));

        if mode == 2
            integ = integ + p.Ts*dE;
            integ = min(max(integ,-p.IintMax),p.IintMax);
        end

        phiw = abs(sw_wrap(double(z(2))));
        R.x(i,j) = z(1);  R.phi(i,j) = z(2);
        R.xhat(i,j) = double(zh(1));  R.xdhat(i,j) = double(zh(3));
        R.phat(i,j) = double(zh(4));
        R.u(i,j) = double(u);  R.mode(i,j) = mode;
        R.maxX(j) = max(R.maxX(j), abs(z(1)));
        R.maxDE(j) = max(R.maxDE(j), abs(double(dE))/double(p.Estar));

        if trig && R.t(i) <= R.tTrig(j) + cfg.Tend
            out = abs(z(1)) > cfg.band(1) || phiw > cfg.band(2) || ...
                  abs(z(3)) > cfg.band(3) || abs(z(4)) > cfg.band(4);
            if out, tLastOut = R.t(i); end
            if phiw > cfg.phiFall, fell = true; end
        end

        z = fw_plant(z, double(u), P, cfg);
        k = k + 1;
    end

    R.trig(j) = trig;
    R.ok(j) = trig && (R.maxX(j) <= cfg.xLim + 1e-12) && ~fell && ...
              (tLastOut <= R.tTrig(j) + cfg.Tend - cfg.tHold + 1e-9);
end

R.nTrig = sum(R.trig);
R.nOk = sum(R.ok);
R.cfg = cfgIn;
end

% ---------------------------------------------------------------------
function zh = fw_predict(zh, u, p, pr)
S = @(x) cast(x, pr);
h = p.Ts/S(p.nsub);
for s = 1:p.nsub
    k1 = fw_deriv(zh, u, p);
    k2 = fw_deriv(zh + S(0.5)*h*k1, u, p);
    k3 = fw_deriv(zh + S(0.5)*h*k2, u, p);
    k4 = fw_deriv(zh + h*k3, u, p);
    zh = zh + (h/S(6))*(k1 + S(2)*k2 + S(2)*k3 + k4);
end
end

function dz = fw_deriv(z, u, p)
c = cos(z(2)); s = sin(z(2));
Ff = p.Fk*tanh(z(3)/p.vs);
Fp = p.Tk*tanh(z(4)/p.ws);
D12 = -p.ml*c;
h1 = p.ku*u - p.beq*z(3) - Ff - p.ml*s*z(4)*z(4);
h2 = -p.Bth*z(4) - Fp + p.mgl*s;
detD = p.Mp*p.Jp - D12*D12;
dz = [z(3); z(4); (h1*p.Jp - D12*h2)/detD; (p.Mp*h2 - h1*D12)/detD];
end

function z = fw_plant(z, u, P, cfg)
h = cfg.Ts/cfg.nsub;
for j = 1:cfg.nsub
    k1 = sw_deriv(z,u,P);
    k2 = sw_deriv(z+0.5*h*k1,u,P);
    k3 = sw_deriv(z+0.5*h*k2,u,P);
    k4 = sw_deriv(z+h*k3,u,P);
    z = z + (h/6)*(k1+2*k2+2*k3+k4);
end
end
