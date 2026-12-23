function R = st_sim_core(P,cfg,G,Z0,opt)
%ST_SIM_CORE Simulasi kaskade dengan plant varian ber-gesek statik.
%
%   R = ST_SIM_CORE(P,cfg,G,Z0,opt)
%
%   Struktur, hukum kendali, observer ELO, logika trigger, dan kriteria
%   penilaian SAMA PERSIS dengan sw_sim_core.m. Satu-satunya perbedaan
%   adalah langkah plant: sw_deriv.m diganti st_advance.m (plant varian
%   dengan gesek statik). Model di dalam observer tetap model nominal
%   sw_deriv.m, karena kontroler tidak diubah.
%
%   opt sama dengan sw_sim_core: .Tmax .elo .L .trigger .kick .ff .recCols
%
%   Keluaran R memuat seluruh field sw_sim_core ditambah diagnostik gesek
%   statik:
%     .stkFrac      fraksi sub-langkah lengket seluruh run
%     .stkFracSw    fraksi sub-langkah lengket selama fase swing-up
%     .nBreak       jumlah breakaway seluruh perjalanan
%     .stkMaxT      durasi lengket terpanjang [s]
%     .stkMeanT     durasi lengket rata-rata [s]
%     .nEpisode     jumlah episode lengket
%     .stkEndTheory fraksi sampel dengan |xdot| < 1 mm/s
%     .H.stk        status lengket terekam (bila recCols diisi)

% ---------------------------------------------------------------- opsi bawaan
if ~isfield(opt,'Tmax') || isempty(opt.Tmax), opt.Tmax = cfg.TswMax + cfg.Tend; end
if ~isfield(opt,'elo'),      opt.elo      = false; end
if ~isfield(opt,'L'),        opt.L        = zeros(4,2); end
if ~isfield(opt,'trigger'),  opt.trigger  = false; end
if ~isfield(opt,'kick'),     opt.kick     = true;  end
if ~isfield(opt,'ff'),       opt.ff       = cfg.ffMode; end
if ~isfield(opt,'recCols'),  opt.recCols  = [];    end

Ts = cfg.Ts;  nsub = cfg.nsub;  h = Ts/nsub;
N  = size(Z0,2);
nT = round(opt.Tmax/Ts) + 1;
t  = (0:nT-1).'*Ts;
Cobs = [1 0 0 0; 0 1 0 0];

% ------------------------------------------------------------- state awal
z    = Z0;
y    = quant(Z0(1:2,:),cfg);
zhat = [y; zeros(2,N)];

% state feedforward dinamis (dipakai mode 'pulse') dan deteksi cart diam
ffs    = ff_state(N);
xP     = y(1,:);
tStill = zeros(1,N);
tDet   = 0.060;  if isfield(cfg,'ffDynTdet'), tDet = cfg.ffDynTdet; end

trig   = false(1,N);
cnt    = zeros(1,N);
integ  = zeros(1,N);
tTrig  = nan(1,N);   kTrig = nan(1,N);
zTrig  = nan(4,N);   zhTrig = nan(4,N);
railOK = true(1,N);  fallOK = true(1,N);  railSwOK = true(1,N);
dead   = false(1,N);
tLastOut = zeros(1,N);
maxXpre = zeros(1,N);  maxUall = zeros(1,N);
maxXsw  = zeros(1,N);  maxXcom = zeros(1,N);  maxXref = zeros(1,N);
maxXall = zeros(1,N);  % |x| maks sepanjang run (swing-up + balance)
xR      = zeros(1,N);  vR      = zeros(1,N);   % keadaan model acuan cart
sumU2 = zeros(1,N);    nU = zeros(1,N);
maxEover = zeros(1,N);
tBoxAll  = nan(1,N);   tBox3 = nan(1,N);   tBoxTrue = nan(1,N);
ratTrig  = nan(1,N);   phTrig = nan(1,N);   xTrig = nan(1,N);
vTrig    = nan(1,N);   wTrig  = nan(1,N);   uTrig = nan(1,N);
ratTrigT = nan(1,N);   phTrigT = nan(1,N);  vTrigT = nan(1,N);
xTrigT   = nan(1,N);   wTrigT  = nan(1,N);

% ---- diagnostik gesek statik
stkSum   = zeros(1,N);   subCnt   = zeros(1,N);
stkSumSw = zeros(1,N);   subSw    = zeros(1,N);
stkSumBal= zeros(1,N);   subBal   = zeros(1,N);
nBreak   = zeros(1,N);   nEpi     = zeros(1,N);
stkRun   = zeros(1,N);   stkMaxT  = zeros(1,N);
stkTotT  = zeros(1,N);
stkPrev  = false(1,N);
restCnt  = zeros(1,N);   nRest    = 0;
nSmp     = 0;
maxXbal  = zeros(1,N);   maxPhBal = zeros(1,N);
xEnd     = nan(1,N);     phEnd    = nan(1,N);

rec  = opt.recCols(:).';
nRec = numel(rec);
if nRec > 0
    H.Z    = zeros(4,nRec,nT);
    H.Zh   = zeros(4,nRec,nT);
    H.U    = zeros(nRec,nT);
    H.Ep   = zeros(nRec,nT);
    H.mode = zeros(nRec,nT);     % 1 kick, 2 swing-up, 3 balance
    H.stk  = zeros(nRec,nT);     % 1 = cart lengket
end

nKick = round(cfg.Tkick/Ts);
kEnd  = nT;

% ================================================================== loop
for k = 1:nT
    tk = t(k);

    % (1) pengukuran pada waktu k
    y = quant(z(1:2,:),cfg);
    % cart diam bila posisi terukur tidak berubah selama tDet
    same = (y(1,:) == xP);
    tStill(same) = tStill(same) + Ts;  tStill(~same) = 0;
    xP = y(1,:);
    stuck = tStill >= tDet;
    if opt.elo
        zc = zhat;
    else
        zc = z;
        zc(1:2,:) = y;
    end

    % (2) mode dan besaran energi
    mKick = ~trig & ~dead & (k <= nKick);
    if ~(cfg.kick && opt.kick), mKick(:) = false; end
    mSw  = ~trig & ~mKick & ~dead;
    mBal = trig;

    [~,dEc] = sw_energi(zc(2,:),zc(4,:),P);
    % bobot start-up pompa (soft start): 0 -> 1 selama cfg.Tramp
    wStart = min(max(tk/cfg.Tramp,0),1);

    % (3) hukum kendali
    u  = zeros(1,N);
    uf = zeros(1,N);
    if any(mKick)
        uf(mKick) = cfg.uKick;
        [ufl, ffs] = ff_cart(uf,zc,P,cfg,opt.ff,ffs,mKick,stuck);
        u(mKick)  = uf(mKick) + ufl(mKick);
    end
    if any(mSw)
        m = mSw;
        [ufb,auxS] = sw_hukum_swingup(zc(:,m),dEc(m),integ(m),P,cfg,G, ...
                                      wStart,xR(m),vR(m));
        xR(m) = auxS.xRefNew;   vR(m) = auxS.vRefNew;   % majukan model acuan
        uf(m) = ufb;
        [ufl, ffs] = ff_cart(uf,zc,P,cfg,opt.ff,ffs,m,stuck);
        u(m)  = uf(m) + ufl(m);
        % diagnostik batas rel
        maxXref(m) = max(maxXref(m),abs(auxS.xRef));
        [XcNow,~]  = sw_com(zc(:,m),P);
        maxXcom(m) = max(maxXcom(m),abs(XcNow));
    end
    if any(mBal)
        m = mBal;
        uf(m) = -G.K*zc(:,m);
        [ufl, ffs] = ff_cart(uf,zc,P,cfg,cfg.ffModeBal,ffs,m,stuck);
        u(m)  = uf(m) + ufl(m);
    end
    u = min(max(u,-cfg.uMax),cfg.uMax);
    u(:,dead) = 0;                 % kolom gugur tidak dikendalikan lagi

    % (4) langkah plant VARIAN; TIDAK ada penahan mekanis di ujung rel
    [z,d] = st_advance(z,u,P,nsub,h,stkPrev);

    % (4b) batas rel sebagai kriteria gugur (pola catch_sim.m:83), bukan penahan
    mFly = mKick | mSw;
    maxXsw(mFly) = max(maxXsw(mFly), abs(z(1,mFly)));
    viol = ~dead & abs(z(1,:)) > cfg.xLim;
    if any(viol)
        railSwOK(viol) = false;
        u(:,viol) = 0;
        z(:,viol) = 0;      % dibekukan supaya tidak memperlambat horizon
        dead = dead | viol;
    end
    z(:,dead) = 0;          % jaga tetap beku (z = 0 bukan titik tetap bila u ~= 0)

    % (4b) akumulasi diagnostik gesek statik
    stkNow   = d.stkEnd;
    stkSum   = stkSum + d.stkCnt;
    subCnt   = subCnt + nsub;
    nBreak   = nBreak + d.brkCnt;
    if any(mSw)
        stkSumSw(mSw) = stkSumSw(mSw) + d.stkCnt(mSw);
        subSw(mSw)    = subSw(mSw) + nsub;
    end
    if any(mBal)
        stkSumBal(mBal) = stkSumBal(mBal) + d.stkCnt(mBal);
        subBal(mBal)    = subBal(mBal) + nsub;
    end
    nEpi = nEpi + sum(stkNow & ~stkPrev);
    stkRun(stkNow) = stkRun(stkNow) + Ts;
    stkRun(~stkNow) = 0;
    stkMaxT = max(stkMaxT, stkRun);
    stkTotT(stkNow) = stkTotT(stkNow) + Ts;
    stkPrev = stkNow;
    restCnt = restCnt + double(abs(z(3,:)) < 1e-3);
    nRest   = nRest + 1;
    nSmp    = nSmp + N;

    % (5) langkah observer ELO (model nominal, tidak diubah)
    if opt.elo
        zp = advance(zhat,u,P,nsub,h);
        % Inovasi sudut dibungkus ke (-pi, pi]; lihat catatan di sw_sim_core.m.
        innov = y - Cobs*zhat;
        innov(2,:) = sw_wrap(innov(2,:));
        zhat = zp + opt.L*innov;
        zhat(2,:) = sw_wrap(zhat(2,:));
    end

    % (6) integral galat energi dengan anti-windup
    if any(mSw)
        integ(mSw) = integ(mSw) + Ts*dEc(mSw);
        integ = max(min(integ,cfg.IintMax),-cfg.IintMax);
    end
    integ(trig) = 0;

    % (7) metrik fase swing-up dan uji kriteria handover
    mCand = ~trig & ~dead;          % kolom yang sudah gugur tidak boleh handover
    if any(mCand)
        idx  = find(mCand);
        phiw = abs(sw_wrap(zc(2,idx)));
        eOK  = abs(dEc(idx)) <= cfg.dEThr*P.Estar;
        aOK  = phiw <= cfg.phiThr;
        dOK  = zc(2,idx).*zc(4,idx) <= 0;
        cOK  = (abs(zc(1,idx)) <= cfg.cartBox(1)) & (abs(zc(3,idx)) <= cfg.cartBox(2));
        hitAll = eOK & aOK & dOK & cOK;
        hit3   = eOK & aOK & dOK;
        if cfg.trigCartTol
            cOKt = (abs(zc(1,idx)) <= cfg.cartBoxTrig(1)) & ...
                   (abs(zc(3,idx)) <= cfg.cartBoxTrig(2));
            hitT4 = eOK & aOK & dOK & cOKt;
        else
            hitT4 = hitAll;
        end
        if cfg.trigCart
            hit = hitT4;
            if cfg.tFallback > 0
                hit = hit | (hit3 & (tk >= cfg.tFallback));
            end
        else
            hit = hit3;
        end

        [~,dEt,ratT] = sw_energi(z(2,idx),z(4,idx),P);
        hitT = (abs(dEt) <= cfg.dEThr*P.Estar) ...
             & (abs(sw_wrap(z(2,idx))) <= cfg.phiThr) ...
             & (abs(z(1,idx)) <= cfg.cartBox(1)) ...
             & (abs(z(3,idx)) <= cfg.cartBox(2)) ...
             & (z(2,idx).*z(4,idx) <= 0);

        iA = hitAll & isnan(tBoxAll(idx));  if any(iA), tBoxAll(idx(iA)) = tk; end
        i3 = hit3   & isnan(tBox3(idx));    if any(i3), tBox3(idx(i3))   = tk; end
        iT = hitT   & isnan(tBoxTrue(idx)); if any(iT), tBoxTrue(idx(iT)) = tk; end

        cnt(idx) = (cnt(idx) + 1).*double(hit);
        fire = idx(cnt(idx) >= cfg.trigDwell);

        if opt.trigger && ~isempty(fire)
            for q = 1:numel(fire)
                j = fire(q);
                trig(j)   = true;
                tTrig(j)  = tk;   kTrig(j) = k;
                zTrig(:,j)  = z(:,j);
                zhTrig(:,j) = zc(:,j);
                ratTrig(j)  = abs(dEc(j))/P.Estar;
                phTrig(j)   = abs(sw_wrap(zc(2,j)));
                xTrig(j)    = zc(1,j);
                vTrig(j)    = zc(3,j);
                wTrig(j)    = zc(4,j);
                uTrig(j)    = u(j);
                ratTrigT(j) = ratT(find(idx==j));
                phTrigT(j)  = abs(sw_wrap(z(2,j)));
                vTrigT(j)   = z(3,j);
                xTrigT(j)   = z(1,j);
                wTrigT(j)   = z(4,j);
            end
        end
    end

    % (8) metrik umum
    maxXall = max(maxXall, abs(z(1,:)));
    maxUall = max(maxUall, abs(u));
    sumU2   = sumU2 + u.^2;
    nU      = nU + 1;

    Epz  = 0.5*P.Jp*z(4,:).^2 + P.mgl*(cos(z(2,:))+1);
    mPre = isnan(tBox3);
    if any(mPre)
        maxXpre(mPre)  = max(maxXpre(mPre), abs(z(1,mPre)));
        maxEover(mPre) = max(maxEover(mPre), Epz(mPre)/P.Estar - 1);
    end
    mFly = mKick | mSw;
    if any(mBal)
        phw   = abs(sw_wrap(z(2,:)));
        out   = abs(z(1,:)) > cfg.band(1) | phw > cfg.band(2) | ...
                abs(z(3,:)) > cfg.band(3) | abs(z(4,:)) > cfg.band(4);
        inWin = trig & (tk <= tTrig + cfg.Tend + Ts/2);
        tLastOut(inWin & out) = tk;
        railOK(inWin & abs(z(1,:)) > cfg.xLim) = false;
        fallOK(inWin & phw > cfg.phiFall)      = false;
        maxXbal(mBal)  = max(maxXbal(mBal), abs(z(1,mBal)));
        maxPhBal(mBal) = max(maxPhBal(mBal), phw(mBal));
        xEnd(mBal)  = z(1,mBal);
        phEnd(mBal) = phw(mBal);
    end

    % (9) rekam riwayat
    if nRec > 0
        H.Z(:,:,k)  = z(:,rec);
        H.Zh(:,:,k) = zhat(:,rec);
        H.U(:,k)    = u(rec);
        H.Ep(:,k)   = Epz(rec);
        H.stk(:,k)  = double(stkNow(rec));
        md = 2*ones(1,nRec);
        md(mKick(rec)) = 1;
        md(mBal(rec))  = 3;
        H.mode(:,k) = md;
    end

    % (10) keluar lebih awal bila semua kolom sudah selesai
    if mod(k,250) == 0 && all(trig) && (min(tTrig) + cfg.Tend < tk)
        kEnd = k;
        break;
    end
end

% ================================================================== keluaran
R.t         = t(1:kEnd);
R.trig      = trig;
R.tTrig     = tTrig;
R.kTrig     = kTrig;
R.zTrig     = zTrig;
R.zhTrig    = zhTrig;
R.ok        = trig & railSwOK & railOK & fallOK & ...
              (tLastOut <= tTrig + cfg.Tend - cfg.tHold + 1e-9);
R.railOK    = railOK;
R.fallOK    = fallOK;
R.railSwOK  = railSwOK;
R.tLastOut  = tLastOut;
R.maxXpre   = maxXpre;
R.maxXsw    = maxXsw;      % |x| maks fase kick + swing-up (sebelum handover)
R.maxXall   = maxXall;     % |x| maks sepanjang run
R.maxXcom   = maxXcom;     % |Xc| maks fase swing-up (pusat massa cart)
R.maxXref   = maxXref;     % |x_r| maks lintasan acuan cart
R.maxU      = maxUall;
R.rmsU      = sqrt(sumU2./max(nU,1));
R.maxEover  = maxEover;
R.tBoxAll   = tBoxAll;
R.tBox3     = tBox3;
R.tBoxTrue  = tBoxTrue;
R.ratTrig   = ratTrig;   R.phTrig  = phTrig;
R.xTrig     = xTrig;     R.vTrig   = vTrig;
R.wTrig     = wTrig;     R.uTrig   = uTrig;
R.ratTrigT  = ratTrigT;  R.phTrigT = phTrigT;  R.vTrigT = vTrigT;
R.xTrigT    = xTrigT;    R.wTrigT  = wTrigT;
R.stkFrac   = stkSum./max(subCnt,1);
R.stkFracSw = stkSumSw./max(subSw,1);
R.stkFracBal= stkSumBal./max(subBal,1);
R.nBreak    = nBreak;
R.nEpisode  = nEpi;
R.stkMaxT   = stkMaxT;
R.stkMeanT  = stkTotT./max(nEpi,1);
R.restFrac  = restCnt/max(nRest,1);
R.maxXbal   = maxXbal;
R.maxPhBal  = maxPhBal;
R.xEnd      = xEnd;
R.phEnd     = phEnd;
if nRec > 0
    H.t    = t(1:kEnd);
    H.Z    = H.Z(:,:,1:kEnd);
    H.Zh   = H.Zh(:,:,1:kEnd);
    H.U    = H.U(:,1:kEnd);
    H.Ep   = H.Ep(:,1:kEnd);
    H.stk  = H.stk(:,1:kEnd);
    H.mode = H.mode(:,1:kEnd);
    R.H = H;
end
R.opt = opt;
R.ffFire   = sum(ffs.nFire);       % jumlah pulsa breakaway (mode 'pulse')
R.ffPulseT = sum(ffs.tPulseTot);   % total waktu pulsa aktif [s]
end

%% =====================================================================
function y = quant(y0,cfg)
%QUANT Pengukuran encoder: posisi dan sudut, sudut modulo 2*pi.
if cfg.quant
    y = [round(y0(1,:)/cfg.xpc)*cfg.xpc; ...
         round(sw_wrap(y0(2,:))/cfg.thpc)*cfg.thpc];
else
    y = [y0(1,:); sw_wrap(y0(2,:))];
end
end

%% ---------------------------------------------------------------------
function zn = advance(z,u,P,nsub,h)
%ADVANCE Satu periode kendali model NOMINAL (dipakai observer ELO).
for j = 1:nsub
    k1 = sw_deriv(z,u,P);
    k2 = sw_deriv(z+0.5*h*k1,u,P);
    k3 = sw_deriv(z+0.5*h*k2,u,P);
    k4 = sw_deriv(z+h*k3,u,P);
    z  = z + (h/6)*(k1+2*k2+2*k3+k4);
end
zn = z;
end

