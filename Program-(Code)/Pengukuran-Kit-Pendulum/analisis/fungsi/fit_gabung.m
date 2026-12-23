function H = fit_gabung(P, inv, H0)
%FIT_GABUNG Fit grey-box gabungan parameter cart (Protokol rev3.0 subbab 5.1).
%
%   Seluruh run cart (T1, T2, T3, T4, T5) difit BERSAMA pada data posisi
%   dengan vektor parameter
%       x = [ku, beq, Fk, dFs, bx],   Fs = Fk + dFs  (dFs >= 0)
%   memakai Pers. (15) dan (16):
%       Mp xddot = ku u(t-taud) - beq xdot - Fd(xdot)      (duty aktif)
%       Mp xddot =            - bx  xdot - Fd(xdot)        (duty nol)
%   Kondisi awal tiap run x(0) = 0, v(0) = 0 (ZERO di awal uji); sisa offset
%   posisi diserap dengan memusatkan residu per run. tau_d dari C8 dikunci.
%
%   Tiga model dibandingkan dengan AIC (Protokol 5.1 butir 6):
%       A  M1 tanpa kondisi stik
%       B  M1 + kondisi stik (Pers. 181-182)
%       C  M2 (Stribeck) + kondisi stik, vst difit
%
%   Pembobotan dua lintasan: lintasan 1 memakai bobot kuantisasi; lintasan 2
%   memakai bobot per run 1/max(rms, sigma) supaya run stick-slip yang tidak
%   terwakili model tidak mendominasi. Ketidakpastian: Jacobian (QR) dan
%   bootstrap per run.
%
%   Keluaran H: .fit (ku, beq, Fk, Fs, bx, model, CI, corr, sse, FIT),
%               .banding, .boot, .data (dataset yang dipakai), .tabelGrup

fprintf('\n[GABUNG] Fit grey-box gabungan parameter cart\n');
opsi.fs   = 500;
opsi.taud = H0.c8.taud;
opsi.Mp   = P.Mp;
opsi.vs   = P.vsHz;
opsi.sig  = P.sigma.x;
% Catatan identifiabilitas: Fk dan Fs tidak terpisahkan pada model M1 karena
% Fs hanya menggeser ambang stik (kolom Jacobiannya nol). Sesuai Tabel 6,
% selisihnya dibatasi <= 0,05 N sehingga keduanya dilaporkan sebagai satu
% nilai gesek (Fs ~ Fk) dan korelasinya dilaporkan apa adanya.

% ======================================================================
% 1. Susun dataset
% ======================================================================
D = susun_data(P, inv);
if isempty(D) || numel(D.nama) == 0
    error('fit_gabung:data', 'Dataset cart kosong.');
end
fprintf('  %d run difit bersama (%d sampel residu pada 100 Hz)\n', ...
    numel(D.nama), nnz(D.mask));

% ======================================================================
% 2. Tebakan awal dari estimator tertutup
% ======================================================================
% Estimator tertutup hanya memberi nilai awal dan batas (Protokol 5.1).
ku0 = 7.0;
uSust = NaN; if isfield(H0, 't3'), uSust = H0.t3.uSustain; end
uBrk  = NaN; if isfield(H0, 't2'), uBrk = H0.t2.ub; end
uAcuan = max([uSust, uBrk, 0.60], [], 'omitnan');
if isfinite(uSust) && uSust > 0
    Fk0 = ku0 * uSust;
else
    Fk0 = 4.6;
end
Fs0 = max(ku0 * uAcuan * 1.02, Fk0 * 1.02);
beq0 = max((ku0 - Fk0) / 0.70, 0.5);
bx0 = 4.0;
if isfield(H0, 't4') && isfinite(H0.t4.aDec) && H0.t4.aDec > 0
    bx0 = max(0.5, P.Mp * H0.t4.aDec / max(H0.t4.v0, 0.10));
end
fprintf('  tebakan awal: ku=%.2f beq=%.2f Fk=%.2f Fs=%.2f bx=%.2f\n', ...
    ku0, beq0, Fk0, Fs0, bx0);

lb = [1.0,  0,   0,   0,    0];
ub = [25.0, 30, 15.0, 0.05, 30.0];
x01 = [ku0, beq0, Fk0, 0.02, bx0];
x02 = [ku0*0.7, beq0*1.8, Fk0*0.6, 0.02, bx0*1.6];

opts = optimoptions('lsqnonlin', 'Display', 'off', ...
    'MaxFunctionEvaluations', P.opt.maksEval, 'MaxIterations', P.opt.maksIter, ...
    'FunctionTolerance', 1e-8, 'StepTolerance', 1e-8);

% ======================================================================
% 3. Tiga model, lintasan pembobotan 1
% ======================================================================
W0 = ones(1, numel(D.nama));
opsiA = opsi; opsiA.model = 'M1'; opsiA.stik = false;
opsiB = opsi; opsiB.model = 'M1'; opsiB.stik = true;
opsiC = opsi; opsiC.model = 'M2'; opsiC.stik = true; opsiC.vst = 0.02;

[xA, sseA, ~, ~, ~] = coba(x01, x02, lb, ub, D, opsiA, W0, opts, 5, false);
[xB, sseB, ~, ~, JB] = coba(x01, x02, lb, ub, D, opsiB, W0, opts, 5, false);
% model C: vst (parameter ke-6) difit dengan batas 0,015-0,100 m/s.
% Batas bawah 0,015 m/s dipakai supaya vst hanya dapat mengatur gesek pada
% kecepatan yang benar-benar ada di data (v gerak terukur >= 0,05 m/s).
lbC = [lb, 0.015]; ubC = [ub, 0.100];
xC0 = [xB, 0.02];
[xC, sseC, ~, ~, JC] = coba(xC0, [], lbC, ubC, D, opsiC, W0, opts, 5, true);

nR = nnz(D.mask);
pA = 5; pB = 5; pC = 6;
aicA = nR*log(sseA/nR) + 2*pA;
aicB = nR*log(sseB/nR) + 2*pB;
aicC = nR*log(sseC/nR) + 2*pC;
bicA = nR*log(sseA/nR) + pA*log(nR);
bicB = nR*log(sseB/nR) + pB*log(nR);
bicC = nR*log(sseC/nR) + pC*log(nR);

H.banding = table(["A: M1 tanpa stik"; "B: M1 + stik"; "C: M2 Stribeck + stik"], ...
    [pA; pB; pC], [sseA; sseB; sseC], [aicA; aicB; aicC], [bicA; bicB; bicC], ...
    'VariableNames', {'model', 'n_param', 'SSE', 'AIC', 'BIC'});
fprintf('  AIC: A %.0f | B %.0f | C %.0f\n', aicA, aicB, aicC);

% ======================================================================
% 4. Pilih model dan jalankan lintasan pembobotan 2
% ======================================================================
% Pemilihan resmi HANYA antara A (M1 tanpa stik) dan B (M1 + stik). Model C
% (Stribeck) dilaporkan sebagai diagnostik saja: Protokol 5.3 melarang
% menambah suku Stribeck karena FIT membaik, dan data ini tidak memuat
% kecepatan di bawah vst (kecepatan gerak terukur >= 0,05 m/s) sehingga vst
% tidak teridentifikasi.
[aicTerbaik, iM] = min([aicA, aicB]);
fprintf('  model terpilih: %s (dAIC terhadap B = %.0f)\n', ...
    H.banding.model(iM), aicB - aicTerbaik);
if aicC < aicB - 10
    ketC = 'memperbaiki AIC tetapi vst tidak teridentifikasi; tidak dipakai';
else
    ketC = 'tidak memperbaiki AIC secara berarti';
end
fprintf('  diagnostik C (Stribeck): AIC %.0f, vst = %.4f m/s -> %s\n', ...
    aicC, xC(6), ketC);

switch iM
    case 1, xBest = xA; opsiBest = opsiA; isVst = false;
    otherwise, xBest = xB; opsiBest = opsiB; isVst = false;
end
H.modelNama = H.banding.model(iM);
H.modelC = struct('aic', aicC, 'vst', xC(6), 'dipakai', false);

% lintasan 2: bobot per run dari residu lintasan 1 (bobot pengukuran).
% Penyetaraan per kelompok diuji terpisah sebagai sensitivitas karena
% menghasilkan ku ~3x lebih besar dengan |rho| = 1.
[~, ~, r1] = residu_cart(xBest, D, set_w(opsiBest, W0));
W1 = bobot_run(r1, D, P, false);
lbB2 = lb; ubB2 = ub; x0B2 = xBest;
if isVst, lbB2 = lbC; ubB2 = ubC; end
[xFin, sseFin, rFin, ~, JFin] = coba(x0B2, [], lbB2, ubB2, D, opsiBest, W1, opts, 5, isVst);

H.fit.ku  = xFin(1);
H.fit.beq = xFin(2);
H.fit.Fk  = xFin(3);
H.fit.Fs  = xFin(3) + xFin(4);
H.fit.dFs = xFin(4);
H.fit.bx  = xFin(5);
H.fit.vst = NaN; if isVst, H.fit.vst = xFin(6); end
H.fit.model = H.modelNama;
H.fit.stik = opsiBest.stik;
H.fit.sse = sseFin;
H.fit.nRes = numel(rFin);
H.fit.taud = opsi.taud;

fprintf('  hasil: ku = %.2f N/duty | beq = %.2f N.s/m | Fk = %.2f N | Fs = %.2f N | bx = %.2f N.s/m\n', ...
    H.fit.ku, H.fit.beq, H.fit.Fk, H.fit.Fs, H.fit.bx);
if isVst, fprintf('         vst = %.4f m/s\n', H.fit.vst); end

% parameter yang menempel di batas tidak teridentifikasi dari data
tolBatas = 1e-4;
diBatas = abs(xFin - lbB2) <= tolBatas .* max(1, abs(lbB2)) | ...
          abs(xFin - ubB2) <= tolBatas .* max(1, abs(ubB2));
H.fit.diBatas = diBatas;
namaB = {'ku', 'beq', 'Fk', 'dFs', 'bx', 'vst'};
if any(diBatas(1:numel(lbB2)))
    fprintf('  PERINGATAN: parameter menempel di batas: %s\n', ...
        strjoin(namaB(diBatas(1:numel(lbB2))), ', '));
end

% ======================================================================
% 5. Ketidakpastian: Jacobian + bootstrap per run
% ======================================================================
nG = 5 + isVst;
S = ci_korelasi(JFin, sseFin, size(JFin, 1));
H.fit.se = S.se(1:nG);
H.fit.ci95 = S.ci95(1:nG);
H.fit.corr = S.corr(1:nG, 1:nG);
H.fit.rho = S.rho;
namaG = {'ku', 'beq', 'Fk', 'dFs', 'bx', 'vst'};
for k = 1:nG
    fprintf('  %-4s = %9.4g +/- %7.3g (CI95 %.1f%%)\n', namaG{k}, ...
        xFin(k), H.fit.ci95(k), 100*H.fit.ci95(k)/max(abs(xFin(k)), eps));
end
fprintf('  |rho| maks antar parameter bebas = %.2f\n', H.fit.rho);
if H.fit.rho > P.krit.rhoMaks
    fprintf(['  PERINGATAN: |rho| > 0,90. Kolom parameter saling terkunci; ' ...
             'gabungan tidak boleh dilaporkan sebagai nilai bebas semua.\n']);
end

H.boot = table();
nBoot = 6;
B = nan(nBoot, nG);
R = numel(D.nama);
rng(P.opt.benih);
oB = optimoptions(opts, 'MaxFunctionEvaluations', 150, 'MaxIterations', 25);
for b = 1:nBoot
    pilih = randi(R, 1, R);
    Db = pilih_kolom(D, pilih);
    try
    xb = lsqnonlin(@(x) residu_cart(x, Db, opsiBest), xFin, lbB2, ubB2, oB);
        B(b, 1:numel(xb)) = xb;
    catch
        % biarkan NaN
    end
end
H.boot = table(B(:, 1), B(:, 2), B(:, 3), B(:, 3) + B(:, 4), B(:, 5), ...
    'VariableNames', {'ku', 'beq', 'Fk', 'Fs', 'bx'});
H.fit.bootStd = std(B, 0, 1, 'omitnan');
fprintf('  bootstrap (%d replika): sd ku %.2f, beq %.2f, Fk %.2f, bx %.2f\n', ...
    nBoot, H.fit.bootStd(1), H.fit.bootStd(2), H.fit.bootStd(3), H.fit.bootStd(5));

% ---- sensitivitas terhadap skema pembobotan --------------------------
% Lintasan utama menyetarakan bobot per kelompok uji. Sebagai pemeriksaan
% ketergantungan hasil pada pilihan itu, model difit sekali lagi dengan bobot
% per run saja. Selisih hasilnya adalah ukuran ketidakpastian struktural yang
% jauh lebih besar daripada CI formal (Protokol 5.1 butir 7).
Walt = bobot_run(r1, D, P, true);
oAlt = optimoptions(opts, 'MaxFunctionEvaluations', 200, 'MaxIterations', 30);
try
    [xAlt, sseAlt] = coba(xFin, [], lbB2, ubB2, D, opsiBest, Walt, oAlt, 1, isVst);
    H.alt = struct('ku', xAlt(1), 'beq', xAlt(2), 'Fk', xAlt(3), ...
                   'Fs', xAlt(3) + xAlt(4), 'bx', xAlt(5), 'sse', sseAlt);
    fprintf(['  sensitivitas (bobot per run saja): ku = %.2f, beq = %.2f, ' ...
        'Fk = %.2f N, bx = %.2f\n'], H.alt.ku, H.alt.beq, H.alt.Fk, H.alt.bx);
catch ME
    warning('fit_gabung:alt', 'Fit sensitivitas gagal.');
    H.alt = struct();
end

% ======================================================================
% 6. Kualitas fit per kelompok uji
% ======================================================================
[H.fit.FITgrup, H.fit.tabelGrup] = fit_per_grup(P, D, xFin, opsiBest, W1, H.fit);
disp(H.fit.tabelGrup);

% ======================================================================
% 7. Gambar
% ======================================================================
gambar_gabung(P, D, xFin, opsiBest, W1, H);

H.data = D;
H.opsi = opsiBest;
H.x = xFin;
end


% ======================================================================
% FUNGSI LOKAL
% ======================================================================
function D = susun_data(P, inv)
%SUSUN_DATA Kumpulkan T1..T5 menjadi matriks run untuk simulasi bersama.
kode = ["T1", "T2", "T3", "T4", "T5"];
nama = strings(0, 1); grup = strings(0, 1);
U = zeros(0, 0); Xd = zeros(0, 0); mask = false(0, 0);
Dsel = struct('t', {}, 'u', {}, 'x', {}, 'stride', {});
fs = 500;
for g = 1:numel(kode)
    idx = find(strcmp({inv.uji}, kode(g)));
    for i = 1:numel(idx)
        if inv(idx(i)).aborted
            fprintf('  dilewati (abort): %s\n', inv(idx(i)).base);
            continue;
        end
        d = muat_run(P, inv(idx(i)));
        if abs(d.fs - fs) > 1
            warning('susun_data:fs', 'Run %s pada fs %.0f berbeda; dilewati.', ...
                d.base, d.fs);
            continue;
        end

        % jendela fit
        switch kode(g)
            case 'T2'
                % buang bagian ramp yang masih jauh di bawah breakaway
                iAw = find(abs(d.u) >= 0.45, 1);
                if isempty(iAw), continue; end
                iAk = d.N;
            case 'T4'
                % berhenti 50 ms setelah pulsa: sesudah itu cart diam (atau
                % menyentuh penahan ujung rel) sehingga tidak ada informasi
                [~, k1] = cari_segmen(abs(d.u) > 0.5);
                if k1 == 0, continue; end
                iAw = 1;
                iAk = min(d.N, k1 + round(0.05 * d.fs));
            otherwise
                iAw = 1;
                iAk = d.N;
        end
        if iAk - iAw < round(0.1 * d.fs), continue; end

        stride = max(1, round(d.fs / 100));
        nama(end+1, 1) = string(d.base);   %#ok<AGROW>
        grup(end+1, 1) = kode(g);          %#ok<AGROW>
        seg = struct('t', d.t(iAw:iAk), 'u', d.u(iAw:iAk), ...
                     'x', d.x(iAw:iAk), 'stride', stride);
        Dsel(end+1) = seg;                 %#ok<AGROW>
    end
end

if isempty(Dsel)
    D = struct('nama', {}, 'grup', {}, 'U', [], 'Xd', [], 'mask', [], 'fs', fs);
    return;
end

Nmax = 0;
for i = 1:numel(Dsel), Nmax = max(Nmax, numel(Dsel(i).u)); end
R = numel(Dsel);
U = zeros(Nmax, R); Xd = zeros(Nmax, R); mask = false(Nmax, R);
for i = 1:R
    N = numel(Dsel(i).u);
    U(1:N, i) = Dsel(i).u;
    idx = (1:Dsel(i).stride:N);
    Xd(idx, i) = Dsel(i).x(idx);
    mask(idx, i) = true;
end
D.nama = nama; D.grup = grup; D.U = U; D.Xd = Xd; D.mask = mask; D.fs = fs;
D.N = Nmax; D.R = R;
end


% ======================================================================
function Db = pilih_kolom(D, pilih)
%PILIH_KOLOM Duplikasi kolom dataset untuk bootstrap per run.
Db = D;
Db.U = D.U(:, pilih);
Db.Xd = D.Xd(:, pilih);
Db.mask = D.mask(:, pilih);
Db.nama = D.nama(pilih);
Db.grup = D.grup(pilih);
Db.R = numel(pilih);
end


% ======================================================================
function o = set_w(opsi, w)
%SET_W Sisipkan vektor bobot per run.
o = opsi; o.w = w;
end


% ======================================================================
function W = bobot_run(r, D, P, setaraGrup)
%BOBOT_RUN Bobot per run untuk lintasan pembobotan 2.
%   Dua faktor:
%     (1) 1/max(rms,3) : run stick-slip yang tidak dapat diwakili model tidak
%         mendominasi (robustifikasi ringan, Protokol 2.8).
%     (2) penyetaraan kelompok (opsional): tiap uji (T1..T5) diberi bobot
%         residu total yang sama supaya T2 (6 run x 2500 sampel) tidak
%         mengalahkan T5 (36 run x 75 sampel) hanya karena jumlah sampelnya.
if nargin < 4, setaraGrup = true; end
R = D.R;
nn = sum(D.mask, 1);
e = reshape(r, [], 1);
W = ones(1, R);
k = 0;
for i = 1:R
    n = nn(i);
    if n == 0, continue; end
    blok = e(k+1:k+n);
    k = k + n;
    rms = sqrt(mean(blok.^2));
    W(i) = 1 / max(rms / 3, 1);
end
W = max(W, 0.05);

if ~setaraGrup
    return;
end

% --- penyetaraan bobot per kelompok uji ---
grup = D.grup(:);
ug = unique(grup, 'stable');
w2 = W.^2 .* nn;
for j = 1:numel(ug)
    m = (grup == ug(j)).';
    tot = sum(w2(m));
    if tot > 0
        W(m) = W(m) / sqrt(tot);
    end
end
end


% ======================================================================
function [r, e, rRaw] = residu_cart(x, D, opsi)
%RESIDU_CART Residu posisi ternormalisasi untuk seluruh run sekaligus.
Mp = opsi.Mp;
p = struct('Mp', Mp, 'ku', x(1), 'beq', x(2), 'bx', x(5), ...
           'Fk', x(3), 'Fs', x(3) + x(4), 'vs', opsi.vs, ...
           'taud', opsi.taud, 'model', opsi.model, 'stik', opsi.stik);
if strcmpi(opsi.model, 'M2')
    p.vst = x(6);
end

Rlen = zeros(1, D.R);
for i = 1:D.R
    k = find(D.mask(:, i), 1, 'last');
    if isempty(k), k = 1; end
    Rlen(i) = k;
end

[X, ~] = sim_cart_batch(p, D.U, D.fs, Rlen);
E = (X - D.Xd) / opsi.sig;
E(~D.mask) = 0;

% offset posisi per run diserap (x0 nuisance): pusatkan residu per run
nn = sum(D.mask, 1);
means = sum(E, 1) ./ max(nn, 1);
E = E - means .* double(D.mask);

% bobot per run
W = ones(1, D.R);
if isfield(opsi, 'w') && ~isempty(opsi.w), W = opsi.w; end
Ew = E .* W;
r = Ew(D.mask);
rRaw = E(D.mask);
e = E;

% Prior Fs/ku dari T2 (Protokol 5.1 butir 2: Fs efektif dari T2 dipakai
% sebagai prior). Tanpa prior ini Fs dan Fk tidak terpisah pada model M1:
% Fs hanya menggeser ambang stik sehingga kolom Jacobiannya nol.
if isfield(opsi, 'ubT2') && isfinite(opsi.ubT2)
    Fs = x(3) + x(4);
    r = [r; (Fs / max(x(1), eps) - opsi.ubT2) / opsi.sigUb];
end
end


% ======================================================================
function [x, sse, r, xTerbaik, J] = coba(x1, x2, lb, ub, D, opsi, W, opts, nMulai, isVst)
%COBA Jalankan lsqnonlin dari satu atau dua titik awal, ambil yang terbaik.
o = set_w(opsi, W);
if isempty(x2) || nMulai < 2
    awal = {x1};
else
    awal = {x1, x2};
end
terbaik = Inf; x = x1; r = []; J = [];
for k = 1:numel(awal)
    a = awal{k};
    if isVst && numel(a) < numel(lb)
        a = [a, 0.02];
    end
    try
        [xk, resnorm, rk, ~, ~, ~, Jk] = lsqnonlin( ...
            @(z) residu_cart(z, D, o), a, lb, ub, opts);
        if resnorm < terbaik
            terbaik = resnorm; x = xk; r = rk; J = Jk;
        end
    catch ME
        warning('fit_gabung:gagal', 'Satu titik awal gagal: %s', ME.message);
    end
end
sse = terbaik;
xTerbaik = x;
end


% ======================================================================
function [FIT, T] = fit_per_grup(P, D, x, opsi, W, fit)
%FIT_PER_GRUP FIT (%) tiap kelompok uji pada model final.
[u, iu] = unique(D.grup, 'stable');
o = set_w(opsi, W);
[~, E] = residu_cart(x, D, o);
nn = sum(D.mask, 1);
Ev = E ./ max(nn, 1);   %#ok<NASGU>
FIT = zeros(numel(u), 1);
nRun = zeros(numel(u), 1);
NRMSE = zeros(numel(u), 1);
for k = 1:numel(u)
    kol = find(D.grup == u(k));
    e = []; y = [];
    for i = kol(:)'
        m = D.mask(:, i);
        e = [e; E(m, i) * P.sigma.x];   %#ok<AGROW>  kembali ke meter
        y = [y; D.Xd(m, i)];            %#ok<AGROW>
    end
    FIT(k) = 100 * (1 - norm(e)/max(norm(y - mean(y)), eps));
    NRMSE(k) = 100 * norm(e) / max(max(y) - min(y), eps);
    nRun(k) = numel(kol);
end
T = table(u, nRun, FIT, NRMSE, 'VariableNames', ...
    {'grup', 'n_run', 'FIT_persen', 'NRMSE_persen'});
end


% ======================================================================
function gambar_gabung(P, D, x, opsi, W, H)
%GAMBAR_GABUNG Tampilan model vs data dan diagnostik residu.
o = set_w(opsi, W);
[~, E] = residu_cart(x, D, o);

% --- pilih run contoh per kelompok: yang rentang geraknya terbesar ---
kolContoh = [];
for target = ["T5", "T4", "T1"]
    kol = find(D.grup == target);
    if isempty(kol), continue; end
    rentang = zeros(numel(kol), 1);
    for j = 1:numel(kol)
        m = D.mask(:, kol(j));
        rentang(j) = max(D.Xd(m, kol(j))) - min(D.Xd(m, kol(j)));
    end
    [~, jm] = max(rentang);
    kolContoh(end+1) = kol(jm); %#ok<AGROW>
end
if isempty(kolContoh)
    return;
end

fig = figure('Color', 'w', 'Position', [60 60 1100 760]);
tl = tiledlayout(fig, numel(kolContoh), 1, 'Padding', 'compact', ...
    'TileSpacing', 'tight');
title(tl, sprintf('Model %s: ku = %.2f, beq = %.2f, Fk = %.2f, Fs = %.2f, bx = %.2f', ...
    H.fit.model, H.fit.ku, H.fit.beq, H.fit.Fk, H.fit.Fs, H.fit.bx));
for j = 1:numel(kolContoh)
    i = kolContoh(j);
    m = D.mask(:, i);
    k = find(m, 1, 'last');
    Xs = simulasi_kolom(D, x, o, i);
    tt = (0:k-1)' / D.fs;
    nexttile(tl); hold on; grid on; box on;
    plot(tt, 1e3*D.Xd(1:k, i), '.', 'Color', P.warna.data, 'MarkerSize', 5);
    plot(tt, 1e3*Xs(1:k), '-', 'Color', P.warna.model, 'LineWidth', 1.4);
    ylabel('x [mm]');
    text(0.02, 0.8, strrep(D.nama(i), '_', '\_'), 'Units', 'normalized', ...
        'FontSize', 7, 'Interpreter', 'tex');
    if j == 1, legend({'data', 'model'}, 'Location', 'northeast'); end
    if j == numel(kolContoh), xlabel('t [s]'); end
end
gbr_simpan(fig, P, 'gabung_contoh_run');

% --- diagnostik ---
fig = figure('Color', 'w', 'Position', [80 80 1000 620]);
tl = tiledlayout(fig, 1, 2, 'Padding', 'compact', 'TileSpacing', 'compact');
nexttile(tl); hold on; grid on; box on;
ek = E(D.mask);
histogram(ek / P.sigma.x, 60, 'FaceColor', P.warna.aksen);
xlabel('residu posisi / \sigma_x'); ylabel('jumlah');
title(sprintf('Residu (rms %.2f \\sigma_x)', sqrt(mean(ek.^2))/P.sigma.x));

% --- residu RMS per run ---
nexttile(tl); hold on; grid on; box on;
R = D.R;
rmsR = zeros(R, 1);
for i = 1:R
    m = D.mask(:, i);
    if any(m)
        rmsR(i) = sqrt(mean(E(m, i).^2));
    end
end
[~, urut] = sort(rmsR);
bar(rmsR(urut), 'FaceColor', P.warna.aksen);
xlabel('run (terurut)'); ylabel('rms residu per run [\sigma_x]');
title(sprintf('Mutu per run: median %.1f \\sigma_x', median(rmsR)));
gbr_simpan(fig, P, 'gabung_residu');

% --- matriks korelasi ---
if isfield(H.fit, 'corr') && size(H.fit.corr, 1) > 1
    fig = figure('Color', 'w', 'Position', [80 80 520 460]);
    imagesc(H.fit.corr); colorbar; clim([-1 1]);
    kolom = {'ku', 'beq', 'Fk', 'dFs', 'bx', 'vst'};
    set(gca, 'XTick', 1:size(H.fit.corr, 1), 'XTickLabel', ...
        kolom(1:size(H.fit.corr, 1)), 'YTick', 1:size(H.fit.corr, 1), ...
        'YTickLabel', kolom(1:size(H.fit.corr, 1)));
    title('Korelasi parameter (fit gabungan)');
    gbr_simpan(fig, P, 'gabung_korelasi');
end
end


% ======================================================================
function X = simulasi_kolom(D, x, opsi, i)
%SIMULASI_KOLOM Simulasi satu kolom dataset (untuk gambar).
Mp = opsi.Mp;
p = struct('Mp', Mp, 'ku', x(1), 'beq', x(2), 'bx', x(5), ...
           'Fk', x(3), 'Fs', x(3) + x(4), 'vs', opsi.vs, ...
           'taud', opsi.taud, 'model', opsi.model, 'stik', opsi.stik);
if strcmpi(opsi.model, 'M2'), p.vst = x(6); end
k = find(D.mask(:, i), 1, 'last');
if isempty(k), k = 1; end
[Xm, ~] = sim_cart_batch(p, D.U(1:k, i), D.fs, k);
X = Xm(:, 1);
end
