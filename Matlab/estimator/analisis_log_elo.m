%ANALISIS_LOG_ELO Analisis log hardware mode balance pada
%   Program-(Code)/Swing-Up-Kit-Pendulum/mungkin_data_elo/.
%
%   Menjawab: apakah run memakai estimator ELO, dan bila ya, bagaimana
%   perilaku cart/pendulum serta tanda-tanda stick-slip.
%
%   Bukti estimator: pada firmware, estimator beda hingga menyetel posisi
%   estimasi sama persis dengan pengukuran (zh[0] = yx). Bila x - xm tidak
%   nol (lebih dari satu count), posisi berasal dari propagasi model, yaitu
%   ELO.
%
%   Besaran yang dihitung pada jendela balance:
%     amplitudo dan periode cart, sudut pendulum, duty,
%     fraksi waktu cart tertahan (x konstan), duty dan sudut saat lepas,
%     dan kecepatan estimasi saat cart tertahan (uji "kecepatan hantu").
%
%   Keluaran: Matlab/estimator/hasil/analisis_log_elo.txt, .mat, .png
%   Jalankan : analisis_log_elo

clear; close all; clc;
here = fileparts(mfilename('fullpath'));
if isempty(here), here = pwd; end
root = fileparts(here);
addpath(root);
addpath(fullfile(root,'bersama'), fullfile(root,'lqr'), ...
        fullfile(root,'swingup'), fullfile(root,'estimator'));
outDir = fullfile(here,'hasil');
if ~exist(outDir,'dir'), mkdir(outDir); end

P    = parameter_plant();
SL   = load(fullfile(root,'lqr','hasil','desain_lqr.mat')); Klqr = SL.K;
dataDir = fullfile(fileparts(root),'Program-(Code)','Swing-Up-Kit-Pendulum', ...
                   'mungkin_data_elo');
files = {'fw_cart0_vis0.mat','fw_cart0_vis1.mat','fw_k2_c0v0.mat','fw_k2_c0v1.mat'};
labels = {'ELO baku visc0','ELO baku visc1','FD visc0','FD visc1'};
nF = numel(files);

R = cell(1,nF); M = cell(1,nF); tag = cell(1,nF);
for i = 1:nF
    S = load(fullfile(dataDir,files{i}));
    R{i} = S.R;
    tag{i} = baca_tag(R{i}.cfg);
    M{i} = analisa(R{i},P);
end

% ---------------------------------------------------------------- laporan
fid = fopen(fullfile(outDir,'analisis_log_elo.txt'),'w');
pr = @(varargin) fprintf(fid,varargin{:});
pr('=================================================================\n');
pr(' ANALISIS LOG HARDWARE: MODE BALANCE DENGAN OBSERVER ELO\n');
pr('=================================================================\n');
pr(' Waktu     : %s\n', char(datetime('now','Format','yyyy-MM-dd HH:mm:ss')));
pr(' Berkas    : %s\n', fullfile('Program-(Code)','Swing-Up-Kit-Pendulum','mungkin_data_elo'));
pr(' Laju      : fs = %g Hz (tdec = 5), Ts = %.0f ms\n\n', R{1}.fs, 1e3/R{1}.fs);

for i = 1:nF
    pr('-----------------------------------------------------------------\n');
    pr(' [%d] %s  (%s)\n', i, files{i}, labels{i});
    pr('-----------------------------------------------------------------\n');
    pr(' Pengaturan firmware:\n%s\n', tag{i});
    if M{i}.est == 0
        nm = 'beda hingga';
    else
        nm = 'ELO';
    end
    pr(' Estimator  : est=%d (%s)\n', M{i}.est, nm);
    pr(' Bukti |x - xm|: rata-rata %.2f count, maks %.1f count\n', ...
       M{i}.emean/P.xpc, M{i}.emax/P.xpc);
    if M{i}.emax > 2*P.xpc
        pr('   -> posisi estimasi TIDAK disetel ke pengukuran: ELO aktif.\n');
    else
        pr('   -> posisi estimasi sama dengan pengukuran: beda hingga.\n');
    end
    pr(' Jendela balance : t = %.2f..%.2f s (%.1f s, %d sampel)\n', ...
       M{i}.t1, M{i}.t2, M{i}.t2-M{i}.t1, M{i}.n);
    pr(' Cart            : min %+.1f mm, maks %+.1f mm, amplitudo %.1f mm, rata2 %+.1f mm\n', ...
       1e3*M{i}.xmin, 1e3*M{i}.xmax, 1e3*M{i}.amp, 1e3*M{i}.xmean);
    pr(' Periode         : %.2f s (zero crossing), %.2f s (puncak FFT, %.2f Hz)\n', ...
       M{i}.T, 1/M{i}.fpeak, M{i}.fpeak);
    pr(' Pendulum        : |phi| maks %.1f mrad (%.2f deg), RMS %.1f mrad\n', ...
       1e3*M{i}.phimax, M{i}.phimax*180/pi, 1e3*M{i}.phirms);
    pr(' Duty            : RMS %.3f, fraksi |u| >= 0.99 = %.1f%%\n', ...
       M{i}.urms, 100*M{i}.usat);
    pr(' Tertahan        : %.0f%% waktu, %d kejadian (>= 3 sampel tanpa perubahan count)\n', ...
       100*M{i}.fstuck, M{i}.nStuck);
    pr('   |u| median saat tertahan %.3f duty\n', M{i}.uStuck);
    pr(' Saat lepas      : |u| median %.3f, |phi| median %.1f mrad (%.2f deg)\n', ...
       M{i}.uLepas, 1e3*M{i}.phiLepas, M{i}.phiLepas*180/pi);
    pr(' Kecepatan ELO saat cart tertahan:\n');
    pr('   |xdot| median %.1f mm/s, p95 %.1f mm/s;  |phidot| median %.1f mrad/s\n', ...
       1e3*M{i}.vStuckMed, 1e3*M{i}.vStuckP95, 1e3*M{i}.wStuckMed);
    pr('\n');
end

pr('=================================================================\n');
pr(' PERBANDINGAN LINTAS RUN\n');
pr('=================================================================\n');
pr(' kasus           est   A[mm]  T[s]  maxphi  tertahan  dwell  u_tahan  RMS u  sat\n');
pr('                                  [mrad]     [%%]            [duty]     [%%]\n');
for i = 1:nF
    pr(' %-15s %3d %6.1f %5.2f %7.1f %8.0f %6d %8.3f %6.3f %5.1f\n', ...
       labels{i}, M{i}.est, 1e3*M{i}.amp, M{i}.T, 1e3*M{i}.phimax, ...
       100*M{i}.fstuck, M{i}.nStuck, M{i}.uStuck, M{i}.urms, 100*M{i}.usat);
end
pr('\n Catatan: log ELO berasal dari build lama (xlim = 0,130, belum mencatat\n');
pr(' est= di #CFG); log FD dari build baru (xlim = 0,120, est= tercatat).\n');
pr(' Kondisi awal dan urutan run tidak identik, jadi perbandingan indikatif.\n');
pr(' - Bila |xdot| saat tertahan mendekati nol, kecepatan ELO jujur dan cart\n');
pr('   memang menunggu sampai kemiringan pendulum memasok duty lepas.\n');
pr(' - Ambang lepas acuan u0 = Fs/ku = %.3f duty, |phi| = %.1f mrad.\n', ...
   P.Fs/P.ku, 1e3*(P.Fs/P.ku)/abs(Klqr(2)));
fclose(fid);

save(fullfile(outDir,'analisis_log_elo.mat'),'R','M','tag','files');

% ---------------------------------------------------------------- gambar
fig = figure('Color','w','Position',[60 50 1400 700]);
for i = 1:nF
    Rr = R{i}; Mm = M{i};
    subplot(3,4,i); hold on; grid on;
    arsir(Rr.t, Mm.stuckMask, [-1e3 1e3]);
    plot(Rr.t, 1e3*Rr.xm, 'Color',[0.6 0.6 0.6]);
    plot(Rr.t, 1e3*Rr.x, 'k');
    xlim([Mm.t1 Mm.t2]); ylim([-150 150]); xlabel('t [s]'); ylabel('x [mm]');
    title(sprintf('%s: cart',labels{i}), 'FontSize',9);
    subplot(3,4,4+i); hold on; grid on;
    plot(Rr.t, 1e3*Rr.phi, 'k'); xlim([Mm.t1 Mm.t2]);
    xlabel('t [s]'); ylabel('\phi [mrad]');
    title('sudut pendulum (estimasi)','FontSize',9);
    subplot(3,4,8+i); hold on; grid on;
    plot(Rr.t, Rr.u, 'k'); xlim([Mm.t1 Mm.t2]);
    yline( P.Fs/P.ku,'r--'); yline(-P.Fs/P.ku,'r--');
    xlabel('t [s]'); ylabel('u [duty]'); title('duty','FontSize',9);
end
exportgraphics(fig, fullfile(outDir,'analisis_log_elo.png'),'Resolution',150);

% Zoom 6 s: ELO vs beda hingga, visc = 0.
cols = [1 3];
fig = figure('Color','w','Position',[60 40 1000 820]);
for jc = 1:numel(cols)
    i = cols(jc);
    t1 = M{i}.t1 + 4; t2 = t1 + 6;
    if t2 > M{i}.t2, t2 = M{i}.t2; t1 = t2 - 6; end
    subplot(4,2,jc); hold on; grid on;
    arsir(R{i}.t, M{i}.stuckMask, [-1e3 1e3]);
    plot(R{i}.t, 1e3*R{i}.x, 'k'); xlim([t1 t2]); ylim([-150 150]);
    ylabel('x [mm]'); title(labels{i},'FontSize',10);
    subplot(4,2,2+jc); hold on; grid on;
    plot(R{i}.t, 1e3*R{i}.phi, 'k'); xlim([t1 t2]); ylabel('\phi [mrad]');
    subplot(4,2,4+jc); hold on; grid on;
    plot(R{i}.t, R{i}.u, 'k'); xlim([t1 t2]); ylabel('u [duty]');
    yline( P.Fs/P.ku,'r--'); yline(-P.Fs/P.ku,'r--');
    subplot(4,2,6+jc); hold on; grid on;
    plot(R{i}.t, 1e3*R{i}.xdot, 'Color',[0.85 0.33 0.10]);
    xlim([t1 t2]); ylabel('\it{}x\rm{}dot [mm/s]'); xlabel('t [s]');
end
exportgraphics(fig, fullfile(outDir,'analisis_log_elo_zoom.png'),'Resolution',150);

fprintf('analisis_log_elo: selesai.\n');
for i = 1:nF
    fprintf('  %-14s est=%d : A=%5.1f mm, T=%.2f s, tertahan %2.0f%%, phi_lepas %5.1f mrad, xdot_tahan %.1f mm/s\n', ...
            labels{i}, M{i}.est, 1e3*M{i}.amp, M{i}.T, 100*M{i}.fstuck, ...
            1e3*M{i}.phiLepas, 1e3*M{i}.vStuckMed);
end

% =========================================================================
function s = baca_tag(cfg)
%BACA_TAG Ambil baris #CFG dan #ELO unik dari awal log serial.
seen = {};
c = char(cfg);
lines = strsplit(c, newline);
for i = 1:numel(lines)
    L = strtrim(lines{i});
    if (startsWith(L,'#CFG') || startsWith(L,'#ELO')) && ~any(strcmp(seen,L))
        seen{end+1} = L; %#ok<AGROW>
    end
end
s = strjoin(seen, newline);
end

function M = analisa(R,P)
%ANALISA Metrik balance, deteksi fase tertahan, dan uji kecepatan hantu.
fs = R.fs;
t = R.t(:)'; x = R.x(:)'; xm = R.xm(:)'; phi = R.phi(:)'; u = R.u(:)';
xd = R.xdot(:)'; wd = R.phidot(:)';
M.varian = '';
c = char(R.cfg);
k = strfind(c, 'varian=');
if ~isempty(k)
    j = k(1) + 7;
    while j <= numel(c) && c(j) ~= ' ', j = j + 1; end
    M.varian = c(k(1)+7 : j-1);
end
M.est = NaN;
k = strfind(c, 'est=');
if ~isempty(k)
    M.est = str2double(c(k(1)+4));
end
e = x - xm;
bal = (R.mode(:) == 3)';
M.emean = mean(abs(e(bal)));
M.emax  = max(abs(e));

% jendela balance: mulai 1 s setelah handover, sampai mode berubah.
i0  = find(bal,1);
iB  = find(t >= t(i0) + 1.0, 1);
iE  = numel(t);
k   = find(~bal(iB:end),1);
if ~isempty(k), iE = iB + k - 2; end
idx = iB:iE;
M.t1 = t(iB); M.t2 = t(iE); M.n = numel(idx);
xs  = x(idx); ps = phi(idx); us = u(idx); ts = t(idx);

M.xmin = min(xs); M.xmax = max(xs);
M.amp  = 0.5*(M.xmax - M.xmin);
M.xmean = mean(xs);
M.phimax = max(abs(ps)); M.phirms = sqrt(mean(ps.^2));
M.urms = sqrt(mean(us.^2)); M.usat = mean(abs(us) >= 0.99);

% periode dari zero crossing naik
xc = xs - M.xmean;
kz = find(xc(1:end-1) < 0 & xc(2:end) >= 0);
if numel(kz) >= 3
    M.T = mean(diff(ts))*mean(diff(kz));
else
    M.T = NaN;
end
% puncak FFT (jendela Hann manual, tanpa toolbox)
y = xs - mean(xs);
n = numel(y); nf = 2^nextpow2(n);
w = 0.5 - 0.5*cos(2*pi*(0:n-1)'/(max(n-1,1)));
Y = abs(fft(y(:).*w, nf));
f = (0:nf-1)*(fs/nf);
band = f > 0.05 & f < 5;
[~,ip] = max(Y(band));
fb = f(band); M.fpeak = fb(ip);

% fase tertahan: tidak ada perubahan count (dihitung pada larik penuh)
dx = abs(diff(xm));
still = dx <= 0.5*P.xpc;
d = diff([false still false]);
s0 = find(d == 1); s1 = find(d == -1) - 1;
len = s1 - s0 + 1;
keep = len >= 3 & s0 >= iB & s1 <= iE;
s0 = s0(keep); s1 = s1(keep);
M.nStuck = numel(s0);
msk = false(1,numel(t));
for j = 1:numel(s0), msk(s0(j):s1(j)) = true; end
M.stuckMask = msk;
M.fstuck = mean(msk(idx));
M.uStuck = median(abs(u(msk)));

% duty dan sudut saat lepas
uL = []; pL = [];
for j = 1:numel(s0)
    kEnd = s1(j);                       % sampel terakhir tertahan
    kNext = min(kEnd + 3, numel(t));
    if max(abs(diff(xm(kEnd:kNext)))) > 2*P.xpc
        uL(end+1) = mean(abs(u(max(kEnd-1,1):kEnd)));   %#ok<AGROW>
        pL(end+1) = abs(phi(kEnd));                      %#ok<AGROW>
    end
end
if isempty(uL)
    M.uLepas = NaN; M.phiLepas = NaN;
else
    M.uLepas = median(uL); M.phiLepas = median(pL);
end

% kecepatan estimasi saat tertahan (uji kecepatan hantu)
vs = abs(xd(idx)); ws = abs(wd(idx));
ms = msk(idx);
M.vStuckMed = median(vs(ms)); M.vStuckP95 = persen(vs(ms),95);
M.wStuckMed = median(ws(ms));

% Bila #CFG tidak mencatat est (build lama), simpulkan dari |x-xm|.
if isnan(M.est)
    if M.emax > 2*P.xpc, M.est = 1; else, M.est = 0; end
end
end

function p = persen(v,q)
%PERSEN Persentil tanpa toolbox statistik.
v = sort(v(:));
if isempty(v), p = NaN; return; end
p = v(min(max(round(q/100*numel(v)),1),numel(v)));
end

function arsir(t, msk, yl)
%ARSIR Arsir interval tempat msk bernilai benar.
d = diff([false msk false]);
s0 = find(d == 1); s1 = find(d == -1) - 1;
for j = 1:numel(s0)
    a = t(s0(j)); b = t(min(s1(j),numel(t)));
    patch([a b b a],[yl(1) yl(1) yl(2) yl(2)],[0.85 0.9 1], ...
          'EdgeColor','none','FaceAlpha',0.6);
end
end
