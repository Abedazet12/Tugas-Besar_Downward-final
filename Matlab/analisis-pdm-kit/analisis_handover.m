%% ANALISIS_HANDOVER
% Mengapa handover tertunda / gagal pada tiap log: menilai tiga syarat trigger
% firmware pada setiap lintasan dekat-tegak, memakai state estimasi terekam.
%
% Syarat (swingup_core.cpp baris 269-284, angka dari Matlab/syarat_handover.m):
%   c1 energi : |dE| <= dEThr * Estar,  dE = Estar - Ep,
%               Ep = 0,5*Jp*w^2 + mgl*(cos(phi)+1), Estar = 2*mgl
%   c2 sudut  : |wrapPi(phi)| <= phiThr (30 deg)
%   c3 arah   : phi*w <= 0  (menuju tegak)
%   ditambah  : syarat harus benar pada trigDwell = 2 sampel kendali berurutan
%   TRIG 0    : kotak cart (30 mm / 0,15 m/s) TIDAK menjadi syarat
%
% Catatan ketelitian: telemetri 100 Hz = tiap sampel kendali ke-5, sedangkan
% syarat dinilai tiap 2 ms. Jadi tabel ini menunjukkan syarat mana yang gagal
% dan seberapa jauh, bukan membuktikan aturan "2 sampel berurutan" terpenuhi.
% dE, phi, dan w yang dipakai syarat adalah besaran yang sama dengan yang
% direkam (dihitung dari state estimasi sebelum pembaruan observer).
%
% Keluaran: hasil/handover.csv dan tabel di layar.

clc;

A = parameter_pdm_kit();
H = syarat_handover();
Estar  = 2 * A.P.mgl;                 % energi di tegak [J]
dEbat  = H.dEThr * Estar;             % jendela energi [J]
wbat   = sqrt(2*dEbat/A.P.Jp);        % |w| setara di puncak [rad/s]

fprintf('=== SYARAT HANDOVER ===\n');
fprintf('Estar = %.4f J (2*mgl), dEThr = %.1f%% -> |dE| <= %.2f mJ\n', ...
    Estar, 100*H.dEThr, 1e3*dEbat);
fprintf('phiThr = %.0f deg, arah phi*w <= 0, dwell = %d sampel, trigCart = %d\n', ...
    rad2deg(H.phiThr), H.trigDwell, H.trigCart);
fprintf('setara: di puncak |w| <= %.2f rad/s (%.0f deg/s)\n\n', wbat, rad2deg(wbat));

% Karena Ep memuat energi kinetik, syarat energi bukan "dekat puncak" melainkan
% sebuah CINCIN: pada tiap sudut hanya rentang kecepatan tertentu yang lolos.
% Ep harus berada dalam Estar +- dEbat, jadi 0,5*Jp*w^2 harus berada dalam
% [Estar - dEbat - mgl*(cos(phi)+1), Estar + dEbat - mgl*(cos(phi)+1)].
fprintf('--- Cincin penerimaan syarat energi (c1) ---\n');
fprintf('  %8s %13s %13s\n', '|phi|', 'w_min', 'w_max');
for ang = 0:5:30
    pp = A.P.mgl * (cosd(ang) + 1);
    wlo = sqrt(max(0, 2*(Estar - dEbat - pp)/A.P.Jp));
    whi = sqrt(max(0, 2*(Estar + dEbat - pp)/A.P.Jp));
    fprintf('  %6.0f deg %10.2f rad/s %10.2f rad/s\n', ang, wlo, whi);
end
fprintf('\n');

if ~exist(A.folder_hasil, 'dir'), mkdir(A.folder_hasil); end
fid = fopen(fullfile(A.folder_hasil, 'handover.csv'), 'w');
fprintf(fid, 'log,t_s,phi_deg,w_rad_s,dE_mJ,c1_energi,c2_sudut,c3_arah,sebab\n');

for k = 1:numel(A.berkas)
    b = A.berkas(k);
    R = muat_log_pdm(fullfile(A.folder_data, [b.nama '.mat']));
    if isempty(R.iBal), continue; end
    t = R.t; ph = R.phi; w = R.phidot; dE = R.dE;
    fl = round(R.flags);
    trig = find(bitand(fl, 1) == 1, 1, 'first');
    % bit3 = "fired": hanya menyala pada langkah kendali tempat trigger terjadi,
    % tetapi telemetri hanya mengirim tiap langkah ke-5, jadi bit ini terlihat
    % pada ~1 dari 5 run. Bila tidak terlihat, waktu trigger tepat tidak dapat
    % ditentukan dari log (ketelitian +-10 ms).
    fired = find(bitand(fl, 8) == 8, 1, 'first');
    if isempty(trig)
        tTrig = t(end);
    else
        tTrig = t(trig);
    end

    % Ukuran perbandingan: syarat Energi termasuk energi kinetik, jadi
    % lintasan dekat-tegak tidak harus di puncak. Kelompokkan sampel yang
    % memenuhi c2 menjadi lintasan, pisah bila jaraknya > 3 sampel (30 ms).
    idx = find(abs(ph) <= H.phiThr & t < tTrig + 0.02);
    grup = zeros(0, 2);
    if ~isempty(idx)
        s = idx(1); p = idx(1);
        for i = idx(2:end).'
            if i - p > 3, grup(end+1, :) = [s p]; s = i; end   %#ok<SAGROW>
            p = i;
        end
        grup(end+1, :) = [s p];
    end

    nPuncak = 0;                      % lintasan puncak (|phi| < 5 deg) sebelum trigger
    for i = 2:numel(ph)-1
        if t(i) < tTrig && abs(ph(i)) < deg2rad(5) && ...
                abs(ph(i)) <= abs(ph(i-1)) && abs(ph(i)) <= abs(ph(i+1))
            nPuncak = nPuncak + 1;
        end
    end

    fprintf('--- %s (pdm=%d, est=%d): mode 3 mulai t = %.2f s, ', ...
        R.nama, R.pdm, R.est, tTrig);
    fprintf('lintasan puncak sebelum trigger: %d, pintu dekat-tegak: %d\n', ...
        nPuncak, size(grup, 1));
    fprintf('   %6s %7s %8s %9s %9s %6s %6s %6s   %s\n', 't[s]', '|phi|', 'w', ...
        'dE[mJ]', 'Ep/Estar', 'c1', 'c2', 'c3', 'sebab');
    for g = 1:size(grup, 1)
        [~, j] = min(abs(ph(grup(g,1):grup(g,2))));
        i = grup(g, 1) + j - 1;
        c1 = abs(dE(i)) <= dEbat;
        c2 = abs(ph(i)) <= H.phiThr;
        c3 = (ph(i)*w(i)) <= 0;
        if c1 && c2 && c3
            sebab = 'lolos';
        else
            nm = {};
            if ~c1, nm{end+1} = 'energi'; end   %#ok<SAGROW>
            if ~c2, nm{end+1} = 'sudut';  end   %#ok<SAGROW>
            if ~c3, nm{end+1} = 'arah';   end   %#ok<SAGROW>
            sebab = strjoin(nm, '+');
        end
        Ep = 1 - dE(i)/Estar;
        fprintf('   %6.2f %7.1f %+8.2f %+9.2f %9.4f %6d %6d %6d   %s\n', ...
            t(i), rad2deg(abs(ph(i))), w(i), 1e3*dE(i), Ep, c1, c2, c3, sebab);
        fprintf(fid, '%s,%.3f,%.2f,%+.3f,%+.3f,%d,%d,%d,"%s"\n', ...
            R.nama, t(i), rad2deg(ph(i)), w(i), 1e3*dE(i), c1, c2, c3, sebab);
    end
    if isempty(fired)
        fprintf('   trigger: t = %.2f s (bit0 menyala, langkah trigger tidak tercuplik)\n', tTrig);
    else
        fprintf(['   trigger: t = %.2f s, phi = %+.1f deg, w = %+.2f rad/s, ' ...
            'dE = %+.2f mJ, |dE| <= %.2f mJ: %d\n'], t(fired), ...
            rad2deg(ph(fired)), w(fired), 1e3*dE(fired), 1e3*dEbat, ...
            abs(dE(fired)) <= dEbat);
    end
    sel = t > tTrig - 1.0 & t <= tTrig;   % 1 s terakhir sebelum trigger
    fprintf('   1 s sebelum trigger: |w| maks %.2f rad/s, |phi| maks %.0f deg\n\n', ...
        max(abs(w(sel))), rad2deg(max(abs(ph(sel)))));
end
fclose(fid);
fprintf('selesai: %s\n', fullfile(A.folder_hasil, 'handover.csv'));
