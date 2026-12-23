%% JALANKAN_GESEK
% Studi simulasi: PDM carrier tinggi (balance / penuh) x model gesek dua suku.
%
% Menjawab tiga hal sekaligus:
%   (1) apakah plant dengan gesek dua suku (Fs di dekat nol, Fk saat meluncur,
%       plus kondisi stik) mengubah kesimpulan PWM vs PDM?
%   (2) apakah menaikkan carrier PDM dari 500 Hz ke 2/5 kHz menolong?
%   (3) apakah PDM penuh masih perlu, atau cukup pada fase balance?
% Model kontroler/estimator bisa dipilih satu suku (seperti firmware sekarang)
% atau dua suku (model yang benar), sehingga pengaruh galat model ikut terukur.
%
% Keluaran di hasil/: gesek.csv, gesek.json, ringkasan_gesek.txt,
% fig1_p2p_skenario.png, fig2_deret_waktu.png
%
% Jalankan dari folder ini: jalankan_gesek

clc; close all;

A = parameter_gesek();
if ~exist(A.folder_hasil, 'dir'), mkdir(A.folder_hasil); end
nS = numel(A.skenario);
nI = A.nIC;

fprintf('=== STUDI PDM x GESEK: %d skenario x %d kondisi awal ===\n', nS, nI);
fprintf('Ts = %.0f ms, Tmax = %.0f s, uMax = %.2f, vst = %.1f mm/s\n', ...
    1e3*A.Ts, A.Tmax, A.uMax, 1e3*A.vst);
fprintf('u0 = Fs/ku = %.4f, Fk/ku = %.4f\n\n', A.u0, A.uKin);

% =========================================================================
% (1) Jalankan semua skenario
% =========================================================================
H = struct('nama', {}, 'label', {}, 'gesek', {}, 'model', {}, 'pdm', {}, ...
           'fpdm', {}, 'K', {}, 'ok', {}, 'tHand', {}, 'p2p', {}, ...
           'p2pMed', {}, 'phiMax', {}, 'uCmdRms', {}, 'uRms', {}, ...
           'uAtas', {}, 'deadLP', {}, 'deadCmd', {}, 'dtPulsa', {}, ...
           'ripV', {}, 'M', {}, 'Rrep', {});

for s = 1:nS
    sk = A.skenario(s);
    t0 = tic;
    Ms = cell(1, nI);
    for ic = 1:nI
        R = sim_kaskade_gesek(sk, A, ic);
        Ms{ic} = metrik_gesek(R, A, sk);
        if ic == 3, Rrep = R; end          % IC phi0 = 0 untuk gambar
    end
    H(s).nama   = sk.nama;
    H(s).label  = sk.label;
    H(s).gesek  = sk.gesek;
    H(s).model  = sk.modelGesek;
    H(s).pdm    = sk.pdmMode;
    H(s).fpdm   = sk.fpdm;
    H(s).K      = sk.K;
    H(s).M      = Ms;
    H(s).Rrep   = Rrep;
    H(s).ok     = sum(cellfun(@(m) m.ok, Ms));
    H(s).tHand  = median(cellfun(@(m) m.tHand, Ms), 'omitnan');
    H(s).p2p    = median(cellfun(@(m) m.p2p, Ms), 'omitnan');
    H(s).p2pMed = median(cellfun(@(m) m.p2pMed, Ms), 'omitnan');
    H(s).phiMax = median(cellfun(@(m) m.phiMax, Ms), 'omitnan');
    H(s).uCmdRms = median(cellfun(@(m) m.uCmdRms, Ms), 'omitnan');
    H(s).uRms    = median(cellfun(@(m) m.uRms, Ms), 'omitnan');
    H(s).uAtas   = median(cellfun(@(m) m.uAtas, Ms), 'omitnan');
    H(s).deadLP  = median(cellfun(@(m) m.deadLP, Ms), 'omitnan');
    H(s).deadCmd = median(cellfun(@(m) m.deadCmd, Ms), 'omitnan');
    H(s).dtPulsa = Ms{1}.dtPulsa;
    H(s).ripV    = Ms{1}.ripV;
    fprintf('  %-11s ok %d/%d  tHand %5.2f s  p2p %7.1f mm  p2pMed %6.1f mm  (%.0f s)\n', ...
        sk.nama, H(s).ok, nI, H(s).tHand, H(s).p2p, H(s).p2pMed, toc(t0));
end

% =========================================================================
% (2) Tabel
% =========================================================================
fprintf('\n=== HASIL (median 9 kondisi awal) ===\n');
fprintf('%-11s %6s %7s %8s %8s %7s %7s %7s %7s %8s %8s\n', 'skenario', ...
    'ok', 'tHand', 'p2p', 'p2pMed', 'phiMax', 'uCmd', 'uRms', 'uAtas%', ...
    'dtPulsa', 'ripV');
fprintf('%-11s %6s %7s %8s %8s %7s %7s %7s %7s %8s %8s\n', '', '', '[s]', ...
    '[mm]', '[mm]', '[deg]', '[-]', '[-]', '', '[ms]', '[mm/s]');
for s = 1:nS
    fprintf('%-11s %3d/%d %7.2f %8.2f %8.2f %7.2f %7.3f %7.3f %7.1f %8.3f %8.2f\n', ...
        H(s).nama, H(s).ok, nI, H(s).tHand, H(s).p2p, H(s).p2pMed, ...
        H(s).phiMax, H(s).uCmdRms, H(s).uRms, 100*H(s).uAtas, ...
        H(s).dtPulsa, H(s).ripV);
end
fprintf('\np2p      = jangkauan xm pada jendela balance [mm]\n');
fprintf('p2pMed   = median p2p geser 1 s pada jendela yang sama [mm]\n');
fprintf('uCmd     = RMS duty yang DIMINTA (pembanding usaha kendali)\n');
fprintf('uRms     = RMS duty yang DITERAPKAN (PDM: 1,00 karena +-uMax)\n');
fprintf('uAtas%%   = bagian waktu |u| instan >= u0 (gaya melewati breakaway)\n');
fprintf('dtPulsa  = lama satu pulsa ditahan = Ts/K; ripple arus ~ dtPulsa\n');
fprintf('ripV     = ripple kecepatan cart yang ditimbulkan pulsa [mm/s]\n');

% =========================================================================
% (3) Gambar
% =========================================================================
% fig1: p2p dan p2pMed per skenario (kiri: semua, kanan: hanya PDM)
fig = figure('Visible', 'off', 'Color', 'w', 'Position', [80 60 1250 500]);
p2 = [H.p2p]; pm = [H.p2pMed];
subplot(1, 2, 1);
bar([p2(:), pm(:)]);
grid on; set(gca, 'XTick', 1:nS, 'XTickLabel', {H.nama}, 'FontSize', 9);
xtickangle(40);
ylabel('amplitudo cart fase balance [mm]');
legend({'p2p jendela', 'median p2p geser 1 s'}, 'Location', 'northeast');
title('Semua skenario: PWM vs PDM');

isPdm = ~cellfun(@(c) strcmp(c, 'off'), {H.pdm});
subplot(1, 2, 2);
bar([p2(isPdm); pm(isPdm)].');
grid on; set(gca, 'XTick', 1:nnz(isPdm), 'XTickLabel', {H(isPdm).nama}, 'FontSize', 9);
xtickangle(40);
ylabel('amplitudo cart fase balance [mm]');
legend({'p2p jendela', 'median p2p geser 1 s'}, 'Location', 'northeast');
title('Hanya PDM: pengaruh carrier dan gerbang mode');
exportgraphics(fig, fullfile(A.folder_hasil, 'fig1_p2p_skenario.png'), ...
    'Resolution', 140);
close(fig);

% fig2: deret waktu xm untuk IC phi0 = 0 pada empat skenario kunci
kunci = {'PWM-dua', 'FULL-500', 'FULL-2k', 'FULL-5k'};
fig = figure('Visible', 'off', 'Color', 'w', 'Position', [80 60 1000 640]);
for q = 1:numel(kunci)
    s = cari_skenario(H, kunci{q});
    if isempty(s), continue; end
    subplot(numel(kunci), 1, q);
    R = H(s).Rrep;
    plot(R.t, 1000*R.xtrue, 'k'); hold on;
    plot(R.t, 1000*R.xm, 'Color', [0.65 0.65 0.65]);
    if ~isnan(R.tHand), xline(R.tHand, 'b--'); end
    grid on; ylabel('x [mm]');
    title(sprintf('%s  (p2p %.1f mm, p2pMed %.1f mm)', H(s).nama, ...
        H(s).p2p, H(s).p2pMed), 'Interpreter', 'none');
    if q == numel(kunci), xlabel('t [s]'); end
end
exportgraphics(fig, fullfile(A.folder_hasil, 'fig2_deret_waktu.png'), ...
    'Resolution', 140);
close(fig);

% =========================================================================
% (4) Berkas keluaran
% =========================================================================
fid = fopen(fullfile(A.folder_hasil, 'gesek.csv'), 'w');
fprintf(fid, ['skenario,gesek,model,pdm,fpdm,K,ok,nIC,tHand_s,p2p_mm,' ...
    'p2pMed_mm,phiMax_deg,uCmdRms,uRms,uAtas_pct,deadLP_pct,deadCmd_pct,' ...
    'dtPulsa_ms,ripV_mm_s\n']);
for s = 1:nS
    fprintf(fid, '%s,%s,%s,%s,%d,%d,%d,%d,%.3f,%.3f,%.3f,%.3f,%.4f,%.4f,%.2f,%.2f,%.2f,%.3f,%.3f\n', ...
        H(s).nama, H(s).gesek, H(s).model, H(s).pdm, H(s).fpdm, H(s).K, ...
        H(s).ok, nI, H(s).tHand, H(s).p2p, H(s).p2pMed, H(s).phiMax, ...
        H(s).uCmdRms, H(s).uRms, 100*H(s).uAtas, 100*H(s).deadLP, ...
        100*H(s).deadCmd, H(s).dtPulsa, H(s).ripV);
end
fclose(fid);

tulis_ringkasan(fullfile(A.folder_hasil, 'ringkasan_gesek.txt'), A, H, nI);
J = rmfield(H, {'M', 'Rrep'});
fid = fopen(fullfile(A.folder_hasil, 'gesek.json'), 'w');
fprintf(fid, '%s\n', jsonencode(J, 'PrettyPrint', true));
fclose(fid);

fprintf('\nselesai: hasil di %s\n', A.folder_hasil);


% =========================================================================
function s = cari_skenario(H, nama)
s = [];
for i = 1:numel(H)
    if strcmp(H(i).nama, nama), s = i; return; end
end
end

% =========================================================================
function tulis_ringkasan(berkas, A, H, nI)
%TULIS_RINGKASAN Tabel siap-salin.
fid = fopen(berkas, 'w');
if fid < 0, return; end
c = @(varargin) fprintf(fid, varargin{:});
c('STUDI SIMULASI: PDM CARRIER TINGGI x MODEL GESEK DUA SUKU\n');
c('Skrip: Matlab/simulasi-pdm-gesek/jalankan_gesek.m\n');
c('Plant: Matlab/bandingkan_plant/plant_maju.m (stik + Stribeck opsional)\n');
c('Model kontroler: Matlab/swingup/cermin_firmware.m + plant_deriv.m\n');
c('Ts = %.0f ms, Tmax = %.0f s, uMax = %.2f, vst = %.1f mm/s\n', ...
    1e3*A.Ts, A.Tmax, A.uMax, 1e3*A.vst);
c('u0 = Fs/ku = %.4f, Fk/ku = %.4f, nIC = %d\n\n', A.u0, A.uKin, nI);
c('%-11s %-9s %-6s %6s %6s %8s %8s %8s %8s\n', 'skenario', 'gesek', ...
    'model', 'fpdm', 'ok', 'p2p', 'p2pMed', 'uCmd', 'dtPulsa');
for s = 1:numel(H)
    c('%-11s %-9s %-6s %6d %3d/%d %8.2f %8.2f %8.3f %8.3f\n', H(s).nama, ...
        H(s).gesek, H(s).model, H(s).fpdm, H(s).ok, nI, H(s).p2p, ...
        H(s).p2pMed, H(s).uCmdRms, H(s).dtPulsa);
end
fclose(fid);
end
