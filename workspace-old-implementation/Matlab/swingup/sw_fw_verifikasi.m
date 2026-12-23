%% SW_FW_VERIFIKASI
% Membandingkan salinan MATLAB dari firmware (fw_mirror.m) dengan simulator
% rujukan (sw_sim_core.m) untuk empat kombinasi:
%
%   varian trigger : tanpa kotak cart (TRIG 0) dan lengkap (TRIG 1)
%   suku viskos    : aktif (VISC 1) dan mati (VISC 0)
%
% Tiga jalur dibandingkan:
%   Ref  : sw_sim_core.m (double, rujukan laporan)
%   MirD : fw_mirror.m dengan prec = 'double'  -> uji kesamaan algoritme
%   MirS : fw_mirror.m dengan prec = 'single'  -> perilaku pada float ESP32
%
% Keluaran: hasil/angka_fw_verifikasi.json, hasil/ringkasan_fw_verifikasi.txt,
%           hasil/fig/fig_fw_verifikasi.png
%
% Jalankan dari folder Matlab/swingup:  matlab -batch "sw_fw_verifikasi"

clear; close all; clc;
here = fileparts(mfilename('fullpath'));
if isempty(here), here = pwd; end
outDir = fullfile(here,'hasil');
figDir = fullfile(outDir,'fig');
if ~exist(outDir,'dir'), mkdir(outDir); end
if ~exist(figDir,'dir'), mkdir(figDir); end

diaryFile = fullfile(outDir,'ringkasan_fw_verifikasi.txt');
if exist(diaryFile,'file'), delete(diaryFile); end
diary(diaryFile); diary on;

[P,cfg,G] = sw_params();
[L,~,~] = sw_elo_design(P,cfg);

th0 = [-10 -5 0 5 10]*pi/180;
Z0  = [zeros(1,5); th0 - pi; zeros(1,5); zeros(1,5)];
Z0  = [Z0, [0; -pi+0.02; 0; 0.30], [0; -pi-0.02; 0; -0.30], ...
           [ 0.030; -pi; 0; 0], [-0.030; -pi; 0; 0]];
NIC = size(Z0,2);

nama = {'TRIG 0, VISC 1 (bawaan)', 'TRIG 0, VISC 0', ...
        'TRIG 1, VISC 1',          'TRIG 1, VISC 0'};
tc   = [false false true  true ];
vs   = [true  false true  false];

fprintf('=================================================================\n');
fprintf(' VERIFIKASI FIRMWARE TERHADAP SIMULATOR RUJUKAN\n');
fprintf('=================================================================\n');
fprintf(' Waktu : %s\n', char(datetime('now','Format','yyyy-MM-dd HH:mm:ss')));
fprintf(' %d kondisi awal, horizon %.0f s, Ts %.1f ms\n\n', ...
        NIC, cfg.TswMax+cfg.Tend, 1e3*cfg.Ts);

R = struct('nama',{},'nTrig',{},'nOk',{},'nSamaOk',{},'dT',{},'dUmax',{}, ...
           'dUawal',{},'tEdge',{},'maxXRef',{},'maxXMirD',{},'maxXMirS',{}, ...
           'tRef',{},'tMirD',{},'tMirS',{});

f = figure('Visible','off','Position',[60 60 980 760],'Color','w');
for q = 1:4
    cf = cfg;
    cf.trigCart = tc(q);
    cf.ffBeq    = double(vs(q));
    cf.xLim     = 0.100;
    opt = struct('Tmax',cf.TswMax+cf.Tend,'elo',true,'L',L,'trigger',true, ...
                 'kick',true,'ff',cf.ffMode,'recCols',1:NIC);
    Ref  = sw_sim_core(P,cf,G,Z0,opt);
    MirD = fw_mirror(struct('trigCart',tc(q),'visc',vs(q),'kick',true, ...
                            'Tmax',cf.TswMax+cf.Tend,'Z0',Z0,'prec','double'));
    MirS = fw_mirror(struct('trigCart',tc(q),'visc',vs(q),'kick',true, ...
                            'Tmax',cf.TswMax+cf.Tend,'Z0',Z0,'prec','single'));

    % --- salinan double vs rujukan: harus sama sampai galat pembulatan
    kEnd = min(size(MirD.u,1), size(Ref.H.U,2));
    dU10 = 0; tEdge = NaN;
    for j = 1:NIC
        uref = squeeze(Ref.H.U(j,1:kEnd)).';
        dU10 = max(dU10, max(abs(MirD.u(1:10,j) - uref(1:10))));
        i = find(abs(MirD.u(1:kEnd,j) - uref) > 1e-3, 1, 'first');
        if ~isempty(i) && isnan(tEdge), tEdge = Ref.t(i); end
    end
    dTd = (MirD.tTrig - Ref.tTrig)*1e3;

    % --- salinan single (float ESP32) vs rujukan
    dTs = (MirS.tTrig - Ref.tTrig)*1e3;
    mS  = isfinite(dTs);

    R(q).nama = nama{q};
    R(q).nTrig = MirS.nTrig;  R(q).nOk = MirS.nOk;
    R(q).nSamaOk = sum(Ref.ok == MirS.ok);
    R(q).tRef = Ref.tTrig;  R(q).tMirD = MirD.tTrig;  R(q).tMirS = MirS.tTrig;
    R(q).dT = dTs;
    R(q).dUmax = dU10;  R(q).dUawal = dTd(isfinite(dTd));
    R(q).tEdge = tEdge;
    R(q).maxXRef  = max(Ref.maxXsw);
    R(q).maxXMirD = max(MirD.maxX);
    R(q).maxXMirS = max(MirS.maxX);

    fprintf(' %s\n', nama{q});
    fprintf('   trigger  rujukan %d/%d, salinan double %d/%d, salinan float %d/%d\n', ...
            sum(Ref.trig), NIC, MirD.nTrig, NIC, MirS.nTrig, NIC);
    fprintf('   tangkap  rujukan %d/%d, salinan double %d/%d, salinan float %d/%d', ...
            sum(Ref.ok), NIC, MirD.nOk, NIC, MirS.nOk, NIC);
    fprintf('  (hasil sama %d/%d)\n', R(q).nSamaOk, NIC);
    fprintf('   salinan double: selisih duty 20 ms pertama %.1e, t trigger maks %.1f ms\n', ...
            dU10, max(abs(dTd(isfinite(dTd)))));
    fprintf('   selisih > 1e-3 duty muncul pada t = %.2f s (pembesaran fase pompa)\n', ...
            tEdge);
    fprintf('   salinan float : selisih t trigger maks %.0f ms, median %.0f ms\n', ...
            max(abs(dTs(mS))), median(abs(dTs(mS))));
    fprintf('   |x| maks: rujukan %.1f mm, double %.1f mm, float %.1f mm\n\n', ...
            1e3*R(q).maxXRef, 1e3*R(q).maxXMirD, 1e3*R(q).maxXMirS);

    subplot(2,2,q);
    plot(Ref.tTrig, MirS.tTrig, 'o','MarkerSize',7,'MarkerFaceColor',[0.2 0.5 0.75]);
    hold on; grid on;
    lo = min([Ref.tTrig MirS.tTrig])-0.2;  hi = max([Ref.tTrig MirS.tTrig])+0.2;
    plot([lo hi],[lo hi],'k--');
    xlim([lo hi]); ylim([lo hi]);
    xlabel('t handover rujukan [s]'); ylabel('t handover firmware float [s]');
    title(nama{q},'FontSize',9);
end
print(f,'-dpng','-r150',fullfile(figDir,'fig_fw_verifikasi.png')); close(f);

J = struct();
J.nama = {R.nama};
J.nTrig = [R.nTrig];  J.nOk = [R.nOk];  J.nSamaOk = [R.nSamaOk];
J.tRef = {R.tRef};  J.tMirD = {R.tMirD};  J.tMirS = {R.tMirS};  J.dT = {R.dT};
J.dUmax = [R.dUmax];
J.maxXRef = [R.maxXRef];  J.maxXMirD = [R.maxXMirD];  J.maxXMirS = [R.maxXMirS];
J.NIC = NIC;
fid = fopen(fullfile(outDir,'angka_fw_verifikasi.json'),'w');
fprintf(fid,'%s',jsonencode(J)); fclose(fid);

fprintf(' Berkas: %s\n', outDir);
diary off;
