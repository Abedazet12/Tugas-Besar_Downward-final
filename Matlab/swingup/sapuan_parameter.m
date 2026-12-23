%SAPUAN_PARAMETER Sapuan satu-parameter untuk memilih gain hukum swing-up.
%
%   Setiap parameter digeser satu per satu mengelilingi nilai nominal; yang
%   lain tetap. Untuk setiap nilai dijalankan kaskade penuh pada sembilan
%   kondisi awal (EST 0, pengukuran terkuantisasi, horizon 12 s) dan dicatat
%   jumlah handover, jumlah tangkapan, waktu handover median, serta ekskursi
%   cart maksimum.
%
%   Keluaran: swingup/hasil/sapuan_parameter.mat, .txt, .json
%   Jalankan: cd swingup; sapuan_parameter

clear; close all; clc;

here   = fileparts(mfilename('fullpath'));
if isempty(here), here = pwd; end
root   = fileparts(here);
addpath(root);
addpath(fullfile(root,'bersama'), fullfile(root,'lqr'), ...
        fullfile(root,'swingup'), fullfile(root,'estimator'));
outDir = fullfile(here,'hasil');
if ~exist(outDir,'dir'), mkdir(outDir); end

P  = parameter_plant();
G  = gain_swingup();
H  = syarat_handover();
S  = load(fullfile(root,'lqr','hasil','desain_lqr.mat'));
K  = S.K;
Ts = 2e-3; nsub = 2; nT = round(12.0/Ts);

th0 = [-10 -5 0 5 10]*pi/180;
Z0  = [zeros(1,5); th0 - pi; zeros(1,5); zeros(1,5)];
Z0  = [Z0, [0; -pi+0.02; 0; 0.30], [0; -pi-0.02; 0; -0.30], ...
            [ 0.030; -pi; 0; 0], [-0.030; -pi; 0; 0]];
nIC = size(Z0,2);

cfg = struct('est',0,'visc',true,'kick',true,'trigCart',H.trigCart, ...
             'K',K,'L',zeros(4,2),'uMax',1.0,'Ts',Ts,'nsub',nsub);

% nama parameter, nilai yang diuji
uji = { ...
  'aPump', [2.5 3.5 4.5 5.5 6.5]; ...
  'wRef',  [1.5 2.5 3.5]; ...
  'zRef',  [0.4 0.7 1.0]; ...
  'kp',    [65 130 260]; ...
  'kd',    [2.0 4.03 8.0]; ...
  'ki',    [0 0.05 0.15]};

hasil = struct('param',{},'nilai',{},'nTrig',{},'nOk',{},'tMed',{},'maxX',{});
for u = 1:size(uji,1)
    par = uji{u,1};
    vals = uji{u,2};
    for v = 1:numel(vals)
        Gt = G;
        Gt.(par) = vals(v);
        tT = nan(1,nIC); okS = false(1,nIC); mx = zeros(1,nIC);
        for j = 1:nIC
            z  = Z0(:,j);
            st = struct('xr',0,'vr',0,'integ',0,'zh',[0;0;0;0],'trig',false, ...
                'cnt',0,'k',0,'needInit',true,'fired',false,'xh5',zeros(5,1), ...
                'ph5',zeros(5,1),'nh5',0,'phiCont',0,'phiPrev',0, ...
                'uPrev1',0,'uPrev2',0);
            xh = zeros(1,nT); phh = zeros(1,nT);
            for i = 1:nT
                yx  = round(z(1)/P.xpc)*P.xpc;
                phq = round(wrap_pi(z(2))/P.thpc)*P.thpc;
                [uu, st, ~] = cermin_firmware(st, yx, wrap_pi(phq)+pi, P, Gt, H, cfg);
                mx(j) = max(mx(j), abs(z(1)));
                xh(i) = z(1); phh(i) = wrap_pi(z(2));
                if st.fired && isnan(tT(j)), tT(j) = (i-1)*Ts; end
                z = rk4_prop(z, uu, P, Ts, nsub);
                if abs(z(1)) > H.xLim, break; end
            end
            if ~isnan(tT(j)) && mx(j) <= H.xLim
                iTrig = round(tT(j)/Ts);
                iEndW = iTrig + round(6.0/Ts);
                if iEndW <= nT-1
                    idx = (iTrig+1):(iEndW+1);
                    out = abs(xh(idx)) > 0.05 | abs(phh(idx)) > 0.017;
                    q   = find(out,1,'last');
                    okS(j) = isempty(q) || (idx(q) <= iEndW+1 - round(0.8/Ts));
                end
            end
        end
        hasil(end+1) = struct('param',par,'nilai',vals(v), ...
            'nTrig',sum(~isnan(tT)),'nOk',sum(okS), ...
            'tMed',median(tT(~isnan(tT))),'maxX',max(mx)); %#ok<SAGROW>
        fprintf('%-6s = %6.2f : handover %d/9, tangkap %d/9, tMed %s s, max|x| %.1f mm\n', ...
            par, vals(v), sum(~isnan(tT)), sum(okS), ...
            sprintf('%.2f',median(tT(~isnan(tT)))), 1e3*max(mx));
    end
end

% ------------------------------------------------------------- ringkasan
fid = fopen(fullfile(outDir,'sapuan_parameter.txt'),'w');
pr = @(varargin) fprintf(fid,varargin{:});
pr('=================================================================\n');
pr(' SAPUAN SATU-PARAMETER HUKUM SWING-UP\n');
pr('=================================================================\n');
pr(' Waktu      : %s\n', char(datetime('now','Format','yyyy-MM-dd HH:mm:ss')));
pr(' Kontroler  : nominal, EST 0, TRIG 0, VISC 1\n');
pr(' Uji        : %d kondisi awal, horizon 12 s, pengukuran terkuantisasi\n', nIC);
pr('=================================================================\n\n');
pars = unique({hasil.param},'stable');
for u = 1:numel(pars)
    sel = strcmp({hasil.param},pars{u});
    pr('[%s]\n', pars{u});
    pr('  nilai   handover   tangkap   t median [s]   max|x| [mm]\n');
    for i = find(sel)
        pr('  %6.3g  %5d/9 %8d/9 %12s %14.1f\n', hasil(i).nilai, ...
           hasil(i).nTrig, hasil(i).nOk, ...
           sprintf('%.2f',hasil(i).tMed), 1e3*hasil(i).maxX);
    end
    pr('\n');
end
fclose(fid);

save(fullfile(outDir,'sapuan_parameter.mat'),'P','G','H','K','uji','hasil','nIC');
J = struct('uji',uji,'hasil',hasil,'nIC',nIC);
fidj = fopen(fullfile(outDir,'sapuan_parameter.json'),'w');
fprintf(fidj,'%s',jsonencode(J,'PrettyPrint',true));
fclose(fidj);

fprintf('sapuan_parameter: selesai.\n');
