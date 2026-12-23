%% SW_ANIMASI
% Animasi pendulum-on-cart untuk enam varian: plant nominal, stiction, dan
% Stribeck, masing-masing dengan feedforward Coulomb saja (kinetik) dan
% dengan tambahan suku viskos.
%
% Keluaran: hasil/video/anim_<plant>_<kin|vis>.mp4
%
% Jalankan dari folder Matlab/swingup:  matlab -batch "sw_animasi"

clear; close all; clc;
here = fileparts(mfilename('fullpath'));
if isempty(here), here = pwd; end
addpath(fullfile(here,'stiction'));
outDir = fullfile(here,'hasil','video');
if ~exist(outDir,'dir'), mkdir(outDir); end

[P,cfg,G] = sw_params();
Sd = load(fullfile(here,'hasil','desain_swingup.mat'));
G = Sd.D.G;
cfg.ffMode = 'sign';  cfg.ffModeBal = 'vel';
[Ps,cfS,~,Vs] = st_params();
cfS.ffMode = cfg.ffMode;  cfS.ffModeBal = cfg.ffModeBal;

Z0 = [0; -pi; 0; 0];                 % theta0 = 0, x0 = 0: sama untuk enam varian
plantName = {'nominal','stiction','stribeck'};
ffName    = {'kin','vis'};
ffLabel   = {'Coulomb saja (kinetik)','Coulomb + suku viskos'};
fps = 40;

% Geometri gambar (satuan meter)
bw  = 0.070;   bh = 0.045;           % badan cart
rw  = 0.010;                         % jari-jari roda
yr  = -0.0425;                       % permukaan rel (dasar roda)
py  =  bh/2;                         % poros pendulum (puncak cart)

fprintf('=================================================================\n');
fprintf(' ANIMASI ENAM VARIAN\n');
fprintf('=================================================================\n');

for ip = 1:3
    for iq = 1:2
        bq = iq - 1;                 % iq=1 -> kinetik (ffBeq 0), iq=2 -> +viskos (1)
        cf = cfg;  cf.ffBeq = bq;
        if ip == 1
            [L,~,~] = sw_elo_design(P,cf);
            opt = struct('Tmax',cf.TswMax+cf.Tend,'elo',true,'L',L, ...
                         'trigger',true,'kick',true,'ff',cf.ffMode,'recCols',1);
            R = sw_sim_core(P,cf,G,Z0,opt);
            plantLabel = 'Plant nominal';
        else
            cfs = cfS;  cfs.ffBeq = bq;
            [Ls,~,~] = sw_elo_design(Ps,cfs);
            optS = struct('Tmax',cfs.TswMax+cfs.Tend,'elo',true,'L',Ls, ...
                          'trigger',true,'kick',true,'ff',cfs.ffMode,'recCols',1);
            PV = Ps;  PV.Fs = Vs.FsNom;
            if ip == 2
                PV.slip = 'kinetic';
                plantLabel = sprintf('Plant gesek statik (F_s = %.3f N)', Vs.FsNom);
            else
                PV.slip = 'stribeck';
                plantLabel = sprintf('Plant cabang Stribeck (F_s = %.3f N)', Vs.FsNom);
            end
            R = st_sim_core(PV,cfs,G,Z0,optS);
        end
        plantLabel = strrep(plantLabel, '.', ',');

        H = R.H;
        tt = H.t(:).';
        zz = squeeze(H.Z(:,1,:));
        uu = squeeze(H.U(1,:)).';
        md = squeeze(H.mode(1,:)).';
        tTrig = R.tTrig(1);
        if isfinite(tTrig), tEnd = min(tt(end), tTrig + 2.5);
        else,                tEnd = tt(end); end
        idx = unique(round((0:1/fps:tEnd)/cf.Ts) + 1);
        idx = idx(idx <= numel(tt));

        fname = sprintf('anim_%s_%s.mp4', plantName{ip}, ffName{iq});
        vw = VideoWriter(fullfile(outDir,fname), 'MPEG-4');
        vw.FrameRate = fps;  vw.Quality = 92;
        open(vw);

        f = figure('Visible','off','Position',[100 100 640 980],'Color','w');
        set(f,'Renderer','painters');
        ax = axes('Parent',f,'Position',[0.02 0.02 0.96 0.90]);
        hold(ax,'on'); axis(ax,'equal');
        xlim(ax,[-0.21 0.21]); ylim(ax,[-0.40 0.40]);
        set(ax,'XTick',[],'YTick',[],'Box','on','Color',[0.985 0.985 0.985]);

        % rel, batas geometri, batas operasional
        plot(ax,[-P.xGeo P.xGeo],[yr yr],'-','Color',[0.40 0.40 0.40],'LineWidth',4);
        for xs = [-P.xGeo P.xGeo]
            plot(ax,[xs xs],[yr-0.012 yr+0.012],'-','Color',[0.40 0.40 0.40],'LineWidth',3);
        end
        for xs = [-cfg.xLim cfg.xLim]
            plot(ax,[xs xs],[-0.10 -0.02],':','Color',[0.85 0.20 0.20],'LineWidth',1.8);
        end

        cart = rectangle(ax,'Position',[-bw/2 -bh/2 bw bh],'Curvature',0.12, ...
            'FaceColor',[0.25 0.45 0.70],'EdgeColor',[0.10 0.10 0.10],'LineWidth',1.4);
        w1 = rectangle(ax,'Position',[-bw/2+0.010 yr+rw-rw rw*2 rw*2], ...
            'Curvature',1,'FaceColor',[0.18 0.18 0.18],'EdgeColor','none');
        w2 = rectangle(ax,'Position',[ bw/2-0.030 yr+rw-rw rw*2 rw*2], ...
            'Curvature',1,'FaceColor',[0.18 0.18 0.18],'EdgeColor','none');
        rod = plot(ax,[0 0],[py py+P.L],'-','Color',[0.85 0.35 0.10],'LineWidth',5);
        bob = rectangle(ax,'Position',[-0.024 -0.024 0.048 0.048],'Curvature',1, ...
            'FaceColor',[0.85 0.35 0.10],'EdgeColor',[0.10 0.10 0.10],'LineWidth',1.4);

        title(ax,sprintf('%s — %s', plantLabel, ffLabel{iq}),'FontSize',12, ...
            'FontWeight','bold');
        txtT = text(ax,0.015,0.955,'','Units','normalized','FontSize',11, ...
            'VerticalAlignment','top','HorizontalAlignment','left','FontWeight','bold');
        txtM = text(ax,0.015,0.905,'','Units','normalized','FontSize',10, ...
            'VerticalAlignment','top','HorizontalAlignment','left', ...
            'Color',[0.20 0.35 0.55]);

        for k = idx
            x = zz(1,k);  phi = zz(2,k);
            tipx = x - P.L*sin(phi);
            tipy = py + P.L*cos(phi);
            set(cart,'Position',[x-bw/2 -bh/2 bw bh]);
            set(w1,'Position',[x-bw/2+0.010 yr+rw-rw rw*2 rw*2]);
            set(w2,'Position',[x+bw/2-0.030 yr+rw-rw rw*2 rw*2]);
            set(rod,'XData',[x tipx],'YData',[py tipy]);
            set(bob,'Position',[tipx-0.024 tipy-0.024 0.048 0.048]);
            if md(k) == 3
                set(rod,'Color',[0.15 0.60 0.25]);
                set(bob,'FaceColor',[0.15 0.60 0.25]);
            else
                set(rod,'Color',[0.85 0.35 0.10]);
                set(bob,'FaceColor',[0.85 0.35 0.10]);
            end
            set(txtT,'String',sprintf('t = %.2f s     u = %+.2f', tt(k), uu(k)));
            set(txtT,'String',strrep(get(txtT,'String'), '.', ','));
            if md(k) == 3, s = 'fase balance (LQR)'; else, s = 'fase swing-up'; end
            if isfinite(tTrig) && tt(k) >= tTrig
                s = sprintf('%s  —  handover pada %.2f s', s, tTrig);
            end
            set(txtM,'String',strrep(s,'.',','));
            drawnow;
            writeVideo(vw, getframe(f));
        end
        close(vw); close(f);
        fprintf('  %-34s %-24s -> %s (%d frame)\n', plantLabel, ffLabel{iq}, ...
            fname, numel(idx));
    end
end

fprintf('\nBerkas video: %s\n', outDir);
