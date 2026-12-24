function gambar_laporan(A, B, C, S, figDir)
%GAMBAR_LAPORAN Gambar deret waktu representatif untuk Bagian III-B.
%
%   Satu kondisi awal dipilih untuk tiap studi; kondisi awal yang sama juga
%   ada di agregat sembilan run. Garis putus-putus = estimator beda hingga,
%   garis penuh = ELO.

colFD  = [0.8500 0.3250 0.0980];
colELO = [0.0000 0.4470 0.7410];
set(0,'defaultAxesFontName','Times New Roman');
set(0,'defaultTextFontName','Times New Roman');

% ------------------------------------------------------------- balance
% Ik = 3: x0 = -20 mm, phi0 = +0.15 rad; cart bergerak paling jauh (86 mm).
ib = 3;
Rf = B{1, ib};  Re = B{2, ib};
t = Rf.t;  m = t <= 3.0;

f = figure('Visible','off','Color','w','Units','inches','Position',[1 1 3.25 4.10]);
tl = tiledlayout(4,1,'TileSpacing','compact','Padding','compact');

nexttile; hold on;
plot(t(m), rad2deg(Rf.phi(m)), '--','Color',colFD,'LineWidth',1.0);
plot(t(m), rad2deg(Re.phi(m)), '-','Color',colELO,'LineWidth',1.0);
ylabel('\phi [deg]'); grid on; box off;
legend({'FD','ELO'},'Location','southeast','FontSize',7);
set(gca,'FontSize',8,'XLim',[0 3]);

nexttile; hold on;
plot(t(m), 1e3*Rf.x(m), '--','Color',colFD,'LineWidth',1.0);
plot(t(m), 1e3*Re.x(m), '-','Color',colELO,'LineWidth',1.0);
ylabel('x [mm]'); grid on; box off;
set(gca,'FontSize',8,'XLim',[0 3]);

nexttile; hold on;
plot(t(m), Rf.phidoth(m)-Rf.phidot(m), '--','Color',colFD,'LineWidth',0.9);
plot(t(m), Re.phidoth(m)-Re.phidot(m), '-','Color',colELO,'LineWidth',0.9);
ylabel('e_{\omega} [rad/s]'); grid on; box off;
set(gca,'FontSize',8,'XLim',[0 3]);

nexttile; hold on;
plot(t(m), 1e3*(Rf.xdoth(m)-Rf.xdot(m)), '--','Color',colFD,'LineWidth',0.9);
plot(t(m), 1e3*(Re.xdoth(m)-Re.xdot(m)), '-','Color',colELO,'LineWidth',0.9);
ylabel('e_v [mm/s]'); xlabel('t [s]'); grid on; box off;
set(gca,'FontSize',8,'XLim',[0 3]);

exportgraphics(f,fullfile(figDir,'fig_balance.png'),'Resolution',300, ...
    'BackgroundColor','white');
close(f);

% ------------------------------------------------------- sistem lengkap
% Ik = 3: mulai tepat di hanging equilibrium.
ic = 3;
Rf = C{1, ic};  Re = C{2, ic};
t = Rf.t;  m = t <= 10.0;

f = figure('Visible','off','Color','w','Units','inches','Position',[1 1 3.25 3.45]);
tl = tiledlayout(3,1,'TileSpacing','compact','Padding','compact');

nexttile; hold on;
plot(t(m), rad2deg(Rf.phi(m)), '--','Color',colFD,'LineWidth',1.0);
plot(t(m), rad2deg(Re.phi(m)), '-','Color',colELO,'LineWidth',1.0);
xline(Rf.tHand,'--','Color',colFD,'LineWidth',0.8,'HandleVisibility','off');
xline(Re.tHand,':','Color',colELO,'LineWidth',0.9,'HandleVisibility','off');
ylabel('\phi [deg]'); grid on; box off;
legend({'FD','ELO'},'Location','southeast','FontSize',7);
set(gca,'FontSize',8,'XLim',[0 10]);

nexttile; hold on;
plot(t(m), 1e3*Rf.x(m), '--','Color',colFD,'LineWidth',1.0);
plot(t(m), 1e3*Re.x(m), '-','Color',colELO,'LineWidth',1.0);
xline(Rf.tHand,'--','Color',colFD,'LineWidth',0.8,'HandleVisibility','off');
xline(Re.tHand,':','Color',colELO,'LineWidth',0.9,'HandleVisibility','off');
ylabel('x [mm]'); grid on; box off;
set(gca,'FontSize',8,'XLim',[0 10]);

nexttile; hold on;
plot(t(m), Rf.uMean(m), '--','Color',colFD,'LineWidth',0.8);
plot(t(m), Re.uMean(m), '-','Color',colELO,'LineWidth',0.8);
xline(Rf.tHand,'--','Color',colFD,'LineWidth',0.8,'HandleVisibility','off');
xline(Re.tHand,':','Color',colELO,'LineWidth',0.9,'HandleVisibility','off');
ylabel('\itu\rm [duty]'); xlabel('t [s]'); grid on; box off;
set(gca,'FontSize',8,'XLim',[0 10],'YLim',[-1.05 1.05]);

exportgraphics(f,fullfile(figDir,'fig_lengkap.png'),'Resolution',300, ...
    'BackgroundColor','white');
close(f);

fprintf('Gambar: fig_balance (ic %d), fig_lengkap (ic %d).\n', ib, ic);
end
