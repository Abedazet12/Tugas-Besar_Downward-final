function [Ep,dE,ratio] = sw_energi(phi,w,P)
%SW_ENERGI Energi pendulum dalam kerangka poros dan galat energinya.
%
%   [Ep,dE,ratio] = SW_ENERGI(phi,w,P)
%
%   Ep    = 0.5*Jp*w^2 + mgl*(cos(phi)+1)          [J]   persamaan (6)
%   dE    = E* - Ep = 2*mgl - Ep                   [J]   persamaan (8)
%   ratio = |dE|/E*                                [-]
%
%   phi adalah simpangan dari TEGAK (phi = theta - pi dengan theta diukur
%   dari vertikal bawah). Acuan energi potensial di posisi menggantung:
%     phi = +-pi (theta = 0)  ->  Ep = 0
%     phi = 0    (theta = pi) ->  Ep = 2*mgl = E*
%
%   Catatan: Ep hanya memuat energi rotasi pendulum terhadap poros dan energi
%   potensialnya. Energi kinetik cart dan suku silang cart-pendulum TIDAK
%   termasuk, sesuai persamaan (6) dokumen. Konsekuensinya dEp/dt = ml*cos(phi)
%   *xddot*phidot, yaitu kerja yang dilakukan poros yang bergerak; lihat
%   sw_verifikasi_energi.m.

Ep    = 0.5*P.Jp*w.^2 + P.mgl*(cos(phi)+1);
dE    = P.Estar - Ep;
ratio = abs(dE)/P.Estar;
end
