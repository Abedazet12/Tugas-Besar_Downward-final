function E = sw_energi_total(z,P)
%SW_ENERGI_TOTAL Energi mekanik total sistem cart-pendulum (tanpa gesekan).
%
%   E = 0.5*Mp*xdot^2 - ml*cos(phi)*xdot*phidot + 0.5*Jp*phidot^2
%       + mgl*(1+cos(phi))
%
%   Sama dengan fungsi energi() pada verifikasi_model_pendulum.m. Besaran ini
%   kekal pada gerak bebas tanpa redaman (uji C5.1 dokumen verifikasi),
%   sedangkan besaran Ep pada sw_energi.m tidak kekal bila cart bergerak.
%
%   z berukuran 4 x N (satu keadaan per kolom).

E = 0.5*P.Mp*z(3,:).^2 ...
    - P.ml*cos(z(2,:)).*z(3,:).*z(4,:) ...
    + 0.5*P.Jp*z(4,:).^2 ...
    + P.mgl*(1+cos(z(2,:)));
end
