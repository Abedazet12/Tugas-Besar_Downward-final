function M = metrik(t, x, phi, u, mode, xLim)
%METRIK Metrik kinerja kaskade dari satu rekaman (log atau simulasi).
%
%   M = METRIK(t, x, phi, u, mode, xLim)
%
%   Definisi (sama untuk data percobaan dan simulasi, supaya dapat
%   dibandingkan langsung):
%     tHand      : waktu sampel pertama dengan mode = 3 (balance)
%     maxX       : max |x| sepanjang rekaman
%     oscAmp     : setengah rentang x pada jendela 1-3 s setelah handover
%                  (amplitudo osilasi cart, Protokol 4.10)
%     tSettle    : waktu terakhir |x| >= 5 mm setelah handover, dihitung
%                  dari tHand (0 bila langsung di dalam pita)
%     maxPhiBal  : max |phi| setelah handover
%     uRmsBal    : RMS duty setelah handover
%     okBal      : tetap |phi| < 0,35 rad dan |x| <= xLim sampai akhir

t = t(:); x = x(:); phi = phi(:); u = u(:); mode = mode(:);

M.tHand = NaN; M.maxX = max(abs(x)); M.oscAmp = NaN; M.tSettle = NaN;
M.maxPhiBal = NaN; M.uRmsBal = NaN; M.okBal = false;
M.xAkhir = x(end); M.maxXBal = NaN; M.durasi = t(end);

i3 = find(mode == 3, 1);
if isempty(i3), return; end
M.tHand = t(i3);

m = t >= M.tHand + 1.0 & t <= M.tHand + 3.0;
if nnz(m) > 5
    M.oscAmp = (max(x(m)) - min(x(m))) / 2;
end

% fase balance dinilai 0,5 s setelah handover: saat trigger |phi| masih
% boleh sampai 30 derajat, jadi 0,5 s pertama bukan cermin mutu balance
iB = find(t >= M.tHand + 0.5, 1);
if isempty(iB), iB = i3; end
xb = x(iB:end); pb = phi(iB:end); tb = t(iB:end); ub = u(iB:end);
M.maxPhiBal = max(abs(pb));
M.maxXBal   = max(abs(xb));
M.uRmsBal   = sqrt(mean(ub.^2));

k = find(abs(xb) >= 0.005, 1, 'last');
if isempty(k)
    M.tSettle = 0;
elseif k < numel(tb)
    M.tSettle = tb(k+1) - M.tHand;
end

M.okBal = (M.maxPhiBal < 0.35) && (M.maxXBal <= xLim);
end
