function S = ci_korelasi(J, sse, nRes)
%CI_KORELASI Galat baku, selang kepercayaan 95%, dan matriks korelasi parameter.
%
%   S = ci_korelasi(J, sse, nRes)
%     J    : Jacobian residu (nRes x p) pada solusi (keluaran lsqnonlin)
%     sse  : jumlah kuadrat residu pada solusi
%     nRes : jumlah residu (derajat kebebasan = nRes - p)
%
%   Keluaran:
%     S.se    : galat baku tiap parameter
%     S.ci95  : setengah lebar selang 95% (1,96 se)
%     S.cov   : matriks kovarians parameter
%     S.corr  : matriks korelasi (1 di diagonal)
%     S.sigma : simpangan baku residu
%     S.rho   : korelasi maksimum di luar diagonal
%
%   Perhitungan memakai dekomposisi QR supaya tidak membalik J'J secara
%   langsung (Pers. 19 Protokol). Nilai CI formal ini PELENGKAP; ketidakpastian
%   utama dilaporkan dari bootstrap per run (Protokol 5.1 butir 7).

p = size(J, 2);
dof = max(1, nRes - p);
sigma2 = sse / dof;

% Kolom dengan sensitivitas nol (parameter menempel di batas atau tidak
% memengaruhi model) tidak dapat dipakai; CI-nya dilaporkan NaN.
skala = sqrt(sum(J.^2, 1));
aktif = skala > 0;

S.se = nan(1, p);
S.ci95 = nan(1, p);
S.cov = nan(p);
S.corr = nan(p);
S.rho = 0;
S.sigma = sqrt(sigma2);
S.dof = dof;
S.aktif = aktif;
if ~any(aktif)
    return;
end

Ja = J(:, aktif);
[~, R] = qr(Ja, 0);
Ri = R \ eye(size(R));
C = sigma2 * (Ri * Ri');

idxA = find(aktif);
S.se(idxA) = sqrt(max(diag(C), 0)).';
z95 = sqrt(2) * erfinv(0.95);     % 1,959964... tanpa Statistics Toolbox
S.ci95(idxA) = z95 * S.se(idxA);
S.cov(idxA, idxA) = C;

d = 1 ./ S.se(idxA);
Cc = C .* (d(:) * d(:)');
Cc(logical(eye(numel(idxA)))) = 1;
S.corr(idxA, idxA) = Cc;
S.corr(logical(eye(p))) = 1;

if numel(idxA) > 1
    Cabs = abs(Cc - eye(numel(idxA)));
    S.rho = max(Cabs(:));
end
end
