function p = pval_f(F, nu1, nu2)
%PVAL_F Nilai p untuk statistik F (tanpa Statistics Toolbox).
%
%   p = pval_f(F, nu1, nu2) memakai identitas fungsi beta tak lengkap:
%   P(F > f) = 1 - betainc(nu1 f /(nu1 f + nu2), nu1/2, nu2/2).

if ~isfinite(F) || F <= 0
    p = 1;
    return;
end
x = nu1 .* F ./ (nu1 .* F + nu2);
p = 1 - betainc(x, nu1/2, nu2/2);
end
