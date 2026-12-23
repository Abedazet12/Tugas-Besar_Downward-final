function s = angka(x, fmt)
%ANGKA Teks terformat untuk nilai yang mungkin NaN (dipakai di tabel teks).
if isempty(x) || ~isfinite(x)
    s = '-';
else
    s = sprintf(fmt, x);
end
end
