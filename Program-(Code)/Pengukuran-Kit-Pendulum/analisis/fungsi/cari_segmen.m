function [k0, k1] = cari_segmen(mask)
%CARI_SEGMEN Segmen kontinu terpanjang dari sebuah topeng logis.
%
%   [k0, k1] = cari_segmen(mask) mengembalikan indeks awal dan akhir segmen
%   terpanjang tempat mask bernilai true. Bila tidak ada, k0 = k1 = 0.

mask = mask(:);
d = diff([false; mask; false]);
awal  = find(d == 1);
akhir = find(d == -1) - 1;
if isempty(awal)
    k0 = 0; k1 = 0;
    return;
end
[~, i] = max(akhir - awal);
k0 = awal(i);
k1 = akhir(i);
end
