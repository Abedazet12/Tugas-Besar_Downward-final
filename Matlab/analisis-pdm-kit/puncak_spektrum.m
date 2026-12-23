function P = puncak_spektrum(x, fs, pita, nPuncak)
%PUNCAK_SPEKTRUM Frekuensi dan amplitudo n puncak teratas spektrum.
%
%   P = PUNCAK_SPEKTRUM(x, fs, pita, nPuncak)
%
%   x       : deret waktu N x 1
%   fs      : laju sampel [Hz]
%   pita    : [fmin fmax] daerah pencarian [Hz]
%   nPuncak : jumlah puncak yang dicari (bawaan 3)
%
%   Keluaran P (struct): f, a  - vektor 1 x nPuncak [Hz, satuan x]; NaN bila
%   puncak tidak ditemukan.
%
%   Puncak pertama adalah maksimum global di dalam pita. Puncak berikutnya
%   dicari setelah spektrum di sekitar puncak sebelumnya dinolkan selebar
%   +-30 % frekuensinya, supaya satu puncak lebar tidak terhitung berulang.
%   Puncak yang kurang dari 10 % puncak pertama diabaikan (NaN).
%
%   Lihat juga SPEKTRUM_LOKAL, METRIK_PDM.

if nargin < 4 || isempty(nPuncak), nPuncak = 3; end

P = struct('f', NaN(1, nPuncak), 'a', NaN(1, nPuncak));

[f, amp] = spektrum_lokal(x, fs, pita);
if isempty(f) || numel(f) < 3
    return;
end
sel = (f >= pita(1)) & (f <= pita(2));
ff = f(sel);
aa = amp(sel);
if numel(ff) < 3
    return;
end
df = median(diff(ff));

for j = 1:nPuncak
    [am, k] = max(aa);
    if isempty(am) || ~isfinite(am) || am <= 0
        return;
    end
    if j > 1 && am < 0.10 * P.a(1)
        return;                       % sisa puncak terlalu kecil untuk berarti
    end
    P.f(j) = ff(k);
    P.a(j) = am;
    lebar = max(2, round(0.30 * ff(k) / df));
    aa(max(1, k - lebar):min(numel(aa), k + lebar)) = -Inf;
end
end
