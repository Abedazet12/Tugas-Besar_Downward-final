function v = ambil(T, varian, kit, kolom)
%AMBIL Nilai satu sel tabel (varian x kit x kolom); NaN bila tidak ada.
v = NaN;
if isempty(T), return; end
m = T.varian == string(varian) & T.kit == string(kit);
if ~any(m), return; end
v = T.(kolom)(find(m, 1));
end
