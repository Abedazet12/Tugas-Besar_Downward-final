function simpan_csv(T, outDir, nama)
%SIMPAN_CSV Tulis tabel hasil ke folder keluaran (UTF-8).
if ~exist(outDir, 'dir'), mkdir(outDir); end
berkas = fullfile(outDir, [nama '.csv']);
for k = 1:width(T)
    if isstring(T{:, k}) || iscategorical(T{:, k})
        T.(T.Properties.VariableNames{k}) = cellstr(string(T{:, k}));
    end
end
writetable(T, berkas, 'Encoding', 'UTF-8', 'Delimiter', ',');
fprintf('  [tabel ] %s\n', [nama '.csv']);
end
