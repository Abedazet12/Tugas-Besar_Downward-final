function simpan_csv(T, P, nama)
%SIMPAN_CSV Tulis tabel ke folder hasil kit sebagai CSV UTF-8.
%
%   simpan_csv(T, P, 'parameter_model') menulis <akarHasil>/<nama>.csv.
%   T boleh table, struct array, atau cell array.

if ~exist(P.akarHasil, 'dir'), mkdir(P.akarHasil); end
berkas = fullfile(P.akarHasil, [nama '.csv']);
try
    if istable(T)
        writetable(T, berkas, 'Encoding', 'UTF-8', 'Delimiter', ',');
    elseif isstruct(T)
        writetable(struct2table(T), berkas, 'Encoding', 'UTF-8', 'Delimiter', ',');
    else
        writecell(T, berkas, 'Encoding', 'UTF-8', 'Delimiter', ',');
    end
    fprintf('    [tabel ] %s\n', [nama '.csv']);
catch ME
    warning('simpan_csv:gagal', 'Gagal menyimpan %s: %s', nama, ME.message);
end
end
