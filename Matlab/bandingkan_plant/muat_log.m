function LOG = muat_log(datalog)
%MUAT_LOG Muat seluruh log percobaan swing-up dan seragamkan bentuknya.
%
%   LOG(i) berisi:
%     nama, kit ('kit2'/'kit3'), t, xm (posisi terukur), phim (phi terukur),
%     u, mode (1 kick, 2 swing-up, 3 balance), dt,
%     visc / kick / trigCart / est (dibaca dari baris #CFG di log),
%     z0 = [xm(1); phim(1); 0; 0] (keadaan awal; pendulum dilepas dari diam).

f = dir(fullfile(datalog, 'fw_*.mat'));
if isempty(f)
    error('muat_log:kosong', 'Tidak ada log fw_*.mat di %s', datalog);
end

LOG = struct('nama', {}, 'kit', {}, 't', {}, 'xm', {}, 'phim', {}, 'u', {}, ...
             'mode', {}, 'dt', {}, 'visc', {}, 'kick', {}, 'trigCart', {}, ...
             'est', {}, 'z0', {}, 'm', {});

for i = 1:numel(f)
    S = load(fullfile(datalog, f(i).name), 'R');
    R = S.R;

    tok = regexp(f(i).name, 'fw_k(\d)_c(\d)v(\d)', 'tokens', 'once');
    if isempty(tok)
        kit = 'kit?'; ic = NaN; iv = NaN;
    else
        kit = ['kit' tok{1}];       % 'k2' -> 'kit2'
        ic  = str2double(tok{2});
        iv  = str2double(tok{3});
    end

    % --- setelan firmware dari baris #CFG pada log -----------------------
    visc = (iv == 1); kick = true; trigCart = (ic == 1); est = 0;
    t = regexp(R.cfg, '#CFG\s+trig=(\d)\s+visc=(\d)\s+kick=(\d)\s+est=(\d)', ...
        'tokens', 'once');
    if ~isempty(t)
        trigCart = str2double(t{1}) ~= 0;
        visc     = str2double(t{2}) ~= 0;
        kick     = str2double(t{3}) ~= 0;
        est      = str2double(t{4});
    end

    LOG(end+1) = struct( ...   %#ok<AGROW>
        'nama', f(i).name, 'kit', kit, ...
        't', R.t(:), 'xm', R.xm(:), 'phim', wrap_pi(R.phim(:)), ...
        'u', R.u(:), 'mode', R.mode(:), 'dt', 1/R.fs, ...
        'visc', visc, 'kick', kick, 'trigCart', trigCart, 'est', est, ...
        'z0', [R.xm(1); wrap_pi(R.phim(1)); 0; 0], 'm', []);
end
end
