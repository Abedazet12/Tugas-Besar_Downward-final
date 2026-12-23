function st = state_awal_2kit()
%STATE_AWAL_2KIT State internal kontroler pada awal satu run.
%
%   st = STATE_AWAL_2KIT()
%
%   Susunan medan sama dengan simulasi_swingup.m / sim_kaskade.m
%   (firmware: swingup_core.h). Disimpan sebagai fungsi agar semua skrip di
%   folder ini memakai susunan yang sama.

st = struct('xr',0, 'vr',0, 'integ',0, 'zh',[0;0;0;0], 'trig',false, ...
            'cnt',0, 'k',0, 'needInit',true, 'fired',false, ...
            'xh5',zeros(5,1), 'ph5',zeros(5,1), 'nh5',0, ...
            'phiCont',0, 'phiPrev',0, 'uPrev1',0, 'uPrev2',0);
end
