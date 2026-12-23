function P = plant_u0(P, u0)
%PLANT_U0 Plant dengan duty breakaway diatur, ku tidak diubah.
%
%   P = PLANT_U0(P, u0) menyalin struct parameter plant (lihat
%   Matlab/bandingkan_plant/plant_maju.m) dan menyetel gaya gesek statik
%   sehingga duty breakaway menjadi u0:
%
%       Fs_baru = u0 * ku        (ku tidak diubah)
%
%   Fk, beq, dan parameter lain TIDAK diubah.
%
%   Fungsi ini hanya dipakai untuk uji sensitivitas di
%   Matlab/alternatif-solusi-amplitudo-cart/. Matlab/parameter_plant.m TIDAK
%   diubah; nilai nominalnya tetap Fs = 3,967 N sehingga u0 = 0,699.
%
%   Batas fisis: Fk <= Fs harus tetap berlaku, jadi u0 >= Fk/ku = 0,394.
%   Di bawah itu plant menjadi tak-fisis (gesek kinetik lebih besar daripada
%   gesek statik) dan fungsi ini menolak.

if ~isfield(P, 'ku') || ~(P.ku > 0)
    error('plant_u0:Ku', 'P.ku harus positif.');
end
P.Fs = u0 * P.ku;
if P.Fs < P.Fk - 1e-12
    error('plant_u0:TakFisis', ...
        'Fs = %.4f N < Fk = %.4f N. u0 minimal Fk/ku = %.4f duty.', ...
        P.Fs, P.Fk, P.Fk / P.ku);
end
end
