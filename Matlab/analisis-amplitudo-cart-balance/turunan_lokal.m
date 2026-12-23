function [x0, x1, x2] = turunan_lokal(x, W, Ts)
%TURUNAN_LOKAL Nilai, turunan pertama, dan turunan kedua deret waktu.
%
%   [x0, x1, x2] = TURUNAN_LOKAL(x, W, Ts)
%
%   x   : deret waktu N x 1 (boleh berisi kuantisasi encoder)
%   W   : panjang jendela dalam sampel (ganjil, >= 5)
%   Ts  : periode sampel [s] (asumsi seragam)
%
%   Keluaran (semua N x 1):
%     x0 : nilai terhaluskan pada pusat jendela
%     x1 : turunan pertama [satuan x / s]
%     x2 : turunan kedua  [satuan x / s^2]
%
%   Metode: regresi polinomial orde 2 pada jendela bergeser (setara
%   Savitzky-Golay orde 2), dievaluasi di pusat jendela sehingga fasenya nol.
%   Bobotnya dihitung sekali dengan pinv lalu diterapkan sebagai konvolusi,
%   jadi tidak perlu Signal Processing Toolbox. Di tepi deret dipakai
%   pengulangan nilai tepi (pad), sama seperti perilaku 'replicate'.
%
%   Dipakai karena telemetri hanya 100 Hz dan terkuantisasi 41,7 um (cart)
%   serta 1,57 mrad (sudut): turunan beda hingga 1 langkah akan didominasi
%   derau kuantisasi, sedangkan regresi jendela memisahkan pita < 5 Hz
%   (gerak lambat limit cycle) dari derau.
%
%   Penurunan galat yang dipakai di laporan: dengan W = 9 dan Ts = 10 ms,
%   turunan kedua punya penguatan derau sekitar 6,2/Ts^2, sehingga simpangan
%   baku x2 dari kuantisasi 41,7 um sekitar 0,30 m/s^2.

if mod(W, 2) == 0
    error('turunan_lokal:JendelaGenap', 'W harus ganjil; didapat %d.', W);
end
if W < 5
    error('turunan_lokal:JendelaKecil', 'W minimal 5; didapat %d.', W);
end
x = double(x(:));
N = numel(x);
h = (W - 1) / 2;

% Vandermonde untuk polinomial orde 2 pada waktu ternormalisasi
tn = (-h:h)' * Ts;                 % W x 1
V  = [ones(W,1), tn, 0.5*tn.^2];   % x(t) = c0 + c1 t + 0.5 c2 t^2
B  = pinv(V);                      % 3 x W: baris = [c0 c1 c2]

% Koefisien konvolusi; flip karena conv membalik urutan
b0 = flipud(B(1,:)').';
b1 = flipud(B(2,:)').';
b2 = flipud(B(3,:)').';

xp  = [repmat(x(1), h, 1); x; repmat(x(end), h, 1)];
x0  = conv(xp, b0, 'same');
x1  = conv(xp, b1, 'same');
x2  = conv(xp, b2, 'same');
x0  = x0(h+1:h+N);
x1  = x1(h+1:h+N);
x2  = x2(h+1:h+N);
end
