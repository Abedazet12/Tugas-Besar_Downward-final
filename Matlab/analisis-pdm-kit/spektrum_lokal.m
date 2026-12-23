function [f, amp, fdom, adom] = spektrum_lokal(x, fs, pita)
%SPEKTRUM_LOKAL Spektrum amplitudo satu sisi tanpa toolbox tambahan.
%
%   [f, amp, fdom, adom] = SPEKTRUM_LOKAL(x, fs, pita)
%
%   x   : deret waktu N x 1 (mis. posisi cart terukur [m])
%   fs  : laju sampel [Hz]
%   pita: [fmin fmax] daerah pencarian puncak [Hz]
%
%   Keluaran: f dan amp (spektrum satu sisi, satuan x), fdom dan adom
%   (frekuensi dan amplitudo puncak di dalam pita). Bila pita tidak memuat
%   satu pun bin, fdom = adom = NaN.
%
%   Metode: rata-rata dibuang, jendela Hann, FFT, skala 2/sum(w) supaya
%   amplitudo puncak sinusoid A memberi amp = A (bukan A/2). Resolusi
%   frekuensi = fs/N; untuk jendela 5 s pada 100 Hz berarti 0,2 Hz.
%
%   Catatan: puncak spektrum adalah amplitudo sinusoid ekuivalen, jadi
%   p2p fisis gelombang itu kira-kira 2*adom. Ini dipakai sebagai pemeriksa
%   silang terhadap p2p langsung dari data.
%
%   Lihat juga METRIK_PDM, JALANKAN_ANALISIS_PDM.

x = double(x(:)) - mean(x(:));
N = numel(x);
f = []; amp = []; fdom = NaN; adom = NaN;
if N < 32
    return;
end

w = 0.5 - 0.5*cos(2*pi*(0:N-1)'/(N-1));   % Hann
X = fft(x .* w);
n2 = floor(N/2);
f   = (0:n2)' * fs / N;
amp = 2*abs(X(1:n2+1)) / sum(w);

sel = (f >= pita(1)) & (f <= pita(2));
if any(sel)
    [adom, k] = max(amp(sel));
    fs_ = f(sel);
    fdom = fs_(k);
end
end
