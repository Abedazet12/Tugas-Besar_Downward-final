function R = muat_log(berkas)
%MUAT_LOG Muat satu rekaman telemetri firmware dan kenali estimatornya.
%
%   R = MUAT_LOG(berkas) membaca berkas .mat hasil sw_fw_host('save',...) dan
%   mengembalikan struct dengan medan:
%     nama    : nama berkas tanpa .mat
%     folder  : nama folder induk ('data' atau 'mungkin_data_elo')
%     t       : waktu [s], N x 1
%     xm,phim : pengukuran terkuantisasi cart [m] dan phi [rad] (phi = theta-pi)
%     x,phi   : state estimasi yang dikirim firmware (xhat, phihat)
%     xdot,phidot : kecepatan estimasi [m/s, rad/s]
%     u       : duty yang diterapkan [-]
%     mode    : 0 diam, 1 kick, 2 swing-up, 3 balance
%     flags   : bit0 trigger, bit3 tepi trigger
%     dE      : galat energi [J]
%     est     : 0 = beda hingga 5 sampel, 1 = ELO (dikenali dari data)
%     iBal    : indeks sampel pertama fase balance ([] bila tidak ada)
%
%   Pengenalan estimator memakai sifat yang pasti berbeda:
%     estimator beda hingga menyalin posisi terukur ke state estimasi
%     (zh(1) = yx pada estimateFd), sehingga xhat == xm persis sampai galat
%     pembulatan float32; ELO mempropagasi model, sehingga xhat bergeser dari
%     xm sebesar inovasi yang tersisa. Ambang 1e-6 m memisahkan keduanya
%     dengan margin > 1000x pada data yang ada.
%
%   Lihat juga METRIK_BALANCE, REKONSTRUKSI_DUTY, ANALISIS_ESTIMATOR.

S = load(berkas);
if ~isfield(S, 'R')
    error('muat_log:Isi', 'Berkas %s tidak memuat struct R.', berkas);
end
Raw = S.R;

R = struct();
[~, R.nama] = fileparts(berkas);
[~, induk]  = fileparts(fileparts(berkas));
R.folder = induk;
R.t      = double(Raw.t(:));
R.xm     = double(Raw.xm(:));
R.phim   = double(Raw.phim(:));
R.x      = double(Raw.x(:));
R.phi    = double(Raw.phi(:));
R.xdot   = double(Raw.xdot(:));
R.phidot = double(Raw.phidot(:));
R.u      = double(Raw.u(:));
R.mode   = double(Raw.mode(:));
R.flags  = double(Raw.flags(:));
R.dE     = double(Raw.dE(:));

% --- pengenalan estimator dari data -------------------------------------
selisih = max(abs(R.x - R.xm));
if selisih <= 1e-6
    R.est = 0;
    R.est_nama = 'beda hingga';
else
    R.est = 1;
    R.est_nama = 'ELO';
end
R.est_selisih = selisih;

% --- awal fase balance --------------------------------------------------
iBal = find(R.mode == 3, 1, 'first');
R.iBal = iBal;
if isempty(iBal)
    R.iBal = [];
end
end
