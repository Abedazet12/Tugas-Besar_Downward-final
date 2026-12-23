function e = sw_elo_varian(nama)
%SW_ELO_VARIAN Ambil parameter observer ELO satu varian berdasarkan namanya.
%
%   e = SW_ELO_VARIAN(NAMA) mengembalikan struct parameter varian NAMA:
%     'baku'  -> sw_elo_baku.m   (bawaan dokumen dan firmware)
%     'cepat' -> sw_elo_cepat.m  (galat estimasi paling cepat redam)
%     'halus' -> sw_elo_halus.m  (derau estimasi paling kecil)
%
%   Setiap varian punya berkasnya sendiri di Matlab/swingup/, berpasangan
%   dengan satu berkas header di firmware:
%     Program-(Code)/Swing-Up-Kit-Pendulum/esp32_swingup/elo_<nama>.h
%   Gain L dihitung sw_elo_design dari parameter ini; kecocokan dengan angka
%   di firmware diperiksa sw_cek_elo_fw.m.
%
%   Daftar semua varian untuk pemilihan:
%     cfg.eloSet = [sw_elo_baku(), sw_elo_cepat(), sw_elo_halus()];

switch lower(nama)
    case 'baku'
        e = sw_elo_baku();
    case 'cepat'
        e = sw_elo_cepat();
    case 'halus'
        e = sw_elo_halus();
    otherwise
        error('sw_elo_varian: varian ELO "%s" tidak dikenal (baku|cepat|halus)', nama);
end
end
