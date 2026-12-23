function D = rekonstruksi_duty(R, A)
%REKONSTRUKSI_DUTY Susun ulang duty fase balance dari state estimasi terekam.
%
%   D = REKONSTRUKSI_DUTY(R, A)
%
%   R : keluaran MUAT_LOG;  A : keluaran PARAMETER_ANALISIS
%
%   Hukum yang disusun ulang (swingup_core.cpp mode 3, baris 234-247):
%     u_fb = -(K(1)*x + K(2)*phi + K(3)*xdot + K(4)*phidot)
%     u_ff = ffGain*(Fk/ku)*tanh(xdot/vs)          [+ (beq/ku)*xdot bila VISC 1]
%     u    = sat(u_fb + u_ff, +-uMax)
%
%   Keluaran D:
%     visc        : 0/1 pilihan yang paling cocok dengan data (residu terkecil)
%     ufb, uff, u : komponen dan jumlah, N x 1
%     resid       : galat maksimum |u_susun - u_rekam| [-]
%     terverifikasi : true bila resid <= 1e-4 (batas pembulatan float32)
%     dead_frac   : bagian waktu |u| < u0
%     dead_fb     : bagian waktu |u_fb| < u0 (umpan balik sendiri di daerah mati)
%     defisit     : u0 - Fk/ku (kekurangan feedforward terhadap breakaway) [-]
%     Fdefisit    : (Fs - Fk) [N]
%
%   Catatan penting: pada rekaman ELO (EST 1) telemetri menyimpan state
%   SESUDAH langkah observer (swingup_core.cpp baris 271-277 menimpa zh
%   sebelum telemetri diisi), sedangkan u dihitung dari state SEBELUM langkah
%   itu. Karena itu penyusunan ulang pada rekaman ELO tidak akan cocok;
%   fungsi ini melaporkan residunya, bukan menganggapnya kesalahan.

D = struct('visc', NaN, 'ufb', [], 'uff', [], 'u', [], 'resid', NaN, ...
           'terverifikasi', false, 'dead_frac', NaN, 'dead_fb', NaN, ...
           'defisit', A.u0 - A.uKin, 'Fdefisit', A.P.Fs - A.P.Fk);

if isempty(R.iBal), return; end
i1 = numel(R.t);
sl = R.iBal:i1;

z  = [R.x(sl), R.phi(sl), R.xdot(sl), R.phidot(sl)];
ut = R.u(sl);

ufb = -z * A.K(:);

ff0 = A.ffGain * (A.P.Fk / A.P.ku) * tanh(z(:,3) / A.P.vs);
ff1 = ff0 + (A.P.beq / A.P.ku) * z(:,3);

u0r = min(max(ufb + ff0, -A.uMax), A.uMax);
u1r = min(max(ufb + ff1, -A.uMax), A.uMax);
r0 = max(abs(u0r - ut));
r1 = max(abs(u1r - ut));

if r1 < r0
    D.visc = 1; D.uff = ff1; D.u = u1r; D.resid = r1;
else
    D.visc = 0; D.uff = ff0; D.u = u0r; D.resid = r0;
end
D.ufb = ufb;
D.terverifikasi = D.resid <= 1e-4;
D.dead_frac = mean(abs(D.u) < A.u0);
D.dead_fb   = mean(abs(ufb) < A.u0);
end
