// CORE_EST3 Uji kesetaraan inti kendali firmware (swingup_core.cpp) dengan
// cermin MATLAB untuk estimator EST 3 (ELO dengan duty terealisasi).
//
// Program ini menjalankan loop balance tertutup dengan plant nominal di dalam
// program (tanpa Arduino: swingup_core.cpp memang bebas dependensi Arduino),
// lalu menuliskan (yx, yth, uReal, u, xdot, phidot) tiap langkah ke CSV.
// core_est3_replay.m memutar ulang y/u yang sama melalui cermin_firmware.m;
// bila urutan langkah di C++ dan MATLAB sama, hasilnya identik sampai galat
// pembulatan float.
//
// Bangun (dari akar proyek):
//   g++ -O2 -std=c++14 -I "Program-(Code)/OL-CL_Record-rev-timer/esp32_olcl_timer" ^
//       "Matlab/verifikasi/core_est3.cpp" ^
//       "Program-(Code)/OL-CL_Record-rev-timer/esp32_olcl_timer/swingup_core.cpp" ^
//       -o "Matlab/verifikasi/core_est3.exe"
// Jalankan:
//   "Matlab/verifikasi/core_est3.exe" "Matlab/verifikasi/hasil/core_trace.csv"
#include <cstdio>
#include <cmath>
#include <cstring>
#include "swingup_core.h"

static const double PI = 3.141592653589793;

struct Pl { double Mp, m, l, Jp, ml, Delta, ku, beq, Fk, vs, Bth, Tk, ws, mgl, g; };

// Turunan plant (sama dengan Matlab/bersama/plant_deriv.m, satu suku gesek).
static void deriv(const double z[4], double u, const Pl& P, double dz[4]) {
  double c = cos(z[1]), s = sin(z[1]);
  double Ff = P.Fk * tanh(z[2] / P.vs);
  double Fp = P.Tk * tanh(z[3] / P.ws);
  double D12 = -P.ml * c;
  double h1 = P.ku * u - P.beq * z[2] - Ff - P.ml * s * z[3] * z[3];
  double h2 = -P.Bth * z[3] - Fp + P.mgl * s;
  double det = P.Mp * P.Jp - D12 * D12;
  dz[0] = z[2]; dz[1] = z[3];
  dz[2] = (h1 * P.Jp - D12 * h2) / det;
  dz[3] = (P.Mp * h2 - h1 * D12) / det;
}

static void rk4(double z[4], double u, const Pl& P, double Ts, int nsub) {
  double h = Ts / nsub;
  for (int i = 0; i < nsub; ++i) {
    double k1[4], k2[4], k3[4], k4[4], t[4];
    deriv(z, u, P, k1);
    for (int j = 0; j < 4; ++j) t[j] = z[j] + 0.5 * h * k1[j];
    deriv(t, u, P, k2);
    for (int j = 0; j < 4; ++j) t[j] = z[j] + 0.5 * h * k2[j];
    deriv(t, u, P, k3);
    for (int j = 0; j < 4; ++j) t[j] = z[j] + h * k3[j];
    deriv(t, u, P, k4);
    for (int j = 0; j < 4; ++j)
      z[j] += (h / 6.0) * (k1[j] + 2 * k2[j] + 2 * k3[j] + k4[j]);
  }
}

int main(int argc, char** argv) {
  const char* out = (argc > 1) ? argv[1] : "core_trace.csv";
  Pl P;
  P.Mp = 0.495; P.m = 0.175; P.l = 0.160; P.Jp = 5.844e-3;
  P.ml = P.m * P.l; P.Delta = P.Mp * P.Jp - P.ml * P.ml;
  P.ku = 5.6726; P.beq = 0.970; P.Fk = 2.235; P.vs = 0.020;
  P.Bth = 1.938e-4; P.Tk = 1.516689e-3; P.ws = 0.020; P.g = 9.81;
  P.mgl = P.m * P.g * P.l;

  sw::Params p;
  memset(&p, 0, sizeof(p));
  p.Mp = 0.495f; p.m = 0.175f; p.l = 0.160f; p.Jp = 5.844e-3f;
  p.ml = 0.028f; p.Delta = 2.10878e-3f;
  p.ku = 5.6726f; p.beq = 0.970f; p.Fk = 2.235f; p.Fs = 3.967f;
  p.vs = 0.020f; p.Bth = 1.938e-4f; p.Tk = 1.516689e-3f; p.ws = 0.020f;
  p.g = 9.81f; p.mgl = p.m * p.g * p.l; p.Estar = 2.0f * p.mgl;
  p.B3 = p.Jp * p.ku / p.Delta;
  p.ke = 8.0f; p.ki = 0.050f; p.aPump = 4.5f;
  p.wRef = 2.5f; p.zRef = 0.70f; p.xRefMax = 0.080f; p.barRef = 0.75f;
  p.kp = 130.0f; p.kd = 4.03f; p.uSwMax = 1.0f;
  p.ffGain = 1.0f; p.ffSharp = 20.0f;
  p.Tramp = 0.400f; p.Tkick = 0.030f; p.uKick = 0.35f; p.IintMax = 2.0f;
  p.dEThr = 0.010f; p.phiThr = 0.5235987756f;
  p.cartBoxX = 0.030f; p.cartBoxV = 0.150f;
  p.uMax = 1.0f; p.xLim = 0.100f; p.phiFall = 1.20f;
  p.Ts = 0.002f; p.nsub = 2;
  p.K[0] = -8.3333333333f; p.K[1] = 13.5842886405f;
  p.K[2] = -5.2359616203f; p.K[3] = 1.8312769643f;
  const float L[4][2] = {{0.776866f, -0.000006f}, {-0.008721f, 0.337057f},
                         {246.288861f, 0.001965f}, {-9.341931f, 34.161108f}};
  for (int i = 0; i < 4; ++i) for (int j = 0; j < 2; ++j) p.L[i][j] = L[i][j];

  // bail-out: parameter dan model linear diskret untuk prediksi
  p.dEThr = 0.010f;
  p.xBail = 0.120f; p.phiBail = 1.05f; p.phiReArm = 1.60f; p.wCatch = 0.0f; p.bailN = 150;
  {
    static const float Ad[4][4] = {
      {1.0000000000f,  0.0000072812f,  0.0019946334f, -0.0000000003f},
      {0.0000000000f,  1.0001288892f, -0.0000257126f,  0.0019999950f},
      {0.0000000000f,  0.0072747094f,  0.9946381697f,  0.0000021550f},
      {0.0000000000f,  0.1288587599f, -0.0256897767f,  1.0000379755f}};
    static const float Bd[4] = {0.0000313843f, 0.0001503686f,
                                0.0313562343f, 0.1502349329f};
    for (int i = 0; i < 4; ++i) {
      p.Bd[i] = Bd[i];
      for (int j = 0; j < 4; ++j) p.Ad[i][j] = Ad[i][j];
    }
  }

  sw::Cfg c; memset(&c, 0, sizeof(c));
  c.trigCart = true; c.visc = true; c.kick = true; c.bailOn = true;
  c.est = 3; c.pdmMode = 0; c.pdmSub = 0; c.clMode = 0;

  sw::init(p, c);

  const double Ts = 0.002, xpc = 4.16666662e-05, thpc = 0.00157079636;
  double z[4] = {0.0, -PI, 0.0, 0.0};
  FILE* f = fopen(out, "w");
  if (!f) { printf("tidak bisa menulis %s\n", out); return 1; }
  fprintf(f, "i,yx,yth,uReal,u,xdot,phidot,x,phi,mode,flags\n");
  double uPrev = 0.0;
  double tTrig = -1.0;
  const int NT = 15000;                 // 30 s
  const double Fdist = 12.0;            // gangguan 12 N selama 80 ms
  for (int i = 0; i < NT; ++i) {
    double t = i * Ts;
    double yx  = std::floor(z[0] / xpc + 0.5) * xpc;
    double phq = std::floor((z[1]) / thpc + 0.5) * thpc;
    if (phq >  PI) phq -= 2 * PI;
    if (phq <= -PI) phq += 2 * PI;
    double yth = phq + PI;
    sw::Tele tel;
    float u = sw::step((float)yx, (float)yth, tel, (float)uPrev);
    fprintf(f, "%d,%.10g,%.10g,%.10g,%.10g,%.10g,%.10g,%.10g,%.10g,%d,%d\n",
            i, yx, yth, uPrev, (double)u, (double)tel.xdot, (double)tel.phidot,
            z[0], z[1], (int)tel.mode, (int)tel.flags);
    if ((tel.flags & 0x01) && tTrig < 0) tTrig = t;
    uPrev = (double)u;
    double ud = (double)u;
    if (tTrig > 0 && t >= tTrig + 1.0 && t < tTrig + 1.0 + 0.080)
      ud = (double)u + Fdist / P.ku;    // gangguan gaya pada cart
    rk4(z, ud, P, Ts, 2);
  }
  fclose(f);
  printf("core_est3: %d langkah (bail + gangguan %.0f N) -> %s\n", NT, Fdist, out);
  return 0;
}
