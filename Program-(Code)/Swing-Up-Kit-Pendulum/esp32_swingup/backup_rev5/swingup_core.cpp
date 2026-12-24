/*
  swingup_core.cpp — implementasi inti kendali. Lihat swingup_core.h.
*/
#include "swingup_core.h"
#include <math.h>
#include <string.h>

namespace sw {
namespace {

constexpr float PI_F  = 3.14159265358979f;
constexpr float TWO_PI = 6.28318530717959f;

Params P;
Cfg    C;

float  xr, vr;      // state model acuan cart
float  integ;       // integral galat energi [J.s]
float  zh[4];       // state estimasi [x; phi; xdot; phidot]
bool   trig;        // sudah handover
int    cnt;         // hitungan sampel syarat terpenuhi berurutan
uint32_t k;         // indeks sampel sejak reset
bool   needInit;    // observer belum diinisialisasi dari pengukuran
bool   fired;       // trigger terjadi pada langkah terakhir

inline float clampf(float v, float lo, float hi) {
  return v < lo ? lo : (v > hi ? hi : v);
}

inline float wrapPi(float a) {
  if (!isfinite(a)) return 0.0f;
  while (a > PI_F)  a -= TWO_PI;
  while (a <= -PI_F) a += TWO_PI;
  return a;
}

// Turunan model nominal (sama dengan sw_deriv.m, P.mismatch = 1).
void deriv(const float z[4], float u, float dz[4]) {
  const float c = cosf(z[1]);
  const float s = sinf(z[1]);
  const float Ff = P.Fk * tanhf(z[2] / P.vs);
  const float Fp = P.Tk * tanhf(z[3] / P.ws);
  const float D12 = -P.ml * c;

  const float h1 = P.ku * u - P.beq * z[2] - Ff - P.ml * s * z[3] * z[3];
  const float h2 = -P.Bth * z[3] - Fp + P.mgl * s;
  const float det = P.Mp * P.Jp - D12 * D12;

  dz[0] = z[2];
  dz[1] = z[3];
  dz[2] = (h1 * P.Jp - D12 * h2) / det;
  dz[3] = (P.Mp * h2 - h1 * D12) / det;
}

// Satu periode Ts dengan RK4 dan nsub sub-langkah, input ditahan (ZOH).
void predict(float z[4], float u) {
  const float h = P.Ts / (float)P.nsub;
  for (int i = 0; i < P.nsub; ++i) {
    float k1[4], k2[4], k3[4], k4[4], t[4];
    deriv(z, u, k1);
    for (int j = 0; j < 4; ++j) t[j] = z[j] + 0.5f * h * k1[j];
    deriv(t, u, k2);
    for (int j = 0; j < 4; ++j) t[j] = z[j] + 0.5f * h * k2[j];
    deriv(t, u, k3);
    for (int j = 0; j < 4; ++j) t[j] = z[j] + h * k3[j];
    deriv(t, u, k4);
    for (int j = 0; j < 4; ++j)
      z[j] += (h / 6.0f) * (k1[j] + 2.0f * k2[j] + 2.0f * k3[j] + k4[j]);
  }
}

// Hukum swing-up: model acuan cart berbatas + pelacak posisi.
// Sama dengan sw_hukum_swingup.m (urutan pembaruan xr/vr dan pemakaian
// nilai baru di pelacak dipertahankan).
float swingLaw(float phi, float w, float dE, float tNow) {
  const float cphi  = cosf(phi);
  const float mlc   = P.ml * cphi;
  const float B3loc = P.Jp * P.ku / (P.Mp * P.Jp - mlc * mlc);

  // (1) pompa energi sebagai percepatan cart, dibatasi aPump
  float aPump = (P.ke * dE + P.ki * integ) * (w * cphi);
  aPump = clampf(aPump, -P.aPump, P.aPump);

  // (2) pemudaran otoritas pompa menjelang xRefMax
  const float wStart = clampf(tNow / P.Tramp, 0.0f, 1.0f);
  const float wb = clampf((P.xRefMax - fabsf(xr)) / (P.xRefMax * (1.0f - P.barRef)),
                          0.0f, 1.0f);
  aPump *= wStart * wb;

  // (3) dinamika model acuan (osilator teredam) dan batas keras |xr|
  const float aEff  = aPump - P.wRef * P.wRef * xr - 2.0f * P.zRef * P.wRef * vr;
  float vrNew = vr + P.Ts * aEff;
  float xrNew = xr + P.Ts * vrNew;
  if (fabsf(xrNew) > P.xRefMax) {
    xrNew = clampf(xrNew, -P.xRefMax, P.xRefMax);
    vrNew = 0.0f;
  }
  xr = xrNew;
  vr = vrNew;

  // (4) pelacak posisi: feedforward percepatan acuan + PD
  float u = aEff / B3loc + P.kp * (xrNew - zh[0]) + P.kd * (vrNew - zh[2]);
  return clampf(u, -P.uSwMax, P.uSwMax);
}

}  // namespace

// -------------------------------------------------------------------------
void init(const Params& p, const Cfg& c) {
  P = p;
  C = c;
  reset();
}

void setCfg(const Cfg& c) { C = c; }
Cfg  getCfg()             { return C; }
bool isTriggered()        { return trig; }

void reset() {
  xr = 0.0f;
  vr = 0.0f;
  integ = 0.0f;
  memset(zh, 0, sizeof(zh));
  trig = false;
  cnt  = 0;
  k    = 0;
  needInit = true;
  fired = false;
}

float step(float yx, float yth, Tele& t) {
  const float phiMeas = wrapPi(yth - PI_F);

  if (needInit) {           // langkah pertama setelah arm: mulai dari pengukuran
    zh[0] = yx;
    zh[1] = phiMeas;
    zh[2] = 0.0f;
    zh[3] = 0.0f;
    needInit = false;
  }

  // (1) besaran energi dari state estimasi
  const float phi = zh[1];
  const float w   = zh[3];
  const float Ep  = 0.5f * P.Jp * w * w + P.mgl * (cosf(phi) + 1.0f);
  const float dE  = P.Estar - Ep;
  const float tNow = (float)k * P.Ts;

  // (2) mode dan umpan balik
  uint8_t mode;
  float ufb;
  const uint32_t nKick = (uint32_t)lroundf(P.Tkick / P.Ts);
  if (C.kick && k < nKick) {
    mode = 1;
    ufb  = P.uKick;
  } else if (!trig) {
    mode = 2;
    ufb  = swingLaw(phi, w, dE, tNow);
  } else {
    mode = 3;
    ufb  = -(P.K[0] * zh[0] + P.K[1] * zh[1] + P.K[2] * zh[2] + P.K[3] * zh[3]);
  }

  // (3) feedforward gesek cart
  float uff;
  if (mode == 1 || mode == 2) {
    uff = P.ffGain * (P.Fk / P.ku) * tanhf(P.ffSharp * ufb);
  } else {
    uff = P.ffGain * (P.Fk / P.ku) * tanhf(zh[2] / P.vs);
  }
  if (C.visc) uff += (P.beq / P.ku) * zh[2];

  // (4) saturasi
  const float u = clampf(ufb + uff, -P.uMax, P.uMax);

  // (5) syarat handover pada estimasi, dua sampel berurutan
  fired = false;
  if (!trig) {
    bool hit = (fabsf(dE) <= P.dEThr * P.Estar) &&
               (fabsf(wrapPi(phi)) <= P.phiThr) &&
               ((phi * w) <= 0.0f);
    if (C.trigCart) {
      hit = hit && (fabsf(zh[0]) <= P.cartBoxX) && (fabsf(zh[2]) <= P.cartBoxV);
    }
    cnt = hit ? (cnt + 1) : 0;
    if (cnt >= 2) {
      trig  = true;
      fired = true;
      integ = 0.0f;
    }
  }

  // (6) observer: inovasi pada estimasi waktu k, lalu propagasi dan koreksi.
  // Urutan ini sama dengan sw_sim_core.m: innovate terhadap zh (estimasi pada
  // waktu k), majukan satu periode dengan u yang baru diterapkan, baru
  // tambahkan L*inovasi pada hasil propagasi.
  const float innov[2] = { yx - zh[0], wrapPi(phiMeas - zh[1]) };
  predict(zh, u);
  for (int i = 0; i < 4; ++i)
    zh[i] += P.L[i][0] * innov[0] + P.L[i][1] * innov[1];
  zh[1] = wrapPi(zh[1]);

  // (7) integral galat energi untuk langkah berikutnya
  if (mode == 2) {
    integ += P.Ts * dE;
    integ = clampf(integ, -P.IintMax, P.IintMax);
  }

  t.x      = zh[0];
  t.phi    = zh[1];
  t.xdot   = zh[2];
  t.phidot = zh[3];
  t.u      = u;
  t.Ep     = Ep;
  t.dE     = dE;
  t.mode   = mode;
  t.flags  = (uint8_t)((trig ? 0x01 : 0) | (fired ? 0x08 : 0));

  ++k;
  return u;
}

}  // namespace sw
