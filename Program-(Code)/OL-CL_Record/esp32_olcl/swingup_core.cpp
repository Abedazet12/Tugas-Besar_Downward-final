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

// --- estimator beda hingga (finite difference), riwayat pengukuran -------
// Lima sampel terakhir dipakai untuk turunan simetris orde-4 (galat O(h^4))
// pada sampel k-2; hasilnya dimajukan dua langkah dengan model memakai duty
// yang memang sudah diterapkan, sehingga estimator berada pada waktu k tanpa
// lag fase dan tanpa menambah derau kuantisasi seperti beda hingga 1 langkah.
float  xh5[5];      // riwayat posisi cart, indeks 0 = terbaru
float  ph5[5];      // riwayat phi MENERUS (tidak wrap), 0 = terbaru
int    nh5;         // jumlah sampel terisi (maks 5)
float  phiCont;     // phi menerus untuk diferensiasi
float  phiPrev;     // phi terukur sebelumnya
float  uPrev1, uPrev2;   // duty pada dua langkah terakhir

// --- modulator PDM: DIPINDAH ke esp32_swingup.ino (timer perangkat keras) ---

inline float clampf(float v, float lo, float hi) {
  return v < lo ? lo : (v > hi ? hi : v);
}

inline float wrapPi(float a) {
  if (!isfinite(a)) return 0.0f;
  while (a > PI_F)  a -= TWO_PI;
  while (a <= -PI_F) a += TWO_PI;
  return a;
}

// Gesekan cart dua suku [N]: besar di dekat v = 0 (mendekati Fs) dan turun ke
// Fk saat meluncur, transisi selebar vs2. Rumus IDENTIK dengan gesek_cart() di
// Matlab/bandingkan_plant/plant_maju.m dan plant_deriv.m, supaya model di
// firmware, plant simulasi, dan feedforward memakai satu definisi. Bila
// P.vs2 = 0 rumusnya kembali satu suku Fk*tanh(v/vs) seperti firmware lama.
inline float ffric_cart(float v) {
  const float t = tanhf(v / P.vs);
  if (P.vs2 > 0.0f) {
    const float r = v / P.vs2;
    return (P.Fk + (P.Fs - P.Fk) * expf(-r * r)) * t;
  }
  return P.Fk * t;
}

// Turunan model nominal (sama dengan sw_deriv.m, P.mismatch = 1).
void deriv(const float z[4], float u, float dz[4]) {
  const float c = cosf(z[1]);
  const float s = sinf(z[1]);
  const float Ff = ffric_cart(z[2]);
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

// --- estimator beda hingga -------------------------------------------------
// Dorong satu sampel pengukuran ke riwayat (indeks 0 = terbaru).
void pushHist(float x) {
  for (int i = 4; i > 0; --i) {
    xh5[i]  = xh5[i - 1];
    ph5[i]  = ph5[i - 1];
  }
  xh5[0] = x;
  ph5[0] = phiCont;
  if (nh5 < 5) ++nh5;
}

// Estimasi state pada waktu sekarang dari pengukuran terkuantisasi.
// Turunan simetris orde-4 dihitung pada sampel k-2 (linear phase, tanpa galat
// fase di pita kendali), lalu state dimajukan dua langkah (2 x Ts = 4 ms)
// dengan model memakai duty yang sudah benar-benar diterapkan. Posisi
// dikoreksi langsung ke pengukuran sehingga tidak ada galat tunak.
void estimateFd(float yx, float phiW) {
  if (nh5 >= 5) {
    const float d = 12.0f * P.Ts;
    // v(k-2) = [y(k-4) - 8y(k-3) + 8y(k-1) - y(k)]/(12Ts); indeks 0 = terbaru
    const float vx = (xh5[4] - 8.0f * xh5[3] + 8.0f * xh5[1] - xh5[0]) / d;
    const float vp = (ph5[4] - 8.0f * ph5[3] + 8.0f * ph5[1] - ph5[0]) / d;
    float z[4] = { xh5[2], ph5[2], vx, vp };   // keadaan pada k-2
    predict(z, uPrev2);                        // k-2 -> k-1
    predict(z, uPrev1);                        // k-1 -> k
    zh[0] = yx;
    zh[1] = wrapPi(phiW);
    zh[2] = z[2];
    zh[3] = z[3];
  } else if (nh5 >= 2) {                       // awal run: beda hingga 1 langkah
    zh[0] = yx;
    zh[1] = wrapPi(phiW);
    zh[2] = (xh5[0] - xh5[1]) / P.Ts;
    zh[3] = (ph5[0] - ph5[1]) / P.Ts;
  } else {
    zh[0] = yx;
    zh[1] = wrapPi(phiW);
    zh[2] = 0.0f;
    zh[3] = 0.0f;
  }
  zh[1] = wrapPi(zh[1]);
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
  // estimator beda hingga
  memset(xh5, 0, sizeof(xh5));
  memset(ph5, 0, sizeof(ph5));
  nh5 = 0;
  phiCont = 0.0f;
  phiPrev = 0.0f;
  uPrev1 = 0.0f;
  uPrev2 = 0.0f;
}

float step(float yx, float yth, Tele& t) {
  const float phiMeas = wrapPi(yth - PI_F);

  // (0) estimator. Beda hingga memakai pengukuran langkah ini (tanpa lag);
  // ELO diperbarui di akhir langkah seperti sebelumnya.
  if (needInit) {           // langkah pertama setelah arm: mulai dari pengukuran
    zh[0] = yx;
    zh[1] = phiMeas;
    zh[2] = 0.0f;
    zh[3] = 0.0f;
    phiCont = phiMeas;
    phiPrev = phiMeas;
    needInit = false;
  } else {
    phiCont += wrapPi(phiMeas - phiPrev);   // phi menerus untuk diferensiasi
    phiPrev  = phiMeas;
  }
  pushHist(yx);
  if (C.est == 0) estimateFd(yx, phiMeas);

  // (1) besaran energi dari state estimasi
  const float phi = zh[1];
  const float w   = zh[3];
  const float Ep  = 0.5f * P.Jp * w * w + P.mgl * (cosf(phi) + 1.0f);
  const float dE  = P.Estar - Ep;
  const float tNow = (float)k * P.Ts;

  // (2) mode dan umpan balik
  // clMode 1 (balance saja): tidak ada kick dan tidak ada swing-up. Selama
  // belum masuk jendela |phi| <= phiThr, firmware diam (mode 0, u = 0); setelah
  // trigger, mode 3 = LQR. clMode 0 = perilaku lama (kick, swing-up, balance).
  const bool balOnly = (C.clMode == 1);
  uint8_t mode;
  float ufb;
  const uint32_t nKick = (uint32_t)lroundf(P.Tkick / P.Ts);
  if (C.kick && !balOnly && k < nKick) {
    mode = 1;
    ufb  = P.uKick;
  } else if (!trig) {
    if (balOnly) {
      mode = 0;             // menunggu pendulum ditegakkan manual
      ufb  = 0.0f;
    } else {
      mode = 2;
      ufb  = swingLaw(phi, w, dE, tNow);
    }
  } else {
    mode = 3;
    ufb  = -(P.K[0] * zh[0] + P.K[1] * zh[1] + P.K[2] * zh[2] + P.K[3] * zh[3]);
  }

  // (3) feedforward gesek cart
  float uff;
  if (mode == 1 || mode == 2) {
    // fase kick/swing-up: tetap seperti firmware lama (diketajamkan pada duty)
    uff = P.ffGain * (P.Fk / P.ku) * tanhf(P.ffSharp * ufb);
  } else if (mode == 3) {
    // fase balance: feedforward = gaya gesek model dibagi ku, jadi ikut
    // bentuk dua suku bila P.vs2 > 0 dan kembali satu suku bila P.vs2 = 0.
    uff = P.ffGain * ffric_cart(zh[2]) / P.ku;
  } else {
    // mode 0 (menunggu di clMode 1): motor benar-benar nol. Feedforward tidak
    // dipakai supaya cart tidak didorong ketika pendulum masih di bawah.
    uff = 0.0f;
  }
  if (C.visc && mode != 0) uff += (P.beq / P.ku) * zh[2];

  // (4) saturasi -> duty yang DIMINTA. Realisasi pulsa (PDM) dikerjakan oleh
  // timer di esp32_swingup.ino, bukan di sini, supaya carrier-nya bebas
  // (0,5-8 kHz) dan tidak terikat periode kendali Ts.
  float u = clampf(ufb + uff, -P.uMax, P.uMax);

  // (4b) DIHAPUS pada versi complete: realisasi pulsa PDM dikerjakan timer
  // perangkat keras di esp32_swingup.ino (carrier 0,5-8 kHz, amplitudo
  // terpisah dari UMAX). Nilai u di atas adalah duty yang DIMINTA; rata-rata
  // pulsa modulator sama dengan u, jadi estimator dan model tetap konsisten.

  // (5) syarat handover pada estimasi, dua sampel berurutan
  // clMode 1 (balance saja): syaratnya cukup |phi| <= phiThr. Syarat energi
  // selalu terpenuhi saat pendulum ditegakkan, dan syarat phi*phidot <= 0
  // (gerak menuju tegak) tidak relevan untuk penempatan manual.
  fired = false;
  if (!trig) {
    bool hit;
    if (balOnly) {
      hit = fabsf(wrapPi(phi)) <= P.phiThr;
    } else {
      hit = (fabsf(dE) <= P.dEThr * P.Estar) &&
            (fabsf(wrapPi(phi)) <= P.phiThr) &&
            ((phi * w) <= 0.0f);
    }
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

  // (6) observer ELO: inovasi pada estimasi waktu k, lalu propagasi dan koreksi.
  // Urutan ini sama dengan sw_sim_core.m: innovate terhadap zh (estimasi pada
  // waktu k), majukan satu periode dengan u yang baru diterapkan, baru
  // tambahkan L*inovasi pada hasil propagasi. Tidak dipakai pada mode beda
  // hingga (C.est = 0), yang sudah memakai pengukuran langkah ini.
  if (C.est != 0) {
    const float innov[2] = { yx - zh[0], wrapPi(phiMeas - zh[1]) };
    predict(zh, u);
    for (int i = 0; i < 4; ++i)
      zh[i] += P.L[i][0] * innov[0] + P.L[i][1] * innov[1];
    zh[1] = wrapPi(zh[1]);
  }

  // (6b) simpan duty untuk prediksi dua langkah estimator beda hingga
  uPrev2 = uPrev1;
  uPrev1 = u;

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
