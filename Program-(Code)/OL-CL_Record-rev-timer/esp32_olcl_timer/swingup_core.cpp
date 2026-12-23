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
bool   mustFall;    // setelah bail: wajib |phi| > phiReArm sebelum handover
bool   bailed;      // bail pernah terjadi sejak reset (untuk telemetri)
bool   recover;     // sedang pulih dari bail: handover hanya bila |phidot| kecil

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

// --- modulator PDM (tambahan, lihat fungsi modulator di step) -------------
float  pdmAcc;      // akumulator galat sigma-delta, |pdmAcc| < 1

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

// Prediksi LQR linear diskret: apakah |x| (atau |phi|) akan melewati batas
// bail sebelum cart berbalik? Model 4 keadaan, horizon P.bailN (~300 ms),
// hanya penjumlahan dan perkalian -> murah dijalankan tiap tick.
bool bailPredict(float& mxOut) {
  // Feedforward gesek ikut diperhitungkan (dianggap tetap sepanjang horizon,
  // jadi hanya satu tanh per tick). Tanpa ini prediksi memakai duty +-1 penuh
  // padahal duty yang benar-benar diterapkan dikurangi feedforward: pada
  // xdot = 0,35 m/s selisihnya 1,0 vs -0,67 duty, dan bail-out jadi terlalu
  // sering (data kit 12-12: bail di x = 0,001 m padahal cart masih sanggup).
  const float uff0 = P.ffGain * (P.Fk / P.ku) * tanhf(zh[2] / P.vs) +
                     (C.visc ? (P.beq / P.ku) * zh[2] : 0.0f);
  float z[4] = { zh[0], zh[1], zh[2], zh[3] };
  mxOut = 0.0f;
  for (int i = 0; i < P.bailN; ++i) {
    float u = -(P.K[0] * z[0] + P.K[1] * z[1] + P.K[2] * z[2] + P.K[3] * z[3]) + uff0;
    u = clampf(u, -P.uMax, P.uMax);
    // Feedforward tadi ada untuk membatalkan gesek nyata; model linear di sini
    // tidak memuat gesek, jadi duty untuk model = duty terpakai - uff0. Tanpa
    // koreksi ini prediksi memperhitungkan gaya gesek dua kali (prediksi terlalu
    // jauh): pada xdot 0,35 m/s, prediksi linear 0,15 m vs plant nyata 0,10 m.
    u -= uff0;
    const float n0 = P.Ad[0][0]*z[0] + P.Ad[0][1]*z[1] + P.Ad[0][2]*z[2] + P.Ad[0][3]*z[3] + P.Bd[0]*u;
    const float n1 = P.Ad[1][0]*z[0] + P.Ad[1][1]*z[1] + P.Ad[1][2]*z[2] + P.Ad[1][3]*z[3] + P.Bd[1]*u;
    const float n2 = P.Ad[2][0]*z[0] + P.Ad[2][1]*z[1] + P.Ad[2][2]*z[2] + P.Ad[2][3]*z[3] + P.Bd[2]*u;
    const float n3 = P.Ad[3][0]*z[0] + P.Ad[3][1]*z[1] + P.Ad[3][2]*z[2] + P.Ad[3][3]*z[3] + P.Bd[3]*u;
    z[0] = n0; z[1] = n1; z[2] = n2; z[3] = n3;
    const float ax = fabsf(z[0]);
    if (ax > mxOut) mxOut = ax;
    if (ax > P.xBail || fabsf(z[1]) > P.phiBail) return true;
  }
  return false;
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

// Satu langkah modulator sigma-delta orde-1. Rumus ini yang dipakai versi PDM
// (di dalam step); sekarang diekspos supaya pemanggil dapat menjalankan
// beberapa pulsa per periode (carrier > 500 Hz) tanpa ISR.
float modStep(float uCmd, float amp) {
  if (!(amp > 1e-6f)) amp = 1.0f;
  pdmAcc += uCmd / amp;
  if (pdmAcc >= 0.0f) { pdmAcc -= 1.0f; return  amp; }
  pdmAcc += 1.0f;
  return -amp;
}

void modReset() { pdmAcc = 0.0f; }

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
  mustFall = false;
  bailed   = false;
  recover  = false;
  // estimator beda hingga
  memset(xh5, 0, sizeof(xh5));
  memset(ph5, 0, sizeof(ph5));
  nh5 = 0;
  phiCont = 0.0f;
  phiPrev = 0.0f;
  uPrev1 = 0.0f;
  uPrev2 = 0.0f;
  pdmAcc = 0.0f;
}

float step(float yx, float yth, Tele& t) { return step(yx, yth, t, 0.0f); }

float step(float yx, float yth, Tele& t, float uReal) {
  const float phiMeas = wrapPi(yth - PI_F);

  // (0) estimator. Beda hingga memakai pengukuran langkah ini (tanpa lag);
  // ELO (1) diperbarui di akhir langkah seperti sebelumnya; ELO duty-nyata (3)
  // memajukan model dengan duty yang benar-benar diterapkan lalu mengoreksi
  // dengan pengukuran langkah ini, sehingga state yang dipakai kendali adalah
  // estimasi pada waktu k (bukan prediksi dari k-1).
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
  if (C.est == 0) {
    estimateFd(yx, phiMeas);
  } else if (C.est == 3) {
    // Propagasi k-1 -> k dengan duty terealisasi periode sebelumnya, baru koreksi.
    predict(zh, uReal);
    const float innov[2] = { yx - zh[0], wrapPi(phiMeas - zh[1]) };
    for (int i = 0; i < 4; ++i)
      zh[i] += P.L[i][0] * innov[0] + P.L[i][1] * innov[1];
    zh[1] = wrapPi(zh[1]);
  }

  // (1) besaran energi dari state estimasi
  const float phi = zh[1];
  const float w   = zh[3];
  const float Ep  = 0.5f * P.Jp * w * w + P.mgl * (cosf(phi) + 1.0f);
  const float dE  = P.Estar - Ep;
  const float tNow = (float)k * P.Ts;

  // (1b) bail-out: bila LQR diperkirakan tidak bisa menahan cart sebelum rel
  // (atau pendulum sudah tak mungkin ditangkap), lepaskan pendulum: keluar
  // dari mode balance, kembalikan model acuan swing-up ke nol, dan wajibkan
  // pendulum jatuh dulu sebelum handover berikutnya. Dengan begitu kerusakan
  // yang dihindari adalah menabrak rel, bukan kehilangan pendulum.
  bool bailNow = false;
  if (trig && C.bailOn && C.clMode == 0) {
    float mxPred = 0.0f;
    bool bad = bailPredict(mxPred);
    if (fabsf(zh[1]) > P.phiBail || fabsf(zh[0]) > P.xBail * 1.25f) bad = true;
    if (bad) {
      trig = false;
      cnt  = 0;
      integ = 0.0f;
      xr = 0.0f;
      vr = 0.0f;
      mustFall = true;
      bailed   = true;
      recover  = true;
      bailNow  = true;
    }
  }

  // (2) mode dan umpan balik
  // clMode 1 (TAMBAHAN rev, balance saja): tidak ada kick dan tidak ada
  // swing-up. Selama |phi| > phiThr firmware diam (mode 0, u = 0); setelah
  // trigger, mode 3 = LQR. clMode 0 = perilaku PDM persis (kick, swing-up,
  // handover, balance).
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
  // Rumus fase balance SAMA PERSIS dengan versi PDM (tanh(zh[2]/P.vs)); yang
  // ditambahkan hanya cabang mode 0 yang membuat motor benar-benar nol.
  float uff;
  if (mode == 1 || mode == 2) {
    uff = P.ffGain * (P.Fk / P.ku) * tanhf(P.ffSharp * ufb);
  } else if (mode == 3) {
    uff = P.ffGain * (P.Fk / P.ku) * tanhf(zh[2] / P.vs);
  } else {
    uff = 0.0f;
  }
  if (C.visc && mode != 0) uff += (P.beq / P.ku) * zh[2];

  // (4) saturasi
  float u = clampf(ufb + uff, -P.uMax, P.uMax);

  // (4b) modulator PDM (TAMBAHAN, tidak ada di firmware PWM).
  // Duty yang dikirim ke motor selalu +-amp, bukan nilai kontinu: besarnya
  // gaya diatur oleh fraksi waktu di tiap arah (sigma-delta orde-1).
  // Karena |acc| < 1 selalu, rata-rata N sampel berbeda dari u paling banyak
  // amp/N duty. Alasan fisis: |ku*u| = ku*P.uMax selalu di atas gaya breakaway
  // Fs, jadi gesekan statik tidak pernah mengunci cart; gesekan yang bekerja
  // menjadi kinetik (Fk) - persis yang diasumsikan deriv() di atas dan
  // feedforward (Fk/ku).
  //
  // Gerbang mode (versi rev): pdmMode 2 = semua mode, 1 = hanya fase balance.
  // Bila pdmSub > 1 modulator TIDAK dijalankan di sini: step() mengembalikan
  // duty yang DIMINTA dan pemanggil (esp32_olcl_rev.ino) mengirim pdmSub pulsa
  // dalam satu periode. Pada pdmSub = 1 jalur ini identik dengan versi PDM.
  const bool modOn = (C.pdmMode == 2) || (C.pdmMode == 1 && mode == 3);
  if (modOn && C.pdmSub == 1) {
    const float amp = (P.uMax > 1e-4f) ? P.uMax : 1.0f;
    u = modStep(u, amp);
  }

  // (5) syarat handover pada estimasi, dua sampel berurutan
  // clMode 1 (balance saja): cukup |phi| <= phiThr. Syarat energi selalu
  // terpenuhi saat pendulum ditegakkan manual, dan phi*phidot <= 0 tidak
  // relevan untuk penempatan tangan.
  fired = false;
  if (!trig) {
    bool hit;
    if (balOnly) {
      hit = fabsf(wrapPi(phi)) <= P.phiThr;
    } else if (mustFall) {
      // setelah bail: tunggu pendulum benar-benar jatuh sebelum boleh handover
      if (fabsf(wrapPi(phi)) > P.phiReArm) mustFall = false;
      hit = false;
    } else {
      hit = (fabsf(dE) <= P.dEThr * P.Estar) &&
            (fabsf(wrapPi(phi)) <= P.phiThr) &&
            ((phi * w) <= 0.0f);
    }
    if (recover && P.wCatch > 0.0f) {
      // Pemulihan setelah bail: jangan tangkap pendulum yang masih cepat.
      // Energi 1% mengikat |w| pada |phi| (w ~ 3,3 rad/s di 28 deg), jadi
      // batas laju ini otomatis menangkap lebih dekat ke tegak (|phi| ~ 13 deg
      // untuk wCatch 2 rad/s) dan simpangan cart yang dibutuhkan jauh lebih
      // kecil (0,03 m vs 0,12 m) -> tidak langsung bail lagi.
      hit = hit && (fabsf(w) <= P.wCatch);
    }
    if (C.trigCart) {
      hit = hit && (fabsf(zh[0]) <= P.cartBoxX) && (fabsf(zh[2]) <= P.cartBoxV);
    }
    cnt = hit ? (cnt + 1) : 0;
    if (cnt >= 2) {
      trig  = true;
      fired = true;
      integ = 0.0f;
      recover = false;
    }
  }

  // (6) observer ELO klasik: inovasi pada estimasi waktu k, lalu propagasi dan
  // koreksi. Urutan ini sama dengan sw_sim_core.m: innovate terhadap zh (estimasi
  // pada waktu k), majukan satu periode dengan u yang baru diterapkan, baru
  // tambahkan L*inovasi pada hasil propagasi. Tidak dipakai pada mode beda
  // hingga (C.est = 0) dan EST 3 (yang sudah dikoreksi di langkah (0)).
  if (C.est == 1) {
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
  t.flags  = (uint8_t)((trig ? 0x01 : 0) | (bailed ? 0x02 : 0) |
                       (bailNow ? 0x04 : 0) | (fired ? 0x08 : 0));

  ++k;
  return u;
}

}  // namespace sw
