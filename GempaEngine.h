// GempaEngine.h — inti algoritma deteksi gempa & status bangunan (C++ murni, tanpa Arduino)
// Alur: STA/LTA -> rekam jendela kejadian -> klasifikasi (3 dari 4 kriteria) -> PGA/tingkat
//       -> FFT frekuensi dominan (Δf vs baseline) -> drift puncak (sensor B) & residual (kemiringan)
//       -> status Aman / Waspada / Perlu Inspeksi.
// Bila model ML dipasang (setModel), deteksi gempa dan status dihitung dari model;
// bila tidak, dipakai aturan dan angka bawaan di BatasanBangunan.h.
#pragma once
#include <math.h>
#include <string.h>
#include <stdint.h>
#include <stdlib.h>
#include "BatasanBangunan.h"
#include "ModelML.h"

struct Acc3 { float x, y, z; };   // g. x,y = sumbu horizontal bangunan, z = vertikal (+1 g)

enum Tingkat : uint8_t { T_NONE, T_RINGAN, T_SEDANG, T_BESAR };

struct EventResult {
  bool ready = false;
  bool isQuake = false;
  uint8_t kriteria = 0;           // jumlah kriteria terpenuhi (0..4)
  bool c[4] = {false, false, false, false};
  float pgaH = 0, pgaV = 0;       // g
  float durasi = 0;               // s
  float shareH = 0, scr = 0;
  bool  okX = false, okY = false; // puncak frekuensi valid per sumbu
  float fx = 0, fy = 0;           // Hz
  bool  freqOk = false;
  bool  hasBaseline = false;
  float f0x = 0, f0y = 0;
  float dfx = 0, dfy = 0;         // % penurunan terhadap baseline
  bool  hasDrift = false;         // butuh sensor B (dasar)
  float driftPeakPct = 0;
  bool  hasResidual = false;
  float drResPct = 0;
  bool  clipping = false, terpotong = false;
  Tingkat tingkat = T_NONE;
  StatusBgn status = TIDAK_DIHITUNG;
  Kerusakan kelas = K_RINGAN_SEKALI;
};

// Batas tingkat guncangan: dari model B1 bila aktif, selain itu dari angka bawaan (hasil kalibrasi yang sama).
inline float batasSedang(const ModelML* m) { return (m && m->aktif() && m->penyebabOk) ? m->pgaPada(m->pWaspada)  : Ambang::PGA_BGN_WASPADA; }
inline float batasBesar (const ModelML* m) { return (m && m->aktif() && m->penyebabOk) ? m->pgaPada(m->pInspeksi) : Ambang::PGA_BGN_INSPEKSI; }

inline StatusBgn tentukanStatus(const EventResult& r, const ModelML* m = nullptr) {
  if (r.clipping) return TIDAK_VALID;
  const bool pm = m && m->aktif();
    StatusBgn sR = (Ambang::PAKAI_RESIDUAL && r.hasResidual) ? statusResidual(r.drResPct) : TIDAK_DIHITUNG;
  StatusBgn sG;                                         // penyebab: seberapa kuat guncangan
  if (pm && m->penyebabOk) sG = (StatusBgn)m->statusDariPeluang(m->peluangPenyebab(r.pgaH));
  else sG = Ambang::PAKAI_GUNCANGAN ? statusGuncangan(r.pgaH, r.hasDrift, r.driftPeakPct) : AMAN;
    if (!Ambang::PAKAI_DELTA_F) {                         // Δf dimatikan: hanya guncangan + residual
    StatusBgn w = sG;
    if (sR != TIDAK_DIHITUNG && sR > w) w = sR;
    if (w == AMAN && sR == TIDAK_DIHITUNG && Ambang::PAKAI_RESIDUAL) return TIDAK_DIHITUNG;
    return w;
  }
  if (!(r.freqOk && r.hasBaseline)) {
    // Tanpa Δf yang sah, "AMAN" tidak boleh dinyatakan. Peringatan dari residual/guncangan tetap dipakai.
    StatusBgn w = sR; if (sG > w || w == TIDAK_DIHITUNG) w = sG;
    if (w == WASPADA || w == PERLU_INSPEKSI) return w;
    return r.hasBaseline ? TIDAK_VALID : TIDAK_DIHITUNG;
  }
  float d = -1000.0f;
  if (r.okX && r.dfx > d) d = r.dfx;
  if (r.okY && r.dfy > d) d = r.dfy;
  StatusBgn best;
  if (pm && m->akibatOk) {                              // akibat: model B2 dari Δf dan kemiringan permanen
    float dm = d > 0 ? d : 0;
    float dr = r.hasResidual ? r.drResPct : 0;
    best = (StatusBgn)m->statusDariPeluang(m->peluangAkibat(dm, dr));
  } else {                                              // cadangan: angka tetap
    best = statusFrekuensi(d);
    if (sR != TIDAK_DIHITUNG && sR > best) best = sR;   // urutan enum: AMAN < WASPADA < PERLU_INSPEKSI
  }
  if (sG > best) best = sG;
  return best;
}

class GempaEngine {
public:
  enum State : uint8_t { IDLE, RECORDING, BASELINE };
  enum BaseStat : uint8_t { BS_NONE, BS_RUNNING, BS_DONE, BS_FAILED, BS_ABORT };

  void begin(bool withB) {
    hasB_ = withB; state_ = IDLE; nStat_ = nLta_ = nTot_ = 0;
    sta_ = lta_ = 0; ringCnt_ = ringIdx_ = 0; snapCnt_ = snapTick_ = 0;
    makeHpf();
  }
  // model ML (boleh nullptr = pakai aturan bawaan). Pointer harus tetap hidup; ganti hanya saat IDLE.
  void setModel(const ModelML* m) { model_ = m; }
  void setBaseline(float fx, float fy) { f0x_ = fx; f0y_ = fy; hasBase_ = (fx > 0 && fy > 0); }
  void clearBaseline() { hasBase_ = false; f0x_ = f0y_ = 0; }
  bool hasBaseline() const { return hasBase_; }
  float f0x() const { return f0x_; }
  float f0y() const { return f0y_; }

  State state() const { return state_; }
  float peakH() const { return pgaH_; }      // PGA berjalan saat merekam
  float liveH() const { return curH_; }
  float liveV() const { return curV_; }
  float ratio() const { return ratio_; }

  bool startBaseline(uint16_t windows) {
    if (state_ != IDLE || windows == 0) return false;
    bTarget_ = windows; bWin_ = 0; bFill_ = 0;
    memset(pwA_, 0, sizeof(pwA_));
    bs_ = BS_RUNNING; state_ = BASELINE;
    return true;
  }
  void cancelBaseline() { if (state_ == BASELINE) { state_ = IDLE; bs_ = BS_ABORT; } }
  BaseStat baselineStatus() const { return bs_; }
  void ackBaseline() { if (bs_ != BS_RUNNING) bs_ = BS_NONE; }
  // diagnosis bila baseline gagal: puncak terkuat 1–45 Hz dan rasionya terhadap latar
  float diagFx() const { return diagFx_; }
  float diagFy() const { return diagFy_; }
  float diagPx() const { return diagPx_; }
  float diagPy() const { return diagPy_; }
  int baselinePct() const { return bTarget_ ? (int)(100UL * bWin_ / bTarget_) : 0; }

  // Dipanggil tiap sampel (100 Hz). raw (g, ada gravitasi). B boleh nullptr.
  // true => 'out' berisi hasil satu kejadian.
  bool push(const Acc3& A, const Acc3* B, EventResult& out) {
    const bool useB = hasB_ && B != nullptr;
    nTot_++;

    if (state_ != RECORDING) {
      float al = 1.0f / (float)(nStat_ < (uint32_t)Deteksi::STATIC_N ? nStat_ + 1 : Deteksi::STATIC_N);
      ema(sA_, A, al);
      if (useB) ema(sB_, *B, al);
      nStat_++;
    }
    Acc3 d = {A.x - sA_.x, A.y - sA_.y, A.z - sA_.z};
    float rx = 0, ry = 0;
    if (useB) { rx = d.x - (B->x - sB_.x); ry = d.y - (B->y - sB_.y); }
    float aH = sqrtf(d.x * d.x + d.y * d.y);
    curH_ = aH; curV_ = d.z;

    mqx_ += (d.x - mqx_) * 0.01f; mqy_ += (d.y - mqy_) * 0.01f;
    float aHq = sqrtf((d.x - mqx_) * (d.x - mqx_) + (d.y - mqy_) * (d.y - mqy_));
    sta_ += ((state_ == RECORDING ? aHq : aH) - sta_) * (1.0f / Deteksi::STA_N);
    if (state_ != RECORDING) {
      float al = 1.0f / (float)(nLta_ < (uint32_t)Deteksi::LTA_N ? nLta_ + 1 : Deteksi::LTA_N);
      lta_ += (aH - lta_) * al;
      nLta_++;
    }
    float den = lta_ > Deteksi::NOISE_FLOOR_G ? lta_ : Deteksi::NOISE_FLOOR_G;
    ratio_ = sta_ / den;

    int16_t cx = cnt(d.x), cy = cnt(d.y), cz = cnt(d.z), crx = cnt(rx), cry = cnt(ry);

    switch (state_) {
      case IDLE: {
        ringPut(cx, cy, cz, crx, cry);
        snapshotTick();
        if (nTot_ >= (uint32_t)Deteksi::WARMUP_N && ratio_ >= Deteksi::TRIG_ON) startEvent(A, B, useB);
        return false;
      }
      case BASELINE: {
        if (ratio_ >= Deteksi::TRIG_ON && nTot_ >= (uint32_t)Deteksi::WARMUP_N) {
          bs_ = BS_ABORT; state_ = IDLE; return false;     // ada guncangan: baseline batal
        }
        evX_[bFill_] = cx; evY_[bFill_] = cy; bFill_++;
        if (bFill_ >= Deteksi::NFFT) { bFill_ = 0; baselineWindow(); }
        return false;
      }
      case RECORDING: {
        if (fabsf(A.x) >= Ambang::G_RANGE_MAX || fabsf(A.y) >= Ambang::G_RANGE_MAX ||
            fabsf(A.z) >= Ambang::G_RANGE_MAX) clip_ = true;
        append(cx, cy, cz, crx, cry);
        if (ratio_ <= Deteksi::TRIG_OFF) quiet_++; else quiet_ = 0;
        if (quiet_ > Deteksi::QUIET_N - Deteksi::POST_N && quiet_ <= Deteksi::QUIET_N) {
          postA_.x += A.x; postA_.y += A.y; postA_.z += A.z;
          if (useB) { postB_.x += B->x; postB_.y += B->y; postB_.z += B->z; }
          postN_++;
        }
        bool trunc = (len_ >= Deteksi::MAX_EV);
        if (quiet_ >= Deteksi::QUIET_N || trunc) {
          analyze(out, useB, trunc);
          return true;
        }
        return false;
      }
    }
    return false;
  }

private:
  // ---------- keadaan ----------
  const ModelML* model_ = nullptr;
  bool hasB_ = false, hasBase_ = false;
  float f0x_ = 0, f0y_ = 0;
  State state_ = IDLE; BaseStat bs_ = BS_NONE;
  uint32_t nStat_ = 0, nLta_ = 0, nTot_ = 0;
  Acc3 sA_ = {0, 0, 0}, sB_ = {0, 0, 0};
  float sta_ = 0, lta_ = 0, ratio_ = 0, curH_ = 0, curV_ = 0;
  float mqx_ = 0, mqy_ = 0;          // rata-rata cepat (1 s) untuk membuang DC saat merekam

  // snapshot gravitasi tertunda (kemiringan "sebelum")
  struct Snap { Acc3 a, b; };
  Snap snap_[3]; int snapCnt_ = 0, snapTick_ = 0; Snap pre_;

  // ring pra-pemicu
  int16_t rX_[Deteksi::PRE_N], rY_[Deteksi::PRE_N], rZ_[Deteksi::PRE_N], rRX_[Deteksi::PRE_N], rRY_[Deteksi::PRE_N];
  int ringIdx_ = 0, ringCnt_ = 0;

  // rekaman kejadian (count = 1/16384 g)
  int16_t evX_[Deteksi::MAX_EV], evY_[Deteksi::MAX_EV], evRX_[Deteksi::MAX_EV], evRY_[Deteksi::MAX_EV];
  int len_ = 0, peakIdx_ = 0, quiet_ = 0, postN_ = 0;
  float pgaH_ = 0, pgaV_ = 0; double sumH2_ = 0, sumV2_ = 0;
  bool clip_ = false;
  Acc3 postA_ = {0, 0, 0}, postB_ = {0, 0, 0};

  // spektrum
  float re_[Deteksi::NFFT], im_[Deteksi::NFFT];
  float pwA_[Deteksi::NFFT / 2 + 1], pwB_[Deteksi::NFFT / 2 + 1], pwC_[Deteksi::NFFT / 2 + 1];

  // baseline
  uint16_t bTarget_ = 0, bWin_ = 0; int bFill_ = 0;
  float diagFx_ = 0, diagFy_ = 0, diagPx_ = 0, diagPy_ = 0;

  // high-pass biquad
  float hb0_, hb1_, hb2_, ha1_, ha2_;

  static constexpr float COUNTS = 16384.0f;
  static int16_t cnt(float g) {
    float v = g * COUNTS;
    if (v > 32767.0f) v = 32767.0f; else if (v < -32767.0f) v = -32767.0f;
    return (int16_t)lrintf(v);
  }
  static void ema(Acc3& s, const Acc3& x, float al) {
    s.x += (x.x - s.x) * al; s.y += (x.y - s.y) * al; s.z += (x.z - s.z) * al;
  }

  void ringPut(int16_t x, int16_t y, int16_t z, int16_t rx, int16_t ry) {
    rX_[ringIdx_] = x; rY_[ringIdx_] = y; rZ_[ringIdx_] = z; rRX_[ringIdx_] = rx; rRY_[ringIdx_] = ry;
    ringIdx_ = (ringIdx_ + 1) % Deteksi::PRE_N;
    if (ringCnt_ < Deteksi::PRE_N) ringCnt_++;
  }
  void snapshotTick() {
    if (++snapTick_ < Deteksi::FS_HZ) return;
    snapTick_ = 0;
    snap_[0] = snap_[1]; snap_[1] = snap_[2];
    snap_[2].a = sA_; snap_[2].b = sB_;
    if (snapCnt_ < 3) snapCnt_++;
  }

  void append(int16_t x, int16_t y, int16_t z, int16_t rx, int16_t ry) {
    if (len_ >= Deteksi::MAX_EV) return;
    evX_[len_] = x; evY_[len_] = y; evRX_[len_] = rx; evRY_[len_] = ry;
    float fx = x / COUNTS, fy = y / COUNTS, fz = z / COUNTS;
    float h = sqrtf(fx * fx + fy * fy);
    if (h > pgaH_) { pgaH_ = h; peakIdx_ = len_; }
    if (fabsf(fz) > pgaV_) pgaV_ = fabsf(fz);
    sumH2_ += (double)h * h; sumV2_ += (double)fz * fz;
    len_++;
  }

  void startEvent(const Acc3& A, const Acc3* B, bool useB) {
    state_ = RECORDING;
    len_ = 0; peakIdx_ = 0; quiet_ = 0; postN_ = 0;
    pgaH_ = pgaV_ = 0; sumH2_ = sumV2_ = 0; clip_ = false;
    postA_ = postB_ = {0, 0, 0};
    pre_.a = (snapCnt_ >= 3) ? snap_[0].a : sA_;
    pre_.b = (snapCnt_ >= 3) ? snap_[0].b : sB_;
    int start = (ringCnt_ < Deteksi::PRE_N) ? 0 : ringIdx_;
    for (int i = 0; i < ringCnt_; i++) {
      int k = (start + i) % Deteksi::PRE_N;
      append(rX_[k], rY_[k], rZ_[k], rRX_[k], rRY_[k]);
    }
    if (fabsf(A.x) >= Ambang::G_RANGE_MAX || fabsf(A.y) >= Ambang::G_RANGE_MAX ||
        fabsf(A.z) >= Ambang::G_RANGE_MAX) clip_ = true;
    (void)B; (void)useB;
  }

  // ---------- FFT ----------
  void fft() {
    const int N = Deteksi::NFFT;
    for (int i = 1, j = 0; i < N; i++) {
      int bit = N >> 1;
      for (; j & bit; bit >>= 1) j ^= bit;
      j ^= bit;
      if (i < j) { float t = re_[i]; re_[i] = re_[j]; re_[j] = t; t = im_[i]; im_[i] = im_[j]; im_[j] = t; }
    }
    for (int len = 2; len <= N; len <<= 1) {
      float ang = -2.0f * (float)M_PI / len;
      float wlr = cosf(ang), wli = sinf(ang);
      for (int i = 0; i < N; i += len) {
        float wr = 1.0f, wi = 0.0f;
        for (int j = 0; j < len / 2; j++) {
          int u = i + j, v = i + j + len / 2;
          float xr = re_[v] * wr - im_[v] * wi, xi = re_[v] * wi + im_[v] * wr;
          re_[v] = re_[u] - xr; im_[v] = im_[u] - xi;
          re_[u] += xr; im_[u] += xi;
          float nwr = wr * wlr - wi * wli; wi = wr * wli + wi * wlr; wr = nwr;
        }
      }
    }
  }

  // daya spektrum satu sumbu (buang rata-rata, jendela Hann, zero-pad ke NFFT)
  void power(const int16_t* src, int start, int n, float* out, bool add, const int16_t* src2 = nullptr) {
    double m = 0;
    for (int i = 0; i < n; i++) m += src[start + i] - (src2 ? src2[start + i] : 0);
    m /= n;
    for (int i = 0; i < Deteksi::NFFT; i++) {
      if (i < n) {
        float w = 0.5f * (1.0f - cosf(2.0f * (float)M_PI * i / (n - 1)));
        re_[i] = (float)((src[start + i] - (src2 ? src2[start + i] : 0)) - m) * w;
      } else re_[i] = 0;
      im_[i] = 0;
    }
    fft();
    for (int k = 0; k <= Deteksi::NFFT / 2; k++) {
      float p = re_[k] * re_[k] + im_[k] * im_[k];
      out[k] = add ? out[k] + p : p;
    }
  }

  static bool pickPeak(const float* pw, float fLo, float fHi, float& f) {
    const float df = (float)Deteksi::FS_HZ / Deteksi::NFFT;
    int kLo = (int)ceilf(fLo / df), kHi = (int)floorf(fHi / df);
    if (kLo < 2) kLo = 2;
    if (kHi > Deteksi::NFFT / 2 - 2) kHi = Deteksi::NFFT / 2 - 2;
    if (kHi - kLo < 4) return false;
    int km = kLo;
    for (int k = kLo; k <= kHi; k++) if (pw[k] > pw[km]) km = k;
    // latar = rata-rata daya di pita di luar ±3 bin dari puncak
    double sum = 0; int cntBg = 0;
    for (int k = kLo; k <= kHi; k++) if (k < km - 3 || k > km + 3) { sum += pw[k]; cntBg++; }
    if (cntBg < 3) return false;
    float bg = (float)(sum / cntBg);
    if (pw[km] < Deteksi::PROMINENCE * bg) return false;
    if (km == kLo || km == kHi) return false;               // puncak di tepi pita = tak ada puncak sah
    float a = logf(pw[km - 1] + 1e-20f), b = logf(pw[km] + 1e-20f), c = logf(pw[km + 1] + 1e-20f);
    float den = a - 2 * b + c;
    float dlt = fabsf(den) < 1e-9f ? 0.0f : 0.5f * (a - c) / den;
    f = (km + dlt) * df;
    return true;
  }

  // Frekuensi dominan satu sumbu. Welch: jendela 512 (5,12 s), hop 50%.
  // Dengan sensor dasar: puncak rasio daya struktur/dasar (isi gempa hilang). Tanpa B: spektrum struktur.
  bool freqAxis(const int16_t* a, const int16_t* rel, int n, bool useB, float ref, float& f) {
    int W = n < 512 ? n : 512, hop = W / 2; if (hop < 1) hop = 1;
    const int K = Deteksi::NFFT / 2 + 1;
    memset(pwA_, 0, sizeof(pwA_)); memset(pwB_, 0, sizeof(pwB_));
    int nw = 0;
    for (int s0 = 0; s0 + W <= n; s0 += hop) {
      power(a, s0, W, pwA_, true);
      if (useB) power(a, s0, W, pwB_, true, rel);
      nw++;
    }
    if (nw == 0) return false;
    for (int k = 0; k < K; k++) pwC_[k] += pwA_[k];
    const float lo = Ambang::F_MIN_RASIO * ref, hi = Ambang::F_MAX_RASIO * ref;
    if (!useB) return pickPeak(pwA_, lo, hi, f);
    double mb = 0; for (int k = 0; k < K; k++) mb += pwB_[k];
    float eps = (float)(0.01 * mb / K) + 1e-9f;
    for (int k = 0; k < K; k++) pwB_[k] = pwA_[k] / (pwB_[k] + eps);
    return pickPeak(pwB_, lo, hi, f);
  }

  static void globalPeak(const float* pw, float& f, float& prom) {
    const float df = (float)Deteksi::FS_HZ / Deteksi::NFFT;
    int k0 = (int)ceilf(1.0f / df), k1 = (int)floorf(45.0f / df), km = k0;
    for (int k = k0; k <= k1; k++) if (pw[k] > pw[km]) km = k;
    double sum = 0; int c = 0;
    for (int k = k0; k <= k1; k++) if (k < km - 3 || k > km + 3) { sum += pw[k]; c++; }
    f = km * df;
    prom = c ? pw[km] / (float)(sum / c + 1e-20) : 0;
  }

  void baselineWindow() {
    power(evX_, 0, Deteksi::NFFT, pwA_, true);
    power(evY_, 0, Deteksi::NFFT, pwB_, bWin_ == 0 ? false : true);
    bWin_++;
    if (bWin_ < bTarget_) return;
    globalPeak(pwA_, diagFx_, diagPx_); globalPeak(pwB_, diagFy_, diagPy_);
    float fx = 0, fy = 0;
    bool okx = pickPeak(pwA_, Ambang::F_MIN_RASIO * Bangunan::F1X, Ambang::F_MAX_RASIO * Bangunan::F1X, fx);
    bool oky = pickPeak(pwB_, Ambang::F_MIN_RASIO * Bangunan::F1Y, Ambang::F_MAX_RASIO * Bangunan::F1Y, fy);
    if (okx && oky) { f0x_ = fx; f0y_ = fy; hasBase_ = true; bs_ = BS_DONE; }
    else bs_ = BS_FAILED;
    state_ = IDLE;
  }

  // ---------- integrasi perpindahan ----------
  void makeHpf() {
    float w0 = 2.0f * (float)M_PI * Deteksi::HPF_HZ / Deteksi::FS_HZ;
    float cw = cosf(w0), al = sinf(w0) / (2.0f * 0.70710678f), a0 = 1.0f + al;
    hb0_ = (1.0f + cw) / 2.0f / a0; hb1_ = -(1.0f + cw) / a0; hb2_ = hb0_;
    ha1_ = -2.0f * cw / a0; ha2_ = (1.0f - al) / a0;
  }
  void hpfPass(float* w, int n, bool rev) const {
    float z1 = 0, z2 = 0;
    for (int k = 0; k < n; k++) {
      int i = rev ? n - 1 - k : k;
      float x = w[i], y = hb0_ * x + z1;
      z1 = hb1_ * x - ha1_ * y + z2; z2 = hb2_ * x - ha2_ * y;
      w[i] = y;
    }
  }
  void filtfilt(float* w, int n) const { hpfPass(w, n, false); hpfPass(w, n, true); }
  static void integrate(float* w, int n) {
    const float dt = 1.0f / Deteksi::FS_HZ;
    float prev = w[0]; w[0] = 0;
    for (int i = 1; i < n; i++) { float cur = w[i]; w[i] = w[i - 1] + 0.5f * dt * (prev + cur); prev = cur; }
  }
  // puncak |perpindahan relatif| (m); -1 bila memori gagal
  float peakDisp(const int16_t* rel, int n) const {
    float* w = (float*)malloc(sizeof(float) * n);
    if (!w) return -1.0f;
    for (int i = 0; i < n; i++) w[i] = rel[i] / COUNTS * 9.80665f;
    filtfilt(w, n); integrate(w, n);
    filtfilt(w, n); integrate(w, n);
    filtfilt(w, n);
    float pk = 0;
    for (int i = 0; i < n; i++) if (fabsf(w[i]) > pk) pk = fabsf(w[i]);
    free(w);
    return pk;
  }

  static float tilt(float h, float z) { return atan2f(h, z); }

  // ---------- analisis akhir kejadian ----------
  void analyze(EventResult& r, bool useB, bool trunc) {
    r = EventResult();
    r.ready = true; r.terpotong = trunc; r.clipping = clip_;
    r.pgaH = pgaH_; r.pgaV = pgaV_;
    int aktif = len_ > Deteksi::QUIET_N ? len_ - Deteksi::QUIET_N : len_;
    r.durasi = (float)aktif / Deteksi::FS_HZ;
    r.shareH = (float)(sumH2_ / (sumH2_ + sumV2_ + 1e-12));
    r.hasBaseline = hasBase_; r.f0x = f0x_; r.f0y = f0y_;

    // --- frekuensi dominan (rasio struktur/dasar bila ada sensor B) + SCR ---
    bool spec = len_ >= Deteksi::MIN_SEG;
    float fAll = 0;
    if (spec) {
      memset(pwC_, 0, sizeof(pwC_));
      float refx = hasBase_ ? f0x_ : Bangunan::F1X, refy = hasBase_ ? f0y_ : Bangunan::F1Y;
      r.okX = freqAxis(evX_, evRX_, len_, useB, refx, r.fx);
      r.okY = freqAxis(evY_, evRY_, len_, useB, refy, r.fy);
      const float df = (float)Deteksi::FS_HZ / Deteksi::NFFT;
      int k0 = (int)ceilf(Klasifikasi::BAND_LO_HZ / df);
      float bandHi = fmaxf(Klasifikasi::BAND_HI_HZ, 1.3f * fmaxf(Bangunan::F1X, Bangunan::F1Y));
      if (bandHi > 0.9f * Klasifikasi::BAND_TOT_HZ) bandHi = 0.9f * Klasifikasi::BAND_TOT_HZ;
      int k1 = (int)floorf(bandHi / df);
      int k2 = (int)floorf(Klasifikasi::BAND_TOT_HZ / df);
      double pSeis = 0, pTot = 0; int km = k0;
      for (int k = k0; k <= k2; k++) {
        pTot += pwC_[k]; if (k <= k1) pSeis += pwC_[k];
        if (pwC_[k] > pwC_[km]) km = k;
      }
      r.scr = pTot > 0 ? (float)(pSeis / pTot) : 0;
      fAll = km * df;
    }
    bool anomali = false;
    if (hasBase_) {
      if (r.okX) { r.dfx = (f0x_ - r.fx) / f0x_ * 100.0f; if (r.dfx < Ambang::DF_ANOMALI_NAIK) anomali = true; }
      if (r.okY) { r.dfy = (f0y_ - r.fy) / f0y_ * 100.0f; if (r.dfy < Ambang::DF_ANOMALI_NAIK) anomali = true; }
    }
    r.freqOk = (r.okX || r.okY) && !anomali;

    // --- klasifikasi: minimal 3 dari 4 kriteria ---
    r.c[0] = r.pgaH >= Klasifikasi::PGA_MIN_G;
    r.c[1] = r.durasi >= Klasifikasi::DURASI_MIN_S;
    r.c[2] = r.shareH >= Klasifikasi::SHARE_H_MIN;
    r.c[3] = spec && fAll >= Klasifikasi::BAND_LO_HZ && fAll <= fmaxf(Klasifikasi::BAND_HI_HZ, 1.3f * fmaxf(Bangunan::F1X, Bangunan::F1Y)) && r.scr >= Klasifikasi::SCR_MIN;
    for (int i = 0; i < 4; i++) if (r.c[i]) r.kriteria++;
    r.isQuake = r.kriteria >= Klasifikasi::KRITERIA_MIN;
    if (model_ && model_->deteksiOk) {                    // model A menggantikan aturan 3-dari-4
      float x[ModelML::N_FITUR] = {r.pgaH, r.durasi, r.shareH, r.scr};
      r.isQuake = model_->deteksi(x) == 1;
    }

    if (r.isQuake) {
      r.tingkat = r.pgaH >= batasBesar(model_) ? T_BESAR : r.pgaH >= batasSedang(model_) ? T_SEDANG : T_RINGAN;
    }

    // --- kemiringan residual (sebelum vs sesudah), selisih struktur - dasar ---
    if (postN_ >= 50) {
      Acc3 pa = {postA_.x / postN_, postA_.y / postN_, postA_.z / postN_};
      Acc3 pb = {postB_.x / postN_, postB_.y / postN_, postB_.z / postN_};
      float tx1 = tilt(pre_.a.x, pre_.a.z), ty1 = tilt(pre_.a.y, pre_.a.z);
      float tx2 = tilt(pa.x, pa.z),         ty2 = tilt(pa.y, pa.z);
      if (useB) {
        tx1 -= tilt(pre_.b.x, pre_.b.z); ty1 -= tilt(pre_.b.y, pre_.b.z);
        tx2 -= tilt(pb.x, pb.z);         ty2 -= tilt(pb.y, pb.z);
      }
      float dx = fabsf(tx2 - tx1), dy = fabsf(ty2 - ty1);
      r.drResPct = (dx > dy ? dx : dy) * 100.0f;
      r.hasResidual = true;
      sA_ = pa; if (useB) sB_ = pb;          // acuan gravitasi baru
    }

    // --- drift puncak (perlu sensor dasar B) ---
    if (useB && r.isQuake) {
      float px = peakDisp(evRX_, len_), py = peakDisp(evRY_, len_);
      if (px >= 0 && py >= 0) {
        float p = px > py ? px : py;
        r.driftPeakPct = p / Bangunan::TINGGI_SENSOR * 100.0f;
        r.hasDrift = true;
        r.kelas = kelasKerusakan(r.driftPeakPct);
      }
    }

    r.status = r.isQuake ? tentukanStatus(r, model_) : TIDAK_DIHITUNG;

    // reset untuk kejadian berikutnya
    state_ = IDLE; ringCnt_ = 0; ringIdx_ = 0; snapCnt_ = 0; snapTick_ = 0; quiet_ = 0;
  }
};
