// ModelML.h — menjalankan model machine learning di ESP32 (C++ murni, tanpa library ML)
// Model dilatih di Google Colab, disimpan di Firebase /Model sebagai model.json,
// diunduh ESP32, lalu DIHITUNG langsung di sini:
//   A  : pohon keputusan  -> gempa / bukan gempa
//   B1 : regresi logistik -> peluang rusak dari PGA            (penyebab)
//   B2 : regresi logistik -> peluang rusak dari Δf dan residual (akibat)
// Status: peluang >= p_waspada -> WASPADA, peluang >= p_inspeksi -> PERLU_INSPEKSI.
#pragma once
#include <math.h>
#include <stdint.h>
#include <stdlib.h>
#include <string.h>
#include "BatasanBangunan.h"

class ModelML {
public:
  static constexpr int MAX_NODE = 31;     // pohon sampai kedalaman 4
  static constexpr int N_FITUR  = 4;      // pgaH, durasi, shareH, scr

  // ---------- keadaan ----------
  uint32_t versi = 0;                     // 0 = belum ada model
  float pWaspada = 0.10f, pInspeksi = 0.50f;

  bool deteksiOk = false;
  int  nNode = 0;
  int8_t  f[MAX_NODE], kiri[MAX_NODE], kanan[MAX_NODE], kelas[MAX_NODE];
  float   t[MAX_NODE];

  bool  penyebabOk = false;
  float pb0 = 0, pb1 = 0;                 // peluang = sigmoid(pb0 + pb1 * PGA)

  bool  akibatOk = false;
  float ab0 = 0, ab[2] = {0, 0}, amu[2] = {0, 0}, asd[2] = {1, 1};

  bool aktif() const { return versi > 0 && (deteksiOk || penyebabOk || akibatOk); }

  // ---------- menghitung ----------
  // x = {pgaH, durasi, shareH, scr}. Mengembalikan 1 = gempa, 0 = bukan.
  int deteksi(const float x[N_FITUR]) const {
    int n = 0;
    for (int guard = 0; guard < MAX_NODE; guard++) {
      if (f[n] < 0) return kelas[n];
      n = (x[f[n]] <= t[n]) ? kiri[n] : kanan[n];
    }
    return 0;
  }
  float peluangPenyebab(float pgaH) const { return sigmoid(pb0 + pb1 * pgaH); }
  float peluangAkibat(float dfMax, float drRes) const {
    float z = ab0;
    z += ab[0] * (dfMax - amu[0]) / asd[0];
    z += ab[1] * (drRes - amu[1]) / asd[1];
    return sigmoid(z);
  }
  // 0 = AMAN, 1 = WASPADA, 2 = PERLU_INSPEKSI  (sama dengan urutan enum StatusBgn)
  uint8_t statusDariPeluang(float p) const {
    if (p >= pInspeksi) return PERLU_INSPEKSI;
    if (p >= pWaspada)  return WASPADA;
    return AMAN;
  }
  // PGA tempat peluang = p (berguna untuk dicetak/dilaporkan)
  float pgaPada(float p) const { return pb1 > 0 ? (logf(p / (1.0f - p)) - pb0) / pb1 : -1.0f; }

  // ---------- memuat dari teks JSON (isi model.json) ----------
  // Mengembalikan false bila berkas rusak/tidak masuk akal; objek ini TIDAK dipakai bila false.
  // Urutan kunci di JSON bebas (Firebase mengurutkan kunci secara abjad).
  bool muat(const char* js) {
    if (!js) return false;
    ModelML m;                                    // bangun di salinan, salin bila lolos semua cek
    double v;
    if (!angka(js, js + strlen(js), "versi", v) || v < 1 || v > 4e9) return false;
    m.versi = (uint32_t)v;
    if (angka(js, js + strlen(js), "p_waspada", v))  m.pWaspada = (float)v;
    if (angka(js, js + strlen(js), "p_inspeksi", v)) m.pInspeksi = (float)v;
    if (!(m.pWaspada > 0 && m.pWaspada < m.pInspeksi && m.pInspeksi < 1)) return false;

    const char *b, *e;
    // --- deteksi (pohon) ---
    if (bagian(js, "deteksi", b, e)) {
      double F[MAX_NODE], T[MAX_NODE], L[MAX_NODE], R[MAX_NODE], K[MAX_NODE];
      int n = larik(b, e, "f", F, MAX_NODE);
      if (n > 0 && larik(b, e, "t", T, MAX_NODE) == n && larik(b, e, "kiri", L, MAX_NODE) == n &&
          larik(b, e, "kanan", R, MAX_NODE) == n && larik(b, e, "kelas", K, MAX_NODE) == n) {
        bool ok = true;
        for (int i = 0; i < n && ok; i++) {
          bool daun = F[i] < 0;
          if (K[i] != 0 && K[i] != 1) ok = false;
          if (!daun) {
            if (F[i] >= N_FITUR) ok = false;
            if (!(L[i] > i && L[i] < n && R[i] > i && R[i] < n)) ok = false;  // anak selalu setelah induknya: tak ada putaran
          }
        }
        if (ok) {
          m.nNode = n;
          for (int i = 0; i < n; i++) {
            m.f[i] = (int8_t)F[i]; m.t[i] = (float)T[i]; m.kiri[i] = (int8_t)L[i];
            m.kanan[i] = (int8_t)R[i]; m.kelas[i] = (int8_t)K[i];
          }
          m.deteksiOk = true;
        }
      }
    }
    // --- penyebab (PGA -> peluang rusak) ---
    if (bagian(js, "penyebab", b, e)) {
      double b0, bb[1];
      if (angka(b, e, "b0", b0) && larik(b, e, "b", bb, 1) == 1 && bb[0] > 0) {
        m.pb0 = (float)b0; m.pb1 = (float)bb[0];
        float tw = m.pgaPada(m.pWaspada), ti = m.pgaPada(m.pInspeksi);
        if (tw > 0 && ti > tw && ti < 2.0f) m.penyebabOk = true;   // PGA batas harus masuk akal (0..2 g)
      }
    }
    // --- akibat (Δf, residual -> peluang rusak) ---
    if (bagian(js, "akibat", b, e)) {
      double b0, bb[2], mu[2], sd[2];
      if (angka(b, e, "b0", b0) && larik(b, e, "b", bb, 2) == 2 && larik(b, e, "mu", mu, 2) == 2 &&
          larik(b, e, "sd", sd, 2) == 2 && sd[0] > 1e-6 && sd[1] > 1e-6) {
        m.ab0 = (float)b0;
        for (int i = 0; i < 2; i++) { m.ab[i] = (float)bb[i]; m.amu[i] = (float)mu[i]; m.asd[i] = (float)sd[i]; }
        m.akibatOk = true;
      }
    }
    if (!(m.deteksiOk || m.penyebabOk || m.akibatOk)) return false;
    *this = m;
    return true;
  }

private:
  static float sigmoid(float z) {
    if (z > 30.0f) z = 30.0f; else if (z < -30.0f) z = -30.0f;
    return 1.0f / (1.0f + expf(-z));
  }

  // ----- pembaca JSON mini (cukup untuk model.json: objek, larik angka, angka) -----
  static const char* lewatSpasi(const char* p, const char* e) { while (p < e && (*p == ' ' || *p == '\n' || *p == '\r' || *p == '\t')) p++; return p; }

  // cari "kunci" lalu ':' ; kembalikan posisi nilai, atau nullptr
  static const char* nilaiKunci(const char* b, const char* e, const char* kunci) {
    size_t kl = strlen(kunci);
    for (const char* p = b; p + kl + 2 <= e; p++) {
      if (*p == '"' && strncmp(p + 1, kunci, kl) == 0 && p[1 + kl] == '"') {
        const char* q = lewatSpasi(p + 2 + kl, e);
        if (q < e && *q == ':') return lewatSpasi(q + 1, e);
      }
    }
    return nullptr;
  }
  static bool angka(const char* b, const char* e, const char* kunci, double& out) {
    const char* p = nilaiKunci(b, e, kunci);
    if (!p || p >= e) return false;
    char* endp; out = strtod(p, &endp);
    return endp != p && isfinite(out);
  }
  // isi larik angka; mengembalikan jumlah elemen (0 bila gagal), maksimal maks
  static int larik(const char* b, const char* e, const char* kunci, double* out, int maks) {
    const char* p = nilaiKunci(b, e, kunci);
    if (!p || p >= e || *p != '[') return 0;
    p++; int n = 0;
    for (;;) {
      p = lewatSpasi(p, e);
      if (p >= e) return 0;
      if (*p == ']') return n;
      if (n >= maks) return 0;
      char* endp; double v = strtod(p, &endp);
      if (endp == p || !isfinite(v)) return 0;
      out[n++] = v; p = lewatSpasi(endp, e);
      if (p < e && *p == ',') p++;
    }
  }
  // batas isi objek {...} milik kunci (kurung cocok; teks dalam tanda kutip diabaikan)
  static bool bagian(const char* js, const char* kunci, const char*& b, const char*& e) {
    const char* end = js + strlen(js);
    const char* p = nilaiKunci(js, end, kunci);
    if (!p || p >= end || *p != '{') return false;
    int d = 0; bool str = false;
    for (const char* q = p; q < end; q++) {
      if (*q == '"') str = !str;
      else if (!str && *q == '{') d++;
      else if (!str && *q == '}') { if (--d == 0) { b = p; e = q + 1; return true; } }
    }
    return false;
  }
};
