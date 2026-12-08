// BatasanBangunan.h — profil, batasan, dan ambang (Kelompok 9)
// Semua angka ada di sini. Jangan menaruh angka ajaib di loop().
// Tanda [ASUMSI] = angka awal kelompok, belum divalidasi (meja getar/simulasi).
#pragma once
#include <math.h>
#include <stdint.h>

// ---------- 1. PROFIL BANGUNAN (batasan model) ----------
namespace Bangunan {
  const char*  ID          = "KARDUS-UJI-01";  // nama miniatur, dikunci ke satu lokasi
  const char*  SSID_LOKASI = "UNJ Hotspot(Doskar)-Ver2.0";
  const int    JUMLAH_LANTAI = 3;             // miniatur kardus 3 lantai
  const float  TINGGI_LANTAI = 0.10f;          // m (dinding 30 cm / 3 lantai; miniatur 20 x 15 x 30 cm)
  // Frekuensi mode-1 acuan miniatur yang dipasang (T = 1 / frekuensi).
  // Ambil dari median kolom fx/fy getaran bebas miniatur utuh (sheet 1_Setup, Excel).
  // Ganti bila miniatur diganti. Pencarian puncak hanya 0,5-1,1x frekuensi ini.
  const float  T1X = 1.0f / 8.424f, T1Y = 1.0f / 5.894f;
  const float  F1X = 1.0f / T1X;               // ~9,37 Hz
  const float  F1Y = 1.0f / T1Y;               // ~8,10 Hz
  const float  DRIFT_LELEH_PCT = 0.17f;
  // true  = baseline = F1X/F1Y di atas (tanpa rekam). false = rekam sendiri lewat Serial 'B' atau Firebase.
  const bool   BASELINE_TETAP = true;
  // true  = sensor B di dasar (drift puncak & rasio spektrum aktif).
  // false = B jadi CADANGAN: tidak ikut dihitung, hanya sensor A. Bila A rusak, B otomatis jadi utama.
  const bool   SENSOR_B_DI_DASAR = true;      // false = sensor B hanya CADANGAN (otomatis jadi utama bila A rusak)
  const float  TINGGI_SENSOR = 0.20f;          // m, sensor di lantai 2 (pelat lantai 2 setinggi 10 cm). Hanya dipakai bila sensor B di dasar
}

// ---------- 2. PENCUPLIKAN & DETEKSI (STA/LTA) ----------
namespace Deteksi {
  const int   FS_HZ      = 100;      // Hz
  const int   NFFT       = 1024;     // resolusi 0,098 Hz
  const int   STA_N      = 50;       // 0,5 s
  const int   LTA_N      = 3000;     // 30 s
  const int   STATIC_N   = 2000;     // 20 s, penaksir gravitasi/offset (beku saat kejadian)
  const float TRIG_ON    = 3.0f;     // [ASUMSI]
  const float TRIG_OFF   = 1.5f;     // [ASUMSI]
  const float NOISE_FLOOR_G = 0.002f;// lantai LTA agar derau tidak memicu
  const int   WARMUP_N   = 300;      // 3 s awal tidak memicu
  const int   PRE_N      = 100;      // 1 s sebelum pemicu ikut direkam
  const int   QUIET_N    = 300;      // 3 s tenang = guncangan berhenti
  const int   POST_N     = 100;      // 1 s terakhir periode tenang untuk kemiringan akhir
  const int   MAX_EV     = 3000;     // rekaman maks 30 s
  const int   MIN_SEG    = 256;      // jendela getaran bebas minimum (2,56 s)
  const float HPF_HZ     = 0.3f;     // high-pass untuk integrasi perpindahan
  const float PROMINENCE = 3.0f;     // puncak harus >= 3x rata-rata daya di pita [ASUMSI]
}

// ---------- 3. KLASIFIKASI GEMPA (minimal 3 dari 4 kriteria) ----------
namespace Klasifikasi {
  const float PGA_MIN_G    = 0.02f;  // K1 amplitudo
  const float DURASI_MIN_S = 3.0f;   // K2 durasi [ASUMSI]
  const float SHARE_H_MIN  = 0.35f;  // K3 porsi energi horizontal [ASUMSI]
  const float BAND_LO_HZ   = 0.5f;   // K4 pita seismik
  const float BAND_HI_HZ   = 10.0f;
  const float BAND_TOT_HZ  = 45.0f;
  const float SCR_MIN      = 0.7f;   // SCR = daya 0,5–10 Hz / daya 0,5–45 Hz [definisi kelompok]
  const int   KRITERIA_MIN = 3;
}

// ---------- 4. TINGKAT GUNCANGAN (PGA horizontal, g) ----------
namespace Ambang {
  // Batas hasil kalibrasi miniatur kardus (peluang rusak 10% dan 50%, model B1). Jangan dipakai untuk bangunan sungguhan.
  const float PGA_BGN_WASPADA   = 1.402f; // g
  const float PGA_BGN_INSPEKSI  = 1.514f; // g
  // Tingkat guncangan (RINGAN/SEDANG/BESAR) mengikuti batas model di atas; bila model aktif, dipakai batas dari model.
  const float PGA_RINGAN = 0.02f;
  const float PGA_SEDANG = PGA_BGN_WASPADA;
  const float PGA_BESAR  = PGA_BGN_INSPEKSI;

  // Status bangunan
  const float DF_WASPADA_PCT   = 5.0f;   // [ASUMSI] acuan kasar: Goulet dkk. 2015 (~6%)
  const float DF_INSPEKSI_PCT  = 15.0f;  // [ASUMSI]
  const float DF_ANOMALI_NAIK  = -10.0f; // frekuensi naik >10% = bukan kerusakan -> tak valid
  const float DR_RES_PERIKSA_PCT = 0.2f; // dari tabel kelompok
  const float DR_RES_SEGERA_PCT  = 0.5f; // McCormick dkk. 2008 (0,005 rad)
  const float KELAS_PCT[4] = {0.2f, 0.5f, 1.0f, 2.0f};

  // Jendela validitas frekuensi (batasan model)
  const float F_MIN_RASIO = 0.50f;
  const float F_MAX_RASIO = 1.10f;
  const float G_RANGE_MAX = 1.9f;        // MPU6050 diset ±2 g

  // Ambang BAWAAN (cadangan). Dipakai bila model ML belum dimuat dari Firebase (lihat ModelML.h).
  // Bila model aktif, peluang rusak dari model (PGA) menggantikan angka PGA di bawah.
  // PAKAI_DELTA_F=false: perubahan frekuensi diabaikan (frekuensi miniatur pegas tidak stabil).
  // Status hanya dari guncangan (PGA) dan kemiringan permanen (residual).
  const bool  PAKAI_DELTA_F     = false;
  const bool  PAKAI_RESIDUAL    = true;   // true = kemiringan ikut menentukan status. false = status hanya dari PGA
  const bool  PAKAI_GUNCANGAN   = true;
  const float DRIFT_BGN_WASPADA  = 0.5f; // %  hanya dipakai bila sensor B di dasar
  const float DRIFT_BGN_INSPEKSI = 1.0f; // %
}

// ---------- 4b. MODE KALIBRASI (pengumpulan data latih) ----------
namespace Kalibrasi {
  // true: tiap kejadian dicetak sebagai baris "CSV,..." ke Serial Monitor beserta label,
  // dan TIDAK dikirim ke Firebase/Telegram. false: operasi normal untuk dashboard.
  const bool MODE_KALIBRASI = false;
}

// ---------- 4c. MODEL ML (diunduh dari Firebase /Model) ----------
namespace ModelCfg {
  const bool     PAKAI_MODEL   = true;        // false = abaikan model, pakai aturan & angka bawaan
  const char*    PATH_MODEL    = "/Model";    // node Firebase berisi isi model.json
  const uint32_t CEK_MODEL_MS  = 300000;      // cek versi baru tiap 5 menit (juga sekali saat menyala)
}

namespace Notifikasi {
  const bool KIRIM_TELEGRAM = true;           // aktifkan terpisah setelah kanal notifikasi disetujui untuk uji
}

enum StatusBgn : uint8_t { AMAN, WASPADA, PERLU_INSPEKSI, TIDAK_VALID, TIDAK_DIHITUNG };
enum Kerusakan : uint8_t { K_RINGAN_SEKALI, K_RINGAN, K_SEDANG, K_BERAT, K_SANGAT_BERAT };

// ---------- 5. GERBANG VALIDITAS ----------
inline bool lokasiValid(const char* ssidTerhubung) {
  const char* a = ssidTerhubung; const char* b = Bangunan::SSID_LOKASI;
  while (*a && *b && *a == *b) { a++; b++; }
  return *a == '\0' && *b == '\0';
}

inline Kerusakan kelasKerusakan(float driftPuncakPct) {
  for (int i = 0; i < 4; i++)
    if (driftPuncakPct < Ambang::KELAS_PCT[i]) return (Kerusakan)i;
  return K_SANGAT_BERAT;
}

inline StatusBgn statusResidual(float drResPct) {
  if (drResPct >= Ambang::DR_RES_SEGERA_PCT)  return PERLU_INSPEKSI;
  if (drResPct >= Ambang::DR_RES_PERIKSA_PCT) return WASPADA;
  return AMAN;
}

inline StatusBgn statusGuncangan(float pgaH, bool hasDrift, float driftPct) {
  StatusBgn s = AMAN;
  if (pgaH >= Ambang::PGA_BGN_INSPEKSI) s = PERLU_INSPEKSI;
  else if (pgaH >= Ambang::PGA_BGN_WASPADA) s = WASPADA;
  if (hasDrift) {
    if (driftPct >= Ambang::DRIFT_BGN_INSPEKSI) s = PERLU_INSPEKSI;
    else if (driftPct >= Ambang::DRIFT_BGN_WASPADA && s < WASPADA) s = WASPADA;
  }
  return s;
}

inline StatusBgn statusFrekuensi(float dfPct) {
  if (dfPct >= Ambang::DF_INSPEKSI_PCT) return PERLU_INSPEKSI;
  if (dfPct >= Ambang::DF_WASPADA_PCT)  return WASPADA;
  return AMAN;
}
