// PemantauGempa.ino — Sistem Pemantau Getaran Gempa Hunian (Kelompok 9)
// Inti algoritma ada di GempaEngine.h, angka/batasan di BatasanBangunan.h, kredensial di secrets.h.
//
// Pemasangan: MPU6050 A (0x68) = struktur, kolom lt.1 setinggi tengah lantai.
//             MPU6050 B (0x69, AD0=3V3) = CADANGAN (dipasang datar, tidak ikut dihitung).
//               Bila A tidak terdeteksi/gagal baca, B otomatis jadi sensor utama.
//               B baru ikut dihitung (simpangan/dasar) bila SENSOR_B_DI_DASAR = true.
//             Kedua sensor dipasang datar (Z vertikal) dan sumbu X/Y sejajar sumbu bangunan
//             (X = arah lemah, Y = arah kuat). Jaga sensor diam saat boot (kalibrasi).
// Serial 115200: kirim 'B' = rekam baseline, 'C' = hapus baseline.
// Model ML: diunduh dari Firebase /Model, disimpan di NVS, dijalankan di ESP32 (ModelML.h).

#include <Wire.h>
#include <WiFi.h>
#include <WiFiClientSecure.h>
#include <LiquidCrystal_I2C.h>
#include <Firebase_ESP_Client.h>
#include "addons/TokenHelper.h"
#include "addons/RTDBHelper.h"
#include <UniversalTelegramBot.h>
#include <Preferences.h>
#include <time.h>
#include "secrets.h"
#include "BatasanBangunan.h"
#include "GempaEngine.h"      // sudah memuat ModelML.h

// ---------------- Pin & konstanta ----------------
constexpr uint8_t SDA_PIN = 21, SCL_PIN = 22;
constexpr uint8_t GREEN_PIN = 26, YELLOW_PIN = 27, RED_PIN = 14, BUZZER_PIN = 25;
constexpr uint8_t MPU_A_ADDR = 0x68, MPU_B_ADDR = 0x69;
const bool BUZZER_AKTIF = false;                 // false = buzzer pasif (tone), true = aktif (digital)
constexpr float COUNTS_PER_G = 16384.0f;         // ±2 g
constexpr uint32_t SAMPLE_US = 10000;            // 100 Hz
constexpr uint16_t BASELINE_MENIT = 5;          // untuk uji cepat boleh 2–5
constexpr uint16_t BASELINE_WINDOWS = (BASELINE_MENIT * 60UL * 100UL) / 1024UL;

// ---------------- Objek global ----------------
LiquidCrystal_I2C lcd(0x27, 16, 2);
WiFiClientSecure client;
UniversalTelegramBot bot(BOT_TOKEN, client);
FirebaseData fbdo;
FirebaseAuth auth;
FirebaseConfig config;
Preferences prefs;
Preferences prefsModel;                          // NVS khusus model ML

ModelML gModel;                                  // model yang sedang dipakai (dibaca loop utama)
ModelML gModelBaru;                              // model hasil unduhan, menunggu dipasang saat alat IDLE
volatile bool gModelBaruAda = false;
volatile uint32_t gModelVersi = 0;               // dibaca task cloud

GempaEngine eng;                                 // ~50 KB statis

struct Imu { uint8_t addr; bool present; };
Imu imuA = {MPU_A_ADDR, false}, imuB = {MPU_B_ADDR, false};
bool bDipakai = false;                           // true = B ikut dihitung mesin (hanya bila SENSOR_B_DI_DASAR); selain itu B = cadangan
int gVert = 2; float gSign = 1.0f;               // sumbu vertikal hasil kalibrasi (A)

struct CloudMsg { uint8_t type; EventResult r; float f0x, f0y; time_t eventEpoch; };   // type 0 = kejadian, 1 = baseline selesai, 2 = baseline gagal
QueueHandle_t qCloud;

volatile bool baselineReq = false;
volatile uint8_t gStatus = TIDAK_DIHITUNG;       // dibaca task cloud (heartbeat)
volatile bool gBaseAda = false;

uint32_t nextSample = 0;
bool lokasiOK = true;
bool sensorErr = false;
uint8_t ledStatus = AMAN;                        // status yang ditampilkan LED
char infoLine[17] = "";                          // baris 2 LCD pasca-kejadian
uint32_t infoUntil = 0;

// ---------------- Sensor MPU6050 ----------------
bool i2cPresent(uint8_t a) { Wire.beginTransmission(a); return Wire.endTransmission() == 0; }

bool writeReg(uint8_t a, uint8_t reg, uint8_t v) {
  Wire.beginTransmission(a); Wire.write(reg); Wire.write(v);
  return Wire.endTransmission() == 0;
}

bool readRawG(uint8_t a, float g[3]) {
  Wire.beginTransmission(a); Wire.write(0x3B);
  if (Wire.endTransmission(false) != 0) return false;
  if (Wire.requestFrom(a, (uint8_t)6) != 6) return false;
  uint8_t b[6];
  for (int i = 0; i < 6; ++i) b[i] = Wire.read();
  for (int i = 0; i < 3; ++i) g[i] = (int16_t)((b[2 * i] << 8) | b[2 * i + 1]) / COUNTS_PER_G;
  return true;
}

// nyalakan sensor, rata-rata 100 sampel; kembalikan sumbu dominan (vertikal) & tandanya
bool initImu(Imu& s, int& vAxis, float& sign) {
  s.present = false;
  if (!i2cPresent(s.addr)) return false;
  if (!writeReg(s.addr, 0x6B, 0x00)) return false;
  writeReg(s.addr, 0x1A, 0x03);                  // DLPF 44 Hz
  writeReg(s.addr, 0x1C, 0x00);                  // ±2 g
  delay(100);
  double m[3] = {0, 0, 0}; int good = 0;
  for (int i = 0; i < 100; ++i) {
    float g[3];
    if (readRawG(s.addr, g)) { for (int a = 0; a < 3; ++a) m[a] += g[a]; ++good; }
    delay(5);
  }
  if (good < 80) return false;
  for (int a = 0; a < 3; ++a) m[a] /= good;
  vAxis = 0;
  for (int a = 1; a < 3; ++a) if (fabs(m[a]) > fabs(m[vAxis])) vAxis = a;
  sign = m[vAxis] >= 0 ? 1.0f : -1.0f;
  s.present = true;
  return true;
}

void mapAcc(const float g[3], Acc3& o) {
  int h1 = (gVert + 1) % 3, h2 = (gVert + 2) % 3;
  o.x = g[h1]; o.y = g[h2]; o.z = g[gVert] * gSign;       // z ≈ +1 g
}

// ---------------- Output lokal ----------------
void setBuzzer(bool on) {
  static bool last = false;
  if (on == last) return;
  last = on;
  if (BUZZER_AKTIF) digitalWrite(BUZZER_PIN, on ? HIGH : LOW);
  else if (on) tone(BUZZER_PIN, 2200);
  else noTone(BUZZER_PIN);
}

void setLeds(bool g, bool y, bool r) {
  digitalWrite(GREEN_PIN, g); digitalWrite(YELLOW_PIN, y); digitalWrite(RED_PIN, r);
}

void applyLeds() {
  setLeds(ledStatus == AMAN, ledStatus == WASPADA, ledStatus == PERLU_INSPEKSI);
}

// Sedang: putus-putus 5 s. Besar: terus sampai guncangan berhenti. Berjalan walau WiFi mati.
void updateBuzzer() {
  static uint32_t sedangT0 = 0;
  if (eng.state() != GempaEngine::RECORDING) { setBuzzer(false); sedangT0 = 0; return; }
  float pk = eng.peakH();
  if (pk >= batasBesar(&gModel)) setBuzzer(true);
  else if (pk >= batasSedang(&gModel)) {
    if (!sedangT0) sedangT0 = millis();
    setBuzzer(millis() - sedangT0 < 5000 && ((millis() / 250) % 2 == 0));
  } else setBuzzer(false);
}

const char* teksStatus(uint8_t s) {
  switch (s) {
    case AMAN: return "AMAN";
    case WASPADA: return "WASPADA";
    case PERLU_INSPEKSI: return "PERLU INSPEKSI";
    case TIDAK_VALID: return "TIDAK VALID";
    default: return "BELUM DIHITUNG";
  }
}
const char* teksTingkat(uint8_t t) { return t == T_BESAR ? "BESAR" : t == T_SEDANG ? "SEDANG" : t == T_RINGAN ? "RINGAN" : "-"; }
const char* teksKelas(uint8_t k) {
  static const char* n[] = {"<0,2%", "0,2-0,5%", "0,5-1%", "1-2%", ">2%"};
  return n[k > 4 ? 4 : k];
}
const char* alasanTakNilai(const EventResult& r) {
  if (r.clipping) return "sinyal melebihi rentang sensor";
  if (Ambang::PAKAI_DELTA_F) {
    if (!r.hasBaseline) return "baseline belum ada";
    if (!r.freqOk) return "frekuensi tidak valid";
  }
  return "data tidak lengkap";
}

void updateLcd() {
  static uint32_t last = 0;
  if (millis() - last < 250) return;
  last = millis();
  char l0[17], l1[17];
  if (eng.state() == GempaEngine::BASELINE) {
    snprintf(l0, sizeof l0, "REKAM BASELINE  ");
    snprintf(l1, sizeof l1, "%3d%%            ", eng.baselinePct());
  } else if (eng.state() == GempaEngine::RECORDING) {
    snprintf(l0, sizeof l0, "MEREKAM GEMPA   ");
    snprintf(l1, sizeof l1, "PGA %.3f g      ", eng.peakH());
  } else {
    const char* t = (!eng.hasBaseline() && gStatus == TIDAK_DIHITUNG) ? "BASELINE BLM ADA" : teksStatus(gStatus);
    snprintf(l0, sizeof l0, "%-16s", t);
    if (infoUntil && (int32_t)(millis() - infoUntil) < 0) snprintf(l1, sizeof l1, "%-16s", infoLine);
    else { infoUntil = 0; snprintf(l1, sizeof l1, "H%.3f V%+.3f  ", eng.liveH(), eng.liveV()); }
  }
  lcd.setCursor(0, 0); lcd.print(l0);
  lcd.setCursor(0, 1); lcd.print(l1);
}

// ---------------- Mode kalibrasi: label + baris CSV ----------------
char gJenis[16] = "gempa";   // jenis getaran: gempa/langkah/pintu/ketukan/truk/diam ... (tanpa spasi)
int  gKondisi = 0;           // kondisi bangunan: 0 utuh, 1 ringan, 2 sedang, 3 berat
int  gUji = 1;               // nomor uji / sesi / miniatur
char cmdBuf[40]; uint8_t cmdLen = 0;

void printCsvHeader() {
  Serial.println("CSV,uji,jenis,kondisi,isQuake,kriteria,pgaH,pgaV,durasi,shareH,scr,fx,okX,fy,okY,"
                 "dfx,dfy,drift,hasDrift,drRes,hasResidual,hasBase,terpotong,clipping,t_s");
}
void printLabel() { Serial.printf("Label: uji=%d jenis=%s kondisi=%d\n", gUji, gJenis, gKondisi); }

void cetakCsv(const EventResult& r) {
  Serial.printf("CSV,%d,%s,%d,%d,%d,%.4f,%.4f,%.2f,%.3f,%.3f,%.3f,%d,%.3f,%d,%.2f,%.2f,%.4f,%d,%.4f,%d,%d,%d,%d,%lu\n",
                gUji, gJenis, gKondisi, r.isQuake, r.kriteria, r.pgaH, r.pgaV, r.durasi, r.shareH, r.scr,
                r.fx, r.okX, r.fy, r.okY, r.dfx, r.dfy, r.driftPeakPct, r.hasDrift,
                r.drResPct, r.hasResidual, r.hasBaseline, r.terpotong, r.clipping, (unsigned long)(millis() / 1000));
}

// Perintah (akhiri Enter): "j langkah" jenis, "k 2" kondisi, "u 5" nomor uji, "?" lihat label
void prosesPerintah(const char* s) {
  if (s[0] == 'j' && s[1] == ' ') { strncpy(gJenis, s + 2, sizeof gJenis - 1); gJenis[sizeof gJenis - 1] = 0; printLabel(); }
  else if (s[0] == 'k' && s[1] == ' ') { gKondisi = constrain(atoi(s + 2), 0, 3); printLabel(); }
  else if (s[0] == 'u' && s[1] == ' ') { gUji = atoi(s + 2); printLabel(); }
  else if (s[0] == '?') { printLabel(); printCsvHeader(); }
}

// ---------------- Kejadian ----------------
void onEvent(const EventResult& r) {
  Serial.printf("[EVENT] gempa=%d kriteria=%d(%d%d%d%d) PGA_H=%.3f PGA_V=%.3f dur=%.1fs share=%.2f SCR=%.2f\n",
                r.isQuake, r.kriteria, r.c[0], r.c[1], r.c[2], r.c[3], r.pgaH, r.pgaV, r.durasi, r.shareH, r.scr);
  Serial.printf("        fx=%.3f(%d) fy=%.3f(%d) base=%d df=(%.1f,%.1f)%% drift=%d %.3f%% resid=%d %.3f%% status=%s%s\n",
                r.fx, r.okX, r.fy, r.okY, r.hasBaseline, r.dfx, r.dfy, r.hasDrift, r.driftPeakPct,
                r.hasResidual, r.drResPct, teksStatus(r.status), r.terpotong ? " (terpotong)" : "");

  if (Kalibrasi::MODE_KALIBRASI) {                    // rekam data latih: cetak CSV, jangan kirim ke cloud
    cetakCsv(r);
    snprintf(infoLine, sizeof infoLine, "Rekam #%s k%d", gJenis, gKondisi);
    infoUntil = millis() + 4000;
    return;
  }
  if (!r.isQuake) {                                   // getaran non-gempa: tidak mengubah status, tidak dikirim
    snprintf(infoLine, sizeof infoLine, "Bukan gempa %d/4", r.kriteria);
    infoUntil = millis() + 4000;
    return;
  }
  gStatus = r.status;
  if (r.status == AMAN || r.status == WASPADA || r.status == PERLU_INSPEKSI) ledStatus = r.status;
  applyLeds();                                        // TIDAK_VALID / BELUM: LED tetap pada status terakhir
  if (r.freqOk && r.hasBaseline) snprintf(infoLine, sizeof infoLine, "Df%.1f%% DR%.2f%%", fmaxf(r.dfx, r.dfy), r.drResPct);
  else snprintf(infoLine, sizeof infoLine, "%s", r.hasBaseline ? "Frek tdk valid" : "Baseline blm ada");
  infoUntil = millis() + 10000;

  CloudMsg m; m.type = 0; m.r = r; m.f0x = eng.f0x(); m.f0y = eng.f0y(); m.eventEpoch = time(nullptr);
  if (xQueueSend(qCloud, &m, 0) != pdTRUE) Serial.println("Antrean cloud penuh, kejadian tidak dikirim");
}

void kirimStatusBaselineGagal() {
  CloudMsg m; m.type = 2;
  if (xQueueSend(qCloud, &m, 0) != pdTRUE) Serial.println("Antrean cloud penuh, status baseline gagal tidak terkirim");
}

void handleBaseline() {
  if (Bangunan::BASELINE_TETAP) { baselineReq = false; return; }   // baseline tetap: tidak ada perekaman
  if (baselineReq && eng.state() == GempaEngine::IDLE) {
    baselineReq = false;
    if (eng.startBaseline(BASELINE_WINDOWS)) Serial.printf("Rekam baseline %u jendela (~%u menit). Jangan ada aktivitas.\n", BASELINE_WINDOWS, BASELINE_MENIT);
    else {
      Serial.println("Baseline gagal dimulai");
      kirimStatusBaselineGagal();
    }
  }
  auto bs = eng.baselineStatus();
  if (bs == GempaEngine::BS_DONE) {
    prefs.putFloat("f0x", eng.f0x()); prefs.putFloat("f0y", eng.f0y());
    gBaseAda = true; gStatus = AMAN; ledStatus = AMAN; applyLeds();
    Serial.printf("Baseline OK: f0x=%.3f Hz f0y=%.3f Hz\n", eng.f0x(), eng.f0y());
    CloudMsg m; m.type = 1; m.f0x = eng.f0x(); m.f0y = eng.f0y();
    xQueueSend(qCloud, &m, 0);
    eng.ackBaseline();
  } else if (bs == GempaEngine::BS_FAILED || bs == GempaEngine::BS_ABORT) {
    if (bs == GempaEngine::BS_FAILED) {
      Serial.println("Baseline GAGAL: tidak ada puncak frekuensi yang jelas di pita model");
      Serial.printf("  Pita model  : X %.2f-%.2f Hz, Y %.2f-%.2f Hz\n",
                    Ambang::F_MIN_RASIO * Bangunan::F1X, Ambang::F_MAX_RASIO * Bangunan::F1X,
                    Ambang::F_MIN_RASIO * Bangunan::F1Y, Ambang::F_MAX_RASIO * Bangunan::F1Y);
      Serial.printf("  Puncak terkuat 1-45 Hz: X %.2f Hz (%.1fx latar), Y %.2f Hz (%.1fx latar)\n",
                    eng.diagFx(), eng.diagPx(), eng.diagFy(), eng.diagPy());
      Serial.println("  Latar >= 3x = puncak nyata; < 3x = hanya derau (getaran sekitar terlalu lemah)");
    } else Serial.println("Baseline BATAL: ada guncangan");
    snprintf(infoLine, sizeof infoLine, "Baseline gagal"); infoUntil = millis() + 6000;
    kirimStatusBaselineGagal();
    eng.ackBaseline();
  }
}

// ---------------- Model ML: muat dari NVS, pasang model baru ----------------
void cetakModel(const char* asal) {
  Serial.printf("Model ML v%u (%s): deteksi=%d penyebab=%d akibat=%d", (unsigned)gModel.versi, asal,
                gModel.deteksiOk, gModel.penyebabOk, gModel.akibatOk);
  if (gModel.penyebabOk)
    Serial.printf(" | PGA waspada %.3f g, inspeksi %.3f g", gModel.pgaPada(gModel.pWaspada), gModel.pgaPada(gModel.pInspeksi));
  Serial.println();
}

void muatModelDariNvs() {
  if (Kalibrasi::MODE_KALIBRASI || !ModelCfg::PAKAI_MODEL) return;
  String js = prefsModel.getString("json", "");
  if (js.length() && gModel.muat(js.c_str())) { gModelVersi = gModel.versi; cetakModel("memori alat"); }
  else Serial.println("Model ML: belum ada di memori alat, memakai aturan & angka bawaan");
}

// dipanggil dari loop utama saat alat IDLE, supaya model tidak berganti di tengah kejadian
void pasangModelBaru() {
  if (!gModelBaruAda || eng.state() != GempaEngine::IDLE) return;
  gModel = gModelBaru; gModelBaruAda = false; gModelVersi = gModel.versi;
  cetakModel("Firebase");
  snprintf(infoLine, sizeof infoLine, "Model baru v%u", (unsigned)gModel.versi);
  infoUntil = millis() + 5000;
}

// ---------------- Task cloud (core 0): tidak boleh menahan sampling 100 Hz ----------------
bool kirimEvent(const CloudMsg& m, String& eventKey, bool& fbOk, bool& summaryOk, bool& tgOk) {
  const EventResult& r = m.r;
  if (!fbOk) {
    if (Firebase.ready()) {
      FirebaseJson j;
      j.set("PGA_Horizontal", r.pgaH);
      j.set("PGA_Vertikal", r.pgaV);
      j.set("Tingkat_Guncangan", teksTingkat(r.tingkat));
      j.set("Status_Bangunan", teksStatus(r.status));
      j.set("Durasi_s", r.durasi);
      j.set("Frekuensi_X_Hz", r.fx);
      j.set("Frekuensi_Y_Hz", r.fy);
      j.set("Baseline_X_Hz", m.f0x);
      j.set("Baseline_Y_Hz", m.f0y);
      j.set("Delta_F_Persen", fmaxf(r.dfx, r.dfy));
      j.set("Drift_Puncak_Persen", r.driftPeakPct);
      j.set("Drift_Residual_Persen", r.drResPct);
      j.set("Kelas_Kerusakan", r.hasDrift ? teksKelas(r.kelas) : "-");
      j.set("Bangunan_ID", Bangunan::ID);
      j.set("Model_Versi", (int)gModelVersi);
      j.set("Waktu_Epoch", (int)m.eventEpoch);
      bool written;
      if (eventKey.length()) {
        String path = "/RiwayatGempa/";
        path += eventKey;
        written = Firebase.RTDB.setJSON(&fbdo, path, &j);
      } else {
        written = Firebase.RTDB.pushJSON(&fbdo, "/RiwayatGempa", &j);
      }
      if (written && !eventKey.length()) eventKey = fbdo.pushName();
      fbOk = written && eventKey.length();
      if (written && !fbOk) Serial.println("Firebase: event tersimpan tetapi push key kosong; ringkasan penghuni belum dapat ditautkan");
    }
  }
  if (fbOk && !summaryOk && Firebase.ready()) {
    FirebaseJson summary;
    summary.set("Bangunan_ID", Bangunan::ID);
    summary.set("Waktu_Epoch", (int)m.eventEpoch);
    summary.set("Tingkat_Guncangan", teksTingkat(r.tingkat));
    summary.set("Status_Bangunan", teksStatus(r.status));
    String path = "/RingkasanPenghuni/";
    path += eventKey;
    summaryOk = Firebase.RTDB.setJSON(&fbdo, path, &summary);
  }
  if (!tgOk && !Notifikasi::KIRIM_TELEGRAM) tgOk = true;
  if (!tgOk) {
    String p = "⚠️ Gempa Terdeteksi\n\n";
    p += "📊 Tingkat: " + String(teksTingkat(r.tingkat)) + "\n";
    p += "📈 PGA horizontal: " + String(r.pgaH, 3) + " g\n";
    p += "📈 PGA vertikal: " + String(r.pgaV, 3) + " g\n";
    p += "⏱ Durasi: " + String(r.durasi, 1) + " s\n";
    if (r.hasResidual && Ambang::PAKAI_RESIDUAL) p += "📐 Kemiringan permanen: " + String(r.drResPct, 2) + "%\n";
    const char* ikon = r.status == AMAN ? "🟢" : r.status == WASPADA ? "🟡" : r.status == PERLU_INSPEKSI ? "🔴" : "⚪";
    p += "\n" + String(ikon) + " Status bangunan: " + String(teksStatus(r.status));
    if (r.status == TIDAK_VALID || r.status == TIDAK_DIHITUNG) p += " (" + String(alasanTakNilai(r)) + ")";
    p += "\n";
    p += "🏢 " + String(Bangunan::ID) + " | Model v" + String((int)gModelVersi) + "\n";
    p += "Batas model: Waspada >= " + String(batasSedang(&gModel), 3) + " g, Inspeksi >= " + String(batasBesar(&gModel), 3) + " g\n";
    p += "\nIni penapisan awal, bukan pemeriksaan struktur. Mohon periksa bangunan sesuai prosedur.";
    tgOk = bot.sendMessage(CHAT_ID, p, "");
  }
  return fbOk && summaryOk && tgOk;
}

void cekPerintah() {
  if (Bangunan::BASELINE_TETAP || !Firebase.ready()) return;
  if (Firebase.RTDB.getString(&fbdo, "/Perintah/baseline") && fbdo.stringData() == "MINTA") {
    baselineReq = true;
    Firebase.RTDB.setString(&fbdo, "/Perintah/baseline", "PROSES");
  }
}

// Unduh /Model dari Firebase. Dipasang hanya bila isinya sah DAN versinya lebih baru.
void cekModel() {
  if (!Firebase.ready()) return;
  if (!Firebase.RTDB.getJSON(&fbdo, ModelCfg::PATH_MODEL)) { Serial.println("Model ML: gagal membaca /Model"); return; }
  String js = fbdo.jsonString();
  ModelML tmp;
  if (!tmp.muat(js.c_str())) { Serial.println("Model ML: berkas di /Model ditolak (rusak/tidak masuk akal), model lama tetap dipakai"); return; }
  if (tmp.versi <= gModelVersi || gModelBaruAda) return;       // bukan versi lebih baru: diabaikan
  prefsModel.putString("json", js);                            // simpan agar tetap ada saat WiFi putus / alat mati
  gModelBaru = tmp; gModelBaruAda = true;
}

void heartbeat() {
  if (!Firebase.ready()) return;
  FirebaseJson j;
  j.set("Uptime_s", (int)(millis() / 1000));
  j.set("Heartbeat_Epoch", (int)time(nullptr));
  j.set("RSSI", WiFi.RSSI());
  j.set("Status_Bangunan", teksStatus(gStatus));
  j.set("Baseline_Ada", (bool)gBaseAda);
  j.set("Model_Versi", (int)gModelVersi);
  j.set("Bangunan_ID", Bangunan::ID);
  Firebase.RTDB.setJSON(&fbdo, "/StatusPerangkat", &j);
}

void cloudTask(void*) {
  CloudMsg pending; bool has = false, fbOk = false, summaryOk = false, tgOk = false; int tries = 0;
  String eventKey;
  uint32_t lastPoll = 0, lastBeat = 0, retryAt = 0;
  for (;;) {
    if (!has && xQueueReceive(qCloud, &pending, pdMS_TO_TICKS(200)) == pdTRUE) {
      has = true; fbOk = summaryOk = tgOk = false; eventKey = ""; tries = 0; retryAt = 0;
    }
    uint32_t now = millis();
    bool online = WiFi.status() == WL_CONNECTED;
    if (has && online && (int32_t)(now - retryAt) >= 0) {
      bool done;
      if (pending.type == 0) done = kirimEvent(pending, eventKey, fbOk, summaryOk, tgOk);
      else if (pending.type == 1) {
        FirebaseJson j; j.set("f0x", pending.f0x); j.set("f0y", pending.f0y);
        done = Firebase.ready() && Firebase.RTDB.setJSON(&fbdo, "/Baseline", &j);
        if (done) Firebase.RTDB.setString(&fbdo, "/Perintah/baseline", "SELESAI");
      } else {
        done = Firebase.ready() && Firebase.RTDB.setString(&fbdo, "/Perintah/baseline", "GAGAL");
      }
      if (done || ++tries >= 5) has = false;  // gagal 5x: buang (hindari antrean macet)
      else retryAt = now + 5000;
    }
    if (online && now - lastPoll >= 5000) { lastPoll = now; cekPerintah(); }
    {
      static uint32_t lastModel = 0; static bool modelPertama = true;
      if (online && !Kalibrasi::MODE_KALIBRASI && ModelCfg::PAKAI_MODEL && Firebase.ready() &&
          (modelPertama || now - lastModel >= ModelCfg::CEK_MODEL_MS)) {
        modelPertama = false; lastModel = now; cekModel();
      }
    }
    if (online && Firebase.ready() && (lastBeat == 0 || now - lastBeat >= 10000)) {
      lastBeat = now;
      heartbeat();
    }
    vTaskDelay(pdMS_TO_TICKS(20));
  }
}

// ---------------- setup / loop ----------------
void setup() {
  Serial.begin(115200);
  pinMode(GREEN_PIN, OUTPUT); pinMode(YELLOW_PIN, OUTPUT); pinMode(RED_PIN, OUTPUT); pinMode(BUZZER_PIN, OUTPUT);
  setLeds(true, true, true); delay(1000); applyLeds();

  Wire.begin(SDA_PIN, SCL_PIN); Wire.setClock(400000);
  lcd.init(); lcd.backlight();
  lcd.setCursor(0, 0); lcd.print("Koneksi WiFi...");

  WiFi.mode(WIFI_STA);
  WiFi.setAutoReconnect(true);
  WiFi.begin(WIFI_SSID, WIFI_PASSWORD);
  client.setInsecure();
  uint32_t t0 = millis();
  while (WiFi.status() != WL_CONNECTED && millis() - t0 < 15000) { delay(500); Serial.print("."); }
  lcd.clear();
  if (WiFi.status() == WL_CONNECTED) {
    lcd.print("WiFi Connected!");
    // Batasan lokasi: tersambung tapi bukan jaringan lokasi terdaftar -> kunci.
    // Offline saat boot: lokasi tak bisa dinilai, alarm lokal tetap jalan.
    lokasiOK = lokasiValid(WiFi.SSID().c_str());
    configTime(7 * 3600, 0, "pool.ntp.org", "time.google.com");
  } else {
    lcd.print("WiFi Gagal");
    Serial.println("\nWiFi gagal, lanjut offline");
  }

  config.database_url = FIREBASE_HOST;
  config.signer.tokens.legacy_token = FIREBASE_AUTH;
  Firebase.begin(&config, &auth);
  Firebase.reconnectWiFi(true);

  // Kalibrasi sensor (jaga diam)
  int vA = 2; float sA = 1;
  if (initImu(imuA, vA, sA)) { gVert = vA; gSign = sA; }
  else {
    Serial.println("WARNING: MPU6050 A tidak terdeteksi!");
    int vB0 = 2; float sB0 = 1;
    if (initImu(imuB, vB0, sB0)) {               // cadangan: B naik jadi sensor utama
      imuA.addr = MPU_B_ADDR; imuA.present = true; gVert = vB0; gSign = sB0; imuB.present = false;
      Serial.println(">> Sensor B (0x69) dipakai sebagai sensor UTAMA (A rusak/tidak ada)");
    }
  }
  if (imuA.present && imuA.addr == MPU_A_ADDR) {
    int vB = 2; float sB = 1;
    if (initImu(imuB, vB, sB) && vB != gVert) {
      Serial.println("WARNING: sumbu vertikal B beda dengan A -> sensor B dinonaktifkan (pasang sejajar)");
      imuB.present = false;
    }
  }
  Serial.printf("Sensor A=%d B=%d, sumbu vertikal=%d\n", imuA.present, imuB.present, gVert);

  // B tetap hidup sebagai CADANGAN (imuB.present), tapi hanya ikut dihitung bila SENSOR_B_DI_DASAR
  bDipakai = imuB.present && Bangunan::SENSOR_B_DI_DASAR;
  eng.begin(bDipakai);
  prefs.begin("gempa", false);
  prefsModel.begin("modelml", false);
  muatModelDariNvs();
  if (!Kalibrasi::MODE_KALIBRASI && ModelCfg::PAKAI_MODEL) eng.setModel(&gModel);   // mode kalibrasi: aturan bawaan, supaya kolom isQuake tetap pembanding
  if (Bangunan::BASELINE_TETAP) eng.setBaseline(Bangunan::F1X, Bangunan::F1Y);
  else eng.setBaseline(prefs.getFloat("f0x", 0), prefs.getFloat("f0y", 0));
  Serial.printf("Baseline %s: f0x=%.2f Hz f0y=%.2f Hz | sensor B dipakai=%d, cadangan siaga=%d\n",
                Bangunan::BASELINE_TETAP ? "tetap (dari header)" : "tersimpan", eng.f0x(), eng.f0y(), bDipakai, imuB.present && !bDipakai);
  gBaseAda = eng.hasBaseline();
  gStatus = gBaseAda ? AMAN : TIDAK_DIHITUNG;

  qCloud = xQueueCreate(6, sizeof(CloudMsg));
  if (WiFi.status() == WL_CONNECTED)
    bot.sendMessage(CHAT_ID, "🤖 Bot Pemantau Gempa Hunian Kelompok 9 Aktif dan Siaga!", "");
  xTaskCreatePinnedToCore(cloudTask, "cloud", 20480, nullptr, 0, nullptr, 0);   // prioritas 0 = setara IDLE, agar TLS tidak membuat watchdog reset

  delay(1500);
  lcd.clear();
  if (Kalibrasi::MODE_KALIBRASI) {
    Serial.println("=== MODE KALIBRASI: data tidak dikirim ke cloud ===");
    Serial.println("Perintah (akhiri Enter): j <jenis> | k <0-3> | u <nomor> | ?");
    printLabel(); printCsvHeader();
  }
  nextSample = micros();
}

void loop() {
  // perintah serial
  while (Serial.available()) {
    char c = Serial.read();
    if (Kalibrasi::MODE_KALIBRASI && (cmdLen > 0 || c == 'j' || c == 'k' || c == 'u' || c == '?')) {
      if (c == '\n' || c == '\r') { cmdBuf[cmdLen] = 0; if (cmdLen) prosesPerintah(cmdBuf); cmdLen = 0; }
      else if (cmdLen < sizeof cmdBuf - 1) cmdBuf[cmdLen++] = c;
      continue;
    }
    if (c == 'B') baselineReq = true;
    else if (c == 'C' && !Bangunan::BASELINE_TETAP) { eng.clearBaseline(); prefs.remove("f0x"); prefs.remove("f0y"); gBaseAda = false; gStatus = TIDAK_DIHITUNG; Serial.println("Baseline dihapus"); }
  }

  uint32_t now = micros();
  if ((int32_t)(now - nextSample) < 0) return;
  nextSample += SAMPLE_US;
  if ((int32_t)(now - nextSample) > 5 * (int32_t)SAMPLE_US) nextSample = now + SAMPLE_US;   // jangan "ngebut"

  // ---- Gerbang batasan: lokasi & sensor ----
  if (!lokasiOK) {
    static uint32_t lastMsg = 0;
    if (millis() - lastMsg >= 1000) {
      lastMsg = millis();
      lcd.setCursor(0, 0); lcd.print("LUAR LOKASI     ");
      lcd.setCursor(0, 1); lcd.print("Tidak dinilai   ");
    }
    return;
  }
  if (!imuA.present) sensorErr = true;

  // ---- Baca sensor (sampel gagal dilewati, bukan dianggap 0) ----
  static uint16_t gagal = 0; static bool wasErr = false;
  float gA[3], gB[3]; Acc3 A = {0, 0, 1}, B = {0, 0, 1}; bool okA = false, okB = false;
  if (imuA.present && readRawG(imuA.addr, gA)) { mapAcc(gA, A); okA = true; }
  if (okA && bDipakai && readRawG(imuB.addr, gB)) { mapAcc(gB, B); okB = true; }
  bool okAll = okA && (!bDipakai || okB);        // A dan B harus berpasangan
  if (imuA.present) {
    if (okAll) { gagal = 0; sensorErr = false; }
    else if (++gagal >= 50) {
      float t[3];
      if (!bDipakai && imuB.present && imuA.addr == MPU_A_ADDR && readRawG(MPU_B_ADDR, t)) {   // A mati -> pindah ke cadangan B
        imuA.addr = MPU_B_ADDR; imuB.present = false; gagal = 0;
        Serial.println(">> Sensor A gagal baca, pindah ke sensor cadangan B (0x69)");
      } else sensorErr = true;
    }
  }
  if (sensorErr) {                                   // SENSOR_ERROR: tiga LED berkedip
    static uint32_t lastBlink = 0; static bool on = false;
    if (millis() - lastBlink >= 500) {
      lastBlink = millis(); on = !on;
      setLeds(on, on, on);
      lcd.setCursor(0, 0); lcd.print("SENSOR ERROR    ");
    }
    wasErr = true;
    return;
  }
  if (wasErr) { wasErr = false; applyLeds(); }
  if (!okAll) return;

  // ---- Algoritma ----
  EventResult r;
  if (eng.push(A, okB ? &B : nullptr, r)) onEvent(r);

  handleBaseline();
  pasangModelBaru();
  updateBuzzer();
  updateLcd();
}
