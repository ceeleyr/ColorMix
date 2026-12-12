/*
 * ColorMixer 3-Loop Independent PI (Subtractive Acrylic Control) + Load Cell HX711
 *
 * Fisika Pencampuran Cat Akrilik (Subtractive):
 *   - Tiap cat menurunkan pantulan R, G, B dengan porsi berbeda (tabel ABSORB, hasil ukur).
 *   - Tiap putaran dihitung kombinasi cat yang paling mendekatkan warna ke target.
 *     Pompa yang tidak membuat warna lebih dekat tidak dinyalakan.
 *   - Jeda 1.5 detik setelah tiap pompa menyala agar cat akrilik teraduk merata.
 *   - Auto-kalibrasi putih di awal tiap order: wadah harus berisi cat PUTIH saja sebelum mulai.
 *   - Order dengan "cont": true melanjutkan campuran yang sudah ada: tanpa kalibrasi, pakai acuan putih terakhir.
 *
 * Board  : ESP32S3 Dev Module, Arduino-ESP32 core 3.x (pakai ledcAttach)
 * Library: PubSubClient, ArduinoJson 7.x, Adafruit TCS34725, HX711
 */

#include <WiFi.h>
#include <Preferences.h>
#include <PubSubClient.h>
#include <ArduinoJson.h>
#include <Wire.h>
#include <Adafruit_TCS34725.h>
#include "HX711.h"

// --- 0. KONFIGURASI WIFI & MQTT ---
const char* WIFI_SSID = "Bc";
const char* WIFI_PASS = "xmug7356";
const char* MQTT_HOST = "broker.emqx.io";       // broker publik, di-bridge ke laptop dashboard

const uint16_t MQTT_PORT = 1883;
const char* DEVICE_ID = "colormix-esp-q7x4k9";  // client id harus unik di broker publik

#define TOPIC_PREFIX "cm-q7x4k9/"               // harus sama dengan prefix di mosquitto.conf
const char* T_ORDER  = TOPIC_PREFIX "colormix/order";
const char* T_CMD    = TOPIC_PREFIX "colormix/cmd";
const char* T_STATUS = TOPIC_PREFIX "colormix/status";
const char* T_TELE   = TOPIC_PREFIX "colormix/telemetry";
const char* LWT_MSG  = "{\"device\":\"colormix-esp-q7x4k9\",\"state\":\"offline\"}";

// --- 1. KONFIGURASI PIN HARDWARE (ESP32-S3) ---
const int I2C_SDA = 9;
const int I2C_SCL = 8;

const int pumpRedPin    = 4;  // GPIO 4  - Pompa Merah (MOSFET)
const int mixerPin      = 17; // GPIO 17 - DC Motor Mixer (MOSFET)
const int pumpBluePin   = 6;  // GPIO 6  - Pompa Biru (MOSFET)
const int pumpGreenPin  = 7;  // GPIO 7  - Pompa Hijau (MOSFET)

// Pin HX711 Load Cell
const int LOADCELL_DOUT_PIN = 12;
const int LOADCELL_SCK_PIN  = 11;

// --- 2. KONFIGURASI PWM & PULSA POMPA / MIXER (20 kHz Anti-Dengung) ---
const int pwmFreq       = 20000; // 20 kHz
const int pwmResolution = 8;     // 8-bit (0 - 255)
const int PUMP_PWM      = 220;   // Daya PWM stabil pemicuan AOD4184
const int MIXER_PWM     = 255;   // Daya PWM DC Motor Mixer (0 - 255)

// Batas Fisik Durasi Pulsa & Jeda Antar-Pompa (ms)
// Catatan: kalau warna kebablasan, naikkan PUMP_DELAY_MS ke 2000-2500 dulu, baru turunkan Kp ke 2.0
const int MIN_PULSE_MS              = 40;   // Pulsa minimal agar dinamo berputar
const int MAX_PULSE_MS              = 400;  // Pulsa maksimal per siklus agar tidak overshoot
const unsigned long PUMP_DELAY_MS   = 1500; // Jeda 1.5 detik setiap kali sebuah pompa menyala

// --- 3. KONFIGURASI LOAD CELL (GRAM) ---
HX711 scale;
float calibration_factor = -1011.0; // Sesuaikan dengan hasil kalibrasi load cell Anda
float currentWeight      = 0.0;

// --- 4. KALIBRASI WHITE BALANCE PER-CHANNEL ---
// Nilai referensi (raw sensor saat melihat cat putih). Dipakai untuk menilai wajar/tidaknya auto-kalibrasi.
const int WHITE_R = 1690;
const int WHITE_G = 1786;
const int WHITE_B = 1038;

// Nilai putih yang benar-benar dipakai: diukur ulang otomatis di awal tiap order
int whiteR = WHITE_R;
int whiteG = WHITE_G;
int whiteB = WHITE_B;
bool whiteSaved = false; // true = ada hasil kalibrasi yang tersimpan di flash
Preferences prefs;

const unsigned long CAL_SETTLE_MS = 2000; // Aduk dulu 2 detik sebelum putih diukur
const int   CAL_SAMPLES   = 20;           // Jumlah sampel yang dirata-rata
const float CAL_MIN_RATIO = 0.30;         // < 30% referensi  -> terlalu gelap, bukan cat putih
const float CAL_MAX_RATIO = 4.00;         // > 400% referensi -> silau / sensor bermasalah
const float CAL_MAX_TINT  = 0.25;         // Beda antar-channel > 25% -> cat berwarna, bukan putih

// --- 5. TARGET WARNA RGB (diisi dari order MQTT) ---
int targetR = 0;
int targetG = 0;
int targetB = 0;

// --- 6. SENSOR & FILTER MEDIAN ---
Adafruit_TCS34725 tcs = Adafruit_TCS34725(TCS34725_INTEGRATIONTIME_24MS, TCS34725_GAIN_4X);
const unsigned long TELEMETRY_MS = 500;
const unsigned long STATUS_MS    = 2000;

const int MEDIAN_N     = 5; // Median dari 5 bacaan baru tiap putaran (buang glitch optik)
const int DONE_CONFIRM = 5; // Error <= toleransi 5 siklus berturut-turut per pompa

// --- 7. KONTROLER PI INDEPENDEN UNTUK SETIAP POMPA (Output: 40 - 400 ms) ---
struct PIController {
  const char* name;
  int pin;
  double Kp;
  double Ki;
  double tolerance;        // Batas toleransi error mandiri pompa ini
  int confirmTarget;       // Jumlah konfirmasi berturut-turut untuk selesai
  double errSum;
  unsigned long lastTime;
  int doneCount;
  double currentErr;
  double pulseMs;
  unsigned long doseMs;    // Total lama nyala pompa selama order ini (untuk deteksi pompa macet di dashboard)
};

// Tuning Kp, Ki, dan Toleransi mandiri untuk tiap pompa (disesuaikan untuk pigmen akrilik):
PIController piRed   = { "RED",   pumpRedPin,   3.00, 0.12, 7.0, DONE_CONFIRM, 0, 0, 0, 0, 0, 0 };
PIController piGreen = { "GREEN", pumpGreenPin, 3.00, 0.12, 7.0, DONE_CONFIRM, 0, 0, 0, 0, 0, 0 };
PIController piBlue  = { "BLUE",  pumpBluePin,  3.00, 0.12, 7.0, DONE_CONFIRM, 0, 0, 0, 0, 0, 0 };

// Porsi penurunan {R, G, B} oleh tiap cat, relatif ke channel yang paling diserap (= 1.00).
// Merah & biru: dihitung dari data mixing 12 Des 2026. Hijau: masih PERKIRAAN, belum terukur dengan baik.
// Ganti cat -> ukur ulang: jalankan satu pompa saja dari cat putih, catat turunnya R, G, B, bagi dengan yang terbesar.
const double ABSORB[3][3] = {
  { 0.27, 1.00, 0.84 },  // cat merah (terukur)
  { 1.00, 0.50, 0.60 },  // cat hijau (perkiraan, data belum konsisten)
  { 1.00, 0.37, 0.23 },  // cat biru (terukur)
};

// --- 8. STATE ---
enum MixState { ST_IDLE, ST_CALIBRATE, ST_MIXING, ST_POST_MIX, ST_DONE, ST_ERROR };
MixState state = ST_IDLE;
bool sensorOk = false;
int activePumpPin = -1; // Melacak pompa yang sedang giliran menyala/jeda

String orderId = "";
unsigned long calStart = 0;
uint32_t calSumR = 0, calSumG = 0, calSumB = 0;
int calCount = 0;
bool continueMix = false; // true = lanjutkan campuran lama, lewati kalibrasi putih

unsigned long targetReachedTime = 0;
unsigned long doneAt = 0;
unsigned long lastTele = 0, lastStatus = 0;
double startDist = -1, lastDist = 0;
int progress = 0;
int lastR = 0, lastG = 0, lastB = 0;
double pumpErr[3] = { 0, 0, 0 }; // error terakhir pompa merah, hijau, biru

WiFiClient net;
PubSubClient mqtt(net);

// Forward declaration
void maintainNetwork();
void publishTelemetry();
void publishStatus(const char* error = nullptr);

// ===================== LOAD CELL HELPER =====================
float readWeightGrams(int samples = 3) {
  if (scale.is_ready()) {
    float w = scale.get_units(samples);
    if (w < 0.0f && w > -0.5f) w = 0.0f; // Redam noise kecil di sekitar 0 gram
    currentWeight = w;
  }
  return currentWeight;
}

// ===================== MIXER MOSFET HELPER =====================
void setMixer(bool on) {
  ledcWrite(mixerPin, on ? MIXER_PWM : 0);
}

// ===================== MQTT =====================
// true selama ada order yang sedang dikerjakan (kalibrasi, mixing, atau aduk akhir)
bool isBusy() {
  return state == ST_CALIBRATE || state == ST_MIXING || state == ST_POST_MIX;
}

const char* stateName() {
  switch (state) {
    case ST_CALIBRATE:
    case ST_MIXING:
    case ST_POST_MIX: return "mixing";
    case ST_DONE:     return "done";
    case ST_ERROR:    return "error";
    default:          return "idle";
  }
}

const char* stepName() {
  if (state == ST_CALIBRATE) return continueMix ? "stir" : "calibrate";
  if (state == ST_POST_MIX) return "post_mix";
  if (state != ST_MIXING)   return "";
  if (activePumpPin == pumpRedPin)   return "red";
  if (activePumpPin == pumpGreenPin) return "green";
  if (activePumpPin == pumpBluePin)  return "blue";
  if (piRed.pulseMs <= 0 && piGreen.pulseMs <= 0 && piBlue.pulseMs <= 0) return "";
  if (piRed.pulseMs >= piGreen.pulseMs && piRed.pulseMs >= piBlue.pulseMs) return "red";
  if (piGreen.pulseMs >= piBlue.pulseMs) return "green";
  return "blue";
}

void publishStatus(const char* error) {
  if (!mqtt.connected()) return;
  JsonDocument d;
  d["device"]   = DEVICE_ID;
  d["state"]    = stateName();
  d["order"]    = orderId;
  d["progress"] = progress;
  d["step"]     = stepName();
  d["weight"]   = round(currentWeight * 10.0) / 10.0;
  d["rssi"]     = WiFi.RSSI();
  JsonArray white = d["white"].to<JsonArray>(); // nilai putih (raw) yang sedang dipakai
  white.add(whiteR); white.add(whiteG); white.add(whiteB);
  if (error) d["error"] = error;
  char buf[420];
  size_t n = serializeJson(d, buf, sizeof(buf));
  mqtt.publish(T_STATUS, (const uint8_t*)buf, n, true);
  lastStatus = millis();
}

void publishTelemetry() {
  if (!mqtt.connected()) return;
  JsonDocument d;
  d["order"] = orderId;
  d["phase"] = (state == ST_POST_MIX) ? "post_mix" : "pi_pulse";
  d["tr"] = targetR; d["tg"] = targetG; d["tb"] = targetB;
  d["mr"] = lastR;   d["mg"] = lastG;   d["mb"] = lastB;
  d["er"] = round(pumpErr[0] * 10.0) / 10.0; d["eg"] = round(pumpErr[1] * 10.0) / 10.0; d["eb"] = round(pumpErr[2] * 10.0) / 10.0;
  d["ur"] = (int)piRed.pulseMs; d["ug"] = (int)piGreen.pulseMs; d["ub"] = (int)piBlue.pulseMs;
  d["dr"] = piRed.doseMs; d["dg"] = piGreen.doseMs; d["db"] = piBlue.doseMs; // total nyala (ms)
  d["wt"] = round(currentWeight * 10.0) / 10.0;
  d["err"] = lastDist;
  char buf[440];
  size_t n = serializeJson(d, buf, sizeof(buf));
  mqtt.publish(T_TELE, (const uint8_t*)buf, n, false);
}

void setState(MixState s, const char* error = nullptr) {
  state = s;
  if (s == ST_DONE) doneAt = millis();

  if (isBusy()) {
    setMixer(true);
  } else {
    activePumpPin = -1;
    setMixer(false);
  }

  publishStatus(error);
}

// ===================== FILTER MEDIAN =====================
int medianOf(const int* src, int n) {
  int a[MEDIAN_N];
  for (int i = 0; i < n; i++) a[i] = src[i];
  for (int i = 1; i < n; i++) {
    int v = a[i], j = i - 1;
    while (j >= 0 && a[j] > v) { a[j + 1] = a[j]; j--; }
    a[j + 1] = v;
  }
  return a[n / 2];
}

// ===================== KALKULASI ERROR PER POMPA (CAT AKRILIK) =====================
// Mencari jumlah cat a[merah, hijau, biru] >= 0 yang membuat sisa selisih ke target sekecil mungkin:
//   minimalkan | excess - (a[0]*ABSORB[0] + a[1]*ABSORB[1] + a[2]*ABSORB[2]) |
// Satuan a[] = penurunan RGB di channel yang paling diserap cat itu. Cat tidak bisa disedot balik, jadi a >= 0.
// Kalau tidak ada cat yang bisa mendekatkan warna lagi, semua a = 0 dan pompa berhenti.
void computePumpErrors(const int cur[3], const int tgt[3], double a[3]) {
  double H[3][3], q[3];
  for (int i = 0; i < 3; i++) {
    a[i] = 0;
    q[i] = 0;
    for (int c = 0; c < 3; c++) q[i] += ABSORB[i][c] * (cur[c] - tgt[c]);
    for (int j = 0; j < 3; j++) {
      H[i][j] = 0;
      for (int c = 0; c < 3; c++) H[i][j] += ABSORB[i][c] * ABSORB[j][c];
    }
  }
  for (int iter = 0; iter < 200; iter++) {
    for (int i = 0; i < 3; i++) {
      double v = q[i];
      for (int j = 0; j < 3; j++) if (j != i) v -= H[i][j] * a[j];
      a[i] = max(0.0, v / H[i][i]);
    }
  }
}

// Fungsi PI mandiri untuk 1 pompa (mengembalikan true jika pompa ini sudah selesai)
bool updatePumpPI(PIController &pi, double error) {
  unsigned long now = millis();
  pi.currentErr = error;

  // 1. Cek apakah pompa ini sudah masuk batas toleransinya sendiri
  if (error <= pi.tolerance) {
    pi.errSum   = 0;
    pi.lastTime = now;
    pi.pulseMs  = 0;
    if (pi.doneCount < pi.confirmTarget) pi.doneCount++;
    return (pi.doneCount >= pi.confirmTarget);
  }

  // Belum tercapai -> reset konfirmasi selesai khusus pompa ini
  pi.doneCount = 0;

  if (pi.lastTime == 0) {
    pi.lastTime = now;
    pi.pulseMs  = 0;
    return false;
  }

  double dt = (double)(now - pi.lastTime) / 1000.0; // dt dalam detik
  if (dt <= 0) return false;

  // 2. Akumulasi Integral + Anti-Windup Clamping mandiri
  pi.errSum += (error * dt);
  if (pi.Ki > 0) {
    double maxIntegral = MAX_PULSE_MS / pi.Ki;
    pi.errSum = constrain(pi.errSum, 0.0, maxIntegral);
  }

  // 3. Hitung Output PI (Proportional + Integral)
  double P_out = pi.Kp * error;
  double I_out = pi.Ki * pi.errSum;
  double rawPulse = P_out + I_out;

  // 4. Pembatasan Pulsa Fisik Pompa (40 - 400 ms)
  pi.pulseMs  = constrain(rawPulse, (double)MIN_PULSE_MS, (double)MAX_PULSE_MS);
  pi.lastTime = now;

  return false;
}

// Menunggu selama jeda antar-pompa sambil tetap menjaga MQTT & responsif terhadap cmd "stop"
void waitBetweenPumps(unsigned long durationMs) {
  unsigned long start = millis();
  while (millis() - start < durationMs) {
    maintainNetwork();
    if (state != ST_MIXING) return; // Langsung keluar jika user menekan STOP
    if (millis() - lastTele >= TELEMETRY_MS) {
      lastTele = millis();
      readWeightGrams(2);
      publishTelemetry();
    }
    if (millis() - lastStatus >= STATUS_MS) {
      publishStatus();
    }
    delay(20);
  }
}

void firePumpPulse(int pin, int durationMs) {
  if (durationMs <= 0 || state != ST_MIXING) return;

  activePumpPin = pin;

  ledcWrite(pin, 240); // Kick-start 15 ms agar dinamo bebas stalling
  delay(15);

  ledcWrite(pin, PUMP_PWM);
  delay(durationMs);

  ledcWrite(pin, 0);

  // Jeda 1.5 detik setelah pompa menyala agar tetesan cat teraduk & pompa tidak menyala bersamaan
  waitBetweenPumps(PUMP_DELAY_MS);
  activePumpPin = -1;
}

void runPump(PIController &pi) {
  if (pi.pulseMs <= 0 || state != ST_MIXING) return;
  pi.doseMs += (unsigned long)pi.pulseMs;
  firePumpPulse(pi.pin, (int)pi.pulseMs);
}

void writePumpsOff() {
  ledcWrite(pumpRedPin, 0);
  ledcWrite(pumpGreenPin, 0);
  ledcWrite(pumpBluePin, 0);
}

void resetPI(PIController &pi) {
  pi.errSum     = 0;
  pi.lastTime   = 0;
  pi.doneCount  = 0;
  pi.currentErr = 0;
  pi.pulseMs    = 0;
}

void stopAll() {
  activePumpPin = -1;
  resetPI(piRed);
  resetPI(piGreen);
  resetPI(piBlue);
  writePumpsOff();
  setMixer(false);
}

void startMixing(const char* id, int r, int g, int b, bool cont) {
  targetR = constrain(r, 0, 255);
  targetG = constrain(g, 0, 255);
  targetB = constrain(b, 0, 255);
  orderId = id;
  continueMix = cont;

  resetPI(piRed);
  resetPI(piGreen);
  resetPI(piBlue);

  piRed.doseMs = piGreen.doseMs = piBlue.doseMs = 0;

  startDist = -1;
  progress = 0;
  targetReachedTime = 0;

  float w = readWeightGrams(5);
  calStart = millis();
  calSumR = calSumG = calSumB = 0;
  calCount = 0;

  Serial.printf("ORDER %s -> berat awal %.1fg, target RGB(%d,%d,%d). %s\n",
                id, w, targetR, targetG, targetB,
                cont ? "Lanjut dengan acuan putih terakhir..." : "Kalibrasi putih dulu...");
  setState(ST_CALIBRATE);
}

// ===================== AUTO-KALIBRASI PUTIH =====================
// Dipanggil berulang dari loop() selama ST_CALIBRATE. Pompa belum boleh menyala di fase ini.
// Berhasil -> ST_MIXING. Bacaan tidak wajar -> ST_ERROR + alasan, nilai putih lama tidak diubah.
void runWhiteCalibration() {
  if (millis() - lastStatus >= STATUS_MS) publishStatus();
  if (millis() - calStart < CAL_SETTLE_MS) return;

  // Melanjutkan campuran lama: cukup diaduk, acuan putih terakhir tetap dipakai
  if (continueMix) {
    Serial.printf("Lanjut mixing, acuan putih %d/%d/%d\n", whiteR, whiteG, whiteB);
    setState(ST_MIXING);
    return;
  }

  uint16_t r, g, b, c;
  tcs.getRawData(&r, &g, &b, &c);
  calSumR += r; calSumG += g; calSumB += b;
  if (++calCount < CAL_SAMPLES) return;

  int avgR = calSumR / CAL_SAMPLES;
  int avgG = calSumG / CAL_SAMPLES;
  int avgB = calSumB / CAL_SAMPLES;

  // Bandingkan dengan referensi: putih asli boleh lebih terang/redup, tapi harus seimbang antar-channel
  float ratioR = (float)avgR / WHITE_R;
  float ratioG = (float)avgG / WHITE_G;
  float ratioB = (float)avgB / WHITE_B;
  float lo = min(ratioR, min(ratioG, ratioB));
  float hi = max(ratioR, max(ratioG, ratioB));
  Serial.printf("Kalibrasi putih: raw %d/%d/%d (%.0f%%/%.0f%%/%.0f%% dari referensi)\n",
                avgR, avgG, avgB, ratioR * 100, ratioG * 100, ratioB * 100);

  const char* fail = nullptr;
  if (lo < CAL_MIN_RATIO)                fail = "kalibrasi putih gagal: terlalu gelap, cek cat putih di wadah dan LED sensor";
  else if (hi > CAL_MAX_RATIO)           fail = "kalibrasi putih gagal: terlalu terang, cek pantulan cahaya atau kabel sensor";
  else if ((hi - lo) / hi > CAL_MAX_TINT) fail = "kalibrasi putih gagal: isi wadah berwarna, ganti dengan cat putih baru";

  if (fail) {
    Serial.println(fail);
    stopAll();
    setState(ST_ERROR, fail);
    return;
  }

  whiteR = avgR; whiteG = avgG; whiteB = avgB;
  prefs.putInt("wr", whiteR);
  prefs.putInt("wg", whiteG);
  prefs.putInt("wb", whiteB);
  whiteSaved = true;
  Serial.println("Kalibrasi putih OK, mulai Subtractive 3-PI [Jeda 1.5s/pompa]");
  setState(ST_MIXING);
}

void onMessage(char* topic, byte* payload, unsigned int len) {
  JsonDocument doc;
  if (deserializeJson(doc, payload, len)) {
    Serial.println("MQTT: JSON tidak valid");
    return;
  }

  if (strcmp(topic, T_CMD) == 0) {
    const char* cmd = doc["cmd"] | "";
    if (strcmp(cmd, "stop") == 0) {
      Serial.println("CMD stop [Mixer & Pumps OFF]");
      stopAll();
      setState(ST_IDLE, "stopped");
    } else if (strcmp(cmd, "tare") == 0) {
      if (state == ST_IDLE || state == ST_DONE || state == ST_ERROR) {
        scale.tare();
        currentWeight = 0.0;
        Serial.println("CMD tare -> Load cell di-reset ke 0.0g");
        publishStatus();
      }
    }
    return;
  }

  if (strcmp(topic, T_ORDER) == 0) {
    if (isBusy()) {
      publishStatus("busy");
      return;
    }
    if (!sensorOk) {
      setState(ST_ERROR, "sensor TCS34725 tidak terdeteksi");
      return;
    }
    bool cont = doc["cont"] | false;
    if (cont && !whiteSaved) {
      setState(ST_ERROR, "belum ada kalibrasi putih tersimpan, mulai order baru dengan cat putih dulu");
      return;
    }
    startMixing(doc["id"] | "", doc["r"] | 0, doc["g"] | 0, doc["b"] | 0, cont);
  }
}

void maintainNetwork() {
  if (WiFi.status() != WL_CONNECTED) return;

  if (!mqtt.connected()) {
    static unsigned long lastTry = 0;
    if (lastTry != 0 && millis() - lastTry < 5000) return;
    lastTry = millis();

    writePumpsOff();
    if (!isBusy()) {
      setMixer(false);
    }

    Serial.printf("MQTT connecting to %s:%d...\n", MQTT_HOST, MQTT_PORT);
    if (mqtt.connect(DEVICE_ID, nullptr, nullptr, T_STATUS, 1, true, LWT_MSG)) {
      mqtt.subscribe(T_ORDER, 1);
      mqtt.subscribe(T_CMD, 1);
      Serial.println("MQTT OK");
      publishStatus(sensorOk ? nullptr : "sensor TCS34725 tidak terdeteksi");
    } else {
      Serial.printf("MQTT gagal rc=%d, coba lagi 5 s\n", mqtt.state());
    }
    return;
  }
  mqtt.loop();
}

// ===================== SETUP / LOOP =====================
void setup() {
  Serial.begin(115200);

  // 0. Ambil acuan putih terakhir dari flash (untuk order lanjutan setelah restart)
  prefs.begin("colormix", false);
  whiteR = prefs.getInt("wr", WHITE_R);
  whiteG = prefs.getInt("wg", WHITE_G);
  whiteB = prefs.getInt("wb", WHITE_B);
  whiteSaved = prefs.isKey("wb");

  // 1. Inisialisasi Bus I2C
  Wire.begin(I2C_SDA, I2C_SCL);

  // 2. Inisialisasi Jalur PWM ESP32-S3 (20 kHz) untuk Pompa RGB & MOSFET Mixer
  ledcAttach(pumpRedPin, pwmFreq, pwmResolution);
  ledcAttach(pumpGreenPin, pwmFreq, pwmResolution);
  ledcAttach(pumpBluePin, pwmFreq, pwmResolution);
  ledcAttach(mixerPin, pwmFreq, pwmResolution);
  stopAll(); // Pastikan semua pompa & mixer OFF saat boot

  // 3. Inisialisasi Load Cell HX711
  scale.begin(LOADCELL_DOUT_PIN, LOADCELL_SCK_PIN);
  scale.set_scale(calibration_factor);
  scale.tare();
  Serial.println("HX711 Load Cell siap & di-tare ke 0.0g.");

  // 4. Inisialisasi Sensor RGB TCS34725
  sensorOk = tcs.begin();
  if (!sensorOk) {
    Serial.println("ERROR: Sensor RGB TCS34725 Tidak Terdeteksi!");
    state = ST_ERROR;
  }

  // 5. Koneksi WiFi & MQTT
  WiFi.mode(WIFI_STA);
  WiFi.setAutoReconnect(true);
  WiFi.begin(WIFI_SSID, WIFI_PASS);
  Serial.printf("WiFi connecting to %s", WIFI_SSID);
  for (int i = 0; i < 40 && WiFi.status() != WL_CONNECTED; i++) { delay(250); Serial.print('.'); }
  Serial.println(WiFi.status() == WL_CONNECTED ? " OK" : " belum, lanjut coba di background");
  if (WiFi.status() == WL_CONNECTED) Serial.printf("IP: %s\n", WiFi.localIP().toString().c_str());

  mqtt.setServer(MQTT_HOST, MQTT_PORT);
  mqtt.setBufferSize(512);
  mqtt.setCallback(onMessage);
  mqtt.setSocketTimeout(5);
}

void loop() {
  maintainNetwork();

  unsigned long now = millis();

  if (state == ST_DONE && now - doneAt > 3000) {
    progress = 0;
    setState(ST_IDLE);
  }

  // ===================== FASE KALIBRASI PUTIH =====================
  if (state == ST_CALIBRATE) {
    runWhiteCalibration();
    return;
  }

  // ===================== FASE PENGADUKAN AKHIR 3 DETIK =====================
  if (state == ST_POST_MIX) {
    setMixer(true);
    readWeightGrams(2);
    if (now - lastTele >= TELEMETRY_MS) { lastTele = now; publishTelemetry(); }
    if (now - lastStatus >= STATUS_MS) publishStatus();

    if (now - targetReachedTime >= 3000) {
      stopAll();
      progress = 100;
      publishTelemetry();
      Serial.printf("SELESAI order %s, jarak warna %.1f, berat akhir %.1fg, RGB(%d,%d,%d) [ALL OFF]\n",
                    orderId.c_str(), lastDist, currentWeight, lastR, lastG, lastB);
      setState(ST_DONE);
    }
    return;
  }

  // Jika tidak sedang mixing (IDLE / DONE / ERROR), pastikan MOSFET mixer selalu OFF
  if (state != ST_MIXING) {
    setMixer(false);
    return;
  }

  // ===================== FASE 3-LOOP PI SUBTRACTIVE (JEDA 1.5s) =====================
  // 0. BACA BERAT WADAH
  readWeightGrams(3);

  // 1. READ SENSOR & WHITE BALANCE MAPPING -> Median
  //    Semua bacaan diambil baru di putaran ini (setelah jeda aduk), jadi PI tidak memakai warna lama.
  //    getRawData() menunggu satu integrasi (24 ms), total sekitar 0.1 detik.
  int bufR[MEDIAN_N], bufG[MEDIAN_N], bufB[MEDIAN_N];
  for (int i = 0; i < MEDIAN_N; i++) {
    uint16_t r, g, b, c;
    tcs.getRawData(&r, &g, &b, &c);
    bufR[i] = constrain(map(r, 0, whiteR, 0, 255), 0, 255);
    bufG[i] = constrain(map(g, 0, whiteG, 0, 255), 0, 255);
    bufB[i] = constrain(map(b, 0, whiteB, 0, 255), 0, 255);
  }

  int currentR = medianOf(bufR, MEDIAN_N);
  int currentG = medianOf(bufG, MEDIAN_N);
  int currentB = medianOf(bufB, MEDIAN_N);
  lastR = currentR; lastG = currentG; lastB = currentB;

  // Jarak Euclidean hanya sebagai indikator progress bar & telemetri
  long dr = targetR - currentR;
  long dg = targetG - currentG;
  long db = targetB - currentB;
  double totalColorDistance = sqrt((double)(dr * dr + dg * dg + db * db));
  lastDist = totalColorDistance;

  if (startDist < 0) startDist = totalColorDistance;
  if (startDist > 20.0) {
    int p = (int)((startDist - totalColorDistance) / (startDist - 20.0) * 100.0);
    progress = max(progress, constrain(p, 0, 99));
  }

  // 2. HITUNG KEBUTUHAN TIAP CAT UNTUK MENDEKATI TARGET
  const int cur[3] = { currentR, currentG, currentB };
  const int tgt[3] = { targetR, targetG, targetB };
  computePumpErrors(cur, tgt, pumpErr);

  // 3. JALANKAN KONTROLER PI INDEPENDEN UNTUK SETIAP POMPA WARNA
  bool redDone   = updatePumpPI(piRed, pumpErr[0]);
  bool greenDone = updatePumpPI(piGreen, pumpErr[1]);
  bool blueDone  = updatePumpPI(piBlue, pumpErr[2]);

  // 4. MONITORING PI PER-POMPA (Tools -> Serial Plotter / Monitor)
  Serial.print("Weight_g:");         Serial.print(currentWeight, 1);    Serial.print(",");
  Serial.print("CurRGB:");           Serial.print(currentR); Serial.print("/");
                                     Serial.print(currentG); Serial.print("/");
                                     Serial.print(currentB);              Serial.print(",");
  Serial.print("PumpErr_R:");        Serial.print(piRed.currentErr);    Serial.print(",");
  Serial.print("PumpErr_G:");        Serial.print(piGreen.currentErr);  Serial.print(",");
  Serial.print("PumpErr_B:");        Serial.print(piBlue.currentErr);   Serial.print(",");
  Serial.print("Pulse_R:");          Serial.print(piRed.pulseMs);       Serial.print(",");
  Serial.print("Pulse_G:");          Serial.print(piGreen.pulseMs);     Serial.print(",");
  Serial.print("Pulse_B:");          Serial.println(piBlue.pulseMs);

  // 5. KIRIM TELEMETRI & STATUS SEBELUM EKSEKUSI PULSA
  if (millis() - lastTele >= TELEMETRY_MS) { lastTele = millis(); publishTelemetry(); }
  if (millis() - lastStatus >= STATUS_MS) publishStatus();

  // 6. EKSEKUSI PULSA POMPA SATU PER SATU (JEDA 3 DETIK SETELAH TIAP POMPA NYALA)
  setMixer(true);
  if (!(redDone && greenDone && blueDone)) {
    runPump(piRed);
    runPump(piGreen);
    runPump(piBlue);
  } else {
    writePumpsOff();
    targetReachedTime = millis();
    progress = 99;
    setState(ST_POST_MIX);
    Serial.printf(">>> Semua PI Tercapai (Berat: %.1fg | RGB: %d,%d,%d)! Mengaduk rata 3 detik...\n",
                  currentWeight, currentR, currentG, currentB);
  }
}