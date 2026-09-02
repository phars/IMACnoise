// -------------------------------------------------------------------------
// HARDVER KONFIGURÁCIÓ
// -------------------------------------------------------------------------
// Itt választhatod ki, melyik hardver verzióra fordítod a kódot.
// 1: Régi bekötés (V1)
// 2: Új bekötés (V2) - EDGFC.BA sorrend (Alapértelmezett)
#define HW_VERSION 2

#include <Arduino.h>
#include "driver/i2s.h"
#include <Preferences.h>
#include <WiFi.h>
#include <HTTPClient.h>
#include <WiFiClientSecure.h>
#include "esp_system.h"
#include <LittleFS.h>
#include <ESPAsyncWebServer.h>
#include <AsyncTCP.h>
#include <ArduinoJson.h>
#include <ESPmDNS.h>
#include <DNSServer.h>
#include <math.h>
#include <vector>
#include "esp_wifi.h"
#include <esp_now.h>

// FFT konstansok és változók
#define FFT_SIZE 1024
float fft_re[FFT_SIZE];
float fft_im[FFT_SIZE];
uint8_t spectrum_data[FFT_SIZE / 2];

void computeFFT(int32_t* input_samples, int n) {
    int samples_to_process = (n > FFT_SIZE) ? FFT_SIZE : n;
    
    // 1. Ablakozás (Hanning) és inicializálás
    for (int i = 0; i < samples_to_process; i++) {
        float multiplier = 0.5f * (1.0f - cos(2.0f * PI * i / (FFT_SIZE - 1)));
        fft_re[i] = (float)(input_samples[i] >> 8) * multiplier;
        fft_im[i] = 0;
    }
    for (int i = samples_to_process; i < FFT_SIZE; i++) {
        fft_re[i] = 0;
        fft_im[i] = 0;
    }

    // 2. FFT végrehajtása (Radix-2)
    int j = 0;
    for (int i = 0; i < FFT_SIZE - 1; i++) {
        if (i < j) {
            float tr = fft_re[i]; fft_re[i] = fft_re[j]; fft_re[j] = tr;
            float ti = fft_im[i]; fft_im[i] = fft_im[j]; fft_im[j] = ti;
        }
        int k = FFT_SIZE >> 1;
        while (k <= j) { j -= k; k >>= 1; }
        j += k;
    }

    for (int len = 2; len <= FFT_SIZE; len <<= 1) {
        float ang = 2.0f * PI / len;
        float wlen_re = cos(ang);
        float wlen_im = -sin(ang);
        for (int i = 0; i < FFT_SIZE; i += len) {
            float w_re = 1.0f;
            float w_im = 0.0f;
            for (int k = 0; k < len / 2; k++) {
                float u_re = fft_re[i + k];
                float u_im = fft_im[i + k];
                float v_re = fft_re[i + k + len / 2] * w_re - fft_im[i + k + len / 2] * w_im;
                float v_im = fft_re[i + k + len / 2] * w_im + fft_im[i + k + len / 2] * w_re;
                fft_re[i + k] = u_re + v_re;
                fft_im[i + k] = u_im + v_im;
                fft_re[i + k + len / 2] = u_re - v_re;
                fft_im[i + k + len / 2] = u_im - v_im;
                float next_w_re = w_re * wlen_re - w_im * wlen_im;
                w_im = w_re * wlen_im + w_im * wlen_re;
                w_re = next_w_re;
            }
        }
    }

    // 3. Spektrum számítása (magnitúdó)
    for (int i = 0; i < FFT_SIZE / 2; i++) {
        float mag = sqrt(fft_re[i] * fft_re[i] + fft_im[i] * fft_im[i]);
        int val = (int)(mag / 100.0f); // Skálázás
        if (val > 255) val = 255;
        spectrum_data[i] = (uint8_t)val;
    }
}

// --------------------
// Függvény prototípusok
// --------------------
void startMeasurement();
void stopMeasurement();
void showH();
void showP();
void startBeep();
void stopBeep();
void connectWiFi(bool force = false);
void fetchConfig();
void pushConfigToSupabase();
void sendDataToSupabase();
void startWifiConnect(int step);
void handleWifiAsync();
void updateMeasurement();
void handleButton();
void dumpHistory();
void setupI2S();
uint32_t readMicRms100ms();
void updateIndicatorDisplay(float ratio);
void initFS();
void setupWebserver();
void setupAP();
void saveMeasurementToLocal(String json);
String getMeasurementLogLine(int targetIdx);
void pulseClock(int pin);
void sendToDisplay(uint8_t data);
void showDigit(int digit, bool dot = false);
void showC();
void showTenAlternating();
void requestDisplay(uint8_t data);
void updateDisplayFromLoop();
void showTenAlternatingBlocking();
void showRemainingValue();
void testDisplay();
void buzzerOn();
void buzzerOff();
void beep(unsigned long ms);
void readyBeep();
void endBeep();
void logDiagnostics(const char* tag);
void showP();
void showO();
void pairingSuccessFeedback();
bool addOrUpdatePeer(const uint8_t *mac, uint8_t channel = 0);
void onEspNowDataRecv(const esp_now_recv_info_t *recv_info, const uint8_t *incomingData, int len);
void setupEspNow();
String resolveHostFromUrl(const String& url, String& outHost);

// --------------------
// WiFi / Supabase
String AP_SSID = "IMACnoise-S3";
String AP_PASS = ""; // Alapértelmezésben nyílt WiFi (jelszó nélkül)
String ADMIN_PASS = "zajmeres123";

String WIFI_SSID_FALLBACK = "iPhone(4)";
String WIFI_PASS_FALLBACK = "harsfalvi123";

String current_wifi_ssid = "wifi2.4";
String current_wifi_pass = "lzx876HP4321";

bool wifiConnecting = false;
String wifiConnectingSSID = "";
unsigned long wifiConnectStartMs = 0;
int wifiRetryStep = 0; // 0: idle, 1: fallback, 2: home
int wifiRetryCount = 0;
const int MAX_WIFI_RETRIES = 3;
bool wifiGaveUp = false;

// Supabase Project URL + REST endpoint
String SUPABASE_URL = "https://hsyhxmvfgtqvbicjjhui.supabase.co/rest/v1/measurements";
String SUPABASE_KEY = "sb_publishable_RObLDvf3YoJdpcCZFRPaRw_QxKUcYKS";
String DEVICE_ID = "hangmero_001";

// Webszerver
AsyncWebServer server(80);
DNSServer dnsServer;
const byte DNS_PORT = 53;

// --------------------
// Mérési paraméterek (Globális állapot)
// --------------------
const int SAMPLE_RATE = 16000;
const int WINDOW_MS = 100;
const int SAMPLES_PER_WINDOW = SAMPLE_RATE * WINDOW_MS / 1000;
const float COUNTER_FULL = 10.0f;
const int MAX_DATA_POINTS = 6000; // Megemelve 3000-ről a 8MB memória miatt
uint32_t* rmsHistory = nullptr;
float* freqHistory = nullptr;
uint8_t* remainingHistory = nullptr;
uint8_t* pausedHistory = nullptr;
int dataPointCount = 0;
int32_t samples[SAMPLES_PER_WINDOW];

Preferences prefs;
float smoothedRms = 0;
float motorRms = 0;
float smoothedMotorRms = 0;

// --- ÚJ MÉRÉSI ÉS MODELLKÖVETÉSI RENDSZER (P1-P3) ---
float physicalNoiseRms = 0;        // A teljes 100 ms (1600 minta) fizikai sávszűrt RMS értéke
float smoothedPhysicalRms = 0;
float acceptedNoiseRms = 0;        // A modellfelismerés által elfogadott saját modell zajszint
float smoothedAcceptedRms = 0;
float ownModelConfidence = 1.0f;    // 0.0 - 1.0
float smoothedOwnConfidence = 1.0f;
float foreignModelConfidence = 0.0f;
bool foreignModelDetected = false;
float ownEnergyRatio = 1.0f;       // Saját vs idegen modell energiaarány

struct ModelTrack {
  bool active;
  float currentRpm;
  float predictedRpm;
  float bpf; // Blade Pass Frequency (Hz)
  float harmonics[4]; // 1x, 2x, 3x, 4x BPF frekvenciák
  float harmonicMags[4];
  float harmonicSum;
  float confidence; // 0.0 - 1.0
  int consecutiveHits;
  int consecutiveMisses;
  unsigned long lastSeenMs;
};

ModelTrack ownTrack = {false, 0, 0, 0, {0,0,0,0}, {0,0,0,0}, 0, 0.0f, 0, 0, 0};
ModelTrack foreignTrack = {false, 0, 0, 0, {0,0,0,0}, {0,0,0,0}, 0, 0.0f, 0, 0, 0};

struct LearnedModelProfile {
  bool ready;
  int windowCount;
  float sumRpm;
  float minRpm;
  float maxRpm;
  float avgRpm;
  float avgBpf;
  float harmonicRatios[4]; // H2/H1, H3/H1, H4/H1
  float sumPurity;
  float avgRms;
  float spectrumProfile[FFT_SIZE / 2];
};
LearnedModelProfile learnedProfile = {false, 0, 0, 10000.0f, 0, 0, 0, {1.0f, 0.5f, 0.3f, 0.2f}, 0, 0, {0}};

volatile uint32_t liveRawRms = 0;
volatile uint32_t livePeakRms = 0;
float currentPeakFreq = 0;
String cloudUploadStatus = "idle"; // idle, pending, success, error, no_wifi
String cloudUploadError = "";
String cloudResolvedIp = "";
int cloudLastHttpCode = 0;
String cloudResponseBody = "";
unsigned long cloudLastAttemptMs = 0;
uint32_t cloudLastPayloadSize = 0;
String cloudLastWifiSsid = "";
String cloudLastLocalIp = "";
bool running = false;
bool paused = false;
String pauseReason = "";
bool waitingForAck = false;
bool startTriggered = false;
bool configNeedsPush = false;
float remaining = COUNTER_FULL;
unsigned long measurementStartMs = 0;
unsigned long lastStateChangeMs = 0; // Az utolsó állapotváltozás ideje (visszaálláshoz)

// 10 másodperces (100 x 100ms ablak) csúszóablak a hirtelen zaj ugrás detektálásához
float noiseHistory10s[100] = {0};
int noiseHistoryCount = 0;
int noiseHistoryIdx = 0;

// Új paraméterezhető értékek
int uploadMode = 0;             // 0: Automatikus (minden start előtt/után), 1: Manuális
int autoBackToReadySec = 30;    // Hány mp után álljon vissza "Mérésre kész" állapotba
float noisePauseMultiplier = 4.0f; // Hirtelen zajszorzó a 10 mp-es ingadozáshoz (0: kikapcsolva, alap: 4.0)
bool windFilterEnabled = true;  // Szél-kiszűrés finomítása aktív-e
bool hasPhysicalButton = false; // Van-e fizikai inditógomb bekötve (GPIO 13). Ha false, csak Web / Remote irányít.
bool espNowEnabled = true;      // ESP-NOW Távirányító fogadás engedélyezése

// --- Távirányító (ESP-NOW) ---
// Nincs párosítás: bármelyik távirányító parancsát elfogadjuk, amíg
// espNowEnabled igaz. Az utolsó látott MAC csak megjelenítésre szolgál,
// NVS-be nem kerül (ezért nem is lehet "elavult párosítás" állapot).
uint8_t lastRemoteMac[6] = {0, 0, 0, 0, 0, 0};
bool hasSeenRemote = false;
volatile unsigned long lastRemoteSeenMs = 0; // Utolsó vett távirányító életjel/parancs ideje (a WiFi taszk írja)
volatile char lastRemoteBtn = 0;             // Utoljára lenyomott távirányító gomb ('S', 'P', 'E', 'O')
volatile unsigned long lastRemoteBtnMs = 0;  // Utolsó gombnyomás ideje (millis)
const unsigned long REMOTE_TIMEOUT_MS = 8000; // 8 mp timeout az életjel hiánya esetén

// A recv callback a WiFi taszkban fut, ezért ott csak flaget állítunk,
// a tényleges parancsvégrehajtás (kijelző, hang, mérésindítás) a loop()-ban
// történik - különben a blokkoló műveletek megbénítják az ESP-NOW vételt.
volatile char pendingRemoteCmd = 0;
volatile bool remoteLinkFeedbackPending = false;
bool remoteLinkWasUp = false;

// Duplikátumszűrés: a távirányító minden parancsot 3x küld ki (broadcastnál
// nincs link-szintű újraküldés), és várólistázás esetén később még egyszer.
// Ugyanaz a sorszám ezen az ablakon belül csak egyszer hat.
// Több slot kell, mert a várólistás újraküldés közben már újabb gombnyomás
// (újabb sorszám) is beérkezhet - egy slot esetén a késői ismétlés átcsúszna.
const unsigned long REMOTE_CMD_DEDUP_MS = 4000;
const int REMOTE_SEQ_SLOTS = 6;
uint8_t seenRemoteSeq[REMOTE_SEQ_SLOTS] = {0};
unsigned long seenRemoteSeqMs[REMOTE_SEQ_SLOTS] = {0};
int seenRemoteSeqNext = 0;

// true, ha ez a sorszám friss duplikátum (ekkor a parancsot el kell dobni)
bool isDuplicateRemoteSeq(uint8_t seq) {
  unsigned long now = millis();
  for (int i = 0; i < REMOTE_SEQ_SLOTS; i++) {
    if (seenRemoteSeq[i] == seq && seenRemoteSeqMs[i] != 0 &&
        (now - seenRemoteSeqMs[i] < REMOTE_CMD_DEDUP_MS)) {
      return true;
    }
  }
  seenRemoteSeq[seenRemoteSeqNext] = seq;
  seenRemoteSeqMs[seenRemoteSeqNext] = now;
  seenRemoteSeqNext = (seenRemoteSeqNext + 1) % REMOTE_SEQ_SLOTS;
  return false;
}
int buzzerVolume = 100;         // Zümmer hangerő 0..100% (0: néma)
volatile bool testBeepTriggered = false; // Buzzer teszt bep bep indító flag a loop()-nak

// Statisztika
uint32_t totalWindows = 0;
uint32_t resumeGraceWindows = 0; // Védelmi idő szüneteltetés után
uint8_t cpuLoad = 0;
unsigned long processingStartUs = 0;

// Intelligens modell-felismerés (Auto-Pause)
bool autoPauseEnabled = false;
float autoPauseSensitivity = 0.5f; // 0.0 - 1.0 (alacsonyabb = szigorúbb)
float trainedFingerprint[64] = {0};      // 64 bin-es spektrum ujjlenyomat
float sessionFingerprint[64] = {0};      // Aktuális mérés elején rögzített ujjlenyomat
bool sessionFingerprintReady = false;
uint32_t sessionFingerprintCount = 0;
float sessionFingerprintSum[64] = {0};
unsigned long lastAutoPauseTriggerMs = 0;
bool autoPausedBySystem = false;

struct VisitorLog {
    String ip;
    String role;
    unsigned long lastSeen;
};
std::vector<VisitorLog> visitors;

void logVisit(String ip, String role) {
    for (auto &v : visitors) {
        if (v.ip == ip) {
            v.role = role;
            v.lastSeen = millis();
            return;
        }
    }
    if (visitors.size() >= 20) visitors.erase(visitors.begin());
    visitors.push_back({ip, role, millis()});
}

// Zümmer állapotának biztonságos kezelése
volatile int buzzerGlobalState = 0; // 0: OFF, 1: ON
volatile uint32_t buzzerChangeCount = 0;
volatile unsigned long lastBuzzerActiveMs = 0;
bool micDataTainted = false;

// Mérési paraméterek (Globális változók)
float MEASUREMENT_SECONDS = 300.0f;   // Változtatható
bool showNoiseIndicator = true;       // Változtatható
float exchangeRate = 6.0f;            // Változtatható (dB per doubling)
uint32_t referenceRms = 30000;   // Referencia zajszint
uint32_t backgroundRms = 500;    // Alapzaj (csend)
uint16_t minFreq = 100;           // FFT szűrő minimum
uint16_t maxFreq = 5000;          // FFT szűrő maximum

// RPM mérés paraméterek
uint8_t engineCylinders = 1;
uint8_t engineStrokes = 2;        // 2 vagy 4
uint8_t propBlades = 2;
uint8_t rpmDetectionMode = 1;     // 0: OFF, 1: Propeller, 2: Motor (Robbanó)
uint32_t maxRpmLimit = 10000;     // Maximális megengedett RPM korlát (alapértelmezett: 10000 RPM)
bool hpsFilterEnabled = true;     // HPS (Harmonic Product Spectrum) zenespektrum-szűrő be/ki
float currentRpm = 0;
float smoothedRpm = 0;
float maxObservedRpm = 0;

// Pilóta és repülés hozzárendelés
uint16_t currentPilotNumber = 1;
String currentPilotName = "Pilot #1";
String currentFlightRound = "Known 1";
uint16_t activePilotNumber = 1;
String activePilotName = "Pilot #1";
String activeFlightRound = "Known 1";
bool autoIncrementPilot = true;

// Auto Start/Stop paraméterek (Zajszint dB alapján)
bool autoStartStopEnabled = false;
float autoStopDb = 65.0f;  // Ha 30 másodpercig ez alatt van, leáll (Auto-Stop)
float autoStartDb = 80.0f; // Ha 10 másodpercig e felett van, elindul (Auto-Start)
uint16_t autoQuietWindows = 0; // 30 mp = 300 ablak
uint16_t autoLoudWindows = 0;  // 10 mp = 100 ablak

// dB SPL átszámítás INMP441 gyári specifikáció alapján (94dB @ -26dBFS, 120dB max, 24-bit minta)
float rmsToDbSpl(float rms) {
  if (rms < 1.0f) return 30.0f;
  float db = 120.0f + 20.0f * log10(rms / 8388608.0f);
  if (db < 30.0f) db = 30.0f;
  if (db > 130.0f) db = 130.0f;
  return db;
}
bool manualPinControl = false; // Kezi vezérlés mód a hardver teszteléshez
volatile uint8_t targetDisplayData = 0;
volatile bool displayDirty = false;
uint8_t currentDisplayData = 0xFF; // Fizikailag legutóbb kiküldött

// Tanítási (Training) változók a motorhang ujjlenyomatához
bool trainingActive = false;
uint32_t trainingCount = 0;
float trainingSpectrumSum[FFT_SIZE / 2];
float trainingRmsSum = 0;
float trainingMotorRmsSum = 0;

// Hárompontos tanítás adatai (9.5, 6.0, 3.0 pont)
float trainedMotorRms[3] = {0, 0, 0};
float trainedEffectiveRms[3] = {0, 0, 0};
float trainedEnergyRate[3] = {0, 0, 0};
uint16_t trainedMinFreq[3] = {0, 0, 0};
uint16_t trainedMaxFreq[3] = {0, 0, 0};
int trainingPointIndex = 0; // 0=9.5, 1=6.0, 2=3.0
float targetScores[3] = {9.5f, 6.0f, 3.0f};
bool calibrationValid = false;
String calibrationInvalidReason = "";

// Fizikai akusztikai energia-integrátor és mérési ablakok
double accumulatedNoiseEnergy = 0.0;
double currentWindowEnergy = 0.0;
uint32_t validMeasurementWindows = 0;
uint32_t rejectedMeasurementWindows = 0;
uint32_t pausedMeasurementWindows = 0;
float validMeasurementSeconds = 0.0f;

// Összegzett mérési statisztikák (summary)
uint64_t sumPhysicalNoiseRms = 0;
uint64_t sumAcceptedNoiseRms = 0;
float sumOwnModelConfidence = 0.0f;
uint32_t foreignModelDetectionCount = 0;
uint32_t maxNoiseRms = 0;

// Sávszűrő dinamikus együtthatók (minFreq és maxFreq alapján)
float iir_hp_alpha = 0.9622f;
float iir_lp_alpha = 0.6626f;
float minOwnEnergyRatio = 0.05f;

// Fizikailag helyes háttérzaj-kivonás és energia segédfüggvények
inline float computeEffectiveRms(float measuredRms, float bgRms) {
  float measuredSq = measuredRms * measuredRms;
  float backgroundSq = bgRms * bgRms;
  float signalSq = measuredSq - backgroundSq;
  if (signalSq < 0.0f) signalSq = 0.0f;
  return sqrtf(signalSq);
}

inline float computeEffectiveEnergyRate(float measuredRms, float bgRms) {
  float measuredSq = measuredRms * measuredRms;
  float backgroundSq = bgRms * bgRms;
  float signalSq = measuredSq - backgroundSq;
  if (signalSq < 0.0f) signalSq = 0.0f;
  return signalSq;
}

void updateCalibrationEnergyRates() {
  for (int i = 0; i < 3; i++) {
    if (trainedMotorRms[i] > 0.0f) {
      trainedEffectiveRms[i] = computeEffectiveRms(trainedMotorRms[i], (float)backgroundRms);
      trainedEnergyRate[i] = trainedEffectiveRms[i] * trainedEffectiveRms[i];
    } else {
      trainedEffectiveRms[i] = 0.0f;
      trainedEnergyRate[i] = 0.0f;
    }
  }
}

bool checkCalibrationMonotonicity() {
  calibrationValid = true;
  calibrationInvalidReason = "";

  // 9.5 pont (halkabb) < 6.0 pont < 3.0 pont (hangosabb)
  // RMS és energia növekvő kell legyen a pontszám csökkenésével
  if (trainedMotorRms[0] > 0.0f && trainedMotorRms[1] > 0.0f) {
    if (trainedMotorRms[0] >= trainedMotorRms[1]) {
      calibrationValid = false;
      calibrationInvalidReason = "Pont 0 (9.5 pont, RMS=" + String(trainedMotorRms[0], 1) + 
                                 ") >= Pont 1 (6.0 pont, RMS=" + String(trainedMotorRms[1], 1) + ")";
    }
  }
  if (trainedMotorRms[1] > 0.0f && trainedMotorRms[2] > 0.0f) {
    if (trainedMotorRms[1] >= trainedMotorRms[2]) {
      calibrationValid = false;
      calibrationInvalidReason = "Pont 1 (6.0 pont, RMS=" + String(trainedMotorRms[1], 1) + 
                                 ") >= Pont 2 (3.0 pont, RMS=" + String(trainedMotorRms[2], 1) + ")";
    }
  }
  if (trainedMotorRms[0] > 0.0f && trainedMotorRms[2] > 0.0f) {
    if (trainedMotorRms[0] >= trainedMotorRms[2]) {
      calibrationValid = false;
      calibrationInvalidReason = "Pont 0 (9.5 pont, RMS=" + String(trainedMotorRms[0], 1) + 
                                 ") >= Pont 2 (3.0 pont, RMS=" + String(trainedMotorRms[2], 1) + ")";
    }
  }

  if (!calibrationValid) {
    Serial.println("[CALIBRATION INVALID] Monotónia hiba: " + calibrationInvalidReason);
  } else {
    Serial.println("[CALIBRATION VALID] Kalibrációs pontok monotóniája rendben (E9.5 < E6.0 < E3.0).");
  }
  return calibrationValid;
}

void updateFilterCoefficients() {
  float fs = (float)SAMPLE_RATE; // 16000.0 Hz
  float f_low = (minFreq > 20) ? (float)minFreq : 20.0f;
  float f_high = (maxFreq < (uint16_t)(fs * 0.48f)) ? (float)maxFreq : (fs * 0.48f);
  if (f_high <= f_low) f_high = f_low + 100.0f;

  float dt = 1.0f / fs;
  float rc_hp = 1.0f / (2.0f * (float)PI * f_low);
  iir_hp_alpha = rc_hp / (rc_hp + dt);

  float rc_lp = 1.0f / (2.0f * (float)PI * f_high);
  iir_lp_alpha = dt / (rc_lp + dt);

  iir_hp_alpha = constrain(iir_hp_alpha, 0.01f, 0.999f);
  iir_lp_alpha = constrain(iir_lp_alpha, 0.01f, 0.999f);
  Serial.printf("[FILTER] Dinamikus IIR szűrő frissítve: minFreq=%d Hz (HP alpha=%.4f), maxFreq=%d Hz (LP alpha=%.4f)\n", 
                minFreq, iir_hp_alpha, maxFreq, iir_lp_alpha);
}

// --------------------
// Hardver pinek
// --------------------
// FONTOS: Az ESP32-S3 Octal (OPI) PSRAM verziójánál a GPIO 16, 17, 18 lábak 
// belsőleg foglaltak lehetnek a memória busz számára. Ha a kijelző vibrál, 
// érdemes átkötni más szabad lábakra, vagy kikapcsolni a PSRAM-ot.
// Bekotes: 595 SER(14.lab)->16, SRCLK(11.lab)->17, RCLK/Latch(12.lab)->18.
#define PIN_SER     16
#define PIN_SRCLK   17
#define PIN_RCLK    18
#define PIN_BUZZER  15
#define PIN_BUTTON  13

// --------------------
// INMP441 I2S pinek
// --------------------
#define I2S_WS   4
#define I2S_SCK  5
#define I2S_SD   6
#define I2S_PORT I2S_NUM_0

// --------------------
// Diagnosztika / hibakereses kapcsolok
// --------------------
// 1 = a hosszu (~20 mp) kijelzo onteszt lefut bootkor; 0 = kihagyja.
// A segment_helper.py-hoz 0 ajanlott, hogy a loop() gyorsan elerje a soros parancsokat.
#define ENABLE_DISPLAY_TEST 1
// 1 = minden sendToDisplay() kiirja a kuldott bajtot HEX-ben (sok soros zaj). 0 = csendes.
#define DEBUG_DISPLAY 0

// --- Tapfeszultseg-meres (opcionalis) ---
// Ha kotsz egy feszultsegmero osztot egy SZABAD ADC1 labra, allitsd be ide.
// FONTOS: az ADC max ~3.3V, ezert 5V sin meresehez felezo osztot (pl. 2x10k)
// hasznalj -> a kiirt mV-t a kodban 2x-zuk. Csak ADC1 lab jo, mert WiFi alatt
// az ADC2 nem hasznalhato! Szabad ADC1 labak nalad: 1,2,3,7,8,9,10 (4/5/6 = I2S).
// 0 = nincs fizikai feszultsegmeres (csak heap/WiFi/reset diagnosztika).
#define VSENSE_PIN     0     // pl. 7 = GPIO7 (ADC1_CH6); 0 = kikapcsolva
#define VSENSE_DIVIDER 2.0f  // felezo oszto eseten 2.0; kozvetlen meres eseten 1.0
// Hany ms-onkent irjon ki egy diagnosztikai sort a loop().
#define DIAG_INTERVAL_MS 1000

// --------------------
// Helyi tarolas (LittleFS) es Webszerver fuggvenyek
// --------------------

// Beagyazott weboldal (index.html helyett, ha a LittleFS feltoltes nem megy)
const char ADMIN_HTML[] PROGMEM = R"rawliteral(
<!DOCTYPE html>
<html lang="en">
<head>
    <meta charset="UTF-8">
    <meta name="viewport" content="width=device-width, initial-scale=1.0">
    <title>IMACnoise - Admin Panel</title>
    <style>
        body { font-family: -apple-system, BlinkMacSystemFont, "Segoe UI", Roboto, Helvetica, Arial, sans-serif; background: #121212; color: #e0e0e0; margin: 0; padding: 4px 6px 20px 6px; box-sizing: border-box; }
        .container { max-width: 520px; margin: auto; transition: max-width 0.2s ease; }
        .header-bar { display: flex; justify-content: space-between; align-items: center; margin: 2px 0 6px 0; }
        h1 { color: #00e676; text-align: center; font-size: 1.1em; margin: 0; letter-spacing: 0.5px; }
        .kiosk-btn { background: #222; border: 1px solid #444; color: #aaa; padding: 4px 8px; border-radius: 6px; font-size: 0.8em; cursor: pointer; display: flex; align-items: center; gap: 4px; }
        .kiosk-btn:hover { color: #00e676; border-color: #00e676; }
        .card { background: #1e1e1e; padding: 8px 10px; border-radius: 8px; margin-bottom: 6px; box-shadow: 0 4px 6px rgba(0,0,0,0.3); }
        .stats { display: grid; grid-template-columns: 1fr 1fr; gap: 6px; }
        .stat-item { background: #2c2c2c; padding: 6px; border-radius: 5px; text-align: center; font-size: 0.85em; }
        .stat-value { font-size: 1.05em; font-weight: bold; color: #00e676; display: block; }
        .score-display { text-align: center; margin: 2px 0 4px 0; }
        .score-label { font-size: 0.65em; color: #888; margin-bottom: 0; letter-spacing: 1px; font-weight: bold; line-height: 1; }
        .score-big { font-size: 3.4em; font-weight: bold; color: #ff9800; line-height: 0.92; transition: all 0.3s ease; margin: 0; font-variant-numeric: tabular-nums; }
        .blink { animation: blink 1s infinite; }
        @keyframes blink { 0% { opacity: 1; } 50% { opacity: 0% } 100% { opacity: 1; } }
        .tabs { display: flex; margin-bottom: 6px; border-bottom: 1px solid #333; overflow-x: auto; -webkit-overflow-scrolling: touch; scrollbar-width: none; white-space: nowrap; gap: 2px; }
        .tabs::-webkit-scrollbar { display: none; }
        .tab { flex: 0 0 auto; padding: 5px 9px; text-align: center; cursor: pointer; color: #888; border-bottom: 2px solid transparent; -webkit-tap-highlight-color: transparent; user-select: none; font-size: 0.82em; font-weight: 500; border-radius: 4px 4px 0 0; }
        .tab.active { color: #00e676; border-bottom-color: #00e676; font-weight: bold; background: rgba(0, 230, 118, 0.08); }
        .content { display: none; }
        .content.active { display: block; }
        canvas { width: 100%; height: 280px; background: #1a1a1a; border-radius: 5px; margin-top: 3px; }
        .live-top-panel { background: #1e1e1e; padding: 10px 12px; border-radius: 8px; margin-bottom: 8px; border: 1px solid #333; }
        .live-top-grid { display: grid; grid-template-columns: 1fr; gap: 8px; }
        .live-pilot-box { background: #161616; padding: 8px 10px; border-radius: 6px; border: 1px solid #282828; display: flex; flex-direction: column; justify-content: center; }
        .live-status-box { background: #161616; padding: 8px 10px; border-radius: 6px; border: 1px solid #282828; display: flex; flex-direction: column; justify-content: center; gap: 4px; }
        .live-score-box { background: #161616; padding: 6px 10px; border-radius: 6px; border: 1px solid #282828; display: flex; flex-direction: column; align-items: center; justify-content: center; text-align: center; }
        .live-ctrl-box { display: flex; flex-direction: column; justify-content: center; }
        .live-chart-card { background: #1a1a1a; padding: 10px 12px; border-radius: 8px; border: 1px solid #2a2a2a; display: flex; flex-direction: column; margin-bottom: 0; }
        
        .chart-container { display: flex; gap: 8px; align-items: stretch; margin-top: 2px; height: 320px; width: 100%; box-sizing: border-box; }
        .chart-box { flex: 1; min-width: 0; height: 100%; position: relative; }
        .chart-box canvas { width: 100% !important; height: 100% !important; min-height: 320px; display: block; margin-top: 0; }
        .meter-box { width: 34px; height: 100%; background: #151515; border-radius: 5px; border: 1px solid #333; display: flex; flex-direction: column; align-items: center; padding: 4px 2px; position: relative; box-sizing: border-box; }
        .meter-track { width: 14px; flex: 1; background: #222; border-radius: 4px; position: relative; overflow: hidden; display: flex; flex-direction: column; justify-content: flex-end; }
        .meter-fill { width: 100%; height: 0%; background: #00e676; border-radius: 4px; transition: height 0.15s ease, background 0.15s ease; }
        .meter-ref-line { position: absolute; left: 0; right: 0; height: 2px; background: #f44336; z-index: 2; box-shadow: 0 0 3px #f44336; }
        .meter-label { font-size: 8px; color: #888; text-align: center; margin-top: 3px; writing-mode: vertical-rl; transform: rotate(180deg); letter-spacing: 1px; font-weight: bold; }
        .meter-val { font-size: 8px; color: #fff; font-weight: bold; margin-bottom: 2px; text-align: center; }
        .btn { background: #00e676; color: black; border: none; padding: 9px 12px; border-radius: 6px; cursor: pointer; width: 100%; font-size: 0.9em; font-weight: bold; margin-top: 4px; -webkit-user-select: none; -webkit-touch-callout: none; user-select: none; touch-action: manipulation; }
        .btn:active { transform: scale(0.98); }
        .btn-stop { background: #f44336; color: #fff; }
        .btn-pause { background: #ff9800; color: #fff; }
        .btn-group { display: flex; gap: 8px; margin-top: 4px; }
        .btn-group .btn { margin-top: 0; }
        .btn-save { background: #2196F3; color: white; margin-top: 15px; }
        .form-group { margin-bottom: 10px; }
        label { display: block; margin-bottom: 3px; font-size: 0.85em; color: #aaa; }
        input, select { width: 100%; padding: 8px; background: #2c2c2c; border: 1px solid #444; border-radius: 5px; color: white; box-sizing: border-box; font-size: 14px; }
        .info { font-size: 0.75em; color: #888; margin-top: 3px; }
        
        .tablet-grid-2 { display: block; }
        .tablet-grid-3 { display: block; }

        /* ====== IPAD & TABLET RESPONSIVE STYLES (>= 768px) ====== */
        @media (min-width: 768px) {
            body { padding: 10px 16px 20px 16px; }
            .container { max-width: 1240px; }
            .header-bar { margin: 2px 0 8px 0; }
            h1 { font-size: 1.4em; letter-spacing: 1px; text-align: left; }
            .tabs { gap: 6px; margin-bottom: 10px; border-bottom: 2px solid #2a2a2a; }
            .tab { font-size: 0.95em; padding: 7px 15px; border-radius: 6px 6px 0 0; }
            .card { padding: 10px 12px; border-radius: 8px; margin-bottom: 8px; }
            
            /* Live Screen: Top 1/4 info strip + Bottom 3/4 Chart */
            #live { display: flex; flex-direction: column; min-height: calc(100vh - 120px); }
            .live-top-panel { padding: 10px 12px; margin-bottom: 8px; }
            .live-top-grid { display: grid; grid-template-columns: 1.45fr 1.05fr 0.8fr 1.15fr; gap: 10px; align-items: stretch; }
            .score-big { font-size: 3.8em; }
            #active-pilot-badge { font-size: 1.05em !important; }
            #status-val-small { font-size: 0.95em !important; }
            #rpm-val-display { font-size: 0.9em !important; }
            .live-ctrl-box .btn { padding: 12px 14px; font-size: 1.05em; height: 100%; min-height: 52px; border-radius: 6px; }

            .live-chart-card { flex: 1; padding: 10px 12px; }
            .chart-container { height: calc(100vh - 280px); min-height: 480px; max-height: 750px; flex: 1; }
            .chart-box canvas { min-height: 480px; }
            .meter-box { width: 44px; padding: 6px 3px; }
            .meter-track { width: 16px; }
            .meter-val { font-size: 10px; margin-bottom: 3px; }
            .meter-label { font-size: 9px; margin-top: 4px; }
            
            /* Multi-column grids for other tabs */
            .tablet-grid-2 { display: grid; grid-template-columns: 1fr 1fr; gap: 12px; }
            .tablet-grid-3 { display: grid; grid-template-columns: 1fr 1fr 1fr; gap: 12px; }
            
            /* History & Spectrum & Doppler */
            #spectrum canvas, #doppler canvas, #histChart { height: 420px !important; }
            .history-split { display: grid; grid-template-columns: 1fr 1.2fr; gap: 14px; }
            
            /* Admin forms */
            .form-grid-2 { display: grid; grid-template-columns: 1fr 1fr; gap: 12px 16px; }
            input, select { padding: 10px 12px; font-size: 15px; }
        }

        /* Large Tablets / iPad Pro / Desktop (>= 1024px) */
        @media (min-width: 1024px) {
            .container { max-width: 1400px; }
            .live-top-grid { grid-template-columns: 1.5fr 1.1fr 0.85fr 1.2fr; gap: 12px; }
            .score-big { font-size: 4.4em; }
            .chart-container { height: calc(100vh - 290px); min-height: 540px; max-height: 850px; }
            .chart-box canvas { min-height: 540px; }
            #spectrum canvas, #doppler canvas, #histChart { height: 480px !important; }
        }
    </style>
</head>
<body>
    <div class="container">
        <div class="header-bar">
            <h1>IMACnoise - ADMIN</h1>
            <button class="kiosk-btn" onclick="toggleKiosk()" title="Teljes képernyős nézet (Kiosk)">⛶ <span style="font-size:0.85em;">Kiosk</span></button>
        </div>
        
        <div class="tabs">
            <div class="tab active" onclick="showTab('live')">Measurement</div>
            <div class="tab" onclick="showTab('history')">History</div>
            <div class="tab" onclick="showTab('spectrum')">Spectrum</div>
            <div class="tab" onclick="showTab('calibrate')">Calibration</div>
            <div class="tab" onclick="showTab('doppler')">Speed</div>
            <div class="tab" onclick="showTab('network')">Network</div>
            <div class="tab" onclick="showTab('config')">Settings</div>
        </div>

        <div id="live" class="content active">
            <!-- Felső 1/4: Teljes szélességű mérési paraméterek és információs sáv -->
            <div class="live-top-panel">
                <div class="live-top-grid">
                    <!-- 1. Pilóta adatok és sorszám -->
                    <div class="live-pilot-box">
                        <div style="font-size:0.8em; font-weight:bold; color:#00e676; margin-bottom:4px; display:flex; align-items:center; gap:4px;">🧑‍✈️ PILÓTA & MÉRÉS</div>
                        <div style="display:flex; gap:6px; align-items:center; margin-bottom:4px;">
                            <div style="display:flex; gap:2px; align-items:center;">
                                <button type="button" class="btn" style="width:28px; height:28px; padding:0; margin:0; background:#333; color:#fff; font-size:1.0em;" onclick="stepPilotNum(-1)">-1</button>
                                <input type="number" id="plt-num" min="1" max="999" value="1" style="width:48px; height:28px; padding:2px; margin:0; text-align:center; font-size:1.05em; font-weight:bold; background:#2c2c2c; border:1px solid #444; border-radius:4px; color:#fff;" onchange="savePilot()">
                                <button type="button" class="btn" style="width:28px; height:28px; padding:0; margin:0; background:#333; color:#fff; font-size:1.0em;" onclick="stepPilotNum(1)">+1</button>
                            </div>
                            <label style="display:flex; align-items:center; gap:3px; cursor:pointer; font-size:0.75em; color:#bbb; margin:0; user-select:none;" title="Minden mérés indításakor automatikusan 1-gyel nő a sorszám">
                                <input type="checkbox" id="plt-auto-inc" style="width:auto; margin:0;" onchange="savePilot()">
                                <span>Auto +1</span>
                            </label>
                        </div>
                        <div style="display:grid; grid-template-columns: 1fr 1fr; gap:4px;">
                            <input type="text" id="plt-name" placeholder="Pilóta neve (pl. Kovács János)" style="padding:4px 6px; font-size:0.82em; height:28px;" onchange="savePilot()">
                            <select id="plt-round" style="padding:2px 6px; font-size:0.82em; height:28px;" onchange="savePilot()">
                                <option value="Known 1">Ismert 1 (K1)</option>
                                <option value="Known 2">Ismert 2 (K2)</option>
                                <option value="Unknown 1">Ismeretlen 1 (U1)</option>
                                <option value="Unknown 2">Ismeretlen 2 (U2)</option>
                                <option value="Freestyle">Freestyle (Free)</option>
                                <option value="Test">Teszt repülés</option>
                            </select>
                        </div>
                        <div id="pilot-save-msg" style="display:none; font-size:0.72em; text-align:center; margin-top:2px; color:#00e676;"></div>
                    </div>

                    <!-- 2. Státusz & Diagnosztika -->
                    <div class="live-status-box">
                        <div style="display:flex; align-items:center; justify-content:space-between; gap:4px; overflow:hidden;">
                            <span id="active-pilot-badge" style="color:#00e676; font-weight:bold; font-size:0.95em; white-space:nowrap; overflow:hidden; text-overflow:ellipsis;">#1 Pilot (K1)</span>
                            <span id="rpm-val-display" style="font-size:0.8em; color:#2196F3; font-weight:bold; display:none; background:rgba(33, 150, 243, 0.15); border-radius:4px; padding:1px 5px; white-space:nowrap;">0 RPM</span>
                        </div>
                        <div style="display:flex; align-items:center; gap:6px;">
                            <span id="status-val-small" style="font-size:0.85em; color:#00e676; font-weight:bold; letter-spacing:0.4px; white-space:nowrap;">READY</span>
                            <span id="remote-status-badge" style="display:none; font-size:0.7em; padding:1px 4px; border-radius:4px; background:#333; color:#888; white-space:nowrap;">🎮 Nincs</span>
                        </div>
                        <div id="model-diag-badge" style="display:flex; gap:4px; flex-wrap:wrap; font-size:0.72em;">
                            <span id="badge-confidence" style="background:#1b5e20; color:#00e676; padding:1px 5px; border-radius:4px; font-weight:bold;">🎯 Conf: 100%</span>
                            <span id="badge-bpf" style="background:#1565c0; color:#90caf9; padding:1px 5px; border-radius:4px;">⚡ BPF: 0 Hz</span>
                            <span id="badge-foreign" style="display:none; background:#222; color:#888; padding:1px 5px; border-radius:4px;">✈️ Tiszta</span>
                        </div>
                    </div>

                    <!-- 3. Hatalmas Pontszám (SCORE) -->
                    <div class="live-score-box">
                        <div class="score-label" style="font-size:0.65em; color:#888; font-weight:bold; letter-spacing:1px; line-height:1;">SCORE</div>
                        <div id="rem-val-big" class="score-big">-</div>
                    </div>

                    <!-- 4. Vezérlő Gombok -->
                    <div class="live-ctrl-box">
                        <div id="controls-idle">
                            <button class="btn" onclick="startMeasurement()" style="padding:10px 14px; font-size:1.0em; height:100%; min-height:48px;">START MEASUREMENT</button>
                        </div>
                        <div id="controls-running" style="display:none;">
                            <div class="btn-group" style="margin-top:0;">
                                <button id="pause-btn" class="btn btn-pause" onclick="pauseMeasurement()" style="padding:10px 8px; font-size:0.95em; min-height:48px;">PAUSE</button>
                                <button id="stop-btn" class="btn btn-stop" onclick="stopMeasurement()" style="padding:10px 8px; font-size:0.95em; min-height:48px;">STOP</button>
                            </div>
                        </div>
                        <div id="controls-finished" style="display:none;">
                            <button class="btn" onclick="ackMeasurement()" style="background:#2196F3; padding:10px 14px; font-size:1.0em; min-height:48px;">BACK / NEW MEASUREMENT</button>
                        </div>
                    </div>
                </div>
                <div id="cloud-status-msg" style="text-align:center; margin-top:3px; font-weight:bold; font-size:0.75em; display:none;"></div>
            </div>

            <!-- Alsó 3/4: Nagy Felbontású Diagram és Kivezérlésjelző -->
            <div class="card live-chart-card">
                <div style="display:flex; justify-content:space-between; align-items:center; margin-bottom:4px;">
                    <div style="display:flex; align-items:center; gap:8px;">
                        <span style="font-size:0.85em; color:#00e676; font-weight:bold;" id="chart-scale-label">SOUND PRESSURE (dB SPL)</span>
                        <span id="meter-val-badge" style="font-size:0.78em; color:#fff; background:#2a2a2a; padding:1px 6px; border-radius:4px; font-weight:bold; border:1px solid #444;">-- dB</span>
                    </div>
                    <div style="display:flex; gap:4px;">
                        <button id="btn-scale-db" onclick="setChartMode('db')" style="background:#2196F3; color:white; border:none; padding:3px 8px; border-radius:4px; font-size:0.75em; cursor:pointer; font-weight:bold;">dB SPL</button>
                        <button id="btn-scale-rms" onclick="setChartMode('rms')" style="background:#333; color:#aaa; border:none; padding:3px 8px; border-radius:4px; font-size:0.75em; cursor:pointer; font-weight:bold;">RMS</button>
                    </div>
                </div>
                <div class="chart-container">
                    <div class="chart-box">
                        <canvas id="rmsChart"></canvas>
                    </div>
                    <div class="meter-box" title="Live Noise Level">
                        <div id="meter-val" class="meter-val">0</div>
                        <div class="meter-track">
                            <div id="meter-ref-line" class="meter-ref-line" style="bottom: 75%;" title="Reference Level"></div>
                            <div id="meter-fill" class="meter-fill"></div>
                        </div>
                        <div class="meter-label" id="meter-unit-label">dB SPL</div>
                    </div>
                </div>
            </div>
        </div>

        <div id="history" class="content">
            <div class="card">
                <div style="display:flex; justify-content:space-between; align-items:center; margin-bottom:12px; flex-wrap:wrap; gap:8px;">
                    <div style="color:#00e676; font-weight:bold; font-size:1.1em;">📊 Flight History (Helyi Napló)</div>
                    <div style="display:flex; gap:6px;">
                        <button class="btn" onclick="fetchHistory()" style="width:auto; margin-top:0; padding:6px 12px; font-size:0.8em; background:#2196F3; color:#fff;">🔄 Refresh</button>
                        <a href="/api/history/download.csv" class="btn" style="width:auto; margin-top:0; padding:6px 12px; font-size:0.8em; background:#4caf50; color:#fff; text-decoration:none; display:inline-block; text-align:center;">📥 CSV</a>
                        <button class="btn" onclick="clearHistory()" style="width:auto; margin-top:0; padding:6px 12px; font-size:0.8em; background:#f44336; color:#fff;">🗑️ Clear</button>
                    </div>
                </div>

                <div id="history-loading" style="text-align:center; padding:15px; color:#888;">Betöltés...</div>
                
                <div id="history-table-box" style="overflow-x:auto; display:none;">
                    <table style="width:100%; border-collapse:collapse; font-size:0.85em; text-align:left;">
                        <thead>
                            <tr style="border-bottom:1px solid #444; color:#888;">
                                <th style="padding:6px;">#</th>
                                <th style="padding:6px;">Pilot</th>
                                <th style="padding:6px;">Round</th>
                                <th style="padding:6px;">Score</th>
                                <th style="padding:6px;">Max dB</th>
                                <th style="padding:6px; text-align:center;">Action</th>
                            </tr>
                        </thead>
                        <tbody id="history-table-body"></tbody>
                    </table>
                </div>

                <div id="compare-control-box" style="margin-top:15px; padding:12px; background:#181818; border-radius:8px; border:1px solid #333; display:none;">
                    <div style="color:#2196F3; font-weight:bold; margin-bottom:8px; font-size:0.95em;">⚖️ Compare Two Flights (Repülések Összehasonlítása)</div>
                    <div style="display:flex; gap:10px; flex-wrap:wrap; align-items:flex-end;">
                        <div style="flex:1; min-width:130px;">
                            <label style="font-size:0.75em; color:#2196F3; font-weight:bold;">Flight A (Kék - Alap: Utolsó repülés):</label>
                            <select id="cmp-sel-a" style="padding:6px; font-size:0.85em;"></select>
                        </div>
                        <div style="flex:1; min-width:130px;">
                            <label style="font-size:0.75em; color:#ff9800; font-weight:bold;">Flight B (Narancs - Referencia):</label>
                            <select id="cmp-sel-b" style="padding:6px; font-size:0.85em;"></select>
                        </div>
                        <button class="btn" onclick="runComparison()" style="width:auto; margin-top:0; padding:7px 16px; font-size:0.85em; background:#2196F3; color:#fff;">📊 COMPARE</button>
                    </div>
                    <div id="compare-diff-box" style="margin-top:10px; display:none; padding:8px; background:#121212; border-radius:5px; font-size:0.85em; line-height:1.6;"></div>
                </div>
            </div>

            <div id="history-detail-card" class="card" style="display:none; padding:8px; background:#1a1a1a;">
                <div style="display:flex; justify-content:space-between; align-items:center; margin-bottom:4px;">
                    <span id="hist-chart-title" style="color:#00e676; font-weight:bold; font-size:0.85em;">SELECTED FLIGHT CURVE</span>
                    <button onclick="closeHistoryDetail()" style="background:#333; color:#aaa; border:none; padding:2px 8px; border-radius:4px; font-size:0.75em; cursor:pointer;">✖ Close</button>
                </div>
                <div class="chart-container">
                    <div class="chart-box">
                        <canvas id="histChart"></canvas>
                    </div>
                </div>
            </div>
        </div>

        <div id="spectrum" class="content">
            <div class="card" style="padding:6px 8px;">
                <div class="chart-container">
                    <div class="chart-box">
                        <canvas id="spectrumChart"></canvas>
                    </div>
                </div>
            </div>
            <div id="spectrum-info" class="info" style="text-align:center; color:#00e676; font-weight:bold;">
                Engine Sound Analyzer <span id="spec-rpm-val" style="color: #2196F3; margin-left: 10px;"></span>
            </div>
            <div class="info" style="margin-top:6px; text-align:center;">
                The graph shows the frequency composition of the sound (0-8000 Hz).
            </div>
        </div>

        <div id="calibrate" class="content">
            <div class="tablet-grid-2">
                <div class="card">
                    <div class="stats">
                        <div class="stat-item">Current RMS<br><span id="cal-rms" class="stat-value">-</span></div>
                        <div class="stat-item">Estimated score<br><span id="cal-score" class="stat-value">-</span></div>
                    </div>
                    <div class="info" style="margin-top:10px; text-align:center; color:#00e676;">
                        This score would remain if the sound stayed at this volume throughout.
                    </div>
                </div>
                <div class="card" style="border: 2px solid #00e676;">
                    <h3 style="margin-top:0; color:#00e676; font-size: 1.1em;">Smart Training</h3>
                    <div class="info" style="margin-bottom:10px;">
                        Start the model at different RPMs and teach the machine the three main points. The system calculates the exact characteristics from these.
                    </div>
                    
                    <div style="display: flex; flex-direction: column; gap: 10px;">
                        <div>
                            <button id="train-btn-0" class="btn" 
                                onmousedown="startTraining(0)" onmouseup="stopTraining()"
                                ontouchstart="startTraining(0)" ontouchend="stopTraining()"
                                style="background:#00c853; font-weight: bold; margin-top:0;">
                                1. LOW / IDLE (9.5 POINTS)
                            </button>
                            <div id="train-info-0" class="info" style="text-align:center;">-</div>
                        </div>
                        <div>
                            <button id="train-btn-1" class="btn" 
                                onmousedown="startTraining(1)" onmouseup="stopTraining()"
                                ontouchstart="startTraining(1)" ontouchend="stopTraining()"
                                style="background:#ff9800; font-weight: bold; margin-top:0;">
                                2. MEDIUM THROTTLE (6.0 POINTS)
                            </button>
                            <div id="train-info-1" class="info" style="text-align:center;">-</div>
                        </div>
                        <div>
                            <button id="train-btn-2" class="btn" 
                                onmousedown="startTraining(2)" onmouseup="stopTraining()"
                                ontouchstart="startTraining(2)" ontouchend="stopTraining()"
                                style="background:#d50000; font-weight: bold; margin-top:0; color:white;">
                                3. FULL THROTTLE (3.0 POINTS)
                            </button>
                            <div id="train-info-2" class="info" style="text-align:center;">-</div>
                        </div>
                    </div>
                    
                    <div id="train-status" style="text-align:center; margin-top:10px; font-weight:bold; height:20px; font-size: 0.9em; color:#00e676;">Press and hold the buttons to perform the measurements.</div>
                </div>
            </div>
        </div>
        
        <div id="doppler" class="content">
            <div class="tablet-grid-2">
                <div class="card" style="padding:6px 8px;">
                    <div class="stats" style="margin-bottom:4px;">
                        <div class="stat-item">Max Speed<br><span id="doppler-max-speed" class="stat-value">0 km/h</span></div>
                        <div class="stat-item">Center Freq<br><span id="doppler-center-freq" class="stat-value">0 Hz</span></div>
                    </div>
                    <div class="chart-container">
                        <div class="chart-box">
                            <canvas id="dopplerChart"></canvas>
                        </div>
                    </div>
                </div>
                <div class="card">
                    <h3 style="margin:0 0 10px 0; color:#2196F3; font-size: 1em;">Speed Calculator</h3>
                    <div class="form-group">
                        <label>Model distance (m)</label>
                        <input type="number" id="dop-dist" value="100" onchange="calculateDopplerSpeed()">
                    </div>
                    <div class="info">Estimated distance of the closest point (CPA).</div>
                </div>
            </div>
        </div>

        <div id="network" class="content">
            <div class="tablet-grid-2">
                <div class="card">
                    <h3 style="margin:0 0 10px 0; color:#00e676; font-size: 1em;">WiFi Client (Internet)</h3>
                    <div id="sta-info" class="info" style="color:#eee; line-height:1.6;">-</div>
                    <button id="retry-wifi-btn" class="btn" onclick="retryWifi()" style="display:none; background:#2196F3; margin-top:10px;">Retry connection</button>
                </div>
                <div class="card">
                    <h3 style="margin:0 0 10px 0; color:#00e676; font-size: 1em;">Cloud Sync Diagnostics (Supabase)</h3>
                    <div id="cloud-diag-info" class="info" style="color:#eee; line-height:1.6; font-size:0.9em;">-</div>
                    <button id="test-cloud-btn" class="btn" onclick="testCloudConnection()" style="background:#2196F3; margin-top:10px; font-size:0.9em; padding:8px;">Test Cloud Connection</button>
                </div>
                <div class="card">
                    <h3 style="margin:0 0 10px 0; color:#00e676; font-size: 1em;">Access Point (Internal)</h3>
                    <div id="ap-info" class="info" style="color:#eee; line-height:1.6;">-</div>
                    <div id="ap-clients" style="margin-top:10px; font-size:0.9em; color:#aaa;"></div>
                </div>
                <div class="card">
                    <h3 style="margin:0 0 10px 0; color:#00e676; font-size: 1em;">🎮 Remote Controller (ESP-NOW)</h3>
                    <div id="remote-diag-info" class="info" style="color:#eee; line-height:1.6; font-size:0.9em;">-</div>
                    <div id="remote-buttons-visual" style="margin-top:10px; display:flex; gap:8px;">
                        <div id="rc-btn-start" style="flex:1; text-align:center; padding:8px 4px; border-radius:6px; background:#222; border:1px solid #444; color:#666; font-weight:bold; font-size:0.85em; transition: all 0.2s ease;">START</div>
                        <div id="rc-btn-pause" style="flex:1; text-align:center; padding:8px 4px; border-radius:6px; background:#222; border:1px solid #444; color:#666; font-weight:bold; font-size:0.85em; transition: all 0.2s ease;">PAUSE</div>
                        <div id="rc-btn-stop" style="flex:1; text-align:center; padding:8px 4px; border-radius:6px; background:#222; border:1px solid #444; color:#666; font-weight:bold; font-size:0.85em; transition: all 0.2s ease;">STOP</div>
                    </div>
                </div>
                <div class="card" style="border: 1px solid #333; font-size: 0.85em;">
                    <h3 style="color: #00e676; margin-top: 0; font-size: 1.1em;">System Information</h3>
                    <div style="display: flex; flex-direction: column; gap: 5px; color: #bbb;">
                        <div>Remote Controller: <span id="sys-remote-status-net-admin" style="color: #eee;">-</span></div>
                        <div>Free RAM: <span id="sys-heap-net-admin" style="color: #eee;">-</span> KB</div>
                        <div>Total PSRAM: <span id="sys-psram-total-net-admin" style="color: #eee;">-</span> KB</div>
                        <div>Free PSRAM: <span id="sys-psram-free-net-admin" style="color: #eee;">-</span> KB</div>
                        <div>CPU Load: <span id="sys-cpu-net-admin" style="color: #eee;">-</span> %</div>
                    </div>
                </div>
            </div>
            <div class="card" style="margin-top:10px;">
                <h3 style="margin:0 0 10px 0; color:#00e676; font-size: 1em;">Recent Visitors</h3>
                <div id="visitor-log" style="font-size:0.85em; color:#bbb;"></div>
            </div>
        </div>

        <div id="config" class="content">
            <div class="card">
                <form id="configForm">
                    <div class="form-grid-2">
                        <div>
                            <div class="form-group">
                                <label>Measurement length (seconds)</label>
                                <input type="number" name="duration_sec" id="f-dur">
                            </div>
                            <div class="form-group">
                                <label>Exchange Rate (dB / doubling)</label>
                                <select name="exchange_rate" id="f-exch">
                                    <option value="3">3.0 (Strict)</option>
                                    <option value="4">4.0</option>
                                    <option value="5">5.0</option>
                                    <option value="6">6.0 (Linear)</option>
                                </select>
                            </div>
                            <div class="form-group">
                                <label>
                                    <input type="checkbox" name="show_indicator" id="f-ind" style="width: auto;"> Dual Mode LED Display (Score & Live Noise Level)
                                </label>
                                <div class="info">Ha be van kapcsolva (Dual Mode): a fizikai 7-szegmenses LED kijelző mérés közben felváltva mutatja a hátralévő pontszámot (10 mp) és a pillanatnyi zajszint skáláját (30 mp). Ha ki van kapcsolva: folyamatosan csak a hátralévő pontszámot / visszaszámlálót jelzi ki.</div>
                            </div>
                            <hr style="border: 0; border-top: 1px solid #333; margin: 20px 0;">
                            <div style="color: #00e676; font-weight: bold; margin-bottom: 10px;">Engine Sound Filter (FFT)</div>
                            <div class="form-group">
                                <label>Minimum Frequency (Hz)</label>
                                <input type="number" name="min_freq" id="f-minf" min="20" max="8000">
                            </div>
                            <div class="form-group">
                                <label>Maximum Frequency (Hz)</label>
                                <input type="number" name="max_freq" id="f-maxf" min="20" max="8000">
                            </div>
                            <hr style="border: 0; border-top: 1px solid #333; margin: 20px 0;">
                            <div style="color: #00e676; font-weight: bold; margin-bottom: 10px;">RPM Measurement</div>
                            <div class="form-group">
                                <label>Measurement Mode</label>
                                <select name="rpm_mode" id="f-rpm-m">
                                    <option value="0">Disabled</option>
                                    <option value="1">Propeller-based</option>
                                    <option value="2">Engine (combustion) based</option>
                                </select>
                            </div>
                            <div class="form-group">
                                <label>Number of Propeller Blades</label>
                                <input type="number" name="prop_blades" id="f-rpm-pb" min="1" max="5">
                            </div>
                            <div class="form-group">
                                <label>Number of Cylinders</label>
                                <input type="number" name="engine_cylinders" id="f-rpm-ec" min="1" max="12">
                            </div>
                            <div class="form-group">
                                <label>Stroke (2/4)</label>
                                <select name="engine_strokes" id="f-rpm-es">
                                    <option value="2">2-stroke</option>
                                    <option value="4">4-stroke</option>
                                </select>
                            </div>
                            <div class="form-group">
                                <label>Maximum RPM Limit (RPM, default: 10000)</label>
                                <input type="number" name="max_rpm_limit" id="f-rpm-max" min="1000" max="25000" step="500">
                            </div>
                            <div class="form-group" style="margin-top: 10px;">
                                <label style="display:flex; align-items:center; gap:8px; cursor:pointer;">
                                    <input type="checkbox" name="hps_enabled" id="f-rpm-hps" style="width:auto; margin:0;">
                                    <span>Enable Harmonic Comb (HPS) Music & Noise Filter</span>
                                </label>
                            </div>
                            <div class="info" style="margin-top:-5px; margin-bottom:15px; font-size:0.8em; color:#888;">
                                HPS szűrő: Több harmonikus egyidejű szorzatával kiszűri a hangos zenét, dobokat és a nem motor-eredetű zajokat (Freestyle kűrhöz ajánlott). Kikapcsolva hagyományos csúcskeresést használ.
                            </div>
                        </div>

                        <div>
                            <div style="color: #2196F3; font-weight: bold; margin-bottom: 10px;">Advanced Operational Settings</div>
                            <div class="form-group" style="display:flex; align-items:center; gap:10px;">
                                <input type="checkbox" name="auto_increment_pilot" id="f-auto-inc-plt" style="width:auto; margin:0;">
                                <label for="f-auto-inc-plt" style="margin:0;">Auto-increment Pilot Number on Start</label>
                            </div>
                            <div class="info" style="margin-top:-5px; margin-bottom:15px; font-size:0.8em; color:#888;">Ha aktív, a mérés indításakor a sorszám automatikusan növekszik (+1) a beállított értéktől.</div>
                            <div class="form-group">
                                <label>Data Upload Mode</label>
                                <select name="upload_mode" id="f-up-mode">
                                    <option value="0">Automatic (after measurement)</option>
                                    <option value="1">Manual (only on request)</option>
                                </select>
                            </div>
                            <div class="form-group">
                                <label>Auto-Reset to Ready State (seconds, 0=Off)</label>
                                <input type="number" name="auto_back_sec" id="f-back-sec" min="0" max="3600">
                            </div>
                            <div class="form-group">
                                <label>Sudden Noise Pause Multiplier (10s baseline, 0=Off, default: 4.0)</label>
                                <input type="number" name="noise_multiplier" id="f-noise-mult" min="0" max="20" step="0.5">
                            </div>
                            <div class="info" style="margin-top:-5px; margin-bottom:15px; font-size:0.8em; color:#888;">
                                Hirtelen zaj miatti szüneteltetés: Ha a mért motorzaj az utolsó 10 másodperc normál ingadozásának N-szeresével kiugrik, a mérés szünetre áll.
                            </div>
                            <div class="form-group" style="display:flex; align-items:center; gap:10px;">
                                <input type="checkbox" name="has_button" id="f-has-btn" style="width:auto; margin:0;">
                                <label for="f-has-btn" style="margin:0;">Physical Pushbutton Installed (GPIO 13)</label>
                            </div>
                            <div class="form-group" style="display:flex; align-items:center; gap:10px;">
                                <input type="checkbox" name="esp_now_enabled" id="f-espnow-en" style="width:auto; margin:0;">
                                <label for="f-espnow-en" style="margin:0;">Enable Remote Controller (ESP-NOW)</label>
                            </div>
                            <div class="form-group">
                                <label>Buzzer Volume (0=Mute, 100=Max %)</label>
                                <div style="display:flex; align-items:center; gap:10px;">
                                    <input type="range" name="buzzer_volume" id="f-buzz-vol" min="0" max="100" step="5" style="flex:1;" oninput="document.getElementById('f-buzz-vol-val').innerText = this.value + '%'" onchange="testBuzzerVolume(this.value)">
                                    <span style="min-width:45px; text-align:right; font-size:0.9em; color:#888;" id="f-buzz-vol-val">100%</span>
                                </div>
                            </div>
                            <div class="form-group" style="display:flex; align-items:center; gap:10px;">
                                <input type="checkbox" name="wind_filter_enabled" id="f-wind-en" style="width:auto; margin:0;">
                                <label for="f-wind-en" style="margin:0;">Enable Enhanced Wind Filtering</label>
                            </div>
                            <hr style="border: 0; border-top: 1px solid #333; margin: 20px 0;">
                            <div style="color: #00e676; font-weight: bold; margin-bottom: 10px;">Auto Start / Auto Stop by Noise Level</div>
                            <div class="form-group" style="display:flex; align-items:center; gap:10px;">
                                <input type="checkbox" name="auto_start_stop_enabled" id="f-asst-en" style="width:auto; margin:0;">
                                <label for="f-asst-en" style="margin:0;">Enable Noise-Level Auto Start / Auto Stop</label>
                            </div>
                            <div class="form-group">
                                <label>Auto-Stop dB Threshold (if &lt; X dB for 30s, default: 65 dB)</label>
                                <input type="number" name="auto_stop_db" id="f-astop-db" min="35" max="110" step="1">
                            </div>
                            <div class="form-group">
                                <label>Auto-Start dB Threshold (if &gt; Y dB for 10s, default: 80 dB)</label>
                                <input type="number" name="auto_start_db" id="f-astart-db" min="40" max="120" step="1">
                            </div>
                        </div>
                    </div>

                    <hr style="border: 0; border-top: 1px solid #333; margin: 20px 0;">
                    <div style="color: #2196F3; font-weight: bold; margin-bottom: 10px;">Idegen Modell Szűrés & Auto-Pause (Foreign Models)</div>
                    <div class="form-group" style="display:flex; align-items:center; gap:10px;">
                        <input type="checkbox" name="auto_pause_enabled" id="f-ap-en" style="width:auto; margin:0;">
                        <label for="f-ap-en" style="margin:0;">Idegen modell szűrése & Auto-Pause (Több modell a légtérben)</label>
                    </div>
                    <div class="form-group">
                        <label>Auto-Pause Érzékenység (0=Szigorú, 100=Megengedő)</label>
                        <input type="range" name="auto_pause_sensitivity" id="f-ap-sens" min="0" max="100" step="1" oninput="document.getElementById('f-ap-sens-val').innerText = this.value">
                        <div style="text-align:right; font-size:0.8em; color:#888;" id="f-ap-sens-val">50</div>
                    </div>
                    <div class="info">Kikapcsolva (alapértelmezett, 1 modell): A rendszer a repülőgép teljes hangját méri és pontozza, a manővereket, gázadásokat és irányváltásokat sosem szűri ki vagy csillapítja. Bekapcsolva (több modell): A kettős harmónikus követő kiszűri a légtérben repülő idegen modell hangját.</div>
                    
                    <hr style="border: 0; border-top: 1px solid #333; margin: 20px 0;">
                    <div style="color: #ff9800; font-weight: bold; margin-bottom: 10px;">Trained Measurement Points (Manual Correction)</div>
                    <div class="tablet-grid-3">
                        <div class="form-group">
                            <label>Point 1 (9.5) RMS</label>
                            <input type="number" name="t_rms_0" id="f-trms0">
                        </div>
                        <div class="form-group">
                            <label>Point 2 (6.0) RMS</label>
                            <input type="number" name="t_rms_1" id="f-trms1">
                        </div>
                        <div class="form-group">
                            <label>Point 3 (3.0) RMS</label>
                            <input type="number" name="t_rms_2" id="f-trms2">
                        </div>
                    </div>
                    
                    <hr style="border: 0; border-top: 1px solid #333; margin: 20px 0;">
                    <div style="color: #f44336; font-weight: bold; margin-bottom: 10px;">System & Network Parameters</div>
                    <div class="form-grid-2">
                        <div>
                            <div class="form-group">
                                <label>Admin Access Password</label>
                                <input type="password" name="admin_pass" id="f-apass">
                            </div>
                            <div class="form-group">
                                <label>Device Access Point (AP) Name</label>
                                <input type="text" name="ap_ssid" id="f-ap_ssid">
                            </div>
                            <div class="form-group">
                                <label>Device Access Point (AP) Password</label>
                                <input type="password" name="ap_pass" id="f-ap_pass">
                            </div>
                            <div class="form-group">
                                <label>Device ID</label>
                                <input type="text" name="device_id" id="f-devid">
                            </div>
                        </div>
                        <div>
                            <div class="form-group">
                                <label>WiFi Network (Client) SSID</label>
                                <div style="display:flex; gap:5px;">
                                    <input type="text" name="wifi_ssid" id="f-wssid" list="wifi-list">
                                    <button type="button" onclick="scanWifi()" style="width:auto; padding:5px 10px; margin:0; font-size:0.8em; background:#2196F3; color:white;">Scan</button>
                                </div>
                            </div>
                            <div class="form-group">
                                <label>WiFi Network (Client) Password</label>
                                <input type="password" name="wifi_pass" id="f-wpass">
                            </div>
                            <div class="form-group">
                                <label>WiFi Hotspot (Fallback) SSID</label>
                                <div style="display:flex; gap:5px;">
                                    <input type="text" name="fallback_ssid" id="f-fssid" list="wifi-list">
                                    <button type="button" onclick="scanWifi()" style="width:auto; padding:5px 10px; margin:0; font-size:0.8em; background:#2196F3; color:white;">Scan</button>
                                </div>
                            </div>
                            <div class="form-group">
                                <label>WiFi Hotspot (Fallback) Password</label>
                                <input type="password" name="fallback_pass" id="f-fpass">
                            </div>
                            <div style="margin: 5px 0 15px 0;">
                                <button type="button" class="btn retry-wifi-btn" onclick="retryWifi()" style="background:#2196F3; font-size:0.85em; padding:8px 12px; margin:0; width:auto;">WiFi Újracsatlakozás indítása</button>
                            </div>
                        </div>
                    </div>
                    
                    <div class="form-group">
                        <label>Supabase REST URL</label>
                        <input type="text" name="supabase_url" id="f-surl">
                    </div>
                    <div class="form-group">
                        <label>Supabase Anon/API Key</label>
                        <input type="password" name="supabase_key" id="f-skey">
                    </div>
                    
                    <datalist id="wifi-list"></datalist>
                    <div class="btn-group" style="margin-top:15px;">
                        <button type="button" class="btn btn-save" style="background: #2196F3; margin-top:0;" onclick="saveConfig()">Save Settings</button>
                        <button type="button" class="btn btn-save" style="background: #f44336; margin-top:0;" onclick="saveConfig()">System Save</button>
                    </div>
                </form>

                <div class="card" style="margin-top: 30px; border: 1px solid #333; font-size: 0.85em;">
                    <h3 style="color: #00e676; margin-top: 0; font-size: 1.1em;">System Information</h3>
                    <div style="display: flex; flex-direction: column; gap: 5px; color: #bbb;">
                        <div>Free RAM: <span id="sys-heap" style="color: #eee;">-</span> KB</div>
                        <div>Total PSRAM: <span id="sys-psram-total" style="color: #eee;">-</span> KB</div>
                        <div>Free PSRAM: <span id="sys-psram-free" style="color: #eee;">-</span> KB</div>
                        <div>Flash (LittleFS): <span id="sys-fs-used" style="color: #eee;">-</span> / <span id="sys-fs-total" style="color: #eee;">-</span> KB</div>
                    </div>
                </div>
            </div>
        </div>
        <div style="text-align: center; margin-top: 30px; border-top: 1px solid #333; padding-top: 10px;">
            <a href="/" style="color: #00e676; text-decoration: none; font-size: 0.9em; font-weight: bold;">← Back to Measurement Panel</a>
        </div>
    </div>

    <script>
        function logDbg(msg, isErr) {
            const box = document.getElementById('debug-log-content');
            if (box) {
                const time = new Date().toTimeString().split(' ')[0];
                const color = isErr ? '#f44336' : '#00e676';
                box.innerHTML = `<div style="color:${color};">[${time}] ${msg}</div>` + box.innerHTML;
            }
            if (isErr) console.error(msg); else console.log(msg);
        }

        window.onerror = function(msg, url, line, col, error) {
            logDbg(`JS HIBA: ${msg} (L${line})`, true);
            return false;
        };

        window.addEventListener('unhandledrejection', function(event) {
            logDbg(`PROMISE HIBA: ${event.reason}`, true);
        });

        function showTab(id) {
            logDbg("Fül választás: " + id);
            try {
                document.querySelectorAll('.content').forEach(c => {
                    c.style.display = (c.id === id) ? 'block' : 'none';
                    if (c.id === id) c.classList.add('active');
                    else c.classList.remove('active');
                });
                document.querySelectorAll('.tab').forEach(t => {
                    const oc = t.getAttribute('onclick') || '';
                    if (oc.indexOf("'" + id + "'") !== -1 || oc.indexOf('"' + id + '"') !== -1) {
                        t.classList.add('active');
                    } else {
                        t.classList.remove('active');
                    }
                });
                
                if (id === 'live' && typeof redrawCharts === 'function') setTimeout(redrawCharts, 50);
                if (id === 'config' && typeof fetchConfig === 'function') fetchConfig();
                if (id === 'history' && typeof fetchHistory === 'function') fetchHistory();
            } catch (e) {
                logDbg("showTab hiba: " + e, true);
            }
        }

        async function scanWifi() {
            const btn = event.target;
            const originalText = btn.innerText;
            btn.innerText = "...";
            btn.disabled = true;
            try {
                const response = await fetch('/api/scan');
                const data = await response.json();
                const list = document.getElementById('wifi-list');
                list.innerHTML = "";
                if (data.networks) {
                    const unique = [...new Set(data.networks)];
                    unique.forEach(ssid => {
                        const opt = document.createElement('option');
                        opt.value = ssid;
                        list.appendChild(opt);
                    });
                }
            } catch (e) { console.error(e); }
            btn.innerText = originalText;
            btn.disabled = false;
        }

        let configData = { reference_rms: 30000, background_rms: 500, min_freq: 100, max_freq: 5000 };
        let chartMode = 'db'; // 'db' (alapértelmezett logaritmikus) vagy 'rms'
        let lastCurveData = null, lastRemData = null, lastStep = 1, lastPausedData = null, lastFreqData = null;
        let activeHistData = null, activeCompareDataA = null, activeCompareDataB = null;

        function parseArrayField(val) {
            if (!val) return [];
            if (Array.isArray(val)) return val;
            if (typeof val === 'string') {
                try {
                    const p = JSON.parse(val);
                    if (Array.isArray(p)) return p;
                } catch(e) {}
                try {
                    const a = val.replace(/[\[\]]/g, '').split(',').map(Number).filter(n => !isNaN(n));
                    if (a.length > 0) return a;
                } catch(e) {}
            }
            return [];
        }

        function rmsToDb(rms) {
            if (!rms || rms < 1) return 30.0;
            let db = 120.0 + 20.0 * Math.log10(rms / 8388608.0);
            return Math.max(30.0, Math.min(130.0, db));
        }

        function setChartMode(mode) {
            chartMode = mode;
            const btnRms = document.getElementById('btn-scale-rms');
            const btnDb = document.getElementById('btn-scale-db');
            const lbl = document.getElementById('chart-scale-label');
            const mUnit = document.getElementById('meter-unit-label');
            if (btnRms && btnDb) {
                if (mode === 'db') {
                    btnDb.style.background = '#2196F3'; btnDb.style.color = 'white';
                    btnRms.style.background = '#333'; btnRms.style.color = '#aaa';
                    if (lbl) lbl.innerText = "SOUND PRESSURE (dB SPL)";
                    if (mUnit) mUnit.innerText = "dB SPL";
                } else {
                    btnRms.style.background = '#2196F3'; btnRms.style.color = 'white';
                    btnDb.style.background = '#333'; btnDb.style.color = '#aaa';
                    if (lbl) lbl.innerText = "NOISE CURVE (RMS)";
                    if (mUnit) mUnit.innerText = "LEVEL";
                }
            }
            if (lastCurveData) {
                drawChart('rmsChart', lastCurveData, lastRemData, lastStep, lastPausedData, lastFreqData);
            } else {
                drawChart('rmsChart', [], [], 1, [], []);
            }
            if (activeHistData && activeHistData.curve) {
                drawChart('histChart', activeHistData.curve, activeHistData.remaining_curve, activeHistData.step || 1, activeHistData.paused_curve, activeHistData.freq_curve);
            }
            if (activeCompareDataA && activeCompareDataB) {
                drawCompareChart('histChart', activeCompareDataA, activeCompareDataB);
            }
        }

        function drawChart(canvasId, data, remData, step, pausedData, freqData) {
            if (canvasId === 'rmsChart') {
                lastCurveData = data; lastRemData = remData; lastStep = step; lastPausedData = pausedData; lastFreqData = freqData;
            }
            const canvas = document.getElementById(canvasId);
            if (!canvas) return;
            const ctx = canvas.getContext('2d');
            const dpr = window.devicePixelRatio || 1;
            const clientW = canvas.clientWidth || (canvas.parentElement ? canvas.parentElement.clientWidth : 0) || 300;
            const clientH = canvas.clientHeight || (canvas.parentElement ? canvas.parentElement.clientHeight : 0) || 300;
            if (canvas.width !== Math.round(clientW * dpr) || canvas.height !== Math.round(clientH * dpr)) {
                canvas.width = Math.round(clientW * dpr);
                canvas.height = Math.round(clientH * dpr);
            }
            ctx.save();
            ctx.scale(dpr, dpr);
            ctx.clearRect(0, 0, clientW, clientH);
            
            const padding = { top: 20, right: 15, bottom: 28, left: 45 };
            const graphWidth = clientW - padding.left - padding.right;
            const graphHeight = clientH - padding.top - padding.bottom;
            if (graphWidth <= 0 || graphHeight <= 0) {
                ctx.restore();
                return;
            }

            const isDataEmpty = (!data || data.length === 0);

            // --- dB SPL NÉZET ---
            if (chartMode === 'db') {
                const minDb = 40;
                const maxDb = 120;
                const getYDb = (db) => padding.top + graphHeight - ((db - minDb) * (graphHeight / (maxDb - minDb)));

                // Rács és skála
                ctx.strokeStyle = '#282828'; ctx.lineWidth = 1;
                [40, 60, 80, 100, 120].forEach(d => {
                    const y = getYDb(d);
                    ctx.fillStyle = '#888'; ctx.font = '11px sans-serif'; ctx.textAlign = 'right';
                    ctx.fillText(d + 'dB', padding.left - 5, y + 4);
                    ctx.beginPath(); ctx.moveTo(padding.left, y); ctx.lineTo(padding.left + graphWidth, y); ctx.stroke();
                });

                ctx.strokeStyle = '#444'; ctx.lineWidth = 1;
                ctx.beginPath();
                ctx.moveTo(padding.left, padding.top); ctx.lineTo(padding.left, padding.top + graphHeight);
                ctx.lineTo(padding.left + graphWidth, padding.top + graphHeight);
                ctx.stroke();

                // Időtengely
                const totalSec = isDataEmpty ? 60 : Math.max(10, Math.ceil((data.length * 100 * (step || 1)) / 1000));
                ctx.fillStyle = '#888'; ctx.font = '11px sans-serif'; ctx.textAlign = 'center';
                ctx.fillText('0s', padding.left, padding.top + graphHeight + 18);
                ctx.fillText((totalSec * 0.5).toFixed(0) + 's', padding.left + graphWidth * 0.5, padding.top + graphHeight + 18);
                ctx.fillText(totalSec.toFixed(0) + 's', padding.left + graphWidth, padding.top + graphHeight + 18);

                // Alapzaj vonal dB-ben
                const bgDb = configData.background_rms ? rmsToDb(configData.background_rms) : 48.0;
                const bgY = getYDb(bgDb);
                ctx.strokeStyle = '#4caf50'; ctx.setLineDash([4, 4]); ctx.lineWidth = 1;
                ctx.beginPath(); ctx.moveTo(padding.left, bgY); ctx.lineTo(padding.left + graphWidth, bgY); ctx.stroke();
                ctx.fillStyle = '#4caf50'; ctx.textAlign = 'left'; ctx.font = '10px sans-serif';
                ctx.fillText('Bg: ' + Math.round(bgDb) + ' dB', padding.left + 6, bgY - 4);
                ctx.setLineDash([]);

                const validTrained = (configData.trained_points && Array.isArray(configData.trained_points)) ? configData.trained_points.filter(p => p && p.rms > 0) : [];
                if (validTrained.length > 0) {
                    const ptColors = ['#81c784', '#ffb74d', '#e57373'];
                    validTrained.forEach((p, idx) => {
                        const ptDb = rmsToDb(p.rms);
                        const ptY = getYDb(ptDb);
                        const col = ptColors[idx % ptColors.length];
                        const sc = (p.score !== undefined) ? p.score.toFixed(1) : (idx === 0 ? '9.5' : (idx === 1 ? '6.0' : '3.0'));
                        ctx.strokeStyle = col; ctx.setLineDash([5, 4]); ctx.lineWidth = 1.2;
                        ctx.beginPath(); ctx.moveTo(padding.left, ptY); ctx.lineTo(padding.left + graphWidth, ptY); ctx.stroke();
                        ctx.fillStyle = col; ctx.textAlign = 'left'; ctx.font = 'bold 10px sans-serif';
                        ctx.fillText(`Pt ${idx + 1} (${sc}p): ${Math.round(ptDb)} dB`, padding.left + 6, ptY - 4);
                    });
                    ctx.setLineDash([]);
                } else {
                    const refDb = configData.reference_rms ? rmsToDb(configData.reference_rms) : 94.0;
                    const refY = getYDb(refDb);
                    ctx.strokeStyle = '#f44336'; ctx.setLineDash([5, 4]); ctx.lineWidth = 1.5;
                    ctx.beginPath(); ctx.moveTo(padding.left, refY); ctx.lineTo(padding.left + graphWidth, refY); ctx.stroke();
                    ctx.fillStyle = '#f44336'; ctx.textAlign = 'left'; ctx.font = 'bold 11px sans-serif';
                    ctx.fillText('Ref: ' + Math.round(refDb) + ' dB', padding.left + 6, refY - 5);
                    ctx.setLineDash([]);
                }

                if (isDataEmpty) {
                    ctx.fillStyle = '#888'; ctx.font = 'italic 13px sans-serif'; ctx.textAlign = 'center';
                    if (canvasId === 'histChart') {
                        ctx.fillText('Nincs rögzített részletes görbe adat ehhez a méréshez', padding.left + graphWidth / 2, padding.top + graphHeight / 2);
                    } else {
                        ctx.fillText('MÉRÉSRE KÉSZ — Nyomd meg a START MEASUREMENT gombot', padding.left + graphWidth / 2, padding.top + graphHeight / 2);
                    }
                    ctx.restore();
                    return;
                }

                const stepX = (data.length > 1) ? (graphWidth / (data.length - 1)) : graphWidth;
                const getX = (i) => padding.left + (data.length > 1 ? i * stepX : graphWidth / 2);

                // Szünetek
                if (pausedData && pausedData.length > 0) {
                    ctx.fillStyle = 'rgba(255, 152, 0, 0.15)';
                    let inPause = false, startX = 0;
                    for (let i = 0; i < pausedData.length; i++) {
                        if (pausedData[i] && !inPause) { inPause = true; startX = getX(i); }
                        else if (!pausedData[i] && inPause) {
                            inPause = false; let endX = getX(i);
                            ctx.fillRect(startX, padding.top, endX - startX, graphHeight);
                        }
                    }
                    if (inPause) ctx.fillRect(startX, padding.top, getX(pausedData.length - 1) - startX, graphHeight);
                }

                // RPM görbe
                if (freqData && freqData.length > 0 && configData.rpm_mode > 0) {
                    const blades = configData.prop_blades || 2;
                    const maxRpm = configData.max_rpm_limit || 10000;
                    ctx.strokeStyle = 'rgba(33, 150, 243, 0.35)'; ctx.lineWidth = 1.5; ctx.setLineDash([3, 3]); ctx.beginPath();
                    let firstRpm = true;
                    freqData.forEach((f, i) => {
                        if (f > 0) {
                            let rpm = (f * 60) / blades;
                            if (rpm > maxRpm) rpm = maxRpm;
                            const x = getX(i);
                            const y = padding.top + graphHeight - (rpm * (graphHeight / maxRpm));
                            if (firstRpm) { ctx.moveTo(x, y); firstRpm = false; } else ctx.lineTo(x, y);
                        }
                    });
                    ctx.stroke(); ctx.setLineDash([]);
                }

                // Területkitöltés (Gradient)
                if (data.length > 1) {
                    const grad = ctx.createLinearGradient(0, padding.top, 0, padding.top + graphHeight);
                    grad.addColorStop(0, 'rgba(0, 230, 118, 0.35)');
                    grad.addColorStop(1, 'rgba(0, 230, 118, 0.02)');
                    ctx.fillStyle = grad;
                    ctx.beginPath();
                    ctx.moveTo(getX(0), padding.top + graphHeight);
                    data.forEach((v, i) => {
                        const db = rmsToDb(v);
                        ctx.lineTo(getX(i), getYDb(db));
                    });
                    ctx.lineTo(getX(data.length - 1), padding.top + graphHeight);
                    ctx.closePath();
                    ctx.fill();
                }

                // dB SPL Hangnyomás főkörvonal
                ctx.strokeStyle = '#00e676'; ctx.lineWidth = 2.5; ctx.beginPath();
                data.forEach((v, i) => { 
                    const db = rmsToDb(v);
                    const x = getX(i), y = getYDb(db); 
                    if (i === 0) ctx.moveTo(x, y); else ctx.lineTo(x, y); 
                });
                ctx.stroke();

                // Aktuális mérési fej pont
                if (data.length > 0) {
                    const lastIdx = data.length - 1;
                    const lastDb = rmsToDb(data[lastIdx]);
                    const lx = getX(lastIdx), ly = getYDb(lastDb);
                    ctx.fillStyle = '#00e676'; ctx.beginPath(); ctx.arc(lx, ly, 4, 0, Math.PI * 2); ctx.fill();
                    ctx.strokeStyle = '#fff'; ctx.lineWidth = 1.5; ctx.stroke();
                }

                // Remaining pontszám görbe
                if (remData && remData.length > 0) {
                    ctx.strokeStyle = '#ff9800'; ctx.lineWidth = 1.8; ctx.setLineDash([4, 3]); ctx.beginPath();
                    remData.forEach((v, i) => {
                        const x = getX(i);
                        const y = padding.top + graphHeight - (v * (graphHeight / 10));
                        if (i === 0) ctx.moveTo(x, y); else ctx.lineTo(x, y);
                    });
                    ctx.stroke(); ctx.setLineDash([]);
                }
                ctx.restore();
                return;
            }

            // --- RMS NÉZET ---
            const validTrainedRMS = (configData.trained_points && Array.isArray(configData.trained_points)) ? configData.trained_points.filter(p => p && p.rms > 0) : [];
            let baseRef = 30000;
            if (validTrainedRMS.length > 0) {
                let maxT = 0;
                validTrainedRMS.forEach(p => { if (p.rms > maxT) maxT = p.rms; });
                baseRef = maxT;
            } else if (configData.reference_rms && configData.reference_rms > 0) {
                baseRef = configData.reference_rms;
            }
            let maxRMS = baseRef * 1.2;
            if (maxRMS < 2000) maxRMS = 2000;
            if (data && data.length > 0) {
                for (let i = 0; i < data.length; i++) {
                    if (data[i] > maxRMS) maxRMS = data[i] * 1.1;
                }
            }
            const getY = (v) => padding.top + graphHeight - (v * (graphHeight / maxRMS));

            // Rács és skála
            ctx.strokeStyle = '#282828'; ctx.lineWidth = 1;
            [0, 0.25, 0.5, 0.75, 1.0].forEach(ratio => {
                const y = padding.top + graphHeight * (1.0 - ratio);
                const val = Math.round(maxRMS * ratio);
                ctx.fillStyle = '#888'; ctx.font = '11px sans-serif'; ctx.textAlign = 'right';
                ctx.fillText(val > 9999 ? (val/1000).toFixed(0) + 'k' : val, padding.left - 5, y + 4);
                ctx.beginPath(); ctx.moveTo(padding.left, y); ctx.lineTo(padding.left + graphWidth, y); ctx.stroke();
            });

            ctx.strokeStyle = '#444'; ctx.lineWidth = 1;
            ctx.beginPath();
            ctx.moveTo(padding.left, padding.top); ctx.lineTo(padding.left, padding.top + graphHeight);
            ctx.lineTo(padding.left + graphWidth, padding.top + graphHeight);
            ctx.stroke();

            // Időtengely
            const totalSec = isDataEmpty ? 60 : Math.max(10, Math.ceil((data.length * 100 * (step || 1)) / 1000));
            ctx.fillStyle = '#888'; ctx.font = '11px sans-serif'; ctx.textAlign = 'center';
            ctx.fillText('0s', padding.left, padding.top + graphHeight + 18);
            ctx.fillText((totalSec * 0.5).toFixed(0) + 's', padding.left + graphWidth * 0.5, padding.top + graphHeight + 18);
            ctx.fillText(totalSec.toFixed(0) + 's', padding.left + graphWidth, padding.top + graphHeight + 18);

            // Alapzaj vonal RMS-ben
            const bgY = getY(configData.background_rms || 500);
            ctx.strokeStyle = '#4caf50'; ctx.setLineDash([4, 4]); ctx.lineWidth = 1;
            ctx.beginPath(); ctx.moveTo(padding.left, bgY); ctx.lineTo(padding.left + graphWidth, bgY); ctx.stroke();
            ctx.fillStyle = '#4caf50'; ctx.textAlign = 'left'; ctx.font = '10px sans-serif';
            ctx.fillText('Bg: ' + Math.round(configData.background_rms || 500), padding.left + 6, bgY - 4);
            ctx.setLineDash([]);

            if (validTrainedRMS.length > 0) {
                const ptColors = ['#81c784', '#ffb74d', '#e57373'];
                validTrainedRMS.forEach((p, idx) => {
                    const ptY = getY(p.rms);
                    const col = ptColors[idx % ptColors.length];
                    const sc = (p.score !== undefined) ? p.score.toFixed(1) : (idx === 0 ? '9.5' : (idx === 1 ? '6.0' : '3.0'));
                    ctx.strokeStyle = col; ctx.setLineDash([5, 4]); ctx.lineWidth = 1.2;
                    ctx.beginPath(); ctx.moveTo(padding.left, ptY); ctx.lineTo(padding.left + graphWidth, ptY); ctx.stroke();
                    ctx.fillStyle = col; ctx.textAlign = 'left'; ctx.font = 'bold 10px sans-serif';
                    ctx.fillText(`Pt ${idx + 1} (${sc}p): ` + Math.round(p.rms), padding.left + 6, ptY - 4);
                });
                ctx.setLineDash([]);
            } else {
                const refY = getY(configData.reference_rms || 30000);
                ctx.strokeStyle = '#f44336'; ctx.setLineDash([5, 4]); ctx.lineWidth = 1.5;
                ctx.beginPath(); ctx.moveTo(padding.left, refY); ctx.lineTo(padding.left + graphWidth, refY); ctx.stroke();
                ctx.fillStyle = '#f44336'; ctx.textAlign = 'left'; ctx.font = 'bold 11px sans-serif';
                ctx.fillText('Ref: ' + Math.round(configData.reference_rms || 30000), padding.left + 6, refY - 5);
                ctx.setLineDash([]);
            }

            if (isDataEmpty) {
                ctx.fillStyle = '#555'; ctx.font = 'italic 14px sans-serif'; ctx.textAlign = 'center';
                ctx.fillText('MÉRÉSRE KÉSZ — Nyomd meg a START MEASUREMENT gombot', padding.left + graphWidth / 2, padding.top + graphHeight / 2);
                ctx.restore();
                return;
            }

            const stepX = (data.length > 1) ? (graphWidth / (data.length - 1)) : graphWidth;
            const getX = (i) => padding.left + (data.length > 1 ? i * stepX : graphWidth / 2);

            // Szünetek
            if (pausedData && pausedData.length > 0) {
                ctx.fillStyle = 'rgba(255, 152, 0, 0.15)';
                let inPause = false, startX = 0;
                for (let i = 0; i < pausedData.length; i++) {
                    if (pausedData[i] && !inPause) { inPause = true; startX = getX(i); }
                    else if (!pausedData[i] && inPause) {
                        inPause = false; let endX = getX(i);
                        ctx.fillRect(startX, padding.top, endX - startX, graphHeight);
                    }
                }
                if (inPause) ctx.fillRect(startX, padding.top, getX(pausedData.length - 1) - startX, graphHeight);
            }

            // RPM görbe
            if (freqData && freqData.length > 0 && configData.rpm_mode > 0) {
                const blades = configData.prop_blades || 2;
                const maxRpm = configData.max_rpm_limit || 10000;
                ctx.strokeStyle = 'rgba(33, 150, 243, 0.35)'; ctx.lineWidth = 1.5; ctx.setLineDash([3, 3]); ctx.beginPath();
                let firstRpm = true;
                freqData.forEach((f, i) => {
                    if (f > 0) {
                        let rpm = (f * 60) / blades;
                        if (rpm > maxRpm) rpm = maxRpm;
                        const x = getX(i);
                        const y = padding.top + graphHeight - (rpm * (graphHeight / maxRpm));
                        if (firstRpm) { ctx.moveTo(x, y); firstRpm = false; } else ctx.lineTo(x, y);
                    }
                });
                ctx.stroke(); ctx.setLineDash([]);
            }

            // Területkitöltés
            if (data.length > 1) {
                const grad = ctx.createLinearGradient(0, padding.top, 0, padding.top + graphHeight);
                grad.addColorStop(0, 'rgba(33, 150, 243, 0.35)');
                grad.addColorStop(1, 'rgba(33, 150, 243, 0.02)');
                ctx.fillStyle = grad;
                ctx.beginPath();
                ctx.moveTo(getX(0), padding.top + graphHeight);
                data.forEach((v, i) => { ctx.lineTo(getX(i), getY(v)); });
                ctx.lineTo(getX(data.length - 1), padding.top + graphHeight);
                ctx.closePath();
                ctx.fill();
            }

            // Fő RMS vonal
            ctx.strokeStyle = '#2196F3'; ctx.lineWidth = 2.5; ctx.beginPath();
            data.forEach((v, i) => { const x = getX(i), y = getY(v); if (i === 0) ctx.moveTo(x, y); else ctx.lineTo(x, y); });
            ctx.stroke();

            // Aktuális pont
            if (data.length > 0) {
                const lastIdx = data.length - 1;
                const lx = getX(lastIdx), ly = getY(data[lastIdx]);
                ctx.fillStyle = '#2196F3'; ctx.beginPath(); ctx.arc(lx, ly, 4, 0, Math.PI * 2); ctx.fill();
                ctx.strokeStyle = '#fff'; ctx.lineWidth = 1.5; ctx.stroke();
            }

            // Remaining pontszám
            if (remData && remData.length > 0) {
                ctx.strokeStyle = '#ff9800'; ctx.lineWidth = 1.8; ctx.setLineDash([4, 3]); ctx.beginPath();
                remData.forEach((v, i) => {
                    const x = getX(i);
                    const y = padding.top + graphHeight - (v * (graphHeight / 10));
                    if (i === 0) ctx.moveTo(x, y); else ctx.lineTo(x, y);
                });
                ctx.stroke(); ctx.setLineDash([]);
            }
            ctx.restore();
        }

        function drawSpectrum(canvasId, spectrum) {
            const canvas = document.getElementById(canvasId);
            if (!canvas) return;
            const ctx = canvas.getContext('2d');
            if (canvas.width !== canvas.clientWidth) { canvas.width = canvas.clientWidth; canvas.height = canvas.clientHeight; }
            const w = canvas.width, h = canvas.height;
            ctx.fillStyle = '#1a1a1a'; ctx.fillRect(0, 0, w, h);
            if (!spectrum || spectrum.length === 0) return;
            const barWidth = w / spectrum.length;
            
            spectrum.forEach((v, i) => {
                const barHeight = (v / 255) * h;
                const freq = (i / spectrum.length) * 8000;
                const isFiltered = (configData.min_freq && freq < configData.min_freq) || (configData.max_freq && freq > configData.max_freq);
                
                if (isFiltered) {
                    ctx.fillStyle = '#441111'; // Filtered noise color
                } else {
                    const hue = 140 + (i / spectrum.length) * 100;
                    ctx.fillStyle = `hsl(${hue}, 80%, 50%)`;
                }
                ctx.fillRect(i * barWidth, h - barHeight, Math.max(1, barWidth - 1), barHeight);
            });

            if (configData.min_freq && configData.max_freq) {
                const minX = (configData.min_freq / 8000) * w, maxX = (configData.max_freq / 8000) * w;
                
                // Red overlays for filtered noise
                ctx.fillStyle = 'rgba(255, 0, 0, 0.1)';
                ctx.fillRect(0, 0, minX, h);
                ctx.fillRect(maxX, 0, w - maxX, h);
                
                // Allowed range highlight
                ctx.fillStyle = 'rgba(0, 230, 118, 0.05)';
                ctx.fillRect(minX, 0, maxX - minX, h);
                
                ctx.strokeStyle = 'rgba(0, 230, 118, 0.5)'; ctx.setLineDash([5, 5]);
                ctx.beginPath(); ctx.moveTo(minX, 0); ctx.lineTo(minX, h); ctx.stroke();
                ctx.beginPath(); ctx.moveTo(maxX, 0); ctx.lineTo(maxX, h); ctx.stroke();
                ctx.setLineDash([]);
                
                ctx.fillStyle = 'rgba(255, 82, 82, 0.8)'; ctx.font = 'bold 10px Arial';
                if (minX > 45) ctx.fillText('FILTERED NOISE', 5, h - 10);
                if (w - maxX > 45) ctx.fillText('FILTERED NOISE', maxX + 5, h - 10);
            }
            ctx.fillStyle = '#fff'; ctx.font = '10px Arial'; ctx.fillText('0 Hz', 5, 15); ctx.fillText('8000 Hz', w - 45, 15);
        }

        function drawFreqChart(canvasId, data, step) {
            const canvas = document.getElementById(canvasId);
            if (!canvas) return;
            const ctx = canvas.getContext('2d');
            const dpr = window.devicePixelRatio || 1;
            const rect = canvas.getBoundingClientRect();
            canvas.width = rect.width * dpr;
            canvas.height = rect.height * dpr;
            ctx.scale(dpr, dpr);
            ctx.clearRect(0, 0, rect.width, rect.height);
            const padding = { top: 20, right: 10, bottom: 30, left: 45 };
            const graphWidth = rect.width - padding.left - padding.right;
            const graphHeight = rect.height - padding.top - padding.bottom;
            if (!data || data.length < 2) return;
            let minF = 10000, maxF = 0;
            for (let f of data) { if (f > 0) { if (f < minF) minF = f; if (f > maxF) maxF = f; } }
            if (maxF === 0) { minF = 0; maxF = 1000; }
            const range = (maxF - minF) * 1.5 || 100;
            const baseF = minF - range * 0.2;
            const stepX = graphWidth / (data.length - 1);
            const getY = (v) => padding.top + graphHeight - ((v - baseF) * (graphHeight / range));
            const getX = (i) => padding.left + i * stepX;
            ctx.strokeStyle = '#333'; ctx.lineWidth = 1; ctx.beginPath();
            ctx.moveTo(padding.left, padding.top); ctx.lineTo(padding.left, padding.top + graphHeight);
            ctx.lineTo(padding.left + graphWidth, padding.top + graphHeight); ctx.stroke();
            ctx.fillStyle = '#888'; ctx.font = '10px sans-serif'; ctx.textAlign = 'right';
            ctx.fillText(Math.round(maxF) + 'Hz', padding.left - 5, padding.top + 5);
            ctx.fillText(Math.round(minF) + 'Hz', padding.left - 5, padding.top + graphHeight);
            ctx.strokeStyle = '#2196F3'; ctx.lineWidth = 2; ctx.beginPath();
            let first = true;
            data.forEach((v, i) => {
                if (v > 0) {
                    const x = getX(i); const y = getY(v);
                    if (first) { ctx.moveTo(x, y); first = false; } else ctx.lineTo(x, y);
                }
            });
            ctx.stroke();
        }

        function calculateDopplerSpeed() {
            if (!lastFreqData || lastFreqData.length < 10) return;
            let maxDrop = 0; let fHigh = 0, fLow = 0;
            for (let i = 5; i < lastFreqData.length - 5; i++) {
                let high = lastFreqData[i-5], low = lastFreqData[i+5];
                if (high > 0 && low > 0 && (high - low) > maxDrop) {
                    maxDrop = high - low; fHigh = high; fLow = low;
                }
            }
            if (maxDrop > 5) {
                const vs = 343; // Hangsebesseg
                const speedKMH = vs * (fHigh - fLow) / (fHigh + fLow) * 3.6;
                document.getElementById('doppler-max-speed').innerText = speedKMH.toFixed(1) + " km/h";
                document.getElementById('doppler-center-freq').innerText = Math.round((fHigh + fLow)/2) + " Hz";
            }
        }

        let isFetching = false;
        let fetchTimer = null;

        async function fetchData() {
            if (isFetching) return false;
            isFetching = true;
            let isRunningState = false;
            try {
                const response = await fetch('/api/data');
                const data = await response.json();
                const status = data.status, isRunning = (status === "running"), isPaused = (status === "paused"), isFinished = (status === "finished");
                isRunningState = isRunning;
                
                let scoreVal = data.final_remaining !== undefined ? data.final_remaining : (data.status === "idle" ? 10.0 : 0);
                if (isFinished) {
                    scoreVal = Math.ceil(scoreVal * 2) / 2; // Round up to nearest 0.5
                }
                const scoreStr = scoreVal.toFixed(1);

                const remBig = document.getElementById('rem-val-big');
                if(remBig) {
                    remBig.innerText = scoreStr;
                    remBig.style.fontSize = isFinished ? "4.2em" : "3.4em";
                    
                    remBig.classList.remove('blink');
                    if (scoreVal >= 9.5) remBig.style.color = "#00e676"; // Green
                    else if (scoreVal >= 6.5) remBig.style.color = "#ffff00"; // Yellow
                    else if (scoreVal >= 3.0) remBig.style.color = "#ff9800"; // Orange
                    else {
                        remBig.style.color = "#f44336"; // Red
                        if (isRunning || isPaused || isFinished) remBig.classList.add('blink');
                    }
                }

                if(document.getElementById('cal-rms')) document.getElementById('cal-rms').innerText = data.avg_rms || 0;
                if(document.getElementById('cal-score')) document.getElementById('cal-score').innerText = data.estimated_score !== undefined ? data.estimated_score.toFixed(1) : "-";
                
                if(data.rpm !== undefined && configData.rpm_mode > 0) {
                    const rpmTxt = Math.round(data.rpm) + " RPM";
                    if(document.getElementById('rpm-val-display')) { document.getElementById('rpm-val-display').innerText = rpmTxt; document.getElementById('rpm-val-display').style.display = 'block'; }
                    if(document.getElementById('spec-rpm-val')) document.getElementById('spec-rpm-val').innerText = rpmTxt;
                } else {
                    if(document.getElementById('rpm-val-display')) document.getElementById('rpm-val-display').style.display = 'none';
                    if(document.getElementById('spec-rpm-val')) document.getElementById('spec-rpm-val').innerText = "";
                }

                if(document.getElementById('status-val-small')) {
                    if (isPaused) { 
                        let pReason = (data.pause_reason && data.pause_reason.length > 0) ? data.pause_reason.replace("Auto-Pause: ", "").substring(0, 10) : "";
                        document.getElementById('status-val-small').innerText = pReason.length > 0 ? ("PAUSE (" + pReason + ")") : "PAUSED"; 
                        document.getElementById('status-val-small').style.color = "#ff9800"; 
                        if (remBig) remBig.style.opacity = (Math.floor(Date.now() / 500) % 2) ? 1 : 0.3; 
                    }
                    else if (isRunning) { 
                        document.getElementById('status-val-small').innerText = "RUNNING..."; 
                        document.getElementById('status-val-small').style.color = "#ff9800"; 
                        if (remBig) remBig.style.opacity = 1; 
                    }
                    else if (isFinished) { 
                        document.getElementById('status-val-small').innerText = "FINISHED"; 
                        document.getElementById('status-val-small').style.color = "#00e676"; 
                        if (remBig) remBig.style.opacity = 1; 
                    }
                    else { 
                        document.getElementById('status-val-small').innerText = "READY"; 
                        document.getElementById('status-val-small').style.color = "#00e676"; 
                        if (remBig) remBig.style.opacity = 1; 
                    }
                }
                if (isRunning || isPaused) {
                    document.getElementById('controls-idle').style.display = 'none'; document.getElementById('controls-running').style.display = 'block'; document.getElementById('controls-finished').style.display = 'none';
                    document.getElementById('pause-btn').innerText = isPaused ? "CONTINUE" : "PAUSE";
                    document.getElementById('stop-btn').disabled = false; document.getElementById('stop-btn').innerText = "STOP"; document.getElementById('pause-btn').disabled = false;
                } else if (isFinished) {
                    document.getElementById('controls-idle').style.display = 'none'; document.getElementById('controls-running').style.display = 'none'; document.getElementById('controls-finished').style.display = 'block';
                    document.querySelector('#controls-finished .btn').disabled = false;
                } else {
                    document.getElementById('controls-idle').style.display = 'block'; document.getElementById('controls-running').style.display = 'none'; document.getElementById('controls-finished').style.display = 'none';
                    const idleBtn = document.querySelector('#controls-idle .btn');
                    if(idleBtn) { idleBtn.innerText = "START MEASUREMENT"; idleBtn.disabled = false; }
                }
                if (data.curve) drawChart('rmsChart', data.curve, data.remaining_curve, data.step, data.paused_curve, data.freq_curve);
                else drawChart('rmsChart', [], [], 1, [], []);
                
                if (data.pilot_number !== undefined) {
                    updatePilotBadge(data.pilot_number, data.pilot_name, data.flight_round);
                }

                // Live Noise Level Bar frissitese (Azonnali nyers/peak RMS alapjan, hogy a taps es valos ideju hang is latszodjon!)
                const rawRms = data.raw_rms !== undefined ? data.raw_rms : 0;
                const peakRms = data.peak_rms !== undefined ? data.peak_rms : 0;
                const motorRms = data.motor_rms !== undefined ? data.motor_rms : 0;
                const curRms = Math.max(rawRms, peakRms, motorRms);
                let refRms = 30000;
                if (configData && configData.trained_points && configData.trained_points[2] && configData.trained_points[2].rms > 0) {
                    refRms = configData.trained_points[2].rms;
                } else if (configData && configData.reference_rms && configData.reference_rms > 0) {
                    refRms = configData.reference_rms;
                }
                
                const meterVal = document.getElementById('meter-val');
                const meterValBadge = document.getElementById('meter-val-badge');
                const meterFill = document.getElementById('meter-fill');
                const meterRefLine = document.getElementById('meter-ref-line');
                
                if (meterVal) {
                    if (chartMode === 'db') {
                        const curDb = rmsToDb(curRms);
                        meterVal.innerText = Math.round(curDb) + 'dB';
                        if (meterValBadge) meterValBadge.innerText = curDb.toFixed(1) + ' dB';
                    } else {
                        meterVal.innerText = curRms > 9999 ? (curRms/1000).toFixed(1) + 'k' : Math.round(curRms);
                        if (meterValBadge) meterValBadge.innerText = (curRms > 9999 ? (curRms/1000).toFixed(1) + 'k' : Math.round(curRms)) + ' RMS';
                    }
                }
                if (meterFill && refRms > 0) {
                    let pct = 0;
                    if (curRms <= 0) {
                        pct = 0;
                    } else if (curRms <= refRms) {
                        const norm = Math.max(0, Math.log10(curRms + 1) / Math.log10(refRms + 1));
                        pct = norm * 75.0;
                    } else {
                        const overRatio = Math.min(1.0, (curRms - refRms) / (refRms * 0.5));
                        pct = 75.0 + overRatio * 25.0;
                    }
                    pct = Math.min(100, Math.max(0, pct));
                    meterFill.style.height = pct.toFixed(1) + '%';
                    
                    if (meterRefLine) meterRefLine.style.bottom = '75%';
                    
                    if (curRms >= refRms) {
                        meterFill.style.background = '#f44336';
                    } else if (curRms >= refRms * 0.7) {
                        meterFill.style.background = '#ff9800';
                    } else if (curRms >= refRms * 0.35) {
                        meterFill.style.background = '#ffeb3b';
                    } else {
                        meterFill.style.background = '#00e676';
                    }
                }
                if (data.freq_curve) {
                    lastFreqData = data.freq_curve;
                    drawFreqChart('dopplerChart', data.freq_curve, data.step);
                    if (data.status === "finished") calculateDopplerSpeed();
                }
                if (data.spectrum) {
                    drawSpectrum('spectrumChart', data.spectrum);
                    if (data.rpm !== undefined && data.rpm > 0) {
                        const specRpm = document.getElementById('spec-rpm-val');
                        if (specRpm) specRpm.innerText = Math.round(data.rpm) + " RPM";
                    }
                }
                const remBadge = document.getElementById('remote-status-badge');
                if (remBadge) {
                    if (!data.remote_enabled) {
                        remBadge.style.display = 'none';
                    } else {
                        remBadge.style.display = 'inline-block';
                        if (data.remote_connected) {
                            remBadge.innerText = "🎮 OK";
                            remBadge.style.background = "#1b5e20";
                            remBadge.style.color = "#00e676";
                        } else {
                            remBadge.innerText = "🎮 Nincs";
                            remBadge.style.background = "#333";
                            remBadge.style.color = "#888";
                        }
                    }
                }

                if (data.own_model_confidence !== undefined) {
                    const confBadge = document.getElementById('badge-confidence');
                    const bpfBadge = document.getElementById('badge-bpf');
                    const forBadge = document.getElementById('badge-foreign');
                    if (confBadge) {
                        const pct = Math.round(data.own_model_confidence * 100);
                        confBadge.innerText = `🎯 Conf: ${pct}%`;
                        if (pct >= 80) { confBadge.style.background = "#1b5e20"; confBadge.style.color = "#00e676"; }
                        else if (pct >= 50) { confBadge.style.background = "#e65100"; confBadge.style.color = "#ffb74d"; }
                        else { confBadge.style.background = "#b71c1c"; confBadge.style.color = "#ef9a9a"; }
                    }
                    if (bpfBadge) {
                        bpfBadge.innerText = `⚡ BPF: ${Math.round(data.own_bpf || 0)}Hz`;
                    }
                    if (forBadge) {
                        if (!data.auto_pause_enabled) {
                            forBadge.style.display = 'none';
                        } else {
                            forBadge.style.display = 'inline-block';
                            if (data.foreign_model_detected) {
                                forBadge.innerText = `⚠️ Idegen (${Math.round((data.foreign_model_confidence || 0)*100)}%)`;
                                forBadge.style.background = "#b71c1c";
                                forBadge.style.color = "#fff";
                            } else {
                                forBadge.innerText = `✈️ Tiszta`;
                                forBadge.style.background = "#222";
                                forBadge.style.color = "#888";
                            }
                        }
                    }
                }
                updateRemoteDiagnostic({
                    enabled: data.remote_enabled,
                    connected: data.remote_connected,
                    last_seen_sec: data.remote_last_seen_sec,
                    paired_mac: data.remote_paired_mac,
                    channel: data.remote_channel,
                    last_button: data.remote_last_button,
                    last_button_name: data.remote_last_button_name,
                    last_button_ago_sec: data.remote_last_button_ago_sec
                });
                if (document.getElementById('sys-remote-status-net-admin')) {
                    if (!data.remote_enabled) {
                        document.getElementById('sys-remote-status-net-admin').innerHTML = "<span style='color:#888;'>Disabled</span>";
                    } else if (data.remote_connected) {
                        const macInfo = (data.remote_paired_mac && data.remote_paired_mac !== '-') ? ` (${data.remote_paired_mac}, Ch: ${data.remote_channel || 1})` : '';
                        const btnInfo = (data.remote_last_button && data.remote_last_button !== '-' && data.remote_last_button !== 'NONE') ? ` [${data.remote_last_button_name || data.remote_last_button}]` : '';
                        document.getElementById('sys-remote-status-net-admin').innerHTML = "<span style='color:#00e676;'>Connected" + macInfo + btnInfo + "</span>";
                    } else {
                        const lastSec = (data.remote_last_seen_sec !== undefined && data.remote_last_seen_sec >= 0) ? ` (${data.remote_last_seen_sec}s ago)` : "";
                        const macInfo = (data.remote_paired_mac && data.remote_paired_mac !== '-') ? ` [${data.remote_paired_mac}]` : '';
                        document.getElementById('sys-remote-status-net-admin').innerHTML = `<span style='color:#ff9800;'>Disconnected / Sleeping${lastSec}${macInfo}</span>`;
                    }
                }
                if (data.heap && document.getElementById('sys-heap')) {
                    document.getElementById('sys-heap').innerText = Math.round(data.heap / 1024);
                    document.getElementById('sys-psram-total').innerText = Math.round(data.psram_total / 1024);
                    document.getElementById('sys-psram-free').innerText = Math.round(data.psram_free / 1024);
                }
                return isRunningState;
            } catch (e) { console.error(e); return false; }
            finally { isFetching = false; }
        }

        async function fetchDataLoop() {
            const isRunning = await fetchData();
            clearTimeout(fetchTimer);
            fetchTimer = setTimeout(fetchDataLoop, isRunning ? 300 : 600);
        }

        async function startMeasurement() {
            logDbg("START gomb érintve -> POST /api/start...");
            const btn = document.querySelector('#controls-idle .btn');
            if (btn) btn.disabled = true;
            try {
                const res = await fetch('/api/start', { method: 'POST' });
                logDbg("START válasz kód: " + res.status);
            } catch (e) { logDbg("START hiba: " + e, true); }
            setTimeout(() => { if (btn) btn.disabled = false; }, 1000);
            clearTimeout(fetchTimer);
            fetchTimer = setTimeout(fetchDataLoop, 50);
        }
        async function stopMeasurement() {
            logDbg("STOP gomb érintve -> POST /api/stop...");
            const btn = document.getElementById('stop-btn');
            if (btn) { btn.innerText = "LEÁLLÍTÁS..."; btn.disabled = true; }
            try {
                const res = await fetch('/api/stop', { method: 'POST' });
                logDbg("STOP válasz kód: " + res.status);
            } catch (e) { logDbg("STOP hiba: " + e, true); }
            setTimeout(() => { if (btn) { btn.innerText = "STOP"; btn.disabled = false; } }, 1000);
            clearTimeout(fetchTimer);
            fetchTimer = setTimeout(fetchDataLoop, 50);
        }
        async function ackMeasurement() {
            logDbg("BACK gomb érintve -> POST /api/ack...");
            const btn = document.querySelector('#controls-finished .btn');
            if (btn) btn.disabled = true;
            try {
                drawChart('rmsChart', [], [], 1, [], []);
                const res = await fetch('/api/ack', { method: 'POST' });
                logDbg("BACK válasz kód: " + res.status);
            } catch (e) { logDbg("BACK hiba: " + e, true); }
            setTimeout(() => { if (btn) btn.disabled = false; }, 500);
            clearTimeout(fetchTimer);
            fetchTimer = setTimeout(fetchDataLoop, 50);
        }
        async function pauseMeasurement() {
            logDbg("PAUSE gomb érintve -> POST /api/pause...");
            const btn = document.getElementById('pause-btn');
            if (btn) btn.disabled = true;
            try {
                const res = await fetch('/api/pause', { method: 'POST' });
                logDbg("PAUSE válasz kód: " + res.status);
            } catch (e) { logDbg("PAUSE hiba: " + e, true); }
            setTimeout(() => { if (btn) btn.disabled = false; }, 500);
            clearTimeout(fetchTimer);
            fetchTimer = setTimeout(fetchDataLoop, 50);
        }

        function shortenRound(r) {
            if (!r) return "K1";
            r = String(r).trim();
            if (r === "Known 1" || r.toLowerCase() === "ismert 1") return "K1";
            if (r === "Known 2" || r.toLowerCase() === "ismert 2") return "K2";
            if (r === "Unknown 1" || r.toLowerCase() === "ismeretlen 1") return "U1";
            if (r === "Unknown 2" || r.toLowerCase() === "ismeretlen 2") return "U2";
            if (r === "Freestyle" || r.toLowerCase() === "zenés kűr") return "Free";
            if (r === "Test" || r.toLowerCase() === "teszt") return "Test";
            return r.length > 6 ? r.substring(0, 5) : r;
        }

        async function fetchPilot() {
            try {
                const res = await fetch('/api/pilot');
                const p = await res.json();
                if (document.getElementById('plt-num')) document.getElementById('plt-num').value = p.pilot_number || 1;
                if (document.getElementById('plt-name')) document.getElementById('plt-name').value = p.pilot_name || "";
                if (document.getElementById('plt-round')) document.getElementById('plt-round').value = p.flight_round || "Known 1";
                if (document.getElementById('plt-auto-inc')) document.getElementById('plt-auto-inc').checked = (p.auto_increment !== false);
                updatePilotBadge(p.pilot_number, p.pilot_name, p.flight_round);
            } catch (e) { console.error(e); }
        }

        function updatePilotBadge(num, name, round) {
            const badge = document.getElementById('active-pilot-badge');
            if (badge) {
                const rShort = shortenRound(round);
                const n = (name && name.trim().length > 0) ? name.trim() : ("Pilot #" + num);
                badge.innerText = `#${num} ${n} (${rShort})`;
            }
        }

        async function savePilot() {
            const num = parseInt(document.getElementById('plt-num').value) || 1;
            const name = document.getElementById('plt-name').value;
            const round = document.getElementById('plt-round').value;
            const autoInc = document.getElementById('plt-auto-inc') ? document.getElementById('plt-auto-inc').checked : true;
            try {
                const formData = new FormData();
                formData.append('pilot_number', num);
                formData.append('pilot_name', name);
                formData.append('flight_round', round);
                formData.append('auto_increment', autoInc ? "1" : "0");
                const res = await fetch('/api/pilot', { method: 'POST', body: formData });
                const r = await res.json();
                if (document.getElementById('plt-auto-inc')) document.getElementById('plt-auto-inc').checked = (r.auto_increment !== false);
                updatePilotBadge(r.pilot_number, r.pilot_name, r.flight_round);
                const msg = document.getElementById('pilot-save-msg');
                if (msg) {
                    msg.innerText = `✅ Assigned: #${r.pilot_number} ${r.pilot_name} (${r.flight_round})`;
                    msg.style.color = "#00e676"; msg.style.display = "block";
                    setTimeout(() => { msg.style.display = "none"; }, 3000);
                }
            } catch (e) { console.error(e); }
        }

        async function stepPilotNum(delta) {
            const inp = document.getElementById('plt-num');
            if (inp) {
                let cur = parseInt(inp.value) || 1;
                cur = Math.max(1, cur + delta);
                inp.value = cur;
                savePilot();
            }
        }

        async function nextPilot() {
            const inp = document.getElementById('plt-num');
            if (inp) {
                let cur = parseInt(inp.value) || 1;
                inp.value = cur + 1;
                if (document.getElementById('plt-name')) document.getElementById('plt-name').value = "";
                savePilot();
            }
        }

        let historyRawList = [];

        async function fetchHistory() {
            const loading = document.getElementById('history-loading');
            const tableBox = document.getElementById('history-table-box');
            const tbody = document.getElementById('history-table-body');
            const cmpBox = document.getElementById('compare-control-box');
            if (loading) { loading.innerText = "Betöltés..."; loading.style.display = "block"; }
            if (tableBox) tableBox.style.display = "none";
            if (cmpBox) cmpBox.style.display = "none";
            if (tbody) tbody.innerHTML = "";
            try {
                const res = await fetch('/api/history');
                const data = await res.json();
                historyRawList = data || [];
                if (loading) loading.style.display = "none";
                if (!data || data.length === 0) {
                    if (loading) {
                        loading.innerText = "Nincs még elmentett mérési előzmény.";
                        loading.style.display = "block";
                    }
                    return;
                }
                if (tableBox) tableBox.style.display = "block";
                const list = [...data].reverse();
                list.forEach(item => {
                    const tr = document.createElement('tr');
                    tr.style.borderBottom = "1px solid #333";
                    const score = item.score !== undefined ? item.score : 0;
                    const scoreColor = score >= 9.5 ? "#00e676" : (score >= 6.5 ? "#ffff00" : (score >= 3.0 ? "#ff9800" : "#f44336"));
                    tr.innerHTML = `
                        <td style="padding:6px; font-weight:bold;">#${item.pilot_number || item.idx}</td>
                        <td style="padding:6px; color:#fff;">${item.pilot_name || "-"}</td>
                        <td style="padding:6px; color:#888;">${item.flight_round || "-"}</td>
                        <td style="padding:6px; color:${scoreColor}; font-weight:bold;">${score.toFixed(1)}</td>
                        <td style="padding:6px; color:#aaa;">${Math.round(item.max_db || 0)} dB</td>
                        <td style="padding:6px; text-align:center;">
                            <button onclick="viewHistoryDetail(${item.idx}, '${item.pilot_name || ''}', ${item.pilot_number || 1}, ${score}, ${item.max_db || 0})" style="background:#2196F3; color:#fff; border:none; padding:4px 8px; border-radius:4px; font-size:0.8em; cursor:pointer;">📈 View</button>
                        </td>
                    `;
                    tbody.appendChild(tr);
                });

                // Összehasonlító legördülők feltöltése (Flight A: Utolsó repülés, Flight B: Másik)
                if (data.length >= 2 && cmpBox) {
                    cmpBox.style.display = "block";
                    const selA = document.getElementById('cmp-sel-a');
                    const selB = document.getElementById('cmp-sel-b');
                    if (selA && selB) {
                        selA.innerHTML = ""; selB.innerHTML = "";
                        const lastIdx = data.length - 1;
                        data.forEach((item, i) => {
                            const optTxt = `#${item.pilot_number || item.idx} ${item.pilot_name || 'Pilot'} (${(item.score || 0).toFixed(1)} pt, ${Math.round(item.max_db || 0)} dB)`;
                            const optA = document.createElement('option');
                            optA.value = item.idx; optA.innerText = (i === lastIdx ? "👉 [Last Flight] " : "") + optTxt;
                            selA.appendChild(optA);

                            const optB = document.createElement('option');
                            optB.value = item.idx; optB.innerText = optTxt;
                            selB.appendChild(optB);
                        });
                        selA.value = data[lastIdx].idx;
                        selB.value = data[Math.max(0, lastIdx - 1)].idx;
                    }
                }
            } catch (e) {
                console.error(e);
                if (loading) { loading.innerText = "Hiba a napló betöltésekor."; loading.style.display = "block"; }
            }
        }

        async function viewHistoryDetail(idx, name, pNum, score, maxDb) {
            const card = document.getElementById('history-detail-card');
            const title = document.getElementById('hist-chart-title');
            const diffBox = document.getElementById('compare-diff-box');
            if (card) card.style.display = "block";
            if (diffBox) diffBox.style.display = "none";
            if (title) title.innerText = `PILOT #${pNum} ${name} | SCORE: ${score.toFixed(1)} | MAX: ${Math.round(maxDb)} dB [Betöltés...]`;
            try {
                const res = await fetch(`/api/history/detail?idx=${idx}`);
                if (!res.ok) throw new Error(`HTTP ${res.status}`);
                const data = await res.json();

                let curve = parseArrayField(data.curve || data.rms_curve || data.rmsHistory);
                let remCurve = parseArrayField(data.remaining_curve || data.rem_curve);
                let freqCurve = parseArrayField(data.freq_curve || data.rpm_curve);
                let pausedCurve = parseArrayField(data.paused_curve);
                let step = data.step || 1;

                if (!curve) curve = [];
                if (!remCurve) remCurve = [];
                if (!freqCurve) freqCurve = [];
                if (!pausedCurve) pausedCurve = [];

                activeHistData = {
                    ...data,
                    curve: curve,
                    remaining_curve: remCurve,
                    freq_curve: freqCurve,
                    paused_curve: pausedCurve,
                    step: step,
                    pilot_number: data.pilot_number || pNum,
                    pilot_name: data.pilot_name || name,
                    final_remaining: data.final_remaining !== undefined ? data.final_remaining : score
                };
                activeCompareDataA = null;
                activeCompareDataB = null;
                
                const durSec = data.duration_ms ? Math.round(data.duration_ms / 1000) : (curve.length * step * 0.1).toFixed(0);
                const actualScore = data.final_remaining !== undefined ? data.final_remaining : score;
                const actualMaxDb = data.max_db_spl !== undefined ? data.max_db_spl : maxDb;
                if (title) title.innerText = `PILOT #${activeHistData.pilot_number} ${activeHistData.pilot_name} | SCORE: ${Number(actualScore).toFixed(1)} | MAX: ${Math.round(actualMaxDb)} dB | ${durSec}s`;
                
                requestAnimationFrame(() => {
                    drawChart('histChart', curve, remCurve, step, pausedCurve, freqCurve);
                });
                card.scrollIntoView({ behavior: 'smooth' });
            } catch (e) {
                console.error("Görbe betöltési hiba:", e);
                if (title) title.innerText = `PILOT #${pNum} ${name} | SCORE: ${score.toFixed(1)} | MAX: ${Math.round(maxDb)} dB (Hiba a betöltéskor)`;
            }
        }

        async function runComparison() {
            const selA = document.getElementById('cmp-sel-a');
            const selB = document.getElementById('cmp-sel-b');
            const diffBox = document.getElementById('compare-diff-box');
            if (!selA || !selB) return;
            const idxA = parseInt(selA.value);
            const idxB = parseInt(selB.value);
            try {
                const [resA, resB] = await Promise.all([
                    fetch(`/api/history/detail?idx=${idxA}`),
                    fetch(`/api/history/detail?idx=${idxB}`)
                ]);
                const rawA = await resA.json();
                const rawB = await resB.json();

                const normalizeFlight = (raw, defaultIdx) => {
                    let curve = parseArrayField(raw.curve || raw.rms_curve || raw.rmsHistory);
                    let remCurve = parseArrayField(raw.remaining_curve || raw.rem_curve);
                    let freqCurve = parseArrayField(raw.freq_curve || raw.rpm_curve);
                    let pausedCurve = parseArrayField(raw.paused_curve);
                    let step = raw.step || 1;
                    let score = raw.final_remaining !== undefined ? raw.final_remaining : (raw.score !== undefined ? raw.score : 10.0);
                    if (!curve) curve = [];
                    if (!remCurve) remCurve = [];
                    if (!freqCurve) freqCurve = [];
                    if (!pausedCurve) pausedCurve = [];
                    return {
                        ...raw,
                        curve: curve,
                        remaining_curve: remCurve,
                        freq_curve: freqCurve,
                        paused_curve: pausedCurve,
                        step: step,
                        pilot_number: raw.pilot_number || defaultIdx,
                        pilot_name: raw.pilot_name || '',
                        final_remaining: score
                    };
                };

                const dataA = normalizeFlight(rawA, idxA);
                const dataB = normalizeFlight(rawB, idxB);

                activeHistData = null;
                activeCompareDataA = dataA;
                activeCompareDataB = dataB;
                const card = document.getElementById('history-detail-card');
                const title = document.getElementById('hist-chart-title');
                if (card) card.style.display = "block";
                if (title) title.innerText = `⚖️ COMPARISON: [Flight A: #${dataA.pilot_number || idxA} ${dataA.pilot_name || ''}] vs [Flight B: #${dataB.pilot_number || idxB} ${dataB.pilot_name || ''}]`;
                
                requestAnimationFrame(() => {
                    drawCompareChart('histChart', dataA, dataB);
                });

                if (diffBox) {
                    const scoreA = dataA.final_remaining || 0;
                    const scoreB = dataB.final_remaining || 0;
                    const maxDbA = dataA.max_db_spl || rmsToDb(dataA.max_rms || 0);
                    const maxDbB = dataB.max_db_spl || rmsToDb(dataB.max_rms || 0);
                    const deltaScore = scoreA - scoreB;
                    const deltaDb = maxDbA - maxDbB;
                    
                    let scoreTxt = deltaScore > 0 ? `<span style='color:#00e676;'>+${deltaScore.toFixed(1)} pt (Jobb)</span>` : (deltaScore < 0 ? `<span style='color:#f44336;'>${deltaScore.toFixed(1)} pt (Gyengébb)</span>` : "Azonos pontszám");
                    let dbTxt = deltaDb < 0 ? `<span style='color:#00e676;'>${deltaDb.toFixed(1)} dB (Halkabb)</span>` : (deltaDb > 0 ? `<span style='color:#f44336;'>+${deltaDb.toFixed(1)} dB (Hangosabb)</span>` : "Azonos csúcszaj");

                    diffBox.innerHTML = `
                        <div style="font-weight:bold; margin-bottom:4px; color:#2196F3;">Delta Statisztika (Flight A - Flight B):</div>
                        <div>• Pontszám eltérés: <b>${scoreTxt}</b> (A: ${Number(scoreA).toFixed(1)} pt vs B: ${Number(scoreB).toFixed(1)} pt)</div>
                        <div>• Csúcs hangnyomás eltérés: <b>${dbTxt}</b> (A: ${Number(maxDbA).toFixed(1)} dB vs B: ${Number(maxDbB).toFixed(1)} dB)</div>
                    `;
                    diffBox.style.display = "block";
                }
                card.scrollIntoView({ behavior: 'smooth' });
            } catch (e) { console.error(e); }
        }

        function drawCompareChart(canvasId, flA, flB) {
            const canvas = document.getElementById(canvasId);
            if (!canvas) return;
            const ctx = canvas.getContext('2d');
            const dpr = window.devicePixelRatio || 1;
            const clientW = canvas.clientWidth || (canvas.parentElement ? canvas.parentElement.clientWidth : 0) || 300;
            const clientH = canvas.clientHeight || (canvas.parentElement ? canvas.parentElement.clientHeight : 0) || 260;
            canvas.width = clientW * dpr;
            canvas.height = clientH * dpr;
            ctx.scale(dpr, dpr);
            ctx.clearRect(0, 0, clientW, clientH);
            const padding = { top: 20, right: 10, bottom: 30, left: 45 };
            const graphWidth = clientW - padding.left - padding.right;
            const graphHeight = clientH - padding.top - padding.bottom;
            if (graphWidth <= 0 || graphHeight <= 0) return;

            const lenA = (flA && flA.curve) ? flA.curve.length : 0;
            const lenB = (flB && flB.curve) ? flB.curve.length : 0;
            const maxLen = Math.max(lenA, lenB);
            if (maxLen < 1) {
                ctx.fillStyle = '#888'; ctx.font = 'italic 13px sans-serif'; ctx.textAlign = 'center';
                ctx.fillText('Egyik méréshez sem található részletes görbe adat', padding.left + graphWidth / 2, padding.top + graphHeight / 2);
                return;
            }
            const stepX = (maxLen > 1) ? (graphWidth / (maxLen - 1)) : graphWidth;
            const getX = (i) => padding.left + (maxLen > 1 ? i * stepX : graphWidth / 2);

            const stepA = (flA && flA.step) ? flA.step : 1;
            const stepB = (flB && flB.step) ? flB.step : 1;
            const maxSec = Math.max((lenA * 100 * stepA) / 1000, (lenB * 100 * stepB) / 1000);

            if (chartMode === 'db') {
                const minDb = 40, maxDb = 120;
                const getYDb = (db) => padding.top + graphHeight - ((db - minDb) * (graphHeight / (maxDb - minDb)));

                ctx.strokeStyle = '#333'; ctx.lineWidth = 1; ctx.beginPath();
                ctx.moveTo(padding.left, padding.top); ctx.lineTo(padding.left, padding.top + graphHeight);
                ctx.lineTo(padding.left + graphWidth, padding.top + graphHeight); ctx.stroke();
                ctx.fillStyle = '#888'; ctx.font = '10px sans-serif'; ctx.textAlign = 'right';
                [120, 100, 80, 60, 40].forEach(d => {
                    const y = getYDb(d);
                    ctx.fillText(d + 'dB', padding.left - 4, y + 4);
                    ctx.strokeStyle = '#222'; ctx.beginPath(); ctx.moveTo(padding.left, y); ctx.lineTo(padding.left + graphWidth, y); ctx.stroke();
                });
                ctx.textAlign = 'center';
                ctx.fillText('0s', padding.left, padding.top + graphHeight + 15); ctx.fillText(maxSec.toFixed(0) + 's', padding.left + graphWidth, padding.top + graphHeight + 15);

                // Flight B (Narancssárga szaggatott)
                if (flB && flB.curve && flB.curve.length > 0) {
                    ctx.strokeStyle = '#ff9800'; ctx.lineWidth = 2; ctx.setLineDash([4, 3]); ctx.beginPath();
                    flB.curve.forEach((v, i) => { const db = rmsToDb(v); const x = getX(i); const y = getYDb(db); if (i === 0) ctx.moveTo(x, y); else ctx.lineTo(x, y); });
                    ctx.stroke();
                }

                // Flight A (Kék folytonos)
                if (flA && flA.curve && flA.curve.length > 0) {
                    ctx.strokeStyle = '#2196F3'; ctx.lineWidth = 2; ctx.setLineDash([]); ctx.beginPath();
                    flA.curve.forEach((v, i) => { const db = rmsToDb(v); const x = getX(i); const y = getYDb(db); if (i === 0) ctx.moveTo(x, y); else ctx.lineTo(x, y); });
                    ctx.stroke();
                }
            } else {
                let baseRef = (configData.trained_points && configData.trained_points[2] && configData.trained_points[2].rms > 0) ? configData.trained_points[2].rms : (configData.reference_rms || 30000);
                let maxRMS = Math.max(baseRef * 1.1, 1000);
                if (flA && flA.curve) flA.curve.forEach(v => { if (v > maxRMS) maxRMS = v; });
                if (flB && flB.curve) flB.curve.forEach(v => { if (v > maxRMS) maxRMS = v; });
                const getY = (v) => padding.top + graphHeight - (v * (graphHeight / maxRMS));

                ctx.strokeStyle = '#333'; ctx.lineWidth = 1; ctx.beginPath();
                ctx.moveTo(padding.left, padding.top); ctx.lineTo(padding.left, padding.top + graphHeight);
                ctx.lineTo(padding.left + graphWidth, padding.top + graphHeight); ctx.stroke();
                ctx.fillStyle = '#888'; ctx.font = '10px sans-serif'; ctx.textAlign = 'right';
                ctx.fillText(Math.round(maxRMS), padding.left - 5, padding.top + 5); ctx.fillText('0', padding.left - 5, padding.top + graphHeight);
                ctx.textAlign = 'center';
                ctx.fillText('0s', padding.left, padding.top + graphHeight + 15); ctx.fillText(maxSec.toFixed(0) + 's', padding.left + graphWidth, padding.top + graphHeight + 15);

                // Flight B (Narancs)
                if (flB && flB.curve && flB.curve.length > 0) {
                    ctx.strokeStyle = '#ff9800'; ctx.lineWidth = 2; ctx.setLineDash([4, 3]); ctx.beginPath();
                    flB.curve.forEach((v, i) => { const x = getX(i); const y = getY(v); if (i === 0) ctx.moveTo(x, y); else ctx.lineTo(x, y); });
                    ctx.stroke();
                }

                // Flight A (Kék)
                if (flA && flA.curve && flA.curve.length > 0) {
                    ctx.strokeStyle = '#2196F3'; ctx.lineWidth = 2; ctx.setLineDash([]); ctx.beginPath();
                    flA.curve.forEach((v, i) => { const x = getX(i); const y = getY(v); if (i === 0) ctx.moveTo(x, y); else ctx.lineTo(x, y); });
                    ctx.stroke();
                }
            }

            // Legend kirajzolása
            ctx.setLineDash([]);
            ctx.fillStyle = '#2196F3'; ctx.fillRect(padding.left + 5, padding.top + 5, 12, 4);
            ctx.fillStyle = '#fff'; ctx.font = '10px sans-serif'; ctx.textAlign = 'left';
            ctx.fillText(`Flight A (#${(flA && flA.pilot_number) || 'A'})`, padding.left + 22, padding.top + 10);

            ctx.fillStyle = '#ff9800'; ctx.fillRect(padding.left + 110, padding.top + 5, 12, 4);
            ctx.fillStyle = '#fff'; ctx.fillText(`Flight B (#${(flB && flB.pilot_number) || 'B'})`, padding.left + 127, padding.top + 10);
        }

        function closeHistoryDetail() {
            const card = document.getElementById('history-detail-card');
            const diffBox = document.getElementById('compare-diff-box');
            if (card) card.style.display = "none";
            if (diffBox) diffBox.style.display = "none";
            activeHistData = null;
            activeCompareDataA = null;
            activeCompareDataB = null;
        }

        async function clearHistory() {
            if (!confirm("Biztosan törölni szeretnéd a helyi mérési naplót? Ez nem vonható vissza!")) return;
            try {
                await fetch('/api/history/clear', { method: 'POST' });
                closeHistoryDetail();
                fetchHistory();
            } catch (e) { console.error(e); }
        }

        let isTraining = false;
        let trainingPointIdx = -1;
        async function startTraining(idx) {
            if(isTraining) return;
            isTraining = true;
            trainingPointIdx = idx;
            document.getElementById('train-status').innerText = "TRAINING (SCORE: " + [9.5, 6, 3][idx] + ")...";
            document.getElementById('train-status').style.color = "#ff9800";
            try { await fetch('/api/start_training?point=' + idx, { method: 'POST' }); } catch (e) {}
        }
        async function stopTraining() {
            if(!isTraining) return;
            const idx = trainingPointIdx;
            document.getElementById('train-status').innerText = "ANALYZING...";
            try {
                const response = await fetch('/api/stop_training', { method: 'POST' });
                const res = await response.json();
                isTraining = false;
                trainingPointIdx = -1;
                if(res.status === "ok") {
                    document.getElementById('train-status').innerText = "SUCCESS!";
                    document.getElementById('train-status').style.color = "#00e676";
                    setTimeout(() => { document.getElementById('train-status').innerText = "Press and hold the buttons to perform the measurements."; }, 3000);
                    fetchConfig();
                } else {
                    document.getElementById('train-status').innerText = "ERROR: NOT ENOUGH DATA";
                }
            } catch (e) { 
                isTraining = false;
                trainingPointIdx = -1;
                document.getElementById('train-status').innerText = "ERROR"; 
            }
        }
        async function fetchConfig() {
            try {
                const response = await fetch('/api/config');
                const c = await response.json();
                configData = c;
                if (document.getElementById('f-dur')) {
                    document.getElementById('f-dur').value = c.duration_sec; document.getElementById('f-exch').value = c.exchange_rate;
                    document.getElementById('f-ind').checked = c.show_indicator; document.getElementById('f-minf').value = c.min_freq;
                    document.getElementById('f-maxf').value = c.max_freq; document.getElementById('f-rpm-ec').value = c.engine_cylinders;
                    document.getElementById('f-rpm-es').value = c.engine_strokes; document.getElementById('f-rpm-pb').value = c.prop_blades;
                    document.getElementById('f-rpm-m').value = c.rpm_mode;
                    document.getElementById('f-rpm-max').value = c.max_rpm_limit || 10000;
                    document.getElementById('f-rpm-hps').checked = (c.hps_enabled !== undefined) ? !!c.hps_enabled : true;
                    if (document.getElementById('f-auto-inc-plt')) document.getElementById('f-auto-inc-plt').checked = (c.auto_increment_pilot !== false);
                    document.getElementById('f-up-mode').value = c.upload_mode || 0;
                    document.getElementById('f-back-sec').value = c.auto_back_sec || 30;
                    document.getElementById('f-noise-mult').value = c.noise_multiplier !== undefined ? c.noise_multiplier : 0.0;
                    document.getElementById('f-has-btn').checked = !!c.has_button;
                    document.getElementById('f-espnow-en').checked = !!c.esp_now_enabled;
                    document.getElementById('f-buzz-vol').value = c.buzzer_volume !== undefined ? c.buzzer_volume : 100;
                    document.getElementById('f-buzz-vol-val').innerText = (c.buzzer_volume !== undefined ? c.buzzer_volume : 100) + '%';
                    document.getElementById('f-asst-en').checked = !!c.auto_start_stop_enabled;
                    document.getElementById('f-astop-db').value = c.auto_stop_db !== undefined ? c.auto_stop_db : 65;
                    document.getElementById('f-astart-db').value = c.auto_start_db !== undefined ? c.auto_start_db : 80;
                    document.getElementById('f-wind-en').checked = c.wind_filter_enabled !== false;
                    document.getElementById('f-ap-en').checked = c.auto_pause_enabled;
                    document.getElementById('f-ap-sens').value = Math.round(c.auto_pause_sensitivity * 100);
                    document.getElementById('f-ap-sens-val').innerText = Math.round(c.auto_pause_sensitivity * 100);
                    document.getElementById('f-trms0').value = Math.round(c.trained_points[0].rms);
                    document.getElementById('f-trms1').value = Math.round(c.trained_points[1].rms);
                    document.getElementById('f-trms2').value = Math.round(c.trained_points[2].rms);
                    document.getElementById('f-apass').value = c.admin_pass || "zajmeres123";
                    document.getElementById('f-ap_ssid').value = c.ap_ssid || "IMACnoise-S3";
                    document.getElementById('f-ap_pass').value = c.ap_pass || "zajmeres123";
                    document.getElementById('f-fssid').value = c.fallback_ssid || "";
                    document.getElementById('f-fpass').value = c.fallback_pass || "";
                    document.getElementById('f-wssid').value = c.wifi_ssid || "";
                    document.getElementById('f-wpass').value = c.wifi_pass || "";
                    document.getElementById('f-surl').value = c.supabase_url || "";
                    document.getElementById('f-skey').value = c.supabase_key || "";
                    document.getElementById('f-devid').value = c.device_id || "";

                    if (c.trained_points) {
                        c.trained_points.forEach((p, i) => {
                            const el = document.getElementById('train-info-' + i);
                            if (el) {
                                if (p.rms > 0) {
                                    el.innerHTML = `<span style="color:#00e676;">READY:</span> ${Math.round(p.rms)} RMS | ${p.min_f}-${p.max_f} Hz`;
                                } else {
                                    el.innerHTML = "Not trained yet";
                                }
                            }
                        });
                    }
                }
            } catch (e) { console.error(e); }
        }
        async function saveConfig() {
            const data = {
                duration_sec: parseFloat(document.getElementById('f-dur').value),
                exchange_rate: parseFloat(document.getElementById('f-exch').value),
                show_indicator: document.getElementById('f-ind').checked,
                auto_pause_enabled: document.getElementById('f-ap-en').checked,
                auto_pause_sensitivity: parseFloat(document.getElementById('f-ap-sens').value) / 100,
                min_freq: parseInt(document.getElementById('f-minf').value),
                max_freq: parseInt(document.getElementById('f-maxf').value),
                engine_cylinders: parseInt(document.getElementById('f-rpm-ec').value),
                engine_strokes: parseInt(document.getElementById('f-rpm-es').value),
                prop_blades: parseInt(document.getElementById('f-rpm-pb').value),
                rpm_mode: parseInt(document.getElementById('f-rpm-m').value),
                max_rpm_limit: parseInt(document.getElementById('f-rpm-max').value),
                hps_enabled: document.getElementById('f-rpm-hps').checked,
                auto_increment_pilot: document.getElementById('f-auto-inc-plt') ? document.getElementById('f-auto-inc-plt').checked : true,
                upload_mode: parseInt(document.getElementById('f-up-mode').value),
                auto_back_sec: parseInt(document.getElementById('f-back-sec').value),
                noise_multiplier: parseFloat(document.getElementById('f-noise-mult').value),
                has_button: document.getElementById('f-has-btn').checked,
                esp_now_enabled: document.getElementById('f-espnow-en').checked,
                buzzer_volume: parseInt(document.getElementById('f-buzz-vol').value),
                auto_start_stop_enabled: document.getElementById('f-asst-en').checked,
                auto_stop_db: parseFloat(document.getElementById('f-astop-db').value),
                auto_start_db: parseFloat(document.getElementById('f-astart-db').value),
                wind_filter_enabled: document.getElementById('f-wind-en').checked,
                t_rms_0: parseFloat(document.getElementById('f-trms0').value),
                t_rms_1: parseFloat(document.getElementById('f-trms1').value),
                t_rms_2: parseFloat(document.getElementById('f-trms2').value),
                admin_pass: document.getElementById('f-apass').value,
                ap_ssid: document.getElementById('f-ap_ssid').value,
                ap_pass: document.getElementById('f-ap_pass').value,
                fallback_ssid: document.getElementById('f-fssid').value,
                fallback_pass: document.getElementById('f-fpass').value,
                wifi_ssid: document.getElementById('f-wssid').value,
                wifi_pass: document.getElementById('f-wpass').value,
                supabase_url: document.getElementById('f-surl').value,
                supabase_key: document.getElementById('f-skey').value,
                device_id: document.getElementById('f-devid').value
            };
            try {
                const response = await fetch('/api/config', { method: 'POST', headers: { 'Content-Type': 'application/json' }, body: JSON.stringify(data) });
                if (response.ok) alert('Settings saved!'); else alert('Error during save!');
            } catch (e) { alert('Error: ' + e); }
        }
        async function testBuzzerVolume(val) {
            try {
                const v = parseInt(val);
                await fetch('/api/buzzer/test', {
                    method: 'POST',
                    headers: { 'Content-Type': 'application/json' },
                    body: JSON.stringify({ buzzer_volume: v })
                });
            } catch (e) {
                console.error("Test buzzer error:", e);
            }
        }
        async function retryWifi() {
            const btns = document.querySelectorAll('.retry-wifi-btn, #retry-wifi-btn');
            btns.forEach(b => { b.disabled = true; b.innerText = "Csatlakozás..."; });
            try {
                const res = await fetch('/api/retry_wifi', { method: 'POST' });
                const txt = await res.text();
                alert('WiFi csatlakozási kísérlet elindult (max 3 próbálkozás).');
                fetchStats();
            } catch (e) { alert('Hiba: ' + e); }
            setTimeout(() => {
                btns.forEach(b => { b.disabled = false; });
                fetchStats();
            }, 3000);
        }

        async function testCloudConnection() {
            const btn = document.getElementById('test-cloud-btn');
            if (btn) { btn.disabled = true; btn.innerText = "Testing..."; }
            try {
                const res = await fetch('/api/test_cloud', { method: 'POST' });
                const d = await res.json();
                if (d.success) {
                    alert('✅ Cloud connection successful!\nTarget: ' + d.url + '\nTarget IP: ' + d.resolved_ip + '\nHTTP Code: ' + d.http_code);
                } else {
                    alert('❌ Cloud connection failed!\nTarget: ' + (d.url || '-') + '\nTarget IP: ' + (d.resolved_ip || '-') + '\nHTTP Code: ' + (d.http_code !== undefined ? d.http_code : '-') + '\nError: ' + (d.response || d.error || 'Unknown error'));
                }
                fetchStats();
            } catch(e) {
                alert('Test request error: ' + e);
            }
            if (btn) { btn.disabled = false; btn.innerText = "Test Cloud Connection"; }
        }

        function updateRemoteDiagnostic(rem) {
            if (!rem) return;
            const diagBox = document.getElementById('remote-diag-info');
            const bStart = document.getElementById('rc-btn-start');
            const bPause = document.getElementById('rc-btn-pause');
            const bStop = document.getElementById('rc-btn-stop');
            
            if (diagBox) {
                let statusHtml = "";
                if (!rem.enabled) {
                    statusHtml = `<b>Állapot:</b> <span style="color:#888; font-weight:bold;">❌ Letiltva (Disabled)</span><br>`;
                } else if (rem.connected) {
                    const lastSeen = (rem.last_seen_sec !== undefined && rem.last_seen_sec >= 0) ? `${rem.last_seen_sec} mp-e` : 'most';
                    const macInfo = (rem.paired_mac && rem.paired_mac !== '-') ? rem.paired_mac : 'Nem ismert';
                    statusHtml = `<b>Állapot:</b> <span style="color:#00e676; font-weight:bold;">🟢 Működik / Csatlakozva (Online)</span><br>`;
                    statusHtml += `<b>Utolsó életjel:</b> <span style="color:#eee;">${lastSeen}</span> (Csatorna: Ch ${rem.channel || 1})<br>`;
                    if (macInfo !== '-') {
                        statusHtml += `<b>Távirányító MAC:</b> <span style="color:#80d8ff; font-family:monospace; font-size:0.9em;">${macInfo}</span><br>`;
                    }
                } else {
                    const lastSeen = (rem.last_seen_sec !== undefined && rem.last_seen_sec >= 0) ? `${rem.last_seen_sec} mp-e` : 'soha';
                    const macInfo = (rem.paired_mac && rem.paired_mac !== '-') ? rem.paired_mac : '-';
                    statusHtml = `<b>Állapot:</b> <span style="color:#ff9800; font-weight:bold;">🟠 Készenlét / Nincs kapcsolat (Offline)</span><br>`;
                    statusHtml += `<b>Utoljára látva:</b> <span style="color:#aaa;">${lastSeen}</span><br>`;
                    if (macInfo !== '-') {
                        statusHtml += `<b>Utolsó MAC:</b> <span style="color:#aaa; font-family:monospace; font-size:0.9em;">${macInfo}</span><br>`;
                    }
                }
                
                let btnText = "<span style='color:#777;'>Nincs gombnyomás</span>";
                if (rem.last_button && rem.last_button !== '-' && rem.last_button !== 'NONE') {
                    const ago = (rem.last_button_ago_sec !== undefined && rem.last_button_ago_sec >= 0) ? ` (${rem.last_button_ago_sec} mp-e)` : '';
                    const btnName = rem.last_button_name || rem.last_button;
                    let btnColor = "#00e676";
                    if (rem.last_button === 'P') btnColor = "#ff9800";
                    if (rem.last_button === 'E') btnColor = "#f44336";
                    if (rem.last_button === 'O') btnColor = "#ab47bc";
                    btnText = `<span style="color:${btnColor}; font-weight:bold;">${btnName}</span>${ago}`;
                }
                statusHtml += `<b>Utoljára nyomott gomb:</b> ${btnText}`;
                diagBox.innerHTML = statusHtml;
            }
            
            const defaultStyle = "flex:1; text-align:center; padding:8px 4px; border-radius:6px; background:#222; border:1px solid #444; color:#666; font-weight:bold; font-size:0.85em; transition:all 0.2s ease;";
            if (bStart) bStart.style.cssText = defaultStyle;
            if (bPause) bPause.style.cssText = defaultStyle;
            if (bStop) bStop.style.cssText = defaultStyle;
            
            const lastBtn = rem.last_button;
            const isRecent = (rem.last_button_ago_sec !== undefined && rem.last_button_ago_sec >= 0 && rem.last_button_ago_sec <= 3);
            
            if (lastBtn === 'S' && bStart) {
                if (isRecent) {
                    bStart.style.cssText = defaultStyle + "background:#00e676; border:1px solid #00e676; color:#000; box-shadow:0 0 12px #00e676; transform:scale(1.03);";
                } else {
                    bStart.style.cssText = defaultStyle + "background:#1b5e20; border:1px solid #00e676; color:#00e676;";
                }
            } else if (lastBtn === 'P' && bPause) {
                if (isRecent) {
                    bPause.style.cssText = defaultStyle + "background:#ff9800; border:1px solid #ff9800; color:#000; box-shadow:0 0 12px #ff9800; transform:scale(1.03);";
                } else {
                    bPause.style.cssText = defaultStyle + "background:#e65100; border:1px solid #ff9800; color:#ff9800;";
                }
            } else if (lastBtn === 'E' && bStop) {
                if (isRecent) {
                    bStop.style.cssText = defaultStyle + "background:#f44336; border:1px solid #f44336; color:#fff; box-shadow:0 0 12px #f44336; transform:scale(1.03);";
                } else {
                    bStop.style.cssText = defaultStyle + "background:#b71c1c; border:1px solid #f44336; color:#f44336;";
                }
            }
        }

        async function fetchStats() {
            try {
                const response = await fetch('/api/stats');
                const data = await response.json();
                if (data.remote) updateRemoteDiagnostic(data.remote);
                if(document.getElementById('sta-info')) {
                    const sta = data.sta;
                    let staText = "";
                    if (sta.connected) {
                        staText = `SSID: <b>${sta.ssid}</b><br>IP: ${sta.ip}<br>Jelerősség: ${sta.rssi} dBm`;
                    } else if (sta.connecting) {
                        staText = `Csatlakozás folyamatban: <b>${sta.connecting_to}</b> (${(sta.retry_count || 0) + 1}/${sta.max_retries || 3})...`;
                    } else if (sta.gave_up) {
                        staText = `<span style="color:#ff9800;">WiFi kapcsolat sikertelen (${sta.max_retries}/${sta.max_retries} próba lefutott).</span><br><span style="color:#aaa; font-size:0.85em;">A rendszer gyors működése érdekében a háttérbeli próbálkozások leálltak. Újrapróbálkozáshoz kattints az Újracsatlakozás gombra.</span>`;
                    } else {
                        staText = "Nincs csatlakozva külső hálózathoz.";
                    }
                    document.getElementById('sta-info').innerHTML = staText;
                    
                    const btns = document.querySelectorAll('.retry-wifi-btn, #retry-wifi-btn');
                    btns.forEach(b => {
                        b.style.display = sta.connected ? "none" : "inline-block";
                        b.innerText = sta.connecting ? "Csatlakozás folyamatban..." : "Újracsatlakozás (WiFi)";
                        b.disabled = sta.connecting;
                    });
                }
                if(document.getElementById('cloud-diag-info') && data.cloud_diag) {
                    const c = data.cloud_diag;
                    let stHtml = "";
                    let stColor = "#aaa";
                    if (c.status === "success") { stColor = "#00e676"; stHtml = "✅ Upload Successful"; }
                    else if (c.status === "error") { stColor = "#f44336"; stHtml = "❌ Upload Error"; }
                    else if (c.status === "no_wifi") { stColor = "#ff9800"; stHtml = "📡 No WiFi (STA disconnected)"; }
                    else if (c.status === "pending") { stColor = "#ff9800"; stHtml = "⏳ Saving in progress..."; }
                    else { stHtml = "No upload attempt yet"; }

                    let html = `<b>Status:</b> <span style="color:${stColor}; font-weight:bold;">${stHtml}</span><br>`;
                    html += `<b>Target URL:</b> <span style="word-break:break-all; font-size:0.85em; color:#80d8ff;">${c.target_url || "-"}</span><br>`;
                    html += `<b>Target Server IP:</b> <span style="color:#ffd54f;">${c.resolved_ip || "N/A"}</span><br>`;
                    html += `<b>HTTP Status Code:</b> <span style="font-weight:bold;">${c.http_code || 0}</span><br>`;
                    if (c.error && c.error.length > 0) {
                        html += `<b>Error Details:</b> <span style="color:#f44336; word-break:break-all;">${c.error}</span><br>`;
                    }
                    if (c.response && c.response.length > 0) {
                        html += `<b>Server Response:</b> <div style="background:#111; padding:5px; border-radius:4px; margin-top:3px; word-break:break-all; font-family:monospace; font-size:0.85em; color:#bbb;">${c.response}</div>`;
                    }
                    if (c.ago > 0) {
                        html += `<div style="font-size:0.8em; color:#777; margin-top:5px;">Last attempt: ${c.ago}s ago (Size: ${c.payload_size} bytes, WiFi: ${c.wifi_ssid})</div>`;
                    }
                    document.getElementById('cloud-diag-info').innerHTML = html;
                }
                if(document.getElementById('ap-info')) {
                    const ap = data.ap;
                    document.getElementById('ap-info').innerHTML = `SSID: ${ap.ssid}<br>IP: ${ap.ip}<br>Kliensek száma: ${ap.clients}`;
                    let clientsHtml = "<b>Csatlakozott MAC címek:</b><br>";
                    if(data.stations && data.stations.length > 0) {
                        data.stations.forEach(mac => clientsHtml += mac + "<br>");
                    } else { clientsHtml += "Nincs aktív kliens."; }
                    document.getElementById('ap-clients').innerHTML = clientsHtml;
                }
                if(document.getElementById('visitor-log')) {
                    let logHtml = "<table style='width:100%; border-collapse: collapse; margin-top:5px;'>";
                    logHtml += "<tr style='border-bottom: 1px solid #333; color:#888;'><th align='left'>IP</th><th align='left'>Szerep</th><th align='right'>Mikor</th></tr>";
                    data.visitors.forEach(v => {
                        logHtml += `<tr style='border-bottom: 1px solid #222;'>
                            <td style='padding:4px 0;'>${v.ip}</td>
                            <td style='color:${v.role==="Admin"?"#00e676":"#2196F3"}'>${v.role}</td>
                            <td align='right'>${v.ago} mp</td>
                        </tr>`;
                    });
                    logHtml += "</table>";
                    document.getElementById('visitor-log').innerHTML = logHtml;
                }
                if(data.heap) {
                    if(document.getElementById('sys-heap-net-admin')) document.getElementById('sys-heap-net-admin').innerText = Math.round(data.heap / 1024);
                    if(document.getElementById('sys-psram-total-net-admin')) document.getElementById('sys-psram-total-net-admin').innerText = Math.round(data.psram_total / 1024);
                    if(document.getElementById('sys-psram-free-net-admin')) document.getElementById('sys-psram-free-net-admin').innerText = Math.round(data.psram_free / 1024);
                    if(document.getElementById('sys-cpu-net-admin')) document.getElementById('sys-cpu-net-admin').innerText = data.cpu_load;
                }
            } catch (e) { console.error(e); }
        }
        function toggleKiosk() {
            if (!document.fullscreenElement && !document.webkitFullscreenElement) {
                if (document.documentElement.requestFullscreen) {
                    document.documentElement.requestFullscreen().catch(() => {});
                } else if (document.documentElement.webkitRequestFullscreen) {
                    document.documentElement.webkitRequestFullscreen();
                }
            } else {
                if (document.exitFullscreen) {
                    document.exitFullscreen().catch(() => {});
                } else if (document.webkitExitFullscreen) {
                    document.webkitExitFullscreen();
                }
            }
        }
        window.addEventListener('resize', () => { if (typeof redrawCharts === 'function') redrawCharts(); });
        window.onload = () => { fetchConfig(); fetchPilot(); fetchDataLoop(); fetchStats(); setInterval(fetchStats, 5000); };
    </script>
    <div id="debug-log-bar" style="position:fixed; bottom:0; left:0; right:0; background:rgba(0,0,0,0.92); border-top:1px solid #444; color:#00e676; font-family:monospace; font-size:9px; padding:1px 6px; z-index:99999; max-height:28px; overflow-y:auto; box-sizing:border-box;">
        <div style="display:flex; justify-content:space-between; align-items:center;">
            <span style="color:#ff9800; font-weight:bold; font-size:9px;">📱 DBG:</span>
            <span style="color:#888; cursor:pointer; font-size:9px;" onclick="document.getElementById('debug-log-content').innerHTML=''">[Törlés]</span>
        </div>
        <div id="debug-log-content">Szkript betöltve...</div>
    </div>
</body>
</html>
)rawliteral";

const char INDEX_HTML[] PROGMEM = R"rawliteral(
<!DOCTYPE html>
<html lang="en">
<head>
    <meta charset="UTF-8">
    <meta name="viewport" content="width=device-width, initial-scale=1.0">
    <title>IMACnoise - Measurement Panel</title>
    <style>
        body { font-family: -apple-system, BlinkMacSystemFont, "Segoe UI", Roboto, Helvetica, Arial, sans-serif; background: #121212; color: #e0e0e0; margin: 0; padding: 4px 6px 20px 6px; box-sizing: border-box; }
        .container { max-width: 520px; margin: auto; transition: max-width 0.2s ease; }
        .header-bar { display: flex; justify-content: space-between; align-items: center; margin: 2px 0 6px 0; }
        h1 { color: #00e676; text-align: center; font-size: 1.1em; margin: 0; letter-spacing: 0.5px; }
        .kiosk-btn { background: #222; border: 1px solid #444; color: #aaa; padding: 4px 8px; border-radius: 6px; font-size: 0.8em; cursor: pointer; display: flex; align-items: center; gap: 4px; }
        .kiosk-btn:hover { color: #00e676; border-color: #00e676; }
        .card { background: #1e1e1e; padding: 8px 10px; border-radius: 8px; margin-bottom: 6px; box-shadow: 0 4px 6px rgba(0,0,0,0.3); }
        .stats { display: grid; grid-template-columns: 1fr 1fr; gap: 6px; }
        .stat-item { background: #2c2c2c; padding: 6px; border-radius: 5px; text-align: center; font-size: 0.85em; }
        .stat-value { font-size: 1.05em; font-weight: bold; color: #00e676; display: block; }
        .score-display { text-align: center; margin: 2px 0 4px 0; }
        .score-label { font-size: 0.65em; color: #888; margin-bottom: 0; letter-spacing: 1px; font-weight: bold; line-height: 1; }
        .score-big { font-size: 3.4em; font-weight: bold; color: #ff9800; line-height: 0.92; transition: all 0.3s ease; margin: 0; font-variant-numeric: tabular-nums; }
        .blink { animation: blink 1s infinite; }
        @keyframes blink { 0% { opacity: 1; } 50% { opacity: 0% } 100% { opacity: 1; } }
        .tabs { display: flex; margin-bottom: 6px; border-bottom: 1px solid #333; overflow-x: auto; -webkit-overflow-scrolling: touch; scrollbar-width: none; white-space: nowrap; gap: 2px; }
        .tabs::-webkit-scrollbar { display: none; }
        .tab { flex: 0 0 auto; padding: 5px 9px; text-align: center; cursor: pointer; color: #888; border-bottom: 2px solid transparent; -webkit-tap-highlight-color: transparent; user-select: none; font-size: 0.82em; font-weight: 500; border-radius: 4px 4px 0 0; }
        .tab.active { color: #00e676; border-bottom-color: #00e676; font-weight: bold; background: rgba(0, 230, 118, 0.08); }
        .content { display: none; }
        .content.active { display: block; }
        canvas { width: 100%; height: 280px; background: #1a1a1a; border-radius: 5px; margin-top: 3px; }
        .live-top-panel { background: #1e1e1e; padding: 10px 12px; border-radius: 8px; margin-bottom: 8px; border: 1px solid #333; }
        .live-top-grid { display: grid; grid-template-columns: 1fr; gap: 8px; }
        .live-pilot-box { background: #161616; padding: 8px 10px; border-radius: 6px; border: 1px solid #282828; display: flex; flex-direction: column; justify-content: center; }
        .live-status-box { background: #161616; padding: 8px 10px; border-radius: 6px; border: 1px solid #282828; display: flex; flex-direction: column; justify-content: center; gap: 4px; }
        .live-score-box { background: #161616; padding: 6px 10px; border-radius: 6px; border: 1px solid #282828; display: flex; flex-direction: column; align-items: center; justify-content: center; text-align: center; }
        .live-ctrl-box { display: flex; flex-direction: column; justify-content: center; }
        .live-chart-card { background: #1a1a1a; padding: 10px 12px; border-radius: 8px; border: 1px solid #2a2a2a; display: flex; flex-direction: column; margin-bottom: 0; }
        
        .chart-container { display: flex; gap: 8px; align-items: stretch; margin-top: 2px; height: 320px; width: 100%; box-sizing: border-box; }
        .chart-box { flex: 1; min-width: 0; height: 100%; position: relative; }
        .chart-box canvas { width: 100% !important; height: 100% !important; min-height: 320px; display: block; margin-top: 0; }
        .meter-box { width: 34px; height: 100%; background: #151515; border-radius: 5px; border: 1px solid #333; display: flex; flex-direction: column; align-items: center; padding: 4px 2px; position: relative; box-sizing: border-box; }
        .meter-track { width: 14px; flex: 1; background: #222; border-radius: 4px; position: relative; overflow: hidden; display: flex; flex-direction: column; justify-content: flex-end; }
        .meter-fill { width: 100%; height: 0%; background: #00e676; border-radius: 4px; transition: height 0.15s ease, background 0.15s ease; }
        .meter-ref-line { position: absolute; left: 0; right: 0; height: 2px; background: #f44336; z-index: 2; box-shadow: 0 0 3px #f44336; }
        .meter-label { font-size: 8px; color: #888; text-align: center; margin-top: 3px; writing-mode: vertical-rl; transform: rotate(180deg); letter-spacing: 1px; font-weight: bold; }
        .meter-val { font-size: 8px; color: #fff; font-weight: bold; margin-bottom: 2px; text-align: center; }
        .btn { background: #00e676; color: black; border: none; padding: 9px 12px; border-radius: 6px; cursor: pointer; width: 100%; font-size: 0.9em; font-weight: bold; margin-top: 4px; -webkit-user-select: none; -webkit-touch-callout: none; user-select: none; touch-action: manipulation; }
        .btn:active { transform: scale(0.98); }
        .btn-stop { background: #f44336; color: #fff; }
        .btn-pause { background: #ff9800; color: #fff; }
        .btn-group { display: flex; gap: 8px; margin-top: 4px; }
        .btn-group .btn { margin-top: 0; }
        .form-group { margin-bottom: 10px; }
        label { display: block; margin-bottom: 3px; font-size: 0.85em; color: #aaa; }
        input, select { width: 100%; padding: 8px; background: #2c2c2c; border: 1px solid #444; border-radius: 5px; color: white; box-sizing: border-box; font-size: 14px; }
        .info { font-size: 0.75em; color: #888; margin-top: 3px; }
        
        .tablet-grid-2 { display: block; }
        .tablet-grid-3 { display: block; }

        /* ====== IPAD & TABLET RESPONSIVE STYLES (>= 768px) ====== */
        @media (min-width: 768px) {
            body { padding: 10px 16px 20px 16px; }
            .container { max-width: 1240px; }
            .header-bar { margin: 2px 0 8px 0; }
            h1 { font-size: 1.4em; letter-spacing: 1px; text-align: left; }
            .tabs { gap: 6px; margin-bottom: 10px; border-bottom: 2px solid #2a2a2a; }
            .tab { font-size: 0.95em; padding: 7px 15px; border-radius: 6px 6px 0 0; }
            .card { padding: 10px 12px; border-radius: 8px; margin-bottom: 8px; }
            
            /* Live Screen: Top 1/4 info strip + Bottom 3/4 Chart */
            #live { display: flex; flex-direction: column; min-height: calc(100vh - 120px); }
            .live-top-panel { padding: 10px 12px; margin-bottom: 8px; }
            .live-top-grid { display: grid; grid-template-columns: 1.45fr 1.05fr 0.8fr 1.15fr; gap: 10px; align-items: stretch; }
            .score-big { font-size: 3.8em; }
            #active-pilot-badge { font-size: 1.05em !important; }
            #status-val-small { font-size: 0.95em !important; }
            #rpm-val-display { font-size: 0.9em !important; }
            .live-ctrl-box .btn { padding: 12px 14px; font-size: 1.05em; height: 100%; min-height: 52px; border-radius: 6px; }

            .live-chart-card { flex: 1; padding: 10px 12px; }
            .chart-container { height: calc(100vh - 280px); min-height: 480px; max-height: 750px; flex: 1; }
            .chart-box canvas { min-height: 480px; }
            .meter-box { width: 44px; padding: 6px 3px; }
            .meter-track { width: 16px; }
            .meter-val { font-size: 10px; margin-bottom: 3px; }
            .meter-label { font-size: 9px; margin-top: 4px; }
            
            /* Multi-column grids for other tabs */
            .tablet-grid-2 { display: grid; grid-template-columns: 1fr 1fr; gap: 12px; }
            .tablet-grid-3 { display: grid; grid-template-columns: 1fr 1fr 1fr; gap: 12px; }
            
            /* History & Spectrum & Doppler */
            #spectrum canvas, #doppler canvas, #histChart { height: 420px !important; }
            .history-split { display: grid; grid-template-columns: 1fr 1.2fr; gap: 14px; }
            input, select { padding: 10px 12px; font-size: 15px; }
        }

        /* Large Tablets / iPad Pro / Desktop (>= 1024px) */
        @media (min-width: 1024px) {
            .container { max-width: 1400px; }
            .live-top-grid { grid-template-columns: 1.5fr 1.1fr 0.85fr 1.2fr; gap: 12px; }
            .score-big { font-size: 4.4em; }
            .chart-container { height: calc(100vh - 290px); min-height: 540px; max-height: 850px; }
            .chart-box canvas { min-height: 540px; }
            #spectrum canvas, #doppler canvas, #histChart { height: 480px !important; }
        }
    </style>
</head>
<body>
    <div class="container">
        <div class="header-bar">
            <h1>IMACnoise S3</h1>
            <button class="kiosk-btn" onclick="toggleKiosk()" title="Teljes képernyős nézet (Kiosk)">⛶ <span style="font-size:0.85em;">Kiosk</span></button>
        </div>
        
        <div class="tabs">
            <div class="tab active" onclick="showTab('live')">Measurement</div>
            <div class="tab" onclick="showTab('history')">History</div>
            <div class="tab" onclick="showTab('spectrum')">Spectrum</div>
            <div class="tab" onclick="showTab('doppler')">Speed</div>
            <div class="tab" onclick="showTab('network')">Network</div>
        </div>
        
        <div id="live" class="content active">
            <!-- Felső 1/4: Teljes szélességű mérési paraméterek és információs sáv -->
            <div class="live-top-panel">
                <div class="live-top-grid">
                    <!-- 1. Pilóta adatok és sorszám -->
                    <div class="live-pilot-box">
                        <div style="font-size:0.8em; font-weight:bold; color:#00e676; margin-bottom:4px; display:flex; align-items:center; gap:4px;">🧑‍✈️ PILÓTA & MÉRÉS</div>
                        <div style="display:flex; gap:6px; align-items:center; margin-bottom:4px;">
                            <div style="display:flex; gap:2px; align-items:center;">
                                <button type="button" class="btn" style="width:28px; height:28px; padding:0; margin:0; background:#333; color:#fff; font-size:1.0em;" onclick="stepPilotNum(-1)">-1</button>
                                <input type="number" id="plt-num" min="1" max="999" value="1" style="width:48px; height:28px; padding:2px; margin:0; text-align:center; font-size:1.05em; font-weight:bold; background:#2c2c2c; border:1px solid #444; border-radius:4px; color:#fff;" onchange="savePilot()">
                                <button type="button" class="btn" style="width:28px; height:28px; padding:0; margin:0; background:#333; color:#fff; font-size:1.0em;" onclick="stepPilotNum(1)">+1</button>
                            </div>
                            <label style="display:flex; align-items:center; gap:3px; cursor:pointer; font-size:0.75em; color:#bbb; margin:0; user-select:none;" title="Minden mérés indításakor automatikusan 1-gyel nő a sorszám">
                                <input type="checkbox" id="plt-auto-inc" style="width:auto; margin:0;" onchange="savePilot()">
                                <span>Auto +1</span>
                            </label>
                        </div>
                        <div style="display:grid; grid-template-columns: 1fr 1fr; gap:4px;">
                            <input type="text" id="plt-name" placeholder="Pilóta neve (pl. Kovács János)" style="padding:4px 6px; font-size:0.82em; height:28px;" onchange="savePilot()">
                            <select id="plt-round" style="padding:2px 6px; font-size:0.82em; height:28px;" onchange="savePilot()">
                                <option value="Known 1">Ismert 1 (K1)</option>
                                <option value="Known 2">Ismert 2 (K2)</option>
                                <option value="Unknown 1">Ismeretlen 1 (U1)</option>
                                <option value="Unknown 2">Ismeretlen 2 (U2)</option>
                                <option value="Freestyle">Freestyle (Free)</option>
                                <option value="Test">Teszt repülés</option>
                            </select>
                        </div>
                        <div id="pilot-save-msg" style="display:none; font-size:0.72em; text-align:center; margin-top:2px; color:#00e676;"></div>
                    </div>

                    <!-- 2. Státusz & Diagnosztika -->
                    <div class="live-status-box">
                        <div style="display:flex; align-items:center; justify-content:space-between; gap:4px; overflow:hidden;">
                            <span id="active-pilot-badge" style="color:#00e676; font-weight:bold; font-size:0.95em; white-space:nowrap; overflow:hidden; text-overflow:ellipsis;">#1 Pilot (K1)</span>
                            <span id="rpm-val-display" style="font-size:0.8em; color:#2196F3; font-weight:bold; display:none; background:rgba(33, 150, 243, 0.15); border-radius:4px; padding:1px 5px; white-space:nowrap;">0 RPM</span>
                        </div>
                        <div style="display:flex; align-items:center; gap:6px;">
                            <span id="status-val-small" style="font-size:0.85em; color:#00e676; font-weight:bold; letter-spacing:0.4px; white-space:nowrap;">READY</span>
                            <span id="remote-status-badge" style="display:none; font-size:0.7em; padding:1px 4px; border-radius:4px; background:#333; color:#888; white-space:nowrap;">🎮 Nincs</span>
                        </div>
                        <div id="model-diag-badge" style="display:flex; gap:4px; flex-wrap:wrap; font-size:0.72em;">
                            <span id="badge-confidence" style="background:#1b5e20; color:#00e676; padding:1px 5px; border-radius:4px; font-weight:bold;">🎯 Conf: 100%</span>
                            <span id="badge-bpf" style="background:#1565c0; color:#90caf9; padding:1px 5px; border-radius:4px;">⚡ BPF: 0 Hz</span>
                            <span id="badge-foreign" style="display:none; background:#222; color:#888; padding:2px 6px; border-radius:6px;">✈️ Tiszta</span>
                        </div>
                    </div>

                    <!-- 3. Hatalmas Pontszám (SCORE) -->
                    <div class="live-score-box">
                        <div class="score-label" style="font-size:0.65em; color:#888; font-weight:bold; letter-spacing:1px; line-height:1;">SCORE</div>
                        <div id="rem-val-big" class="score-big">-</div>
                    </div>

                    <!-- 4. Vezérlő Gombok -->
                    <div class="live-ctrl-box">
                        <div id="controls-idle">
                            <button class="btn" onclick="startMeasurement()" style="padding:10px 14px; font-size:1.0em; height:100%; min-height:48px;">START MEASUREMENT</button>
                        </div>
                        <div id="controls-running" style="display:none;">
                            <div class="btn-group" style="margin-top:0;">
                                <button id="pause-btn" class="btn btn-pause" onclick="pauseMeasurement()" style="padding:10px 8px; font-size:0.95em; min-height:48px;">PAUSE</button>
                                <button id="stop-btn" class="btn btn-stop" onclick="stopMeasurement()" style="padding:10px 8px; font-size:0.95em; min-height:48px;">STOP</button>
                            </div>
                        </div>
                        <div id="controls-finished" style="display:none;">
                            <button class="btn" onclick="ackMeasurement()" style="background:#2196F3; padding:10px 14px; font-size:1.0em; min-height:48px;">BACK / NEW MEASUREMENT</button>
                        </div>
                    </div>
                </div>
                <div id="cloud-status-msg" style="text-align:center; margin-top:3px; font-weight:bold; font-size:0.75em; display:none;"></div>
            </div>

            <!-- Alsó 3/4: Nagy Felbontású Diagram és Kivezérlésjelző -->
            <div class="card live-chart-card">
                <div style="display:flex; justify-content:space-between; align-items:center; margin-bottom:4px;">
                    <div style="display:flex; align-items:center; gap:8px;">
                        <span style="font-size:0.85em; color:#00e676; font-weight:bold;" id="chart-scale-label">SOUND PRESSURE (dB SPL)</span>
                        <span id="meter-val-badge" style="font-size:0.78em; color:#fff; background:#2a2a2a; padding:1px 6px; border-radius:4px; font-weight:bold; border:1px solid #444;">-- dB</span>
                    </div>
                    <div style="display:flex; gap:4px;">
                        <button id="btn-scale-db" onclick="setChartMode('db')" style="background:#2196F3; color:white; border:none; padding:3px 8px; border-radius:4px; font-size:0.75em; cursor:pointer; font-weight:bold;">dB SPL</button>
                        <button id="btn-scale-rms" onclick="setChartMode('rms')" style="background:#333; color:#aaa; border:none; padding:3px 8px; border-radius:4px; font-size:0.75em; cursor:pointer; font-weight:bold;">RMS</button>
                    </div>
                </div>
                <div class="chart-container">
                    <div class="chart-box">
                        <canvas id="rmsChart"></canvas>
                    </div>
                    <div class="meter-box" title="Live Sound Pressure Level">
                        <div id="meter-val" class="meter-val">0</div>
                        <div class="meter-track">
                            <div id="meter-ref-line" class="meter-ref-line" style="bottom: 75%;" title="Reference Level"></div>
                            <div id="meter-fill" class="meter-fill"></div>
                        </div>
                        <div class="meter-label" id="meter-unit-label">dB SPL</div>
                    </div>
                </div>
            </div>
        </div>

        <div id="history" class="content">
            <div class="card">
                <div style="display:flex; justify-content:space-between; align-items:center; margin-bottom:12px; flex-wrap:wrap; gap:8px;">
                    <div style="color:#00e676; font-weight:bold; font-size:1.1em;">📊 Flight History (Helyi Napló)</div>
                    <div style="display:flex; gap:6px;">
                        <button class="btn" onclick="fetchHistory()" style="width:auto; margin-top:0; padding:6px 12px; font-size:0.8em; background:#2196F3; color:#fff;">🔄 Refresh</button>
                        <a href="/api/history/download.csv" class="btn" style="width:auto; margin-top:0; padding:6px 12px; font-size:0.8em; background:#4caf50; color:#fff; text-decoration:none; display:inline-block; text-align:center;">📥 CSV</a>
                        <button class="btn" onclick="clearHistory()" style="width:auto; margin-top:0; padding:6px 12px; font-size:0.8em; background:#f44336; color:#fff;">🗑️ Clear</button>
                    </div>
                </div>

                <div id="history-loading" style="text-align:center; padding:15px; color:#888;">Betöltés...</div>
                
                <div id="history-table-box" style="overflow-x:auto; display:none;">
                    <table style="width:100%; border-collapse:collapse; font-size:0.85em; text-align:left;">
                        <thead>
                            <tr style="border-bottom:1px solid #444; color:#888;">
                                <th style="padding:6px;">#</th>
                                <th style="padding:6px;">Pilot</th>
                                <th style="padding:6px;">Round</th>
                                <th style="padding:6px;">Score</th>
                                <th style="padding:6px;">Max dB</th>
                                <th style="padding:6px; text-align:center;">Action</th>
                            </tr>
                        </thead>
                        <tbody id="history-table-body"></tbody>
                    </table>
                </div>

                <div id="compare-control-box" style="margin-top:15px; padding:12px; background:#181818; border-radius:8px; border:1px solid #333; display:none;">
                    <div style="color:#2196F3; font-weight:bold; margin-bottom:8px; font-size:0.95em;">⚖️ Compare Two Flights (Repülések Összehasonlítása)</div>
                    <div style="display:flex; gap:10px; flex-wrap:wrap; align-items:flex-end;">
                        <div style="flex:1; min-width:130px;">
                            <label style="font-size:0.75em; color:#2196F3; font-weight:bold;">Flight A (Kék - Alap: Utolsó repülés):</label>
                            <select id="cmp-sel-a" style="padding:6px; font-size:0.85em;"></select>
                        </div>
                        <div style="flex:1; min-width:130px;">
                            <label style="font-size:0.75em; color:#ff9800; font-weight:bold;">Flight B (Narancs - Referencia):</label>
                            <select id="cmp-sel-b" style="padding:6px; font-size:0.85em;"></select>
                        </div>
                        <button class="btn" onclick="runComparison()" style="width:auto; margin-top:0; padding:7px 16px; font-size:0.85em; background:#2196F3; color:#fff;">📊 COMPARE</button>
                    </div>
                    <div id="compare-diff-box" style="margin-top:10px; display:none; padding:8px; background:#121212; border-radius:5px; font-size:0.85em; line-height:1.6;"></div>
                </div>
            </div>

            <div id="history-detail-card" class="card" style="display:none; padding:8px; background:#1a1a1a;">
                <div style="display:flex; justify-content:space-between; align-items:center; margin-bottom:4px;">
                    <span id="hist-chart-title" style="color:#00e676; font-weight:bold; font-size:0.85em;">SELECTED FLIGHT CURVE</span>
                    <button onclick="closeHistoryDetail()" style="background:#333; color:#aaa; border:none; padding:2px 8px; border-radius:4px; font-size:0.75em; cursor:pointer;">✖ Close</button>
                </div>
                <div class="chart-container">
                    <div class="chart-box">
                        <canvas id="histChart"></canvas>
                    </div>
                </div>
            </div>
        </div>

        <div id="spectrum" class="content">
            <div class="card" style="padding:6px 8px;">
                <div class="chart-container">
                    <div class="chart-box">
                        <canvas id="spectrumChart"></canvas>
                    </div>
                </div>
            </div>
            <div id="spectrum-info" class="info" style="text-align:center; color:#00e676; font-weight:bold;">
                Engine Sound Analyzer <span id="spec-rpm-val" style="color: #2196F3; margin-left: 10px;"></span>
            </div>
            <div class="info" style="margin-top:6px; text-align:center;">
                The graph shows the frequency composition of the sound (0-8000 Hz).
            </div>
        </div>

        <div id="doppler" class="content">
            <div class="tablet-grid-2">
                <div class="card" style="padding:6px 8px;">
                    <div class="stats" style="margin-bottom:4px;">
                        <div class="stat-item">Max Speed<br><span id="doppler-max-speed" class="stat-value">0 km/h</span></div>
                        <div class="stat-item">Center Freq<br><span id="doppler-center-freq" class="stat-value">0 Hz</span></div>
                    </div>
                    <div class="chart-container">
                        <div class="chart-box">
                            <canvas id="dopplerChart"></canvas>
                        </div>
                    </div>
                </div>
                <div class="card">
                    <h3 style="margin:0 0 10px 0; color:#2196F3; font-size: 1em;">Speed Calculator</h3>
                    <div class="info" style="margin-top:6px; line-height:1.6;">
                        Estimation of model speed based on Doppler effect frequency shift during high-speed passes.
                    </div>
                </div>
            </div>
        </div>

        <div id="network" class="content">
            <div class="tablet-grid-2">
                <div class="card">
                    <h3 style="margin:0 0 10px 0; color:#00e676; font-size: 1em;">WiFi Client (Internet)</h3>
                    <div id="sta-info" class="info" style="color:#eee; line-height:1.6;">-</div>
                    <button id="retry-wifi-btn" class="btn" onclick="retryWifi()" style="display:none; background:#2196F3; margin-top:10px;">Retry connection</button>
                </div>
                <div class="card">
                    <h3 style="margin:0 0 10px 0; color:#00e676; font-size: 1em;">Cloud Sync Diagnostics (Supabase)</h3>
                    <div id="cloud-diag-info" class="info" style="color:#eee; line-height:1.6; font-size:0.9em;">-</div>
                    <button id="test-cloud-btn" class="btn" onclick="testCloudConnection()" style="background:#2196F3; margin-top:10px; font-size:0.9em; padding:8px;">Test Cloud Connection</button>
                </div>
                <div class="card">
                    <h3 style="margin:0 0 10px 0; color:#00e676; font-size: 1em;">Access Point (Internal)</h3>
                    <div id="ap-info" class="info" style="color:#eee; line-height:1.6;">-</div>
                    <div id="ap-clients" style="margin-top:10px; font-size:0.9em; color:#aaa;"></div>
                </div>
                <div class="card">
                    <h3 style="margin:0 0 10px 0; color:#00e676; font-size: 1em;">🎮 Remote Controller (ESP-NOW)</h3>
                    <div id="remote-diag-info" class="info" style="color:#eee; line-height:1.6; font-size:0.9em;">-</div>
                    <div id="remote-buttons-visual" style="margin-top:10px; display:flex; gap:8px;">
                        <div id="rc-btn-start" style="flex:1; text-align:center; padding:8px 4px; border-radius:6px; background:#222; border:1px solid #444; color:#666; font-weight:bold; font-size:0.85em; transition: all 0.2s ease;">START</div>
                        <div id="rc-btn-pause" style="flex:1; text-align:center; padding:8px 4px; border-radius:6px; background:#222; border:1px solid #444; color:#666; font-weight:bold; font-size:0.85em; transition: all 0.2s ease;">PAUSE</div>
                        <div id="rc-btn-stop" style="flex:1; text-align:center; padding:8px 4px; border-radius:6px; background:#222; border:1px solid #444; color:#666; font-weight:bold; font-size:0.85em; transition: all 0.2s ease;">STOP</div>
                    </div>
                </div>
                <div class="card" style="border: 1px solid #333; font-size: 0.85em;">
                    <h3 style="color: #00e676; margin-top: 0; font-size: 1.1em;">System Information</h3>
                    <div style="display: flex; flex-direction: column; gap: 5px; color: #bbb;">
                        <div>Remote Controller: <span id="sys-remote-status-net-admin" style="color: #eee;">-</span></div>
                        <div>Free RAM: <span id="sys-heap-net-admin" style="color: #eee;">-</span> KB</div>
                        <div>Total PSRAM: <span id="sys-psram-total-net-admin" style="color: #eee;">-</span> KB</div>
                        <div>Free PSRAM: <span id="sys-psram-free-net-admin" style="color: #eee;">-</span> KB</div>
                        <div>CPU Load: <span id="sys-cpu-net-admin" style="color: #eee;">-</span> %</div>
                    </div>
                </div>
            </div>
            <div class="card" style="margin-top:10px;">
                <h3 style="margin:0 0 10px 0; color:#00e676; font-size: 1em;">Recent Visitors</h3>
                <div id="visitor-log" style="font-size:0.85em; color:#bbb;"></div>
            </div>
        </div>
    </div>

    <script>
        function logDbg(msg, isErr) {
            const box = document.getElementById('debug-log-content');
            if (box) {
                const time = new Date().toTimeString().split(' ')[0];
                const color = isErr ? '#f44336' : '#00e676';
                box.innerHTML = `<div style="color:${color};">[${time}] ${msg}</div>` + box.innerHTML;
            }
            if (isErr) console.error(msg); else console.log(msg);
        }

        window.onerror = function(msg, url, line, col, error) {
            logDbg(`JS HIBA: ${msg} (L${line})`, true);
            return false;
        };

        window.addEventListener('unhandledrejection', function(event) {
            logDbg(`PROMISE HIBA: ${event.reason}`, true);
        });

        function showTab(id) {
            logDbg("Fül választás: " + id);
            try {
                document.querySelectorAll('.content').forEach(c => {
                    c.style.display = (c.id === id) ? 'block' : 'none';
                    if (c.id === id) c.classList.add('active');
                    else c.classList.remove('active');
                });
                document.querySelectorAll('.tab').forEach(t => {
                    const oc = t.getAttribute('onclick') || '';
                    if (oc.indexOf("'" + id + "'") !== -1 || oc.indexOf('"' + id + '"') !== -1) {
                        t.classList.add('active');
                    } else {
                        t.classList.remove('active');
                    }
                });
                if (id === 'live' && typeof redrawCharts === 'function') setTimeout(redrawCharts, 50);
                if (id === 'history' && typeof fetchHistory === 'function') fetchHistory();
            } catch (e) {
                logDbg("showTab hiba: " + e, true);
            }
        }

        let configData = { reference_rms: 30000, background_rms: 500, min_freq: 100, max_freq: 5000 };
        let chartMode = 'db'; // 'db' (alapértelmezett logaritmikus) vagy 'rms'
        let lastCurveData = null, lastRemData = null, lastStep = 1, lastPausedData = null, lastFreqData = null;
        let activeHistData = null, activeCompareDataA = null, activeCompareDataB = null;

        function parseArrayField(val) {
            if (!val) return [];
            if (Array.isArray(val)) return val;
            if (typeof val === 'string') {
                try {
                    const p = JSON.parse(val);
                    if (Array.isArray(p)) return p;
                } catch(e) {}
                try {
                    const a = val.replace(/[\[\]]/g, '').split(',').map(Number).filter(n => !isNaN(n));
                    if (a.length > 0) return a;
                } catch(e) {}
            }
            return [];
        }

        function rmsToDb(rms) {
            if (!rms || rms < 1) return 30.0;
            let db = 120.0 + 20.0 * Math.log10(rms / 8388608.0);
            return Math.max(30.0, Math.min(130.0, db));
        }

        function setChartMode(mode) {
            chartMode = mode;
            const btnRms = document.getElementById('btn-scale-rms');
            const btnDb = document.getElementById('btn-scale-db');
            const lbl = document.getElementById('chart-scale-label');
            const mUnit = document.getElementById('meter-unit-label');
            if (btnRms && btnDb) {
                if (mode === 'db') {
                    btnDb.style.background = '#2196F3'; btnDb.style.color = 'white';
                    btnRms.style.background = '#333'; btnRms.style.color = '#aaa';
                    if (lbl) lbl.innerText = "SOUND PRESSURE (dB SPL)";
                    if (mUnit) mUnit.innerText = "dB SPL";
                } else {
                    btnRms.style.background = '#2196F3'; btnRms.style.color = 'white';
                    btnDb.style.background = '#333'; btnDb.style.color = '#aaa';
                    if (lbl) lbl.innerText = "NOISE CURVE (RMS)";
                    if (mUnit) mUnit.innerText = "LEVEL";
                }
            }
            if (lastCurveData) {
                drawChart('rmsChart', lastCurveData, lastRemData, lastStep, lastPausedData, lastFreqData);
            } else {
                drawChart('rmsChart', [], [], 1, [], []);
            }
            if (activeHistData && activeHistData.curve) {
                drawChart('histChart', activeHistData.curve, activeHistData.remaining_curve, activeHistData.step || 1, activeHistData.paused_curve, activeHistData.freq_curve);
            }
            if (activeCompareDataA && activeCompareDataB) {
                drawCompareChart('histChart', activeCompareDataA, activeCompareDataB);
            }
        }

        function drawChart(canvasId, data, remData, step, pausedData, freqData) {
            if (canvasId === 'rmsChart') {
                lastCurveData = data; lastRemData = remData; lastStep = step; lastPausedData = pausedData; lastFreqData = freqData;
            }
            const canvas = document.getElementById(canvasId);
            if (!canvas) return;
            const ctx = canvas.getContext('2d');
            const dpr = window.devicePixelRatio || 1;
            const clientW = canvas.clientWidth || (canvas.parentElement ? canvas.parentElement.clientWidth : 0) || 300;
            const clientH = canvas.clientHeight || (canvas.parentElement ? canvas.parentElement.clientHeight : 0) || 300;
            if (canvas.width !== Math.round(clientW * dpr) || canvas.height !== Math.round(clientH * dpr)) {
                canvas.width = Math.round(clientW * dpr);
                canvas.height = Math.round(clientH * dpr);
            }
            ctx.save();
            ctx.scale(dpr, dpr);
            ctx.clearRect(0, 0, clientW, clientH);
            
            const padding = { top: 20, right: 15, bottom: 28, left: 45 };
            const graphWidth = clientW - padding.left - padding.right;
            const graphHeight = clientH - padding.top - padding.bottom;
            if (graphWidth <= 0 || graphHeight <= 0) {
                ctx.restore();
                return;
            }

            const isDataEmpty = (!data || data.length === 0);

            // --- dB SPL NÉZET ---
            if (chartMode === 'db') {
                const minDb = 40;
                const maxDb = 120;
                const getYDb = (db) => padding.top + graphHeight - ((db - minDb) * (graphHeight / (maxDb - minDb)));

                // Rács és skála
                ctx.strokeStyle = '#282828'; ctx.lineWidth = 1;
                [40, 60, 80, 100, 120].forEach(d => {
                    const y = getYDb(d);
                    ctx.fillStyle = '#888'; ctx.font = '11px sans-serif'; ctx.textAlign = 'right';
                    ctx.fillText(d + 'dB', padding.left - 5, y + 4);
                    ctx.beginPath(); ctx.moveTo(padding.left, y); ctx.lineTo(padding.left + graphWidth, y); ctx.stroke();
                });

                ctx.strokeStyle = '#444'; ctx.lineWidth = 1;
                ctx.beginPath();
                ctx.moveTo(padding.left, padding.top); ctx.lineTo(padding.left, padding.top + graphHeight);
                ctx.lineTo(padding.left + graphWidth, padding.top + graphHeight);
                ctx.stroke();

                // Időtengely
                const totalSec = isDataEmpty ? 60 : Math.max(10, Math.ceil((data.length * 100 * (step || 1)) / 1000));
                ctx.fillStyle = '#888'; ctx.font = '11px sans-serif'; ctx.textAlign = 'center';
                ctx.fillText('0s', padding.left, padding.top + graphHeight + 18);
                ctx.fillText((totalSec * 0.5).toFixed(0) + 's', padding.left + graphWidth * 0.5, padding.top + graphHeight + 18);
                ctx.fillText(totalSec.toFixed(0) + 's', padding.left + graphWidth, padding.top + graphHeight + 18);

                // Alapzaj vonal dB-ben
                const bgDb = configData.background_rms ? rmsToDb(configData.background_rms) : 48.0;
                const bgY = getYDb(bgDb);
                ctx.strokeStyle = '#4caf50'; ctx.setLineDash([4, 4]); ctx.lineWidth = 1;
                ctx.beginPath(); ctx.moveTo(padding.left, bgY); ctx.lineTo(padding.left + graphWidth, bgY); ctx.stroke();
                ctx.fillStyle = '#4caf50'; ctx.textAlign = 'left'; ctx.font = '10px sans-serif';
                ctx.fillText('Bg: ' + Math.round(bgDb) + ' dB', padding.left + 6, bgY - 4);
                ctx.setLineDash([]);

                const validTrained = (configData.trained_points && Array.isArray(configData.trained_points)) ? configData.trained_points.filter(p => p && p.rms > 0) : [];
                if (validTrained.length > 0) {
                    const ptColors = ['#81c784', '#ffb74d', '#e57373'];
                    validTrained.forEach((p, idx) => {
                        const ptDb = rmsToDb(p.rms);
                        const ptY = getYDb(ptDb);
                        const col = ptColors[idx % ptColors.length];
                        const sc = (p.score !== undefined) ? p.score.toFixed(1) : (idx === 0 ? '9.5' : (idx === 1 ? '6.0' : '3.0'));
                        ctx.strokeStyle = col; ctx.setLineDash([5, 4]); ctx.lineWidth = 1.2;
                        ctx.beginPath(); ctx.moveTo(padding.left, ptY); ctx.lineTo(padding.left + graphWidth, ptY); ctx.stroke();
                        ctx.fillStyle = col; ctx.textAlign = 'left'; ctx.font = 'bold 10px sans-serif';
                        ctx.fillText(`Pt ${idx + 1} (${sc}p): ${Math.round(ptDb)} dB`, padding.left + 6, ptY - 4);
                    });
                    ctx.setLineDash([]);
                } else {
                    const refDb = configData.reference_rms ? rmsToDb(configData.reference_rms) : 94.0;
                    const refY = getYDb(refDb);
                    ctx.strokeStyle = '#f44336'; ctx.setLineDash([5, 4]); ctx.lineWidth = 1.5;
                    ctx.beginPath(); ctx.moveTo(padding.left, refY); ctx.lineTo(padding.left + graphWidth, refY); ctx.stroke();
                    ctx.fillStyle = '#f44336'; ctx.textAlign = 'left'; ctx.font = 'bold 11px sans-serif';
                    ctx.fillText('Ref: ' + Math.round(refDb) + ' dB', padding.left + 6, refY - 5);
                    ctx.setLineDash([]);
                }

                if (isDataEmpty) {
                    ctx.fillStyle = '#888'; ctx.font = 'italic 13px sans-serif'; ctx.textAlign = 'center';
                    if (canvasId === 'histChart') {
                        ctx.fillText('Nincs rögzített részletes görbe adat ehhez a méréshez', padding.left + graphWidth / 2, padding.top + graphHeight / 2);
                    } else {
                        ctx.fillText('MÉRÉSRE KÉSZ — Nyomd meg a START MEASUREMENT gombot', padding.left + graphWidth / 2, padding.top + graphHeight / 2);
                    }
                    ctx.restore();
                    return;
                }

                const stepX = (data.length > 1) ? (graphWidth / (data.length - 1)) : graphWidth;
                const getX = (i) => padding.left + (data.length > 1 ? i * stepX : graphWidth / 2);

                // Szünetek
                if (pausedData && pausedData.length > 0) {
                    ctx.fillStyle = 'rgba(255, 152, 0, 0.15)';
                    let inPause = false, startX = 0;
                    for (let i = 0; i < pausedData.length; i++) {
                        if (pausedData[i] && !inPause) { inPause = true; startX = getX(i); }
                        else if (!pausedData[i] && inPause) {
                            inPause = false; let endX = getX(i);
                            ctx.fillRect(startX, padding.top, endX - startX, graphHeight);
                        }
                    }
                    if (inPause) ctx.fillRect(startX, padding.top, getX(pausedData.length - 1) - startX, graphHeight);
                }

                // RPM görbe
                if (freqData && freqData.length > 0 && configData.rpm_mode > 0) {
                    const blades = configData.prop_blades || 2;
                    const maxRpm = configData.max_rpm_limit || 10000;
                    ctx.strokeStyle = 'rgba(33, 150, 243, 0.35)'; ctx.lineWidth = 1.5; ctx.setLineDash([3, 3]); ctx.beginPath();
                    let firstRpm = true;
                    freqData.forEach((f, i) => {
                        if (f > 0) {
                            let rpm = (f * 60) / blades;
                            if (rpm > maxRpm) rpm = maxRpm;
                            const x = getX(i);
                            const y = padding.top + graphHeight - (rpm * (graphHeight / maxRpm));
                            if (firstRpm) { ctx.moveTo(x, y); firstRpm = false; } else ctx.lineTo(x, y);
                        }
                    });
                    ctx.stroke(); ctx.setLineDash([]);
                }

                // Területkitöltés (Gradient)
                if (data.length > 1) {
                    const grad = ctx.createLinearGradient(0, padding.top, 0, padding.top + graphHeight);
                    grad.addColorStop(0, 'rgba(0, 230, 118, 0.35)');
                    grad.addColorStop(1, 'rgba(0, 230, 118, 0.02)');
                    ctx.fillStyle = grad;
                    ctx.beginPath();
                    ctx.moveTo(getX(0), padding.top + graphHeight);
                    data.forEach((v, i) => {
                        const db = rmsToDb(v);
                        ctx.lineTo(getX(i), getYDb(db));
                    });
                    ctx.lineTo(getX(data.length - 1), padding.top + graphHeight);
                    ctx.closePath();
                    ctx.fill();
                }

                // dB SPL Hangnyomás főkörvonal
                ctx.strokeStyle = '#00e676'; ctx.lineWidth = 2.5; ctx.beginPath();
                data.forEach((v, i) => { 
                    const db = rmsToDb(v);
                    const x = getX(i), y = getYDb(db); 
                    if (i === 0) ctx.moveTo(x, y); else ctx.lineTo(x, y); 
                });
                ctx.stroke();

                // Aktuális mérési fej pont
                if (data.length > 0) {
                    const lastIdx = data.length - 1;
                    const lastDb = rmsToDb(data[lastIdx]);
                    const lx = getX(lastIdx), ly = getYDb(lastDb);
                    ctx.fillStyle = '#00e676'; ctx.beginPath(); ctx.arc(lx, ly, 4, 0, Math.PI * 2); ctx.fill();
                    ctx.strokeStyle = '#fff'; ctx.lineWidth = 1.5; ctx.stroke();
                }

                // Remaining pontszám görbe
                if (remData && remData.length > 0) {
                    ctx.strokeStyle = '#ff9800'; ctx.lineWidth = 1.8; ctx.setLineDash([4, 3]); ctx.beginPath();
                    remData.forEach((v, i) => {
                        const x = getX(i);
                        const y = padding.top + graphHeight - (v * (graphHeight / 10));
                        if (i === 0) ctx.moveTo(x, y); else ctx.lineTo(x, y);
                    });
                    ctx.stroke(); ctx.setLineDash([]);
                }
                ctx.restore();
                return;
            }

            // --- RMS NÉZET ---
            const validTrainedRMS = (configData.trained_points && Array.isArray(configData.trained_points)) ? configData.trained_points.filter(p => p && p.rms > 0) : [];
            let baseRef = 30000;
            if (validTrainedRMS.length > 0) {
                let maxT = 0;
                validTrainedRMS.forEach(p => { if (p.rms > maxT) maxT = p.rms; });
                baseRef = maxT;
            } else if (configData.reference_rms && configData.reference_rms > 0) {
                baseRef = configData.reference_rms;
            }
            let maxRMS = baseRef * 1.2;
            if (maxRMS < 2000) maxRMS = 2000;
            if (data && data.length > 0) {
                for (let i = 0; i < data.length; i++) {
                    if (data[i] > maxRMS) maxRMS = data[i] * 1.1;
                }
            }
            const getY = (v) => padding.top + graphHeight - (v * (graphHeight / maxRMS));

            // Rács és skála
            ctx.strokeStyle = '#282828'; ctx.lineWidth = 1;
            [0, 0.25, 0.5, 0.75, 1.0].forEach(ratio => {
                const y = padding.top + graphHeight * (1.0 - ratio);
                const val = Math.round(maxRMS * ratio);
                ctx.fillStyle = '#888'; ctx.font = '11px sans-serif'; ctx.textAlign = 'right';
                ctx.fillText(val > 9999 ? (val/1000).toFixed(0) + 'k' : val, padding.left - 5, y + 4);
                ctx.beginPath(); ctx.moveTo(padding.left, y); ctx.lineTo(padding.left + graphWidth, y); ctx.stroke();
            });

            ctx.strokeStyle = '#444'; ctx.lineWidth = 1;
            ctx.beginPath();
            ctx.moveTo(padding.left, padding.top); ctx.lineTo(padding.left, padding.top + graphHeight);
            ctx.lineTo(padding.left + graphWidth, padding.top + graphHeight);
            ctx.stroke();

            // Időtengely
            const totalSec = isDataEmpty ? 60 : Math.max(10, Math.ceil((data.length * 100 * (step || 1)) / 1000));
            ctx.fillStyle = '#888'; ctx.font = '11px sans-serif'; ctx.textAlign = 'center';
            ctx.fillText('0s', padding.left, padding.top + graphHeight + 18);
            ctx.fillText((totalSec * 0.5).toFixed(0) + 's', padding.left + graphWidth * 0.5, padding.top + graphHeight + 18);
            ctx.fillText(totalSec.toFixed(0) + 's', padding.left + graphWidth, padding.top + graphHeight + 18);

            // Alapzaj vonal RMS-ben
            const bgY = getY(configData.background_rms || 500);
            ctx.strokeStyle = '#4caf50'; ctx.setLineDash([4, 4]); ctx.lineWidth = 1;
            ctx.beginPath(); ctx.moveTo(padding.left, bgY); ctx.lineTo(padding.left + graphWidth, bgY); ctx.stroke();
            ctx.fillStyle = '#4caf50'; ctx.textAlign = 'left'; ctx.font = '10px sans-serif';
            ctx.fillText('Bg: ' + Math.round(configData.background_rms || 500), padding.left + 6, bgY - 4);
            ctx.setLineDash([]);

            if (validTrainedRMS.length > 0) {
                const ptColors = ['#81c784', '#ffb74d', '#e57373'];
                validTrainedRMS.forEach((p, idx) => {
                    const ptY = getY(p.rms);
                    const col = ptColors[idx % ptColors.length];
                    const sc = (p.score !== undefined) ? p.score.toFixed(1) : (idx === 0 ? '9.5' : (idx === 1 ? '6.0' : '3.0'));
                    ctx.strokeStyle = col; ctx.setLineDash([5, 4]); ctx.lineWidth = 1.2;
                    ctx.beginPath(); ctx.moveTo(padding.left, ptY); ctx.lineTo(padding.left + graphWidth, ptY); ctx.stroke();
                    ctx.fillStyle = col; ctx.textAlign = 'left'; ctx.font = 'bold 10px sans-serif';
                    ctx.fillText(`Pt ${idx + 1} (${sc}p): ` + Math.round(p.rms), padding.left + 6, ptY - 4);
                });
                ctx.setLineDash([]);
            } else {
                const refY = getY(configData.reference_rms || 30000);
                ctx.strokeStyle = '#f44336'; ctx.setLineDash([5, 4]); ctx.lineWidth = 1.5;
                ctx.beginPath(); ctx.moveTo(padding.left, refY); ctx.lineTo(padding.left + graphWidth, refY); ctx.stroke();
                ctx.fillStyle = '#f44336'; ctx.textAlign = 'left'; ctx.font = 'bold 11px sans-serif';
                ctx.fillText('Ref: ' + Math.round(configData.reference_rms || 30000), padding.left + 6, refY - 5);
                ctx.setLineDash([]);
            }

            if (isDataEmpty) {
                ctx.fillStyle = '#555'; ctx.font = 'italic 14px sans-serif'; ctx.textAlign = 'center';
                ctx.fillText('MÉRÉSRE KÉSZ — Nyomd meg a START MEASUREMENT gombot', padding.left + graphWidth / 2, padding.top + graphHeight / 2);
                ctx.restore();
                return;
            }

            const stepX = (data.length > 1) ? (graphWidth / (data.length - 1)) : graphWidth;
            const getX = (i) => padding.left + (data.length > 1 ? i * stepX : graphWidth / 2);

            // Szünetek
            if (pausedData && pausedData.length > 0) {
                ctx.fillStyle = 'rgba(255, 152, 0, 0.15)';
                let inPause = false, startX = 0;
                for (let i = 0; i < pausedData.length; i++) {
                    if (pausedData[i] && !inPause) { inPause = true; startX = getX(i); }
                    else if (!pausedData[i] && inPause) {
                        inPause = false; let endX = getX(i);
                        ctx.fillRect(startX, padding.top, endX - startX, graphHeight);
                    }
                }
                if (inPause) ctx.fillRect(startX, padding.top, getX(pausedData.length - 1) - startX, graphHeight);
            }

            // RPM görbe
            if (freqData && freqData.length > 0 && configData.rpm_mode > 0) {
                const blades = configData.prop_blades || 2;
                const maxRpm = configData.max_rpm_limit || 10000;
                ctx.strokeStyle = 'rgba(33, 150, 243, 0.35)'; ctx.lineWidth = 1.5; ctx.setLineDash([3, 3]); ctx.beginPath();
                let firstRpm = true;
                freqData.forEach((f, i) => {
                    if (f > 0) {
                        let rpm = (f * 60) / blades;
                        if (rpm > maxRpm) rpm = maxRpm;
                        const x = getX(i);
                        const y = padding.top + graphHeight - (rpm * (graphHeight / maxRpm));
                        if (firstRpm) { ctx.moveTo(x, y); firstRpm = false; } else ctx.lineTo(x, y);
                    }
                });
                ctx.stroke(); ctx.setLineDash([]);
            }

            // Területkitöltés
            if (data.length > 1) {
                const grad = ctx.createLinearGradient(0, padding.top, 0, padding.top + graphHeight);
                grad.addColorStop(0, 'rgba(33, 150, 243, 0.35)');
                grad.addColorStop(1, 'rgba(33, 150, 243, 0.02)');
                ctx.fillStyle = grad;
                ctx.beginPath();
                ctx.moveTo(getX(0), padding.top + graphHeight);
                data.forEach((v, i) => { ctx.lineTo(getX(i), getY(v)); });
                ctx.lineTo(getX(data.length - 1), padding.top + graphHeight);
                ctx.closePath();
                ctx.fill();
            }

            // Fő RMS vonal
            ctx.strokeStyle = '#2196F3'; ctx.lineWidth = 2.5; ctx.beginPath();
            data.forEach((v, i) => { const x = getX(i), y = getY(v); if (i === 0) ctx.moveTo(x, y); else ctx.lineTo(x, y); });
            ctx.stroke();

            // Aktuális pont
            if (data.length > 0) {
                const lastIdx = data.length - 1;
                const lx = getX(lastIdx), ly = getY(data[lastIdx]);
                ctx.fillStyle = '#2196F3'; ctx.beginPath(); ctx.arc(lx, ly, 4, 0, Math.PI * 2); ctx.fill();
                ctx.strokeStyle = '#fff'; ctx.lineWidth = 1.5; ctx.stroke();
            }

            // Remaining pontszám
            if (remData && remData.length > 0) {
                ctx.strokeStyle = '#ff9800'; ctx.lineWidth = 1.8; ctx.setLineDash([4, 3]); ctx.beginPath();
                remData.forEach((v, i) => {
                    const x = getX(i);
                    const y = padding.top + graphHeight - (v * (graphHeight / 10));
                    if (i === 0) ctx.moveTo(x, y); else ctx.lineTo(x, y);
                });
                ctx.stroke(); ctx.setLineDash([]);
            }
            ctx.restore();
        }

        function shortenRound(r) {
            if (!r) return "K1";
            r = String(r).trim();
            if (r === "Known 1" || r.toLowerCase() === "ismert 1") return "K1";
            if (r === "Known 2" || r.toLowerCase() === "ismert 2") return "K2";
            if (r === "Unknown 1" || r.toLowerCase() === "ismeretlen 1") return "U1";
            if (r === "Unknown 2" || r.toLowerCase() === "ismeretlen 2") return "U2";
            if (r === "Freestyle" || r.toLowerCase() === "zenés kűr") return "Free";
            if (r === "Test" || r.toLowerCase() === "teszt") return "Test";
            return r.length > 6 ? r.substring(0, 5) : r;
        }

        async function fetchPilot() {
            try {
                const res = await fetch('/api/pilot');
                const p = await res.json();
                if (document.getElementById('plt-num')) document.getElementById('plt-num').value = p.pilot_number || 1;
                if (document.getElementById('plt-name')) document.getElementById('plt-name').value = p.pilot_name || "";
                if (document.getElementById('plt-round')) document.getElementById('plt-round').value = p.flight_round || "Known 1";
                if (document.getElementById('plt-auto-inc')) document.getElementById('plt-auto-inc').checked = (p.auto_increment !== false);
                updatePilotBadge(p.pilot_number, p.pilot_name, p.flight_round);
            } catch (e) { console.error(e); }
        }

        function updatePilotBadge(num, name, round) {
            const badge = document.getElementById('active-pilot-badge');
            if (badge) {
                const rShort = shortenRound(round);
                const n = (name && name.trim().length > 0) ? name.trim() : ("Pilot #" + num);
                badge.innerText = `#${num} ${n} (${rShort})`;
            }
        }

        async function savePilot() {
            const num = parseInt(document.getElementById('plt-num').value) || 1;
            const name = document.getElementById('plt-name').value;
            const round = document.getElementById('plt-round').value;
            const autoInc = document.getElementById('plt-auto-inc') ? document.getElementById('plt-auto-inc').checked : true;
            try {
                const formData = new FormData();
                formData.append('pilot_number', num);
                formData.append('pilot_name', name);
                formData.append('flight_round', round);
                formData.append('auto_increment', autoInc ? "1" : "0");
                const res = await fetch('/api/pilot', { method: 'POST', body: formData });
                const r = await res.json();
                if (document.getElementById('plt-auto-inc')) document.getElementById('plt-auto-inc').checked = (r.auto_increment !== false);
                updatePilotBadge(r.pilot_number, r.pilot_name, r.flight_round);
                const msg = document.getElementById('pilot-save-msg');
                if (msg) {
                    msg.innerText = `✅ Assigned: #${r.pilot_number} ${r.pilot_name} (${r.flight_round})`;
                    msg.style.color = "#00e676"; msg.style.display = "block";
                    setTimeout(() => { msg.style.display = "none"; }, 3000);
                }
            } catch (e) { console.error(e); }
        }

        async function stepPilotNum(delta) {
            const inp = document.getElementById('plt-num');
            if (inp) {
                let cur = parseInt(inp.value) || 1;
                cur = Math.max(1, cur + delta);
                inp.value = cur;
                savePilot();
            }
        }

        async function nextPilot() {
            const inp = document.getElementById('plt-num');
            if (inp) {
                let cur = parseInt(inp.value) || 1;
                inp.value = cur + 1;
                if (document.getElementById('plt-name')) document.getElementById('plt-name').value = "";
                savePilot();
            }
        }

        let historyRawList = [];

        async function fetchHistory() {
            const loading = document.getElementById('history-loading');
            const tableBox = document.getElementById('history-table-box');
            const tbody = document.getElementById('history-table-body');
            const cmpBox = document.getElementById('compare-control-box');
            if (loading) { loading.innerText = "Betöltés..."; loading.style.display = "block"; }
            if (tableBox) tableBox.style.display = "none";
            if (cmpBox) cmpBox.style.display = "none";
            if (tbody) tbody.innerHTML = "";
            try {
                const res = await fetch('/api/history');
                const data = await res.json();
                historyRawList = data || [];
                if (loading) loading.style.display = "none";
                if (!data || data.length === 0) {
                    if (loading) {
                        loading.innerText = "Nincs még elmentett mérési előzmény.";
                        loading.style.display = "block";
                    }
                    return;
                }
                if (tableBox) tableBox.style.display = "block";
                const list = [...data].reverse();
                list.forEach(item => {
                    const tr = document.createElement('tr');
                    tr.style.borderBottom = "1px solid #333";
                    const score = item.score !== undefined ? item.score : 0;
                    const scoreColor = score >= 9.5 ? "#00e676" : (score >= 6.5 ? "#ffff00" : (score >= 3.0 ? "#ff9800" : "#f44336"));
                    tr.innerHTML = `
                        <td style="padding:6px; font-weight:bold;">#${item.pilot_number || item.idx}</td>
                        <td style="padding:6px; color:#fff;">${item.pilot_name || "-"}</td>
                        <td style="padding:6px; color:#888;">${item.flight_round || "-"}</td>
                        <td style="padding:6px; color:${scoreColor}; font-weight:bold;">${score.toFixed(1)}</td>
                        <td style="padding:6px; color:#aaa;">${Math.round(item.max_db || 0)} dB</td>
                        <td style="padding:6px; text-align:center;">
                            <button onclick="viewHistoryDetail(${item.idx}, '${item.pilot_name || ''}', ${item.pilot_number || 1}, ${score}, ${item.max_db || 0})" style="background:#2196F3; color:#fff; border:none; padding:4px 8px; border-radius:4px; font-size:0.8em; cursor:pointer;">📈 View</button>
                        </td>
                    `;
                    tbody.appendChild(tr);
                });

                // Összehasonlító legördülők feltöltése (Flight A: Utolsó repülés, Flight B: Másik)
                if (data.length >= 2 && cmpBox) {
                    cmpBox.style.display = "block";
                    const selA = document.getElementById('cmp-sel-a');
                    const selB = document.getElementById('cmp-sel-b');
                    if (selA && selB) {
                        selA.innerHTML = ""; selB.innerHTML = "";
                        const lastIdx = data.length - 1;
                        data.forEach((item, i) => {
                            const optTxt = `#${item.pilot_number || item.idx} ${item.pilot_name || 'Pilot'} (${(item.score || 0).toFixed(1)} pt, ${Math.round(item.max_db || 0)} dB)`;
                            const optA = document.createElement('option');
                            optA.value = item.idx; optA.innerText = (i === lastIdx ? "👉 [Last Flight] " : "") + optTxt;
                            selA.appendChild(optA);

                            const optB = document.createElement('option');
                            optB.value = item.idx; optB.innerText = optTxt;
                            selB.appendChild(optB);
                        });
                        selA.value = data[lastIdx].idx;
                        selB.value = data[Math.max(0, lastIdx - 1)].idx;
                    }
                }
            } catch (e) {
                console.error(e);
                if (loading) { loading.innerText = "Hiba a napló betöltésekor."; loading.style.display = "block"; }
            }
        }

        async function viewHistoryDetail(idx, name, pNum, score, maxDb) {
            const card = document.getElementById('history-detail-card');
            const title = document.getElementById('hist-chart-title');
            const diffBox = document.getElementById('compare-diff-box');
            if (card) card.style.display = "block";
            if (diffBox) diffBox.style.display = "none";
            if (title) title.innerText = `PILOT #${pNum} ${name} | SCORE: ${score.toFixed(1)} | MAX: ${Math.round(maxDb)} dB [Betöltés...]`;
            try {
                const res = await fetch(`/api/history/detail?idx=${idx}`);
                if (!res.ok) throw new Error(`HTTP ${res.status}`);
                const data = await res.json();

                let curve = parseArrayField(data.curve || data.rms_curve || data.rmsHistory);
                let remCurve = parseArrayField(data.remaining_curve || data.rem_curve);
                let freqCurve = parseArrayField(data.freq_curve || data.rpm_curve);
                let pausedCurve = parseArrayField(data.paused_curve);
                let step = data.step || 1;

                if (!curve) curve = [];
                if (!remCurve) remCurve = [];
                if (!freqCurve) freqCurve = [];
                if (!pausedCurve) pausedCurve = [];

                activeHistData = {
                    ...data,
                    curve: curve,
                    remaining_curve: remCurve,
                    freq_curve: freqCurve,
                    paused_curve: pausedCurve,
                    step: step,
                    pilot_number: data.pilot_number || pNum,
                    pilot_name: data.pilot_name || name,
                    final_remaining: data.final_remaining !== undefined ? data.final_remaining : score
                };
                activeCompareDataA = null;
                activeCompareDataB = null;
                
                const durSec = data.duration_ms ? Math.round(data.duration_ms / 1000) : (curve.length * step * 0.1).toFixed(0);
                const actualScore = data.final_remaining !== undefined ? data.final_remaining : score;
                const actualMaxDb = data.max_db_spl !== undefined ? data.max_db_spl : maxDb;
                if (title) title.innerText = `PILOT #${activeHistData.pilot_number} ${activeHistData.pilot_name} | SCORE: ${Number(actualScore).toFixed(1)} | MAX: ${Math.round(actualMaxDb)} dB | ${durSec}s`;
                
                requestAnimationFrame(() => {
                    drawChart('histChart', curve, remCurve, step, pausedCurve, freqCurve);
                });
                card.scrollIntoView({ behavior: 'smooth' });
            } catch (e) {
                console.error("Görbe betöltési hiba:", e);
                if (title) title.innerText = `PILOT #${pNum} ${name} | SCORE: ${score.toFixed(1)} | MAX: ${Math.round(maxDb)} dB (Hiba a betöltéskor)`;
            }
        }

        async function runComparison() {
            const selA = document.getElementById('cmp-sel-a');
            const selB = document.getElementById('cmp-sel-b');
            const diffBox = document.getElementById('compare-diff-box');
            if (!selA || !selB) return;
            const idxA = parseInt(selA.value);
            const idxB = parseInt(selB.value);
            try {
                const [resA, resB] = await Promise.all([
                    fetch(`/api/history/detail?idx=${idxA}`),
                    fetch(`/api/history/detail?idx=${idxB}`)
                ]);
                const rawA = await resA.json();
                const rawB = await resB.json();

                const normalizeFlight = (raw, defaultIdx) => {
                    let curve = parseArrayField(raw.curve || raw.rms_curve || raw.rmsHistory);
                    let remCurve = parseArrayField(raw.remaining_curve || raw.rem_curve);
                    let freqCurve = parseArrayField(raw.freq_curve || raw.rpm_curve);
                    let pausedCurve = parseArrayField(raw.paused_curve);
                    let step = raw.step || 1;
                    let score = raw.final_remaining !== undefined ? raw.final_remaining : (raw.score !== undefined ? raw.score : 10.0);
                    if (!curve) curve = [];
                    if (!remCurve) remCurve = [];
                    if (!freqCurve) freqCurve = [];
                    if (!pausedCurve) pausedCurve = [];
                    return {
                        ...raw,
                        curve: curve,
                        remaining_curve: remCurve,
                        freq_curve: freqCurve,
                        paused_curve: pausedCurve,
                        step: step,
                        pilot_number: raw.pilot_number || defaultIdx,
                        pilot_name: raw.pilot_name || '',
                        final_remaining: score
                    };
                };

                const dataA = normalizeFlight(rawA, idxA);
                const dataB = normalizeFlight(rawB, idxB);

                activeHistData = null;
                activeCompareDataA = dataA;
                activeCompareDataB = dataB;
                const card = document.getElementById('history-detail-card');
                const title = document.getElementById('hist-chart-title');
                if (card) card.style.display = "block";
                if (title) title.innerText = `⚖️ COMPARISON: [Flight A: #${dataA.pilot_number || idxA} ${dataA.pilot_name || ''}] vs [Flight B: #${dataB.pilot_number || idxB} ${dataB.pilot_name || ''}]`;
                
                requestAnimationFrame(() => {
                    drawCompareChart('histChart', dataA, dataB);
                });

                if (diffBox) {
                    const scoreA = dataA.final_remaining || 0;
                    const scoreB = dataB.final_remaining || 0;
                    const maxDbA = dataA.max_db_spl || rmsToDb(dataA.max_rms || 0);
                    const maxDbB = dataB.max_db_spl || rmsToDb(dataB.max_rms || 0);
                    const deltaScore = scoreA - scoreB;
                    const deltaDb = maxDbA - maxDbB;
                    
                    let scoreTxt = deltaScore > 0 ? `<span style='color:#00e676;'>+${deltaScore.toFixed(1)} pt (Jobb)</span>` : (deltaScore < 0 ? `<span style='color:#f44336;'>${deltaScore.toFixed(1)} pt (Gyengébb)</span>` : "Azonos pontszám");
                    let dbTxt = deltaDb < 0 ? `<span style='color:#00e676;'>${deltaDb.toFixed(1)} dB (Halkabb)</span>` : (deltaDb > 0 ? `<span style='color:#f44336;'>+${deltaDb.toFixed(1)} dB (Hangosabb)</span>` : "Azonos csúcszaj");

                    diffBox.innerHTML = `
                        <div style="font-weight:bold; margin-bottom:4px; color:#2196F3;">Delta Statisztika (Flight A - Flight B):</div>
                        <div>• Pontszám eltérés: <b>${scoreTxt}</b> (A: ${Number(scoreA).toFixed(1)} pt vs B: ${Number(scoreB).toFixed(1)} pt)</div>
                        <div>• Csúcs hangnyomás eltérés: <b>${dbTxt}</b> (A: ${Number(maxDbA).toFixed(1)} dB vs B: ${Number(maxDbB).toFixed(1)} dB)</div>
                    `;
                    diffBox.style.display = "block";
                }
                card.scrollIntoView({ behavior: 'smooth' });
            } catch (e) { console.error(e); }
        }

        function drawCompareChart(canvasId, flA, flB) {
            const canvas = document.getElementById(canvasId);
            if (!canvas) return;
            const ctx = canvas.getContext('2d');
            const dpr = window.devicePixelRatio || 1;
            const clientW = canvas.clientWidth || (canvas.parentElement ? canvas.parentElement.clientWidth : 0) || 300;
            const clientH = canvas.clientHeight || (canvas.parentElement ? canvas.parentElement.clientHeight : 0) || 260;
            canvas.width = clientW * dpr;
            canvas.height = clientH * dpr;
            ctx.scale(dpr, dpr);
            ctx.clearRect(0, 0, clientW, clientH);
            const padding = { top: 20, right: 10, bottom: 30, left: 45 };
            const graphWidth = clientW - padding.left - padding.right;
            const graphHeight = clientH - padding.top - padding.bottom;
            if (graphWidth <= 0 || graphHeight <= 0) return;

            const lenA = (flA && flA.curve) ? flA.curve.length : 0;
            const lenB = (flB && flB.curve) ? flB.curve.length : 0;
            const maxLen = Math.max(lenA, lenB);
            if (maxLen < 1) {
                ctx.fillStyle = '#888'; ctx.font = 'italic 13px sans-serif'; ctx.textAlign = 'center';
                ctx.fillText('Egyik méréshez sem található részletes görbe adat', padding.left + graphWidth / 2, padding.top + graphHeight / 2);
                return;
            }
            const stepX = (maxLen > 1) ? (graphWidth / (maxLen - 1)) : graphWidth;
            const getX = (i) => padding.left + (maxLen > 1 ? i * stepX : graphWidth / 2);

            const stepA = (flA && flA.step) ? flA.step : 1;
            const stepB = (flB && flB.step) ? flB.step : 1;
            const maxSec = Math.max((lenA * 100 * stepA) / 1000, (lenB * 100 * stepB) / 1000);

            if (chartMode === 'db') {
                const minDb = 40, maxDb = 120;
                const getYDb = (db) => padding.top + graphHeight - ((db - minDb) * (graphHeight / (maxDb - minDb)));

                ctx.strokeStyle = '#333'; ctx.lineWidth = 1; ctx.beginPath();
                ctx.moveTo(padding.left, padding.top); ctx.lineTo(padding.left, padding.top + graphHeight);
                ctx.lineTo(padding.left + graphWidth, padding.top + graphHeight); ctx.stroke();
                ctx.fillStyle = '#888'; ctx.font = '10px sans-serif'; ctx.textAlign = 'right';
                [120, 100, 80, 60, 40].forEach(d => {
                    const y = getYDb(d);
                    ctx.fillText(d + 'dB', padding.left - 4, y + 4);
                    ctx.strokeStyle = '#222'; ctx.beginPath(); ctx.moveTo(padding.left, y); ctx.lineTo(padding.left + graphWidth, y); ctx.stroke();
                });
                ctx.textAlign = 'center';
                ctx.fillText('0s', padding.left, padding.top + graphHeight + 15); ctx.fillText(maxSec.toFixed(0) + 's', padding.left + graphWidth, padding.top + graphHeight + 15);

                // Flight B (Narancssárga szaggatott)
                if (flB && flB.curve && flB.curve.length > 0) {
                    ctx.strokeStyle = '#ff9800'; ctx.lineWidth = 2; ctx.setLineDash([4, 3]); ctx.beginPath();
                    flB.curve.forEach((v, i) => { const db = rmsToDb(v); const x = getX(i); const y = getYDb(db); if (i === 0) ctx.moveTo(x, y); else ctx.lineTo(x, y); });
                    ctx.stroke();
                }

                // Flight A (Kék folytonos)
                if (flA && flA.curve && flA.curve.length > 0) {
                    ctx.strokeStyle = '#2196F3'; ctx.lineWidth = 2; ctx.setLineDash([]); ctx.beginPath();
                    flA.curve.forEach((v, i) => { const db = rmsToDb(v); const x = getX(i); const y = getYDb(db); if (i === 0) ctx.moveTo(x, y); else ctx.lineTo(x, y); });
                    ctx.stroke();
                }
            } else {
                let baseRef = (configData.trained_points && configData.trained_points[2] && configData.trained_points[2].rms > 0) ? configData.trained_points[2].rms : (configData.reference_rms || 30000);
                let maxRMS = Math.max(baseRef * 1.1, 1000);
                if (flA && flA.curve) flA.curve.forEach(v => { if (v > maxRMS) maxRMS = v; });
                if (flB && flB.curve) flB.curve.forEach(v => { if (v > maxRMS) maxRMS = v; });
                const getY = (v) => padding.top + graphHeight - (v * (graphHeight / maxRMS));

                ctx.strokeStyle = '#333'; ctx.lineWidth = 1; ctx.beginPath();
                ctx.moveTo(padding.left, padding.top); ctx.lineTo(padding.left, padding.top + graphHeight);
                ctx.lineTo(padding.left + graphWidth, padding.top + graphHeight); ctx.stroke();
                ctx.fillStyle = '#888'; ctx.font = '10px sans-serif'; ctx.textAlign = 'right';
                ctx.fillText(Math.round(maxRMS), padding.left - 5, padding.top + 5); ctx.fillText('0', padding.left - 5, padding.top + graphHeight);
                ctx.textAlign = 'center';
                ctx.fillText('0s', padding.left, padding.top + graphHeight + 15); ctx.fillText(maxSec.toFixed(0) + 's', padding.left + graphWidth, padding.top + graphHeight + 15);

                // Flight B (Narancs)
                if (flB && flB.curve && flB.curve.length > 0) {
                    ctx.strokeStyle = '#ff9800'; ctx.lineWidth = 2; ctx.setLineDash([4, 3]); ctx.beginPath();
                    flB.curve.forEach((v, i) => { const x = getX(i); const y = getY(v); if (i === 0) ctx.moveTo(x, y); else ctx.lineTo(x, y); });
                    ctx.stroke();
                }

                // Flight A (Kék)
                if (flA && flA.curve && flA.curve.length > 0) {
                    ctx.strokeStyle = '#2196F3'; ctx.lineWidth = 2; ctx.setLineDash([]); ctx.beginPath();
                    flA.curve.forEach((v, i) => { const x = getX(i); const y = getY(v); if (i === 0) ctx.moveTo(x, y); else ctx.lineTo(x, y); });
                    ctx.stroke();
                }
            }

            // Legend kirajzolása
            ctx.setLineDash([]);
            ctx.fillStyle = '#2196F3'; ctx.fillRect(padding.left + 5, padding.top + 5, 12, 4);
            ctx.fillStyle = '#fff'; ctx.font = '10px sans-serif'; ctx.textAlign = 'left';
            ctx.fillText(`Flight A (#${(flA && flA.pilot_number) || 'A'})`, padding.left + 22, padding.top + 10);

            ctx.fillStyle = '#ff9800'; ctx.fillRect(padding.left + 110, padding.top + 5, 12, 4);
            ctx.fillStyle = '#fff'; ctx.fillText(`Flight B (#${(flB && flB.pilot_number) || 'B'})`, padding.left + 127, padding.top + 10);
        }

        function closeHistoryDetail() {
            const card = document.getElementById('history-detail-card');
            const diffBox = document.getElementById('compare-diff-box');
            if (card) card.style.display = "none";
            if (diffBox) diffBox.style.display = "none";
            activeHistData = null;
            activeCompareDataA = null;
            activeCompareDataB = null;
        }

        async function clearHistory() {
            if (!confirm("Biztosan törölni szeretnéd a helyi mérési naplót? Ez nem vonható vissza!")) return;
            try {
                await fetch('/api/history/clear', { method: 'POST' });
                closeHistoryDetail();
                fetchHistory();
            } catch (e) { console.error(e); }
        }

        function drawSpectrum(canvasId, spectrum) {
            const canvas = document.getElementById(canvasId);
            if (!canvas) return;
            const ctx = canvas.getContext('2d');
            if (canvas.width !== canvas.clientWidth) { canvas.width = canvas.clientWidth; canvas.height = canvas.clientHeight; }
            const w = canvas.width, h = canvas.height;
            ctx.fillStyle = '#1a1a1a'; ctx.fillRect(0, 0, w, h);
            if (!spectrum || spectrum.length === 0) return;
            const barWidth = w / spectrum.length;
            
            spectrum.forEach((v, i) => {
                const barHeight = (v / 255) * h;
                const freq = (i / spectrum.length) * 8000;
                const isFiltered = (configData.min_freq && freq < configData.min_freq) || (configData.max_freq && freq > configData.max_freq);
                
                if (isFiltered) {
                    ctx.fillStyle = '#441111'; // Filtered noise color
                } else {
                    const hue = 140 + (i / spectrum.length) * 100;
                    ctx.fillStyle = `hsl(${hue}, 80%, 50%)`;
                }
                ctx.fillRect(i * barWidth, h - barHeight, Math.max(1, barWidth - 1), barHeight);
            });

            if (configData.min_freq && configData.max_freq) {
                const minX = (configData.min_freq / 8000) * w, maxX = (configData.max_freq / 8000) * w;
                
                // Red overlays for filtered noise
                ctx.fillStyle = 'rgba(255, 0, 0, 0.15)';
                ctx.fillRect(0, 0, minX, h);
                ctx.fillRect(maxX, 0, w - maxX, h);
                
                // Allowed range highlight
                ctx.fillStyle = 'rgba(0, 230, 118, 0.05)';
                ctx.fillRect(minX, 0, maxX - minX, h);
                
                ctx.strokeStyle = 'rgba(0, 230, 118, 0.5)'; ctx.setLineDash([5, 5]);
                ctx.beginPath(); ctx.moveTo(minX, 0); ctx.lineTo(minX, h); ctx.stroke();
                ctx.beginPath(); ctx.moveTo(maxX, 0); ctx.lineTo(maxX, h); ctx.stroke();
                ctx.setLineDash([]);
                
                ctx.fillStyle = 'rgba(255, 82, 82, 0.8)'; ctx.font = 'bold 10px Arial';
                if (minX > 45) ctx.fillText('FILTERED NOISE', 5, h - 10);
                if (w - maxX > 45) ctx.fillText('FILTERED NOISE', maxX + 5, h - 10);
            }
            ctx.fillStyle = '#fff'; ctx.font = '10px Arial'; ctx.fillText('0 Hz', 5, 15); ctx.fillText('8000 Hz', w - 45, 15);
        }

        function drawFreqChart(canvasId, data, step) {
            const canvas = document.getElementById(canvasId);
            if (!canvas) return;
            const ctx = canvas.getContext('2d');
            const dpr = window.devicePixelRatio || 1;
            const rect = canvas.getBoundingClientRect();
            canvas.width = rect.width * dpr;
            canvas.height = rect.height * dpr;
            ctx.scale(dpr, dpr);
            ctx.clearRect(0, 0, rect.width, rect.height);
            const padding = { top: 20, right: 10, bottom: 30, left: 45 };
            const graphWidth = rect.width - padding.left - padding.right;
            const graphHeight = rect.height - padding.top - padding.bottom;
            if (!data || data.length < 2) return;
            let minF = 10000, maxF = 0;
            for (let f of data) { if (f > 0) { if (f < minF) minF = f; if (f > maxF) maxF = f; } }
            if (maxF === 0) { minF = 0; maxF = 1000; }
            const range = (maxF - minF) * 1.5 || 100;
            const baseF = minF - range * 0.2;
            const stepX = graphWidth / (data.length - 1);
            const getY = (v) => padding.top + graphHeight - ((v - baseF) * (graphHeight / range));
            const getX = (i) => padding.left + i * stepX;
            ctx.strokeStyle = '#333'; ctx.lineWidth = 1; ctx.beginPath();
            ctx.moveTo(padding.left, padding.top); ctx.lineTo(padding.left, padding.top + graphHeight);
            ctx.lineTo(padding.left + graphWidth, padding.top + graphHeight); ctx.stroke();
            ctx.fillStyle = '#888'; ctx.font = '10px sans-serif'; ctx.textAlign = 'right';
            ctx.fillText(Math.round(maxF) + 'Hz', padding.left - 5, padding.top + 5);
            ctx.fillText(Math.round(minF) + 'Hz', padding.left - 5, padding.top + graphHeight);
            ctx.strokeStyle = '#2196F3'; ctx.lineWidth = 2; ctx.beginPath();
            let first = true;
            data.forEach((v, i) => {
                if (v > 0) {
                    const x = getX(i); const y = getY(v);
                    if (first) { ctx.moveTo(x, y); first = false; } else ctx.lineTo(x, y);
                }
            });
            ctx.stroke();
        }

        function calculateDopplerSpeed() {
            if (!lastFreqData || lastFreqData.length < 10) return;
            let maxDrop = 0; let fHigh = 0, fLow = 0;
            for (let i = 5; i < lastFreqData.length - 5; i++) {
                let high = lastFreqData[i-5], low = lastFreqData[i+5];
                if (high > 0 && low > 0 && (high - low) > maxDrop) {
                    maxDrop = high - low; fHigh = high; fLow = low;
                }
            }
            if (maxDrop > 5) {
                const vs = 343; // Hangsebesseg
                const speedKMH = vs * (fHigh - fLow) / (fHigh + fLow) * 3.6;
                document.getElementById('doppler-max-speed').innerText = speedKMH.toFixed(1) + " km/h";
                document.getElementById('doppler-center-freq').innerText = Math.round((fHigh + fLow)/2) + " Hz";
            }
        }

        let isFetching = false;
        let fetchTimer = null;

        async function fetchData() {
            if (isFetching) return false;
            isFetching = true;
            let isRunningState = false;
            try {
                const response = await fetch('/api/data');
                const data = await response.json();
                const status = data.status, isRunning = (status === "running"), isPaused = (status === "paused"), isFinished = (status === "finished");
                isRunningState = isRunning;

                let scoreVal = data.final_remaining !== undefined ? data.final_remaining : (data.status === "idle" ? 10.0 : 0);
                if (isFinished) {
                    scoreVal = Math.ceil(scoreVal * 2) / 2; // Round up to nearest 0.5
                }
                const scoreStr = scoreVal.toFixed(1);

                const remBig = document.getElementById('rem-val-big');
                if(remBig) {
                    remBig.innerText = scoreStr;
                    remBig.style.fontSize = isFinished ? "4.2em" : "3.4em";
                    
                    remBig.classList.remove('blink');
                    if (scoreVal >= 9.5) remBig.style.color = "#00e676"; // Green
                    else if (scoreVal >= 6.5) remBig.style.color = "#ffff00"; // Yellow
                    else if (scoreVal >= 3.0) remBig.style.color = "#ff9800"; // Orange
                    else {
                        remBig.style.color = "#f44336"; // Red
                        if (isRunning || isPaused || isFinished) remBig.classList.add('blink');
                    }
                }

                if(data.rpm !== undefined && data.rpm > 0) {
                    const rpmTxt = Math.round(data.rpm) + " RPM";
                    if(document.getElementById('rpm-val-display')) { document.getElementById('rpm-val-display').innerText = rpmTxt; document.getElementById('rpm-val-display').style.display = 'block'; }
                } else {
                    if(document.getElementById('rpm-val-display')) document.getElementById('rpm-val-display').style.display = 'none';
                }

                if(document.getElementById('status-val-small')) {
                    if (isPaused) { 
                        let pReason = (data.pause_reason && data.pause_reason.length > 0) ? data.pause_reason.replace("Auto-Pause: ", "").substring(0, 10) : "";
                        document.getElementById('status-val-small').innerText = pReason.length > 0 ? ("PAUSE (" + pReason + ")") : "PAUSED"; 
                        document.getElementById('status-val-small').style.color = "#ff9800"; 
                        if (remBig) remBig.style.opacity = (Math.floor(Date.now() / 500) % 2) ? 1 : 0.3; 
                    }
                    else if (isRunning) { 
                        document.getElementById('status-val-small').innerText = "RUNNING..."; 
                        document.getElementById('status-val-small').style.color = "#ff9800"; 
                        if (remBig) remBig.style.opacity = 1; 
                    }
                    else if (isFinished) { 
                        document.getElementById('status-val-small').innerText = "FINISHED"; 
                        document.getElementById('status-val-small').style.color = "#00e676"; 
                        if (remBig) remBig.style.opacity = 1; 
                    }
                    else { 
                        document.getElementById('status-val-small').innerText = "READY"; 
                        document.getElementById('status-val-small').style.color = "#00e676"; 
                        if (remBig) remBig.style.opacity = 1; 
                    }
                }
                if (isRunning || isPaused) {
                    document.getElementById('controls-idle').style.display = 'none'; document.getElementById('controls-running').style.display = 'block'; document.getElementById('controls-finished').style.display = 'none';
                    document.getElementById('pause-btn').innerText = isPaused ? "CONTINUE" : "PAUSE";
                    document.getElementById('stop-btn').disabled = false; document.getElementById('stop-btn').innerText = "STOP"; document.getElementById('pause-btn').disabled = false;
                } else if (isFinished) {
                    document.getElementById('controls-idle').style.display = 'none'; document.getElementById('controls-running').style.display = 'none'; document.getElementById('controls-finished').style.display = 'block';
                    document.querySelector('#controls-finished .btn').disabled = false;
                } else {
                    document.getElementById('controls-idle').style.display = 'block'; document.getElementById('controls-running').style.display = 'none'; document.getElementById('controls-finished').style.display = 'none';
                    const idleBtn = document.querySelector('#controls-idle .btn');
                    if(idleBtn) { idleBtn.innerText = "START MEASUREMENT"; idleBtn.disabled = false; }
                }
                if (data.curve) drawChart('rmsChart', data.curve, data.remaining_curve, data.step, data.paused_curve, data.freq_curve);
                else drawChart('rmsChart', [], [], 1, [], []);
                
                if (data.pilot_number !== undefined) {
                    updatePilotBadge(data.pilot_number, data.pilot_name, data.flight_round);
                }

                // Live Noise Level Bar frissitese (Azonnali nyers/peak RMS alapjan, hogy a taps es valos ideju hang is latszodjon!)
                const rawRms = data.raw_rms !== undefined ? data.raw_rms : 0;
                const peakRms = data.peak_rms !== undefined ? data.peak_rms : 0;
                const motorRms = data.motor_rms !== undefined ? data.motor_rms : 0;
                const curRms = Math.max(rawRms, peakRms, motorRms);
                let refRms = 30000;
                if (configData && configData.trained_points && configData.trained_points[2] && configData.trained_points[2].rms > 0) {
                    refRms = configData.trained_points[2].rms;
                } else if (configData && configData.reference_rms && configData.reference_rms > 0) {
                    refRms = configData.reference_rms;
                }
                
                const meterVal = document.getElementById('meter-val');
                const meterValBadge = document.getElementById('meter-val-badge');
                const meterFill = document.getElementById('meter-fill');
                const meterRefLine = document.getElementById('meter-ref-line');
                
                if (meterVal) {
                    if (chartMode === 'db') {
                        const curDb = rmsToDb(curRms);
                        meterVal.innerText = Math.round(curDb) + 'dB';
                        if (meterValBadge) meterValBadge.innerText = curDb.toFixed(1) + ' dB';
                    } else {
                        meterVal.innerText = curRms > 9999 ? (curRms/1000).toFixed(1) + 'k' : Math.round(curRms);
                        if (meterValBadge) meterValBadge.innerText = (curRms > 9999 ? (curRms/1000).toFixed(1) + 'k' : Math.round(curRms)) + ' RMS';
                    }
                }
                if (meterFill && refRms > 0) {
                    let pct = 0;
                    if (curRms <= 0) {
                        pct = 0;
                    } else if (curRms <= refRms) {
                        const norm = Math.max(0, Math.log10(curRms + 1) / Math.log10(refRms + 1));
                        pct = norm * 75.0;
                    } else {
                        const overRatio = Math.min(1.0, (curRms - refRms) / (refRms * 0.5));
                        pct = 75.0 + overRatio * 25.0;
                    }
                    pct = Math.min(100, Math.max(0, pct));
                    meterFill.style.height = pct.toFixed(1) + '%';
                    
                    if (meterRefLine) meterRefLine.style.bottom = '75%';
                    
                    if (curRms >= refRms) {
                        meterFill.style.background = '#f44336';
                    } else if (curRms >= refRms * 0.7) {
                        meterFill.style.background = '#ff9800';
                    } else if (curRms >= refRms * 0.35) {
                        meterFill.style.background = '#ffeb3b';
                    } else {
                        meterFill.style.background = '#00e676';
                    }
                }
                if (data.freq_curve) {
                    lastFreqData = data.freq_curve;
                    drawFreqChart('dopplerChart', data.freq_curve, data.step);
                    if (data.status === "finished") calculateDopplerSpeed();
                }
                if (data.spectrum) {
                    drawSpectrum('spectrumChart', data.spectrum);
                    if (data.rpm !== undefined && data.rpm > 0) {
                        const specRpm = document.getElementById('spec-rpm-val');
                        if (specRpm) specRpm.innerText = Math.round(data.rpm) + " RPM";
                    }
                }
                
                const remBadge = document.getElementById('remote-status-badge');
                if (remBadge) {
                    if (!data.remote_enabled) {
                        remBadge.style.display = 'none';
                    } else {
                        remBadge.style.display = 'inline-block';
                        if (data.remote_connected) {
                            remBadge.innerText = "🎮 OK";
                            remBadge.style.background = "#1b5e20";
                            remBadge.style.color = "#00e676";
                        } else {
                            remBadge.innerText = "🎮 Nincs";
                            remBadge.style.background = "#333";
                            remBadge.style.color = "#888";
                        }
                    }
                }

                if (data.own_model_confidence !== undefined) {
                    const confBadge = document.getElementById('badge-confidence');
                    const bpfBadge = document.getElementById('badge-bpf');
                    const forBadge = document.getElementById('badge-foreign');
                    if (confBadge) {
                        const pct = Math.round(data.own_model_confidence * 100);
                        confBadge.innerText = `🎯 Conf: ${pct}%`;
                        if (pct >= 80) { confBadge.style.background = "#1b5e20"; confBadge.style.color = "#00e676"; }
                        else if (pct >= 50) { confBadge.style.background = "#e65100"; confBadge.style.color = "#ffb74d"; }
                        else { confBadge.style.background = "#b71c1c"; confBadge.style.color = "#ef9a9a"; }
                    }
                    if (bpfBadge) {
                        bpfBadge.innerText = `⚡ BPF: ${Math.round(data.own_bpf || 0)}Hz`;
                    }
                    if (forBadge) {
                        if (!data.auto_pause_enabled) {
                            forBadge.style.display = 'none';
                        } else {
                            forBadge.style.display = 'inline-block';
                            if (data.foreign_model_detected) {
                                forBadge.innerText = `⚠️ Idegen (${Math.round((data.foreign_model_confidence || 0)*100)}%)`;
                                forBadge.style.background = "#b71c1c";
                                forBadge.style.color = "#fff";
                            } else {
                                forBadge.innerText = `✈️ Tiszta`;
                                forBadge.style.background = "#222";
                                forBadge.style.color = "#888";
                            }
                        }
                    }
                }
                updateRemoteDiagnostic({
                    enabled: data.remote_enabled,
                    connected: data.remote_connected,
                    last_seen_sec: data.remote_last_seen_sec,
                    paired_mac: data.remote_paired_mac,
                    channel: data.remote_channel,
                    last_button: data.remote_last_button,
                    last_button_name: data.remote_last_button_name,
                    last_button_ago_sec: data.remote_last_button_ago_sec
                });
                if (document.getElementById('sys-remote-status-net-admin')) {
                    if (!data.remote_enabled) {
                        document.getElementById('sys-remote-status-net-admin').innerHTML = "<span style='color:#888;'>Disabled</span>";
                    } else if (data.remote_connected) {
                        const macInfo = (data.remote_paired_mac && data.remote_paired_mac !== '-') ? ` (${data.remote_paired_mac}, Ch: ${data.remote_channel || 1})` : '';
                        const btnInfo = (data.remote_last_button && data.remote_last_button !== '-' && data.remote_last_button !== 'NONE') ? ` [${data.remote_last_button_name || data.remote_last_button}]` : '';
                        document.getElementById('sys-remote-status-net-admin').innerHTML = "<span style='color:#00e676;'>Connected" + macInfo + btnInfo + "</span>";
                    } else {
                        const lastSec = (data.remote_last_seen_sec !== undefined && data.remote_last_seen_sec >= 0) ? ` (${data.remote_last_seen_sec}s ago)` : "";
                        const macInfo = (data.remote_paired_mac && data.remote_paired_mac !== '-') ? ` [${data.remote_paired_mac}]` : '';
                        document.getElementById('sys-remote-status-net-admin').innerHTML = `<span style='color:#ff9800;'>Disconnected / Sleeping${lastSec}${macInfo}</span>`;
                    }
                }

                const cloudStatus = data.cloud_status || "idle";
                const cloudMsg = document.getElementById('cloud-status-msg');
                if (cloudMsg) {
                    if (cloudStatus === "pending") {
                        cloudMsg.innerText = "☁️ Saving to cloud...";
                        cloudMsg.style.color = "#ff9800";
                        cloudMsg.style.display = "block";
                    } else if (cloudStatus === "success") {
                        cloudMsg.innerText = "✅ Cloud sync successful";
                        cloudMsg.style.color = "#00e676";
                        cloudMsg.style.display = "block";
                    } else if (cloudStatus === "error") {
                        let errTxt = "❌ Cloud save error!";
                        if (data.cloud_error) {
                            errTxt += " (" + data.cloud_error + ")";
                        } else if (data.cloud_http_code) {
                            errTxt += " (HTTP " + data.cloud_http_code + ")";
                        }
                        cloudMsg.innerText = errTxt;
                        cloudMsg.style.color = "#f44336";
                        cloudMsg.style.display = "block";
                    } else if (cloudStatus === "no_wifi") {
                        cloudMsg.innerText = "📡 No WiFi, cloud save skipped";
                        cloudMsg.style.color = "#888";
                        cloudMsg.style.display = "block";
                    } else {
                        cloudMsg.style.display = "none";
                    }
                }
                return isRunningState;
            } catch (e) { console.error(e); return false; }
            finally { isFetching = false; }
        }

        async function fetchDataLoop() {
            const isRunning = await fetchData();
            clearTimeout(fetchTimer);
            fetchTimer = setTimeout(fetchDataLoop, isRunning ? 300 : 600);
        }

        async function startMeasurement() {
            logDbg("START gomb érintve -> POST /api/start...");
            const btn = document.querySelector('#controls-idle .btn');
            if (btn) btn.disabled = true;
            try {
                const res = await fetch('/api/start', { method: 'POST' });
                logDbg("START válasz kód: " + res.status);
            } catch (e) { logDbg("START hiba: " + e, true); }
            setTimeout(() => { if (btn) btn.disabled = false; }, 1000);
            clearTimeout(fetchTimer);
            fetchTimer = setTimeout(fetchDataLoop, 50);
        }
        async function stopMeasurement() {
            logDbg("STOP gomb érintve -> POST /api/stop...");
            const btn = document.getElementById('stop-btn');
            if (btn) { btn.innerText = "LEÁLLÍTÁS..."; btn.disabled = true; }
            try {
                const res = await fetch('/api/stop', { method: 'POST' });
                logDbg("STOP válasz kód: " + res.status);
            } catch (e) { logDbg("STOP hiba: " + e, true); }
            setTimeout(() => { if (btn) { btn.innerText = "STOP"; btn.disabled = false; } }, 1000);
            clearTimeout(fetchTimer);
            fetchTimer = setTimeout(fetchDataLoop, 50);
        }
        async function ackMeasurement() {
            logDbg("BACK gomb érintve -> POST /api/ack...");
            const btn = document.querySelector('#controls-finished .btn');
            if (btn) btn.disabled = true;
            try {
                drawChart('rmsChart', [], [], 1, [], []);
                const res = await fetch('/api/ack', { method: 'POST' });
                logDbg("BACK válasz kód: " + res.status);
            } catch (e) { logDbg("BACK hiba: " + e, true); }
            setTimeout(() => { if (btn) btn.disabled = false; }, 500);
            clearTimeout(fetchTimer);
            fetchTimer = setTimeout(fetchDataLoop, 50);
        }
        async function pauseMeasurement() {
            logDbg("PAUSE gomb érintve -> POST /api/pause...");
            const btn = document.getElementById('pause-btn');
            if (btn) btn.disabled = true;
            try {
                const res = await fetch('/api/pause', { method: 'POST' });
                logDbg("PAUSE válasz kód: " + res.status);
            } catch (e) { logDbg("PAUSE hiba: " + e, true); }
            setTimeout(() => { if (btn) btn.disabled = false; }, 500);
            clearTimeout(fetchTimer);
            fetchTimer = setTimeout(fetchDataLoop, 50);
        }
        
        async function retryWifi() {
            const btn = document.getElementById('retry-wifi-btn');
            if(btn) { btn.disabled = true; btn.innerText = "Connecting..."; }
            try {
                const res = await fetch('/api/retry_wifi', { method: 'POST' });
                const txt = await res.text();
                alert('WiFi connection attempt started (max 3 tries).');
                fetchStats();
            } catch (e) { alert('Error: ' + e); }
            setTimeout(() => {
                if(btn) btn.disabled = false;
                fetchStats();
            }, 3000);
        }

        async function testCloudConnection() {
            const btn = document.getElementById('test-cloud-btn');
            if (btn) { btn.disabled = true; btn.innerText = "Testing..."; }
            try {
                const res = await fetch('/api/test_cloud', { method: 'POST' });
                const d = await res.json();
                if (d.success) {
                    alert('✅ Cloud connection successful!\nTarget: ' + d.url + '\nTarget IP: ' + d.resolved_ip + '\nHTTP Code: ' + d.http_code);
                } else {
                    alert('❌ Cloud connection failed!\nTarget: ' + (d.url || '-') + '\nTarget IP: ' + (d.resolved_ip || '-') + '\nHTTP Code: ' + (d.http_code !== undefined ? d.http_code : '-') + '\nError: ' + (d.response || d.error || 'Unknown error'));
                }
                fetchStats();
            } catch(e) {
                alert('Test request error: ' + e);
            }
            if (btn) { btn.disabled = false; btn.innerText = "Test Cloud Connection"; }
        }

        function updateRemoteDiagnostic(rem) {
            if (!rem) return;
            const diagBox = document.getElementById('remote-diag-info');
            const bStart = document.getElementById('rc-btn-start');
            const bPause = document.getElementById('rc-btn-pause');
            const bStop = document.getElementById('rc-btn-stop');
            
            if (diagBox) {
                let statusHtml = "";
                if (!rem.enabled) {
                    statusHtml = `<b>Status:</b> <span style="color:#888; font-weight:bold;">❌ Disabled</span><br>`;
                } else if (rem.connected) {
                    const lastSeen = (rem.last_seen_sec !== undefined && rem.last_seen_sec >= 0) ? `${rem.last_seen_sec} s ago` : 'now';
                    const macInfo = (rem.paired_mac && rem.paired_mac !== '-') ? rem.paired_mac : 'Unknown';
                    statusHtml = `<b>Status:</b> <span style="color:#00e676; font-weight:bold;">🟢 Connected / Active (Online)</span><br>`;
                    statusHtml += `<b>Heartbeat:</b> <span style="color:#eee;">${lastSeen}</span> (Ch: ${rem.channel || 1})<br>`;
                    if (macInfo !== '-') {
                        statusHtml += `<b>Remote MAC:</b> <span style="color:#80d8ff; font-family:monospace; font-size:0.9em;">${macInfo}</span><br>`;
                    }
                } else {
                    const lastSeen = (rem.last_seen_sec !== undefined && rem.last_seen_sec >= 0) ? `${rem.last_seen_sec} s ago` : 'never';
                    const macInfo = (rem.paired_mac && rem.paired_mac !== '-') ? rem.paired_mac : '-';
                    statusHtml = `<b>Status:</b> <span style="color:#ff9800; font-weight:bold;">🟠 Disconnected / Sleeping (Offline)</span><br>`;
                    statusHtml += `<b>Last seen:</b> <span style="color:#aaa;">${lastSeen}</span><br>`;
                    if (macInfo !== '-') {
                        statusHtml += `<b>Last MAC:</b> <span style="color:#aaa; font-family:monospace; font-size:0.9em;">${macInfo}</span><br>`;
                    }
                }
                
                let btnText = "<span style='color:#777;'>None</span>";
                if (rem.last_button && rem.last_button !== '-' && rem.last_button !== 'NONE') {
                    const ago = (rem.last_button_ago_sec !== undefined && rem.last_button_ago_sec >= 0) ? ` (${rem.last_button_ago_sec} s ago)` : '';
                    const btnName = rem.last_button_name || rem.last_button;
                    let btnColor = "#00e676";
                    if (rem.last_button === 'P') btnColor = "#ff9800";
                    if (rem.last_button === 'E') btnColor = "#f44336";
                    if (rem.last_button === 'O') btnColor = "#ab47bc";
                    btnText = `<span style="color:${btnColor}; font-weight:bold;">${btnName}</span>${ago}`;
                }
                statusHtml += `<b>Last Pressed Button:</b> ${btnText}`;
                diagBox.innerHTML = statusHtml;
            }
            
            const defaultStyle = "flex:1; text-align:center; padding:8px 4px; border-radius:6px; background:#222; border:1px solid #444; color:#666; font-weight:bold; font-size:0.85em; transition:all 0.2s ease;";
            if (bStart) bStart.style.cssText = defaultStyle;
            if (bPause) bPause.style.cssText = defaultStyle;
            if (bStop) bStop.style.cssText = defaultStyle;
            
            const lastBtn = rem.last_button;
            const isRecent = (rem.last_button_ago_sec !== undefined && rem.last_button_ago_sec >= 0 && rem.last_button_ago_sec <= 3);
            
            if (lastBtn === 'S' && bStart) {
                if (isRecent) {
                    bStart.style.cssText = defaultStyle + "background:#00e676; border:1px solid #00e676; color:#000; box-shadow:0 0 12px #00e676; transform:scale(1.03);";
                } else {
                    bStart.style.cssText = defaultStyle + "background:#1b5e20; border:1px solid #00e676; color:#00e676;";
                }
            } else if (lastBtn === 'P' && bPause) {
                if (isRecent) {
                    bPause.style.cssText = defaultStyle + "background:#ff9800; border:1px solid #ff9800; color:#000; box-shadow:0 0 12px #ff9800; transform:scale(1.03);";
                } else {
                    bPause.style.cssText = defaultStyle + "background:#e65100; border:1px solid #ff9800; color:#ff9800;";
                }
            } else if (lastBtn === 'E' && bStop) {
                if (isRecent) {
                    bStop.style.cssText = defaultStyle + "background:#f44336; border:1px solid #f44336; color:#fff; box-shadow:0 0 12px #f44336; transform:scale(1.03);";
                } else {
                    bStop.style.cssText = defaultStyle + "background:#b71c1c; border:1px solid #f44336; color:#f44336;";
                }
            }
        }

        async function fetchStats() {
            try {
                const response = await fetch('/api/stats');
                const data = await response.json();
                if (data.remote) updateRemoteDiagnostic(data.remote);
                if(document.getElementById('sta-info')) {
                    const sta = data.sta;
                    let staText = "";
                    if (sta.connected) {
                        staText = `SSID: <b>${sta.ssid}</b><br>IP: ${sta.ip}<br>Signal: ${sta.rssi} dBm`;
                    } else if (sta.connecting) {
                        staText = `Connecting to: <b>${sta.connecting_to}</b> (${(sta.retry_count || 0) + 1}/${sta.max_retries || 3})...`;
                    } else if (sta.gave_up) {
                        staText = `<span style="color:#ff9800;">WiFi connection failed (${sta.max_retries}/${sta.max_retries} attempts).</span><br><span style="color:#aaa; font-size:0.85em;">Background scanning stopped for maximum performance. Click Retry to reconnect.</span>`;
                    } else {
                        staText = "Not connected to external network.";
                    }
                    document.getElementById('sta-info').innerHTML = staText;
                    
                    if(document.getElementById('retry-wifi-btn')) {
                        document.getElementById('retry-wifi-btn').style.display = sta.connected ? "none" : "block";
                        document.getElementById('retry-wifi-btn').innerText = sta.connecting ? "Connecting..." : "Retry connection";
                        document.getElementById('retry-wifi-btn').disabled = sta.connecting;
                    }
                }
                if(document.getElementById('cloud-diag-info') && data.cloud_diag) {
                    const c = data.cloud_diag;
                    let stHtml = "";
                    let stColor = "#aaa";
                    if (c.status === "success") { stColor = "#00e676"; stHtml = "✅ Upload Successful"; }
                    else if (c.status === "error") { stColor = "#f44336"; stHtml = "❌ Upload Error"; }
                    else if (c.status === "no_wifi") { stColor = "#ff9800"; stHtml = "📡 No WiFi (STA disconnected)"; }
                    else if (c.status === "pending") { stColor = "#ff9800"; stHtml = "⏳ Saving in progress..."; }
                    else { stHtml = "No upload attempt yet"; }

                    let html = `<b>Status:</b> <span style="color:${stColor}; font-weight:bold;">${stHtml}</span><br>`;
                    html += `<b>Target URL:</b> <span style="word-break:break-all; font-size:0.85em; color:#80d8ff;">${c.target_url || "-"}</span><br>`;
                    html += `<b>Target Server IP:</b> <span style="color:#ffd54f;">${c.resolved_ip || "N/A"}</span><br>`;
                    html += `<b>HTTP Status Code:</b> <span style="font-weight:bold;">${c.http_code || 0}</span><br>`;
                    if (c.error && c.error.length > 0) {
                        html += `<b>Error Details:</b> <span style="color:#f44336; word-break:break-all;">${c.error}</span><br>`;
                    }
                    if (c.response && c.response.length > 0) {
                        html += `<b>Server Response:</b> <div style="background:#111; padding:5px; border-radius:4px; margin-top:3px; word-break:break-all; font-family:monospace; font-size:0.85em; color:#bbb;">${c.response}</div>`;
                    }
                    if (c.ago > 0) {
                        html += `<div style="font-size:0.8em; color:#777; margin-top:5px;">Last attempt: ${c.ago}s ago (Size: ${c.payload_size} bytes, WiFi: ${c.wifi_ssid})</div>`;
                    }
                    document.getElementById('cloud-diag-info').innerHTML = html;
                }
                if(document.getElementById('ap-info')) {
                    const ap = data.ap;
                    document.getElementById('ap-info').innerHTML = `SSID: ${ap.ssid}<br>IP: ${ap.ip}<br>Clients: ${ap.clients}`;
                    let clientsHtml = "<b>Connected MAC addresses:</b><br>";
                    if(data.stations && data.stations.length > 0) {
                        data.stations.forEach(mac => clientsHtml += mac + "<br>");
                    } else { clientsHtml += "No active clients."; }
                    document.getElementById('ap-clients').innerHTML = clientsHtml;
                }
                if(document.getElementById('visitor-log')) {
                    let logHtml = "<table style='width:100%; border-collapse: collapse; margin-top:5px;'>";
                    logHtml += "<tr style='border-bottom: 1px solid #333; color:#888;'><th align='left'>IP</th><th align='left'>Role</th><th align='right'>When</th></tr>";
                    data.visitors.forEach(v => {
                        logHtml += `<tr style='border-bottom: 1px solid #222;'>
                            <td style='padding:4px 0;'>${v.ip}</td>
                            <td style='color:${v.role==="Admin"?"#00e676":"#2196F3"}'>${v.role}</td>
                            <td align='right'>${v.ago} s ago</td>
                        </tr>`;
                    });
                    logHtml += "</table>";
                    document.getElementById('visitor-log').innerHTML = logHtml;
                }
                if(data.heap) {
                    if(document.getElementById('sys-heap-net-admin')) document.getElementById('sys-heap-net-admin').innerText = Math.round(data.heap / 1024);
                    if(document.getElementById('sys-psram-total-net-admin')) document.getElementById('sys-psram-total-net-admin').innerText = Math.round(data.psram_total / 1024);
                    if(document.getElementById('sys-psram-free-net-admin')) document.getElementById('sys-psram-free-net-admin').innerText = Math.round(data.psram_free / 1024);
                    if(document.getElementById('sys-cpu-net-admin')) document.getElementById('sys-cpu-net-admin').innerText = data.cpu_load;
                }
            } catch (e) { console.error(e); }
        }

        async function fetchConfig() {
            try {
                const response = await fetch('/api/config');
                const c = await response.json();
                configData = c;
            } catch (e) { console.error(e); }
        }
        function toggleKiosk() {
            if (!document.fullscreenElement && !document.webkitFullscreenElement) {
                if (document.documentElement.requestFullscreen) {
                    document.documentElement.requestFullscreen().catch(() => {});
                } else if (document.documentElement.webkitRequestFullscreen) {
                    document.documentElement.webkitRequestFullscreen();
                }
            } else {
                if (document.exitFullscreen) {
                    document.exitFullscreen().catch(() => {});
                } else if (document.webkitExitFullscreen) {
                    document.webkitExitFullscreen();
                }
            }
        }
        window.addEventListener('resize', () => { if (typeof redrawCharts === 'function') redrawCharts(); });
        window.onload = () => { fetchConfig(); fetchPilot(); fetchDataLoop(); fetchStats(); setInterval(fetchStats, 5000); };
    </script>
    <div id="debug-log-bar" style="position:fixed; bottom:0; left:0; right:0; background:rgba(0,0,0,0.92); border-top:1px solid #444; color:#00e676; font-family:monospace; font-size:9px; padding:1px 6px; z-index:99999; max-height:28px; overflow-y:auto; box-sizing:border-box;">
        <div style="display:flex; justify-content:space-between; align-items:center;">
            <span style="color:#ff9800; font-weight:bold; font-size:9px;">📱 DBG:</span>
            <span style="color:#888; cursor:pointer; font-size:9px;" onclick="document.getElementById('debug-log-content').innerHTML=''">[Törlés]</span>
        </div>
        <div id="debug-log-content">Szkript betöltve...</div>
    </div>
</body>
</html>
)rawliteral";

void initFS() {
  if (!LittleFS.begin(true)) {
    Serial.println("LittleFS hiba inditaskor!");
    return;
  }
  Serial.println("LittleFS sikeresen felcsatolva.");
}

void saveMeasurementToLocal(String json) {
  json.replace("\r", "");
  json.replace("\n", "");

  File file = LittleFS.open("/last_measurement.json", FILE_WRITE);
  if (file) {
    file.print(json);
    file.close();
    Serial.println("Adatok elmentve a helyi tarolora (/last_measurement.json).");
  } else {
    Serial.println("Hiba a /last_measurement.json megnyitasakor!");
  }

  // Osszesitett meresi naplohoz adas (egy sor = egy JSON mérés)
  File logFile = LittleFS.open("/measurements.log", FILE_APPEND);
  if (logFile) {
    logFile.println(json);
    logFile.close();
    Serial.println("Meres sikeresen hozzafuzve a helyi naplohoz (/measurements.log).");
  } else {
    Serial.println("Hiba a /measurements.log megnyitasakor!");
  }
}

String getMeasurementLogLine(int targetIdx) {
  if (!LittleFS.exists("/measurements.log")) return "";
  File file = LittleFS.open("/measurements.log", FILE_READ);
  if (!file) return "";

  int currentIdx = 0;
  size_t lineStart = 0;
  size_t targetStart = 0;
  size_t targetLen = 0;
  bool found = false;
  size_t lastValidStart = 0;
  size_t lastValidLen = 0;

  const size_t CHUNK_SIZE = 512;
  uint8_t buf[CHUNK_SIZE];
  size_t curPos = 0;
  bool lineHasJson = false;

  while (file.available()) {
    size_t bytesRead = file.read(buf, CHUNK_SIZE);
    for (size_t i = 0; i < bytesRead; i++) {
      char c = (char)buf[i];
      if (c == '{' && !lineHasJson) {
        lineHasJson = true;
      }
      if (c == '\n') {
        size_t lineEnd = curPos + i;
        size_t lineLen = lineEnd - lineStart;
        if (lineLen > 10 && lineHasJson) {
          lastValidStart = lineStart;
          lastValidLen = lineLen;
          if (targetIdx >= 0 && currentIdx == targetIdx) {
            targetStart = lineStart;
            targetLen = lineLen;
            found = true;
            break;
          }
          currentIdx++;
        }
        lineStart = curPos + i + 1;
        lineHasJson = false;
      }
    }
    curPos += bytesRead;
    if (found) break;
  }

  if (!found && curPos > lineStart && lineHasJson) {
    size_t lineLen = curPos - lineStart;
    if (lineLen > 10) {
      lastValidStart = lineStart;
      lastValidLen = lineLen;
      if (targetIdx >= 0 && currentIdx == targetIdx) {
        targetStart = lineStart;
        targetLen = lineLen;
        found = true;
      }
    }
  }

  size_t readStart = 0;
  size_t readLen = 0;

  if (targetIdx >= 0 && found) {
    readStart = targetStart;
    readLen = targetLen;
  } else if (targetIdx < 0 && lastValidLen > 0) {
    readStart = lastValidStart;
    readLen = lastValidLen;
  } else {
    file.close();
    return "";
  }

  file.seek(readStart);
  char* outBuf = nullptr;
  if (psramFound()) {
    outBuf = (char*)ps_malloc(readLen + 1);
  }
  if (!outBuf) {
    outBuf = (char*)malloc(readLen + 1);
  }

  if (!outBuf) {
    file.close();
    return "";
  }

  file.read((uint8_t*)outBuf, readLen);
  outBuf[readLen] = '\0';
  file.close();

  while (readLen > 0 && (outBuf[readLen - 1] == '\r' || outBuf[readLen - 1] == '\n' || outBuf[readLen - 1] == ' ' || outBuf[readLen - 1] == '\t')) {
    outBuf[--readLen] = '\0';
  }

  String result(outBuf);
  free(outBuf);
  return result;
}

void setupWebserver() {
  // --- Captive Portal Segédletek ---
  server.on("/hotspot-detect.html", HTTP_GET, [](AsyncWebServerRequest *request){
    request->send(200, "text/html", "<HTML><HEAD><TITLE>Success</TITLE></HEAD><BODY>Success</BODY></HTML>");
  });
  server.on("/library/test/success.html", HTTP_GET, [](AsyncWebServerRequest *request){
    request->send(200, "text/html", "<HTML><HEAD><TITLE>Success</TITLE></HEAD><BODY>Success</BODY></HTML>");
  });
  server.on("/success.html", HTTP_GET, [](AsyncWebServerRequest *request){
    request->send(200, "text/html", "<HTML><HEAD><TITLE>Success</TITLE></HEAD><BODY>Success</BODY></HTML>");
  });
  server.on("/generate_204", HTTP_GET, [](AsyncWebServerRequest *request){
    request->send(204);
  });
  server.on("/check_network_status", HTTP_GET, [](AsyncWebServerRequest *request){
    request->send(200);
  });
  server.on("/connecttest.txt", HTTP_GET, [](AsyncWebServerRequest *request){
    request->send(200, "text/plain", "Microsoft NCSI");
  });
  server.on("/ncsi.txt", HTTP_GET, [](AsyncWebServerRequest *request){
    request->send(200, "text/plain", "Microsoft NCSI");
  });

  server.on("/", HTTP_GET, [](AsyncWebServerRequest *request){
    // Ellenőrizzük a szabad slotokat (WiFi kliensek száma)
    int clients = WiFi.softAPgetStationNum();
    if (clients >= 8) {
        request->send(200, "text/html", "<html><head><meta charset='UTF-8'></head><body style='background:#121212;color:white;text-align:center;padding:50px;'><h1>No free slots!</h1><p>Unfortunately, too many people are connected at once (max 8).<br>Please try again later!</p></body></html>");
        return;
    }
    
    logVisit(request->client()->remoteIP().toString(), "User");
    AsyncWebServerResponse *response = request->beginResponse_P(200, "text/html", INDEX_HTML);
    request->send(response);
  });

  server.on("/admin", HTTP_GET, [](AsyncWebServerRequest *request){
    // Form alapú vagy paraméteres belépés (200 OK), hogy ne triggerelje a CNA-t
    if (request->hasParam("p") && request->getParam("p")->value() == ADMIN_PASS) {
        logVisit(request->client()->remoteIP().toString(), "Admin");
        AsyncWebServerResponse *response = request->beginResponse_P(200, "text/html", ADMIN_HTML);
        request->send(response);
    } else {
        String errorMsg = "";
        if (request->hasParam("p")) {
            errorMsg = "<p style='color:#ff5252; font-size:0.9em; margin-bottom:10px;'>Incorrect password! Try again.</p>";
        }
        String html = "<!DOCTYPE html><html><head><meta charset='UTF-8'><meta name='viewport' content='width=device-width, initial-scale=1.0'>";
        html += "<style>body{font-family:sans-serif;background:#121212;color:#e0e0e0;display:flex;justify-content:center;align-items:center;height:100vh;margin:0;}";
        html += ".card{background:#1e1e1e;padding:30px;border-radius:10px;text-align:center;box-shadow:0 4px 6px rgba(0,0,0,0.3);width:80%;max-width:300px;}";
        html += "input{padding:12px;margin:10px 0;width:100%;box-sizing:border-box;background:#2c2c2c;border:1px solid #444;border-radius:5px;color:white;font-size:16px;}";
        html += "button{background:#00e676;color:black;border:none;padding:12px;border-radius:5px;cursor:pointer;width:100%;font-weight:bold;font-size:16px; margin-top:10px;}</style></head>";
        html += "<body><div class='card'><h2>Admin Login</h2>" + errorMsg + "<form action='/admin' method='GET'>";
        html += "<input type='password' name='p' placeholder='Password' autofocus>";
        html += "<button type='submit'>Login</button></form>";
        html += "<p style='font-size:0.8em;color:#666;margin-top:20px;'><a href='/' style='color:#666;text-decoration:none;'>Back to measurement</a></p></div></body></html>";
        request->send(200, "text/html", html);
    }
  });

  server.onNotFound([](AsyncWebServerRequest *request){
    String host = request->host();
    String url = request->url();
    
    // Apple CNA gyakran keresi ezeket, ha nem találtuk meg fent, adjunk rá sikert
    if (url.indexOf("generate_204") > -1 || url.indexOf("success.txt") > -1 || url.indexOf("hotspot-detect.html") > -1) {
       request->send(200, "text/html", "<HTML><HEAD><TITLE>Success</TITLE></HEAD><BODY>Success</BODY></HTML>");
       return;
    }

    // Ha nem API hívás, és nem találtuk meg, irányítsunk a főoldalra (Captive Portal segédlet)
    if (!url.startsWith("/api/")) {
      Serial.printf("Redirect to root: %s%s\n", host.c_str(), url.c_str());
      request->redirect("http://192.168.4.1/");
    } else {
      request->send(404, "application/json", "{\"error\":\"Not found\"}");
    }
  });

  server.on("/api/retry_wifi", HTTP_POST, [](AsyncWebServerRequest *request){
    if (wifiConnecting) {
        request->send(400, "text/plain", "WiFi connection already in progress.");
    } else {
        connectWiFi(true);
        request->send(200, "text/plain", "WiFi connection started.");
    }
  });

  server.on("/api/test_cloud", HTTP_POST, [](AsyncWebServerRequest *request){
    if (WiFi.status() != WL_CONNECTED) {
      request->send(200, "application/json", "{\"success\":false,\"error\":\"WiFi STA is not connected to internet/hotspot.\",\"resolved_ip\":\"0.0.0.0\",\"http_code\":0,\"url\":\"" + SUPABASE_URL + "\"}");
      return;
    }
    String host = "";
    String resolvedIpStr = resolveHostFromUrl(SUPABASE_URL, host);
    
    HTTPClient http;
    WiFiClientSecure client;
    client.setInsecure();
    String testUrl = SUPABASE_URL;
    testUrl.replace("/measurements", "/measurements?select=id&limit=1");
    http.begin(client, testUrl);
    http.setTimeout(10000);
    http.addHeader("apikey", SUPABASE_KEY);
    http.addHeader("Authorization", "Bearer " + SUPABASE_KEY);
    int httpCode = http.GET();
    String resp = (httpCode > 0) ? http.getString() : http.errorToString(httpCode);
    http.end();

    DynamicJsonDocument doc(2048);
    doc["success"] = (httpCode >= 200 && httpCode <= 299);
    doc["http_code"] = httpCode;
    doc["url"] = SUPABASE_URL;
    doc["host"] = host;
    doc["resolved_ip"] = resolvedIpStr;
    doc["wifi_ssid"] = WiFi.SSID();
    doc["local_ip"] = WiFi.localIP().toString();
    doc["response"] = resp;
    String out;
    serializeJson(doc, out);
    request->send(200, "application/json", out);
  });

  server.on("/api/stats", HTTP_GET, [](AsyncWebServerRequest *request){
    DynamicJsonDocument* docPtr = new DynamicJsonDocument(4096);
    DynamicJsonDocument& doc = *docPtr;
    doc["uptime"] = millis() / 1000;
    doc["heap"] = ESP.getFreeHeap();
    doc["psram_total"] = ESP.getPsramSize();
    doc["psram_free"] = ESP.getFreePsram();
    doc["cpu_load"] = cpuLoad;
    
    JsonObject sta = doc.createNestedObject("sta");
    sta["connected"] = (WiFi.status() == WL_CONNECTED);
    sta["ssid"] = (WiFi.status() == WL_CONNECTED) ? WiFi.SSID() : "Nincs";
    sta["ip"] = WiFi.localIP().toString();
    sta["rssi"] = WiFi.RSSI();
    sta["connecting"] = wifiConnecting;
    sta["connecting_to"] = wifiConnectingSSID;
    sta["gave_up"] = wifiGaveUp;
    sta["retry_count"] = wifiRetryCount;
    sta["max_retries"] = MAX_WIFI_RETRIES;
    
    JsonObject ap = doc.createNestedObject("ap");
    ap["ssid"] = AP_SSID;
    ap["ip"] = WiFi.softAPIP().toString();
    ap["clients"] = WiFi.softAPgetStationNum();

    JsonObject cloud = doc.createNestedObject("cloud_diag");
    cloud["status"] = cloudUploadStatus;
    cloud["target_url"] = SUPABASE_URL;
    cloud["resolved_ip"] = cloudResolvedIp;
    cloud["http_code"] = cloudLastHttpCode;
    cloud["error"] = cloudUploadError;
    cloud["response"] = cloudResponseBody;
    cloud["wifi_ssid"] = cloudLastWifiSsid;
    cloud["local_ip"] = cloudLastLocalIp;
    cloud["payload_size"] = cloudLastPayloadSize;
    cloud["ago"] = (cloudLastAttemptMs > 0) ? ((millis() - cloudLastAttemptMs) / 1000) : 0;
    
    bool isRemoteConn = espNowEnabled && (lastRemoteSeenMs > 0) && (millis() - lastRemoteSeenMs < REMOTE_TIMEOUT_MS);
    JsonObject remoteObj = doc.createNestedObject("remote");
    remoteObj["enabled"] = espNowEnabled;
    remoteObj["connected"] = isRemoteConn;
    remoteObj["last_seen_sec"] = (lastRemoteSeenMs > 0) ? ((millis() - lastRemoteSeenMs) / 1000) : -1;
    // Nincs párosítás: ez az utolsó látott távirányító MAC-je, csak
    // tájékoztatásul. A JSON kulcsok neve a webes felület miatt marad.
    char pairedMacStr[18] = "-";
    if (hasSeenRemote) {
      snprintf(pairedMacStr, sizeof(pairedMacStr), "%02X:%02X:%02X:%02X:%02X:%02X",
               lastRemoteMac[0], lastRemoteMac[1], lastRemoteMac[2],
               lastRemoteMac[3], lastRemoteMac[4], lastRemoteMac[5]);
    }
    uint8_t curEspNowCh = 0;
    wifi_second_chan_t secChDiag;
    esp_wifi_get_channel(&curEspNowCh, &secChDiag);
    remoteObj["paired_mac"] = pairedMacStr;
    remoteObj["has_paired"] = hasSeenRemote;
    remoteObj["channel"] = curEspNowCh;
    char btnCode[2] = { lastRemoteBtn ? lastRemoteBtn : '-', 0 };
    remoteObj["last_button"] = btnCode;
    remoteObj["last_button_name"] = (lastRemoteBtn == 'S') ? "START" :
                                    (lastRemoteBtn == 'P') ? "PAUSE" :
                                    (lastRemoteBtn == 'E') ? "STOP" :
                                    (lastRemoteBtn == 'O') ? "OFF / SLEEP" : "-";
    remoteObj["last_button_ago_sec"] = (lastRemoteBtnMs > 0) ? ((millis() - lastRemoteBtnMs) / 1000) : -1;

    JsonArray stations = doc.createNestedArray("stations");
    wifi_sta_list_t stationList;
    esp_wifi_ap_get_sta_list(&stationList);
    for (int i = 0; i < stationList.num; i++) {
        char macStr[18];
        snprintf(macStr, sizeof(macStr), "%02x:%02x:%02x:%02x:%02x:%02x", 
                 stationList.sta[i].mac[0], stationList.sta[i].mac[1], stationList.sta[i].mac[2],
                 stationList.sta[i].mac[3], stationList.sta[i].mac[4], stationList.sta[i].mac[5]);
        stations.add(macStr);
    }
    
    JsonArray logs = doc.createNestedArray("visitors");
    for (int i = (int)visitors.size() - 1; i >= 0; i--) {
        JsonObject v = logs.createNestedObject();
        v["ip"] = visitors[i].ip;
        v["role"] = visitors[i].role;
        v["ago"] = (millis() - visitors[i].lastSeen) / 1000;
    }
    
    String out;
    serializeJson(doc, out);
    request->send(200, "application/json", out);
    delete docPtr;
  });

  server.on("/api/pilot", HTTP_GET, [](AsyncWebServerRequest *request){
    StaticJsonDocument<256> doc;
    doc["pilot_number"] = currentPilotNumber;
    doc["pilot_name"] = currentPilotName;
    doc["flight_round"] = currentFlightRound;
    doc["auto_increment"] = autoIncrementPilot;
    String out;
    serializeJson(doc, out);
    request->send(200, "application/json", out);
  });

  server.on("/api/pilot", HTTP_POST, [](AsyncWebServerRequest *request){
    if (request->hasParam("pilot_number", true)) {
      currentPilotNumber = request->getParam("pilot_number", true)->value().toInt();
      if (currentPilotNumber < 1) currentPilotNumber = 1;
    }
    if (request->hasParam("pilot_name", true)) {
      currentPilotName = request->getParam("pilot_name", true)->value();
    }
    if (request->hasParam("flight_round", true)) {
      currentFlightRound = request->getParam("flight_round", true)->value();
    }
    if (request->hasParam("auto_increment", true)) {
      String ai = request->getParam("auto_increment", true)->value();
      autoIncrementPilot = (ai == "1" || ai == "true" || ai == "on");
      prefs.putBool("autoIncPlt", autoIncrementPilot);
    }
    prefs.putUInt("pltNum", currentPilotNumber);
    prefs.putString("pltName", currentPilotName);
    prefs.putString("pltRnd", currentFlightRound);
    configNeedsPush = true;
    
    StaticJsonDocument<256> doc;
    doc["success"] = true;
    doc["pilot_number"] = currentPilotNumber;
    doc["pilot_name"] = currentPilotName;
    doc["flight_round"] = currentFlightRound;
    doc["auto_increment"] = autoIncrementPilot;
    String out;
    serializeJson(doc, out);
    request->send(200, "application/json", out);
  });

  server.on("/api/history", HTTP_GET, [](AsyncWebServerRequest *request){
    if (!LittleFS.exists("/measurements.log")) {
      if (LittleFS.exists("/last_measurement.json")) {
        File lastFile = LittleFS.open("/last_measurement.json", FILE_READ);
        if (lastFile) {
          String lastJson = lastFile.readString();
          lastFile.close();
          lastJson.trim();
          if (lastJson.length() > 10) {
            DynamicJsonDocument lastDoc(1024);
            StaticJsonDocument<256> filter;
            filter["pilot_number"] = true;
            filter["pilot_name"] = true;
            filter["flight_round"] = true;
            filter["final_remaining"] = true;
            filter["max_rms"] = true;
            filter["avg_rms"] = true;
            filter["max_db_spl"] = true;
            filter["avg_db_spl"] = true;
            filter["max_rpm"] = true;
            filter["duration_ms"] = true;
            filter["created_at"] = true;
            if (!deserializeJson(lastDoc, lastJson, DeserializationOption::Filter(filter))) {
              DynamicJsonDocument singleDoc(1024);
              JsonArray arr = singleDoc.to<JsonArray>();
              JsonObject item = arr.createNestedObject();
              item["idx"] = 0;
              item["pilot_number"] = lastDoc["pilot_number"] | 1;
              item["pilot_name"] = lastDoc["pilot_name"] | "Pilot";
              item["flight_round"] = lastDoc["flight_round"] | "Round 1";
              item["score"] = lastDoc["final_remaining"] | 0.0;
              item["max_rms"] = lastDoc["max_rms"] | 0;
              item["avg_rms"] = lastDoc["avg_rms"] | 0;
              float maxR = lastDoc["max_rms"] | 0;
              float avgR = lastDoc["avg_rms"] | 0;
              item["max_db"] = lastDoc.containsKey("max_db_spl") ? lastDoc["max_db_spl"].as<float>() : rmsToDbSpl(maxR);
              item["avg_db"] = lastDoc.containsKey("avg_db_spl") ? lastDoc["avg_db_spl"].as<float>() : rmsToDbSpl(avgR);
              item["max_rpm"] = lastDoc["max_rpm"] | 0;
              item["duration_ms"] = lastDoc["duration_ms"] | 0;
              item["created_at"] = lastDoc["created_at"] | "";
              String out;
              serializeJson(singleDoc, out);
              request->send(200, "application/json", out);
              return;
            }
          }
        }
      }
      request->send(200, "application/json", "[]");
      return;
    }

    DynamicJsonDocument* docPtr = new DynamicJsonDocument(32 * 1024);
    DynamicJsonDocument& doc = *docPtr;
    JsonArray arr = doc.to<JsonArray>();

    StaticJsonDocument<256> filter;
    filter["pilot_number"] = true;
    filter["pilot_name"] = true;
    filter["flight_round"] = true;
    filter["final_remaining"] = true;
    filter["max_rms"] = true;
    filter["avg_rms"] = true;
    filter["max_db_spl"] = true;
    filter["avg_db_spl"] = true;
    filter["max_rpm"] = true;
    filter["duration_ms"] = true;
    filter["created_at"] = true;

    File file = LittleFS.open("/measurements.log", FILE_READ);
    if (file) {
      int idx = 0;
      while (file.available()) {
        String line = file.readStringUntil('\n');
        line.trim();
        if (line.length() < 10 || !line.startsWith("{")) continue;

        DynamicJsonDocument lineDoc(2048);
        DeserializationError err = deserializeJson(lineDoc, line, DeserializationOption::Filter(filter));
        if (!err) {
          JsonObject item = arr.createNestedObject();
          item["idx"] = idx;
          item["pilot_number"] = lineDoc["pilot_number"] | (idx + 1);
          item["pilot_name"] = lineDoc["pilot_name"] | "Pilot";
          item["flight_round"] = lineDoc["flight_round"] | "Round 1";
          item["score"] = lineDoc["final_remaining"] | 0.0;
          item["max_rms"] = lineDoc["max_rms"] | 0;
          item["avg_rms"] = lineDoc["avg_rms"] | 0;
          float maxR = lineDoc["max_rms"] | 0;
          float avgR = lineDoc["avg_rms"] | 0;
          item["max_db"] = lineDoc.containsKey("max_db_spl") ? lineDoc["max_db_spl"].as<float>() : rmsToDbSpl(maxR);
          item["avg_db"] = lineDoc.containsKey("avg_db_spl") ? lineDoc["avg_db_spl"].as<float>() : rmsToDbSpl(avgR);
          item["max_rpm"] = lineDoc["max_rpm"] | 0;
          item["duration_ms"] = lineDoc["duration_ms"] | 0;
          item["created_at"] = lineDoc["created_at"] | "";
          idx++;
        }
      }
      file.close();
    }

    String out;
    serializeJson(doc, out);
    request->send(200, "application/json", out);
    delete docPtr;
  });

  server.on("/api/history/detail", HTTP_GET, [](AsyncWebServerRequest *request){
    int targetIdx = -1;
    if (request->hasParam("idx")) {
      targetIdx = request->getParam("idx")->value().toInt();
    }

    String jsonLine = getMeasurementLogLine(targetIdx);
    if (jsonLine.length() > 10) {
      request->send(200, "application/json", jsonLine);
      return;
    }

    // Fallback: ha nincs measurements.log vagy a cél index nem található benne, de létezik last_measurement.json (csak ha nem specifikált vagy 0-s index)
    if (targetIdx <= 0 && LittleFS.exists("/last_measurement.json")) {
      File lastFile = LittleFS.open("/last_measurement.json", FILE_READ);
      if (lastFile) {
        String lastJson = lastFile.readString();
        lastFile.close();
        lastJson.trim();
        if (lastJson.length() > 10) {
          request->send(200, "application/json", lastJson);
          return;
        }
      }
    }

    request->send(404, "application/json", "{\"error\":\"Measurement not found\"}");
  });

  server.on("/api/history/download.csv", HTTP_GET, [](AsyncWebServerRequest *request){
    if (!LittleFS.exists("/measurements.log")) {
      request->send(200, "text/csv", "ID,Pilot_Number,Pilot_Name,Category,Score_Pts,Max_dB_SPL,Avg_dB_SPL,Max_RPM,Duration_Sec\n");
      return;
    }

    String csv = "ID,Pilot_Number,Pilot_Name,Category,Score_Pts,Max_dB_SPL,Avg_dB_SPL,Max_RPM,Duration_Sec\n";

    StaticJsonDocument<256> filter;
    filter["pilot_number"] = true;
    filter["pilot_name"] = true;
    filter["flight_round"] = true;
    filter["final_remaining"] = true;
    filter["max_rms"] = true;
    filter["avg_rms"] = true;
    filter["max_db_spl"] = true;
    filter["avg_db_spl"] = true;
    filter["max_rpm"] = true;
    filter["duration_ms"] = true;

    File file = LittleFS.open("/measurements.log", FILE_READ);
    if (file) {
      int idx = 0;
      while (file.available()) {
        String line = file.readStringUntil('\n');
        line.trim();
        if (line.length() < 10 || !line.startsWith("{")) continue;

        DynamicJsonDocument lineDoc(2048);
        if (!deserializeJson(lineDoc, line, DeserializationOption::Filter(filter))) {
          int pNum = lineDoc["pilot_number"] | (idx + 1);
          String pName = lineDoc["pilot_name"] | "Pilot";
          pName.replace(",", " ");
          String pRound = lineDoc["flight_round"] | "Known 1";
          pRound.replace(",", " ");
          float score = lineDoc["final_remaining"] | 0.0;
          float maxR = lineDoc["max_rms"] | 0;
          float avgR = lineDoc["avg_rms"] | 0;
          float maxDb = lineDoc.containsKey("max_db_spl") ? lineDoc["max_db_spl"].as<float>() : rmsToDbSpl(maxR);
          float avgDb = lineDoc.containsKey("avg_db_spl") ? lineDoc["avg_db_spl"].as<float>() : rmsToDbSpl(avgR);
          uint32_t maxRpm = lineDoc["max_rpm"] | 0;
          uint32_t durMs = lineDoc["duration_ms"] | 0;

          char buf[256];
          snprintf(buf, sizeof(buf), "%d,%d,\"%s\",\"%s\",%.1f,%.1f,%.1f,%u,%u\n",
                   idx + 1, pNum, pName.c_str(), pRound.c_str(),
                   score, maxDb, avgDb, maxRpm, durMs / 1000);
          csv += buf;
          idx++;
        }
      }
      file.close();
    }

    AsyncWebServerResponse *response = request->beginResponse(200, "text/csv", csv);
    response->addHeader("Content-Disposition", "attachment; filename=\"imac_measurements.csv\"");
    request->send(response);
  });

  server.on("/api/history/clear", HTTP_POST, [](AsyncWebServerRequest *request){
    if (LittleFS.exists("/measurements.log")) {
      LittleFS.remove("/measurements.log");
    }
    request->send(200, "application/json", "{\"status\":\"ok\"}");
  });

  server.on("/api/data", HTTP_GET, [](AsyncWebServerRequest *request){
    // Optimalizalt JSON meret a gyors es torlodasmentes kiszolgalashoz
    DynamicJsonDocument* docPtr = new DynamicJsonDocument(12 * 1024);
    DynamicJsonDocument& doc = *docPtr;
    
    doc["avg_rms"] = (uint32_t)smoothedRms;
    doc["motor_rms"] = (uint32_t)smoothedMotorRms;
    doc["raw_rms"] = (uint32_t)liveRawRms;
    doc["peak_rms"] = (uint32_t)livePeakRms;
    doc["rpm"] = (uint32_t)smoothedRpm;
    doc["reference_rms"] = referenceRms;
    doc["background_rms"] = backgroundRms;
    doc["t_rms_0"] = trainedMotorRms[0];
    doc["t_rms_1"] = trainedMotorRms[1];
    doc["t_rms_2"] = trainedMotorRms[2];
    doc["final_remaining"] = remaining;
    
    // Diagnosztikai és fizikai akusztikai mezők (16. pont)
    doc["physical_noise_rms"] = physicalNoiseRms;
    doc["accepted_noise_rms"] = acceptedNoiseRms;
    doc["effective_noise_rms"] = computeEffectiveRms(acceptedNoiseRms, backgroundRms);
    doc["window_energy"] = currentWindowEnergy;
    doc["accumulated_noise_energy"] = accumulatedNoiseEnergy;
    doc["own_model_confidence"] = ownModelConfidence;
    doc["own_energy_ratio"] = ownEnergyRatio;
    doc["foreign_model_confidence"] = foreignModelConfidence;
    doc["valid_windows"] = validMeasurementWindows;
    doc["rejected_windows"] = rejectedMeasurementWindows;
    doc["paused_windows"] = pausedMeasurementWindows;
    doc["valid_measurement_seconds"] = validMeasurementSeconds;
    doc["calibration_valid"] = calibrationValid;
    doc["calibration_invalid_reason"] = calibrationInvalidReason;

    // Kompatibilitási és simított diagnosztikai mezők
    doc["physical_noise"] = (uint32_t)smoothedPhysicalRms;
    doc["accepted_noise"] = (uint32_t)smoothedAcceptedRms;
    doc["smoothed_own_confidence"] = smoothedOwnConfidence;
    doc["foreign_model_detected"] = foreignModelDetected;
    doc["auto_pause_enabled"] = autoPauseEnabled;
    doc["own_rpm"] = (uint32_t)ownTrack.currentRpm;
    doc["own_bpf"] = ownTrack.bpf;
    doc["track_confidence"] = ownTrack.confidence;
    doc["filtered_rms"] = (uint32_t)physicalNoiseRms;

    // Decibel SPL és Pilóta metaadatok
    doc["db_spl"] = (float)rmsToDbSpl(smoothedMotorRms);
    doc["raw_db_spl"] = (float)rmsToDbSpl(liveRawRms);
    doc["ref_db_spl"] = (float)rmsToDbSpl(referenceRms);
    doc["bg_db_spl"] = (float)rmsToDbSpl(backgroundRms);
    doc["pilot_number"] = (running || waitingForAck) ? activePilotNumber : currentPilotNumber;
    doc["pilot_name"] = (running || waitingForAck) ? activePilotName : currentPilotName;
    doc["flight_round"] = (running || waitingForAck) ? activeFlightRound : currentFlightRound;
    doc["auto_increment"] = autoIncrementPilot;
    
    doc["heap"] = ESP.getFreeHeap();
    doc["psram_free"] = ESP.getFreePsram();

    if (running && paused) doc["status"] = "paused";
    else if (running) doc["status"] = "running";
    else if (waitingForAck) doc["status"] = "finished";
    else doc["status"] = "idle";
    doc["pause_reason"] = (running && paused) ? pauseReason : "";
    
    doc["cloud_status"] = cloudUploadStatus;
    doc["cloud_error"] = cloudUploadError;
    doc["cloud_http_code"] = cloudLastHttpCode;
    doc["cloud_ip"] = cloudResolvedIp;

    bool isRemoteConn = espNowEnabled && (lastRemoteSeenMs > 0) && (millis() - lastRemoteSeenMs < REMOTE_TIMEOUT_MS);
    doc["remote_enabled"] = espNowEnabled;
    doc["remote_connected"] = isRemoteConn;
    doc["remote_last_seen_sec"] = (lastRemoteSeenMs > 0) ? ((millis() - lastRemoteSeenMs) / 1000) : -1;
    // Nincs párosítás: az utolsó látott távirányító MAC-je, tájékoztatásul.
    char pairedMacStrState[18] = "-";
    if (hasSeenRemote) {
      snprintf(pairedMacStrState, sizeof(pairedMacStrState), "%02X:%02X:%02X:%02X:%02X:%02X",
               lastRemoteMac[0], lastRemoteMac[1], lastRemoteMac[2],
               lastRemoteMac[3], lastRemoteMac[4], lastRemoteMac[5]);
    }
    uint8_t curEspNowChState = 0;
    wifi_second_chan_t secChState;
    esp_wifi_get_channel(&curEspNowChState, &secChState);
    doc["remote_paired_mac"] = pairedMacStrState;
    doc["remote_has_paired"] = hasSeenRemote;
    doc["remote_channel"] = curEspNowChState;
    char btnCodeState[2] = { lastRemoteBtn ? lastRemoteBtn : '-', 0 };
    doc["remote_last_button"] = btnCodeState;
    doc["remote_last_button_name"] = (lastRemoteBtn == 'S') ? "START" :
                                     (lastRemoteBtn == 'P') ? "PAUSE" :
                                     (lastRemoteBtn == 'E') ? "STOP" :
                                     (lastRemoteBtn == 'O') ? "OFF / SLEEP" : "-";
    doc["remote_last_button_ago_sec"] = (lastRemoteBtnMs > 0) ? ((millis() - lastRemoteBtnMs) / 1000) : -1;

    // Becsült pontszám fizikailag helyes háttérzaj-kivonással
    float ratio = 0.0f;
    float effSignalSq = computeEffectiveEnergyRate(acceptedNoiseRms, backgroundRms);
    float effRefSq = computeEffectiveEnergyRate(referenceRms, backgroundRms);
    if (effRefSq < 1.0f) effRefSq = 1.0f;
    if (effSignalSq > 0.0f) {
       float db_diff = 10.0f * log10f(effSignalSq / effRefSq);
       ratio = powf(2.0f, db_diff / exchangeRate);
    }
    float estScore = 10.0f - (ratio * 10.0f);
    if (estScore < 0.0f) estScore = 0.0f;
    doc["estimated_score"] = estScore;

    // 128 bin-es tomoritett spektrum a vizualis kijelzeshez (85%-kal kisebb JSON adatcsomag)
    JsonArray spec = doc.createNestedArray("spectrum");
    for (int i = 0; i < 128; i++) {
        uint8_t maxB = spectrum_data[i * 4];
        if (spectrum_data[i * 4 + 1] > maxB) maxB = spectrum_data[i * 4 + 1];
        if (spectrum_data[i * 4 + 2] > maxB) maxB = spectrum_data[i * 4 + 2];
        if (spectrum_data[i * 4 + 3] > maxB) maxB = spectrum_data[i * 4 + 3];
        spec.add(maxB);
    }

    if (dataPointCount > 0) {
      JsonArray curve = doc.createNestedArray("curve");
      int step = 1;
      if (dataPointCount > 300) step = dataPointCount / 150;
      for (int i = 0; i < dataPointCount; i += step) curve.add(rmsHistory[i]);
      
      JsonArray rem = doc.createNestedArray("remaining_curve");
      for (int i = 0; i < dataPointCount; i += step) rem.add(remainingHistory[i] / 10.0f);
      
      JsonArray freq = doc.createNestedArray("freq_curve");
      for (int i = 0; i < dataPointCount; i += step) freq.add((uint16_t)freqHistory[i]);

      JsonArray ps = doc.createNestedArray("paused_curve");
      for (int i = 0; i < dataPointCount; i += step) ps.add(pausedHistory[i]);
      
      doc["step"] = step;
    }

    String out;
    serializeJson(doc, out);
    request->send(200, "application/json", out);
    delete docPtr;
  });

  server.on("/api/start_training", HTTP_POST, [](AsyncWebServerRequest *request){
    if (request->hasParam("point")) {
      trainingPointIndex = request->getParam("point")->value().toInt();
      if (trainingPointIndex < 0) trainingPointIndex = 0;
      if (trainingPointIndex > 2) trainingPointIndex = 2;
    } else {
      trainingPointIndex = 0;
    }
    Serial.printf("WEB API: Tanitas INDITASA (Pont index: %d)\n", trainingPointIndex);
    trainingCount = 0;
    trainingMotorRmsSum = 0;
    for (int i = 0; i < FFT_SIZE / 2; i++) trainingSpectrumSum[i] = 0;
    trainingActive = true;
    request->send(200, "application/json", "{\"status\":\"ok\"}");
  });

  server.on("/api/stop_training", HTTP_POST, [](AsyncWebServerRequest *request){
    Serial.println("WEB API: Tanitas LEALLITASA (Harompontos)");
    trainingActive = false;
    
    if (trainingCount > 0) {
      // 1. Aktualis meres eredmenyeinek kiszamitasa
      float avgMotorRms = trainingMotorRmsSum / (float)trainingCount;
      
      float maxVal = 0;
      for (int i = 0; i < FFT_SIZE / 2; i++) {
        float avgVal = trainingSpectrumSum[i] / (float)trainingCount;
        if (avgVal > maxVal) maxVal = avgVal;
      }
      float threshold = maxVal * 0.2f;
      int firstBin = -1, lastBin = -1;
      float binWidth = (float)SAMPLE_RATE / (float)FFT_SIZE;
      for (int i = 0; i < FFT_SIZE / 2; i++) {
        float avgVal = trainingSpectrumSum[i] / (float)trainingCount;
        if (avgVal > threshold) {
          if (firstBin == -1) firstBin = i;
          lastBin = i;
        }
      }
      
      // Eltaroljuk a kijelolt indexre
      int idx = trainingPointIndex;
      trainedMotorRms[idx] = avgMotorRms;
      if (firstBin != -1) {
        trainedMinFreq[idx] = (uint16_t)(firstBin * binWidth);
        trainedMaxFreq[idx] = (uint16_t)(lastBin * binWidth);
      }

      // Ujjlenyomat (Fingerprint) generalasa: 64 bin-re tomoritve
      float maxFp = 0;
      for (int i = 0; i < 64; i++) {
        float sumBin = 0;
        for (int j = 0; j < 8; j++) {
          sumBin += trainingSpectrumSum[i * 8 + j] / (float)trainingCount;
        }
        trainedFingerprint[i] = sumBin;
        if (sumBin > maxFp) maxFp = sumBin;
      }
      if (maxFp > 0) {
        for (int i = 0; i < 64; i++) trainedFingerprint[i] /= maxFp;
      }
      prefs.putBytes("apFprint", trainedFingerprint, sizeof(trainedFingerprint));

      // 2. Frekvenciaszurok osszevonasa (Union)
      uint16_t newMin = 8000;
      uint16_t newMax = 0;
      int countTrained = 0;
      for (int i=0; i<3; i++) {
          if (trainedMotorRms[i] > 0) {
              if (trainedMinFreq[i] < newMin) newMin = trainedMinFreq[i];
              if (trainedMaxFreq[i] > newMax) newMax = trainedMaxFreq[i];
              countTrained++;
          }
      }
      if (countTrained > 0) {
          minFreq = newMin;
          maxFreq = newMax;
          if (minFreq > 50) minFreq -= 50; else minFreq = 0;
          maxFreq += 50;
          if (maxFreq > 8000) maxFreq = 8000;
      }

      // 3. Energetikai és fizikai háttérkorrekciós regresszió
      updateCalibrationEnergyRates();
      checkCalibrationMonotonicity();
      updateFilterCoefficients();

      if (countTrained >= 2) {
          float sumX = 0, sumY = 0, sumXY = 0, sumXX = 0;
          int n = 0;
          for (int i=0; i<3; i++) {
              if (trainedMotorRms[i] > 0) {
                  float effRms = computeEffectiveRms(trainedMotorRms[i], (float)backgroundRms);
                  if (effRms < 1.0f) effRms = 1.0f;
                  float ratio_pt = (10.0f - targetScores[i]) / 10.0f;
                  if (ratio_pt < 0.001f) ratio_pt = 0.001f;
                  float x = logf(effRms);
                  float y = logf(ratio_pt);
                  sumX += x; sumY += y; sumXY += x*y; sumXX += x*x;
                  n++;
              }
          }
          float denominator = (n * sumXX - sumX * sumX);
          if (fabsf(denominator) > 0.0001f) {
              float k = (n * sumXY - sumX * sumY) / denominator;
              if (k > 0.01f) {
                  exchangeRate = (20.0f * log10f(2.0f)) / k;
                  if (exchangeRate < 3.0f) exchangeRate = 3.0f;
                  if (exchangeRate > 12.0f) exchangeRate = 12.0f;
                  k = (20.0f * log10f(2.0f)) / exchangeRate;
                  float sumLogRef = 0;
                  for (int i=0; i<3; i++) {
                      if (trainedMotorRms[i] > 0) {
                          float effRms = computeEffectiveRms(trainedMotorRms[i], (float)backgroundRms);
                          if (effRms < 1.0f) effRms = 1.0f;
                          float ratio_pt = (10.0f - targetScores[i]) / 10.0f;
                          if (ratio_pt < 0.001f) ratio_pt = 0.001f;
                          sumLogRef += logf(effRms) - logf(ratio_pt)/k;
                      }
                  }
                  float effRef = expf(sumLogRef / n);
                  referenceRms = (uint32_t)sqrtf(effRef * effRef + (float)backgroundRms * (float)backgroundRms);
              }
          }
      } else if (countTrained == 1) {
          float targetScore = targetScores[idx];
          float ratio_target = (10.0f - targetScore) / 10.0f;
          if (ratio_target < 0.001f) ratio_target = 0.001f;
          float db_diff = exchangeRate * (logf(ratio_target) / logf(2.0f));
          float effRms = computeEffectiveRms(trainedMotorRms[idx], (float)backgroundRms);
          if (effRms < 1.0f) effRms = 1.0f;
          float effRef = effRms / powf(10.0f, db_diff / 20.0f);
          referenceRms = (uint32_t)sqrtf(effRef * effRef + (float)backgroundRms * (float)backgroundRms);
      }

      // Mentés Preferences-be
      prefs.putUInt("refRms", referenceRms);
      prefs.putFloat("exchRate", exchangeRate);
      prefs.putUInt("minFreq", minFreq);
      prefs.putUInt("maxFreq", maxFreq);
      
      for(int i=0; i<3; i++) {
          char kR[10], kMin[10], kMax[10];
          sprintf(kR, "tRms%d", i); sprintf(kMin, "tMin%d", i); sprintf(kMax, "tMax%d", i);
          prefs.putFloat(kR, trainedMotorRms[i]);
          prefs.putUInt(kMin, (uint32_t)trainedMinFreq[i]);
          prefs.putUInt(kMax, (uint32_t)trainedMaxFreq[i]);
      }
      
      updateCalibrationEnergyRates();
      checkCalibrationMonotonicity();
      updateFilterCoefficients();

      Serial.printf("Tanitas kesz: Min=%d Hz, Max=%d Hz, RefRMS=%d, ER=%.2f, Monotonia: %s\n", 
                    minFreq, maxFreq, referenceRms, exchangeRate, calibrationValid ? "OK" : "INVALID");
      
      configNeedsPush = true;
      
      DynamicJsonDocument doc(512);
      doc["status"] = "ok";
      doc["min_f"] = minFreq;
      doc["max_f"] = maxFreq;
      doc["reference_rms"] = referenceRms;
      doc["exchange_rate"] = exchangeRate;
      doc["calibration_valid"] = calibrationValid;
      if (!calibrationValid) {
          doc["error"] = "CALIBRATION INVALID: " + calibrationInvalidReason;
      }
      String out;
      serializeJson(doc, out);
      request->send(200, "application/json", out);
    } else {
      request->send(400, "application/json", "{\"status\":\"no_data\"}");
    }
  });

  server.on("/api/start", HTTP_POST, [](AsyncWebServerRequest *request){
    startMeasurement();
    request->send(200, "application/json", "{\"status\":\"ok\"}");
  });

  server.on("/api/stop", HTTP_POST, [](AsyncWebServerRequest *request){
    Serial.println("WEB API: STOP mérés");
    if (running) {
      stopMeasurement();
    } else {
      // Ha nem fut, de véletlenül ide jönne (pl késleltetett UI), 
      // biztosítsuk, hogy waitingForAck állapotba kerüljön, ha épp mérés után vagyunk
      if (!waitingForAck && dataPointCount > 0) {
         waitingForAck = true;
      }
    }
    request->send(200, "application/json", "{\"status\":\"ok\"}");
  });

  server.on("/api/ack", HTTP_POST, [](AsyncWebServerRequest *request){
    Serial.println("WEB API: ACK (vissza IDLE-be)");
    waitingForAck = false;
    running = false;
    lastStateChangeMs = millis();
    remaining = COUNTER_FULL; // Visszaállítjuk 10.0-ra idle módban
    dataPointCount = 0;       // Görbe törlése
    showH();
    request->send(200, "application/json", "{\"status\":\"ok\"}");
  });

  server.on("/api/push-config", HTTP_POST, [](AsyncWebServerRequest *request){
    Serial.println("WEB API: PUSH CONFIG (Manual)");
    configNeedsPush = true;
    request->send(200, "application/json", "{\"status\":\"ok\"}");
  });

  server.on("/api/fetch-config", HTTP_POST, [](AsyncWebServerRequest *request){
    Serial.println("WEB API: FETCH CONFIG (Manual)");
    fetchConfig();
    request->send(200, "application/json", "{\"status\":\"ok\"}");
  });

  server.on("/api/pause", HTTP_POST, [](AsyncWebServerRequest *request){
    if (running) {
      paused = !paused;
      autoPausedBySystem = false; // Manuális beavatkozás felülbírálja az automatikát
      lastStateChangeMs = millis();
      if (paused) {
        pauseReason = "Web Interface";
        delay(50);
        stopBeep();
      }
      else {
        pauseReason = "";
        startBeep();
        resumeGraceWindows = 10;
      }
      request->send(200, "application/json", "{\"status\":\"ok\", \"paused\":" + String(paused ? "true" : "false") + "}");
    } else {
      request->send(400, "application/json", "{\"status\":\"error\", \"message\":\"Not running\"}");
    }
  });

  server.on("/api/pause_on", HTTP_POST, [](AsyncWebServerRequest *request){
    if (running && !paused) {
      paused = true;
      pauseReason = "Web Interface";
      autoPausedBySystem = false;
      delay(50);
      stopBeep();
      request->send(200, "application/json", "{\"status\":\"ok\", \"paused\":true}");
    } else {
      request->send(200, "application/json", "{\"status\":\"no_change\"}");
    }
  });

  server.on("/api/pause_off", HTTP_POST, [](AsyncWebServerRequest *request){
    if (running && paused) {
      paused = false;
      pauseReason = "";
      autoPausedBySystem = false;
      startBeep();
      resumeGraceWindows = 10;
      request->send(200, "application/json", "{\"status\":\"ok\", \"paused\":false}");
    } else {
      request->send(200, "application/json", "{\"status\":\"no_change\"}");
    }
  });

  // Párosítás már nincs; ez a végpont csak a RAM-beli távirányító-állapotot
  // nullázza (utolsó látott MAC + link), diagnosztikai célból.
  server.on("/api/remote/unpair", HTTP_POST, [](AsyncWebServerRequest *request){
    hasSeenRemote = false;
    memset(lastRemoteMac, 0, 6);
    lastRemoteSeenMs = 0;
    lastRemoteBtn = 0;
    lastRemoteBtnMs = 0;
    remoteLinkWasUp = false;
    memset(seenRemoteSeqMs, 0, sizeof(seenRemoteSeqMs));
    Serial.println("[ESP-NOW] Remote allapot nullazva az admin feluletrol.");
    request->send(200, "application/json", "{\"status\":\"ok\", \"message\":\"Remote state reset\"}");
  });

  // Buzzer teszthang és hangerő azonnali beállítása
  server.on("/api/buzzer/test", HTTP_GET, [](AsyncWebServerRequest *request){
    if (request->hasParam("volume")) {
      buzzerVolume = constrain(request->getParam("volume")->value().toInt(), 0, 100);
    } else if (request->hasParam("buzzer_volume")) {
      buzzerVolume = constrain(request->getParam("buzzer_volume")->value().toInt(), 0, 100);
    }
    testBeepTriggered = true;
    request->send(200, "application/json", "{\"status\":\"ok\", \"buzzer_volume\":" + String(buzzerVolume) + "}");
  });

  server.on("/api/buzzer/test", HTTP_POST, [](AsyncWebServerRequest *request){
    if (request->hasParam("volume", true) || request->hasParam("volume", false)) {
      String v = request->hasParam("volume", true) ? request->getParam("volume", true)->value() : request->getParam("volume", false)->value();
      buzzerVolume = constrain(v.toInt(), 0, 100);
    } else if (request->hasParam("buzzer_volume", true) || request->hasParam("buzzer_volume", false)) {
      String v = request->hasParam("buzzer_volume", true) ? request->getParam("buzzer_volume", true)->value() : request->getParam("buzzer_volume", false)->value();
      buzzerVolume = constrain(v.toInt(), 0, 100);
    }
    testBeepTriggered = true;
    request->send(200, "application/json", "{\"status\":\"ok\", \"buzzer_volume\":" + String(buzzerVolume) + "}");
  }, NULL, [](AsyncWebServerRequest *request, uint8_t *data, size_t len, size_t index, size_t total) {
    StaticJsonDocument<128> doc;
    if (deserializeJson(doc, data, len) == DeserializationError::Ok) {
      if (doc.containsKey("buzzer_volume")) {
        buzzerVolume = constrain((int)doc["buzzer_volume"], 0, 100);
      } else if (doc.containsKey("volume")) {
        buzzerVolume = constrain((int)doc["volume"], 0, 100);
      }
    }
    testBeepTriggered = true;
    request->send(200, "application/json", "{\"status\":\"ok\", \"buzzer_volume\":" + String(buzzerVolume) + "}");
  });

  server.on("/api/scan", HTTP_GET, [](AsyncWebServerRequest *request){
    int n = WiFi.scanNetworks(false, false, false, 80);
    DynamicJsonDocument doc(4096);
    JsonArray nets = doc.createNestedArray("networks");
    if (n > 0) {
      for (int i = 0; i < n; ++i) {
        nets.add(WiFi.SSID(i));
      }
    }
    String out;
    serializeJson(doc, out);
    request->send(200, "application/json", out);
    WiFi.scanDelete();
  });

  server.on("/api/config", HTTP_GET, [](AsyncWebServerRequest *request){
    StaticJsonDocument<1024> doc;
    doc["min_freq"] = minFreq;
    doc["max_freq"] = maxFreq;
    doc["reference_rms"] = referenceRms;
    doc["background_rms"] = backgroundRms;
    doc["t_rms_0"] = trainedMotorRms[0];
    doc["t_rms_1"] = trainedMotorRms[1];
    doc["t_rms_2"] = trainedMotorRms[2];
    doc["engine_cylinders"] = engineCylinders;
    doc["engine_strokes"] = engineStrokes;
    doc["prop_blades"] = propBlades;
    doc["rpm_mode"] = rpmDetectionMode;
    doc["max_rpm_limit"] = maxRpmLimit;
    doc["hps_enabled"] = hpsFilterEnabled;
    doc["auto_increment_pilot"] = autoIncrementPilot;
    doc["duration_sec"] = MEASUREMENT_SECONDS;
    doc["exchange_rate"] = exchangeRate;
    doc["show_indicator"] = showNoiseIndicator;
    doc["auto_pause_enabled"] = autoPauseEnabled;
    doc["auto_pause_sensitivity"] = autoPauseSensitivity;
    doc["upload_mode"] = uploadMode;
    doc["auto_back_sec"] = autoBackToReadySec;
    doc["noise_multiplier"] = noisePauseMultiplier;
    doc["has_button"] = hasPhysicalButton;
    doc["esp_now_enabled"] = espNowEnabled;
    doc["buzzer_volume"] = buzzerVolume;
    doc["wind_filter_enabled"] = windFilterEnabled;
    doc["auto_start_stop_enabled"] = autoStartStopEnabled;
    doc["auto_stop_db"] = autoStopDb;
    doc["auto_start_db"] = autoStartDb;
    doc["wifi_ssid"] = current_wifi_ssid;
    doc["wifi_pass"] = current_wifi_pass;
    doc["ap_ssid"] = AP_SSID;
    doc["ap_pass"] = AP_PASS;
    doc["admin_pass"] = ADMIN_PASS;
    doc["fallback_ssid"] = WIFI_SSID_FALLBACK;
    doc["fallback_pass"] = WIFI_PASS_FALLBACK;
    doc["supabase_url"] = SUPABASE_URL;
    doc["supabase_key"] = SUPABASE_KEY;
    doc["device_id"] = DEVICE_ID;
    
    updateCalibrationEnergyRates();
    checkCalibrationMonotonicity();
    
    JsonArray tp = doc.createNestedArray("trained_points");
    for(int i=0; i<3; i++) {
        JsonObject p = tp.createNestedObject();
        p["rms"] = trainedMotorRms[i];
        p["effective_rms"] = trainedEffectiveRms[i];
        p["energy_rate"] = trainedEnergyRate[i];
        p["min_f"] = trainedMinFreq[i];
        p["max_f"] = trainedMaxFreq[i];
        p["score"] = targetScores[i];
    }
    doc["calibration_valid"] = calibrationValid;
    doc["calibration_invalid_reason"] = calibrationInvalidReason;
    
    String out;
    serializeJson(doc, out);
    request->send(200, "application/json", out);
  });

  server.on("/api/config", HTTP_POST, [](AsyncWebServerRequest *request) {}, NULL, [](AsyncWebServerRequest *request, uint8_t *data, size_t len, size_t index, size_t total) {
    StaticJsonDocument<1024> doc;
    DeserializationError error = deserializeJson(doc, data, len);
    if (!error) {
      if (doc.containsKey("duration_sec")) MEASUREMENT_SECONDS = doc["duration_sec"];
      if (doc.containsKey("exchange_rate")) exchangeRate = doc["exchange_rate"];
      if (doc.containsKey("show_indicator")) showNoiseIndicator = doc["show_indicator"];
      if (doc.containsKey("auto_pause_enabled")) autoPauseEnabled = doc["auto_pause_enabled"];
      if (doc.containsKey("auto_pause_sensitivity")) autoPauseSensitivity = doc["auto_pause_sensitivity"];
      if (doc.containsKey("min_freq")) minFreq = doc["min_freq"];
      if (doc.containsKey("max_freq")) maxFreq = doc["max_freq"];
      if (doc.containsKey("engine_cylinders")) engineCylinders = doc["engine_cylinders"];
      if (doc.containsKey("engine_strokes")) engineStrokes = doc["engine_strokes"];
      if (doc.containsKey("prop_blades")) propBlades = doc["prop_blades"];
      if (doc.containsKey("rpm_mode")) rpmDetectionMode = doc["rpm_mode"];
      if (doc.containsKey("max_rpm_limit")) maxRpmLimit = doc["max_rpm_limit"];
      if (doc.containsKey("hps_enabled")) hpsFilterEnabled = doc["hps_enabled"];
      if (doc.containsKey("auto_increment_pilot")) {
        autoIncrementPilot = doc["auto_increment_pilot"];
        prefs.putBool("autoIncPlt", autoIncrementPilot);
      }
      
      if (doc.containsKey("upload_mode")) uploadMode = doc["upload_mode"];
      if (doc.containsKey("auto_back_sec")) autoBackToReadySec = doc["auto_back_sec"];
      if (doc.containsKey("noise_multiplier")) noisePauseMultiplier = doc["noise_multiplier"];
      if (doc.containsKey("has_button")) hasPhysicalButton = doc["has_button"];
      if (doc.containsKey("esp_now_enabled")) espNowEnabled = doc["esp_now_enabled"];
      if (doc.containsKey("buzzer_volume")) buzzerVolume = constrain((int)doc["buzzer_volume"], 0, 100);
      if (doc.containsKey("auto_start_stop_enabled")) autoStartStopEnabled = doc["auto_start_stop_enabled"];
      if (doc.containsKey("auto_stop_db")) autoStopDb = doc["auto_stop_db"];
      if (doc.containsKey("auto_start_db")) autoStartDb = doc["auto_start_db"];
      if (doc.containsKey("wind_filter_enabled")) windFilterEnabled = doc["wind_filter_enabled"];

      if (doc.containsKey("t_rms_0")) { trainedMotorRms[0] = doc["t_rms_0"]; prefs.putFloat("tRms0", trainedMotorRms[0]); }
      if (doc.containsKey("t_rms_1")) { trainedMotorRms[1] = doc["t_rms_1"]; prefs.putFloat("tRms1", trainedMotorRms[1]); }
      if (doc.containsKey("t_rms_2")) { trainedMotorRms[2] = doc["t_rms_2"]; prefs.putFloat("tRms2", trainedMotorRms[2]); }

      if (doc.containsKey("admin_pass")) { 
        String ap = doc["admin_pass"].as<String>();
        if (ap.length() > 0) { ADMIN_PASS = ap; prefs.putString("adminPass", ADMIN_PASS); }
      }
      if (doc.containsKey("ap_ssid")) { 
        String as = doc["ap_ssid"].as<String>();
        if (as.length() > 0) { AP_SSID = as; prefs.putString("apSSID", AP_SSID); }
      }
      if (doc.containsKey("ap_pass")) { 
        String app = doc["ap_pass"].as<String>();
        if (app.length() > 0) { AP_PASS = app; prefs.putString("apPass", AP_PASS); }
      }
      if (doc.containsKey("fallback_ssid")) { 
        String fs = doc["fallback_ssid"].as<String>();
        if (fs.length() > 0) { WIFI_SSID_FALLBACK = fs; prefs.putString("fbSSID", WIFI_SSID_FALLBACK); }
      }
      if (doc.containsKey("fallback_pass")) { 
        String fp = doc["fallback_pass"].as<String>();
        if (fp.length() > 0) { WIFI_PASS_FALLBACK = fp; prefs.putString("fbPass", WIFI_PASS_FALLBACK); }
      }
      if (doc.containsKey("supabase_url")) { 
        String surl = doc["supabase_url"].as<String>();
        if (surl.length() > 0) { SUPABASE_URL = surl; prefs.putString("sbURL", SUPABASE_URL); }
      }
      if (doc.containsKey("supabase_key")) { 
        String skey = doc["supabase_key"].as<String>();
        if (skey.length() > 0) { SUPABASE_KEY = skey; prefs.putString("sbKey", SUPABASE_KEY); }
      }
      if (doc.containsKey("device_id")) { 
        String devid = doc["device_id"].as<String>();
        if (devid.length() > 0) { DEVICE_ID = devid; prefs.putString("devID", DEVICE_ID); }
      }

      if (doc.containsKey("wifi_ssid")) {
        String newSsid = doc["wifi_ssid"];
        if (newSsid.length() > 0 && newSsid != "null") {
          current_wifi_ssid = newSsid;
          prefs.putString("wifi_ssid", current_wifi_ssid);
        }
      }
      if (doc.containsKey("wifi_pass")) {
        String newPass = doc["wifi_pass"];
        if (newPass.length() > 0) {
          current_wifi_pass = newPass;
          prefs.putString("wifi_pass", current_wifi_pass);
        }
      }

      // Mentés Preferences-be
      minFreq = doc["min_freq"] | 100;
      maxFreq = doc["max_freq"] | 5000;
      
      prefs.putFloat("measSec", MEASUREMENT_SECONDS);
      prefs.putFloat("exchRate", exchangeRate);
      prefs.putBool("showInd", showNoiseIndicator);
      prefs.putBool("apEnabled", autoPauseEnabled);
      prefs.putFloat("apSens", autoPauseSensitivity);
      prefs.putUInt("minFreq", minFreq);
      prefs.putUInt("maxFreq", maxFreq);
      prefs.putUChar("engCyl", engineCylinders);
      prefs.putUChar("engStr", engineStrokes);
      prefs.putUChar("propB", propBlades);
      prefs.putUChar("rpmM", rpmDetectionMode);
      prefs.putUInt("maxRpmLim", maxRpmLimit);
      prefs.putBool("hpsEn", hpsFilterEnabled);
      
      prefs.putInt("upMode", uploadMode);
      prefs.putInt("backSec", autoBackToReadySec);
      prefs.putFloat("noiseMult", noisePauseMultiplier);
      prefs.putBool("hasBtn", hasPhysicalButton);
      prefs.putBool("espNowEn", espNowEnabled);
      prefs.putInt("buzzVol", buzzerVolume);
      prefs.putBool("windFilt", windFilterEnabled);
      prefs.putBool("asstEn", autoStartStopEnabled);
      prefs.putFloat("aStopDb", autoStopDb);
      prefs.putFloat("aStartDb", autoStartDb);

      updateCalibrationEnergyRates();
      checkCalibrationMonotonicity();
      updateFilterCoefficients();

      configNeedsPush = true;
      if (doc.containsKey("wifi_ssid") || doc.containsKey("wifi_pass") || doc.containsKey("fallback_ssid") || doc.containsKey("fallback_pass")) {
        connectWiFi(true);
      }

      Serial.println("Beallitasok frissitve az API-n keresztul.");
      request->send(200, "application/json", "{\"status\":\"ok\"}");
    } else {
      request->send(400, "application/json", "{\"status\":\"error\"}");
    }
  });

  server.begin();
  Serial.println("Webszerver elindult.");
}

void setupAP() {
  if (AP_SSID == "" || AP_SSID == "NULL") AP_SSID = "IMACnoise-S3";
  if (AP_SSID.length() > 31) AP_SSID = AP_SSID.substring(0, 31);
  
  // WPA2 jelszó minimum 8 karakter. Ha rövidebb vagy üres, nyílt hálózatot hozunk létre.
  const char* pass = (AP_PASS.length() >= 8) ? AP_PASS.c_str() : NULL;

  Serial.printf("Access Point inditasa: %s, BIZTONSÁG: %s\n", AP_SSID.c_str(), (pass ? "WPA2" : "NYÍLT"));

  // WiFi mód beállítása (S3 esetén fontos a sorrend)
  WiFi.mode(WIFI_AP_STA);
  delay(100);

  // Fix IP cím beállítása
  IPAddress local_ip(192, 168, 4, 1);
  IPAddress gateway(192, 168, 4, 1);
  IPAddress subnet(255, 255, 255, 0);
  
  WiFi.softAPConfig(local_ip, gateway, subnet);
  delay(100);

  // Csatorna: 1, Rejtett: 0, Max kliens: 8
  bool success = WiFi.softAP(AP_SSID.c_str(), pass, 1, 0, 8);
  
  if (success) {
    Serial.println("Access Point elindult sikeresen.");
  } else {
    Serial.println("Access Point inditasa SIKERTELEN.");
  }
  
  delay(100);
  dnsServer.start(DNS_PORT, "*", local_ip);
  Serial.println("DNS szerver (Captive Portal) elindult.");
  
  Serial.print("Access Point IP cime: ");
  Serial.println(WiFi.softAPIP());
}

// --------------------
// Bemért szegmenskiosztás a hardver verzió alapján
// --------------------
#if HW_VERSION == 1
  // RÉGI bekötés (V1)
  #define SEG_A (1 << 3)
  #define SEG_B (1 << 2)
  #define SEG_C (1 << 1)
  #define SEG_D (1 << 4)
  #define SEG_E (1 << 5)
  #define SEG_F (1 << 7)
  #define SEG_G (1 << 6)
  #define SEG_DP (1 << 0)
#else
  // ÚJ bekötés (V2) - EDGFC.BA sorrend
  #define SEG_E  (1 << 0)
  #define SEG_D  (1 << 1)
  #define SEG_G  (1 << 2)
  #define SEG_F  (1 << 3)
  #define SEG_C  (1 << 4)
  #define SEG_DP (1 << 5)
  #define SEG_B  (1 << 6)
  #define SEG_A  (1 << 7)
#endif

const uint8_t digitMap[10] = {
  SEG_A | SEG_B | SEG_C | SEG_D | SEG_E | SEG_F,          // 0
  SEG_B | SEG_C,                                          // 1
  SEG_A | SEG_B | SEG_D | SEG_E | SEG_G,                  // 2
  SEG_A | SEG_B | SEG_C | SEG_D | SEG_G,                  // 3
  SEG_B | SEG_C | SEG_F | SEG_G,                          // 4
  SEG_A | SEG_C | SEG_D | SEG_F | SEG_G,                  // 5
  SEG_A | SEG_C | SEG_D | SEG_E | SEG_F | SEG_G,          // 6
  SEG_A | SEG_B | SEG_C,                                  // 7
  SEG_A | SEG_B | SEG_C | SEG_D | SEG_E | SEG_F | SEG_G,  // 8
  SEG_A | SEG_B | SEG_C | SEG_D | SEG_F | SEG_G           // 9
};

const uint8_t CHAR_H = SEG_F | SEG_E | SEG_B | SEG_C | SEG_G;
const uint8_t CHAR_C = SEG_A | SEG_F | SEG_E | SEG_D;
const uint8_t CHAR_P = SEG_A | SEG_F | SEG_B | SEG_E | SEG_G;

const uint8_t CIRCLE_SEGS[] = { SEG_A, SEG_B, SEG_C, SEG_D, SEG_E, SEG_F };
const int CIRCLE_COUNT = 6;
const uint8_t CIRCLE_FULL = SEG_A | SEG_B | SEG_C | SEG_D | SEG_E | SEG_F;

// --------------------
// Gombkezelés
// --------------------
bool lastButtonReading = HIGH;
bool lastButtonStable = HIGH;
unsigned long lastDebounceMs = 0;
unsigned long buttonPressedMs = 0;
bool longPressHandled = false;

unsigned long lastReleaseMs = 0;
int clickCount = 0;

const unsigned long DEBOUNCE_MS = 40;
const unsigned long LONG_PRESS_MS = 3000;
const unsigned long DOUBLE_CLICK_MS = 400;

// --------------------
// Kijelző
// --------------------
void pulseClock(int pin)
{
  digitalWrite(pin, LOW);
  delayMicroseconds(50); // Megnövelt idő (20-ról 50-re)
  digitalWrite(pin, HIGH);
  delayMicroseconds(50);
  digitalWrite(pin, LOW);
  delayMicroseconds(50);
}

void _sendToDisplayInternal(uint8_t data)
{
  // Csak akkor írunk, ha valóban változott az adat, vagy kényszerítve van (pl. manualPinControl után)
  if (data == currentDisplayData) return;
  currentDisplayData = data;

#if DEBUG_DISPLAY
  Serial.print("Display write: 0x");
  Serial.println(data, HEX);
#endif

  digitalWrite(PIN_RCLK, LOW);
  digitalWrite(PIN_SRCLK, LOW);
  delayMicroseconds(5);

  for (int i = 7; i >= 0; i--)
  {
    bool bitVal = (data & (1 << i)) ? HIGH : LOW;

    digitalWrite(PIN_SER, bitVal);
    delayMicroseconds(5);

    digitalWrite(PIN_SRCLK, HIGH);
    delayMicroseconds(5);
    digitalWrite(PIN_SRCLK, LOW);
    delayMicroseconds(5);
  }

  digitalWrite(PIN_RCLK, HIGH);
  delayMicroseconds(10);
  digitalWrite(PIN_RCLK, LOW);
}

void requestDisplay(uint8_t data)
{
  targetDisplayData = data;
  displayDirty = true;
}

void updateDisplayFromLoop()
{
  if (manualPinControl) return;

  if (displayDirty) {
    // Atomikus olvasás (bár 8 biten az ESP32-n ez általában atomikus, biztosra megyünk)
    noInterrupts();
    uint8_t data = targetDisplayData;
    displayDirty = false;
    interrupts();

    _sendToDisplayInternal(data);
  }
}

void sendToDisplay(uint8_t data)
{
  requestDisplay(data);
}

void showDigit(int digit, bool dot)
{
  if (digit < 0) digit = 0;
  if (digit > 9) digit = 9;
  uint8_t data = digitMap[digit];
  if (dot) data |= SEG_DP;
  sendToDisplay(data);
}

void showH()
{
  sendToDisplay(CHAR_H);
}

void showC()
{
  sendToDisplay(CHAR_C);
}

void showP()
{
  sendToDisplay(CHAR_P);
}

void showO()
{
  showDigit(0, false);
}

// Visszajelzés arról, hogy a távirányító kapcsolatba lépett a mérőegységgel.
// FIGYELEM: blokkoló (delay + beep), ezért CSAK a loop()-ból hívható,
// soha nem az ESP-NOW vételi callbackből.
void pairingSuccessFeedback()
{
  // P-O-P a kijelzőn és "ti ta ti ti tá" hangjelzés
  showP(); updateDisplayFromLoop();
  beep(80); delay(40);
  showO(); updateDisplayFromLoop();
  beep(220); delay(40);
  showP(); updateDisplayFromLoop();
  beep(80); delay(40);
  beep(80); delay(40);
  beep(250);
  delay(300);
  if (running) {
    showRemainingValue();
  } else {
    showH();
  }
  updateDisplayFromLoop();
}

// 10.0 esetén 1, 0 és szünet váltakozik.
void showTenAlternating()
{
  static int state = 0; // 0: "1", 1: "0", 2: szünet
  static unsigned long lastSwitchMs = 0;

  if (millis() - lastSwitchMs >= 600)
  {
    lastSwitchMs = millis();
    state = (state + 1) % 3;
  }

  if (state == 0) showDigit(1);
  else if (state == 1) showDigit(0);
  else sendToDisplay(0); // Kikapcsolt kijelző (szünet)
}

// Blokkoló animáció indításhoz (gyorsabb verzió)
void showTenAlternatingBlocking()
{
  for (int i = 0; i < 2; i++) {
    showDigit(1, false);
    updateDisplayFromLoop();
    delay(200);
    showDigit(0, false);
    updateDisplayFromLoop();
    delay(200);
  }
  sendToDisplay(0);
  updateDisplayFromLoop();
}

// A remaining értéket egységesen jeleníti meg.
// 10.0 esetén 1, 0, szünet váltakozik, 9.5-től lefelé számot + pontot.
void showRemainingValue()
{
  int halfSteps = (int)ceil(remaining * 2.0f);

  if (halfSteps < 0) halfSteps = 0;
  if (halfSteps > 20) halfSteps = 20;

  if (halfSteps >= 20)
  {
    showTenAlternating();
  }
  else
  {
    int digit = halfSteps / 2;
    bool dot = (halfSteps % 2 != 0);
    showDigit(digit, dot);
  }
}

void testDisplay()
{
  Serial.println("Kijelzo teszt inditasa...");

  // 1. Minden szegmens kulon-kulon
  uint8_t segments[] = {SEG_A, SEG_B, SEG_C, SEG_D, SEG_E, SEG_F, SEG_G, SEG_DP};
  const char* segNames[] = {"A (Felson)", "B (Jobb Felso)", "C (Jobb Also)", "D (Alsón)", "E (Bal Alsó)", "F (Bal Felső)", "G (Közép)", "DP (Pont)"};

  for(int i=0; i<8; i++) {
    Serial.printf("Teszt: %s\n", segNames[i]);
    sendToDisplay(segments[i]);
    updateDisplayFromLoop();
    delay(1000);
  }

  // 2. Minden szam sorban (0-9)
  for(int i=0; i<=9; i++) {
    Serial.printf("Szam: %d\n", i);
    showDigit(i);
    updateDisplayFromLoop();
    delay(1000);
  }

  // 3. Specialis karakterek
  Serial.println("Karakter: H"); showH(); updateDisplayFromLoop(); delay(1000);
  Serial.println("Karakter: C"); showC(); updateDisplayFromLoop(); delay(1000);
  Serial.println("Karakter: P"); showP(); updateDisplayFromLoop(); delay(1000);

  Serial.println("Teszt: Kijelzo KI");
  sendToDisplay(0);
  updateDisplayFromLoop();
  delay(500);

  Serial.println("Teszt: MINDEN BE");
  sendToDisplay(0xFF);
  updateDisplayFromLoop();
  delay(2000);

  showH();
  updateDisplayFromLoop();
}

// --------------------
// Zümmer
// --------------------
int getBuzzerDuty(int volume)
{
  if (volume <= 0) return 0;
  if (volume >= 100) return 255;
  // Perceptuális (nemlineáris) hangerőgörbe aktív és passzív zümmerhez:
  // Az aktív zümmerek tranzisztoros bekapcsolási küszöbe ~0.65V (~18-20% duty).
  // Emiatt az alsó tartomány MIN_DUTY = 45-ről indul, így már 5-10%-nál is halkan, de tisztán megszólal.
  // A gamma (1.3) hatványfüggvény biztosítja a természetes, fülnek egyenletes hangerő-emelkedést,
  // 70% felett sem okoz túlvezérlést / torzítást.
  const float minDuty = 45.0f;
  const float maxDuty = 255.0f;
  float norm = (float)volume / 100.0f;
  float duty = minDuty + (maxDuty - minDuty) * powf(norm, 1.3f);
  int d = (int)(duty + 0.5f);
  return constrain(d, 0, 255);
}

void buzzerOn()
{
  if (buzzerVolume <= 0) return;
  lastBuzzerActiveMs = millis();
  if (buzzerGlobalState == 0) {
    buzzerGlobalState = 1;
    buzzerChangeCount++;
    int duty = getBuzzerDuty(buzzerVolume);
    if (duty >= 255) {
      digitalWrite(PIN_BUZZER, HIGH);
    } else {
      analogWrite(PIN_BUZZER, duty);
    }
  }
}

void buzzerOff()
{
  lastBuzzerActiveMs = millis();
  if (buzzerGlobalState == 1) {
    buzzerGlobalState = 0;
    buzzerChangeCount++;
  }
  analogWrite(PIN_BUZZER, 0);
  digitalWrite(PIN_BUZZER, LOW);
}

void beep(unsigned long ms)
{
  buzzerOn();
  delay(ms);
  buzzerOff();
  // Ha a zümmer szólt, adjunk egy kis időt a lecsengésre és ürítsük a mikrofon pufferét,
  // hogy a sípolás hangja ne kerüljön bele a mérésbe (sem a grafikonba, sem a pontszámításba).
  delay(100);
  i2s_zero_dma_buffer(I2S_PORT);
}

void startBeep()
{
  beep(80);
  delay(80);
  beep(80);
}

void stopBeep()
{
  beep(350);
}

void readyBeep()
{
  beep(400); // Hosszú síp
  delay(100);
  beep(100); // Rövid síp
}

void endBeep()
{
  beep(150);
  delay(100);
  beep(150);
  delay(100);
  beep(150);
}

// --------------------
// WiFi és Supabase feltöltés
// --------------------
void startWifiConnect(int step) {
  String ssid = "";
  String pass = "";

  if (step == 1) {
    ssid = WIFI_SSID_FALLBACK;
    pass = WIFI_PASS_FALLBACK;
  } else if (step == 2) {
    ssid = current_wifi_ssid;
    pass = current_wifi_pass;
  }

  // Ha az 1. lépés (fallback) üres vagy megegyezik a másodikkal, ugorjunk a 2. lépésre
  if (step == 1 && (ssid == "" || ssid == "NULL" || ssid == current_wifi_ssid)) {
    startWifiConnect(2);
    return;
  }

  // Ha a 2. lépés (saját WiFi) is üres
  if (step == 2 && (ssid == "" || ssid == "NULL")) {
    wifiRetryCount++;
    if (wifiRetryCount < MAX_WIFI_RETRIES && (WIFI_SSID_FALLBACK != "" && WIFI_SSID_FALLBACK != "NULL")) {
      startWifiConnect(1);
    } else {
      wifiConnecting = false;
      wifiConnectingSSID = "";
      wifiRetryStep = 0;
      wifiGaveUp = true;
      WiFi.disconnect(false, false);
      Serial.println("\n[WIFI] Nincs beallitva ervenyes WiFi SSID. WiFi STA leallitva.");
    }
    return;
  }

  Serial.printf("\nWiFi csatlakozas inditasa (aszinkron, proba %d/%d, lepes %d): %s\n", 
                wifiRetryCount + 1, MAX_WIFI_RETRIES, step, ssid.c_str());
  wifiConnectingSSID = ssid;
  
  // Megallitjuk az elozo probalkozast ha van, hogy elkeruljuk a "cannot set config" hibat
  // Az S3 eseten a disconnect(false) utan kell egy kis ido a stabilizaciohoz
  WiFi.disconnect(false);
  delay(100);
  
  WiFi.begin(ssid.c_str(), pass.c_str());
  
  wifiConnecting = true;
  wifiConnectStartMs = millis();
  wifiRetryStep = step;
}

void handleWifiAsync() {
  if (!wifiConnecting) return;

  if (WiFi.status() == WL_CONNECTED) {
    Serial.println("\nWiFi OK (aszinkron)");
    uint8_t primaryCh = 0;
    wifi_second_chan_t secCh;
    esp_wifi_get_channel(&primaryCh, &secCh);
    Serial.printf("[WIFI] Connected SSID: %s\n", WiFi.SSID().c_str());
    Serial.printf("[WIFI] Actual radio channel: %d\n", WiFi.channel());
    Serial.printf("[WIFI] ESP-NOW active channel: %d\n", primaryCh);
    wifiConnecting = false;
    wifiConnectingSSID = "";
    wifiRetryStep = 0;
    wifiRetryCount = 0;
    wifiGaveUp = false;
    return;
  }

  // 8 másodperc timeout lépésenként (elegendő a sikeres csatlakozáshoz, de nem blokkolja feleslegesen a csatornát)
  if (millis() - wifiConnectStartMs > 8000) {
    Serial.printf("\nWiFi timeout (proba %d/%d, lepes %d)\n", wifiRetryCount + 1, MAX_WIFI_RETRIES, wifiRetryStep);
    if (wifiRetryStep == 1) {
      startWifiConnect(2);
    } else {
      wifiRetryCount++;
      if (wifiRetryCount < MAX_WIFI_RETRIES) {
        startWifiConnect(1);
      } else {
        wifiConnecting = false;
        wifiConnectingSSID = "";
        wifiRetryStep = 0;
        wifiGaveUp = true;
        // Leállítjuk a STA rádiót, hogy ne keressen a háttérben, így a SoftAP és az egész program maximális sebességgel fut
        WiFi.disconnect(false, false);
        Serial.printf("[WIFI] Minden WiFi probalkozas sikertelen (%d/%d). WiFi STA leallitva a gyors mukodes erdekeben.\n", MAX_WIFI_RETRIES, MAX_WIFI_RETRIES);
      }
    }
  }
}

bool tryConnect(String ssid, String pass, int timeout_s = 6)
{
  if (ssid == "" || ssid == "NULL") return false;
  if (WiFi.status() == WL_CONNECTED && WiFi.SSID() == ssid) return true;

  Serial.printf("\nWiFi csatlakozas proba (blokkolo): %s ", ssid.c_str());
  WiFi.disconnect(false);
  delay(100);
  WiFi.begin(ssid.c_str(), pass.c_str());

  int attempts = 0;
  while (WiFi.status() != WL_CONNECTED && attempts < (timeout_s * 2))
  {
    delay(500);
    Serial.print(".");
    attempts++;
  }

  if (WiFi.status() == WL_CONNECTED) {
    Serial.println(" OK");
    uint8_t primaryCh = 0;
    wifi_second_chan_t secCh;
    esp_wifi_get_channel(&primaryCh, &secCh);
    Serial.printf("[WIFI] Connected SSID: %s\n", WiFi.SSID().c_str());
    Serial.printf("[WIFI] Actual radio channel: %d\n", WiFi.channel());
    Serial.printf("[WIFI] ESP-NOW active channel: %d\n", primaryCh);
    wifiConnecting = false;
    wifiConnectingSSID = "";
    wifiRetryStep = 0;
    wifiRetryCount = 0;
    wifiGaveUp = false;
    return true;
  }
  Serial.println(" SIKERTELEN");
  WiFi.disconnect(false, false);
  return false;
}

void connectWiFi(bool force)
{
  if (WiFi.status() == WL_CONNECTED) return;
  if (wifiConnecting) return;
  if (wifiGaveUp && !force) return;

  if (force) {
    wifiGaveUp = false;
    wifiRetryCount = 0;
  }

  // Fontos: Maradjunk AP+STA módban, hogy a weboldal és SoftAP ne szűnjön meg!
  WiFi.mode(WIFI_AP_STA);
  WiFi.setSleep(false);
  
  startWifiConnect(1);
}

String resolveHostFromUrl(const String& url, String& outHost) {
  outHost = "";
  int protoEnd = url.indexOf("://");
  if (protoEnd != -1) {
    int hostStart = protoEnd + 3;
    int hostEnd = url.indexOf('/', hostStart);
    if (hostEnd == -1) hostEnd = url.length();
    int portIdx = url.indexOf(':', hostStart);
    if (portIdx != -1 && portIdx < hostEnd) hostEnd = portIdx;
    outHost = url.substring(hostStart, hostEnd);
  }
  if (outHost.length() == 0) return "Ervenytelen URL";
  if (WiFi.status() != WL_CONNECTED) return "Nincs WiFi (STA)";
  
  IPAddress resolvedIp;
  if (WiFi.hostByName(outHost.c_str(), resolvedIp)) {
    return resolvedIp.toString();
  } else {
    return "DNS sikertelen (" + outHost + ")";
  }
}

void fetchConfig()
{
  if (WiFi.status() != WL_CONNECTED) {
    if (!wifiGaveUp) {
      connectWiFi(false);
    }
    return;
  }

  HTTPClient http;
  WiFiClientSecure client;
  client.setInsecure();

  String url = String(SUPABASE_URL);
  url.replace("/measurements", "/device_config?device_id=eq." + String(DEVICE_ID) + "&select=*");

  Serial.println("Konfiguracio lekerese a felhobol...");
  http.begin(client, url);
  http.addHeader("apikey", SUPABASE_KEY);

  int httpCode = http.GET();

  if (httpCode == 200)
  {
    String payload = http.getString();
    Serial.println("Sikeres lekerdezes!");

    // JSON parsolás - bővítve WiFi adatokkal
    int refIdx = payload.indexOf("\"reference_rms\":");
    int bgIdx = payload.indexOf("\"background_rms\":");
    int durIdx = payload.indexOf("\"measurement_seconds\":");
    int exchIdx = payload.indexOf("\"exchange_rate\":");
    int indIdx = payload.indexOf("\"show_noise_indicator\":");
    int ssidIdx = payload.indexOf("\"wifi_ssid\":");
    int passIdx = payload.indexOf("\"wifi_pass\":");
    int adminPassIdx = payload.indexOf("\"admin_pass\":");
    int apSsidIdx = payload.indexOf("\"ap_ssid\":");
    int apPassIdx = payload.indexOf("\"ap_pass\":");
    int fbSsidIdx = payload.indexOf("\"fallback_ssid\":");
    int fbPassIdx = payload.indexOf("\"fallback_pass\":");
    int sbUrlIdx = payload.indexOf("\"supabase_url\":");
    int sbKeyIdx = payload.indexOf("\"supabase_key\":");
    int devIdIdx = payload.indexOf("\"device_id\":");
    int cylIdx = payload.indexOf("\"engine_cylinders\":");
    int strIdx = payload.indexOf("\"engine_strokes\":");
    int bldIdx = payload.indexOf("\"prop_blades\":");
    int rmIdx = payload.indexOf("\"rpm_mode\":");
    int tr0Idx = payload.indexOf("\"trained_rms_0\":");
    int tr1Idx = payload.indexOf("\"trained_rms_1\":");
    int tr2Idx = payload.indexOf("\"trained_rms_2\":");
    int tm0Idx = payload.indexOf("\"trained_min_freq_0\":");
    int tx0Idx = payload.indexOf("\"trained_max_freq_0\":");
    int tm1Idx = payload.indexOf("\"trained_min_freq_1\":");
    int tx1Idx = payload.indexOf("\"trained_max_freq_1\":");
    int tm2Idx = payload.indexOf("\"trained_min_freq_2\":");
    int tx2Idx = payload.indexOf("\"trained_max_freq_2\":");
    int fpIdx = payload.indexOf("\"trained_fingerprint\":");

    if (refIdx != -1) referenceRms = payload.substring(refIdx + 16, payload.indexOf(",", refIdx)).toInt();
    if (bgIdx != -1) backgroundRms = payload.substring(bgIdx + 17, payload.indexOf(",", bgIdx)).toInt();
    if (cylIdx != -1) engineCylinders = payload.substring(cylIdx + 19, payload.indexOf(",", cylIdx)).toInt();
    if (strIdx != -1) engineStrokes = payload.substring(strIdx + 17, payload.indexOf(",", strIdx)).toInt();
    if (bldIdx != -1) propBlades = payload.substring(bldIdx + 14, payload.indexOf(",", bldIdx)).toInt();
    if (rmIdx != -1) rpmDetectionMode = payload.substring(rmIdx + 11, payload.indexOf(",", rmIdx)).toInt();
    
    if (tr0Idx != -1) { trainedMotorRms[0] = payload.substring(tr0Idx + 16, payload.indexOf(",", tr0Idx)).toFloat(); prefs.putFloat("tRms0", trainedMotorRms[0]); }
    if (tr1Idx != -1) { trainedMotorRms[1] = payload.substring(tr1Idx + 16, payload.indexOf(",", tr1Idx)).toFloat(); prefs.putFloat("tRms1", trainedMotorRms[1]); }
    if (tr2Idx != -1) { trainedMotorRms[2] = payload.substring(tr2Idx + 16, payload.indexOf(",", tr2Idx)).toFloat(); prefs.putFloat("tRms2", trainedMotorRms[2]); }

    if (tm0Idx != -1) { trainedMinFreq[0] = payload.substring(tm0Idx + 21, payload.indexOf(",", tm0Idx)).toInt(); prefs.putUInt("tMin0", trainedMinFreq[0]); }
    if (tx0Idx != -1) { trainedMaxFreq[0] = payload.substring(tx0Idx + 21, payload.indexOf(",", tx0Idx)).toInt(); prefs.putUInt("tMax0", trainedMaxFreq[0]); }
    if (tm1Idx != -1) { trainedMinFreq[1] = payload.substring(tm1Idx + 21, payload.indexOf(",", tm1Idx)).toInt(); prefs.putUInt("tMin1", trainedMinFreq[1]); }
    if (tx1Idx != -1) { trainedMaxFreq[1] = payload.substring(tx1Idx + 21, payload.indexOf(",", tx1Idx)).toInt(); prefs.putUInt("tMax1", trainedMaxFreq[1]); }
    if (tm2Idx != -1) { trainedMinFreq[2] = payload.substring(tm2Idx + 21, payload.indexOf(",", tm2Idx)).toInt(); prefs.putUInt("tMin2", trainedMinFreq[2]); }
    if (tx2Idx != -1) { trainedMaxFreq[2] = payload.substring(tx2Idx + 21, payload.indexOf(",", tx2Idx)).toInt(); prefs.putUInt("tMax2", trainedMaxFreq[2]); }

    if (fpIdx != -1) {
       int start = payload.indexOf("\"", fpIdx + 22) + 1;
       int end = payload.indexOf("\"", start);
       if (start > 0 && end > start) {
         String fpStr = payload.substring(start, end);
         int sPos = 0;
         for (int i = 0; i < 64; i++) {
           int ePos = fpStr.indexOf(',', sPos);
           if (ePos == -1) ePos = fpStr.length();
           trainedFingerprint[i] = fpStr.substring(sPos, ePos).toFloat();
           if (ePos >= fpStr.length()) break;
           sPos = ePos + 1;
         }
         prefs.putBytes("apFprint", trainedFingerprint, sizeof(trainedFingerprint));
         Serial.println("Ujjlenyomat sikeresen frissitve a felhobol.");
       }
    }

    if (durIdx != -1) {
      String durStr = payload.substring(durIdx + 23, payload.indexOf(",", durIdx));
      float newDur = durStr.toFloat();
      if (newDur > 0) MEASUREMENT_SECONDS = newDur;
    }
    if (exchIdx != -1) {
      float newExch = payload.substring(exchIdx + 16, payload.indexOf(",", exchIdx)).toFloat();
      if (newExch >= 3.0f && newExch <= 6.0f) exchangeRate = newExch;
    }
    if (indIdx != -1) {
       int colonIdx = payload.indexOf(":", indIdx);
       String valStr = payload.substring(colonIdx + 1, payload.indexOf(",", colonIdx));
       valStr.trim();
       showNoiseIndicator = (valStr.indexOf("true") != -1);
       Serial.printf("Indicator beallitas: %s\n", showNoiseIndicator ? "BE" : "KI");
    }
    if (devIdIdx != -1) DEVICE_ID = payload.substring(devIdIdx + 13, payload.indexOf("\"", devIdIdx + 13));
    if (adminPassIdx != -1) ADMIN_PASS = payload.substring(adminPassIdx + 14, payload.indexOf("\"", adminPassIdx + 14));
    if (apSsidIdx != -1) AP_SSID = payload.substring(apSsidIdx + 11, payload.indexOf("\"", apSsidIdx + 11));
    if (apPassIdx != -1) AP_PASS = payload.substring(apPassIdx + 11, payload.indexOf("\"", apPassIdx + 11));
    if (fbSsidIdx != -1) WIFI_SSID_FALLBACK = payload.substring(fbSsidIdx + 17, payload.indexOf("\"", fbSsidIdx + 17));
    if (fbPassIdx != -1) WIFI_PASS_FALLBACK = payload.substring(fbPassIdx + 17, payload.indexOf("\"", fbPassIdx + 17));
    if (sbUrlIdx != -1) SUPABASE_URL = payload.substring(sbUrlIdx + 16, payload.indexOf("\"", sbUrlIdx + 16));
    if (sbKeyIdx != -1) SUPABASE_KEY = payload.substring(sbKeyIdx + 16, payload.indexOf("\"", sbKeyIdx + 16));

    if (ssidIdx != -1) {
       String newSsid = payload.substring(ssidIdx + 13, payload.indexOf("\"", ssidIdx + 13));
       String newPass = "";
       if (passIdx != -1) {
         newPass = payload.substring(passIdx + 13, payload.indexOf("\"", passIdx + 13));
       }

       if (newSsid != "" && newSsid != "null" && newSsid != current_wifi_ssid) {
         Serial.printf("Uj WiFi konfiguracio talalva: %s\n", newSsid.c_str());
         // Megpróbálunk átállni az új WiFi-re, ha nem a fallback-en vagyunk már alapból
         if (newSsid != WIFI_SSID_FALLBACK) {
            if (tryConnect(newSsid, newPass)) {
               current_wifi_ssid = newSsid;
               current_wifi_pass = newPass;
               prefs.putString("wifi_ssid", current_wifi_ssid);
               prefs.putString("wifi_pass", current_wifi_pass);
            }
         }
       }
    }

    // Mentés Preferences-be
    prefs.putUInt("refRms", referenceRms);
    prefs.putUInt("bgRms", backgroundRms);
    prefs.putFloat("measSec", MEASUREMENT_SECONDS);
    prefs.putBool("showInd", showNoiseIndicator);
    prefs.putFloat("exchRate", exchangeRate);
    prefs.putString("adminPass", ADMIN_PASS);
    prefs.putString("fbSSID", WIFI_SSID_FALLBACK);
    prefs.putString("fbPass", WIFI_PASS_FALLBACK);
    prefs.putString("sbURL", SUPABASE_URL);
    prefs.putString("sbKey", SUPABASE_KEY);
    prefs.putString("devID", DEVICE_ID);
  }
  http.end();
}
void pushConfigToSupabase()
{
  if (WiFi.status() != WL_CONNECTED) {
    if (!wifiGaveUp) {
      connectWiFi(false);
    }
    return;
  }

  HTTPClient http;
  WiFiClientSecure client;
  client.setInsecure();

  String url = String(SUPABASE_URL);
  url.replace("/measurements", "/device_config");

  Serial.println("Kalibracio feltoltese a felhobe...");
  http.begin(client, url);
  http.addHeader("Content-Type", "application/json");
  http.addHeader("apikey", SUPABASE_KEY);
  // resolution=merge-duplicates biztosítja, hogy frissítse a létező sort (upsert)
  http.addHeader("Prefer", "resolution=merge-duplicates");

  // A Supabase a tábla-szintű RLS beállításoktól függően néha máshogy kéri az Upsert-et
  // Próbáljuk meg a standard apikey alapú módot is biztosítani
  http.addHeader("apikey", SUPABASE_KEY);

  String json = "{";
  json += "\"device_id\":\"" + String(DEVICE_ID) + "\",";
  json += "\"reference_rms\":" + String((unsigned long)referenceRms) + ",";
  json += "\"background_rms\":" + String((unsigned long)backgroundRms) + ",";
  json += "\"duration_sec\":" + String(MEASUREMENT_SECONDS) + ",";
  json += "\"exchange_rate\":" + String(exchangeRate) + ",";
  json += "\"min_freq\":" + String(minFreq) + ",";
  json += "\"max_freq\":" + String(maxFreq) + ",";
  json += "\"engine_cylinders\":" + String(engineCylinders) + ",";
  json += "\"engine_strokes\":" + String(engineStrokes) + ",";
  json += "\"prop_blades\":" + String(propBlades) + ",";
  json += "\"rpm_mode\":" + String(rpmDetectionMode) + ",";
  json += "\"auto_pause_enabled\":" + String(autoPauseEnabled ? "true" : "false") + ",";
  json += "\"auto_pause_sensitivity\":" + String(autoPauseSensitivity) + ",";
  json += "\"trained_rms_0\":" + String(trainedMotorRms[0]) + ",";
  json += "\"trained_rms_1\":" + String(trainedMotorRms[1]) + ",";
  json += "\"trained_rms_2\":" + String(trainedMotorRms[2]) + ",";
  json += "\"trained_min_freq_0\":" + String(trainedMinFreq[0]) + ",";
  json += "\"trained_max_freq_0\":" + String(trainedMaxFreq[0]) + ",";
  json += "\"trained_min_freq_1\":" + String(trainedMinFreq[1]) + ",";
  json += "\"trained_max_freq_1\":" + String(trainedMaxFreq[1]) + ",";
  json += "\"trained_min_freq_2\":" + String(trainedMinFreq[2]) + ",";
  json += "\"trained_max_freq_2\":" + String(trainedMaxFreq[2]) + ",";
  json += "\"ap_ssid\":\"" + AP_SSID + "\",";
  json += "\"ap_pass\":\"" + AP_PASS + "\",";
  json += "\"admin_pass\":\"" + ADMIN_PASS + "\",";
  json += "\"fallback_ssid\":\"" + WIFI_SSID_FALLBACK + "\",";
  json += "\"fallback_pass\":\"" + WIFI_PASS_FALLBACK + "\",";
  json += "\"wifi_ssid\":\"" + current_wifi_ssid + "\",";
  
  // Fingerprint (ujjlenyomat) sorosítása
  String fpStr = "";
  for (int i = 0; i < 64; i++) {
    fpStr += String(trainedFingerprint[i], 3);
    if (i < 63) fpStr += ",";
  }
  json += "\"trained_fingerprint\":\"" + fpStr + "\",";
  
  json += "\"wifi_pass\":\"" + current_wifi_pass + "\"";
  json += "}";

  Serial.print("DEBUG: JSON csomag a felhobe: ");
  Serial.println(json);

  int httpCode = http.POST(json);
  if (httpCode > 0) Serial.printf("Sikeres szinkronizalas: %d\n", httpCode);
  http.end();
}

void sendDataToSupabase()
{
  if (dataPointCount == 0) return;
  
  cloudLastAttemptMs = millis();
  cloudLastPayloadSize = 0;
  cloudLastWifiSsid = (WiFi.status() == WL_CONNECTED) ? WiFi.SSID() : "Nincs kapcsolat";
  cloudLastLocalIp = (WiFi.status() == WL_CONNECTED) ? WiFi.localIP().toString() : "0.0.0.0";

  Serial.printf("Adatok mentése indult... (pontok: %d)\n", dataPointCount);
  
  int step = (dataPointCount > 300) ? (dataPointCount / 150) : 1;
  int samplePeriodMs = WINDOW_MS * step;

  uint32_t maxRms = 0;
  uint64_t sumRms = 0;
  for (int i = 0; i < dataPointCount; i++) {
    if (rmsHistory[i] > maxRms) maxRms = rmsHistory[i];
    sumRms += rmsHistory[i];
  }
  uint32_t avgRms = (dataPointCount > 0) ? (uint32_t)(sumRms / dataPointCount) : 0;
  
  // JSON összeállítása optimalizált méretben (downsampled, de teljes idejű)
  String json;
  json.reserve((dataPointCount / step) * 25 + 1024);
  
  json = "{";
  json += "\"device_id\":\"" + String(DEVICE_ID) + "\",";
  json += "\"mode\":\"normal\",";
  json += "\"reference_rms\":" + String((unsigned long)referenceRms) + ",";
  json += "\"background_rms\":" + String((unsigned long)backgroundRms) + ",";
  json += "\"duration_ms\":" + String(dataPointCount * WINDOW_MS) + ",";
  json += "\"sample_period_ms\":" + String(samplePeriodMs) + ",";
  json += "\"step\":" + String(step) + ",";
  json += "\"max_rms\":" + String(maxRms) + ",";
  json += "\"avg_rms\":" + String(avgRms) + ",";
  json += "\"final_remaining\":" + String(remaining, 2) + ",";
  json += "\"max_rpm\":" + String((uint32_t)maxObservedRpm) + ","; // A mérés alatt elért legnagyobb simított RPM küldése
  json += "\"pilot_number\":" + String(activePilotNumber) + ",";
  json += "\"pilot_name\":\"" + activePilotName + "\",";
  json += "\"flight_round\":\"" + activeFlightRound + "\",";
  json += "\"max_db_spl\":" + String(rmsToDbSpl(maxRms), 1) + ",";
  json += "\"avg_db_spl\":" + String(rmsToDbSpl(avgRms), 1) + ",";
  json += "\"own_model_confidence\":" + String(smoothedOwnConfidence, 2) + ",";

  bool isFallback = (WiFi.SSID() == WIFI_SSID_FALLBACK);
  json += "\"is_fallback\":" + String(isFallback ? "true" : "false") + ",";

  json += "\"curve\":[";
  for (int i = 0; i < dataPointCount; i += step) {
    json += String(rmsHistory[i]);
    if (i + step < dataPointCount) json += ",";
    if (i % 100 == 0) yield(); // Időt hagyunk a WiFi stacknek
  }
  json += "],";

  json += "\"remaining_curve\":[";
  for (int i = 0; i < dataPointCount; i += step) {
    json += String(remainingHistory[i] / 10.0f, 1);
    if (i + step < dataPointCount) json += ",";
    if (i % 100 == 0) yield();
  }
  json += "],";

  json += "\"freq_curve\":[";
  for (int i = 0; i < dataPointCount; i += step) {
    json += String((uint16_t)freqHistory[i]);
    if (i + step < dataPointCount) json += ",";
    if (i % 100 == 0) yield();
  }
  json += "],";

  json += "\"paused_curve\":[";
  for (int i = 0; i < dataPointCount; i += step) {
    json += String(pausedHistory[i] ? "1" : "0");
    if (i + step < dataPointCount) json += ",";
    if (i % 100 == 0) yield();
  }
  json += "]}";

  cloudLastPayloadSize = json.length();

  // AZONNALI HELYI MENTÉS A LITTLEFS TÁROLÓBA
  Serial.println("Mentés helyi fájlrendszerbe (/measurements.log és /last_measurement.json)...");
  saveMeasurementToLocal(json);

  // Ha manuális mentés mód van kiválasztva (uploadMode != 0)
  if (uploadMode != 0) {
    Serial.println("Manuális/Helyi mentés mód aktív (uploadMode != 0), felhős feltöltés kihagyva.");
    cloudUploadStatus = "manual_mode";
    cloudLastHttpCode = 0;
    cloudResolvedIp = "Kézi mentés mód";
    cloudUploadError = "";
    cloudResponseBody = "Cloud upload skipped (Manual / Local save mode active).";
    return;
  }

  // Ha nincs aktív WiFi kapcsolat (STA)
  if (WiFi.status() != WL_CONNECTED) {
    Serial.println("Nincs aktiv WiFi kapcsolat (STA), felhos mentes kihagyva.");
    cloudUploadStatus = "no_wifi";
    cloudLastHttpCode = 0;
    cloudResolvedIp = "Nincs WiFi (STA)";
    cloudUploadError = "Nincs aktív WiFi kapcsolat (Kliens nincs csatlakozva routerhez/hotspothoz).";
    cloudResponseBody = "";
    return;
  }

  String targetHost = "";
  cloudResolvedIp = resolveHostFromUrl(SUPABASE_URL, targetHost);
  Serial.printf("Supabase cél: %s (IP: %s)\n", targetHost.c_str(), cloudResolvedIp.c_str());

  if (uploadMode == 0 && WiFi.status() == WL_CONNECTED) {
    Serial.println("Feltöltés Supabase-be...");
    HTTPClient http;
    WiFiClientSecure client;
    client.setInsecure();
    http.begin(client, SUPABASE_URL);
    http.setTimeout(15000); // 15 másodperc időkorlát
    http.addHeader("Content-Type", "application/json");
    http.addHeader("apikey", SUPABASE_KEY);
    http.addHeader("Authorization", "Bearer " + SUPABASE_KEY);
    http.addHeader("Prefer", "return=minimal");
    int httpCode = http.POST(json);
    cloudLastHttpCode = httpCode;
    if (httpCode >= 200 && httpCode <= 299) {
      Serial.printf("Supabase válasz: %d\n", httpCode);
      cloudUploadStatus = "success";
      cloudUploadError = "";
      cloudResponseBody = http.getString();
    } else {
      String errStr = http.errorToString(httpCode);
      String respStr = "";
      if (httpCode > 0) {
        respStr = http.getString();
      }
      cloudResponseBody = respStr;
      if (respStr.length() > 0) {
        cloudUploadError = "HTTP " + String(httpCode) + " (" + errStr + ") - Válasz: " + respStr;
      } else {
        cloudUploadError = "HTTP " + String(httpCode) + " (" + errStr + ")";
      }
      Serial.printf("HTTP Hiba (%d): %s\n", httpCode, cloudUploadError.c_str());
      cloudUploadStatus = "error";
    }
    http.end();
  } else if (uploadMode != 0) {
    Serial.println("Manualis feltoltes mod aktiv, felhos mentes kihagyva.");
    cloudUploadStatus = "manual_mode";
    cloudLastHttpCode = 0;
    cloudUploadError = "";
  } else {
    Serial.println("Nincs WiFi, felhős mentés kihagyva.");
    cloudUploadStatus = "no_wifi";
    cloudLastHttpCode = 0;
    cloudUploadError = "Feltöltés közben megszakadt a WiFi kapcsolat.";
  }
}

void dumpHistory()
{
  Serial.println("--- START HISTORY ---");
  Serial.print("REF:");
  Serial.println(referenceRms);
  Serial.print("BG:");
  Serial.println(backgroundRms);
  Serial.print("POINTS:");
  Serial.println(dataPointCount);

  for (int i = 0; i < dataPointCount; i++)
  {
    Serial.print(rmsHistory[i]);
    Serial.print(",");
    Serial.println(remainingHistory[i]);
    // Egy kis késleltetés, hogy ne telítődjön a soros puffer, ha nagyon gyorsan küldünk
    if (i % 100 == 0) delay(10);
  }
  Serial.println("--- END HISTORY ---");
}

// --------------------
// I2S mikrofon
// --------------------
void setupI2S()
{
  i2s_config_t i2s_config = {};

  i2s_config.mode = (i2s_mode_t)(I2S_MODE_MASTER | I2S_MODE_RX);
  i2s_config.sample_rate = SAMPLE_RATE;
  i2s_config.bits_per_sample = I2S_BITS_PER_SAMPLE_32BIT;
  i2s_config.channel_format = I2S_CHANNEL_FMT_ONLY_LEFT;
  i2s_config.communication_format = I2S_COMM_FORMAT_STAND_I2S;
  i2s_config.intr_alloc_flags = ESP_INTR_FLAG_LEVEL1;
  i2s_config.dma_buf_count = 4;
  i2s_config.dma_buf_len = 256;
  i2s_config.use_apll = false;
  i2s_config.tx_desc_auto_clear = false;
  i2s_config.fixed_mclk = 0;

  i2s_pin_config_t pin_config = {};

  pin_config.bck_io_num = I2S_SCK;
  pin_config.ws_io_num = I2S_WS;
  pin_config.data_out_num = I2S_PIN_NO_CHANGE;
  pin_config.data_in_num = I2S_SD;

  i2s_driver_install(I2S_PORT, &i2s_config, 0, NULL);
  i2s_set_pin(I2S_PORT, &pin_config);
  i2s_zero_dma_buffer(I2S_PORT);
}

uint32_t readMicRms100ms()
{
  uint32_t countStart = buzzerChangeCount;
  int stateStart = buzzerGlobalState;
  
  size_t bytesRead = 0;
  esp_err_t result = i2s_read(
    I2S_PORT,
    samples,
    sizeof(samples),
    &bytesRead,
    100 / portTICK_PERIOD_MS
  );
  processingStartUs = micros(); 

  // Ha közben változott a buzzer állapota, vagy épp szólt, vagy a lecsengési időben (300ms) vagyunk, akkor szennyezett a minta
  if (countStart != buzzerChangeCount || stateStart != 0 || buzzerGlobalState != 0 || (millis() - lastBuzzerActiveMs < 300)) {
    micDataTainted = true;
  } else {
    micDataTainted = false;
  }

  if (result != ESP_OK || bytesRead == 0)
  {
    physicalNoiseRms = 0;
    acceptedNoiseRms = 0;
    motorRms = 0;
    return 0;
  }

  int sampleCount = bytesRead / sizeof(int32_t);

  // 1. TELJES 100 MS (1600 MINTA) FIZIKAI AKUSZTIKAI ENERGIA SZÁMÍTÁSA
  int64_t sumSamples = 0;
  for (int i = 0; i < sampleCount; i++) {
    sumSamples += (samples[i] >> 8);
  }
  int32_t meanOffset = (sampleCount > 0) ? (sumSamples / sampleCount) : 0;

  double rawSumSquares = 0;
  // Sávszűrés 100 Hz - 5000 Hz között a teljes 1600 mintára (IIR szűrővel a fizikai energiához)
  static float bp_hp_x1 = 0, bp_hp_y1 = 0, bp_lp_y1 = 0;
  double bpSumSquares = 0;

  for (int i = 0; i < sampleCount; i++) {
    int32_t s = (samples[i] >> 8) - meanOffset;
    rawSumSquares += (double)s * (double)s;

    // 100 Hz High-Pass (alacsony frekvenciás szélzaj/morajlás levágása)
    float hpOut = 0.9615f * (bp_hp_y1 + (float)s - bp_hp_x1);
    bp_hp_x1 = (float)s;
    bp_hp_y1 = hpOut;

    // 5000 Hz Low-Pass (ultrahang / digitális zaj levágása)
    float lpOut = bp_lp_y1 + 0.65f * (hpOut - bp_lp_y1);
    bp_lp_y1 = lpOut;

    bpSumSquares += (double)lpOut * (double)lpOut;
  }

  uint32_t rawRmsCalc = (sampleCount > 0) ? (uint32_t)sqrt(rawSumSquares / sampleCount) : 0;
  liveRawRms = rawRmsCalc;
  if (rawRmsCalc > livePeakRms) {
    livePeakRms = rawRmsCalc;
  } else {
    livePeakRms = (uint32_t)(livePeakRms * 0.9f + rawRmsCalc * 0.1f);
  }

  // Fizikai sávszűrt zajszint a teljes 100 ms-ból (NEM csökkentjük spectral purity alapján!)
  physicalNoiseRms = (sampleCount > 0) ? (float)sqrt(bpSumSquares / sampleCount) : 0.0f;
  if (smoothedPhysicalRms < 1.0f) smoothedPhysicalRms = physicalNoiseRms;
  else smoothedPhysicalRms = 0.8f * smoothedPhysicalRms + 0.2f * physicalNoiseRms;

  // 2. FFT VÉGREHAJTÁSA 1024 PONTRA A SPEKTRÁLIS FELISMERÉSHEZ ÉS HARMÓNIKUSOKHOZ
  computeFFT(samples, sampleCount);

  float binWidth = (float)SAMPLE_RATE / (float)FFT_SIZE; // 15.625 Hz
  int minBin = (int)((float)minFreq / binWidth);
  int maxBin = (int)((float)maxFreq / binWidth);
  if (minBin < 1) minBin = 1;
  if (maxBin > FFT_SIZE / 2) maxBin = FFT_SIZE / 2;

  static float magBuf[FFT_SIZE / 2];
  float sumMagInBand = 0;
  float maxMagInBand = 0;
  int binsInBand = 0;

  for (int i = 0; i < FFT_SIZE / 2; i++) {
    float mag = sqrt(fft_re[i] * fft_re[i] + fft_im[i] * fft_im[i]);
    magBuf[i] = mag;
    if (i >= minBin && i < maxBin) {
      sumMagInBand += mag;
      if (mag > maxMagInBand) maxMagInBand = mag;
      binsInBand++;
    }
  }

  // Spektrális tisztaság (Purity) mérőszám (Csúcs / Átlag arány)
  float avgMagInBand = (binsInBand > 0) ? (sumMagInBand / (float)binsInBand) : 1.0f;
  float purity = (avgMagInBand > 0) ? (maxMagInBand / avgMagInBand) : 1.0f;

  // 3. HARMONIKUS CSÚCSOK ÉS JELÖLTEK KERESÉSE (HPS / HARMONIC COMB)
  float maxRpmTarget = (maxRpmLimit > 0) ? (float)maxRpmLimit : 10000.0f;
  float minSearchFreq = (1000.0f * (float)propBlades) / 60.0f; // Min 1000 RPM
  float maxSearchFreq = (maxRpmTarget * (float)propBlades) / 60.0f;

  int rpmMinBin = (int)(minSearchFreq / binWidth);
  if (rpmMinBin < 2) rpmMinBin = 2;
  int rpmMaxBin = (int)(maxSearchFreq / binWidth);
  if (rpmMaxBin > (FFT_SIZE / 8)) rpmMaxBin = (FFT_SIZE / 8);
  if (rpmMaxBin <= rpmMinBin + 1) rpmMaxBin = rpmMinBin + 2;

  // Keresünk legfeljebb 2 különálló harmonikus családot
  float bestCandScore = 0; int bestCandBin = -1; float bestCandHarmSum = 0;
  float secCandScore = 0; int secCandBin = -1; float secCandHarmSum = 0;

  for (int i = rpmMinBin; i <= rpmMaxBin; i++) {
    float m1 = magBuf[i];
    if (m1 < 500.0f) continue;

    int i2 = 2 * i;
    float m2 = (i2 < FFT_SIZE / 2) ? magBuf[i2] : 0;
    if (i2 > 0 && magBuf[i2 - 1] > m2) m2 = magBuf[i2 - 1];
    if (i2 < FFT_SIZE / 2 - 1 && magBuf[i2 + 1] > m2) m2 = magBuf[i2 + 1];

    int i3 = 3 * i;
    float m3 = (i3 < FFT_SIZE / 2) ? magBuf[i3] : 0;
    if (i3 > 0 && magBuf[i3 - 1] > m3) m3 = magBuf[i3 - 1];
    if (i3 < FFT_SIZE / 2 - 1 && magBuf[i3 + 1] > m3) m3 = magBuf[i3 + 1];

    int i4 = 4 * i;
    float m4 = (i4 < FFT_SIZE / 2) ? magBuf[i4] : 0;
    if (i4 > 0 && magBuf[i4 - 1] > m4) m4 = magBuf[i4 - 1];
    if (i4 < FFT_SIZE / 2 - 1 && magBuf[i4 + 1] > m4) m4 = magBuf[i4 + 1];

    float hScore = log10(m1 + 1.0f) + 0.85f * log10(m2 + 1.0f) + 0.65f * log10(m3 + 1.0f) + 0.45f * log10(m4 + 1.0f);
    float hSum = m1 + m2 + m3 + m4;

    if (hScore > bestCandScore) {
      if (bestCandBin > 0 && abs(i - bestCandBin) > 3) {
        secCandScore = bestCandScore;
        secCandBin = bestCandBin;
        secCandHarmSum = bestCandHarmSum;
      }
      bestCandScore = hScore;
      bestCandBin = i;
      bestCandHarmSum = hSum;
    } else if (hScore > secCandScore && bestCandBin > 0 && abs(i - bestCandBin) > 3) {
      secCandScore = hScore;
      secCandBin = i;
      secCandHarmSum = hSum;
    }
  }

  // 4. FOLYAMATOS SAJÁT MODELL KÖVETÉS (OWN MODEL TRACKING)
  float detectedRpm = 0;
  float detectedBpf = 0;

  if (bestCandBin > 0 && bestCandScore > 2.0f && physicalNoiseRms > (float)backgroundRms * 1.2f) {
    float peakIdx = (float)bestCandBin;
    if (bestCandBin > 1 && bestCandBin < (FFT_SIZE / 2 - 1)) {
      float a = magBuf[bestCandBin - 1], b = magBuf[bestCandBin], c = magBuf[bestCandBin + 1];
      float denom = a - 2.0f * b + c;
      if (abs(denom) > 0.001f) peakIdx += 0.5f * (a - c) / denom;
    }
    detectedBpf = peakIdx * binWidth;
    detectedRpm = (detectedBpf * 60.0f) / (float)propBlades;
    if (detectedRpm < 800.0f) detectedRpm = 800.0f;
    if (detectedRpm > maxRpmTarget) detectedRpm = maxRpmTarget;
  }

  if (detectedRpm >= 800.0f) {
    if (!ownTrack.active) {
      // Új track indítása
      ownTrack.active = true;
      ownTrack.currentRpm = detectedRpm;
      ownTrack.predictedRpm = detectedRpm;
      ownTrack.bpf = detectedBpf;
      ownTrack.confidence = 0.85f;
      ownTrack.consecutiveHits = 1;
      ownTrack.consecutiveMisses = 0;
      ownTrack.lastSeenMs = millis();
      ownTrack.harmonicSum = bestCandHarmSum;
    } else {
      // Meglévő track követése tehetetlenségi ellenőrzéssel (műrepülő dinamikához hangolva)
      float allowedDelta = 2500.0f + (ownTrack.consecutiveMisses * 500.0f);
      if (abs(detectedRpm - ownTrack.predictedRpm) <= allowedDelta) {
        ownTrack.currentRpm = 0.75f * ownTrack.currentRpm + 0.25f * detectedRpm;
        ownTrack.predictedRpm = ownTrack.currentRpm;
        ownTrack.bpf = (ownTrack.currentRpm * (float)propBlades) / 60.0f;
        ownTrack.confidence = min(1.0f, ownTrack.confidence + 0.08f);
        ownTrack.consecutiveHits++;
        ownTrack.consecutiveMisses = 0;
        ownTrack.lastSeenMs = millis();
        ownTrack.harmonicSum = bestCandHarmSum;
      } else {
        // Hirtelen gázadás / fordulatszám-ugrás kezelése: ha az ugrás tartós (>= 2 ablak), gyorsan átállunk rá
        ownTrack.consecutiveMisses++;
        if (ownTrack.consecutiveMisses >= 2) {
          ownTrack.currentRpm = 0.6f * ownTrack.currentRpm + 0.4f * detectedRpm;
          ownTrack.predictedRpm = detectedRpm;
          ownTrack.bpf = detectedBpf;
          ownTrack.confidence = 0.80f;
          ownTrack.consecutiveHits = 1;
          ownTrack.consecutiveMisses = 0;
          ownTrack.lastSeenMs = millis();
          ownTrack.harmonicSum = bestCandHarmSum;
        } else {
          ownTrack.consecutiveHits = 0;
          ownTrack.confidence = max(0.2f, ownTrack.confidence - 0.05f);
        }
      }
    }
  } else {
    ownTrack.consecutiveMisses++;
    ownTrack.confidence = max(0.1f, ownTrack.confidence - 0.05f);
    if (ownTrack.consecutiveMisses > 30) ownTrack.active = false;
  }

  // 5. IDEGEN MODELL FELISMERÉSE (FOREIGN MODEL DETECTION)
  // Csak akkor vizsgáljuk, ha az idegen modell szűrés be van kapcsolva (autoPauseEnabled)
  if (autoPauseEnabled && secCandBin > 0 && secCandScore > 2.5f && ownTrack.active) {
    float secBpf = secCandBin * binWidth;
    float secRpm = (secBpf * 60.0f) / (float)propBlades;
    if (abs(secRpm - ownTrack.currentRpm) > (ownTrack.currentRpm * 0.20f)) {
      foreignTrack.active = true;
      foreignTrack.currentRpm = 0.8f * foreignTrack.currentRpm + 0.2f * secRpm;
      foreignTrack.bpf = secBpf;
      foreignTrack.consecutiveHits++;
      foreignTrack.consecutiveMisses = 0;
      foreignTrack.harmonicSum = secCandHarmSum;
      foreignTrack.lastSeenMs = millis();
      if (foreignTrack.consecutiveHits >= 3) {
        foreignModelDetected = true;
        foreignModelConfidence = min(1.0f, foreignModelConfidence + 0.15f);
      }
    } else {
      foreignTrack.consecutiveMisses++;
      if (foreignTrack.consecutiveMisses > 10) {
        foreignTrack.active = false;
        foreignModelDetected = false;
        foreignModelConfidence = max(0.0f, foreignModelConfidence - 0.1f);
      }
    }
  } else {
    foreignTrack.consecutiveMisses++;
    if (foreignTrack.consecutiveMisses > 10 || !autoPauseEnabled) {
      foreignTrack.active = false;
      foreignModelDetected = false;
      foreignModelConfidence = autoPauseEnabled ? max(0.0f, foreignModelConfidence - 0.1f) : 0.0f;
    }
  }

  // 6. OWN MODEL CONFIDENCE ÉS AKUSZTIKAI ENERGIA ELFOGADÁS
  float purityFactor = constrain((purity - 1.2f) / 3.5f, 0.3f, 1.0f);
  ownModelConfidence = ownTrack.active ? (ownTrack.confidence * 0.7f + purityFactor * 0.3f) : 0.50f;
  ownModelConfidence = constrain(ownModelConfidence, 0.1f, 1.0f);
  smoothedOwnConfidence = 0.7f * smoothedOwnConfidence + 0.3f * ownModelConfidence;

  // ENERGIA ELFOGADÁS:
  // Ha az idegen modell szűrés (autoPauseEnabled) KI van kapcsolva (alapértelmezett, 1 modell repül):
  // A gép saját hangja (bármilyen fordulatszámon, gázadáskor és repülési iránynál) 100%-ban elfogadásra kerül!
  // Nincs mesterséges csillapítás és nincs idegen modellnek minősítés.
  if (!autoPauseEnabled) {
    foreignTrack.active = false;
    foreignModelDetected = false;
    foreignModelConfidence = 0.0f;
    ownEnergyRatio = 1.0f;
    acceptedNoiseRms = physicalNoiseRms;
  } else {
    // Ha be van kapcsolva az idegen modell szűrés (több modell a légtérben):
    if (foreignModelDetected && foreignTrack.harmonicSum > 10.0f && ownTrack.harmonicSum > 5.0f) {
      ownEnergyRatio = (ownTrack.harmonicSum + 10.0f) / (ownTrack.harmonicSum + foreignTrack.harmonicSum + 20.0f);
      ownEnergyRatio = constrain(ownEnergyRatio, 0.2f, 1.0f);
      acceptedNoiseRms = physicalNoiseRms * ownEnergyRatio;
    } else {
      ownEnergyRatio = 1.0f;
      acceptedNoiseRms = physicalNoiseRms;
    }
  }

  if (smoothedAcceptedRms < 1.0f) smoothedAcceptedRms = acceptedNoiseRms;
  else smoothedAcceptedRms = 0.8f * smoothedAcceptedRms + 0.2f * acceptedNoiseRms;

  motorRms = acceptedNoiseRms;
  smoothedMotorRms = smoothedAcceptedRms;

  if (ownTrack.active && ownTrack.currentRpm >= 800.0f) {
    currentRpm = ownTrack.currentRpm;
    currentPeakFreq = ownTrack.bpf;
    if (smoothedRpm < 100.0f) smoothedRpm = currentRpm;
    else smoothedRpm = 0.8f * smoothedRpm + 0.2f * currentRpm;
    if (smoothedRpm > maxObservedRpm) maxObservedRpm = smoothedRpm;
  } else {
    currentRpm = 0;
    currentPeakFreq = 0;
    smoothedRpm = 0.85f * smoothedRpm;
  }

  return rawRmsCalc;
}

// --------------------
// Mérés
// --------------------
void startMeasurement()
{
  // 1. Az aktuális méréshez tartozó pilóta adatok rögzítése
  activePilotNumber = currentPilotNumber;
  activePilotName = currentPilotName;
  activeFlightRound = currentFlightRound;

  // 2. Ha az automatikus sorszámnövelés aktív, előkészítjük a következő mérés sorszámát
  if (autoIncrementPilot) {
    currentPilotNumber++;
    prefs.putUInt("pltNum", currentPilotNumber);
    if (currentPilotName.startsWith("Pilot #") || currentPilotName == "" || currentPilotName == ("Pilot #" + String(activePilotNumber))) {
      currentPilotName = "Pilot #" + String(currentPilotNumber);
      prefs.putString("pltName", currentPilotName);
    }
    configNeedsPush = true;
    Serial.printf("Auto-increment: Aktiv meres=#%d (%s), Kovetkezo sorszam=#%d (%s)\n",
                  activePilotNumber, activePilotName.c_str(),
                  currentPilotNumber, currentPilotName.c_str());
  } else {
    Serial.printf("Manual mode: Aktiv meres=#%d (%s)\n",
                  activePilotNumber, activePilotName.c_str());
  }

  // Először inicializálunk mindent
  remaining = COUNTER_FULL;
  dataPointCount = 0;
  smoothedRms = 0;
  motorRms = 0;
  smoothedMotorRms = 0;
  physicalNoiseRms = 0;
  smoothedPhysicalRms = 0;
  acceptedNoiseRms = 0;
  smoothedAcceptedRms = 0;
  currentRpm = 0;
  smoothedRpm = 0;
  maxObservedRpm = 0;
  currentPeakFreq = 0;
  totalWindows = 0;
  paused = false;
  pauseReason = "";
  autoPausedBySystem = false;
  waitingForAck = false;
  cloudUploadStatus = "idle";
  cloudUploadError = "";
  cloudResponseBody = "";
  lastStateChangeMs = millis();
  
  // Track és Modellfelismerési állapotok alaphelyzetbe állítása
  ownTrack.active = false;
  ownTrack.currentRpm = 0;
  ownTrack.predictedRpm = 0;
  ownTrack.bpf = 0;
  ownTrack.confidence = 0.85f;
  ownTrack.consecutiveHits = 0;
  ownTrack.consecutiveMisses = 0;
  ownTrack.harmonicSum = 0;

  foreignTrack.active = false;
  foreignTrack.currentRpm = 0;
  foreignTrack.bpf = 0;
  foreignTrack.consecutiveHits = 0;
  foreignTrack.consecutiveMisses = 0;
  foreignTrack.harmonicSum = 0;
  foreignModelDetected = false;
  foreignModelConfidence = 0.0f;

  ownModelConfidence = 0.85f;
  smoothedOwnConfidence = 0.85f;
  ownEnergyRatio = 1.0f;

  learnedProfile.ready = false;
  learnedProfile.windowCount = 0;
  learnedProfile.sumRpm = 0;
  learnedProfile.minRpm = 10000.0f;
  learnedProfile.maxRpm = 0;
  learnedProfile.avgRpm = 0;
  learnedProfile.avgBpf = 0;

  // Session ujjlenyomat alaphelyzetbe állítása
  sessionFingerprintReady = false;
  sessionFingerprintCount = 0;
  for(int i=0; i<64; i++) {
    sessionFingerprint[i] = 0;
    sessionFingerprintSum[i] = 0;
  }
  
  // 10 másodperces csúszóablak inicializálása
  noiseHistoryCount = 0;
  noiseHistoryIdx = 0;
  for(int i=0; i<100; i++) {
    noiseHistory10s[i] = 0;
  }
  
  // Azonnal futóra állítjuk, hogy a webes felület rögtön lássa az indulást
  running = true;
  startTriggered = true; // A loop fogja lejátszani az animációt nem-blokkoló módon a web felé
  
  Serial.println("MERES INDITVA (Web/Gomb)");
}

void stopMeasurement()
{
  running = false;
  paused = false;
  pauseReason = "";
  autoPausedBySystem = false;
  waitingForAck = true;
  lastStateChangeMs = millis();

  Serial.println("MERES LEALLITVA");
  
  // Adjunk egy kis időt (50ms), hogy a mérés utolsó ablaka lefusson sípolás nélkül
  delay(50);
  stopBeep();

  // Végső érték kényszerítése kijelzésre
  showRemainingValue();

  // Adatok feltöltése a mérés végén - ÁTMOZGATVA A LOOP-BA, HOGY NE FAGYASSZA LE A GOMBOT
  // sendDataToSupabase();
}

// --- Kijelzési logika helper ---
void updateIndicatorDisplay(float ratio)
{
    uint8_t segments = 0;
    static unsigned long lastBlinkMs = 0;
    static bool blinkState = false;

    if (ratio >= 1.0f) {
       if (ratio < 1.1f) segments = SEG_G;
       else if (ratio < 1.2f) segments = SEG_G | SEG_F | SEG_B;
       else if (ratio < 1.5f) segments = SEG_F | SEG_B | SEG_A;
       else if (ratio < 1.8f) segments = SEG_F | SEG_B | SEG_A | SEG_G;
       else {
          if (millis() - lastBlinkMs > 200) {
             lastBlinkMs = millis();
             blinkState = !blinkState;
          }
          if (blinkState) segments = SEG_F | SEG_B | SEG_A;
          else segments = 0;
       }
    } else {
       if (ratio > 0.9f) segments = SEG_G | SEG_E | SEG_C | SEG_D;
       else if (ratio > 0.8f) segments = SEG_E | SEG_C | SEG_D;
       else if (ratio > 0.5f) segments = SEG_E | SEG_C;
       else if (ratio > 0.2f) segments = SEG_D;
       else segments = SEG_D;
    }
    sendToDisplay(segments);
}

void updateMeasurement()
{
  if (!running || startTriggered) return;

  uint32_t rms = readMicRms100ms();
  
  // Ha a mintavétel alatt sípolás történt (pl. most indult/állt meg),
  // akkor eldobjuk ezt az ablakot, hogy a síp hangja ne triggereljen szünetet vagy pontvesztést.
  if (micDataTainted) return;

  // Ha türelmi idő alatt vagyunk (pl. indulás vagy szünetből visszatérés után),
  // csökkentjük a számlálót, és nem engedünk azonnali visszaugrást szünetbe.
  if (resumeGraceWindows > 0) {
    resumeGraceWindows--;
  }

  // 8 másodperces (80 ablak) tanulási fázis a mérés elején
  if (dataPointCount < 80 && physicalNoiseRms > (float)backgroundRms * 1.5f) {
    learnedProfile.windowCount++;
    learnedProfile.sumRpm += currentRpm;
    if (currentRpm > 800.0f) {
      if (currentRpm < learnedProfile.minRpm) learnedProfile.minRpm = currentRpm;
      if (currentRpm > learnedProfile.maxRpm) learnedProfile.maxRpm = currentRpm;
    }
    if (dataPointCount == 79) {
      learnedProfile.ready = true;
      learnedProfile.avgRpm = (learnedProfile.windowCount > 0) ? (learnedProfile.sumRpm / (float)learnedProfile.windowCount) : 0;
      learnedProfile.avgBpf = (learnedProfile.avgRpm * (float)propBlades) / 60.0f;
      Serial.printf("[LEARNING] 8s Saját modell profil rögzítve! Avg RPM: %.0f, BPF: %.1f Hz\n", learnedProfile.avgRpm, learnedProfile.avgBpf);
    }
  }

  // 10 másodperces (100 ablak) csúszóablak frissítése a hirtelen zajhoz
  noiseHistory10s[noiseHistoryIdx] = acceptedNoiseRms;
  noiseHistoryIdx = (noiseHistoryIdx + 1) % 100;
  if (noiseHistoryCount < 100) {
    noiseHistoryCount++;
  }

  // 5. pont: Dinamikus környezeti zajfigyelés 10 másodperces (100 ablak) referencia alapján
  // FONTOS: A modell saját gázadása, fordulatszám-emelkedése vagy manővere NEM környezeti zaj!
  // Csak akkor tekintjük környezeti zavaró zajcsúcsnak (köhögés a mikrofonba, mechanikai ütés),
  // ha extrém pillanatnyi csúcsfaktor van (Crest Factor > 7.5) és nincs motorhang/légcsavarhang,
  // vagy ha extrém nem-motor jellegű impulzus történik.
  float crestFactor = (physicalNoiseRms > 10.0f) ? ((float)livePeakRms / physicalNoiseRms) : 1.0f;
  bool isModelEngineSound = (ownTrack.active || currentRpm >= 800.0f || (crestFactor < 5.0f && physicalNoiseRms > (float)backgroundRms * 1.5f));

  if (running && noisePauseMultiplier > 0.5f && noiseHistoryCount >= 100 && resumeGraceWindows == 0 && !isModelEngineSound) {
      float min10s = 1e9f;
      float max10s = 0.0f;
      float sum10s = 0.0f;
      for (int i = 0; i < 100; i++) {
          float v = noiseHistory10s[i];
          if (v < min10s) min10s = v;
          if (v > max10s) max10s = v;
          sum10s += v;
      }
      float avg10s = sum10s / 100.0f;
      float spread10s = max10s - min10s;
      if (spread10s < avg10s * 0.1f) {
          spread10s = avg10s * 0.1f;
      }

      // Csak akkor vizsgáljuk, ha nem motorhang és extrém impulzuszaj (pl. köhögés/ütés) van jelen
      if (avg10s > 30.0f && crestFactor > 6.0f) {
          if (!paused) {
              float delta = acceptedNoiseRms - avg10s;
              if (delta > (spread10s * noisePauseMultiplier) && acceptedNoiseRms > (avg10s * 1.5f)) {
                  float factor = (spread10s > 0) ? (delta / spread10s) : (acceptedNoiseRms / (avg10s > 0 ? avg10s : 1));
                  Serial.printf("NOISE-PAUSE (10s): Kornyezeti zavaro zajcsucs (Crest: %.1f, %.1fx ingadozas) -> SZUNET\n", crestFactor, factor);
                  paused = true;
                  autoPausedBySystem = true;
                  pauseReason = "Sudden Env Noise (Crest=" + String(crestFactor, 1) + ")";
                  lastStateChangeMs = millis();
                  stopBeep();
              }
          } else if (autoPausedBySystem) {
              // Ha a zavaró környezeti csúcs megszűnt, folytatjuk
              if (acceptedNoiseRms <= (avg10s + spread10s * 1.2f) && crestFactor < 5.0f) {
                  Serial.println("NOISE-PAUSE (10s): Kornyezeti zajcsucs megszunt -> FOLYTATAS");
                  paused = false;
                  pauseReason = "";
                  autoPausedBySystem = false;
                  lastStateChangeMs = millis();
                  startBeep();
                  resumeGraceWindows = 20;
              }
          }
      }
  }

  // Auto-Stop figyelés: Ha a mérés fut és a zajszint 30 másodpercig (300 ablak) az autoStopDb alá esik
  if (autoStartStopEnabled && !paused && resumeGraceWindows == 0) {
    float curDb = rmsToDbSpl(smoothedAcceptedRms);
    if (curDb < autoStopDb) {
      autoQuietWindows++;
      if (autoQuietWindows >= 300) { // 30.0 mp
        Serial.printf("AUTO-STOP: Zajszint 30 mp-ig %.1f dB (< %.1f dB) -> Leallitas\n", curDb, autoStopDb);
        autoQuietWindows = 0;
        stopMeasurement();
        return;
      }
    } else {
      autoQuietWindows = 0;
    }
  }

  // Simítás (szünet alatt is)
  if (smoothedRms < 1.0f)
  {
    smoothedRms = (float)rms;
    smoothedMotorRms = acceptedNoiseRms;
  }
  else
  {
    smoothedRms = 0.8f * smoothedRms + 0.2f * (float)rms;
    smoothedMotorRms = 0.8f * smoothedMotorRms + 0.2f * acceptedNoiseRms;
  }

  // Adat mentése a történetbe a grafikonhoz (SIMITOTT ELFOGADOTT ERTEKET MENTUNK)
  if (dataPointCount < MAX_DATA_POINTS)
  {
    rmsHistory[dataPointCount] = (uint32_t)smoothedMotorRms;
    freqHistory[dataPointCount] = currentPeakFreq;

    float r = remaining;
    if (r < 0) r = 0;
    if (r > 10.0f) r = 10.0f;
    remainingHistory[dataPointCount] = (uint8_t)(r * 10.0f);
    
    // Szünet állapot mentése a történetbe
    pausedHistory[dataPointCount] = paused ? 1 : 0;

    dataPointCount++;
  }

  // Auto-Pause logika (Idegen modell felismerés kettős harmónikus követővel)
  // Csak akkor aktív, ha a felhasználó bekapcsolta az idegen modell szűrést (autoPauseEnabled == true)
  if (autoPauseEnabled && resumeGraceWindows == 0 && (millis() - lastAutoPauseTriggerMs > 2000)) {
    float reqConf = 0.35f + (1.0f - autoPauseSensitivity) * 0.35f;
    if (foreignModelDetected && foreignTrack.active && foreignModelConfidence >= reqConf) {
      if (!paused) {
        Serial.printf("AUTO-PAUSE: Idegen modell eszlelve a legterben (RPM: %.0f, Conf: %.0f%%) -> SZUNET\n",
                      foreignTrack.currentRpm, foreignModelConfidence * 100.0f);
        paused = true;
        autoPausedBySystem = true;
        pauseReason = "Foreign Model (" + String((int)foreignTrack.currentRpm) + " RPM)";
        lastAutoPauseTriggerMs = millis();
        stopBeep();
      }
    } else if (paused && autoPausedBySystem && (!foreignModelDetected || !foreignTrack.active || foreignModelConfidence < reqConf * 0.7f)) {
      Serial.println("AUTO-PAUSE: Idegen modell elhagyta a legteret -> FOLYTATAS");
      paused = false;
      pauseReason = "";
      autoPausedBySystem = false;
      lastAutoPauseTriggerMs = millis();
      startBeep();
      resumeGraceWindows = 20;
    }
  }

  if (paused) {
    // Villogó kijelző szünet alatt
    static unsigned long lastBlink = 0;
    static bool blinkOn = true;
    if (millis() - lastBlink > 500) {
      lastBlink = millis();
      blinkOn = !blinkOn;
    }
    if (blinkOn) { if (!manualPinControl) showP(); }
    else { if (!manualPinControl) sendToDisplay(0); }

    return; // Szünetben nem számolunk tovább pontot és nem növeljük az időt
  }

  totalWindows++;

  // Alapzaj kivonása a számításból
  float effectiveRms = smoothedMotorRms - backgroundRms;
  if (effectiveRms < 0) effectiveRms = 0;

  // 2. Szakaszonkénti interpoláció (Görbe alapú mérés)
  float ratio = 0;
  int countTrained = 0;
  for (int i = 0; i < 3; i++) if (trainedMotorRms[i] > 0) countTrained++;

  if (countTrained >= 2) {
    // Keressük meg a két szomszédos pontot az interpolációhoz
    // Először gyűjtsük össze az érvényes pontokat (EffRms, TargetRatio)
    float x[3], y[3];
    int n = 0;
    for (int i = 0; i < 3; i++) {
      if (trainedMotorRms[i] > 0) {
        float eff = trainedMotorRms[i] - (float)backgroundRms;
        if (eff < 1.0f) eff = 1.0f;
        x[n] = log(eff);
        float tr = (10.0f - targetScores[i]) / 10.0f;
        if (tr < 0.0001f) tr = 0.0001f;
        y[n] = log(tr);
        n++;
      }
    }
    // Rendezés RMS szerint (buborék, mert csak 3 elem)
    for (int i = 0; i < n - 1; i++) {
      for (int j = 0; j < n - i - 1; j++) {
        if (x[j] > x[j+1]) {
          float tx = x[j]; x[j] = x[j+1]; x[j+1] = tx;
          float ty = y[j]; y[j] = y[j+1]; y[j+1] = ty;
        }
      }
    }

    float curX = log(effectiveRms > 1.0f ? effectiveRms : 1.0f);
    if (curX <= x[0]) {
      // Extrapoláció lefelé az első szakasz meredekségével
      float k = (y[1] - y[0]) / (x[1] - x[0]);
      ratio = exp(y[0] + k * (curX - x[0]));
    } else if (curX >= x[n-1]) {
      // Extrapoláció felfelé az utolsó szakasz meredekségével
      float k = (y[n-1] - y[n-2]) / (x[n-1] - x[n-2]);
      ratio = exp(y[n-1] + k * (curX - x[n-1]));
    } else {
      // Interpoláció két pont között
      for (int i = 0; i < n - 1; i++) {
        if (curX >= x[i] && curX <= x[i+1]) {
          float k = (y[i+1] - y[i]) / (x[i+1] - x[i]);
          ratio = exp(y[i] + k * (curX - x[i]));
          break;
        }
      }
    }
  } else {
    // Klasszikus (lineáris dB) számítás, ha nincs elég tanított pont
    float effectiveRef = (float)referenceRms - (float)backgroundRms;
    if (effectiveRef < 1.0f) effectiveRef = 1.0f;
    if (effectiveRms > 0) {
       float db_diff = 20.0f * log10(effectiveRms / effectiveRef);
       ratio = pow(2.0f, db_diff / exchangeRate);
    }
  }

  if (ratio < 0) ratio = 0;
  if (effectiveRms <= 0) ratio = 0; // Biztonsági csend-kezelés

  float dt = WINDOW_MS / 1000.0f;

  // BIZTONSÁGI KORLÁT: A mérés hossza nem lehet túl kicsi
  float mSec = MEASUREMENT_SECONDS;
  if (mSec < 10.0f) mSec = 10.0f;

  // Ha ratio = 1, akkor a teljes idő alatt fogy le 10-ről 0-ra.
  float drain = ratio * (COUNTER_FULL / mSec) * dt;

  // BIZTONSÁGI KORLÁTOK
  // 1. Ne vonjunk le pontot az első 1 másodpercben (sípolás és inicializálási védelem)
  if (totalWindows < 10) drain = 0;
  
  // 2. Szüneteltetés utáni védelem
  if (resumeGraceWindows > 0) {
    drain = 0;
    resumeGraceWindows--;
  }
  
  // 3. Maximum levonás ablakonként (0.1 pont / 100ms -> max 1 pont / mp)
  // Ez megakadályozza a pillanatnyi zajok (pl. koppanás) miatti hirtelen lenullázódást.
  if (drain > 0.1f) drain = 0.1f;

  remaining -= drain;

  if (remaining < 0)
  {
    remaining = 0;
  }

  // Időalapú biztonsági leállítás
  unsigned long elapsedMs = millis() - measurementStartMs;
  bool timeLimitReached = (elapsedMs >= (unsigned long)(MEASUREMENT_SECONDS * 1000));

  // --- Kijelzési logika ---
  bool showCountdown = true;
  if (showNoiseIndicator) {
     // Speciális mód: 30 másodpercenként 10 mp countdown, egyébként zajszint
     unsigned long cycleMs = elapsedMs % 40000; 
     if (cycleMs < 30000) showCountdown = false;
  }

  if (showCountdown) {
    showRemainingValue();
  } else {
    // Zajszint indikátor mód
    float effRms = smoothedRms - (float)backgroundRms;
    if (effRms < 0) effRms = 0;
    float effRef = (float)referenceRms - (float)backgroundRms;
    if (effRef < 1.0f) effRef = 1.0f;
    float ratio = effRms / effRef;
    updateIndicatorDisplay(ratio);
  }

  Serial.print(" RMS=");
  Serial.print(rms);
  Serial.print("  simitott=");
  Serial.print((uint32_t)smoothedRms);
  Serial.print("  ratio=");
  Serial.print(ratio, 3);
  Serial.print("  remaining=");
  Serial.println(remaining, 3);

  if (remaining <= 0.0f || timeLimitReached)
  {
    running = false;
    waitingForAck = true;

    if (timeLimitReached) {
      Serial.println("MERES VEGE: IDOKORLAT ELERVE");
    } else {
      Serial.println("MERES VEGE: 0 ELERVE");
    }

    // Kényszerítjük a végső érték kijelzését
    showRemainingValue();

    endBeep();
    // ITT BIZTOSAN NEM HIVUNK SEMMIT, AMI TOROLNE A KIJELZOT

    // Adatok feltöltése a mérés végén - ÁTMOZGATVA A LOOP-BA
    // sendDataToSupabase();
  }
  
  unsigned long procUs = micros() - processingStartUs;
  cpuLoad = (uint8_t)(procUs / 1000);
}

// --------------------
// Gomb esemény
// --------------------
void handleButton()
{
  if (!hasPhysicalButton) return;
  bool reading = digitalRead(PIN_BUTTON);

  if (reading != lastButtonReading)
  {
    lastDebounceMs = millis();
    lastButtonReading = reading;
  }

  if ((millis() - lastDebounceMs) > DEBOUNCE_MS)
  {
    if (reading != lastButtonStable)
    {
      lastButtonStable = reading;

      if (lastButtonStable == LOW)
      {
        buttonPressedMs = millis();
        longPressHandled = false;
        clickCount++;
      }
      else
      {
        unsigned long pressTime = millis() - buttonPressedMs;
        lastReleaseMs = millis();

        if (longPressHandled)
        {
          clickCount = 0;
        }
      }
    }
  }

  if (lastButtonStable == LOW && !longPressHandled)
  {
    if ((millis() - buttonPressedMs) >= LONG_PRESS_MS)
    {
      longPressHandled = true;
      clickCount = 0;

      if (running)
      {
        stopMeasurement();
      }
    }
  }

  // Klikkek feldolgozása, ha telt el elég idő a legutóbbi felengedés óta
  if (lastButtonStable == HIGH && clickCount > 0)
  {
    if ((millis() - lastReleaseMs) > DOUBLE_CLICK_MS)
    {
      if (clickCount == 1)
      {
        // PRIORITÁS: Ha nem fut aktív mérés, akkor minden más állapotból (Ack, Stats, Idle)
        // azonnal indítjuk az új mérést.
        if (!running)
        {
          waitingForAck = false;
          lastStateChangeMs = millis();
          startMeasurement();
        }
        else 
        {
          // Ha fut a mérés, akkor a gomb szüneteltet / folytat
          paused = !paused;
          autoPausedBySystem = false;
          if (paused) {
            pauseReason = "Physical Button (GPIO 13)";
            delay(50);
            stopBeep();
          }
          else {
            pauseReason = "";
            startBeep();
            resumeGraceWindows = 10;
          }
        }
      }
      else if (clickCount >= 2)
      {
        if (running)
        {
          stopMeasurement();
        }
      }
      clickCount = 0;
    }
  }
}

// --------------------
// Diagnosztika: reset-ok / memoria / tapfeszultseg
// --------------------
const char* resetReasonStr(esp_reset_reason_t r)
{
  switch (r) {
    case ESP_RST_POWERON:   return "POWERON (normal bekapcsolas)";
    case ESP_RST_EXT:       return "EXT (kulso reset lab)";
    case ESP_RST_SW:        return "SW (szoftveres ujrainditas)";
    case ESP_RST_PANIC:     return "PANIC (crash / kivetel!)";
    case ESP_RST_INT_WDT:   return "INT_WDT (watchdog)";
    case ESP_RST_TASK_WDT:  return "TASK_WDT (watchdog)";
    case ESP_RST_WDT:       return "WDT (watchdog)";
    case ESP_RST_DEEPSLEEP: return "DEEPSLEEP";
    case ESP_RST_BROWNOUT:  return "BROWNOUT (tapfeszultseg beesett!)";
    case ESP_RST_SDIO:      return "SDIO";
    default:                return "UNKNOWN";
  }
}

void logDiagnostics(const char* tag)
{
  int mv = -1;
#if VSENSE_PIN
  // analogReadMilliVolts kalibralt mV-t ad; az osztot itt szorozzuk vissza.
  mv = (int)(analogReadMilliVolts(VSENSE_PIN) * VSENSE_DIVIDER);
#endif
  
  size_t psram_size = 0;
  size_t free_psram = 0;
#ifdef BOARD_HAS_PSRAM
  psram_size = ESP.getPsramSize();
  free_psram = ESP.getFreePsram();
#endif

  Serial.printf("[DIAG %s] t=%lums heap=%u psram=%u/%u cpu=%u%% wifi_sta=%d ap_clients=%d ap_ip=%s",
                tag, millis(), (unsigned)ESP.getFreeHeap(), (unsigned)free_psram, (unsigned)psram_size, (unsigned)cpuLoad, 
                (int)WiFi.status(), (int)WiFi.softAPgetStationNum(), WiFi.softAPIP().toString().c_str());
  if (mv >= 0) Serial.printf(" Vsense=%dmV", mv);
  Serial.println();
}

// ESP-NOW Kezelés (Távirányítóhoz)
// Nincs párosítás (pairing/handshake) - a távirányító broadcastban küld,
// mi pedig unicastban nyugtázzuk az életjelét, hogy meg tudja találni a
// rádiócsatornánkat. A peer csatornája mindig 0 (= aktuális csatorna),
// így a LAN-ra csatlakozás miatti csatornaváltás nem hagy elavult peert.
bool addOrUpdatePeer(const uint8_t *mac, uint8_t channel) {
  esp_now_peer_info_t peerInfo = {};
  memcpy(peerInfo.peer_addr, mac, 6);
  peerInfo.channel = channel;
  peerInfo.encrypt = false;

  if (esp_now_is_peer_exist(mac)) {
    esp_err_t err = esp_now_mod_peer(&peerInfo);
    if (err == ESP_OK) {
      Serial.printf("[ESP-NOW] Peer modositva (%02X:%02X:%02X:%02X:%02X:%02X, Ch: %d): OK\n",
                    mac[0], mac[1], mac[2], mac[3], mac[4], mac[5], channel);
      return true;
    } else {
      Serial.printf("[ESP-NOW] Peer modositasa sikertelen (%02X:%02X:%02X:%02X:%02X:%02X, Ch: %d): err=%d (0x%X)\n",
                    mac[0], mac[1], mac[2], mac[3], mac[4], mac[5], channel, err, err);
      esp_now_del_peer(mac);
    }
  }

  esp_err_t err = esp_now_add_peer(&peerInfo);
  if (err == ESP_OK) {
    Serial.printf("[ESP-NOW] Peer hozzaadva (%02X:%02X:%02X:%02X:%02X:%02X, Ch: %d): OK (ESP_OK)\n",
                  mac[0], mac[1], mac[2], mac[3], mac[4], mac[5], channel);
    return true;
  } else {
    const char *errStr = "ISMERETLEN HIBA";
    if (err == ESP_ERR_ESPNOW_NOT_INIT) errStr = "ESP_ERR_ESPNOW_NOT_INIT";
    else if (err == ESP_ERR_ESPNOW_ARG) errStr = "ESP_ERR_ESPNOW_ARG";
    else if (err == ESP_ERR_ESPNOW_FULL) errStr = "ESP_ERR_ESPNOW_FULL";
    else if (err == ESP_ERR_ESPNOW_NO_MEM) errStr = "ESP_ERR_ESPNOW_NO_MEM";
    else if (err == ESP_ERR_ESPNOW_EXIST) errStr = "ESP_ERR_ESPNOW_EXIST";
    Serial.printf("[ESP-NOW] Peer hozzaadas HIBA (%02X:%02X:%02X:%02X:%02X:%02X, Ch: %d): %s (0x%X)\n",
                  mac[0], mac[1], mac[2], mac[3], mac[4], mac[5], channel, errStr, err);
    return false;
  }
}

// FIGYELEM: ez a callback a WiFi taszkban fut. Itt TILOS blokkolni
// (delay, NVS írás, kijelző, hangjelzés) - amíg ez a függvény fut, a rádió
// nem dolgozza fel a bejövő csomagokat. Ezért csak flaget állítunk, a
// tényleges munkát a loop() végzi (handleRemoteCommand()).
void onEspNowDataRecv(const esp_now_recv_info_t *recv_info, const uint8_t *incomingData, int len) {
  if (len < 1 || recv_info == nullptr) return;
  if (!espNowEnabled) return;

  char cmd = (char)incomingData[0];
  // A 2. bájt a sorszám (duplikátumszűréshez). Régebbi, 1 bájtos
  // csomagoknál 0, ekkor nincs szűrés.
  uint8_t seq = (len >= 2) ? incomingData[1] : 0;
  const uint8_t *src_addr = recv_info->src_addr;

  // Életjel ('H' -> 'h'). Ez teszi lehetővé, hogy a távirányító megtalálja
  // a rádiócsatornánkat, ezért mindig azonnal válaszolunk.
  if (cmd == 'H') {
    lastRemoteSeenMs = millis();
    memcpy(lastRemoteMac, src_addr, 6);
    hasSeenRemote = true;

    // channel = 0 -> mindig az aktuális csatornán megy ki a válasz
    if (!esp_now_is_peer_exist(src_addr)) {
      addOrUpdatePeer(src_addr, 0);
    }
    char hAck = 'h';
    esp_now_send(src_addr, (uint8_t*)&hAck, sizeof(hAck));
    return;
  }

  // A távirányító alvásba ment
  if (cmd == 'O') {
    lastRemoteSeenMs = 0;
    lastRemoteBtn = 'O';
    lastRemoteBtnMs = millis();
    return;
  }

  if (cmd != 'S' && cmd != 'E' && cmd != 'P') return;

  // Duplikátumszűrés: a távirányító ugyanazt a parancsot 3x küldi ki, és
  // várólistázás esetén később még egyszer, ugyanazzal a seq-el. Enélkül a
  // 'P' (szünet-toggle) többször billenne.
  if (seq != 0 && isDuplicateRemoteSeq(seq)) {
    lastRemoteSeenMs = millis();
    memcpy(lastRemoteMac, src_addr, 6);
    hasSeenRemote = true;
    lastRemoteBtn = cmd;
    lastRemoteBtnMs = millis();
    return;
  }

  lastRemoteSeenMs = millis();
  memcpy(lastRemoteMac, src_addr, 6);
  hasSeenRemote = true;
  lastRemoteBtn = cmd;
  lastRemoteBtnMs = millis();
  pendingRemoteCmd = cmd;
}

// A távirányító parancsának tényleges végrehajtása - a loop()-ból hívva,
// ahol a kijelző / hang / mérésindítás blokkolása már ártalmatlan.
void handleRemoteCommand(char cmd) {
  Serial.printf("[ESP-NOW] Parancs: %c\n", cmd);

  if (cmd == 'S') { // START
    if (!running) {
      waitingForAck = false;
      startMeasurement();
    }
  }
  else if (cmd == 'E') { // STOP/END
    if (running) {
      stopMeasurement();
    } else if (waitingForAck) {
      waitingForAck = false;
      showH();
    }
  }
  else if (cmd == 'P') { // PAUSE/TOGGLE
    if (running) {
      paused = !paused;
      autoPausedBySystem = false;
      if (paused) {
        pauseReason = "Remote Controller (ESP-NOW)";
        stopBeep();
      } else {
        pauseReason = "";
        startBeep();
        resumeGraceWindows = 10;
      }
      lastStateChangeMs = millis();
    }
  }
}

void setupEspNow() {
  if (esp_now_init() != ESP_OK) {
    Serial.println("Error initializing ESP-NOW");
    return;
  }
  esp_now_register_recv_cb(onEspNowDataRecv);

  // 17. Logoljuk a jelenlegi Wi-Fi csatornát
  uint8_t primaryCh = 0;
  wifi_second_chan_t secCh;
  esp_wifi_get_channel(&primaryCh, &secCh);
  Serial.printf("Current ESP-NOW channel: %d\n", primaryCh);

  // Nincs peer előregisztráció: a távirányítót az első életjelénél vesszük
  // fel (channel = 0), így a LAN-ra csatlakozás miatti csatornaváltás sem
  // hagy maga után elavult peer-bejegyzést.
  Serial.printf("ESP-NOW inicializalva (parositas nelkul, remote %s)\n",
                espNowEnabled ? "engedelyezve" : "letiltva");
}

// --------------------
// Setup / loop
// --------------------
void setup()
{
  Serial.begin(115200);
  // S3 natív USB esetén várjunk a kapcsolódásra (max 2mp)
  unsigned long startWait = millis();
  while (!Serial && millis() - startWait < 2000); 

  Serial.println();
  Serial.println("================================");
  Serial.println("   IMACnoise S3 INITIALIZING   ");
  Serial.printf("   PSRAM Size: %u bytes\n", (unsigned)ESP.getPsramSize());
  Serial.printf("   Flash Size: %u bytes\n", (unsigned)ESP.getFlashChipSize());
  Serial.printf("   HW Version: %d\n", (int)HW_VERSION);
  Serial.println("================================");
  Serial.flush();
  
  // 1. Kijelző indítása (Csak az üdvözlés után, hogy lássuk ha fagy)
  Serial.printf("Kijelzo inicializalasa (GPIO %d, %d, %d)...\n", PIN_SER, PIN_SRCLK, PIN_RCLK);
  Serial.flush();
  
  pinMode(PIN_SER, OUTPUT);
  pinMode(PIN_SRCLK, OUTPUT);
  pinMode(PIN_RCLK, OUTPUT);
  sendToDisplay(0x00);
  delay(100);
  showH();
  
  // Ha engedélyezve van az indulási teszt
#if ENABLE_DISPLAY_TEST
  Serial.println("   --- SZAM TESZT (1, 2, 3, 4, 5, 6, 7, 8, 9, 0) ---");
  Serial.println("   Minden szam 2 masodpercig lathato...");
  uint8_t testDigits[] = {1, 2, 3, 4, 5, 6, 7, 8, 9, 0};
  for(int i=0; i<10; i++) {
    uint8_t d = testDigits[i];
    Serial.printf("   >>> [%d] megjelenitese <<<\n", d);
    _sendToDisplayInternal(digitMap[d]);
    delay(2000);
  }
  _sendToDisplayInternal(0); // Kikapcsolás a teszt után
  delay(100);
  showH(); // Visszaállás az alapértelmezett "H"-ra
#endif

  Serial.println("Kijelzo kesz.");
  Serial.println("\n--- IMACnoise START ---");

  // 2. Memória és fájlrendszer (ez lassú lehet, de jobb az elején túl lenni rajta)
  Serial.println("Memoria inicializalasa...");
  rmsHistory = (uint32_t*)ps_malloc(MAX_DATA_POINTS * sizeof(uint32_t));
  freqHistory = (float*)ps_malloc(MAX_DATA_POINTS * sizeof(float));
  if (!rmsHistory || !freqHistory) {
    Serial.println("PSRAM nem elerheto, SRAM hasznalata a gorbekhez.");
    if (!rmsHistory) rmsHistory = (uint32_t*)malloc(MAX_DATA_POINTS * sizeof(uint32_t));
    if (!freqHistory) freqHistory = (float*)malloc(MAX_DATA_POINTS * sizeof(float));
  } else {
    Serial.println("Gorbek a PSRAM-ban elhelyezve (8MB kihasznalva).");
  }
  remainingHistory = (uint8_t*)ps_malloc(MAX_DATA_POINTS * sizeof(uint8_t));
  if (!remainingHistory) remainingHistory = (uint8_t*)malloc(MAX_DATA_POINTS * sizeof(uint8_t));
  
  pausedHistory = (uint8_t*)ps_malloc(MAX_DATA_POINTS * sizeof(uint8_t));
  if (!pausedHistory) pausedHistory = (uint8_t*)malloc(MAX_DATA_POINTS * sizeof(uint8_t));

  Serial.println("Fajlrendszer inicializalasa...");
  initFS();

  prefs.begin("soundmeter", false);
  referenceRms = prefs.getUInt("refRms", 30000);
  backgroundRms = prefs.getUInt("bgRms", 500);
  MEASUREMENT_SECONDS = prefs.getFloat("measSec", 300.0f);
  showNoiseIndicator = prefs.getBool("showInd", true);
  
  // Új paraméterek
  uploadMode = prefs.getInt("upMode", 0);
  autoBackToReadySec = prefs.getInt("backSec", 30);
  noisePauseMultiplier = prefs.getFloat("noiseMult", 0.0f);
  hasPhysicalButton = prefs.getBool("hasBtn", false);
  // Alapértelmezésben bekapcsolva: a párosítás megszűnésével semmi nem
  // kapcsolná be automatikusan, így flashelés után azonnal működik a
  // távirányító. Az admin felületen továbbra is kikapcsolható.
  espNowEnabled = prefs.getBool("espNowEn", true);
  buzzerVolume = prefs.getInt("buzzVol", 100);
  windFilterEnabled = prefs.getBool("windFilt", true);
  autoStartStopEnabled = prefs.getBool("asstEn", false);
  autoStopDb = prefs.getFloat("aStopDb", 65.0f);
  autoStartDb = prefs.getFloat("aStartDb", 80.0f);

  // Auto-Pause parameterek betoltese
  autoPauseEnabled = prefs.getBool("apEnabled", false);
  autoPauseSensitivity = prefs.getFloat("apSens", 0.5f);
  prefs.getBytes("apFprint", trainedFingerprint, sizeof(trainedFingerprint));
  exchangeRate = prefs.getFloat("exchRate", 6.0f);
  minFreq = prefs.getUInt("minFreq", 100);
  maxFreq = prefs.getUInt("maxFreq", 5000);
  engineCylinders = prefs.getUChar("engCyl", 1);
  engineStrokes = prefs.getUChar("engStr", 2);
  propBlades = prefs.getUChar("propB", 2);
  rpmDetectionMode = prefs.getUChar("rpmM", 1);
  maxRpmLimit = prefs.getUInt("maxRpmLim", 10000);
  hpsFilterEnabled = prefs.getBool("hpsEn", true);
  currentPilotNumber = prefs.getUInt("pltNum", 1);
  currentPilotName = prefs.getString("pltName", "Pilot #1");
  currentFlightRound = prefs.getString("pltRnd", "Known 1");
  autoIncrementPilot = prefs.getBool("autoIncPlt", true);
  activePilotNumber = currentPilotNumber;
  activePilotName = currentPilotName;
  activeFlightRound = currentFlightRound;
  // A párosítás megszűnt, a régi mentett távirányító-MAC-ot töröljük az
  // NVS-ből, hogy ne maradjon vissza felhasználatlan bejegyzés.
  // (Ha a kulcs nem létezik, a remove() csak false-szal tér vissza.)
  if (prefs.remove("remMac")) {
    Serial.println("[ESP-NOW] Regi (mar nem hasznalt) parositott MAC torolve az NVS-bol.");
  }
  current_wifi_ssid = prefs.getString("wifi_ssid", "wifi2.4");
  current_wifi_pass = prefs.getString("wifi_pass", "lzx876HP4321");
  ADMIN_PASS = prefs.getString("adminPass", "zajmeres123");
  // Ha a regi default van benne, frissitsuk az ujra
  if (ADMIN_PASS == "zajmero123") {
      ADMIN_PASS = "zajmeres123";
      prefs.putString("adminPass", ADMIN_PASS);
  }
  AP_SSID = prefs.getString("apSSID", "IMACnoise-S3");
  AP_PASS = prefs.getString("apPass", ""); // Alapértelmezésben üres (nyílt)
  if (AP_PASS == "zajmero123") {
      AP_PASS = "zajmeres123";
      prefs.putString("apPass", AP_PASS);
  }
  WIFI_SSID_FALLBACK = prefs.getString("fbSSID", "iPhone(4)");
  WIFI_PASS_FALLBACK = prefs.getString("fbPass", "harsfalvi123");
  SUPABASE_URL = prefs.getString("sbURL", "https://hsyhxmvfgtqvbicjjhui.supabase.co/rest/v1/measurements");
  SUPABASE_KEY = prefs.getString("sbKey", "sb_publishable_RObLDvf3YoJdpcCZFRPaRw_QxKUcYKS");
  DEVICE_ID = prefs.getString("devID", "hangmero_001");

  // Betöltjük a tanított pontokat
  for(int i=0; i<3; i++) {
    char keyRms[10], keyMin[10], keyMax[10];
    sprintf(keyRms, "tRms%d", i);
    sprintf(keyMin, "tMin%d", i);
    sprintf(keyMax, "tMax%d", i);
    trainedMotorRms[i] = prefs.getFloat(keyRms, 0);
    trainedMinFreq[i] = (uint16_t)prefs.getUInt(keyMin, 0);
    trainedMaxFreq[i] = (uint16_t)prefs.getUInt(keyMax, 0);
  }

  // 3. WiFi hálózat indítása
  Serial.println("WiFi hálózatok inicializálása...");
  setupAP();
  setupEspNow();

  // mDNS indítása (http://imacnoise.local)
  // A hostname nem tartalmazhat pontot.
  WiFi.setHostname("imacnoise");
  if (MDNS.begin("imacnoise")) {
    Serial.println("mDNS responder elindult (imacnoise.local)");
    MDNS.addService("http", "tcp", 80);
  }

  setupWebserver();

  // 4. WiFi kliens csatlakozás (Hogy induláskor is próbálkozzon a felhő elérésével)
  Serial.println("Kliens WiFi stabilitas beallitasa...");
  WiFi.setSleep(false);
  WiFi.setTxPower(WIFI_POWER_19_5dBm);
  
  Serial.println("Csatlakozas a mentett WiFi-hez...");
  connectWiFi();

  // 5. Hardver többi része
  pinMode(PIN_BUZZER, OUTPUT);
  analogWriteFrequency(PIN_BUZZER, 25000); // 25 kHz ultrahangos PWM frekvencia az aktív zümmer tiszta analóg hajtásához
  if (hasPhysicalButton) {
    pinMode(PIN_BUTTON, INPUT_PULLUP);
  }
  buzzerOff();
  setupI2S();

  Serial.println("Setup kesz.");
  // 3 rövid síp: kész a WiFi és a Weboldal!
  beep(50); delay(50);
  beep(50); delay(50);
  beep(50);
  
  Serial.println("DIAG_READY");
}

void loop()
{
  dnsServer.processNextRequest();
  handleButton();
  handleWifiAsync();

  // Buzzer teszthang kérés feldolgozása a webes setup csúszka elengedésekor
  if (testBeepTriggered) {
    testBeepTriggered = false;
    if (!running) {
      Serial.printf("Loop: Buzzer teszt bep bep (Hangerő: %d%%)...\n", buzzerVolume);
      startBeep();
    }
  }

  // Távirányító (ESP-NOW) állapotkövetés és parancsvégrehajtás.
  // A vételi callback csak flaget állít, a blokkoló munka itt történik.
  {
    bool remoteLinkUp = espNowEnabled && (lastRemoteSeenMs > 0) &&
                        (millis() - lastRemoteSeenMs < REMOTE_TIMEOUT_MS);
    if (remoteLinkUp && !remoteLinkWasUp) {
      remoteLinkWasUp = true;
      remoteLinkFeedbackPending = true;
      Serial.printf("[ESP-NOW] Taviranyito kapcsolodott: %02X:%02X:%02X:%02X:%02X:%02X\n",
                    lastRemoteMac[0], lastRemoteMac[1], lastRemoteMac[2],
                    lastRemoteMac[3], lastRemoteMac[4], lastRemoteMac[5]);
    } else if (!remoteLinkUp && remoteLinkWasUp) {
      remoteLinkWasUp = false;
      Serial.println("[ESP-NOW] Taviranyito kapcsolat megszakadt.");
    }
  }

  // A parancs mindig előbb fut le, mint a kapcsolódási visszajelzés, hogy a
  // gombnyomást ne késleltesse a ~1 mp-es P-O-P animáció.
  if (pendingRemoteCmd != 0) {
    char cmd = pendingRemoteCmd;
    pendingRemoteCmd = 0;
    handleRemoteCommand(cmd);
  }

  if (remoteLinkFeedbackPending) {
    remoteLinkFeedbackPending = false;
    // P-O-P a kijelzőn + "ti ta ti ti tá": itt már szabad blokkolni.
    if (!running) {
      pairingSuccessFeedback();
    }
  }
  
  // Életjel küldése a soros portra (1 mp-enként)
  static unsigned long lastAliveMs = 0;
  if (millis() - lastAliveMs >= 1000) {
    lastAliveMs = millis();
    Serial.println("ALIVE");
  }
  
  // Szüneteltetés alatt (paused) 2 másodpercenként egy nagyon rövid fütty
  static unsigned long lastPauseBeepMs = 0;
  if (running && paused) {
    if (millis() - lastPauseBeepMs >= 2000) {
      lastPauseBeepMs = millis();
      beep(30); 
    }
  } else {
    lastPauseBeepMs = millis();
  }

  // Ha új mérés indult, itt játsszuk le a blokkoló animációt és sípot.
  // Mivel running=true már be van állítva, a weboldal látja a váltást,
  // de a mérés tényleges időmérése csak a síp után kezdődik.
  if (startTriggered) {
    Serial.println("Loop: Inditasi animacio es sipolas...");
    showTenAlternatingBlocking();
    startBeep();
    
    // Rövid várakozás és sípolás utáni puffer-ürítés, hogy a síp hangja ne kerüljön a mérésbe
    delay(100);
    i2s_zero_dma_buffer(I2S_PORT);
    
    measurementStartMs = millis();
    totalWindows = 0; 
    startTriggered = false;
    Serial.println("Loop: Meres tenylegesen elindult.");
  }

  // Periodikus diagnosztika: heap + WiFi allapot + (ha bekototted) tapfeszultseg.
  // Igy mereskor folyamatosan latszik a soros monitoron, esik-e a fesz.
  static unsigned long lastDiagMs = 0;
  if (millis() - lastDiagMs >= DIAG_INTERVAL_MS) {
    lastDiagMs = millis();
    logDiagnostics(running ? "MERES" : "IDLE");
  }

  // Ha vége a mérésnek és várjuk az elismerést (waitingForAck),
  // akkor mentsük el és próbáljuk meg feltölteni az adatokat a háttérben, de csak egyszer!
  static bool uploadTriggered = false;
  if (waitingForAck && !uploadTriggered) {
    uploadTriggered = true;
    cloudUploadStatus = "pending";
    // Indítsunk egy külön feladatot a mentéshez és feltöltéshez, hogy ne blokkoljuk a loop-ot (DNS, gomb, stb.)
    xTaskCreate([](void* param){
      sendDataToSupabase();
      vTaskDelete(NULL);
    }, "upload_task", 8192, NULL, 1, NULL);
  }
  if (!waitingForAck) {
    uploadTriggered = false; // Reseteljük a következő méréshez
  }

  // Visszaállás mérésre kész állapotba (H) autoBackToReadySec után
  if (waitingForAck && autoBackToReadySec > 0) {
    if (millis() - lastStateChangeMs > (unsigned long)autoBackToReadySec * 1000) {
      waitingForAck = false;
      showH();
      lastStateChangeMs = millis();
      Serial.println("Auto-back to ready state (H)");
    }
  }
  
  // Felhő konfiguráció szinkronizálása (ha változott és van WiFi)
  if (configNeedsPush && WiFi.status() == WL_CONNECTED) {
    configNeedsPush = false;
    xTaskCreate([](void* param){
      pushConfigToSupabase();
      vTaskDelete(NULL);
    }, "config_push_task", 8192, NULL, 1, NULL);
  }

  // Ha a mérés vége után 10.0-n áll a számláló, a körbefutó nulla csak akkor animál,
  // ha itt is rendszeresen frissítjük. Más értéknél ugyanazt a számot írja újra.
  if (waitingForAck) {
    if (!manualPinControl) showRemainingValue();
  } else if (!running) {
    if (!manualPinControl) {
      // Idle mód: ha zaj van, mutassuk az indikátort 30 mp-ig, egyébként "H"
      float effRms = smoothedMotorRms - (float)backgroundRms;
      static unsigned long lastNoiseMs = 0;
      
      // Ha a zaj meghaladja a referencia szint 10%-át, frissítjük az időbélyeget
      if (effRms > ((float)referenceRms - (float)backgroundRms) * 0.1f) {
        lastNoiseMs = millis();
      }

      if (showNoiseIndicator && (millis() - lastNoiseMs < 30000)) {
        float ratio = effRms / ((float)referenceRms - (float)backgroundRms);
        updateIndicatorDisplay(ratio);
      } else {
        showH();
      }
    }
  }

  // Soros port figyelése parancsokhoz
  if (Serial.available() > 0)
  {
    String cmd = Serial.readStringUntil('\n');
    cmd.trim();
    if (cmd.length() > 0) {
      String upperCmd = cmd;
      upperCmd.toUpperCase();

      if (upperCmd == "DUMP")
      {
        if (!running)
        {
          dumpHistory();
        }
        else
        {
          Serial.println("ERROR: Measurement in progress");
        }
      }
      else if (upperCmd.startsWith("BIT:"))
      {
        manualPinControl = true;
        int bit = cmd.substring(4).toInt();
        if (bit >= 0 && bit <= 7)
        {
          Serial.printf("VAL:%d (Bit %d)\n", (1 << bit), bit);
          _sendToDisplayInternal(1 << bit);
        }
      }
      else if (upperCmd == "OFF")
      {
        manualPinControl = false;
        currentDisplayData = 0xFF; // Kényszerített frissítés a teszt után
        _sendToDisplayInternal(0);
        Serial.println("VAL:0 (OFF)");
      }
      else if (upperCmd == "PING")
      {
        Serial.println("PONG");
      }
      else if (upperCmd == "ALL")
      {
        manualPinControl = true;
        _sendToDisplayInternal(0xFF);
        Serial.println("VAL:255 (ALL)");
      }
      else if (upperCmd.startsWith("VAL:"))
      {
        manualPinControl = true;
        uint8_t b = (uint8_t)(cmd.substring(4).toInt() & 0xFF);
        _sendToDisplayInternal(b);
        Serial.printf("VAL:%d\n", b);
      }
      else if (upperCmd.startsWith("PIN"))
      {
        manualPinControl = true;
        // Támogatja a "PIN:16:1" és a "pin 16 1" formátumot is
        int p = -1, v = -1;
        if (upperCmd.startsWith("PIN:")) {
          int secondColon = cmd.indexOf(':', 4);
          if (secondColon != -1) {
            p = cmd.substring(4, secondColon).toInt();
            v = cmd.substring(secondColon + 1).toInt();
          }
        } else {
          // Szóközös formátum: pin 16 1
          int firstSpace = cmd.indexOf(' ');
          int secondSpace = cmd.indexOf(' ', firstSpace + 1);
          if (firstSpace != -1 && secondSpace != -1) {
            p = cmd.substring(firstSpace + 1, secondSpace).toInt();
            v = cmd.substring(secondSpace + 1).toInt();
          }
        }

        if (p >= 0 && p <= 48) {
          pinMode(p, OUTPUT);
          digitalWrite(p, (v > 0) ? HIGH : LOW);
          delay(5);
          int realVal = digitalRead(p);
          Serial.printf("PIN:%d:%d (Visszaolvasva: %s)\n", p, (v > 0), realVal ? "HIGH" : "LOW");
          Serial.flush();
        }
      }
      else if (upperCmd == "MANUAL:ON")
      {
        manualPinControl = true;
        Serial.println("MANUAL:ON");
      }
      else if (upperCmd == "MANUAL:OFF")
      {
        manualPinControl = false;
        currentDisplayData = 0xFF; // Kényszerített frissítés a teszt után
        Serial.println("MANUAL:OFF");
      }
    }
  }

  if (running)
  {
    updateMeasurement();
  }
  else
  {
    // Idle mérés a kalibrációhoz és webes kijelzéshez
    static unsigned long lastIdleRead = 0;
    if (millis() - lastIdleRead >= 100) {
      lastIdleRead = millis();
      uint32_t rms = readMicRms100ms();
      if (!micDataTainted) {
        if (smoothedRms < 1.0f) {
           smoothedRms = (float)rms;
           smoothedMotorRms = motorRms;
        } else {
           smoothedRms = 0.8f * smoothedRms + 0.2f * (float)rms;
           smoothedMotorRms = 0.8f * smoothedMotorRms + 0.2f * motorRms;
        }

        // Auto-Start figyelés: Ha 10 másodpercig (100 ablak) autoStartDb felett van a zajszint
        if (autoStartStopEnabled && !waitingForAck && !startTriggered) {
          float curDb = rmsToDbSpl(smoothedMotorRms);
          if (curDb >= autoStartDb) {
            autoLoudWindows++;
            if (autoLoudWindows >= 100) { // 10.0 mp
              Serial.printf("AUTO-START: Zajszint 10 mp-ig %.1f dB (>= %.1f dB) -> Inditas\n", curDb, autoStartDb);
              autoLoudWindows = 0;
              waitingForAck = false;
              startMeasurement();
            }
          } else {
            autoLoudWindows = 0;
          }
        }
      }
      unsigned long procUs = micros() - processingStartUs;
      cpuLoad = (uint8_t)(procUs / 1000);
    }
    delay(2);
  }

  // Kijelző frissítése (dirty flag alapján)
  updateDisplayFromLoop();

  // Életjel küldése a soros porton (segment_helper ellenőrzéséhez)
  static unsigned long lastAlive = 0;
  if (millis() - lastAlive > 1000) {
    Serial.println("ALIVE");
    lastAlive = millis();
  }
}