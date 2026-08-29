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
void connectWiFi();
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
void showPercent();
void logDiagnostics(const char* tag);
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
int wifiRetryStep = 0; // 0: idle, 1: hotspot, 2: home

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
bool showingStats = false;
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
bool espNowEnabled = false;     // ESP-NOW Távirányító fogadás engedélyezése
unsigned long lastRemoteSeenMs = 0; // Utolsó vett távirányító életjel/parancs ideje
const unsigned long REMOTE_TIMEOUT_MS = 8000; // 8 mp timeout az életjel hiánya esetén
int buzzerVolume = 100;         // Zümmer hangerő 0..100% (0: néma)

// Statisztika
uint32_t totalWindows = 0;
uint32_t aboveRefWindows = 0;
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

// Auto Start/Stop paraméterek (Zajszint dB alapján)
bool autoStartStopEnabled = false;
float autoStopDb = 65.0f;  // Ha 30 másodpercig ez alatt van, leáll (Auto-Stop)
float autoStartDb = 80.0f; // Ha 10 másodpercig e felett van, elindul (Auto-Start)
uint16_t autoQuietWindows = 0; // 30 mp = 300 ablak
uint16_t autoLoudWindows = 0;  // 10 mp = 100 ablak

// dB SPL átszámítás INMP441 gyári specifikáció alapján (94dB @ -26dBFS, 120dB max)
float rmsToDbSpl(float rms) {
  if (rms < 1.0f) return 30.0f;
  float db = 120.0f + 20.0f * log10(rms / 32767.0f);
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
uint16_t trainedMinFreq[3] = {0, 0, 0};
uint16_t trainedMaxFreq[3] = {0, 0, 0};
int trainingPointIndex = 0; // 0=9.5, 1=6.0, 2=3.0
float targetScores[3] = {9.5f, 6.0f, 3.0f};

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
        body { font-family: sans-serif; background: #121212; color: #e0e0e0; margin: 0; padding: 10px; }
        .container { max-width: 500px; margin: auto; }
        h1 { color: #00e676; text-align: center; font-size: 1.5em; margin: 10px 0; }
        .card { background: #1e1e1e; padding: 15px; border-radius: 10px; margin-bottom: 15px; box-shadow: 0 4px 6px rgba(0,0,0,0.3); }
        .stats { display: grid; grid-template-columns: 1fr 1fr; gap: 8px; }
        .stat-item { background: #2c2c2c; padding: 8px; border-radius: 5px; text-align: center; font-size: 0.9em; }
        .stat-value { font-size: 1.1em; font-weight: bold; color: #00e676; display: block; }
        .score-display { text-align: center; margin: 20px 0; }
        .score-label { font-size: 1em; color: #aaa; margin-bottom: 5px; }
        .score-big { font-size: 5em; font-weight: bold; color: #ff9800; line-height: 1; transition: all 0.3s ease; }
        .blink { animation: blink 1s infinite; }
        @keyframes blink { 0% { opacity: 1; } 50% { opacity: 0; } 100% { opacity: 1; } }
        .tabs { display: flex; margin-bottom: 15px; border-bottom: 1px solid #333; overflow-x: auto; -webkit-overflow-scrolling: touch; scrollbar-width: none; white-space: nowrap; }
        .tabs::-webkit-scrollbar { display: none; }
        .tab { flex: 0 0 auto; padding: 10px 14px; text-align: center; cursor: pointer; color: #888; border-bottom: 2px solid transparent; -webkit-tap-highlight-color: transparent; user-select: none; font-size: 0.95em; }
        .tab.active { color: #00e676; border-bottom-color: #00e676; font-weight: bold; }
        .content { display: none; }
        .content.active { display: block; }
        canvas { width: 100%; height: 200px; background: #1a1a1a; border-radius: 5px; margin-top: 10px; }
        .chart-container { display: flex; gap: 8px; align-items: stretch; margin-top: 5px; height: 200px; width: 100%; box-sizing: border-box; }
        .chart-box { flex: 1; min-width: 0; height: 200px; position: relative; }
        .chart-box canvas { width: 100% !important; height: 200px !important; min-height: 200px; display: block; margin-top: 0; }
        .meter-box { width: 34px; height: 200px; background: #151515; border-radius: 5px; border: 1px solid #333; display: flex; flex-direction: column; align-items: center; padding: 6px 3px; position: relative; box-sizing: border-box; }
        .meter-track { width: 14px; flex: 1; background: #222; border-radius: 4px; position: relative; overflow: hidden; display: flex; flex-direction: column; justify-content: flex-end; }
        .meter-fill { width: 100%; height: 0%; background: #00e676; border-radius: 4px; transition: height 0.15s ease, background 0.15s ease; }
        .meter-ref-line { position: absolute; left: 0; right: 0; height: 2px; background: #f44336; z-index: 2; box-shadow: 0 0 3px #f44336; }
        .meter-label { font-size: 8px; color: #888; text-align: center; margin-top: 4px; writing-mode: vertical-rl; transform: rotate(180deg); letter-spacing: 1px; }
        .meter-val { font-size: 8px; color: #fff; font-weight: bold; margin-bottom: 2px; text-align: center; }
        .btn { background: #00e676; color: black; border: none; padding: 12px; border-radius: 5px; cursor: pointer; width: 100%; font-size: 1em; font-weight: bold; margin-top: 10px; -webkit-user-select: none; -webkit-touch-callout: none; user-select: none; }
        .btn-stop { background: #f44336; color: #fff; }
        .btn-pause { background: #ff9800; color: #fff; }
        .btn-group { display: flex; gap: 10px; margin-top: 15px; }
        .btn-group .btn { margin-top: 0; }
        .btn-save { background: #2196F3; color: white; margin-top: 20px; }
        .form-group { margin-bottom: 15px; }
        label { display: block; margin-bottom: 5px; font-size: 0.9em; color: #aaa; }
        input, select { width: 100%; padding: 10px; background: #2c2c2c; border: 1px solid #444; border-radius: 5px; color: white; box-sizing: border-box; }
        .info { font-size: 0.8em; color: #888; margin-top: 5px; }
    </style>
</head>
<body>
    <div class="container">
        <h1>IMACnoise - ADMIN</h1>
        
        <div class="tabs">
            <div class="tab active" onclick="showTab('live')">Measurement</div>
            <div class="tab" onclick="showTab('pilots')">Pilots</div>
            <div class="tab" onclick="showTab('history')">History</div>
            <div class="tab" onclick="showTab('spectrum')">Spectrum</div>
            <div class="tab" onclick="showTab('calibrate')">Calibration</div>
            <div class="tab" onclick="showTab('doppler')">Speed</div>
            <div class="tab" onclick="showTab('network')">Network</div>
            <div class="tab" onclick="showTab('config')">Settings</div>
        </div>

        <div id="live" class="content active">
            <div style="display:flex; justify-content:space-between; align-items:center; background:#1e1e1e; padding:8px 12px; border-radius:8px; margin-bottom:10px; font-size:0.9em; border:1px solid #333;">
                <span id="active-pilot-badge" style="color:#00e676; font-weight:bold;">🧑‍✈️ #1: Pilot #1 (Known 1)</span>
                <a href="javascript:void(0)" onclick="showTab('pilots')" style="color:#2196F3; text-decoration:none; font-size:0.85em; font-weight:bold; margin-left:8px;">[Change]</a>
            </div>
            <div class="score-display">
                <div class="score-label">CURRENT SCORE</div>
                <div id="rem-val-big" class="score-big">-</div>
                <div id="rpm-val-display" style="font-size: 1.8em; color: #2196F3; font-weight: bold; display: none; margin-top: 5px; background: rgba(33, 150, 243, 0.1); border-radius: 10px; padding: 5px;">0 RPM</div>
                <div id="status-val-small" style="font-size: 0.9em; margin-top: 10px; color: #00e676;">IDLE</div>
                <div id="remote-status-badge" style="display: none; font-size: 0.8em; margin-top: 6px; padding: 3px 8px; border-radius: 12px; background: #333; color: #888;">🎮 Remote: Disconnected</div>
                <div id="cloud-status-msg" style="text-align: center; margin-top: 10px; font-weight: bold; font-size: 0.85em; display: none;"></div>
            </div>
            <div class="card" style="padding: 10px; background: #1a1a1a;">
                <div style="display:flex; justify-content:space-between; align-items:center; margin-bottom:5px;">
                    <span style="font-size:0.8em; color:#888; font-weight:bold;" id="chart-scale-label">NOISE CURVE (RMS)</span>
                    <div style="display:flex; gap:4px;">
                        <button id="btn-scale-rms" onclick="setChartMode('rms')" style="background:#2196F3; color:white; border:none; padding:3px 8px; border-radius:4px; font-size:0.75em; cursor:pointer; font-weight:bold;">RMS</button>
                        <button id="btn-scale-db" onclick="setChartMode('db')" style="background:#333; color:#aaa; border:none; padding:3px 8px; border-radius:4px; font-size:0.75em; cursor:pointer; font-weight:bold;">dB SPL</button>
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
                        <div class="meter-label" id="meter-unit-label">LEVEL</div>
                    </div>
                </div>
            </div>

            <div id="controls-idle">
                <button class="btn" onclick="startMeasurement()">START MEASUREMENT</button>
            </div>
            <div id="controls-running" style="display:none;">
                <div class="btn-group" style="display: flex; gap: 10px;">
                    <button id="pause-btn" class="btn btn-pause" onclick="pauseMeasurement()">PAUSE</button>
                    <button id="stop-btn" class="btn btn-stop" onclick="stopMeasurement()">STOP</button>
                </div>
            </div>
            <div id="controls-finished" style="display:none;">
                <button class="btn" onclick="ackMeasurement()" style="background:#2196F3;">BACK / NEW MEASUREMENT</button>
            </div>
        </div>

        <div id="pilots" class="content">
            <div class="card">
                <div style="display:flex; justify-content:space-between; align-items:center; margin-bottom:12px;">
                    <div style="color: #00e676; font-weight: bold; font-size:1.1em;">🧑‍✈️ Pilot & Flight Registration</div>
                    <button id="voice-btn" class="btn" style="width:auto; margin-top:0; padding:6px 12px; font-size:0.85em; background:#e91e63; color:#fff;" onclick="startVoiceInput()">🎙️ DIKTÁLÁS</button>
                </div>
                
                <div id="voice-status" style="display:none; padding:8px 12px; background:#2a1122; border:1px solid #e91e63; border-radius:6px; margin-bottom:12px; font-size:0.85em; color:#ff80ab; text-align:center;">
                    🔴 <b>Hallgatom...</b> Mondd be a nevet vagy számot! (pl. <i>"Hármas pilóta Kovács János Ismert 1"</i>)
                </div>

                <div class="form-group">
                    <label>Pilot Number (Sorszám)</label>
                    <div style="display:flex; gap:6px;">
                        <button class="btn" style="width:50px; margin-top:0; background:#333; color:#fff;" onclick="stepPilotNum(-1)">-1</button>
                        <input type="number" id="plt-num" min="1" max="999" value="1" style="text-align:center; font-size:1.2em; font-weight:bold;">
                        <button class="btn" style="width:50px; margin-top:0; background:#333; color:#fff;" onclick="stepPilotNum(1)">+1</button>
                    </div>
                </div>
                <div class="form-group">
                    <label>Pilot Name (Név)</label>
                    <div style="display:flex; gap:6px;">
                        <input type="text" id="plt-name" placeholder="pl. Kovács János">
                        <button class="btn" style="width:45px; margin-top:0; background:#333; color:#ff80ab; font-size:1.1em;" title="Név diktálása" onclick="startVoiceField('name')">🎙️</button>
                    </div>
                </div>
                <div class="form-group">
                    <label>Flight Round / Category (Forduló)</label>
                    <select id="plt-round">
                        <option value="Known 1">Known 1 (Ismert 1)</option>
                        <option value="Known 2">Known 2 (Ismert 2)</option>
                        <option value="Unknown 1">Unknown 1 (Ismeretlen 1)</option>
                        <option value="Unknown 2">Unknown 2 (Ismeretlen 2)</option>
                        <option value="Freestyle">Freestyle (Zenés kűr)</option>
                        <option value="Test">Test Flight (Teszt)</option>
                    </select>
                </div>
                <div class="btn-group" style="display:flex; gap:10px;">
                    <button class="btn" onclick="savePilot()" style="background:#00e676; color:#000;">💾 ASSIGN TO FLIGHT</button>
                    <button class="btn" onclick="nextPilot()" style="background:#2196F3; color:#fff;">⏩ NEXT PILOT (+1)</button>
                </div>
                <div id="pilot-save-msg" style="margin-top:10px; text-align:center; font-weight:bold; font-size:0.9em; display:none;"></div>
            </div>
            <div class="card">
                <div style="color:#2196F3; font-weight:bold; margin-bottom:6px;">🎙️ Hangfelismerés és Diktálás Info</div>
                <div style="font-size:0.85em; line-height:1.6; color:#bbb;">
                    A <b>DIKTÁLÁS</b> gombbal egyszerre is bemondhatod a telefonodnak: pl. <i>„Ötös pilóta Nagy Péter Freestyle”</i>. A rendszer automatikusan kinyeri a sorszámot (5), a nevet (Nagy Péter) és a kategóriát, majd hozzárendeli a repüléshez.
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

            <div id="history-detail-card" class="card" style="display:none; padding:10px; background:#1a1a1a;">
                <div style="display:flex; justify-content:space-between; align-items:center; margin-bottom:6px;">
                    <span id="hist-chart-title" style="color:#00e676; font-weight:bold; font-size:0.9em;">SELECTED FLIGHT CURVE</span>
                    <button onclick="closeHistoryDetail()" style="background:#333; color:#aaa; border:none; padding:2px 8px; border-radius:4px; font-size:0.8em; cursor:pointer;">✖ Close</button>
                </div>
                <div class="chart-container" style="height:200px;">
                    <div class="chart-box" style="height:200px;">
                        <canvas id="histChart"></canvas>
                    </div>
                </div>
            </div>
        </div>

        <div id="spectrum" class="content">
            <div class="card">
                <canvas id="spectrumChart"></canvas>
            </div>
            <div id="spectrum-info" class="info" style="text-align:center; color:#00e676; font-weight:bold;">
                Engine Sound Analyzer <span id="spec-rpm-val" style="color: #2196F3; margin-left: 10px;"></span>
            </div>
            <div class="info" style="margin-top:10px; text-align:center;">
                The graph shows the frequency composition of the sound (0-8000 Hz).
            </div>
        </div>

        <div id="calibrate" class="content">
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
        
        <div id="doppler" class="content">
            <div class="card">
                <div class="stats">
                    <div class="stat-item">Max Speed<br><span id="doppler-max-speed" class="stat-value">0 km/h</span></div>
                    <div class="stat-item">Center Freq<br><span id="doppler-center-freq" class="stat-value">0 Hz</span></div>
                </div>
                <canvas id="dopplerChart"></canvas>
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

        <div id="network" class="content">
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
            <div class="card">
                <h3 style="margin:0 0 10px 0; color:#00e676; font-size: 1em;">Recent Visitors</h3>
                <div id="visitor-log" style="font-size:0.85em; color:#bbb;"></div>
            </div>
        </div>

        <div id="config" class="content">
            <div class="card">
                <form id="configForm">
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
                    <hr style="border: 0; border-top: 1px solid #333; margin: 20px 0;">
                    <div style="color: #2196F3; font-weight: bold; margin-bottom: 10px;">Advanced Operational Settings</div>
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
                        Hirtelen zaj miatti szüneteltetés: Ha a mért motorzaj az utolsó 10 másodperc normál ingadozásának (max - min) N-szeresével kiugrik, a mérés szünetre áll. Csendes szobában (alacsony alapzaj esetén) és a mérés első 10 másodpercében automatikusan inaktív. 0 = kikapcsolva.
                    </div>
                    <div class="form-group" style="display:flex; align-items:center; gap:10px;">
                        <input type="checkbox" name="has_button" id="f-has-btn" style="width:auto; margin:0;">
                        <label for="f-has-btn" style="margin:0;">Physical Pushbutton Installed (GPIO 13)</label>
                    </div>
                    <div class="info" style="margin-top:-5px; margin-bottom:15px; font-size:0.8em; color:#888;">If disabled (default), physical button pin is ignored, preventing false triggers from floating pins.</div>
                    <div class="form-group" style="display:flex; align-items:center; gap:10px;">
                        <input type="checkbox" name="esp_now_enabled" id="f-espnow-en" style="width:auto; margin:0;">
                        <label for="f-espnow-en" style="margin:0;">Enable Remote Controller (ESP-NOW)</label>
                    </div>
                    <div class="info" style="margin-top:-5px; margin-bottom:15px; font-size:0.8em; color:#888;">If disabled (default), only Web interface commands are accepted, preventing stray ESP-NOW packets from pausing.</div>
                    <div class="form-group">
                        <label>Buzzer Volume (0=Mute, 100=Max %)</label>
                        <div style="display:flex; align-items:center; gap:10px;">
                            <input type="range" name="buzzer_volume" id="f-buzz-vol" min="0" max="100" step="5" style="flex:1;" oninput="document.getElementById('f-buzz-vol-val').innerText = this.value + '%'">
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
                    <div class="info" style="margin-top:-5px; margin-bottom:15px; font-size:0.8em; color:#888;">
                        Automatikus leállítás és indítás: Ha a zajszint 30 másodpercig az Auto-Stop küszöb alá esik (motor leállt / csend), a mérés automatikusan leáll. Ha ezt követően 10 másodpercig az Auto-Start küszöb fölé emelkedik (motor felpörgött), a mérés automatikusan újraindul.
                    </div>
                    <div class="form-group">
                        <label>Auto-Stop dB Threshold (if &lt; X dB for 30s, default: 65 dB)</label>
                        <input type="number" name="auto_stop_db" id="f-astop-db" min="35" max="110" step="1">
                    </div>
                    <div class="form-group">
                        <label>Auto-Start dB Threshold (if &gt; Y dB for 10s, default: 80 dB)</label>
                        <input type="number" name="auto_start_db" id="f-astart-db" min="40" max="120" step="1">
                    </div>
                    <hr style="border: 0; border-top: 1px solid #333; margin: 20px 0;">
                    <div style="color: #2196F3; font-weight: bold; margin-bottom: 10px;">Intelligent Engine Recognition (Auto-Pause)</div>
                    <div class="form-group" style="display:flex; align-items:center; gap:10px;">
                        <input type="checkbox" name="auto_pause_enabled" id="f-ap-en" style="width:auto; margin:0;">
                        <label for="f-ap-en" style="margin:0;">Enable Auto-Pause for foreign models</label>
                    </div>
                    <div class="form-group">
                        <label>Auto-Pause Sensitivity (0=Strict, 100=Permissive)</label>
                        <input type="range" name="auto_pause_sensitivity" id="f-ap-sens" min="0" max="100" step="1" oninput="document.getElementById('f-ap-sens-val').innerText = this.value">
                        <div style="text-align:right; font-size:0.8em; color:#888;" id="f-ap-sens-val">50</div>
                    </div>
                    <div class="info">If enabled, the device will automatically learn the engine sound at the start of each measurement and pause if it detects a different profile later.</div>
                    <hr style="border: 0; border-top: 1px solid #333; margin: 20px 0;">
                    <div style="color: #ff9800; font-weight: bold; margin-bottom: 10px;">Trained Measurement Points (Manual Correction)</div>
                    <div class="form-group">
                        <label>Point 1 (9.5) RMS Value</label>
                        <input type="number" name="t_rms_0" id="f-trms0">
                    </div>
                    <div class="form-group">
                        <label>Point 2 (6.0) RMS Value</label>
                        <input type="number" name="t_rms_1" id="f-trms1">
                    </div>
                    <div class="form-group">
                        <label>Point 3 (3.0) RMS Value</label>
                        <input type="number" name="t_rms_2" id="f-trms2">
                    </div>
                    <div class="info">Caution: Modifying these values directly affects the measurement curve! Change only if you know what you are doing.</div>
                    <hr style="border: 0; border-top: 1px solid #333; margin: 20px 0;">
                    <button type="button" class="btn btn-save" onclick="saveConfig()">Save Settings</button>
                    <hr style="border: 0; border-top: 1px solid #333; margin: 20px 0;">
                    <div style="color: #f44336; font-weight: bold; margin-bottom: 10px;">System Parameters</div>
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
                    <div class="form-group">
                        <label>Supabase REST URL</label>
                        <input type="text" name="supabase_url" id="f-surl">
                    </div>
                    <div class="form-group">
                        <label>Supabase Anon/API Key</label>
                        <input type="password" name="supabase_key" id="f-skey">
                    </div>
                    <div class="form-group">
                        <label>Device ID</label>
                        <input type="text" name="device_id" id="f-devid">
                    </div>
                    <datalist id="wifi-list"></datalist>
                    <button type="button" class="btn btn-save" style="background: #f44336;" onclick="saveConfig()">System Save</button>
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
            if (!box) return;
            const time = new Date().toTimeString().split(' ')[0];
            const color = isErr ? '#f44336' : '#00e676';
            box.innerHTML = `<div style="color:${color};">[${time}] ${msg}</div>` + box.innerHTML;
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
                
                if (id === 'config' && typeof fetchConfig === 'function') fetchConfig();
                if (id === 'history' && typeof fetchHistory === 'function') fetchHistory();
                if (id === 'pilots' && typeof fetchPilot === 'function') fetchPilot();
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
        let chartMode = 'rms'; // 'rms' vagy 'db'
        let lastCurveData = null, lastRemData = null, lastStep = 1, lastPausedData = null, lastFreqData = null;

        function rmsToDb(rms) {
            if (!rms || rms < 1) return 30.0;
            let db = 120.0 + 20.0 * Math.log10(rms / 32767.0);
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
            }
        }

        function drawChart(canvasId, data, remData, step, pausedData, freqData) {
            lastCurveData = data; lastRemData = remData; lastStep = step; lastPausedData = pausedData; lastFreqData = freqData;
            const canvas = document.getElementById(canvasId);
            if (!canvas) return;
            const ctx = canvas.getContext('2d');
            const dpr = window.devicePixelRatio || 1;
            const clientW = canvas.clientWidth || canvas.parentElement.clientWidth || 300;
            const clientH = canvas.clientHeight || canvas.parentElement.clientHeight || 200;
            canvas.width = clientW * dpr;
            canvas.height = clientH * dpr;
            ctx.scale(dpr, dpr);
            ctx.clearRect(0, 0, clientW, clientH);
            const padding = { top: 20, right: 10, bottom: 30, left: 45 };
            const graphWidth = clientW - padding.left - padding.right;
            const graphHeight = clientH - padding.top - padding.bottom;
            if (graphWidth <= 0 || graphHeight <= 0) return;
            if (!data || data.length < 2) return;

            const stepX = graphWidth / (data.length - 1);
            const getX = (i) => padding.left + i * stepX;

            // Szünetek kirajzolása a háttérre
            if (pausedData && pausedData.length > 0) {
                ctx.fillStyle = 'rgba(200, 200, 200, 0.2)';
                let inPause = false;
                let startX = 0;
                for (let i = 0; i < pausedData.length; i++) {
                    if (pausedData[i] && !inPause) {
                        inPause = true;
                        startX = getX(i);
                    } else if (!pausedData[i] && inPause) {
                        inPause = false;
                        let endX = getX(i);
                        ctx.fillRect(startX, padding.top, endX - startX, graphHeight);
                        ctx.strokeStyle = 'rgba(150, 150, 150, 0.5)';
                        ctx.setLineDash([2, 2]);
                        ctx.beginPath(); ctx.moveTo(startX, padding.top); ctx.lineTo(startX, padding.top + graphHeight); ctx.stroke();
                        ctx.beginPath(); ctx.moveTo(endX, padding.top); ctx.lineTo(endX, padding.top + graphHeight); ctx.stroke();
                        ctx.setLineDash([]);
                    }
                }
                if (inPause) {
                    let endX = getX(pausedData.length - 1);
                    ctx.fillRect(startX, padding.top, endX - startX, graphHeight);
                }
            }

            // --- dB SPL NÉZET ---
            if (chartMode === 'db') {
                const minDb = 40;
                const maxDb = 120;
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
                const totalSec = (data.length * 100 * (step || 1)) / 1000; 
                ctx.fillText('0s', padding.left, padding.top + graphHeight + 15); ctx.fillText(totalSec.toFixed(0) + 's', padding.left + graphWidth, padding.top + graphHeight + 15);

                // Referencia vonal dB-ben
                const refDb = rmsToDb(configData.reference_rms);
                const refY = getYDb(refDb);
                ctx.strokeStyle = '#f44336'; ctx.setLineDash([5, 5]);
                ctx.beginPath(); ctx.moveTo(padding.left, refY); ctx.lineTo(padding.left + graphWidth, refY); ctx.stroke();
                ctx.fillStyle = '#f44336'; ctx.textAlign = 'left';
                ctx.fillText('Ref: ' + Math.round(refDb) + 'dB', padding.left + 5, refY - 4);

                // Alapzaj vonal dB-ben
                const bgDb = rmsToDb(configData.background_rms);
                const bgY = getYDb(bgDb);
                ctx.strokeStyle = '#4caf50'; ctx.setLineDash([5, 5]);
                ctx.beginPath(); ctx.moveTo(padding.left, bgY); ctx.lineTo(padding.left + graphWidth, bgY); ctx.stroke();
                ctx.setLineDash([]);

                // Halvány RPM görbe
                if (freqData && freqData.length > 0 && configData.rpm_mode > 0) {
                    const blades = configData.prop_blades || 2;
                    const maxRpm = configData.max_rpm_limit || 10000;
                    ctx.strokeStyle = 'rgba(33, 150, 243, 0.25)'; ctx.lineWidth = 1; ctx.setLineDash([2, 2]); ctx.beginPath();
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

                // dB SPL Hangnyomás görbe
                ctx.strokeStyle = '#00e676'; ctx.lineWidth = 2; ctx.beginPath();
                data.forEach((v, i) => { 
                    const db = rmsToDb(v);
                    const x = getX(i); 
                    const y = getYDb(db); 
                    if (i === 0) ctx.moveTo(x, y); else ctx.lineTo(x, y); 
                });
                ctx.stroke();

                if (remData && remData.length > 0) {
                    ctx.strokeStyle = '#ff9800'; ctx.setLineDash([3, 3]); ctx.beginPath();
                    remData.forEach((v, i) => { const x = getX(i); const y = padding.top + graphHeight - (v * (graphHeight / 10)); if (i === 0) ctx.moveTo(x, y); else ctx.lineTo(x, y); });
                    ctx.stroke(); ctx.setLineDash([]);
                }
                return;
            }

            // --- RMS NÉZET ---
            let maxRMS = configData.reference_rms * 1.1;
            if (maxRMS < 1000) maxRMS = 1000;
            for (let i = 0; i < data.length; i++) {
                if (data[i] > maxRMS) maxRMS = data[i];
            }
            const getY = (v) => padding.top + graphHeight - (v * (graphHeight / maxRMS));

            ctx.strokeStyle = '#333'; ctx.lineWidth = 1; ctx.beginPath();
            ctx.moveTo(padding.left, padding.top); ctx.lineTo(padding.left, padding.top + graphHeight);
            ctx.lineTo(padding.left + graphWidth, padding.top + graphHeight); ctx.stroke();
            ctx.fillStyle = '#888'; ctx.font = '10px sans-serif'; ctx.textAlign = 'right';
            ctx.fillText(Math.round(maxRMS), padding.left - 5, padding.top + 5); ctx.fillText('0', padding.left - 5, padding.top + graphHeight);
            ctx.textAlign = 'center';
            const totalSec = (data.length * 100 * (step || 1)) / 1000; 
            ctx.fillText('0s', padding.left, padding.top + graphHeight + 15); ctx.fillText(totalSec.toFixed(0) + 's', padding.left + graphWidth, padding.top + graphHeight + 15);
            ctx.lineWidth = 1;
            
            // 3-pontos kalibrációs vonalak rajzolása
            if (configData.trained_points) {
                configData.trained_points.forEach((p, i) => {
                    if (p.rms > 0) {
                        const py = getY(p.rms);
                        ctx.strokeStyle = ['#00e676', '#ff9800', '#f44336'][i];
                        ctx.setLineDash([2, 2]);
                        ctx.beginPath(); ctx.moveTo(padding.left, py); ctx.lineTo(padding.left + graphWidth, py); ctx.stroke();
                        ctx.fillStyle = ctx.strokeStyle; ctx.textAlign = 'left';
                        ctx.fillText([9.5, 6, 3][i] + ' pt', padding.left + 5, py - 5);
                    }
                });
            } else {
                const refY = getY(configData.reference_rms);
                ctx.strokeStyle = '#f44336'; ctx.setLineDash([5, 5]);
                ctx.beginPath(); ctx.moveTo(padding.left, refY); ctx.lineTo(padding.left + graphWidth, refY); ctx.stroke();
            }
            const bgY = getY(configData.background_rms);
            ctx.strokeStyle = '#4caf50'; ctx.setLineDash([5, 5]);
            ctx.beginPath(); ctx.moveTo(padding.left, bgY); ctx.lineTo(padding.left + graphWidth, bgY); ctx.stroke();
            ctx.setLineDash([]);
            
            // Halvány RPM görbe
            if (freqData && freqData.length > 0 && configData.rpm_mode > 0) {
                const blades = configData.prop_blades || 2;
                const maxRpm = configData.max_rpm_limit || 10000;
                ctx.strokeStyle = 'rgba(33, 150, 243, 0.25)'; ctx.lineWidth = 1; ctx.setLineDash([2, 2]); ctx.beginPath();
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

            ctx.strokeStyle = '#4169e1'; ctx.lineWidth = 2; ctx.beginPath();
            data.forEach((v, i) => { const x = getX(i); const y = getY(v); if (i === 0) ctx.moveTo(x, y); else ctx.lineTo(x, y); });
            ctx.stroke();
            if (remData && remData.length > 0) {
                ctx.strokeStyle = '#ff9800'; ctx.setLineDash([3, 3]); ctx.beginPath();
                remData.forEach((v, i) => { const x = getX(i); const y = padding.top + graphHeight - (v * (graphHeight / 10)); if (i === 0) ctx.moveTo(x, y); else ctx.lineTo(x, y); });
                ctx.stroke(); ctx.setLineDash([]);
            }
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
                    remBig.style.fontSize = isFinished ? "8em" : "5em";
                    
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
                    if (isPaused) { document.getElementById('status-val-small').innerText = (data.pause_reason && data.pause_reason.length > 0) ? ("PAUSED (" + data.pause_reason + ")") : "PAUSED"; document.getElementById('status-val-small').style.color = "#ff9800"; remBig.style.opacity = (Math.floor(Date.now() / 500) % 2) ? 1 : 0.3; }
                    else if (isRunning) { document.getElementById('status-val-small').innerText = "MEASUREMENT IN PROGRESS..."; document.getElementById('status-val-small').style.color = "#ff9800"; remBig.style.opacity = 1; }
                    else if (isFinished) { document.getElementById('status-val-small').innerText = "MEASUREMENT FINISHED / RESULT"; document.getElementById('status-val-small').style.color = "#00e676"; remBig.style.opacity = 1; }
                    else { document.getElementById('status-val-small').innerText = "IDLE / READY"; document.getElementById('status-val-small').style.color = "#00e676"; remBig.style.opacity = 1; }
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
                const refRms = (configData && configData.reference_rms && configData.reference_rms > 0) ? configData.reference_rms : 30000;
                
                const meterVal = document.getElementById('meter-val');
                const meterFill = document.getElementById('meter-fill');
                const meterRefLine = document.getElementById('meter-ref-line');
                
                if (meterVal) {
                    if (chartMode === 'db') {
                        const curDb = rmsToDb(curRms);
                        meterVal.innerText = Math.round(curDb) + 'dB';
                    } else {
                        meterVal.innerText = curRms > 9999 ? (curRms/1000).toFixed(1) + 'k' : Math.round(curRms);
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
                            remBadge.innerText = "🎮 Remote: Connected";
                            remBadge.style.background = "#1b5e20";
                            remBadge.style.color = "#00e676";
                        } else {
                            const lastSec = (data.remote_last_seen_sec !== undefined && data.remote_last_seen_sec >= 0) ? ` (${data.remote_last_seen_sec}s ago)` : "";
                            remBadge.innerText = "🎮 Remote: Disconnected" + lastSec;
                            remBadge.style.background = "#333";
                            remBadge.style.color = "#888";
                        }
                    }
                }
                if (document.getElementById('sys-remote-status-net-admin')) {
                    if (!data.remote_enabled) {
                        document.getElementById('sys-remote-status-net-admin').innerHTML = "<span style='color:#888;'>Disabled</span>";
                    } else if (data.remote_connected) {
                        document.getElementById('sys-remote-status-net-admin').innerHTML = "<span style='color:#00e676;'>Connected (online)</span>";
                    } else {
                        const lastSec = (data.remote_last_seen_sec !== undefined && data.remote_last_seen_sec >= 0) ? ` (${data.remote_last_seen_sec}s ago)` : "";
                        document.getElementById('sys-remote-status-net-admin').innerHTML = `<span style='color:#ff9800;'>Disconnected / Sleeping${lastSec}</span>`;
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

        async function fetchPilot() {
            try {
                const res = await fetch('/api/pilot');
                const p = await res.json();
                if (document.getElementById('plt-num')) document.getElementById('plt-num').value = p.pilot_number || 1;
                if (document.getElementById('plt-name')) document.getElementById('plt-name').value = p.pilot_name || "";
                if (document.getElementById('plt-round')) document.getElementById('plt-round').value = p.flight_round || "Known 1";
                updatePilotBadge(p.pilot_number, p.pilot_name, p.flight_round);
            } catch (e) { console.error(e); }
        }

        function updatePilotBadge(num, name, round) {
            const badge = document.getElementById('active-pilot-badge');
            if (badge) {
                const n = (name && name.length > 0) ? name : "Pilot #" + num;
                badge.innerText = `🧑‍✈️ #${num}: ${n} (${round || "Known 1"})`;
            }
        }

        async function savePilot() {
            const num = parseInt(document.getElementById('plt-num').value) || 1;
            const name = document.getElementById('plt-name').value;
            const round = document.getElementById('plt-round').value;
            try {
                const formData = new FormData();
                formData.append('pilot_number', num);
                formData.append('pilot_name', name);
                formData.append('flight_round', round);
                const res = await fetch('/api/pilot', { method: 'POST', body: formData });
                const r = await res.json();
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

        let speechRecognizer = null;

        function startVoiceInput() {
            const statusBox = document.getElementById('voice-status');
            const btn = document.getElementById('voice-btn');
            const SpeechRec = window.SpeechRecognition || window.webkitSpeechRecognition;
            if (!SpeechRec) {
                alert("A böngésződ nem támogatja a közvetlen hangfelismerést. Nyisd meg az oldalt Chrome vagy Safari böngészőben!");
                return;
            }

            try {
                if (speechRecognizer) speechRecognizer.abort();
                speechRecognizer = new SpeechRec();
                speechRecognizer.continuous = false;
                speechRecognizer.interimResults = false;
                speechRecognizer.lang = 'hu-HU';

                if (statusBox) {
                    statusBox.innerHTML = "🔴 <b>Hallgatom...</b> Mondd be: <i>pl. 'Hármas pilóta Kovács János Ismert 1'</i>";
                    statusBox.style.display = "block";
                }
                if (btn) btn.style.background = "#880e4f";

                speechRecognizer.onresult = (event) => {
                    const transcript = event.results[0][0].transcript.trim();
                    parseVoiceInput(transcript);
                };

                speechRecognizer.onerror = (event) => {
                    console.error("Speech error:", event.error);
                    if (statusBox) {
                        statusBox.innerHTML = `<span style='color:#f44336;'>Nem sikerült a felismerés (${event.error}). Próbáld újra!</span>`;
                        setTimeout(() => { statusBox.style.display = "none"; }, 3000);
                    }
                    if (btn) btn.style.background = "#e91e63";
                };

                speechRecognizer.onend = () => {
                    if (btn) btn.style.background = "#e91e63";
                };

                speechRecognizer.start();
            } catch (e) {
                console.error(e);
                if (btn) btn.style.background = "#e91e63";
            }
        }

        function startVoiceField(field) {
            const SpeechRec = window.SpeechRecognition || window.webkitSpeechRecognition;
            if (!SpeechRec) { alert("A böngésződ nem támogatja a hangfelismerést."); return; }
            const rec = new SpeechRec();
            rec.lang = 'hu-HU';
            rec.onresult = (e) => {
                const txt = e.results[0][0].transcript.trim();
                if (field === 'name') {
                    const inp = document.getElementById('plt-name');
                    if (inp) { inp.value = txt.charAt(0).toUpperCase() + txt.slice(1); savePilot(); }
                }
            };
            rec.start();
        }

        function parseVoiceInput(text) {
            const statusBox = document.getElementById('voice-status');
            let raw = text.toLowerCase();
            let parsedNum = null;
            let parsedName = "";
            let parsedRound = null;

            const numWords = {
                "egy": 1, "egyes": 1, "kettő": 2, "kettes": 2, "két": 2, "három": 3, "hármas": 3,
                "négy": 4, "négyes": 4, "öt": 5, "ötös": 5, "hat": 6, "hatos": 6,
                "hét": 7, "hetes": 7, "nyolc": 8, "nyolcas": 8, "kilenc": 9, "kilences": 9, "tíz": 10, "tízes": 10
            };

            if (raw.includes("freestyle") || raw.includes("szabad") || raw.includes("zenés") || raw.includes("zene")) {
                parsedRound = "Freestyle";
            } else if (raw.includes("ismeretlen 2") || raw.includes("unknown 2")) {
                parsedRound = "Unknown 2";
            } else if (raw.includes("ismeretlen 1") || raw.includes("unknown 1") || raw.includes("ismeretlen")) {
                parsedRound = "Unknown 1";
            } else if (raw.includes("ismert 2") || raw.includes("known 2")) {
                parsedRound = "Known 2";
            } else if (raw.includes("ismert 1") || raw.includes("known 1") || raw.includes("ismert")) {
                parsedRound = "Known 1";
            } else if (raw.includes("teszt") || raw.includes("test")) {
                parsedRound = "Test";
            }

            const numMatch = raw.match(/\b\d+\b/);
            if (numMatch) {
                parsedNum = parseInt(numMatch[0]);
            } else {
                for (const [w, n] of Object.entries(numWords)) {
                    if (new RegExp(`\\b${w}\\b`).test(raw)) {
                        parsedNum = n;
                        break;
                    }
                }
            }

            let nameClean = text;
            const removePatterns = [
                /\b(pilóta|versenyző|pilot|sorszám|szám|számú)\b/gi,
                /\b(ismert 1|ismert 2|ismeretlen 1|ismeretlen 2|freestyle|teszt|known 1|known 2|unknown 1|unknown 2|test)\b/gi,
                /\b(egy|egyes|kettő|kettes|két|három|hármas|négy|négyes|öt|ötös|hat|hatos|hét|hetes|nyolc|nyolcas|kilenc|kilences|tíz|tízes)\b/gi,
                /\b\d+\b/g
            ];

            removePatterns.forEach(p => {
                nameClean = nameClean.replace(p, "");
            });
            nameClean = nameClean.replace(/[,.-]/g, " ").replace(/\s+/g, " ").trim();

            if (nameClean.length > 0) {
                parsedName = nameClean.split(' ').map(w => w.charAt(0).toUpperCase() + w.slice(1)).join(' ');
            }

            if (parsedNum !== null) {
                const inpNum = document.getElementById('plt-num');
                if (inpNum) inpNum.value = parsedNum;
            }
            if (parsedName.length > 0) {
                const inpName = document.getElementById('plt-name');
                if (inpName) inpName.value = parsedName;
            }
            if (parsedRound !== null) {
                const selRnd = document.getElementById('plt-round');
                if (selRnd) selRnd.value = parsedRound;
            }

            savePilot();

            if (statusBox) {
                statusBox.innerHTML = `✅ <b>Felismerve:</b> "${text}"<br><span style='color:#00e676;'>Beállítva: #${parsedNum || 1} ${parsedName || ""} (${parsedRound || "Known 1"})</span>`;
                setTimeout(() => { statusBox.style.display = "none"; }, 4000);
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
            if (title) title.innerText = `PILOT #${pNum} ${name} | SCORE: ${score.toFixed(1)} | MAX: ${Math.round(maxDb)} dB`;
            try {
                const res = await fetch(`/api/history/detail?idx=${idx}`);
                const data = await res.json();
                if (data && data.curve) {
                    drawChart('histChart', data.curve, data.remaining_curve, data.step || 1, data.paused_curve, data.freq_curve);
                    card.scrollIntoView({ behavior: 'smooth' });
                }
            } catch (e) { console.error(e); }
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
                const dataA = await resA.json();
                const dataB = await resB.json();
                if (dataA && dataA.curve && dataB && dataB.curve) {
                    const card = document.getElementById('history-detail-card');
                    const title = document.getElementById('hist-chart-title');
                    if (card) card.style.display = "block";
                    if (title) title.innerText = `⚖️ COMPARISON: [Flight A: #${dataA.pilot_number || idxA} ${dataA.pilot_name || ''}] vs [Flight B: #${dataB.pilot_number || idxB} ${dataB.pilot_name || ''}]`;
                    
                    drawCompareChart('histChart', dataA, dataB);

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
                            <div>• Pontszám eltérés: <b>${scoreTxt}</b> (A: ${scoreA.toFixed(1)} pt vs B: ${scoreB.toFixed(1)} pt)</div>
                            <div>• Csúcs hangnyomás eltérés: <b>${dbTxt}</b> (A: ${maxDbA.toFixed(1)} dB vs B: ${maxDbB.toFixed(1)} dB)</div>
                        `;
                        diffBox.style.display = "block";
                    }
                    card.scrollIntoView({ behavior: 'smooth' });
                }
            } catch (e) { console.error(e); }
        }

        function drawCompareChart(canvasId, flA, flB) {
            const canvas = document.getElementById(canvasId);
            if (!canvas) return;
            const ctx = canvas.getContext('2d');
            const dpr = window.devicePixelRatio || 1;
            const clientW = canvas.clientWidth || canvas.parentElement.clientWidth || 300;
            const clientH = canvas.clientHeight || canvas.parentElement.clientHeight || 200;
            canvas.width = clientW * dpr;
            canvas.height = clientH * dpr;
            ctx.scale(dpr, dpr);
            ctx.clearRect(0, 0, clientW, clientH);
            const padding = { top: 20, right: 10, bottom: 30, left: 45 };
            const graphWidth = clientW - padding.left - padding.right;
            const graphHeight = clientH - padding.top - padding.bottom;
            if (graphWidth <= 0 || graphHeight <= 0) return;

            const maxLen = Math.max(flA.curve.length, flB.curve.length);
            if (maxLen < 2) return;
            const stepX = graphWidth / (maxLen - 1);
            const getX = (i) => padding.left + i * stepX;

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
                const totalSec = (maxLen * 100) / 1000;
                ctx.fillText('0s', padding.left, padding.top + graphHeight + 15); ctx.fillText(totalSec.toFixed(0) + 's', padding.left + graphWidth, padding.top + graphHeight + 15);

                // Flight B (Narancssárga szaggatott)
                ctx.strokeStyle = '#ff9800'; ctx.lineWidth = 2; ctx.setLineDash([4, 3]); ctx.beginPath();
                flB.curve.forEach((v, i) => { const db = rmsToDb(v); const x = getX(i); const y = getYDb(db); if (i === 0) ctx.moveTo(x, y); else ctx.lineTo(x, y); });
                ctx.stroke();

                // Flight A (Kék folytonos)
                ctx.strokeStyle = '#2196F3'; ctx.lineWidth = 2; ctx.setLineDash([]); ctx.beginPath();
                flA.curve.forEach((v, i) => { const db = rmsToDb(v); const x = getX(i); const y = getYDb(db); if (i === 0) ctx.moveTo(x, y); else ctx.lineTo(x, y); });
                ctx.stroke();
            } else {
                let maxRMS = Math.max(configData.reference_rms * 1.1, 1000);
                flA.curve.forEach(v => { if (v > maxRMS) maxRMS = v; });
                flB.curve.forEach(v => { if (v > maxRMS) maxRMS = v; });
                const getY = (v) => padding.top + graphHeight - (v * (graphHeight / maxRMS));

                ctx.strokeStyle = '#333'; ctx.lineWidth = 1; ctx.beginPath();
                ctx.moveTo(padding.left, padding.top); ctx.lineTo(padding.left, padding.top + graphHeight);
                ctx.lineTo(padding.left + graphWidth, padding.top + graphHeight); ctx.stroke();
                ctx.fillStyle = '#888'; ctx.font = '10px sans-serif'; ctx.textAlign = 'right';
                ctx.fillText(Math.round(maxRMS), padding.left - 5, padding.top + 5); ctx.fillText('0', padding.left - 5, padding.top + graphHeight);
                ctx.textAlign = 'center';
                const totalSec = (maxLen * 100) / 1000;
                ctx.fillText('0s', padding.left, padding.top + graphHeight + 15); ctx.fillText(totalSec.toFixed(0) + 's', padding.left + graphWidth, padding.top + graphHeight + 15);

                // Flight B (Narancs)
                ctx.strokeStyle = '#ff9800'; ctx.lineWidth = 2; ctx.setLineDash([4, 3]); ctx.beginPath();
                flB.curve.forEach((v, i) => { const x = getX(i); const y = getY(v); if (i === 0) ctx.moveTo(x, y); else ctx.lineTo(x, y); });
                ctx.stroke();

                // Flight A (Kék)
                ctx.strokeStyle = '#2196F3'; ctx.lineWidth = 2; ctx.setLineDash([]); ctx.beginPath();
                flA.curve.forEach((v, i) => { const x = getX(i); const y = getY(v); if (i === 0) ctx.moveTo(x, y); else ctx.lineTo(x, y); });
                ctx.stroke();
            }

            // Legend kirajzolása
            ctx.setLineDash([]);
            ctx.fillStyle = '#2196F3'; ctx.fillRect(padding.left + 5, padding.top + 5, 12, 4);
            ctx.fillStyle = '#fff'; ctx.font = '10px sans-serif'; ctx.textAlign = 'left';
            ctx.fillText(`Flight A (#${flA.pilot_number || 'A'})`, padding.left + 22, padding.top + 10);

            ctx.fillStyle = '#ff9800'; ctx.fillRect(padding.left + 110, padding.top + 5, 12, 4);
            ctx.fillStyle = '#fff'; ctx.fillText(`Flight B (#${flB.pilot_number || 'B'})`, padding.left + 127, padding.top + 10);
        }

        function closeHistoryDetail() {
            const card = document.getElementById('history-detail-card');
            const diffBox = document.getElementById('compare-diff-box');
            if (card) card.style.display = "none";
            if (diffBox) diffBox.style.display = "none";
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
        async function retryWifi() {
            const btn = document.getElementById('retry-wifi-btn');
            if(btn) btn.disabled = true;
            try {
                await fetch('/api/retry_wifi', { method: 'POST' });
                alert('WiFi connection attempt started. Please wait about 15 seconds.');
            } catch (e) { alert('Error: ' + e); }
            if(btn) btn.disabled = false;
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

        async function fetchStats() {
            try {
                const response = await fetch('/api/stats');
                const data = await response.json();
                if(document.getElementById('sta-info')) {
                    const sta = data.sta;
                    document.getElementById('sta-info').innerHTML = sta.connected ? 
                        `SSID: ${sta.ssid}<br>IP: ${sta.ip}<br>Jelerősség: ${sta.rssi} dBm` : 
                        (sta.connecting ? `Csatlakozás: <b>${sta.connecting_to}</b>...` : "Nincs csatlakozva külső hálózathoz.");
                    
                    if(document.getElementById('retry-wifi-btn')) {
                        document.getElementById('retry-wifi-btn').style.display = sta.connected ? "none" : "block";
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
        window.onload = () => { fetchConfig(); fetchPilot(); fetchDataLoop(); fetchStats(); setInterval(fetchStats, 5000); };
    </script>
    <div id="debug-log-bar" style="position:fixed; bottom:0; left:0; right:0; background:rgba(0,0,0,0.9); border-top:1px solid #444; color:#00e676; font-family:monospace; font-size:11px; padding:6px 10px; z-index:99999; max-height:75px; overflow-y:auto; box-sizing:border-box;">
        <div style="display:flex; justify-content:space-between; align-items:center; margin-bottom:2px;">
            <span style="color:#ff9800; font-weight:bold;">📱 LIVE DEBUG LOG:</span>
            <span style="color:#888; cursor:pointer;" onclick="document.getElementById('debug-log-content').innerHTML=''">[Törlés]</span>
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
        body { font-family: sans-serif; background: #121212; color: #e0e0e0; margin: 0; padding: 10px; }
        .container { max-width: 500px; margin: auto; }
        h1 { color: #00e676; text-align: center; font-size: 1.5em; margin: 10px 0; }
        .card { background: #1e1e1e; padding: 15px; border-radius: 10px; margin-bottom: 15px; box-shadow: 0 4px 6px rgba(0,0,0,0.3); }
        .score-display { text-align: center; margin: 20px 0; }
        .score-label { font-size: 1em; color: #aaa; margin-bottom: 5px; }
        .score-big { font-size: 5em; font-weight: bold; color: #ff9800; line-height: 1; transition: all 0.3s ease; }
        .blink { animation: blink 1s infinite; }
        @keyframes blink { 0% { opacity: 1; } 50% { opacity: 0; } 100% { opacity: 1; } }
        .tabs { display: flex; margin-bottom: 15px; border-bottom: 1px solid #333; overflow-x: auto; -webkit-overflow-scrolling: touch; scrollbar-width: none; white-space: nowrap; }
        .tabs::-webkit-scrollbar { display: none; }
        .tab { flex: 0 0 auto; padding: 10px 14px; text-align: center; cursor: pointer; color: #888; border-bottom: 2px solid transparent; -webkit-tap-highlight-color: transparent; user-select: none; font-size: 0.95em; }
        .tab.active { color: #00e676; border-bottom-color: #00e676; font-weight: bold; }
        .content { display: none; }
        .content.active { display: block; }
        canvas { width: 100%; height: 200px; background: #1a1a1a; border-radius: 5px; margin-top: 10px; }
        .chart-container { display: flex; gap: 8px; align-items: stretch; margin-top: 5px; height: 200px; width: 100%; box-sizing: border-box; }
        .chart-box { flex: 1; min-width: 0; height: 200px; position: relative; }
        .chart-box canvas { width: 100% !important; height: 200px !important; min-height: 200px; display: block; margin-top: 0; }
        .meter-box { width: 34px; height: 200px; background: #151515; border-radius: 5px; border: 1px solid #333; display: flex; flex-direction: column; align-items: center; padding: 6px 3px; position: relative; box-sizing: border-box; }
        .meter-track { width: 14px; flex: 1; background: #222; border-radius: 4px; position: relative; overflow: hidden; display: flex; flex-direction: column; justify-content: flex-end; }
        .meter-fill { width: 100%; height: 0%; background: #00e676; border-radius: 4px; transition: height 0.15s ease, background 0.15s ease; }
        .meter-ref-line { position: absolute; left: 0; right: 0; height: 2px; background: #f44336; z-index: 2; box-shadow: 0 0 3px #f44336; }
        .meter-label { font-size: 8px; color: #888; text-align: center; margin-top: 4px; writing-mode: vertical-rl; transform: rotate(180deg); letter-spacing: 1px; }
        .meter-val { font-size: 8px; color: #fff; font-weight: bold; margin-bottom: 2px; text-align: center; }
        .btn { background: #00e676; color: black; border: none; padding: 12px; border-radius: 5px; cursor: pointer; width: 100%; font-size: 1em; font-weight: bold; margin-top: 10px; -webkit-user-select: none; -webkit-touch-callout: none; user-select: none; }
        .btn-stop { background: #f44336; color: #fff; }
        .btn-pause { background: #ff9800; color: #fff; }
        .btn-group { display: flex; gap: 10px; margin-top: 15px; }
        .btn-group .btn { margin-top: 0; }
    </style>
</head>
<body>
    <div class="container">
        <h1>IMACnoise S3</h1>
        
        <div class="tabs">
            <div class="tab active" onclick="showTab('live')">Measurement</div>
            <div class="tab" onclick="showTab('pilots')">Pilots</div>
            <div class="tab" onclick="showTab('history')">History</div>
            <div class="tab" onclick="showTab('spectrum')">Spectrum</div>
            <div class="tab" onclick="showTab('doppler')">Speed</div>
            <div class="tab" onclick="showTab('network')">Network</div>
        </div>
        
        <div id="live" class="content active">
            <div style="display:flex; justify-content:space-between; align-items:center; background:#1e1e1e; padding:8px 12px; border-radius:8px; margin-bottom:10px; font-size:0.9em; border:1px solid #333;">
                <span id="active-pilot-badge" style="color:#00e676; font-weight:bold;">🧑‍✈️ #1: Pilot #1 (Known 1)</span>
                <a href="javascript:void(0)" onclick="showTab('pilots')" style="color:#2196F3; text-decoration:none; font-size:0.85em; font-weight:bold; margin-left:8px;">[Change]</a>
            </div>
            <div class="score-display">
                <div class="score-label">CURRENT SCORE</div>
                <div id="rem-val-big" class="score-big">-</div>
                <div id="rpm-val-display" style="font-size: 1.8em; color: #2196F3; font-weight: bold; display: none; margin-top: 5px; background: rgba(33, 150, 243, 0.1); border-radius: 10px; padding: 5px;">0 RPM</div>
                <div id="status-val-small" style="font-size: 0.9em; margin-top: 10px; color: #00e676;">IDLE</div>
                <div id="remote-status-badge" style="display: none; font-size: 0.8em; margin-top: 6px; padding: 3px 8px; border-radius: 12px; background: #333; color: #888;">🎮 Remote: Disconnected</div>
                <div id="cloud-status-msg" style="text-align: center; margin-top: 10px; font-weight: bold; font-size: 0.85em; display: none;"></div>
            </div>
            <div class="card" style="padding: 10px; background: #1a1a1a;">
                <div style="display:flex; justify-content:space-between; align-items:center; margin-bottom:5px;">
                    <span style="font-size:0.8em; color:#888; font-weight:bold;" id="chart-scale-label">NOISE CURVE (RMS)</span>
                    <div style="display:flex; gap:4px;">
                        <button id="btn-scale-rms" onclick="setChartMode('rms')" style="background:#2196F3; color:white; border:none; padding:3px 8px; border-radius:4px; font-size:0.75em; cursor:pointer; font-weight:bold;">RMS</button>
                        <button id="btn-scale-db" onclick="setChartMode('db')" style="background:#333; color:#aaa; border:none; padding:3px 8px; border-radius:4px; font-size:0.75em; cursor:pointer; font-weight:bold;">dB SPL</button>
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
                        <div class="meter-label" id="meter-unit-label">LEVEL</div>
                    </div>
                </div>
            </div>

            <div id="controls-idle">
                <button class="btn" onclick="startMeasurement()">START MEASUREMENT</button>
            </div>
            <div id="controls-running" style="display:none;">
                <div class="btn-group" style="display: flex; gap: 10px;">
                    <button id="pause-btn" class="btn btn-pause" onclick="pauseMeasurement()">PAUSE</button>
                    <button id="stop-btn" class="btn btn-stop" onclick="stopMeasurement()">STOP</button>
                </div>
            </div>
            <div id="controls-finished" style="display:none;">
                <button class="btn" onclick="ackMeasurement()" style="background:#2196F3;">BACK / NEW MEASUREMENT</button>
            </div>
        </div>

        <div id="pilots" class="content">
            <div class="card">
                <div style="display:flex; justify-content:space-between; align-items:center; margin-bottom:12px;">
                    <div style="color: #00e676; font-weight: bold; font-size:1.1em;">🧑‍✈️ Pilot & Flight Registration</div>
                    <button id="voice-btn" class="btn" style="width:auto; margin-top:0; padding:6px 12px; font-size:0.85em; background:#e91e63; color:#fff;" onclick="startVoiceInput()">🎙️ DIKTÁLÁS</button>
                </div>
                
                <div id="voice-status" style="display:none; padding:8px 12px; background:#2a1122; border:1px solid #e91e63; border-radius:6px; margin-bottom:12px; font-size:0.85em; color:#ff80ab; text-align:center;">
                    🔴 <b>Hallgatom...</b> Mondd be a nevet vagy számot! (pl. <i>"Hármas pilóta Kovács János Ismert 1"</i>)
                </div>

                <div class="form-group">
                    <label>Pilot Number (Sorszám)</label>
                    <div style="display:flex; gap:6px;">
                        <button class="btn" style="width:50px; margin-top:0; background:#333; color:#fff;" onclick="stepPilotNum(-1)">-1</button>
                        <input type="number" id="plt-num" min="1" max="999" value="1" style="text-align:center; font-size:1.2em; font-weight:bold;">
                        <button class="btn" style="width:50px; margin-top:0; background:#333; color:#fff;" onclick="stepPilotNum(1)">+1</button>
                    </div>
                </div>
                <div class="form-group">
                    <label>Pilot Name (Név)</label>
                    <div style="display:flex; gap:6px;">
                        <input type="text" id="plt-name" placeholder="pl. Kovács János">
                        <button class="btn" style="width:45px; margin-top:0; background:#333; color:#ff80ab; font-size:1.1em;" title="Név diktálása" onclick="startVoiceField('name')">🎙️</button>
                    </div>
                </div>
                <div class="form-group">
                    <label>Flight Round / Category (Forduló)</label>
                    <select id="plt-round">
                        <option value="Known 1">Known 1 (Ismert 1)</option>
                        <option value="Known 2">Known 2 (Ismert 2)</option>
                        <option value="Unknown 1">Unknown 1 (Ismeretlen 1)</option>
                        <option value="Unknown 2">Unknown 2 (Ismeretlen 2)</option>
                        <option value="Freestyle">Freestyle (Zenés kűr)</option>
                        <option value="Test">Test Flight (Teszt)</option>
                    </select>
                </div>
                <div class="btn-group" style="display:flex; gap:10px;">
                    <button class="btn" onclick="savePilot()" style="background:#00e676; color:#000;">💾 ASSIGN TO FLIGHT</button>
                    <button class="btn" onclick="nextPilot()" style="background:#2196F3; color:#fff;">⏩ NEXT PILOT (+1)</button>
                </div>
                <div id="pilot-save-msg" style="margin-top:10px; text-align:center; font-weight:bold; font-size:0.9em; display:none;"></div>
            </div>
            <div class="card">
                <div style="color:#2196F3; font-weight:bold; margin-bottom:6px;">🎙️ Hangfelismerés és Diktálás Info</div>
                <div style="font-size:0.85em; line-height:1.6; color:#bbb;">
                    A <b>DIKTÁLÁS</b> gombbal egyszerre is bemondhatod a telefonodnak: pl. <i>„Ötös pilóta Nagy Péter Freestyle”</i>. A rendszer automatikusan kinyeri a sorszámot (5), a nevet (Nagy Péter) és a kategóriát, majd hozzárendeli a repüléshez.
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

            <div id="history-detail-card" class="card" style="display:none; padding:10px; background:#1a1a1a;">
                <div style="display:flex; justify-content:space-between; align-items:center; margin-bottom:6px;">
                    <span id="hist-chart-title" style="color:#00e676; font-weight:bold; font-size:0.9em;">SELECTED FLIGHT CURVE</span>
                    <button onclick="closeHistoryDetail()" style="background:#333; color:#aaa; border:none; padding:2px 8px; border-radius:4px; font-size:0.8em; cursor:pointer;">✖ Close</button>
                </div>
                <div class="chart-container" style="height:200px;">
                    <div class="chart-box" style="height:200px;">
                        <canvas id="histChart"></canvas>
                    </div>
                </div>
            </div>
        </div>

        <div id="spectrum" class="content">
            <div class="card">
                <canvas id="spectrumChart"></canvas>
            </div>
            <div id="spectrum-info" class="info" style="text-align:center; color:#00e676; font-weight:bold;">
                Engine Sound Analyzer <span id="spec-rpm-val" style="color: #2196F3; margin-left: 10px;"></span>
            </div>
            <div class="info" style="margin-top:10px; text-align:center;">
                The graph shows the frequency composition of the sound (0-8000 Hz).
            </div>
        </div>

        <div id="doppler" class="content">
            <div class="card">
                <div class="stats">
                    <div class="stat-item">Max Speed<br><span id="doppler-max-speed" class="stat-value">0 km/h</span></div>
                    <div class="stat-item">Center Freq<br><span id="doppler-center-freq" class="stat-value">0 Hz</span></div>
                </div>
                <canvas id="dopplerChart"></canvas>
            </div>
            <div class="info" style="margin-top:10px; text-align:center;">
                Estimation of model speed based on Doppler effect.
            </div>
        </div>

        <div id="network" class="content">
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
            <div class="card">
                <h3 style="margin:0 0 10px 0; color:#00e676; font-size: 1em;">Recent Visitors</h3>
                <div id="visitor-log" style="font-size:0.85em; color:#bbb;"></div>
            </div>
        </div>

        <div style="text-align: center; margin-top: 30px; border-top: 1px solid #333; padding-top: 10px;">
            <a href="/admin" style="color: #444; text-decoration: none; font-size: 0.8em;">Administration Panel</a>
        </div>
    </div>

    <script>
        function showTab(id) {
            document.querySelectorAll('.content').forEach(c => c.classList.remove('active'));
            document.querySelectorAll('.tab').forEach(t => t.classList.remove('active'));
            document.getElementById(id).classList.add('active');
            if(event && event.target) event.target.classList.add('active');
            if(id === 'history') fetchHistory();
            if(id === 'pilots') fetchPilot();
        }

        let configData = { reference_rms: 30000, background_rms: 500, min_freq: 100, max_freq: 5000 };
        let chartMode = 'rms'; // 'rms' vagy 'db'
        let lastCurveData = null, lastRemData = null, lastStep = 1, lastPausedData = null, lastFreqData = null;

        function rmsToDb(rms) {
            if (!rms || rms < 1) return 30.0;
            let db = 120.0 + 20.0 * Math.log10(rms / 32767.0);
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
            }
        }

        function drawChart(canvasId, data, remData, step, pausedData, freqData) {
            lastCurveData = data; lastRemData = remData; lastStep = step; lastPausedData = pausedData; lastFreqData = freqData;
            const canvas = document.getElementById(canvasId);
            if (!canvas) return;
            const ctx = canvas.getContext('2d');
            const dpr = window.devicePixelRatio || 1;
            const clientW = canvas.clientWidth || canvas.parentElement.clientWidth || 300;
            const clientH = canvas.clientHeight || canvas.parentElement.clientHeight || 200;
            canvas.width = clientW * dpr;
            canvas.height = clientH * dpr;
            ctx.scale(dpr, dpr);
            ctx.clearRect(0, 0, clientW, clientH);
            const padding = { top: 20, right: 10, bottom: 30, left: 45 };
            const graphWidth = clientW - padding.left - padding.right;
            const graphHeight = clientH - padding.top - padding.bottom;
            if (graphWidth <= 0 || graphHeight <= 0) return;
            if (!data || data.length < 2) return;

            const stepX = graphWidth / (data.length - 1);
            const getX = (i) => padding.left + i * stepX;

            // Szünetek kirajzolása a háttérre
            if (pausedData && pausedData.length > 0) {
                ctx.fillStyle = 'rgba(200, 200, 200, 0.2)';
                let inPause = false;
                let startX = 0;
                for (let i = 0; i < pausedData.length; i++) {
                    if (pausedData[i] && !inPause) {
                        inPause = true;
                        startX = getX(i);
                    } else if (!pausedData[i] && inPause) {
                        inPause = false;
                        let endX = getX(i);
                        ctx.fillRect(startX, padding.top, endX - startX, graphHeight);
                        ctx.strokeStyle = 'rgba(150, 150, 150, 0.5)';
                        ctx.setLineDash([2, 2]);
                        ctx.beginPath(); ctx.moveTo(startX, padding.top); ctx.lineTo(startX, padding.top + graphHeight); ctx.stroke();
                        ctx.beginPath(); ctx.moveTo(endX, padding.top); ctx.lineTo(endX, padding.top + graphHeight); ctx.stroke();
                        ctx.setLineDash([]);
                    }
                }
                if (inPause) {
                    let endX = getX(pausedData.length - 1);
                    ctx.fillRect(startX, padding.top, endX - startX, graphHeight);
                }
            }

            // --- dB SPL NÉZET ---
            if (chartMode === 'db') {
                const minDb = 40;
                const maxDb = 120;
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
                const totalSec = (data.length * 100 * (step || 1)) / 1000; 
                ctx.fillText('0s', padding.left, padding.top + graphHeight + 15); ctx.fillText(totalSec.toFixed(0) + 's', padding.left + graphWidth, padding.top + graphHeight + 15);

                // Referencia vonal dB-ben
                const refDb = rmsToDb(configData.reference_rms);
                const refY = getYDb(refDb);
                ctx.strokeStyle = '#f44336'; ctx.setLineDash([5, 5]);
                ctx.beginPath(); ctx.moveTo(padding.left, refY); ctx.lineTo(padding.left + graphWidth, refY); ctx.stroke();
                ctx.fillStyle = '#f44336'; ctx.textAlign = 'left';
                ctx.fillText('Ref: ' + Math.round(refDb) + 'dB', padding.left + 5, refY - 4);

                // Alapzaj vonal dB-ben
                const bgDb = rmsToDb(configData.background_rms);
                const bgY = getYDb(bgDb);
                ctx.strokeStyle = '#4caf50'; ctx.setLineDash([5, 5]);
                ctx.beginPath(); ctx.moveTo(padding.left, bgY); ctx.lineTo(padding.left + graphWidth, bgY); ctx.stroke();
                ctx.setLineDash([]);

                // Halvány RPM görbe
                if (freqData && freqData.length > 0 && configData.rpm_mode > 0) {
                    const blades = configData.prop_blades || 2;
                    const maxRpm = configData.max_rpm_limit || 10000;
                    ctx.strokeStyle = 'rgba(33, 150, 243, 0.25)'; ctx.lineWidth = 1; ctx.setLineDash([2, 2]); ctx.beginPath();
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

                // dB SPL Hangnyomás görbe
                ctx.strokeStyle = '#00e676'; ctx.lineWidth = 2; ctx.beginPath();
                data.forEach((v, i) => { 
                    const db = rmsToDb(v);
                    const x = getX(i); 
                    const y = getYDb(db); 
                    if (i === 0) ctx.moveTo(x, y); else ctx.lineTo(x, y); 
                });
                ctx.stroke();

                if (remData && remData.length > 0) {
                    ctx.strokeStyle = '#ff9800'; ctx.setLineDash([3, 3]); ctx.beginPath();
                    remData.forEach((v, i) => { const x = getX(i); const y = padding.top + graphHeight - (v * (graphHeight / 10)); if (i === 0) ctx.moveTo(x, y); else ctx.lineTo(x, y); });
                    ctx.stroke(); ctx.setLineDash([]);
                }
                return;
            }

            // --- RMS NÉZET ---
            let maxRMS = configData.reference_rms * 1.1;
            if (maxRMS < 1000) maxRMS = 1000;
            for (let i = 0; i < data.length; i++) {
                if (data[i] > maxRMS) maxRMS = data[i];
            }
            const getY = (v) => padding.top + graphHeight - (v * (graphHeight / maxRMS));

            ctx.strokeStyle = '#333'; ctx.lineWidth = 1; ctx.beginPath();
            ctx.moveTo(padding.left, padding.top); ctx.lineTo(padding.left, padding.top + graphHeight);
            ctx.lineTo(padding.left + graphWidth, padding.top + graphHeight); ctx.stroke();
            ctx.fillStyle = '#888'; ctx.font = '10px sans-serif'; ctx.textAlign = 'right';
            ctx.fillText(Math.round(maxRMS), padding.left - 5, padding.top + 5); ctx.fillText('0', padding.left - 5, padding.top + graphHeight);
            ctx.textAlign = 'center';
            const totalSec = (data.length * 100 * (step || 1)) / 1000; 
            ctx.fillText('0s', padding.left, padding.top + graphHeight + 15); ctx.fillText(totalSec.toFixed(0) + 's', padding.left + graphWidth, padding.top + graphHeight + 15);
            ctx.lineWidth = 1;
            
            // 3-pontos kalibrációs vonalak rajzolása
            if (configData.trained_points) {
                configData.trained_points.forEach((p, i) => {
                    if (p.rms > 0) {
                        const py = getY(p.rms);
                        ctx.strokeStyle = ['#00e676', '#ff9800', '#f44336'][i];
                        ctx.setLineDash([2, 2]);
                        ctx.beginPath(); ctx.moveTo(padding.left, py); ctx.lineTo(padding.left + graphWidth, py); ctx.stroke();
                        ctx.fillStyle = ctx.strokeStyle; ctx.textAlign = 'left';
                        ctx.fillText([9.5, 6, 3][i] + ' pt', padding.left + 5, py - 5);
                    }
                });
            } else {
                const refY = getY(configData.reference_rms);
                ctx.strokeStyle = '#f44336'; ctx.setLineDash([5, 5]);
                ctx.beginPath(); ctx.moveTo(padding.left, refY); ctx.lineTo(padding.left + graphWidth, refY); ctx.stroke();
            }
            const bgY = getY(configData.background_rms);
            ctx.strokeStyle = '#4caf50'; ctx.setLineDash([5, 5]);
            ctx.beginPath(); ctx.moveTo(padding.left, bgY); ctx.lineTo(padding.left + graphWidth, bgY); ctx.stroke();
            ctx.setLineDash([]);
            
            // Halvány RPM görbe
            if (freqData && freqData.length > 0 && configData.rpm_mode > 0) {
                const blades = configData.prop_blades || 2;
                const maxRpm = configData.max_rpm_limit || 10000;
                ctx.strokeStyle = 'rgba(33, 150, 243, 0.25)'; ctx.lineWidth = 1; ctx.setLineDash([2, 2]); ctx.beginPath();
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

            ctx.strokeStyle = '#4169e1'; ctx.lineWidth = 2; ctx.beginPath();
            data.forEach((v, i) => { const x = getX(i); const y = getY(v); if (i === 0) ctx.moveTo(x, y); else ctx.lineTo(x, y); });
            ctx.stroke();
            if (remData && remData.length > 0) {
                ctx.strokeStyle = '#ff9800'; ctx.setLineDash([3, 3]); ctx.beginPath();
                remData.forEach((v, i) => { const x = getX(i); const y = padding.top + graphHeight - (v * (graphHeight / 10)); if (i === 0) ctx.moveTo(x, y); else ctx.lineTo(x, y); });
                ctx.stroke(); ctx.setLineDash([]);
            }
        }

        async function fetchPilot() {
            try {
                const res = await fetch('/api/pilot');
                const p = await res.json();
                if (document.getElementById('plt-num')) document.getElementById('plt-num').value = p.pilot_number || 1;
                if (document.getElementById('plt-name')) document.getElementById('plt-name').value = p.pilot_name || "";
                if (document.getElementById('plt-round')) document.getElementById('plt-round').value = p.flight_round || "Known 1";
                updatePilotBadge(p.pilot_number, p.pilot_name, p.flight_round);
            } catch (e) { console.error(e); }
        }

        function updatePilotBadge(num, name, round) {
            const badge = document.getElementById('active-pilot-badge');
            if (badge) {
                const n = (name && name.length > 0) ? name : "Pilot #" + num;
                badge.innerText = `🧑‍✈️ #${num}: ${n} (${round || "Known 1"})`;
            }
        }

        async function savePilot() {
            const num = parseInt(document.getElementById('plt-num').value) || 1;
            const name = document.getElementById('plt-name').value;
            const round = document.getElementById('plt-round').value;
            try {
                const formData = new FormData();
                formData.append('pilot_number', num);
                formData.append('pilot_name', name);
                formData.append('flight_round', round);
                const res = await fetch('/api/pilot', { method: 'POST', body: formData });
                const r = await res.json();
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

        let speechRecognizer = null;

        function startVoiceInput() {
            const statusBox = document.getElementById('voice-status');
            const btn = document.getElementById('voice-btn');
            const SpeechRec = window.SpeechRecognition || window.webkitSpeechRecognition;
            if (!SpeechRec) {
                alert("A böngésződ nem támogatja a közvetlen hangfelismerést. Nyisd meg az oldalt Chrome vagy Safari böngészőben!");
                return;
            }

            try {
                if (speechRecognizer) speechRecognizer.abort();
                speechRecognizer = new SpeechRec();
                speechRecognizer.continuous = false;
                speechRecognizer.interimResults = false;
                speechRecognizer.lang = 'hu-HU';

                if (statusBox) {
                    statusBox.innerHTML = "🔴 <b>Hallgatom...</b> Mondd be: <i>pl. 'Hármas pilóta Kovács János Ismert 1'</i>";
                    statusBox.style.display = "block";
                }
                if (btn) btn.style.background = "#880e4f";

                speechRecognizer.onresult = (event) => {
                    const transcript = event.results[0][0].transcript.trim();
                    parseVoiceInput(transcript);
                };

                speechRecognizer.onerror = (event) => {
                    console.error("Speech error:", event.error);
                    if (statusBox) {
                        statusBox.innerHTML = `<span style='color:#f44336;'>Nem sikerült a felismerés (${event.error}). Próbáld újra!</span>`;
                        setTimeout(() => { statusBox.style.display = "none"; }, 3000);
                    }
                    if (btn) btn.style.background = "#e91e63";
                };

                speechRecognizer.onend = () => {
                    if (btn) btn.style.background = "#e91e63";
                };

                speechRecognizer.start();
            } catch (e) {
                console.error(e);
                if (btn) btn.style.background = "#e91e63";
            }
        }

        function startVoiceField(field) {
            const SpeechRec = window.SpeechRecognition || window.webkitSpeechRecognition;
            if (!SpeechRec) { alert("A böngésződ nem támogatja a hangfelismerést."); return; }
            const rec = new SpeechRec();
            rec.lang = 'hu-HU';
            rec.onresult = (e) => {
                const txt = e.results[0][0].transcript.trim();
                if (field === 'name') {
                    const inp = document.getElementById('plt-name');
                    if (inp) { inp.value = txt.charAt(0).toUpperCase() + txt.slice(1); savePilot(); }
                }
            };
            rec.start();
        }

        function parseVoiceInput(text) {
            const statusBox = document.getElementById('voice-status');
            let raw = text.toLowerCase();
            let parsedNum = null;
            let parsedName = "";
            let parsedRound = null;

            const numWords = {
                "egy": 1, "egyes": 1, "kettő": 2, "kettes": 2, "két": 2, "három": 3, "hármas": 3,
                "négy": 4, "négyes": 4, "öt": 5, "ötös": 5, "hat": 6, "hatos": 6,
                "hét": 7, "hetes": 7, "nyolc": 8, "nyolcas": 8, "kilenc": 9, "kilences": 9, "tíz": 10, "tízes": 10
            };

            if (raw.includes("freestyle") || raw.includes("szabad") || raw.includes("zenés") || raw.includes("zene")) {
                parsedRound = "Freestyle";
            } else if (raw.includes("ismeretlen 2") || raw.includes("unknown 2")) {
                parsedRound = "Unknown 2";
            } else if (raw.includes("ismeretlen 1") || raw.includes("unknown 1") || raw.includes("ismeretlen")) {
                parsedRound = "Unknown 1";
            } else if (raw.includes("ismert 2") || raw.includes("known 2")) {
                parsedRound = "Known 2";
            } else if (raw.includes("ismert 1") || raw.includes("known 1") || raw.includes("ismert")) {
                parsedRound = "Known 1";
            } else if (raw.includes("teszt") || raw.includes("test")) {
                parsedRound = "Test";
            }

            const numMatch = raw.match(/\b\d+\b/);
            if (numMatch) {
                parsedNum = parseInt(numMatch[0]);
            } else {
                for (const [w, n] of Object.entries(numWords)) {
                    if (new RegExp(`\\b${w}\\b`).test(raw)) {
                        parsedNum = n;
                        break;
                    }
                }
            }

            let nameClean = text;
            const removePatterns = [
                /\b(pilóta|versenyző|pilot|sorszám|szám|számú)\b/gi,
                /\b(ismert 1|ismert 2|ismeretlen 1|ismeretlen 2|freestyle|teszt|known 1|known 2|unknown 1|unknown 2|test)\b/gi,
                /\b(egy|egyes|kettő|kettes|két|három|hármas|négy|négyes|öt|ötös|hat|hatos|hét|hetes|nyolc|nyolcas|kilenc|kilences|tíz|tízes)\b/gi,
                /\b\d+\b/g
            ];

            removePatterns.forEach(p => {
                nameClean = nameClean.replace(p, "");
            });
            nameClean = nameClean.replace(/[,.-]/g, " ").replace(/\s+/g, " ").trim();

            if (nameClean.length > 0) {
                parsedName = nameClean.split(' ').map(w => w.charAt(0).toUpperCase() + w.slice(1)).join(' ');
            }

            if (parsedNum !== null) {
                const inpNum = document.getElementById('plt-num');
                if (inpNum) inpNum.value = parsedNum;
            }
            if (parsedName.length > 0) {
                const inpName = document.getElementById('plt-name');
                if (inpName) inpName.value = parsedName;
            }
            if (parsedRound !== null) {
                const selRnd = document.getElementById('plt-round');
                if (selRnd) selRnd.value = parsedRound;
            }

            savePilot();

            if (statusBox) {
                statusBox.innerHTML = `✅ <b>Felismerve:</b> "${text}"<br><span style='color:#00e676;'>Beállítva: #${parsedNum || 1} ${parsedName || ""} (${parsedRound || "Known 1"})</span>`;
                setTimeout(() => { statusBox.style.display = "none"; }, 4000);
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
            if (title) title.innerText = `PILOT #${pNum} ${name} | SCORE: ${score.toFixed(1)} | MAX: ${Math.round(maxDb)} dB`;
            try {
                const res = await fetch(`/api/history/detail?idx=${idx}`);
                const data = await res.json();
                if (data && data.curve) {
                    drawChart('histChart', data.curve, data.remaining_curve, data.step || 1, data.paused_curve, data.freq_curve);
                    card.scrollIntoView({ behavior: 'smooth' });
                }
            } catch (e) { console.error(e); }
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
                const dataA = await resA.json();
                const dataB = await resB.json();
                if (dataA && dataA.curve && dataB && dataB.curve) {
                    const card = document.getElementById('history-detail-card');
                    const title = document.getElementById('hist-chart-title');
                    if (card) card.style.display = "block";
                    if (title) title.innerText = `⚖️ COMPARISON: [Flight A: #${dataA.pilot_number || idxA} ${dataA.pilot_name || ''}] vs [Flight B: #${dataB.pilot_number || idxB} ${dataB.pilot_name || ''}]`;
                    
                    drawCompareChart('histChart', dataA, dataB);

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
                            <div>• Pontszám eltérés: <b>${scoreTxt}</b> (A: ${scoreA.toFixed(1)} pt vs B: ${scoreB.toFixed(1)} pt)</div>
                            <div>• Csúcs hangnyomás eltérés: <b>${dbTxt}</b> (A: ${maxDbA.toFixed(1)} dB vs B: ${maxDbB.toFixed(1)} dB)</div>
                        `;
                        diffBox.style.display = "block";
                    }
                    card.scrollIntoView({ behavior: 'smooth' });
                }
            } catch (e) { console.error(e); }
        }

        function drawCompareChart(canvasId, flA, flB) {
            const canvas = document.getElementById(canvasId);
            if (!canvas) return;
            const ctx = canvas.getContext('2d');
            const dpr = window.devicePixelRatio || 1;
            const clientW = canvas.clientWidth || canvas.parentElement.clientWidth || 300;
            const clientH = canvas.clientHeight || canvas.parentElement.clientHeight || 200;
            canvas.width = clientW * dpr;
            canvas.height = clientH * dpr;
            ctx.scale(dpr, dpr);
            ctx.clearRect(0, 0, clientW, clientH);
            const padding = { top: 20, right: 10, bottom: 30, left: 45 };
            const graphWidth = clientW - padding.left - padding.right;
            const graphHeight = clientH - padding.top - padding.bottom;
            if (graphWidth <= 0 || graphHeight <= 0) return;

            const maxLen = Math.max(flA.curve.length, flB.curve.length);
            if (maxLen < 2) return;
            const stepX = graphWidth / (maxLen - 1);
            const getX = (i) => padding.left + i * stepX;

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
                const totalSec = (maxLen * 100) / 1000;
                ctx.fillText('0s', padding.left, padding.top + graphHeight + 15); ctx.fillText(totalSec.toFixed(0) + 's', padding.left + graphWidth, padding.top + graphHeight + 15);

                // Flight B (Narancssárga szaggatott)
                ctx.strokeStyle = '#ff9800'; ctx.lineWidth = 2; ctx.setLineDash([4, 3]); ctx.beginPath();
                flB.curve.forEach((v, i) => { const db = rmsToDb(v); const x = getX(i); const y = getYDb(db); if (i === 0) ctx.moveTo(x, y); else ctx.lineTo(x, y); });
                ctx.stroke();

                // Flight A (Kék folytonos)
                ctx.strokeStyle = '#2196F3'; ctx.lineWidth = 2; ctx.setLineDash([]); ctx.beginPath();
                flA.curve.forEach((v, i) => { const db = rmsToDb(v); const x = getX(i); const y = getYDb(db); if (i === 0) ctx.moveTo(x, y); else ctx.lineTo(x, y); });
                ctx.stroke();
            } else {
                let maxRMS = Math.max(configData.reference_rms * 1.1, 1000);
                flA.curve.forEach(v => { if (v > maxRMS) maxRMS = v; });
                flB.curve.forEach(v => { if (v > maxRMS) maxRMS = v; });
                const getY = (v) => padding.top + graphHeight - (v * (graphHeight / maxRMS));

                ctx.strokeStyle = '#333'; ctx.lineWidth = 1; ctx.beginPath();
                ctx.moveTo(padding.left, padding.top); ctx.lineTo(padding.left, padding.top + graphHeight);
                ctx.lineTo(padding.left + graphWidth, padding.top + graphHeight); ctx.stroke();
                ctx.fillStyle = '#888'; ctx.font = '10px sans-serif'; ctx.textAlign = 'right';
                ctx.fillText(Math.round(maxRMS), padding.left - 5, padding.top + 5); ctx.fillText('0', padding.left - 5, padding.top + graphHeight);
                ctx.textAlign = 'center';
                const totalSec = (maxLen * 100) / 1000;
                ctx.fillText('0s', padding.left, padding.top + graphHeight + 15); ctx.fillText(totalSec.toFixed(0) + 's', padding.left + graphWidth, padding.top + graphHeight + 15);

                // Flight B (Narancs)
                ctx.strokeStyle = '#ff9800'; ctx.lineWidth = 2; ctx.setLineDash([4, 3]); ctx.beginPath();
                flB.curve.forEach((v, i) => { const x = getX(i); const y = getY(v); if (i === 0) ctx.moveTo(x, y); else ctx.lineTo(x, y); });
                ctx.stroke();

                // Flight A (Kék)
                ctx.strokeStyle = '#2196F3'; ctx.lineWidth = 2; ctx.setLineDash([]); ctx.beginPath();
                flA.curve.forEach((v, i) => { const x = getX(i); const y = getY(v); if (i === 0) ctx.moveTo(x, y); else ctx.lineTo(x, y); });
                ctx.stroke();
            }

            // Legend kirajzolása
            ctx.setLineDash([]);
            ctx.fillStyle = '#2196F3'; ctx.fillRect(padding.left + 5, padding.top + 5, 12, 4);
            ctx.fillStyle = '#fff'; ctx.font = '10px sans-serif'; ctx.textAlign = 'left';
            ctx.fillText(`Flight A (#${flA.pilot_number || 'A'})`, padding.left + 22, padding.top + 10);

            ctx.fillStyle = '#ff9800'; ctx.fillRect(padding.left + 110, padding.top + 5, 12, 4);
            ctx.fillStyle = '#fff'; ctx.fillText(`Flight B (#${flB.pilot_number || 'B'})`, padding.left + 127, padding.top + 10);
        }

        function closeHistoryDetail() {
            const card = document.getElementById('history-detail-card');
            const diffBox = document.getElementById('compare-diff-box');
            if (card) card.style.display = "none";
            if (diffBox) diffBox.style.display = "none";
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
                    remBig.style.fontSize = isFinished ? "8em" : "5em";
                    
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
                    if (isPaused) { document.getElementById('status-val-small').innerText = (data.pause_reason && data.pause_reason.length > 0) ? ("PAUSED (" + data.pause_reason + ")") : "PAUSED"; document.getElementById('status-val-small').style.color = "#ff9800"; remBig.style.opacity = (Math.floor(Date.now() / 500) % 2) ? 1 : 0.3; }
                    else if (isRunning) { document.getElementById('status-val-small').innerText = "MEASUREMENT IN PROGRESS..."; document.getElementById('status-val-small').style.color = "#ff9800"; remBig.style.opacity = 1; }
                    else if (isFinished) { document.getElementById('status-val-small').innerText = "MEASUREMENT FINISHED / RESULT"; document.getElementById('status-val-small').style.color = "#00e676"; remBig.style.opacity = 1; }
                    else { document.getElementById('status-val-small').innerText = "IDLE / READY"; document.getElementById('status-val-small').style.color = "#00e676"; remBig.style.opacity = 1; }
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
                const refRms = (configData && configData.reference_rms && configData.reference_rms > 0) ? configData.reference_rms : 30000;
                
                const meterVal = document.getElementById('meter-val');
                const meterFill = document.getElementById('meter-fill');
                const meterRefLine = document.getElementById('meter-ref-line');
                
                if (meterVal) {
                    if (chartMode === 'db') {
                        const curDb = rmsToDb(curRms);
                        meterVal.innerText = Math.round(curDb) + 'dB';
                    } else {
                        meterVal.innerText = curRms > 9999 ? (curRms/1000).toFixed(1) + 'k' : Math.round(curRms);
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
                            remBadge.innerText = "🎮 Remote: Connected";
                            remBadge.style.background = "#1b5e20";
                            remBadge.style.color = "#00e676";
                        } else {
                            const lastSec = (data.remote_last_seen_sec !== undefined && data.remote_last_seen_sec >= 0) ? ` (${data.remote_last_seen_sec}s ago)` : "";
                            remBadge.innerText = "🎮 Remote: Disconnected" + lastSec;
                            remBadge.style.background = "#333";
                            remBadge.style.color = "#888";
                        }
                    }
                }
                if (document.getElementById('sys-remote-status-net-admin')) {
                    if (!data.remote_enabled) {
                        document.getElementById('sys-remote-status-net-admin').innerHTML = "<span style='color:#888;'>Disabled</span>";
                    } else if (data.remote_connected) {
                        document.getElementById('sys-remote-status-net-admin').innerHTML = "<span style='color:#00e676;'>Connected (online)</span>";
                    } else {
                        const lastSec = (data.remote_last_seen_sec !== undefined && data.remote_last_seen_sec >= 0) ? ` (${data.remote_last_seen_sec}s ago)` : "";
                        document.getElementById('sys-remote-status-net-admin').innerHTML = `<span style='color:#ff9800;'>Disconnected / Sleeping${lastSec}</span>`;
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
            if(btn) btn.disabled = true;
            try {
                await fetch('/api/retry_wifi', { method: 'POST' });
                alert('WiFi connection attempt started. Please wait about 15 seconds.');
            } catch (e) { alert('Error: ' + e); }
            if(btn) btn.disabled = false;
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

        async function fetchStats() {
            try {
                const response = await fetch('/api/stats');
                const data = await response.json();
                if(document.getElementById('sta-info')) {
                    const sta = data.sta;
                    document.getElementById('sta-info').innerHTML = sta.connected ? 
                        `SSID: ${sta.ssid}<br>IP: ${sta.ip}<br>Signal: ${sta.rssi} dBm` : 
                        (sta.connecting ? `Connecting to: <b>${sta.connecting_to}</b>...` : "Not connected to external network.");
                    
                    if(document.getElementById('retry-wifi-btn')) {
                        document.getElementById('retry-wifi-btn').style.display = sta.connected ? "none" : "block";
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
        window.onload = () => { fetchConfig(); fetchPilot(); fetchDataLoop(); fetchStats(); setInterval(fetchStats, 5000); };
    </script>
    <div id="debug-log-bar" style="position:fixed; bottom:0; left:0; right:0; background:rgba(0,0,0,0.9); border-top:1px solid #444; color:#00e676; font-family:monospace; font-size:11px; padding:6px 10px; z-index:99999; max-height:75px; overflow-y:auto; box-sizing:border-box;">
        <div style="display:flex; justify-content:space-between; align-items:center; margin-bottom:2px;">
            <span style="color:#ff9800; font-weight:bold;">📱 LIVE DEBUG LOG:</span>
            <span style="color:#888; cursor:pointer;" onclick="document.getElementById('debug-log-content').innerHTML=''">[Törlés]</span>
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
  File file = LittleFS.open("/last_measurement.json", FILE_WRITE);
  if (!file) {
    Serial.println("Hiba a helyi fajl megnyitasakor!");
    return;
  }
  if (file.print(json)) {
    Serial.println("Adatok elmentve a helyi tarolora (/last_measurement.json).");
  } else {
    Serial.println("Hiba az adatok mentese közben!");
  }
  file.close();

  // Osszesitett meresi naplohoz adas (egy sor = egy JSON mérés)
  File logFile = LittleFS.open("/measurements.log", FILE_APPEND);
  if (logFile) {
    json.replace("\r", "");
    json.replace("\n", "");
    logFile.println(json);
    logFile.close();
    Serial.println("Meres sikeresen hozzafuzve a helyi naplohoz (/measurements.log).");
  }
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
        connectWiFi();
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
    prefs.putUInt("pltNum", currentPilotNumber);
    prefs.putString("pltName", currentPilotName);
    prefs.putString("pltRnd", currentFlightRound);
    
    StaticJsonDocument<256> doc;
    doc["success"] = true;
    doc["pilot_number"] = currentPilotNumber;
    doc["pilot_name"] = currentPilotName;
    doc["flight_round"] = currentFlightRound;
    String out;
    serializeJson(doc, out);
    request->send(200, "application/json", out);
  });

  server.on("/api/history", HTTP_GET, [](AsyncWebServerRequest *request){
    if (!LittleFS.exists("/measurements.log")) {
      request->send(200, "application/json", "[]");
      return;
    }

    File file = LittleFS.open("/measurements.log", FILE_READ);
    if (!file) {
      request->send(200, "application/json", "[]");
      return;
    }

    DynamicJsonDocument* docPtr = new DynamicJsonDocument(24 * 1024);
    DynamicJsonDocument& doc = *docPtr;
    JsonArray arr = doc.to<JsonArray>();

    int idx = 0;
    while (file.available()) {
      String line = file.readStringUntil('\n');
      line.trim();
      if (line.length() < 10) continue;

      DynamicJsonDocument lineDoc(4096);
      DeserializationError err = deserializeJson(lineDoc, line);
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

    AsyncResponseStream *response = request->beginResponseStream("application/json");
    serializeJson(doc, *response);
    request->send(response);
    delete docPtr;
  });

  server.on("/api/history/detail", HTTP_GET, [](AsyncWebServerRequest *request){
    int targetIdx = -1;
    if (request->hasParam("idx")) {
      targetIdx = request->getParam("idx")->value().toInt();
    }
    if (targetIdx < 0 || !LittleFS.exists("/measurements.log")) {
      request->send(404, "application/json", "{\"error\":\"Not found\"}");
      return;
    }

    File file = LittleFS.open("/measurements.log", FILE_READ);
    if (!file) {
      request->send(500, "application/json", "{\"error\":\"File open error\"}");
      return;
    }

    int curIdx = 0;
    String targetLine = "";
    while (file.available()) {
      String line = file.readStringUntil('\n');
      line.trim();
      if (line.length() < 10) continue;
      if (curIdx == targetIdx) {
        targetLine = line;
        break;
      }
      curIdx++;
    }
    file.close();

    if (targetLine.length() > 0) {
      request->send(200, "application/json", targetLine);
    } else {
      request->send(404, "application/json", "{\"error\":\"Measurement index not found\"}");
    }
  });

  server.on("/api/history/download.csv", HTTP_GET, [](AsyncWebServerRequest *request){
    if (!LittleFS.exists("/measurements.log")) {
      request->send(200, "text/csv", "ID,Pilot_Number,Pilot_Name,Category,Score_Pts,Max_dB_SPL,Avg_dB_SPL,Max_RPM,Duration_Sec\n");
      return;
    }

    File file = LittleFS.open("/measurements.log", FILE_READ);
    if (!file) {
      request->send(500, "text/plain", "File read error");
      return;
    }

    String csv = "ID,Pilot_Number,Pilot_Name,Category,Score_Pts,Max_dB_SPL,Avg_dB_SPL,Max_RPM,Duration_Sec\n";
    int idx = 1;
    while (file.available()) {
      String line = file.readStringUntil('\n');
      line.trim();
      if (line.length() < 10) continue;

      DynamicJsonDocument lineDoc(4096);
      if (!deserializeJson(lineDoc, line)) {
        int pNum = lineDoc["pilot_number"] | idx;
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

        csv += String(idx) + "," + String(pNum) + ",\"" + pName + "\",\"" + pRound + "\"," +
               String(score, 1) + "," + String(maxDb, 1) + "," + String(avgDb, 1) + "," +
               String(maxRpm) + "," + String(durMs / 1000) + "\n";
        idx++;
      }
    }
    file.close();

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
    doc["final_remaining"] = remaining;
    
    // Decibel SPL és Pilóta metaadatok
    doc["db_spl"] = (float)rmsToDbSpl(smoothedMotorRms);
    doc["raw_db_spl"] = (float)rmsToDbSpl(liveRawRms);
    doc["ref_db_spl"] = (float)rmsToDbSpl(referenceRms);
    doc["bg_db_spl"] = (float)rmsToDbSpl(backgroundRms);
    doc["pilot_number"] = currentPilotNumber;
    doc["pilot_name"] = currentPilotName;
    doc["flight_round"] = currentFlightRound;
    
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

    // Becsült pontszám
    float ratio = 0;
    float effRms = (float)smoothedMotorRms - (float)backgroundRms;
    if (effRms < 0) effRms = 0;
    float effRef = (float)referenceRms - (float)backgroundRms;
    if (effRef < 1.0f) effRef = 1.0f;
    if (effRms > 0) {
       float db_diff = 20.0f * log10(effRms / effRef);
       ratio = pow(2.0f, db_diff / exchangeRate);
    }
    float estScore = 10.0f - (ratio * 10.0f);
    if (estScore < 0) estScore = 0;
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

    AsyncResponseStream *response = request->beginResponseStream("application/json");
    serializeJson(doc, *response);
    request->send(response);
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
      // Az FFT_SIZE / 2 = 512 bin-bol 64-et csinalunk (8-asaval osszevonva)
      float maxFp = 0;
      for (int i = 0; i < 64; i++) {
        float sumBin = 0;
        for (int j = 0; j < 8; j++) {
          sumBin += trainingSpectrumSum[i * 8 + j] / (float)trainingCount;
        }
        trainedFingerprint[i] = sumBin;
        if (sumBin > maxFp) maxFp = sumBin;
      }
      // Normalizalas a stabilabb osszehasonlitashoz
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
          // Biztonsagi margo
          if (minFreq > 50) minFreq -= 50; else minFreq = 0;
          maxFreq += 50;
          if (maxFreq > 8000) maxFreq = 8000;
      }

      // 3. Biztonsági érték-mentés (hogy a táblázat mellett a fix paraméterek is értelmesek maradjanak)
      if (countTrained >= 2) {
          // Kiszámolunk egy "átlagos" ER-t és Ref-et a regresszióval a kijelző kedvéért,
          // de a mérés már a pontos táblázatot fogja használni.
          float sumX = 0, sumY = 0, sumXY = 0, sumXX = 0;
          int n = 0;
          for (int i=0; i<3; i++) {
              if (trainedMotorRms[i] > 0) {
                  float effRms = trainedMotorRms[i] - (float)backgroundRms;
                  if (effRms < 1.0f) effRms = 1.0f;
                  float ratio_pt = (10.0f - targetScores[i]) / 10.0f;
                  if (ratio_pt < 0.001f) ratio_pt = 0.001f;
                  float x = log(effRms); float y = log(ratio_pt);
                  sumX += x; sumY += y; sumXY += x*y; sumXX += x*x;
                  n++;
              }
          }
          float denominator = (n * sumXX - sumX * sumX);
          if (abs(denominator) > 0.0001f) {
              float k = (n * sumXY - sumX * sumY) / denominator;
              if (k > 0.01f) {
                  exchangeRate = (20.0f * log10(2.0f)) / k;
                  if (exchangeRate < 3.0f) exchangeRate = 3.0f;
                  if (exchangeRate > 12.0f) exchangeRate = 12.0f;
                  k = (20.0f * log10(2.0f)) / exchangeRate;
                  float sumLogRef = 0;
                  for (int i=0; i<3; i++) {
                      if (trainedMotorRms[i] > 0) {
                          float effRms = trainedMotorRms[i] - (float)backgroundRms;
                          float ratio_pt = (10.0f - targetScores[i]) / 10.0f;
                          sumLogRef += log(effRms < 1.0f ? 1.0f : effRms) - log(ratio_pt < 0.001f ? 0.001f : ratio_pt)/k;
                      }
                  }
                  float effRef = exp(sumLogRef / n);
                  referenceRms = (uint32_t)(backgroundRms + effRef);
              }
          }
      } else if (countTrained == 1) {
          // Csak egy pont van: ER marad az alapertelmezett (vagy beallitott), RefRMS-t toljuk
          float targetScore = targetScores[idx];
          float ratio_target = (10.0f - targetScore) / 10.0f;
          if (ratio_target < 0.001f) ratio_target = 0.001f;
          float db_diff = exchangeRate * (log(ratio_target) / log(2.0f));
          float effRms = trainedMotorRms[idx] - (float)backgroundRms;
          if (effRms < 1.0f) effRms = 1.0f;
          float effRef = effRms / pow(10.0f, db_diff / 20.0f);
          referenceRms = (uint32_t)(backgroundRms + effRef);
      } 
      else if (countTrained >= 2) {
          // Tobb pont van: Log-Log linearis regresszio
          // Ratio = (EffRms / EffRef)^k  => ln(Ratio) = k * ln(EffRms) - k * ln(EffRef)
          float sumX = 0, sumY = 0, sumXY = 0, sumXX = 0;
          int n = 0;
          for (int i=0; i<3; i++) {
              if (trainedMotorRms[i] > 0) {
                  float effRms = trainedMotorRms[i] - (float)backgroundRms;
                  if (effRms < 1.0f) effRms = 1.0f;
                  float ratio = (10.0f - targetScores[i]) / 10.0f;
                  if (ratio < 0.001f) ratio = 0.001f;
                  
                  float x = log(effRms);
                  float y = log(ratio);
                  sumX += x; sumY += y; sumXY += x*y; sumXX += x*x;
                  n++;
              }
          }
          float denominator = (n * sumXX - sumX * sumX);
          if (abs(denominator) > 0.0001f) {
              float k = (n * sumXY - sumX * sumY) / denominator;
              if (k > 0.01f) {
                  exchangeRate = (20.0f * log10(2.0f)) / k;
                  // Limitaljuk a valtoszamot ésszerű keretek közé
                  if (exchangeRate < 3.0f) exchangeRate = 3.0f;
                  if (exchangeRate > 12.0f) exchangeRate = 12.0f;
                  
                  // Ujra kiszamoljuk a k-t a limitalt ER-rel a RefRms-hez
                  k = (20.0f * log10(2.0f)) / exchangeRate;
                  float sumLogRef = 0;
                  for (int i=0; i<3; i++) {
                      if (trainedMotorRms[i] > 0) {
                          float effRms = trainedMotorRms[i] - (float)backgroundRms;
                          if (effRms < 1.0f) effRms = 1.0f;
                          float ratio = (10.0f - targetScores[i]) / 10.0f;
                          if (ratio < 0.001f) ratio = 0.001f;
                          sumLogRef += log(effRms) - log(ratio)/k;
                      }
                  }
                  float effRef = exp(sumLogRef / n);
                  referenceRms = (uint32_t)(backgroundRms + effRef);
              }
          }
      }

      // Mentés Preferences-be
      prefs.putUInt("refRms", referenceRms);
      prefs.putFloat("exchRate", exchangeRate);
      prefs.putUInt("minFreq", minFreq);
      prefs.putUInt("maxFreq", maxFreq);
      
      // Pontok mentese is
      for(int i=0; i<3; i++) {
          char kR[10], kMin[10], kMax[10];
          sprintf(kR, "tRms%d", i); sprintf(kMin, "tMin%d", i); sprintf(kMax, "tMax%d", i);
          prefs.putFloat(kR, trainedMotorRms[i]);
          prefs.putUInt(kMin, (uint32_t)trainedMinFreq[i]);
          prefs.putUInt(kMax, (uint32_t)trainedMaxFreq[i]);
      }
      
      Serial.printf("Tanitas kesz: Min=%d Hz, Max=%d Hz, RefRMS=%d, ER=%.2f\n", minFreq, maxFreq, referenceRms, exchangeRate);
      
      // Felhő szinkronizálás indítása
      configNeedsPush = true;
      
      DynamicJsonDocument doc(256);
      doc["status"] = "ok";
      doc["min_f"] = minFreq;
      doc["max_f"] = maxFreq;
      doc["reference_rms"] = referenceRms;
      doc["exchange_rate"] = exchangeRate;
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
    doc["engine_cylinders"] = engineCylinders;
    doc["engine_strokes"] = engineStrokes;
    doc["prop_blades"] = propBlades;
    doc["rpm_mode"] = rpmDetectionMode;
    doc["max_rpm_limit"] = maxRpmLimit;
    doc["hps_enabled"] = hpsFilterEnabled;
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
    
    JsonArray tp = doc.createNestedArray("trained_points");
    for(int i=0; i<3; i++) {
        JsonObject p = tp.createNestedObject();
        p["rms"] = trainedMotorRms[i];
        p["min_f"] = trainedMinFreq[i];
        p["max_f"] = trainedMaxFreq[i];
        p["score"] = targetScores[i];
    }
    
    AsyncResponseStream *response = request->beginResponseStream("application/json");
    serializeJson(doc, *response);
    request->send(response);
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

      configNeedsPush = true;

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
void buzzerOn()
{
  if (buzzerVolume <= 0) return;
  lastBuzzerActiveMs = millis();
  if (buzzerGlobalState == 0) {
    buzzerGlobalState = 1;
    buzzerChangeCount++;
    if (buzzerVolume >= 100) {
      digitalWrite(PIN_BUZZER, HIGH);
    } else {
      analogWrite(PIN_BUZZER, (buzzerVolume * 255) / 100);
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

  if (ssid == "" || ssid == "NULL") {
    if (step == 1) startWifiConnect(2);
    else {
        wifiConnecting = false;
        wifiConnectingSSID = "";
        wifiRetryStep = 0;
    }
    return;
  }

  Serial.printf("\nWiFi csatlakozas inditasa (aszinkron, lepes %d): %s\n", step, ssid.c_str());
  wifiConnectingSSID = ssid;
  
  // Megallitjuk az elozo probalkozast ha van, hogy elkeruljuk a "cannot set config" hibat
  // Az S3 eseten a disconnect(false) utan kell egy kis ido a stabilizaciohoz
  WiFi.disconnect(false);
  delay(200);
  
  WiFi.begin(ssid.c_str(), pass.c_str());
  
  wifiConnecting = true;
  wifiConnectStartMs = millis();
  wifiRetryStep = step;
}

void handleWifiAsync() {
  if (!wifiConnecting) return;

  if (WiFi.status() == WL_CONNECTED) {
    Serial.println("\nWiFi OK (aszinkron)");
    wifiConnecting = false;
    wifiConnectingSSID = "";
    wifiRetryStep = 0;
    return;
  }

  // 15 másodperc timeout
  if (millis() - wifiConnectStartMs > 15000) {
    Serial.printf("\nWiFi timeout (lepes %d)\n", wifiRetryStep);
    if (wifiRetryStep == 1) {
      startWifiConnect(2);
    } else {
      wifiConnecting = false;
      wifiConnectingSSID = "";
      wifiRetryStep = 0;
      Serial.println("Minden WiFi probalkozas sikertelen (aszinkron).");
    }
  }
}

bool tryConnect(String ssid, String pass, int timeout_s = 15)
{
  if (ssid == "" || ssid == "NULL") return false;
  if (WiFi.status() == WL_CONNECTED && WiFi.SSID() == ssid) return true;

  Serial.printf("\nWiFi csatlakozas proba (blokkolo): %s ", ssid.c_str());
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
    return true;
  }
  Serial.println(" SIKERTELEN");
  return false;
}

void connectWiFi()
{
  if (WiFi.status() == WL_CONNECTED || wifiConnecting) return;

  // Fontos: Maradjunk AP+STA módban, hogy a weboldal ne szűnjön meg!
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
  connectWiFi();
  if (WiFi.status() != WL_CONNECTED) return;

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
  connectWiFi();
  if (WiFi.status() != WL_CONNECTED) return;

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

  // Próbáljunk meg újracsatlakozni, ha mérés közben elveszett volna a WiFi
  if (WiFi.status() != WL_CONNECTED) {
    Serial.println("WiFi megszakadt, ujracsatlakozas mentes elott...");
    // Itt használhatunk blokkoló hívást, mert külön taskban vagyunk
    if (!tryConnect(WIFI_SSID_FALLBACK, WIFI_PASS_FALLBACK)) {
      tryConnect(current_wifi_ssid, current_wifi_pass);
    }
  }

  cloudLastWifiSsid = (WiFi.status() == WL_CONNECTED) ? WiFi.SSID() : "Nincs kapcsolat";
  cloudLastLocalIp = (WiFi.status() == WL_CONNECTED) ? WiFi.localIP().toString() : "0.0.0.0";

  // Ha még mindig nincs WiFi kapcsolat (STA), felhős mentés kihagyva.
  if (WiFi.status() != WL_CONNECTED) {
    Serial.println("Nincs WiFi kapcsolat (STA), felhős mentés kihagyva.");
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

  // A mérés végén a JSON összeállítása nagy memóriát igényelhet
  Serial.printf("Adatok mentése indult... (pontok: %d)\n", dataPointCount);
  
  // JSON összeállítása optimalizáltabban
  String json;
  json.reserve(dataPointCount * 15 + 1024); // Előre lefoglalunk kb. elegendő helyet
  
  json = "{";
  json += "\"device_id\":\"" + String(DEVICE_ID) + "\",";
  json += "\"mode\":\"normal\",";
  json += "\"reference_rms\":" + String((unsigned long)referenceRms) + ",";
  json += "\"background_rms\":" + String((unsigned long)backgroundRms) + ",";
  json += "\"duration_ms\":" + String(dataPointCount * WINDOW_MS) + ",";
  json += "\"sample_period_ms\":" + String(WINDOW_MS) + ",";
  
  uint32_t maxRms = 0;
  uint64_t sumRms = 0;
  for (int i = 0; i < dataPointCount; i++) {
    if (rmsHistory[i] > maxRms) maxRms = rmsHistory[i];
    sumRms += rmsHistory[i];
  }
  uint32_t avgRms = (dataPointCount > 0) ? (uint32_t)(sumRms / dataPointCount) : 0;
  
  json += "\"max_rms\":" + String(maxRms) + ",";
  json += "\"avg_rms\":" + String(avgRms) + ",";
  json += "\"final_remaining\":" + String(remaining, 2) + ",";
  json += "\"max_rpm\":" + String((uint32_t)maxObservedRpm) + ","; // A mérés alatt elért legnagyobb simított RPM küldése
  json += "\"pilot_number\":" + String(currentPilotNumber) + ",";
  json += "\"pilot_name\":\"" + currentPilotName + "\",";
  json += "\"flight_round\":\"" + currentFlightRound + "\",";
  json += "\"max_db_spl\":" + String(rmsToDbSpl(maxRms), 1) + ",";
  json += "\"avg_db_spl\":" + String(rmsToDbSpl(avgRms), 1) + ",";

  bool isFallback = (WiFi.SSID() == WIFI_SSID_FALLBACK);
  json += "\"is_fallback\":" + String(isFallback ? "true" : "false") + ",";

  json += "\"curve\":[";
  for (int i = 0; i < dataPointCount; i++) {
    json += String(rmsHistory[i]);
    if (i < dataPointCount - 1) json += ",";
    if (i % 100 == 0) yield(); // Időt hagyunk a WiFi stacknek
  }
  json += "],";

  json += "\"remaining_curve\":[";
  for (int i = 0; i < dataPointCount; i++) {
    json += String(remainingHistory[i] / 10.0f, 1);
    if (i < dataPointCount - 1) json += ",";
    if (i % 100 == 0) yield();
  }
  json += "]}";

  cloudLastPayloadSize = json.length();

  Serial.println("Mentés helyi fájlrendszerbe...");
  saveMeasurementToLocal(json);

  if (WiFi.status() == WL_CONNECTED) {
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
  } else {
    Serial.println("Nincs WiFi, felhős mentés kihagyva.");
    cloudUploadStatus = "no_wifi";
    cloudLastHttpCode = 0;
    cloudUploadError = "Feltöltés közben megszakadt a WiFi kapcsolat.";
  }
}

void showPercent()
{
  int percent = 0;
  if (totalWindows > 0)
  {
    percent = (aboveRefWindows * 100) / totalWindows;
  }

  Serial.print("PERCENTAGE ABOVE REF: ");
  Serial.print(percent);
  Serial.println("%");

  showingStats = true;

  // Megjelenítés: 'P' -> tizedes érték ponttal (pl. 15% -> 1.)
  showP();
  delay(600);

  int displayVal = percent / 10;
  if (displayVal > 9) displayVal = 9;

  showDigit(displayVal, true);
  // NEM hívunk showH()-t, kint marad az utolsó számjegy a ponttal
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
    motorRms = 0;
    return 0;
  }

  int sampleCount = bytesRead / sizeof(int32_t);
  
  // FFT számítás az aktuális mintákon
  computeFFT(samples, sampleCount);

  // Filtered RMS (Motor RMS) számítása a kijelölt sávból
  float binWidth = (float)SAMPLE_RATE / (float)FFT_SIZE;
  int minBin = (int)((float)minFreq / binWidth);
  int maxBin = (int)((float)maxFreq / binWidth);
  if (minBin < 0) minBin = 0;
  if (maxBin > FFT_SIZE / 2) maxBin = FFT_SIZE / 2;

  double filteredSumSquares = 0;
  float maxMagInBand = 0;
  float sumMagInBand = 0;
  int binsInBand = 0;

  for (int i = minBin; i < maxBin; i++) {
    // A computeFFT-ben már magnitúdót számoltunk a spectrum_data-ba, 
    // de az uint8_t és skálázott. Használjuk a nyers fft_re/fft_im-et a precizitáshoz.
    float mag = sqrt(fft_re[i] * fft_re[i] + fft_im[i] * fft_im[i]);
    filteredSumSquares += (double)mag * (double)mag;
    sumMagInBand += mag;
    if (mag > maxMagInBand) maxMagInBand = mag;
    binsInBand++;
  }
  // Az FFT energia arányos az időbeli energiával (Parseval)
  motorRms = (float)sqrt(filteredSumSquares / (FFT_SIZE / 2)) * 0.5f;

  // Spektrális tisztaság (Spectral Purity) vizsgálat:
  // A motorhang jellemzően tüskés (periodikus), míg a köhögés/szél szélessávú zaj.
  if (binsInBand > 5) {
    float avgMag = sumMagInBand / (float)binsInBand;
    float purity = (avgMag > 0) ? (maxMagInBand / avgMag) : 0;
    
    // Ha a legmagasabb csúcs nem emelkedik ki eléggé az átlagból,
    // akkor valószínűleg nem motorhangról, hanem környezeti zajról van szó.
    float purityWeight = 1.0f;
    float pThreshold1 = windFilterEnabled ? 4.5f : 3.0f; // Szigorúbb szűrés szél esetén
    float pThreshold2 = windFilterEnabled ? 9.0f : 6.0f;
    
    if (purity < pThreshold1) purityWeight = 0.05f; // Erősebb elnyomás
    else if (purity < pThreshold2) purityWeight = (purity - pThreshold1) / (pThreshold2 - pThreshold1);
    
    motorRms *= purityWeight;
  }

  // Ha tanítási módban vagyunk, gyűjtjük a spektrumot és az RMS-t
  if (trainingActive && !micDataTainted) {
    trainingCount++;
    trainingMotorRmsSum += motorRms;
    for (int i = 0; i < FFT_SIZE / 2; i++) {
      float mag = sqrt(fft_re[i] * fft_re[i] + fft_im[i] * fft_im[i]);
      trainingSpectrumSum[i] += mag;
    }
  }

  // RPM kiszámítása - HPS (Harmonic Product Spectrum / Harmonikus Szorzat) és tehetetlenségi szűrővel
  // Ez teszi lehetővé a motorhang pontos izolálását még hangos zene / Freestyle kűr alatt is!
  bool hasRealEngineSound = (motorRms > (float)backgroundRms * 1.3f && motorRms > 40.0f);

  if (rpmDetectionMode > 0 && hasRealEngineSound) {
      float maxRpmTarget = (maxRpmLimit > 0) ? (float)maxRpmLimit : 10000.0f;
      float maxSearchFreq = 400.0f;
      float minSearchFreq = 20.0f;

      if (rpmDetectionMode == 1) { // Propeller alapú: f = RPM * blades / 60
          maxSearchFreq = (maxRpmTarget * (float)propBlades) / 60.0f;
          minSearchFreq = (1000.0f * (float)propBlades) / 60.0f; // Min 1000 RPM
      } else if (rpmDetectionMode == 2) { // Motor alapú
          if (engineStrokes == 4) {
              maxSearchFreq = (maxRpmTarget * (float)engineCylinders) / 120.0f;
              minSearchFreq = (1000.0f * (float)engineCylinders) / 120.0f;
          } else {
              maxSearchFreq = (maxRpmTarget * (float)engineCylinders) / 60.0f;
              minSearchFreq = (1000.0f * (float)engineCylinders) / 60.0f;
          }
      }

      int rpmMinBin = (int)(minSearchFreq / binWidth);
      if (rpmMinBin < 2) rpmMinBin = 2;

      int rpmMaxBin = (int)(maxSearchFreq / binWidth);
      if (rpmMaxBin > (FFT_SIZE / 8)) rpmMaxBin = (FFT_SIZE / 8); // Biztonsági felső korlát
      if (rpmMaxBin <= rpmMinBin + 1) rpmMaxBin = rpmMinBin + 2;

      // Nyers magnitúdók kiszámítása a harmonikusokhoz (0..FFT_SIZE/2)
      static float magBuf[FFT_SIZE / 2];
      for (int i = 0; i < FFT_SIZE / 2; i++) {
          magBuf[i] = sqrt(fft_re[i] * fft_re[i] + fft_im[i] * fft_im[i]);
      }

      float bestPeakScore = 0;
      int bestBin = -1;
      float sumScores = 0;
      int scoreCount = 0;

      if (hpsFilterEnabled) {
          // HPS (Harmonic Product Spectrum) számítás 4 harmonikussal log-domainben:
          // log(HPS) = log(M[f]) + 0.85*log(M[2f]) + 0.65*log(M[3f]) + 0.45*log(M[4f])
          for (int i = rpmMinBin; i <= rpmMaxBin; i++) {
              float m1 = magBuf[i];
              if (m1 < 1000.0f) continue; // Túl halk komponens elvetése

              int i2 = 2 * i;
              float m2 = 0;
              if (i2 < FFT_SIZE / 2) {
                  m2 = magBuf[i2];
                  if (i2 > 0 && magBuf[i2 - 1] > m2) m2 = magBuf[i2 - 1];
                  if (i2 < (FFT_SIZE / 2 - 1) && magBuf[i2 + 1] > m2) m2 = magBuf[i2 + 1];
              }

              int i3 = 3 * i;
              float m3 = 0;
              if (i3 < FFT_SIZE / 2) {
                  m3 = magBuf[i3];
                  if (i3 > 0 && magBuf[i3 - 1] > m3) m3 = magBuf[i3 - 1];
                  if (i3 < (FFT_SIZE / 2 - 1) && magBuf[i3 + 1] > m3) m3 = magBuf[i3 + 1];
              }

              int i4 = 4 * i;
              float m4 = 0;
              if (i4 < FFT_SIZE / 2) {
                  m4 = magBuf[i4];
                  if (i4 > 0 && magBuf[i4 - 1] > m4) m4 = magBuf[i4 - 1];
                  if (i4 < (FFT_SIZE / 2 - 1) && magBuf[i4 + 1] > m4) m4 = magBuf[i4 + 1];
              }

              // A valódi motornál legalább a 2. vagy 3. harmonikusnak léteznie kell
              if (m2 < 500.0f && m3 < 500.0f) continue;

              float hpsScore = log10(m1 + 1.0f) + 0.85f * log10(m2 + 1.0f) + 0.65f * log10(m3 + 1.0f) + 0.45f * log10(m4 + 1.0f);
              sumScores += hpsScore;
              scoreCount++;

              if (hpsScore > bestPeakScore) {
                  bestPeakScore = hpsScore;
                  bestBin = i;
              }
          }
      } else {
          // Hagyományos direkt FFT csúcskeresés a korlátozott sávban
          for (int i = rpmMinBin; i <= rpmMaxBin; i++) {
              float m = magBuf[i];
              sumScores += m;
              scoreCount++;
              if (m > bestPeakScore) {
                  bestPeakScore = m;
                  bestBin = i;
              }
          }
      }

      float avgScore = (scoreCount > 0) ? (sumScores / (float)scoreCount) : 0;
      bool peakValid = false;

      if (hpsFilterEnabled) {
          peakValid = (bestBin > 0 && bestPeakScore > (avgScore + 1.2f));
      } else {
          peakValid = (bestBin > 0 && bestPeakScore > 1000000.0f && (bestPeakScore > avgScore * 2.5f));
      }

      if (peakValid) {
          // Parabolikus finomhangolás az alaphang bin környékén
          float peakIdx = (float)bestBin;
          if (bestBin > 1 && bestBin < (FFT_SIZE / 2 - 1)) {
              float a = magBuf[bestBin - 1];
              float b = magBuf[bestBin];
              float c = magBuf[bestBin + 1];
              float denom = a - 2.0f * b + c;
              if (abs(denom) > 0.001f) {
                  float shift = 0.5f * (a - c) / denom;
                  if (abs(shift) < 0.8f) peakIdx += shift;
              }
          }

          float peakFreq = peakIdx * binWidth;
          currentPeakFreq = peakFreq;
          float rawRpm = 0;
          if (rpmDetectionMode == 1) { // Propeller alapú
              rawRpm = (peakFreq * 60.0f) / (float)propBlades;
          } else if (rpmDetectionMode == 2) { // Motor robbanás alapú
              if (engineStrokes == 4) {
                  rawRpm = (peakFreq * 120.0f) / (float)engineCylinders;
              } else {
                  rawRpm = (peakFreq * 60.0f) / (float)engineCylinders;
              }
          }

          // Érvényességi ellenőrzés a maxRpmLimit alapján
          if (rawRpm >= 800.0f && rawRpm <= maxRpmTarget) {
              // Mechanikai tehetetlenségi szűrő (Continuity / Slew-rate limiter):
              // Egy valódi motor tehetetlensége miatt 100 ms alatt max ~1200 RPM-et tud változni
              if (smoothedRpm > 1000.0f) {
                  float maxDelta = 1200.0f;
                  if (abs(rawRpm - smoothedRpm) > maxDelta * 2.5f) {
                      // Hirtelen nagy ugrás (pl. zenei dobütés / dallamváltás): tompítjuk a hatását
                      rawRpm = (rawRpm > smoothedRpm) ? (smoothedRpm + maxDelta) : (smoothedRpm - maxDelta);
                  }
                  smoothedRpm = 0.75f * smoothedRpm + 0.25f * rawRpm;
              } else {
                  smoothedRpm = rawRpm;
              }
              currentRpm = rawRpm;
              if (smoothedRpm > maxObservedRpm) maxObservedRpm = smoothedRpm;
          } else {
              currentPeakFreq = 0;
              currentRpm = 0;
              smoothedRpm = 0.85f * smoothedRpm;
          }
      } else {
          currentPeakFreq = 0;
          currentRpm = 0;
          smoothedRpm = 0.85f * smoothedRpm;
      }
  } else {
      currentPeakFreq = 0;
      currentRpm = 0;
      smoothedRpm = 0.85f * smoothedRpm;
  }

  int64_t sum = 0;
  for (int i = 0; i < sampleCount; i++)
  {
    int32_t s = samples[i] >> 8;
    sum += s;
  }
  int32_t mean = sum / sampleCount;

  double sumSquares = 0;
  for (int i = 0; i < sampleCount; i++)
  {
    int32_t s = samples[i] >> 8;
    int32_t centered = s - mean;
    sumSquares += (double)centered * (double)centered;
  }

  uint32_t rawRmsCalc = (uint32_t)sqrt(sumSquares / sampleCount);
  liveRawRms = rawRmsCalc;
  if (rawRmsCalc > livePeakRms) {
    livePeakRms = rawRmsCalc;
  } else {
    // Lassú lecsengés a csúcsértékre (peak hold / decay)
    livePeakRms = (uint32_t)(livePeakRms * 0.9f + rawRmsCalc * 0.1f);
  }

  return rawRmsCalc;
}

// --------------------
// Mérés
// --------------------
void startMeasurement()
{
  // Először inicializálunk mindent
  remaining = COUNTER_FULL;
  dataPointCount = 0;
  smoothedRms = 0;
  motorRms = 0;
  smoothedMotorRms = 0;
  currentRpm = 0;
  smoothedRpm = 0;
  maxObservedRpm = 0;
  currentPeakFreq = 0;
  totalWindows = 0;
  aboveRefWindows = 0;
  paused = false;
  pauseReason = "";
  autoPausedBySystem = false;
  waitingForAck = false;
  cloudUploadStatus = "idle";
  cloudUploadError = "";
  cloudResponseBody = "";
  lastStateChangeMs = millis();
  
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

  // 10 másodperces (100 ablak) csúszóablak frissítése
  noiseHistory10s[noiseHistoryIdx] = motorRms;
  noiseHistoryIdx = (noiseHistoryIdx + 1) % 100;
  if (noiseHistoryCount < 100) {
    noiseHistoryCount++;
  }

  // 5. pont: Dinamikus zajfigyelés 10 másodperces (100 ablak) referencia és ingadozás (max-min) alapján
  if (running && noisePauseMultiplier > 0.5f && noiseHistoryCount >= 100 && resumeGraceWindows == 0) {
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
      // Minimum ingadozási küszöb (legalább az átlag 10%-a), hogy nagyon stabil repülés esetén se triggereljen apróságokra
      if (spread10s < avg10s * 0.1f) {
          spread10s = avg10s * 0.1f;
      }

      // Csak akkor vizsgáljuk, ha a motor ténylegesen jár (a 10 mp-es átlag lényegesen meghaladja a csendes szobai alapzajt)
      if (avg10s > (float)backgroundRms * 2.5f && avg10s > 30.0f) {
          if (!paused) {
              float delta = motorRms - avg10s;
              if (delta > (spread10s * noisePauseMultiplier) && motorRms > (avg10s * 1.5f)) {
                  float factor = (spread10s > 0) ? (delta / spread10s) : (motorRms / (avg10s > 0 ? avg10s : 1));
                  Serial.printf("NOISE-PAUSE (10s): Hirtelen zaj (%.1fx ingadozas) -> SZUNET\n", factor);
                  paused = true;
                  autoPausedBySystem = true;
                  pauseReason = "Sudden Noise (" + String(factor, 1) + "x spread)";
                  lastStateChangeMs = millis();
                  stopBeep();
              }
          } else if (autoPausedBySystem) {
              // Ha a zaj visszatért a 10 másodperces normál tartományba, folytassuk
              if (motorRms <= (avg10s + spread10s * 1.2f)) {
                  Serial.println("NOISE-PAUSE (10s): Zaj megszunt -> FOLYTATAS");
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
    float curDb = rmsToDbSpl(smoothedMotorRms);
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

  // Simítás mindenképp (szünet alatt is, hogy látszódjon a grafikonon az aktuális zaj)
  if (smoothedRms < 1.0f)
  {
    smoothedRms = (float)rms;
    smoothedMotorRms = motorRms;
  }
  else
  {
    smoothedRms = 0.8f * smoothedRms + 0.2f * (float)rms;
    smoothedMotorRms = 0.8f * smoothedMotorRms + 0.2f * motorRms;
  }

  // Adat mentése a történetbe a grafikonhoz (SIMITOTT MOTOR ERTEKET MENTUNK)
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

  // Auto-Pause logika (Intelligens modell-felismerés)
  if (autoPauseEnabled && resumeGraceWindows == 0 && (!paused || autoPausedBySystem) && (millis() - lastAutoPauseTriggerMs > 2000)) {
    float currentFingerprint[64];
    float maxFp = 0;
    for (int i = 0; i < 64; i++) {
        float sumBin = 0;
        for (int j = 0; j < 8; j++) {
            // Optimalizálás: használjuk a már kiszámolt spectrum_data-t a redundáns sqrt helyett
            sumBin += (float)spectrum_data[i * 8 + j];
        }
        currentFingerprint[i] = sumBin;
        if (sumBin > maxFp) maxFp = sumBin;
    }

    if (maxFp > 0) {
        // 1. Tanulási fázis (Első 8 másodperc = 80 ablak a mérés indítása után)
        // Csak akkor tanulunk, ha van értékelhető zajszint. Ez a minta csak az Auto-Pause-hoz kell,
        // a pontszámítás kalibrált szintjeit nem módosítja.
        if (!sessionFingerprintReady && motorRms > (float)backgroundRms * 1.5f && totalWindows < 80) {
            for (int i = 0; i < 64; i++) {
                sessionFingerprintSum[i] += currentFingerprint[i] / maxFp;
            }
            sessionFingerprintCount++;
            if (totalWindows >= 79 || sessionFingerprintCount >= 80) {
                for (int i = 0; i < 64; i++) {
                    sessionFingerprint[i] = sessionFingerprintSum[i] / (float)sessionFingerprintCount;
                }
                sessionFingerprintReady = true;
                Serial.println("AUTO-PAUSE: Session ujjlenyomat rogzitve (8s alapjan).");
            }
        }

        // 2. Ellenőrzési fázis (Ha már kész az ujjlenyomat)
        if (sessionFingerprintReady && motorRms > (float)backgroundRms * 2.0f) {
            float diff = 0;
            for (int i = 0; i < 64; i++) {
                diff += fabsf((currentFingerprint[i] / maxFp) - sessionFingerprint[i]);
            }
            
            // diff: 0 - 64 közötti érték.
            float threshold = 5.0f + (autoPauseSensitivity * 35.0f); 
            if (!paused && diff > threshold) {
                Serial.printf("AUTO-PAUSE: Idegen hangkep (diff: %.2f, threshold: %.2f) -> SZUNET\n", diff, threshold);
                paused = true;
                autoPausedBySystem = true;
                pauseReason = "Auto-Pause (foreign sound diff=" + String(diff, 1) + ")";
                lastAutoPauseTriggerMs = millis();
                stopBeep();
            }
            else if (paused && autoPausedBySystem && diff < (threshold * 0.8f)) {
                Serial.printf("AUTO-PAUSE: Ismeros hangkep ujra (diff: %.2f) -> FOLYTATAS\n", diff);
                paused = false;
                pauseReason = "";
                autoPausedBySystem = false;
                lastAutoPauseTriggerMs = millis();
                startBeep();
                resumeGraceWindows = 20;
            }
        } 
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
  if (rms > referenceRms)
  {
    aboveRefWindows++;
  }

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
          showingStats = false;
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
        else if (!showingStats)
        {
          showPercent();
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
uint8_t pairedRemoteMac[6] = {0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF};
bool hasPairedRemote = false;

void onEspNowDataRecv(const esp_now_recv_info_t *recv_info, const uint8_t *incomingData, int len) {
  if (!espNowEnabled) return;
  if (len < 1) return;
  char cmd = (char)incomingData[0];
  const uint8_t *src_addr = recv_info->src_addr;
  
  // Párosítási kérés kezelése ('B' = Bind Request)
  if (cmd == 'B') {
    Serial.printf("[ESP-NOW] Párosítási kérés érkezett: %02X:%02X:%02X:%02X:%02X:%02X\n",
                  src_addr[0], src_addr[1], src_addr[2], src_addr[3], src_addr[4], src_addr[5]);
    
    // Távirányító MAC címének elmentése
    memcpy(pairedRemoteMac, src_addr, 6);
    hasPairedRemote = true;
    prefs.putBytes("remMac", pairedRemoteMac, 6);
    
    // Válasz küldése a távirányítónak ('A' = Ack)
    if (!esp_now_is_peer_exist(src_addr)) {
      esp_now_peer_info_t peerInfo = {};
      memcpy(peerInfo.peer_addr, src_addr, 6);
      peerInfo.channel = 0;
      peerInfo.encrypt = false;
      esp_now_add_peer(&peerInfo);
    }
    char ack = 'A';
    esp_now_send(src_addr, (uint8_t*)&ack, sizeof(ack));
    
    // Megerősítő hangjelzés (2 rövid síp)
    beep(80); delay(60);
    beep(80);
    lastRemoteSeenMs = millis();
    return;
  }
  
  // Életjel (Heartbeat)
  if (cmd == 'H') {
    lastRemoteSeenMs = millis();
    return;
  }
  
  // Offline / Alvásba ment a távirányító
  if (cmd == 'O') {
    lastRemoteSeenMs = 0;
    return;
  }

  lastRemoteSeenMs = millis();
  Serial.printf("ESP-NOW Parancs: %c\n", cmd);
  
  if (cmd == 'S') { // START
    if (!running) {
      showingStats = false;
      waitingForAck = false;
      startMeasurement();
    }
  } 
  else if (cmd == 'E') { // STOP/END
    if (running) {
      stopMeasurement();
    } else if (waitingForAck || showingStats) {
      waitingForAck = false;
      showingStats = false;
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
  Serial.println("ESP-NOW inicializalva (Broadcast fogadas kesz)");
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
  espNowEnabled = prefs.getBool("espNowEn", false);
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
  if (prefs.getBytes("remMac", pairedRemoteMac, 6) == 6) {
    hasPairedRemote = true;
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
  // akkor próbáljuk meg feltölteni az adatokat a háttérben, de csak egyszer!
  static bool uploadTriggered = false;
  if (waitingForAck && !uploadTriggered && uploadMode == 0) {
    uploadTriggered = true;
    cloudUploadStatus = "pending";
    // Indítsunk egy külön feladatot a feltöltéshez, hogy ne blokkoljuk a loop-ot (DNS, gomb, stb.)
    xTaskCreate([](void* param){
      sendDataToSupabase();
      vTaskDelete(NULL);
    }, "upload_task", 8192, NULL, 1, NULL);
  }
  if (!waitingForAck) {
    uploadTriggered = false; // Reseteljük a következő méréshez
  }

  // Visszaállás mérésre kész állapotba (H) autoBackToReadySec után
  if ((waitingForAck || showingStats) && autoBackToReadySec > 0) {
    if (millis() - lastStateChangeMs > (unsigned long)autoBackToReadySec * 1000) {
      waitingForAck = false;
      showingStats = false;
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
  } else if (!running && !showingStats) {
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
              showingStats = false;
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