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
void startBeep();
void stopBeep();
void connectWiFi();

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
int dataPointCount = 0;
int32_t samples[SAMPLES_PER_WINDOW];

Preferences prefs;
float smoothedRms = 0;
float motorRms = 0;
float smoothedMotorRms = 0;
float currentPeakFreq = 0;
String cloudUploadStatus = "idle"; // idle, pending, success, error, no_wifi
bool running = false;
bool paused = false;
bool showingStats = false;
bool waitingForAck = false;
bool startTriggered = false;
float remaining = COUNTER_FULL;
unsigned long measurementStartMs = 0;

// Statisztika
uint32_t totalWindows = 0;
uint32_t aboveRefWindows = 0;
uint32_t resumeGraceWindows = 0; // Védelmi idő szüneteltetés után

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
float currentRpm = 0;
float smoothedRpm = 0;
float maxObservedRpm = 0;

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
// FONTOS: Az ESP32-S3 Octal (OPI) PSRAM verziójánál a GPIO 33-37 és a 26-32 tartomány 
// belsőleg foglalt vagy kerülendő. A GPIO 4, 5, 6 a mikrofoné (I2S). 
// A 7, 8, 21 lábak biztonságosak, nem ütköznek a perifériákkal.
// Bekotes: 595 SER(14.lab)->16, SRCLK(11.lab)->17, RCLK/Latch(12.lab)->18.
#define PIN_SER     16  // GPIO 16 -> 595 SER / DS
#define PIN_SRCLK   17  // GPIO 17 -> 595 SRCLK / SHCP
#define PIN_RCLK    18  // GPIO 18 -> 595 RCLK / STCP / Latch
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
// 1 = a hosszu (~24 mp) kijelzo onteszt lefut bootkor; 0 = kihagyja.
// A segment_helper.py-hoz 0 ajanlott, hogy a loop() gyorsan elerje a soros parancsokat.
#define ENABLE_DISPLAY_TEST 0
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
<html lang="hu">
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
        .score-big { font-size: 5em; font-weight: bold; color: #ff9800; line-height: 1; }
        .tabs { display: flex; margin-bottom: 15px; border-bottom: 1px solid #333; }
        .tab { flex: 1; padding: 10px; text-align: center; cursor: pointer; color: #888; border-bottom: 2px solid transparent; }
        .tab.active { color: #00e676; border-bottom-color: #00e676; font-weight: bold; }
        .content { display: none; }
        .content.active { display: block; }
        canvas { width: 100%; height: 200px; background: #1a1a1a; border-radius: 5px; margin-top: 10px; }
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
            <div class="tab active" onclick="showTab('live')">Mérés</div>
            <div class="tab" onclick="showTab('spectrum')">Spektrum</div>
            <div class="tab" onclick="showTab('calibrate')">Kalibráció</div>
            <div class="tab" onclick="showTab('doppler')">Sebesség</div>
            <div class="tab" onclick="showTab('network')">Hálózat</div>
            <div class="tab" onclick="showTab('config')">Beállítások</div>
        </div>

        <div id="live" class="content active">
            <div class="score-display">
                <div class="score-label">AKTUÁLIS PONTSZÁM</div>
                <div id="rem-val-big" class="score-big">-</div>
                <div id="rpm-val-display" style="font-size: 1.8em; color: #2196F3; font-weight: bold; display: none; margin-top: 5px; background: rgba(33, 150, 243, 0.1); border-radius: 10px; padding: 5px;">0 RPM</div>
                <div id="status-val-small" style="font-size: 0.9em; margin-top: 10px; color: #00e676;">IDLE</div>
                <div id="cloud-status-msg" style="text-align: center; margin-top: 10px; font-weight: bold; font-size: 0.85em; display: none;"></div>
            </div>
            <div class="card" style="padding: 10px; background: #1a1a1a;">
                <canvas id="rmsChart"></canvas>
            </div>

            <div id="controls-idle">
                <button class="btn" onclick="startMeasurement()">MÉRÉS INDÍTÁSA</button>
            </div>
            <div id="controls-running" style="display:none;">
                <div class="btn-group" style="display: flex; gap: 10px;">
                    <button id="pause-btn" class="btn btn-pause" onclick="pauseMeasurement()">SZÜNET</button>
                    <button id="stop-btn" class="btn btn-stop" onclick="stopMeasurement()">STOP</button>
                </div>
            </div>
            <div id="controls-finished" style="display:none;">
                <button class="btn" onclick="ackMeasurement()" style="background:#2196F3;">VISSZA / ÚJ MÉRÉS</button>
            </div>
        </div>

        <div id="spectrum" class="content">
            <div class="card">
                <canvas id="spectrumChart"></canvas>
            </div>
            <div id="spectrum-info" class="info" style="text-align:center; color:#00e676; font-weight:bold;">
                Motorhang analizátor <span id="spec-rpm-val" style="color: #2196F3; margin-left: 10px;"></span>
            </div>
            <div class="info" style="margin-top:10px; text-align:center;">
                A grafikon a hang frekvencia-összetételét mutatja (0-8000 Hz). 
                A motorhang stabil csúcsokként jelenik meg.
            </div>
        </div>

        <div id="calibrate" class="content">
            <div class="card">
                <div class="stats">
                    <div class="stat-item">Aktuális RMS<br><span id="cal-rms" class="stat-value">-</span></div>
                    <div class="stat-item">Becsült pont<br><span id="cal-score" class="stat-value">-</span></div>
                </div>
                <div class="info" style="margin-top:10px; text-align:center; color:#00e676;">
                    Ez a pontszám akkor maradna meg, ha végig ilyen hangerővel szólna a zene.
                </div>
            </div>
            <div class="card" style="border: 2px solid #00e676;">
                <h3 style="margin-top:0; color:#00e676; font-size: 1.1em;">Intelligens Tanítás</h3>
                <div class="info" style="margin-bottom:10px;">
                    Indítsd be a modellt különböző fordulatszámokon, és tanítsd meg a gépnek a három fő pontot. A rendszer ezekből számolja ki a pontos karakterisztikát.
                </div>
                
                <div style="display: flex; flex-direction: column; gap: 10px;">
                    <div>
                        <button id="train-btn-0" class="btn" 
                            onmousedown="startTraining(0)" onmouseup="stopTraining()"
                            ontouchstart="startTraining(0)" ontouchend="stopTraining()"
                            style="background:#00c853; font-weight: bold; margin-top:0;">
                            1. HALK / ALAPJÁRAT (9.5 PONT)
                        </button>
                        <div id="train-info-0" class="info" style="text-align:center;">-</div>
                    </div>
                    <div>
                        <button id="train-btn-1" class="btn" 
                            onmousedown="startTraining(1)" onmouseup="stopTraining()"
                            ontouchstart="startTraining(1)" ontouchend="stopTraining()"
                            style="background:#ff9800; font-weight: bold; margin-top:0;">
                            2. KÖZEPES GÁZ (6.0 PONT)
                        </button>
                        <div id="train-info-1" class="info" style="text-align:center;">-</div>
                    </div>
                    <div>
                        <button id="train-btn-2" class="btn" 
                            onmousedown="startTraining(2)" onmouseup="stopTraining()"
                            ontouchstart="startTraining(2)" ontouchend="stopTraining()"
                            style="background:#d50000; font-weight: bold; margin-top:0; color:white;">
                            3. TELJES GÁZ (3.0 PONT)
                        </button>
                        <div id="train-info-2" class="info" style="text-align:center;">-</div>
                    </div>
                </div>
                
                <div id="train-status" style="text-align:center; margin-top:10px; font-weight:bold; height:20px; font-size: 0.9em; color:#00e676;">A gombok nyomva tartásával végezd el a méréseket.</div>
            </div>
        </div>
        
        <div id="doppler" class="content">
            <div class="card">
                <div class="stats">
                    <div class="stat-item">Max Sebesség<br><span id="doppler-max-speed" class="stat-value">0 km/h</span></div>
                    <div class="stat-item">Központi Freq<br><span id="doppler-center-freq" class="stat-value">0 Hz</span></div>
                </div>
                <canvas id="dopplerChart"></canvas>
            </div>
            <div class="card">
                <h3 style="margin:0 0 10px 0; color:#2196F3; font-size: 1em;">Sebesség Kalkulátor</h3>
                <div class="form-group">
                    <label>Modell távolsága (m)</label>
                    <input type="number" id="dop-dist" value="100" onchange="calculateDopplerSpeed()">
                </div>
                <div class="info">A legközelebbi pont (CPA) becsült távolsága.</div>
            </div>
        </div>

        <div id="network" class="content">
            <div class="card">
                <h3 style="margin:0 0 10px 0; color:#00e676; font-size: 1em;">WiFi Kliens (Internet)</h3>
                <div id="sta-info" class="info" style="color:#eee; line-height:1.6;">-</div>
                <button id="retry-wifi-btn" class="btn" onclick="retryWifi()" style="display:none; background:#2196F3; margin-top:10px;">Csatlakozás megkísérlése</button>
            </div>
            <div class="card">
                <h3 style="margin:0 0 10px 0; color:#00e676; font-size: 1em;">Access Point (Saját hálózat)</h3>
                <div id="ap-info" class="info" style="color:#eee; line-height:1.6;">-</div>
                <div id="ap-clients" style="margin-top:10px; font-size:0.9em; color:#aaa;"></div>
            </div>
            <div class="card" style="border: 1px solid #333; font-size: 0.85em;">
                <h3 style="color: #00e676; margin-top: 0; font-size: 1.1em;">Rendszerinformáció</h3>
                <div style="display: flex; flex-direction: column; gap: 5px; color: #bbb;">
                    <div>Szabad RAM: <span id="sys-heap-net-admin" style="color: #eee;">-</span> KB</div>
                    <div>Összes PSRAM: <span id="sys-psram-total-net-admin" style="color: #eee;">-</span> KB</div>
                    <div>Szabad PSRAM: <span id="sys-psram-free-net-admin" style="color: #eee;">-</span> KB</div>
                </div>
            </div>
            <div class="card">
                <h3 style="margin:0 0 10px 0; color:#00e676; font-size: 1em;">Legutóbbi látogatók</h3>
                <div id="visitor-log" style="font-size:0.85em; color:#bbb;"></div>
            </div>
        </div>

        <div id="config" class="content">
            <div class="card">
                <form id="configForm">
                    <div class="form-group">
                        <label>Referencia RMS (Hangos)</label>
                        <input type="number" name="reference_rms" id="f-ref">
                    </div>
                    <div class="form-group">
                        <label>Alapzaj Limit (Csend)</label>
                        <input type="number" name="background_rms" id="f-bg">
                    </div>
                    <div class="form-group">
                        <label>Mérés hossza (másodperc)</label>
                        <input type="number" name="duration_sec" id="f-dur">
                    </div>
                    <div class="form-group">
                        <label>Váltószám (dB / duplázás)</label>
                        <select name="exchange_rate" id="f-exch">
                            <option value="3">3.0 (Szigorú)</option>
                            <option value="4">4.0</option>
                            <option value="5">5.0</option>
                            <option value="6">6.0 (Lineáris)</option>
                        </select>
                    </div>
                    <div class="form-group">
                        <label>
                            <input type="checkbox" name="show_indicator" id="f-ind" style="width: auto;"> Zajszint kijelző aktív
                        </label>
                        <div class="info">Ha be van kapcsolva, a kijelzőn látványos zajszint indikátor látható.</div>
                    </div>
                    <hr style="border: 0; border-top: 1px solid #333; margin: 20px 0;">
                    <div style="color: #00e676; font-weight: bold; margin-bottom: 10px;">Motor hangszűrő (FFT)</div>
                    <div class="form-group">
                        <label>Minimum frekvencia (Hz)</label>
                        <input type="number" name="min_freq" id="f-minf" min="20" max="8000">
                    </div>
                    <div class="form-group">
                        <label>Maximum frekvencia (Hz)</label>
                        <input type="number" name="max_freq" id="f-maxf" min="20" max="8000">
                    </div>
                    <hr style="border: 0; border-top: 1px solid #333; margin: 20px 0;">
                    <div style="color: #00e676; font-weight: bold; margin-bottom: 10px;">Fordulatszám (RPM) mérés</div>
                    <div class="form-group">
                        <label>Mérési mód</label>
                        <select name="rpm_mode" id="f-rpm-m">
                            <option value="0">Kikapcsolva</option>
                            <option value="1">Légcsavar alapú</option>
                            <option value="2">Motor (robbanás) alapú</option>
                        </select>
                    </div>
                    <div class="form-group">
                        <label>Légcsavar tollak száma</label>
                        <input type="number" name="prop_blades" id="f-rpm-pb" min="1" max="5">
                    </div>
                    <div class="form-group">
                        <label>Hengerek száma</label>
                        <input type="number" name="engine_cylinders" id="f-rpm-ec" min="1" max="12">
                    </div>
                    <div class="form-group">
                        <label>Ütem (2/4)</label>
                        <select name="engine_strokes" id="f-rpm-es">
                            <option value="2">2-ütemű</option>
                            <option value="4">4-ütemű</option>
                        </select>
                    </div>
                    <hr style="border: 0; border-top: 1px solid #333; margin: 20px 0;">
                    <div style="color: #ff9800; font-weight: bold; margin-bottom: 10px;">Tanított mérési pontok (Manuális korrekció)</div>
                    <div class="form-group">
                        <label>1. Pont (9.5) RMS érték</label>
                        <input type="number" name="t_rms_0" id="f-trms0">
                    </div>
                    <div class="form-group">
                        <label>2. Pont (6.0) RMS érték</label>
                        <input type="number" name="t_rms_1" id="f-trms1">
                    </div>
                    <div class="form-group">
                        <label>3. Pont (3.0) RMS érték</label>
                        <input type="number" name="t_rms_2" id="f-trms2">
                    </div>
                    <div class="info">Figyelem: Ezen értékek módosítása közvetlenül befolyásolja a mérés görbéjét! Csak akkor változtasd, ha tudod mit csinálsz.</div>
                    <hr style="border: 0; border-top: 1px solid #333; margin: 20px 0;">
                    <button type="button" class="btn btn-save" onclick="saveConfig()">Beállítások mentése</button>
                    <hr style="border: 0; border-top: 1px solid #333; margin: 20px 0;">
                    <div style="color: #f44336; font-weight: bold; margin-bottom: 10px;">Rendszer Paraméterek</div>
                    <div class="form-group">
                        <label>Admin Belépési Jelszó</label>
                        <input type="password" name="admin_pass" id="f-apass">
                    </div>
                    <div class="form-group">
                        <label>Eszköz Saját WiFi (AP) Neve</label>
                        <input type="text" name="ap_ssid" id="f-ap_ssid">
                    </div>
                    <div class="form-group">
                        <label>Eszköz Saját WiFi (AP) Jelszava</label>
                        <input type="password" name="ap_pass" id="f-ap_pass">
                    </div>
                    <div class="form-group">
                        <label>WiFi Hálózat (Kliens) SSID</label>
                        <div style="display:flex; gap:5px;">
                            <input type="text" name="wifi_ssid" id="f-wssid" list="wifi-list">
                            <button type="button" onclick="scanWifi()" style="width:auto; padding:5px 10px; margin:0; font-size:0.8em; background:#2196F3; color:white;">Keresés</button>
                        </div>
                    </div>
                    <div class="form-group">
                        <label>WiFi Hálózat (Kliens) Jelszó</label>
                        <input type="password" name="wifi_pass" id="f-wpass">
                    </div>
                    <div class="form-group">
                        <label>WiFi Hotspot (Fallback) SSID</label>
                        <div style="display:flex; gap:5px;">
                            <input type="text" name="fallback_ssid" id="f-fssid" list="wifi-list">
                            <button type="button" onclick="scanWifi()" style="width:auto; padding:5px 10px; margin:0; font-size:0.8em; background:#2196F3; color:white;">Keresés</button>
                        </div>
                    </div>
                    <div class="form-group">
                        <label>WiFi Hotspot (Fallback) Jelszó</label>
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
                        <label>Eszköz Azonosító (Device ID)</label>
                        <input type="text" name="device_id" id="f-devid">
                    </div>
                    <datalist id="wifi-list"></datalist>
                    <button type="button" class="btn btn-save" style="background: #f44336;" onclick="saveConfig()">Rendszermentés</button>
                </form>

                <div class="card" style="margin-top: 30px; border: 1px solid #333; font-size: 0.85em;">
                    <h3 style="color: #00e676; margin-top: 0; font-size: 1.1em;">Rendszerinformáció</h3>
                    <div style="display: flex; flex-direction: column; gap: 5px; color: #bbb;">
                        <div>Szabad RAM: <span id="sys-heap" style="color: #eee;">-</span> KB</div>
                        <div>Összes PSRAM: <span id="sys-psram-total" style="color: #eee;">-</span> KB</div>
                        <div>Szabad PSRAM: <span id="sys-psram-free" style="color: #eee;">-</span> KB</div>
                        <div>Flash (LittleFS): <span id="sys-fs-used" style="color: #eee;">-</span> / <span id="sys-fs-total" style="color: #eee;">-</span> KB</div>
                    </div>
                </div>
            </div>
        </div>
        <div style="text-align: center; margin-top: 30px; border-top: 1px solid #333; padding-top: 10px;">
            <a href="/" style="color: #00e676; text-decoration: none; font-size: 0.9em; font-weight: bold;">← Vissza a Mérési Panelre</a>
        </div>
    </div>

    <script>
        function showTab(id) {
            document.querySelectorAll('.content').forEach(c => c.classList.remove('active'));
            document.querySelectorAll('.tab').forEach(t => t.classList.remove('active'));
            document.getElementById(id).classList.add('active');
            if(event && event.target) event.target.classList.add('active');
            if(id === 'config') fetchConfig();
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

        function drawChart(canvasId, data, remData, step) {
            const canvas = document.getElementById(canvasId);
            if (!canvas) return;
            const ctx = canvas.getContext('2d');
            const dpr = window.devicePixelRatio || 1;
            const rect = canvas.getBoundingClientRect();
            canvas.width = rect.width * dpr;
            canvas.height = rect.height * dpr;
            ctx.scale(dpr, dpr);
            ctx.clearRect(0, 0, rect.width, rect.height);
            const padding = { top: 20, right: 10, bottom: 30, left: 40 };
            const graphWidth = rect.width - padding.left - padding.right;
            const graphHeight = rect.height - padding.top - padding.bottom;
            if (!data || data.length < 2) return;
            // maxRMS keresése ciklussal a stack overflow elkerülésére
            let maxRMS = configData.reference_rms * 1.1;
            if (maxRMS < 1000) maxRMS = 1000;
            for (let i = 0; i < data.length; i++) {
                if (data[i] > maxRMS) maxRMS = data[i];
            }
            
            const stepX = graphWidth / (data.length - 1);
            const getY = (v) => padding.top + graphHeight - (v * (graphHeight / maxRMS));
            const getX = (i) => padding.left + i * stepX;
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
                        ctx.strokeStyle = ['#00e676', '#ff9800', '#f44336'][i]; // Zöld (9.5), Narancs (6.0), Piros (3.0)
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
                const hue = 140 + (i / spectrum.length) * 100;
                ctx.fillStyle = `hsl(${hue}, 80%, 50%)`;
                ctx.fillRect(i * barWidth, h - barHeight, Math.max(1, barWidth - 1), barHeight);
            });
            if (configData.min_freq && configData.max_freq) {
            // A spektrum 0-8000 Hz-et fed le (256 pont)
            const minX = (configData.min_freq / 8000) * w, maxX = (configData.max_freq / 8000) * w;
                ctx.fillStyle = 'rgba(0, 230, 118, 0.15)'; ctx.fillRect(minX, 0, maxX - minX, h);
                ctx.strokeStyle = 'rgba(0, 230, 118, 0.5)'; ctx.setLineDash([5, 5]);
                ctx.beginPath(); ctx.moveTo(minX, 0); ctx.lineTo(minX, h); ctx.stroke();
                ctx.beginPath(); ctx.moveTo(maxX, 0); ctx.lineTo(maxX, h); ctx.stroke();
                ctx.setLineDash([]);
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

        let lastFreqData = [];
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

        async function fetchData() {
            try {
                const response = await fetch('/api/data');
                const data = await response.json();
                const score = data.final_remaining !== undefined ? data.final_remaining.toFixed(1) : (data.status === "idle" ? "10.0" : "-");
                if(document.getElementById('rem-val-big')) {
                    document.getElementById('rem-val-big').innerText = score;
                    const val = parseFloat(score);
                    if (val > 7) document.getElementById('rem-val-big').style.color = "#00e676";
                    else if (val > 4) document.getElementById('rem-val-big').style.color = "#ff9800";
                    else document.getElementById('rem-val-big').style.color = "#f44336";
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
                const status = data.status, isRunning = (status === "running"), isPaused = (status === "paused"), isFinished = (status === "finished");
                if(document.getElementById('status-val-small')) {
                    if (isPaused) { document.getElementById('status-val-small').innerText = "SZÜNETELTETVE"; document.getElementById('status-val-small').style.color = "#ff9800"; document.getElementById('rem-val-big').style.opacity = (Math.floor(Date.now() / 500) % 2) ? 1 : 0.3; }
                    else if (isRunning) { document.getElementById('status-val-small').innerText = "MÉRÉS FOLYAMATBAN..."; document.getElementById('status-val-small').style.color = "#ff9800"; document.getElementById('rem-val-big').style.opacity = 1; }
                    else if (isFinished) { document.getElementById('status-val-small').innerText = "MÉRÉS KÉSZ / EREDMÉNY"; document.getElementById('status-val-small').style.color = "#00e676"; document.getElementById('rem-val-big').style.opacity = 1; }
                    else { document.getElementById('status-val-small').innerText = "IDLE / KÉSZ"; document.getElementById('status-val-small').style.color = "#00e676"; document.getElementById('rem-val-big').style.opacity = 1; }
                }
                if (isRunning || isPaused) {
                    document.getElementById('controls-idle').style.display = 'none'; document.getElementById('controls-running').style.display = 'block'; document.getElementById('controls-finished').style.display = 'none';
                    document.getElementById('pause-btn').innerText = isPaused ? "FOLYTATÁS" : "SZÜNET";
                    document.getElementById('stop-btn').disabled = false; document.getElementById('stop-btn').innerText = "STOP"; document.getElementById('pause-btn').disabled = false;
                } else if (isFinished) {
                    document.getElementById('controls-idle').style.display = 'none'; document.getElementById('controls-running').style.display = 'none'; document.getElementById('controls-finished').style.display = 'block';
                    document.querySelector('#controls-finished .btn').disabled = false;
                } else {
                    document.getElementById('controls-idle').style.display = 'block'; document.getElementById('controls-running').style.display = 'none'; document.getElementById('controls-finished').style.display = 'none';
                    const idleBtn = document.querySelector('#controls-idle .btn');
                    if(idleBtn) { idleBtn.innerText = "MÉRÉS INDÍTÁSA"; idleBtn.disabled = false; }
                }
                if (data.curve) drawChart('rmsChart', data.curve, data.remaining_curve, data.step);
                else drawChart('rmsChart', [], [], 1);
                if (data.freq_curve) {
                    lastFreqData = data.freq_curve;
                    drawFreqChart('dopplerChart', data.freq_curve, data.step);
                    if (data.status === "finished") calculateDopplerSpeed();
                }
                if (data.spectrum) drawSpectrum('spectrumChart', data.spectrum);
                if (data.heap && document.getElementById('sys-heap')) {
                    document.getElementById('sys-heap').innerText = Math.round(data.heap / 1024);
                    document.getElementById('sys-psram-total').innerText = Math.round(data.psram_total / 1024);
                    document.getElementById('sys-psram-free').innerText = Math.round(data.psram_free / 1024);
                }
            } catch (e) { console.error(e); }
        }

        async function startMeasurement() { try { const btn = document.querySelector('#controls-idle .btn'); if(btn) btn.disabled = true; await fetch('/api/start', { method: 'POST' }); setTimeout(fetchData, 200); } catch (e) { console.error(e); } }
        async function stopMeasurement() {
            const btn = document.getElementById('stop-btn'); if (!btn) return;
            const originalText = btn.innerText; btn.innerText = "LEÁLLÍTÁS..."; btn.disabled = true;
            try { await fetch('/api/stop', { method: 'POST' }); setTimeout(fetchData, 500); } catch (e) { console.error(e); btn.innerText = originalText; btn.disabled = false; }
        }
        async function ackMeasurement() { try { const btn = document.querySelector('#controls-finished .btn'); if(btn) btn.disabled = true; drawChart('rmsChart', [], [], 1); await fetch('/api/ack', { method: 'POST' }); setTimeout(fetchData, 500); } catch (e) { console.error(e); } }
        async function pauseMeasurement() { try { await fetch('/api/pause', { method: 'POST' }); fetchData(); } catch (e) { console.error(e); } }
        let isTraining = false;
        let trainingPointIdx = -1;
        async function startTraining(idx) {
            if(isTraining) return;
            isTraining = true;
            trainingPointIdx = idx;
            document.getElementById('train-status').innerText = "TANÍTÁS (PONT: " + [9.5, 6, 3][idx] + ")...";
            document.getElementById('train-status').style.color = "#ff9800";
            try { await fetch('/api/start_training?point=' + idx, { method: 'POST' }); } catch (e) {}
        }
        async function stopTraining() {
            if(!isTraining) return;
            const idx = trainingPointIdx;
            document.getElementById('train-status').innerText = "ELEMZÉS...";
            try {
                const response = await fetch('/api/stop_training', { method: 'POST' });
                const res = await response.json();
                isTraining = false;
                trainingPointIdx = -1;
                if(res.status === "ok") {
                    document.getElementById('train-status').innerText = "SIKER!";
                    document.getElementById('train-status').style.color = "#00e676";
                    setTimeout(() => { document.getElementById('train-status').innerText = "A gombok nyomva tartásával végezd el a méréseket."; }, 3000);
                    fetchConfig();
                } else {
                    document.getElementById('train-status').innerText = "HIBA: KEVÉS ADAT";
                }
            } catch (e) { 
                isTraining = false;
                trainingPointIdx = -1;
                document.getElementById('train-status').innerText = "HIBA"; 
            }
        }
        async function fetchConfig() {
            try {
                const response = await fetch('/api/config');
                const c = await response.json();
                configData = c;
                if (document.getElementById('f-ref')) {
                    document.getElementById('f-ref').value = c.reference_rms; document.getElementById('f-bg').value = c.background_rms;
                    document.getElementById('f-dur').value = c.duration_sec; document.getElementById('f-exch').value = c.exchange_rate;
                    document.getElementById('f-ind').checked = c.show_indicator; document.getElementById('f-minf').value = c.min_freq;
                    document.getElementById('f-maxf').value = c.max_freq; document.getElementById('f-rpm-ec').value = c.engine_cylinders;
                    document.getElementById('f-rpm-es').value = c.engine_strokes; document.getElementById('f-rpm-pb').value = c.prop_blades;
                    document.getElementById('f-rpm-m').value = c.rpm_mode;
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
                                    el.innerHTML = `<span style="color:#00e676;">KÉSZ:</span> ${Math.round(p.rms)} RMS | ${p.min_f}-${p.max_f} Hz`;
                                } else {
                                    el.innerHTML = "Még nincs tanítva";
                                }
                            }
                        });
                    }
                }
            } catch (e) { console.error(e); }
        }
        async function saveConfig() {
            const data = {
                reference_rms: parseInt(document.getElementById('f-ref').value), background_rms: parseInt(document.getElementById('f-bg').value),
                duration_sec: parseFloat(document.getElementById('f-dur').value), exchange_rate: parseFloat(document.getElementById('f-exch').value),
                show_indicator: document.getElementById('f-ind').checked, min_freq: parseInt(document.getElementById('f-minf').value),
                max_freq: parseInt(document.getElementById('f-maxf').value), engine_cylinders: parseInt(document.getElementById('f-rpm-ec').value),
                engine_strokes: parseInt(document.getElementById('f-rpm-es').value), prop_blades: parseInt(document.getElementById('f-rpm-pb').value),
                rpm_mode: parseInt(document.getElementById('f-rpm-m').value),
                t_rms_0: parseInt(document.getElementById('f-trms0').value),
                t_rms_1: parseInt(document.getElementById('f-trms1').value),
                t_rms_2: parseInt(document.getElementById('f-trms2').value),
                admin_pass: document.getElementById('f-apass').value,
                ap_ssid: document.getElementById('f-ap_ssid').value,
                ap_pass: document.getElementById('f-ap_pass').value,
                wifi_ssid: document.getElementById('f-wssid').value,
                wifi_pass: document.getElementById('f-wpass').value,
                fallback_ssid: document.getElementById('f-fssid').value,
                fallback_pass: document.getElementById('f-fpass').value,
                supabase_url: document.getElementById('f-surl').value,
                supabase_key: document.getElementById('f-skey').value,
                device_id: document.getElementById('f-devid').value
            };
            try {
                const response = await fetch('/api/config', { method: 'POST', headers: { 'Content-Type': 'application/json' }, body: JSON.stringify(data) });
                if (response.ok) alert('Beállítások elmentve!'); else alert('Hiba a mentés során!');
            } catch (e) { alert('Hiba: ' + e); }
        }
        async function retryWifi() {
            const btn = document.getElementById('retry-wifi-btn');
            if(btn) btn.disabled = true;
            try {
                await fetch('/api/retry_wifi', { method: 'POST' });
                alert('WiFi csatlakozási kísérlet elindítva. Kérlek várj kb. 15 másodpercet.');
            } catch (e) { alert('Hiba: ' + e); }
            if(btn) btn.disabled = false;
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
                }
            } catch (e) { console.error(e); }
        }
        window.onload = () => { fetchConfig(); fetchData(); fetchStats(); setInterval(fetchData, 1000); setInterval(fetchStats, 5000); };
    </script>
</body>
</html>
)rawliteral";

const char INDEX_HTML[] PROGMEM = R"rawliteral(
<!DOCTYPE html>
<html lang="hu">
<head>
    <meta charset="UTF-8">
    <meta name="viewport" content="width=device-width, initial-scale=1.0">
    <title>IMACnoise - Mérési Panel</title>
    <style>
        body { font-family: sans-serif; background: #121212; color: #e0e0e0; margin: 0; padding: 10px; }
        .container { max-width: 500px; margin: auto; }
        h1 { color: #00e676; text-align: center; font-size: 1.5em; margin: 10px 0; }
        .card { background: #1e1e1e; padding: 15px; border-radius: 10px; margin-bottom: 15px; box-shadow: 0 4px 6px rgba(0,0,0,0.3); }
        .score-display { text-align: center; margin: 20px 0; }
        .score-label { font-size: 1em; color: #aaa; margin-bottom: 5px; }
        .score-big { font-size: 5em; font-weight: bold; color: #ff9800; line-height: 1; }
        .tabs { display: flex; margin-bottom: 15px; border-bottom: 1px solid #333; }
        .tab { flex: 1; padding: 10px; text-align: center; cursor: pointer; color: #888; border-bottom: 2px solid transparent; }
        .tab.active { color: #00e676; border-bottom-color: #00e676; font-weight: bold; }
        .content { display: none; }
        .content.active { display: block; }
        canvas { width: 100%; height: 200px; background: #1a1a1a; border-radius: 5px; margin-top: 10px; }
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
            <div class="tab active" onclick="showTab('live')">Mérés</div>
            <div class="tab" onclick="showTab('doppler')">Sebesség</div>
            <div class="tab" onclick="showTab('network')">Hálózat</div>
        </div>
        
        <div id="live" class="content active">
            <div class="score-display">
                <div class="score-label">AKTUÁLIS PONTSZÁM</div>
                <div id="rem-val-big" class="score-big">-</div>
                <div id="rpm-val-display" style="font-size: 1.8em; color: #2196F3; font-weight: bold; display: none; margin-top: 5px; background: rgba(33, 150, 243, 0.1); border-radius: 10px; padding: 5px;">0 RPM</div>
                <div id="status-val-small" style="font-size: 0.9em; margin-top: 10px; color: #00e676;">IDLE</div>
                <div id="cloud-status-msg" style="text-align: center; margin-top: 10px; font-weight: bold; font-size: 0.85em; display: none;"></div>
            </div>
            <div class="card" style="padding: 10px; background: #1a1a1a;">
                <canvas id="rmsChart"></canvas>
            </div>

            <div id="controls-idle">
                <button class="btn" onclick="startMeasurement()">MÉRÉS INDÍTÁSA</button>
            </div>
            <div id="controls-running" style="display:none;">
                <div class="btn-group" style="display: flex; gap: 10px;">
                    <button id="pause-btn" class="btn btn-pause" onclick="pauseMeasurement()">SZÜNET</button>
                    <button id="stop-btn" class="btn btn-stop" onclick="stopMeasurement()">STOP</button>
                </div>
            </div>
            <div id="controls-finished" style="display:none;">
                <button class="btn" onclick="ackMeasurement()" style="background:#2196F3;">VISSZA / ÚJ MÉRÉS</button>
            </div>
        </div>

        <div id="doppler" class="content">
            <div class="card">
                <div class="stats">
                    <div class="stat-item">Max Sebesség<br><span id="doppler-max-speed" class="stat-value">0 km/h</span></div>
                    <div class="stat-item">Központi Freq<br><span id="doppler-center-freq" class="stat-value">0 Hz</span></div>
                </div>
                <canvas id="dopplerChart"></canvas>
            </div>
            <div class="info" style="margin-top:10px; text-align:center;">
                A modell sebességének becslése a Doppler-hatás alapján.
            </div>
        </div>

        <div id="network" class="content">
            <div class="card">
                <h3 style="margin:0 0 10px 0; color:#00e676; font-size: 1em;">WiFi Kliens (Internet)</h3>
                <div id="sta-info" class="info" style="color:#eee; line-height:1.6;">-</div>
                <button id="retry-wifi-btn" class="btn" onclick="retryWifi()" style="display:none; background:#2196F3; margin-top:10px;">Csatlakozás megkísérlése</button>
            </div>
            <div class="card">
                <h3 style="margin:0 0 10px 0; color:#00e676; font-size: 1em;">Access Point (Saját hálózat)</h3>
                <div id="ap-info" class="info" style="color:#eee; line-height:1.6;">-</div>
                <div id="ap-clients" style="margin-top:10px; font-size:0.9em; color:#aaa;"></div>
            </div>
            <div class="card" style="border: 1px solid #333; font-size: 0.85em;">
                <h3 style="color: #00e676; margin-top: 0; font-size: 1.1em;">Rendszerinformáció</h3>
                <div style="display: flex; flex-direction: column; gap: 5px; color: #bbb;">
                    <div>Szabad RAM: <span id="sys-heap-net-user" style="color: #eee;">-</span> KB</div>
                    <div>Összes PSRAM: <span id="sys-psram-total-net-user" style="color: #eee;">-</span> KB</div>
                    <div>Szabad PSRAM: <span id="sys-psram-free-net-user" style="color: #eee;">-</span> KB</div>
                </div>
            </div>
            <div class="card">
                <h3 style="margin:0 0 10px 0; color:#00e676; font-size: 1em;">Legutóbbi látogatók</h3>
                <div id="visitor-log" style="font-size:0.85em; color:#bbb;"></div>
            </div>
        </div>

        <div style="text-align: center; margin-top: 30px; border-top: 1px solid #333; padding-top: 10px;">
            <a href="/admin" style="color: #444; text-decoration: none; font-size: 0.8em;">Adminisztrációs felület</a>
        </div>
    </div>

    <script>
        function showTab(id) {
            document.querySelectorAll('.content').forEach(c => c.classList.remove('active'));
            document.querySelectorAll('.tab').forEach(t => t.classList.remove('active'));
            document.getElementById(id).classList.add('active');
            if(event && event.target) event.target.classList.add('active');
        }

        let configData = { reference_rms: 30000, background_rms: 500 };

        function drawChart(canvasId, data, remData, step) {
            const canvas = document.getElementById(canvasId);
            if (!canvas) return;
            const ctx = canvas.getContext('2d');
            const dpr = window.devicePixelRatio || 1;
            const rect = canvas.getBoundingClientRect();
            canvas.width = rect.width * dpr;
            canvas.height = rect.height * dpr;
            ctx.scale(dpr, dpr);
            ctx.clearRect(0, 0, rect.width, rect.height);
            const padding = { top: 20, right: 10, bottom: 30, left: 40 };
            const graphWidth = rect.width - padding.left - padding.right;
            const graphHeight = rect.height - padding.top - padding.bottom;
            if (!data || data.length < 2) return;
            // maxRMS keresése ciklussal a stack overflow elkerülésére
            let maxRMS = configData.reference_rms * 1.1;
            if (maxRMS < 1000) maxRMS = 1000;
            for (let i = 0; i < data.length; i++) {
                if (data[i] > maxRMS) maxRMS = data[i];
            }
            const stepX = graphWidth / (data.length - 1);
            const getY = (v) => padding.top + graphHeight - (v * (graphHeight / maxRMS));
            const getX = (i) => padding.left + i * stepX;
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
                        ctx.strokeStyle = ['#00e676', '#ff9800', '#f44336'][i]; // Zöld (9.5), Narancs (6.0), Piros (3.0)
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
            ctx.strokeStyle = '#4169e1'; ctx.lineWidth = 2; ctx.beginPath();
            data.forEach((v, i) => { const x = getX(i); const y = getY(v); if (i === 0) ctx.moveTo(x, y); else ctx.lineTo(x, y); });
            ctx.stroke();
            if (remData && remData.length > 0) {
                ctx.strokeStyle = '#ff9800'; ctx.setLineDash([3, 3]); ctx.beginPath();
                remData.forEach((v, i) => { const x = getX(i); const y = padding.top + graphHeight - (v * (graphHeight / 10)); if (i === 0) ctx.moveTo(x, y); else ctx.lineTo(x, y); });
                ctx.stroke(); ctx.setLineDash([]);
            }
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

        let lastFreqData = [];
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

        async function fetchData() {
            try {
                const response = await fetch('/api/data');
                const data = await response.json();
                const score = data.final_remaining !== undefined ? data.final_remaining.toFixed(1) : (data.status === "idle" ? "10.0" : "-");
                if(document.getElementById('rem-val-big')) {
                    document.getElementById('rem-val-big').innerText = score;
                    const val = parseFloat(score);
                    if (val > 7) document.getElementById('rem-val-big').style.color = "#00e676";
                    else if (val > 4) document.getElementById('rem-val-big').style.color = "#ff9800";
                    else document.getElementById('rem-val-big').style.color = "#f44336";
                }
                if(data.rpm !== undefined && data.rpm > 0) {
                    const rpmTxt = Math.round(data.rpm) + " RPM";
                    if(document.getElementById('rpm-val-display')) { document.getElementById('rpm-val-display').innerText = rpmTxt; document.getElementById('rpm-val-display').style.display = 'block'; }
                } else {
                    if(document.getElementById('rpm-val-display')) document.getElementById('rpm-val-display').style.display = 'none';
                }
                const status = data.status, isRunning = (status === "running"), isPaused = (status === "paused"), isFinished = (status === "finished");
                if(document.getElementById('status-val-small')) {
                    if (isPaused) { document.getElementById('status-val-small').innerText = "SZÜNETELTETVE"; document.getElementById('status-val-small').style.color = "#ff9800"; document.getElementById('rem-val-big').style.opacity = (Math.floor(Date.now() / 500) % 2) ? 1 : 0.3; }
                    else if (isRunning) { document.getElementById('status-val-small').innerText = "MÉRÉS FOLYAMATBAN..."; document.getElementById('status-val-small').style.color = "#ff9800"; document.getElementById('rem-val-big').style.opacity = 1; }
                    else if (isFinished) { document.getElementById('status-val-small').innerText = "MÉRÉS KÉSZ / EREDMÉNY"; document.getElementById('status-val-small').style.color = "#00e676"; document.getElementById('rem-val-big').style.opacity = 1; }
                    else { document.getElementById('status-val-small').innerText = "IDLE / KÉSZ"; document.getElementById('status-val-small').style.color = "#00e676"; document.getElementById('rem-val-big').style.opacity = 1; }
                }
                if (isRunning || isPaused) {
                    document.getElementById('controls-idle').style.display = 'none'; document.getElementById('controls-running').style.display = 'block'; document.getElementById('controls-finished').style.display = 'none';
                    document.getElementById('pause-btn').innerText = isPaused ? "FOLYTATÁS" : "SZÜNET";
                } else if (isFinished) {
                    document.getElementById('controls-idle').style.display = 'none'; document.getElementById('controls-running').style.display = 'none'; document.getElementById('controls-finished').style.display = 'block';
                } else {
                    document.getElementById('controls-idle').style.display = 'block'; document.getElementById('controls-running').style.display = 'none'; document.getElementById('controls-finished').style.display = 'none';
                }
                if (data.curve) drawChart('rmsChart', data.curve, data.remaining_curve, data.step);
                if (data.freq_curve) {
                    lastFreqData = data.freq_curve;
                    drawFreqChart('dopplerChart', data.freq_curve, data.step);
                    if (data.status === "finished") calculateDopplerSpeed();
                }
                
                const cloudStatus = data.cloud_status || "idle";
                const cloudMsg = document.getElementById('cloud-status-msg');
                if (cloudMsg) {
                    if (cloudStatus === "pending") {
                        cloudMsg.innerText = "☁️ Mentés a felhőbe...";
                        cloudMsg.style.color = "#ff9800";
                        cloudMsg.style.display = "block";
                    } else if (cloudStatus === "success") {
                        cloudMsg.innerText = "✅ Sikeres felhő szinkronizáció";
                        cloudMsg.style.color = "#00e676";
                        cloudMsg.style.display = "block";
                    } else if (cloudStatus === "error") {
                        cloudMsg.innerText = "❌ Felhő mentési hiba!";
                        cloudMsg.style.color = "#f44336";
                        cloudMsg.style.display = "block";
                    } else if (cloudStatus === "no_wifi") {
                        cloudMsg.innerText = "📡 Nincs WiFi, felhő mentés kihagyva";
                        cloudMsg.style.color = "#888";
                        cloudMsg.style.display = "block";
                    } else {
                        cloudMsg.style.display = "none";
                    }
                }
            } catch (e) { console.error(e); }
        }

        async function startMeasurement() { try { await fetch('/api/start', { method: 'POST' }); setTimeout(fetchData, 200); } catch (e) { console.error(e); } }
        async function stopMeasurement() { try { await fetch('/api/stop', { method: 'POST' }); setTimeout(fetchData, 500); } catch (e) { console.error(e); } }
        async function ackMeasurement() { try { await fetch('/api/ack', { method: 'POST' }); setTimeout(fetchData, 500); } catch (e) { console.error(e); } }
        async function pauseMeasurement() { try { await fetch('/api/pause', { method: 'POST' }); fetchData(); } catch (e) { console.error(e); } }
        
        async function retryWifi() {
            const btn = document.getElementById('retry-wifi-btn');
            if(btn) btn.disabled = true;
            try {
                await fetch('/api/retry_wifi', { method: 'POST' });
                alert('WiFi csatlakozási kísérlet elindítva. Kérlek várj kb. 15 másodpercet.');
            } catch (e) { alert('Hiba: ' + e); }
            if(btn) btn.disabled = false;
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
                    if(document.getElementById('sys-heap-net-user')) document.getElementById('sys-heap-net-user').innerText = Math.round(data.heap / 1024);
                    if(document.getElementById('sys-psram-total-net-user')) document.getElementById('sys-psram-total-net-user').innerText = Math.round(data.psram_total / 1024);
                    if(document.getElementById('sys-psram-free-net-user')) document.getElementById('sys-psram-free-net-user').innerText = Math.round(data.psram_free / 1024);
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
        window.onload = () => { fetchConfig(); fetchData(); fetchStats(); setInterval(fetchData, 1000); setInterval(fetchStats, 5000); };
    </script>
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
    Serial.println("Adatok elmentve a helyi tarolora.");
  } else {
    Serial.println("Hiba az adatok mentese közben!");
  }
  file.close();

  // Osszesitett meresi naplohoz adas (opcionalis)
  File logFile = LittleFS.open("/measurements.log", FILE_APPEND);
  if (logFile) {
    logFile.println(json);
    logFile.close();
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
        request->send(200, "text/html", "<html><head><meta charset='UTF-8'></head><body style='background:#121212;color:white;text-align:center;padding:50px;'><h1>Nincs szabad slot!</h1><p>Sajnos túl sokan csatlakoznak egyszerre az eszközhöz (max 8 fő).<br>Kérjük próbáld meg később!</p></body></html>");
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
            errorMsg = "<p style='color:#ff5252; font-size:0.9em; margin-bottom:10px;'>Hibás jelszó! Próbáld újra.</p>";
        }
        String html = "<!DOCTYPE html><html><head><meta charset='UTF-8'><meta name='viewport' content='width=device-width, initial-scale=1.0'>";
        html += "<style>body{font-family:sans-serif;background:#121212;color:#e0e0e0;display:flex;justify-content:center;align-items:center;height:100vh;margin:0;}";
        html += ".card{background:#1e1e1e;padding:30px;border-radius:10px;text-align:center;box-shadow:0 4px 6px rgba(0,0,0,0.3);width:80%;max-width:300px;}";
        html += "input{padding:12px;margin:10px 0;width:100%;box-sizing:border-box;background:#2c2c2c;border:1px solid #444;border-radius:5px;color:white;font-size:16px;}";
        html += "button{background:#00e676;color:black;border:none;padding:12px;border-radius:5px;cursor:pointer;width:100%;font-weight:bold;font-size:16px; margin-top:10px;}</style></head>";
        html += "<body><div class='card'><h2>Admin Belépés</h2>" + errorMsg + "<form action='/admin' method='GET'>";
        html += "<input type='password' name='p' placeholder='Jelszó' autofocus>";
        html += "<button type='submit'>Belépés</button></form>";
        html += "<p style='font-size:0.8em;color:#666;margin-top:20px;'><a href='/' style='color:#666;text-decoration:none;'>Vissza a méréshez</a></p></div></body></html>";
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
        request->send(400, "text/plain", "WiFi csatlakozas mar folyamatban van.");
    } else {
        connectWiFi();
        request->send(200, "text/plain", "WiFi csatlakozas megkezdve.");
    }
  });

  server.on("/api/stats", HTTP_GET, [](AsyncWebServerRequest *request){
    DynamicJsonDocument doc(4096);
    doc["uptime"] = millis() / 1000;
    doc["heap"] = ESP.getFreeHeap();
    doc["psram_total"] = ESP.getPsramSize();
    doc["psram_free"] = ESP.getFreePsram();
    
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
  });

  server.on("/api/data", HTTP_GET, [](AsyncWebServerRequest *request){
    // Használjunk heap-et a nagy JSON dokumentumhoz
    DynamicJsonDocument* docPtr = new DynamicJsonDocument(32 * 1024);
    DynamicJsonDocument& doc = *docPtr;
    
    doc["avg_rms"] = (uint32_t)smoothedRms;
    doc["motor_rms"] = (uint32_t)smoothedMotorRms;
    doc["rpm"] = (uint32_t)smoothedRpm;
    doc["final_remaining"] = remaining;
    
    doc["heap"] = ESP.getFreeHeap();
    doc["psram_free"] = ESP.getFreePsram();

    if (running && paused) doc["status"] = "paused";
    else if (running) doc["status"] = "running";
    else if (waitingForAck) doc["status"] = "finished";
    else doc["status"] = "idle";
    
    doc["cloud_status"] = cloudUploadStatus;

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

    JsonArray spec = doc.createNestedArray("spectrum");
    for (int i = 0; i < 512; i++) {
        spec.add((int)spectrum_data[i]);
    }

    if (dataPointCount > 0) {
      JsonArray curve = doc.createNestedArray("curve");
      int step = 1;
      if (dataPointCount > 600) step = dataPointCount / 300;
      for (int i = 0; i < dataPointCount; i += step) curve.add(rmsHistory[i]);
      
      JsonArray rem = doc.createNestedArray("remaining_curve");
      for (int i = 0; i < dataPointCount; i += step) rem.add(remainingHistory[i] / 10.0f);
      
      JsonArray freq = doc.createNestedArray("freq_curve");
      for (int i = 0; i < dataPointCount; i += step) freq.add(freqHistory[i]);
      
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
    remaining = COUNTER_FULL; // Visszaállítjuk 10.0-ra idle módban
    dataPointCount = 0;       // Görbe törlése
    showH();
    request->send(200, "application/json", "{\"status\":\"ok\"}");
  });

  server.on("/api/pause", HTTP_POST, [](AsyncWebServerRequest *request){
    if (running) {
      paused = !paused;
      if (paused) {
        delay(50);
        stopBeep();
      }
      else {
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
    doc["reference_rms"] = referenceRms;
    doc["background_rms"] = backgroundRms;
    doc["min_freq"] = minFreq;
    doc["max_freq"] = maxFreq;
    doc["engine_cylinders"] = engineCylinders;
    doc["engine_strokes"] = engineStrokes;
    doc["prop_blades"] = propBlades;
    doc["rpm_mode"] = rpmDetectionMode;
    doc["duration_sec"] = MEASUREMENT_SECONDS;
    doc["exchange_rate"] = exchangeRate;
    doc["show_indicator"] = showNoiseIndicator;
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
      if (doc.containsKey("reference_rms")) referenceRms = doc["reference_rms"];
      if (doc.containsKey("background_rms")) backgroundRms = doc["background_rms"];
      if (doc.containsKey("duration_sec")) MEASUREMENT_SECONDS = doc["duration_sec"];
      if (doc.containsKey("exchange_rate")) exchangeRate = doc["exchange_rate"];
      if (doc.containsKey("show_indicator")) showNoiseIndicator = doc["show_indicator"];
      if (doc.containsKey("min_freq")) minFreq = doc["min_freq"];
      if (doc.containsKey("max_freq")) maxFreq = doc["max_freq"];
      if (doc.containsKey("engine_cylinders")) engineCylinders = doc["engine_cylinders"];
      if (doc.containsKey("engine_strokes")) engineStrokes = doc["engine_strokes"];
      if (doc.containsKey("prop_blades")) propBlades = doc["prop_blades"];
      if (doc.containsKey("rpm_mode")) rpmDetectionMode = doc["rpm_mode"];
      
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
      
      prefs.putUInt("refRms", referenceRms);
      prefs.putUInt("bgRms", backgroundRms);
      prefs.putFloat("measSec", MEASUREMENT_SECONDS);
      prefs.putFloat("exchRate", exchangeRate);
      prefs.putBool("showInd", showNoiseIndicator);
      prefs.putUInt("minFreq", minFreq);
      prefs.putUInt("maxFreq", maxFreq);
      prefs.putUChar("engCyl", engineCylinders);
      prefs.putUChar("engStr", engineStrokes);
      prefs.putUChar("propB", propBlades);
      prefs.putUChar("rpmM", rpmDetectionMode);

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
  
  // WPA2 jelszó minimum 8 karakter. Ha rövidebb vagy üres, nyílt hálózatot hozunk létre.
  const char* pass = (AP_PASS.length() >= 8) ? AP_PASS.c_str() : NULL;

  Serial.printf("AP SSID: %s, BIZTONSÁG: %s\n", AP_SSID.c_str(), (pass ? "WPA2" : "NYÍLT"));

  // Teljes WiFi reset és mód beállítása
  WiFi.softAPdisconnect(true);
  WiFi.disconnect(true);
  WiFi.mode(WIFI_OFF);
  delay(200);
  
  WiFi.mode(WIFI_AP_STA);
  WiFi.setSleep(false);
  WiFi.setTxPower(WIFI_POWER_19_5dBm);
  delay(200);

  // Fix IP cím beállítása
  IPAddress local_ip(192, 168, 4, 1);
  IPAddress gateway(192, 168, 4, 1);
  IPAddress subnet(255, 255, 255, 0);
  
  WiFi.softAPConfig(local_ip, gateway, subnet);

  // Csatorna: 1, Rejtett: 0, Max kliens: 8
  bool success = WiFi.softAP(AP_SSID.c_str(), pass, 1, 0, 8);
  
  if (success) {
    Serial.println("Access Point elindult.");
  } else {
    Serial.println("Access Point inditasa SIKERTELEN.");
  }
  
  delay(200);
  dnsServer.start(DNS_PORT, "*", local_ip);
  Serial.println("DNS szerver (Captive Portal) elindult.");
  
  IPAddress IP = WiFi.softAPIP();
  Serial.print("Access Point IP cime: ");
  Serial.println(IP);
}

// --------------------
// Bemért szegmenskiosztás (Helyreállítva a kérésed szerint)
// --------------------
#define SEG_A (1 << 3)
#define SEG_B (1 << 2)
#define SEG_C (1 << 1)
#define SEG_D (1 << 4)
#define SEG_E (1 << 5)
#define SEG_F (1 << 7)
#define SEG_G (1 << 6)
#define SEG_DP (1 << 0)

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

void sendToDisplay(uint8_t data)
{
#if DEBUG_DISPLAY
  Serial.print("Display debug: ");
  Serial.println(data, HEX);
#endif

  digitalWrite(PIN_RCLK, LOW);
  digitalWrite(PIN_SRCLK, LOW);

  for (int rep = 0; rep < 2; rep++)
  {
    digitalWrite(PIN_RCLK, LOW);
    delayMicroseconds(50);

    for (int i = 7; i >= 0; i--)
    {
      bool bitVal = (data & (1 << i)) ? HIGH : LOW;

      digitalWrite(PIN_SER, bitVal);
      delayMicroseconds(50);

      digitalWrite(PIN_SRCLK, HIGH);
      delayMicroseconds(50);
      digitalWrite(PIN_SRCLK, LOW);
      delayMicroseconds(50);
    }

    digitalWrite(PIN_RCLK, HIGH);
    delayMicroseconds(100);
    digitalWrite(PIN_RCLK, LOW);
    delayMicroseconds(50);
  }
}

void showDigit(int digit, bool dot = false)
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
    delay(200);
    showDigit(0, false);
    delay(200);
  }
  sendToDisplay(0);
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
    delay(1000);
  }

  // 2. Minden szam sorban (0-9)
  for(int i=0; i<=9; i++) {
    Serial.printf("Szam: %d\n", i);
    showDigit(i);
    delay(1000);
  }

  // 3. Specialis karakterek
  Serial.println("Karakter: H"); showH(); delay(1000);
  Serial.println("Karakter: C"); showC(); delay(1000);
  Serial.println("Karakter: P"); showP(); delay(1000);

  Serial.println("Teszt: Kijelzo KI");
  sendToDisplay(0);
  delay(500);

  Serial.println("Teszt: MINDEN BE");
  sendToDisplay(0xFF);
  delay(2000);

  showH();
}

// --------------------
// Zümmer
// --------------------
void buzzerOn()
{
  if (buzzerGlobalState == 0) {
    buzzerGlobalState = 1;
    buzzerChangeCount++;
    digitalWrite(PIN_BUZZER, HIGH);
  }
}

void buzzerOff()
{
  if (buzzerGlobalState == 1) {
    buzzerGlobalState = 0;
    buzzerChangeCount++;
    digitalWrite(PIN_BUZZER, LOW);
  }
}

void beep(unsigned long ms)
{
  buzzerOn();
  delay(ms);
  buzzerOff();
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

    if (refIdx != -1) referenceRms = payload.substring(refIdx + 16, payload.indexOf(",", refIdx)).toInt();
    if (bgIdx != -1) backgroundRms = payload.substring(bgIdx + 17, payload.indexOf(",", bgIdx)).toInt();
    if (cylIdx != -1) engineCylinders = payload.substring(cylIdx + 19, payload.indexOf(",", cylIdx)).toInt();
    if (strIdx != -1) engineStrokes = payload.substring(strIdx + 17, payload.indexOf(",", strIdx)).toInt();
    if (bldIdx != -1) propBlades = payload.substring(bldIdx + 14, payload.indexOf(",", bldIdx)).toInt();
    if (rmIdx != -1) rpmDetectionMode = payload.substring(rmIdx + 11, payload.indexOf(",", rmIdx)).toInt();
    
    if (tr0Idx != -1) { trainedMotorRms[0] = payload.substring(tr0Idx + 16, payload.indexOf(",", tr0Idx)).toFloat(); prefs.putFloat("tRms0", trainedMotorRms[0]); }
    if (tr1Idx != -1) { trainedMotorRms[1] = payload.substring(tr1Idx + 16, payload.indexOf(",", tr1Idx)).toFloat(); prefs.putFloat("tRms1", trainedMotorRms[1]); }
    if (tr2Idx != -1) { trainedMotorRms[2] = payload.substring(tr2Idx + 16, payload.indexOf(",", tr2Idx)).toFloat(); prefs.putFloat("tRms2", trainedMotorRms[2]); }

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
  json += "\"trained_rms_0\":" + String(trainedMotorRms[0]) + ",";
  json += "\"trained_rms_1\":" + String(trainedMotorRms[1]) + ",";
  json += "\"trained_rms_2\":" + String(trainedMotorRms[2]) + ",";
  json += "\"ap_ssid\":\"" + AP_SSID + "\",";
  json += "\"ap_pass\":\"" + AP_PASS + "\",";
  json += "\"admin_pass\":\"" + ADMIN_PASS + "\",";
  json += "\"fallback_ssid\":\"" + WIFI_SSID_FALLBACK + "\",";
  json += "\"fallback_pass\":\"" + WIFI_PASS_FALLBACK + "\"";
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
  
  // Próbáljunk meg újracsatlakozni, ha mérés közben elveszett volna a WiFi
  if (WiFi.status() != WL_CONNECTED) {
    Serial.println("WiFi megszakadt, ujracsatlakozas mentes elott...");
    // Itt használhatunk blokkoló hívást, mert külön taskban vagyunk
    if (!tryConnect(WIFI_SSID_FALLBACK, WIFI_PASS_FALLBACK)) {
      tryConnect(current_wifi_ssid, current_wifi_pass);
    }
  }

  // Ha még mindig nincs WiFi kapcsolat (STA), felhős mentés kihagyva.
  if (WiFi.status() != WL_CONNECTED) {
    Serial.println("Nincs WiFi kapcsolat (STA), felhős mentés kihagyva.");
    cloudUploadStatus = "no_wifi";
    return;
  }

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

  Serial.println("Mentés helyi fájlrendszerbe...");
  saveMeasurementToLocal(json);

  if (WiFi.status() == WL_CONNECTED) {
    Serial.println("Feltöltés Supabase-be...");
    HTTPClient http;
    WiFiClientSecure client;
    client.setInsecure();
    http.begin(client, SUPABASE_URL);
    http.setTimeout(5000); // 5 másodperc időkorlát, ne várjon örökké
    http.addHeader("Content-Type", "application/json");
    http.addHeader("apikey", SUPABASE_KEY);
    http.addHeader("Prefer", "return=minimal");
    int httpCode = http.POST(json);
    if (httpCode >= 200 && httpCode <= 299) {
      Serial.printf("Supabase válasz: %d\n", httpCode);
      cloudUploadStatus = "success";
    } else {
      Serial.printf("HTTP Hiba (%d): %s\n", httpCode, http.errorToString(httpCode).c_str());
      cloudUploadStatus = "error";
    }
    http.end();
  } else {
    Serial.println("Nincs WiFi, felhős mentés kihagyva.");
    cloudUploadStatus = "no_wifi";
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
    portMAX_DELAY
  );

  // Ha közben változott a buzzer állapota, vagy épp szólt, akkor szennyezett a minta
  if (countStart != buzzerChangeCount || stateStart != 0 || buzzerGlobalState != 0) {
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
  for (int i = minBin; i < maxBin; i++) {
    // A computeFFT-ben már magnitúdót számoltunk a spectrum_data-ba, 
    // de az uint8_t és skálázott. Használjuk a nyers fft_re/fft_im-et a precizitáshoz.
    float mag = sqrt(fft_re[i] * fft_re[i] + fft_im[i] * fft_im[i]);
    filteredSumSquares += (double)mag * (double)mag;
  }
  // Az FFT energia arányos az időbeli energiával (Parseval)
  // A konkrét konstans (1.5e-6) a korábbi mérések és a 1024-es FFT skálázása alapján lett belőve.
  motorRms = (float)sqrt(filteredSumSquares / (FFT_SIZE / 2)) * 0.5f;

  // Ha tanítási módban vagyunk, gyűjtjük a spektrumot és az RMS-t
  if (trainingActive && !micDataTainted) {
    trainingCount++;
    trainingMotorRmsSum += motorRms;
    for (int i = 0; i < FFT_SIZE / 2; i++) {
      float mag = sqrt(fft_re[i] * fft_re[i] + fft_im[i] * fft_im[i]);
      trainingSpectrumSum[i] += mag;
    }
  }

  // RPM kiszámítása
  if (rpmDetectionMode > 0) {
      float maxMag = 0;
      int maxIdx = -1;
      // RPM keresési tartomány korlátozása (pl. max 800 Hz) a felharmonikusok elkerülése érdekében
      int rpmMaxBin = (int)(800.0f / binWidth);
      if (rpmMaxBin > maxBin) rpmMaxBin = maxBin;
      if (rpmMaxBin < minBin + 2) rpmMaxBin = minBin + 2;

      for (int i = minBin; i < rpmMaxBin; i++) {
          float mag = fft_re[i] * fft_re[i] + fft_im[i] * fft_im[i];
          if (mag > maxMag) {
              maxMag = mag;
              maxIdx = i;
          }
      }
      
      if (maxIdx > 0 && maxMag > 500000.0f) { // Csak ha van értékelhető jel
          // Parabolikus interpoláció a pontosabb csúcsértékért
          float peakIdx = (float)maxIdx;
          if (maxIdx > minBin && maxIdx < maxBin - 1) {
              float a = sqrt(fft_re[maxIdx - 1] * fft_re[maxIdx - 1] + fft_im[maxIdx - 1] * fft_im[maxIdx - 1]);
              float b = sqrt(maxMag);
              float c = sqrt(fft_re[maxIdx + 1] * fft_re[maxIdx + 1] + fft_im[maxIdx + 1] * fft_im[maxIdx + 1]);
              float denom = a - 2.0f * b + c;
              if (abs(denom) > 0.001f) {
                  peakIdx = (float)maxIdx + 0.5f * (a - c) / denom;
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
          currentRpm = rawRpm;
          if (smoothedRpm < 100.0f) smoothedRpm = currentRpm;
          else smoothedRpm = 0.8f * smoothedRpm + 0.2f * currentRpm;
          
          if (smoothedRpm > maxObservedRpm) maxObservedRpm = smoothedRpm;
      } else {
          currentPeakFreq = 0;
          currentRpm = 0;
          smoothedRpm = 0.8f * smoothedRpm;
      }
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

  return (uint32_t)sqrt(sumSquares / sampleCount);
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
  waitingForAck = false;
  cloudUploadStatus = "idle";
  
  // Azonnal futóra állítjuk, hogy a webes felület rögtön lássa az indulást
  running = true;
  startTriggered = true; // A loop fogja lejátszani az animációt nem-blokkoló módon a web felé
  
  Serial.println("MERES INDITVA (Web/Gomb)");
}

void stopMeasurement()
{
  running = false;
  paused = false;
  waitingForAck = true;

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
  
  // Ha a mintavétel alatt sípolás történt (pl. most állítottuk le/szüneteltettük),
  // akkor eldobjuk ezt az ablakot, hogy ne kerüljön a grafikonba.
  if (micDataTainted) return;

  if (paused) {
    // Szünet alatt csak a simított RMS-t frissítjük a webes nézethez, 
    // de nem vonunk le pontot és nem mentünk a történetbe.
    if (smoothedRms == 0) smoothedRms = rms;
    else smoothedRms = 0.8f * smoothedRms + 0.2f * rms;

    // Villogó kijelző szünet alatt
    static unsigned long lastBlink = 0;
    static bool blinkOn = true;
    if (millis() - lastBlink > 500) {
      lastBlink = millis();
      blinkOn = !blinkOn;
    }
    if (blinkOn) showRemainingValue();
    else sendToDisplay(0);
    return;
  }

  totalWindows++;
  if (rms > referenceRms)
  {
    aboveRefWindows++;
  }

  if (smoothedRms < 1.0f)
  {
    smoothedRms = (float)rms;
    smoothedMotorRms = motorRms;
  }
  else
  {
    // Erősebb simítás a mérés elején vagy általában (0.8/0.2 helyett 0.9/0.1 ?)
    // Maradjunk a 0.8 / 0.2-nél, de az első ablakot kezeljük óvatosabban.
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

    dataPointCount++;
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
}

// --------------------
// Gomb esemény
// --------------------
void handleButton()
{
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
        if (waitingForAck)
        {
          waitingForAck = false;
          readyBeep(); // Itt szólal meg a hosszú-rövid síp
          showH();
        }
        else if (showingStats)
        {
          showingStats = false;
          readyBeep(); // Itt is, amikor kilépünk a statisztikából
          showH();
        }
        else if (running)
        {
          paused = !paused;
          if (paused) {
            delay(50);
            stopBeep();
          }
          else {
            startBeep();
            resumeGraceWindows = 10; // 1 mp védelem resume után
          }
        }
        else
        {
          startMeasurement();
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

  Serial.printf("[DIAG %s] t=%lums heap=%u psram=%u/%u wifi=%d",
                tag, millis(), (unsigned)ESP.getFreeHeap(), (unsigned)free_psram, (unsigned)psram_size, (int)WiFi.status());
  if (mv >= 0) Serial.printf(" Vsense=%dmV", mv);
  Serial.println();
}

// --------------------
// Setup / loop
// --------------------
void setup()
{
  Serial.begin(115200);
  // Az S3-nak kell egy kis idő, amíg feléled az USB
  delay(1000); 
  Serial.println();
  Serial.println("================================");
  Serial.println("   IMACnoise S3 INITIALIZING   ");
  Serial.println("================================");

  // 1. Kijelző azonnali indítása (ÉLETJEL)
  pinMode(PIN_SER, OUTPUT);
  pinMode(PIN_SRCLK, OUTPUT);
  pinMode(PIN_RCLK, OUTPUT);
  sendToDisplay(0x00);
  delay(100);
  showH();
  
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

  Serial.println("Fajlrendszer inicializalasa...");
  initFS();

  prefs.begin("soundmeter", false);
  referenceRms = prefs.getUInt("refRms", 30000);
  backgroundRms = prefs.getUInt("bgRms", 500);
  MEASUREMENT_SECONDS = prefs.getFloat("measSec", 300.0f);
  showNoiseIndicator = prefs.getBool("showInd", true);
  exchangeRate = prefs.getFloat("exchRate", 6.0f);
  minFreq = prefs.getUInt("minFreq", 100);
  maxFreq = prefs.getUInt("maxFreq", 5000);
  engineCylinders = prefs.getUChar("engCyl", 1);
  engineStrokes = prefs.getUChar("engStr", 2);
  propBlades = prefs.getUChar("propB", 2);
  rpmDetectionMode = prefs.getUChar("rpmM", 1);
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

  // mDNS indítása (http://imacnoise.local)
  // A hostname nem tartalmazhat pontot.
  WiFi.setHostname("imacnoise");
  if (MDNS.begin("imacnoise")) {
    Serial.println("mDNS responder elindult (imacnoise.local)");
    MDNS.addService("http", "tcp", 80);
  }

  setupWebserver();

  // 4. WiFi kliens csatlakozás (Hogy induláskor is próbálkozzon a felhő elérésével)
  Serial.println("Csatlakozas a mentett WiFi-hez...");
  connectWiFi();

  // 5. Hardver többi része
  pinMode(PIN_BUZZER, OUTPUT);
  pinMode(PIN_BUTTON, INPUT_PULLUP);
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

  updateMeasurement();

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
  if (waitingForAck && !uploadTriggered) {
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

  // Ha a mérés vége után 10.0-n áll a számláló, a körbefutó nulla csak akkor animál,
  // ha itt is rendszeresen frissítjük. Más értéknél ugyanazt a számot írja újra.
  if (waitingForAck) {
    showRemainingValue();
  } else if (!running && !showingStats) {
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

  // Soros port figyelése parancsokhoz
  if (Serial.available() > 0)
  {
    String cmd = Serial.readStringUntil('\n');
    cmd.trim();
    if (cmd == "DUMP")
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
    else if (cmd.startsWith("BIT:"))
    {
      int bit = cmd.substring(4).toInt();
      if (bit >= 0 && bit <= 7)
      {
        Serial.printf("Diagnosztika: Bit %d bekapcsolva\n", bit);
        sendToDisplay(1 << bit);
      }
      else
      {
        Serial.println("Hiba: Bit 0-7 kozott legyen!");
      }
    }
    else if (cmd == "OFF")
    {
      sendToDisplay(0);
      Serial.println("Diagnosztika: Kijelzo kikapcsolva");
    }
    else if (cmd == "ALL")
    {
      sendToDisplay(0xFF);
      Serial.println("Diagnosztika: Minden szegmens BE (0xFF)");
    }
    else if (cmd.startsWith("VAL:"))
    {
      // Tetszoleges bitminta kikuldese (0-255), pl. "VAL:90".
      uint8_t b = (uint8_t)(cmd.substring(4).toInt() & 0xFF);
      sendToDisplay(b);
      Serial.printf("Diagnosztika: Ertek kikuldve 0x%02X\n", b);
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
      }
    }
    delay(2);
  }
}