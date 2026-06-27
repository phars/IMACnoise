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

// --------------------
// WiFi / Supabase
// --------------------
const char* AP_SSID = "IMACnoise-S3";
const char* AP_PASS = "zajmero123";

const char* WIFI_SSID_FALLBACK = "iPhone(4)";
const char* WIFI_PASS_FALLBACK = "harsfalvi123";      // A TE TELEFONOD JELSZAVA

String current_wifi_ssid = "wifi2.4";
String current_wifi_pass = "lzx876HP4321";

// Supabase Project URL + REST endpoint
const char* SUPABASE_URL = "https://hsyhxmvfgtqvbicjjhui.supabase.co/rest/v1/measurements";



// Supabase anon / publishable key
const char* SUPABASE_KEY = "sb_publishable_RObLDvf3YoJdpcCZFRPaRw_QxKUcYKS";

const char* DEVICE_ID = "hangmero_001";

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
uint16_t* rmsHistory = nullptr;
uint8_t* remainingHistory = nullptr;
int dataPointCount = 0;
int32_t samples[SAMPLES_PER_WINDOW];

Preferences prefs;
float smoothedRms = 0;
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

// Zümmer állapotának biztonságos kezelése
volatile int buzzerGlobalState = 0; // 0: OFF, 1: ON
volatile uint32_t buzzerChangeCount = 0;
bool micDataTainted = false;

// Mérési paraméterek (Globális változók)
float MEASUREMENT_SECONDS = 300.0f;   // Változtatható
float CALIBRATE_SECONDS = 10.0f;      // Változtatható
float SILENT_SECONDS = 30.0f;         // Változtatható
bool showNoiseIndicator = true;       // Változtatható
float exchangeRate = 6.0f;            // Változtatható (dB per doubling)
uint32_t referenceRms = 30000;   // Referencia zajszint
uint32_t backgroundRms = 500;    // Alapzaj (csend)

// --------------------
// Hardver pinek
// --------------------
// FONTOS: a regi 35/36/37 az ESP32-S3-on az OKTALIS PSRAM vonalai (SPIIO6/7, DQS).
// PSRAM-os modulnal ezek nem hasznalhatok megbizhatoan GPIO-kent -> innen jott a
// kijelzo "egyszer mukodik, egyszer nem" hibaja. Athelyezve biztonsagos labakra.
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
const char INDEX_HTML[] PROGMEM = R"rawliteral(
<!DOCTYPE html>
<html lang="hu">
<head>
    <meta charset="UTF-8">
    <meta name="viewport" content="width=device-width, initial-scale=1.0">
    <title>IMACnoise - Mobil Panel</title>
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
        .btn { background: #00e676; color: black; border: none; padding: 12px; border-radius: 5px; cursor: pointer; width: 100%; font-size: 1em; font-weight: bold; margin-top: 10px; }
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
        <h1>IMACnoise S3</h1>
        
        <div class="tabs">
            <div class="tab active" onclick="showTab('live')">Mérés</div>
            <div class="tab" onclick="showTab('calibrate')">Kalibráció</div>
            <div class="tab" onclick="showTab('config')">Beállítások</div>
        </div>

        <div id="live" class="content active">
            <div class="score-display">
                <div class="score-label">AKTUÁLIS PONTSZÁM</div>
                <div id="rem-val-big" class="score-big">-</div>
                <div id="status-val-small" style="font-size: 0.9em; margin-top: 10px; color: #00e676;">IDLE</div>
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
            <div class="card">
                <label>Hány pontot érjen ez a zajszint?</label>
                <input type="number" id="target-score" step="0.1" value="8.0" min="0" max="9.9" style="margin-bottom:10px;">
                <button class="btn" onclick="calibratePoint()">Beállítás erre a pontra</button>
                <div class="info" style="margin-top:10px;">
                    A gomb megnyomásakor az eszköz újraszámolja a Referencia szintet.
                </div>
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
                    <div class="form-group">
                        <label>WiFi Hálózat (SSID)</label>
                        <input type="text" name="wifi_ssid" id="f-ssid">
                    </div>
                    <div class="form-group">
                        <label>WiFi Jelszó</label>
                        <input type="password" name="wifi_pass" id="f-pass">
                    </div>
                    <button type="button" class="btn btn-save" onclick="saveConfig()">Beállítások mentése</button>
                </form>

                <div class="card" style="margin-top: 30px; border: 1px solid #333; font-size: 0.85em;">
                    <h3 style="color: #00e676; margin-top: 0; font-size: 1.1em;">Rendszerinformáció</h3>
                    <div style="display: flex; flex-direction: column; gap: 5px; color: #bbb;">
                        <div>Szabad RAM: <span id="sys-heap" style="color: #eee;">-</span> KB</div>
                        <div>Összes PSRAM: <span id="sys-psram-total" style="color: #eee;">-</span> KB</div>
                        <div>Szabad PSRAM: <span id="sys-psram-free" style="color: #eee;">-</span> KB</div>
                        <div>Flash (LittleFS): <span id="sys-fs-used" style="color: #eee;">-</span> / <span id="sys-fs-total" style="color: #eee;">-</span> KB</div>
                    </div>
                    <div class="info" style="margin-top: 10px;">
                        Az ESP32-S3 8MB memóriája itt követhető nyomon. Ha a PSRAM 0, ellenőrizd az Arduino IDE 'PSRAM: Enabled' beállítását!
                    </div>
                </div>
            </div>
        </div>
    </div>

    <script>
        function showTab(id) {
            document.querySelectorAll('.content').forEach(c => c.classList.remove('active'));
            document.querySelectorAll('.tab').forEach(t => t.classList.remove('active'));
            document.getElementById(id).classList.add('active');
            event.target.classList.add('active');
            if(id === 'config') fetchConfig();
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
            
            const maxRMS = Math.max(...data, configData.reference_rms * 1.1, 1000);
            const stepX = graphWidth / (data.length - 1);
            
            const getY = (v) => padding.top + graphHeight - (v * (graphHeight / maxRMS));
            const getX = (i) => padding.left + i * stepX;

            // Rács és tengelyek
            ctx.strokeStyle = '#333';
            ctx.lineWidth = 1;
            ctx.beginPath();
            ctx.moveTo(padding.left, padding.top);
            ctx.lineTo(padding.left, padding.top + graphHeight);
            ctx.lineTo(padding.left + graphWidth, padding.top + graphHeight);
            ctx.stroke();

            // Y tengely felirat (RMS)
            ctx.fillStyle = '#888';
            ctx.font = '10px sans-serif';
            ctx.textAlign = 'right';
            ctx.fillText(Math.round(maxRMS), padding.left - 5, padding.top + 5);
            ctx.fillText('0', padding.left - 5, padding.top + graphHeight);

            // X tengely felirat (Idő)
            ctx.textAlign = 'center';
            const totalSec = (data.length * 100 * (step || 1)) / 1000; 
            ctx.fillText('0s', padding.left, padding.top + graphHeight + 15);
            ctx.fillText(totalSec.toFixed(0) + 's', padding.left + graphWidth, padding.top + graphHeight + 15);

            // Limitek
            ctx.lineWidth = 1;
            const refY = getY(configData.reference_rms);
            ctx.strokeStyle = '#f44336';
            ctx.setLineDash([5, 5]);
            ctx.beginPath(); ctx.moveTo(padding.left, refY); ctx.lineTo(padding.left + graphWidth, refY); ctx.stroke();
            
            const bgY = getY(configData.background_rms);
            ctx.strokeStyle = '#4caf50';
            ctx.beginPath(); ctx.moveTo(padding.left, bgY); ctx.lineTo(padding.left + graphWidth, bgY); ctx.stroke();
            ctx.setLineDash([]);

            // Zajszint (RMS)
            ctx.strokeStyle = '#4169e1';
            ctx.lineWidth = 2;
            ctx.beginPath();
            data.forEach((v, i) => {
                const x = getX(i);
                const y = getY(v);
                if (i === 0) ctx.moveTo(x, y); else ctx.lineTo(x, y);
            });
            ctx.stroke();

            // Visszaszámláló (10-0)
            if (remData && remData.length > 0) {
                ctx.strokeStyle = '#ff9800';
                ctx.setLineDash([3, 3]);
                ctx.beginPath();
                remData.forEach((v, i) => {
                    const x = getX(i);
                    const y = padding.top + graphHeight - (v * (graphHeight / 10));
                    if (i === 0) ctx.moveTo(x, y); else ctx.lineTo(x, y);
                });
                ctx.stroke();
                ctx.setLineDash([]);
            }
        }

        async function fetchData() {
            try {
                const response = await fetch('/api/data');
                const data = await response.json();
                
                // Mérés fül frissítése
                const score = data.final_remaining !== undefined ? data.final_remaining.toFixed(1) : (data.status === "idle" ? "10.0" : "-");
                if(document.getElementById('rem-val-big')) {
                    document.getElementById('rem-val-big').innerText = score;
                    // Szín változtatása a pontszám alapján
                    const val = parseFloat(score);
                    if (val > 7) document.getElementById('rem-val-big').style.color = "#00e676";
                    else if (val > 4) document.getElementById('rem-val-big').style.color = "#ff9800";
                    else document.getElementById('rem-val-big').style.color = "#f44336";
                }
                
                // Kalibráció fül frissítése
                if(document.getElementById('cal-rms')) document.getElementById('cal-rms').innerText = data.avg_rms || 0;
                if(document.getElementById('cal-score')) document.getElementById('cal-score').innerText = data.estimated_score !== undefined ? data.estimated_score.toFixed(1) : "-";

                // Állapotjelzés
                const status = data.status;
                const isRunning = status === "running";
                const isPaused = status === "paused";
                const isFinished = status === "finished";

                if(document.getElementById('status-val-small')) {
                    if (isPaused) {
                        document.getElementById('status-val-small').innerText = "SZÜNETELTETVE";
                        document.getElementById('status-val-small').style.color = "#ff9800";
                        document.getElementById('rem-val-big').style.opacity = (Math.floor(Date.now() / 500) % 2) ? 1 : 0.3;
                    } else if (isRunning) {
                        document.getElementById('status-val-small').innerText = "MÉRÉS FOLYAMATBAN...";
                        document.getElementById('status-val-small').style.color = "#ff9800";
                        document.getElementById('rem-val-big').style.opacity = 1;
                    } else if (isFinished) {
                        document.getElementById('status-val-small').innerText = "MÉRÉS KÉSZ / EREDMÉNY";
                        document.getElementById('status-val-small').style.color = "#00e676";
                        document.getElementById('rem-val-big').style.opacity = 1;
                    } else {
                        document.getElementById('status-val-small').innerText = "IDLE / KÉSZ";
                        document.getElementById('status-val-small').style.color = "#00e676";
                        document.getElementById('rem-val-big').style.opacity = 1;
                    }
                }

                // Gombok megjelenítése
                if (isRunning || isPaused) {
                    document.getElementById('controls-idle').style.display = 'none';
                    document.getElementById('controls-running').style.display = 'block';
                    document.getElementById('controls-finished').style.display = 'none';
                    document.getElementById('pause-btn').innerText = isPaused ? "FOLYTATÁS" : "SZÜNET";
                    // Visszaállítjuk a gombokat, ha esetleg disabled maradtak egy korábbi kérésből
                    document.getElementById('stop-btn').disabled = false;
                    document.getElementById('stop-btn').innerText = "STOP";
                    document.getElementById('pause-btn').disabled = false;
                } else if (isFinished) {
                    document.getElementById('controls-idle').style.display = 'none';
                    document.getElementById('controls-running').style.display = 'none';
                    document.getElementById('controls-finished').style.display = 'block';
                    document.querySelector('#controls-finished .btn').disabled = false;
                } else {
                    document.getElementById('controls-idle').style.display = 'block';
                    document.getElementById('controls-running').style.display = 'none';
                    document.getElementById('controls-finished').style.display = 'none';
                    const idleBtn = document.querySelector('#controls-idle .btn');
                    if(idleBtn) {
                        idleBtn.innerText = "MÉRÉS INDÍTÁSA";
                        idleBtn.disabled = false;
                    }
                }

                if (data.curve) {
                    drawChart('rmsChart', data.curve, data.remaining_curve, data.step);
                } else {
                    drawChart('rmsChart', [], [], 1);
                }

                // Rendszerinfó frissítése
                if (data.heap) {
                    if (document.getElementById('sys-heap')) {
                        document.getElementById('sys-heap').innerText = Math.round(data.heap / 1024);
                        document.getElementById('sys-psram-total').innerText = Math.round(data.psram_total / 1024);
                        document.getElementById('sys-psram-free').innerText = Math.round(data.psram_free / 1024);
                        document.getElementById('sys-fs-used').innerText = Math.round(data.fs_used / 1024);
                        document.getElementById('sys-fs-total').innerText = Math.round(data.fs_total / 1024);
                    }
                }
            } catch (e) { console.error(e); }
        }

        async function startMeasurement() {
            try {
                const btn = document.querySelector('#controls-idle .btn');
                if(btn) btn.disabled = true;
                // Azonnal jelezzük a UI-nak a gombnyomást
                await fetch('/api/start', { method: 'POST' });
                // Mivel az ESP32 azonnal válaszol, de a loop-ban még animál,
                // várjunk egy picit a frissítéssel.
                setTimeout(fetchData, 200);
            } catch (e) { console.error(e); }
        }

        async function stopMeasurement() {
            const btn = document.getElementById('stop-btn');
            if (!btn) return;
            const originalText = btn.innerText;
            btn.innerText = "LEÁLLÍTÁS...";
            btn.disabled = true;
            try {
                await fetch('/api/stop', { method: 'POST' });
                // Várunk egy picit, hogy a gép átálljon Finished-re
                setTimeout(fetchData, 500);
            } catch (e) { 
                console.error(e);
                btn.innerText = originalText;
                btn.disabled = false;
            }
        }

        async function ackMeasurement() {
            try {
                const btn = document.querySelector('#controls-finished .btn');
                if(btn) btn.disabled = true;
                // Azonnal töröljük a diagramot a UI-on
                drawChart('rmsChart', [], [], 1);
                await fetch('/api/ack', { method: 'POST' });
                setTimeout(fetchData, 500);
            } catch (e) { console.error(e); }
        }

        async function pauseMeasurement() {
            try {
                await fetch('/api/pause', { method: 'POST' });
                fetchData();
            } catch (e) { console.error(e); }
        }

        async function calibratePoint() {
            const target = parseFloat(document.getElementById('target-score').value);
            if (isNaN(target)) return;
            try {
                const response = await fetch('/api/calibrate_point', {
                    method: 'POST',
                    headers: { 'Content-Type': 'application/json' },
                    body: JSON.stringify({ target_score: target })
                });
                if (response.ok) {
                    const res = await response.json();
                    alert('Sikeres kalibráció! Új referencia RMS: ' + res.new_reference_rms);
                } else {
                    alert('Hiba a kalibráció során!');
                }
            } catch (e) { alert('Hiba: ' + e); }
        }

        async function fetchConfig() {
            try {
                const response = await fetch('/api/config');
                const c = await response.json();
                configData.reference_rms = c.reference_rms;
                configData.background_rms = c.background_rms;
                if (document.getElementById('f-ref')) {
                    document.getElementById('f-ref').value = c.reference_rms;
                    document.getElementById('f-bg').value = c.background_rms;
                    document.getElementById('f-dur').value = c.duration_sec;
                    document.getElementById('f-exch').value = c.exchange_rate;
                    document.getElementById('f-ind').checked = c.show_indicator;
                    document.getElementById('f-ssid').value = c.wifi_ssid || "";
                }
            } catch (e) { console.error(e); }
        }

        async function saveConfig() {
            const form = document.getElementById('configForm');
            const data = {
                reference_rms: parseInt(document.getElementById('f-ref').value),
                background_rms: parseInt(document.getElementById('f-bg').value),
                duration_sec: parseFloat(document.getElementById('f-dur').value),
                exchange_rate: parseFloat(document.getElementById('f-exch').value),
                show_indicator: document.getElementById('f-ind').checked,
                wifi_ssid: document.getElementById('f-ssid').value,
                wifi_pass: document.getElementById('f-pass').value
            };

            try {
                const response = await fetch('/api/config', {
                    method: 'POST',
                    headers: { 'Content-Type': 'application/json' },
                    body: JSON.stringify(data)
                });
                if (response.ok) {
                    alert('Beállítások elmentve! Az eszköz újraindulhat vagy frissíti a paramétereket.');
                } else {
                    alert('Hiba a mentés során!');
                }
            } catch (e) { alert('Hiba: ' + e); }
        }

        window.onload = () => {
            fetchConfig(); // Kezdeti limitek betöltése
            fetchData();
            setInterval(fetchData, 1000);
        };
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
  server.on("/", HTTP_GET, [](AsyncWebServerRequest *request){
    AsyncWebServerResponse *response = request->beginResponse_P(200, "text/html", INDEX_HTML);
    request->send(response);
  });

  // Captive Portal redirect
  server.onNotFound([](AsyncWebServerRequest *request){
    request->redirect("http://192.168.4.1/");
  });

  server.on("/api/data", HTTP_GET, [](AsyncWebServerRequest *request){
    // Növelt puffer a 6000 ponthoz (6000 * ~12 bájt + overhead)
    DynamicJsonDocument doc(128 * 1024); 
    doc["avg_rms"] = (uint32_t)smoothedRms;
    doc["max_rms"] = (uint32_t)smoothedRms; 
    doc["final_remaining"] = remaining;
    
    // Rendszerinfó
    doc["heap"] = ESP.getFreeHeap();
    doc["psram_total"] = ESP.getPsramSize();
    doc["psram_free"] = ESP.getFreePsram();
    doc["fs_total"] = LittleFS.totalBytes();
    doc["fs_used"] = LittleFS.usedBytes();

    if (running && paused) {
      doc["status"] = "paused";
    } else if (running) {
      doc["status"] = "running";
    } else if (waitingForAck) {
      doc["status"] = "finished";
    } else {
      doc["status"] = "idle";
      doc["final_remaining"] = 10.0f; // Kényszerítsük a 10.0-t idle-ben a webnek is
    }
    
    // Becsült pontszám számítása
    float ratio = 0;
    float effRms = (float)smoothedRms - (float)backgroundRms;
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

    // Csak akkor küldjük a görbét, ha szükség van rá (pl. fut a mérés vagy finished)
    if (dataPointCount > 0) {
      JsonArray curve = doc.createNestedArray("curve");
      
      // Ritkítás (Downsampling) a webnek, hogy ne legyen túl nagy a JSON
      // Cél: kb 300-600 pont max.
      int step = 1;
      if (dataPointCount > 600) step = dataPointCount / 300;
      if (step < 1) step = 1;

      for (int i = 0; i < dataPointCount; i += step) {
        curve.add(rmsHistory[i]);
      }
      JsonArray rem = doc.createNestedArray("remaining_curve");
      for (int i = 0; i < dataPointCount; i += step) {
        rem.add(remainingHistory[i] / 10.0f);
      }
      doc["step"] = step; // Jelezzük a webnek a ritkítást (opcionális)
    }

    String output;
    serializeJson(doc, output);
    request->send(200, "application/json", output);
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
        // Adjunk egy kis időt (50ms), hogy a mérés utolsó ablaka lefusson sípolás nélkül
        delay(50);
        stopBeep();
      }
      else {
        startBeep();
        resumeGraceWindows = 10; // 1 mp védelem resume után
      }
      request->send(200, "application/json", "{\"status\":\"ok\", \"paused\":" + String(paused ? "true" : "false") + "}");
    } else {
      request->send(400, "application/json", "{\"status\":\"error\", \"message\":\"Not running\"}");
    }
  });

  server.on("/api/calibrate_point", HTTP_POST, [](AsyncWebServerRequest *request) {}, NULL, [](AsyncWebServerRequest *request, uint8_t *data, size_t len, size_t index, size_t total) {
    StaticJsonDocument<256> doc;
    DeserializationError error = deserializeJson(doc, data, len);
    if (!error) {
      float targetScore = doc["target_score"] | 8.0f;
      if (targetScore > 9.9f) targetScore = 9.9f;
      if (targetScore < 0.0f) targetScore = 0.0f;
      
      float ratio_target = (10.0f - targetScore) / 10.0f;
      if (ratio_target < 0.001f) ratio_target = 0.001f; // log(0) ellen
      
      float db_diff = exchangeRate * (log(ratio_target) / log(2.0f));
      float effRms = (float)smoothedRms - (float)backgroundRms;
      if (effRms < 1.0f) effRms = 1.0f;
      
      // effRms / effRef = pow(10, db_diff / 20.0f)
      float effRef = effRms / pow(10.0f, db_diff / 20.0f);
      referenceRms = (uint32_t)(backgroundRms + effRef);
      if (referenceRms < 10) referenceRms = 10;
      
      prefs.putUInt("refRms", referenceRms);
      Serial.printf("Kalibracio: TargetScore %.1f -> Uj RefRMS %u\n", targetScore, referenceRms);
      request->send(200, "application/json", "{\"status\":\"ok\", \"new_reference_rms\":" + String(referenceRms) + "}");
    } else {
      request->send(400, "application/json", "{\"status\":\"error\"}");
    }
  });

  server.on("/api/config", HTTP_GET, [](AsyncWebServerRequest *request){
    StaticJsonDocument<512> doc;
    doc["reference_rms"] = referenceRms;
    doc["background_rms"] = backgroundRms;
    doc["duration_sec"] = MEASUREMENT_SECONDS;
    doc["exchange_rate"] = exchangeRate;
    doc["show_indicator"] = showNoiseIndicator;
    doc["wifi_ssid"] = current_wifi_ssid;
    String output;
    serializeJson(doc, output);
    request->send(200, "application/json", output);
  });

  server.on("/api/config", HTTP_POST, [](AsyncWebServerRequest *request) {}, NULL, [](AsyncWebServerRequest *request, uint8_t *data, size_t len, size_t index, size_t total) {
    StaticJsonDocument<512> doc;
    DeserializationError error = deserializeJson(doc, data, len);
    if (!error) {
      if (doc.containsKey("reference_rms")) referenceRms = doc["reference_rms"];
      if (doc.containsKey("background_rms")) backgroundRms = doc["background_rms"];
      if (doc.containsKey("duration_sec")) MEASUREMENT_SECONDS = doc["duration_sec"];
      if (doc.containsKey("exchange_rate")) exchangeRate = doc["exchange_rate"];
      if (doc.containsKey("show_indicator")) showNoiseIndicator = doc["show_indicator"];
      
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
      prefs.putUInt("refRms", referenceRms);
      prefs.putUInt("bgRms", backgroundRms);
      prefs.putFloat("measSec", MEASUREMENT_SECONDS);
      prefs.putFloat("exchRate", exchangeRate);
      prefs.putBool("showInd", showNoiseIndicator);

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
  WiFi.mode(WIFI_AP_STA);
  WiFi.setSleep(false); // Fontos a stabil kapcsolatért
  delay(200);

  // Fix IP cím beállítása
  IPAddress local_ip(192, 168, 4, 1);
  IPAddress gateway(192, 168, 4, 1);
  IPAddress subnet(255, 255, 255, 0);
  
  if (!WiFi.softAPConfig(local_ip, gateway, subnet)) {
    Serial.println("SoftAP Config SIKERTELEN.");
  }

  // A max_connection alapértelmezés szerint 4, de az ESP32-nél felemelhető (max 10-ig)
  // Itt 8-at állítunk be, hogy többen is rá tudjanak csatlakozni.
  // Csatorna: 1, Rejtett: 0, Max kliens: 8
  bool success = WiFi.softAP(AP_SSID, AP_PASS, 1, 0, 8);
  
  if (success) {
    Serial.println("Access Point elindult (max 8 kliens).");
  } else {
    Serial.println("Access Point inditasa SIKERTELEN. Proba jelszo nelkul...");
    success = WiFi.softAP(AP_SSID);
  }
  
  dnsServer.start(DNS_PORT, "*", local_ip);
  Serial.println("DNS szerver (Captive Portal) elindult.");
  
  delay(500);
  IPAddress IP = WiFi.softAPIP();
  Serial.print("Access Point IP cime: ");
  Serial.println(IP);
  
  if (IP[0] == 0) {
     Serial.println("HIBA: Az AP nem kapott IP cimet!");
  }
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

void calibrationBeep()
{
  beep(100);
  delay(100);
  beep(100);
  delay(100);
  beep(300);
}

// --------------------
// WiFi és Supabase feltöltés
// --------------------
bool tryConnect(String ssid, String pass, int timeout_s = 5)
{
  if (ssid == "" || ssid == "NULL") return false;

  Serial.printf("\nWiFi csatlakozas proba: %s ", ssid.c_str());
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
  if (WiFi.status() == WL_CONNECTED) return;

  // Fontos: Maradjunk AP+STA módban, hogy a weboldal ne szűnjön meg!
  WiFi.mode(WIFI_AP_STA);

  // 1. Próbáljuk a mentett hálózatot
  if (tryConnect(current_wifi_ssid, current_wifi_pass)) return;

  // 2. Ha nem sikerült, próbáljuk a telefon fallback-et
  if (tryConnect(WIFI_SSID_FALLBACK, WIFI_PASS_FALLBACK)) return;

  Serial.println("Minden WiFi kapcsolat sikertelen!");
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
    int calIdx = payload.indexOf("\"calibrate_seconds\":");
    int silIdx = payload.indexOf("\"silent_seconds\":");
    int ssidIdx = payload.indexOf("\"wifi_ssid\":");
    int passIdx = payload.indexOf("\"wifi_pass\":");

    if (refIdx != -1) referenceRms = payload.substring(refIdx + 16, payload.indexOf(",", refIdx)).toInt();
    if (bgIdx != -1) backgroundRms = payload.substring(bgIdx + 17, payload.indexOf(",", bgIdx)).toInt();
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
    if (calIdx != -1) {
      float newCal = payload.substring(calIdx + 20, payload.indexOf(",", calIdx)).toFloat();
      if (newCal > 0) CALIBRATE_SECONDS = newCal;
    }
    if (silIdx != -1) {
      float newSil = payload.substring(silIdx + 17, payload.indexOf(",", silIdx)).toFloat();
      if (newSil > 0) SILENT_SECONDS = newSil;
    }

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
    prefs.putFloat("calSec", CALIBRATE_SECONDS);
    prefs.putFloat("silSec", SILENT_SECONDS);
    prefs.putBool("showInd", showNoiseIndicator);
    prefs.putFloat("exchRate", exchangeRate);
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
  json += "\"background_rms\":" + String((unsigned long)backgroundRms);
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
  
  // Csak akkor állunk neki, ha van értelme (van WiFi kapcsolat)
  // Ha csak AP módban vagyunk, a Supabase úgysem érhető el.
  if (WiFi.status() != WL_CONNECTED) {
    Serial.println("Nincs WiFi kapcsolat (STA), felhős mentés kihagyva.");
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

  bool isFallback = (WiFi.SSID() == String(WIFI_SSID_FALLBACK));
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
    if (httpCode > 0) Serial.printf("Supabase válasz: %d\n", httpCode);
    else Serial.printf("HTTP Hiba: %s\n", http.errorToString(httpCode).c_str());
    http.end();
  } else {
    Serial.println("Nincs WiFi, felhős mentés kihagyva.");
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
    return 0;
  }

  int sampleCount = bytesRead / sizeof(int32_t);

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
// Kalibráció
// --------------------
void calibrate()
{
  running = false;

  Serial.println();
  Serial.println("KALIBRACIO 1. FAZIS: ZAJ (10 mp)");
  startBeep();

  uint64_t sumRms = 0;
  int count = 0;
  unsigned long startMs = millis();
  unsigned long lastDisplayMs = 0;
  int circleIndex = 0;

  // 1. fázis: Referencia zaj (óramutató járása szerint)
  while (millis() - startMs < (unsigned long)(CALIBRATE_SECONDS * 1000))
  {
    uint32_t rms = readMicRms100ms();
    sumRms += rms;
    count++;

    if (millis() - lastDisplayMs > 100)
    {
      lastDisplayMs = millis();
      sendToDisplay(CIRCLE_SEGS[circleIndex]);
      circleIndex = (circleIndex + 1) % CIRCLE_COUNT;
    }
  }

  if (count > 0) referenceRms = sumRms / count;
  if (referenceRms < 1) referenceRms = 1;

  // 5 villogás
  for (int i = 0; i < 5; i++)
  {
    sendToDisplay(CIRCLE_FULL);
    delay(200);
    sendToDisplay(0);
    delay(200);
  }

  Serial.printf("KALIBRACIO 2. FAZIS: CSEND (%.0f mp)\n", SILENT_SECONDS);
  sumRms = 0;
  count = 0;
  startMs = millis();
  circleIndex = CIRCLE_COUNT - 1;

  // 2. fázis: Alapzaj/Csend (ellenkező irányba forog)
  while (millis() - startMs < (unsigned long)(SILENT_SECONDS * 1000))
  {
    uint32_t rms = readMicRms100ms();
    sumRms += rms;
    count++;

    if (millis() - lastDisplayMs > 100)
    {
      lastDisplayMs = millis();
      sendToDisplay(CIRCLE_SEGS[circleIndex]);
      circleIndex = (circleIndex - 1 + CIRCLE_COUNT) % CIRCLE_COUNT;
    }
  }

  if (count > 0) backgroundRms = sumRms / count;
  if (backgroundRms < 1) backgroundRms = 1;

  // Mentés
  prefs.putUInt("refRms", referenceRms);
  prefs.putUInt("bgRms", backgroundRms);

  Serial.print("UJ REFERENCIA RMS = "); Serial.println(referenceRms);
  Serial.print("UJ ALAPZAJ RMS = "); Serial.println(backgroundRms);

  Serial.println("DEBUG: Kalibracios adatok mentese a Preferences-be...");
  prefs.putUInt("refRms", referenceRms);
  prefs.putUInt("bgRms", backgroundRms);

  Serial.println("DEBUG: Kalibracios adatok szinkronizalasa a Supabase-el...");
  pushConfigToSupabase();
  calibrationBeep();
  showH();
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
  totalWindows = 0;
  aboveRefWindows = 0;
  paused = false;
  waitingForAck = false;
  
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
  }
  else
  {
    // Erősebb simítás a mérés elején vagy általában (0.8/0.2 helyett 0.9/0.1 ?)
    // Maradjunk a 0.8 / 0.2-nél, de az első ablakot kezeljük óvatosabban.
    smoothedRms = 0.8f * smoothedRms + 0.2f * (float)rms;
  }

  // Adat mentése a történetbe a grafikonhoz (SIMITOTT ERTEKET MENTUNK)
  if (dataPointCount < MAX_DATA_POINTS)
  {
    uint32_t sRms = (uint32_t)smoothedRms;
    // BIZTONSÁGI JAVÍTÁS: Nem vágjuk 0-ra a Noise Limit alatt sem
    rmsHistory[dataPointCount] = (sRms > 65535) ? 65535 : (uint16_t)sRms;

    float r = remaining;
    if (r < 0) r = 0;
    if (r > 10.0f) r = 10.0f;
    remainingHistory[dataPointCount] = (uint8_t)(r * 10.0f);

    dataPointCount++;
  }

  // Alapzaj kivonása a számításból
  float effectiveRms = smoothedRms - backgroundRms;
  if (effectiveRms < 0) effectiveRms = 0;

  float effectiveRef = (float)referenceRms - (float)backgroundRms;
  if (effectiveRef < 1.0f) effectiveRef = 1.0f;

  // Logaritmikus arány számítása a beállított váltószám (exchangeRate) alapján
  // ratio = 2.0 ^ (delta_dB / exchangeRate)
  // delta_dB = 20 * log10(effectiveRms / effectiveRef)
  float ratio = 0;
  if (effectiveRms > 0) {
     float db_diff = 20.0f * log10(effectiveRms / effectiveRef);
     ratio = pow(2.0f, db_diff / exchangeRate);
  }

  if (ratio < 0)
  {
    ratio = 0;
  }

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
      else
      {
        calibrate();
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
  rmsHistory = (uint16_t*)ps_malloc(MAX_DATA_POINTS * sizeof(uint16_t));
  if (!rmsHistory) {
    Serial.println("PSRAM nem elerheto, SRAM hasznalata a gorbekhez.");
    rmsHistory = (uint16_t*)malloc(MAX_DATA_POINTS * sizeof(uint16_t));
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
  CALIBRATE_SECONDS = prefs.getFloat("calSec", 10.0f);
  SILENT_SECONDS = prefs.getFloat("silSec", 30.0f);
  showNoiseIndicator = prefs.getBool("showInd", true);
  exchangeRate = prefs.getFloat("exchRate", 6.0f);
  current_wifi_ssid = prefs.getString("wifi_ssid", "wifi2.4");
  current_wifi_pass = prefs.getString("wifi_pass", "lzx876HP4321");

  // 3. WiFi hálózat indítása
  Serial.println("WiFi AP inditasa...");
  setupAP();

  // mDNS indítása (http://imacnoise.local)
  if (MDNS.begin("imacnoise")) {
    Serial.println("mDNS responder elindult.");
    MDNS.addService("http", "tcp", 80);
  }

  setupWebserver();

  // 4. Hardver többi része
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

  // Ha új mérés indult, itt játsszuk le a blokkoló animációt és sípot.
  // Mivel running=true már be van állítva, a weboldal látja a váltást,
  // de a mérés tényleges időmérése csak a síp után kezdődik.
  if (startTriggered) {
    Serial.println("Loop: Inditasi animacio es sipolas...");
    showTenAlternatingBlocking();
    startBeep();
    measurementStartMs = millis();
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
  if (waitingForAck && !uploadTriggered) {
    Serial.println("Adatok feltoltese a hatterben...");
    sendDataToSupabase();
    uploadTriggered = true;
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
    float effRms = smoothedRms - (float)backgroundRms;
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
        if (smoothedRms < 1.0f) smoothedRms = (float)rms;
        else smoothedRms = 0.8f * smoothedRms + 0.2f * (float)rms;
      }
    }
    delay(1);
  }
}