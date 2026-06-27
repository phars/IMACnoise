#include <Arduino.h>
#include "driver/i2s.h"
#include <Preferences.h>
#include <WiFi.h>
#include <HTTPClient.h>
#include <WiFiClientSecure.h>
#include "esp_system.h"   // esp_reset_reason()

// --------------------
// WiFi / Supabase
// --------------------
const char* WIFI_SSID_FALLBACK = "iPhone(4)"; // A TE TELEFONOD NEVE
const char* WIFI_PASS_FALLBACK = "harsfalvi123";      // A TE TELEFONOD JELSZAVA

String current_wifi_ssid = "wifi2.4";
String current_wifi_pass = "lzx876HP4321";

// Supabase Project URL + REST endpoint
const char* SUPABASE_URL = "https://hsyhxmvfgtqvbicjjhui.supabase.co/rest/v1/measurements";



// Supabase anon / publishable key
const char* SUPABASE_KEY = "sb_publishable_RObLDvf3YoJdpcCZFRPaRw_QxKUcYKS";

const char* DEVICE_ID = "hangmero_001";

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
// Mérési paraméterek
// --------------------
const int SAMPLE_RATE = 16000;
const int WINDOW_MS = 100;
const int SAMPLES_PER_WINDOW = SAMPLE_RATE * WINDOW_MS / 1000;

const float COUNTER_FULL = 10.0f;
float MEASUREMENT_SECONDS = 300.0f;   // Változtatható
float CALIBRATE_SECONDS = 10.0f;      // Változtatható
float SILENT_SECONDS = 30.0f;         // Változtatható
bool showNoiseIndicator = false;      // Változtatható
float exchangeRate = 6.0f;            // Változtatható (dB per doubling)

// RMS adatok tárolása a grafikonhoz
// 300 másodperc / 0.1 másodperces ablakok = 3000 adatpont
const int MAX_DATA_POINTS = 3000;
uint16_t rmsHistory[MAX_DATA_POINTS];
uint8_t remainingHistory[MAX_DATA_POINTS]; // Hátralévő érték 0-100-ig (0.1 felbontás)
int dataPointCount = 0;

int32_t samples[SAMPLES_PER_WINDOW];

Preferences prefs;

uint32_t referenceRms = 30000;   // Referencia zajszint
uint32_t backgroundRms = 500;    // Alapzaj (csend)
float smoothedRms = 0;

bool running = false;
bool showingStats = false;
bool waitingForAck = false;
float remaining = COUNTER_FULL;
unsigned long measurementStartMs = 0;

// Statisztika
uint32_t totalWindows = 0;
uint32_t aboveRefWindows = 0;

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

// Körbefutó nulla: akkor használjuk, ha a számláló még teljes 10.0-n áll,
// tehát még fél pont sem fogyott le.
void showRunningZero()
{
  static int pos = 0;
  static unsigned long lastMoveMs = 0;

  if (millis() - lastMoveMs >= 120)
  {
    lastMoveMs = millis();
    pos = (pos + 1) % CIRCLE_COUNT;
  }

  sendToDisplay(CIRCLE_SEGS[pos]);
}

// A remaining értéket egységesen jeleníti meg.
// 10.0 esetén körbefutó nullát mutat, 9.5-től lefelé számot + pontot.
void showRemainingValue()
{
  int halfSteps = (int)ceil(remaining * 2.0f);

  if (halfSteps < 0) halfSteps = 0;
  if (halfSteps > 20) halfSteps = 20;

  if (halfSteps >= 20)
  {
    showRunningZero();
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
  digitalWrite(PIN_BUZZER, HIGH);
}

void buzzerOff()
{
  digitalWrite(PIN_BUZZER, LOW);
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
  
  WiFi.mode(WIFI_STA);
  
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
  connectWiFi();
  if (WiFi.status() != WL_CONNECTED) return;
  
  HTTPClient http;
  WiFiClientSecure client;
  client.setInsecure();
  
  http.begin(client, SUPABASE_URL);
  http.addHeader("Content-Type", "application/json");
  http.addHeader("apikey", SUPABASE_KEY);
  http.addHeader("Prefer", "return=minimal");
  
  // Statisztika számítása
  uint32_t maxRms = 0;
  uint64_t sumRms = 0;
  for (int i = 0; i < dataPointCount; i++) {
    if (rmsHistory[i] > maxRms) maxRms = rmsHistory[i];
    sumRms += rmsHistory[i];
  }
  uint32_t avgRms = (dataPointCount > 0) ? (uint32_t)(sumRms / dataPointCount) : 0;
  
  // JSON összeállítása a kapott táblastruktúra alapján
  String json = "{";
  json += "\"device_id\":\"" + String(DEVICE_ID) + "\",";
  json += "\"mode\":\"normal\",";
  json += "\"reference_rms\":" + String((unsigned long)referenceRms) + ",";
  json += "\"background_rms\":" + String((unsigned long)backgroundRms) + ",";
  json += "\"duration_ms\":" + String(dataPointCount * WINDOW_MS) + ",";
  json += "\"sample_period_ms\":" + String(WINDOW_MS) + ",";
  json += "\"max_rms\":" + String(maxRms) + ",";
  json += "\"avg_rms\":" + String(avgRms) + ",";
  json += "\"final_remaining\":" + String(remaining, 2) + ",";
  
  // WiFi állapot beküldése
  bool isFallback = (WiFi.SSID() == String(WIFI_SSID_FALLBACK));
  json += "\"is_fallback\":" + String(isFallback ? "true" : "false") + ",";
  
  // Curve (RMS tömb) hozzáadása - vigyázva a String méretére
  json += "\"curve\":[";
  for (int i = 0; i < dataPointCount; i++) {
    json += String(rmsHistory[i]);
    if (i < dataPointCount - 1) json += ",";
    if (json.length() > 20000) break; 
  }
  json += "],";

  // Remaining Curve hozzáadása
  json += "\"remaining_curve\":[";
  for (int i = 0; i < dataPointCount; i++) {
    json += String(remainingHistory[i] / 10.0f, 1);
    if (i < dataPointCount - 1) {
       // Ellenőrizzük, hogy a következő adat hozzáadása után is beleférünk-e a limitbe
       if (json.length() > 31000) break;
       json += ",";
    }
  }
  json += "]}";
  
  Serial.println("Feltoltes a Supabase-be (uj strukturaval)...");
  Serial.println("JSON adat:");
  Serial.println(json);
  int httpCode = http.POST(json);
  
  if (httpCode > 0)
  {
    Serial.printf("Supabase valasz: %d\n", httpCode);
  }
  else
  {
    Serial.printf("HTTP Hiba: %s\n", http.errorToString(httpCode).c_str());
  }
  
  http.end();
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
  size_t bytesRead = 0;

  esp_err_t result = i2s_read(
    I2S_PORT,
    samples,
    sizeof(samples),
    &bytesRead,
    portMAX_DELAY
  );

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
  // Mérés indulásakor a teljes 10.0 állapotot körbefutó nullával jelezzük.
  // A 30 mp zajindikátor + 10 mp számláló ciklus az updateMeasurement()-ben fut tovább.
  showRunningZero();
  delay(20);

  running = true;
  remaining = COUNTER_FULL;
  waitingForAck = false;
  smoothedRms = 0;
  totalWindows = 0;
  aboveRefWindows = 0;
  dataPointCount = 0;
  measurementStartMs = millis();

  Serial.println();
  Serial.println("MERES INDUL");
  Serial.print("Referencia RMS = ");
  Serial.println(referenceRms);

  startBeep();
}

void stopMeasurement()
{
  running = false;
  waitingForAck = true;

  Serial.println("MERES LEALLITVA GOMBBAL");
  stopBeep();
  
  // Végső érték kényszerítése kijelzésre
  showRemainingValue();

  // Adatok feltöltése a mérés végén - ÁTMOZGATVA A LOOP-BA, HOGY NE FAGYASSZA LE A GOMBOT
  // sendDataToSupabase(); 
}

void updateMeasurement()
{
  uint32_t rms = readMicRms100ms();

  totalWindows++;
  if (rms > referenceRms)
  {
    aboveRefWindows++;
  }

  if (smoothedRms == 0)
  {
    smoothedRms = rms;
  }
  else
  {
    smoothedRms = 0.75f * smoothedRms + 0.25f * rms;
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

  // Ha ratio = 1, akkor 5 perc alatt fogy le 9-ről 0-ra.
  float drain = ratio * (COUNTER_FULL / MEASUREMENT_SECONDS) * dt;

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
     unsigned long cycleMs = elapsedMs % 40000; // 30+10 = 40mp ciklus
     if (cycleMs < 30000) {
        showCountdown = false;
     } else {
        showCountdown = true;
     }
  }

  if (showCountdown) {
    // 10 mp-es számláló ablak: mindig a számláló aktuális állását mutatjuk.
    // Ha még 10.0-n áll, körbefutó nullát mutatunk.
    int halfSteps = (int)ceil(remaining * 2.0f);
    if (halfSteps < 0) halfSteps = 0;
    if (halfSteps > 20) halfSteps = 20;

    if (halfSteps >= 20) {
      showRunningZero();
      Serial.print("  kijelzo=running_zero");
    } else {
      int digit = halfSteps / 2;
      bool dot = (halfSteps % 2 != 0);
      showDigit(digit, dot);
      Serial.printf("  kijelzo=%d%s", digit, dot ? "." : "");
    }
  } else {
    // Zajszint indikátor mód (szegmensekkel)
    uint8_t segments = 0;
    static unsigned long lastBlinkMs = 0;
    static bool blinkState = false;

    if (ratio >= 1.0f) {
       // --- REFERENCIA FELETT (Felső szegmensek) ---
       // ratio = 1.0 -> 100% (Referencia szint)
       // ratio = 1.1 -> 10% felette
       // ratio = 1.2 -> 20% felette
       // ratio = 1.5 -> 50% felette
       // ratio = 1.8 -> 80% felette
       
       if (ratio < 1.1f) {
          // Kevesebb mint 10% felette: Középső csík (G)
          segments = SEG_G;
       } else if (ratio < 1.2f) {
          // 10-20% felette: Középső (G) + két felső pálcika (F, B)
          segments = SEG_G | SEG_F | SEG_B;
       } else if (ratio < 1.5f) {
          // 20-50% felette: Fordított "U" (F, B, A)
          segments = SEG_F | SEG_B | SEG_A;
       } else if (ratio < 1.8f) {
          // 50-80% felette: Fordított "U" (F, B, A) + középső (G)
          segments = SEG_F | SEG_B | SEG_A | SEG_G;
       } else {
          // Több mint 80% felette (nagyon hangos): Fordított "U" (F, B, A) villog
          if (millis() - lastBlinkMs > 200) { // Gyorsabb villogás a veszély jelzésére
             lastBlinkMs = millis();
             blinkState = !blinkState;
          }
          if (blinkState) segments = SEG_F | SEG_B | SEG_A;
          else segments = 0;
       }
    } else {
       // --- REFERENCIA ALATT (Alsó szegmensek) ---
       // ratio = 1.0 -> 100% (Referencia szint)
       // ratio = 0.9 -> 10% alatta
       // ratio = 0.8 -> 20% alatta
       // ratio = 0.5 -> 50% alatta
       // ratio = 0.2 -> 80% alatta
       
       if (ratio > 0.9f) {
          // Kevesebb mint 10% alatta: Teljes "U" betű (E, C, D) + középső (G)
          segments = SEG_G | SEG_E | SEG_C | SEG_D;
       } else if (ratio > 0.8f) {
          // 10-20% alatta: "U" betű (E, C, D)
          segments = SEG_E | SEG_C | SEG_D;
       } else if (ratio > 0.5f) {
          // 20-50% alatta: két oldalsó pálcika (E, C)
          segments = SEG_E | SEG_C;
       } else if (ratio > 0.2f) {
          // 50-80% alatta: csak 1 pálcika (D)
          segments = SEG_D;
       } else {
          // Több mint 80% alatta (nagyon halk): az alsó vonal (D) FOLYAMATOSAN
          // vilagit, hogy nagy csendben is lassek, hogy a keszulek mukodik.
          segments = SEG_D;
       }
    }
    sendToDisplay(segments);
    Serial.printf("  indikator=0x%02X ratio=%.2f", segments, ratio);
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

      if (!running)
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
          stopMeasurement();
        }
        else
        {
          startMeasurement();
        }
      }
      else if (clickCount >= 2)
      {
        if (!running && !showingStats)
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
  Serial.printf("[DIAG %s] t=%lums heap=%u wifi=%d",
                tag, millis(), (unsigned)ESP.getFreeHeap(), (int)WiFi.status());
  if (mv >= 0) Serial.printf(" Vsense=%dmV", mv);
  Serial.println();
}

// --------------------
// Setup / loop
// --------------------
void setup()
{
  // A legelső dolog: Kapcsoljuk ki a Watchdog-ot vagy adjunk neki időt,
  // mert az S3 hajlamos resetelni, ha a WiFi inicializálása túl hosszú.
  
  Serial.begin(115200);
  // NE várjunk a Serial-ra!
  
  // Kijelző lábak azonnali beállítása, hogy legyen életjel
  pinMode(PIN_SER, OUTPUT);
  pinMode(PIN_SRCLK, OUTPUT);
  pinMode(PIN_RCLK, OUTPUT);
  digitalWrite(PIN_SER, LOW);
  digitalWrite(PIN_SRCLK, LOW);
  digitalWrite(PIN_RCLK, LOW);

  pinMode(PIN_BUZZER, OUTPUT);
  pinMode(PIN_BUTTON, INPUT_PULLUP);
  buzzerOff();

  // Kijelző stabilizálás: előbb törlés, aztán később H.
  sendToDisplay(0x00);
  delay(300);
  Serial.println("\n--- IMACnoise START ---");

  buzzerOff();

  setupI2S();

  prefs.begin("soundmeter", false);
  referenceRms = prefs.getUInt("refRms", 30000);
  backgroundRms = prefs.getUInt("bgRms", 500);
  MEASUREMENT_SECONDS = prefs.getFloat("measSec", 300.0f);
  CALIBRATE_SECONDS = prefs.getFloat("calSec", 10.0f);
  SILENT_SECONDS = prefs.getFloat("silSec", 30.0f);
  showNoiseIndicator = prefs.getBool("showInd", true);  // 30 mp zajindikátor + 10 mp számláló alapból aktív
  exchangeRate = prefs.getFloat("exchRate", 6.0f);
  current_wifi_ssid = prefs.getString("wifi_ssid", "wifi2.4");
  current_wifi_pass = prefs.getString("wifi_pass", "lzx876HP4321");

  showH();
#if ENABLE_DISPLAY_TEST
  testDisplay();
#endif

  Serial.println();
  Serial.println("Hangmennyiseg mero indul");
  
  // WiFi csatlakozás és konfiguráció lekérése - HÁTTÉRBE TÉVE VAGY TIMEOUT-TAL
  // connectWiFi(); // Kikapcsolva a setup-ból a lefagyás elkerülése érdekében
  // fetchConfig(); // Kikapcsolva a setup-ból a lefagyás elkerülése érdekében

  Serial.println("Rovid gombnyomas: start / stop");
  Serial.println("Hosszu gombnyomas keszenletben: kalibracio");
  Serial.print("Betoltott referencia RMS = ");
  Serial.println(referenceRms);
  Serial.printf("Meres hossza: %.1f mp\n", MEASUREMENT_SECONDS);
  Serial.printf("Exchange Rate: %.1f dB\n", exchangeRate);
  Serial.printf("Indikator: %s\n", showNoiseIndicator ? "BE" : "KI");

  Serial.println("Proba beep...");
  beep(80);
  Serial.println("Setup kesz.");

  // Egyertelmu jel a kulso eszkozoknek (pl. segment_helper.py), hogy a loop()
  // mostantol fogadja a soros parancsokat (BIT:/OFF/DUMP).
  Serial.println("DIAG_READY");
  Serial.println("Setup kesz.");
}

void loop()
{
  handleButton();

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
    
    // A mérés végén rögzítjük az utolsó kijelzett értéket
    int halfSteps = (int)ceil(remaining * 2.0f);
    if (halfSteps < 0) halfSteps = 0;
    if (halfSteps > 20) halfSteps = 20;

    sendDataToSupabase();
    uploadTriggered = true;
    
    // Feltöltés után ÚJRA kényszerítjük a kijelzőt
    showRemainingValue();
  }
  if (!waitingForAck) {
    uploadTriggered = false; // Reseteljük a következő méréshez
  }

  // Ha a mérés vége után 10.0-n áll a számláló, a körbefutó nulla csak akkor animál,
  // ha itt is rendszeresen frissítjük. Más értéknél ugyanazt a számot írja újra.
  if (waitingForAck) {
    showRemainingValue();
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
    delay(10);
  }
}