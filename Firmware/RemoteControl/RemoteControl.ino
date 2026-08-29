#include <WiFi.h>
#include <esp_now.h>
#include <esp_wifi.h>
#include <esp_sleep.h>
#include <esp_idf_version.h>
#include <Preferences.h>

Preferences prefs;

// Cél MAC cím (alapértelmezetten Broadcast, vagy párosítás után a konkrét műszer címe)
uint8_t broadcastAddress[] = {0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF};
uint8_t targetAddress[6]   = {0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF};
bool isPaired = false;

// PIN kiosztás
const int PIN_START = 9;  // Nyomógomb: Start (D9)
const int PIN_PAUSE = 10; // Nyomógomb: Szünet (D10)
const int PIN_STOP  = 21; // Nyomógomb: Stop  (D21)

// Állapotváltozók
bool isPaused = false;
bool lastStartState = HIGH;
bool lastPauseState = HIGH;
bool lastStopState  = HIGH;
unsigned long lastPauseCmdMs = 0;
const unsigned long debounceDelay = 50;
const unsigned long pauseCooldown = 500;

// Életjel (Heartbeat) beállítások
unsigned long lastHeartbeatMs = 0;
const unsigned long heartbeatInterval = 3000; // 3 másodpercenként életjel küldése

// Hosszú gombnyomás időzítők
unsigned long sleepButtonsTime = 0;   // START + STOP
unsigned long pairButtonsTime = 0;    // PAUSE + STOP
const unsigned long holdTime = 3000;  // 3 másodperc

bool isBroadcast(const uint8_t *mac) {
  for (int i = 0; i < 6; i++) {
    if (mac[i] != 0xFF) return false;
  }
  return true;
}

void addPeer(const uint8_t *mac) {
  if (esp_now_is_peer_exist(mac)) {
    esp_now_del_peer(mac);
  }
  esp_now_peer_info_t peerInfo = {};
  memcpy(peerInfo.peer_addr, mac, 6);
  peerInfo.channel = 0;
  peerInfo.encrypt = false;
  esp_now_add_peer(&peerInfo);
}

void sendEspNowCommand(char cmd, const uint8_t *dest = nullptr) {
  const uint8_t *addr = dest ? dest : (isPaired ? targetAddress : broadcastAddress);
  esp_err_t result = esp_now_send(addr, (uint8_t *) &cmd, sizeof(cmd));
  if (result == ESP_OK) {
    Serial.printf("Parancs elküldve: %c (Cél: %02X:%02X:%02X:%02X:%02X:%02X)\n", 
                  cmd, addr[0], addr[1], addr[2], addr[3], addr[4], addr[5]);
  } else {
    Serial.printf("Hiba a küldés során: %c\n", cmd);
  }
}

void startPairing() {
  Serial.println("\n>>> PÁROSÍTÁS INDÍTÁSA (PAUSE + STOP) <<<");
  Serial.println("Párosítás-kérő csomag (Bind Request) kiküldése...");
  
  // Broadcast peer biztosítása
  addPeer(broadcastAddress);
  
  // 3-szor kiküldjük a Bind Request-et ('B')
  for (int i = 0; i < 3; i++) {
    sendEspNowCommand('B', broadcastAddress);
    delay(100);
  }
}

void goToSleep() {
  Serial.println("\n>>> MÉLY ALVÁS INDÍTÁSA (START + STOP) <<<");
  sendEspNowCommand('O'); // O = Offline / Alvás jelzése a központnak
  delay(100);
  
  // Ébredés konfigurálása chip típustól függően (ESP32-C3 / ESP32-S3 / klasszikus ESP32)
  #if defined(CONFIG_IDF_TARGET_ESP32C3) || defined(CONFIG_IDF_TARGET_ESP32C6) || defined(SOC_GPIO_SUPPORT_DEEPSLEEP_WAKEUP)
    esp_deep_sleep_enable_gpio_wakeup((1ULL << PIN_START) | (1ULL << PIN_PAUSE) | (1ULL << PIN_STOP), ESP_GPIO_WAKEUP_GPIO_LOW);
  #elif defined(ESP_EXT1_WAKEUP_ANY_LOW)
    uint64_t mask = (1ULL << PIN_START) | (1ULL << PIN_PAUSE) | (1ULL << PIN_STOP);
    esp_sleep_enable_ext1_wakeup(mask, ESP_EXT1_WAKEUP_ANY_LOW);
  #elif defined(ESP_EXT1_WAKEUP_ALL_LOW)
    uint64_t mask = (1ULL << PIN_START) | (1ULL << PIN_PAUSE) | (1ULL << PIN_STOP);
    esp_sleep_enable_ext1_wakeup(mask, ESP_EXT1_WAKEUP_ALL_LOW);
  #else
    esp_deep_sleep_enable_gpio_wakeup((1ULL << PIN_START) | (1ULL << PIN_PAUSE) | (1ULL << PIN_STOP), ESP_GPIO_WAKEUP_GPIO_LOW);
  #endif
  
  esp_deep_sleep_start();
}

// ESP-NOW küldés eredménye
#if defined(ESP_IDF_VERSION) && (ESP_IDF_VERSION >= ESP_IDF_VERSION_VAL(5, 0, 0))
void OnDataSent(const wifi_tx_info_t *info, esp_now_send_status_t status) {
  // Opcionális küldési diagnosztika
}
#else
void OnDataSent(const uint8_t *mac_addr, esp_now_send_status_t status) {
  // Opcionális küldési diagnosztika
}
#endif

// ESP-NOW fogadás callback (Párosítási válasz 'A' fogadásához)
#if defined(ESP_IDF_VERSION) && (ESP_IDF_VERSION >= ESP_IDF_VERSION_VAL(5, 0, 0))
void OnDataRecv(const esp_now_recv_info_t *recv_info, const uint8_t *data, int len) {
  if (len < 1) return;
  const uint8_t *src_addr = recv_info->src_addr;
#else
void OnDataRecv(const uint8_t *mac_addr, const uint8_t *data, int len) {
  if (len < 1) return;
  const uint8_t *src_addr = mac_addr;
#endif

  char resp = (char)data[0];
  if (resp == 'A') { // 'A' = Pairing Acknowledge (Mérőműszer válasza)
    Serial.printf("\n🎉 SIKERES PÁROSÍTÁS! Cél műszer MAC: %02X:%02X:%02X:%02X:%02X:%02X\n",
                  src_addr[0], src_addr[1], src_addr[2], src_addr[3], src_addr[4], src_addr[5]);
    memcpy(targetAddress, src_addr, 6);
    isPaired = true;
    
    // NVS memóriába mentés
    prefs.putBytes("targetMac", targetAddress, 6);
    
    // Peer beállítása a konkrét MAC-re
    addPeer(targetAddress);
  }
}

void setup() {
  Serial.begin(115200);
  
  // Ébredési ok ellenőrzése
  esp_sleep_wakeup_cause_t wakeup_reason = esp_sleep_get_wakeup_cause();
  if (wakeup_reason == ESP_SLEEP_WAKEUP_GPIO || wakeup_reason == ESP_SLEEP_WAKEUP_EXT1 || wakeup_reason == ESP_SLEEP_WAKEUP_EXT0) {
    Serial.println("Ébredés gombnyomásra!");
  }

  pinMode(PIN_START, INPUT_PULLUP);
  pinMode(PIN_PAUSE, INPUT_PULLUP);
  pinMode(PIN_STOP,  INPUT_PULLUP);

  // Ha gombnyomásra ébredtünk, várjuk meg amíg elengedik
  if (wakeup_reason == ESP_SLEEP_WAKEUP_GPIO || wakeup_reason == ESP_SLEEP_WAKEUP_EXT1 || wakeup_reason == ESP_SLEEP_WAKEUP_EXT0) {
    while(digitalRead(PIN_START) == LOW || digitalRead(PIN_PAUSE) == LOW || digitalRead(PIN_STOP) == LOW) {
      delay(10);
    }
    Serial.println("Gomb elengedve, indulás...");
  }

  // NVS konfiguráció betöltése
  prefs.begin("rc_cfg", false);
  if (prefs.getBytes("targetMac", targetAddress, 6) == 6 && !isBroadcast(targetAddress)) {
    isPaired = true;
    Serial.printf("Párosított célműszer betöltve: %02X:%02X:%02X:%02X:%02X:%02X\n",
                  targetAddress[0], targetAddress[1], targetAddress[2], targetAddress[3], targetAddress[4], targetAddress[5]);
  } else {
    isPaired = false;
    Serial.println("Nincs párosított célműszer (Broadcast módban fut).");
  }

  // WiFi indítása Station módban az ESP-NOW-hoz
  WiFi.mode(WIFI_STA);
  WiFi.disconnect();

  // ESP-NOW inicializálása
  if (esp_now_init() != ESP_OK) {
    Serial.println("Error initializing ESP-NOW");
    return;
  }

  // Callbackek regisztrálása
  esp_now_register_send_cb(OnDataSent);
  esp_now_register_recv_cb(OnDataRecv);

  // Peerek hozzáadása
  addPeer(broadcastAddress);
  if (isPaired) {
    addPeer(targetAddress);
  }
  
  Serial.println("Távirányító kész.");
}

void loop() {
  // --- ÉLETJEL (HEARTBEAT) KÜLDÉSE ---
  if (millis() - lastHeartbeatMs >= heartbeatInterval) {
    lastHeartbeatMs = millis();
    sendEspNowCommand('H'); // H = Heartbeat
  }

  bool currentStart = digitalRead(PIN_START);
  bool currentPause = digitalRead(PIN_PAUSE);
  bool currentStop  = digitalRead(PIN_STOP);

  // --- KIKAPCSOLÁS LOGIKA: START + STOP 3 másodpercig ---
  if (currentStart == LOW && currentStop == LOW) {
    if (sleepButtonsTime == 0) {
      sleepButtonsTime = millis();
    } else if (millis() - sleepButtonsTime > holdTime) {
      goToSleep();
    }
  } else {
    sleepButtonsTime = 0;
  }

  // --- PÁROSÍTÁS LOGIKA: PAUSE + STOP 3 másodpercig ---
  if (currentPause == LOW && currentStop == LOW && currentStart == HIGH) {
    if (pairButtonsTime == 0) {
      pairButtonsTime = millis();
    } else if (millis() - pairButtonsTime > holdTime) {
      startPairing();
      pairButtonsTime = 0;
      delay(500); // Gomb prell/ismétlés gátló
    }
  } else {
    pairButtonsTime = 0;
  }

  // --- START GOMB ---
  if (currentStart == LOW && lastStartState == HIGH && currentStop == HIGH) {
    delay(debounceDelay);
    if (digitalRead(PIN_START) == LOW) {
      Serial.println("INDÍTÁS...");
      sendEspNowCommand('S');
    }
  }
  lastStartState = currentStart;

  // --- STOP GOMB ---
  if (currentStop == LOW && lastStopState == HIGH && currentStart == HIGH && currentPause == HIGH) {
    delay(debounceDelay);
    if (digitalRead(PIN_STOP) == LOW) {
      Serial.println("LEÁLLÍTÁS...");
      sendEspNowCommand('E'); // E = End/Stop
    }
  }
  lastStopState = currentStop;

  // --- SZÜNET GOMB ---
  if (currentPause == LOW && lastPauseState == HIGH && currentStop == HIGH) {
    if (millis() - lastPauseCmdMs > pauseCooldown) {
      lastPauseCmdMs = millis();
      delay(debounceDelay);
      if (digitalRead(PIN_PAUSE) == LOW) {
        Serial.println("SZÜNET (Toggle)...");
        sendEspNowCommand('P'); 
      }
    }
  }
  lastPauseState = currentPause;
}
