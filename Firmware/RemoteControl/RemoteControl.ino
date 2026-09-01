#include <WiFi.h>
#include <esp_now.h>
#include <esp_wifi.h>
#include <esp_sleep.h>
#include <esp_idf_version.h>
#include <Preferences.h>

Preferences prefs;

// MAC címek (alapértelmezetten Broadcast, párosítás után a konkrét mérőműszer címe)
uint8_t broadcastAddress[6] = {0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF};
uint8_t targetAddress[6]    = {0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF};
uint8_t targetChannel = 1;
bool isPaired = false;
bool isVerified = false;

// Biztonsági mentés re-pair esetén (Point 13)
uint8_t backupTargetAddress[6] = {0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF};
uint8_t backupTargetChannel = 1;
bool backupIsPaired = false;

// PIN kiosztás
const int PIN_START = 9;  // Nyomógomb: Start (D9)
const int PIN_PAUSE = 10; // Nyomógomb: Szünet (D10)
const int PIN_STOP  = 21; // Nyomógomb: Stop  (D21)

// Gomb állapotok és időzítők
bool lastStartState = HIGH;
bool lastPauseState = HIGH;
bool lastStopState  = HIGH;
unsigned long lastPauseCmdMs = 0;
const unsigned long debounceDelay = 50;
const unsigned long pauseCooldown = 500;

// Hosszú gombnyomás időzítők
unsigned long sleepButtonsPressTime = 0;  // START + STOP
unsigned long pairButtonsPressTime  = 0;  // PAUSE + STOP
const unsigned long HOLD_TIME_SLEEP   = 3000;  // 3 másodperc -> Mély alvás (Deep Sleep)
const unsigned long HOLD_TIME_PAIR    = 3000;  // 3 másodperc -> Párosítás indítása (Pair / Re-Pair)
const unsigned long HOLD_TIME_FORGET  = 8000;  // 8 másodperc -> Párosítás törlése (Forget pairing)
bool pairTriggered = false;
bool forgetTriggered = false;

// Életjel (Heartbeat) beállítások
unsigned long lastHeartbeatMs = 0;
unsigned long lastHeartbeatAckMs = 0;
const unsigned long heartbeatInterval = 3000;      // 3 másodpercenként életjel
const unsigned long HEARTBEAT_TIMEOUT_MS = 9000;   // 9 másodperc válasz nélkül -> csatorna újrakeresés

// ESP-NOW küldési diagnosztika (Point 11)
bool lastSendSuccess = false;
unsigned long lastSuccessfulSendMs = 0;
int consecutiveSendFailures = 0;
const int MAX_FAILURES_BEFORE_REACQ = 4; // 4 sikertelen küldés után csatorna újrakeresés

// Párosítási állapotgép (Pairing State Machine - Points 4, 5, 6)
bool pairingActive = false;
bool waitingForVerification = false;
uint8_t pairingChannel = 1;
unsigned long pairingStartMs = 0;
unsigned long pairingChannelStartMs = 0;
unsigned long lastPairingPacketMs = 0;
int pairingPacketsSentOnChannel = 0;
const unsigned long PAIRING_TOTAL_TIMEOUT_MS = 8000; // max 8 mp teljes párosítási idő
const unsigned long PAIRING_CHANNEL_DWELL_MS = 180;  // 180 ms csatornánként (Point 3)
const unsigned long PAIRING_PACKET_INTERVAL_MS = 40; // 40 ms csomagküldési időköz (Point 3)
const int PAIRING_PACKETS_PER_CHANNEL = 3;

// Handshake megerősítés és ideiglenes tárolás (Point 4)
uint8_t tempTargetAddress[6] = {0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF};
uint8_t tempTargetChannel = 1;
unsigned long handshakeStartMs = 0;
const unsigned long HANDSHAKE_TIMEOUT_MS = 2000;

// Csatorna újrakeresési állapotgép (Channel Reacquisition - Point 9)
bool reacqActive = false;
uint8_t reacqChannel = 1;
unsigned long reacqStartMs = 0;
unsigned long reacqChannelStartMs = 0;
unsigned long lastReacqPacketMs = 0;
int reacqPacketsSent = 0;
const unsigned long REACQ_TOTAL_TIMEOUT_MS = 6000;   // max 6 mp keresési idő
const unsigned long REACQ_CHANNEL_DWELL_MS = 150;    // 150 ms csatornánként (Point 3)
const unsigned long REACQ_PACKET_INTERVAL_MS = 40;   // 40 ms csomagküldési időköz (Point 3)
const int REACQ_PACKETS_PER_CHANNEL = 2;

bool isBroadcast(const uint8_t *mac) {
  for (int i = 0; i < 6; i++) {
    if (mac[i] != 0xFF) return false;
  }
  return true;
}

bool isAllZero(const uint8_t *mac) {
  for (int i = 0; i < 6; i++) {
    if (mac[i] != 0x00) return false;
  }
  return true;
}

void printCurrentChannel(const char *tag) {
  uint8_t primary;
  wifi_second_chan_t secondary;
  esp_wifi_get_channel(&primary, &secondary);
  Serial.printf("[%s] Current ESP-NOW channel: %d\n", tag, primary);
}

// 20. Peer hozzáadás és eredményének ellenőrzése
bool addPeer(const uint8_t *mac, uint8_t channel = 0) {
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
      Serial.printf("[ESP-NOW] Peer modositasa sikertelen: err=%d (0x%X). Torles es ujboli hozzaadas...\n", err, err);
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

esp_err_t sendEspNowCommand(char cmd, const uint8_t *dest = nullptr) {
  const uint8_t *addr = dest ? dest : (isPaired ? targetAddress : broadcastAddress);
  esp_err_t result = esp_now_send(addr, (uint8_t *) &cmd, sizeof(cmd));
  if (result == ESP_OK) {
    Serial.printf("Parancs kikuldve: %c (Cel: %02X:%02X:%02X:%02X:%02X:%02X)\n", 
                  cmd, addr[0], addr[1], addr[2], addr[3], addr[4], addr[5]);
  } else {
    Serial.printf("Hiba a kuldes soran: %c (err=0x%X)\n", cmd, result);
  }
  return result;
}

void restoreBackupPairing() {
  if (backupIsPaired) {
    memcpy(targetAddress, backupTargetAddress, 6);
    targetChannel = backupTargetChannel;
    isPaired = true;
    isVerified = true;
    esp_wifi_set_channel(targetChannel, WIFI_SECOND_CHAN_NONE);
    addPeer(targetAddress, targetChannel);
    Serial.printf("[PAIRING] Korábbi párosítás visszaállítva (MAC: %02X:%02X:%02X:%02X:%02X:%02X, Ch: %d)\n",
                  targetAddress[0], targetAddress[1], targetAddress[2],
                  targetAddress[3], targetAddress[4], targetAddress[5], targetChannel);
  } else {
    isPaired = false;
    isVerified = false;
    targetChannel = 1;
    memset(targetAddress, 0xFF, 6);
    esp_wifi_set_channel(1, WIFI_SECOND_CHAN_NONE);
    addPeer(broadcastAddress, 0);
    Serial.println("[PAIRING] Új párosítás sikertelen. Visszaállás alapértelmezett Broadcast módba.");
  }
}

// 4. & 5. & 13. & 15. Párosítás indítása
void startPairing() {
  if (pairingActive) return;
  Serial.println("\n==========================================");
  Serial.println(">>> PÁROSÍTÁS INDÍTÁSA (PAUSE + STOP) <<<");
  Serial.println("Csatornák pásztázása (1..13) Bind Request ('B') küldésével...");
  Serial.println("==========================================");

  // 13. Régi mentése másolatként (ha az új sikertelen, megmarad)
  memcpy(backupTargetAddress, targetAddress, 6);
  backupTargetChannel = targetChannel;
  backupIsPaired = isPaired;

  pairingActive = true;
  waitingForVerification = false;
  reacqActive = false;
  pairingChannel = 1;
  pairingStartMs = millis();
  pairingChannelStartMs = millis();
  lastPairingPacketMs = 0;
  pairingPacketsSentOnChannel = 0;
  isVerified = false;

  // Broadcast peer biztosítása
  addPeer(broadcastAddress, 0);

  // Rádió 1-es csatornára állítása
  esp_wifi_set_channel(pairingChannel, WIFI_SECOND_CHAN_NONE);
  Serial.printf("[PAIRING] Csatorna: %d\n", pairingChannel);
}

// 4. & 5. Nem-blokkoló párosítási állapotgép a loop()-ban
void handlePairingStateMachine() {
  if (!pairingActive) return;

  // Handshake megerősítésre várakozás időtúllépése (Point 4)
  if (waitingForVerification) {
    if (millis() - handshakeStartMs >= HANDSHAKE_TIMEOUT_MS) {
      Serial.println("\n[PAIRING] HANDSHAKE IDŐTÚLLÉPÉS: 'v' megerősítés nem érkezett meg!");
      waitingForVerification = false;
      pairingActive = false;
      restoreBackupPairing();
    }
    return;
  }

  // Teljes időtúllépés a pásztázási fázisban
  if (millis() - pairingStartMs >= PAIRING_TOTAL_TIMEOUT_MS) {
    Serial.println("\n[PAIRING] IDŐTÚLLÉPÉS: Nem érkezett válasz a mérőműszertől!");
    pairingActive = false;
    restoreBackupPairing();
    return;
  }

  // 3 'B' csomag küldése 40 ms időközönként az adott csatornán (Point 3)
  if (pairingPacketsSentOnChannel < PAIRING_PACKETS_PER_CHANNEL) {
    if (pairingPacketsSentOnChannel == 0 || millis() - lastPairingPacketMs >= PAIRING_PACKET_INTERVAL_MS) {
      sendEspNowCommand('B', broadcastAddress);
      lastPairingPacketMs = millis();
      pairingPacketsSentOnChannel++;
    }
  }

  // Csatorna léptetés (180 ms csatornánként - Point 3)
  if (millis() - pairingChannelStartMs >= PAIRING_CHANNEL_DWELL_MS) {
    pairingChannel++;
    if (pairingChannel > 13) {
      pairingChannel = 1;
    }
    esp_wifi_set_channel(pairingChannel, WIFI_SECOND_CHAN_NONE);
    pairingChannelStartMs = millis();
    pairingPacketsSentOnChannel = 0;
    Serial.printf("[PAIRING] Csatorna pásztázás -> Ch %d\n", pairingChannel);
  }
}

// 9. Csatorna újrakeresési folyamat indítása
void startChannelReacquisition() {
  if (!isPaired || pairingActive || reacqActive) return;
  Serial.println("\n[REACQ] Kommunikációs hiba, mérő keresése az 1..13 csatornákon...");
  reacqActive = true;
  reacqChannel = 1;
  reacqStartMs = millis();
  reacqChannelStartMs = millis();
  lastReacqPacketMs = 0;
  reacqPacketsSent = 0;

  esp_wifi_set_channel(reacqChannel, WIFI_SECOND_CHAN_NONE);
  addPeer(targetAddress, reacqChannel);
}

// 9. Csatorna újrakeresési állapotgép
void handleReacquisitionStateMachine() {
  if (!reacqActive) return;

  if (millis() - reacqStartMs >= REACQ_TOTAL_TIMEOUT_MS) {
    Serial.println("[REACQ] Csatornakeresés időtúllépés. Visszaállás a mentett csatornára.");
    reacqActive = false;
    esp_wifi_set_channel(targetChannel, WIFI_SECOND_CHAN_NONE);
    addPeer(targetAddress, targetChannel);
    lastHeartbeatAckMs = millis();
    consecutiveSendFailures = 0;
    return;
  }

  // 'H' csomagok küldése 40 ms időközönként (Point 3)
  if (reacqPacketsSent < REACQ_PACKETS_PER_CHANNEL) {
    if (reacqPacketsSent == 0 || millis() - lastReacqPacketMs >= REACQ_PACKET_INTERVAL_MS) {
      sendEspNowCommand('H', targetAddress);
      lastReacqPacketMs = millis();
      reacqPacketsSent++;
    }
  }

  // Csatorna léptetés (150 ms csatornánként - Point 3)
  if (millis() - reacqChannelStartMs >= REACQ_CHANNEL_DWELL_MS) {
    reacqChannel++;
    if (reacqChannel > 13) {
      reacqChannel = 1;
    }
    esp_wifi_set_channel(reacqChannel, WIFI_SECOND_CHAN_NONE);
    addPeer(targetAddress, reacqChannel);
    reacqChannelStartMs = millis();
    reacqPacketsSent = 0;
  }
}

// 23. Párosítás elfelejtése (Point 1)
void forgetPairing() {
  pairingActive = false;
  reacqActive = false;
  pairTriggered = false;
  forgetTriggered = true;
  isVerified = false;

  backupIsPaired = false;
  memset(backupTargetAddress, 0xFF, 6);
  backupTargetChannel = 1;

  Serial.println("\n==========================================");
  Serial.println(">>> PÁROSÍTÁS TÖRLÉSE (FORGET PAIRING) <<<");
  Serial.println("==========================================");
  prefs.remove("targetMac");
  prefs.remove("targetCh");
  isPaired = false;
  targetChannel = 1;
  memset(targetAddress, 0xFF, 6);
  esp_wifi_set_channel(1, WIFI_SECOND_CHAN_NONE);
  addPeer(broadcastAddress, 0);
  Serial.println("Párosítás törölve. A távirányító ismét Unpaired / Broadcast módban van.");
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

// 11. ESP-NOW küldési visszajelzés callback diagnosztikához
#if defined(ESP_IDF_VERSION) && (ESP_IDF_VERSION >= ESP_IDF_VERSION_VAL(5, 0, 0))
void OnDataSent(const wifi_tx_info_t *info, esp_now_send_status_t status) {
  const uint8_t *dest = info ? info->des_addr : nullptr;
#else
void OnDataSent(const uint8_t *mac_addr, esp_now_send_status_t status) {
  const uint8_t *dest = mac_addr;
#endif
  if (status == ESP_NOW_SEND_SUCCESS) {
    lastSendSuccess = true;
    lastSuccessfulSendMs = millis();
    consecutiveSendFailures = 0;
    if (dest) {
      Serial.printf("[ESP-NOW] SEND OK -> %02X:%02X:%02X:%02X:%02X:%02X\n",
                    dest[0], dest[1], dest[2], dest[3], dest[4], dest[5]);
    } else {
      Serial.println("[ESP-NOW] SEND OK");
    }
  } else {
    lastSendSuccess = false;
    consecutiveSendFailures++;
    if (dest) {
      Serial.printf("[ESP-NOW] SEND FAIL -> %02X:%02X:%02X:%02X:%02X:%02X (Hibak: %d)\n",
                    dest[0], dest[1], dest[2], dest[3], dest[4], dest[5], consecutiveSendFailures);
    } else {
      Serial.printf("[ESP-NOW] SEND FAIL (Hibak: %d)\n", consecutiveSendFailures);
    }
  }
}

// 12. ESP-NOW fogadás callback (Párosítási válasz 'A', Heartbeat 'h', Handshake 'v')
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

  // 12. Párosítási nyugta ('A') fogadása CSAK aktív pairing scan esetén! (Point 4)
  if (resp == 'A') {
    if (!pairingActive || waitingForVerification) {
      Serial.println("[ESP-NOW] 'A' nyugta erkezett, de nincs aktiv parositasi kereses (figyelmen kivul hagyva).");
      return;
    }
    
    // 1. Állítsuk le a pairing scan-t és váltsunk handshake várakozásra
    waitingForVerification = true;
    handshakeStartMs = millis();

    // 2. Kérdezzük le a rádió tényleges aktuális csatornáját (Point 2)
    uint8_t foundChannel = 0;
    wifi_second_chan_t secondary;
    esp_wifi_get_channel(&foundChannel, &secondary);
    
    // Ideiglenes változókba mentés a véglegesítés előtt (Point 4)
    memcpy(tempTargetAddress, src_addr, 6);
    tempTargetChannel = foundChannel;

    Serial.printf("\n[PAIRING] 'A' nyugta erkezett! Cel MAC: %02X:%02X:%02X:%02X:%02X:%02X | Csatorna: %d\n",
                  tempTargetAddress[0], tempTargetAddress[1], tempTargetAddress[2],
                  tempTargetAddress[3], tempTargetAddress[4], tempTargetAddress[5], tempTargetChannel);

    // 3. Rádió beállítása erre a csatornára
    esp_wifi_set_channel(tempTargetChannel, WIFI_SECOND_CHAN_NONE);

    // 4. Peer hozzáadása az ideiglenes adatokkal
    addPeer(tempTargetAddress, tempTargetChannel);

    // 5. Ellenőrző Handshake küldése ('V')
    Serial.println("[ESP-NOW] Handshake megerosites kuldese ('V')...");
    sendEspNowCommand('V', tempTargetAddress);
    return;
  }

  // 25. Handshake megerősítés válasza a mérőtől ('v') (Point 4)
  if (resp == 'v') {
    if (waitingForVerification && memcmp(src_addr, tempTargetAddress, 6) == 0) {
      waitingForVerification = false;
      pairingActive = false;

      memcpy(targetAddress, tempTargetAddress, 6);
      targetChannel = tempTargetChannel;
      isPaired = true;
      isVerified = true;

      // Mentés NVS memóriába csak sikeres V -> v után (Point 4)
      prefs.putBytes("targetMac", targetAddress, 6);
      prefs.putUChar("targetCh", targetChannel);

      Serial.println("\n=======================================================");
      Serial.println(">>> PAIRING VERIFIED <<<");
      Serial.println(">>> PAIRING SAVED <<<");
      Serial.printf("🎉 SIKERES PÁROSÍTÁS! Cél műszer MAC: %02X:%02X:%02X:%02X:%02X:%02X | Csatorna: %d\n",
                    targetAddress[0], targetAddress[1], targetAddress[2],
                    targetAddress[3], targetAddress[4], targetAddress[5], targetChannel);
      Serial.println("=======================================================\n");

      lastHeartbeatMs = millis();
      lastHeartbeatAckMs = millis();
      consecutiveSendFailures = 0;
    }
    return;
  }

  // 10. Heartbeat nyugta a mérőtől ('h') (Point 2)
  if (resp == 'h') {
    if (reacqActive) {
      uint8_t newCh = 0;
      wifi_second_chan_t secondary;
      esp_wifi_get_channel(&newCh, &secondary);
      reacqActive = false;
      targetChannel = newCh;
      prefs.putUChar("targetCh", targetChannel);
      esp_wifi_set_channel(targetChannel, WIFI_SECOND_CHAN_NONE);
      addPeer(targetAddress, targetChannel);
      Serial.printf("🎉 [REACQ] Muszer megtalalva az uj csatornan: %d!\n", targetChannel);
    }
    lastHeartbeatAckMs = millis();
    consecutiveSendFailures = 0;
    return;
  }
}

// 14. Gombok kezelése és prioritások
void handleButtons() {
  bool currentStart = digitalRead(PIN_START);
  bool currentPause = digitalRead(PIN_PAUSE);
  bool currentStop  = digitalRead(PIN_STOP);

  // --- KIKAPCSOLÁS LOGIKA: START + STOP 3 másodpercig ---
  if (currentStart == LOW && currentStop == LOW && currentPause == HIGH) {
    if (sleepButtonsPressTime == 0) {
      sleepButtonsPressTime = millis();
    } else if (millis() - sleepButtonsPressTime >= HOLD_TIME_SLEEP) {
      goToSleep();
      sleepButtonsPressTime = 0;
    }
    return;
  } else {
    sleepButtonsPressTime = 0;
  }

  // --- PÁROSÍTÁS ÉS TÖRLÉS LOGIKA: PAUSE + STOP ---
  if (currentPause == LOW && currentStop == LOW && currentStart == HIGH) {
    if (pairButtonsPressTime == 0) {
      pairButtonsPressTime = millis();
      pairTriggered = false;
      forgetTriggered = false;
    } else {
      unsigned long heldMs = millis() - pairButtonsPressTime;
      if (heldMs >= HOLD_TIME_FORGET && !forgetTriggered) {
        forgetPairing();
        forgetTriggered = true;
      } else if (heldMs >= HOLD_TIME_PAIR && !pairTriggered && !forgetTriggered) {
        startPairing();
        pairTriggered = true;
      }
    }
    return;
  } else {
    pairButtonsPressTime = 0;
    pairTriggered = false;
    forgetTriggered = false;
  }

  // 6. Ha aktív párosítás vagy csatornaújrakeresés fut, ne generáljunk normál parancsokat
  if (pairingActive || reacqActive) {
    lastStartState = currentStart;
    lastPauseState = currentPause;
    lastStopState  = currentStop;
    return;
  }

  // --- START GOMB ---
  if (currentStart == LOW && lastStartState == HIGH && currentStop == HIGH && currentPause == HIGH) {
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
  if (currentPause == LOW && lastPauseState == HIGH && currentStop == HIGH && currentStart == HIGH) {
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

void setup() {
  Serial.begin(115200);
  delay(100);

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

  // 22. NVS konfiguráció betöltése és validáció
  prefs.begin("rc_cfg", false);
  uint8_t loadedMac[6];
  uint8_t loadedCh = prefs.getUChar("targetCh", 1);
  if (prefs.getBytes("targetMac", loadedMac, 6) == 6 && 
      !isBroadcast(loadedMac) && !isAllZero(loadedMac) && 
      loadedCh >= 1 && loadedCh <= 13) {
    memcpy(targetAddress, loadedMac, 6);
    targetChannel = loadedCh;
    isPaired = true;
    Serial.printf("Párosított célműszer betöltve: %02X:%02X:%02X:%02X:%02X:%02X (Csatorna: %d)\n",
                  targetAddress[0], targetAddress[1], targetAddress[2], 
                  targetAddress[3], targetAddress[4], targetAddress[5], targetChannel);
  } else {
    isPaired = false;
    targetChannel = 1;
    memset(targetAddress, 0xFF, 6);
    Serial.println("Nincs érvényes párosított célműszer (Broadcast / Unpaired módban indul).");
  }

  // WiFi indítása Station módban az ESP-NOW-hoz
  WiFi.mode(WIFI_STA);
  WiFi.disconnect();

  // Rádiócsatorna beállítása a mentett csatornára
  esp_wifi_set_channel(targetChannel, WIFI_SECOND_CHAN_NONE);

  // ESP-NOW inicializálása
  if (esp_now_init() != ESP_OK) {
    Serial.println("Hiba az ESP-NOW inicializálása során!");
    return;
  }

  // Callbackek regisztrálása
  esp_now_register_send_cb(OnDataSent);
  esp_now_register_recv_cb(OnDataRecv);

  // Peerek hozzáadása
  addPeer(broadcastAddress, 0);
  if (isPaired) {
    addPeer(targetAddress, targetChannel);
  }

  // 17. Csatorna logolása
  printCurrentChannel("Setup");
  Serial.println("Távirányító készenlétben.");
}

void loop() {
  // 1. Párosítási állapotgép futtatása
  handlePairingStateMachine();

  // 2. Csatorna újrakeresési állapotgép futtatása
  handleReacquisitionStateMachine();

  // 3. Életjel küldése (csak ha nincs aktív pairing vagy reacq - Point 6)
  if (!pairingActive && !reacqActive) {
    if (millis() - lastHeartbeatMs >= heartbeatInterval) {
      lastHeartbeatMs = millis();
      sendEspNowCommand('H'); // H = Heartbeat
    }

    // 4. Automatikus csatornakeresés triggerelése, ha megszakad a kapcsolat (Point 9)
    if (isPaired) {
      if (consecutiveSendFailures >= MAX_FAILURES_BEFORE_REACQ || 
          (lastHeartbeatAckMs > 0 && millis() - lastHeartbeatAckMs > HEARTBEAT_TIMEOUT_MS)) {
        startChannelReacquisition();
      }
    }
  }

  // 5. Gombok kezelése
  handleButtons();
}
