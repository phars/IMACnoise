// =====================================================================
// IMACnoise - Remote Control (ESP32-C3 SuperMini)
//
// Optimalizalt, megbizhato es energiatakarekos verzio:
// - 80 MHz CPU orajel (160 MHz helyett) -> Jelentos aramcsokkentes
// - Folyamatos 100% aktiv radio (WIFI_PS_NONE) az aktiv idoszakban -> 0 ms keses
// - Azonnali lefutó-él (falling edge) gombvezerles (0 ms reakcioido)
// - Automatikus inaktivitasi mely alvas (15 perc tetlenseg, kikapcsolt meronel 3 perc)
// - Gombnyomasra azonnali ebredes es parancskuldes
// - Kezi elaltatas: START + STOP gombok 3 mp-es nyomvatartasaval
// - Kezi csatornakereses: PAUSE + STOP gombok 3 mp-es nyomvatartasaval
// =====================================================================

#include <WiFi.h>
#include <esp_now.h>
#include <esp_wifi.h>
#include <esp_sleep.h>
#include <esp_idf_version.h>
#include <driver/gpio.h>
#include <Preferences.h>

Preferences prefs;

// ---------------------------------------------------------------------
// PIN KIOSZTAS (ESP32-C3 SuperMini RTC IO labak)
// ---------------------------------------------------------------------
// FIGYELEM (ESP32-C3): A Deep Sleep GPIO ebresztes a GPIO0..GPIO5 labakon
// mukodik megbizhatoan, es ezek nem utköznek a soros porttal (UART TX/RX).
// ---------------------------------------------------------------------
#define PIN_START 3   // Nyomogomb: Start (GPIO 3 / D3)
#define PIN_PAUSE 4   // Nyomogomb: Szunet (GPIO 4 / D4)
#define PIN_STOP  5   // Nyomogomb: Stop  (GPIO 5 / D5)

// ---------------------------------------------------------------------
// ESP-NOW cel es csatorna
// ---------------------------------------------------------------------
uint8_t broadcastAddress[6] = {0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF};
const uint8_t MAX_CHANNEL = 13;

uint8_t currentChannel = 1;   // A radio jelenlegi csatornaja
uint8_t lockedChannel  = 1;   // Az utolso csatorna, ahol valaszt kaptunk

// ---------------------------------------------------------------------
// Link allapot es idozitesek
// ---------------------------------------------------------------------
volatile bool ackFlag = false;             // A callback ezt allitja 'h' vetelekor
volatile unsigned long lastAckMs = 0;      // Utolso 'h' nyugta ideje
unsigned long lastHeartbeatMs = 0;
const unsigned long HEARTBEAT_INTERVAL_MS = 3000;  // Eletjel 3 mp-enkent
const unsigned long LINK_TIMEOUT_MS = 8000;        // 8 mp valasz nelkul -> kereses

bool linkWasOk = false;

// ---------------------------------------------------------------------
// Automatikus alvas (Inactivity Deep Sleep) idozitesek
// ---------------------------------------------------------------------
unsigned long lastActivityMs = 0;
const unsigned long AUTO_SLEEP_IDLE_MS = 15 * 60 * 1000UL;   // 15 perc tetlenseg kapcsolat mellett -> alvas
const unsigned long AUTO_SLEEP_NO_LINK_MS = 3 * 60 * 1000UL; // 3 perc sikertelen kereses utan -> alvas

// ---------------------------------------------------------------------
// Csatornakereses (SEEK)
// ---------------------------------------------------------------------
bool seekActive = false;
bool seekInBackoff = false;
int seekSweepCount = 0;
uint8_t seekChannel = 1;
unsigned long seekChannelStartMs = 0;
unsigned long seekBackoffStartMs = 0;
unsigned long lastSeekPacketMs = 0;
int seekPacketsOnChannel = 0;

const unsigned long SEEK_CHANNEL_DWELL_MS = 100;   // 100 ms csatornankent
const unsigned long SEEK_PACKET_INTERVAL_MS = 30;  // 30 ms csomagkozonkent
const int SEEK_PACKETS_PER_CHANNEL = 2;
const int SEEK_SWEEPS_BEFORE_BACKOFF = 3;          // 3 teljes pasztazas utan rovid pihenes
const unsigned long SEEK_BACKOFF_MS = 3000;        // 3 mp energiatakarekos pihenes ha a mero ki van kapcsolva

// ---------------------------------------------------------------------
// Parancs kezeles
// ---------------------------------------------------------------------
char pendingCmd = 0;
uint8_t pendingSeq = 0;
unsigned long pendingCmdMs = 0;
const unsigned long PENDING_CMD_VALID_MS = 5000;   // 5 mp-ig ervenyes a varolistas parancs

const int CMD_REPEAT_COUNT = 3;
const unsigned long CMD_REPEAT_GAP_MS = 15;
uint8_t cmdSeq = 0;

// ---------------------------------------------------------------------
// Gombkezeles valtozok
// ---------------------------------------------------------------------
bool lastStartState = HIGH;
bool lastPauseState = HIGH;
bool lastStopState  = HIGH;

unsigned long lastStartCmdMs = 0;
unsigned long lastPauseCmdMs = 0;
unsigned long lastStopCmdMs  = 0;
const unsigned long BUTTON_COOLDOWN_MS = 200; // Prellvedelem ujabb gombnyomas elott

unsigned long sleepButtonsPressTime = 0; // START + STOP -> alvas
unsigned long seekButtonsPressTime  = 0; // PAUSE + STOP -> kenyszeritett kereses
const unsigned long HOLD_TIME_SLEEP = 3000;
const unsigned long HOLD_TIME_SEEK  = 3000;
bool seekTriggeredByButtons = false;

// =====================================================================
// Segedfunkciok
// =====================================================================

void resetActivityTimer() {
  lastActivityMs = millis();
}

void readCurrentChannel() {
  uint8_t primary = 0;
  wifi_second_chan_t secondary;
  if (esp_wifi_get_channel(&primary, &secondary) == ESP_OK && primary >= 1 && primary <= MAX_CHANNEL) {
    currentChannel = primary;
  }
}

bool setRadioChannel(uint8_t ch) {
  if (ch < 1 || ch > MAX_CHANNEL) return false;
  esp_err_t err = esp_wifi_set_channel(ch, WIFI_SECOND_CHAN_NONE);
  if (err != ESP_OK) {
    Serial.printf("[LINK] Csatorna beallitas HIBA (Ch %d): 0x%X\n", ch, err);
    return false;
  }
  currentChannel = ch;
  return true;
}

bool ensureBroadcastPeer() {
  if (esp_now_is_peer_exist(broadcastAddress)) return true;

  esp_now_peer_info_t peerInfo = {};
  memcpy(peerInfo.peer_addr, broadcastAddress, 6);
  peerInfo.channel = 0;
  peerInfo.encrypt = false;

  esp_err_t err = esp_now_add_peer(&peerInfo);
  if (err == ESP_OK) {
    Serial.println("[ESP-NOW] Broadcast peer kesz.");
    return true;
  }
  Serial.printf("[ESP-NOW] Broadcast peer HIBA: 0x%X\n", err);
  return false;
}

esp_err_t sendPacket(char cmd, uint8_t seq) {
  uint8_t payload[2] = { (uint8_t)cmd, seq };
  esp_err_t result = esp_now_send(broadcastAddress, payload, sizeof(payload));
  if (result != ESP_OK) {
    Serial.printf("[ESP-NOW] Kuldesi hiba: %c (0x%X)\n", cmd, result);
  }
  return result;
}

void sendCommandWithSeq(char cmd, uint8_t seq) {
  Serial.printf("[CMD] %c kikuldese (seq=%u, Ch: %d, %dx)\n", cmd, seq, currentChannel, CMD_REPEAT_COUNT);
  for (int i = 0; i < CMD_REPEAT_COUNT; i++) {
    sendPacket(cmd, seq);
    if (i < CMD_REPEAT_COUNT - 1) delay(CMD_REPEAT_GAP_MS);
  }
}

uint8_t nextSeq() {
  cmdSeq++;
  if (cmdSeq == 0) cmdSeq = 1;
  return cmdSeq;
}

void dispatchCommand(char cmd) {
  resetActivityTimer();
  uint8_t seq = nextSeq();
  sendCommandWithSeq(cmd, seq);

  bool linkOk = (lastAckMs > 0) && (millis() - lastAckMs < LINK_TIMEOUT_MS);
  if (!linkOk) {
    pendingCmd = cmd;
    pendingSeq = seq;
    pendingCmdMs = millis();
    Serial.printf("[CMD] %c varolistara kerult (nincs megerositett link)\n", cmd);
  }
}

void flushPendingCommand() {
  if (pendingCmd == 0) return;

  char cmd = pendingCmd;
  uint8_t seq = pendingSeq;
  unsigned long queuedMs = pendingCmdMs;
  pendingCmd = 0;

  if (millis() - queuedMs > PENDING_CMD_VALID_MS) {
    Serial.printf("[CMD] Varolistas parancs elavult, eldobva: %c\n", cmd);
    return;
  }

  Serial.printf("[CMD] Varolistas parancs kikuldese a lezart csatornan: %c\n", cmd);
  sendCommandWithSeq(cmd, seq);
}

// =====================================================================
// Csatornakereses
// =====================================================================

void startSeek(const char *reason) {
  if (seekActive) return;
  Serial.printf("\n[LINK] Csatornakereses INDUL (%s). Pasztazas: 1..%d\n", reason, MAX_CHANNEL);
  seekActive = true;
  seekInBackoff = false;
  seekSweepCount = 0;
  seekChannel = 1;
  seekChannelStartMs = millis();
  lastSeekPacketMs = 0;
  seekPacketsOnChannel = 0;
  setRadioChannel(seekChannel);
}

void handleSeek() {
  if (!seekActive) return;

  if (seekInBackoff) {
    if (millis() - seekBackoffStartMs < SEEK_BACKOFF_MS) {
      return;
    }
    seekInBackoff = false;
    Serial.println("[LINK] SEEK ujrainditasa pihenes utan...");
    seekChannelStartMs = millis();
    seekPacketsOnChannel = 0;
    setRadioChannel(seekChannel);
  }

  if (seekPacketsOnChannel < SEEK_PACKETS_PER_CHANNEL) {
    if (seekPacketsOnChannel == 0 || millis() - lastSeekPacketMs >= SEEK_PACKET_INTERVAL_MS) {
      sendPacket('H', 0);
      lastSeekPacketMs = millis();
      seekPacketsOnChannel++;
    }
  }

  if (millis() - seekChannelStartMs >= SEEK_CHANNEL_DWELL_MS) {
    seekChannel++;
    if (seekChannel > MAX_CHANNEL) {
      seekChannel = 1;
      seekSweepCount++;
      Serial.printf("[LINK] SEEK: %d. teljes pasztazas kesz.\n", seekSweepCount);
      if (seekSweepCount >= SEEK_SWEEPS_BEFORE_BACKOFF) {
        seekInBackoff = true;
        seekBackoffStartMs = millis();
        seekSweepCount = 0;
        Serial.printf("[LINK] SEEK pihenes (%lu mp) az akkukimelesert...\n", SEEK_BACKOFF_MS / 1000);
        return;
      }
    }
    setRadioChannel(seekChannel);
    seekChannelStartMs = millis();
    seekPacketsOnChannel = 0;
  }
}

void processAck() {
  bool wasSeeking = seekActive;
  seekActive = false;
  seekInBackoff = false;
  seekSweepCount = 0;
  readCurrentChannel();

  if (wasSeeking || currentChannel != lockedChannel) {
    lockedChannel = currentChannel;
    if (prefs.getUChar("chan", 0) != lockedChannel) {
      prefs.putUChar("chan", lockedChannel);
    }
    Serial.printf("\n[LINK] LOCKED Ch: %d  (meroegyseg megtalalva)\n", lockedChannel);
  }

  flushPendingCommand();
}

// =====================================================================
// ESP-NOW callback
// =====================================================================

#if defined(ESP_IDF_VERSION) && (ESP_IDF_VERSION >= ESP_IDF_VERSION_VAL(5, 0, 0))
void OnDataRecv(const esp_now_recv_info_t *recv_info, const uint8_t *data, int len) {
  if (len < 1 || recv_info == nullptr) return;
#else
void OnDataRecv(const uint8_t *mac_addr, const uint8_t *data, int len) {
  if (len < 1) return;
#endif

  if ((char)data[0] == 'h') {
    lastAckMs = millis();
    ackFlag = true;
  }
}

// =====================================================================
// Energiatakarekos Alvas (Deep Sleep)
// =====================================================================

void goToSleep() {
  Serial.println("\n>>> MELY ALVAS (DEEP SLEEP) INDUL <<<");

  sendCommandWithSeq('O', nextSeq());   // Offline jelzese a meroegysegnek
  delay(30);
  Serial.flush();

  esp_now_deinit();
  esp_wifi_stop();

  uint64_t mask = (1ULL << PIN_START) | (1ULL << PIN_PAUSE) | (1ULL << PIN_STOP);

#if defined(CONFIG_IDF_TARGET_ESP32C3) || defined(CONFIG_IDF_TARGET_ESP32C6)
  gpio_pullup_en((gpio_num_t)PIN_START);
  gpio_pullup_en((gpio_num_t)PIN_PAUSE);
  gpio_pullup_en((gpio_num_t)PIN_STOP);
  esp_deep_sleep_enable_gpio_wakeup(mask, ESP_GPIO_WAKEUP_GPIO_LOW);
#else
  esp_sleep_enable_ext1_wakeup(mask, ESP_EXT1_WAKEUP_ANY_LOW);
#endif

  Serial.println("[SLEEP] RTC Deep Sleep indul (ebredes barmelyik gombnyomasra)...");
  delay(20);
  esp_deep_sleep_start();
}

void checkAutoSleep(bool linkOk) {
  unsigned long now = millis();
  unsigned long timeout = linkOk ? AUTO_SLEEP_IDLE_MS : AUTO_SLEEP_NO_LINK_MS;

  if (now - lastActivityMs >= timeout) {
    Serial.printf("[SLEEP] Inaktivitas (%lu mp) -> Automatikus mely alvas...\n", (now - lastActivityMs) / 1000);
    goToSleep();
  }
}

// =====================================================================
// Gombkezeles (Azonnali elerzekeles, 0 ms reakcioido)
// =====================================================================

void handleButtons() {
  bool curStart = digitalRead(PIN_START);
  bool curPause = digitalRead(PIN_PAUSE);
  bool curStop  = digitalRead(PIN_STOP);

  unsigned long now = millis();

  // Barmely gomb aktiv -> inaktivitas idozito visszaallitasa
  if (curStart == LOW || curPause == LOW || curStop == LOW) {
    resetActivityTimer();
  }

  // --- Kombinacio 1: START + STOP 3 mp nyomvatartas -> Alvasba kuldes ---
  if (curStart == LOW && curStop == LOW && curPause == HIGH) {
    if (sleepButtonsPressTime == 0) {
      sleepButtonsPressTime = now;
    } else if (now - sleepButtonsPressTime >= HOLD_TIME_SLEEP) {
      sleepButtonsPressTime = 0;
      goToSleep();
      return;
    }
    seekButtonsPressTime = 0;
    lastStartState = curStart;
    lastStopState = curStop;
    return;
  }
  sleepButtonsPressTime = 0;

  // --- Kombinacio 2: PAUSE + STOP 3 mp nyomvatartas -> Kenyszeritett kereses ---
  if (curPause == LOW && curStop == LOW && curStart == HIGH) {
    if (seekButtonsPressTime == 0) {
      seekButtonsPressTime = now;
      seekTriggeredByButtons = false;
    } else if (!seekTriggeredByButtons && now - seekButtonsPressTime >= HOLD_TIME_SEEK) {
      seekTriggeredByButtons = true;
      lastAckMs = 0;
      linkWasOk = false;
      startSeek("kezi kereses: PAUSE+STOP");
    }
    lastPauseState = curPause;
    lastStopState = curStop;
    return;
  }
  seekButtonsPressTime = 0;
  seekTriggeredByButtons = false;

  // --- START gomb lenyomas (Lehuzo el azonnali feldolgozasa) ---
  if (curStart == LOW && lastStartState == HIGH && curPause == HIGH && curStop == HIGH) {
    if (now - lastStartCmdMs > BUTTON_COOLDOWN_MS) {
      lastStartCmdMs = now;
      Serial.println("[GOMB] START");
      dispatchCommand('S');
    }
  }
  lastStartState = curStart;

  // --- STOP gomb lenyomas (Lehuzo el azonnali feldolgozasa) ---
  if (curStop == LOW && lastStopState == HIGH && curStart == HIGH && curPause == HIGH) {
    if (now - lastStopCmdMs > BUTTON_COOLDOWN_MS) {
      lastStopCmdMs = now;
      Serial.println("[GOMB] STOP");
      dispatchCommand('E');
    }
  }
  lastStopState = curStop;

  // --- PAUSE gomb lenyomas (Lehuzo el azonnali feldolgozasa) ---
  if (curPause == LOW && lastPauseState == HIGH && curStart == HIGH && curStop == HIGH) {
    if (now - lastPauseCmdMs > BUTTON_COOLDOWN_MS) {
      lastPauseCmdMs = now;
      Serial.println("[GOMB] SZUNET");
      dispatchCommand('P');
    }
  }
  lastPauseState = curPause;
}

// =====================================================================
// Setup / loop
// =====================================================================

void setup() {
  // Fogyasztascsokkentes: CPU orajel 80 MHz (160 MHz helyett)
  setCpuFrequencyMhz(80);

  Serial.begin(115200);
  delay(50);

  pinMode(PIN_START, INPUT_PULLUP);
  pinMode(PIN_PAUSE, INPUT_PULLUP);
  pinMode(PIN_STOP,  INPUT_PULLUP);

  lastStartState = digitalRead(PIN_START);
  lastPauseState = digitalRead(PIN_PAUSE);
  lastStopState  = digitalRead(PIN_STOP);

  esp_sleep_wakeup_cause_t wakeup_reason = esp_sleep_get_wakeup_cause();
  bool wokeFromSleep = (wakeup_reason == ESP_SLEEP_WAKEUP_GPIO ||
                        wakeup_reason == ESP_SLEEP_WAKEUP_EXT1 ||
                        wakeup_reason == ESP_SLEEP_WAKEUP_EXT0);

  char wakeCmd = 0;
  if (wokeFromSleep) {
    if (lastStartState == LOW) wakeCmd = 'S';
    else if (lastStopState == LOW) wakeCmd = 'E';
    else if (lastPauseState == LOW) wakeCmd = 'P';
  }

  Serial.println();
  Serial.println("==========================================");
  Serial.println("  IMACnoise Remote Control (Gyors & Low Power)");
  Serial.printf("  Pinek: START=%d PAUSE=%d STOP=%d\n", PIN_START, PIN_PAUSE, PIN_STOP);
  Serial.printf("  CPU: %u MHz\n", getCpuFrequencyMhz());
  Serial.println("==========================================");

  // Mentett csatorna betoltese
  prefs.begin("rc_cfg", false);
  uint8_t savedCh = prefs.getUChar("chan", 1);
  if (savedCh < 1 || savedCh > MAX_CHANNEL) savedCh = 1;
  lockedChannel = savedCh;
  Serial.printf("Mentett csatorna: %d\n", lockedChannel);

  // WiFi inditasa Station modban az ESP-NOW-hoz
  WiFi.mode(WIFI_STA);
  WiFi.disconnect();

  // Radio vetel azonnali es megbizhato mukodesehez a Modem Sleep kikapcsolva marad
  WiFi.setSleep(false);
  esp_wifi_set_ps(WIFI_PS_NONE);

  setRadioChannel(lockedChannel);

  if (esp_now_init() != ESP_OK) {
    Serial.println("Hiba az ESP-NOW inicializalasa soran!");
    return;
  }
  esp_now_register_recv_cb(OnDataRecv);
  ensureBroadcastPeer();

  readCurrentChannel();
  Serial.printf("[LINK] Indulasi csatorna: %d\n", currentChannel);

  resetActivityTimer();

  // Ha gombnyomasra ebredtunk fel, azonnal kikuldjuk a parancsot!
  if (wakeCmd != 0) {
    Serial.printf("[WAKE] Ebredesi parancs azonnal kikuldve: %c\n", wakeCmd);
    dispatchCommand(wakeCmd);
  }

  // Kereses inditasa
  lastAckMs = 0;
  startSeek("indulas");

  Serial.println("Taviranyito kesz.");
}

void loop() {
  // 1. Gombok azonnali lekezelese (0 ms reakcioido)
  handleButtons();

  // 2. Beerkezett nyugta feldolgozasa
  if (ackFlag) {
    ackFlag = false;
    processAck();
  }

  // 3. Csatornakereses (ha folyamatban van)
  handleSeek();

  bool linkOk = (lastAckMs > 0) && (millis() - lastAckMs < LINK_TIMEOUT_MS);

  // 4. Link allapot naplozasa es kereses inditasa
  if (!linkOk) {
    if (linkWasOk) {
      Serial.println("\n[LINK] LOST - a meroegyseg nem valaszol.");
      linkWasOk = false;
    }
    startSeek("nincs eletjel nyugta");
  } else if (!linkWasOk) {
    Serial.printf("[LINK] OK (Ch: %d)\n", lockedChannel);
    linkWasOk = true;
  }

  // 5. Eletjel a lezart csatornan (kereses kozben a handleSeek kuld)
  if (!seekActive && millis() - lastHeartbeatMs >= HEARTBEAT_INTERVAL_MS) {
    lastHeartbeatMs = millis();
    sendPacket('H', 0);
  }

  // 6. Elavult varolistas parancs eldobasa
  if (pendingCmd != 0 && millis() - pendingCmdMs > PENDING_CMD_VALID_MS) {
    Serial.printf("[CMD] Varolistas parancs elavult, eldobva: %c\n", pendingCmd);
    pendingCmd = 0;
  }

  // 7. Automatikus alvas (inaktivitas eseten)
  checkAutoSleep(linkOk);

  // 8. Rovid idle idores a CPU terheles csokkentesere
  delay(5);
}
