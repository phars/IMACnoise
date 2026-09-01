// =====================================================================
// IMACnoise - Remote Control (ESP32-C3 SuperMini)
//
// Egyszerusitett valtozat: NINCS parositas (pairing/handshake).
// A taviranyito minden parancsot BROADCAST-ban kuld, es csak azt kell
// megtalalnia, hogy a merőegyseg radioja melyik csatornan van.
//
// Miert nincs parositas?
//   Amig egyetlen merőegyseg van, a parositas csak hibalehetoseg. A regi
//   'B'/'A'/'V'/'v' handshake tobb versenyhelyzetet tartalmazott, ezert
//   kikerult. Ha kesobb tobb merőegyseg lesz, ide kell visszatenni.
//
// Protokoll (2 bajt: {cmd, seq})
//   Taviranyito -> broadcast:  'H' eletjel, 'S' start, 'E' stop,
//                              'P' szunet-toggle, 'O' offline (alvas)
//   Merőegyseg  -> taviranyito: 'h' eletjel nyugta
//
// A seq bajt azert kell, mert broadcastnal nincs link-szintu ujrakuldes,
// ezert minden parancsot 3x kuldunk ki. A merőegyseg a seq alapjan szuri
// a duplikatumokat - kulonben a 'P' toggle 3x billenne.
//
// Fontos elv: az ESP-NOW recv callback a WiFi taszkban fut, ezert ott
// SEMMILYEN blokkolo muvelet (delay, NVS iras, kuldes) nem lehet - csak
// flag-et allitunk, a munka a loop()-ban tortenik.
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
// PIN kiosztas
// ---------------------------------------------------------------------
// FIGYELEM (ESP32-C3): a deep sleep GPIO ebresztes CSAK a GPIO0..GPIO5
// (RTC IO) labakon mukodik, tovabba a GPIO21 az UART0 TX, a GPIO9 pedig
// BOOT strapping pin. Ezert a javasolt kiosztas 3/4/5.
// A regi (problemas) kiosztas: START=9, PAUSE=10, STOP=21
#define PIN_START 3   // Nyomogomb: Start
#define PIN_PAUSE 4   // Nyomogomb: Szunet
#define PIN_STOP  5   // Nyomogomb: Stop

// ---------------------------------------------------------------------
// ESP-NOW cel es csatorna
// ---------------------------------------------------------------------
uint8_t broadcastAddress[6] = {0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF};
const uint8_t MAX_CHANNEL = 13;

uint8_t currentChannel = 1;   // A radio jelenlegi csatornaja
uint8_t lockedChannel  = 1;   // Az utolso csatorna, ahol valaszt kaptunk

// ---------------------------------------------------------------------
// Link allapot
// ---------------------------------------------------------------------
volatile bool ackFlag = false;             // A callback ezt allitja 'h' vetelekor
volatile unsigned long lastAckMs = 0;      // Utolso 'h' nyugta ideje
unsigned long lastHeartbeatMs = 0;
const unsigned long HEARTBEAT_INTERVAL_MS = 3000;  // Eletjel 3 mp-enkent
const unsigned long LINK_TIMEOUT_MS = 8000;        // 8 mp valasz nelkul -> kereses

bool linkWasOk = false;   // Elozo ciklus link allapota (naplozashoz)

// ---------------------------------------------------------------------
// Csatornakereses (SEEK) - ez valtja a regi pairing + reacq allapotgepet
// ---------------------------------------------------------------------
bool seekActive = false;
uint8_t seekChannel = 1;
unsigned long seekChannelStartMs = 0;
unsigned long lastSeekPacketMs = 0;
int seekPacketsOnChannel = 0;
const unsigned long SEEK_CHANNEL_DWELL_MS = 120;   // 120 ms csatornankent
const unsigned long SEEK_PACKET_INTERVAL_MS = 35;  // 35 ms csomagkozonkent
const int SEEK_PACKETS_PER_CHANNEL = 2;

// ---------------------------------------------------------------------
// Parancs sorbaallitas: ha kereses kozben nyomnak gombot, a parancs nem
// veszik el, hanem a csatorna lezarasa utan ujra kimegy - UGYANAZZAL a
// seq-el, igy ha az elso proba mar atment, a merőegyseg duplikatumkent
// eldobja. (Ezert kell a mero oldalan >= 3 mp-es dedup ablak.)
// ---------------------------------------------------------------------
char pendingCmd = 0;
uint8_t pendingSeq = 0;
unsigned long pendingCmdMs = 0;
const unsigned long PENDING_CMD_VALID_MS = 3000;

// Parancs ismetles broadcast eseten
const int CMD_REPEAT_COUNT = 3;
const unsigned long CMD_REPEAT_GAP_MS = 30;
uint8_t cmdSeq = 0;

// ---------------------------------------------------------------------
// Gombkezeles (nem blokkolo debounce)
// ---------------------------------------------------------------------
struct Button {
  uint8_t pin;
  bool stableState;        // Utolso stabil allapot (HIGH = elengedve)
  bool lastRawState;
  unsigned long lastChangeMs;
  bool pressedEdge;        // Ebben a ciklusban tortent-e lenyomas
};

Button btnStart = { PIN_START, HIGH, HIGH, 0, false };
Button btnPause = { PIN_PAUSE, HIGH, HIGH, 0, false };
Button btnStop  = { PIN_STOP,  HIGH, HIGH, 0, false };

const unsigned long DEBOUNCE_MS = 40;

// Hosszu gombnyomas idozitok
unsigned long sleepButtonsPressTime = 0;  // START + STOP -> alvas
unsigned long seekButtonsPressTime  = 0;  // PAUSE + STOP -> kenyszeritett kereses
const unsigned long HOLD_TIME_SLEEP = 3000;
const unsigned long HOLD_TIME_SEEK  = 3000;
bool seekTriggeredByButtons = false;

// =====================================================================
// Segedfunkciok
// =====================================================================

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

// A broadcast peer csatornaja 0 = "mindig az aktualis radio csatorna",
// igy csatornavaltas utan nem kell ujra regisztralni.
bool ensureBroadcastPeer() {
  if (esp_now_is_peer_exist(broadcastAddress)) return true;

  esp_now_peer_info_t peerInfo = {};
  memcpy(peerInfo.peer_addr, broadcastAddress, 6);
  peerInfo.channel = 0;
  peerInfo.encrypt = false;

  esp_err_t err = esp_now_add_peer(&peerInfo);
  if (err == ESP_OK) {
    Serial.println("[ESP-NOW] Broadcast peer hozzaadva.");
    return true;
  }
  Serial.printf("[ESP-NOW] Broadcast peer hozzaadas HIBA: 0x%X\n", err);
  return false;
}

// Egyszeri csomagkuldes. A seq-et a hivo adja meg, hogy az ismetlesek
// ugyanazt a sorszamot hasznaljak.
esp_err_t sendPacket(char cmd, uint8_t seq) {
  uint8_t payload[2] = { (uint8_t)cmd, seq };
  esp_err_t result = esp_now_send(broadcastAddress, payload, sizeof(payload));
  if (result != ESP_OK) {
    Serial.printf("[ESP-NOW] Kuldesi hiba: %c (0x%X)\n", cmd, result);
  }
  return result;
}

// Parancs kikuldese CMD_REPEAT_COUNT-szor, adott sorszammal.
// Csak a loop()-bol hivhato (blokkolo delay-t tartalmaz)!
void sendCommandWithSeq(char cmd, uint8_t seq) {
  Serial.printf("[CMD] %c kikuldese (seq=%u, Ch: %d, %dx)\n", cmd, seq, currentChannel, CMD_REPEAT_COUNT);
  for (int i = 0; i < CMD_REPEAT_COUNT; i++) {
    sendPacket(cmd, seq);
    if (i < CMD_REPEAT_COUNT - 1) delay(CMD_REPEAT_GAP_MS);
  }
}

uint8_t nextSeq() {
  cmdSeq++;
  if (cmdSeq == 0) cmdSeq = 1;   // A 0-t az eletjel hasznalja, azt kerüljük
  return cmdSeq;
}

// Gombnyomas feldolgozasa. Ha nincs link, a parancs varolistara is kerul,
// hogy a csatorna lezarasa utan ujra kimenjen - ugyanazzal a seq-el.
void dispatchCommand(char cmd) {
  uint8_t seq = nextSeq();
  bool linkOk = (lastAckMs > 0) && (millis() - lastAckMs < LINK_TIMEOUT_MS);

  sendCommandWithSeq(cmd, seq);

  if (!linkOk) {
    pendingCmd = cmd;
    pendingSeq = seq;
    pendingCmdMs = millis();
    Serial.printf("[CMD] %c varolistara kerult (nincs link, kereses folyamatban)\n", cmd);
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

  Serial.printf("[CMD] Varolistas parancs ujrakuldese a lezart csatornan: %c\n", cmd);
  sendCommandWithSeq(cmd, seq);
}

// =====================================================================
// Csatornakereses
// =====================================================================

void startSeek(const char *reason) {
  if (seekActive) return;
  Serial.printf("\n[LINK] Csatornakereses INDUL (%s). Pasztazas: 1..%d\n", reason, MAX_CHANNEL);
  seekActive = true;
  seekChannel = 1;
  seekChannelStartMs = millis();
  lastSeekPacketMs = 0;
  seekPacketsOnChannel = 0;
  setRadioChannel(seekChannel);
}

void handleSeek() {
  if (!seekActive) return;

  // Csomagkuldes az aktualis csatornan
  if (seekPacketsOnChannel < SEEK_PACKETS_PER_CHANNEL) {
    if (seekPacketsOnChannel == 0 || millis() - lastSeekPacketMs >= SEEK_PACKET_INTERVAL_MS) {
      sendPacket('H', 0);
      lastSeekPacketMs = millis();
      seekPacketsOnChannel++;
    }
  }

  // Csatorna lepetes
  if (millis() - seekChannelStartMs >= SEEK_CHANNEL_DWELL_MS) {
    seekChannel++;
    if (seekChannel > MAX_CHANNEL) {
      seekChannel = 1;
      Serial.println("[LINK] SEEK: teljes pasztazas kesz, ujra 1-tol.");
    }
    setRadioChannel(seekChannel);
    seekChannelStartMs = millis();
    seekPacketsOnChannel = 0;
  }
}

// 'h' nyugta feldolgozasa - a loop()-bol hivva (NVS iras es kuldes van benne)
void processAck() {
  bool wasSeeking = seekActive;
  seekActive = false;
  readCurrentChannel();

  if (wasSeeking || currentChannel != lockedChannel) {
    lockedChannel = currentChannel;
    // Csak a csatornaszamot mentjuk (nincs MAC, nincs parositas).
    if (prefs.getUChar("chan", 0) != lockedChannel) {
      prefs.putUChar("chan", lockedChannel);
    }
    Serial.printf("\n[LINK] LOCKED Ch: %d  (merőegyseg megtalalva)\n", lockedChannel);
  }

  flushPendingCommand();
}

// =====================================================================
// ESP-NOW callback - CSAK flag allitas, semmi blokkolo muvelet!
// =====================================================================

#if defined(ESP_IDF_VERSION) && (ESP_IDF_VERSION >= ESP_IDF_VERSION_VAL(5, 0, 0))
void OnDataRecv(const esp_now_recv_info_t *recv_info, const uint8_t *data, int len) {
  if (len < 1 || recv_info == nullptr) return;
#else
void OnDataRecv(const uint8_t *mac_addr, const uint8_t *data, int len) {
  if (len < 1) return;
#endif

  // Eletjel nyugta a merőegysegtol
  if ((char)data[0] == 'h') {
    lastAckMs = millis();
    ackFlag = true;
  }
}

// =====================================================================
// Deep sleep
// =====================================================================

void goToSleep() {
  Serial.println("\n>>> MELY ALVAS KERES (START + STOP) <<<");

  uint64_t mask = (1ULL << PIN_START) | (1ULL << PIN_PAUSE) | (1ULL << PIN_STOP);
  esp_err_t wakeErr;

#if defined(CONFIG_IDF_TARGET_ESP32C3) || defined(CONFIG_IDF_TARGET_ESP32C6) || \
    defined(CONFIG_IDF_TARGET_ESP32C2) || defined(CONFIG_IDF_TARGET_ESP32H2)
  // C3/C6/C2/H2: az ebresztes csak RTC IO-n (C3-on GPIO0..GPIO5) mukodik.
  // A pull-up-ot alvas alatt is tartani kell, kulonben a pin lebeg.
  gpio_pullup_en((gpio_num_t)PIN_START);
  gpio_pullup_en((gpio_num_t)PIN_PAUSE);
  gpio_pullup_en((gpio_num_t)PIN_STOP);
  wakeErr = esp_deep_sleep_enable_gpio_wakeup(mask, ESP_GPIO_WAKEUP_GPIO_LOW);
#else
  // Klasszikus ESP32 / S2 / S3: ext1 wakeup
  wakeErr = esp_sleep_enable_ext1_wakeup(mask, ESP_EXT1_WAKEUP_ANY_LOW);
#endif

  // Ha az ebresztes nem konfiguralhato (pl. nem RTC pin), NEM alszunk el,
  // kulonben a taviranyito csak aramtalanitassal hozhato vissza.
  if (wakeErr != ESP_OK) {
    Serial.printf("[SLEEP] GPIO wakeup nem tamogatott ezen a pinen (0x%X) - alvas kihagyva.\n", wakeErr);
    Serial.println("[SLEEP] ESP32-C3-on a gomboknak GPIO0..GPIO5 kozott kell lenniuk.");
    return;
  }

  Serial.println("[SLEEP] Ebresztes konfiguralva, elalvas...");
  sendCommandWithSeq('O', nextSeq());   // Offline jelzese a merőegysegnek
  delay(50);
  Serial.flush();
  esp_deep_sleep_start();
}

// =====================================================================
// Gombkezeles
// =====================================================================

// Nem blokkolo debounce. Frissiti a stabil allapotot, es beallitja a
// pressedEdge-et, ha ebben a ciklusban tortent lenyomas.
void updateButton(Button &b) {
  b.pressedEdge = false;
  bool raw = digitalRead(b.pin);

  if (raw != b.lastRawState) {
    b.lastRawState = raw;
    b.lastChangeMs = millis();
    return;
  }

  if (millis() - b.lastChangeMs < DEBOUNCE_MS) return;

  if (raw != b.stableState) {
    b.stableState = raw;
    if (raw == LOW) b.pressedEdge = true;   // Lenyomas ele
  }
}

void handleButtons() {
  updateButton(btnStart);
  updateButton(btnPause);
  updateButton(btnStop);

  bool sDown = (btnStart.stableState == LOW);
  bool pDown = (btnPause.stableState == LOW);
  bool eDown = (btnStop.stableState  == LOW);

  // --- START + STOP 3 mp -> mely alvas ---
  if (sDown && eDown && !pDown) {
    if (sleepButtonsPressTime == 0) {
      sleepButtonsPressTime = millis();
    } else if (millis() - sleepButtonsPressTime >= HOLD_TIME_SLEEP) {
      sleepButtonsPressTime = 0;
      goToSleep();
    }
    seekButtonsPressTime = 0;
    return;   // Kombinacio alatt nincs egyedi parancs
  }
  sleepButtonsPressTime = 0;

  // --- PAUSE + STOP 3 mp -> kenyszeritett csatornakereses ---
  if (pDown && eDown && !sDown) {
    if (seekButtonsPressTime == 0) {
      seekButtonsPressTime = millis();
      seekTriggeredByButtons = false;
    } else if (!seekTriggeredByButtons && millis() - seekButtonsPressTime >= HOLD_TIME_SEEK) {
      seekTriggeredByButtons = true;
      lastAckMs = 0;
      linkWasOk = false;
      startSeek("kezi kereses: PAUSE+STOP");
    }
    return;
  }
  seekButtonsPressTime = 0;
  seekTriggeredByButtons = false;

  // --- Egyedi gombok (csak ha a tobbi el van engedve) ---
  if (btnStart.pressedEdge && !pDown && !eDown) {
    Serial.println("[GOMB] START");
    dispatchCommand('S');
  }

  if (btnStop.pressedEdge && !sDown && !pDown) {
    Serial.println("[GOMB] STOP");
    dispatchCommand('E');
  }

  if (btnPause.pressedEdge && !sDown && !eDown) {
    Serial.println("[GOMB] SZUNET");
    dispatchCommand('P');
  }
}

// =====================================================================
// Setup / loop
// =====================================================================

void setup() {
  Serial.begin(115200);
  delay(100);

  esp_sleep_wakeup_cause_t wakeup_reason = esp_sleep_get_wakeup_cause();
  bool wokeFromSleep = (wakeup_reason == ESP_SLEEP_WAKEUP_GPIO ||
                        wakeup_reason == ESP_SLEEP_WAKEUP_EXT1 ||
                        wakeup_reason == ESP_SLEEP_WAKEUP_EXT0);

  Serial.println();
  Serial.println("==========================================");
  Serial.println("  IMACnoise Remote Control (pairing nelkul)");
  Serial.printf("  Pinek: START=%d PAUSE=%d STOP=%d\n", PIN_START, PIN_PAUSE, PIN_STOP);
  Serial.println("==========================================");

  pinMode(PIN_START, INPUT_PULLUP);
  pinMode(PIN_PAUSE, INPUT_PULLUP);
  pinMode(PIN_STOP,  INPUT_PULLUP);

  if (wokeFromSleep) {
    Serial.println("Ebredes gombnyomasra! Varakozas a gomb elengedesere...");
    while (digitalRead(PIN_START) == LOW || digitalRead(PIN_PAUSE) == LOW || digitalRead(PIN_STOP) == LOW) {
      delay(10);
    }
    Serial.println("Gomb elengedve, indulas...");
  }

  // Mentett csatorna betoltese (csak a csatornaszam, MAC nincs)
  prefs.begin("rc_cfg", false);
  uint8_t savedCh = prefs.getUChar("chan", 1);
  if (savedCh < 1 || savedCh > MAX_CHANNEL) savedCh = 1;
  lockedChannel = savedCh;
  Serial.printf("Mentett csatorna: %d\n", lockedChannel);

  // WiFi indítasa Station modban az ESP-NOW-hoz
  WiFi.mode(WIFI_STA);
  WiFi.disconnect();

  // FONTOS: modem sleep kikapcsolasa, kulonben az ESP-NOW vetel (a 'h'
  // nyugta) bizonytalan. Enelkul a csatornakereses soha nem talal celt.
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

  // Azonnal keresunk: nem varunk nyugta-timeoutra (a regi kod itt elakadt,
  // mert a kereses csak parositott allapotban indult el).
  lastAckMs = 0;
  startSeek("indulas");

  Serial.println("Taviranyito kesz.");
}

void loop() {
  // 1. Beerkezett nyugta feldolgozasa (a callback csak flaget allit)
  if (ackFlag) {
    ackFlag = false;
    processAck();
  }

  // 2. Csatornakereses
  handleSeek();

  bool linkOk = (lastAckMs > 0) && (millis() - lastAckMs < LINK_TIMEOUT_MS);

  // 3. Link allapot naplozasa es kereses indítasa
  if (!linkOk) {
    if (linkWasOk) {
      Serial.println("\n[LINK] LOST - a merőegyseg nem valaszol.");
      linkWasOk = false;
    }
    startSeek("nincs eletjel nyugta");
  } else if (!linkWasOk) {
    Serial.printf("[LINK] OK (Ch: %d)\n", lockedChannel);
    linkWasOk = true;
  }

  // 4. Eletjel a lezart csatornan (kereses kozben a handleSeek kuld)
  if (!seekActive && millis() - lastHeartbeatMs >= HEARTBEAT_INTERVAL_MS) {
    lastHeartbeatMs = millis();
    sendPacket('H', 0);
  }

  // 5. Elavult varolistas parancs eldobasa
  if (pendingCmd != 0 && millis() - pendingCmdMs > PENDING_CMD_VALID_MS) {
    Serial.printf("[CMD] Varolistas parancs elavult, eldobva: %c\n", pendingCmd);
    pendingCmd = 0;
  }

  // 6. Gombok
  handleButtons();
}
