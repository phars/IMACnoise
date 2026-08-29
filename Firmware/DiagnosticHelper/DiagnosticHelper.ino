/*
  DIAGNOSTIC HELPER FIRMWARE for IMACnoise
  Ez a firmware kifejezetten a segment_helper.py-vel való kommunikációra készült.
  Segít azonosítani a bekötéseket és tesztelni a hardvert felesleges sallangok nélkül.
*/

#define VERSION "1.0.0-DIAG"

// -------------------------------------------------------------------------
// HARDVER KONFIGURÁCIÓ
// -------------------------------------------------------------------------
// 1: Régi bekötés (V1)
// 2: Új bekötés (V2) - EDGFC.BA sorrend (Alapértelmezett)
#define HW_VERSION 2

// Alapértelmezett lábak
int PIN_SER   = 16;
int PIN_SRCLK = 17;
int PIN_RCLK  = 18;

// Szegmens maszkok a hardver verzió alapján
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
  SEG_A | SEG_B | SEG_G | SEG_E | SEG_D,                  // 2
  SEG_A | SEG_B | SEG_G | SEG_C | SEG_D,                  // 3
  SEG_F | SEG_G | SEG_B | SEG_C,                          // 4
  SEG_A | SEG_F | SEG_G | SEG_C | SEG_D,                  // 5
  SEG_A | SEG_F | SEG_E | SEG_D | SEG_C | SEG_G,          // 6
  SEG_A | SEG_B | SEG_C,                                  // 7
  SEG_A | SEG_B | SEG_C | SEG_D | SEG_E | SEG_F | SEG_G,  // 8
  SEG_A | SEG_B | SEG_C | SEG_D | SEG_F | SEG_G           // 9
};

bool manualPinMode = false;
bool slowMode = false;

void setup() {
  Serial.begin(115200);
  
  // Biztonsági várakozás, hogy a processzor befejezze a bootolást
  // és ne legyen ütközés a belső Flash/PSRAM vezérlővel
  for(int i=5; i>0; i--) {
    delay(1000);
    if (i == 5) Serial.println("\n--- BOOT OK ---");
  }

  Serial.println("========================================");
  Serial.println("   IMACnoise DIAGNOSTIC HELPER INDUL    ");
  Serial.print("   Verzio: "); Serial.println(VERSION);
  
  // PSRAM Diagnosztika
  size_t psram_size = ESP.getPsramSize();
  
  Serial.print("   PSRAM Meret: "); 
  Serial.print(psram_size); 
  Serial.println(" byte");
  
  if (psram_size > 4000000) {
    Serial.println("   FIGYELEM: Octal PSRAM (8MB) eszlelve!");
    Serial.println("   A GPIO 16, 17, 18 labak foglaltak lehetnek.");
  }
  Serial.println("========================================\n");

  // Alapértelmezett kimenetek beállítása
  pinMode(PIN_SER, OUTPUT);
  pinMode(PIN_SRCLK, OUTPUT);
  pinMode(PIN_RCLK, OUTPUT);
  
  // Kijelző alaphelyzetbe állítása (minden lekapcsol)
  digitalWrite(PIN_SER, LOW);
  digitalWrite(PIN_SRCLK, LOW);
  digitalWrite(PIN_RCLK, LOW);
  sendToDisplay(0);
  
  Serial.printf("   Hasznalt Pinek: SER:%d, SRCLK:%d, RCLK:%d\n", PIN_SER, PIN_SRCLK, PIN_RCLK);
  
  // Indulasi szam-teszt szekvencia (1-0 sorrendben)
  Serial.println("   --- SZAM TESZT (1, 2, 3, 4, 5, 6, 7, 8, 9, 0) ---");
  Serial.println("   Minden szam 2 masodpercig lathato...");
  
  uint8_t testDigits[] = {1, 2, 3, 4, 5, 6, 7, 8, 9, 0};
  for(int i=0; i<10; i++) {
    uint8_t d = testDigits[i];
    Serial.printf("\n   >>> [%d] megjelenitese <<< \n", d);
    sendToDisplay(digitMap[d]);
    delay(2000);
  }
  
  sendToDisplay(0); // Kikapcsolás a teszt végén

  Serial.println("DIAG_READY");
  Serial.println("Várom a parancsokat (PING, VAL:x, PIN:p:v)...");
}

void sendToDisplay(uint8_t data) {
  digitalWrite(PIN_RCLK, LOW);
  digitalWrite(PIN_SRCLK, LOW);
  delayMicroseconds(5);

  for (int i = 7; i >= 0; i--) {
    digitalWrite(PIN_SER, (data & (1 << i)) ? HIGH : LOW);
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

void loop() {
  if (slowMode) {
    static unsigned long lastSlow = 0;
    static bool slowState = false;
    if (millis() - lastSlow > 2000) {
      slowState = !slowState;
      digitalWrite(PIN_SER, slowState);
      digitalWrite(PIN_SRCLK, slowState);
      digitalWrite(PIN_RCLK, slowState);
      Serial.print("SLOW TEST: ");
      Serial.println(slowState ? "HIGH (3.3V)" : "LOW (0V)");
      lastSlow = millis();
    }
  }

  // Életjel küldése (opcionális, de segít látni hogy él)
  static unsigned long lastAlive = 0;
  if (millis() - lastAlive > 5000) {
    Serial.println("ALIVE");
    lastAlive = millis();
  }

  if (Serial.available() > 0) {
    String cmd = Serial.readStringUntil('\n');
    cmd.trim();
    String upperCmd = cmd;
    upperCmd.toUpperCase();

    if (upperCmd == "PING") {
      Serial.println("PONG");
    }
    else if (upperCmd == "SLOW") {
      slowMode = !slowMode;
      Serial.print("SLOW MODE: ");
      Serial.println(slowMode ? "ON (2s cycling)" : "OFF");
    }
    else if (upperCmd == "OFF") {
      sendToDisplay(0);
      Serial.println("VAL:0");
    }
    else if (upperCmd.startsWith("VAL:")) {
      int val = upperCmd.substring(4).toInt();
      sendToDisplay((uint8_t)(val & 0xFF));
      Serial.print("VAL:");
      Serial.println(val);
    }
    else if (upperCmd.startsWith("PIN:")) {
      // Formátum: PIN:pin:value
      int firstColon = cmd.indexOf(':');
      int secondColon = cmd.indexOf(':', firstColon + 1);
      
      if (secondColon != -1) {
        int p = cmd.substring(firstColon + 1, secondColon).toInt();
        int v = cmd.substring(secondColon + 1).toInt();
        
        if (p >= 0 && p <= 48) {
          pinMode(p, OUTPUT);
          digitalWrite(p, v ? HIGH : LOW);
          delay(5);
          int readback = digitalRead(p);
          Serial.print("PIN:");
          Serial.print(p);
          Serial.print(":");
          Serial.print(v);
          Serial.print(" (Readback: ");
          Serial.print(readback ? "HIGH" : "LOW");
          Serial.println(")");
        }
      }
    }
    else if (upperCmd.startsWith("SET_PINS:")) {
      // SET_PINS:SER:SRCLK:RCLK
      // Ez nem része az alap segment_helpernek, de hasznos lehet
      // (Bár a segment_helper VAL parancsa az alapértelmezett lábakat használja)
    }
  }
}
