/*
  ESP32 Diagnosztikai Teszt Firmware
  Ez a kód segít kideríteni, miért nem válaszol az ESP32.
*/

void setup() {
  Serial.begin(115200);
  delay(1000);
  
  Serial.println("\n--- ESP32 DIAGNOSZTIKA INDUL ---");
  
  // 1. PSRAM ellenőrzése
  size_t psram_size = psramGetSize();
  Serial.print("PSRAM merete: ");
  Serial.print(psram_size);
  Serial.println(" byte");
  
  if (psram_size == 0) {
    Serial.println("INFO: Nincs PSRAM chip, vagy szoftveresen ki van kapcsolva.");
  } else {
    Serial.println("OK: PSRAM felismerve és működik.");
  }

  // 2. Szabad belső memória
  Serial.print("Szabad belső RAM: ");
  Serial.print(ESP.getFreeHeap());
  Serial.println(" byte");

  // Beépített LED beállítása (általában GPIO 2 vagy 8)
  pinMode(2, OUTPUT);
  digitalWrite(2, HIGH); // Kapcsoljuk be jelezve, hogy él
  
  Serial.println("DIAG_READY");
  Serial.println("Várom a parancsokat (pl. VAL:65)...");
}

void loop() {
  if (Serial.available() > 0) {
    String input = Serial.readStringUntil('\n');
    input.trim();
    
    if (input.length() > 0) {
      Serial.print("Kaptam: [");
      Serial.print(input);
      Serial.println("]");
      
      // Ha a Python küldi a VAL: parancsot
      if (input.startsWith("VAL:")) {
        String valStr = input.substring(4);
        int val = valStr.toInt();
        
        Serial.print("ERTEK_OK: 0x");
        if (val < 16) Serial.print("0");
        Serial.println(val, HEX);
        
        // Villantsuk meg a LED-et visszajelzésként
        digitalWrite(2, LOW);
        delay(100);
        digitalWrite(2, HIGH);
      }
      
      if (input == "OFF") {
        Serial.println("Kijelző kikapcsolva (szimuláció)");
        digitalWrite(2, LOW);
      }
    }
  }
}
