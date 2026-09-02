# IMACnoise - Dokumentáció

Ez az eszköz egy ESP32-S3 alapú zajszint- és zajdózis-mérő, amely I2S mikrofont és 7-szegmenses kijelzőt használ.

## Hardver Bekötési Rajz (ESP32-S3)

### 7-szegmenses kijelző (TPIC6B595 meghajtóval)
| Vezeték (TPIC) | TPIC Láb (DIP/SOIC-20) | ESP32-S3 Pin | Kijelző Láb (SA40) | Megjegyzés |
| :--- | :--- | :--- | :--- | :--- |
| **SER IN** (Data) | **3. láb** | **GPIO 16** | - | Adat bemenet |
| **SRCK** (Clock) | **13. láb** | **GPIO 17** | - | Shift regiszter órajel |
| **RCK** (Latch) | **12. láb** | **GPIO 18** | - | Tároló regiszter órajel (Latch) |
| **G** (Enable) | **9. láb** | **GND** | - | Fix alacsony szint (Kimenet engedélyezve) |
| **SRCLR** (Clear) | **8. láb** | **3.3V** | - | Fix magas szint (Nincs törlés) |
| **VCC** | **2. és 16. láb** | 3.3V / 5V | - | Logikai táp |
| **GND** | **1, 18, 19, 20. láb** | GND | - | Közös földelés |

**Figyelem:** Az ESP32-S3 egyes moduljain (pl. 8MB Octal PSRAM) a GPIO 16, 17 és 18 lábak belsőleg lefoglaltak lehetnek a memória-busz számára. 
- Ha a kijelzőn véletlenszerű villogást tapasztalsz, vagy a chip újraindul, próbáld meg kikapcsolni a PSRAM-ot az Arduino IDE-ben (**Tools -> PSRAM -> Disabled**).
- Ha a PSRAM-ra szükséged van, és a 16-18-as lábakon ütközés van, érdemes a kijelzőt szabad lábakra (pl. GPIO 10, 11, 14) átkötni.
- **Megjegyzés:** Ha a bootloader logban `mode:DIO` feliratot látsz, akkor a 16, 17, 18 lábak valószínűleg szabadon használhatóak PSRAM mellett is.

#### Szegmenskiosztás (Hova menjenek a chip kimenetei?)
Az alábbi bekötéssel fog a szoftver és a kijelző pontosan együttműködni:

| Chip kimenet | TPIC Láb | Kijelző szegmens | SA40 Láb | Szoftver Bit |
| :--- | :--- | :--- | :--- | :--- |
| **DRAIN 0** | 4. láb | **E** szegmens | 2. láb | bit 0 |
| **DRAIN 1** | 5. láb | **D** szegmens | 3. láb | bit 1 |
| **DRAIN 2** | 6. láb | **G** szegmens | 10. láb | bit 2 |
| **DRAIN 3** | 7. láb | **F** szegmens | 9. láb | bit 3 |
| **DRAIN 4** | 14. láb | **C** szegmens | 4. láb | bit 4 |
| **DRAIN 5** | 15. láb | **DP** (Pont) | 5. láb | bit 5 |
| **DRAIN 6** | 16. láb | **B** szegmens | 6. láb | bit 6 |
| **DRAIN 7** | 17. láb | **A** szegmens | 7. láb | bit 7 |

**Fontos:** Elnézést kérek, a korábbi (javítottnak szánt) leírásban felcseréltem az 5-ös és a 9-es lábat! A **9. láb a földelés (G)**, és az **5. láb a C szegmens**. Kérlek, állítsd vissza a bekötést a fenti táblázat szerint!

## Hardver Verziók Kezelése
A firmware támogatja a régi és az új típusú kijelző-bekötést is. A váltáshoz a kód elején található `HW_VERSION` makrót kell átírnod:
- **`#define HW_VERSION 1`**: Régi hardver (V1)
- **`#define HW_VERSION 2`**: Új hardver (V2 - EDGFC.BA sorrend)

A beállítás érvényes a fő firmware-re (`IMACnoise.ino`) és a diagnosztikai programra is. 

### Indítási Önteszt (Fő firmware)
Az `IMACnoise.ino` induláskor a következőket végzi:
1. Kiírja a soros portra a hardver verziót és a memória állapotát.
2. **Szám-teszt:** Sorrendben megjeleníti a számokat (1-0), hogy ellenőrizhesd a kijelzőt. (Ez a funkció az `ENABLE_DISPLAY_TEST 1` beállítással kapcsolható ki/be a kód elején).
3. A teszt után beáll a normál alaphelyzetbe ("H" betű).

### Diagnosztikai Firmware
Ha bizonytalan vagy a bekötésekben, használd a `Firmware/DiagnosticHelper/DiagnosticHelper.ino` kódot. 
Ez egy minimalista szoftver, ami csak a `segment_helper.py` konzollal kommunikál, és lehetővé teszi:
- **Szám-teszt induláskor:** Induláskor sorrendben megjeleníti a számokat (1, 2, 3, 4, 5, 6, 7, 8, 9, 0) 2 másodpercre.
- Minden egyes GPIO láb kézi vezérlését (`pin 16 1`, `pin 16 0`)
- A kijelző szegmenseinek egyenkénti tesztelését (`bit 0`, `bit 1`...)
- A bekötési térkép automatikus felderítését (`meres` parancs)
- PSRAM típusának azonosítását az induláskor.

### INMP441 I2S Mikrofon
| Vezeték | ESP32-S3 Pin | Megjegyzés |
| :--- | :--- | :--- |
| **WS** | GPIO 4 | Word Select |
| **SCK** | GPIO 5 | Serial Clock |
| **SD** | GPIO 6 | Serial Data |
| **L/R** | GND | Bal csatorna kiválasztása |
| **VDD** | 3.3V | Tápfeszültség |
| **GND** | GND | Földelés |

### Egyéb perifériák
| Eszköz | ESP32-S3 Pin | Megjegyzés |
| :--- | :--- | :--- |
| **Nyomógomb** | GPIO 13 | Pull-up ellenállással (belső vagy külső) |
| **Buzzer** | GPIO 15 | Aktív vagy passzív zümmer |

## Szoftver Beállítások

### Arduino IDE Tools Beállítások (ESP32-S3 8MB PSRAM)
A stabil működéshez és a 8MB memória kihasználásához az alábbiakat állítsd be:
- **Board:** `ESP32S3 Dev Module`
- **USB CDC On Boot:** `Enabled` (Soros monitor eléréséhez)
- **CPU Frequency:** `240MHz (WiFi/BT)`
- **Flash Mode:** `OPI 80MHz` (Ha nem indul, próbáld meg a `QIO` módot!)
- **Partition Scheme:** `Huge APP (3MB No OTA/1MB SPIFFS)`
- **PSRAM:** `OPI PSRAM` ✅

### Hibaelhárítás: Boot Loop és "mode:DIO/DOUT" hiba
Ha a soros monitoron `mode:DIO` vagy `mode:DOUT` feliratot látsz, de a gép folyamatosan újraindul (`rst:0x1` vagy `rst:0x10`):
1. **Flash Törlése:** Kapcsold be a **Tools -> Erase All Flash Before Sketch Upload -> Enabled** opciót. Ez kényszeríti a chipet az új partíciós tábla és bootloader elfogadására.
2. **PSRAM Teszt:** Állítsd a **PSRAM**-ot **"Disabled"** állapotra az IDE-ben, és töltsd fel a kódot. Ha így elindul a soros monitor (megjelenik a szöveg), akkor a memóriabeállítás a hibás.
3. **Flash/PSRAM Eltérés:** Sok 8MB-os S3 modulnál a Flash memória csak a `DIO` vagy `QIO` sebességet bírja, miközben a PSRAM `OPI` módú. Ilyenkor állítsd a **Flash Mode**-ot **DIO 80MHz**-re (vagy QIO-ra), de a **PSRAM** maradjon **OPI PSRAM**.
4. **Partition Scheme:** Ha a chipen csak 4MB Flash van, a **Huge APP** partíció nem fog elférni. Próbáld ki a **"Default 4MB with spiffs"** beállítást.

### Szegmenskiosztás (Bemért táblázat)
A kijelző bit-sorrendje az egyedi bekötés alapján:
```cpp
#define SEG_E  (1 << 0)
#define SEG_D  (1 << 1)
#define SEG_G  (1 << 2)
#define SEG_F  (1 << 3)
#define SEG_C  (1 << 4)
#define SEG_DP (1 << 5)
#define SEG_B  (1 << 6)
#define SEG_A  (1 << 7)
```

## Mobil elérés és Web App

A mérési adatokat bárhonnan megnézheted a mobilodon is. Ehhez két lehetőséged van:

### 1. Helyi elérés (Access Point módban)
Amikor a telefonoddal az **IMACnoise-S3** WiFi hálózatra csatlakozol (alapértelmezésben nyílt hálózat, jelszó nélkül):
1. Nyisd meg a böngészőt.
2. Írd be a címsorba: **`http://192.168.4.1`** (Ez a legbiztosabb módszer).
3. A főoldal alján találsz egy diszkrét **Adminisztrációs felület** linket, amivel eléred a beállításokat.
4. Közvetlen elérés: **`http://192.168.4.1/admin`** vagy **`http://imacnoise.hp59/admin`**

### 2. Világméretű elérés (Streamlit Cloud - Ingyenes)
Ha bárhonnan (mobilnetről is) látni akarod:
1. Töltsd fel a projektet (a `web_app.py` és a `requirements.txt` fájlokkal együtt) egy **GitHub** tárhelyre.
2. Jelentkezz be a [share.streamlit.io](https://share.streamlit.io) oldalon.
3. Kattints a **"New app"** gombra, válaszd ki a tárhelyedet, és a `web_app.py`-t.
4. A **Deploy!** gomb után kapsz egy linket, amit elmenthetsz a telefonodon.

### Adatbázis (Supabase) Szinkronizáció
A készülék kétirányú szinkronizációt végez a felhővel:
1. **Induláskor:** Lekéri az aktuális beállításokat a `device_config` táblából.
2. **Tanítás vagy Mentés után:** Azonnal feltölti az új paramétereket a felhőbe.

## Fejlett Akusztikai Mérési és Modellkövetési Algoritmus (2026)

1. **Teljes 100 ms-os mérési blokk (1600 minta) integrálása:**
   - A fizikai zajenergia (`physicalNoiseRms`) a teljes 1600 minta digitális sávszűrt energiájából számítódik (100 Hz – 5000 Hz tartományban).
   - Egyetlen modell repülése esetén (alapértelmezett, `auto_pause_enabled = false`): a repülőgép teljes hangja 100%-ban mérésre és pontozásra kerül. A gázadásokat, műrepülő manővereket és repülési irányváltozásokat a rendszer nem csillapítja és nem szűri ki.

2. **Fizikai zaj és Modellfelismerés szétválasztása:**
   - `PhysicalNoiseEnergy`: a teljes akusztikai zajenergia a modell frekvenciasávjában.
   - `OwnModelConfidence`: diagnosztikai valószínűségi mutató ($0.0 - 1.0$), amely a BPF és harmonikus fésű követéséből adódik a kijelzők és telemetria számára.
   - `AcceptedNoiseRms`: egy modell esetén megegyezik a `PhysicalNoiseRms` fizikai értékével. Több modell egyidejű repülése esetén a forrásszétválasztás arányával (`ownEnergyRatio`) súlyozva.

3. **Folyamatos Saját Modell Követés (Own Model Tracking):**
   - A rendszer folyamatosan követi a légcsavartoll frekvenciát ($\text{BPF} = \text{RPM} \times \text{tollak} / 60$) és annak $1\times, 2\times, 3\times, 4\times$ felharmonikusait. A dinamikus tehetetlenségi modell és a gyors ugráskövetés révén a hirtelen gázadások és manőverek alatt sem veszíti el a modell követését.

4. **Idegen Modell Detektálás és Forrásszétválasztás (Multi-Model Mód):**
   - Ha a beállításokban engedélyezve van az idegen modell szűrés (`auto_pause_enabled = true`), a kettős harmónikus kereső figyeli a második modell jelenlétét a légtérben. Idegen gép észlelésekor a rendszer képes automatikusan szüneteltetni a mérést vagy szétválasztani a két gép hangenergiáját (`ownEnergyRatio`).

5. **Környezeti Zavaró Zajok vs. Modell Gázadás Szétválasztása:**
   - A hirtelen környezeti zajok (pl. mikrofonba köhögés, asztal ütése, taps) extrém pillanatnyi csúcsfaktorral (Crest Factor > 7.5) és rövid lefutással (< 200 ms) rendelkeznek.
   - A modell saját gázadása folyamatos akusztikai energiát képvisel a motor sávjában, így a rendszer azt soha nem tekinti környezeti zavarnak és nem állítja miatta szünetre a mérést.

6. **Helyi Előzmények, Két Repülés Összehasonlítása és Diktálás:**
   - A Flash tárhelyen tárolt `History` fülön bármelyik korábbi repülés visszanézhető és letölthető CSV formátumban.
   - Két repülés egymásra vetítése (Dual Overlay) és Delta statisztikák.
   - Diktáló mikrofon (Web Speech API) a pilóta nevének és adatainak hangalapú rögzítéséhez.

**Fontos:** Ha a felhőben nem látod az új mezőket, vagy feltöltési hibát kapsz (`PGRST204: Could not find column ... in the schema cache`), futtasd le az alábbi SQL parancsokat a Supabase irányítópulton az **SQL Editor** menüpontban (vagy a `supabase_schema.sql` fájl tartalmát):

```sql
-- 1. 'measurements' tábla oszlopainak frissítése:
ALTER TABLE measurements 
ADD COLUMN IF NOT EXISTS pilot_number INTEGER,
ADD COLUMN IF NOT EXISTS pilot_name TEXT,
ADD COLUMN IF NOT EXISTS flight_round TEXT,
ADD COLUMN IF NOT EXISTS max_db_spl NUMERIC,
ADD COLUMN IF NOT EXISTS avg_db_spl NUMERIC,
ADD COLUMN IF NOT EXISTS own_model_confidence NUMERIC,
ADD COLUMN IF NOT EXISTS max_rpm NUMERIC,
ADD COLUMN IF NOT EXISTS background_rms NUMERIC,
ADD COLUMN IF NOT EXISTS is_fallback BOOLEAN DEFAULT FALSE,
ADD COLUMN IF NOT EXISTS curve JSONB,
ADD COLUMN IF NOT EXISTS remaining_curve JSONB;

-- 2. 'device_config' tábla oszlopainak frissítése:
ALTER TABLE device_config 
ADD COLUMN IF NOT EXISTS trained_rms_0 NUMERIC,
ADD COLUMN IF NOT EXISTS trained_rms_1 NUMERIC,
ADD COLUMN IF NOT EXISTS trained_rms_2 NUMERIC,
ADD COLUMN IF NOT EXISTS trained_min_freq_0 INTEGER,
ADD COLUMN IF NOT EXISTS trained_max_freq_0 INTEGER,
ADD COLUMN IF NOT EXISTS trained_min_freq_1 INTEGER,
ADD COLUMN IF NOT EXISTS trained_max_freq_1 INTEGER,
ADD COLUMN IF NOT EXISTS trained_min_freq_2 INTEGER,
ADD COLUMN IF NOT EXISTS trained_max_freq_2 INTEGER,
ADD COLUMN IF NOT EXISTS min_freq INTEGER,
ADD COLUMN IF NOT EXISTS max_freq INTEGER,
ADD COLUMN IF NOT EXISTS engine_cylinders INTEGER,
ADD COLUMN IF NOT EXISTS engine_strokes INTEGER,
ADD COLUMN IF NOT EXISTS prop_blades INTEGER,
ADD COLUMN IF NOT EXISTS rpm_mode INTEGER,
ADD COLUMN IF NOT EXISTS ap_ssid TEXT,
ADD COLUMN IF NOT EXISTS ap_pass TEXT,
ADD COLUMN IF NOT EXISTS admin_pass TEXT,
ADD COLUMN IF NOT EXISTS fallback_ssid TEXT,
ADD COLUMN IF NOT EXISTS fallback_pass TEXT,
ADD COLUMN IF NOT EXISTS wifi_ssid TEXT,
ADD COLUMN IF NOT EXISTS wifi_pass TEXT,
ADD COLUMN IF NOT EXISTS auto_pause_enabled BOOLEAN,
ADD COLUMN IF NOT EXISTS auto_pause_sensitivity NUMERIC,
ADD COLUMN IF NOT EXISTS trained_fingerprint TEXT;
```

---

## Kezelés és Funkciók
- **Rövid gombnyomás:** Mérés indítása, szüneteltetése vagy leállítása (állapottól függően, ha a fizikai gomb engedélyezve van az Admin felületen).
- **Hosszú gombnyomás (3 mp):** Mérés kényszerített leállítása. (A korábbi kétpontos kalibráció funkció eltávolításra került).
- **Fizikai Gomb Konfiguráció:** Az Admin felületen ki/be kapcsolható a fizikai nyomógomb (GPIO 13). Ha nincs bekötve gomb, kikapcsolt állapotban tartva elkerülhető a lebegő láb miatti fantom-gombnyomás és a véletlen szüneteltetés/sípolás. Vezérlés ilyenkor a webes felületről vagy ESP-NOW távirányítóról lehetséges.
- **ESP-NOW Távirányító Konfiguráció:** Az Admin felületen ki/be kapcsolható az ESP-NOW távirányító fogadása. Kikapcsolva tartva a készülék csak a webes felület parancsaira reagál, kiszűrve a levegőből érkező téves szüneteltetéseket.
- **Állítható Zümmer Hangerő:** Az Admin felületen 0% (néma) és 100% (maximális) között szabadon szabályozható a sípolás hangereje, ami NVS memóriában elmentve újraindítás után is megmarad.
- **Dual-Mode LED Kijelző Üzemmód:** Az Admin felületen a `Dual Mode LED Display (Score & Live Noise Level)` kapcsolóval szabályozható a fizikai 7-szegmenses LED kijelző: bekapcsolva ciklikusan váltogat a hátralévő pontszám és a pillanatnyi zajszint skálája között, kikapcsolva folyamatosan csak a hátralévő pontszámot mutatja.
- **Élő Zajszintmérő Sáv (Live Noise Meter):** A webes mérési felületen a diagram jobb oldalán egy dedikált függőleges élő szintmérő sáv jelenik meg, amely valós időben, simán animálva mutatja a pillanatnyi motor RMS szintet, a referenciához viszonyított kitöltést és a színes állapotjelzést (zöld-sárga-narancs-piros).
- **Részletes Szüneteltetési Diagnosztika:** Ha a mérés szünetel, a webes felület pontosan kiírja a szüneteltetés okát (pl. `PAUSED (Auto-Pause: idegen hang)`, `PAUSED (Sudden Noise)`, `PAUSED (Remote Controller)`, `PAUSED (Web Interface)`).
- **Idegen Modell Szűrés & Auto-Pause:** Ha be van kapcsolva (`auto_pause_enabled = true`), a rendszer a kettős harmónikus követő segítségével felismeri, ha egy idegen gép is repül a légtérben. Ilyenkor a mérés szünetre áll (vagy forrásszétválasztást alkalmaz), és automatikusan folytatódik, amint az idegen gép elhagyja a légteret. Ha a funkció ki van kapcsolva (alapértelmezett, 1 modell), a gép teljes hangját méri és pontozza, a manővereket, gázadásokat és repülési irányváltásokat sosem szűri ki. Az érzékenység az Admin felületen állítható.
- **Dupla gombnyomás:** Statisztika (túllépési százalék) megjelenítése a mérés után.
- **WiFi / Supabase:** Automatikus adatfeltöltés a mérés végén a felhőbe. A konfiguráció is szinkronizálódik a felhővel.

## Adminisztrációs Felület
Az adminisztrációs felület a `http://192.168.4.1/admin` címen érhető el. Itt az alábbi funkciók találhatók:
- **Hárompontos tanítás:** A motor hangjának „megtanítása” három különböző munkaponton (alapjárat, közepes gáz, teljes gáz).
- **Rendszer Paraméterek:** Módosítható az admin jelszó, az eszköz saját WiFi (AP) neve és jelszava (ha jelszavas védelmet szeretnél), valamint a felhőalapú mentés (Supabase) adatai.
- **Fordulatszám (RPM) mérés:** Beállítható a motor típusa (hengerek száma, ütem, légcsavar tollak) a pontos RPM kijelzéshez.
- **Felhő és Hálózati Diagnosztika:** A Network fülön részletes diagnosztika látható a Supabase feltöltési kísérletekről (cél URL, feloldott szerver IP-cím, HTTP státuszkód, pontos hibaüzenet, szerver válasza, adatcsomag mérete), valamint található egy "Test Cloud Connection" gomb a felhőkapcsolat azonnali ellenőrzéséhez.

## Kalibráció és Pontszámítás
A rendszer egy intelligens, szakaszonkénti log-log interpolációs modellt (görbe alapú mérést) használ a pontszámításhoz.

### Paraméterek kezelése
- **Automatikus beállítás:** A `referenceRms` és `backgroundRms` paraméterek manuális módosítása megszűnt a felületeken. Ezeket az értékeket a rendszer belsőleg kezeli, illetve az intelligens tanítás során automatikusan frissíti.
- **Alapzaj Limit (backgroundRms):** Ez az a küszöbszint, ami alatt a mérés "csendesnek" minősül. (Alapértelmezett: 500).
- **Referencia RMS (referenceRms):** Alapértelmezett viszonyítási pont (tanítás hiányában használt fallback).
- **Váltószám (exchangeRate):** Meghatározza a pontlevonás szigorúságát. Tanítás esetén a rendszer a görbéből számolja ki.

### Görbe alapú mérés (Intelligens Tanítás)
Ha legalább két pontot megtanítasz (pl. Alapjárat és Teljes gáz), a gép eldobja a fix paramétereket és egy egyedi **karaktergörbét** készít:
- **Pontos illeszkedés:** A tanított pontoknál (9.5, 6.0, 3.0) a mérés hajszálpontos lesz.
- **Szakaszos interpoláció:** A pontok között a rendszer logaritmikusan (dB-ben) számolja ki a pontlevonás sebességét, követve a motor valós hangerejét.
- **Tanítási adatok:** A `tRms0`, `tRms1`, `tRms2` kulcsok alatt tárolódnak a mért RMS értékek.

A tanítás során a rendszer automatikusan szinkronizálja a frekvenciaszűrőket is, hogy csak a motorhangra figyeljen.

## Adatlekérés (GUI)
A mérési görbe lekérhető a `gui_example.py` használatával a soros porton keresztül, vagy megtekinthető a Supabase adatbázisban.

---

## Fontos Megjegyzés Fejlesztőknek (Junie)

A projekt jelenlegi állapota (firmware, WiFi AP, aszinkron webszerver, mobil felület és kalibrációs logika) stabil és megfelelően működik. 
**Szigorú előírás:** A meglévő, jól működő kódrészletekhez (különösen a `Firmware/IMACnoise/IMACnoise.ino` központi logikájához) csak akkor szabad hozzányúlni, ha az elengedhetetlenül szükséges, és **minden ilyen módosítást előzetesen egyeztetni kell a felhasználóval.**
