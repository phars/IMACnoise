# IMACnoise - Dokumentáció

Ez az eszköz egy ESP32-S3 alapú zajszint- és zajdózis-mérő, amely I2S mikrofont és 7-szegmenses kijelzőt használ.

## Hardver Bekötési Rajz (ESP32-S3)

### 7-szegmenses kijelző (74HC595 shift regiszterrel)
| Vezeték | ESP32-S3 Pin | Megjegyzés |
| :--- | :--- | :--- |
| **SER** (Adat) | GPIO 16 | Shift regiszter adat bemenet (Nálad ez a stabil) |
| **SRCLK** (Órajel) | GPIO 17 | Shift regiszter órajel (Nálad ez a stabil) |
| **RCLK** (Latch) | GPIO 18 | Tároló regiszter órajel (Nálad ez a stabil) |
| **VCC** | 3.3V / 5V | Kijelzőtől függően |
| **GND** | GND | Közös földelés |

**Fontos:** Bár bizonyos dokumentációk szerint az Octal PSRAM használhatja a GPIO 16-18 lábakat, a te hardvereden ezek bizonyultak működőképesnek a kijelzőhöz. Ha mégis fagyást vagy memóriahibát tapasztalsz, érdemes lehet a GPIO 7, 8, 21 lábakra átkötni a hardvert.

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
#define SEG_A (1 << 3)
#define SEG_B (1 << 2)
#define SEG_C (1 << 1)
#define SEG_D (1 << 4)
#define SEG_E (1 << 5)
#define SEG_F (1 << 7)
#define SEG_G (1 << 6)
#define SEG_DP (1 << 0)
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

---

## Kezelés és Funkciók
- **Rövid gombnyomás:** Mérés indítása, szüneteltetése vagy leállítása (állapottól függően).
- **Hosszú gombnyomás (3 mp):** Mérés kényszerített leállítása.
- **Dupla gombnyomás:** Statisztika (túllépési százalék) megjelenítése a mérés után.
- **WiFi / Supabase:** Automatikus adatfeltöltés a mérés végén a felhőbe. A konfiguráció is szinkronizálódik a felhővel.

## Adminisztrációs Felület
Az adminisztrációs felület a `http://192.168.4.1/admin` címen érhető el. Itt az alábbi funkciók találhatók:
- **Hárompontos tanítás:** A motor hangjának „megtanítása” három különböző munkaponton (alapjárat, közepes gáz, teljes gáz).
- **Rendszer Paraméterek:** Módosítható az admin jelszó, az eszköz saját WiFi (AP) neve és jelszava (ha jelszavas védelmet szeretnél), valamint a felhőalapú mentés (Supabase) adatai.
- **Fordulatszám (RPM) mérés:** Beállítható a motor típusa (hengerek száma, ütem, légcsavar tollak) a pontos RPM kijelzéshez.

## Kalibráció és Pontszámítás
A rendszer egy intelligens, szakaszonkénti log-log interpolációs modellt (görbe alapú mérést) használ a pontszámításhoz.

### Paraméterek szerepe
- **Alapzaj Limit (backgroundRms):** Ez az a küszöbszint, ami alatt a mérés "csendesnek" minősül. A rendszer levonja ezt az értéket a mért motorzajból, így az e feletti "effektív" hangerő számít.
- **Referencia RMS (referenceRms):** Alapértelmezett viszonyítási pont (ha nincs tanítva a rendszer).
- **Váltószám (exchangeRate):** Alapértelmezett "szigorúság" (ha nincs tanítva a rendszer).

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
