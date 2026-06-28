# IMACnoise - Dokumentáció

Ez az eszköz egy ESP32-S3 alapú zajszint- és zajdózis-mérő, amely I2S mikrofont és 7-szegmenses kijelzőt használ.

## Hardver Bekötési Rajz (ESP32-S3)

### 7-szegmenses kijelző (74HC595 shift regiszterrel)
| Vezeték | ESP32-S3 Pin | Megjegyzés |
| :--- | :--- | :--- |
| **SER** (Adat) | GPIO 16 | Shift regiszter adat bemenet (PSRAM kompatibilis) |
| **SRCLK** (Órajel) | GPIO 17 | Shift regiszter órajel (PSRAM kompatibilis) |
| **RCLK** (Latch) | GPIO 18 | Tároló regiszter órajel (PSRAM kompatibilis) |
| **VCC** | 3.3V / 5V | Kijelzőtől függően |
| **GND** | GND | Közös földelés |

**Fontos:** Az ESP32-S3 8MB Octal PSRAM verziójánál a GPIO 35, 36 és 37 lábak belsőleg le vannak foglalva a memória-eléréshez (SPIIO6/7 és DQS vonalak). Ha ezeket használod a kijelzőhöz, a rendszer bizonytalanul fog működni, vibrálhat a kijelző vagy lefagyhat a chip. Mindig a **16, 17, 18** lábakat használd!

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
Amikor a telefonoddal az **IMACnoise-S3** WiFi hálózatra csatlakozol:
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
- **Rendszer Paraméterek:** Módosítható az admin jelszó, az eszköz saját WiFi (AP) neve és jelszava, valamint a felhőalapú mentés (Supabase) adatai.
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
