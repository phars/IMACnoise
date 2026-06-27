# IMACnoise - Dokumentáció

Ez az eszköz egy ESP32-S3 alapú zajszint- és zajdózis-mérő, amely I2S mikrofont és 7-szegmenses kijelzőt használ.

## Hardver Bekötési Rajz (ESP32-S3)

### 7-szegmenses kijelző (74HC595 shift regiszterrel)
| Vezeték | ESP32-S3 Pin | Megjegyzés |
| :--- | :--- | :--- |
| **SER** (Adat) | GPIO 35 | Shift regiszter adat bemenet |
| **SRCLK** (Órajel) | GPIO 36 | Shift regiszter órajel |
| **RCLK** (Latch) | GPIO 37 | Tároló regiszter órajel |
| **VCC** | 3.3V / 5V | Kijelzőtől függően |
| **GND** | GND | Közös földelés |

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
#define SEG_A   (1 << 2)
#define SEG_B   (1 << 7)
#define SEG_C   (1 << 0)
#define SEG_D   (1 << 5)
#define SEG_E   (1 << 6)
#define SEG_F   (1 << 3)
#define SEG_G   (1 << 4)
#define SEG_DP  (1 << 1)
```

## Mobil elérés és Web App

A mérési adatokat bárhonnan megnézheted a mobilodon is. Ehhez két lehetőséged van:

### 1. Helyi elérés (Otthoni WiFi-n)
Ha a telefonod ugyanarra a WiFi-re csatlakozik, mint a géped:
1. Nyisd meg a számítógépeden a terminált és írd be: `ipconfig`.
2. Keresd meg az **IPv4 Address** sort (pl. `192.168.1.15`).
3. A mobilod böngészőjébe írd be: `http://[IP-CÍMED]:8501`.

### 2. Világméretű elérés (Streamlit Cloud - Ingyenes)
Ha bárhonnan (mobilnetről is) látni akarod:
1. Töltsd fel a projektet (a `web_app.py` és a `requirements.txt` fájlokkal együtt) egy **GitHub** tárhelyre.
2. Jelentkezz be a [share.streamlit.io](https://share.streamlit.io) oldalon.
3. Kattints a **"New app"** gombra, válaszd ki a tárhelyedet, és a `web_app.py`-t.
4. A **Deploy!** gomb után kapsz egy linket, amit elmenthetsz a telefonodon.

---

## Kezelés és Funkciók
- **Rövid gombnyomás:** Mérés indítása vagy leállítása.
- **Hosszú gombnyomás (3 mp):** Kétlépcsős kalibráció indítása (zaj mérése, majd alapzaj mérése).
- **Dupla gombnyomás:** Statisztika (túllépési százalék) megjelenítése a mérés után.
- **WiFi / Supabase:** Automatikus adatfeltöltés a mérés végén a felhőbe.

## Adatlekérés (GUI)
A mérési görbe lekérhető a `gui_example.py` használatával a soros porton keresztül, vagy megtekinthető a Supabase adatbázisban.

---

## Fontos Megjegyzés Fejlesztőknek (Junie)

A projekt jelenlegi állapota (firmware, WiFi AP, aszinkron webszerver, mobil felület és kalibrációs logika) stabil és megfelelően működik. 
**Szigorú előírás:** A meglévő, jól működő kódrészletekhez (különösen a `Firmware/IMACnoise/IMACnoise.ino` központi logikájához) csak akkor szabad hozzányúlni, ha az elengedhetetlenül szükséges, és **minden ilyen módosítást előzetesen egyeztetni kell a felhasználóval.**
