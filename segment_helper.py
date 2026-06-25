import serial
import serial.tools.list_ports
import time

# --------------------------------------------------------------------------
# Bemert szegmens -> bit kiosztas (a segment_helper meresebol).
# Ha ujra kimered es mas jon ki, csak ezt a tablat kell atirni.
# --------------------------------------------------------------------------
SEG_BITS = {
    'A': 3,   # F helyett A jelent meg (eredeti F bitje 3 volt)
    'B': 2,   # A helyett B jelent meg (eredeti A bitje 2 volt)
    'C': 1,   # DP helyett C jelent meg (eredeti DP bitje 1 volt)
    'D': 4,   # G szegmens? (logikai kovetkeztetes, mivel a G-re 'E' jott, ami 6 volt, D-re 'E' jott, ami 6 volt? Nem, varjunk)
    'E': 5,   # D helyett E jelent meg (eredeti D bitje 5 volt)
    'F': 7,   # B helyett F jelent meg (eredeti B bitje 7 volt)
    'G': 6,   # E helyett G jelent meg (eredeti E bitje 6 volt)
    'DP': 0,  # C helyett DP jelent meg (eredeti C bitje 0 volt)
}

# Szamjegyek: mely szegmensek vilagitanak (megegyezik a firmware digitMap-jevel).
DIGITS = {
    '0': "ABCDEF",
    '1': "BC",
    '2': "ABDEG",
    '3': "ABCDG",
    '4': "BCFG",
    '5': "ACDFG",
    '6': "ACDEFG",
    '7': "ABC",
    '8': "ABCDEFG",
    '9': "ABCDFG",
}

# Betuk / karakterek (a firmware CHAR_H/C/P-jevel egyezo + par hasznos extra).
CHARS = {
    'H': "BCEFG",
    'C': "ADEF",
    'P': "ABEFG",
    'E': "ADEFG",
    'F': "AEFG",
    'L': "DEF",
    'U': "BCDEF",
    'O': "ABCDEF",   # mint a 0
    '-': "G",
    '_': "D",
}


def seg_byte(seg_names):
    """Szegmens-nevek listajabol kiszamolja a kikuldendo bajtot."""
    value = 0
    for name in seg_names:
        bit = SEG_BITS[name]
        value |= (1 << bit)
    return value


def find_esp32_port():
    ports = list(serial.tools.list_ports.comports())
    if not ports:
        print("Nem talalhato egyetlen soros port sem!")
        return input("Add meg a portot kezzel (pl. COM4): ").strip()

    print("\nElerheto portok:")
    auto_port = None
    for i, port in enumerate(ports):
        desc = port.description
        is_esp = any(x in desc for x in ["USB", "UART", "CP210", "CH340"])
        marker = ""
        if is_esp and auto_port is None:
            auto_port = port.device
            marker = " <-- valoszinu ESP32"
        print(f"  [{i}] {port.device} - {desc}{marker}")

    choice = input(f"\nValassz portot (0-{len(ports)-1}) vagy nyomj Enter-t az automatikushoz [{auto_port or ports[0].device}]: ").strip()
    
    if not choice:
        return auto_port or ports[0].device
    
    try:
        idx = int(choice)
        if 0 <= idx < len(ports):
            return ports[idx].device
    except ValueError:
        return choice # Ha nem szam, akkor direkt port nevnek vesszuk

    return auto_port or ports[0].device


def read_lines(ser, timeout, match=None, echo=False):
    """Sorokat olvas legfeljebb `timeout` mp-ig; visszaadja az elso `match`-elo sort vagy None-t."""
    deadline = time.time() + timeout
    while time.time() < deadline:
        raw = ser.readline()
        if not raw:
            continue
        line = raw.decode("utf-8", errors="ignore").strip()
        if not line:
            continue
        if echo:
            print(f"    [ESP] {line}")
        if match is not None and match in line:
            return line
    return None


def wait_for_ready(ser, timeout=25):
    """Megvarja, hogy az ESP32 keszen alljon."""
    print("Kapcsolat ellenorzese (ha nem valaszol, nyomd meg a panel RESET/EN gombjat)...")
    print("Minden bejovo uzenetet kiirunk 10 masodpercig...")
    deadline = time.time() + timeout
    last_ping = 0.0
    
    # Adatpuffer uritese, hogy ne regi uzeneteket olvassunk
    ser.reset_input_buffer()
    # Kulldunk par ures sort, hogy "felebredjen" a soros port
    ser.write(b"\n\n")
    ser.flush()
    
    while time.time() < deadline:
        now = time.time()
        # Pingeles 2 masodpercenkent
        if now - last_ping > 2.0:
            try:
                ser.write(b"OFF\n")
            except Exception:
                pass
            last_ping = now

        if ser.in_waiting > 0:
            raw = ser.readline()
            if not raw:
                continue
            line = raw.decode("utf-8", errors="ignore").strip()
            if not line:
                continue
            print(f"    [ESP] {line}")
            
            # Barmilyen jel, ami arra utal, hogy a programunk fut
            ready_tokens = ["DIAG_READY", "Setup kesz.", "Diagnosztika", "VAL:", "OK", "OFF", "Sikeres lekerdezes!"]
            if any(token in line for token in ready_tokens):
                return True
        else:
            time.sleep(0.1)
            
    # Ha lejart az ido, meg kerdezzunk ra, hatha csak lemaradtunk a jelrol
    ans = input("\nNem erkezett ismert READY jel. Ennek ellenere megprobaljuk a kommunikaciot? (i/n) [i]: ").lower().strip()
    return ans != 'n'


def parse_input(text):
    """A felhasznalo szovegebol (token vagy szegmens-lista) kiszamolja a bajtot.

    Visszaad: (byte_value, leiras) vagy (None, hibauzenet).
    Tamogatott:
      - szamjegy: 0-9 (opcionalisan '.'-tal a vegen -> tizedespont)
      - betu: H, C, P, E, F, L, U, O, '-', '_' (szinten '.'-tal)
      - szegmens-lista vesszovel: pl. "A,B,G" vagy "DP"
      - "all" / "off"
      - "raw <szam>" vagy "0x.." -> nyers bajt (0-255)
    """
    s = text.strip()
    if not s:
        return None, "ures"

    low = s.lower()
    if low in ("off", "ki"):
        return 0, "kijelzo KI"
    if low in ("all", "mind"):
        return 0xFF, "minden szegmens (0xFF)"

    # Nyers bajt: "raw 90", "raw 0x5a", "0x5a", "bit 3"
    if low.startswith("bit"):
        try:
            b = int(low[3:].strip())
            if 0 <= b <= 7:
                return (1 << b), f"bit {b} bekapcsolva"
            else:
                return None, "a bit erteke 0 es 7 kozott kell legyen"
        except ValueError:
            return None, "ervenytelen bit szam"

    if low.startswith("raw"):
        low = low[3:].strip()
    if low.startswith("0x") or low.startswith("raw"):
        try:
            val = int(low, 0) & 0xFF
            return val, f"nyers 0x{val:02X}"
        except ValueError:
            return None, f"ervenytelen nyers ertek: '{s}'"

    # Szegmens-lista (tartalmaz vesszot, vagy onmagaban egy szegmens-nev)
    upper = s.upper()
    parts = [p.strip() for p in upper.split(",") if p.strip()]
    if len(parts) > 1 or (len(parts) == 1 and parts[0] in SEG_BITS):
        bad = [p for p in parts if p not in SEG_BITS]
        if bad:
            return None, f"ismeretlen szegmens: {', '.join(bad)} (A-G, DP)"
        return seg_byte(parts), "szegmensek: " + "+".join(parts)

    # Token kijelzeshez, opcionalis vegi ponttal
    dot = s.endswith(".")
    base = s[:-1] if dot else s

    segs = None
    label = None
    if base in DIGITS:
        segs = list(DIGITS[base])
        label = f"szam {base}"
    elif base.upper() in CHARS:
        segs = list(CHARS[base.upper()])
        label = f"karakter {base.upper()}"
    else:
        return None, f"ismeretlen bemenet: '{s}'"

    if dot:
        segs.append('DP')
        label += " + pont"

    return seg_byte(segs), label


HELP = """
Mit irhatsz be:
  0-9            szamjegy (pl. 7)
  7.             szamjegy ponttal (tizedespont)
  H C P E F L U O - _   karakterek
  A,B,G          szegmensek vesszovel felsorolva (A B C D E F G DP)
  bit 0-7        egyes bitek tesztelese (pl. bit 2)
  meres          automatikus szegmens-kereso program
  all / off      minden be / minden ki
  raw 90 / 0x5A  nyers bajt (0-255)
  ?              ez a sugo
  q              kilepes
""".rstrip()


def run_helper():
    port = find_esp32_port()
    
    print("\nValassz sebesseget (Baud rate):")
    print("  [1] 115200 (alapertelmezett)")
    print("  [2] 9600")
    print("  [3] 921600 (gyors ESP32-S3/C3)")
    baud_choice = input("Valassz (1-3) vagy Enter [1]: ").strip()
    baud = 115200
    if baud_choice == "2": baud = 9600
    if baud_choice == "3": baud = 921600

    print(f"--- Kijelzo Konzol ({baud}) ---")
    print(f"Csatlakozas a(z) {port} porthoz...")

    try:
        ser = serial.Serial(port, baud, timeout=0.5)
        # ESP32 Standard Reset Sequence
        print("Hardveres reset vegrehajtasa...")
        ser.dtr = False 
        ser.rts = True
        time.sleep(0.1)
        ser.rts = False
        time.sleep(0.5)
        ser.dtr = True
        time.sleep(0.5)
    except Exception as e:
        print(f"\nHiba a port megnyitasakor: {e}")
        print("Ellenorizd, hogy a megfelelo portot valasztottad-e, es be van-e zarva az Arduino Serial Monitor!")
        return

    try:
        if not wait_for_ready(ser):
            print("\nFIGYELEM: Nem sikerult biztos kapcsolatot letesiteni.")
            print("Megprobaljuk a parancskuldest, de lehet, hogy nem lesz hatasa.\n")
        else:
            print("ESP32 keszen all.\n")

        ser.reset_input_buffer()
        print(HELP)
        print()

        while True:
            text = input("Mit irjak ki? > ")
            cmd = text.strip().lower()
            if cmd in ("q", "quit", "exit", "kilep"):
                break
            if cmd in ("?", "help", "sugo"):
                print(HELP)
                continue

            if cmd == "meres":
                print("\n--- Automatikus Szegmens Kereso ---")
                print("Vegigegyunk a 0-7 biteken. Mindegyiknel ird be, melyik szegmens vilagit!")
                print("Lehetosegek: A, B, C, D, E, F, G, DP vagy ures Enter ha semmi.\n")
                
                results = {}
                for b in range(8):
                    val = (1 << b)
                    ser.write(f"VAL:{val}\n".encode())
                    ser.flush()
                    print(f"[{b}. bit aktiv] (Ertek: 0x{val:02X})")
                    ans = input(f"  Melyik szegmens vilagit? > ").strip().upper()
                    if ans:
                        results[ans] = b
                
                print("\nKesz! Itt a javasolt SEG_BITS tabla:\n")
                print("SEG_BITS = {")
                for s in sorted("ABCDEFGP"):
                    name = s if s != 'P' else 'DP'
                    bit = results.get(name, "?")
                    print(f"    '{name}': {bit},")
                print("}")
                print("\nMasold le ezt a tablat, vagy kuldd el nekem, es frissitem a kodot!\n")
                ser.write(b"VAL:0\n") # Kikapcsoljuk a teszt vegen
                continue

            value, label = parse_input(text)
            if value is None:
                print(f"  Hiba: {label}. Ird be: ? a sugohoz.")
                continue

            ser.reset_input_buffer()
            # Probaljuk meg tobbfele sorvegzodessel
            # A firmware "VAL:" formatumot var
            ser.write(f"VAL:{value}\n".encode())
            ser.flush()
            
            # Varjunk egy kicsit, mert a firmware mostantol noInterrupts-ot hasznalhat
            time.sleep(0.1)
            
            # A firmware "Diagnosztika" vagy "Bit" szavakat is kuldhet
            confirm = read_lines(ser, timeout=1.5, match="VAL:", echo=True)
            shown = f"0x{value:02X}"
            if confirm:
                print(f"  -> {label}  ({shown})   [ESP OK]")
            else:
                # Ha nem jott valasz, probaljuk meg megegyszer \r\n-nel
                ser.write(f"VAL:{value}\r\n".encode())
                ser.flush()
                confirm = read_lines(ser, timeout=1, match="VAL:", echo=True)
                if confirm:
                    print(f"  -> {label}  ({shown})   [ESP OK (CRLF)]")
                else:
                    print(f"  -> {label}  ({shown})   (nincs valasz az ESP-tol, de a parancs kikuldve)")

        ser.write(b"OFF\n")
        read_lines(ser, timeout=2)
        ser.close()
        print("Kilepes. Kijelzo kikapcsolva.")

    except (KeyboardInterrupt, EOFError):
        try:
            ser.write(b"OFF\n")
            ser.close()
        except Exception:
            pass
        print("\nMegszakitva.")
    except Exception as e:
        print(f"\nHiba tortent: {e}")
        try:
            ser.close()
        except Exception:
            pass


if __name__ == "__main__":
    run_helper()
