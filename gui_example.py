import serial
import matplotlib.pyplot as plt
import time

# Állítsd be a megfelelő portot! (pl. 'COM3' vagy '/dev/ttyUSB0')
SERIAL_PORT = 'COM4' 
BAUD_RATE = 115200

def fetch_data():
    try:
        ser = serial.Serial(SERIAL_PORT, BAUD_RATE, timeout=2)
        time.sleep(2)  # Várjunk az ESP32 újraindulására (ha van)
        
        print(f"Adatok lekérése a(z) {SERIAL_PORT} portról...")
        ser.write(b"DUMP\n")
        ser.flush()
        
        data_rms = []
        data_rem = []
        ref_rms = 0
        bg_rms = 0
        started = False
        
        start_time = time.time()
        while True:
            line = ser.readline().decode('utf-8', errors='replace').strip()
            
            if not line:
                if time.time() - start_time > 10 and not started:
                    print("Timeout: Nem érkezett válasz az eszköztől.")
                    break
                continue
            
            print(f"DEBUG: {line}")
            
            if "--- START HISTORY ---" in line:
                print("Adatfolyam elindult...")
                started = True
                continue
            
            if "--- END HISTORY ---" in line:
                print("Adatfolyam befejeződött.")
                break
                
            if started:
                if line.startswith("REF:"):
                    ref_rms = int(line.split(":")[1])
                elif line.startswith("BG:"):
                    bg_rms = int(line.split(":")[1])
                elif line.startswith("POINTS:"):
                    continue
                else:
                    try:
                        if "," in line:
                            parts = line.split(",")
                            val_rms = int(parts[0])
                            val_rem = int(parts[1]) / 10.0
                            data_rms.append(val_rms)
                            data_rem.append(val_rem)
                        else:
                            data_rms.append(int(line))
                            data_rem.append(0)
                    except ValueError:
                        pass
        
        ser.close()
        return data_rms, data_rem, ref_rms, bg_rms
    except Exception as e:
        print(f"Hiba: {e}")
        return None, None

def plot_data(rms_data, rem_data, ref_rms, bg_rms):
    if not rms_data:
        print("Nincs adat a megjelenítéshez.")
        return
        
    # Idővonal másodpercekben (100ms-os ablakok)
    times = [i * 0.1 for i in range(len(rms_data))]
    
    fig, ax1 = plt.subplots(figsize=(12, 6))
    
    # Első tengely: RMS
    color = 'tab:blue'
    ax1.set_xlabel('Idő (másodperc)')
    ax1.set_ylabel('RMS Érték', color=color)
    ax1.plot(times, rms_data, color=color, label='Zajszint (RMS)')
    ax1.tick_params(axis='y', labelcolor=color)
    ax1.axhline(y=ref_rms, color='r', linestyle='--', alpha=0.6, label=f'Referencia ({ref_rms})')
    ax1.axhline(y=bg_rms, color='g', linestyle=':', alpha=0.6, label=f'Alapzaj ({bg_rms})')
    
    # Második tengely: Hátralévő érték (Display)
    ax2 = ax1.twinx()
    color = 'tab:orange'
    ax2.set_ylabel('Kijelző értéke (visszaszámláló)', color=color)
    ax2.plot(times, rem_data, color=color, linestyle='-', linewidth=2, label='Visszaszámláló')
    ax2.tick_params(axis='y', labelcolor=color)
    ax2.set_ylim(-0.5, 10.5) # Fix skála a kijelzőnek
    
    plt.title('IMACnoise Mérési Grafikon (Alapzaj kompenzációval)')
    fig.tight_layout()
    ax1.grid(True, which='both', linestyle='--', alpha=0.5)
    
    # Összevont jelmagyarázat
    lines, labels = ax1.get_legend_handles_labels()
    lines2, labels2 = ax2.get_legend_handles_labels()
    ax1.legend(lines + lines2, labels + labels2, loc='upper right')
    
    plt.show()

if __name__ == "__main__":
    rms, rem, ref, bg = fetch_data()
    if rms:
        print(f"Letöltve {len(rms)} adatpont.")
        plot_data(rms, rem, ref, bg)
