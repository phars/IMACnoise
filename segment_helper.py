import serial
import serial.tools.list_ports
import time

def find_esp32_port():
    ports = list(serial.tools.list_ports.comports())
    for port in ports:
        if "USB" in port.description or "UART" in port.description or "CP210" in port.description or "CH340" in port.description:
            return port.device
    return "COM4"

def run_helper():
    port = find_esp32_port()
    print(f"--- Kijelzo Szegmens Seged ---")
    print(f"Csatlakozas a(z) {port} porthoz...")
    
    try:
        ser = serial.Serial(port, 115200, timeout=1)
        time.sleep(2)  # ESP32 reboot varas
        ser.flushInput()
        
        print("\nEz a program segit meghatarozni, hogy melyik bit melyik szegmenshez tartozik.")
        print("Minden lepesben bekapcsolunk egy bitet a shift regiszterben.")
        print("Ird be, melyik szegmens vilagit (A, B, C, D, E, F, G, DP).")
        
        results = {}
        segments = ['A', 'B', 'C', 'D', 'E', 'F', 'G', 'DP']
        
        for bit in range(8):
            print(f"\n[{bit}. bit tesztelese...]")
            ser.write(f"BIT:{bit}\n".encode())
            time.sleep(0.5)
            
            val = input(f"Melyik szegmens vilagit? (Vagy 'n' ha semmi): ").strip().upper()
            if val in segments:
                results[val] = bit
            elif val == 'N':
                print(f"Bit {bit} kihagyva.")
        
        ser.write(b"OFF\n")
        ser.close()
        
        print("\n--- ELKESZULT TABLAZAT ---")
        print("Masold be ezeket a definiciokat az IMACnoise.ino-ba:\n")
        
        for seg in segments:
            bit = results.get(seg, "HIANYZIK")
            if bit != "HIANYZIK":
                print(f"#define SEG_{seg:<2}  (1 << {bit})")
            else:
                print(f"#define SEG_{seg:<2}  (1 << ?) // Nem lett megadva")
                
        print("\nKeszen vagyunk!")
        
    except Exception as e:
        print(f"\nHiba tortent: {e}")
        print("Ellenorizd, hogy be van-e zarva az Arduino Serial Monitor!")

if __name__ == "__main__":
    run_helper()
