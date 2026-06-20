import os
from supabase import create_client, Client

SUPABASE_URL = "https://hsyhxmvfgtqvbicjjhui.supabase.co"
SUPABASE_KEY = "sb_publishable_RObLDvf3YoJdpcCZFRPaRw_QxKUcYKS"

def test_supabase():
    try:
        supabase: Client = create_client(SUPABASE_URL, SUPABASE_KEY)
        print(f"Csatlakozás a {SUPABASE_URL} címhez...")
        
        # Próbáljuk meg lekérdezni a táblát
        response = supabase.table("measurements").select("*", count="exact").limit(5).execute()
        
        print(f"Adatok száma (measurements): {response.count}")
        print(f"Adatok: {response.data}")

        # Próbáljunk meg más táblát keresni, ha van
        # A Supabase Python klienssel nem olyan egyszerű a táblákat listázni, 
        # de hátha van egy 'measurement' (egyes számban)
        try:
            resp2 = supabase.table("measurement").select("*", count="exact").limit(1).execute()
            print(f"Adatok száma (measurement): {resp2.count}")
        except:
            print("Nincs 'measurement' tábla.")

        # Próbáljuk meg lekérdezni az oszlopokat, hátha a sémával van baj
        try:
            print("\nPróba közvetlen lekérdezéssel...")
            res = supabase.table("measurements").select("id").limit(10).execute()
            print(f"Lekérdezett id-k: {res.data}")
        except Exception as e:
            print(f"Hiba a lekérdezésnél: {e}")

        # Új tábla keresés: 'Measurement' (nagybetű)
        try:
            resp3 = supabase.table("Measurement").select("*", count="exact").limit(1).execute()
            print(f"Adatok száma (Measurement): {resp3.count}")
        except:
            print("Nincs 'Measurement' tábla.")

        # Próbáljunk beszúrni egy teszt adatot
        try:
            print("\nTeszt beszúrás próbája...")
            test_data = {
                "device_id": "test_junie",
                "mode": "test",
                "reference_rms": 1234,
                "duration_ms": 1000,
                "sample_period_ms": 100,
                "max_rms": 2000,
                "avg_rms": 1500,
                "final_remaining": 5.0
            }
            # Próbáljuk meg fejléccel, ahogy az ESP32 csinálja
            import requests
            url = f"{SUPABASE_URL}/rest/v1/measurements"
            headers = {
                "apikey": SUPABASE_KEY,
                "Content-Type": "application/json",
                "Prefer": "return=representation"
            }
            r = requests.post(url, json=test_data, headers=headers)
            print(f"Beszúrás HTTP kód: {r.status_code}")
            print(f"Beszúrás válasz: {r.text}")
        except Exception as e:
            print(f"Beszúrás hiba: {e}")
        
    except Exception as e:
        print(f"Hiba történt: {e}")

if __name__ == "__main__":
    test_supabase()
