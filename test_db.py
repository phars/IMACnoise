import json
import urllib.request
import urllib.error

SUPABASE_URL = "https://hsyhxmvfgtqvbicjjhui.supabase.co"
SUPABASE_KEY = "sb_publishable_RObLDvf3YoJdpcCZFRPaRw_QxKUcYKS"

def test_supabase():
    headers = {
        "apikey": SUPABASE_KEY,
        "Authorization": f"Bearer {SUPABASE_KEY}",
        "Content-Type": "application/json",
        "Prefer": "return=representation"
    }

    print(f"Connecting to {SUPABASE_URL}...")

    # 1. Test cloud connection (Same as ESP32 /api/test_cloud: GET select=id)
    try:
        req = urllib.request.Request(f"{SUPABASE_URL}/rest/v1/measurements?select=id&limit=1", headers=headers)
        with urllib.request.urlopen(req) as response:
            body = response.read().decode('utf-8')
            print(f"1. Test Cloud Connection GET status: {response.status}")
            print(f"   Response: {body}")
    except Exception as e:
        print(f"1. Test Cloud Connection GET failed: {e}")

    # 2. Test measurement upload (Full ESP32 payload with all columns)
    test_payload = {
        "device_id": "hangmero_001",
        "mode": "normal",
        "reference_rms": 30000,
        "background_rms": 500,
        "duration_ms": 1000,
        "sample_period_ms": 100,
        "max_rms": 50000,
        "avg_rms": 25000,
        "final_remaining": 7.5,
        "max_rpm": 6500,
        "pilot_number": 1,
        "pilot_name": "Test Pilot",
        "flight_round": "Known 1",
        "max_db_spl": 98.4,
        "avg_db_spl": 92.1,
        "own_model_confidence": 0.95,
        "is_fallback": False,
        "curve": [1000, 2000, 3000, 4000],
        "remaining_curve": [10.0, 9.5, 9.0, 8.5]
    }

    try:
        print("\n2. Testing measurement POST upload...")
        data = json.dumps(test_payload).encode('utf-8')
        req = urllib.request.Request(f"{SUPABASE_URL}/rest/v1/measurements", data=data, headers=headers, method="POST")
        with urllib.request.urlopen(req) as response:
            body = response.read().decode('utf-8')
            print(f"   Upload HTTP status: {response.status}")
            print(f"   Upload response: {body}")
            print("   -> Upload succeeded!")
    except urllib.error.HTTPError as e:
        err_body = e.read().decode('utf-8')
        print(f"   Upload HTTP error: {e.code} {e.reason}")
        print(f"   Server response: {err_body}")
    except Exception as e:
        print(f"   Upload failed: {e}")

if __name__ == "__main__":
    test_supabase()
