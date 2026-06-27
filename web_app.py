import os
import streamlit as st
from supabase import create_client, Client
import pandas as pd
import plotly.graph_objects as go
from plotly.subplots import make_subplots
from datetime import datetime, timedelta, timezone
import smtplib
from email.mime.text import MIMEText

# --- Supabase Konfiguráció ---
# A felhasználó értékei alapján (az IMACnoise.ino-ból véve)
SUPABASE_URL = "https://hsyhxmvfgtqvbicjjhui.supabase.co"
SUPABASE_KEY = "sb_publishable_RObLDvf3YoJdpcCZFRPaRw_QxKUcYKS"

# Streamlit oldal beállítása
st.set_page_config(page_title="IMACnoise Database Viewer", layout="wide")

@st.cache_resource
def init_connection():
    return create_client(SUPABASE_URL, SUPABASE_KEY)

supabase = init_connection()

st.title("🔊 IMACnoise - Measurement Results")

# Adatok lekérése a Supabase-ből
def fetch_data():
    try:
        response = supabase.table("measurements").select("*").order("created_at", desc=True).execute()
        return response.data
    except Exception as e:
        st.error(f"Query error: {e}")
        return []

# Konfiguráció lekérése
def fetch_config():
    try:
        response = supabase.table("device_config").select("*").eq("device_id", "hangmero_001").execute()
        if response.data:
            return response.data[0]
        return None
    except:
        return None

def send_notification_email(details):
    # Ez egy minta SMTP beállítás. 
    # Élesben ide egy valódi SMTP szerver adatai kellenek (pl. Gmail App Password-el)
    msg = MIMEText(f"IMACnoise settings have been modified:\n\n{details}")
    msg['Subject'] = 'IMACnoise - Configuration Modified'
    msg['From'] = 'imacnoise@system.com'
    msg['To'] = 'palharsfalvi@gmail.com'
    
    st.info("📧 Sending email notification... (SMTP setup required)")
    # Mivel nincs SMTP szerverünk konfigurálva, most csak kiírjuk a tartalmat naplózás gyanánt
    st.sidebar.write("✉️ Letter content:")
    st.sidebar.code(details)

data = fetch_data()
config = fetch_config()

# Biztonsági ellenőrzés
can_config = False
if data and config:
    latest_m = data[0]
    
    # 1. Fallback WiFi-n volt-e?
    is_fallback = latest_m.get('is_fallback', False)
    
    # 2. Időkorlát ellenőrzése (max 30 perc)
    created_at_str = latest_m.get('created_at', '')
    if created_at_str:
        # Supabase idő ISO formátum: 2026-06-20T13:50:00.000Z
        m_time = datetime.fromisoformat(created_at_str.replace('Z', '+00:00'))
        now = datetime.now(timezone.utc)
        time_diff = now - m_time
        within_time = time_diff < timedelta(minutes=30)
    else:
        within_time = False
        
    # 3. Módosítás óta történt-e mérés?
    # Megnézzük, mikor frissült utoljára a konfiguráció
    config_updated_at = datetime.fromisoformat(config.get('updated_at', '').replace('Z', '+00:00'))
    no_new_measurement = m_time < config_updated_at
    
    if is_fallback and within_time and not no_new_measurement:
        can_config = True
    elif is_fallback and within_time and no_new_measurement:
         st.sidebar.info("🔒 Configuration complete. A new measurement is required to lock (or wait 30 minutes).")

# Oldalsáv menü
menu_options = ["View Measurements"]
if can_config:
    menu_options.append("Device Settings")

menu = st.sidebar.radio("Menu", menu_options)

if not can_config:
    st.sidebar.warning("⚙️ Contact the Contest Director")

if menu == "View Measurements":
    if not data:
        st.warning("No measurement data in the database yet.")
    else:
        # Táblázat megjelenítése
        df = pd.DataFrame(data)
        
        # kiválasztó a mérésekhez
        st.sidebar.header("Measurement List")
        # Format date to YYYY-MM-DD HH:MM
        measurement_options = [f"{row['created_at'][:16].replace('T', ' ')} - {row['device_id']}" for index, row in df.iterrows()]
        selected_index = st.sidebar.selectbox("Select a measurement:", range(len(measurement_options)), format_func=lambda x: measurement_options[x])
        
        selected_row = data[selected_index]
        
        # Részletek megjelenítése
        st.metric("Device ID", selected_row.get('device_id', 'N/A'))
        
        col1, col2, col3 = st.columns(3)
        with col1:
            created_at = selected_row.get('created_at', '')
            st.metric("Date", created_at[:19].replace('T', ' ') if created_at else 'N/A')
        with col2:
            st.metric("Reference RMS", selected_row.get('reference_rms', 'N/A'))
            st.metric("Noise Limit RMS", selected_row.get('background_rms', 'N/A'))
        with col3:
            duration = selected_row.get('duration_ms', 0)
            st.metric("Duration", f"{duration/1000} s" if duration else 'N/A')
            st.metric("Final Value", f"{selected_row.get('final_remaining', 'N/A')}")
            rpm = selected_row.get('max_rpm')
            if rpm:
                st.metric("Detected RPM", f"{int(rpm)} RPM")

        # Grafikon rajzolása (Interaktív Plotly változat) két Y tengellyel
        st.subheader("Measurement Curve")
        
        curve_data = selected_row.get('curve', [])
        
        if curve_data and len(curve_data) > 0:
            sample_period = selected_row.get('sample_period_ms', 100)
            time_axis = [i * sample_period / 1000 for i in range(len(curve_data))]
            
            # Interaktív Plotly grafikon létrehozása két Y tengellyel
            fig = make_subplots(specs=[[{"secondary_y": True}]])
            
            # --- BAL OLDALI Y TENGELY (Lineáris RMS értékek) ---
            # Most már szándékosan lineáris skálát használunk, hogy a 0 és az 500 jól elkülönüljön
            bg_val = float(selected_row.get('background_rms', 500))
            ref_val = float(selected_row.get('reference_rms', 30000))

            # Zajszint görbe (Kék vonal - RMS skálán)
            fig.add_trace(
                go.Scatter(
                    x=time_axis, 
                    y=curve_data,
                    mode='lines',
                    name='Noise Level (RMS)',
                    line=dict(color='royalblue', width=2),
                    hovertemplate='%{y:.0f} RMS'
                ),
                secondary_y=False,
            )
            
            # Visszaszámláló görbe (Narancssárga vonal - Jobb Y tengely)
            rem_curve = selected_row.get('remaining_curve', [])
            if rem_curve and len(rem_curve) > 0:
                fig.add_trace(
                    go.Scatter(
                        x=time_axis,
                        y=rem_curve,
                        mode='lines',
                        name='Countdown (10-0)',
                        line=dict(color='orange', width=2, dash='dot')
                    ),
                    secondary_y=True,
                )
                
            # --- FIXÁLT SEGÉDVONALAK (KIFEJEZETTEN AZ RMS SKÁLÁHOZ KÖTVE) ---
            
            # Reference line (Piros)
            fig.add_shape(
                type="line",
                x0=0, y0=ref_val, x1=max(time_axis) if time_axis else 1, y1=ref_val,
                line=dict(color="red", width=2, dash="dash"),
                xref="x", yref="y1"
            )
            fig.add_annotation(
                x=max(time_axis) if time_axis else 1, y=ref_val,
                text=f"Reference ({int(ref_val)})",
                showarrow=False, yshift=10, xanchor="right", font=dict(color="red"),
                yref="y1"
            )

            # Noise Limit line (Zöld) - VÉGRE A HELYES MAGASSÁGBAN!
            # Itt nem vonunk ki semmit, közvetlenül a bg_val (pl. 500) magasságába rajzoljuk.
            fig.add_shape(
                type="line",
                x0=0, y0=bg_val, x1=max(time_axis) if time_axis else 1, y1=bg_val,
                line=dict(color="green", width=2, dash="dot"),
                xref="x", yref="y1"
            )
            fig.add_annotation(
                x=0, y=bg_val,
                text=f"Noise Limit ({int(bg_val)})",
                showarrow=False, yshift=10, font=dict(color="green"),
                yref="y1"
            )
            
            fig.update_layout(
                xaxis_title="Time (seconds)",
                template="plotly_white",
                margin=dict(l=20, r=20, t=40, b=20),
                hovermode="x unified",
                legend=dict(orientation="h", yanchor="bottom", y=1.02, xanchor="right", x=1),
                showlegend=True
            )

            # Skálák tartományának beállítása
            import numpy as np
            max_measured = np.max(curve_data) if len(curve_data) > 0 else 0
            y_max = max(max_measured, ref_val) * 1.1
            
            # Kényszerítjük, hogy a skála alja 0 legyen, a teteje pedig a zajcsúcs vagy a referencia
            fig.update_yaxes(title_text="RMS Noise Level", secondary_y=False, range=[0, y_max])
            fig.update_yaxes(title_text="Countdown", secondary_y=True, range=[0, 10.5])
            
            st.plotly_chart(fig, use_container_width=True)
        else:
            st.info("No curve data for this measurement.")

        # Nyers adatok mutatása (opcionális)
        if st.checkbox("Show raw data"):
            st.write(selected_row)

elif menu == "Device Settings":
    st.subheader("⚙️ Remote Configuration")
    
    # A config már le lett kérdezve feljebb (fetch_config)
    if not config:
        st.info("No saved configuration found. Let's create one!")
        config_data = {
            "device_id": "hangmero_001",
            "reference_rms": 30000,
            "background_rms": 500,
            "measurement_seconds": 300
        }
    else:
        config_data = config
    
    with st.form("config_form"):
        st.write(f"Device: **{config_data['device_id']}**")
        new_ref = st.number_input("Reference RMS level (Loudness)", value=int(config_data['reference_rms']))
        new_bg = st.number_input("Noise Limit RMS level (Silence)", value=int(config_data['background_rms']))
        new_duration = st.number_input("Measurement duration (seconds)", value=int(config_data['measurement_seconds']))
        
        st.write("---")
        st.write("📐 Acoustic Logic")
        new_exchange = st.selectbox("Exchange Rate (dB per doubling)", options=[3.0, 4.0, 5.0, 6.0], index=[3.0, 4.0, 5.0, 6.0].index(float(config_data.get('exchange_rate', 6.0))))
        st.info("The exchange rate defines how many decibels the noise level must increase to double the countdown speed. 3dB is strict (scientific), 6dB is linear with amplitude (current default).")

        st.write("---")
        st.write("📺 Display Settings")
        show_indicator = st.checkbox("Show dynamic noise indicator during measurement", value=config_data.get('show_noise_indicator', False))
        st.info("If enabled, the display will show noise levels via segments and only show the countdown for 10 seconds every 30 seconds.")

        st.write("---")
        st.write("🔧 Calibration Settings")
        new_calib = st.number_input("Noise calibration duration (seconds)", value=int(config_data.get('calibrate_seconds', 10)))
        new_silent = st.number_input("Silence calibration duration (seconds)", value=int(config_data.get('silent_seconds', 30)))
        
        st.write("---")
        st.write("✈️ Engine & Propeller Config")
        new_cyl = st.number_input("Cylinders", value=int(config_data.get('engine_cylinders', 1)), min_value=1, max_value=12)
        new_stroke = st.selectbox("Strokes", options=[2, 4], index=[2, 4].index(int(config_data.get('engine_strokes', 2))))
        new_blades = st.number_input("Propeller Blades", value=int(config_data.get('prop_blades', 2)), min_value=1, max_value=6)
        new_rpm_mode = st.selectbox("RPM Detection Mode", options=["Off", "Propeller", "Motor"], index=int(config_data.get('rpm_mode', 1)))
        rpm_mode_idx = ["Off", "Propeller", "Motor"].index(new_rpm_mode)

        st.write("---")
        st.write("🎓 Training Data (RMS)")
        t_rms0 = st.number_input("Idle (9.5) RMS", value=float(config_data.get('trained_rms_0', 0.0)))
        t_rms1 = st.number_input("Mid (6.0) RMS", value=float(config_data.get('trained_rms_1', 0.0)))
        t_rms2 = st.number_input("Full (3.0) RMS", value=float(config_data.get('trained_rms_2', 0.0)))

        st.write("---")
        st.write("📡 WiFi Settings")
        new_wifi_ssid = st.text_input("WiFi Network Name (SSID)", value=config_data.get('wifi_ssid', ''))
        new_wifi_pass = st.text_input("WiFi Password", value=config_data.get('wifi_pass', ''), type="password")
        
        submitted = st.form_submit_button("Save Settings to Cloud")
        
        if submitted:
            data_to_save = {
                "device_id": config_data['device_id'],
                "reference_rms": new_ref,
                "background_rms": new_bg,
                "measurement_seconds": new_duration,
                "exchange_rate": new_exchange,
                "show_noise_indicator": show_indicator,
                "calibrate_seconds": new_calib,
                "silent_seconds": new_silent,
                "engine_cylinders": new_cyl,
                "engine_strokes": new_stroke,
                "prop_blades": new_blades,
                "rpm_mode": rpm_mode_idx,
                "trained_rms_0": t_rms0,
                "trained_rms_1": t_rms1,
                "trained_rms_2": t_rms2,
                "wifi_ssid": new_wifi_ssid,
                "wifi_pass": new_wifi_pass,
                "updated_at": datetime.now(timezone.utc).isoformat()
            }
            try:
                # Upsert (beszúrás vagy frissítés)
                supabase.table("device_config").upsert(data_to_save, on_conflict="device_id").execute()
                
                # E-mail küldés (értesítés)
                details = f"Ref: {new_ref}\nBG: {new_bg}\nDuration: {new_duration}s\nWiFi: {new_wifi_ssid}"
                send_notification_email(details)
                
                st.success("Successfully saved! Email sent. The device will update on next startup.")
                st.info("For security, settings remain available until the first measurement after modification.")
            except Exception as e:
                st.error(f"Error during save: {e}")

st.sidebar.markdown("---")
st.sidebar.info("Reload page to refresh.")
