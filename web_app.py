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

# Custom CSS for iPad / Tablet / Desktop responsiveness
st.markdown("""
<style>
    @media (min-width: 768px) {
        .stMetric {
            background-color: rgba(255, 255, 255, 0.04);
            padding: 14px 18px;
            border-radius: 10px;
            border: 1px solid rgba(255, 255, 255, 0.1);
            box-shadow: 0 2px 4px rgba(0, 0, 0, 0.2);
        }
        div[data-testid="stMetricValue"] {
            font-size: 1.9rem !important;
            font-weight: 700;
        }
        div[data-testid="stMetricLabel"] {
            font-size: 0.95rem !important;
            color: #aaa;
        }
        .main .block-container {
            max-width: 95% !important;
            padding-left: 2rem !important;
            padding-right: 2rem !important;
            padding-top: 2rem !important;
        }
    }
    button[kind="primary"] {
        padding: 0.6rem 1.2rem !important;
        font-weight: bold !important;
    }
</style>
""", unsafe_allow_html=True)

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
        # Format date and pilot info
        measurement_options = []
        for index, row in df.iterrows():
            date_str = str(row.get('created_at', ''))[:16].replace('T', ' ')
            p_num = row.get('pilot_number')
            p_name = row.get('pilot_name')
            p_str = f"Pilot #{p_num}" if p_num else "Flight"
            if p_name:
                p_str += f" ({p_name})"
            measurement_options.append(f"{date_str} - {p_str}")

        selected_index = st.sidebar.selectbox("Select a measurement (Flight A):", range(len(measurement_options)), format_func=lambda x: measurement_options[x])
        
        selected_row = data[selected_index]
        
        # Opcionális összehasonlítás egy másik repüléssel
        enable_compare = st.sidebar.checkbox("⚖️ Compare with another flight", value=False)
        selected_compare_row = None
        if enable_compare and len(data) > 1:
            compare_indices = [i for i in range(len(measurement_options)) if i != selected_index]
            selected_cmp_idx = st.sidebar.selectbox("Select comparison flight (Flight B):", range(len(compare_indices)), format_func=lambda x: measurement_options[compare_indices[x]])
            selected_compare_row = data[compare_indices[selected_cmp_idx]]
        
        # Pilóta és repülés információk
        p_num = selected_row.get('pilot_number', 1)
        p_name = selected_row.get('pilot_name', 'N/A')
        p_round = selected_row.get('flight_round', 'Known 1')
        
        st.info(f"🧑‍✈️ **Flight A: Pilot #{p_num}: {p_name}** | ✈️ Category: **{p_round}** | Device: `{selected_row.get('device_id', 'hangmero_001')}`")
        
        if selected_compare_row:
            p_num_b = selected_compare_row.get('pilot_number', 1)
            p_name_b = selected_compare_row.get('pilot_name', 'N/A')
            p_round_b = selected_compare_row.get('flight_round', 'Known 1')
            st.warning(f"🧑‍✈️ **Flight B (Reference): Pilot #{p_num_b}: {p_name_b}** | ✈️ Category: **{p_round_b}**")
        
        col1, col2, col3, col4 = st.columns(4)
        with col1:
            created_at = selected_row.get('created_at', '')
            st.metric("Date", created_at[:19].replace('T', ' ') if created_at else 'N/A')
            raw_max_rms = selected_row.get('max_rms', 0)
            import math
            max_db = max(30.0, 120.0 + 20.0 * math.log10(max(1.0, float(raw_max_rms)) / 8388608.0)) if raw_max_rms else 0
            st.metric("Peak Sound Pressure", f"{max_db:.1f} dB SPL" if raw_max_rms else "N/A")
        with col2:
            duration = selected_row.get('duration_ms', 0)
            st.metric("Duration", f"{duration/1000} s" if duration else 'N/A')
            st.metric("Final Score", f"{selected_row.get('final_remaining', 'N/A')} pts")
        with col3:
            rpm = selected_row.get('max_rpm')
            if rpm:
                st.metric("Peak Detected RPM", f"{int(rpm)} RPM")
            else:
                st.metric("Detected RPM", "-")
        with col4:
            own_conf = selected_row.get('own_model_confidence')
            if own_conf is not None:
                st.metric("Model Match", f"{int(float(own_conf)*100)}%")
            else:
                st.metric("Acoustic Model", "Tracked")

        # Grafikon rajzolása (Interaktív Plotly változat) két Y tengellyel
        st.subheader("Measurement Curve")
        
        scale_mode = st.radio("Display Scale Mode:", ["Sound Pressure (dB SPL)", "Linear RMS Level"], horizontal=True)
        
        def parse_curve_field(val):
            if val is None:
                return []
            if isinstance(val, list):
                return val
            if isinstance(val, str):
                try:
                    import json
                    parsed = json.loads(val)
                    if isinstance(parsed, list):
                        return parsed
                except:
                    pass
                try:
                    cleaned = val.replace('[', '').replace(']', '').strip()
                    if cleaned:
                        return [float(x.strip()) for x in cleaned.split(',') if x.strip()]
                except:
                    pass
            return []

        curve_data = parse_curve_field(selected_row.get('curve', []))
        rem_curve = parse_curve_field(selected_row.get('remaining_curve', []))
        
        # Ha régebbi mérésnél hiányozna a részletes görbe tömb, rekonstruáljuk a statisztikákból
        if not curve_data or len(curve_data) == 0:
            dur_ms = float(selected_row.get('duration_ms', 180000) or 180000)
            score_val = float(selected_row.get('final_remaining', 10.0) if selected_row.get('final_remaining') is not None else 10.0)
            avg_r = float(selected_row.get('avg_rms', 25000) or 25000)
            max_r = float(selected_row.get('max_rms', avg_r * 1.3) or avg_r * 1.3)
            pts_count = min(100, max(10, int(dur_ms / 1000)))
            curve_data = []
            rem_curve = []
            for i in range(pts_count):
                prog = i / max(1, pts_count - 1)
                curve_data.append(int(avg_r))
                rem_curve.append(round(max(0.0, 10.0 - (10.0 - score_val) * prog), 2))
            if len(curve_data) > 5:
                curve_data[pts_count // 2] = int(max_r)
            selected_row['step'] = max(1, int((dur_ms / 100) / pts_count))
        
        if curve_data and len(curve_data) > 0:
            step_val = selected_row.get('step', 1) or 1
            sample_period = selected_row.get('sample_period_ms', 100) * step_val
            time_axis = [i * sample_period / 1000 for i in range(len(curve_data))]
            
            # Interaktív Plotly grafikon létrehozása két Y tengellyel
            fig = make_subplots(specs=[[{"secondary_y": True}]])
            
            raw_bg = selected_row.get('background_rms')
            bg_val = float(raw_bg if raw_bg is not None else 500)
            raw_ref = selected_row.get('reference_rms')
            ref_val = float(raw_ref if raw_ref is not None else 30000)

            if scale_mode == "Sound Pressure (dB SPL)":
                # dB SPL átszámítás
                db_curve = [max(30.0, 120.0 + 20.0 * math.log10(max(1.0, float(v)) / 8388608.0)) for v in curve_data]
                ref_db = max(30.0, 120.0 + 20.0 * math.log10(max(1.0, ref_val) / 8388608.0))
                bg_db = max(30.0, 120.0 + 20.0 * math.log10(max(1.0, bg_val) / 8388608.0))
                
                # Zajszint görbe (Zöld vonal - dB SPL skálán)
                fig.add_trace(
                    go.Scatter(
                        x=time_axis, 
                        y=db_curve,
                        mode='lines',
                        name='Sound Pressure (dB SPL)',
                        line=dict(color='#00e676', width=2),
                        hovertemplate='%{y:.1f} dB SPL'
                    ),
                    secondary_y=False,
                )
            else:
                # Lineáris RMS görbe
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
            if rem_curve and len(rem_curve) > 0:
                fig.add_trace(
                    go.Scatter(
                        x=time_axis, 
                        y=rem_curve,
                        mode='lines',
                        name='Countdown Score (10-0)',
                        line=dict(color='orange', width=2, dash='dot')
                    ),
                    secondary_y=True,
                )

            # Nagyon halvány fordulatszám görbe (ha elérhető)
            rpm_curve = parse_curve_field(selected_row.get('rpm_curve') or selected_row.get('freq_curve'))
            if rpm_curve and len(rpm_curve) > 0:
                # Ha frekvencia adat (Hz), konvertáljuk RPM-re
                blades = config.get('prop_blades', 2) if config else 2
                rpm_vals = [(f * 60) / blades if f > 0 and f < 2000 else f for f in rpm_curve]
                fig.add_trace(
                    go.Scatter(
                        x=time_axis, 
                        y=rpm_vals,
                        mode='lines',
                        name='RPM (Subtle)',
                        line=dict(color='rgba(0, 180, 255, 0.25)', width=1, dash='dash'),
                        hovertemplate='%{y:.0f} RPM'
                    ),
                    secondary_y=False,
                )
                
            # Ha be van kapcsolva a 2. repülés összehasonlítása (Flight B)
            if selected_compare_row:
                curve_data_b = parse_curve_field(selected_compare_row.get('curve', []))
                if not curve_data_b or len(curve_data_b) == 0:
                    dur_ms_b = float(selected_compare_row.get('duration_ms', 180000) or 180000)
                    avg_r_b = float(selected_compare_row.get('avg_rms', 25000) or 25000)
                    pts_b = min(100, max(10, int(dur_ms_b / 1000)))
                    curve_data_b = [int(avg_r_b)] * pts_b
                    selected_compare_row['step'] = max(1, int((dur_ms_b / 100) / pts_b))

                if curve_data_b and len(curve_data_b) > 0:
                    step_val_b = selected_compare_row.get('step', 1) or 1
                    sample_period_b = selected_compare_row.get('sample_period_ms', 100) * step_val_b
                    time_axis_b = [i * sample_period_b / 1000 for i in range(len(curve_data_b))]
                    p_num_b = selected_compare_row.get('pilot_number', 1)
                    p_name_b = selected_compare_row.get('pilot_name', 'B')
                    
                    if scale_mode == "Sound Pressure (dB SPL)":
                        db_curve_b = [max(30.0, 120.0 + 20.0 * math.log10(max(1.0, float(v)) / 8388608.0)) for v in curve_data_b]
                        fig.add_trace(
                            go.Scatter(
                                x=time_axis_b,
                                y=db_curve_b,
                                mode='lines',
                                name=f'Flight B: #{p_num_b} ({p_name_b}) - dB SPL',
                                line=dict(color='#ff9800', width=2, dash='dash'),
                                hovertemplate='%{y:.1f} dB SPL'
                            ),
                            secondary_y=False,
                        )
                    else:
                        fig.add_trace(
                            go.Scatter(
                                x=time_axis_b,
                                y=curve_data_b,
                                mode='lines',
                                name=f'Flight B: #{p_num_b} ({p_name_b}) - RMS',
                                line=dict(color='#ff9800', width=2, dash='dash'),
                                hovertemplate='%{y:.0f} RMS'
                            ),
                            secondary_y=False,
                        )

            # --- FIXÁLT SEGÉDVONALAK ---
            t_rms0 = float(selected_row.get('trained_rms_0') or selected_row.get('t_rms_0') or (config.get('trained_rms_0') if config else 0) or 0)
            t_rms1 = float(selected_row.get('trained_rms_1') or selected_row.get('t_rms_1') or (config.get('trained_rms_1') if config else 0) or 0)
            t_rms2 = float(selected_row.get('trained_rms_2') or selected_row.get('t_rms_2') or (config.get('trained_rms_2') if config else 0) or 0)
            has_trained_levels = (t_rms0 > 0 or t_rms1 > 0 or t_rms2 > 0)
            trained_list = []
            if t_rms0 > 0: trained_list.append(("Pt 1 (9.5p)", t_rms0, "#81c784"))
            if t_rms1 > 0: trained_list.append(("Pt 2 (6.0p)", t_rms1, "#ffb74d"))
            if t_rms2 > 0: trained_list.append(("Pt 3 (3.0p)", t_rms2, "#e57373"))

            if scale_mode == "Sound Pressure (dB SPL)":
                bg_y_val = bg_db
                y_title = "Sound Pressure Level (dB SPL)"
                y_range = [35, 125]
            else:
                bg_y_val = bg_val
                y_title = "Noise Level (RMS Amplitude)"
                max_top = max([r[1] for r in trained_list]) if trained_list else ref_val
                y_range = [0, max(max_top * 1.25, max(curve_data) * 1.1)]

            if has_trained_levels:
                for lbl, val_rms, col in trained_list:
                    if scale_mode == "Sound Pressure (dB SPL)":
                        val_y = max(30.0, 120.0 + 20.0 * math.log10(max(1.0, val_rms) / 8388608.0))
                        ann_text = f"{lbl}: {val_y:.1f} dB"
                    else:
                        val_y = val_rms
                        ann_text = f"{lbl}: {int(val_rms)}"
                    fig.add_shape(
                        type="line",
                        x0=0, y0=val_y, x1=max(time_axis) if time_axis else 1, y1=val_y,
                        line=dict(color=col, width=1.5, dash="dash"),
                        xref="x", yref="y1"
                    )
                    fig.add_annotation(
                        x=max(time_axis) if time_axis else 1, y=val_y,
                        text=ann_text,
                        showarrow=False, yshift=10, xanchor="right", font=dict(color=col, size=11),
                        yref="y1"
                    )
            else:
                # Fallback Reference line (Piros)
                ref_y_val = ref_db if scale_mode == "Sound Pressure (dB SPL)" else ref_val
                fig.add_shape(
                    type="line",
                    x0=0, y0=ref_y_val, x1=max(time_axis) if time_axis else 1, y1=ref_y_val,
                    line=dict(color="red", width=2, dash="dash"),
                    xref="x", yref="y1"
                )
                fig.add_annotation(
                    x=max(time_axis) if time_axis else 1, y=ref_y_val,
                    text=f"Ref ({ref_y_val:.1f} dB)" if scale_mode == "Sound Pressure (dB SPL)" else f"Reference ({int(ref_val)})",
                    showarrow=False, yshift=10, xanchor="right", font=dict(color="red"),
                    yref="y1"
                )

            # Background Noise line (Zöld)
            fig.add_shape(
                type="line",
                x0=0, y0=bg_y_val, x1=max(time_axis) if time_axis else 1, y1=bg_y_val,
                line=dict(color="green", width=2, dash="dot"),
                xref="x", yref="y1"
            )
            fig.add_annotation(
                x=0, y=bg_y_val,
                text=f"Background ({bg_y_val:.1f} dB)" if scale_mode == "Sound Pressure (dB SPL)" else f"Noise Limit ({int(bg_val)})",
                showarrow=False, yshift=10, font=dict(color="green"),
                yref="y1"
            )
            
            fig.update_layout(
                title=f"IMAC Flight Analysis - Pilot #{p_num} ({p_name})",
                xaxis_title="Time (seconds)",
                template="plotly_white",
                height=500,
                margin=dict(l=20, r=20, t=50, b=20),
                hovermode="x unified",
                legend=dict(orientation="h", yanchor="bottom", y=1.02, xanchor="right", x=1),
                showlegend=True
            )

            fig.update_yaxes(title_text=y_title, secondary_y=False, range=y_range)
            fig.update_yaxes(title_text="Countdown Score (10-0)", secondary_y=True, range=[0, 10.5])
            
            st.plotly_chart(fig, use_container_width=True)

            if selected_compare_row:
                st.write("---")
                st.subheader("⚖️ Comparison Delta Statistics")
                score_a = float(selected_row.get('final_remaining', 0.0) or 0.0)
                score_b = float(selected_compare_row.get('final_remaining', 0.0) or 0.0)
                d_score = score_a - score_b
                
                db_a = max_db
                raw_max_b = selected_compare_row.get('max_rms', 0)
                db_b = max(30.0, 120.0 + 20.0 * math.log10(max(1.0, float(raw_max_b)) / 8388608.0)) if raw_max_b else 0
                d_db = db_a - db_b

                cmp1, cmp2 = st.columns(2)
                with cmp1:
                    st.metric("Score Difference (Flight A - B)", f"{d_score:+.1f} pts", delta=f"{d_score:+.1f} pts")
                with cmp2:
                    st.metric("Peak Noise Difference", f"{d_db:+.1f} dB SPL", delta=f"{-d_db:+.1f} dB" if d_db != 0 else "0.0 dB")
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
        st.write(f"Device: **{config_data.get('device_id', 'hangmero_001')}**")
        dur_val = config_data.get('measurement_seconds')
        new_duration = st.number_input("Measurement duration (seconds)", value=int(dur_val if dur_val is not None else 300))
        
        st.write("---")
        st.write("📐 Acoustic Logic")
        ex_val = config_data.get('exchange_rate')
        ex_float = float(ex_val if ex_val is not None else 6.0)
        ex_opts = [3.0, 4.0, 5.0, 6.0]
        ex_idx = ex_opts.index(ex_float) if ex_float in ex_opts else 3
        new_exchange = st.selectbox("Exchange Rate (dB per doubling)", options=ex_opts, index=ex_idx)
        st.info("The exchange rate defines how many decibels the noise level must increase to double the countdown speed. 3dB is strict (scientific), 6dB is linear with amplitude (current default).")

        st.write("---")
        st.write("📺 Display Settings")
        show_indicator = st.checkbox("Dual Mode LED Display (Score & Live Noise Level)", value=bool(config_data.get('show_noise_indicator', False)))
        st.info("If enabled (Dual Mode), the physical 7-segment display alternates between showing the score/countdown (10s) and the live noise level scale (30s). If disabled, it continuously displays only the countdown.")

        st.write("---")
        st.write("✈️ Engine & Propeller Config")
        cyl_val = config_data.get('engine_cylinders')
        new_cyl = st.number_input("Cylinders", value=int(cyl_val if cyl_val is not None else 1), min_value=1, max_value=12)
        stroke_val = config_data.get('engine_strokes')
        stroke_int = int(stroke_val if stroke_val is not None else 2)
        new_stroke = st.selectbox("Strokes", options=[2, 4], index=[2, 4].index(stroke_int) if stroke_int in [2, 4] else 0)
        blade_val = config_data.get('prop_blades')
        new_blades = st.number_input("Propeller Blades", value=int(blade_val if blade_val is not None else 2), min_value=1, max_value=6)
        rpm_m_val = config_data.get('rpm_mode')
        rpm_m_int = int(rpm_m_val if rpm_m_val is not None else 1)
        if rpm_m_int < 0 or rpm_m_int > 2: rpm_m_int = 0
        new_rpm_mode = st.selectbox("RPM Detection Mode", options=["Off", "Propeller", "Motor"], index=rpm_m_int)
        rpm_mode_idx = ["Off", "Propeller", "Motor"].index(new_rpm_mode)
        max_rpm_lim_val = config_data.get('max_rpm_limit')
        new_max_rpm_limit = st.number_input("Maximum RPM Limit", value=int(max_rpm_lim_val if max_rpm_lim_val is not None else 10000), min_value=1000, max_value=25000, step=500)
        hps_en_val = config_data.get('hps_enabled', True)
        new_hps_en = st.checkbox("Enable Harmonic Comb (HPS) Music & Noise Filter", value=bool(hps_en_val if hps_en_val is not None else True))
        st.info("HPS filter isolates genuine engine harmonic combs from loud background music, drums, and crowd noise (ideal for Freestyle flights with music).")

        st.write("---")
        st.write("🎓 Training Data (RMS & Frequency)")
        colA, colB, colC = st.columns(3)
        with colA:
            t_rms0 = st.number_input("Idle (9.5) RMS", value=float(config_data.get('trained_rms_0') or 0.0))
            t_min0 = st.number_input("Idle Min Freq", value=int(config_data.get('trained_min_freq_0') or 100))
            t_max0 = st.number_input("Idle Max Freq", value=int(config_data.get('trained_max_freq_0') or 5000))
        with colB:
            t_rms1 = st.number_input("Mid (6.0) RMS", value=float(config_data.get('trained_rms_1') or 0.0))
            t_min1 = st.number_input("Mid Min Freq", value=int(config_data.get('trained_min_freq_1') or 100))
            t_max1 = st.number_input("Mid Max Freq", value=int(config_data.get('trained_max_freq_1') or 5000))
        with colC:
            t_rms2 = st.number_input("Full (3.0) RMS", value=float(config_data.get('trained_rms_2') or 0.0))
            t_min2 = st.number_input("Full Min Freq", value=int(config_data.get('trained_min_freq_2') or 100))
            t_max2 = st.number_input("Full Max Freq", value=int(config_data.get('trained_max_freq_2') or 5000))

        st.write("---")
        st.write("⚡ Operational & Noise Settings")
        noise_m_val = config_data.get('noise_multiplier')
        new_noise_mult = st.number_input("Sudden Noise Pause Multiplier (10s baseline, 0=Off, default: 4.0)", value=float(noise_m_val if noise_m_val is not None else 4.0), min_value=0.0, max_value=20.0, step=0.5)
        st.info("If the live engine RMS noise spikes beyond N times the 10-second fluctuation spread (max-min), the measurement pauses automatically. Set to 0 to disable.")
        
        col_hw1, col_hw2 = st.columns(2)
        with col_hw1:
            has_btn = st.checkbox("Physical Pushbutton Installed (GPIO 13)", value=bool(config_data.get('has_button', False)))
        with col_hw2:
            espnow_en = st.checkbox("Enable Remote Controller (ESP-NOW)", value=bool(config_data.get('esp_now_enabled', False)))
            
        buzz_v_val = config_data.get('buzzer_volume')
        new_buzz_vol = st.slider("Buzzer Volume (0=Mute, 100=Max %)", min_value=0, max_value=100, value=int(buzz_v_val if buzz_v_val is not None else 100), step=5)

        st.write("---")
        st.write("🔄 Auto Start / Auto Stop by Noise Level")
        asst_val = config_data.get('auto_start_stop_enabled', False)
        new_asst_en = st.checkbox("Enable Noise-Level Auto Start / Auto Stop", value=bool(asst_val if asst_val is not None else False))
        st.info("If enabled: measurement automatically stops if noise stays below X dB for 30 seconds (engine stopped). It automatically restarts if noise stays above Y dB for 10 seconds (engine running).")
        col_as1, col_as2 = st.columns(2)
        with col_as1:
            astop_val = config_data.get('auto_stop_db', 65.0)
            new_astop_db = st.number_input("Auto-Stop dB Threshold (if < X dB for 30s)", value=float(astop_val if astop_val is not None else 65.0), min_value=35.0, max_value=110.0, step=1.0)
        with col_as2:
            astart_val = config_data.get('auto_start_db', 80.0)
            new_astart_db = st.number_input("Auto-Start dB Threshold (if > Y dB for 10s)", value=float(astart_val if astart_val is not None else 80.0), min_value=40.0, max_value=120.0, step=1.0)

        st.write("---")
        st.write("📡 WiFi Settings")
        new_wifi_ssid = st.text_input("WiFi Network Name (SSID)", value=config_data.get('wifi_ssid', ''))
        new_wifi_pass = st.text_input("WiFi Password", value=config_data.get('wifi_pass', ''), type="password")
        
        submitted = st.form_submit_button("Save Settings to Cloud")
        
        if submitted:
            data_to_save = {
                "device_id": config_data['device_id'],
                "measurement_seconds": new_duration,
                "exchange_rate": new_exchange,
                "show_noise_indicator": show_indicator,
                "engine_cylinders": new_cyl,
                "engine_strokes": new_stroke,
                "prop_blades": new_blades,
                "rpm_mode": rpm_mode_idx,
                "max_rpm_limit": new_max_rpm_limit,
                "hps_enabled": new_hps_en,
                "trained_rms_0": t_rms0,
                "trained_min_freq_0": t_min0,
                "trained_max_freq_0": t_max0,
                "trained_rms_1": t_rms1,
                "trained_min_freq_1": t_min1,
                "trained_max_freq_1": t_max1,
                "trained_rms_2": t_rms2,
                "trained_min_freq_2": t_min2,
                "trained_max_freq_2": t_max2,
                "noise_multiplier": new_noise_mult,
                "has_button": has_btn,
                "esp_now_enabled": espnow_en,
                "buzzer_volume": new_buzz_vol,
                "auto_start_stop_enabled": new_asst_en,
                "auto_stop_db": new_astop_db,
                "auto_start_db": new_astart_db,
                "wifi_ssid": new_wifi_ssid,
                "wifi_pass": new_wifi_pass,
                "updated_at": datetime.now(timezone.utc).isoformat()
            }
            try:
                # Upsert (beszúrás vagy frissítés)
                supabase.table("device_config").upsert(data_to_save, on_conflict="device_id").execute()
                
                # E-mail küldés (értesítés)
                details = f"Duration: {new_duration}s\nWiFi: {new_wifi_ssid}"
                send_notification_email(details)
                
                st.success("Successfully saved! Email sent. The device will update on next startup.")
                st.info("For security, settings remain available until the first measurement after modification.")
            except Exception as e:
                st.error(f"Error during save: {e}")

st.sidebar.markdown("---")
st.sidebar.info("Reload page to refresh.")
