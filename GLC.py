import can
import subprocess
import time
import os
import socket
import shutil
import json
import threading

from pathlib import Path
from pydualsense import pydualsense, TriggerModes
from pydualsense.enums import ConnectionType
import paho.mqtt.client as mqtt


# =========================================================
# CONFIGURATION
# =========================================================

# CAN IDs
THROTTLE_CAN_ID = 0x200
DISTANCE_CAN_ID = 0x101
RAIN_CAN_ID = 0x401

CAN_TX_PERIOD = 1.0 / 50.0

# Rain debounce
CONFIRM_COUNT = 3

# Audio
AUDIO_FILE = Path(__file__).resolve().parent / "RainApproaching.mp3"

# ThingsBoard MQTT
TB_HOST = "mqtt.eu.thingsboard.cloud"
TB_PORT = 1883
TB_TOKEN = "o16RyDlvEWEOhuClTUfa"

TB_TOPIC = "rainsense/vehicle-001/telemetry"
TB_ATTRIBUTES_TOPIC = "rainsense/vehicle-001/attributes"

MQTT_PUBLISH_INTERVAL = 1.0

# Local dashboard UDP
LOCAL_ALERT_HOST = "127.0.0.1"
LOCAL_ALERT_PORT = 5005

# Proximity thresholds
CAUTION_DISTANCE = 80
CRITICAL_DISTANCE = 30


# =========================================================
# VALIDATE CONFIGURATION
# =========================================================

if not TB_TOKEN:
    raise RuntimeError(
        "TB_TOKEN environment variable is not configured.\n"
        'Run: export TB_TOKEN="YOUR_DEVICE_ACCESS_TOKEN"'
    )


# =========================================================
# GLOBAL STATE
# =========================================================

stop_event = threading.Event()

r2_lock = threading.Lock()
r2_value = 0

state_lock = threading.Lock()

rain_state = 0
wet_count = 0
dry_count = 0

throttle_raw = None
distance_cm = None

audio_process = None

mqtt_connected = threading.Event()


# =========================================================
# LOCAL UDP ALERT FORWARDER
# =========================================================

def forward_crash_alert_to_dashboard(crash_detected):

    print(
        f"[UDP TX] Sending crash alert: {bool(crash_detected)} "
        f"at {time.strftime('%H:%M:%S')}"
    )

    payload = json.dumps({
        "cloud_crash_alert": bool(crash_detected)
    }).encode("utf-8")

    try:
        with socket.socket(
            socket.AF_INET,
            socket.SOCK_DGRAM
        ) as udp:

            udp.sendto(
                payload,
                (LOCAL_ALERT_HOST, LOCAL_ALERT_PORT)
            )

    except OSError as e:
        print("[UDP] Cannot forward crash alert:", e)


# =========================================================
# MQTT ATTRIBUTE RECEIVER
# =========================================================

def on_mqtt_message(client, userdata, msg):

    try:

        print("[MQTT RX] Topic:", msg.topic)
        print("[MQTT RX] Raw payload:", msg.payload.decode("utf-8"))
        payload = json.loads(
            msg.payload.decode("utf-8")
        )

        # Support direct attributes and nested shared attributes
        attributes = payload.get("shared", payload)

        if "cloud_crash_alert" not in attributes:
            return

        value = attributes["cloud_crash_alert"]

        if isinstance(value, str):

            crash_detected = value.strip().lower() in (
                "true",
                "1",
                "yes"
            )

        else:

            crash_detected = (
                value is True or value == 1
            )

        print(
            "[MQTT] Cloud crash alert:",
            crash_detected
        )

        forward_crash_alert_to_dashboard(
            crash_detected
        )

    except Exception as e:

        print("[MQTT] Attribute parsing error:", e)


# =========================================================
# SPEAKER CONFIGURATION
# =========================================================

def patch_speaker_bytes(ds, enable=True, volume_pct=100):

    if volume_pct <= 0:
        vol = 0
    else:
        v_norm = max(0, min(100, volume_pct)) / 100.0
        vol = int(0x3D + v_norm * (0x64 - 0x3D))

    orig = ds.prepareReport

    def patched():

        rep = orig()

        if rep and rep[0] == 0x02:

            rep[2] = (rep[2] | 0x04) & ~0x02

            if enable:
                rep[5] = 0x7F
                rep[6] = vol
                rep[7] = 0x40
                rep[8] = 0x30
                rep[9] = 0x00

            else:
                rep[5] = 0x00
                rep[6] = 0x00
                rep[7] = 0x00
                rep[8] = 0x00
                rep[9] = 0x00

        return bytearray(rep) if isinstance(
            rep, (list, tuple)
        ) else rep

    ds.prepareReport = patched


# =========================================================
# INITIALIZE DUALSENSE
# =========================================================

ds = pydualsense()

patch_speaker_bytes(
    ds,
    enable=True,
    volume_pct=100
)

ds.init()

if ds.conType != ConnectionType.USB:
    ds.close()
    raise RuntimeError(
        "DualSense is not connected through USB"
    )


# =========================================================
# DUALSENSE R2 CALLBACK
# =========================================================

def on_r2_value_changed(value):

    global r2_value, throttle_raw

    value = max(0, min(255, int(value)))

    with r2_lock:
        r2_value = value

    with state_lock:
        throttle_raw = value


ds.r2_value_changed += on_r2_value_changed

initial_r2 = int(ds.state.R2_value)

with r2_lock:
    r2_value = initial_r2

with state_lock:
    throttle_raw = initial_r2

print("[DUALSENSE] R2 callback registered")
print("[DUALSENSE] Initial R2 value:", initial_r2)


# =========================================================
# INITIALIZE CAN
# =========================================================

bus = can.Bus(
    interface="socketcan",
    channel="can0",
    can_filters=[
        {
            "can_id": THROTTLE_CAN_ID,
            "can_mask": 0x7FF,
            "extended": False
        },
        {
            "can_id": DISTANCE_CAN_ID,
            "can_mask": 0x7FF,
            "extended": False
        },
        {
            "can_id": RAIN_CAN_ID,
            "can_mask": 0x7FF,
            "extended": False
        }
    ]
)

print("[CAN] Connected to can0")


# =========================================================
# CAN TRANSMITTER: R2 -> STM32
# =========================================================

def can_transmitter():

    global r2_value

    period = CAN_TX_PERIOD
    next_time = time.monotonic()

    tx_count = 0
    drop_count = 0

    print("[CAN] R2 transmitter started at 50 Hz")

    while not stop_event.is_set():

        with r2_lock:
            value = r2_value

        msg = can.Message(
            arbitration_id=THROTTLE_CAN_ID,
            data=[
                value,
                1 if value > 0 else 0,
                0, 0, 0, 0, 0, 0
            ],
            is_extended_id=False
        )

        try:

            bus.send(msg, timeout=0.01)
            tx_count += 1

        except can.CanError as e:

            drop_count += 1

            if drop_count == 1 or drop_count % 10 == 0:
                print("[CAN] TX error:", e)
                print("[CAN] Total dropped:", drop_count)

        next_time += period

        now = time.monotonic()

        if next_time < now:
            next_time = now + period

        stop_event.wait(
            max(0, next_time - time.monotonic())
        )

    print("[CAN] R2 transmitter stopped")
    print("[CAN] Total transmitted:", tx_count)
    print("[CAN] Total dropped:", drop_count)


# =========================================================
# INITIALIZE THINGSBOARD MQTT
# =========================================================

mqtt_client = mqtt.Client(
    client_id="rainsense-vehicle-001"
)

mqtt_client.username_pw_set(TB_TOKEN)


def on_mqtt_connect(client, userdata, flags, rc):

    if rc == 0:

        mqtt_connected.set()

        print("[MQTT] Connected to ThingsBoard")

        result, mid = client.subscribe(
            TB_ATTRIBUTES_TOPIC,
            qos=1
        )

        if result == mqtt.MQTT_ERR_SUCCESS:

            print(
                "[MQTT] Subscribed to:",
                TB_ATTRIBUTES_TOPIC
            )

        else:

            print("[MQTT] Subscribe error:", result)

    else:

        mqtt_connected.clear()

        print(
            "[MQTT] Connection failed, code:",
            rc
        )


def on_mqtt_disconnect(client, userdata, rc):

    mqtt_connected.clear()

    if rc != 0:
        print("[MQTT] Unexpected disconnection")


mqtt_client.on_connect = on_mqtt_connect
mqtt_client.on_disconnect = on_mqtt_disconnect
mqtt_client.on_message = on_mqtt_message

# Connect with retry
while not stop_event.is_set():

    try:

        print("[MQTT] Connecting to ThingsBoard...")

        mqtt_client.connect(
            TB_HOST,
            TB_PORT,
            keepalive=60
        )

        mqtt_client.loop_start()
        break

    except Exception as e:

        print("[MQTT] Connection error:", e)
        print("[MQTT] Retrying in 5 seconds")

        time.sleep(5)


# =========================================================
# AUDIO FUNCTIONS
# =========================================================

def play_rain_audio():

    global audio_process

    print("[AUDIO] Trying to play audio...")

    mpg123_path = shutil.which("mpg123")

    if mpg123_path is None:
        print("[ERROR] mpg123 not found!")
        return

    if not AUDIO_FILE.is_file():
        print("[ERROR] Audio file not found:", AUDIO_FILE)
        return

    if audio_process is not None:

        if audio_process.poll() is None:
            print("[AUDIO] Previous audio still playing")
            return

    try:

        audio_process = subprocess.Popen([
            mpg123_path,
            str(AUDIO_FILE)
        ])

        print(
            "[AUDIO] Process started, PID:",
            audio_process.pid
        )

    except Exception as e:

        print("[ERROR] Cannot start audio:", e)


# =========================================================
# RAIN EVENTS
# =========================================================

def activate_rain_event():

    print("[EVENT] RAIN DETECTED")

    play_rain_audio()

    ds.triggerR.setMode(TriggerModes.Rigid)
    ds.triggerR.setForce(1, 150)

    print("[ACTION] Audio + R2 activated")


def deactivate_rain_event():

    print("[EVENT] RAIN CLEARED")

    ds.triggerR.setMode(TriggerModes.Off)


# =========================================================
# RISK CLASSIFICATION
# =========================================================

def get_proximity_level(distance):

    if distance is None or distance <= 0:
        return "UNKNOWN"

    elif distance <= CRITICAL_DISTANCE:
        return "CRITICAL"

    elif distance <= CAUTION_DISTANCE:
        return "WARNING"

    return "CLEAR"


def get_driving_risk(rain, distance):

    if distance is None or distance <= 0:
        return "UNKNOWN"

    proximity = get_proximity_level(distance)

    if proximity == "CRITICAL":
        return "CRITICAL" if rain else "HIGH"

    if proximity == "WARNING":
        return "HIGH" if rain else "MODERATE"

    return "MODERATE" if rain else "LOW"


# =========================================================
# MQTT TELEMETRY PUBLISHER
# =========================================================

def publish_telemetry():

    with state_lock:

        current_rain = rain_state
        current_throttle = throttle_raw
        current_distance = distance_cm

    payload = {
        "rain_state": "WET" if current_rain else "DRY",
        "rain": 1 if current_rain else 0
    }

    if current_throttle is not None:

        payload["throttle_pct"] = round(
            current_throttle * 100 / 255,
            1
        )

    if current_distance is not None:

        payload["distance_cm"] = current_distance

        payload["proximity_level"] = (
            get_proximity_level(current_distance)
        )

        payload["driving_risk_level"] = (
            get_driving_risk(
                current_rain,
                current_distance
            )
        )

    if not mqtt_connected.is_set():
        print("[MQTT] Not connected, skipping telemetry")
        return

    try:

        message = json.dumps(payload)

        result = mqtt_client.publish(
            TB_TOPIC,
            message,
            qos=1
        )

        if result.rc == mqtt.MQTT_ERR_SUCCESS:
            print("[MQTT] Published:", message)
        else:
            print("[MQTT] Publish error:", result.rc)

    except Exception as e:

        print("[MQTT] Publish exception:", e)


# =========================================================
# START CAN TRANSMITTER THREAD
# =========================================================

can_tx_thread = threading.Thread(
    target=can_transmitter,
    name="CAN-R2-Transmitter",
    daemon=True
)

can_tx_thread.start()


# =========================================================
# MAIN CAN LISTENER
# =========================================================

print("[SYSTEM] RainSense started")
print("[SYSTEM] Listening for CAN telemetry")
print("[SYSTEM] MQTT topic:", TB_TOPIC)
print("[SYSTEM] MQTT attributes:", TB_ATTRIBUTES_TOPIC)

last_publish_time = time.monotonic()


try:

    while not stop_event.is_set():

        msg = bus.recv(timeout=0.1)

        # -------------------------------------------------
        # PROCESS CAN MESSAGE
        # -------------------------------------------------

        if msg is not None:

            can_id = msg.arbitration_id

            # THROTTLE
            if can_id == THROTTLE_CAN_ID:

                if len(msg.data) >= 1:

                    received_throttle = msg.data[0]

                    with state_lock:
                        throttle_raw = received_throttle

            # DISTANCE
            elif can_id == DISTANCE_CAN_ID:

                if len(msg.data) >= 2:

                    measured_distance = (
                        (msg.data[0] << 8) |
                        msg.data[1]
                    )

                    with state_lock:
                        distance_cm = measured_distance

            # RAIN SENSOR
            elif can_id == RAIN_CAN_ID:

                if len(msg.data) >= 1:

                    rain = msg.data[0]

                    if rain == 1:

                        wet_count += 1
                        dry_count = 0

                    elif rain == 0:

                        dry_count += 1
                        wet_count = 0

                    # DRY -> WET
                    if (
                        rain_state == 0
                        and wet_count >= CONFIRM_COUNT
                    ):

                        with state_lock:
                            rain_state = 1

                        wet_count = 0

                        activate_rain_event()

                    # WET -> DRY
                    elif (
                        rain_state == 1
                        and dry_count >= CONFIRM_COUNT
                    ):

                        with state_lock:
                            rain_state = 0

                        dry_count = 0

                        deactivate_rain_event()

        # -------------------------------------------------
        # PERIODIC MQTT PUBLISH
        # -------------------------------------------------

        now = time.monotonic()

        if now - last_publish_time >= MQTT_PUBLISH_INTERVAL:

            publish_telemetry()

            last_publish_time = now

except KeyboardInterrupt:

    print("\n[SYSTEM] Stopping RainSense")


finally:

    print("[SYSTEM] Cleaning up...")

    stop_event.set()

    if can_tx_thread.is_alive():
        can_tx_thread.join(timeout=2.0)

    # Disable adaptive trigger
    try:
        ds.triggerR.setMode(TriggerModes.Off)
    except Exception as e:
        print("[CLEANUP] Trigger error:", e)

    # Stop audio
    if audio_process is not None:

        if audio_process.poll() is None:

            audio_process.terminate()

            try:
                audio_process.wait(timeout=2)

            except subprocess.TimeoutExpired:
                audio_process.kill()

    # Disconnect MQTT
    try:
        mqtt_client.loop_stop()
        mqtt_client.disconnect()
    except Exception as e:
        print("[CLEANUP] MQTT error:", e)

    # Close DualSense
    try:
        ds.close()
    except Exception as e:
        print("[CLEANUP] DualSense error:", e)

    # Close CAN
    try:
        bus.shutdown()
    except Exception as e:
        print("[CLEANUP] CAN error:", e)

    print("[SYSTEM] RainSense stopped")
