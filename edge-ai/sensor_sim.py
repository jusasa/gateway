import os
import json
import time
import argparse
import numpy as np
import paho.mqtt.client as mqtt

FS = 1000
N = 2048
F_ROT = 25  # 1500 RPM (5엽 기준 BPF = 125 Hz)

def make_window(mode, rng):
    t = np.arange(N) / FS
    amp, imp, sound_base = 0.08, 0.0, 180
    if mode == "warning":
        amp, imp, sound_base = 0.20, 0.25, 650
    elif mode == "fault":
        amp, imp, sound_base = 0.42, 0.85, 1150

    vib = amp * np.sin(2 * np.pi * F_ROT * t) + 0.02 * rng.randn(N)
    if imp > 0:
        period = int(FS / 125)
        for k in range(rng.randint(0, period), N, period):
            vib[k:k + 3] += imp * np.array([1.0, -0.6, 0.3])[:len(vib[k:k + 3])]

    rpm = round(float(F_ROT * 60.0 + rng.normal(0.0, 8.0)), 1)
    sound_mv = max(0, int(sound_base + rng.normal(0.0, 35.0)))
    return vib, rpm, sound_mv

def main():
    p = argparse.ArgumentParser()
    p.add_argument("--mode", choices=["normal", "warning", "fault"], default="normal")
    p.add_argument("--machine", default="machine01")
    p.add_argument("--count", type=int, default=20)
    p.add_argument("--interval", type=float, default=2.0)
    a = p.parse_args()

    client = mqtt.Client(client_id=f"sim_{a.machine}_{os.getpid()}")
    client.username_pw_set(os.getenv("MQTT_USER"), os.getenv("MQTT_PASS"))
    client.connect(os.getenv("MQTT_HOST", "mosquitto"), int(os.getenv("MQTT_PORT", "1883")), 60)
    client.loop_start()

    rng = np.random.RandomState()
    topic = f"raw/{a.machine}/sensor"
    for i in range(a.count):
        vib, rpm, sound_mv = make_window(a.mode, rng)
        payload = {
            "seq": i + 1,
            "fs": FS,
            "fs_meas": float(FS),
            "ts": int(time.time() * 1000),
            "rpm": rpm,
            "sound_mv": sound_mv,
            "vib_raw": [round(float(v), 4) for v in vib],
        }
        client.publish(topic, json.dumps(payload), qos=1).wait_for_publish()
        print(f"[SIM] {i + 1}/{a.count} {a.mode} (RPM={rpm}, SND={sound_mv}mV) -> {topic}")
        time.sleep(a.interval)

    client.loop_stop()
    client.disconnect()

if __name__ == "__main__":
    main()
