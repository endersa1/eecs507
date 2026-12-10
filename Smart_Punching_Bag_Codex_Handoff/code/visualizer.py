"""Live GeoMCU MQTT visualizer; optionally launches run_gateway.py.

Run: python visualizer.py
Or, when run_gateway.py is already running: python visualizer.py --no-gateway
"""
import argparse
import json
import queue
import subprocess
import sys
import time
from collections import deque
from pathlib import Path

import matplotlib.pyplot as plt
import numpy as np
import paho.mqtt.client as mqtt

BROKER_HOST = "127.0.0.1"
BROKER_PORT = 1883
TOPIC = "geoscope/node1/+"
SAMPLE_RATE_HZ = 500.0  # Estimated from example packets: 500 samples / ~1 second
WINDOW_SECONDS = 10.0
STALE_SECONDS = 3.0
REFRESH_SECONDS = 0.2
SENSORS = ("geophone-1", "geophone-2")


def main():
    parser = argparse.ArgumentParser(description="Two-geophone live plot")
    parser.add_argument("--no-gateway", action="store_true",
                        help="Do not launch run_gateway.py (already running elsewhere)")
    args = parser.parse_args()

    gateway = None
    if not args.no_gateway:
        gateway_file = Path(__file__).resolve().with_name("run_gateway.py")
        if not gateway_file.is_file():
            parser.error(f"Cannot find {gateway_file}. Put visualizer.py beside run_gateway.py")
        gateway = subprocess.Popen([sys.executable, str(gateway_file)], cwd=gateway_file.parent)
        print(f"Started gateway (PID {gateway.pid})")

    inbox = queue.Queue(maxsize=100)
    latest_received = {sensor: float("-inf") for sensor in SENSORS}
    traces = {sensor: deque(maxlen=int(SAMPLE_RATE_HZ * WINDOW_SECONDS * 2))
              for sensor in SENSORS}

    def on_connect(client, userdata, flags, reason_code, *extra):
        if reason_code == 0:
            client.subscribe(TOPIC)
            print(f"Connected to MQTT; listening on {TOPIC}")
        else:
            print(f"MQTT connection failed: {reason_code}")

    def on_message(client, userdata, msg):
        # Callbacks run on Paho's network thread; update plots only on the main thread.
        sensor = msg.topic.split("/")[-1]
        if sensor not in traces:
            return
        try:
            packet = json.loads(msg.payload)
            samples = packet.get("data")
            if not isinstance(samples, list) or not samples:
                return
            values = np.asarray(samples, dtype=float)
        except (ValueError, TypeError, UnicodeDecodeError, AttributeError):
            return
        try:
            inbox.put_nowait((sensor, time.monotonic(), values))
        except queue.Full:
            # Drop a visualization packet rather than delay MQTT processing.
            pass

    client = mqtt.Client(client_id="geomcu-live-visualizer")
    client.on_connect = on_connect
    client.on_message = on_message

    try:
        client.connect(BROKER_HOST, BROKER_PORT, keepalive=60)
        client.loop_start()

        fig, axes = plt.subplots(2, 1, figsize=(12, 7), sharex=True)
        fig.suptitle("GeoMCU — Live Geophone Data")
        lines = {}
        waiting = {}
        for ax, sensor in zip(axes, SENSORS):
            (lines[sensor],) = ax.plot([], [], linewidth=0.8)
            ax.set_title(sensor)
            ax.set_ylabel("ADC counts")
            ax.set_xlim(-WINDOW_SECONDS, 0)
            ax.grid(True, alpha=0.3)
            waiting[sensor] = ax.text(
                0.5, 0.5, "Waiting for data...", ha="center", va="center",
                transform=ax.transAxes, color="gray"
            )
        axes[-1].set_xlabel("Time relative to now (seconds)")
        fig.tight_layout()
        plt.show(block=False)

        while plt.fignum_exists(fig.number):
            # Drain incoming MQTT packets without blocking the UI.
            while True:
                try:
                    sensor, received_at, values = inbox.get_nowait()
                except queue.Empty:
                    break
                # Treat packet arrival as the end of this batch (approximate timing).
                times = received_at - np.arange(len(values) - 1, -1, -1) / SAMPLE_RATE_HZ
                traces[sensor].extend(zip(times, values))
                latest_received[sensor] = received_at

            now = time.monotonic()
            for ax, sensor in zip(axes, SENSORS):
                trace = traces[sensor]
                while trace and trace[0][0] < now - WINDOW_SECONDS:
                    trace.popleft()

                active = now - latest_received[sensor] <= STALE_SECONDS
                if not active:
                    trace.clear()  # Keep graph empty until fresh packets arrive.

                if active and trace:
                    arr = np.asarray(trace)
                    lines[sensor].set_data(arr[:, 0] - now, arr[:, 1])
                    low, high = float(np.min(arr[:, 1])), float(np.max(arr[:, 1]))
                    margin = max(5.0, (high - low) * 0.1)
                    ax.set_ylim(low - margin, high + margin)
                    waiting[sensor].set_visible(False)
                else:
                    lines[sensor].set_data([], [])
                    ax.set_ylim(0, 4095)
                    waiting[sensor].set_visible(True)
                ax.set_xlim(-WINDOW_SECONDS, 0)

            fig.canvas.draw_idle()
            plt.pause(REFRESH_SECONDS)

    except KeyboardInterrupt:
        pass
    finally:
        client.loop_stop()
        client.disconnect()
        if gateway is not None and gateway.poll() is None:
            print("Stopping gateway...")
            gateway.terminate()
            try:
                gateway.wait(timeout=5)
            except subprocess.TimeoutExpired:
                gateway.kill()
                gateway.wait()
        plt.close("all")


if __name__ == "__main__":
    main()
