
"""Controlled experiment for two GeoMCU geophones.

Run:
    python tap_experiment.py --repeats 10

One tap per trial. Saves raw data, CSV measurements,
and a comparison plot.

Uses MQTT:
    geoscope/node1/+

Does not require UDP synchronization for amplitude ratios.
"""

import argparse
import csv
import json
import shutil
import threading
import time

from collections import deque
from datetime import datetime
from pathlib import Path

import numpy as np
import paho.mqtt.client as mqtt


SENSORS = ("geophone-1", "geophone-2")
TOPIC = "geoscope/node1/+"

SAMPLE_RATE = 500
RMS_WINDOW = int(0.1 * SAMPLE_RATE)

FIELDS = [
    "trial",
    "label",
    "g1_packets",
    "g2_packets",
    "g1_samples",
    "g2_samples",
    "g1_peak",
    "g2_peak",
    "g1_rms100",
    "g2_rms100",
    "peak_ratio_g1_g2",
    "rms_ratio_g1_g2",
    "g1_min",
    "g1_max",
    "g2_min",
    "g2_max",
    "g1_clip_pct",
    "g2_clip_pct",
]


class Receiver:
    def __init__(self, broker, port):
        self.lock = threading.Lock()
        self.packets = deque(maxlen=500)

        self.client = mqtt.Client(
            client_id="geomcu-tap-experiment"
        )

        self.client.on_connect = self.on_connect
        self.client.on_message = self.on_message

        self.client.connect(
            broker,
            port,
            keepalive=60
        )

        self.client.loop_start()

    def on_connect(
        self, client, userdata, flags,
        reason_code, *extra
    ):
        if reason_code == 0:
            client.subscribe(TOPIC)
            print(f"Subscribed to {TOPIC}")
        else:
            print("MQTT connection error:", reason_code)

    def on_message(self, client, userdata, msg):
        rx_us = time.monotonic_ns() // 1000

        try:
            payload = json.loads(msg.payload)

            sensor = str(
                payload.get("uuid", "")
            ).replace("GEOSCOPE-", "")

            if sensor not in SENSORS:
                sensor = msg.topic.rsplit("/", 1)[-1]

            if sensor not in SENSORS:
                return

            data = payload["data"]

            if not isinstance(data, list) or len(data) < 2:
                return

            packet = {
                "sensor": sensor,
                "rx_pi_us": rx_us,
                "sendTime": payload.get("sendTime"),
                "gain": payload.get("gain"),
                "data": data,
            }

            with self.lock:
                self.packets.append(packet)

        except (ValueError, TypeError, KeyError):
            return

    def recent(self, start_us, end_us):
        with self.lock:
            return [
                p for p in self.packets
                if start_us <= p["rx_pi_us"] <= end_us
            ]

    def connected_sensors(self):
        cutoff = (
            time.monotonic_ns() // 1000
            - 3_000_000
        )

        with self.lock:
            return {
                p["sensor"]
                for p in self.packets
                if p["rx_pi_us"] >= cutoff
            }

    def close(self):
        self.client.loop_stop()
        self.client.disconnect()


def sensor_metrics(packets):
    """Analyze one sensor during one trial."""

    if not packets:
        return None

    packets = sorted(
        packets,
        key=lambda p: p["rx_pi_us"]
    )

    y = np.concatenate([
        np.asarray(p["data"], dtype=float)
        for p in packets
    ])

    # Remove DC bias.
    baseline = float(np.median(y))
    centered = y - baseline

    # Largest absolute ADC deviation.
    peak = float(np.max(np.abs(centered)))

    # Largest rolling 100 ms RMS.
    window = min(RMS_WINDOW, len(centered))

    rolling_mean = np.convolve(
        centered ** 2,
        np.ones(window) / window,
        mode="valid"
    )

    rms100 = float(
        np.sqrt(np.max(rolling_mean))
    )

    # Near-rail detection for 12-bit ADC.
    clipped = float(
        100 * np.mean(
            (y <= 10) | (y >= 4085)
        )
    )

    return {
        "packets": len(packets),
        "samples": len(y),
        "peak": peak,
        "rms100": rms100,
        "min": int(np.min(y)),
        "max": int(np.max(y)),
        "clip_pct": clipped,
    }


def analyze_trial(trial, label, packets):
    """Compare G1 and G2 for one recorded trial."""

    by_sensor = {
        sensor: [
            p for p in packets
            if p["sensor"] == sensor
        ]
        for sensor in SENSORS
    }

    m1 = sensor_metrics(by_sensor["geophone-1"])
    m2 = sensor_metrics(by_sensor["geophone-2"])

    row = {key: "" for key in FIELDS}
    row["trial"] = trial
    row["label"] = label

    for prefix, metrics in (
        ("g1", m1),
        ("g2", m2)
    ):
        if metrics is None:
            continue

        for key, value in metrics.items():
            row[f"{prefix}_{key}"] = (
                round(value, 5)
                if isinstance(value, float)
                else value
            )

    if m1 and m2:
        row["peak_ratio_g1_g2"] = round(
            m1["peak"] / max(m2["peak"], 1e-9),
            4
        )

        row["rms_ratio_g1_g2"] = round(
            m1["rms100"] / max(m2["rms100"], 1e-9),
            4
        )

    return row


def print_summary(rows, folder):
    """Summarize the repeated tests and create a plot."""

    print("\n=== RMS Ratio Summary ===")

    groups = {}

    for label in (
        "g1", "middle", "g2", "quiet", "swing"
    ):
        values = [
            float(row["rms_ratio_g1_g2"])
            for row in rows
            if (
                row["label"] == label
                and row["rms_ratio_g1_g2"] != ""
            )
        ]

        if not values:
            continue

        groups[label] = values

        q1, median, q3 = np.percentile(
            values,
            [25, 50, 75]
        )

        print(
            f"{label:7s}: "
            f"n={len(values):2d}  "
            f"median={median:.2f}x  "
            f"IQR={q1:.2f}-{q3:.2f}x"
        )

    if not groups:
        return

    try:
        import matplotlib
        matplotlib.use("Agg")

        import matplotlib.pyplot as plt

        names = [
            name for name in (
                "g1", "middle", "g2", "quiet", "swing"
            )
            if name in groups
        ]

        fig, ax = plt.subplots(
            figsize=(8, 4.5)
        )

        ax.boxplot(
            [groups[name] for name in names],
            label=names
        )

        ax.axhline(
            1,
            color="gray",
            linestyle="--",
            linewidth=1
        )

        ax.set_yscale("log")

        ax.set_ylabel(
            "G1 / G2 peak 100 ms RMS ratio"
        )

        ax.set_xlabel("Impact location / condition")

        ax.set_title(
            "Geophone Impact Location Experiment"
        )

        ax.grid(
            axis="y",
            alpha=0.25
        )

        fig.tight_layout()

        filename = (
            folder / "rms_ratio_by_location.png"
        )

        fig.savefig(
            filename,
            dpi=160
        )

        plt.close(fig)

        print("Saved plot:", filename)

    except ImportError:
        print(
            "Matplotlib unavailable; CSV was saved."
        )


def main():
    parser = argparse.ArgumentParser()

    parser.add_argument(
        "--broker",
        default="127.0.0.1"
    )

    parser.add_argument(
        "--port",
        type=int,
        default=1883
    )

    parser.add_argument(
        "--repeats",
        type=int,
        default=10
    )

    parser.add_argument(
        "--window",
        type=float,
        default=3.5
    )

    parser.add_argument(
        "--out",
        type=Path,
        default=Path.home() / "tap_experiments"
    )

    args = parser.parse_args()

    folder = (
        args.out
        / datetime.now().strftime("%Y%m%d_%H%M%S")
    )

    folder.mkdir(
        parents=True,
        exist_ok=True
    )

    # Experiment metadata to fill in.
    (folder / "notes.txt").write_text(
        "Surface/bag: \n"
        "G1 position and orientation: \n"
        "G2 position and orientation: \n"
        "Distance between sensors: \n"
        "Amplifier gains: \n"
        "Tap method: \n"
        "Power supply: \n"
        "Other observations: \n"
    )

    print("Saving results to:", folder)

    receiver = Receiver(
        args.broker,
        args.port
    )

    rows = []
    trial = 0

    try:
        print(
            "Waiting for both geophones to publish..."
        )

        deadline = time.monotonic() + 12

        while (
            len(receiver.connected_sensors()) < 2
            and time.monotonic() < deadline
        ):
            time.sleep(0.25)

        connected = receiver.connected_sensors()

        print(
            "Live sensors:",
            ", ".join(sorted(connected)) or "none"
        )

        if len(connected) != 2:
            print(
                "WARNING: Not both sensors are live."
            )

        csv_path = folder / "measurements.csv"
        raw_path = folder / "raw_packets.jsonl"

        with csv_path.open(
            "w", newline=""
        ) as csvfile, raw_path.open("w") as rawfile:

            writer = csv.DictWriter(
                csvfile,
                fieldnames=FIELDS
            )

            writer.writeheader()

            while True:

                label = input(
                    "\nSet: g1 / g2 / middle / "
                    "quiet / swing / q: "
                ).strip().lower()

                if label in ("q", "quit", "exit"):
                    break

                if label not in (
                    "g1", "g2", "middle",
                    "quiet", "swing"
                ):
                    print("Unknown label.")
                    continue

                repeats = (
                    args.repeats
                    if label in (
                        "g1", "g2", "middle"
                    )
                    else 3
                )

                print(
                    f"\n{label}: {repeats} trials."
                    "\nOne tap per trial."
                    "\nWait for GO before tapping."
                )

                for i in range(repeats):

                    input(
                        f"[{label} {i + 1}/{repeats}] "
                        "Press Enter to arm..."
                    )

                    for seconds in (3, 2, 1):
                        print(seconds, flush=True)
                        time.sleep(1)

                    print(
                        "\aGO! Tap once now "
                        "(or perform the labeled condition).",
                        flush=True
                    )

                    start_us = (
                        time.monotonic_ns() // 1000
                    )

                    time.sleep(args.window)

                    end_us = (
                        time.monotonic_ns() // 1000
                    )

                    print(
                        "STOP. Receiving buffered packets..."
                    )

                    # Allow the next ~1-second MQTT
                    # packet to arrive.
                    time.sleep(1.25)

                    data = receiver.recent(
                        start_us,
                        end_us + 1_250_000
                    )

                    trial += 1

                    row = analyze_trial(
                        trial,
                        label,
                        data
                    )

                    rows.append(row)

                    writer.writerow(row)
                    csvfile.flush()

                    # Preserve complete raw MQTT samples.
                    for packet in data:
                        rawfile.write(
                            json.dumps({
                                "trial": trial,
                                "label": label,
                                **packet
                            }) + "\n"
                        )

                    rawfile.flush()

                    print(
                        f"G1: peak={row['g1_peak']}, "
                        f"RMS={row['g1_rms100']}\n"
                        f"G2: peak={row['g2_peak']}, "
                        f"RMS={row['g2_rms100']}\n"
                        f"RMS ratio G1/G2="
                        f"{row['rms_ratio_g1_g2']}x"
                    )

                    if (
                        not row["g1_packets"]
                        or not row["g2_packets"]
                    ):
                        print(
                            "WARNING: Missing packets "
                            "from one sensor."
                        )

                    clipped = any(
                        row[f"{sensor}_clip_pct"] != ""
                        and row[f"{sensor}_clip_pct"] > 0
                        for sensor in ("g1", "g2")
                    )

                    if clipped:
                        print(
                            "WARNING: ADC near rails. "
                            "Possible clipping."
                        )

    except (KeyboardInterrupt, EOFError):
        print("\nStopping experiment.")

    finally:
        receiver.close()

        # Preserve time-sync data for later analysis.
        sync_path = (
            Path.home() / "geomcu-timesync.csv"
        )

        if sync_path.is_file():
            shutil.copyfile(
                sync_path,
                folder / "geomcu-timesync.csv"
            )

        print_summary(rows, folder)

        print(
            "\nAll results saved to:",
            folder
        )


if __name__ == "__main__":
    main()
