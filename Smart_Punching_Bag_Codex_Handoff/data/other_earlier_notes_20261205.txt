
"""Live visualization of two GeoMCU geophones and their ADC difference.

python visualizer.py
python visualizer.py --no-gateway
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

SENSORS = ("geophone-1", "geophone-2")

SAMPLE_RATE_HZ = 500.0
WINDOW_SECONDS = 10.0
STALE_SECONDS = 3.0
REFRESH_SECONDS = 0.2

# Don't compare samples across large gaps in received data.
MAX_ALIGNMENT_GAP = 0.03


def aligned_difference(trace1, trace2, now):
    """Interpolate both signals onto a common approximate time grid."""

    if len(trace1) < 2 or len(trace2) < 2:
        return None

    a = np.asarray(trace1, dtype=float)
    b = np.asarray(trace2, dtype=float)

    start = max(
        a[0, 0],
        b[0, 0],
        now - WINDOW_SECONDS
    )
    end = min(a[-1, 0], b[-1, 0], now)

    if end <= start:
        return None

    t = np.arange(
        start,
        end,
        1.0 / SAMPLE_RATE_HZ
    )

    if len(t) < 2:
        return None

    y1 = np.interp(t, a[:, 0], a[:, 1])
    y2 = np.interp(t, b[:, 0], b[:, 1])

    # Reject interpolated samples far from real measurements.
    def near_actual_samples(times):
        indices = np.searchsorted(times, t)
        right = np.clip(indices, 0, len(times) - 1)
        left = np.clip(indices - 1, 0, len(times) - 1)

        distance = np.minimum(
            np.abs(t - times[left]),
            np.abs(t - times[right])
        )
        return distance <= MAX_ALIGNMENT_GAP

    valid = (
        near_actual_samples(a[:, 0])
        & near_actual_samples(b[:, 0])
    )

    if np.count_nonzero(valid) < 2:
        return None

    t = t[valid]
    y1 = y1[valid]
    y2 = y2[valid]

    return t, y1, y2


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument(
        "--no-gateway",
        action="store_true",
        help="Use an already-running gateway"
    )
    args = parser.parse_args()

    gateway = None

    if not args.no_gateway:
        gateway_file = (
            Path(__file__).resolve().parent / "run_gateway.py"
        )

        if not gateway_file.is_file():
            parser.error(
                f"Cannot find {gateway_file}"
            )

        gateway = subprocess.Popen(
            [sys.executable, str(gateway_file)],
            cwd=gateway_file.parent
        )

        print(f"Started gateway: PID {gateway.pid}")

    inbox = queue.Queue(maxsize=100)

    traces = {
        sensor: deque(
            maxlen=int(SAMPLE_RATE_HZ * WINDOW_SECONDS * 3)
        )
        for sensor in SENSORS
    }

    last_received = {
        sensor: float("-inf") for sensor in SENSORS
    }

    def on_connect(client, userdata, flags, reason_code, *extra):
        if reason_code == 0:
            client.subscribe(TOPIC)
            print(f"Subscribed to {TOPIC}")
        else:
            print(f"MQTT connection error: {reason_code}")

    def on_message(client, userdata, msg):
        sensor = msg.topic.split("/")[-1]

        if sensor not in traces:
            return

        try:
            packet = json.loads(msg.payload)
            values = np.asarray(
                packet["data"],
                dtype=float
            )

            if values.ndim != 1 or len(values) == 0:
                return

            inbox.put_nowait((
                sensor,
                time.monotonic(),
                values
            ))

        except (
            ValueError,
            TypeError,
            KeyError,
            queue.Full
        ):
            pass

    client = mqtt.Client(
        client_id="geomcu-difference-visualizer"
    )
    client.on_connect = on_connect
    client.on_message = on_message

    try:
        client.connect(
            BROKER_HOST,
            BROKER_PORT,
            keepalive=60
        )
        client.loop_start()

        # Three stacked plots.
        fig, axes = plt.subplots(
            3, 1,
            figsize=(13, 9),
            sharex=True
        )

        fig.suptitle(
            "GeoMCU - Live Geophone Comparison",
            fontsize=15
        )

        lines = {}
        waiting = {}

        for ax, sensor in zip(axes[:2], SENSORS):
            (line,) = ax.plot(
                [], [],
                linewidth=0.9
            )
            lines[sensor] = line

            ax.set_title(sensor)
            ax.set_ylabel("ADC counts")
            ax.set_ylim(0, 4095)
            ax.grid(True, alpha=0.3)

            waiting[sensor] = ax.text(
                0.5, 0.5,
                "Waiting for data...",
                ha="center",
                va="center",
                transform=ax.transAxes,
                color="gray"
            )

        # Third graph: synchronized raw ADC difference.
        diff_ax = axes[2]

        (diff_line,) = diff_ax.plot(
            [], [],
            color="tab:red",
            linewidth=1,
            label="Raw ADC difference"
        )

        diff_ax.axhline(
            0,
            color="black",
            linewidth=0.8,
            linestyle="--",
            alpha=0.5
        )

        diff_ax.set_title(
            "Geophone 1 - Geophone 2"
        )
        diff_ax.set_ylabel("Difference (ADC counts)")
        diff_ax.set_xlabel(
            "Time relative to now (seconds)"
        )
        diff_ax.grid(True, alpha=0.3)
        diff_ax.legend(loc="upper right")

        diff_waiting = diff_ax.text(
            0.5, 0.5,
            "Waiting for both geophones...",
            ha="center",
            va="center",
            transform=diff_ax.transAxes,
            color="gray"
        )

        # Show offset and signal amplitude comparison.
        stats = fig.text(
            0.5, 0.015,
            "Waiting for both sensors",
            ha="center",
            fontsize=10
        )

        for ax in axes:
            ax.set_xlim(-WINDOW_SECONDS, 0)

        fig.tight_layout(rect=[0, 0.045, 1, 0.96])
        plt.show(block=False)

        while plt.fignum_exists(fig.number):

            # Read any new MQTT packets.
            while True:
                try:
                    sensor, received_at, values = (
                        inbox.get_nowait()
                    )
                except queue.Empty:
                    break

                # Approximate each sample's time using
                # the arrival time of the packet.
                sample_times = (
                    received_at
                    - np.arange(
                        len(values) - 1, -1, -1
                    ) / SAMPLE_RATE_HZ
                )

                traces[sensor].extend(
                    zip(sample_times, values)
                )

                last_received[sensor] = received_at

            now = time.monotonic()
            active = {}

            # Update individual geophone plots.
            for ax, sensor in zip(axes[:2], SENSORS):
                trace = traces[sensor]

                while (
                    trace
                    and trace[0][0] < now - WINDOW_SECONDS
                ):
                    trace.popleft()

                active[sensor] = (
                    now - last_received[sensor]
                    <= STALE_SECONDS
                )

                if not active[sensor]:
                    trace.clear()

                if active[sensor] and trace:
                    arr = np.asarray(trace)

                    lines[sensor].set_data(
                        arr[:, 0] - now,
                        arr[:, 1]
                    )

                    low = float(np.min(arr[:, 1]))
                    high = float(np.max(arr[:, 1]))
                    margin = max(
                        5.0,
                        0.1 * (high - low)
                    )

                    ax.set_ylim(
                        low - margin,
                        high + margin
                    )

                    waiting[sensor].set_visible(False)
                else:
                    lines[sensor].set_data([], [])
                    ax.set_ylim(0, 4095)
                    waiting[sensor].set_visible(True)

            # Calculate synchronized difference only
            # when both geophones are publishing.
            if all(active.values()):
                result = aligned_difference(
                    traces["geophone-1"],
                    traces["geophone-2"],
                    now
                )
            else:
                result = None

            if result is not None:
                t, y1, y2 = result
                difference = y1 - y2

                diff_line.set_data(
                    t - now,
                    difference
                )

                low = float(np.min(difference))
                high = float(np.max(difference))
                margin = max(
                    5.0,
                    0.1 * (high - low)
                )

                diff_ax.set_ylim(
                    low - margin,
                    high + margin
                )
                diff_waiting.set_visible(False)

                # Calculate calibration measurements.
                mean1 = float(np.mean(y1))
                mean2 = float(np.mean(y2))
                mean_diff = mean1 - mean2

                rms1 = float(np.sqrt(
                    np.mean((y1 - mean1) ** 2)
                ))
                rms2 = float(np.sqrt(
                    np.mean((y2 - mean2) ** 2)
                ))

                rms_diff = float(np.sqrt(
                    np.mean(difference ** 2)
                ))

                rms_ratio = (
                    rms1 / rms2 if rms2 > 1e-9
                    else float("nan")
                )

                stats.set_text(
                    f"Mean ADC: G1={mean1:.1f}, "
                    f"G2={mean2:.1f}   |   "
                    f"Mean offset (G1-G2): {mean_diff:+.1f} counts\n"
                    f"Vibration RMS: G1={rms1:.1f}, "
                    f"G2={rms2:.1f} counts   |   "
                    f"RMS ratio (G1/G2): {rms_ratio:.3f}   |   "
                    f"Difference RMS: {rms_diff:.1f} counts"
                )

            else:
                diff_line.set_data([], [])
                diff_ax.set_ylim(-100, 100)
                diff_waiting.set_visible(True)

                stats.set_text(
                    "Waiting for data from both sensors"
                )

            plt.pause(REFRESH_SECONDS)

    except KeyboardInterrupt:
        pass

    finally:
        client.loop_stop()
        client.disconnect()

        if (
            gateway is not None
            and gateway.poll() is None
        ):
            gateway.terminate()

            try:
                gateway.wait(timeout=5)
            except subprocess.TimeoutExpired:
                gateway.kill()
                gateway.wait()

        plt.close("all")


if __name__ == "__main__":
    main()
