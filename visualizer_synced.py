
"""Live visualization of 3 GeoMCU geophones and the ESP32 bag IMU.

MQTT:
    geoscope/node1/geophone-1
    geoscope/node1/geophone-2
    geoscope/node1/geophone-3
    geoscope/imu/bag-1

Time sync:
    ~/geomcu-timesync.csv

Run:
    python visualizer_synced.py --no-gateway

The synchronization is experimental. If a clock model is
unavailable, the display falls back to MQTT arrival timing.
"""

import argparse
import csv
import io
import json
import subprocess
import sys
import time

from collections import defaultdict, deque
from pathlib import Path
from queue import Empty, Full, Queue

import matplotlib.pyplot as plt
import numpy as np
import paho.mqtt.client as mqtt


# ---------------- Configuration ----------------

GEO_NAMES = (
    "geophone-1",
    "geophone-2",
    "geophone-3"
)

IMU_NAME = "bag-imu-1"

ALL_NAMES = (*GEO_NAMES, IMU_NAME)

GEO_TOPIC = "geoscope/node1/+"
IMU_TOPIC = "geoscope/imu/bag-1"

GEO_FS = 500.0
RMS_SAMPLES = 25  # 50 ms

UPDATE_SECONDS = 0.2
SYNC_REFRESH_SECONDS = 2.0
SYNC_RTT_LIMIT_US = 10000
SYNC_MAX_AGE_SECONDS = 30.0

STALE_SECONDS = 4.0


# ---------------- Clock synchronization ----------------

class ClockModel:
    def __init__(
        self,
        local_anchor,
        pi_anchor,
        slope,
        age,
        n,
        median_rtt
    ):
        self.local_anchor = local_anchor
        self.pi_anchor = pi_anchor
        self.slope = slope
        self.age = age
        self.n = n
        self.median_rtt = median_rtt

    def to_pi_seconds(self, local_us):
        local_us = np.asarray(
            local_us,
            dtype=float
        )

        return (
            self.pi_anchor
            + self.slope
            * (local_us - self.local_anchor)
        ) / 1_000_000.0


def load_clock_models(csv_path, now_us):
    """Estimate MCU-to-Pi time mapping from recent UDP sync."""

    if not csv_path.is_file():
        return {}

    # Read only the end of the CSV to avoid repeatedly
    # processing the entire synchronization history.
    try:
        with csv_path.open("rb") as f:
            f.seek(0, 2)
            start = max(
                0,
                f.tell() - 256 * 1024
            )

            f.seek(start)

            if start:
                f.readline()

            content = f.read().decode(
                "utf-8",
                errors="replace"
            )

    except OSError:
        return {}

    columns = [
        "sensor",
        "sequence",
        "pi_time_us",
        "offset_us",
        "rtt_us",
        "t1",
        "t2",
        "t3",
        "t4"
    ]

    entries = defaultdict(list)

    for row in csv.DictReader(
        io.StringIO(content),
        fieldnames=columns
    ):
        try:
            name = row["sensor"]

            if name not in ALL_NAMES:
                continue

            t1, t2, t3, t4 = (
                int(row[key])
                for key in ("t1", "t2", "t3", "t4")
            )

            rtt = float(row["rtt_us"])

            if not 0 < rtt <= SYNC_RTT_LIMIT_US:
                continue

            if not 0 <= now_us - t2 <= 120_000_000:
                continue

        except (
            ValueError,
            KeyError,
            TypeError
        ):
            continue

        # Discard old observations after MCU reboot.
        if (
            entries[name]
            and t1 < entries[name][-1][0] - 1_000_000
        ):
            entries[name].clear()

        entries[name].append(
            (t1, t2, t3, t4, rtt)
        )

    models = {}

    for name, rows in entries.items():

        if not rows:
            continue

        newest = max(
            row[1] for row in rows
        )

        age = (
            now_us - newest
        ) / 1e6

        if age > SYNC_MAX_AGE_SECONDS:
            continue

        # Use the most recent 90 seconds.
        rows = [
            row for row in rows
            if newest - row[1] <= 90_000_000
        ]

        # Prefer low-RTT measurements.
        rows = sorted(
            rows,
            key=lambda row: row[4]
        )

        rows = rows[
            :max(4, int(len(rows) * 0.70))
        ]

        # Midpoints of the local and Pi clocks.
        local = np.array([
            (r[0] + r[3]) / 2
            for r in rows
        ], dtype=float)

        pi = np.array([
            (r[1] + r[2]) / 2
            for r in rows
        ], dtype=float)

        rtt = np.array([
            r[4] for r in rows
        ], dtype=float)

        x0 = float(
            np.median(local)
        )

        slope = 1.0

        # Fit clock drift when enough time has elapsed.
        if (
            len(rows) >= 5
            and np.ptp(local) >= 15_000_000
        ):
            weights = (
                1.0 / np.maximum(rtt, 1000.0)
            )

            fitted = float(
                np.polyfit(
                    local - x0,
                    pi - np.median(pi),
                    1,
                    w=weights
                )[0]
            )

            if abs(fitted - 1.0) <= 0.001:

                residual = (
                    pi - fitted * (local - x0)
                )

                med = np.median(residual)

                mad = np.median(
                    np.abs(residual - med)
                )

                good = (
                    np.abs(residual - med)
                    <= max(
                        1500.0,
                        3.0 * 1.4826 * mad
                    )
                )

                if (
                    good.sum() >= 4
                    and np.ptp(local[good]) >= 15_000_000
                ):
                    fitted2 = float(
                        np.polyfit(
                            (local - x0)[good],
                            (pi - np.median(pi))[good],
                            1,
                            w=weights[good]
                        )[0]
                    )

                    if abs(fitted2 - 1.0) <= 0.001:
                        fitted = fitted2

                slope = fitted

        pi0 = float(
            np.median(
                pi - slope * (local - x0)
            )
        )

        models[name] = ClockModel(
            x0,
            pi0,
            slope,
            age,
            len(rows),
            float(np.median(rtt) / 1000)
        )

    return models


# ---------------- Signal processing ----------------

def rms_curve(t, centered):
    """Calculate downsampled rolling 50-ms RMS."""

    if len(centered) < RMS_SAMPLES:
        return np.array([]), np.array([])

    power = np.convolve(
        centered * centered,
        np.ones(RMS_SAMPLES) / RMS_SAMPLES,
        mode="valid"
    )

    centers = t[
        RMS_SAMPLES // 2:
        RMS_SAMPLES // 2 + len(power)
    ]

    return (
        centers[::RMS_SAMPLES],
        np.sqrt(power[::RMS_SAMPLES])
    )


def arrays_for_plot(buffers, now, seconds, kind):
    """Combine buffered packets into a plotted time series."""

    parts = []

    for packet in buffers:

        t, values = packet[kind]

        if (
            len(t)
            and t[-1] >= now - seconds - 0.5
        ):
            valid = (
                (t >= now - seconds)
                & (t <= now + 0.25)
            )

            if valid.any():
                parts.append((
                    t[valid],
                    values[valid]
                ))

    if not parts:
        return np.array([]), np.array([])

    xx = []
    yy = []

    # Sort by Pi timestamp.
    parts.sort(
        key=lambda pair: pair[0][0]
    )

    for t, y in parts:

        # Prevent drawing lines across missing packets.
        if xx:
            xx.append(np.array([np.nan]))
            yy.append(np.array([np.nan]))

        xx.append(t - now)
        yy.append(y)

    return (
        np.concatenate(xx),
        np.concatenate(yy)
    )


# ---------------- Main ----------------

def main():

    parser = argparse.ArgumentParser()

    parser.add_argument(
        "--no-gateway",
        action="store_true"
    )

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
        "--seconds",
        type=float,
        default=6.0
    )

    parser.add_argument(
        "--timesync",
        type=Path,
        default=(
            Path.home() / "geomcu-timesync.csv"
        )
    )

    parser.add_argument(
        "--no-sync",
        action="store_true"
    )

    args = parser.parse_args()

    if args.seconds <= 0:
        parser.error(
            "--seconds must be positive"
        )

    # Optionally launch the existing gateway.
    gateway = None

    if not args.no_gateway:

        script = (
            Path(__file__)
            .resolve()
            .with_name("run_gateway.py")
        )

        if script.exists():
            gateway = subprocess.Popen(
                [sys.executable, str(script)],
                cwd=script.parent
            )
        else:
            print(
                "Gateway not found; connecting "
                "directly to MQTT."
            )

    # Incoming MQTT packets.
    inbox = Queue(maxsize=400)

    geo_buffers = {
        sensor: deque(maxlen=25)
        for sensor in GEO_NAMES
    }

    imu_buffers = deque(maxlen=160)

    last_rx = {
        sensor: -1e10
        for sensor in ALL_NAMES
    }

    last_geo_local = {
        sensor: None
        for sensor in GEO_NAMES
    }

    last_imu_local = None

    modes = {
        sensor: "WAITING"
        for sensor in ALL_NAMES
    }

    dropped = 0

    # ---------------- MQTT callbacks ----------------

    def on_connect(
        client,
        userdata,
        flags,
        reason_code,
        *extra
    ):

        if reason_code == 0:

            client.subscribe(GEO_TOPIC)
            client.subscribe(IMU_TOPIC)

            print(
                "Subscribed:",
                GEO_TOPIC,
                "and",
                IMU_TOPIC,
                flush=True
            )

        else:
            print(
                "MQTT error:",
                reason_code,
                flush=True
            )

    def on_message(client, userdata, message):

        nonlocal dropped

        received = time.monotonic()

        try:
            packet = json.loads(
                message.payload
            )

            # IMU packet.
            if message.topic == IMU_TOPIC:

                samples = np.asarray(
                    packet["samples"],
                    dtype=float
                )

                if (
                    samples.ndim != 2
                    or samples.shape[1] < 7
                    or len(samples) < 2
                ):
                    return

                if not np.isfinite(
                    samples[:, :7]
                ).all():
                    return

                inbox.put_nowait((
                    "imu",
                    received,
                    samples
                ))

            # Geophone packet.
            else:

                sensor = (
                    message.topic.rsplit("/", 1)[-1]
                )

                if sensor not in GEO_NAMES:
                    return

                values = np.asarray(
                    packet["data"],
                    dtype=float
                )

                if (
                    values.ndim != 1
                    or len(values) < 2
                    or not np.isfinite(values).all()
                ):
                    return

                local_end = packet.get(
                    "sendTime"
                )

                if local_end is not None:
                    local_end = float(local_end)

                inbox.put_nowait((
                    "geo",
                    sensor,
                    received,
                    local_end,
                    values
                ))

        except (
            KeyError,
            ValueError,
            TypeError,
            Full
        ):
            dropped += 1

    client = mqtt.Client(
        client_id="geomcu-three-plus-imu-visualizer"
    )

    client.on_connect = on_connect
    client.on_message = on_message

    # ---------------- Visualization ----------------

    fig, axes = plt.subplots(
        4,
        1,
        figsize=(13, 10),
        sharex=True
    )

    (
        wave_ax,
        rms_ax,
        accel_ax,
        gyro_ax
    ) = axes

    fig.suptitle(
        "Three Geophones + Bag IMU - Pi-clock aligned",
        fontsize=14
    )

    colors = {
        "geophone-1": "tab:blue",
        "geophone-2": "tab:orange",
        "geophone-3": "tab:green"
    }

    wave_lines = {}
    rms_lines = {}

    for sensor in GEO_NAMES:

        wave_lines[sensor], = wave_ax.plot(
            [],
            [],
            label=sensor,
            color=colors[sensor],
            linewidth=0.85
        )

        rms_lines[sensor], = rms_ax.plot(
            [],
            [],
            label=sensor,
            color=colors[sensor],
            linewidth=1.5
        )

    imu_accel_line, = accel_ax.plot(
        [],
        [],
        color="tab:purple",
        linewidth=1.3,
        label="Acceleration magnitude"
    )

    imu_gyro_line, = gyro_ax.plot(
        [],
        [],
        color="tab:red",
        linewidth=1.3,
        label="Angular velocity magnitude"
    )

    # Gravity reference on acceleration plot.
    accel_ax.axhline(
        9.80665,
        color="gray",
        linestyle="--",
        linewidth=0.9,
        alpha=0.7,
        label="Gravity (9.81)"
    )

    wave_ax.set_title(
        "Geophone waveforms (ADC baseline removed)"
    )

    rms_ax.set_title(
        "Geophone vibration energy (50-ms RMS)"
    )

    accel_ax.set_title(
        "Bag IMU: acceleration magnitude"
    )

    gyro_ax.set_title(
        "Bag IMU: angular velocity magnitude"
    )

    wave_ax.set_ylabel("ADC counts")
    rms_ax.set_ylabel("RMS counts")
    accel_ax.set_ylabel("m/s²")
    gyro_ax.set_ylabel("rad/s")

    gyro_ax.set_xlabel(
        "Seconds relative to Raspberry Pi time "
        "(now = 0)"
    )

    for ax in axes:
        ax.grid(
            True,
            alpha=0.25
        )

        ax.set_xlim(
            -args.seconds,
            0
        )

    wave_ax.legend(
        loc="upper left",
        ncol=3,
        fontsize=8
    )

    rms_ax.legend(
        loc="upper left",
        ncol=3,
        fontsize=8
    )

    accel_ax.legend(
        loc="upper left",
        fontsize=8
    )

    gyro_ax.legend(
        loc="upper left",
        fontsize=8
    )

    wave_ax.set_ylim(-100, 100)
    rms_ax.set_ylim(0, 30)
    accel_ax.set_ylim(0, 20)
    gyro_ax.set_ylim(0, 2)

    status = fig.text(
        0.5,
        0.008,
        "Waiting for MQTT data...",
        ha="center",
        va="bottom",
        fontsize=9
    )

    fig.subplots_adjust(
        top=0.92,
        bottom=0.115,
        hspace=0.45
    )

    plt.show(block=False)

    models = {}
    last_reload = -1e10

    # ---------------- Main update loop ----------------

    try:
        client.connect(
            args.broker,
            args.port,
            keepalive=60
        )

        client.loop_start()

        while plt.fignum_exists(fig.number):

            now = time.monotonic()

            # Refresh clock models from UDP sync CSV.
            if (
                not args.no_sync
                and now - last_reload >= SYNC_REFRESH_SECONDS
            ):

                models = load_clock_models(
                    args.timesync,
                    int(now * 1e6)
                )

                last_reload = now

            # Read queued MQTT packets.
            while True:

                try:
                    msg = inbox.get_nowait()
                except Empty:
                    break

                # ---------------- Geophones ----------------

                if msg[0] == "geo":

                    (
                        _,
                        sensor,
                        rx,
                        local_end,
                        values
                    ) = msg

                    # Detect MCU clock reset.
                    if (
                        local_end is not None
                        and last_geo_local[sensor] is not None
                        and local_end
                        < last_geo_local[sensor] - 1_000_000
                    ):

                        geo_buffers[sensor].clear()

                        print(
                            f"{sensor}: MCU clock reset",
                            flush=True
                        )

                    if local_end is not None:
                        last_geo_local[sensor] = local_end

                    # Local timestamps relative to final sample.
                    local_delta = (
                        -np.arange(
                            len(values) - 1,
                            -1,
                            -1
                        ) * (1e6 / GEO_FS)
                    )

                    model = models.get(sensor)

                    # Apply Pi clock correction.
                    if (
                        local_end is not None
                        and model is not None
                    ):

                        t = model.to_pi_seconds(
                            local_end + local_delta
                        )

                        if rx - 4.0 <= t[-1] <= rx + 0.4:
                            mode = "SYNC"

                        else:
                            t = (
                                rx + local_delta / 1e6
                            )

                            mode = (
                                "RX FALLBACK (clock mismatch)"
                            )

                    else:
                        t = rx + local_delta / 1e6
                        mode = "RX FALLBACK"

                    # Remove ADC baseline.
                    centered = (
                        values - np.median(values)
                    )

                    # Calculate 50-ms vibration RMS.
                    rms_t, rms_values = rms_curve(
                        t,
                        centered
                    )

                    geo_buffers[sensor].append({
                        "rx": rx,
                        "wave": (t, centered),
                        "rms": (rms_t, rms_values)
                    })

                    last_rx[sensor] = rx
                    modes[sensor] = mode

                # ---------------- IMU ----------------

                else:

                    _, rx, samples = msg

                    # First column: ESP32 microsecond timestamp.
                    local_us = samples[:, 0]

                    if (
                        last_imu_local is not None
                        and local_us[0]
                        < last_imu_local - 1_000_000
                    ):

                        imu_buffers.clear()

                        print(
                            "bag-imu-1: ESP32 clock reset",
                            flush=True
                        )

                    last_imu_local = float(
                        local_us[-1]
                    )

                    model = models.get(IMU_NAME)

                    if model is not None:

                        t = model.to_pi_seconds(
                            local_us
                        )

                        if rx - 3.0 <= t[-1] <= rx + 0.4:
                            mode = "SYNC"

                        else:
                            t = rx + (
                                local_us - local_us[-1]
                            ) / 1e6

                            mode = (
                                "RX FALLBACK (clock mismatch)"
                            )

                    else:
                        t = rx + (
                            local_us - local_us[-1]
                        ) / 1e6

                        mode = "RX FALLBACK"

                    # IMU samples:
                    # [timestamp, ax, ay, az, gx, gy, gz, ...]
                    accel = np.linalg.norm(
                        samples[:, 1:4],
                        axis=1
                    )

                    gyro = np.linalg.norm(
                        samples[:, 4:7],
                        axis=1
                    )

                    imu_buffers.append({
                        "rx": rx,
                        "accel": (t, accel),
                        "gyro": (t, gyro)
                    })

                    last_rx[IMU_NAME] = rx
                    modes[IMU_NAME] = mode

            # ---------------- Update plots ----------------

            # Remove old packet batches.
            for sensor in GEO_NAMES:

                while (
                    geo_buffers[sensor]
                    and geo_buffers[sensor][0]["rx"]
                    < now - args.seconds - 5.0
                ):
                    geo_buffers[sensor].popleft()

            while (
                imu_buffers
                and imu_buffers[0]["rx"]
                < now - args.seconds - 5.0
            ):
                imu_buffers.popleft()

            # Geophone waveforms and RMS.
            for sensor in GEO_NAMES:

                for lines, kind in (
                    (wave_lines, "wave"),
                    (rms_lines, "rms")
                ):

                    if (
                        now - last_rx[sensor]
                        <= STALE_SECONDS
                    ):

                        x, y = arrays_for_plot(
                            geo_buffers[sensor],
                            now,
                            args.seconds,
                            kind
                        )

                        lines[sensor].set_data(x, y)

                    else:
                        lines[sensor].set_data(
                            [],
                            []
                        )

            # IMU acceleration and gyro.
            for line, kind in (
                (imu_accel_line, "accel"),
                (imu_gyro_line, "gyro")
            ):

                if (
                    now - last_rx[IMU_NAME]
                    <= STALE_SECONDS
                ):

                    x, y = arrays_for_plot(
                        imu_buffers,
                        now,
                        args.seconds,
                        kind
                    )

                    line.set_data(x, y)

                else:
                    line.set_data([], [])

            # ---------------- Automatic Y scaling ----------------

            for ax, lines, minimum, nonnegative in (
                (
                    wave_ax,
                    wave_lines.values(),
                    100.0,
                    False
                ),
                (
                    rms_ax,
                    rms_lines.values(),
                    30.0,
                    True
                ),
                (
                    accel_ax,
                    (imu_accel_line,),
                    20.0,
                    True
                ),
                (
                    gyro_ax,
                    (imu_gyro_line,),
                    2.0,
                    True
                )
            ):

                visible = []

                for line in lines:

                    xx = np.asarray(
                        line.get_xdata()
                    )

                    yy = np.asarray(
                        line.get_ydata()
                    )

                    valid = (
                        np.isfinite(xx)
                        & np.isfinite(yy)
                        & (xx >= -args.seconds)
                        & (xx <= 0)
                    )

                    if valid.any():
                        visible.append(yy[valid])

                if visible:

                    data = np.concatenate(
                        visible
                    )

                    if nonnegative:

                        ax.set_ylim(
                            0,
                            max(
                                minimum,
                                float(np.max(data)) * 1.15
                            )
                        )

                    else:

                        amp = max(
                            minimum,
                            float(
                                np.max(np.abs(data))
                            ) * 1.15
                        )

                        ax.set_ylim(
                            -amp,
                            amp
                        )

            # ---------------- Synchronization status ----------------

            parts = []

            for name, label in (
                ("geophone-1", "G1"),
                ("geophone-2", "G2"),
                ("geophone-3", "G3"),
                (IMU_NAME, "IMU")
            ):

                if (
                    now - last_rx[name]
                    > STALE_SECONDS
                ):

                    parts.append(
                        f"{label}: OFFLINE"
                    )

                else:

                    model = models.get(name)

                    age_info = ""

                    if (
                        model is not None
                        and modes[name] == "SYNC"
                    ):

                        age_info = (
                            f" ({model.age:.0f}s sync age)"
                        )

                    parts.append(
                        f"{label}: "
                        f"{modes[name]}"
                        f"{age_info}"
                    )

            status.set_text(
                "  |  ".join(parts)
                + f"\nDropped/invalid MQTT packets: {dropped}"
            )

            plt.pause(UPDATE_SECONDS)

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
                gateway.wait(timeout=4)

            except subprocess.TimeoutExpired:
                gateway.kill()
                gateway.wait()

        plt.close("all")


if __name__ == "__main__":
    main()
