
"""Smart bag: three geophones + ESP32 IMU, automatic labeled calibration.

Run:
    python geophone_triangle.py

Calibration:
    LOW, MEDIUM, HIGH strength rounds.
    Each round contains N_SETS repetitions of:
        G1 -> G2 -> G3 -> centroid

Wait for READY before tapping.

After calibration, switches to live location estimation.

Location prediction uses:
    - Three geophone RMS amplitude ratios
    - Low-weight IMU motion features

This is not physical TDOA triangulation.
"""

import csv
import io
import json
import queue
import shutil
import time

from collections import defaultdict, deque
from datetime import datetime
from pathlib import Path

import matplotlib.pyplot as plt
import numpy as np
import paho.mqtt.client as mqtt


# =========================== CONFIG ===========================

BROKER = "127.0.0.1"
PORT = 1883

SYNC_CSV = Path.home() / "geomcu-timesync.csv"
OUTPUT_DIR = Path.home() / "bag_training"

# Physical bag geometry:
# G1 = top RIGHT
# G2 = top LEFT
# G3 = bottom CENTER

TOP_SPACING_CM = 22.86       # G1 to G2: 9 inches total
BOTTOM_DROP_CM = 68.58      # G3: 27 inches below midpoint
IMU_BELOW_G3_CM = 10.16     # IMU: 4 inches below G3

# Sensor calibration taps are slightly inward.
CALIBRATION_INSET = 0.05

# Number of G1/G2/G3/center sets per strength.
N_SETS = 2

STRENGTHS = ("low", "medium", "high")
TARGETS = ("g1", "g2", "g3", "center")

# Geophone sampling.
GEO_SAMPLE_HZ = 500

# 100-ms RMS.
RMS_SAMPLES = 50

# Live energy plot: 50-ms blocks.
PLOT_BLOCK = 25

# Impact detection.
MIN_TAP_RMS = 12.0
NOISE_MULTIPLIER = 3.0

# Time between taps.
COUNTDOWN_SECONDS = 3.0

# Event windows.
GEO_AFTER_S = 0.50
IMU_AFTER_S = 1.20

CAPTURE_TIMEOUT_S = 5.0

# Visualization.
PLOT_SECONDS = 8.0

# UDP time synchronization.
SYNC_RTT_MAX_US = 10000
SYNC_MAX_AGE_S = 35.0

# ==============================================================


GEOS = (
    "geophone-1",
    "geophone-2",
    "geophone-3"
)

IMU = "bag-imu-1"

GEO_TOPIC = "geoscope/node1/+"
IMU_TOPIC = "geoscope/imu/bag-1"

ALL = (*GEOS, IMU)


# =========================== GEOMETRY ==========================

CENTROID = np.array([
    TOP_SPACING_CM / 2,
    BOTTOM_DROP_CM / 3
], dtype=float)

SENSOR_XY = {
    "g1": np.array([
        TOP_SPACING_CM, 0.0
    ]),

    "g2": np.array([
        0.0, 0.0
    ]),

    "g3": np.array([
        TOP_SPACING_CM / 2,
        BOTTOM_DROP_CM
    ]),
}

CAL_XY = {
    label: (
        pos * (1 - CALIBRATION_INSET)
        + CENTROID * CALIBRATION_INSET
    )
    for label, pos in SENSOR_XY.items()
}

CAL_XY["center"] = CENTROID


# Build the complete labeled experiment.
TRIALS = [
    (strength, set_number, label)

    for strength in STRENGTHS

    for set_number in range(
        1, N_SETS + 1
    )

    for label in TARGETS
]


# ======================== TIME SYNC ============================

class Clock:

    def __init__(
        self,
        local0,
        pi0,
        rate
    ):
        self.local0 = local0
        self.pi0 = pi0
        self.rate = rate

    def convert(self, local_us):

        return (
            self.pi0
            + self.rate
            * (
                np.asarray(local_us)
                - self.local0
            )
        ) / 1e6


def read_sync_models(path, now_us):
    """Estimate MCU-to-Pi clock mappings."""

    if not path.exists():
        return {}

    try:
        with path.open("rb") as f:

            f.seek(0, 2)
            end = f.tell()

            f.seek(
                max(0, end - 220000)
            )

            if end > 220000:
                f.readline()

            tail = f.read().decode(
                "utf-8",
                errors="ignore"
            )

    except OSError:
        return {}

    groups = defaultdict(list)

    for row in csv.reader(
        io.StringIO(tail)
    ):

        if (
            len(row) != 9
            or row[0] not in ALL
        ):
            continue

        try:
            sensor = row[0]

            t1, t2, t3, t4 = map(
                int,
                row[5:9]
            )

            rtt = float(row[4])

        except ValueError:
            continue

        if not (
            0 <= now_us - t2 <= 90_000_000
        ):
            continue

        # Detect resets.
        if (
            groups[sensor]
            and t1
            < groups[sensor][-1][0] - 1_000_000
        ):
            groups[sensor].clear()

        if 0 < rtt <= SYNC_RTT_MAX_US:
            groups[sensor].append(
                (t1, t2, t3, t4, rtt)
            )

    models = {}

    for sensor, rows in groups.items():

        if not rows:
            continue

        age = (
            now_us - rows[-1][1]
        ) / 1e6

        if age > SYNC_MAX_AGE_S:
            continue

        newest = max(
            r[1] for r in rows
        )

        rows = [
            r for r in rows
            if newest - r[1] < 60_000_000
        ]

        # Prefer low-RTT measurements.
        rows.sort(
            key=lambda r: r[4]
        )

        rows = rows[
            :max(
                4,
                int(len(rows) * 0.7)
            )
        ]

        local = np.array([
            (r[0] + r[3]) / 2
            for r in rows
        ], dtype=float)

        pi = np.array([
            (r[1] + r[2]) / 2
            for r in rows
        ], dtype=float)

        x0 = float(
            np.median(local)
        )

        rate = 1.0

        if (
            len(rows) >= 5
            and np.ptp(local) > 15e6
        ):

            fit = float(
                np.polyfit(
                    local - x0,
                    pi - np.median(pi),
                    1
                )[0]
            )

            if abs(fit - 1.0) < 0.001:
                rate = fit

        pi0 = float(
            np.median(
                pi - rate * (local - x0)
            )
        )

        models[sensor] = Clock(
            x0,
            pi0,
            rate
        )

    return models


# ===================== GEOPHONE PROCESSING =====================

def rms_envelope(t, y):
    """50-ms RMS for live plotting."""

    n = len(y) // PLOT_BLOCK

    if not n:
        return np.empty((0, 2))

    blocks = y[
        :n * PLOT_BLOCK
    ].reshape(
        n,
        PLOT_BLOCK
    )

    ts = t[
        :n * PLOT_BLOCK
    ].reshape(
        n,
        PLOT_BLOCK
    ).mean(axis=1)

    rms = np.sqrt(
        np.mean(
            blocks ** 2,
            axis=1
        )
    )

    return np.column_stack(
        (ts, rms)
    )


def geophone_features(chunks, event_t):
    """Extract event-specific geophone features."""

    pieces_t = []
    pieces_y = []

    clipped = False

    for ch in chunks:

        mask = (
            (ch["t"] >= event_t - 0.12)
            & (ch["t"] <= event_t + GEO_AFTER_S)
        )

        if np.any(mask):

            pieces_t.append(
                ch["t"][mask]
            )

            pieces_y.append(
                ch["y"][mask]
            )

            clipped |= ch["clipped"]

    if not pieces_y:
        return None

    ts = np.concatenate(pieces_t)
    y = np.concatenate(pieces_y)

    order = np.argsort(ts)

    ts = ts[order]
    y = y[order]

    if len(y) < 12:
        return None

    # Avoid RMS calculation across missing data.
    breaks = np.where(
        np.diff(ts) > 0.006
    )[0] + 1

    segments = np.split(
        y,
        breaks
    )

    max_rms = 0.0

    for seg in segments:

        if not len(seg):
            continue

        width = min(
            RMS_SAMPLES,
            len(seg)
        )

        rms = np.sqrt(
            np.convolve(
                seg * seg,
                np.ones(width) / width,
                "valid"
            )
        )

        max_rms = max(
            max_rms,
            float(np.max(rms))
        )

    return {
        "peak": float(
            np.max(np.abs(y))
        ),

        "rms100": max_rms,

        "samples": int(len(y)),

        "clipped": int(clipped),
    }


# ======================== IMU PROCESSING =======================

def imu_features(chunks, event_t):
    """Measure IMU motion before and after impact."""

    parts = [
        np.column_stack((
            ch["t"],
            ch["v"]
        ))

        for ch in chunks

        if (
            len(ch["t"])
            and ch["t"][-1] >= event_t - 0.75
            and ch["t"][0] <= event_t + IMU_AFTER_S
        )
    ]

    if not parts:
        return None

    a = np.concatenate(parts)

    a = a[
        np.argsort(a[:, 0])
    ]

    # Pre-impact period.
    pre = a[
        (a[:, 0] >= event_t - 0.60)
        & (a[:, 0] <= event_t - 0.10)
    ]

    # Immediate impact response.
    hit = a[
        (a[:, 0] >= event_t - 0.08)
        & (a[:, 0] <= event_t + 0.30)
    ]

    # Post-impact swinging.
    post = a[
        (a[:, 0] >= event_t)
        & (a[:, 0] <= event_t + IMU_AFTER_S)
    ]

    if (
        len(pre) < 4
        or len(hit) < 4
        or len(post) < 15
    ):
        return None

    # Estimate the pre-impact gravity vector.
    gravity0 = np.median(
        pre[:, 1:4],
        axis=0
    )

    # Approximate dynamic acceleration.
    dyn = (
        hit[:, 1:4]
        - gravity0
    )

    dynamic_norm = np.linalg.norm(
        dyn,
        axis=1
    )

    pre_gyro = np.linalg.norm(
        pre[:, 4:7],
        axis=1
    )

    post_gyro = np.linalg.norm(
        post[:, 4:7],
        axis=1
    )

    direction = dyn[
        int(np.argmax(dynamic_norm))
    ]

    if a.shape[1] >= 10:
        mags = post[:, 7:10]
    else:
        mags = np.empty((0, 3))

    mag_valid = bool(
        len(mags)
        and np.any(
            np.abs(mags) > 0.001
        )
    )

    return {
        "imu_pre_gyro_rms": float(
            np.sqrt(
                np.mean(pre_gyro ** 2)
            )
        ),

        "imu_post_gyro_rms": float(
            np.sqrt(
                np.mean(post_gyro ** 2)
            )
        ),

        "imu_post_gyro_peak": float(
            np.max(post_gyro)
        ),

        "imu_impact_accel_peak": float(
            np.max(dynamic_norm)
        ),

        "imu_post_accel_mag_peak": float(
            np.max(
                np.linalg.norm(
                    post[:, 1:4],
                    axis=1
                )
            )
        ),

        "imu_impact_dx": float(direction[0]),
        "imu_impact_dy": float(direction[1]),
        "imu_impact_dz": float(direction[2]),

        "imu_post_gx_mean": float(
            np.mean(post[:, 4])
        ),

        "imu_post_gy_mean": float(
            np.mean(post[:, 5])
        ),

        "imu_post_gz_mean": float(
            np.mean(post[:, 6])
        ),

        "imu_mag_valid": int(mag_valid),

        "imu_mx_mean": (
            float(np.mean(mags[:, 0]))
            if mag_valid else None
        ),

        "imu_my_mean": (
            float(np.mean(mags[:, 1]))
            if mag_valid else None
        ),

        "imu_mz_mean": (
            float(np.mean(mags[:, 2]))
            if mag_valid else None
        ),
    }


# =========================== MODEL ============================

def fingerprint(r):
    """Geophone ratios plus IMU motion features."""

    v = np.maximum(
        [
            r[f"g{i}_rms100"]
            for i in (1, 2, 3)
        ],
        0.5
    )

    return np.array([
        np.log(v[0] / v[1]),
        np.log(v[0] / v[2]),
        np.log(v[1] / v[2]),

        np.log1p(
            r["imu_pre_gyro_rms"]
        ),

        np.log1p(
            r["imu_post_gyro_rms"]
        ),

        np.log1p(
            r["imu_impact_accel_peak"]
        ),

    ], dtype=float)


def predict(row, calibrations):
    """Predict location using calibrated sensor fingerprints."""

    grouped = defaultdict(list)

    for r in calibrations:

        key = (
            r["strength"],
            r["location_label"]
        )

        grouped[key].append(
            fingerprint(r)
        )

    if len({
        label for _, label in grouped
    }) < 4:
        return None

    labels = []
    prototype_vectors = []

    for key, features in grouped.items():

        labels.append(key)

        prototype_vectors.append(
            np.median(
                np.vstack(features),
                axis=0
            )
        )

    p = np.vstack(
        prototype_vectors
    )

    target = fingerprint(row)

    # Normalize each feature.
    scale = np.maximum(
        np.std(p, axis=0),
        [
            0.18, 0.18, 0.18,
            0.35, 0.35, 0.35
        ]
    )

    # Give the geophone ratios more weight.
    factors = np.array([
        1.0, 1.0, 1.0,
        0.18, 0.22, 0.22
    ])

    distances = np.linalg.norm(
        (
            (p - target) / scale
        ) * factors,
        axis=1
    )

    nearest = np.argsort(distances)[
        :min(4, len(distances))
    ]

    weights = (
        1.0
        / np.maximum(
            distances[nearest],
            0.04
        ) ** 3
    )

    positions = np.array([
        CAL_XY[
            labels[i][1]
        ]
        for i in nearest
    ])

    xy = np.average(
        positions,
        axis=0,
        weights=weights
    )

    nearest_index = int(
        np.argmin(distances)
    )

    strength, loc = labels[
        nearest_index
    ]

    return (
        xy,
        strength,
        loc,
        float(np.min(distances))
    )


# ========================= CSV FIELDS ==========================

EVENT_FIELDS = [
    "event_id",
    "phase",
    "strength",
    "strength_round",
    "set_number",
    "location_label",
    "true_x_cm",
    "true_y_cm",
    "tap_pi_s",

    "g1_peak",
    "g2_peak",
    "g3_peak",

    "g1_rms100",
    "g2_rms100",
    "g3_rms100",

    "g1_samples",
    "g2_samples",
    "g3_samples",

    "g1_clipped",
    "g2_clipped",
    "g3_clipped",

    "g1_g2",
    "g1_g3",
    "g2_g3",

    "imu_pre_gyro_rms",
    "imu_post_gyro_rms",
    "imu_post_gyro_peak",
    "imu_impact_accel_peak",
    "imu_post_accel_mag_peak",

    "imu_impact_dx",
    "imu_impact_dy",
    "imu_impact_dz",

    "imu_post_gx_mean",
    "imu_post_gy_mean",
    "imu_post_gz_mean",

    "imu_mag_valid",
    "imu_mx_mean",
    "imu_my_mean",
    "imu_mz_mean",

    "pred_x_cm",
    "pred_y_cm",

    "nearest_strength",
    "nearest_location",
    "match_distance",

    "g1_sync_mode",
    "g2_sync_mode",
    "g3_sync_mode",
    "imu_sync_mode",
]


# =========================== MAIN ============================

def main():

    if (
        N_SETS <= 0
        or TOP_SPACING_CM <= 0
        or BOTTOM_DROP_CM <= 0
    ):
        raise ValueError(
            "Check N_SETS and bag geometry"
        )

    # Create output directory.
    run = (
        OUTPUT_DIR
        / datetime.now().strftime(
            "%Y%m%d_%H%M%S"
        )
    )

    run.mkdir(
        parents=True,
        exist_ok=True
    )

    # Session metadata.
    session = {
        "geometry_cm": {
            "g1": SENSOR_XY["g1"].tolist(),
            "g2": SENSOR_XY["g2"].tolist(),
            "g3": SENSOR_XY["g3"].tolist(),
            "imu": [
                TOP_SPACING_CM / 2,
                BOTTOM_DROP_CM + IMU_BELOW_G3_CM
            ],
        },

        "calibration_xy_cm": {
            k: v.tolist()
            for k, v in CAL_XY.items()
        },

        "N_SETS": N_SETS,

        "strengths": STRENGTHS,

        "ordered_targets": TARGETS,

        "notes": (
            "Strengths are instructed labels, "
            "not force in Newtons. "
            "Start each tap from a stopped bag. "
            "Swing is measured after impact."
        ),
    }

    (run / "session.json").write_text(
        json.dumps(
            session,
            indent=2
        )
    )

    (run / "notes.txt").write_text(
        "Bag type/fill:\n"
        "Actual tap locations / mounting:\n"
        "Power and amplifier gains:\n"
        "User/session identifier:\n"
        "Other:\n"
    )

    print(
        f"Recording to {run}",
        flush=True
    )

    # ---------------- Buffers ----------------

    inbox = queue.Queue(
        maxsize=600
    )

    geodata = {
        s: deque(maxlen=25)
        for s in GEOS
    }

    env = {
        s: deque(maxlen=700)
        for s in GEOS
    }

    imudata = deque(
        maxlen=350
    )

    last_rx = {
        s: -1e9
        for s in ALL
    }

    mode = {
        s: "WAIT"
        for s in ALL
    }

    last_local = {
        s: None
        for s in ALL
    }

    dropped = 0
    models = {}

    # ---------------- Experiment state ----------------

    calibration = []
    index = 0

    state = "WAIT_SENSORS"

    ready_time = float("inf")

    event_time = None

    collecting_since = 0.0

    result_text = "Waiting for four devices"

    strength_hints = {
        "low": (
            "Light tap; ideally no swing after impact"
        ),

        "medium": (
            "Medium tap; some swing expected"
        ),

        "high": (
            "Strong controlled tap; more swing expected"
        ),
    }

    event_id = 0

    # ---------------- MQTT callbacks ----------------

    def mqtt_connect(
        client,
        userdata,
        flags,
        reason_code,
        *extra
    ):

        if reason_code == 0:

            client.subscribe(
                GEO_TOPIC
            )

            client.subscribe(
                IMU_TOPIC
            )

            print(
                "Subscribed to geophones and IMU",
                flush=True
            )

        else:
            print(
                "MQTT connection failed:",
                reason_code,
                flush=True
            )

    def mqtt_message(
        client,
        userdata,
        msg
    ):

        nonlocal dropped

        try:
            packet = json.loads(
                msg.payload
            )

            inbox.put_nowait((
                msg.topic,
                time.monotonic(),
                packet
            ))

        except (
            ValueError,
            TypeError,
            queue.Full
        ):
            dropped += 1

    client = mqtt.Client(
        client_id="bag-3geophone-imu-cal"
    )

    client.on_connect = mqtt_connect
    client.on_message = mqtt_message

    # ====================== VISUALIZATION ======================

    fig, axes = plt.subplots(
        4,
        1,
        figsize=(11, 10),
        gridspec_kw={
            "height_ratios": [
                2.5, 1, 0.65, 0.65
            ]
        }
    )

    axmap, axrms, axacc, axgyro = axes

    fig.subplots_adjust(
        top=0.82,
        bottom=0.09,
        hspace=0.52
    )

    headline = fig.text(
        0.5,
        0.955,
        "Connecting...",
        ha="center",
        size=15,
        weight="bold"
    )

    subline = fig.text(
        0.5,
        0.915,
        "",
        ha="center",
        size=11
    )

    footer = fig.text(
        0.5,
        0.025,
        "",
        ha="center",
        size=9
    )

    # Triangle map.
    outline = np.vstack([
        SENSOR_XY["g2"],
        SENSOR_XY["g1"],
        SENSOR_XY["g3"],
        SENSOR_XY["g2"]
    ])

    axmap.plot(
        outline[:, 0],
        outline[:, 1],
        color="gray"
    )

    colors = {
        "geophone-1": "tab:blue",
        "geophone-2": "tab:orange",
        "geophone-3": "tab:green"
    }

    for i in range(1, 4):

        name = f"g{i}"
        xy = SENSOR_XY[name]

        axmap.scatter(
            *xy,
            color=colors[GEOS[i - 1]],
            s=90
        )

        axmap.annotate(
            name.upper(),
            xy,
            xytext=(8, -7),
            textcoords="offset points"
        )

    axmap.scatter(
        *CENTROID,
        marker="x",
        color="gray"
    )

    axmap.annotate(
        "C",
        CENTROID,
        xytext=(7, 3),
        textcoords="offset points"
    )

    target_dot, = axmap.plot(
        [],
        [],
        "x",
        color="tab:purple",
        ms=12,
        mew=3,
        label="Tap target"
    )

    estimate_dot, = axmap.plot(
        [],
        [],
        "ro",
        ms=12,
        label="Predicted"
    )

    axmap.set(
        xlim=(
            -8,
            TOP_SPACING_CM + 8
        ),

        ylim=(
            BOTTOM_DROP_CM + 7,
            -8
        ),

        xlabel="Horizontal position (cm)",
        ylabel="Downward position (cm)"
    )

    axmap.set_aspect(
        "equal",
        adjustable="box"
    )

    axmap.legend(
        loc="lower right",
        fontsize=8
    )

    axmap.grid(
        alpha=0.2
    )

    # Geophone energy graph.
    energy_lines = {}

    for s, c in colors.items():

        energy_lines[s], = axrms.plot(
            [],
            [],
            color=c,
            label=s,
            lw=1.5
        )

    axrms.set(
        ylabel="Geophone RMS",
        xlim=(-PLOT_SECONDS, 0),
        ylim=(0, 30)
    )

    axrms.legend(
        loc="upper left",
        ncol=3,
        fontsize=8
    )

    # IMU graphs.
    imu_accel_line, = axacc.plot(
        [],
        [],
        color="tab:purple"
    )

    imu_gyro_line, = axgyro.plot(
        [],
        [],
        color="tab:red"
    )

    axacc.set(
        ylabel="Accel |a| (m/s²)",
        xlim=(-PLOT_SECONDS, 0)
    )

    axacc.axhline(
        9.80665,
        ls="--",
        color="gray",
        alpha=0.6
    )

    axgyro.set(
        ylabel="Gyro |ω| (rad/s)",
        xlabel="Seconds before now",
        xlim=(-PLOT_SECONDS, 0)
    )

    for ax in (
        axrms,
        axacc,
        axgyro
    ):
        ax.grid(alpha=0.25)

    # ======================= MQTT LOOP =========================

    try:
        client.connect(
            BROKER,
            PORT,
            keepalive=60
        )

        client.loop_start()

        last_sync_update = -1e10

        with (
            (run / "raw_geophones.jsonl").open("w") as rawgeo,
            (run / "raw_imu.jsonl").open("w") as rawimu,
            (run / "events.csv").open(
                "w", newline=""
            ) as event_file
        ):

            writer = csv.DictWriter(
                event_file,
                EVENT_FIELDS
            )

            writer.writeheader()

            while plt.fignum_exists(fig.number):

                now = time.monotonic()

                # Update clock models.
                if (
                    now - last_sync_update >= 2.0
                ):

                    models = read_sync_models(
                        SYNC_CSV,
                        int(now * 1e6)
                    )

                    last_sync_update = now

                # ================== READ MQTT ==================

                while True:

                    try:
                        topic, rx, payload = (
                            inbox.get_nowait()
                        )

                    except queue.Empty:
                        break

                    # ---------------- IMU ----------------

                    if topic == IMU_TOPIC:

                        try:
                            v = np.asarray(
                                payload["samples"],
                                dtype=float
                            )

                            if (
                                v.ndim != 2
                                or v.shape[1] < 7
                                or len(v) < 2
                                or not np.isfinite(v).all()
                            ):
                                raise ValueError(
                                    "Bad IMU samples"
                                )

                            local = v[:, 0]

                            # Detect ESP32 reset.
                            if (
                                last_local[IMU] is not None
                                and local[-1]
                                < last_local[IMU] - 1e6
                            ):

                                imudata.clear()

                                print(
                                    "IMU clock reset",
                                    flush=True
                                )

                            last_local[IMU] = float(
                                local[-1]
                            )

                            model = models.get(IMU)

                            t = (
                                model.convert(local)
                                if model
                                else None
                            )

                            valid_sync = (
                                t is not None
                                and rx - 3.0
                                <= t[-1]
                                <= rx + 0.35
                            )

                            if not valid_sync:

                                t = (
                                    rx
                                    + (
                                        local
                                        - local[-1]
                                    ) / 1e6
                                )

                            mode[IMU] = (
                                "SYNC"
                                if valid_sync
                                else "RX FALLBACK"
                            )

                            imudata.append({
                                "t": t,
                                "v": v[:, 1:],
                                "rx": rx
                            })

                            last_rx[IMU] = rx

                            rawimu.write(
                                json.dumps({
                                    "rx_pi_s": rx,
                                    "mode": mode[IMU],
                                    "payload": payload
                                }) + "\n"
                            )

                        except (
                            KeyError,
                            ValueError,
                            TypeError
                        ):
                            dropped += 1

                        continue

                    # ---------------- Geophones ----------------

                    sensor = topic.rsplit(
                        "/", 1
                    )[-1]

                    if (
                        topic.startswith(
                            "geoscope/node1/"
                        )
                        and sensor in GEOS
                    ):

                        try:
                            yraw = np.asarray(
                                payload["data"],
                                dtype=float
                            )

                            if (
                                yraw.ndim != 1
                                or len(yraw) < PLOT_BLOCK
                                or not np.isfinite(yraw).all()
                            ):
                                raise ValueError(
                                    "Bad geophone samples"
                                )

                            local_end = float(
                                payload["sendTime"]
                            )

                            # MCU reset detection.
                            if (
                                last_local[sensor] is not None
                                and local_end
                                < last_local[sensor] - 1e6
                            ):

                                geodata[sensor].clear()
                                env[sensor].clear()

                                print(
                                    sensor,
                                    "clock reset",
                                    flush=True
                                )

                            last_local[sensor] = local_end

                            # Reconstruct each sample time.
                            local_t = (
                                local_end
                                - np.arange(
                                    len(yraw) - 1,
                                    -1,
                                    -1
                                ) * (
                                    1e6 / GEO_SAMPLE_HZ
                                )
                            )

                            model = models.get(sensor)

                            t = (
                                model.convert(local_t)
                                if model
                                else None
                            )

                            valid_sync = (
                                t is not None
                                and rx - 4.0
                                <= t[-1]
                                <= rx + 0.35
                            )

                            if not valid_sync:

                                t = (
                                    rx
                                    - np.arange(
                                        len(yraw) - 1,
                                        -1,
                                        -1
                                    ) / GEO_SAMPLE_HZ
                                )

                            mode[sensor] = (
                                "SYNC"
                                if valid_sync
                                else "RX FALLBACK"
                            )

                            # Remove ADC bias.
                            yc = (
                                yraw
                                - np.median(yraw)
                            )

                            # Save processed data.
                            geodata[sensor].append({
                                "t": t,
                                "y": yc,
                                "rx": rx,

                                "clipped": bool(
                                    np.any(
                                        (yraw <= 10)
                                        | (yraw >= 4085)
                                    )
                                )
                            })

                            env[sensor].extend(
                                rms_envelope(t, yc)
                            )

                            last_rx[sensor] = rx

                            # Preserve original MQTT packet.
                            rawgeo.write(
                                json.dumps({
                                    "sensor": sensor,
                                    "rx_pi_s": rx,
                                    "mode": mode[sensor],
                                    "payload": payload
                                }) + "\n"
                            )

                        except (
                            KeyError,
                            ValueError,
                            TypeError
                        ):
                            dropped += 1

                # Save raw data continuously.
                rawgeo.flush()
                rawimu.flush()

                # ============== EXPERIMENT STATE ==============

                online = all(
                    now - last_rx[s] < 3.5
                    for s in ALL
                )

                if (
                    not online
                    and state != "COLLECT"
                ):
                    state = "WAIT_SENSORS"

                elif (
                    online
                    and state == "WAIT_SENSORS"
                ):

                    state = "COUNTDOWN"

                    ready_time = (
                        now + COUNTDOWN_SECONDS
                    )

                # Finish countdown.
                if (
                    state == "COUNTDOWN"
                    and now >= ready_time
                ):
                    state = "READY"

                # ============== IMPACT DETECTION ==============

                if state == "READY":

                    candidates = []

                    for sensor in GEOS:

                        prior = [
                            e
                            for t, e in env[sensor]
                            if (
                                ready_time - 1.5
                                <= t
                                < ready_time - 0.15
                            )
                        ]

                        noise = (
                            float(np.median(prior))
                            if prior
                            else 0.0
                        )

                        threshold = max(
                            MIN_TAP_RMS,
                            noise * NOISE_MULTIPLIER
                        )

                        candidates.extend([
                            (float(t), sensor)

                            for t, e in env[sensor]

                            if (
                                ready_time <= t
                                <= now + 0.05
                                and e >= threshold
                            )
                        ])

                    if candidates:

                        event_time, trigger_sensor = min(
                            candidates
                        )

                        collecting_since = now

                        state = "COLLECT"

                        print(
                            f"Detected tap by "
                            f"{trigger_sensor} at "
                            f"{event_time:.3f}s",
                            flush=True
                        )

                # ============== EVENT COLLECTION ==============

                if state == "COLLECT":

                    have_geo = all(
                        geodata[s]
                        and (
                            geodata[s][-1]["t"][-1]
                            >= event_time + GEO_AFTER_S
                        )

                        for s in GEOS
                    )

                    have_imu = bool(
                        imudata
                        and (
                            imudata[-1]["t"][-1]
                            >= event_time + IMU_AFTER_S
                        )
                    )

                    timed_out = (
                        now - collecting_since
                        >= CAPTURE_TIMEOUT_S
                    )

                    if (
                        (have_geo and have_imu)
                        or timed_out
                    ):

                        row = {
                            "tap_pi_s": round(
                                event_time, 6
                            )
                        }

                        valid = True

                        # Extract geophone features.
                        for i, sensor in enumerate(
                            GEOS, 1
                        ):

                            feat = geophone_features(
                                geodata[sensor],
                                event_time
                            )

                            if feat is None:
                                valid = False
                                break

                            row.update({
                                f"g{i}_{k}": v
                                for k, v in feat.items()
                            })

                            row[
                                f"g{i}_sync_mode"
                            ] = mode[sensor]

                        # Extract IMU features.
                        imu = (
                            imu_features(
                                imudata,
                                event_time
                            )
                            if valid
                            else None
                        )

                        if imu is None:
                            valid = False

                        if valid:

                            row.update(imu)

                            row["imu_sync_mode"] = (
                                mode[IMU]
                            )

                            # Three geophone ratios.
                            a, b, c = (
                                max(
                                    row[f"g{i}_rms100"],
                                    0.5
                                )

                                for i in (1, 2, 3)
                            )

                            row.update({
                                "g1_g2": a / b,
                                "g1_g3": a / c,
                                "g2_g3": b / c
                            })

                            event_id += 1

                            row["event_id"] = event_id

                            # ---------- Calibration ----------

                            if index < len(TRIALS):

                                strength, set_n, label = (
                                    TRIALS[index]
                                )

                                pos = CAL_XY[label]

                                row.update({
                                    "phase": "calibration",
                                    "strength": strength,

                                    "strength_round": (
                                        STRENGTHS.index(
                                            strength
                                        ) + 1
                                    ),

                                    "set_number": set_n,

                                    "location_label": label,

                                    "true_x_cm": float(
                                        pos[0]
                                    ),

                                    "true_y_cm": float(
                                        pos[1]
                                    )
                                })

                                calibration.append(
                                    row.copy()
                                )

                                index += 1

                                result_text = (
                                    f"DONE: {strength} "
                                    f"{label.upper()} "
                                    f"({index}/{len(TRIALS)}), "
                                    f"RMS "
                                    f"{a:.1f}/{b:.1f}/{c:.1f}"
                                )

                                # Save partial calibration too.
                                (run / "calibration.json").write_text(
                                    json.dumps({
                                        "completed": (
                                            index == len(TRIALS)
                                        ),

                                        "geometry_cm": {
                                            k: v.tolist()
                                            for k, v
                                            in SENSOR_XY.items()
                                        },

                                        "samples": calibration
                                    }, indent=2)
                                )

                            # ---------- Live mode ----------

                            else:

                                row["phase"] = "live"

                                result_text = (
                                    "LIVE impact detected"
                                )

                            # Predict location.
                            estimate = predict(
                                row,
                                calibration
                            )

                            if estimate is not None:

                                (
                                    xy,
                                    strength_guess,
                                    label_guess,
                                    dist
                                ) = estimate

                                estimate_dot.set_data(
                                    [xy[0]],
                                    [xy[1]]
                                )

                                row.update({
                                    "pred_x_cm": float(
                                        xy[0]
                                    ),

                                    "pred_y_cm": float(
                                        xy[1]
                                    ),

                                    "nearest_strength": (
                                        strength_guess
                                    ),

                                    "nearest_location": (
                                        label_guess
                                    ),

                                    "match_distance": dist
                                })

                                if row["phase"] == "live":

                                    result_text = (
                                        f"LIVE: "
                                        f"x={xy[0]:.1f}cm "
                                        f"y={xy[1]:.1f}cm, "
                                        f"closest "
                                        f"{label_guess} "
                                        f"({strength_guess})"
                                    )

                            # Save event to CSV.
                            writer.writerow({
                                k: row.get(k, "")
                                for k in EVENT_FIELDS
                            })

                            event_file.flush()

                            print(
                                result_text,
                                flush=True
                            )

                            if any(
                                row[f"g{i}_clipped"]
                                for i in (1, 2, 3)
                            ):
                                print(
                                    "WARNING: possible ADC saturation",
                                    flush=True
                                )

                        else:

                            result_text = (
                                "Tap discarded "
                                "(missing sensor/IMU data) "
                                "- repeat same target"
                            )

                            print(
                                result_text,
                                flush=True
                            )

                        # Wait before next tap.
                        state = (
                            "COUNTDOWN"
                            if online
                            else "WAIT_SENSORS"
                        )

                        ready_time = (
                            now + COUNTDOWN_SECONDS
                        )

                        event_time = None

                # ================= UPDATE PLOTS =================

                # Geophone vibration energy.
                ymax = 25.0

                for s in GEOS:

                    while (
                        env[s]
                        and env[s][0][0]
                        < now - PLOT_SECONDS - 3
                    ):
                        env[s].popleft()

                    arr = (
                        np.array(env[s])
                        if env[s]
                        else np.empty((0, 2))
                    )

                    if len(arr):

                        visible = arr[
                            (arr[:, 0] >= now - PLOT_SECONDS)
                            & (arr[:, 0] <= now)
                        ]

                    else:
                        visible = arr

                    energy_lines[s].set_data(
                        visible[:, 0] - now,
                        visible[:, 1]
                    )

                    if len(visible):
                        ymax = max(
                            ymax,
                            float(np.max(visible[:, 1]))
                        )

                axrms.set_ylim(
                    0,
                    ymax * 1.15
                )

                # IMU plots.
                imu_parts = [
                    np.column_stack((
                        chunk["t"],
                        chunk["v"]
                    ))

                    for chunk in imudata

                    if (
                        len(chunk["t"])
                        and chunk["t"][-1]
                        >= now - PLOT_SECONDS
                    )
                ]

                if imu_parts:

                    samples = np.concatenate(
                        imu_parts
                    )

                    samples = samples[
                        (samples[:, 0] >= now - PLOT_SECONDS)
                        & (samples[:, 0] <= now)
                    ]

                    if len(samples):

                        tt = samples[:, 0] - now

                        aa = np.linalg.norm(
                            samples[:, 1:4],
                            axis=1
                        )

                        gg = np.linalg.norm(
                            samples[:, 4:7],
                            axis=1
                        )

                        imu_accel_line.set_data(
                            tt,
                            aa
                        )

                        imu_gyro_line.set_data(
                            tt,
                            gg
                        )

                        axacc.set_ylim(
                            0,
                            max(
                                15.0,
                                float(np.max(aa)) * 1.15
                            )
                        )

                        axgyro.set_ylim(
                            0,
                            max(
                                0.5,
                                float(np.max(gg)) * 1.15
                            )
                        )

                else:

                    imu_accel_line.set_data(
                        [], []
                    )

                    imu_gyro_line.set_data(
                        [], []
                    )

                # ================ SCREEN INSTRUCTIONS ================

                if index < len(TRIALS):

                    strength, set_n, label = (
                        TRIALS[index]
                    )

                    round_n = (
                        STRENGTHS.index(strength) + 1
                    )

                    target_xy = CAL_XY[label]

                    target_dot.set_data(
                        [target_xy[0]],
                        [target_xy[1]]
                    )

                    title = (
                        f"ROUND {round_n}/3: "
                        f"{strength.upper()} | "
                        f"SET {set_n}/{N_SETS} | "
                        f"TAP {label.upper()}"
                    )

                else:

                    target_dot.set_data(
                        [], []
                    )

                    title = (
                        "CALIBRATION COMPLETE - "
                        "LIVE LOCATION ESTIMATION"
                    )

                if state == "WAIT_SENSORS":

                    missing = [
                        s for s in ALL
                        if now - last_rx[s] >= 3.5
                    ]

                    headline.set_text(
                        "WAITING FOR "
                        + ", ".join(missing)
                    )

                    subline.set_text(
                        "No taps until all sensors are online"
                    )

                elif state == "COUNTDOWN":

                    headline.set_text(
                        "DONE - STOP BAG SWINGING"
                    )

                    subline.set_text(
                        f"NEXT: {title} | "
                        f"READY in "
                        f"{max(0, ready_time - now):.1f}s"
                    )

                elif state == "COLLECT":

                    headline.set_text(
                        "TAP DETECTED - RECORDING RESPONSE"
                    )

                    subline.set_text(
                        "Do not tap again until DONE"
                    )

                else:

                    headline.set_text(title)

                    hint = (
                        strength_hints[
                            TRIALS[index][0]
                        ]

                        if index < len(TRIALS)

                        else (
                            "Tap anywhere to test location"
                        )
                    )

                    subline.set_text(
                        hint + " | ONE tap only"
                    )

                # Bottom status text.
                sensor_status = " | ".join(
                    f"G{i+1}: "
                    f"{mode[s] if now - last_rx[s] < 3.5 else 'OFFLINE'}"

                    for i, s in enumerate(GEOS)
                )

                footer.set_text(
                    result_text
                    + "\n"
                    + sensor_status
                    + f" | IMU: {mode[IMU]}"
                    + f" | Invalid packets: {dropped}"
                )

                plt.pause(0.15)

    except KeyboardInterrupt:

        print(
            "Stopped by user",
            flush=True
        )

    finally:

        client.loop_stop()
        client.disconnect()

        # Preserve synchronization measurements.
        if SYNC_CSV.is_file():

            try:
                shutil.copy2(
                    SYNC_CSV,
                    run / "timesync_snapshot.csv"
                )

            except OSError:
                pass

        plt.close("all")

        print(
            f"Data saved in {run}",
            flush=True
        )


if __name__ == "__main__":
    main()
