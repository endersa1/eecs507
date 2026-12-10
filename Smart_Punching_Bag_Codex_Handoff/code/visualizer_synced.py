"""Live 2-geophone visualization with experimental UDP clock correction.

Run (gateway already running):
    python visualizer_synced.py --no-gateway

Reads: ~/geomcu-timesync.csv (created by timesync_server.py)
MQTT packets must have a microsecond-resolution `sendTime` marking the last
ADC sample in each packet. Assumes uniform 500-Hz sampling within a packet.

Note: UDP clock offsets are estimates, not proof of accurate localization.
"""

import argparse
import csv
import json
import queue
import subprocess
import sys
import time
from collections import defaultdict, deque
from pathlib import Path

import matplotlib.pyplot as plt
import numpy as np
import paho.mqtt.client as mqtt

BROKER = "127.0.0.1"
PORT = 1883
TOPIC = "geoscope/node1/+"
SENSORS = ("geophone-1", "geophone-2")
FS = 500.0
VIEW_SECONDS = 3.0
KEEP_SECONDS = 8.0
REFRESH_SECONDS = 0.2
STALE_SECONDS = 3.5
SYNC_RELOAD_SECONDS = 2.0
SYNC_MAX_AGE_SECONDS = 35.0
MAX_SYNC_RTT_US = 10000
MAX_LAG_MS = 50.0
EVENT_BEFORE = 0.18
EVENT_AFTER = 0.22
RMS_WINDOW_SAMPLES = 25  # 50 ms at 500 Hz


class ClockModel:
    """Map a GeoMCU local timer (microseconds) to Pi monotonic microseconds."""

    def __init__(self, slope, local_anchor, pi_anchor, age_s, count, rtt_ms):
        self.slope = slope
        self.local_anchor = local_anchor
        self.pi_anchor = pi_anchor
        self.age_s = age_s
        self.count = count
        self.rtt_ms = rtt_ms

    def to_pi_seconds(self, local_times_us):
        return (self.pi_anchor + self.slope * (
            local_times_us - self.local_anchor
        )) / 1e6


def load_clock_models(path, now_pi_us):
    """Fit local -> Pi time using recent, low-RTT UDP exchanges.

    Each exchange provides a common-time observation at the midpoint of its
    four timestamps. Fits are robust-ish but still subject to Wi-Fi asymmetry.
    """
    if not path.is_file():
        return {}

    by_sensor = defaultdict(list)
    try:
        with path.open(newline="") as f:
            for row in csv.DictReader(f):
                try:
                    sensor = row["sensor"]
                    if sensor not in SENSORS:
                        continue
                    t1, t2, t3, t4 = (
                        int(row[k]) for k in ("t1", "t2", "t3", "t4")
                    )
                    rtt = float(row["rtt_us"])
                    if not 0 < rtt <= MAX_SYNC_RTT_US:
                        continue
                    if not 0 <= now_pi_us - t2 <= 120_000_000:
                        continue
                except (KeyError, ValueError, TypeError):
                    continue  # May be a partially written CSV row.

                entries = by_sensor[sensor]
                # MCU reset: its local timer jumps backward. Do not mix epochs.
                if entries and t1 < entries[-1][0] - 1_000_000:
                    entries.clear()
                entries.append((t1, t2, t3, t4, rtt))
    except OSError:
        return {}

    result = {}
    for sensor, entries in by_sensor.items():
        if not entries:
            continue
        newest_t2 = entries[-1][1]
        age_s = (now_pi_us - newest_t2) / 1e6
        if age_s > SYNC_MAX_AGE_SECONDS:
            continue

        # Most recent 90 seconds, keeping the current MCU boot epoch only.
        entries = [e for e in entries if newest_t2 - e[1] <= 90_000_000]
        entries = entries[-60:]
        entries.sort(key=lambda e: e[4])
        # Use the lower-RTT exchanges; omit network-delay outliers.
        count = min(len(entries), max(4, int(len(entries) * 0.65)))
        entries = entries[:count]

        local = np.array([(e[0] + e[3]) / 2 for e in entries], dtype=float)
        pi = np.array([(e[1] + e[2]) / 2 for e in entries], dtype=float)
        rtt = np.array([e[4] for e in entries], dtype=float)

        x0 = float(np.median(local))
        y0 = float(np.median(pi))
        slope = 1.0
        if len(entries) >= 5 and np.ptp(local) > 15_000_000:
            weights = 1 / np.maximum(rtt, 1000)
            slope_fit = np.polyfit(local - x0, pi - y0, 1, w=weights)[0]
            residual = (pi - y0) - slope_fit * (local - x0)
            mid = np.median(residual)
            mad = np.median(np.abs(residual - mid))
            good = np.abs(residual - mid) <= max(1500, 3 * 1.4826 * mad)
            if np.count_nonzero(good) >= 4:
                slope_fit = np.polyfit(
                    (local - x0)[good], (pi - y0)[good], 1,
                    w=weights[good]
                )[0]
            # Reject unrealistic drift estimated from noisy sync samples.
            if np.isfinite(slope_fit) and abs(slope_fit - 1.0) < 500e-6:
                slope = float(slope_fit)

        # Median intercept after slope estimation.
        y0 = float(np.median(pi - slope * (local - x0)))
        result[sensor] = ClockModel(
            slope=slope, local_anchor=x0, pi_anchor=y0,
            age_s=age_s, count=len(entries), rtt_ms=float(np.median(rtt) / 1000)
        )
    return result


def waveform(packets, model, now):
    """Concatenate packets onto a shared Pi-monotonic time axis."""
    times, values = [], []
    for _, local_end_us, samples in packets:
        n = len(samples)
        local_us = local_end_us - np.arange(n - 1, -1, -1) * (1e6 / FS)
        t = model.to_pi_seconds(local_us)
        times.append(t)
        values.append(samples)
    if not times:
        return np.array([]), np.array([])
    t = np.concatenate(times)
    y = np.concatenate(values)
    keep = (t >= now - KEEP_SECONDS) & (t <= now + 0.25)
    t, y = t[keep], y[keep]
    if len(t) and np.any(np.diff(t) < 0):
        order = np.argsort(t)
        t, y = t[order], y[order]
    return t, y


def local_rms(y):
    centered = y - np.median(y)
    if len(centered) < RMS_WINDOW_SAMPLES:
        return np.abs(centered)
    return np.sqrt(np.convolve(
        centered ** 2,
        np.ones(RMS_WINDOW_SAMPLES) / RMS_WINDOW_SAMPLES,
        mode="same"
    ))


def sample_on_grid(t, y, grid):
    """Interpolate, but invalidate gaps where data wasn't sampled."""
    if len(t) < 2:
        return np.zeros(len(grid)), np.zeros(len(grid), dtype=bool)
    z = np.interp(grid, t, y, left=np.nan, right=np.nan)
    indices = np.searchsorted(t, grid)
    left = np.clip(indices - 1, 0, len(t) - 1)
    right = np.clip(indices, 0, len(t) - 1)
    distance = np.minimum(np.abs(grid - t[left]), np.abs(grid - t[right]))
    valid = np.isfinite(z) & (distance < 0.0045)
    return np.nan_to_num(z), valid


def correlation_near_event(g1, g2, event_time):
    """Return lag scores where positive lag means geophone 2 arrived later."""
    grid = np.arange(
        event_time - EVENT_BEFORE,
        event_time + EVENT_AFTER,
        1.0 / FS
    )
    y1, valid1 = sample_on_grid(*g1, grid)
    y2, valid2 = sample_on_grid(*g2, grid)
    if np.count_nonzero(valid1 & valid2) < 60:
        return None
    # Remove DC offsets using only valid samples.
    y1 = y1 - np.median(y1[valid1])
    y2 = y2 - np.median(y2[valid2])
    lags = np.arange(-int(MAX_LAG_MS * FS / 1000),
                     int(MAX_LAG_MS * FS / 1000) + 1)
    scores = np.zeros(len(lags))
    for i, lag in enumerate(lags):
        if lag > 0:
            a, b = y1[:-lag], y2[lag:]
            va, vb = valid1[:-lag], valid2[lag:]
        elif lag < 0:
            a, b = y1[-lag:], y2[:lag]
            va, vb = valid1[-lag:], valid2[:lag]
        else:
            a, b = y1, y2
            va, vb = valid1, valid2
        good = va & vb
        if np.count_nonzero(good) < 60:
            scores[i] = np.nan
            continue
        a, b = a[good], b[good]
        denom = np.linalg.norm(a) * np.linalg.norm(b)
        scores[i] = np.dot(a, b) / denom if denom > 1e-8 else np.nan
    if not np.any(np.isfinite(scores)):
        return None
    best = int(np.nanargmax(np.abs(scores)))
    return lags * (1000 / FS), scores, float(lags[best] * 1000 / FS), float(scores[best])


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--no-gateway", action="store_true")
    parser.add_argument("--timesync", type=Path,
                        default=Path.home() / "geomcu-timesync.csv")
    args = parser.parse_args()

    gateway = None
    if not args.no_gateway:
        script = Path(__file__).resolve().with_name("run_gateway.py")
        if not script.exists():
            parser.error(f"Missing {script}; use --no-gateway if it is already running")
        gateway = subprocess.Popen([sys.executable, str(script)], cwd=script.parent)

    inbox = queue.Queue(maxsize=100)
    packets = {sensor: deque(maxlen=25) for sensor in SENSORS}
    last_received = {sensor: -1e12 for sensor in SENSORS}
    last_local = {sensor: None for sensor in SENSORS}

    def on_connect(client, userdata, flags, reason_code, *extra):
        if reason_code == 0:
            client.subscribe(TOPIC)
            print(f"Connected to MQTT: {TOPIC}")
        else:
            print("MQTT error", reason_code)

    def on_message(client, userdata, msg):
        rx = time.monotonic()
        try:
            packet = json.loads(msg.payload)
            sensor = packet.get("uuid", "").replace("GEOSCOPE-", "")
            if sensor not in SENSORS:
                sensor = msg.topic.split("/")[-1]
            if sensor not in SENSORS:
                return
            samples = np.asarray(packet["data"], dtype=float)
            local_us = int(packet["sendTime"])
            if samples.ndim != 1 or len(samples) < 2:
                return
            inbox.put_nowait((sensor, rx, local_us, samples))
        except (ValueError, TypeError, KeyError, queue.Full):
            pass

    client = mqtt.Client(client_id="geomcu-synced-visualizer")
    client.on_connect = on_connect
    client.on_message = on_message

    fig, axes = plt.subplots(3, 1, figsize=(13, 9))
    fig.suptitle("GeoMCU — clock-corrected impact comparison", fontsize=14)
    wave_ax, rms_ax, corr_ax = axes
    line_wave = {s: wave_ax.plot([], [], lw=1, label=s)[0] for s in SENSORS}
    line_rms = {s: rms_ax.plot([], [], lw=1.4, label=s)[0] for s in SENSORS}
    corr_line, = corr_ax.plot([], [], color="tab:purple", lw=1.4)
    corr_marker = corr_ax.axvline(0, ls="--", color="tab:red", alpha=0.8)
    wave_ax.set_ylabel("ADC − baseline (counts)")
    rms_ax.set_ylabel("50 ms RMS (counts)")
    corr_ax.set_ylabel("Correlation")
    corr_ax.set_xlabel("Geophone 2 arrival delay (ms); + means G1 first")
    wave_ax.set_title("Waveforms aligned on estimated Pi sampling time")
    rms_ax.set_title("Short-window vibration energy — compare tap strength")
    corr_ax.set_title("Estimated arrival delay from strongest recent event")
    wave_ax.legend(loc="upper left")
    rms_ax.legend(loc="upper left")
    for ax in axes:
        ax.grid(alpha=0.3)
    wave_ax.set_xlim(-VIEW_SECONDS, 0)
    rms_ax.set_xlim(-VIEW_SECONDS, 0)
    corr_ax.set_xlim(-MAX_LAG_MS, MAX_LAG_MS)
    corr_ax.set_ylim(-1.05, 1.05)
    status = fig.text(0.5, 0.02, "Waiting for MQTT and time-sync data...",
                      ha="center", va="bottom", fontsize=10)
    fig.tight_layout(rect=[0, 0.065, 1, 0.96])
    plt.show(block=False)

    models = {}
    last_reload = -1e12
    try:
        client.connect(BROKER, PORT, keepalive=60)
        client.loop_start()
        while plt.fignum_exists(fig.number):
            now = time.monotonic()
            if now - last_reload >= SYNC_RELOAD_SECONDS:
                models = load_clock_models(args.timesync, int(now * 1e6))
                last_reload = now
            while True:
                try:
                    sensor, rx, local_us, values = inbox.get_nowait()
                except queue.Empty:
                    break
                prev = last_local[sensor]
                if prev is not None and local_us < prev - 1_000_000:
                    packets[sensor].clear()
                    print(f"{sensor}: detected MCU timer reset")
                last_local[sensor] = local_us
                packets[sensor].append((rx, local_us, values))
                last_received[sensor] = rx
            current = {}
            notes = []
            for sensor in SENSORS:
                while packets[sensor] and packets[sensor][0][0] < now - KEEP_SECONDS:
                    packets[sensor].popleft()
                model = models.get(sensor)
                if model is None:
                    notes.append(f"{sensor}: waiting for recent sync")
                    line_wave[sensor].set_data([], [])
                    line_rms[sensor].set_data([], [])
                    continue
                if now - last_received[sensor] > STALE_SECONDS:
                    notes.append(f"{sensor}: no recent packets")
                    line_wave[sensor].set_data([], [])
                    line_rms[sensor].set_data([], [])
                    continue
                t, raw = waveform(packets[sensor], model, now)
                view = (t >= now - VIEW_SECONDS) & (t <= now)
                t, raw = t[view], raw[view]
                if len(t) < 2:
                    notes.append(f"{sensor}: waiting for samples")
                    line_wave[sensor].set_data([], [])
                    line_rms[sensor].set_data([], [])
                    continue
                centered = raw - np.median(raw)
                line_wave[sensor].set_data(t - now, centered)
                line_rms[sensor].set_data(t - now, local_rms(raw))
                current[sensor] = (t, raw, centered)
                notes.append(f"{sensor}: sync {model.age_s:.0f}s old; "
                             f"{model.count} pts, median RTT {model.rtt_ms:.1f}ms")

            for ax, lines in ((wave_ax, line_wave), (rms_ax, line_rms)):
                all_y = np.concatenate([
                    line.get_ydata() for line in lines.values()
                    if len(line.get_ydata())
                ]) if any(len(line.get_ydata()) for line in lines.values()) else np.array([])
                if len(all_y):
                    low, high = float(np.min(all_y)), float(np.max(all_y))
                    margin = max(3, 0.12 * (high - low))
                    ax.set_ylim(low - margin, high + margin)

            if len(current) == 2:
                # Find the strongest recent impact, not an average across 10 seconds.
                event_candidates = []
                for s in SENSORS:
                    t, raw, centered = current[s]
                    indices = np.where(t >= now - 2.5)[0]
                    if len(indices):
                        j = indices[np.argmax(np.abs(centered[indices]))]
                        event_candidates.append((abs(centered[j]), t[j]))
                if event_candidates:
                    amplitude, event_t = max(event_candidates)
                    g1, g2 = current[SENSORS[0]], current[SENSORS[1]]
                    peaks = []
                    for t, raw, centered in (g1, g2):
                        idx = (t >= event_t - 0.12) & (t <= event_t + 0.15)
                        peaks.append(float(np.max(np.abs(centered[idx]))) if np.any(idx) else 0.0)
                    ratio = (peaks[0] / peaks[1]) if peaks[1] > 0 else float("nan")
                    notes.append(f"Strongest recent event: G1 peak {peaks[0]:.0f}, "
                                 f"G2 peak {peaks[1]:.0f} ADC; G1/G2 {ratio:.2f}x")
                    if amplitude >= 15:
                        result = correlation_near_event(
                            (g1[0], g1[1]), (g2[0], g2[1]), event_t
                        )
                    else:
                        result = None
                    if result is not None:
                        lag_ms, scores, best_delay_ms, score = result
                        corr_line.set_data(lag_ms, scores)
                        corr_marker.set_xdata([best_delay_ms, best_delay_ms])
                        notes.append(f"Estimated delay G2−G1: {best_delay_ms:+.1f}ms "
                                     f"(corr |r|={abs(score):.2f}; experimental)")
                    else:
                        corr_line.set_data([], [])
                        notes.append("No reliable shared event window for lag estimate")
            else:
                corr_line.set_data([], [])
            status.set_text("\n".join(notes))
            plt.pause(REFRESH_SECONDS)
    except KeyboardInterrupt:
        pass
    finally:
        client.loop_stop()
        client.disconnect()
        if gateway and gateway.poll() is None:
            gateway.terminate()
            try:
                gateway.wait(timeout=5)
            except subprocess.TimeoutExpired:
                gateway.kill()
        plt.close("all")


if __name__ == "__main__":
    main()
