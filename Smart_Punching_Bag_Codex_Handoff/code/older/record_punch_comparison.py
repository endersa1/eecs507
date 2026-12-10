#!/usr/bin/env python3
"""Record Geophone-3: one punch on held-still bag, then one unheld punch.

The script prints exactly "still punch" and "swinging punch" when ready.
For each condition it detects the impact automatically, saves 1 s before plus
3 s after the detected impact, and exports presentation-ready PNG/SVG plots.

Run on the Raspberry Pi (no GUI needed):
  source ~/geoscope-gateway/.venv/bin/activate
  python record_punch_comparison.py

Requires: pip install numpy matplotlib paho-mqtt
MQTT topic: geoscope/node1/geophone-3
Payload: {"data":[...], "sendTime":..., ...}, nominal 500 samples/s.

Plot shows raw ADC signal minus ONE constant pre-impact baseline per trial.
It does NOT high-pass the plotted data: slower swing-induced motion remains.
A separate high-pass signal is used ONLY to find the impact onset.
"""

import csv
import json
import queue
import time
from collections import deque
from datetime import datetime
from pathlib import Path

import matplotlib
matplotlib.use("Agg")  # Produces images over SSH / Raspberry Pi Connect, no display needed.
import matplotlib.pyplot as plt
import numpy as np
import paho.mqtt.client as mqtt

# ====================== SETTINGS TO CHANGE =======================
MQTT_HOST = "127.0.0.1"
MQTT_PORT = 1883
MQTT_TOPIC = "geoscope/node1/geophone-3"
SAMPLE_RATE_HZ = 500  # Actual GeoMCU ADC sample rate

SECONDS_BEFORE = 1.0
SECONDS_AFTER = 3.0

# Impact detection uses a ~0.1-second high-pass plus 40-ms RMS.
# Too sensitive/false triggers? Raise MIN_TRIGGER_RMS from 12 to 20 or 30.
# Light taps missed? Lower it to 6 or 8.
MIN_TRIGGER_RMS = 12.0  # ADC counts, not physical force
NOISE_MULTIPLIER = 4.0
HIGH_PASS_TAU_S = 0.10
DETECTION_RMS_WINDOW_S = 0.040

WARMUP_SECONDS = 2.5     # Quiet data before 'still punch' prompt
REST_BETWEEN_TRIALS_S = 3.0  # Preparation time before second prompt
MAX_WAIT_FOR_PUNCH_S = 90.0
MAX_WAIT_TO_FINISH_S = 12.0

OUTPUT_ROOT = Path.home() / "bag_training"
# ================================================================

PRE = round(SECONDS_BEFORE * SAMPLE_RATE_HZ)
POST = round(SECONDS_AFTER * SAMPLE_RATE_HZ)
RMS_N = max(2, round(DETECTION_RMS_WINDOW_S * SAMPLE_RATE_HZ))
ALPHA = 1.0 - np.exp(-1.0 / (SAMPLE_RATE_HZ * HIGH_PASS_TAU_S))
TRIALS = [
    ("still_punch", "still punch", "Punch with bag HELD STEADY"),
    ("swinging_punch", "swinging punch", "Punch with bag NOT HELD"),
]


class Stream:
    """Keep the original unmodified ADC samples and detection-only envelope."""

    def __init__(self):
        self.raw = []
        self.energy = []
        self.ema = None
        self.hp_squared = deque(maxlen=RMS_N)
        self.hp_sum = 0.0
        self.last_sendtime = None
        self.packet_gaps = []
        self.packet_count = 0
        self.malformed = 0

    def append_packet(self, payload):
        samples = payload.get("data")
        if not isinstance(samples, list) or len(samples) == 0:
            self.malformed += 1
            return
        try:
            values = np.asarray(samples, dtype=float)
        except (ValueError, TypeError):
            self.malformed += 1
            return
        if values.ndim != 1 or not np.all(np.isfinite(values)):
            self.malformed += 1
            return

        # This is an approximate packet-loss diagnostic, not the plot timebase.
        stamp = payload.get("sendTime")
        try:
            stamp = int(stamp) if stamp is not None else None
        except (ValueError, TypeError):
            stamp = None
        if stamp is not None and self.last_sendtime is not None:
            delta = stamp - self.last_sendtime
            if delta < 0 and self.last_sendtime <= 0xFFFFFFFF and stamp <= 0xFFFFFFFF:
                delta = (stamp - self.last_sendtime) % (2**32)
            expected = (len(values) / SAMPLE_RATE_HZ) * 1e6
            if expected + 500_000 < delta < 60_000_000:
                self.packet_gaps.append(len(self.raw))
        if stamp is not None:
            self.last_sendtime = stamp
        self.packet_count += 1

        for value in values:
            x = float(value)
            if self.ema is None:
                self.ema = x
            self.ema += ALPHA * (x - self.ema)
            hp = x - self.ema
            square = hp * hp
            if len(self.hp_squared) == RMS_N:
                self.hp_sum -= self.hp_squared.popleft()
            self.hp_squared.append(square)
            self.hp_sum += square
            e = np.sqrt(max(0.0, self.hp_sum) / len(self.hp_squared))
            self.raw.append(x)
            self.energy.append(float(e))

    def threshold(self):
        recent = np.asarray(self.energy[-max(PRE, SAMPLE_RATE_HZ):], dtype=float)
        noise = float(np.median(recent)) if len(recent) else 0.0
        return max(MIN_TRIGGER_RMS, NOISE_MULTIPLIER * noise), noise


def write_trial(output, stream, trial, trigger, threshold, noise):
    start = trigger - PRE
    stop = trigger + POST
    if start < 0 or stop > len(stream.raw):
        raise ValueError("Impact window not completely buffered")

    raw = np.asarray(stream.raw[start:stop], dtype=float)
    envelope = np.asarray(stream.energy[start:stop], dtype=float)
    t = (np.arange(len(raw), dtype=float) - PRE) / SAMPLE_RATE_HZ
    baseline = float(np.median(raw[:PRE]))
    centered = raw - baseline

    csv_path = output / f"{trial}_geophone3.csv"
    with csv_path.open("w", newline="") as f:
        writer = csv.writer(f)
        writer.writerow(["t_relative_to_detected_impact_s", "raw_adc_counts",
                         "adc_minus_preimpact_median", "trigger_rms_adc_counts"])
        for values in zip(t, raw, centered, envelope):
            writer.writerow([f"{values[0]:.6f}", f"{values[1]:.6f}",
                             f"{values[2]:.6f}", f"{values[3]:.6f}"])

    relevant_gaps = [g for g in stream.packet_gaps if start <= g < stop]
    meta = {
        "condition": trial,
        "geophone": "geophone-3",
        "sampling_rate_nominal_hz": SAMPLE_RATE_HZ,
        "samples": len(raw),
        "start_relative_s": -SECONDS_BEFORE,
        "end_exclusive_relative_s": SECONDS_AFTER,
        "trigger_sample_stream_index": trigger,
        "trigger_threshold_rms_adc_counts": threshold,
        "baseline_median_detection_energy_adc_counts": noise,
        "baseline_raw_adc": baseline,
        "peak_abs_centered_adc_counts": float(np.max(np.abs(centered))),
        "post_impact_peak_abs_adc_counts": float(np.max(np.abs(centered[PRE:]))),
        "packet_gap_candidates_in_window": len(relevant_gaps),
        "packet_gap_warning": bool(relevant_gaps),
        "timing_note": "Time relative to high-pass/RMS detected impact, from contiguous 500-Hz sample index. "
                       "No firmware sync needed because only one GeoMCU is compared; packet gaps may affect timebase.",
        "signal_note": "Plot uses raw ADC minus fixed preimpact median, NOT filtered signal. "
                       "All values are ADC counts, not force or calibrated velocity.",
    }
    (output / f"{trial}_metadata.json").write_text(json.dumps(meta, indent=2))
    return {"t": t, "y": centered, "raw": raw, "meta": meta}


def style_ax(ax):
    ax.axvline(0, color="#40464f", lw=1.15, ls="--", alpha=0.8, label="Detected impact")
    ax.axvspan(-SECONDS_BEFORE, 0, color="#b9c9cf", alpha=0.12, linewidth=0)
    ax.grid(alpha=0.16, linewidth=0.8)
    ax.set_xlim(-SECONDS_BEFORE, SECONDS_AFTER)
    ax.spines[["top", "right"]].set_visible(False)
    ax.tick_params(labelsize=10)


def make_plots(output, rec):
    still = rec["still_punch"]
    swing = rec["swinging_punch"]
    colors = {"still_punch": "#1c658f", "swinging_punch": "#d26938"}
    ymax = max(float(np.max(np.abs(r["y"]))) for r in rec.values())
    ymax = max(10.0, 1.12 * ymax)

    # 1) 4-second overlay, ideal for one-slide comparison.
    fig, ax = plt.subplots(figsize=(11, 4.9))
    style_ax(ax)
    ax.plot(still["t"], still["y"], lw=1.15, color=colors["still_punch"],
            label="Punch, bag held steady", alpha=0.95)
    ax.plot(swing["t"], swing["y"], lw=1.15, color=colors["swinging_punch"],
            label="Punch, bag free to swing", alpha=0.86)
    ax.set_ylim(-ymax, ymax)
    ax.set_xlabel("Time relative to detected punch (s)", fontsize=11)
    ax.set_ylabel("Geophone-3 signal (ADC counts, centered)", fontsize=11)
    ax.set_title("Punch vibration vs. punch + bag swing", loc="left", fontweight="bold", fontsize=16, pad=16)
    ax.legend(loc="upper right", frameon=False, fontsize=10)
    fig.tight_layout(pad=1.3)
    for ext in ("png", "svg"):
        fig.savefig(output / f"slide1_geophone3_overlay.{ext}",
                    dpi=240, bbox_inches="tight", facecolor="white")
    plt.close(fig)

    # 2) Separate aligned traces; same y-axis makes amplitudes directly comparable.
    fig, axes = plt.subplots(2, 1, figsize=(11, 6.2), sharex=True, sharey=True)
    for ax, key, title in [
        (axes[0], "still_punch", "A  |  Punch with bag held steady"),
        (axes[1], "swinging_punch", "B  |  Punch with bag free to swing"),
    ]:
        data = rec[key]
        style_ax(ax)
        ax.plot(data["t"], data["y"], color=colors[key], lw=1.15)
        ax.set_ylim(-ymax, ymax)
        ax.text(0.01, 0.94, title, transform=ax.transAxes, ha="left", va="top",
                fontsize=12, fontweight="bold")
        ax.set_ylabel("ADC counts", fontsize=10)
    axes[1].set_xlabel("Time relative to detected punch (s)", fontsize=11)
    fig.suptitle("Geophone-3 response: held vs. freely swinging bag",
                 fontsize=16, fontweight="bold", x=0.12, ha="left")
    fig.tight_layout(rect=(0, 0, 1, 0.95), h_pad=1.15)
    for ext in ("png", "svg"):
        fig.savefig(output / f"slide1_geophone3_stacked.{ext}",
                    dpi=240, bbox_inches="tight", facecolor="white")
    plt.close(fig)


def main():
    if SAMPLE_RATE_HZ <= 0 or PRE <= 0 or POST <= 0:
        raise ValueError("Check sampling rate and capture durations")
    output = OUTPUT_ROOT / ("slide1_punch_comparison_" + datetime.now().strftime("%Y%m%d_%H%M%S"))
    output.mkdir(parents=True, exist_ok=True)
    print(f"Saving files under: {output}", flush=True)
    print(f"Subscribing to MQTT topic: {MQTT_TOPIC}", flush=True)
    print("Leave bag quiet during initial baseline collection.", flush=True)

    messages = queue.Queue(maxsize=1000)
    mq = mqtt.Client(client_id="geophone3-punch-compare-" + str(int(time.time()) % 100000))

    def on_connect(client, userdata, flags, reason_code, *args):
        if reason_code == 0:
            client.subscribe(MQTT_TOPIC)
            print("MQTT connected; acquiring baseline...", flush=True)
        else:
            print(f"MQTT connection failed: {reason_code}", flush=True)

    def on_message(client, userdata, msg):
        try:
            data = json.loads(msg.payload)
            if isinstance(data, dict):
                messages.put_nowait(data)
        except (json.JSONDecodeError, ValueError, queue.Full):
            pass

    mq.on_connect = on_connect
    mq.on_message = on_message
    stream = Stream()
    records = {}
    stage = 0
    state = "WARMUP"
    arm_index = 0
    threshold = MIN_TRIGGER_RMS
    noise = 0.0
    trigger = None
    trigger_wall = None
    arm_wall = None
    resting_until = None

    def arm_current():
        nonlocal state, threshold, noise, arm_index, arm_wall
        threshold, noise = stream.threshold()
        arm_index = len(stream.raw)
        arm_wall = time.monotonic()
        state = "ARMED"
        print("\n" + "=" * 48, flush=True)
        print(TRIALS[stage][1], flush=True)  # EXACT prompt user asked for.
        print(TRIALS[stage][2], flush=True)
        print(f"Auto-detecting on G3; threshold {threshold:.1f} ADC RMS.", flush=True)
        print("=" * 48 + "\n", flush=True)

    try:
        mq.connect(MQTT_HOST, MQTT_PORT, keepalive=60)
        mq.loop_start()
        last_packet_wall = time.monotonic()

        while stage < len(TRIALS):
            samples_before_packet = len(stream.raw)
            try:
                packet = messages.get(timeout=0.2)
                stream.append_packet(packet)
                last_packet_wall = time.monotonic()
            except queue.Empty:
                pass

            if time.monotonic() - last_packet_wall > 10:
                print("No geophone-3 MQTT data received in 10 s; check connection/topic.", flush=True)
                last_packet_wall = time.monotonic()

            if state == "WARMUP":
                if len(stream.raw) >= round(WARMUP_SECONDS * SAMPLE_RATE_HZ):
                    arm_current()

            elif state == "ARMED":
                # Search only new samples received after the ready message.
                eligible_start = max(arm_index, samples_before_packet)
                if len(stream.energy) > eligible_start:
                    vals = np.asarray(stream.energy[eligible_start:], dtype=float)
                    above = np.where(vals >= threshold)[0]
                    if len(above):
                        trigger = int(eligible_start + above[0])
                        if trigger >= PRE:
                            state = "CAPTURE"
                            trigger_wall = time.monotonic()
                            print(f"Detected impact at sample {trigger}. Capturing 3 s after impact...", flush=True)
                if time.monotonic() - arm_wall > MAX_WAIT_FOR_PUNCH_S:
                    print("No impact detected. Re-arming with fresh baseline.", flush=True)
                    arm_current()

            elif state == "CAPTURE":
                if len(stream.raw) >= trigger + POST:
                    key = TRIALS[stage][0]
                    records[key] = write_trial(output, stream, key, trigger, threshold, noise)
                    metadata = records[key]["meta"]
                    print(f"DONE {key}: saved 4.0 s, peak {metadata['peak_abs_centered_adc_counts']:.1f} ADC counts", flush=True)
                    if metadata["packet_gap_warning"]:
                        print("WARNING: Possible dropped packets in this capture; inspect/repeat for publication-quality plot.", flush=True)
                    stage += 1
                    if stage < len(TRIALS):
                        state = "REST"
                        resting_until = time.monotonic() + REST_BETWEEN_TRIALS_S
                        print(f"Get ready for the next condition; {REST_BETWEEN_TRIALS_S:g} s preparation time...", flush=True)
                elif time.monotonic() - trigger_wall > MAX_WAIT_TO_FINISH_S:
                    print("Timed out collecting post-punch data; retry this punch.", flush=True)
                    arm_current()

            elif state == "REST":
                if time.monotonic() >= resting_until:
                    arm_current()

        make_plots(output, records)
        summary = {"source": MQTT_TOPIC, "sample_rate_hz": SAMPLE_RATE_HZ,
                   "trials": {key: v["meta"] for key, v in records.items()},
                   "packet_count": stream.packet_count,
                   "detected_possible_packet_gaps": len(stream.packet_gaps),
                   "note": "Raw ADC (not mechanical velocity or calibrated punch force)."}
        (output / "session_summary.json").write_text(json.dumps(summary, indent=2))
        print("\nBOTH RECORDINGS COMPLETE", flush=True)
        print(f"Presentation graph (overlaid): {output / 'slide1_geophone3_overlay.png'}", flush=True)
        print(f"Presentation graph (stacked):  {output / 'slide1_geophone3_stacked.png'}", flush=True)
        print("Also saved: SVG vector graphics, both CSV files, per-trial metadata.", flush=True)
        print("Copy files to your laptop using scp or VS Code Remote SSH.", flush=True)
    except KeyboardInterrupt:
        print("Interrupted. Any completed trial CSV files are preserved.", flush=True)
    finally:
        mq.loop_stop()
        mq.disconnect()


if __name__ == "__main__":
    main()
