#!/usr/bin/env python3
"""Guided four-device punching bag dataset collector.

Run on Raspberry Pi in geoscope-gateway venv:
    python bag_dataset_collector.py --dry-run
    python bag_dataset_collector.py --pilot
    python bag_dataset_collector.py
    python bag_dataset_collector.py --resume ~/bag_training/dataset_YYYYMMDD_HHMMSS
    python bag_dataset_collector.py --resume PATH --block double

Requirements: pip install paho-mqtt
The script records ACTUAL samples; it never fabricates data or punch times.

Protocol:
- Six zones, upper/lower front-center, left side, right side.
- Singles: 3 soft + 3 hard per zone, separately for held-steady and free-after-hit.
- Doubles: 6*6 ORDERED zone pairs (INCLUDING same-zone repeats), each with 2 soft + 2 hard trials.
  Both strikes use the trial strength; cue separation ~1.1 sec.
- 80 no-punch clips across seven types of bag motion.
- Planned ~71/29 train/test split at the complete-TRIAL level.

Ground-truth caveat: program cues mark *intended* hit times, not measured
contact times. Record independent video if possible, and annotate impact onsets
later. Do not label a push/release while swinging as a punch-free baseline.
"""
from __future__ import annotations

import argparse
import csv
import itertools
import json
import math
import random
import re
import shutil
import statistics
import sys
import threading
import time
from collections import Counter, defaultdict, deque
from datetime import datetime, timezone
from pathlib import Path

# --------------------------- USER CONFIG ----------------------------
BROKER = "127.0.0.1"
MQTT_PORT = 1883
OUTPUT_ROOT = Path.home() / "bag_training"
SYNC_CSV = Path.home() / "geomcu-timesync.csv"

GEO_HZ = 500.0
IMU_HZ = 100.0
TRIAL_SECONDS = 6.5
FIRST_CUE_SECONDS = 1.5
SECOND_CUE_SECONDS = 2.6    # 1.1 seconds after first punch
COUNTDOWN_SECONDS = 3
PACKET_DRAIN_SECONDS = 2.4 # GeoMCU transmits ~1-second sample batches
MQTT_ONLINE_SECONDS = 4.0
MAX_SYNC_RTT_US = 10_000
MAX_SYNC_AGE_SECONDS = 40
RANDOM_SEED = 473507
INCLUDE_SAME_ZONE_DOUBLES = True   # Include repeats such as middle_top -> middle_top

# All strikes are grouped ONLY by zone and intensity, not by technique.
# E.g., jab-jab and jab-cross into middle_top count as the same zone-pair.
ASK_PUNCH_TYPES = False

# 6 zones, with top/bottom heights. Make the marked targets safe:
# no punches on exposed boards, wires, batteries, or sensor housings.
ZONES = (
    "middle_top", "middle_bottom",
    "left_top", "left_bottom",
    "right_top", "right_bottom",
)
INTENSITIES = ("soft", "hard")

# No-punch trials: set the bag swinging BEFORE the recording starts,
# release it, and never touch it DURING the six-second recording.
NEGATIVE_COUNTS = {
    "stationary": 10,
    "swing_forward_back_gentle": 15,
    "swing_forward_back_strong": 15,
    "swing_side_to_side_gentle": 10,
    "swing_side_to_side_strong": 10,
    "twist": 10,
    "swing_decelerating_or_reversing": 10,
}
# -------------------------------------------------------------------

GEO_NAMES = ("geophone-1", "geophone-2", "geophone-3")
IMU_NAME = "bag-imu-1"
ALL_NAMES = (*GEO_NAMES, IMU_NAME)
GEO_TOPIC = "geoscope/node1/+"
IMU_TOPIC = "geoscope/imu/bag-1"

TRIAL_FIELDS = (
    "trial_id", "attempt", "status", "split", "phase", "condition", "zone_1", "zone_2",
    "intensity", "negative_kind", "planned_punches", "punch_type_1", "punch_type_2",
    "trial_start_wall_utc", "trial_start_pi_s", "trial_end_pi_s",
    "cue_1_pi_s", "cue_2_pi_s", "observed_motion", "notes", "data_dir",
    "g1_samples", "g2_samples", "g3_samples", "imu_samples",
    "g1_sync_fraction", "g2_sync_fraction", "g3_sync_fraction", "imu_sync_fraction",
    "g1_clip_pct", "g2_clip_pct", "g3_clip_pct", "quality_warning",
)
EVENT_FIELDS = (
    "trial_id", "attempt", "event_index", "split", "phase", "zone", "intensity",
    "punch_type", "bag_state_at_cue", "cue_pi_s", "cue_rel_s",
    "verified_impact_pi_s", "verified_impact_relative_s", "annotation_source",
)


def stamp_utc():
    return datetime.now(timezone.utc).isoformat(timespec="seconds")


def write_json_atomic(path: Path, obj):
    tmp = path.with_suffix(path.suffix + ".tmp")
    tmp.write_text(json.dumps(obj, indent=2) + "\n", encoding="utf-8")
    tmp.replace(path)


def append_csv(path: Path, fields, row):
    with path.open("a", newline="", encoding="utf-8") as f:
        writer = csv.DictWriter(f, fieldnames=fields, extrasaction="ignore")
        if f.tell() == 0:
            writer.writeheader()
        writer.writerow({field: row.get(field, "") for field in fields})
        f.flush()


def read_rows(path: Path):
    if not path.exists():
        return []
    with path.open(newline="", encoding="utf-8") as f:
        return list(csv.DictReader(f))


def trial_name(n):
    return f"T{n:04d}"


def make_trial(phase, condition, zone1="", zone2="", intensity="", kind="", rep=1):
    return dict(
        phase=phase, condition=condition, zone_1=zone1, zone_2=zone2,
        intensity=intensity, negative_kind=kind, repetition=rep,
        planned_punches=(0 if phase == "negative" else 2 if phase == "double" else 1),
        split="train", trial_id="",
    )


def build_plan(pilot=False):
    """Stable, stratified train/test plan with ordered doubles, including repeated zones."""
    rng = random.Random(RANDOM_SEED)
    blocks = defaultdict(list)

    # 72 single-punch trials: one test and two training for each (state, zone, intensity).
    for phase in ("single_steady", "single_release"):
        for zone in ZONES:
            for intensity in INTENSITIES:
                reps = [1, 2, 3]
                test_rep = rng.choice(reps)
                for rep in reps:
                    tr = make_trial(phase, phase, zone1=zone, intensity=intensity, rep=rep)
                    tr["split"] = "test" if rep == test_rep else "train"
                    blocks[phase].append(tr)

    # 144 double trials. Each ORDERED pair (including same-zone repeats)
    # gets 2 soft + 2 hard, with one held-out test sequence per pair
    # (36 total test doubles).
    pairs = (list(itertools.product(ZONES, repeat=2)) if INCLUDE_SAME_ZONE_DOUBLES
             else list(itertools.permutations(ZONES, 2)))
    for pair_idx, (z1, z2) in enumerate(pairs):
        test_strength = INTENSITIES[pair_idx % 2]
        test_rep = rng.choice((1, 2))
        for intensity in INTENSITIES:
            for rep in (1, 2):
                tr = make_trial("double", "still_then_swinging", z1, z2, intensity, rep=rep)
                tr["split"] = "test" if intensity == test_strength and rep == test_rep else "train"
                blocks["double"].append(tr)

    # 80 negative clips, 24 held-out test clips; balanced by condition.
    # Assign test counts explicitly to total exactly 24.
    negative_test_counts = {
        "stationary": 3,
        "swing_forward_back_gentle": 5,
        "swing_forward_back_strong": 4,
        "swing_side_to_side_gentle": 3,
        "swing_side_to_side_strong": 3,
        "twist": 3,
        "swing_decelerating_or_reversing": 3,
    }
    assert sum(negative_test_counts.values()) == 24
    for kind, count in NEGATIVE_COUNTS.items():
        test_reps = set(rng.sample(range(1, count + 1), negative_test_counts[kind]))
        for rep in range(1, count + 1):
            tr = make_trial("negative", kind, kind=kind, rep=rep)
            tr["split"] = "test" if rep in test_reps else "train"
            blocks["negative"].append(tr)

    if pilot:
        # A SHORT equipment and workflow check, in its own session.
        picks = []
        picks += [blocks["negative"][0], blocks["negative"][12]]
        for phase in ("single_steady", "single_release"):
            for zone in ("middle_top", "left_bottom", "right_top"):
                picks += [next(t for t in blocks[phase] if t["zone_1"] == zone and
                               t["intensity"] == "soft")]
        picks += [next(t for t in blocks["double"] if t["zone_1"] == "middle_top" and
                       t["zone_2"] == "left_bottom" and t["intensity"] == "soft")]
        picks += [next(t for t in blocks["double"] if t["zone_1"] == "right_top" and
                       t["zone_2"] == "middle_bottom" and t["intensity"] == "hard")]
        # Mark pilot data separately (not directly included in final random split).
        for tr in picks:
            tr = tr  # explicitly keep selected trial dictionaries
            tr["split"] = "pilot"
        plan = picks
    else:
        # Alternate groups as needed with --block; shuffled WITHIN each block.
        plan = []
        for phase in ("negative", "single_steady", "single_release", "double"):
            rng.shuffle(blocks[phase])
            plan += blocks[phase]

    for i, tr in enumerate(plan, 1):
        tr["trial_id"] = trial_name(i)
    return plan


def plan_summary(plan):
    return {
        "trials": len(plan),
        "single": sum(p["planned_punches"] == 1 for p in plan),
        "double": sum(p["planned_punches"] == 2 for p in plan),
        "negative": sum(p["planned_punches"] == 0 for p in plan),
        "punches": sum(p["planned_punches"] for p in plan),
        "splits": dict(Counter(p["split"] for p in plan)),
    }


def short_description(tr):
    if tr["phase"] == "negative":
        return f"NO PUNCH / {tr['negative_kind'].replace('_', ' ')}"
    if tr["phase"] == "double":
        return f"DOUBLE / {tr['zone_1']} -> {tr['zone_2']} / {tr['intensity'].upper()}"
    state = "BAG HELD STEADY" if tr["phase"] == "single_steady" else "BAG FREE AFTER IMPACT"
    return f"SINGLE / {tr['zone_1']} / {tr['intensity'].upper()} / {state}"


def instructions(tr):
    if tr["phase"] == "negative":
        if tr["negative_kind"] == "stationary":
            return "Bag fully still. Do NOT hit or touch it during recording."
        if tr["negative_kind"] == "twist":
            return "Twist/release bag just BEFORE recording; do NOT touch it during recording."
        if tr["negative_kind"] == "swing_decelerating_or_reversing":
            return "Swing bag before recording; include gradual slowing/turnaround with NO contact."
        axis = "FORWARD/BACK" if "forward_back" in tr["negative_kind"] else "SIDE/TO-SIDE"
        strength = "GENTLY" if "gentle" in tr["negative_kind"] else "STRONGLY but SAFELY"
        return f"Start bag moving {axis}, {strength}, just before START. Release and do NOT touch it."
    if tr["phase"] == "single_steady":
        return "Keep bag STEADY through impact and after. Have support safely clear of strike path."
    if tr["phase"] == "single_release":
        return "Bag still before impact; NO RESTRAINT at strike. Let it swing afterward."
    return ("Start with the bag STILL. Hit the FIRST location on cue 1, "
            "then hit the SECOND location ~1.1s later while bag is MOVING; same intensity both.")


def parse_type_labels(value, n):
    """Return zero to two operator-reported punch technique labels; no inference from zone."""
    valid = {"jab", "cross", "left_hook", "right_hook", "uppercut", "other", "unknown"}
    aliases = {"lh": "left_hook", "rh": "right_hook", "u": "uppercut", "j": "jab", "c": "cross"}
    value = value.strip().lower()
    if not value:
        return ["unknown"] * n
    pieces = [aliases.get(s.strip(), s.strip()) for s in value.split(",")]
    if len(pieces) == 1 and n == 2:
        pieces = pieces * 2
    if len(pieces) != n or any(s not in valid for s in pieces):
        raise ValueError("Types: jab, cross, left_hook/lh, right_hook/rh, uppercut/u, other, unknown")
    return pieces


def get_offsets_from_csv(path: Path):
    """Recent rough Pi-monotonic minus MCU microsecond offsets, from UDP NTP exchange."""
    if not path.exists():
        return {}
    now_us = time.monotonic_ns() / 1000
    groups = defaultdict(list)
    try:
        with path.open("rb") as f:
            f.seek(0, 2)
            size = f.tell()
            f.seek(max(0, size - 250_000))
            if size > 250_000:
                f.readline()
            tail = f.read().decode("utf-8", "replace")
        for row in csv.reader(tail.splitlines()):
            if len(row) != 9 or row[0] not in ALL_NAMES:
                continue
            try:
                pi_t = float(row[2]); rtt = float(row[4])
                t1, t2, t3, t4 = map(float, row[5:9])
            except (ValueError, TypeError):
                continue
            if not (0 <= now_us - pi_t < MAX_SYNC_AGE_SECONDS * 1e6):
                continue
            if not (0 < rtt <= MAX_SYNC_RTT_US):
                continue
            offset = ((t2 - t1) + (t3 - t4)) / 2.0
            groups[row[0]].append((pi_t, t1, offset, rtt))
    except OSError:
        return {}
    result = {}
    for sensor, entries in groups.items():
        entries.sort(key=lambda e: e[0])
        # Only current MCU boot epoch; local t1 drops on reboot.
        current = []
        for item in entries:
            if current and item[1] < current[-1][1] - 1_000_000:
                current.clear()
            current.append(item)
        current.sort(key=lambda e: e[3])
        best = current[:max(1, min(10, len(current)))]
        if best:
            result[sensor] = statistics.median(e[2] for e in best)
    return result


def unpack_packet(record, offsets):
    """Return (device, list[tuple(timestamp_pi_s, local_us, vals..., syncmode)])."""
    topic = record["topic"]
    payload = record["payload"]
    rx = float(record["rx_pi_s"])
    if topic == IMU_TOPIC:
        raw = payload.get("samples")
        if not isinstance(raw, list) or not raw:
            return None
        samples = []
        for vals in raw:
            if not isinstance(vals, (list, tuple)) or len(vals) < 7:
                continue
            try:
                vals = [float(v) for v in vals]
                if not all(math.isfinite(v) for v in vals):
                    continue
                samples.append(vals)
            except (ValueError, TypeError):
                continue
        if not samples:
            return None
        local_end = samples[-1][0]
        offset = offsets.get(IMU_NAME)
        synced_end = (local_end + offset) / 1e6 if offset is not None else None
        use_sync = synced_end is not None and (rx - 3.0 <= synced_end <= rx + 0.35)
        out = []
        for sample in samples:
            local = sample[0]
            pt = (local + offset)/1e6 if use_sync else rx + (local-local_end)/1e6
            nine = sample[1:10]
            nine += [float("nan")] * (9 - len(nine))
            out.append((pt, local, *nine, "SYNC" if use_sync else "RX_FALLBACK"))
        return IMU_NAME, out
    if not topic.startswith("geoscope/node1/"):
        return None
    sensor = topic.rsplit("/", 1)[-1]
    if sensor not in GEO_NAMES:
        return None
    data = payload.get("data")
    if not isinstance(data, list) or len(data) == 0:
        return None
    try:
        vs = [float(x) for x in data]
        if not all(math.isfinite(v) for v in vs):
            return None
        local_end = float(payload.get("sendTime", float("nan")))
    except (ValueError, TypeError):
        return None
    valid_local = math.isfinite(local_end)
    offset = offsets.get(sensor)
    synced_end = (local_end + offset)/1e6 if valid_local and offset is not None else None
    use_sync = synced_end is not None and rx - 4.0 <= synced_end <= rx + 0.35
    gain = payload.get("gain", "")
    out = []
    for i, v in enumerate(vs):
        offset_s = (i - len(vs) + 1) / GEO_HZ
        local = local_end + offset_s*1e6 if valid_local else float("nan")
        pt = (local+offset)/1e6 if use_sync else rx+offset_s
        out.append((pt, local, v, "SYNC" if use_sync else "RX_FALLBACK", gain))
    return sensor, out


def export_trial_data(run: Path, trial_id: str, attempt: int, records, begin, end):
    """Export sample-level CSVs, with all four sensor streams on Pi monotonic axis.

    Retain raw MQTT packets separately as raw_packets.jsonl. Sample-level times may
    use RX_FALLBACK if UDP synchronization wasn't valid. No fabricated samples.
    """
    offsets = get_offsets_from_csv(SYNC_CSV)
    out_dir = run / "trial_data" / f"{trial_id}_a{attempt}"
    out_dir.mkdir(parents=True, exist_ok=True)
    grouped = defaultdict(list)
    for msg in records:
        result = unpack_packet(msg, offsets)
        if result is None:
            continue
        sensor, samples = result
        for sample in samples:
            if begin <= sample[0] < end:
                grouped[sensor].append(sample)
    result_summary = {"data_dir": str(out_dir.relative_to(run))}
    for i, sensor in enumerate(ALL_NAMES):
        rows = grouped.get(sensor, [])
        rows.sort(key=lambda r: r[0])
        # Drop duplicate samples within the same device epoch/time.
        unique = []
        seen = set()
        for row in rows:
            local = row[1]
            key = round(local) if math.isfinite(local) else round(row[0]*1e6)
            if key in seen:
                continue
            seen.add(key)
            unique.append(row)
        rows = unique
        if sensor in GEO_NAMES:
            headers = ["trial_time_s", "pi_monotonic_s", "mcu_timestamp_us", "adc_raw", "sync_mode", "gain"]
            clipped = sum(1 for row in rows if row[2] <= 10 or row[2] >= 4085)
            clip_pct = 100 * clipped/len(rows) if rows else 0
            result_summary[f"g{i+1}_samples"] = len(rows)
            result_summary[f"g{i+1}_clip_pct"] = round(clip_pct, 3)
            result_summary[f"g{i+1}_sync_fraction"] = round(
                sum(row[3] == "SYNC" for row in rows)/len(rows), 3) if rows else 0
            body = [[f"{r[0]-begin:.7f}", f"{r[0]:.7f}", f"{r[1]:.1f}",
                     f"{r[2]:.5f}", r[3], str(r[4])] for r in rows]
            name = f"g{i+1}.csv"
        else:
            headers = ["trial_time_s", "pi_monotonic_s", "mcu_timestamp_us",
                       "ax_m_s2", "ay_m_s2", "az_m_s2", "gx_rad_s", "gy_rad_s", "gz_rad_s",
                       "mx_uT", "my_uT", "mz_uT", "sync_mode"]
            result_summary["imu_samples"] = len(rows)
            result_summary["imu_sync_fraction"] = round(
                sum(row[-1] == "SYNC" for row in rows)/len(rows), 3) if rows else 0
            body = [[f"{r[0]-begin:.7f}", f"{r[0]:.7f}", f"{r[1]:.1f}",
                     *[f"{v:.6f}" if math.isfinite(v) else "" for v in r[2:-1]], r[-1]]
                    for r in rows]
            name = "imu.csv"
        with (out_dir/name).open("w", newline="", encoding="utf-8") as f:
            w = csv.writer(f)
            w.writerow(headers)
            w.writerows(body)
    warnings = []
    for i, sensor in enumerate(GEO_NAMES, 1):
        if result_summary[f"g{i}_samples"] < TRIAL_SECONDS*GEO_HZ*0.80:
            warnings.append(f"G{i} sample coverage <80%")
        if result_summary[f"g{i}_clip_pct"] > 0:
            warnings.append(f"G{i} ADC near rail")
        if result_summary[f"g{i}_sync_fraction"] < 0.90:
            warnings.append(f"G{i} timestamp RX fallback")
    if result_summary["imu_samples"] < TRIAL_SECONDS*IMU_HZ*0.80:
        warnings.append("IMU sample coverage <80%")
    if result_summary["imu_sync_fraction"] < 0.90:
        warnings.append("IMU timestamp RX fallback")
    result_summary["quality_warning"] = "; ".join(warnings)
    return result_summary


class StreamCollector:
    """Keep a sliding packet buffer and append a continuous raw MQTT archive."""
    def __init__(self, run: Path):
        self.lock = threading.Lock()
        self.recent = deque()
        self.last_seen = {}
        self.packet_count = Counter()
        self.bad_packets = 0
        self.run = run
        self.raw_file = (run / "raw_packets.jsonl").open("a", encoding="utf-8")
        try:
            import paho.mqtt.client as mqtt
        except ImportError as exc:
            self.raw_file.close()
            raise RuntimeError("Install MQTT client in your Pi venv: pip install paho-mqtt") from exc
        self.client = mqtt.Client(client_id=f"bag-dataset-{int(time.time())}")
        self.client.on_connect = self._connected
        self.client.on_message = self._message
        self.client.connect(BROKER, MQTT_PORT, 60)
        self.client.loop_start()

    def _connected(self, client, userdata, flags, reason_code, *args):
        if reason_code == 0:
            client.subscribe(GEO_TOPIC)
            client.subscribe(IMU_TOPIC)
            print("[MQTT] Subscribed to geophones 1/2/3 and IMU", flush=True)
        else:
            print(f"[MQTT] Connection error: {reason_code}", flush=True)

    def _message(self, client, userdata, msg):
        rx = time.monotonic()
        topic = msg.topic
        if topic == IMU_TOPIC:
            name = IMU_NAME
        elif topic.startswith("geoscope/node1/") and topic.rsplit("/", 1)[-1] in GEO_NAMES:
            name = topic.rsplit("/", 1)[-1]
        else:
            return
        try:
            payload = json.loads(msg.payload)
            if not isinstance(payload, dict):
                raise ValueError("JSON not object")
        except (ValueError, UnicodeDecodeError, TypeError):
            with self.lock:
                self.bad_packets += 1
            return
        record = {
            "rx_pi_s": rx, "rx_wall_utc": stamp_utc(),
            "topic": topic, "payload": payload,
        }
        with self.lock:
            self.recent.append(record)
            while self.recent and rx - self.recent[0]["rx_pi_s"] > 25.0:
                self.recent.popleft()
            self.last_seen[name] = rx
            self.packet_count[name] += 1
            self.raw_file.write(json.dumps(record, separators=(",", ":"), allow_nan=False) + "\n")
            self.raw_file.flush()

    def snapshot(self, begin, end):
        with self.lock:
            return [r for r in self.recent if begin - 2 <= r["rx_pi_s"] <= end + PACKET_DRAIN_SECONDS + 0.25]

    def status(self):
        now = time.monotonic()
        with self.lock:
            values = {name: (now - self.last_seen.get(name, -1e9) < MQTT_ONLINE_SECONDS)
                      for name in ALL_NAMES}
            packets = dict(self.packet_count)
            bad = self.bad_packets
        return values, packets, bad

    def close(self):
        try:
            self.client.loop_stop()
            self.client.disconnect()
        finally:
            with self.lock:
                self.raw_file.flush()
                self.raw_file.close()


def wait_until_ready(stream):
    """Don't silently collect a trial if one of the four devices is missing."""
    while True:
        online, counts, bad = stream.status()
        if all(online.values()):
            return
        missing = [name for name, ok in online.items() if not ok]
        print(f"[WAIT] Missing data from: {', '.join(missing)}; check Wi-Fi/MQTT/firmware")
        time.sleep(3)


def print_countdown():
    for remaining in range(COUNTDOWN_SECONDS, 0, -1):
        print(f"  Starts in {remaining}...", flush=True)
        time.sleep(1)
    print("\aRECORDING START", flush=True)


def sleep_until(goal):
    while True:
        remaining = goal - time.monotonic()
        if remaining <= 0:
            return
        time.sleep(min(remaining, 0.04))


def record_trial(stream, tr):
    print_countdown()
    t0 = time.monotonic()
    start_wall_utc = stamp_utc()
    # All timestamps are in the Pi's monotonic clock; observed contact time is unknown.
    cue_times = []
    if tr["planned_punches"]:
        cues = [(FIRST_CUE_SECONDS, tr["zone_1"])]
        if tr["planned_punches"] == 2:
            cues.append((SECOND_CUE_SECONDS, tr["zone_2"]))
        for i, (cue_rel, zone) in enumerate(cues, 1):
            sleep_until(t0 + cue_rel)
            actual_cue = time.monotonic()
            cue_times.append(actual_cue)
            print(f"\a  PUNCH {i} NOW: {zone.upper()} / {tr['intensity'].upper()}", flush=True)
    else:
        print("  NO PUNCHES. Keep bag moving freely or stationary as instructed.", flush=True)
    sleep_until(t0 + TRIAL_SECONDS)
    t1 = time.monotonic()
    print("  DONE. Receiving the final GeoMCU batches...", flush=True)
    time.sleep(PACKET_DRAIN_SECONDS)
    return t0, t1, cue_times, start_wall_utc


def input_technique_labels(n):
    if not n:
        return []
    if not ASK_PUNCH_TYPES:
        return ["unknown"] * n
    while True:
        prompt = ("  Punch technique (jab, cross, left_hook, right_hook, uppercut) "
                  + ("or two comma-separated types" if n == 2 else "")
                  + " [Enter=unknown]: ")
        try:
            return parse_type_labels(input(prompt), n)
        except ValueError as err:
            print("  ", err)


def record_metadata(run, tr, attempt, t0, t1, cues, result, status, types=None, motion="", notes="", start_wall_utc=""):
    row = {field: "" for field in TRIAL_FIELDS}
    row.update({k: tr[k] for k in
                ("trial_id", "split", "phase", "condition", "zone_1", "zone_2",
                 "intensity", "negative_kind", "planned_punches")})
    row.update(attempt=attempt, status=status, trial_start_wall_utc=start_wall_utc or stamp_utc(),
               trial_start_pi_s=f"{t0:.6f}", trial_end_pi_s=f"{t1:.6f}",
               cue_1_pi_s=f"{cues[0]:.6f}" if cues else "",
               cue_2_pi_s=f"{cues[1]:.6f}" if len(cues) > 1 else "",
               observed_motion=motion, notes=notes)
    row.update(result)
    types = types or ["unknown"] * tr["planned_punches"]
    row["punch_type_1"] = types[0] if types else "none"
    row["punch_type_2"] = types[1] if len(types) > 1 else "none"
    append_csv(run / "trials.csv", TRIAL_FIELDS, row)
    if status == "accepted":
        for k, cue in enumerate(cues):
            event_state = ("still" if tr["phase"] in ("single_steady", "single_release") or k == 0
                           else "swinging_expected")
            append_csv(run / "events.csv", EVENT_FIELDS, {
                "trial_id": tr["trial_id"], "attempt": attempt, "event_index": k + 1,
                "split": tr["split"], "phase": tr["phase"],
                "zone": tr["zone_1"] if k == 0 else tr["zone_2"],
                "intensity": tr["intensity"], "punch_type": types[k],
                "bag_state_at_cue": event_state, "cue_pi_s": f"{cue:.6f}",
                "cue_rel_s": f"{cue-t0:.6f}",
                "verified_impact_pi_s": "", "verified_impact_relative_s": "",
                "annotation_source": "cue_only_not_verified",
            })
    return row


def session_setup(args):
    if args.resume:
        run = args.resume.expanduser().resolve()
        plan_path = run / "trial_plan.json"
        if not plan_path.is_file():
            raise FileNotFoundError(f"No trial_plan.json in {run}")
        plan = json.loads(plan_path.read_text())
        print(f"[RESUME] Session {run}")
    else:
        run = OUTPUT_ROOT / (("pilot_" if args.pilot else "dataset_") + datetime.now().strftime("%Y%m%d_%H%M%S"))
        if run.exists():
            raise FileExistsError(run)
        run.mkdir(parents=True)
        plan = build_plan(pilot=args.pilot)
        write_json_atomic(run / "trial_plan.json", plan)
        with (run / "trial_plan.csv").open("w", newline="", encoding="utf-8") as f:
            fields = ("trial_id", "phase", "condition", "zone_1", "zone_2", "intensity",
                      "negative_kind", "repetition", "planned_punches", "split")
            writer = csv.DictWriter(f, fieldnames=fields, extrasaction="ignore")
            writer.writeheader()
            writer.writerows({k: p.get(k, "") for k in fields} for p in plan)
        write_json_atomic(run / "protocol.json", {
            "created_utc": stamp_utc(), "plan_seed": RANDOM_SEED,
            "zones": list(ZONES), "zone_note": "middle=front center, left/right=two side regions",
            "intensities": list(INTENSITIES),
            "geometry_cm": {"g1": [22.86, 0], "g2": [0, 0], "g3": [11.43, 68.58],
                             "imu": [11.43, 78.74]},
            "trial_seconds": TRIAL_SECONDS,
            "cue_1_seconds": FIRST_CUE_SECONDS,
            "cue_2_seconds": SECOND_CUE_SECONDS,
            "counts": plan_summary(plan),
            "ground_truth_warning": "Cue timestamps are not impact timestamps; annotate from video/independent sensor later.",
            "split_warning": "Trial-level same-session split estimates same-session performance only.",
            "sampling_hz": {"geophones": GEO_HZ, "imu": IMU_HZ},
        })
        (run / "session_notes.txt").write_text(
            "Bag type and approximate mass:\nBag mount/support/tape tension:\n"
            "Sensor orientation:\nGeoMCU gains / ADC range:\n"
            "Zone heights and circumference angles:\nPerson/gloves/hand/technique:\n"
            "Power source and possible clipping:\nOther notes:\n",
            encoding="utf-8"
        )
    return run, plan


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--dry-run", action="store_true", help="Print protocol counts; no MQTT connection")
    parser.add_argument("--pilot", action="store_true", help="Make a separate 10-trial equipment pilot")
    parser.add_argument("--resume", type=Path, help="Resume an existing session folder")
    parser.add_argument("--block", choices=("all", "negative", "single_steady", "single_release", "double"),
                        default="all", help="Record only selected block, leave others for later")
    args = parser.parse_args()

    if args.pilot and args.resume:
        parser.error("Use either --pilot or --resume, not both")
    if args.dry_run:
        plan = build_plan(pilot=args.pilot)
        print(json.dumps(plan_summary(plan), indent=2))
        print("First trial:", short_description(plan[0]))
        print("Ordered double-zone pairs:", len(list(itertools.product(ZONES, repeat=2)))
              if INCLUDE_SAME_ZONE_DOUBLES else len(list(itertools.permutations(ZONES, 2))))
        return

    run, plan = session_setup(args)
    print("\n" + "="*67)
    print("Smart Bag Dataset Recorder — actual MQTT data only")
    print("Session directory:", run)
    print("Protocol:", plan_summary(plan))
    print("Four topics: geophones 1-3 @500 Hz, IMU @100 Hz")
    print("Cue times are intended strike cues, NOT verified impact times.")
    print("Use phone video (ideally 60fps) for independent hit timing labels.")
    print("Never hit exposed sensor boards, wiring, battery or enclosures.")
    print("="*67 + "\n")

    stream = None
    try:
        stream = StreamCollector(run)
        rows = read_rows(run / "trials.csv")
        accepted = {r["trial_id"] for r in rows if r["status"] == "accepted"}
        skipped = {r["trial_id"] for r in rows if r["status"] == "skipped"}
        for tr in plan:
            tid = tr["trial_id"]
            if tid in accepted or tid in skipped:
                continue
            if args.block != "all" and tr["phase"] != args.block:
                continue
            while True:
                n_done = len(accepted) + len(skipped)
                attempt = 1 + sum(1 for row in rows if row["trial_id"] == tid)
                print("\n" + "-"*67)
                print(f"{tid} (attempt {attempt}) | {n_done}/{len(plan)} complete")
                print(short_description(tr))
                print(instructions(tr))
                print("Labels are impact ZONES only; jab/cross/hook distinctions are not recorded.")
                while True:
                    command = input("Enter=record | v=status | s=skip | q=quit: ").strip().lower()
                    if command in ("", "v", "s", "q"):
                        break
                if command == "q":
                    print("[EXIT] Session can be resumed with --resume", run)
                    return
                if command == "v":
                    online, counts, bad = stream.status()
                    print("Sensor status:", online, "packet counts:", counts, "invalid packets:", bad)
                    continue
                if command == "s":
                    t = time.monotonic()
                    row = record_metadata(run, tr, attempt, t, t, [], {}, "skipped", [], notes="User skipped")
                    rows.append(row)
                    skipped.add(tid)
                    break
                wait_until_ready(stream)
                # Instructions may require a restrained bag, or bag already swinging before recording.
                t0, t1, cues, start_wall_utc = record_trial(stream, tr)
                packets = stream.snapshot(t0, t1)
                result = export_trial_data(run, tid, attempt, packets, t0, t1)
                print("  Device samples (G1/G2/G3/IMU):",
                      result["g1_samples"], result["g2_samples"],
                      result["g3_samples"], result["imu_samples"])
                if result["quality_warning"]:
                    print("  QUALITY WARNING:", result["quality_warning"])
                choice = input("Accept [Enter] | r=repeat | q=save and quit: ").strip().lower()
                if choice not in ("", "r", "q"):
                    choice = "r"
                types = input_technique_labels(tr["planned_punches"]) if choice == "" else []
                motion = ""
                notes = ""
                if choice == "":
                    motion = input("  Observed swing direction/state [optional Enter]: ").strip()
                    notes = input("  Trial notes or anomalies [optional Enter]: ").strip()
                status = "accepted" if choice == "" else "rejected"
                row = record_metadata(run, tr, attempt, t0, t1, cues, result, status, types,
                                      motion=motion, notes=notes, start_wall_utc=start_wall_utc)
                rows.append(row)
                if status == "accepted":
                    accepted.add(tid)
                    print("  SAVED", tid, "=>", result["data_dir"])
                    break
                if choice == "q":
                    print("[EXIT] Session can be resumed with --resume", run)
                    return
                print("  Retrying same plan step; previous attempt was preserved and flagged rejected")
        print("\n[DONE] Selected block(s) complete.")
        print("All-session accepted:", len(accepted), "of", len(plan))
        print("Session output:", run)
    except KeyboardInterrupt:
        print("\n[INTERRUPTED] Raw packets and completed trials saved. Resume:")
        print(f"  python bag_dataset_collector.py --resume '{run}'")
    finally:
        if stream is not None:
            stream.close()
        if SYNC_CSV.exists():
            try:
                shutil.copy2(SYNC_CSV, run / "timesync_snapshot.csv")
            except OSError:
                pass


if __name__ == "__main__":
    main()
