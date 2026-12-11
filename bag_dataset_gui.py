#!/usr/bin/env python3
"""GUI four-device punching bag dataset collector.

Run on Raspberry Pi in geoscope-gateway venv:
    python bag_dataset_gui.py --dry-run
    python bag_dataset_gui.py --pilot
    python bag_dataset_gui.py --trial-run  # exactly 3 trials with plots at end
    python bag_dataset_gui.py --extra-training # 156 new recordings, including 36 steady redos
    python bag_dataset_gui.py --final-eval    # separate-day 36-trial evaluation; never train on it
    python bag_dataset_gui.py
    python bag_dataset_gui.py --resume ~/bag_training/dataset_YYYYMMDD_HHMMSS

Requirements: pip install paho-mqtt
The script records ACTUAL samples; it never fabricates data or punch times.

Protocol:
- Six zones, upper/lower front-center, left side, right side.
- Singles: 3 soft + 3 hard per zone, separately for held-steady and free-after-hit.
- Doubles: 6*6 ORDERED zone pairs (INCLUDING same-zone repeats), each with 2 soft + 2 hard trials.
  Both strikes use the trial strength; cue separation ~1.1 sec.
- 80 no-punch clips across seven types of bag motion in the ORIGINAL plan.
- EXTRA-TRAINING plan collects 36 steady redos, 24 already-swinging singles,
  48 mixed-intensity doubles, 24 four-punch sequences and 24 moving negatives;
  NO stationary/no-contact negative clips in this new plan.
- FINAL-EVAL is a separate, 36-trial session for untouched evaluation.
- --trial-run records exactly: middle_top still, middle_top swing,
  middle_top -> middle_right double. middle_right is a trial-run-only
  position (not part of the six-zone main training protocol).
- Planned ~71/29 train/test split at the complete-TRIAL level.
- Tk GUI starts from a Pi desktop. Enter begins; Space ends the exact trial.
- After moving trials, require 1s of gyro+acceleration-confirmed stillness.
- Late MQTT messages are included only if their reconstructed sample times
  are inside [recording start, Space stop). Sync fallbacks are flagged.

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
TRIAL_SECONDS = 6.5  # legacy metadata: GUI runs until SPACE
FIRST_CUE_SECONDS = 1.5
SECOND_CUE_SECONDS = 2.6    # 1.1 seconds after first punch
COUNTDOWN_SECONDS = 2
PACKET_DRAIN_SECONDS = 2.7 # GeoMCU transmits ~1-second sample batches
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
# GUI: after pressing Space, look for a continuous 1s of IMU-confirmed stillness.
STILL_SECONDS = 1.0
CLIP_WARNING_PCT = 5.0  # warn if >5% of samples are at/near ADC rails
STILL_WINDOW_SECONDS = 0.45
STILL_GYRO_RMS_MAX = 0.11         # rad/s, includes board gyro bias
STILL_ACCEL_STD_MAX = 0.45        # m/s^2, acceleration variation
STILL_IMU_MAX_AGE_SECONDS = 0.5
MIN_RECORD_SECONDS = 3.5         # at least a couple seconds after the punch cue
MIN_POST_LAST_CUE_S = 2.0      # ensure data after the last hit in a double
MIN_NEGATIVE_SECONDS = 4.0
EXTRA_NEGATIVE_SECONDS = 10.0        # longer 10-15 s no-punch motion recordings
SWINGING_PREHIT_CUE_S = 1.6          # motion already underway before punch
FAST_DOUBLE_GAP_S = 0.55
SLOW_DOUBLE_GAP_S = 1.75
MAX_RECORD_SECONDS = 60.0      # protection against excessively long clips
FIRST_CUE_GUI_S = 0.8           # approximate cues, NOT true contacts
SECOND_CUE_GUI_S = 1.9         # second punch approx 1.1s later
NEGATIVE_MANUAL_START = True    # press Enter once bag already moving and released
# -------------------------------------------------------------------

GEO_NAMES = ("geophone-1", "geophone-2", "geophone-3")
IMU_NAME = "bag-imu-1"
ALL_NAMES = (*GEO_NAMES, IMU_NAME)
GEO_TOPIC = "geoscope/node1/+"
IMU_TOPIC = "geoscope/imu/bag-1"

TRIAL_FIELDS = (
    "trial_id", "attempt", "status", "split", "phase", "condition", "zone_1", "zone_2",
    "zone_3", "zone_4", "intensity", "intensity_1", "intensity_2", "intensity_3", "intensity_4",
    "negative_kind", "planned_punches", "punch_type_1", "punch_type_2",
    "trial_start_wall_utc", "trial_start_pi_s", "trial_end_pi_s",
    "cue_1_pi_s", "cue_2_pi_s", "cue_3_pi_s", "cue_4_pi_s", "observed_motion", "notes", "data_dir",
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


def make_trial(phase, condition, zone1="", zone2="", intensity="", kind="", rep=1, **extras):
    tr = dict(
        phase=phase, condition=condition, zone_1=zone1, zone_2=zone2,
        intensity=intensity, negative_kind=kind, repetition=rep,
        planned_punches=(0 if phase == "negative" else
                         4 if phase == "quad" else 2 if phase in ("double", "mixed_double") else 1),
        split="train", trial_id="",
    )
    tr.update(extras)
    return tr


def strike_zones(tr):
    """Locations in actual cue order; also supports original 1-/2-punch plans."""
    if "strike_zones" in tr:
        return list(tr["strike_zones"])
    return [x for x in (tr.get("zone_1", ""), tr.get("zone_2", "")) if x]


def strike_intensities(tr):
    if "strike_intensities" in tr:
        return list(tr["strike_intensities"])
    return [tr.get("intensity", "")] * tr["planned_punches"]


def cue_offsets(tr):
    if "cue_offsets_s" in tr:
        return list(tr["cue_offsets_s"])
    return ([FIRST_CUE_GUI_S, SECOND_CUE_GUI_S] if tr["planned_punches"] == 2
            else [FIRST_CUE_GUI_S] if tr["planned_punches"] == 1 else [])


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
        phase_order = {"single_steady": 0, "single_release": 1, "double": 2, "negative": 3}
        plan = sorted(picks, key=lambda t: (phase_order[t["phase"]], t["zone_1"], t["zone_2"],
                                           t["intensity"], t["negative_kind"]))
    else:
        # Entire steady group FIRST; within each block, keep repetitions
        # together so the GUI can show 0/3 or 0/2 and reduce repositioning.
        plan = []
        for phase in ("single_steady", "single_release", "double", "negative"):
            block = blocks[phase]
            if phase == "negative":
                block.sort(key=lambda t: (list(NEGATIVE_COUNTS).index(t["negative_kind"]), t["repetition"]))
            elif phase == "double":
                block.sort(key=lambda t: (ZONES.index(t["zone_1"]), ZONES.index(t["zone_2"]),
                                          INTENSITIES.index(t["intensity"]), t["repetition"]))
            else:
                block.sort(key=lambda t: (ZONES.index(t["zone_1"]),
                                          INTENSITIES.index(t["intensity"]), t["repetition"]))
            plan += block

    for i, tr in enumerate(plan, 1):
        tr["trial_id"] = trial_name(i)
    return plan


def build_trial_run_plan():
    """Minimal live-hardware diagnostic; DO NOT mix with the main training set.

    The user requested 'middle right' as strike #2. That named position is not
    in the six official locations; keep its literal label for this separate
    trial run rather than silently relabeling it as right_top/right_bottom.
    """
    trials = [
        make_trial("single_steady", "single_steady", zone1="middle_top",
                   intensity="soft", rep=1),
        make_trial("single_release", "single_release", zone1="middle_top",
                   intensity="soft", rep=1),
        make_trial("double", "still_then_swinging", zone1="middle_top",
                   zone2="middle_right", intensity="soft", rep=1),
    ]
    for i, trial in enumerate(trials, 1):
        trial["trial_id"] = trial_name(i)
        trial["split"] = "trial_run"
    return trials


# Six strike-zone pairs, deliberately emphasizing hard impacts near the top.
# Same-location doubles are preserved, so jab/jab and jab/cross at middle_top
# share the zone label rather than being given technique labels.
EXTRA_MIXED_PAIRS = (
    ("middle_top", "middle_top"), ("middle_top", "right_top"),
    ("middle_top", "left_top"), ("right_top", "middle_top"),
    ("left_top", "middle_top"), ("right_top", "right_top"),
    ("left_top", "left_top"), ("right_top", "left_bottom"),
    ("left_top", "right_bottom"), ("middle_bottom", "middle_top"),
    ("left_bottom", "right_bottom"), ("right_bottom", "middle_bottom"),
)

EXTRA_FOUR_SEQUENCES = (
    ("middle_top", "right_top", "middle_top", "left_top"),
    ("right_top", "middle_top", "right_top", "middle_top"),
    ("left_top", "middle_top", "left_top", "middle_top"),
    ("right_bottom", "middle_top", "left_bottom", "right_top"),
    ("middle_bottom", "middle_top", "middle_bottom", "middle_top"),
    ("left_bottom", "right_top", "right_bottom", "left_top"),
)
EXTRA_FOUR_PATTERNS = (
    ("soft", "hard", "soft", "hard"),
    ("hard", "soft", "hard", "soft"),
    ("soft", "soft", "hard", "hard"),
    ("hard", "hard", "soft", "soft"),
)
EXTRA_MOVING_NEGATIVE_COUNTS = {
    "swing_forward_back_gentle": 4,
    "swing_forward_back_strong": 4,
    "swing_side_to_side_gentle": 4,
    "swing_side_to_side_strong": 4,
    "swing_circular_twist": 4,
    "swing_decelerating_or_reversing": 4,
}


def build_extra_plan():
    """New training session; completely separate from original 296-trial plan.

    Counts: 36 held-steady redos + 24 already-swinging singles + 48 mixed
    doubles + 24 four-punch strings + 24 MOVING negatives = 156 trials.
    All labeled TRAIN; use --final-eval on another day for untouched testing.
    """
    plan = []
    # Repeat steady singles FIRST, minimizing bag-restraint setup changes.
    for z in ZONES:
        for intensity in INTENSITIES:
            for rep in (1, 2, 3):
                plan.append(make_trial("single_steady", "steady_redo", zone1=z,
                                       intensity=intensity, rep=rep,
                                       note="Repeat clean timing calibration; hard top zones important"))
    # One impact with bag ALREADY moving. Two motion patterns per zone/strength.
    for z in ZONES:
        for intensity in INTENSITIES:
            for direction in ("forward_back", "side_circular"):
                plan.append(make_trial(
                    "single_swinging", "already_swinging_" + direction, zone1=z,
                    intensity=intensity, cue_offsets_s=[SWINGING_PREHIT_CUE_S],
                    swing_direction=direction, rep=1,
                    note="Start free swing before Enter; let motion continue through punch"))
    # 12 representative ordered pairs, soft-hard and hard-soft, fast and delayed.
    for z1, z2 in EXTRA_MIXED_PAIRS:
        for strengths in (("soft", "hard"), ("hard", "soft")):
            for gap_name, gap in (("fast", FAST_DOUBLE_GAP_S),
                                  ("delayed", SLOW_DOUBLE_GAP_S)):
                plan.append(make_trial(
                    "mixed_double", "still_then_swinging", z1, z2, "mixed", rep=1,
                    strike_zones=[z1, z2], strike_intensities=list(strengths),
                    cue_offsets_s=[FIRST_CUE_GUI_S, round(FIRST_CUE_GUI_S + gap, 2)],
                    timing_pattern=gap_name, note="Second hit on swinging bag; vary fast/delayed"))
    # Four-punch bursts: vary both intensities and where the long pause occurs.
    for sequence_index, zones in enumerate(EXTRA_FOUR_SEQUENCES):
        for pattern_index, strengths in enumerate(EXTRA_FOUR_PATTERNS):
            gap_pattern = [(0.55, 1.70, 0.80), (0.85, 0.55, 2.00),
                           (1.65, 0.55, 0.80), (0.55, 0.90, 1.85)][
                               (sequence_index + pattern_index) % 4]
            offsets = [FIRST_CUE_GUI_S]
            for gap in gap_pattern:
                offsets.append(round(offsets[-1] + gap, 2))
            plan.append(make_trial(
                "quad", "still_then_four_moving", zones[0], zones[1], "mixed", rep=1,
                zone_3=zones[2], zone_4=zones[3],
                strike_zones=list(zones), strike_intensities=list(strengths),
                cue_offsets_s=offsets, timing_pattern="mixed_pause",
                minimum_record_seconds=max(8.0, offsets[-1] + MIN_POST_LAST_CUE_S),
                note="Four-hit combination with varied intensity and one long pause"))
    # No still/no-contact negatives: moving recordings ONLY, 10-15s each.
    for kind, count in EXTRA_MOVING_NEGATIVE_COUNTS.items():
        for rep in range(1, count + 1):
            plan.append(make_trial("negative", kind, kind=kind, rep=rep,
                                   minimum_record_seconds=EXTRA_NEGATIVE_SECONDS,
                                   note="10-15s of free motion with no impact during recording"))
    for n, tr in enumerate(plan, 1):
        tr["trial_id"] = trial_name(n)
        tr["split"] = "train"
    assert len(plan) == 156
    return plan


def build_final_eval_plan():
    """New-session held-out set. Never use to tune the model."""
    plan = []
    # 12 already-moving singles, guaranteeing three hard TOP-zone samples.
    for z in ZONES:
        for intensity in INTENSITIES:
            direction = "side_circular" if z.startswith(("left", "right")) else "forward_back"
            plan.append(make_trial("single_swinging", "already_swinging_" + direction,
                                   zone1=z, intensity=intensity, swing_direction=direction,
                                   cue_offsets_s=[SWINGING_PREHIT_CUE_S]))
    # Six fresh pairs in both intensity orders, one fast and one delayed by pair.
    for i, (z1, z2) in enumerate(EXTRA_MIXED_PAIRS[:6]):
        for intensities in (("soft", "hard"), ("hard", "soft")):
            gap = FAST_DOUBLE_GAP_S if i % 2 else SLOW_DOUBLE_GAP_S
            plan.append(make_trial("mixed_double", "still_then_swinging", z1, z2, "mixed",
                                   strike_zones=[z1, z2], strike_intensities=list(intensities),
                                   cue_offsets_s=[FIRST_CUE_GUI_S, round(FIRST_CUE_GUI_S + gap, 2)]))
    # Four distinct zone patterns x two intensity patterns = eight four-punch trials.
    for i, zones in enumerate(EXTRA_FOUR_SEQUENCES[:4]):
        for strengths in EXTRA_FOUR_PATTERNS[:2]:
            offsets = [0.8, 1.45, 3.15, 3.9] if i % 2 == 0 else [0.8, 2.5, 3.05, 3.85]
            plan.append(make_trial("quad", "still_then_four_moving", zones[0], zones[1], "mixed",
                                   zone_3=zones[2], zone_4=zones[3], strike_zones=list(zones),
                                   strike_intensities=list(strengths), cue_offsets_s=offsets,
                                   minimum_record_seconds=8.0))
    for kind in ("swing_forward_back_strong", "swing_side_to_side_strong",
                 "swing_circular_twist", "swing_decelerating_or_reversing"):
        plan.append(make_trial("negative", kind, kind=kind,
                               minimum_record_seconds=EXTRA_NEGATIVE_SECONDS))
    for n, tr in enumerate(plan, 1):
        tr["trial_id"] = trial_name(n)
        tr["split"] = "final_test"
    assert len(plan) == 36
    return plan


def plan_summary(plan):
    return {
        "trials": len(plan),
        "single": sum(p["planned_punches"] == 1 for p in plan),
        "double": sum(p["planned_punches"] == 2 for p in plan),
        "quadruple": sum(p["planned_punches"] == 4 for p in plan),
        "negative": sum(p["planned_punches"] == 0 for p in plan),
        "punches": sum(p["planned_punches"] for p in plan),
        "splits": dict(Counter(p["split"] for p in plan)),
    }


def short_description(tr):
    if tr["phase"] == "negative":
        return f"NO PUNCH / {tr['negative_kind'].replace('_', ' ')}"
    hits = " → ".join(f"{z} ({strength})" for z, strength in
                      zip(strike_zones(tr), strike_intensities(tr)))
    return f"{tr['phase'].upper()} / {hits} / {tr['condition']}"


def instructions(tr):
    if tr["phase"] == "negative":
        if tr["negative_kind"] == "stationary":
            return "Bag fully still. Do NOT hit or touch it during recording."
        if "twist" in tr["negative_kind"]:
            return "Start circular/twisting motion before recording; release. No punches or contact during capture."
        if tr["negative_kind"] == "swing_decelerating_or_reversing":
            return "Swing bag before recording; include gradual slowing/turnaround with NO contact."
        axis = "FORWARD/BACK" if "forward_back" in tr["negative_kind"] else "SIDE/TO-SIDE"
        strength = "GENTLY" if "gentle" in tr["negative_kind"] else "STRONGLY but SAFELY"
        return f"Start bag moving {axis}, {strength}, just before START. Release and do NOT touch it."
    if tr["phase"] == "single_steady":
        return "Keep bag STEADY through impact and after. Have support safely clear of strike path."
    if tr["phase"] == "single_release":
        return "Bag still before impact; NO RESTRAINT at strike. Let it swing afterward."
    if tr["phase"] == "single_swinging":
        return ("First make the bag swing " + tr.get("swing_direction", "as indicated").replace("_", " ") +
                ". When it is already swinging, press ENTER; punch at the cue. No contact before cue.")
    if tr["phase"] == "mixed_double":
        return ("Start STILL. Punch twice at the shown intensities; " +
                f"timing: {tr.get('timing_pattern', 'specified')} gap, then keep recording 2s.")
    if tr["phase"] == "quad":
        return "Start STILL. Punch 4 times at the shown zones/intensities and cues; leave the displayed pauses."
    return ("Start with the bag STILL. Hit the FIRST location on cue 1, "
            "then the SECOND location ~1.1s later while bag is MOVING; same intensity both.")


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
    actual_seconds = max(0.01, end - begin)
    for i, sensor in enumerate(GEO_NAMES, 1):
        if result_summary[f"g{i}_samples"] < actual_seconds*GEO_HZ*0.80:
            warnings.append(f"G{i} sample coverage <80%")
        if result_summary[f"g{i}_clip_pct"] > CLIP_WARNING_PCT:
            warnings.append(f"G{i} ADC near rail ({result_summary[f'g{i}_clip_pct']:.2f}%)")
        if result_summary[f"g{i}_sync_fraction"] < 0.90:
            warnings.append(f"G{i} timestamp RX fallback")
    if result_summary["imu_samples"] < actual_seconds*IMU_HZ*0.80:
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
        self.imu_motion = deque(maxlen=1200)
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
            while self.recent and rx - self.recent[0]["rx_pi_s"] > MAX_RECORD_SECONDS + 8.0:
                self.recent.popleft()
            self.last_seen[name] = rx
            if name == IMU_NAME:
                try:
                    samples = payload["samples"]
                    if samples:
                        last_local = float(samples[-1][0])
                        for a in samples:
                            if len(a) >= 7:
                                values = [float(v) for v in a[:7]]
                                if all(math.isfinite(v) for v in values):
                                    st = rx + (values[0] - last_local) / 1e6
                                    self.imu_motion.append((st, *values[1:7]))
                except (TypeError, ValueError, KeyError, IndexError):
                    pass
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

    def stillness(self):
        """IMU stationary evidence from recent raw samples (not network packet arrival).

        Gyro magnitude and per-axis acceleration variation are both required.
        A missing/stale IMU never counts as still.
        """
        now = time.monotonic()
        with self.lock:
            recent = [r for r in self.imu_motion if now - STILL_WINDOW_SECONDS <= r[0] <= now + 0.1]
        if len(recent) < 20 or now - recent[-1][0] > STILL_IMU_MAX_AGE_SECONDS:
            return False, "Waiting for fresh IMU samples"
        accel = [r[1:4] for r in recent]
        gyro = [r[4:7] for r in recent]
        gyro_rms = math.sqrt(sum(sum(x*x for x in p) for p in gyro) / len(gyro))
        means = [sum(a[k] for a in accel) / len(accel) for k in range(3)]
        accel_std = math.sqrt(sum(sum((a[k]-means[k])**2 for k in range(3)) for a in accel) / len(accel))
        passed = gyro_rms <= STILL_GYRO_RMS_MAX and accel_std <= STILL_ACCEL_STD_MAX
        return passed, f"Gyro {gyro_rms:.3f} rad/s | Accel variation {accel_std:.2f} m/s²"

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
        hits = zip(cue_offsets(tr), strike_zones(tr), strike_intensities(tr))
        for i, (cue_rel, zone, strength) in enumerate(hits, 1):
            sleep_until(t0 + cue_rel)
            actual_cue = time.monotonic()
            cue_times.append(actual_cue)
            print(f"\a  PUNCH {i} NOW: {zone.upper()} / {strength.upper()}", flush=True)
    else:
        print("  NO PUNCHES. Keep bag moving freely as instructed.", flush=True)
    duration = max(TRIAL_SECONDS, (cue_offsets(tr)[-1] + MIN_POST_LAST_CUE_S)
                   if tr["planned_punches"] else tr.get("minimum_record_seconds", MIN_NEGATIVE_SECONDS))
    sleep_until(t0 + duration)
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
    zones, strengths = strike_zones(tr), strike_intensities(tr)
    for k in range(min(4, len(zones))):
        if k >= 2:
            row[f"zone_{k+1}"] = zones[k]
        row[f"intensity_{k+1}"] = strengths[k]
    row.update(attempt=attempt, status=status, trial_start_wall_utc=start_wall_utc or stamp_utc(),
               trial_start_pi_s=f"{t0:.6f}", trial_end_pi_s=f"{t1:.6f}",
               cue_1_pi_s=f"{cues[0]:.6f}" if cues else "",
               cue_2_pi_s=f"{cues[1]:.6f}" if len(cues) > 1 else "",
               cue_3_pi_s=f"{cues[2]:.6f}" if len(cues) > 2 else "",
               cue_4_pi_s=f"{cues[3]:.6f}" if len(cues) > 3 else "",
               observed_motion=motion, notes=notes)
    row.update(result)
    types = types or ["unknown"] * tr["planned_punches"]
    row["punch_type_1"] = types[0] if types else "none"
    row["punch_type_2"] = types[1] if len(types) > 1 else "none"
    append_csv(run / "trials.csv", TRIAL_FIELDS, row)
    if status == "accepted":
        for k, cue in enumerate(cues):
            event_state = ("swinging_expected" if tr["phase"] == "single_swinging" or k > 0
                           else "still_expected")
            append_csv(run / "events.csv", EVENT_FIELDS, {
                "trial_id": tr["trial_id"], "attempt": attempt, "event_index": k + 1,
                "split": tr["split"], "phase": tr["phase"],
                "zone": zones[k],
                "intensity": strengths[k], "punch_type": types[k],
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
        prefix = ("trialrun_" if args.trial_run else "pilot_" if args.pilot else
                  "extra_training_" if args.extra_training else "final_eval_" if args.final_eval else "dataset_")
        run = OUTPUT_ROOT / (prefix + datetime.now().strftime("%Y%m%d_%H%M%S"))
        if run.exists():
            raise FileExistsError(run)
        run.mkdir(parents=True)
        plan = (build_trial_run_plan() if args.trial_run else
                build_extra_plan() if args.extra_training else
                build_final_eval_plan() if args.final_eval else
                build_plan(pilot=args.pilot))
        write_json_atomic(run / "trial_plan.json", plan)
        with (run / "trial_plan.csv").open("w", newline="", encoding="utf-8") as f:
            fields = ("trial_id", "phase", "condition", "zone_1", "zone_2", "zone_3", "zone_4",
                      "intensity", "strike_intensities", "strike_zones", "cue_offsets_s", "timing_pattern",
                      "negative_kind", "repetition", "planned_punches", "split")
            writer = csv.DictWriter(f, fieldnames=fields, extrasaction="ignore")
            writer.writeheader()
            writer.writerows({k: p.get(k, "") for k in fields} for p in plan)
        write_json_atomic(run / "protocol.json", {
            "created_utc": stamp_utc(), "plan_seed": RANDOM_SEED,
            "trial_run": bool(args.trial_run),
            "extra_training": bool(args.extra_training),
            "final_eval": bool(args.final_eval),
            "trial_run_note": ("middle_right is a trial-run-only location; not one of the six training zones"
                               if args.trial_run else ""),
            "zones": list(ZONES), "zone_note": "middle=front center, left/right=two side regions",
            "intensities": list(INTENSITIES),
            "geometry_cm": {"g1": [22.86, 0], "g2": [0, 0], "g3": [11.43, 68.58],
                             "imu": [11.43, 78.74]},
            "trial_duration": "manual_space_stop",
            "gui_first_cue_seconds": FIRST_CUE_GUI_S,
            "gui_second_cue_seconds": SECOND_CUE_GUI_S,
            "gui_min_post_last_cue_seconds": MIN_POST_LAST_CUE_S,
            "stillness": {"duration_s": STILL_SECONDS, "gyro_rms_max_rad_s": STILL_GYRO_RMS_MAX,
                          "accel_std_max_m_s2": STILL_ACCEL_STD_MAX},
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



# ============================= TK GUI ==============================

def group_key(tr):
    return (tr["phase"], tr["zone_1"], tr["zone_2"], tr["intensity"], tr["negative_kind"],
            tr.get("condition", ""), tuple(strike_zones(tr)), tuple(strike_intensities(tr)),
            tr.get("timing_pattern", ""))


def nice_zone(value):
    return value.replace("_", " ").title() if value else "None"


def phase_type(tr):
    return {"single_steady": "STILL", "single_release": "SWING",
            "single_swinging": "ALREADY SWINGING", "double": "DOUBLE",
            "mixed_double": "MIXED DOUBLE", "quad": "FOUR PUNCHES",
            "negative": "NO PUNCH"}[tr["phase"]]


def requires_rest_after(tr):
    return tr["phase"] in ("single_release", "single_swinging", "double", "mixed_double", "quad") or (
        tr["phase"] == "negative" and tr["negative_kind"] != "stationary")


class BagDatasetGUI:
    CREAM = "#F7F4ED"
    DARK = "#1F3440"
    SECONDARY = "#53646B"
    TEAL = "#087F83"
    RED = "#AD4642"

    def __init__(self, root, run, plan, stream, args):
        import tkinter as tk
        from tkinter import ttk
        import queue

        self.tk = tk
        self.ttk = ttk
        self.jobs = queue.SimpleQueue()
        self.root = root
        self.run = run
        self.plan = plan
        self.stream = stream
        self.args = args
        self.selected = [tr for tr in plan if args.block == "all" or tr["phase"] == args.block]
        self.rows = read_rows(run / "trials.csv")
        self.accepted = {r["trial_id"] for r in self.rows if r["status"] == "accepted"}
        self.group_totals = Counter(group_key(t) for t in plan)
        self.phase = "WAIT_SETUP"
        self.tr = None
        self.last_tr = None
        self.t0 = None
        self.t1 = None
        self.cues = []
        self.start_wall = ""
        self.cue_index = 0
        self.cue_plan = []
        self.current_attempt = 1
        self.record_started = 0
        self.last_space_at = -1e9
        self.still_since = None
        self.gate_from = None
        self.gate_details = ""
        self.stop_requires_still = False
        self.countdown_end = 0
        self.countdown_last_number = None
        self.work_started = False
        self.needs_review = None
        self.warning_reason = ""
        self.paused = False
        self.closed = False
        self.recent_message = ""
        self.move_next()

        root.title("Smart Bag | Guided Dataset Collection")
        root.configure(bg=self.CREAM)
        root.geometry("1120x825")
        root.minsize(850, 690)
        root.bind_all("<space>", self.space)
        root.bind_all("<Return>", self.enter)
        root.bind_all("<p>", self.pause)
        root.bind_all("<P>", self.pause)
        root.bind_all("<r>", self.retry)
        root.bind_all("<R>", self.retry)
        root.protocol("WM_DELETE_WINDOW", self.close)

        top = tk.Frame(root, bg=self.CREAM, padx=28, pady=18)
        top.pack(fill="x")
        tk.Label(top, text="SMART BAG  /  DATA COLLECTION",
                 font=("DejaVu Sans", 17, "bold"), bg=self.CREAM,
                 fg=self.DARK).pack(side="left")
        self.total_label = tk.Label(top, text="TOTAL 0 / 296", font=("DejaVu Sans", 21, "bold"),
                                    fg=self.TEAL, bg=self.CREAM)
        self.total_label.pack(side="right")
        self.progress = ttk.Progressbar(root, orient="horizontal", length=900, mode="determinate")
        self.progress.pack(fill="x", padx=32)

        content = tk.Frame(root, bg=self.CREAM, padx=45, pady=20)
        content.pack(fill="both", expand=True)

        self.type_label = tk.Label(content, text="TYPE: STILL", font=("DejaVu Sans", 34, "bold"),
                                   fg=self.TEAL, bg=self.CREAM, anchor="w")
        self.type_label.pack(fill="x", pady=(0, 13))
        self.punch1_label = tk.Label(content, text="PUNCH 1: Middle Top",
                                     font=("DejaVu Sans", 25), fg=self.DARK,
                                     bg=self.CREAM, anchor="w")
        self.punch1_label.pack(fill="x", pady=7)
        self.punch2_label = tk.Label(content, text="PUNCH 2: None",
                                     font=("DejaVu Sans", 25), fg=self.DARK,
                                     bg=self.CREAM, anchor="w")
        self.punch2_label.pack(fill="x", pady=7)
        self.punch3_label = tk.Label(content, text="", font=("DejaVu Sans", 22),
                                     fg=self.DARK, bg=self.CREAM, anchor="w")
        self.punch4_label = tk.Label(content, text="", font=("DejaVu Sans", 22),
                                     fg=self.DARK, bg=self.CREAM, anchor="w")
        self.intensity_label = tk.Label(content, text="INTENSITY: Soft",
                                       font=("DejaVu Sans", 25), fg=self.DARK,
                                       bg=self.CREAM, anchor="w")
        self.intensity_label.pack(fill="x", pady=7)
        self.group_label = tk.Label(content, text="COMPLETED: 0 / 3",
                                   font=("DejaVu Sans", 26, "bold"), fg=self.TEAL,
                                   bg=self.CREAM, anchor="w")
        self.group_label.pack(fill="x", pady=(12, 9))

        self.detail_label = tk.Label(content, text="", font=("DejaVu Sans", 15),
                                     fg=self.SECONDARY, bg=self.CREAM, wraplength=980,
                                     justify="left", anchor="w")
        self.detail_label.pack(fill="x", pady=(0, 17))

        self.status_label = tk.Label(content, text="SETUP", font=("DejaVu Sans", 23, "bold"),
                                     fg=self.DARK, bg=self.CREAM, anchor="w")
        self.status_label.pack(fill="x", pady=(3, 12))
        self.substatus_label = tk.Label(content, text="", font=("DejaVu Sans", 14),
                                        fg=self.SECONDARY, bg=self.CREAM, wraplength=970,
                                        justify="left", anchor="w")
        self.substatus_label.pack(fill="x", pady=(0, 14))

        buttons = tk.Frame(root, bg=self.CREAM, padx=30, pady=6)
        buttons.pack(fill="x")
        self.action_button = tk.Button(buttons, text="BEGIN  [ENTER]", font=("DejaVu Sans", 17, "bold"),
                                       bg=self.TEAL, fg="white", activebackground="#06686B",
                                       activeforeground="white", relief="flat", padx=21, pady=12,
                                       command=self.action)
        self.action_button.pack(side="left", padx=(0, 10))
        self.pause_button = tk.Button(buttons, text="PAUSE  [P]", font=("DejaVu Sans", 14),
                                     bg="#E8E1D5", fg=self.DARK, relief="flat", padx=15, pady=14,
                                     command=self.pause)
        self.pause_button.pack(side="left", padx=(0, 10))
        self.retry_button = tk.Button(buttons, text="RETRY  [R]", font=("DejaVu Sans", 14),
                                     bg="#E8E1D5", fg=self.DARK, relief="flat", padx=15, pady=14,
                                     command=self.retry)
        self.retry_button.pack(side="left", padx=(0, 10))
        self.quit_button = tk.Button(buttons, text="SAVE & EXIT", font=("DejaVu Sans", 14),
                                    bg="#E8E1D5", fg=self.DARK, relief="flat", padx=15, pady=14,
                                    command=self.close)
        self.quit_button.pack(side="right")

        self.sensor_label = tk.Label(root, text="G1: waiting  |  G2: waiting  |  G3: waiting  |  IMU: waiting",
                                     font=("DejaVu Sans", 12), bg="#E8E1D5", fg=self.SECONDARY,
                                     anchor="center", pady=10)
        self.sensor_label.pack(fill="x", pady=(16, 0))
        self.refresh()
        root.after(100, self.tick)

    def log(self, event, **extra):
        entry = {"event": event, "utc": stamp_utc(), "pi_monotonic_s": time.monotonic(), **extra}
        with (self.run / "operator_actions.jsonl").open("a", encoding="utf-8") as f:
            f.write(json.dumps(entry) + "\n")

    def move_next(self):
        self.tr = next((tr for tr in self.selected if tr["trial_id"] not in self.accepted), None)
        self.current_attempt = (1 + sum(1 for r in self.rows if
                                     self.tr and r["trial_id"] == self.tr["trial_id"]))

    def group_done(self):
        if not self.tr:
            return 0, 0
        k = group_key(self.tr)
        total = self.group_totals[k]
        done = sum(group_key(tr) == k and tr["trial_id"] in self.accepted for tr in self.plan)
        return done, total

    def refresh(self):
        accepted = len(self.accepted)
        self.total_label.config(text=f"TOTAL {accepted} / {len(self.plan)}")
        self.progress.configure(maximum=max(len(self.plan), 1), value=accepted)
        if not self.tr:
            self.type_label.config(text="ALL SELECTED TRIALS COMPLETE")
            self.punch1_label.config(text="")
            self.punch2_label.config(text="")
            self.punch3_label.pack_forget()
            self.punch4_label.pack_forget()
            self.intensity_label.config(text="")
            self.group_label.config(text=f"SAVED: {accepted} / {len(self.plan)}")
            self.detail_label.config(text="Data stored in: " + str(self.run))
        else:
            tr = self.tr
            self.type_label.config(text="TYPE: " + phase_type(tr))
            if tr["phase"] == "negative":
                self.punch1_label.config(text="NO PUNCH CONDITION: " + nice_zone(tr["negative_kind"]))
                self.punch2_label.config(text="PUNCH 2: None")
                self.punch3_label.pack_forget()
                self.punch4_label.pack_forget()
                self.intensity_label.config(text="INTENSITY: None")
            else:
                zones, strengths = strike_zones(tr), strike_intensities(tr)
                self.punch1_label.config(text="PUNCH 1: " + nice_zone(zones[0]) +
                                         "  —  " + strengths[0].upper())
                self.punch2_label.config(text=("PUNCH 2: " + nice_zone(zones[1]) +
                                               "  —  " + strengths[1].upper()) if len(zones) > 1
                                               else "PUNCH 2: None")
                for index, label in ((2, self.punch3_label), (3, self.punch4_label)):
                    if len(zones) > index:
                        label.config(text=f"PUNCH {index+1}: " + nice_zone(zones[index]) +
                                     "  —  " + strengths[index].upper())
                        if not label.winfo_manager():
                            label.pack(fill="x", pady=3, before=self.intensity_label)
                    else:
                        label.pack_forget()
                self.intensity_label.config(text="INTENSITIES: " + " → ".join(s.upper() for s in strengths))
            done, total = self.group_done()
            self.group_label.config(text=f"COMPLETED: {done} / {total}")
            self.detail_label.config(text=instructions(tr))
        # Button presentation
        if self.phase in ("WAIT_SETUP", "READY_NEGATIVE", "READY_SWINGING"):
            self.action_button.config(text="BEGIN  [ENTER]", state="normal")
        elif self.phase == "REVIEW":
            self.action_button.config(text="ACCEPT WARNING  [ENTER]", state="normal")
        elif self.phase == "RECORDING":
            self.action_button.config(text="STOP RECORDING  [SPACE]", state="normal")
        elif self.phase == "PAUSED":
            self.action_button.config(text="RESUME  [ENTER]", state="normal")
        else:
            self.action_button.config(text="RUNNING", state="disabled")
        self.retry_button.config(state="normal" if self.phase == "REVIEW" else "disabled")
        self.pause_button.config(text=("RESUME  [P]" if self.paused else "PAUSE  [P]"),
                                 state="disabled" if self.phase in ("RECORDING", "DRAINING", "EXPORTING", "FINISHED")
                                 else "normal")

    def action(self):
        if self.phase == "RECORDING":
            return self.space()
        if self.phase == "REVIEW":
            return self.accept_review()
        if self.phase == "PAUSED":
            self.paused = False
            self.phase = "WAIT_SETUP"
        if self.phase == "WAIT_SETUP":
            self.log("operator_begin", trial_id=self.tr["trial_id"] if self.tr else "")
            self.prepare_next(force_gate=self.stop_requires_still)
        elif self.phase in ("READY_NEGATIVE", "READY_SWINGING"):
            self.start_recording()

    def enter(self, event=None):
        self.action()

    def space(self, event=None):
        # Space means STOP, never start; exact end is captured before disk/UI work.
        if self.phase != "RECORDING":
            return
        stop = time.monotonic()
        if stop - self.t0 < 0.4:
            return
        self.t1 = stop
        self.last_space_at = stop
        self.stop_requires_still = requires_rest_after(self.tr)
        self.gate_from = stop
        self.still_since = None
        self.phase = "DRAINING"
        self.log("space_stop", trial_id=self.tr["trial_id"], attempt=self.current_attempt,
                 stop_pi_s=stop, start_pi_s=self.t0, cue_times=self.cues)
        self.status_label.config(text="STOPPED — receiving final sensor packets")
        self.substatus_label.config(text="No data after Space will be included; delayed batches are assigned by sample timestamps.")
        self.refresh()

    def pause(self, event=None):
        if self.phase in ("DRAINING", "EXPORTING", "RECORDING", "FINISHED", "REVIEW"):
            return
        if self.phase == "PAUSED":
            self.paused = False
            self.phase = "WAIT_SETUP"
        else:
            self.paused = True
            self.phase = "PAUSED"
        self.refresh()

    def retry(self, event=None):
        if self.phase != "REVIEW":
            return
        self.finalize("rejected")

    def prepare_next(self, force_gate=False):
        if not self.tr:
            self.phase = "FINISHED"
            return
        online, _, _ = self.stream.status()
        missing = [n for n, on in online.items() if not on]
        if missing:
            self.phase = "WAIT_SENSORS"
            self.status_label.config(text="WAITING FOR SENSOR DATA")
            self.substatus_label.config(text="Offline: " + ", ".join(missing))
            return
        if force_gate or (self.tr["phase"] in ("single_release", "single_swinging", "double", "mixed_double", "quad") and self.last_tr is None):
            self.phase = "WAIT_STILL"
            self.still_since = None
            self.status_label.config(text="STOP THE BAG — waiting for 1.0s stillness")
        elif self.tr["phase"] == "negative" and NEGATIVE_MANUAL_START:
            self.phase = "READY_NEGATIVE"
            self.status_label.config(text="PREPARE BAG MOTION, THEN PRESS ENTER")
            self.substatus_label.config(text="Start or release the bag into the named motion, then hit Enter to begin recording; Space ends recording.")
        elif self.tr["phase"] == "single_swinging":
            self.phase = "READY_SWINGING"
            self.status_label.config(text="GET BAG SWINGING, THEN PRESS ENTER")
            self.substatus_label.config(text="You will hear a punch cue ~1.6 seconds after Enter. Do not strike before that cue.")
        else:
            self.start_countdown()
        self.refresh()

    def start_countdown(self):
        self.phase = "COUNTDOWN"
        # Increase countdown when changing strike location or strength.
        changed = self.last_tr is None or group_key(self.last_tr) != group_key(self.tr)
        self.countdown_end = time.monotonic() + (3 if changed else COUNTDOWN_SECONDS)
        self.countdown_last_number = None
        self.status_label.config(text="GET READY")
        self.substatus_label.config(text="Recording starts automatically at zero. Punch only on the visible/audible cue.")
        self.refresh()

    def start_recording(self):
        if not self.tr:
            return
        online, _, _ = self.stream.status()
        if not all(online.values()):
            self.phase = "WAIT_SENSORS"
            self.status_label.config(text="A SENSOR IS OFFLINE — NOT RECORDING")
            return
        self.t0 = time.monotonic()
        self.start_wall = stamp_utc()
        self.cues = []
        self.cue_index = 0
        self.cue_plan = cue_offsets(self.tr)
        self.record_started = self.t0
        self.phase = "RECORDING"
        self.status_label.config(text="RECORDING — press SPACE to STOP")
        self.substatus_label.config(text=("No punches in this trial. Capture motion and stop with SPACE."
                                          if self.tr["phase"] == "negative"
                                          else "Listen for the punch cue(s). Hit once for each cue; press SPACE when finished."))
        self.log("recording_start", trial_id=self.tr["trial_id"], attempt=self.current_attempt,
                 start_pi_s=self.t0)
        print("[RECORD]", self.tr["trial_id"], short_description(self.tr), flush=True)
        try:
            self.root.bell()
        except Exception:
            pass
        self.refresh()

    def cue(self):
        idx = self.cue_index
        target = strike_zones(self.tr)[idx]
        strength = strike_intensities(self.tr)[idx]
        at = time.monotonic()
        self.cues.append(at)
        self.cue_index += 1
        msg = f"PUNCH {idx + 1} NOW — {nice_zone(target).upper()} — {strength.upper()}"
        self.status_label.config(text=msg)
        self.substatus_label.config(text="Press SPACE after the sequence finishes and you want to end this recording.")
        self.log("punch_cue", trial_id=self.tr["trial_id"], event_index=idx+1,
                 cue_pi_s=at, zone=target)
        print("\a", msg, "(approximate cue, not confirmed contact time)", flush=True)
        try:
            self.root.bell()
        except Exception:
            pass

    def start_export(self):
        self.phase = "EXPORTING"
        trial_id, attempt, t0, t1 = self.tr["trial_id"], self.current_attempt, self.t0, self.t1
        self.status_label.config(text="SAVING SENSOR DATA")
        self.substatus_label.config(text="Aligning the four streams using UDP clock measurements and clipping to the Space timestamp.")
        self.refresh()
        def worker():
            try:
                records = self.stream.snapshot(t0, t1)
                result = export_trial_data(self.run, trial_id, attempt, records, t0, t1)
                self.jobs.put(("result", result))
            except Exception as err:
                self.jobs.put(("error", str(err)))
        threading.Thread(target=worker, daemon=True).start()

    def handle_result(self, result):
        warnings = result.get("quality_warning", "")
        duration = self.t1-self.t0
        minimum = self.tr.get("minimum_record_seconds") or (
            MIN_NEGATIVE_SECONDS if self.tr["phase"] == "negative" else
            max(MIN_RECORD_SECONDS, self.cue_plan[-1] + MIN_POST_LAST_CUE_S))
        if duration < minimum:
            warnings = (warnings + "; " if warnings else "") + (
                f"Recording too short ({duration:.1f}s; aim for ≥{minimum:.1f}s)")
        if self.tr["phase"] != "negative" and len(self.cues) != self.tr["planned_punches"]:
            warnings = (warnings + "; " if warnings else "") + "Missing punch cues"
        result["quality_warning"] = warnings
        self.needs_review = result
        if warnings:
            self.phase = "REVIEW"
            self.still_since = None  # never credit unchecked motion during operator review
            self.warning_reason = warnings
            self.status_label.config(text="QUALITY CHECK — REVIEW THIS TRIAL")
            self.substatus_label.config(text=warnings + ". Press R to retry, or Enter to accept with warnings.")
            self.refresh()
            return
        self.finalize("accepted")

    def accept_review(self):
        if self.phase == "REVIEW":
            if not self.needs_review or not self.needs_review.get("data_dir"):
                self.substatus_label.config(text="Cannot accept: export failed. Retry this trial; raw archive is preserved.")
                return
            self.finalize("accepted")

    def finalize(self, status):
        tr, attempt = self.tr, self.current_attempt
        result = self.needs_review or {}
        row = record_metadata(self.run, tr, attempt, self.t0, self.t1, self.cues, result,
                              status=status, types=["unknown"]*tr["planned_punches"],
                              motion=(tr["condition"] if tr["phase"] != "negative" else tr["negative_kind"]),
                              notes=("Space-ended GUI recording; review flags: " + result.get("quality_warning", "")),
                              start_wall_utc=self.start_wall)
        self.rows.append(row)
        self.log("trial_saved", trial_id=tr["trial_id"], attempt=attempt,
                 status=status, warning=result.get("quality_warning", ""))
        self.last_tr = tr
        self.needs_review = None
        if status == "accepted":
            self.accepted.add(tr["trial_id"])
            print("[SAVED]", tr["trial_id"], result.get("data_dir", ""), flush=True)
            if len(self.accepted) % 10 == 0 and SYNC_CSV.exists():
                try:
                    shutil.copy2(SYNC_CSV, self.run / "timesync_snapshot.csv")
                except OSError:
                    pass
        self.move_next()
        if self.tr is None:
            self.phase = "FINISHED"
            self.status_label.config(text="COMPLETE — all selected trials saved")
            self.substatus_label.config(text="Use SAVE & EXIT to finish archiving. Original MQTT packets are preserved.")
            self.refresh()
            if self.args.trial_run:
                self.root.after(400, self.show_trial_run_results)
            return
        if status == "rejected":
            # Repeat the exact same trial after verifying the bag is stopped.
            self.prepare_next(force_gate=requires_rest_after(tr))
            return
        # Preserve strict one-second stillness between moving trials.
        if requires_rest_after(tr):
            self.phase = "WAIT_STILL"
            self.status_label.config(text="STOP SWINGING — waiting for IMU stillness")
            self.substatus_label.config(text="A full 1.0-second continuous stillness interval is required before the next recording.")
            self.refresh()
        else:
            self.after_stillness()

    def after_stillness(self):
        self.still_since = None
        if self.paused:
            self.phase = "PAUSED"
            self.refresh()
            return
        if self.last_tr and self.tr and self.last_tr["phase"] != self.tr["phase"]:
            self.phase = "WAIT_SETUP"
            self.status_label.config(text="CHANGE BAG SETUP — press ENTER when ready")
            if self.tr["phase"] == "single_release":
                self.substatus_label.config(text="Remove the restraint. Start with the bag STILL; let it swing after the punch.")
            else:
                self.substatus_label.config(text="New experiment block. Check setup, then press ENTER.")
        elif self.tr["phase"] == "negative" and NEGATIVE_MANUAL_START:
            self.phase = "READY_NEGATIVE"
            self.status_label.config(text="PREPARE NO-PUNCH CONDITION — press ENTER")
            self.substatus_label.config(text="Create the specified motion, release the bag, then press ENTER and record the free swing.")
        elif self.tr["phase"] == "single_swinging":
            self.phase = "READY_SWINGING"
            self.status_label.config(text="START BAG SWINGING — press ENTER when moving")
            self.substatus_label.config(text="Recording must include swinging BEFORE the single punch. Hit on the audio cue.")
        else:
            self.start_countdown()
        self.refresh()

    def tick(self):
        if self.closed:
            return
        now = time.monotonic()
        online, _, bad = self.stream.status()
        self.sensor_label.config(text=("   |   ".join(
            f"{label}: {'ONLINE' if online[name] else 'OFFLINE'}"
            for label, name in zip(("G1", "G2", "G3", "IMU"), ALL_NAMES)) +
            f"     |     Malformed packets: {bad}"))

        # Monitor stationary conditions during the MQTT drain period as well as after.
        if self.phase in ("DRAINING", "EXPORTING", "WAIT_STILL") and self.stop_requires_still:
            is_still, details = self.stream.stillness()
            self.gate_details = details
            if is_still and now >= self.gate_from + 0.1:
                if self.still_since is None:
                    self.still_since = now
            else:
                self.still_since = None
            still_elapsed = (now-self.still_since) if self.still_since else 0
            if self.phase == "WAIT_STILL":
                self.status_label.config(text=f"STOP SWINGING — STILL {min(1.0, still_elapsed):.1f} / 1.0 s")
                self.substatus_label.config(text=details + ". Stand clear until the countdown begins.")
                if still_elapsed >= STILL_SECONDS:
                    self.stop_requires_still = False
                    self.after_stillness()

        if self.phase == "WAIT_STILL" and not self.stop_requires_still:
            # First startup: require one second of stillness as well.
            is_still, details = self.stream.stillness()
            if is_still:
                if self.still_since is None:
                    self.still_since = now
            else:
                self.still_since = None
            still_elapsed = now-self.still_since if self.still_since else 0
            self.status_label.config(text=f"BAG STILLNESS {min(1.0, still_elapsed):.1f} / 1.0 s")
            self.substatus_label.config(text=details)
            if still_elapsed >= STILL_SECONDS:
                self.after_stillness()

        if self.phase == "WAIT_SENSORS" and all(online.values()):
            self.phase = "WAIT_SETUP"
            self.status_label.config(text="SENSORS ONLINE — press ENTER to begin")
            self.refresh()

        if self.phase == "COUNTDOWN":
            remaining = max(0, math.ceil(self.countdown_end-now))
            if remaining != self.countdown_last_number:
                self.countdown_last_number = remaining
                self.status_label.config(text=f"RECORDING STARTS IN {remaining}")
                if remaining > 0:
                    try:
                        self.root.bell()
                    except Exception:
                        pass
            if now >= self.countdown_end:
                self.start_recording()

        elif self.phase == "RECORDING":
            elapsed = now-self.t0
            if elapsed >= MAX_RECORD_SECONDS:
                self.space()
                return self.root.after(100, self.tick)
            while self.cue_index < len(self.cue_plan) and elapsed >= self.cue_plan[self.cue_index]:
                self.cue()
            if self.cue_index == len(self.cue_plan):
                if not self.cue_plan or elapsed > self.cue_plan[-1]+0.45:
                    self.status_label.config(text=f"RECORDING  {elapsed:.1f}s — SPACE TO STOP")

        elif self.phase == "DRAINING" and now-self.t1 >= PACKET_DRAIN_SECONDS:
            self.start_export()

        try:
            while True:
                kind, value = self.jobs.get_nowait()
                if kind == "result":
                    self.handle_result(value)
                else:
                    self.phase = "REVIEW"
                    self.needs_review = {"quality_warning": "Export error: " + value}
                    self.status_label.config(text="EXPORT ERROR")
                    self.substatus_label.config(text=value + "; press R to retry. Raw packet archive preserved.")
                    self.refresh()
        except __import__('queue').Empty:
            pass
        self.root.after(100, self.tick)

    def show_trial_run_results(self):
        """Plot actual saved CSV data in a new GUI window after three accepts."""
        if not self.args.trial_run or self.closed:
            return
        try:
            import matplotlib
            matplotlib.use("TkAgg")
            from matplotlib.backends.backend_tkagg import FigureCanvasTkAgg, NavigationToolbar2Tk
            from tkinter import messagebox
            fig, files, stats = make_trial_run_figure(self.run)
            popup = self.tk.Toplevel(self.root)
            popup.title("Trial run — recorded sensor data")
            popup.geometry("1320x900")
            container = self.tk.Frame(popup)
            container.pack(fill="both", expand=True)
            canvas = FigureCanvasTkAgg(fig, master=container)
            canvas.draw()
            canvas.get_tk_widget().pack(fill="both", expand=True)
            bar = NavigationToolbar2Tk(canvas, container, pack_toolbar=False)
            bar.update()
            bar.pack(side="bottom", fill="x")
            self.status_label.config(text="TRIAL RUN COMPLETE — GRAPHS OPEN")
            self.substatus_label.config(text="Saved plots: " + ", ".join(f.name for f in files))
            print("[TRIAL RUN] Results:", *(str(f) for f in files), sep="\n    ", flush=True)
            print(stats, flush=True)
        except Exception as exc:
            self.status_label.config(text="TRIAL RUN COMPLETE — PLOTTING ERROR")
            self.substatus_label.config(text=f"Raw CSVs were saved; unable to open plots: {exc}")
            print("[TRIAL RUN] Plot failed:", repr(exc), flush=True)


    def close(self):
        if self.closed:
            return
        from tkinter import messagebox
        if self.phase in ("RECORDING", "DRAINING", "EXPORTING"):
            if not messagebox.askyesno("Stop collection?", "The active trial will not be accepted. Completed trials remain saved. Exit now?"):
                return
        self.closed = True
        self.log("gui_exit", completed=len(self.accepted), total=len(self.plan))
        try:
            self.stream.close()
        finally:
            if SYNC_CSV.exists():
                try:
                    shutil.copy2(SYNC_CSV, self.run / "timesync_snapshot.csv")
                except OSError:
                    pass
            print("[EXIT] Session saved in", self.run, flush=True)
            self.root.destroy()


def _load_numeric_csv(path, x_name, y_name):
    x, y = [], []
    if not path.is_file():
        return x, y
    with path.open(newline="", encoding="utf-8") as f:
        for row in csv.DictReader(f):
            try:
                a = float(row[x_name]); b = float(row[y_name])
            except (ValueError, TypeError, KeyError):
                continue
            if math.isfinite(a) and math.isfinite(b):
                x.append(a); y.append(b)
    return x, y


def _load_imu_metrics(path):
    t, acc, gyro = [], [], []
    if not path.is_file():
        return t, acc, gyro
    with path.open(newline="", encoding="utf-8") as f:
        for row in csv.DictReader(f):
            try:
                nums = [float(row[k]) for k in ("trial_time_s", "ax_m_s2", "ay_m_s2", "az_m_s2",
                                                      "gx_rad_s", "gy_rad_s", "gz_rad_s")]
            except (ValueError, TypeError, KeyError):
                continue
            if not all(math.isfinite(x) for x in nums):
                continue
            t.append(nums[0]); acc.append(math.sqrt(sum(x*x for x in nums[1:4])) - 9.81)
            gyro.append(math.sqrt(sum(x*x for x in nums[4:7])))
    return t, acc, gyro


def make_trial_run_figure(run):
    """Save and return overview of REAL CSVs: 3 columns, geophones + IMU.

    No generated/smoothed sensor data; only subtract each geophone's baseline
    median to make different sensor DC offsets visually comparable.
    """
    import matplotlib.pyplot as plt
    import matplotlib.ticker as mticker
    from matplotlib.lines import Line2D
    rows = [r for r in read_rows(run / "trials.csv") if r.get("status") == "accepted"]
    latest = {r["trial_id"]: r for r in rows}
    plan = json.loads((run / "trial_plan.json").read_text())
    fig, ax = plt.subplots(3, 3, figsize=(17, 10), sharex="col", layout="constrained")
    fig.patch.set_facecolor("white")
    linecolors = ("#0B7091", "#D98B28", "#7D55B5")
    labels = ("Geophone 1", "Geophone 2", "Geophone 3")
    stats = []
    for j, tr in enumerate(plan):
        tid = tr["trial_id"]
        row = latest.get(tid)
        title = {"single_steady": "1 — STILL: Middle Top",
                 "single_release": "2 — SWING: Middle Top",
                 "double": "3 — DOUBLE: Middle Top → Middle Right"}[tr["phase"]]
        ax[0, j].set_title(title, fontsize=12, fontweight="bold")
        if not row:
            for i in range(3):
                ax[i, j].text(0.5, 0.5, "No accepted recording", ha="center", va="center",
                               transform=ax[i,j].transAxes)
            continue
        d = run / row["data_dir"]
        for idx, (name, color) in enumerate(zip(("g1", "g2", "g3"), linecolors)):
            times, values = _load_numeric_csv(d / (name + ".csv"), "trial_time_s", "adc_raw")
            if not values:
                continue
            baseline_values = [v for t,v in zip(times, values) if t < 0.4]
            offset = statistics.median(baseline_values or values[:min(100,len(values))])
            ax[0, j].plot(times, [v-offset for v in values], color=color, linewidth=0.8,
                           alpha=0.83, label=labels[idx])
        t, accel, gyro = _load_imu_metrics(d / "imu.csv")
        if t:
            ax[1,j].plot(t, accel, color="#268A7A", lw=1.1)
            ax[2,j].plot(t, gyro, color="#CB5E42", lw=1.1)
        duration = float(row.get("trial_end_pi_s",0)) - float(row.get("trial_start_pi_s",0))
        for i in range(3):
            ax[i,j].set_xlim(0,max(0.1,duration))
            ax[i,j].grid(True, alpha=0.2)
            ax[i,j].set_facecolor("white")
        for cue in ("cue_1_pi_s", "cue_2_pi_s"):
            try:
                relative = float(row[cue]) - float(row["trial_start_pi_s"])
            except (ValueError, TypeError, KeyError):
                continue
            for i in range(3):
                ax[i,j].axvline(relative, lw=1.0, ls="--", color="#555", alpha=0.55)
        stat = f"{tid}: {row.get('g1_samples', '?')}/{row.get('g2_samples', '?')}/{row.get('g3_samples', '?')} geophone samples, {row.get('imu_samples', '?')} IMU samples"
        stat += ("; WARNING: " + row["quality_warning"]) if row.get("quality_warning") else ""
        stats.append(stat)
        ax[2,j].set_xlabel("Time since recording start (s)")
    ax[0,0].set_ylabel("Geophone ΔADC")
    ax[1,0].set_ylabel("IMU |acceleration| − 9.81 (m/s²)")
    ax[2,0].set_ylabel("IMU gyro magnitude (rad/s)")
    fig.legend(handles=[Line2D([0],[0],color=c,label=l) for c,l in zip(linecolors,labels)],
               loc="upper center", ncol=3, bbox_to_anchor=(0.5,1.02), frameon=False)
    fig.suptitle("Three-trial run — actual recorded signals (dashed lines = punch cues, not verified impacts)",
                 y=1.06, fontsize=15)
    output_png = run / "trial_run_overview.png"
    output_svg = run / "trial_run_overview.svg"
    fig.savefig(output_png, dpi=160, bbox_inches="tight", facecolor="white")
    fig.savefig(output_svg, bbox_inches="tight", facecolor="white")
    (run / "trial_run_data_summary.txt").write_text("\n".join(stats) + "\n", encoding="utf-8")
    return fig, [output_png, output_svg, run / "trial_run_data_summary.txt"], "\n".join(stats)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--dry-run", action="store_true", help="Show planned counts and order, without GUI/MQTT")
    parser.add_argument("--pilot", action="store_true", help="Separate 10-trial equipment pilot")
    parser.add_argument("--trial-run", action="store_true",
                        help="Three live trials (still, swing, double), then show data graphs")
    parser.add_argument("--extra-training", action="store_true",
                        help="156 additional training trials including 36 steady redos, mixed-intensity doubles, 4-hit sequences and moving negatives")
    parser.add_argument("--final-eval", action="store_true",
                        help="36 separate-day held-out trials, never mix into model training")
    parser.add_argument("--resume", type=Path, help="Resume an existing dataset directory")
    parser.add_argument("--block", default="all",
                        choices=("all", "negative", "single_steady", "single_release", "single_swinging",
                                 "double", "mixed_double", "quad"),
                        help="Only record one selected experiment block")
    args = parser.parse_args()
    if sum(bool(x) for x in (args.resume, args.pilot, args.trial_run,
                             args.extra_training, args.final_eval)) > 1:
        parser.error("Choose only one of --trial-run, --pilot, --extra-training, --final-eval and --resume")
    if args.trial_run and args.block != "all":
        parser.error("--trial-run is a fixed 3-trial sequence; do not combine with --block")
    if args.dry_run:
        plan = (build_trial_run_plan() if args.trial_run else
                build_extra_plan() if args.extra_training else
                build_final_eval_plan() if args.final_eval else
                build_plan(pilot=args.pilot))
        print(json.dumps(plan_summary(plan), indent=2))
        print("First eight conditions:")
        for p in plan[:8]:
            print(p["trial_id"], short_description(p), "train/test:", p["split"])
        print("All steady trials grouped first:", [p["phase"] for p in plan[:36]] == ["single_steady"]*36
              if not (args.pilot or args.trial_run or args.final_eval) else "special mode")
        return
    try:
        import tkinter as tk
    except ImportError as exc:
        raise SystemExit("Tkinter is unavailable. On Raspberry Pi: sudo apt install python3-tk") from exc
    if not __import__('os').environ.get('DISPLAY'):
        raise SystemExit("No GUI display available. Run from a desktop terminal in Raspberry Pi Connect, "
                         "or use X11 forwarding. --dry-run works over ordinary SSH.")
    run, plan = session_setup(args)
    stream = None
    try:
        stream = StreamCollector(run)
        root = tk.Tk()
        app = BagDatasetGUI(root, run, plan, stream, args)
        print(f"[GUI] {run} | {plan_summary(plan)} | Space stops, Enter begins", flush=True)
        root.mainloop()
    except Exception:
        if stream is not None:
            stream.close()
        raise


if __name__ == '__main__':
    main()
