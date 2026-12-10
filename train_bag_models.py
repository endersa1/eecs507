#!/usr/bin/env python3
"""Train matched offline punch-detection and six-zone localization baselines."""

import argparse
from bisect import bisect_left
from collections import Counter, defaultdict
from dataclasses import asdict, dataclass
import csv
import json
import math
from operator import mul
from pathlib import Path
from statistics import mean, pstdev

from bag_dataset_gui import GEO_HZ, ZONES, read_rows

GEO_CHANNELS = ("g1", "g2", "g3")
IMU_FIELDS = ("ax_m_s2", "ay_m_s2", "az_m_s2", "gx_rad_s", "gy_rad_s", "gz_rad_s")
SCAN_STEP_S = 0.01
ENERGY_WIDTH_S = 0.04
CANDIDATE_GAP_S = 0.60
PRE_CONTEXT_S = 0.25
POST_CONTEXT_S = 0.32
EARLY_RESPONSE_S = 0.08
ONSET_LOOKBACK_S = 0.14
TWIST_TRIM_S = 1.0
L2_PENALTY = 0.025
FIT_ITERATIONS = 260
ACCEL_PEAK_FEATURE = "imu_peak_accel_change"
ACCEL_PEAK_WEIGHTS = (1.0, 2.0, 4.0, 8.0)
VALIDATION_FOLDS = 3
IMPACT_CONTEXT_S = 1.5
CONTEXT_FRACTIONS = (0.0, 0.10, 0.20, 0.30, 0.40, 0.50, 0.60)
TOP_ACCEL_FRACTIONS = (0.45, 0.50, 0.55, 0.60, 0.70, 0.80)


@dataclass
class Trace:
    times: list[float]
    channels: dict[str, list[float]]

    def window(self, channel, begin, end):
        lo = bisect_left(self.times, begin)
        hi = bisect_left(self.times, end)
        return self.channels[channel][lo:hi]


@dataclass
class Candidate:
    peak_time_s: float
    features: dict[str, float]


@dataclass
class Trial:
    trial_id: str
    attempt: int
    split: str
    phase: str
    negative_kind: str
    zones: tuple[str, ...]
    scan_seconds: float
    candidates: list[Candidate]

    def impact_peaks(self):
        # Count comes from the protocol. Candidate times and ranks come from the signals.
        return sorted(self.candidates[:len(self.zones)], key=lambda candidate: candidate.peak_time_s)


def read_trace(path, fields):
    channels = {field: [] for field in fields}
    times = []
    for row in read_rows(path):
        if row["sync_mode"] != "SYNC":
            raise ValueError(f"{path}: samples using reception-time fallback")
        times.append(float(row["trial_time_s"]))
        for field in fields:
            channels[field].append(float(row[field]))
    if len(times) < 2 or any(after <= before for before, after in zip(times, times[1:])):
        raise ValueError(f"{path}: missing samples or nonmonotonic timestamps")
    if any(not math.isfinite(value) for series in [times, *channels.values()] for value in series):
        raise ValueError(f"{path}: nonfinite sensor data")
    return Trace(times, channels)


def rms(values):
    return math.sqrt(mean(value * value for value in values)) if values else 0.0


def read_geophone(path):
    trace = read_trace(path, ("adc_raw",))
    values = trace.channels["adc_raw"]
    # Reset the first difference at missing sample intervals.
    trace.channels["difference"] = [0.0] + [
        value - previous if time - previous_time <= 2.25 / GEO_HZ else 0.0
        for time, previous_time, value, previous in zip(
            trace.times[1:], trace.times, values[1:], values
        )
    ]
    return trace


def imu_motion(trace, begin, end):
    values = [trace.window(field, begin, end) for field in IMU_FIELDS]
    if not values[0]:
        raise ValueError(f"No IMU samples in the window {begin:.3f}–{end:.3f} s")
    means = [mean(axis) for axis in values]
    accel_std = math.sqrt(sum(pstdev(axis) ** 2 for axis in values[:3]))
    gyro_rms = math.sqrt(sum(rms(axis) ** 2 for axis in values[3:]))
    return means, accel_std, gyro_rms


def candidate_features(geophones, imu, onset, peak, *, impact_only=False, accel_peak=False):
    features = {}
    early = []
    response_end = peak + EARLY_RESPONSE_S if impact_only else onset + 0.15
    for name, trace in zip(GEO_CHANNELS, geophones, strict=True):
        attack = math.log1p(rms(trace.window("difference", onset, onset + 0.045)))
        early.append(attack)
        features[f"{name}_attack"] = attack
        features[f"{name}_peak_difference"] = math.log1p(rms(trace.window(
            "difference", peak - ENERGY_WIDTH_S / 2, peak + ENERGY_WIDTH_S / 2
        )))
        response = trace.window("adc_raw", onset, response_end)
        features[f"{name}_response_std"] = math.log1p(pstdev(response) if response else 0)
        if not impact_only:
            decay = trace.window("adc_raw", onset + 0.13, onset + 0.29)
            features[f"{name}_decay_std"] = math.log1p(pstdev(decay) if decay else 0)
    features["g1_g2_attack_log_ratio"] = early[0] - early[1]
    features["g3_g2_attack_log_ratio"] = early[2] - early[1]

    before, pre_acc, pre_gyro = imu_motion(imu, onset - PRE_CONTEXT_S, onset - 0.04)
    imu_response_end = response_end if impact_only else onset + 0.20
    after, hit_acc, hit_gyro = imu_motion(imu, onset + 0.02, imu_response_end)
    features.update({
        "imu_pre_accel_std": math.log1p(pre_acc),
        "imu_pre_gyro_rms": math.log1p(pre_gyro),
        "imu_response_accel_std": math.log1p(hit_acc),
        "imu_response_gyro_rms": math.log1p(hit_gyro),
    })
    for field, a, b in zip(IMU_FIELDS, before, after, strict=True):
        features[f"imu_{field}_delta"] = b - a
    if accel_peak:
        axes = [imu.window(field, onset - 0.01, peak + EARLY_RESPONSE_S) for field in IMU_FIELDS[:3]]
        maximum = max(math.dist(sample, before[:3]) for sample in zip(*axes, strict=True))
        features[ACCEL_PEAK_FEATURE] = math.log1p(maximum)
    return features


def find_candidates(geophones, imu, duration, *, impact_only=False, cropped=False, accel_peak=False):
    # Bound the scan by common sensor coverage and the requested context windows.
    traces = (*geophones, imu)
    start = max(trace.times[0] for trace in traces) + PRE_CONTEXT_S + ONSET_LOOKBACK_S
    post_context = EARLY_RESPONSE_S if cropped and impact_only else POST_CONTEXT_S
    stop = min(duration, *(trace.times[-1] for trace in traces)) - post_context
    centers = [start + index * SCAN_STEP_S
               for index in range(max(0, int((stop - start) / SCAN_STEP_S) + 1))]
    energies = [
        math.hypot(*(rms(trace.window(
            "difference", center - ENERGY_WIDTH_S / 2, center + ENERGY_WIDTH_S / 2
        )) for trace in geophones))
        for center in centers
    ]
    peaks = []
    for index in sorted(range(len(centers)), key=energies.__getitem__, reverse=True):
        if all(abs(centers[index] - centers[other]) >= CANDIDATE_GAP_S for other in peaks):
            peaks.append(index)
    candidates = []
    for peak in peaks:
        onset = peak
        threshold = max(3.0, 0.07 * energies[peak])
        while (onset > 0
               and centers[peak] - centers[onset - 1] <= ONSET_LOOKBACK_S
               and energies[onset - 1] > threshold):
            onset -= 1
        candidate_time = centers[onset]
        features = candidate_features(
            geophones, imu, candidate_time, centers[peak], impact_only=impact_only, accel_peak=accel_peak
        )
        candidates.append(Candidate(centers[peak], features))
    return candidates, max(0.0, stop - start)


def read_accepted_trials(dataset):
    accepted = [row for row in read_rows(dataset / "trials.csv") if row["status"] == "accepted"]
    by_id = {row["trial_id"]: row for row in accepted}
    if len(by_id) != len(accepted) or not accepted:
        raise ValueError("Expected exactly one accepted attempt per recorded trial")
    exclusion_path = dataset / "trial_exclusions.json"
    if not exclusion_path.exists():
        return accepted, []

    entries = json.loads(exclusion_path.read_text(encoding="utf-8"))["trials"]
    exclusions = {entry["trial_id"]: entry["reason"] for entry in entries}
    if (len(exclusions) != len(entries) or exclusions.keys() - by_id.keys()
            or any(not isinstance(reason, str) or not reason.strip() for reason in exclusions.values())):
        raise ValueError(f"{exclusion_path}: expected unique accepted trial IDs and reasons")
    excluded = [{"trial_id": key, "attempt": int(by_id[key]["attempt"]),
                 "split": by_id[key]["split"], "reason": reason}
                for key, reason in exclusions.items()]
    return [row for row in accepted if row["trial_id"] not in exclusions], excluded


def read_trial_copies(dataset, originals, copy_dir, label, excluded_ids):
    manifest = json.loads((copy_dir / "manifest.json").read_text(encoding="utf-8"))
    entries = [row for row in manifest["trials"] if row["trial_id"] not in excluded_ids]
    copies = {row["trial_id"]: row for row in entries}
    originals = {row["trial_id"]: row for row in originals}
    if (manifest["label"] != label or manifest["source_dataset"] != dataset.name
            or copies.keys() != originals.keys() or len(copies) != len(entries)):
        raise ValueError(f"{copy_dir}: expected one {label} copy per matching accepted trial")
    for trial_id, row in originals.items():
        copy = copies[trial_id]
        if (copy["attempt"], copy["split"], copy["data_dir"]) != (
            int(row["attempt"]), row["split"], row["data_dir"]
        ):
            raise ValueError(f"{trial_id}: clean copy does not match its accepted attempt and split")
    return copies


def load_trials(dataset, *, exclude_twist=False, held_steady_clean=None, twist_clean=None,
                impact_only=False, accel_peak=False):
    if exclude_twist and twist_clean is not None:
        raise ValueError("Choose twist exclusion or twist-clean copies")
    plan = {row["trial_id"]: row for row in read_rows(dataset / "trial_plan.csv")}
    accepted, excluded = read_accepted_trials(dataset)
    excluded_ids = {row["trial_id"] for row in excluded}
    accepted_split = Counter(row["split"] for row in [*accepted, *excluded])
    steady_copies = {}
    if held_steady_clean is not None:
        steady_rows = [row for row in accepted if row["phase"] == "single_steady"]
        steady_copies = read_trial_copies(dataset, steady_rows, held_steady_clean, "held-steady-clean", excluded_ids)
    twist_copies = {}
    if twist_clean is not None:
        twist_rows = [row for row in accepted if row["phase"] == "negative" and row["negative_kind"] == "twist"]
        twist_copies = read_trial_copies(dataset, twist_rows, twist_clean, "twist-clean", excluded_ids)
    impact_only = impact_only or held_steady_clean is not None
    trials = []
    for row in accepted:
        trial_id = row["trial_id"]
        split = row["split"]
        if split not in ("train", "test") or plan.get(trial_id, {}).get("split") != split:
            raise ValueError(f"{trial_id}: missing or inconsistent planned split")
        if exclude_twist and row["phase"] == "negative" and row["negative_kind"] == "twist":
            excluded.append({"trial_id": trial_id, "attempt": int(row["attempt"]), "split": split,
                             "reason": "Twist trials excluded for this run"})
            continue
        unsynced = [name for name in (*GEO_CHANNELS, "imu")
                    if float(row[f"{name}_sync_fraction"]) < 1.0]
        if unsynced:
            excluded.append({"trial_id": trial_id, "attempt": int(row["attempt"]), "split": split,
                             "reason": "SYNC fraction below 1.0", "sensors": unsynced})
            continue
        zones = tuple(row[name] for name in ("zone_1", "zone_2") if row[name])
        if len(zones) != int(row["planned_punches"]) or any(zone not in ZONES for zone in zones):
            raise ValueError(f"{trial_id}: invalid recorded zone labels")
        folder = dataset / row["data_dir"]
        duration = float(row["trial_end_pi_s"]) - float(row["trial_start_pi_s"])
        negative_kind = row["negative_kind"]
        steady_copy = steady_copies.get(trial_id)
        twist_copy = twist_copies.get(trial_id)
        if steady_copy is not None:
            folder = held_steady_clean / steady_copy["data_dir"]
            duration = steady_copy["cutoff_time_s"]
        if twist_copy is not None:
            if twist_copy["trim_start_s"] != TWIST_TRIM_S:
                raise ValueError(f"{trial_id}: expected a {TWIST_TRIM_S} s trim")
            folder = twist_clean / twist_copy["data_dir"]
            duration -= TWIST_TRIM_S
            negative_kind = "twist-clean"
        geophones = [read_geophone(folder / f"{name}.csv") for name in GEO_CHANNELS]
        imu = read_trace(folder / "imu.csv", IMU_FIELDS)
        candidates, scan_seconds = find_candidates(
            geophones, imu, duration, impact_only=impact_only, cropped=steady_copy is not None,
            accel_peak=accel_peak,
        )
        if len(candidates) < max(1, len(zones)):
            raise ValueError(f"{trial_id}: insufficient signal windows for the baseline")
        if steady_copy is not None and not math.isclose(
            candidates[0].peak_time_s, steady_copy["peak_time_s"], abs_tol=1e-7
        ):
            raise ValueError(f"{trial_id}: expected initial peak is missing from the clean copy")
        trials.append(Trial(trial_id, int(row["attempt"]), split, row["phase"],
                            negative_kind, zones, scan_seconds, candidates))
    return trials, excluded, accepted_split


def probabilities(weights, vector):
    logits = [sum(map(mul, row, vector)) for row in weights]
    peak = max(logits)
    exponentials = [math.exp(logit - peak) for logit in logits]
    total = sum(exponentials)
    return [value / total for value in exponentials]


@dataclass
class SoftmaxModel:
    names: list[str]
    center: list[float]
    scale: list[float]
    classes: tuple[str, ...]
    weights: list[list[float]]

    def vector(self, features):
        return [1.0] + [
            (features[name] - center) / scale
            for name, center, scale in zip(self.names, self.center, self.scale, strict=True)
        ]

    def scores(self, features):
        return probabilities(self.weights, self.vector(features))

    def predict(self, features):
        scores = self.scores(features)
        return self.classes[max(range(len(scores)), key=scores.__getitem__)]


def fit(examples, classes, use_imu, *, accel_peak_weight=0.0):
    counts = Counter(label for _, label in examples)
    if set(counts) != set(classes):
        raise ValueError(f"Training examples must cover all classes: {classes}")
    names = [name for name in examples[0][0]
             if (use_imu or not name.startswith("imu_"))
             and (name != ACCEL_PEAK_FEATURE or accel_peak_weight > 0)]
    columns = [[features[name] for features, _ in examples] for name in names]
    weights = [[0.0] * (len(names) + 1) for _ in classes]
    # Scale after standardizing so the multiplier changes the effective L2 penalty.
    scales = [max(pstdev(column), 1e-8) / (accel_peak_weight if name == ACCEL_PEAK_FEATURE else 1)
              for name, column in zip(names, columns, strict=True)]
    model = SoftmaxModel(names, [mean(column) for column in columns],
                         scales, classes, weights)
    # Equal total weight per class. Fit and normalize using training examples only.
    design = [(model.vector(features), classes.index(label), 1 / (len(classes) * counts[label]))
              for features, label in examples]
    squared_norm = sum(weight * sum(value**2 for value in vector) for vector, _, weight in design)
    step = 1.0 / (0.5 * squared_norm + L2_PENALTY)
    for _ in range(FIT_ITERATIONS):
        gradient = [[0.0] + [L2_PENALTY * value for value in row[1:]] for row in weights]
        for vector, correct, weight in design:
            for i, probability in enumerate(probabilities(weights, vector)):
                residual = weight * (probability - (i == correct))
                for j, value in enumerate(vector):
                    gradient[i][j] += residual * value
        for row, delta in zip(weights, gradient, strict=True):
            for j, value in enumerate(delta):
                row[j] -= step * value
    return model


def punch_examples(trials):
    return [(candidate.features, zone) for trial in trials
            for zone, candidate in zip(trial.zones, trial.impact_peaks(), strict=True)]


def punch_detection_examples(trials):
    examples = [(features, "punch") for features, _ in punch_examples(trials)]
    examples.extend((candidate.features, "no_punch") for trial in trials
                    if trial.phase == "negative" for candidate in trial.candidates)
    return examples


def training_folds(train):
    groups = defaultdict(list)
    for trial in train:
        groups[trial.phase, trial.negative_kind].append(trial)
    folds = [[] for _ in range(VALIDATION_FOLDS)]
    for group in groups.values():
        for index, trial in enumerate(group):
            folds[index % len(folds)].append(trial)
    return [([trial for other, fold in enumerate(folds) if other != index for trial in fold], validation)
            for index, validation in enumerate(folds)]


def select_accel_peak_weight(train):
    folds = [(punch_detection_examples(fitting), validation) for fitting, validation in training_folds(train)]

    results = []
    for weight in (0.0, *ACCEL_PEAK_WEIGHTS):
        counts = Counter()
        for examples, validation in folds:
            model = fit(examples, ("no_punch", "punch"), True, accel_peak_weight=weight)
            for trial in validation:
                reference = {candidate.peak_time_s for candidate in trial.impact_peaks()}
                alarms = {candidate.peak_time_s for candidate in trial.candidates
                          if model.scores(candidate.features)[1] >= 0.5}
                counts["missed_reference_peaks"] += len(reference - alarms)
                key = "non_reference_alarms" if trial.zones else "alarms_in_no_punch_clips"
                counts[key] += len(alarms - reference)
        results.append({"weight": weight, **counts})

    baseline_misses = results[0]["missed_reference_peaks"]

    def rank(result):
        return (max(0, result["missed_reference_peaks"] - baseline_misses),
                result["alarms_in_no_punch_clips"] + result["non_reference_alarms"],
                result["missed_reference_peaks"], result["weight"])

    best = min(results[1:], key=rank)
    return {"selected_weight": best["weight"], "trial_grouped_training_folds": len(folds),
            "selection_rule": "Minimize alarms outside reference peaks without exceeding baseline reference misses on training folds.",
            "validation_trials": len(train), "validation_counts": results}


def impact_strength(features):
    accel = math.expm1(features[ACCEL_PEAK_FEATURE])
    geophone = math.hypot(*(math.expm1(features[f"{name}_peak_difference"]) for name in GEO_CHANNELS))
    return accel, geophone


@dataclass
class ImpactGate:
    min_accel_change_m_s2: float
    min_geophone_diff_rms: float
    previous_accel_fraction: float = 0.0
    previous_geophone_fraction: float = 0.0
    context_seconds: float = IMPACT_CONTEXT_S

    def keep_times(self, alarms, *, predicted_top_times=(), top_accel_fraction=None):
        kept = set()
        previous_time, previous_accel, previous_geo = -math.inf, 0.0, 0.0
        for time, accel, geo in sorted(alarms):
            min_accel, min_geo = self.min_accel_change_m_s2, self.min_geophone_diff_rms
            if time - previous_time <= self.context_seconds:
                accel_fraction = self.previous_accel_fraction
                if top_accel_fraction is not None and previous_time in predicted_top_times:
                    accel_fraction = top_accel_fraction
                min_accel = max(min_accel, accel_fraction * previous_accel)
                min_geo = max(min_geo, self.previous_geophone_fraction * previous_geo)
            if accel >= min_accel or geo >= min_geo:
                kept.add(time)
                previous_time, previous_accel, previous_geo = time, accel, geo
        return kept


def select_impact_gate(train, *, accel_peak_weight=0.0):
    extra_alarms, no_punch_alarms = [], []
    reference_strengths = []
    validation_alarms = []
    folds = training_folds(train)
    for fitting, validation in folds:
        model = fit(punch_detection_examples(fitting), ("no_punch", "punch"), True,
                    accel_peak_weight=accel_peak_weight)
        for trial in validation:
            peaks = trial.impact_peaks()
            reference = {candidate.peak_time_s for candidate in peaks}
            reference_strengths.extend(impact_strength(candidate.features) for candidate in peaks)
            trial_alarms = []
            for candidate in trial.candidates:
                if model.scores(candidate.features)[1] < 0.5:
                    continue
                strength = impact_strength(candidate.features)
                if candidate.peak_time_s not in reference:
                    alarms = extra_alarms if trial.zones else no_punch_alarms
                    alarms.append(strength)
                trial_alarms.append((candidate.peak_time_s, *strength))
            validation_alarms.append((trial_alarms, reference, bool(trial.zones)))

    unwanted = extra_alarms + no_punch_alarms
    # The grid uses training alarms only. With an OR rule, a threshold at the
    # next grid point above an unwanted alarm can change whether it is rejected.
    accel_step, geo_step = 0.5, 25.0
    accel_floors = sorted({0.0, *(accel_step * (math.floor(a / accel_step) + 1) for a, _ in unwanted)})
    geo_floors = sorted({0.0, *(geo_step * (math.floor(g / geo_step) + 1) for _, g in unwanted)})

    def blocked(alarms, min_accel, min_geo):
        return sum(a < min_accel and g < min_geo for a, g in alarms)

    def rank(pair):
        min_accel, min_geo = pair
        return (blocked(reference_strengths, min_accel, min_geo),
                len(unwanted) - blocked(unwanted, min_accel, min_geo),
                min_accel / accel_step + min_geo / geo_step, min_accel, min_geo)

    min_accel, min_geo = min(((a, g) for a in accel_floors for g in geo_floors), key=rank)

    def context_counts(gate):
        blocked_reference, extras, negatives = 0, 0, 0
        for alarms, reference, has_punch in validation_alarms:
            kept = gate.keep_times(alarms)
            blocked_reference += sum(time in reference and time not in kept for time, _, _ in alarms)
            if has_punch:
                extras += len(kept - reference)
            else:
                negatives += len(kept)
        return blocked_reference, extras, negatives

    def context_rank(result):
        gate, (misses, extras, negatives) = result
        return misses, extras + negatives, gate.previous_accel_fraction + gate.previous_geophone_fraction

    gates = (ImpactGate(min_accel, min_geo, accel, geo)
             for accel in CONTEXT_FRACTIONS for geo in CONTEXT_FRACTIONS)
    gate, (reference_blocked, extras, negatives) = min(
        ((candidate, context_counts(candidate)) for candidate in gates), key=context_rank
    )
    summary = {
        "trial_grouped_training_folds": len(folds),
        "validation_trials": len(train),
        "rule": "Keep a classifier alarm when either sensor threshold is met. After an accepted alarm, the thresholds can rise in proportion to its signal strengths.",
        "selection_rule": "Set absolute floors without blocking training reference candidates, then choose previous-alarm fractions without blocking out-of-fold reference alarms.",
        "reference_candidates_blocked_by_absolute_floors": blocked(reference_strengths, min_accel, min_geo),
        "reference_alarms_blocked": reference_blocked,
        "extra_alarms_before": len(extra_alarms),
        "extra_alarms_after_absolute_floors": len(extra_alarms) - blocked(extra_alarms, min_accel, min_geo),
        "extra_alarms_after": extras,
        "no_punch_alarms_before": len(no_punch_alarms),
        "no_punch_alarms_after": negatives,
    }
    return gate, summary


def predicted_top(features, localizer):
    return localizer.predict(features).endswith("_top")


def select_top_hit_fraction(train, gate, *, accel_peak_weight=0.0):
    folds = training_folds(train)
    validation_alarms = []
    references_by_height = Counter()
    extras_by_previous_height = Counter()
    for fitting, validation in folds:
        detector = fit(punch_detection_examples(fitting), ("no_punch", "punch"), True,
                       accel_peak_weight=accel_peak_weight)
        localizer = fit(punch_examples(fitting), ZONES, True)
        for trial in validation:
            references = {c.peak_time_s: zone for c, zone in
                          zip(trial.impact_peaks(), trial.zones, strict=True)}
            alarm_candidates = [c for c in trial.candidates if detector.scores(c.features)[1] >= 0.5]
            alarms = [(c.peak_time_s, *impact_strength(c.features)) for c in alarm_candidates]
            top_times = {c.peak_time_s for c in alarm_candidates if predicted_top(c.features, localizer)}
            validation_alarms.append((alarms, top_times, set(references)))
            references_by_height.update(zone.rsplit("_", 1)[-1] for zone in references.values())
            for time, _, _ in alarms:
                if time in references:
                    continue
                preceding = [t for t in references if t < time]
                if preceding:
                    height = references[max(preceding)].rsplit("_", 1)[-1]
                    extras_by_previous_height[height] += 1

    base = gate.previous_accel_fraction
    results = []
    for fraction in (base, *(value for value in TOP_ACCEL_FRACTIONS if value > base)):
        misses, extra_alarms, negative_alarms = 0, 0, 0
        for alarms, top_times, references in validation_alarms:
            kept = gate.keep_times(alarms, predicted_top_times=top_times, top_accel_fraction=fraction)
            misses += len(references - kept)
            if references:
                extra_alarms += len(kept - references)
            else:
                negative_alarms += len(kept)
        results.append({"top_accel_fraction": fraction, "missed_reference_peaks": misses,
                        "extra_alarms": extra_alarms, "no_punch_alarms": negative_alarms})
    selected = min(results, key=lambda row: (row["missed_reference_peaks"],
                                             row["extra_alarms"] + row["no_punch_alarms"],
                                             row["top_accel_fraction"]))
    return {"top_accel_fraction": selected["top_accel_fraction"],
            "training_folds": len(folds), "validation_counts": results,
            "reference_peaks_by_height": dict(references_by_height),
            "pre_gate_alarms_by_previous_reference_height": dict(extras_by_previous_height)}


def rate(numerator, denominator):
    return numerator / denominator if denominator else None


def counts_of_detection(records):
    counts = Counter((row["actual_punch"], row["alarm_count"] > 0) for row in records)
    tp, fp, tn, fn = counts[True, True], counts[False, True], counts[False, False], counts[True, False]
    return {"true_positive": tp, "false_positive": fp, "true_negative": tn, "false_negative": fn,
            "precision": rate(tp, tp + fp), "recall": rate(tp, tp + fn),
            "f1": rate(2 * tp, 2 * tp + fp + fn)}


def false_alarms(records):
    alarms = sum(row["alarm_count"] for row in records)
    seconds = sum(row["scan_seconds"] for row in records)
    return {"clips": len(records), "clips_with_alarm": sum(row["alarm_count"] > 0 for row in records),
            "alarms": alarms, "scan_seconds": seconds, "alarms_per_minute": rate(60 * alarms, seconds)}


def localization_metrics(records):
    confusion = {actual: {predicted: 0 for predicted in ZONES} for actual in ZONES}
    trials = {}
    for row in records:
        actual, prediction = row["actual_zone"], row["predicted_zone"]
        correct = actual == prediction
        confusion[actual][prediction] += 1
        trial = row["trial_id"]
        trials[trial] = trials.get(trial, True) and correct
    total = len(records)
    hits = sum(confusion[zone][zone] for zone in ZONES)
    return {"punches": total, "correct_punches": hits, "accuracy": rate(hits, total),
            "trials": len(trials), "all_zones_correct_trials": sum(trials.values()),
            "confusion_matrix": confusion}


def evaluate(test, detector, localizer, *, impact_gate=None, top_accel_fraction=None):
    detection, localization = [], []
    for trial in test:
        peak_scores = {candidate.peak_time_s: detector.scores(candidate.features)[1]
                       for candidate in trial.candidates}
        if impact_gate is not None:
            candidates = [candidate for candidate in trial.candidates
                          if peak_scores[candidate.peak_time_s] >= 0.5]
            alarms = [(candidate.peak_time_s, *impact_strength(candidate.features)) for candidate in candidates]
            top_times = {c.peak_time_s for c in candidates
                         if top_accel_fraction is not None and predicted_top(c.features, localizer)}
            kept = impact_gate.keep_times(alarms, predicted_top_times=top_times, top_accel_fraction=top_accel_fraction)
            for time, _, _ in alarms:
                if time not in kept:
                    peak_scores[time] = 0.0
        detection.append({
            "trial_id": trial.trial_id, "attempt": trial.attempt, "phase": trial.phase,
            "negative_kind": trial.negative_kind, "actual_punch": bool(trial.zones),
            "recorded_punch_count": len(trial.zones),
            "alarm_count": sum(score >= 0.5 for score in peak_scores.values()),
            "best_score": max(peak_scores.values()), "scan_seconds": trial.scan_seconds,
        })
        for index, (zone, candidate) in enumerate(
            zip(trial.zones, trial.impact_peaks(), strict=True), start=1
        ):
            localization.append({
                "trial_id": trial.trial_id, "attempt": trial.attempt, "phase": trial.phase,
                "event_index": index, "reference_peak_time_s": round(candidate.peak_time_s, 4),
                "reference_peak_alarm": peak_scores[candidate.peak_time_s] >= 0.5,
                "actual_zone": zone, "predicted_zone": localizer.predict(candidate.features),
            })

    negatives = [row for row in detection if not row["actual_punch"]]
    moving = [row for row in negatives if row["negative_kind"] != "stationary"]
    metrics = {"detection": counts_of_detection(detection), "negative_alarms": false_alarms(negatives),
               "moving_negative_alarms": false_alarms(moving),
               "localization": localization_metrics(localization)}
    retained = sum(row["reference_peak_alarm"] for row in localization)
    metrics["reference_peak_detection"] = {
        "peaks": len(localization), "alarms_at_reference_peaks": retained,
        "reference_peak_recall": rate(retained, len(localization)),
    }
    # Each punch can account for at most one alarm. Timing labels would be
    # needed to measure the remaining false alarms and missed punches.
    excess = [max(0, row["alarm_count"] - row["recorded_punch_count"])
              for row in detection if row["actual_punch"]]
    metrics["excess_alarms_on_punch_clips"] = {
        "clips": len(excess), "clips_with_excess": sum(count > 0 for count in excess),
        "minimum_false_alarms": sum(excess),
    }
    metrics["recall_by_punch_phase"] = {
        phase: counts_of_detection([row for row in detection if row["phase"] == phase])["recall"]
        for phase in ("single_steady", "single_release", "double")
    }
    metrics["negative_alarms_by_kind"] = {
        kind: false_alarms([row for row in negatives if row["negative_kind"] == kind])
        for kind in sorted({row["negative_kind"] for row in negatives})
    }
    metrics["localization_by_phase"] = {
        phase: localization_metrics([row for row in localization if row["phase"] == phase])
        for phase in ("single_steady", "single_release", "double")
    }
    return metrics, detection, localization


def paired_outcomes(geo, fused):
    assert geo.keys() == fused.keys()
    counts = Counter((geo[key], fused[key]) for key in geo)
    return {"both_correct": counts[True, True], "geophones_only_correct": counts[True, False],
            "geophones_and_imu_only_correct": counts[False, True], "both_wrong": counts[False, False]}


def trial_correctness(detection, localization):
    detection_correct = {row["trial_id"]: (row["alarm_count"] > 0) == row["actual_punch"]
                         for row in detection}
    localization_correct = {}
    for row in localization:
        trial = row["trial_id"]
        correct = row["actual_zone"] == row["predicted_zone"]
        localization_correct[trial] = localization_correct.get(trial, True) and correct
    return detection_correct, localization_correct


def write_csv(path, records):
    with path.open("w", newline="", encoding="utf-8") as file:
        writer = csv.DictWriter(file, fieldnames=list(records[0]))
        writer.writeheader()
        writer.writerows(records)


def run(dataset, output, *, exclude_twist=False, held_steady_clean=None, twist_clean=None,
        weight_accel_peak=False, impact_gate=False, top_hit_context=False, top_hit_accel_fraction=None):
    if top_hit_accel_fraction is not None and (
        not math.isfinite(top_hit_accel_fraction) or top_hit_accel_fraction < 0
    ):
        raise ValueError("The top-hit acceleration fraction must be finite and nonnegative")
    top_hit_context = top_hit_context or top_hit_accel_fraction is not None
    impact_gate = impact_gate or top_hit_context
    trials, excluded, accepted_split = load_trials(
        dataset, exclude_twist=exclude_twist, held_steady_clean=held_steady_clean, twist_clean=twist_clean,
        accel_peak=weight_accel_peak or impact_gate,
    )
    train = [trial for trial in trials if trial.split == "train"]
    test = [trial for trial in trials if trial.split == "test"]
    if not train or not test:
        raise ValueError("Both train and test trials are needed")
    punches = punch_examples(train)
    detection_examples = punch_detection_examples(train)

    report = {
        "dataset": dataset.name,
        "accepted_split": dict(accepted_split),
        "matched_split": {"train": len(train), "test": len(test)},
        "excluded_accepted_trials": excluded,
        "train_detection_windows": dict(Counter(label for _, label in detection_examples)),
        "impact_time_reference": {
            "method": "Highest 40 ms combined geophone first-difference RMS peak for singles; top two for doubles, ordered by time.",
            "minimum_peak_separation_seconds": CANDIDATE_GAP_S,
        },
        "detection_evaluation": "Clip-level presence and candidate alarm rates in no-punch clips.",
        "localization_evaluation": "Zone scoring at ranked reference peaks using the recorded punch count.",
        "limitations": "Same-session evaluation. Reference peaks use the same geophone signals as the models and provide no independent timing validation.",
        "variants": {},
    }
    if held_steady_clean is not None:
        report["held_steady_clean"] = {
            "copy_directory": held_steady_clean.name,
            "replaced_trials": dict(Counter(trial.split for trial in trials if trial.phase == "single_steady")),
            "feature_window_seconds_after_peak": EARLY_RESPONSE_S,
        }
        report["limitations"] += " Held-steady clips are cropped after their reference peak."
    if twist_clean is not None:
        report["twist_clean"] = {
            "copy_directory": twist_clean.name,
            "seconds_removed_from_start": TWIST_TRIM_S,
            "scan_start_context_seconds": PRE_CONTEXT_S + ONSET_LOOKBACK_S,
            "replaced_trials": dict(Counter(trial.split for trial in trials if trial.negative_kind == "twist-clean")),
        }
    if (dataset / "trial_exclusions.json").exists():
        report["trial_exclusion_manifest"] = "trial_exclusions.json"
    accel_weight = 0.0
    if weight_accel_peak:
        calibration = select_accel_peak_weight(train)
        calibration["feature"] = "Maximum acceleration-vector change from local pre-candidate mean through 80 ms after the geophone peak."
        report["acceleration_peak_weighting"] = calibration
        accel_weight = calibration["selected_weight"]
    gate = None
    top_fraction = None
    if impact_gate:
        gate, gate_summary = select_impact_gate(train, accel_peak_weight=accel_weight)
        report["impact_gate"] = {**asdict(gate), **gate_summary}
    if top_hit_context:
        top_context = select_top_hit_fraction(train, gate, accel_peak_weight=accel_weight)
        top_fraction = top_context["top_accel_fraction"]
        if top_hit_accel_fraction is not None:
            top_context["training_selected_top_accel_fraction"] = top_fraction
            top_context["top_accel_fraction"] = top_fraction = top_hit_accel_fraction
            top_context["selection_source"] = "Explicit user-selected threshold override"
        report["top_hit_context"] = top_context
    models, predictions, labels, correctness = {}, [], [], []
    for variant, use_imu in (("geophones", False), ("geophones_and_imu", True)):
        detector = fit(detection_examples, ("no_punch", "punch"), use_imu,
                       accel_peak_weight=accel_weight if use_imu else 0.0)
        localizer = fit(punches, ZONES, use_imu)
        metrics, detection, localization = evaluate(test, detector, localizer,
                                                    impact_gate=gate if use_imu else None,
                                                    top_accel_fraction=top_fraction if use_imu else None)
        models[variant] = {"detection": asdict(detector), "localization": asdict(localizer)}
        if use_imu and gate is not None:
            models[variant]["impact_gate"] = asdict(gate)
        if use_imu and top_fraction is not None:
            models[variant]["top_hit_context"] = {"top_accel_fraction": top_fraction}
        report["variants"][variant] = metrics
        predictions.extend({"variant": variant, **row} for row in detection)
        labels.extend({"variant": variant, **row} for row in localization)
        correctness.append(trial_correctness(detection, localization))
    report["paired_held_out_trials"] = {
        "detection": paired_outcomes(correctness[0][0], correctness[1][0]),
        "all_zones_correct": paired_outcomes(correctness[0][1], correctness[1][1]),
    }

    output.mkdir(parents=True, exist_ok=True)
    for filename, payload in (("metrics.json", report), ("models.json", models)):
        (output / filename).write_text(json.dumps(payload, indent=2, allow_nan=False) + "\n",
                                       encoding="utf-8")
    write_csv(output / "detection_test.csv", predictions)
    write_csv(output / "localization_test.csv", labels)
    return report


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("dataset", type=Path, help="Completed GUI dataset directory")
    parser.add_argument("--output", type=Path, required=True, help="Directory for models and held-out results")
    twist = parser.add_mutually_exclusive_group()
    twist.add_argument("--exclude-twist", action="store_true",
                       help="Exclude no-punch twist trials from training and testing")
    twist.add_argument("--twist-clean", type=Path,
                       help="Replace no-punch twist trials with copies trimmed by one second")
    parser.add_argument("--held-steady-clean", type=Path,
                        help="Replace held-steady trials with the cropped copies and use early impact features")
    parser.add_argument("--weight-accel-peak", action="store_true",
                        help="Add peak acceleration change to the IMU detector and select its weight on training folds")
    parser.add_argument("--impact-gate", action="store_true",
                        help="Reject IMU-model alarms when both impact signals fall below training-calibrated thresholds")
    parser.add_argument("--top-hit-context", action="store_true",
                        help="Use the impact gate and test a higher acceleration threshold after a predicted top hit")
    parser.add_argument("--top-hit-accel-fraction", type=float,
                        help="Use this fixed acceleration fraction after a predicted top hit, for example 0.50")
    args = parser.parse_args()
    report = run(args.dataset, args.output, exclude_twist=args.exclude_twist,
                 held_steady_clean=args.held_steady_clean, twist_clean=args.twist_clean,
                 weight_accel_peak=args.weight_accel_peak, impact_gate=args.impact_gate,
                 top_hit_context=args.top_hit_context, top_hit_accel_fraction=args.top_hit_accel_fraction)
    print(f"Matched trial split: {report['matched_split']}")
    for name, metrics in report["variants"].items():
        print(f"{name}: detection F1 {metrics['detection']['f1']:.3f}, "
              f"moving alarms/min {metrics['moving_negative_alarms']['alarms_per_minute']:.3f}, "
              f"zone accuracy {metrics['localization']['accuracy']:.3f}")
    print(f"Models and results saved to {args.output}")


if __name__ == "__main__":
    main()
