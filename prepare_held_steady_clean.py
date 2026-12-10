#!/usr/bin/env python3
"""Copy accepted held-steady recordings through 100 ms after the impact peak."""

import argparse
import json
from pathlib import Path
import tempfile

from train_bag_models import (
    GEO_CHANNELS, IMU_FIELDS, find_candidates, read_accepted_trials, read_geophone, read_rows,
    read_trace, write_csv,
)

RETAIN_AFTER_PEAK_S = 0.10


def prepare(dataset, output):
    accepted, _ = read_accepted_trials(dataset)
    rows = [row for row in accepted if row["phase"] == "single_steady"]
    if not rows:
        raise ValueError("No eligible held-steady trials")
    if output.exists():
        raise FileExistsError(output)
    output.parent.mkdir(parents=True, exist_ok=True)
    with tempfile.TemporaryDirectory(prefix=".held-steady-clean-", dir=output.parent) as temp:
        staging = Path(temp)
        manifest = {"label": "held-steady-clean", "source_dataset": dataset.name,
                    "seconds_retained_after_peak": RETAIN_AFTER_PEAK_S, "trials": []}
        for row in rows:
            relative = Path(row["data_dir"])
            expected = Path("trial_data") / f"{row['trial_id']}_a{row['attempt']}"
            if relative != expected:
                raise ValueError(f"{row['trial_id']}: unexpected accepted trial path")
            source = dataset / relative
            duration = float(row["trial_end_pi_s"]) - float(row["trial_start_pi_s"])
            geo = [read_geophone(source / f"{name}.csv") for name in GEO_CHANNELS]
            imu = read_trace(source / "imu.csv", IMU_FIELDS)
            candidates, _ = find_candidates(geo, imu, duration)
            if not candidates:
                raise ValueError(f"{row['trial_id']}: no impact candidate")
            peak = candidates[0].peak_time_s
            cutoff = peak + RETAIN_AFTER_PEAK_S
            folder = staging / relative
            folder.mkdir(parents=True)
            counts = {}
            for name in (*GEO_CHANNELS, "imu"):
                filename = f"{name}.csv"
                retained = [sample for sample in read_rows(source / filename)
                            if float(sample["trial_time_s"]) < cutoff]
                write_csv(folder / filename, retained)
                counts[name] = len(retained)
            manifest["trials"].append({
                "trial_id": row["trial_id"], "attempt": int(row["attempt"]), "split": row["split"],
                "condition": "held-steady-clean", "zone": row["zone_1"], "intensity": row["intensity"],
                "data_dir": str(relative), "peak_time_s": peak, "cutoff_time_s": cutoff,
                "original_duration_s": duration, "retained_samples": counts,
            })
        (staging / "manifest.json").write_text(json.dumps(manifest, indent=2) + "\n", encoding="utf-8")
        staging.rename(output)
    return len(rows)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("dataset", type=Path)
    parser.add_argument("--output", type=Path, required=True)
    args = parser.parse_args()
    count = prepare(args.dataset, args.output)
    print(f"Saved {count} held-steady-clean trials to {args.output}")


if __name__ == "__main__":
    main()
