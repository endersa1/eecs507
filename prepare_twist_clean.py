#!/usr/bin/env python3
"""Copy accepted no-punch twist trials with the first second removed."""

import argparse
from decimal import Decimal
import json
from pathlib import Path
import tempfile

from train_bag_models import GEO_CHANNELS, TWIST_TRIM_S, read_accepted_trials, read_rows, write_csv


def prepare(dataset, output):
    accepted, _ = read_accepted_trials(dataset)
    rows = [row for row in accepted if row["phase"] == "negative" and row["negative_kind"] == "twist"]
    if not rows:
        raise ValueError("No eligible twist trials")
    if output.exists():
        raise FileExistsError(output)
    output.parent.mkdir(parents=True, exist_ok=True)
    trim = Decimal(str(TWIST_TRIM_S))
    with tempfile.TemporaryDirectory(prefix=".twist-clean-", dir=output.parent) as temp:
        staging = Path(temp)
        manifest = {"label": "twist-clean", "source_dataset": dataset.name,
                    "seconds_removed_from_start": TWIST_TRIM_S, "trials": []}
        for row in rows:
            relative = Path(row["data_dir"])
            expected = Path("trial_data") / f"{row['trial_id']}_a{row['attempt']}"
            if relative != expected:
                raise ValueError(f"{row['trial_id']}: unexpected accepted trial path")
            source = dataset / relative
            folder = staging / relative
            folder.mkdir(parents=True)
            counts = {}
            for name in (*GEO_CHANNELS, "imu"):
                filename = f"{name}.csv"
                retained = []
                for sample in read_rows(source / filename):
                    time = Decimal(sample["trial_time_s"])
                    if time >= trim:
                        # Keep the synchronized Pi and device clocks for provenance.
                        sample["trial_time_s"] = f"{time - trim:.7f}"
                        retained.append(sample)
                if not retained:
                    raise ValueError(f"{source / filename}: no samples after the trim")
                write_csv(folder / filename, retained)
                counts[name] = len(retained)
            duration = float(row["trial_end_pi_s"]) - float(row["trial_start_pi_s"])
            manifest["trials"].append({
                "trial_id": row["trial_id"], "attempt": int(row["attempt"]), "split": row["split"],
                "condition": "twist-clean", "data_dir": str(relative), "trim_start_s": TWIST_TRIM_S,
                "source_duration_s": duration, "retained_samples": counts,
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
    print(f"Saved {count} twist-clean trials to {args.output}")


if __name__ == "__main__":
    main()
