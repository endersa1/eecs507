#!/usr/bin/env python3
"""Plot one labeled gym block from a bag_capture session.

Time is APPROXIMATED from Pi packet receipt for preview only.
Not accurate enough for geophone time-difference localization.
"""
import argparse
import csv
import json
from pathlib import Path

import matplotlib.pyplot as plt
import numpy as np


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("session", help="e.g. ~/bag_sessions/20261204_193012")
    parser.add_argument("trial", help="e.g. T003")
    parser.add_argument("--rate", type=float, default=500)
    parser.add_argument("--save", action="store_true", help="Save PNG instead of opening a plot window")
    parser.add_argument("--demean", action="store_true", help="Subtract each sensor's approximate median baseline")
    args = parser.parse_args()
    folder = Path(args.session).expanduser()

    with (folder / "trials.csv").open(newline="") as f:
        trials = {row["trial_id"].upper(): row for row in csv.DictReader(f)}
    trial = trials.get(args.trial.upper())
    if trial is None:
        parser.error("Trial not found. Available: " + ", ".join(trials))

    start_us = float(trial["start_monotonic_us"])
    end_us = float(trial["end_monotonic_us"])
    channels = {"geophone-1": [[], []], "geophone-2": [[], []]}

    with (folder / "packets.jsonl").open() as file:
        for line in file:
            try:
                row = json.loads(line)
                sensor = row["sensor"]
                if sensor not in channels:
                    continue
                rx_us = float(row["pi_monotonic_us_at_receive"])
                # Read batches that could overlap the trial after accounting for
                # up to ~one batch of buffering and host/network latency.
                if rx_us < start_us - 2_000_000 or rx_us > end_us + 2_000_000:
                    continue
                samples = np.asarray(row["data"], dtype=float)
                if samples.size == 0:
                    continue
                times_us = rx_us - (np.arange(samples.size - 1, -1, -1) * (1e6 / args.rate))
                valid = (times_us >= start_us) & (times_us <= end_us)
                channels[sensor][0].extend(((times_us[valid] - start_us) / 1e6).tolist())
                channels[sensor][1].extend(samples[valid].tolist())
            except (KeyError, ValueError, TypeError):
                continue

    fig, axes = plt.subplots(2, 1, figsize=(12, 6), sharex=True)
    desc = " ".join([trial[k] for k in ("punch_type", "hand", "zone", "intensity", "bag_state")])
    fig.suptitle(f"{trial['trial_id']} — {desc}\nApproximate Pi-receipt timing (not ADC clock synchronization)")
    for ax, sensor in zip(axes, channels):
        x, y = channels[sensor]
        if x:
            order = np.argsort(x)
            yy = np.asarray(y, dtype=float)
            if args.demean:
                yy -= np.median(yy)
            ax.plot(np.asarray(x)[order], yy[order], linewidth=0.55)
            print(sensor, len(y), "plotted samples")
        else:
            ax.text(0.5, 0.5, "No samples in block", transform=ax.transAxes,
                    ha="center", va="center")
            print(sensor, "NO DATA IN BLOCK")
        ax.grid(alpha=0.25)
        ax.set_ylabel(sensor + ("\nDelta ADC" if args.demean else "\nADC counts"))
    axes[-1].set_xlabel("Approximate seconds into trial")
    axes[-1].set_xlim(0, max(1, (end_us - start_us) / 1e6))
    fig.tight_layout()
    if args.save:
        dest = folder / f"{trial['trial_id']}_preview.png"
        fig.savefig(dest, dpi=160)
        print("Saved", dest)
    else:
        plt.show()


if __name__ == "__main__":
    main()
