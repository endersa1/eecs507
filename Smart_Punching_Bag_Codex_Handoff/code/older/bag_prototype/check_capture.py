#!/usr/bin/env python3
"""Summarize a saved smart-bag pilot session, including data loss and clipping warning signs."""
import argparse
import csv
import json
from collections import Counter, defaultdict
from pathlib import Path


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("session", help="Path to dated folder in ~/bag_sessions")
    args = parser.parse_args()
    folder = Path(args.session).expanduser()
    packets = folder / "packets.jsonl"
    if not packets.is_file():
        parser.error(f"Missing {packets}")

    info = defaultdict(lambda: {"packets": 0, "samples": 0, "near_rails": 0,
                                "sizes": Counter(), "gains": Counter(),
                                "first": None, "last": None, "peak_max": 0})
    with packets.open() as file:
        for line in file:
            try:
                row = json.loads(line)
                sensor = row["sensor"]
                data = row["data"]
            except (ValueError, KeyError, TypeError):
                continue
            if not data:
                continue
            s = info[sensor]
            s["packets"] += 1
            s["samples"] += len(data)
            s["near_rails"] += sum(v <= 10 or v >= 4080 for v in data)
            s["sizes"][len(data)] += 1
            s["gains"][str(row.get("gain"))] += 1
            timestamp = row.get("pi_monotonic_us_at_receive")
            if s["first"] is None:
                s["first"] = timestamp
            s["last"] = timestamp
            sorted_data = sorted(data)
            midpoint = sorted_data[len(sorted_data) // 2]
            s["peak_max"] = max(s["peak_max"], max(abs(v - midpoint) for v in data))

    print("\nSESSION:", folder)
    for sensor in ("geophone-1", "geophone-2"):
        s = info.get(sensor)
        if not s:
            print(f"\n{sensor}: NO DATA")
            continue
        duration = max(1e-6, (s["last"] - s["first"]) / 1e6) if s["last"] else 0
        rate = s["samples"] / duration if s["packets"] > 1 and duration >= 1 else None
        print(f"\n{sensor}: {s['packets']} packets, {s['samples']} samples")
        print(f"  Mean received samples/s (rough): {rate:.1f}" if rate is not None
              else "  Mean received samples/s: not enough packets")
        print(f"  Packet sizes: {s['sizes'].most_common(3)}")
        print(f"  Gains: {s['gains'].most_common()}")
        print(f"  Near-rail samples: {s['near_rails']/s['samples']*100:.3f}%")
        print(f"  Largest within-packet peak from median: {s['peak_max']} counts")
        if s["near_rails"]:
            print("  WARNING: Near-rail samples found; examine signal saturation")
    trials = folder / "trials.csv"
    if trials.is_file():
        with trials.open(newline="") as f:
            rows = list(csv.DictReader(f))
        print(f"\nLabeled blocks: {len(rows)}")
        for row in rows:
            print(f"  {row['trial_id']:5s}  {row['punch_type']:9s} {row['hand']:5s} "
                  f"{row['zone']:6s} {row['intensity']:6s} "
                  f"{row['bag_state']:9s} {row['duration_s']}s")
    print("\nNOTE: This checks raw signal coverage; it does not validate clock sync or punch labels.")


if __name__ == "__main__":
    main()
