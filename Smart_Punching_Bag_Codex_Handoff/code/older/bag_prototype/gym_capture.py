#!/usr/bin/env python3
"""Smart bag pilot: continuous raw GeoMCU MQTT logging + timed labeled blocks.

Run on Raspberry Pi, alongside (not instead of) timesync_server.py.
Does not modify or control the existing gateway.
"""

import argparse
import csv
import json
import queue
import shutil
import threading
import time
from collections import defaultdict
from datetime import datetime
from pathlib import Path

import paho.mqtt.client as mqtt

SENSORS = ("geophone-1", "geophone-2")
TRIAL_COLUMNS = (
    "trial_id", "punch_type", "hand", "zone", "intensity", "bag_state",
    "start_monotonic_us", "end_monotonic_us", "start_wall_iso", "duration_s"
)


def clock_us():
    return time.monotonic_ns() // 1000


def normalize_sensor(packet, topic):
    name = str(packet.get("uuid", "")).lower()
    for sensor in SENSORS:
        if sensor in name or sensor in topic.lower():
            return sensor
    return None


class Recorder:
    def __init__(self, output_dir, topic, timesync_csv):
        self.output_dir = output_dir
        self.topic = topic
        self.timesync_csv = Path(timesync_csv).expanduser()
        self.records = queue.Queue(maxsize=1500)
        self.stop_writer = threading.Event()
        self.state_lock = threading.Lock()
        self.active_trial = None
        self.trials = []
        self.notes = []
        self.trial_counter = 0
        self.dropped_packets = 0
        self.bad_packets = 0
        self.start_us = clock_us()
        self.stats = defaultdict(lambda: {
            "packets": 0,
            "samples": 0,
            "near_rails": 0,
            "last_us": 0,
            "last_gain": None,
            "last_peak": None,
            "last_packet_size": 0,
        })
        self.writer = threading.Thread(target=self._write_packets, daemon=True)
        self.writer.start()

    def _write_packets(self):
        path = self.output_dir / "packets.jsonl"
        with path.open("w", encoding="utf-8") as file:
            last_flush = time.monotonic()
            while True:
                try:
                    item = self.records.get(timeout=0.5)
                except queue.Empty:
                    if self.stop_writer.is_set() and self.records.empty():
                        break
                    continue
                file.write(json.dumps(item, separators=(",", ":")) + "\n")
                if time.monotonic() - last_flush > 1.0:
                    file.flush()
                    last_flush = time.monotonic()
                self.records.task_done()
            file.flush()

    def add_packet(self, topic, payload):
        received_us = clock_us()  # Host timestamp at callback entry
        received_wall_ns = time.time_ns()
        try:
            packet = json.loads(payload)
            if not isinstance(packet, dict):
                raise ValueError("Payload not an object")
            sensor = normalize_sensor(packet, topic)
            data = packet.get("data")
            if sensor is None or not isinstance(data, list) or not data:
                raise ValueError("Wrong sensor or empty samples")
            if not all(isinstance(v, (int, float)) for v in data):
                raise ValueError("Non-numeric data")
            send_time = packet.get("sendTime")
            if send_time is not None:
                send_time = int(send_time)
        except (ValueError, TypeError, UnicodeError, json.JSONDecodeError):
            with self.state_lock:
                self.bad_packets += 1
            return

        n = len(data)
        baseline = sorted(data)[n // 2]
        peak = max(abs(v - baseline) for v in data)
        near_rails = sum(v <= 10 or v >= 4080 for v in data)
        with self.state_lock:
            entry = self.stats[sensor]
            entry["packets"] += 1
            entry["samples"] += n
            entry["near_rails"] += near_rails
            entry["last_us"] = received_us
            entry["last_gain"] = packet.get("gain")
            entry["last_peak"] = round(peak, 1)
            entry["last_packet_size"] = n
            trial_id = self.active_trial["trial_id"] if self.active_trial else None

        # Preserve the device timestamp and every raw sample. Host receive time
        # is *not* a substitute for sample time when computing TDOA.
        row = {
            "sensor": sensor,
            "topic": topic,
            "pi_monotonic_us_at_receive": received_us,
            "pi_unix_ns_at_receive": received_wall_ns,
            "sendTime": send_time,
            "gateway_timestamp": packet.get("timestamp"),
            "gain": packet.get("gain"),
            "sample_count": n,
            "trial_at_receive": trial_id,
            "data": data,
        }
        try:
            self.records.put_nowait(row)
        except queue.Full:
            with self.state_lock:
                self.dropped_packets += 1

    def status(self):
        now_us = clock_us()
        with self.state_lock:
            print("\n--- GeoMCU status ---")
            print("Active trial:", self.active_trial["trial_id"] if self.active_trial else "none")
            for sensor in SENSORS:
                entry = self.stats.get(sensor)
                if not entry:
                    print(f"  {sensor}: NO DATA YET")
                    continue
                age = (now_us - entry["last_us"]) / 1e6
                clip = 100 * entry["near_rails"] / max(1, entry["samples"])
                active = "LIVE" if age < 3 else "STALE"
                print(f"  {sensor}: {active} ({age:.1f}s since packet), "
                      f"{entry['packets']} packets, {entry['samples']} samples, "
                      f"last peak {entry['last_peak']} counts, "
                      f"near-rail {clip:.3f}%, gain={entry['last_gain']}")
            print("  Dropped-to-disk queue:", self.dropped_packets)
            print("  Invalid/unrecognized packets:", self.bad_packets)
            print("  Output:", self.output_dir)
            print()

    def run_trial(self, words, countdown):
        if len(words) != 7:
            print("Usage: run TYPE HAND ZONE INTENSITY STATE SECONDS")
            print("Example: run jab left upper light still 20")
            return
        _, kind, hand, zone, intensity, state, duration_text = words
        try:
            duration = float(duration_text)
            if not (2 <= duration <= 300):
                raise ValueError()
        except ValueError:
            print("Duration must be between 2 and 300 seconds")
            return

        print(f"Next block: {kind}/{hand}/{zone}/{intensity}/{state}, {duration:g} s")
        print("Keep doing only this labeled activity during the block.")
        for seconds in range(countdown, 0, -1):
            print(f"  Starting in {seconds}...", flush=True)
            time.sleep(1)

        with self.state_lock:
            self.trial_counter += 1
            trial = {
                "trial_id": f"T{self.trial_counter:03}",
                "punch_type": kind,
                "hand": hand,
                "zone": zone,
                "intensity": intensity,
                "bag_state": state,
                "start_monotonic_us": clock_us(),
                "start_wall_iso": datetime.now().astimezone().isoformat(),
            }
            self.active_trial = trial
        print("\aSTART", trial["trial_id"], "---", flush=True)
        try:
            time.sleep(duration)
        finally:
            end_us = clock_us()
            with self.state_lock:
                self.active_trial = None
                trial["end_monotonic_us"] = end_us
                trial["duration_s"] = round((end_us - trial["start_monotonic_us"]) / 1e6, 3)
                self.trials.append(trial)
            print("\aSTOP", trial["trial_id"], "---", flush=True)

    def mark(self, text):
        self.notes.append({
            "pi_monotonic_us": clock_us(),
            "local_wall_iso": datetime.now().astimezone().isoformat(),
            "note": text,
        })
        print("Marker saved:", text)

    def finish(self):
        print("Stopping recorder; saving remaining data...")
        self.stop_writer.set()
        self.writer.join(timeout=30)
        if self.writer.is_alive():
            print("WARNING: writer did not flush all queued data")
        with (self.output_dir / "trials.csv").open("w", newline="") as file:
            writer = csv.DictWriter(file, fieldnames=TRIAL_COLUMNS)
            writer.writeheader()
            writer.writerows(self.trials)
        with (self.output_dir / "notes.csv").open("w", newline="") as file:
            writer = csv.DictWriter(file, fieldnames=["pi_monotonic_us", "local_wall_iso", "note"])
            writer.writeheader()
            writer.writerows(self.notes)
        if self.timesync_csv.is_file():
            shutil.copy2(self.timesync_csv, self.output_dir / "timesync_snapshot.csv")
            print("Copied UDP sync logs to timesync_snapshot.csv")
        else:
            print("WARNING: no timesync CSV found at", self.timesync_csv)
        with (self.output_dir / "capture_stats.json").open("w") as file:
            json.dump({
                "stats": dict(self.stats),
                "dropped_packets": self.dropped_packets,
                "bad_packets": self.bad_packets,
                "trials": len(self.trials),
            }, file, indent=2)
        print("Data saved in", self.output_dir)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--broker", default="127.0.0.1")
    parser.add_argument("--port", type=int, default=1883)
    parser.add_argument("--topic", default="geoscope/node1/+")
    parser.add_argument("--sample-rate", type=float, default=500.0)
    parser.add_argument("--countdown", type=int, default=6)
    parser.add_argument("--out", default=str(Path.home() / "bag_sessions"))
    parser.add_argument("--timesync-csv", default=str(Path.home() / "geomcu-timesync.csv"))
    parser.add_argument("--bag-type", default="unknown")
    args = parser.parse_args()

    root = Path(args.out).expanduser()
    folder = root / datetime.now().strftime("%Y%m%d_%H%M%S")
    folder.mkdir(parents=True, exist_ok=False)
    (folder / "session.json").write_text(json.dumps({
        "created": datetime.now().astimezone().isoformat(),
        "description": "Smart punching bag first prototype",
        "sample_rate_hz_configured": args.sample_rate,
        "sensor_roles": {"geophone-1": "upper", "geophone-2": "lower"},
        "bag_type": args.bag_type,
        "topic": args.topic,
        "time_reference": "Pi time.monotonic_ns() for receipt; raw MCU sendTime preserved",
        "important": "Packet arrival timestamps are not synchronized ADC sample timestamps."
    }, indent=2))
    recorder = Recorder(folder, args.topic, args.timesync_csv)

    try:
        try:
            client = mqtt.Client(mqtt.CallbackAPIVersion.VERSION2, client_id="bag-pilot-capture")
        except AttributeError:
            client = mqtt.Client(client_id="bag-pilot-capture")

        def on_connect(cli, userdata, flags, reason_code, *other):
            if reason_code == 0:
                cli.subscribe(args.topic)
                print("MQTT connected. Listening on", args.topic)
            else:
                print("MQTT connection failed:", reason_code)

        def on_message(cli, userdata, message):
            recorder.add_packet(message.topic, message.payload)

        client.on_connect = on_connect
        client.on_message = on_message
        client.connect(args.broker, args.port, 60)
        client.loop_start()

        print("\nRaw logging is ALWAYS ON. Every labeled trial is timed, not inferred from arrival order.")
        print("Commands:")
        print("  status")
        print("  run jab left upper light still 20")
        print("  run hook right lower medium swinging 20")
        print("  run rest none none none still 15")
        print("  run swing none none none swinging 15")
        print("  mark something_about_setup")
        print("  quit\n")
        while True:
            line = input("bag> ").strip()
            if not line:
                continue
            parts = line.split()
            cmd = parts[0].lower()
            if cmd == "run":
                recorder.run_trial(parts, max(0, args.countdown))
            elif cmd == "status":
                recorder.status()
            elif cmd == "mark":
                recorder.mark(line[5:].strip())
            elif cmd in ("quit", "exit", "q"):
                break
            else:
                print("Unknown command. Use status, run, mark, or quit.")
    except (KeyboardInterrupt, EOFError):
        print("\nInterrupted")
    finally:
        if "client" in locals():
            client.loop_stop()
            client.disconnect()
        recorder.finish()


if __name__ == "__main__":
    main()
