
"""GeoMCU UDP clock synchronization server.

Uses the Raspberry Pi's monotonic clock as the
common reference for all connected GeoMCUs.

Logs clock offsets and round-trip times to CSV.
"""

import csv
import socket
import time
from collections import defaultdict, deque
from pathlib import Path

HOST = "0.0.0.0"
PORT = 42100

CSV_FILE = Path.home() / "geomcu-timesync.csv"

# Keep recent estimates for each sensor.
history = defaultdict(lambda: deque(maxlen=30))


def pi_time_us():
    return time.monotonic_ns() // 1000


def main():
    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    sock.bind((HOST, PORT))

    print(f"Time-sync server listening on UDP {PORT}")
    print(f"Logging to {CSV_FILE}", flush=True)

    with CSV_FILE.open("a", newline="") as file:
        writer = csv.writer(file)

        if file.tell() == 0:
            writer.writerow([
                "sensor",
                "sequence",
                "pi_time_us",
                "offset_us",
                "rtt_us",
                "t1",
                "t2",
                "t3",
                "t4",
            ])

        while True:
            data, address = sock.recvfrom(1024)

            # Read Pi time immediately after reception.
            received_us = pi_time_us()

            try:
                fields = data.decode("ascii").strip().split(",")

                if fields[0] == "Q":
                    # Q,sensor,seq,t1
                    _, sensor, seq, t1 = fields

                    # Read time just before replying.
                    sent_us = pi_time_us()

                    response = (
                        f"R,{seq},{t1},"
                        f"{received_us},{sent_us}"
                    )

                    sock.sendto(
                        response.encode("ascii"),
                        address
                    )

                elif fields[0] == "M":
                    # M,sensor,seq,t1,t2,t3,t4
                    _, sensor, seq, *timestamps = fields

                    t1, t2, t3, t4 = map(
                        int, timestamps
                    )

                    # Estimated Pi clock minus MCU clock.
                    offset_us = (
                        (t2 - t1) + (t3 - t4)
                    ) / 2.0

                    rtt_us = (
                        (t4 - t1) - (t3 - t2)
                    )

                    # Reject invalid exchanges.
                    if rtt_us < 0:
                        continue

                    history[sensor].append(
                        (offset_us, rtt_us)
                    )

                    # Select the lowest-RTT sample from
                    # the last 30 exchanges.
                    best_offset, best_rtt = min(
                        history[sensor],
                        key=lambda item: item[1]
                    )

                    writer.writerow([
                        sensor,
                        seq,
                        t2,
                        offset_us,
                        rtt_us,
                        t1,
                        t2,
                        t3,
                        t4,
                    ])
                    file.flush()

                    print(
                        f"{sensor:12s} "
                        f"RTT={rtt_us/1000:8.3f} ms  "
                        f"offset={offset_us/1000:14.3f} ms  "
                        f"best={best_offset/1000:14.3f} ms  "
                        f"best RTT={best_rtt/1000:7.3f} ms",
                        flush=True
                    )

            except (ValueError, TypeError) as exc:
                print("Invalid packet:", exc)


if __name__ == "__main__":
    try:
        main()
    except KeyboardInterrupt:
        print("\nTime-sync server stopped.")
