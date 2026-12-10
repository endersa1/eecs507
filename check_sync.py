
import json
import time
import statistics
from collections import deque

import paho.mqtt.client as mqtt

BROKER = "127.0.0.1"
PORT = 1883
TOPIC = "geoscope/node1/+"

# Recent estimates for each sensor.
offsets = {
    "geophone-1": deque(maxlen=8),
    "geophone-2": deque(maxlen=8),
}

latest = {}
last_print = 0


def on_connect(client, userdata, flags, reason_code, *extra):
    if reason_code == 0:
        client.subscribe(TOPIC)
        print("Listening for both geophones...")
    else:
        print("MQTT error:", reason_code)


def on_message(client, userdata, msg):
    global last_print

    # Timestamp as soon as callback begins.
    pi_time_us = time.monotonic_ns() // 1000

    try:
        packet = json.loads(msg.payload)
        sensor = packet.get("uuid", "").replace("GEOSCOPE-", "")
        mac_time = int(packet["sendTime"])
    except (ValueError, KeyError, TypeError):
        return

    if sensor not in offsets:
        return

    # Host clock minus sensor clock, including transport delay.
    offset = pi_time_us - mac_time

    offsets[sensor].append(offset)
    latest[sensor] = (pi_time_us, mac_time)

    if time.monotonic() - last_print < 5:
        return

    last_print = time.monotonic()

    if not all(offsets[s] for s in offsets):
        print("Waiting for both sensors...")
        return

    if any(
        pi_time_us - latest[s][0] > 3_000_000
        for s in offsets
    ):
        print("One sensor is not publishing")
        return

    o1 = statistics.median(offsets["geophone-1"])
    o2 = statistics.median(offsets["geophone-2"])

    # Positive means G1's clock is ahead of G2's
    # (apart from network timing differences).
    difference_ms = (o2 - o1) / 1000

    print()
    print("Geophone 1 sendTime:",
          latest["geophone-1"][1])
    print("Geophone 2 sendTime:",
          latest["geophone-2"][1])
    print(f"Estimated clock difference: {difference_ms:+.2f} ms")


client = mqtt.Client(
    client_id="geomcu-clock-check"
)
client.on_connect = on_connect
client.on_message = on_message

client.connect(BROKER, PORT)
client.loop_forever()
