#!/usr/bin/env python3
"""Generates drive_cycle.json: a 90 s WASA-format recording for the ICSim demo.

Signals (names from ../vehicle_sample.dbc):
  SPEED        @ 25 Hz : ENCODER (alive counter), SPEED [km/h], CHECKSUM
  BODY_STATUS  @ 10 Hz : LEFT_TURN, RIGHT_TURN (blinking 0.4 s), DOOR_xx_LOCKED

Scenario: parked -> city 50 km/h -> left turn -> highway 120 km/h with lane
changes -> braking to a stop -> doors unlock. Doors auto-lock above 10 km/h.
"""
import json
import math
from pathlib import Path

T0 = 1780480412.0          # recording start (Unix time, like WASA)
DURATION = 90.0
SPEED_HZ, BODY_HZ = 25, 10

# (time s, speed km/h) breakpoints, linearly interpolated then smoothed
PROFILE = [(0, 0), (5, 0), (20, 50), (24, 50), (27, 25), (30, 25), (45, 120), (65, 120), (80, 0), (90, 0)]
LEFT = [(24.0, 29.0), (55.0, 58.0)]   # blinker windows
RIGHT = [(33.0, 37.0), (70.0, 74.0)]


def speed_at(t: float) -> float:
    for (t0, v0), (t1, v1) in zip(PROFILE, PROFILE[1:]):
        if t0 <= t <= t1:
            x = (t - t0) / (t1 - t0) if t1 > t0 else 0.0
            x = 0.5 - 0.5 * math.cos(math.pi * x)          # smooth ramp
            v = v0 + (v1 - v0) * x
            if v0 == v1 == 120:                              # highway: small variation
                v += 2.0 * math.sin((t - t0) / 3.0)
            return max(0.0, min(250.0, v))
    return 0.0


def blinking(t: float, windows) -> int:
    for a, b in windows:
        if a <= t < b:
            return 1 if int((t - a) / 0.4) % 2 == 0 else 0
    return 0


def main() -> None:
    records = []
    events = []
    for i in range(int(DURATION * SPEED_HZ)):
        t = i / SPEED_HZ
        events.append((t, "speed", i))
    for i in range(int(DURATION * BODY_HZ)):
        t = i / BODY_HZ
        events.append((t, "body", i))
    events.sort(key=lambda e: (e[0], e[1] != "speed"))

    locked = 0
    for t, kind, i in events:
        ts = round(T0 + t, 6)
        if kind == "speed":
            v = round(speed_at(t), 2)
            for sig, val in (("ENCODER", i % 256), ("SPEED", v), ("CHECKSUM", (i * 7 + int(v)) % 256)):
                records.append({"timestamp": ts, "frame_id": "0xB4", "message": "SPEED", "signal": sig, "value": val})
        else:
            v = speed_at(t)
            if v > 10.0:
                locked = 1            # auto-lock while driving
            elif t >= 82.0:
                locked = 0            # parked: unlock
            body = (("LEFT_TURN", blinking(t, LEFT)), ("RIGHT_TURN", blinking(t, RIGHT)),
                    ("DOOR_FL_LOCKED", locked), ("DOOR_FR_LOCKED", locked),
                    ("DOOR_RL_LOCKED", locked), ("DOOR_RR_LOCKED", locked))
            for sig, val in body:
                records.append({"timestamp": ts, "frame_id": "0x3B0", "message": "BODY_STATUS", "signal": sig,
                                "value": val})

    out = Path(__file__).with_name("drive_cycle.json")
    out.write_text(",\n".join(json.dumps(r, separators=(", ", ": ")) for r in records) + "\n")
    print(f"wrote {len(records)} records to {out}")


if __name__ == "__main__":
    main()
