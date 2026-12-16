"""
Why did the robot stop? Lists every stop in front of something from the
robot logs (logs/robot_YYYYMMDD.jsonl, written by the hub) and groups
similar ones, so that a cause that comes back is easy to see:

    python robot_stops.py                 # all logs
    python robot_stops.py 20261216        # the logs of one day (or a part of the name)
    python robot_stops.py --frames        # also the sensor frame of each stop

From firmware v0.8.5 on a stop carries where the nearest obstacle was: its
distance, height above the floor, side offset, the number of sensor zones
that saw it and whether the floor plane was fitted ("fl"). Right after the
stop the hub asks for the sensor frame ("tof"): 8 rows of distances in mm
and the status of each zone (5 = valid echo).

Groups: reason, floor fitted or not, height (below 5 cm / 5..15 cm / higher),
side (left / middle / right) and distance (in steps of 10 cm). Many stops in
one group with "no floor fit" and a low height are usually the floor itself.
"""

import argparse
import glob
import json
import os
import sys
from collections import Counter

HERE = os.path.dirname(os.path.abspath(__file__))
STOP_EVENTS = ("waiting", "override_blocked", "manual_blocked", "teach_blocked")


def read_lines(paths):
    for path in paths:
        with open(path, encoding="utf-8") as f:
            for line in f:
                try:
                    yield os.path.basename(path), json.loads(line)
                except ValueError:
                    continue


def group_of(d):
    reason = d.get("reason", "?")
    if "z_mm" not in d:
        return (reason, "no details (firmware before v0.8.5)")
    z, y = d.get("z_mm", 0), d.get("y_mm", 0)
    height = "below 5 cm" if z < 50 else "5..15 cm high" if z < 150 else "higher than 15 cm"
    side = "middle" if abs(y) < 100 else ("left" if y > 0 else "right")
    dist = f"{int(d.get('tof_mm', 0) // 100) * 10} cm"
    return (reason, "floor fitted" if d.get("fl") else "NO FLOOR FIT", height, side, dist)


def main():

    p = argparse.ArgumentParser(description="Stops in front of obstacles, from the robot logs")
    p.add_argument("day", nargs="?", default="", help="part of the log file name, e.g. 20261216")
    p.add_argument("--logs", default=os.path.join(HERE, "logs"))
    p.add_argument("--frames", action="store_true", help="print the sensor frame after each stop")
    args = p.parse_args()

    paths = sorted(glob.glob(os.path.join(args.logs, f"robot_*{args.day}*.jsonl")))
    if not paths:
        print("No robot logs in", args.logs)
        return 1

    status = {}
    stops = []                       # [time, event data, status before, frame rows]
    for name, rec in read_lines(paths):
        kind = rec.get("kind")
        data = rec.get("data")
        if kind == "status" and isinstance(data, dict):
            status = data
        elif kind == "event" and isinstance(data, dict):
            if data.get("event") in STOP_EVENTS and data.get("reason") not in ("door", "cliff"):
                stops.append([rec["time"], data, dict(status), {}])
            elif "tof_row" in data and stops and not stops[-1][3].get("done"):
                stops[-1][3][data["tof_row"]] = data
            elif "floor_model" in data and stops:
                stops[-1][3]["done"] = True

    if not stops:
        print("No stops in front of obstacles in", ", ".join(os.path.basename(p) for p in paths))
        return 0

    print(f"{len(stops)} stops in {len(paths)} log file(s)\n")
    print(f"{'time':23} {'event':16} {'reason':9} {'dist':>6} {'height':>7} {'side':>6} {'zones':>5} "
          f"{'stop at':>7} {'speed':>5} {'floor':>5}  position / goal")
    for when, d, st, frame in stops:
        detail = "z_mm" in d
        print(f"{when:23} {d.get('event', ''):16} {d.get('reason', ''):9} "
              f"{d.get('tof_mm', 0) / 10:5.0f}c "
              + (f"{d.get('z_mm', 0) / 10:6.0f}c {d.get('y_mm', 0) / 10:5.0f}c {d.get('zones', ''):>5} "
                 f"{d.get('thr_mm', 0) / 10:6.0f}c {d.get('v', 0):5.0f} {'yes' if d.get('fl') else 'NO':>5}"
                 if detail else f"{'':>7} {'':>6} {'':>5} {'':>7} {'':>5} {('yes' if st.get('fl') else 'NO') if st else '?':>5}")
              + f"  ({st.get('x', '?')}, {st.get('y', '?')}) -> {st.get('tgt') or '-'}")
        if args.frames and frame:
            for r in range(8):
                row = frame.get(r)
                if row:
                    cells = " ".join(f"{mm:5d}{'' if s == 5 else '*'}" for mm, s in zip(row["mm"], row["st"]))
                    print(f"{'':25}row {r}: {cells}")
            print(f"{'':25}(mm, * = no valid echo)")

    print("\nGroups (most frequent first):")
    for group, n in Counter(group_of(d) for _, d, _, _ in stops).most_common():
        print(f"{n:5}  " + ", ".join(group))
    return 0


if __name__ == "__main__":
    sys.exit(main())
