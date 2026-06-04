#!/usr/bin/env python3
"""Per-turn speed, lateral acceleration and route offset from a runner trace.

Usage: turn_stats.py <out_dir>/turns_course/trace.json
"""
import json
import math
import os
import sys

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from runner import polyline_offset  # noqa: E402

TURNING_YAW_RATE = 0.2   # [rad/s]
MIN_TICKS = 10


def main():
    trace = json.load(open(sys.argv[1]))
    rows, route = trace["rows"], trace["route"]
    segments, current = [], []
    for i, r in enumerate(rows):
        if abs(r["yaw_rate"]) > TURNING_YAW_RATE:
            current.append(i)
        elif current:
            segments.append(current)
            current = []
    for seg in segments:
        if len(seg) < MIN_TICKS:
            continue
        a, b = seg[0], seg[-1]
        inside = rows[a:b + 1]
        before = rows[max(0, a - 60):a]
        turn = math.degrees(abs(math.remainder(rows[b]["yaw"] - rows[a]["yaw"], 2 * math.pi)))
        print(json.dumps({
            "t": round(rows[a]["t"] - rows[0]["t"], 1),
            "turn_deg": round(turn),
            "dir": "L" if inside[len(inside) // 2]["yaw_rate"] > 0 else "R",
            "v_before": round(max(r["v"] for r in before), 2) if before else None,
            "v_min_in_turn": round(min(r["v"] for r in inside), 2),
            "a_lat_max": round(max(abs(r["a_lat"]) for r in inside), 2),
            "offset_max": round(max(polyline_offset(r["x"], r["y"], route)[0] for r in inside), 2),
        }))


if __name__ == "__main__":
    main()
