#!/usr/bin/env python3
"""Combine several runner output directories into one Markdown table (worst case shown).

Usage: summarize.py <out_dir> [<out_dir> ...]
"""
import json
import os
import sys

# metric key -> (label, unit, "max" or "min" = which end is the worst case)
METRICS = {
    "turns_course": [("max_route_offset_turning", "max offset from route in turns", "m", "max"),
                     ("max_abs_a_lat", "peak lateral acceleration", "m/s²", "max")],
    "red_light": [("stop_margin_m", "front bumper before the stop line", "m", "range"),
                  ("go_delay_s", "start after green", "s", "max")],
    "queue_at_red": [("stop_gap_to_lead_m", "gap to the queued car", "m", "range"),
                     ("go_delay_s", "start after green", "s", "max")],
    "follow_then_hard_brake": [("follow_gap_mean_m", "following gap at 4 m/s", "m", "range"),
                               ("follow_speed_mean", "following speed", "m/s", "range"),
                               ("min_gap_after_brake_m", "gap after the lead brakes hard", "m",
                                "min")],
    "avoid_parked_car": [("min_clearance_m", "closest body-to-body distance while passing", "m",
                          "min")],
}


def main():
    runs = [json.load(open(os.path.join(d, "results.json")))["results"] for d in sys.argv[1:]]
    print(f"{len(runs)} runs\n")
    print("| Scenario | Passed | Collisions | Measured (worst case over runs) |")
    print("| --- | ---: | ---: | --- |")
    for name, metrics in METRICS.items():
        results = [r for run in runs for r in run if r["scenario"] == name]
        if not results:
            continue
        passed = sum(1 for r in results if r["pass"])
        collisions = sum(len(r.get("collisions", [])) for r in results)
        parts = []
        for key, label, unit, worst in metrics:
            values = [r[key] for r in results if r.get(key) is not None]
            if not values:
                continue
            if worst == "max":
                parts.append(f"{label} ≤ {max(values):.2f} {unit}")
            elif worst == "min":
                parts.append(f"{label} ≥ {min(values):.2f} {unit}")
            else:
                parts.append(f"{label} {min(values):.2f}–{max(values):.2f} {unit}")
        print(f"| `{name}` | {passed}/{len(results)} | {collisions} | {'; '.join(parts)} |")


if __name__ == "__main__":
    main()
