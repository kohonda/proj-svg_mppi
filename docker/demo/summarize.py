#!/usr/bin/env python3
"""Summarize the eval node CSV files like src/eval/script/plot.py and print PASS/FAIL.

Usage: summarize.py <result_dir> <num_obstacles> <min_svg_mppi_success_rate>
"""
import csv
import glob
import os
import sys

# Paper / repository reference (src/eval/log/obstacle_avoidance/result.txt, 100 trials).
REFERENCE_OA = {
    "svg_mppi": (84.0, 4.0),
    "sv_mpc": (57.0, 12.4),
    "reverse_mppi": (25.0, 24.8),
    "forward_mppi": (46.0, 13.6),  # cov 0.025, the best forward MPPI setting
}


def main():
    result_dir = sys.argv[1]
    num_obstacles = int(sys.argv[2])
    min_success = float(sys.argv[3])

    rows = {}
    for path in sorted(glob.glob(os.path.join(result_dir, "*.csv"))):
        name = os.path.splitext(os.path.basename(path))[0]
        with open(path, newline="") as f:
            rows[name] = list(csv.DictReader(f))

    if not rows:
        print("[demo] no results found")
        print("[demo] RESULT: FAIL")
        return 1

    header = "{:<14}{:>7}{:>10}{:>12}{:>10}{:>12}{:>12}".format(
        "mode", "trials", "success%", "collision%", "timeout", "mean_ms", "max_ms"
    )
    print("[demo] " + header)
    svg_success = None
    for name, data in rows.items():
        n = len(data)
        success = sum(int(r["success"]) for r in data) / n * 100.0
        collisions = sum(int(r["collision"]) for r in data)
        coll_rate = collisions / (n * num_obstacles) * 100.0 if num_obstacles > 0 else 0.0
        timeouts = sum(int(r["timeout"]) for r in data)
        mean_ms = sum(float(r["mean_calculation_time"]) for r in data) / n
        max_ms = max(float(r["max_calculation_time"]) for r in data)
        print(
            "[demo] {:<14}{:>7}{:>10.1f}{:>12.1f}{:>10}{:>12.2f}{:>12.2f}".format(
                name, n, success, coll_rate, timeouts, mean_ms, max_ms
            )
        )
        if name == "svg_mppi":
            svg_success = success

    if num_obstacles == 5:
        print("[demo] paper reference (100 trials, 5 obstacles): success% / collision%")
        for name, (succ, coll) in REFERENCE_OA.items():
            print("[demo]   {:<14}{:>8.1f}{:>10.1f}".format(name, succ, coll))

    if svg_success is None:
        ok = True
    else:
        ok = svg_success >= min_success * 100.0
    print("[demo] RESULT: {}".format("PASS" if ok else "FAIL"))
    return 0 if ok else 1


if __name__ == "__main__":
    sys.exit(main())
