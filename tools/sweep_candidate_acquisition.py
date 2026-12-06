#!/usr/bin/env python3
"""Compare candidate-acquisition options on paired deterministic audio."""

import argparse
import csv
import statistics
import subprocess
from pathlib import Path


def run(exe, output, trials, budget, flags, radius, ordinary, case):
    args = [exe, "--sweep", trials, budget, flags, radius, int(ordinary)]
    if case is not None:
        args.append(case)
    with output.open("w", newline="") as file:
        subprocess.run(list(map(str, args)), stdout=file, check=True)
    with output.open(newline="") as file:
        return {(row["mode"], row["case"], row["seed"]): row for row in csv.DictReader(file)}


def compare(rows, baseline):
    if rows.keys() != baseline.keys():
        raise ValueError("mismatched benchmark windows")
    gained = lost = acquired_gained = acquired_lost = 0
    for key, row in rows.items():
        base = baseline[key]
        decoded, prior = int(row["decoded"]), int(base["decoded"])
        gained += (decoded & ~prior).bit_count()
        lost += (prior & ~decoded).bit_count()
        acquired, prior = int(row["acquired"]), int(base["acquired"])
        acquired_gained += (acquired & ~prior).bit_count()
        acquired_lost += (prior & ~acquired).bit_count()
    timings = [float(row["ms"]) for row in rows.values()]
    counts = [sum(int(row[k]) for row in rows.values()) for k in
              ("expected", "false", "primary", "secondary", "suppressed", "retained", "duplicates",
               "attempts", "bp", "recovered", "cap", "budget_skips", "skipped")]
    correct = sum(int(row["decoded"]).bit_count() for row in rows.values())
    acquired = sum(int(row["acquired"]).bit_count() for row in rows.values())
    return [len(rows), correct, gained, lost, acquired, acquired_gained, acquired_lost, *counts,
            round(statistics.median(timings), 3),
            round(statistics.quantiles(timings, n=100, method="inclusive")[94], 3)]


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("executable", type=Path)
    parser.add_argument("output", type=Path)
    parser.add_argument("--trials", type=int, default=12)
    parser.add_argument("--budgets", type=int, nargs="+", default=[0, 40])
    parser.add_argument("--radii", type=float, nargs="+", default=[0.25, 0.5, 1.0, 1.5])
    parser.add_argument("--case", type=int, choices=range(12))
    parser.add_argument("--ordinary", action="store_true")
    args = parser.parse_args()
    if args.trials < 1:
        parser.error("--trials must be positive")
    exe = args.executable.resolve()
    args.output.mkdir(parents=True, exist_ok=True)
    configs = [(0, 0.5), (1, 0.5)] + [(flags, r) for flags in (2, 3) for r in args.radii]
    with (args.output / "summary.csv").open("w", newline="") as stream:
        writer = csv.writer(stream)
        writer.writerow(["budget", "flags", "radius", "windows", "correct", "gained", "lost",
                         "acquired", "acquired_gained", "acquired_lost", "expected", "false", "primary",
                         "secondary", "suppressed", "retained", "duplicates", "attempts", "bp",
                         "recovered", "cap", "budget_skips", "skipped", "median_ms", "p95_ms"])
        for budget in args.budgets:
            for flags, radius in configs:
                output = args.output / f"budget-{budget}-flags-{flags}-radius-{radius}.csv"
                rows = run(exe, output, args.trials, budget, flags, radius, args.ordinary, args.case)
                if flags == 0:
                    baseline = rows
                writer.writerow([budget, flags, radius, *compare(rows, baseline)])
                stream.flush()


if __name__ == "__main__":
    main()
