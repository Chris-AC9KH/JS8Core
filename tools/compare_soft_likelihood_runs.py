#!/usr/bin/env python3
"""Summarize paired JS8Core soft-demapper benchmark CSVs."""

import argparse
import csv
from collections import defaultdict
from pathlib import Path
from math import ceil
from statistics import median


def read_run(path):
    run = {}
    with path.open(newline="") as stream:
        for row in csv.DictReader(stream):
            key = (row["mode"], row["case"], int(row["seed"]))
            if key in run:
                raise ValueError(f"{path}: duplicate trial {key}")
            run[key] = row
    return run


def summarize(legacy, soft):
    if not legacy or legacy.keys() != soft.keys():
        raise ValueError("runs must contain the same nonempty set of trials")

    def counts(rows):
        baseline, candidate, gained, lost, unexpected_a, unexpected_b = (0,) * 6
        cpu_a, cpu_b = 0.0, 0.0
        for before, after in rows:
            for frame in ("primary", "secondary"):
                a, b = int(before[frame]), int(after[frame])
                baseline += a
                candidate += b
                gained += b > a
                lost += a > b
            unexpected_a += int(before["unexpected"])
            unexpected_b += int(after["unexpected"])
            cpu_a += float(before["cpu_ms"])
            cpu_b += float(after["cpu_ms"])
        return (baseline, candidate, gained, lost, unexpected_a, unexpected_b, cpu_a, cpu_b)

    by_case = defaultdict(list)
    for key in sorted(legacy):
        before, after = legacy[key], soft[key]
        if any(before[field] != after[field] for field in ("input_hash", "expected")):
            raise ValueError(f"nonmatching inputs for trial {key}")
        pair = (before, after)
        mode, scenario, _ = key
        by_case[(mode, scenario)].append(pair)
        by_case[("all", scenario)].append(pair)
        by_case[("all", "all")].append(pair)

    print("mode,case,trials,legacy_correct,soft_correct,gained,lost,"
          "legacy_unexpected,soft_unexpected,legacy_cpu_ms,soft_cpu_ms")
    for (mode, scenario), rows in sorted(by_case.items()):
        *frames, cpu_a, cpu_b = counts(rows)
        print(",".join(map(str, (mode, scenario, len(rows), *frames, f"{cpu_a:.3f}", f"{cpu_b:.3f}"))))


def summarize_iterative(baseline, candidate):
    if not baseline or baseline.keys() != candidate.keys():
        raise ValueError("runs must contain the same nonempty set of trials")

    def found(row):
        return int(row["primary"]) | (int(row["secondary"]) << 1) | (int(row["other"]) << 2)

    def threshold(rows):
        levels = defaultdict(list)
        for row in rows:
            if row["case"].startswith("awgn-"):
                levels[float(row["case"][5:])].append(int(row["primary"]))
        points = [(db, sum(results) / len(results)) for db, results in sorted(levels.items())]
        for (db0, p0), (db1, p1) in zip(points, points[1:]):
            if p0 < 0.5 <= p1:
                return f"{db0 + (db1 - db0) * (0.5 - p0) / (p1 - p0):.2f}"
        return ""

    def timing(rows):
        times = sorted(float(row["wall_ms"]) for row in rows)
        return (f"{median(times):.3f}", f"{times[ceil(0.95 * len(times)) - 1]:.3f}",
                f"{sum(int(row['exhausted']) for row in rows) / len(rows):.4f}")

    by_group = defaultdict(list)
    for key, before in baseline.items():
        after = candidate[key]
        if any(before[field] != after[field] for field in ("input_hash", "expected", "budget_ms")):
            raise ValueError(f"nonmatching inputs or budgets for trial {key}")
        mode, scenario, _ = key
        by_group[(mode, scenario)].append((before, after))
        by_group[(mode, "all")].append((before, after))

    print("mode,case,trials,baseline_correct,candidate_correct,baseline_incorrect,"
          "candidate_incorrect,baseline_only,candidate_only,net,baseline_median_ms,"
          "baseline_p95_ms,baseline_exhaustion,candidate_median_ms,candidate_p95_ms,"
          "candidate_exhaustion,baseline_threshold_db,candidate_threshold_db,attempts")
    for (mode, scenario), rows in sorted(by_group.items()):
        before_rows, after_rows = zip(*rows)
        before = [found(row) for row in before_rows]
        after = [found(row) for row in after_rows]
        lost = sum((a & ~b).bit_count() for a, b in zip(before, after))
        gained = sum((b & ~a).bit_count() for a, b in zip(before, after))
        print(",".join(map(str, (
            mode, scenario, len(rows), sum(bits.bit_count() for bits in before),
            sum(bits.bit_count() for bits in after),
            sum(int(row["unexpected"]) for row in before_rows),
            sum(int(row["unexpected"]) for row in after_rows),
            lost, gained, gained - lost, *timing(before_rows), *timing(after_rows),
            threshold(before_rows), threshold(after_rows),
            sum(int(row["attempts"]) for row in after_rows)))))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("legacy", type=Path)
    parser.add_argument("soft", type=Path)
    parser.add_argument("--iterative", action="store_true",
                        help="include frame-level gains, wall time, threshold and deadline metrics")
    args = parser.parse_args()
    try:
        compare = summarize_iterative if args.iterative else summarize
        compare(read_run(args.legacy), read_run(args.soft))
    except (ValueError, KeyError) as error:
        parser.error(str(error))


if __name__ == "__main__":
    main()
