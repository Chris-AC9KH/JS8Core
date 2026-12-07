#!/usr/bin/env python3
"""Summarize the paired CSV from js8core-alternate-sic-test --benchmark/--realtime."""

import argparse
import csv
import math
from collections import defaultdict
from statistics import median


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("csv_file")
    args = parser.parse_args()
    groups = defaultdict(list)
    with open(args.csv_file, newline="") as source:
        for row in csv.DictReader(source):
            groups[row["mode"], row["policy"]].append(row)

    print("| Mode | Policy | Correct | False | Lost | Gained | Primary changed | "
          "Candidates | LDPC | Budget stops | p50 ms | p95 ms | Scratch MiB |")
    print("|---|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|")
    for (mode, policy), rows in sorted(groups.items()):
        counts = [sum(int(row[key]) for row in rows) for key in
                  ("known", "incorrect", "baseline_only", "alternate_only", "primary_equal",
                   "candidates", "ldpc")]
        correct, false, lost, gained, equal, candidates, ldpc = counts
        times = sorted(float(row["total_ms"]) for row in rows)
        budget_stops = sum(row["skip"] == "4" for row in rows)
        scratch = max(int(row["scratch_decoder_bytes"]) for row in rows) / 1024**2
        p95 = times[math.ceil(0.95 * len(times)) - 1]
        print(f"| {mode} | {policy} | {correct} | {false} | {lost} | {gained} | "
              f"{len(rows) - equal} | {candidates} | {ldpc} | {budget_stops} | "
              f"{median(times):.2f} | {p95:.2f} | {scratch:.2f} |")


if __name__ == "__main__":
    main()
