#!/usr/bin/env python3
"""Run paired LDPC damping benchmarks; write one CSV per configuration."""

import argparse
import csv
import statistics
import subprocess
from pathlib import Path


ALPHAS = ("0.00", "0.05", "0.10", "0.15", "0.20", "0.30", "0.40", "0.50")


def run(benchmark, path, *args):
    with path.open("w") as output:
        subprocess.run([str(benchmark), *map(str, args)], stdout=output, check=True)
    with path.open(newline="") as data:
        return list(csv.DictReader(data))


def index_audio(rows):
    return {(row["mode"], row["case"], row["seed"]): row for row in rows}


def summarize_audio(rows, baseline):
    if rows.keys() != baseline.keys():
        raise ValueError("audio sweep rows do not match the undamped baseline")
    gained = lost = 0
    for key, row in rows.items():
        mask = int(row["decoded_mask"])
        previous = int(baseline[key]["decoded_mask"])
        gained += bin(mask & ~previous).count("1")
        lost += bin(previous & ~mask).count("1")
    timings = [float(row["wall_ms"]) for row in rows.values()]
    counts = [
        sum(int(row[field]) for row in rows.values())
        for field in ("expected", "decoded", "unexpected", "exhausted")
    ]
    return [
        len(rows), *counts, gained, lost, gained - lost,
        round(statistics.median(timings), 3),
        round(statistics.quantiles(timings, n=100, method="inclusive")[94], 3),
    ]


def awgn_cutoff(rows):
    counts = {}
    for row in rows.values():
        if not row["case"].startswith("awgn-"):
            continue
        snr = int(row["case"].removeprefix("awgn-"))
        correct, expected = counts.get(snr, (0, 0))
        counts[snr] = (correct + int(row["decoded"]), expected + int(row["expected"]))
    points = sorted((snr, correct / expected) for snr, (correct, expected) in counts.items())
    for (low, low_rate), (high, high_rate) in zip(points, points[1:]):
        if low_rate < 0.5 <= high_rate:
            return round(low + (high - low) * (0.5 - low_rate) / (high_rate - low_rate), 2)
    return ""


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("benchmark", type=Path)
    parser.add_argument("output", type=Path)
    parser.add_argument("--bp-trials", type=int, default=2000, help="0 skips the BP sweep")
    parser.add_argument("--audio-trials", type=int, default=3, help="0 skips the audio sweep")
    parser.add_argument("--scenario", help="run one audio case, such as noise")
    parser.add_argument("--budgets", type=int, nargs="+", default=[0, 40])
    parser.add_argument("--alphas", choices=ALPHAS, nargs="+", default=ALPHAS)
    args = parser.parse_args()
    args.output.mkdir(parents=True, exist_ok=True)
    benchmark = args.benchmark.resolve()

    if args.bp_trials:
        for early_abort in (0, 1):
            run(benchmark, args.output / f"bp-early-abort-{early_abort}.csv",
                "bp", args.bp_trials, early_abort)
    if not args.audio_trials:
        return

    alphas = dict.fromkeys(("0.00", *args.alphas))
    with (args.output / "audio-summary.csv").open("w", newline="") as output, \
         (args.output / "audio-awgn-cutoffs.csv").open("w", newline="") as cutoff_output:
        summary = csv.writer(output)
        cutoffs = csv.writer(cutoff_output)
        cutoffs.writerow(["budget_ms", "iterative", "alpha", "mode", "awgn_50_percent_bin_db"])
        summary.writerow([
            "budget_ms", "iterative", "alpha", "windows", "expected", "correct",
            "unexpected", "budget_skipped", "gained", "lost", "net",
            "median_wall_ms", "p95_wall_ms",
        ])
        for budget in args.budgets:
            for iterative in (0, 1):
                for alpha in alphas:
                    path = args.output / f"audio-{budget}ms-iterative-{iterative}-alpha-{alpha}.csv"
                    options = [args.scenario] if args.scenario else []
                    rows = index_audio(run(benchmark, path, "audio", args.audio_trials,
                                           budget, alpha, iterative, *options))
                    if alpha == "0.00":
                        baseline = rows
                    summary.writerow([budget, iterative, alpha, *summarize_audio(rows, baseline)])
                    for mode in sorted({key[0] for key in rows}):
                        mode_rows = {key: row for key, row in rows.items() if key[0] == mode}
                        cutoffs.writerow([budget, iterative, alpha, mode, awgn_cutoff(mode_rows)])
                    output.flush()


if __name__ == "__main__":
    main()
