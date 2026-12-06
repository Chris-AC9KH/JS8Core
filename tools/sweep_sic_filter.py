#!/usr/bin/env python3
"""Run the speed-dependent SIC subtraction-filter benchmark across submodes and
summarize it.

For each submode the benchmark sweeps the symbol-duration multiplier (0 meaning
the established fixed-length baseline) over a set of synthetic crowding,
power-difference, and propagation scenarios and several noise seeds. This script
collects the raw CSV rows, then reports, per (submode, scenario, multiplier):

  - mean decoded frames and the rescue / loss counts against the baseline
    (multiplier 0) on the same seed,
  - mean cancellation depth (more negative is deeper),
  - mean in-support reconstruction error and unrelated-signal distortion
    (both lower is better),
  - false decodes and median / 95th-percentile processing time.

It also emits a per-submode recommendation: the multiplier that maximises the
net recovered frames while keeping distortion and false decodes at the baseline
level. Synthetic fixtures only: the repository carries no recorded live-traffic
audio, so the crowded-band and propagation-model rows in the task spec are
approximated by the synthetic scenarios, not measured directly.
"""

import argparse
import csv
import statistics
import subprocess
from collections import defaultdict
from pathlib import Path


SUBMODES = ("A", "B", "C", "E", "I")


def run(benchmark, path, *args):
    with path.open("w") as output:
        subprocess.run([str(benchmark), *map(str, args)], stdout=output, check=True)
    with path.open(newline="") as data:
        return list(csv.DictReader(data))


def baseline_masks(rows):
    """(scenario, seed) -> decoded mask under the fixed-length baseline."""
    return {(row["scenario"], row["seed"]): int(row["decoded_mask"])
            for row in rows if float(row["multiplier"]) == 0.0}


def summarize(mode, rows, base):
    """Aggregate one submode's raw rows into per-(scenario, multiplier) rows."""
    groups = defaultdict(list)
    for row in rows:
        groups[(row["scenario"], float(row["multiplier"]))].append(row)

    scenarios = list(dict.fromkeys(row["scenario"] for row in rows))
    multipliers = sorted({float(row["multiplier"]) for row in rows})
    summaries = []
    for scenario in scenarios:
        for multiplier in multipliers:
            group = groups.get((scenario, multiplier))
            if not group:
                continue
            gained = lost = 0
            for row in group:
                mask = int(row["decoded_mask"])
                prior = base.get((scenario, row["seed"]), 0)
                gained += bin(mask & ~prior).count("1")
                lost += bin(prior & ~mask).count("1")
            timings = [float(row["wall_ms"]) for row in group]
            p95 = (statistics.quantiles(timings, n=100, method="inclusive")[94]
                   if len(timings) >= 2 else timings[0])
            summaries.append({
                "submode": mode,
                "scenario": scenario,
                "multiplier": f"{multiplier:.2f}",
                "filter_samples": group[0]["filter_samples"],
                "filter_ms": group[0]["filter_ms"],
                "windows": len(group),
                "frames": round(sum(int(row["frames"]) for row in group) / len(group), 3),
                "gained": gained,
                "lost": lost,
                "net": gained - lost,
                "false_decodes": sum(int(row["false_decodes"]) for row in group),
                "cancel_db": round(sum(float(row["cancel_db"]) for row in group) / len(group), 2),
                "recon_error": round(sum(float(row["recon_error"]) for row in group) / len(group), 3),
                "distortion": round(sum(float(row["distortion"]) for row in group) / len(group), 3),
                "median_wall_ms": round(statistics.median(timings), 3),
                "p95_wall_ms": round(p95, 3),
            })
    return summaries


def recommend(mode_summaries):
    """Recommend the multiplier that best preserves weak signals and cancellation.

    The task's goal is to expose weaker overlapping transmissions without
    removing unrelated weak signals (§4, §10). A multiplier is eligible only if
    it introduces no false decodes beyond the baseline and does not lose net
    frames. Among eligible multipliers we score by how little it distorts
    unrelated signals (distortion relative to the baseline, averaged over
    scenarios) and how deep it cancels (cancellation depth relative to the
    baseline); the lowest combined penalty wins, ties breaking toward the
    shorter filter (less zero-padding edge bias, lower cost). The baseline
    (multiplier 0) is included as a candidate, so a result of 0.00 means the
    sweep found no longer filter that beat the established fixed-length filter.
    """
    by_multiplier = defaultdict(list)
    for row in mode_summaries:
        by_multiplier[float(row["multiplier"])].append(row)

    baseline_rows = by_multiplier.get(0.0, [])
    baseline_false = sum(int(row["false_decodes"]) for row in baseline_rows)
    baseline_distortion = {row["scenario"]: float(row["distortion"]) for row in baseline_rows}
    baseline_cancel = {row["scenario"]: float(row["cancel_db"]) for row in baseline_rows}

    def score(rows):
        false = sum(int(row["false_decodes"]) for row in rows)
        net = sum(int(row["net"]) for row in rows)
        if false > baseline_false or net < 0:
            return None
        # Mean distortion ratio and cancellation-depth delta versus the baseline.
        ratios = [float(row["distortion"]) / baseline_distortion[row["scenario"]]
                  for row in rows if row["scenario"] in baseline_distortion
                  and baseline_distortion[row["scenario"]] > 0]
        cancel_delta = [float(row["cancel_db"]) - baseline_cancel[row["scenario"]]
                        for row in rows if row["scenario"] in baseline_cancel]
        dist_penalty = sum(ratios) / len(ratios) if ratios else 99.0
        # Positive cancel_delta means shallower cancellation than the baseline.
        cancel_penalty = sum(cancel_delta) / len(cancel_delta) if cancel_delta else 0.0
        return dist_penalty + max(cancel_penalty, 0.0)

    candidates = []
    for multiplier, rows in by_multiplier.items():
        value = score(rows)
        if value is not None:
            candidates.append((multiplier, value))
    if not candidates:
        return ("", "no multiplier preserved weak signals without frame loss")
    # Lowest penalty; tie-break toward the shorter (cheaper) filter.
    candidates.sort(key=lambda item: (item[1], item[0]))
    best = candidates[0]
    if best[0] == 0.0:
        return ("0.00", "baseline best: no longer filter beat the fixed-length filter")
    return (f"{best[0]:.2f}",
            f"lowest distortion/cancellation penalty ({best[1]:.3f}) without frame loss")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("benchmark", type=Path)
    parser.add_argument("output", type=Path)
    parser.add_argument("--seeds", type=int, default=5, help="noise seeds per scenario")
    parser.add_argument("--modes", nargs="+", choices=SUBMODES, default=list(SUBMODES))
    parser.add_argument("--scenario", help="restrict to one scenario name")
    args = parser.parse_args()
    args.output.mkdir(parents=True, exist_ok=True)
    benchmark = args.benchmark.resolve()

    detail_path = args.output / "sic-filter-sweep.csv"
    summary_path = args.output / "sic-filter-summary.csv"
    recommendation_path = args.output / "sic-filter-recommendations.csv"

    options = ["--seeds", str(args.seeds)]
    if args.scenario:
        options += ["--scenario", args.scenario]

    all_summaries = []
    detail_fields = None
    with detail_path.open("w", newline="") as detail:
        detail_writer = None
        for mode in args.modes:
            rows = run(benchmark, detail_path.with_suffix(".tmp.csv"), "--mode", mode, *options)
            if detail_writer is None:
                detail_fields = list(rows[0].keys())
                detail_writer = csv.DictWriter(detail, fieldnames=detail_fields)
                detail_writer.writeheader()
            detail_writer.writerows(rows)
            base = baseline_masks(rows)
            all_summaries.extend(summarize(mode, rows, base))

    with summary_path.open("w", newline="") as output:
        writer = csv.DictWriter(output, fieldnames=list(all_summaries[0].keys()))
        writer.writeheader()
        writer.writerows(all_summaries)

    with recommendation_path.open("w", newline="") as output:
        writer = csv.writer(output)
        writer.writerow(["submode", "recommended_multiplier", "rationale"])
        for mode in args.modes:
            mode_summaries = [row for row in all_summaries if row["submode"] == mode]
            multiplier, rationale = recommend(mode_summaries)
            writer.writerow([mode, multiplier, rationale])

    detail_path.with_suffix(".tmp.csv").unlink(missing_ok=True)
    print(f"wrote {detail_path.name}, {summary_path.name}, {recommendation_path.name}")
    for mode in args.modes:
        multiplier, rationale = recommend(
            [row for row in all_summaries if row["submode"] == mode])
        print(f"  submode {mode}: recommended multiplier {multiplier or 'none'} ({rationale})")


if __name__ == "__main__":
    main()