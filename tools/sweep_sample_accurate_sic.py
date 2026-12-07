#!/usr/bin/env python3
"""Aggregate full-rate SIC timing benchmark CSV rows into a recommendation.

The benchmark executable emits one CSV row per (scenario, seed, radius, block,
policy, adaptive) combination. A radius of zero runs the refinement scorer
without a search, so it reports the decoder's baseline start. This script
compares every refined radius against that baseline on the same audio and
summarizes timing error, frame recovery, cancellation depth, reconstruction
error, distortion, and refinement overhead.

Usage:
  sweep_sample_accurate_sic.py --csv-dir build/timing-bench [--markdown out.md]

The script is read-only with respect to the decoder; it only reads CSV files.
"""

import argparse
import csv
import os
import statistics
from collections import defaultdict


def load_rows(csv_dir):
    rows = []
    for name in sorted(os.listdir(csv_dir)):
        if not name.endswith(".csv"):
            continue
        path = os.path.join(csv_dir, name)
        with open(path, newline="") as handle:
            for row in csv.DictReader(handle):
                rows.append(row)
    return rows


def to_int(row, key):
    return int(row[key])


def to_float(row, key):
    return float(row[key])


def group(rows):
    # key -> list of rows across seeds
    grouped = defaultdict(list)
    for row in rows:
        key = (
            row["mode"],
            row["scenario"],
            row["policy"],
            row["multiplier"],
            row["adaptive"],
            row["block"],
            row["radius"],
        )
        grouped[key].append(row)
    return grouped


def summarize(grouped):
    # For each (mode, scenario, policy, block), compare radii against radius 0.
    results = []
    seen = set()
    for (mode, scenario, policy, multiplier, adaptive, block, radius), rows in grouped.items():
        base_key = (mode, scenario, policy, multiplier, adaptive, block, "0.00")
        if base_key not in grouped:
            continue
        base = grouped[base_key]
        base_frames = statistics.mean(to_int(r, "frames") for r in base)
        base_mask = statistics.mean(to_int(r, "decoded_mask") for r in base)
        base_cancel = statistics.mean(to_float(r, "cancel_db") for r in base)
        base_recon = statistics.mean(to_float(r, "recon_error") for r in base)
        base_distortion = statistics.mean(to_float(r, "distortion") for r in base)
        base_original_error = statistics.mean(to_int(r, "original_error") for r in base)

        refined_error = statistics.mean(to_int(r, "refined_error") for r in rows)
        max_refined_error = max(to_int(r, "refined_error") for r in rows)
        frames = statistics.mean(to_int(r, "frames") for r in rows)
        mask = statistics.mean(to_int(r, "decoded_mask") for r in rows)
        cancel = statistics.mean(to_float(r, "cancel_db") for r in rows)
        recon = statistics.mean(to_float(r, "recon_error") for r in rows)
        distortion = statistics.mean(to_float(r, "distortion") for r in rows)
        overhead = statistics.mean(to_int(r, "timing_elapsed_us") for r in rows)
        corrected = statistics.mean(to_int(r, "timing_corrected") for r in rows)
        rejected = statistics.mean(to_int(r, "timing_rejected") for r in rows)
        skipped = statistics.mean(to_int(r, "timing_skipped") for r in rows)

        key = (mode, scenario, policy, multiplier, adaptive, block, radius)
        if key in seen:
            continue
        seen.add(key)
        results.append(
            {
                "mode": mode,
                "scenario": scenario,
                "policy": policy,
                "adaptive": adaptive,
                "block": block,
                "radius": radius,
                "original_error": base_original_error,
                "refined_error": refined_error,
                "max_refined_error": max_refined_error,
                "frames_delta": frames - base_frames,
                "mask_delta": mask - base_mask,
                "cancel_delta": cancel - base_cancel,
                "recon_ratio": recon / base_recon if base_recon else 0.0,
                "distortion_delta": distortion - base_distortion,
                "overhead_us": overhead,
                "corrected": corrected,
                "rejected": rejected,
                "skipped": skipped,
            }
        )
    return results


def recommend(results):
    # Per mode, aggregate every timing-sensitive scenario for each (radius,
    # block) and choose the combination that minimizes mean refined timing error
    # without losing frames. Channel-distorted scenarios (drift, doppler,
    # multipath) are excluded because the decoder's estimate is already poor and
    # the nominal start does not capture the dominant propagation path.
    timing_scenarios = {
        "single", "pair-10db", "pair-20db", "pair-30db", "pair-40db",
        "crowded-3", "crowded-5", "near-co-channel", "fading",
    }
    by_mode = defaultdict(lambda: defaultdict(list))
    for row in results:
        if (
            row["policy"] == "0"
            and row["adaptive"] == "0"
            and row["scenario"] in timing_scenarios
        ):
            by_mode[row["mode"]][(row["radius"], row["block"])].append(row)

    recommendations = {}
    for mode, combos in by_mode.items():
        candidates = []
        for (radius, block), rows in combos.items():
            if radius == "0.00":
                continue
            # Only scenarios where the baseline actually had a timing error to
            # correct; noise-only fixtures have nothing to refine.
            active = [row for row in rows if row["original_error"] > 0]
            if not active:
                continue
            candidates.append(
                {
                    "radius": radius,
                    "block": block,
                    "refined_error": statistics.mean(r["refined_error"] for r in active),
                    "original_error": statistics.mean(r["original_error"] for r in active),
                    "frames_delta": statistics.mean(r["frames_delta"] for r in active),
                    "cancel_delta": statistics.mean(r["cancel_delta"] for r in active),
                    "overhead_us": statistics.mean(r["overhead_us"] for r in active),
                }
            )
        if not candidates:
            continue
        viable = [
            row
            for row in candidates
            if row["frames_delta"] >= 0.0
        ]
        if not viable:
            viable = candidates
        best = min(
            viable,
            key=lambda row: (
                row["refined_error"],
                -row["cancel_delta"],
                row["overhead_us"],
            ),
        )
        recommendations[mode] = best
    return recommendations


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--csv-dir", required=True)
    parser.add_argument("--markdown")
    args = parser.parse_args()

    rows = load_rows(args.csv_dir)
    if not rows:
        raise SystemExit(f"no CSV rows found in {args.csv_dir}")
    grouped = group(rows)
    results = summarize(grouped)
    recommendations = recommend(results)

    lines = []
    lines.append("# Full-rate SIC timing refinement benchmark summary\n")
    lines.append(f"Rows analyzed: {len(rows)}; combinations: {len(results)}\n")
    lines.append("## Per-mode recommendation\n")
    lines.append("| Mode | Radius (downsampled) | Block | Mean baseline error | Mean refined error | Cancel gain (dB) | Overhead (us) |")
    lines.append("|---|---|---|---|---|---|---|")
    for mode in sorted(recommendations):
        row = recommendations[mode]
        lines.append(
            f"| {mode} | {row['radius']} | {row['block']} | {row['original_error']:.2f} | "
            f"{row['refined_error']:.2f} | {row['cancel_delta']:.2f} | {row['overhead_us']:.0f} |"
        )

    lines.append("\n## Scenario detail (fixed filter, block 4)\n")
    lines.append("| Mode | Scenario | Radius | Refined error | Frames delta | Cancel gain (dB) | Overhead (us) |")
    lines.append("|---|---|---|---|---|---|---|")
    for row in sorted(
        results,
        key=lambda r: (r["mode"], r["scenario"], float(r["radius"])),
    ):
        if row["policy"] != "0" or row["adaptive"] != "0" or row["block"] != "4":
            continue
        lines.append(
            f"| {row['mode']} | {row['scenario']} | {row['radius']} | "
            f"{row['refined_error']:.2f} | {row['frames_delta']:+.2f} | "
            f"{row['cancel_delta']:.2f} | {row['overhead_us']:.0f} |"
        )

    text = "\n".join(lines) + "\n"
    if args.markdown:
        with open(args.markdown, "w") as handle:
            handle.write(text)
    print(text)


if __name__ == "__main__":
    main()
