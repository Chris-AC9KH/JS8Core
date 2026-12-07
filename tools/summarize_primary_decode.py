#!/usr/bin/env python3
"""Summarize the primary decode benchmark CSVs and macOS time -l output."""

import argparse
import csv
import json
import math
import pathlib
import re
import statistics
from collections import defaultdict


def percentiles(samples):
    samples = sorted(samples)
    if not samples:
        return None

    def rank(fraction):
        return samples[math.ceil(fraction * len(samples)) - 1]

    return {
        "count": len(samples),
        "p50": statistics.median(samples),
        "p95": rank(0.95),
        "p99": rank(0.99),
        "max": samples[-1],
    }


def read_csv(path):
    with path.open(newline="") as source:
        rows = list(csv.DictReader(source))
    if not rows:
        raise ValueError(f"{path}: no measurement rows")
    return rows


def resources(directory, name):
    path = directory / f"{name}.time"
    if not path.is_file():
        return {}
    data = path.read_text()
    rss = re.search(r"(\d+)\s+maximum resident set size", data)
    timings = re.search(r"([\d.]+) real\s+([\d.]+) user\s+([\d.]+) sys", data)
    return {
        "peak_rss_bytes": int(rss[1]) if rss else None,
        "wall_seconds": float(timings[1]) if timings else None,
        "process_cpu_seconds": float(timings[2]) + float(timings[3]) if timings else None,
    }


def policy_summary(rows):
    def metric(key):
        return (int(row[key]) for row in rows)

    summary = {
        "correct": sum(metric("known")),
        "incorrect": sum(metric("incorrect")),
        "windows": len(rows),
        "first_frame_us": percentiles(value for value in metric("first_us") if value >= 0),
        "completion_us": percentiles(metric("completion_us")),
        "process_cpu_us": percentiles(metric("cpu_us")),
        "unresolved": sum(metric("unresolved")),
        "reports_by_path": {
            path: sum(metric(f"{path}_recovered"))
            for path in ("secondary", "tracking", "iterative", "alternate")
        },
        "primary_stage_us": {
            stage: percentiles(metric(f"{stage}_us"))
            for stage in ("acquire", "fine", "demap", "bp", "sic", "handoff")
        } if rows[0]["policy"].startswith(("primary", "tiered", "deep")) else None,
        "timing_refinement": {
            "attempts": sum(metric("timing_attempts")),
            "window_us_when_attempted": percentiles(
                int(row["timing_us"]) for row in rows if int(row["timing_attempts"]) > 0
            ),
        },
        "ordinary_bp_passes": [
            {
                "pass": index,
                "attempts": sum(metric(f"bp{index}_attempts")),
                "accepted_codewords": sum(metric(f"bp{index}_decodes")),
                "total_us": sum(metric(f"bp{index}_us")),
            }
            for index in range(1, 6)
        ] if rows[0]["policy"].startswith(("primary", "tiered", "deep")) else None,
    }
    if rows[0]["policy"].startswith(("tiered", "deep")):
        summary["enhanced"] = {
            "duration_us": percentiles(metric("enhanced_us")),
            "windows_budget_expired": sum(metric("enhanced_expired"))
            if "enhanced_expired" in rows[0] else None,
            "candidates_attempted": sum(metric("enhanced_candidates")),
            "cancellations_replayed": sum(metric("enhanced_replays")),
            "correct_recoveries": sum(metric("enhanced_correct")),
            "reports_by_strategy": {
                strategy: sum(metric(f"enhanced_{strategy}"))
                for strategy in ("coherent", "osd", "whitening", "quadratic", "sequence",
                                 "ldpc", "aided", "iterative")
            },
        }
    if rows[0]["policy"].startswith("deep"):
        summary["deep"] = {
            "duration_us": percentiles(metric("deep_us")),
            "windows_budget_expired": sum(metric("deep_expired")),
            "correct_recoveries": sum(metric("deep_correct")),
            **{
                key: sum(metric(f"deep_{key}"))
                for key in ("tracking_attempts", "costas_attempts", "filter_replays",
                            "adaptive_replays")
            },
            "reports_by_strategy": {
                strategy: sum(metric(f"deep_{strategy}"))
                for strategy in ("tracking", "tracked_sic", "costas", "alternate", "adaptive")
            },
        }
    return summary


def by_policy(rows):
    policies = defaultdict(list)
    for row in rows:
        policies[row["policy"]].append(row)
    return policies


def summarize_capture(directory, name):
    path = directory / f"{name}.csv"
    with path.open(newline="") as source:
        sections = source.read().splitlines()
    summary_line = next(i for i, line in enumerate(sections) if line.startswith("summary,"))
    rows = list(csv.DictReader(sections[:summary_line]))
    summary = next(csv.DictReader(sections[summary_line:summary_line + 2]))
    modes = next(csv.DictReader(sections[summary_line + 2:summary_line + 4]))
    summary.pop("summary")
    modes.pop("correct_by_mode")
    return {
        **{key: int(value) for key, value in summary.items()},
        "correct_by_mode": {mode: int(count) for mode, count in modes.items()},
        **resources(directory, name),
        "scheduling": {
            "queue_us": percentiles(int(row["queue_us"]) for row in rows),
            "snapshot_copy_us": percentiles(int(row["copy_us"]) for row in rows),
            "first_frame_us": percentiles(int(row["first_us"]) for row in rows if int(row["first_us"])),
            "completion_us": percentiles(int(row["completion_us"]) for row in rows),
            "coalesced": sum(int(row["coalesced"]) for row in rows),
            "superseded_windows": sum(int(row["superseded"]) for row in rows),
            **{
                key: max(int(row[key]) for row in rows)
                for key in ("overlap_total", "queue_depth", "overwritten_total",
                            "discontinuities_total", "invalidated_pending_total",
                            "epoch_canceled_total", "session_canceled_total")
            },
        } if rows else None,
    }


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("directory", type=pathlib.Path)
    output = parser.parse_args().directory
    results = {}
    for name in ("baseline", "refactored", "strategies", "noise", "recovery"):
        path = output / f"{name}.csv"
        if not path.is_file():
            continue
        policies = by_policy(read_csv(path))
        results[name] = {
            **resources(output, name),
            "policies": {
                policy: policy_summary(rows) for policy, rows in policies.items()
            },
        }
        if name == "refactored":
            modes = defaultdict(list)
            for row in policies["primary"]:
                modes[row["mode"]].append(row)
            results[name]["primary_by_mode"] = {
                mode: policy_summary(rows) for mode, rows in modes.items()
            }
        if name in ("refactored", "recovery"):
            if "tiered-250" in policies and "known_mask" in policies["tiered-250"][0]:
                def measured_frames(policy):
                    return {
                        (row["mode"], row["scenario"], row["seed"]): int(row["known_mask"])
                        for row in policies[policy]
                    }

                legacy = measured_frames("legacy")
                primary = measured_frames("primary")
                tiered = measured_frames("tiered-250")
                results[name]["frame_identity_comparison"] = {
                    "legacy_only_vs_primary": sum(
                        (value & ~primary[key]).bit_count() for key, value in legacy.items()
                    ),
                    "legacy_only_vs_tiered": sum(
                        (value & ~tiered[key]).bit_count() for key, value in legacy.items()
                    ),
                    "tiered_only_vs_legacy": sum(
                        (value & ~legacy[key]).bit_count() for key, value in tiered.items()
                    ),
                }
                if "deep-250" in policies:
                    deep = measured_frames("deep-250")
                    results[name]["frame_identity_comparison"].update({
                        "legacy_only_vs_deep": sum(
                            (value & ~deep[key]).bit_count() for key, value in legacy.items()
                        ),
                        "deep_only_vs_legacy": sum(
                            (value & ~legacy[key]).bit_count() for key, value in deep.items()
                        ),
                        "deep_only_vs_tier2": sum(
                            (value & ~tiered[key]).bit_count() for key, value in deep.items()
                        ),
                    })
        if name == "strategies":
            def key(row):
                return row["mode"], row["scenario"], row["seed"]

            reference = {key(row): row for row in policies["legacy"]}
            results[name]["paired_ablations"] = {}
            for policy, rows in policies.items():
                if policy == "legacy":
                    continue
                paired = [(reference[key(row)], row) for row in rows]
                results[name]["paired_ablations"][policy] = {
                    "net_correct_with_strategy": sum(
                        int(enabled["known"]) - int(disabled["known"]) for enabled, disabled in paired
                    ),
                    "net_wall_us_with_strategy": percentiles(
                        int(enabled["completion_us"]) - int(disabled["completion_us"])
                        for enabled, disabled in paired
                    ),
                }
    results["capture"] = {
        name: summarize_capture(output, name)
        for name in ("capture-primary", "capture-legacy", "capture-pressure",
                     "capture-enhanced", "capture-tiered", "capture-tiered-pressure")
        if (output / f"{name}.csv").is_file()
    }
    wav = output / "wav-results.json"
    if wav.is_file():
        results["wav"] = json.loads(wav.read_text())
    print(json.dumps(results, indent=2))


if __name__ == "__main__":
    main()
