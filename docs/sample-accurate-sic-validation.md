# Sample-accurate SIC timing refinement

`EngineConfig::sample_accurate_sic` (default `true`) and
`DecodeParams::sample_accurate_sic` (default `true`) enable bounded full-rate
(12 kHz) timing refinement of the ordinary reconstructed-signal subtraction start
index before cancelling a validated frame. Set `sample_accurate_sic` to `false`
to preserve the established downsampled-grid start
(`best_time * Mode::downsample_factor`) exactly.

Two tuning parameters accompany the option (on both `EngineConfig` and
`DecodeParams`):

- `sample_accurate_sic_search_radius` (default `1.0f`): search half-width in
  downsampled samples, clamped to `[0.0f, 8.0f]` (non-finite or negative values
  fall back to `1.0f`) and converted to full-rate samples as
  `std::lround(radius * Mode::downsample_factor)`.
- `sample_accurate_sic_block_symbols` (default `4`): symbols per correlation
  block, clamped to `[1, 8]`.

Only the ordinary subtraction start index (`start`) is refined. Candidate
acquisition, Costas sync, LDPC decoding, frame-validation thresholds, adaptive
and tracked cancellation algorithms, and subtraction ordering are unchanged.

## Refinement algorithm and guardrails

`decoder::refine_full_rate_timing()` (`src/decoder/full_rate_timing.cpp`)
scores integer-sample delays around `original_start` against the current
residual audio (clamped to `contiguous_samples_` so ring-buffer wrap points are
never treated as contiguous audio):

1. **Block correlation:** The 79-symbol reference waveform from
   `make_reference()` is partitioned into contiguous Costas/sync blocks and
   data blocks of up to `block_symbols` symbols (never crossing Costas/data
   boundaries). For each candidate delay, a per-block complex gain makes the
   coherence score insensitive to unknown carrier phase, fading, and slow
   drift.
2. **Guardrails in `legacy_decoder.cpp`:**
   - `agreement_tolerance = std::max(1, Mode::downsample_factor / 8)`
   - `peak_separation = std::max(1, radius_samples / 2)`
   - `min_improvement = 0.001` (mean coherence improvement over delay zero)
   - `min_support = 0.5` (weighted fraction of data blocks agreeing on the
     chosen delay)
   - `min_data_score = 0.01` (mean data-block coherence at the chosen delay)
   - Any ambiguous peak, insufficient support, insufficient improvement, or
     denied `DecodeControl` budget/cancellation leaves `start` untouched.

## Diagnostics

- `events::SampleAccurateSicStats` (published in
  `events::DecodeFinished::sample_accurate_sic`, one entry per submode slot
  A, B, C, E, I) reports `attempts`, `corrected`, `unchanged`, `rejected`,
  `budget_skipped`, `elapsed_us`, and the most recent `last_correction_samples`,
  `last_correction_ms`, `last_score_before`, `last_score_after`, and
  `last_confidence`.
- `DecodeState::sic_timing_out` (an optional `std::array<std::vector<SicTimingRecord>*, 5>`
  of null pointers by default, zero overhead when unused) records per-frame
  `SicTimingRecord` entries for tests and benchmarks.

## Reproduce

```sh
cmake -S . -B build -DCMAKE_BUILD_TYPE=RelWithDebInfo -DBUILD_TESTING=ON
cmake --build build --target js8core-full-rate-timing-test js8core-sample-accurate-sic-test js8core-sample-accurate-sic-benchmark
ctest --test-dir build -R '^(js8core-full-rate-timing|js8core-sample-accurate-sic)$' --output-on-failure
./build/js8core-sample-accurate-sic-benchmark --mode A --adaptive 0 --policy 0 --out /path/to/A-fixed.csv
python3 tools/sweep_sample_accurate_sic.py --csv-dir /path/to/csvs --markdown /path/to/summary.md
```

Synthetic fixtures only: the repository carries no recorded live-traffic audio,
so crowded-band, fading, Doppler, drift, and multipath conditions are
approximated by synthetic scenarios.

## Deterministic tests

- `tools/full_rate_timing_test.cpp`: unit tests for
  `decoder::refine_full_rate_timing()` covering sub-grid delay recovery,
  zero-delay pass-through, ambiguity/noise rejection, ring-buffer boundary
  clamping, and `DecodeControl` cancellation.
- `tools/sample_accurate_sic_test.cpp`: end-to-end decoder tests using
  independently encoded JS8 frames and portable Box–Muller noise
  (`tools/portable_noise.hpp`). Covers single strong, strong-over-weak,
  near-co-channel, crowded bands, fading, drift, Doppler, multipath, partial
  frames, truncated buffer boundaries, noise-only audio, and a pinned
  weak-frame rescue fixture:
  - **Pinned rescue (`pair-30db`, submode B, seed `0x51a701`):** strong frame
    (`5000` at 1500 Hz, 0.55 s) and weak frame (`~158.1` / -30 dB at 1620 Hz,
    2.0 s) in `noise_sigma = 1200`. Under the fixed baseline, the weak frame
    (`WEAK-ECHO---`) is missed; with `sample_accurate_sic = true`, refinement
    deepens cancellation of the strong frame and the weak frame is decoded.

## Benchmark sweep

The benchmark (`tools/sample_accurate_sic_benchmark.cpp`, `RelWithDebInfo`
build, 7,956 total rows across 3 seeds per scenario) sweeps search radii
`{0.00, 0.50, 1.00, 2.00, 4.00}` (`0.00` = baseline without search) and block
sizes `{1, 2, 4, 8}` across submodes A, B, C, E, and I.

### Standard, overlap, and fading scenarios (fixed filter, `block = 4`)

Aggregating over the nine non-channel-distorted / fading scenarios (`single`,
`pair-10db`, `pair-20db`, `pair-30db`, `pair-40db`, `near-co-channel`,
`crowded-3`, `crowded-5`, `fading`) with `policy = 0` and `adaptive = 0`:

| Mode | Baseline err (samples) | `r=1.00` err (samples) | Cancel dB (base → `r=1.00`) | Frames (base → `r=1.00`) | Median wall ms (base → `r=1.00`) |
|---|---:|---:|---:|---:|---:|
| A | 51.11 | 5.26 | -46.49 → -59.66 (-13.17 dB) | 54 → 54 | 30.2 → 50.3 |
| B | 57.78 | 1.11 | -25.05 → -53.13 (-28.08 dB) | 52 → 53 | 23.2 → 40.0 |
| C | 25.93 | 0.89 | -48.03 → -54.72 (-6.69 dB) | 42 → 45 | 17.4 → 22.1 |
| E | 88.89 | 4.41 | -48.90 → -63.05 (-14.15 dB) | 54 → 54 | 52.6 → 97.7 |
| I | 24.00 | 0.41 | -12.33 → -43.52 (-31.19 dB) | 31 → 45 | 13.9 → 15.8 |

At `r = 2.00` and `r = 4.00`, C improves slightly further to `0.59` samples
(`-54.85 dB`) and I to `0.30` samples (`-43.59 dB`), while A (`6.59`), B
(`1.59`), and E (`4.85`) are slightly worse than `r = 1.00`.

### Block-symbol sweep (`r = 1.00`, standard/overlap/fading)

| Mode | `block = 1` err / cancel dB | `block = 2` err / cancel dB | `block = 4` err / cancel dB | `block = 8` err / cancel dB |
|---|---|---|---|---|
| A | 13.74 / -46.49 | 3.04 / -59.73 | 5.26 / -59.66 | 9.11 / -59.73 |
| B | 6.93 / -28.42 | 2.11 / -53.13 | 1.11 / -53.13 | 1.81 / -53.13 |
| C | 2.44 / -47.60 | 1.22 / -54.78 | 0.89 / -54.72 | 0.93 / -54.72 |
| E | 20.70 / -48.90 | 9.22 / -63.02 | 4.41 / -63.05 | 8.89 / -63.01 |
| I | 10.11 / -19.89 | 1.11 / -43.48 | 0.41 / -43.52 | 1.48 / -43.49 |

`block = 1` underperforms because a single-symbol pure tone has no sub-symbol
timing feature. `block = 4` is the best overall default across B, C, E, and I
(and matches `block = 2` cancellation depth in A).

### Interaction with speed-dependent SIC filter (`policy = 1`)

Enabling `speed_dependent_sic_filter = true` alongside `sample_accurate_sic`
retains the timing-error reduction (e.g. B `57.78 → 1.15`, C `25.93 → 0.89`,
I `24.00 → 0.41`) and recovers the same extra frames in B (`48 → 53`), C
(`39 → 45`), and I (`31 → 45`), though absolute cancellation depth remains
shallower than with the fixed 1400-tap filter (consistent with
[speed-dependent SIC filter validation](sic-filter-length-validation.md)).

### Interaction with adaptive interference cancellation (`adaptive = 1`)

Adaptive cancellation (`src/decoder/adaptive_sic.cpp`) runs *after* ordinary
subtraction and skips `propose_adaptive_cancellation()` whenever
`fixed_cancellation_sufficient()` returns `true` (requiring >30 dB matched
suppression and >10 dB broadband suppression).

| Mode | Scenario subset | `r = 0.00` cancel dB / wall ms | `r = 1.00` cancel dB / wall ms | Frames (`0.00 → 1.00`) |
|---|---|---|---|---|
| A | Standard/overlap/fading | -90.41 / 52.1 | -74.43 / 71.4 | 54 → 54 |
| A | All (excl. `noise-only`) | -75.41 / 52.6 | -64.41 / 71.9 | 72 → 72 |
| E | Standard/overlap/fading | -93.76 / 94.4 | -63.05 / 143.6 | 54 → 54 |
| E | All (excl. `noise-only`) | -73.80 / 92.8 | -50.77 / 136.8 | 69 → 69 |

Because sample-accurate timing pushes ordinary subtraction past the
`fixed_cancellation_sufficient()` threshold in most standard scenarios, adaptive
refinement is skipped more often, leaving ordinary subtraction's depth (-63 to
-74 dB) instead of adaptive's (-90+ dB), with identical frame counts and
comparable distortion (`1.834e+11` vs `1.839e+11` in A; `3.974e+11` vs
`3.968e+11` in E) while adding ~19–49 ms of refinement wall time per decode.

## Known limitations

- **Overhead and adaptive interaction:** Enabling `sample_accurate_sic` adds
  ~2 ms (I), ~4–5 ms (C), ~16–20 ms (B/A), and ~46–49 ms (E) of refinement
  wall time per pass and interacts with `adaptive_sic` by bypassing adaptive
  refinement when ordinary subtraction becomes sufficient.
- **Channel-impaired scenarios:** Under synthetic `doppler`, `drift`, and
  `multipath` (`policy = 0`, `adaptive = 0`, `block = 4`), timing error
  improvements are smaller or mixed (for example, A `multipath` mean error
  moves from `480.0` to `1001.0` samples even though cancellation depth improves
  from `-18.75 dB` to `-29.95 dB`, and A `drift` moves from `60.0` to `99.0`
  samples), while frame counts are unchanged in A/B/C/E and increase in I
  (`3 → 6` in `doppler` and `drift`, `5 → 6` in `multipath`).
- **Noise-only safety:** Zero decodes and zero accepted timing corrections
  across all submodes in `noise-only`.

## Regression

Full CTest passes with `sample_accurate_sic` enabled by default, and both
`js8core-full-rate-timing` and `js8core-sample-accurate-sic` pass.
