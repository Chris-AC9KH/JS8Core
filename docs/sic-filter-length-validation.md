# Speed-dependent SIC subtraction filter

`EngineConfig::speed_dependent_sic_filter` (default `true`) and
`DecodeParams::speed_dependent_sic_filter` (default `true`) select the ordinary
reconstructed-signal subtraction filter policy. When enabled, the filter length
is

```cpp
filter_length = std::clamp(
    std::lround(sic_filter_symbol_multiplier * Mode::nsps),
    /*floor=*/1400, /*ceiling=*/Mode::nmax);
```

where `sic_filter_symbol_multiplier` defaults to `kDefaultSicFilterSymbols`
(`3.0f`). A non-finite or negative multiplier falls back to the default, and a
multiplier of zero also selects the default, matching the `ldpc_damping`
validation style. When the option is disabled the decoder keeps the established
fixed-length `kFilterLength` (1400) filter exactly; the full CTest suite passes
unchanged in that configuration.

Only ordinary subtraction is affected. Adaptive cancellation, tracked
cancellation, signal reconstruction, timing refinement, frame-validation
thresholds, and the decode/subtraction ordering are unchanged. No alternate
residual passes were introduced.

## Filter construction

`build_subtraction_filter(int length)` builds the same cos² lowpass as before,
only with a different tap count: symmetric taps `cos²(π·lag/length)` for
`lag ∈ [-length/2, length/2]`, unity-gain normalized by the tap sum, placed
periodically (negative lags at the end of the `nmax` array) so the periodic FFT
filter carries no spurious half-length group delay, and pre-normalized by
`1/nmax` so the unscaled inverse FFT in `subtract_reference()` cancels at full
strength. Even and odd lengths are handled by the same symmetric placement. The
filter and its FFT are cached and rebuilt only when the selected policy length
changes between decodes (`subtract_filter_samples_`), so cancellation reuses the
cached coefficients and avoids per-subtraction allocation.

The ceiling `Mode::nmax = tx_seconds * 12000` keeps the periodic filter inside
the circular-convolution buffer, preventing circular-convolution wraparound
artifacts. Partially received frames are handled by the existing
`subtract_reference()` bounds (`reference_start`/`signal_start`/`count`), which
clamp the subtracted region to the received audio; the filter itself never reads
beyond the initialized buffer.

## Policy length per submode

The subtraction sample rate is 12000 Hz. The policy length is the larger of the
1400 floor and three symbol durations at that rate:

| Submode | Symbol samples (`nsps`) | Policy taps `max(1400, 3·nsps)` | Filter duration |
|---|---:|---:|---:|
| Normal (A) | 1920 | 5760 | 480.0 ms |
| Fast (B) | 1200 | 3600 | 300.0 ms |
| Turbo (C) | 600 | 1800 | 150.0 ms |
| Slow (E) | 3840 | 11520 | 960.0 ms |
| Ultra (I) | 384 | 1400 (floor) | 116.7 ms |

Turbo derives 1800 from the formula rather than the 1400 in the initial example
table; the formula is authoritative. Ultra's `3·384 = 1152` is below the floor,
so the speed-dependent policy is a **no-op for Ultra** — it keeps the 1400-tap
filter. Fast needs a multiplier of at least `1400/1200 ≈ 1.17` before the
policy differs from the baseline.

## Diagnostics

`events::SicFilterStats` (published in `events::DecodeFinished::sic_filter`,
one entry per submode slot) reports the selected filter length and duration in
milliseconds, subtraction attempts, accepted and rejected cancellations, and
subtraction elapsed microseconds. Counters live inside the decoder; energy and
cancellation-depth measurements are taken tool-side from synthetic ground
truth. An optional `DecodeState::residual_out` hook (null by default, zero
overhead when unused) publishes the final residual window for the tests.

## Reproduce

```sh
cmake -S . -B build -DCMAKE_BUILD_TYPE=Release -DBUILD_TESTING=ON
cmake --build build --target js8core-sic-filter-test js8core-sic-filter-benchmark
ctest --test-dir build -R '^js8core-sic-filter$' --output-on-failure
python3 tools/sweep_sic_filter.py build/js8core-sic-filter-benchmark /path/to/results --seeds 3
```

The sweep writes `sic-filter-sweep.csv` (raw rows), `sic-filter-summary.csv`
(per scenario × multiplier), and `sic-filter-recommendations.csv`. The benchmark
overrides the multiplier at runtime (`--mode`, `--seeds`, `--scenario`,
`--search-rescue`) without recompilation. Synthetic fixtures only: the
repository carries no recorded live-traffic audio, so the crowded-band,
Rayleigh, and ITU HF conditions are approximated by the synthetic scenarios, not
measured directly.

## Deterministic cancellation tests

`tools/sic_filter_test.cpp` builds known, independently encoded JS8 frames,
mixes them with controlled noise and channel conditions, and decodes each
fixture twice — once with the fixed baseline and once with the policy — then
measures residual target energy, in-support reconstruction error, distortion of
unrelated signals, false decodes, and the energy ordinary subtraction leaves
outside the union of all frame supports (plus a two-symbol margin). It covers
single strong, noise-only, strong-over-weak, low-SNR overlap, near-co-channel,
crowded three/five, co-channel stagger, fading, drift, Doppler spreading,
multipath, partial reception, and a truncated buffer-boundary window. All checks
pass, and the run is clean under ASan+UBSan.

### Rescue case

The sweep found one deterministic fixture where a longer filter recovers a weak
frame the baseline misses (`rescue-near-co-channel`: Normal, strong 5000 at
1500 Hz, weak 140 at 1504 Hz — a 4 Hz separation — weak starting at 1.4 s):

| Filter | Taps | Weak frame |
|---|---:|---|
| Baseline (fixed) | 1400 | **missing** |
| 1 symbol | 1920 | **missing** |
| 2 symbols | 3840 | **decoded (rescued)** |
| 3 symbols (policy default) | 5760 | **missing again** |

The weak amplitude was retuned (150 → 140) after the fixture noise moved from
`std::normal_distribution` to a portable Box–Muller transform over `std::mt19937`
(`tools/portable_noise.hpp`): `std::normal_distribution` is not bit-identical
across C++ standard libraries, so a single marginal draw is platform-brittle.
At 140 the rescue has margin on both sides — amplitudes 136–146 miss under the
baseline and rescue under the 2-symbol policy, while 147+ decodes under the
baseline — and the decode decisions are identical under libc++ (AppleClang) and
libstdc++ (GCC).

The test asserts the rescue at the 2-symbol multiplier. Note the rescue occurs
at **one to two symbol durations, not the three-symbol default**: the 5760-tap
filter is too long in this regime and re-masks the weak frame. In this fixture
the policy's aggregate reconstruction error and weak-signal distortion are
*higher* than the baseline's, yet it still decodes the weak frame — aggregate
distortion does not always predict frame recovery, because decoding depends on
whether the weak tones stay detectable, not on the exact residual match.

## Filter-length sweep

The benchmark sweeps multipliers {0, 0.5, 1, 2, 3, 4, 6} (0 = baseline) over
uncrowded, pair (10/20/30/40 dB strong-to-weak), near-co-channel, crowded
3/5, fading, Doppler, drift, and multipath scenarios for each submode. Mean
distortion ratio and cancellation-depth delta versus the baseline (positive
`cancel_delta` = shallower cancellation = worse):

| Submode | Metric | m=0.5 | m=1 | m=2 | m=3 | m=4 | m=6 |
|---|---|---:|---:|---:|---:|---:|---:|
| A | distortion ratio | 1.00 | 1.07 | 1.36 | 2.02 | 2.76 | 4.10 |
| A | cancel Δ dB | 0.0 | +0.7 | +5.9 | +11.3 | +14.6 | +18.1 |
| B | distortion ratio | 1.00 | 1.00 | 1.03 | 1.50 | 1.88 | 2.67 |
| B | cancel Δ dB | 0.0 | 0.0 | −4.8 | +8.2 | +10.9 | +13.5 |
| B | net frames | 0 | 0 | −3 | −9 | −12 | −12 |
| C | distortion ratio | 1.00 | 1.00 | 1.00 | 1.03 | 2.33 | 3.15 |
| C | net frames | 0 | 0 | 0 | 0 | −1 | −2 |
| E | distortion ratio | 1.09 | 1.45 | 1.67 | 2.56 | 3.55 | 5.41 |
| E | cancel Δ dB | +2.7 | +8.3 | +2.1 | +9.5 | +17.4 | +20.3 |
| E | net frames | 0 | 0 | 0 | 0 | −3 | −3 |
| I | distortion ratio | 1.00 | 1.00 | 1.00 | 1.00 | 1.12 | 1.75 |
| I | net frames | 0 | 0 | 0 | 0 | −3 | −6 |

Reading of the sweep:

- **Frame counts are flat in the standard scenarios.** JS8's forward error
  correction decodes every decodable signal regardless of filter length, so no
  frame-level rescue appears in the ordinary fixtures. Fast, Turbo, Slow, and
  Ultra actually *lose* frames at high multipliers.
- **Longer filters degrade cancellation quality in aggregate.** Distortion of
  unrelated signals grows with the multiplier (2.0× at m=3 for Normal, 2.6× for
  Slow), and cancellation becomes shallower (positive `cancel_delta`). The wider
  zero-padding edge-bias region (±L/2) of a longer filter biases the amplitude
  estimate near the support edges, which dominates the whole-support
  cancellation-depth metric.
- **The one genuine benefit is near-co-channel overlap.** In the near-co-channel
  scenario, distortion *falls* with filter length (6.1e10 → 5.4e10 from baseline
  to m=6), and Doppler/multipath show a distortion dip at m=1. A longer filter
  rejects the few-Hz interference beat that falls inside the short filter's
  passband, smoothing the amplitude estimate where the signals are closely
  spaced. This is the crowded-band motivation, but it applies only to the
  closely-spaced subset, not to well-separated crowded bands.

Processing time (median wall ms, averaged over scenarios; the policy adds
moderate overhead from the changed residual altering pass/candidate counts):

| Submode | Baseline median | 3-symbol policy median |
|---|---:|---:|
| A | 32.3 | 46.3 |
| B | 27.5 | 31.9 |
| C | 18.8 | 19.2 |
| E | 54.1 | 81.8 |
| I | 15.9 | 15.3 (no-op) |

## Recommendations

The aggregate sweep recommendation is to **keep the policy disabled** (the
configured default). For the synthetic scenario mix, no multiplier beat the
fixed-length baseline on the combined criteria of preserving unrelated weak
signals and cancellation depth. Specifically:

- **Normal (A):** the 3-symbol default is *not* optimal. It re-masks the weak
  frame in the dense near-co-channel rescue case and roughly doubles unrelated-
  signal distortion. If the policy is enabled for a band dominated by closely
  spaced co-channel signals, a **1–2 symbol** multiplier preserves and rescues
  weak frames better than 3.
- **Fast (B), Slow (E):** longer filters lose baseline frames and raise
  distortion; keep the baseline unless a near-co-channel-dominant band justifies
  a short multiplier.
- **Turbo (C):** the 1800-tap policy filter is near-neutral (distortion ratio
  1.03 at m=3); it is safe but offers little benefit.
- **Ultra (I):** the policy is a no-op (floor dominates); nothing to tune.

Because the recommendation depends on the scenario mix, a single global
multiplier is a compromise. A band whose traffic is mostly closely spaced
co-channel favours a short (1–2 symbol) policy filter; a band of well-separated
signals favours the baseline.

## Known limitations

- **Synthetic fixtures do not reproduce the recorded crowded-band gains.** The
  feature was motivated by externally reported improvements on real crowded-band
  recordings (Normal +19.3%, Fast +7.8%, Slow +4.2%). Those were measured on real
  recordings; the repository carries no recorded live-traffic audio, so the synthetic scenarios
  here neither confirm nor refute them. The synthetic sweep shows the opposite
  trend (longer filters degrade aggregate cancellation), which suggests the
  recorded gains came from a specific closely-spaced/co-channel mixture that the
  synthetic fixtures only partially capture.
- **The three-symbol default can remove unrelated weak-signal energy.** In dense
  near-co-channel mixtures at moderate weak-signal amplitude, the baseline
  decodes the weak frame while the 3-symbol (and longer) policy loses it.
  Removing an unrelated weak signal is a regression; the sweep quantifies it via
  the distortion ratio and net-frame columns above.
- **Rescue is narrow.** Only one deterministic fixture (very weak, 4 Hz
  separation) shows a frame-level rescue, and it occurs at 1–2 symbols, not the
  3-symbol default.
- **Edge bias.** The wider zero-padding region of a longer filter biases the
  amplitude estimate near support edges, which is why whole-support cancellation
  depth degrades even though the interior estimate is smoother.
- **Processing overhead.** The policy adds moderate decode time (Normal +43%,
  Slow +51% median in the sweep), which matters for real-time budgets.

## Regression

AppleClang Release CTest passed 45/45 with the policy disabled (the established
behaviour preserved exactly). The deterministic cancellation test and the
benchmark both run clean under AddressSanitizer and UndefinedBehaviorSanitizer
(`-fsanitize=address,undefined -fno-sanitize-recover=all`), which caught and
fixed an out-of-bounds read in the test harness's projection helper on the
truncated buffer-boundary window.