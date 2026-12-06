# Iterative soft demapping

Iterative demapping defaults to on. Set `DecodeParams::iterative_demapping`
to `false` for direct decode, or `EngineConfig::iterative_demapping` to
`false` for the engine, to opt out.
`Decoded::iterative_demapping_used` identifies a report-only recovery.
`DecodeFinished::iterative_demapping` has one entry per submode with attempt,
recovery, CRC, iteration, timing, budget and cancellation counters. The
recovery count excludes frames already reported by another path.

## Model and scheduling

For data symbol \(s\), the noncoherent Gaussian tone model estimates a
calibrated score \(q_s(t)=|Z_{s,t}|^2 S/[N(N+S)]\) for each of the eight
possible tones, using known Costas tones to estimate \(S\) and \(N\). Costas
symbols never enter the LDPC decoder. Incomplete data symbols keep eight
equal scores and therefore produce three erasures.

For target bit \(b\), the demapper sums the probabilities of the four tones
with \(b=1\) and the four with \(b=0\), then returns the log ratio. In each
sum, the log weight is \(q_s(t)+\sum_{j\ne b} t_j E_j\), where \(t_j\) is
the natural-binary bit of tone \(t\), in MSB-first wire order. Each \(E_j\)
is the sum of that bit's incoming LDPC parity-check messages. The first
demapping uses zero priors; thereafter one exchange follows each
check-message pass. Each log-sum is evaluated relative to its group peak,
and the peak difference is added separately. The ±20 limits apply to
iterative priors and channel messages. The ordinary pass-2 limit stays ±12.

The LDPC stall rule and 60-iteration cap apply; hard discrepancies use
the immutable zero-prior tone marginalization. A report requires parity,
CRC, nine or more matching Costas tones, the existing pass-2 discrepancy
limits, readable payload, and the existing nearby-frame and duplicate
checks. Results are never used for subtraction.

The ordinary candidate loop retains up to eight failed hypotheses per
submode, copying only the original observations that would otherwise be
overwritten. It drops the copy if an established retry accepts that
candidate. Processing the queue after OSD, whitening, aided redemodulation,
tracking, and deep acquisition gives those paths first use of the existing
deadline. The acquisition thresholds and global deadline are unchanged.
Calibration uses the same noncoherent score model as pass 2. The coherent,
Rician, and adaptive-whitening paths also produce suitable tone scores before
their bit marginalization; testing those score models in this loop is a
separate comparison. The queue currently uses ordinary acquisition; it can
recover every submode, but does not retry hypotheses found only by tracked
or deep acquisition.

## Reproduction

Build `js8core-soft-likelihood-benchmark` and
`js8core-iterative-demapping-test` in a Release build. The benchmark takes
`seed trials feature budget_ms suite`. A zero budget means unrestricted;
`250` applies a decode-call wall-time deadline with no queue delay. The
`extended` suite enables the established recovery pipeline and adds AWGN,
flat Rayleigh, two-path Gaussian-Doppler HF approximations, drift, timing,
overlap, a five-signal crowded window, and noise. `noise` runs only the
noise case. The `standard` suite retains the prior benchmarks' settings.
SNR is nominal matched-bin SNR, in dB.

For a comparison against an unmodified library, build `main` separately
and compile the current harness with its headers and library:

```sh
c++ -O3 -std=c++20 -DJS8CORE_ITERATIVE_BENCHMARK_BASELINE \
  -I "$MAIN_SOURCE/include" tools/soft_likelihood_benchmark.cpp \
  "$MAIN_BUILD/libjs8core.a" -pthread -o main-benchmark
./main-benchmark 3000 12 0 0 extended > main-extended.csv
build/js8core-soft-likelihood-benchmark 3000 12 0 0 extended > off-extended.csv
build/js8core-soft-likelihood-benchmark 3000 12 1 0 extended > on-extended.csv
python3 tools/compare_soft_likelihood_runs.py --iterative main-extended.csv on-extended.csv
```

Repeat with `250` in the budget position. For noise, use `7000 220` and the
`noise` suite. Compare on the same host and standard library: the comparator
checks audio hashes and budget settings before comparing frames. AWGN
thresholds are interpolated between adjacent measured success rates
bracketing 50%; blank estimates have no such bracket.

The pinned Normal and Slow WAV recordings in `.github/workflows/ci.yml`
can be checked with `js8core-wav-decode-test --iterative-demapping --records`
and compared to the unmodified tool's `--records` output.

## Initial measured results

Baseline: unmodified `main` at `ceb3dc2`. Builds: AppleClang 21, Release,
arm64 macOS. The feature-disabled build matched the baseline's frame results
on all 1,200 extended windows. The enabled build recovered these additional
correct frames with no baseline-only frames or incorrect frames in either run:

| Mode | Correct (main → enabled) | New correct frames | AWGN 50% cutoff (dB) | Median / p95 wall ms, unrestricted (main → enabled) | Median / p95 wall ms, 250 ms deadline (main → enabled) |
|---|---:|---:|---:|---|---|
| A | 200 → 201 | 1 | 5.33 → 5.33 | 37.80 / 71.34 → 36.71 / 70.33 | 37.63 / 70.30 → 36.75 / 70.76 |
| B | 204 → 205 | 1 | 5.33 → 5.33 | 26.20 / 60.95 → 25.16 / 48.21 | 25.86 / 48.75 → 25.32 / 48.09 |
| C | 150 → 151 | 1 | 6.00 → 6.00 | 14.89 / 22.43 → 14.86 / 22.77 | 15.31 / 22.99 → 14.75 / 22.79 |
| E | 184 → 185 | 1 | 5.25 → 5.25 | 52.56 / 128.45 → 50.09 / 128.05 | 49.66 / 128.68 → 49.30 / 127.75 |
| I | 144 → 148 | 4 | 5.57 → 5.40 | 10.56 / 13.54 → 10.66 / 13.82 | 10.81 / 13.85 → 10.47 / 13.56 |

Counts and threshold estimates were identical under both budget settings.
Deadline exhaustion was 0/240 per mode in each 250 ms run, so these
runs establish gains with that allowance but do not measure a heavily
loaded decoder. Per-mode iterative BP attempts were 148, 97, 66, 171 and
32, respectively. Gains came from A flat Rayleigh at 0.5 Hz, B and E
moderate two-path HF, C quiet two-path HF, and I's 5 dB AWGN (two frames),
overlap, and 10 Hz flat Rayleigh cases.

In the independent standard suite (seeds 2000–2047, 1,440 windows), the
baseline and enabled build decoded 1,112 and 1,120 correct frames,
respectively, with no losses or incorrect decodes. All eight gains were
in the 6 dB case: A +2, B +1, C +4, E +0, I +1. Process CPU was
27.45 s and 27.80 s, respectively, in these single runs.
The separate noise suite (1,100 windows, 220 per mode) reported no frames
in either configuration. All 30 records across the nine pinned WAVs
(28 Normal, two Slow) matched the unmodified executable exactly.

The small seeded sweep does not establish a general sensitivity shift or
an over-the-air false-decode rate. The HF cases approximate two-tap
Gaussian-Doppler channels; they are not a calibrated standardized channel
emulator. Follow-up experiments should increase the trial and recorded
audio counts, compare Gaussian versus adaptive and coherent score models,
measure CPU under tighter enqueue-to-deadline loads, and evaluate candidate
ranking under load.

## Held-out comparison of the current build

Repeat the paired extended runs above with `9100 16` in place of `3000 12`
for 1,600 new windows. Both budget settings produced the same frame counts:

| Mode | Correct (main → enabled) | New correct frames | AWGN 50% cutoff (dB) | 250 ms median / p95 wall ms (main → enabled) |
|---|---:|---:|---|---|
| A | 262 → 263 | 1 | 5.12 → 5.11 | 28.34 / 62.43 → 28.03 / 61.89 |
| B | 263 → 264 | 1 | 5.29 → 5.29 | 21.25 / 42.56 → 20.92 / 42.91 |
| C | 205 → 206 | 1 | 5.50 → 5.50 | 14.04 / 21.75 → 14.41 / 22.68 |
| E | 237 → 240 | 3 | 5.38 → 5.25 | 48.09 / 122.16 → 48.85 / 119.33 |
| I | 189 → 191 | 2 | 5.86 → 5.67 | 9.86 / 14.82 → 10.29 / 15.89 |

Total correct frames increased from 1,156 to 1,164 (+0.69%). Every gain
was marked as an iterative recovery. Neither build lost any baseline frame
or produced any incorrect frames. Five gains were in AWGN and three were
in the fading scenarios (moderate HF, disturbed HF and 10 Hz flat Rayleigh).
Offline process CPU was 46.99 → 47.06 s; with the deadline it was
46.23 → 46.46 s. The bounded baseline recorded one deadline exhaustion
on a window with 974 s elapsed but 8.7 ms of CPU. That pair is excluded
from the wall-time columns only. The enabled run exhausted no deadlines.
