# Alternate SIC residual recovery

`EngineConfig::alternate_sic_residual` and `DecodeParams::alternate_sic_residual`
default to `true`; set either to `false` to opt out. The decoder can search one
independently rebuilt residual per submode after the established primary
decode, tracking, deep acquisition, iterative demapping and deferred candidate
searches have finished. New results carry `Decoded::after_alternate_sic`.
They do not change primary audio, change existing reports, or trigger another
cancellation branch.

## Replay and search

- The primary decoder records only operations that actually wrote the residual.
  Records are local to the decode invocation. They identify the frame, received
  coordinates, method, filter, and applied integer start or tracked trajectory.
  Replay regenerates the tones and reference, and computes clipped support from
  the same capture geometry. The original samples are already available in
  `DecodeState`; replay does not save another full-window snapshot or try to
  reverse any operation.
- A scratch decoder loads those original samples and applies the records in
  order. Fixed-waveform cancellation uses the same FFT subtraction kernel and
  fresh estimates from the scratch audio. The replacement filter defaults to
  1400 samples (`alternate_sic_filter_length`). Adaptive operations are
  re-estimated and must beat the corresponding ordinary subtraction with its
  original filter, and tracked operations are refit with their recorded
  trajectories and existing acceptance gate. A replay rejection discards the
  alternate branch. If primary SIC wrote a duplicate operation, or the replay
  limit prevented logging an operation, the branch skips that window instead
  of replaying an incomplete history.
- Full search uses the configured band. `alternate_sic_targeted` restricts the
  search to merged bands around the replaced cancellations (at least ±30 Hz or
  eight tone spacings). `alternate_sic_quality_selection` additionally uses
  a per-symbol projection against the primary residual: only fixed
  cancellations retaining at least 1% of the original projected power qualify
  for replacement. Other operations replay with their original filters. This
  gate is a heuristic: it can miss a cancellation that harms a nearby weak
  signal without leaving much of the strong one.
- Replay and candidates default to eight each and have hard caps of 32.
  `alternate_sic_max_passes` admits at most one pass; zero disables the pass.
  The search allows at most 64 LDPC/OSD calls and uses the existing optional
  deadline without extending it. Candidate ranking defers locations already
  reported by the primary decoder. Suppression at reporting time uses both
  payload identity and nearby timing/frequency, allowing the same payload
  from a distinct transmission. The established decoder and validation gates
  are reused, including configured coherent sequence recovery where applicable.

`DecodeFinished::alternate_sic` reports skip reasons, replay counts,
candidate and LDPC effort, CRC failures, recovered frames, elapsed time,
residual energy and the size of the scratch decoder object. That size excludes
temporary heap and FFT work. Direct decoder callers can use
`DecodeState::alternate_residual_out` to inspect a completed alternate replay.

## Reproduce

```sh
cmake -S . -B build -DCMAKE_BUILD_TYPE=RelWithDebInfo -DBUILD_TESTING=ON
cmake --build build --target js8core-alternate-sic-test
ctest --test-dir build -R '^js8core-alternate-sic$' --output-on-failure
./build/js8core-alternate-sic-test --benchmark > build/alternate-offline.csv
./build/js8core-alternate-sic-test --realtime > build/alternate-realtime.csv
./build/js8core-alternate-sic-test --noise > build/alternate-noise.csv
./build/js8core-alternate-sic-test --baseline-benchmark > build/alternate-baseline.csv
python3 tools/summarize_alternate_sic.py build/alternate-offline.csv
python3 tools/summarize_alternate_sic.py build/alternate-realtime.csv
```

Policies in the CSV are primary only (`0`), full alternate (`1`), targeted
band (`2`), and targeted band plus the quality gate (`3`). The fixtures
isolate ordinary speed-dependent and sample-accurate cancellation. The
real-time run gives the same fixtures a 250 ms optional deadline; it does not
simulate RX queue contention. Synthetic propagation includes controlled fade,
drift and discrete delayed/Doppler-shifted replicas; those are not calibrated
Rayleigh or ITU HF channels. The repository has no recorded live-traffic
dataset in the checkout.

## Initial measurements

Local arm64 macOS, AppleClang, `RelWithDebInfo`: 400 paired windows (80 per
submode), with 20 scenarios and four seeds per scenario. Counts below were
the same offline and with the 250 ms allowance. Timing is the offline
median / 95th percentile of the whole decode call.

| Submode | Primary correct | Full alternate | Targeted band | Targeted + quality | Primary ms | Full ms | Targeted ms | Scratch MiB |
|---|---:|---:|---:|---:|---:|---:|---:|---:|
| A | 141 | 144 | 144 | 141 | 60.0 / 94.8 | 67.8 / 116.2 | 66.3 / 121.3 | 6.98 |
| B | 112 | 125 | 125 | 112 | 44.5 / 64.6 | 45.7 / 76.8 | 45.8 / 76.2 | 4.63 |
| C | 110 | 112 | 112 | 111 | 21.6 / 24.9 | 22.6 / 31.9 | 22.8 / 30.3 | 2.79 |
| E | 140 | 140 | 140 | 140 | 114.8 / 181.1 | 120.7 / 226.7 | 119.2 / 227.9 | 13.84 |
| I | 93 | 93 | 93 | 93 | 13.0 / 17.8 | 13.1 / 17.9 | 12.5 / 17.8 | 0 |
| **Total** | **596** | **614** | **614** | **597** | | | | |

- No primary frames or residual samples changed. No incorrect frames were
  emitted in the paired sweep or in 500 additional noise-only windows.
- Targeted bands retained all 18 recoveries (+3.0%) while reducing offline
  alternate candidates from 3,285 to 753 and LDPC/OSD calls from 853 to 277.
  This did not translate into a comparable CPU reduction: replay and the
  shared coarse FFT still cover the full window. In particular, Slow had
  substantial tail cost without any recoveries in this sweep.
- `/usr/bin/time -l` measured 97.66 MiB peak process RSS for the baseline-only
  sweep, versus 121.84 MiB for the mixed-policy offline sweep (+24.19 MiB).
  Process RSS includes the persistent primary decoders, test fixtures, and
  transient allocations; the scratch object size above is per pass.
- Offline, 180 full searches and eight targeted searches hit configured
  work caps. With the real-time deadline, the targeted count of capped or
  interrupted searches increased to 12. Replay was skipped for incomplete
  history in 105 of the 400 windows. This includes primary repeat
  cancellations and is a limit on coverage.
- In seven near-co-channel windows with one primary decode and a replacement
  filter, the strong-frame projection fell by a median 8.3 dB, but median
  absolute error in the weak-frame projection power increased by 0.20
  relative to clean weak-frame power. These projections include interference
  and noise; weaker strong-frame leakage does not imply lower weak-frame
  distortion. This is why the alternate audio is used for recovery only.
- The pinned Fast rescue uses a strong frame at 1500 Hz, a weak frame at
  1504 Hz, and fixed noise seed `0x51a700`. Additional deterministic tests
  cover primary residual equality, independently generated short-filter
  replay, a wrapped and left-clipped two-frame window, option skip reasons,
  and cancellation/timeout isolation.
- The alternate-SIC test passed under AddressSanitizer and
  UndefinedBehaviorSanitizer. The complete CTest suite passed 47 of 48 tests.
  The sole failure was the Slow candidate-acquisition case reproduced on
  `temp` before these changes.

The default uses the full configured band and the 1400-sample replay filter.
Targeted bands are available to reduce candidate and LDPC work, particularly
on Fast. Keep the quality gate off unless evaluating it: it lost 17 of the
18 demonstrated recoveries. No isolated-signal sensitivity gain is implied.
The pinned WAV checks compare alternate-enabled output against the primary
results before recording desktop parity. Real-traffic performance and
adaptive/tracked replay under load remain to be measured.
