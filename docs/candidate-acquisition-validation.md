# Time-frequency candidate acquisition

The ordinary sync search previously retained the strongest timing score for
each frequency bin and suppressed nearby bins using frequency alone. The two
options in `EngineConfig` and `DecodeParams` are independent:

- `secondary_timing_peaks`: retain the strongest other local maximum in a
  bin, at least one symbol from the primary. Flat maxima take their earliest
  position; a plateau that overlaps the primary's exclusion interval does
  not qualify. The secondary uses the same finite-score and normalized-sync
  floor as the primary, with the reference still computed from per-bin
  primary scores.
- `time_aware_candidate_suppression`: reconsider per-bin primary peaks
  removed by the legacy frequency-only rule. An extra survives only if it
  is distinct from established primaries and previously selected extras in
  time or frequency. The existing frequency radius is unchanged.

Both options default to on. Set both to `false` to reproduce legacy
acquisition. The additional allowance is eight candidates
per submode and receive period, clamped to `[0, 32]`. The joint timing
radius defaults to half a symbol, clamped to `[0.25, 1.5]`. Comparisons
use integer coarse-search steps so a quarter-symbol boundary is inclusive
in every mode. Secondary-only mode uses a fixed half-symbol neighborhood
to thin its extras; it cannot resurrect a suppressed per-bin primary.
Extras within 10 Hz of the preferred frequency are considered first, then
by decreasing normalized score, with stable ties.

### Recovery order and budgets

Primary selection, primary ordering, thresholds, and ordinary SIC stay as
before. The additional shortlist uses scores computed during the last
ordinary search instead of running another spectrogram. If tracking SIC
later changes the residual, the same coarse hypotheses are refined against
the new residual and the pre-cancellation duplicate history is discarded.
Extras run after established ordinary, tracking, deep-sync, and iterative
work in all enabled submodes. They share the existing optional deadline and
use the regular damped BP passes and validation. They neither subtract nor
request additional OSD, rescue, or iterative retries.

Fine-refined hypotheses are compared before BP using the actual downsampled
FFT center plus frequency correction, with a 0.5 Hz tolerance and a timing
tolerance of 1/16 of a symbol (rounded down in downsampled samples). A
duplicate of a previously refined candidate on the same residual is skipped.
Reports are deduplicated against all established paths by frame identity.

`DecodeFinished::candidate_acquisition` reports counters for A/B/C/E/I.
The primary, discovery, and suppression counters accumulate across ordinary
SIC passes. `attempts` counts extra candidates that start refinement;
`bp_attempts` counts ordinary and extra BP invocations in the instrumented
path. The elapsed field measures the deferred extra pass; wall-time
benchmarks also include shortlist work. A blocked shortlist contributes one
budget skip, while a blocked deferred pass counts unstarted candidates.
Set `syncStats` to get diagnostics with both options disabled.

### Tests and reproduction

`js8core-candidate-acquisition-test` exercises peak ties and plateaus,
all five submodes, cancellation, optional-budget denial, and candidate
limits. In the overlapping Slow fixture a strong frame and a weaker
independently encoded frame are half a tone apart and separated by 2.75
symbols. The baseline fails to acquire the weaker frame; either option
independently finds and decodes it. A two-path fading fixture also exercises
duplicate convergence after fine refinement.

```sh
cmake -S . -B build -DCMAKE_BUILD_TYPE=Release -DBUILD_TESTING=ON
cmake --build build --target js8core-candidate-acquisition-test js8core-wav-decode-test
ctest --test-dir build -R '^js8core-candidate-acquisition$' --output-on-failure
python3 tools/sweep_candidate_acquisition.py build/js8core-candidate-acquisition-test results
```

The sweep runs both features off, each feature alone, and both together,
using the same audio and seeds. It compares actual frame identities and
counts acquired signals separately: an emitted fine-sync candidate must
match a transmitted signal within 1/4 symbol and 1/4 tone spacing. The suite
includes AWGN, close and coincident frequencies, equal or staggered starts,
unequal powers, drift, noise, flat fading and delayed multipath with
nominal spreads from 0.1 to 10 Hz. The synthetic fading is not a calibrated
HF channel emulator.

Use `--ordinary` to disable the established optional recovery paths, and
`--case 7 --ordinary --trials 220 --budgets 0 --radii 0.5` for 1,100
noise-only windows per configuration. For pinned recordings use
`js8core-wav-decode-test --records` and repeat with
`--secondary-timing-peaks`, `--time-aware-candidate-suppression`, or both.

### Initial measurements

AppleClang Release. At the default half-symbol radius, the ordinary-only
suite used 720 windows and 960 transmitted frames across five modes. All
differences were new acquisitions; no baseline frame was lost.

| Options | Correct | Matched fine-sync acquisitions | Extra attempts | Ordinary + extra BP attempts | False |
|---|---:|---:|---:|---:|---:|
| Off | 839 | 845 | 0 | 2,526 | 0 |
| Secondary | 842 | 848 | 438 | 2,597 | 0 |
| Time-aware | 841 | 847 | 210 | 2,616 | 0 |
| Both | 843 | 849 | 540 | 2,670 | 0 |

With the established recovery paths enabled, the unrestricted sweep used
480 windows and 640 transmitted frames. The disabled path matched the
unmodified `3478e43` build on acquisition and frame identities in every
window. Secondary peaks alone recovered one additional frame; time-aware
alone or both recovered two at every tested radius. Neither variant lost
a baseline frame or produced an incorrect frame. At a half symbol, the
additional attempt counts were 278 (secondary), 140 (time-aware), and 343
(both). At one symbol, time-aware alone dropped to 124 extra attempts
with the same frame identities.

The repeat below used the final implementation and a half-symbol radius.
The 40 ms allowance is a stress test, tighter than the engine's 250 ms
default. Wall time includes mandatory work that continues after the optional
deadline. None of these configurations lost a baseline frame.

| Optional budget | Options | Correct | Extra attempts | Median / p95 wall ms | Windows with optional work skipped |
|---|---|---:|---:|---|---:|
| Unrestricted | Off | 591 | 0 | 21.74 / 105.14 | 0 |
| Unrestricted | Secondary | 592 | 278 | 21.68 / 104.62 | 0 |
| Unrestricted | Time-aware | 593 | 140 | 21.66 / 106.14 | 0 |
| Unrestricted | Both | 593 | 343 | 21.74 / 105.36 | 0 |
| 40 ms | Off | 583 | 0 | 21.73 / 57.28 | 124 |
| 40 ms | Secondary | 583 | 63 | 21.84 / 57.07 | 128 |
| 40 ms | Time-aware | 584 | 21 | 21.69 / 57.13 | 127 |
| 40 ms | Both | 584 | 77 | 21.78 / 57.36 | 127 |

In the initial radius sweep, the 40 ms time-aware-only run at one symbol
gained one frame and missed four baseline frames while validation jobs
were running. Windows with optional work skipped increased from 128 to
140. The stable half-symbol repeat did not show those losses. This
deadline-sensitive run is not evidence of a change in offline acquisition
sensitivity.

All nine pinned recordings preserved their 31 existing records, with both
options off or on and iterative demapping enabled or disabled. Any enabled
acquisition configuration added the same type-2 frame in `A_2_1.wav`:
`vTA7BWh1Y7++`, about 556.8 Hz, DT 0.145 s. Independent projection of the raw
audio onto the re-encoded tones found the expected tone strongest in 17/21
pilots and 47/58 data symbols. The recording does not have a ground-truth
transmitter log for this frame.

No frames were reported in 1,100 paired noise-only windows per
configuration. Release CTest passed 44/44; the focused test also passed
under ASan+UBSan.

Both options are enabled at the half-symbol radius and eight-candidate cap.
Time-aware suppression alone was as effective as combining the options on
the full-pipeline suite while using fewer extra attempts. The ordinary-only
tests showed that the secondary-peak option can recover different signals.
The cap was held fixed for the sweep; eight is an initial bound, not an
estimated optimum. Larger recorded and crowded-band corpora, experiments
with earlier SIC residuals, and changes to deep acquisition are still
untested.
