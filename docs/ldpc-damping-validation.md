# LDPC belief-propagation damping

`EngineConfig::ldpc_damping` and `DecodeParams::ldpc_damping` accept a finite
coefficient in `[0, 1)`. The default is `0.3f`; set `0.0f` to disable damping.
The engine falls back to zero
for invalid configuration, while a direct decode with an invalid coefficient
returns no frames.

## Message update

The variable-to-check update computes the bit posterior minus the message
from the destination check. After the first update, the decoder stores
`alpha * previous + (1 - alpha) * computed` on that edge. The first update
initializes the edge directly, and each BP invocation starts with fresh
messages. At zero the computed message is stored directly, without blending.

Check-to-variable updates keep their existing saturation and use the
damped inputs. The iterative demapper receives the sum of the new
check-to-variable messages, excluding both channel evidence and the
posterior. It still updates channel likelihoods from the original tone scores.

Damping is applied to the regular BP passes and the iterative demapping retry.
Extended BP rescue, aided redemodulation, coherent and whitened retries,
deep-sync-only recovery, and OSD reliability refinement retain their own
undamped updates. Enabling damping can still change which candidates reach
those paths. Iteration caps, early-abort criteria, deadlines, and frame
acceptance checks are unchanged.

## Reproduce

```sh
cmake -S . -B build -DCMAKE_BUILD_TYPE=Release -DBUILD_TESTING=ON
cmake --build build --target js8core-ldpc-damping-test js8core-ldpc-damping-benchmark
ctest --test-dir build -R '^js8core-ldpc-damping$' --output-on-failure
python3 tools/sweep_ldpc_damping.py build/js8core-ldpc-damping-benchmark /path/to/results
```

The script writes per-configuration CSVs. Audio comparisons align by submode,
scenario, and seed, then compare recovered frame identities within each
window. The 40 ms budget applies to optional work; it is not a hard deadline
for the entire decode. Run the benchmark without competing jobs when measuring
latency. The BP sweep's diagnostic timing includes the cost of collecting
diagnostics.

To test noise alone across all five submodes:

```sh
python3 tools/sweep_ldpc_damping.py build/js8core-ldpc-damping-benchmark /path/to/noise-results \
  --scenario noise --bp-trials 0 --audio-trials 220 --budgets 0 --alphas 0.30
```

Recorded fixture comparisons use `js8core-wav-decode-test --records
--ldpc-damping <alpha> [--iterative-demapping] A <A WAV files>` and the same
command with `E` and the Slow WAV files. The pinned files and revision are
listed in `.github/workflows/ci.yml`.

## Recorded regression

AppleClang Release and Debug CTest passed 43/43 each. On the nine pinned recordings, all 31
frame records (29 Normal and 2 Slow) were byte-for-byte identical at alpha
0, 0.10, and 0.30, with iterative demapping both enabled and disabled. The
undamped records also matched the pre-change Release build at `c83da01`.
The damping, iterative-demapping, and near-miss tests also passed under
ASan+UBSan and in a separate `JS8CORE_SOFT_DEMAPPER=OFF` build.

On 20,000 paired fixed-LLR inputs, the undamped build and `c83da01` matched
on return codes, iteration counts, payloads, and hard decisions (same
aggregate checksum). With diagnostics disabled, median process CPU time
across three interleaved runs was 1.430 s before and 1.427 s after.

## Decoder-input sweep

Each column uses 2,000 paired trials per coefficient and the existing
60-iteration cap. Fixed LLRs and iterative tone-score inputs use different
evidence models, so compare coefficients within columns.

| Alpha | Fixed, early abort | Fixed, no early abort | Iterative, early abort | Iterative, no early abort |
|---:|---:|---:|---:|---:|
| 0.00 | 1,859 | 1,860 | 106 | 112 |
| 0.05 | 1,859 | 1,862 | 121 | 127 |
| 0.10 | 1,860 | 1,861 | 127 | 136 |
| 0.15 | 1,858 | 1,860 | 130 | 138 |
| 0.20 | 1,858 | 1,859 | 136 | 148 |
| 0.30 | 1,858 | 1,861 | 138 | 144 |
| 0.40 | 1,857 | 1,861 | 137 | 146 |
| 0.50 | 1,856 | 1,859 | 132 | 145 |

There were no CRC-valid wrong decodes. Fixed LLRs had one CRC failure per
configuration; iterative tone scores had none. With early abort on, alpha
0.10 gained three and lost two fixed-LLR frames, moving median/p95 convergence
from 4/10 to 4/11 updates. On iterative inputs, alpha 0.30 gained 37 and lost
5, moving median/p95 from 11/42.8 to 11/30.8 updates. Mean hard-decision
flips fell from 742 to 212, while early aborts increased from 853 to 1,441.
Disabling early abort recovered six additional undamped frames and six
additional frames at alpha 0.30. This is a separate experiment; production
retains early abort.

## Audio results

Each full configuration used the same 315 windows and 375 transmitted frames
across all five submodes. The audio includes near-threshold AWGN, flat
Rayleigh with nominal Doppler spreads of 0.1 to 30 Hz, two-path HF
approximations, drift, timing offsets, overlapping and five-signal crowded
windows, and noise. The HF cases are approximations rather than a calibrated
ITU channel emulator.

Across all eight coefficients in unrestricted audio, ordinary decoding
recovered the same 232 frames. With iterative demapping enabled, all eight
recovered the same 233 frames. By submode (Normal, Fast, Turbo, Slow, Ultra),
that is 49/50/44/47/42 ordinary and 49/51/44/47/42 iterative. There were no
false decodes. A separate run used 1,100 noise-only windows (220 per submode);
neither alpha 0 nor alpha 0.30 reported a frame, with iterative demapping
either enabled or disabled.

With a 40 ms optional-work budget, the initial eight-coefficient sweep
returned 229 frames for every ordinary configuration. With iterative
demapping on, it returned 229 at zero, 228 at 0.05, and 230 at all higher
coefficients. The initial run overlapped validation jobs. An isolated repeat
at 0, 0.10 and 0.30 returned the same 229 ordinary and 230 iterative frames
at every coefficient. The one-frame differences in the first run were
therefore not reproduced as a damping gain or loss.

Isolated repeat, alpha 0 vs. 0.30:

| Optional budget | Iterative demapping | Correct, 0 → 0.30 | Median / p95 wall ms, 0 → 0.30 | Windows with optional work skipped, 0 → 0.30 |
|---|---|---:|---|---:|
| Unrestricted | Off | 232 → 232 | 19.77 / 88.56 → 20.56 / 90.24 | 0 → 0 |
| Unrestricted | On | 233 → 233 | 20.52 / 92.29 → 20.85 / 91.63 | 0 → 0 |
| 40 ms | Off | 229 → 229 | 20.54 / 55.57 → 20.61 / 56.40 | 91 → 98 |
| 40 ms | On | 230 → 230 | 20.66 / 55.78 → 20.51 / 55.57 | 99 → 95 |

The undamped unrestricted ordinary AWGN 50% cutoffs were 5.50 dB nominal
matched-bin SNR for Normal and Fast, and 5.25 dB for Turbo, Slow, and Ultra.
The identical frame results imply no shift at the measured points. These
interpolations use only three seeds per point per mode and do not establish
a general sensitivity bound.

The configured default is `0.30`. It improved convergence on ambiguous
iterative tone scores, while these audio tests showed no corresponding
sensitivity gain.
The recorded benchmark is limited to the pinned Normal and Slow WAVs;
larger real-world and crowded-band recordings were not evaluated.

## BP loop optimization

The reverse slot for each edge is derived at compile time from the canonical
parity graph, removing a search per edge per iteration. Against the original
loop, median isolated BP CPU time fell by 8.0% for undamped fixed LLRs, 7.1%
for fixed LLRs at alpha 0.30, and 3.5% for iterative inputs at alpha 0.30
(eight paired Release runs on Apple Silicon). Outputs and iteration counts
matched. Fusing the separate `tanh` traversal into the update loop slowed
each isolated workload and was not adopted.

In four runs of the 315-window audio suite, median/p95 wall time changed
from 19.11/83.81 ms to 18.96/83.72 ms. All 233 recovered audio frames and
all 31 pinned WAV frame records matched; no false decodes were observed.
