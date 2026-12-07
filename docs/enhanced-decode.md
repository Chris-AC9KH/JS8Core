# Tier 2 enhanced decoding

`DecodeExecutionMode::Tiered` is the default: it runs primary decoding followed
by a bounded enhanced worker and [Tier 3 deep recovery](deep-decode.md).
`PrimaryOnly` uses the same primary path without starting the worker. `Legacy`
runs the complete established decoder. Setting `enhanced_decode_budget_ms` to
zero skips Tier 2 in `Tiered`; otherwise its default allowance is 250 ms from
submission. The same worker also runs Tier 3 unless `deep_decode_budget_ms` is
zero.

Standalone clients can link against `js8core/enhanced_decode.hpp` and call
`recover_enhanced(primary_result, emit, control)`. It accepts a completed
`PrimaryDecodeResult` by const reference. The callback and returned frames
contain only additional validated reports, with `snapshot_sequence` and
`enhanced_recovery` identifying the snapshot and successful strategy.
The result includes per-submode attempted candidates, replays, recoveries,
elapsed time and completion status.

## Work and ownership

- Tier 1 retains up to 16 unresolved candidates per submode. It keeps the
  original coarse acquisition seed, baseline and residual generation for
  plausible fine-sync candidates, even when ordinary BP did not produce a
  usable near miss. When there is a near miss, the handoff also carries the
  original channel LLRs and a compact hard-decision codeword.
- Tier 2 uses a separate decoder cache. Within each submode it visits the
  retained candidates in residual generation order. It uses the final
  residual directly when applicable, or reconstructs a historical generation
  in scratch by replaying the applied fixed cancellations in order.
  It reuses the recorded frequency, timing and baseline and does not scan the
  full band again. The original audio and primary residual remain immutable
  throughout recovery.
- The established coherent likelihood, ordered-statistics, whitening,
  quadratic-phase, sequence, LDPC rescue, aided-redemodulation and iterative
  demapping strategies retain their validation rules. The recovery path skips
  the ordinary BP passes already attempted by Tier 1 and uses its saved near
  miss for LDPC rescue. Reports are checked against primary reports and other
  recoveries for the same submode in this snapshot.
- The engine has one recovery worker and one pending handoff. Completion of
  primary decoding does not wait for it. A newer primary request supersedes
  older enhancement; engine stop, session/epoch changes and ring overwrite
  invalidate stale work. Eligibility is checked while recovering, at event
  enqueue and at dispatch. Primary and recovery events use the same serial
  dispatcher; `DecodeFinished` still marks the end of **primary** work in
  `Tiered` mode.

Tier 2 does not modify the primary residual or run deep Costas acquisition,
pilot tracking, adaptive or tracked cancellation, or alternate residual
searches. The full set of existing strategies is still available under
`Legacy`.

## Verification and reproduction

```sh
cmake --build build --target js8core-primary-decode-test
ctest --test-dir build --output-on-failure -R '^js8core-primary-decode$'
./build/js8core-primary-decode-test --benchmark 3
./build/js8core-primary-decode-test --recovery-compare 3
./build/js8core-primary-decode-test --noise 100
./build/js8core-primary-decode-test --capture 75 1 primary
./build/js8core-primary-decode-test --capture 75 1 enhanced
./build/js8core-primary-decode-test --capture 75 16 enhanced
```

`tiered` in the standalone benchmark uses the bounded candidate work with
no deadline; `tiered-250` applies the engine's default recovery allowance
starting after primary completion. The engine playback additionally applies
the newer-request and capture invalidation rules.
The WAV tool also accepts `--enhanced` to exercise both phases on recorded data.

### Results

On the Apple M3 / macOS `RelWithDebInfo` setup used for Tier 1, an exact
frame-identity comparison over the same 165 synthetic windows gave:

| Policy | Correct | Incorrect | First-frame p50 / p95 | Full completion p50 / p95 |
| --- | ---: | ---: | ---: | ---: |
| Legacy, unrestricted | 247 | 0 | 24.46 / 64.14 ms | 41.39 / 224.21 ms |
| PrimaryOnly | 239 | 0 | 7.25 / 15.38 ms | 24.43 / 149.08 ms |
| Tiered, 250 ms enhancement allowance | 250 | 0 | 7.18 / 15.40 ms | 25.78 / 146.32 ms |

Tier 2 recovered all eight exact frame identities missed by Tier 1 and added
three more correct reports in dense Ultra windows. Its 11 recoveries were
seven coherent-sequence, two coherent-likelihood and two ordered-statistics
reports. It attempted 88 candidates, replayed 23 prior cancellations, and
expired no windows at the 250 ms limit. Enhancement alone was at most 51.47 ms
on this workload. All three policies emitted zero frames in a separate
500-window noise-only sweep per policy.

On the pinned contiguous WAVs with secondary acquisition enabled, Tiered
reported 32 of Legacy's 34 Normal identities and both Slow identities,
with no Tiered-only reports. The two remaining Legacy-only identities are
`VlD6iel+CDqK` in `A_2_6.wav` and `SISux-uGBfqM` in `A_2_9.wav`.
Legacy WAV records were byte-for-byte identical to the pre-refactor decoder
across all 12 configurations checked for this phase.

Before Tier 3 was added, paced 75-second playback exercised all five submodes. Both `PrimaryOnly` and
`Tiered` reported 69 correct frames at 1× with no superseded windows or
capture deadline misses. The p95 enqueue-to-first-primary-frame times were
30.60 ms and 32.06 ms respectively. Peak process RSS was 85.8 MiB for
`PrimaryOnly` and 108.1 MiB for `Tiered`. The 16× Tiered run coalesced eight
requests and superseded two windows (67 correct reports); no audio submission
missed its buffer period. The paced traffic did not need any enhanced reports;
the dense Fast integration test separately verifies that the engine worker
delivers the recovered frame after primary completion.

See the [machine-readable results](enhanced-decode-results.json) for the
paired identity comparison, stage timing, strategy counts and queue metrics.
