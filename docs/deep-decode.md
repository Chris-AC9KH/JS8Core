# Tier 3 deep recovery

`DecodeExecutionMode::Tiered` is the default: it adds deep recovery after Tier 2
has completed for the newest eligible snapshot. Both use the existing
background worker, with at most one active job and one pending handoff. Tier 1
emits frames and completes on its own worker. `PrimaryOnly` runs Tier 1 alone,
and `Legacy` runs the complete established decoder.

`EngineConfig::deep_decode_budget_ms` defaults to 250 ms starting when Tier 3
begins. Zero skips Tier 3. A newer primary request, capture invalidation or
shutdown cancels recovery cooperatively. Tier 3 is also skipped if Tier 2
exhausts its allowance. A queued Tier 2 or Tier 3 event is checked again
against the current snapshot identity at dispatch.

Standalone clients can call `recover_deep(primary, &enhanced, on_frame, control)`
from `js8core/deep_decode.hpp`. The optional enhanced result must belong to the
same snapshot. The result contains only new validated frames, bounded per-mode
strategy statistics, and completion status. Frames carry a `deep_recovery`
strategy and their original snapshot sequence. In the engine,
`DecodeFinished` continues to mark **primary** completion.

## Strategy order and bounds

1. **Tracking and tracked SIC:** use the same pilot-tracking search as Legacy,
   including its limits of eight hypotheses per pass, at most two committed
   tracked cancellations and one follow-up pass.
2. **Deep Costas:** run bounded coherent sync on the resulting scratch
   signal. The existing path considers at most eight coarse seeds and three
   fine decode hypotheses per submode. It can recover a frame that had no
   usable Tier 1 or Tier 2 candidate.
3. **Alternate filter residual:** replay the ordered primary cancellations on
   original audio with the configured alternate filter. Reuse the established
   bounded alternate-residual search and its frame-validation rules.
4. **Adaptive residual:** replay the same primary history with the original
   filters, allowing guarded adaptive upgrades. There are at most four
   adaptive trials per submode. If none of the proposals improves the fixed
   subtraction, skip the repeated search.

The alternate and adaptive experiments are independent. They use
`alternate_sic_replay_limit` and `alternate_sic_candidate_limit`; the default
limits are eight cancellation commits and eight decode attempts per
experiment. If the complete cancellation history exceeds the replay limit,
the experiment is skipped. Each experiment retains the established bound of
64 LDPC attempts. Strategy switches retain their meaning for `Legacy`.

The worker reuses its decoder scratch across Tier 2 and Tier 3. Replay
experiments can allocate a temporary scratch decoder one submode at a time.
Neither phase changes the immutable snapshot or the returned primary
residual. Primary, enhanced and earlier deep reports for the same
snapshot and submode are used for deduplication.

## Verification

```sh
cmake --build build --target js8core-primary-decode-test js8core-wav-decode-test
./build/js8core-primary-decode-test --deep-compare 3
./build/js8core-primary-decode-test --noise 100
./build/js8core-primary-decode-test --capture 75 1 tiered
./build/js8core-primary-decode-test --capture 75 16 tiered
./build/js8core-wav-decode-test --records --tiered \
  --secondary-timing-peaks --time-aware-candidate-suppression A build/wav-fixtures/A_*.wav
```

The `deep-250` offline policy allows 250 ms for Tier 2 and a separate 250 ms for
Tier 3. The `tiered-250` benchmark label is the historical Tier 2-only
comparison. The `tiered` **capture** policy runs all three phases; use
`enhanced` for the Tier 2-only capture comparison.

### Results

Apple M3 / macOS, `RelWithDebInfo`, same 165 labeled windows used for Tier 2.
The `Tiered` row is the default engine configuration; `Legacy` and
`PrimaryOnly` remain explicit opt-outs.

| Policy | Correct | Incorrect | First-frame p50 | All-work completion p50 / p95 |
| --- | ---: | ---: | ---: | ---: |
| Legacy | 247 | 0 | 24.5 ms | 42.0 / 220.2 ms |
| PrimaryOnly | 239 | 0 | 7.3 ms | 24.2 / 147.0 ms |
| Through Tier 2 | 250 | 0 | 7.2 ms | 26.3 / 150.9 ms |
| Through Tier 3 | 250 | 0 | 7.3 ms | 54.4 / 274.2 ms |

Tier 3 did not add reports on this matrix. Its median processing time was
27.8 ms, with one window reaching the 250 ms budget. No frames were reported
in 500 noise-only windows with Tier 3 enabled.

The targeted regressions demonstrate two distinct gains: a weak-pilot frame
with no Tier 1 candidate is recovered by deep Costas, and the engine worker
recovers a weak Fast frame from an alternate residual. On the pinned WAVs,
Tier 3 recovered the previously missed Normal frame `VlD6iel+CDqK` in
`A_2_6.wav`. `SISux-uGBfqM` in `A_2_9.wav` remained Legacy-only on contiguous
audio. That window recorded nine primary cancellations, above the default
replay limit of eight; allowing up to 32 in a separate probe still did not
recover the frame. Tiered matched all Legacy frame identities on the wrapped
Normal fixtures and on both Slow configurations.

In 75 seconds of paced playback with all five submodes, Tier 2-only and
Tier 3 both produced 69 correct reports with no superseded windows or capture
deadline misses. Primary first-frame p95 was 26.8 ms and 27.2 ms respectively.
Adding Tier 3 increased process CPU from 2.57 to 4.48 seconds and peak RSS
from 102.8 to 146.5 MiB. The accelerated 16× Tiered run reported 68 correct
frames, superseded one window, and registered no capture deadline misses.

[Machine-readable results](deep-decode-results.json) include the full timing,
strategy, recovery, and capture measurements.
