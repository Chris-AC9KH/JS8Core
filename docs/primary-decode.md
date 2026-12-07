# Tier 1 primary decoding

`EngineConfig::decode_execution` defaults to `Tiered`, which runs the bounded
primary pipeline and submits its handoff to [enhanced](enhanced-decode.md) and
[deep recovery](deep-decode.md). `PrimaryOnly` runs the primary pipeline alone.
`Legacy` uses the complete established decoder and its existing optional-work
rules. The offline `legacy_decode()` and `decode_with_control()` signatures and
defaults are unchanged.

## Existing engine and decoder

The capture callback conditions input to 12 kHz mono and writes the 60-second
ring. Each enabled submode has its own slot period and required sample count;
Turbo can retry within its slot. When a slot is ready, the engine queues its
window positions, lengths, search band, clock correction and capture identity.
The worker has one pending request. An arriving request replaces the pending
one and can carry its still-current windows for different submodes forward.

The Legacy worker takes a full ring copy in 8,192-sample locked chunks, then
releases the capture lock for all DSP. The **250 ms default optional deadline
starts at enqueue**; queue pressure can close optional admission sooner. Engine
shutdown, a new session, a changed capture epoch or ring overwrite invalidate
the request independently of optional admission.

Each worker thread reuses lazily allocated decoder storage for each active
submode. Ordinary coarse and fine synchronization, demapping, BP and
subtraction precede the deferred searches. Optional work also runs inside
candidate attempts: some rerun demapping or LDPC, and adaptive cancellation
may change the residual. Tracking and tracked cancellation run after ordinary
SIC for a submode. Deferred deep sync, iterative and secondary acquisition,
and alternate subtraction run after established decoding across submodes.
Alternate SIC replays its own cancellation history on separate scratch audio.

Legacy can emit a valid frame before the overall decode ends, but ordinary
subtraction precedes that frame's report. The engine serializes event callbacks;
the submitting worker may deliver the event directly, or the currently active
dispatcher may deliver it later. Important events use the existing bounded
queue and backpressure.

## Snapshot and handoff

Standalone callers include `js8core/primary_decode.hpp` (or `decoder.hpp`),
create a `DecodeSnapshot`, and call `decode_primary()` with an optional event
callback and cancellation control:

```cpp
auto snapshot = js8core::DecodeSnapshot::create(std::move(audio), params, identity);
auto result = js8core::decode_primary(snapshot, on_event, control);
```

The snapshot owns at most 720,000 chronological signed 16-bit samples at
12 kHz. Its `DecodeParams` positions index this audio. A negative position
describes a logical slot whose beginning was not captured; the missing prefix
is zero-padded in DSP scratch, and is absent from the returned residual.
Truncated trailing windows carry their actual length. In the engine, the worker
copies only the interval spanning the active windows, splitting copies at the
physical ring boundary. It verifies that the interval is still valid on every
chunk. Snapshot coordinates are monotonic within an epoch, with session and
request sequence for identity and an optional millisecond timestamp in the
capture's corrected UTC clock. The start of each transmission period is
`identity.first_sample + kpos*`, regardless of missing leading audio.

Frames are emitted synchronously from the standalone decoder after ordinary
validation and event deduplication, before subtracting that frame. Engine
delivery retains the serialized dispatcher and still checks session, epoch,
and ring freshness. The standalone result owns the original snapshot, frames,
and per-submode residuals, applied cancellations, and unresolved candidates.
The engine exposes events and optional scheduling diagnostics. `PrimaryOnly`
consumes the handoff on the decode worker; `Tiered` transfers it to the
enhanced worker without retaining a per-period history.

Cancellation records are in commit order. They give the reconstruction epoch,
frequency, payload and filter used, including repeated cancellations when
ordinary SIC actually applied them. An observation's residual generation equals
the number of committed subtractions when its pass prepared baseband. It can
therefore refer to an earlier generation than the residual at the time of the
attempt. Each submode keeps at most 16 unresolved candidates, requiring nine
matching Costas symbols. When BP finds a usable near miss, records also own
its channel LLRs, syndrome count and attempted-pass mask. Nearby observations are deduplicated in
both time and frequency, keeping the strongest actual observation with its
original generation. A successful nearby frame removes its resolved candidate.

The decoder cache is thread-local. Reentrant standalone callbacks use separate
scratch. Completed results can be retained or passed by value and read on
another thread; callers must not concurrently mutate a result they share.
An interrupted result is marked `Canceled` and may contain partial work.
A completed result is the Tier 2 submission boundary. Recovery checks
snapshot identity before admission and report delivery, uses its own scratch,
and chooses the final residual or replays the required prefix of the
cancellation history before re-extracting a historic candidate.

## Execution limits and tier classification

Tier 1 shares the ordinary algorithms and gates: coarse Costas, fine timing and
frequency, received-window demapping, ordinary soft metrics, damped BP, hard
error limits, CRC, payload handling and event deduplication. It runs at most
three ordinary SIC passes, with up to 300 coarse candidates per pass. Ordinary
BP attempts have at most 60 iterations each; the existing longer pass is limited
to 32 candidates per submode, at 150 iterations each. It remains in primary
because it recovers frames with ordinary demapping and no new channel fit.

Secondary timing and time-aware suppression can add at most 32 report-only
attempts (default eight) on the last ordinary pass for that submode. Fixed
waveform subtraction keeps the existing speed-dependent filter choice.
Sample-accurate timing remains enabled subject to the existing bounded search
and evidence gates; its cost and correct-frame effect are measured separately
from the rest of SIC. Tier 1 ignores the optional deadline and queue-pressure
signals. Shutdown and capture invalidation still cancel it cooperatively.

Tier 2 candidates are the iterative demapper, coherent likelihood and
multi-symbol sequence retries, adaptive whitening, LDPC near-miss rescue,
aided redemodulation, quadratic phase, and ordered statistics decoding.
These use additional evidence estimation, LDPC calls, or a codeword search.
Tier 3 candidates are deep Costas acquisition, pilot tracking, adaptive and
tracked cancellation, and alternate residual searches. These do broader
searches or revisit sample data and can require substantial new scratch.
Their tier assignments do not change their existing availability or admission
order under `Legacy`.

## Measurement and reproduction

`decode_primary(..., true)` enables per-stage timing and BP iteration counters.
For the engine, `primary_decode_diagnostics` adds enqueue-to-frame and dispatch
delay on decoded events and scheduling measurements on `DecodeFinished`.
Scheduling metrics include snapshot copy time, queue wait, overlaps, pending
replacements, superseded windows, and capture/session invalidation. Cancellation
counters are cumulative and appear on the next valid completion; stale
requests do not publish events. A superseded window is an older attempt
replaced by a newer request, which may include a newer attempt at the same slot.

The benchmark tool writes CSV for standalone comparisons and paced capture:

```sh
cmake -S . -B build -DCMAKE_BUILD_TYPE=RelWithDebInfo -DBUILD_TESTING=ON
cmake --build build --target js8core-primary-decode-test
ctest --test-dir build -R '^js8core-primary-decode$' --output-on-failure
./build/js8core-primary-decode-test --benchmark 3
./build/js8core-primary-decode-test --strategies 1
./build/js8core-primary-decode-test --noise 100
./build/js8core-primary-decode-test --capture 75 1
./build/js8core-primary-decode-test --capture 75 1 legacy
./build/js8core-primary-decode-test --capture 75 16
```

For the pre-refactor comparison, build `js8core` at `596ad49` in `RelWithDebInfo`.
Compile `tools/primary_decode_test.cpp` with
`-DJS8CORE_PRIMARY_BENCHMARK_BASELINE`, include the baseline root and its
`include` directory, and link against the baseline `libjs8core.a`. This produces
the same fixture matrix with the original budgeted and unrestricted decoder.
The original Tier 1 measurements are available as [JSON](primary-decode-results.json);
`tools/summarize_primary_decode.py` aggregates the CSV inputs and `time -l`
files using the names in that report.

### Local measurements

Apple M3 (8 cores), 16 GiB RAM, macOS, AppleClang 21 and `RelWithDebInfo`.
The runs were serial, with 165 identical input windows per policy (all five
submodes, 11 workloads, three seeds). Search limits were 200–2500 Hz. The
standalone 250 ms run measures from the start of each request; the separate
paced engine run includes queue and capture effects.

| Pipeline | Correct | Incorrect | First frame p50 / p95 (ms) | Completion p50 / p95 / p99 / max (ms) |
| --- | ---: | ---: | ---: | ---: |
| Original, 250 ms optional allowance | 247 | 0 | 24.03 / 63.92 | 40.95 / 217.56 / 319.01 / 326.52 |
| Original, unrestricted | 247 | 0 | 23.96 / 64.41 | 40.66 / 220.90 / 395.19 / 410.44 |
| Refactored Legacy, 250 ms optional allowance | 247 | 0 | 25.11 / 67.63 | 42.50 / 220.37 / 322.14 / 325.53 |
| Refactored Legacy, unrestricted | 247 | 0 | 24.49 / 65.53 | 41.67 / 218.13 / 403.07 / 426.57 |
| PrimaryOnly | 239 | 0 | 7.22 / 15.30 | 24.36 / 147.24 / 327.86 / 331.35 |

First-frame statistics exclude windows with no decoded frame. PrimaryOnly's
completion p95 by mode was **151.37 ms A**, **96.82 ms B**, **35.83 ms C**,
**327.86 ms E**, and **17.20 ms I**. Its median process CPU per request was
24.36 ms vs 41.67 ms for refactored unrestricted Legacy; the standalone
matrix is single-threaded. Primary kept 78 unresolved candidates over the
165 windows. The full benchmark processes peaked at 105.3 MiB (baseline)
and 109.4 MiB (refactored matrix including all policies and retained scratch).

Disabling sample-accurate SIC reduced the PrimaryOnly median to 18.63 ms
and reduced correct reports from 239 to 206. Disabling secondary timing and
time-aware suppression reduced the median to 22.96 ms and the correct count
to 233. These comparisons support retaining both with their bounded search
limits. The longer ordinary BP pass produced six accepted codewords and
spent 105 ms in BP across all 165 requests. Damping was neutral on correct
count (239 with and without); the existing default remains in place,
supported by the dedicated damping regression. The fixed-filter variant
yielded one extra correct decode on this matrix, at 25.89 ms median. The
speed-dependent policy remains configurable and retains its established
default; the dedicated subtraction fixtures cover effects beyond decode count.

The synthetic fixtures exercise quiet and noise-only windows, occupied and
dense bands, partial audio, near-threshold AWGN, fading, Doppler and drift.
The separate noise-only sweep ran 500 windows per policy (100 seeds per
submode). Neither policy emitted a frame; PrimaryOnly retained 50 plausible
near misses across the sweep, each subject to the per-submode handoff cap.
The pinned WAV fixtures provide recorded-sample coverage; the repository
has no identified extended live-traffic recording for a larger validation.

Legacy WAV record output was byte-for-byte identical to the original
decoder in 14 configurations (Normal and Slow fixtures; contiguous and
wrapped audio; tracking, SIC, deep sync and secondary acquisition variants).
With secondary acquisition enabled in both modes, PrimaryOnly reported
28 Normal and two Slow identities; Legacy reported 34 Normal and two Slow
identities on contiguous audio. All PrimaryOnly WAV identities were also
reported by Legacy. This includes the previously documented `A_2_1.wav`
secondary-acquisition report, for which there is no transmitter-side
ground truth (see [candidate acquisition validation](candidate-acquisition-validation.md)).

The 45-window Legacy ablation suite measured net wall-time changes with one
strategy toggled at a time. The largest p95 additions were adaptive SIC
(54.7 ms) and alternate SIC (29.6 ms); deep sync and tracking added 9.9 ms
and 9.5 ms respectively. Coherent sequence recovered one net additional
frame. None of the other individually toggled options changed the net
correct count on these inputs. These are paired end-to-end differences,
which include effects on downstream work. They are not isolated invocation
latencies. OSD stays on the Legacy optional path; this suite did not isolate
its cost. Dedicated recovery fixtures referenced in the README exercise
strategies that did not add reports in this matrix.

### Paced capture with all five submodes

The 75-second 12 kHz playback starts in a partially captured slot and
crosses the 60-second ring boundary. Five simultaneous synthetic lanes use
different audio frequencies. The producer records time spent submitting
each 50 ms buffer and reports any miss of a full buffer period.

| Playback | Correct / incorrect | Process CPU (s) | Peak RSS (MiB) | Coalesced requests / superseded windows | Capture deadline misses |
| --- | ---: | ---: | ---: | ---: | ---: |
| Legacy at 1× | 69 / 0 | 3.43 | 91.8 | — | 0 |
| PrimaryOnly at 1× | 69 / 0 | 2.55 | 86.1 | 0 / 0 | 0 |
| PrimaryOnly at 16× | 68 / 0 | 1.91 | 87.5 | 7 / 1 | 0 |

At 1×, PrimaryOnly's enqueue-to-first-frame p50/p95 was 8.80/25.99 ms and
completion p50/p95/max was 28.41/64.03/171.26 ms. Queue wait p95 was 25 µs,
copy time p95 was 137 µs, and maximum event-dispatch delay was 3 µs. At 16×,
queue wait p95 rose to 13.1 ms; one Turbo window was superseded and one
fewer frame was reported. The queue stayed at a maximum of one pending
request. Neither PrimaryOnly run recorded a timestamp discontinuity or a
request overwritten in the ring. These runs use in-process capture playback;
they do not measure overruns reported by a physical audio device.
