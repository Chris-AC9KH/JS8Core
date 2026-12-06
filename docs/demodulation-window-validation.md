# Ordinary demodulation window: validation

The ordinary decoder stopped demodulating at `Mode::payload_samples`, a fixed
index into the decode buffer rather than a position relative to the recovered
frame. A transmission delayed by even a few symbols lost the tail of its final
Costas block, and a transmission delayed far enough lost valid data symbols.
Deep sync and symbol tracking could recover some of those frames, but ordinary
decoding discarded evidence that was already in the received audio.

This change is in `src/decoder/legacy_decoder.cpp`, in `attempt_decode`. The
fixed limit is replaced by the valid received prefix:

```cpp
int const received_limit =
    std::min(Mode::ds_fft_out, received_samples / Mode::downsample_factor);
```

`Mode::ds_fft_out` is the initialized length of the inverse FFT output, which
includes time that only exists because the input was zero padded. The smaller
of that and the captured prefix is the only region treated as evidence.
Allocated buffer space beyond it is never read as signal.

## Geometry per submode

Downsampled samples for a full receive window:

| Submode | Old ordinary limit | Valid received prefix | Initialized FFT output |
|---|---:|---:|---:|
| Normal (A) | 2,528 | 3,000 | 3,200 |
| Fast (B) | 1,580 | 2,000 | 2,000 |
| Turbo (C) | 948 | 1,440 | 1,440 |
| Slow (E) | 2,528 | 3,000 | 3,008 |
| Ultra (I) | 948 | 1,500 | 1,500 |

Slow is why the two bounds cannot be conflated: even a complete capture leaves
eight initialized FFT samples that are not received audio. Turbo's allocated
FFT output is shorter than its receive window, so the received prefix is capped
there. Each submode is derived from its own `ModeProfile`; no geometry is
shared between profiles.

## What changed

- Fine timing and frequency searches (`alignment_score`) are bounded by the
  received prefix instead of a fixed payload length.
- Phase rotation covers the whole received prefix. Pilot observations for the
  soft demapper previously read unrotated samples beyond the payload prefix.
- A symbol is extracted only when it lies completely inside the received
  prefix. Missing tail symbols stay zeroed and become LDPC erasures.
- Costas matching counts only pilot symbols that were actually extracted, so an
  empty column cannot match tone zero. The `sync_matches > 6` threshold is
  unchanged.
- Soft likelihoods and iterative demapping receive the same bound used to
  extract the tones, so they cannot score padding as evidence.
- Fixed-grid coherent likelihood, adaptive whitening, quadratic phase recovery
  and aided redemodulation still require a complete frame
  (`best_time + payload_samples <= received_limit`). Their acceptance rules and
  budgets are unchanged.
- Ordinary cancellation now starts at the recovered integer frame position and
  is clipped to the received audio. This keeps the reference aligned and stops
  subtraction from writing into the padded tail that later FFTs read.

Negative frame starts, wrapped receive windows and partial captures keep their
previous handling; the bounds are applied to the same geometry.

## Tests

`tools/demodulation_window_test.cpp` builds deterministic JS8 frames with the
test-only waveform generator and checks all five submodes. It covers nominal,
negative and progressively delayed starts; a delayed frame that previously
lost data symbols; frames ending exactly at the received boundary; one sample
short of the boundary; nine symbols short; captures that wrap the receive ring;
audio placed outside the declared receive window; overlapping signals with
ordinary cancellation; noise-only audio; and a capture too short to hold a
frame. Each boundary case is run with iterative demapping enabled and disabled.

Existing fixtures were updated where the ordinary path now recovers a frame
before the optional path the fixture was written for:

- `tools/coherent_costas_test.cpp`: the late Turbo frame is now decoded by the
  ordinary path with all optional work denied. Deep-sync coverage uses a
  weak-pilot fixture with an ordinary companion frame.
- `tools/near_miss_test.cpp`: the drifting fixture uses a noise realization that
  ordinary decoding still misses, keeping data-aided redemodulation covered.
- `tools/wav_decode_test.cpp`: `A_2_9.wav` now yields 9 frames. The new frame is
  `QB+p3UuGBfqK`, type 3, 591.75 Hz, DT 0.30 s. The same frame is recovered by
  the old build when the recording is shifted earlier by 350-600 ms, which is
  the same truncation effect.

## Results

### Regression suite

- Release CTest: 42 of 42 pass, including the new `js8core-demodulation-window`.
- Debug CTest: 42 of 42 pass.
- AddressSanitizer + UndefinedBehaviorSanitizer: the new test, coherent Costas
  and near-miss tests pass.
- `JS8CORE_SOFT_DEMAPPER=OFF`: the new test, near-miss and iterative demapping
  tests pass.
- Pinned WAV runs (plain, `--tracking both`, `--wrap`, `--tracked-sic
  --deep-sync`, plus the coherent-likelihood fixture): 9 of 9 pass.
- Desktop comparison at `0130e04`: 28 of 28 desktop records matched exactly,
  3 of 3 expected core-only records matched, no extra records.

### Synthetic benchmark

Each build decodes the same 1,200 windows: 5 submodes × 12 seeds × 10
scenarios (5 weak timing offsets, exact end, partial end, overlap, isolated
weak, noise) × 2 settings. Each setting has 600 windows and 600 intended
frames; overlap windows contain two intended frames, isolated windows one.
Both builds use the same generated audio, seeds and parameters; the baseline is
the unmodified library at `35e2fe8`. Timings are the median of three runs, with
the decoder initialized before measurement. Correct frames count only the
intended primary and secondary frames; anything else is counted as false.

Ordinary decoding (optional recovery disabled):

| Build | Correct frames | False | Median | p95 |
|---|---:|---:|---:|---:|
| Baseline | 568 / 600 | 0 | 7.92 ms | 31.15 ms |
| This change | 582 / 600 | 0 | 7.76 ms | 30.91 ms |

By submode, ordinary: Normal 119→120, Fast 120→120, Turbo 113→120, Slow
108→108, Ultra 108→114 (of 120 each). No frame decoded only by the baseline.

Default settings:

| Build | Correct frames | False | Median | p95 |
|---|---:|---:|---:|---:|
| Baseline | 578 / 600 | 0 | 20.84 ms | 76.87 ms |
| This change | 587 / 600 | 0 | 21.50 ms | 77.42 ms |

By submode, default: Normal 120→120, Fast 120→120, Turbo 116→120, Slow
108→108, Ultra 114→119. No losses.

- Delayed overlap: the second station is recovered in 46→59 of 60 ordinary
  windows and 51→60 of 60 default windows. With ordinary cancellation disabled,
  neither build recovers the second station, so the gain comes from cancelling
  a correctly recovered primary frame rather than from a changed threshold.
- Weak signals: 282→283 ordinary and 287→287 default primary frames.
- Exact-boundary, partial, isolated and noise-only windows are unchanged.
- New frames appear only at the delayed offsets; nominal and negative offsets
  are unchanged.

Optional path attempts, one benchmark pass (counts, not rates): deep-sync
demodulations 79→42, LDPC rescues 24→16, OSD 91→48, extended BP 93→50,
adaptive SIC 392→463. Coherent likelihood 57→73, whitening 0→13 and quadratic
retries 0→15 now run on delayed candidates that previously never produced
observations. All are inside the existing per-frame budgets. Ordinary
cancellation attempts are essentially unchanged (1,230→1,208).

### Timing

Ordinary medians by submode: Normal 12.60→12.50 ms, Fast 7.91→7.86, Turbo
4.66→4.47, Slow 30.17→30.17, Ultra 3.17→3.18. Default medians: Normal
33.92→34.08, Fast 21.58→21.58, Turbo 12.18→12.08, Slow 67.49→75.72, Ultra
8.28→8.34. Slow default is the largest increase (+12%); the extra time is
bounded optional work on complete delayed frames, mainly coherent-likelihood
and whitening attempts that the old fixed gate suppressed.

## Not tested

- The large offline corpora used by the earlier timing validation notes.
- Live on-air audio with this branch alone.
- Long-run processing budgets on a phone.
