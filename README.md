# js8core

An independent, MIT-licensed implementation of the [JS8](https://www.js8call.com/) modem library.

`js8core` is a C++20 library implementing the core of the JS8
digital text/data protocol: the JSC frame codec, varicode framing, the JS8 modem
DSP (resampler + FIR), Costas/submode handling, the JS8 protocol engine, and the
decoder. It ships only **functional protocol data** (the JSC alphabet, JSC symbol
tables, and the on-air protocol constants) together with independently
written implementation code. Receive FIR coefficients and JSC lookup indexes
are now generated rather than copied from desktop source.

## What is JS8?

JS8 is a low-power, text-based digital text/data mode for amateur radio that uses a
8-FSK audio waveform and contains a built-in FEC scheme. JS8 allows
two-way text and low-bandwidth data communication over the air with very weak
signals. This library implements the signal-processing and framing core.

## Authors

`js8core` is authored by Kelly-Shane Fuller
([`punk-kaos`](https://github.com/punk-kaos)).

JS8 is a public amateur-radio digital mode; this library implements that protocol
as an independent, MIT-licensed reimplementation.


## License

`js8core` is released under the **MIT License**. All implementation code in this
repository was written for `js8core`.

Third-party headers bundled under
`vendor/` and linked header-only libraries carry their own licenses:

| Component | License |
|---|---|
| `js8core` source | MIT |
| `vendor/CRCpp/CRC.h` | MIT / custom (standard CRC-16/CRC-32 reference) |
| `vendor/pocketfft/pocketfft_hdronly.h` | BSD-3-Clause (Max-Planck-Society / P. Bell / M. Reinecke) — header-only FFT|
| Eigen (header-only) | MPL-2.0 |
| `<android/log.h>` shim (`vendor/android/`) | MIT (desktop fallback only; real header used on Android) |

See [LICENSE](LICENSE) for the full text.

## Repository layout

```
js8core/
├── include/js8core/     # public headers (the library API)
├── src/                 # independent implementations
│   ├── protocol/        # JSC, split varicode codec modules, submode, Costas
│   │                    #   tables.hpp: wire identities / codebooks
│   │                    #   varicode_policy.hpp: app behavior and power references
│   │                    #   derived JSC text search index
│   ├── decoder/         # legacy_decoder.cpp (JS8 decoder)
│   ├── dsp/             # flatten.cpp, resampler.cpp (JS8 modem DSP + FIR)
│   ├── engine/          # engine.cpp (JS8 protocol engine)
│   └── tx/              # modulator.cpp (JS8 modulator)
├── tools/               # verification helpers (round-trip checks)
├── vendor/              # small shim libraries (see table above)
└── CMakeLists.txt
```


## Build

```bash
cmake -S . -B build -DCMAKE_BUILD_TYPE=Release
cmake --build build --target js8core -j
```

Notes:

- The core library builds with the default target. Focused test tools are
  `EXCLUDE_FROM_ALL` and should be built explicitly before running CTest.
- The library links nothing of its own — Eigen and pocketFFT are all
  header-only. The JS8 detection path in `legacy_decoder.cpp` uses
  `vendor/pocketfft/pocketfft_hdronly.h` (BSD-3-Clause) for its FFTs, and
  Eigen (MPL-2.0) only in the spectrum flattener and decoder baseline fit, so the
  library has no external link dependency and no GPL dependency.
- `<android/log.h>` is an external NDK header on Android. A functional
  `vendor/android/log.h` shim provides a desktop fallback (`__ANDROID__` is not
  defined) and otherwise defers to the real NDK header via `#include_next`.

The [protocol data and provenance inventory](docs/protocol-data-provenance.md)
describes which exact on-air tables are retained and which indexes and
receive filters are derived. The legacy `commons.h` compatibility scaffold
is not distributed: consumers use the `include/js8core/` C++ API and
`protocol/constants.hpp` instead. Application-level command behavior and
power presentation have their own internal policy specification in
`src/protocol/varicode_policy.hpp`. Its compatibility decisions are
tested independently of the wire tables.

## Library version

The library version is declared in `include/js8core/version.hpp`. Update its
`JS8CORE_VERSION_MAJOR`, `JS8CORE_VERSION_MINOR`, and `JS8CORE_VERSION_PATCH`
definitions to bump the version. CMake reads those values for package versioning,
and the version string is derived from them:

```cpp
#include <js8core/version.hpp>
#include <iostream>

std::cout << "JS8Core " << js8core::version() << '\n';
```

`js8core::version()` returns a `std::string_view` identifying the linked library,
without requiring an engine instance. `JS8CORE_VERSION_STRING` and the numeric
`JS8CORE_VERSION_MAJOR`, `JS8CORE_VERSION_MINOR`, and `JS8CORE_VERSION_PATCH`
macros identify the headers used at compile time. These describe the library
release, not the JS8 on-air protocol version. The header is available through
the `js8core::js8core` target in both in-tree and installed builds.

## Verification

Two focused checks are provided in `tools/`:

- `verify_jsc_roundtrip.cpp` — round-trips the JSC codec: asserts
  `JSC_SIZE == 262144`, and checks single-char and multi-char
  `compress()` → `decompress()` correctness (expected: 41/41 single-char and
  30000/30000 multi-char round-trips).
- `varicode_roundtrip.cpp` — round-trips the varicode framing against the
  desktop reference (57 frames).

```bash
cmake --build build --target js8core-crc-test verify_jsc_roundtrip js8core-varicode-test js8core-policy-test js8core-clock-math-test js8core-vox-test
ctest --test-dir build --output-on-failure
./build/verify_jsc_roundtrip          # prints: PASS
./build/js8core-varicode-test         # prints: 57 OK frames
```

## Audio capture requirements

The decode engine operates internally at 12 kHz. Capture accepts 16-bit
mono or interleaved multi-channel PCM. Integral ratios (including 48 kHz)
use an independently designed 97-tap Blackman-windowed FIR;
fractional ratios such as 44.1 kHz use a streaming,
band-limited 49-tap, 256-phase windowed-sinc resampler. Source buffers
must arrive in order, with `AudioInputBuffer.captured_at` marking the first
frame of each buffer in the steady-clock domain. Discontinuities over 250 ms
trigger a fresh UTC alignment. Capture is serialized internally.


## Platform integration and transmission timing

Outgoing frames are scheduled using `AudioOutputBuffer.playback_at`, the
steady-clock timestamp at which the **first** output sample is expected to reach
the audio device. Without a timestamp, the engine falls back to callback time;
that can introduce a device-buffer latency offset. The fractional TX resampler
uses a windowed-sinc polyphase reconstruction filter to suppress imaging.

If a `RigControl` adapter is supplied, it must report a connected, current
`RigState` in its state callback before TX can begin and report confirmation
after a PTT state change. The engine requests PTT on a control worker and
waits for keyed state before starting a frame. If keying misses the start,
the frame waits one slot; a second miss or a loss of readiness during a frame
cancels the message. On normal completion the worker releases PTT after the
last queued frame sample, including the resampler tail, is due to play.
`RigControl::apply()` must remain nonblocking and preserve tuning/mode when
given an otherwise unchanged state. When no rig adapter is supplied, the host
manages PTT and can use `is_transmitting()` to keep it asserted through playback.

RX snapshots are copied on the decode worker in bounded chunks rather than
holding the capture mutex for the full ring. Discontinuous or stale snapshots
are discarded.

## Android-port API compatibility

The public C++ engine, events, frame codec, and callbacks are source-compatible
with the original Android-port JS8Core API. The legacy JNI adapter may supply an
offline rig stub even though its host manages PTT: an explicit
`set_tx_ready(true)` enables that host-managed path without relaxing
confirmed PTT requirements for an online rig. The grant expires when the host
calls `set_tx_ready(false)`, the session ends, or a real rig comes online.

Legacy JNI capture may timestamp callback delivery instead of the first audio
sample. When timestamps move backwards relative to the sample timeline, the
engine switches to contiguous-sample accounting for that receive session.
This prevents accelerated WAV submissions from clearing the capture ring.
Actual forward timestamp gaps still cause realignment while source timestamps
are trustworthy.

The original header `js8core/protocol/time_utils.hpp` is provided with
independently written, wire-compatible time packing helpers. The existing
`js8core::js8core` CMake target is preserved, and Eigen can be located from
a sibling host project's `vendor/` directory.

Run `js8core-android-compat-test` alongside the native regressions to check
external PTT, offline status callbacks, and accelerated audio submission.

## Tier 1 primary decoding

The engine defaults to `DecodeExecutionMode::Tiered`: the bounded primary
pipeline followed by [Tier 2 enhanced recovery](docs/enhanced-decode.md) and
[Tier 3 deep recovery](docs/deep-decode.md). A single background worker reports
additional validated frames after primary completion and identifies the
strategy that recovered each frame. Applications can select `PrimaryOnly` for
the primary pipeline alone, `Legacy` for the complete established decoder, or
call `decode_primary()` directly with an immutable capture snapshot. See
[Tier 1 primary decoding](docs/primary-decode.md) for the handoff API, work
limits, and benchmark results.

## Soft symbol likelihoods

Coherent data likelihoods are enabled by default. The decoder uses the known
Costas pilots to validate a phase model for scoring the eight data tones. It
tries this under the optional decode budget only if the established pass-2
metric fails to produce an accepted frame.
Set `EngineConfig::coherent_likelihood` (or `DecodeParams::coherent_likelihood`
for direct decoder calls) to `false` to use the established second-pass metric.
Build with `-DJS8CORE_SOFT_DEMAPPER=OFF` to disable soft demapping. See
[the validation notes](docs/soft-likelihood-validation.md) for the noncoherent
model and its paired benchmark results.

Adaptive whitening is enabled by default. After the established decode attempts
and last-try OSD, it can retry with a separate variance for each tone and less
weight on symbols affected by broadband noise bursts. The retry uses the
optional decode budget and reports CRC-valid frames without subtracting them
from the audio. Set `EngineConfig::adaptive_whitening` or
`DecodeParams::adaptive_whitening` to `false` to disable it independently.

The quadratic phase retry is also enabled by default for ordinary candidates.
It uses Costas pilots to estimate residual linear carrier drift and checks
whether the resulting phase curve predicts held-out pilots better than the
constant-frequency model. It runs under the optional decode budget after the
existing attempts and reports CRC-valid recoveries without subtracting them
from the audio. Set `EngineConfig::quadratic_phase` or
`DecodeParams::quadratic_phase` to `false` to disable the retry.

### Experimental coherent sequence demapping

The decoder tries a three-symbol coherent block likelihood after the established
per-candidate decode paths. It uses phase continuity across data symbols and
reports validated recoveries without using them for cancellation. Set
`EngineConfig::coherent_sequence_symbols` (or the matching `DecodeParams`
field) to `2` for shorter blocks or `0` to disable the retry. See
[initial validation](docs/coherent-sequence-validation.md).

## Adaptive interference cancellation

Adaptive interference cancellation is enabled by default. After a CRC-validated
ordinary decode, JS8Core can refine the reconstructed
frame's timing, carrier, and drift and fit a channel that follows slow fading.
It first tries ordinary FFT subtraction and skips refinement when the decoded
signal is already well suppressed. It uses the adaptive residual only if it
leaves measurably less of the decoded waveform than ordinary FFT subtraction.
Clipped frames and work that exceeds the optional decode budget fall back to
ordinary subtraction. Set
`EngineConfig::adaptive_sic` (or `DecodeParams::adaptive_sic` for direct decoding)
to `false` to opt out. This setting is independent of tracked cancellation.

## Speed-dependent SIC subtraction filter

Ordinary reconstructed-signal subtraction uses a speed-dependent
amplitude-estimation filter by default (`EngineConfig::speed_dependent_sic_filter`
and `DecodeParams::speed_dependent_sic_filter` default to `true`), with a
per-submode length of `max(1400, multiplier × symbol samples)`, where the
multiplier defaults to three symbol durations and
`EngineConfig::sic_filter_symbol_multiplier` overrides it. Set
`speed_dependent_sic_filter` to `false` to preserve the fixed 1400-tap filter.
Only ordinary subtraction is affected; adaptive and tracked cancellation are
unchanged. See
[speed-dependent SIC filter validation](docs/sic-filter-length-validation.md)
for the filter construction, deterministic cancellation and rescue fixtures,
the submode sweep, per-submode recommendations, and remaining limitations.

## Sample-accurate SIC timing refinement

Ordinary reconstructed-signal subtraction refines the subtraction start to the
nearest full-rate (12 kHz) integer sample by default
(`EngineConfig::sample_accurate_sic` and `DecodeParams::sample_accurate_sic`
default to `true`), with `sample_accurate_sic_search_radius` (default `1.0`
downsampled samples) and `sample_accurate_sic_block_symbols` (default `4`
symbols). Set `sample_accurate_sic` to `false` to preserve the
downsampled-grid candidate epoch. See
[sample-accurate SIC validation](docs/sample-accurate-sic-validation.md) for the
refinement algorithm, guardrails, deterministic rescue fixture, submode sweep,
and adaptive-cancellation interaction.

## Alternate SIC residual recovery

The decoder can run one additional search on a short-filter cancellation
residual after primary decoding, using the remaining optional budget. It
rebuilds the alternate residual from the original audio and reports validated
additional frames without modifying the primary residual. Set
`EngineConfig::alternate_sic_residual` (or the matching `DecodeParams` field)
to `false` to opt out. See [alternate SIC validation](docs/alternate-sic-validation.md).

## LDPC near-miss recovery

Two budgeted retries are enabled by default after the ordinary decode passes and
last-try OSD. `EngineConfig::ldpc_rescue` retries the input that came closest to
satisfying the LDPC parity checks, using a small set of likelihood scales. For closer near
misses, `EngineConfig::aided_redemodulation` uses tentative tones to refine timing
and carrier alignment, checks the adjustment against the Costas pilots, and
decodes fresh tone measurements. Aided results must pass CRC and are report-only.
Set either option to `false` to disable that retry. The same options are
available on `DecodeParams` for direct decoder calls.

## Experimental symbol tracking

Per-symbol frequency and timing corrections are enabled by default as a receive
fallback via `EngineConfig::symbol_tracking` (`SymbolTracking::Frequency`,
`Timing`, or `Both`; the default is `Both`). The established decoder runs
first. Additional CRC-validated results have `events::Decoded::tracking_used`
set to true and are not used for fixed-waveform interference cancellation.

`EngineConfig::tracked_sic` enables guarded trajectory-aware cancellation when
tracking is `Both`. It defaults to true and requires complete
frequency/timing fits, CRC validation and a guarded energy-reducing residual.
New results from that residual have `Decoded::after_tracked_sic` set to true.

Optional receive work (last-try OSD, near-miss retries, coherent likelihoods,
adaptive cancellation, symbol tracking, tracked cancellation, and deep sync)
yields to queued captures and a monotonic deadline set by
`EngineConfig::optional_decode_budget_ms` (250 ms by default). Zero disables
optional work without disabling mandatory decoding. In the default `Tiered`
mode, the background worker additionally uses `enhanced_decode_budget_ms` and
`deep_decode_budget_ms` (250 ms each by default). Last-try OSD can report
frames but does not use them for interference cancellation. Stale capture epochs
and overwritten windows are canceled rather than delivered into a newer RX context.

See [symbol-tracking validation](docs/symbol-tracking-validation.md) for the
independent mathematical model, controls, tests, development measurements and
remaining validation limits. These defaults also apply to direct `DecodeParams`
users. To disable symbol tracking and tracked cancellation, explicitly configure:

```cpp
config.symbol_tracking = js8core::SymbolTracking::Disabled;
config.tracked_sic = false;
```

Default enablement does not imply RF validation; the recorded-HF and load-testing
limits in the validation document still apply.

## Coherent Costas deep sync

The bounded coherent Costas fallback runs by default after the established
decoder finishes. It shares the optional decode budget and can report
additional frames without using them for cancellation. Set
`EngineConfig::deep_sync` (or `DecodeParams::deep_sync` for direct decoding)
to `false` to disable it. See
[the validation notes](docs/coherent-costas-validation.md) for the search and tests.

## Building and testing the independent package

```sh
cmake -S . -B build -DBUILD_TESTING=ON -DCMAKE_BUILD_TYPE=Release
cmake --build build --parallel 2 --target js8core js8core-crc-test js8core-varicode-test verify_jsc_roundtrip js8core-vox-test js8core-fractional-rx-test js8core-decoder-roundtrip-test js8core-engine-smoke-test js8core-rig-test
ctest --test-dir build --output-on-failure
cmake --install build --prefix /tmp/js8core-stage
cmake -S tools/package_smoke -B build/package-smoke -DCMAKE_PREFIX_PATH=/tmp/js8core-stage
cmake --build build/package-smoke
```

The exported target is `js8core::js8core` and may be consumed using
`find_package(js8core CONFIG REQUIRED)`. GitHub Actions now builds Debug and
Release, executes the decoder/engine/PTT tests, and checks an installed
downstream consumer. Independent desktop WAV SNR parity tests should continue
to be maintained before cutting a release.
