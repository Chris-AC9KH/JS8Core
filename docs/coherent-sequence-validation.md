# Coherent sequence demapping

`EngineConfig::coherent_sequence_symbols` and `DecodeParams::coherent_sequence_symbols`
default to `3`. Set either field to `2` for shorter blocks or `0` to disable
the retry; unsupported values also disable it. It runs on complete, ordinary
fixed-grid candidates after the established per-candidate retries. The Costas,
hard-error and CRC gates still
apply. Recoveries are report-only. At most four candidates per submode can run
the sequence scorer, and the optional deadline and cancellation checks apply
to scoring and belief propagation.

Tone spacing is one cycle per symbol. After carrier and tone-dependent timing
phase corrections, adjacent selected FFT bins can therefore share a phase
reference. The scorer fits relative phase from adjacent known tones in the
first and last Costas blocks and checks it against the middle block. Absolute
phase is integrated out independently for each data block. For a hypothesized
sequence with corrected observations \(z_j\), noise variances \(v_j\), and
pilot-derived amplitude \(a\), the log score is
\(\log I_0(|\sum_j 2a z_j/v_j|) - \sum_j a^2/v_j\).
The decoder sums the likelihoods over hypotheses for each bit value and feeds
the log ratios to the existing damped LDPC decoder. Blocks do not cross Costas
gaps. The model assumes a stable channel over each block; fast fading,
multipath and drift can invalidate that assumption.

## Initial results

In a local paired synthetic threshold sweep (40 windows per submode), the
retry recovered additional frames with either block length:

| Submode | Retry off | 2 symbols | 3 symbols |
|---|---:|---:|---:|
| A | 16 | 17 | 20 |
| B | 12 | 15 | 16 |
| C | 13 | 14 | 16 |
| E | 17 | 17 | 20 |
| I | 12 | 13 | 14 |
| **Total** | **70** | **76** | **86** |

No baseline frames were lost and no unexpected frames were emitted in this
sweep. Windows used `tools/sic_fixtures.hpp`'s isolated decode state with
single-symbol coherent likelihood enabled, one `COHERENT1234` frame at
1500.21 Hz and 0.5503 s, phase 1.23 rad, noise sigma 1200, seeds `0x51a700`
through `0x51a707`, and amplitude
`255 × {0.65, 0.75, 0.85, 0.95, 1.05} × sqrt(384 / symbol_samples)`.
The search band was 1480 Hz to `1510 + (7 × 12000) / symbol_samples` Hz,
using integer division. The I recovery at amplitude 242.25 and seed
`0x51a707` is pinned in `js8core-coherent-likelihood`.

This sweep isolates weak signals in additive noise. It does not establish
over-the-air sensitivity, performance in severe channel conditions, or the
CPU cost under crowded-band or real-time receiver load.
