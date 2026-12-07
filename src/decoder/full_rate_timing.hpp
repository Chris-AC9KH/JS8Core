#pragma once

#include <complex>
#include <cstdint>
#include <span>

#include "js8core/decode_control.hpp"

namespace js8core::decoder {

// Bounded, integer-sample timing refinement for an already validated ordinary
// JS8 frame. The reference is the phase-continuous analytic waveform produced
// by the decoder's make_reference(); it starts at reference index zero for the
// frame's nominal first sample.
//
// The received window is the current residual (after earlier SIC passes), so a
// correction is scored against the audio that will actually be subtracted.
// Fixed blocks keep the estimate local, while a per-block complex gain makes
// the score insensitive to unknown carrier phase, fading, and slow drift.
struct FullRateTimingConfig {
  // Full-rate (12 kHz) samples searched on each side of the initial estimate.
  int radius_samples = 60;
  // Symbols per correlation block. Blocks never cross Costas/data boundaries.
  // One-symbol blocks cannot discriminate sub-symbol delay (a pure tone has no
  // timing feature), so the useful default is several symbols.
  int block_symbols = 4;
  // Two delay votes closer than this are treated as agreeing.
  int agreement_tolerance = 2;
  // A competing peak must be at least this far away to count as separate.
  int peak_separation = 15;
  // Required absolute and relative mean-coherence improvement over delay zero.
  double min_improvement = 0.0;
  double min_relative_improvement = 0.0;
  // Required weighted fraction of data blocks voting for the chosen delay.
  double min_support = 0.0;
  // Required gap between the best and the strongest separated competitor.
  double min_peak_margin = 0.0;
  // Required mean data-block coherence at the chosen delay.
  double min_data_score = 0.0;
};

struct FullRateTimingResult {
  bool accepted = false;
  bool ambiguous = false;
  bool budget_exhausted = false;
  int original_start = 0;
  int refined_start = 0;
  int correction_samples = 0;
  double score_before = 0.0;
  double score_after = 0.0;
  double sync_score_before = 0.0;
  double sync_score_after = 0.0;
  double data_score_before = 0.0;
  double data_score_after = 0.0;
  double confidence = 0.0;
  double support = 0.0;
  double peak_margin = 0.0;
  int block_count = 0;
  int sync_blocks = 0;
  int data_blocks = 0;
  std::uint64_t elapsed_us = 0;
};

// audio: received residual window at 12 kHz. Only the caller-provided span is
//        treated as contiguous received evidence; wrap points must be excluded
//        by the caller.
// reference: 79 * symbol_samples unit-amplitude analytic samples starting at
//            reference index zero.
// sync_symbols: one flag per reference symbol, true for the Costas/sync blocks.
// A denied optional budget or cancellation request returns without touching the
// initial timing. The function never throws for ordinary malformed input.
FullRateTimingResult refine_full_rate_timing(
    std::span<float const> audio, std::span<std::complex<float> const> reference,
    int original_start, int symbol_samples, std::span<bool const> sync_symbols,
    FullRateTimingConfig const& config, DecodeControl const* control);

}  // namespace js8core::decoder
